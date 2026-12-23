"""Helios four-axis body card: leg lift j1..j3 and waist yaw j4.

The card shares the driver's single InexJointController with arm_control, so the
arm and the body never hold the iNex HMI lease at the same time from this
process. Every motion or power action runs asynchronously and reports its
outcome through ACP.
"""

from __future__ import annotations

from concurrent.futures import ThreadPoolExecutor
import threading
import time
from uuid import uuid4

from common.vendor_runtime import action_schema, tool

from .joint_move import (STATIONARY_SPEED_DEG_S, ActionId, LeaseReleaseUnconfirmed, MotionNotSubmitted,
                         completion_context, finite, post_completion)


TOOL_NAME = "waist"
PART = "body"
JOINTS = ("j1", "j2", "j3", "j4")
YAW = 3  # j4; j1..j3 are the leg-lift motors (fixed wiring)
MIN_SPEED = 5
RESPONSE_WAIT_S = 5.0
SETTLE_S = 1.0  # idle and still away from the target this long after motion: failed
START_GRACE_S = 4.0  # same, before the controller has been seen running
#: action: (parameters, single-request limit, description)
MOTIONS = {
    "move_waist_absolute": (JOINTS, "joint", "四轴绝对角度（度），至少填写一轴，留空保持当前角度"),
    "move_waist_relative": (JOINTS, "joint", "四轴相对偏移（度），至少填写一轴，留空按 0"),
    "set_leg_height": (("height",), "preset", "三电机升降到高度 0–100，j4 保持当前角度"),
    "home_leg_lift": ((), "preset", "升降回到高度 0，j4 保持当前角度"),
    "rotate_waist_absolute": (("angle",), "preset", "腰部偏航 j4 转到绝对角度（度）"),
    "rotate_waist_relative": (("angle",), "preset", "腰部偏航 j4 相对当前角度转动（度）"),
    "home_waist_yaw": ((), "preset", "腰部偏航 j4 回到 0°"),
}
POWER = {"power_on": True, "power_off": False}


class _Cancelled(RuntimeError):
    """request_stop or shutdown ended the action and the body is confirmed stopped."""


class _StopFailed(RuntimeError):
    """The action failed and the follow-up halt/queue cancel was not confirmed."""


def _rounded(values):
    return [round(value, 4) for value in values]


def waist_target(action, args, current, leg_zero, leg_max):
    """Four-axis target in degrees for a validated motion request."""
    current = tuple(float(value) for value in current)
    if action in ("move_waist_absolute", "move_waist_relative"):
        relative = action == "move_waist_relative"
        return tuple(now if args.get(name) is None else (now + args[name] if relative else float(args[name]))
                     for name, now in zip(JOINTS, current))
    if action in ("set_leg_height", "home_leg_lift"):
        ratio = args["height"] / 100 if action == "set_leg_height" else 0.0
        return (*(low + ratio * (high - low) for low, high in zip(leg_zero, leg_max)), current[YAW])
    if action == "rotate_waist_absolute":
        yaw = float(args["angle"])
    elif action == "rotate_waist_relative":
        yaw = current[YAW] + args["angle"]
    else:  # home_waist_yaw
        yaw = 0.0
    return (*current[:YAW], yaw)


class HeliosWaist:
    PREFIX = TOOL_NAME

    def __init__(self, config, controller=None, notify=None):
        settings = config.get("waist", {})
        self.max_speed = settings.get("max_speed_percent", 30)
        self.default_speed = settings.get("default_speed_percent", 10)
        if not all(type(v) is int for v in (self.max_speed, self.default_speed)) or \
                not MIN_SPEED <= self.default_speed <= self.max_speed <= 100:
            raise ValueError("waist speeds must be integers with 5 <= default <= max <= 100")
        self.max_delta = {"joint": float(settings.get("max_delta_deg", 20)),
                          "preset": float(settings.get("preset_max_delta_deg", 180))}
        self.tolerance = float(settings.get("target_tolerance_deg", 1.0))
        self.nominal_speed = float(settings.get("nominal_speed_deg_s", 10))
        self.max_timeout = float(settings.get("max_motion_timeout_s", 300))
        self.leg_zero = tuple(map(float, settings.get("leg_height_zero_deg", (-65.0, 130.0, -65.0))))
        self.leg_max = tuple(map(float, settings.get("leg_height_max_deg", (0.0, 0.0, 0.0))))
        if len(self.leg_zero) != 3 or len(self.leg_max) != 3:
            raise ValueError("waist leg_height_zero_deg and leg_height_max_deg need three values")
        self.control = controller
        self.notify = notify
        self._lock = threading.Lock()
        self._pool = None
        self._job = None
        self._accepting = False

    def get_tool(self):
        joint = {name: {"type": "number", "description": f"body_joint_{i}（度）；move_waist_absolute 为绝对角度，"
                                                         "move_waist_relative 为相对偏移；以控制器实时软限位为准"}
                 for i, name in enumerate(JOINTS, 1)}
        properties = {
            **joint,
            "speed": {"type": "integer", "minimum": MIN_SPEED, "maximum": self.max_speed,
                      "default": self.default_speed,
                      "description": f"速度比例 {MIN_SPEED}–{self.max_speed}%，留空为 {self.default_speed}%"},
            "height": {"type": "number", "minimum": 0, "maximum": 100,
                       "description": "升降高度 0–100：0 为 j1..j3 = "
                                      f"{', '.join(f'{v:g}' for v in self.leg_zero)}，100 为 "
                                      f"{', '.join(f'{v:g}' for v in self.leg_max)}（度）"},
            "angle": {"type": "number", "description": "腰部偏航 j4 角度（度）；absolute 为目标，relative 为偏移"},
            "confirm_move": {"type": "boolean", "description": "必须手动输入 true，确认本次运动或上下电操作"},
        }
        actions = {
            "info": ([], "查看腰部卡功能、参数和安全说明"),
            "status": ([], "只读：四轴角度、速度、上电、模式、急停、控制权和软限位"),
            **{name: ([*params, "speed", "confirm_move"], text) for name, (params, _, text) in MOTIONS.items()},
            "request_stop": ([], "请求停止当前运动；结果由原动作的完成回调报告"),
            "power_on": (["confirm_move"], "body 组上电，不改变机器人模式"),
            "power_off": (["confirm_move"], "body 组下电"),
            "start": ([], "启动腰部卡，不发送运动指令"),
            "stop": ([], "停用卡片；物理停动请使用 request_stop"),
        }
        schema = action_schema(actions, properties)
        # The body shares one iNex lease with the arm: ACP must serialise both.
        schema["x-resource"] = ["arm", "waist", "leg"]
        schema["x-is-dangerous"] = True
        # Worst case after the motion budget: acquire (~17 s) + stop (~30 s) +
        # lease release (RELEASE_WAIT_S, 20 s). 100 s keeps the completion
        # inside the window Agent Core waits for.
        schema["x-completion"] = {"actions": [*MOTIONS, *POWER], "timeout": self.max_timeout + 100}
        # A user barge-in fires only on_interrupt_all; on_interrupt_motion alone
        # would mark the pending action cancelled while the body kept moving.
        # request_stop is a no-op ({"state": "idle"}) when nothing is running.
        stop = {"action": "request_stop", "params": {}}
        schema["x-hooks"] = {"on_interrupt_motion": stop, "on_interrupt_all": dict(stop)}
        description = (f"Helios 四轴腰部：升降 j1–j3 与偏航 j4 的关节运动、升降高度、偏航旋转、回零、停止、上下电与只读状态。"
                       f"速度 {MIN_SPEED}–{self.max_speed}%（默认 {self.default_speed}%）；move_waist_* 单次最多 "
                       f"{self.max_delta['joint']:g}°，其余预设单次最多 {self.max_delta['preset']:g}°；目标须在控制器实时软限位内")
        if self.control is None:
            description += "；当前未接入 iNex 运动后端"
        return tool(TOOL_NAME, "actuator", description, schema)

    # Lifecycle -----------------------------------------------------------

    def start(self):
        with self._lock:
            self._accepting = True

    def stop(self):
        """Process shutdown: stop an active motion and wait for its cleanup."""
        with self._lock:
            self._accepting = False
            job, pool, self._pool = self._job, self._pool, None
            if job is not None:
                if job["action"] not in POWER:
                    job["cancel"].set()
                job["sent"].set()
        if pool is not None:
            pool.shutdown(wait=True)

    def response_sent(self, action_id):
        with self._lock:
            if self._job is not None and self._job["action_id"] == action_id:
                self._job["sent"].set()

    def dispatch(self, action, args):
        if action in ("info", TOOL_NAME):
            return self.get_tool()
        if action == "start":
            self.start()
            missing = self._unavailable()
            return {"state": "unavailable", "reason": missing} if missing else {"state": "ready"}
        if action == "stop":
            with self._lock:
                self._accepting = False
            return {"state": "idle"}
        if action == "status":
            return self.status()
        if action == "request_stop":
            return self.request_stop()
        if action in MOTIONS or action in POWER:
            return self._submit(action, self._validate(action, args))
        return None

    def _unavailable(self):
        if self.control is None:
            return "iNex motion backend is not configured"
        missing = self.control.motion_artifacts()
        return ("缺少宿主机上的运动所需文件：" + "、".join(missing)) if missing else None

    # Requests ------------------------------------------------------------

    def _validate(self, action, args):
        if args.get("confirm_move") is not True:
            raise ValueError("confirm_move=true is required for each motion or power request")
        if action in POWER:
            return {}  # the canvas may keep motion fields; power ignores them
        speed = args.get("speed")
        speed = self.default_speed if speed is None else speed
        if type(speed) is not int or not MIN_SPEED <= speed <= self.max_speed:
            raise ValueError(f"speed must be an integer between {MIN_SPEED} and {self.max_speed}")
        params = MOTIONS[action][0]
        # The canvas keeps hidden fields from other actions; read only this action's.
        given = {name: args[name] for name in params if args.get(name) is not None}
        if params == JOINTS and not given:
            raise ValueError(f"{action} requires at least one of j1..j4")
        if params != JOINTS and len(given) != len(params):
            raise ValueError(f"{action} requires {', '.join(params)}")
        if not all(map(finite, given.values())):
            raise ValueError("angles and height must be finite numbers")
        if "height" in given and not 0 <= given["height"] <= 100:
            raise ValueError("height must be between 0 and 100")
        return {**given, "speed": speed}

    def _submit(self, action, args):
        if self.control is None:
            raise RuntimeError("Helios iNex motion backend is not configured")
        context = None if self.notify is not None else completion_context()
        with self._lock:
            if not self._accepting:
                raise RuntimeError(f"{TOOL_NAME} is stopped")
            if self._job is not None:
                raise RuntimeError(f"another {TOOL_NAME} action is active ({self._job['action']})")
            if self._pool is None:
                self._pool = ThreadPoolExecutor(max_workers=1, thread_name_prefix="helios-waist")
            job = {"action": action, "args": args, "cancel": threading.Event(), "sent": threading.Event(),
                   "action_id": ActionId(f"rokae_helios_waist_{action}_{uuid4().hex}")}
            self._job = job
            self._pool.submit(self._run, job, context)
        return {"state": "running", "action_id": job["action_id"]}

    def request_stop(self):
        with self._lock:
            job = self._job
            if job is None:
                return {"state": "idle", "reason": "no_active_motion"}
            if job["action"] in POWER:
                return {"state": "running", "reason": "power actions cannot be interrupted"}
            job["cancel"].set()
        return {"state": "stopping", "action_id": job["action_id"]}

    def status(self):
        if self.control is None:
            return {"state": "unavailable", "reason": "iNex motion backend is not configured"}
        try:
            sample, snap, owner, limits = self.control.probe(PART)
        except Exception as exc:  # noqa: BLE001 - a probe timeout/unreachable HMI must not raise out of dispatch
            return {"state": "unavailable", "reason": f"iNex status unavailable: {type(exc).__name__}"}
        # Use the session's authoritative state classifier rather than re-deriving
        # it from raw snapshot fields. The old local rules disagreed with sample()
        # (e.g. system_state 0/4 read as ready while every motion would refuse),
        # so the dashboard could show ready while motion was impossible.
        if sample.state == "fault":
            # An unpowered body is a fault in the shared classifier; keep the
            # waist-specific, less alarming label for that one case. Use the
            # structured snapshot flag, not the wording of not_ready.
            state = "unpowered" if not snap["powered"] else "fault"
        elif sample.state == "running":
            state = "running"
        elif sample.not_ready:
            # Idle but refused for motion, e.g. robot_mode is not WholeBody(3)
            # or BodyOnly(4): never show ready while every motion would fail.
            state = "not_ready"
        else:
            state = "ready"
        with self._lock:
            active = self._job["action"] if self._job is not None else None
            accepting = self._accepting
        return {
            "state": state, **snap,
            "angles_deg": _rounded(sample.angles_deg), "speeds_deg_s": _rounded(sample.velocities_deg_s),
            "not_ready": sample.not_ready,
            "limits_deg": [[round(low, 3), round(high, 3)] for low, high in limits] if limits else None,
            "session": {key: owner.get(key) for key in ("held", "mine", "owner_name", "owner_remote")},
            "active_action": active, "accepting": accepting,
        }

    # Execution (one worker thread) ---------------------------------------

    def _run(self, job, context):
        try:
            result, status = self._execute(job), "completed"
        except Exception as exc:
            stopped = isinstance(exc, _Cancelled) or (job["cancel"].is_set() and not isinstance(exc, _StopFailed))
            result, status = {"reason": str(exc) or type(exc).__name__}, ("cancelled" if stopped else "error")
        # Agent Core must have the action_id before its completion arrives.
        job["sent"].wait(RESPONSE_WAIT_S)
        with self._lock:
            if self._job is job:
                self._job = None
        try:
            if self.notify is not None:
                self.notify(job["action_id"], status, result)
            else:
                post_completion(TOOL_NAME, job["action_id"], status, result, context)
        except Exception as exc:
            print(f"[helios {TOOL_NAME} ACP] {job['action_id']}: {exc}", flush=True)

    def _execute(self, job):
        action, args, cancel = job["action"], job["args"], job["cancel"]
        if cancel.is_set():
            raise _Cancelled("cancelled before start")
        if action in POWER:
            # Power-on must work on an unpowered body, so skip the ready check.
            self.control.acquire(PART, ready=False)
            work = lambda: self._power(POWER[action])  # noqa: E731
        else:
            self.control.acquire(PART)
            work = lambda: self._move(action, args, cancel)  # noqa: E731
        try:
            result = work()
        except BaseException:
            try:
                self.control.release(PART)
            except Exception as exc:
                print(f"[helios {TOOL_NAME}] release after failure: {exc}", flush=True)
            raise
        try:
            self.control.release(PART)
        except LeaseReleaseUnconfirmed as exc:
            # The motion or power change already happened; a server that skips
            # the release ack must not turn it into an error (seen on ms-1826).
            print(f"[helios {TOOL_NAME}] {exc}", flush=True)
            result = {**result, "release_warning": str(exc)}
        return result

    def _power(self, on):
        sample = self.control.power(PART, on)
        return {"reason": "powered_on" if on else "powered_off", "angles_deg": _rounded(sample.angles_deg)}

    def motion_timeout(self, delta, speed):
        """Twice the travel time at the nominal joint speed, plus 10 s, capped."""
        return min(self.max_timeout, 10 + 2 * delta / (self.nominal_speed * speed / 100))

    def _move(self, action, args, cancel):
        sample = self.control.ready_feedback(PART)
        limits = self.control.soft_limits(PART)
        target = waist_target(action, args, sample.angles_deg, self.leg_zero, self.leg_max)
        for name, goal, (low, high) in zip(JOINTS, target, limits):
            if not finite(goal) or not low <= goal <= high:
                raise ValueError(f"{name} target {goal:.3f} deg is outside soft limits [{low:.3f}, {high:.3f}]")
        delta = max(abs(goal - now) for goal, now in zip(target, sample.angles_deg))
        limit = self.max_delta[MOTIONS[action][1]]
        if delta > limit + 1e-6:
            raise ValueError(f"requested move {delta:.2f} deg exceeds the {limit:g} deg single-request limit")
        if delta <= self.tolerance:
            return {"reason": "already_at_target", "angles_deg": _rounded(sample.angles_deg)}
        if cancel.is_set():
            raise _Cancelled("cancelled before start")
        speed = args["speed"]
        try:
            self.control.move(PART, target, speed, cancel)
            result = self._wait_arrival(target, self.motion_timeout(delta, speed), cancel)
        except MotionNotSubmitted:
            raise
        except Exception as exc:
            # A submitted load or start may have taken effect: halt and clear the queue.
            try:
                self.control.stop(PART)
            except Exception as stop_error:
                raise _StopFailed(f"{exc}; stop not confirmed: {stop_error}") from exc
            raise
        return {**result, "target_deg": _rounded(target), "speed_percent": speed}

    def _wait_arrival(self, target, timeout, cancel):
        started = time.monotonic()
        deadline = started + timeout
        stable, settled_since = 0, None
        while True:
            if cancel.is_set():
                raise _Cancelled("motion interrupted")
            if time.monotonic() >= deadline:
                raise TimeoutError(f"waist motion did not finish within {timeout:.0f} s")
            sample = self.control.completion_feedback(PART)
            if sample.state == "fault":
                raise RuntimeError(sample.not_ready or "controller reported a fault")
            error = max(abs(actual - goal) for actual, goal in zip(sample.angles_deg, target))
            still = max(map(abs, sample.velocities_deg_s)) <= STATIONARY_SPEED_DEG_S
            if sample.state == "idle" and still and error <= self.tolerance:
                stable += 1
                if stable >= 2:
                    return {"reason": "target_reached", "angles_deg": _rounded(sample.angles_deg),
                            "max_error_deg": round(error, 4)}
            elif sample.state == "idle" and still:
                stable = 0
                now = time.monotonic()
                settled_since = settled_since or now
                grace = SETTLE_S if sample.motion_id is not None else START_GRACE_S
                if now - max(settled_since, started) >= grace:
                    raise RuntimeError(f"waist stopped {error:.2f} deg from target "
                                       f"(tolerance {self.tolerance:g} deg)")
            else:
                stable, settled_since = 0, None
            cancel.wait(0.05)
