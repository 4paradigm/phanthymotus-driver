"""Helios arm control card with an explicit controller boundary."""

from __future__ import annotations

from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass
import json
import math
from operator import itemgetter
import os
import ssl
import threading
import time
from typing import Protocol
from urllib.request import Request, urlopen
from uuid import uuid4

from common.vendor_runtime import action_schema, tool


TOOL_NAME = "arm_control"
ANGLES = tuple(f"joint{i}_deg" for i in range(1, 8))
OFFSETS = tuple(f"joint{i}_offset_deg" for i in range(1, 8))
MOVES = ("move_j", "rel_joint_mov_j")
ACTIONS = (*MOVES, "reset", "stop_motion", "pause", "resume")
DEFAULT_VELOCITY = 10
# Display defaults verified against the Helios-2.1 iNex SDK and motion_params.yaml.
DISPLAY_SOFT_LIMITS_DEG = ((-178, 178), (-120, 120), (-178, 178), (-60, 145),
                           (-178, 178), (-60, 60), (-90, 90))
RESET_TARGETS_DEG = {
    "right": (-90, 90, 0, 0, 0, 0, 0),
    "left": (90, 90, 0, 0, 0, 0, 0),
}
STATIONARY_SPEED_DEG_S = 0.1
TARGET_SETTLE_S = 1.0
RESPONSE_WAIT_S = 5.0


class ActionId(str):
    """Opt in to the MCP handler's response_sent hook while serializing as a string."""

    __slots__ = ()
    response_mark = "helios_arm_control_action"


@dataclass(frozen=True)
class Feedback:
    sequence: int
    received_at: float  # time.monotonic() at receipt of new controller feedback
    angles_deg: tuple[float, ...]
    velocities_deg_s: tuple[float, ...]
    state: str  # idle, running, paused, or fault
    motion_id: str | None = None  # identity of the controller task, retained at arrival
    not_ready: str | None = None


class MotionNotSubmitted(RuntimeError):
    """The adapter failed before sending a waypoint load or motion command."""


class LeaseReleaseUnconfirmed(RuntimeError):
    """The iNex server did not acknowledge session/release in time.

    The controller raises it only after every local resource is closed and the
    connection is gone, so it is not a failure of the action that used the
    lease. If the HMI still retains the lease, the next acquire is refused with
    "iNex control is already owned".
    """


def _with_release_warning(result, warning):
    """Attach an unconfirmed lease release to a completed result without failing it."""
    return {**result, "release_warning": warning} if warning else result


class _MotionInterrupted(RuntimeError):
    """A queued request interrupted the current action."""


class JointController(Protocol):
    """Bounded vendor adapter. Owns the iNex lease, interlocks and SDK units.

    Acquire without taking control from an existing owner. Retain the lease across
    pause/resume, and reject native operations the installed SDK cannot implement.
    All methods, including feedback and release, must have bounded I/O. Feedback
    must distinguish new samples and correlate them with the submitted task.
    Release closes the local session even if relinquishing ownership fails.
    """

    def acquire(self, side: str) -> None: ...
    def release(self, side: str) -> None: ...
    def feedback(self, side: str) -> Feedback: ...
    def completion_feedback(self, side: str) -> Feedback: ...
    def ready_feedback(self, side: str) -> Feedback: ...
    def soft_limits(self, side: str, target_side: str | None = None) -> tuple[tuple[float, float], ...]: ...
    def move(self, side: str, target: tuple[float, ...], velocity: int,
             cancel: threading.Event | None = None) -> str: ...
    def pause(self, side: str) -> None: ...
    def resume(self, side: str) -> str: ...
    def stop(self, side: str) -> None: ...
    def motion_artifacts(self) -> list[str]: ...


def finite(value):
    try:
        return type(value) in (int, float) and math.isfinite(value)
    except OverflowError:
        return False


def completion_context():
    """TLS context trusting the mounted Agent Core certificate for ACP callbacks."""
    ca = os.environ.get("AGENT_CORE_CA_CERT")
    if not ca:
        raise RuntimeError("AGENT_CORE_CA_CERT is required for motion completion callbacks")
    context = ssl.create_default_context(cafile=ca)
    # Agent Core's self-signed certificate has no SAN. Trust the mounted certificate.
    context.check_hostname = False
    return context


def post_completion(tool_name, action_id, status, result, context):
    """POST one ACP completion and require Agent Core to acknowledge this action_id."""
    if context is None:
        raise RuntimeError("AGENT_CORE_CA_CERT is required for completion callbacks")
    url = os.environ.get("AGENT_CORE_URL", "https://localhost:15678").rstrip("/")
    if not url.startswith("https://"):
        raise ValueError("Agent Core completion URL must use HTTPS")
    payload = {"action_id": action_id, "status": status, "result": result, "tool": tool_name, "ts": time.time()}
    request = Request(url + "/api/acp/complete", data=json.dumps(payload).encode(),
                      headers={"Content-Type": "application/json"}, method="POST")
    for attempt in range(3):
        try:
            with urlopen(request, timeout=5, context=context) as response:
                acknowledgement = json.load(response)
            if acknowledgement.get("ok") is not True or acknowledgement.get("action_id") != action_id:
                raise RuntimeError("Agent Core did not acknowledge this action_id")
            return
        except Exception:
            if attempt == 2:
                raise
            time.sleep(0.2)


def requested_axes(action, args):
    fields = ANGLES if action == "move_j" else OFFSETS
    # The canvas retains populated inputs when a different action hides them.
    values = tuple(args.get(field) for field in fields)
    if all(value is None for value in values):
        raise ValueError(f"{action} requires at least one joint value from {fields[0]} through {fields[-1]}")
    if any(value is not None and not finite(value) for value in values):
        raise ValueError("joint angles and offsets must be finite numbers in degrees")
    return values


def joint_target(action, args, actual, limits):
    values = requested_axes(action, args)
    if len(actual) != 7 or len(limits) != 7:
        raise ValueError("seven actual joint angles and soft limits are required")
    target = []
    for index, (value, current, pair) in enumerate(zip(values, actual, limits), 1):
        low, high = pair
        if not all(map(finite, (current, low, high))) or low >= high:
            raise ValueError(f"joint {index}: invalid controller feedback or soft limit")
        goal = current if value is None else (value if action == "move_j" else current + value)
        if not finite(goal) or not low <= goal <= high:
            raise ValueError(f"joint {index}: final target exceeds controller soft limits")
        target.append(goal)
    return tuple(target)


class HeliosJointMove:
    PREFIX = TOOL_NAME

    def __init__(self, config, controller: JointController | None = None, notify=None):
        settings = config.get("joint_move", {})
        self.timeout = settings.get("motion_timeout_s", 300)
        self.tolerance = settings.get("target_tolerance_deg", 0.5)
        self.max_age = settings.get("feedback_max_age_s", 1.0)
        for name, value, maximum in (("motion_timeout_s", self.timeout, 300),
                                     ("target_tolerance_deg", self.tolerance, 1),
                                     ("feedback_max_age_s", self.max_age, 2)):
            if not finite(value) or not 0 < value <= maximum:
                raise ValueError(f"invalid joint_move.{name}")
        self.control = controller
        self.notify = notify
        self._lock = threading.Lock()
        self._pool = None
        self._receipts = None
        self._job = None
        self._responses = {}
        self._accepting = False
        self._side = None
        self._target = None
        self._paused_id = None
        self._motion_id = None
        self._needs_stop = False

    def get_tool(self):
        limits = [f"左/右臂软限位 {low}° 至 {high}°" for low, high in DISPLAY_SOFT_LIMITS_DEG]
        schema = action_schema({
            "info": ([], "查看关节运动卡功能、参数和单位说明"),
            "move_j": (["side", *ANGLES, "velocity", "detect_collision", "confirm_move"],
                       "绝对关节角度（度），留空保持实际角度，至少填写一轴；加速度由珞石控制器配置决定"),
            "rel_joint_mov_j": (["side", *OFFSETS, "velocity", "detect_collision", "confirm_move"],
                                "相对关节角度（度），留空按 0，最终目标须在软限位内；加速度由珞石控制器配置决定"),
            "reset": (["confirm_move"],
                      "以 10% 速度复位双臂，先右臂 (-90°, 90°, 0°, 0°, 0°, 0°, 0°)，"
                      "到位停稳后再左臂 (90°, 90°, 0°, 0°, 0°, 0°, 0°)。"
                      "复位使用固定参数，画布保留的选臂、关节和速度值不影响本次复位"),
            "stop_motion": (["side", "confirm_move"], "停止运动并确认停稳；留空停止当前动作；不下使能"),
            "pause": (["side", "confirm_move"], "暂停当前运动并确认停稳"),
            "resume": (["side", "confirm_move"], "继续已暂停且仍可恢复的同一任务"),
            "start": ([], "启动关节运动卡，不发送运动指令"),
            "stop": ([], "停用卡片，已接受的动作继续执行；物理停动请使用 stop_motion"),
            "config": ([], "确认卡片配置"),
        }, {
            "side": {"type": "string", "enum": ["left", "right"], "description": "选择一条手臂"},
            **{field: {"type": "number", "description": f"J{i} 绝对角度（度），留空保持当前角度。{limit}"}
               for i, (field, limit) in enumerate(zip(ANGLES, limits), 1)},
            **{field: {"type": "number", "description": f"J{i} 相对偏移（度），留空按 0。最终角度须符合{limit}"}
               for i, (field, limit) in enumerate(zip(OFFSETS, limits), 1)},
            "velocity": {"type": "integer", "minimum": 1, "maximum": 100, "default": DEFAULT_VELOCITY,
                         "description": "速度比例 1–100%，留空为 10%；加速度由珞石控制器配置决定"},
            "detect_collision": {"type": "boolean", "default": False,
                                 "description": "越疆安全皮肤选项；珞石不接受开启请求，不更改原厂保护配置"},
            "confirm_move": {"type": "boolean", "description": "必须手动输入 true，确认本次运动操作"},
        })
        schema["x-completion"] = {"actions": list(ACTIONS), "timeout": len(RESET_TARGETS_DEG) * (self.timeout + 45)}
        schema["x-hooks"] = {"on_interrupt_motion": {"action": "stop_motion", "params": {"confirm_move": True}}}
        schema["x-is-dangerous"] = True
        schema["x-resource"] = "arm"
        description = "Helios 单臂七轴绝对/相对角度运动、停止、暂停、继续与双臂复位（度）"
        if self.control is None:
            description += "；当前未接入 iNex 运动后端"
        return tool(TOOL_NAME, "actuator", description, schema)

    def start(self):
        # Bundle startup must never open an iNex session or send a command.
        with self._lock:
            self._accepting = True

    def stop(self):
        # Process shutdown is distinct from the canvas lifecycle action.
        with self._lock:
            self._accepting = False
            pool, self._pool = self._pool, None
            if self._job is not None:
                self._job["interrupted_by"] = "shutdown"
                self._job["cancel"].set()
            if pool is not None:
                pool.submit(self._shutdown_motion)
        if pool is not None:
            pool.shutdown(wait=True)
        if self._receipts is not None:
            self._receipts.shutdown(wait=True)
            self._receipts = None

    def dispatch(self, action, args):
        if action in ("info", TOOL_NAME):
            return self.get_tool()
        if action == "start":
            self.start()
            if self.control is None:
                return {"state": "unavailable", "reason": "iNex joint-motion adapter is not configured"}
            # The vendor SDK and the machine ID belong to the robot, not to the
            # image, so a host without them still runs every other card. Say
            # which artefact is missing here rather than only when somebody
            # requests a motion and the native session cannot open.
            missing = self._missing_artifacts()
            if missing:
                return {"state": "unavailable",
                        "reason": "缺少宿主机上的运动所需文件：" + "、".join(missing)}
            return {"state": "ready"}
        if action == "config":
            return {"state": "configured"}
        if action == "stop":
            with self._lock:
                self._accepting = False
            return {"state": "idle"}
        if action not in ACTIONS:
            return None
        return self._start_action(action, args)

    def _missing_artifacts(self):
        probe = getattr(self.control, "motion_artifacts", None)
        if probe is None:
            return []
        try:
            return list(probe())
        except Exception as exc:                              # noqa: BLE001
            return [f"artefact probe failed: {exc}"]

    def response_sent(self, action_id):
        """Allow the receipt for this action to be posted after the MCP reply."""
        with self._lock:
            event = self._responses.get(action_id)
            if event is not None:
                event.set()

    def _start_action(self, action, args):
        if args.get("confirm_move") is not True:
            raise ValueError("confirm_move=true is required for each motion request")
        if action in MOVES:
            requested_axes(action, args)
            if "acceleration" in args:
                raise ValueError("per-move acceleration is unsupported; Helios uses controller configuration")
            velocity = args.get("velocity", DEFAULT_VELOCITY)
            if type(velocity) is not int or not 1 <= velocity <= 100:
                raise ValueError("velocity must be an integer between 1 and 100")
            if args.get("detect_collision", False) is not False:
                raise ValueError("Dobot SafeSkin is not supported on Helios")
        elif action == "reset":
            # The canvas can send hidden fields from a previous single-arm action.
            canvas_fields = {"side", *ANGLES, *OFFSETS, "velocity", "detect_collision"}
            unexpected = sorted(args.keys() - canvas_fields - {"confirm_move", "_tool_name"})
            if unexpected:
                raise ValueError(f"reset received unsupported fields: {', '.join(unexpected)}")
            detect_collision = args.get("detect_collision")
            if detect_collision is not None and detect_collision is not False:
                raise ValueError("Dobot SafeSkin is not supported on Helios")
        if self.control is None:
            raise RuntimeError("Helios iNex joint-motion adapter is not configured")
        try:
            context = None if self.notify is not None else completion_context()
        except (OSError, RuntimeError):
            if action != "stop_motion":
                raise
            context = None  # A missing callback certificate must not block a stop.
        with self._lock:
            # A lifecycle stop still allows an explicit physical stop on the
            # existing worker. Process shutdown detaches the worker itself.
            if not self._accepting and (action != "stop_motion" or self._pool is None):
                raise RuntimeError(f"{TOOL_NAME} is stopped")
            prior = self._job
            side = next(iter(RESET_TARGETS_DEG)) if action == "reset" else args.get("side")
            if side is None and action == "stop_motion":
                side = prior["side"] if prior is not None else self._side
            if side not in ("left", "right"):
                raise ValueError("side must be left or right")
            if prior is not None and (prior["side"] != side or action not in ("pause", "stop_motion") or
                                      (action == "pause" and prior["action"] not in (*MOVES, "resume")) or
                                      prior["action"] == "stop_motion"):
                raise RuntimeError(f"another {TOOL_NAME} action is active")
            if self._side is not None and (side != self._side or action in (*MOVES, "reset")):
                raise RuntimeError("an arm operation already owns the controller")
            if action == "resume" and self._paused_id is None:
                raise RuntimeError("no confirmed paused motion to resume")
            if action == "pause" and prior is None:
                raise RuntimeError("no active motion to pause")
            if action == "stop_motion" and prior is None and self._side is None:
                raise RuntimeError(f"no {TOOL_NAME} operation to stop")
            if self._pool is None:
                self._pool = ThreadPoolExecutor(max_workers=1, thread_name_prefix="helios-joint-move")
                self._receipts = ThreadPoolExecutor(max_workers=1, thread_name_prefix="helios-joint-acp")
            action_id = ActionId(f"rokae_helios_{action}_{uuid4().hex}")
            job = {"action": action, "side": side, "cancel": threading.Event(),
                   "action_id": action_id}
            if prior is not None:
                prior["interrupted_by"] = action
                prior["cancel"].set()
            self._job = job
            self._pool.submit(self._run, job, dict(args), context)
            # _run must take this lock before handing off its completion.
            self._responses[action_id] = threading.Event()
        return {"state": "running", "action_id": action_id}

    def _sample(self, side, read_feedback=None):
        if read_feedback is None:
            read_feedback = self.control.feedback
        sample = read_feedback(side)
        age = time.monotonic() - sample.received_at
        if not math.isfinite(age) or not 0 <= age <= self.max_age or type(sample.sequence) is not int:
            raise RuntimeError("fresh joint feedback unavailable")
        if (len(sample.angles_deg) != 7 or len(sample.velocities_deg_s) != 7 or
                not all(map(finite, (*sample.angles_deg, *sample.velocities_deg_s)))):
            raise RuntimeError("invalid seven-axis feedback")
        return sample

    def _monitor(self, side, baseline, expected, cancel, *, target=None, motion_id=None):
        deadline = time.monotonic() + (self.timeout if target is not None else min(5, self.timeout))
        stable = 0
        settle_until = None
        read_feedback = self.control.completion_feedback if target is not None else self.control.feedback
        while not cancel.is_set() and time.monotonic() < deadline:
            sample = self._sample(side, read_feedback)
            if sample.state == "fault" and expected != "stopped":
                raise RuntimeError("controller reported a fault")
            if sample.sequence > baseline:
                baseline = sample.sequence
                still = max(map(abs, sample.velocities_deg_s)) <= STATIONARY_SPEED_DEG_S
                matching = sample.state == expected and (motion_id is None or sample.motion_id == motion_id)
                if expected == "stopped":
                    matching = sample.state in ("idle", "fault") and sample.motion_id is None
                result = {"reason": expected}
                if matching and target is not None:
                    now = time.monotonic()
                    if settle_until is None:
                        settle_until = now + TARGET_SETTLE_S
                    axis, error = max(
                        enumerate(abs(actual - goal) for actual, goal in zip(sample.angles_deg, target)),
                        key=itemgetter(1),
                    )
                    matching = error <= self.tolerance
                    if not matching and still and now >= settle_until:
                        raise RuntimeError(
                            f"motion ended before reaching the requested joint target. "
                            f"{side} J{axis + 1} target {target[axis]:.3f} deg, "
                            f"actual {sample.angles_deg[axis]:.3f} deg, "
                            f"error {error:.3f} deg > {self.tolerance:g} deg"
                        )
                    result = {"reason": "target_reached", "max_error_deg": error}
                else:
                    settle_until = None
                stable = stable + 1 if matching and still else 0
                if stable >= 2:
                    return result
            cancel.wait(0.05)
        if cancel.is_set():
            raise _MotionInterrupted("motion interrupted")
        raise TimeoutError("did not receive fresh feedback confirming the requested terminal state")

    def _release(self, side):
        """Return the lease. A server that skips the release ack is only a warning."""
        try:
            self.control.release(side)
        except LeaseReleaseUnconfirmed as exc:
            print(f"[helios {TOOL_NAME}] {exc}", flush=True)
            return str(exc)
        finally:
            with self._lock:
                self._side = self._target = self._paused_id = self._motion_id = None
                self._needs_stop = False

    def _stop_owned(self, side, cancel):
        # Once stopping has been requested, never allow the old task to resume,
        # even if the cancellation or its confirmation fails.
        with self._lock:
            self._motion_id = self._paused_id = None
        # A feedback failure should not prevent issuing stop, but such a reply
        # cannot be verified as stopped until feedback is available again.
        try:
            baseline = self._sample(side).sequence
        except Exception:
            baseline = None
        self.control.stop(side)
        if baseline is None:
            baseline = self._sample(side).sequence
        result = self._monitor(side, baseline, "stopped", cancel)
        return _with_release_warning(result, self._release(side))

    def _acquire(self, side):
        self.control.acquire(side)
        with self._lock:
            self._side = side

    def _finish_move(self, side, sample, motion_id, cancel):
        if not isinstance(motion_id, str) or not motion_id:
            raise RuntimeError("controller did not identify the motion")
        result = self._monitor(side, sample.sequence, "idle", cancel, target=self._target, motion_id=motion_id)
        return _with_release_warning(result, self._release(side))

    def _move_owned(self, action, side, args, cancel):
        limits = self.control.soft_limits(side)
        sample = self._sample(side, self.control.ready_feedback)
        if sample.not_ready:
            raise RuntimeError(sample.not_ready)
        if sample.state != "idle" or max(map(abs, sample.velocities_deg_s)) > STATIONARY_SPEED_DEG_S:
            raise RuntimeError("arm is not stationary and idle")
        target = joint_target(action, args, sample.angles_deg, limits)
        if cancel.is_set():
            raise _MotionInterrupted("motion interrupted")
        if target == sample.angles_deg:
            return _with_release_warning({"reason": "already_at_target", "max_error_deg": 0}, self._release(side))
        self._target = target
        # A timeout from submission does not prove the command was rejected.
        self._needs_stop = True
        try:
            motion_id = self.control.move(side, target, args.get("velocity", DEFAULT_VELOCITY), cancel)
        except MotionNotSubmitted:
            self._needs_stop = False
            raise
        self._motion_id = motion_id
        return self._finish_move(side, sample, motion_id, cancel)

    def _reset(self, job):
        cancel = job["cancel"]
        arms = {}
        for side, target in RESET_TARGETS_DEG.items():
            with self._lock:
                if cancel.is_set():
                    raise _MotionInterrupted("motion interrupted")
                job["side"] = side
            self._acquire(side)
            if side == "right":
                # The lease is robot-wide and allows reading both sets of limits.
                # Verify the left target before submitting a right-arm motion.
                left_target = RESET_TARGETS_DEG["left"]
                try:
                    limits = self.control.soft_limits(side, "left")
                    joint_target("move_j", dict(zip(ANGLES, left_target)), left_target, limits)
                except (RuntimeError, ValueError) as exc:
                    raise RuntimeError(f"left arm reset precheck: {exc}") from exc
            arms[side] = self._move_owned("move_j", side, dict(zip(ANGLES, target)), cancel)
        return {"reason": "reset_complete", "arms": arms}

    def _execute(self, job, args):
        action, side, cancel = job["action"], job["side"], job["cancel"]
        if cancel.is_set():
            raise _MotionInterrupted("motion interrupted")
        if action == "stop_motion":
            return self._stop_owned(side, cancel) if self._side == side else {"reason": "no_active_motion"}
        if action == "reset":
            return self._reset(job)
        if action in MOVES:
            self._acquire(side)
            return self._move_owned(action, side, args, cancel)
        if action == "pause":
            if not self._motion_id or self._side != side:
                raise RuntimeError("no submitted motion to pause")
            sample = self._sample(side, self.control.completion_feedback)
            if sample.state == "paused" and sample.motion_id == self._paused_id == self._motion_id:
                return {"reason": "paused"}
            if sample.state != "running" or sample.motion_id != self._motion_id:
                raise RuntimeError("the submitted motion is no longer running")
            self.control.pause(side)
            result = self._monitor(side, sample.sequence, "paused", cancel, motion_id=self._motion_id)
            self._paused_id = self._motion_id
            return result

        sample = self._sample(side)
        if sample.state != "paused" or sample.motion_id != self._paused_id:
            raise RuntimeError("the paused controller task is no longer resumable")
        motion_id = self.control.resume(side)
        self._paused_id = None
        self._motion_id = motion_id
        return self._finish_move(side, sample, motion_id, cancel)

    def _run(self, job, args, context):
        action, cancel = job["action"], job["cancel"]
        try:
            result = self._execute(job, args)
            status = "completed"
        except Exception as exc:
            side = job["side"]
            with self._lock:
                interrupted_by = job.get("interrupted_by")
            interrupted = isinstance(exc, _MotionInterrupted)
            stop_queued = interrupted_by in ("stop_motion", "shutdown")
            status = "cancelled" if interrupted or stop_queued else "error"
            result = {"reason": str(exc) or type(exc).__name__}
            if action == "reset":
                result["active_side"] = side
            if self._side == side and action != "stop_motion":
                # A queued pause needs the identified controller task and its lease.
                # Any fault or unacknowledged start still needs normal stop cleanup.
                pause_handoff = interrupted_by == "pause" and interrupted and self._motion_id is not None
                if not self._needs_stop:
                    try:
                        self._release(side)
                    except Exception as release_error:
                        result["release_error"] = str(release_error)
                elif not stop_queued and not pause_handoff:
                    try:
                        self._stop_owned(side, threading.Event())
                    except Exception as stop_error:
                        result["stop_error"] = str(stop_error)
        finally:
            with self._lock:
                if self._job is job:
                    self._job = None
        self._receipts.submit(self._deliver, job["action_id"], status, result, context)

    def _deliver(self, action_id, status, result, context):
        # An action can finish before Core receives the ID from tools/call.
        with self._lock:
            event = self._responses[action_id]
        if not event.wait(RESPONSE_WAIT_S):
            print(f"[helios {TOOL_NAME} ACP] {action_id}: MCP response hook timed out; posting completion", flush=True)
        with self._lock:
            self._responses.pop(action_id)
        try:
            self._complete(action_id, status, result, context)
        except Exception as exc:
            print(f"[helios {TOOL_NAME} ACP] {action_id}: {exc}", flush=True)

    def _shutdown_motion(self):
        if self._side is not None:
            try:
                self._stop_owned(self._side, threading.Event())
            except Exception as exc:
                print(f"[helios {TOOL_NAME}] shutdown did not confirm stop: {exc}", flush=True)

    def _complete(self, action_id, status, result, context):
        if self.notify is not None:
            self.notify(action_id, status, result)
            return
        post_completion(TOOL_NAME, action_id, status, result, context)
