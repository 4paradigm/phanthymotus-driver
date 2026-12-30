"""MCP card for closed-loop relative motion primitives on the Lynx M20."""

from __future__ import annotations

import json
import os
import ssl
import threading
import time
import urllib.request
import uuid

from common.vendor_runtime import action_schema, tool
from motion_primitives import (
    CONTROL_INTERVAL_S,
    DEFAULT_SPEED,
    DEFAULT_TIMEOUT_S,
    MAX_ANGLE_DEG,
    MAX_DISTANCE_M,
    MAX_SPEED,
    MAX_TIMEOUT_S,
    MAX_TOLERANCE_DEG,
    MAX_TOLERANCE_M,
    MIN_SPEED,
    MIN_TIMEOUT_S,
    MIN_TOLERANCE_DEG,
    MIN_TOLERANCE_M,
    MotionPrimitive,
    estop_active,
    imu_yaw,
    odometry_pose,
)


TOOL_NAME = "motion_primitives"
STANDING_STATES = (1, 17)
COMPLETION_TIMEOUT_S = MAX_TIMEOUT_S + 1.0


class ActionId(str):
    """Action id that asks the MCP runtime to call response_sent() after replying."""

    __slots__ = ()
    response_mark = "m20_motion_primitive_admitted"


def _post_acp_completion(action_id, status, result, tool_name):
    """POST one terminal result to Agent Core's ACP completion endpoint."""
    url = os.environ.get("AGENT_CORE_URL", "https://localhost:15678").rstrip("/")
    cafile = os.environ.get("AGENT_CORE_CA_CERT") or None
    context = ssl.create_default_context(cafile=cafile)
    if cafile is None and url.startswith(("https://localhost:", "https://127.0.0.1:")):
        context.check_hostname = False
        context.verify_mode = ssl.CERT_NONE
    payload = json.dumps({
        "action_id": action_id,
        "status": status,
        "result": result,
        "tool": tool_name,
        "ts": time.time(),
    }, ensure_ascii=False).encode()
    request = urllib.request.Request(
        url + "/api/acp/complete",
        data=payload,
        headers={"Content-Type": "application/json"},
        method="POST",
    )
    last_error = None
    for attempt in range(1, 4):
        try:
            with urllib.request.urlopen(request, timeout=3, context=context) as response:
                if not 200 <= response.status < 300:
                    raise RuntimeError(f"Agent Core returned HTTP {response.status}")
            return
        except Exception as exc:  # network errors must not kill the worker
            last_error = exc
            if attempt < 3:
                time.sleep(0.2 * attempt)
    raise RuntimeError(f"ACP completion failed after 3 attempts: {last_error}")


def _notify_acp_async(action_id, status, result, tool_name):
    def worker():
        try:
            _post_acp_completion(action_id, status, result, tool_name)
        except Exception as exc:
            print(
                f"[motion_primitives] ACP completion failed action_id={action_id} "
                f"status={status} error={str(exc)[:180]}",
                flush=True,
            )
    threading.Thread(target=worker, daemon=True, name=f"m20-primitive-acp-{action_id[:12]}").start()


class M20MotionPrimitivesPlugin:
    OWNER = "motion_primitives"

    def __init__(self, nodes):
        self.nodes = nodes
        self._lock = threading.Lock()
        self._task = None
        self._last = None
        self._response_events = {}

    def get_tools(self):
        schema = action_schema(
            {
                "move_distance": (
                    ["distance_m", "speed", "tolerance_m", "timeout_s"],
                    "沿当前朝向前进/后退指定距离；仅 M20 Pro（需要新鲜里程计闭环）",
                ),
                "turn_angle": (
                    ["angle_deg", "rate", "tolerance_deg", "timeout_s"],
                    "原地转向指定角度；用 IMU 偏航角闭环",
                ),
                "stop": ([], "停止当前原语并发送零速度"),
                "status": ([], "查询当前或最近一次原语状态"),
            },
            {
                "distance_m": {
                    "type": "number", "minimum": -MAX_DISTANCE_M, "maximum": MAX_DISTANCE_M,
                    "description": f"目标位移 [m]，正值沿当前朝向前进，负值后退；非零，范围 ±{MAX_DISTANCE_M:g}",
                },
                "angle_deg": {
                    "type": "number", "minimum": -MAX_ANGLE_DEG, "maximum": MAX_ANGLE_DEG,
                    "description": f"目标相对转角 [deg]，正值按 IMU 偏航角正方向；非零，范围 ±{MAX_ANGLE_DEG:g}",
                },
                "speed": {
                    "type": "number", "minimum": MIN_SPEED, "maximum": MAX_SPEED, "default": DEFAULT_SPEED,
                    "description": f"线速度归一化轴强度 [{MIN_SPEED}, {MAX_SPEED}]，不是 m/s",
                },
                "rate": {
                    "type": "number", "minimum": MIN_SPEED, "maximum": MAX_SPEED, "default": DEFAULT_SPEED,
                    "description": f"偏航速度归一化轴强度 [{MIN_SPEED}, {MAX_SPEED}]，不是 rad/s",
                },
                "tolerance_m": {
                    "type": "number", "minimum": MIN_TOLERANCE_M, "maximum": MAX_TOLERANCE_M, "default": 0.05,
                    "description": f"到位容差 [m]，范围 [{MIN_TOLERANCE_M}, {MAX_TOLERANCE_M}]",
                },
                "tolerance_deg": {
                    "type": "number", "minimum": MIN_TOLERANCE_DEG, "maximum": MAX_TOLERANCE_DEG, "default": 2.0,
                    "description": f"到位容差 [deg]，范围 [{MIN_TOLERANCE_DEG}, {MAX_TOLERANCE_DEG}]",
                },
                "timeout_s": {
                    "type": "number", "minimum": MIN_TIMEOUT_S, "maximum": MAX_TIMEOUT_S, "default": DEFAULT_TIMEOUT_S,
                    "description": f"超时 [s]；到时发送零速度并报错，范围 [{MIN_TIMEOUT_S}, {MAX_TIMEOUT_S}]",
                },
            },
        )
        schema["x-completion"] = {"actions": ["move_distance", "turn_angle"], "timeout": COMPLETION_TIMEOUT_S}
        schema["x-hooks"] = {
            "on_interrupt_motion": {"action": "stop"},
            "on_interrupt_all": {"action": "stop"},
        }
        return [tool(
            TOOL_NAME, "actuator",
            "山猫 M20 相对运动原语：定距前进/后退与定角转向的闭环控制，独立持有运动流并在到位、超时、急停或传感器失效时停止",
            schema,
        )]

    def start(self):
        pass

    def stop(self):
        self._cancel("driver_shutdown")
        try:
            self.nodes.stop_owned_velocity(self.OWNER, "driver_shutdown")
        except Exception:
            pass

    def response_sent(self, action_id):
        with self._lock:
            event = self._response_events.pop(action_id, None)
        if event is not None:
            event.set()

    def dispatch(self, action, args):
        if action == "start":
            return {"state": "ready"}
        if action == "info":
            return {"state": "ready"}
        if action == "status":
            return self._status_result()
        if action == "stop":
            return self._cancel("command")
        if action in ("move_distance", "turn_angle"):
            return self._start(action, args)
        raise ValueError(f"unsupported motion_primitives action: {action}")

    def _fresh(self, key, max_age=0.3):
        getter = getattr(self.nodes, "fresh_stream_value", None)
        if getter is None:
            return None, None
        return getter(key, max_age)

    def _check_standing(self):
        motion, _ = self._fresh("motion_info", 1.0)
        state = None
        if isinstance(motion, dict):
            data = motion.get("data") or {}
            state = (data.get("motion_state") or {}).get("state")
        if state not in STANDING_STATES:
            raise ValueError(
                f"robot must be standing before a motion primitive (motion_state={state})"
            )

    def _check_estop(self):
        estop, _ = self._fresh("hard_estop", 0.5)
        if estop_active(estop):
            raise ValueError("hard emergency stop is active")

    def _sample(self, action):
        if action == "move_distance":
            odom, _ = self._fresh("odometry")
            return odometry_pose(odom)
        imu, _ = self._fresh("imu")
        yaw = imu_yaw(imu)
        if yaw is not None:
            return yaw
        if getattr(self.nodes, "is_pro", False):
            odom, _ = self._fresh("odometry")
            pose = odometry_pose(odom)
            if pose is not None:
                return pose[2]
        return None

    def _start(self, action, args):
        if action == "move_distance" and not getattr(self.nodes, "is_pro", False):
            raise ValueError("move_distance requires M20 Pro odometry; the Standard variant has no /ODOM stream")
        if action == "move_distance":
            controller = MotionPrimitive(
                action,
                distance_m=args.get("distance_m"),
                speed=args.get("speed", DEFAULT_SPEED),
                tolerance=args.get("tolerance_m"),
                timeout_s=args.get("timeout_s", DEFAULT_TIMEOUT_S),
            )
        else:
            controller = MotionPrimitive(
                action,
                angle_deg=args.get("angle_deg"),
                speed=args.get("rate", DEFAULT_SPEED),
                tolerance=args.get("tolerance_deg"),
                timeout_s=args.get("timeout_s", DEFAULT_TIMEOUT_S),
            )
        self._check_standing()
        self._check_estop()
        sample = self._sample(action)
        if sample is None:
            raise ValueError(
                "fresh odometry is unavailable; wait for /ODOM before move_distance"
                if action == "move_distance"
                else "a fresh IMU orientation is unavailable; wait for /IMU before turn_angle"
            )
        action_id = ActionId(f"m20_motion_{action}_{uuid.uuid4().hex[:10]}")
        now = time.monotonic()
        task = {
            "id": action_id,
            "action": action,
            "controller": controller,
            "started": now,
            "deadline": now + controller.timeout_s,
            "wake": threading.Event(),
            "done": threading.Event(),
            "cancelled": False,
            "stop_reason": None,
            "response_sent": threading.Event(),
        }
        with self._lock:
            if self._task is not None:
                raise ValueError(f"another motion primitive is running: {self._task['id']}")
            self._task = task
            self._response_events[action_id] = task["response_sent"]
        try:
            self.nodes.stop_owned_velocity(self.OWNER, "primitive_restart")
            self.nodes.start_owned_velocity(self.OWNER, dict(controller.command), controller.timeout_s + 2.0)
            controller.begin(sample, now)
        except Exception as exc:
            with self._lock:
                if self._task is task:
                    self._task = None
                self._response_events.pop(action_id, None)
            try:
                self.nodes.stop_owned_velocity(self.OWNER, "primitive_start_failed")
            except Exception:
                pass
            raise ValueError(f"motion stream unavailable: {exc}") from exc
        threading.Thread(
            target=self._run, args=(task,), daemon=True, name=f"m20-primitive-{action_id[-10:]}"
        ).start()
        return {
            "state": "accepted",
            "action": action,
            "action_id": action_id,
            "timeout_s": controller.timeout_s,
            "requested": controller.status(now)["requested"],
            "remaining": controller.status(now)["remaining"],
            "unit": controller.status(now)["unit"],
            "tolerance": controller.status(now)["tolerance"],
        }

    def _run(self, task):
        controller = task["controller"]
        try:
            while True:
                now = time.monotonic()
                if task["cancelled"]:
                    self._finish(task, "cancelled", self._result(task, now, "cancelled", None, task["stop_reason"]), stop=True)
                    return
                if now >= task["deadline"]:
                    self._finish(
                        task, "error",
                        self._result(task, now, "error", "TIMEOUT", "timeout before reaching the target"),
                        stop=True,
                    )
                    return
                estop, _ = self._fresh("hard_estop", 0.5)
                if estop_active(estop):
                    self._finish(
                        task, "error",
                        self._result(task, now, "error", "HARD_ESTOP", "hard emergency stop is active"),
                        stop=True,
                    )
                    return
                sample = self._sample(task["action"])
                if sample is None:
                    self._finish(
                        task, "error",
                        self._result(task, now, "error", "SENSOR_STALE", "pose feedback is stale or unavailable"),
                        stop=True,
                    )
                    return
                command = controller.update(sample, now)
                if controller.phase == "completed":
                    self._finish(task, "completed", self._result(task, now, "completed", None, "target_reached"), stop=True)
                    return
                if controller.phase == "failed":
                    self._finish(
                        task, "error",
                        self._result(task, now, "error", controller.failure_code or "FAILED", controller.reason),
                        stop=True,
                    )
                    return
                if not self.nodes.update_owned_velocity(self.OWNER, command):
                    if task["cancelled"]:
                        status, code, message = "cancelled", None, task["stop_reason"]
                    else:
                        status, code, message = "cancelled", "STREAM_PREEMPTED", "motion stream was replaced or expired"
                    self._finish(task, status, self._result(task, now, status, code, message), stop=False)
                    return
                task["wake"].wait(CONTROL_INTERVAL_S)
        except Exception as exc:
            try:
                self._finish(
                    task, "error",
                    self._result(task, time.monotonic(), "error", "INTERNAL_ERROR", str(exc)),
                    stop=True,
                )
            except Exception:
                pass

    def _result(self, task, now, state, code, message):
        controller = task["controller"]
        if state in ("error", "cancelled") and controller.phase not in ("completed", "failed", "cancelled"):
            controller.phase = "cancelled" if state == "cancelled" else "failed"
            controller.failure_code = code
            controller.reason = message or code
            controller.finished_at = now
            controller.command = {"X": 0.0, "Y": 0.0, "Z": 0.0, "Roll": 0.0, "Pitch": 0.0, "Yaw": 0.0}
        status = controller.status(now)
        result = {"state": state, "action_id": task["id"], **status}
        if code:
            result["code"] = code
        if message:
            result["message"] = message
        return result

    def _finish(self, task, status, result, *, stop):
        if stop:
            try:
                self.nodes.stop_owned_velocity(self.OWNER, f"primitive_{status}")
            except Exception as exc:
                result = {**result, "stop_error": str(exc)}
        with self._lock:
            if self._task is task:
                self._task = None
            self._last = result
        task["done"].set()
        event = task["response_sent"]

        def notify():
            event.wait(timeout=2.0)
            with self._lock:
                self._response_events.pop(task["id"], None)
            _notify_acp_async(task["id"], status, result, TOOL_NAME)

        threading.Thread(target=notify, daemon=True, name=f"m20-primitive-notify-{task['id'][-10:]}").start()

    def _status_result(self):
        with self._lock:
            task = self._task
            last = self._last
        if task is not None:
            now = time.monotonic()
            return self._result(task, now, "running", None, None)
        if last is not None:
            return last
        return {"state": "idle"}

    def _cancel(self, reason):
        with self._lock:
            task = self._task
            if task is None:
                try:
                    self.nodes.stop_owned_velocity(self.OWNER, f"primitive_{reason}")
                except Exception:
                    pass
                return {"state": "idle"}
            task["cancelled"] = True
            task["stop_reason"] = reason
            wake = task["wake"]
        wake.set()
        try:
            self.nodes.stop_owned_velocity(self.OWNER, f"primitive_{reason}")
        except Exception:
            pass
        task["done"].wait(timeout=1.0)
        with self._lock:
            last = self._last
        return last if last is not None else {"state": "cancelled", "action_id": task["id"]}
