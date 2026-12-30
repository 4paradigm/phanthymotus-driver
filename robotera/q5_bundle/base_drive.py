"""Q5 direct base-drive velocity control card.

This card publishes finite-duration TwistStamped commands via the shared
publisher subprocess in `base_command.py` (rmw_cyclonedds_cpp / Domain 211).  The deployed Q5 base
controller accepts the verified direct stream (empty frame id, zero timestamp,
10 Hz); the similarly shaped FastDDS remote-control stream is not a direct SDK
route.

The parent process stays untouched so the base publisher cannot block sensor
or media callbacks.
"""

from __future__ import annotations

import math
import threading
import time

from base_command import (
    BaseCommandRouter,
    MAX_ANGULAR_Z_RADPS,
    MAX_LINEAR_X_MPS,
    TOPIC,
    create_base_router,
    warn_on_mismatch,
)
from control_contract import q5_active_status, q5_is_control_ready
from q5_acp import notify as _acp_notify

CARD = "base_drive"
TYPE = "actuator"
DESC = "Q5 底盘速度控制：前进、后退、左转、右转与高级速度组合；每次动作自动停车"


def _failure(code: str, message: str, **details) -> dict:
    return {
        "ok": False,
        "code": code,
        "message": message,
        "details": details,
    }


def _number(value, field: str):
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"{field} must be a number")
    value = float(value)
    if not math.isfinite(value):
        raise ValueError(f"{field} must be finite")
    return value


# ── Plugin ───────────────────────────────────────────────────────────────────

class Plugin:
    def __init__(self, plugin_config, namespace, executor, client,
                 router: BaseCommandRouter | None = None):
        self._client = client
        self._max_linear = float(plugin_config.get("max_linear_x_mps", MAX_LINEAR_X_MPS))
        self._max_angular = float(plugin_config.get("max_angular_z_radps", MAX_ANGULAR_Z_RADPS))
        self._max_angular_deg = math.degrees(self._max_angular)
        self._max_duration = float(plugin_config.get("max_duration_s", 5.0))
        self._publish_rate = float(plugin_config.get("publish_rate_hz", 10.0))
        self._stop_repetitions = int(plugin_config.get("stop_repetitions", 3))
        self._frame_id = str(plugin_config.get("frame_id", ""))
        if router is None:
            router = create_base_router(
                executor,
                publish_rate=self._publish_rate,
                stop_repetitions=self._stop_repetitions,
                frame_id=self._frame_id,
                max_linear_x_mps=self._max_linear,
                max_angular_z_radps=self._max_angular,
            )
        else:
            warn_on_mismatch(
                router,
                publish_rate=self._publish_rate,
                stop_repetitions=self._stop_repetitions,
                frame_id=self._frame_id,
            )
        self._router = router
        self._router.register_cancel(CARD, self._external_cancel)
        self._driver = self._router.driver
        self._action_lock = threading.Lock()
        self._active_action = None

        if min(self._max_linear, self._max_angular, self._max_duration, self._publish_rate) <= 0:
            raise ValueError("base_drive limits and publish_rate_hz must be positive")
        if self._stop_repetitions < 1:
            raise ValueError("base_drive stop_repetitions must be at least 1")

    def get_tool(self):
        return {
            "name": CARD,
            "type": TYPE,
            "multiInstance": False,
            "description": DESC,
            "inputSchema": {
                "type": "object",
                "properties": {
                    "action": {
                        "type": "string",
                        "enum": ["start", "forward", "backward", "turn_left", "turn_right", "move", "cancel", "info"],
                        "oneOf": [
                            {"const": "start", "title": "检查控制条件"},
                            {"const": "forward", "title": "前进"},
                            {"const": "backward", "title": "后退"},
                            {"const": "turn_left", "title": "原地左转"},
                            {"const": "turn_right", "title": "原地右转"},
                            {"const": "move", "title": "高级：组合速度"},
                            {"const": "cancel", "title": "立即停止"},
                            {"const": "info", "title": "查看状态"},
                        ],
                        "description": "方向动作到时自动停止；停止会立即重复发送零速度。",
                    },
                    "speed_mps": {
                        "type": "number", "title": "移动速度 (m/s)", "minimum": 0.01,
                        "maximum": self._max_linear, "multipleOf": 0.01,
                        "default": min(0.20, self._max_linear),
                        "description": f"范围[0.01,{self._max_linear:g}]m/s",
                    },
                    "turn_speed_degps": {
                        "type": "number", "title": "转向速度 (deg/s)", "minimum": 1.0,
                        "maximum": self._max_angular_deg, "multipleOf": 1.0,
                        "default": min(15.0, self._max_angular_deg),
                        "description": f"范围[1,{self._max_angular_deg:g}]deg/s",
                    },
                    "linear_x": {
                        "type": "number",
                        "title": "前后速度 (m/s)", "minimum": -self._max_linear,
                        "maximum": self._max_linear, "multipleOf": 0.01, "default": min(0.20, self._max_linear),
                        "description": f"范围[-{self._max_linear:g},{self._max_linear:g}]m/s",
                    },
                    "angular_z_degps": {
                        "type": "number",
                        "title": "转向速度 (deg/s)", "minimum": -self._max_angular_deg,
                        "maximum": self._max_angular_deg, "multipleOf": 1.0, "default": 0.0,
                        "description": f"范围[-{self._max_angular_deg:g},{self._max_angular_deg:g}]deg/s",
                    },
                    "duration_s": {
                        "type": "number", "title": "持续时间 (秒)", "default": min(1.0, self._max_duration),
                        "anyOf": [
                            {"const": -1.0, "title": "持续运动（需取消）"},
                            {"minimum": 0.1, "maximum": self._max_duration, "multipleOf": 0.1},
                        ],
                        "description": f"范围[0.1,{self._max_duration:g}]秒；-1 表示持续运动，需调用 cancel 停止。",
                    },
                },
                "required": ["action"],
                "additionalProperties": False,
                "x-action-params": {
                    "start": {"params": [], "description": "检查控制锁、发布者冲突和当前限制。"},
                    "forward": {"params": ["speed_mps", "duration_s"], "description": "以设定速度直线前进；duration_s=-1 时持续至 cancel。"},
                    "backward": {"params": ["speed_mps", "duration_s"], "description": "以设定速度直线后退；duration_s=-1 时持续至 cancel。"},
                    "turn_left": {"params": ["turn_speed_degps", "duration_s"], "description": "以设定角度速度原地左转；duration_s=-1 时持续至 cancel。"},
                    "turn_right": {"params": ["turn_speed_degps", "duration_s"], "description": "以设定角度速度原地右转；duration_s=-1 时持续至 cancel。"},
                    "move": {"params": ["linear_x", "angular_z_degps", "duration_s"], "description": "高级模式：duration_s=-1 时持续至 cancel。"},
                    "cancel": {"params": [], "description": "立即发送零速度。"},
                    "info": {"params": [], "description": "查看当前命令和安全条件。"},
                },
                "x-completion": {
                    "actions": ["forward", "backward", "turn_left", "turn_right", "move"],
                    "timeout": self._max_duration + (self._stop_repetitions / self._publish_rate) + 1.0,
                },
                # The chassis. Independent of the arms, the waist and the speaker —
                # the old global ACP barrier serialised all of them against this.
                "x-resource": "base",
            },
        }

    def _control_status(self) -> dict:
        return {
            "ros_publisher_available": True,  # via subproc
            "control_mode": "direct_velocity_interface",
            "q5_fsm": q5_active_status(self._client),
            "topic": TOPIC,
            "frame_id": self._frame_id,
            "limits": {
                "max_linear_x_mps": self._max_linear,
                "max_angular_z_degps": self._max_angular_deg,
                "max_angular_z_radps": self._max_angular,
                "max_duration_s": self._max_duration,
            },
            "subproc": self._driver.get_status(),
        }

    def _validate_move(self, args: dict):
        status = self._control_status()
        lifecycle_state = self._client.get_lifecycle_state()
        if lifecycle_state != "active":
            return _failure("LIFECYCLE_NOT_ACTIVE", "Q5 motion_manager must be active before base control",
                            status={**status, "lifecycle_state": lifecycle_state})
        q5_ready, q5_status = q5_is_control_ready(self._client)
        if not q5_ready:
            return _failure("Q5_FSM_NOT_READY", "Q5 /xbot_state must be fresh and READY or ACTIVE before base control",
                            status={**status, "q5_fsm": q5_status})
        if not self._client.snapshot().get("fresh", False):
            return _failure("JOINT_STATE_UNAVAILABLE", "Refusing motion without fresh /joint_states")
        try:
            linear_x = _number(args.get("linear_x"), "linear_x")
            angular_z_degps = _number(args.get("angular_z_degps"), "angular_z_degps")
            duration_s = _number(args.get("duration_s"), "duration_s")
        except ValueError as e:
            return _failure("INVALID_ARGUMENT", str(e))
        if linear_x == 0.0 and angular_z_degps == 0.0:
            return _failure("INVALID_ARGUMENT", "Use action=stop for zero velocity")
        if abs(linear_x) > self._max_linear or abs(angular_z_degps) > self._max_angular_deg:
            return _failure("LIMIT_EXCEEDED", "Requested velocity exceeds configured deployment guardrails", limits=status["limits"])
        if duration_s != -1.0 and not 0.0 < duration_s <= self._max_duration:
            return _failure("INVALID_ARGUMENT", "duration_s is outside the configured safe interval", max_duration_s=self._max_duration)
        return linear_x, math.radians(angular_z_degps), angular_z_degps, duration_s

    def _directional_args(self, action: str, args: dict):
        try:
            duration_s = _number(args.get("duration_s"), "duration_s")
            if action in ("forward", "backward"):
                speed = _number(args.get("speed_mps"), "speed_mps")
                if not 0.0 < speed <= self._max_linear:
                    return _failure("LIMIT_EXCEEDED", "speed_mps is outside the configured base-drive limit",
                                    max_linear_x_mps=self._max_linear)
                return {"linear_x": speed if action == "forward" else -speed, "angular_z_degps": 0.0,
                        "duration_s": duration_s}
            speed = _number(args.get("turn_speed_degps"), "turn_speed_degps")
            if not 0.0 < speed <= self._max_angular_deg:
                return _failure("LIMIT_EXCEEDED", "turn_speed_degps is outside the configured base-drive limit",
                                max_angular_z_degps=self._max_angular_deg)
            return {"linear_x": 0.0, "angular_z_degps": speed if action == "turn_left" else -speed,
                    "duration_s": duration_s}
        except ValueError as e:
            return _failure("INVALID_ARGUMENT", str(e))

    def start(self):
        if not self._driver.start():
            return _failure("ROS_UNAVAILABLE",
                            "Q5 base-drive CycloneDDS publisher did not become ready within 5 seconds",
                            status=self._control_status())
        return {"state": "ready", "safety": self._control_status()}

    def is_moving(self) -> bool:
        with self._action_lock:
            return self._active_action is not None

    def _external_cancel(self):
        self._driver.stop()
        self._finish_active("cancelled", {"reason": "cancelled_by_peer_base_card"})

    def stop(self):
        self._router.pause_servo_for_explicit("base_drive.stop")
        self._driver.stop()
        active = self._finish_active("cancelled", {"reason": "plugin_stopped"})
        if active is None:
            self._router.release(CARD)
        return {"state": "idle"}

    def _finish_active(
        self,
        status: str,
        result: dict,
        action_id: str | None = None,
        *,
        release_router: bool = True,
    ):
        with self._action_lock:
            active = self._active_action
            if active is None or (action_id is not None and active["action_id"] != action_id):
                return None
            self._active_action = None
            active["stop_event"].set()
        if release_router:
            self._router.release(CARD)
        _acp_notify(active["action_id"], status, {**active["command"], **result}, CARD)
        return active

    def _complete_after_duration(self, action_id: str, duration_s: float):
        with self._action_lock:
            active = self._active_action
            if active is None or active["action_id"] != action_id:
                return
            stop_event = active["stop_event"]
        stop_settle_s = self._stop_repetitions / self._publish_rate
        if stop_event.wait(duration_s + stop_settle_s):
            return
        self._finish_active("completed", {"duration_s": duration_s, "stopped_automatically": True}, action_id)

    def _cancel_for_replacement(self):
        active = self._finish_active(
            "cancelled",
            {"reason": "replaced_by_new_command"},
            release_router=False,
        )
        if active is not None:
            self._driver.stop()

    def _start_async_action(self, action: str, linear_x: float, angular_z: float,
                            angular_z_degps: float, duration_s: float, supplied_action_id=None):
        # Pause loco_servo without queueing a separate stop ahead of our move so
        # the shared subprocess never inserts a 300 ms zero-burst stall; if move
        # fails below, release the router and issue an explicit stop.
        ok, owner = self._router.acquire(CARD, brake_servo=False)
        if not ok:
            return _failure(
                "BASE_BUSY",
                f"Q5 base is currently owned by '{owner}'; stop it before running {CARD}",
                active_owner=owner,
                status=self._control_status(),
            )
        self._cancel_for_replacement()
        if not self._driver.move(linear_x, angular_z, duration_s):
            self._router.release(CARD)
            self._driver.stop()
            return _failure("ROS_UNAVAILABLE",
            "Q5 base-drive CycloneDDS publisher is unavailable; no velocity command was sent",
                            status=self._control_status())

        action_id = str(supplied_action_id or f"base_drive_{action}_{int(time.time() * 1000)}")
        command = {
            "action": action,
            "linear_x": linear_x,
            "angular_z_degps": angular_z_degps,
            "angular_z_radps": angular_z,
            "duration_s": duration_s,
        }
        active = {"action_id": action_id, "command": command, "stop_event": threading.Event()}
        with self._action_lock:
            self._active_action = active
        if duration_s != -1.0:
            threading.Thread(target=self._complete_after_duration, args=(action_id, duration_s),
                             daemon=True, name="q5_base_drive_completion").start()
        return {
            "ok": True, "state": "queued", "action_id": action_id, "command": command,
            "stops_automatically": duration_s != -1.0,
            "cancel_action": "cancel" if duration_s == -1.0 else None,
        }

    def dispatch(self, action, args):
        if action == "start":
            return self.start()
        if action == "info":
            with self._action_lock:
                active = self._active_action
            return {"ok": True, "state": "moving" if active else "idle",
                    "active_command": active["command"] if active else None,
                    "safety": self._control_status()}
        if action in ("cancel", "stop"):
            cancelled_peer = self._router.cancel_other(CARD)
            self._driver.stop()
            active = self._finish_active("cancelled", {"reason": "cancelled_by_request"})
            if active is None:
                self._router.release(CARD)
            return {"ok": True, "state": "idle", "reason": "command",
                    "action_id": active["action_id"] if active else None,
                    "cancelled_peer": cancelled_peer}

        if action not in ("forward", "backward", "turn_left", "turn_right", "move"):
            return None

        move_args = self._directional_args(action, args) if action != "move" else args
        if isinstance(move_args, dict) and move_args.get("ok") is False:
            return move_args
        command = self._validate_move(move_args)
        if isinstance(command, dict):
            return command

        linear_x, angular_z, angular_z_degps, duration_s = command

        return self._start_async_action(action, linear_x, angular_z, angular_z_degps, duration_s,
                                        args.get("action_id"))


def make_plugin(plugin_config, namespace, executor, client, router: BaseCommandRouter | None = None):
    return Plugin(plugin_config, namespace, executor, client, router=router)
