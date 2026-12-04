"""Closed-loop relative-motion actuator for the Helios chassis."""

from dataclasses import asdict

from common.vendor_runtime import tool
from .relative_runtime import (
    RelativeMotionRuntime,
    MOVE_COMPLETION_GRACE_S,
    MOVE_COMPLETION_TIMEOUT_S,
    MOVE_MAX_DURATION_S,
    _number,
    acp_notify,
)
from .relative_controller import Limits


class HeliosRelativeMove(RelativeMotionRuntime):
    PREFIX = "loco_relative_move"
    NAME = PREFIX

    def __init__(self, plugin_config, namespace=None, executor=None, *, link=None, notify=acp_notify):
        config = plugin_config
        super().__init__(config, link=link, notify=notify)
        if _number(config, "relative_confidence_min", 0.5) < 0:
            raise ValueError("relative_confidence_min must be nonnegative")
        self.limits = Limits(
            linear=min(_number(config, "relative_max_lin", 0.3), self._max_linear),
            angular=min(_number(config, "relative_max_ang", 30), self._max_angular_deg),
            linear_accel=_number(config, "relative_linear_accel", 0.4),
            angular_accel=_number(config, "relative_angular_accel", 45),
            linear_decel=min(Limits.linear_decel, _number(config, "chassis_linear_decel_m_s2", 0.5)),
            angular_decel=min(
                Limits.angular_decel,
                _number(config, "chassis_angular_decel_deg_s2", 60),
            ),
            corrections=config.get("relative_max_corrections", 5),
        )

    def get_tools(self):
        axis = {
            "type": "number",
            "minimum": -5,
            "maximum": 5,
            "default": 0,
            "anyOf": [{"const": 0}, {"maximum": -0.05}, {"minimum": 0.05}],
            "description": "Metres in the starting body frame. Zero or magnitude 0.05 to 5.",
        }
        yaw = {
            "type": "number",
            "minimum": -360,
            "maximum": 360,
            "description": "Signed relative rotation in degrees, positive counterclockwise.",
        }
        moves = ["x_m", "y_m", "yaw_deg"] if self._allow_lateral else ["x_m", "yaw_deg"]
        params = {"move": moves, "rotate": ["angle_deg"], "stop_move": [], "status": []}
        schema = {
            "type": "object",
            "required": ["action"],
            "properties": {
                "action": {"type": "string", "enum": list(params)},
                "x_m": axis,
                **({"y_m": axis} if self._allow_lateral else {}),
                "yaw_deg": {**yaw, "default": 0},
                "angle_deg": yaw,
            },
            "x-action-params": {k: {"params": v} for k, v in params.items()},
            "x-resource": "base",
            "x-hooks": {"on_interrupt_motion": {"action": "stop_move"}},
            "x-completion": {
                "actions": ["move", "rotate"],
                "timeout": MOVE_COMPLETION_TIMEOUT_S,
                "grace": MOVE_COMPLETION_GRACE_S,
            },
        }
        return [
            tool(
                self.PREFIX,
                "actuator",
                "Translate forward/left from the starting pose, then turn "
                "and verify the settled endpoint using chassis feedback.",
                schema,
            )
        ]

    def dispatch(self, action, args):
        if action == "start":
            return {"state": "ready"}
        if action == "stop":
            self._stop_motion()
            return {"state": "idle"}
        if action == "stop_move":
            result = self._stop_motion()
            return {**result, "state": "idle" if result["stopped"] else "stopping"}
        if action in ("status", "info"):
            with self._lock:
                active = self._active
                progress = getattr(self.link, "relative_progress", {})
                if active:
                    state = (
                        progress
                        if progress.get("action_id") == active["id"]
                        else {
                            "action_id": active["id"],
                            "phase": "starting",
                            "target": None,
                            "error": None,
                            "pose_source": None,
                            "confidence": None,
                        }
                    )
                    return {"state": "running", **state, "last_result": self.last_relative}
                return {"state": "idle", "base_busy": bool(active), "last_result": self.last_relative}
        if action not in ("rotate", "move"):
            raise ValueError(f"unknown relative motion action: {action}")
        x = y = 0.0
        if action == "rotate":
            yaw = _number(args, "angle_deg", None)
        else:
            x, y = _number(args, "x_m"), _number(args, "y_m")
            if any(v and not 0.05 <= abs(v) <= 5 for v in (x, y)):
                raise ValueError("each translation axis must be zero or 0.05 to 5 m in magnitude")
            if y and not self._allow_lateral:
                raise ValueError("lateral movement is disabled")
            yaw = _number(args, "yaw_deg")
        if abs(yaw) > 360:
            raise ValueError("relative angle must be within ±360 degrees")
        budget = self.limits.budget(x, y, yaw)
        if budget > MOVE_MAX_DURATION_S:
            raise ValueError("configured speeds would exceed the Core completion budget")
        command = dict(
            op="relative_move",
            x_m=x,
            y_m=y,
            yaw_deg=yaw,
            duration_s=budget,
            limits=asdict(self.limits),
            lateral=self._allow_lateral,
        )
        return self.submit_motion(command)
