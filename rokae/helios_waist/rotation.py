"""MCP actuator card for waist yaw rotation."""

from __future__ import annotations

import math

from common.vendor_runtime import action_schema, tool

from .card import WaistCard, _finite


ROTATION_ACTIONS = ("rotate", "rotate_relative", "set_zero")
POWER_ACTIONS = ("power_on", "power_off")
LONG_ACTIONS = (*ROTATION_ACTIONS, *POWER_ACTIONS)


class WaistRotationCard(WaistCard):
    PREFIX = "waist_rotation"
    ACTIONS = (
        "info",
        "status",
        "rotate",
        "rotate_relative",
        "set_zero",
        "stop_motion",
        "power_on",
        "power_off",
        "start",
        "stop",
    )

    def __init__(self, config, notify=None, control=None):
        super().__init__(config, notify=notify, control=control)
        self.rotation_max_delta = float(config.get("rotation_max_delta_deg", 180.0))

    def get_tool(self):
        properties = {
            "angle": {
                "type": "number",
                "description": (
                    "Waist yaw target angle in degrees. rotate uses an absolute "
                    "angle; rotate_relative uses a relative offset."
                ),
            },
            "speed": {
                "type": "integer",
                "minimum": self.min_speed,
                "maximum": self.preset_max_speed,
                "default": self.default_speed,
                "description": (
                    f"Speed percent {self.min_speed}-{self.preset_max_speed} "
                    f"(default {self.default_speed}%)"
                ),
            },
            "confirm_move": {
                "type": "boolean",
                "description": "Must be explicitly true to confirm this rotation action",
            },
        }
        schema = action_schema(
            {
                "info": ([], "Show waist rotation card capabilities and safety notes"),
                "status": ([], "Read-only waist angles, velocity, power, mode, e-stop and control owner"),
                "rotate": (
                    ["angle", "speed", "confirm_move"],
                    "Absolute waist yaw angle in degrees",
                ),
                "rotate_relative": (
                    ["angle", "speed", "confirm_move"],
                    "Relative waist yaw offset in degrees",
                ),
                "set_zero": (
                    ["speed", "confirm_move"],
                    "Move the waist yaw axis to zero degrees",
                ),
                "stop_motion": ([], "Stop the current waist motion and wait until it settles"),
                "power_on": (["confirm_move"], "Power on the body group without changing robot mode"),
                "power_off": (["confirm_move"], "Power off the body group"),
                "start": ([], "Start the rotation card without sending motion"),
                "stop": ([], "Stop the rotation card"),
            },
            properties,
        )
        schema["x-resource"] = "waist_rotation"
        schema["x-is-dangerous"] = True
        schema["x-completion"] = {
            "actions": list(LONG_ACTIONS),
            "timeout": self.motion_timeout + 45,
        }
        schema["x-hooks"] = {
            "on_interrupt_motion": {"action": "stop_motion", "params": {}}
        }
        schema["x-action-params"] = {
            "info": {"params": [], "description": "Show rotation card capabilities"},
            "status": {"params": [], "description": "Read-only waist status"},
            "rotate": {"params": ["angle", "speed", "confirm_move"], "description": "Absolute yaw rotation"},
            "rotate_relative": {"params": ["angle", "speed", "confirm_move"], "description": "Relative yaw rotation"},
            "set_zero": {"params": ["speed", "confirm_move"], "description": "Move yaw to zero"},
            "stop_motion": {"params": [], "description": "Stop waist motion"},
            "power_on": {"params": ["confirm_move"], "description": "Power on body group"},
            "power_off": {"params": ["confirm_move"], "description": "Power off body group"},
            "start": {"params": []},
            "stop": {"params": []},
        }
        return tool(
            self.PREFIX,
            "actuator",
            "ROKAE Helios waist rotation: absolute/relative yaw motion and zeroing; "
            f"speed up to {self.preset_max_speed}% and targets constrained by iNex soft limits.",
            schema,
        )

    def dispatch(self, action, args):
        if action == "info":
            return self.get_tool()
        if action == "status":
            return self._status()
        if action == "start":
            return self.start()
        if action == "stop":
            return self.stop()
        if action == "stop_motion":
            return self._stop_motion()
        if action in ROTATION_ACTIONS:
            self._validate_rotation_args(action, args)
            if self.async_actions:
                return self._start_job(action, args)
            return self._move(action, args)
        if action in POWER_ACTIONS:
            self._validate_power_args(args)
            if self.async_actions:
                return self._start_job(action, args)
            return self._power(action == "power_on", args)
        return None

    def _validate_rotation_args(self, action, args):
        if args.get("confirm_move") is not True:
            raise ValueError("confirm_move=true is required for each rotation request")
        speed = args.get("speed", self.default_speed)
        if type(speed) is not int or not self.min_speed <= speed <= self.preset_max_speed:
            raise ValueError(
                f"speed must be an integer between {self.min_speed} and {self.preset_max_speed}")
        if action != "set_zero":
            angle = args.get("angle")
            if not _finite(angle):
                raise ValueError("angle must be a finite number of degrees")

    def _execute_move(self, action, args, cancel):
        speed = args.get("speed", self.default_speed)
        try:
            self.control.acquire()
            sample = self.control.feedback()
            if not sample.powered:
                if not self.auto_power_on:
                    raise RuntimeError("body is not powered; run power_on first")
                sample = self.control.power(True)
            limits = self.control.soft_limits()
            index = self.waist_yaw_index
            current = float(sample.angles_deg[index])
            if action == "rotate":
                target_yaw = float(args["angle"])
            elif action == "rotate_relative":
                target_yaw = current + float(args["angle"])
            else:
                target_yaw = 0.0
            low, high = limits[index]
            if not low <= target_yaw <= high:
                raise ValueError(
                    f"j{index + 1} target {target_yaw:.3f} deg is outside soft limits "
                    f"[{low:.3f}, {high:.3f}]")
            delta = abs(target_yaw - current)
            if delta > self.rotation_max_delta + 1e-6:
                raise ValueError(
                    f"requested rotation {delta:.2f} deg exceeds the "
                    f"{self.rotation_max_delta:.0f} deg single-request limit")
            if delta <= float(self.config.get("target_tolerance_deg", 1.0)):
                return {
                    "state": "completed",
                    "reason": "already_at_target",
                    "angles_deg": [round(v, 4) for v in sample.angles_deg],
                }
            target = list(sample.angles_deg)
            target[index] = target_yaw
            result = self.control.move(target, speed, cancel)
            result.update({
                "target_deg": [round(v, 4) for v in target],
                "speed_percent": speed,
            })
            return result
        finally:
            self.control.release()
