"""Continuous domain-42 motus.control/1 input -> Panther body-frame Twist.

Only the isolated receiver uses FastDDS. Validation, expiry and zero-output
watchdog run on a separate local thread, independent of ROS executor progress.
Bundle startup never attaches the input or reserves the chassis.
"""
from __future__ import annotations

import copy
import math
import threading  # noqa: F401 - kept for unit-test patching compatibility
import time

from common.control import parse_descriptor
from servo_stream import (
    ControlStreamPlugin,
    FUTURE_TOLERANCE_MS,
    MAX_HZ,
    MAX_OBS_AGE_MS,
    MAX_TTL_MS,
    RESUME_LOG_INTERVAL_S,
    WATCHDOG_MS,
    ZERO,
    positive_finite,
    receive,
)

INPUT_TOPIC = "/actucore/navi/cmd"
# Compatibility alias for existing tests; new code imports servo_stream.receive.
_receive = receive


def descriptor(config, drive_config):
    hz = positive_finite(config, "expected_hz", 10.0, "base_servo")
    drive_linear = drive_config["max_linear_mps"]
    drive_angular = math.radians(drive_config["max_angular_deg_s"])
    vx = positive_finite(config, "max_linear_mps", drive_linear, "base_servo")
    wz = positive_finite(config, "max_angular_rad_s", drive_angular, "base_servo")
    if hz > MAX_HZ or vx > drive_linear or wz > drive_angular:
        raise ValueError("base_servo rate/speed exceeds Panther base limits")
    linear_step = positive_finite(config, "linear_acceleration_mps2", 0.3, "base_servo") / hz
    angular_step = positive_finite(config, "angular_acceleration_rad_s2", 0.6, "base_servo") / hz
    result = {
        "control_interface": "motus.control/1",
        "mode": "twist",
        "dof": 6,
        "joint_names": ["vx", "vy", "vz", "wx", "wy", "wz"],
        "units": {"linear": "m/s", "angular": "rad/s", "time": "s"},
        "frame": "base_link",
        "force_torque": None,
        "limits": {
            "lower": [-vx, -vx, 0.0, 0.0, 0.0, -wz],
            "upper": [vx, vx, 0.0, 0.0, 0.0, wz],
            "max_delta_per_step": [linear_step, linear_step, 1e-6, 1e-6, 1e-6, angular_step],
            "zero_immediate": True,
        },
        "groups": [{"name": "base", "offset": 0, "count": 6, "unit": "m/s", "resource": "base"}],
        "rate": {
            "max_hz": MAX_HZ,
            "expected_hz": hz,
            "watchdog_ms": WATCHDOG_MS,
            "max_obs_age_ms": MAX_OBS_AGE_MS,
        },
    }
    if config.get("footprint"):
        footprint = copy.deepcopy(config["footprint"])
        if (not isinstance(footprint.get("half_width"), (int, float))
                or not math.isfinite(footprint["half_width"])
                or footprint["half_width"] <= 0):
            raise ValueError("base_servo footprint half_width must be positive finite metres")
        result["footprint"] = footprint
    parse_descriptor(result)
    return result


class BaseServoPlugin(ControlStreamPlugin):
    card_name = "base_servo"
    input_topic_default = INPUT_TOPIC
    receiver_node_name = "panther_base_servo_input"
    thread_name = "panther_base_servo"
    resume_unconfirmed_error = "previous zero-output stop is unconfirmed"
    config_busy_error = "pause/stop and confirm zero output before configuration"
    handover_unconfirmed_error = "base_servo stop is unconfirmed; explicit motion refused"

    def __init__(self, device, config):
        raw = descriptor(config, device._cfg["plugins"]["base_drive"])
        super().__init__(device, device._base_gate, raw)
        self._dry_run = config.get("dry_run", False)
        self._rotate_only = config.get("rotate_only", False)
        if type(self._dry_run) is not bool or type(self._rotate_only) is not bool:
            raise ValueError("base_servo toggles must be booleans")

    @property
    def _zero_count(self) -> int:
        return self._confirm_count

    @_zero_count.setter
    def _zero_count(self, value: int) -> None:
        self._confirm_count = value

    def get_tool(self):
        toggles = {key: {"type": "boolean", "default": getattr(self, "_" + key)}
                   for key in ("dry_run", "rotate_only")}
        return {
            "name": "base_servo",
            "type": "actuator",
            "multiInstance": False,
            "description": (
                "Panther continuous body velocity from ActuCore navi; "
                "explicit start, expiry and zero-output watchdog"
            ),
            "inputSchema": {
                "type": "object",
                "required": ["action"],
                "additionalProperties": False,
                "properties": {
                    "action": {
                        "type": "string",
                        "enum": ["start", "stop", "pause", "resume", "info", "config"],
                    },
                    "input_topic": {"type": "string", "default": INPUT_TOPIC},
                    **toggles,
                },
                "x-action-params": {
                    "start": {"params": ["input_topic"]},
                    **{a: {"params": []} for a in ("stop", "pause", "resume", "info")},
                    "config": {"params": list(toggles)},
                },
                "x-resource": "base",
                "x-hooks": {
                    "on_interrupt_motion": {"action": "pause"},
                    "on_interrupt_all": {"action": "pause"},
                },
            },
            "configSchema": {
                "type": "object",
                "properties": toggles,
                "additionalProperties": False,
            },
            "topic_in": [{"format": "control/velocity", "default_topic": INPUT_TOPIC}],
            "control_interface": copy.deepcopy(self._raw),
        }

    def _check_available(self):
        self.device.base_check_available("base_servo")

    def _prepare(self):
        self.device.servo_prepare(self._dry_run)

    def _apply_config(self, args: dict):
        updates = {key: args[key] for key in ("dry_run", "rotate_only") if key in args}
        if any(type(v) is not bool for v in updates.values()):
            raise ValueError("dry_run and rotate_only must be booleans")
        for key, value in updates.items():
            setattr(self, "_" + key, value)

    def _validate_values(self, values):
        if (isinstance(values, (list, tuple)) and len(values) == 6
                and any(values[i] != 0 for i in (2, 3, 4))):
            raise ValueError("vz, wx and wy are unsupported and must be zero")

    def _apply(self, values, _gripper=None):
        values = tuple(values)
        if self._rotate_only:
            values = (0.0, 0.0, 0.0, 0.0, 0.0, values[5])
        matched = self._dry_run or self.device.servo_publish(values)
        if any(values) and not matched:
            raise RuntimeError("nonzero stream output has no matched subscriber")
        self._values = values
        now = time.monotonic()
        self._last_publish = self._last_apply = now
        self._confirm_count = 0 if any(values) or not matched else self._confirm_count + 1
        self._stop_confirmed = self._confirm_count >= 3
        self._applied += 1
        if any(values):
            self._log_resume_if_needed(now)

    def _emit_stop(self):
        try:
            matched = self._dry_run or self.device.servo_publish(ZERO)
            self._record_stop_confirm(matched)
        except Exception as exc:
            self._confirm_count = 0
            self._stop_confirmed = False
            self._error = str(exc)

    def _republish_active(self, now: float):
        if not self._dry_run:
            self.device.servo_publish(self._values)
        self._last_publish = now

    def _extra_info(self) -> dict:
        return {"rotate_only": self._rotate_only}
