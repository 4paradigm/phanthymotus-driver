"""Open-loop timed chassis movement card (`base_drive`) for the Helios wheeled base.

Same contract as the AgileX Bunker `base_drive` card: `move` streams a constant body twist
(vx, vy, vyaw) for duration_s and stops; `stop_move` stops it; `x-resource: base`, completion
through Agent Core ACP. Each move runs in base_drive_worker.py under the vendor SDK's CPython
3.12, the runtime loco_relative_move uses; the worker lifecycle, asynchronous stop, unconfirmed
stop latch and resting-code hand-over are those of HeliosRelativeMove (relative_move.py).

Endpoint correction: the worker zeroes the speed once measured progress (laser localization
first, odometry as fallback) plus the predicted coast reaches the nominal endpoint, or when the
time limit runs out. The coast is predicted from a response delay and a braking deceleration per
axis (linear, angular); each settled move returns both as measured, which refines the prediction
for the next move on the same axis.
"""

from __future__ import annotations

import math
import os
import threading
import time
from pathlib import Path

from common.vendor_runtime import tool

from .relative_move import DRIVER_ROOT, STOP_GRACE_S, HeliosRelativeMove, _positive, acp_notify as _acp

MOVE_MIN_DURATION_S = 0.05
MOVE_COMPLETION_TIMEOUT_S = 3600
MOVE_COMPLETION_GRACE_S = 10.0
HARD_MAX_LINEAR_M_S = 3.0
HARD_MAX_ANGULAR_DEG_S = 180.0
# Worker setup (feedback 3 s, rest wait 4 s, speed-control acquisition up to ~11 s), the start
# grace (5 s), the time-limit extension (<= 5 s), settling (<= 6 s) and release (5 s).
OVERHEAD_S = 40.0
EXTENSION_MAX_S = 5.0
MOVE_MAX_DURATION_S = MOVE_COMPLETION_TIMEOUT_S - 2 * STOP_GRACE_S - OVERHEAD_S - EXTENSION_MAX_S - 10.0
# Calibration: exponential average of the measured delay and deceleration, bounded to plausible values.
LEARN_RATE = 0.5
DECEL_BOUNDS = {"linear": (0.1, 3.0), "angular": (5.0, 360.0)}
DELAY_BOUNDS = (0.0, 1.5)


def acp_notify(action_id, status, result):
    _acp(action_id, status, result, tool="base_drive")


def _number(args, name):
    value = args.get(name, 0)
    if value is None:
        return 0.0
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise ValueError(f"{name} must be a finite number")
    return float(value)


def _delay(config, key, default):
    value = config.get(key, default)
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) \
            or not DELAY_BOUNDS[0] <= value <= DELAY_BOUNDS[1]:
        raise ValueError(f"{key} must be between {DELAY_BOUNDS[0]:g} and {DELAY_BOUNDS[1]:g} s")
    return float(value)


def _flag(env, config, key):
    value = os.environ.get(env)
    return value == "1" if value not in (None, "") else bool(config.get(key, False))


class HeliosChassisMove(HeliosRelativeMove):
    PREFIX = "base_drive"

    def __init__(self, config, namespace=None, ros2=None, *, popen=None, notify=acp_notify):
        kwargs = {"notify": notify}
        if popen is not None:
            kwargs["popen"] = popen
        super().__init__(config, namespace, ros2, **kwargs)
        self._max_linear = _positive(config, "chassis_max_linear_m_s", HARD_MAX_LINEAR_M_S)
        self._max_angular_deg = _positive(config, "chassis_max_angular_deg_s", HARD_MAX_ANGULAR_DEG_S)
        if self._max_linear > HARD_MAX_LINEAR_M_S or self._max_angular_deg > HARD_MAX_ANGULAR_DEG_S:
            raise ValueError(f"base_drive limits may only be lowered below {HARD_MAX_LINEAR_M_S:g} m/s "
                             f"and {HARD_MAX_ANGULAR_DEG_S:g}°/s")
        # Off unless the deployment opts in (empty variable: config.yaml decides).
        self._enabled = _flag("HELIOS_CHASSIS_MOTION_ENABLED", config, "chassis_motion_enabled")
        self._allow_lateral = _flag("HELIOS_CHASSIS_ALLOW_LATERAL", config, "chassis_allow_lateral")
        self._learn = bool(config.get("chassis_decel_learning", True))
        self._decel = {"linear": _positive(config, "chassis_linear_decel_m_s2", 0.8),
                       "angular": _positive(config, "chassis_angular_decel_deg_s2", 150.0)}
        self._delay = {"linear": _delay(config, "chassis_linear_delay_s", 0.4),
                       "angular": _delay(config, "chassis_angular_delay_s", 0.3)}
        self._decel_default, self._delay_default = dict(self._decel), dict(self._delay)
        self._decel_samples = {"linear": 0, "angular": 0}
        self._active = None
        self._last_move = None
        self._info_lock = threading.Lock()

    # ── tool definition ──────────────────────────────────────────────────
    def get_tools(self):
        lin, ang = self._max_linear, self._max_angular_deg
        props = {
            "action": {"type": "string", "enum": ["move", "stop_move", "stop", "info"],
                       "description": "Action to perform"},
            "vx": {"type": "number", "minimum": -lin, "maximum": lin, "default": 0,
                   "description": "Forward velocity in m/s (positive = forward)"},
            # The canvas renders fields in property order: keep vy right below vx.
            **({"vy": {"type": "number", "minimum": -lin, "maximum": lin, "default": 0,
                       "description": "Lateral velocity in m/s (positive = left)"}}
               if self._allow_lateral else {}),
            "vyaw": {"type": "number", "minimum": -ang, "maximum": ang, "default": 0,
                     "description": "Yaw rate in degrees/s (positive = counter-clockwise / left)"},
            "duration_s": {"type": "number", "minimum": MOVE_MIN_DURATION_S, "maximum": MOVE_MAX_DURATION_S,
                           "description": f"Nominal duration in seconds ({MOVE_MIN_DURATION_S:g} to "
                                          f"{MOVE_MAX_DURATION_S:g}); the move stops at the nominal "
                                          "endpoint, possibly earlier or up to 5 s later"},
        }
        move_params = ["vx", "vy", "vyaw", "duration_s"] if self._allow_lateral else ["vx", "vyaw", "duration_s"]
        schema = {
            "type": "object", "properties": props, "required": ["action"],
            "x-action-params": {
                "move": {"params": move_params,
                         "description": "Drive at vx m/s and vyaw degrees/s for duration_s seconds, then stop "
                                        "at the nominal endpoint (speed x duration)"},
                # Core hides start/stop/info from the canvas action list (system actions), so manual
                # stopping needs a public action, as on G1 loco.
                "stop_move": {"params": [], "description": "Stop the base: zero the speed and release speed "
                                                         "control; completes once the stop is confirmed"},
                "stop": {"params": [], "description": "Stop the base immediately"},
                "info": {"params": [], "description": "Limits, motion switches, deceleration calibration "
                                                     "and the last move's result"},
            },
            "x-completion": {"actions": ["move", "stop_move"], "timeout": MOVE_COMPLETION_TIMEOUT_S,
                             "grace": MOVE_COMPLETION_GRACE_S},
            "x-resource": "base",
            "x-hooks": {"on_interrupt_motion": {"action": "stop_move"},
                        "on_interrupt_all": {"action": "stop_move"}},
        }
        return [tool("base_drive", "actuator",
                     f"Helios 底盘移动：按速度和时长移动（≤{lin:g} m/s、≤{ang:g}°/s），在名义终点（速度×时长）停车；"
                     "进度优先用激光定位，滑行距离按实测减速度预测；stop_move 停车。",
                     schema)]

    # ── dispatch ─────────────────────────────────────────────────────────
    def dispatch(self, action, args):
        if action == "info":
            return self._info()
        if action != "move":
            return super().dispatch(action, args)  # start, stop, stop_move; unknown -> None
        if not self._enabled:
            raise RuntimeError("chassis movement is disabled (chassis_motion_enabled / HELIOS_CHASSIS_MOTION_ENABLED)")
        vx, vy, vyaw, duration = self._validate(args)
        decel = {**self._decel, "delay": dict(self._delay)}
        timeout = OVERHEAD_S + duration + EXTENSION_MAX_S
        target = {"forward_m": round(vx * duration, 6), "left_m": round(vy * duration, 6),
                  "yaw_deg": round(vyaw * duration, 6)}

        def launch(action_id):
            self._launch(vx, vy, vyaw, timeout, action_id, duration=duration, decel=decel)
            self._active = {"action_id": action_id, "vx": vx, "vy": vy, "vyaw": vyaw, "duration_s": duration}

        return self._start(launch, {
            "duration_s": duration, "vx_m_s": vx, "vy_m_s": vy, "vyaw_deg_s": vyaw,
            # Core waits this long (dynamic completion budget); the worker is killed after timeout + 10 s.
            "expected_duration_s": timeout + 10.0, "nominal_velocity_target": target})

    def _validate(self, args):
        if args.get("duration_s") is None:
            raise ValueError("duration_s is required")
        duration = _number(args, "duration_s")
        if not MOVE_MIN_DURATION_S <= duration <= MOVE_MAX_DURATION_S:
            raise ValueError(f"duration_s must be between {MOVE_MIN_DURATION_S:g} and {MOVE_MAX_DURATION_S:g} s")
        vx, vy, vyaw = (_number(args, key) for key in ("vx", "vy", "vyaw"))
        if vy and not self._allow_lateral:
            raise ValueError("lateral movement (vy) is disabled (chassis_allow_lateral / HELIOS_CHASSIS_ALLOW_LATERAL)")
        if max(abs(vx), abs(vy)) > self._max_linear + 1e-9:
            raise ValueError(f"vx/vy exceed the configured limit ±{self._max_linear:g} m/s")
        if abs(vyaw) > self._max_angular_deg + 1e-9:
            raise ValueError(f"vyaw exceeds the configured limit ±{self._max_angular_deg:g} deg/s")
        if vx == 0 and vy == 0 and vyaw == 0:
            raise ValueError("move needs a non-zero vx, vy or vyaw")
        return vx, vy, vyaw, duration

    def _launch(self, vx, vy, vyaw, timeout, action_id=None, duration=0.0, decel=None):
        """Called under _lock. No action id means a stop-only recovery worker."""
        decel = decel or {**self._decel, "delay": dict(self._delay)}
        extra = [str(vx), str(vy), str(vyaw), str(duration), str(decel["linear"]), str(decel["angular"]),
                 str(decel["delay"]["linear"]), str(decel["delay"]["angular"])]
        return self._spawn(Path(__file__).with_name("base_drive_worker.py"), extra, timeout, action_id)

    # ── results and calibration ──────────────────────────────────────────
    def _complete(self, action_id, status, result):
        if action_id.startswith("helios_move_"):
            sample = result.get("coast_sample") if isinstance(result, dict) else None
            with self._info_lock:
                if self._learn and status == "completed" and isinstance(sample, dict) \
                        and sample.get("axis") in self._decel:
                    axis, decel, delay = sample["axis"], sample.get("decel"), sample.get("delay_s")
                    valid = all(isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v)
                                for v in (decel, delay))
                    if valid and decel > 0:
                        low, high = DECEL_BOUNDS[axis]
                        decel = min(high, max(low, float(decel)))
                        delay = min(DELAY_BOUNDS[1], max(DELAY_BOUNDS[0], float(delay)))
                        # The first measurement replaces the configured guess outright.
                        rate = LEARN_RATE if self._decel_samples[axis] else 1.0
                        self._decel[axis] = round(self._decel[axis] + rate * (decel - self._decel[axis]), 4)
                        self._delay[axis] = round(self._delay[axis] + rate * (delay - self._delay[axis]), 4)
                        self._decel_samples[axis] += 1
                active = self._active if self._active and self._active["action_id"] == action_id else {}
                self._active = None
                self._last_move = {**active, "action_id": action_id, "status": status,
                                   "finished": time.strftime("%H:%M:%S"), **result}
        super()._complete(action_id, status, result)

    def _info(self):
        with self._info_lock:
            last = self._last_move
            decel = {"linear_m_s2": self._decel["linear"], "angular_deg_s2": self._decel["angular"],
                     "default_linear_m_s2": self._decel_default["linear"],
                     "default_angular_deg_s2": self._decel_default["angular"],
                     "linear_delay_s": self._delay["linear"], "angular_delay_s": self._delay["angular"],
                     "default_linear_delay_s": self._delay_default["linear"],
                     "default_angular_delay_s": self._delay_default["angular"],
                     "samples": dict(self._decel_samples), "learning": self._learn}
        busy = self.busy()
        return {"state": "moving" if busy else "ready",
                "motion_enabled": self._enabled,
                "limits": {"max_linear_m_s": self._max_linear, "max_angular_deg_s": self._max_angular_deg,
                           "min_duration_s": MOVE_MIN_DURATION_S, "max_duration_s": MOVE_MAX_DURATION_S,
                           "lateral_enabled": self._allow_lateral},
                "deceleration": decel,
                "stop_fault": self._stop_fault,
                "last_move": last}
