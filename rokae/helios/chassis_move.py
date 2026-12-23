"""Open-loop timed chassis movement card (`base_drive`) for the Helios wheeled base.

Same contract as the AgileX Bunker `base_drive` card: `move` streams a constant body twist
(vx, vy, vyaw) for duration_s and stops; `stop_move` stops it; `x-resource: base`, completion
through Agent Core ACP. Each move runs in base_drive_worker.py under the vendor SDK's CPython
3.12, the runtime loco_relative_move uses; the worker lifecycle, asynchronous stop, unconfirmed
stop latch and resting-code hand-over are those of HeliosRelativeMove (relative_move.py).

Open loop with calibration, like the Q1 `loco` card: the command time is computed before the move
from the direction's calibration and feedback never ends or steers the move. Q1 maps requested to
command seconds at one speed per direction; this card takes any speed, so a base model (cruise
speed ratio, acceleration, braking deceleration, stop lag) gives the time and the error measured
at a speed is then compensated (config.yaml or HELIOS_BASE_DRIVE_CALIBRATION).
"""

from __future__ import annotations

import json
import math
import os
import threading
import time
from pathlib import Path

from common.vendor_runtime import tool

from .base_drive_worker import plan
from .relative_move import STOP_GRACE_S, HeliosRelativeMove, _positive, acp_notify as _acp

MOVE_MIN_DURATION_S = 0.05
MIN_COMMAND_S = 0.02  # one period of the 50 Hz stream; a shorter command never reaches the base
MOVE_COMPLETION_TIMEOUT_S = 3600
MOVE_COMPLETION_GRACE_S = 10.0
# A stop takes up to 2 x STOP_GRACE_S and may queue behind another one; posting it takes up to 5 s.
STOP_BUDGET_S = 4 * STOP_GRACE_S + 5.0
# The fastest speeds driven on the robot; config.yaml may only lower them.
MAX_LINEAR_M_S = 1.5
MAX_ANGULAR_DEG_S = 180.0
# The longest move driven on the robot; config.yaml may raise it to MOVE_MAX_DURATION_S.
DEFAULT_MAX_DURATION_S = 12.0
# Worker setup (feedback 3 s, rest wait 4 s, speed-control acquisition up to ~11 s), the start
# grace (5 s), settling (<= 9 s) and release (5 s).
OVERHEAD_S = 40.0
# The calibrated command time may exceed the requested duration by this much.
COMMAND_MARGIN_S = 15.0
# What a move takes besides its duration at most: Core's static completion timeout for the card.
COMPLETION_OVERHEAD_S = OVERHEAD_S + COMMAND_MARGIN_S + 2 * STOP_GRACE_S
# Core caps every completion wait at an hour.
MOVE_MAX_DURATION_S = MOVE_COMPLETION_TIMEOUT_S - COMPLETION_OVERHEAD_S

# Per direction: scale = actual / commanded cruise speed, accel and decel in m/s^2 or deg/s^2,
# lag_s = delay from the zero command to braking. Straight moves are fitted together to 41 moves
# traced on 2026-12-21/22 (0.2 to 3 m/s commanded, 1 to 7 m, up to 1.5 m/s reached), judged by
# localization: 39 of them within 4.5 %. The 1.35 m/s^2 fitted before came from 1 m moves only and
# made 3 to 7 m moves 10 to 19 % too long. Turns are fitted to 25 turns of 2026-12-22, judged by
# wheel odometry x 1.081, the ratio to the chassis's three gyros (which agree within 1.2 % over four
# turns); left and right came out alike and no error entry is needed: the means fit within 2 % from
# 30 to 180 deg/s and from 90 to 360 deg, single turns scatter by 2 to 3 deg (sd).
# error = [[speed, error], ...]: measured minus requested travel (m or deg) at a commanded speed,
# ascending; it is compensated. Not covered yet: sideways other than 1 m/s x 1 s (taken from forward
# and backward), anything that gets faster than 1.5 m/s.
_TRANSLATE = {"scale": 1.0, "accel": 0.29, "decel": 0.44, "lag_s": 0.10, "error": []}
_TURN = {"scale": 1.09, "accel": 56.0, "decel": 110.0, "lag_s": 0.165, "error": []}
CALIBRATION = {**{direction: _TRANSLATE for direction in ("forward", "backward", "left", "right")},
               "turn_left": _TURN, "turn_right": _TURN}
CALIBRATION_ENV = "HELIOS_BASE_DRIVE_CALIBRATION"
SCALE_BOUNDS = (0.5, 2.0)
LAG_MAX_S = 1.5


def acp_notify(action_id, status, result):
    _acp(action_id, status, result, tool="base_drive")


def _number(args, name):
    value = args.get(name, 0)
    if value is None:
        return 0.0
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise ValueError(f"{name} must be a finite number")
    return float(value)


def _is_number(value):
    return not isinstance(value, bool) and isinstance(value, (int, float)) and math.isfinite(value)


def _valid(key, value):
    if key == "error":
        points = value if isinstance(value, list) else [None]
        if not all(isinstance(p, list) and len(p) == 2 and all(map(_is_number, p)) for p in points):
            return False
        speeds = [0.0] + [p[0] for p in points]
        return all(a < b for a, b in zip(speeds, speeds[1:]))
    low, high = {"scale": SCALE_BOUNDS, "lag_s": (0.0, LAG_MAX_S)}.get(key, (1e-3, math.inf))
    return _is_number(value) and low <= value <= high


def _calibrate(table, name, override):
    """The table with the values of one override (config or environment) put in; ValueError if invalid."""
    table = {direction: dict(values) for direction, values in table.items()}
    if override is None:
        return table
    if not isinstance(override, dict):
        raise ValueError(f"{name} must map directions to calibration values")
    for direction, values in override.items():
        if direction not in table or not isinstance(values, dict) or set(values) - set(table[direction]):
            raise ValueError(f"{name}: unknown direction or value in {direction}: {values}")
        for key, value in values.items():
            if not _valid(key, value):
                raise ValueError(f"{name}: invalid {direction}.{key}: {value}")
            table[direction][key] = value
    return table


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
        self._max_linear = _positive(config, "chassis_max_linear_m_s", MAX_LINEAR_M_S)
        self._max_angular_deg = _positive(config, "chassis_max_angular_deg_s", MAX_ANGULAR_DEG_S)
        if self._max_linear > MAX_LINEAR_M_S or self._max_angular_deg > MAX_ANGULAR_DEG_S:
            raise ValueError(f"base_drive limits may only be lowered below the tested {MAX_LINEAR_M_S:g} m/s "
                             f"and {MAX_ANGULAR_DEG_S:g}°/s")
        self._max_duration = _positive(config, "chassis_max_duration_s", DEFAULT_MAX_DURATION_S)
        if not MOVE_MIN_DURATION_S <= self._max_duration <= MOVE_MAX_DURATION_S:
            raise ValueError(f"chassis_max_duration_s must be between {MOVE_MIN_DURATION_S:g} "
                             f"and {MOVE_MAX_DURATION_S:g} s")
        # Off unless the deployment opts in (empty variable: config.yaml decides).
        self._enabled = _flag("HELIOS_CHASSIS_MOTION_ENABLED", config, "chassis_motion_enabled")
        self._allow_lateral = _flag("HELIOS_CHASSIS_ALLOW_LATERAL", config, "chassis_allow_lateral")
        self._calibration = _calibrate(CALIBRATION, "chassis_calibration", config.get("chassis_calibration"))
        self._calibration_error = None
        try:
            env = os.environ.get(CALIBRATION_ENV)
            self._calibration = _calibrate(self._calibration, CALIBRATION_ENV, json.loads(env) if env else None)
        except ValueError as exc:
            # Typed at deployment: a slip must neither stop the driver's other cards nor let this
            # one move with values the operator did not intend.
            self._calibration_error = f"{CALIBRATION_ENV} is not usable: {exc}"
            print(f"[base_drive] move is refused: {self._calibration_error}", flush=True)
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
            "duration_s": {"type": "number", "minimum": MOVE_MIN_DURATION_S, "maximum": self._max_duration,
                           "description": f"Nominal duration in seconds ({MOVE_MIN_DURATION_S:g} to "
                                          f"{self._max_duration:g}); the speed is applied for a calibrated "
                                          "time so that the base covers speed x duration"},
        }
        move_params = ["vx", "vy", "vyaw", "duration_s"] if self._allow_lateral else ["vx", "vyaw", "duration_s"]
        schema = {
            "type": "object", "properties": props, "required": ["action"],
            "x-action-params": {
                "move": {"params": move_params,
                         "description": "Drive open loop at vx m/s and vyaw degrees/s to cover speed x duration_s, "
                                        "then stop; the result reports the measured error"},
                # Core hides start/stop/info from the canvas action list (system actions), so manual
                # stopping needs a public action, as on G1 loco.
                "stop_move": {"params": [], "description": "Stop the base: zero the speed and release speed "
                                                         "control; completes once the stop is confirmed"},
                "stop": {"params": [], "description": "Stop the base immediately"},
                "info": {"params": [], "description": "Limits, motion switches, calibration and the last "
                                                     "move's result"},
            },
            "x-completion": {"actions": ["move", "stop_move"],
                             "timeout": math.ceil(self._max_duration + COMPLETION_OVERHEAD_S),
                             "grace": MOVE_COMPLETION_GRACE_S},
            "x-resource": "base",
            "x-hooks": {"on_interrupt_motion": {"action": "stop_move"},
                        "on_interrupt_all": {"action": "stop_move"}},
        }
        return [tool("base_drive", "actuator",
                     f"Helios 底盘移动：按速度和时长开环移动（≤{lin:g} m/s、≤{ang:g}°/s、单次≤{self._max_duration:g} s），目标距离为速度×时长；"
                     "发令时长按各方向标定值换算，停稳后返回实测位移和误差；stop_move 停车。",
                     schema)]

    # ── dispatch ─────────────────────────────────────────────────────────
    def dispatch(self, action, args):
        if action == "info":
            return self._info()
        if action != "move":
            return super().dispatch(action, args)  # start, stop, stop_move; unknown -> None
        if not self._enabled:
            raise RuntimeError("chassis movement is disabled (chassis_motion_enabled / HELIOS_CHASSIS_MOTION_ENABLED)")
        if self._calibration_error:
            raise RuntimeError(self._calibration_error)
        vx, vy, vyaw, duration = self._validate(args)
        move = plan(vx, vy, vyaw, duration, self._calibration)
        if move.command_s > self._max_duration + COMMAND_MARGIN_S:
            raise ValueError(f"the calibrated command time {move.command_s:.0f} s is too long; shorten duration_s")
        if move.command_s < MIN_COMMAND_S:
            raise ValueError("the move is too small: the base would not start before it has to stop; "
                             "raise the speed or duration_s")
        timeout = OVERHEAD_S + max(duration, move.command_s)
        target = {"forward_m": round(vx * duration, 6), "left_m": round(vy * duration, 6),
                  "yaw_deg": round(vyaw * duration, 6)}

        def launch(action_id):
            self._launch(vx, vy, vyaw, timeout, action_id, duration=duration)
            self._active = {"action_id": action_id, "vx": vx, "vy": vy, "vyaw": vyaw, "duration_s": duration}

        return self._start(launch, {
            "duration_s": duration, "vx_m_s": vx, "vy_m_s": vy, "vyaw_deg_s": vyaw,
            "applied_duration_s": round(move.command_s, 3),
            # Core waits this long (dynamic completion budget); the worker is killed after timeout + 10 s.
            "expected_duration_s": timeout + 10.0, "nominal_velocity_target": target})

    def _validate(self, args):
        if args.get("duration_s") is None:
            raise ValueError("duration_s is required")
        duration = _number(args, "duration_s")
        if not MOVE_MIN_DURATION_S <= duration <= self._max_duration:
            raise ValueError(f"duration_s must be between {MOVE_MIN_DURATION_S:g} and {self._max_duration:g} s")
        vx, vy, vyaw = (_number(args, key) for key in ("vx", "vy", "vyaw"))
        if vy and not self._allow_lateral:
            raise ValueError("lateral movement (vy) is disabled (chassis_allow_lateral / HELIOS_CHASSIS_ALLOW_LATERAL)")
        if math.hypot(vx, vy) > self._max_linear + 1e-9:
            raise ValueError(f"vx and vy together exceed the configured limit {self._max_linear:g} m/s")
        if abs(vyaw) > self._max_angular_deg + 1e-9:
            raise ValueError(f"vyaw exceeds the configured limit ±{self._max_angular_deg:g} deg/s")
        if vx == 0 and vy == 0 and vyaw == 0:
            raise ValueError("move needs a non-zero vx, vy or vyaw")
        return vx, vy, vyaw, duration

    def _stop_move_async(self):
        reply = super()._stop_move_async()
        if "action_id" in reply:  # the static timeout is sized for the longest move
            reply["expected_duration_s"] = STOP_BUDGET_S
        return reply

    def _launch(self, vx, vy, vyaw, timeout, action_id=None, duration=0.0):
        """Called under _lock. No action id means a stop-only recovery worker."""
        extra = [str(vx), str(vy), str(vyaw), str(duration), json.dumps(self._calibration)]
        return self._spawn(Path(__file__).with_name("base_drive_worker.py"), extra, timeout, action_id)

    # ── results ──────────────────────────────────────────────────────────
    def _complete(self, action_id, status, result):
        if action_id.startswith("helios_move_"):
            with self._info_lock:
                active = self._active if self._active and self._active["action_id"] == action_id else {}
                self._active = None
                self._last_move = {**active, "action_id": action_id, "status": status,
                                   "finished": time.strftime("%H:%M:%S"), **result}
        super()._complete(action_id, status, result)

    def _info(self):
        with self._info_lock:
            last = self._last_move
        busy = self.busy()
        return {"state": "moving" if busy else "ready",
                "motion_enabled": self._enabled,
                "limits": {"max_linear_m_s": self._max_linear, "max_angular_deg_s": self._max_angular_deg,
                           "min_duration_s": MOVE_MIN_DURATION_S, "max_duration_s": self._max_duration,
                           "lateral_enabled": self._allow_lateral},
                "calibration": self._calibration,
                "calibration_error": self._calibration_error,
                "stop_fault": self._stop_fault,
                "last_move": last}
