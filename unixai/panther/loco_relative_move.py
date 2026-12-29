"""Closed-loop omnidirectional relative base motion for UniX AI Panther.

Pure odometry local closed-loop control (no LiDAR obstacle avoidance):
- Reuses PantherDevice's domain-0 /odom stream (checking freshness, pose validity,
  _odom_segment continuity, and step-jump bounds) with unwrapped heading.
- Runs a 20 Hz proportional + braking-envelope deceleration loop publishing
  bounded /cmd_vel commands (strictly within Panther base_drive caps).
- Coordinates chassis ownership bidirectionally with base_drive, base_servo,
  and controlled_spatial via PantherDevice._base_gate.
- Enforces stall and total-timeout watchdogs, confirmed zero-velocity stop,
  interrupt hooks, and gated ACP async completion callbacks.
"""

from __future__ import annotations

import math
import threading
import time
from dataclasses import dataclass
from typing import Callable
from uuid import uuid4

from common.snapshot_archive import AdmittedAction, CompletionGate
from contracts import finite_number

# --- Anchored to existing Panther base_drive / base_servo contracts ---
MAX_DISTANCE_M = 5.0
MAX_YAW_DEG = 180.0
DEFAULT_PUBLISH_RATE_HZ = 20.0            # Matches base_drive.publish_rate_hz
DEFAULT_MAX_ODOM_AGE_S = 0.5              # Matches base_servo.MAX_OBS_AGE_MS = 500
DEFAULT_STOP_REPETITIONS = 5              # Matches base_drive.stop_repetitions
DEFAULT_STOP_MATCH_TIMEOUT_S = 3.0        # Matches base_drive.stop_match_timeout_s
DEFAULT_RESPONSE_BARRIER_S = 5.0          # Matches HEAD_GESTURE_RESPONSE_BARRIER_S

# --- Hardware-validated tolerances (Beijing 3F Panther Pro 10.100.129.74, 2026-12-24;
#     see VALIDATION.md: worst observed was 1.33 cm / 0.43 deg on 65d5c5a and
#     1.24 cm / 0.48 deg on d07025d across all tiers including fast 0.50 m/s) ---
DEFAULT_POS_TOL_M = 0.025
DEFAULT_POS_AIM_M = 0.015
DEFAULT_YAW_TOL_DEG = 1.5
DEFAULT_YAW_AIM_DEG = 0.8

# --- Internal controller/guard constants (conservative engineering estimates) ---
# The loop enforces the selected tier speed (slow/normal/fast); _publish_bounded
# hard-clamps to Panther's base_drive ceiling as a last-resort guard.
# Note: this card does not enforce a sustained-overspeed latch on measured /odom
# twist (see README.md residual-risk note for external /cmd_vel authorities).
DEFAULT_COMPLETION_TIMEOUT_S = 120
DEFAULT_MAX_MOTION_TIMEOUT_S = 100.0
DEFAULT_KP_LINEAR = 1.2
DEFAULT_KP_ANGULAR = 1.5
DEFAULT_KP_HEADING_HOLD = 0.8
DEFAULT_LINEAR_ACCEL_MPS2 = 0.40
DEFAULT_LINEAR_DECEL_MPS2 = 0.30
DEFAULT_ANGULAR_ACCEL_DEG_S2 = 45.0
DEFAULT_ANGULAR_DECEL_DEG_S2 = 35.0
DEFAULT_MIN_LINEAR_MPS = 0.035
DEFAULT_MIN_ANGULAR_DEG_S = 4.0
DEFAULT_HEADING_HOLD_MAX_DEG_S = 15.0
DEFAULT_HEADING_HOLD_DEADBAND_DEG = 0.5

# Jump guard scales by sample interval dt (speed_limit * factor * dt + slack)
# rather than a fixed per-poll constant, tolerating loop jitter while catching
# discontinuous /odom resets (cf. unitree/g1/relative_feedback.py).
DEFAULT_POS_JUMP_SLACK_M = 0.05
DEFAULT_YAW_JUMP_SLACK_DEG = 5.0
DEFAULT_JUMP_SPEED_FACTOR = 1.5

# Tighter stall guard (estimated): base cap 2.0 s, further scaled by tier speed
# via max_stall_travel_m / max_stall_yaw_deg (with a 0.8 s wake-up floor) so
# blind pushing stays <= ~0.40 m across slow (0.15), normal (0.30), and fast (0.50 m/s).
DEFAULT_STALL_TIMEOUT_S = 2.0
DEFAULT_STALL_MIN_TIMEOUT_S = 0.8
DEFAULT_MAX_STALL_TRAVEL_M = 0.40
DEFAULT_MAX_STALL_YAW_DEG = 30.0
DEFAULT_STALL_POS_EPS_M = 0.01
DEFAULT_STALL_YAW_EPS_DEG = 1.0

DEFAULT_SETTLE_WINDOW_S = 0.25
DEFAULT_SETTLE_TIMEOUT_S = 2.0
DEFAULT_SETTLE_POS_M = 0.005
DEFAULT_SETTLE_YAW_DEG = 0.5
DEFAULT_SETTLE_LINEAR_MPS = 0.02
DEFAULT_SETTLE_ANGULAR_DEG_S = 2.0

DEFAULT_MAX_CORRECTIONS = 2
DEFAULT_STOP_PUBLISH_DURATION_S = 1.0     # Matches base_drive.stop_publish_duration_s

SPEED_TIERS = ("slow", "normal", "fast")
DEFAULT_SPEED_PRESETS = {
    "slow": (0.15, 15.0),
    "normal": (0.30, 30.0),
    "fast": (0.50, 45.0),
}


def _positive_number(value, field: str) -> float:
    number = finite_number(value, field)
    if number <= 0.0:
        raise ValueError(f"{field} must be positive")
    return number


def _non_negative_number(value, field: str) -> float:
    number = finite_number(value, field)
    if number < 0.0:
        raise ValueError(f"{field} must not be negative")
    return number


class MotionAbort(Exception):
    """Structured abort reason surfaced in terminal motion results."""

    def __init__(self, reason: str, message: str):
        super().__init__(message)
        self.reason = reason
        self.message = message


@dataclass(frozen=True)
class Pose2D:
    x: float
    y: float
    yaw: float
    vx: float | None
    vy: float | None
    wz: float | None


def quat_to_yaw(quaternion) -> float:
    """Extract planar yaw (rad) from a finite, non-zero [x, y, z, w] quaternion."""
    if not isinstance(quaternion, (list, tuple)) or len(quaternion) != 4:
        raise ValueError("quaternion must contain 4 numbers")
    qx, qy, qz, qw = (finite_number(v, f"quaternion[{i}]") for i, v in enumerate(quaternion))
    norm = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    if not math.isfinite(norm) or norm < 1e-6:
        raise ValueError("quaternion norm is zero")
    qx, qy, qz, qw = qx / norm, qy / norm, qz / norm, qw / norm
    siny_cosp = 2.0 * (qw * qz + qx * qy)
    cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
    return math.atan2(siny_cosp, cosy_cosp)


def rotate_2d(x: float, y: float, angle: float) -> tuple[float, float]:
    c, s = math.cos(angle), math.sin(angle)
    return c * x - s * y, s * x + c * y


class OdomTracker:
    """Validate /odom freshness, segment continuity, dt-scaled jumps, and unwrap yaw.

    All bounds are caller-supplied (keyword-only). ``odom_stamp_regressed`` guards
    callers that reuse a single segment identifier across timestamp resets;
    PantherDevice._on_odom rotates ``segment`` on regression so live regressions
    trip ``odom_segment_changed`` first.
    """

    def __init__(
        self,
        *,
        max_age_s: float,
        max_linear_mps: float,
        max_angular_rad_s: float,
        pos_jump_slack_m: float,
        yaw_jump_slack_rad: float,
        jump_speed_factor: float,
    ):
        self.max_age_s = max_age_s
        self.max_linear_mps = max_linear_mps
        self.max_angular_rad_s = max_angular_rad_s
        self.pos_jump_slack_m = pos_jump_slack_m
        self.yaw_jump_slack_rad = yaw_jump_slack_rad
        self.jump_speed_factor = jump_speed_factor
        self.segment: str | None = None
        self.last_stamp_ns: int | None = None
        self.last_x: float | None = None
        self.last_y: float | None = None
        self.last_raw_yaw: float | None = None
        self.unwrapped_yaw: float | None = None
        self.latest: Pose2D | None = None

    def read(self, snapshot: dict | None, now: float) -> Pose2D:
        if not isinstance(snapshot, dict):
            raise MotionAbort("odom_unavailable", "no /odom feedback available")
        received = snapshot.get("received")
        if isinstance(received, bool) or not isinstance(received, (int, float)) or not math.isfinite(received):
            raise MotionAbort("odom_invalid", "/odom receive timestamp is invalid")
        age = now - float(received)
        if age > self.max_age_s:
            raise MotionAbort("odom_stale", f"/odom feedback is stale ({age:.2f}s > {self.max_age_s:.2f}s)")

        segment = snapshot.get("segment")
        if not isinstance(segment, str) or not segment:
            raise MotionAbort("odom_invalid", "/odom segment identifier is missing")
        if self.segment is None:
            self.segment = segment
        elif segment != self.segment:
            raise MotionAbort("odom_segment_changed", "/odom segment changed during motion")

        stamp_ns = snapshot.get("stamp_ns")
        if isinstance(stamp_ns, bool) or not isinstance(stamp_ns, int) or stamp_ns <= 0:
            raise MotionAbort("odom_invalid", "/odom measurement timestamp is invalid")
        if self.last_stamp_ns is not None and stamp_ns < self.last_stamp_ns:
            raise MotionAbort("odom_stamp_regressed", "/odom timestamp regressed during motion")

        pose = snapshot.get("pose")
        if not isinstance(pose, dict):
            raise MotionAbort("odom_invalid", "/odom pose is unavailable or invalid")
        pos = pose.get("position")
        quat = pose.get("quaternion")
        if not isinstance(pos, (list, tuple)) or len(pos) < 2:
            raise MotionAbort("odom_invalid", "/odom position is invalid")
        try:
            px = finite_number(pos[0], "odom.position[0]")
            py = finite_number(pos[1], "odom.position[1]")
            raw_yaw = quat_to_yaw(quat)
        except ValueError as exc:
            raise MotionAbort("odom_invalid", f"/odom pose validation failed: {exc}") from exc

        if self.last_raw_yaw is None:
            unwrapped = raw_yaw
        else:
            dt = max(0.0, (stamp_ns - self.last_stamp_ns) / 1_000_000_000.0)
            dyaw = math.remainder(raw_yaw - self.last_raw_yaw, math.tau)
            dpos = math.hypot(px - self.last_x, py - self.last_y)
            pos_limit = self.jump_speed_factor * self.max_linear_mps * dt + self.pos_jump_slack_m
            yaw_limit = self.jump_speed_factor * self.max_angular_rad_s * dt + self.yaw_jump_slack_rad
            if dpos > pos_limit or abs(dyaw) > yaw_limit:
                raise MotionAbort(
                    "odom_jump",
                    f"/odom pose jumped over dt={dt:.3f}s (pos={dpos:.3f}m>{pos_limit:.3f}m, "
                    f"yaw={math.degrees(abs(dyaw)):.1f}deg>{math.degrees(yaw_limit):.1f}deg)",
                )
            unwrapped = self.unwrapped_yaw + dyaw

        self.last_stamp_ns = stamp_ns
        self.last_x = px
        self.last_y = py
        self.last_raw_yaw = raw_yaw
        self.unwrapped_yaw = unwrapped

        def _opt_float(key: str) -> float | None:
            val = snapshot.get(key)
            if val is None or isinstance(val, bool):
                return None
            if isinstance(val, (int, float)) and math.isfinite(val):
                return float(val)
            return None

        reading = Pose2D(
            x=px,
            y=py,
            yaw=unwrapped,
            vx=_opt_float("vx"),
            vy=_opt_float("vy"),
            wz=_opt_float("wz"),
        )
        self.latest = reading
        return reading


def build_speed_presets(config: dict, drive_config: dict) -> tuple[float, float, dict[str, tuple[float, float]]]:
    """Resolve hard caps and slow/normal/fast speed tiers bounded by base_drive."""
    hard_linear = _positive_number(drive_config.get("max_linear_mps", 0.50), "base_drive.max_linear_mps")
    hard_angular_deg = _positive_number(drive_config.get("max_angular_deg_s", 45.0), "base_drive.max_angular_deg_s")

    cfg_linear = _positive_number(config.get("max_linear_mps", hard_linear), "loco_relative_move.max_linear_mps")
    cfg_angular_deg = _positive_number(
        config.get("max_angular_deg_s", hard_angular_deg), "loco_relative_move.max_angular_deg_s"
    )
    if cfg_linear > hard_linear or cfg_angular_deg > hard_angular_deg:
        raise ValueError(
            "loco_relative_move speed cap exceeds Panther base_drive limits "
            f"({hard_linear:g} m/s, {hard_angular_deg:g} deg/s)"
        )

    raw_presets = config.get("speed_presets") or {}
    presets: dict[str, tuple[float, float]] = {}
    for tier in SPEED_TIERS:
        default_lin, default_ang = DEFAULT_SPEED_PRESETS[tier]
        tier_cfg = raw_presets.get(tier) if isinstance(raw_presets, dict) else None
        if isinstance(tier_cfg, dict):
            lin = _positive_number(tier_cfg.get("linear_mps", default_lin), f"speed_presets.{tier}.linear_mps")
            ang = _positive_number(tier_cfg.get("angular_deg_s", default_ang), f"speed_presets.{tier}.angular_deg_s")
        else:
            lin, ang = default_lin, default_ang
        presets[tier] = (min(lin, cfg_linear), min(ang, cfg_angular_deg))
    return cfg_linear, cfg_angular_deg, presets


def validate_relative_move(
    args: dict,
    *,
    max_distance_m: float = MAX_DISTANCE_M,
    max_yaw_deg: float = MAX_YAW_DEG,
) -> tuple[float, float, float, str]:
    """Validate relative move arguments and return (x, y, yaw_deg, speed)."""
    x = finite_number(args.get("x", 0.0) if args.get("x") is not None else 0.0, "x")
    y = finite_number(args.get("y", 0.0) if args.get("y") is not None else 0.0, "y")
    yaw_deg = finite_number(args.get("yaw_deg", 0.0) if args.get("yaw_deg") is not None else 0.0, "yaw_deg")
    planar_distance = math.hypot(x, y)
    if planar_distance > max_distance_m + 1e-9:
        raise ValueError(
            f"planar displacement hypot(x, y)={planar_distance:.3f}m exceeds limit {max_distance_m:g}m"
        )
    if abs(yaw_deg) > max_yaw_deg + 1e-9:
        raise ValueError(f"yaw_deg={yaw_deg:g} exceeds limit [-{max_yaw_deg:g}, {max_yaw_deg:g}] deg")
    raw_speed = args.get("speed")
    speed = "normal" if raw_speed is None else str(raw_speed)
    if speed not in SPEED_TIERS:
        raise ValueError(f"speed must be one of {', '.join(SPEED_TIERS)}")
    return x, y, yaw_deg, speed


class LocoRelativeMovePlugin:
    """Panther closed-loop omnidirectional relative-move actuator card."""

    NAME = "loco_relative_move"

    def __init__(
        self,
        device,
        config: dict | None = None,
        *,
        notify: Callable | None = None,
        clock: Callable[[], float] = time.monotonic,
        sleep: Callable[[float], None] = time.sleep,
    ):
        self.device = device
        self._cfg = dict(config or {})
        drive_cfg = dict(device._cfg.get("plugins", {}).get("base_drive", {}))
        self._hard_linear_mps, self._hard_angular_deg_s, self._speed_presets = build_speed_presets(
            self._cfg, drive_cfg
        )
        self._hard_angular_rad_s = math.radians(self._hard_angular_deg_s)

        self._max_distance_m = _positive_number(self._cfg.get("max_distance_m", MAX_DISTANCE_M), "max_distance_m")
        if self._max_distance_m > MAX_DISTANCE_M:
            raise ValueError(f"max_distance_m cannot exceed {MAX_DISTANCE_M:g} m")
        self._max_yaw_deg = _positive_number(self._cfg.get("max_yaw_deg", MAX_YAW_DEG), "max_yaw_deg")
        if self._max_yaw_deg > MAX_YAW_DEG:
            raise ValueError(f"max_yaw_deg cannot exceed {MAX_YAW_DEG:g} deg")

        self._publish_rate_hz = _positive_number(
            self._cfg.get("publish_rate_hz", drive_cfg.get("publish_rate_hz", DEFAULT_PUBLISH_RATE_HZ)),
            "publish_rate_hz",
        )
        self._pos_tol_m = _positive_number(self._cfg.get("pos_tol_m", DEFAULT_POS_TOL_M), "pos_tol_m")
        self._pos_aim_m = min(self._pos_tol_m, DEFAULT_POS_AIM_M)
        self._yaw_tol_deg = _positive_number(self._cfg.get("yaw_tol_deg", DEFAULT_YAW_TOL_DEG), "yaw_tol_deg")
        self._yaw_tol_rad = math.radians(self._yaw_tol_deg)
        self._yaw_aim_rad = min(self._yaw_tol_rad, math.radians(DEFAULT_YAW_AIM_DEG))

        self._kp_linear = DEFAULT_KP_LINEAR
        self._kp_angular = DEFAULT_KP_ANGULAR
        self._kp_heading_hold = DEFAULT_KP_HEADING_HOLD
        self._linear_accel = DEFAULT_LINEAR_ACCEL_MPS2
        self._linear_decel = DEFAULT_LINEAR_DECEL_MPS2
        self._angular_accel = math.radians(DEFAULT_ANGULAR_ACCEL_DEG_S2)
        self._angular_decel = math.radians(DEFAULT_ANGULAR_DECEL_DEG_S2)
        self._min_linear_mps = DEFAULT_MIN_LINEAR_MPS
        self._min_angular_rad_s = math.radians(DEFAULT_MIN_ANGULAR_DEG_S)
        self._heading_hold_max_rad_s = math.radians(DEFAULT_HEADING_HOLD_MAX_DEG_S)
        self._heading_hold_deadband_rad = math.radians(DEFAULT_HEADING_HOLD_DEADBAND_DEG)

        self._max_odom_age_s = _positive_number(self._cfg.get("max_odom_age_s", DEFAULT_MAX_ODOM_AGE_S), "max_odom_age_s")
        self._pos_jump_slack_m = DEFAULT_POS_JUMP_SLACK_M
        self._yaw_jump_slack_rad = math.radians(DEFAULT_YAW_JUMP_SLACK_DEG)
        self._jump_speed_factor = DEFAULT_JUMP_SPEED_FACTOR

        self._stall_timeout_s = _positive_number(
            self._cfg.get("stall_timeout_s", DEFAULT_STALL_TIMEOUT_S), "stall_timeout_s"
        )
        self._stall_min_timeout_s = min(self._stall_timeout_s, DEFAULT_STALL_MIN_TIMEOUT_S)
        self._max_stall_travel_m = _positive_number(
            self._cfg.get("max_stall_travel_m", DEFAULT_MAX_STALL_TRAVEL_M),
            "max_stall_travel_m",
        )
        self._max_stall_yaw_rad = math.radians(DEFAULT_MAX_STALL_YAW_DEG)
        self._stall_pos_eps_m = DEFAULT_STALL_POS_EPS_M
        self._stall_yaw_eps_rad = math.radians(DEFAULT_STALL_YAW_EPS_DEG)

        self._settle_window_s = DEFAULT_SETTLE_WINDOW_S
        self._settle_timeout_s = DEFAULT_SETTLE_TIMEOUT_S
        self._settle_pos_m = DEFAULT_SETTLE_POS_M
        self._settle_yaw_rad = math.radians(DEFAULT_SETTLE_YAW_DEG)
        self._settle_linear_mps = DEFAULT_SETTLE_LINEAR_MPS
        self._settle_angular_rad_s = math.radians(DEFAULT_SETTLE_ANGULAR_DEG_S)
        self._max_corrections = DEFAULT_MAX_CORRECTIONS

        raw_stop_reps = self._cfg.get("stop_repetitions", drive_cfg.get("stop_repetitions", DEFAULT_STOP_REPETITIONS))
        if isinstance(raw_stop_reps, bool) or not isinstance(raw_stop_reps, int) or raw_stop_reps < 1:
            raise ValueError("stop_repetitions must be a positive integer")
        self._stop_repetitions = raw_stop_reps
        self._stop_publish_duration_s = _positive_number(
            self._cfg.get(
                "stop_publish_duration_s",
                drive_cfg.get("stop_publish_duration_s", DEFAULT_STOP_PUBLISH_DURATION_S),
            ),
            "stop_publish_duration_s",
        )
        self._stop_match_timeout_s = _positive_number(
            self._cfg.get("stop_match_timeout_s", drive_cfg.get("stop_match_timeout_s", DEFAULT_STOP_MATCH_TIMEOUT_S)),
            "stop_match_timeout_s",
        )
        self._max_motion_timeout_s = _positive_number(
            self._cfg.get("max_motion_timeout_s", DEFAULT_MAX_MOTION_TIMEOUT_S), "max_motion_timeout_s"
        )
        self._completion_timeout_s = max(
            int(math.ceil(self._max_motion_timeout_s + self._stop_match_timeout_s + self._stop_publish_duration_s + 15)),
            DEFAULT_COMPLETION_TIMEOUT_S,
        )
        self._response_barrier_s = _non_negative_number(
            self._cfg.get("response_barrier_s", DEFAULT_RESPONSE_BARRIER_S), "response_barrier_s"
        )

        if notify is None:
            from device import _notify_completion

            notify = _notify_completion
        self._notify = notify
        self._clock = clock
        self._sleep = sleep
        if sleep is time.sleep:
            self._wait = lambda cancel, seconds: cancel.wait(seconds)
        else:
            def _sleep_wait(cancel: threading.Event, seconds: float) -> bool:
                sleep(seconds)
                return cancel.is_set()
            self._wait = _sleep_wait

        self._state_lock = threading.RLock()
        self._stop_lock = threading.Lock()
        self._completion_gate = CompletionGate()
        self._active: dict | None = None
        self._admission_generation = 0
        self._stop_unconfirmed = False
        self._closed = False
        self._last_result: dict | None = None

    def get_tool(self) -> dict:
        slow_l, slow_a = self._speed_presets["slow"]
        norm_l, norm_a = self._speed_presets["normal"]
        fast_l, fast_a = self._speed_presets["fast"]
        speed_desc = (
            f"slow=({slow_l:g} m/s, {slow_a:g} deg/s), "
            f"normal=({norm_l:g} m/s, {norm_a:g} deg/s), "
            f"fast=({fast_l:g} m/s, {fast_a:g} deg/s)"
        )
        return {
            "name": self.NAME,
            "type": "actuator",
            "multiInstance": False,
            "description": (
                "Closed-loop omnidirectional relative base displacement and yaw control "
                "using /odom only (no LiDAR obstacle avoidance). Translates in the starting "
                f"body frame (hypot(x, y) <= {self._max_distance_m:g} m), settles, and aligns yaw "
                f"([-{self._max_yaw_deg:g}, {self._max_yaw_deg:g}] deg) within <= "
                f"{self._pos_tol_m * 100.0:g} cm and <= {self._yaw_tol_deg:g} deg "
                "with confirmed zero-velocity stop."
            ),
            "inputSchema": {
                "type": "object",
                "properties": {
                    "action": {"type": "string", "enum": ["start", "info", "move", "stop_move", "stop"]},
                    "x": {
                        "type": "number",
                        "minimum": -self._max_distance_m,
                        "maximum": self._max_distance_m,
                        "default": 0.0,
                        "description": f"[-{self._max_distance_m:g}, {self._max_distance_m:g}] m; +forward, -backward (starting body frame)",
                    },
                    "y": {
                        "type": "number",
                        "minimum": -self._max_distance_m,
                        "maximum": self._max_distance_m,
                        "default": 0.0,
                        "description": f"[-{self._max_distance_m:g}, {self._max_distance_m:g}] m; +left, -right (starting body frame; hypot(x, y) <= {self._max_distance_m:g} m)",
                    },
                    "yaw_deg": {
                        "type": "number",
                        "minimum": -self._max_yaw_deg,
                        "maximum": self._max_yaw_deg,
                        "default": 0.0,
                        "description": f"[-{self._max_yaw_deg:g}, {self._max_yaw_deg:g}] deg; +CCW (left), -CW (right)",
                    },
                    "speed": {
                        "type": "string",
                        "enum": list(SPEED_TIERS),
                        "default": "normal",
                        "description": f"Speed tier: {speed_desc}",
                    },
                },
                "required": ["action"],
                "additionalProperties": False,
                "x-action-params": {
                    "move": {
                        "params": ["x", "y", "yaw_deg", "speed"],
                        "description": "Execute closed-loop body-frame relative displacement and/or rotation using /odom (no obstacle avoidance)",
                    },
                    "stop_move": {"params": [], "description": "Stop and cancel the active relative move with confirmed zero velocity"},
                    "stop": {"params": [], "description": "Stop immediately and confirm zero velocity"},
                    "start": {"params": [], "description": "Check controller, /odom, and /cmd_vel readiness"},
                    "info": {"params": [], "description": "Read current relative move state and readiness"},
                },
                "x-resource": "base",
                "x-completion": {"actions": ["move"], "timeout": self._completion_timeout_s},
                "x-hooks": {
                    "on_interrupt_motion": {"action": "stop_move"},
                    "on_interrupt_all": {"action": "stop_move"},
                },
            },
        }

    def start(self) -> None:
        return None

    def stop(self) -> None:
        self.cancel_move("plugin_stop")

    def close(self) -> None:
        with self._state_lock:
            self._closed = True
        self.cancel_move("driver_shutdown")

    def is_active(self) -> bool:
        """True while a move is running or a previous stop has not been confirmed."""
        with self._state_lock:
            return self._active is not None or self._stop_unconfirmed

    def invalidate_preflight(self) -> None:
        """A chassis stop must also invalidate a move still waiting on ROS."""
        with self._state_lock:
            self._admission_generation += 1

    def response_sent(self, action_id) -> None:
        """Release the ACP completion barrier only for marked admitted actions."""
        if isinstance(action_id, AdmittedAction):
            self._completion_gate.release(str(action_id))

    def dispatch(self, action: str, args: dict) -> dict:
        if action in ("start", "info"):
            return self._status(check_ready=(action == "start"))
        if action in ("stop", "stop_move"):
            return self.cancel_move("cancelled_by_request")
        if action != "move":
            raise ValueError(f"unsupported loco_relative_move action: {action}")
        return self._start_move(args)

    def _make_tracker(self) -> OdomTracker:
        return OdomTracker(
            max_age_s=self._max_odom_age_s,
            max_linear_mps=self._hard_linear_mps,
            max_angular_rad_s=self._hard_angular_rad_s,
            pos_jump_slack_m=self._pos_jump_slack_m,
            yaw_jump_slack_rad=self._yaw_jump_slack_rad,
            jump_speed_factor=self._jump_speed_factor,
        )

    def _status(self, *, check_ready: bool) -> dict:
        odom_ok = False
        odom_error = None
        try:
            self._make_tracker().read(self.device.odom_snapshot(), self._clock())
            odom_ok = True
        except MotionAbort as exc:
            odom_error = exc.message

        topic = None
        cmd_topics = None
        controllers = None
        if check_ready:
            topic, cmd_topics = self.device.relative_move_prepare()
            controllers = self.device.controller_states()
            if not odom_ok:
                raise RuntimeError(f"/odom is not ready: {odom_error}")
        else:
            try:
                controllers = self.device.controller_states()
            except Exception:
                controllers = None

        # Controller queries can block. Report ownership after those waits.
        with self._state_lock:
            active = self._active
            stop_unconfirmed = self._stop_unconfirmed
            last_result = dict(self._last_result) if self._last_result else None
        if stop_unconfirmed:
            state = "stop_unconfirmed"
        elif active is not None:
            state = "running"
        elif odom_ok:
            state = "ready"
        else:
            state = "idle"

        payload = {
            "state": state,
            "active_action_id": active["action_id"] if active else None,
            "stop_confirmed": active is None and not stop_unconfirmed,
            "odom_ready": odom_ok,
            "odom_error": odom_error,
            "limits": {
                "max_distance_m": self._max_distance_m,
                "max_yaw_deg": self._max_yaw_deg,
                "max_linear_mps": self._hard_linear_mps,
                "max_angular_deg_s": self._hard_angular_deg_s,
            },
            "speed_presets": {
                tier: {"linear_mps": lin, "angular_deg_s": ang}
                for tier, (lin, ang) in self._speed_presets.items()
            },
            "obstacle_avoidance": False,
        }
        if topic is not None:
            payload["topic"] = topic
        if cmd_topics is not None:
            payload["cmd_topics"] = cmd_topics
        if controllers is not None:
            payload["controllers"] = controllers
        if last_result is not None:
            payload["last_result"] = last_result
        return payload

    def _compute_timeout_s(self, x: float, y: float, yaw_deg: float, max_v: float, max_w_deg_s: float) -> float:
        dist = math.hypot(x, y)
        est = (dist / max_v if dist > 0 else 0.0) + (abs(yaw_deg) / max_w_deg_s if yaw_deg != 0 else 0.0)
        budget = 12.0 + 2.5 * est
        return min(self._max_motion_timeout_s, max(10.0, budget))

    def _start_move(self, args: dict) -> dict:
        # A stop can arrive while this request waits for the chassis gate,
        # e.g. during servo readiness checks. Never nest the locks in reverse.
        with self._state_lock:
            generation = self._admission_generation
        x, y, yaw_deg, speed = validate_relative_move(
            args,
            max_distance_m=self._max_distance_m,
            max_yaw_deg=self._max_yaw_deg,
        )
        max_linear_mps, max_angular_deg_s = self._speed_presets[speed]
        max_angular_rad_s = math.radians(max_angular_deg_s)
        timeout_s = self._compute_timeout_s(x, y, yaw_deg, max_linear_mps, max_angular_deg_s)

        # Check state and non-servo ownership before any ROS wait.
        with self.device._base_gate:
            with self._state_lock:
                if generation != self._admission_generation:
                    raise RuntimeError("loco_relative_move preflight cancelled or superseded")
                if self._closed:
                    raise RuntimeError("loco_relative_move is shutting down")
                if self._stop_unconfirmed:
                    raise RuntimeError("previous loco_relative_move stop is unconfirmed; call stop first")
                if self._active is not None:
                    raise RuntimeError("loco_relative_move is already running; stop or cancel it first")

            if x == 0.0 and y == 0.0 and yaw_deg == 0.0:
                return {
                    "state": "idle",
                    "noop": True,
                    "requested": {"x": 0.0, "y": 0.0, "yaw_deg": 0.0, "speed": speed},
                    "position_error_m": 0.0,
                    "yaw_error_deg": 0.0,
                    "stop_confirmed": True,
                    "obstacle_avoidance": False,
                }
            if math.hypot(x, y) <= self._pos_tol_m and abs(yaw_deg) <= self._yaw_tol_deg:
                return {
                    "state": "idle",
                    "noop": True,
                    "requested_below_tolerance": True,
                    "reason": "requested_below_tolerance",
                    "requested": {"x": x, "y": y, "yaw_deg": yaw_deg, "speed": speed},
                    "tolerances": {"pos_tol_m": self._pos_tol_m, "yaw_tol_deg": self._yaw_tol_deg},
                    "stop_confirmed": True,
                    "obstacle_avoidance": False,
                }
            self.device.base_check_non_servo_available(self.NAME)

        # Run ROS preflight (controller/cmd_vel_timeout/topic match) OUTSIDE
        # _base_gate so slow ROS service waits never block base_servo's 10 ms watchdog.
        topic, cmd_topics = self.device.relative_move_prepare()

        with self.device._base_gate:
            with self._state_lock:
                if generation != self._admission_generation:
                    raise RuntimeError("loco_relative_move preflight cancelled or superseded")
                if self._closed:
                    raise RuntimeError("loco_relative_move is shutting down")
                if self._stop_unconfirmed:
                    raise RuntimeError("previous loco_relative_move stop is unconfirmed; call stop first")
                if self._active is not None:
                    raise RuntimeError("loco_relative_move is already running; stop or cancel it first")
            self.device.base_check_non_servo_available(self.NAME)
            if self.device.base_route() != topic:
                raise RuntimeError("base command topic changed during loco_relative_move preflight")

            tracker = self._make_tracker()
            try:
                initial_pose = tracker.read(self.device.odom_snapshot(), self._clock())
            except MotionAbort as exc:
                raise RuntimeError(f"cannot start loco_relative_move: {exc.message}") from exc

            if getattr(self.device, "_base_servo", None) is not None:
                self.device._base_servo.pause_for_explicit_command()
            self.device.base_check_available(self.NAME)

            action_id = f"panther_relmove_{uuid4().hex[:12]}"
            job = {
                "action_id": action_id,
                "cancel": threading.Event(),
                "motion_stopped": threading.Event(),
                "cancel_reason": "cancelled_by_request",
                "thread": None,
                "requested": {"x": x, "y": y, "yaw_deg": yaw_deg, "speed": speed},
                "max_linear_mps": max_linear_mps,
                "max_angular_rad_s": max_angular_rad_s,
                "timeout_s": timeout_s,
                "topic": topic,
                "tracker": tracker,
                "initial_pose": initial_pose,
            }
            worker = threading.Thread(
                target=self._run_worker,
                args=(job,),
                daemon=True,
                name="panther_loco_relative_move",
            )
            job["thread"] = worker
            with self._state_lock:
                # stop_move may have arrived during the servo's zero burst.
                if self._closed or generation != self._admission_generation:
                    raise RuntimeError("loco_relative_move preflight cancelled or superseded")
                self._admission_generation += 1
                self._completion_gate.open(action_id)
                self._active = job
            try:
                worker.start()
            except Exception:
                with self._state_lock:
                    if self._active is job:
                        self._active = None
                job["motion_stopped"].set()
                self._completion_gate.close(action_id)
                raise

        return {
            "state": "queued",
            "action_id": AdmittedAction(action_id),
            "requested": job["requested"],
            "speed_limits": {"linear_mps": max_linear_mps, "angular_deg_s": max_angular_deg_s},
            "timeout_s": round(timeout_s, 2),
            "topic": topic,
            "cmd_topics": cmd_topics,
            "control": "closed_loop_odom",
            "obstacle_avoidance": False,
        }

    def cancel_move(self, reason: str = "cancelled_by_request") -> dict:
        with self._stop_lock:
            with self._state_lock:
                self._admission_generation += 1
                active = self._active
                stop_unconfirmed = self._stop_unconfirmed
                if active is not None:
                    active["cancel_reason"] = reason
                    active["cancel"].set()
                    thread = active.get("thread")
                    action_id = active["action_id"]
                else:
                    thread = None
                    action_id = None

            if active is not None:
                wait_s = self._stop_match_timeout_s + self._stop_publish_duration_s + 2.0
                # Wait only until the worker has confirmed zero-velocity stop and
                # released chassis ownership, not on the background ACP response barrier.
                if thread is not threading.current_thread():
                    active["motion_stopped"].wait(timeout=wait_s)
                with self._state_lock:
                    still_running = self._active is active
                    unconfirmed = self._stop_unconfirmed
                    last = dict(self._last_result) if self._last_result else None
                if still_running or unconfirmed:
                    return {
                        "state": "stop_unconfirmed",
                        "stopped": False,
                        "stop_confirmed": False,
                        "reason": reason,
                        "action_id": action_id,
                        "last_result": last,
                    }
                # If the worker already reached its terminal state right as stop raced it,
                # surface that actual terminal outcome so this reply matches ACP completion.
                terminal_status = last.get("status") if last and last.get("action_id") == action_id else None
                terminal_reason = (
                    last.get("reason", reason) if last and last.get("action_id") == action_id else reason
                )
                return {
                    "state": "idle",
                    "stopped": terminal_status != "completed",
                    "stop_confirmed": True,
                    "reason": terminal_reason,
                    "action_id": action_id,
                    **({"terminal_status": terminal_status} if terminal_status is not None else {}),
                }

            if stop_unconfirmed:
                confirmed, zero_sent, stop_err = self._confirm_zero_stop()
                with self._state_lock:
                    self._stop_unconfirmed = not confirmed
                return {
                    "state": "idle" if confirmed else "stop_unconfirmed",
                    "stopped": confirmed,
                    "stop_confirmed": confirmed,
                    "zero_commands_sent": zero_sent,
                    "reason": reason,
                    "error": stop_err,
                }

            return {
                "state": "idle",
                "stopped": False,
                "stop_confirmed": True,
                "reason": reason,
                "action_id": None,
            }

    def _wait_step(self, cancel: threading.Event, seconds: float) -> bool:
        if cancel.is_set():
            return True
        if seconds <= 0.0:
            return cancel.is_set()
        return bool(self._wait(cancel, seconds))

    def _publish_bounded(self, vx: float, vy: float, wz: float) -> None:
        vx = max(-self._hard_linear_mps, min(self._hard_linear_mps, vx))
        vy = max(-self._hard_linear_mps, min(self._hard_linear_mps, vy))
        wz = max(-self._hard_angular_rad_s, min(self._hard_angular_rad_s, wz))
        try:
            self.device.relative_move_publish(vx, vy, wz)
        except Exception as exc:
            raise MotionAbort("command_failed", f"{type(exc).__name__}: {exc}") from exc

    def _confirm_zero_stop(self) -> tuple[bool, int, str | None]:
        """Synchronously confirm zero-velocity stop before releasing chassis ownership.

        Intentionally separate from PantherDevice._drive_stop_worker (which runs an
        async background retry thread for base_drive): loco_relative_move must hold
        zero velocity for stop_publish_duration_s synchronously inside _run_worker's
        finally block and latch _stop_unconfirmed if no matched subscriber receives it.
        """
        period = 1.0 / self._publish_rate_hz
        match_deadline = self._clock() + self._stop_match_timeout_s
        consecutive = 0
        hold_started: float | None = None
        last_error: str | None = None

        while True:
            now = self._clock()
            try:
                matched = bool(self.device.relative_move_publish(0.0, 0.0, 0.0))
            except Exception as exc:
                matched = False
                last_error = f"{type(exc).__name__}: {exc}"

            if matched:
                consecutive += 1
                if hold_started is None:
                    hold_started = now
                if consecutive >= self._stop_repetitions and (
                    now - hold_started >= self._stop_publish_duration_s
                ):
                    return True, consecutive, None
            else:
                consecutive = 0
                hold_started = None
                if now >= match_deadline:
                    return (
                        False,
                        0,
                        last_error or "no matched /cmd_vel subscriber received zero-velocity stop",
                    )
            self._sleep(period)

    def _settle(self, tracker: OdomTracker, cancel: threading.Event, deadline: float) -> tuple[Pose2D, bool]:
        """Hold zero velocity until odom pose and twist remain still for settle_window_s.

        Returns ``(pose, settled)``; ``settled`` is False when ``settle_timeout_s``
        expires before stillness is confirmed.
        """
        period = 1.0 / self._publish_rate_hz
        settle_deadline = min(deadline, self._clock() + self._settle_timeout_s)
        ref_pose: Pose2D | None = None
        still_since: float | None = None
        pose = tracker.read(self.device.odom_snapshot(), self._clock())

        while True:
            if cancel.is_set():
                raise MotionAbort("cancelled", "move cancelled")
            now = self._clock()
            if now >= deadline:
                raise MotionAbort("timeout", "relative move exceeded total timeout while settling")
            try:
                matched = bool(self.device.relative_move_publish(0.0, 0.0, 0.0))
            except Exception as exc:
                raise MotionAbort("command_failed", f"{type(exc).__name__}: {exc}") from exc
            if not matched:
                raise MotionAbort("subscriber_lost", "base command subscriber disappeared while settling")

            pose = tracker.read(self.device.odom_snapshot(), now)
            speed_ok = True
            if pose.vx is not None or pose.vy is not None:
                if math.hypot(pose.vx or 0.0, pose.vy or 0.0) > self._settle_linear_mps:
                    speed_ok = False
            if pose.wz is not None and abs(pose.wz) > self._settle_angular_rad_s:
                speed_ok = False

            if (
                ref_pose is not None
                and speed_ok
                and math.hypot(pose.x - ref_pose.x, pose.y - ref_pose.y) <= self._settle_pos_m
                and abs(pose.yaw - ref_pose.yaw) <= self._settle_yaw_rad
            ):
                if still_since is None:
                    still_since = now
                if now - still_since >= self._settle_window_s:
                    return pose, True
            else:
                ref_pose = pose
                still_since = now if speed_ok else None

            if now >= settle_deadline:
                return pose, False
            if self._wait_step(cancel, period):
                raise MotionAbort("cancelled", "move cancelled")

    def _linear_stall_timeout_s(self, max_v: float) -> float:
        budget_s = self._max_stall_travel_m / max_v if max_v > 0.0 else self._stall_timeout_s
        return min(self._stall_timeout_s, max(self._stall_min_timeout_s, budget_s))

    def _angular_stall_timeout_s(self, max_w: float) -> float:
        budget_s = self._max_stall_yaw_rad / max_w if max_w > 0.0 else self._stall_timeout_s
        return min(self._stall_timeout_s, max(self._stall_min_timeout_s, budget_s))

    def _translate_to(
        self,
        tracker: OdomTracker,
        cancel: threading.Event,
        deadline: float,
        tx: float,
        ty: float,
        heading_ref: float,
        max_v: float,
        max_w: float,
    ) -> Pose2D:
        period = 1.0 / self._publish_rate_hz
        pose = tracker.read(self.device.odom_snapshot(), self._clock())
        best_dist = math.hypot(tx - pose.x, ty - pose.y)
        last_progress_at = self._clock()
        stall_timeout_s = self._linear_stall_timeout_s(max_v)
        prev_v = 0.0
        hold_cap = min(max_w, self._heading_hold_max_rad_s, self._hard_angular_rad_s)

        while True:
            if cancel.is_set():
                raise MotionAbort("cancelled", "move cancelled")
            now = self._clock()
            if now >= deadline:
                raise MotionAbort("timeout", "relative move exceeded total timeout during translation")

            pose = tracker.read(self.device.odom_snapshot(), now)
            ex = tx - pose.x
            ey = ty - pose.y
            dist = math.hypot(ex, ey)
            if dist <= self._pos_aim_m:
                return pose

            if dist <= best_dist - self._stall_pos_eps_m:
                best_dist = dist
                last_progress_at = now
            elif now - last_progress_at >= stall_timeout_s:
                raise MotionAbort(
                    "stalled",
                    f"translation stalled for {now - last_progress_at:.1f}s (remaining={dist:.3f}m)",
                )

            bx, by = rotate_2d(ex, ey, -pose.yaw)
            v_prop = self._kp_linear * dist
            v_brake = math.sqrt(2.0 * self._linear_decel * max(dist, 0.0))
            v_desired = min(max_v, v_prop, v_brake)
            v_desired = max(v_desired, min(self._min_linear_mps, max_v))
            v_cmd = min(v_desired, prev_v + self._linear_accel * period)
            prev_v = v_cmd

            vx = v_cmd * (bx / dist)
            vy = v_cmd * (by / dist)

            yaw_err = heading_ref - pose.yaw
            if abs(yaw_err) > self._heading_hold_deadband_rad and self._kp_heading_hold > 0.0:
                wz = max(-hold_cap, min(hold_cap, self._kp_heading_hold * yaw_err))
            else:
                wz = 0.0

            self._publish_bounded(vx, vy, wz)
            if self._wait_step(cancel, period):
                raise MotionAbort("cancelled", "move cancelled")

    def _rotate_to(
        self,
        tracker: OdomTracker,
        cancel: threading.Event,
        deadline: float,
        target_yaw: float,
        max_w: float,
    ) -> Pose2D:
        period = 1.0 / self._publish_rate_hz
        pose = tracker.read(self.device.odom_snapshot(), self._clock())
        best_err = abs(target_yaw - pose.yaw)
        last_progress_at = self._clock()
        stall_timeout_s = self._angular_stall_timeout_s(max_w)
        prev_w = 0.0

        while True:
            if cancel.is_set():
                raise MotionAbort("cancelled", "move cancelled")
            now = self._clock()
            if now >= deadline:
                raise MotionAbort("timeout", "relative move exceeded total timeout during rotation")

            pose = tracker.read(self.device.odom_snapshot(), now)
            yaw_err = target_yaw - pose.yaw
            abs_err = abs(yaw_err)
            if abs_err <= self._yaw_aim_rad:
                return pose

            if abs_err <= best_err - self._stall_yaw_eps_rad:
                best_err = abs_err
                last_progress_at = now
            elif now - last_progress_at >= stall_timeout_s:
                raise MotionAbort(
                    "stalled",
                    f"rotation stalled for {now - last_progress_at:.1f}s (remaining={math.degrees(abs_err):.1f}deg)",
                )

            w_prop = self._kp_angular * abs_err
            w_brake = math.sqrt(2.0 * self._angular_decel * max(abs_err, 0.0))
            w_desired = min(max_w, w_prop, w_brake)
            w_desired = max(w_desired, min(self._min_angular_rad_s, max_w))
            w_cmd = min(w_desired, prev_w + self._angular_accel * period)
            prev_w = w_cmd

            wz = math.copysign(w_cmd, yaw_err)
            self._publish_bounded(0.0, 0.0, wz)
            if self._wait_step(cancel, period):
                raise MotionAbort("cancelled", "move cancelled")

    def _run_worker(self, job: dict) -> None:
        action_id = job["action_id"]
        cancel: threading.Event = job["cancel"]
        tracker: OdomTracker = job["tracker"]
        start_pose: Pose2D = job["initial_pose"]
        req = job["requested"]
        max_v = job["max_linear_mps"]
        max_w = job["max_angular_rad_s"]
        started_at = self._clock()
        deadline = started_at + job["timeout_s"]

        dx_world, dy_world = rotate_2d(req["x"], req["y"], start_pose.yaw)
        tx = start_pose.x + dx_world
        ty = start_pose.y + dy_world
        tyaw = start_pose.yaw + math.radians(req["yaw_deg"])

        status = "error"
        reason = "internal_error"
        error_message: str | None = None
        corrections = 0
        settled = True
        final_pose = start_pose

        try:
            need_translate = math.hypot(tx - start_pose.x, ty - start_pose.y) > self._pos_tol_m
            need_rotate = abs(tyaw - start_pose.yaw) > self._yaw_tol_rad
            heading_ref = start_pose.yaw

            if need_translate:
                self._translate_to(tracker, cancel, deadline, tx, ty, heading_ref, max_v, max_w)
                final_pose, phase_settled = self._settle(tracker, cancel, deadline)
                settled = settled and phase_settled

            if need_rotate:
                self._rotate_to(tracker, cancel, deadline, tyaw, max_w)
                heading_ref = tyaw
                final_pose, phase_settled = self._settle(tracker, cancel, deadline)
                settled = settled and phase_settled

            for attempt in range(self._max_corrections):
                dist = math.hypot(tx - final_pose.x, ty - final_pose.y)
                yaw_err = abs(tyaw - final_pose.yaw)
                if dist <= self._pos_tol_m and yaw_err <= self._yaw_tol_rad:
                    break
                corrections = attempt + 1
                if dist > self._pos_tol_m:
                    self._translate_to(tracker, cancel, deadline, tx, ty, heading_ref, max_v, max_w)
                    final_pose, phase_settled = self._settle(tracker, cancel, deadline)
                    settled = settled and phase_settled
                elif yaw_err > self._yaw_tol_rad:
                    self._rotate_to(tracker, cancel, deadline, tyaw, max_w)
                    heading_ref = tyaw
                    final_pose, phase_settled = self._settle(tracker, cancel, deadline)
                    settled = settled and phase_settled

            final_dist = math.hypot(tx - final_pose.x, ty - final_pose.y)
            final_yaw_err = abs(tyaw - final_pose.yaw)
            if final_dist <= self._pos_tol_m and final_yaw_err <= self._yaw_tol_rad:
                status = "completed"
                reason = "target_reached"
            else:
                status = "error"
                reason = "tolerance_not_reached"
                error_message = (
                    f"settled outside tolerance (pos={final_dist:.3f}m, "
                    f"yaw={math.degrees(final_yaw_err):.2f}deg)"
                )
        except MotionAbort as exc:
            if tracker.latest is not None:
                final_pose = tracker.latest
            if exc.reason == "cancelled":
                status = "cancelled"
                reason = job.get("cancel_reason") or "cancelled"
            else:
                status = "error"
                reason = exc.reason
                error_message = exc.message
        except Exception as exc:
            if tracker.latest is not None:
                final_pose = tracker.latest
            status = "error"
            reason = "motion_error"
            error_message = f"{type(exc).__name__}: {exc}"
        finally:
            try:
                stop_confirmed, zero_sent, stop_error = self._confirm_zero_stop()
            except Exception as exc:
                stop_confirmed, zero_sent, stop_error = False, 0, f"{type(exc).__name__}: {exc}"
            if not stop_confirmed:
                status = "error"
                reason = "stop_unconfirmed"
                error_message = (
                    f"{error_message}; {stop_error}" if error_message and stop_error else (stop_error or error_message)
                )

            actual_x_body, actual_y_body = rotate_2d(
                final_pose.x - start_pose.x, final_pose.y - start_pose.y, -start_pose.yaw
            )
            err_x_body, err_y_body = rotate_2d(tx - final_pose.x, ty - final_pose.y, -start_pose.yaw)
            pos_error_m = math.hypot(tx - final_pose.x, ty - final_pose.y)
            yaw_error_deg = math.degrees(tyaw - final_pose.yaw)

            try:
                elapsed_s = round(max(0.0, self._clock() - started_at), 2)
            except Exception:
                elapsed_s = 0.0

            result = {
                "reason": reason,
                "requested": req,
                "actual": {
                    "x": round(actual_x_body, 4),
                    "y": round(actual_y_body, 4),
                    "yaw_deg": round(math.degrees(final_pose.yaw - start_pose.yaw), 2),
                },
                "error": {
                    "x_m": round(err_x_body, 4),
                    "y_m": round(err_y_body, 4),
                    "position_m": round(pos_error_m, 4),
                    "yaw_deg": round(yaw_error_deg, 2),
                },
                "corrections": corrections,
                "settled": settled,
                "elapsed_s": elapsed_s,
                "stop_confirmed": stop_confirmed,
                "zero_commands_sent": zero_sent,
                "topic": job["topic"],
                "obstacle_avoidance": False,
            }
            if error_message:
                result["error_message"] = error_message

            with self._state_lock:
                self._stop_unconfirmed = not stop_confirmed
                self._last_result = {"action_id": action_id, "status": status, **result}
                if self._active is job:
                    self._active = None
            job["motion_stopped"].set()

            if not self._completion_gate.wait(action_id, self._response_barrier_s):
                print(
                    f"[completion] {self.NAME} action_id={action_id} response barrier timed out "
                    f"after {self._response_barrier_s:g}s; sending completion anyway",
                    flush=True,
                )
            self._notify(action_id, status, result, self.NAME)
