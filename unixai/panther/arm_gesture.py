"""ROS-free semantic dual-arm gesture planning and schema contracts for Panther."""

from __future__ import annotations

import math
from dataclasses import dataclass

from contracts import (
    ARM_MAX_SPEED_DEG_S,
    LEFT_ARM_JOINTS,
    RIGHT_ARM_JOINTS,
    finite_number,
    float_in_range,
    int_in_range,
    mirrored_arm_degrees,
)

ARM_GESTURE_ACTIONS = ("wave", "welcome", "raise", "handshake", "reset")

# Speed tier anchored to arm_control.max_speed_deg_s (30.0 deg/s in shipped
# config.yaml): low=0.4x (12 deg/s), hardware-verified across all five presets
# on Beijing 3F Panther Pro (VALIDATION.md, 2026-12-28). Faster tiers are
# omitted until every preset is verified at those speeds.
ARM_GESTURE_SPEED_RATIOS: dict[str, float] = {
    "low": 0.4,
}
ARM_GESTURE_SPEED_DEFAULT = "low"

# Bounded repetitions and hold durations matching completed hardware-verified
# runs (VALIDATION.md, 2026-12-28): cycles [1, 3], hold_s [0.5, 1.5] s.
ARM_GESTURE_CYCLES_MIN = 1
ARM_GESTURE_CYCLES_MAX = 3
ARM_GESTURE_CYCLES_DEFAULT = 2

ARM_GESTURE_HOLD_MIN_S = 0.5
ARM_GESTURE_HOLD_MAX_S = 1.5
ARM_GESTURE_HOLD_DEFAULT_S = 1.5

# Minimum trajectory duration for a non-zero gesture segment so short wrist
# sweeps stay smooth without jerky acceleration. Conservative engineering value.
ARM_GESTURE_MIN_SEGMENT_S = 0.6

# Conservative completion delivery buffer above worst-case gesture duration
# (covers controller switching and the 5 s ACP response barrier). Matches
# Panther head_gesture's pattern; over-estimate, not a measured bound.
ARM_GESTURE_COMPLETION_BUFFER_S = 20

# Default side and allowed sides per semantic gesture. Single-arm gestures
# (wave, raise, handshake) accept left or right; welcome and reset also accept
# mirrored both arms (matching the dual-arm paths hardware-verified on Panther).
ARM_GESTURE_DEFAULT_SIDE: dict[str, str] = {
    "wave": "right",
    "welcome": "both",
    "raise": "right",
    "handshake": "right",
    "reset": "both",
}
ARM_GESTURE_ALLOWED_SIDES: dict[str, tuple[str, ...]] = {
    "wave": ("left", "right"),
    "welcome": ("left", "right", "both"),
    "raise": ("left", "right"),
    "handshake": ("left", "right"),
    "reset": ("left", "right", "both"),
}

# Left-arm semantic preset waypoints in degrees for Panther's 8-DOF arm chain:
#   (joint_la0..joint_la7) =
#   (shoulder_rot, shoulder_abd/pitch, shoulder_raise/roll, elbow_rot,
#    elbow_flex, wrist_1, wrist_2, wrist_3).
# Every pose stays inside resource/panther.urdf limits and clears the torso/head
# via an explicit preparation frame before and after the peak gesture; right-arm
# targets are mirrored with ARM_MIRROR_SIGNS. Verified at low speed (12 deg/s)
# on Beijing 3F Panther Pro (10.100.129.74, VALIDATION.md, 2026-12-28).
_LEFT_POSES_DEG: dict[str, tuple[float, ...]] = {
    "wave_prep": (0.0, -35.0, 22.0, 0.0, -55.0, 0.0, 0.0, 0.0),
    "wave_a": (0.0, -65.0, 38.0, 12.0, -95.0, 0.0, -20.0, 0.0),
    "wave_b": (0.0, -65.0, 38.0, 42.0, -95.0, 0.0, 20.0, 0.0),
    "welcome_prep": (0.0, -25.0, 20.0, 0.0, -40.0, 0.0, 0.0, 0.0),
    "welcome_peak": (10.0, -32.0, 32.0, 35.0, -75.0, 40.0, 0.0, -15.0),
    "raise_prep": (0.0, -40.0, 20.0, 0.0, -50.0, 0.0, 0.0, 0.0),
    "raise_peak": (0.0, -85.0, 25.0, 0.0, -75.0, 0.0, 0.0, 0.0),
    "handshake_prep": (0.0, -20.0, 15.0, 0.0, -45.0, 0.0, 0.0, 0.0),
    "handshake_peak": (-8.0, -42.0, 12.0, 0.0, -55.0, 0.0, 0.0, -10.0),
}


@dataclass(frozen=True)
class ArmGestureWaypoint:
    """One multi-arm trajectory waypoint with optional post-arrival hold."""

    label: str
    targets_rad: dict[str, list[float]]
    hold_s: float = 0.0


def arm_gesture_speeds_deg_s(arm_cfg: dict) -> dict[str, float]:
    """Return configured arm gesture speeds in deg/s (keyed by ARM_GESTURE_SPEED_RATIOS)."""
    max_speed = finite_number(
        (arm_cfg or {}).get("max_speed_deg_s", ARM_MAX_SPEED_DEG_S),
        "max_speed_deg_s",
    )
    if max_speed <= 0:
        raise ValueError("max_speed_deg_s must be positive")
    return {
        tier: round(max_speed * ratio, 6)
        for tier, ratio in ARM_GESTURE_SPEED_RATIOS.items()
    }


def arm_home_pose_deg(arm_cfg: dict, arm_side: str) -> list[float]:
    """Return validated 8-joint home pose in degrees for ``left`` or ``right``."""
    home = (arm_cfg or {}).get("home_pose_deg")
    if not isinstance(home, dict) or not home:
        raise RuntimeError(
            "arm_control home_pose_deg is not configured; refusing unverified reset"
        )
    names = LEFT_ARM_JOINTS if arm_side == "left" else RIGHT_ARM_JOINTS
    missing = [name for name in names if home.get(name) is None]
    if missing:
        raise RuntimeError(
            f"arm_control home_pose_deg is missing joints: {', '.join(missing)}"
        )
    return [finite_number(home[name], f"home_pose_deg.{name}") for name in names]


def _pose_rad_for_sides(left_deg: tuple[float, ...] | list[float], sides: tuple[str, ...]) -> dict[str, list[float]]:
    out: dict[str, list[float]] = {}
    if "left" in sides:
        out["left"] = [math.radians(v) for v in left_deg]
    if "right" in sides:
        right_deg = mirrored_arm_degrees(list(left_deg), "pose_deg")
        out["right"] = [math.radians(v) for v in right_deg]
    return out


def _home_rad_for_sides(arm_cfg: dict, sides: tuple[str, ...]) -> dict[str, list[float]]:
    return {
        arm_side: [math.radians(v) for v in arm_home_pose_deg(arm_cfg, arm_side)]
        for arm_side in sides
    }


def arm_gesture_side_description() -> str:
    """Derive the schema side description directly from ARM_GESTURE_ALLOWED_SIDES."""
    parts = [
        f"{action}: default {ARM_GESTURE_DEFAULT_SIDE[action]} "
        f"[{'/'.join(ARM_GESTURE_ALLOWED_SIDES[action])}]"
        for action in ARM_GESTURE_ACTIONS
    ]
    return "Arm side per action (" + "; ".join(parts) + ")"


def plan_arm_gesture(
    action: str,
    args: dict,
    arm_cfg: dict,
) -> tuple[list[ArmGestureWaypoint], dict]:
    """Plan validated waypoints and metadata for a Panther semantic arm gesture."""
    if action not in ARM_GESTURE_ACTIONS:
        raise ValueError(f"unsupported arm_gesture action: {action}")

    raw_side = args.get("side")
    side = ARM_GESTURE_DEFAULT_SIDE[action] if raw_side is None else str(raw_side)
    allowed_sides = ARM_GESTURE_ALLOWED_SIDES[action]
    if side not in allowed_sides:
        allowed_text = ", ".join(allowed_sides)
        raise ValueError(f"side for {action} must be one of: {allowed_text}")
    sides: tuple[str, ...] = ("left", "right") if side == "both" else (side,)

    raw_speed = args.get("speed")
    if action == "reset":
        # Reset always runs at low speed regardless of caller arguments.
        speed_name = "low"
    else:
        speed_name = ARM_GESTURE_SPEED_DEFAULT if raw_speed is None else str(raw_speed)
        if speed_name not in ARM_GESTURE_SPEED_RATIOS:
            allowed_speeds = ", ".join(ARM_GESTURE_SPEED_RATIOS)
            raise ValueError(f"speed must be one of: {allowed_speeds}")

    home_targets = _home_rad_for_sides(arm_cfg, sides)
    meta: dict = {"side": side, "sides": list(sides), "speed": speed_name}
    waypoints: list[ArmGestureWaypoint] = []

    if action == "reset":
        waypoints.append(ArmGestureWaypoint("home", home_targets, 0.0))
        return waypoints, meta

    if action == "wave":
        raw_cycles = args.get("cycles")
        cycles = int_in_range(
            ARM_GESTURE_CYCLES_DEFAULT if raw_cycles is None else raw_cycles,
            "cycles",
            ARM_GESTURE_CYCLES_MIN,
            ARM_GESTURE_CYCLES_MAX,
        )
        meta["cycles"] = cycles
        prep = _pose_rad_for_sides(_LEFT_POSES_DEG["wave_prep"], sides)
        wave_a = _pose_rad_for_sides(_LEFT_POSES_DEG["wave_a"], sides)
        wave_b = _pose_rad_for_sides(_LEFT_POSES_DEG["wave_b"], sides)
        waypoints.append(ArmGestureWaypoint("wave_prep", prep, 0.0))
        for cycle in range(cycles):
            waypoints.append(ArmGestureWaypoint(f"wave_a_{cycle + 1}", wave_a, 0.0))
            waypoints.append(ArmGestureWaypoint(f"wave_b_{cycle + 1}", wave_b, 0.0))
        waypoints.append(ArmGestureWaypoint("wave_return_prep", prep, 0.0))
        waypoints.append(ArmGestureWaypoint("home", home_targets, 0.0))
        return waypoints, meta

    raw_hold = args.get("hold_s")
    hold_s = float_in_range(
        ARM_GESTURE_HOLD_DEFAULT_S if raw_hold is None else raw_hold,
        "hold_s",
        ARM_GESTURE_HOLD_MIN_S,
        ARM_GESTURE_HOLD_MAX_S,
    )
    meta["hold_s"] = hold_s
    prep = _pose_rad_for_sides(_LEFT_POSES_DEG[f"{action}_prep"], sides)
    peak = _pose_rad_for_sides(_LEFT_POSES_DEG[f"{action}_peak"], sides)
    waypoints.append(ArmGestureWaypoint(f"{action}_prep", prep, 0.0))
    waypoints.append(ArmGestureWaypoint(f"{action}_peak", peak, hold_s))
    waypoints.append(ArmGestureWaypoint(f"{action}_return_prep", prep, 0.0))
    waypoints.append(ArmGestureWaypoint("home", home_targets, 0.0))
    return waypoints, meta


def arm_gesture_segment_duration_s(
    start_by_side: dict[str, list[float]],
    target_by_side: dict[str, list[float]],
    speed_rad_s: float,
) -> float:
    """Return bounded trajectory duration for one segment across active arms."""
    if speed_rad_s <= 0 or not math.isfinite(speed_rad_s):
        raise ValueError("speed_rad_s must be positive and finite")
    max_delta = 0.0
    for arm_side, target in target_by_side.items():
        start = start_by_side[arm_side]
        for a, b in zip(start, target):
            max_delta = max(max_delta, abs(float(b) - float(a)))
    return max(ARM_GESTURE_MIN_SEGMENT_S, max_delta / speed_rad_s)


def arm_gesture_duration_s(
    start_by_side: dict[str, list[float]],
    waypoints: list[ArmGestureWaypoint],
    speed_rad_s: float,
) -> float:
    """Compute nominal execution duration for a planned gesture sequence."""
    total = 0.0
    prev = {side: list(vals) for side, vals in start_by_side.items()}
    for waypoint in waypoints:
        total += arm_gesture_segment_duration_s(prev, waypoint.targets_rad, speed_rad_s)
        total += waypoint.hold_s
        prev = {side: list(vals) for side, vals in waypoint.targets_rad.items()}
    return total


def arm_gesture_worst_case_duration_s(
    arm_cfg: dict,
    model_limits_rad: dict[str, tuple[float, float]] | None = None,
) -> float:
    """Upper bound on any valid gesture duration across bundled URDF corners."""
    speeds = arm_gesture_speeds_deg_s(arm_cfg)
    slowest_rad_s = math.radians(min(speeds.values()))

    def _farthest_start(target_by_side: dict[str, list[float]]) -> dict[str, list[float]]:
        if not model_limits_rad:
            return {side: [0.0] * 8 for side in target_by_side}
        start: dict[str, list[float]] = {}
        for arm_side, targets in target_by_side.items():
            names = LEFT_ARM_JOINTS if arm_side == "left" else RIGHT_ARM_JOINTS
            vals = []
            for name, target in zip(names, targets):
                lo, hi = model_limits_rad.get(name, (-math.pi, math.pi))
                vals.append(lo if abs(target - lo) >= abs(target - hi) else hi)
            start[arm_side] = vals
        return start

    cases = (
        ("wave", {"side": "right", "cycles": ARM_GESTURE_CYCLES_MAX, "speed": "low"}),
        ("welcome", {"side": "both", "hold_s": ARM_GESTURE_HOLD_MAX_S, "speed": "low"}),
        ("raise", {"side": "right", "hold_s": ARM_GESTURE_HOLD_MAX_S, "speed": "low"}),
        ("handshake", {"side": "right", "hold_s": ARM_GESTURE_HOLD_MAX_S, "speed": "low"}),
        ("reset", {"side": "both"}),
    )
    worst = 0.0
    for action, args in cases:
        waypoints, _ = plan_arm_gesture(action, args, arm_cfg)
        start = _farthest_start(waypoints[0].targets_rad)
        worst = max(worst, arm_gesture_duration_s(start, waypoints, slowest_rad_s))
    return worst


def arm_gesture_completion_timeout_s(
    arm_cfg: dict,
    model_limits_rad: dict[str, tuple[float, float]] | None = None,
) -> int:
    """Return an ``x-completion.timeout`` covering every valid arm gesture."""
    return max(
        45,
        math.ceil(arm_gesture_worst_case_duration_s(arm_cfg, model_limits_rad))
        + ARM_GESTURE_COMPLETION_BUFFER_S,
    )
