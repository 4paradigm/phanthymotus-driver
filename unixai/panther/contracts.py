"""ROS-free validation and data contracts for the UniX AI Panther driver."""

from __future__ import annotations

import math
import time
import xml.etree.ElementTree as ET
from typing import Optional

from common.odom import build_interface

ODOM_RATE_HZ = 10.0
ODOM_MAX_MEASUREMENT_DELAY_MS = 200
# Fastest arm joint speed when config.yaml does not set arm_control.max_speed_deg_s.
ARM_MAX_SPEED_DEG_S = 30.0


def odom_interface(topic: str) -> dict:
    interface = build_interface(
        provides=["vx", "vy", "wz"], frame="body", rate_hz=ODOM_RATE_HZ,
        pose_drift="unbounded", timing={"stamp_source": "robot",
                                        "max_measurement_delay_ms": ODOM_MAX_MEASUREMENT_DELAY_MS},
    )
    return {**interface, "topic": topic,
            "slam_pose": {"available": True, "profile": "motus_slam/1"}}


LEFT_ARM_JOINTS = tuple(f"joint_la{i}" for i in range(8))
RIGHT_ARM_JOINTS = tuple(f"joint_ra{i}" for i in range(8))
# Short canvas/API field names. Values remain degrees; the range description
# carries the unit so the narrow card does not waste label width on ``_deg``.
ARM_JOINT_FIELDS = (
    "shoulder_rot",
    "shoulder_abd",
    "shoulder_raise",
    "elbow_rot",
    "elbow_flex",
    "wrist_1",
    "wrist_2",
    "wrist_3",
)
# Mirror across Panther's sagittal (XZ) plane.  Rotations around the vendor
# URDF's X/Z axes reverse sign; rotations around Y retain their sign.
ARM_MIRROR_SIGNS = (-1.0, 1.0, -1.0, -1.0, 1.0, -1.0, -1.0, 1.0)
# Verified on the physical Panther: the forward-position controller's first
# channel turns the head horizontally and the second channel controls pitch.
# This intentionally overrides the semantic axes suggested by the vendor URDF.
HEAD_YAW_JOINT = "joint_head0"
HEAD_PITCH_JOINT = "joint_head1"
HEAD_JOINTS = (HEAD_YAW_JOINT, HEAD_PITCH_JOINT)

HEAD_GESTURE_ACTIONS = ("nod", "shake", "scan", "reset")
# Gesture bounds derived from Panther's real head envelope: bundled
# resource/panther.urdf limits joint_head0 to [-0.349, 1.482] rad
# ([-20.0, +84.9] deg; live robot /robot_description measured [-19.94, 85.94] deg
# on 2026-12-21, recorded in VALIDATION.md). Every planned waypoint is also
# intersected with config, bundled URDF, and live URDF limits before motion.
# - cycles [1, 3] (default 2): keeps gestures short and easily interruptible.
HEAD_GESTURE_CYCLES_MIN = 1
HEAD_GESTURE_CYCLES_MAX = 3
HEAD_GESTURE_CYCLES_DEFAULT = 2
# - nod [5, 20] deg (default 12 deg): upper bound matches configured downward
#   pitch_max_deg=20 deg from home_pitch=0 deg; non-zero home poses remain gated
#   by validate_joint_target against config ∩ bundled URDF ∩ live URDF limits.
HEAD_GESTURE_NOD_MIN_DEG = 5.0
HEAD_GESTURE_NOD_MAX_DEG = 20.0
HEAD_GESTURE_NOD_DEFAULT_DEG = 12.0
# - shake/scan [5, 15] deg (default 15 deg): capped at the 15 deg amplitude
#   verified on Panther hardware (VALIDATION.md, 2026-12-21), leaving 4.94 deg
#   margin inside joint_head0's live negative URDF bound (-19.94 deg).
HEAD_GESTURE_SHAKE_MIN_DEG = 5.0
HEAD_GESTURE_SHAKE_MAX_DEG = 15.0
HEAD_GESTURE_SHAKE_DEFAULT_DEG = 15.0
HEAD_GESTURE_SCAN_MIN_DEG = 5.0
HEAD_GESTURE_SCAN_MAX_DEG = 15.0
HEAD_GESTURE_SCAN_DEFAULT_DEG = 15.0
# - scan_hold_s [0.2, 1.0] s (default 0.8 s): idle pause window during which no
#   setpoints are published; capped at the 1.0 s hold verified stable on Panther
#   hardware (VALIDATION.md, 2026-12-21).
HEAD_GESTURE_SCAN_HOLD_MIN_S = 0.2
HEAD_GESTURE_SCAN_HOLD_MAX_S = 1.0
HEAD_GESTURE_SCAN_HOLD_DEFAULT_S = 0.8
# Three gesture speed tiers scaled against configured high_speed_deg_s (20 deg/s):
# low=0.3x (6 deg/s), medium=0.6x (12 deg/s), high=1.0x (20 deg/s).
# Every tier stays at or below the hardware-verified 20 deg/s ceiling.
HEAD_GESTURE_SPEED_RATIOS = {
    "low": 0.3,
    "medium": 0.6,
    "high": 1.0,
}
HEAD_GESTURE_SPEED_DEFAULT = "high"


def head_gesture_speeds_deg_s(head_cfg: dict) -> dict[str, float]:
    """Return ``{low, medium, high}`` gesture peak speeds in deg/s (0.3/0.6/1.0x)."""
    max_speed = finite_number((head_cfg or {}).get("high_speed_deg_s", 20.0), "high_speed_deg_s")
    if max_speed <= 0:
        raise ValueError("high_speed_deg_s must be positive")
    return {tier: round(max_speed * ratio, 6) for tier, ratio in HEAD_GESTURE_SPEED_RATIOS.items()}
# Delivery budget above worst-case motion duration. Only the 5 s HTTP response
# barrier (HEAD_GESTURE_RESPONSE_BARRIER_S) sits on the critical path;
# _notify_completion POSTs and retries in a detached daemon thread. 15 s is a
# deliberate conservative over-estimate, not a measured bound.
HEAD_GESTURE_COMPLETION_BUFFER_S = 15


def finite_number(value, field: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"{field} must be a number")
    value = float(value)
    if not math.isfinite(value):
        raise ValueError(f"{field} must be finite")
    return value


def finite_vector(value, field: str, length: int) -> list[float]:
    if not isinstance(value, (list, tuple)) or len(value) != length:
        raise ValueError(f"{field} must contain exactly {length} numbers")
    return [finite_number(item, f"{field}[{index}]") for index, item in enumerate(value)]


def byte_value(value, field: str = "byte") -> int:
    """Return a ROS ``byte`` as an integer.

    ROS 2 Humble exposes ``diagnostic_msgs/DiagnosticStatus.level`` as a
    one-byte ``bytes`` value on Panther, rather than as a Python integer.
    ``int(b"\x02")`` tries to parse ASCII digits and raises, so bytes must be
    decoded by value instead.
    """
    if isinstance(value, (bytes, bytearray)):
        if len(value) != 1:
            raise ValueError(f"{field} must contain exactly one byte")
        return value[0]
    if isinstance(value, str):
        if len(value) != 1:
            raise ValueError(f"{field} must contain exactly one character")
        return ord(value)
    number = int(value)
    if not 0 <= number <= 255:
        raise ValueError(f"{field} must be in [0, 255]")
    return number


def degrees_to_radians(value, field: str) -> float:
    return math.radians(finite_number(value, field))


def degrees_vector_to_radians(value, field: str, length: int) -> list[float]:
    return [math.radians(item) for item in finite_vector(value, field, length)]


def mirrored_arm_degrees(value, field: str = "positions_deg") -> list[float]:
    values = finite_vector(value, field, len(ARM_MIRROR_SIGNS))
    return [item * sign for item, sign in zip(values, ARM_MIRROR_SIGNS)]


def head_config_limits_deg(head_cfg: dict | None) -> dict[str, tuple[float, float]]:
    """Return configured Panther head ``(min_deg, max_deg)`` bounds for yaw and pitch."""
    cfg = head_cfg or {}
    return {
        HEAD_YAW_JOINT: (
            float(cfg.get("yaw_min_deg", -90.0)),
            float(cfg.get("yaw_max_deg", 90.0)),
        ),
        HEAD_PITCH_JOINT: (
            float(cfg.get("pitch_min_deg", -86.0)),
            float(cfg.get("pitch_max_deg", 20.0)),
        ),
    }


def head_target_from_degrees(args: dict, current: dict[str, float]) -> list[float]:
    """Map user-facing yaw/pitch degrees to the two verified controller channels."""
    yaw = args.get("yaw_deg")
    pitch = args.get("pitch_deg")
    if yaw is None and pitch is None:
        raise ValueError("at least one of yaw_deg/pitch_deg is required")
    return [
        current.get(HEAD_YAW_JOINT) if yaw is None else degrees_to_radians(yaw, "yaw_deg"),
        current.get(HEAD_PITCH_JOINT) if pitch is None else degrees_to_radians(pitch, "pitch_deg"),
    ]


def head_home_pose_deg(head_cfg: dict) -> tuple[float, float]:
    """Return validated ``(yaw_deg, pitch_deg)`` for Panther's configured head home."""
    home = head_cfg.get("home_pose_deg")
    if not isinstance(home, dict) or not {"yaw_deg", "pitch_deg"} <= set(home):
        raise RuntimeError(
            "head home_pose_deg must define yaw_deg and pitch_deg; refusing unverified home"
        )
    return (
        finite_number(home["yaw_deg"], "home_pose_deg.yaw_deg"),
        finite_number(home["pitch_deg"], "home_pose_deg.pitch_deg"),
    )


def _int_in_range(value, field: str, minimum: int, maximum: int) -> int:
    if isinstance(value, bool) or not isinstance(value, int):
        raise ValueError(f"{field} must be an integer")
    if not minimum <= value <= maximum:
        raise ValueError(f"{field} must be in [{minimum}, {maximum}]")
    return value


def _float_in_range(value, field: str, minimum: float, maximum: float) -> float:
    number = finite_number(value, field)
    if not minimum <= number <= maximum:
        raise ValueError(f"{field} must be in [{minimum:g}, {maximum:g}]")
    return number


def effective_head_cfg_bounds_deg(
    head_cfg: dict, model_limits_deg: dict[str, tuple[float, float]] | None = None
) -> tuple[float, float, float, float]:
    """Return ``(yaw_lo, yaw_hi, pitch_lo, pitch_hi)`` deg intersected with bundled URDF."""
    cfg = dict(head_cfg or {})
    yaw_lo = finite_number(cfg.get("yaw_min_deg", -90.0), "yaw_min_deg")
    yaw_hi = finite_number(cfg.get("yaw_max_deg", 90.0), "yaw_max_deg")
    pitch_lo = finite_number(cfg.get("pitch_min_deg", -86.0), "pitch_min_deg")
    pitch_hi = finite_number(cfg.get("pitch_max_deg", 20.0), "pitch_max_deg")
    if model_limits_deg:
        if HEAD_YAW_JOINT in model_limits_deg:
            m_lo, m_hi = model_limits_deg[HEAD_YAW_JOINT]
            yaw_lo = max(yaw_lo, float(m_lo))
            yaw_hi = min(yaw_hi, float(m_hi))
        if HEAD_PITCH_JOINT in model_limits_deg:
            m_lo, m_hi = model_limits_deg[HEAD_PITCH_JOINT]
            pitch_lo = max(pitch_lo, float(m_lo))
            pitch_hi = min(pitch_hi, float(m_hi))
    if yaw_lo > yaw_hi or pitch_lo > pitch_hi:
        raise ValueError("configured and bundled URDF head limits do not overlap")
    return yaw_lo, yaw_hi, pitch_lo, pitch_hi


def head_gesture_amplitude_bounds_deg(
    head_cfg: dict, model_limits_deg: dict[str, tuple[float, float]] | None = None
) -> dict[str, tuple[float, float, float]]:
    """Derive ``(min_deg, max_deg, default_deg)`` bounds inside the reachable head envelope."""
    home_yaw_deg, home_pitch_deg = head_home_pose_deg(head_cfg)
    yaw_lo, yaw_hi, _pitch_lo, pitch_hi = effective_head_cfg_bounds_deg(head_cfg, model_limits_deg)
    nod_cap = math.floor(max(0.0, pitch_hi - home_pitch_deg) * 10.0) / 10.0
    yaw_cap = float(math.floor(max(0.0, min(home_yaw_deg - yaw_lo, yaw_hi - home_yaw_deg))))

    def _bound(const_min: float, const_max: float, const_default: float, cap: float) -> tuple[float, float, float]:
        max_val = min(const_max, cap)
        min_val = min(const_min, max_val)
        default_val = min(const_default, max_val)
        return (min_val, max_val, default_val)

    return {
        "nod": _bound(HEAD_GESTURE_NOD_MIN_DEG, HEAD_GESTURE_NOD_MAX_DEG, HEAD_GESTURE_NOD_DEFAULT_DEG, nod_cap),
        "shake": _bound(HEAD_GESTURE_SHAKE_MIN_DEG, HEAD_GESTURE_SHAKE_MAX_DEG, HEAD_GESTURE_SHAKE_DEFAULT_DEG, yaw_cap),
        "scan": _bound(HEAD_GESTURE_SCAN_MIN_DEG, HEAD_GESTURE_SCAN_MAX_DEG, HEAD_GESTURE_SCAN_DEFAULT_DEG, yaw_cap),
    }


def plan_head_gesture(
    action: str,
    args: dict,
    head_cfg: dict,
    model_limits_deg: dict[str, tuple[float, float]] | None = None,
) -> tuple[list[tuple[float, float, float]], dict]:
    """Plan ``(yaw_rad, pitch_rad, hold_s)`` waypoints for a semantic head gesture."""
    if action not in HEAD_GESTURE_ACTIONS:
        raise ValueError(f"unsupported head_gesture action: {action}")
    home_yaw_deg, home_pitch_deg = head_home_pose_deg(head_cfg)
    raw_speed = args.get("speed")
    if action == "reset":
        # Ignore any caller-supplied speed (including the schema's top-level
        # default) and always run reset at the gesture `low` tier (0.3x
        # high_speed_deg_s = 6 deg/s on shipped config, gentler than head home's
        # low_speed_deg_s = 10 deg/s).
        speed_name = "low"
    else:
        speed_name = HEAD_GESTURE_SPEED_DEFAULT if raw_speed is None else str(raw_speed)
        if speed_name not in HEAD_GESTURE_SPEED_RATIOS:
            raise ValueError("speed must be low, medium, or high")

    home_yaw = math.radians(home_yaw_deg)
    home_pitch = math.radians(home_pitch_deg)
    waypoints: list[tuple[float, float, float]] = []
    meta: dict = {"speed": speed_name}

    if action == "reset":
        waypoints.append((home_yaw, home_pitch, 0.0))
        return waypoints, meta

    bounds = head_gesture_amplitude_bounds_deg(head_cfg, model_limits_deg)
    raw_cycles = args.get("cycles")
    cycles = _int_in_range(
        HEAD_GESTURE_CYCLES_DEFAULT if raw_cycles is None else raw_cycles,
        "cycles",
        HEAD_GESTURE_CYCLES_MIN,
        HEAD_GESTURE_CYCLES_MAX,
    )
    meta["cycles"] = cycles

    if action == "nod":
        nod_min, nod_max, nod_default = bounds["nod"]
        raw_amp = args.get("nod_amplitude_deg")
        amp_deg = _float_in_range(
            nod_default if raw_amp is None else raw_amp,
            "nod_amplitude_deg",
            nod_min,
            nod_max,
        )
        amp_rad = math.radians(amp_deg)
        meta["amplitude_deg"] = amp_deg
        for _ in range(cycles):
            # Panther verified pitch sign: +pitch is downward, -pitch is upward.
            waypoints.append((home_yaw, home_pitch + amp_rad, 0.0))
            waypoints.append((home_yaw, home_pitch, 0.0))
    elif action == "shake":
        shake_min, shake_max, shake_default = bounds["shake"]
        raw_amp = args.get("shake_amplitude_deg")
        amp_deg = _float_in_range(
            shake_default if raw_amp is None else raw_amp,
            "shake_amplitude_deg",
            shake_min,
            shake_max,
        )
        amp_rad = math.radians(amp_deg)
        meta["amplitude_deg"] = amp_deg
        for _ in range(cycles):
            waypoints.append((home_yaw + amp_rad, home_pitch, 0.0))
            waypoints.append((home_yaw - amp_rad, home_pitch, 0.0))
        waypoints.append((home_yaw, home_pitch, 0.0))
    elif action == "scan":
        scan_min, scan_max, scan_default = bounds["scan"]
        raw_amp = args.get("scan_amplitude_deg")
        amp_deg = _float_in_range(
            scan_default if raw_amp is None else raw_amp,
            "scan_amplitude_deg",
            scan_min,
            scan_max,
        )
        raw_hold = args.get("scan_hold_s")
        hold_s = _float_in_range(
            HEAD_GESTURE_SCAN_HOLD_DEFAULT_S if raw_hold is None else raw_hold,
            "scan_hold_s",
            HEAD_GESTURE_SCAN_HOLD_MIN_S,
            HEAD_GESTURE_SCAN_HOLD_MAX_S,
        )
        amp_rad = math.radians(amp_deg)
        meta["amplitude_deg"] = amp_deg
        meta["hold_s"] = hold_s
        for _ in range(cycles):
            waypoints.append((home_yaw + amp_rad, home_pitch, hold_s))
            waypoints.append((home_yaw - amp_rad, home_pitch, hold_s))
        waypoints.append((home_yaw, home_pitch, 0.0))
    return waypoints, meta


def head_gesture_segment_steps(
    start: tuple[float, float] | list[float],
    target: tuple[float, float] | list[float],
    speed_rad_s: float,
    publish_rate_hz: float,
) -> tuple[int, float]:
    """Return ``(steps, duration_s)`` for a cosine-eased head segment.

    Cosine easing ``0.5 * (1 - cos(pi * u))`` has peak derivative ``pi / 2``
    times its average rate, so scaling duration by ``pi / 2`` keeps peak joint
    speed at or below ``speed_rad_s``.
    """
    distance = max(abs(target[0] - start[0]), abs(target[1] - start[1]))
    steps = max(1, math.ceil((math.pi / 2.0) * distance / speed_rad_s * publish_rate_hz))
    return steps, steps / publish_rate_hz


def head_gesture_duration_s(
    start: tuple[float, float] | list[float],
    waypoints: list[tuple[float, float, float]],
    speed_rad_s: float,
    publish_rate_hz: float,
) -> float:
    """Compute exact nominal execution duration for a planned head gesture."""
    total = 0.0
    prev = (float(start[0]), float(start[1]))
    for yaw_rad, pitch_rad, hold_s in waypoints:
        _, seg_s = head_gesture_segment_steps(prev, (yaw_rad, pitch_rad), speed_rad_s, publish_rate_hz)
        total += seg_s + hold_s
        prev = (yaw_rad, pitch_rad)
    return total


def head_gesture_worst_case_duration_s(
    head_cfg: dict, model_limits_deg: dict[str, tuple[float, float]] | None = None
) -> float:
    """Compute the longest valid gesture duration from any reachable head corner."""
    cfg = dict(head_cfg or {})
    head_home_pose_deg(cfg)
    yaw_min, yaw_max, pitch_min, pitch_max = effective_head_cfg_bounds_deg(cfg, model_limits_deg)
    bounds = head_gesture_amplitude_bounds_deg(cfg, model_limits_deg)
    speeds = head_gesture_speeds_deg_s(cfg)
    rate = finite_number(cfg.get("publish_rate_hz", 20.0), "publish_rate_hz")
    if rate <= 0:
        raise ValueError("head_gesture publish_rate_hz must be positive")
    speed_rad_s = math.radians(min(speeds.values()))
    corners = [
        (math.radians(yaw), math.radians(pitch))
        for yaw in (yaw_min, yaw_max)
        for pitch in (pitch_min, pitch_max)
    ]
    worst_cases = (
        ("nod", {"cycles": HEAD_GESTURE_CYCLES_MAX,
                 "nod_amplitude_deg": bounds["nod"][1], "speed": "low"}),
        ("shake", {"cycles": HEAD_GESTURE_CYCLES_MAX,
                   "shake_amplitude_deg": bounds["shake"][1], "speed": "low"}),
        ("scan", {"cycles": HEAD_GESTURE_CYCLES_MAX,
                  "scan_amplitude_deg": bounds["scan"][1],
                  "scan_hold_s": HEAD_GESTURE_SCAN_HOLD_MAX_S, "speed": "low"}),
        ("reset", {"speed": "low"}),
    )
    worst = 0.0
    for action, args in worst_cases:
        waypoints, _ = plan_head_gesture(action, args, cfg, model_limits_deg=model_limits_deg)
        for corner in corners:
            worst = max(worst, head_gesture_duration_s(corner, waypoints, speed_rad_s, rate))
    return worst


def head_gesture_completion_timeout_s(
    head_cfg: dict, model_limits_deg: dict[str, tuple[float, float]] | None = None
) -> int:
    """Return an ``x-completion.timeout`` guaranteed to cover every valid gesture."""
    return max(
        30,
        math.ceil(head_gesture_worst_case_duration_s(head_cfg, model_limits_deg))
        + HEAD_GESTURE_COMPLETION_BUFFER_S,
    )


def parse_joint_limits(urdf: str) -> dict[str, tuple[float, float]]:
    """Read authoritative revolute/prismatic limits from the live URDF."""
    if not isinstance(urdf, str) or not urdf.strip():
        return {}
    root = ET.fromstring(urdf)
    limits: dict[str, tuple[float, float]] = {}
    for joint in root.findall("joint"):
        name = joint.get("name")
        limit = joint.find("limit")
        if not name or limit is None:
            continue
        lower, upper = limit.get("lower"), limit.get("upper")
        if lower is None or upper is None:
            continue
        try:
            lo, hi = float(lower), float(upper)
        except ValueError:
            continue
        if math.isfinite(lo) and math.isfinite(hi) and lo <= hi:
            limits[name] = (lo, hi)
    return limits


def intersect_joint_limits(
    joint_names: tuple[str, ...],
    vendor_limits: dict[str, tuple[float, float]],
    live_limits: dict[str, tuple[float, float]],
) -> dict[str, tuple[float, float]]:
    """Return the safe overlap of bundled vendor and live robot limits.

    The bundled vendor URDF is the maximum permitted envelope.  A live
    ``/robot_description`` may narrow that envelope, but it must never widen
    it.  Missing or contradictory limits are rejected instead of guessed.
    """
    for label, limits in (("vendor", vendor_limits), ("live", live_limits)):
        missing = [name for name in joint_names if name not in limits]
        if missing:
            raise ValueError(
                f"{label} URDF has no limits for: " + ", ".join(missing)
            )
    bounded: dict[str, tuple[float, float]] = {}
    for name in joint_names:
        vendor_lower, vendor_upper = vendor_limits[name]
        live_lower, live_upper = live_limits[name]
        lower = max(vendor_lower, live_lower)
        upper = min(vendor_upper, live_upper)
        if lower > upper:
            raise ValueError(f"vendor and live URDF limits do not overlap for {name}")
        bounded[name] = (lower, upper)
    return bounded


def parse_fixed_mount(urdf: str, joint_name: str, parent: str,
                      child: str) -> tuple[tuple[float, ...], tuple[float, ...]]:
    """Return ((x, y, z), (roll, pitch, yaw)) of a fixed joint ``parent`` -> ``child``.

    A sensor mount used to move scan points into the body frame must be a rigid
    transform between exactly these two links; anything else is rejected
    instead of being treated as identity.
    """
    root = ET.fromstring(urdf)
    for joint in root.findall("joint"):
        if joint.get("name") != joint_name:
            continue
        link, end = joint.find("parent"), joint.find("child")
        if joint.get("type") != "fixed":
            raise ValueError(f"mount joint {joint_name} must be fixed")
        if link is None or link.get("link") != parent:
            raise ValueError(f"mount joint {joint_name} must be attached to {parent}")
        if end is None or end.get("link") != child:
            raise ValueError(f"mount joint {joint_name} must end at the scan frame {child}")
        origin = joint.find("origin")
        values = []
        for key in ("xyz", "rpy"):
            raw = origin.get(key, "0 0 0") if origin is not None else "0 0 0"
            parts = tuple(float(v) for v in raw.split())
            if len(parts) != 3 or not all(math.isfinite(v) for v in parts):
                raise ValueError(f"mount joint {joint_name} has an invalid {key}")
            values.append(parts)
        return values[0], values[1]
    raise ValueError(f"mount joint {joint_name} is not in the model")


def parse_laser_mounts(urdf: str, mounts) -> tuple[dict, dict]:
    """Resolve scan-frame mounts against a robot model.

    ``mounts`` maps a scan ``frame_id`` to the fixed joint ``base_link`` ->
    that frame. Returns ``(resolved, errors)``: a frame whose joint is missing
    or is not such a rigid mount is reported in ``errors`` and left out of
    ``resolved``, so its scans keep their own frame instead of being relabelled.
    """
    resolved, errors = {}, {}
    for frame, joint in (mounts or {}).items():
        try:
            resolved[frame] = parse_fixed_mount(urdf, joint, "base_link", frame)
        except (ValueError, ET.ParseError) as exc:
            errors[frame] = str(exc)
    return resolved, errors


def parse_joint_indices(urdf: str) -> dict[str, int]:
    """Return stable kinematic-joint indices from the live URDF.

    ``ros2_control`` blocks may repeat joint names without parent/child links;
    those are controller declarations, not members of the visual kinematic
    tree, and must not affect skeleton indices.
    """
    if not isinstance(urdf, str) or not urdf.strip():
        return {}
    root = ET.fromstring(urdf)
    return {
        joint.get("name"): index
        for index, joint in enumerate(
            item for item in root.findall("joint")
            if item.get("name") and item.find("parent") is not None and item.find("child") is not None
        )
    }


def validate_joint_target(
    joint_names: tuple[str, ...],
    positions,
    limits: dict[str, tuple[float, float]],
    current: dict[str, float],
    *,
    commanded_joint_names=None,
    hold_limit_tolerance_rad: float = 0.0,
) -> list[float]:
    target = finite_vector(positions, "positions", len(joint_names))
    missing_limits = [name for name in joint_names if name not in limits]
    if missing_limits:
        raise ValueError(
            "live robot_description has no limits for: " + ", ".join(missing_limits)
        )
    missing_state = [name for name in joint_names if name not in current]
    if missing_state:
        raise ValueError("fresh joint state is missing: " + ", ".join(missing_state))
    commanded = (set(joint_names) if commanded_joint_names is None
                 else set(commanded_joint_names))
    unknown_commanded = commanded.difference(joint_names)
    if unknown_commanded:
        raise ValueError("unknown commanded joints: " + ", ".join(sorted(unknown_commanded)))
    hold_tolerance = finite_number(hold_limit_tolerance_rad, "hold_limit_tolerance_rad")
    if hold_tolerance < 0:
        raise ValueError("hold_limit_tolerance_rad must not be negative")
    for index, (name, value) in enumerate(zip(joint_names, target)):
        finite_number(current[name], f"current.{name}")
        lower, upper = limits[name]
        if name not in commanded and not lower <= value <= upper:
            distance = lower - value if value < lower else value - upper
            if distance <= hold_tolerance:
                # A partial command must still send a complete trajectory. A
                # held joint can sit just beyond its nominal URDF boundary due
                # to encoder/zero-point noise; bring only that implicit hold
                # target back to the nearest hard limit. Explicit user targets
                # never receive this tolerance.
                value = min(max(value, lower), upper)
                target[index] = value
            else:
                raise ValueError(
                    f"{name} current position {math.degrees(value):.2f} deg is outside URDF limit "
                    f"[{math.degrees(lower):.2f}, {math.degrees(upper):.2f}] deg; "
                    "calibration or recovery is required"
                )
        if not lower <= value <= upper:
            raise ValueError(
                f"{name} target {math.degrees(value):.2f} deg is outside URDF limit "
                f"[{math.degrees(lower):.2f}, {math.degrees(upper):.2f}] deg"
            )
    return target


def validate_drive(args: dict, config: dict) -> tuple[float, float, float, float]:
    vx = finite_number(args.get("linear_x", 0.0), "linear_x")
    vy = finite_number(args.get("linear_y", 0.0), "linear_y")
    wz_deg_s = finite_number(args.get("angular_z_deg_s", 0.0), "angular_z_deg_s")
    duration = finite_number(args.get("duration_s", 1.0), "duration_s")
    max_linear = finite_number(config["max_linear_mps"], "max_linear_mps")
    max_angular_deg_s = finite_number(config["max_angular_deg_s"], "max_angular_deg_s")
    max_duration = finite_number(config["max_duration_s"], "max_duration_s")
    if abs(vx) > max_linear or abs(vy) > max_linear:
        raise ValueError(f"linear velocity exceeds configured cap {max_linear} m/s")
    if abs(wz_deg_s) > max_angular_deg_s:
        raise ValueError(
            f"angular velocity exceeds configured cap {max_angular_deg_s} deg/s"
        )
    if not 0.1 <= duration <= max_duration:
        raise ValueError(f"duration_s must be in [0.1, {max_duration}]")
    return vx, vy, math.radians(wz_deg_s), duration


def fresh(received_monotonic: Optional[float], max_age_s: float = 2.0) -> bool:
    return received_monotonic is not None and time.monotonic() - received_monotonic <= max_age_s


def age_ms(received_monotonic: Optional[float]) -> Optional[int]:
    if received_monotonic is None:
        return None
    return max(0, int((time.monotonic() - received_monotonic) * 1000))


def json_float(value):
    try:
        value = float(value)
    except (TypeError, ValueError):
        return None
    return value if math.isfinite(value) else None


def populate_switch_request(request, activate, deactivate) -> None:
    """Support both controller_manager SwitchController field generations.

    Humble installations exist with ``start/stop`` and with the renamed
    ``activate/deactivate`` fields.  We inspect the installed interface rather
    than assuming which controller_manager patch level Panther carries.
    """
    if hasattr(request, "activate_controllers"):
        request.activate_controllers = list(activate)
        request.deactivate_controllers = list(deactivate)
        asap_field = "activate_asap"
    elif hasattr(request, "start_controllers"):
        request.start_controllers = list(activate)
        request.stop_controllers = list(deactivate)
        asap_field = "start_asap"
    else:
        raise RuntimeError("unsupported controller_manager SwitchController interface")
    request.strictness = 2
    setattr(request, asap_field, True)
    request.timeout.sec = 5

