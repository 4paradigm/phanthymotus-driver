"""Tianyi 2.0 Inspire 6-DoF dexterous hand geometry & post-approach grasp planner (ROS-free).

Implements the hand-specific half of the `armnavi` + driver architecture:
1. `build_inspire_eef_profile()` declares Tianyi 2.0's `motus.eef_profile/1`
   grounded in `resource/tianyi2_model.urdf` (`left_palm_link` / `right_palm_link`),
   so generic `armnavi` brings either Inspire hand's functional grasp pocket (TCP)
   to the exact same pre-grasp pose (fingertips forward along `+Z_tcp`, thumb UP
   along `+Y_tcp`, palm inner face facing inward toward the target).
2. `plan_grasp_alignment()` computes Inspire-specific pre-shape angles (with thumb
   pre-rotated into opposition before finger closure), fine `align_and_insert`
   parameters (`insert_depth_m`, `offset_tcp`, `rot_tcp`), and width/force-adapted
   grasp closure targets from an `armnavi` `handoff` snapshot or object width.
3. `evaluate_grasp_feedback()` interprets live Inspire `/inspire_hand/state/*`
   open-ratio feedback (accounting for wire polarity `1.0 = open, 0.0 = closed`)
   to distinguish a confirmed held object from an empty fist closure.
"""

from __future__ import annotations

import math
from typing import Any, Sequence

EEF_PROFILE_SCHEMA = "motus.eef_profile/1"

# Inspire 6-DoF finger channel order (matches HandPlugin._FINGER_NAMES & wire IDs 1..6).
FINGER_NAMES = ("little", "ring", "middle", "index", "thumb_bend", "thumb_rotation")
GRASP_TYPES = ("auto", "power", "pinch", "wide", "support")
FORCE_LEVELS = ("gentle", "medium", "firm")

# ── Geometry grounded in resource/tianyi2_model.urdf ─────────────────────────
# In both `left_palm_link` and `right_palm_link`:
#   +X_palm = palm inner normal (fingers curl toward +X_palm)
#   -Z_palm = finger extension axis (middle knuckle -0.0655 m, fingertip -0.1405 m)
#   left_palm_link  +Y_palm = thumb side; right_palm_link -Y_palm = thumb side.
#
# TCP frame contract (`motus.eef_profile/1`):
#   +Z_tcp = approach / insertion axis pointing toward the object (= -Z_palm)
#   +Y_tcp = kept upright (+Z_torso) on side/front approaches (= thumb side!)
#   +X_tcp = completes right-handed frame
#
# Therefore:
#   left_palm_link  -> TCP: R = diag(-1, +1, -1) = R_y(pi), quat = [0, 1, 0, 0]
#   right_palm_link -> TCP: R = diag(+1, -1, -1) = R_x(pi), quat = [1, 0, 0, 0]
#
# Functional grasp pocket sits 3.0 cm in front of the palm (+X_palm) and 9.5 cm
# distal along the fingers (-Z_palm), leaving ~4.55 cm fingertip overhang past TCP.
INSPIRE_GRASP_POCKET_XYZ = (0.030, 0.0, -0.095)
LEFT_PALM_TCP_OFFSET = (*INSPIRE_GRASP_POCKET_XYZ, 0.0, 1.0, 0.0, 0.0)
RIGHT_PALM_TCP_OFFSET = (*INSPIRE_GRASP_POCKET_XYZ, 1.0, 0.0, 0.0, 0.0)

INSPIRE_FINGER_LENGTH_M = 0.085
INSPIRE_FINGERTIP_OVERHANG_M = 0.0455
INSPIRE_ENVELOPE_RADIUS_M = 0.085
INSPIRE_DEFAULT_STANDOFF_M = 0.12
INSPIRE_DEFAULT_INSERT_M = 0.10
INSPIRE_DEFAULT_RETREAT_M = 0.14
# Maximum comfortable span between opposed thumb tip and curled fingers (~11 cm).
INSPIRE_MAX_GRASP_WIDTH_M = 0.11

# Force-level additive closure bias (0..100 scale, higher = tighter grip).
_FORCE_BIAS = {
    "gentle": -8,
    "medium": 0,
    "firm": 10,
}

# Pre-shape poses (0=open, 100=closed): thumb is rotated into opposition BEFORE
# closing fingers so the thumb never collides with the curling index finger.
_PRESHAPE_ANGLES: dict[str, tuple[int, ...]] = {
    "power": (10, 10, 10, 10, 10, 80),
    "pinch": (85, 85, 20, 15, 25, 90),
    "wide": (0, 0, 0, 0, 0, 65),
    "support": (45, 45, 45, 45, 10, 25),
}

# Nominal closure targets for a ~6.5 cm diameter object (adjusted by width & force).
_BASE_GRASP_ANGLES: dict[str, tuple[int, ...]] = {
    "power": (78, 80, 80, 78, 66, 80),
    "pinch": (90, 90, 74, 76, 70, 90),
    "wide": (58, 60, 60, 58, 52, 65),
    "support": (65, 65, 65, 65, 20, 30),
}

# Minimum thumb opposition angle before fingers close on power/pinch/wide grasps.
_THUMB_OPPOSITION_STAGE_THRESHOLD = 45


def build_inspire_eef_profile(
    *,
    approach_mode: str = "side",
    standoff_m: float = INSPIRE_DEFAULT_STANDOFF_M,
    insert_depth_m: float = INSPIRE_DEFAULT_INSERT_M,
    retreat_m: float = INSPIRE_DEFAULT_RETREAT_M,
) -> dict[str, Any]:
    """Build Tianyi 2.0's `motus.eef_profile/1` declaration for Inspire 6-DoF hands.

    Returned from `HandPlugin.dispatch("info", ...)` so `agent-core` forwards it
    automatically to `armnavi` and `ik` on canvas start.
    """
    return {
        "schema": EEF_PROFILE_SCHEMA,
        "name": "tianyi_inspire_rh56",
        "tcp_offset": list(RIGHT_PALM_TCP_OFFSET),
        "approach_mode": str(approach_mode or "side"),
        "approach_tilt_rad": 0.0,
        "standoff_m": float(standoff_m),
        "insert_depth_m": float(insert_depth_m),
        "retreat_m": float(retreat_m),
        "envelope_radius_m": INSPIRE_ENVELOPE_RADIUS_M,
        "finger_length_m": INSPIRE_FINGER_LENGTH_M,
        "orientation_mode": "full_6d",
        "source": "urdf",
        "arms": {
            "arm_l": {
                "name": "tianyi_inspire_rh56_left",
                "tcp_offset": list(LEFT_PALM_TCP_OFFSET),
            },
            "arm_r": {
                "name": "tianyi_inspire_rh56_right",
                "tcp_offset": list(RIGHT_PALM_TCP_OFFSET),
            },
        },
    }


def normalize_side(side: str | None, *, handoff: dict | None = None) -> str:
    """Resolve `left` / `right` / `both` from explicit side or `armnavi` handoff arm."""
    if side:
        low = str(side).strip().lower()
        if low in ("left", "l", "arm_l", "left_arm", "左", "左手"):
            return "left"
        if low in ("right", "r", "arm_r", "right_arm", "右", "右手"):
            return "right"
        if low == "both":
            return "both"
        raise ValueError(f"side must be left, right, or both, got {side!r}")
    if isinstance(handoff, dict):
        arm = str(handoff.get("arm") or "").strip().lower()
        if arm in ("arm_l", "left", "left_arm", "l"):
            return "left"
        if arm in ("arm_r", "right", "right_arm", "r"):
            return "right"
    return "right"


def infer_object_width_m(
    *,
    object_width_m: float | None = None,
    handoff: dict | None = None,
) -> float | None:
    """Extract estimated horizontal grasp width (metres) from explicit arg or `handoff`."""
    if object_width_m is not None:
        if isinstance(object_width_m, bool) or not isinstance(object_width_m, (int, float)):
            raise ValueError(f"object_width_m must be a positive number, got {object_width_m!r}")
        w = float(object_width_m)
        if not math.isfinite(w) or w <= 0.0:
            raise ValueError(f"object_width_m must be a positive finite number, got {object_width_m!r}")
        return w

    if isinstance(handoff, dict):
        extent = handoff.get("target_extent_m")
        if isinstance(extent, (list, tuple)) and len(extent) >= 1:
            try:
                vals = [float(v) for v in extent[:2]]
                if all(math.isfinite(v) and v > 0.0 for v in vals):
                    # Horizontal bbox width is extent[0]; clamp outliers conservatively.
                    return vals[0]
            except (TypeError, ValueError):
                pass
    return None


def select_grasp_type(grasp_type: str | None, object_width_m: float | None) -> str:
    """Pick the best Inspire grasp taxonomy for the object width."""
    req = str(grasp_type or "auto").strip().lower()
    if req not in GRASP_TYPES:
        raise ValueError(f"grasp_type must be one of {', '.join(GRASP_TYPES)}, got {grasp_type!r}")
    if req != "auto":
        return req
    if object_width_m is None:
        return "power"
    if object_width_m < 0.042:
        return "pinch"
    if object_width_m > 0.088:
        return "wide"
    return "power"


def _clamp_pct(v: float) -> int:
    return max(0, min(100, int(round(v))))


def compute_grasp_angles(
    grasp_type: str,
    *,
    object_width_m: float | None = None,
    force_level: str = "medium",
) -> list[int]:
    """Compute 6-DoF Inspire finger closure targets (0=open..100=closed)."""
    gtype = select_grasp_type(grasp_type, object_width_m)
    fl = str(force_level or "medium").strip().lower()
    if fl not in FORCE_LEVELS:
        raise ValueError(f"force_level must be one of {', '.join(FORCE_LEVELS)}, got {force_level!r}")

    base = list(_BASE_GRASP_ANGLES[gtype])
    bias = _FORCE_BIAS[fl]

    # Width compensation relative to nominal 6.5 cm reference object:
    # narrower object -> close further (+pct), wider object -> close less (-pct).
    width_delta = 0.0
    if object_width_m is not None and gtype in ("power", "pinch", "wide"):
        nominal = 0.030 if gtype == "pinch" else (0.095 if gtype == "wide" else 0.065)
        clamped_w = max(0.012, min(0.12, float(object_width_m)))
        # ~320 pct/m sensitivity => +/-1 cm shifts closure by +/-3.2%.
        width_delta = (nominal - clamped_w) * 320.0

    out: list[int] = []
    for idx, val in enumerate(base):
        if idx == 5:
            # thumb_rotation stays at opposition posture, not squeezed by force bias.
            out.append(_clamp_pct(val))
        elif gtype == "pinch" and idx in (0, 1):
            # Little & ring stay tucked cleanly out of the pinch zone.
            out.append(_clamp_pct(val))
        elif gtype == "support":
            out.append(_clamp_pct(val + 0.5 * bias))
        else:
            out.append(_clamp_pct(val + width_delta + bias))
    return out


def compute_preshape_angles(grasp_type: str, *, object_width_m: float | None = None) -> list[int]:
    """Compute 6-DoF Inspire pre-shape angles to adopt before `align_and_insert`."""
    gtype = select_grasp_type(grasp_type, object_width_m)
    angles = list(_PRESHAPE_ANGLES[gtype])
    # For wide objects (> 8 cm), open all four fingers fully before insertion.
    if object_width_m is not None and object_width_m >= 0.080 and gtype in ("power", "wide"):
        angles[0] = angles[1] = angles[2] = angles[3] = 0
        angles[4] = 0
    return angles


def plan_grasp_alignment(
    side: str,
    *,
    grasp_type: str = "auto",
    handoff: dict | None = None,
    object_width_m: float | None = None,
    force_level: str = "medium",
) -> dict[str, Any]:
    """Compute Inspire-specific pre-shape + `armnavi.align_and_insert` fine alignment.

    From `armnavi`'s standardized pre-grasp standoff (`tcp_pose_base` stopped
    `standoff_m` before the target), this computes:
    - `preshape_angles`: thumb-opposed open posture safe for insertion
    - `align_and_insert`: exact `insert_depth_m`, `offset_tcp`, `rot_tcp`
    - `grasp_angles`: target 6-DoF finger closure for `hand.grasp` / `hand.hold`
    - `warnings`: explicit operator warnings (e.g. object wider than Inspire span)
    """
    resolved_side = normalize_side(side, handoff=handoff)
    width_m = infer_object_width_m(object_width_m=object_width_m, handoff=handoff)
    gtype = select_grasp_type(grasp_type, width_m)
    preshape = compute_preshape_angles(gtype, object_width_m=width_m)
    grasp_angles = compute_grasp_angles(gtype, object_width_m=width_m, force_level=force_level)

    standoff_m = INSPIRE_DEFAULT_STANDOFF_M
    if isinstance(handoff, dict) and handoff.get("standoff_m") is not None:
        try:
            s_val = float(handoff["standoff_m"])
            if math.isfinite(s_val) and s_val >= 0.0:
                standoff_m = s_val
        except (TypeError, ValueError):
            pass

    # Base insert depth brings the grasp pocket center onto the target center.
    # Adjustments per Inspire grasp taxonomy:
    # - power / wide: pocket center sits slightly back of the front face -> pull back
    #   by 1.0 cm so palm doesn't push lightweight cups before closing.
    # - pinch: thumb-index pinch point is ~2.5 cm forward of the power pocket ->
    #   insert 2.5 cm less so fingertips meet right at the object center.
    # - support: slip palm slightly underneath and centered.
    if gtype == "pinch":
        insert_depth_m = max(0.0, standoff_m - 0.025)
    elif gtype == "wide":
        insert_depth_m = max(0.0, standoff_m - 0.015)
    elif gtype == "support":
        insert_depth_m = max(0.0, standoff_m)
    else:
        insert_depth_m = max(0.0, standoff_m - 0.010)

    # Fine TCP-frame lateral/vertical alignment (`offset_tcp = [dx, dy, dz]`):
    # Remember our verified URDF palm-to-TCP mapping:
    #   left  hand: +X_tcp = -X_palm (back of hand), +Y_tcp = +Y_palm (thumb UP)
    #   right hand: +X_tcp = +X_palm (palm inner),   +Y_tcp = -Y_palm (thumb UP)
    # For pinch, bias slightly downward in +Y_tcp (-0.012 m) so index+thumb align
    # with the object center rather than the middle finger centerline.
    # For power/wide side grasp, bias ~0.008 m toward the palm-open side so the
    # thumb clears the near face on insertion and wraps smoothly around the object.
    dx_tcp = 0.0
    dy_tcp = 0.0
    if gtype == "pinch":
        dy_tcp = -0.012
    elif gtype in ("power", "wide"):
        palm_clear = 0.008
        # Shift slightly toward back-of-palm so palm doesn't clip near edge on entry
        dx_tcp = +palm_clear if resolved_side == "left" else -palm_clear
    elif gtype == "support":
        dy_tcp = -0.025

    warnings: list[str] = []
    if width_m is not None and width_m > INSPIRE_MAX_GRASP_WIDTH_M:
        warnings.append(
            f"目标估计宽度 {width_m * 100:.1f} cm 超过 Inspire 单手舒适包络 "
            f"({INSPIRE_MAX_GRASP_WIDTH_M * 100:.0f} cm)，建议使用双手协同或 support 托举"
        )

    arm_name = "arm_l" if resolved_side == "left" else ("arm_r" if resolved_side == "right" else "")
    return {
        "side": resolved_side,
        "arm": arm_name,
        "grasp_type": gtype,
        "force_level": str(force_level or "medium").strip().lower(),
        "object_width_m": round(width_m, 4) if width_m is not None else None,
        "preshape_angles": preshape,
        "grasp_angles": grasp_angles,
        "align_and_insert": {
            "arm": arm_name,
            "insert_depth_m": round(insert_depth_m, 4),
            "offset_tcp": [round(dx_tcp, 4), round(dy_tcp, 4), 0.0],
            "rot_tcp": [0.0, 0.0, 0.0],
        },
        "warnings": warnings,
    }


def needs_staged_thumb_opposition(
    commanded_angles: Sequence[int],
    measured_open_ratios: Sequence[float] | None = None,
) -> bool:
    """Return True if thumb rotation should be positioned before closing four fingers."""
    if len(commanded_angles) < 6:
        return False
    target_thumb_rot = int(commanded_angles[5])
    if target_thumb_rot < _THUMB_OPPOSITION_STAGE_THRESHOLD:
        return False
    if measured_open_ratios is not None and len(measured_open_ratios) >= 6:
        # Wire polarity: open_ratio 1.0 = 0% closure, 0.0 = 100% closure.
        cur_thumb_rot_pct = (1.0 - max(0.0, min(1.0, float(measured_open_ratios[5])))) * 100.0
        if abs(cur_thumb_rot_pct - target_thumb_rot) < 20.0:
            return False
    return True


def evaluate_grasp_feedback(
    commanded_angles: Sequence[int],
    measured_open_ratios: Sequence[float] | None,
    *,
    grasp_type: str = "power",
    measured_efforts: Sequence[float] | None = None,
) -> dict[str, Any]:
    """Classify grasp outcome from live Inspire hand state feedback.

    Inspire wire polarity: `open_ratio == 1.0` means open (`0%` closure),
    `open_ratio == 0.0` means fully closed (`100%` closure).

    When an object sits inside the fingers, the active grasping fingers arrest
    short of full closure (`>= 8%` residual gap against commanded target or
    sustained motor effort), whereas closing on empty air runs all the way to
    the commanded closure without resistance.
    """
    if measured_open_ratios is None or len(measured_open_ratios) < 6:
        return {
            "feedback_available": False,
            "held": None,
            "object_detected": None,
            "status": "no_feedback",
            "closure_pct": None,
        }

    closure_pct = [
        round((1.0 - max(0.0, min(1.0, float(r)))) * 100.0, 1)
        for r in measured_open_ratios[:6]
    ]
    # Active grasping fingers (exclude thumb_rotation; for pinch focus on index/middle/thumb)
    active_idx = (2, 3, 4) if grasp_type == "pinch" else (0, 1, 2, 3, 4)
    gaps = [float(commanded_angles[i]) - closure_pct[i] for i in active_idx]
    max_gap = max(gaps) if gaps else 0.0
    mean_closure = sum(closure_pct[i] for i in active_idx) / max(1, len(active_idx))

    effort_hit = False
    if measured_efforts is not None and len(measured_efforts) >= 6:
        effort_hit = any(abs(float(measured_efforts[i])) >= 0.15 for i in active_idx)

    # Fingers visibly closed at least partway AND stalled short of target (or effort detected)
    if mean_closure >= 18.0 and (max_gap >= 8.0 or effort_hit):
        status = "held"
        held = True
        object_detected = True
    elif mean_closure >= 70.0 and max_gap < 6.0 and not effort_hit:
        status = "closed_empty"
        held = False
        object_detected = False
    else:
        status = "uncertain"
        held = None
        object_detected = None

    return {
        "feedback_available": True,
        "held": held,
        "object_detected": object_detected,
        "status": status,
        "closure_pct": {name: val for name, val in zip(FINGER_NAMES, closure_pct)},
        "max_residual_gap_pct": round(max_gap, 1),
    }
