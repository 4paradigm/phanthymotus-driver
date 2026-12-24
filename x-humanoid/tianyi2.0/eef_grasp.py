"""Tianyi 2.0 standalone `eef_grasp` card + Inspire 6-DoF hand grasp planner.

Implements the end-effector half of the `armnavi` + `ik` + driver architecture:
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
4. `TianyiEefGraspPlugin` exposes the dedicated `eef_grasp` canvas card (keeping
   the existing `hand` card clean for gestures & raw finger control) with
   `x-resource: ["hand_l", "hand_r"]` so it cooperates seamlessly with 14-DoF
   `arm_servo` (`x-resource: ["arm_l", "arm_r"]`).
"""

from __future__ import annotations

import math
import queue
import threading
import time
from typing import Any, Sequence

EEF_PROFILE_SCHEMA = "motus.eef_profile/1"

# Inspire 6-DoF finger channel order (matches hardware IDs 1..6).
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
#   +Z_tcp = approach / insertion axis pointing FORWARD into the open C-mouth (`-Z_palm`)
#   +Y_tcp = kept upright (+Z_torso) (= thumb side: `+Y_palm` on left, `-Y_palm` on right)
#   +X_tcp = completes right-handed frame (`-X_palm` on left, `+X_palm` on right)
#
# Why C-mouth forward insertion (`+Z_tcp = -Z_palm`, `approach_mode="side"`) instead of
# sideways palm-normal sweeping (`+X_palm`):
#   On the Inspire RH56 five-finger hand, the open C-mouth (thumb on inner side at
#   `x_palm ≈ +9.5 cm`, four fingers on outer side at `x_palm = 0 cm`) opens straight
#   forward along `-Z_palm` with a ~9.5–10.5 cm span. Real-machine video on Tianyi 2.0
#   (`10.100.129.72`) confirmed that sweeping sideways perpendicular to the C-mouth
#   pushes lightweight objects over with the thumb and inner palm wall, whereas gliding
#   straight forward along `-Z_palm` with the C-mouth centered at `x_palm = +4.5 cm`
#   lets the four fingers pass cleanly on the outer side and the thumb on the inner side
#   so any upright bottle, can, mug, box, or tool seats smoothly into the web of the thumb.
#   Combined with official CAD hand length (`z_palm = -12.5 cm`, fingertips at `-20.0 cm`),
#   a 12 cm standoff keeps the fingertips 4.5 cm behind the object before insertion.
#
# Therefore (`R_flange_tcp` columns = `[X_tcp, Y_tcp, Z_tcp]` in `*_palm_link`):
#   left_palm_link  -> TCP: X=-X_palm, Y=+Y_palm, Z=-Z_palm -> R_y(pi), quat = [0, 1, 0, 0]
#   right_palm_link -> TCP: X=+X_palm, Y=-Y_palm, Z=-Z_palm -> R_x(pi), quat = [1, 0, 0, 0]
#
# Functional C-mouth grasp center relative to `{left,right}_palm_link` (which sits at the
# Inspire hand wrist base `{L,R}_base_link`, 8.48 cm distal from `wrist_roll_link`
# per official CAD `tianyi2-official.urdf` and `resource/tianyi2_model.urdf`):
#   - Official CAD distances from `{left,right}_palm_link` along `-Z_palm`:
#       thumb CMC base (`*_thumb_1`) = -6.64 cm, thumb distal (`*_thumb_4`) = -11.83 cm,
#       4-finger MCP knuckles (`*_index_1..little_1`) = -13.45..-13.71 cm,
#       fingertips = ~-20.0 cm;
#   - Inner palm/finger pad sits at `x_palm ≈ +2.0 cm`; placing the functional C-mouth
#     pocket at `x_palm = +5.8 cm, y_palm = 0, z_palm = -12.5 cm` gives ~3.8 cm clearance
#     from the four straight fingers to a 6.5 cm bottle center (verified on 10.100.129.72:
#     +4.5 cm left only 2.5 cm from finger inner face, causing straight fingertips to clip
#     the outer edge of a 6.5 cm bottle during forward insertion).
INSPIRE_GRASP_POCKET_XYZ = (0.058, 0.0, -0.125)
LEFT_PALM_TCP_OFFSET = (*INSPIRE_GRASP_POCKET_XYZ, 0.0, 1.0, 0.0, 0.0)
RIGHT_PALM_TCP_OFFSET = (*INSPIRE_GRASP_POCKET_XYZ, 1.0, 0.0, 0.0, 0.0)

# Extended fingertip overhang distal to the -12.5 cm C-mouth TCP (20.0 - 12.5 = 7.5 cm).
INSPIRE_FINGER_LENGTH_M = 0.075
# Distance from the -12.5 cm C-mouth center back to the palm/thumb web (~3.2 cm):
# objects thicker than 6.4 cm back off slightly so the web seats gently without pushing them.
_INSPIRE_WEB_DEPTH_M = 0.032
# Radial capsule half-width across the Inspire RH56 palm/fingers (~90 mm total palm width -> 45 mm radius,
# matching official CAD `tianyi2-official.urdf` / Inspire RH56 hardware dimensions).
INSPIRE_ENVELOPE_RADIUS_M = 0.045
# 12 cm axial standoff keeps the 7.5 cm extended fingertips 4.5 cm clear behind the object's
# front surface before C-mouth insertion begins.
INSPIRE_DEFAULT_STANDOFF_M = 0.12
# Default axial C-mouth insertion (12 cm standoff + ~1.8 cm nominal surface-to-center).
INSPIRE_DEFAULT_INSERT_M = 0.138
INSPIRE_DEFAULT_RETREAT_M = 0.14
# Ergonomic downward approach pitch (~10 deg = 0.17 rad) keeps little-finger tips > 20 mm
# clear of tabletop collision capsules while keeping all 7 arm joints near neutral.
INSPIRE_DEFAULT_APPROACH_TILT_RAD = 0.17
# Maximum comfortable span between opposed thumb tip and curled fingers (~11 cm).
INSPIRE_MAX_GRASP_WIDTH_M = 0.11

# Inspire RH56 closure force offsets (0..100 scale, higher = tighter grip).
_FORCE_BIAS = {
    "gentle": -8,
    "medium": 0,
    "firm": 10,
}

# Pre-shape poses (0=open, 100=closed):
# - For `power` / `wide` C-mouth forward insertion, pre-open the thumb into wide C-opposition
#   (`thumb_rot = 75` for ~9.5 cm span, `60` for ~10.5 cm wide span, `thumb_bend = 0`,
#   four fingers straight `0`) so the object glides straight between thumb and fingers.
# - For `pinch` (small/flat/lying objects), pre-oppose `thumb_rot = 90` with index/middle
#   open to form a precision two-jaw clamp.
_PRESHAPE_ANGLES: dict[str, tuple[int, ...]] = {
    "power": (0, 0, 0, 0, 0, 75),
    "pinch": (85, 85, 20, 15, 25, 90),
    "wide": (0, 0, 0, 0, 0, 60),
    "support": (45, 45, 45, 45, 10, 25),
}

# Nominal Inspire RH56 closure targets for a ~6.5 cm diameter object (adjusted by width & force).
_BASE_GRASP_ANGLES: dict[str, tuple[int, ...]] = {
    "power": (78, 80, 80, 78, 66, 80),
    "pinch": (90, 90, 74, 76, 70, 90),
    "wide": (58, 60, 60, 58, 52, 65),
    "support": (65, 65, 65, 65, 20, 30),
}

# Minimum thumb opposition angle before fingers close on power/pinch/wide grasps.
_THUMB_OPPOSITION_STAGE_THRESHOLD = 45


# ── Pure ROS-free geometry & grasp planning helpers ──────────────────────────


def build_inspire_eef_profile(
    *,
    approach_mode: str = "side",
    approach_tilt_rad: float = INSPIRE_DEFAULT_APPROACH_TILT_RAD,
    standoff_m: float = INSPIRE_DEFAULT_STANDOFF_M,
    insert_depth_m: float = INSPIRE_DEFAULT_INSERT_M,
    retreat_m: float = INSPIRE_DEFAULT_RETREAT_M,
) -> dict[str, Any]:
    """Build Tianyi 2.0's `motus.eef_profile/1` declaration for Inspire 6-DoF hands.

    Uses C-mouth forward insertion (`+Z_tcp = -Z_palm`, `approach_mode="side"`):
    `armnavi` aligns the open C-mouth (`x_palm = +5.8 cm, z_palm = -12.5 cm`) behind the
    object along `shoulder -> object` (with automatic multi-candidate obstacle detours and
    flat-object pitch adaptation) so the four fingers pass on the outer side and the open
    thumb passes on the inner side cleanly into the web of the thumb.
    """
    mode = str(approach_mode or "side").strip().lower()
    tilt = float(approach_tilt_rad)
    return {
        "schema": EEF_PROFILE_SCHEMA,
        "name": "tianyi_inspire_rh56",
        "tcp_offset": list(RIGHT_PALM_TCP_OFFSET),
        "approach_mode": mode,
        "approach_dir": [1.0, 0.0, 0.0] if mode == "custom" else None,
        "approach_tilt_rad": tilt,
        "roll_rad": 0.0,
        "standoff_m": float(standoff_m),
        "insert_depth_m": float(insert_depth_m),
        "retreat_m": float(retreat_m),
        "envelope_radius_m": INSPIRE_ENVELOPE_RADIUS_M,
        "finger_length_m": INSPIRE_FINGER_LENGTH_M,
        "orientation_mode": "full_6d",
        # Palm link, C-mouth pocket (-12.5 cm), fingertip overhang (7.5 cm), and 45 mm palm half-width
        # are aligned to official CAD `tianyi2-official.urdf` and Inspire RH56 datasheet dimensions.
        "source": "cad",
        "arms": {
            "arm_l": {
                "name": "tianyi_inspire_rh56_left",
                "tcp_offset": list(LEFT_PALM_TCP_OFFSET),
                "approach_mode": mode,
                "approach_dir": [1.0, 0.0, 0.0] if mode == "custom" else None,
                "approach_tilt_rad": tilt,
                "roll_rad": 0.0,
            },
            "arm_r": {
                "name": "tianyi_inspire_rh56_right",
                "tcp_offset": list(RIGHT_PALM_TCP_OFFSET),
                "approach_mode": mode,
                "approach_dir": [1.0, 0.0, 0.0] if mode == "custom" else None,
                "approach_tilt_rad": tilt,
                "roll_rad": 0.0,
            },
        },
    }


def normalize_side(side: str | None, *, handoff: dict | None = None) -> str:
    """Resolve `left` / `right` / `both` from explicit side or `armnavi` handoff arm."""
    if side:
        low = str(side).strip().lower()
        if low in ("", "auto"):
            low = ""
        elif low in ("left", "l", "arm_l", "left_arm", "左", "左手", "左臂"):
            return "left"
        elif low in ("right", "r", "arm_r", "right_arm", "右", "右手", "右臂"):
            return "right"
        elif low == "both":
            return "both"
        else:
            raise ValueError(f"side must be auto, left, right, or both, got {side!r}")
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
        # Prefer 3D foreground depth PCA `object_geometry.extents_3d` (true physical width,
        # unaffected by loose 2D VOP bounding-box padding observed on Tianyi 2.0: 6.2 cm 3D
        # vs 11.15 cm 2D bbox on a 500 ml bottle). Fall back to 2D `target_extent_m[0]`.
        geom = handoff.get("object_geometry")
        if isinstance(geom, dict):
            ext3 = geom.get("extents_3d")
            if isinstance(ext3, (list, tuple)) and len(ext3) >= 2:
                if not isinstance(ext3[0], bool) and not isinstance(ext3[1], bool):
                    try:
                        dx, dy = float(ext3[0]), float(ext3[1])
                        if math.isfinite(dx) and math.isfinite(dy) and dx > 0.005 and dy > 0.005:
                            if bool(geom.get("lying_flat")):
                                return min(dx, dy)
                            return 0.5 * (dx + dy)
                    except (TypeError, ValueError):
                        pass
        extent = handoff.get("target_extent_m")
        if isinstance(extent, (list, tuple)) and len(extent) >= 1:
            if not any(isinstance(v, bool) for v in extent[:2]):
                try:
                    vals = [float(v) for v in extent[:2]]
                    if all(math.isfinite(v) and v > 0.0 for v in vals):
                        return vals[0]
                except (TypeError, ValueError):
                    pass
    return None


def infer_object_height_m(*, handoff: dict | None = None) -> float | None:
    """Extract estimated object height (metres) from `handoff` 3D geometry or 2D extent."""
    if not isinstance(handoff, dict):
        return None
    geom = handoff.get("object_geometry")
    if isinstance(geom, dict):
        for key in ("height_above_table_m",):
            raw = geom.get(key)
            if isinstance(raw, (int, float)) and not isinstance(raw, bool) and math.isfinite(float(raw)) and float(raw) > 0.005:
                return float(raw)
        ext3 = geom.get("extents_3d")
        if isinstance(ext3, (list, tuple)) and len(ext3) >= 3 and not isinstance(ext3[2], bool):
            try:
                dz = float(ext3[2])
                if math.isfinite(dz) and dz > 0.005:
                    return dz
            except (TypeError, ValueError):
                pass
    extent = handoff.get("target_extent_m")
    if isinstance(extent, (list, tuple)) and len(extent) >= 2 and not isinstance(extent[1], bool):
        try:
            h = float(extent[1])
            if math.isfinite(h) and h > 0.005:
                return h
        except (TypeError, ValueError):
            pass
    return None


def select_grasp_type(
    grasp_type: str | None,
    object_width_m: float | None,
    *,
    object_height_m: float | None = None,
    lying_flat: bool = False,
    approach_mode: str | None = None,
    approach_tilt_rad: float = 0.0,
) -> str:
    """Pick the best Inspire grasp taxonomy for the object width, height, and approach geometry."""
    req = str(grasp_type or "auto").strip().lower()
    if req not in GRASP_TYPES:
        raise ValueError(f"grasp_type must be one of {', '.join(GRASP_TYPES)}, got {grasp_type!r}")
    if req != "auto":
        return req
    mode_l = str(approach_mode or "").strip().lower()
    low_or_angled = (
        bool(lying_flat)
        or (object_height_m is not None and object_height_m < 0.068)
        or mode_l == "top_down"
        or float(approach_tilt_rad) >= 0.40
    )
    if low_or_angled:
        if object_width_m is not None and object_width_m > 0.075:
            return "wide"
        return "pinch"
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
        width_delta = (nominal - clamped_w) * 320.0

    out: list[int] = []
    for idx, val in enumerate(base):
        if idx == 5:
            out.append(_clamp_pct(val))
        elif gtype == "pinch" and idx in (0, 1):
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
    if object_width_m is not None and object_width_m >= 0.080 and gtype in ("power", "wide"):
        angles[0] = angles[1] = angles[2] = angles[3] = 0
        angles[4] = 0
    return angles


def plan_grasp_alignment(
    side: str | None,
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
    - `grasp_angles`: target 6-DoF finger closure for `eef_grasp.grasp` / `eef_grasp.hold`
    - `warnings`: explicit operator warnings (e.g. object wider than Inspire span)
    """
    resolved_side = normalize_side(side, handoff=handoff)
    width_m = infer_object_width_m(object_width_m=object_width_m, handoff=handoff)
    height_m = infer_object_height_m(handoff=handoff)
    approach_mode = str(handoff.get("approach_mode") or "").strip().lower() if isinstance(handoff, dict) else ""
    approach_tilt = 0.0
    if isinstance(handoff, dict):
        raw_tilt = handoff.get("approach_tilt_rad")
        if raw_tilt is not None and not isinstance(raw_tilt, bool):
            try:
                t_val = float(raw_tilt)
                if math.isfinite(t_val):
                    approach_tilt = t_val
            except (TypeError, ValueError):
                pass
    lying_flat = bool(
        isinstance(handoff, dict)
        and isinstance(handoff.get("object_geometry"), dict)
        and handoff["object_geometry"].get("lying_flat")
    )
    gtype = select_grasp_type(
        grasp_type,
        width_m,
        object_height_m=height_m,
        lying_flat=lying_flat,
        approach_mode=approach_mode,
        approach_tilt_rad=approach_tilt,
    )
    preshape = compute_preshape_angles(gtype, object_width_m=width_m)
    grasp_angles = compute_grasp_angles(gtype, object_width_m=width_m, force_level=force_level)

    standoff_m = INSPIRE_DEFAULT_STANDOFF_M
    if isinstance(handoff, dict):
        raw_standoff = handoff.get("standoff_m")
        if raw_standoff is not None and not isinstance(raw_standoff, bool):
            try:
                s_val = float(raw_standoff)
                if math.isfinite(s_val) and s_val >= 0.0:
                    standoff_m = min(0.5, s_val)
            except (TypeError, ValueError):
                pass

    # Axial C-mouth insertion along `+Z_tcp = -Z_palm`:
    # - Median front-surface depth sits ~0.15*W behind the frontmost tangent, so advancing
    #   by `surface_to_center_m ≈ 0.35*W` seats the object's true geometric center in the
    #   C-mouth pocket (`x_palm=+5.8 cm, z_palm=-12.5 cm`).
    # - For wider objects (`0.5*W > _INSPIRE_WEB_DEPTH_M`), back off slightly so the thumb
    #   web (-3.2 cm behind TCP) seats gently against the front wall without shoving it.
    # - For `pinch` (small/flat/lying objects), fingertips sit ~7.5 cm ahead of the palm
    #   pocket, so stop 4.5 cm shorter to place the opposed thumb+index tips cleanly onto
    #   the object without driving the palm into the tabletop.
    surface_to_center_m = (
        max(0.010, min(0.030, 0.35 * float(width_m)))
        if width_m is not None
        else 0.022
    )
    obj_half_w = 0.5 * float(width_m) if width_m is not None else 0.0325
    palm_web_backoff = max(0.0, min(0.030, obj_half_w - _INSPIRE_WEB_DEPTH_M))

    dx_tcp = 0.0
    dy_tcp = 0.0
    if gtype == "pinch":
        insert_depth_m = max(0.0, standoff_m - 0.045)
        dy_tcp = 0.0 if (approach_mode == "top_down" or approach_tilt >= 0.40) else -0.012
    elif gtype in ("power", "wide"):
        insert_depth_m = max(0.0, standoff_m + surface_to_center_m - palm_web_backoff)
    elif gtype == "support":
        insert_depth_m = max(0.0, standoff_m + surface_to_center_m - palm_web_backoff)
        dy_tcp = -0.025
    else:
        insert_depth_m = max(0.0, standoff_m + surface_to_center_m - palm_web_backoff)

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


def compute_stage1_opposition_angles(
    preshape_angles: Sequence[int],
    target_angles: Sequence[int],
    *,
    grasp_type: str = "power",
) -> list[int]:
    """Build Stage-1 grasp angles: rotate thumb into opposition while lightly cradling
    the four fingers in proportion to `target_angles` so the object stays seated in the palm."""
    pre = [int(v) for v in preshape_angles[:6]]
    if len(pre) < 6 or len(target_angles) < 6:
        return list(target_angles[:6])
    if grasp_type in ("power", "wide"):
        for i in range(4):
            # Width-proportional gentle cradle (~40% for slim bottles, ~28% for wide boxes/mugs)
            pre[i] = max(pre[i], min(45, int(round(int(target_angles[i]) * 0.50))))
        pre[4] = 0  # keep thumb tip unbent while rotating into opposition
    pre[5] = int(target_angles[5])
    return pre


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
    baseline_efforts: Sequence[float] | None = None,
) -> dict[str, Any]:
    """Classify grasp outcome from live Inspire hand state feedback.

    Inspire wire polarity: `open_ratio == 1.0` means open (`0%` closure),
    `open_ratio == 0.0` means fully closed (`100%` closure).
    """
    if measured_open_ratios is None or len(measured_open_ratios) < 6:
        return {
            "feedback_available": False,
            "held": None,
            "object_detected": None,
            "status": "no_feedback",
            "closure_pct": None,
        }
    ratios: list[float] = []
    for r in measured_open_ratios[:6]:
        try:
            fv = float(r)
        except (TypeError, ValueError):
            return {
                "feedback_available": False,
                "held": None,
                "object_detected": None,
                "status": "no_feedback",
                "closure_pct": None,
            }
        if not math.isfinite(fv):
            return {
                "feedback_available": False,
                "held": None,
                "object_detected": None,
                "status": "no_feedback",
                "closure_pct": None,
            }
        ratios.append(fv)

    closure_pct = [
        round((1.0 - max(0.0, min(1.0, r))) * 100.0, 1)
        for r in ratios
    ]
    active_idx = (2, 3, 4) if grasp_type == "pinch" else (0, 1, 2, 3, 4)
    gaps = [float(commanded_angles[i]) - closure_pct[i] for i in active_idx]
    max_gap = max(gaps) if gaps else 0.0
    mean_closure = sum(closure_pct[i] for i in active_idx) / max(1, len(active_idx))

    # Measured on Tianyi 2.0 (`10.100.129.72`, 24.4 Hz `/inspire_hand/state/*`):
    # idle open Inspire RH56 fingers report baseline effort 0.17..0.25 with no load.
    # Require a >=0.25 jump above pre-grasp baseline (or >=0.45 absolute when no
    # baseline was captured) so empty-air closures never falsely report `held=True`.
    effort_hit = False
    if measured_efforts is not None and len(measured_efforts) >= 6:
        has_base = baseline_efforts is not None and len(baseline_efforts) >= 6
        for i in active_idx:
            try:
                ef = float(measured_efforts[i])
            except (TypeError, ValueError):
                continue
            if not math.isfinite(ef):
                continue
            if has_base:
                try:
                    base_ef = float(baseline_efforts[i])
                except (TypeError, ValueError):
                    base_ef = 0.0
                if math.isfinite(base_ef) and abs(ef - base_ef) >= 0.25:
                    effort_hit = True
                    break
            elif abs(ef) >= 0.45:
                effort_hit = True
                break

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


def _inspire_hand_command(angles: Sequence[int]):
    """Build Inspire `JointState` command from percentages (0=open, 100=closed).

    Hardware maps position 1.0 to open and 0.0 to closed, so invert.
    """
    from sensor_msgs.msg import JointState

    msg = JointState()
    msg.name = [str(i + 1) for i in range(6)]
    msg.position = [(100 - int(a)) / 100.0 for a in angles]
    return msg


# ── Standalone `eef_grasp` MCP actuator card ─────────────────────────────────


class TianyiEefGraspPlugin:
    """天轶 2.0 独立末端抓取卡（`eef_grasp`，Inspire 6-DoF 灵巧手）。

    与 `armnavi` + `ik` + `arm_servo` 协同工作：
    - 在 `info()` 中声明标准 `motus.eef_profile/1`（含左右手镜像 TCP 偏移与包络半径），
      由 `agent-core` 在画布启动时自动下发给 `armnavi` 与 `ik`；
    - 独立承担抵近后的预塑形（`prepare_grasp`）、分阶段抓握/握持（`grasp`/`hold`）与
      安全释放（`release`），保持原有 `hand` 卡纯手势/底层控指职责不变；
    - 仅声明 `x-resource: ["hand_l", "hand_r"]`，不与 14-DoF `arm_servo` 冲突。
    """

    def __init__(self, plugin_config: dict, namespace: str, ros2, *, command_executor=None):
        self._cfg = dict(plugin_config or {})
        self._ns = (namespace or "tianyi").strip("/")
        self._ros2 = ros2
        self._command_executor = command_executor
        self._state_topic = f"/{self._ns}/eef_grasp/state"
        self._cmd_input_topic = ""
        raw_stage = self._cfg.get("stage_delay_s", 0.25)
        try:
            stage_s = float(raw_stage) if type(raw_stage) is not bool else 0.25
        except (TypeError, ValueError):
            stage_s = 0.25
        self._stage_delay_s = max(0.0, min(2.0, stage_s)) if math.isfinite(stage_s) else 0.25
        # Inspire RH56 takes ~0.8–0.9 s for full 0->100 finger closure travel; waiting
        # 0.95 s before evaluating position-lag `held` prevents empty-air closure from
        # falsely reporting `held=true` while fingers are still mid-travel.
        raw_wait = self._cfg.get("feedback_wait_s", 0.95)
        try:
            wait_s = float(raw_wait) if type(raw_wait) is not bool else 0.95
        except (TypeError, ValueError):
            wait_s = 0.95
        self._feedback_wait_s = max(0.0, min(2.5, wait_s)) if math.isfinite(wait_s) else 0.95

        def _cfg_float(key: str, default: float, lo: float, hi: float) -> float:
            raw = self._cfg.get(key, default)
            if type(raw) is bool:
                return default
            try:
                val = float(raw)
            except (TypeError, ValueError):
                return default
            return max(lo, min(hi, val)) if math.isfinite(val) else default

        raw_mode = str(self._cfg.get("approach_mode") or "side").strip().lower()
        self._approach_mode = (
            raw_mode if raw_mode in ("side", "lateral", "custom", "top_down", "front") else "side"
        )
        self._standoff_m = _cfg_float("standoff_m", INSPIRE_DEFAULT_STANDOFF_M, 0.0, 0.5)
        self._insert_depth_m = _cfg_float("insert_depth_m", INSPIRE_DEFAULT_INSERT_M, 0.0, 0.5)
        self._retreat_m = _cfg_float("retreat_m", INSPIRE_DEFAULT_RETREAT_M, 0.0, 0.5)
        self._io_lock = threading.RLock()
        self._state_lock = threading.Lock()
        self._cmd_exec_lock = threading.RLock()
        self._cancel_event = threading.Event()
        self._hand_feedback: dict[str, dict] = {}
        self._last_grasp_plan: dict[str, dict] = {}
        self._holding_sides: set[str] = set()
        self._holding_uncertain: set[str] = set()
        self._pub_node = None
        self._core_node = None
        self._state_pub = None
        self._left_pub = None
        self._right_pub = None
        self._started = False
        self._start_error = ""
        self._in_flight_req_ids: set[str] = set()
        self._completed_acks: dict[str, dict] = {}
        self._cmd_queue: queue.Queue[tuple[int, str, str, dict] | None] = queue.Queue(maxsize=16)
        self._cmd_worker: threading.Thread | None = None
        self._worker_epoch: int = 0

    def get_tool(self) -> dict:
        return {
            "name": "eef_grasp",
            "type": "actuator",
            "x-declares-eef-profile": True,
            "description": (
                "天轶 2.0 末端抓取执行器（Inspire 灵巧手）— 配合 armnavi 抵近后的预塑形、分阶段抓取、"
                "稳定握持与安全释放；并在 info() 中声明 motus.eef_profile/1 供 armnavi / ik 自动对齐 TCP。"
            ),
            "inputSchema": {
                "type": "object",
                "properties": {
                    "action": {
                        "type": "string",
                        "enum": ["start", "stop", "prepare_grasp", "grasp", "hold", "release", "info"],
                        "description": (
                            "start/stop=启停域42控制桥接 | "
                            "prepare_grasp=抵近后按目标尺寸预塑形并计算对准推进参数 | "
                            "grasp/hold=分阶段对指抓握并校验反馈 | "
                            "release=先松四指再回大拇指安全释放 | "
                            "info=查询状态与 motus.eef_profile/1"
                        ),
                    },
                    "side": {
                        "type": "string",
                        "enum": ["auto", "left", "right", "both"],
                        "default": "auto",
                        "description": "控制哪只手：auto（默认，传入 handoff 时按 handoff.arm 自动推导；release 无 handoff 且仅单手持物时自动释放该侧，否则右手）或 left / right / both",
                    },
                    "grasp_type": {
                        "type": "string",
                        "enum": list(GRASP_TYPES),
                        "default": "auto",
                        "description": "抓取手型：auto(按目标宽度自动选) | power(包络侧抓) | pinch(捏取) | wide(大口径) | support(托举)",
                    },
                    "force_level": {
                        "type": "string",
                        "enum": list(FORCE_LEVELS),
                        "default": "medium",
                        "description": "抓握力度档位：gentle(轻柔) | medium(适中) | firm(紧握)",
                    },
                    "object_width_m": {
                        "type": "number",
                        "description": "可选目标宽度（米），缺省时自动从 handoff.target_extent_m 读取",
                    },
                    "handoff": {
                        "type": "object",
                        "description": "armnavi.approach 完成返回的 handoff 快照，用于计算 Inspire 专属对准推进与闭合角",
                    },
                    "wait_s": {
                        "type": "number",
                        "description": "grasp/hold 后等待手部反馈判稳的秒数（默认 0.95，0 表示不等待）",
                    },
                },
                "required": ["action"],
                "x-declares-eef-profile": True,
                "x-is-dangerous": True,
                "x-resource": ["hand_l", "hand_r"],
                "x-action-params": {
                    "prepare_grasp": {
                        "params": ["side", "grasp_type", "object_width_m", "handoff"],
                        "description": "armnavi 抵近完成后调用：预先对置拇指、张开四指，并返回 align_and_insert 推进参数",
                    },
                    "grasp": {
                        "params": ["side", "grasp_type", "object_width_m", "handoff", "force_level", "wait_s"],
                        "description": "执行分阶段 Inspire 抓握闭合（先对置拇指再闭合四指）并结合实时反馈判断是否抓牢",
                    },
                    "hold": {
                        "params": ["side", "grasp_type", "object_width_m", "handoff", "force_level", "wait_s"],
                        "description": "grasp 的语义别名：按当前手型稳定握持目标",
                    },
                    "release": {
                        "params": ["side", "handoff"],
                        "description": "先张开四指再复位拇指，平滑安全松开手中物体",
                    },
                    "info": {
                        "params": [],
                        "description": "查询当前灵巧手就绪状态、实时反馈与 motus.eef_profile/1",
                    },
                },
            },
            "topic_in": [
                {
                    "format": "control/grasp",
                    "desc": "可选：接收 armnavi 下发的通用抓取指令（motus.grasp/1），实现无需大模型微操的一键 pick",
                },
            ],
            "topic_out": [
                {
                    "topic": self._state_topic,
                    "format": "state/grasp",
                    "desc": "抓取执行结果、对准推进参数与力/位反馈（motus.grasp/1，可回连 armnavi）",
                },
            ],
        }

    def start(self):
        with self._io_lock:
            if self._started:
                return
            if self._ros2 is None or getattr(self._ros2, "ctx_tianyi", None) is None:
                return
            node = None
            added = False
            try:
                from rclpy.node import Node
                from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
                from sensor_msgs.msg import JointState

                reliable_qos = QoSProfile(
                    reliability=ReliabilityPolicy.RELIABLE,
                    history=HistoryPolicy.KEEP_LAST,
                    depth=5,
                )
                low_lat_qos = QoSProfile(
                    reliability=ReliabilityPolicy.BEST_EFFORT,
                    history=HistoryPolicy.KEEP_LAST,
                    depth=1,
                )
                node = Node("tianyi2_eef_grasp", context=self._ros2.ctx_tianyi)
                left_pub = node.create_publisher(
                    JointState, "/inspire_hand/ctrl/left_hand", reliable_qos
                )
                right_pub = node.create_publisher(
                    JointState, "/inspire_hand/ctrl/right_hand", reliable_qos
                )
                node.create_subscription(
                    JointState,
                    "/inspire_hand/state/left_hand",
                    lambda msg: self._on_hand_feedback("left", msg),
                    low_lat_qos,
                )
                node.create_subscription(
                    JointState,
                    "/inspire_hand/state/right_hand",
                    lambda msg: self._on_hand_feedback("right", msg),
                    low_lat_qos,
                )
                if getattr(self._ros2, "executor_tianyi", None) is not None:
                    self._ros2.executor_tianyi.add_node(node)
                    added = True
                self._pub_node = node
                self._left_pub = left_pub
                self._right_pub = right_pub
                self._started = True
                self._start_error = ""
                print("[TianyiEefGraspPlugin] publishers & feedback subscriptions ready")
            except Exception as exc:
                self._start_error = str(exc)
                if node is not None:
                    if added and getattr(self._ros2, "executor_tianyi", None) is not None:
                        try:
                            self._ros2.executor_tianyi.remove_node(node)
                        except Exception:
                            pass
                    try:
                        node.destroy_node()
                    except Exception:
                        pass
                print(f"[TianyiEefGraspPlugin] WARNING: ROS init failed ({exc})")

    def _ensure_core_bridge(self, input_topic: str = "") -> str:
        """Open optional domain-42 `control/grasp` subscription & `state/grasp` publisher.

        Returns an error string if an explicit `input_topic` could not be bound.
        """
        ctx_core = getattr(self._ros2, "ctx_core", None) if self._ros2 is not None else None
        if ctx_core is None:
            return ""
        clean_topic = input_topic.strip() if isinstance(input_topic, str) else ""
        if clean_topic and not clean_topic.startswith("/"):
            return f"control/grasp input_topic 必须以 '/' 开头，收到 {input_topic!r}"
        with self._io_lock:
            if self._core_node is not None and clean_topic == self._cmd_input_topic:
                return ""
            self._teardown_core_node_locked()
            core_node = None
            added = False
            try:
                from rclpy.node import Node
                from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
                from std_msgs.msg import String

                qos = QoSProfile(
                    reliability=ReliabilityPolicy.RELIABLE,
                    history=HistoryPolicy.KEEP_LAST,
                    depth=10,
                )
                core_node = Node("tianyi2_eef_grasp_core", context=ctx_core)
                state_pub = core_node.create_publisher(String, self._state_topic, qos)
                if clean_topic:
                    core_node.create_subscription(String, clean_topic, self._on_grasp_cmd_msg, qos)
                    self._cmd_input_topic = clean_topic
                else:
                    self._cmd_input_topic = ""
                if getattr(self._ros2, "executor_core", None) is not None:
                    self._ros2.executor_core.add_node(core_node)
                    added = True
                self._core_node = core_node
                self._state_pub = state_pub
                return ""
            except Exception as exc:
                if core_node is not None:
                    if added and getattr(self._ros2, "executor_core", None) is not None:
                        try:
                            self._ros2.executor_core.remove_node(core_node)
                        except Exception:
                            pass
                    try:
                        core_node.destroy_node()
                    except Exception:
                        pass
                print(f"[TianyiEefGraspPlugin] WARNING: core grasp bridge init failed ({exc})")
                return str(exc) if clean_topic else ""

    def _teardown_core_node_locked(self) -> None:
        core_node = self._core_node
        self._core_node = None
        self._state_pub = None
        self._cmd_input_topic = ""
        if core_node is not None:
            try:
                if self._ros2 is not None and getattr(self._ros2, "executor_core", None) is not None:
                    self._ros2.executor_core.remove_node(core_node)
            except Exception:
                pass
            try:
                core_node.destroy_node()
            except Exception:
                pass

    def _publish_grasp_state(self, payload: dict) -> None:
        with self._io_lock:
            pub = self._state_pub
            if pub is None:
                return
            try:
                import json
                from std_msgs.msg import String

                msg = String()
                msg.data = json.dumps(payload, separators=(",", ":"), ensure_ascii=False)
                pub.publish(msg)
            except Exception as exc:
                print(f"[TianyiEefGraspPlugin] WARNING: state/grasp publish failed ({exc})")

    def _on_grasp_cmd_msg(self, message) -> None:
        import json

        try:
            payload = json.loads(getattr(message, "data", "") or "")
        except Exception:
            return
        if not isinstance(payload, dict) or payload.get("schema") != "motus.grasp/1":
            return
        req_id = str(payload.get("req_id") or "").strip()
        op = str(payload.get("op") or "").strip()
        if not req_id or op not in ("prepare_grasp", "grasp", "hold", "release"):
            return
        # Deduplicate in-flight and completed `req_id`s BEFORE the staleness check so
        # idempotent retries of an already-completed (or still-executing) command replay
        # the cached terminal ack instead of falsely aborting a live `armnavi.pick` loop.
        cached_ack: dict | None = None
        with self._state_lock:
            if req_id in self._in_flight_req_ids:
                return
            if req_id in self._completed_acks:
                cached_ack = dict(self._completed_acks[req_id])
        if cached_ack is not None:
            self._publish_grasp_state(cached_ack)
            return

        # Reject stale unseen commands (> 5 s old when stamp_ms shares wall-clock epoch)
        # so an old RELIABLE release/grasp cannot fire unexpectedly after reconnect.
        raw_stamp = payload.get("stamp_ms")
        if (
            isinstance(raw_stamp, (int, float))
            and not isinstance(raw_stamp, bool)
            and math.isfinite(float(raw_stamp))
            and raw_stamp > 0
        ):
            now_ms = int(time.time() * 1000)
            if abs(now_ms - int(raw_stamp)) < 86_400_000 and (now_ms - int(raw_stamp)) > 5000:
                self._publish_grasp_state({
                    "schema": "motus.grasp/1",
                    "req_id": req_id,
                    "op": op,
                    "status": "error",
                    "side": str(payload.get("side") or "auto"),
                    "error": f"stale control/grasp command ({now_ms - int(raw_stamp)} ms old > 5000 ms)",
                    "stamp_ms": now_ms,
                })
                return

        queue_full = False
        with self._state_lock:
            if not self._started:
                return
            if req_id in self._in_flight_req_ids:
                return
            if req_id in self._completed_acks:
                cached_ack = dict(self._completed_acks[req_id])
            else:
                # Atomically reserve `req_id`, ensure the single bounded worker is running,
                # and enqueue under `_state_lock` so `stop()` can never interleave a sentinel
                # before an enqueue and strand `req_id` in `_in_flight_req_ids`.
                self._ensure_cmd_worker_locked()
                try:
                    self._cmd_queue.put_nowait((self._worker_epoch, req_id, op, payload))
                    self._in_flight_req_ids.add(req_id)
                except queue.Full:
                    queue_full = True
        if cached_ack is not None:
            self._publish_grasp_state(cached_ack)
            return
        if queue_full:
            self._publish_grasp_state({
                "schema": "motus.grasp/1",
                "req_id": req_id,
                "op": op,
                "status": "error",
                "side": str(payload.get("side") or "auto"),
                "error": "eef_grasp command queue full",
                "stamp_ms": int(time.time() * 1000),
            })

    def _ensure_cmd_worker_locked(self) -> None:
        if self._cmd_worker is not None and self._cmd_worker.is_alive():
            return
        t = threading.Thread(target=self._cmd_worker_loop, daemon=True, name="eef_grasp_worker")
        self._cmd_worker = t
        t.start()

    def _cmd_worker_loop(self) -> None:
        while True:
            item = self._cmd_queue.get()
            if item is None:
                with self._state_lock:
                    if not self._started and self._cmd_queue.empty():
                        self._cmd_worker = None
                        return
                continue
            epoch, req_id, op, payload = item
            with self._state_lock:
                if epoch != self._worker_epoch:
                    self._in_flight_req_ids.discard(req_id)
                    continue
            try:
                self._handle_grasp_cmd(req_id, op, payload)
            except Exception:
                pass

    def _handle_grasp_cmd(self, req_id: str, op: str, payload: dict) -> dict:
        cmd_args = {
            k: payload[k]
            for k in ("side", "grasp_type", "force_level", "object_width_m", "handoff", "wait_s")
            if k in payload and payload[k] is not None
        }
        # Never hold `_cmd_exec_lock` while invoking `_command_executor` (which enters
        # `bundle.dispatch` and acquires `_hand_command_lock` first, then enters
        # `self.dispatch` -> `_cmd_exec_lock`). Keeping strict lock order
        # `_hand_command_lock -> _cmd_exec_lock` prevents ABBA deadlocks while still
        # serializing all `/inspire_hand/ctrl/*` writes.
        ack: dict | None = None
        is_err = True
        try:
            try:
                if self._command_executor is not None:
                    res = self._command_executor(op, cmd_args)
                else:
                    res = self.dispatch(op, cmd_args)
            except Exception as exc:
                res = {"state": "error", "error": str(exc)}
            is_err = isinstance(res, dict) and (
                res.get("state") in ("error", "interrupted")
                or bool(res.get("interrupted"))
                or "error" in res
            )
            err_msg = ""
            if is_err:
                err_msg = str((res or {}).get("error") or (res or {}).get("message") or "")
                if not err_msg and ((res or {}).get("interrupted") or (res or {}).get("state") == "interrupted"):
                    err_msg = "抓握动作被中断"
            ack = {
                "schema": "motus.grasp/1",
                "req_id": req_id,
                "op": op,
                "status": "error" if is_err else "done",
                "side": (res or {}).get("side", cmd_args.get("side", "auto")),
                "held": (res or {}).get("held"),
                "hand_locked": (res or {}).get("hand_locked"),
                "held_sides": (res or {}).get("held_sides"),
                "grasp_status": (res or {}).get("grasp_status"),
                "align_and_insert": (res or {}).get("align_and_insert"),
                "error": err_msg,
                "stamp_ms": int(time.time() * 1000),
            }
        finally:
            with self._state_lock:
                self._in_flight_req_ids.discard(req_id)
                if not is_err and ack is not None:
                    # Cache only terminal success acks (bounded to 16 recent req_ids) for
                    # idempotent replay; transient errors are never cached so retries run.
                    self._completed_acks[req_id] = dict(ack)
                    while len(self._completed_acks) > 16:
                        oldest_key = next(iter(self._completed_acks))
                        self._completed_acks.pop(oldest_key, None)
        if ack is not None:
            self._publish_grasp_state(ack)
        return ack or {"schema": "motus.grasp/1", "req_id": req_id, "op": op, "status": "error"}

    def stop(self):
        with self._io_lock:
            # Preserve `_holding_sides` across canvas stop: the physical fingers remain
            # closed around any held object until `release` is called, so bundle-level
            # arbitration must keep protecting the hand from `hand`/`servo`/`arm_gesture`.
            with self._state_lock:
                self._started = False
                self._worker_epoch += 1
                self._in_flight_req_ids.clear()
                self._completed_acks.clear()
                while True:
                    try:
                        self._cmd_queue.get_nowait()
                    except queue.Empty:
                        break
                if self._cmd_worker is not None and self._cmd_worker.is_alive():
                    try:
                        self._cmd_queue.put_nowait(None)
                    except queue.Full:
                        pass
            self._teardown_core_node_locked()
            node = self._pub_node
            self._pub_node = None
            self._left_pub = None
            self._right_pub = None
            self._start_error = ""
            if node is not None:
                try:
                    if self._ros2 is not None and getattr(self._ros2, "executor_tianyi", None) is not None:
                        self._ros2.executor_tianyi.remove_node(node)
                except Exception:
                    pass
                try:
                    node.destroy_node()
                except Exception:
                    pass

    def _on_hand_feedback(self, side: str, msg) -> None:
        positions = list(getattr(msg, "position", []) or [])
        efforts = list(getattr(msg, "effort", []) or [])
        if len(positions) < 6:
            return
        try:
            pos_vals = [float(v) for v in positions[:6]]
        except (TypeError, ValueError):
            return
        if not all(math.isfinite(v) for v in pos_vals):
            return
        eff_vals = None
        if len(efforts) >= 6:
            try:
                cand = [float(v) for v in efforts[:6]]
                if all(math.isfinite(v) for v in cand):
                    eff_vals = cand
            except (TypeError, ValueError):
                eff_vals = None
        with self._state_lock:
            self._hand_feedback[side] = {
                "positions": pos_vals,
                "efforts": eff_vals,
                "at_monotonic": time.monotonic(),
            }

    def _fresh_feedback(self, side: str, max_age_s: float = 0.5) -> dict | None:
        with self._state_lock:
            entry = self._hand_feedback.get(side)
        if not entry:
            return None
        if time.monotonic() - entry["at_monotonic"] > max_age_s:
            return None
        return entry

    def _eef_profile(self) -> dict:
        return build_inspire_eef_profile(
            approach_mode=self._approach_mode,
            standoff_m=self._standoff_m,
            insert_depth_m=self._insert_depth_m,
            retreat_m=self._retreat_m,
        )

    def is_holding(self, side: str = "both") -> bool:
        """True if `eef_grasp` currently holds an object on `side` ('left'/'right'/'both').

        Fails closed (checks both sides) for empty, 'auto', 'both', 'all', or
        unrecognized side tokens so callers cannot bypass the hold guard.
        """
        raw = str(side or "").strip().lower()
        if raw in ("", "both", "all", "auto"):
            want = {"left", "right"}
        else:
            try:
                norm = normalize_side(raw)
                want = {"left", "right"} if norm == "both" else {norm}
            except ValueError:
                want = {"left", "right"}
        with self._state_lock:
            return bool(self._holding_sides & want)

    def held_sides(self) -> list[str]:
        with self._state_lock:
            return sorted(self._holding_sides)

    def holding_uncertain_sides(self) -> list[str]:
        with self._state_lock:
            return sorted(self._holding_uncertain & self._holding_sides)

    def _send_angles(self, side: str, angles: Sequence[int]) -> dict:
        with self._io_lock:
            if not self._left_pub or not self._right_pub:
                return {"state": "error", "error": "eef_grasp publishers not initialized"}
            try:
                pubs = []
                if side in ("left", "both"):
                    pubs.append(self._left_pub)
                if side in ("right", "both"):
                    pubs.append(self._right_pub)
                for pub in pubs:
                    pub.publish(_inspire_hand_command(angles))
                return {"state": "moving", "side": side, "angles": list(angles)}
            except Exception as exc:
                return {"state": "error", "error": str(exc)}

    def request_interrupt(self):
        """Wake any in-flight blocking grasp wait so `stop`/`release` never queues behind sleep."""
        self._cancel_event.set()

    def dispatch(self, action: str, args: dict) -> dict:
        if action in ("stop", "release"):
            self._cancel_event.set()
        if action in ("prepare_grasp", "grasp", "hold", "release", "stop"):
            with self._cmd_exec_lock:
                return self._dispatch_inner(action, args)
        return self._dispatch_inner(action, args)

    def _dispatch_inner(self, action: str, args: dict) -> dict:
        args = args or {}

        def _parse_handoff(raw):
            if isinstance(raw, dict):
                return raw
            if isinstance(raw, str) and raw.strip().startswith("{"):
                import json as _json
                try:
                    parsed = _json.loads(raw)
                    if isinstance(parsed, dict):
                        return parsed
                except Exception:
                    pass
            return None

        if action == "prepare_grasp":
            if not self._started:
                self.start()
            handoff = _parse_handoff(args.get("handoff"))
            try:
                plan = plan_grasp_alignment(
                    args.get("side"),
                    grasp_type=args.get("grasp_type", "auto"),
                    handoff=handoff,
                    object_width_m=args.get("object_width_m"),
                    force_level=args.get("force_level", "medium"),
                )
            except ValueError as exc:
                return {"state": "error", "error": str(exc)}
            side = plan["side"]
            result = self._send_angles(side, plan["preshape_angles"])
            if "error" in result:
                return result
            sides = ["left", "right"] if side == "both" else [side]
            with self._state_lock:
                for s in sides:
                    self._last_grasp_plan[s] = plan
            return {
                **result,
                "mode": "prepare_grasp",
                "grasp_type": plan["grasp_type"],
                "preshape_angles": plan["preshape_angles"],
                "recommended_grasp_angles": plan["grasp_angles"],
                "align_and_insert": plan["align_and_insert"],
                "object_width_m": plan["object_width_m"],
                "warnings": plan["warnings"],
            }

        if action in ("grasp", "hold"):
            if not self._started:
                self.start()
            handoff = _parse_handoff(args.get("handoff"))
            try:
                plan = plan_grasp_alignment(
                    args.get("side"),
                    grasp_type=args.get("grasp_type", "auto"),
                    handoff=handoff,
                    object_width_m=args.get("object_width_m"),
                    force_level=args.get("force_level", "medium"),
                )
            except ValueError as exc:
                return {"state": "error", "error": str(exc)}
            # Validate wait_s BEFORE commanding hardware so bad arguments never move the hand.
            wait_s = self._feedback_wait_s
            if args.get("wait_s") is not None:
                if type(args["wait_s"]) is bool:
                    return {"state": "error", "error": f"wait_s must be a number, got {args.get('wait_s')!r}"}
                try:
                    wait_s = float(args["wait_s"])
                except (TypeError, ValueError):
                    return {"state": "error", "error": f"wait_s must be a number, got {args.get('wait_s')!r}"}
                if not math.isfinite(wait_s):
                    return {"state": "error", "error": f"wait_s must be finite, got {args.get('wait_s')!r}"}

            side = plan["side"]
            target_angles = plan["grasp_angles"]
            sides = ["left", "right"] if side == "both" else [side]
            self._cancel_event.clear()

            staged = False
            baseline_efforts_by_side: dict[str, list[float] | None] = {}
            for s in sides:
                fb = self._fresh_feedback(s)
                baseline_efforts_by_side[s] = fb["efforts"] if fb else None
                if needs_staged_thumb_opposition(
                    target_angles, fb["positions"] if fb else None
                ):
                    pre = compute_stage1_opposition_angles(
                        plan["preshape_angles"],
                        target_angles,
                        grasp_type=plan["grasp_type"],
                    )
                    stage_res = self._send_angles(s, pre)
                    if "error" in stage_res:
                        return stage_res
                    staged = True
            if staged and self._stage_delay_s > 0.0:
                if self._cancel_event.wait(timeout=self._stage_delay_s):
                    return {
                        "state": "interrupted",
                        "mode": action,
                        "side": side,
                        "interrupted": True,
                    }

            result = self._send_angles(side, target_angles)
            if "error" in result:
                return result

            # Keep total blocking duration (stage_delay_s + wait_s) strictly below 3 s x-completion budget.
            max_wait_s = max(0.0, 2.5 - (self._stage_delay_s if staged else 0.0))
            wait_s = max(0.0, min(max_wait_s, wait_s))
            if wait_s > 0.0:
                if self._cancel_event.wait(timeout=wait_s):
                    return {
                        "state": "interrupted",
                        "mode": action,
                        "side": side,
                        "interrupted": True,
                    }

            feedback_by_side = {}
            for s in sides:
                fb = self._fresh_feedback(s)
                feedback_by_side[s] = evaluate_grasp_feedback(
                    target_angles,
                    fb["positions"] if fb else None,
                    grasp_type=plan["grasp_type"],
                    measured_efforts=fb["efforts"] if fb else None,
                    baseline_efforts=baseline_efforts_by_side.get(s),
                )
            primary_fb = feedback_by_side[sides[0]]
            if len(sides) == 1:
                agg_held = primary_fb["held"]
                agg_detected = primary_fb["object_detected"]
                agg_status = primary_fb["status"]
            else:
                all_fbs = [feedback_by_side[s] for s in sides]
                if any(fb["status"] == "closed_empty" for fb in all_fbs):
                    agg_held, agg_detected, agg_status = False, False, "closed_empty"
                elif all(fb["held"] is True for fb in all_fbs):
                    agg_held, agg_detected, agg_status = True, True, "held"
                elif all(fb["status"] == "no_feedback" for fb in all_fbs):
                    agg_held, agg_detected, agg_status = None, None, "no_feedback"
                else:
                    agg_held, agg_detected, agg_status = None, None, "uncertain"
            with self._state_lock:
                for s in sides:
                    if feedback_by_side[s]["held"] is False:
                        self._holding_sides.discard(s)
                        self._holding_uncertain.discard(s)
                    elif feedback_by_side[s]["held"] is True:
                        self._holding_sides.add(s)
                        self._holding_uncertain.discard(s)
                    else:
                        # Conservative latch: lock hand when feedback is unavailable/uncertain (None).
                        self._holding_sides.add(s)
                        self._holding_uncertain.add(s)
                hand_locked = any(s in self._holding_sides for s in sides)
                held_sides = sorted(self._holding_sides)
            return {
                **result,
                "mode": action,
                "grasp_type": plan["grasp_type"],
                "force_level": plan["force_level"],
                "staged_thumb_opposition": staged,
                "held": agg_held,
                "hand_locked": hand_locked,
                "held_sides": held_sides,
                "object_detected": agg_detected,
                "grasp_status": agg_status,
                "feedback": feedback_by_side if len(sides) > 1 else primary_fb,
                "warnings": plan["warnings"],
            }

        if action == "release":
            if not self._started:
                self.start()
            handoff = _parse_handoff(args.get("handoff"))
            raw_side = args.get("side")
            if (not raw_side or str(raw_side).strip().lower() == "auto") and handoff is None:
                with self._state_lock:
                    held = sorted(self._holding_sides)
                if len(held) == 1:
                    raw_side = held[0]
                elif len(held) == 2:
                    raw_side = "both"
            try:
                side = normalize_side(raw_side, handoff=handoff)
            except ValueError as exc:
                return {"state": "error", "error": str(exc)}
            stage_res = self._send_angles(side, [0, 0, 0, 0, 0, 60])
            if "error" in stage_res:
                return stage_res
            if self._stage_delay_s > 0.0:
                time.sleep(min(0.15, self._stage_delay_s))
            final_res = self._send_angles(side, [0, 0, 0, 0, 0, 0])
            if "error" in final_res:
                return final_res
            sides = ["left", "right"] if side == "both" else [side]
            with self._state_lock:
                for s in sides:
                    self._holding_sides.discard(s)
                    self._holding_uncertain.discard(s)
            return {**final_res, "mode": "release", "released": True}

        if action == "start":
            self.start()
            if self._ros2 is not None and getattr(self._ros2, "ctx_tianyi", None) is not None and not self._started:
                return {
                    "state": "error",
                    "error": f"eef_grasp ROS 初始化失败：{self._start_error or 'unknown error'}",
                    "eef_profile": self._eef_profile(),
                }
            # Bind optional `control/grasp` input topic & `state/grasp` output topic on domain 42
            in_topic = str(args.get("input_topic") or "").strip()
            if not in_topic and isinstance(args.get("input_topics"), list):
                for t in args["input_topics"]:
                    if isinstance(t, str) and t.startswith("/"):
                        in_topic = t
                        break
            bridge_err = self._ensure_core_bridge(in_topic)
            if bridge_err:
                return {
                    "state": "error",
                    "error": f"eef_grasp control/grasp 桥接失败：{bridge_err}",
                    "eef_profile": self._eef_profile(),
                }
            return {
                "state": "ready",
                "eef_profile": self._eef_profile(),
                "held_sides": self.held_sides(),
                "topic_out": [{"topic": self._state_topic, "format": "state/grasp"}],
                "grasp_input": self._cmd_input_topic,
            }

        if action == "info":
            return {
                "state": "ready" if self._started else "idle",
                "eef_profile": self._eef_profile(),
                "held_sides": self.held_sides(),
                "topic_out": [{"topic": self._state_topic, "format": "state/grasp"}],
                "grasp_input": self._cmd_input_topic,
            }

        if action == "stop":
            self.stop()
            return {"state": "idle"}

        return {"state": "error", "error": f"unknown action: {action}"}
