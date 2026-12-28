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
import uuid
from typing import Any, Sequence

EEF_PROFILE_SCHEMA = "motus.eef_profile/1"
GRASP_PLAN_SCHEMA = "motus.grasp_plan/1"

# Inspire 6-DoF finger channel order (matches hardware IDs 1..6).
FINGER_NAMES = ("little", "ring", "middle", "index", "thumb_bend", "thumb_rotation")
GRASP_TYPES = ("auto", "power", "pinch", "wide", "support")
FORCE_LEVELS = ("gentle", "medium", "firm")

# Guidance offered by the read-only `plan_grasp` action. The physical angle tables
# below remain the single source of truth; these notes only describe the tradeoffs
# so a multimodal LLM can choose a hand strategy from the observed object structure.
_GRASP_TYPE_GUIDE: dict[str, dict[str, Any]] = {
    "power": {
        "display_name": "包络抓握（power）",
        "summary": "四指与拇指对置包裹物体，以较大的掌指接触面包住侧壁。",
        "best_for": [
            "瓶、杯、盒等有可包覆侧壁、能容下指腹的物体",
            "重心较稳、表面连续且宽度在 Inspire 单手舒适范围内的物体",
        ],
        "cautions": [
            "薄壁、易碎、易变形物体应降低力度并确认接触面",
            "宽度超过约 11 cm 时仅返回规划与告警，需确认实际包络可达",
        ],
    },
    "pinch": {
        "display_name": "指尖捏取（pinch）",
        "summary": "收起无名指和小指，以拇指对置食指、中指形成局部捏取。",
        "best_for": [
            "较薄、较小的边缘、片状物或只露出局部的可捏部位",
            "需要避开周围遮挡、只能局部接触的物体",
        ],
        "cautions": [
            "不适合重物、湿滑或接触面积很小的表面",
            "先确认目标部位能承受捏取力，优先使用 gentle 档",
        ],
    },
    "wide": {
        "display_name": "宽口包络抓握（wide）",
        "summary": "预先张开较大口径，再以四指和拇指对置包覆较宽的物体。",
        "best_for": [
            "口径较大的杯、罐等接近或超过普通 power 宽度的物体",
            "有明显侧壁且可被张开后的手指跨过的物体",
        ],
        "cautions": [
            "超过约 11 cm 时准确性显著下降，优先考虑 support 或双手协同",
            "插入和闭合前先确认张开的指尖不会扫到周边物体",
        ],
    },
    "support": {
        "display_name": "掌面托举（support）",
        "summary": "手掌作为承托面，四指与拇指保持较展开的托举姿态，以支撑为主。",
        "best_for": [
            "有可进入的底部或侧面支撑面、适合托起的较重/较大物体",
            "外形规则、靠掌面承重比靠指尖夹紧更稳的物体",
        ],
        "cautions": [
            "不等同于强力夹持；需确认物体重心落在支撑面内",
            "球形、易滚或没有托举空间的物体不宜直接使用",
        ],
    },
}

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
# Functional grasp pocket relative to `{left,right}_palm_link` (which is already
# 8.48 cm distal from `wrist_roll_link` per `resource/tianyi2_model.urdf`):
#   - URDF distances from `left_palm_link`: thumb base at -1.5 cm, MCP knuckles
#     (palm grasp pocket center) at -6.55 cm, PIP at -10.3 cm, extended fingertips
#     at -14.05 cm;
#   - verified on Tianyi 2.0 (10.100.129.72, 2026-12-23):
#       * -11.5 cm placed extended fingertips on the bottle front surface while
#         stopping the palm pocket 6.4 cm short; -6.8 cm aligns TCP with MCP.
#       * +3.2 cm is the Inspire hand's own fixed palm-pocket normal offset
#         (independent of object size); object-size-dependent lateral clearance
#         during insertion is computed dynamically from measured `width_m` in
#         `plan_grasp_alignment()` using `_INSPIRE_FINGER_HALF_THICKNESS_M` +
#         `_INSERT_LATERAL_AIR_GAP_M`.
INSPIRE_GRASP_POCKET_XYZ = (0.032, 0.0, -0.068)
LEFT_PALM_TCP_OFFSET = (*INSPIRE_GRASP_POCKET_XYZ, 0.0, 1.0, 0.0, 0.0)
RIGHT_PALM_TCP_OFFSET = (*INSPIRE_GRASP_POCKET_XYZ, 1.0, 0.0, 0.0, 0.0)

INSPIRE_FINGER_LENGTH_M = 0.073
# Physical half-thickness of Inspire RH56 fingers/palm pad (~1.0 cm) plus target
# non-contact air gap (~1.5 cm) used by `plan_grasp_alignment()` to derive
# object-width-adaptive lateral insertion clearance (`0.5 * width_m + 1.0 + 1.5 cm`).
_INSPIRE_FINGER_HALF_THICKNESS_M = 0.010
_INSERT_LATERAL_AIR_GAP_M = 0.015
# Estimated radial capsule radius across palm/fingers (~9 cm width, pending caliper
# measurement; finger length is represented by the palm_link -> tcp_offset segment).
INSPIRE_ENVELOPE_RADIUS_M = 0.045
# 16 cm standoff leaves ~8.7 cm clear air gap in front of extended fingertips (~7.3 cm overhang)
# so wrist reorientation and transparent-object depth jitter during `approach` never brush the object.
INSPIRE_DEFAULT_STANDOFF_M = 0.16
# Default insert carries palm pocket across standoff (16 cm) + ~1.5 cm median-depth-to-center offset.
INSPIRE_DEFAULT_INSERT_M = 0.175
INSPIRE_DEFAULT_RETREAT_M = 0.14
# Maximum comfortable span between opposed thumb tip and curled fingers (~11 cm).
INSPIRE_MAX_GRASP_WIDTH_M = 0.11

# Engineering estimates for Inspire RH56 closure control (0..100 scale, higher = tighter grip;
# pending real-hand object-grasp calibration on Tianyi 2.0).
_FORCE_BIAS = {
    "gentle": -8,
    "medium": 0,
    "firm": 10,
}

# Estimated pre-shape poses (0=open, 100=closed): thumb is rotated into opposition BEFORE
# closing fingers so the thumb never collides with the curling index finger.
_PRESHAPE_ANGLES: dict[str, tuple[int, ...]] = {
    "power": (10, 10, 10, 10, 10, 80),
    "pinch": (85, 85, 20, 15, 25, 90),
    "wide": (0, 0, 0, 0, 0, 65),
    "support": (45, 45, 45, 45, 10, 25),
}

# Estimated nominal closure targets for a ~6.5 cm diameter object (adjusted by width & force).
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
    standoff_m: float = INSPIRE_DEFAULT_STANDOFF_M,
    insert_depth_m: float = INSPIRE_DEFAULT_INSERT_M,
    retreat_m: float = INSPIRE_DEFAULT_RETREAT_M,
) -> dict[str, Any]:
    """Build Tianyi 2.0's `motus.eef_profile/1` declaration for Inspire 6-DoF hands.

    Returned from `TianyiEefGraspPlugin.dispatch("info", ...)` so `agent-core`
    forwards it automatically to `armnavi` and `ik` on canvas start.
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
        # Palm link orientation comes from URDF; grasp pocket offset and envelope radius
        # are conservative estimates pending direct hand measurement.
        "source": "estimated",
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


def _handoff_binding(handoff: dict | None) -> dict | None:
    """Compact identity of an armnavi approach snapshot for plan-commit checks."""
    if not isinstance(handoff, dict) or not handoff:
        return None
    binding: dict[str, Any] = {}
    arm = str(handoff.get("arm") or "").strip().lower()
    if arm in ("arm_l", "left", "left_arm", "l"):
        binding["arm"] = "left"
    elif arm in ("arm_r", "right", "right_arm", "r"):
        binding["arm"] = "right"
    elif arm:
        binding["arm"] = arm
    for key in ("target", "frame", "profile"):
        value = handoff.get(key)
        if value is not None and str(value).strip():
            binding[key] = str(value).strip()
    for key in ("target_position_base", "target_extent_m", "tcp_pose_base"):
        value = handoff.get(key)
        if isinstance(value, (list, tuple)) and value:
            try:
                nums = [float(v) for v in value]
            except (TypeError, ValueError):
                continue
            if all(math.isfinite(v) for v in nums):
                binding[key] = [round(v, 4) for v in nums]
    return binding or None


def _handoff_binding_conflict(prepared: dict | None, current: dict | None) -> str:
    """Return a reason when a new approach snapshot cannot use the committed plan."""
    if not prepared or not current:
        return ""
    for key in ("target", "frame", "profile", "arm"):
        if key in prepared and key in current and prepared[key] != current[key]:
            return f"{key} 已从 {prepared[key]!r} 变为 {current[key]!r}"
    for key in ("target_position_base", "tcp_pose_base"):
        if key in prepared and key in current:
            old, new = prepared[key], current[key]
            if len(old) != len(new) or any(abs(a - b) > 0.005 for a, b in zip(old, new)):
                return f"{key} 已变化（超过 5 mm）"
    if "target_extent_m" in prepared and "target_extent_m" in current:
        old, new = prepared["target_extent_m"], current["target_extent_m"]
        if len(old) != len(new) or any(abs(a - b) > 0.002 for a, b in zip(old, new)):
            return "target_extent_m 已变化（超过 2 mm）"
    return ""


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

    # Median depth over a cylindrical object already sits ~1-1.5 cm behind the front
    # tangent, so add ~0.25 * width (clamped [1.0, 2.0] cm, default 1.5 cm) rather
    # than a full radius; verified on Tianyi 2.0 opaque-bottle video (2026-12-23)
    # where +3.5 cm over-inserted the wrist base ~2 cm past the bottle center.
    surface_to_center_m = (
        max(0.010, min(0.020, 0.25 * float(width_m)))
        if width_m is not None
        else 0.015
    )
    if gtype == "pinch":
        insert_depth_m = max(0.0, standoff_m - 0.025)
    elif gtype == "wide":
        insert_depth_m = max(0.0, standoff_m + min(0.018, surface_to_center_m))
    elif gtype == "support":
        insert_depth_m = max(0.0, standoff_m + 0.015)
    else:
        insert_depth_m = max(0.0, standoff_m + surface_to_center_m)

    dx_tcp = 0.0
    dy_tcp = 0.0
    if gtype == "pinch":
        dy_tcp = -0.012
    elif gtype in ("power", "wide"):
        # Compute lateral palm clearance dynamically from the measured object width
        # rather than assuming one fixed bottle radius:
        #   desired palm-plane offset = object half-width + finger half-thickness + air gap
        # Subtract the hand's static tcp_offset.x so narrow bottles, standard 7 cm
        # bottles, and 9.5 cm mugs all get the same ~1.5 cm non-contact air gap
        # during straight insertion while remaining within Inspire finger wrap reach.
        obj_half_w = 0.5 * float(width_m) if width_m is not None else 0.0325
        desired_lateral_m = (
            obj_half_w + _INSPIRE_FINGER_HALF_THICKNESS_M + _INSERT_LATERAL_AIR_GAP_M
        )
        palm_clear = max(
            0.0,
            min(0.045, desired_lateral_m - float(INSPIRE_GRASP_POCKET_XYZ[0])),
        )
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


def describe_grasp_options(
    side: str | None,
    *,
    handoff: dict | None = None,
    object_width_m: float | None = None,
    force_level: str = "medium",
) -> dict[str, Any]:
    """Return read-only Inspire strategy candidates for an LLM to choose from.

    The width-based `auto_selected` entry is only a fallback recommendation. The
    caller remains free to choose any concrete strategy from the observed object
    structure; no motor command is sent by this function.
    """
    resolved_side = normalize_side(side, handoff=handoff)
    width_m = infer_object_width_m(object_width_m=object_width_m, handoff=handoff)
    force = str(force_level or "medium").strip().lower()
    if force not in FORCE_LEVELS:
        raise ValueError(f"force_level must be one of {', '.join(FORCE_LEVELS)}, got {force_level!r}")
    auto_type = select_grasp_type("auto", width_m)
    options: list[dict[str, Any]] = []
    for gtype in ("power", "pinch", "wide", "support"):
        plan = plan_grasp_alignment(
            resolved_side,
            grasp_type=gtype,
            handoff=handoff,
            object_width_m=object_width_m,
            force_level=force,
        )
        guide = _GRASP_TYPE_GUIDE[gtype]
        options.append(
            {
                "grasp_type": gtype,
                "display_name": guide["display_name"],
                "summary": guide["summary"],
                "best_for": list(guide["best_for"]),
                "cautions": list(guide["cautions"]),
                "auto_selected": gtype == auto_type,
                "preshape_angles": list(plan["preshape_angles"]),
                "grasp_angles": list(plan["grasp_angles"]),
                "align_and_insert": dict(plan["align_and_insert"]),
                "warnings": list(plan["warnings"]),
            }
        )
    return {
        "schema": GRASP_PLAN_SCHEMA,
        "side": resolved_side,
        "arm": "arm_l" if resolved_side == "left" else ("arm_r" if resolved_side == "right" else ""),
        "object_width_m": round(width_m, 4) if width_m is not None else None,
        "force_level": force,
        "auto_selected": auto_type,
        "options": options,
        "hardware_command_sent": False,
    }


def _grasp_outcome(status: str) -> str:
    """Normalize evaluator status into a stable closed-loop outcome token."""
    if status == "held":
        return "held"
    if status == "closed_empty":
        return "empty"
    if status == "no_feedback":
        return "no_feedback"
    return "uncertain"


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
                if math.isfinite(base_ef) and (abs(ef) - abs(base_ef)) >= 0.25:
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
        raw_wait = self._cfg.get("feedback_wait_s", 0.35)
        try:
            wait_s = float(raw_wait) if type(raw_wait) is not bool else 0.35
        except (TypeError, ValueError):
            wait_s = 0.35
        self._feedback_wait_s = max(0.0, min(2.5, wait_s)) if math.isfinite(wait_s) else 0.35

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
        self._approach_mode = raw_mode if raw_mode in ("side", "top", "front") else "side"
        self._standoff_m = _cfg_float("standoff_m", INSPIRE_DEFAULT_STANDOFF_M, 0.0, 0.5)
        self._insert_depth_m = _cfg_float("insert_depth_m", INSPIRE_DEFAULT_INSERT_M, 0.0, 0.5)
        self._retreat_m = _cfg_float("retreat_m", INSPIRE_DEFAULT_RETREAT_M, 0.0, 0.5)
        self._io_lock = threading.RLock()
        self._state_lock = threading.Lock()
        self._cmd_exec_lock = threading.Lock()
        self._hand_feedback: dict[str, dict] = {}
        self._last_grasp_plan: dict[str, dict] = {}
        self._committed_grasps: dict[str, dict] = {}
        self._last_grasp_feedback: dict[str, dict] = {}
        self._holding_sides: set[str] = set()
        self._pub_node = None
        self._core_node = None
        self._state_pub = None
        self._left_pub = None
        self._right_pub = None
        self._started = False
        self._start_error = ""
        self._last_req_id = ""
        self._in_flight_req_id = ""
        self._last_ack: dict | None = None
        # All accepted request IDs, including pending (`None`) and completed acks.
        # This is what makes retries idempotent across overlapping requests.
        self._request_acks: dict[str, dict | None] = {}
        self._cmd_queue: queue.Queue = queue.Queue()
        self._cmd_worker: threading.Thread | None = None
        self._cmd_generation = 0

    def get_tool(self) -> dict:
        return {
            "name": "eef_grasp",
            "type": "actuator",
            "description": (
                "天轶 2.0 末端抓取执行器（Inspire 灵巧手）— 配合 armnavi 抵近后的预塑形、分阶段抓取、"
                "稳定握持、抓握后复查与安全释放。支路：plan_grasp（只读列出可选策略）→ "
                "prepare_grasp（提交所选手型并预塑形）→ armnavi/ik 推进 → grasp → check_grasp（只读复查）→ "
                "armnavi/ik 抬升；并在 info() 中声明 motus.eef_profile/1 供 armnavi / ik 自动对齐 TCP。"
            ),
            "inputSchema": {
                "type": "object",
                "properties": {
                    "action": {
                        "type": "string",
                        "enum": ["plan_grasp", "prepare_grasp", "grasp", "hold", "release", "check_grasp", "info"],
                        "description": (
                            "plan_grasp=抵近完成后只读比较 power/pinch/wide/support 手型的几何与适用说明，不驱动硬件 | "
                            "prepare_grasp=提交由调用方/大模型选定的 grasp_type/force_level，预塑形并返回 plan_id 与推进参数 | "
                            "grasp/hold=分阶段对指抓握并校验反馈 | "
                            "check_grasp=不驱动手指，仅用新鲜反馈复查当前抓握是否仍成立 | "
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
                        "description": "抓取手型：auto(仅无已提交方案时按目标宽度自动选；已 prepare 后沿用提交的方案) | power(包络抓握) | pinch(指尖捏取) | wide(宽口包络) | support(掌面托举)。LLM 可在 plan_grasp 后显式选择任意一种，而非被宽度自动选项限制",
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
                        "description": "grasp/hold 后等待手部反馈判稳的秒数（默认 0.35，0 表示不等待）",
                    },
                    "rationale": {
                        "type": "string",
                        "description": "可选：记录大模型依据物体结构选择该手型/力度的理由，仅用于回显和审计，不改变控制参数",
                    },
                },
                "required": ["action"],
                "x-is-dangerous": True,
                "x-resource": ["hand_l", "hand_r"],
                "x-action-params": {
                    "plan_grasp": {
                        "params": ["side", "grasp_type", "object_width_m", "handoff", "force_level"],
                        "readOnly": True,
                        "description": "只读、不驱动手：抵近完成后把 power/pinch/wide/support 的适用结构、注意事项、预塑形/闭合角与推进参数一起提供给大模型选择；传入具体 grasp_type 时另回显 selected_option",
                    },
                    "prepare_grasp": {
                        "params": ["side", "grasp_type", "force_level", "object_width_m", "handoff", "rationale"],
                        "description": "在抵近完成后提交大模型选定的手型与力度：预塑形并返回 plan_id 与 align_and_insert 推进参数；持物时会拒绝",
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
                    "check_grasp": {
                        "params": ["side", "handoff"],
                        "readOnly": True,
                        "description": "只读复查：对已提交/已执行的抓握，用当前新鲜手部位置与力矩反馈判断 held/empty/uncertain/no_feedback，不驱动手指",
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
                    "desc": "抓取执行结果、plan_id、confirmed_held/outcome、对准推进参数与力/位反馈（motus.grasp/1，可回连 armnavi）",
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

    def _ensure_core_bridge(self, input_topic: str = "") -> None:
        """Open optional domain-42 `control/grasp` subscription & `state/grasp` publisher."""
        ctx_core = getattr(self._ros2, "ctx_core", None) if self._ros2 is not None else None
        if ctx_core is None:
            return
        with self._io_lock:
            if self._core_node is not None and (not input_topic or input_topic == self._cmd_input_topic):
                return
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
                if input_topic and isinstance(input_topic, str) and input_topic.startswith("/"):
                    core_node.create_subscription(String, input_topic, self._on_grasp_cmd_msg, qos)
                    self._cmd_input_topic = input_topic
                else:
                    self._cmd_input_topic = ""
                if getattr(self._ros2, "executor_core", None) is not None:
                    self._ros2.executor_core.add_node(core_node)
                    added = True
                self._core_node = core_node
                self._state_pub = state_pub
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
        # Reject stale queued commands (> 5 s old when stamp_ms shares wall-clock epoch)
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
                return
        cached_ack = None
        with self._state_lock:
            if req_id in self._request_acks:
                cached = self._request_acks[req_id]
                cached_ack = dict(cached) if isinstance(cached, dict) else None
                if cached_ack is None:
                    return  # pending request: retry must not enqueue a second execution
            else:
                # Bound completed history while never discarding pending requests.
                if len(self._request_acks) >= 64:
                    for old_id in list(self._request_acks):
                        if len(self._request_acks) < 64:
                            break
                        if self._request_acks[old_id] is not None:
                            self._request_acks.pop(old_id, None)
                self._request_acks[req_id] = None
                self._in_flight_req_id = req_id
                self._last_req_id = req_id
                self._last_ack = None
                worker = self._cmd_worker
                if worker is None or not worker.is_alive():
                    worker = threading.Thread(
                        target=self._grasp_cmd_worker,
                        daemon=True,
                        name="eef_grasp_cmd",
                    )
                    self._cmd_worker = worker
                    worker.start()
                self._cmd_queue.put((req_id, op, payload, self._cmd_generation))
        if cached_ack is not None:
            self._publish_grasp_state(cached_ack)
        return

    def _grasp_cmd_worker(self) -> None:
        """Single FIFO worker: serialized execution in arrival order, no per-request races."""
        while True:
            item = self._cmd_queue.get()
            try:
                if item is None:
                    return
                req_id, op, payload, generation = item
                if generation != self._cmd_generation:
                    self._finish_stale_queued_cmd(req_id, op, "eef_grasp stopped before execution")
                    continue
                self._handle_grasp_cmd(req_id, op, payload)
            except Exception as exc:
                # Never let one malformed command kill the worker and strand later commands.
                print(f"[TianyiEefGraspPlugin] WARNING: queued grasp command failed: {exc}")
                if isinstance(item, tuple) and len(item) >= 2:
                    self._finish_stale_queued_cmd(item[0], item[1], f"internal error: {exc}")
            finally:
                self._cmd_queue.task_done()

    def _finish_stale_queued_cmd(self, req_id: str, op: str, reason: str) -> None:
        """Cache an error ack for a command invalidated by stop or an internal failure."""
        ack = {
            "schema": "motus.grasp/1",
            "req_id": req_id,
            "op": op,
            "status": "error",
            "error": reason,
            "stamp_ms": int(time.time() * 1000),
        }
        with self._state_lock:
            if isinstance(self._request_acks.get(req_id), dict):
                return  # never overwrite a real completion ack
            self._request_acks[req_id] = dict(ack)
            if self._in_flight_req_id == req_id:
                self._in_flight_req_id = ""
            if self._last_req_id == req_id:
                self._last_ack = dict(ack)
        self._publish_grasp_state(ack)

    def _handle_grasp_cmd(self, req_id: str, op: str, payload: dict) -> dict:
        cmd_args = {
            k: payload[k]
            for k in ("side", "grasp_type", "force_level", "object_width_m", "handoff", "wait_s", "rationale")
            if k in payload and payload[k] is not None
        }
        # Serialize direct `dispatch` calls in tests/tools against the queue worker and
        # keep staged `/inspire_hand/ctrl/*` sequences from interleaving.
        with self._cmd_exec_lock:
            try:
                if self._command_executor is not None:
                    res = self._command_executor(op, cmd_args)
                else:
                    res = self.dispatch(op, cmd_args)
            except Exception as exc:
                res = {"state": "error", "error": str(exc)}
        if not isinstance(res, dict):
            res = {"state": "error", "error": "grasp command returned no result"}
        is_err = res.get("state") == "error" or "error" in res
        ack = {
            "schema": "motus.grasp/1",
            "req_id": req_id,
            "op": op,
            "status": "error" if is_err else "done",
            "side": res.get("side", cmd_args.get("side", "auto")),
            "held": res.get("held"),
            "confirmed_held": res.get("confirmed_held"),
            "hand_locked": res.get("hand_locked"),
            "held_sides": res.get("held_sides"),
            "grasp_status": res.get("grasp_status"),
            "outcome": res.get("outcome"),
            "plan_id": res.get("plan_id"),
            "object_detected": res.get("object_detected"),
            "feedback": res.get("feedback"),
            "align_and_insert": res.get("align_and_insert"),
            "error": str(res.get("error") or "") if is_err else "",
            "stamp_ms": int(time.time() * 1000),
        }
        with self._state_lock:
            self._request_acks[req_id] = dict(ack)
            if self._in_flight_req_id == req_id:
                self._in_flight_req_id = ""
            if self._last_req_id == req_id:
                self._last_ack = dict(ack)
        self._publish_grasp_state(ack)
        return ack

    def stop(self):
        with self._io_lock:
            # Preserve `_holding_sides` across canvas stop: the physical fingers remain
            # closed around any held object until `release` is called, so bundle-level
            # arbitration must keep protecting the hand from `hand`/`servo`/`arm_gesture`.
            with self._state_lock:
                self._cmd_generation += 1
                self._last_req_id = ""
                self._in_flight_req_id = ""
                self._last_ack = None
                # Commands accepted by the bridge but not yet started must not fire
                # after a stop/restart. Keep their req_ids so duplicates stay answered.
                while True:
                    try:
                        item = self._cmd_queue.get_nowait()
                    except queue.Empty:
                        break
                    try:
                        if isinstance(item, tuple):
                            q_req, q_op = item[0], item[1]
                            self._request_acks[q_req] = {
                                "schema": "motus.grasp/1",
                                "req_id": q_req,
                                "op": q_op,
                                "status": "error",
                                "error": "eef_grasp stopped before execution",
                                "stamp_ms": int(time.time() * 1000),
                            }
                    finally:
                        self._cmd_queue.task_done()
            self._teardown_core_node_locked()
            node = self._pub_node
            self._pub_node = None
            self._left_pub = None
            self._right_pub = None
            self._started = False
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
        """True if `eef_grasp` currently holds an object on `side` ('left'/'right'/'both')."""
        want = {"left", "right"} if side == "both" else {side}
        with self._state_lock:
            return bool(self._holding_sides & want)

    def held_sides(self) -> list[str]:
        with self._state_lock:
            return sorted(self._holding_sides)

    def committed_grasps(self) -> dict[str, dict]:
        """Non-sensitive summary of physically preshaped plans, for info/recovery."""
        with self._state_lock:
            plans = dict(self._committed_grasps)
        return {
            side: {
                "plan_id": plan.get("plan_id"),
                "grasp_type": plan.get("grasp_type"),
                "force_level": plan.get("force_level"),
                "object_width_m": plan.get("object_width_m"),
                "rationale": plan.get("rationale", ""),
            }
            for side, plan in sorted(plans.items())
        }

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

    def _committed_plan_for(self, sides: list[str]) -> tuple[dict | None, str]:
        """Return the single committed plan covering `sides`, or a mismatch reason."""
        with self._state_lock:
            plans = [self._committed_grasps.get(s) for s in sides]
        if all(plan is None for plan in plans):
            return None, ""
        if any(plan is None for plan in plans):
            return None, "所选两侧手并未全部完成同一抓握方案的预塑形，请分别抓取或重新 prepare_grasp"
        ids = {plan.get("plan_id") for plan in plans}
        if len(ids) != 1:
            return None, "所选两侧手已提交不同抓握方案，请使用单侧抓取或重新以同一方案 prepare_grasp"
        return dict(plans[0]), ""

    @staticmethod
    def _aggregate_feedback(sides: list[str], feedback_by_side: dict[str, dict]) -> tuple:
        primary_fb = feedback_by_side[sides[0]]
        if len(sides) == 1:
            return primary_fb["held"], primary_fb["object_detected"], primary_fb["status"], primary_fb
        all_fbs = [feedback_by_side[s] for s in sides]
        if any(fb["status"] == "closed_empty" for fb in all_fbs):
            return False, False, "closed_empty", feedback_by_side
        if all(fb["held"] is True for fb in all_fbs):
            return True, True, "held", feedback_by_side
        if all(fb["status"] == "no_feedback" for fb in all_fbs):
            return None, None, "no_feedback", feedback_by_side
        return None, None, "uncertain", feedback_by_side

    def _update_holding_latches(self, sides: list[str], feedback_by_side: dict[str, dict]) -> tuple[bool, list[str]]:
        with self._state_lock:
            for s in sides:
                if feedback_by_side[s]["held"] is False:
                    self._holding_sides.discard(s)
                else:
                    # Unknown/uncertain keeps the physical hand protected from conflicting cards.
                    self._holding_sides.add(s)
            return any(s in self._holding_sides for s in sides), sorted(self._holding_sides)

    def dispatch(self, action: str, args: dict) -> dict:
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

        if action == "plan_grasp":
            handoff = _parse_handoff(args.get("handoff"))
            requested_type = str(args.get("grasp_type") or "auto").strip().lower()
            try:
                if requested_type not in GRASP_TYPES:
                    raise ValueError(f"grasp_type must be one of {', '.join(GRASP_TYPES)}, got {requested_type!r}")
                result = describe_grasp_options(
                    args.get("side"),
                    handoff=handoff,
                    object_width_m=args.get("object_width_m"),
                    force_level=args.get("force_level", "medium"),
                )
            except ValueError as exc:
                return {"state": "error", "error": str(exc)}
            if requested_type not in ("auto", ""):
                result["selected_option"] = next(
                    option for option in result["options"] if option["grasp_type"] == requested_type
                )
            return {
                **result,
                "state": "ok",
                "mode": "plan_grasp",
            }

        if action == "prepare_grasp":
            if not self._started:
                self.start()
            handoff = _parse_handoff(args.get("handoff"))
            raw_rationale = args.get("rationale")
            if raw_rationale is not None and not isinstance(raw_rationale, str):
                return {"state": "error", "error": "rationale must be a string"}
            rationale = (raw_rationale or "").strip()
            if len(rationale) > 2000:
                return {"state": "error", "error": "rationale is too long (max 2000 characters)"}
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
            if self.is_holding(side):
                return {
                    "state": "error",
                    "code": "grasp_holding",
                    "error": (
                        f"当前 {self.held_sides()} 正在持物，prepare_grasp 会张开手指；"
                        "请先显式 release，再为下一次抓取预塑形"
                    ),
                }
            result = self._send_angles(side, plan["preshape_angles"])
            if "error" in result:
                return result
            plan_id = f"plan_{uuid.uuid4().hex[:12]}"
            committed = {
                **plan,
                "plan_id": plan_id,
                "requested_grasp_type": str(args.get("grasp_type") or "auto").strip().lower(),
                "rationale": rationale,
                "handoff_binding": _handoff_binding(handoff),
            }
            sides = ["left", "right"] if side == "both" else [side]
            with self._state_lock:
                for s in sides:
                    self._last_grasp_plan[s] = committed
                    self._committed_grasps[s] = committed
                    self._last_grasp_feedback.pop(s, None)
            return {
                **result,
                "mode": "prepare_grasp",
                "plan_id": plan_id,
                "prepared": True,
                "grasp_type": plan["grasp_type"],
                "force_level": plan["force_level"],
                "rationale": rationale,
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
            requested_type = str(args.get("grasp_type") or "auto").strip().lower()
            try:
                side = normalize_side(args.get("side"), handoff=handoff)
                if requested_type not in GRASP_TYPES:
                    raise ValueError(f"grasp_type must be one of {', '.join(GRASP_TYPES)}, got {requested_type!r}")
            except ValueError as exc:
                return {"state": "error", "error": str(exc)}
            sides = ["left", "right"] if side == "both" else [side]
            committed, mismatch = self._committed_plan_for(sides)
            if mismatch:
                return {"state": "error", "code": "grasp_plan_mismatch", "error": mismatch}
            if committed is not None:
                binding_problem = _handoff_binding_conflict(
                    committed.get("handoff_binding"), _handoff_binding(handoff)
                )
                if binding_problem:
                    return {
                        "state": "error",
                        "code": "grasp_plan_mismatch",
                        "error": (
                            f"本次 handoff 与已提交的抓握方案（plan_id={committed['plan_id']}）不匹配："
                            f"{binding_problem}；请重新 prepare_grasp"
                        ),
                    }
                if args.get("object_width_m") is not None:
                    try:
                        requested_width = infer_object_width_m(object_width_m=args["object_width_m"])
                    except ValueError as exc:
                        return {"state": "error", "error": str(exc)}
                    committed_width = committed.get("object_width_m")
                    if committed_width is None or abs(float(requested_width) - float(committed_width)) > 0.002:
                        return {
                            "state": "error",
                            "code": "grasp_plan_mismatch",
                            "error": (
                                f"本次 object_width_m={requested_width:.4f} 与已提交方案 "
                                f"{committed_width!r} 不一致；请重新 prepare_grasp"
                            ),
                        }
                if requested_type not in ("auto", committed["grasp_type"]):
                    return {
                        "state": "error",
                        "code": "grasp_plan_mismatch",
                        "error": (
                            f"已预塑形/提交的手型是 {committed['grasp_type']}（plan_id={committed['plan_id']}），"
                            f"但本次 grasp 请求 {requested_type}；请先重新 prepare_grasp，不能直接改变手型闭合"
                        ),
                    }
                explicit_force = args.get("force_level")
                if explicit_force is not None:
                    req_force = str(explicit_force).strip().lower()
                    if req_force not in FORCE_LEVELS:
                        return {
                            "state": "error",
                            "error": f"force_level must be one of {', '.join(FORCE_LEVELS)}, got {explicit_force!r}",
                        }
                    if req_force != committed["force_level"]:
                        return {
                            "state": "error",
                            "code": "grasp_plan_mismatch",
                            "error": (
                                f"已提交方案的力度档位是 {committed['force_level']}，本次请求 {req_force}；"
                                "请重新 prepare_grasp"
                            ),
                        }
                plan = committed
            else:
                try:
                    plan = plan_grasp_alignment(
                        side,
                        grasp_type=requested_type,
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

            target_angles = plan["grasp_angles"]
            staged = False
            baseline_efforts_by_side: dict[str, list[float] | None] = {}
            for s in sides:
                fb = self._fresh_feedback(s)
                baseline_efforts_by_side[s] = fb["efforts"] if fb else None
                if needs_staged_thumb_opposition(
                    target_angles, fb["positions"] if fb else None
                ):
                    pre = list(plan["preshape_angles"])
                    pre[5] = target_angles[5]
                    stage_res = self._send_angles(s, pre)
                    if "error" in stage_res:
                        return stage_res
                    staged = True
            if staged and self._stage_delay_s > 0.0:
                time.sleep(self._stage_delay_s)

            result = self._send_angles(side, target_angles)
            if "error" in result:
                return result

            # Keep total blocking duration (stage_delay_s + wait_s) strictly below 3 s x-completion budget.
            max_wait_s = max(0.0, 2.5 - (self._stage_delay_s if staged else 0.0))
            wait_s = max(0.0, min(max_wait_s, wait_s))
            if wait_s > 0.0:
                time.sleep(wait_s)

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
            agg_held, agg_detected, agg_status, agg_feedback = self._aggregate_feedback(sides, feedback_by_side)
            hand_locked, held_sides = self._update_holding_latches(sides, feedback_by_side)
            with self._state_lock:
                for s in sides:
                    self._last_grasp_feedback[s] = {
                        "plan_id": plan.get("plan_id"),
                        "grasp_type": plan["grasp_type"],
                        "target_angles": list(target_angles),
                        "baseline_efforts": baseline_efforts_by_side.get(s),
                        "grasped_at_mono": time.monotonic(),
                    }
            outcome = _grasp_outcome(agg_status)
            return {
                **result,
                "mode": action,
                "plan_id": plan.get("plan_id"),
                "prepared": plan.get("plan_id") is not None,
                "grasp_type": plan["grasp_type"],
                "force_level": plan["force_level"],
                "staged_thumb_opposition": staged,
                "held": agg_held,
                "confirmed_held": agg_held is True,
                "hand_locked": hand_locked,
                "held_sides": held_sides,
                "object_detected": agg_detected,
                "grasp_status": agg_status,
                "outcome": outcome,
                "feedback": agg_feedback,
                "warnings": plan["warnings"],
            }

        if action == "check_grasp":
            handoff = _parse_handoff(args.get("handoff"))
            try:
                side = normalize_side(args.get("side"), handoff=handoff)
            except ValueError as exc:
                return {"state": "error", "error": str(exc)}
            sides = ["left", "right"] if side == "both" else [side]
            with self._state_lock:
                records = {s: dict(self._last_grasp_feedback[s]) if s in self._last_grasp_feedback else None for s in sides}
            if any(rec is None for rec in records.values()):
                missing = [s for s, rec in records.items() if rec is None]
                return {
                    "state": "error",
                    "code": "no_grasp_plan",
                    "error": f"所选侧 {missing} 尚无已执行的抓握可供复查，请先完成 prepare_grasp → grasp",
                }
            feedback_by_side = {}
            for s in sides:
                rec = records[s]
                fb = self._fresh_feedback(s)
                feedback_by_side[s] = evaluate_grasp_feedback(
                    rec["target_angles"],
                    fb["positions"] if fb else None,
                    grasp_type=rec["grasp_type"],
                    measured_efforts=fb["efforts"] if fb else None,
                    baseline_efforts=rec["baseline_efforts"],
                )
            agg_held, agg_detected, agg_status, agg_feedback = self._aggregate_feedback(sides, feedback_by_side)
            hand_locked, held_sides = self._update_holding_latches(sides, feedback_by_side)
            plan_ids = {rec["plan_id"] for rec in records.values()}
            return {
                "state": "ok",
                "mode": "check_grasp",
                "side": side,
                "plan_id": next(iter(plan_ids)) if len(plan_ids) == 1 else sorted(str(p) for p in plan_ids),
                "grasp_type": records[sides[0]]["grasp_type"],
                "held": agg_held,
                "confirmed_held": agg_held is True,
                "hand_locked": hand_locked,
                "held_sides": held_sides,
                "object_detected": agg_detected,
                "grasp_status": agg_status,
                "outcome": _grasp_outcome(agg_status),
                "feedback": agg_feedback,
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
                    self._committed_grasps.pop(s, None)
                    self._last_grasp_plan.pop(s, None)
                    self._last_grasp_feedback.pop(s, None)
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
            self._ensure_core_bridge(in_topic)
            return {
                "state": "ready",
                "eef_profile": self._eef_profile(),
                "held_sides": self.held_sides(),
                "committed_grasps": self.committed_grasps(),
                "topic_out": [{"topic": self._state_topic, "format": "state/grasp"}],
                "grasp_input": self._cmd_input_topic,
            }

        if action == "info":
            return {
                "state": "ready",
                "eef_profile": self._eef_profile(),
                "held_sides": self.held_sides(),
                "committed_grasps": self.committed_grasps(),
                "topic_out": [{"topic": self._state_topic, "format": "state/grasp"}],
                "grasp_input": self._cmd_input_topic,
            }

        if action == "stop":
            self.stop()
            return {"state": "idle"}

        return {"state": "error", "error": f"unknown action: {action}"}
