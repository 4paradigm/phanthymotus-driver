"""UniX AI Panther ``eef_grasp`` card: OmniPicker width/force grasp state machine.

Declares ``motus.eef_profile/1`` for ActuCore ``armnavi``/``ik`` and exposes:
``plan_grasp`` -> ``prepare_grasp`` -> ``grasp``/``hold`` -> ``check_grasp``
-> ``release``. It owns only ``hand_l``/``hand_r`` and bridges optional
``control/grasp`` / ``state/grasp`` (``motus.grasp/1``) messages.
"""

from __future__ import annotations

import json
import math
import multiprocessing as mp
import os
import queue
import threading
import time
import uuid
from typing import Any

from base_servo import _receive
from gripper_model import WidthCurve, clamp_negative, judge_holding, settled

EEF_PROFILE_SCHEMA = "motus.eef_profile/1"
GRASP_PLAN_SCHEMA = "motus.grasp_plan/1"
GRASP_SCHEMA = "motus.grasp/1"

GRASP_ACTIONS = (
    "plan_grasp",
    "prepare_grasp",
    "grasp",
    "hold",
    "release",
    "check_grasp",
    "info",
    "start",
    "stop",
)
FORCE_LEVELS = ("gentle", "medium", "firm")
DEFAULT_FORCE_LEVEL = "medium"
DEFAULT_SQUEEZE_MM = {"gentle": 3.0, "medium": 5.0, "firm": 8.0}
BRIDGE_OPS = ("prepare_grasp", "grasp", "hold", "release")
BRIDGE_ARG_KEYS = (
    "side", "force_level", "object_width_m", "handoff", "wait_s",
    "rationale", "open_margin_mm", "grasp_type",
)
MAX_REQUEST_ACKS = 64


class GraspPlanMismatch(ValueError):
    """A grasp request conflicts with the physically committed plan."""

# ── Calibrated Panther geometry ─────────────────────────────────────────────
# Panther's ik infers tip_link = link_lf / link_rf (fixed child of the
# *_connector).  The measured fingertip midpoint relative to right_connector is
# [-0.004, -0.007, -0.188] m; the calibrated finger length is 98 mm.
_FINGER_TIP_RIGHT = (0.00219, -0.007, -0.15778)
_FINGER_TIP_LEFT = (0.00219, 0.007, -0.15778)
# TCP frame in tip_link: +Z_tcp points toward the fingertips; +Y_tcp is the
# vertical finger-width axis (upright for side approaches); +X_tcp is the
# horizontal closing axis.  Quaternion xyzw from the URDF connector->link_f
# fixed rotation composed with the TCP mapping.
_TCP_QUAT = (0.70701101, 0.70701101, 0.01163775, 0.01163775)
# Columns of the TCP rotation expressed in tip_link coordinates.
_TCP_R = (
    (0.0, 0.999458, 0.032912),
    (1.0, 0.0, 0.0),
    (0.0, 0.032912, -0.999458),
)

# Force-level guidance offered by read-only `plan_grasp`.
_FORCE_GUIDE = {
    "gentle": {
        "display_name": "轻夹（gentle）",
        "summary": "比目标宽度窄约 3 mm 闭合，接触后尽早停住，适合薄壁、易碎、软质物体。",
        "best_for": ["纸杯、薄塑料盒、空瓶、易变形包装"],
        "cautions": ["接触面积小或表面很滑时可能夹不稳，需要抬升后 check_grasp 复查"],
    },
    "medium": {
        "display_name": "标准夹取（medium）",
        "summary": "比目标宽度窄约 5 mm 闭合，默认档位，适合常规瓶罐盒。",
        "best_for": ["常见 20–90 mm 宽度的瓶、杯、盒、块状物"],
        "cautions": ["先确认目标宽度来自 handoff.target_extent_m 或实测"],
    },
    "firm": {
        "display_name": "紧夹（firm）",
        "summary": "比目标宽度窄约 8 mm 闭合，闭合余量最大，适合较重或表面硬的物体。",
        "best_for": ["较重、较硬、不易碎的物体"],
        "cautions": ["OmniPicker 没有独立力控；过窄/易碎物体会被夹变形，先用 gentle/medium"],
    },
}

# Legacy grasp_type values sent by armnavi pick. Parallel gripper ignores shape.
_LEGACY_GRASP_TYPES = ("auto", "power", "pinch", "wide", "support")


def _clamp(value: float, lo: float, hi: float) -> float:
    return min(hi, max(lo, value))


def _finite(value: Any, name: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"{name} must be a number, got {value!r}")
    out = float(value)
    if not math.isfinite(out):
        raise ValueError(f"{name} must be finite, got {value!r}")
    return out


def _bounded(raw, name: str, lo: float, hi: float) -> float:
    value = _finite(raw, name)
    if not lo <= value <= hi:
        raise ValueError(f"{name} must be in [{lo}, {hi}], got {value!r}")
    return value


def _tcp_offset(side: str, pocket_depth_m: float) -> list[float]:
    """TCP centre ``pocket_depth_m`` behind the fingertip midpoint in tip_link."""
    tip = _FINGER_TIP_RIGHT if side == "right" else _FINGER_TIP_LEFT
    # R @ [0, 0, -d] = [-d * R[0][2], -d * R[1][2], -d * R[2][2]]
    dx = -pocket_depth_m * _TCP_R[0][2]
    dy = -pocket_depth_m * _TCP_R[1][2]
    dz = -pocket_depth_m * _TCP_R[2][2]
    return [
        round(tip[0] + dx, 6),
        round(tip[1] + dy, 6),
        round(tip[2] + dz, 6),
        *_TCP_QUAT,
    ]


def tcp_offset(side: str, pocket_depth_m: float) -> list[float]:
    """Public alias for the fixed tip-link -> OmniPicker TCP transform."""
    return _tcp_offset(side, pocket_depth_m)


def build_eef_profile(
    *,
    approach_mode: str = "side",
    standoff_m: float = 0.12,
    insert_depth_m: float = 0.12,
    retreat_m: float = 0.14,
    pocket_depth_m: float = 0.03,
    envelope_radius_m: float = 0.06,
    finger_length_m: float = 0.098,
) -> dict[str, Any]:
    """Build Panther's ``motus.eef_profile/1`` declaration for OmniPicker."""
    return {
        "schema": EEF_PROFILE_SCHEMA,
        "name": "panther_omnipicker",
        "tcp_offset": _tcp_offset("right", pocket_depth_m),
        "approach_mode": str(approach_mode),
        "approach_tilt_rad": 0.0,
        "standoff_m": float(standoff_m),
        "insert_depth_m": float(insert_depth_m),
        "retreat_m": float(retreat_m),
        "envelope_radius_m": float(envelope_radius_m),
        "finger_length_m": float(finger_length_m),
        "orientation_mode": "full_6d",
        # Pocket depth is an estimate pending armnavi validation on the robot.
        "source": "estimated",
        "arms": {
            "arm_l": {
                "name": "panther_omnipicker_left",
                "tcp_offset": _tcp_offset("left", pocket_depth_m),
            },
            "arm_r": {
                "name": "panther_omnipicker_right",
                "tcp_offset": _tcp_offset("right", pocket_depth_m),
            },
        },
    }


def normalize_side(side: str | None, *, handoff: dict | None = None) -> str:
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
    if not prepared or not current:
        return ""
    for key in ("target", "frame", "profile", "arm"):
        if key in prepared and key in current and prepared[key] != current[key]:
            return f"{key} changed from {prepared[key]!r} to {current[key]!r}"
    for key in ("target_position_base", "tcp_pose_base"):
        if key in prepared and key in current:
            old, new = prepared[key], current[key]
            if len(old) != len(new) or any(abs(a - b) > 0.005 for a, b in zip(old, new)):
                return f"{key} changed by more than 5 mm"
    if "target_extent_m" in prepared and "target_extent_m" in current:
        old, new = prepared["target_extent_m"], current["target_extent_m"]
        if len(old) != len(new) or any(abs(a - b) > 0.002 for a, b in zip(old, new)):
            return "target_extent_m changed by more than 2 mm"
    return ""


def infer_object_width_m(*, object_width_m: float | None = None, handoff: dict | None = None) -> float | None:
    if object_width_m is not None:
        width = _finite(object_width_m, "object_width_m")
        if width <= 0.0:
            raise ValueError(f"object_width_m must be positive, got {object_width_m!r}")
        return width
    if isinstance(handoff, dict):
        extent = handoff.get("target_extent_m")
        if isinstance(extent, (list, tuple)) and len(extent) >= 1:
            try:
                vals = [float(v) for v in extent[:2]]
            except (TypeError, ValueError):
                return None
            if all(math.isfinite(v) and v > 0.0 for v in vals):
                return vals[0]
    return None


def normalize_force_level(force_level: str | None) -> str:
    value = str(force_level or DEFAULT_FORCE_LEVEL).strip().lower()
    if value == "auto":
        return DEFAULT_FORCE_LEVEL
    if value not in FORCE_LEVELS:
        raise ValueError(f"force_level must be one of auto, {', '.join(FORCE_LEVELS)}, got {force_level!r}")
    return value


def plan_parallel_grasp(
    side: str,
    *,
    curve: WidthCurve,
    squeeze_by_level: dict[str, float],
    profile: dict[str, Any],
    handoff: dict | None = None,
    object_width_m: float | None = None,
    force_level: str = DEFAULT_FORCE_LEVEL,
    open_margin_mm: float = 35.0,
    minimum_clearance_mm: float = 5.0,
) -> dict[str, Any]:
    """Compute width/force plan for one OmniPicker gripper (pure, no hardware)."""
    resolved_side = normalize_side(side, handoff=handoff)
    if resolved_side == "both":
        raise ValueError("parallel gripper planning needs one side; use left or right")
    width_m = infer_object_width_m(object_width_m=object_width_m, handoff=handoff)
    if width_m is None:
        raise ValueError(
            "object width is required: pass object_width_m or a handoff with target_extent_m"
        )
    width_mm = width_m * 1000.0
    forced = normalize_force_level(force_level)
    squeeze_mm = float(squeeze_by_level[forced])
    max_width = float(curve.max_width)
    min_width = max(float(curve.min_width), 0.0)

    if width_mm > max_width:
        raise ValueError(
            f"object width {width_mm:.1f} mm exceeds the {resolved_side} OmniPicker full-open "
            f"width {max_width:.1f} mm"
        )
    open_margin = _finite(open_margin_mm, "open_margin_mm")
    if not 0.0 <= open_margin <= 80.0:
        raise ValueError("open_margin_mm must be in [0, 80]")
    clearance = max(0.0, _finite(minimum_clearance_mm, "minimum_clearance_mm"))
    preshape_mm = min(max_width, width_mm + open_margin)
    if preshape_mm - width_mm < clearance:
        raise ValueError(
            f"object width {width_mm:.1f} mm leaves only {preshape_mm - width_mm:.1f} mm of "
            f"pre-open clearance (need >= {clearance:.1f} mm) on the {resolved_side} gripper"
        )
    grasp_mm = max(min_width, width_mm - squeeze_mm)
    warnings = []
    if preshape_mm < width_mm + open_margin:
        warnings.append(
            f"pre-open width clamped to maximum {max_width:.1f} mm "
            f"({preshape_mm - width_mm:.1f} mm wider than the object)"
        )
    if grasp_mm <= 0.0:
        warnings.append(
            f"squeeze {squeeze_mm:.1f} mm is at/beyond the object width; "
            "closure target is the gripper minimum"
        )
    grasp_position = curve.position(grasp_mm)
    preshape_position = curve.position(preshape_mm)
    arm_name = "arm_l" if resolved_side == "left" else "arm_r"
    return {
        "side": resolved_side,
        "arm": arm_name,
        "force_level": forced,
        "squeeze_mm": round(squeeze_mm, 3),
        "object_width_m": round(width_m, 4),
        "object_width_mm": round(width_mm, 2),
        "max_width_mm": round(max_width, 2),
        "preshape_width_mm": round(preshape_mm, 2),
        "grasp_width_mm": round(grasp_mm, 2),
        "open_margin_mm": round(preshape_mm - width_mm, 2),
        "preshape_position": round(preshape_position, 5),
        "grasp_position": round(grasp_position, 5),
        "grasp_type": "parallel",
        "align_and_insert": {
            "arm": arm_name,
            "insert_depth_m": round(float(profile["insert_depth_m"]), 4),
            "offset_tcp": [0.0, 0.0, 0.0],
            "rot_tcp": [0.0, 0.0, 0.0],
        },
        "warnings": warnings,
    }


def describe_parallel_options(
    side: str,
    *,
    curve: WidthCurve,
    squeeze_by_level: dict[str, float],
    profile: dict[str, Any],
    handoff: dict | None = None,
    object_width_m: float | None = None,
    force_level: str = "auto",
    open_margin_mm: float = 35.0,
    minimum_clearance_mm: float = 5.0,
) -> dict[str, Any]:
    """Read-only options for an LLM to choose a force/squeeze level."""
    resolved_side = normalize_side(side, handoff=handoff)
    if resolved_side == "both":
        raise ValueError("plan_grasp needs one side (left or right); auto uses handoff.arm")
    width_m = infer_object_width_m(object_width_m=object_width_m, handoff=handoff)
    if width_m is None:
        raise ValueError(
            "object width is required: pass object_width_m or a handoff with target_extent_m"
        )
    requested = str(force_level or "auto").strip().lower()
    if requested not in ("auto", *FORCE_LEVELS):
        raise ValueError(f"force_level must be one of auto, {', '.join(FORCE_LEVELS)}, got {force_level!r}")
    auto_selected = DEFAULT_FORCE_LEVEL
    options = []
    for level in FORCE_LEVELS:
        plan = plan_parallel_grasp(
            resolved_side,
            curve=curve,
            squeeze_by_level=squeeze_by_level,
            profile=profile,
            handoff=handoff,
            object_width_m=object_width_m,
            force_level=level,
            open_margin_mm=open_margin_mm,
            minimum_clearance_mm=minimum_clearance_mm,
        )
        guide = _FORCE_GUIDE[level]
        options.append(
            {
                "force_level": level,
                "display_name": guide["display_name"],
                "summary": guide["summary"],
                "best_for": list(guide["best_for"]),
                "cautions": list(guide["cautions"]),
                "auto_selected": level == auto_selected,
                "squeeze_mm": plan["squeeze_mm"],
                "preshape_width_mm": plan["preshape_width_mm"],
                "grasp_width_mm": plan["grasp_width_mm"],
                "preshape_position": plan["preshape_position"],
                "grasp_position": plan["grasp_position"],
                "align_and_insert": dict(plan["align_and_insert"]),
                "warnings": list(plan["warnings"]),
            }
        )
    return {
        "schema": GRASP_PLAN_SCHEMA,
        "side": resolved_side,
        "arm": "arm_l" if resolved_side == "left" else "arm_r",
        "grasp_type": "parallel",
        "object_width_m": round(width_m, 4),
        "object_width_mm": round(width_m * 1000.0, 2),
        "max_width_mm": round(float(curve.max_width), 2),
        "force_levels": list(FORCE_LEVELS),
        "auto_selected": auto_selected,
        "auto_selected_force_level": auto_selected,
        "options": options,
        "requested_force_level": requested,
        "hardware_command_sent": False,
    }


def evaluate_grasp_feedback(
    commanded_position: float,
    stopped_position: float | None,
    effort: float | None,
    *,
    curve: WidthCurve,
    steady: bool = True,
    threshold: float = 0.012,
    contact_effort: float = 0.12,
    effort_position_limit: float = 0.90,
) -> dict[str, Any]:
    """Classify an OmniPicker grasp from settled finger position feedback.

    The development robot's OmniPicker reports the same effort limit when it
    closes empty and when it holds a rigid object.  Effort is therefore kept as
    an informational field only and never turns a closed-empty result into a
    confirmed grasp.  This is a position-only judgement, not a force sensor.
    """
    del contact_effort, effort_position_limit
    informational_effort = effort if isinstance(effort, (int, float)) and not isinstance(effort, bool) else None
    confidence = "medium (finger position only; effort is informational)"
    if stopped_position is None:
        return {
            "feedback_available": False,
            "held": None,
            "object_detected": None,
            "status": "no_feedback",
            "method": None,
            "confidence": "none",
            "effort_used_for_judgement": False,
            "limitations": "OmniPicker effort is not discriminative; position feedback is required",
            "commanded_position": round(float(commanded_position), 5),
            "commanded_width_mm": round(curve.width(commanded_position), 1),
            "stopped_position": None,
            "stopped_width_mm": None,
            "effort": informational_effort,
        }
    if not steady:
        return {
            "feedback_available": True,
            "held": None,
            "object_detected": None,
            "status": "uncertain",
            "method": None,
            "confidence": "none",
            "effort_used_for_judgement": False,
            "limitations": "finger position has not settled",
            "commanded_position": round(float(commanded_position), 5),
            "commanded_width_mm": round(curve.width(commanded_position), 1),
            "stopped_position": round(float(stopped_position), 5),
            "stopped_width_mm": round(curve.width(stopped_position), 1),
            "effort": informational_effort,
        }
    by_position = judge_holding(commanded_position, stopped_position, curve.closed_position, threshold)
    if by_position is True:
        held, status, method = True, "held", "finger_stop_position"
    elif by_position is False:
        held, status, method = False, "closed_empty", None
    else:
        held, status, method = None, "uncertain", None
    return {
        "feedback_available": True,
        "held": held,
        "object_detected": held,
        "status": status,
        "confidence": confidence if held is not None else "none",
        "effort_used_for_judgement": False,
        "limitations": "OmniPicker effort is not discriminative; effort is informational only",
        "commanded_position": round(float(commanded_position), 5),
        "commanded_width_mm": round(curve.width(commanded_position), 1),
        "stopped_position": round(float(stopped_position), 5),
        "stopped_width_mm": round(curve.width(stopped_position), 1),
        "effort": informational_effort,
        "method": method,
    }


def _outcome(status: str) -> str:
    if status == "held":
        return "held"
    if status == "closed_empty":
        return "empty"
    if status == "no_feedback":
        return "no_feedback"
    return "uncertain"


class PantherEefGraspPlugin:
    """Panther OmniPicker ``eef_grasp`` actuator card."""

    PREFIX = "eef_grasp"
    STATE_CARD = "eef_grasp_state"

    def __init__(self, device, config=None, namespace="", command_executor=None):
        self.device = device
        self._cfg = dict(config or {})
        self._ns = str(namespace or "").strip("/")
        self._command_executor = command_executor
        self._state_topic = (
            f"/{self._ns}/panther/eef_grasp/state"
            if self._ns
            else "/panther/eef_grasp/state"
        )
        self._io_lock = threading.RLock()
        self._state_lock = threading.RLock()

        dry_run = self._cfg.get("dry_run", True)
        if type(dry_run) is not bool:
            raise ValueError("eef_grasp.dry_run must be boolean")
        self._dry_run = dry_run

        def opt_float(key, default, lo, hi):
            raw = self._cfg.get(key, default)
            value = _finite(raw if not isinstance(raw, bool) else default, f"eef_grasp.{key}")
            if not lo <= value <= hi:
                raise ValueError(f"eef_grasp.{key} must be in [{lo}, {hi}], got {value!r}")
            return value

        self._approach_mode = str(self._cfg.get("approach_mode") or "side").strip().lower()
        if self._approach_mode not in ("side", "top_down", "front", "lateral", "direct", "custom"):
            raise ValueError(f"eef_grasp.approach_mode unsupported: {self._approach_mode!r}")
        self._standoff_m = opt_float("standoff_m", 0.12, 0.0, 0.5)
        self._insert_depth_m = opt_float("insert_depth_m", 0.12, 0.0, 0.5)
        self._retreat_m = opt_float("retreat_m", 0.14, 0.0, 0.5)
        self._pocket_depth_m = opt_float("pocket_depth_m", 0.03, 0.0, 0.095)
        self._envelope_radius_m = opt_float("envelope_radius_m", 0.06, 0.0, 0.2)
        self._finger_length_m = opt_float("finger_length_m", 0.098, 0.0, 0.2)
        self._open_margin_mm = opt_float("open_margin_mm", 35.0, 0.0, 80.0)
        self._minimum_clearance_mm = opt_float("minimum_clearance_mm", 5.0, 0.0, 50.0)
        self._settle_timeout_s = opt_float("settle_timeout_s", 2.0, 0.0, 5.0)
        self._preshape_timeout_s = opt_float("preshape_timeout_s", 1.5, 0.0, 5.0)
        self._settle_position_tolerance = opt_float("settle_position_tolerance", 0.02, 0.001, 0.2)
        self._holding_threshold = opt_float("holding_threshold", 0.012, 0.0, 0.2)
        self._contact_effort = opt_float("contact_effort", 0.12, 0.0, 1.0)
        self._effort_position_limit = opt_float("effort_position_limit", 0.90, 0.0, 1.0)
        self._feedback_max_age_s = opt_float("feedback_max_age_s", 0.5, 0.01, 5.0)
        self._poll_interval_s = opt_float("poll_interval_s", 0.05, 0.0, 0.5)
        self._check_settle_s = opt_float("check_settle_s", 1.0, 0.0, 2.0)
        self._open_position = opt_float("open_position", 0.0, 0.0, 1.0)

        raw_levels = self._cfg.get("force_levels") or {}
        if not isinstance(raw_levels, dict):
            raise ValueError("eef_grasp.force_levels must be a mapping")
        self._squeeze_by_level = {}
        for level in FORCE_LEVELS:
            raw = raw_levels.get(level, DEFAULT_SQUEEZE_MM[level])
            if isinstance(raw, dict):
                raw = raw.get("squeeze_mm", DEFAULT_SQUEEZE_MM[level])
            squeeze = _bounded(raw, f"eef_grasp.force_levels.{level}.squeeze_mm", 0.0, 15.0)
            self._squeeze_by_level[level] = squeeze
        self._calibrations = dict(self._cfg.get("width_calibration") or {})
        self._curves: dict[str, WidthCurve] = {}

        self._committed_grasps: dict[str, dict] = {}
        self._last_grasp_feedback: dict[str, dict] = {}
        self._holding_sides: set[str] = set()
        self._inflight_sides: set[str] = set()
        self._request_acks: dict[str, dict | None] = {}
        self._cmd_input_topic = ""
        self._bridge_inbox = None
        self._bridge_closing = None
        self._bridge_process = None
        self._bridge_worker = None
        self._bridge_stop = threading.Event()

    # ── geometry / config helpers ────────────────────────────────────────────

    def _eef_profile(self) -> dict:
        return build_eef_profile(
            approach_mode=self._approach_mode,
            standoff_m=self._standoff_m,
            insert_depth_m=self._insert_depth_m,
            retreat_m=self._retreat_m,
            pocket_depth_m=self._pocket_depth_m,
            envelope_radius_m=self._envelope_radius_m,
            finger_length_m=self._finger_length_m,
        )

    def _curve(self, side: str) -> WidthCurve:
        if side not in ("left", "right"):
            raise ValueError("side must be left or right")
        if side in self._curves:
            return self._curves[side]
        raw = self._calibrations.get(side)
        if raw is None:
            gripper_cfg = (getattr(self.device, "_cfg", {}) or {}).get("plugins", {}).get("gripper", {})
            raw = (gripper_cfg.get("width_calibration") or {}).get(side)
        if raw is None:
            raise ValueError(
                f"the {side} gripper has no width_calibration; measure it and add "
                "plugins.eef_grasp.width_calibration." + side + " (or plugins.gripper.width_calibration)"
            )
        curve = WidthCurve(raw)
        self._curves[side] = curve
        return curve

    def _plan_for(self, side, *, handoff=None, object_width_m=None, force_level="auto", open_margin_mm=None):
        resolved = normalize_side(side, handoff=handoff)
        if resolved == "both":
            raise ValueError("eef_grasp parallel gripper needs one side; use left or right")
        curve = self._curve(resolved)
        margin = self._open_margin_mm if open_margin_mm is None else _finite(open_margin_mm, "open_margin_mm")
        return plan_parallel_grasp(
            resolved,
            curve=curve,
            squeeze_by_level=self._squeeze_by_level,
            profile=self._eef_profile(),
            handoff=handoff,
            object_width_m=object_width_m,
            force_level=force_level,
            open_margin_mm=margin,
            minimum_clearance_mm=self._minimum_clearance_mm,
        )

    def _eef_signature(self, plan: dict) -> dict:
        # Keep only JSON-serialisable plan keys reused by info / committed summaries.
        return {
            "plan_id": plan.get("plan_id"),
            "force_level": plan.get("force_level"),
            "squeeze_mm": plan.get("squeeze_mm"),
            "object_width_m": plan.get("object_width_m"),
            "preshape_width_mm": plan.get("preshape_width_mm"),
            "grasp_width_mm": plan.get("grasp_width_mm"),
            "rationale": plan.get("rationale", ""),
        }

    # ── tool schema ──────────────────────────────────────────────────────────

    def get_tool(self) -> dict:
        return {
            "name": self.PREFIX,
            "type": "actuator",
            "multiInstance": False,
            "description": (
                "UniX AI Panther OmniPicker grasp actuator. plan_grasp lists force levels and "
                "resulting opening widths "
                "(read-only) -> prepare_grasp commits the chosen force level and pre-opens -> "
                "armnavi/ik align_and_insert -> grasp closes and confirms held -> check_grasp "
                "read-only recheck -> release. Declares motus.eef_profile/1 for armnavi/ik."
            ),
            "inputSchema": {
                "type": "object",
                "required": ["action"],
                "properties": {
                    "action": {"type": "string", "enum": list(GRASP_ACTIONS)},
                    "side": {
                        "type": "string",
                        "enum": ["auto", "left", "right"],
                        "default": "auto",
                        "description": "auto resolves handoff.arm, otherwise right; both arms are not supported by one parallel-gripper plan",
                    },
                    "force_level": {
                        "type": "string",
                        "enum": ["auto", "gentle", "medium", "firm"],
                        "default": "auto",
                        "description": "Squeeze depth level: gentle (~3 mm) | medium (~5 mm) | firm (~8 mm)",
                    },
                    "grasp_type": {
                        "type": "string",
                        "enum": list(_LEGACY_GRASP_TYPES),
                        "default": "auto",
                        "description": "Optional legacy armnavi field; ignored for the parallel OmniPicker",
                    },
                    "object_width_m": {
                        "type": "number",
                        "description": "Optional target width (m); defaults to handoff.target_extent_m[0]",
                    },
                    "handoff": {
                        "type": "object",
                        "description": "armnavi.approach handoff snapshot (target_extent_m, arm, target_position_base, ...)",
                    },
                    "open_margin_mm": {
                        "type": "number",
                        "description": "Optional pre-open margin over object width in mm (default 35)",
                    },
                    "wait_s": {
                        "type": "number",
                        "description": "Optional grasp feedback settle window override (s)",
                    },
                    "rationale": {
                        "type": "string",
                        "description": "Optional reason recorded with the committed force-level plan",
                    },
                },
                "x-is-dangerous": True,
                "x-resource": ["hand_l", "hand_r"],
                "x-action-params": {
                    "plan_grasp": {
                        "params": ["side", "force_level", "object_width_m", "handoff", "open_margin_mm"],
                        "readOnly": True,
                        "description": "Read-only: list force levels with squeeze depth, pre-open/grasp widths and alignment parameters",
                    },
                    "prepare_grasp": {
                        "params": ["side", "force_level", "object_width_m", "handoff", "rationale", "open_margin_mm"],
                        "description": "Commit the chosen force level, pre-open the gripper to preshape width, return plan_id and align_and_insert",
                    },
                    "grasp": {
                        "params": ["side", "force_level", "object_width_m", "handoff", "wait_s"],
                        "description": "Close to the planned grasp width, wait for finger feedback and report held/empty/uncertain",
                    },
                    "hold": {
                        "params": ["side", "force_level", "object_width_m", "handoff", "wait_s"],
                        "description": "Semantic alias of grasp: hold the object with the committed force level",
                    },
                    "release": {
                        "params": ["side", "handoff"],
                        "description": "Open the gripper and clear the holding latch/committed plan",
                    },
                    "check_grasp": {
                        "params": ["side", "handoff"],
                        "readOnly": True,
                        "description": "Read-only: recheck current grip against fresh position/effort feedback",
                    },
                    "info": {"params": [], "description": "Query state, force levels, holding latch and eef_profile"},
                },
            },
            "topic_in": [
                {
                    "format": "control/grasp",
                    "default_topic": "/actucore/armnavi/grasp_cmd",
                    "desc": "Optional armnavi motus.grasp/1 one-click pick/place commands",
                }
            ],
            "topic_out": [
                {
                    "topic": self._state_topic,
                    "format": "state/grasp",
                    "desc": "motus.grasp/1 results (confirmed_held/outcome/plan_id/align_and_insert) for armnavi",
                }
            ],
        }

    # ── lifecycle / bridge ───────────────────────────────────────────────────

    def start(self):
        pass

    def stop(self):
        self._stop_bridge()
        # Preserve `_holding_sides`: physically the fingers remain closed around
        # a held object until release is called.
        return {"state": "idle"}

    def _publish_grasp_state(self, payload: dict) -> None:
        bridge = getattr(self.device, "_bridge", None)
        if bridge is None:
            return
        try:
            bridge.publish(self.STATE_CARD, payload)
        except Exception as exc:
            print(f"[eef_grasp] WARNING: state/grasp publish failed ({exc})", flush=True)

    def _ensure_bridge_receiver(self, input_topic: str = ""):
        topic = str(input_topic or "").strip()
        if not topic or not topic.startswith("/"):
            return
        with self._io_lock:
            proc = self._bridge_process
            if proc is not None and proc.is_alive() and topic == self._cmd_input_topic:
                return
            self._stop_bridge()
            ctx = mp.get_context("spawn")
            inbox = ctx.Queue(maxsize=1)
            closing = ctx.Event()
            ready = ctx.Event()
            profile = "/opt/phanthy-motus/dds-local.xml"
            domain = int(os.environ.get("AGENT_CORE_ROS_DOMAIN_ID", "42"))
            process = ctx.Process(
                target=_receive,
                args=(topic, domain, profile, inbox, ready, closing),
                daemon=True,
                name="panther_eef_grasp_input",
            )
            process.start()
            if not ready.wait(8.0) or not process.is_alive():
                try:
                    closing.set()
                    process.join(timeout=2)
                    if process.is_alive():
                        process.terminate()
                    inbox.close()
                except Exception:
                    pass
                raise RuntimeError("control/grasp input receiver did not start")
            worker_stop = threading.Event()
            worker = threading.Thread(
                target=self._bridge_loop,
                args=(inbox, worker_stop),
                daemon=True,
                name="panther_eef_grasp_bridge",
            )
            self._bridge_inbox = inbox
            self._bridge_closing = closing
            self._bridge_process = process
            self._bridge_stop = worker_stop
            self._bridge_worker = worker
            self._cmd_input_topic = topic
            worker.start()

    def _stop_bridge(self):
        # Cancel any in-flight settle wait before taking the IO lock.  A
        # bridge command holds that lock while waiting for finger feedback, so
        # acquiring it first would make stop() wait for the full timeout.
        if self._bridge_stop is not None:
            self._bridge_stop.set()
        if self._bridge_closing is not None:
            try:
                self._bridge_closing.set()
            except Exception:
                pass
        with self._io_lock:
            closing, process, inbox = self._bridge_closing, self._bridge_process, self._bridge_inbox
            worker, worker_stop = self._bridge_worker, self._bridge_stop
            self._bridge_closing = self._bridge_process = self._bridge_inbox = None
            self._bridge_worker = None
            self._bridge_stop = None
            self._cmd_input_topic = ""
            if worker_stop is not None:
                worker_stop.set()
            if closing is not None:
                try:
                    closing.set()
                except Exception:
                    pass
        if worker is not None and worker is not threading.current_thread():
            worker.join(timeout=2)
        if process is not None:
            try:
                process.join(timeout=2)
                if process.is_alive():
                    process.terminate()
                    process.join(timeout=2)
            except Exception:
                pass
        if inbox is not None:
            try:
                inbox.close()
            except Exception:
                pass

    def _bridge_loop(self, inbox, worker_stop):
        while not worker_stop.is_set():
            try:
                item = inbox.get(timeout=0.1)
            except queue.Empty:
                continue
            except Exception:
                return
            if item is None:
                continue
            try:
                payload, _received = item
                self._handle_bridge_payload(payload)
            except Exception as exc:
                print(f"[eef_grasp] WARNING: bridge command failed: {exc}", flush=True)

    def _handle_bridge_payload(self, payload: dict) -> dict | None:
        if not isinstance(payload, dict) or payload.get("schema") != GRASP_SCHEMA:
            return None
        req_id = str(payload.get("req_id") or "").strip()
        op = str(payload.get("op") or "").strip()
        if not req_id or op not in BRIDGE_OPS or self._stale_bridge_payload(payload):
            return None
        with self._state_lock:
            if req_id in self._request_acks:
                cached = self._request_acks[req_id]
                if isinstance(cached, dict):
                    self._publish_grasp_state(cached)
                    return dict(cached)
                return None
            if len(self._request_acks) >= MAX_REQUEST_ACKS:
                for old_id in list(self._request_acks):
                    if len(self._request_acks) < MAX_REQUEST_ACKS:
                        break
                    if self._request_acks[old_id] is not None:
                        self._request_acks.pop(old_id, None)
            self._request_acks[req_id] = None
        cmd_args = {k: payload[k] for k in BRIDGE_ARG_KEYS if payload.get(k) is not None}
        res = self._execute_bridge_op(op, cmd_args)
        ack = self._build_bridge_ack(req_id, op, cmd_args, res)
        with self._state_lock:
            self._request_acks[req_id] = dict(ack)
        self._publish_grasp_state(ack)
        return ack

    @staticmethod
    def _stale_bridge_payload(payload: dict) -> bool:
        raw_stamp = payload.get("stamp_ms")
        if isinstance(raw_stamp, bool) or not isinstance(raw_stamp, (int, float)):
            return False
        delta_ms = int(time.time() * 1000) - int(raw_stamp)
        return 5_000 < delta_ms < 86_400_000

    def _execute_bridge_op(self, op: str, cmd_args: dict) -> dict:
        cancel_event = self._bridge_stop
        dispatch_args = dict(cmd_args)
        if cancel_event is not None:
            dispatch_args["_cancel_event"] = cancel_event
        with self._io_lock:
            try:
                if self._command_executor is not None:
                    res = self._command_executor(op, dispatch_args)
                else:
                    res = self.dispatch(op, dispatch_args)
            except Exception as exc:
                res = {"state": "error", "error": str(exc)}
        if not isinstance(res, dict):
            res = {"state": "error", "error": "grasp command returned no result"}
        return res

    @staticmethod
    def _build_bridge_ack(req_id: str, op: str, cmd_args: dict, res: dict) -> dict:
        is_err = res.get("state") == "error" or "error" in res
        return {
            "schema": GRASP_SCHEMA,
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
            "released": res.get("released"),
            "error": str(res.get("error") or "") if is_err else "",
            "stamp_ms": int(time.time() * 1000),
        }

    # ── gripper feedback / command ───────────────────────────────────────────

    def _fresh_feedback(self, side: str) -> dict | None:
        try:
            raw = self.device.gripper_sample(side, max_age_s=self._feedback_max_age_s)
        except Exception:
            return None
        if not isinstance(raw, dict) or not raw.get("fresh"):
            return None
        position = raw.get("position")
        if position is not None:
            if not isinstance(position, (int, float)) or isinstance(position, bool) or not math.isfinite(float(position)):
                position = None
            else:
                position, _ = clamp_negative(float(position))
                position = _clamp(float(position), 0.0, 1.0)
        effort = raw.get("effort")
        if effort is not None:
            try:
                effort = max(float(effort), 0.0)
            except (TypeError, ValueError):
                effort = None
        return {
            "position": position,
            "effort": effort,
            "received_mono": raw.get("received_mono"),
        }

    def _send_gripper(self, side: str, position: float) -> dict:
        position = _clamp(float(position), 0.0, 1.0)
        if self._dry_run:
            return {"state": "dry_run", "side": side, "position": round(position, 5)}
        self.device.eef_grasp_command(side, position)
        return {"state": "commanded", "side": side, "position": round(position, 5)}

    def _mark_inflight(self, side: str) -> None:
        with self._state_lock:
            self._inflight_sides.add(side)

    def _clear_inflight(self, side: str) -> None:
        with self._state_lock:
            self._inflight_sides.discard(side)

    def _settled_position_ready(
        self,
        position: float,
        *,
        target_position: float | None = None,
        baseline_position: float | None = None,
        require_target: bool = False,
        require_progress: bool = False,
    ) -> bool:
        """Decide whether a settled reading is evidence for the command result.

        Stationary pre-command feedback is not a result.  Free-space moves
        (pre-open / release) must be near their requested target.  A closing
        grasp may stop short of its target on an object, but only after the
        fingers have actually moved from the pre-command position toward the
        closure target.
        """
        tolerance = self._settle_position_tolerance
        near_target = (
            target_position is not None and abs(position - target_position) <= tolerance
        )
        if require_target:
            return near_target
        if require_progress:
            if target_position is None or baseline_position is None:
                return False
            travel = abs(target_position - baseline_position)
            if travel <= tolerance:
                return near_target
            direction = 1.0 if target_position > baseline_position else -1.0
            progress = (position - baseline_position) * direction
            return near_target or progress >= max(tolerance, 0.05 * travel)
        return True

    def _wait_settled(
        self,
        side: str,
        command_time: float,
        timeout_s: float,
        cancel_event=None,
        *,
        target_position: float | None = None,
        baseline_position: float | None = None,
        require_target: bool = False,
        require_progress: bool = False,
    ):
        """Wait for fresh post-command samples to settle; returns (position, steady, feedback)."""
        history: list[float] = []
        last_seen = None
        last_fb = None
        fb = None
        deadline = time.monotonic() + max(0.0, float(timeout_s))
        while True:
            if cancel_event is not None and cancel_event.is_set():
                position = history[-1] if history else (fb.get("position") if fb else None)
                return position, False, last_fb or fb
            fb = self._fresh_feedback(side)
            if fb is not None and fb.get("position") is not None:
                received = fb.get("received_mono")
                if (received is None or received >= command_time) and received != last_seen:
                    history.append(float(fb["position"]))
                    last_seen = received
                    last_fb = fb
            if settled(history) and self._settled_position_ready(
                history[-1],
                target_position=target_position,
                baseline_position=baseline_position,
                require_target=require_target,
                require_progress=require_progress,
            ):
                return history[-1], True, last_fb or fb
            if time.monotonic() >= deadline:
                position = history[-1] if history else (fb.get("position") if fb else None)
                return position, False, last_fb or fb
            if self._poll_interval_s > 0.0:
                if cancel_event is not None:
                    cancel_event.wait(self._poll_interval_s)
                else:
                    time.sleep(self._poll_interval_s)

    def _observe_settled(
        self,
        side: str,
        timeout_s: float,
        cancel_event=None,
        *,
        target_position: float | None = None,
        baseline_position: float | None = None,
        require_target: bool = False,
        require_progress: bool = False,
    ):
        """Observe fresh feedback for a short window without sending a command."""
        history: list[float] = []
        last_seen = None
        last_fb = None
        fb = None
        deadline = time.monotonic() + max(0.0, float(timeout_s))
        while True:
            if cancel_event is not None and cancel_event.is_set():
                position = history[-1] if history else (fb.get("position") if fb else None)
                return position, False, last_fb or fb
            fb = self._fresh_feedback(side)
            if fb is not None and fb.get("position") is not None:
                received = fb.get("received_mono")
                if received != last_seen:
                    history.append(float(fb["position"]))
                    last_seen = received
                    last_fb = fb
            if settled(history) and self._settled_position_ready(
                history[-1],
                target_position=target_position,
                baseline_position=baseline_position,
                require_target=require_target,
                require_progress=require_progress,
            ):
                return history[-1], True, last_fb or fb
            if time.monotonic() >= deadline:
                position = history[-1] if history else (fb.get("position") if fb else None)
                return position, False, last_fb or fb
            if self._poll_interval_s > 0.0:
                if cancel_event is not None:
                    cancel_event.wait(self._poll_interval_s)
                else:
                    time.sleep(self._poll_interval_s)

    def set_dry_run(self, dry_run: bool) -> None:
        """Switch the physical command gate only when no grasp state would hide.

        In particular, switching a physically held/uncertain gripper to dry-run
        and then issuing ``release`` would clear the latch without opening the
        fingers.  Refuse that transition; release explicitly first.
        """
        if type(dry_run) is not bool:
            raise ValueError("eef_grasp.dry_run must be boolean")
        with self._state_lock:
            if self._holding_sides:
                raise RuntimeError(
                    "cannot change eef_grasp.dry_run while a gripper is holding or uncertain; "
                    "release explicitly first"
                )
            if self._committed_grasps and dry_run:
                raise RuntimeError(
                    "cannot switch eef_grasp to dry_run with a committed grasp plan; release first"
                )
            self._dry_run = dry_run

    def _set_holding_latch(self, side: str, held: bool | None):
        with self._state_lock:
            if held is False:
                self._holding_sides.discard(side)
            else:
                # True or None (uncertain/no feedback) keeps the gripper protected.
                self._holding_sides.add(side)
            return bool(side in self._holding_sides), sorted(self._holding_sides)

    def is_holding(self, side: str = "both") -> bool:
        with self._state_lock:
            if side in ("both", "", None):
                return bool(self._holding_sides or self._inflight_sides)
            return side in self._holding_sides or side in self._inflight_sides

    def held_sides(self) -> list[str]:
        with self._state_lock:
            return sorted(self._holding_sides | self._inflight_sides)

    def committed_grasps(self) -> dict[str, dict]:
        with self._state_lock:
            plans = dict(self._committed_grasps)
        return {side: self._eef_signature(plan) for side, plan in sorted(plans.items())}

    # ── actions ──────────────────────────────────────────────────────────────

    def _parse_handoff(self, raw):
        if isinstance(raw, dict):
            return raw
        if isinstance(raw, str) and raw.strip().startswith("{"):
            try:
                parsed = json.loads(raw)
                if isinstance(parsed, dict):
                    return parsed
            except Exception:
                pass
        return None

    def _committed_plan_for(self, sides: list[str]) -> tuple[dict | None, str]:
        with self._state_lock:
            plans = [self._committed_grasps.get(s) for s in sides]
        if all(plan is None for plan in plans):
            return None, ""
        if any(plan is None for plan in plans):
            return None, "selected sides do not all have a committed grasp plan"
        ids = {plan.get("plan_id") for plan in plans}
        if len(ids) != 1:
            return None, "selected sides have different committed grasp plans"
        return dict(plans[0]), ""

    def _resolve_grasp_plan(self, side: str, handoff: dict | None, args: dict) -> dict:
        committed, mismatch = self._committed_plan_for([side])
        if mismatch:
            raise GraspPlanMismatch(mismatch)
        if committed is None:
            return self._plan_for(
                side,
                handoff=handoff,
                object_width_m=args.get("object_width_m"),
                force_level=args.get("force_level", "auto"),
                open_margin_mm=args.get("open_margin_mm"),
            )
        problem = _handoff_binding_conflict(committed.get("handoff_binding"), _handoff_binding(handoff))
        if problem:
            raise GraspPlanMismatch(
                f"handoff does not match committed plan {committed['plan_id']}: {problem}; "
                "call prepare_grasp again"
            )
        explicit_force = args.get("force_level")
        if explicit_force is not None and str(explicit_force).strip().lower() not in ("", "auto"):
            requested_force = normalize_force_level(explicit_force)
            if requested_force != committed["force_level"]:
                raise GraspPlanMismatch(
                    f"committed force_level is {committed['force_level']}, requested "
                    f"{requested_force}; call prepare_grasp again"
                )
        if args.get("object_width_m") is not None:
            requested_width = infer_object_width_m(object_width_m=args["object_width_m"])
            if abs(float(requested_width) - float(committed["object_width_m"])) > 0.002:
                raise GraspPlanMismatch(
                    f"object_width_m={requested_width:.4f} differs from committed plan "
                    f"{committed['object_width_m']:.4f}; call prepare_grasp again"
                )
        return committed

    def _validate_wait(self, args: dict) -> float:
        wait_s = self._settle_timeout_s
        if args.get("wait_s") is not None:
            if isinstance(args["wait_s"], bool):
                raise ValueError(f"wait_s must be a number, got {args.get('wait_s')!r}")
            wait_s = _finite(args["wait_s"], "wait_s")
            if wait_s < 0.0 or wait_s > 5.0:
                raise ValueError("wait_s must be in [0, 5]")
        return wait_s

    def dispatch(self, action: str, args: dict | None = None) -> dict:
        args = args or {}
        if action in ("prepare_grasp", "grasp", "hold", "release"):
            task = getattr(self.device, "_grasp_task", None)
            if (task is not None and task.is_active()
                    and args.get("_grasp_task_owner") is not task):
                return {
                    "state": "error",
                    "code": "grasp_task_active",
                    "error": (
                        "the local grasp task currently owns gripper control; finish or stop it "
                        "before calling eef_grasp directly"
                    ),
                }
        try:
            if action == "plan_grasp":
                return self._action_plan(args)
            if action == "prepare_grasp":
                return self._action_prepare(args)
            if action in ("grasp", "hold"):
                return self._action_grasp(action, args)
            if action == "check_grasp":
                return self._action_check(args)
            if action == "release":
                return self._action_release(args)
            if action == "start":
                return self._action_start(args)
            if action == "info":
                return self._info()
            if action == "stop":
                self.stop()
                return {"state": "idle"}
            return {"state": "error", "error": f"unknown action: {action}"}
        except Exception as exc:
            return {"state": "error", "error": f"{type(exc).__name__}: {exc}"}

    def _action_plan(self, args: dict) -> dict:
        legacy = str(args.get("grasp_type") or "auto").strip().lower()
        if legacy not in _LEGACY_GRASP_TYPES:
            return {"state": "error", "error": f"grasp_type must be one of {', '.join(_LEGACY_GRASP_TYPES)}"}
        handoff = self._parse_handoff(args.get("handoff"))
        side = normalize_side(args.get("side"), handoff=handoff)
        curve = self._curve(side)
        margin = self._open_margin_mm
        if args.get("open_margin_mm") is not None:
            margin = _finite(args.get("open_margin_mm"), "open_margin_mm")
        result = describe_parallel_options(
            side,
            curve=curve,
            squeeze_by_level=self._squeeze_by_level,
            profile=self._eef_profile(),
            handoff=handoff,
            object_width_m=args.get("object_width_m"),
            force_level=args.get("force_level", "auto"),
            open_margin_mm=margin,
            minimum_clearance_mm=self._minimum_clearance_mm,
        )
        result.update(
            {
                "state": "ok",
                "mode": "plan_grasp",
                "dry_run": self._dry_run,
                "eef_profile": self._eef_profile(),
                "legacy_grasp_type_ignored": None if legacy == "auto" else legacy,
            }
        )
        requested_force = str(args.get("force_level") or "auto").strip().lower()
        if requested_force in FORCE_LEVELS:
            result["selected_option"] = next(
                option for option in result["options"] if option["force_level"] == requested_force
            )
        return result

    def _action_prepare(self, args: dict) -> dict:
        handoff = self._parse_handoff(args.get("handoff"))
        raw_rationale = args.get("rationale")
        if raw_rationale is not None and not isinstance(raw_rationale, str):
            return {"state": "error", "error": "rationale must be a string"}
        rationale = (raw_rationale or "").strip()
        if len(rationale) > 2000:
            return {"state": "error", "error": "rationale is too long (max 2000 characters)"}
        plan = self._plan_for(
            args.get("side"),
            handoff=handoff,
            object_width_m=args.get("object_width_m"),
            force_level=args.get("force_level", "auto"),
            open_margin_mm=args.get("open_margin_mm"),
        )
        side = plan["side"]
        with self._io_lock:
            if self.is_holding(side):
                return {
                    "state": "error",
                    "code": "grasp_holding",
                    "error": (
                        f"eef_grasp currently holds on {self.held_sides()}; prepare_grasp would open the "
                        "gripper. Call release first."
                    ),
                }
            plan_id = f"plan_{uuid.uuid4().hex[:12]}"
            committed = {
                **plan,
                "plan_id": plan_id,
                "requested_force_level": str(args.get("force_level") or "auto").strip().lower(),
                "rationale": rationale,
                "handoff_binding": _handoff_binding(handoff),
                "dry_run": self._dry_run,
            }
            if self._dry_run:
                send_result = {"state": "dry_run", "side": side, "position": plan["preshape_position"]}
                steady = True
                feedback = None
            else:
                cancel_event = args.get("_cancel_event")
                if cancel_event is not None and cancel_event.is_set():
                    return {
                        "state": "error",
                        "code": "stopped_by_user",
                        "error": "stop requested before the pre-open gripper command",
                    }
                self._mark_inflight(side)
                try:
                    command_time = time.monotonic()
                    send_result = self._send_gripper(side, plan["preshape_position"])
                    stopped, steady, feedback = self._wait_settled(
                        side,
                        command_time,
                        self._preshape_timeout_s,
                        args.get("_cancel_event"),
                        target_position=plan["preshape_position"],
                        require_target=True,
                    )
                finally:
                    self._clear_inflight(side)
                if not steady:
                    return {
                        "state": "error",
                        "code": "preshape_not_settled",
                        "error": (
                            "gripper did not reach and settle at the pre-open width; "
                            "refusing to commit the grasp plan"
                        ),
                        "feedback": feedback,
                    }
            with self._state_lock:
                self._committed_grasps[side] = committed
                self._last_grasp_feedback.pop(side, None)
        return {
            **send_result,
            "mode": "prepare_grasp",
            "plan_id": plan_id,
            "prepared": True,
            "force_level": plan["force_level"],
            "grasp_type": "parallel",
            "squeeze_mm": plan["squeeze_mm"],
            "object_width_m": plan["object_width_m"],
            "object_width_mm": plan["object_width_mm"],
            "preshape_width_mm": plan["preshape_width_mm"],
            "grasp_width_mm": plan["grasp_width_mm"],
            "preshape_position": plan["preshape_position"],
            "grasp_position": plan["grasp_position"],
            "rationale": rationale,
            "align_and_insert": plan["align_and_insert"],
            "warnings": plan["warnings"],
            "dry_run": self._dry_run,
            "feedback": feedback,
        }

    def _action_grasp(self, action: str, args: dict) -> dict:
        handoff = self._parse_handoff(args.get("handoff"))
        side_req = args.get("side")
        try:
            side = normalize_side(side_req, handoff=handoff)
        except ValueError as exc:
            return {"state": "error", "error": str(exc)}
        if side == "both":
            return {"state": "error", "error": "grasp supports one side: left or right"}
        try:
            wait_s = self._validate_wait(args)
        except ValueError as exc:
            return {"state": "error", "error": str(exc)}
        with self._io_lock:
            try:
                plan = self._resolve_grasp_plan(side, handoff, args)
            except GraspPlanMismatch as exc:
                return {"state": "error", "code": "grasp_plan_mismatch", "error": str(exc)}
            except ValueError as exc:
                return {"state": "error", "error": str(exc)}
            if self._dry_run:
                return {
                    **plan,
                    "state": "dry_run",
                    "mode": action,
                    "dry_run": True,
                    "plan_id": plan.get("plan_id"),
                    "prepared": plan.get("plan_id") is not None,
                    "held": None,
                    "confirmed_held": False,
                    "hand_locked": self.is_holding(side),
                    "held_sides": self.held_sides(),
                    "object_detected": None,
                    "grasp_status": "dry_run",
                    "outcome": "dry_run",
                    "feedback": None,
                    "warnings": plan["warnings"],
                }
            curve = self._curve(side)
            with self._state_lock:
                stored_record = (
                    dict(self._last_grasp_feedback[side])
                    if side in self._last_grasp_feedback
                    else None
                )
                already_holding = side in self._holding_sides
            if already_holding and stored_record and stored_record.get("baseline_position") is not None:
                # "hold"/repeated closure keeps the original pre-grasp baseline
                # so a stationary already-contacted finger position is still
                # recognised as the same grasp instead of waiting for new
                # movement that cannot happen.
                baseline = stored_record["baseline_position"]
            else:
                before = self._fresh_feedback(side)
                baseline = before.get("position") if before is not None else None
                if baseline is None and plan.get("plan_id") is not None:
                    baseline = plan.get("preshape_position")
            if baseline is None:
                return {
                    "state": "error",
                    "code": "feedback_unavailable",
                    "error": (
                        "fresh gripper position feedback is required before closing; "
                        "no command was sent"
                    ),
                }
            cancel_event = args.get("_cancel_event")
            if cancel_event is not None and cancel_event.is_set():
                return {
                    "state": "error",
                    "code": "stopped_by_user",
                    "error": "stop requested before the grasp closure command",
                }
            self._mark_inflight(side)
            try:
                command_time = time.monotonic()
                send_result = self._send_gripper(side, plan["grasp_position"])
                stopped, steady, feedback = self._wait_settled(
                    side,
                    command_time,
                    wait_s,
                    args.get("_cancel_event"),
                    target_position=plan["grasp_position"],
                    baseline_position=baseline,
                    require_progress=True,
                )
                effort = feedback.get("effort") if feedback else None
                evaluation = evaluate_grasp_feedback(
                    plan["grasp_position"],
                    stopped,
                    effort,
                    curve=curve,
                    steady=steady,
                    threshold=self._holding_threshold,
                    contact_effort=self._contact_effort,
                    effort_position_limit=self._effort_position_limit,
                )
                agg_held = evaluation["held"]
                gripper_locked, held_sides = self._set_holding_latch(side, agg_held)
                with self._state_lock:
                    self._last_grasp_feedback[side] = {
                        "plan_id": plan.get("plan_id"),
                        "force_level": plan["force_level"],
                        "grasp_type": "parallel",
                        "commanded_position": plan["grasp_position"],
                        "baseline_position": baseline,
                        "grasp_width_mm": plan["grasp_width_mm"],
                        "grasped_at_mono": time.monotonic(),
                    }
            finally:
                self._clear_inflight(side)
            return {
                **send_result,
                "mode": action,
                "plan_id": plan.get("plan_id"),
                "prepared": plan.get("plan_id") is not None,
                "force_level": plan["force_level"],
                "grasp_type": "parallel",
                "squeeze_mm": plan["squeeze_mm"],
                "object_width_m": plan["object_width_m"],
                "object_width_mm": plan["object_width_mm"],
                "preshape_width_mm": plan["preshape_width_mm"],
                "grasp_width_mm": plan["grasp_width_mm"],
                "grasp_position": plan["grasp_position"],
                "held": agg_held,
                "confirmed_held": agg_held is True,
                "hand_locked": gripper_locked,
                "gripper_locked": gripper_locked,
                "held_sides": held_sides,
                "object_detected": evaluation["object_detected"],
                "grasp_status": evaluation["status"],
                "outcome": _outcome(evaluation["status"]),
                "feedback": evaluation,
                "align_and_insert": plan["align_and_insert"],
                "warnings": plan["warnings"],
                "dry_run": False,
            }

    def _action_check(self, args: dict) -> dict:
        handoff = self._parse_handoff(args.get("handoff"))
        try:
            side = normalize_side(args.get("side"), handoff=handoff)
        except ValueError as exc:
            return {"state": "error", "error": str(exc)}
        if side == "both":
            return {"state": "error", "error": "check_grasp supports one side: left or right"}
        with self._io_lock:
            with self._state_lock:
                record = dict(self._last_grasp_feedback[side]) if side in self._last_grasp_feedback else None
            if record is None:
                return {
                    "state": "error",
                    "code": "no_grasp_plan",
                    "error": f"no executed grasp to check for {side}; run prepare_grasp -> grasp first",
                }
            curve = self._curve(side)
            if self._dry_run:
                return {
                    "state": "dry_run",
                    "mode": "check_grasp",
                    "side": side,
                    "plan_id": record.get("plan_id"),
                    "held": None,
                    "confirmed_held": False,
                    "object_detected": None,
                    "grasp_status": "dry_run",
                    "outcome": "dry_run",
                    "feedback": None,
                    "dry_run": True,
                }
            position, steady, fb = self._observe_settled(
                side,
                self._check_settle_s,
                args.get("_cancel_event"),
                target_position=record["commanded_position"],
                baseline_position=record.get("baseline_position"),
                require_progress=True,
            )
            evaluation = evaluate_grasp_feedback(
                record["commanded_position"],
                position,
                fb.get("effort") if fb else None,
                curve=curve,
                steady=steady,
                threshold=self._holding_threshold,
            )
            agg_held = evaluation["held"]
            gripper_locked, held_sides = self._set_holding_latch(side, agg_held)
            return {
                "state": "ok",
                "mode": "check_grasp",
                "side": side,
                "plan_id": record.get("plan_id"),
                "force_level": record.get("force_level"),
                "grasp_type": "parallel",
                "held": agg_held,
                "confirmed_held": agg_held is True,
                "hand_locked": gripper_locked,
                "gripper_locked": gripper_locked,
                "held_sides": held_sides,
                "object_detected": evaluation["object_detected"],
                "grasp_status": evaluation["status"],
                "outcome": _outcome(evaluation["status"]),
                "feedback": evaluation,
            }

    def _action_release(self, args: dict) -> dict:
        handoff = self._parse_handoff(args.get("handoff"))
        raw_side = args.get("side")
        with self._io_lock:
            if (not raw_side or str(raw_side).strip().lower() == "auto") and handoff is None:
                held = self.held_sides()
                if len(held) == 1:
                    raw_side = held[0]
                elif len(held) > 1:
                    return {
                        "state": "error",
                        "error": "both grippers hold objects; release one side explicitly (left or right)",
                    }
            try:
                side = normalize_side(raw_side, handoff=handoff)
            except ValueError as exc:
                return {"state": "error", "error": str(exc)}
            if side == "both":
                return {"state": "error", "error": "release supports one side: left or right"}
            if self._dry_run:
                send_result = {"state": "dry_run", "side": side, "position": self._open_position}
            else:
                cancel_event = args.get("_cancel_event")
                if cancel_event is not None and cancel_event.is_set():
                    return {
                        "state": "error",
                        "code": "stopped_by_user",
                        "error": "stop requested before the release command",
                    }
                self._mark_inflight(side)
                try:
                    command_time = time.monotonic()
                    send_result = self._send_gripper(side, self._open_position)
                    _stopped, steady, feedback = self._wait_settled(
                        side,
                        command_time,
                        self._preshape_timeout_s,
                        args.get("_cancel_event"),
                        target_position=self._open_position,
                        require_target=True,
                    )
                finally:
                    self._clear_inflight(side)
                if not steady:
                    return {
                        "state": "error",
                        "code": "release_not_settled",
                        "error": (
                            "gripper did not reach and settle at the open position; "
                            "holding latch retained"
                        ),
                        "feedback": feedback,
                    }
            with self._state_lock:
                self._holding_sides.discard(side)
                self._committed_grasps.pop(side, None)
                self._last_grasp_feedback.pop(side, None)
            return {
                **send_result,
                "mode": "release",
                "released": True,
                "held": False,
                "confirmed_held": False,
                "hand_locked": self.is_holding(side),
                "held_sides": self.held_sides(),
                "dry_run": self._dry_run,
            }

    def _action_start(self, args: dict) -> dict:
        in_topic = str(args.get("input_topic") or "").strip()
        if not in_topic and isinstance(args.get("input_topics"), list):
            for topic in args["input_topics"]:
                if isinstance(topic, str) and topic.startswith("/"):
                    in_topic = topic
                    break
        if in_topic:
            self._ensure_bridge_receiver(in_topic)
        return self._info()

    def _info(self) -> dict:
        return {
            "state": "ready",
            "eef_profile": self._eef_profile(),
            "held_sides": self.held_sides(),
            "committed_grasps": self.committed_grasps(),
            "force_levels": dict(self._squeeze_by_level),
            "dry_run": self._dry_run,
            "topic_out": [{"topic": self._state_topic, "format": "state/grasp"}],
            "grasp_input": self._cmd_input_topic,
        }
