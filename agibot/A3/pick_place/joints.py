"""Strict offline JointState conversion, sharing A3's existing O10 mapping tables."""
import math
import re

try:
    from ..joint_model import HAND_SKELETON_JOINTS, HAND_STATE_COUNT_MAX, HAND_JOINT_LIMITS, HAND_INVERTED_COUNT_JOINTS, HAND_JOINT_ALIASES
except ImportError:
    from joint_model import HAND_SKELETON_JOINTS, HAND_STATE_COUNT_MAX, HAND_JOINT_LIMITS, HAND_INVERTED_COUNT_JOINTS, HAND_JOINT_ALIASES

from .model import A3Model


def numeric(value):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise ValueError("joint state must contain finite numbers")
    return float(value)


def normalize_joints(snapshot, *, now, model=None):
    model = model or A3Model()
    if snapshot.get("schema") != "a3.joints/1" or snapshot.get("clock_domain") != "unix":
        raise ValueError("raw grouped snapshot with explicit Unix capture clock required")
    groups = snapshot["groups"]
    if set(groups) != {"arm", "neck", "waist", "leg", "hand"}:
        raise ValueError("all five raw JointState groups are required")
    independent = set(model.limits) - set(model.mimics)
    hand_names = set(HAND_JOINT_LIMITS)
    allowed = {
        "hand": hand_names,
        "arm": {n for n in independent if any(t in n for t in ("shoulder", "elbow", "wrist"))},
        "neck": {n for n in independent if n.startswith("head_")},
        "waist": {n for n in independent if n.startswith("waist_")},
        "leg": {n for n in independent if any(t in n for t in ("hip_", "knee", "ankle"))},
    }
    q, dq, times, ignored = {}, {}, [], {}
    for group_name, group in groups.items():
        timestamp = numeric(group["captured_at_s"])
        if not 0 <= now - timestamp <= .5:
            raise ValueError("joint snapshot stale or future")
        times.append(timestamp)
        msg, unit = group["message"], group["unit"]
        names, positions = msg["name"], msg["position"]
        if not isinstance(names, list) or not isinstance(positions, list) or len(set(names)) != len(names):
            raise ValueError("invalid or duplicated joint names")
        if len(positions) < len(names):
            raise ValueError("positions missing for named channels")
        trailing = len(positions) - len(names)
        if trailing and group.get("trailing_positions") != "unparsed_nonjoint":
            raise ValueError("unexplained extra positions; do not interpret as joint angles")
        ignored[group_name] = trailing
        velocity = msg.get("velocity", [])
        expected_velocity = {"rad": "rad/s", "deg": "deg/s", "count_4096": "count/s"}.get(unit)
        if velocity and (len(velocity) != len(names) or group.get("velocity_unit") != expected_velocity):
            raise ValueError("velocity length/unit must be explicitly declared")
        if unit not in {"rad", "deg", "count_4096"} or (unit == "count_4096" and group_name != "hand"):
            raise ValueError("unsupported joint unit")
        frame = msg.get("header", {}).get("frame_id", msg.get("frame_id"))
        if group_name == "hand" and frame != "O10Hand":
            raise ValueError("only repository O10Hand mapping is supported; no guessed AgiHand conversion")
        aliases = group.get("aliases", {})
        for index, raw_name in enumerate(names):
            name = aliases.get(raw_name, raw_name)
            if group_name == "hand":
                name = HAND_JOINT_ALIASES.get(str(name).lower(), name)
                indexed = re.fullmatch(r"(left|right)_hand_joint_([0-9]+)", str(name))
                combined = re.fullmatch(r"hand_joint_([0-9]+)", str(name))
                if indexed:
                    side, channel = indexed[1], int(indexed[2])
                    if channel >= 10:
                        raise ValueError("hand channel outside 0..9")
                    name = HAND_SKELETON_JOINTS[side][channel]
                elif combined:
                    channel = int(combined[1])
                    if group.get("layout") != "left10_right10" or channel >= 20:
                        raise ValueError("generic hand channels require explicit left10_right10 layout")
                    name = HAND_SKELETON_JOINTS["left" if channel < 10 else "right"][channel % 10]
            if name not in allowed[group_name] or name in q:
                raise ValueError("unknown, misplaced or duplicated mapped joint: " + str(name))
            value = numeric(positions[index])
            scale = math.pi / 180 if unit == "deg" else 1.
            offset = 0.
            if unit == "count_4096":
                if not 0 <= value <= HAND_STATE_COUNT_MAX:
                    raise ValueError("encoder value outside 0..4096; no silent clamping")
                lo, hi = HAND_JOINT_LIMITS[name]
                scale = (hi - lo) / HAND_STATE_COUNT_MAX
                offset = lo
                if name in HAND_INVERTED_COUNT_JOINTS:
                    scale, offset = -scale, hi
            q[name] = value * scale + offset
            if velocity:
                dq[name] = numeric(velocity[index]) * scale
    if max(times) - min(times) > .05:
        raise ValueError("joint groups have excessive capture skew")
    full = model.expand(q)
    for name, (source, multiplier, _) in model.mimics.items():
        if source in dq:
            dq[name] = dq[source] * multiplier
    return {"joint_state": full, "joint_velocity": dq, "unit": "rad",
            "model": "A3_ULTRA_O10_merged/1", "independent_joints": len(q),
            "derived_mimic_joints": len(model.mimics), "captured_at_s": min(times),
            "ignored_trailing_positions": ignored, "hardware_mapping_verified": False,
            "mapping_source": "existing_repository_O10_visualization_tables"}
