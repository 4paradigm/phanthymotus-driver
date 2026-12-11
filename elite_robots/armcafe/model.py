"""Elite Robots CS/LS 6-DOF kinematics, joint limits and skeleton URDF builder."""

from __future__ import annotations

import math
import re
import xml.etree.ElementTree as ET
from typing import Any

JOINT_NAMES: tuple[str, ...] = (
    "shoulder_pan_joint",
    "shoulder_lift_joint",
    "elbow_joint",
    "wrist_1_joint",
    "wrist_2_joint",
    "wrist_3_joint",
)

# Joint limits (degrees) across all 10 6-DOF CS/LS models from Elite_Robots_CS_ROS2_Driver.
JOINT_LIMITS_DEG: tuple[tuple[float, float], ...] = (
    (-360.0, 360.0),
    (-360.0, 360.0),
    (-180.0, 180.0),
    (-360.0, 360.0),
    (-360.0, 360.0),
    (-360.0, 360.0),
)

DEFAULT_MODEL_NAME = "cs66"
_HPI = math.pi / 2.0

# Compact table of (reach_m, payload_kg, j1_z, j3_xyz, j4_xyz, j4_roll, j5_y, j6_y)
# extracted from Elite_Robots_CS_ROS2_Driver/eli_cs_robot_description/config/<model>/default_kinematics.yaml
_MODEL_TABLE: dict[str, tuple[float, float, float, tuple[float, float, float], tuple[float, float, float], float, float, float]] = {
    "cs63":   (0.624,  3.0, 0.1530, (-0.2700, 0.0, 0.0000), (-0.2575, 0.0000, 0.1445),  0.0, -0.0965, 0.0920),
    "cs66":   (0.914,  6.0, 0.1625, (-0.4270, 0.0, 0.0000), (-0.3905, 0.0000, 0.1475),  0.0, -0.0965, 0.0950),
    "cs66a":  (0.914,  6.0, 0.1625, (-0.4270, 0.0, 0.0130), ( 0.0000, 0.3950, 0.0000), -_HPI, -0.0965, 0.0950),
    "cs68":   (0.820,  8.0, 0.1625, (-0.3520, 0.0, 0.0000), (-0.3715, 0.0000, 0.1345),  0.0, -0.0965, 0.0950),
    "cs612":  (1.304, 12.0, 0.1930, (-0.6150, 0.0, 0.0000), (-0.5710, 0.0000, 0.1775),  0.0, -0.1180, 0.1103),
    "cs616":  (1.100, 16.0, 0.1930, (-0.5520, 0.0, 0.0000), (-0.4300, 0.0000, 0.1775),  0.0, -0.1180, 0.1103),
    "cs618f": (0.950, 18.0, 0.1930, (-0.4750, 0.0, 0.0000), (-0.3610, 0.0000, 0.1775),  0.0, -0.1180, 0.1103),
    "cs620":  (1.800, 20.0, 0.2350, (-0.9000, 0.0, 0.0000), (-0.7720, 0.0000, 0.1725),  0.0, -0.1280, 0.1250),
    "cs625":  (1.500, 25.0, 0.2350, (-0.7500, 0.0, 0.0000), (-0.6220, 0.0000, 0.1725),  0.0, -0.1280, 0.1250),
    "ls65":   (0.850,  5.0, 0.2565, (-0.3600, 0.0, 0.0000), ( 0.0000, 0.3500, 0.0000), -_HPI, -0.1225, 0.1400),
}

SUPPORTED_MODELS: tuple[str, ...] = tuple(_MODEL_TABLE.keys())


def normalize_model_name(raw: Any) -> str:
    """Normalize robotType() strings like "CS66", "CS66-V2", "el_cs612" to a supported key."""
    if raw is None:
        return ""
    text = re.sub(r"[^a-z0-9]", "", str(raw).strip().lower())
    if not text:
        return ""
    if text in _MODEL_TABLE:
        return text
    # Match longest supported prefix/substring (e.g. cs66a before cs66, cs618f before cs618).
    for candidate in sorted(_MODEL_TABLE, key=len, reverse=True):
        if candidate in text:
            return candidate
    return ""


def resolve_model(detected_type: Any = None, configured_name: Any = "") -> dict[str, Any]:
    """Resolve active CS/LS model: live robotType() > configured_name > default cs66."""
    detected = normalize_model_name(detected_type)
    if detected:
        reach_m, payload_kg = _MODEL_TABLE[detected][0], _MODEL_TABLE[detected][1]
        return {
            "model_name": detected,
            "model_source": "dashboard_robot_type",
            "detected_raw": str(detected_type),
            "reach_m": reach_m,
            "payload_kg": payload_kg,
        }
    configured = normalize_model_name(configured_name)
    if configured:
        reach_m, payload_kg = _MODEL_TABLE[configured][0], _MODEL_TABLE[configured][1]
        return {
            "model_name": configured,
            "model_source": "operator_config",
            "reach_m": reach_m,
            "payload_kg": payload_kg,
        }
    reach_m, payload_kg = _MODEL_TABLE[DEFAULT_MODEL_NAME][0], _MODEL_TABLE[DEFAULT_MODEL_NAME][1]
    return {
        "model_name": DEFAULT_MODEL_NAME,
        "model_source": "default_fallback",
        "reach_m": reach_m,
        "payload_kg": payload_kg,
    }


def _joint_chain(model_name: str) -> list[tuple[str, str, str, tuple[float, float, float], tuple[float, float, float]]]:
    _, _, j1_z, j3_xyz, j4_xyz, j4_roll, j5_y, j6_y = _MODEL_TABLE[model_name]
    return [
        ("shoulder_pan_joint", "base_link", "shoulder_link", (0.0, 0.0, j1_z), (0.0, 0.0, 0.0)),
        ("shoulder_lift_joint", "shoulder_link", "upper_arm_link", (0.0, 0.0, 0.0), (_HPI, 0.0, 0.0)),
        ("elbow_joint", "upper_arm_link", "forearm_link", j3_xyz, (0.0, 0.0, 0.0)),
        ("wrist_1_joint", "forearm_link", "wrist_1_link", j4_xyz, (j4_roll, 0.0, 0.0)),
        ("wrist_2_joint", "wrist_1_link", "wrist_2_link", (0.0, j5_y, 0.0), (_HPI, 0.0, 0.0)),
        ("wrist_3_joint", "wrist_2_link", "wrist_3_link", (0.0, j6_y, 0.0), (-_HPI, 0.0, 0.0)),
    ]


def skeleton_urdf(model_name: str = DEFAULT_MODEL_NAME) -> str:
    """Generate a clean display-only URDF with exact 6-DOF kinematics for the given CS/LS model."""
    key = normalize_model_name(model_name) or DEFAULT_MODEL_NAME
    root = ET.Element("robot", name=f"elite_{key}_skeleton")
    root.append(ET.Comment(f"Display-only 6-DOF skeleton URDF for Elite Robots {key.upper()}."))

    chain = _joint_chain(key)
    links = ["base_link"] + [child for _, _, child, _, _ in chain] + ["flange", "tool0"]
    for link_name in links:
        ET.SubElement(root, "link", name=link_name)

    for idx, (jname, parent, child, xyz, rpy) in enumerate(chain):
        lower_deg, upper_deg = JOINT_LIMITS_DEG[idx]
        joint = ET.SubElement(root, "joint", name=jname, type="revolute")
        ET.SubElement(joint, "parent", link=parent)
        ET.SubElement(joint, "child", link=child)
        ET.SubElement(
            joint,
            "origin",
            xyz=" ".join(f"{v:.6f}" for v in xyz),
            rpy=" ".join(f"{v:.6f}" for v in rpy),
        )
        ET.SubElement(joint, "axis", xyz="0 0 1")
        ET.SubElement(
            joint,
            "limit",
            lower=f"{math.radians(lower_deg):.6f}",
            upper=f"{math.radians(upper_deg):.6f}",
            effort="150.0",
            velocity="3.141593",
        )

    for fixed_name, parent, child, xyz, rpy in (
        ("wrist_3-flange", "wrist_3_link", "flange", (0.0, 0.0, 0.0), (0.0, -_HPI, -_HPI)),
        ("flange-tool0", "flange", "tool0", (0.0, 0.0, 0.0), (_HPI, 0.0, _HPI)),
    ):
        fj = ET.SubElement(root, "joint", name=fixed_name, type="fixed")
        ET.SubElement(fj, "parent", link=parent)
        ET.SubElement(fj, "child", link=child)
        ET.SubElement(fj, "origin", xyz=" ".join(f"{v:.6f}" for v in xyz), rpy=" ".join(f"{v:.6f}" for v in rpy))

    return ET.tostring(root, encoding="unicode")


def model_resource(detected_type: Any = None, configured_name: Any = "") -> dict[str, Any]:
    """Return the hidden model resource payload expected by the 3D skeleton viewer."""
    info = resolve_model(detected_type=detected_type, configured_name=configured_name)
    key = info["model_name"]
    return {
        **info,
        "available": True,
        "urdf": skeleton_urdf(key),
        "joint_names": list(JOINT_NAMES),
        "joint_limits_deg": [list(pair) for pair in JOINT_LIMITS_DEG],
        "supported_models": list(SUPPORTED_MODELS),
        "model_repository": "https://github.com/Elite-Robots/Elite_Robots_CS_ROS2_Driver",
        "purpose": "visualization_only",
        "actuated_joint_count": 6,
    }
