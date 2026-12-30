"""Bind a Helios arm's command order to the installed model and measured state."""

import math
import xml.etree.ElementTree as ET

from common.control import SCHEMA, parse_descriptor
from .feedback import GROUPS


# Initial driver policy, not measured controller capabilities. The ServoJ
# session must also respect any tighter limits reported by iNex.
EXPECTED_HZ = 30
MAX_OBS_AGE_MS = 300
MAX_SPEED_RAD_S = 0.25


def _names(side):
    if side not in ("left", "right"):
        raise ValueError("arm side must be left or right")
    return GROUPS[f"{side}_arm"]


def _arm_chain(xml, names):
    try:
        root = ET.fromstring(xml)
    except ET.ParseError as exc:
        raise ValueError("invalid Helios URDF") from exc
    links = {link.get("name") for link in root.findall("link")}
    if root.tag != "robot" or len(links) != len(root.findall("link")) or not all(links):
        raise ValueError("invalid Helios URDF links")

    joints, parents = {}, {}
    for joint in root.findall("joint"):
        name = joint.get("name")
        parent = joint.find("parent")
        child = joint.find("child")
        if (not name or name in joints or parent is None or child is None
                or parent.get("link") not in links or child.get("link") not in links
                or child.get("link") in parents):
            raise ValueError(f"invalid URDF joint or duplicate child at {name}")
        joints[name] = joint
        parents[child.get("link")] = name
    if not all(name in joints for name in names):
        raise ValueError("missing Helios arm joint in URDF")

    # Traverse from the wrist back to the shoulder. Fixed spacers are valid,
    # but IK must never silently treat a missing or extra active axis as zero.
    frame = joints[names[0]].find("parent").get("link")
    link = joints[names[-1]].find("child").get("link")
    seen, chain = set(), []
    while link != frame:
        if link in seen or link not in parents:
            raise ValueError("cyclic or disconnected Helios arm chain")
        seen.add(link)
        joint = joints[parents[link]]
        if joint.get("type") != "fixed":
            chain.append(joint.get("name"))
        link = joint.find("parent").get("link")
    if tuple(reversed(chain)) != names:
        raise ValueError("URDF arm chain does not match iNex joint order")
    return frame, [joints[name] for name in names]


def _limits(joint):
    name = joint.get("name")
    limit = joint.find("limit")
    if joint.get("type") != "revolute" or joint.find("mimic") is not None or limit is None:
        raise ValueError(f"{name} must be an independent revolute joint with limits")
    try:
        lo, hi, speed = (float(limit.attrib[key]) for key in ("lower", "upper", "velocity"))
    except (KeyError, ValueError) as exc:
        raise ValueError(f"missing or invalid URDF limits for {name}") from exc
    if not all(map(math.isfinite, (lo, hi, speed))) or lo >= hi or speed <= 0:
        raise ValueError(f"invalid URDF limits for {name}")
    return lo, hi, min(speed, MAX_SPEED_RAD_S)


def descriptor(xml: str, side: str, urdf_topic: str) -> dict:
    names = _names(side)
    frame, joints = _arm_chain(xml, names)
    lower, upper, velocity = zip(*map(_limits, joints))
    group = "arm_l" if side == "left" else "arm_r"
    raw = {
        "control_interface": SCHEMA, "mode": "joint_position", "dof": len(names),
        "joint_names": list(names), "frame": frame, "urdf_topic": urdf_topic,
        "units": {"angle": "rad", "linear": "m", "time": "s"},
        "groups": [{"name": group, "resource": group, "unit": "rad", "offset": 0, "count": len(names)}],
        "limits": {"lower": list(lower), "upper": list(upper), "max_velocity": list(velocity),
                   "max_delta_per_step": [v / EXPECTED_HZ for v in velocity]},
        "rate": {"expected_hz": EXPECTED_HZ, "max_hz": 50, "watchdog_ms": 200,
                 "max_command_ttl_ms": 150, "max_obs_age_ms": MAX_OBS_AGE_MS},
        "force_torque": None,
    }
    parse_descriptor(raw)
    return raw


def measured_joints(snapshot: dict, side: str) -> list[float]:
    """Use the feedback reader's monotonic sample age, never the DDS publish time."""
    names = _names(side)
    age = snapshot.get("age_ms")
    if (snapshot.get("available") is not True or type(age) not in (int, float)
            or not 0 <= age <= MAX_OBS_AGE_MS
            or any(type(snapshot.get(k)) is not int or snapshot[k] <= 0
                   for k in ("received_at_ms", "frames_received"))):
        raise ValueError("unavailable or stale Helios joint feedback")
    values = {}
    for joint in snapshot["joints"]:
        name = joint.get("name")
        if name in names:
            q = joint.get("q")
            if name in values or type(q) not in (int, float) or not math.isfinite(q):
                raise ValueError(f"invalid feedback for {name}")
            values[name] = float(q)
    if len(values) != len(names):
        raise ValueError("incomplete Helios arm feedback")
    return [values[name] for name in names]
