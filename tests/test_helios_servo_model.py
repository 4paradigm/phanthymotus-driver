"""Offline Helios servo geometry and feedback contracts. No manufacturer CAD."""

import xml.etree.ElementTree as ET
from types import SimpleNamespace

import pytest

from common.control import parse_descriptor
from rokae.helios.device import HeliosJoints
from rokae.helios.feedback import GROUPS, JOINT_NAMES
from rokae.helios.servo_model import descriptor, measured_joints


def synthetic_urdf():
    """Two spatial 7R chains on a four-axis torso, with a two-axis head."""
    root = ET.Element("robot", name="synthetic")
    ET.SubElement(root, "link", name="base_link")
    axes = {"x": "1 0 0", "y": "0 1 0", "z": "0 0 1"}

    def chain(prefix, parent, rotations, offsets):
        for index, (axis, xyz) in enumerate(zip(rotations, offsets, strict=True), 1):
            child = f"{prefix}_link_{index}"
            ET.SubElement(root, "link", name=child)
            joint = ET.SubElement(root, "joint", name=f"{prefix}_joint_{index}", type="revolute")
            ET.SubElement(joint, "parent", link=parent)
            ET.SubElement(joint, "child", link=child)
            ET.SubElement(joint, "origin", xyz=xyz)
            ET.SubElement(joint, "axis", xyz=axes[axis])
            ET.SubElement(joint, "limit", lower="-2.6", upper="2.6", velocity="1.0", effort="5")
            parent = child

    chain("body", "base_link", "zyxy", ["0 0 0.20"] * 4)
    chain("head", "body_link_4", "zy", ["0 0 0.40", "0 0 0.15"])
    for side, y in (("left", 0.30), ("right", -0.30)):
        offsets = [f"0 {y} 0.30"] + [f"{x} 0 0" for x in (0.14, 0.16, 0.18, 0.18, 0.16, 0.14)]
        chain(side, "body_link_4", "zyxyxyz", offsets)
    return ET.tostring(root, encoding="unicode")


@pytest.mark.parametrize("side, group", [("left", "arm_l"), ("right", "arm_r")])
def test_single_arm_descriptor_and_measurements_share_one_order(side, group):
    root = ET.fromstring(synthetic_urdf())
    joint = root.find(f"joint[@name='{side}_joint_3']")
    joint.find("limit").attrib.update(lower="-1.3", upper="0.9", velocity="0.12")
    root.remove(joint)
    root.append(joint)  # XML order has no bearing on the iNex vector.
    raw = descriptor(ET.tostring(root, encoding="unicode"), side, "/test/model")
    parsed = parse_descriptor(raw)
    assert parsed.mode == "joint_position" and parsed.dof == 7 and parsed.units["angle"] == "rad"
    assert parsed.frame == "body_link_4" and raw["urdf_topic"] == "/test/model"
    assert parsed.joint_names == GROUPS[f"{side}_arm"]
    assert parsed.groups[0].name == parsed.groups[0].resource == group
    assert (parsed.lower[2], parsed.upper[2]) == (-1.3, 0.9)
    assert parsed.max_velocity == (0.25, 0.25, 0.12, 0.25, 0.25, 0.25, 0.25)
    assert parsed.max_delta_per_step[2] == pytest.approx(0.12 / parsed.expected_hz)
    snapshot = _snapshot()
    snapshot["joints"].reverse()
    assert measured_joints(snapshot, side) == [JOINT_NAMES.index(n) / 10 for n in parsed.joint_names]


def test_fixed_spacer_in_chain_and_invalid_topologies():
    root = ET.fromstring(synthetic_urdf())
    joint = root.find("joint[@name='left_joint_3']")
    joint.find("parent").set("link", "adapter")
    ET.SubElement(root, "link", name="adapter")
    spacer = ET.SubElement(root, "joint", name="spacer", type="fixed")
    parent = ET.SubElement(spacer, "parent", link="left_link_2")
    ET.SubElement(spacer, "child", link="adapter")
    assert descriptor(ET.tostring(root), "left", "/test/model")["frame"] == "body_link_4"
    for wrong_link in ("left_link_1", "right_link_2", "left_link_4", "absent"):
        parent.set("link", wrong_link)
        with pytest.raises(ValueError):
            descriptor(ET.tostring(root), "left", "/test/model")


@pytest.mark.parametrize("field, value", [
    ("velocity", "0"), ("velocity", "-1"), ("velocity", None), ("velocity", "inf"),
    ("lower", "nan"), ("upper", "-2.6"), ("upper", "unknown"),
])
def test_invalid_arm_limits_fail_closed(field, value):
    root = ET.fromstring(synthetic_urdf())
    limit = root.find("joint[@name='right_joint_4']/limit")
    if value is None:
        del limit.attrib[field]
    else:
        limit.set(field, value)
    with pytest.raises(ValueError, match="right_joint_4"):
        descriptor(ET.tostring(root), "right", "/test/model")


def _snapshot():
    return {"available": True, "state": "online", "age_ms": 10, "received_at_ms": 12345,
            "frames_received": 2, "joints": [{"name": n, "q": i / 10} for i, n in enumerate(JOINT_NAMES)]}


@pytest.mark.parametrize("change", [
    {"age_ms": 301}, {"age_ms": -1}, {"age_ms": None}, {"age_ms": float("nan")},
    {"available": False}, {"received_at_ms": None}, {"frames_received": 0},
])
def test_feedback_requires_a_recent_sample(change):
    with pytest.raises(ValueError, match="feedback"):
        measured_joints({**_snapshot(), **change}, "left")


def test_missing_duplicate_and_non_numeric_readings_rejected():
    snap = _snapshot()
    reading = snap["joints"][0]
    for name, q in (("absent", 0), ("left_joint_2", 0), ("left_joint_1", True),
                    ("left_joint_1", float("inf")), ("left_joint_1", "0")):
        reading.update(name=name, q=q)
        with pytest.raises(ValueError):
            measured_joints(snap, "left")


def test_skeleton_republication_keeps_original_stamp_and_endpoint_private(monkeypatch):
    client = SimpleNamespace(url="ws://example.invalid/ws", snapshot=_snapshot)
    joints = HeliosJoints({}, client=client)
    monkeypatch.setattr("rokae.helios.device.time.time", lambda: 45.0)
    snap = joints.feedback_snapshot()
    assert snap["state_url"] == client.url
    payload = joints.payload()
    assert "state_url" not in payload
    assert payload["timestamp_ms"] == 45000
    assert payload["stamp_ms"] == snap["received_at_ms"] == 12345


def test_pinned_endpoint_and_model_fetch_during_reconfiguration(monkeypatch):
    old, new = "ws://old.invalid/ws", "ws://new.invalid/ws"
    monkeypatch.delenv("HELIOS_STATE_URL", raising=False)
    joints = HeliosJoints({"state_url": old})
    calls = []

    def fetch(url, timeout):
        calls.append(url)
        if url == old:
            joints.dispatch("config", {"_tool_name": "joints", "state_url": new})
        return synthetic_urdf()

    monkeypatch.setattr("rokae.helios.device.fetch_model", fetch)
    with pytest.raises(RuntimeError, match="changed"):
        joints.model_xml()
    with pytest.raises(RuntimeError, match="changed"):
        joints.pin_state_url(old)
    joints.pin_state_url(new)
    with pytest.raises(RuntimeError, match="stop arm_servo"):
        joints.dispatch("config", {"_tool_name": "joints", "state_url": old})
    assert joints.feedback_snapshot()["state_url"] == new
    assert joints.model_xml() == joints.dispatch("model", {})["urdf"]
    assert calls == [old, new]
    joints.unpin_state_url()
    joints.dispatch("config", {"_tool_name": "joints", "state_url": old})
    assert joints.feedback_snapshot()["state_url"] == old
