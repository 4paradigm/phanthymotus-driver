"""Tests for the Panther collision detection module."""

import math
import pathlib
import sys
import xml.etree.ElementTree as ET

import pytest

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))
from collision import LIFT_PATH_STEP_M, PantherCollision, Primitive, _box_box

# Use the bundled single runtime URDF with embedded box collision geometry.
_HERE = pathlib.Path(__file__).resolve().parent
_URDF_PATH = _HERE.parent / "resource" / "panther.urdf"


def _checker(**kwargs):
    return PantherCollision(_URDF_PATH.read_text(encoding="utf-8"), **kwargs)


def test_joint_origin_and_fixed_descendant():
    checker = PantherCollision('''<robot name="test">
      <link name="base_link"><collision><geometry><box size="0.1 0.1 0.1"/></geometry></collision></link>
      <link name="pivot"/><link name="finger"/>
      <joint name="joint_la1" type="revolute">
        <parent link="base_link"/><child link="pivot"/>
        <origin xyz="1 0 0"/><axis xyz="0 1 0"/>
      </joint>
      <joint name="connector" type="fixed">
        <parent link="pivot"/><child link="finger"/><origin xyz="1 0 0"/>
      </joint>
    </robot>''')
    poses = checker.pose({"joint_la1": math.pi / 2}, 0.0)
    assert poses["pivot"][0] == pytest.approx((1, 0, 0))
    assert poses["finger"][0] == pytest.approx((1, 0, -1))


def test_runtime_urdf_loads_embedded_box_collisions():
    checker = _checker()
    assert sum(len(boxes) for boxes in checker.link_boxes.values()) == 48
    assert len(checker.link_boxes["base_link"]) == 15
    assert all(prim.hx > 0 and prim.hy > 0 and prim.hz > 0
               for boxes in checker.link_boxes.values() for prim, _, _ in boxes)
    model = ET.parse(_URDF_PATH).getroot()
    for link in model.findall("link"):
        for collision in list(link.findall("collision")):
            link.remove(collision)
    with pytest.raises(ValueError, match="URDF has no box collision geometry"):
        PantherCollision(ET.tostring(model, encoding="unicode"))


def test_runtime_urdf_rejects_non_box_collision_geometry():
    model = ET.parse(_URDF_PATH).getroot()
    geometry = model.find("link[@name='body_link']/collision/geometry")
    for child in list(geometry):
        geometry.remove(child)
    ET.SubElement(geometry, "mesh", filename="body_link.STL")
    with pytest.raises(ValueError, match="collision geometry for body_link is not a box"):
        PantherCollision(ET.tostring(model, encoding="unicode"))


@pytest.mark.parametrize("link_name", ["body_link", "link_lf13", "right_connector"])
def test_mesh_collision_model_rejects_missing_required_boxes(link_name):
    model = ET.parse(_URDF_PATH).getroot()
    link = model.find(f"link[@name='{link_name}']")
    boxes = link.findall("collision")
    assert boxes
    for box in boxes:
        link.remove(box)
    with pytest.raises(ValueError, match=f"missing required box geometry: {link_name}"):
        PantherCollision(ET.tostring(model, encoding="unicode"))


def test_parallel_box_distance_skips_degenerate_cross_axes():
    box = Primitive(hx=0.5, hy=0.5, hz=0.5)
    identity = ((1, 0, 0), (0, 1, 0), (0, 0, 1))
    assert _box_box(box, (0, 0, 0), identity, box, (2.2, 0, 0), identity) == pytest.approx(1.2)


def test_check_state_rejects_non_finite_inputs():
    checker = _checker()
    joints = dict.fromkeys(PantherCollision.ARM_JOINT_NAMES, 0.0)
    for bad in (float("nan"), float("inf")):
        with pytest.raises(ValueError, match="joint joint_la0 must be finite"):
            checker.check_state({**joints, "joint_la0": bad}, 0.5)
        with pytest.raises(ValueError, match="lifting height must be finite"):
            checker.check_state(joints, bad)


def test_neutral_pose_clear():
    """At high lift, neutral arms clear the fixed base at the runtime margin."""
    checker = _checker(clearance_m=0.03)
    violations = checker.check_state(
        {
            "joint_la0": 0.0, "joint_la1": 0.0, "joint_la2": 0.0, "joint_la3": 0.0,
            "joint_ra0": 0.0, "joint_ra1": 0.0, "joint_ra2": 0.0, "joint_ra3": 0.0,
            "joint_ra4": 0.0, "joint_ra5": 0.0, "joint_ra6": 0.0, "joint_ra7": 0.0,
        },
        0.8,
    )
    assert violations is None, violations


def test_lifting_checks_fixed_base_clearance():
    checker = _checker(clearance_m=0.03)
    joints = dict.fromkeys(PantherCollision.ARM_JOINT_NAMES, 0.0)
    with pytest.raises(ValueError, match="base_link"):
        checker.check_lifting_target(joints, 0.5, 0.5)


@pytest.mark.parametrize("blocked", [False, True])
def test_lifting_checks_path_from_current_to_target(monkeypatch, blocked):
    checker = _checker()
    assert checker.clearance == 0.005
    joints = dict.fromkeys(PantherCollision.ARM_JOINT_NAMES, 0.0)
    checked = []

    def check(pose, height):
        assert pose == joints
        checked.append(height)
        if blocked and height > 0.58:
            return [{"pair": ("link_lf01", "base_link"), "distance_m": 0.005}]

    monkeypatch.setattr(checker, "check_state", check)
    if blocked:
        with pytest.raises(ValueError, match=r"lifting path state at 0\.6000 m.*collision clearance"):
            checker.check_lifting_target(joints, 0.1, 0.65)
    else:
        checker.check_lifting_target(joints, 0.1, 0.65)
    assert checked[0] == pytest.approx(0.1)
    assert all(b - a <= LIFT_PATH_STEP_M + 1e-12 for a, b in zip(checked, checked[1:]))
    if blocked:
        assert checked[-1] == pytest.approx(0.6)
    else:
        assert checked[-1] == pytest.approx(0.65)
        assert len(checked) == 12  # 0.55 m at 5 cm steps, endpoints included


def test_lifting_detects_intermediate_collision_with_clear_target(monkeypatch):
    checker = _checker()
    joints = dict.fromkeys(PantherCollision.ARM_JOINT_NAMES, 0.0)
    heights = []

    def check(pose, height):
        heights.append(height)
        if 0.34 < height < 0.36:
            return [{"pair": ("link_la7", "base_link"), "distance_m": 0.001}]
        return None

    monkeypatch.setattr(checker, "check_state", check)
    with pytest.raises(ValueError, match=r"lifting path state at 0.3\d+ m.*collision clearance"):
        checker.check_lifting_target(joints, 0.60, 0.10)
    assert heights[0] == pytest.approx(0.60)
    assert heights[-1] == pytest.approx(0.35)
    assert all(a - b <= LIFT_PATH_STEP_M + 1e-12 for a, b in zip(heights, heights[1:]))


def test_unchecked_vendor_mesh_collisions_are_ignored():
    checker = _checker()
    root = ET.parse(_URDF_PATH).getroot()
    head = root.find("link[@name='link_head0']")
    assert head.find("collision/geometry/mesh") is not None
    assert "link_head0" not in checker.link_boxes
    assert "base_link" in checker.link_boxes


def test_missing_base_boxes_rejected():
    model = ET.parse(_URDF_PATH).getroot()
    base = model.find("link[@name='base_link']")
    for box in base.findall("collision"):
        base.remove(box)
    with pytest.raises(ValueError, match="no base geometry"):
        PantherCollision(ET.tostring(model, encoding="unicode"))


def test_floor_covers_lifted_grippers():
    checker = _checker()
    joints = dict.fromkeys(PantherCollision.ARM_JOINT_NAMES, 0.0)
    assert any(v["pair"] == ("link_lf13::ground", "floor")
               for v in checker.check_state(joints, 0.0))
    assert checker.check_state(joints, 0.8) is None


@pytest.mark.parametrize("master,finger", [("joint_lf", "link_lf11"), ("joint_rf", "link_rf11")])
def test_gripper_feedback_moves_mimic_collision_box(master, finger):
    checker = _checker()
    open_box, = checker._world_boxes(checker.pose({master: 1.0}, 0.8), finger)
    closed_box, = checker._world_boxes(checker.pose({master: 0.0}, 0.8), finger)
    # This finger attaches to the fixed palm, so its motion depends on mimic resolution.
    assert open_box[2] != closed_box[2]
    assert (finger, "base_link") in checker.moveable_pairs
    assert finger in checker.ground_links


def test_folded_arm_detected():
    """Folded arm configuration should detect collision."""
    checker = _checker()
    violations = checker.check_state(
        {
            "joint_la0": math.radians(90), "joint_la1": math.radians(90),
            "joint_ra0": math.radians(-90), "joint_ra1": math.radians(-90),
            "joint_ra4": math.radians(90), "joint_ra5": math.radians(90),
        },
        0.5,
    )
    assert violations is not None
    arm_violations = [v for v in violations if "link_la" in v["pair"][0] or "link_ra" in v["pair"][0]]
    assert arm_violations, violations


def test_arm_toward_body_detected():
    """Arm folded toward body should detect collision."""
    checker = _checker()
    violations = checker.check_state(
        {"joint_la0": math.radians(180)},
        0.5,
    )
    assert violations is not None, violations


@pytest.mark.parametrize("bottom, expect_floor_hit", [(-0.001, True), (0.0, False), (0.005, False)])
def test_ground_checks_arm_penetration_without_pair_clearance(monkeypatch, bottom, expect_floor_hit):
    checker = _checker()
    box = Primitive(hx=0.02, hy=0.02, hz=0.02)
    identity = ((1, 0, 0), (0, 1, 0), (0, 0, 1))
    checker.link_boxes = {"link_la7": [box], "body_link": [box], "base_link": [box]}
    checker.moveable_pairs = []

    def world_boxes(_pose, name):
        z = checker.floor_z + bottom + box.hz if name == "link_la7" else -1.0
        return [(box, (0, 0, z), identity)] if name in checker.link_boxes else []

    monkeypatch.setattr(checker, "_world_boxes", world_boxes)
    violations = checker.check_state({}, 0.5) or []
    assert [v["pair"] for v in violations] == (
        [("link_la7::ground", "floor")] if expect_floor_hit else [])
