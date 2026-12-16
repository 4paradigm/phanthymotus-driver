"""Tests for the Panther collision detection module."""

import math
import pathlib
import xml.etree.ElementTree as ET

import pytest

from unixai.panther.collision import (
    PantherCollision,
    Primitive,
    _fit_primitive,
    _pair_distance,
)

# Use the bundled URDF and its mesh-derived box collision model.
_HERE = pathlib.Path(__file__).resolve().parent
_URDF_PATH = _HERE.parent / "resource" / "panther.urdf"
_COLLISION_URDF_PATH = _HERE.parent / "panther-mesh-box-model.urdf"


def _checker(**kwargs):
    return PantherCollision(_URDF_PATH.read_text(encoding="utf-8"),
                            collision_urdf_text=_COLLISION_URDF_PATH.read_text(encoding="utf-8"),
                            **kwargs)


def test_fit_primitive():
    """Verify primitive fitting produces valid geometry."""
    prim = _fit_primitive(1.0, (0.1, 0.1, 0.2), is_arm=True, is_body=False)
    assert prim.kind in ("sphere", "capsule", "box")
    if prim.kind == "sphere":
        assert prim.radius > 0
    elif prim.kind == "capsule":
        assert prim.radius > 0 and prim.length >= 0
    else:
        assert prim.hx > 0 and prim.hy > 0 and prim.hz > 0


def test_joint_origin_and_fixed_descendant():
    checker = PantherCollision('''<robot name="test">
      <link name="base_link"/><link name="pivot"/><link name="finger"/>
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


def test_mesh_collision_model_loads_real_boxes_and_matches_urdf_joints():
    checker = _checker()
    assert sum(len(boxes) for boxes in checker.mesh_boxes.values()) == 62
    assert len(checker.mesh_boxes["base_link"]) == 15
    assert all(prim.kind == "box" for boxes in checker.mesh_boxes.values() for prim, _, _ in boxes)
    with pytest.raises(ValueError, match="joint names do not match"):
        PantherCollision(_URDF_PATH.read_text(encoding="utf-8"), collision_urdf_text="<robot name='invalid'/>")


@pytest.mark.parametrize("link_name", ["body_link", "link_lf13", "right_connector"])
def test_mesh_collision_model_rejects_missing_required_boxes(link_name):
    model = ET.parse(_COLLISION_URDF_PATH).getroot()
    link = model.find(f"link[@name='{link_name}']")
    boxes = link.findall("collision")
    assert boxes
    for box in boxes:
        link.remove(box)
    with pytest.raises(ValueError, match=f"missing required box geometry: {link_name}"):
        PantherCollision(_URDF_PATH.read_text(encoding="utf-8"),
                         collision_urdf_text=ET.tostring(model, encoding="unicode"))


def test_rotated_capsule_uses_world_center_and_orientation():
    capsule = Primitive("capsule", radius=0.1, axis_z=1, length=2)
    sphere = Primitive("sphere", radius=0.1)
    identity = ((1, 0, 0), (0, 1, 0), (0, 0, 1))
    pitch = ((0, 0, 1), (0, 1, 0), (-1, 0, 0))
    assert _pair_distance(capsule, (2, 0, 0), pitch, sphere, (2.75, 0, 0), identity) == pytest.approx(-0.2)


def test_parallel_box_distance_skips_degenerate_cross_axes():
    box = Primitive("box", hx=0.5, hy=0.5, hz=0.5)
    identity = ((1, 0, 0), (0, 1, 0), (0, 0, 1))
    assert _pair_distance(box, (0, 0, 0), identity, box, (2.2, 0, 0), identity) == pytest.approx(1.2)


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
        checker.check_lifting_target(joints, 0.5)


@pytest.mark.parametrize("blocked", [False, True])
def test_lifting_checks_only_target(monkeypatch, blocked):
    checker = _checker()
    assert checker.clearance == 0.005
    joints = dict.fromkeys(PantherCollision.ARM_JOINT_NAMES, 0.0)
    checked = []

    def check(pose, height):
        assert pose == joints
        checked.append(height)
        if blocked:
            return [{"pair": ("link_lf01", "base_link"), "distance_m": 0.005}]

    monkeypatch.setattr(checker, "check_state", check)
    if blocked:
        with pytest.raises(ValueError, match="lifting target state.*collision clearance"):
            checker.check_lifting_target(joints, 0.7)
    else:
        checker.check_lifting_target(joints, 0.7)
    assert checked == [0.7]


def test_floor_covers_lifted_grippers():
    checker = _checker()
    joints = dict.fromkeys(PantherCollision.ARM_JOINT_NAMES, 0.0)
    assert any(v["pair"] == ("link_lf13::ground", "floor")
               for v in checker.check_state(joints, 0.0))
    assert checker.check_state(joints, 0.8) is None


@pytest.mark.parametrize("master,finger", [("joint_lf", "link_lf11"), ("joint_rf", "link_rf11")])
def test_gripper_feedback_moves_mimic_collision_box(master, finger):
    checker = _checker()
    open_box, = checker._world_mesh_boxes(checker.pose({master: 1.0}, 0.8), finger)
    closed_box, = checker._world_mesh_boxes(checker.pose({master: 0.0}, 0.8), finger)
    # This finger attaches to the fixed palm, so its motion depends on mimic resolution.
    assert open_box[2] != closed_box[2]
    assert (finger, "base_link") in checker.moveable_pairs
    assert (finger, "arm") in checker.ground_links


def test_default_floor_matches_bundled_wheel_contact_plane():
    checker = _checker()
    pose = checker.pose({}, 0.0)
    for name in ("link_fl_con", "link_fr_con", "link_bl_con", "link_br_con"):
        [(box, center, rotation)] = checker._world_mesh_boxes(pose, name)
        bottom = center[2] - sum(abs(axis) * half_size for axis, half_size in
                                zip(rotation[2], (box.hx, box.hy, box.hz)))
        assert checker.floor_z == pytest.approx(bottom, abs=0.0001)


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
    box = Primitive("box", hx=0.02, hy=0.02, hz=0.02)
    identity = ((1, 0, 0), (0, 1, 0), (0, 0, 1))
    checker.mesh_boxes = {"link_la7": [box], "body_link": [box], "base_link": [box]}
    checker.moveable_pairs = []

    def world_boxes(_pose, name):
        z = checker.floor_z + bottom + box.hz if name == "link_la7" else -1.0
        return [(box, (0, 0, z), identity)] if name in checker.mesh_boxes else []

    monkeypatch.setattr(checker, "_world_mesh_boxes", world_boxes)
    violations = checker.check_state({}, 0.5) or []
    assert [v["pair"] for v in violations] == (
        [("link_la7::ground", "floor")] if expect_floor_hit else [])
