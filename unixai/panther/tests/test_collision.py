"""Tests for the Panther collision detection module."""

import math
import pathlib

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


def test_single_target_checks_midpoint_and_holds_other_joints(monkeypatch):
    checker = _checker()

    def check(joints, lifting_m):
        assert joints["joint_ra1"] == 0.2
        if 0.49 < lifting_m < 0.51:
            return [{"pair": ("arm", "body"), "distance_m": 0.01}]
        return None

    monkeypatch.setattr(checker, "check_state", check)
    with pytest.raises(ValueError, match="arm / body"):
        checker.check_path({"joint_ra1": 0.2}, 0.4, [{"lifting_m": 0.6}])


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


def test_lift_path_checks_fixed_base_clearance():
    checker = _checker(clearance_m=0.03)
    joints = dict.fromkeys(PantherCollision.ARM_JOINT_NAMES, 0.0)
    with pytest.raises(ValueError, match="base_link"):
        checker.check_path(joints, 0.8, [{"lifting_m": 0.5}])


@pytest.mark.parametrize("blocked_height, expected_checks", [(None, [0.8, 0.7]), (0.8, [0.8]), (0.7, [0.8, 0.7])])
def test_lifting_evaluates_discrete_states_at_endpoints_only(monkeypatch, blocked_height, expected_checks):
    checker = _checker()
    assert checker.clearance == 0.01
    joints = dict.fromkeys(PantherCollision.ARM_JOINT_NAMES, 0.0)
    checked = []

    def check(pose, height):
        assert pose == joints
        checked.append(height)
        if height == blocked_height:
            return [{"pair": ("link_lf01", "base_link"), "distance_m": 0.005}]

    monkeypatch.setattr(checker, "check_state", check)
    if blocked_height is None:
        checker.check_lifting_motion(joints, 0.8, 0.7)
    else:
        label = "initial" if blocked_height == 0.8 else "target"
        with pytest.raises(ValueError, match=f"lifting {label} state.*collision clearance"):
            checker.check_lifting_motion(joints, 0.8, 0.7)
    assert checked == expected_checks


@pytest.mark.parametrize("start, target", [(0.4, 0.8), (0.8, 0.4)])
def test_lifting_rejects_intermediate_only_box_collision(start, target):
    checker = _checker()
    moving = "link_la7"
    joints = dict.fromkeys(PantherCollision.ARM_JOINT_NAMES, 0.0)
    center, rotation = checker.pose(joints, 0.6)[moving]
    box = Primitive("box", hx=0.02, hy=0.02, hz=0.02)
    checker.mesh_boxes = {moving: [(box, (0, 0, 0), rotation)],
                          "base_link": [(box, center, rotation)]}
    checker.moveable_pairs = [(moving, "base_link")]
    assert checker.check_state(joints, start) is None
    assert checker.check_state(joints, target) is None
    with pytest.raises(ValueError, match="lifting sweep clearance violated.*base_link"):
        checker.check_lifting_motion(joints, start, target)


def test_floor_covers_lifted_grippers():
    checker = _checker()
    joints = dict.fromkeys(PantherCollision.ARM_JOINT_NAMES, 0.0)
    assert any(v["pair"] == ("link_lf13::ground", "floor")
               for v in checker.check_state(joints, 0.0))
    assert checker.check_state(joints, 0.8) is None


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
        z = bottom + box.hz if name == "link_la7" else -1.0
        return [(box, (0, 0, z), identity)] if name in checker.mesh_boxes else []

    monkeypatch.setattr(checker, "_world_mesh_boxes", world_boxes)
    violations = checker.check_state({}, 0.5) or []
    assert [v["pair"] for v in violations] == (
        [("link_la7::ground", "floor")] if expect_floor_hit else [])


def test_check_path_interpolates():
    """Path checking should interpolate between waypoints."""
    checker = _checker()
    checker.check_path(
        {
            **dict.fromkeys(PantherCollision.ARM_JOINT_NAMES, 0.0),
        },
        0.8,
        [{"joints": {"joint_ra4": math.radians(5)}, "lifting_m": 0.8}],
    )


def test_check_path_rejects_colliding():
    """Path checking should reject a colliding final waypoint."""
    checker = _checker()
    with pytest.raises(ValueError, match="collision"):
        checker.check_path(
            dict.fromkeys(PantherCollision.ARM_JOINT_NAMES, 0.0),
            0.8,
            [
                {
                    "joints": {
                        "joint_ra0": math.radians(-150),
                        "joint_ra1": math.radians(-150),
                        "joint_ra4": math.radians(150),
                        "joint_ra5": math.radians(150),
                    },
                    "lifting_m": 0.8,
                },
            ],
        )
