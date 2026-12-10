"""Tests for the Panther collision detection module."""

import math
import pathlib

import pytest

from unixai.panther.collision import (
    PantherCollision,
    _fit_primitive,
)

# Use the real URDF (no mesh files needed — geometry is fitted from inertial data).
_HERE = pathlib.Path(__file__).resolve().parent
_URDF_PATH = _HERE.parent / "resource" / "panther.urdf"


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


def test_neutral_pose_clear():
    """Neutral pose should report no collisions."""
    urdf_text = _URDF_PATH.read_text(encoding="utf-8")
    checker = PantherCollision(urdf_text)
    violations = checker.check_state(
        {
            "joint_la0": 0.0, "joint_la1": 0.0, "joint_la2": 0.0, "joint_la3": 0.0,
            "joint_ra0": 0.0, "joint_ra1": 0.0, "joint_ra2": 0.0, "joint_ra3": 0.0,
            "joint_ra4": 0.0, "joint_ra5": 0.0, "joint_ra6": 0.0, "joint_ra7": 0.0,
        },
        0.5,
    )
    assert violations is None, violations


def test_folded_arm_detected():
    """Folded arm configuration should detect collision."""
    urdf_text = _URDF_PATH.read_text(encoding="utf-8")
    checker = PantherCollision(urdf_text)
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
    urdf_text = _URDF_PATH.read_text(encoding="utf-8")
    checker = PantherCollision(urdf_text)
    violations = checker.check_state(
        {"joint_la0": math.radians(180)},
        0.5,
    )
    assert violations is not None, violations


def test_ground_clearance_checked():
    """Ground clearance should be checked for wheel links."""
    urdf_text = _URDF_PATH.read_text(encoding="utf-8")
    checker = PantherCollision(urdf_text, floor_z_m=100.0)  # floor way below wheels
    violations = checker.check_state({}, 0.5)
    assert violations is not None
    assert any("::ground" in v["pair"][0] for v in violations)


def test_check_path_interpolates():
    """Path checking should interpolate between waypoints."""
    urdf_text = _URDF_PATH.read_text(encoding="utf-8")
    checker = PantherCollision(urdf_text)
    checker.check_path(
        {
            "joint_la0": 0.0, "joint_ra0": 0.0,
        },
        0.5,
        [{"joints": {"joint_ra4": math.radians(30)}, "lifting_m": 0.5}],
    )


def test_check_path_rejects_colliding():
    """Path checking should reject a colliding final waypoint."""
    urdf_text = _URDF_PATH.read_text(encoding="utf-8")
    checker = PantherCollision(urdf_text)
    with pytest.raises(ValueError, match="collision"):
        checker.check_path(
            {"joint_ra0": 0.0},
            0.5,
            [
                {
                    "joints": {
                        "joint_ra0": math.radians(-150),
                        "joint_ra1": math.radians(-150),
                        "joint_ra4": math.radians(150),
                        "joint_ra5": math.radians(150),
                    },
                    "lifting_m": 0.5,
                },
            ],
        )
