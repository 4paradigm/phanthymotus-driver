"""Offline URDF/FK/IK/TCP tests for the Panther Pro right-arm grasp task."""

from __future__ import annotations

import math
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT), str(ROOT.parents[1])]

from grasp_test_helpers import RIGHT_CAL, TASK_CONFIG, URDF_TEXT, seed_measured_q16, target_from_seed
from contracts import RIGHT_ARM_JOINTS
from right_arm_model import BASE_LINK, RIGHT, RightArmModel
from teleop_kinematics import quat_xyzw_to_rot
from gripper_model import WidthCurve


def _model(lift: float = 0.60) -> RightArmModel:
    return RightArmModel(URDF_TEXT, body_lift_m=lift)


def test_model_loads_urdf_from_path_and_xml_and_uses_base_frame():
    from_path = RightArmModel(ROOT / "resource" / "panther.urdf", body_lift_m=0.60)
    from_text = _model(0.60)
    q = seed_measured_q16(TASK_CONFIG)[8:16]
    assert from_path.pose7(q) == from_text.pose7(q)
    assert from_text.body_mount["joints"][0]["name"] == "body_joint"
    assert math.isclose(float(from_text.base_from_body[2, 3]), 1.098, abs_tol=1e-9)


def test_base_to_body_lift_is_applied_in_base_link():
    q = seed_measured_q16(TASK_CONFIG)[8:16]
    low = _model(0.50).fk_tcp(q)[0]
    high = _model(0.65).fk_tcp(q)[0]
    assert math.isclose(float(high[2] - low[2]), 0.15, abs_tol=1e-9)
    assert np.allclose(high[:2], low[:2], atol=1e-12)


def test_tcp_is_distinct_from_link_rf_and_matches_eef_profile():
    model = _model()
    q = seed_measured_q16(TASK_CONFIG)[8:16]
    tip_pos, tip_rot = model.fk_tip_body(q)
    base_tip = model.base_from_body[:3, :3] @ tip_pos + model.base_from_body[:3, 3]
    base_rot = model.base_from_body[:3, :3] @ tip_rot
    tcp_pos, tcp_rot = model.fk_tcp(q)
    expected_pos = base_tip + base_rot @ model.tcp_offset_in_tip
    expected_rot = base_rot @ model.tcp_rotation_in_tip
    assert np.allclose(tcp_pos, expected_pos, atol=1e-9)
    assert np.allclose(tcp_rot, expected_rot, atol=1e-9)
    assert np.linalg.norm(tcp_pos - base_tip) > 0.12
    # A modest 30 mm pocket estimate moves the TCP away from link_rf itself.
    assert np.linalg.norm(model.tcp_offset_in_tip) > 0.12


def test_tcp_pose_round_trip_through_ik_with_warm_start():
    model = _model()
    q = np.asarray(seed_measured_q16(TASK_CONFIG)[8:16], dtype=np.float64)
    target = model.pose7(q)
    initial = np.clip(q + np.array([0.01, -0.01, 0.01, -0.01, 0.01, -0.01, 0.01, -0.01]), model.lower, model.upper)
    solved, pos_error, rot_error, diagnostics = model.solve_ik_tcp(
        target, initial, max_iters=500, pos_tol_m=0.0005, rot_tol_rad=0.002
    )
    assert len(solved) == 8
    assert pos_error < 0.002
    assert rot_error < 0.01
    solved_pose = model.pose7(solved)
    assert np.allclose(solved_pose[:3], target[:3], atol=0.002)
    assert diagnostics["actual_pose"] == solved_pose
    # The returned solution respects the URDF joint limits.
    assert np.all(solved >= model.lower - 1e-9)
    assert np.all(solved <= model.upper + 1e-9)


def test_unreachable_target_is_reported_not_hidden():
    model = _model()
    q = seed_measured_q16(TASK_CONFIG)[8:16]
    _solved, pos_error, rot_error, _diagnostics = model.solve_ik_tcp(
        [5.0, 5.0, 5.0, 0.0, 0.0, 0.0, 1.0], q, max_iters=100
    )
    assert pos_error > 0.1 or rot_error > 0.1


def test_pose_error_and_quaternion_order_are_xyzw_and_finite():
    model = _model()
    q = seed_measured_q16(TASK_CONFIG)[8:16]
    pose = model.pose7(q)
    assert len(pose) == 7 and all(math.isfinite(v) for v in pose)
    assert math.isclose(float(np.linalg.norm(pose[3:7])), 1.0, abs_tol=1e-9)
    assert np.allclose(quat_xyzw_to_rot(pose[3:7]), model.fk_tcp(q)[1], atol=1e-6)
    pos_error, rot_error, actual = model.pose_error(pose, q)
    assert pos_error < 1e-9 and rot_error < 1e-9
    assert actual == pose
    assert BASE_LINK == "base_link" and RIGHT == "right"


def test_right_arm_joint_order_matches_driver_contract():
    model = _model()
    assert tuple(joint.name for joint in model.kinematics.chains[RIGHT]) == RIGHT_ARM_JOINTS


def test_target_from_nominal_dry_run_seed_matches_fk():
    q = seed_measured_q16(TASK_CONFIG)[8:16]
    x, y, z = target_from_seed(TASK_CONFIG)
    pose = _model().pose7(q)
    assert math.isclose(x, pose[0], abs_tol=1e-6)
    assert math.isclose(y, pose[1], abs_tol=1e-6)
    assert math.isclose(z, pose[2], abs_tol=1e-6)
    # Width calibration used by the executed grasp stack is the measured right curve.
    curve = WidthCurve(RIGHT_CAL)
    assert 90.0 < curve.max_width < 100.0
    assert curve.position(60.0) > curve.position(95.0)
