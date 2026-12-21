"""Structural contract for the Q5 dual-arm motion profile.

Runs without Pinocchio/CasADi: the numeric self-test is the only part that
skips. These checks are the ones that can silently ruin a teleop port - wrong
joint order, a stale URDF hash, or an actuated joint that is neither solved nor
locked.
"""

from __future__ import annotations

import hashlib
import json
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest

BUNDLE = Path(__file__).resolve().parents[1]
if str(BUNDLE) not in sys.path:
    sys.path.insert(0, str(BUNDLE))

PROFILE_PATH = BUNDLE / 'motion' / 'q5_dual_arm.json'
URDF_PATH = BUNDLE / 'resource' / 'q5_model.urdf'

ARM_JOINTS = (
    'left_shoulder_pitch_joint', 'left_shoulder_roll_joint', 'left_arm_yaw_joint',
    'left_elbow_pitch_joint', 'left_elbow_yaw_joint', 'left_wrist_pitch_joint',
    'left_wrist_roll_joint', 'right_shoulder_pitch_joint', 'right_shoulder_roll_joint',
    'right_arm_yaw_joint', 'right_elbow_pitch_joint', 'right_elbow_yaw_joint',
    'right_wrist_pitch_joint', 'right_wrist_roll_joint',
)
BODY_MEASURED = (
    'ankle_joint', 'knee_joint', 'hip_joint', 'waist_yaw_joint',
    'neck_yaw_joint', 'neck_pitch_joint',
)


@pytest.fixture(scope='module')
def profile():
    return json.loads(PROFILE_PATH.read_text())


@pytest.fixture(scope='module')
def joints():
    root = ET.parse(URDF_PATH).getroot()
    return {joint.get('name'): joint for joint in root.findall('joint')}


def test_profile_contract(profile):
    assert profile['schema'] == 'motus.q5-calibration.v1'
    assert profile['profile_id'] == 'robotera_q5_dual_arm_relative_v1'
    assert tuple(profile['arm_joint_names']) == ARM_JOINTS
    assert profile['runtime_baseline'] == 'fresh_low_state'
    assert profile['torso_frame'] == 'waist_yaw_link'
    assert profile['joint_velocity_rad_s'] == 1.0


def test_urdf_hash_is_current(profile):
    digest = hashlib.sha256(URDF_PATH.read_bytes()).hexdigest()
    assert profile['urdf_sha256'] == digest


def test_arm_joints_exist_and_are_revolute(profile, joints):
    for name in profile['arm_joint_names']:
        assert name in joints, name
        assert joints[name].get('type') == 'revolute', name
        limit = joints[name].find('limit')
        assert limit is not None and limit.get('lower') is not None, name


def test_measured_and_default_locks_cover_the_rest(profile, joints):
    measured = tuple(profile['locked_joint_names'])
    defaults = profile['locked_joint_defaults']
    assert measured == BODY_MEASURED
    assert len(defaults) == 26

    actuated = {name for name, joint in joints.items()
                if joint.get('type') in ('revolute', 'continuous')}
    solved = set(profile['arm_joint_names'])
    locked = set(measured) | set(defaults)
    assert not solved & locked
    assert solved | locked == actuated
    assert len(solved) == 14 and len(locked) == 32 and len(actuated) == 46


def test_locked_defaults_are_inside_limits(profile, joints):
    for name, value in profile['locked_joint_defaults'].items():
        joint = joints[name]
        assert joint.get('type') in ('revolute', 'continuous'), name
        limit = joint.find('limit')
        if limit is None or limit.get('lower') is None:
            continue  # continuous wheel: no bound to check
        assert float(limit.get('lower')) <= value <= float(limit.get('upper')), name


def test_hands_are_parked_at_zero(profile):
    for name, value in profile['locked_joint_defaults'].items():
        if '_hand_' in name:
            assert value == 0.0, name


def test_palm_frames_are_the_urdf_hand_ee_links(profile, joints):
    assert 'left_hand_ee_link' in {j.find('child').get('link') for j in joints.values()}
    assert 'right_hand_ee_link' in {j.find('child').get('link') for j in joints.values()}
    for side in ('left', 'right'):
        pose = profile['palm_frames'][side]
        assert pose['position'] == [0.0, 0.0, 0.0]
        assert pose['orientation'] == [0.0, 0.0, 0.0, 1.0]


def test_session_profile_merges_measured_and_defaults(tmp_path):
    from motion.profile import session_profile

    now = 10_000_000_000
    feedback = {'arm_ns': now - 1_000_000,
                'locked_joints': {name: 0.0 for name in BODY_MEASURED}}
    path, directory = session_profile(str(PROFILE_PATH), feedback, now)
    try:
        data = json.loads(Path(path).read_text())
        assert len(data['locked_joints']) == 32
        assert all(data['locked_joints'][name] == 0.0 for name in BODY_MEASURED)
        assert Path(data['urdf_path']).is_file()
        assert data['baseline_sample_ns'] == feedback['arm_ns']
    finally:
        if directory:
            directory.cleanup()


def test_session_profile_rejects_stale_body_feedback():
    from motion.profile import session_profile

    now = 10_000_000_000
    feedback = {'arm_ns': now - 500_000_000,
                'locked_joints': {name: 0.0 for name in BODY_MEASURED}}
    with pytest.raises(ValueError, match='arm_feedback_stale'):
        session_profile(str(PROFILE_PATH), feedback, now)


def test_sanitized_urdf_drops_vendor_blocks():
    from motion.ik import sanitized_urdf

    text = sanitized_urdf(URDF_PATH)
    root = ET.fromstring(text)
    tags = {element.tag for element in root}
    assert 'ros2_control' not in tags
    assert 'mujoco' not in tags
    assert len(root.findall('joint')) == 93


@pytest.mark.parametrize('module', ['motion.kinematics', 'motion.visualization'])
def test_numeric_modules_import_without_pinocchio(module):
    __import__(module)


def test_numeric_self_test_when_pinocchio_is_available():
    pytest.importorskip('pinocchio')
    pytest.importorskip('casadi')
    import numpy as np

    from motion.profile import session_profile
    from motion.kinematics import IK

    now = 10_000_000_000
    feedback = {'arm_ns': now - 1_000_000,
                'locked_joints': {name: 0.0 for name in BODY_MEASURED}}
    path, directory = session_profile(str(PROFILE_PATH), feedback, now)
    solver = None
    try:
        solver = IK(path)
        assert solver.model.nq == 14
        result = solver.self_test(np.zeros(14))
        assert result['ready'] is True
        left, right = solver.palms(np.zeros(14))
        assert np.allclose(left[:3, 3], right[:3, 3] * [1, -1, 1], atol=.25)
    finally:
        if solver is not None and hasattr(solver, 'ik'):
            pass
        if directory:
            directory.cleanup()
