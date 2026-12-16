"""Offline contract tests for the Q5 motion coordinator.

The executor and the numerical child are replaced with doubles, so this pins the
dimensions and the envelope decisions without Pinocchio or hardware.
"""

from __future__ import annotations

import sys
from pathlib import Path

import pytest

BUNDLE = Path(__file__).resolve().parents[1]
DRIVER = BUNDLE.parents[1]
for path in (BUNDLE, DRIVER):
    if str(path) not in sys.path:
        sys.path.insert(0, str(path))

from common.motion.protocol import envelope  # noqa: E402
from motion.ik import ARM_JOINT_NAMES  # noqa: E402
from motion_control import MotionControl  # noqa: E402

DOF = len(ARM_JOINT_NAMES)
IDENTITY_POSE = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0]
EEF_VALUES = IDENTITY_POSE * 2
SECRET = 'ab' * 32


class Clock:
    def __init__(self):
        self.now = 5_000_000_000

    def __call__(self):
        return self.now


class Gate:
    def __init__(self, clock):
        self.clock = clock
        self.session_id = 'session-1'
        self.secret = SECRET
        self.boot_id = 'boot-1'
        self.seq = -1
        self.holds = []
        self.feedback_ns = clock()

    def status(self):
        return {'state': 'ready', 'feedback': {'q': [0.0] * DOF, 'dq': [0.0] * DOF,
                                               'arm_ns': self.feedback_ns},
                'commanded_q': None, 'session_id': self.session_id,
                'boot_id': self.boot_id, 'secret': self.secret}

    def hold(self, reason, *, recoverable=False):
        self.holds.append((reason, recoverable))
        return self.status()


class FakeExecutor:
    def __init__(self, clock):
        self.cfg = {}
        self.ns = 'q5'
        self.gate = Gate(clock)
        self.profile_sha256 = 'cal'
        self.published = []
        self.envelopes = []

    def start(self):
        pass

    def configure_profile(self, path, velocity=1.0, *, expected_sha256=None):
        self.cfg['calibration_path'] = path

    def info(self):
        return {'state': 'ready', **self.gate.status()}

    def dispatch(self, action, args):
        return {'state': 'ready', 'session_id': self.gate.session_id,
                'secret': self.gate.secret, 'boot_id': self.gate.boot_id}

    def install_motion_envelope(self, record):
        self.envelopes.append(record)

    def publish_joint_command(self, command):
        self.published.append(command)


class FakeSolver:
    def __init__(self, clock, lower=-2.8, upper=2.8):
        self.profile = {'urdf_sha256': 'model', 'torso_frame': 'waist_yaw_link',
                        'arm_joint_names': list(ARM_JOINT_NAMES)}
        self.profile_sha256 = 'cal'
        self.lower = [lower] * DOF
        self.upper = [upper] * DOF
        self.velocity = 1.0
        self.last_ms = 1.0
        self.last_envelope = {'lower': self.lower, 'upper': self.upper,
                              'measured_ns': clock() - 1_000_000}
        self.calls = 0

    def solve_frame(self, body, state, generation):
        self.calls += 1
        return [0.0] * DOF

    def render(self, state, output, hardware, generation):
        return {'poses': [IDENTITY_POSE, IDENTITY_POSE],
                'visualization': {'available': True, 'mapping_epoch': 0,
                                  'ik': [[[0, 0, 0]]], 'alignment': {'state': 'ready',
                                                                    'ready': True}}}

    def self_test(self, q):
        return {'ready': True}

    def close(self):
        pass

    def interrupt(self):
        pass


def make(*, lower=-2.8, upper=2.8):
    clock = Clock()
    executor = FakeExecutor(clock)
    motion = MotionControl({'calibration_path': 'unused.json',
                            'joint_velocity_rad_s': 1.0}, executor)
    motion.solver = FakeSolver(clock, lower=lower, upper=upper)
    motion._live_session = executor.gate.session_id
    return clock, executor, motion


def packet(clock, motion, *, seq=0, values=EEF_VALUES, valid_ns=300_000_000):
    return envelope({'boot_id': 'boot-1', 'session_id': 'session-1', 'secret': SECRET},
                    seq=seq, source_seq=seq, mapping_epoch=0, generated_ns=clock(),
                    valid_until_ns=clock() + valid_ns, mode='eef_pose', values=values,
                    dof=DOF, **motion.versions)


def test_control_interfaces_are_fourteen_dimensional():
    _, _, motion = make()
    eef = motion.control_interface('eef_pose')
    joints = motion.control_interface('joint_position')
    assert eef['dof'] == 14 and eef['effector_ids'] == ['left', 'right']
    assert [group['count'] for group in eef['groups']] == [7, 7]
    assert [group['offset'] for group in eef['groups']] == [0, 7]
    assert joints['dof'] == 14 and joints['joint_names'] == list(ARM_JOINT_NAMES)
    assert len(joints['limits']['lower']) == len(joints['limits']['upper']) == 14
    assert joints['rate']['watchdog_ms'] == 300


def test_latest_eef_target_becomes_one_joint_command():
    clock, executor, motion = make()
    assert motion.receive_eef(packet(clock, motion)) is True
    assert motion.process_latest() is True

    assert len(executor.envelopes) == 1
    assert len(executor.published) == 1
    command = executor.published[0]
    assert command['mode'] == 'joint_position' and command['dof'] == 14
    assert len(command['values']) == 14
    assert motion._decision['state'] == 'target_published'
    assert motion._snapshot['poses'] == [IDENTITY_POSE, IDENTITY_POSE]


def test_expired_eef_is_rejected_without_publishing():
    clock, executor, motion = make()
    stale = envelope({'boot_id': 'boot-1', 'session_id': 'session-1',
                      'secret': SECRET},
                     seq=0, source_seq=0, mapping_epoch=0,
                     generated_ns=clock() - 400_000_000,
                     valid_until_ns=clock() - 100_000_000, mode='eef_pose',
                     values=EEF_VALUES, dof=DOF, **motion.versions)
    with pytest.raises(ValueError, match='command_expired'):
        motion.receive_eef(stale)
    assert executor.published == []


def test_stale_arm_feedback_holds_the_decision():
    clock, executor, motion = make()
    motion.receive_eef(packet(clock, motion))
    executor.gate.feedback_ns = clock() - 300_000_000
    assert motion.process_latest() is False
    assert motion._decision['state'] == 'hold'
    assert motion._decision['reason'] == 'arm_feedback_stale'
    assert executor.gate.holds == [('ik_recoverable', True)]
    assert executor.published == []


def test_envelope_that_excludes_the_measured_start_is_rejected():
    clock, executor, motion = make(lower=0.5, upper=1.0)
    motion.receive_eef(packet(clock, motion))
    assert motion.process_latest() is False
    assert motion._decision['state'] == 'rejected'
    assert motion._decision['reason'] == 'motion_envelope_stale_start'
    assert executor.published == []


def test_joint_command_reuses_the_eef_deadline():
    clock, executor, motion = make()
    sent = packet(clock, motion)
    motion.receive_eef(sent)
    motion.process_latest()
    assert executor.published[0]['valid_until_ns'] == sent['valid_until_ns']
