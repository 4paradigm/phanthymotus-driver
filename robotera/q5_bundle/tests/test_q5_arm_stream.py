"""Offline contract tests for the Q5 dual-arm executor.

No ROS, SDK or robot: a fake channel records what would be published and a fake
feedback source advances a manual monotonic clock. The tests pin the behaviours
teleop_control depends on - claim gate, one-step smoothing, command expiry,
envelope refusal, pause/resume and physical-confirmed handback.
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

from arm_stream import ARM_JOINT_NAMES, ArmStreamExecutor, LOCKED_JOINT_NAMES  # noqa: E402
from common.motion.envelope import IDENTITY  # noqa: E402
from common.motion.protocol import envelope  # noqa: E402

PROFILE = BUNDLE / 'motion' / 'q5_dual_arm.json'
TARGET = [0.2] + [0.0] * (len(ARM_JOINT_NAMES) - 1)


class Clock:
    def __init__(self):
        self.now = 1_000_000_000

    def __call__(self):
        return self.now

    def advance(self, ns):
        self.now += ns


class FakeChannel:
    def __init__(self):
        self.owner = None
        self.published = []
        self.fail = False

    def acquire(self, owner):
        if self.owner not in (None, owner):
            return False
        self.owner = owner
        return True

    def release(self, owner):
        if self.owner == owner:
            self.owner = None

    def publish(self, positions):
        if self.fail:
            return False
        self.published.append(dict(positions))
        return True


class FakeFeedback:
    def __init__(self, clock):
        self.clock = clock
        self.q = [0.0] * len(ARM_JOINT_NAMES)
        self.dq = [0.0] * len(ARM_JOINT_NAMES)
        self.stamp = clock() - 1_000_000
        self.fsm_state = 4
        self.fsm_fresh = True

    def sample(self):
        joints = dict(zip(ARM_JOINT_NAMES, self.q))
        joints.update({name: 0.0 for name in LOCKED_JOINT_NAMES})
        return {'joints': joints, 'velocities': dict(zip(ARM_JOINT_NAMES, self.dq)),
                'received_monotonic_ns': self.stamp}

    def fsm(self):
        return {'available': True, 'fresh': self.fsm_fresh, 'state': self.fsm_state}


def make():
    clock = Clock()
    channel = FakeChannel()
    feedback = FakeFeedback(clock)
    executor = ArmStreamExecutor(
        {'servo_position': True, 'live_enabled': True}, 'q5',
        channel=channel, sample=feedback.sample, fsm=feedback.fsm, clock=clock)
    executor.configure_profile(PROFILE)
    return clock, channel, feedback, executor


def claim(clock, feedback, executor):
    assert executor.dispatch('prepare_operator_session', {})['state'] == 'ready'
    result = executor.dispatch('claim', {})
    assert result['state'] == 'ready', result
    return result


def command(clock, executor, session, *, seq=0, values=TARGET, valid_ns=300_000_000):
    return envelope(
        {'boot_id': session['boot_id'], 'session_id': session['session_id'],
         'secret': session['secret']},
        seq=seq, source_seq=seq, mapping_epoch=0, generated_ns=clock(),
        valid_until_ns=clock() + valid_ns, mode='joint_position',
        values=values, dof=14, **executor.versions)


def envelope_record(clock, executor, packet):
    return {'schema': 'motus.motion.envelope/1',
            **{key: packet[key] for key in IDENTITY},
            'lower': [lo for lo, _ in executor.limits],
            'upper': [hi for _, hi in executor.limits],
            'measured_ns': clock() - 1_000_000}


def test_prepare_requires_active_fsm():
    clock, channel, feedback, executor = make()
    feedback.fsm_state = 3  # READY is not enough for live joint streaming
    result = executor.dispatch('prepare_operator_session', {})
    assert result['state'] == 'error' and result['code'] == 'q5_fsm_not_active'
    assert channel.owner is None


def test_claim_and_first_step_is_limited():
    clock, channel, feedback, executor = make()
    session = claim(clock, feedback, executor)
    assert channel.owner == 'teleop_control'

    packet = command(clock, executor, session)
    executor.install_motion_envelope(envelope_record(clock, executor, packet))
    assert executor.publish_joint_command(packet) is True

    clock.advance(10_000_000)
    feedback.stamp = clock()
    executor.tick()

    status = executor.status()
    assert status['state'] == 'active'
    assert status['applied_sequence'] == 0
    assert channel.published, 'no joint command was written'
    written = channel.published[-1]
    assert list(written) == list(ARM_JOINT_NAMES)
    # 120 ms filter would ask for 0.016 rad; the 1 rad/s slew limit caps the
    # first 10 ms step at 0.010 rad.
    assert written[ARM_JOINT_NAMES[0]] == pytest.approx(0.010, abs=1e-6)


def test_command_expiry_holds():
    clock, channel, feedback, executor = make()
    session = claim(clock, feedback, executor)
    packet = command(clock, executor, session, valid_ns=100_000_000)
    executor.install_motion_envelope(envelope_record(clock, executor, packet))
    executor.publish_joint_command(packet)

    clock.advance(10_000_000)
    feedback.stamp = clock()
    executor.tick()
    assert executor.status()['state'] == 'active'

    clock.advance(150_000_000)
    feedback.stamp = clock()
    executor.tick()
    status = executor.status()
    assert status['state'] == 'hold'
    assert status['reason'] == 'command_timeout'
    assert status['continuation_ready'] is True


def test_missing_envelope_is_refused():
    clock, channel, feedback, executor = make()
    session = claim(clock, feedback, executor)
    packet = command(clock, executor, session)
    with pytest.raises(ValueError, match='motion_envelope_unavailable'):
        executor.publish_joint_command(packet)
    status = executor.status()
    assert status['state'] == 'hold'
    assert status['reason'] == 'motion_envelope_unavailable'


def test_release_waits_for_stationary_feedback():
    clock, channel, feedback, executor = make()
    session = claim(clock, feedback, executor)
    packet = command(clock, executor, session)
    executor.install_motion_envelope(envelope_record(clock, executor, packet))
    executor.publish_joint_command(packet)
    clock.advance(10_000_000)
    feedback.stamp = clock()
    executor.tick()

    result = executor.dispatch('stop', {})
    assert result['state'] == 'holding'

    for _ in range(20):
        clock.advance(60_000_000)
        feedback.stamp = clock()
        executor.tick()
        release = executor.status()['release']
        if release['state'] == 'completed':
            break

    status = executor.status()
    release = status['release']
    assert release['state'] == 'completed'
    assert release['physical_confirmed'] is True
    assert release['authority_released'] is True
    assert status['state'] == 'idle'
    assert status['ownership_held'] is False
    assert channel.owner is None


def test_fsm_drop_holds_without_auto_resume():
    clock, channel, feedback, executor = make()
    claim(clock, feedback, executor)
    feedback.fsm_state = 3
    feedback.stamp = clock()
    executor.tick()
    status = executor.status()
    assert status['state'] == 'hold'
    assert status['reason'] == 'q5_fsm_not_active'


def test_pause_then_resume_rotates_the_session():
    clock, channel, feedback, executor = make()
    session = claim(clock, feedback, executor)
    paused = executor.dispatch('pause', {'session_id': session['session_id'],
                                         'secret': session['secret']})
    assert paused['state'] == 'hold'
    assert executor.status()['resume_ready'] is True

    clock.advance(100_000_000)
    feedback.stamp = clock()
    resumed = executor.dispatch('resume', {'session_id': session['session_id'],
                                          'secret': session['secret']})
    assert resumed['state'] == 'ready'
    assert resumed['session_id'] != session['session_id']
    assert executor.status()['state'] == 'ready'
