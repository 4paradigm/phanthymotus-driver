"""Wrist trim and grasp regressions at mock hardware tick boundaries."""
import time

import numpy as np
import pytest

from agilex.piper import teleop_control as pad
from test_piper_teleop_control import DUAL, _StepGate, _arm_settled_pair, _make_hw_env, _wait_info


@pytest.fixture
def session(monkeypatch):
    env = _make_hw_env(monkeypatch, {'hardware_gripper_enabled': True, 'hardware_rate_hz': 20})
    env.sdk.gripper_enabled = True
    env.sdk.width = 51.2
    env.gate = _StepGate(monkeypatch, env.card)
    try:
        env.feed(False)
        env.bundle.dispatch(pad.NAME, dict(action='arm', workspace_clear=True, take_control=True))
        env.gate.wait_boundary()
        yield env
    finally:
        env.cleanup()


def test_cross_reverses_last_submission_not_half_width(session):
    env = session
    env.sdk.follow = False
    for key in ('cross', 'cross', 'square', 'cross', 'circle', 'cross'):
        env.feed(True, buttons_override={key: True})
        env.gate.step(2)
        env.feed(False)
        env.gate.step()
    assert [c[1] for c in env.sdk.calls if c[0] == 'gripper'] == [0, 70000, 0, 70000, 70000, 0]
    assert env.card.snapshot_info()['gripper_mm'] == 51.2
    assert env.card.snapshot_info()['gripper_closed'] is False


@pytest.mark.parametrize('sign', [-1, 1])
def test_wrist_only_slew_cap_pivot_release_and_resume(session, sign):
    env = session
    start = env.sdk.raw
    env.feed(True)
    for _ in range(20):
        out = env.feed(True, {'dpad_y': sign}, boost=True)
        assert out['wrist_direction'] == sign and not out['boost_active']
        env.gate.step()
    targets = [c[1] for c in env.sdk.calls if c[0] == 'joints']
    assert len(targets) == 20 and all(q[:5] == start[:5] for q in targets)
    increments = sign * np.diff([start[5]] + [q[5] for q in targets])
    assert 0 < increments[0] < 500 and max(increments) == 500
    fk = env.card._kin.fk_and_jacobian
    p, rot, _ = fk(np.radians(np.array(env.sdk.raw) / 1000))
    assert np.allclose(p, fk(np.radians(np.array(start) / 1000))[0])
    assert np.allclose(rot, env.card._target_rot)
    final = env.sdk.raw
    assert env.feed(True)['input_state'] == 'release_required'
    env.gate.step()
    assert env.card.snapshot_info()['recent_events'][-1]['event'] == 'release_hold'
    assert env.feed(True, {'ly': 1})['input_state'] == 'release_required'
    env.gate.step()
    assert env.sdk.raw == final
    env.feed(False)
    env.gate.step()
    env.feed(True, {'ly': .5})
    env.gate.step()
    assert env.sdk.raw != final
    assert max(abs(a - b) for a, b in zip(env.sdk.raw, final)) <= 1500


@pytest.mark.parametrize('sign', [-1, 1])
def test_soft_edge_clips_and_retreats(session, sign):
    env = session
    env.sdk.raw = (*env.sdk.raw[:5], sign * 117900)
    env.feed(True)
    env.feed(True, {'dpad_y': sign})
    env.gate.step(3)
    assert env.sdk.raw[5] == sign * 118000
    assert env.card.snapshot_info()['limited_joints'] == ['J6']
    env.feed(False)
    env.gate.step()
    env.feed(True)
    env.feed(True, {'dpad_y': -sign})
    env.gate.step()
    assert sign * env.sdk.raw[5] < 118000


def test_preheld_diagonal_reversal_and_mixed_inputs_block(session):
    env = session
    assert env.feed(True, {'dpad_y': 1})['input_state'] == 'release_required'
    assert env.feed(False, {'dpad_y': 1})['input_state'] == 'release_required'
    assert env.feed(True, {'dpad_y': 1})['input_state'] == 'release_required'
    for extra, keys in [({'lx': .2}, {}), ({'dpad_x': 1}, {}), ({'l2': 1}, {}),
                        ({}, {'cross': True}), ({}, {'r1': True})]:
        env.feed(False)
        env.feed(True)
        assert env.feed(True, {'dpad_y': 1, **extra}, keys)['input_state'] == 'release_required'
        env.gate.step()
    env.feed(False)
    env.feed(True, {'ly': .5})
    env.feed(True)
    assert env.feed(True, {'dpad_y': 1})['input_state'] == 'release_required'
    env.feed(False)
    env.feed(True)
    env.feed(True, {'dpad_y': 1})
    assert env.feed(True, {'dpad_y': -1})['input_state'] == 'release_required'
    env.gate.step()
    assert not env.sdk.calls


def test_wrist_release_during_conversion_invalidates_target(session, monkeypatch):
    env = session
    step = env.card._wrist_step

    def interrupt(*args):
        result = step(*args)
        env.feed(False)
        return result

    monkeypatch.setattr(env.card, '_wrist_step', interrupt)
    env.feed(True)
    env.feed(True, {'dpad_y': 1})
    env.gate.step()
    assert not env.sdk.calls and env.card.snapshot_info()['wrist_direction'] == 0


@pytest.mark.parametrize('start,sign,expected', [
    (119000, 1, 119000), (119000, -1, 118714),
    (-119000, -1, -119000), (-119000, 1, -118714),
])
def test_outside_soft_margin_only_retreats(session, start, sign, expected):
    env = session
    env.sdk.raw = (*env.sdk.raw[:5], start)
    env.feed(True)
    env.feed(True, {'dpad_y': sign})
    env.gate.step()
    assert env.sdk.raw[5] == expected


def test_step_lead_and_pivot_checks_apply_to_wrist(session, monkeypatch):
    env = session
    env.sdk.follow = False
    env.card.max_hw_step_deg = .1
    env.card.max_lead_deg = .2
    env.feed(True)
    env.feed(True, {'dpad_y': 1})
    env.gate.step(4)
    assert [c[1][5] for c in env.sdk.calls if c[0] == 'joints'] == [100, 200]
    env.sdk.raw = (*env.sdk.raw[:5], 200)
    monkeypatch.setattr(pad, 'follows_pivot', lambda *args: False)
    env.gate.step()
    assert env.card.snapshot_info()['guards'] == ['path_guard']
    assert env.card.snapshot_info()['applied_frames'] == 2


def test_switching_deadman_cannot_continue_single_wrist(session):
    env = session
    env.feed(True)
    env.feed(True, {'dpad_y': 1})
    env.gate.step()
    held = env.sdk.raw
    assert held[5] > 0
    assert env.feed(True, {'dpad_y': 1}, {'l1': False, 'r1': True})['input_state'] == 'release_required'
    env.gate.step()
    assert env.sdk.raw == held


@pytest.mark.parametrize('reason', ['stale', 'disconnected', 'ps_stop'])
def test_wrist_fault_latches_even_before_next_tick(session, reason):
    env = session
    env.feed(True)
    env.feed(True, {'dpad_y': -1})
    env.gate.step()
    held = env.sdk.raw
    if reason == 'stale':
        env.clock.return_value += pad.MAX_AGE + 1
    else:
        env.feed(False, buttons_override={'ps': reason == 'ps_stop'}, connected=reason != 'disconnected')
    env.feed(False)
    env.gate.release()
    end = _wait_info(env, lambda state: state['hardware_state'] == 'disarmed')
    assert end['hardware_reason'] == reason
    assert end['hold_submitted'] and end['wrist_direction'] == 0
    assert env.sdk.raw == held


def test_release_during_mode_selection_prevents_joint_submission(session, monkeypatch):
    env = session
    original = env.sdk.MotionCtrl_2

    def release(*args):
        original(*args)
        env.feed(False)

    monkeypatch.setattr(env.sdk, 'MotionCtrl_2', release)
    start = env.sdk.raw
    env.feed(True)
    env.feed(True, {'dpad_y': 1})
    env.gate.release()
    end = _wait_info(env, lambda state: state['hardware_state'] == 'disarmed')
    assert end['hardware_reason'] == 'deadman_released_during_submission'
    assert end['hold_submitted']
    assert [c[1] for c in env.sdk.calls if c[0] == 'joints'] == [start]


def test_right_trim_stop_cancels_both_without_left_motion(monkeypatch):
    wall = [time.time()]
    monkeypatch.setattr(time, 'time', lambda: wall[0])
    env = _make_hw_env(monkeypatch, DUAL)
    try:
        _, right = _arm_settled_pair(monkeypatch, env, wall)
        keys = {'l1': False, 'r1': True}
        env.feed(True, {}, keys)
        env.feed(True, {'dpad_y': -1}, keys)
        right.step(2)
        assert env.card.right.runtime.driver.arm.raw[5] < 0 and not env.sdk.calls
        env.bundle.dispatch('arm_control', {'action': 'stop_motion'})
        info = _wait_info(env, lambda r: all(a['hardware_state'] == 'disarmed' for a in r['arms'].values()))
        assert info['arms']['right']['hold_submitted'] and not info['arms']['left']['applied_frames']
        assert all(a['wrist_direction'] == 0 for a in info['arms'].values())
    finally:
        env.cleanup()
