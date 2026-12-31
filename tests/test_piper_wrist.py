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


def test_arm_tilt_config_and_diagonal_speed():
    assert pad.TeleopControl(None, {}).rotation_frame == 'base'
    for bad in ('camera', 'tool'):
        with pytest.raises(ValueError, match='rotation_frame'):
            pad.TeleopControl(None, {'teleop_control': {'rotation_frame': bad}})
    roll = (.01, .02, .03, .35, 0., 0.)
    assert pad._arm_request(roll, 45.0, .35) == roll
    # Right-hand rule in the J1 vertical arm plane (J1=0 forward, J1=45 left):
    # pulling RY down (-1) pitches tool +Z toward base -Z; pushing RX right (+1) tilts to arm right (-u_t).
    kin = pad._PiperKinematics()
    for j1 in (0.0, 45.0):
        _, rot, _ = kin.fk_and_jacobian(np.radians([j1, 60.0, -45.0, 0.0, 40.0, 30.0]))
        u_t = np.array([-np.sin(np.radians(j1)), np.cos(np.radians(j1)), 0.0])
        w_down = np.asarray(pad._arm_request((0., 0., 0., 0., -.35, 0.), j1, .35)[3:])
        w_right = np.asarray(pad._arm_request((0., 0., 0., 0., 0., .35), j1, .35)[3:])
        assert float(np.cross(w_down, rot[:, 2]) @ np.array([0., 0., -1.])) > 0.1
        assert float(np.cross(w_right, rot[:, 2]) @ (-u_t)) > 0.1
    request = pad._arm_request((*roll[:3], 0., .35, .35), 90.0, .35)
    assert request[:3] == roll[:3]
    assert np.linalg.norm(request[3:]) == pytest.approx(.35)
    limited = pad._slew_twist((0.,) * 6, request, .05, 1., 1., vector_rotation=True)
    # At J1=90 deg: u_r=[0,1,0], u_t=[-1,0,0]; (-ry)*u_t + (-rx)*u_r = [+1, -1, 0] / sqrt(2)
    assert np.allclose(limited[3:], np.array([1.0, -1.0, 0.0]) * .05 / np.sqrt(2))


@pytest.mark.parametrize('axis,sign', [('rx', 1), ('rx', -1), ('ry', 1), ('ry', -1)])
def test_arm_tilt_worker_uses_measured_axes_and_requires_release(monkeypatch, axis, sign):
    from agilex.piper.teleop_kinematics import MAX_ORIENT_TIP_SPEED_M_S, _log_so3

    env = _make_hw_env(monkeypatch, {'rotation_frame': 'arm', 'hardware_rate_hz': 20})
    try:
        gate = _StepGate(monkeypatch, env.card)
        env.feed(False)
        env.bundle.dispatch(pad.NAME, dict(action='arm', workspace_clear=True, take_control=True))
        gate.wait_boundary()
        fk_w = env.card._kin._fk_wrist_and_tip
        prev_pos, start, w0, _, _ = fk_w(np.radians(np.array(env.sdk.raw) / 1000))
        j1 = env.sdk.raw[0] / 1000.0
        u_r = np.array([np.cos(np.radians(j1)), np.sin(np.radians(j1)), 0.0])
        u_t = np.array([-u_r[1], u_r[0], 0.0])
        expected = (-sign * u_r) if axis == 'rx' else (-sign * u_t)
        for _ in range(10):
            env.feed(True, {axis: sign})
            gate.step()
            pos, rot, w_pos, _, _ = fk_w(np.radians(np.array(env.sdk.raw) / 1000))
            assert np.linalg.norm(pos - prev_pos) <= MAX_ORIENT_TIP_SPEED_M_S * 0.05 + 5.5e-4
            assert np.linalg.norm(w_pos - w0) < 0.02
            prev_pos = pos
        assert float(_log_so3(rot @ start.T) @ expected) > .10
        assert np.allclose(env.card._target_pos, prev_pos)
        for _ in range(3):
            env.feed(True, {'ly': 1})
            gate.step()
            pos, _, _, _, _ = fk_w(np.radians(np.array(env.sdk.raw) / 1000))
        assert pos[0] > prev_pos[0] + 0.002
        assert 'path_guard' not in env.card.snapshot_info()['guards']
        assert env.card.snapshot_info()['rotation_frame'] == 'arm'
        conflict = env.feed(True, {'rx': 1, 'dpad_x': -1})
        assert conflict['input_error'] == 'mixed_rotation_frames'
        gate.step()
        assert env.feed(True, {'ry': 1})['input_state'] == 'release_required'
        assert env.feed(False)['input_state'] == 'ready'
        assert env.card.snapshot_info()['recent_events'][-1]['event'] == 'release_hold'
    finally:
        env.cleanup()


def test_arm_tilt_rounding_nudge_and_dpad_roll_flag_separation(monkeypatch):
    import math
    from agilex.piper.teleop_kinematics import _soft_bounds_rad, workspace_margins, workspace_violation

    env = _make_hw_env(monkeypatch, {'rotation_frame': 'arm', 'hardware_rate_hz': 20})
    try:
        gate = _StepGate(monkeypatch, env.card)
        start = (-3.2, 2.68, -42.99, 6.23, 66.72, -3.65)
        env.sdk.raw = tuple(round(v * 1000) for v in start)
        env.feed(False)
        env.bundle.dispatch(pad.NAME, dict(action='arm', workspace_clear=True, take_control=True))
        gate.wait_boundary()
        fk = env.card._kin.fk_and_jacobian
        p0, r0, _ = fk(np.radians(start))
        bm = workspace_margins(p0, **env.card.workspace)
        assert bm['base_guard'] < 0.0
        lo, hi = _soft_bounds_rad(env.card.bounds, env.card.joint_margin_deg)
        lo_deg, hi_deg = np.degrees(lo), np.degrees(hi)
        req = pad._arm_request((0.0, 0.0, 0.0, 0.0, 0.35, 0.0), start[0], 0.35)
        vel = pad._slew_twist((0.0,) * 6, req, 0.05, 0.6, 2.0, vector_rotation=True)
        qn, *_ = env.card._kin.step(np.radians(start), p0, r0, vel, 0.05, lo, hi,
                                    tool_tilt=False, max_step_rad=math.radians(1.5), **env.card.workspace)
        raw_cl, _ = pad._coordinated_target(np.degrees(qn), start, start, env.card.bounds, 1.5, 4.0)
        raw_p, _, _ = fk(np.radians(raw_cl))
        assert workspace_violation(bm, workspace_margins(raw_p, **env.card.workspace)) == 'base_guard'
        nudged, p_ok, _, wv = pad._nudge_workspace_rounding(
            env.card._kin, raw_cl, start, start, env.card.bounds, 1.5, 4.0, lo_deg, hi_deg, bm, env.card.workspace)
        assert wv is None and nudged != raw_cl
        assert workspace_margins(p_ok, **env.card.workspace)['base_guard'] >= bm['base_guard'] - 1e-10

        env.feed(True, {'ry': 1})
        assert env.card._tool_tilt is True
        gate.step()
        assert env.card.snapshot_info()['applied_frames'] == 1
        assert 'base_guard' not in env.card.snapshot_info()['guards']
        env.feed(True)
        assert env.card._tool_tilt is True  # preserve vector ramp-down after releasing right stick
        gate.step()
        env.feed(True, {'dpad_x': 1})
        assert env.card._tool_tilt is False
        env.feed(True)
        assert env.card._tool_tilt is False  # D-Pad X ramp-down stays base-frame 3-DoF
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
