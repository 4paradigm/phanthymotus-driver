"""Stationary point schema and synthetic executor integration."""
import json
import threading
from types import SimpleNamespace

import pytest

from _point_test_helpers import Backend, setup
from directional_pointing import DirectionalPointing
from directional_stationary import DirectionalStationaryGuard
from low_state import LowStateSample


def test_stationary_schema_reserves_base_and_both_arms_and_preserves_point_stop_contract():
    backend = SimpleNamespace(config={}, kinematics=SimpleNamespace(
        solver_mode='bounded_ik', angular_tolerance_deg=3.,
        yaw_limits_deg=(-20., 20.), pitch_limits_deg=(-5., 25.)))
    card = DirectionalPointing(backend)
    tool = card.get_tool()
    schema = tool['inputSchema']
    assert schema['x-resource'] == ['arm_l', 'arm_r', 'base']
    assert '常规运控模式' in tool['description']
    assert 'torso_link' in tool['description']
    assert '左臂保持' in tool['description']
    assert '静止' in tool['description']
    assert schema['properties']['action']['enum'] == ['point', 'stop']
    assert schema['x-action-params']['point']['params'] == ['yaw_deg', 'pitch_deg', 'hold_s']
    assert schema['x-action-params']['stop']['required'] == ['action_id']
    assert schema['x-completion'] == {'actions': ['point'], 'timeout': 120}
    assert schema['x-hooks']['on_interrupt_all']['params'] == {'_interrupt_active': True}


def test_card_repeated_calls_have_independent_ids_starts_and_receipts(tmp_path):
    backend = Backend(str(tmp_path))
    notices = []
    done = threading.Event()

    def notify(ident, state, data, **kwargs):
        notices.append((ident, state, data))
        done.set()

    card = DirectionalPointing(backend, notify)
    try:
        for _ in range(2):
            done.clear()
            ticket = card.dispatch('point', {'yaw_deg': 20, 'pitch_deg': 20, 'hold_s': 1})
            assert ticket.get('state') == 'accepted', ticket
            assert done.wait(2)
            ident, state, result = notices[-1]
            assert (ident, state) == (ticket['action_id'], 'completed')
            assert result['left_max_error_rad'] == .0004
            assert len(json.dumps(result)) < 600
            stored = json.loads((tmp_path/(ident+'.json')).read_text())
            assert stored['result']['left_hold']['target_q_rad'] == [.1] * 5
        assert backend.calls == [[0.] * 5, [.1] * 5]
        assert notices[0][0] != notices[1][0]
    finally:
        card.stop()


def stationary_plant(tmp_path, monkeypatch):
    backend, arm, _, channel, stop, _, _, writes, advance = setup(tmp_path, monkeypatch)
    signals = dict(mode=0, vx=0., yaw_rate=0., publish_odom=True, leg_speed=0.)

    def lowstate_snapshot():
        now = arm.clock()
        motors = [SimpleNamespace(mode=1, q=0., dq=0.) for _ in range(13)]
        motors[3].q = motors[9].q = .4
        motors[3].dq = signals['leg_speed']
        return LowStateSample(SimpleNamespace(motor_state=motors), now//1_000_000, now, now)

    lowstate = SimpleNamespace(gaps=0, snapshot=lowstate_snapshot)
    guard = DirectionalStationaryGuard(lowstate, clock=lambda: arm.clock()/1e9,
                                      wall_clock=lambda: 1000.+arm.clock()/1e9)
    last = [None]

    def observe_base(check):
        now = arm.clock()
        if now != last[0]:
            guard.update_fsm({'fsm_id': 500, 'fsm_mode': signals['mode'], 'ts': 1000.+now/1e9})
            if signals['publish_odom']:
                guard.update_odom({'position': [0., 0., 0.], 'velocity': [signals['vx'], 0., 0.],
                                   'yaw_speed': signals['yaw_rate'], 'imu': {'rpy': [0., 0., 0.]}})
            last[0] = now
        return check()

    backend.stationary = lambda: observe_base(guard.check)
    backend.stationary_while_owned = lambda: observe_base(guard.check_execution)
    for _ in range(7):
        backend.stationary()
        advance(.1)
    assert backend.stationary()['stationary']
    return backend, arm, channel, stop, writes, signals, advance


def test_stationary_base_can_complete_point_and_hand_back(tmp_path, monkeypatch):
    backend, arm, channel, stop, writes, _, _ = stationary_plant(tmp_path, monkeypatch)
    phases = []
    backend.execute([.1, 0., 0., .1, 0.], .2, stop, lambda phase, q: phases.append(phase))
    assert 'moving' in phases and 'holding' in phases
    assert any(weight > 0. and q[5] > .05 for _, q, weight in writes)
    assert channel.closed and arm.status()['release']['authority_released']


@pytest.mark.parametrize('signal,value', [('vx', .4), ('yaw_rate', .2), ('mode', 1),
                                          ('publish_odom', False)])
def test_point_rejects_unconfirmed_stationarity_before_claim(tmp_path, monkeypatch, signal, value):
    backend, arm, _, _, writes, signals, advance = stationary_plant(tmp_path, monkeypatch)
    signals[signal] = value
    advance(.26 if signal == 'publish_odom' else .004)
    with pytest.raises(ValueError, match='directional_not_stationary:'):
        backend.plan([1., 0., 0.], .2)
    assert arm.session_id is None and not writes


def test_submode_change_while_channel_opens_cannot_claim(tmp_path, monkeypatch):
    backend, arm, channel, stop, writes, signals, advance = stationary_plant(tmp_path, monkeypatch)
    original_open = channel.open

    def open_during_transition():
        original_open()
        signals['mode'] = 1
        advance(.004)

    arm._channel_open = False
    monkeypatch.setattr(channel, 'open', open_during_transition)
    with pytest.raises((ValueError, RuntimeError), match='fsm_not_operational'):
        backend.execute([.1, 0., 0., .1, 0.], 1., stop, lambda *_: None)
    assert arm.session_id is None and channel.closed and not writes


def test_stationary_submode_transition_after_claim_can_complete(tmp_path, monkeypatch):
    backend, arm, channel, stop, writes, signals, _ = stationary_plant(tmp_path, monkeypatch)
    transition_times = []

    def observe(phase, q):
        if phase == 'moving' and not transition_times:
            signals['mode'] = 1
            transition_times.append(arm.clock())
        elif len(transition_times) == 1 and arm.clock() - transition_times[0] >= 2_050_000_000:
            signals['mode'] = 0
            transition_times.append(arm.clock())

    backend.execute([.1, 0., 0., .1, 0.], 2.4, stop, observe)
    assert len(transition_times) == 2
    assert any(transition_times[0] < t < transition_times[1] and weight > 0. for t, _, weight in writes)
    assert channel.closed and arm.status()['release']['handback_confirmed']


@pytest.mark.parametrize('signal,value,reason', [
    ('vx', .4, 'base_moving'), ('yaw_rate', .2, 'base_turning'), ('mode', 2, 'fsm_not_operational'),
    ('leg_speed', .3, 'legs_moving'), ('publish_odom', False, 'odometry_stale'),
])
def test_base_motion_or_feedback_loss_releases_point(tmp_path, monkeypatch, signal, value, reason):
    backend, arm, channel, stop, writes, signals, _ = stationary_plant(tmp_path, monkeypatch)
    transition = []

    def observe(phase, q):
        if phase == 'moving' and not transition:
            signals['mode'] = 1
            signals[signal] = value
            transition.append(len(writes))

    with pytest.raises((RuntimeError, ValueError), match='directional_not_stationary:' + reason) as failure:
        backend.execute([.1, 0., 0., .1, 0.], .2, stop, observe)
    assert transition
    evidence = failure.value.stationary_failure
    assert (evidence['fsm_id'], evidence['fsm_mode']) == (500, signals['mode'])
    assert evidence['stationary'] is False and evidence['reason'] == reason
    if signal != 'publish_odom':
        last_q = writes[transition[0]-1][1]
        assert all(q == last_q for _, q, _ in writes[transition[0]:])
    assert channel.closed and arm.status()['release']['authority_released']


def test_acp_error_saves_mode_and_motion_evidence_after_handback(tmp_path, monkeypatch):
    backend, arm, channel, _, _, signals, advance = stationary_plant(tmp_path, monkeypatch)
    backend.config['receipt_directory'] = str(tmp_path)
    original_execute = backend.execute

    def execute_with_base_motion(target, hold, stop_event, observe, **kwargs):
        def observe_and_move(phase, q):
            observe(phase, q)
            if phase == 'moving':
                signals.update(mode=1, vx=.4)

        monkeypatch.setattr(stop_event, 'wait', advance)
        return original_execute(target, hold, stop_event, observe_and_move, **kwargs)

    monkeypatch.setattr(backend, 'execute', execute_with_base_motion)
    terminals = []
    done = threading.Event()

    def notify(ident, state, data, **kwargs):
        terminals.append((ident, state))
        done.set()

    card = DirectionalPointing(backend, notify)
    try:
        ticket = card.dispatch('point', {'yaw_deg': 0, 'pitch_deg': 0, 'hold_s': 1})
        assert ticket.get('state') == 'accepted', ticket
        assert done.wait(3) and terminals == [(ticket['action_id'], 'error')]
        saved = json.loads((tmp_path / (ticket['action_id'] + '.json')).read_text())['result']
        observed = saved['stationary_failure']
        assert (observed['fsm_id'], observed['fsm_mode'], observed['reason']) == (500, 1, 'base_moving')
        assert observed['speed_m_s'] == .4
        assert not saved['pointing_completed'] and saved['motion_outcome']['handback_completed']
        assert channel.closed and arm.status()['release']['handback_confirmed']
    finally:
        card.stop()


@pytest.mark.parametrize('phase', ['planning', 'claim', 'first_hold'])
def test_moving_arms_can_enter_point_with_gradual_authority(tmp_path, monkeypatch, phase):
    backend, arm, sample, channel, stop, _, _, writes, _ = setup(tmp_path, monkeypatch)
    original_publish = channel.publish_point_position

    def publish(q, *, weight):
        # Synthetic motor feedback settles when the test controller has authority.
        # This tests sequencing, not the physical settling dynamics of walking.
        if weight > 0.:
            sample['dq'][:] = [0.] * 10
        return original_publish(q, weight=weight)

    monkeypatch.setattr(channel, 'publish_point_position', publish)
    if phase == 'planning':
        sample['dq'][1] = .1
        began = arm.clock()
        monkeypatch.setattr(backend.kinematics, 'solve',
                            lambda direction, *, start_q5, left_q5=None: list(start_q5))
        backend.plan([1., 0., 0.], .2)
        assert arm.clock() == began and not writes
    elif phase == 'claim':
        original = arm._claim

        def claim(**kwargs):
            lease = original(**kwargs)
            sample['dq'][1] = .1
            return lease

        monkeypatch.setattr(arm, '_claim', claim)
    else:
        original = backend.motion.solver.joint_envelope

        def proof(*args):
            bounds = original(*args)
            sample['dq'][1] = .1
            return bounds

        monkeypatch.setattr(backend.motion.solver, 'joint_envelope', proof)
    backend.execute([.1, 0., 0., .1, 0.], .2, stop, lambda *_: None)
    first_positive = next((q, weight) for _, q, weight in writes if weight > 0.)
    assert first_positive[0] == [0.] * 10
    assert 0. < first_positive[1] < .01
    assert max(weight for _, _, weight in writes) == 1.
    assert channel.closed and arm.status()['release']['authority_released']


def test_moving_arm_plan_still_requires_fresh_joint_feedback(tmp_path, monkeypatch):
    backend, arm, sample, channel, _, _, _, writes, _ = setup(tmp_path, monkeypatch)
    sample['dq'][1] = .1
    sample['arm_ns'] = arm.clock()-201_000_000
    with pytest.raises(ValueError, match='arm_feedback_stale'):
        backend.plan([1., 0., 0.], .2)
    assert arm.session_id is None and not writes and not channel.closed


def test_stop_before_moving_arm_claim_has_no_output(tmp_path, monkeypatch):
    backend, arm, sample, channel, stop, _, _, writes, _ = setup(tmp_path, monkeypatch)
    sample['dq'][1] = .1
    stop.set()
    with pytest.raises(RuntimeError, match='^cancelled$'):
        backend.execute([.1, 0., 0., .1, 0.], .2, stop, lambda *_: None)
    assert arm.session_id is None and not writes and not channel.closed
