"""Offline coverage for the built-in choreography and its shared owner."""

import pytest

from test_g1_trajectory import clocked_api_rig
from dance import DanceCard, build_dance
from playback_speed import PlaybackSpeedCard, ReplayTempo, recording_speed_bounds


@pytest.mark.parametrize('confirmation', [
    {}, {'workspace_clear': True}, {'take_control': True},
    {'workspace_clear': False, 'take_control': True},
    {'workspace_clear': True, 'take_control': 'true'},
    {'workspace_clear': 1, 'take_control': True},
])
def test_dance_rejects_unconfirmed_play_before_contacting_trajectory(confirmation):
    from types import SimpleNamespace
    called = []
    trajectory = SimpleNamespace(play=lambda *a, **k: called.append(a))
    card = DanceCard(SimpleNamespace(trajectory=trajectory), None)
    assert card.get_tool()['inputSchema']['x-is-dangerous'] is True
    result = card.dispatch('play', confirmation)
    assert result['code'].startswith('user_confirmation_required')
    assert not called
    assert card._action_id is None


@pytest.mark.parametrize('cancel', [False, True])
def test_dance_finishes_or_stops_and_releases_arms(tmp_path, monkeypatch, cancel):
    control, arm, sample, channel, teleop_events, done, ticker, _ = clocked_api_rig(tmp_path, monkeypatch)
    try:
        dance_events = []
        card = DanceCard(control, lambda *event: dance_events.append(event))
        speed_card = PlaybackSpeedCard(control)
        assert card.start() == speed_card.start() == {'state': 'ready'}
        for verb in ('start', 'info'):
            assert card.dispatch(verb, {}) == {'state': 'ready'}
            assert speed_card.dispatch(verb, {})['state'] == 'ready'
        assert speed_card.stop() == speed_card.dispatch('stop', {}) == {'state': 'idle'}
        assert card.stop()['state'] == card.dispatch('stop', {})['state'] == 'idle'
        assert not dance_events and card._action_id is None
        assert card.dispatch('play', {'workspace_clear': True, 'take_control': True})['code'] == 'stop_teleop_before_replay'
        control.stop()
        channel.positions.clear()
        arm._fsm['fsm_mode'] = 1
        assert card.dispatch('play', {'workspace_clear': True, 'take_control': True})['code'] == 'dance_requires_stable_standing'
        assert not channel.positions
        arm._fsm['fsm_mode'] = 0
        preset = build_dance(arm)
        frames = preset['frames']
        assert preset['duration_ns'] == 40_000_000_000
        assert frames[0]['target_q'] == frames[-1]['target_q']
        assert len(frames) == 2_001
        assert max(abs(a - b) for before, after in zip(frames, frames[1:])
                   for a, b in zip(before['target_q'], after['target_q'])) <= arm.velocity * .02
        sample['q'] = frames[0]['target_q']

        writes = []
        write_replay = arm.write_replay

        def write(command):
            write_replay(command)
            writes.append(command['values'])
            if cancel and len(writes) == 100:
                assert card.dispatch('stop', {})['status'] == 'stopping'

        monkeypatch.setattr(arm, 'write_replay', write)
        started = card.dispatch('play', {'workspace_clear': True, 'take_control': True})
        assert started['status'] == 'running', started
        control.trajectory.thread.join(5)
        action_id = started['action_id']
        outcome = card.dispatch('action_status', {'action_id': action_id})
        status = 'cancelled' if cancel else 'completed'
        assert outcome['status'] == status, outcome
        assert outcome['result']['stop']['authority_released']
        assert writes == [frame['target_q'] for frame in (frames[:100] if cancel else frames)]
        assert dance_events == [(action_id, status, outcome['result'])]
        assert not teleop_events

        control.trajectory.last_action = {'action_id': 'other-run', 'status': 'running'}
        control.trajectory.cancel.clear()
        assert card.dispatch('stop', {}) == {'status': 'idle', 'state': 'idle'}
        assert not control.trajectory.cancel.is_set()
    finally:
        control.trajectory.stop()
        done.set()
        ticker.join(1)


def test_tempo_changes_without_jumping_in_the_middle_of_a_ramp():
    tempo = ReplayTempo(0, 1.1)
    tempo.set_speed(.5, lambda: 1_000_000_000)
    before = tempo.position(1_100_000_000)
    changed = tempo.set_speed(1.5, lambda: 1_100_000_000)
    assert changed['current_speed_scale'] == pytest.approx(.8)
    assert changed['speed_scale'] == 1.1
    assert tempo.position(1_100_000_000) == before
    assert tempo.status(2_000_000_000)['current_speed_scale'] == 1.1


def test_adjust_live_dance_without_restarting_or_changing_joint_targets(tmp_path, monkeypatch):
    control, arm, sample, _, _, done, ticker, _ = clocked_api_rig(tmp_path, monkeypatch)
    try:
        control.stop()
        arm._fsm['fsm_mode'] = 0
        dancer = DanceCard(control, lambda *_: None)
        speed = PlaybackSpeedCard(control)
        expected = [frame['target_q'] for frame in build_dance(arm)['frames']]
        sample['q'] = expected[0]
        assert speed.dispatch('set_speed', {'speed_scale': .5})['code'] == 'no_adjustable_replay'
        assert speed.dispatch('set_speed', {'speed_scale': True})['code'] == 'invalid_speed_scale'

        writes = []
        sdk_write = arm.write_replay

        def write(command):
            sdk_write(command)
            if control.trajectory.last_action['phase'] != 'replaying':
                return
            writes.append((control.clock(), command['values']))
            if len(writes) == 101:
                assert speed.dispatch('set_speed', {'speed_scale': .5})['speed_scale'] == .5
            if len(writes) == 201:
                reply = speed.dispatch('set_speed', {'speed_scale': 1.5})
                assert 1 < reply['speed_scale'] == reply['max_speed_scale'] < 1.5

        monkeypatch.setattr(arm, 'write_replay', write)
        started = dancer.dispatch('play', {'workspace_clear': True, 'take_control': True})
        assert started['status'] == 'running', started
        control.trajectory.thread.join(5)
        result = dancer.dispatch('action_status', {'action_id': started['action_id']})
        assert result['status'] == 'completed', result
        assert [q for _, q in writes] == expected
        assert (writes[200][0] - writes[120][0]) / 1e9 == pytest.approx(3.2, abs=.001)
        assert (writes[400][0] - writes[300][0]) / 1e9 < 2.
        for (t0, q0), (t1, q1) in zip(writes, writes[1:]):
            assert max(abs(a - b) for a, b in zip(q0, q1)) <= arm.velocity * (t1 - t0) / 1e9
        assert not speed.dispatch('info', {})['active']
    finally:
        control.trajectory.stop()
        done.set()
        ticker.join(1)


@pytest.mark.parametrize('preset,scale', [('1.5x', 1.5), ('2x', 2.)])
def test_speed_preset_applies_to_normal_recording_play(tmp_path, monkeypatch, preset, scale):
    control, arm, sample, _, _, done, ticker, _ = clocked_api_rig(tmp_path, monkeypatch)
    try:
        control.stop()
        speed = PlaybackSpeedCard(control)
        trajectory = control.trajectory
        frames = [{'kind': 'target', 't_ns': i * 20_000_000, 'target_q': [i * .004] * 10,
                   'source_sequence': i, 'mapping_epoch': 0} for i in range(51)]
        recording = {'filename': 'test.jsonl', 'binding': trajectory.binding(),
                     'joint_names': arm.profile['arm_joint_names'], 'sha256': 'verified',
                     'frames': frames, 'duration_ns': frames[-1]['t_ns']}
        monkeypatch.setattr('trajectory_control.read_recording', lambda *_: recording)
        applied = []
        write_replay = arm.write_replay

        def write(command):
            write_replay(command)
            if not applied:
                applied.append(speed.dispatch('preset', {'preset': preset}))

        monkeypatch.setattr(arm, 'write_replay', write)
        started = control.dispatch('play', {'filename': 'test.jsonl'})
        trajectory.thread.join(5)
        assert control.dispatch('action_status', started)['status'] == 'completed'
        assert applied[0]['speed_scale'] == scale
        assert applied[0]['action_id'] == started['action_id']
        assert not speed.dispatch('info', {})['active']
        frames[1]['target_q'] = [1.] * 10
        assert recording_speed_bounds(recording, arm.velocity) is None
        frames[1]['kind'] = 'hold'
        assert recording_speed_bounds(recording, arm.velocity) is None
    finally:
        control.trajectory.stop()
        done.set()
        ticker.join(1)
