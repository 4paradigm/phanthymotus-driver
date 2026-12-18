"""Exercise the public teaching preview/run path without SDK or disk recording."""
from types import SimpleNamespace

import pytest

from teaching import G1TeachingPlugin, teaching_plugin
from test_g1_trajectory import clocked_api_rig


@pytest.fixture
def teaching_replay(tmp_path, monkeypatch):
    control, arm, _, channel, _, done, ticker, _ = clocked_api_rig(tmp_path, monkeypatch)
    control.stop()
    channel.positions.clear()
    frames = [{'kind': 'target', 't_ns': i * 20_000_000,
               'target_q': [min(i, 500 - i) * .001] * 10,
               'feedback_q': [0.] * 10, 'source_sequence': i, 'mapping_epoch': 0}
              for i in range(501)]
    recording = {'filename': 'teaching.jsonl', 'binding': control.trajectory.binding(),
                 'joint_names': arm.profile['arm_joint_names'], 'sha256': 'verified',
                 'frames': frames, 'duration_ns': frames[-1]['t_ns'], 'duration_seconds': 10.}
    monkeypatch.setattr('trajectory_control.read_recording', lambda *_: recording)
    service = teaching_plugin(control)
    monkeypatch.setattr(service, '_read_asset', lambda _: ({'id': 'a' * 32}, recording))
    monkeypatch.setattr(service, '_execution_policy', lambda _: {'enabled': False})
    try:
        yield service, control, arm, channel, recording
    finally:
        control.trajectory.stop()
        if control.trajectory.thread:
            control.trajectory.thread.join(2)
        if service.observer:
            service.observer.join(2)
        done.set()
        ticker.join(1)


def test_teaching_starts_at_one_and_changes_live_without_restart(teaching_replay, monkeypatch):
    service, control, arm, channel, recording = teaching_replay
    writes, changes = [], []
    write_replay = arm.write_replay

    def write(command):
        write_replay(command)
        writes.append((control.clock(), command['values']))
        if len(writes) == 101:
            assert service.dispatch('speed_info', {})['current_speed_scale'] == 1.
            changes.append(service.dispatch('set_speed', {'speed_scale': .5}))
        if len(writes) == 201:
            changes.append(service.dispatch('set_speed', {'speed_scale': 2.}))

    monkeypatch.setattr(arm, 'write_replay', write)
    preview = service.dispatch('preview', {'asset_id': 'a' * 32})
    assert preview['speed_scale'] == 1. and not channel.positions
    result = service.dispatch('run', dict(preview['execution_arguments'], workspace_clear=True, take_control=True))
    control.trajectory.thread.join(5)
    service.observer.join(2)
    assert service.last_run['status'] == 'completed', service.last_run
    assert service.last_run['result']['stop']['authority_released']
    assert [q for _, q in writes] == [frame['target_q'] for frame in recording['frames']]
    assert [change['speed_scale'] for change in changes] == [.5, 2.]
    assert all(change['action_id'] == result['action_id'] for change in changes)
    assert (writes[100][0] - writes[0][0]) / 1e9 == pytest.approx(2., abs=.002)
    assert (writes[200][0] - writes[120][0]) / 1e9 == pytest.approx(3.2, abs=.002)
    assert (writes[400][0] - writes[300][0]) / 1e9 == pytest.approx(1., abs=.002)
    for (t0, q0), (t1, q1) in zip(writes, writes[1:]):
        assert max(abs(a - b) for a, b in zip(q0, q1)) <= arm.velocity * (t1 - t0) / 1e9
    assert service.dispatch('speed_info', {}) == {'active': False, 'speed_scale': 1.}
    # Each new run starts at 1x; the previous run's requested 2x does not persist.
    next_run_speeds = []
    def write_next(command):
        write_replay(command)
        next_run_speeds.append(control.trajectory.speed_status()['current_speed_scale'])
    monkeypatch.setattr(arm, 'write_replay', write_next)
    preview = service.dispatch('preview', {'asset_id': 'a' * 32})
    assert preview['speed_scale'] == 1.
    service.dispatch('run', dict(preview['execution_arguments'], workspace_clear=True, take_control=True))
    control.trajectory.thread.join(5)
    service.observer.join(2)
    assert service.last_run['status'] == 'completed'
    assert set(next_run_speeds) == {1.}


def test_live_speed_does_not_bypass_execution_confirmation(teaching_replay):
    service, _, _, channel, _ = teaching_replay
    preview = service.dispatch('preview', {'asset_id': 'a' * 32})
    with pytest.raises(ValueError, match='user_confirmation_required'):
        service.dispatch('run', preview['execution_arguments'])
    with pytest.raises(ValueError, match='no_active_teaching_replay'):
        service.dispatch('set_speed', {'speed_scale': 2.})
    assert not channel.positions


def test_live_speed_respects_current_trajectory_limit(teaching_replay, monkeypatch):
    service, control, arm, _, recording = teaching_replay
    for i, frame in enumerate(recording['frames']):
        frame['target_q'] = [min(i % 100, 100 - i % 100) * .014] * 10
    replies = []
    write_replay = arm.write_replay

    def write(command):
        write_replay(command)
        if not replies:
            replies.append(service.dispatch('set_speed', {'speed_scale': 2.}))

    monkeypatch.setattr(arm, 'write_replay', write)
    preview = service.dispatch('preview', {'asset_id': 'a' * 32})
    service.dispatch('run', dict(preview['execution_arguments'], workspace_clear=True, take_control=True))
    control.trajectory.thread.join(5)
    service.observer.join(2)
    assert service.last_run['status'] == 'completed', service.last_run
    assert replies[0]['requested_speed_scale'] == 2.
    assert replies[0]['speed_scale'] == pytest.approx(arm.velocity / .7)


def test_teaching_speed_cannot_change_a_newer_or_other_tools_run(teaching_replay):
    service, control, _, _, _ = teaching_replay
    assert service.dispatch('speed_info', {}) == {'active': False, 'speed_scale': 1.}
    with pytest.raises(ValueError, match='no_active_teaching_replay'):
        service.dispatch('set_speed', {'speed_scale': 2.})
    service.pending = {'action_id': 'old-run', 'purpose': 'run'}
    control.trajectory.last_action = {'action_id': 'another-run'}
    with pytest.raises(ValueError, match='teaching_replay_changed'):
        service.dispatch('set_speed', {'speed_scale': 2.})
    assert service.dispatch('speed_info', {})['active'] is False
    service.pending = None


def test_unsupported_replay_rejects_live_speed(teaching_replay):
    service, control, _, _, _ = teaching_replay
    service.pending = {'action_id': 'held-recording', 'purpose': 'run'}
    control.trajectory.last_action = {'action_id': 'held-recording'}
    with pytest.raises(ValueError, match='no_adjustable_replay'):
        service.dispatch('set_speed', {'speed_scale': 2.})
    service.pending = None


@pytest.mark.parametrize('scale', [True, '2', None, .49, 2.01, float('nan'), float('inf')])
def test_invalid_live_speed_rejected_before_accessing_robot(tmp_path, scale):
    service = G1TeachingPlugin(SimpleNamespace(title='G1'), tmp_path, 'g1_teaching')
    with pytest.raises(ValueError, match='invalid_speed_scale'):
        service.dispatch('set_speed', {'speed_scale': scale})


def test_schema_exposes_run_speed_and_supplementary_live_action(tmp_path):
    service = G1TeachingPlugin(SimpleNamespace(title='G1'), tmp_path, 'g1_teaching')
    schema = service.get_tools()[0]['inputSchema']
    assert schema['x-action-params']['set_speed']['required'] == ['speed_scale']
    assert schema['properties']['speed_scale']['default'] == 1.
    for action in ('preview', 'run'):
        assert 'speed_scale' in schema['x-action-params'][action]['params']
        assert 'speed_scale' not in schema['x-action-params'][action]['required']
    with pytest.raises(ValueError, match='missing_speed_scale'):
        service.dispatch('set_speed', {})


@pytest.mark.parametrize('stale_speed', [.5, 1., 2.])
def test_canvas_run_speed_is_applied_after_preview_confirmation(teaching_replay, monkeypatch, stale_speed):
    service, control, arm, channel, _ = teaching_replay
    actual_speeds = []
    write_replay = arm.write_replay
    def write(command):
        write_replay(command)
        actual_speeds.append(control.trajectory.speed_status()['current_speed_scale'])
    monkeypatch.setattr(arm, 'write_replay', write)
    args = {'asset_id': 'a' * 32, 'speed_scale': stale_speed}
    preview = service.dispatch('preview', args)
    assert not channel.positions and preview['speed_scale'] == stale_speed
    assert preview['execution_arguments']['speed_scale'] == stale_speed
    assert args['speed_scale'] == stale_speed  # Do not mutate the caller's form.
    service.dispatch('run', dict(preview['execution_arguments'], workspace_clear=True,
                                take_control=True, speed_scale=stale_speed))
    control.trajectory.thread.join(5)
    service.observer.join(2)
    assert service.last_run['status'] == 'completed', service.last_run
    assert set(actual_speeds) == {stale_speed}
    assert service.dispatch('speed_info', {'speed_scale': stale_speed}) == {'active': False, 'speed_scale': 1.}


def test_changed_run_speed_requires_fresh_preview(teaching_replay):
    service, _, _, channel, _ = teaching_replay
    preview = service.dispatch('preview', {'asset_id': 'a' * 32, 'speed_scale': .5})
    with pytest.raises(ValueError, match='teaching_preview_expired'):
        service.dispatch('run', dict(preview['execution_arguments'], workspace_clear=True,
                                    take_control=True, speed_scale=2.))
    assert not channel.positions


@pytest.mark.parametrize('value', [True, '2', None, .49, 2.01, float('nan')])
def test_invalid_initial_speed_rejected_before_preview(tmp_path, value):
    service = G1TeachingPlugin(SimpleNamespace(title='G1'), tmp_path, 'g1_teaching')
    with pytest.raises(ValueError, match='invalid_speed_scale'):
        service.dispatch('preview', {'asset_id': 'a' * 32, 'speed_scale': value})
