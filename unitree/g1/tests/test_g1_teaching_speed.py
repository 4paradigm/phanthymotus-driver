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
               'target_q': [min(i, 100 - i) * .001] * 10,
               'feedback_q': [0.] * 10, 'source_sequence': i, 'mapping_epoch': 0}
              for i in range(101)]
    recording = {'filename': 'teaching.jsonl', 'binding': control.trajectory.binding(),
                 'joint_names': arm.profile['arm_joint_names'], 'sha256': 'verified',
                 'frames': frames, 'duration_ns': frames[-1]['t_ns'], 'duration_seconds': 2.}
    monkeypatch.setattr('trajectory_control.read_recording', lambda *_: recording)
    service = teaching_plugin(control)
    monkeypatch.setattr(service, '_read_asset', lambda _: ({}, recording))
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


@pytest.mark.parametrize('scale', [None, .5, 2.])
def test_teaching_run_starts_at_requested_speed_after_confirmation(teaching_replay, monkeypatch, scale):
    service, control, arm, channel, recording = teaching_replay
    args = {'asset_id': 'a' * 32}
    if scale is not None:
        args['speed_scale'] = scale
    writes, speeds = [], []
    write_replay = arm.write_replay

    def write(command):
        write_replay(command)
        writes.append((control.clock(), command['values']))
        speeds.append(control.trajectory.speed_status()['current_speed_scale'])

    monkeypatch.setattr(arm, 'write_replay', write)
    preview = service.dispatch('preview', args)
    assert preview['executed'] is False and not channel.positions
    execution = dict(preview['execution_arguments'], workspace_clear=True, take_control=True)
    expected = scale if scale is not None else 1.
    assert execution.get('speed_scale', 1.) == expected
    result = service.dispatch('run', execution)
    assert result['state'] == 'running' and result['speed_scale'] == expected
    control.trajectory.thread.join(5)
    service.observer.join(2)
    assert service.last_run['status'] == 'completed', service.last_run
    assert service.last_run['result']['stop']['authority_released']
    assert [q for _, q in writes] == [frame['target_q'] for frame in recording['frames']]
    assert set(speeds) == {expected}
    assert (writes[-1][0] - writes[0][0]) / 1e9 == pytest.approx(2. / expected, abs=.002)


def test_speed_change_requires_a_fresh_preview(teaching_replay):
    service, _, _, channel, _ = teaching_replay
    preview = service.dispatch('preview', {'asset_id': 'a' * 32, 'speed_scale': .5})
    execution = dict(preview['execution_arguments'], workspace_clear=True, take_control=True, speed_scale=2.)
    with pytest.raises(ValueError, match='teaching_preview_expired'):
        service.dispatch('run', execution)
    assert not channel.positions


def test_speed_parameter_does_not_bypass_confirmation(teaching_replay):
    service, _, _, channel, _ = teaching_replay
    preview = service.dispatch('preview', {'asset_id': 'a' * 32, 'speed_scale': 2.})
    with pytest.raises(ValueError, match='user_confirmation_required'):
        service.dispatch('run', preview['execution_arguments'])
    assert not channel.positions


def test_teaching_preview_reports_effective_limit_and_rejects_discontinuous_track(teaching_replay):
    service, _, arm, channel, recording = teaching_replay
    for i, frame in enumerate(recording['frames']):
        frame['target_q'] = [min(i, 100 - i) * .014] * 10
    preview = service.dispatch('preview', {'asset_id': 'a' * 32, 'speed_scale': 2.})
    assert preview['requested_speed_scale'] == 2.
    assert preview['speed_scale'] == pytest.approx(arm.velocity / .7)
    assert preview['max_speed_scale'] == preview['speed_scale']
    recording['frames'][50]['kind'] = 'hold'
    with pytest.raises(ValueError, match='recording_speed_not_adjustable'):
        service.dispatch('preview', {'asset_id': 'a' * 32, 'speed_scale': 2.})
    assert not channel.positions


@pytest.mark.parametrize('scale', [True, '2', None, .49, 2.01, float('nan'), float('inf')])
def test_invalid_speed_rejected_before_accessing_robot(tmp_path, scale):
    service = G1TeachingPlugin(SimpleNamespace(title='G1'), tmp_path, 'g1_teaching')
    with pytest.raises(ValueError, match='invalid_speed_scale'):
        service.dispatch('preview', {'asset_id': 'a' * 32, 'speed_scale': scale})


def test_speed_schema_is_optional_and_only_on_preview_and_run(tmp_path):
    service = G1TeachingPlugin(SimpleNamespace(title='G1'), tmp_path, 'g1_teaching')
    schema = service.get_tools()[0]['inputSchema']
    for action in ('preview', 'run'):
        assert 'speed_scale' in schema['x-action-params'][action]['params']
        assert 'speed_scale' not in schema['x-action-params'][action]['required']
    with pytest.raises(ValueError, match='speed_scale_requires_preview_or_run'):
        service.dispatch('stop', {'speed_scale': 2.})
