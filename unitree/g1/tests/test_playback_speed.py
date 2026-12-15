"""Offline coverage for live speed control of ordinary teaching recordings."""
import ast
from pathlib import Path

import pytest

from test_g1_trajectory import clocked_api_rig
from playback_speed import (COMPLETION_TIMEOUT, PHASE_RESERVE, PLAY_BUDGET,
                            PlaybackSpeedCard, ReplayTempo, recording_speed_bounds)

G1 = Path(__file__).resolve().parents[1]


def straight_recording(duration_seconds, *, step=.001):
    """Two targets a whole recording apart, slow enough to retime freely."""
    frames = [{'kind': 'target', 't_ns': 0, 'target_q': [0.] * 10},
              {'kind': 'target', 't_ns': int(duration_seconds * 1e9), 'target_q': [step] * 10}]
    return {'frames': frames, 'duration_ns': frames[-1]['t_ns']}


@pytest.mark.parametrize('duration', [1., 10., 300., float(PLAY_BUDGET)])
def test_slowing_down_keeps_a_run_inside_the_completion_barrier(duration):
    # The lower bound on speed exists so a slowed replay still finishes before
    # Core's ACP barrier does. Keep that tied to the timeout, not to a literal.
    assert PLAY_BUDGET + PHASE_RESERVE == COMPLETION_TIMEOUT
    minimum, _ = recording_speed_bounds(straight_recording(duration), 1.)
    assert minimum >= ReplayTempo.MIN_SCALE
    assert duration / minimum <= PLAY_BUDGET + 1e-6


def test_the_barrier_timeout_has_one_definition():
    from teaching import G1TeachingAdapter
    assert G1TeachingAdapter.completion_timeout == COMPLETION_TIMEOUT


def test_bounds_refuse_a_frame_pair_with_no_interval():
    recording = straight_recording(5.)
    recording['frames'].append(dict(recording['frames'][-1], target_q=[.002] * 10))
    assert recording_speed_bounds(recording, 1.) is None


def test_the_replay_speed_guard_reads_arm_state_under_the_arm_lock():
    # last_q and last_emit are stored by the arm thread in separate assignments,
    # and on a retimed replay this guard is the only velocity limit left, so a
    # torn read here shortens the one wait that enforces it.
    source = (G1 / 'trajectory_control.py').read_text()
    tree = ast.parse(source)
    run = next(node for klass in tree.body if isinstance(klass, ast.ClassDef)
               for node in klass.body
               if isinstance(node, ast.FunctionDef) and node.name == '_run')
    locked = [(node.lineno, node.end_lineno) for node in ast.walk(run)
              if isinstance(node, ast.With)
              and any(ast.unparse(item.context_expr) == 'self.arm.lock' for item in node.items)]
    reads = [node.lineno for node in ast.walk(run) if isinstance(node, ast.Attribute)
             and node.attr in ('last_q', 'last_emit')
             and ast.unparse(node.value) == 'self.arm']
    assert reads
    for line in reads:
        assert any(start <= line <= end for start, end in locked), line


def test_tempo_changes_without_jumping_in_the_middle_of_a_ramp():
    tempo = ReplayTempo(0, 1.1)
    tempo.set_speed(.5, lambda: 1_000_000_000)
    before = tempo.position(1_100_000_000)
    changed = tempo.set_speed(1.5, lambda: 1_100_000_000)
    assert changed['current_speed_scale'] == pytest.approx(.8)
    assert changed['speed_scale'] == 1.1
    assert tempo.position(1_100_000_000) == before
    assert tempo.status(2_000_000_000)['current_speed_scale'] == 1.1


def test_adjust_active_teaching_recording_without_restarting(tmp_path, monkeypatch):
    control, arm, _, _, _, done, ticker, _ = clocked_api_rig(tmp_path, monkeypatch)
    try:
        control.stop()
        speed = PlaybackSpeedCard(control)
        trajectory = control.trajectory
        frames = [{'kind': 'target', 't_ns': i * 20_000_000,
                   'target_q': [min(i, 500 - i) * .0005] * 10,
                   'source_sequence': i, 'mapping_epoch': 0} for i in range(501)]
        recording = {'filename': 'teaching.jsonl', 'binding': trajectory.binding(),
                     'joint_names': arm.profile['arm_joint_names'], 'sha256': 'verified',
                     'frames': frames, 'duration_ns': frames[-1]['t_ns']}
        monkeypatch.setattr('trajectory_control.read_recording', lambda *_: recording)
        writes, changes = [], []
        write_replay = arm.write_replay

        def write(command):
            write_replay(command)
            writes.append((control.clock(), command['values']))
            if len(writes) in (101, 201):
                scale = .5 if len(writes) == 101 else 2.
                changes.append(speed.dispatch('set_speed', {'speed_scale': scale}))

        monkeypatch.setattr(arm, 'write_replay', write)
        started = control.dispatch('play', {'filename': 'teaching.jsonl'})
        trajectory.thread.join(5)
        outcome = control.dispatch('action_status', started)
        assert outcome['status'] == 'completed', outcome
        assert outcome['result']['stop']['authority_released']
        assert [q for _, q in writes] == [frame['target_q'] for frame in frames]
        assert [change['speed_scale'] for change in changes] == [.5, 2.]
        assert all(change['action_id'] == started['action_id'] for change in changes)
        assert (writes[200][0] - writes[120][0]) / 1e9 == pytest.approx(3.2, abs=.001)
        assert (writes[400][0] - writes[300][0]) / 1e9 == pytest.approx(1., abs=.001)
        for (t0, q0), (t1, q1) in zip(writes, writes[1:]):
            assert max(abs(a - b) for a, b in zip(q0, q1)) <= arm.velocity * (t1 - t0) / 1e9
        assert not speed.dispatch('info', {})['active']
    finally:
        trajectory.stop()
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
