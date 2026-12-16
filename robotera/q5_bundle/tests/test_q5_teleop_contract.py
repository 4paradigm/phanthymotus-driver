"""Q5 teleop card contract: identical surface, robot-specific internals.

The card's dropdowns must stay byte-identical to G1's, so one test diffs the
whole tool description against the reference implementation at
``unitree/g1/teleop_control.py``. The rest pins the pure mapping and admission
logic that both robots share.
"""

from __future__ import annotations

import copy
import importlib.util
import sys
import time
from pathlib import Path

import pytest

BUNDLE = Path(__file__).resolve().parents[1]
DRIVER = BUNDLE.parents[1]
for path in (BUNDLE, DRIVER):
    if str(path) not in sys.path:
        sys.path.insert(0, str(path))

from teleop_control import RelativeMapping, TeleopControl  # noqa: E402

G1_FILE = DRIVER / 'unitree' / 'g1' / 'teleop_control.py'
ACTIONS = ('info', 'config', 'start', 'stop', 'record_start', 'record_stop',
           'recordings', 'inspect', 'start_difference', 'play', 'action_status')


class FakeExecutor:
    cfg = {}


class FakeMotion:
    def __init__(self, clock_id='test-clock'):
        self.executor = FakeExecutor()
        self.clock_id = clock_id

    def start(self):
        pass


def card(cls, directory='/tmp/q5-teleop-test'):
    return cls({'data_dir': directory, 'position_scale': 1.0, 'mode': 'live'},
               FakeMotion())


def load_g1_card():
    spec = importlib.util.spec_from_file_location('g1_teleop_reference', G1_FILE)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module.TeleopControl


def _frame(left=(0.0, 0.0, 0.0), right=(0.0, 0.0, 0.0), head=(0.0, 0.0, 0.0, 1.0)):
    return {'head_reference': {'position': [0.0, 0.0, 0.0],
                               'orientation_xyzw': list(head)},
            'left': {'position': list(left), 'orientation_xyzw': [0.0, 0.0, 0.0, 1.0]},
            'right': {'position': list(right), 'orientation_xyzw': [0.0, 0.0, 0.0, 1.0]}}


def _input(sequence=0, connection=1, space=1, now=None, instance='teleop_control'):
    now = time.monotonic_ns() if now is None else now
    pose = {'tracked': True, 'position': [0.0, 0.0, 0.0],
            'orientation_xyzw': [0.0, 0.0, 0.0, 1.0]}
    return {'schema': 'motus.teleop.command/1', 'kind': 'input',
            'instance_id': instance, 'device_id': 'pico-test',
            'clock_id': 'test-clock', 'connection_epoch': connection,
            'space_epoch': space, 'sequence': sequence,
            'received_monotonic_ns': now, 'source_monotonic_ns': now,
            'tracking_frame': 'tracking_x_forward_y_left_z_up',
            'head_reference': dict(pose),
            'left': {**pose, 'grip': 0.0, 'trigger': 0.0},
            'right': {**pose, 'grip': 0.0, 'trigger': 0.0}}


def test_card_surface_is_identical_to_g1(tmp_path):
    ours = card(TeleopControl, str(tmp_path)).get_tool()
    reference = card(load_g1_card(), str(tmp_path)).get_tool()

    # The only permitted difference is the human description text.
    left, right = copy.deepcopy(ours), copy.deepcopy(reference)
    left.pop('description')
    right.pop('description')
    assert left == right

    assert tuple(ours['inputSchema']['properties']['action']['enum']) == ACTIONS
    assert ours['configSchema']['properties']['usage_guide']['enum'] == ['无需配置']
    assert ours['inputSchema']['x-completion'] == {'actions': ['play'], 'timeout': 620}
    assert ours['inputSchema']['x-resource'] == ['arm_l', 'arm_r']
    assert ours['topic_in'][0]['format'] == 'data/teleop-cmd'
    assert ours['topic_out'][0] == {'port_id': 'state', 'format': 'data/teleop-state',
                                    'topic': '/teleop/state'}
    assert 'Q5' in ours['description']


def test_relative_mapping_scales_translation_and_keeps_rotation():
    mapping = RelativeMapping(practice_scale := .5)
    mapping.set_controller_offsets({})
    poses = [[.1, .2, .3, 0., 0., 0., 1.], [.4, .5, .6, 0., 0., 0., 1.]]
    mapping.calibrate(_frame(left=(.1, .2, .3), right=(.4, .5, .6)), poses)

    moved = mapping.targets(_frame(left=(.2, .2, .3), right=(.4, .5, .6)))
    assert moved[:3] == pytest.approx([.1 + .1 * practice_scale, .2, .3], abs=1e-9)
    assert moved[3:7] == pytest.approx([0., 0., 0., 1.], abs=1e-9)
    assert moved[7:] == pytest.approx(poses[1], abs=1e-9)


def test_button_requires_one_second_of_fresh_samples_and_fires_once():
    control = card(TeleopControl)
    # Samples must arrive within 300 ms of each other or the press restarts.
    for offset_ms in (0, 250, 500, 750):
        frame = {'received_monotonic_ns': 1_000 + offset_ms * 1_000_000}
        assert control._button_event(frame, 'confirm', True) is False
    frame = {'received_monotonic_ns': 1_000 + 1_000 * 1_000_000}
    assert control._button_event(frame, 'confirm', True) is True
    frame = {'received_monotonic_ns': 1_000 + 1_100 * 1_000_000}
    assert control._button_event(frame, 'confirm', True) is False
    # Releasing the chord clears the latch, the way receive()/step() do.
    assert control._button_event(frame, 'confirm', False) is False
    # A >300 ms gap starts a new press; 1 s of fresh samples fires again.
    frame = {'received_monotonic_ns': 1_000 + 2_000 * 1_000_000}
    assert control._button_event(frame, 'confirm', True) is False
    for offset_ms in (2100, 2400, 2700):
        frame = {'received_monotonic_ns': 1_000 + offset_ms * 1_000_000}
        assert control._button_event(frame, 'confirm', True) is False
    frame = {'received_monotonic_ns': 1_000 + 3_000 * 1_000_000}
    assert control._button_event(frame, 'confirm', True) is True


def test_input_admission_rejects_duplicates_and_old_generations():
    control = card(TeleopControl)
    control.binding = {'command_topic': '/teleop/command',
                       'feedback_topic': '/teleop/state'}
    assert control.receive(_input(sequence=0)) is True
    assert control.receive(_input(sequence=0)) is False
    with pytest.raises(ValueError, match='old_input_generation'):
        control.receive(_input(sequence=1, connection=0))
    assert control.receive(_input(sequence=1, space=2)) is True
    assert control._needs_calibration is True


def test_input_admission_rejects_stale_frames():
    control = card(TeleopControl)
    control.binding = {'command_topic': '/teleop/command',
                       'feedback_topic': '/teleop/state'}
    with pytest.raises(ValueError, match='input_stale'):
        control.receive(_input(now=time.monotonic_ns() - 400_000_000))


def test_start_requires_an_input_topic():
    control = card(TeleopControl)
    result = control.dispatch('start', {})
    assert result['state'] == 'error'
    assert result['code'] == 'input_topic_required'
