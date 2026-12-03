"""Coupled model, acquisition-time filtering and live servo integration.

These tests verify model-space error, not real skin contact or depth accuracy.
"""
import copy
import json
import math
from pathlib import Path
import sys

import numpy as np
import pytest
import yaml

DRIVER = Path(__file__).resolve().parents[1] / 'linkerhand/l20'
sys.path.insert(0, str(DRIVER))
from servo_retarget import CoupledModel, ServoRetargeter, JointEstimator, AngleTrajectory
from retarget import ACTIVE, Calibration
from task_space import HandKinematics
from test_linkerhand_l20_retarget import full_hand_points, signature
import retarget as rt
from test_linkerhand_l20_servo import make_plugin, start, pose_payload, expire_sink
import servo as servo_module


@pytest.fixture
def config():
    return yaml.safe_load((DRIVER / 'config.yaml').read_text())


@pytest.fixture(autouse=True)
def no_hardware_ownership(monkeypatch):
    monkeypatch.setattr(servo_module, 'claim_motion', lambda *a, **k: None)
    monkeypatch.setattr(servo_module, 'release_motion', lambda *a, **k: None)
    monkeypatch.setattr(servo_module, 'verify_hand_connection', lambda *a, **k: None)


@pytest.mark.parametrize('side', ['left', 'right'])
@pytest.mark.parametrize('finger', ['index', 'middle', 'ring', 'pinky'])
def test_live_bounded_solver_closes_each_pair_without_moving_other_fingers(config, side, finger):
    model = CoupledModel(side, Calibration(side))
    reference = model.project(config['plugins']['servo'][side + '_open_pose'])
    result, status = model.fit_pair(reference, finger, .008)
    assert status['converged']
    assert status['after_gap_mm'] < status['before_gap_mm']
    assert abs(status['after_gap_mm'] - 8) < 3
    index = ('index', 'middle', 'ring', 'pinky').index(finger)
    variables = {0, 5, 10, 15, index + 1, index + 6, index + 16}
    assert all(result[i] == reference[i] for i in range(20) if i not in variables)
    for name, _, _, _, _, lower, upper in model.edges:
        motor = model.calibration.joints[name]['motor_index']
        assert lower <= model.calibration.angle(name, result[motor]) <= upper
    assert not status['collision_checked']
    assert not status['physical_contact_calibrated']


def test_fast_fk_matches_full_urdf_chain(config):
    for side in ('left', 'right'):
        calibration = Calibration(side)
        model, old = CoupledModel(side, calibration), HandKinematics(side, calibration)
        command = model.project([100] * 20)
        for finger, tip in old.forward(command).items():
            assert model.forward(command)[finger] == pytest.approx(tip, abs=1e-12)


def test_pair_distance_is_continuous_and_can_open_again(config):
    model = CoupledModel('right', Calibration('right'))
    reference = config['plugins']['servo']['right_open_pose']
    closed, status = model.fit_pair(reference, 'index', .008)
    opened, status = model.fit_pair(reference, 'index', .035, previous=closed)
    assert abs(status['after_gap_mm'] - 35) < 3


def test_moving_index_does_not_move_the_other_fingers(config):
    mapper = ServoRetargeter(config)
    points = full_hand_points()
    reference = config['plugins']['servo']['right_open_pose']
    open_result = mapper.map(points, 'right', {}, 0, reference)
    bent = full_hand_points()
    bent[6][:2] = [bent[6][0], 10]
    bent_result = mapper.map(bent, 'right', {}, 0, reference)
    # Index pitch/tip move; middle/ring/pinky pitch, yaw and tip stay put.
    assert bent_result[1] != open_result[1]
    for motor in (2, 3, 4, 7, 8, 9, 17, 18, 19):
        assert bent_result[motor] == open_result[motor]


def test_dorsal_mapping_is_mirror_rotation_invariant_and_has_no_gesture_takeover(config):
    mapper = ServoRetargeter(config)
    points = full_hand_points()
    points[6][0] -= 10  # observable finger abduction
    angle = .7
    transformed = [[200 + (-x)*math.cos(angle)-y*math.sin(angle),
                    100 + (-x)*math.sin(angle)+y*math.cos(angle), v]
                   for x, y, v in points]
    for side in ('left', 'right'):
        reference = config['plugins']['servo'][side + '_open_pose']
        state, other = {}, {}
        for frame in range(6):
            a = mapper.map(points, side, state, frame * .1, reference)
            b = mapper.map(transformed, side, other, frame * .1, reference)
        assert a == b
        assert state['gesture'] is None
        assert state['mapping_mode'] == 'coupled_kinematic'
        assert set((6, 7, 8, 9)).issubset(state['observed_indices'])
        json.dumps(state, allow_nan=False)


def test_four_fingers_stay_vertical_without_lateral_mapping(config):
    mapper = ServoRetargeter(config)
    points = full_hand_points()
    for side in ('left', 'right'):
        reference = config['plugins']['servo'][side + '_open_pose']
        result = mapper.map(points, side, {}, 0, reference)
        assert result[6:10] == [127] * 4


def test_occluded_distal_phalanges_follow_mcp_for_fist(config):
    mapper = ServoRetargeter(config)
    points = full_hand_points()
    reference = config['plugins']['servo']['right_open_pose']
    # Bend the index MCP but hide its PIP/DIP/tip, as a dorsal fist often does.
    points[6][:2] = [0, 10]
    for i in (7, 8, 9):
        points[i][2] = 0
    result = mapper.map(points, 'right', {}, 0, reference)
    assert result[1] < reference[1]
    assert result[16] < reference[16]
    assert result[16] <= 10


def test_fist_assist_finishes_all_four_fingers(config):
    mapper = ServoRetargeter(config)
    points = full_hand_points()
    reference = config['plugins']['servo']['right_open_pose']
    for base in (6, 10, 14, 18):
        points[base][:2] = [points[base][0], 10]
    result = mapper.map(points, 'right', {}, 0, reference)
    assert result[1:5] == pytest.approx([7] * 4, abs=8)
    assert result[16:20] == pytest.approx([7] * 4, abs=8)


def test_fist_assist_does_not_close_three_finger_gesture(config):
    mapper = ServoRetargeter(config)
    points = full_hand_points()
    reference = config['plugins']['servo']['right_open_pose']
    for base in (6, 10, 14):
        points[base][:2] = [points[base][0], 10]
    result = mapper.map(points, 'right', {}, 0, reference)
    assert result[4] > 120


def test_thumbs_up_uses_outward_thumb_anchor(config, monkeypatch):
    mapper = ServoRetargeter(config)
    monkeypatch.setattr(rt, 'features', lambda points: signature())
    monkeypatch.setattr(rt, 'classify', lambda *args: 'thumb_up_gesture')
    monkeypatch.setattr(rt, 'thumb_axes', lambda points: (.9, .1))
    reference = config['plugins']['servo']['right_open_pose']
    anchor = config['plugins']['hand_gesture']['right_poses']['thumb_up_gesture']
    state = {}
    for frame in range(5):
        result = mapper.map(full_hand_points(), 'right', state, frame * .1, reference)
    assert state['projection']['gesture'] == 'thumb_up_gesture'
    assert result[5] == pytest.approx(anchor[5], abs=3)
    assert result[10] == pytest.approx(anchor[10], abs=3)


def test_continuous_thumb_spread_turns_yaw_outward(config, monkeypatch):
    mapper = ServoRetargeter(config)
    monkeypatch.setattr(rt, 'features', lambda points: signature())
    monkeypatch.setattr(rt, 'classify', lambda *args: None)
    monkeypatch.setattr(rt, 'thumb_axes', lambda points: (.9, .1))
    reference = config['plugins']['servo']['right_open_pose']
    result = mapper.map(full_hand_points(), 'right', {}, 0, reference)
    assert result[5] > reference[5] + 20


def test_missing_phalanges_hold_previous_target_and_do_not_invent_contact(config):
    mapper = ServoRetargeter(config)
    points = full_hand_points()
    reference = config['plugins']['servo']['right_open_pose']
    state = {}
    first = mapper.map(points, 'right', state, 0, reference)
    for i in (5, 6, 7, 8):
        points[i][2] = 0
    result = mapper.map(points, 'right', state, .1, reference)
    assert result[1] == first[1]
    assert result[16] == first[16]
    assert state['task_space']['finger'] is None
    assert not mapper.has_observation([[0, 0, 0]] * 21)


def test_continuous_map_enters_task_space_only_after_stable_pinch(config):
    mapper = ServoRetargeter(config)
    points = full_hand_points()
    points[4][:2] = points[8][:2]
    reference = config['plugins']['servo']['right_open_pose']
    state = {}
    mapper.map(points, 'right', state, 0, reference)
    assert state['task_space']['finger'] is None
    mapper.map(points, 'right', state, .08, reference)
    mapper.map(points, 'right', state, .16, reference)
    assert state['task_space']['finger'] == 'index'
    assert state['task_space']['after_gap_mm'] < state['task_space']['before_gap_mm']
    assert state['gesture'] is None
    points[4][2] = 0
    mapper.map(points, 'right', state, .3, reference)
    assert state['task_space']['finger'] is None


def test_kalman_reduces_jitter_and_bounds_extrapolation():
    estimator = JointEstimator({'prediction_s': .04})
    rng = np.random.default_rng(42)
    noise = .5 + rng.normal(0, .06, 150)
    state = {}
    filtered = [estimator.update(state, float(a), i * .05) for i, a in enumerate(noise)]
    assert np.std(filtered[30:]) < .7 * np.std(noise[30:])
    assert abs(state['velocity']) <= estimator.max_velocity
    value = estimator.update(state, 1., 20.)
    assert value == 1.  # long outage resets velocity, never extrapolates stale motion


def test_trajectory_deadband_stops_residual_dither(config):
    mapper = ServoRetargeter(config)
    limiter = AngleTrajectory(mapper, config['plugins']['servo'])
    model = mapper.models['right']
    current = model.project([150] * 20)
    target = list(current)
    command, pending = limiter.propose('right', current, target, {}, 0)
    assert command == current
    target[1] += 1
    command, pending = limiter.propose('right', current, target, pending, .033)
    assert command[1] == current[1]
    assert pending['joints']['1'][1] == 0


def test_kalman_does_not_predict_a_settled_joint():
    estimator = JointEstimator({'prediction_s': .04})
    state = {}
    value = None
    for i in range(40):
        value = estimator.update(state, 1.0, i * .05)
    assert value == pytest.approx(1.0, abs=1e-9)
    assert state['velocity'] == pytest.approx(0.0, abs=.01)


def test_trajectory_limits_acceleration_velocity_raw_steps_and_reversal(config):
    mapper = ServoRetargeter(config)
    limiter = AngleTrajectory(mapper, config['plugins']['servo'])
    model = mapper.models['right']
    current = model.project([200] * 20)
    target = model.project([50] * 20)
    state = {}
    for tick in range(80):
        if tick == 40:
            target = model.project([230] * 20)
        command, pending = limiter.propose('right', current, target, state, tick * .05)
        for motor in ACTIVE:
            assert abs(command[motor] - current[motor]) <= limiter.max_step
            velocity = pending['joints'][str(motor)][1]
            assert abs(velocity) <= limiter.velocity + 1e-9
            if str(motor) in state.get('joints', {}):
                previous = state['joints'][str(motor)][1]
                assert abs(velocity - previous) <= limiter.acceleration * .05 + 1e-9
        current, state = command, pending
    assert current[1] > 150


def test_live_servo_uses_new_mapper_rejects_replays_and_commits_only_success(monkeypatch):
    monkeypatch.setattr(servo_module, 'claim_motion', lambda *a, **k: None)
    monkeypatch.setattr(servo_module, 'release_motion', lambda *a, **k: None)
    monkeypatch.setattr(servo_module, 'verify_hand_connection', lambda *a, **k: None)
    plugin = make_plugin(mapping_mode='kinematic', thumb_last_step=False)
    start(plugin)
    plugin.dispatch('resume', {'instance_id': 'card1', 'confirm_motion': True})
    payload = pose_payload()
    payload['persons'][0]['keypoints'][38:] = full_hand_points()
    assert plugin.accept(payload)
    stream = plugin._streams['card1']
    assert 'trajectory' in stream
    trajectory = copy.deepcopy(stream['trajectory'])
    valid_time = stream['last_data_monotonic']
    assert not plugin.accept(payload)
    assert stream['last_data_monotonic'] == valid_time
    assert stream['trajectory'] == trajectory
    stream['last_command_monotonic'] = 0
    stream['last_mapping_monotonic'] = 0
    payload['timestamp'] += .001
    monkeypatch.setattr(plugin.hand.client, 'set_joint_positions',
                        lambda values: (_ for _ in ()).throw(TimeoutError('missing ACK')))
    assert not plugin.accept(payload)
    assert stream['trajectory'] == trajectory
    assert stream['can_timeouts'] == 1
    plugin.dispatch('pause', {'instance_id': 'card1'})
    plugin.dispatch('resume', {'instance_id': 'card1', 'confirm_motion': True})
    assert 'trajectory' not in stream and 'target' not in stream


def test_timer_writes_cannot_starve_new_pose_targets():
    plugin = make_plugin(mapping_mode='kinematic', thumb_last_step=False)
    start(plugin)
    plugin.dispatch('resume', {'instance_id': 'card1', 'confirm_motion': True})
    payload = pose_payload()
    payload['persons'][0]['keypoints'][38:] = full_hand_points()
    assert plugin.accept(payload)
    stream = plugin._streams['card1']
    writes = len(plugin.hand.client.writes)
    payload['timestamp'] += .001
    stream['last_mapping_monotonic'] = 0
    # Simulate a timer write immediately before this observation callback.
    stream['last_command_monotonic'] = servo_module.time.monotonic()
    assert not plugin.accept(payload)
    assert stream['last_obs_ms'] == int(payload['timestamp'] * 1000)
    assert stream['last_mapping_monotonic'] > 0
    assert len(plugin.hand.client.writes) == writes


def test_invalid_numeric_settings_fail_before_motion(config):
    config['plugins']['servo']['prediction_s'] = float('nan')
    with pytest.raises(ValueError, match='prediction_s'):
        ServoRetargeter(config)


def test_single_hand_side_fallback_and_instance_person_selection():
    plugin = make_plugin(mapping_mode='kinematic', thumb_last_step=False, handedness_fallback=True)
    plugin.dispatch('config', {'instance_id': 'card1', 'bound_side': 'right', 'person_id': 7})
    start(plugin)
    plugin.dispatch('resume', {'instance_id': 'card1', 'confirm_motion': True})
    payload = pose_payload(side='left', person_id=7)
    payload['persons'][0]['keypoints'][17:38] = full_hand_points()
    other = copy.deepcopy(payload['persons'][0])
    other['id'] = 8
    payload['persons'].append(other)
    assert plugin.accept(payload)
    assert plugin._streams['card1']['handedness_fallback']


def test_lost_geometry_never_extends_watchdog(monkeypatch):
    plugin = make_plugin(mapping_mode='kinematic')
    start(plugin)
    plugin.dispatch('resume', {'instance_id': 'card1', 'confirm_motion': True})
    stream = plugin._streams['card1']
    valid = stream['last_data_monotonic']
    payload = pose_payload()
    payload['persons'][0]['keypoints'][38:] = [[10., 10., 1.]] * 21
    assert not plugin.accept(payload)
    assert stream['last_data_monotonic'] == valid
    expire_sink(stream)
    plugin._on_watchdog()
    assert stream['starved']
    assert plugin.hand.client.currents[-1] == [0] * 5


def test_control_timer_feedback_timeouts_release_motion(monkeypatch):
    plugin = make_plugin(mapping_mode='kinematic', max_can_timeouts=2)
    start(plugin)
    plugin.dispatch('resume', {'instance_id': 'card1', 'confirm_motion': True})
    stream = plugin._streams['card1']
    stream['target'] = list(plugin.hand.client.positions)
    monkeypatch.setattr(plugin.hand.client, 'get_positions_vector',
                        lambda: (_ for _ in ()).throw(TimeoutError('no feedback')))
    plugin._control_tick()
    assert stream['can_timeouts'] == 1
    plugin._control_tick()
    assert not plugin._streams
    assert plugin.hand.client.currents[-1] == [0] * 5
