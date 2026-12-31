"""No ROS, network or hardware: exercise the controller and the real S10 velocity worker."""
from collections import deque
from concurrent.futures import Future
from dataclasses import replace
import importlib.util
import json
import sys
import math
from pathlib import Path
import threading
import time
from types import SimpleNamespace

import pytest
import yaml

from common.vendor_runtime import DriverBundle

DRIVER = Path(__file__).resolve().parents[1] / 'deep_robotics' / 's10_pro'


@pytest.fixture(scope='module')
def device():
    with pytest.MonkeyPatch.context() as patch:
        patch.syspath_prepend(str(DRIVER))
        spec = importlib.util.spec_from_file_location('s10_relative_device', DRIVER / 'device.py')
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        yield module


@pytest.fixture
def rm(device):
    return device.relative_move


def sample(rm, t, x=0., y=0., yaw=0., velocity=(0., 0., 0.), segment=('LIO',), age=0.):
    return rm.Feedback(yaw, velocity, ((1000+t-age, t-age),)*3, (x, y, yaw), segment)


@pytest.mark.parametrize('action,args', [
    ('rotate', {}), ('rotate', {'angle_deg': True}), ('rotate', {'angle_deg': 361}),
    ('rotate', {'angle_deg': float('nan')}), ('rotate', {'x_m': 1}),
    ('move', {'x_m': .01}), ('move', {'x_m': float('inf')}), ('move', {'x_m': '1'}),
    ('move', {'x_m': 3, 'y_m': .1}), ('move', {'angle_deg': 42}), ('move', {'y_m': .2}),
    ('move', {'x_m': .2, 'y_m': True}), ('move', {'x_m': .2, 'command': 1}),
    ('move', {'x_m': 1, 'speed': 'turbo'}), ('rotate', {'angle_deg': 45, 'speed': []}),
])
def test_reject_invalid(rm, action, args):
    with pytest.raises(ValueError):
        rm.target(action, args)


@pytest.mark.parametrize('action,args', [
    ('rotate', {'angle_deg': a}) for a in [5, 90, -90, 180, -270, 360, -360]
] + [('move', {'x_m': x}) for x in [1, -1, -.1, .2, 3]])
@pytest.mark.parametrize('speed', ['slow', 'normal', 'fast'])
def test_closed_loop_nonzero_heading_and_angle_wrap(rm, action, args, speed):
    goal = rm.target(action, args)
    x, y, yaw = 4., -2., math.radians(178)
    velocity = rm.ZERO
    ctrl = rm.RelativeController(goal, sample(rm, 0, x, y, yaw), 0, speed=speed)
    max_v, max_w = rm.SPEEDS[speed]
    for i in range(1, 500):
        t = i/10
        velocity = ctrl.step(sample(rm, t, x, y, math.remainder(yaw, math.tau), velocity), t)
        if velocity is None:
            break
        a, b, w = velocity
        assert math.hypot(a, b) <= max_v + 1e-8 and abs(w) <= max_w
        assert b == 0.
        if action == 'rotate':
            assert a == 0.
            assert w == (math.copysign(max_w, goal[2]) if ctrl.zero_since is None else 0.)
        x += .1 * (a*math.cos(yaw) - b*math.sin(yaw))
        y += .1 * (a*math.sin(yaw) + b*math.cos(yaw))
        yaw += .1 * w
    assert velocity is None
    result = ctrl.result()
    assert result['settled'] and not result['corrections'] and result['speed'] == speed
    assert result['error_m'] <= .05 and abs(result['error_deg']) <= 3
    if action == 'rotate':
        assert result['actual_angle_deg'] == pytest.approx(args['angle_deg'], abs=3)
        assert abs(result['error_deg']) <= 3
    else:
        assert result['error_m'] <= .05
        assert result['actual_x_m'] == pytest.approx(goal[0], abs=.05)
        assert result['actual_y_m'] == pytest.approx(goal[1], abs=.05)


@pytest.mark.parametrize('kwargs,code', [
    ({'age': .3}, 'STALE_FEEDBACK'), ({'segment': ('other',)}, 'LIO_SEGMENT_CHANGED'),
    ({'x': 1.}, 'LIO_JUMP'), ({'yaw': .8}, 'IMU_JUMP'), ({'x': float('nan')}, 'INVALID_FEEDBACK'),
])
def test_discontinuities(rm, kwargs, code):
    ctrl = rm.RelativeController((1., 0., 0.), sample(rm, 0), 0)
    ctrl.step(sample(rm, .1), .1)
    with pytest.raises(ValueError, match=code):
        ctrl.step(sample(rm, .2, **kwargs), .2)


@pytest.mark.parametrize('direction', [-1, 1])
@pytest.mark.parametrize('trial,limit', [(False, 1.0), (True, .70)])
def test_yaw_feedback_guard_inclusive_boundary(rm, direction, trial, limit):
    c = rm.RelativeController((0., 0., direction*math.radians(15)), sample(rm, 0), 0,
                              rotation_test_only=trial, speed='fast')
    c.step(sample(rm, .1), .1)
    cmd = c.step(sample(rm, .2, yaw=direction*.05, velocity=(0., 0., direction*limit)), .2)
    assert 0 < direction*cmd[2] <= (.20 if trial else .40)
    assert c.motion_guard is None
    with pytest.raises(ValueError, match='UNEXPECTED_MOTION'):
        c.step(sample(rm, .3, yaw=direction*.10, velocity=(0., 0., direction*(limit+.0001))), .3)
    assert c.motion_guard['yaw_rate_exceeded'] and not c.motion_guard['speed_exceeded']
    assert c.motion_guard['max_abs_wz_rad_s'] == limit


@pytest.mark.parametrize('velocity,linear,angular', [
    ((.08, -.08, .2), True, False), ((0., 0., -.71), False, True), ((.11, 0., .8), True, True),
])
def test_rotation_guard_reports_rejected_velocity_not_unverified_yaw(rm, velocity, linear, angular):
    controller = rm.RelativeController((0., 0., math.radians(-15)), sample(rm, 1.), 1., rotation_test_only=True)
    controller.step(sample(rm, 1.1, yaw=-.03), 1.1)
    with pytest.raises(ValueError, match='UNEXPECTED_MOTION'):
        controller.step(sample(rm, 1.2, yaw=-.08, velocity=velocity, age=.02), 1.2)
    result = controller.result()
    assert result['actual_angle_deg'] == pytest.approx(math.degrees(-.03))
    guard = result['motion_guard']
    assert guard['speed_exceeded'] is linear and guard['yaw_rate_exceeded'] is angular
    assert guard['velocity_age_ms'] == 20 and guard['wz_rad_s'] == velocity[2]
    assert guard['max_speed_m_s'] == .10 and guard['max_abs_wz_rad_s'] == .7


@pytest.mark.parametrize('direction', [-1, 1])
@pytest.mark.parametrize('turning', [False, True])
def test_zone_caps_apply_to_primary_axis_only(rm, direction, turning):
    zone = math.radians(12) if turning else .2
    limit = .25 if turning else .1
    goal = (0., 0., direction*zone) if turning else (direction*zone, 0., 0.)
    c = rm.RelativeController(goal, sample(rm, 0.), 0., speed='slow')
    assert rm._zone_cap(zone*2, zone, limit) == limit
    assert rm._zone_cap(zone*.1, zone, limit) == pytest.approx(.3*limit)
    for i in range(1, 7):
        position = zone*direction*(i-1)/10
        obs = sample(rm, i/10, yaw=position) if turning else sample(rm, i/10, x=position)
        cmd = c.step(obs, i/10)
        assert cmd[1] == cmd[0 if turning else 2] == 0.
    if turning:
        assert cmd[2] == direction*limit
    else:
        assert 0 < direction*cmd[0] < limit/2
    for i in range(7, 12):
        obs = sample(rm, i/10, yaw=position) if turning else sample(rm, i/10, x=position)
        cmd = c.step(obs, i/10)
    if turning:
        assert c.yaw_plan.phase == 'launch' and cmd[2] == direction*limit
    else:
        assert cmd[0] == pytest.approx(direction*limit/2)
    assert rm.POSITION_TOLERANCE == .05 and rm.ANGLE_TOLERANCE == math.radians(3)


def test_ramp_braking_and_heading_hold(rm):
    c = rm.RelativeController((1., 0., 0.), sample(rm, 0), 0, speed='fast')
    speeds = []
    for i in range(1, 13):
        x = max(0., (i-2)*.08)
        vx, vy, wz = c.step(sample(rm, i/10, x=x, yaw=.03), i/10)
        assert -.08 <= wz < 0 and vy == 0 < vx
        speeds.append(math.hypot(vx, vy))
    assert speeds[:3] == pytest.approx([.02, .04, .06])
    assert .14 < max(speeds) < .18
    # With rapid measured closing speed, reserve half the 20 cm remaining.
    assert speeds[-1] == pytest.approx(rm.APPROACH_GAIN * .1)
    for i, speed in enumerate(speeds, 1):
        remaining = 1.-max(0., (i-2)*.08)
        assert speed*rm.APPROACH_S + speed**2/(2*rm.LINEAR_BRAKE) <= remaining + 1e-9
    # Conflicting sensor signs must not generate a turn command.
    obs = replace(sample(rm, 1.3, x=.85, yaw=.03), yaw=-.03)
    assert c.step(obs, 1.3)[2] == 0.


@pytest.mark.parametrize('direction', [1, -1])
def test_lio_lag_and_residual_speed_trigger_early_zero_and_post_stop_measurement(rm, direction):
    ctrl = rm.RelativeController((.2*direction, 0., 0.), sample(rm, 0.), 0.)
    for i in range(1, 10):
        t = i/10
        velocity = (direction*.2, 0., 0.) if i > 2 else rm.ZERO
        obs = sample(rm, t, x=direction*.02*(i-1), age=.1, velocity=velocity)
        cmd = ctrl.step(obs, t)
        if i == 8:
            assert 0 < direction*cmd[0] <= .04 and cmd[1] == 0.
    # 4 cm short, outside the ordinary 2 cm aim: the 0.2 m/s measured approach
    # and 100 ms old pose warrant zero now, not another positive command.
    assert cmd == rm.ZERO and ctrl.result()['stage'] == 'settling'
    for i in range(10, 22):
        cmd = ctrl.step(sample(rm, i/10, x=direction*.195, age=.1), i/10)
        if cmd is None:
            break
        assert cmd == rm.ZERO
    result = ctrl.result()
    assert result['settled'] and result['stop_pose_age_ms'] == 100
    assert result['stop_x_m'] == pytest.approx(direction*.16)
    assert result['coast_x_m'] == pytest.approx(direction*.035)
    assert result['error_m'] == pytest.approx(.005)


@pytest.mark.parametrize('lag_ticks', [0, 1, 2])
@pytest.mark.parametrize('inertia', [0., .55, .85, .9])
def test_short_slow_approach_with_delayed_pose_and_coasting(rm, lag_ticks, inertia):
    initial = sample(rm, 0)
    c = rm.RelativeController((.2, 0., 0.), initial, 0., speed='slow')
    queue = deque([initial]*lag_ticks)
    x = vx = 0.
    for i in range(1, 100):
        t = i/10
        queue.append(sample(rm, t, x=x, velocity=(vx, 0., 0.)))
        cmd = c.step(queue.popleft(), t)
        if cmd is None:
            break
        assert 0 <= cmd[0] <= .1 and cmd[1:] == (0., 0.)
        vx = inertia*vx + (1-inertia)*cmd[0]
        x += .1*vx
    assert cmd is None and c.result()['settled']
    assert abs(x-.2) <= .021 and abs(vx) < .03


@pytest.mark.parametrize('direction', [-1, 1])
@pytest.mark.parametrize('degrees,tier,lag,inertia', [
    (5, 'slow', 2, .9), (5, 'normal', 1, .85), (5, 'fast', 0, .9),
    (5, 'fast', 2, 0.), (5, 'fast', 2, .9), (10, 'fast', 2, .9),
])
def test_short_turn_late_response_only_observes_after_zero(rm, direction, degrees, tier, lag, inertia):
    start = sample(rm, 0)
    c = rm.RelativeController((0., 0., direction*math.radians(degrees)), start, 0., speed=tier)
    pending = deque([start]*lag)
    rate = yaw = 0.
    stopped = None
    for i in range(1, 60):
        t = i/10
        pending.append(sample(rm, t, yaw=yaw, velocity=(0., 0., rate)))
        cmd = c.step(pending.popleft(), t)
        if cmd is None:
            break
        if c.zero_since is not None:
            if stopped is None:
                stopped = (c.zero_since, c.turn_drift_limit, c.deadline)
                assert not c.response.observed
            assert cmd == rm.ZERO
            assert stopped == (c.zero_since, c.turn_drift_limit, c.deadline)
        rate = inertia*rate + (1-inertia)*cmd[2]
        yaw += .1*rate
    result = c.result()
    assert cmd is None and result['settled'] and result['heading_target_met']
    assert result['turn_confirmed_after_zero'] and result['motion_response']['observed']
    assert 0 < result['turn_confirmed_ms']/1000-c.zero_since <= .35
    assert abs(math.degrees(yaw)-direction*degrees) <= 3
    if tier == 'fast' and lag == 2 and degrees == 5:
        assert result['turn_command_s'] == pytest.approx(.2)


@pytest.mark.parametrize('case', ['post_zero_only', 'one_frame', 'expired', 'no_angular_rate'])
def test_short_turn_never_confirms_unrelated_motion(rm, case):
    c = rm.RelativeController((0., 0., math.radians(5)), sample(rm, 0), 0, speed='fast')
    # Two delayed control frames exhaust the short travel budget before
    # a velocity report newer than the launch has arrived.
    for i in (3, 4, 5):
        cmd = c.step(sample(rm, i/10, age=.2), i/10)
    assert cmd == rm.ZERO and c.zero_since == .5
    with pytest.raises(ValueError, match='NO_MOTION_RESPONSE'):
        for i in range(6, 25):
            at = (i-2)/10
            active = {'post_zero_only': i in (8, 9), 'one_frame': i == 6,
                      'expired': i in (6, 9, 10), 'no_angular_rate': False}[case]
            yaw = 0. if case == 'post_zero_only' and i < 8 else math.radians(4.)
            obs = sample(rm, at, yaw=yaw, velocity=(0., 0., .2 if active else 0.))
            assert c.step(obs, i/10) == rm.ZERO
    assert not c.settled and not c.result()['turn_confirmed_after_zero']


@pytest.mark.parametrize('angle', [5, -5, 15, -15, 90, -90])
@pytest.mark.parametrize('lag', [0, 2])
def test_turn_buffers_delayed_imu_and_checks_real_yaw_response(rm, angle, lag):
    initial = sample(rm, 0)
    c = rm.RelativeController((0., 0., math.radians(angle)), initial, 0.,
                              trial_bias=(-.012, -.038), speed='slow')
    queue = deque([initial]*lag)
    yaw = rate = 0.
    for i in range(1, 200):
        t = i/10
        obs = sample(rm, t, yaw=yaw, velocity=(-.012, -.038, rate))
        queue.append(replace(obs, trial_stationary=abs(rate) < .02))
        cmd = c.step(queue.popleft(), t)
        if cmd is None:
            break
        assert cmd[:2] == (0., 0.) and cmd[2]*angle >= 0
        rate = .85*rate + .15*cmd[2]
        yaw += .1*rate
    assert cmd is None and c.result()['settled'] and c.result()['motion_response']['observed']
    assert abs(math.degrees(yaw)-angle) <= 3


@pytest.mark.parametrize('angle', [-360, -180, -90, 90, 180, 360])
def test_many_turn_steps_with_quiet_weight_transfers_cross_wrap(rm, angle):
    start = math.radians(179)
    c = rm.RelativeController((0., 0., math.radians(angle)), sample(rm, 0, yaw=start), 0, speed='fast')
    yaw = start
    for i in range(1, 500):
        # Each yaw pulse is separated by a quiet report. No consecutive pair.
        rate = math.copysign(.32, angle) if i%2 == 0 and c.zero_since is None else 0.
        yaw += rate*.1
        obs = sample(rm, i/10, yaw=math.remainder(yaw, math.tau), velocity=(0., 0., rate))
        cmd = c.step(obs, i/10)
        if cmd is None:
            break
        assert cmd[:2] == (0., 0.) and cmd[2]*angle >= 0
        if c.zero_since is not None:
            assert cmd == rm.ZERO
    result = c.result()
    assert cmd is None and result['settled'] and abs(result['error_deg']) <= 3
    assert result['motion_response']['turn_pulse_pairs'] > 30
    assert len(result['turn_trace']) == 24 and not result['corrections']


@pytest.mark.parametrize('case', ['imu_only', 'lio_only', 'quiet', 'reverse_between', 'expired'])
def test_turn_pulses_require_two_sensors_and_no_intervening_reversal(rm, case):
    c = rm.RelativeController((0., 0., 1.), sample(rm, 0), 0)
    with pytest.raises(ValueError, match='NO_MOTION_RESPONSE'):
        for i in range(1, 20):
            pulse = i in (2, 10) if case == 'expired' else not i%2
            speed = .1 if pulse else (-.1 if case == 'reverse_between' and i>1 else 0.)
            imu = .006*i if case not in ('lio_only', 'quiet') else 0.
            lio = .006*i if case not in ('imu_only', 'quiet') else 0.
            obs = sample(rm, i/10, yaw=lio, velocity=(0., 0., speed))
            c.step(replace(obs, yaw=imu), i/10)
    assert not c.response.observed


def test_turn_coast_is_vector_from_first_zero_not_difference_of_radii(rm):
    c = rm.RelativeController((0., 0., .15), sample(rm, 0), 0)
    c.step(sample(rm, .1), .1)
    assert c.step(sample(rm, .2, x=.02, yaw=.14, age=.03), .2) == rm.ZERO
    assert c.step(sample(rm, .3, y=.02, yaw=.15), .3) == rm.ZERO
    with pytest.raises(ValueError, match='UNEXPECTED_MOTION'):
        c.step(sample(rm, .4, y=.03, yaw=.15, velocity=(.19, 0., 0.)), .4)
    c.guard_stopped(.4)
    c.observe_guard_stop(sample(rm, .5, x=.01, yaw=.15), .5)
    result = c.result()
    assert result['turn_stop_xy_m'] == pytest.approx([.02, 0.])
    assert result['turn_stop_pose_age_ms'] == 30.
    assert result['turn_coast_xy_m'] == pytest.approx([-.01, 0.])
    assert result['turn_coast_peak_m'] == pytest.approx(math.hypot(.02,.02))
    assert c.command == rm.ZERO and not c.settled


def test_guard_stop_keeps_observing_past_drift_threshold_without_resuming(rm):
    c = rm.RelativeController((0., 0., -math.pi/2), sample(rm, 0), 0)
    c.step(sample(rm, .1), .1)
    with pytest.raises(ValueError, match='UNEXPECTED_MOTION'):
        c.step(sample(rm, .2, velocity=(.125, -.021, -.145)), .2)
    c.guard_stopped(.2)
    for i in range(3, 16):
        t = i/10
        obs = sample(rm, t, x=min(.07, .02*i), yaw=-.05)
        done = c.observe_guard_stop(obs, t)
        assert c.command == rm.ZERO and not c.settled
    assert done and c.result()['motion_guard']['drift_exceeded_after_zero']
    assert c.result()['actual_x_m'] == pytest.approx(.07)
    assert c.result()['turn_stop_pose_age_ms'] == 100.
    assert c.result()['turn_coast_peak_m'] == pytest.approx(.07)
    with pytest.raises(ValueError, match='UNEXPECTED_MOTION'):
        c.step(obs, t)


@pytest.mark.parametrize('direction', [-1, 1])
@pytest.mark.parametrize('speed', ['slow', 'normal', 'fast'])
def test_yaw_velocity_stream_with_stiction_brakes_without_reversing(rm, direction, speed):
    # Synthetic gait: no initial response below .12 rad/s. This is not a
    # calibrated robot threshold. Allow smaller rates once the turn starts.
    c = rm.RelativeController((0., 0., direction*math.radians(50)), sample(rm, 0), 0, speed=speed)
    yaw = rate = 0.
    phases = set()
    for i in range(1, 160):
        t = i/10
        cmd = c.step(sample(rm, t, yaw=yaw, velocity=(0., 0., rate)), t)
        phases.add(c.yaw_plan.phase)
        if cmd is None:
            break
        assert cmd[:2] == (0., 0.) and 0 <= direction*cmd[2] <= rm.SPEEDS[speed][1]
        if c.zero_since is not None:
            assert cmd == rm.ZERO
        rate = cmd[2] if yaw or abs(cmd[2]) >= .12 else 0.
        yaw += rate*.1
    assert c.settled and abs(c.result()['error_deg']) <= 3
    assert phases == {'launch', 'cruise', 'settle'}
    assert c.result()['nominal_turn_s'] == pytest.approx(math.radians(50)/rm.SPEEDS[speed][1])
    assert 2 <= c.result()['stop_aim_deg'] <= 3.001


@pytest.mark.parametrize('direction', [-1, 1])
@pytest.mark.parametrize('actual_rate', [.18, .45])
def test_fixed_turn_uses_measured_angle_not_nominal_duration(rm, direction, actual_rate):
    c = rm.RelativeController((0., 0., direction*math.pi/2), sample(rm, 0), 0, speed='normal')
    nominal = math.pi/2/.30
    yaw = rate = 0.
    for tick in range(1, 150):
        t = tick/10
        cmd = c.step(sample(rm, t, yaw=yaw, velocity=(0., 0., rate)), t)
        if cmd is None:
            break
        if c.zero_since is not None:
            assert cmd == rm.ZERO
            rate = 0.
        else:
            assert cmd == (0., 0., direction*.30)
            rate = direction*actual_rate
        yaw += .1*rate
    result = c.result()
    assert c.settled and result['heading_target_met']
    assert result['nominal_turn_s'] == pytest.approx(nominal)
    assert result['turn_command_s'] == pytest.approx(c.zero_since-.1)
    assert (result['turn_command_s'] > nominal) == (actual_rate < .30)
    assert abs(result['error_deg']) <= 3.


def test_turn_drive_budget_never_renews_on_slow_progress(rm):
    c = rm.RelativeController((0., 0., .8), sample(rm, 0), 0, speed='fast')
    assert c.result()['turn_drive_budget_s'] == 6.5
    with pytest.raises(ValueError, match='^TIMEOUT$'):
        for tick in range(1, 70):
            t = tick/10
            cmd = c.step(sample(rm, t, yaw=.007*(tick-1), velocity=(0.,0.,.07 if tick > 1 else 0.)), t)
            assert cmd == (0., 0., .4)
    assert t == pytest.approx(6.6) and not c.settled


def test_fixed_launch_without_rate_confirmation_still_aborts(rm):
    c = rm.RelativeController((0., 0., 1.), sample(rm, 0), 0, speed='fast')
    with pytest.raises(ValueError, match='NO_MOTION_RESPONSE'):
        for i in range(1, 18):
            cmd = c.step(sample(rm, i/10, yaw=.003*i), i/10)
            assert cmd == (0., 0., .40)
    assert i == 16 and not c.response.observed


def test_structured_result_distinguishes_rotation_drift_from_position_error(rm):
    turn = rm.RelativeController((0., 0., -math.pi/2), sample(rm, 0.), 0.)
    result = turn.result()
    assert result['requested']['x_m'] is None and result['requested']['angle_deg'] == -90
    assert result['target_error']['position_m'] is None and 'error' not in result
    assert result['target_error']['lio_angle_deg'] == result['error_deg'] == -90


def test_small_displacement_does_not_modulate_full_turn_rate(rm):
    c = rm.RelativeController((0., 0., 1.), sample(rm, 0), 0, speed='normal')
    c.step(sample(rm, .1), .1)
    for i in range(2, 7):
        cmd = c.step(sample(rm, i/10, x=.03 if i == 3 else .005,
                            yaw=.02*i, velocity=(0., 0., .2)), i/10)
        if i >= 3:
            assert c.yaw_plan.phase == 'cruise' and cmd[2] == .30
    assert c.response.observed


@pytest.mark.parametrize('angle,rows', [
    (10, [(101,-.0113,-.0391,.0049,0.,.009), (201,-.0157,-.039,.0144,.025,.009),
          (305,.0329,-.0415,.0003,.072,-.016)]),
    (30, [(103,-.0079,-.038,-.0015,0.,-.025), (203,-.0105,-.038,.0261,.036,.025),
          (304,.0326,-.0413,.0209,.058,.025)]),
])
def test_020_launch_veto_before_horizontal_surge(rm, angle, rows):
    # Replay the recorded feedback prefix, not a prediction of new dynamics.
    # The launch baseline must be the first quiet tick, not the admission frame.
    def frame(row):
        ms, vx, vy, wz, imu, lio = row
        return replace(sample(rm, ms/1000, yaw=math.radians(lio), velocity=(vx, vy, wz)),
                       yaw=math.radians(imu), trial_stationary=True)
    initial = replace(sample(rm, 0), trial_stationary=True)
    c = rm.RelativeController((0.,0.,math.radians(angle)), initial, 0., speed='slow',
                              trial_bias=(-.011895,-.038023))
    for row in rows[:2]:
        assert c.step(frame(row), row[0]/1000)[2] > 0
    with pytest.raises(ValueError, match='UNEXPECTED_MOTION'):
        c.step(frame(rows[2]), rows[2][0]/1000)
    guard = c.result()['motion_guard']
    assert guard['translation_without_yaw'] and not guard['speed_exceeded']
    assert guard['elapsed_ms'] == rows[2][0]
    c.guard_stopped(.31)
    assert c.command == rm.ZERO and not c.settled


@pytest.mark.parametrize('direction', [-1, 1])
@pytest.mark.parametrize('speed,limit', [('slow', .25), ('normal', .30), ('fast', .40)])
def test_fixed_turn_rate_across_launch_confirmation_and_pause(rm, direction, speed, limit):
    c = rm.RelativeController((0., 0., direction*1.5), sample(rm, 0), 0, speed=speed)
    for i in range(1, 5):
        obs = sample(rm, i/10, velocity=(0., 0., direction*.2 if i > 1 else 0.))
        obs = replace(obs, yaw=direction*.012*(i-1))  # LIO still at start
        assert c.step(obs, i/10) == pytest.approx((0., 0., direction*limit))
    assert c.result()['turn_evidence'] == 'rate_only'
    assert c.result()['turn_confirmed_ms'] is None
    assert c.result()['launch_yaw_rate_rad_s'] == pytest.approx(direction*limit)
    c.step(sample(rm, .5, yaw=direction*.04, velocity=(0., 0., direction*.2)), .5)
    assert c.result()['turn_confirmed_ms'] == 500
    assert c.result()['turn_evidence'] == 'turning'
    for i in range(6, 11):
        cmd = c.step(sample(rm, i/10, yaw=direction*.04, velocity=(0., 0., direction*.2)), i/10)
    assert c.result()['turn_evidence'] == 'paused' and cmd[2] == direction*limit
    assert c.last_progress == .5


def test_020_weak_counter_pulse_holds_but_surge_still_stops(rm):
    bias = (-.011895, -.038023)
    c = rm.RelativeController((0., 0., math.pi/6), sample(rm, 0), 0, trial_bias=bias, speed='slow')
    first = replace(sample(rm, .102, velocity=(-.0069,-.0382,.0038)), trial_stationary=True)
    assert c.step(first, .102)[2] == pytest.approx(.25)
    obs = sample(rm, .202, yaw=math.radians(-.029), velocity=(.0326,-.032,-.0325))
    assert c.step(replace(obs, yaw=math.radians(.128)), .202)[2] == pytest.approx(.25)
    assert c.result()['turn_evidence'] == 'opposite_pulse'
    with pytest.raises(ValueError, match='UNEXPECTED_MOTION'):
        c.step(sample(rm, .303, velocity=(.12198,-.02105,.097)), .303)
    assert c.result()['motion_guard']['speed_exceeded']


@pytest.mark.parametrize('direction', [-1, 1])
def test_020_launch_surge_requires_displacement(rm, direction):
    # A single rate pulse with real travel while both headings lag is a surge.
    c = rm.RelativeController((0., 0., direction*math.radians(10)), sample(rm, 0), 0,
                              trial_bias=(-.011895, -.038023), speed='slow')
    first = replace(sample(rm, .102, velocity=(-.0063, -.0376, -.0026)), trial_stationary=True)
    c.step(first, .102)
    obs = sample(rm, .204, yaw=direction*math.radians(.03), velocity=(.031, -.0314, -.0162))
    prior = c.step(replace(obs, yaw=direction*math.radians(.066)), .204)
    obs = sample(rm, .304, x=direction*.04, yaw=direction*math.radians(.136),
                 velocity=(.0969, -.021, direction*.1665))
    obs = replace(obs, yaw=direction*math.radians(.554))
    with pytest.raises(ValueError, match='UNEXPECTED_MOTION'):
        c.step(obs, .304)
    guard = c.result()['motion_guard']
    assert guard['launch_surge'] and not guard['speed_exceeded']
    assert guard['elapsed_ms'] == 304 and guard['prior_yaw_command_rad_s'] == prior[2]
    assert guard['frame_imu_deg'] == pytest.approx(direction*.554)
    assert guard['frame_lio_deg'] == pytest.approx(direction*.136)
    c.guard_stopped(.304)
    assert c.command == rm.ZERO


@pytest.mark.parametrize('direction', [-1, 1])
def test_020_single_pulse_without_displacement_is_not_a_surge(rm, direction):
    # The identical pulse at <3 cm displacement must not abort a normal launch.
    c = rm.RelativeController((0., 0., direction*math.radians(10)), sample(rm, 0), 0,
                              trial_bias=(-.011895, -.038023), speed='slow')
    first = replace(sample(rm, .102, velocity=(-.0063, -.0376, -.0026)), trial_stationary=True)
    c.step(first, .102)
    obs = sample(rm, .204, yaw=direction*math.radians(.03), velocity=(.031, -.0314, -.0162))
    c.step(replace(obs, yaw=direction*math.radians(.066)), .204)
    obs = sample(rm, .304, x=direction*.01, yaw=direction*math.radians(.136),
                 velocity=(.0969, -.021, direction*.1665))
    obs = replace(obs, yaw=direction*math.radians(.554))
    assert c.step(obs, .304)[2] == direction*.25
    assert 'motion_guard' not in c.result()


@pytest.mark.parametrize('direction', [-1, 1])
def test_progressing_turn_horizontal_speed_is_advisory_but_bounded(rm, direction):
    c = rm.RelativeController((0., 0., direction*1.), sample(rm, 0), 0)
    c.step(sample(rm, .1), .1)
    for i in (2, 3):
        c.step(sample(rm, i/10, yaw=direction*.02*(i-1), velocity=(0.,0.,direction*.2)), i/10)
    assert c.yaw_plan.evidence.state == 'turning'
    cmd = c.step(sample(rm, .4, yaw=direction*.06, velocity=(.12,0.,direction*.2)), .4)
    assert cmd[:2] == (0., 0.) and direction*cmd[2] > 0
    assert c.result()['turn_speed_warnings'] == 1
    assert c.result()['peak_horizontal_speed_m_s'] == .12
    assert c.motion_guard is None
    with pytest.raises(ValueError, match='UNEXPECTED_MOTION'):
        c.step(sample(rm, .5, yaw=direction*.08, velocity=(.251,0.,direction*.2)), .5)
    assert c.motion_guard['max_speed_m_s'] == .25


@pytest.mark.parametrize('goal,rows', [
    (-30, [(102,-.0122,-.0377,-.0016,0.,.006), (203,-.0065,-.0366,-.2745,-.964,.004),
           (303,.0657,-.0213,-.1493,-2.102,-1.109), (403,.12105,-.02079,-.2072,-3.421,-2.232)]),
    (-10, [(101,-.0103,-.0358,-.0058,0.,.008), (201,.0176,-.0295,-.2773,-1.09,.025),
           (302,.0794,-.0203,-.1199,-1.721,-1.436), (404,.0916,-.0237,-.1309,-2.421,-2.027),
           (505,.0762,-.0044,.0072,-2.56,-2.659), (606,.0988,-.0124,-.2015,-2.96,-2.412),
           (707,.0922,-.015,-.038,-3.359,-3.124), (807,.0957,-.0223,-.0763,-3.571,-3.35),
           (908,.09533,-.04878,-.06365,-4.721,-3.895)]),
    (-40, [(101,-.0096,-.0395,-.0026,-.004,-.009), (202,-.0037,-.0381,-.3194,-1.216,-.007),
           (306,.0663,-.0203,-.1627,-2.316,-1.234), (406,.11154,-.02693,-.25131,-3.635,-2.366)]),
])
def test_020_v17_right_turn_original_speed_guard_is_advisory(rm, goal, rows):
    # Rounded velocity and heading prefixes; synthetic XY and clocks. The old
    # rejected frame had no XY. Test the speed decision, not a completed turn.
    c = rm.RelativeController((0., 0., math.radians(goal)), sample(rm, 0), 0,
                              trial_bias=(-.011895, -.038023), speed='slow')
    for ms, vx, vy, wz, imu, lio in rows:
        t = ms/1000
        obs = sample(rm, t, yaw=math.radians(lio), velocity=(vx, vy, wz), x=.003)
        cmd = c.step(replace(obs, yaw=math.radians(imu), trial_stationary=True), t)
    assert cmd[2] < 0 and c.motion_guard is None and not c.settled
    assert c.result()['turn_speed_warnings'] == 1
    event = c.result()['first_turn_speed_warning']
    assert event['elapsed_ms'] == pytest.approx(ms)
    assert event['age_ms'] == (0., 0., 0.)
    assert event['source_elapsed_ms'] == pytest.approx([ms]*3)
    assert event['xy_m'] == pytest.approx((.003, 0.))
    with pytest.raises(ValueError, match='UNEXPECTED_MOTION'):
        c.step(sample(rm, t+.1, x=.02, yaw=math.radians(lio), velocity=(.26, 0., -.1)), t+.1)
    assert c.motion_guard['frame']['xy_m'] == pytest.approx((.02, 0.))
    assert c.result()['first_turn_speed_warning'] == event
    assert c.dx == pytest.approx(.003)


@pytest.mark.parametrize('direction', [-1, 1])
@pytest.mark.parametrize('case', ['fresh', 'repeat', 'no_advance', 'late', 'speed', 'reversal'])
def test_020_lagged_launch_requires_next_pose(rm, direction, case):
    # aef4a869: two distinct rate reports straddled one 10 Hz LIO sample.
    c = rm.RelativeController((0., 0., direction*math.radians(30)), sample(rm, 0), 0)
    def frame(t, imu, lio, vx, wz, age=0.):
        obs = sample(rm, t, x=.0063, y=.0027, yaw=direction*math.radians(lio),
                     velocity=(vx, -.0214, direction*wz))
        return replace(obs, yaw=direction*math.radians(imu),
                       clocks=(*obs.clocks[:2], (1000+t-age,t-age)))
    c.step(sample(rm,.202),.202)
    c.step(frame(.302,.371,0.,.004,.0117),.302)
    prior = frame(.403,1.587,.89,.0553,.2116,.02 if case=='late' else .008)
    c.step(prior,.403)
    obs = frame(.511,2.707,.89,.11 if case=='speed' else .10646,.2119)
    obs = replace(obs, clocks=(*obs.clocks[:2],prior.clocks[2]))
    if case in ('late','speed'):
        with pytest.raises(ValueError, match='UNEXPECTED_MOTION'):
            c.step(obs,.511)
        return
    assert c.step(obs,.511)[2] == pytest.approx(direction*.30)
    assert c.result()['lagged_launch'] and c.turn_drift_limit == .05
    assert c.yaw_plan.evidence.confirmed_at is None
    next_obs = frame(.630,3.899,.89 if case=='no_advance' else 3.788,.0919,
                     -.12 if case=='reversal' else -.0334)
    if case=='repeat':
        next_obs = replace(next_obs, position=prior.position, clocks=(*next_obs.clocks[:2],prior.clocks[2]))
    if case!='fresh':
        with pytest.raises(ValueError, match='UNEXPECTED_MOTION'):
            c.step(next_obs,.630)
        assert c.motion_guard['recheck_failed']
    else:
        assert c.step(next_obs,.630)[2] == pytest.approx(direction*.30)
        assert c.yaw_plan.evidence.confirmed_at == .630 and not c.launch_recheck


def test_repeated_lio_cannot_refresh_dual_progress(rm):
    c = rm.RelativeController((0., 0., 1.), sample(rm, 0), 0)
    c.step(sample(rm, .1), .1)
    for i in (2, 3):
        obs = replace(sample(rm, i/10, yaw=.05, velocity=(0.,0.,.15)), yaw=.015)
        c.step(obs, i/10)
    new = sample(rm, .4, yaw=.05, velocity=(0.,0.,.15))
    c.step(replace(new, clocks=(*new.clocks[:2], obs.clocks[2])), .4)
    assert c.last_progress == .3 and c.turn_drift_limit == .05
    c.step(sample(rm, .5, yaw=.055, velocity=(0.,0.,.15)), .5)
    assert c.last_progress == .5 and c.turn_drift_limit == pytest.approx(.693, abs=1e-3)


@pytest.mark.parametrize('sign', [-1, 1])
@pytest.mark.parametrize('limit,tau,elapsed,imu,lio,rate', [
    (.25, .9, .615, 7.678, 5.801, .2616),  # 020 fb42ae5 at first zero
    (.40, .343, .611, 12.725, 10., .40),  # 0c584bc with synthetic lagging LIO/rate
])
def test_pulsed_launch_does_not_freeze_excessive_coast(rm, sign, limit, tau, elapsed, imu, lio, rate):
    plan = rm.YawRatePlan(sign*math.radians(20), limit, False)
    plan.fixed_rate(0.)
    plan.evidence.state = 'turning'
    plan.coast_s = tau
    obs = sample(rm, elapsed, velocity=(0., 0., sign*rate))
    prev = sample(rm, elapsed-.1)
    a, b = sign*math.radians(imu), sign*math.radians(lio)
    remaining = math.radians(20-imu)
    assert plan.stop_margin(obs, prev, elapsed, a, 0.) > remaining
    stale = replace(obs, clocks=(*obs.clocks[:2], prev.clocks[2]))
    assert plan.stop_margin(stale, prev, elapsed, a, b) > remaining
    assert not plan.coast_rejected
    assert plan.stop_margin(obs, prev, elapsed, a, b) < remaining
    assert plan.coast_rejected and plan.coast_s == tau


def test_terminal_yaw_rate_does_not_reaccelerate_on_pause(rm):
    plan = rm.YawRatePlan(-1., .3, True)
    def step(remaining, closing):
        return plan.trial_rate(remaining=remaining, dt=.1, latency=.45, closing=closing,
                         confirmed=True, caution=False)
    assert step(.6, .05) < 0
    rates = [abs(step(space, rate)) for space, rate in [(.17,.25), (.12,.22), (.13,0.), (.08,0.)]]
    assert rates == sorted(rates, reverse=True) and plan.braking


def test_weight_transfer_preserves_fixed_yaw_and_horizontal_speed_guard(rm):
    c = rm.RelativeController((0., 0., 1.), sample(rm, 0), 0, speed='fast')
    for i in range(1, 9):
        cmd = c.step(sample(rm, i/10), i/10)
        assert cmd[2] == .40
    for i in range(9, 13):
        cmd = c.step(sample(rm, i/10, yaw=.02*(i-8), velocity=(0., 0., .2)), i/10)
        assert cmd[2] == .40
    assert c.step(sample(rm, 1.3, yaw=.1, velocity=(.08, 0., .15)), 1.3)[2] == .40
    assert c.step(sample(rm, 1.4, yaw=.11, velocity=(.103, 0., .15)), 1.4)[2] == .40
    assert c.result()['turn_speed_warnings'] == 1
    with pytest.raises(ValueError, match='UNEXPECTED_MOTION'):
        c.step(sample(rm, 1.5, yaw=.12, velocity=(.251, 0., .15)), 1.5)


def test_stale_pose_never_expands_success_tolerance(rm):
    ctrl = rm.RelativeController((.2, 0., 0.), sample(rm, 0.), 0.)
    ctrl.step(sample(rm, .1), .1)
    with pytest.raises(ValueError, match='STALE_FEEDBACK'):
        ctrl.step(sample(rm, .3, x=.16, age=.26), .3)
    assert not ctrl.result()['settled']


@pytest.mark.parametrize('on_stop', [False, True])
def test_turn_stops_for_position_drift_even_below_speed_guard(rm, on_stop):
    c = rm.RelativeController((0., 0., .15), sample(rm, 0), 0, allow_trim=True)
    cmd = c.step(sample(rm, .1), .1)
    assert cmd == (0., 0., .30)
    yaw = .14 if on_stop else .05
    cmd = c.step(sample(rm, .2, x=.028, yaw=yaw), .2)
    assert (cmd == rm.ZERO) is on_stop
    with pytest.raises(ValueError, match='ROTATION_DRIFT'):
        c.step(sample(rm, .3, x=.051, yaw=yaw), .3)
    result = c.result()
    assert result['error_m'] == result['peak_turn_drift_m'] == .051
    assert result['heading_target_met'] is None
    assert not result['settled'] and not result['corrections']


@pytest.mark.parametrize('direction', [1, -1])
def test_x_only_never_steers_sideways_and_aborts_lateral_drift(rm, direction):
    with pytest.raises(ValueError, match='UNSUPPORTED_MOTION_AXES'):
        rm.RelativeController((.2, .1, 0.), sample(rm, 0), 0)
    c = rm.RelativeController((.2*direction, 0., 0.), sample(rm, 0), 0, allow_trim=True)
    vx, vy, wz = c.step(sample(rm, .1, y=.025, yaw=.05), .1)
    assert direction*vx > 0 and vy == 0 and wz < 0
    with pytest.raises(ValueError, match='LATERAL_DRIFT'):
        c.step(sample(rm, .2, y=.051), .2)
    assert c.result()['actual_y_m'] == .051 and 'y_m' not in c.result()


def test_x_trim_never_chases_sideways_error(rm):
    c = rm.RelativeController((.1, 0., 0.), sample(rm, 0), 0, allow_trim=True)
    c.step(sample(rm, .1), .1)
    for i in (2, 3):
        c.step(sample(rm, i/10, x=.02*i, velocity=(.08, 0., 0.)), i/10)
    with pytest.raises(ValueError, match='FINAL_POSITION_ERROR'):
        for i in range(4, 13):
            assert c.step(sample(rm, i/10, x=.081, y=.048), i/10) == rm.ZERO
    assert c.corrections == 0


@pytest.mark.parametrize('direction', [-1, 1])
def test_confirmed_turn_radius_scales_with_target_from_start(rm, direction):
    # 0.5 rad (28.6°) > 20° → 0.40 + 0.45*(0.5-π/9) ≈ 0.468 m.
    c = rm.RelativeController((0., 0., direction*.5), sample(rm, 0), 0)
    limit = c._confirmed_drift_limit()
    assert limit == pytest.approx(.46795, abs=1e-3)
    for i, x in enumerate((0., .01, .02, .08, .14, .20, .26, .32, .38, .44), 1):
        obs = sample(rm, i/10, x=x, yaw=direction*.03*(i-1),
                     velocity=(0., 0., direction*.3 if i > 1 else 0.))
        cmd = c.step(obs, i/10)
        assert cmd[:2] == (0., 0.)
        assert c.result()['turn_drift_limit_m'] == (.05 if i < 3 else limit)
    assert c.peak_drift == pytest.approx(.44)
    with pytest.raises(ValueError, match='ROTATION_DRIFT'):
        c.step(sample(rm, 1.2, x=.47, y=.01, yaw=direction*.33), 1.2)
    assert c.observed_pose.position == (.47, .01, direction*.33)
    assert not c.settled


def test_confirmed_drift_limit_scales_with_target_angle(rm):
    c = rm.RelativeController((0., 0., .2), sample(rm, 0), 0)  # below the 20° switch
    assert c._confirmed_drift_limit() == .40
    c = rm.RelativeController((0., 0., math.radians(20)), sample(rm, 0), 0)
    assert c._confirmed_drift_limit() == .40  # exactly at the switch
    for angle, limit in [(math.pi/2, .9498), (math.pi, 1.6566), (2*math.pi, 3.0704)]:
        c = rm.RelativeController((0., 0., angle), sample(rm, 0), 0)
        assert c._confirmed_drift_limit() == pytest.approx(limit, abs=1e-3)


@pytest.mark.parametrize('case', ['trial', 'no_rate', 'no_lio_yaw', 'no_imu_yaw', 'cross_on_confirmation'])
def test_unverified_turn_retains_launch_guard(rm, case):
    c = rm.RelativeController((0., 0., .2), sample(rm, 0), 0, rotation_test_only=case=='trial')
    c.step(sample(rm, .1), .1)
    with pytest.raises(ValueError, match='ROTATION_DRIFT'):
        for i in range(2, 5):
            yaw = .025*(i-1)
            x = .051 if i == 4 or (case == 'cross_on_confirmation' and i == 3) else .01
            obs = sample(rm, i/10, x=x, yaw=0. if case=='no_lio_yaw' else yaw,
                         velocity=(0., 0., 0. if case=='no_rate' else .25))
            c.step(replace(obs, yaw=0. if case=='no_imu_yaw' else yaw), i/10)
    assert c.result()['turn_drift_limit_m'] == .05


@pytest.mark.parametrize('case', ['pair', 'single', 'surge', 'fast', 'drift', 'repeated'])
def test_020_second_rate_on_confirmation_frame(rm, case):
    # 18:32:38: current signed rate completes a pair. The second attempt
    # at 18:32:55 lacked the first pulse AND sufficient LIO: still refuse it.
    c = rm.RelativeController((0., 0., math.radians(20)), sample(rm,0), 0,
                              speed='slow', trial_bias=(-.011895,-.038023))
    c.step(sample(rm,.206),.206)
    pulse = -.0098 if case in ('single','surge') else .0371
    obs = sample(rm,.308,x=-.0044,yaw=math.radians(.144),velocity=(.0354,-.0262,pulse))
    c.step(replace(obs,yaw=math.radians(.343)),.308)
    obs = sample(rm,.410,x=.02 if case=='drift' else .006,
                 yaw=math.radians(.364 if case=='surge' else .678),
                 velocity=(.111 if case=='fast' else .10218,-.02115,.23234))
    obs = replace(obs,yaw=math.radians(1.282))
    if case=='repeated':
        obs = replace(obs,clocks=obs.clocks[:2]+(c.previous.clocks[2],))
    if case != 'pair':
        with pytest.raises(ValueError,match='UNEXPECTED_MOTION'):
            c.step(obs,.410)
        return
    assert c.step(obs,.410)==(0.,0.,.25)
    assert c.response.observed and c.result()['turn_confirmed_ms']==410
    assert c.turn_drift_limit==.05 and c.turn_speed_warnings==1


def _large_turn_to_zero(rm, direction):
    # 90° turn with displacement growing toward the dynamic limit, so the
    # drive stays inside it and stops on the angle approach, not on radius.
    c = rm.RelativeController((0.,0.,direction*math.pi/2),sample(rm,0),0)
    for i in range(51):
        t = (i+1)/10
        cmd = c.step(sample(rm,t,x=.0178*i,yaw=direction*.0308*i,
                            velocity=(0.,0.,direction*.30 if i else 0.)),t)
        if cmd==rm.ZERO:
            break
    assert c.coast_verified and c.zero_since==t and c.stop_turn*direction > math.radians(85.)
    return c,t


@pytest.mark.parametrize('direction', [-1,1])
@pytest.mark.parametrize('case', ['quiet','radius','coast_vector','off_heading','late','speed'])
def test_large_turn_overshoots_radius_only_at_zero(rm,direction,case):
    c,t = _large_turn_to_zero(rm,direction)
    yaw = direction*math.pi/2
    limit = c.turn_drift_limit
    if case=='late':
        for i in range(1,11):
            assert c.step(sample(rm,t+i/10,x=limit-.02,yaw=yaw,velocity=(.06,0.,0.)),t+i/10)==rm.ZERO
        t += 1.
    if case=='quiet':
        obs = sample(rm,t+.1,x=limit+.01,yaw=yaw,velocity=(.12,0.,0.))
    elif case=='radius':
        obs = sample(rm,t+.1,x=limit+.05,yaw=yaw,velocity=(0.,0.,0.))
    elif case=='coast_vector':
        obs = sample(rm,t+.1,x=limit-.001,y=.09,yaw=yaw,velocity=(0.,0.,0.))
    elif case=='off_heading':
        obs = sample(rm,t+.1,x=limit+.01,yaw=yaw+.07,velocity=(0.,0.,0.))
        obs = replace(obs, yaw=yaw)  # LIO drifts off while IMU stays at target
    elif case=='late':
        obs = sample(rm,t+.1,x=limit+.01,yaw=yaw,velocity=(0.,0.,0.))
    else:  # speed
        obs = sample(rm,t+.1,x=limit-.001,yaw=yaw,velocity=(.19,0.,0.))
    if case!='quiet':
        with pytest.raises(ValueError, match='UNEXPECTED_MOTION' if case=='speed' else 'ROTATION_DRIFT'):
            c.step(obs,t+.1)
        assert c.command==rm.ZERO and not c.settled
        return
    assert c.step(obs,t+.1)==rm.ZERO
    assert c.result()['coast_radius_used'] and not c.settled and c.turn_drift_limit==pytest.approx(limit)
    for i in range(2,10):
        cmd = c.step(sample(rm,t+i/10,x=limit+.01,yaw=yaw),t+i/10)
        if cmd is None:
            break
        assert cmd==rm.ZERO
    assert c.settled and c.result()['heading_target_met']


@pytest.mark.parametrize('case', ['quiet','settle','fast','heading','radius','travel','late','limit'])
def test_post_zero_weight_transfer_020(rm,case):
    # 20° turn, post-zero weight transfer. With the target already met, bounded
    # foothold adjustment (≤0.18 m/s) is tolerated while the radius holds.
    c = rm.RelativeController((0.,0.,math.radians(20)),sample(rm,0),0,speed='slow')
    for i in range(15):
        t = (i+1)/10
        cmd = c.step(sample(rm,t,x=.009*i,yaw=.026*i,velocity=(0.,0.,.25 if i else 0.)),t)
        if cmd==rm.ZERO:
            break
    assert c.coast_verified and c.turn_stop_xy is not None
    yaw=math.radians(19.87)
    def pulse(dt, vx=.13355, dx=.015, yaw_off=0.):
        return c.step(sample(rm,t+dt,x=c.turn_stop_xy[0]+dx,
                             yaw=yaw+yaw_off,velocity=(vx,-.03436,.08465)),t+dt)
    if case in ('fast', 'travel'):
        with pytest.raises(ValueError,match='UNEXPECTED_MOTION'):
            pulse(.1, vx=.19 if case=='fast' else .13, dx=.081 if case=='travel' else .015)
        return
    if case=='late':
        for dt in (.2, .4, .6, .79):
            assert pulse(dt, vx=.11)==rm.ZERO
        with pytest.raises(ValueError,match='UNEXPECTED_MOTION'):
            pulse(.81, vx=.11)
        return
    if case=='limit':
        assert c.step(sample(rm,t+.1,x=c.turn_stop_xy[0],yaw=yaw,velocity=(.18,0.,0.)),t+.1)==rm.ZERO
        assert c.result()['coast_spike_observed'] and c.settling is None
        return
    if case=='heading':
        obs = sample(rm, t+.1, x=c.turn_stop_xy[0]+.015, yaw=yaw,
                     velocity=(.09,-.03436,.08465))
        with pytest.raises(ValueError, match='HEADING_DRIFT'):
            c.step(replace(obs, position=(obs.position[0], obs.position[1], yaw+.16)), t+.1)
        return
    assert pulse(.1)==rm.ZERO and c.result()['coast_spike_observed'] and not c.settled
    if case=='quiet':
        assert c.turn_speed_warnings >= 1
    elif case=='settle':
        assert pulse(.19, vx=.17)==rm.ZERO  # still within settling tolerance
    else:  # radius: repeated small foothold steps cross the active radius
        for j in range(1, 12):
            dx = c.turn_stop_xy[0] + .04*j
            if dx > c.turn_drift_limit:
                with pytest.raises(ValueError, match='ROTATION_DRIFT'):
                    c.step(sample(rm, t+.1+j/10, x=dx, yaw=yaw,
                                  velocity=(.08,-.034,.08)), t+.1+j/10)
                return
            assert c.step(sample(rm, t+.1+j/10, x=dx, yaw=yaw,
                                 velocity=(.08,-.034,.08)), t+.1+j/10)==rm.ZERO
        raise AssertionError('radius never crossed')


@pytest.mark.parametrize('direction', [-1, 1])
@pytest.mark.parametrize('case', ['slow', 'fast', 'repeat', 'too_fast', 'same_sign', 'too_far', 'no_recovery'])
def test_020_counter_pulse_never_restarts(rm, direction, case):
    c = rm.RelativeController((0.,0.,direction*math.radians(20)), sample(rm,0),0)
    for i in range(15):
        t = (i+1)/10
        if c.step(sample(rm,t,x=.009*i,yaw=direction*.026*i,
                         velocity=(0.,0.,direction*.25 if i else 0.)),t)==rm.ZERO:
            break
    assert c.coast_verified
    x0=c.turn_stop_xy[0]
    def tick(i,dx,angle,v):
        return c.step(sample(rm,t+i/10,x=x0+dx,yaw=direction*math.radians(angle),
                             velocity=(*v[:2],direction*v[2])),t+i/10)
    fast = case=='fast'
    for i in range(1,5):
        assert tick(i,(.009 if fast else .016)*i,20.34 if fast else 19.904,(.06,0.,.047))==rm.ZERO
    v = (.08922,-.04944,-.39415) if fast else (.09627,-.0458,-.37526)
    dx = .047 if fast else .0801
    if case in ('too_fast','same_sign','too_far'):
        with pytest.raises(ValueError,match='UNEXPECTED_MOTION'):
            tick(5,.086 if case=='too_far' else dx,19.38,(*v[:2],{'same_sign':.375,'too_fast':-.43}.get(case,v[2])))
        return
    assert tick(5,dx,20.06 if fast else 19.38,v)==rm.ZERO
    assert c.result()['counter_pulse'] and not c.settled and c.settling is None
    if case in ('repeat','no_recovery'):
        with pytest.raises(ValueError,match='UNEXPECTED_MOTION'):
            tick(6,dx,20.,v if case=='repeat' else (0.,0.,-.28))
        assert c.motion_guard['recheck_failed']
        return
    for i in range(6,15):
        cmd=tick(i,dx,20.,(.04,-.05,.088) if i==6 else (0.,0.,0.))
        if cmd is None:
            break
        assert cmd==rm.ZERO
    assert c.settled and i>=11


def _short_coast_020(rm):
    # -5 degree prefix from 020. LIO trails IMU at the first zero command.
    c = rm.RelativeController((0., 0., math.radians(-5)), sample(rm, 0), 0)
    c.step(sample(rm, .102), .102)
    for t, imu, lio, vx, wz in [(.202, -1.521, -.001, .0193, -.3783),
                                (.303, -3.065, -.793, .0738, -.3155)]:
        obs = sample(rm, t, yaw=math.radians(lio), velocity=(vx, -.0207, wz))
        cmd = c.step(replace(obs, yaw=math.radians(imu)), t)
    assert cmd == rm.ZERO and c.turn_drift_limit == .05
    return c


def test_020_short_coast_waits_for_quiet_window_after_one_pulse(rm):
    c = _short_coast_020(rm)
    for t, x, yaw, vx, vy, wz in [(.403, .0201, -3.839, .0868, -.0278, .0085),
                                 (.504, .0201, -3.839, .0903, -.0058, .1485),
                                 (.604, .0334, -3.519, .1176, -.013, -.1099),
                                 (.705, .0516, -2.931, .0734, -.0158, .0365),
                                 (.805, .0668, -2.923, .0601, -.0238, .0063),
                                 (.905, .0698, -3.817, .0663, -.0509, -.1983)]:
        assert c.step(sample(rm, t, x=x, yaw=math.radians(yaw), velocity=(vx,vy,wz)), t) == rm.ZERO
    assert c.turn_drift_limit == .10 and c.result()['coast_spike_observed']
    assert not c.settled and c.settling is None
    for i in range(10, 17):
        cmd = c.step(sample(rm, i/10, x=.082, yaw=math.radians(-3.365)), i/10)
        if cmd is None:
            break
        assert cmd == rm.ZERO
    assert i >= 14 and c.settled and c.result()['heading_target_met']
    assert c.turn_command_s == pytest.approx(.201)


@pytest.mark.parametrize('case', ['second', 'late', 'fast', 'heading', 'radius', 'cross_before_confirm', 'unverified'])
def test_coast_exception_is_bounded_and_cannot_resume(rm, case):
    c = _short_coast_020(rm)
    yaw = math.radians(-3.5)
    if case == 'unverified':
        assert not c.coast_verified
        with pytest.raises(ValueError, match='UNEXPECTED_MOTION'):
            c.step(sample(rm, .4, x=.02, yaw=yaw, velocity=(.11,0.,0.)), .4)
        return
    if case == 'cross_before_confirm':
        with pytest.raises(ValueError, match='ROTATION_DRIFT'):
            c.step(sample(rm, .4, x=.051, yaw=yaw), .4)
        return
    assert c.step(sample(rm, .4, x=.02, yaw=yaw), .4) == rm.ZERO
    if case == 'second':
        # A second small foothold pulse inside the settling tolerance is advisory.
        assert c.step(sample(rm, .5, x=.03, yaw=yaw, velocity=(.11,0.,0.)), .5) == rm.ZERO
        assert c.step(sample(rm, .6, x=.04, yaw=yaw, velocity=(.12,0.,0.)), .6) == rm.ZERO
        assert c.turn_speed_warnings >= 2 and not c.settled
        return
    if case == 'late':
        assert c.step(sample(rm, .7, x=.04, yaw=yaw, velocity=(.11,0.,0.)), .7) == rm.ZERO
        return
    obs = sample(rm, .6, x=.101 if case == 'radius' else .04,
                 yaw=yaw, velocity=(.19 if case == 'fast' else .08 if case == 'radius' else .11,0.,0.))
    if case == 'heading':
        obs = replace(obs, position=(obs.position[0], obs.position[1], yaw+.1))
    with pytest.raises(ValueError, match='ROTATION_DRIFT' if case == 'radius' else 'UNEXPECTED_MOTION'):
        c.step(obs, .6)
    assert c.command == rm.ZERO and not c.settled


@pytest.mark.parametrize('final_x', [.39, .401])
def test_confirmed_turn_coast_respects_latched_radius(rm, final_x):
    c = rm.RelativeController((0.,0.,.16), sample(rm, 0), 0)
    c.step(sample(rm, .1), .1)
    c.step(sample(rm, .2, x=.01, yaw=.05, velocity=(0.,0.,.2)), .2)
    assert c.step(sample(rm, .3, x=.02, yaw=.14, velocity=(0.,0.,.2)), .3) == rm.ZERO
    for i,x in enumerate((.07,.12,.17,.22,.27,.32,.37), 4):
        assert c.step(sample(rm, i/10, x=x, yaw=.16), i/10) == rm.ZERO
    if final_x > .40:
        with pytest.raises(ValueError, match='ROTATION_DRIFT'):
            c.step(sample(rm, 1.1, x=final_x, yaw=.16), 1.1)
        return
    for i in range(11, 20):
        cmd = c.step(sample(rm, i/10, x=final_x, yaw=.16), i/10)
        if cmd is None:
            break
        assert cmd == rm.ZERO
    assert c.settled and c.result()['heading_target_met'] and not c.corrections


@pytest.mark.parametrize('direction', [-1, 1])
def test_turn_has_no_translation_objective_or_trim(rm, monkeypatch, direction):
    # Tighten only translation accuracy, not the independent drift guard.
    monkeypatch.setattr(rm, 'POSITION_TOLERANCE', .001)
    c = rm.RelativeController((0., 0., direction*.16), sample(rm, 0), 0, allow_trim=True)
    assert c.result()['heading_target_met'] is None
    for i in range(1, 14):
        yaw = direction*(0. if i == 1 else .05 if i == 2 else .15)
        rate = direction*.2 if i in (2, 3) else 0.
        cmd = c.step(sample(rm, i/10, x=.018 if i>=3 else 0., yaw=yaw,
                            velocity=(0., 0., rate)), i/10)
        if cmd is None:
            break
        assert cmd[:2] == (0., 0.)
    result = c.result()
    assert cmd is None and result['heading_target_met'] and result['settled']
    assert result['turn_displacement_m'] == pytest.approx(.018)
    assert not result['corrections']


def test_stop_reports_post_coast_pose_in_initial_frame(rm):
    start = math.pi/2
    c = rm.RelativeController((0., 0., .16), sample(rm, 0, yaw=start), 0)
    c.step(sample(rm, .1, yaw=start), .1)
    c.step(sample(rm, .2, yaw=start+.05, velocity=(0., 0., .2)), .2)
    assert c.step(sample(rm, .3, yaw=start+.14, velocity=(0., 0., .2)), .3) == rm.ZERO
    for i in range(4, 13):
        cmd = c.step(sample(rm, i/10, y=.012, yaw=start+.17), i/10)
        if cmd is None:
            break
        assert cmd == rm.ZERO
    result = c.result()
    assert cmd is None and result['stage'] == 'settled'
    assert result['actual_angle_deg'] == pytest.approx(math.degrees(.17))
    assert result['actual_x_m'] == pytest.approx(.012)
    assert result['actual_y_m'] == pytest.approx(0)
    assert result['error_deg'] == pytest.approx(math.degrees(-.01))


def test_imu_at_target_but_lio_not_aligned_fails_stopped(rm):
    c = rm.RelativeController((0., 0., .16), sample(rm, 0), 0)
    with pytest.raises(ValueError, match='FINAL_HEADING_ERROR'):
        for i in range(1, 12):
            obs = replace(sample(rm, i/10, yaw=.09), yaw=.16)
            assert c.step(obs, i/10) == rm.ZERO
    assert not c.result()['settled']


@pytest.mark.parametrize('vx,age,continue_crawl', [(-.08644,.065,True), (-.105,.065,False),
                                                  (-.08644,.15,False), (-.095,.065,True), (-.099,.065,False)])
def test_reverse_020_downshift_adjusts_only_verified_deceleration(rm, vx, age, continue_crawl):
    c = rm.RelativeController((-.30, 0., 0.), sample(rm, 0), 0)
    c.reverse_braking = c.response.observed = True
    c.command = (-.03,0.,0.)
    c.approach_speed = .0911873
    c.approach_anchor = (1000.05, -.25)
    prior = sample(rm, .1, x=-.24716, velocity=(-.10235,0.,0.))
    obs = sample(rm, .25, x=-.25532, velocity=(vx,0.,0.), age=age)
    aim = c._approach_aim(obs, .25, prior)
    assert (aim < .30-.25532) == continue_crawl
    assert .02 <= aim <= .05 and 0 <= c.reverse_lead_credit <= .02
    if continue_crawl:
        assert aim == pytest.approx(.02696, abs=.0001)


@pytest.mark.parametrize('case', ['020', 'no_bias', 'stale', 'accelerating', 'no_travel', 'trim'])
def test_reverse_50cm_downshift_on_020(rm, case):
    bias = None if case == 'no_bias' else (-.011895, -.038023)
    c = rm.RelativeController((-.50, 0., 0.), sample(rm, 0), 0, trial_bias=bias)
    c.reverse_braking = c.response.observed = True
    c.command = (-.03, 0., 0.)
    c.corrections = int(case == 'trim')
    c.dx = -.45892
    c.approach_anchor = (1003.70, -.45)
    c.approach_speed = .0924663
    prev = sample(rm, 3.674, x=c.dx if case=='no_travel' else -.44042,
                  velocity=(-.09 if case=='accelerating' else -.10429,0.,0.), age=.09)
    obs = sample(rm, 3.780, x=c.dx, velocity=(-.10032,0.,0.), age=.11 if case=='stale' else .0079)
    aim = c._approach_aim(obs, 3.780, prev)
    assert (aim < abs(c.x-c.dx)) == (case == '020')
    assert c.reverse_credit_now == pytest.approx(.01 if case == '020' else 0.)


def test_v22_reverse_30cm_does_not_stop_at_25_355cm(rm):
    c = rm.RelativeController((-.30, 0., 0.), sample(rm, 0), 0)
    c.reverse_braking = c.response.observed = True
    c.command = (-.03, 0., 0.)
    c.approach_speed = .09925816
    c.approach_anchor = (1002.65, -.24954)
    prior = sample(rm, 2.659, x=-.24954, velocity=(-.10017, 0., 0.))
    obs = sample(rm, 2.763, x=-.25355, velocity=(-.07705, 0., 0.), age=.0445)
    aim = c._approach_aim(obs, 2.763, prior)
    assert aim == pytest.approx(.029083, abs=.00001) and aim < .30-.25355
    assert c.reverse_lead_credit == pytest.approx(.02) and c.x == -.30


@pytest.mark.parametrize('case', ['confirmed', 'no_rate', 'lio_lags', 'too_fast', 'too_far', 'stale'])
def test_020_slow_launch_confirmation_frame(rm, case):
    # 18:09:47 +20° guard prefix. Replaying observations tests decisions only.
    c = rm.RelativeController((0., 0., math.radians(20)), sample(rm, 0.), 0.,
                              speed='slow', trial_bias=(-.011895, -.038023))
    for t, vx, vy, wz, imu, lio, x in [(.101,-.0139,-.0382,.0027,0.,-.022,.0016),
                                       (.201,.0204,-.0316,.0396,.14,-.013,.0021),
                                       (.302,.0813,-.0206,.1682,.81,.211,.0036)]:
        obs = sample(rm, t, x=x, yaw=math.radians(lio), velocity=(vx,vy,0. if case=='no_rate' else wz))
        assert c.step(replace(obs, yaw=math.radians(imu), trial_stationary=t==.101), t) == (0.,0.,.25)
    obs = sample(rm, .404, x=.036 if case=='too_far' else .029815, y=.002324,
                 yaw=math.radians(.3 if case=='lio_lags' else 1.297),
                 velocity=(.151 if case=='too_fast' else .13433,-.02375,.12689))
    obs = replace(obs, yaw=math.radians(1.51))
    if case == 'stale':
        obs = replace(obs, clocks=obs.clocks[:2]+(c.previous.clocks[2],))
    if case != 'confirmed':
        with pytest.raises(ValueError, match='UNEXPECTED_MOTION'):
            c.step(obs, .404)
        return
    assert c.step(obs, .404) == (0.,0.,.25)
    assert c.result()['turn_confirmed_ms']==404 and c.turn_drift_limit==.05
    assert c.turn_speed_warnings==1


@pytest.mark.parametrize('tier', ['slow','normal','fast'])
def test_020_fast_reverse_brakes_on_actual_target_not_virtual_offset(rm, tier):
    c = rm.RelativeController((-.4,0.,0.), sample(rm,0), 0, speed=tier)
    c.reverse_braking = c.response.observed = True
    c.command = (-.02785,0.,0.)
    c.approach_speed = .090475
    c.approach_anchor = (1003.19,-.35358)
    prior = sample(rm,3.206,x=-.35358,velocity=(-.09193,0.,0.))
    obs = sample(rm,3.308,x=-.35945,velocity=(-.08207,0.,0.),age=.022)
    assert c._approach_aim(obs,3.308,prior) == pytest.approx(.022704,abs=.00001)
    assert c.reverse_credit_now == .02
    c.remaining = .031
    c.last_progress = 3.2
    assert -.028 <= c._track(.1,3.308)[0] <= -.025
    assert c.result()['reverse_plan_offset_m'] == .02 and c.result()['requested']['x_m']==-.4


@pytest.mark.parametrize('case', ['recover','still_reverse','stale','neutral','backwards','strong'])
def test_forward_weak_pair_needs_positive_lio_then_immediate_recovery(rm, case):
    c = rm.RelativeController((.4,0.,0.),sample(rm,0.),0.,speed='slow')
    for i,v in enumerate((0.,.08,.08,-.035),1):
        c.step(sample(rm,i/10,x=.009*(i-1),velocity=(v,0.,0.)),i/10)
    obs = sample(rm,.5,x=.021 if case=='backwards' else .036,
                 velocity=(-.05 if case=='strong' else -.034,0.,0.))
    if case in ('backwards','strong'):
        with pytest.raises(ValueError,match='MOTION_REVERSED'):
            c.step(obs,.5)
        return
    assert 0 < c.step(obs,.5)[0] <= .03
    assert c.result()['motion_response']['reverse_disagreements']==1
    if case=='recover':
        assert c.step(sample(rm,.6,x=.045,velocity=(.08,0.,0.)),.6)[0]>0
    else:
        with pytest.raises(ValueError,match='MOTION_REVERSED'):
            c.step(obs if case=='stale' else sample(rm,.6,x=.045,velocity=(0. if case=='neutral' else -.034,0.,0.)),.6)


@pytest.mark.parametrize('goal', [(.3,0.,0.),(0.,0.,.4)])
def test_post_admission_jitter_waits_with_zero_until_quiet(rm, goal):
    c = rm.RelativeController(goal,sample(rm,0.),0.)
    for i in range(1,5):
        v = .035 if i<=2 else 0.
        assert c.step(sample(rm,i/10,velocity=(v,0.,0.)),i/10)==rm.ZERO
        assert not c.started and c.response.since is None
    assert c.step(sample(rm,.51),.51)!=rm.ZERO
    assert c.result()['launch_waited'] and c.deadline==rm.TIMEOUT


@pytest.mark.parametrize('case', ['timeout','motion','yaw','drift'])
def test_launch_wait_does_not_admit_motion(rm,case):
    c = rm.RelativeController((.4,0.,0.), sample(rm,0.),0.)
    with pytest.raises(ValueError,match='NOT_STATIONARY'):
        for i in range(1,12):
            obs = sample(rm,i/10,x=.006 if case=='drift' else 0.,yaw=.01 if case=='yaw' else 0.,
                         velocity=(.06 if case=='motion' else .035,0.,0.))
            assert c.step(obs,i/10)==rm.ZERO
    assert not c.started


@pytest.mark.parametrize('tier', ['slow', 'normal', 'fast'])
def test_short_reverse_with_two_delayed_ticks_still_confirms_response(rm, tier):
    initial = sample(rm, 0.)
    c = rm.RelativeController((-.1, 0., 0.), initial, 0., speed=tier)
    queue = deque([initial]*2)
    x = vx = 0.
    for i in range(1, 151):
        queue.append(sample(rm, i/10, x=x, velocity=(vx, 0., 0.)))
        cmd = c.step(queue.popleft(), i/10)
        if cmd is None:
            break
        vx = .9*vx + .1*cmd[0]
        x += vx*.1
    assert c.response.observed and c.settled and c.result()['error_m'] <= .05


@pytest.mark.parametrize('tier',['slow','normal','fast'])
def test_short_reverse_no_last_burst_020(rm,tier):
    c=rm.RelativeController((-.20,0.,0.),sample(rm,0.),0.,speed=tier)
    c.remaining=.20-.12395
    c.command=(-.03734,0.,0.)
    c.response.observed=True
    assert -.037 <= c._track(.10,1.85)[0] < 0.
    assert c.x==-.20 and not c.corrections


def test_reverse_boundary_does_not_freeze_at_021_before_final_crawl(rm):
    # Replay the longitudinal samples leading to the 020 20 cm stall, at
    # nominal cadence. This tests the commands, not the new physical outcome.
    history = [.00091, .00171, .00239, .00567, .01214, .02443, .04017, .05818,
               .07329, .08536, .09366, .09985, .10462, .10876, .11622, .12567,
               .13477, .14046, .14086]
    c = rm.RelativeController((-.2, 0., 0.), sample(rm, 0), 0., speed='slow')
    for i, x in enumerate(history, 1):
        obs = sample(rm, i/10, x=-x, velocity=(-.08 if i>1 else 0., 0., 0.), age=.07)
        cmd = c.step(obs, i/10)
        assert -.1 <= cmd[0] < 0 and cmd[1:] == (0., 0.)
    assert c.reverse_braking and -.030001 <= cmd[0] < -.025


def test_quiet_reverse_crawl_fades_before_original_stall_deadline(rm):
    c = rm.RelativeController((-.1, 0., 0.), sample(rm, 0), 0.)
    tail = []
    for i in range(1, 40):
        t = i/10
        x = -min(.005*(i-1), .067)
        obs = sample(rm, t, x=x, velocity=(-.04 if i>1 else 0., 0., 0.))
        cmd = c.step(obs, t)
        if t-c.last_progress >= .49:
            tail.append(-cmd[0])
        if c.zero_since is not None:
            break
    assert c.stop_trigger == 'crawl_stall' and .8 <= c.zero_since-c.last_progress < .91
    assert tail[-1] == 0 and len(tail) >= 4
    assert all(a > b for a, b in zip(tail, tail[1:]))


@pytest.mark.parametrize('speed', ['slow', 'normal', 'fast'])
def test_reverse_braking_never_accelerates_through_weight_transfer(rm, speed):
    c = rm.RelativeController((-.1, 0., 0.), sample(rm, 0), 0., speed=speed)
    braking = []
    # Deliberately back across the 6 cm boundary and oscillate near zero.
    for i, x in enumerate((0., .008, .02, .033, .042, .039, .048, .054, .059,
                           .064, .063, .069, .073, .074, .078, .076, .081, .085, .091), 1):
        t = i/10
        v = -.04 if i > 1 else 0.
        cmd = c.step(sample(rm, t, x=-x, velocity=(v, 0., 0.)), t)
        if c.reverse_braking:
            assert cmd[0] <= 0 and cmd[1:] == (0., 0.)
            braking.append(-cmd[0])
    assert len(braking) >= 8 and braking == sorted(braking, reverse=True)
    assert 0 < braking[-2] <= .03 and braking[-1] == 0
    assert c.zero_since == t
    # A late rebound must not be mistaken for an already settled chassis.
    for j, x in enumerate([-.091]*6 + [-.095, -.07, -.073] + [-.072]*9, 1):
        obs = replace(sample(rm, t+j/10, x=x), pitch_rad=.01)
        cmd = c.step(obs, t+j/10)
        if cmd is None:
            break
        assert cmd == rm.ZERO
    data = c.result()
    assert c.settled and j >= 12 and not c.corrections
    assert data['peak_reverse_x_m'] == pytest.approx(-.095)
    assert data['rebound_m'] == pytest.approx(.023)
    assert data['reverse_trace'][-1][4] == pytest.approx(.573)
    assert all(row[1] == 0 for row in data['reverse_trace'] if row[0] > t*1000)


@pytest.mark.parametrize('distance,rebound', [(.30, .025746), (.50, .024787), (.40, .026224)])
@pytest.mark.parametrize('speed', ['slow', 'normal', 'fast'])
def test_reverse_hold_then_rebound(rm, distance, rebound, speed):
    # Synthetic 5 cm/s close with the two measured post-zero offsets.
    c = rm.RelativeController((-distance, 0., 0.), sample(rm, 0), 0., speed=speed)
    for i in range(1, 120):
        t = i/10
        if c.zero_since is None:
            x = -.005*(i-1)
            v = -.05 if i > 1 else 0.
        else:
            x, v = c.stop_x+rebound, 0.
        cmd = c.step(sample(rm, t, x=x, velocity=(v, 0., 0.), age=.067), t)
        if cmd is None:
            break
        if c.zero_since is not None:
            assert cmd == rm.ZERO
        elif .04 < distance+x < .05:
            assert -.030001 <= cmd[0] < -.02
    assert c.settled and c.result()['error_m'] <= .05 and not c.corrections
    assert c.result()['stop_trigger'] == 'approach'
    assert c.result()['stop_aim_m'] == pytest.approx(.01)


@pytest.mark.parametrize('goal,short', [(-.2, .0332), (-.2, .0322), (-.4, .0312), (.2, .033)])
def test_inside_tolerance_crawl_stops_and_rechecks_pose(rm, goal, short):
    c = rm.RelativeController((goal, 0., 0.), sample(rm, 0), 0, allow_trim=True)
    sign = math.copysign(1., goal)
    for i in range(1, 100):
        x = sign*min(.005*(i-1), abs(goal)-short)
        vx = sign*.05 if i>1 and c.zero_since is None else 0.
        cmd = c.step(sample(rm, i/10, x=x, velocity=(vx, 0., 0.)), i/10)
        if cmd is None:
            break
        if c.zero_since is not None:
            assert cmd == rm.ZERO and not c.allow_trim
    assert cmd is None and c.settled and c.result()['error_m'] == pytest.approx(short)
    assert not c.corrections


@pytest.mark.parametrize('unstable', [True, False])
def test_only_finish_existing_stationary_window_in_zero_grace(rm, unstable):
    c = rm.RelativeController((.2, 0., 0.), sample(rm, 0), 0)
    for i,x in enumerate((0., .04, .09, .14, .19), 1):
        cmd = c.step(sample(rm, i/10, x=x, velocity=(.1 if i>1 else 0., 0., 0.)), i/10)
    assert cmd == rm.ZERO
    for i in range(6, 26):
        assert c.step(sample(rm, i/10, x=.2, velocity=(.06 if i<23 else 0., 0., 0.)), i/10) == rm.ZERO
    if unstable:
        with pytest.raises(ValueError, match='SETTLE_TIMEOUT'):
            c.step(sample(rm, 2.6, x=.22), 2.6)
    else:
        assert c.step(sample(rm, 2.6, x=.2), 2.6) == rm.ZERO
        assert c.step(sample(rm, 2.8, x=.2), 2.8) is None and c.settled


@pytest.mark.parametrize('case', ['quiet','moving','missing','off_target'])
def test_zero_only_calibration_history_recovery(rm, case):
    bias = (-.011895,-.038023)
    c = rm.RelativeController((.2,0.,0.),sample(rm,0),0,trial_bias=bias,allow_trim=True)
    for i,x in enumerate((0.,.04,.09,.14,.19),1):
        cmd=c.step(sample(rm,i/10,x=x,velocity=(.1 if i>1 else 0.,0.,0.)),i/10)
    assert cmd==rm.ZERO
    def tick(i):
        v = (.08,0.,0.) if case=='moving' and i>25 else (*bias,0.)
        obs=sample(rm,i/10,x=.14 if case=='off_target' else .19,velocity=v)
        return c.step(replace(obs,trial_stationary=case=='quiet' and i>=28),i/10)
    if case!='quiet':
        with pytest.raises(ValueError,match='SETTLE_TIMEOUT'):
            for i in range(6,38):
                assert tick(i)==rm.ZERO
        assert not c.corrections and not c.settled
        return
    for i in range(6,36):
        cmd=tick(i)
        if cmd is None:
            break
        assert cmd==rm.ZERO
    assert c.quiet_recovery and c.settled and i>=32 and not c.corrections


@pytest.mark.parametrize('direction', [-1, 1])
def test_move_at_distance_with_minor_yaw_and_calibrated_settling(rm, direction):
    bias = (-.011895, -.038023)
    c = rm.RelativeController((direction*.2, 0., 0.), sample(rm, 0), 0, trial_bias=bias)
    for i, x in enumerate((0., .04, .09, .14, .19), 1):
        cmd = c.step(sample(rm, i/10, x=direction*x, velocity=(direction*.1 if i>1 else 0.,0.,0.)), i/10)
    assert cmd == rm.ZERO and c.target_met() and not c.settled
    v = (-.003929, -.041732, -.001567)
    history = [(1000+i*50, 1+i*.05, v) for i in range(11)]
    assert not rm._trial_stationary(history, bias)
    assert rm._trial_stationary(history, bias, tol=rm.SETTLE_BIAS_TOLERANCE)
    for i in range(6, 20):
        obs = sample(rm, i/10, x=direction*.19, yaw=math.radians(4), velocity=v)
        cmd = c.step(replace(obs, trial_stationary=False, settle_stationary=True), i/10)
        if cmd is None:
            break
        assert cmd == rm.ZERO
    assert c.result()['target_met'] and c.settled and not c.corrections


def test_moving_pose_with_zero_speed_cannot_settle(rm):
    c = rm.RelativeController((.1, 0., 0.), sample(rm, 0), 0)
    with pytest.raises(ValueError, match='SETTLE_TIMEOUT'):
        for i in range(1, 25):
            assert c.step(sample(rm, i/10, x=.09 if i%2 else .07), i/10) == rm.ZERO
    assert c.result()['settle_wait'] == 'pose_changed'


def test_stop_timeout_reports_velocity_when_stationary_check_blocks(rm):
    c = rm.RelativeController((.1, 0., 0.), sample(rm, 0), 0)
    c.step(sample(rm, .1), .1)
    with pytest.raises(ValueError, match='SETTLE_TIMEOUT'):
        for i in range(2, 25):
            assert c.step(sample(rm, i/10, x=.09, velocity=(.04, 0., 0.)), i/10) == rm.ZERO
    assert c.result()['settle_wait'] == 'stationary_check'
    assert c.result()['last_velocity'] == (.04, 0., 0.)


@pytest.mark.parametrize('allow,limit', [(False, 0), (True, 2)])
def test_only_opted_in_short_translation_can_restart_after_stopping(rm, allow, limit):
    c = rm.RelativeController((.1, 0., 0.), sample(rm, 0), 0, allow_trim=allow)
    tick = 1
    c.step(sample(rm, .1), .1)
    with pytest.raises(ValueError, match='FINAL_POSITION_ERROR'):
        for attempt in range(limit+1):
            for x in (.045, .085):
                tick += 1
                cmd = c.step(sample(rm, tick/10, x=x, velocity=(.04, 0., 0.)), tick/10)
            assert cmd == rm.ZERO
            for _ in range(9):
                tick += 1
                cmd = c.step(sample(rm, tick/10, x=.04), tick/10)
                if cmd != rm.ZERO:
                    assert attempt < limit and 0 < cmd[0] <= .05
                    break
            else:
                pytest.fail('expected a bounded trim or terminal error')
    assert c.result()['corrections'] == limit


@pytest.mark.parametrize('direction', [-1, 1])
@pytest.mark.parametrize('turning', [False, True])
def test_reverse_guard_uses_two_distinct_primary_axis_reports(rm, direction, turning):
    goal = (0., 0., direction*.5) if turning else (direction*.5, 0., 0.)
    c = rm.RelativeController(goal, sample(rm, 0), 0)
    c.step(sample(rm, .1), .1)
    opposite = (0., 0., -direction*.15) if turning else (-direction*.08, 0., 0.)
    first = sample(rm, .2, velocity=opposite)
    c.step(first, .2)
    c.step(first, .3)
    assert c.result()['motion_response']['reverse_samples'] == 1
    with pytest.raises(ValueError, match='MOTION_REVERSED'):
        c.step(sample(rm, .4, velocity=opposite), .4)
    response = c.result()['motion_response']
    assert response['reverse_samples'] == 2 and response['command']*response['measured'] < 0


@pytest.mark.parametrize('turning', [False, True])
@pytest.mark.parametrize('direction', [-1, 1])
def test_matching_speed_cannot_hide_opposite_pose(rm, turning, direction):
    goal = (0., 0., direction*.5) if turning else (direction*.5, 0., 0.)
    c = rm.RelativeController(goal, sample(rm, 0), 0)
    c.step(sample(rm, .1), .1)
    with pytest.raises(ValueError, match='POSE_REVERSED'):
        for i in (2, 3, 4):
            position = -direction*.02*(i-1)
            obs = (sample(rm, i/10, yaw=position, velocity=(0., 0., direction*.1)) if turning
                   else sample(rm, i/10, x=position, velocity=(direction*.1, 0., 0.)))
            c.step(obs, i/10)
    assert c.result()['motion_response']['observed'] and not c.settled


@pytest.mark.parametrize('turning', [False, True])
@pytest.mark.parametrize('lost_after_start', [False, True])
def test_response_watchdog_ignores_bias_and_other_axes(rm, turning, lost_after_start):
    goal = (0., 0., .8) if turning else (.8, 0., 0.)
    bias = (-.035, -.014)
    initial = replace(sample(rm, 0, velocity=(*bias, 0.)), trial_stationary=True)
    c = rm.RelativeController(goal, initial, 0, trial_bias=bias)
    with pytest.raises(ValueError, match='NO_MOTION_RESPONSE'):
        for i in range(1, 26):
            active = lost_after_start and 2 <= i <= 4
            if turning:
                velocity = (.04, 0., .15 if active else 0.)
            else:
                velocity = (.05 if active else bias[0], .08, -.15)
            obs = sample(rm, i/10, velocity=velocity, x=0. if turning else i*.003,
                         yaw=i*.005 if turning else 0.)
            c.step(replace(obs, trial_stationary=True) if i == 1 else obs, i/10)
    assert c.result()['motion_response']['observed'] is lost_after_start
    assert i/10 >= (1.9 if lost_after_start else 1.6)


def test_pose_alone_cannot_confirm_success_or_trigger_a_trim(rm):
    c = rm.RelativeController((.1, 0., 0.), sample(rm, 0), 0, allow_trim=True)
    c.step(sample(rm, .1), .1)
    c.step(sample(rm, .2, x=.02, velocity=(.05, 0., 0.)), .2)
    with pytest.raises(ValueError, match='NO_MOTION_RESPONSE'):
        for i in range(3, 13):
            assert c.step(sample(rm, i/10, x=.09), i/10) == rm.ZERO
    assert not c.result()['settled'] and not c.corrections


def test_no_progress_and_timeout(rm):
    ctrl = rm.RelativeController((1., 0., 0.), sample(rm, 0), 0)
    ctrl.step(sample(rm, .1), .1)
    with pytest.raises(ValueError, match='NO_PROGRESS'):
        for i in range(2, 25):
            ctrl.step(sample(rm, i/10, velocity=(.08, 0., 0.)), i/10)
    with pytest.raises(ValueError, match='TIMEOUT'):
        ctrl.step(sample(rm, 51), 51)
    with pytest.raises(ValueError, match='NOT_STATIONARY'):
        rm.RelativeController((1., 0., 0.), sample(rm, 0, velocity=(.2, 0, 0)), 0)


class FakeNative:
    def __init__(self):
        self.config = {}
        self.writes = []
        self.fail_zero = False
        self.basic = {'ControlUsageMode': 1, 'Gait': 0x3002, 'Charge': 0, 'HES': 0}
        self.written = threading.Event()

    def snapshot(self):
        key = '1048676:15728640'
        return {'connected': True, 'report_received_at': {key: time.monotonic()},
                'reports': {key: {'PatrolDevice': {'Items': {'BasicStatus': self.basic}}}}}

    def send(self, kind, cmd, items, *, valid_until=None):
        assert kind == 0x00100001 and cmd == 0x00110002
        if any(items.values()):
            assert valid_until is not None and valid_until > time.monotonic()
        elif self.fail_zero:
            raise OSError('test link lost')
        self.writes.append(items)
        self.written.set()
        return {'state': 'sent'}


def refresh(nodes, yaw=0., x=0., velocity=(0., 0., 0.)):
    t = time.monotonic()
    with nodes._motion_lock:
        nodes.motion_received_at = t
        nodes.relative_imu = (int(t*1e9), t, {'orientation_w': math.cos(yaw/2), 'orientation_z': math.sin(yaw/2),
                                               'orientation_x': 0., 'orientation_y': 0.})
        nodes.relative_speed = (int(t*1000), t, velocity)
    pose = SimpleNamespace(xyz=(x, 0., 0.), rpy=(0., 0., yaw), frame='map', child='',
                           stamp_ns=int(t*1e9), arrival=t)
    nodes._display_pose.control_sample = lambda source=None: ('/LIO_ODOM', pose, SimpleNamespace(stamp_ns=1))


@pytest.fixture
def rig(device, monkeypatch):
    monkeypatch.setenv('S10_MOTION_ENABLED', '1')
    native = FakeNative()
    nodes = SimpleNamespace(_motion_lock=threading.Lock(), motion_state=17, gait_state=0x3002,
                            _display_pose=SimpleNamespace())
    motion = device.S10MotionPlugin(native, nodes)
    servo = device.S10LocoServoPlugin(native, motion=motion)
    motion.attach_servo(servo)
    nav = device.S10NavigationPlugin(native)
    nav.attach_servo(servo)
    servo.attach_navigation(nav)
    card = device.S10RelativeMovePlugin(motion, servo, {'allow_live': True, 'rotation_test_only': False})
    events, done = [], threading.Event()
    notify = device._notify_acp_async
    def finished(*args):
        if len(args) == 5:
            args[4].close(args[0])
        events.append(args[:4])
        done.set()
    monkeypatch.setattr(device, '_notify_acp_async', finished)
    motion.start()
    refresh(nodes)
    yield SimpleNamespace(native=native, nodes=nodes, motion=motion, servo=servo,
                          nav=nav, card=card, events=events, done=done, notify=notify)
    native.fail_zero = False
    motion.stop()


@pytest.mark.parametrize('direction', [-1, 1])
def test_loco_and_relative_use_same_yaw_wire_command(rig, device, monkeypatch, direction):
    import basic_server as protocol
    frames = []
    def capture(kind, command, items, *, valid_until=None):
        _, packet = protocol.decode_frame(protocol.encode_frame(1, kind, command, items))
        data = packet['PatrolDevice']
        frames.append((data['Type'], data['Command'], data['Items'], valid_until))
        return {'state': 'sent'}
    monkeypatch.setattr(rig.native, 'send', capture)
    with rig.motion._condition:
        assert rig.card.dispatch('rotate', {'angle_deg': 30*direction, 'speed': 'slow',
                                            'confirm': True})['state'] == 'accepted'
        time.sleep(.005)
        refresh(rig.nodes)
        rig.motion._relative_tick(rig.motion._active)
        assert len(frames) == 1
        relative = frames[0]
        assert relative[3] is not None
        rig.card.dispatch('stop_move', {})
        frames.clear()
        rig.motion.dispatch('move', {'yaw_rate_deg_s': math.degrees(.25*direction), 'confirm': True})
        loco = frames[-1]
        rig.motion.dispatch('stop_move', {})
    assert loco[:2] == relative[:2] == (0x00100001, 0x00110002)
    assert relative[2] == pytest.approx(loco[2])
    assert relative[2]['Yaw'] == pytest.approx(direction*.25)
    assert all(relative[2][key] == 0. for key in ('X','Y','Z','Roll','Pitch'))
    with pytest.raises(ValueError):
        device._velocity_frame(0., 0., float('nan'))


def test_registration_and_default_locked(device, rm):
    cfg = yaml.safe_load((DRIVER/'config.yaml').read_text())
    bundle = DriverBundle(device.build_plugins(cfg))
    desc = next(d for d in bundle.get_all_tools() if d['name'] == rm.NAME)
    assert desc['inputSchema']['x-resource'] == 'base'
    assert 'prepare' in desc['inputSchema']['x-completion']['actions']
    assert 'y_m' not in desc['inputSchema']['properties']
    assert desc['inputSchema']['x-action-params']['move']['params'] == ['x_m', 'speed', 'confirm']
    assert bundle.dispatch(rm.NAME, {'action': 'prepare', 'confirm': True})['code'] == 'LIVE_DISABLED'
    assert desc['inputSchema']['x-hooks']['on_interrupt_motion']['action'] == 'stop_move'
    assert bundle.dispatch(rm.NAME, {'action': 'rotate', 'angle_deg': 90, 'confirm': True})['code'] == 'LIVE_DISABLED'
    assert bundle.dispatch(rm.NAME, {'action': 'enable_lio', 'confirm': True})['code'] == 'LIO_ENABLE_NOT_CONFIGURED'
    assert rm.NAME in {item['name'] for item in yaml.safe_load((DRIVER/'driver.yaml').read_text())['cards']}
    assert 'relative_move.py' in (DRIVER/'Dockerfile').read_text()


@pytest.mark.parametrize('setting', [{}, {'rotation_test_only': True}, {'rotation_test_only': 'false'},
                                    {'rotation_test_only': 0}])
def test_first_turn_scope_cannot_enable_translation(rig, device, setting):
    card = device.S10RelativeMovePlugin(rig.motion, rig.servo, {'allow_live': True, **setting})
    assert card.dispatch('status', {})['rotation_test_only'] is True
    assert card.dispatch('move', {'confirm': True, 'x_m': .1})['code'] == 'ROTATION_TEST_ONLY'
    for angle in (-360, -15.01, 15.01, 360):
        assert card.dispatch('rotate', {'confirm': True, 'angle_deg': angle})['code'] == 'ROTATION_TEST_ONLY'
    assert card.dispatch('rotate', {'angle_deg': 15})['code'] == 'INVALID_ARGUMENT'
    assert not rig.native.writes
    for angle in (-15, 5, 15):
        refresh(rig.nodes)
        assert card.dispatch('rotate', {'angle_deg': angle, 'confirm': True})['state'] == 'accepted'
        card.dispatch('stop_move', {})


def test_readonly_rotation_preflight_and_deployment_gate(rig, device, monkeypatch):
    card = device.S10RelativeMovePlugin(rig.motion, rig.servo, {'allow_live': True})
    assert card.dispatch('check_rotation', {})['ready']
    monkeypatch.delenv('S10_MOTION_ENABLED')
    rig.nodes.motion_received_at -= 1
    assert card.dispatch('check_rotation', {})['blockers'] == ['MOTION_DISABLED', 'NOT_STANDING']
    assert card.dispatch('rotate', {'angle_deg': 10, 'confirm': True})['code'] == 'MOTION_DISABLED'
    monkeypatch.setenv('S10_MOTION_ENABLED', '1')
    refresh(rig.nodes)
    rig.nodes.gait_state = 4097
    assert card.dispatch('check_rotation', {})['blockers'] == ['INVALID_GAIT']
    assert not rig.native.writes and not rig.motion.is_moving()


@pytest.mark.parametrize('angle', [-15, 15])
def test_rotation_trial_reaches_motor_transport_with_bounded_yaw(rig, device, angle):
    card = device.S10RelativeMovePlugin(rig.motion, rig.servo, {'allow_live': True})
    assert card.dispatch('rotate', {'angle_deg': angle, 'confirm': True})['state'] == 'accepted'
    time.sleep(.02)
    refresh(rig.nodes)
    assert rig.native.written.wait(1)
    sent = rig.native.writes[0]
    assert sent['Yaw'] == pytest.approx(math.copysign(.025, angle)) and sent['X'] == sent['Y'] == 0
    card.dispatch('stop_move', {})
    assert not any(rig.native.writes[-1].values())


def test_standing_offset_is_local_to_restricted_rotation(rig, device):
    bias = [-.012, -.0394]
    now = time.monotonic()
    samples = [(1000+i*50, now-.5+i*.05, (*bias, .004)) for i in range(11)]
    rig.nodes.relative_history = samples
    rig.nodes.relative_speed = samples[-1]
    rig.nodes._display_pose.stationary_pose = lambda key, sample: True
    cfg = {'allow_live': True, 'rotation_test_bias_m_s': bias}
    card = device.S10RelativeMovePlugin(rig.motion, rig.servo, cfg)
    assert card.dispatch('check_rotation', {})['ready']
    assert not rig.card.dispatch('check_rotation', {})['ready']
    full = device.S10RelativeMovePlugin(rig.motion, rig.servo, dict(cfg, rotation_test_only=False))
    assert not full.dispatch('check_rotation', {})['ready']
    assert full.dispatch('move', {'x_m': .1, 'confirm': True})['error'] == 'NOT_STATIONARY'
    calibrated = device.S10RelativeMovePlugin(rig.motion, rig.servo,
        dict(cfg, rotation_test_only=False, standing_bias_m_s=bias))
    rig.nodes._display_pose.stationary_pose = lambda key, sample: False
    assert calibrated.dispatch('move', {'x_m': .1, 'confirm': True})['error'] == 'NOT_STATIONARY'
    rig.nodes._display_pose.stationary_pose = lambda key, sample: True
    assert calibrated._new_controller((.1, 0., 0.)).trial_bias == bias
    assert not rig.native.writes


def test_standing_offset_rejects_glitches_and_motion(rm):
    bias = [-.012, -.0394]
    history = [(1000+i*50, 1.+i*.05, (*bias, .004)) for i in range(11)]
    assert rm._trial_stationary(history, bias)
    assert not rm._trial_stationary(history[1:], bias)
    assert not rm._trial_stationary([history[0]]*11, bias)
    for velocity in ((0., 0., 0.), (*bias, .021), (-.012, -.029, 0.), (None, 0., 0.)):
        assert not rm._trial_stationary(history[:5]+[(1250, 1.25, velocity)]+history[6:], bias)
    for invalid in (True, [0., True], [.04, .04], [float('nan'), 0], [0.]):
        with pytest.raises(ValueError, match='INVALID_TRIAL_BIAS'):
            rm._trial_stationary(history, invalid)


@pytest.fixture
def prep(rig, device, monkeypatch):
    rig.nodes.relative_battery = (60, time.monotonic())
    rig.nodes.body_height_m = .08
    rig.nodes.body_height_received_at = time.monotonic()
    rig.nodes.relative_history = []
    rig.nodes.motion_state = rig.nodes.gait_state = 0
    rig.native.basic['ControlUsageMode'] = 0
    rig.card = device.S10RelativeMovePlugin(rig.motion, rig.servo, {'allow_live': True})
    def send(kind, command, items, *, valid_until=None):
        assert valid_until > time.monotonic()
        rig.native.writes.append((kind, command, items))
        return {'state': 'sent'}
    monkeypatch.setattr(rig.native, 'send', send)
    return rig


def advance_preparation(rig, count, timeout=1.6):
    end = time.monotonic()+timeout
    while not rig.done.wait(.025) and time.monotonic() < end:
        refresh(rig.nodes)
        rig.nodes.body_height_received_at = time.monotonic()
        if len(rig.native.writes) >= count:
            break
    assert len(rig.native.writes) == count


@pytest.mark.parametrize('level,age', [(60, 0), (0, 0), (4, 0), (5, 0), (15, 0), (60, 6), (None, 0)])
def test_explicit_stand_down_sends_once_and_confirms_low_posture(prep, level, age):
    prep.nodes.relative_battery = None if level is None else (level, time.monotonic()-age)
    prep.nodes.motion_state, prep.nodes.gait_state = 17, 12290
    prep.nodes.body_height_m = .38
    prep.native.basic['ControlUsageMode'] = 1
    args = {'confirm': True, 'speed': 'slow', 'angle_deg': 90, 'x_m': .2}
    assert prep.card.dispatch('stand_down', {})['code'] == 'INVALID_ARGUMENT'
    accepted = prep.card.dispatch('stand_down', args)
    assert accepted['state'] == 'accepted'
    assert prep.card.dispatch('prepare', args)['code'] == 'BASE_BUSY'
    assert prep.card.dispatch('stand_down', args)['current_action_id'] == accepted['action_id']
    advance_preparation(prep, 1)
    assert prep.native.writes == [(0x00100001, 0x00200002, {'MotionParam': 4})]
    prep.nodes.relative_battery = None  # loss after write must not interrupt posture verification
    prep.nodes.motion_state, prep.nodes.gait_state = 0, 0
    for _ in range(7):
        refresh(prep.nodes)
        assert not prep.done.wait(.04)
    prep.nodes.body_height_m = .08
    end = time.monotonic()+1.5
    while not prep.done.wait(.025) and time.monotonic()<end:
        refresh(prep.nodes)
        prep.nodes.body_height_received_at = time.monotonic()
    assert len(prep.native.writes) == len(prep.events) == 1
    assert prep.events[0][1] == 'completed' and prep.events[0][2]['reason'] == 'resting_confirmed'
    assert prep.events[0][2]['action'] == 'stand_down'


@pytest.mark.parametrize('mode', [0, 1])
def test_stand_down_immediately_after_stand_up_no_prepare_or_lio(prep, mode):
    prep.nodes.motion_state, prep.nodes.gait_state = 17, 4097
    prep.nodes.body_height_m = .38
    prep.nodes.relative_battery = None
    prep.nodes._display_pose.control_sample = lambda **kw: pytest.fail('must not require LIO')
    prep.native.basic['ControlUsageMode'] = mode
    prep.motion.prepare_retry_at = time.monotonic()+2
    prep.motion.last_setup_action = 'stand_up'
    prep.motion.prepare_outcome = ('completed', 'standing_confirmed')
    assert prep.card.dispatch('stand_down', {'confirm': True})['state'] == 'accepted'
    advance_preparation(prep, 1)
    assert prep.native.writes == [(0x00100001, 0x00200002, {'MotionParam': 4})]
    prep.nodes.motion_state = prep.nodes.gait_state = 0
    prep.nodes.body_height_m = .08
    end = time.monotonic()+1.5
    while not prep.done.wait(.025) and time.monotonic()<end:
        refresh(prep.nodes)
        prep.nodes.body_height_received_at = time.monotonic()
    assert len(prep.native.writes) == len(prep.events) == 1
    assert prep.events[0][2]['reason'] == 'resting_confirmed'


@pytest.mark.parametrize('fault', ['none', 'motion', 'short_history', 'mode_change', 'stairs', 'assist', 'hes', 'charge'])
def test_ordinary_lowering_calibrated_feedback_guards(prep, fault):
    bias = (-.011895, -.038023)
    prep.nodes.motion_state, prep.nodes.gait_state = 17, 4097
    prep.nodes.body_height_m = .38
    prep.card.trial_bias = bias
    refresh(prep.nodes, velocity=(*bias, .002))
    stamp, at, velocity = prep.nodes.relative_speed
    history = [(stamp-i*50, at-i*.05, velocity) for i in reversed(range(11))]
    if fault=='motion':
        history[3] = (*history[3][:2], (.09,0.,0.))
    if fault=='stairs':
        prep.nodes.gait_state = 4099
    if fault=='assist':
        prep.native.basic['ControlUsageMode'] = 2
    if fault in ('hes','charge'):
        prep.native.basic['HES' if fault=='hes' else 'Charge'] = 1
    prep.nodes.lio_speed_history = history[1:] if fault=='short_history' else history
    with prep.motion._condition:
        result = prep.card.dispatch('stand_down', {'confirm': True})
        if fault in ('none', 'mode_change'):
            assert result['state']=='accepted'
            if fault=='mode_change':
                prep.native.basic['ControlUsageMode'] = 1
                time.sleep(.003)
                refresh(prep.nodes, velocity=velocity)
                prep.motion._relative_tick(prep.motion._active)
                assert prep.events[0][2]['reason']=='PREPARATION_STATE_CHANGED'
            else:
                prep.card.dispatch('stop_move', {})
        else:
            assert 'error' in result and prep.motion._active is None
        assert not prep.native.writes


def test_stand_down_cancel_never_replays_or_stands_up(prep):
    prep.nodes.motion_state, prep.nodes.gait_state = 17, 12290
    prep.native.basic['ControlUsageMode'] = 1
    args = {'confirm': True}
    assert prep.card.dispatch('stand_down', args)['state'] == 'accepted'
    advance_preparation(prep, 1)
    prep.card.dispatch('stop_move', {})
    assert prep.events[0][1] == 'cancelled'
    for action in ('prepare', 'stand_down'):
        assert prep.card.dispatch(action, args)['code'] == 'STAND_DOWN_PENDING'
    assert len(prep.native.writes) == 1


def test_stand_down_requires_live_and_stationary_even_when_depleted(prep):
    prep.nodes.relative_battery = (0, time.monotonic())
    args = {'confirm': True}
    prep.card.allow_live = False
    assert prep.card.dispatch('stand_down', args)['code'] == 'LIVE_DISABLED'
    prep.card.allow_live = True
    prep.nodes.motion_state, prep.nodes.gait_state = 17, 12290
    prep.native.basic['ControlUsageMode'] = 1
    refresh(prep.nodes, velocity=(.1, 0., 0.))
    assert prep.card.dispatch('stand_down', args)['error'] == 'NOT_STATIONARY'
    prep.nodes.relative_battery = None
    assert prep.card.dispatch('stand_down', args)['error'] == 'NOT_STATIONARY'
    assert not prep.native.writes


def test_stand_down_if_already_low_never_writes(prep):
    assert prep.card.dispatch('stand_down', {'confirm': True})['state'] == 'accepted'
    end = time.monotonic()+1.5
    while not prep.done.wait(.025) and time.monotonic()<end:
        refresh(prep.nodes)
        prep.nodes.body_height_received_at = time.monotonic()
    assert prep.events[0][1] == 'completed' and not prep.native.writes


def test_stand_up_then_explicit_prepare_two_completions_no_velocity(prep):
    args = {'confirm': True}
    assert prep.card.dispatch('prepare', args)['error'] == 'STAND_UP_REQUIRED'
    assert not prep.native.writes
    accepted = prep.card.dispatch('stand_up', args)
    assert accepted['state'] == 'accepted'
    assert prep.card.dispatch('prepare', args)['code'] == 'BASE_BUSY'
    repeat = prep.card.dispatch('stand_up', args)
    assert repeat['state'] == 'running' and repeat['duplicate']
    assert repeat['current_action_id'] == accepted['action_id'] and 'action_id' not in repeat
    assert prep.card.dispatch('rotate', dict(args, angle_deg=10))['code'] == 'BASE_BUSY'
    advance_preparation(prep, 1)
    assert prep.card.dispatch('status', {})['stage'] == 'stand_up'
    for _ in range(4):
        repeat = prep.card.dispatch('stand_up', dict(args, speed='slow', x_m=.2, angle_deg=10))
        assert repeat['stage'] == 'stand_up' and repeat['sent'] == ['stand_up']
        assert repeat['current_action_id'] == accepted['action_id']
    prep.nodes.motion_state, prep.nodes.gait_state = 17, 4097
    end = time.monotonic()+2
    while not prep.done.wait(.025) and time.monotonic() < end:
        prep.native.basic['ControlUsageMode'] = int(time.monotonic() < end-1.7)
        refresh(prep.nodes)
    assert len(prep.native.writes) == 1 and len(prep.events) == 1
    assert prep.events[0][0] == accepted['action_id'] and prep.events[0][1] == 'completed'
    assert prep.events[0][2]['next_action'] == 'prepare'
    assert prep.card.dispatch('stand_up', args)['state'] == 'debounced'
    prep.done.clear()
    accepted = prep.card.dispatch('prepare', args)
    assert accepted['state'] == 'accepted'
    advance_preparation(prep, 2)
    prep.native.basic['ControlUsageMode'] = 1
    advance_preparation(prep, 3)
    prep.nodes.gait_state = 12290
    end = time.monotonic()+2.5
    while not prep.done.wait(.025) and time.monotonic() < end:
        refresh(prep.nodes)
    assert prep.native.writes == [(0x00100001, 0x00200002, {'MotionParam': 1}),
                                  (0x00100002, 0x00500002, {'Mode': 1}),
                                  (0x00100001, 0x00300002, {'GaitParam': 12290})]
    assert len(prep.events) == 2
    aid, state, result, name = prep.events[1]
    assert (aid, state, name) == (accepted['action_id'], 'completed', 'loco_relative_move')
    assert result['stage'] == 'ready' and result['sent'] == ['mode', 'gait']
    duplicate = prep.card.dispatch('prepare', args)
    assert duplicate['state'] == 'debounced' and duplicate['last_state'] == 'completed'
    assert 'action_id' not in duplicate and len(prep.events) == 2 and not prep.motion.is_moving()


@pytest.mark.parametrize('speed', ['slow', 'normal', 'fast'])
def test_canvas_hidden_speed_does_not_block_prepare(prep, speed):
    prep.nodes.motion_state, prep.nodes.gait_state = 17, 4097
    bundle = DriverBundle([prep.card])
    # The Canvas select has a value even when hidden by x-action-params.
    assert 'speed' not in prep.card.get_tool()['inputSchema']['x-action-params']['prepare']['params']
    result = bundle.dispatch('loco_relative_move', {'action': 'prepare', 'confirm': True, 'speed': speed,
                                                   'x_m': .2, 'y_m': .2, 'angle_deg': 15})
    assert result['state'] == 'accepted'
    prep.card.dispatch('stop_move', {})
    assert not prep.native.writes


@pytest.mark.parametrize('action', ['stand_up', 'prepare', 'enable_lio'])
def test_canvas_hidden_speed_never_substitutes_for_consent_or_permits_other_fields(prep, action):
    bundle = DriverBundle([prep.card])
    for extras in ({'confirm': False}, {'confirm': 'true'}, {'command': 0}, {'unknown': True}):
        args = {'action': action, 'confirm': True, 'speed': 'slow', **extras}
        result = bundle.dispatch('loco_relative_move', args)
        assert result['code'] == 'INVALID_ARGUMENT'
    assert not prep.native.writes and not prep.motion.is_moving()


def test_canvas_motion_switch_ignores_only_inactive_targets(rig):
    bundle = DriverBundle([rig.card])
    args = dict(confirm=True, x_m=.2, angle_deg=-10, speed='slow')
    for action in ('rotate', 'move'):
        refresh(rig.nodes)
        with rig.motion._condition:
            result = bundle.dispatch('loco_relative_move', dict(args, action=action, y_m=.2 if action=='rotate' else 0))
            assert result['state'] == 'accepted'
            controller = rig.motion._active['relative']
            assert controller.x == (0. if action=='rotate' else .2)
            assert controller.angle == (math.radians(-10) if action=='rotate' else 0.)
            assert rig.card.dispatch('prepare', args)['code'] == 'BASE_BUSY'
            rig.card.dispatch('stop_move', {})
    assert bundle.dispatch('loco_relative_move', dict(args, action='move', y_m=.2))['code'] == 'INVALID_ARGUMENT'
    assert all(not any(command.values()) for command in rig.native.writes)


def test_prepare_concurrent_clicks_create_one_worker_and_cancel_once(prep):
    from concurrent.futures import ThreadPoolExecutor
    prep.nodes.motion_state, prep.nodes.gait_state = 17, 4097
    with ThreadPoolExecutor(max_workers=6) as pool:
        replies = list(pool.map(lambda _: prep.card.dispatch('prepare', {'confirm': True}), range(12)))
    ids = [r['action_id'] for r in replies if r['state'] == 'accepted']
    assert len(ids) == 1 and sum(r.get('current_action_id') == ids[0] for r in replies) == 11
    assert prep.card.dispatch('prepare', {})['code'] == 'INVALID_ARGUMENT'
    prep.card.dispatch('stop_move', {})
    assert len(prep.events) == 1 and prep.events[0][1] == 'cancelled'
    assert prep.card.dispatch('prepare', {'confirm': True})['state'] == 'debounced'
    assert not prep.native.writes
    prep.motion.prepare_retry_at = 0.
    refresh(prep.nodes)
    assert prep.card.dispatch('prepare', {'confirm': True})['state'] == 'accepted'
    prep.card.dispatch('stop_move', {})


def test_prepare_already_ready_skips_all_writes(prep):
    prep.nodes.motion_state, prep.nodes.gait_state = 17, 12290
    prep.native.basic['ControlUsageMode'] = 1
    assert prep.card.dispatch('prepare', {'confirm': True})['state'] == 'accepted'
    end = time.monotonic()+2.5
    while not prep.done.wait(.025) and time.monotonic() < end:
        refresh(prep.nodes)
    assert prep.events[0][1] == 'completed' and not prep.native.writes
    assert prep.events[0][2]['lio_ready'] and prep.events[0][2]['pose_source'] == '/LIO_ODOM'


@pytest.mark.parametrize('persistent', [False, True])
def test_prepare_regression_never_repeats_pending_gait(prep, rm, persistent):
    prep.nodes.motion_state, prep.nodes.gait_state = 17, 4097
    prep.native.basic['ControlUsageMode'] = 1
    c = rm.Preparation(prep.motion, None)
    c.waiting = 'gait'
    c.sent = ['stand_up', 'mode', 'gait']
    deadline = c.deadline
    prep.native.basic['ControlUsageMode'] = 0
    time.sleep(.005)
    refresh(prep.nodes)
    assert not c.step(prep.motion) and c.waiting == 'gait'
    assert c.stable is None and c.result()['regressed_stage'] == 'mode'
    time.sleep(.005)
    refresh(prep.nodes)
    if persistent:
        c.regression_at -= .61
        with pytest.raises(ValueError, match='PREPARATION_STATE_CHANGED'):
            c.step(prep.motion)
    else:
        prep.native.basic['ControlUsageMode'] = 1
        prep.nodes.gait_state = 12290
        assert not c.step(prep.motion) and c.stage == 'ready' and c.waiting is None
    assert c.deadline == deadline and not prep.native.writes


def test_stand_up_verifies_already_standing_with_ordinary_gait_bias(prep, rm):
    prep.nodes.motion_state, prep.nodes.gait_state = 17, 4097
    c = rm.StandUp(prep.motion, [-.012, -.039])
    for i in range(2):
        time.sleep(.006)
        refresh(prep.nodes, velocity=(-.012, -.039, 0.))
        if i:
            c.stable -= .51
        assert c.step(prep.motion) == bool(i)
    assert not prep.native.writes and c.result()['stage'] == 'standing'


def test_prepare_waits_without_repeating_or_extending_deadline(prep, rm):
    prep.nodes.motion_state, prep.nodes.gait_state = 17, 4097
    c = rm.Preparation(prep.motion, None)
    c.since -= 2
    deadline = c.deadline
    time.sleep(.005)
    refresh(prep.nodes, velocity=(.05, 0., 0.))
    assert not c.step(prep.motion) and c.stable is None and not prep.native.writes
    c.since -= 5
    time.sleep(.005)
    refresh(prep.nodes, velocity=(.05, 0., 0.))
    with pytest.raises(ValueError, match='NOT_STATIONARY'):
        c.step(prep.motion)
    assert c.deadline == deadline and not prep.native.writes


def test_prepare_trial_bias_waits_for_feedback_and_does_not_resend(prep):
    prep.card.trial_bias = [-.012, -.0394]
    prep.nodes.motion_state, prep.nodes.gait_state = 17, 4097
    def update():
        refresh(prep.nodes)
        stamp, at, _ = prep.nodes.relative_speed
        prep.nodes.relative_speed = (stamp, at, (-.012, -.0394, 0.))
    update()
    assert prep.card.dispatch('prepare', {'confirm': True})['state'] == 'accepted'
    end = time.monotonic()+1.5
    while not prep.native.writes and time.monotonic() < end:
        update()
        time.sleep(.025)
    with prep.motion._condition:
        prep.motion._active['relative'].since -= 5
    update()
    assert prep.done.wait(1) and prep.events[0][2]['reason'] == 'TIMEOUT_MODE'
    assert len(prep.native.writes) == 1


def test_prepare_cancel_stops_further_steps(prep):
    prep.nodes.motion_state, prep.nodes.gait_state = 17, 4097
    prep.card.dispatch('prepare', {'confirm': True})
    advance_preparation(prep, 1)
    assert prep.native.writes[0][2] == {'Mode': 1}
    prep.card.dispatch('stop_move', {})
    assert prep.done.wait(1) and prep.events[0][1] == 'cancelled'
    assert len(prep.native.writes) == 1 and not prep.motion.is_moving()
    duplicate = prep.card.dispatch('prepare', {'confirm': True})
    assert 2000 < duplicate['retry_after_ms'] <= 4000 and duplicate['last_state'] == 'cancelled'


def test_ambiguous_stand_up_write_keeps_full_wait_window(prep, monkeypatch):
    def ambiguous(*args, **kwargs):
        prep.native.writes.append(args)
        raise OSError('write unconfirmed')
    monkeypatch.setattr(prep.native, 'send', ambiguous)
    assert prep.card.dispatch('stand_up', {'confirm': True})['state'] == 'accepted'
    advance_preparation(prep, 1)
    assert prep.done.wait(1) and prep.events[0][2]['sent'] == []
    duplicate = prep.card.dispatch('prepare', {'confirm': True})
    assert 6500 < duplicate['retry_after_ms'] <= 8000
    assert duplicate['last_reason'] == 'write unconfirmed' and len(prep.native.writes) == 1


def test_prepare_rejects_unconfirmed_and_unsafe_states(prep):
    for args in ({}, {'confirm': 1}, {'confirm': True, 'command': 1}):
        assert prep.card.dispatch('prepare', args)['code'] == 'INVALID_ARGUMENT'
    action = lambda: prep.card.dispatch('prepare', {'confirm': True})
    for key in ('Charge', 'HES'):
        prep.native.basic[key] = 1
        assert action()['error'] == 'INVALID_' + key.upper()
        prep.native.basic[key] = 0
    prep.nodes.body_height_m = .4
    assert action()['error'] == 'UNKNOWN_POSTURE'
    prep.nodes.relative_battery = (4, time.monotonic())
    assert action()['error'] == 'LOW_BATTERY'
    prep.nodes.relative_battery = None
    assert action()['error'] == 'NO_FRESH_BATTERY'
    assert not prep.native.writes


@pytest.mark.parametrize('action', ['stand_up', 'prepare'])
def test_setup_battery_threshold_inclusive(prep, rm, action):
    if action == 'prepare':
        prep.nodes.motion_state, prep.nodes.gait_state = 17, 4097
        prep.nodes.body_height_m = .38
    controller = rm.StandUp if action == 'stand_up' else rm.Preparation
    for level in (0, 4):
        prep.nodes.relative_battery = (level, time.monotonic())
        with pytest.raises(ValueError, match='LOW_BATTERY'):
            controller(prep.motion, None)
    prep.nodes.relative_battery = (5, time.monotonic()-6)
    with pytest.raises(ValueError, match='NO_FRESH_BATTERY'):
        controller(prep.motion, None)
    prep.nodes.relative_battery = (5, time.monotonic())
    controller(prep.motion, None)
    assert not prep.native.writes


def test_prepare_repeated_tick_does_not_advance_or_send(prep, rm):
    prep.nodes.motion_state, prep.nodes.gait_state = 17, 4097
    controller = rm.Preparation(prep.motion, None)
    assert not controller.step(prep.motion)
    assert not controller.fresh and not prep.native.writes and controller.stable is None
    assert not controller.step(prep.motion) and not prep.native.writes


def test_prepare_lost_feedback_aborts_before_write(prep):
    prep.nodes.motion_state, prep.nodes.gait_state = 17, 4097
    prep.card.dispatch('prepare', {'confirm': True})
    assert prep.done.wait(1) and prep.events[0][1] == 'error'
    assert prep.events[0][2]['reason'] == 'STALE_FEEDBACK'
    assert not prep.native.writes


def test_explicit_confirmation_and_standing_required(rig):
    for bad in (None, 1, 'true', False):
        result = rig.card.dispatch('move', {'x_m': 1, 'confirm': bad})
        assert result['code'] == 'INVALID_ARGUMENT'
    rig.nodes.motion_state = 4
    assert rig.card.dispatch('rotate', {'angle_deg': 90, 'confirm': True})['error'] == 'NOT_STANDING'
    rig.nodes.motion_state = 17
    rig.native.basic['HES'] = 1
    assert rig.card.dispatch('move', {'x_m': 1, 'confirm': True})['error'] == 'INVALID_HES'
    assert not rig.native.writes


def test_driver_uses_single_flat_controller_module(device):
    import relative_move
    assert device.relative_move is relative_move
    assert Path(relative_move.__file__).resolve() == DRIVER / 'relative_move.py'


@pytest.mark.parametrize('action', ['move', 'manual_control', 'axis'])
@pytest.mark.parametrize('duration', [0, '0', '0.0'])
def test_zero_duration_stops_relative_owner(rig, monkeypatch, action, duration):
    writes = []
    def record(kind, cmd, items, **kwargs):
        writes.append((cmd, items))
        return {'state': 'sent'}
    monkeypatch.setattr(rig.native, 'send', record)
    with rig.motion._condition:
        accepted = rig.card.dispatch('move', {'x_m': .3, 'confirm': True})
        assert rig.motion.dispatch(action, {'duration': '1'})['code'] == 'BASE_BUSY'
        assert rig.motion.dispatch(action, {'duration': duration})['state'] == 'stopped'
        assert [cmd for cmd, _ in writes] == [0x00110002, 0x00100002]
        assert all(not any(items.values()) for _, items in writes)
        assert len(rig.events) == 1 and rig.events[0][:2] == (accepted['action_id'], 'cancelled')
        assert rig.events[0][2]['stop_confirmed'] and not rig.motion.relative_busy()


@pytest.mark.parametrize('duration', [False, None, 'oops', 'nan', 'inf', 61])
def test_invalid_duration_cannot_cancel_relative_owner(rig, duration):
    with rig.motion._condition:
        rig.card.dispatch('move', {'x_m': .3, 'confirm': True})
        with pytest.raises(ValueError, match='duration'):
            rig.motion.dispatch('move', {'duration': duration})
        assert rig.motion.relative_busy() and not rig.events


def test_charging_checks_servo_navigation_and_pending_stop(rig, device, monkeypatch):
    charge = device.S10ChargePlugin(rig.native, rig.servo)
    requests = []
    monkeypatch.setattr(rig.native, 'request', lambda *args: requests.append(args[-1]), raising=False)
    for owner, key, value in [(rig.servo, '_running', True), (rig.nav, '_active_goal', 'nav'),
                              (rig.motion, 'relative_stop_pending', True)]:
        with monkeypatch.context() as patch:
            patch.setattr(owner, key, value)
            assert charge.dispatch('start_charging', {'confirm': True})['code'] == 'BASE_BUSY'
            assert not requests
    charge.dispatch('start_charging', {'confirm': True})
    assert requests == [{'Charge': 1}]


@pytest.mark.parametrize('action', ['goal', 'route', 'localize'])
def test_navigation_requires_relative_idle(rig, action):
    point = dict(x=1, y=0, yaw_degrees=0)
    with rig.motion._condition:
        rig.card.dispatch('move', {'x_m': .3, 'confirm': True})
        args = {'waypoints': [point]} if action == 'route' else point
        assert rig.nav.dispatch(action, dict(args, confirm=True))['code'] == 'BASE_BUSY'
        assert rig.motion.relative_busy() and not rig.nav.is_moving()


@pytest.mark.parametrize('size', [10, 8000])
def test_relative_log_preserves_new_fields_and_traces(device, capsys, size):
    result = {'requested': {'x_m': .3}, 'actual': {'x_m': .28}, 'target_error': {'position_m': .02},
              'new_field': 'a'*size, 'turn_trace': [[i] for i in range(24)]}
    device._log_relative('id', 'completed', result)
    lines = capsys.readouterr().out.splitlines()
    assert all(len(line) < 4000 for line in lines)
    assert [row for line in lines[:2] for row in json.loads(line.split(' ', 3)[3])['turn_trace']] == result['turn_trace']
    summary = json.loads(lines[-1].split(' ', 3)[3])
    if size > 3800:
        payload = ''.join(line.split(' ', 3)[3] for line in lines[2:-1])
        assert len(payload) == summary['detail_chars']
        summary = json.loads(payload)
    assert summary == {k: v for k, v in result.items() if k != 'turn_trace'}


def test_ownership_and_cancel(rig, device):
    args = {'x_m': 1, 'confirm': True}
    rig.servo._running = True
    assert rig.card.dispatch('move', args)['code'] == 'BASE_BUSY'
    rig.servo._running = False
    rig.nav._active_goal = 'other'
    assert rig.card.dispatch('move', args)['code'] == 'BASE_BUSY'
    rig.nav._active_goal = None
    accepted = rig.card.dispatch('move', args)
    assert rig.card.dispatch('move', args)['code'] == 'BASE_BUSY'
    assert rig.motion.dispatch('move', {})['code'] == 'BASE_BUSY'
    assert rig.nav.dispatch('goal', dict(x=1, y=0, yaw_degrees=0, confirm=True))['code'] == 'BASE_BUSY'
    charge = device.S10ChargePlugin(rig.native, rig.servo)
    assert charge.dispatch('start_charging', {'confirm': True})['code'] == 'BASE_BUSY'
    time.sleep(.02)
    refresh(rig.nodes)
    assert rig.native.written.wait(1) and rig.native.writes[-1]['X'] > 0
    assert rig.card.dispatch('status', {})['state'] == 'running'
    rig.card.dispatch('stop_move', {})
    rig.card.stop()
    assert not any(rig.native.writes[-1].values())
    assert len(rig.events) == 1
    aid, state, result, tool = rig.events[0]
    assert (aid, state, tool) == (accepted['action_id'], 'cancelled', 'loco_relative_move')
    assert not rig.motion.is_moving()


def test_no_blind_turn_without_lio_even_in_trial_mode(rig, device):
    rig.nodes._display_pose = device.DisplayOdometry()
    assert rig.card.dispatch('move', {'x_m': 1, 'confirm': True})['error'] == 'NO_CONTINUOUS_LIO'
    trial = device.S10RelativeMovePlugin(rig.motion, rig.servo, {'allow_live': True})
    for card in (rig.card, trial):
        assert card.dispatch('check_rotation', {})['blockers'] == ['NO_CONTINUOUS_LIO']
        assert card.dispatch('rotate', {'angle_deg': -10, 'confirm': True})['error'] == 'NO_CONTINUOUS_LIO'
    assert not rig.native.writes


@pytest.mark.parametrize('loss', [True, False])
def test_turn_worker_stops_on_lio_loss_or_drift(rig, device, loss):
    args = {'angle_deg': -90, 'speed': 'slow', 'confirm': True}
    assert rig.card.dispatch('rotate', args)['state'] == 'accepted'
    time.sleep(.02)
    refresh(rig.nodes)
    assert rig.native.written.wait(1) and rig.native.writes[-1]['Yaw'] < 0
    refresh(rig.nodes, x=.06)
    if loss:
        rig.nodes._display_pose = device.DisplayOdometry()
    assert rig.done.wait(1)
    assert len(rig.events) == 1 and rig.events[0][1] == 'error'
    result = rig.events[0][2]
    assert result['speed'] == 'slow' and not result['settled']
    assert result['reason'] == ('NO_CONTINUOUS_LIO' if loss else 'ROTATION_DRIFT')
    assert all(not item['X'] and not item['Y'] for item in rig.native.writes)
    assert not any(rig.native.writes[-1].values())


@pytest.mark.parametrize('lost', [False, True])
def test_turn_guard_zeros_immediately_and_only_observes_coast(rig, device, lost):
    assert rig.card.dispatch('rotate', {'angle_deg': 20, 'confirm': True})['state'] == 'accepted'
    time.sleep(.02)
    refresh(rig.nodes)
    assert rig.native.written.wait(1) and rig.native.writes[0]['Yaw'] > 0
    refresh(rig.nodes, velocity=(.103, 0., .12))
    end = time.monotonic()+.5
    while len(rig.native.writes)<2 and time.monotonic()<end:
        time.sleep(.005)
    assert len(rig.native.writes)==2 and not any(rig.native.writes[1].values())
    assert rig.card.dispatch('status', {})['stage'] == 'guard_stop'
    assert rig.card.dispatch('move', {'x_m': .2, 'confirm': True})['code'] == 'BASE_BUSY'
    if lost:
        rig.nodes._display_pose = device.DisplayOdometry()
    end = time.monotonic()+2
    while not rig.done.wait(.025) and time.monotonic()<end:
        if not lost:
            refresh(rig.nodes, yaw=.045, x=.019)
    assert len(rig.events)==1 and rig.events[0][1]=='error'
    result = rig.events[0][2]
    assert result['reason'].startswith('UNEXPECTED_MOTION') and not result['settled']
    assert all(not any(item.values()) for item in rig.native.writes[1:])
    if lost:
        assert 'NO_CONTINUOUS_LIO' in result['reason']
    else:
        assert result['guard_observed_ms'] >= 1200 and result['actual_x_m'] == pytest.approx(.019)
        assert result['coast_angle_deg'] == pytest.approx(math.degrees(.045))


@pytest.mark.parametrize('failed_zero', [True, False])
def test_guard_stop_failure_or_cancel_never_resumes(rig, failed_zero):
    assert rig.card.dispatch('rotate', {'angle_deg': -90, 'confirm': True})['state'] == 'accepted'
    time.sleep(.02)
    refresh(rig.nodes)
    assert rig.native.written.wait(1) and rig.native.writes[0]['Yaw'] < 0
    rig.native.fail_zero = failed_zero
    refresh(rig.nodes, velocity=(.11, 0., -.1))
    if failed_zero:
        assert rig.done.wait(1)
        assert rig.events[0][2]['reason'].startswith('STOP_UNCONFIRMED')
        assert rig.card.dispatch('status', {})['stop_pending']
        assert rig.card.dispatch('rotate', {'angle_deg': -90, 'confirm': True})['code'] == 'BASE_BUSY'
        rig.native.fail_zero = False
    else:
        end = time.monotonic()+.5
        while len(rig.native.writes) < 2 and time.monotonic() < end:
            time.sleep(.005)
        assert rig.card.dispatch('status', {})['stage'] == 'guard_stop'
    assert rig.card.dispatch('stop_move', {})['state'] == 'idle'
    assert len(rig.events) == 1 and rig.events[0][1] == ('error' if failed_zero else 'cancelled')
    assert len(rig.native.writes) >= 2 and all(not any(item.values()) for item in rig.native.writes[1:])


@pytest.mark.parametrize('reverse', [True, False])
def test_response_guard_stops_worker_and_reports_once(rig, reverse):
    assert rig.card.dispatch('move', {'x_m': -.3, 'confirm': True})['state'] == 'accepted'
    deadline = time.monotonic() + 3
    while not rig.done.wait(.025) and time.monotonic() < deadline:
        vx = .07 if reverse and rig.native.written.is_set() else 0.
        refresh(rig.nodes, velocity=(vx, 0., 0.))
    assert len(rig.events) == 1 and rig.events[0][1] == 'error'
    result = rig.events[0][2]
    assert result['reason'] == ('MOTION_REVERSED' if reverse else 'NO_MOTION_RESPONSE')
    assert not result['motion_response']['observed']
    assert rig.native.writes[0]['X'] < 0 and not any(rig.native.writes[-1].values())
    assert all(not item['Y'] for item in rig.native.writes)


@pytest.mark.parametrize('patch', [dict(x_m=0), dict(x_m=1.01), dict(yaw_deg=True),
                                   dict(yaw_deg=9), dict(yaw_deg=91), dict(yaw_deg=float('nan')),
                                   dict(y_m=.1), dict(confirm=False), dict(speed='turbo')])
def test_combined_rejects_invalid_second_stage_before_translation(rig, patch):
    rig.card.allow_move_rotate = True
    args = dict(x_m=.2, yaw_deg=20, confirm=True)
    assert rig.card.dispatch('move', {**args, **patch})['code']=='INVALID_ARGUMENT'
    assert not rig.native.writes and not rig.motion._active


def test_combined_schema_is_opt_in_and_legacy_canvas_safe(rig, device):
    rm = device.relative_move
    args = dict(x_m=.3, confirm=True, angle_deg=45)
    assert rm.target('move', args)==(.3,0.,0.)
    assert rm.target('move', dict(args,yaw_deg=0))==(.3,0.,0.)
    assert rm.target('rotate', dict(args,yaw_deg=30))==(0.,0.,math.radians(45))
    assert 'yaw_deg' not in rig.card.get_tool()['inputSchema']['properties']
    assert rig.card.dispatch('move', dict(args,yaw_deg=30))['code']=='COMBINED_MOVE_DISABLED'
    for trial in (True,False):
        card = device.S10RelativeMovePlugin(rig.motion,rig.servo,dict(allow_live=True,
            rotation_test_only=trial,allow_move_rotate=True))
        schema = card.get_tool()['inputSchema']
        if trial:
            assert 'yaw_deg' not in schema['properties']
            assert card.dispatch('move',dict(args,yaw_deg=30))['code']=='ROTATION_TEST_ONLY'
        else:
            assert schema['x-action-params']['move']['params']==['x_m','yaw_deg','speed','confirm']
            assert schema['properties']['yaw_deg']['default']==0
            assert card.dispatch('info',{})['allow_move_rotate']
    assert not rig.native.writes


@pytest.mark.parametrize('case', ['forward_left','reverse_right','late_pose','bias_wait','bias_timeout',
                                  'cancel','cancel_turn','push','stale',
                                  'segment','lost','deadline','zero_failed','move_error','turn_error'])
def test_combined_worker_one_owner_and_terminal(rig, device, monkeypatch, case):
    rm = device.relative_move
    sign = -1 if case=='reverse_right' else 1
    rig.nodes.motion_event_topic = '/test/events'
    rig.nodes.motion_result_topic = '/test/result'
    rig.nodes.motion_events = deque(maxlen=64)
    rig.card.allow_move_rotate = rig.card.allow_trim = True
    start = time.monotonic()
    now = start
    obs = sample(rm, now)
    def feedback(motion, bias, *, source=None):
        if now > start:
            assert source == 'LIO'
        if obs is None:
            raise ValueError('NO_CONTINUOUS_LIO')
        return obs
    with rig.motion._condition, monkeypatch.context() as patch:
        patch.setattr(device, 'time', SimpleNamespace(monotonic=lambda:now))
        patch.setattr(rm, 'feedback', feedback)
        receipt = rig.card.dispatch('move', dict(x_m=sign*.2,yaw_deg=sign*10,confirm=True))
        assert receipt['state']=='accepted'
        active = rig.motion._active
        combo = active['combo']
        assert not combo.move.allow_trim and combo.phase=='translate'
        if case.startswith('bias_'):
            combo.move.trial_bias = (-.012, -.038)
        for i in range(1,60):
            now = start+i*.1
            x = sign*min(.19,.04*(i-1))
            obs = sample(rm,now,x=x,velocity=(sign*.1 if 1<i<=6 else 0.,0.,0.))
            if case.startswith('bias_') and i>6:
                ready = combo.move.turn_ready_waited and case=='bias_wait'
                obs = replace(obs, velocity=(-.012 if ready else -.002, -.038, 0.),
                              trial_stationary=ready, settle_stationary=True)
            if case=='move_error' and i==3:
                obs = replace(obs,position=(x,.06,0.))
            if case=='zero_failed' and i==6:
                rig.native.fail_zero=True
            if case=='deadline':
                combo.move.deadline=start+2.2
            rig.motion._relative_tick(active)
            if rig.events or combo.phase=='handoff':
                break
        if not rig.events:
            assert combo.phase=='handoff' and combo.move.settled and not combo.turn.started
            assert combo.turn.deadline==combo.move.deadline
            assert rig.card.dispatch('status',{})['segment']=='handoff'
            assert rig.motion.dispatch('move',dict(duration=2))['code']=='BASE_BUSY'
            assert rig.card.dispatch('rotate',dict(angle_deg=20,confirm=True))['code']=='BASE_BUSY'
            assert not any(rig.native.writes[-1].values())
            if case=='cancel':
                rig.card.dispatch('stop_move',{})
            else:
                for j in range(20):
                    now=start+(i+j+1)*.1
                    if case in ('late_pose','bias_wait') and j==0:
                        obs=combo.turn.start
                        if case=='bias_wait':
                            obs=replace(sample(rm,now,x=x), velocity=(-.002,-.038,0.),
                                        trial_stationary=False,settle_stationary=True)
                        rig.motion._relative_tick(active)
                        assert not any(rig.native.writes[-1].values()) and combo.phase=='handoff'
                        i+=1
                        now+=.1
                    yaw=sign*min(.174,j*.03)
                    obs=sample(rm,now,x=x+min(.08,.012*j),yaw=yaw,
                               velocity=(0.,0.,.3*sign if 0<j<=6 else 0.))
                    if case=='stale':
                        obs=combo.turn.start
                    if case=='push':
                        obs=replace(obs,position=(x+.015,0.,0.))
                    if case=='segment':
                        obs=replace(obs,segment=('new',))
                    if case=='lost' or (case=='turn_error' and j==3):
                        obs=None
                    rig.motion._relative_tick(active)
                    if case=='cancel_turn' and j==1:
                        rig.card.dispatch('stop_move',{})
                    if rig.events:
                        break
        assert rig.motion._active is None and len(rig.events)==1
        aid,state,result,_=rig.events[0]
        assert aid==receipt['action_id'] and result['combined'] and result['action']=='move'
        events=list(rig.nodes.motion_events)
        assert [p['seq'] for p in events]==list(range(len(events)))
        assert all(p['action_id']==aid and p['schema']=='motus.motion_event/2' for p in events)
        assert sum(p['phase']=='terminal' for p in events)==1
        assert all(not w['Y'] for w in rig.native.writes)
        if case=='bias_timeout':
            assert state=='error' and result['reason']=='SETTLE_TIMEOUT' and result['turn_ready_waited']
            assert not any(w['Yaw'] for w in rig.native.writes)
            return
        if case in ('forward_left','reverse_right','late_pose','bias_wait'):
            assert result['turn_ready_waited']==(case=='bias_wait')
            assert result['handoff_waited']==(case in ('late_pose','bias_wait'))
            assert state=='completed' and result['settled'] and result['target_met'] and result['stop_confirmed']
            assert result['move_error_m']==pytest.approx(.01) and result['turn_drift_m']==pytest.approx(.08)
            assert result['net_x_m']==pytest.approx(sign*.19+.08)
            assert result['turn_imu_deg']==pytest.approx(math.degrees(sign*.174))
            assert any(sign*w['Yaw']>0 for w in rig.native.writes)
            assert all(not(w['X'] and w['Yaw']) for w in rig.native.writes)
            assert rig.nodes.motion_result['segment']=='rotate' and rig.nodes.motion_result['settled']
        else:
            assert state==('cancelled' if case.startswith('cancel') else 'error')
            assert not result['settled'] and not result['target_met']
            if case not in ('cancel_turn','turn_error'):
                assert not any(w['Yaw'] for w in rig.native.writes)
            if case=='zero_failed':
                assert not result['stop_confirmed']


def test_closed_loop_worker_reports_once_after_settling(rig):
    rig.nodes.motion_event_topic = '/s10_pro/state/motion_events'
    rig.nodes.motion_events = deque(maxlen=64)
    rig.nodes.motion_result_topic = '/s10_pro/state/motion_result'
    ports = rig.card.get_tool()['topic_out']
    assert ports == rig.card.dispatch('info', {})['topic_out']
    # The deployed Canvas uses topic_out.find(t => t && t.topic).
    assert [(p['topic'], p['format']) for p in ports] == [
        (rig.nodes.motion_result_topic, 'data/json'), (rig.nodes.motion_event_topic, 'data/json')]
    receipt = rig.card.dispatch('move', {'x_m': .1, 'confirm': True})
    deadline = time.monotonic() + 2
    while not rig.done.wait(.025) and time.monotonic() < deadline:
        count = len(rig.native.writes)
        moving = 1 <= count <= 3
        refresh(rig.nodes, x=.012*count if count <= 3 else .07,
                velocity=(.06 if moving else 0., 0., 0.))
    assert len(rig.events) == 1
    aid, status, result, name = rig.events[0]
    assert name == 'loco_relative_move' and aid == receipt['action_id']
    assert status == 'completed' and result['error_m'] == pytest.approx(.03)
    assert result['requested']['x_m'] == .1 and result['actual']['x_m'] == .07
    assert result['target_error']['position_m'] == result['error_m']
    assert result['stop_confirmed'] and result['settled'] and result['elapsed_s'] >= .4
    assert result['zero_commands_sent'] == sum(not any(w.values()) for w in rig.native.writes)
    stream = list(rig.nodes.motion_events)
    assert [p['seq'] for p in stream] == list(range(len(stream)))
    assert all(p['schema'] == 'motus.motion_event/1' and p['action_id'] == aid for p in stream)
    assert stream[0]['phase'] == 'start' and stream[0]['target_x_m'] == .1
    assert any(p['phase']=='coasting' for p in stream)
    assert stream[-1]['phase'] == 'terminal' and stream[-1]['settled']
    assert stream[-1]['x_m'] == pytest.approx(.07)
    view = rig.nodes.motion_result
    assert view['state'] == 'completed' and view['settled'] and view['stop_confirmed']
    assert view['target_met'] is True
    assert (view['unit'], view['target'], view['measured'], view['abs_error']) == ('cm', 10., 7., 3.)
    assert view['action_id'] == aid
    assert result == {k: v for k, v in rig.card.dispatch('status', {}).items()
                      if k not in ('allow_live', 'rotation_test_only', 'stop_pending')}
    assert not any(rig.native.writes[-1].values())


def test_loco_stop_cancels_relative_but_not_the_reverse(rig, device):
    rig.card.dispatch('rotate', {'angle_deg': 90, 'confirm': True})
    rig.motion.dispatch('stop', {})
    assert rig.events[0][1] == 'cancelled'
    rig.motion._acp_callback = lambda *_: None
    with rig.motion._condition:
        other = {'action_id': 'other', 'kind': 'velocity', 'deadline': time.monotonic()+2,
                 'next_send': time.monotonic()+1}
        rig.motion._active = other
        rig.card.dispatch('stop_move', {})
        assert rig.motion._active is other
        rig.motion._active = None


def test_check_lio_readonly_without_motion_authorization(rig, device):
    rig.card.allow_live = False
    reader = rig.nodes._display_pose = device.DisplayOdometry()
    rig.nodes.robot = SimpleNamespace(get_service_names_and_types=lambda: [
        ('/LIO_ENABLE', ['drdds/srv/StdSrvInt32'])])
    key = '/LIO_ODOM'
    reader._publishers[key] = b'publisher'
    status = rig.card.dispatch('check_lio', {})
    assert status['enable_service_visible'] and not status['lio_ready']
    assert status['streams'][key]['reason'] == 'no_frames'
    assert status['streams']['/LIO_ODOM_HIGH_FREQUENCY']['reason'] == 'no_single_publisher'
    reader.receive(key, SimpleNamespace(header=SimpleNamespace(frame_id='wrong'), child_frame_id=''))
    status = rig.card.dispatch('check_lio', {})
    assert not status['lio_ready'] and not rig.native.writes
    assert status['streams'][key]['last_rx_ms_ago'] is not None
    assert status['streams'][key]['reason'] == 'unexpected_odometry_frame'


@pytest.fixture
def commissioning(rig, device, rm, monkeypatch):
    # S10 Pro 1.0.19 start, delivered only to a fake client.
    command = 1
    rig.nodes.lio_speed_history = deque(maxlen=20)
    requests, future = [], Future()
    service = SimpleNamespace(Request=SimpleNamespace)
    monkeypatch.setitem(sys.modules, 'drdds.srv', SimpleNamespace(StdSrvInt32=service))
    client = SimpleNamespace(service_is_ready=lambda: True,
                             call_async=lambda req: requests.append(req.command) or future)
    def create_client(typ, name):
        assert typ is service and name == '/LIO_ENABLE'
        return client
    now = [time.monotonic()]
    monkeypatch.setattr(rm, 'time', SimpleNamespace(monotonic=lambda: now[0]))
    monkeypatch.setattr(rig.motion.settings, 'reported', lambda k: (rig.native.basic[k], now[0]))
    timers = []
    def create_timer(period, cb):
        assert period == .25
        timer = SimpleNamespace(tick=cb, cancel=lambda: None)
        timers.append(timer)
        return timer
    def tick(count=1, *, fresh=True):
        for _ in range(count):
            now[0] += .25
            if fresh:
                for j in range(4, -1, -1):
                    at = now[0] - j*.05
                    rig.nodes.relative_speed = (round(at*1000), at, (0., 0., 0.))
                    rig.nodes.lio_speed_history.append(rig.nodes.relative_speed)
            if timers:
                timers[0].tick()
    rig.nodes.robot = SimpleNamespace(create_client=create_client, create_timer=create_timer,
                                      destroy_timer=timers.remove, count_publishers=lambda _: 1,
                                      get_service_names_and_types=lambda: [('/LIO_ENABLE', ['drdds/srv/StdSrvInt32'])])
    reader = rig.nodes._display_pose = device.DisplayOdometry()
    reader._publishers.update({'/LIO_ODOM': b'A', '/LIO_ODOM_HIGH_FREQUENCY': b'B'})
    card = device.S10RelativeMovePlugin(rig.motion, rig.servo, {'lio_enable_command': command})
    return SimpleNamespace(card=card, client=client, command=command, requests=requests, future=future,
                           timers=timers, tick=tick, now=now,
                           reader=reader, enable=lambda: card.dispatch('enable_lio', {'confirm': True}))


@pytest.fixture
def preparing_lio(commissioning, rig, rm):
    c = commissioning
    n = rig.nodes
    # Simulate a pre-mode-switch stream whose publishers remain present after stop.
    c.reader._last_rx['/LIO_ODOM'] = time.monotonic()-20
    c.pose_available = False
    c.segment = 1
    def pose():
        if not c.pose_available:
            raise ValueError('NO_CONTINUOUS_LIO')
        p = SimpleNamespace(frame='map', child='', arrival=c.now[0], stamp_ns=int(c.now[0]*1e9),
                            xyz=(0., 0., 0.), rpy=(0., 0., 0.))
        return '/LIO_ODOM', p, SimpleNamespace(stamp_ns=c.segment)
    c.reader.control_sample = pose
    def refresh_feedback():
        n.motion_received_at = c.now[0]
        n.body_height_m, n.body_height_received_at = .39, c.now[0]
        n.relative_imu = (int(c.now[0]*1e9), c.now[0], n.relative_imu[2])
        n.relative_battery = (80, c.now[0])
    def step(count=1):
        for _ in range(count):
            c.tick()
            refresh_feedback()
            if c.prep.step(rig.motion):
                return True
        return False
    refresh_feedback()
    c.prep = rm.Preparation(rig.motion, None, c.card.lio_enable)
    c.step = step
    return c


def test_prepare_observes_post_mode_silence_once_and_waits_for_stable_pose(preparing_lio, rig):
    c = preparing_lio
    assert not c.step(14) and c.prep.result()['stage'] == 'lio' and not c.requests
    assert not c.step() and c.requests == [1] and not c.timers
    c.future.set_result(SimpleNamespace(result=1))
    assert not c.step(5) and not c.prep.result()['lio_ready']
    c.pose_available = True
    assert not c.step(4)
    c.segment += 1
    assert not c.step(4)
    assert c.step() and c.prep.result()['lio_ready'] and c.requests == [1]
    assert not rig.native.writes


def test_prepare_reuses_live_lio_without_creating_service_client(preparing_lio):
    c = preparing_lio
    c.reader.control_diagnostics = lambda: {'lio_ready': True}
    c.pose_available = True
    assert c.step(10) and not c.requests and not c.timers
    assert c.card.lio_enable.client is None
    assert c.prep.result()['lio_request']['state'] == 'already_ready'


def test_prepare_no_frames_after_successful_reply_is_not_ready(preparing_lio):
    c = preparing_lio
    c.step(15)
    c.future.set_result(SimpleNamespace(result=1))
    with pytest.raises(ValueError, match='LIO_NOT_STABLE'):
        c.step(120)
    assert c.requests == [1] and not c.prep.result()['lio_ready']


def test_prepare_stops_wait_on_cancel_or_estop(preparing_lio, rig):
    c = preparing_lio
    c.step(10)
    rig.native.basic['HES'] = 1
    with pytest.raises(ValueError, match='INVALID_HES'):
        c.step()
    c.prep.finish()
    c.tick(30)
    assert not c.requests and c.card.lio_enable.status()['state'] == 'cancelled'


@pytest.mark.parametrize('event', ['multiple', 'type', 'history', 'yaw'])
def test_lio_rechecks_graph_and_non_polled_velocity_samples(commissioning, rig, event):
    c = commissioning
    c.enable()
    c.tick(11)
    if event == 'multiple':
        rig.nodes.robot.count_publishers = lambda t: 2 if t == '/MOTION_INFO' else 1
    elif event == 'type':
        rig.nodes.robot.get_service_names_and_types = lambda: [('/LIO_ENABLE', ['other'])]
    else:
        stamp, at, _ = rig.nodes.lio_speed_history[-2]
        velocity = (.051, 0., 0.) if event == 'history' else (0., 0., .021)
        rig.nodes.lio_speed_history[-2] = (stamp, at, velocity)
    c.tick()
    assert not c.requests
    c.card.stop()


def test_canvas_hidden_speed_keeps_lio_guards(commissioning):
    c = commissioning
    result = DriverBundle([c.card]).dispatch('loco_relative_move',
        {'action': 'enable_lio', 'confirm': True, 'speed': 'slow', 'angle_deg': 10, 'x_m': .2, 'y_m': .2})
    assert result['state'] == 'waiting' and not c.requests
    c.card.dispatch('stop_move', {})
    c.tick(20)
    assert not c.requests


def test_manual_lio_enable_separates_reply_from_ready(commissioning, rig):
    c = commissioning
    assert not c.card.allow_live
    assert c.enable()['state'] == 'waiting'
    c.tick(11)
    assert not c.requests
    c.tick()
    assert not c.timers and c.requests == [c.command]
    assert c.enable()['code'] == 'LIO_ALREADY_REQUESTED'
    assert c.card.dispatch('check_lio', {})['request']['state'] == 'pending'
    c.card.lio_enable.sent_at -= 6
    assert c.card.dispatch('check_lio', {})['request']['state'] == 'unconfirmed'
    c.future.set_result(SimpleNamespace(result=42))
    diag = c.card.dispatch('check_lio', {})
    assert diag['request'] == {'state': 'replied', 'vendor_result': 42}
    assert not diag['lio_ready'] and c.requests == [c.command] and not rig.native.writes


def test_enable_only_when_confirmed_idle_and_no_frames(commissioning, rig):
    c = commissioning
    for args in ({}, {'confirm': 1}, {'confirm': True, 'command': 0}):
        assert c.card.dispatch('enable_lio', args)['code'] == 'INVALID_ARGUMENT'
    rig.servo._running = True
    assert c.enable()['code'] == 'BASE_BUSY'
    rig.servo._running = False
    c.client.service_is_ready = lambda: False
    assert c.enable() == {'state': 'waiting', 'reason': 'service_discovery'}
    c.card.dispatch('stop_move', {})
    rig.nodes.relative_speed = (1, c.now[0], (.1, 0., 0.))
    assert c.enable()['code'] == 'STATIONARY_FEEDBACK_REQUIRED'
    c.reader.receive('/LIO_ODOM', SimpleNamespace())
    assert c.enable()['code'] == 'CHECK_LIO_FIRST'
    assert not c.requests and not rig.native.writes


def test_enable_does_not_repeat_on_unknown_delivery(commissioning):
    c = commissioning
    def fail(req):
        c.requests.append(req.command)
        raise RuntimeError('unknown delivery')
    c.client.call_async = fail
    assert c.enable()['state'] == 'waiting'
    c.tick(13)
    assert c.card.lio_enable.status()['state'] == 'unconfirmed'
    assert not c.timers
    assert c.enable()['code'] == 'LIO_ALREADY_REQUESTED'
    assert c.requests == [c.command]


def test_startup_waits_for_late_service_and_publishers(commissioning, rig, device):
    c = commissioning
    c.card.start()
    assert not c.timers  # No implicit request on the default manual path.
    config = {'lio_enable_on_start': True}
    device.S10RelativeMovePlugin(rig.motion, rig.servo, config).start()
    assert not c.timers  # No command configured.
    config['lio_enable_command'] = c.command
    card = device.S10RelativeMovePlugin(rig.motion, rig.servo, config)
    c.client.service_is_ready = lambda: False
    publishers = c.reader._publishers.copy()
    c.reader._publishers.clear()
    card.start()
    c.tick(16)  # Vendor service appears four seconds late.
    assert card.lio_enable.status()['reason'] == 'service_discovery'
    c.client.service_is_ready = lambda: True
    c.tick(4)
    assert card.lio_enable.status()['reason'] == 'odometry_discovery'
    c.reader._publishers.update(publishers)
    c.tick(12)
    assert not c.requests
    c.tick()
    assert c.requests == [c.command] and not c.timers and not rig.native.writes


def test_lio_wait_restarts_quiet_window_after_lost_service_or_spin_gap(commissioning):
    c = commissioning
    c.enable()
    c.tick(3)
    c.client.service_is_ready = lambda: False
    c.tick()
    c.client.service_is_ready = lambda: True
    c.tick(4)
    assert not c.requests
    c.now[0] += 2
    c.tick(12)
    assert not c.requests
    c.tick()
    assert c.requests == [c.command]


def test_lio_wait_duplicate_deadline_and_stop(commissioning):
    c = commissioning
    c.client.service_is_ready = lambda: False
    c.enable()
    stale_tick = c.timers[0].tick
    c.tick(119)
    assert c.enable()['state'] == 'waiting' and len(c.timers) == 1
    c.tick()
    assert c.card.lio_enable.status()['state'] == 'timeout' and not c.timers
    c.client.service_is_ready = lambda: True
    c.enable()
    stale_tick()
    assert c.card.lio_enable.status()['reason'] == 'observing_streams'
    c.card.stop()
    c.tick(10)
    assert c.card.lio_enable.status()['state'] == 'cancelled' and not c.timers and not c.requests


@pytest.mark.parametrize('event', ['busy', 'charge', 'estop', 'frame', 'stale', 'motion', 'ready'])
def test_lio_rechecks_before_deferred_write(commissioning, rig, event):
    c = commissioning
    c.enable()
    c.tick(3)
    if event == 'busy':
        rig.servo._running = True
    elif event == 'charge':
        rig.native.basic['Charge'] = 1
    elif event == 'estop':
        rig.native.basic['HES'] = 1
    elif event == 'frame':
        c.reader.receive('/LIO_ODOM', SimpleNamespace())
    elif event == 'motion':
        rig.nodes.relative_speed = (100, c.now[0]+.25, (.2, 0., 0.))
    elif event == 'ready':
        c.reader.control_diagnostics = lambda: {'lio_ready': True}
    c.tick(fresh=event not in ('stale', 'motion'))
    assert not c.requests
    if event == 'stale':
        assert c.card.lio_enable.status()['reason'] == 'motion_feedback'
        c.card.stop()
    elif event == 'ready':
        assert c.card.lio_enable.status()['state'] == 'already_ready'
    else:
        assert c.card.lio_enable.status()['state'] == 'error'
    assert not c.timers


@pytest.mark.parametrize('value', [None, True, '1', 1.2, 0, 2, -1, 2**31, -2**31-1])
def test_invalid_command_stays_disabled(rm, value):
    assert rm.LioEnable(value, None).request(None)['code'] == 'LIO_ENABLE_NOT_CONFIGURED'


def test_calibrated_standing_requires_recent_continuous_stable_pose(device):
    reader = device.DisplayOdometry()
    key = '/LIO_ODOM'
    points = [SimpleNamespace(xyz=(0., 0., 0.), rpy=(0., 0., 0.), arrival=i*.1,
                              stamp_ns=i*100_000_000) for i in range(6)]
    reader._recent[key].extend(points)
    assert reader.stationary_pose(key, points[-1])
    points[-3].xyz = (.015, 0., 0.)
    assert not reader.stationary_pose(key, points[-1])
    reader._invalidate(key, 'reset')
    assert not reader.stationary_pose(key, points[-1])


@pytest.mark.parametrize('case', ['recover', 'repeat', 'segment', 'stale_pose', 'moving', 'deadline'])
def test_one_lio_wait_resets_stable_window_without_extending_stop(rm, case):
    c = rm.RelativeController((0.,0.,.16), sample(rm,0),0)
    for i,yaw in enumerate((0., .05, .14, .16, .16),1):
        v = (.08,0.,0.) if i==5 and case=='moving' else (0.,0.,.2 if i in (2,3) else 0.)
        cmd = c.step(sample(rm,i/10,yaw=yaw,velocity=v),i/10)
    assert cmd == rm.ZERO and c.coast_verified
    if case=='deadline':
        c.deadline = .60
    if case in ('moving','deadline'):
        assert not c.wait_for_lio(.60)
        return
    assert c.settling and c.wait_for_lio(.60)
    assert c.settling is None and c.last_tick==.5 and c.zero_since==.3
    if case=='repeat':
        assert not c.wait_for_lio(.61)
        return
    if case in ('segment','stale_pose'):
        obs = sample(rm,.7,yaw=.16)
        if case=='segment':
            obs = replace(obs, segment=('NEW',))
        else:
            obs = replace(obs, clocks=(*obs.clocks[:2],c.previous.clocks[-1]))
        with pytest.raises(ValueError, match='LIO_SEGMENT_CHANGED' if case=='segment' else 'STALE_FEEDBACK'):
            c.step(obs,.7)
        return
    for i in range(7,14):
        cmd=c.step(sample(rm,i/10,yaw=.16),i/10)
        if cmd is None:
            break
        assert cmd==rm.ZERO
    assert i>=11 and c.settled and c.result()['lio_waited']


@pytest.mark.parametrize('case', ['short_gap','publisher','zero_failed','no_zero'])
def test_lio_wait_worker_keeps_owner_and_only_sends_zero(rig, device, monkeypatch, case):
    rm = device.relative_move
    with rig.motion._condition:
        rig.card.dispatch('rotate', {'angle_deg': 20, 'confirm': True})
        active = rig.motion._active
        c = active['relative']
        now = time.monotonic()
        c.last_tick, c.zero_since = now-.1, now-.6
        c.turn = c.heading = c.angle
        c.coast_verified = True
        active['zero_count'] = 0 if case=='no_zero' else 2
        def gap(*args, **kwargs):
            if case=='publisher':
                raise device.ControlPoseUnavailable('odometry_publisher_changed')
            raise device.ControlPoseUnavailable('stale_control_pose', briefly_stale=True)
        monkeypatch.setattr(rm, 'feedback', gap)
        rig.native.fail_zero = case=='zero_failed'
        rig.motion._relative_tick(active)
        if case=='short_gap':
            assert rig.motion._active is active and active['zero_count']==3 and not rig.events
            assert c.lio_waited and c.command==rm.ZERO and c.settle_wait=='fresh_lio'
            rig.motion._relative_tick(active)
        assert rig.motion._active is None and len(rig.events)==1
        assert rig.events[0][1]=='error' and not rig.events[0][2]['settled']
        assert rig.events[0][2]['lio_problem']==('odometry_publisher_changed' if case=='publisher' else 'stale_control_pose')
        assert all(not any(v.values()) for v in rig.native.writes)


@pytest.mark.parametrize('age,brief', [(.27,True),(.35,False)])
def test_control_pose_carries_locked_stream_expiry(device, age, brief):
    reader = device.DisplayOdometry()
    key = '/LIO_ODOM'
    now = time.monotonic()
    item = SimpleNamespace(frame='map', stamp_ns=int((10-age)*1e9), arrival=now-age)
    reader._publishers[key] = b'publisher'
    reader._motion_clock = (10000, now)
    reader._latest[key] = (item, SimpleNamespace(stamp_ns=9000000000))
    with pytest.raises(device.ControlPoseUnavailable, match='NO_CONTINUOUS_LIO') as exc:
        reader.control_sample(source=key)
    assert exc.value.reason=='stale_control_pose' and exc.value.briefly_stale is brief


def test_actual_lio_cache_excludes_stale_and_single_samples(device):
    reader = device.DisplayOdometry()
    key = '/LIO_ODOM'
    now = time.monotonic()
    item = SimpleNamespace(frame='map', stamp_ns=10000000000, arrival=now)
    reader._publishers[key] = b'publisher'
    reader._motion_clock = (10000, now)
    reader._last_rx[key] = now
    reader._latest[key] = (item, None)
    assert not reader.control_diagnostics()['lio_ready']
    with pytest.raises(ValueError, match='NO_CONTINUOUS_LIO'):
        reader.control_sample()
    first = SimpleNamespace(stamp_ns=9950000000)
    reader._latest[key] = (item, first)
    assert reader.control_sample() == (key, item, first)
    assert reader.control_diagnostics()['source'] == key
    other = '/LIO_ODOM_HIGH_FREQUENCY'
    with pytest.raises(ValueError, match='NO_CONTINUOUS_LIO'):
        reader.control_sample(source=other)
    reader._publishers[other] = b'high'
    reader._latest[other] = (item, first)
    assert reader.control_sample(source=other)[0] == other
    assert reader.control_sample()[0] == key
    item.arrival -= .5
    assert reader.control_diagnostics()['streams'][key]['reason'] == 'stale_control_pose'
    with pytest.raises(ValueError, match='NO_CONTINUOUS_LIO'):
        reader.control_sample()


def test_expired_velocity_cannot_reconnect_or_write(device, monkeypatch):
    native = device.BasicServerClient({})
    monkeypatch.setattr(native, '_connect', lambda: pytest.fail('must not reconnect'))
    with pytest.raises(TimeoutError):
        native.send(0x00100001, 0x00110002, {}, valid_until=time.monotonic()+1)
    native._socket = SimpleNamespace(sendall=lambda *_: pytest.fail('must not send'))
    with pytest.raises(TimeoutError):
        native.send(0x00100001, 0x00110002, {}, valid_until=time.monotonic()-1)


def test_relative_acp_waits_for_admitted_response_not_status_or_stop(rig, device, monkeypatch):
    monkeypatch.setattr(device, '_notify_acp_async', rig.notify)
    def receive(*args):
        rig.events.append(args)
        rig.done.set()
    monkeypatch.setattr(device, '_post_acp_callback', receive)
    bundle = DriverBundle([rig.card])
    admission = rig.card.dispatch('move', {'x_m': 1., 'confirm': True})
    aid = admission['action_id']
    assert isinstance(aid, device.AdmittedAction)
    rig.card.dispatch('stop_move', {})
    result = rig.card.dispatch('status', {})
    assert result['stop_confirmed'] and not result['settled']
    assert result['elapsed_s'] >= 0 and result['zero_commands_sent'] == 1
    bundle.action_response_sent(result['action_id'])
    assert not rig.done.wait(.05)
    bundle.action_response_sent(aid)
    assert rig.done.wait(.5) and len(rig.events) == 1
    assert rig.events[0][:2] == (aid, 'cancelled')


def test_failed_stop_blocks_reuse_until_explicit_retry(rig):
    rig.card.dispatch('move', {'x_m': 1, 'confirm': True})
    rig.native.fail_zero = True
    assert rig.card.dispatch('stop_move', {})['code'] == 'STOP_UNCONFIRMED'
    status = rig.card.dispatch('status', {})
    assert status['stop_pending'] and not status['stop_confirmed']
    assert status['zero_commands_sent'] == 0
    assert rig.card.dispatch('move', {'x_m': 1, 'confirm': True})['code'] == 'BASE_BUSY'
    rig.native.fail_zero = False
    rig.card.dispatch('stop_move', {})
    assert not rig.motion.is_moving()
    assert len(rig.events) == 1 and rig.events[0][1] == 'error'
