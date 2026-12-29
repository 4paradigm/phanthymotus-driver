"""No ROS, network or hardware: exercise the controller and the real S10 velocity worker."""
from collections import deque
from concurrent.futures import Future
from dataclasses import replace
import importlib.util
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
    limit = .18 if turning else .1
    goal = (0., 0., direction*zone) if turning else (direction*zone, 0., 0.)
    c = rm.RelativeController(goal, sample(rm, 0.), 0., speed='slow')
    assert rm._zone_cap(zone*2, zone, limit) == limit
    assert rm._zone_cap(zone*.1, zone, limit) == pytest.approx(.3*limit)
    for i in range(1, 7):
        position = zone*direction*(i-1)/10
        obs = sample(rm, i/10, yaw=position) if turning else sample(rm, i/10, x=position)
        cmd = c.step(obs, i/10)
        assert cmd[1] == cmd[0 if turning else 2] == 0.
    # A fast approach may lower the cap further. At the midpoint even a
    # pause cannot lift the zone cap or the turn weight-transfer cap.
    assert 0 < direction*cmd[2 if turning else 0] < limit/2
    for i in range(7, 12):
        obs = sample(rm, i/10, yaw=position) if turning else sample(rm, i/10, x=position)
        cmd = c.step(obs, i/10)
    assert cmd[2 if turning else 0] == pytest.approx(direction*(rm.TURN_START_CAP if turning else limit/2))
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


def test_weight_transfer_caps_yaw_without_bypassing_horizontal_speed_guard(rm):
    c = rm.RelativeController((0., 0., 1.), sample(rm, 0), 0, speed='fast')
    for i in range(1, 9):
        cmd = c.step(sample(rm, i/10), i/10)
        assert 0 < cmd[2] <= .08
    for i in range(9, 13):
        cmd = c.step(sample(rm, i/10, yaw=.02*(i-8), velocity=(0., 0., .2)), i/10)
    assert cmd[2] > .08
    assert c.step(sample(rm, 1.3, yaw=.1, velocity=(.08, 0., .15)), 1.3)[2] <= .08
    with pytest.raises(ValueError, match='UNEXPECTED_MOTION'):
        c.step(sample(rm, 1.4, yaw=.11, velocity=(.103, 0., .15)), 1.4)


def test_stale_pose_never_expands_success_tolerance(rm):
    ctrl = rm.RelativeController((.2, 0., 0.), sample(rm, 0.), 0.)
    ctrl.step(sample(rm, .1), .1)
    with pytest.raises(ValueError, match='STALE_FEEDBACK'):
        ctrl.step(sample(rm, .3, x=.16, age=.26), .3)
    assert not ctrl.result()['settled']


@pytest.mark.parametrize('on_stop', [False, True])
def test_turn_stops_for_position_drift_even_below_speed_guard(rm, on_stop):
    c = rm.RelativeController((0., 0., .15), sample(rm, 0), 0, allow_trim=True)
    assert c.step(sample(rm, .1), .1) == pytest.approx((0., 0., .025))
    yaw = .14 if on_stop else .05
    cmd = c.step(sample(rm, .2, x=.028, yaw=yaw), .2)
    assert (cmd == rm.ZERO) is on_stop
    with pytest.raises(ValueError, match='ROTATION_DRIFT'):
        c.step(sample(rm, .3, x=.051, yaw=yaw), .3)
    result = c.result()
    assert result['error_m'] == result['peak_turn_drift_m'] == .051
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
    nodes._display_pose.control_sample = lambda: ('/LIO_ODOM', pose, SimpleNamespace(stamp_ns=1))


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
    def finished(*args):
        events.append(args)
        done.set()
    monkeypatch.setattr(device, '_notify_acp_async', finished)
    motion.start()
    refresh(nodes)
    yield SimpleNamespace(native=native, nodes=nodes, motion=motion, servo=servo,
                          nav=nav, card=card, events=events, done=done)
    native.fail_zero = False
    motion.stop()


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


def test_prepare_single_action_in_order_then_no_velocity(prep):
    args = {'confirm': True}
    accepted = prep.card.dispatch('prepare', args)
    assert accepted['state'] == 'accepted'
    repeat = prep.card.dispatch('prepare', args)
    assert repeat['state'] == 'running' and repeat['duplicate']
    assert repeat['current_action_id'] == accepted['action_id'] and 'action_id' not in repeat
    assert prep.card.dispatch('rotate', dict(args, angle_deg=10))['code'] == 'BASE_BUSY'
    advance_preparation(prep, 1)
    assert prep.card.dispatch('status', {})['stage'] == 'stand_up'
    for _ in range(4):
        repeat = prep.card.dispatch('prepare', dict(args, speed='slow', x_m=.2, angle_deg=10))
        assert repeat['stage'] == 'stand_up' and repeat['sent'] == ['stand_up']
        assert repeat['current_action_id'] == accepted['action_id']
    prep.nodes.motion_state, prep.nodes.gait_state = 17, 4097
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
    assert len(prep.events) == 1
    aid, state, result, name = prep.events[0]
    assert (aid, state, name) == (accepted['action_id'], 'completed', 'loco_relative_move')
    assert result['stage'] == 'ready' and result['sent'] == ['stand_up', 'mode', 'gait']
    duplicate = prep.card.dispatch('prepare', args)
    assert duplicate['state'] == 'debounced' and duplicate['last_state'] == 'completed'
    assert 'action_id' not in duplicate and len(prep.events) == 1 and not prep.motion.is_moving()


@pytest.mark.parametrize('speed', ['slow', 'normal', 'fast'])
def test_canvas_hidden_speed_does_not_block_prepare(prep, speed):
    bundle = DriverBundle([prep.card])
    # The Canvas select has a value even when hidden by x-action-params.
    assert 'speed' not in prep.card.get_tool()['inputSchema']['x-action-params']['prepare']['params']
    result = bundle.dispatch('loco_relative_move', {'action': 'prepare', 'confirm': True, 'speed': speed,
                                                   'x_m': .2, 'y_m': .2, 'angle_deg': 15})
    assert result['state'] == 'accepted'
    prep.card.dispatch('stop_move', {})
    assert not prep.native.writes


@pytest.mark.parametrize('action', ['prepare', 'enable_lio'])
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


def test_prepare_waits_after_stand_without_repeating_or_extending_deadline(prep, rm):
    prep.nodes.motion_state, prep.nodes.gait_state = 17, 4097
    c = rm.Preparation(prep.motion, None)
    c.sent.append('stand_up')
    c.since -= 6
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
    assert prep.card.dispatch('prepare', {'confirm': True})['state'] == 'accepted'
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
    prep.nodes.relative_battery = (12, time.monotonic())
    assert action()['error'] == 'LOW_BATTERY'
    prep.nodes.relative_battery = None
    assert action()['error'] == 'NO_FRESH_BATTERY'
    assert not prep.native.writes


def test_prepare_repeated_tick_does_not_advance_or_send(prep, rm):
    controller = rm.Preparation(prep.motion, None)
    assert not controller.step(prep.motion)
    assert not controller.fresh and not prep.native.writes and controller.stable is None
    assert not controller.step(prep.motion) and not prep.native.writes


def test_prepare_lost_feedback_aborts_before_write(prep):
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


def test_closed_loop_worker_reports_once_after_settling(rig):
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


def test_failed_stop_blocks_reuse_until_explicit_retry(rig):
    rig.card.dispatch('move', {'x_m': 1, 'confirm': True})
    rig.native.fail_zero = True
    assert rig.card.dispatch('stop_move', {})['code'] == 'STOP_UNCONFIRMED'
    assert rig.card.dispatch('status', {})['stop_pending']
    assert rig.card.dispatch('move', {'x_m': 1, 'confirm': True})['code'] == 'BASE_BUSY'
    rig.native.fail_zero = False
    rig.card.dispatch('stop_move', {})
    assert not rig.motion.is_moving()
    assert len(rig.events) == 1 and rig.events[0][1] == 'error'
