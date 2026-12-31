"""Execute an explicitly timed, positions-only joint trajectory on the shared PiPER Driver."""
from dataclasses import asdict
import json
import math
import time

from agilex.piper.intent_motion import checked_state
from agilex.piper.monitor import JOINT_NAMES
from agilex.piper.user_motion import require_controller_idle, vector, _status


PERIOD_S = .05
MAX_RATE_DEG_S = 5.


def parse_trajectory(payload):
    if isinstance(payload, str):
        if len(payload) > 500_000:
            raise ValueError('Trajectory JSON is too large.')
        payload = json.loads(payload)
    if not isinstance(payload, dict) or set(payload) != {'joint_names', 'points'}:
        raise ValueError('Provide joint_names and points.')
    if payload['joint_names'] != list(JOINT_NAMES):
        raise ValueError('Expected joint_names in joint1 through joint6 order.')
    points = payload['points']
    if not isinstance(points, list) or not 2 <= len(points) <= 1201:
        raise ValueError('Provide 2 to 1201 trajectory points.')
    trajectory = []
    for point in points:
        if not isinstance(point, dict) or set(point) != {'time_from_start_s', 'positions_rad'}:
            raise ValueError('Each point must contain time_from_start_s and positions_rad.')
        stamp, = vector([point['time_from_start_s']], 1, 'time_from_start_s')
        radians = vector(point['positions_rad'], 6, 'positions_rad')
        positions = tuple(map(math.degrees, radians))
        if not all(math.isfinite(angle) for angle in positions) or not 0 <= stamp <= 60:
            raise ValueError('Positions must be finite and times must be within 0 to 60 seconds.')
        if trajectory:
            previous_time, previous = trajectory[-1]
            duration = stamp - previous_time
            if duration < PERIOD_S - 1e-9:
                raise ValueError('Trajectory times must increase by at least 0.05 seconds.')
            if max(abs(a - b) for a, b in zip(positions, previous)) > MAX_RATE_DEG_S * duration + 1e-9:
                raise ValueError('Trajectory exceeds the initial 5 degree/s per-joint limit.')
        elif stamp != 0:
            raise ValueError('First trajectory point must be at time zero.')
        trajectory.append((stamp, positions))
    return trajectory


def follow(driver, trajectory, check, *, clock=time.monotonic, sleep=time.sleep, wall=time.time):
    """Follow the supplied polyline, keeping every segment endpoint."""
    check()
    state = checked_state(driver, ready=True)
    require_controller_idle(driver)
    bounds = driver.joint_bounds_deg()
    if any(not low <= angle <= high for _, point in trajectory
           for angle, (low, high) in zip(point, bounds)):
        raise ValueError('Trajectory contains a target outside the effective joint limits.')
    initial = trajectory[0][1]
    if max(abs(a - b) for a, b in zip(state.joints_deg, initial)) > .5:
        raise RuntimeError('Measured joints differ from the trajectory start by more than 0.5 degrees.')

    commanded = initial
    attempted = False
    last_tick = clock()
    command_deadline = last_tick + trajectory[-1][0] + 8
    try:
        for (previous_time, start), (end_time, goal) in zip(trajectory, trajectory[1:]):
            duration = end_time - previous_time
            started = clock()
            while True:
                remaining = duration - (clock() - started)
                if remaining > 1e-9:
                    sleep(min(PERIOD_S, remaining))
                check()
                now = clock()
                if now - last_tick > .2 or now > command_deadline:
                    raise RuntimeError('Trajectory command loop missed its timing budget.')
                last_tick = now
                feedback = checked_state(driver, ready=True)
                if max(abs(a - b) for a, b in zip(feedback.joints_deg, commanded)) > 3:
                    raise RuntimeError('Measured joints lost trajectory tracking.')
                elapsed = now - started
                fraction = 1. if elapsed >= duration - 1e-9 else elapsed / duration
                commanded = tuple(a + (b - a) * fraction for a, b in zip(start, goal))
                attempted = True
                sent_at = wall()
                driver._command(tuple(round(v * 1000) for v in commanded), 5, expected_enabled=(True,) * 6)
                if fraction >= 1.:
                    break

        stable_since = None
        last_feedback = sent_at
        deadline = clock() + 5
        while clock() < deadline:
            check()
            feedback = checked_state(driver, ready=True)
            status = _status(driver)
            if feedback.feedback_time > last_feedback:
                if feedback.feedback_time - last_feedback > .2:
                    stable_since = None
                last_feedback = feedback.feedback_time
                arrived = (status.time_stamp > sent_at and int(status.arm_status.motion_status) == 0
                           and max(abs(a - b) for a, b in zip(feedback.joints_deg, commanded)) <= .5)
                stable_since = (stable_since if stable_since is not None else clock()) if arrived else None
                if stable_since is not None and clock() - stable_since >= .5:
                    return {'state': 'completed', 'final_state': asdict(feedback)}
            sleep(PERIOD_S)
        raise RuntimeError('Timed out waiting for fresh, stable trajectory arrival.')
    except BaseException:
        if attempted:
            driver._hold_on_error(5)
        raise


def execute_trajectory(runtime, trajectory):
    """Execute within the caller's existing motion reservation."""
    runtime.require_motion_permission()
    driver = runtime.connected(cancel_event=runtime.cancel)
    original_check = driver._check_cancelled
    original_permission = getattr(driver, 'require_control_permission', None)

    def check():
        if runtime.cancel.is_set():
            raise RuntimeError('Trajectory cancelled.')
        original_check()
        runtime.require_motion_permission()

    driver._check_cancelled = check
    driver.require_control_permission = runtime.require_motion_permission
    try:
        return follow(driver, trajectory, check)
    finally:
        driver._check_cancelled = original_check
        driver.require_control_permission = original_permission
