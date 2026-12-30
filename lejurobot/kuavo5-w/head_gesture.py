"""Kuavo head gestures in controller coordinates (degrees, positive pitch down)."""
from __future__ import annotations

import math

# Fixed position profiles. Keep pitch below the new yaw rate, consistent
# with the more restrictive pitch policy in head_servo. No velocity mode.
PEAK_SPEED_DEG_S = 48.
PITCH_SPEED_DEG_S = 40.
# The old 24 deg/s cosine over the smallest (5 deg) gesture peaked at
# 2 * 24**2 / 5 deg/s². Short corrections should not accelerate harder.
MAX_ACCEL_DEG_S2 = 2 * 24.0**2 / 5
MOTIONS = ('nod', 'shake', 'scan', 'reset')
PERIOD = .01
# Retain the 40 ms cap on wall time sampled from the profile. Limit actual
# angular increments to two nominal ticks even when feedback runs at 25 Hz.
MAX_ADVANCE_S = .04
MAX_STEP_TIME_S = 2 * PERIOD
HOME = (0., 0.)
SETTLE_TIMEOUT = 2.5
PEAK_STABLE_S = .2
# Software policies, not measured hardware safety limits. Historical v63
# absolute-position tests show direction-dependent residuals (see
# ROBOT_INSPECTION.md, 2026-11-18/19), not a fixed 5 degree offset.
# The residual cap comes from head.move_pos/zero. Tracking and settling budgets
# remain uncalibrated on Kuavo. Never enlarge commands to compensate.
RESIDUAL_LIMIT_DEG = 5.
# Requiring relative error below half the amplitude makes the peak and return
# acceptance regions disjoint. 0.4 is a software choice, not a measured ratio.
RELATIVE_ERROR_FRACTION = .4
MAX_TRACKING_DEG = 8.
# Pace the next command before the last command hits the tracking guard.
# A 5 deg residual plus two 100 Hz steps fits below this software
# threshold. Reserve the remaining 1.5 deg for changes between samples.
MAX_COMMAND_LEAD_DEG = 6.5
# Longest path: centre from 30 deg, then three +/-25 deg scans (330 deg total).
# Nominal cosine easing takes under 12 s including frame rounding.
# Holds (6 s) and 8 x 2.5 s settling bring that to under 38 s.
# Feedback waits count against the same 105 s deadline, inside the 125 s ACP timeout.
RUN_TIMEOUT = 105.
ACTIONS = {
    'start': ([], 'Start'),
    'info': ([], 'Info'),
    'nod': (['cycles', 'nod_amplitude_deg'], 'Nod'),
    'shake': (['cycles', 'shake_amplitude_deg'], 'Shake head'),
    'scan': (['cycles', 'scan_amplitude_deg', 'scan_hold_s'], 'Scan'),
    'reset': ([], 'Reset'),
    'stop': (['whole_body'], 'Stop'),
}


def _range(title, minimum, maximum, default, kind='number'):
    return {'title': title, 'type': kind, 'minimum': minimum, 'maximum': maximum, 'default': default,
            'description': f'{title}，范围 {minimum}–{maximum}，默认 {default}'}


FIELDS = {
    'cycles': _range('次数', 1, 3, 2, 'integer'),
    'nod_amplitude_deg': _range('向下点头幅度（°）', 5, 25, 22),
    'shake_amplitude_deg': _range('单侧摇头幅度（°）', 5, 25, 25),
    'scan_amplitude_deg': _range('单侧扫视幅度（°）', 5, 25, 25),
    'scan_hold_s': _range('每侧停留时间（秒）', .2, 1., .8),
}


class AcceptedGesture(str):
    """Only the admission response may release the MCP completion gate."""
    response_mark = 'kuavo_head_gesture'


def plan(action, args):
    """Return a bounded sequence of (pose, hold seconds)."""
    if action not in MOTIONS:
        raise ValueError('unknown head gesture')
    if args.keys() - FIELDS.keys() - {'speed', 'instance_id', '_tool_name', '_trace_id'}:
        raise ValueError('unknown head gesture parameter')
    # Old canvases can retain a speed field. Accept only historical values
    # and never use the value to select a different command rate.
    if 'speed' in args and args['speed'] not in ('low', 'medium', 'high'):
        raise ValueError('invalid legacy head gesture speed')
    if action == 'reset':
        return [(HOME, 0.)]

    def read(name):
        field = FIELDS[name]
        value = args.get(name, field['default'])
        kinds = (int,) if field['type'] == 'integer' else (int, float)
        if type(value) not in kinds or not field['minimum'] <= value <= field['maximum']:
            raise ValueError(f"{name} must be a {field['type']} in [{field['minimum']}, {field['maximum']}]")
        return value

    cycles = read('cycles')
    amp = read(action + '_amplitude_deg')
    if action == 'nod':
        return [((0., amp), 0.), (HOME, 0.)] * cycles
    hold = read('scan_hold_s') if action == 'scan' else 0.
    return [((amp, 0.), hold), ((-amp, 0.), hold)] * cycles + [(HOME, 0.)]


def distance(a, b):
    return max(abs(a[0] - b[0]), abs(a[1] - b[1]))


def tracking_error(measured, command):
    """Check the last issued target, including while settling at a waypoint."""
    error = distance(measured, command)
    if error > MAX_TRACKING_DEG:
        raise RuntimeError(f'head gesture tracking error exceeds software limit: error_deg={error:.2f}, '
                           f'measured_deg={measured}, command_deg={command}')
    return error


def segment_duration(start, target):
    # Synchronize both axes. For the cosine profile peak speed is pi*d/2T
    # and peak acceleration is pi²*d/2T².
    yaw = abs(target[0] - start[0]) / PEAK_SPEED_DEG_S
    pitch = abs(target[1] - start[1]) / PITCH_SPEED_DEG_S
    ramp = math.sqrt(2 * distance(start, target) / MAX_ACCEL_DEG_S2)
    steps = max(1, math.ceil(max(yaw, pitch, ramp) * math.pi / (2 * PERIOD)))
    return steps * PERIOD


def interpolate(start, target, elapsed, duration):
    if elapsed >= duration:
        return target
    ratio = .5 * (1. - math.cos(math.pi * elapsed / duration))
    return tuple(a + (b-a) * ratio for a, b in zip(start, target))


def paced_elapsed(elapsed, duration, advance, scale):
    """Limit angular speed near the lead guard, including on the slow cosine tails."""
    proposed = min(duration, elapsed + advance)
    if (scale >= 1. and advance <= MAX_STEP_TIME_S) or proposed == elapsed:
        return proposed
    # Reducing the phase clock by scale also slows an already slow tail.
    # Instead cap the actual change in angle, then recover its cosine phase.
    phase = math.pi * elapsed / duration
    peak = math.pi / (2 * duration)
    remaining_cos = math.cos(phase) - 2 * peak * min(advance, MAX_STEP_TIME_S) * scale
    if remaining_cos <= math.cos(math.pi * proposed / duration):
        return proposed
    return duration * math.acos(remaining_cos) / math.pi


def segment(start, target):
    """Nominal samples of the time-based cosine profile."""
    steps = round(segment_duration(start, target) / PERIOD)
    for i in range(1, steps):
        yield interpolate(start, target, i * PERIOD, steps * PERIOD)
    yield target
