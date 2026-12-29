"""Kuavo head gestures in controller coordinates (degrees, positive pitch down)."""
from __future__ import annotations

import math

# The Panther card's form and speed tiers, limited further by Kuavo's head card.
SPEEDS = {'low': 6., 'medium': 12., 'high': 20.}
MOTIONS = ('nod', 'shake', 'scan', 'reset')
PERIOD = .05
HOME = (0., 0.)
SETTLE_TIMEOUT = 2.5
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
# Longest path: centre from 30 deg, then three +/-20 deg scans (270 deg total).
# At 6 deg/s, cosine easing takes 270*pi/12 = 70.7 s, or 70.9 s after
# rounding each segment to 20 Hz. Holds (6 s) and 8 x 2.5 s settling make 96.9 s.
# Leave room inside the driver's 125 s ACP timeout for scheduling and delivery.
RUN_TIMEOUT = 105.
ACTIONS = {
    'start': ([], '启动卡片'),
    'info': ([], '查看头部状态'),
    'nod': (['cycles', 'nod_amplitude_deg', 'speed'], '点头'),
    'shake': (['cycles', 'shake_amplitude_deg', 'speed'], '摇头'),
    'scan': (['cycles', 'scan_amplitude_deg', 'scan_hold_s', 'speed'], '左右扫视'),
    'reset': ([], '低速归中'),
    'cancel': ([], '取消并保持当前姿态'),
    'stop': ([], '停止本卡动作'),
    'stop_move': ([], '请求全身软件暂停'),
}


def _range(title, minimum, maximum, default, kind='number'):
    return {'title': title, 'type': kind, 'minimum': minimum, 'maximum': maximum, 'default': default,
            'description': f'{title}，范围 {minimum}–{maximum}，默认 {default}'}


FIELDS = {
    'cycles': _range('次数', 1, 3, 2, 'integer'),
    'nod_amplitude_deg': _range('向下点头幅度（°）', 5, 25, 20),
    'shake_amplitude_deg': _range('单侧摇头幅度（°）', 5, 20, 20),
    'scan_amplitude_deg': _range('单侧扫视幅度（°）', 5, 20, 20),
    'scan_hold_s': _range('每侧停留时间（秒）', .2, 1., .8),
    'speed': {'type': 'string', 'title': '速度', 'enum': list(SPEEDS), 'default': 'high',
              'oneOf': [{'const': name, 'title': f'{label}（{speed:g}°/s）'}
                        for (name, speed), label in zip(SPEEDS.items(), ('低速', '中速', '高速'))],
              'description': '关节目标峰值速度，低速 6、中速 12、高速 20°/s'},
}


class AcceptedGesture(str):
    """Only the admission response may release the MCP completion gate."""
    response_mark = 'kuavo_head_gesture'


def plan(action, args):
    """Return the speed tier and a bounded sequence of (pose, hold seconds)."""
    if action not in MOTIONS:
        raise ValueError('unknown head gesture')
    if args.keys() - FIELDS.keys() - {'instance_id', '_tool_name', '_trace_id'}:
        raise ValueError('unknown head gesture parameter')
    if action == 'reset':
        return 'low', [(HOME, 0.)]
    speed = args.get('speed', FIELDS['speed']['default'])
    if not isinstance(speed, str) or speed not in SPEEDS:
        raise ValueError('speed must be low, medium or high')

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
        return speed, [((0., amp), 0.), (HOME, 0.)] * cycles
    hold = read('scan_hold_s') if action == 'scan' else 0.
    return speed, [((amp, 0.), hold), ((-amp, 0.), hold)] * cycles + [(HOME, 0.)]


def distance(a, b):
    return max(abs(a[0] - b[0]), abs(a[1] - b[1]))


def segment(start, target, speed):
    """Limit the peak (pi/2 times mean) at 20 Hz. Never catch up in a burst."""
    steps = max(1, math.ceil(distance(start, target) * math.pi / (2 * SPEEDS[speed] * PERIOD)))
    for i in range(1, steps):
        ratio = .5 * (1. - math.cos(math.pi * i / steps))
        yield tuple(a + (b - a) * ratio for a, b in zip(start, target))
    yield target
