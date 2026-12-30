"""Pure Kuavo v63 arm gesture planning in raw joint radians.

Targets were derived from this component's arm axes and forward kinematics.
Runtime arm geometry and controller limits must agree before a plan is returned.
This module does not publish, check collisions, or validate hardware motion.
"""
from __future__ import annotations

import math
from xml.etree.ElementTree import ParseError

from kuavo_teleop.model import ARM_NAMES, BODY_NAMES, HEAD_NAMES, SIDES, PreviewModel


ACTIONS = ('salute', 'welcome', 'raise', 'shake_hands', 'high_five', 'arms_out', 'reset')
SPEED_MIN, SPEED_MAX, DEFAULT_SPEED = .2, .8, .3
DEFAULT_CYCLES = 2
MIRROR_SIGNS = (1., -1., -1., 1., -1., -1., 1.)
JOINT_NAMES = tuple(ARM_NAMES['left']) + tuple(ARM_NAMES['right'])
PEAK_INTERPOLATION_RATE = 15 / 8


def turnaround_accelerations(waypoints, durations):
    """Normalized (start acceleration, end deceleration) per incoming stroke."""
    starts = [0.] * len(waypoints)
    ends = [0.] * len(waypoints)
    # Keep the approach, display poses and final return at rest. Only a
    # reversal between two elbow swings can share a nonzero acceleration.
    for i in range(1, len(waypoints) - 2):
        previous, current, following = waypoints[i-1:i+2]
        if current['hold_s'] or following['hold_s']:
            continue
        if not any(current['label'].startswith(prefix) and following['label'].startswith(prefix)
                   for prefix in ('wave_', 'shake_')):
            continue
        positions = zip(previous['positions_rad'], current['positions_rad'], following['positions_rad'])
        changes = {j: (b-a, c-b) for j, (a, b, c) in enumerate(positions) if a != b or b != c}
        if changes.keys() - {3, 10} or len(set(changes.values())) != 1:
            continue
        incoming, outgoing = next(iter(changes.values()))
        if incoming * outgoing >= 0:
            continue
        # The first swing is shorter. Match angular acceleration in rad/s²
        # using the actual rounded durations, including for a single cycle.
        in_scale = abs(incoming) / durations[i] ** 2
        out_scale = abs(outgoing) / durations[i+1] ** 2
        shared = 4. * min(in_scale, out_scale)
        ends[i], starts[i+1] = shared / in_scale, shared / out_scale
    return list(zip(starts, ends))


def motion_ratio(phase, start_accel=0., end_decel=0.):
    """Quintic interpolation with zero velocity at both endpoints."""
    u, v = phase, 1 - phase
    # The correction has zero value and slope at both boundaries. For
    # coefficients in [0, 4] the rate stays in [0, 15/8] on the full stroke.
    return u ** 3 * (10 + u * (-15 + 6 * u)) + .5 * u**2 * v**2 * (start_accel*v - end_decel*u)


def motion_rate(phase, start_accel=0., end_decel=0.):
    """Derivative of motion_ratio with respect to normalized trajectory time."""
    u, v = phase, 1 - phase
    return 30 * u**2 * v**2 + .5 * u * v * (start_accel*v*(2 - 5*u) - end_decel*u*(3 - 5*u))


# Left-arm angles in the checked-in v63 geometry. Positive shoulder roll
# abducts the left arm, negative shoulder pitch raises it forward, and negative
# elbow pitch flexes it. Right-arm rotations follow the reflected axis vectors.
# At the zero-body reference pose these shoulder angles put the upper arm
# nearly horizontal. Folding the salute elbow brings the end link beside the
# head; this is an FK design, not a hand/head collision clearance guarantee.
# The welcome elbow sweeps the forearm laterally in the torso frame. Only it moves
# during waving, keeping all shoulder and wrist angles fixed.
_LEFT_DEG = {
    'salute': (-90., 90., 0., -138., 0., 0., 0.),
    'welcome': (-90., 90., 0., -93., 0., 0., 0.),
    'raise': (-120., 10., 0., -20., 0., 0., 0.),
    'shake_hands': (-35., 10., 0., -55., 0., 0., 0.),
    'high_five': (-45., 15., 0., -90., 0., 0., 0.),
    'arms_out': (0., 90., 0., -10., 0., 0., 0.),
    'reset': (0., 0., 0., 0., 0., 0., 0.),
}


def _number(value, field):
    if type(value) not in (int, float) or not math.isfinite(value):
        raise ValueError('invalid_' + field)
    return float(value)


def _parameters(action, args):
    if action not in ACTIONS:
        raise ValueError('unknown_arm_gesture')
    if not isinstance(args, dict) or args.keys() - {
            'side', 'salute_side', 'speed', 'cycles', 'instance_id', '_trace_id', '_tool_name'}:
        raise ValueError('unknown_arm_gesture_parameter')
    speed = _number(args.get('speed', DEFAULT_SPEED), 'speed')
    if not SPEED_MIN <= speed <= SPEED_MAX:
        raise ValueError('speed_outside_0.2_to_0.8_rad_s')
    cycles = args.get('cycles', DEFAULT_CYCLES)
    if type(cycles) is not int or not 1 <= cycles <= 5:
        raise ValueError('cycles_must_be_an_integer_between_1_and_5')
    side = args.get('salute_side', args.get('side', 'right')) if action == 'salute' else args.get('side', 'right')
    if not isinstance(side, str) or side not in ('left', 'right', 'both'):
        raise ValueError('invalid_arm_gesture_side')
    if action == 'salute' and side == 'both':
        raise ValueError('salute_requires_one_arm')
    sides = list(SIDES) if side == 'both' or action == 'reset' else [side]
    return speed, cycles if action in ('welcome', 'shake_hands') else 1, sides


def _arm_geometry(model, side):
    chain = model.geometry[side]
    first = next(i for i, joint in enumerate(chain) if joint[0] == ARM_NAMES[side][0])
    return chain[first:]


def _runtime_model(snapshot):
    if not isinstance(snapshot, dict):
        raise ValueError('runtime_arm_snapshot_required')
    names = list(BODY_NAMES) + list(JOINT_NAMES) + list(HEAD_NAMES)
    if snapshot.get('joint_names') != names:
        raise ValueError('runtime_joint_order_mismatch')
    values = snapshot.get('q')
    if not isinstance(values, (list, tuple)) or len(values) != 20:
        raise ValueError('measured_20_joint_positions_required')
    q = [_number(value, 'measured_joint') for value in values]
    urdf = snapshot.get('urdf')
    if not isinstance(urdf, str) or not urdf.strip() or len(urdf) > 2 * 1024**2:
        raise ValueError('runtime_urdf_required')
    try:
        model = PreviewModel(urdf=urdf)
        reference = PreviewModel()
        for side in SIDES:
            for _, kind, xyz, rotation, axis in model.geometry[side]:
                values = xyz + sum(rotation, []) + (axis or [])
                if kind not in ('fixed', 'revolute', 'continuous') or any(not math.isfinite(v) for v in values):
                    raise ValueError('invalid_runtime_arm_chain')
            current, expected = _arm_geometry(model, side), _arm_geometry(reference, side)
            if len(current) != len(expected):
                raise ValueError('runtime_arm_geometry_mismatch')
            for actual, original in zip(current, expected):
                name, kind, xyz, rotation, axis = actual
                expected_name, expected_kind, expected_xyz, expected_rotation, expected_axis = original
                if name != expected_name or kind != expected_kind:
                    raise ValueError('runtime_arm_geometry_mismatch')
                joint, reference_joint = model.joints[name], reference.joints[name]
                if any(joint.find(tag).attrib['link'] != reference_joint.find(tag).attrib['link']
                       for tag in ('parent', 'child')):
                    raise ValueError('runtime_arm_geometry_mismatch')
                vectors = [(xyz, expected_xyz),
                           (sum(rotation, []), sum(expected_rotation, []))]
                if axis is not None or expected_axis is not None:
                    if axis is None or expected_axis is None:
                        raise ValueError('runtime_arm_geometry_mismatch')
                    vectors.append((axis, expected_axis))
                if any(len(a) != len(b) or any(abs(x-y) > 1e-6 for x, y in zip(a, b))
                       for a, b in vectors):
                    raise ValueError('runtime_arm_geometry_mismatch')
        model.background_q = dict(zip(BODY_NAMES, q[:4]))
    except (KeyError, IndexError, StopIteration, AttributeError, TypeError, ParseError) as exc:
        raise ValueError('invalid_runtime_arm_geometry') from exc
    expected_hash = snapshot.get('model_sha256')
    if expected_hash is not None and expected_hash != model.sha256:
        raise ValueError('runtime_urdf_hash_mismatch')
    return model, reference, q[4:18]


def _effective_bounds(bounds, model, reference):
    if not isinstance(bounds, (tuple, list)) or len(bounds) != 14:
        raise ValueError('runtime_14_arm_joint_bounds_required')
    result = []
    for name, pair in zip(JOINT_NAMES, bounds):
        if not isinstance(pair, (tuple, list)) or len(pair) != 2:
            raise ValueError('invalid_runtime_arm_joint_bounds')
        low, high = [_number(value, 'runtime_arm_bound') for value in pair]
        if low >= high:
            raise ValueError('invalid_runtime_arm_joint_bounds')
        runtime_low, runtime_high = [_number(value, 'urdf_joint_bound') for value in model.limits[name]]
        if runtime_low >= runtime_high:
            raise ValueError('invalid_runtime_urdf_joint_bounds')
        low = max(low, runtime_low, reference.limits[name][0])
        high = min(high, runtime_high, reference.limits[name][1])
        if low >= high:
            raise ValueError('incompatible_runtime_arm_joint_bounds')
        result.append((low, high))
    return result


def _left_pose(name, *, elbow=None):
    q = list(_LEFT_DEG[name])
    if elbow is not None:
        q[3] = elbow
    return [math.radians(value) for value in q]


def plan(action, args, *, snapshot, bounds):
    """Build bounded waypoints while preserving every unselected arm joint."""
    speed, cycles, sides = _parameters(action, args)
    model, reference, start = _runtime_model(snapshot)
    limits = _effective_bounds(bounds, model, reference)
    waypoints = []

    def waypoint(label, left=None, *, hold=0., measured=False):
        target = list(start)
        if not measured:
            for side in sides:
                values = left if side == 'left' else [value * sign for value, sign in zip(left, MIRROR_SIGNS)]
                offset = 0 if side == 'left' else 7
                target[offset:offset+7] = values
        for name, value, (low, high) in zip(JOINT_NAMES, target, limits):
            if not low <= value <= high:
                raise ValueError('arm_gesture_target_outside_runtime_limits:' + name)
        eef = {side: model.forward(side, target[offset:offset+7])[0]
               for side, offset in (('left', 0), ('right', 7))}
        if any(not math.isfinite(value) for pose in eef.values() for value in pose):
            raise ValueError('invalid_runtime_arm_forward_kinematics')
        waypoints.append({'label': label, 'positions_rad': target, 'hold_s': hold, 'eef_base': eef})

    # A checked start is also required when only one arm is selected.
    for name, value, (low, high) in zip(JOINT_NAMES, start, limits):
        if not low <= value <= high:
            raise ValueError('measured_arm_outside_runtime_limits:' + name)
    if action == 'reset':
        waypoint('reset', _left_pose('reset'), hold=.2)
    else:
        # Approach the gesture directly from the measured start.
        # Cyclic extrema have no dwell; display poses and final targets settle.
        waypoint(action, _left_pose(action), hold=0. if action in ('welcome', 'shake_hands') else .2)
        if action == 'welcome':
            for cycle in range(cycles):
                for index, elbow in enumerate((-78., -108.)):
                    waypoint(f'wave_{cycle+1}_{index+1}', _left_pose(action, elbow=elbow))
        elif action == 'shake_hands':
            for cycle in range(cycles):
                for index, elbow in enumerate((-48., -62.)):
                    waypoint(f'shake_{cycle+1}_{index+1}', _left_pose(action, elbow=elbow))
        if action != 'arms_out':
            waypoint('return', hold=.2, measured=True)
    return {'action': action, 'speed': speed, 'cycles': cycles, 'selected_sides': sides,
            'joint_names': list(JOINT_NAMES), 'waypoints': waypoints,
            'runtime_urdf_sha256': model.sha256, 'eef_frame': 'base_link',
            'holds_pose': action == 'arms_out', 'returns_to_start': action not in ('arms_out', 'reset'),
            'collision_checked': False, 'hardware_validated': False}
