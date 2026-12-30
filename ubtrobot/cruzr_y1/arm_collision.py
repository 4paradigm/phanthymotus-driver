"""Self-collision check for the straight joint-space moves of the Y1 arm_control card.

Shapes enclose the factory avatar_description/avatar_v1 STL meshes. The display is
not in those meshes: its size follows the outline in resource/cruzr_y1.urdf and
its depth is an estimate. Loads, tools, people and objects nearby are not covered.
"""
from __future__ import annotations

import math

# Same clearance as self_collision_tolerance in the factory arm planning configs.
MARGIN_M = 0.02
# A path is sampled so that nothing moves further than this between two unsafe-looking samples.
STEP_M = 0.005
# Above the longest lever arm of any sphere centre about a joint axis (0.855 m, summed along the URDF chain).
ARM_REACH_M = 0.95

# Left arm joints 1-7 at zero pose in the lift frame, for which the spheres below were fitted.
ARM_JOINT_ORIGINS = (
    (0.0, 0.086, 0.0),
    (0.0, 0.2005, 0.0),
    (0.125, 0.2005, 0.0),
    (0.353, 0.2005, 0.0),
    (0.458, 0.2005, 0.0),
    (0.6895, 0.2005, 0.0),
    (0.6895, 0.2005, 0.0),
)
# Estimated: well inside MARGIN_M, above rounding differences between URDF exports.
ORIGIN_TOLERANCE_M = 0.003
# (joint that moves it, x, y, z, radius): left arm, all joints at 0, lift frame.
ARM_SPHERES = (
    (0, 0.001, 0.184, 0.029, 0.070),
    (0, 0.000, 0.184, -0.022, 0.070),
    (1, 0.009, 0.206, -0.047, 0.071),
    (1, 0.010, 0.205, 0.035, 0.072),
    (1, 0.101, 0.203, -0.001, 0.071),
    (2, 0.155, 0.201, 0.000, 0.041),
    (2, 0.353, 0.200, 0.024, 0.052),
    (2, 0.228, 0.200, 0.000, 0.042),
    (2, 0.352, 0.200, -0.030, 0.050),
    (2, 0.309, 0.200, 0.001, 0.051),
    (3, 0.369, 0.201, -0.053, 0.062),
    (3, 0.433, 0.201, 0.000, 0.060),
    (3, 0.366, 0.200, 0.042, 0.060),
    (4, 0.585, 0.203, -0.020, 0.048),
    (4, 0.511, 0.201, 0.000, 0.044),
    (4, 0.586, 0.200, 0.019, 0.049),
    (5, 0.606, 0.207, 0.042, 0.053),
    (5, 0.685, 0.230, 0.017, 0.049),
    (5, 0.689, 0.195, -0.001, 0.054),
    (6, 0.761, 0.108, -0.018, 0.041),
    (6, 0.767, 0.104, 0.024, 0.045),
    (6, 0.689, 0.243, -0.001, 0.040),
    (6, 0.778, 0.174, 0.023, 0.046),
    (6, 0.803, 0.117, -0.036, 0.044),
    (6, 0.765, 0.182, -0.023, 0.045),
    (6, 0.701, 0.159, -0.001, 0.049),
    (6, 0.754, 0.232, 0.000, 0.046),
    (6, 0.821, 0.100, 0.011, 0.046),
)
# The shoulder and upper arm cannot reach the own body within the URDF limits.
FIRST_LINK_NEAR_BODY = 3

# (lower corner, upper corner) in the lift frame.
LIFT_BOXES = {
    'torso': (((-0.062, -0.148, -0.068), (0.062, 0.148, 0.058)), ((-0.062, -0.084, -0.352), (0.083, 0.084, 0.12))),
    'head': (((-0.07, -0.10, 0.12), (0.10, 0.10, 0.39)),),
}
# (lower corner, upper corner) in base_link.
BASE_BOXES = {
    'chassis': (((-0.318, -0.268, -0.01), (0.318, 0.268, 0.03)), ((0.13, -0.212, 0.03), (0.263, 0.212, 0.092))),
    'column': (
        ((-0.065, -0.165, 0.0), (0.065, 0.165, 0.195)),
        ((-0.065, -0.052, 0.195), (0.03, 0.052, 0.24)),
        ((-0.065, -0.052, 0.24), (-0.01, 0.052, 0.9)),
        ((-0.065, -0.052, 0.9), (0.03, 0.052, 1.135)),
    ),
}

_IDENTITY = ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))


def _mat_mul(a, b):
    return tuple(
        tuple(sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3))
        for i in range(3)
    )


def _mat_vec(m, v):
    return (
        m[0][0] * v[0] + m[0][1] * v[1] + m[0][2] * v[2],
        m[1][0] * v[0] + m[1][1] * v[1] + m[1][2] * v[2],
        m[2][0] * v[0] + m[2][1] * v[1] + m[2][2] * v[2],
    )


def _axis_rotation(axis, angle):
    x, y, z = axis
    c, s = math.cos(angle), math.sin(angle)
    t = 1.0 - c
    return (
        (t * x * x + c, t * x * y - s * z, t * x * z + s * y),
        (t * x * y + s * z, t * y * y + c, t * y * z - s * x),
        (t * x * z - s * y, t * y * z + s * x, t * z * z + c),
    )


def _box_distance(point, box):
    return math.hypot(*(max(low - p, p - high, 0.0) for p, low, high in zip(point, *box)))


class ArmCollisionModel:
    """Distances between both arms and the body.

    chains maps 'left' and 'right' to the (position, unit axis) of the 7 joints
    in the lift frame at zero pose; the right arm mirrors the left one. Raises
    ValueError if the arm is not the one the spheres were fitted to.
    """

    def __init__(self, chains, lift_origin):
        for number, ((origin, _), fitted) in enumerate(zip(chains['left'], ARM_JOINT_ORIGINS), 1):
            if math.dist(origin, fitted) > ORIGIN_TOLERANCE_M:
                raise ValueError(f'arm_urdf_does_not_match_collision_shapes:arm joint {number}')
        self.chains = chains
        self.lift_origin = lift_origin

    def _spheres(self, side, angles):
        rot, pos = _IDENTITY, (0.0, 0.0, 0.0)
        frames = []
        for (origin, axis), angle in zip(self.chains[side], angles):
            joint_rot = _axis_rotation(axis, angle)
            # x -> rot * (joint_rot * (x - origin) + origin) + pos
            shift = tuple(o - r for o, r in zip(origin, _mat_vec(joint_rot, origin)))
            pos = tuple(p + s for p, s in zip(pos, _mat_vec(rot, shift)))
            rot = _mat_mul(rot, joint_rot)
            frames.append((rot, pos))
        mirror = 1.0 if side == 'left' else -1.0
        out = []
        for link, x, y, z, radius in ARM_SPHERES:
            rot, pos = frames[link]
            out.append((link, tuple(a + b for a, b in zip(_mat_vec(rot, (x, y * mirror, z)), pos)), radius))
        return out

    def clearances(self, angles, lift):
        """Distance in metres per checked pair; negative means overlap with an enclosing sphere."""
        ox, oy, oz = self.lift_origin
        body = dict(LIFT_BOXES)
        for name, boxes in BASE_BOXES.items():
            body[name] = tuple(
                tuple((x - ox, y - oy, z - oz - lift) for x, y, z in box) for box in boxes)
        arms = {side: self._spheres(side, angles[side]) for side in ('left', 'right')}
        out = {
            ('left arm', 'right arm'): min(
                math.dist(a, b) - ra - rb for _, a, ra in arms['left'] for _, b, rb in arms['right'])
        }
        for side, spheres in arms.items():
            for name, boxes in body.items():
                out[(f'{side} arm', name)] = min(
                    _box_distance(center, box) - radius
                    for link, center, radius in spheres if link >= FIRST_LINK_NEAR_BODY for box in boxes)
        return out

    def check_path(self, start, goal, lift):
        """Raise ValueError if the straight joint path brings two parts closer than MARGIN_M.

        A pair that already starts closer than that must not end up closer, so repeated
        small moves cannot creep in. On the way a pair may dip up to STEP_M below its start,
        because hands resting by the chassis dip slightly before they swing clear.
        """
        first = self.clearances(start, lift)
        at_goal = self.clearances(goal, lift)
        goal_limits = {pair: min(MARGIN_M, distance - 1e-9) for pair, distance in first.items()}
        limits = {pair: min(MARGIN_M, distance - STEP_M) for pair, distance in first.items()}
        travel = ARM_REACH_M * sum(abs(b - a) for side in start for a, b in zip(start[side], goal[side]))
        done, current = 0.0, first
        while travel and done < 1.0:
            # No distance can change faster than travel, so this step cannot skip a contact.
            spare = min(current[pair] - limits[pair] for pair in current)
            done = min(1.0, done + max(spare, STEP_M) / travel)
            current = self.clearances(
                {side: [a + (b - a) * done for a, b in zip(start[side], goal[side])] for side in start}, lift)
            if done >= 1.0:
                current, limits = at_goal, goal_limits
            for pair, distance in current.items():
                if distance < limits[pair]:
                    goal_clear = all(at_goal[p] >= goal_limits[p] for p in goal_limits)
                    problem = (
                        f'is already within {MARGIN_M * 100:.0f} cm of {pair[1]} and would get closer'
                        if first[pair] < MARGIN_M else f'would come closer than {MARGIN_M * 100:.0f} cm to {pair[1]}')
                    raise ValueError(
                        f'self_collision: {pair[0]} {problem} '
                        f'at {done * 100:.0f}% of the way to the target; the target pose itself is '
                        + ('clear' if goal_clear else 'too close as well'))
