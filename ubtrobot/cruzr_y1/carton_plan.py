"""Grasp planning: what the robot does about a box it has seen.

The plan follows from the box as measured in the image and from a few measured
dimensions of the robot, so a box at another place or of another width gets
another set of joint targets instead of a stored sequence of poses.

It is made for the clamps, not for the wrists. Where the two clamps are to
hold the box is worked out first, on its two side walls; from that follows
where the wrists have to go, with each clamp hanging below its wrist as it
does when the robot is ready to handle a box.
"""
from carton_gripper import CLAMPING_LINE_M, PAD_M

# How far below the shoulders the wrists are kept, so that the arms reach the box without stretching.
WRIST_DROP = 0.27


def box_geometry(measured):
    """The box in centimetres, from what the camera measured of it.

    Distance is from the robot's front edge to the near face of the box, the
    sideways offset is positive when the box is to the robot's right.
    """
    return {'distance_cm': round(measured['distance_m'] * 100.0, 1),
            'offset_cm': round(measured['offset_m'] * 100.0, 1),
            'width_cm': round(measured['width_m'] * 100.0, 1),
            'height_cm': round(measured['height_m'] * 100.0, 1)}


# One base move is kept small, so that a wrong measurement or a wrong sign
# costs one short move and not a drive across the room.
MAX_STEP_FORWARD_M = 0.20
MAX_STEP_SIDEWAYS_M = 0.30


def base_moves(geometry, robot):
    """Base moves in metres that bring the robot level with the box, as far ahead of it as it is to be aligned.

    Sideways first, so the box stays in view, then forward; each one capped.
    """
    moves = []
    if abs(geometry['offset_cm']) > robot['align_tolerance_cm']:
        sideways = -geometry['offset_cm'] / 100.0 / robot['sideways_scale']
        moves.append((0.0, round(max(-MAX_STEP_SIDEWAYS_M, min(MAX_STEP_SIDEWAYS_M, sideways)), 2)))
    if abs(geometry['distance_cm'] - robot['align_distance_cm']) > robot['align_tolerance_cm']:
        forward = (geometry['distance_cm'] - robot['align_distance_cm']) / 100.0 / robot['forward_scale']
        moves.append((round(max(-MAX_STEP_FORWARD_M, min(MAX_STEP_FORWARD_M, forward)), 2), 0.0))
    return moves


def aligned(geometry, robot):
    return (abs(geometry['offset_cm']) <= robot['align_tolerance_cm']
            and abs(geometry['distance_cm'] - robot['align_distance_cm']) <= robot['align_tolerance_cm'])


def approach_moves(robot):
    """Base moves in metres that carry the robot from where it aligned to where it grasps.

    The last stretch is driven on the base's own measure of how far it has
    gone, not on the picture: close in, the bottom of the picture cuts the
    box off and its distance can no longer be seen. Each move is capped, so
    that a base that drives further than it is told cannot run the robot into
    the box in one go.
    """
    forward = (robot['align_distance_cm'] - robot['grasp_distance_cm']) / 100.0 / robot['forward_scale']
    if forward <= 0:
        return []
    steps = [MAX_STEP_FORWARD_M] * int(forward // MAX_STEP_FORWARD_M)
    if forward - sum(steps) > 1e-9:
        steps.append(round(forward - sum(steps), 2))
    return [(step, 0.0) for step in steps]


def hold_targets(geometry, robot):
    """Where the two clamps are to hold the box: on its two side walls, at the top edge.

    Each point is in metres from the robot's base. x is along the wall, as far
    behind the box's front face as `clamp_behind_front_m` says, so that the
    clamp, which is about as deep as that, has wall under all of it. y is at a
    side wall; the box's sideways offset in the image, positive to the robot's
    right, moves both the same way. z is where the top of the clamp's pad is
    to be, `hold_below_top_cm` below the top of the box: level with the top
    edge of a plain wall, or under the lip of a bin's rim.
    """
    centre_y = -geometry['offset_cm'] / 100.0
    half = geometry['width_cm'] / 200.0
    x = robot['front_offset_m'] + geometry['distance_cm'] / 100.0 + robot['clamp_behind_front_m']
    z = geometry['height_cm'] / 100.0 - robot['hold_below_top_cm'] / 100.0
    return (round(x, 4), round(centre_y + half, 4), round(z, 4)), (round(x, 4), round(centre_y - half, 4), round(z, 4))


def lift_target(geometry, robot):
    """Lift position that keeps the wrists within easy reach of the box; None when out of range.

    The clamps have to come down to the box, and each hangs below its wrist,
    so the lower the box the lower the lift; but the wrists are kept no
    further than WRIST_DROP below the shoulders.
    """
    wrist_z = geometry['height_cm'] / 100.0 - robot['hold_below_top_cm'] / 100.0 + PAD_M
    position = wrist_z - robot['shoulder_height_m'] + WRIST_DROP
    low, high = robot['lift_range_m']
    return round(min(high, max(low, position)), 3)


def wrist_targets(holds, robot):
    """Where both wrists go for the clamps to hold at `holds` (left, right), as they hang in the ready pose.

    Each clamp holds below its wrist by the height of its pad, and inboard of
    it by the clamping line; `clamp_axial_m` is how far the clamping line is
    along the wrist's axis, which is the wrist link's local -X on both arms,
    so in the ready pose it points straight ahead. The wrists are to keep the
    orientation they have in the ready pose, which is what keeps the trays up.
    """
    axial, sideways, below = robot['clamp_axial_m'], CLAMPING_LINE_M, PAD_M
    left, right = holds
    return ((round(left[0] - axial, 4), round(left[1] + sideways, 4), round(left[2] + below, 4)),
            (round(right[0] - axial, 4), round(right[1] - sideways, 4), round(right[2] + below, 4)))
