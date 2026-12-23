"""Grasp planning: what the robot does about a box it has seen.

The plan follows from the box as measured in the image and from a few measured
dimensions of the robot, so a box at another place or of another width gets
another set of joint targets instead of a stored sequence of poses.
"""
IMAGE_CENTER_X = 320.0
CLAMP_CLEARANCE_M = 0.03
WRIST_DROP = 0.30


class Plan:
    def __init__(self, lift, left_wrist, right_wrist, left_joints, right_joints, box):
        self.lift = lift
        self.left_wrist = left_wrist
        self.right_wrist = right_wrist
        self.left_joints = left_joints
        self.right_joints = right_joints
        self.box = box

    def as_dict(self):
        return {'lift_m': self.lift, 'left_wrist': self.left_wrist, 'right_wrist': self.right_wrist,
                'left_joints_deg': [round(v * 57.2958, 1) for v in self.left_joints],
                'right_joints_deg': [round(v * 57.2958, 1) for v in self.right_joints], 'box': self.box}


def box_geometry(box, distance_cm, cm_per_pixel):
    """The box in centimetres: distance, sideways offset and width."""
    return {'distance_cm': round(distance_cm, 1),
            'offset_cm': round((box['center'] - IMAGE_CENTER_X) * cm_per_pixel, 1),
            'width_cm': round(box['width'] * cm_per_pixel, 1),
            'height_cm': round(box['height'] * cm_per_pixel, 1)}


# One base move is kept small, so that a wrong measurement or a wrong sign
# costs one short move and not a drive across the room.
MAX_STEP_FORWARD_M = 0.20
MAX_STEP_SIDEWAYS_M = 0.30


def base_moves(geometry, robot):
    """Base moves in metres that bring the robot level with the box at grasp distance.

    Sideways first, so the box stays in view, then forward; each one capped.
    """
    moves = []
    if abs(geometry['offset_cm']) > robot['align_tolerance_cm']:
        sideways = -geometry['offset_cm'] / 100.0 / robot['sideways_scale']
        moves.append((0.0, round(max(-MAX_STEP_SIDEWAYS_M, min(MAX_STEP_SIDEWAYS_M, sideways)), 2)))
    if abs(geometry['distance_cm'] - robot['grasp_distance_cm']) > robot['align_tolerance_cm']:
        forward = (geometry['distance_cm'] - robot['grasp_distance_cm']) / 100.0 / robot['forward_scale']
        moves.append((round(max(-MAX_STEP_FORWARD_M, min(MAX_STEP_FORWARD_M, forward)), 2), 0.0))
    return moves


def aligned(geometry, robot):
    return (abs(geometry['offset_cm']) <= robot['align_tolerance_cm']
            and abs(geometry['distance_cm'] - robot['grasp_distance_cm']) <= robot['align_tolerance_cm'])


def lift_target(geometry, robot):
    """Lift position that keeps the wrists within easy reach of the box; None when out of range.

    The clamp has to come down to the box, so the lower the box the lower the
    lift, but the wrists are kept no further than WRIST_DROP below the shoulders.
    """
    clamp_z = (geometry['height_cm'] - robot['grip_below_top_cm']) / 100.0 + robot['clamp_below_wrist_m']
    position = clamp_z - robot['shoulder_height_m'] + WRIST_DROP
    low, high = robot['lift_range_m']
    return round(min(high, max(low, position)), 3)


def wrist_targets(geometry, robot, lift):
    """Where both wrists go so that the clamp sits on the two sides of the box."""
    spread = max(geometry['width_cm'] / 200.0 + CLAMP_CLEARANCE_M, robot['min_spread_m'])
    if spread > robot['max_spread_m']:
        return None
    # The box is seldom exactly on the centre line: its sideways offset in the
    # image (positive to the robot's right) shifts both wrists the same way.
    centre_y = -geometry['offset_cm'] / 100.0
    # Where the near face of the box ends up once the base is aligned, plus
    # how far the hook reaches into the box's side wall, less the wrist's own
    # distance behind the hook.
    near_face = robot['front_offset_m'] + robot['grasp_distance_cm'] / 100.0
    forward = near_face + robot['hook_depth_m'] - robot['wrist_behind_tip_m']
    # Height above the floor, which is the frame the kinematics works in.
    height = (geometry['height_cm'] - robot['grip_below_top_cm']) / 100.0 + robot['clamp_below_wrist_m']
    return ((round(forward, 4), round(centre_y + spread, 4), round(height, 4)),
            (round(forward, 4), round(centre_y - spread, 4), round(height, 4)))


def plan(box, distance_cm, robot, left_model, right_model):
    """The grasp for one box: lift position and joint values for both arms, or a reason."""
    geometry = box_geometry(box, distance_cm, robot['cm_per_pixel'])
    lift = lift_target(geometry, robot)
    if lift is None:
        return None, 'lift_out_of_range'
    targets = wrist_targets(geometry, robot, lift)
    if targets is None:
        return None, 'box_too_wide'
    left = left_model.inverse(targets[0], lift)
    right = right_model.inverse(targets[1], lift)
    if left is None or right is None:
        return None, 'wrists_out_of_reach'
    return Plan(lift, targets[0], targets[1], left, right, geometry), None
