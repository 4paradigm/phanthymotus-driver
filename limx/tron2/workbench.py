"""LimX TRON2 workbench poses and staged routing against tron2_dach.urdf."""
from functools import lru_cache
import math

from pose import Geometry
from reset import DEFAULT_NATURAL_HOME_Q, duration_for_change
from vendor import validate_movej

# Official limxdynamics/tron2_env websocket.py `_second_joint`:
# keeps arms parallel to the workbench edge (x≈0.01..0.04m) while bending
# elbows outward sideways to lift hands clear of the table before swinging forward.
WORKBENCH_INTERMEDIATE_Q = (
    0.000999913, -0.00449967, 1.482, -1.57, 0.0036, 0.00289989, -0.00160009,
    0.0415001, 0.1279, -1.4808, -1.57, -0.00739986, 0.0151, -0.0624998,
)

# Official limxdynamics/tron2_env examples/replay_data.py `DEFAULT_INIT_JOINTS`:
# arms positioned horizontally above the workbench inside the MoveP workspace.
WORKBENCH_READY_Q = (
    0.026899, 0.2612, -0.02709991, -1.5477003, 0.265, 0.0180999, -0.0614999,
    0.008999, -0.269, 0.02069998, -1.5567001, -0.254, -0.02309972, 0.06469989,
)

# DACH reset waypoint for withdrawing from high or deep work surfaces.
WORKBENCH_HIGH_RETRACT_Q = (
    -0.75, 0.55, 0.80, -2.10, 0., 0., 0.,
    -0.75, -0.55, -0.80, -2.10, 0., 0., 0.,
)
HIGH_RETRACT_GRASPER_X_M = 0.34
HIGH_RETRACT_GRASPER_Z_M = -0.25

# RUA demonstration start pose; head angles use the public pitch/yaw convention.
WORK_READY_ARM_DEG = (
    -40., 60., -60., -60., 30., -30., -30.,
    -40., -60., 60., -60., -30., -30., 30.,
)
RUA_WORK_READY_Q = tuple(math.radians(angle) for angle in WORK_READY_ARM_DEG)
RUA_WORK_HEAD_PITCH_DEG = -50.
RUA_WORK_HEAD_YAW_DEG = 0.

RAISE_TO_WORKBENCH_DEFAULT_TIME = 4.0
RAISE_TO_WORKBENCH_MIN_TIME = 2.0
RAISE_TO_WORKBENCH_MAX_TIME = 60.0

# Deterministic URDF FK + joint-geometry routing thresholds for tron2_dach.urdf.
# At natural hanging, grasper_*_Link z≈-0.626m and display tip z≈-0.691m.
# At WORKBENCH_INTERMEDIATE_Q, grasper z≈-0.308..-0.347m and x≈+0.009..+0.028m.
# At WORKBENCH_READY_Q, grasper x≈+0.318..+0.324m (display tip x≈+0.382..+0.389m) and z≈-0.300..-0.313m.
RAISE_GRASPER_LOW_Z_M = -0.55
RAISE_TIP_LOW_Z_M = -0.57
RAISE_SIDE_YAW_RAD = 0.7
RAISE_ELBOW_LOW_RAD = -1.0

RESET_AT_TARGET_TOLERANCE_DEG = 1.0
RESET_FORWARD_X_M = 0.12
RESET_SIDE_YAW_RAD = 1.0
RESET_ELBOW_BENT_RAD = -0.5


@lru_cache(maxsize=1)
def _geometry():
    return Geometry()


def arm_ee_positions(q):
    """Compute left/right elbow, grasper, and display gripper-tip FK in base_Link frame."""
    if not isinstance(q, (list, tuple)) or len(q) < 14:
        raise ValueError('Expected at least 14 arm joint angles for FK routing')
    points = _geometry().positions(q[:14])
    return {
        'left': {
            'elbow': points['elbow_L_Link'],
            'grasper': points['grasper_L_Link'],
            'tip': points['display_hand_gripper_L_a_tip_Link'],
        },
        'right': {
            'elbow': points['elbow_R_Link'],
            'grasper': points['grasper_R_Link'],
            'tip': points['display_hand_gripper_R_a_tip_Link'],
        },
    }


def validate_raise_time(duration):
    if isinstance(duration, bool) or not isinstance(duration, (int, float)):
        raise ValueError('raise_to_workbench time must be a finite number from 2.0 to 60.0 seconds')
    try:
        valid = math.isfinite(duration) and RAISE_TO_WORKBENCH_MIN_TIME <= duration <= RAISE_TO_WORKBENCH_MAX_TIME
    except OverflowError:
        valid = False
    if not valid:
        raise ValueError('raise_to_workbench time must be a finite number from 2.0 to 60.0 seconds')
    return float(duration)


def _arm_is_low(q, ee, side, offset):
    grasper_z = ee[side]['grasper'][2]
    tip_z = ee[side]['tip'][2]
    yaw = q[offset + 2]
    elbow = q[offset + 3]
    return (
        grasper_z < RAISE_GRASPER_LOW_Z_M
        or tip_z < RAISE_TIP_LOW_Z_M
        or (abs(yaw) > RAISE_SIDE_YAW_RAD and elbow > RAISE_ELBOW_LOW_RAD)
    )


def _arm_is_forward(q, ee, side, offset):
    max_x = max(ee[side]['elbow'][0], ee[side]['grasper'][0], ee[side]['tip'][0])
    yaw = q[offset + 2]
    elbow = q[offset + 3]
    return (
        max_x > RESET_FORWARD_X_M
        or (abs(yaw) < RESET_SIDE_YAW_RAD and elbow < RESET_ELBOW_BENT_RAD)
    )


def needs_intermediate_for_raise(current_q):
    """Return True when raising directly to WORKBENCH_READY_Q could sweep low arms into the workbench."""
    ee = arm_ee_positions(current_q)
    return any(_arm_is_low(current_q, ee, side, offset) for side, offset in (('left', 0), ('right', 7)))


def _at_pose(current_q, target_q):
    tolerance = math.radians(RESET_AT_TARGET_TOLERANCE_DEG)
    return len(current_q) >= 14 and len(target_q) >= 14 and all(
        b - tolerance <= a <= b + tolerance for a, b in zip(current_q[:14], target_q[:14])
    )


def _reset_routing(current_q, target_q, high_retract=False):
    """Decide both waypoints from the same pair of FK samples."""
    if _at_pose(current_q, target_q):
        return False, False
    cur_ee = arm_ee_positions(current_q)
    tgt_ee = arm_ee_positions(target_q)
    for side, offset in (('left', 0), ('right', 7)):
        cur_low = _arm_is_low(current_q, cur_ee, side, offset)
        cur_fwd = _arm_is_forward(current_q, cur_ee, side, offset)
        tgt_low = _arm_is_low(target_q, tgt_ee, side, offset)
        tgt_fwd = _arm_is_forward(target_q, tgt_ee, side, offset)
        if (cur_fwd and tgt_low) or (cur_low and tgt_fwd):
            via_high = not _at_pose(current_q, WORKBENCH_HIGH_RETRACT_Q) and (high_retract or any(
                arm['grasper'][0] > HIGH_RETRACT_GRASPER_X_M or arm['grasper'][2] > HIGH_RETRACT_GRASPER_Z_M
                for arm in cur_ee.values()
            ))
            return True, via_high
    return False, False


def needs_intermediate_for_reset(current_q, target_q):
    """Return whether the arms cross between low and forward regions."""
    return _reset_routing(current_q, target_q)[0]


def needs_high_retract_for_reset(current_q, target_q):
    """Return whether a routed reset should first withdraw from a high or deep reach."""
    return _reset_routing(current_q, target_q)[1]


def plan_raise_to_workbench(current_q, stage_duration=RAISE_TO_WORKBENCH_DEFAULT_TIME):
    """Build a 1-stage or 2-stage MoveJ plan to reach WORKBENCH_READY_Q safely."""
    duration = validate_raise_time(stage_duration)
    routed = needs_intermediate_for_raise(current_q)
    stages = []
    if routed:
        inter_q, inter_t = validate_movej(list(WORKBENCH_INTERMEDIATE_Q), duration)
        stages.append({
            'label': 'workbench_intermediate',
            'target_pose': 'workbench_intermediate',
            'target_q': inter_q,
            'duration': inter_t,
        })
    ready_q, ready_t = validate_movej(list(WORKBENCH_READY_Q), duration)
    stages.append({
        'label': 'workbench_ready',
        'target_pose': 'workbench_ready',
        'target_q': ready_q,
        'duration': ready_t,
    })
    return {
        'action': 'raise_to_workbench',
        'status': 'validated',
        'motion_sent': False,
        'joint_count': 14,
        'time': duration,
        'total_duration_seconds': sum(s['duration'] for s in stages),
        'target_q': ready_q,
        'target_pose': 'workbench_ready',
        'routed_via_intermediate': routed,
        'stages_total': len(stages),
        'stages': stages,
    }


def _reset_arm_stages(current_q, waypoints, direct_reset=None):
    stages = []
    for label, q in waypoints:
        if direct_reset is None:
            delta = max(abs(math.degrees(a - b)) for a, b in zip(current_q, q))
            duration = duration_for_change(delta)
        else:
            duration = direct_reset['duration_seconds']
        current_q, duration = validate_movej(list(q), duration)
        stages.append({
            'label': label,
            'target_pose': 'natural_home' if label == 'home' else label,
            'target_q': current_q,
            'duration': duration,
        })
    return stages


def plan_reset_to_work(current_q, *, high_retract=False, reset_head=True):
    """Plan the DACH arm stages only; the executor handles the optional final head move."""
    if type(high_retract) is not bool or type(reset_head) is not bool:
        raise ValueError('high_retract and reset_head must be booleans')
    waypoints = []
    if high_retract or not _at_pose(current_q, RUA_WORK_READY_Q):
        ee = arm_ee_positions(current_q)
        if any(_arm_is_low(current_q, ee, side, offset) for side, offset in (('left', 0), ('right', 7))):
            waypoints.append(('workbench_intermediate', WORKBENCH_INTERMEDIATE_Q))
        elif not _at_pose(current_q, WORKBENCH_HIGH_RETRACT_Q) and (high_retract or any(
            abs(y) < .40 and (x > HIGH_RETRACT_GRASPER_X_M or z > HIGH_RETRACT_GRASPER_Z_M)
            for x, y, z in (arm['grasper'] for arm in ee.values())
        )):
            waypoints.append(('workbench_high_retract', WORKBENCH_HIGH_RETRACT_Q))
    waypoints.append(('rua_work_ready', RUA_WORK_READY_Q))
    stages = _reset_arm_stages(current_q, waypoints)
    plan = {
        'action': 'reset_to_work',
        'target_pose': 'rua_work_ready',
        'routed_via_intermediate': stages[0]['label'] == 'workbench_intermediate',
        'routed_via_high_retract': stages[0]['label'] == 'workbench_high_retract',
        'reset_head': reset_head,
        'stages_total': len(stages),
        'stages': stages,
        'duration_seconds': sum(stage['duration'] for stage in stages),
    }
    if reset_head:
        plan['head_target_deg'] = [RUA_WORK_HEAD_PITCH_DEG, RUA_WORK_HEAD_YAW_DEG]
    return plan


def plan_reset_stages(reset_data, *, enable_workbench_routing=True, high_retract=False):
    """Build a direct MoveJ or, for identified DACH arms only, route via one or two waypoints."""
    if type(high_retract) is not bool:
        raise ValueError('high_retract must be a boolean')
    current_q = reset_data['current_q']
    target_q = reset_data['target_q']
    routed = via_high = False
    if enable_workbench_routing:
        routed, via_high = _reset_routing(current_q, target_q, high_retract)
    waypoints = []
    if via_high:
        waypoints.append(('workbench_high_retract', WORKBENCH_HIGH_RETRACT_Q))
    if routed:
        waypoints.append(('workbench_intermediate', WORKBENCH_INTERMEDIATE_Q))
    waypoints.append(('home', target_q))

    stages = _reset_arm_stages(current_q, waypoints, direct_reset=None if routed else reset_data)
    return {
        **reset_data,
        'action': 'reset',
        'duration_seconds': sum(stage['duration'] for stage in stages),
        'target_pose': 'natural_home',
        'routed_via_intermediate': routed,
        'routed_via_high_retract': via_high,
        'stages_total': len(stages),
        'stages': stages,
    }


__all__ = [
    'DEFAULT_NATURAL_HOME_Q',
    'WORKBENCH_INTERMEDIATE_Q',
    'WORKBENCH_READY_Q',
    'WORKBENCH_HIGH_RETRACT_Q',
    'HIGH_RETRACT_GRASPER_X_M',
    'HIGH_RETRACT_GRASPER_Z_M',
    'WORK_READY_ARM_DEG',
    'RUA_WORK_READY_Q',
    'RUA_WORK_HEAD_PITCH_DEG',
    'RUA_WORK_HEAD_YAW_DEG',
    'RAISE_TO_WORKBENCH_DEFAULT_TIME',
    'RAISE_TO_WORKBENCH_MIN_TIME',
    'RAISE_TO_WORKBENCH_MAX_TIME',
    'arm_ee_positions',
    'validate_raise_time',
    'needs_intermediate_for_raise',
    'needs_intermediate_for_reset',
    'needs_high_retract_for_reset',
    'plan_raise_to_workbench',
    'plan_reset_stages',
    'plan_reset_to_work',
]
