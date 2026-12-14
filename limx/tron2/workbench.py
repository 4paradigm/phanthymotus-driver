"""Official LimX TRON2 workbench poses and two-stage routing against tron2_dach.urdf."""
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


def needs_intermediate_for_reset(current_q, target_q):
    """Return True when moving directly between current_q and target_q crosses between low/hanging and forward/workbench regions."""
    if max(abs(math.degrees(a - b)) for a, b in zip(current_q[:14], target_q[:14])) <= RESET_AT_TARGET_TOLERANCE_DEG:
        return False
    cur_ee = arm_ee_positions(current_q)
    tgt_ee = arm_ee_positions(target_q)
    for side, offset in (('left', 0), ('right', 7)):
        cur_low = _arm_is_low(current_q, cur_ee, side, offset)
        cur_fwd = _arm_is_forward(current_q, cur_ee, side, offset)
        tgt_low = _arm_is_low(target_q, tgt_ee, side, offset)
        tgt_fwd = _arm_is_forward(target_q, tgt_ee, side, offset)
        if (cur_fwd and tgt_low) or (cur_low and tgt_fwd):
            return True
    return False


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


def plan_reset_stages(reset_data, *, enable_workbench_routing=True):
    """Build a 1-stage or workbench-safe 2-stage MoveJ plan from ResetPose output.

    DACH workbench intermediate routing uses tron2_dach.urdf FK and DACH
    _second_joint; callers must only enable it on an identified DACH
    (upper_limb) configuration.
    """
    current_q = reset_data['current_q']
    target_q = list(reset_data['target_q'])
    routed = enable_workbench_routing and needs_intermediate_for_reset(current_q, target_q)
    stages = []
    if routed:
        inter_q = list(WORKBENCH_INTERMEDIATE_Q)
        delta_1 = max(abs(math.degrees(a - b)) for a, b in zip(current_q, inter_q))
        dur_1 = duration_for_change(delta_1)
        inter_q, dur_1 = validate_movej(inter_q, dur_1)
        stages.append({
            'label': 'workbench_intermediate',
            'target_pose': 'workbench_intermediate',
            'target_q': inter_q,
            'duration': dur_1,
        })
        delta_2 = max(abs(math.degrees(a - b)) for a, b in zip(inter_q, target_q))
        dur_2 = duration_for_change(delta_2)
        target_q, dur_2 = validate_movej(target_q, dur_2)
        stages.append({
            'label': 'home',
            'target_pose': 'natural_home',
            'target_q': target_q,
            'duration': dur_2,
        })
        total_duration = dur_1 + dur_2
    else:
        target_q, dur = validate_movej(target_q, reset_data['duration_seconds'])
        stages.append({
            'label': 'home',
            'target_pose': 'natural_home',
            'target_q': target_q,
            'duration': dur,
        })
        total_duration = dur
    return {
        **reset_data,
        'action': 'reset',
        'duration_seconds': total_duration,
        'target_pose': 'natural_home',
        'routed_via_intermediate': routed,
        'stages_total': len(stages),
        'stages': stages,
    }


__all__ = [
    'DEFAULT_NATURAL_HOME_Q',
    'WORKBENCH_INTERMEDIATE_Q',
    'WORKBENCH_READY_Q',
    'RAISE_TO_WORKBENCH_DEFAULT_TIME',
    'RAISE_TO_WORKBENCH_MIN_TIME',
    'RAISE_TO_WORKBENCH_MAX_TIME',
    'arm_ee_positions',
    'validate_raise_time',
    'needs_intermediate_for_raise',
    'needs_intermediate_for_reset',
    'plan_raise_to_workbench',
    'plan_reset_stages',
]
