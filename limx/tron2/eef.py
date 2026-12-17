"""Direct MCP end-effector (TCP pose + gripper) control for LimX TRON2 DACH.

Combines native MoveP pose reading/segmented execution, gripper opening control,
and physical settling observation inside a single driver actuator card — no
continuous ROS2 control/state topics or separate servo card required.
"""
import asyncio
from collections import deque
import json
import logging
import math
import os
from pathlib import Path
import threading
import time
from uuid import uuid4

from common.control import rotation
from gripper import MAX_OPENING, MAX_OPENING_MM, command as gripper_command, percentage
from vendor import MOVE_P_BOUNDS, MoveError, motion_readiness

FRAME = 'base_Link'
SIDES = ('left', 'right')
TIP_FRAMES = {'left': 'MoveP_left_TCP', 'right': 'MoveP_right_TCP'}
MAX_GAP_M = MAX_OPENING_MM / 1000.0
EEF_ACP_TIMEOUT = 60
ACTION_PREFIX = 'tron2_eef_'

# Segmented MoveP velocity limits (matched to proven 03-RUA servo_eef precision).
MOVE_TIME_S = 0.20
LINEAR_M_S = 0.10
ANGULAR_RAD_S = 0.50
LINEAR_STEP_M = LINEAR_M_S * MOVE_TIME_S        # 0.020 m per 0.20 s segment
ANGULAR_STEP_RAD = ANGULAR_RAD_S * MOVE_TIME_S  # 0.10 rad per 0.20 s segment

# Gentle gripper defaults matching 03-RUA servo_eef (avoids knocking light objects away).
GRIPPER_SPEED = 15
GRIPPER_FORCE = 30

# Precision closed-loop refinement & settling parameters matched to TRON2 repeatability.
# Ensure true physical convergence and stillness before post-move 3-view camera capture.
POSE_POLL_S = 0.08
GRIPPER_POLL_S = 0.10
POSE_TOL_POS_M = 0.010
POSE_TOL_ANG_RAD = 0.05
REFINE_TOL_POS_M = 0.003
REFINE_TOL_ANG_RAD = 0.025
MAX_FINAL_REFINEMENTS = 2
GRIPPER_TOL_M = 0.002
MOVED_POS_M = 0.002
MOVED_ANG_RAD = 0.02
MOVED_GRIPPER_M = 0.002
SETTLED_S = 0.65
SETTLED_POS_EXCURSION_M = 0.0025
SETTLED_ANG_EXCURSION_RAD = 0.03
SETTLED_POS_DRIFT_M = 0.001
SETTLED_ANG_DRIFT_RAD = 0.012
SETTLED_GRIPPER_EXCURSION_M = 0.002
SETTLED_GRIPPER_DRIFT_M = 0.001
TIMEOUT_BOUNDED_POS_M = 0.015
TIMEOUT_BOUNDED_ANG_RAD = 0.10
TIMEOUT_BOUNDED_GRIPPER_M = 0.008
START_GRACE_S = 0.6
SETTLE_TIMEOUT_S = 3.0
GRIPPER_SETTLE_TIMEOUT_S = 5.0
HOLD_TIMEOUT_S = 1.0
CANCEL_WAIT_S = 1.5
MAX_SEGMENT_LOOP_S = 20.0
MAX_STALLED_SEGMENTS = 2
PEER_POSITION_LIMIT_M = 0.025
PEER_ANGLE_LIMIT_RAD = math.radians(10.0)

TRANSLATION_FIELDS = ('dx_m', 'dy_m', 'dz_m')
ROTATION_FIELDS = ('rx_rad', 'ry_rad', 'rz_rad')
DELTA_FIELDS = (*TRANSLATION_FIELDS, *ROTATION_FIELDS, 'opening_delta_m')
POSE_FIELDS = ('x_m', 'y_m', 'z_m', 'qx', 'qy', 'qz', 'qw')
CAPTURE_CAMERA_NAMES = ('head', 'left_wrist', 'right_wrist')
METADATA_FIELDS = {'action', 'instance_id', '_trace_id'}
ALLOWED_FIELDS = METADATA_FIELDS | {'arm', 'capture_cameras', *DELTA_FIELDS, *POSE_FIELDS, 'opening_m', 'opening_mm'}


def finite(value):
    try:
        return type(value) in (int, float) and math.isfinite(value)
    except OverflowError:
        return False


def canonical_pose(pose):
    """Normalize xyzw quaternion to canonical hemisphere sign."""
    q = rotation.normalize(pose[3:])
    sign = next(v for v in reversed(q) if v)
    return [*pose[:3], *(v * math.copysign(1.0, sign) for v in q)]


def translate(start, delta, lower, upper):
    """Clip a translation segment at the first Cartesian box face, preserving direction."""
    raw_goal = [a + d for a, d in zip(start, delta)]
    if all(lo <= v <= hi for v, lo, hi in zip(raw_goal, lower, upper)):
        return raw_goal, False
    if not all(lo <= v <= hi for v, lo, hi in zip(start, lower, upper)):
        raise ValueError('TCP is outside the workspace; the requested target must be inside')
    fraction = 1.0
    for a, d, v, lo, hi in zip(start, delta, raw_goal, lower, upper):
        if v < lo or v > hi:
            fraction = min(fraction, ((lo if v < lo else hi) - a) / d)
    clipped_goal = [min(hi, max(lo, a + d * fraction)) for a, d, lo, hi in zip(start, delta, lower, upper)]
    return clipped_goal, True


def rotate(quaternion, rotvec):
    """Left-multiply xyzw quaternion by Exp(rotvec) about reference-frame axes."""
    angle = math.hypot(*rotvec)
    scale = math.sin(angle / 2.0) / angle if angle else 0.5
    x, y, z = (v * scale for v in rotvec)
    w = math.cos(angle / 2.0)
    a, b, c, d = quaternion
    q = (w * a + x * d + y * c - z * b,
         w * b - x * c + y * d + z * a,
         w * c + x * b - y * a + z * d,
         w * d - x * a - y * b - z * c)
    return list(rotation.normalize(q))


def axes_in_reference(quaternion):
    """Columns of the TCP-to-reference rotation matrix in reference-frame xyz."""
    x, y, z, w = rotation.normalize(quaternion)
    return {
        'x': [round(1.0 - 2.0 * (y * y + z * z), 6),
              round(2.0 * (x * y + w * z), 6),
              round(2.0 * (x * z - w * y), 6)],
        'y': [round(2.0 * (x * y - w * z), 6),
              round(1.0 - 2.0 * (x * x + z * z), 6),
              round(2.0 * (y * z + w * x), 6)],
        'z': [round(2.0 * (x * z + w * y), 6),
              round(2.0 * (y * z - w * x), 6),
              round(1.0 - 2.0 * (x * x + y * y), 6)],
    }


def measured_eef(side, pose):
    q = rotation.normalize(pose[3:])
    tip = TIP_FRAMES[side]
    return {
        'frame': FRAME,
        'eef_frame': tip,
        'reference_label': f'TCP {tip} in {FRAME}',
        'position_m': [round(float(v), 6) for v in pose[:3]],
        'quaternion_xyzw': [round(float(v), 6) for v in q],
        'axes_in_reference': axes_in_reference(q),
    }


def measured_gripper(opening_m):
    return {
        'opening_m': round(float(opening_m), 6),
        'opening_mm': round(float(opening_m) * 1000.0, 2),
    }


def _pose_near(first, second, linear, angular):
    return (math.dist(first[:3], second[:3]) <= linear
            and rotation.angle_between(first[3:], second[3:]) <= angular)


def _mean_measurement(values, is_gripper=False):
    if is_gripper:
        return sum(values) / len(values)
    mean = [sum(axis) / len(values) for axis in zip(*values)]
    q0 = values[0][3:]
    aligned = [q if sum(a * b for a, b in zip(q0, q)) >= 0 else [-v for v in q]
               for q in (row[3:] for row in values)]
    mean[3:] = list(rotation.normalize([sum(axis) for axis in zip(*aligned)]))
    return mean


def _settled(window, duration_s, is_gripper=False):
    """Bound both local excursion and early-vs-late drift across the window."""
    if len(window) < 3 or window[-1][0] - window[0][0] < duration_s:
        return False
    first_t, first = window[0]
    if is_gripper:
        if any(abs(v - first) > SETTLED_GRIPPER_EXCURSION_M for _, v in window):
            return False
    else:
        if any(not _pose_near(v, first, SETTLED_POS_EXCURSION_M, SETTLED_ANG_EXCURSION_RAD) for _, v in window):
            return False
    third = (window[-1][0] - first_t) / 3.0
    early = [v for t, v in window if t <= first_t + third]
    late = [v for t, v in window if t >= window[-1][0] - third]
    if not early or not late:
        return False
    early_mean = _mean_measurement(early, is_gripper=is_gripper)
    late_mean = _mean_measurement(late, is_gripper=is_gripper)
    if is_gripper:
        return abs(early_mean - late_mean) <= SETTLED_GRIPPER_DRIFT_M
    return _pose_near(early_mean, late_mean, SETTLED_POS_DRIFT_M, SETTLED_ANG_DRIFT_RAD)


def _window_bounded(window, is_gripper=False):
    """True when recent samples show bounded jitter rather than active runaway motion."""
    if len(window) < 2:
        return False
    first = window[0][1]
    if is_gripper:
        return all(abs(v - first) <= TIMEOUT_BOUNDED_GRIPPER_M for _, v in window)
    return all(_pose_near(v, first, TIMEOUT_BOUNDED_POS_M, TIMEOUT_BOUNDED_ANG_RAD) for _, v in window)


def _plan_segment(start, goal):
    """Advance from start toward goal by at most one MoveP segment."""
    distance = math.dist(start[:3], goal[:3])
    angle = rotation.angle_between(start[3:], goal[3:])
    if distance <= LINEAR_STEP_M + 1e-9 and angle <= ANGULAR_STEP_RAD + 1e-9:
        return list(goal), True
    portion = min(1.0,
                  LINEAR_STEP_M / distance if distance > 0.0 else 1.0,
                  ANGULAR_STEP_RAD / angle if angle > 0.0 else 1.0)
    if portion >= 1.0:
        return list(goal), True
    xyz = [a + portion * (b - a) for a, b in zip(start[:3], goal[:3])]
    q, _ = rotation.slerp_limit(start[3:], goal[3:], angle * portion)
    return canonical_pose([*xyz, *q]), False


def _check_pose_bounds(side, pose):
    for value, (low, high) in zip(pose[:3], MOVE_P_BOUNDS[side]):
        if not low <= value <= high:
            raise ValueError(f'Target TCP pose is outside the declared limits for the {side} arm')


def _load_workspace_guard():
    path = Path(os.getenv('TRON2_WORKSPACE_GUARD_CONFIG', '/config/tron2/workspace_guard.json'))
    try:
        guards = json.loads(path.read_text(encoding='utf-8'))
        if not isinstance(guards, dict) or not guards or guards.keys() - set(SIDES):
            raise ValueError('expected left and/or right arm')
        for side, cfg in guards.items():
            if not isinstance(cfg, dict) or cfg.keys() - {'table_z_min_m', 'tip_offset_m', 'overhang_boxes'}:
                raise ValueError(f'{side}: invalid guard fields')
            floor, tip = cfg.get('table_z_min_m'), cfg.get('tip_offset_m')
            boxes = cfg.get('overhang_boxes', [])
            if 'table_z_min_m' in cfg or 'tip_offset_m' in cfg or not boxes:
                if not (finite(floor) and -1 <= floor <= .5 and finite(tip) and 0 <= tip <= .12):
                    raise ValueError(f'{side}: check table_z_min_m and tip_offset_m (metres)')
            if not isinstance(boxes, list):
                raise ValueError(f'{side}: expected a list of overhang_boxes')
            for box in boxes:
                if (not isinstance(box, dict) or len(box) != 6
                        or not all(finite(v) and abs(v) <= 2 for v in box.values())
                        or not all(box[a + '_min'] < box[a + '_max'] for a in 'xyz')):
                    raise ValueError(f'{side}: invalid overhang box bounds (metres)')
        return guards
    except FileNotFoundError:
        return {}
    except (ValueError, TypeError, OSError, KeyError, RecursionError) as exc:
        logging.getLogger(__name__).error('MoveP blocked: invalid workspace guard %s: %s', path, exc)
        return None


def _crosses_box(start, end, box):
    """Intersect the whole closed segment with three slabs, including thin overhangs."""
    enter, leave = 0., 1.
    for i, axis in enumerate('xyz'):
        lo, hi = box[axis + '_min'], box[axis + '_max']
        delta = end[i] - start[i]
        if delta == 0:
            if not lo <= start[i] <= hi:
                return False
        else:
            a, b = (lo - start[i]) / delta, (hi - start[i]) / delta
            enter, leave = max(enter, min(a, b)), min(leave, max(a, b))
    return enter <= leave


def _refinement(side, goal, actual, previous, descending):
    """Correct the previous command by measured residual, bounding total bias from goal."""
    # previous - actual = applied bias + (goal - actual); never accumulate unclipped error.
    bias = [max(-.008, min(.008, previous[i] - actual[i])) for i in range(3)]
    if descending:
        bias[2] = max(0., bias[2])
    scale = .010 / max(.010, math.hypot(*bias))
    command = list(goal)
    for i, (lo, hi) in enumerate(MOVE_P_BOUNDS[side]):
        command[i] = max(lo, min(hi, goal[i] + scale * bias[i]))
    if (descending and actual[2] > goal[2] and math.dist(actual[:2], goal[:2]) <= REFINE_TOL_POS_M
            and rotation.angle_between(actual[3:], goal[3:]) <= REFINE_TOL_ANG_RAD):
        return None  # A short descent alone is not a reason to press again.
    return command


def parse_vendor_poses(data):
    """Validate and convert vendor response_get_move_pose (wxyz) to public xyzw."""
    if not isinstance(data, dict) or data.get('result') != 'success':
        raise ValueError('Fresh DACH end poses are required')
    poses = {}
    for side in SIDES:
        xyz = data.get(side + '_position')
        quat = data.get(side + '_quat')
        if (not isinstance(xyz, (list, tuple)) or len(xyz) != 3 or not all(map(finite, xyz))
                or not isinstance(quat, (list, tuple)) or len(quat) != 4 or not all(map(finite, quat))
                or abs(math.hypot(*quat) - 1.0) > 0.001):
            raise ValueError('Invalid native MoveP pose for ' + side)
        # Vendor quaternion order is wxyz; public Motus order is xyzw.
        poses[side] = canonical_pose([*xyz, quat[1], quat[2], quat[3], quat[0]])
    return poses


def parse_vendor_openings(data):
    """Validate and convert vendor response_get_limx_2fclaw_state to metres."""
    if not isinstance(data, dict) or data.get('result') != 'success':
        raise ValueError('Fresh gripper openings are required')
    return {
        side: percentage(data.get(side + '_opening'), side + '_opening') * MAX_GAP_M / MAX_OPENING
        for side in SIDES
    }


def validate_arguments(args):
    """Pure synchronous validation for Adapter.call(); never sends hardware I/O."""
    if not isinstance(args, dict):
        raise ValueError('Parameters must be an object')
    if set(args) - ALLOWED_FIELDS:
        raise ValueError('Unsupported parameters for eef')
    action = args.get('action', 'info')
    if action not in ('info', 'start', 'stop', 'move_by', 'move_to', 'set_gripper', 'cancel'):
        raise ValueError('Unsupported eef action')
    if action in ('info', 'start', 'stop', 'cancel'):
        if set(args) - METADATA_FIELDS:
            raise ValueError(f'{action} does not accept motion parameters')
        return {'action': action}

    arm = args.get('arm')
    if arm not in SIDES:
        raise ValueError('arm must be "left" or "right"')

    if 'capture_cameras' in args and args['capture_cameras'] is not None:
        cap = args['capture_cameras']
        if isinstance(cap, str):
            if cap not in (*CAPTURE_CAMERA_NAMES, 'all', 'none'):
                raise ValueError('capture_cameras string must be head, left_wrist, right_wrist, all, or none')
        elif isinstance(cap, list) and 0 <= len(cap) <= 3:
            if any(not isinstance(c, str) or c not in CAPTURE_CAMERA_NAMES for c in cap) or len(set(cap)) != len(cap):
                raise ValueError('capture_cameras list must contain 0-3 unique names from head, left_wrist, right_wrist')
        else:
            raise ValueError('capture_cameras must be a camera name or list of 0-3 unique camera names')

    if action == 'move_by':
        if any(k in args for k in (*POSE_FIELDS, 'opening_m', 'opening_mm')):
            raise ValueError('move_by accepts relative deltas only, not absolute pose or opening_m/opening_mm')
        provided = [k for k in DELTA_FIELDS if k in args]
        if not provided:
            raise ValueError('Provide at least one finite increment for move_by')
        for key in provided:
            if not finite(args[key]):
                raise ValueError(f'{key} must be a finite number')
        return {'action': action, 'arm': arm, 'status': 'validated', 'motion_sent': False}

    if action == 'set_gripper':
        if any(k in args for k in (*DELTA_FIELDS, *POSE_FIELDS)):
            raise ValueError('set_gripper accepts arm, opening_mm or opening_m, and optional capture_cameras only')
        has_mm = 'opening_mm' in args
        has_m = 'opening_m' in args
        if has_mm == has_m:
            raise ValueError('set_gripper requires exactly one of opening_mm (0~85) or opening_m (0~0.085)')
        if has_mm:
            opening_mm = args['opening_mm']
            if not finite(opening_mm) or not 0.0 <= opening_mm <= float(MAX_OPENING_MM):
                raise ValueError(f'opening_mm must be a finite width in [0, {float(MAX_OPENING_MM)}] mm')
        else:
            opening = args['opening_m']
            if not finite(opening) or not 0.0 <= opening <= MAX_GAP_M:
                raise ValueError(f'opening_m must be a finite width in [0, {MAX_GAP_M}] metres')
        return {'action': action, 'arm': arm, 'status': 'validated', 'motion_sent': False}

    # action == 'move_to'
    if any(k in args for k in (*DELTA_FIELDS, 'opening_mm')):
        raise ValueError('move_to accepts absolute pose/opening_m only, not relative deltas or opening_mm')
    has_any_pose = any(k in args for k in POSE_FIELDS)
    has_opening = 'opening_m' in args
    if not has_any_pose and not has_opening:
        raise ValueError('move_to requires a complete TCP pose (x_m..qw), opening_m, or both')
    if has_any_pose:
        pose = [args.get(k) for k in POSE_FIELDS]
        if not all(map(finite, pose)):
            raise ValueError('A TCP target requires finite x_m, y_m, z_m, qx, qy, qz and qw')
        if not rotation.is_unit(pose[3:]):
            raise ValueError('Expected a unit xyzw quaternion')
        _check_pose_bounds(arm, pose)
    if has_opening:
        opening = args['opening_m']
        if not finite(opening) or not 0.0 <= opening <= MAX_GAP_M:
            raise ValueError(f'opening_m must be a finite width in [0, {MAX_GAP_M}] metres')
    return {'action': action, 'arm': arm, 'status': 'validated', 'motion_sent': False}


def tool(metadata=None):
    metadata = metadata or {}
    fields = {
        'dx_m': {'type': 'number', 'description': '沿基座 X 轴相对平移增量：前为正，后为负（米）'},
        'dy_m': {'type': 'number', 'description': '沿基座 Y 轴相对平移增量：左为正，右为负（米）'},
        'dz_m': {'type': 'number', 'description': '沿基座 Z 轴相对平移增量：上为正，下为负（米）'},
        'rx_rad': {'type': 'number', 'description': '绕基座 X 轴的旋转向量分量（弧度）'},
        'ry_rad': {'type': 'number', 'description': '绕基座 Y 轴的旋转向量分量（弧度）'},
        'rz_rad': {'type': 'number', 'description': '绕基座 Z 轴的旋转向量分量（弧度）'},
        'opening_delta_m': {'type': 'number', 'description': '夹爪相对开合增量：张开为正，闭合为负（米，物理范围 0~0.085）'},
        'x_m': {'type': 'number', 'description': '目标 TCP 在 base_Link 中的 X 坐标（米，范围 0.250~0.732）'},
        'y_m': {'type': 'number', 'description': '目标 TCP 在 base_Link 中的 Y 坐标（米，左臂 -0.213~0.900，右臂 -0.900~0.213）'},
        'z_m': {'type': 'number', 'description': '目标 TCP 在 base_Link 中的 Z 坐标（米，范围 -0.673~0.500）'},
        'qx': {'type': 'number', 'description': '目标姿态单位四元数（xyzw）的 x 分量'},
        'qy': {'type': 'number', 'description': '目标姿态单位四元数（xyzw）的 y 分量'},
        'qz': {'type': 'number', 'description': '目标姿态单位四元数（xyzw）的 z 分量'},
        'qw': {'type': 'number', 'description': '目标姿态单位四元数（xyzw）的 w 分量'},
        'opening_m': {'type': 'number', 'minimum': 0, 'maximum': MAX_GAP_M,
                      'description': '夹爪的目标绝对开口宽度（米，0=闭合，0.085=最大张开）'},
        'opening_mm': {'type': 'number', 'minimum': 0, 'maximum': float(MAX_OPENING_MM),
                       'description': '夹爪的目标绝对开口宽度（毫米，0=闭合，85=最大张开；专用于 set_gripper）'},
        'capture_cameras': {
            'type': 'array',
            'items': {'type': 'string', 'enum': list(CAPTURE_CAMERA_NAMES)},
            'minItems': 0,
            'maxItems': 3,
            'description': '保留兼容字段：ACP 异步完成仅返回 JSON，不会阻塞回图；获取新鲜 RGB 图像请调用 vision_capture。',
        },
    }
    return {
        'name': 'eef',
        'type': 'actuator',
        'multiInstance': False,
        'description': (
            'TRON2 双臂末端执行器（TCP）位姿与夹爪控制。参考系为 base_Link（+X 前、+Y 左、+Z 上），'
            'TCP 为 MoveP_left_TCP / MoveP_right_TCP；位置和夹爪开口以米计（set_gripper 亦支持毫米 0~85 mm），'
            '姿态为 xyzw 单位四元数。内置闭环限速分段 MoveP（0.020 m / 0.10 rad 每 0.20 s，末端自动闭环收敛）、轻柔夹爪控制与稳定检测；'
            'move_by / move_to / set_gripper 立即返回 accepted 与 action_id，并在稳定后通过 ACP 上报完成状态与耗时（elapsed_s）。'
            '完成后如需读取双臂实测 TCP 位姿、朝向轴和夹爪开口请调用 eef(action="info")，如需获取最新 RGB 画面请调用 vision_capture。'
            '视觉伺服推荐每次 move_by 平移不超过 0.10 m、旋转不超过 0.52 rad（30°），并配合 set_gripper 开合夹爪。'
        ),
        'inputSchema': {
            'type': 'object',
            'additionalProperties': False,
            'required': ['action'],
            'properties': {
                'action': {'type': 'string', 'enum': ['info', 'start', 'stop', 'move_by', 'move_to', 'set_gripper', 'cancel']},
                'arm': {'type': 'string', 'enum': ['left', 'right'], 'description': '要控制的机械臂（left 或 right）'},
                **fields,
                **metadata,
            },
            'x-action-params': {
                'info': {
                    'params': [],
                    'required': [],
                    'readOnly': True,
                    'description': '读取左右臂实时 TCP 位姿（含 axes_in_reference）、夹爪开口、工作空间边界与就绪状态。',
                },
                'move_by': {
                    'params': ['arm', *DELTA_FIELDS, 'capture_cameras'],
                    'required': ['arm'],
                    'description': '在所选臂当前实测 TCP 位姿或夹爪开口上叠加相对增量并异步执行；超出边界时沿方向截断。立即返回 accepted/action_id，稳定后通过 ACP 上报完成与耗时（elapsed_s）；实测位姿用 action="info"，拍照用 vision_capture。',
                },
                'move_to': {
                    'params': ['arm', *POSE_FIELDS, 'opening_m', 'capture_cameras'],
                    'required': ['arm'],
                    'description': '设定完整 TCP 绝对位姿（x_m..qw）、绝对夹爪开口（opening_m）或两者并异步执行。立即返回 accepted/action_id，稳定后通过 ACP 上报完成与耗时（elapsed_s）；实测位姿用 action="info"，拍照用 vision_capture。',
                },
                'set_gripper': {
                    'params': ['arm', 'opening_mm', 'opening_m', 'capture_cameras'],
                    'required': ['arm'],
                    'description': '仅异步控制指定手臂的夹爪绝对开口（优先传 opening_mm 0~85，或 opening_m 0~0.085），不触发手臂位姿移动；接触物体停住时保持夹持力。立即返回 accepted/action_id，稳定后通过 ACP 上报完成与耗时（elapsed_s）；实测开口用 action="info"，拍照用 vision_capture。',
                },
                'cancel': {
                    'params': [],
                    'required': [],
                    'description': '立即取消正在进行的 EEF 分段运动并保持当前位置。',
                },
            },
            'x-hooks': {
                'on_interrupt_motion': {'action': 'cancel'},
                'on_interrupt_all': {'action': 'cancel'},
            },
            'x-completion': {
                'actions': ['move_by', 'move_to', 'set_gripper'],
                'timeout': EEF_ACP_TIMEOUT,
            },
            'x-is-dangerous': True,
            'x-resource': ['arm_l', 'arm_r', 'gripper_l', 'gripper_r'],
        },
    }


async def _wait_interruptible(cancel_event, delay_s):
    if delay_s <= 0:
        return
    try:
        await asyncio.wait_for(cancel_event.wait(), delay_s)
    except asyncio.TimeoutError:
        pass


class EefController:
    """Single-card TRON2 EEF controller owning segmented MoveP + gripper execution."""

    def __init__(self, adapter, report=None):
        self.adapter = adapter
        self.reader = adapter.reader
        self.report = report if report is not None else getattr(adapter, 'report_eef_completion', None)
        self.active = None
        self.task = None
        self.closed = False
        self.last = None
        self.workspace_guard = _load_workspace_guard()
        self._cancel_event = None
        self._done_event = None
        self._runtime_lock = threading.Lock()
        self._runtime_state = {
            'motion_active': False,
            'phase': 'idle',
            'arm': None,
            'action': None,
            'action_id': None,
            'target_poses': {},
            'target_openings': {},
            'updated_at': 0.0,
        }

    def _set_runtime(self, *, motion_active, phase, arm=None, action=None, action_id=None,
                     target_poses=None, target_openings=None):
        with self._runtime_lock:
            self._runtime_state = {
                'motion_active': bool(motion_active),
                'phase': str(phase),
                'arm': arm,
                'action': action,
                'action_id': action_id,
                'target_poses': {k: list(v) for k, v in (target_poses or {}).items()},
                'target_openings': {k: float(v) for k, v in (target_openings or {}).items()},
                'updated_at': time.monotonic(),
            }

    def runtime_snapshot(self):
        """Thread-safe snapshot for action_states (15 Hz daemon publisher)."""
        with self._runtime_lock:
            snap = dict(self._runtime_state)
            snap['target_poses'] = {k: list(v) for k, v in snap['target_poses'].items()}
            snap['target_openings'] = dict(snap['target_openings'])
            return snap

    def _workspace_dict(self):
        return {side: [[lo, hi] for lo, hi in MOVE_P_BOUNDS[side]] for side in SIDES}

    def _guard_path(self, side, start, end):
        if self.workspace_guard is None:
            raise MoveError('Invalid workspace guard; correct the configuration and restart before MoveP',
                            False, 'workspace_guard')
        cfg = self.workspace_guard.get(side, {})
        if 'table_z_min_m' in cfg:
            # Full tip extension is conservative at any interpolated wrist rotation.
            floor = cfg['table_z_min_m'] + cfg['tip_offset_m']
            if min(start[2], end[2]) < floor:
                raise MoveError(f'{side} table guard: keep TCP z >= {floor:.4f} m including tip clearance; '
                                'check the measured pose and raise the target', False, 'workspace_guard')
        for i, box in enumerate(cfg.get('overhang_boxes', [])):
            if _crosses_box(start, end, box):
                raise MoveError(f'{side} path intersects overhang_boxes[{i}]; choose a clear waypoint',
                                False, 'workspace_guard')

    def summary(self):
        return {
            'state': 'running' if self.active else ('offline' if not self.reader.connected else 'ready'),
            'active': dict(self.active) if self.active else None,
            'last': self.last,
        }

    def _check_ready(self, *, check_peers=True, allow_self_servo=None):
        if self.closed:
            raise MoveError('EEF controller is closed; no motion sent', False)
        if Path(os.environ.get('TRON2_MOTION_MAINTENANCE_FILE',
                               '/config/tron2/motion-maintenance.json')).exists():
            raise MoveError('Driver正在维护，暂停 EEF 运动', False, 'maintenance')
        if self.reader.configuration.get('mode') != 'upper_limb':
            raise MoveError('EEF 控制仅支持 DACH 上肢构型', False, 'unsupported_mode')
        status = self.reader.sample('robot_status')
        data = status.get('data') or {}
        if not status['available']:
            raise MoveError('Robot status is stale; no EEF motion sent', False, 'status_stale')
        if data.get('motor') != 'OK':
            raise MoveError('Robot motors are not OK; no EEF motion sent', False, 'motor_not_ok')
        readiness = motion_readiness(data)
        if not readiness['ready']:
            raise MoveError(readiness['reason'] + '; no EEF motion sent', False, 'vendor_not_ready')
        if check_peers:
            for owner in getattr(self.adapter, 'grippers', {}).values():
                if owner.closed or owner.active or owner.recovering or owner.pose_step or owner.waiting:
                    raise MoveError('夹爪动作正在占用控制权，未发送 EEF 运动', False, 'peer_busy')
            if getattr(self.adapter, 'motion', None) and (self.adapter.motion.closed or self.adapter.motion.active):
                raise MoveError('双臂动作正在占用控制权，未发送 EEF 运动', False, 'peer_busy')
            if getattr(self.adapter, 'head', None) and (self.adapter.head.closed or self.adapter.head.active):
                raise MoveError('头部动作正在占用控制权，未发送 EEF 运动', False, 'peer_busy')
            follow = getattr(self.adapter, 'follow_runtime', None)
            if follow is not None and follow.info().get('state') not in ('idle', 'paused', 'stopped', 'settled'):
                raise MoveError('人物头部跟随正在运行，未发送 EEF 运动', False, 'peer_busy')
        if (self.reader.move_pending or self.reader.head_pending
                or (self.reader._pose_servo is not None and self.reader._pose_servo is not allow_self_servo)):
            raise MoveError('另一条厂家运动通道正在占用，未发送 EEF 运动', False, 'transport_busy')

    async def _read_poses(self):
        return parse_vendor_poses(await self.reader.read_move_pose())

    async def _read_openings(self):
        return parse_vendor_openings(await self.reader.read_gripper())

    async def read_info(self):
        status = self.reader.sample('robot_status')
        readiness = motion_readiness(status['data'] or {}) if status.get('available') else {
            'ready': False, 'reason': 'Robot status unavailable'}
        base = {
            'state': 'running' if self.active else ('ready' if self.reader.connected else 'offline'),
            'read_only': True,
            'motion_sent': False,
            'frame': FRAME,
            'tip_frames': dict(TIP_FRAMES),
            'workspace_m': self._workspace_dict(),
            'opening_range_m': [0.0, MAX_GAP_M],
            'opening_range_mm': [0.0, float(MAX_OPENING_MM)],
            'motion_readiness': readiness,
            'active': dict(self.active) if self.active else None,
            'last': self.last,
        }
        if not self.reader.connected or self.reader.configuration.get('mode') != 'upper_limb':
            return {**base, 'available': False, 'arms': None,
                    'reason': 'Robot offline or not in upper_limb DACH configuration'}
        try:
            with self.reader.pose_feedback():
                poses = await self._read_poses()
                openings = await self._read_openings()
        except (ValueError, OSError, asyncio.TimeoutError) as exc:
            return {**base, 'available': False, 'arms': None, 'reason': str(exc)[:240]}
        arms = {
            side: {
                'eef': measured_eef(side, poses[side]),
                'gripper': measured_gripper(openings[side]),
            }
            for side in SIDES
        }
        return {**base, 'available': True, 'arms': arms}

    async def cancel(self):
        cancel_event = self._cancel_event
        done_event = self._done_event
        active = self.active
        task = self.task
        if active is not None and active.get('state') == 'blocked_requires_operator_check':
            return {
                'state': 'blocked_requires_operator_check',
                'cancelled': False,
                'action_id': active.get('action_id'),
                'motion_sent': False,
                'message': 'EEF 运动状态未确认（blocked_requires_operator_check），请人工确认安全状态',
                'last': self.last,
            }
        if cancel_event is None or active is None:
            return {
                'state': active.get('state', 'running') if active is not None else (
                    'ready' if self.reader.connected else 'offline'),
                'cancelled': False,
                'motion_sent': False,
                'message': '当前没有正在执行的 EEF 运动',
                'last': self.last,
            }
        cancel_event.set()
        if done_event is not None:
            try:
                await asyncio.wait_for(done_event.wait(), CANCEL_WAIT_S)
            except asyncio.TimeoutError:
                pass
        if task is not None and task.done():
            await asyncio.gather(task, return_exceptions=True)
        return {
            'state': 'running' if self.active else ('ready' if self.reader.connected else 'offline'),
            'cancelled': True,
            'action_id': active.get('action_id'),
            'motion_sent': False,
            'message': '已请求取消当前 EEF 运动',
            'last': self.last,
        }

    async def close(self):
        self.closed = True
        await self.cancel()
        if self.task is not None and not self.task.done():
            self.task.cancel()
            await asyncio.gather(self.task, return_exceptions=True)
        self._set_runtime(motion_active=False, phase='idle')

    async def call(self, args):
        validate_arguments(args)
        action = args.get('action', 'info')
        if action == 'info':
            return await self.read_info()
        if action == 'start':
            return {
                'state': 'ready',
                'motion_sent': False,
                'lifecycle_only': True,
                'frame': FRAME,
                'tip_frames': dict(TIP_FRAMES),
            }
        if action == 'stop':
            cancelled_info = await self.cancel()
            return {
                'state': 'idle',
                'motion_sent': False,
                'lifecycle_only': True,
                'cancelled': cancelled_info['cancelled'],
            }
        if action == 'cancel':
            return await self.cancel()
        return await self._start_move(action, args)

    async def _send_segment_with_retry(self, left, right, token, cancel_event):
        if cancel_event.is_set():
            raise asyncio.CancelledError()
        try:
            await self.reader.send_move_p(left, right, MOVE_TIME_S, token)
            return
        except MoveError as exc:
            if exc.code != 'movep_remote_rejected':
                raise
        # One bounded cooldown retry on transient TRON2 fail_remote during continuation.
        await _wait_interruptible(cancel_event, MOVE_TIME_S)
        if cancel_event.is_set():
            raise asyncio.CancelledError()
        if self.workspace_guard:
            poses = await self._read_poses()
            self._guard_path('left', poses['left'], left)
            self._guard_path('right', poses['right'], right)
            if cancel_event.is_set():
                raise asyncio.CancelledError()
        self._check_ready(check_peers=False, allow_self_servo=token)
        await self.reader.send_move_p(left, right, MOVE_TIME_S, token)

    async def _wait_pose_settled(self, arm, peer, start_arm, goal_pose, held_peer,
                                 initial_moved, cancel_event):
        window = deque()
        started = time.monotonic()
        timeout_s = HOLD_TIMEOUT_S if cancel_event.is_set() else SETTLE_TIMEOUT_S
        deadline = started + timeout_s
        moved = initial_moved
        reached = False
        hold_sent = False
        peer_drift_count = 0
        latest_arm = start_arm
        latest_peer = held_peer

        while True:
            poses = await self._read_poses()
            now = time.monotonic()
            latest_arm, latest_peer = poses[arm], poses[peer]
            if not _pose_near(latest_peer, held_peer, PEER_POSITION_LIMIT_M, PEER_ANGLE_LIMIT_RAD):
                peer_drift_count += 1
                if peer_drift_count >= 2:
                    dist_mm = math.dist(latest_peer[:3], held_peer[:3]) * 1000.0
                    ang_deg = math.degrees(rotation.angle_between(latest_peer[3:], held_peer[3:]))
                    return {
                        'pose': latest_arm, 'moved': moved, 'reached': reached,
                        'peer_drifted': f'Unselected {peer} TCP moved {dist_mm:.1f} mm, {ang_deg:.1f} deg from hold',
                        'outcome_unknown': False, 'hold_sent': hold_sent,
                    }
            else:
                peer_drift_count = 0

            moved |= not _pose_near(latest_arm, start_arm, MOVED_POS_M, MOVED_ANG_RAD)
            reached = _pose_near(latest_arm, goal_pose, POSE_TOL_POS_M, POSE_TOL_ANG_RAD)
            window.append((now, latest_arm))
            while len(window) > 1 and window[1][0] <= now - SETTLED_S:
                window.popleft()

            elapsed = now - started
            if cancel_event.is_set():
                deadline = min(deadline, now + HOLD_TIMEOUT_S)
            if ((moved or reached or cancel_event.is_set() or hold_sent or elapsed >= START_GRACE_S)
                    and _settled(window, SETTLED_S, is_gripper=False)):
                return {
                    'pose': latest_arm, 'moved': moved, 'reached': reached,
                    'peer_drifted': None, 'outcome_unknown': False, 'hold_sent': hold_sent,
                }

            if now >= deadline:
                if not cancel_event.is_set() and _window_bounded(window, is_gripper=False):
                    return {
                        'pose': latest_arm, 'moved': moved, 'reached': reached,
                        'peer_drifted': None, 'outcome_unknown': False,
                        'hold_sent': hold_sent,
                    }
                if cancel_event.is_set() or hold_sent:
                    return {
                        'pose': latest_arm, 'moved': moved, 'reached': reached,
                        'peer_drifted': None, 'outcome_unknown': True,
                        'hold_sent': hold_sent,
                    }
                # Send one measured hold if arm is still actively drifting past settle timeout.
                try:
                    self._check_ready(check_peers=False)
                    for side in SIDES:
                        self._guard_path(side, poses[side], poses[side])
                    with self.reader.pose_servo({'motion_tool': 'eef'}) as token:
                        await self.reader.send_move_p(poses['left'], poses['right'], MOVE_TIME_S, token)
                    hold_sent = True
                    deadline = time.monotonic() + HOLD_TIMEOUT_S
                    window.clear()
                except (ValueError, MoveError, OSError, asyncio.TimeoutError):
                    return {
                        'pose': latest_arm, 'moved': moved, 'reached': reached,
                        'peer_drifted': None, 'outcome_unknown': True, 'hold_sent': hold_sent,
                    }

            await asyncio.sleep(POSE_POLL_S)

    async def _wait_gripper_settled(self, arm, start_opening, goal_opening, cancel_event):
        window = deque()
        started = time.monotonic()
        deadline = started + GRIPPER_SETTLE_TIMEOUT_S
        moved = False
        reached = False
        latest = start_opening

        while True:
            openings = await self._read_openings()
            now = time.monotonic()
            latest = openings[arm]
            moved |= abs(latest - start_opening) > MOVED_GRIPPER_M
            reached = abs(latest - goal_opening) <= GRIPPER_TOL_M
            window.append((now, latest))
            while len(window) > 1 and window[1][0] <= now - SETTLED_S:
                window.popleft()

            elapsed = now - started
            if cancel_event.is_set():
                deadline = min(deadline, now + HOLD_TIMEOUT_S)
            if ((moved or reached or cancel_event.is_set() or elapsed >= START_GRACE_S)
                    and _settled(window, SETTLED_S, is_gripper=True)):
                return {'opening': latest, 'moved': moved, 'reached': reached, 'outcome_unknown': False}
            if now >= deadline:
                if cancel_event.is_set():
                    return {'opening': latest, 'moved': moved, 'reached': reached, 'outcome_unknown': True}
                bounded = _window_bounded(window, is_gripper=True)
                return {
                    'opening': latest, 'moved': moved, 'reached': reached,
                    'outcome_unknown': not bounded,
                }
            if cancel_event.is_set():
                await asyncio.sleep(GRIPPER_POLL_S)
            else:
                await _wait_interruptible(cancel_event, GRIPPER_POLL_S)

    async def _start_move(self, action, args):
        if self.active is not None:
            raise MoveError('EEF 正在执行其他运动，请等待完成或先 cancel', False, 'eef_busy')
        self._check_ready(check_peers=True)

        arm = args['arm']
        action_id = ACTION_PREFIX + uuid4().hex
        cancel_event = asyncio.Event()
        done_event = asyncio.Event()
        job = {
            'action_id': action_id,
            'action': action,
            'arm': arm,
            'state': 'moving',
            'arrival_verified': False,
        }
        self._cancel_event = cancel_event
        self._done_event = done_event
        self.active = job
        self._set_runtime(motion_active=True, phase='moving', arm=arm, action=action, action_id=action_id)
        self.task = asyncio.create_task(self._run_move(job, action, dict(args), cancel_event, done_event))
        return {
            'status': 'accepted',
            'action_id': action_id,
            'action': action,
            'arm': arm,
            'state': 'moving',
            'frame': FRAME,
            'motion_sent': False,
            'arrival_verified': False,
            'completion_protocol': 'acp',
        }

    async def _run_move(self, job, action, args, cancel_event, done_event):
        arm = args['arm']
        peer = 'right' if arm == 'left' else 'left'
        action_id = job['action_id']
        started_wall = time.monotonic()

        motion_sent = False
        segments_sent = 0
        cancelled = False
        peer_drifted = None
        outcome_unknown = False
        pose_error = None
        gripper_error = None
        pose_moved = False
        pose_reached = True
        gripper_moved = False
        gripper_reached = True
        clipped = False
        gripper_clipped = False
        goal_pose = None
        goal_opening = None
        start_arm = None
        held_peer = None
        start_openings = None
        final_pose = None
        final_opening = None
        target_poses = {}
        target_openings = {}
        acp_status = 'error'
        detail_status = 'error'
        result = None

        try:
            with self.reader.pose_feedback():
                start_poses = await self._read_poses()
                start_openings = await self._read_openings()

                start_arm = start_poses[arm]
                held_peer = start_poses[peer]
                start_opening = start_openings[arm]
                final_pose = start_arm
                final_opening = start_opening

                if action == 'move_by':
                    translation = [args.get(k, 0.0) for k in TRANSLATION_FIELDS]
                    rotvec = [args.get(k, 0.0) for k in ROTATION_FIELDS]
                    if any(translation) or any(rotvec):
                        lower, upper = zip(*MOVE_P_BOUNDS[arm])
                        if any(translation):
                            goal_xyz, clipped = translate(start_arm[:3], translation, lower, upper)
                        else:
                            goal_xyz = list(start_arm[:3])
                        goal_q = rotate(start_arm[3:], rotvec) if any(rotvec) else list(start_arm[3:])
                        goal_pose = canonical_pose([*goal_xyz, *goal_q])
                    if 'opening_delta_m' in args:
                        raw_opening = start_opening + args['opening_delta_m']
                        goal_opening = min(MAX_GAP_M, max(0.0, raw_opening))
                        gripper_clipped = abs(goal_opening - raw_opening) > 1e-9
                elif action == 'set_gripper':
                    if 'opening_mm' in args:
                        goal_opening = float(args['opening_mm']) / 1000.0
                    else:
                        goal_opening = float(args['opening_m'])
                else:
                    if 'x_m' in args:
                        goal_pose = canonical_pose([args[k] for k in POSE_FIELDS])
                    if 'opening_m' in args:
                        goal_opening = float(args['opening_m'])

                if goal_opening is not None:
                    target_openings[arm] = max(0.0, min(1.0, goal_opening / MAX_GAP_M))

                # ── Phase A: Segmented MoveP + Pose Settling ────────────────
                if goal_pose is not None:
                    self._guard_path(arm, start_arm, goal_pose)
                    goal_left, goal_right = ((goal_pose, held_peer) if arm == 'left'
                                             else (held_peer, goal_pose))
                    target_poses = {'left': list(goal_left), 'right': list(goal_right)}
                    initial_dist = math.dist(start_arm[:3], goal_pose[:3])
                    initial_angle = rotation.angle_between(start_arm[3:], goal_pose[3:])
                    if initial_dist > 1e-6 or initial_angle > 1e-6:
                        _check_pose_bounds(peer, held_peer)
                        self._guard_path(peer, held_peer, held_peer)
                        command_goal = goal_pose
                        descending = goal_pose[2] < start_arm[2] - .002 or args.get('dz_m', 0.) < -.002
                        pose_reached = False
                        expected_segs = max(1, math.ceil(max(
                            initial_dist / LINEAR_STEP_M, initial_angle / ANGULAR_STEP_RAD)))
                        max_segs = max(expected_segs * 3 + 4, 8)
                        seg_deadline = time.monotonic() + min(
                            MAX_SEGMENT_LOOP_S, max(4.0, expected_segs * MOVE_TIME_S * 2.5 + 2.0))
                        best_dist = initial_dist
                        best_angle = initial_angle
                        stalled_segs = 0
                        peer_drift_count = 0
                        final_refinements = 0
                        cur_poses = start_poses

                        with self.reader.pose_servo({'motion_tool': 'eef'}) as token:
                            while segments_sent < max_segs and time.monotonic() < seg_deadline:
                                if cancel_event.is_set():
                                    cancelled = True
                                    break
                                if segments_sent > 0 and final_refinements == 0:
                                    try:
                                        cur_poses = await self._read_poses()
                                    except (ValueError, MoveError, OSError, asyncio.TimeoutError) as exc:
                                        pose_error = str(exc)
                                        outcome_unknown = True
                                        break
                                cur_arm, cur_peer = cur_poses[arm], cur_poses[peer]
                                final_pose = cur_arm

                                if not _pose_near(cur_peer, held_peer, PEER_POSITION_LIMIT_M, PEER_ANGLE_LIMIT_RAD):
                                    peer_drift_count += 1
                                    if peer_drift_count >= 2:
                                        dist_mm = math.dist(cur_peer[:3], held_peer[:3]) * 1000.0
                                        ang_deg = math.degrees(rotation.angle_between(cur_peer[3:], held_peer[3:]))
                                        peer_drifted = (f'Unselected {peer} TCP moved {dist_mm:.1f} mm, '
                                                        f'{ang_deg:.1f} deg from hold')
                                        break
                                else:
                                    peer_drift_count = 0

                                pose_moved |= not _pose_near(cur_arm, start_arm, MOVED_POS_M, MOVED_ANG_RAD)
                                rem_dist = math.dist(cur_arm[:3], goal_pose[:3])
                                rem_angle = rotation.angle_between(cur_arm[3:], goal_pose[3:])
                                if segments_sent > 0:
                                    if rem_dist >= best_dist - 0.001 and rem_angle >= best_angle - 0.01:
                                        stalled_segs += 1
                                        if stalled_segs >= MAX_STALLED_SEGMENTS:
                                            break
                                    else:
                                        best_dist = min(best_dist, rem_dist)
                                        best_angle = min(best_angle, rem_angle)
                                        stalled_segs = 0

                                step_pose, is_final = _plan_segment(cur_arm, command_goal)
                                left_cmd, right_cmd = ((step_pose, held_peer) if arm == 'left'
                                                       else (held_peer, step_pose))
                                if cancel_event.is_set():
                                    cancelled = True
                                    break
                                self._set_runtime(
                                    motion_active=True, phase='moving', arm=arm,
                                    action=action, action_id=action_id,
                                    target_poses={'left': left_cmd, 'right': right_cmd},
                                    target_openings=target_openings,
                                )
                                try:
                                    self._check_ready(check_peers=False, allow_self_servo=token)
                                    if descending and step_pose[2] < goal_pose[2]:
                                        raise MoveError('TCP below requested descent; verify the measured pose',
                                                        False, 'descent_guard')
                                    self._guard_path(arm, cur_arm, command_goal)
                                    self._guard_path(peer, cur_peer, held_peer)
                                    await self._send_segment_with_retry(left_cmd, right_cmd, token, cancel_event)
                                except asyncio.CancelledError:
                                    cancelled = True
                                    break
                                except MoveError as exc:
                                    pose_error = str(exc)
                                    outcome_unknown = (exc.motion_sent is None or exc.code == 'outcome_unknown')
                                    if exc.motion_sent is not False:
                                        motion_sent = True
                                    break

                                segments_sent += 1
                                motion_sent = True
                                await _wait_interruptible(cancel_event, MOVE_TIME_S)
                                if cancel_event.is_set():
                                    cancelled = True
                                    break
                                if is_final or final_refinements:
                                    if final_refinements >= MAX_FINAL_REFINEMENTS:
                                        break
                                    try:
                                        post_poses = await self._read_poses()
                                    except (ValueError, MoveError, OSError, asyncio.TimeoutError):
                                        break
                                    post_arm = post_poses[arm]
                                    final_pose = post_arm
                                    if _pose_near(post_arm, goal_pose, REFINE_TOL_POS_M, REFINE_TOL_ANG_RAD):
                                        break
                                    command_goal = _refinement(arm, goal_pose, post_arm, step_pose, descending)
                                    if command_goal is None:
                                        break
                                    final_refinements += 1
                                    cur_poses = post_poses
                                    continue

                        if segments_sent > 0 and not peer_drifted and not outcome_unknown and not pose_error:
                            self._set_runtime(
                                motion_active=False, phase='settling', arm=arm,
                                action=action, action_id=action_id,
                                target_poses=target_poses, target_openings=target_openings,
                            )
                            try:
                                settled_info = await self._wait_pose_settled(
                                    arm, peer, start_arm, goal_pose, held_peer, pose_moved, cancel_event)
                                final_pose = settled_info['pose']
                                pose_moved = settled_info['moved']
                                pose_reached = settled_info['reached']
                                peer_drifted = settled_info['peer_drifted']
                                outcome_unknown = settled_info['outcome_unknown']
                                if cancel_event.is_set():
                                    cancelled = True
                            except (ValueError, MoveError, OSError, asyncio.TimeoutError) as exc:
                                pose_error = str(exc)
                                outcome_unknown = True
                        elif segments_sent > 0 and not outcome_unknown:
                            try:
                                latest = await self._read_poses()
                                final_pose = latest[arm]
                                pose_moved |= not _pose_near(final_pose, start_arm, MOVED_POS_M, MOVED_ANG_RAD)
                                pose_reached = _pose_near(final_pose, goal_pose, POSE_TOL_POS_M, POSE_TOL_ANG_RAD)
                            except (ValueError, MoveError, OSError, asyncio.TimeoutError):
                                pass

                # ── Phase B: Gripper Command + Settling ─────────────────────
                if (goal_opening is not None and not cancelled and not peer_drifted
                        and not outcome_unknown and not pose_error):
                    if goal_pose is not None and segments_sent > 0:
                        try:
                            start_openings = await self._read_openings()
                            start_opening = start_openings[arm]
                            final_opening = start_opening
                        except (ValueError, MoveError, OSError, asyncio.TimeoutError):
                            pass
                    if cancel_event.is_set():
                        cancelled = True
                    elif abs(goal_opening - start_opening) > 1e-6:
                        gripper_reached = False
                        cmd = gripper_command(
                            'open',
                            {'opening_mm': goal_opening * 1000.0, 'speed': GRIPPER_SPEED, 'force': GRIPPER_FORCE},
                            arm,
                        )
                        self._set_runtime(
                            motion_active=True, phase='moving', arm=arm,
                            action=action, action_id=action_id,
                            target_poses=target_poses, target_openings=target_openings,
                        )
                        try:
                            if cancel_event.is_set():
                                cancelled = True
                            else:
                                self._check_ready(check_peers=False)
                                await self.reader.send_gripper(cmd)
                                motion_sent = True
                        except MoveError as exc:
                            gripper_error = str(exc)
                            outcome_unknown = (exc.motion_sent is None or exc.code == 'outcome_unknown')
                            if exc.motion_sent is not False:
                                motion_sent = True
                        if not gripper_error and not cancelled:
                            self._set_runtime(
                                motion_active=False, phase='settling', arm=arm,
                                action=action, action_id=action_id,
                                target_poses=target_poses, target_openings=target_openings,
                            )
                            try:
                                g_info = await self._wait_gripper_settled(
                                    arm, start_opening, goal_opening, cancel_event)
                                final_opening = g_info['opening']
                                gripper_moved = g_info['moved']
                                gripper_reached = g_info['reached']
                                outcome_unknown = g_info['outcome_unknown']
                                if cancel_event.is_set():
                                    cancelled = True
                            except (ValueError, MoveError, OSError, asyncio.TimeoutError) as exc:
                                gripper_error = str(exc)
                                outcome_unknown = True

                # ── Phase C: Build Structured Result ────────────────────────
                if cancel_event.is_set():
                    cancelled = True
                target_reached = ((pose_reached if goal_pose is not None else True)
                                  and (gripper_reached if goal_opening is not None else True))
                displacement_observed = pose_moved or gripper_moved
                error_text = peer_drifted or pose_error or gripper_error

                if peer_drifted:
                    detail_status = 'error'
                elif outcome_unknown:
                    detail_status = 'outcome_unknown'
                elif cancelled:
                    detail_status = 'cancelled'
                elif error_text:
                    detail_status = 'partial' if displacement_observed else 'rejected'
                elif target_reached or displacement_observed or not motion_sent:
                    detail_status = 'completed'
                else:
                    detail_status = 'no_motion_observed'

                acp_status = ('completed' if detail_status == 'completed'
                              else 'cancelled' if detail_status == 'cancelled'
                              else 'error')
                arrival_verified = (acp_status == 'completed')

                target_info = {}
                if goal_pose is not None:
                    target_info['eef'] = measured_eef(arm, goal_pose)
                if goal_opening is not None:
                    target_info['gripper'] = measured_gripper(goal_opening)

                result = {
                    'action_id': action_id,
                    'status': acp_status,
                    'detail_status': detail_status,
                    'action': action,
                    'arm': arm,
                    'frame': FRAME,
                    'completion_protocol': 'acp',
                    'motion_sent': motion_sent,
                    'arrival_verified': arrival_verified,
                    'target_reached': target_reached,
                    'displacement_observed': displacement_observed,
                    'clipped': clipped or gripper_clipped,
                    'segments_sent': segments_sent,
                    'elapsed_s': round(time.monotonic() - started_wall, 3),
                    'actual': {
                        'eef': measured_eef(arm, final_pose),
                        'gripper': measured_gripper(final_opening),
                    },
                    'arms': {
                        arm: {
                            'eef': measured_eef(arm, final_pose),
                            'gripper': measured_gripper(final_opening),
                        },
                        peer: {
                            'eef': measured_eef(peer, held_peer),
                            'gripper': measured_gripper(start_openings[peer]),
                        },
                    },
                    'target': target_info,
                }
                if goal_pose is not None:
                    result['measured_translation_m'] = [
                        round(end - begin, 6) for end, begin in zip(final_pose[:3], start_arm[:3])]
                    result['position_error_m'] = round(math.dist(final_pose[:3], goal_pose[:3]), 6)
                    result['angle_error_rad'] = round(rotation.angle_between(final_pose[3:], goal_pose[3:]), 6)
                if goal_opening is not None:
                    result['requested_opening_m'] = round(goal_opening, 6)
                    result['requested_opening_mm'] = round(goal_opening * 1000.0, 2)
                    result['opening_error_m'] = round(final_opening - goal_opening, 6)
                    result['opening_error_mm'] = round((final_opening - goal_opening) * 1000.0, 2)

                if error_text:
                    result['reason'] = error_text
                elif cancelled:
                    result['reason'] = 'Cancelled during EEF execution'
                elif outcome_unknown:
                    result['reason'] = 'Motion did not settle within timeout; physical state unconfirmed'
                elif not target_reached:
                    result['reason'] = ('Command executed with residual offset from target; proceed from measured state'
                                        if displacement_observed
                                        else 'No requested motion observed in advancing EEF feedback')

                if acp_status == 'error':
                    result['error'] = result.get('reason') or detail_status

                cap_arg = args.get('capture_cameras')
                if cap_arg not in (None, [], 'none'):
                    result['capture_cameras_note'] = (
                        'ACP completion is JSON-only; call vision_capture for fresh RGB photos'
                    )
        except asyncio.CancelledError:
            acp_status = 'cancelled'
            detail_status = 'cancelled'
            result = {
                'action_id': action_id,
                'status': 'cancelled',
                'detail_status': 'cancelled',
                'action': action,
                'arm': arm,
                'frame': FRAME,
                'completion_protocol': 'acp',
                'motion_sent': motion_sent,
                'arrival_verified': False,
                'segments_sent': segments_sent,
                'elapsed_s': round(time.monotonic() - started_wall, 3),
                'reason': 'Driver stopping; EEF task cancelled',
            }
        except (MoveError, ValueError, OSError, asyncio.TimeoutError) as exc:
            acp_status = 'error'
            detail_status = 'error'
            result = {
                'action_id': action_id,
                'status': 'error',
                'detail_status': 'error',
                'action': action,
                'arm': arm,
                'frame': FRAME,
                'completion_protocol': 'acp',
                'motion_sent': motion_sent,
                'arrival_verified': False,
                'segments_sent': segments_sent,
                'elapsed_s': round(time.monotonic() - started_wall, 3),
                'reason': str(exc),
                'error': str(exc),
            }
            if getattr(exc, 'code', None):
                result['error_code'] = exc.code
        finally:
            if result is None:
                result = {
                    'action_id': action_id,
                    'status': 'error',
                    'detail_status': 'error',
                    'action': action,
                    'arm': arm,
                    'frame': FRAME,
                    'completion_protocol': 'acp',
                    'motion_sent': motion_sent,
                    'arrival_verified': False,
                    'segments_sent': segments_sent,
                    'elapsed_s': round(time.monotonic() - started_wall, 3),
                    'error': 'Unexpected EEF termination',
                }
            job['state'] = 'reporting'
            job['arrival_verified'] = bool(result.get('arrival_verified', False))
            self._set_runtime(motion_active=False, phase='idle')
            delivered = False
            if self.report is not None:
                try:
                    delivered = bool(await self.report(action_id, acp_status, result))
                except Exception:
                    delivered = False
            last = {
                'action_id': action_id,
                'action': action,
                'arm': arm,
                'status': acp_status,
                'detail_status': detail_status,
                'callback_delivered': delivered,
                'motion_sent': result.get('motion_sent', motion_sent),
                'arrival_verified': result.get('arrival_verified', False),
                'target_reached': result.get('target_reached', False),
                'clipped': result.get('clipped', clipped or gripper_clipped),
                'diagnostic': result.get('reason') or result.get('error'),
                'segments_sent': result.get('segments_sent', segments_sent),
                'elapsed_s': result.get('elapsed_s', 0.0),
            }
            if 'actual' in result:
                last['actual'] = result['actual']
            if 'reason' in result:
                last['reason'] = result['reason']
            self.last = last
            if self.active is job:
                if detail_status == 'outcome_unknown':
                    # Retain blocked motion ownership on outcome_unknown (matching ArmCompletion safety).
                    job['state'] = 'blocked_requires_operator_check'
                else:
                    self.active = None
            self._cancel_event = None
            done_event.set()
