"""Transfer inputs and targets for FR3 MoveIt planning."""

# =============================================================================
# 文件：franka/fr3/pick_place/transfer.py
# 作用：把"图像里的起止点"翻译成机械臂要走的 6 个规划位姿（approach/descent/lift/carry/
#       pre_place/place_lift）。新版新增 pre_place：落点上方 pre_mm 的预放置点。
#
# 主要定义：
#   number(args, name, limit=None, default=None) -> float   取并校验参数
#   parameters(action, args) -> dict       grab_to/grab_by 的位移参数（mm 或归一化坐标）
#   image_table_axes(camera, normal)       图像轴 -> 桌面轴
#   destination(observation, scene, handeye, options, *, depth=None) -> np.ndarray   目标位移（米）
#   moveit_targets(observation, pick, scene, handeye, options, *, delta=None, pre_mm=30.)
#       功能：生成 SDK 系目标位姿字典
#       输入：观察结果、抓取候选、桌面场景、手眼、位移参数、可选 delta 与 pre_mm[5,80] mm
#       输出：dict(approach, descent, lift, carry[], pre_place, place_lift)
#
# 上游调用本文件的：pick_place/__init__.py（destination / moveit_targets）。
# 本文件调用的：geometry.py（locate/transform）、planning.py（rigid/rotation）。
# =============================================================================

import math
import numpy as np

from .geometry import locate, transform
from .planning import rigid, rotation


def number(args, name, limit=None, default=None):
    value = args.get(name, default)
    if (type(value) not in (int,float) or not math.isfinite(value)
            or (limit is not None and abs(value)>limit)):
        raise ValueError(f'{name} must be a finite number'+(f' in [-{limit}, {limit}]' if limit is not None else ''))
    return float(value)


def parameters(action, args):
    start = [number(args,k,1) for k in ('start_point_x','start_point_y')]
    angle = number(args,'rotation_deg',180,0)
    if action == 'grab_by':
        delta = [number(args,k) for k in ('delta_x','delta_y')]
        if not any(delta) and not angle:
            raise ValueError('At least one of delta_x, delta_y and rotation_deg must be nonzero')
        return dict(position=start,rotation_deg=angle,displacement_mm=delta)
    return dict(position=start,rotation_deg=angle,
                target_position=[number(args,k,1) for k in ('target_point_x','target_point_y')])


def image_table_axes(camera, normal):
    right = camera[:3,0]-normal*(camera[:3,0]@normal)
    if np.linalg.norm(right)<1e-6:
        raise ValueError('Observation image right is perpendicular to the table')
    right /= np.linalg.norm(right)
    down = np.cross(normal,right)
    if down@camera[:3,1]<0: down=-down
    return np.column_stack((right, down))


def destination(observation, scene, handeye, options, *, depth=None):
    normal = np.asarray(scene['table_normal_base'],dtype=float)
    table = np.asarray(scene['table_point_base_mm'])/1000
    source = np.asarray(scene['centre_base_mm'])/1000
    actual = np.asarray(observation['metadata']['O_T_EE']).reshape(4,4,order='F')
    camera = actual @ transform(handeye['EE_T_camera'],'EE_T_camera')
    if 'displacement_mm' in options:
        delta = image_table_axes(camera, normal) @ np.asarray(options['displacement_mm']) / 1000
    else:
        surface = locate(observation, options['target_position'], handeye, depth=depth)
        ray = np.asarray(surface['base_xyz_mm'])/1000-camera[:3,3]
        denominator = ray@normal
        if denominator>=-1e-6:
            raise ValueError('Placement ray does not point toward the table')
        target = camera[:3,3]+ray*((table-camera[:3,3])@normal/denominator)
        delta = target-(source-normal*((source-table)@normal))
    return delta


def moveit_targets(observation, pick, scene, handeye, options, *, delta=None, pre_mm=30.):
    """Build SDK-frame targets for remote planning without solving local IK."""
    approach, grasp, lift = np.asarray(pick['poses'], dtype=float)
    normal = np.asarray(scene['table_normal_base'], dtype=float)
    if delta is None:
        delta = destination(observation, scene, handeye, options)
    if type(pre_mm) not in (int, float) or not math.isfinite(pre_mm) or not 5 <= pre_mm <= 80:
        raise ValueError('pre_mm must be a finite height in [5, 80] mm')
    initial = grasp[:3, :3]
    final = rotation(-normal, math.radians(options['rotation_deg'])) @ initial
    pad = pick['sdk_to_pad_offset_mm'] / 1000
    grasp_centre = np.asarray(pick.get('placement_reference', grasp[:3, 3])) + pad * initial[:, 2]
    raised = lift[:3, 3] + pad * initial[:, 2] + .05 * normal
    land = grasp_centre + delta - pad * final[:, 2]
    land_pose = rigid(final, land)
    carry = [rigid(initial, raised - pad * initial[:, 2])]
    if options['rotation_deg']:
        carry.append(rigid(final, raised - pad * final[:, 2]))
    carry.extend((rigid(final, raised + delta - pad * final[:, 2]), land_pose))
    pre_place = land_pose.copy()
    pre_place[:3, 3] += normal * (float(pre_mm) / 1000.)
    return dict(approach=approach, descent=grasp, lift=lift, carry=carry,
                pre_place=pre_place, place_lift=rigid(final, land + .15 * normal))
