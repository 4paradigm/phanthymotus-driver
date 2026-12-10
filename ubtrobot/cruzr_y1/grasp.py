"""Dual-arm passive-clamp grasping card for UBTECH Cruzr Y1.

Plan 1 backend (`factory_primitives_v1`) runs strictly on the external Jetson
with zero modifications to the robot's motion board:
  - Reads calibrated 50 Hz left/right clamp poses and estimated wrist wrenches
    from the existing motion-board rosbridge (`factory_ros.py`).
  - Optionally deprojects a head RGB-D depth pixel into the torso frame using
    the unit's calibrated `head_camera -> torso` extrinsics.
  - Orchestrates factory `Motion` skills (`avatar/clamp_avatar_ready`,
    `avatar/grip_left_down_json`, `avatar/grip_right_down_json` with nested
    `trajPoint.RELATIVE`, and `avatar/put_bin_down_with_contact_detection`)
    plus synchronous torso `lifting` (`joint-torso-lift`) so both clamped hands
    lift together without tilting the object.

The `GraspBackend` abstraction keeps the public card schema, vision geometry,
safety bounds, and ACP lifecycle independent of the execution primitives so a
future custom MetaClamp backend can be plugged in without breaking callers.
"""
from __future__ import annotations

import base64
import json
import math
import struct
import threading
import time
import xml.etree.ElementTree as ET
from uuid import uuid4

from common.vendor_runtime import action_schema, tool
from device import _acp_notify, _finite_number, _motion_schema, _require_confirmation
from joint_contract import lift_limits

# Calibrated head_camera -> torso transform from Y1 manipulation_configuration.yaml.
# Quaternion order is (x, y, z, w): optical +Z points forward (+X) and ~42 deg down (-Z);
# optical +X points right (-Y). Overridable via plugins.dual_arm_grasp.head_camera_extrinsics.
DEFAULT_HEAD_CAMERA_EXTRINSICS = {
    'translation': (0.096979956761865993, 0.0092681067719796624, 0.30233938638752678),
    'rotation_xyzw': (-0.65025456591530462, 0.64260493524791851, -0.28673252995281578, 0.28637798967129913),
}

DEFAULT_WORKSPACE = {
    'x_min_m': 0.30,
    'x_max_m': 0.78,
    'y_min_m': -0.30,
    'y_max_m': 0.30,
    'z_min_m': -0.28,
    'z_max_m': 0.20,
}

LEFT_ARM_JOINTS = (
    'L_shoulder_pitch_joint',
    'L_shoulder_roll_joint',
    'L_shoulder_yaw_joint',
    'L_elbow_roll_joint',
    'L_elbow_yaw_joint',
    'L_wrist_roll_joint',
    'L_wrist_pitch_joint',
)
RIGHT_ARM_JOINTS = (
    'R_shoulder_pitch_joint',
    'R_shoulder_roll_joint',
    'R_shoulder_yaw_joint',
    'R_elbow_roll_joint',
    'R_elbow_yaw_joint',
    'R_wrist_roll_joint',
    'R_wrist_pitch_joint',
)
# Verified revolute limits from installed resource/cruzr_y1.urdf (radians).
DEFAULT_ARM_JOINT_LIMITS = {
    'L_shoulder_pitch_joint': (-2.8798, 2.8798),
    'L_shoulder_roll_joint': (-2.9147, 0.0698),
    'L_shoulder_yaw_joint': (-2.4784, 3.002),
    'L_elbow_roll_joint': (-1.9722, 1.2392),
    'L_elbow_yaw_joint': (-2.2951, 2.2951),
    'L_wrist_roll_joint': (-0.9948, 0.9948),
    'L_wrist_pitch_joint': (-1.4661, 1.4661),
    'R_shoulder_pitch_joint': (-2.8798, 2.8798),
    'R_shoulder_roll_joint': (-2.9147, 0.0698),
    'R_shoulder_yaw_joint': (-3.002, 2.4784),
    'R_elbow_roll_joint': (-1.9722, 1.2392),
    'R_elbow_yaw_joint': (-2.2951, 2.2951),
    'R_wrist_roll_joint': (-0.9948, 0.9948),
    'R_wrist_pitch_joint': (-1.4661, 1.4661),
}


def _parse_arm_joint_limits(urdf_source):
    limits = dict(DEFAULT_ARM_JOINT_LIMITS)
    if not urdf_source:
        return limits
    try:
        root = ET.fromstring(urdf_source)
        for joint in root.findall('.//joint'):
            name = joint.attrib.get('name')
            if name not in limits:
                continue
            lim = joint.find('limit')
            if lim is None:
                continue
            lo = float(lim.attrib['lower'])
            hi = float(lim.attrib['upper'])
            if math.isfinite(lo) and math.isfinite(hi) and lo < hi:
                limits[name] = (lo, hi)
    except Exception:
        pass
    return limits

TERMINAL_SKILL_STATES = ('succeeded', 'failed', 'stopped')


def _require_finite(value, name):
    return _finite_number(value, name)


def _optional_finite(args, name, default):
    if name not in args or args[name] is None:
        return default
    return _finite_number(args[name], name)


def _quat_rotate(rotation_xyzw, vec):
    if len(rotation_xyzw) != 4 or len(vec) != 3:
        raise ValueError('invalid_extrinsics_shape')
    qx, qy, qz, qw = [_require_finite(v, 'rotation_xyzw') for v in rotation_xyzw]
    norm = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    if norm <= 1e-9:
        raise ValueError('zero_quaternion_extrinsics')
    qx, qy, qz, qw = qx / norm, qy / norm, qz / norm, qw / norm
    vx, vy, vz = [_require_finite(v, 'vector') for v in vec]
    # Standard quaternion vector rotation: v' = v + 2*w*(q_vec x v) + 2*(q_vec x (q_vec x v))
    tx = 2.0 * (qy * vz - qz * vy)
    ty = 2.0 * (qz * vx - qx * vz)
    tz = 2.0 * (qx * vy - qy * vx)
    rx = vx + qw * tx + (qy * tz - qz * ty)
    ry = vy + qw * ty + (qz * tx - qx * tz)
    rz = vz + qw * tz + (qx * ty - qy * tx)
    return (rx, ry, rz)


def parse_extrinsics(raw=None):
    cfg = raw if isinstance(raw, dict) else DEFAULT_HEAD_CAMERA_EXTRINSICS
    trans = cfg.get('translation', DEFAULT_HEAD_CAMERA_EXTRINSICS['translation'])
    rot = cfg.get('rotation_xyzw', DEFAULT_HEAD_CAMERA_EXTRINSICS['rotation_xyzw'])
    if not isinstance(trans, (list, tuple)) or len(trans) != 3:
        raise ValueError('invalid_extrinsics_translation')
    if not isinstance(rot, (list, tuple)) or len(rot) != 4:
        raise ValueError('invalid_extrinsics_rotation')
    t = tuple(_require_finite(v, 'translation') for v in trans)
    q = tuple(_require_finite(v, 'rotation_xyzw') for v in rot)
    if math.sqrt(sum(v * v for v in q)) <= 1e-9:
        raise ValueError('zero_quaternion_extrinsics')
    return {'translation': t, 'rotation_xyzw': q}


def camera_to_torso(camera_xyz, extrinsics):
    rot = _quat_rotate(extrinsics['rotation_xyzw'], camera_xyz)
    tx, ty, tz = extrinsics['translation']
    return (tx + rot[0], ty + rot[1], tz + rot[2])


def deproject_depth_point(
    frame,
    point_x,
    point_y,
    extrinsics,
    *,
    coordinate_space='preview',
    patch_radius=2,
    min_depth_m=0.25,
    max_depth_m=1.50,
):
    """Deproject normalized [-1, 1] image coordinates into the robot torso frame."""
    px_norm = _require_finite(point_x, 'point_x')
    py_norm = _require_finite(point_y, 'point_y')
    if not (-1.0 <= px_norm <= 1.0 and -1.0 <= py_norm <= 1.0):
        raise ValueError('normalized_point_out_of_range')
    if coordinate_space not in ('preview', 'native'):
        raise ValueError('invalid_coordinate_space')

    width = frame.get('width')
    height = frame.get('height')
    step = frame.get('step')
    encoding = str(frame.get('encoding', '')).upper()
    if encoding not in ('16UC1', 'MONO16'):
        raise ValueError('depth_frame_requires_16uc1')
    if any(type(v) is not int or v <= 0 for v in (width, height, step)) or step < width * 2:
        raise ValueError('depth_frame_geometry_invalid')
    raw = frame['data_bytes'] if 'data_bytes' in frame else base64.b64decode(frame['data_b64'], validate=True)
    if len(raw) < step * height:
        raise ValueError('depth_frame_truncated')

    info = frame.get('camera_info_raw') or {}
    k = info.get('k') or info.get('K')
    if not isinstance(k, list) or len(k) != 9:
        raise ValueError('camera_intrinsics_missing')
    fx, cx, fy, cy = [float(k[i]) for i in (0, 2, 4, 5)]
    if any(not math.isfinite(v) for v in (fx, cx, fy, cy)) or fx <= 0 or fy <= 0:
        raise ValueError('camera_intrinsics_invalid')

    if coordinate_space == 'preview' and width == 640 and height < 480:
        # Factory 640x360 frames are letterboxed into a 640x480 preview canvas
        # with equal top/bottom zero padding.
        offset_y = (480 - height) / 2.0
        u = (px_norm + 1.0) * 0.5 * 640.0
        v = (py_norm + 1.0) * 0.5 * 480.0 - offset_y
        if v < 0.0 or v >= float(height):
            raise ValueError('point_in_preview_padding_band')
    else:
        u = (px_norm + 1.0) * 0.5 * float(width)
        v = (py_norm + 1.0) * 0.5 * float(height)

    u = max(0.0, min(float(width - 1), u))
    v = max(0.0, min(float(height - 1), v))
    u_idx, v_idx = int(round(u)), int(round(v))

    fmt = '>H' if bool(frame.get('is_big_endian')) else '<H'
    samples = []
    for row in range(max(0, v_idx - patch_radius), min(height, v_idx + patch_radius + 1)):
        row_off = row * step
        for col in range(max(0, u_idx - patch_radius), min(width, u_idx + patch_radius + 1)):
            raw_mm = struct.unpack_from(fmt, raw, row_off + col * 2)[0]
            if raw_mm == 0:
                continue
            depth_m = raw_mm * 0.001
            if min_depth_m <= depth_m <= max_depth_m:
                samples.append(depth_m)

    if not samples:
        raise RuntimeError('no_valid_depth_samples_at_target')
    samples.sort()
    mid = len(samples) // 2
    depth_m = samples[mid] if len(samples) % 2 == 1 else 0.5 * (samples[mid - 1] + samples[mid])

    cam_x = (u - cx) * depth_m / fx
    cam_y = (v - cy) * depth_m / fy
    cam_z = depth_m
    torso_xyz = camera_to_torso((cam_x, cam_y, cam_z), extrinsics)
    return {
        'torso_xyz': [round(v, 5) for v in torso_xyz],
        'camera_xyz': [round(v, 5) for v in (cam_x, cam_y, cam_z)],
        'pixel_uv': [round(u, 2), round(v, 2)],
        'depth_m': round(depth_m, 4),
        'valid_samples': len(samples),
        'coordinate_space': coordinate_space,
    }


def _force_norm(wrench):
    f = wrench['force']
    fx = _require_finite(f['x'], 'ft_force_x')
    fy = _require_finite(f['y'], 'ft_force_y')
    fz = _require_finite(f['z'], 'ft_force_z')
    return math.sqrt(fx * fx + fy * fy + fz * fz)


def _force_delta(current, baseline):
    cf, bf = current['force'], baseline['force']
    dx = _require_finite(cf['x'], 'ft_force_x') - _require_finite(bf['x'], 'ft_base_x')
    dy = _require_finite(cf['y'], 'ft_force_y') - _require_finite(bf['y'], 'ft_base_y')
    dz = _require_finite(cf['z'], 'ft_force_z') - _require_finite(bf['z'], 'ft_base_z')
    return {'x': dx, 'y': dy, 'z': dz, 'norm': math.sqrt(dx * dx + dy * dy + dz * dz)}


def _check_collision_force(left_ft, right_ft, limit_n, *, left_base=None, right_base=None):
    """Fail closed if either absolute wrist wrench or delta from tare reaches limit_n."""
    left_abs = _force_norm(left_ft)
    right_abs = _force_norm(right_ft)
    dl = _force_delta(left_ft, left_base) if left_base is not None else None
    dr = _force_delta(right_ft, right_base) if right_base is not None else None
    peak = max(left_abs, right_abs)
    if dl is not None and dr is not None:
        peak = max(peak, dl['norm'], dr['norm'])
    if peak >= limit_n:
        if dl is not None and dr is not None:
            return (
                f'grasp_force_protection_triggered: '
                f'abs=(left={left_abs:.1f}N, right={right_abs:.1f}N) '
                f'delta=(left={dl["norm"]:.1f}N, right={dr["norm"]:.1f}N) >= {limit_n:.1f}N',
                dl,
                dr,
            )
        return (
            f'grasp_force_protection_triggered: '
            f'initial_abs=(left={left_abs:.1f}N, right={right_abs:.1f}N) >= {limit_n:.1f}N',
            dl,
            dr,
        )
    return None, dl, dr


def _extract_hand_xyz(telemetry, side, expected_frame_id='torso', *, allow_empty_frame_id=False):
    feed = (telemetry.get('feeds') or {}).get(f'{side}_eef') or {}
    if not feed.get('available'):
        raise RuntimeError(f'{side}_eef_telemetry_unavailable: ' + str(feed.get('error', 'missing')))
    header = feed.get('header')
    frame_id = header.get('frame_id') if isinstance(header, dict) else None
    if not isinstance(frame_id, str):
        raise RuntimeError(
            f'{side}_eef_frame_mismatch: expected {expected_frame_id!r}, got {frame_id!r}'
        )
    normalized = frame_id.strip()
    if normalized != expected_frame_id and not (allow_empty_frame_id and normalized == ''):
        raise RuntimeError(
            f'{side}_eef_frame_mismatch: expected {expected_frame_id!r}, got {frame_id!r}'
        )
    pos = feed['position']
    return (float(pos['x']), float(pos['y']), float(pos['z']))


def _extract_hand_ft(telemetry, side):
    feed = (telemetry.get('feeds') or {}).get(f'{side}_ft') or {}
    if not feed.get('available'):
        raise RuntimeError(f'{side}_ft_telemetry_unavailable: ' + str(feed.get('error', 'missing')))
    return feed


class GraspSafetyLimits:
    """Bounded workspace, table clearance, width, force, and lift checks."""

    def __init__(self, config=None, urdf=None):
        cfg = config or {}
        ws = {**DEFAULT_WORKSPACE, **(cfg.get('workspace') or {})}
        self.x_min = _require_finite(ws['x_min_m'], 'x_min_m')
        self.x_max = _require_finite(ws['x_max_m'], 'x_max_m')
        self.y_min = _require_finite(ws['y_min_m'], 'y_min_m')
        self.y_max = _require_finite(ws['y_max_m'], 'y_max_m')
        self.z_min = _require_finite(cfg.get('table_z_min_m', ws['z_min_m']), 'table_z_min_m')
        self.z_max = _require_finite(ws['z_max_m'], 'z_max_m')
        if self.x_min >= self.x_max or self.y_min >= self.y_max or self.z_min >= self.z_max:
            raise ValueError('invalid_grasp_workspace_bounds')

        self.min_width_m = _require_finite(cfg.get('min_object_width_m', 0.08), 'min_object_width_m')
        self.max_width_m = _require_finite(cfg.get('max_object_width_m', 0.50), 'max_object_width_m')
        if not 0.02 <= self.min_width_m < self.max_width_m <= 0.65:
            raise ValueError('invalid_object_width_bounds')

        self.default_force_n = _require_finite(cfg.get('default_max_force_n', 8.0), 'default_max_force_n')
        self.max_force_cap_n = _require_finite(cfg.get('max_force_cap_n', 15.0), 'max_force_cap_n')
        self.collision_abort_n = _require_finite(cfg.get('collision_abort_n', 25.0), 'collision_abort_n')
        if not 2.0 <= self.default_force_n <= self.max_force_cap_n <= 20.0:
            raise ValueError('invalid_grasp_force_limits')
        if self.collision_abort_n <= self.max_force_cap_n:
            raise ValueError('collision_abort_must_exceed_max_force_cap')

        self.default_lift_m = _require_finite(cfg.get('default_lift_height_m', 0.08), 'default_lift_height_m')
        self.max_lift_m = _require_finite(cfg.get('max_lift_height_m', 0.20), 'max_lift_height_m')
        self.default_step_m = _require_finite(cfg.get('default_squeeze_step_m', 0.025), 'default_squeeze_step_m')
        self.default_clearance_m = _require_finite(cfg.get('default_clearance_m', 0.04), 'default_clearance_m')
        self.max_single_move_m = _require_finite(cfg.get('max_single_move_m', 0.35), 'max_single_move_m')
        self.arm_joint_limits = _parse_arm_joint_limits(urdf)

        self.lift_low = self.lift_high = None
        self.lift_limit_error = ''
        try:
            self.lift_low, self.lift_high = lift_limits(urdf)
        except Exception as exc:
            self.lift_limit_error = str(exc)

    def validate_target(self, x, y, z, *, table_z_min=None):
        z_floor = self.z_min if table_z_min is None else max(self.z_min, _require_finite(table_z_min, 'table_z_min_m'))
        if not self.x_min <= x <= self.x_max:
            raise ValueError(f'target_x_outside_workspace: {x:.3f} not in [{self.x_min}, {self.x_max}]')
        if not self.y_min <= y <= self.y_max:
            raise ValueError(f'target_y_outside_workspace: {y:.3f} not in [{self.y_min}, {self.y_max}]')
        if z < z_floor:
            raise ValueError(f'target_z_below_table_guard: {z:.3f} < {z_floor:.3f}')
        if z > self.z_max:
            raise ValueError(f'target_z_above_workspace: {z:.3f} > {self.z_max:.3f}')

    def validate_pre_grasp_span(self, width_m, clearance_m):
        half_span = 0.5 * width_m + clearance_m
        max_half_span = 0.5 * (self.y_max - self.y_min)
        if half_span > max_half_span + 1e-9:
            raise ValueError(
                f'pre_grasp_span_exceeds_workspace: width/2+clearance={half_span:.3f}m > {max_half_span:.3f}m'
            )

    def validate_pre_grasp_targets(self, x, y, z, width_m, clearance_m, *, table_z_min=None):
        self.validate_target(x, y, z, table_z_min=table_z_min)
        self.validate_pre_grasp_span(width_m, clearance_m)
        half_span = 0.5 * width_m + clearance_m
        left_pre = (x, y + half_span, z)
        right_pre = (x, y - half_span, z)
        for side, (_, hand_y, _) in (('left', left_pre), ('right', right_pre)):
            if not self.y_min <= hand_y <= self.y_max:
                raise ValueError(
                    f'pre_grasp_{side}_hand_y_outside_workspace: {hand_y:.3f} not in [{self.y_min}, {self.y_max}]'
                )
        return left_pre, right_pre

    def validate_pick_params(self, width_m, max_force_n, lift_height_m, step_m, clearance_m):
        if not self.min_width_m <= width_m <= self.max_width_m:
            raise ValueError(f'object_width_out_of_range: {width_m} not in [{self.min_width_m}, {self.max_width_m}]')
        if not 2.0 <= max_force_n <= self.max_force_cap_n:
            raise ValueError(f'max_force_out_of_range: {max_force_n} not in [2.0, {self.max_force_cap_n}]')
        if not 0.0 <= lift_height_m <= self.max_lift_m:
            raise ValueError(f'lift_height_out_of_range: {lift_height_m} not in [0.0, {self.max_lift_m}]')
        if not 0.005 <= step_m <= 0.03:
            raise ValueError(f'squeeze_step_out_of_range: {step_m} not in [0.005, 0.03]')
        if not 0.015 <= clearance_m <= 0.10:
            raise ValueError(f'clearance_out_of_range: {clearance_m} not in [0.015, 0.10]')

    def validate_lift_target(self, current_lift_m, delta_m):
        if self.lift_low is None or self.lift_high is None:
            raise RuntimeError('lift_limits_unavailable: ' + self.lift_limit_error)
        target = current_lift_m + delta_m
        if not self.lift_low <= target <= self.lift_high:
            raise ValueError(
                f'lift_target_outside_verified_limits: {target:.3f} not in [{self.lift_low}, {self.lift_high}]'
            )
        return target

    def validate_arm_joints(self, arm, angles, duration_s):
        if arm == 'left':
            names = LEFT_ARM_JOINTS
        elif arm == 'right':
            names = RIGHT_ARM_JOINTS
        elif arm == 'dual':
            names = LEFT_ARM_JOINTS + RIGHT_ARM_JOINTS
        else:
            raise ValueError('invalid_arm_selection: expected left, right, or dual')
        if not isinstance(angles, (list, tuple)) or len(angles) != len(names):
            raise ValueError(f'joint_angles_length_mismatch: expected {len(names)} for {arm}')
        validated = []
        for name, raw in zip(names, angles):
            val = _require_finite(raw, name)
            lo, hi = self.arm_joint_limits[name]
            if not lo <= val <= hi:
                raise ValueError(f'joint_angle_out_of_limits: {name}={val:.4f} not in [{lo}, {hi}]')
            validated.append(val)
        dur = _require_finite(duration_s, 'duration_s')
        if not 0.5 <= dur <= 15.0:
            raise ValueError(f'duration_s_out_of_range: {dur} not in [0.5, 15.0]')
        return validated, dur

    def as_dict(self):
        return {
            'workspace_torso_m': {
                'x': [self.x_min, self.x_max],
                'y': [self.y_min, self.y_max],
                'z': [self.z_min, self.z_max],
            },
            'object_width_m': [self.min_width_m, self.max_width_m],
            'max_force_cap_n': self.max_force_cap_n,
            'collision_abort_n': self.collision_abort_n,
            'max_lift_height_m': self.max_lift_m,
            'lift_limits_m': [self.lift_low, self.lift_high],
        }


class GraspBackend:
    """Pluggable motion execution backend for DualArmGraspPlugin.

    Plan 1 uses `FactoryPrimitiveBackend` (zero motion-board modifications).
    Plan 2 can subclass this to dispatch custom 500 Hz MetaClamp YAML templates
    without changing card actions, schemas, vision geometry, or safety checks.
    """

    NAME = 'abstract'

    def __init__(self, worker, limits: GraspSafetyLimits, *, poll_s=0.08):
        self.worker = worker
        self.limits = limits
        self.poll_s = poll_s
        self._lock = threading.RLock()
        self._active_skill_id = None
        self._lift_active = False

    def prepare(self, prefix, cancel_event):
        raise NotImplementedError

    def move_hand_relative(self, side, dxyz, drpy, prefix, cancel_event, *, duration_s=None, on_poll=None):
        raise NotImplementedError

    def move_dual_hands_relative(
        self, left_dxyz, left_drpy, right_dxyz, right_drpy, prefix, cancel_event, *, duration_s=None, on_poll=None
    ):
        raise NotImplementedError

    def move_arm_joints(self, arm, joint_angles, duration_s, prefix, cancel_event):
        raise NotImplementedError

    def lift_torso_by(self, delta_m, cancel_event):
        raise NotImplementedError

    def place_with_contact(self, prefix, cancel_event):
        raise NotImplementedError

    def release_hands(self, prefix, cancel_event):
        raise NotImplementedError

    def stop_active(self):
        with self._lock:
            skill_id = self._active_skill_id
            lift_active = self._lift_active
        errors = []
        if skill_id:
            try:
                self.worker.call('skills.stop', action_id=skill_id)
            except Exception as exc:
                errors.append(f'skills.stop:{exc}')
        if lift_active:
            try:
                self.worker.call('lift.hold')
            except Exception as exc:
                errors.append(f'lift.hold:{exc}')
        if errors:
            raise RuntimeError('; '.join(errors))
        return {'stop_requested': True, 'skill_id': skill_id, 'lift_held': lift_active}


class FactoryPrimitiveBackend(GraspBackend):
    """Zero-modification Y1 backend built solely from installed factory skills."""

    NAME = 'factory_primitives_v1'
    READY_ACTION = 'avatar/clamp_avatar_ready'
    MOVE_COMPONENTS_ACTION = 'move_components_json'
    CONTACT_PLACE_ACTION = 'avatar/put_bin_down_with_contact_detection'
    # Match factory release_bin_after_contact.yaml: unload -2.5 cm, roll outward 30 deg.
    RELEASE_ROLL_RAD = 0.5235987756

    def __init__(self, worker, limits: GraspSafetyLimits, *, poll_s=0.08, skill_timeout_s=60.0):
        super().__init__(worker, limits, poll_s=poll_s)
        self.skill_timeout_s = skill_timeout_s
        self._step_counter = 0

    def _next_id(self, prefix, tag):
        with self._lock:
            self._step_counter += 1
            return f'{prefix}_{tag}_{self._step_counter}'

    def _run_motion_skill(self, sub_id, action_id, args, cancel_event, timeout_s=None, on_poll=None):
        if cancel_event.is_set():
            return {'state': 'stopped', 'cancelled_before_start': True}
        instruction = {
            'actionId': action_id,
            'args': args or {},
            'completionTimeoutMs': int((timeout_s or self.skill_timeout_s) * 1000),
        }
        with self._lock:
            self._active_skill_id = sub_id
        try:
            self.worker.call('skills.start', action_id=sub_id, skill='Motion', instruction=instruction)
            deadline = time.monotonic() + (timeout_s or self.skill_timeout_s) + 5.0
            stop_sent = False
            stop_reason = None
            while True:
                if cancel_event.is_set() and not stop_sent:
                    stop_sent = True
                    stop_reason = 'cancelled'
                    try:
                        self.worker.call('skills.stop', action_id=sub_id)
                    except Exception:
                        pass
                status = self.worker.call('skills.status', action_id=sub_id)
                state = status.get('state')
                if state in TERMINAL_SKILL_STATES:
                    if state == 'failed' and not cancel_event.is_set() and stop_reason is None:
                        raise RuntimeError(f'motion_skill_failed({action_id}): {status.get("result") or status}')
                    return {**status, 'stop_reason': stop_reason}
                if on_poll is not None and not stop_sent:
                    reason = on_poll()
                    if reason:
                        stop_sent = True
                        stop_reason = reason
                        self.worker.call('skills.stop', action_id=sub_id)
                        continue
                if time.monotonic() >= deadline:
                    try:
                        self.worker.call('skills.stop', action_id=sub_id)
                    except Exception:
                        pass
                    raise RuntimeError(f'motion_skill_timeout({action_id})')
                cancel_event.wait(self.poll_s)
        finally:
            with self._lock:
                if self._active_skill_id == sub_id:
                    self._active_skill_id = None

    def prepare(self, prefix, cancel_event):
        return self._run_motion_skill(self._next_id(prefix, 'prepare'), self.READY_ACTION, {}, cancel_event)

    def _validate_delta_pose(self, dxyz, drpy, label):
        dx, dy, dz = [_require_finite(v, f'{label}_dxyz') for v in dxyz]
        dr, dp, dyaw = [_require_finite(v, f'{label}_drpy') for v in drpy]
        dist = math.sqrt(dx * dx + dy * dy + dz * dz)
        if dist > self.limits.max_single_move_m:
            raise ValueError(
                f'single_hand_step_too_large: {dist:.3f}m > {self.limits.max_single_move_m:.3f}m'
            )
        rot_norm = math.sqrt(dr * dr + dp * dp + dyaw * dyaw)
        if rot_norm > 1.05:
            raise ValueError(f'single_hand_rotation_too_large: {rot_norm:.3f}rad > 1.05rad')
        return [dx, dy, dz, dr, dp, dyaw]

    def move_hand_relative(self, side, dxyz, drpy, prefix, cancel_event, *, duration_s=None, on_poll=None):
        if side not in ('left', 'right'):
            raise ValueError('invalid_hand_side: ' + str(side))
        delta = self._validate_delta_pose(dxyz, drpy, side)
        args = {
            'component_names': [f'{side}_arm'],
            'mode': 3,
            'delta': delta,
        }
        if duration_s is not None:
            args['duration'] = float(duration_s)
        return self._run_motion_skill(
            self._next_id(prefix, f'move_{side}'), self.MOVE_COMPONENTS_ACTION, args, cancel_event, on_poll=on_poll
        )

    def move_dual_hands_relative(
        self, left_dxyz, left_drpy, right_dxyz, right_drpy, prefix, cancel_event, *, duration_s=None, on_poll=None
    ):
        left_delta = self._validate_delta_pose(left_dxyz, left_drpy, 'left')
        right_delta = self._validate_delta_pose(right_dxyz, right_drpy, 'right')
        args = {
            'component_names': ['left_arm', 'right_arm'],
            'mode': 3,
            'delta': left_delta + right_delta,
        }
        if duration_s is not None:
            args['duration'] = float(duration_s)
        return self._run_motion_skill(
            self._next_id(prefix, 'move_dual'), self.MOVE_COMPONENTS_ACTION, args, cancel_event, on_poll=on_poll
        )

    def move_arm_joints(self, arm, joint_angles, duration_s, prefix, cancel_event):
        validated, dur = self.limits.validate_arm_joints(arm, joint_angles, duration_s)
        components = ['left_arm'] if arm == 'left' else ['right_arm'] if arm == 'right' else ['left_arm', 'right_arm']
        args = {
            'component_names': components,
            'mode': 1,
            'goals': [validated],
            'durations': [dur],
        }
        return self._run_motion_skill(
            self._next_id(prefix, f'joints_{arm}'), self.MOVE_COMPONENTS_ACTION, args, cancel_event
        )

    def lift_torso_by(self, delta_m, cancel_event):
        if abs(delta_m) < 1e-4:
            status = self.worker.call('lift.status')
            return {'start_m': status['position'], 'target_m': status['position'], 'end_m': status['position']}
        cur = float(self.worker.call('lift.status')['position'])
        target = self.limits.validate_lift_target(cur, delta_m)
        if cancel_event.is_set():
            return {'start_m': cur, 'target_m': target, 'end_m': cur, 'cancelled': True}
        with self._lock:
            self._lift_active = True
        try:
            self.worker.call('lift.set_target', target_height=target)
            deadline = time.monotonic() + 30.0
            hold_target = None
            stable = 0
            previous = None
            while time.monotonic() < deadline:
                if cancel_event.is_set() and hold_target is None:
                    hold_target = float(self.worker.call('lift.hold')['position'])
                fb = self.worker.call('lift.status')
                pos = float(fb['position'])
                desired = hold_target if hold_target is not None else target
                stable = (
                    stable + 1
                    if (abs(pos - desired) <= 0.005 and previous is not None and abs(pos - previous) < 0.001)
                    else 0
                )
                previous = pos
                if stable >= 2:
                    return {
                        'start_m': round(cur, 4),
                        'target_m': round(desired, 4),
                        'end_m': round(pos, 4),
                        'cancelled': cancel_event.is_set(),
                    }
                cancel_event.wait(self.poll_s)
            raise RuntimeError('lift_target_not_confirmed')
        except Exception:
            try:
                self.worker.call('lift.hold')
            except Exception:
                pass
            raise
        finally:
            with self._lock:
                self._lift_active = False

    def place_with_contact(self, prefix, cancel_event):
        return self._run_motion_skill(
            self._next_id(prefix, 'place_contact'), self.CONTACT_PLACE_ACTION, {}, cancel_event
        )

    def release_hands(self, prefix, cancel_event):
        # Synchronously unload passive 4-bar linkage, roll outward 30 deg & widen both hands.
        steps = [
            ((0.0, 0.015, -0.02), (self.RELEASE_ROLL_RAD, 0.0, 0.0),
             (0.0, -0.015, -0.02), (-self.RELEASE_ROLL_RAD, 0.0, 0.0), 1.2),
            ((0.0, 0.035, 0.0), (-self.RELEASE_ROLL_RAD, 0.0, 0.0),
             (0.0, -0.035, 0.0), (self.RELEASE_ROLL_RAD, 0.0, 0.0), 1.2),
        ]
        results = []
        for l_xyz, l_rpy, r_xyz, r_rpy, dur in steps:
            if cancel_event.is_set():
                break
            results.append(
                self.move_dual_hands_relative(l_xyz, l_rpy, r_xyz, r_rpy, prefix, cancel_event, duration_s=dur)
            )
        return results


BACKENDS = {
    FactoryPrimitiveBackend.NAME: FactoryPrimitiveBackend,
}


class DualArmGraspPlugin:
    """Cruzr Y1 dual-arm passive-clamp grasping card (`dual_arm_grasp`)."""

    PREFIX = 'dual_arm_grasp'
    NAME = PREFIX
    MOTION_ACTIONS = ('prepare', 'pick', 'place', 'release', 'move_joints')
    DESCRIPTION = (
        'Y1 双臂被动夹爪轻力抓取与关节控制卡（零改动运控板：复用原厂 move_components_json 双手同步控制 + '
        'avatar/clamp_avatar_ready + 躯干升降同步抬升 + 原厂接触检测落物）。'
        '支持双手同步预接近/轻力夹紧/外翻脱舌，以及左臂 7 / 右臂 7 / 双臂 14 关节目标角度控制；'
        '支持头部深度反投影或直接躯干坐标，运动中约 20 Hz 轮询腕部估计力并在触发阈值时立即下发 skills.stop。'
    )

    def __init__(self, config, worker, gate, urdf=None, notify=_acp_notify):
        self.config = dict(config or {})
        self.worker = worker
        self.gate = gate
        self.notify = notify
        self.limits = GraspSafetyLimits(self.config, urdf=urdf)
        self.extrinsics = parse_extrinsics(self.config.get('head_camera_extrinsics'))
        self.expected_eef_frame_id = str(self.config.get('expected_eef_frame_id', 'torso')).strip()
        if not self.expected_eef_frame_id:
            raise ValueError('expected_eef_frame_id_must_be_non_empty')
        self.allow_empty_eef_frame_id = bool(self.config.get('allow_empty_eef_frame_id', False))
        backend_name = str(self.config.get('backend', FactoryPrimitiveBackend.NAME))
        if backend_name not in BACKENDS:
            raise ValueError('unknown_grasp_backend: ' + backend_name)
        poll_s = _require_finite(self.config.get('poll_s', 0.05), 'poll_s')
        if not 0.001 <= poll_s <= 1.0:
            raise ValueError('poll_s_out_of_range')
        self.backend = BACKENDS[backend_name](worker, self.limits, poll_s=poll_s)
        self.lock = threading.RLock()
        self.active = None
        self.latest = None
        self.telemetry_started = False
        self.last_observation = None
        self.last_lift_delta_m = 0.0

    def get_tool(self):
        properties = {
            'point_x': {
                'type': 'number',
                'minimum': -1.0,
                'maximum': 1.0,
                'description': '目标中心在头部相机画面中的归一化 X 坐标 [-1, 1]（左 -1、中 0、右 +1），可直接传 VOP position[0]。与 target_*_m 二选一。',
            },
            'point_y': {
                'type': 'number',
                'minimum': -1.0,
                'maximum': 1.0,
                'description': '目标中心在头部相机画面中的归一化 Y 坐标 [-1, 1]（上 -1、中 0、下 +1），可直接传 VOP position[1]。与 target_*_m 二选一。',
            },
            'coordinate_space': {
                'type': 'string',
                'enum': ['preview', 'native'],
                'default': 'preview',
                'description': '归一化坐标对应的图像空间：preview 表示 640x480 补边预览图（默认，与 camera 卡一致），native 表示 640x360 原图。',
            },
            'target_x_m': {
                'type': 'number',
                'description': 'torso 坐标系下目标中心 X（前方，米），范围见安全工作空间。与 point_x/point_y 二选一。',
            },
            'target_y_m': {
                'type': 'number',
                'description': 'torso 坐标系下目标中心 Y（左侧为正，米），范围见安全工作空间。与 point_x/point_y 二选一。',
            },
            'target_z_m': {
                'type': 'number',
                'description': 'torso 坐标系下目标中心 Z（上方为正，米），不得低于 table_z_min_m 桌面防撞下限。与 point_x/point_y 二选一。',
            },
            'object_width_m': {
                'type': 'number',
                'minimum': self.limits.min_width_m,
                'maximum': self.limits.max_width_m,
                'description': '目标物体沿机器人左右（Y）方向的夹持宽度（米），例如 14 寸笔记本约 0.31~0.33 m。',
            },
            'max_force_n': {
                'type': 'number',
                'minimum': 2.0,
                'maximum': self.limits.max_force_cap_n,
                'default': self.limits.default_force_n,
                'description': '软件轮询轻力夹紧触发阈值（牛顿），默认 8 N，上限 15 N；运动中监测到任一手 Y 向估计力增量达到该值即下发 skills.stop（非板端实时硬限力）。',
            },
            'lift_height_m': {
                'type': 'number',
                'minimum': 0.0,
                'maximum': self.limits.max_lift_m,
                'default': self.limits.default_lift_m,
                'description': '夹紧后通过躯干升降轴整体同步抬升的高度（米），默认 0.08 m，确保双臂水平同步。',
            },
            'squeeze_step_m': {
                'type': 'number',
                'minimum': 0.005,
                'maximum': 0.03,
                'default': self.limits.default_step_m,
                'description': '轻力夹紧阶段双手同步单步内收距离（每侧，米），默认 0.025 m。',
            },
            'clearance_m': {
                'type': 'number',
                'minimum': 0.015,
                'maximum': 0.10,
                'default': self.limits.default_clearance_m,
                'description': '预夹位每侧预留的张开余量（米），默认 0.04 m。',
            },
            'table_z_min_m': {
                'type': 'number',
                'description': '本次抓取额外收紧的桌面防撞下限 Z（torso 坐标系，米）；只能比默认配置更高，不能放宽。',
            },
            'place_mode': {
                'type': 'string',
                'enum': ['contact', 'release_only'],
                'default': 'contact',
                'description': '放置模式：contact 先降回躯干再调用原厂 10 N 接触检测落物与外翻脱舌；release_only 仅执行原地卸力外翻松爪。',
            },
            'drop_lift_m': {
                'type': 'number',
                'minimum': 0.0,
                'maximum': self.limits.max_lift_m,
                'description': 'place 前躯干下降高度（米）；缺省自动使用最近一次 pick 的抬升高度。',
            },
            'arm': {
                'type': 'string',
                'enum': ['left', 'right', 'dual'],
                'default': 'dual',
                'description': 'move_joints 目标臂：left（左臂 7 关节）、right（右臂 7 关节）或 dual（双臂 14 关节同步）。',
            },
            'joint_angles': {
                'type': 'array',
                'items': {'type': 'number'},
                'description': 'move_joints 目标关节角（弧度），left/right 传 7 个数，dual 传 14 个数（先左 7 后右 7，按 URDF 限位校验）。',
            },
            'duration_s': {
                'type': 'number',
                'minimum': 0.5,
                'maximum': 15.0,
                'default': 3.0,
                'description': 'move_joints 期望运动时长（秒），范围 0.5~15.0，默认 3.0 s。',
            },
        }
        schema = action_schema(
            {
                'start': ([], '启动双臂位姿与腕部力估计只读遥测；不触发机械臂运动。'),
                'observe': (
                    ['point_x', 'point_y', 'coordinate_space'],
                    '读取当前双手校准位姿、腕部估计力和头部深度；若提供 point_x/point_y 则额外反投影输出目标 torso 3D 坐标。',
                ),
                'prepare': ([], '将双臂移至原厂准备姿态（avatar/clamp_avatar_ready）。'),
                'pick': (
                    [
                        'point_x', 'point_y', 'coordinate_space',
                        'target_x_m', 'target_y_m', 'target_z_m',
                        'object_width_m', 'max_force_n', 'lift_height_m',
                        'squeeze_step_m', 'clearance_m', 'table_z_min_m',
                    ],
                    '执行双臂同步预接近、轻力同步夹紧（默认 8 N 停机）与躯干同步抬升。必须提供 object_width_m，以及 (point_x, point_y) 或 (target_x_m, target_y_m, target_z_m)。',
                ),
                'place': (
                    ['place_mode', 'drop_lift_m'],
                    '将夹持物体放下并脱出被动夹爪：先降回躯干，再执行原厂接触检测落物与外翻 30° 脱舌释放。',
                ),
                'release': ([], '双手同步原地卸力并外翻 30° 外张松开被动夹爪（用于异常后手动/恢复释放）。'),
                'move_joints': (
                    ['arm', 'joint_angles', 'duration_s'],
                    '通过原厂 move_components_json 逐关节控制左臂 7 / 右臂 7 / 双臂 14 关节目标角度（弧度，受 URDF 限位保护）。',
                ),
                'action_status': ([], '查询当前抓取任务阶段与最近终态结果。'),
                'cancel': ([], '中止当前抓取任务，停止在途原厂技能并锁定升降位置（不自动松爪，请检查 holding_object_possible）。'),
                'stop': ([], '停止当前抓取任务并关闭本卡遥测订阅。'),
                'info': ([], '读取本卡状态、实时双手位姿/受力遥测、安全限位与后端模式。'),
            },
            properties,
        )
        schema['x-action-params']['pick']['required'] = ['object_width_m']
        schema['x-action-params']['move_joints']['required'] = ['arm', 'joint_angles']
        _motion_schema(schema, self.MOTION_ACTIONS)
        schema.update({
            'x-resource': ['base', 'torso', 'arm_l', 'arm_r'],
            'x-is-dangerous': True,
            'x-completion': {'actions': list(self.MOTION_ACTIONS), 'timeout': 300},
            'x-hooks': {
                'on_interrupt_motion': {'action': 'cancel'},
                'on_interrupt_all': {'action': 'cancel'},
            },
        })
        return tool(self.NAME, 'actuator', self.DESCRIPTION, schema)

    def start(self):
        return {'state': 'ready'}

    def stop(self):
        return self.dispatch('stop', {})

    def _safe_telemetry(self):
        try:
            return self.worker.call('grasp.telemetry_latest')
        except Exception as exc:
            return {'available': False, 'error': str(exc), 'feeds': {}}

    def _ensure_telemetry(self):
        if not self.telemetry_started:
            self.worker.call('grasp.telemetry_start')
            self.telemetry_started = True

    def _parse_pick_args(self, args):
        width_m = _require_finite(args.get('object_width_m'), 'object_width_m')
        max_force_n = _optional_finite(args, 'max_force_n', self.limits.default_force_n)
        lift_height_m = _optional_finite(args, 'lift_height_m', self.limits.default_lift_m)
        step_m = _optional_finite(args, 'squeeze_step_m', self.limits.default_step_m)
        clearance_m = _optional_finite(args, 'clearance_m', self.limits.default_clearance_m)
        table_z_min = _optional_finite(args, 'table_z_min_m', None)
        self.limits.validate_pick_params(width_m, max_force_n, lift_height_m, step_m, clearance_m)
        self.limits.validate_pre_grasp_span(width_m, clearance_m)

        has_visual = args.get('point_x') is not None or args.get('point_y') is not None
        has_direct = any(args.get(k) is not None for k in ('target_x_m', 'target_y_m', 'target_z_m'))
        if has_visual == has_direct:
            raise ValueError('specify_either_visual_point_or_direct_target_xyz')

        if has_visual:
            if args.get('point_x') is None or args.get('point_y') is None:
                raise ValueError('both_point_x_and_point_y_required')
            px = _require_finite(args.get('point_x'), 'point_x')
            py = _require_finite(args.get('point_y'), 'point_y')
            if not (-1.0 <= px <= 1.0 and -1.0 <= py <= 1.0):
                raise ValueError('normalized_point_out_of_range')
            coord_space = str(args.get('coordinate_space') or 'preview')
            if coord_space not in ('preview', 'native'):
                raise ValueError('invalid_coordinate_space')
            target_spec = {'mode': 'visual', 'point_x': px, 'point_y': py, 'coordinate_space': coord_space}
        else:
            if any(args.get(k) is None for k in ('target_x_m', 'target_y_m', 'target_z_m')):
                raise ValueError('target_x_m_target_y_m_and_target_z_m_all_required')
            tx = _require_finite(args.get('target_x_m'), 'target_x_m')
            ty = _require_finite(args.get('target_y_m'), 'target_y_m')
            tz = _require_finite(args.get('target_z_m'), 'target_z_m')
            self.limits.validate_pre_grasp_targets(
                tx, ty, tz, width_m, clearance_m, table_z_min=table_z_min
            )
            target_spec = {'mode': 'direct', 'torso_xyz': (tx, ty, tz)}

        return {
            'target': target_spec,
            'object_width_m': width_m,
            'max_force_n': max_force_n,
            'lift_height_m': lift_height_m,
            'squeeze_step_m': step_m,
            'clearance_m': clearance_m,
            'table_z_min_m': table_z_min,
        }

    def _parse_place_args(self, args):
        mode = str(args.get('place_mode') or 'contact')
        if mode not in ('contact', 'release_only'):
            raise ValueError('invalid_place_mode')
        drop_lift_m = _optional_finite(args, 'drop_lift_m', None)
        if drop_lift_m is not None and not 0.0 <= drop_lift_m <= self.limits.max_lift_m:
            raise ValueError(f'drop_lift_out_of_range: {drop_lift_m} not in [0.0, {self.limits.max_lift_m}]')
        return {'place_mode': mode, 'drop_lift_m': drop_lift_m}

    def _parse_move_joints_args(self, args):
        arm = str(args.get('arm') or '').strip()
        raw_angles = args.get('joint_angles')
        if isinstance(raw_angles, str):
            try:
                raw_angles = json.loads(raw_angles)
            except Exception as exc:
                raise ValueError('invalid_joint_angles_json') from exc
        duration_s = _optional_finite(args, 'duration_s', 3.0)
        angles, dur = self.limits.validate_arm_joints(arm, raw_angles, duration_s)
        return {'arm': arm, 'joint_angles': angles, 'duration_s': dur}

    def dispatch(self, action, args):
        args = args or {}
        if action in ('cancel', 'stop'):
            with self.lock:
                task = self.active
            stop_info = {}
            if task is not None:
                task['cancelled'].set()
                try:
                    stop_info = self.backend.stop_active()
                except Exception as exc:
                    return {
                        'state': 'error',
                        'error': str(exc),
                        'action_id': task['id'],
                        'physical_state': 'unknown',
                        'terminal_confirmed': False,
                    }
                with self.lock:
                    if task.get('finished') and self.active is task:
                        self.active = None
                        self.gate.release(task['id'])
            if action == 'stop':
                try:
                    if self.telemetry_started:
                        self.worker.call('grasp.telemetry_stop')
                        self.telemetry_started = False
                except Exception as exc:
                    return {'state': 'error', 'error': str(exc)}
            if task is None:
                return {'state': 'idle'}
            return {
                'state': 'cancelling' if action == 'cancel' else 'idle',
                'action_id': task['id'],
                'stage': task.get('stage'),
                'holding_object_possible': task.get('holding_object_possible', False),
                **stop_info,
            }

        if action == 'action_status':
            with self.lock:
                task, latest = self.active, self.latest
            if task is not None:
                return {
                    'state': 'error' if task.get('finished') else 'running',
                    'action_id': task['id'],
                    'action': task['action'],
                    'stage': task.get('stage'),
                    'last_completed_stage': task.get('last_completed_stage'),
                    'holding_object_possible': task.get('holding_object_possible', False),
                }
            return latest or {'state': 'idle'}

        if action == 'start':
            try:
                self._ensure_telemetry()
            except Exception as exc:
                return {'state': 'error', 'error': str(exc)}
            return {
                'state': 'ready',
                'backend': self.backend.NAME,
                'limits': self.limits.as_dict(),
                'telemetry': self._safe_telemetry(),
            }

        if action == 'info':
            with self.lock:
                task, latest, obs = self.active, self.latest, self.last_observation
            return {
                'state': ('error' if task.get('finished') else 'running') if task else 'idle',
                'backend': self.backend.NAME,
                'active_action_id': task['id'] if task else None,
                'stage': task.get('stage') if task else None,
                'limits': self.limits.as_dict(),
                'extrinsics': self.extrinsics,
                'telemetry': self._safe_telemetry(),
                'last_observation': obs,
                'latest': latest,
            }

        if action == 'observe':
            try:
                self._ensure_telemetry()
                telemetry = self.worker.call('grasp.telemetry_latest')
                out = {
                    'ok': True,
                    'state': 'ready',
                    'backend': self.backend.NAME,
                    'telemetry': telemetry,
                    'limits': self.limits.as_dict(),
                }
                has_point = args.get('point_x') is not None or args.get('point_y') is not None
                if has_point:
                    if args.get('point_x') is None or args.get('point_y') is None:
                        raise ValueError('both_point_x_and_point_y_required')
                    coord_space = str(args.get('coordinate_space') or 'preview')
                    frame = self.worker.call('grasp.depth_capture', camera_id='camera-head-rgbd', timeout_s=3.0)
                    proj = deproject_depth_point(
                        frame, args['point_x'], args['point_y'], self.extrinsics, coordinate_space=coord_space
                    )
                    tx, ty, tz = proj['torso_xyz']
                    in_workspace, workspace_reason = True, ''
                    try:
                        self.limits.validate_target(tx, ty, tz)
                    except ValueError as exc:
                        in_workspace, workspace_reason = False, str(exc)
                    out['projection'] = {
                        **proj,
                        'in_workspace': in_workspace,
                        'workspace_reason': workspace_reason,
                    }
                with self.lock:
                    self.last_observation = out
                return out
            except Exception as exc:
                return {'state': 'error', 'error': str(exc)}

        if action not in self.MOTION_ACTIONS:
            return None

        # Admission: confirm_motion and parameter validation BEFORE any I/O,
        # gate ownership claim, or worker thread creation.
        try:
            _require_confirmation(args)
            parsed = {}
            if action == 'pick':
                parsed = self._parse_pick_args(args)
            elif action == 'place':
                parsed = self._parse_place_args(args)
            elif action == 'move_joints':
                parsed = self._parse_move_joints_args(args)
        except Exception as exc:
            return {'state': 'error', 'error': str(exc)}

        with self.lock:
            try:
                if self.active is not None:
                    raise ValueError('grasp_action_active')
                ident = 'cruzr_grasp_' + uuid4().hex
                self.gate.claim(ident)
                task = {
                    'id': ident,
                    'action': action,
                    'params': parsed,
                    'cancelled': threading.Event(),
                    'stage': 'starting',
                    'last_completed_stage': None,
                    'holding_object_possible': False,
                    'release_completed': False,
                    'motion_started': False,
                    'finished': False,
                }
                self.active = task
                try:
                    threading.Thread(
                        target=self._run, args=(task,), daemon=True, name='cruzr-dual-arm-grasp'
                    ).start()
                except Exception:
                    self.active = None
                    self.gate.release(ident)
                    raise
                return {'state': 'running', 'action_id': ident, 'action': action, 'backend': self.backend.NAME}
            except Exception as exc:
                return {'state': 'error', 'error': str(exc)}

    def _set_stage(self, task, stage, completed=None):
        with self.lock:
            if completed is not None:
                task['last_completed_stage'] = completed
            task['stage'] = stage

    def _move_dual_hands_to_torso_xyz(
        self, left_target, right_target, prefix, cancel_event, *, duration_s=2.0, on_poll=None
    ):
        telemetry = self.worker.call('grasp.telemetry_latest')
        cur_l = _extract_hand_xyz(
            telemetry, 'left', self.expected_eef_frame_id, allow_empty_frame_id=self.allow_empty_eef_frame_id
        )
        cur_r = _extract_hand_xyz(
            telemetry, 'right', self.expected_eef_frame_id, allow_empty_frame_id=self.allow_empty_eef_frame_id
        )
        dl = (left_target[0] - cur_l[0], left_target[1] - cur_l[1], left_target[2] - cur_l[2])
        dr = (right_target[0] - cur_r[0], right_target[1] - cur_r[1], right_target[2] - cur_r[2])
        dist_l = math.sqrt(dl[0] ** 2 + dl[1] ** 2 + dl[2] ** 2)
        dist_r = math.sqrt(dr[0] ** 2 + dr[1] ** 2 + dr[2] ** 2)
        if dist_l < 0.002 and dist_r < 0.002:
            return {'skipped_within_tolerance': True, 'left_xyz': list(cur_l), 'right_xyz': list(cur_r)}
        return self.backend.move_dual_hands_relative(
            dl, (0.0, 0.0, 0.0), dr, (0.0, 0.0, 0.0), prefix, cancel_event,
            duration_s=duration_s, on_poll=on_poll,
        )

    def _execute_pick(self, task):
        cancel = task['cancelled']
        params = task['params']
        self._ensure_telemetry()

        # 1. Resolve target in torso frame.
        self._set_stage(task, 'resolve_target')
        projection = None
        if params['target']['mode'] == 'visual':
            frame = self.worker.call('grasp.depth_capture', camera_id='camera-head-rgbd', timeout_s=3.0)
            projection = deproject_depth_point(
                frame,
                params['target']['point_x'],
                params['target']['point_y'],
                self.extrinsics,
                coordinate_space=params['target']['coordinate_space'],
            )
            tx, ty, tz = projection['torso_xyz']
        else:
            tx, ty, tz = params['target']['torso_xyz']
        left_pre, right_pre = self.limits.validate_pre_grasp_targets(
            tx, ty, tz, params['object_width_m'], params['clearance_m'], table_z_min=params['table_z_min_m']
        )
        self._set_stage(task, 'pre_grasp_approach', completed='resolve_target')

        # 2. Validate stamped torso-frame hand poses, safe F/T baseline & lift headroom before moving.
        telemetry = self.worker.call('grasp.telemetry_latest')
        _extract_hand_xyz(
            telemetry, 'left', self.expected_eef_frame_id, allow_empty_frame_id=self.allow_empty_eef_frame_id
        )
        _extract_hand_xyz(
            telemetry, 'right', self.expected_eef_frame_id, allow_empty_frame_id=self.allow_empty_eef_frame_id
        )
        left_ft_base = _extract_hand_ft(telemetry, 'left')
        right_ft_base = _extract_hand_ft(telemetry, 'right')
        baseline_err, _, _ = _check_collision_force(
            left_ft_base, right_ft_base, self.limits.collision_abort_n
        )
        if baseline_err:
            raise RuntimeError(baseline_err)
        if params['lift_height_m'] > 0:
            cur_lift = float(self.worker.call('lift.status')['position'])
            self.limits.validate_lift_target(cur_lift, params['lift_height_m'])

        # 3. Approach pre-grasp positions on either side of the object with in-flight collision watch.
        clearance = params['clearance_m']
        approach_abort = {'error': None}

        def _watch_approach_collision():
            cur_tel = self.worker.call('grasp.telemetry_latest')
            err, _, _ = _check_collision_force(
                _extract_hand_ft(cur_tel, 'left'),
                _extract_hand_ft(cur_tel, 'right'),
                self.limits.collision_abort_n,
                left_base=left_ft_base,
                right_base=right_ft_base,
            )
            if err:
                approach_abort['error'] = err
                return 'collision_abort'
            return None

        with self.lock:
            task['motion_started'] = True
        self._move_dual_hands_to_torso_xyz(
            left_pre, right_pre, task['id'], cancel, duration_s=2.0, on_poll=_watch_approach_collision
        )
        if not approach_abort['error'] and not cancel.is_set():
            _watch_approach_collision()
        if approach_abort['error']:
            raise RuntimeError(approach_abort['error'])
        if cancel.is_set():
            return {'cancelled': True, 'stage': 'pre_grasp_approach'}

        # Re-tare F/T right before squeezing so arm gravity change from approach
        # does not bias the light-force threshold, while still refusing to tare
        # away an already-excessive wrist wrench.
        telemetry = self.worker.call('grasp.telemetry_latest')
        left_ft_base = _extract_hand_ft(telemetry, 'left')
        right_ft_base = _extract_hand_ft(telemetry, 'right')
        retare_err, _, _ = _check_collision_force(
            left_ft_base, right_ft_base, self.limits.collision_abort_n
        )
        if retare_err:
            raise RuntimeError(retare_err)
        self._set_stage(task, 'light_force_squeeze', completed='pre_grasp_approach')

        # 4. Synchronized dual-arm inward squeeze with in-flight polled wrench monitoring
        #    (issues skills.stop as soon as max_force_n or collision_abort_n is observed).
        step = params['squeeze_step_m']
        max_force = params['max_force_n']
        max_travel = clearance + 0.025  # clearance + up to 2.5 cm gentle preload
        travelled = 0.0
        monitor = {'force_reached': False, 'peak_fy': 0.0, 'collision_error': None}
        squeeze_steps = 0

        def _watch_squeeze_wrench():
            cur_tel = self.worker.call('grasp.telemetry_latest')
            err, dl, dr = _check_collision_force(
                _extract_hand_ft(cur_tel, 'left'),
                _extract_hand_ft(cur_tel, 'right'),
                self.limits.collision_abort_n,
                left_base=left_ft_base,
                right_base=right_ft_base,
            )
            if err:
                monitor['collision_error'] = err
                return 'collision_abort'
            cur_fy = max(abs(dl['y']), abs(dr['y']))
            monitor['peak_fy'] = max(monitor['peak_fy'], cur_fy)
            if cur_fy >= max_force:
                monitor['force_reached'] = True
                return 'force_reached'
            return None

        while not cancel.is_set() and travelled < max_travel - 1e-4:
            delta_y = min(step, max_travel - travelled)
            with self.lock:
                task['holding_object_possible'] = True
            self.backend.move_dual_hands_relative(
                (0.0, -delta_y, 0.0), (0.0, 0.0, 0.0),
                (0.0, delta_y, 0.0), (0.0, 0.0, 0.0),
                task['id'], cancel, duration_s=1.0, on_poll=_watch_squeeze_wrench,
            )
            travelled += delta_y
            squeeze_steps += 1

            if not monitor['collision_error'] and not monitor['force_reached']:
                _watch_squeeze_wrench()
            if monitor['collision_error']:
                raise RuntimeError(monitor['collision_error'])
            if monitor['force_reached']:
                break

        force_reached = monitor['force_reached']
        peak_fy = monitor['peak_fy']

        if cancel.is_set():
            return {'cancelled': True, 'stage': 'light_force_squeeze', 'peak_squeeze_force_n': round(peak_fy, 2)}

        if not force_reached:
            raise RuntimeError(
                f'grasp_force_not_reached: peak={peak_fy:.2f}N < target={max_force:.2f}N'
            )

        # 5. Synchronous lift via torso prismatic joint.
        self._set_stage(task, 'synchronous_lift', completed='light_force_squeeze')
        pre_lift_tel = self.worker.call('grasp.telemetry_latest')
        pre_l = _extract_hand_ft(pre_lift_tel, 'left')
        pre_r = _extract_hand_ft(pre_lift_tel, 'right')
        lift_res = self.backend.lift_torso_by(params['lift_height_m'], cancel)
        if cancel.is_set():
            return {'cancelled': True, 'stage': 'synchronous_lift', 'lift': lift_res}

        with self.lock:
            self.last_lift_delta_m = params['lift_height_m']

        post_tel = self.worker.call('grasp.telemetry_latest')
        dl_lift = _force_delta(_extract_hand_ft(post_tel, 'left'), pre_l)
        dr_lift = _force_delta(_extract_hand_ft(post_tel, 'right'), pre_r)
        payload_feed = (post_tel.get('feeds') or {}).get('payload') or {}
        self._set_stage(task, 'completed', completed='synchronous_lift')

        return {
            'ok': True,
            'backend': self.backend.NAME,
            'target_torso_xyz': [round(tx, 4), round(ty, 4), round(tz, 4)],
            'projection': projection,
            'object_width_m': params['object_width_m'],
            'squeeze_steps': squeeze_steps,
            'squeeze_force_reached': force_reached,
            'peak_squeeze_force_n': round(peak_fy, 2),
            'lift': lift_res,
            'lift_delta_fz_n': round(abs(dl_lift['z']) + abs(dr_lift['z']), 2),
            'payload_state': payload_feed.get('data') if payload_feed.get('available') else None,
            'holding_object_possible': True,
            'grasp_checked': False,
        }

    def _execute_place(self, task):
        cancel = task['cancelled']
        params = task['params']
        mode = params['place_mode']
        drop = params['drop_lift_m']
        if drop is None:
            with self.lock:
                drop = self.last_lift_delta_m

        lift_res = None
        with self.lock:
            task['motion_started'] = True
        if mode == 'contact' and drop and drop > 0:
            self._set_stage(task, 'lower_torso')
            lift_res = self.backend.lift_torso_by(-drop, cancel)
            if cancel.is_set():
                return {'cancelled': True, 'stage': 'lower_torso', 'lift': lift_res}
            with self.lock:
                self.last_lift_delta_m = 0.0
            self._set_stage(task, 'contact_place_and_release', completed='lower_torso')
        else:
            self._set_stage(task, 'release_hands')

        if mode == 'contact':
            place_res = self.backend.place_with_contact(task['id'], cancel)
        else:
            place_res = self.backend.release_hands(task['id'], cancel)

        if cancel.is_set():
            return {'cancelled': True, 'stage': task.get('stage'), 'lift': lift_res}

        with self.lock:
            task['release_completed'] = True
            task['holding_object_possible'] = False
        self._set_stage(task, 'completed', completed=task.get('stage'))
        return {
            'ok': True,
            'backend': self.backend.NAME,
            'place_mode': mode,
            'lift': lift_res,
            'motion_result': place_res,
            'release_completed': True,
            'holding_object_possible': False,
        }

    def _run(self, task):
        ident = task['id']
        action = task['action']
        status = 'error'
        result = {}
        confirmed_terminal = False
        try:
            if action == 'prepare':
                self._set_stage(task, 'prepare')
                with self.lock:
                    task['motion_started'] = True
                out = self.backend.prepare(ident, task['cancelled'])
                if task['cancelled'].is_set():
                    status, result = 'cancelled', {'cancelled': True, 'motion_result': out}
                else:
                    status, result = 'completed', {'ok': True, 'backend': self.backend.NAME, 'motion_result': out}
                confirmed_terminal = True
            elif action == 'pick':
                out = self._execute_pick(task)
                if task['cancelled'].is_set():
                    status = 'cancelled'
                    result = {
                        **out,
                        'stage': task.get('stage'),
                        'last_completed_stage': task.get('last_completed_stage'),
                        'holding_object_possible': task.get('holding_object_possible', False),
                        'release_completed': False,
                        'recovery_required': task.get('holding_object_possible', False),
                    }
                else:
                    status, result = 'completed', out
                confirmed_terminal = True
            elif action == 'place':
                out = self._execute_place(task)
                if task['cancelled'].is_set():
                    status = 'cancelled'
                    result = {
                        **out,
                        'holding_object_possible': True,
                        'release_completed': False,
                        'recovery_required': True,
                    }
                else:
                    status, result = 'completed', out
                confirmed_terminal = True
            elif action == 'release':
                self._set_stage(task, 'release_hands')
                with self.lock:
                    task['motion_started'] = True
                out = self.backend.release_hands(ident, task['cancelled'])
                if task['cancelled'].is_set():
                    status = 'cancelled'
                    result = {'cancelled': True, 'holding_object_possible': True, 'recovery_required': True}
                else:
                    status = 'completed'
                    result = {
                        'ok': True,
                        'backend': self.backend.NAME,
                        'steps': out,
                        'release_completed': True,
                        'holding_object_possible': False,
                    }
                confirmed_terminal = True
            elif action == 'move_joints':
                self._set_stage(task, 'move_joints')
                with self.lock:
                    task['motion_started'] = True
                p = task['params']
                out = self.backend.move_arm_joints(
                    p['arm'], p['joint_angles'], p['duration_s'], ident, task['cancelled']
                )
                if task['cancelled'].is_set():
                    status, result = 'cancelled', {'cancelled': True, 'arm': p['arm'], 'motion_result': out}
                else:
                    status = 'completed'
                    result = {
                        'ok': True,
                        'backend': self.backend.NAME,
                        'arm': p['arm'],
                        'joint_angles': p['joint_angles'],
                        'duration_s': p['duration_s'],
                        'motion_result': out,
                    }
                confirmed_terminal = True
        except Exception as exc:
            motion_started = task.get('motion_started', False)
            result = {
                'error': str(exc),
                'backend': self.backend.NAME,
                'stage': task.get('stage'),
                'last_completed_stage': task.get('last_completed_stage'),
                'holding_object_possible': task.get('holding_object_possible', False),
                'release_completed': task.get('release_completed', False),
                'recovery_required': task.get('holding_object_possible', False),
                'physical_outcome': 'unknown' if motion_started else 'no_motion',
            }
            if motion_started:
                try:
                    self.backend.stop_active()
                except Exception as stop_exc:
                    result['stop_error'] = str(stop_exc)
            else:
                confirmed_terminal = True
        finally:
            with self.lock:
                task['finished'] = True
                self.latest = {'status': status, 'action': action, 'action_id': ident, 'result': result}
                # Retain gate ownership on unconfirmed error until explicit stop/cancel succeeds.
                if confirmed_terminal and self.active is task:
                    self.active = None
                    self.gate.release(ident)
            self.notify(ident, status, result, self.NAME)
