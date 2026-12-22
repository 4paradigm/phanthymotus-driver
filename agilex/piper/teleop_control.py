"""PiPER Cartesian gamepad teleoperation (PR #937 aligned, dry-run + guarded CAN runtime).

Defaults to dry-run preview without opening CAN or sending motion commands.
Explicit `arm` shares the single PiperRuntime CAN handle, operation mutex,
motion permission gate, measured feedback freshness checks, and measured hold.
"""
from collections import deque
import json
import math
from pathlib import Path
import socket
import threading
from threading import Lock
import time
from time import monotonic_ns
import xml.etree.ElementTree as ET

import numpy as np

from common import teleop_contract as contract
from common.vendor_runtime import action_schema, tool

NAME = 'teleop_control'
AXES = ('lx', 'ly', 'rx', 'ry', 'dpad_x', 'dpad_y')
BUTTONS = tuple('cross circle triangle square l1 r1 l3 r3 options create ps'.split())
MAX_AGE = getattr(contract, 'MAX_GAMEPAD_AGE_NS', 150_000_000)

# Speed and slew defaults aligned with PR #937 desktop fine-positioning rates
# (150 ms watchdog = 7.5 missed frames at 50 Hz DualSense publish rate; real-PiPER
# dynamic response and physical workspace still require supervised site calibration).
DEFAULT_LIN_SPEED = 0.08     # m/s
DEFAULT_ANG_SPEED = 0.35     # rad/s
DEFAULT_BOOST_LIN = 0.16     # m/s
DEFAULT_BOOST_ANG = 0.65     # rad/s
MAX_LIN_SPEED = 0.20         # m/s
MAX_ANG_SPEED = 0.75         # rad/s
DEFAULT_LIN_ACCEL = 0.60     # m/s^2 slew limiter (<=270 ms ramp-down from boost)
DEFAULT_ANG_ACCEL = 2.00     # rad/s^2 slew limiter (<=325 ms ramp-down from boost)

# URDF-derived workspace guard defaults evaluated on the FK tip (configurable per site):
# - piper_description.urdf shoulder origin Z = 0.123 m; link2 + link3 + wrist + tip ~= 0.68 m
# - r_max_m = 0.54 m keeps ~20% margin inside full kinematic extension
# - r_min_m = 0.15 m keeps FK tip clear of the base column radius
# - z_min_m = 0.05 m provides a virtual tabletop clearance above base Z = 0
DEFAULT_Z_MIN_M = 0.05
DEFAULT_R_MIN_M = 0.15
DEFAULT_R_MAX_M = 0.54
DEFAULT_JOINT_MARGIN_DEG = 2.0
SINGULARITY_SIGMA_MIN = 0.035

# Hardware execution defaults (active only after explicit `arm`).
# Calibrated on Shanghai PiPER #018 (`can_a`, Jetson Orin NX, 2026-12-22):
# - speed_percent=5 crawled (~5 deg/s) and hit 3.0 deg tracking error after 7 ticks;
# - speed_percent=10 with 0.6 deg/tick ran 390 ticks (~19.5 s) before open-loop lag tripped 3.0 deg;
# - speed_percent=15 with bounded lead (1.5 deg) and 0.8 deg/tick keeps firmware responsive while
#   software linear/angular speeds and slew limits govern actual end-effector pace.
DEFAULT_HW_RATE_HZ = 20.0
DEFAULT_SPEED_PERCENT = 15
MAX_SPEED_PERCENT = 30
DEFAULT_MAX_HW_STEP_DEG = 0.8
DEFAULT_MAX_LEAD_DEG = 1.5
DEFAULT_MAX_TRACKING_ERR_DEG = 3.5
STALL_PROGRESS_DEG = 0.15
STALL_TIMEOUT_S = 0.45
DEFAULT_GRIPPER_TORQUE_NM = 0.5
RECENT_EVENTS_MAXLEN = 30

DAMPING = 0.025              # Base DLS damping; increases adaptively near singularities
MAX_STEP_RAD = 0.05          # Direction-preserving per-step joint clamp (~2.86 deg)
POS_PRIORITY_WEIGHT = np.array([1.0, 1.0, 1.0, 0.15, 0.15, 0.15], dtype=float)
MAX_CONSTRAINED_POS_ERR_M = 0.0015  # 1.5 mm stall threshold when locked joints block translation
SHOULDER_Z_M = 0.123         # joint1 Z origin from piper_description.urdf
TIP_OFFSET_Z_M = 0.1358      # link6 -> gripper tip from piper_description.urdf
DEFAULT_WORK_POSE_DEG = (0.0, 80.0, -75.0, 0.0, 40.0, 0.0)
URDF_PATH = Path(__file__).with_name('resource') / 'upstream' / 'piper_description.urdf'
FATAL_INPUT_STATES = frozenset(('ps_stop', 'disconnected', 'invalid_input', 'out_of_order', 'source_changed'))


def _clock_id():
    if hasattr(contract, 'host_clock_id'):
        return contract.host_clock_id()
    try:
        return Path('/proc/sys/kernel/random/boot_id').read_text().strip()
    except OSError:
        return 'host-' + socket.gethostname()


def _validate(frame, clock, now):
    if hasattr(contract, 'validate_gamepad_input'):
        return contract.validate_gamepad_input(frame, clock_id=clock, now_ns=now)
    # Main lacks #937's gamepad extension. Remove this fallback once it lands.
    contract._wire(frame)
    if frame.get('schema') != contract.COMMAND_SCHEMA or frame.get('kind') != 'gamepad':
        raise ValueError('invalid_gamepad_schema')
    contract._identity(frame, clock_id=clock)
    contract._fresh(frame['received_monotonic_ns'], now, MAX_AGE)
    contract._integer(frame.get('last_event_monotonic_ns'), 'last_event_monotonic_ns')
    for flag in ('active', 'connected', 'deadman_left', 'deadman_right', 'boost'):
        if type(frame.get(flag)) is not bool:
            raise ValueError('invalid_gamepad_flag')
    controls = contract.validate_controls(frame.get('controls'))
    axes, buttons = controls.get('axes', {}), controls.get('buttons', {})
    if set(axes) != {*AXES, 'l2', 'r2'} or any(
            not a['available'] or len(a['value']) != 1 for a in axes.values()):
        raise ValueError('invalid_gamepad_axes')
    if any(axes[k]['value'][0] < 0 for k in ('l2', 'r2')) or any(
            axes[k]['value'][0] not in (-1, 0, 1) for k in ('dpad_x', 'dpad_y')):
        raise ValueError('invalid_gamepad_range')
    if set(buttons) != set(BUTTONS) or any(
            not b['available'] or type(b.get('pressed')) is not bool for b in buttons.values()):
        raise ValueError('invalid_gamepad_buttons')
    return frame


def _rot_rpy(roll, pitch, yaw):
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ], dtype=float)


def _rot_axis(axis, angle):
    norm = float(np.linalg.norm(axis))
    a = axis / (norm or 1.0)
    c, s = math.cos(angle), math.sin(angle)
    skew = np.array([[0.0, -a[2], a[1]], [a[2], 0.0, -a[0]], [-a[1], a[0], 0.0]])
    return np.eye(3) + s * skew + (1.0 - c) * (skew @ skew)


def _exp_so3(rotvec):
    angle = float(np.linalg.norm(rotvec))
    return np.eye(3) if angle < 1e-12 else _rot_axis(rotvec / angle, angle)


def _log_so3(rot):
    tr = max(-1.0, min(1.0, (float(np.trace(rot)) - 1.0) * 0.5))
    theta = math.acos(tr)
    vec = np.array([rot[2, 1] - rot[1, 2], rot[0, 2] - rot[2, 0], rot[1, 0] - rot[0, 1]], dtype=float)
    return 0.5 * vec if theta < 1e-7 else (theta / (2.0 * math.sin(theta))) * vec


def _mat_to_rpy_deg(rot):
    pitch = math.asin(max(-1.0, min(1.0, -float(rot[2, 0]))))
    if abs(math.cos(pitch)) > 1e-6:
        roll = math.atan2(float(rot[2, 1]), float(rot[2, 2]))
        yaw = math.atan2(float(rot[1, 0]), float(rot[0, 0]))
    else:
        roll = 0.0
        yaw = math.atan2(-float(rot[0, 1]), float(rot[1, 1]))
    return [math.degrees(roll), math.degrees(pitch), math.degrees(yaw)]


def _slew_twist(current, target, dt, max_lin_accel, max_ang_accel):
    """Rate-limit Cartesian velocity changes smoothly (like PR #937's slew limiter)."""
    if dt <= 0.0:
        return tuple(current)
    max_dl = max_lin_accel * dt
    max_da = max_ang_accel * dt
    out = []
    for i, (cur, tgt) in enumerate(zip(current, target)):
        limit = max_dl if i < 3 else max_da
        delta = max(-limit, min(limit, tgt - cur))
        out.append(cur + delta)
    return tuple(out)


def _guard_workspace(pos, twist, *, z_min_m, r_min_m, r_max_m):
    """One-way velocity projection against floor, base cylinder, and reach sphere."""
    v = np.array(twist[:3], dtype=float)
    w = np.array(twist[3:], dtype=float)
    guards = []

    if pos[2] <= z_min_m and v[2] < 0.0:
        v[2] = 0.0
        guards.append('floor_guard')

    xy = pos[:2]
    r_xy = float(np.linalg.norm(xy))
    if r_xy <= r_min_m and r_xy > 1e-6:
        radial = xy / r_xy
        inward = float(np.dot(v[:2], radial))
        if inward < 0.0:
            v[:2] -= inward * radial
            guards.append('base_guard')

    rel = pos - np.array([0.0, 0.0, SHOULDER_Z_M])
    r_reach = float(np.linalg.norm(rel))
    if r_reach >= r_max_m and r_reach > 1e-6:
        outward_dir = rel / r_reach
        outward = float(np.dot(v, outward_dir))
        if outward > 0.0:
            v -= outward * outward_dir
            guards.append('reach_guard')

    return tuple(float(x) for x in (*v, *w)), guards


def _soft_bounds_rad(bounds_deg, margin_deg):
    soft = []
    for lo, hi in bounds_deg:
        margin = min(margin_deg, max(0.0, (hi - lo) / 4.0))
        soft.append((lo + margin, hi - margin))
    return np.radians([lo for lo, _ in soft]), np.radians([hi for _, hi in soft])


class _PiperKinematics:
    """Pure-NumPy 6-axis FK and damped least-squares differential IK from the official URDF."""

    def __init__(self, urdf_path=URDF_PATH, *, tip_offset_z_m=TIP_OFFSET_Z_M):
        root = ET.parse(urdf_path).getroot()
        joints = {j.attrib['name']: j for j in root.findall('joint')}
        self._chain = []
        for idx in range(1, 7):
            joint = joints[f'joint{idx}']
            origin = joint.find('origin')
            axis = joint.find('axis')
            xyz = np.fromstring(origin.attrib.get('xyz', '0 0 0'), sep=' ') if origin is not None else np.zeros(3)
            rpy = [float(v) for v in (origin.attrib.get('rpy', '0 0 0').split() if origin is not None else (0, 0, 0))]
            ax = np.fromstring(axis.attrib.get('xyz', '0 0 1'), sep=' ') if axis is not None else np.array([0., 0., 1.])
            tf = np.eye(4)
            tf[:3, :3] = _rot_rpy(*rpy)
            tf[:3, 3] = xyz
            self._chain.append((tf, ax))
        self._tip = np.eye(4)
        self._tip[:3, 3] = (0.0, 0.0, float(tip_offset_z_m))

    def fk_and_jacobian(self, q_rad):
        transform = np.eye(4)
        origins, axes = [], []
        for (tf, axis), angle in zip(self._chain, q_rad):
            transform = transform @ tf
            origins.append(transform[:3, 3].copy())
            axes.append((transform[:3, :3] @ axis).copy())
            rot = np.eye(4)
            rot[:3, :3] = _rot_axis(axis, float(angle))
            transform = transform @ rot
        tip = transform @ self._tip
        pos = tip[:3, 3]
        jac = np.empty((6, 6), dtype=float)
        for i in range(6):
            jac[:3, i] = np.cross(axes[i], pos - origins[i])
            jac[3:, i] = axes[i]
        return pos, tip[:3, :3], jac

    def step(self, q_rad, target_pos, target_rot, twist, dt, lo_rad, hi_rad, *, z_min_m, r_min_m, r_max_m):
        pos, rot, jac = self.fk_and_jacobian(q_rad)
        sigma_min = float(np.linalg.svd(jac, compute_uv=False)[-1])
        guarded_twist, guards = _guard_workspace(pos, twist, z_min_m=z_min_m, r_min_m=r_min_m, r_max_m=r_max_m)
        lam = DAMPING
        if sigma_min < SINGULARITY_SIGMA_MIN:
            # Adaptive DLS damping damps only the singular direction without stalling healthy axes.
            lam = DAMPING + (SINGULARITY_SIGMA_MIN - sigma_min) * 0.8
            guards.append('singularity_slowdown')
        if dt <= 0.0 or not any(guarded_twist):
            return q_rad, pos, rot, pos.copy(), rot.copy(), guarded_twist, guards, [], sigma_min
        # Sync target on workspace boundaries so no windup accumulates against blocked axes.
        if any(g in guards for g in ('floor_guard', 'base_guard', 'reach_guard')):
            target_pos, target_rot = pos.copy(), rot.copy()
        next_tgt_pos = target_pos + np.asarray(guarded_twist[:3], dtype=float) * dt
        next_tgt_rot = _exp_so3(np.asarray(guarded_twist[3:], dtype=float) * dt) @ target_rot

        q_cur = q_rad.copy()
        limited_set = set()
        for _ in range(3):
            p_cur, r_cur, j_cur = self.fk_and_jacobian(q_cur)
            err = np.concatenate((next_tgt_pos - p_cur, _log_so3(next_tgt_rot @ r_cur.T)))
            if float(np.linalg.norm(err[:3])) < 1e-4 and float(np.linalg.norm(err[3:])) < 1e-3:
                break
            free = np.ones(6, dtype=bool)
            dq = np.zeros(6, dtype=float)
            # Active-set projection: lock limit-bound joints and solve position-priority over remaining joints.
            for _as in range(4):
                idx = np.flatnonzero(free)
                if len(idx) < 3:
                    dq = np.zeros(6, dtype=float)
                    break
                j_sub = j_cur[:, idx]
                if len(idx) < 6:
                    j_w = j_sub * POS_PRIORITY_WEIGHT[:, None]
                    e_w = err * POS_PRIORITY_WEIGHT
                else:
                    j_w = j_sub
                    e_w = err
                dq_sub = j_w.T @ np.linalg.solve(j_w @ j_w.T + (lam * lam) * np.eye(6), e_w)
                dq = np.zeros(6, dtype=float)
                dq[idx] = dq_sub
                largest = float(np.max(np.abs(dq)))
                if largest > MAX_STEP_RAD:
                    dq *= MAX_STEP_RAD / largest
                q_raw = q_cur + dq
                viol = [int(i) for i in idx if q_raw[i] < lo_rad[i] - 1e-6 or q_raw[i] > hi_rad[i] + 1e-6]
                if not viol:
                    break
                for i in viol:
                    free[i] = False
                    limited_set.add(f'J{i + 1}')
            else:
                dq = np.zeros(6, dtype=float)
            q_cur = np.clip(q_cur + dq, lo_rad, hi_rad)

        new_pos, new_rot, _ = self.fk_and_jacobian(q_cur)
        limited = sorted(limited_set)
        if limited:
            guards.append('joint_limit_guard')
            if float(np.linalg.norm(next_tgt_pos - new_pos)) > MAX_CONSTRAINED_POS_ERR_M:
                # Translation cannot be preserved within 1.5 mm -> stall cleanly with zero windup.
                return q_rad, pos, rot, pos.copy(), rot.copy(), (0.0,) * 6, guards, limited, sigma_min
            # Sync target rotation so yielded wrist angle never accumulates windup.
            next_tgt_rot = new_rot.copy()
        # Prevent pure wrist rotation from dipping below the virtual tabletop when already near floor.
        if new_pos[2] < z_min_m - 1e-4 and new_pos[2] < pos[2]:
            if 'floor_guard' not in guards:
                guards.append('floor_guard')
            return q_rad, pos, rot, pos.copy(), rot.copy(), (0.0,) * 6, guards, limited, sigma_min
        return q_cur, new_pos, new_rot, next_tgt_pos, next_tgt_rot, guarded_twist, guards, limited, sigma_min


def compute_twist(axes, *, boost_active, linear_speed=DEFAULT_LIN_SPEED,
                  angular_speed=DEFAULT_ANG_SPEED, boost_linear=DEFAULT_BOOST_LIN,
                  boost_angular=DEFAULT_BOOST_ANG):
    """Map PR #937 gamepad axes into a clamped base-frame 6-DoF Cartesian velocity."""
    lin_ceiling = min(boost_linear, MAX_LIN_SPEED)
    ang_ceiling = min(boost_angular, MAX_ANG_SPEED)
    lin_scale = min(boost_linear if boost_active else linear_speed, lin_ceiling)
    ang_scale = min(boost_angular if boost_active else angular_speed, ang_ceiling)
    clamp = lambda value, limit: max(-limit, min(limit, float(value)))
    return (
        clamp(axes['ly'] * lin_scale, lin_ceiling),
        clamp(-axes['lx'] * lin_scale, lin_ceiling),
        clamp((axes['r2'] - axes['l2']) * lin_scale, lin_ceiling),
        clamp(axes['dpad_x'] * ang_scale, ang_ceiling),
        clamp(axes['ry'] * ang_scale, ang_ceiling),
        clamp(axes['rx'] * ang_scale, ang_ceiling),
    )


def _cfg_num(cfg, key, default, low, high, *, integer=False):
    value = cfg.get(key, default)
    if (type(value) is bool or not isinstance(value, (int, float))
            or not math.isfinite(value) or (integer and type(value) is not int)):
        raise ValueError(f'{key} must be a finite {"integer" if integer else "number"}')
    if not low <= value <= high:
        raise ValueError(f'{key} must be in [{low}, {high}]')
    return int(value) if integer else float(value)


def _cfg_bool(cfg, key, default=False):
    value = cfg.get(key, default)
    if type(value) is not bool:
        raise ValueError(f'{key} must be a boolean')
    return value


class TeleopControl:
    def __init__(self, ros2, config, runtime=None):
        self.ros = ros2
        self.runtime = runtime
        self.lock = Lock()
        self._hw_lifecycle = threading.RLock()
        self._hw_cancel = threading.Event()
        self._hw_thread = None
        self.clock = _clock_id()
        self.bounds = config.get('joint_limits_deg')
        self.grip = config.get('gripper_limits_mm', [0, 70])
        cfg = config.get('teleop_control') or {}
        if not isinstance(cfg, dict):
            raise ValueError('teleop_control config must be a mapping')
        side = str(cfg.get('deadman_side', 'any')).strip().lower()
        if side not in ('any', 'left', 'right'):
            raise ValueError("deadman_side must be 'any', 'left', or 'right'")
        self.deadman_side = side
        self.tip_offset_z_m = _cfg_num(cfg, 'tip_offset_z_m', TIP_OFFSET_Z_M, 0.0, 0.30)
        self.lin_speed = _cfg_num(cfg, 'linear_speed_m_s', DEFAULT_LIN_SPEED, 0.01, MAX_LIN_SPEED)
        self.ang_speed = _cfg_num(cfg, 'angular_speed_rad_s', DEFAULT_ANG_SPEED, 0.05, MAX_ANG_SPEED)
        self.boost_lin = _cfg_num(cfg, 'boost_linear_m_s', DEFAULT_BOOST_LIN, self.lin_speed, MAX_LIN_SPEED)
        self.boost_ang = _cfg_num(cfg, 'boost_angular_rad_s', DEFAULT_BOOST_ANG, self.ang_speed, MAX_ANG_SPEED)
        self.lin_accel = _cfg_num(cfg, 'max_linear_accel_m_s2', DEFAULT_LIN_ACCEL, 0.05, 5.0)
        self.ang_accel = _cfg_num(cfg, 'max_angular_accel_rad_s2', DEFAULT_ANG_ACCEL, 0.2, 10.0)
        self.hardware_rate_hz = _cfg_num(cfg, 'hardware_rate_hz', DEFAULT_HW_RATE_HZ, 5.0, 50.0)
        self.speed_percent = _cfg_num(cfg, 'speed_percent', DEFAULT_SPEED_PERCENT, 1, MAX_SPEED_PERCENT, integer=True)
        self.max_hw_step_deg = _cfg_num(cfg, 'max_hardware_step_deg', DEFAULT_MAX_HW_STEP_DEG, 0.1, 5.0)
        self.max_lead_deg = _cfg_num(cfg, 'max_lead_deg', DEFAULT_MAX_LEAD_DEG, 0.2, 5.0)
        self.max_tracking_err_deg = _cfg_num(cfg, 'max_tracking_error_deg', DEFAULT_MAX_TRACKING_ERR_DEG, 0.5, 20.0)
        self.hardware_gripper_enabled = _cfg_bool(cfg, 'hardware_gripper_enabled', False)
        self.gripper_torque_nm = _cfg_num(cfg, 'gripper_torque_nm', DEFAULT_GRIPPER_TORQUE_NM, 0.05, 1.0)
        ws = cfg.get('workspace') or {}
        if not isinstance(ws, dict):
            raise ValueError('teleop_control.workspace must be a mapping')
        self.z_min_m = _cfg_num(ws, 'z_min_m', DEFAULT_Z_MIN_M, -0.2, 0.5)
        self.r_min_m = _cfg_num(ws, 'r_min_m', DEFAULT_R_MIN_M, 0.0, 0.4)
        self.r_max_m = _cfg_num(ws, 'r_max_m', DEFAULT_R_MAX_M, self.r_min_m + 0.05, 0.70)
        self.joint_margin_deg = _cfg_num(ws, 'joint_margin_deg', DEFAULT_JOINT_MARGIN_DEG, 0.0, 20.0)
        self._kin = _PiperKinematics(tip_offset_z_m=self.tip_offset_z_m) if self.bounds else None
        if self.bounds:
            self._lo_rad, self._hi_rad = _soft_bounds_rad(self.bounds, self.joint_margin_deg)
        else:
            self._lo_rad = self._hi_rad = None
        self.node = None
        self.width = float(self.grip[0])
        self.gripper_closed = True
        self._hw_state = 'disarmed'
        self._hw_reason = None
        self._hw_hold_submitted = False
        self._hw_hold_error = None
        self._hw_applied = 0
        self._hw_tracking_err_deg = 0.0
        self._hw_max_tracking_err_deg = 0.0
        self._hw_target_twist = (0.0,) * 6
        self._hw_pending_gripper = None
        self._events = deque(maxlen=RECENT_EVENTS_MAXLEN)
        self._reset(reset_gripper=True)

    def _record_event(self, kind, detail=None):
        entry = {'ts_ms': int(time.time() * 1000), 'event': kind}
        if detail is not None:
            entry['detail'] = str(detail)[:200]
        self._events.append(entry)
        suffix = f' {entry["detail"]}' if 'detail' in entry else ''
        print(f'[teleop_control] {kind}{suffix}', flush=True)

    def _home_joints_deg(self):
        return [min(hi, max(lo, home)) for (lo, hi), home in zip(self.bounds or (), DEFAULT_WORK_POSE_DEG)]

    def _pose_from_joints(self, joints_deg):
        if self._kin is None or len(joints_deg) != 6:
            return [0.0] * 6, 0.0, np.zeros(3), np.eye(3)
        pos, rot, jac = self._kin.fk_and_jacobian(np.radians(joints_deg))
        sigma_min = float(np.linalg.svd(jac, compute_uv=False)[-1])
        pose = [round(float(v) * 1000.0, 2) for v in pos] + [round(v, 2) for v in _mat_to_rpy_deg(rot)]
        return pose, sigma_min, pos.copy(), rot.copy()

    def _sync_target(self):
        self.pose, self.manipulability, self._target_pos, self._target_rot = self._pose_from_joints(self.joints)

    def _reset(self, *, reset_gripper=False):
        self.topic = self.source = self.stamp = None
        self.seq = -1
        self.input_state = 'idle'
        self.input_error = None
        self.released = False
        self.boost_toggled = False
        self.boost_active = False
        self.twist = (0.0,) * 6
        self._hw_target_twist = (0.0,) * 6
        self._hw_pending_gripper = None
        self.guards = []
        self.limited_joints = []
        self.prev_buttons = dict.fromkeys(BUTTONS, False)
        self.joints = self._home_joints_deg()
        self._sync_target()
        if reset_gripper:
            self.width = float(self.grip[0])
            self.gripper_closed = True

    def get_tool(self):
        schema = action_schema({
            'start': (['input_topic'], 'Bind PR #937 gamepad (dry-run preview only; never opens CAN)'),
            'arm': (['workspace_clear', 'take_control'], 'Enable guarded real-arm CAN teleoperation on shared PiperRuntime'),
            'disarm': ([], 'Stop hardware teleoperation and submit measured-pose hold'),
            'info': ([], 'Read joints, Cartesian pose, guards, hardware state, gripper, and input health'),
            'stop': ([], 'Disarm, unbind gamepad, and clear stop_unconfirmed after inspection'),
        }, {
            'input_topic': {'type': 'string', 'description': 'Connected gamepad topic'},
            'workspace_clear': {'type': 'boolean', 'enum': [False, True], 'default': False,
                                'description': 'Confirm the physical workspace is clear before arming'},
            'take_control': {'type': 'boolean', 'enum': [False, True], 'default': False,
                             'description': 'Confirm exclusive operator control of the arm'},
        })
        schema.update({
            'additionalProperties': False,
            'x-resource': 'arm',
            'x-is-dangerous': True,
            'x-hooks': {h: {'action': 'disarm'} for h in ('on_interrupt_motion', 'on_interrupt_all')},
        })
        result = tool(NAME, 'actuator',
                      'PR #937 Cartesian gamepad teleoperation (dry-run by default; explicit arm for guarded CAN control).',
                      schema, topic_in=[{'format': 'data/teleop-gamepad'}])
        result['title'] = 'Teleop Control'
        return result

    def start(self):
        # Bundle startup must not subscribe or open CAN before the canvas binds a topic.
        pass

    def _bind(self, topic):
        if not isinstance(topic, str) or not topic.strip():
            raise ValueError('Connect one gamepad input topic first.')
        if self.node is not None:
            if self.topic == topic:
                return
            raise RuntimeError('Stop before rebinding the gamepad.')
        if not self.bounds or len(self.bounds) != 6 or not self.ros or self.ros.ctx_core is None:
            raise RuntimeError('Preview requires 6-axis joint_limits_deg and Core ROS context.')
        from rclpy.node import Node
        from rclpy.qos import qos_profile_sensor_data
        from std_msgs.msg import String

        node = Node('piper_gamepad_preview', context=self.ros.ctx_core)
        try:
            node.create_subscription(String, topic, lambda msg: self._receive(node, msg.data),
                                     qos_profile_sensor_data)
            self.ros.executor_core.add_node(node)
        except Exception:
            node.destroy_node()
            raise
        self.node, self.topic, self.input_state, self.input_error = node, topic, 'waiting', None

    def _check_hw_active(self):
        if self._hw_cancel.is_set() or (self.runtime is not None and self.runtime.cancel.is_set()):
            raise RuntimeError('Teleop hardware session cancelled.')
        self.runtime.require_motion_permission()
        if self.runtime.driver is not None:
            self.runtime.driver._check_cancelled()

    def _arm(self, args):
        from agilex.piper.runtime import confirm
        confirm(args, 'workspace_clear')
        confirm(args, 'take_control')
        with self._hw_lifecycle:
            if self.runtime is None:
                raise RuntimeError('No PiperRuntime is attached; hardware teleoperation is unavailable.')
            with self.lock:
                if self._hw_state == 'stop_unconfirmed':
                    raise RuntimeError('Previous hardware stop was unconfirmed; inspect the robot and call stop first.')
                if not self.topic:
                    raise RuntimeError('Connect and start a gamepad input_topic before arming.')
                if self._hw_thread is not None and self._hw_thread.is_alive():
                    raise RuntimeError('Hardware teleoperation is already active.')
            self.runtime.require_motion_permission()
            if self.runtime.gate.locked():
                raise RuntimeError(f'Arm is currently busy with {self.runtime.active_card or "another operation"}.')
            with self.lock:
                if self.input_state == 'preview':
                    self._block('release_required')
                self._hw_cancel.clear()
                self._hw_state = 'arming'
                self._hw_reason = None
                self._hw_hold_submitted = False
                self._hw_hold_error = None
                self._hw_applied = 0
                self._hw_tracking_err_deg = 0.0
                self._hw_max_tracking_err_deg = 0.0
                self._hw_pending_gripper = None
                self._hw_target_twist = (0.0,) * 6
                self._record_event(
                    'arm_requested',
                    f'speed={self.speed_percent}% step={self.max_hw_step_deg}deg '
                    f'lead={self.max_lead_deg}deg max_err={self.max_tracking_err_deg}deg',
                )
            thread = threading.Thread(target=self._hw_run, name='piper_teleop_hw', daemon=True)
            self._hw_thread = thread
            thread.start()
            return self._snapshot_info()

    def disarm(self):
        with self._hw_lifecycle:
            self._hw_cancel.set()
            thread = self._hw_thread
        if thread is not None and thread is not threading.current_thread():
            thread.join(timeout=2.0)
        return self._snapshot_info()

    def _hw_run(self):
        from agilex.piper.intent_motion import checked_state
        from agilex.piper.user_motion import require_controller_idle, send_target

        terminal = {'state': 'disarmed', 'reason': 'disarmed', 'hold_submitted': False, 'hold_error': None}
        try:
            with self.runtime.operation(NAME, 'stream'):
                self._check_hw_active()
                driver = self.runtime.connected(cancel_event=self.runtime.cancel)
                initial = checked_state(driver, ready=True)
                require_controller_idle(driver)
                terminal = self._hw_stream(driver, initial, checked_state, send_target)
        except Exception as exc:
            terminal = {'state': 'disarmed', 'reason': str(exc), 'hold_submitted': False, 'hold_error': None}
            with self.lock:
                self._record_event('hw_fault', str(exc))
        with self.lock:
            self._hw_state = terminal['state']
            self._hw_reason = terminal['reason']
            self._hw_hold_submitted = terminal['hold_submitted']
            self._hw_hold_error = terminal['hold_error']
            self.twist = (0.0,) * 6
            self._hw_target_twist = (0.0,) * 6
            self._hw_pending_gripper = None

    def _hw_stream(self, driver, initial, checked_state, send_target):
        bounds = driver.joint_bounds_deg()
        lo_rad, hi_rad = _soft_bounds_rad(bounds, self.joint_margin_deg)
        hard_lo = [lo for lo, _ in bounds]
        hard_hi = [hi for _, hi in bounds]
        period = 1.0 / self.hardware_rate_hz

        with self.lock:
            self.joints = list(initial.joints_deg)
            self._sync_target()
            self.twist = (0.0,) * 6
            self._hw_state = 'armed'
            self._record_event('armed', f'joints={[round(v, 2) for v in initial.joints_deg]}')

        attempted = False
        needs_release_hold = False
        last_target = None
        progress_joints = None
        progress_at = None
        last_log_at = 0.0
        last_guards_logged = ()
        reason = 'disarmed'

        def mark_attempted():
            nonlocal attempted
            self._check_hw_active()
            attempted = True

        try:
            while not self._hw_cancel.is_set():
                tick_start = time.monotonic()
                self._check_hw_active()
                measured = checked_state(driver, ready=True)

                with self.lock:
                    now_ns = monotonic_ns()
                    if self.stamp is not None and (now_ns - self.stamp) > MAX_AGE:
                        self._block('stale')
                    card_state = self.input_state
                    target_twist = self._hw_target_twist
                    pending_grip = self._hw_pending_gripper
                    self._hw_pending_gripper = None

                if card_state in FATAL_INPUT_STATES:
                    reason = card_state
                    break
                if card_state == 'stale' and attempted:
                    reason = 'stale'
                    break

                if card_state == 'preview':
                    if last_target is None:
                        with self.lock:
                            self.joints = list(measured.joints_deg)
                            self._sync_target()
                            self.twist = (0.0,) * 6
                            self._record_event('streaming_start', f'joints={[round(v, 2) for v in measured.joints_deg]}')
                        last_target = tuple(round(float(v), 3) for v in measured.joints_deg)
                        progress_joints = tuple(measured.joints_deg)
                        progress_at = tick_start
                    else:
                        errs = [abs(t - m) for t, m in zip(last_target, measured.joints_deg)]
                        max_err = max(errs)
                        max_idx = errs.index(max_err)
                        with self.lock:
                            self._hw_tracking_err_deg = max_err
                            if max_err > self._hw_max_tracking_err_deg:
                                self._hw_max_tracking_err_deg = max_err
                        if max_err > self.max_tracking_err_deg:
                            detail = (f'J{max_idx + 1} target={last_target[max_idx]:.2f} '
                                      f'measured={measured.joints_deg[max_idx]:.2f} err={max_err:.2f}deg')
                            with self.lock:
                                self._record_event('diverged', detail)
                            raise RuntimeError(f'Measured joints diverged from teleop tracking target ({detail}).')
                        if progress_joints is None or any(
                                abs(m - p) >= STALL_PROGRESS_DEG
                                for m, p in zip(measured.joints_deg, progress_joints)):
                            progress_joints = tuple(measured.joints_deg)
                            progress_at = tick_start

                    with self.lock:
                        slewed = _slew_twist(self.twist, target_twist, period, self.lin_accel, self.ang_accel)
                        q_next, pos, rot, tgt_pos, tgt_rot, applied, guards, limited, sigma_min = self._kin.step(
                            np.radians(last_target), self._target_pos, self._target_rot, slewed, period,
                            lo_rad, hi_rad,
                            z_min_m=self.z_min_m, r_min_m=self.r_min_m, r_max_m=self.r_max_m,
                        )
                        q_deg = [float(v) for v in np.degrees(q_next)]
                        clamped = tuple(
                            round(
                                min(
                                    h_hi,
                                    max(
                                        h_lo,
                                        max(m - self.max_lead_deg, min(m + self.max_lead_deg,
                                            max(prev - self.max_hw_step_deg, min(prev + self.max_hw_step_deg, q)))),
                                    ),
                                ),
                                3,
                            )
                            for q, prev, m, h_lo, h_hi in zip(q_deg, last_target, measured.joints_deg, hard_lo, hard_hi)
                        )
                        if any(abs(c - q) > 1e-3 for c, q in zip(clamped, q_deg)):
                            pos, rot, _ = self._kin.fk_and_jacobian(np.radians(clamped))
                            tgt_pos, tgt_rot = pos.copy(), rot.copy()
                        self._target_pos, self._target_rot = tgt_pos, tgt_rot
                        self.twist = applied
                        self.guards = guards
                        self.limited_joints = limited
                        self.manipulability = sigma_min
                        self.joints = list(clamped)
                        self.pose = [round(float(v) * 1000.0, 2) for v in pos] + [round(v, 2) for v in _mat_to_rpy_deg(rot)]
                        guards_key = (tuple(guards), tuple(limited))
                        if guards_key != last_guards_logged:
                            last_guards_logged = guards_key
                            if guards:
                                self._record_event('guards', f'guards={guards} limited={limited}')

                    lead_errs = [abs(c - m) for c, m in zip(clamped, measured.joints_deg)]
                    max_lead_err = max(lead_errs)
                    if (progress_at is not None
                            and max_lead_err >= min(self.max_lead_deg * 0.7, 0.5)
                            and (tick_start - progress_at) >= STALL_TIMEOUT_S):
                        idx = lead_errs.index(max_lead_err)
                        detail = (f'stalled J{idx + 1} target={clamped[idx]:.2f} '
                                  f'measured={measured.joints_deg[idx]:.2f} err={max_lead_err:.2f}deg')
                        with self.lock:
                            self._record_event('diverged', detail)
                        raise RuntimeError(f'Measured joints diverged from teleop tracking target ({detail}).')

                    if clamped != last_target:
                        send_target(driver, clamped, self.speed_percent, 'joints', self._check_hw_active,
                                    on_submission=mark_attempted, on_target_submission=self._check_hw_active)
                        last_target = clamped
                        needs_release_hold = True
                        with self.lock:
                            self._hw_applied += 1
                            self._hw_state = 'streaming'
                            if tick_start - last_log_at >= 1.0:
                                last_log_at = tick_start
                                self._record_event(
                                    'stream',
                                    f'frames={self._hw_applied} joints={[round(v, 1) for v in measured.joints_deg]} '
                                    f'pose={[round(v, 1) for v in self.pose[:3]]} '
                                    f'err={self._hw_tracking_err_deg:.2f}deg max_err={self._hw_max_tracking_err_deg:.2f}deg '
                                    f'guards={guards}',
                                )
                    else:
                        with self.lock:
                            self._hw_state = 'streaming'

                    if pending_grip is not None and self.hardware_gripper_enabled:
                        driver.command_gripper(
                            pending_grip, self.gripper_torque_nm,
                            require_enabled=True, require_permission=self._check_hw_active,
                        )
                        with self.lock:
                            self._record_event('gripper_cmd', f'width_mm={pending_grip:.1f}')
                else:
                    if needs_release_hold:
                        send_target(driver, measured.joints_deg, self.speed_percent, 'joints',
                                    self._check_hw_active, hold=True)
                        needs_release_hold = False
                        with self.lock:
                            self._record_event('release_hold', f'joints={[round(v, 2) for v in measured.joints_deg]}')
                    last_target = None
                    progress_joints = None
                    progress_at = None
                    last_guards_logged = ()
                    with self.lock:
                        self.joints = list(measured.joints_deg)
                        self._sync_target()
                        self.twist = (0.0,) * 6
                        self.guards = []
                        self.limited_joints = []
                        self._hw_tracking_err_deg = 0.0
                        self._hw_state = 'armed'

                remaining = period - (time.monotonic() - tick_start)
                if remaining > 0:
                    self._hw_cancel.wait(remaining)
        except Exception as exc:
            reason = str(exc)

        with self.lock:
            self._hw_state = 'disarming'
            self._record_event(
                'disarming',
                f'reason={reason} frames={self._hw_applied} max_err={self._hw_max_tracking_err_deg:.2f}deg',
            )
        if attempted:
            def require_hold_owner():
                if self.runtime.active_card != NAME or self.runtime.driver is not driver:
                    raise RuntimeError('Teleop no longer owns the arm.')

            try:
                hold_pose = checked_state(driver, ready=True).joints_deg
                send_target(driver, hold_pose, self.speed_percent, 'joints', require_hold_owner, hold=True)
                with self.lock:
                    self._record_event('hold_ok', f'joints={[round(v, 2) for v in hold_pose]}')
            except Exception as exc:
                with self.lock:
                    self._record_event('hold_failed', str(exc))
                return {'state': 'stop_unconfirmed', 'reason': reason, 'hold_submitted': False, 'hold_error': str(exc)}
        return {'state': 'disarmed', 'reason': reason, 'hold_submitted': attempted, 'hold_error': None}

    def stop(self):
        with self.lock:
            was_unconfirmed = self._hw_state == 'stop_unconfirmed'
        self.disarm()
        with self.lock:
            node, self.node = self.node, None
            self._reset(reset_gripper=False)
            if was_unconfirmed and (self._hw_thread is None or not self._hw_thread.is_alive()):
                self._hw_state = 'disarmed'
                self._hw_hold_error = None
        if node is not None:
            try:
                self.ros.executor_core.remove_node(node)
            finally:
                node.destroy_node()

    def _block(self, reason, *, error=None):
        prev_state = self.input_state
        self.input_state = reason
        self.input_error = None if error is None else str(error)[:160]
        self.released = False
        self.boost_active = False
        self.twist = (0.0,) * 6
        self._hw_target_twist = (0.0,) * 6
        self.guards = []
        self.limited_joints = []
        self._sync_target()
        if reason == 'ps_stop':
            self.boost_toggled = False
        if reason in FATAL_INPUT_STATES or (reason == 'stale' and prev_state != 'stale'):
            self._record_event(f'input_{reason}', self.input_error)

    def _deadman_held(self, frame):
        if self.deadman_side == 'left':
            return frame['deadman_left']
        if self.deadman_side == 'right':
            return frame['deadman_right']
        return frame['deadman_left'] or frame['deadman_right']

    def _receive(self, node, raw):
        with self.lock:
            if self.node is None or node is not self.node:
                return
            now = monotonic_ns()
            try:
                if not isinstance(raw, str) or len(raw.encode('utf-8')) > contract.MAX_WIRE_BYTES:
                    raise ValueError('oversize')
                frame = _validate(json.loads(raw), self.clock, now)
            except (ValueError, TypeError, OverflowError, RecursionError) as exc:
                return self._block('invalid_input', error=exc)
            source = tuple(frame[k] for k in ('instance_id', 'device_id', 'connection_epoch', 'space_epoch'))
            if self.source is not None and source != self.source:
                return self._block('source_changed')
            stamp = frame['received_monotonic_ns']
            if frame['sequence'] <= self.seq or (self.stamp is not None and stamp <= self.stamp):
                return self._block('out_of_order')
            if self.stamp is not None and now - self.stamp > MAX_AGE:
                self._block('stale')
            previous = self.stamp
            self.source, self.seq, self.stamp = source, frame['sequence'], stamp
            self.input_error = None
            if not frame['connected']:
                return self._block('disconnected')
            curr_buttons = {k: b['pressed'] for k, b in frame['controls']['buttons'].items()}
            prev_buttons = self.prev_buttons
            self.prev_buttons = curr_buttons
            if curr_buttons['ps']:
                return self._block('ps_stop')
            held = self._deadman_held(frame)
            if not held and not frame['active']:
                self.input_state, self.released, self.twist, self._hw_target_twist = 'ready', True, (0.0,) * 6, (0.0,) * 6
                self.guards, self.limited_joints, self.boost_active = [], [], False
                if self._hw_state not in ('armed', 'streaming', 'disarming'):
                    self._sync_target()
                return
            if not held:
                self.input_state, self.twist, self._hw_target_twist = 'ready', (0.0,) * 6, (0.0,) * 6
                self.guards, self.limited_joints, self.boost_active = [], [], False
                if self._hw_state not in ('armed', 'streaming', 'disarming'):
                    self._sync_target()
                if self.released:
                    return
                return self._block('release_required')
            if not self.released or not frame['active']:
                return self._block('release_required')

            if curr_buttons['triangle'] and not prev_buttons.get('triangle', False):
                self.boost_toggled = not self.boost_toggled
            self.boost_active = bool(frame['boost'] or self.boost_toggled)

            gripper_changed = False
            if curr_buttons['circle'] and not prev_buttons.get('circle', False):
                self.width, self.gripper_closed, gripper_changed = float(self.grip[1]), False, True
            elif curr_buttons['square'] and not prev_buttons.get('square', False):
                self.width, self.gripper_closed, gripper_changed = float(self.grip[0]), True, True
            elif curr_buttons['cross'] and not prev_buttons.get('cross', False):
                self.gripper_closed = not self.gripper_closed
                self.width, gripper_changed = float(self.grip[0] if self.gripper_closed else self.grip[1]), True

            axes = {k: a['value'][0] for k, a in frame['controls']['axes'].items()}
            target_twist = compute_twist(
                axes,
                boost_active=self.boost_active,
                linear_speed=self.lin_speed,
                angular_speed=self.ang_speed,
                boost_linear=self.boost_lin,
                boost_angular=self.boost_ang,
            )

            if self._hw_state == 'disarming':
                self._hw_target_twist = (0.0,) * 6
                return

            # Hardware mode: keep ROS callback strictly non-blocking; 20Hz worker performs IK & CAN writes.
            if self._hw_state in ('arming', 'armed', 'streaming'):
                self._hw_target_twist = target_twist
                if gripper_changed and self.hardware_gripper_enabled:
                    self._hw_pending_gripper = self.width
                self.input_state = 'preview'
                return

            # Dry-run simulation mode: integrate locally without any hardware access.
            dt = min((stamp - previous) / 1e9, MAX_AGE / 1e9) if self.input_state == 'preview' else 0.0
            slewed = _slew_twist(self.twist, target_twist, dt, self.lin_accel, self.ang_accel)
            q_next, pos, rot, tgt_pos, tgt_rot, applied, guards, limited, sigma_min = self._kin.step(
                np.radians(self.joints), self._target_pos, self._target_rot, slewed, dt,
                self._lo_rad, self._hi_rad,
                z_min_m=self.z_min_m, r_min_m=self.r_min_m, r_max_m=self.r_max_m,
            )
            self._target_pos, self._target_rot = tgt_pos, tgt_rot
            self.twist = applied
            self.guards = guards
            self.limited_joints = limited
            self.manipulability = sigma_min
            self.joints = [float(v) for v in np.degrees(q_next)]
            self.pose = [round(float(v) * 1000.0, 2) for v in pos] + [round(v, 2) for v in _mat_to_rpy_deg(rot)]
            self.input_state = 'preview'

    def _snapshot_info(self):
        with self.lock:
            age = None if self.stamp is None else monotonic_ns() - self.stamp
            stale = age is not None and age > MAX_AGE and self.node is not None
            input_state = 'stale' if stale else self.input_state
            hw_live = self._hw_state in ('arming', 'armed', 'streaming', 'disarming')
            return {
                'state': 'ready' if self.node is not None else 'idle',
                'input_state': input_state,
                'input_error': self.input_error,
                'dry_run': not hw_live,
                'hardware_state': self._hw_state,
                'hardware_reason': self._hw_reason,
                'applied_frames': self._hw_applied,
                'tracking_error_deg': round(self._hw_tracking_err_deg, 3),
                'max_tracking_error_seen_deg': round(self._hw_max_tracking_err_deg, 3),
                'hold_submitted': self._hw_hold_submitted,
                'hold_error': self._hw_hold_error,
                'mode': 'cartesian',
                'deadman_side': self.deadman_side,
                'input_topic': self.topic,
                'age_ms': None if age is None else age / 1e6,
                'boost_active': self.boost_active,
                'gripper_closed': self.gripper_closed,
                'twist': [0.0] * 6 if stale else [round(v, 4) for v in self.twist],
                'guards': [] if stale else list(self.guards),
                'limited_joints': [] if stale else list(self.limited_joints),
                'manipulability': round(self.manipulability, 4),
                'workspace': {'z_min_mm': round(self.z_min_m * 1000, 1),
                              'r_min_mm': round(self.r_min_m * 1000, 1),
                              'r_max_mm': round(self.r_max_m * 1000, 1)},
                'simulated_joints_deg': self.joints.copy(),
                'simulated_pose_mm_deg': self.pose.copy(),
                'simulated_gripper_mm': self.width,
                'recent_events': list(self._events),
            }

    def dispatch(self, action, args):
        allowed = {
            'start': {'input_topic'},
            'arm': {'workspace_clear', 'take_control'},
            'disarm': set(),
            'info': set(),
            'stop': set(),
        }
        if action not in allowed:
            raise ValueError('Unsupported teleop_control action')
        # Agent Core injects canvas-wired `input_topic` on every action call, not only `start`.
        extra = set(args) - allowed[action] - {'_tool_name', 'action', 'instance_id', 'input_topic'}
        if extra:
            raise ValueError(f'Unsupported parameter(s) for teleop_control {action}: {sorted(extra)}')
        if action == 'stop':
            self.stop()
            with self.lock:
                return {'state': 'idle', 'input_state': 'idle', 'dry_run': True,
                        'hardware_state': self._hw_state, 'hold_error': self._hw_hold_error}
        if action == 'arm':
            return self._arm(args)
        if action == 'disarm':
            return self.disarm()
        if action == 'start':
            with self.lock:
                self._bind(args.get('input_topic'))
        return self._snapshot_info()
