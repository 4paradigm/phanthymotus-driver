"""PiPER Cartesian gamepad preview (PR #937 aligned, dry run only).

Deliberately has no arm runtime, CAN access, or motion command publisher.
Uses pure-NumPy damped least-squares differential IK over the official PiPER URDF,
with configurable slew-rate limiting, one-way workspace guards, and singularity slowdown.
"""
import json
import math
from pathlib import Path
import socket
from threading import Lock
from time import monotonic_ns
import xml.etree.ElementTree as ET

import numpy as np

from common import teleop_contract as contract
from common.vendor_runtime import action_schema, tool

NAME = 'teleop_control'
AXES = ('lx', 'ly', 'rx', 'ry', 'dpad_x', 'dpad_y')
BUTTONS = tuple('cross circle triangle square l1 r1 l3 r3 options create ps'.split())
MAX_AGE = getattr(contract, 'MAX_GAMEPAD_AGE_NS', 150_000_000)

# Speed and slew defaults aligned with PR #937 (conservative software ceilings;
# real-hardware bounds and physical workspace still require site calibration).
DEFAULT_LIN_SPEED = 0.08     # m/s
DEFAULT_ANG_SPEED = 0.35     # rad/s
DEFAULT_BOOST_LIN = 0.16     # m/s
DEFAULT_BOOST_ANG = 0.65     # rad/s
MAX_LIN_SPEED = 0.20         # m/s
MAX_ANG_SPEED = 0.75         # rad/s
DEFAULT_LIN_ACCEL = 0.60     # m/s^2 slew limiter
DEFAULT_ANG_ACCEL = 2.00     # rad/s^2 slew limiter

# Conservative URDF-derived workspace guard defaults (configurable per site).
DEFAULT_Z_MIN_M = 0.05       # 50 mm virtual tabletop floor
DEFAULT_R_MIN_M = 0.15       # 150 mm horizontal base keep-out cylinder
DEFAULT_R_MAX_M = 0.54       # 540 mm spherical reach from shoulder (0, 0, 0.123)
DEFAULT_JOINT_MARGIN_DEG = 2.0
SINGULARITY_SIGMA_MIN = 0.035

DAMPING = 0.025              # Base DLS damping; increases adaptively near singularities
MAX_STEP_RAD = 0.05          # Direction-preserving per-step joint clamp (~2.86 deg)
POS_PRIORITY_WEIGHT = np.array([1.0, 1.0, 1.0, 0.15, 0.15, 0.15], dtype=float)
MAX_CONSTRAINED_POS_ERR_M = 0.0015  # 1.5 mm stall threshold when locked joints block translation
SHOULDER_Z_M = 0.123         # joint1 Z origin from piper_description.urdf
TIP_OFFSET_Z_M = 0.1358      # link6 -> gripper tip from piper_description.urdf
DEFAULT_WORK_POSE_DEG = (0.0, 80.0, -75.0, 0.0, 40.0, 0.0)
URDF_PATH = Path(__file__).with_name('resource') / 'upstream' / 'piper_description.urdf'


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


class _PiperKinematics:
    """Pure-NumPy 6-axis FK and damped least-squares differential IK from the official URDF."""

    def __init__(self, urdf_path=URDF_PATH):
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
        self._tip[:3, 3] = (0.0, 0.0, TIP_OFFSET_Z_M)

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


class TeleopControl:
    def __init__(self, ros2, config):
        self.ros = ros2
        self.lock = Lock()
        self.clock = _clock_id()
        self.bounds = config.get('joint_limits_deg')
        self.grip = config.get('gripper_limits_mm', [0, 70])
        cfg = config.get('teleop_control') or {}
        side = str(cfg.get('deadman_side', 'any')).strip().lower()
        if side not in ('any', 'left', 'right'):
            raise ValueError("deadman_side must be 'any', 'left', or 'right'")
        self.deadman_side = side
        self.lin_speed = min(MAX_LIN_SPEED, max(0.01, float(cfg.get('linear_speed_m_s', DEFAULT_LIN_SPEED))))
        self.ang_speed = min(MAX_ANG_SPEED, max(0.05, float(cfg.get('angular_speed_rad_s', DEFAULT_ANG_SPEED))))
        self.boost_lin = min(MAX_LIN_SPEED, max(self.lin_speed, float(cfg.get('boost_linear_m_s', DEFAULT_BOOST_LIN))))
        self.boost_ang = min(MAX_ANG_SPEED, max(self.ang_speed, float(cfg.get('boost_angular_rad_s', DEFAULT_BOOST_ANG))))
        self.lin_accel = max(0.05, float(cfg.get('max_linear_accel_m_s2', DEFAULT_LIN_ACCEL)))
        self.ang_accel = max(0.2, float(cfg.get('max_angular_accel_rad_s2', DEFAULT_ANG_ACCEL)))
        ws = cfg.get('workspace') or {}
        self.z_min_m = float(ws.get('z_min_m', DEFAULT_Z_MIN_M))
        self.r_min_m = max(0.0, float(ws.get('r_min_m', DEFAULT_R_MIN_M)))
        self.r_max_m = max(self.r_min_m + 0.05, float(ws.get('r_max_m', DEFAULT_R_MAX_M)))
        self.joint_margin_deg = max(0.0, float(ws.get('joint_margin_deg', DEFAULT_JOINT_MARGIN_DEG)))
        self._kin = _PiperKinematics() if self.bounds else None
        if self.bounds:
            soft = []
            for lo, hi in self.bounds:
                margin = min(self.joint_margin_deg, max(0.0, (hi - lo) / 4.0))
                soft.append((lo + margin, hi - margin))
            self._lo_rad = np.radians([lo for lo, _ in soft])
            self._hi_rad = np.radians([hi for _, hi in soft])
        else:
            self._lo_rad = self._hi_rad = None
        self.node = None
        self.width = float(self.grip[0])
        self.gripper_closed = True
        self._reset(reset_gripper=True)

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
        self.state = 'idle'
        self.released = False
        self.boost_toggled = False
        self.boost_active = False
        self.twist = (0.0,) * 6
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
            'start': (['input_topic'], 'Bind PR #937 gamepad for Cartesian dry-run simulation'),
            'info': ([], 'Read simulated joints, Cartesian pose, guards, gripper, and input health'),
            'stop': ([], 'End preview and unbind'),
        }, {'input_topic': {'type': 'string', 'description': 'Connected gamepad topic'}})
        result = tool(NAME, 'actuator',
                      'PR #937 Cartesian gamepad dry-run preview with workspace & singularity guards. Never commands hardware.',
                      schema, topic_in=[{'format': 'data/teleop-gamepad'}])
        result['title'] = 'Teleop Control (Dry Run)'
        return result

    def start(self):
        # Bundle startup must not subscribe before the canvas binds a topic.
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
        self.node, self.topic, self.state = node, topic, 'waiting'

    def stop(self):
        with self.lock:
            node, self.node = self.node, None
            self._reset(reset_gripper=False)
        if node is not None:
            try:
                self.ros.executor_core.remove_node(node)
            finally:
                node.destroy_node()

    def _block(self, reason):
        self.state = reason
        self.released = False
        self.boost_active = False
        self.twist = (0.0,) * 6
        self.guards = []
        self.limited_joints = []
        self._sync_target()
        if reason == 'ps_stop':
            self.boost_toggled = False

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
                if len(raw) > contract.MAX_WIRE_BYTES:
                    raise ValueError('oversize')
                frame = _validate(json.loads(raw), self.clock, now)
            except (ValueError, TypeError, OverflowError, RecursionError):
                return self._block('invalid_input')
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
            if not frame['connected']:
                return self._block('disconnected')
            curr_buttons = {k: b['pressed'] for k, b in frame['controls']['buttons'].items()}
            prev_buttons = self.prev_buttons
            self.prev_buttons = curr_buttons
            if curr_buttons['ps']:
                return self._block('ps_stop')
            held = self._deadman_held(frame)
            if not held and not frame['active']:
                self.state, self.released, self.twist, self.guards, self.limited_joints = 'ready', True, (0.0,) * 6, [], []
                self.boost_active = False
                self._sync_target()
                return
            if not held:
                self.state, self.twist, self.guards, self.limited_joints, self.boost_active = 'ready', (0.0,) * 6, [], [], False
                self._sync_target()
                if self.released:
                    return
                return self._block('release_required')
            if not self.released or not frame['active']:
                return self._block('release_required')

            if curr_buttons['triangle'] and not prev_buttons.get('triangle', False):
                self.boost_toggled = not self.boost_toggled
            self.boost_active = bool(frame['boost'] or self.boost_toggled)

            if curr_buttons['circle'] and not prev_buttons.get('circle', False):
                self.width, self.gripper_closed = float(self.grip[1]), False
            elif curr_buttons['square'] and not prev_buttons.get('square', False):
                self.width, self.gripper_closed = float(self.grip[0]), True
            elif curr_buttons['cross'] and not prev_buttons.get('cross', False):
                self.gripper_closed = not self.gripper_closed
                self.width = float(self.grip[0] if self.gripper_closed else self.grip[1])

            axes = {k: a['value'][0] for k, a in frame['controls']['axes'].items()}
            target_twist = compute_twist(
                axes,
                boost_active=self.boost_active,
                linear_speed=self.lin_speed,
                angular_speed=self.ang_speed,
                boost_linear=self.boost_lin,
                boost_angular=self.boost_ang,
            )
            # Integrate only consecutive active frames; never catch up after a gap.
            dt = min((stamp - previous) / 1e9, MAX_AGE / 1e9) if self.state == 'preview' else 0.0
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
            self.state = 'preview'

    def dispatch(self, action, args):
        if action == 'stop':
            self.stop()
            return {'state': 'idle', 'dry_run': True}
        if action not in ('start', 'info'):
            raise ValueError('Unsupported preview action')
        with self.lock:
            if action == 'start':
                self._bind(args.get('input_topic'))
            age = None if self.stamp is None else monotonic_ns() - self.stamp
            if age is not None and age > MAX_AGE:
                self._block('stale')
            return {
                'state': self.state,
                'dry_run': True,
                'mode': 'cartesian',
                'deadman_side': self.deadman_side,
                'input_topic': self.topic,
                'age_ms': None if age is None else age / 1e6,
                'boost_active': self.boost_active,
                'gripper_closed': self.gripper_closed,
                'twist': [round(v, 4) for v in self.twist],
                'guards': list(self.guards),
                'limited_joints': list(self.limited_joints),
                'manipulability': round(self.manipulability, 4),
                'workspace': {'z_min_mm': round(self.z_min_m * 1000, 1),
                              'r_min_mm': round(self.r_min_m * 1000, 1),
                              'r_max_mm': round(self.r_max_m * 1000, 1)},
                'simulated_joints_deg': self.joints.copy(),
                'simulated_pose_mm_deg': self.pose.copy(),
                'simulated_gripper_mm': self.width,
            }
