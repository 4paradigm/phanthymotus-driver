"""PiPER Cartesian gamepad teleoperation (PR #937 aligned, dry-run + guarded CAN runtime).

Defaults to dry-run preview without opening CAN or sending motion commands.
Explicit `arm` shares the single PiperRuntime CAN handle, operation mutex,
motion permission gate, measured feedback freshness checks, and measured hold.
"""
from collections import deque
import json
import math
import os
from pathlib import Path
import socket
import threading
import time
from time import monotonic_ns

import numpy as np

from agilex.piper.teleop_kinematics import (
    CROSS_TRACK_M, TIP_OFFSET_Z_M, WORKSPACE_GUARDS, _PiperKinematics, _mat_to_rpy_deg,
    _soft_bounds_rad, path_reference, workspace_margins, workspace_violation,
)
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

# Compatibility defaults for installations without explicit site bounds.
DEFAULT_Z_MIN_M = 0.05
DEFAULT_R_MIN_M = 0.15
DEFAULT_R_MAX_M = 0.54
DEFAULT_JOINT_MARGIN_DEG = 2.0

# Hardware execution defaults (active only after explicit arm; require site validation).
DEFAULT_HW_RATE_HZ = 20.0
DEFAULT_SPEED_PERCENT = 20
MAX_SPEED_PERCENT = 30
DEFAULT_MAX_HW_STEP_DEG = 1.5
DEFAULT_MAX_LEAD_DEG = 4.0
DEFAULT_MAX_TRACKING_ERR_DEG = 6.0
STALL_PROGRESS_DEG = 0.15
STALL_TIMEOUT_S = 0.45
DUAL_SETTLE_TIMEOUT_S = 3.0
DEFAULT_GRIPPER_TORQUE_NM = 0.5
RECENT_EVENTS_MAXLEN = 30

DEFAULT_WORK_POSE_DEG = (0.0, 80.0, -75.0, 0.0, 40.0, 0.0)
FATAL_INPUT_STATES = frozenset(('ps_stop', 'disconnected', 'invalid_input', 'out_of_order', 'source_changed'))


def _clock_id():
    if hasattr(contract, 'host_clock_id'):
        return contract.host_clock_id()
    try:
        return Path('/proc/sys/kernel/random/boot_id').read_text().strip()
    except OSError:
        return 'host-' + socket.gethostname()


def _req_text(value, name, *, maximum=256):
    if not isinstance(value, str) or not value or len(value) > maximum:
        raise ValueError('invalid_' + name)
    return value


def _req_int(value, name, *, minimum=0):
    if type(value) is not int or not minimum <= value <= (1 << 63) - 1:
        raise ValueError('invalid_' + name)
    return value


def _validate(frame, clock, now):
    if hasattr(contract, 'validate_gamepad_input'):
        return contract.validate_gamepad_input(frame, clock_id=clock, now_ns=now)
    # Main lacks #937's public gamepad validator; keep this local fallback free of common._* internals.
    if not isinstance(frame, dict):
        raise ValueError('invalid_message')
    try:
        encoded = json.dumps(frame, allow_nan=False, separators=(',', ':'))
    except (TypeError, ValueError, OverflowError) as exc:
        raise ValueError('invalid_json') from exc
    if len(encoded.encode('utf-8')) > contract.MAX_WIRE_BYTES:
        raise ValueError('message_too_large')
    if frame.get('schema') != contract.COMMAND_SCHEMA or frame.get('kind') != 'gamepad':
        raise ValueError('invalid_gamepad_schema')
    _req_text(frame.get('instance_id'), 'instance_id')
    _req_text(frame.get('device_id'), 'device_id')
    if frame.get('clock_id') != clock:
        raise ValueError('input_clock_mismatch')
    _req_text(clock, 'clock_id')
    for key in ('sequence', 'connection_epoch', 'space_epoch', 'received_monotonic_ns', 'last_event_monotonic_ns'):
        _req_int(frame.get(key), key)
    _req_int(now, 'now_ns')
    if not 0 <= now - frame['received_monotonic_ns'] <= MAX_AGE:
        raise ValueError('input_stale')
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


def _bounded_target(goal, previous, measured, low, high, step, lead):
    """Intersect constraints on the SDK's integer millidegree grid."""
    if not all(math.isfinite(v) for v in (goal, previous, measured, low, high)):
        raise ValueError('Non-finite teleop joint target or feedback.')
    lower = math.ceil(max(low, previous - step, measured - lead) * 1000 - 1e-8)
    upper = math.floor(min(high, previous + step, measured + lead) * 1000 + 1e-8)
    if lower > upper:
        raise ValueError('No joint command satisfies both step and feedback lead limits.')
    return min(upper, max(lower, round(goal * 1000))) / 1000


def _coordinated_target(goal, previous, measured, bounds, step, lead):
    """Use the tightest joint's remaining travel, including feedback lag."""
    delta = np.asarray(goal) - previous
    scale = 1.
    for change, prev, actual, (low, high) in zip(delta, previous, measured, bounds):
        if abs(prev - actual) > lead + 1e-8:
            raise RuntimeError('Feedback outside the permitted teleop lead.')
        if change:
            room = min(high, actual + lead) - prev if change > 0 else prev - max(low, actual - lead)
            scale = min(scale, max(0., min(step, room)) / abs(change))
    target = tuple(
        _bounded_target(prev + scale * change, prev, actual, low, high, step, lead)
        for change, prev, actual, (low, high) in zip(delta, previous, measured, bounds)
    )
    return target, scale


def _stalled_joint(watches, target, measured, now, threshold):
    """Track sustained error against the last submitted command, independently per axis."""
    for i, (goal, actual) in enumerate(zip(target, measured)):
        error = goal - actual
        if abs(error) < threshold:
            watches[i] = None
            continue
        direction = 1 if error > 0 else -1
        watch = watches[i]
        if (watch is None or direction != watch[0]
                or (actual - watch[1]) * direction >= STALL_PROGRESS_DEG):
            watches[i] = (direction, actual, now)
        elif now - watch[2] >= STALL_TIMEOUT_S:
            return i
    return None


def _clamp(value, limit):
    return max(-limit, min(limit, float(value)))


def compute_twist(axes, *, boost_active, linear_speed=DEFAULT_LIN_SPEED,
                  angular_speed=DEFAULT_ANG_SPEED, boost_linear=DEFAULT_BOOST_LIN,
                  boost_angular=DEFAULT_BOOST_ANG, invert_x=False, invert_y=False):
    """Map PR #937 gamepad axes into a clamped base-frame 6-DoF Cartesian velocity."""
    lin_ceiling = min(boost_linear, MAX_LIN_SPEED)
    ang_ceiling = min(boost_angular, MAX_ANG_SPEED)
    lin_scale = min(boost_linear if boost_active else linear_speed, lin_ceiling)
    ang_scale = min(boost_angular if boost_active else angular_speed, ang_ceiling)
    x_sign = -1.0 if invert_x else 1.0
    y_sign = 1.0 if invert_y else -1.0
    return (
        _clamp(x_sign * axes['ly'] * lin_scale, lin_ceiling),
        _clamp(y_sign * axes['lx'] * lin_scale, lin_ceiling),
        _clamp((axes['r2'] - axes['l2']) * lin_scale, lin_ceiling),
        _clamp(axes['dpad_x'] * ang_scale, ang_ceiling),
        _clamp(axes['ry'] * ang_scale, ang_ceiling),
        _clamp(axes['rx'] * ang_scale, ang_ceiling),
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


def _opt_bool(args, key, default):
    if key not in args or args[key] is None:
        return default
    if type(args[key]) is not bool:
        raise ValueError(f'{key} must be a boolean')
    return args[key]


def teleop_side(cfg):
    configured = cfg.get('deadman_side')
    side = os.environ.get('PIPER_TELEOP_SIDE', configured if configured is not None else 'any')
    if side not in ('any', 'left', 'right') or ('deadman_side' in cfg and side != configured):
        raise ValueError('Invalid or conflicting PiPER teleop side')
    return side


class TeleopControl:
    def __init__(self, ros2, config, runtime=None, *, preview_base_top_m=None, lock=None, peer=None):
        self.ros = ros2
        self.runtime = runtime
        self.peer = peer
        self.settled = False
        # Lock hierarchy: _hw_lifecycle -> _preview_lock -> lock.
        self.lock = threading.RLock() if lock is None else lock
        self._preview_lock = threading.Lock()
        self._preview_queue = deque(maxlen=256)
        self._preview_gen = 0
        self._preview_wake = threading.Event()
        self._preview_stop = threading.Event()
        self._preview_thread = None
        self._hw_lifecycle = threading.RLock()
        self._hw_cancel = threading.Event()
        self._hw_thread = None
        self.clock = _clock_id()
        self.bounds = config.get('joint_limits_deg')
        self.grip = config.get('gripper_limits_mm', [0, 70])
        cfg = config.get('teleop_control') or {}
        if not isinstance(cfg, dict):
            raise ValueError('teleop_control config must be a mapping')
        self.deadman_side = teleop_side(cfg)
        self.can_interface = config.get('can_interface', 'can0')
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
        self._default_hw_gripper = _cfg_bool(cfg, 'hardware_gripper_enabled', False)
        self.hardware_gripper_enabled = self._default_hw_gripper
        self.gripper_torque_nm = _cfg_num(cfg, 'gripper_torque_nm', DEFAULT_GRIPPER_TORQUE_NM, 0.05, 1.0)
        # Three-level viewpoint inheritance: YAML default -> start() viewpoint -> per-session arm() override.
        self._default_invert_x = _cfg_bool(cfg, 'invert_x', False)
        self._default_invert_y = _cfg_bool(cfg, 'invert_y', False)
        self._start_invert_x = self._default_invert_x
        self._start_invert_y = self._default_invert_y
        self.invert_x = self._default_invert_x
        self.invert_y = self._default_invert_y
        ws = cfg.get('workspace', {})
        if not isinstance(ws, dict):
            raise ValueError('teleop_control.workspace must be a mapping')
        allowed = {'z_min_m', 'r_min_m', 'r_max_m', 'base_top_m', 'joint_margin_deg'}
        if set(ws) - allowed:
            raise ValueError('Unknown teleop_control.workspace setting')
        self.workspace_overrides = sorted(k for k, v in ws.items() if k != 'joint_margin_deg' and v is not None)
        self.z_min_m = _cfg_num(ws, 'z_min_m', DEFAULT_Z_MIN_M, -0.2, 0.5)
        self.r_min_m = _cfg_num(ws, 'r_min_m', DEFAULT_R_MIN_M, 0.0, 0.4)
        self.r_max_m = _cfg_num(ws, 'r_max_m', DEFAULT_R_MAX_M, self.r_min_m + 0.05, 0.70)
        self.workspace = dict(z_min_m=self.z_min_m, r_min_m=self.r_min_m, r_max_m=self.r_max_m)
        if 'base_top_m' in ws and ws['base_top_m'] is not None:
            base_top_m = _cfg_num(ws, 'base_top_m', None, self.z_min_m + 1e-3, 0.5)
            self.workspace['base_top_m'] = base_top_m
        # Simulator-only unbounded-reach preview; deployment YAML base_top_m keeps r_max_m active.
        if preview_base_top_m is not None:
            if runtime is not None:
                raise ValueError('Preview workspace requires a simulator without a hardware runtime')
            if 'base_top_m' in self.workspace:
                raise ValueError('Specify base_top_m either in workspace or preview_base_top_m, not both')
            if not math.isfinite(preview_base_top_m) or preview_base_top_m <= self.z_min_m:
                raise ValueError('Preview base top must be above the floor')
            self.workspace.update(base_top_m=preview_base_top_m, r_max_m=None)
        if 'joint_margin_deg' in ws and 'joint_margin_deg' in cfg:
            raise ValueError('Specify joint_margin_deg only once')
        self.joint_margin_deg = _cfg_num(ws if 'joint_margin_deg' in ws else cfg,
                                         'joint_margin_deg', DEFAULT_JOINT_MARGIN_DEG, 0.0, 20.0)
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
        self._input_fault = None
        self._release_epoch = 0
        self._events = deque(maxlen=RECENT_EVENTS_MAXLEN)
        self._trace = deque(maxlen=40)
        self._hw_bounds = None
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
        self._preview_gen += 1
        self._preview_queue.clear()
        self.pose, self.manipulability, self._target_pos, self._target_rot = self._pose_from_joints(self.joints)
        self._preview_path = None
        self._preview_tip = self._target_pos.copy()

    def _ensure_preview_worker(self):
        if self._kin is None or (self._preview_thread is not None and self._preview_thread.is_alive()):
            return
        stop_event = threading.Event()
        wake_event = threading.Event()
        self._preview_stop = stop_event
        self._preview_wake = wake_event
        thread = threading.Thread(target=self._preview_loop, args=(stop_event, wake_event),
                                  name='piper_teleop_preview', daemon=True)
        self._preview_thread = thread
        thread.start()

    def _preview_loop(self, stop_event, wake_event):
        while not stop_event.is_set():
            wake_event.wait(0.1)
            wake_event.clear()
            if stop_event.is_set():
                break
            self._drain_preview()

    def drain_preview(self):
        self._drain_preview()

    def _drain_preview(self):
        # Must never be called while holding self.lock (_preview_lock -> lock ordering).
        if self._kin is None:
            return
        with self._preview_lock:
            while True:
                with self.lock:
                    if not self._preview_queue:
                        return
                    item = self._preview_queue.popleft()
                    kind, gen = item[0], item[1]
                    if gen != self._preview_gen or self._hw_state != 'disarmed':
                        continue
                    if kind == 'freeze':
                        q_deg = list(self.joints)
                    else:
                        dt, target_twist = item[2], item[3]
                        q_deg = list(self.joints)
                        tgt_pos = self._target_pos.copy()
                        tgt_rot = self._target_rot.copy()
                        cur_twist = self.twist
                        prev_tip = self._preview_tip.copy()
                if kind == 'freeze':
                    pose, sigma_min, pos, rot = self._pose_from_joints(q_deg)
                    with self.lock:
                        if gen != self._preview_gen or self._hw_state != 'disarmed':
                            continue
                        self.pose, self.manipulability = pose, sigma_min
                        self._target_pos, self._target_rot = pos, rot
                        self._preview_tip = pos.copy()
                        self._preview_path = None
                        self.twist = (0.0,) * 6
                        self.guards = []
                        self.limited_joints = []
                else:
                    slewed = _slew_twist(cur_twist, target_twist, dt, self.lin_accel, self.ang_accel)
                    q_next, pos, rot, next_tgt_pos, next_tgt_rot, applied, guards, limited, sigma_min = (
                        self._kin.step(
                            np.radians(q_deg), tgt_pos, tgt_rot, slewed, dt,
                            self._lo_rad, self._hi_rad,
                            **self.workspace,
                        )
                    )
                    preview_path = None
                    if dt > 0 and any(slewed[:3]):
                        preview_path = {
                            'request_m_s': list(slewed[:3]),
                            'velocity_m_s': ((pos - prev_tip) / dt).round(5).tolist(),
                            'reference_mm': (next_tgt_pos * 1000).round(3).tolist(),
                            'cross_track_mm': round(float(np.linalg.norm(pos - next_tgt_pos)) * 1000, 3),
                        }
                    joints_deg = [float(v) for v in np.degrees(q_next)]
                    pose = [round(float(v) * 1000.0, 2) for v in pos] + [round(v, 2) for v in _mat_to_rpy_deg(rot)]
                    with self.lock:
                        # Never touch self.input_state here so info() remains read-only.
                        if gen != self._preview_gen or self._hw_state != 'disarmed':
                            continue
                        self._preview_path = preview_path
                        self._preview_tip = pos.copy()
                        self._target_pos, self._target_rot = next_tgt_pos, next_tgt_rot
                        self.twist = applied
                        self.guards = guards
                        self.limited_joints = limited
                        self.manipulability = sigma_min
                        self.joints = joints_deg
                        self.pose = pose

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
        self.hardware_gripper_enabled = self._default_hw_gripper
        self._start_invert_x = self._default_invert_x
        self._start_invert_y = self._default_invert_y
        self.invert_x = self._default_invert_x
        self.invert_y = self._default_invert_y
        if reset_gripper:
            self.width = float(self.grip[0])
            self.gripper_closed = True

    def apply_viewpoint(self, invert_x, invert_y):
        with self.lock:
            self._start_invert_x = invert_x
            self._start_invert_y = invert_y
            self.invert_x = invert_x
            self.invert_y = invert_y

    def get_tool(self):
        schema = action_schema({
            'start': (['input_topic', 'invert_x', 'invert_y'],
                      'Bind PR #937 gamepad (dry-run preview only; never opens CAN)'),
            'exit_teaching_and_hold': (['workspace_clear', 'take_control'],
                'Exit stopped teaching and hold the measured pose (synchronous manual step, up to 5 s hold '
                'deadline; omits x-completion due to x-manual-execution). Requires a stationary, enabled arm. '
                'Does not arm teleop.'),
            'arm': (['workspace_clear', 'take_control', 'enable_gripper', 'invert_x', 'invert_y'],
                    'Enable guarded real-arm CAN teleoperation on shared PiperRuntime'),
            'disarm': ([], 'Stop hardware teleoperation and submit measured-pose hold'),
            'info': ([], 'Read joints, Cartesian pose, guards, hardware state, gripper, and input health'),
            'trace': ([], 'Read the last 40 hardware feedback samples and preceding targets'),
            'stop': ([], 'Disarm, unbind gamepad, and clear stop_unconfirmed after inspection'),
        }, {
            'input_topic': {'type': 'string', 'description': 'Connected gamepad topic'},
            'workspace_clear': {'type': 'boolean', 'enum': [False, True], 'default': False,
                                'description': 'Confirm the physical workspace is clear'},
            'take_control': {'type': 'boolean', 'enum': [False, True], 'default': False,
                             'description': 'Confirm exclusive operator control of the arm'},
            'enable_gripper': {'type': 'boolean', 'enum': [False, True], 'default': self._default_hw_gripper,
                               'description': 'Enable hardware gripper commands (Circle/Square/Cross) for this session'},
            'invert_x': {'type': 'boolean', 'enum': [False, True], 'default': self._default_invert_x,
                         'description': 'Invert base-frame X stick direction (front-facing operator)'},
            'invert_y': {'type': 'boolean', 'enum': [False, True], 'default': self._default_invert_y,
                         'description': 'Invert base-frame Y stick direction (front-facing operator)'},
        })
        schema.update({
            'additionalProperties': False,
            'x-resource': 'arm',
            'x-manual-execution': True,
            'x-is-dangerous': True,
            'x-hooks': {h: {'action': 'disarm'} for h in ('on_interrupt_motion', 'on_interrupt_all')},
        })
        result = tool(NAME, 'actuator',
                      'PR #937 Cartesian gamepad teleoperation (dry-run by default; explicit arm for guarded CAN control).',
                      schema, topic_in=[{'format': 'data/teleop-gamepad'}])
        result['title'] = 'Teleop Control'
        if self.deadman_side != 'any':
            result['title'] += f' ({self.deadman_side})'
        return result

    def get_tools(self):
        return [self.get_tool()]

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

        suffix = '' if self.deadman_side == 'any' else '_' + self.deadman_side
        node = Node('piper_gamepad_preview' + suffix, context=self.ros.ctx_core)
        try:
            node.create_subscription(String, topic, lambda msg: self._receive(node, msg.data),
                                     qos_profile_sensor_data)
            self.ros.executor_core.add_node(node)
        except Exception:
            node.destroy_node()
            raise
        self.node, self.topic, self.input_state, self.input_error = node, topic, 'waiting', None
        self._ensure_preview_worker()

    def _check_hw_active(self):
        if self._hw_cancel.is_set() or (self.runtime is not None and self.runtime.cancel.is_set()):
            raise RuntimeError('Teleop hardware session cancelled.')
        self.runtime.require_motion_permission()
        if self.runtime.driver is not None:
            self.runtime.driver._check_cancelled()

    def require_released_input(self):
        with self.lock:
            if (self.node is None or self.input_state != 'ready' or self.stamp is None
                    or not 0 <= monotonic_ns() - self.stamp <= MAX_AGE
                    or self.prev_buttons['l1'] or self.prev_buttons['r1']):
                raise RuntimeError('Release both deadman buttons and wait for fresh input first.')

    def request_cancel(self):
        self._hw_cancel.set()

    def is_cancel_requested(self):
        return self._hw_cancel.is_set()

    def hardware_state(self):
        with self.lock:
            return self._hw_state

    def is_settled(self):
        with self.lock:
            return self.settled

    def has_input_fault(self):
        with self.lock:
            return bool(self._input_fault)

    def is_prior_unconfirmed(self):
        with self.lock:
            return (self._hw_state == 'stop_unconfirmed'
                    and (self._hw_thread is None or not self._hw_thread.is_alive()))

    def ingest_validated_frame(self, frame, now):
        self._consume(frame, now)

    def report_invalid_input(self, exc):
        with self.lock:
            self._block('invalid_input', error=exc)

    def snapshot_info(self, *, drain=True):
        return self._snapshot_info(drain=drain)

    def attach_shared_input(self, peer):
        with self.lock:
            if self.node is None:
                self.node, self.topic = peer.node, peer.topic
                self.input_state, self.input_error = 'waiting', None
                self._ensure_preview_worker()

    def _exit_teaching(self, args):
        from agilex.piper.intent_teaching import exit_teaching_and_hold
        from agilex.piper.runtime import confirm

        confirm(args, 'workspace_clear')
        confirm(args, 'take_control')
        with self._hw_lifecycle, self.lock:
            if self.runtime is None or self._hw_state != 'disarmed':
                raise RuntimeError('Teaching exit requires a disarmed hardware runtime.')
            self.require_released_input()
            self.runtime.require_motion_permission()
            self._hw_cancel.clear()
            self._hw_state = 'exiting_teaching'

        switching = False

        def check_exit():
            self._check_hw_active()
            self.require_released_input()

        def on_switch():
            nonlocal switching
            check_exit()
            switching = True

        try:
            with self.runtime.operation(NAME, 'exit_teaching_and_hold'):
                self._check_hw_active()
                driver = self.runtime.connected(cancel_event=self.runtime.cancel)
                result = exit_teaching_and_hold(driver, on_switch=on_switch, require_permission=check_exit)
                check_exit()
                with self.lock:
                    self._hw_state = 'disarmed'
                    self._hw_reason = None
                return {**result, 'state': 'completed', 'hardware_state': 'disarmed'}
        except BaseException as exc:
            with self.lock:
                self._hw_state = 'stop_unconfirmed' if switching else 'disarmed'
                self._hw_reason = str(exc)
                if switching:
                    self._hw_hold_error = str(exc)
                    self._hw_hold_submitted = False
            raise

    def _arm(self, args):
        from agilex.piper.runtime import confirm
        confirm(args, 'workspace_clear')
        confirm(args, 'take_control')
        with self._hw_lifecycle:
            if self.runtime is None:
                raise RuntimeError('No PiperRuntime is attached; hardware teleoperation is unavailable.')
            with self.lock:
                enable_gripper = _opt_bool(args, 'enable_gripper', self._default_hw_gripper)
                invert_x = _opt_bool(args, 'invert_x', self._start_invert_x)
                invert_y = _opt_bool(args, 'invert_y', self._start_invert_y)
                if self._hw_state == 'stop_unconfirmed':
                    raise RuntimeError('Previous hardware stop was unconfirmed; inspect the robot and call stop first.')
                if self._hw_state == 'exiting_teaching':
                    raise RuntimeError('Teaching exit is still in progress.')
                if not self.topic:
                    raise RuntimeError('Connect and start a gamepad input_topic before arming.')
                if self._hw_thread is not None and self._hw_thread.is_alive():
                    raise RuntimeError('Hardware teleoperation is already active.')
            self.runtime.require_motion_permission()
            if self.runtime.gate.locked():
                raise RuntimeError(f'Arm is currently busy with {self.runtime.active_card or "another operation"}.')
            with self.lock:
                self.require_released_input()
                self.hardware_gripper_enabled = enable_gripper
                self.invert_x = invert_x
                self.invert_y = invert_y
                self._input_fault = None
                self._hw_cancel.clear()
                self.settled = False
                self._hw_state = 'arming'
                self._trace.clear()
                self._hw_bounds = None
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
                    f'lead={self.max_lead_deg}deg max_err={self.max_tracking_err_deg}deg '
                    f'gripper={self.hardware_gripper_enabled} invert=({self.invert_x},{self.invert_y})',
                )
            thread = threading.Thread(target=self._hw_run, name='piper_teleop_hw', daemon=True)
            self._hw_thread = thread
            thread.start()
            return self._snapshot_info()

    def _request_disarm_and_join(self, timeout=2.0):
        with self._hw_lifecycle:
            self._hw_cancel.set()
            thread = self._hw_thread
        if thread is not None and thread is not threading.current_thread():
            thread.join(timeout=timeout)
            return thread.is_alive()
        return False

    def disarm(self):
        if self._request_disarm_and_join():
            raise RuntimeError('Teleop worker is still stopping; disarm not confirmed.')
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
            if (self.peer is not None
                    and self.peer.hardware_state() in ('arming', 'armed', 'streaming', 'disarming', 'exiting_teaching')):
                self.peer.request_cancel()
            self._hw_state = terminal['state']
            self._hw_reason = terminal['reason']
            self._hw_hold_submitted = terminal['hold_submitted']
            self._hw_hold_error = terminal['hold_error']
            self.twist = (0.0,) * 6
            self._hw_target_twist = (0.0,) * 6
            self._hw_pending_gripper = None
            self.hardware_gripper_enabled = self._default_hw_gripper
            self.invert_x = self._start_invert_x
            self.invert_y = self._start_invert_y
            # Clear cancel bit once the session finishes so subsequent dual arms do not abort on tick 1.
            self._hw_cancel.clear()
            if self._hw_thread is threading.current_thread():
                self._hw_thread = None

    def _hw_stream(self, driver, initial, checked_state, send_target):
        bounds = driver.joint_bounds_deg()
        lo_rad, hi_rad = _soft_bounds_rad(bounds, self.joint_margin_deg)
        period = 1.0 / self.hardware_rate_hz

        initial_grip = None
        if self.hardware_gripper_enabled:
            try:
                initial_grip = driver.get_gripper()
            except Exception:
                initial_grip = None

        init_pose, init_sigma, init_pos, init_rot = self._pose_from_joints(initial.joints_deg)
        with self.lock:
            self._hw_bounds = (np.degrees(lo_rad), np.degrees(hi_rad))
            self.joints = list(initial.joints_deg)
            if initial_grip is not None and not initial_grip.error_code and math.isfinite(initial_grip.width_mm):
                low, high = float(self.grip[0]), float(self.grip[1])
                self.width = min(high, max(low, float(initial_grip.width_mm)))
                self.gripper_closed = self.width <= (low + high) * 0.5
            self._preview_gen += 1
            self._preview_queue.clear()
            self.pose, self.manipulability = init_pose, init_sigma
            self._target_pos, self._target_rot = init_pos, init_rot
            self._preview_path = None
            self._preview_tip = init_pos.copy()
            self.twist = (0.0,) * 6
            # Require a fresh released deadman after arming completes; any press during
            # arming must be released before hardware streaming can begin.
            if self.input_state == 'preview' or self.prev_buttons['l1'] or self.prev_buttons['r1']:
                self._block('release_required')
            self._hw_state = 'armed'
            self._record_event('armed', f'joints={[round(v, 2) for v in initial.joints_deg]}')

        attempted = False
        needs_release_hold = False
        submitted_epoch = None
        last_target = None
        watches = [None] * 6
        stall_threshold = min(self.max_lead_deg * 0.7, 1.0)
        last_log_at = 0.0
        last_guards_logged = ()
        resting = None
        reason = 'disarmed'

        def require_live_input():
            # SDK mode selection and feedback reads can outlast a deadman press.
            self._check_hw_active()
            with self.lock:
                if self._input_fault:
                    raise RuntimeError(self._input_fault)
                if self.peer is not None and not self.peer.is_ready_for_peer_stream():
                    raise RuntimeError('Other arm no longer ready; ending dual teleop.')
                if self.input_state != 'preview' or self._release_epoch != epoch:
                    raise RuntimeError('deadman_released_during_submission')
                if self.stamp is None or not 0 <= monotonic_ns() - self.stamp <= MAX_AGE:
                    raise RuntimeError('stale')

        def mark_attempted():
            nonlocal attempted
            require_live_input()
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
                        self._input_fault = self._input_fault or 'stale'
                    if self._input_fault:
                        reason = self._input_fault
                        break
                    card_state = self.input_state
                    epoch = self._release_epoch
                    if needs_release_hold and epoch != submitted_epoch:
                        card_state = 'ready'  # even a short release between ticks requires a hold
                    target_twist = self._hw_target_twist
                    # Preserve the last movement through prolonged neutral input.
                    if (self._trace and card_state != 'preview' and self._trace[-1]['input_state'] != 'preview'
                            and self._trace[-1]['previous_target_deg'] is None):
                        self._trace.pop()
                    self._trace.append({
                        'monotonic_s': tick_start, 'measured_deg': tuple(measured.joints_deg),
                        'previous_target_deg': last_target, 'input_state': card_state,
                        'requested_twist': target_twist, 'previous_guards': tuple(self.guards),
                        'limited_joints': tuple(self.limited_joints),
                    })
                    pending_grip = self._hw_pending_gripper
                    self._hw_pending_gripper = None

                if card_state in FATAL_INPUT_STATES or card_state == 'stale':
                    reason = card_state
                    break

                if card_state == 'preview':
                    resting = None
                    if last_target is None:
                        max_err = 0.0
                        start_pose, start_sigma, start_pos, start_rot = self._pose_from_joints(measured.joints_deg)
                        with self.lock:
                            self.joints = list(measured.joints_deg)
                            self._preview_gen += 1
                            self._preview_queue.clear()
                            self.pose, self.manipulability = start_pose, start_sigma
                            self._target_pos, self._target_rot = start_pos, start_rot
                            self._preview_path = None
                            self._preview_tip = start_pos.copy()
                            self.twist = (0.0,) * 6
                            self._record_event('streaming_start', f'joints={[round(v, 2) for v in measured.joints_deg]}')
                        last_target = tuple(round(float(v), 3) for v in measured.joints_deg)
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
                        stalled = _stalled_joint(watches, last_target, measured.joints_deg,
                                                 tick_start, stall_threshold)
                        if stalled is not None:
                            detail = (f'stalled J{stalled + 1} target={last_target[stalled]:.2f} '
                                      f'measured={measured.joints_deg[stalled]:.2f} err={errs[stalled]:.2f}deg')
                            with self.lock:
                                self._record_event('diverged', detail)
                            raise RuntimeError(f'Measured joints diverged from teleop tracking target ({detail}).')

                    with self.lock:
                        cur_twist = self.twist
                        cur_tgt_pos = self._target_pos.copy()
                        cur_tgt_rot = self._target_rot.copy()

                    if max_err > self.max_lead_deg:
                        # Transient overshoot between max_lead_deg and max_tracking_err_deg:
                        # hold last_target until feedback catches up (stall/divergence watchdogs stay active).
                        clamped = last_target
                        tgt_pos = tgt_rot = sigma_min = new_pose = None
                        applied = (0.0,) * 6
                        guards, limited = ['lead_wait'], []
                    else:
                        slewed = _slew_twist(cur_twist, target_twist, period, self.lin_accel, self.ang_accel)
                        q_next, pos, rot, tgt_pos, tgt_rot, applied, guards, limited, sigma_min = self._kin.step(
                            np.radians(last_target), cur_tgt_pos, cur_tgt_rot, slewed, period,
                            lo_rad, hi_rad,
                            **self.workspace,
                        )
                        clamped, scale = _coordinated_target(
                            np.degrees(q_next), last_target, measured.joints_deg, bounds,
                            self.max_hw_step_deg, self.max_lead_deg,
                        )
                        # Rounding and per-axis lead/step clamps can change the Cartesian direction.
                        pos, rot, _ = self._kin.fk_and_jacobian(np.radians(clamped))
                        before, before_rot, _ = self._kin.fk_and_jacobian(np.radians(last_target))
                        violation = workspace_violation(workspace_margins(before, **self.workspace),
                                                        workspace_margins(pos, **self.workspace))
                        if not violation and not any(applied) and clamped != last_target:
                            violation = 'path_guard'
                        if not violation and clamped != last_target and any(applied[:3]):
                            eff_vel = np.asarray(applied[:3], dtype=float)
                            ws_guarded = any(g in WORKSPACE_GUARDS for g in guards)
                            if ws_guarded:
                                path_ref = before
                            else:
                                eff_dir = eff_vel / float(np.linalg.norm(eff_vel))
                                path_ref = cur_tgt_pos + eff_dir * ((before - cur_tgt_pos) @ eff_dir)
                                if float(np.linalg.norm(before - path_ref)) > CROSS_TRACK_M:
                                    path_ref = before
                            projected = path_reference(before, pos, path_ref, eff_vel, period)
                            if projected is None:
                                violation = 'path_guard'
                            else:
                                tgt_pos = projected
                        if violation:
                            if violation not in guards:
                                guards.append(violation)
                            clamped = last_target
                            pos, rot = before, before_rot
                            applied = (0.0,) * 6
                            tgt_pos, tgt_rot = cur_tgt_pos.copy(), rot.copy()
                        elif scale == 0.0 and any(applied):
                            if 'lead_wait' not in guards:
                                guards.append('lead_wait')
                            applied = (0.0,) * 6
                            tgt_pos, tgt_rot = cur_tgt_pos.copy(), rot.copy()
                        elif scale < 1:
                            # Ramp from the bounded request, not a velocity we could not submit.
                            applied = tuple(float(v * scale) for v in applied)
                            tgt_rot = rot.copy()
                            if not any(slewed[:3]):
                                tgt_pos = pos.copy()
                        new_pose = [round(float(v) * 1000.0, 2) for v in pos] + [round(v, 2) for v in _mat_to_rpy_deg(rot)]

                    with self.lock:
                        still_live = (not self._input_fault and self.input_state == 'preview'
                                      and self._release_epoch == epoch)
                        if still_live:
                            if max_err > self.max_lead_deg:
                                self.twist = applied
                                self.guards = guards
                                self.limited_joints = limited
                            else:
                                self._target_pos, self._target_rot = tgt_pos, tgt_rot
                                self.twist = applied
                                self.guards = guards
                                self.limited_joints = limited
                                self.manipulability = sigma_min
                                self.joints = list(clamped)
                                self.pose = new_pose
                            guards_key = (tuple(guards), tuple(limited))
                            if guards_key != last_guards_logged:
                                last_guards_logged = guards_key
                                if guards:
                                    self._record_event('guards', f'guards={guards} limited={limited}')

                    if still_live and clamped != last_target:
                        send_target(driver, clamped, self.speed_percent, 'joints', require_live_input,
                                    on_submission=mark_attempted, on_target_submission=require_live_input)
                        submitted_epoch = epoch
                        last_target = clamped
                        needs_release_hold = True
                        with self.lock:
                            self._hw_applied += 1
                            if tick_start - last_log_at >= 1.0:
                                last_log_at = tick_start
                                self._record_event(
                                    'stream',
                                    f'frames={self._hw_applied} joints={[round(v, 1) for v in measured.joints_deg]} '
                                    f'target_pose_mm={[round(v, 1) for v in self.pose[:3]]} '
                                    f'requested_twist={[round(v, 4) for v in target_twist]} '
                                    f'err={self._hw_tracking_err_deg:.2f}deg max_err={self._hw_max_tracking_err_deg:.2f}deg '
                                    f'guards={guards}',
                                )
                    if still_live:
                        with self.lock:
                            self._hw_state = 'streaming'

                    if still_live and pending_grip is not None and self.hardware_gripper_enabled:
                        grip_width, grip_closed = pending_grip
                        driver.command_gripper(
                            grip_width, self.gripper_torque_nm,
                            require_enabled=True, require_permission=require_live_input,
                        )
                        with self.lock:
                            self.width = grip_width
                            self.gripper_closed = grip_closed
                            self._record_event('gripper_cmd', f'width_mm={grip_width:.1f}')
                else:
                    if needs_release_hold:
                        send_target(driver, measured.joints_deg, self.speed_percent, 'joints',
                                    self._check_hw_active, hold=True)
                        needs_release_hold = False
                        resting = None
                        with self.lock:
                            self._record_event('release_hold', f'joints={[round(v, 2) for v in measured.joints_deg]}')
                    if self.peer is not None:
                        # Distinct feedback times, not the number of control ticks, establish rest.
                        if resting is None or measured.feedback_time < resting[0] or max(
                                abs(a - b) for a, b in zip(measured.joints_deg, resting[1])) > .1:
                            resting = (measured.feedback_time, tuple(measured.joints_deg))
                        rest_elapsed = measured.feedback_time - resting[0]
                        stable = rest_elapsed >= .5
                        controller_idle = False
                        if stable:
                            from agilex.piper.user_motion import require_controller_idle
                            try:
                                require_controller_idle(driver)
                                controller_idle = True
                            except RuntimeError:
                                if rest_elapsed >= DUAL_SETTLE_TIMEOUT_S:
                                    raise
                        with self.lock:
                            self.settled = stable and controller_idle and self.input_state != 'preview'
                    last_target = None
                    watches = [None] * 6
                    last_guards_logged = ()
                    rest_pose, rest_sigma, rest_pos, rest_rot = self._pose_from_joints(measured.joints_deg)
                    with self.lock:
                        self.joints = list(measured.joints_deg)
                        self._preview_gen += 1
                        self._preview_queue.clear()
                        self.pose, self.manipulability = rest_pose, rest_sigma
                        self._target_pos, self._target_rot = rest_pos, rest_rot
                        self._preview_path = None
                        self._preview_tip = rest_pos.copy()
                        self.twist = (0.0,) * 6
                        self.guards = []
                        self.limited_joints = []
                        self._hw_tracking_err_deg = 0.0
                        self._hw_state = 'armed'

                # Wait unconditionally even on overruns so tick-gate test harnesses never miss a boundary.
                self._hw_cancel.wait(max(0.0, period - (time.monotonic() - tick_start)))
        except Exception as exc:
            reason = str(exc)

        with self.lock:
            if (self.peer is not None
                    and self.peer.hardware_state() in ('arming', 'armed', 'streaming', 'disarming', 'exiting_teaching')):
                self.peer.request_cancel()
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

    def stop(self, *, clear_unconfirmed=None):
        with self._hw_lifecycle:
            self._stop_locked(clear_unconfirmed=clear_unconfirmed)

    def _stop_locked(self, *, clear_unconfirmed=None):
        was_unconfirmed = self.is_prior_unconfirmed() if clear_unconfirmed is None else bool(clear_unconfirmed)
        if self._request_disarm_and_join():
            raise RuntimeError('Teleop worker is still stopping; stop not confirmed.')
        with self.lock:
            if self._hw_state == 'exiting_teaching':
                raise RuntimeError('Teaching exit cancellation pending; check status before retrying.')
            if self._hw_thread is not None and self._hw_thread.is_alive():
                raise RuntimeError('Teleop worker is still stopping; stop not confirmed.')
            node, self.node = self.node, None
            self._reset(reset_gripper=False)
            self._hw_cancel.clear()
            if was_unconfirmed and self._hw_state == 'stop_unconfirmed':
                self._hw_state = 'disarmed'
                self._hw_hold_error = None
            preview_thread, self._preview_thread = self._preview_thread, None
            self._preview_stop.set()
            self._preview_wake.set()
        if preview_thread is not None and preview_thread is not threading.current_thread():
            preview_thread.join(timeout=1.0)
        if node is not None and not (self.peer is not None and self.deadman_side == 'right'):
            try:
                self.ros.executor_core.remove_node(node)
            finally:
                node.destroy_node()

    def _block(self, reason, *, error=None):
        prev_state = self.input_state
        prev_error = self.input_error
        if self._hw_state == 'exiting_teaching':
            self._hw_cancel.set()
        if prev_state == 'preview':
            self._release_epoch += 1
        self._hw_pending_gripper = None
        # A following neutral frame must not erase a fault between worker ticks.
        if self._hw_state in ('arming', 'armed', 'streaming') and (
                reason in FATAL_INPUT_STATES or reason == 'stale'):
            self._input_fault = self._input_fault or reason
        self.input_state = reason
        self.input_error = None if error is None else str(error)[:160]
        self.released = False
        self.boost_active = False
        self.twist = (0.0,) * 6
        self._hw_target_twist = (0.0,) * 6
        self.guards = []
        self.limited_joints = []
        self._preview_path = None
        if prev_state != reason:
            if self._hw_state == 'disarmed':
                self._preview_queue.append(('freeze', self._preview_gen))
                self._preview_wake.set()
            else:
                self._sync_target()
        if reason in FATAL_INPUT_STATES:
            self.boost_toggled = False
        if ((prev_state != reason and (reason in FATAL_INPUT_STATES or reason == 'stale'))
                or (reason == 'release_required' and self.input_error is not None
                    and (prev_state != reason or prev_error != self.input_error))):
            self._record_event(f'input_{reason}', self.input_error)

    def _deadman_held(self, frame):
        if self.deadman_side == 'any':
            return frame['deadman_left'] or frame['deadman_right']
        return frame['deadman_' + self.deadman_side]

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
                if self.peer is not None:
                    self.peer.deliver_input_error(exc)
                return self._block('invalid_input', error=exc)
            self._consume(frame, now)
            if self.peer is not None:
                self.peer.deliver_frame(frame, now)

    def _consume(self, frame, now):
        with self.lock:
            # #937 emits disconnected heartbeats before the first device epoch.
            # Never bind these placeholders or change a live session's owner.
            curr_buttons = {k: b['pressed'] for k, b in frame['controls']['buttons'].items()}
            if self.source is None:
                if not frame['connected']:
                    return self._block('disconnected')
                if curr_buttons['ps']:
                    return self._block('ps_stop')
                if frame['active'] or frame['deadman_left'] or frame['deadman_right']:
                    return self._block('release_required')
            source = tuple(frame[k] for k in ('instance_id', 'device_id', 'connection_epoch', 'space_epoch'))
            stamp = frame['received_monotonic_ns']
            if self.source is not None and source != self.source:
                if not (self._hw_state == 'disarmed' and self.input_state == 'disconnected'
                        and source[:2] == self.source[:2] and source[3] == self.source[3]
                        and source[2] > self.source[2] and stamp > self.stamp):
                    return self._block('source_changed')
                if not frame['connected'] or frame['active'] or any(curr_buttons.values()):
                    return self._block('disconnected')
            elif frame['sequence'] <= self.seq or (self.stamp is not None and stamp <= self.stamp):
                return self._block('out_of_order')
            if (frame['deadman_left'], frame['deadman_right']) != (curr_buttons['l1'], curr_buttons['r1']):
                return self._block('invalid_input', error='Inconsistent gamepad deadman flags.')
            if self.stamp is not None and now - self.stamp > MAX_AGE:
                self._block('stale')
            previous = self.stamp
            self.source, self.seq, self.stamp = source, frame['sequence'], stamp
            self.input_error = None
            if not frame['connected']:
                return self._block('disconnected')
            prev_buttons = self.prev_buttons
            self.prev_buttons = curr_buttons
            if curr_buttons['ps']:
                return self._block('ps_stop')
            held = self._deadman_held(frame)
            if self.deadman_side != 'any':
                # Both consumers require a released frame between arm selections.
                if frame['deadman_right' if self.deadman_side == 'left' else 'deadman_left']:
                    self.boost_toggled = False
                    return self._block('release_required')
            if self._hw_state == 'exiting_teaching' and (frame['active'] or held):
                return self._block('release_required')
            if not held:
                if self.input_state == 'preview':
                    self._release_epoch += 1
                self._hw_pending_gripper = None
                if not frame['active']:
                    self.released = True
                if not self.released:
                    return self._block('release_required')
                self.input_state = 'ready'
                self.twist = self._hw_target_twist = (0.0,) * 6
                self.guards, self.limited_joints, self.boost_active = [], [], False
                self._preview_path = None
                if self._hw_state not in ('arming', 'armed', 'streaming', 'disarming'):
                    self._preview_queue.append(('freeze', self._preview_gen))
                    self._preview_wake.set()
                return
            if not self.released or not frame['active']:
                return self._block('release_required')
            if self.peer is not None and (self._hw_state != 'disarmed' or self.peer.hardware_state() != 'disarmed'):
                if (self._hw_state not in ('armed', 'streaming') or self.peer.hardware_state() != 'armed'
                        or self.peer.is_cancel_requested()):
                    return self._block('release_required', error='waiting_for_both_arms_armed')
                if not self.peer.is_settled():
                    return self._block('release_required', error='waiting_for_peer_settle')
                if not self.settled and self.input_state != 'preview':
                    return self._block('release_required', error='waiting_for_arm_settle')
                self.settled = False

            if curr_buttons['triangle'] and not prev_buttons.get('triangle', False):
                self.boost_toggled = not self.boost_toggled
            self.boost_active = bool(frame['boost'] or self.boost_toggled)

            gripper_request = None
            if curr_buttons['circle'] and not prev_buttons.get('circle', False):
                gripper_request = (float(self.grip[1]), False)
            elif curr_buttons['square'] and not prev_buttons.get('square', False):
                gripper_request = (float(self.grip[0]), True)
            elif curr_buttons['cross'] and not prev_buttons.get('cross', False):
                next_closed = not (self._hw_pending_gripper[1] if self._hw_pending_gripper is not None else self.gripper_closed)
                gripper_request = (float(self.grip[0] if next_closed else self.grip[1]), next_closed)

            axes = {k: a['value'][0] for k, a in frame['controls']['axes'].items()}
            target_twist = compute_twist(
                axes,
                boost_active=self.boost_active,
                linear_speed=self.lin_speed,
                angular_speed=self.ang_speed,
                boost_linear=self.boost_lin,
                boost_angular=self.boost_ang,
                invert_x=self.invert_x,
                invert_y=self.invert_y,
            )

            if self._hw_state == 'disarming':
                self._hw_target_twist = (0.0,) * 6
                return

            if self._hw_state == 'arming':
                return self._block('release_required')

            # Hardware mode: keep ROS callback strictly non-blocking; 20Hz worker performs IK & CAN writes.
            if self._hw_state in ('armed', 'streaming'):
                self._hw_target_twist = target_twist
                if gripper_request is not None:
                    if self.hardware_gripper_enabled:
                        self._hw_pending_gripper = gripper_request
                    else:
                        self.width, self.gripper_closed = gripper_request
                self.input_state = 'preview'
                return

            if gripper_request is not None:
                self.width, self.gripper_closed = gripper_request

            # Dry-run simulation mode: queue integration off executor_core (no IK/SVD under DDS callback).
            dt = min((stamp - previous) / 1e9, MAX_AGE / 1e9) if self.input_state == 'preview' else 0.0
            self.input_state = 'preview'
            self._preview_queue.append(('step', self._preview_gen, dt, target_twist))
            self._preview_wake.set()

    def _compute_limit_info(self, q, lo, hi, source, age_ms):
        if not self._kin:
            return None
        p, _, jac = self._kin.fk_and_jacobian(np.radians(q))
        margins = np.minimum(hi - q, q - lo)
        clearance = workspace_margins(p, **self.workspace)
        return {
            'source': source, 'sample_age_ms': age_ms,
            'soft_margin_deg': margins.round(3).tolist(),
            'nearest_joint': f'J{int(np.argmin(margins)) + 1}',
            'base_margin_mm': round(clearance['base_guard'] * 1000, 1),
            'floor_margin_mm': round(clearance['floor_guard'] * 1000, 1),
            'reach_margin_mm': round(clearance['reach_guard'] * 1000, 1) if 'reach_guard' in clearance else None,
            'sigma_min': round(float(np.linalg.svd(jac, compute_uv=False)[-1]), 5),
        }

    def _constraint_state(self, input_state):
        if input_state != 'preview':
            return 'inactive'
        if any(g != 'singularity_slowdown' for g in self.guards):
            return 'limited' if any(self.twist) else 'blocked'
        return 'damped' if self.guards else 'clear'

    def _snapshot_info(self, *, drain=True):
        if drain:
            self._drain_preview()
        with self.lock:
            age = None if self.stamp is None else monotonic_ns() - self.stamp
            stale = age is not None and age > MAX_AGE and self.node is not None
            input_state = 'stale' if stale else self.input_state
            hw_live = self._hw_state in ('exiting_teaching', 'arming', 'armed', 'streaming', 'disarming')
            if self._kin:
                if self._trace:
                    sample = self._trace[-1]
                    lim_args = (tuple(sample['measured_deg']), self._hw_bounds[0], self._hw_bounds[1],
                                'last_feedback', round((time.monotonic() - sample['monotonic_s']) * 1000, 1))
                else:
                    lim_args = (tuple(self.joints), np.degrees(self._lo_rad), np.degrees(self._hi_rad),
                                'preview', None)
            else:
                lim_args = None
            info = {
                'state': 'ready' if self.node is not None else 'idle',
                'input_state': input_state,
                'constraint_state': self._constraint_state(input_state),
                'preview_path': self._preview_path if input_state == 'preview' else None,
                'input_error': self.input_error,
                'dry_run': not hw_live,
                'hardware_state': self._hw_state,
                'hardware_reason': self._hw_reason,
                'settled_for_selection': self.settled if self.peer is not None and self._hw_state == 'armed' else False,
                'applied_frames': self._hw_applied,
                'tracking_error_deg': round(self._hw_tracking_err_deg, 3),
                'max_tracking_error_seen_deg': round(self._hw_max_tracking_err_deg, 3),
                'hold_submitted': self._hw_hold_submitted,
                'hold_error': self._hw_hold_error,
                'mode': 'cartesian',
                'deadman_side': self.deadman_side,
                'can_interface': self.can_interface if self.runtime is not None else None,
                'input_topic': self.topic,
                'age_ms': None if age is None else age / 1e6,
                'boost_active': self.boost_active,
                'hardware_gripper_enabled': self.hardware_gripper_enabled,
                'invert_x': self.invert_x,
                'invert_y': self.invert_y,
                'gripper_closed': self.gripper_closed,
                'twist': [0.0] * 6 if stale else [round(v, 4) for v in self.twist],
                'guards': [] if stale else list(self.guards),
                'limited_joints': [] if stale else list(self.limited_joints),
                'manipulability': round(self.manipulability, 4),
                'joint_margin_deg': self.joint_margin_deg,
                'workspace': {'frame': 'base', 'configured_fields': self.workspace_overrides.copy(),
                              'z_min_mm': round(self.z_min_m * 1000, 1),
                              'r_min_mm': round(self.r_min_m * 1000, 1),
                              'base_top_mm': (round(self.workspace['base_top_m'] * 1000, 1)
                                              if 'base_top_m' in self.workspace else None),
                              'r_max_mm': (round(self.r_max_m * 1000, 1)
                                           if self.workspace['r_max_m'] is not None else None)},
                'simulated_joints_deg': self.joints.copy(),
                'simulated_pose_mm_deg': self.pose.copy(),
                'simulated_gripper_mm': self.width,
                'recent_events': list(self._events),
            }
        info['limits'] = self._compute_limit_info(*lim_args) if lim_args is not None else None
        return info

    def dispatch(self, action, args):
        allowed = {
            'start': {'input_topic', 'invert_x', 'invert_y'},
            'exit_teaching_and_hold': {'workspace_clear', 'take_control'},
            'arm': {'workspace_clear', 'take_control', 'enable_gripper', 'invert_x', 'invert_y'},
            'disarm': set(),
            'info': set(),
            'trace': set(),
            'stop': set(),
        }
        if action not in allowed:
            raise ValueError('Unsupported teleop_control action')
        # Agent Core injects canvas-wired `input_topic` on every action call, not only `start`.
        extra = set(args) - allowed[action] - {'_tool_name', 'action', 'instance_id', 'input_topic'}
        if extra:
            raise ValueError(f'Unsupported parameter(s) for teleop_control {action}: {sorted(extra)}')
        if action == 'trace':
            with self.lock:
                return {'hardware_state': self._hw_state, 'hardware_reason': self._hw_reason,
                        'samples': list(self._trace)}
        if action == 'stop':
            self.stop()
            with self.lock:
                return {'state': 'idle', 'input_state': 'idle', 'dry_run': True,
                        'hardware_state': self._hw_state, 'hold_error': self._hw_hold_error}
        if action == 'exit_teaching_and_hold':
            return self._exit_teaching(args)
        if action == 'arm':
            return self._arm(args)
        if action == 'disarm':
            return self.disarm()
        if action == 'start':
            with self.lock:
                invert_x = _opt_bool(args, 'invert_x', self._default_invert_x)
                invert_y = _opt_bool(args, 'invert_y', self._default_invert_y)
                hw_busy = self._hw_state != 'disarmed' or (self.peer is not None and self.peer.hardware_state() != 'disarmed')
                if hw_busy and (invert_x, invert_y) != (self.invert_x, self.invert_y):
                    raise RuntimeError('Disarm before changing viewpoint orientation.')
                self._bind(args.get('input_topic'))
                self.apply_viewpoint(invert_x, invert_y)
        return self._snapshot_info()
