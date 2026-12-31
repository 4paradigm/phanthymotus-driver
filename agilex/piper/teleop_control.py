"""PiPER Cartesian gamepad teleoperation (guarded CAN runtime).

`start` binds the gamepad topic for input monitoring only (never opens CAN or
runs virtual simulation). Explicit `arm` shares the single PiperRuntime CAN
handle, operation mutex, motion permission gate, measured feedback freshness
checks, and measured hold.
"""
from collections import deque
import json
import math
import re
import threading
import time
from time import monotonic_ns

import numpy as np

from agilex.piper.completion import submit_action
from agilex.piper.intent_motion import fresh
from agilex.piper.monitor import InputSession, RosPublisher, fresh_gripper, teleop_status
from agilex.piper.teleop_kinematics import (
    SHOULDER_Z_M, TIP_OFFSET_Z_M, WORKSPACE_GUARDS, _PiperKinematics,
    _soft_bounds_rad, follows_pivot, line_origin, path_reference, workspace_margins, workspace_violation,
)
from agilex.piper.user_motion import euler
from agilex.piper import gamepad_contract as contract
from common.vendor_runtime import action_schema, tool

NAME = 'teleop_control'
AXES = ('lx', 'ly', 'rx', 'ry', 'dpad_x')
BUTTONS = ('cross', 'circle', 'triangle', 'square', 'l1', 'r1', 'ps')
MAX_AGE = contract.MAX_GAMEPAD_AGE_NS

# Speed and slew defaults for desktop fine-positioning rates
# (150 ms watchdog = 7.5 missed frames at 50 Hz DualSense publish rate; real-PiPER
# dynamic response and physical workspace still require supervised site calibration).
DEFAULT_LIN_SPEED = 0.08     # m/s
DEFAULT_ANG_SPEED = 0.35     # rad/s
# Fine alignment only: 0.5 deg/tick at 20 Hz before slew/step/lead limits.
# Engineering cap, not a payload rating; never scale wrist trim with boost.
WRIST_SPEED = math.radians(10)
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
# Unlike single-shot arm_control/move_joint (capped at 10% for full-stroke goals),
# 20 Hz teleop streams bounded increments (<=1.5 deg/tick, <=0.08 m/s) and needs
# tracking headroom to avoid lag/divergence. Unloaded PiPER #018 evidence: 20% was
# exercised across >4,000 dual-arm frames (step=1.5 deg, lead=4.0 deg, max_err=6.0 deg,
# peak 0.83-3.36 deg); 28% ran 2,770 frames (peak 4.12 deg); 10% ran in baseline
# (step=0.6 deg). 30% is an unloaded engineering ceiling, not a payload rating —
# start lower (e.g. 10% with a smaller step) on new stations or loads and re-verify.
DEFAULT_HW_RATE_HZ = 20.0
DEFAULT_SPEED_PERCENT = 20
MAX_SPEED_PERCENT = 30
DEFAULT_MAX_HW_STEP_DEG = 1.5
DEFAULT_MAX_LEAD_DEG = 4.0
DEFAULT_MAX_TRACKING_ERR_DEG = 6.0
MAX_TRACKING_ERR_DEG = DEFAULT_MAX_TRACKING_ERR_DEG  # Highest setting exercised on unloaded #018
# Engineering estimates, not measured stall limits: require 10% of the
# default step toward a sustained target within nine nominal 20 Hz periods.
# Uses elapsed time; validate startup lag and encoder noise per installation.
STALL_PROGRESS_DEG = 0.15
STALL_TIMEOUT_S = 0.45
DUAL_SETTLE_TIMEOUT_S = 3.0
DEFAULT_GRIPPER_TORQUE_NM = 0.5
RECENT_EVENTS_MAXLEN = 30

FATAL_INPUT_STATES = frozenset(('ps_stop', 'disconnected', 'invalid_input', 'out_of_order', 'source_changed'))
ALLOWED_TELEOP_KEYS = frozenset({
    'enabled', 'mode', 'arms', 'tip_offset_z_m',
    'linear_speed_m_s', 'angular_speed_rad_s', 'boost_linear_m_s', 'boost_angular_rad_s',
    'max_linear_accel_m_s2', 'max_angular_accel_rad_s2', 'hardware_rate_hz', 'speed_percent',
    'max_hardware_step_deg', 'max_lead_deg', 'max_tracking_error_deg',
    'hardware_gripper_enabled', 'gripper_torque_nm', 'invert_x', 'invert_y', 'rotation_frame',
    'workspace', 'joint_margin_deg',
})


def _sanitize_log_text(value, *, limit=200):
    cleaned = []
    for ch in str(value):
        if ch in '\r\n\t':
            cleaned.append(' ')
        elif ch.isprintable():
            cleaned.append(ch)
        else:
            cleaned.append(f'\\x{ord(ch):02x}' if ord(ch) <= 0xff else f'\\u{ord(ch):04x}')
    return ''.join(cleaned).strip()[:limit]


def _reject_json_constant(token):
    raise ValueError('invalid_json')


def _validate_pair(value, name, *, low_min=None, high_max=None):
    if not isinstance(value, (list, tuple)) or len(value) != 2:
        raise ValueError(f'{name} must be a 2-element sequence')
    low, high = value
    if any(type(v) is bool or not isinstance(v, (int, float)) or not math.isfinite(v) for v in (low, high)):
        raise ValueError(f'{name} entries must be finite numbers')
    low, high = float(low), float(high)
    if not low < high:
        raise ValueError(f'{name} requires low < high')
    if (low_min is not None and low < low_min) or (high_max is not None and high > high_max):
        raise ValueError(f'{name} must be within [{low_min}, {high_max}]')
    return [low, high]


def _arm_request(request, j1_deg, speed):
    # Arm vertical plane from measured J1: RY down (<0) pitches nose toward base -Z;
    # RX right (>0) tilts a downward-angled gripper to the arm's right (-u_t).
    # D-pad Roll stays base-relative.
    roll, ry, rx = request[3:]
    if roll or not (rx or ry):
        return request
    angle = math.radians(float(j1_deg))
    u_r = np.array([math.cos(angle), math.sin(angle), 0.0])
    u_t = np.array([-u_r[1], u_r[0], 0.0])
    omega = (-ry) * u_t + (-rx) * u_r
    omega *= speed / max(speed, math.hypot(rx, ry))
    return (*request[:3], *omega.tolist())


def _slew_twist(current, target, dt, max_lin_accel, max_ang_accel, *, vector_rotation=False):
    """Rate-limit Cartesian velocity changes smoothly."""
    if dt <= 0.0:
        return tuple(current)
    max_dl = max_lin_accel * dt
    max_da = max_ang_accel * dt
    out = []
    for i, (cur, tgt) in enumerate(zip(current, target)):
        if vector_rotation and i == 3:
            break
        limit = max_dl if i < 3 else max_da
        delta = max(-limit, min(limit, tgt - cur))
        out.append(cur + delta)
    if vector_rotation:
        # Clipping each component separately would distort the tilt axis.
        delta = np.asarray(target[3:], dtype=float) - current[3:]
        norm = float(np.linalg.norm(delta))
        if norm > max_da:
            delta *= max_da / norm
        out.extend((np.asarray(current[3:]) + delta).tolist())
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


def _nudge_workspace_rounding(kin, clamped, previous, measured, bounds, step, lead,
                              lo_deg, hi_deg, before_margins, workspace):
    """Flip at most 1 millidegree outward when SDK rounding crosses a workspace guard."""
    pos, rot, jac = kin.fk_and_jacobian(np.radians(clamped))
    violation = workspace_violation(before_margins, workspace_margins(pos, **workspace))
    if not violation or clamped == previous:
        return clamped, pos, rot, violation
    base_top_m, r_min_m = workspace.get('base_top_m'), workspace['r_min_m']
    normal_guard = violation
    if (normal_guard == 'base_guard' and base_top_m is not None
            and pos[2] - base_top_m > math.hypot(*pos[:2]) - r_min_m):
        normal_guard = 'floor_guard'
    normal = (np.array([0., 0., 1.]) if normal_guard == 'floor_guard'
              else np.array([*pos[:2], 0.]) if normal_guard == 'base_guard'
              else np.array([0., 0., SHOULDER_Z_M]) - pos)
    grad = normal @ jac[:3]
    for idx in np.argsort(-np.abs(grad)):
        idx = int(idx)
        if abs(grad[idx]) < 1e-6:
            break
        cand_val = round((clamped[idx] + 0.001 * (1 if grad[idx] > 0 else -1)) * 1000) / 1000
        low = max(bounds[idx][0], min(previous[idx], lo_deg[idx]))
        high = min(bounds[idx][1], max(previous[idx], hi_deg[idx]))
        if cand_val != _bounded_target(cand_val, previous[idx], measured[idx], low, high, step, lead):
            continue
        cand = (*clamped[:idx], cand_val, *clamped[idx + 1:])
        p_cand, r_cand, _ = kin.fk_and_jacobian(np.radians(cand))
        if not workspace_violation(before_margins, workspace_margins(p_cand, **workspace)):
            return cand, p_cand, r_cand, None
    return clamped, pos, rot, violation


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
    """Map gamepad axes into a clamped base-frame 6-DoF Cartesian velocity."""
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


_UNSET = object()


class TeleopControl:
    def __init__(self, ros2, config, runtime=None, *, lock=None, peer=None,
                 register_hooks=True, completions=_UNSET):
        self.ros = ros2
        self.runtime = runtime
        self.peer = peer
        self.shutdown_pending = False
        if completions is _UNSET:
            self.completions = getattr(runtime, 'completions', None) if config.get('async_actions', True) else None
        else:
            self.completions = completions
        self._armed_at_ns = 0
        # Lock hierarchy: _hw_lifecycle -> lock.
        self.lock = threading.RLock() if lock is None else lock
        self._hw_lifecycle = threading.RLock()
        self._hw_cancel = threading.Event()
        self._teaching_exit_done = threading.Event()
        self._teaching_exit_done.set()
        self._teaching_exit_thread = None
        self._hw_thread = None
        self.clock = contract.host_clock_id()
        raw_bounds = config.get('joint_limits_deg')
        if raw_bounds is not None:
            if not isinstance(raw_bounds, (list, tuple)) or len(raw_bounds) != 6:
                raise ValueError('joint_limits_deg must be a 6-element sequence of [low, high] pairs')
            self.bounds = [_validate_pair(pair, f'joint_limits_deg[{i}]') for i, pair in enumerate(raw_bounds)]
        else:
            self.bounds = None
        self.grip = _validate_pair(config.get('gripper_limits_mm', [0, 70]), 'gripper_limits_mm',
                                   low_min=0.0, high_max=200.0)
        cfg = config.get('teleop_control') or {}
        if not isinstance(cfg, dict):
            raise ValueError('teleop_control config must be a mapping')
        unknown_cfg = sorted(set(cfg) - ALLOWED_TELEOP_KEYS)
        if unknown_cfg:
            raise ValueError(f'Unknown teleop_control setting(s): {unknown_cfg}')
        self.deadman_side = peer.side if peer is not None else 'any'
        self.can_interface = config.get('can_interface', 'can0')
        self.tip_offset_z_m = _cfg_num(cfg, 'tip_offset_z_m', TIP_OFFSET_Z_M, 0.0, 0.30)
        self.lin_speed = _cfg_num(cfg, 'linear_speed_m_s', DEFAULT_LIN_SPEED, 0.01, MAX_LIN_SPEED)
        self.rotation_frame = cfg.get('rotation_frame', 'base')
        if self.rotation_frame not in ('base', 'arm'):
            raise ValueError('rotation_frame must be base or arm.')
        self.ang_speed = _cfg_num(cfg, 'angular_speed_rad_s', DEFAULT_ANG_SPEED, 0.05, MAX_ANG_SPEED)
        self.boost_lin = _cfg_num(cfg, 'boost_linear_m_s', max(DEFAULT_BOOST_LIN, self.lin_speed),
                                  self.lin_speed, MAX_LIN_SPEED)
        self.boost_ang = _cfg_num(cfg, 'boost_angular_rad_s', max(DEFAULT_BOOST_ANG, self.ang_speed),
                                  self.ang_speed, MAX_ANG_SPEED)
        self.lin_accel = _cfg_num(cfg, 'max_linear_accel_m_s2', DEFAULT_LIN_ACCEL, 0.05, 5.0)
        self.ang_accel = _cfg_num(cfg, 'max_angular_accel_rad_s2', DEFAULT_ANG_ACCEL, 0.2, 10.0)
        self.hardware_rate_hz = _cfg_num(cfg, 'hardware_rate_hz', DEFAULT_HW_RATE_HZ, 5.0, 50.0)
        self.speed_percent = _cfg_num(cfg, 'speed_percent', DEFAULT_SPEED_PERCENT, 1, MAX_SPEED_PERCENT, integer=True)
        self.max_hw_step_deg = _cfg_num(cfg, 'max_hardware_step_deg', DEFAULT_MAX_HW_STEP_DEG, 0.1, 5.0)
        self.max_lead_deg = _cfg_num(cfg, 'max_lead_deg', DEFAULT_MAX_LEAD_DEG, 0.2, 5.0)
        self.max_tracking_err_deg = _cfg_num(
            cfg, 'max_tracking_error_deg', DEFAULT_MAX_TRACKING_ERR_DEG,
            max(0.5, self.max_lead_deg), MAX_TRACKING_ERR_DEG,
        )
        self._default_hw_gripper = _cfg_bool(cfg, 'hardware_gripper_enabled', False)
        self.gripper_torque_nm = _cfg_num(cfg, 'gripper_torque_nm', DEFAULT_GRIPPER_TORQUE_NM, 0.05, 1.0)
        # Per-session viewpoint overrides default to YAML config and revert on disarm.
        self._default_invert_x = _cfg_bool(cfg, 'invert_x', False)
        self._default_invert_y = _cfg_bool(cfg, 'invert_y', False)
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
        if 'joint_margin_deg' in ws and 'joint_margin_deg' in cfg:
            raise ValueError('Specify joint_margin_deg only once')
        self.joint_margin_deg = _cfg_num(ws if 'joint_margin_deg' in ws else cfg,
                                         'joint_margin_deg', DEFAULT_JOINT_MARGIN_DEG, 0.0, 20.0)
        self._kin = _PiperKinematics(tip_offset_z_m=self.tip_offset_z_m)
        self.node = self._input_session = None
        self._status = self._status_error = None
        self._status_topics = []
        self._ros_namespace = ''
        if runtime is not None:
            prefix = runtime.topic.rsplit('/', 1)[0]
            raw_ns = prefix.strip('/').removesuffix('/piper').strip('/')
            self._ros_namespace = re.sub(r'[^A-Za-z0-9_]', '_', raw_ns).strip('_')
            if self.deadman_side != 'right':
                self._status_topics = [{'topic': prefix + '/teleop_status', 'format': 'data/json'}]
        self._hw_state = 'disarmed'
        self._hw_reason = None
        self._hw_hold_submitted = False
        self._hw_hold_error = None
        self._hw_applied = 0
        self._hw_tracking_err_deg = 0.0
        self._hw_max_tracking_err_deg = 0.0
        self._input_fault = None
        self._release_epoch = 0
        self._events = deque(maxlen=RECENT_EVENTS_MAXLEN)
        self._pending_prints = deque(maxlen=64)
        self._trace = deque(maxlen=40)
        self._reset()
        if register_hooks:
            self.register_runtime_hooks()

    def register_runtime_hooks(self):
        if self.runtime is not None:
            self.runtime.register_cancel_hook(NAME, self._cancel_own_runtime_locked)

    def _queue_event_locked(self, kind, detail=None):
        entry = {'ts_ms': int(time.time() * 1000), 'event': kind}
        if detail is not None:
            entry['detail'] = _sanitize_log_text(detail, limit=200)
        self._events.append(entry)
        if kind in ('guards', 'gripper_dropped') or kind.startswith('input_'):
            now = time.monotonic()
            last = self._last_input_print.get(kind)
            if last is not None and now - last < 1.0:
                return
            self._last_input_print[kind] = now
        suffix = f' {entry["detail"]}' if 'detail' in entry else ''
        self._pending_prints.append(f'[teleop_control] {kind}{suffix}')

    def flush_prints(self):
        while True:
            with self.lock:
                if not self._pending_prints:
                    return
                line = self._pending_prints.popleft()
            print(line, flush=True)

    def record_event(self, kind, detail=None):
        with self.lock:
            self._queue_event_locked(kind, detail)
        self.flush_prints()

    def _clear_feedback(self):
        self.joints = self.pose = self._limits = self._feedback_at = None
        self.width = self.gripper_closed = None
        self._settled_stamp = None

    def _reset(self):
        self.topic = self.source = self.stamp = None
        self.seq = -1
        self.input_state = 'idle'
        self.input_error = None
        self.released = False
        self.boost_toggled = False
        self.boost_active = False
        self.twist = (0.0,) * 6
        self._hw_target_twist = (0.0,) * 6
        self._wrist_dir = 0
        self._tool_tilt = False
        self._cartesian_used = False
        self._hw_pending_gripper = None
        self.guards = []
        self.limited_joints = []
        self.prev_buttons = dict.fromkeys(BUTTONS, False)
        self._clear_feedback()
        self.hardware_gripper_enabled = self._default_hw_gripper
        self.invert_x = self._default_invert_x
        self.invert_y = self._default_invert_y
        self._last_input_print = {}

    def get_tool(self):
        schema = action_schema({
            'start': (['input_topic'],
                      'Bind gamepad for input monitoring only (never opens CAN)'),
            'exit_teaching_and_hold': (['workspace_clear', 'take_control'],
                'Exit stopped teaching and hold the measured pose. Wait for confirmed completion. '
                'Requires a stationary, enabled arm and fresh released input. Does not arm teleop.'),
            'arm': (['workspace_clear', 'take_control', 'enable_gripper', 'invert_x', 'invert_y'],
                    'Enable guarded real-arm CAN teleoperation on shared PiperRuntime. '
                    'Returns immediately with hardware_state="arming"; check info for '
                    'armed/streaming or takeover failure in hardware_reason.'),
            'disarm': ([], 'Stop hardware teleoperation and submit measured-pose hold. '
                           'May return state="running" during teardown; wait for ACP completion or check info.'),
            'info': ([], 'Read input health, requested twist, hardware state, and last real feedback'),
            'trace': ([], 'Read the last 40 hardware feedback samples and preceding targets'),
            'stop': ([], 'Disarm, unbind gamepad, and clear stop_unconfirmed after inspection. '
                         'May return state="running" during teardown; wait for ACP completion or '
                         'check info for final idle/stop_unconfirmed state.'),
        }, {
            'input_topic': {'type': 'string', 'description': 'Connected gamepad topic'},
            'workspace_clear': {'type': 'boolean', 'enum': [False, True], 'default': False,
                                'description': 'Confirm the physical workspace is clear'},
            'take_control': {'type': 'boolean', 'enum': [False, True], 'default': False,
                             'description': 'Confirm exclusive operator control of the arm'},
            'enable_gripper': {'type': 'boolean', 'enum': [False, True], 'default': self._default_hw_gripper,
                               'description': 'Enable hardware gripper commands (Circle/Square/Cross) for this session'},
            'invert_x': {'type': 'boolean', 'enum': [False, True], 'default': self._default_invert_x,
                         'description': 'Invert base-frame X stick direction (front-facing operator) for this session'},
            'invert_y': {'type': 'boolean', 'enum': [False, True], 'default': self._default_invert_y,
                         'description': 'Invert base-frame Y stick direction (front-facing operator) for this session'},
        })
        schema.update({
            'additionalProperties': False,
            'x-resource': 'arm',
            'x-manual-execution': True,
            'x-is-dangerous': True,
            'x-hooks': {h: {'action': 'disarm'} for h in ('on_interrupt_motion', 'on_interrupt_all')},
        })
        if self.completions is not None:
            schema['x-completion'] = {'actions': ['exit_teaching_and_hold', 'disarm', 'stop'], 'timeout': 45}
        result = tool(NAME, 'actuator',
                      'Cartesian gamepad teleoperation (input-only on start; explicit arm for guarded CAN control).',
                      schema, topic_in=[{'format': contract.GAMEPAD_FORMAT}], topic_out=self._status_topics)
        result['title'] = 'Teleop Control'
        return result

    def get_tools(self):
        return [self.get_tool()]

    def start(self):
        # Bundle startup must not subscribe or open CAN before the canvas binds a topic.
        pass

    def _publish_status(self, node):
        # Never wait for the motion worker or publish DDS data under its lock.
        if not self.lock.acquire(blocking=False):
            return
        try:
            publisher = self._status
            if self.node is not node or publisher is None:
                return
            arms = {'单臂' if self.peer is None else '左臂': self.snapshot_info()}
            if self.peer is not None:
                arms['右臂'] = self.peer.snapshot_info()
            enabled = self.runtime.motion_enabled
        except Exception as exc:
            self._status_error = _sanitize_log_text(exc)
            return
        finally:
            self.lock.release()
        try:
            publisher.publish('data/json', teleop_status(arms, enabled))
            status_error = None
        except Exception as exc:
            status_error = _sanitize_log_text(exc)
        with self.lock:
            if self._status is publisher:
                self._status_error = status_error

    def _bind(self, topic):
        if self.shutdown_pending:
            raise RuntimeError('Teleop shutdown pending.')
        if not isinstance(topic, str) or not topic.strip():
            raise ValueError('Connect one gamepad input topic first.')
        if self.node is not None:
            if self._input_session is not None and self._input_session.error:
                raise RuntimeError(self._input_session.error)
            if self.topic == topic:
                if self.peer is not None:
                    self.peer.attach_shared_input(self)
                return
            raise RuntimeError('Stop before rebinding the gamepad.')
        if self._input_session is not None or self._status is not None:
            raise RuntimeError('Previous input cleanup not confirmed. Retry stop.')
        if not self.ros or self.ros.ctx_core is None:
            raise RuntimeError('Core ROS context is required to bind gamepad input.')
        from rclpy.node import Node
        from rclpy.qos import qos_profile_sensor_data
        from std_msgs.msg import String

        node_name = f'piper_gamepad_teleop_{self._ros_namespace}' if self._ros_namespace else 'piper_gamepad_teleop'
        node = Node(node_name, context=self.ros.ctx_core)
        try:
            node.create_subscription(String, topic, lambda msg: self._receive(node, msg.data),
                                     qos_profile_sensor_data)
            self.node, self.topic, self.input_state, self.input_error = node, topic, 'waiting', None
            if self.peer is not None:
                self.peer.attach_shared_input(self)
            self._input_session = InputSession(self.ros, node)
        except BaseException:
            self.node, self.topic, self.input_state, self.input_error = None, None, 'idle', None
            if self.peer is not None:
                self.peer.detach_shared_input()
            node.destroy_node()
            raise
        if self._status_topics:
            try:
                # Independent timer: a failed subscription must remain diagnosable.
                status_ns = f'{self._ros_namespace}/teleop_status' if self._ros_namespace else 'teleop_status'
                self._status = RosPublisher(self.ros, status_ns, self._status_topics, .5,
                                            lambda: self._publish_status(node), input_session=True)
                self._status_error = None
            except Exception as exc:
                self._status_error = _sanitize_log_text(exc)
                self._queue_event_locked('status_unavailable', self._status_error)

    def _check_hw_active(self):
        if self._hw_cancel.is_set() or (self.runtime is not None and self.runtime.cancel.is_set()):
            raise RuntimeError('Teleop hardware session cancelled.')
        self.runtime.require_motion_permission()
        if self.peer is not None:
            self.peer.require_motion_permission()
        if self.runtime.driver is not None and self.runtime.driver.cancelled.is_set():
            raise RuntimeError('Operation cancelled')

    def require_released_input(self):
        with self.lock:
            if self.node is None:
                raise RuntimeError('No gamepad topic bound. Connect and start the input first.')
            if self._input_session is not None and self._input_session.error:
                raise RuntimeError(self._input_session.error)
            if self.stamp is None:
                raise RuntimeError(f'No connected gamepad frame received (input: {self.input_state}).')
            if not 0 <= monotonic_ns() - self.stamp <= MAX_AGE:
                raise RuntimeError('Gamepad input is stale. Check the publisher.')
            if self.prev_buttons['l1'] or self.prev_buttons['r1']:
                raise RuntimeError('Release both deadman buttons before takeover.')
            if self.input_error == 'center_dpad_before_enable':
                raise RuntimeError('Center the D-pad before takeover.')
            if self.input_state != 'ready':
                raise RuntimeError(f'Gamepad not ready (input: {self.input_state}).')

    def request_cancel(self):
        with self.lock:
            if self._hw_state not in ('disarmed', 'stop_unconfirmed'):
                self._hw_cancel.set()

    def require_motion_permission(self):
        if self.runtime is not None:
            self.runtime.require_motion_permission()

    def _cancel_own_runtime_locked(self, *, gripper_only=False):
        """Cancel an active session on self.runtime while self.runtime.lifecycle is held."""
        if gripper_only:
            with self.lock:
                if not self.hardware_gripper_enabled or self._hw_state == 'exiting_teaching':
                    return False
        active = self.runtime.gate.locked() and self.runtime.active_card == NAME
        if active:
            self.runtime.cancel.set()
            if self.runtime.driver is not None:
                self.runtime.driver.cancel_motion()
            self._hw_cancel.set()
            return True
        with self.lock:
            if self._hw_state in ('arming', 'exiting_teaching'):
                self._hw_cancel.set()
                return True
        return False

    def cancel_runtime_if_active(self, *, gripper_only=False):
        """Cancel an active runtime operation or startup window on this session."""
        if self.runtime is None:
            return False
        with self.runtime.lifecycle:
            return self._cancel_own_runtime_locked(gripper_only=gripper_only)

    def is_cancel_requested(self):
        return self._hw_cancel.is_set()

    def hardware_state(self):
        with self.lock:
            return self._hw_state

    def is_settled(self):
        # Callers may already hold the shared session lock. Do not invert
        # lifecycle -> session lock order; a failed readiness check fails closed.
        with self.lock:
            return (self._hw_state == 'armed' and not self._hw_cancel.is_set() and not self._input_fault
                    and self._settled_stamp is not None and fresh(self._settled_stamp)
                    and self.runtime.active_card == NAME and self.runtime.motion_enabled
                    and not self.runtime.cancel.is_set())

    def is_prior_unconfirmed(self):
        with self.lock:
            return (self._hw_state == 'stop_unconfirmed'
                    and (self._hw_thread is None or not self._hw_thread.is_alive()))

    def ingest_validated_frame(self, frame, now):
        self._consume(frame, now)

    def report_invalid_input(self, exc):
        with self.lock:
            self._block('invalid_input', error=exc)

    def attach_shared_input(self, peer):
        with self.lock:
            if self.node is None:
                self.node, self.topic = peer.node, peer.topic
                self.input_state, self.input_error = 'waiting', None

    def detach_shared_input(self):
        with self.lock:
            self.node, self.topic, self.input_state, self.input_error = None, None, 'idle', None

    def _exit_teaching(self, args):
        from agilex.piper.intent_teaching import exit_teaching_and_hold
        from agilex.piper.runtime import confirm

        confirm(args, 'workspace_clear')
        confirm(args, 'take_control')
        with self._hw_lifecycle, self.lock:
            if self.shutdown_pending or self.runtime is None or self._hw_state != 'disarmed':
                raise RuntimeError('Teaching exit requires a disarmed hardware runtime.')
            self.require_released_input()
            self.runtime.require_motion_permission()
            if self.peer is not None:
                self.peer.require_motion_permission()
            self._hw_cancel.clear()
            self._teaching_exit_done.clear()
            self._hw_state = 'exiting_teaching'

        reservation = self.runtime.operation(NAME, 'exit_teaching_and_hold')
        try:
            reservation.__enter__()
        except BaseException:
            with self.lock:
                self._hw_state = 'disarmed'
                self._hw_cancel.clear()
                self._teaching_exit_done.set()
            raise

        switching = False
        switch_completed = False
        failure = None

        def check_exit():
            self._check_hw_active()
            self.require_released_input()

        def on_switch():
            nonlocal switching
            check_exit()
            switching = True

        def execute():
            nonlocal failure, switch_completed
            with self.lock:
                self._teaching_exit_thread = threading.current_thread()
            try:
                with self.runtime.operation(NAME, 'exit_teaching_and_hold'):
                    check_exit()
                    driver = self.runtime.connected(cancel_event=self.runtime.cancel)
                    result = exit_teaching_and_hold(driver, on_switch=on_switch, require_permission=check_exit)
                    switch_completed = True
                    check_exit()
                self.record_event(
                    'teaching_exit',
                    f'side={self.deadman_side} executed={result.get("executed")} '
                    f'mode={result.get("control_mode")} firmware={result.get("firmware")} '
                    f'max_drift={result.get("max_drift_deg")}',
                )
                if self.peer is not None:
                    result = {**result, 'side': self.deadman_side}
                return {**result, 'state': 'completed', 'hardware_state': 'disarmed'}
            except BaseException as exc:
                if switch_completed:
                    failure = f'Mode switch and hold completed, but post-exit check failed: {exc}'
                    raise RuntimeError(failure) from exc
                failure = str(exc)
                raise

        def release():
            # Release runtime ownership before updating state and waking waiters.
            try:
                reservation.__exit__(None, None, None)
            finally:
                with self.lock:
                    self._hw_reason = failure
                    self._hw_state = 'stop_unconfirmed' if switching and failure is not None else 'disarmed'
                    if self._hw_state == 'stop_unconfirmed':
                        self._hw_hold_error = failure
                        self._hw_hold_submitted = False
                    if failure is not None:
                        self._queue_event_locked('teaching_exit_failed', f'side={self.deadman_side} {failure}')
                    self._hw_cancel.clear()
                    self._teaching_exit_thread = None
                    self._teaching_exit_done.set()
                self.flush_prints()

        if self.completions is not None:
            return submit_action(
                self.completions, NAME, 'exit_teaching_and_hold', execute, release=release,
                cancelled=lambda: not switching and (self._hw_cancel.is_set() or self.runtime.cancel.is_set()),
                reserved=True, owner=self.runtime,
            )
        try:
            with self.runtime.reserved_operation(NAME, 'exit_teaching_and_hold'):
                return execute()
        finally:
            release()

    def _arm(self, args):
        from agilex.piper.runtime import confirm
        confirm(args, 'workspace_clear')
        confirm(args, 'take_control')
        with self._hw_lifecycle:
            if self.runtime is None:
                raise RuntimeError('No PiperRuntime is attached; hardware teleoperation is unavailable.')
            with self.lock:
                enable_gripper = _opt_bool(args, 'enable_gripper', self._default_hw_gripper)
                invert_x = _opt_bool(args, 'invert_x', self._default_invert_x)
                invert_y = _opt_bool(args, 'invert_y', self._default_invert_y)
                if self._hw_state == 'stop_unconfirmed':
                    raise RuntimeError('Previous hardware stop was unconfirmed; inspect the robot and call stop first.')
                if self._hw_state == 'exiting_teaching':
                    raise RuntimeError('Teaching exit is still in progress.')
                if not self.topic:
                    raise RuntimeError('Connect and start a gamepad input_topic before arming.')
                if self._hw_thread is not None and self._hw_thread.is_alive():
                    raise RuntimeError('Hardware teleoperation is already active.')
            self.runtime.require_motion_permission()
            if self.peer is not None:
                self.peer.require_motion_permission()
            if self.runtime.gate.locked():
                raise RuntimeError(f'Arm is currently busy with {self.runtime.active_card or "another operation"}.')
            with self.lock:
                if self.shutdown_pending:
                    raise RuntimeError('Teleop shutdown pending.')
                self.require_released_input()
                self.hardware_gripper_enabled = enable_gripper
                self.invert_x = invert_x
                self.invert_y = invert_y
                self._input_fault = None
                self._hw_cancel.clear()
                self._hw_state = 'arming'
                self.boost_active = self.boost_toggled = False
                self._trace.clear()
                self._clear_feedback()
                self._hw_reason = None
                self._hw_hold_submitted = False
                self._hw_hold_error = None
                self._hw_applied = 0
                self._hw_tracking_err_deg = 0.0
                self._hw_max_tracking_err_deg = 0.0
                self._hw_pending_gripper = None
                self._hw_target_twist = (0.0,) * 6
                self._wrist_dir = 0
                self._tool_tilt = False
                self._cartesian_used = False
                self._queue_event_locked(
                    'arm_requested',
                    f'speed={self.speed_percent}% step={self.max_hw_step_deg}deg '
                    f'lead={self.max_lead_deg}deg max_err={self.max_tracking_err_deg}deg '
                    f'gripper={self.hardware_gripper_enabled} invert=({self.invert_x},{self.invert_y})',
                )
            self.flush_prints()
            thread = threading.Thread(target=self._hw_run, name='piper_teleop_hw', daemon=True)
            self._hw_thread = thread
            try:
                thread.start()
            except RuntimeError as exc:
                self._finish_hw('disarmed', str(exc))
                raise
            return self.snapshot_info()

    def _request_disarm_and_join(self, timeout=2.0):
        deadline = time.monotonic() + timeout
        with self._hw_lifecycle, self.lock:
            self.request_cancel()
            thread = self._hw_thread
            teaching_exit_thread = self._teaching_exit_thread
            teaching_exit_done = self._teaching_exit_done
        current = threading.current_thread()
        if thread is not None and thread is not current:
            thread.join(timeout=max(0.0, deadline - time.monotonic()))
            if thread.is_alive():
                return True
        if teaching_exit_thread is current:
            return False
        return not teaching_exit_done.wait(timeout=max(0.0, deadline - time.monotonic()))

    def disarm(self):
        with self._hw_lifecycle:
            if self._request_disarm_and_join():
                raise RuntimeError('Teleop worker is still stopping; disarm not confirmed.')
            return self.snapshot_info()

    def _hw_run(self):
        from agilex.piper.intent_motion import checked_state
        from agilex.piper.user_motion import require_controller_idle, send_target

        try:
            with self.runtime.operation(NAME, 'stream'):
                self._check_hw_active()
                driver = self.runtime.connected(cancel_event=self.runtime.cancel)
                initial = checked_state(driver, ready=True)
                require_controller_idle(driver)
                terminal = self._hw_stream(driver, initial, checked_state, send_target)
        except Exception as exc:
            terminal = {'state': 'disarmed', 'reason': str(exc)}
            self.record_event('hw_fault', str(exc))
        self._finish_hw(**terminal)

    def _finish_hw(self, state, reason, hold_submitted=False, hold_error=None):
        with self.lock:
            if self.peer is not None:
                self.peer.request_cancel()
            self._hw_state = state
            self._hw_reason = reason
            self._hw_hold_submitted = hold_submitted
            self._hw_hold_error = hold_error
            self._settled_stamp = None
            self.boost_active = self.boost_toggled = False
            self.twist = (0.0,) * 6
            self._hw_target_twist = (0.0,) * 6
            self._hw_pending_gripper = None
            self._wrist_dir = 0
            self._tool_tilt = False
            self._cartesian_used = False
            self.hardware_gripper_enabled = self._default_hw_gripper
            self.invert_x = self._default_invert_x
            self.invert_y = self._default_invert_y
            # Clear cancel bit once the session finishes so subsequent dual arms do not abort on tick 1.
            self._hw_cancel.clear()
            self._hw_thread = None

    def _read_gripper(self, driver):
        grip = driver.get_gripper()
        fresh_gripper(grip)
        if grip.error_code or not grip.enabled:
            raise RuntimeError('Gripper feedback reports a fault or disabled motor.')
        low, high = driver.gripper_range()
        return grip.width_mm, grip.width_mm <= (low + high) * 0.5

    def _wrist_step(self, previous, rotation, twist, direction, period, low, high):
        # PiPER J6 and the configured axial TCP share local Z. No IK fallback:
        # saturation must not recruit the other five joints to keep turning.
        axis = rotation[:, 2]
        speed = min(self.ang_speed, WRIST_SPEED,
                    max(0., direction * float(axis @ twist[3:])) + self.ang_accel * period)
        goal = np.radians(previous)
        delta = direction * speed * period
        # Start outside a soft margin only in the retreat direction. Round the
        # soft edge inward to the SDK grid before the shared coordinated clamp.
        low = math.ceil(low * 1000 - 1e-8) / 1000
        high = math.floor(high * 1000 + 1e-8) / 1000
        room = high - previous[5] if direction > 0 else previous[5] - low
        step = min(abs(delta), math.radians(max(0., room)))
        goal[5] += direction * step
        applied = (0., 0., 0., *(axis * (direction * step / period)))
        limited = step < abs(delta)
        return goal, applied, ['joint_limit_guard'] if limited else [], ['J6'] if limited else []

    def _hw_stream(self, driver, initial, checked_state, send_target):
        bounds = driver.joint_bounds_deg()
        lo_rad, hi_rad = _soft_bounds_rad(bounds, self.joint_margin_deg)
        period = 1.0 / self.hardware_rate_hz

        lo_deg, hi_deg = np.degrees(lo_rad), np.degrees(hi_rad)
        feedback_q = tuple(initial.joints_deg)
        measured_pos, measured_rot, pose, limits = self._feedback_geometry(feedback_q, lo_deg, hi_deg)
        initial_at = time.monotonic()
        grip = self._read_gripper(driver) if self.hardware_gripper_enabled else None
        with self.lock:
            if self._hw_cancel.is_set() or self._input_fault:
                raise RuntimeError(self._input_fault or 'Teleop hardware session cancelled.')
            self.joints, self.pose, self._limits, self._feedback_at = feedback_q, pose, limits, initial_at
            if grip is not None:
                self.width, self.gripper_closed = grip
            self.twist = (0.0,) * 6
            self._armed_at_ns = monotonic_ns()
            self._hw_state = 'armed'
            self._queue_event_locked('armed', f'joints={[round(v, 2) for v in initial.joints_deg]}')
        self.flush_prints()

        attempted = False
        needs_release_hold = False
        submitted_epoch = None
        last_grip_command = None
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
                if self.peer is not None and not self.peer.is_settled():
                    raise RuntimeError('Other arm no longer ready; ending dual teleop.')
                if self.input_state != 'active' or self._release_epoch != epoch:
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
                # Snapshot measured geometry once per changed sample. The solver target
                # can lead the encoders; never present it as physical feedback.
                current_q = tuple(measured.joints_deg)
                if current_q != feedback_q:
                    feedback_q = current_q
                    measured_pos, measured_rot, pose, limits = self._feedback_geometry(feedback_q, lo_deg, hi_deg)
                if self.hardware_gripper_enabled:
                    grip = self._read_gripper(driver)

                with self.lock:
                    self.joints, self.pose, self._limits = feedback_q, pose, limits
                    self._feedback_at = tick_start
                    if grip is not None:
                        self.width, self.gripper_closed = grip
                    now_ns = monotonic_ns()
                    if self.stamp is None or not 0 <= now_ns - self.stamp <= MAX_AGE:
                        self._block('stale')
                    # Retain the triggering sample even when the first hardware tick fails.
                    card_state = self._input_fault or self.input_state
                    epoch = self._release_epoch
                    if not self._input_fault and needs_release_hold and epoch != submitted_epoch:
                        card_state = 'ready'  # even a short release between ticks requires a hold
                    target_twist = self._hw_target_twist
                    if self.rotation_frame == 'arm':
                        target_twist = _arm_request(target_twist, feedback_q[0],
                                                    self.boost_ang if self.boost_active else self.ang_speed)
                    wrist = self._wrist_dir
                    tool_tilt = self._tool_tilt
                    # Preserve the last movement through prolonged neutral input.
                    if (self._trace and card_state != 'active' and self._trace[-1]['input_state'] != 'active'
                            and self._trace[-1]['previous_target_deg'] is None):
                        self._trace.pop()
                    self._trace.append({
                        'monotonic_s': tick_start, 'measured_deg': tuple(measured.joints_deg),
                        'previous_target_deg': last_target, 'input_state': card_state,
                        'requested_twist': target_twist, 'wrist_direction': wrist,
                        'previous_guards': tuple(self.guards),
                        'limited_joints': tuple(self.limited_joints),
                    })
                    pending_grip = self._hw_pending_gripper
                    self._hw_pending_gripper = None
                    if pending_grip is not None and card_state != 'active':
                        self._queue_event_locked('gripper_dropped', card_state)
                self.flush_prints()

                if card_state in FATAL_INPUT_STATES or card_state == 'stale':
                    reason = card_state
                    break

                if card_state == 'active':
                    resting = None
                    if last_target is None:
                        max_err = 0.0
                        with self.lock:
                            self._target_pos, self._target_rot = measured_pos, measured_rot
                            self.twist = (0.0,) * 6
                            self._queue_event_locked(
                                'streaming_start',
                                f'joints={[round(v, 2) for v in measured.joints_deg]}',
                            )
                        self.flush_prints()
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
                            self.record_event('diverged', detail)
                            raise RuntimeError(f'Measured joints diverged from teleop tracking target ({detail}).')
                        stalled = _stalled_joint(watches, last_target, measured.joints_deg,
                                                 tick_start, stall_threshold)
                        if stalled is not None:
                            detail = (f'stalled J{stalled + 1} target={last_target[stalled]:.2f} '
                                      f'measured={measured.joints_deg[stalled]:.2f} err={errs[stalled]:.2f}deg')
                            self.record_event('diverged', detail)
                            raise RuntimeError(f'Measured joints diverged from teleop tracking target ({detail}).')

                    with self.lock:
                        cur_twist = self.twist
                        cur_tgt_pos = self._target_pos.copy()
                        cur_tgt_rot = self._target_rot.copy()

                    if max_err > self.max_lead_deg:
                        # Transient overshoot between max_lead_deg and max_tracking_err_deg:
                        # hold last_target until feedback catches up (stall/divergence watchdogs stay active).
                        clamped = last_target
                        applied = (0.0,) * 6
                        guards, limited = ['lead_wait'], []
                    else:
                        if wrist:
                            q_next, applied, guards, limited = self._wrist_step(
                                last_target, cur_tgt_rot, cur_twist, wrist, period, lo_deg[5], hi_deg[5])
                        else:
                            slewed = _slew_twist(cur_twist, target_twist, period, self.lin_accel, self.ang_accel,
                                                 vector_rotation=tool_tilt)
                            q_next, _, _, tgt_pos, tgt_rot, applied, guards, limited, _ = self._kin.step(
                                np.radians(last_target), cur_tgt_pos, cur_tgt_rot, slewed, period,
                                lo_rad, hi_rad,
                                **self.workspace,
                                max_step_rad=math.radians(self.max_hw_step_deg),
                                **({'tool_tilt': True} if tool_tilt else {}),
                            )
                        clamped, scale = _coordinated_target(
                            np.degrees(q_next), last_target, measured.joints_deg, bounds,
                            self.max_hw_step_deg, self.max_lead_deg,
                        )
                        # Rounding and per-axis lead/step clamps can change the Cartesian direction.
                        if last_target == feedback_q:
                            before, before_rot = measured_pos, measured_rot
                        else:
                            before, before_rot, _ = self._kin.fk_and_jacobian(np.radians(last_target))
                        if not wrist and any(applied) and clamped != last_target:
                            clamped, pos, rot, violation = _nudge_workspace_rounding(
                                self._kin, clamped, last_target, measured.joints_deg, bounds,
                                self.max_hw_step_deg, self.max_lead_deg, lo_deg, hi_deg,
                                workspace_margins(before, **self.workspace), self.workspace,
                            )
                        else:
                            pos, rot, _ = self._kin.fk_and_jacobian(np.radians(clamped))
                            violation = workspace_violation(workspace_margins(before, **self.workspace),
                                                            workspace_margins(pos, **self.workspace))
                        if wrist:
                            # Keep the original pivot and synchronize the rounded orientation.
                            tgt_pos, tgt_rot = cur_tgt_pos, rot
                        if not violation and not any(applied) and clamped != last_target:
                            violation = 'path_guard'
                        if not violation and clamped != last_target and not any(applied[:3]):
                            pivot_ref = before if tool_tilt else cur_tgt_pos
                            if not follows_pivot(pivot_ref, pos, before_rot, rot, applied[3:], period, tool_tilt):
                                violation = 'path_guard'
                            elif tool_tilt:
                                tgt_pos = pos.copy()
                        if not violation and clamped != last_target and any(applied[:3]):
                            eff_vel = np.asarray(applied[:3], dtype=float)
                            ws_guarded = any(g in WORKSPACE_GUARDS for g in guards)
                            if ws_guarded:
                                path_ref = before
                            else:
                                eff_dir = eff_vel / float(np.linalg.norm(eff_vel))
                                path_ref = line_origin(before, cur_tgt_pos, eff_dir)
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

                    with self.lock:
                        still_live = (not self._input_fault and self.input_state == 'active'
                                      and self._release_epoch == epoch)
                        if still_live:
                            if max_err <= self.max_lead_deg:
                                self._target_pos, self._target_rot = tgt_pos, tgt_rot
                            self.twist = applied
                            self.guards = guards
                            self.limited_joints = limited
                            guards_key = (tuple(guards), tuple(limited))
                            if guards_key != last_guards_logged:
                                last_guards_logged = guards_key
                                if guards:
                                    self._queue_event_locked('guards', f'guards={guards} limited={limited}')
                    self.flush_prints()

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
                                self._queue_event_locked(
                                    'stream',
                                    f'frames={self._hw_applied} joints={[round(v, 1) for v in measured.joints_deg]} '
                                    f'target_pose_mm={[round(float(v) * 1000, 1) for v in pos]} '
                                    f'wrist_direction={wrist} requested_twist={[round(v, 4) for v in target_twist]} '
                                    f'err={self._hw_tracking_err_deg:.2f}deg max_err={self._hw_max_tracking_err_deg:.2f}deg '
                                    f'guards={guards}',
                                )
                        self.flush_prints()
                    if still_live:
                        with self.lock:
                            self._hw_state = 'streaming'

                    if not still_live and pending_grip is not None:
                        self.record_event('gripper_dropped', 'activation lost before submission')
                    if still_live and pending_grip is not None and self.hardware_gripper_enabled:
                        # A wide grasp can remain above half stroke after a close.
                        # Resolve toggle on the worker, after any in-flight command.
                        if pending_grip == 'toggle':
                            closed = grip[1] if last_grip_command is None else last_grip_command == self.grip[0]
                            pending_grip = self.grip[1] if closed else self.grip[0]
                        driver.command_gripper(
                            pending_grip, self.gripper_torque_nm,
                            require_enabled=True, require_permission=require_live_input,
                        )
                        last_grip_command = pending_grip
                        self.record_event('gripper_cmd', f'width_mm={pending_grip:.1f}')
                else:
                    if needs_release_hold:
                        send_target(driver, measured.joints_deg, self.speed_percent, 'joints',
                                    self._check_hw_active, hold=True)
                        needs_release_hold = False
                        resting = None
                        self.record_event('release_hold', f'joints={[round(v, 2) for v in measured.joints_deg]}')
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
                            except RuntimeError as exc:
                                if (getattr(exc, 'failure_code', None) != 'controller_still_moving'
                                        or rest_elapsed >= DUAL_SETTLE_TIMEOUT_S):
                                    raise
                        with self.lock:
                            self._settled_stamp = (measured.feedback_time
                                                   if controller_idle and self.input_state != 'active' else None)
                    last_target = None
                    watches = [None] * 6
                    last_guards_logged = ()
                    with self.lock:
                        self.twist = (0.0,) * 6
                        self.guards = []
                        self.limited_joints = []
                        self._hw_tracking_err_deg = 0.0
                        self._hw_state = 'armed'

                # Check cancellation at the tick boundary even on overruns.
                self._hw_cancel.wait(max(0.0, period - (time.monotonic() - tick_start)))
        except Exception as exc:
            reason = str(exc)

        with self.lock:
            if self.peer is not None:
                self.peer.request_cancel()
            self._hw_state = 'disarming'
            self._drop_gripper('disarming')
            self._queue_event_locked(
                'disarming',
                f'reason={reason} frames={self._hw_applied} max_err={self._hw_max_tracking_err_deg:.2f}deg',
            )
        self.flush_prints()
        if attempted:
            def require_hold_owner():
                if self.runtime.active_card != NAME or self.runtime.driver is not driver:
                    raise RuntimeError('Teleop no longer owns the arm.')

            try:
                hold_pose = checked_state(driver, ready=True).joints_deg
                send_target(driver, hold_pose, self.speed_percent, 'joints', require_hold_owner, hold=True)
                self.record_event('hold_ok', f'joints={[round(v, 2) for v in hold_pose]}')
            except Exception as exc:
                self.record_event('hold_failed', str(exc))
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
            # Reachable on re-entrant stop() from teaching_exit_thread, where join returns False.
            if self._hw_state == 'exiting_teaching':
                raise RuntimeError('Teaching exit cancellation pending; check status before retrying.')
            if self._hw_thread is not None and self._hw_thread.is_alive():
                raise RuntimeError('Teleop worker is still stopping; stop not confirmed.')
            session = self._input_session
            status = self._status
            self.node = None
            self._reset()
            if status is None:
                self._status_error = None
            self._hw_cancel.clear()
            if was_unconfirmed and self._hw_state == 'stop_unconfirmed':
                self._hw_state = 'disarmed'
                self._hw_hold_error = None
        try:
            if session is not None:  # right peer never owns the shared subscription
                session.close()
                with self.lock:
                    self._input_session = None
        finally:
            if status is not None:
                status.close()
                with self.lock:
                    self._status = self._status_error = None

    def _drop_gripper(self, reason):
        if self._hw_pending_gripper is not None:
            self._hw_pending_gripper = None
            self._queue_event_locked('gripper_dropped', reason)

    def _block(self, reason, *, error=None):
        prev_state = self.input_state
        prev_error = self.input_error
        if self._hw_state == 'exiting_teaching':
            self._hw_cancel.set()
        if prev_state == 'active':
            self._release_epoch += 1
        self._drop_gripper(reason)
        self._wrist_dir = 0
        self._tool_tilt = False
        self._cartesian_used = False
        # A following neutral frame must not erase a fault between worker ticks.
        if self._hw_state in ('arming', 'armed', 'streaming') and (
                reason in FATAL_INPUT_STATES or reason == 'stale'):
            self._input_fault = self._input_fault or reason
        self.input_state = reason
        self.input_error = None if error is None else _sanitize_log_text(error, limit=160)
        self.released = False
        self.boost_active = False
        self.twist = (0.0,) * 6
        self._hw_target_twist = (0.0,) * 6
        self.guards = []
        self.limited_joints = []
        if reason in FATAL_INPUT_STATES or reason == 'stale':
            self.boost_toggled = False
        if ((prev_state != reason and (reason in FATAL_INPUT_STATES or reason == 'stale'))
                or (reason == 'release_required' and self.input_error is not None
                    and (prev_state != reason or prev_error != self.input_error))):
            self._queue_event_locked(f'input_{reason}', self.input_error)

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
                frame = contract.validate_gamepad_input(
                    json.loads(raw, parse_constant=_reject_json_constant),
                    clock_id=self.clock, now_ns=now, max_age_ns=MAX_AGE)
            except (ValueError, TypeError, OverflowError, RecursionError) as exc:
                if self.peer is not None:
                    self.peer.deliver_input_error(exc)
                self._block('invalid_input', error=exc)
            else:
                self._consume(frame, now)
                if self.peer is not None:
                    self.peer.deliver_frame(frame, now)
        self.flush_prints()
        if self.peer is not None:
            self.peer.flush_prints()

    def _consume(self, frame, now):
        with self.lock:
            # Publishers may emit disconnected heartbeats before the first device epoch.
            # Never bind these placeholders or change a live session's owner.
            curr_buttons = {k: frame['controls']['buttons'][k]['pressed'] for k in BUTTONS}
            if (frame['deadman_left'], frame['deadman_right']) != (curr_buttons['l1'], curr_buttons['r1']):
                return self._block('invalid_input', error='Inconsistent gamepad deadman flags.')
            if frame['active'] and not (curr_buttons['l1'] or curr_buttons['r1']):
                return self._block('invalid_input', error='Active gamepad without deadman.')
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
            # Fall through after _block('stale') instead of returning: _block clears
            # self.released (so a held late frame hits release_required, never active)
            # and latches _input_fault='stale' while armed/streaming. Updating self.stamp
            # lets a later fresh released frame recover a disarmed card to ready.
            if self.stamp is not None and now - self.stamp > MAX_AGE:
                self._block('stale')
            self.source, self.seq, self.stamp = source, frame['sequence'], stamp
            self.input_error = None
            if not frame['connected']:
                return self._block('disconnected')
            prev_buttons = self.prev_buttons
            self.prev_buttons = curr_buttons
            if curr_buttons['ps']:
                return self._block('ps_stop')
            # Frames queued before CAN takeover cannot enable motion or toggle boost.
            if self._hw_state in ('armed', 'streaming') and stamp <= self._armed_at_ns:
                return self._block('release_required')
            if self._hw_state == 'arming' and (frame['active'] or self.input_state == 'release_required'):
                return self._block('release_required')
            held = self._deadman_held(frame)
            if self.deadman_side != 'any':
                # Both consumers require a released frame between arm selections.
                if frame['deadman_right' if self.deadman_side == 'left' else 'deadman_left']:
                    self.boost_toggled = False
                    return self._block('release_required')
            if self._hw_state == 'exiting_teaching' and (frame['active'] or held):
                return self._block('release_required')
            wrist = frame['controls']['axes']['dpad_y']['value'][0]
            if not held:
                if wrist:
                    return self._block('release_required', error='center_dpad_before_enable')
                self._wrist_dir = 0
                self._tool_tilt = False
                self._cartesian_used = False
                if self.input_state == 'active':
                    self._release_epoch += 1
                self._drop_gripper('deadman released')
                self.released = True
                self.input_state = 'ready'
                self.twist = self._hw_target_twist = (0.0,) * 6
                self.guards, self.limited_joints, self.boost_active = [], [], False
                return
            if not self.released or not frame['active']:
                return self._block('release_required')
            if self.peer is not None and (self._hw_state != 'disarmed' or self.peer.hardware_state() != 'disarmed'):
                if (self._hw_state not in ('armed', 'streaming') or self.peer.hardware_state() != 'armed'
                        or self.peer.is_cancel_requested()):
                    return self._block('release_required', error='waiting_for_both_arms_armed')
                if not self.peer.is_settled():
                    return self._block('release_required', error='waiting_for_peer_settle')
                if not self.is_settled() and self.input_state != 'active':
                    return self._block('release_required', error='waiting_for_arm_settle')
                self._settled_stamp = None

            if self._hw_state == 'disarming':
                self._wrist_dir = 0
                self.twist = self._hw_target_twist = (0.0,) * 6
                return

            # One gesture per deadman press. A cancelled trim invalidates even
            # an in-flight submission via _block's release epoch and hold path.
            axes = {k: frame['controls']['axes'][k]['value'][0] for k in (*AXES, 'l2', 'r2')}
            if self._wrist_dir and wrist != self._wrist_dir:
                return self._block('release_required', error='release_after_wrist_trim')
            if wrist:
                if (self.input_state != 'active' or self._cartesian_used or any(axes.values())
                        or curr_buttons['l1'] == curr_buttons['r1']
                        or any(curr_buttons[b] != prev_buttons[b] for b in ('l1', 'r1'))
                        or any(curr_buttons[b] for b in ('circle', 'square', 'cross', 'triangle'))):
                    return self._block('release_required', error='wrist_requires_neutral_enable')
                self._wrist_dir = int(wrist)
                self._tool_tilt = False
                self.boost_active = self.boost_toggled = False
                self._hw_target_twist = (0.0,) * 6
                return
            if self.rotation_frame == 'arm' and axes['dpad_x'] and (axes['rx'] or axes['ry']):
                return self._block('release_required', error='mixed_rotation_frames')
            if self.rotation_frame == 'arm':
                if axes['rx'] or axes['ry']:
                    self._tool_tilt = True
                elif axes['dpad_x']:
                    self._tool_tilt = False
            if any(axes.values()) or any(curr_buttons[b] for b in ('circle', 'square', 'cross')):
                self._cartesian_used = True
            if curr_buttons['triangle'] and not prev_buttons.get('triangle', False):
                self.boost_toggled = not self.boost_toggled
            self.boost_active = bool(frame['boost'] or self.boost_toggled)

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

            # Hardware mode: keep ROS callback strictly non-blocking; 20Hz worker performs IK & CAN writes.
            if self._hw_state in ('armed', 'streaming'):
                self._hw_target_twist = target_twist
                if self.hardware_gripper_enabled:
                    if curr_buttons['circle'] and not prev_buttons.get('circle', False):
                        self._hw_pending_gripper = self.grip[1]
                    elif curr_buttons['square'] and not prev_buttons.get('square', False):
                        self._hw_pending_gripper = self.grip[0]
                    elif curr_buttons['cross'] and not prev_buttons.get('cross', False):
                        self._hw_pending_gripper = 'toggle'
                self.input_state = 'active'
                return

            # Disarmed input-only mode: expose live requested twist without IK/SVD or simulated motion.
            self.twist = target_twist
            self.input_state = 'active'

    def _feedback_geometry(self, q, lo, hi):
        p, rot, jac = self._kin.fk_and_jacobian(np.radians(q))
        pose = [round(float(v) * 1000, 2) for v in p] + [round(v, 2) for v in euler(rot)]
        margins = np.minimum(hi - q, q - lo)
        clearance = workspace_margins(p, **self.workspace)
        return p, rot, pose, {
            'source': 'last_feedback',
            'tilt_from_down_deg': round(math.degrees(math.acos(float(np.clip(-rot[2, 2], -1, 1)))), 2),
            'soft_margin_deg': margins.round(3).tolist(),
            'nearest_joint': f'J{int(np.argmin(margins)) + 1}',
            'base_margin_mm': round(clearance['base_guard'] * 1000, 1),
            'floor_margin_mm': round(clearance['floor_guard'] * 1000, 1),
            'reach_margin_mm': round(clearance['reach_guard'] * 1000, 1) if 'reach_guard' in clearance else None,
            'sigma_min': round(float(np.linalg.svd(jac, compute_uv=False)[-1]), 5),
        }

    def _constraint_state(self, input_state):
        if self._hw_state != 'streaming' or input_state != 'active':
            return 'inactive'
        if any(g != 'singularity_slowdown' for g in self.guards):
            return 'limited' if any(self.twist) else 'blocked'
        return 'damped' if self.guards else 'clear'

    def snapshot_info(self):
        with self.lock:
            age = None if self.stamp is None else monotonic_ns() - self.stamp
            stale = age is not None and age > MAX_AGE and self.node is not None
            input_state = 'stale' if stale else self.input_state
            limits = None
            if self._limits is not None:
                elapsed = time.monotonic() - self._feedback_at
                limits = {**self._limits, 'soft_margin_deg': self._limits['soft_margin_deg'].copy(),
                          'sample_age_ms': round(elapsed * 1000, 1)}
            info = {
                'state': ('ready' if self.node is not None
                          else 'stopping' if (self._input_session is not None or self._status is not None)
                          else 'idle'),
                'input_state': input_state,
                'constraint_state': self._constraint_state(input_state),
                'input_error': (self._input_session.error if self._input_session else None) or self.input_error,
                'hardware_state': self._hw_state,
                'hardware_reason': self._hw_reason,
                'applied_frames': self._hw_applied,
                'tracking_error_deg': round(self._hw_tracking_err_deg, 3),
                'max_tracking_error_seen_deg': round(self._hw_max_tracking_err_deg, 3),
                'hold_submitted': self._hw_hold_submitted,
                'hold_error': self._hw_hold_error,
                'mode': 'cartesian',
                'rotation_frame': self.rotation_frame,
                'deadman_side': self.deadman_side,
                'can_interface': self.can_interface if self.runtime is not None else None,
                'input_topic': self.topic,
                'topic_out': self._status_topics,
                'status_error': (self._status.input_error if self._status else None) or self._status_error,
                'age_ms': None if age is None else age / 1e6,
                'boost_active': self.boost_active and not stale,
                'wrist_direction': self._wrist_dir if input_state == 'active' else 0,
                'hardware_gripper_enabled': self.hardware_gripper_enabled,
                'invert_x': self.invert_x,
                'invert_y': self.invert_y,
                'gripper_closed': self.gripper_closed,
                'twist': [0.0] * 6 if stale else [round(v, 4) for v in self.twist],
                'guards': [] if stale else list(self.guards),
                'limited_joints': [] if stale else list(self.limited_joints),
                'limits': limits,
                'manipulability': None if limits is None else round(limits['sigma_min'], 4),
                'joint_margin_deg': self.joint_margin_deg,
                'workspace': {'frame': 'base', 'configured_fields': self.workspace_overrides.copy(),
                              'z_min_mm': round(self.z_min_m * 1000, 1),
                              'r_min_mm': round(self.r_min_m * 1000, 1),
                              'base_top_mm': (round(self.workspace['base_top_m'] * 1000, 1)
                                              if 'base_top_m' in self.workspace else None),
                              'r_max_mm': round(self.r_max_m * 1000, 1)},
                'joints_deg': None if self.joints is None else list(self.joints),
                'pose_mm_deg': None if self.pose is None else self.pose.copy(),
                'gripper_mm': None if self.width is None else round(self.width, 2),
                'recent_events': [event.copy() for event in self._events],
            }
            if self.peer is not None:
                info['settled_for_selection'] = self.is_settled()
        return info

    def reserve_shutdown(self):
        with self.lock:
            if self.shutdown_pending:
                raise RuntimeError('Teleop shutdown is already pending; check status.')
            self.shutdown_pending = True

    def release_shutdown(self):
        with self.lock:
            self.shutdown_pending = False

    def disconnect_runtime(self):
        if self.runtime is not None:
            self.runtime.disconnect()

    def submit_shutdown(self, arms, action, finish):
        """Cancel before reserving ACP capacity; never queue behind active motion."""
        with self.lock:
            prior = {side: arm.is_prior_unconfirmed() for side, arm in arms.items()}
            for arm in arms.values():
                arm.request_cancel()
            reserved = []
            try:
                for arm in arms.values():
                    arm.reserve_shutdown()
                    reserved.append(arm)
            except BaseException:
                for arm in reserved:
                    arm.release_shutdown()
                raise
            self._queue_event_locked('cancel_requested', f'source=teleop_control.{action}')
        self.flush_prints()

        def release():
            for arm in arms.values():
                arm.release_shutdown()

        def execute():
            result = finish(prior)
            if any(arm.hardware_state() == 'stop_unconfirmed' for arm in arms.values()):
                raise RuntimeError('Stop unconfirmed; inspect hardware and check teleop info.')
            return result

        if self.completions is not None:
            return submit_action(self.completions, NAME, action, execute, release=release)
        try:
            return finish(prior)
        finally:
            release()

    def dispatch(self, action, args):
        allowed = {
            'start': {'input_topic'},
            'exit_teaching_and_hold': {'workspace_clear', 'take_control'},
            'arm': {'workspace_clear', 'take_control', 'enable_gripper', 'invert_x', 'invert_y'},
            'disarm': set(),
            'info': set(),
            'trace': set(),
            'stop': set(),
        }
        if action not in allowed:
            raise ValueError('Unsupported teleop_control action')
        # Agent Core submits canvas-wired `input_topic` and schema defaults/retained
        # fields across actions; reject undeclared keys and strip non-action ones.
        declared = {'input_topic', 'workspace_clear', 'take_control', 'enable_gripper', 'invert_x', 'invert_y'}
        extra = set(args) - declared - {'_tool_name', 'action', 'instance_id'}
        if extra:
            raise ValueError(f'Unsupported parameter(s) for teleop_control {action}: {sorted(extra)}')
        args = {k: v for k, v in args.items() if k in allowed[action] or k in {'_tool_name', 'action', 'instance_id'}}
        if action == 'trace':
            with self.lock:
                return {'hardware_state': self._hw_state, 'hardware_reason': self._hw_reason,
                        'samples': [sample.copy() for sample in self._trace]}
        if action in ('stop', 'disarm'):
            def finish(prior):
                if action == 'disarm':
                    return self.disarm()
                self.stop(clear_unconfirmed=prior['single'])
                with self.lock:
                    return {'state': 'idle', 'input_state': 'idle',
                            'hardware_state': self._hw_state, 'hold_error': self._hw_hold_error}

            return self.submit_shutdown({'single': self}, action, finish)
        if action == 'exit_teaching_and_hold':
            return self._exit_teaching(args)
        if action == 'arm':
            return self._arm(args)
        if action == 'start':
            with self._hw_lifecycle, self.lock:
                self._bind(args.get('input_topic'))
            self.flush_prints()
        return self.snapshot_info()
