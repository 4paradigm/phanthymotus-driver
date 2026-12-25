"""ActuCore motus.control/1 head angular-velocity sink for Kuavo 5-W (DDS domain 42).

Consumes `control/head_velocity` (`motus.control/1` `twist`) commands from
ActuCore `navi` and forwards bounded `(wy, wz)` angular velocities directly to
ROS 1 `/cmd_head_vel` (integrated continuously by the lower-computer WBC loop,
scaled by `CMD_HEAD_VEL_SCALE = 0.4` to compensate the 500 Hz `dt_min=0.005s`
clamp in `ControlDataManager::applyHeadVelDeltaCommands`):

- `wy` (index 4): head pitch angular velocity, rad/s, down-positive
  (matches Kuavo `joint_data[1]` and `q[19]`).
- `wz` (index 5): head yaw angular velocity, rad/s, left-positive
  (matches Kuavo `joint_data[0]` and `q[18]`).
- `vx`, `vy`, `vz`, `wx` are pinned to `[0, 0]` so `navi` treats this sink as a
  rotation-only head actuator.

The ROS 2 callback only retains the latest frame. A dedicated worker owns all
control transitions, rechecks freshness after lease acquisition, and clamps
outward velocity at configured v63 soft limits against measured `q[18:20]`.
"""
from __future__ import annotations

import json
import math
import threading
import time

from common.control import ControlSink

# Hard limits match Kuavo 5-W v63 HeadPlugin bounds (yaw ±30°, pitch ±25°);
# soft defaults leave a 2-3° braking margin inside the mechanical/firmware stops.
HARD_YAW_MIN_DEG = -30.0
HARD_YAW_MAX_DEG = 30.0
HARD_PITCH_MIN_DEG = -25.0
HARD_PITCH_MAX_DEG = 25.0

DEFAULT_YAW_MIN_DEG = -28.0
DEFAULT_YAW_MAX_DEG = 28.0
DEFAULT_PITCH_MIN_DEG = -22.0
DEFAULT_PITCH_MAX_DEG = 22.0

DEFAULT_EXPECTED_HZ = 10.0
MAX_HZ = 20.0
# 5x the 10Hz period avoids tracking stutter on perception jitter; head aim is
# non-locomotion and stops cleanly on zero_head().
WATCHDOG_MS = 500
# Inherited from base_servo (Orbbec D2C ~500ms lag -> 670-788ms end-to-end);
# stale head aim is non-collision-critical.
MAX_OBS_AGE_MS = 1000

DEFAULT_MAX_WY = 0.35
DEFAULT_MAX_WZ = 0.45
MAX_WY_CEILING = 1.5
MAX_WZ_CEILING = 2.0
DEFAULT_ANGULAR_ACCEL = 1.2
# Kuavo 5-W vendor WBC (kuavo-ros-opensource, humanoid_controllers/src/ControlDataManager.cpp,
# ControlDataManager::applyHeadVelDeltaCommands) runs at 500Hz (dt=0.002s) but clamps
# dt up to dt_min=0.005s, amplifying /cmd_head_vel by 2.5x. Scale by 1/2.5 (0.4) so
# physical head speed matches commanded rad/s; also hard-clamp published deg/s
# to 40/50 deg/s independent of this scale factor.
CMD_HEAD_VEL_SCALE = 0.4
HARD_MAX_PITCH_DEG_S = 40.0
HARD_MAX_YAW_DEG_S = 50.0
CARD_CONTROL_MODE = 3


def _positive(value, name: str, ceiling: float | None = None) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f'head_servo.{name} must be a positive finite number')
    val = float(value)
    if not math.isfinite(val) or val <= 0.0:
        raise ValueError(f'head_servo.{name} must be a positive finite number')
    if ceiling is not None and val > ceiling:
        raise ValueError(f'head_servo.{name} must be <= {ceiling:g}')
    return val


def _range_deg(low, high, hard_low: float, hard_high: float, name: str) -> tuple[float, float]:
    for val in (low, high):
        if isinstance(val, bool) or not isinstance(val, (int, float)) or not math.isfinite(float(val)):
            raise ValueError(f'head_servo.{name} limits must be finite numbers')
    lo, hi = float(low), float(high)
    if lo >= hi:
        raise ValueError(f'head_servo.{name}_min_deg must be < {name}_max_deg')
    if lo < hard_low or hi > hard_high:
        raise ValueError(
            f'head_servo.{name} limits [{lo:g}, {hi:g}] exceed hardware [{hard_low:g}, {hard_high:g}]')
    return lo, hi


def _clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


def build_descriptor(
    hz: float = DEFAULT_EXPECTED_HZ,
    max_wy: float = DEFAULT_MAX_WY,
    max_wz: float = DEFAULT_MAX_WZ,
    angular_acceleration: float = DEFAULT_ANGULAR_ACCEL,
    dry_run: bool = False,
) -> dict:
    hz = _positive(hz, 'expected_hz', MAX_HZ)
    max_wy = _positive(max_wy, 'max_wy', MAX_WY_CEILING)
    max_wz = _positive(max_wz, 'max_wz', MAX_WZ_CEILING)
    accel = _positive(angular_acceleration, 'angular_acceleration')
    step = accel / hz
    descriptor = {
        'control_interface': 'motus.control/1',
        'mode': 'twist',
        'dof': 6,
        'joint_names': ['vx', 'vy', 'vz', 'wx', 'wy', 'wz'],
        'units': {'linear': 'm/s', 'angular': 'rad/s', 'time': 's'},
        'frame': 'head_link',
        'limits': {
            'lower': [0.0, 0.0, 0.0, 0.0, -max_wy, -max_wz],
            'upper': [0.0, 0.0, 0.0, 0.0, max_wy, max_wz],
            'max_delta_per_step': [step, step, step, step, step, step],
            'zero_immediate': True,
        },
        'groups': [{'name': 'head', 'offset': 0, 'count': 6, 'unit': 'rad/s', 'resource': 'head'}],
        'rate': {
            'expected_hz': hz,
            'max_hz': MAX_HZ,
            'watchdog_ms': WATCHDOG_MS,
            'max_obs_age_ms': MAX_OBS_AGE_MS,
        },
        'force_torque': None,
    }
    if dry_run:
        descriptor['dry_run'] = True
    return descriptor


class HeadServo:
    PREFIX = 'head_servo'

    def __init__(self, bundle, node, config: dict | None = None):
        cfg = dict(config or {})
        self.bundle, self.node = bundle, node
        self._lock = bundle.tracker.lock
        self._hz = _positive(cfg.get('expected_hz', DEFAULT_EXPECTED_HZ), 'expected_hz', MAX_HZ)
        self._max_wy = _positive(cfg.get('max_wy', DEFAULT_MAX_WY), 'max_wy', MAX_WY_CEILING)
        self._max_wz = _positive(cfg.get('max_wz', DEFAULT_MAX_WZ), 'max_wz', MAX_WZ_CEILING)
        self._angular_accel = _positive(
            cfg.get('angular_acceleration', DEFAULT_ANGULAR_ACCEL), 'angular_acceleration')
        self._yaw_min_deg, self._yaw_max_deg = _range_deg(
            cfg.get('yaw_min_deg', DEFAULT_YAW_MIN_DEG),
            cfg.get('yaw_max_deg', DEFAULT_YAW_MAX_DEG),
            HARD_YAW_MIN_DEG, HARD_YAW_MAX_DEG, 'yaw')
        self._pitch_min_deg, self._pitch_max_deg = _range_deg(
            cfg.get('pitch_min_deg', DEFAULT_PITCH_MIN_DEG),
            cfg.get('pitch_max_deg', DEFAULT_PITCH_MAX_DEG),
            HARD_PITCH_MIN_DEG, HARD_PITCH_MAX_DEG, 'pitch')
        dry_run = cfg.get('dry_run', False)
        if not isinstance(dry_run, bool):
            raise ValueError('head_servo.dry_run must be a boolean')
        self._dry_run = dry_run

        self._subscription = None
        self._subscription_generation = 0
        self._thread = None
        self._closed = threading.Event()
        self._latest = None
        self._paused = True
        self._topic = ''
        self._sink = None
        self._lease = None
        self._error = None
        self._last = None
        self._applied = 0
        self._dry_run_applied = 0
        self._target_deg: list[float] | None = None
        self._last_apply_at: float | None = None
        self._moving = False
        self._epoch = None
        self._session = 0

    def tool(self):
        return {
            'name': self.PREFIX,
            'type': 'actuator',
            'multiInstance': False,
            'description': (
                'Kuavo 5-W 头部连续角速度伺服：接收 ActuCore navi（head_cmd）的 control/head_velocity 流，'
                '经下位机原生 /cmd_head_vel（100Hz 连续积分）在 yaw[-28,28]°、pitch[-22,22]° 软限位内平滑驱动头部，断流500ms停止；'
                '与 head 卡互斥，显式头部绝对角度命令会暂停本流。'
            ),
            'topic_in': [{
                'format': 'control/head_velocity',
                'desc': '6维头部角速度[0,0,0,0,wy,wz]；rad/s（wy俯仰下正上负，wz偏航左正右负）',
            }],
            'inputSchema': {
                'type': 'object',
                'required': ['action'],
                'properties': {
                    'action': {'type': 'string', 'enum': ['start', 'stop', 'pause', 'resume', 'info']},
                    'input_topic': {'type': 'string'},
                },
                'x-resource': 'head',
                'x-is-dangerous': True,
                'x-action-params': {
                    'pause': {'params': [], 'description': '暂停头部速度流并清除残余速度'},
                    'resume': {'params': [], 'description': '恢复接收新的头部速度指令'},
                },
                'x-hooks': {
                    'on_interrupt_motion': {'action': 'pause'},
                    'on_interrupt_all': {'action': 'pause'},
                },
            },
        }

    def _descriptor(self):
        return build_descriptor(
            hz=self._hz,
            max_wy=self._max_wy,
            max_wz=self._max_wz,
            angular_acceleration=self._angular_accel,
            dry_run=self._dry_run,
        )

    def _new_sink(self):
        return ControlSink(
            self._descriptor(),
            self._apply,
            on_watchdog=self._hold,
            on_abort=self._hold,
            require_observation=True,
        )

    def info(self):
        with self._lock:
            state = 'idle' if self._subscription is None else 'paused' if self._paused else 'running'
            return {
                'state': state,
                'input': self._topic,
                'dry_run': self._dry_run,
                'limits_deg': {
                    'yaw': [self._yaw_min_deg, self._yaw_max_deg],
                    'pitch': [self._pitch_min_deg, self._pitch_max_deg],
                },
                'control_interface': self._descriptor(),
                'applied': self._applied,
                'dry_run_applied': self._dry_run_applied,
                'target_deg': list(self._target_deg) if self._target_deg is not None else None,
                'last': self._last,
                'error': self._error,
                'control_ownership': self.bundle.control_ownership(),
            }

    def _lifecycle_reply(self):
        status = self.info()
        previous_error = status.pop('error', None)
        if previous_error:
            status['last_stream_error'] = previous_error
        return status

    def _start_reply(self):
        status = self._lifecycle_reply()
        return {**status, 'state': 'ready', 'stream_state': status['state']}

    def dispatch(self, action, args):
        try:
            if action == 'info':
                return self.info()
            if action == 'start':
                topic = args.get('input_topic') or (args.get('input_topics') or [''])[0]
                if not isinstance(topic, str) or not topic.strip():
                    raise ValueError('Connect a control/head_velocity source: input_topic is required')
                with self._lock:
                    if self._closed.is_set():
                        raise RuntimeError('driver is shutting down')
                    if self._subscription is not None:
                        if topic != self._topic:
                            raise RuntimeError('stop before changing input_topic')
                        return self._start_reply()
                    defer_control = 'head' in self.bundle.tracker._active
                    if not self._dry_run:
                        self.bundle.state.require_motion_enabled()
                    self._sink = self._new_sink()
                    from std_msgs.msg import String
                    self._subscription_generation += 1
                    generation = self._subscription_generation
                    self._subscription = self.node.create_subscription(
                        String, topic, lambda msg: self._receive(msg, generation), 1)
                    self._topic, self._paused = topic, defer_control
                    self._target_deg = None
                    self._last_apply_at = None
                    self._moving = False
                    self._epoch = self.bundle._stop_epoch
                    if self._thread is None:
                        self._thread = threading.Thread(target=self._run, daemon=True, name='head-servo')
                        self._thread.start()
                if defer_control:
                    return {
                        **self._start_reply(),
                        'message': 'Input connected and paused; resume after the current head operation finishes.',
                    }
                return self._start_reply()
            if action in ('pause', 'stop'):
                self.preempt()
                if action == 'stop':
                    with self._lock:
                        if self._subscription is not None:
                            self.node.destroy_subscription(self._subscription)
                            self._subscription = None
                        self._topic = ''
                    return {'state': 'idle'}
                return self._lifecycle_reply()
            if action == 'resume':
                with self._lock:
                    if self._subscription is None:
                        raise RuntimeError('start with input_topic first')
                    if 'head' in self.bundle.tracker._active:
                        raise RuntimeError('head is busy; stop the current action first')
                    if not self._dry_run:
                        self.bundle.state.require_motion_enabled()
                    self._sink = self._new_sink()
                    self._lease = None
                    self._latest = None
                    self._target_deg = None
                    self._last_apply_at = None
                    self._moving = False
                    self._paused, self._error = False, None
                    self._epoch = self.bundle._stop_epoch
                return self.info()
            raise ValueError('unknown action')
        except Exception as exc:
            return {'state': 'error', 'error': str(exc).encode('unicode_escape').decode('ascii')[:400]}

    def _receive(self, message, generation=None):
        try:
            if len(message.data) > 16384:
                return
            command = json.loads(message.data)
            if not isinstance(command, dict):
                return
        except (ValueError, TypeError):
            return
        with self._lock:
            if (not self._paused and self._subscription is not None
                    and (generation is None or generation == self._subscription_generation)):
                self._latest = command

    def _run(self):
        while not self._closed.wait(.05):
            with self._lock:
                if self._paused or self._subscription is None:
                    continue
                if self._epoch != self.bundle._stop_epoch:
                    self.preempt()
                    continue
                if self._lease is None and self.bundle.spatial.chassis_start_in_progress():
                    continue
                command, self._latest = self._latest, None
                sink = self._sink
                session = self._session
            try:
                if command is not None:
                    self._command = command
                    self._command_session = session
                    outcome = sink.submit(command)
                    with self._lock:
                        self._last = {'verdict': outcome.verdict.value, 'reason': outcome.reason}
                with self._lock:
                    should_tick = self._sink is sink and not self._paused
                if should_tick:
                    sink.tick()
                with self._lock:
                    if self._sink is sink and not self._paused and self._lease is not None:
                        self.bundle.state.require_motion((CARD_CONTROL_MODE,))
                        if self.bundle.ros1.connection != (True, self._lease[2]):
                            raise ConnectionError('connection changed during head servo')
            except Exception as exc:
                with self._lock:
                    if self._session == session:
                        self._error = str(exc).encode('unicode_escape').decode('ascii')[:400]
                        self.mark_paused()
                aid = getattr(exc, 'action_id', None) or (self._lease[0] if self._lease else None)
                if aid is not None:
                    self.bundle.pause('head_servo_failure', status='error', expected=('head', aid))
                with self._lock:
                    self._lease = None

    def _current(self):
        if (self._paused or self._closed.is_set() or self._epoch != self.bundle._stop_epoch
                or self._command_session != self._session):
            raise InterruptedError('head servo superseded by stop')

    def _fresh(self):
        # Recheck freshness after start_motion() lease acquisition, which may
        # block across ROS 1 enable/mode transitions before _apply() publishes.
        self._current()
        command = self._command
        now = time.time() * 1000.0
        obs = command.get('obs_stamp_ms')
        if (now - command['stamp_ms'] > min(command['ttl_ms'], WATCHDOG_MS)
                or obs is None or now - obs > MAX_OBS_AGE_MS):
            return False
        return True

    def _measured_head_deg(self) -> list[float]:
        q, _, _ = self.bundle.sensors.joint_positions()
        return [math.degrees(q[18]), math.degrees(q[19])]

    def _apply(self, values, _gripper=None):
        wy = float(values[4])
        wz = float(values[5])
        if self._dry_run:
            with self._lock:
                if not self._fresh():
                    self._hold()
                    return
                now = time.monotonic()
                dt = 1.0 / self._hz if self._last_apply_at is None else min(0.25, max(0.0, now - self._last_apply_at))
                self._last_apply_at = now
                if self._target_deg is None:
                    try:
                        self._target_deg = self._measured_head_deg()
                    except Exception:
                        self._target_deg = [0.0, 0.0]
                yaw = _clamp(self._target_deg[0] + math.degrees(wz) * dt, self._yaw_min_deg, self._yaw_max_deg)
                pitch = _clamp(self._target_deg[1] + math.degrees(wy) * dt, self._pitch_min_deg, self._pitch_max_deg)
                self._target_deg = [yaw, pitch]
                self._dry_run_applied += 1
                self._applied += 1
            return

        if self._lease is None:
            def validate():
                self._current()
                return self.bundle.sensors.joint_positions()
            lease = self.bundle.start_motion(
                'head', self.PREFIX, (CARD_CONTROL_MODE,),
                self.bundle.zero_head, validate,
                request_epoch=self._epoch, notify=False,
            )
            with self._lock:
                self._lease = lease
        stale = False
        with self._lock:
            if not self._fresh():
                stale = True
            else:
                aid, _, generation, *_ = self._lease
                if not self.bundle.tracker.current('head', aid):
                    raise InterruptedError('head servo ownership was cancelled')
                self.bundle.state.require_motion((CARD_CONTROL_MODE,))
                if self.bundle.ros1.connection != (True, generation):
                    raise ConnectionError('connection changed during head servo')
                measured = self._measured_head_deg()
                yaw_deg_s = _clamp(math.degrees(wz) * CMD_HEAD_VEL_SCALE,
                                   -HARD_MAX_YAW_DEG_S, HARD_MAX_YAW_DEG_S)
                pitch_deg_s = _clamp(math.degrees(wy) * CMD_HEAD_VEL_SCALE,
                                     -HARD_MAX_PITCH_DEG_S, HARD_MAX_PITCH_DEG_S)
                if (measured[0] >= self._yaw_max_deg and yaw_deg_s > 0.0) or (
                        measured[0] <= self._yaw_min_deg and yaw_deg_s < 0.0):
                    yaw_deg_s = 0.0
                if (measured[1] >= self._pitch_max_deg and pitch_deg_s > 0.0) or (
                        measured[1] <= self._pitch_min_deg and pitch_deg_s < 0.0):
                    pitch_deg_s = 0.0
                if abs(yaw_deg_s) < 1e-6 and abs(pitch_deg_s) < 1e-6:
                    if self._moving:
                        self.bundle.zero_head()
                        self._moving = False
                    self._target_deg = [
                        _clamp(measured[0], self._yaw_min_deg, self._yaw_max_deg),
                        _clamp(measured[1], self._pitch_min_deg, self._pitch_max_deg),
                    ]
                    self._applied += 1
                    return
                self._target_deg = [
                    _clamp(measured[0], self._yaw_min_deg, self._yaw_max_deg),
                    _clamp(measured[1], self._pitch_min_deg, self._pitch_max_deg),
                ]
                self.bundle.ros1.publish(
                    '/cmd_head_vel',
                    'kuavo_msgs/robotHeadMotionData',
                    {'joint_data': [yaw_deg_s, pitch_deg_s]},
                )
                self._moving = True
                self._applied += 1
        if stale:
            self._hold()

    def _hold(self):
        with self._lock:
            self._target_deg = None
            self._last_apply_at = None
            self._moving = False
            lease = self._lease
            self._lease = None
            aid = lease[0] if lease is not None else None
            need_zero = aid is not None and self.bundle.tracker.current('head', aid)
        if need_zero:
            self.bundle.zero_head()
            with self._lock:
                if self.bundle.tracker.current('head', aid):
                    self.bundle.tracker.finish('head', aid, self.PREFIX, 'cancelled', {'reason': 'servo_hold'})

    def mark_paused(self):
        # Called by bundle.pause while holding tracker.lock; no IO here.
        self._paused = True
        self._latest = None
        self._target_deg = None
        self._last_apply_at = None
        self._moving = False
        self._session += 1

    def preempt(self):
        with self._lock:
            self.mark_paused()
            lease = self._lease
            self._lease = None
            aid = lease[0] if lease is not None else None
            token = self.bundle._transition
            pending = token if token is not None and token.get('tool') == self.PREFIX else None
            need_zero = aid is not None and self.bundle.tracker.current('head', aid)
        failed = False
        if need_zero:
            try:
                self.bundle.zero_head()
                with self._lock:
                    if self.bundle.tracker.current('head', aid):
                        self.bundle.tracker.finish('head', aid, self.PREFIX, 'cancelled', {'reason': 'servo_hold'})
            except Exception:
                with self._lock:
                    self.bundle.state.motion_send_uncertain = True
                    self.bundle.state.motion_blocked = True
                failed = True
        if pending is not None:
            result = self.bundle.pause('head_servo_preparation_stopped', expected_transition=pending)
            if result.get('error'):
                raise RuntimeError(result['error'])
        if failed:
            self.bundle.pause('head_servo_stop_send_failed', status='error', expected=('head', aid))
            raise RuntimeError('head servo zero velocity send failed; inspect stop confirmation')

    def close(self):
        self._closed.set()
        self.preempt()
        if self._subscription is not None:
            self.node.destroy_subscription(self._subscription)
            self._subscription = None
        if self._thread is not None:
            self._thread.join(timeout=1)
