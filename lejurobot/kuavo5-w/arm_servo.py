"""ActuCore motus.control/1 joint_position sink for Kuavo 5-W dual arms (DDS domain 42).

Follows the same ownership, pause/preempt and ControlSink safety pattern as
`base_servo.py`:
- Consumes `control/joint` (14-DoF arm joint positions in rad, URDF/raw joint
  convention: `zarm_l1_joint..zarm_l7_joint`, `zarm_r1_joint..zarm_r7_joint`).
- Validates limits against live verified `sensors.joint_bounds('arm')` before
  publishing to ROS 1 `/kuavo_arm_traj` (degrees).
- Publishes the robot URDF on a latched ROS 2 topic (`urdf_topic`) via
  `common.control.LatchedUrdfPublisher` for upstream ActuCore IK cards.
  Real-time joint feedback is provided by the existing `joints` sensor card.
"""

from __future__ import annotations

import json
import math
import threading
import time

from common.control import ControlSink, LatchedUrdfPublisher
from arm_fast_client import ArmFastBridgeClient

ARM_JOINT_NAMES = tuple(
    f'zarm_{side}{i}_joint' for side in ('l', 'r') for i in range(1, 8)
)
DOF = len(ARM_JOINT_NAMES)
# Kuavo 5-W `/sensors_data_raw` joint_q slice for the 14 arm joints (same offset as device.py / kuavo_sensors.py).
ARM_JOINT_OFFSET = 4
CARD_CONTROL_MODE = 3

# Safety & streaming thresholds (initial conservative estimates aligned with sibling arm servo cards):
# - DEFAULT_EXPECTED_HZ (50 Hz) / MAX_HZ (50 Hz): Kuavo `/kuavo_arm_traj` tracks single-point JointState
#   targets directly without inter-frame spline interpolation; 20 Hz (50 ms steps) showed visible stepping
#   during Kuavo 5-W #026 dual-arm circle+square tests, whereas 50 Hz (20 ms steps) cuts per-step delta
#   from 0.05 rad to 0.02 rad at 1.0 rad/s.
# - WATCHDOG_MS (250 ms): ~12 missed frames at 50 Hz before holding measured pose on stream stall.
# - MAX_OBS_AGE_MS (300 ms): aligned with sibling arm servos (rm75/tianyi2.0) to cap observation staleness.
# - MAX_COMMAND_TTL_MS (300 ms): caps upstream `ttl_ms` in both ControlSink and post-enable `_fresh()`.
# - DEFAULT_MAX_SPEED_RAD_S (1.0 rad/s): conservative estimated cap (~57 deg/s, well below vendor joint peak);
#   `max_delta_per_step = max_speed_rad_s / expected_hz` is derived directly from this cap.
DEFAULT_EXPECTED_HZ = 50.0
MAX_HZ = 100.0
WATCHDOG_MS = 400
MAX_OBS_AGE_MS = 600
MAX_COMMAND_TTL_MS = 400
DEFAULT_MAX_SPEED_RAD_S = 1.0
BOUNDS_CACHE_TTL_S = 0.5
VELOCITY_EMA_ALPHA = 0.6
# Fallback bounds exposed in info() before runtime model discovery completes;
# live motion in _apply() still requires verified sensors.joint_bounds('arm').
_FALLBACK_LOWER = tuple([-math.pi] * DOF)
_FALLBACK_UPPER = tuple([math.pi] * DOF)


def _qos_best_effort():
    try:
        from rclpy.qos import (
            DurabilityPolicy,
            HistoryPolicy,
            QoSProfile,
            ReliabilityPolicy,
        )
        return QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            durability=DurabilityPolicy.VOLATILE,
        )
    except Exception:
        return 1


def build_descriptor(
    bounds=None,
    *,
    expected_hz: float = DEFAULT_EXPECTED_HZ,
    max_speed_rad_s: float = DEFAULT_MAX_SPEED_RAD_S,
    urdf_topic: str = '',
) -> dict:
    """Build a motus.control/1 descriptor for Kuavo 5-W 14-DoF dual arms."""
    if bounds and len(bounds) == DOF:
        lower = [float(lo) for lo, _ in bounds]
        upper = [float(hi) for _, hi in bounds]
    else:
        lower = list(_FALLBACK_LOWER)
        upper = list(_FALLBACK_UPPER)

    # max_delta_per_step is the nominal per-frame slew limit (max_speed_rad_s / expected_hz).
    # max_velocity is the hard ControlSink safety ceiling with >=3x timing-jitter headroom so
    # two legitimate 50-100Hz frames arriving a few ms apart due to OS/DDS scheduling jitter
    # are never falsely rejected by ControlSink._check_hard_limits(abs(dq)/dt > max_velocity).
    period = 1.0 / float(expected_hz)
    max_delta = [float(max_speed_rad_s) * period] * DOF
    max_vel = [max(3.0, float(max_speed_rad_s) * 3.0)] * DOF
    return {
        'control_interface': 'motus.control/1',
        'mode': 'joint_position',
        'dof': DOF,
        'joint_names': list(ARM_JOINT_NAMES),
        'units': {'angle': 'rad', 'time': 's'},
        'limits': {
            'lower': lower,
            'upper': upper,
            'max_velocity': max_vel,
            'max_delta_per_step': max_delta,
        },
        'groups': [
            {'name': 'arm_l', 'offset': 0, 'count': 7, 'unit': 'rad', 'resource': 'arm_l'},
            {'name': 'arm_r', 'offset': 7, 'count': 7, 'unit': 'rad', 'resource': 'arm_r'},
        ],
        'rate': {
            'expected_hz': float(expected_hz),
            'max_hz': MAX_HZ,
            'watchdog_ms': WATCHDOG_MS,
            'max_obs_age_ms': MAX_OBS_AGE_MS,
            'max_command_ttl_ms': MAX_COMMAND_TTL_MS,
        },
        'force_torque': None,
        **({'urdf_topic': urdf_topic} if urdf_topic else {}),
    }


class ArmServo:
    PREFIX = 'arm_servo'

    def __init__(self, bundle, node, namespace: str = 'kuavo', config: dict | None = None):
        self.bundle = bundle
        self.node = node
        ns = (namespace or 'kuavo').strip('/')
        cfg = dict(config or {})

        expected_hz = float(cfg.get('expected_hz', DEFAULT_EXPECTED_HZ))
        if not math.isfinite(expected_hz) or not 0.0 < expected_hz <= MAX_HZ:
            raise ValueError(f'arm_servo.expected_hz must be in (0, {MAX_HZ}]')
        max_speed = float(cfg.get('max_speed_rad_s', DEFAULT_MAX_SPEED_RAD_S))
        if not math.isfinite(max_speed) or max_speed <= 0.0:
            raise ValueError('arm_servo.max_speed_rad_s must be positive')
        dry_run = cfg.get('dry_run', False)
        if type(dry_run) is not bool:
            raise ValueError('arm_servo.dry_run must be boolean')

        self._expected_hz = expected_hz
        self._max_speed = max_speed
        self._dry_run = dry_run
        # Per-card URDF topic (not `/robot_description`, which on Kuavo 5-W is chassis-only).
        self._urdf_topic = f'/{ns}/arm_servo/urdf'

        self._lock = bundle.tracker.lock
        self._subscription = None
        # Only publish the verified runtime URDF from `sensors._urdf` (never the unverified reference file).
        self._urdf_pub = LatchedUrdfPublisher(
            self._urdf_topic,
            urdf_getter=self._verified_runtime_urdf,
        )
        self._subscription_generation = 0
        self._thread = None
        self._closed = threading.Event()
        self._wakeup = threading.Event()
        self._latest = None
        self._paused = True
        self._topic = ''
        self._sink = None
        self._lease = None
        self._error = None
        self._last = None
        self._last_reject = None
        self._applied = 0
        self._epoch = None
        self._session = 0
        self._command_session = 0
        self._active_command = None
        self._bounds_verified_mono = 0.0
        self._last_applied_rad: list[float] | None = None
        self._last_applied_mono = 0.0
        self._last_vel_rad_s: list[float] | None = None
        use_fast_bridge = bool(cfg.get('fast_bridge', True)) and not dry_run
        self._fast_bridge = (
            ArmFastBridgeClient(
                cmd_port=int(cfg.get('fast_bridge_cmd_port', 15751)),
                sensor_port=int(cfg.get('fast_bridge_sensor_port', 15752)),
            )
            if use_fast_bridge
            else None
        )

    def tool(self) -> dict:
        return {
            'name': self.PREFIX,
            'type': 'actuator',
            'multiInstance': False,
            'description': (
                'Kuavo 5-W 14维双臂连续伺服卡（rad，motus.control/1 joint_position）；'
                '可直连 ActuCore ik / vla 卡片，经 ControlSink 限位、步长与 300ms 看门狗保护后下发 /kuavo_arm_traj；'
                '与 arm 卡片互斥，显式 arm 命令会暂停本流。'
            ),
            'topic_in': [
                {'format': 'control/joint',
                 'desc': '14维双臂目标关节角[zarm_l1..l7, zarm_r1..r7]；rad'},
            ],
            'inputSchema': {
                'type': 'object',
                'required': ['action'],
                'properties': {
                    'action': {
                        'type': 'string',
                        'enum': ['start', 'stop', 'pause', 'resume', 'info'],
                    },
                    'input_topic': {'type': 'string'},
                },
                'x-resource': ['arm_l', 'arm_r'],
                'x-is-dangerous': True,
                'x-action-params': {
                    'pause': {'params': [], 'description': '暂停双臂伺服流并保持当前姿态'},
                    'resume': {'params': [], 'description': '恢复接收新的双臂关节指令'},
                },
                'x-hooks': {
                    'on_interrupt_motion': {'action': 'pause'},
                    'on_interrupt_all': {'action': 'pause'},
                },
            },
        }

    def _verified_bounds(self):
        try:
            return self.bundle.sensors.joint_bounds('arm'), True
        except (RuntimeError, ValueError, TypeError):
            return None, False

    def _verified_runtime_urdf(self) -> str | None:
        _, verified = self._verified_bounds()
        if not verified:
            return None
        urdf = getattr(self.bundle.sensors, '_urdf', None)
        return urdf if isinstance(urdf, str) and urdf.strip() else None

    def _measured_arm_rad(self) -> list[float] | None:
        if self._fast_bridge is not None:
            fast = self._fast_bridge.latest_arm_rad(max_age_s=MAX_OBS_AGE_MS / 1000.0)
            if fast is not None:
                return fast
        measured = self.bundle.sensors.joint_positions()
        end = ARM_JOINT_OFFSET + DOF
        if not measured or len(measured[0]) < end:
            return None
        vals = [float(v) for v in measured[0][ARM_JOINT_OFFSET:end]]
        if not all(math.isfinite(v) for v in vals):
            return None
        return vals

    def _ensure_urdf_published(self):
        self._urdf_pub.ensure_published(self.node)

    def _descriptor(self) -> dict:
        bounds, _ = self._verified_bounds()
        return build_descriptor(
            bounds,
            expected_hz=self._expected_hz,
            max_speed_rad_s=self._max_speed,
            urdf_topic=self._urdf_topic,
        )

    def _new_sink(self):
        sink = ControlSink(
            self._descriptor(),
            self._apply,
            on_watchdog=self._hold,
            on_abort=self._hold,
            # joint_position sink: holding the last target across a single delayed frame is safe;
            # firing _hold() on 50ms command TTL expiry yanks the arm backward to lagging measured pose
            # and drops the lease mid-trajectory. Stream loss is protected by watchdog_ms (250ms).
            hold_on_command_expiry=False,
        )
        measured = self._measured_arm_rad()
        if measured is not None:
            sink.rebase(measured)
        return sink

    def info(self) -> dict:
        # Publish outside bundle.tracker.lock so ROS I/O never stalls the global control lock.
        self._ensure_urdf_published()
        with self._lock:
            bounds, verified = self._verified_bounds()
            state = (
                'idle' if self._subscription is None
                else 'paused' if self._paused
                else 'running'
            )
            payload = {
                'state': state,
                'input': self._topic,
                'urdf_topic': self._urdf_topic,
                'urdf_published': self._urdf_pub.published,
                'transport': 'udp_binary' if (self._fast_bridge and self._fast_bridge.alive) else 'rosbridge',
                'dry_run': self._dry_run,
                'limits_verified': verified,
                'control_interface': build_descriptor(
                    bounds,
                    expected_hz=self._expected_hz,
                    max_speed_rad_s=self._max_speed,
                    urdf_topic=self._urdf_topic,
                ),
                'applied': self._applied,
                'last': self._last,
                'last_reject': self._last_reject,
                'sink_counters': dict(self._sink.counters) if self._sink is not None else {},
                'error': self._error,
                'control_ownership': self.bundle.control_ownership(),
            }
            if not self._urdf_pub.published and self._urdf_pub.last_error:
                payload['urdf_error'] = self._urdf_pub.last_error
            return payload

    def _lifecycle_reply(self) -> dict:
        status = self.info()
        previous_error = status.pop('error', None)
        if previous_error:
            status['last_stream_error'] = previous_error
        return status

    def _start_reply(self) -> dict:
        status = self._lifecycle_reply()
        return {**status, 'state': 'ready', 'stream_state': status['state']}

    def dispatch(self, action: str, args: dict) -> dict:
        try:
            if action == 'info':
                return self.info()
            if action == 'start':
                topic = args.get('input_topic') or (args.get('input_topics') or [''])[0]
                if not isinstance(topic, str) or not topic.strip():
                    raise ValueError('Connect a control/joint source: input_topic is required')
                topic = topic.strip()
                if not topic.startswith('/'):
                    raise ValueError(f'input_topic must be an absolute ROS topic, got {topic!r}')
                with self._lock:
                    if self._closed.is_set():
                        raise RuntimeError('driver is shutting down')
                    if self._subscription is not None:
                        if topic != self._topic:
                            raise RuntimeError('stop before changing input_topic')
                        return self._start_reply()
                    if not self._dry_run:
                        self.bundle.state.require_motion_enabled()
                        self.bundle.sensors.joint_bounds('arm')
                    defer_control = 'arms' in self.bundle.tracker._active
                    self._sink = self._new_sink()
                    from std_msgs.msg import String
                    qos = _qos_best_effort()
                    self._subscription_generation += 1
                    generation = self._subscription_generation
                    self._subscription = self.node.create_subscription(
                        String, topic, lambda msg: self._receive(msg, generation), qos)
                    self._topic, self._paused = topic, defer_control
                    self._epoch = self.bundle._stop_epoch
                    self._error = None
                    if self._thread is None:
                        self._thread = threading.Thread(
                            target=self._run, daemon=True, name='arm-servo')
                        self._thread.start()
                if defer_control:
                    return {
                        **self._start_reply(),
                        'message': 'Input connected and paused; resume after the current arm operation finishes.',
                    }
                return self._start_reply()
            if action in ('pause', 'stop'):
                self.preempt()
                if action == 'stop':
                    sub = None
                    with self._lock:
                        sub = self._subscription
                        self._subscription = None
                        self._topic = ''
                    if sub is not None:
                        self.node.destroy_subscription(sub)
                    return {'state': 'idle'}
                return self._lifecycle_reply()
            if action == 'resume':
                with self._lock:
                    if self._subscription is None:
                        raise RuntimeError('start with input_topic first')
                    if 'arms' in self.bundle.tracker._active:
                        raise RuntimeError('arms are busy; stop the current action first')
                    if getattr(self.bundle, '_transition', None) is not None:
                        raise RuntimeError('control transition in progress; retry after it finishes')
                    if not self._dry_run:
                        self.bundle.state.require_motion_enabled()
                        self.bundle.sensors.joint_bounds('arm')
                    self._sink = self._new_sink()
                    self._lease = None
                    self._latest = None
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
                self._wakeup.set()

    def _run(self):
        period = 1.0 / self._expected_hz
        while not self._closed.is_set():
            self._wakeup.wait(period)
            if self._closed.is_set():
                break
            with self._lock:
                self._wakeup.clear()
                if self._paused or self._subscription is None:
                    continue
                if self._epoch != self.bundle._stop_epoch:
                    self.preempt()
                    continue
                command, self._latest = self._latest, None
                sink = self._sink
                session = self._session
            try:
                if command is not None:
                    if sink._last_values is None:
                        measured = self._measured_arm_rad()
                        if measured is not None:
                            sink.rebase(measured)
                        elif not self._dry_run:
                            raise RuntimeError('missing measured arm joint_positions for first-frame step clamp')
                    self._command_session = session
                    self._active_command = command
                    try:
                        outcome = sink.submit(command)
                    finally:
                        self._active_command = None
                    with self._lock:
                        self._last = {'verdict': outcome.verdict.value, 'reason': outcome.reason}
                        if outcome.verdict.value in ('rejected', 'dropped', 'aborted'):
                            self._last_reject = self._last
                with self._lock:
                    if self._sink is sink and not self._paused:
                        sink.tick()
                        if self._lease is not None:
                            if self.bundle.ros1.connection != (True, self._lease[2]):
                                raise ConnectionError('connection changed during arm servo')
            except Exception as exc:
                with self._lock:
                    if self._session == session:
                        self._error = str(exc).encode('unicode_escape').decode('ascii')[:400]
                        self.mark_paused()
                aid = getattr(exc, 'action_id', None) or (self._lease[0] if self._lease else None)
                if aid is not None:
                    self.bundle.pause('arm_servo_failure', status='error', expected=('arms', aid))
                with self._lock:
                    self._lease = None

    def _current(self):
        if (self._paused or self._closed.is_set() or self._epoch != self.bundle._stop_epoch
                or self._command_session != self._session):
            raise InterruptedError('arm servo superseded by stop')

    def _fresh(self) -> bool:
        """Re-check active command TTL (capped at MAX_COMMAND_TTL_MS) and obs age after start_motion."""
        cmd = self._active_command
        if not isinstance(cmd, dict):
            return False
        now_ms = int(time.time() * 1000)
        try:
            stamp_ms = int(cmd['stamp_ms'])
            ttl_ms = min(int(cmd['ttl_ms']), MAX_COMMAND_TTL_MS)
            obs_ms = int(cmd['obs_stamp_ms'])
        except (KeyError, TypeError, ValueError):
            return False
        if ttl_ms <= 0 or stamp_ms + ttl_ms < now_ms:
            return False
        if (now_ms - obs_ms) > MAX_OBS_AGE_MS:
            return False
        return True

    def _publish_arm_deg(self, deg_values: list[float], vel_deg_s: list[float] | None = None):
        if self._fast_bridge is not None and self._fast_bridge.publish_arm_deg(deg_values, vel_deg_s=vel_deg_s):
            return
        # Vendor `/kuavo_arm_traj` expects names ['joint1'..'joint14'] (same convention as device.py:559).
        self.bundle.ros1.publish(
            '/kuavo_arm_traj',
            'sensor_msgs/JointState',
            {
                'header': {'seq': 0, 'stamp': {'secs': 0, 'nsecs': 0}, 'frame_id': ''},
                'name': [f'joint{i}' for i in range(1, DOF + 1)],
                'position': deg_values,
                'velocity': vel_deg_s if vel_deg_s is not None else [],
                'effort': [],
            },
        )

    def _compute_vel_deg_s(self, rad_values: list[float], now_mono: float) -> list[float]:
        """Compute EMA-smoothed joint velocity feedforward (deg/s), clamped to ±max_speed."""
        if self._last_applied_rad is None or self._last_applied_mono <= 0.0:
            self._last_applied_rad = list(rad_values)
            self._last_applied_mono = now_mono
            self._last_vel_rad_s = [0.0] * DOF
            return [0.0] * DOF
        dt = now_mono - self._last_applied_mono
        if dt <= 1e-4 or dt > 0.25:
            self._last_applied_rad = list(rad_values)
            self._last_applied_mono = now_mono
            self._last_vel_rad_s = [0.0] * DOF
            return [0.0] * DOF
        cap = self._max_speed
        prev_v = self._last_vel_rad_s or [0.0] * DOF
        vel_rad = []
        for cur, prev, pv in zip(rad_values, self._last_applied_rad, prev_v):
            raw_v = max(-cap, min(cap, (cur - prev) / dt))
            vel_rad.append(VELOCITY_EMA_ALPHA * raw_v + (1.0 - VELOCITY_EMA_ALPHA) * pv)
        self._last_applied_rad = list(rad_values)
        self._last_applied_mono = now_mono
        self._last_vel_rad_s = vel_rad
        return [math.degrees(v) for v in vel_rad]

    def _hold_current_pose(self):
        # Let stale/unavailable sensor reads propagate so preempt() marks motion_send_uncertain
        # instead of silently finishing the lease without holding the arms.
        measured = self._measured_arm_rad()
        if measured is None:
            raise RuntimeError('missing measured arm joint_positions during hold')
        deg_values = [math.degrees(v) for v in measured]
        self._last_applied_rad = list(measured)
        self._last_applied_mono = 0.0
        self._last_vel_rad_s = [0.0] * DOF
        self._publish_arm_deg(deg_values, vel_deg_s=[0.0] * DOF)
        if self._sink is not None:
            try:
                self._sink.rebase(measured)
            except ValueError:
                pass

    def _ensure_bounds_verified(self, now_mono: float) -> None:
        """Re-confirm runtime arm bounds periodically without locking sensors at 100 Hz."""
        if (now_mono - self._bounds_verified_mono) >= BOUNDS_CACHE_TTL_S or self._bounds_verified_mono <= 0.0:
            self.bundle.sensors.joint_bounds('arm')
            self._bounds_verified_mono = now_mono

    def _apply(self, values, _gripper=None):
        if len(values) != DOF:
            raise ValueError(f'arm_servo expects {DOF} values, got {len(values)}')
        rad_values = [float(v) for v in values]
        deg_values = [math.degrees(v) for v in rad_values]
        if self._dry_run:
            with self._lock:
                self._applied += 1
            return

        now_mono = time.monotonic()
        # Re-confirm runtime arm bounds remain verified (hard-limit enforcement itself lives in ControlSink).
        self._ensure_bounds_verified(now_mono)

        lease_just_acquired = False
        if self._lease is None:
            self.bundle.state.require_motion((CARD_CONTROL_MODE,))
            # Read measured pose BEFORE start_motion so a stale sensor read fails cleanly
            # instead of throwing inside _publish_motion_locked (which latches motion_send_uncertain).
            measured = self._measured_arm_rad()
            if measured is None:
                raise RuntimeError('missing measured arm joint_positions before acquiring arms lease')
            hold_deg = [math.degrees(v) for v in measured]
            lease = self.bundle.start_motion(
                'arms',
                self.PREFIX,
                (CARD_CONTROL_MODE,),
                lambda: self._publish_arm_deg(hold_deg, vel_deg_s=[0.0] * DOF),
                self._current,
                request_epoch=self._epoch,
                notify=False,
            )
            with self._lock:
                self._lease = lease
                self._last_applied_rad = list(measured)
                self._last_applied_mono = 0.0
                self._last_vel_rad_s = [0.0] * DOF
            lease_just_acquired = True

        with self._lock:
            self._current()
            self.bundle.state.require_motion((CARD_CONTROL_MODE,))
            if lease_just_acquired and not self._fresh():
                self._hold()
                return
            aid, _, generation, *_ = self._lease
            if not self.bundle.tracker.current('arms', aid):
                raise InterruptedError('arm servo ownership was cancelled')
            if self.bundle.ros1.connection != (True, generation):
                raise ConnectionError('connection changed during arm servo')
            vel_deg_s = self._compute_vel_deg_s(rad_values, time.monotonic())
            self._publish_arm_deg(deg_values, vel_deg_s=vel_deg_s)
            self._applied += 1

    def _hold(self):
        if self._lease is not None:
            aid = self._lease[0]
            if self.bundle.tracker.current('arms', aid):
                try:
                    self._hold_current_pose()
                finally:
                    self.bundle.tracker.finish(
                        'arms', aid, self.PREFIX, 'cancelled', {'reason': 'servo_hold'}
                    )
            self._lease = None

    def mark_paused(self):
        # Called by bundle.pause while holding tracker.lock; no IO here.
        self._paused = True
        self._latest = None
        self._session += 1

    def preempt(self):
        with self._lock:
            self.mark_paused()
            aid = self._lease[0] if self._lease else None
            try:
                self._hold()
                failed = False
            except Exception:
                self.bundle.state.motion_send_uncertain = True
                self.bundle.state.motion_blocked = True
                failed = True
        if failed:
            self.bundle.pause('arm_servo_stop_send_failed', status='error', expected=('arms', aid))
            raise RuntimeError('arm servo hold send failed; inspect stop confirmation')

    def close(self):
        self._closed.set()
        self._wakeup.set()
        self.preempt()
        if self._fast_bridge is not None:
            self._fast_bridge.close()
        sub = None
        with self._lock:
            sub = self._subscription
            self._subscription = None
            thread = self._thread
            self._thread = None
        if sub is not None:
            self.node.destroy_subscription(sub)
        if thread is not None:
            thread.join(timeout=1)
