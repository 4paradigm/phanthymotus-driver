"""ActuCore motus.control/1 joint_position sink for Kuavo 5-W dual arms (DDS domain 42).

Follows the same ownership, pause/preempt and ControlSink safety pattern as
`base_servo.py`:
- Consumes `control/joint` (14-DoF arm joint positions in rad, URDF/raw joint
  convention: `zarm_l1_joint..zarm_l7_joint`, `zarm_r1_joint..zarm_r7_joint`).
- Validates limits against live verified `sensors.joint_bounds('arm')` before
  publishing to ROS 1 `/kuavo_arm_traj` (degrees).
- Publishes live 14-DoF arm `state/joint` (rad) for upstream ActuCore IK/VLA
  cards to use as real-time seed and non-IK-arm hold reference.
"""

from __future__ import annotations

import json
import math
from pathlib import Path
import threading
import time

from common.control import ControlSink

ARM_JOINT_NAMES = tuple(
    f'zarm_{side}{i}_joint' for side in ('l', 'r') for i in range(1, 8)
)
DOF = len(ARM_JOINT_NAMES)
CARD_CONTROL_MODE = 3
_LOCAL_URDF_PATH = Path(__file__).resolve().parent / 'resource' / 'kuavo5w_model.urdf'

DEFAULT_EXPECTED_HZ = 20.0
MAX_HZ = 50.0
WATCHDOG_MS = 300
MAX_OBS_AGE_MS = 500
DEFAULT_MAX_SPEED_RAD_S = 1.0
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


def _qos_latched():
    """Standard ROS 2 latched QoS for URDF (/robot_description convention)."""
    try:
        from rclpy.qos import (
            DurabilityPolicy,
            HistoryPolicy,
            QoSProfile,
            ReliabilityPolicy,
        )
        return QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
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

    max_vel = [float(max_speed_rad_s)] * DOF
    period = 1.0 / float(expected_hz)
    max_delta = [v * period for v in max_vel]
    return {
        'control_interface': 'motus.control/1',
        'mode': 'joint_position',
        'dof': DOF,
        'joint_names': list(ARM_JOINT_NAMES),
        'units': {'angle': 'rad', 'time': 's'},
        'frame': 'waist_yaw_link',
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
        },
        'force_torque': None,
        'urdf_ref': 'model',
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
        self._state_topic = f'/{ns}/arm_servo/joint_state'
        self._urdf_topic = f'/{ns}/arm_servo/urdf'

        self._lock = bundle.tracker.lock
        self._subscription = None
        self._state_publisher = None
        self._urdf_publisher = None
        self._urdf_published = False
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
        self._epoch = None
        self._session = 0
        self._command = None
        self._command_session = 0
        self._last_deg = None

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
            'topic_out': [
                {'topic': self._state_topic, 'format': 'state/joint',
                 'desc': '14维双臂实时关节状态；rad'},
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
        except (RuntimeError, ValueError):
            return None, False

    def _read_urdf_xml(self) -> str:
        urdf = getattr(self.bundle.sensors, '_urdf', None)
        if isinstance(urdf, str) and urdf.strip():
            return urdf
        try:
            if _LOCAL_URDF_PATH.is_file():
                return _LOCAL_URDF_PATH.read_text(encoding='utf-8')
        except OSError:
            pass
        return ''

    def _ensure_urdf_published(self):
        if self._urdf_published:
            return
        if not hasattr(self.node, 'create_publisher'):
            return
        urdf = self._read_urdf_xml()
        if not urdf:
            return
        try:
            from std_msgs.msg import String
            if self._urdf_publisher is None:
                self._urdf_publisher = self.node.create_publisher(
                    String, self._urdf_topic, _qos_latched())
            msg = String()
            msg.data = urdf
            self._urdf_publisher.publish(msg)
            self._urdf_published = True
        except Exception:
            pass

    def _descriptor(self) -> dict:
        bounds, _ = self._verified_bounds()
        return build_descriptor(
            bounds,
            expected_hz=self._expected_hz,
            max_speed_rad_s=self._max_speed,
            urdf_topic=self._urdf_topic,
        )

    def _new_sink(self):
        return ControlSink(
            self._descriptor(),
            self._apply,
            on_watchdog=self._hold,
            on_abort=self._hold,
            hold_on_command_expiry=True,
        )

    def info(self) -> dict:
        with self._lock:
            self._ensure_urdf_published()
            bounds, verified = self._verified_bounds()
            state = (
                'idle' if self._subscription is None
                else 'paused' if self._paused
                else 'running'
            )
            return {
                'state': state,
                'input': self._topic,
                'topic': self._state_topic,
                'urdf_topic': self._urdf_topic,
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
                'error': self._error,
                'control_ownership': self.bundle.control_ownership(),
            }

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
                    defer_control = 'arms' in self.bundle.tracker._active
                    self._sink = self._new_sink()
                    from std_msgs.msg import String
                    qos = _qos_best_effort()
                    self._subscription_generation += 1
                    generation = self._subscription_generation
                    self._subscription = self.node.create_subscription(
                        String, topic, lambda msg: self._receive(msg, generation), qos)
                    if self._state_publisher is None and hasattr(self.node, 'create_publisher'):
                        self._state_publisher = self.node.create_publisher(
                            String, self._state_topic, qos)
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
                    if not self._dry_run:
                        self.bundle.state.require_motion_enabled()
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

    def _publish_joint_state(self):
        pub = self._state_publisher
        if pub is None:
            return
        try:
            measured = self.bundle.sensors.joint_positions()
        except Exception:
            return
        if not measured or len(measured[0]) < 18:
            return
        arm_rad = [float(v) for v in measured[0][4:18]]
        if not all(math.isfinite(v) for v in arm_rad):
            return
        from std_msgs.msg import String
        msg = String()
        msg.data = json.dumps({
            'values': arm_rad,
            'joint_names': list(ARM_JOINT_NAMES),
            'stamp_ms': int(time.time() * 1000),
        }, separators=(',', ':'))
        try:
            pub.publish(msg)
        except Exception:
            pass

    def _run(self):
        period = 1.0 / self._expected_hz
        while not self._closed.wait(period):
            self._publish_joint_state()
            with self._lock:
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
                    self._command = command
                    self._command_session = session
                    outcome = sink.submit(command)
                    with self._lock:
                        self._last = {'verdict': outcome.verdict.value, 'reason': outcome.reason}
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

    def _publish_arm_deg(self, deg_values: list[float]):
        self.bundle.ros1.publish(
            '/kuavo_arm_traj',
            'sensor_msgs/JointState',
            {
                'header': {'seq': 0, 'stamp': {'secs': 0, 'nsecs': 0}, 'frame_id': ''},
                'name': [f'joint{i}' for i in range(1, DOF + 1)],
                'position': deg_values,
                'velocity': [],
                'effort': [],
            },
        )

    def _hold_current_pose(self):
        measured = self.bundle.sensors.joint_positions()
        if not measured or len(measured[0]) < 18:
            return
        deg_values = [math.degrees(float(v)) for v in measured[0][4:18]]
        self._publish_arm_deg(deg_values)

    def _apply(self, values, _gripper=None):
        if len(values) != DOF:
            raise ValueError(f'arm_servo expects {DOF} values, got {len(values)}')
        deg_values = [math.degrees(float(v)) for v in values]
        if self._dry_run:
            with self._lock:
                self._last_deg = deg_values
                self._applied += 1
            return

        # Fail-closed until runtime URDF + vendor arm bounds are verified.
        bounds = self.bundle.sensors.joint_bounds('arm')
        for i, (val, (lo, hi)) in enumerate(zip(values, bounds)):
            if not (lo <= float(val) <= hi):
                raise ValueError(
                    f'arm joint {ARM_JOINT_NAMES[i]}={val:.4f} rad out of verified bounds [{lo:.4f}, {hi:.4f}]'
                )

        if self._lease is None:
            lease = self.bundle.start_motion(
                'arms',
                self.PREFIX,
                (CARD_CONTROL_MODE,),
                self._hold_current_pose,
                self._current,
                request_epoch=self._epoch,
                notify=False,
            )
            with self._lock:
                self._lease = lease

        with self._lock:
            self._current()
            aid, _, generation, *_ = self._lease
            if not self.bundle.tracker.current('arms', aid):
                raise InterruptedError('arm servo ownership was cancelled')
            if self.bundle.ros1.connection != (True, generation):
                raise ConnectionError('connection changed during arm servo')
            self._publish_arm_deg(deg_values)
            self._last_deg = deg_values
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
        self.preempt()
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
