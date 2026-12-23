"""TRON2 stream-shaped dual-arm, head and paired-gripper control; R1 loco_servo's contract, TRON2 ServoJ.

One input wire, ControlSink, lifecycle/pause hooks, explicit owner handover.
ROS callbacks only overwrite a bounded mailbox; all state and motor output run
on the existing asyncio loop. 30 Hz input and target 300 Hz vendor output are
separate rates. No catch-up bursts, automatic home or success ACK fabrication.
"""
import asyncio
from contextlib import nullcontext
import json
import math
import os
from pathlib import Path
import threading
import time

from common.control import ControlSink, parse_descriptor
from gripper import state_data as gripper_state_data
from skeleton import skeleton_stream, JOINT_NAMES
from vendor import ARM_LOWER, ARM_UPPER, HEAD_RAD_LIMITS, motion_readiness, reject_constant

SERVO_LOWER = tuple(ARM_LOWER) + tuple(low for low, _ in HEAD_RAD_LIMITS)
SERVO_UPPER = tuple(ARM_UPPER) + tuple(high for _, high in HEAD_RAD_LIMITS)

STATE_TOPIC = '/limx_tron2/servo/state'
# Cap both state publication and its read-only joint poll; retain receipt stamps.
STATE_ACTIVE_HZ = 10.0
STATE_ACTIVE_PERIOD = 1 / STATE_ACTIVE_HZ
STATE_IDLE_PERIOD = .25

DEFAULT_EXPECTED_HZ = 30.0
DEFAULT_GRIPPER_FORCE = 50
MIN_GRIPPER_FORCE = 1
MAX_GRIPPER_FORCE = 100
MAX_HZ = 50.0
OUTPUT_HZ = 300
WATCHDOG_MS = 200
DEFAULT_MAX_OBS_AGE_MS = 300
# sh-tron2/orin-wifi -> wlcb-23: measured uplink 0.55 MiB/s. Three full-resolution
# JPEGs (~250 KB) take ~450 ms to upload, remote VLA inference 200–400 ms,
# and 15 steps at 15 Hz ~1000 ms: ~1.85 s nominal. 5 s allows for Wi-Fi jitter.
MAX_CONFIGURABLE_OBS_AGE_MS = 5000
# Local robot LAN only (10.192.1.2, WS RTT <5 ms), independent of remote VLA:
# 250 ms idle poll + 100 ms WS/scheduling margin = 350 ms.
MAX_FEEDBACK_AGE = .35
MAX_OUTPUT_GAP = .05
MAX_VELOCITY = .5  # rad/s, initial application envelope, not motor maximum
MAX_ACCELERATION = 1.5  # rad/s²
TRACKING_LIMIT = math.radians(8)
# Official tron2_env DEFAULT_LAYOUT_WITH_HEAD, not native ServoJ order.
CONTROL_JOINT_NAMES = tuple(JOINT_NAMES[:7]) + ("left_gripper",) + tuple(JOINT_NAMES[7:14]) + ("right_gripper",) + tuple(JOINT_NAMES[14:])
ARM_INDICES = tuple(range(7)) + tuple(range(8, 15)) + (16, 17)
GRIPPER_INDICES = (7, 15)
GRIPPER_MAX_VELOCITY = 2.0  # normalized opening/s, application envelope


def _validate_gripper_force(value):
    if type(value) is not int or not MIN_GRIPPER_FORCE <= value <= MAX_GRIPPER_FORCE:
        raise ValueError(f'gripper_force must be an integer in [{MIN_GRIPPER_FORCE}, {MAX_GRIPPER_FORCE}]')
    return value


def _validate_expected_hz(value):
    if (isinstance(value, bool) or not isinstance(value, (float, int))
            or not 0 < value <= MAX_HZ or not math.isfinite(GRIPPER_MAX_VELOCITY / value)):
        raise ValueError(f'expected_hz must be in (0, {MAX_HZ}]')
    return value


def _validate_max_obs_age_ms(value, name='loco_servo_arm.max_obs_age_ms'):
    if (isinstance(value, bool) or not isinstance(value, (int, float))
            or not math.isfinite(value)
            or (isinstance(value, float) and not value.is_integer())
            or not 1 <= value <= MAX_CONFIGURABLE_OBS_AGE_MS):
        raise ValueError(f'{name} must be an integer in [1, {MAX_CONFIGURABLE_OBS_AGE_MS}]')
    return int(value)


def build_descriptor(expected_hz=DEFAULT_EXPECTED_HZ, max_obs_age_ms=DEFAULT_MAX_OBS_AGE_MS):
    max_obs_age_ms = _validate_max_obs_age_ms(max_obs_age_ms, 'max_obs_age_ms')
    lower = list(SERVO_LOWER[:7]) + [0.] + list(SERVO_LOWER[7:14]) + [0.] + list(SERVO_LOWER[14:])
    upper = list(SERVO_UPPER[:7]) + [1.] + list(SERVO_UPPER[7:14]) + [1.] + list(SERVO_UPPER[14:])
    velocity = [MAX_VELOCITY] * 7 + [GRIPPER_MAX_VELOCITY] + [MAX_VELOCITY] * 7 + [GRIPPER_MAX_VELOCITY] + [MAX_VELOCITY] * 2
    return {'control_interface': 'motus.control/1', 'mode': 'joint_position',
        'dof': 18, 'joint_names': list(CONTROL_JOINT_NAMES),
        'units': {'angle': 'rad', 'gripper': 'normalized', 'time': 's'}, 'frame': 'base_Link',
        'groups': [{'name': 'arm_l', 'offset': 0, 'count': 7, 'unit': 'rad', 'resource': 'arm_l'},
                   {'name': 'gripper_l', 'offset': 7, 'count': 1, 'unit': 'normalized', 'resource': 'gripper_l'},
                   {'name': 'arm_r', 'offset': 8, 'count': 7, 'unit': 'rad', 'resource': 'arm_r'},
                   {'name': 'gripper_r', 'offset': 15, 'count': 1, 'unit': 'normalized', 'resource': 'gripper_r'},
                   {'name': 'head', 'offset': 16, 'count': 2, 'unit': 'rad', 'resource': 'head'}],
        'limits': {'lower': lower, 'upper': upper, 'max_velocity': velocity,
            'max_delta_per_step': [v / expected_hz for v in velocity]},
        'rate': {'expected_hz': expected_hz, 'max_hz': MAX_HZ,
            'watchdog_ms': WATCHDOG_MS, 'max_obs_age_ms': max_obs_age_ms},
        'force_torque': None, 'urdf_ref': 'model'}


class Limiter:
    """Time-based slew from measured pose, including the very first target."""
    def __init__(self, q):
        if len(q) != 16 or any(not math.isfinite(v) or not low <= v <= high
                for v, low, high in zip(q, SERVO_LOWER, SERVO_UPPER)):
            raise ValueError('接管关节角超出厂家范围，不能从该姿态生成伺服轨迹')
        self.q, self.v = list(q), [0.] * 16

    def step(self, target, dt):
        if not 0 < dt <= MAX_OUTPUT_GAP:
            raise ValueError('伺服输出延迟过大，不追发积压目标')
        for i, goal in enumerate(target):
            # Critically damped position tracking; no abrupt snap at the goal.
            acceleration = max(-MAX_ACCELERATION, min(MAX_ACCELERATION,
                16. * (goal - self.q[i]) - 8. * self.v[i]))
            velocity = max(-MAX_VELOCITY, min(MAX_VELOCITY, self.v[i] + acceleration * dt))
            self.q[i] += velocity * dt
            self.v[i] = velocity
            bounded = max(SERVO_LOWER[i], min(SERVO_UPPER[i], self.q[i]))
            if bounded != self.q[i]:
                self.q[i], self.v[i] = bounded, 0.
        return list(self.q)


def _start_task(coro):
    try:
        return asyncio.create_task(coro)
    except Exception:
        coro.close()  # A failed create_task did not take ownership.
        raise


class ArmServoPlugin:
    PREFIX = 'loco_servo_arm'

    def __init__(self, adapter, config=None):
        self.adapter, self.reader = adapter, adapter.reader
        config = config or {}
        self.expected_hz = _validate_expected_hz(config.get('expected_hz', DEFAULT_EXPECTED_HZ))
        self.gripper_force = _validate_gripper_force(config.get('gripper_force', DEFAULT_GRIPPER_FORCE))
        dry = config.get('dry_run', False)
        if type(dry) is not bool:
            raise ValueError('loco_servo_arm.dry_run must be boolean')
        self.dry_run = dry
        self.max_obs_age_ms = _validate_max_obs_age_ms(config.get('max_obs_age_ms', DEFAULT_MAX_OBS_AGE_MS))
        self.descriptor_raw = build_descriptor(self.expected_hz, self.max_obs_age_ms)
        self.descriptor = parse_descriptor(self.descriptor_raw)
        self.publisher = None
        self.loop = None
        self.subscription = None
        self.running = self.paused = False
        self.sink = None
        self.input_topic = None
        self.target = None
        self.gripper_target = None
        self.gripper_task = None
        self.gripper_commands = 0
        self.deadline = 0.
        self.output_task = self.watchdog_task = self.state_task = None
        self.commands = self.applied = self.overwritten = 0
        self.state_published = self.state_skipped = 0
        self.state_last_error = self.state_last_stamp_ms = None
        self.last_outcome = self.error = None
        self.max_output_gap = 0.
        self._pending_deadline = 0.
        self._mailbox_lock = threading.Lock()
        self._mailbox = None
        self._scheduled = False
        self._generation = 0
        self._subscription_generation = 0

    def get_tool(self):
        stream_options = {
            'gripper_force': {'type': 'integer', 'minimum': MIN_GRIPPER_FORCE, 'maximum': MAX_GRIPPER_FORCE,
                'default': DEFAULT_GRIPPER_FORCE, 'description': 'Force for both grippers (1–100). Resume after changing.'},
            'expected_hz': {'type': 'number', 'exclusiveMinimum': 0, 'maximum': MAX_HZ, 'default': DEFAULT_EXPECTED_HZ,
                'description': 'Nominal target rate in Hz for per-step limits, not the ServoJ output rate. Resume after changing.'},
        }
        return {'name': self.PREFIX, 'type': 'actuator', 'multiInstance': False,
            'description': 'Stream motus.control/1 targets in official 18-value order: left arm (7), left gripper (1), right arm (7), right gripper (1), head pitch and yaw (2). Joint angles are in radians and gripper opening is 0–1. Set expected_hz to the target stream rate (default 30 Hz, maximum 50 Hz). The driver interpolates with speed limits and targets 300 Hz ServoJ. Gripper opening maps to 0–100 with speed 100 and shared gripper_force (1–100, default 50). Publishes 18D state/joint feedback in the same order and units while started. stamp_ms is the earlier of the local joint and gripper receipt times. Stale targets or 200 ms without input halt new output without homing. Use arm_control or pose for discrete motion.',
            'inputSchema': {'type': 'object', 'properties': {
                'action': {'type': 'string', 'enum': ['start', 'stop', 'pause', 'resume', 'info', 'config']},
                'input_topic': {'type': 'string', 'description': 'Topic carrying the control/joint command stream.'},
                'dry_run': {'type': 'boolean', 'description': 'Optional for config. True validates only, false enables output. Resume after changing this option.'},
                'max_obs_age_ms': {'type': 'integer', 'minimum': 1, 'maximum': MAX_CONFIGURABLE_OBS_AGE_MS, 'default': DEFAULT_MAX_OBS_AGE_MS,
                    'description': f'Optional for config. Maximum accepted observation age in milliseconds (1–{MAX_CONFIGURABLE_OBS_AGE_MS}, default {DEFAULT_MAX_OBS_AGE_MS}). Raise for remote chunked VLA policies. Resume after changing this option.'},
                **stream_options},
                'required': ['action'],
                'x-action-params': {
                    'config': {'params': ['dry_run', 'max_obs_age_ms', *stream_options], 'description': 'Configure dry_run, max_obs_age_ms, gripper_force or expected_hz. Changing an option pauses output.'},
                    'pause': {'params': [], 'description': 'Pause joint and gripper output and clear old targets while keeping the subscription.'},
                    'resume': {'params': [], 'description': 'Resume with fresh targets and interpolate from measured joint angles.'}},
                'x-hooks': {'on_interrupt_motion': {'action': 'pause'}, 'on_interrupt_all': {'action': 'pause'}},
                'x-is-dangerous': True, 'x-resource': ['arm_l', 'arm_r', 'head', 'gripper_l', 'gripper_r']},
            'topic_in': [{'format': 'control/joint', 'desc': 'motus.control/1 joint_position: left arm (7 rad values), left gripper (1 normalized value), right arm (7 rad values), right gripper (1 normalized value), and head pitch/yaw (2 rad values).'}],
            'topic_out': [{'topic': STATE_TOPIC, 'format': 'state/joint', 'desc': '18 维本体状态（左臂7+左夹爪1+右臂7+右夹爪1+头部2），与控制指令同序同单位'}],
            'configSchema': {'type': 'object', 'properties': {
                'dry_run': {'type': 'boolean', 'default': False, 'description': 'Validate targets without sending motor commands. Resume after changing this option.'},
                'max_obs_age_ms': {'type': 'integer', 'minimum': 1, 'maximum': MAX_CONFIGURABLE_OBS_AGE_MS, 'default': DEFAULT_MAX_OBS_AGE_MS,
                    'description': f'Maximum accepted observation age in milliseconds (1–{MAX_CONFIGURABLE_OBS_AGE_MS}, default {DEFAULT_MAX_OBS_AGE_MS}). Resume after changing this option.'},
                **stream_options}}}

    def info(self):
        return {'state': 'ready' if self.running else 'idle',
            'paused': self.running and self.paused,
            'input': self.input_topic, 'dry_run': self.dry_run,
            'max_obs_age_ms': self.max_obs_age_ms,
            'gripper_force': self.gripper_force, 'expected_hz': self.expected_hz,
            'state_topic': STATE_TOPIC,
            'topic_out': [{'topic': STATE_TOPIC, 'format': 'state/joint'}],
            'state_published': self.state_published,
            'state_skipped': self.state_skipped,
            'state_last_error': self.state_last_error,
            'state_last_stamp_ms': self.state_last_stamp_ms,
            'control_interface': self.descriptor_raw, 'output_target_hz': OUTPUT_HZ,
            'commands_submitted': self.commands, 'gripper_commands_acknowledged': self.gripper_commands, 'targets_applied': self.applied,
            'mailbox_overwritten': self.overwritten, 'last_outcome': self.last_outcome,
            'error': self.error, 'max_output_gap_seconds': self.max_output_gap,
            'counters': dict(self.sink.counters) if self.sink else {},
            'output_active': self.target is not None, 'head_policy': 'commanded_pitch_yaw_native_radians',
            'vendor_acknowledged': False, 'arrival_verified': False,
            'physical_stop_verified': False, 'motion_sent': False}

    def _conflict(self, token=None):
        for owner in getattr(self.adapter, 'grippers', {}).values():
            if owner.active or owner.recovering or owner.pose_step or owner.waiting:
                raise ValueError('夹爪动作正在占用控制权')
        if self.adapter.motion.active or self.adapter.head.active:
            raise ValueError('双臂或头部动作正在占用控制权')
        follow = self.adapter.follow_runtime
        if follow is not None and follow.info().get('state') not in ('idle', 'paused', 'stopped', 'settled'):
            raise ValueError('请先暂停人物头部跟随')
        if self.reader.move_pending or self.reader.head_pending or (self.reader._pose_servo is not None and self.reader._pose_servo is not token):
            raise ValueError('厂家运动通道正在占用')

    def _feedback(self):
        # Honor the site's existing maintenance switch; never create a file.
        if Path(os.environ.get('TRON2_MOTION_MAINTENANCE_FILE', '/config/tron2/motion-maintenance.json')).exists():
            raise ValueError('Driver正在维护，暂停伺服输出')
        profile = self.reader.configuration
        if profile.get('mode') != 'upper_limb' or profile.get('state') != 'identified':
            raise ValueError('loco_servo_arm仅支持已识别的DACH上肢构型')
        status = self.reader.sample('robot_status')
        if not status['available'] or not motion_readiness(status['data'])['ready'] or status['data'].get('motor') != 'OK':
            raise ValueError('机器人未处于上肢开发就绪状态')
        sample = self.reader.sample('joint_state')
        data = skeleton_stream(sample, profile)
        if not data['status']['available'] or sample['reception_age_seconds'] > MAX_FEEDBACK_AGE:
            raise ValueError('需要新鲜的16关节反馈')
        joints = {j['idx']: j['q'] for j in data['joints']}
        stamp = sample['data']['robot_timestamp']
        if isinstance(stamp, bool) or not isinstance(stamp, (int, float)) or not math.isfinite(stamp):
            raise ValueError('需要有效的厂家关节时间戳')
        return [joints[i] for i in range(16)], stamp

    def _clear(self):
        self.target = None
        self.gripper_target = None
        self.deadline = 0.

    def _apply(self, values, gripper):
        if gripper is not None:
            raise ValueError('夹爪须填写18维values的索引7和15，不接受单独gripper字段')
        self.target = [values[i] for i in ARM_INDICES]
        self.gripper_target = tuple(values[i] for i in GRIPPER_INDICES)
        self.deadline = self._pending_deadline
        self.applied += 1
        if self.output_task is None or self.output_task.done():
            self.output_task = asyncio.create_task(self._output())

    def _receive(self, raw, generation):
        """Bounded mailbox across the ROS thread; never queue a trajectory."""
        with self._mailbox_lock:
            if generation != self._generation or not self.running or self.paused:
                return
            if self._mailbox is not None:
                self.overwritten += 1
            self._mailbox = (raw, generation)
            if self._scheduled:
                return
            self._scheduled = True
        self.loop.call_soon_threadsafe(self._drain)

    def _drain(self):
        with self._mailbox_lock:
            item, self._mailbox = self._mailbox, None
            self._scheduled = False
        if item is None or item[1] != self._generation or not self.running or self.paused:
            return
        try:
            if not isinstance(item[0], str) or len(item[0]) > 32768:
                raise ValueError('控制消息超过32KB或不是JSON文本')
            message = json.loads(item[0], parse_constant=reject_constant)
            self._feedback()
            if self.output_task is None or self.output_task.done():
                self._conflict()
            now = time.time() * 1000
            # Validate before any timestamp arithmetic; ControlSink owns the rest.
            if not isinstance(message, dict):
                raise ValueError('控制消息必须为JSON对象')
            stamp, ttl = message.get('stamp_ms'), message.get('ttl_ms')
            if any(isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) for v in (stamp, ttl)):
                raise ValueError('stamp_ms/ttl_ms必须为有限数值')
            if message.get('gripper') is not None:
                raise ValueError('双夹爪须放在18维values的索引7和15，不接受单独gripper字段')
            values = message.get('values')
            if isinstance(values, list) and len(values) == 18:
                for i in GRIPPER_INDICES:
                    v = values[i]
                    if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) or not 0 <= v <= 1:
                        raise ValueError('夹爪目标必须为0～1归一化开口度')
            self._pending_deadline = time.monotonic() + max(0., (stamp + ttl - now) / 1000)
            outcome = self.sink.submit(message)
            self.last_outcome = {'verdict': outcome.verdict.value, 'reason': outcome.reason}
        except (ValueError, TypeError, KeyError, OverflowError, RecursionError) as exc:
            self.last_outcome = {'verdict': 'rejected', 'reason': str(exc)}

    async def _output(self):
        sent = 0
        try:
            self._conflict()
            q, stamp = self._feedback()
            limiter = Limiter(q)
            last = time.monotonic()
            changed_at = last
            # Use the reader's existing exclusive writer and faster feedback lease.
            with self.reader.pose_feedback(STATE_ACTIVE_PERIOD), self.reader.pose_servo({'motion_tool': self.PREFIX}) as token:
                self.gripper_task = asyncio.create_task(self._gripper_output(token))
                while self.running and not self.paused and self.target is not None:
                    now = time.monotonic()
                    if now >= self.deadline:
                        self._clear()
                        break
                    if token.get('error'):
                        raise ValueError(token['error'])
                    q, current_stamp = self._feedback()
                    if current_stamp != stamp:
                        if current_stamp < stamp:
                            raise ValueError('关节反馈时间戳倒退')
                        stamp, changed_at = current_stamp, now
                    if now - changed_at > MAX_FEEDBACK_AGE:
                        raise ValueError('关节反馈时间戳停止更新')
                    dt = now - last
                    if sent and dt > MAX_OUTPUT_GAP:
                        raise ValueError('ServoJ输出间隔超过50ms，不补发')
                    self.max_output_gap = max(self.max_output_gap, dt)
                    if max(abs(a-b) for a,b in zip(q, limiter.q)) > TRACKING_LIMIT:
                        raise ValueError('实际关节与当前输出轨迹偏差超过8度')
                    target = limiter.step(self.target, max(1e-6, dt))
                    if not self.dry_run:
                        await self.reader.send_arm_servoj(target, token)
                        self.commands += 1
                    sent += 1
                    last = now
                    await asyncio.sleep(max(0., 1 / OUTPUT_HZ - (time.monotonic() - now)))
        except Exception as exc:
            self.error = str(exc)
            self.paused = True
            self._clear()
        finally:
            self._clear()
            if self.gripper_task is not None:
                self.gripper_task.cancel()
                await asyncio.gather(self.gripper_task, return_exceptions=True)
                self.gripper_task = None

    async def _gripper_output(self, token):
        """Paired latest-target commands; ACK waiting never blocks 300 Hz ServoJ."""
        previous = None
        try:
            while self.running and not self.paused and self.target is not None:
                if time.monotonic() >= self.deadline:
                    return
                target = self.gripper_target
                if target is not None and target != previous:
                    self._conflict(token)
                    self._feedback()
                    if not self.dry_run:
                        await self.reader.send_arm_grippers(target, token, force=self.gripper_force)
                        self.gripper_commands += 1
                    previous = target
                await asyncio.sleep(1 / self.descriptor.expected_hz)
        except Exception as exc:
            self.error = '夹爪控制失败: ' + str(exc)
            self.paused = True
            self._clear()

    def _can_publish_state(self):
        pub = self.publisher
        if pub is None or not callable(getattr(pub, 'publish', None)):
            return False
        has_topic = getattr(pub, 'has_topic', None)
        return callable(has_topic) and bool(has_topic(STATE_TOPIC))

    def _state_profile(self):
        profile = self.reader.configuration
        if profile.get('mode') != 'upper_limb' or profile.get('state') != 'identified':
            raise ValueError('loco_servo_arm仅支持已识别的DACH上肢构型')
        if not getattr(self.reader, 'connected', False):
            raise ValueError('机器人未连接')
        return profile

    def _joint_state_feedback(self):
        profile = self._state_profile()
        sample = self.reader.sample('joint_state')
        data = skeleton_stream(sample, profile)
        age = sample.get('reception_age_seconds')
        if (not data['status']['available']
                or isinstance(age, bool) or not isinstance(age, (int, float))
                or not math.isfinite(age) or age < 0 or age > MAX_FEEDBACK_AGE):
            raise ValueError('需要新鲜的16关节反馈')
        received_at = sample.get('received_at')
        if isinstance(received_at, bool) or not isinstance(received_at, (int, float)) or not math.isfinite(received_at) or received_at <= 0:
            raise ValueError('需要有效的关节接收时间戳')
        joints = {j['idx']: j['q'] for j in data['joints']}
        if len(joints) != 16 or any(i not in joints for i in range(16)):
            raise ValueError('需要完整的16关节反馈')
        q16 = []
        for i in range(16):
            v = joints[i]
            if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v):
                raise ValueError('关节反馈包含非有限数值')
            q16.append(float(v))
        return q16, int(received_at * 1000)

    async def _collect_state_payload(self):
        self._state_profile()
        read_gripper = getattr(self.reader, 'read_gripper', None)
        if not callable(read_gripper):
            raise ValueError('夹爪状态读取接口不可用')
        raw_gripper = await read_gripper()
        gripper_info = gripper_state_data(raw_gripper)
        gripper_rx = gripper_info.get('received_at')
        if isinstance(gripper_rx, bool) or not isinstance(gripper_rx, (int, float)) or not math.isfinite(gripper_rx) or gripper_rx <= 0:
            raise ValueError('需要有效的夹爪接收时间戳')
        left_gripper = gripper_info['left']['opening'] / 100.0
        right_gripper = gripper_info['right']['opening'] / 100.0
        # The gripper RPC may outlast MAX_FEEDBACK_AGE; sample and validate joints only after it returns.
        q16, joint_rx_ms = self._joint_state_feedback()
        gripper_rx_ms = int(gripper_rx * 1000)
        return {
            'schema': 'motus.control/1',
            'kind': 'joint_state',
            'dof': 18,
            'joint_names': list(CONTROL_JOINT_NAMES),
            'values': q16[:7] + [left_gripper] + q16[7:14] + [right_gripper] + q16[14:],
            'stamp_ms': min(joint_rx_ms, gripper_rx_ms),
        }

    async def _state_loop(self):
        # The output writer holds the shorter lease only while following a target.
        with self.reader.pose_feedback(STATE_IDLE_PERIOD) if self._can_publish_state() else nullcontext():
            await self._publish_states()

    async def _publish_states(self):
        while self.running:
            started = time.monotonic()
            try:
                if not self._can_publish_state():
                    self.state_skipped += 1
                    self.state_last_error = '状态发布通道未初始化'
                else:
                    payload = await self._collect_state_payload()
                    if not self.running:
                        break
                    self.publisher.publish(STATE_TOPIC, payload)
                    self.state_published += 1
                    self.state_last_stamp_ms = payload['stamp_ms']
                    self.state_last_error = None
            except asyncio.CancelledError:
                raise
            except Exception as exc:
                self.state_skipped += 1
                self.state_last_error = str(exc) or type(exc).__name__
            # Notice the first target within one active tick without renewing the lease.
            while self.running:
                period = STATE_ACTIVE_PERIOD if self.target is not None else STATE_IDLE_PERIOD
                remaining = started + period - time.monotonic()
                if remaining <= 0:
                    break
                await asyncio.sleep(min(remaining, STATE_ACTIVE_PERIOD))

    async def _watchdog(self):
        while self.running:
            outcome = self.sink.tick()
            if outcome:
                self.last_outcome = {'verdict': outcome.verdict.value, 'reason': outcome.reason}
            await asyncio.sleep(.02)

    async def _cancel_output(self):
        self._generation += 1
        with self._mailbox_lock:
            self._mailbox = None
        self._clear()
        task = self.output_task
        if task is not None:
            task.cancel()
            await asyncio.gather(task, return_exceptions=True)
        self.output_task = None

    async def call(self, args):
        action = args.get('action', 'info')
        if action == 'info':
            return self.info()
        if action == 'config':
            if not {'dry_run', 'max_obs_age_ms', 'gripper_force', 'expected_hz'}.intersection(args):
                raise ValueError('config需要提供dry_run、max_obs_age_ms、gripper_force或expected_hz')
            dry = args.get('dry_run', self.dry_run)
            if type(dry) is not bool:
                raise ValueError('dry_run必须为布尔值')
            force = _validate_gripper_force(args.get('gripper_force', self.gripper_force))
            hz = _validate_expected_hz(args.get('expected_hz', self.expected_hz))
            obs = _validate_max_obs_age_ms(args.get('max_obs_age_ms', self.max_obs_age_ms), 'max_obs_age_ms')
            rate_changed = hz != self.expected_hz or obs != self.max_obs_age_ms
            if rate_changed:
                raw = build_descriptor(hz, obs)
                descriptor = parse_descriptor(raw)
            if rate_changed or dry != self.dry_run or force != self.gripper_force:
                await self.preempt()
                if rate_changed:
                    if self.running:
                        self.sink.reconfigure(descriptor)
                    self.descriptor_raw, self.descriptor = raw, descriptor
                    self.expected_hz, self.max_obs_age_ms = hz, obs
                self.dry_run, self.gripper_force = dry, force
            return self.info()
        if action == 'start':
            if self.running:
                return self.info()
            topic = args.get('input_topic') or (args.get('input_topics') or [''])[0]
            if not isinstance(topic, str) or not topic.startswith('/') or len(topic) > 256:
                raise ValueError('请连接一路control/joint输入话题')
            if self.publisher is None:
                raise ValueError('ROS订阅尚未初始化')
            self._conflict()
            self.loop = asyncio.get_running_loop()
            self.sink = ControlSink(self.descriptor, self._apply, on_watchdog=self._clear, on_abort=self._clear)
            self.input_topic = topic
            self.running, self.paused, self.error = True, False, None
            try:
                self._subscription_generation += 1
                sid = self._subscription_generation
                self.subscription = self.publisher.subscribe_json(topic, lambda raw: self._receive(raw, self._generation)
                    if sid == self._subscription_generation else None)
                self.watchdog_task = _start_task(self._watchdog())
                self.state_task = _start_task(self._state_loop())
            except Exception:
                await self.close()
                raise
            return self.info()
        if action in ('stop', 'pause'):
            self.paused = True
            await self._cancel_output()
            if action == 'stop':
                self.running = False
                self._subscription_generation += 1
                if self.subscription is not None:
                    self.publisher.unsubscribe(self.subscription)
                    self.subscription = None
                for attr in ('watchdog_task', 'state_task'):
                    task = getattr(self, attr)
                    if task is not None:
                        task.cancel()
                        await asyncio.gather(task, return_exceptions=True)
                        setattr(self, attr, None)
            return self.info()
        if action == 'resume':
            if not self.running:
                return self.info()
            self._conflict()
            self._feedback()
            self.error = None
            self.paused = False
            return self.info()
        raise ValueError('不支持的loco_servo_arm动作')

    async def preempt(self) -> bool:
        if not self.running:
            return False
        newly_paused = not self.paused
        await self.call({'action': 'pause'})
        return newly_paused

    async def close(self):
        await self.call({'action': 'stop'})
