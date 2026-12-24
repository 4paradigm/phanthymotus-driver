"""TRON2 stream-shaped dual-arm, head and paired-gripper control; R1 loco_servo's contract, TRON2 ServoJ.

One input wire, ControlSink, lifecycle/pause hooks, explicit owner handover.
ROS callbacks only overwrite a bounded mailbox; all state and motor output run
on the existing asyncio loop. 30 Hz input and target 300 Hz vendor output are
separate rates. No catch-up bursts, automatic home or success ACK fabrication.
"""
import asyncio
import json
import math
import os
import re
from pathlib import Path
import threading
import time

from common.control import ControlSink, parse_descriptor
from skeleton import skeleton_stream, JOINT_NAMES
from vendor import ARM_LOWER, ARM_UPPER, HEAD_RAD_LIMITS, motion_readiness, reject_constant, safety_for

SERVO_LOWER = tuple(ARM_LOWER) + tuple(low for low, _ in HEAD_RAD_LIMITS)
SERVO_UPPER = tuple(ARM_UPPER) + tuple(high for _, high in HEAD_RAD_LIMITS)

DEFAULT_EXPECTED_HZ = 30.0
MAX_HZ = 50.0
OUTPUT_HZ = 300
WATCHDOG_MS = 200
MAX_OBS_AGE_MS = 300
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


def build_descriptor(expected_hz=DEFAULT_EXPECTED_HZ):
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
            'watchdog_ms': WATCHDOG_MS, 'max_obs_age_ms': MAX_OBS_AGE_MS},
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


class ArmServoPlugin:
    PREFIX = 'loco_servo_arm'

    def __init__(self, adapter, config=None):
        self.adapter, self.reader = adapter, adapter.reader
        config = config or {}
        hz = config.get('expected_hz', DEFAULT_EXPECTED_HZ)
        if isinstance(hz, bool) or not isinstance(hz, (float, int)) or not math.isfinite(hz) or not 0 < hz <= MAX_HZ:
            raise ValueError('loco_servo_arm.expected_hz must be in (0, 50]')
        dry = config.get('dry_run', False)
        if type(dry) is not bool:
            raise ValueError('loco_servo_arm.dry_run must be boolean')
        self.dry_run = dry
        self.verify_only = False
        self.descriptor_raw = build_descriptor(hz)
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
        self._speed_scale = 1.0
        self._gripper_limits = {}
        self.deadline = 0.
        self.output_task = self.watchdog_task = None
        self.commands = self.applied = self.overwritten = 0
        self.last_outcome = self.error = None
        self.max_output_gap = 0.
        self._session_start_ms = 0
        self._mailbox_lock = threading.Lock()
        self._mailbox = None
        self._scheduled = False
        self._generation = 0
        self._subscription_generation = 0

    def get_tool(self):
        return {'name': self.PREFIX, 'type': 'actuator', 'multiInstance': False,
            'description': 'Stream motus.control/1 targets in official 18-value order: left arm (7), left gripper (1), right arm (7), right gripper (1), head pitch and yaw (2). Joint angles are in radians and gripper opening is 0–1. Recommended input rate is 30 Hz, maximum 50 Hz. The driver interpolates with speed limits and targets 300 Hz ServoJ. Gripper opening maps to 0–100 with default speed 100 and force 50. Stale targets or 200 ms without input halt new output without homing. Use arm_control or pose for discrete motion.',
            'inputSchema': {'type': 'object', 'properties': {
                'action': {'type': 'string', 'enum': ['start', 'stop', 'pause', 'resume', 'info', 'config']},
                'input_topic': {'type': 'string', 'description': 'Topic carrying the control/joint command stream.'},
                'verify_only': {'type': 'boolean', 'enum': [True],
                    'description': 'Isolated dry-run verification only. Use the same unique topic to start and stop.'},
                'dry_run': {'type': 'boolean', 'description': 'Required for config. True validates only, false enables output. Resume after changing this option.'}},
                'required': ['action'],
                'x-action-params': {
                    'config': {'params': ['dry_run'], 'description': 'Configure dry run using a boolean. Changing the option pauses output.'},
                    'pause': {'params': [], 'description': 'Pause joint and gripper output and clear old targets while keeping the subscription.'},
                    'resume': {'params': [], 'description': 'Resume with fresh targets and interpolate from measured joint angles.'}},
                'x-hooks': {'on_interrupt_motion': {'action': 'pause'}, 'on_interrupt_all': {'action': 'pause'}},
                'x-is-dangerous': True, 'x-resource': ['arm_l', 'arm_r', 'head', 'gripper_l', 'gripper_r']},
            'topic_in': [{'format': 'control/joint', 'desc': 'motus.control/1 joint_position: left arm (7 rad values), left gripper (1 normalized value), right arm (7 rad values), right gripper (1 normalized value), and head pitch/yaw (2 rad values).'}],
            'configSchema': {'type': 'object', 'properties': {
                'dry_run': {'type': 'boolean', 'default': False, 'description': 'Validate targets without sending motor commands. Resume after changing this option.'}}}}

    def info(self):
        return {'state': 'ready' if self.running else 'idle',
            'paused': self.running and self.paused,
            'input': self.input_topic, 'dry_run': self.dry_run, 'verify_only': self.verify_only,
            'control_interface': self.descriptor_raw, 'output_target_hz': OUTPUT_HZ,
            'commands_submitted': self.commands, 'gripper_commands_acknowledged': self.gripper_commands, 'targets_applied': self.applied,
            'mailbox_overwritten': self.overwritten, 'last_outcome': self.last_outcome,
            'error': self.error, 'max_output_gap_seconds': self.max_output_gap,
            'counters': dict(self.sink.counters) if self.sink else {},
            'output_active': self.target is not None, 'head_policy': 'commanded_pitch_yaw_native_radians',
            'vendor_acknowledged': False, 'arrival_verified': False,
            'physical_stop_verified': False, 'motion_sent': False}

    def _conflict(self, token=None):
        safety_for(self.reader).ensure_available()
        self._check_owners(token)

    def _check_owners(self, token=None, *, require_stopped=False):
        for owner in getattr(self.adapter, 'grippers', {}).values():
            if owner.active or owner.recovering or owner.pose_step or owner.waiting:
                raise ValueError('夹爪动作正在占用控制权')
        if self.adapter.motion.active or self.adapter.head.active:
            raise ValueError('双臂或头部动作正在占用控制权')
        follow = self.adapter.follow_runtime
        info = follow.info() if follow is not None else {'state': 'idle'}
        if info.get('state') not in ('idle', 'paused', 'stopped', 'settled') or (require_stopped and info.get('active')):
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

    def check_pose(self, values):
        """Step 6: strip both grippers and screen from actual native feedback."""
        safety = safety_for(self.reader)
        safety.ensure_available()
        target = [values[i] for i in ARM_INDICES]
        result = safety.check_trajectory([safety.current_q(), target])
        if result.kind == 'dynamic_intrusion' and not self.dry_run:
            safety.on_intrusion(result)
        self._speed_scale = result.recommended_speed_scale
        if result.safe:
            self._gripper_limits = (max(1, int(100 * self._speed_scale)),
                                    min(50, int(result.max_gripper_force)) if result.in_contactable_approach else 50)
        return result

    def _collision_abort(self, result):
        self._clear()
        if not self.dry_run:
            safety_for(self.reader).on_collision_abort(result)

    def _output_error(self, exc):
        self._clear()
        if getattr(exc, 'code', None) in ('dynamic_intrusion', 'lease_expired'):
            self.last_outcome = {'verdict': 'dropped', 'reason': str(exc)}
            return  # Only a new, rechecked target may restart the stream.
        self.error = str(exc)
        self.paused = True

    def _apply(self, values, gripper):
        if gripper is not None:
            raise ValueError('夹爪须填写18维values的索引7和15，不接受单独gripper字段')
        if self.target is None:
            self._reset_limiter = True
        self.target = [values[i] for i in ARM_INDICES]
        self.gripper_target = tuple(values[i] for i in GRIPPER_INDICES)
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
            measured, _ = self._feedback()
            if self.target is not None and time.monotonic() >= self.deadline:
                self._clear()
            if self.output_task is None or self.output_task.done():
                self._conflict()
            if not isinstance(message, dict):
                raise ValueError('控制消息必须为JSON对象')
            stamp = message.get('stamp_ms')
            if isinstance(stamp, (int, float)) and stamp < self._session_start_ms:
                raise ValueError('控制消息早于本次启动或恢复')
            if message.get('gripper') is not None:
                raise ValueError('双夹爪须放在18维values的索引7和15，不接受单独gripper字段')
            values = message.get('values')
            if isinstance(values, list) and len(values) == 18:
                # Reject invalid destinations before step clamping can mask them.
                for i in ARM_INDICES:
                    v = values[i]
                    if type(v) not in (int, float) or not self.descriptor.lower[i] <= v <= self.descriptor.upper[i]:
                        raise ValueError('关节目标超出伺服允许范围')
                for i in GRIPPER_INDICES:
                    v = values[i]
                    if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) or not 0 <= v <= 1:
                        raise ValueError('夹爪目标必须为0～1归一化开口度')
                # Rebuild even after a rejected packet: its provisional baseline
                # must never become the starting point for the next accepted step.
                joints = self.target
                if joints is None or sum(abs(a-b) for a, b in zip(joints, measured)) > .20:
                    joints = measured  # first, restart, or excessive tracking lag (L1 radians)
                baseline = list(values)
                for i, actual in zip(ARM_INDICES, joints):
                    baseline[i] = actual
                # No claw feedback: keep active slew limits; first/restart uses request.
                if self.gripper_target is not None:
                    for i, opening in zip(GRIPPER_INDICES, self.gripper_target):
                        baseline[i] = opening
                self.sink.rebase(baseline)
            outcome = self.sink.submit(message)
            if outcome.expires_at_ms is not None:
                # Sink lease includes observation age and watchdog, not only command TTL.
                self.deadline = outcome.expires_at_ms / 1000
            self.last_outcome = {'verdict': outcome.verdict.value, 'reason': outcome.reason}
            if outcome.collision is not None:
                self.last_outcome['collision'] = outcome.collision
        except (ValueError, TypeError, KeyError, OverflowError, RecursionError) as exc:
            self.last_outcome = {'verdict': 'rejected', 'reason': str(exc)}

    async def _output(self):
        sent = 0
        try:
            self._conflict()
            q, stamp = self._feedback()
            limiter = Limiter(q)
            self._reset_limiter = False
            last = time.monotonic()
            changed_at = last
            # Use the reader's existing exclusive writer and faster feedback lease.
            with self.reader.pose_feedback(), self.reader.pose_servo({'motion_tool': self.PREFIX}) as token:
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
                    if self._reset_limiter:
                        limiter = Limiter(q)
                        self._reset_limiter = False
                        last = now
                    dt = now - last
                    self.max_output_gap = max(self.max_output_gap, dt)
                    if sent and dt > MAX_OUTPUT_GAP:
                        raise ValueError('ServoJ输出间隔超过50ms，不补发')
                    if max(abs(a-b) for a,b in zip(q, limiter.q)) > TRACKING_LIMIT:
                        raise ValueError('实际关节与当前输出轨迹偏差超过8度')
                    target = limiter.step(self.target, max(1e-6, dt * self._speed_scale))
                    if not self.dry_run:
                        token['deadline'] = self.deadline
                        await self.reader.send_arm_servoj(target, token)
                        self.commands += 1
                    sent += 1
                    last = now
                    await asyncio.sleep(max(0., 1 / OUTPUT_HZ - (time.monotonic() - now)))
        except Exception as exc:
            self._output_error(exc)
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
                # The grippers can arrive before the joints. Cap the approach
                # from the swept command as well as at measured feedback.
                command = (target, self._gripper_limits)
                if target is not None and command != previous:
                    self._conflict(token)
                    self._feedback()
                    if not self.dry_run:
                        token['deadline'] = self.deadline
                        token['gripper_limits'] = self._gripper_limits
                        await self.reader.send_arm_grippers(target, token)
                        self.gripper_commands += 1
                    previous = command
                await asyncio.sleep(1 / self.descriptor.expected_hz)
        except Exception as exc:
            self._output_error(exc)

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
        verify = args.get('verify_only', False)
        if 'verify_only' in args:
            topic = args.get('input_topic')
            if (verify is not True or action not in ('start', 'stop') or not isinstance(topic, str)
                    or not re.fullmatch(r'/verify_safety_guard/v[0-9a-f]{32}', topic)):
                raise ValueError('Invalid verification action or topic')
            if action == 'start':
                if self.running or self.watchdog_task is not None or args.get('dry_run') is not True:
                    raise ValueError('Verification requires an idle servo and explicit dry_run')
                safety = safety_for(self.reader)
                safety._require_idle(clearing=True)
                status = safety.status()
                if (status['busy'] or status['motion_uncertain'] or status['manual_unload_required']
                        or status['holding'] is not None or status['recovery'] != 'idle'
                        or status['intrusion']['intruded']):
                    raise ValueError('Verification requires idle safety')
            elif not (self.verify_only and self.running and self.dry_run and topic == self.input_topic):
                raise ValueError('Verification session not owned')
        if self.verify_only and action not in ('info', 'stop', 'pause'):
            raise ValueError('Verification session active')
        if action == 'info':
            return self.info()
        if action == 'config':
            if type(args.get('dry_run')) is not bool:
                raise ValueError('dry_run必须为布尔值')
            if args['dry_run'] != self.dry_run:
                await self.preempt()
                self.dry_run = args['dry_run']
            else:
                await safety_for(self.reader).cancel_and_wait()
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
            self._session_start_ms = int(time.time() * 1000)
            self.sink = ControlSink(self.descriptor, self._apply, on_watchdog=self._clear,
                future_tolerance_ms=20, require_live_lease=True,
                on_abort=self._clear, collision_guard=self, on_collision_abort=self._collision_abort)
            if verify:
                self._prior_dry_run = self.dry_run
                self.dry_run = self.verify_only = True
            self.input_topic = topic
            self.running, self.paused, self.error = True, False, None
            try:
                self._subscription_generation += 1
                sid = self._subscription_generation
                self.subscription = self.publisher.subscribe_json(topic, lambda raw: self._receive(raw, self._generation)
                    if not verify and sid == self._subscription_generation else None)
                self.watchdog_task = asyncio.create_task(self._watchdog())
            except Exception:
                self.running = False
                if verify:
                    self.dry_run, self.verify_only = self._prior_dry_run, False
                raise
            return self.info()
        if action in ('stop', 'pause'):
            self.paused = True
            if not self.verify_only:
                await safety_for(self.reader).cancel_and_wait()
                await self._cancel_output()
            if action == 'stop':
                self.running = False
                self._subscription_generation += 1
                if self.subscription is not None:
                    self.publisher.unsubscribe(self.subscription)
                    self.subscription = None
                if self.verify_only:
                    self.dry_run, self.verify_only = self._prior_dry_run, False
                if self.watchdog_task is not None:
                    # Detach before yielding: a concurrent start owns its new watchdog.
                    watchdog, self.watchdog_task = self.watchdog_task, None
                    watchdog.cancel()
                    await asyncio.gather(watchdog, return_exceptions=True)
            return self.info()
        if action == 'resume':
            if not self.running:
                return self.info()
            self._conflict()
            self._feedback()
            self.error = None
            self._session_start_ms = int(time.time() * 1000)
            self.paused = False
            return self.info()
        raise ValueError('不支持的loco_servo_arm动作')

    async def preempt(self):
        await self.call({'action': 'pause'})

    async def close(self):
        await self.call({'action': 'stop'})
