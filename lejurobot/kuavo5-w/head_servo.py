"""Kuavo 5-W (classic v63, 20 joints): bounded head twist -> absolute ROS1 targets.

Verified public profile: kuavo_msgs/robotHeadMotionData is [yaw, pitch] in
degrees; /sensors_data_raw joint_q[18:20] is the same order in radians.
URDF zhead_1_joint is +Z (yaw positive left), zhead_2_joint is +Y (positive
pitch points the face down).  MaxA/MaxB are different hardware profiles.
"""
import json
import math
import re
import threading
import time

from common.control import ControlSink


HZ = 15
WATCHDOG_MS = 300
MAX_AGE = .15
# v63 kuavo.json min/max_joint_position_limits gives yaw [-30, 30] and raw pitch
# [-25, 25] degrees.  SOURCE bounds the generated position target; HARD bounds
# the actual feedback.  These are commissioning guards, not motor ratings.
SOURCE_DEG = (30., 25.)
SOFT_DEG = (20., 15.)
LEAD_DEG = 2.


def build_descriptor():
    return {'control_interface': 'motus.control/1', 'mode': 'twist', 'dof': 6,
            'joint_names': ['vx', 'vy', 'vz', 'wx', 'wy', 'wz'], 'frame': 'zhead_1_link',
            'units': {'linear': 'm/s', 'angular': 'rad/s', 'time': 's'},
            'limits': {'lower': [0., 0., 0., 0., -.15, -.2],
                       'upper': [0., 0., 0., 0., .15, .2], 'zero_immediate': True,
                       'max_delta_per_step': [.6 / HZ] * 6},
            'groups': [{'name': 'head', 'offset': 0, 'count': 6, 'unit': 'rad/s', 'resource': 'head'}],
            'rate': {'expected_hz': HZ, 'max_hz': 30, 'watchdog_ms': WATCHDOG_MS,
                     'max_obs_age_ms': 400}, 'force_torque': None}


class HeadServo:
    def __init__(self, bundle, node):
        self.bundle, self.node = bundle, node
        self.lock = bundle.tracker.lock
        self.closed = threading.Event()
        self.worker = self.subscription = self.sink = None
        self.topic = ''
        self.generation = 0
        self.paused = self.dry_run = True
        self.moving = False  # includes an uncertain send until a hold succeeds
        self.latest = self.target = self.previous = None
        self.last_error = self.last = None
        self.applied = 0
        self.actual = None
        self.actual_age = None
        self.counts = {name: 0 for name in (
            'received', 'accepted', 'rejected', 'dropped', 'blocked',
            'published', 'holds', 'publish_errors')}

    def tool(self):
        dry = {'type': 'boolean', 'default': True, 'description': '空跑：只计算目标，不发头部指令'}
        return {'name': 'head_servo', 'type': 'actuator', 'multiInstance': False,
                'description': '乐聚 Kuavo 5-W v63 头部跟随。yaw ±20°、原始pitch ±15°；默认空跑（可在软件暂停时验证目标），真机输出要求控制器已使能。手动摆头前先暂停。',
                'topic_in': [{'format': 'control/head_velocity', 'desc': 'wy 低头为正，wz 左转为正，rad/s'}],
                'configSchema': {'type': 'object', 'properties': {'dry_run': dry}},
                'inputSchema': {'type': 'object', 'required': ['action'],
                    'properties': {'action': {'type': 'string', 'enum': ['start', 'stop', 'pause', 'resume', 'info', 'config']},
                                   'input_topic': {'type': 'string'}, 'dry_run': dry},
                    'x-resource': ['head'], 'x-is-dangerous': True,
                    'x-action-params': {'pause': {'params': [], 'description': '保持当前头部角度，暂停接收'},
                                        'resume': {'params': [], 'description': '从当前角度接收新帧'},
                                        'info': {'params': [], 'description': '查看头部跟随状态和目标角度'}},
                    'x-hooks': {'on_interrupt_motion': {'action': 'pause'}, 'on_interrupt_all': {'action': 'pause'}}}}

    def reserved(self):
        return self.moving or not self.paused

    def info(self):
        with self.lock:
            return {'state': 'idle' if self.subscription is None else 'paused' if self.paused else 'running',
                    'dry_run': self.dry_run, 'owner': 'head_servo' if self.reserved() else None,
                    'topic_in': [{'topic': self.topic, 'format': 'control/head_velocity'}] if self.topic else [],
                    'control_interface': build_descriptor(), 'target_deg': self.target,
                    'actual_deg': self.actual, 'feedback_age_s': self.actual_age,
                    'applied': self.applied, 'counts': dict(self.counts),
                    'last': self.last, 'last_error': self.last_error,
                    'hold_unconfirmed': self.paused and self.moving}

    def _session(self, dry):
        if self.moving and self.paused:
            raise RuntimeError('hold unconfirmed; retry pause or stop')
        if 'head' in self.bundle.tracker._active or self.bundle._transition is not None:
            raise RuntimeError('head or control preparation busy')
        if not dry:
            try:
                self._ready()
            except Exception as exc:
                raise RuntimeError(
                    'live head_servo requires confirmed enabled BaseArm control '
                    'and fresh feedback; prepare/enable with an existing motion '
                    f'action first, or use dry_run=true ({exc})') from exc
        else:
            # Dry-run reads feedback and computes targets but never publishes or
            # enables.  It must therefore remain usable in the normal software
            # pause state (the previous unconditional _ready() made the default
            # dry-run unusable there and reserved head against manual centring).
            self._feedback_ready()
        self.connection = self.bundle.ros1.connection
        self.sink = ControlSink(build_descriptor(), self._apply, on_watchdog=self._hold,
                                on_abort=self._hold, hold_on_command_expiry=True,
                                require_observation=True, require_live_lease=True,
                                max_ttl_ms=WATCHDOG_MS, future_tolerance_ms=50,
                                min_stamp_ms=math.ceil(time.time()*1000))
        self.sink.rebase([0.] * 6)
        self.latest = self.previous = self.target = self.last_error = self.last = None
        self.dry_run, self.paused = dry, False

    def dispatch(self, action, args):
        with self.lock:
            try:
                if action == 'info':
                    return self.info()
                if action in ('pause', 'stop'):
                    failure = self.interrupt()
                    if failure:
                        raise RuntimeError(failure)
                    if action == 'stop' and self.subscription is not None:
                        self.node.destroy_subscription(self.subscription)
                        self.subscription = self.sink = None
                        self.topic, self.dry_run = '', True
                    return self.info()
                if self.closed.is_set() or self.bundle._closing:
                    raise RuntimeError('driver is shutting down')
                if action == 'start':
                    topics = args.get('input_topics')
                    topic = args.get('input_topic') or (topics[0] if isinstance(topics, list) and topics else '')
                    if not isinstance(topic, str) or not re.fullmatch(r'(/[A-Za-z_][A-Za-z_0-9]*)+', topic):
                        raise ValueError('connect an absolute control/head_velocity input_topic')
                    if self.topic and topic != self.topic:
                        raise ValueError('stop before changing input_topic')
                elif self.subscription is None:
                    raise RuntimeError('start with input_topic first')
                if action == 'resume':
                    if self.paused:
                        self._session(self.dry_run)
                    return self.info()
                if action not in ('start', 'config'):
                    raise ValueError('unknown action')
                dry = args.get('dry_run', self.dry_run)
                if type(dry) is not bool:
                    raise ValueError('dry_run must be boolean')
                if self.subscription is None:
                    from std_msgs.msg import String
                    self._session(dry)
                    self.generation += 1
                    generation = self.generation
                    try:
                        self.subscription = self.node.create_subscription(
                            String, topic, lambda msg: self._receive(msg, generation), 1)
                    except Exception:
                        self.paused, self.dry_run = True, True
                        raise
                    self.topic = topic
                    if self.worker is None:
                        self.worker = threading.Thread(target=self._run, daemon=True, name='head-servo')
                        self.worker.start()
                elif dry != self.dry_run:
                    if self.paused:
                        if self.moving:
                            raise RuntimeError('retry pause before changing dry_run')
                        self.dry_run = dry
                    else:
                        if dry:
                            failure = self.interrupt()
                            if failure:
                                raise RuntimeError(failure)
                            self.dry_run = True
                        self._session(dry)
                result = self.info()
                if action == 'start':
                    result['stream_state'], result['state'] = result['state'], 'ready'
                return result
            except Exception as exc:
                return {'state': 'error', 'error': str(exc)[:300]}

    def _receive(self, msg, generation):
        if len(msg.data) > 16384:
            return
        try:
            frame = json.loads(msg.data)
        except (ValueError, RecursionError):
            with self.lock:
                self.counts['received'] += 1
                self.counts['rejected'] += 1
                self.last_error = 'invalid JSON frame'
            return
        with self.lock:
            if self.subscription is not None and generation == self.generation:
                self.counts['received'] += 1
            if not self.paused and generation == self.generation and isinstance(frame, dict):
                self.latest = frame
            elif not isinstance(frame, dict):
                self.counts['rejected'] += 1
                self.last_error = 'control frame must be a JSON object'

    def _feedback(self):
        q, captured, _ = self.bundle.sensors.joint_positions()
        age = time.monotonic() - captured
        if len(q) != 20 or not 0 <= age <= MAX_AGE:
            raise RuntimeError('missing or stale head feedback')
        actual = [math.degrees(v) for v in q[18:20]]
        if not all(math.isfinite(v) and abs(v) <= limit for v, limit in zip(actual, SOURCE_DEG)):
            raise RuntimeError('invalid head feedback')
        self.actual, self.actual_age = actual, age
        return actual

    def _feedback_ready(self):
        actual = self._feedback()
        if any(abs(v) > limit for v, limit in zip(actual, SOFT_DEG)):
            raise RuntimeError('head outside servo limits; centre with head first')
        return actual

    def _ready(self):
        reason = self.bundle.control_blocker()
        if reason:
            raise RuntimeError(reason)
        self.bundle.state.require_motion((3,))
        return self._feedback_ready()

    def _publish(self, angles):
        if self.bundle.ros1.connection != self.connection:
            raise ConnectionError('head connection changed')
        self.bundle.ros1.publish('/robot_head_motion_data', 'kuavo_msgs/robotHeadMotionData',
                                 {'joint_data': angles})
        self.counts['published'] += 1

    def _apply(self, values, _gripper=None):
        if not any(values):
            self._hold('zero')
            return
        now = time.monotonic()
        dt = 1/HZ if self.previous is None else min(now - self.previous, .1)
        self.previous = now
        target = []
        for old, pos, rate, limit in zip(self.target or self.actual, self.actual, (values[5], values[4]), SOFT_DEG):
            desired = old + math.degrees(rate * dt) if rate else pos
            target.append(max(-limit, pos - LEAD_DEG, min(limit, pos + LEAD_DEG, desired)))
        if not self.dry_run:
            if not self.moving:
                self.moving = True
                self.bundle.zero_head()
            self._publish(target)
        self.target = target
        self.applied += 1

    def _hold(self, source='expiry/watchdog'):
        if self.moving:
            self.bundle.zero_head()
            self.bundle.state.require_motion((3,))
            self._publish(self._feedback())
            self.moving = False
            self.counts['holds'] += 1
            self.last = {'verdict': 'HOLD', 'reason': source}
        self.previous = self.target = None
        self.sink.rebase([0.] * 6)

    def interrupt(self, source='interrupt'):
        # Called under tracker.lock, including whole-body stop and shutdown.
        self.paused, self.latest = True, None
        if self.sink is not None:
            try:
                self._hold(source)
            except Exception as exc:
                self.last_error = 'head hold unconfirmed: ' + str(exc)[:250]
                self.last = {'verdict': 'ERROR', 'reason': self.last_error}
                self.counts['publish_errors'] += 1
                return self.last_error

    def _run(self):
        while not self.closed.wait(.01):
            with self.lock:
                if self.paused or self.bundle._closing:
                    continue
                try:
                    self.sink.tick()
                    frame, self.latest = self.latest, None
                    if self.moving or frame is not None:
                        if not self.dry_run and self.bundle.ros1.connection != self.connection:
                            raise ConnectionError('restart after connection change')
                        # Read-only dry-run must work while motion is paused;
                        # only real output requires enabled BaseArm control.
                        actual = self._feedback_ready() if self.dry_run else self._ready()
                        self.actual = actual
                    if frame is not None:
                        result = self.sink.submit(frame)
                        if result.applied:
                            self.counts['accepted'] += 1
                            # An explicit zero is executed as a feedback-anchored
                            # hold by _apply; keep that HOLD verdict visible.
                            if any(result.values) or self.last is None or self.last.get('verdict') != 'HOLD':
                                self.last = {'verdict': result.verdict.value, 'reason': result.reason}
                            self.last_error = None
                        else:
                            if result.verdict.value == 'dropped':
                                self.counts['dropped'] += 1
                            else:
                                self.counts['rejected'] += 1
                            self.last = {'verdict': result.verdict.value, 'reason': result.reason}
                            self.last_error = f'{result.verdict.value}: {result.reason or "rejected"}'
                except Exception as exc:
                    self.last_error = str(exc)[:300]
                    self.last = {'verdict': 'ERROR', 'reason': self.last_error}
                    self.counts['blocked'] += 1
                    if not self.dry_run:
                        self.interrupt('fault')

    def close(self):
        self.closed.set()
        self.dispatch('stop', {})
        if self.worker:
            self.worker.join(timeout=1.)
