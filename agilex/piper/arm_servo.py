"""PiPER pair adapter for ActuCore IK. No IK, motor enable or teaching handoff here."""
from contextlib import ExitStack
import json
import math
import threading
import time

from common.control import ControlSink
from agilex.piper.dual_joints import MAX_AGE_MS, NAMES, SIDES, paired_stamp
from agilex.piper.intent_motion import checked_state
from agilex.piper.intent_teaching import exit_teaching_and_hold, supports_seamless_exit
from agilex.piper.user_motion import require_controller_idle, send_target

HZ = 20
WATCHDOG_MS = 250
STEP = math.radians(5) / HZ


class ArmServo:
    def __init__(self, arms, namespace, ros, xml, config):
        self.arms, self.ros, self.xml = arms, ros, xml
        self.urdf_topic = f'/{namespace}/piper/arm_servo/urdf'
        self.dry_run = config.get('dry_run', True)
        if type(self.dry_run) is not bool:
            raise ValueError('dry_run must be boolean')
        if not self.dry_run and config.get('calibration_verified') is not True:
            raise ValueError('Verify both CAN identities and base transforms before live servo')
        self.lock = threading.RLock()
        self.cancel_takeover = threading.Event()
        self.stop_stream = threading.Event()
        self.takeover_result = {}
        self.node = self.subscription = self.session = self.sink = None
        self.topic = self.error = ''
        self.blocked = self.sent = False
        self.generation = self.accepted = 0

    def get_tools(self):
        return [{
            'name': 'arm_servo', 'title': 'PiPER Dual Arm Servo', 'type': 'actuator', 'multiInstance': False,
            'description': '12-axis joint position stream, left then right. Never enables motors.',
            'topic_in': [{'format': 'control/joint', 'desc': '12 joint angles in radians'}],
            'inputSchema': {
                'type': 'object', 'required': ['action'],
                'properties': {'action': {'type': 'string', 'enum': ['info', 'start', 'pause', 'resume', 'stop',
                                                                    'exit_teaching_and_hold']},
                               'workspace_clear': {'type': 'boolean', 'default': False},
                               'input_topic': {'type': 'string'}},
                'x-resource': ['arm_l', 'arm_r'], 'x-is-dangerous': True,
                'x-action-params': {
                    'pause': {'params': [], 'description': 'Pause both arms'},
                    'resume': {'params': [], 'description': 'Resume both arms'},
                    'exit_teaching_and_hold': {'params': ['workspace_clear'],
                        'description': 'Explicitly switch both arms to CAN at measured joints. Stop streaming first.'},
                },
                'x-hooks': {h: {'action': 'pause'} for h in ('on_interrupt_motion', 'on_interrupt_all')},
            },
        }]

    def start(self):
        # Bundle startup only publishes geometry. No motion lease until MCP start.
        if self.ros is None or self.node is not None:
            return
        from rclpy.node import Node
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
        from std_msgs.msg import String
        node = Node('piper_pair_servo', context=self.ros.ctx_core)
        try:
            qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
            publisher = node.create_publisher(String, self.urdf_topic, qos)
            publisher.publish(String(data=self.xml))
            node.create_timer(.02, self.tick)
            self.ros.executor_core.add_node(node)
            self.node = node
        except Exception:
            node.destroy_node()
            raise

    def _descriptor(self):
        bounds = []
        for arm in self.arms:
            if arm.driver is None or arm.closed:
                raise RuntimeError('Waiting for both CAN receivers')
            limits = arm.driver.joint_bounds_deg()
            if len(limits) != 6:
                raise RuntimeError('Expected six limits per arm')
            bounds.extend(limits)
        if len(bounds) != 12 or not all(math.isfinite(lo) and math.isfinite(hi) and lo < hi for lo, hi in bounds):
            raise RuntimeError('Missing or invalid joint bounds')
        return {
            'control_interface': 'motus.control/1', 'mode': 'joint_position', 'dof': 12,
            'joint_names': list(NAMES), 'frame': 'world', 'urdf_topic': self.urdf_topic,
            'units': {'angle': 'rad', 'time': 's'},
            'groups': [dict(name=name, resource=name, offset=6*i, count=6, unit='rad')
                       for i, name in enumerate(('arm_l', 'arm_r'))],
            'limits': {'lower': [math.radians(lo) for lo, _ in bounds],
                       'upper': [math.radians(hi) for _, hi in bounds],
                       'max_velocity': [math.radians(10)] * 12, 'max_delta_per_step': [STEP] * 12},
            'rate': dict(expected_hz=HZ, max_hz=HZ, watchdog_ms=WATCHDOG_MS,
                         max_obs_age_ms=MAX_AGE_MS, max_command_ttl_ms=WATCHDOG_MS),
            'force_torque': None,
        }

    def info(self):
        with self.lock:
            result = dict(state='error' if self.blocked else 'running' if self.session else
                          'paused' if self.topic else 'idle', input=self.topic, dry_run=self.dry_run,
                          accepted_frames=self.accepted, last_error=self.error, motion_blocked=self.blocked,
                          takeover=dict(self.takeover_result))
            try:
                result['control_interface'] = self._descriptor()
            except Exception as exc:
                result['descriptor_error'] = str(exc)
            if self.session:
                result['sink'] = self.sink.stats()
            return result

    def _read(self):
        # A dry run only observes joints. Live sends still require enabled CAN control.
        states = [checked_state(arm.driver, ready=not self.dry_run, allow_teaching=self.dry_run)
                  for arm in self.arms]
        paired_stamp([s.feedback_time * 1000 for s in states])
        return tuple(math.radians(q) for s in states for q in s.joints_deg)

    def _permission(self):
        for arm in self.arms:
            if arm.cancel.is_set() or arm.closed or arm.active_card != 'arm_servo':
                raise RuntimeError('PiPER servo ownership lost')
            if not self.dry_run:
                arm.require_motion_permission()

    def _open(self, topic):
        if self.blocked:
            raise RuntimeError('Unconfirmed hold. Inspect both arms before restarting the driver.')
        with ExitStack() as leases:
            for arm in self.arms:
                leases.enter_context(arm.operation('arm_servo', 'stream'))
            self._permission()
            desc = self._descriptor()
            baseline = self._read()
            if not self.dry_run:
                for arm in self.arms:
                    require_controller_idle(arm.driver)
            sink = ControlSink(desc, self._apply, require_observation=True, require_live_lease=True,
                               future_tolerance_ms=10, max_ttl_ms=WATCHDOG_MS,
                               min_stamp_ms=int(time.time()*1000))
            sink.rebase(baseline)
            self.generation += 1
            self.subscription = self._subscribe(topic, self.generation)
            self.sink = sink
            self.session = leases.pop_all()
            self.topic, self.error, self.accepted = topic, '', 0
            self.stop_stream.clear()
            self.next_dispatch = 0.0

    def _subscribe(self, topic, generation):
        from rclpy.qos import QoSProfile, ReliabilityPolicy
        from std_msgs.msg import String
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        return self.node.create_subscription(String, topic, lambda msg: self.receive(msg.data, generation), qos)

    def _takeover(self, args):
        if self.session or self.blocked or self.dry_run or args.get('workspace_clear') is not True:
            raise RuntimeError('Requires idle or paused live servo, no lockout and workspace_clear=true')
        self.cancel_takeover.clear()
        self.takeover_result = {}
        attempted = False

        def permission():
            if self.cancel_takeover.is_set():
                raise RuntimeError('Pair takeover cancelled')
            self._permission()

        def mark_switch():
            nonlocal attempted
            permission()
            attempted = True

        def sample():
            permission()
            states = []
            for arm in self.arms:
                state = checked_state(arm.driver, allow_teaching=True)
                if (len(state.enabled) != 6 or not all(state.enabled) or
                        not state.control_mode.startswith(('CAN_CTRL', 'TEACHING_MODE'))):
                    raise RuntimeError('Both arms must be enabled and in teaching or CAN mode')
                require_controller_idle(arm.driver)
                states.append(state)
            paired_stamp([s.feedback_time * 1000 for s in states])
            return states

        with ExitStack() as leases:
            for arm in self.arms:
                leases.enter_context(arm.operation('arm_servo', 'exit_teaching_and_hold'))
            self._descriptor()
            baseline = sample()
            # Check both firmwares before changing either mode. The single-arm
            # primitive rechecks firmware and stability immediately before each switch.
            for side, arm, state in zip(SIDES, self.arms, baseline):
                permission()
                if state.control_mode.startswith('TEACHING_MODE'):
                    if not supports_seamless_exit(arm.driver.firmware(query=True)):
                        raise RuntimeError(f'{side}: unsupported teaching exit firmware')

            def verify_pair():
                for side, initial, current in zip(SIDES, baseline, sample()):
                    expected = 'CAN_CTRL' if side in self.takeover_result else initial.control_mode
                    if not current.control_mode.startswith(expected):
                        raise RuntimeError(f'{side}: unexpected mode change')
                    if max(abs(a-b) for a,b in zip(initial.joints_deg, current.joints_deg)) > .2:
                        raise RuntimeError(f'{side}: pair moved during takeover')

            try:
                deadline = time.monotonic() + .3
                while time.monotonic() < deadline:
                    verify_pair()
                    time.sleep(.02)
                for side, arm in zip(SIDES, self.arms):
                    verify_pair()
                    self.takeover_result[side] = exit_teaching_and_hold(
                        arm.driver, on_switch=mark_switch, require_permission=permission)
                verify_pair()
            except Exception as exc:
                self.blocked = attempted
                self.error = f'Pair takeover incomplete: {exc}'
                raise RuntimeError(self.error) from exc
            self.error = ''
            return dict(state='completed', arms=dict(self.takeover_result), streaming=False)

    def dispatch(self, action, args):
        if action in ('pause', 'stop'):
            self.cancel_takeover.set()
            self.stop_stream.set()
        with self.lock:
            if action == 'exit_teaching_and_hold':
                return self._takeover(args)
            if action in ('stop', 'pause'):
                self._close()
                if action == 'stop':
                    self.topic = ''
            elif action in ('start', 'resume'):
                topics = args.get('input_topics') or []
                if isinstance(topics, dict):
                    topics = list(topics.values())
                topic = self.topic if action == 'resume' else args.get('input_topic')
                if not topic and action == 'start' and isinstance(topics, list) and len(topics) == 1:
                    topic = topics[0]
                if not isinstance(topic, str) or not topic.startswith('/'):
                    raise ValueError('Connect an absolute control/joint input topic first')
                if not self.session:
                    self._open(topic)
                elif topic != self.topic:
                    raise RuntimeError('Stop before switching IK input')
            elif action != 'info':
                raise ValueError('Unknown arm_servo action')
            return self.info()

    def receive(self, payload, generation):
        with self.lock:
            if generation != self.generation or not self.session:
                return
            try:
                self._watch()
                msg = json.loads(payload)
                if (not isinstance(msg, dict) or msg.get('gripper') is not None or
                        not isinstance(msg.get('source'), str) or not msg['source'].strip()):
                    raise ValueError('Expected a joint-only frame')
                self.current = msg
                result = self.sink.submit(msg)
                if not result.applied:
                    self.error = result.reason
                    return
                # Keep the nominal cadence, but leave half a period after both
                # SDK writes even when the previous dispatch ran late.
                self.next_dispatch = max(self.next_dispatch + 1 / HZ,
                                         time.monotonic() + .5 / HZ)
                self.accepted += 1
                self.error = ''
            except Exception as exc:
                self.error = str(exc)
                self._close()

    def _apply(self, values, _gripper):
        desc = self.sink.descriptor
        if any(not lo <= v <= hi for lo, v, hi in zip(desc.lower, self.current['values'], desc.upper)):
            raise ValueError('Target outside effective joint bounds')
        if any(abs(v-requested) > 1e-8 for v, requested in zip(values, self.current['values'])):
            raise ValueError('IK target exceeds the permitted per-frame step')
        # Pace the single in-flight frame. The ROS subscription has depth one.
        # Do not build a backlog or reuse feedback sampled before this wait.
        now = time.monotonic()
        if self.stop_stream.wait(max(0., self.next_dispatch - now)):
            raise RuntimeError('Stream stopped before dispatch')
        self.next_dispatch = max(self.next_dispatch, now)
        self._permission()
        actual = self._read()
        if not self.dry_run and any(abs(q-v) > 3*STEP for q, v in zip(actual, values)):
            raise RuntimeError('Measured joint tracking error')

        def verify():
            self._permission()
            now = time.time()*1000
            if (now >= self.current['stamp_ms'] + self.current['ttl_ms'] or
                    now >= self.current['obs_stamp_ms'] + MAX_AGE_MS):
                raise RuntimeError('Expired during dispatch')

        verify()
        if not self.dry_run:
            for i, arm in enumerate(self.arms):
                target = tuple(math.degrees(v) for v in values[i*6:i*6+6])
                self.sent = True
                send_target(arm.driver, target, 5, 'joints', verify, on_target_submission=verify)

    def _watch(self):
        self._permission()
        outcome = self.sink.tick()
        if outcome is not None:
            self.error = outcome.reason
            self._hold()
            if self.blocked:
                raise RuntimeError(self.error)
            self.sink.rebase(self._read())
            self.next_dispatch = 0.0

    def tick(self):
        with self.lock:
            if self.session:
                try:
                    self._watch()
                except Exception as exc:
                    self.error = str(exc)
                    self._close()

    def _hold(self):
        if not self.sent:
            return
        self.sent = False
        for side, arm in zip(SIDES, self.arms):
            try:
                measured = checked_state(arm.driver, ready=True).joints_deg
                send_target(arm.driver, measured, 5, 'joints', lambda: None, hold=True)
            except Exception as exc:
                self.blocked = True
                self.error += f' {side} hold unconfirmed: {exc}'

    def _close(self):
        if self.session:
            self.generation += 1
            try:
                self._hold()
                self.node.destroy_subscription(self.subscription)
            finally:
                self.session.close()
                self.session = self.subscription = self.sink = None

    def stop(self):
        self.cancel_takeover.set()
        self.stop_stream.set()
        with self.lock:
            self._close()
            self.topic = ''
            if self.node is not None:
                self.ros.executor_core.remove_node(self.node)
                self.node.destroy_node()
                self.node = None
            self.arms[1].monitor_service.stop()
            self.arms[1].stop()
