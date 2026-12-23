"""Single-arm motus.control/1 adapter for the PiPER SDK joint position mode."""

import json
import math
import threading
import time

from common.control import ControlSink, Verdict, parse_descriptor
from common.vendor_runtime import action_schema, tool
from agilex.piper.intent_motion import checked_state
from agilex.piper.monitor import JOINT_NAMES
from agilex.piper.runtime import SERVO_CARD, confirm
from agilex.piper.user_motion import require_controller_idle, send_target


NAME = SERVO_CARD
RATE_HZ = 20
WATCHDOG_MS = 250
OBS_AGE_MS = 300
STEP_DEG = .1
MAX_TRACKING_ERROR_DEG = .5
SPEED_PERCENT = 1
FIRST_FRAME_SECONDS = 10.  # Allow the VLA provider to produce its first chunk.


def descriptor(bounds):
    return {
        'control_interface': 'motus.control/1',
        'mode': 'joint_position',
        'dof': 6,
        'joint_names': list(JOINT_NAMES),
        'units': {'angle': 'rad', 'linear': 'm', 'time': 's'},
        'limits': {
            'lower': [math.radians(low) for low, _ in bounds],
            'upper': [math.radians(high) for _, high in bounds],
            'max_delta_per_step': [math.radians(STEP_DEG)] * 6,
        },
        'rate': {'max_hz': RATE_HZ, 'expected_hz': RATE_HZ,
                 'watchdog_ms': WATCHDOG_MS, 'max_obs_age_ms': OBS_AGE_MS},
        'force_torque': None,
    }


class PiperServo:
    def __init__(self, runtime, namespace):
        namespace = namespace.strip('/')
        if not namespace:
            raise ValueError('PiPER servo requires a ROS namespace.')
        self.runtime = runtime
        self._lifecycle = threading.RLock()
        self._lock = threading.Lock()
        self._node = self._binding = self._thread = None
        self._feedback_node = None
        self._state_topic = f'/{namespace}/{NAME}/state'
        self._topic = ''
        self._latest = None
        self._cancel = threading.Event()
        self._status = {'state': 'idle'}

    def get_tool(self):
        schema = action_schema({
            'info': ([], 'Read the control descriptor and session status.'),
            'start': (['input_topic'], 'Bind the command stream without arming.'),
            'arm': (['workspace_clear', 'take_control'], 'Take control of a ready, stationary arm.'),
            'disarm': ([], 'Stop accepting commands and request a measured hold.'),
            'stop': ([], 'Disarm and disconnect the stream.'),
        }, {
            'input_topic': {'type': 'string', 'description': 'Connected control/joint source.'},
            'workspace_clear': {'type': 'boolean', 'enum': [False, True], 'default': False},
            'take_control': {'type': 'boolean', 'enum': [False, True], 'default': False},
        })
        schema['properties']['action']['default'] = 'info'
        schema.update({
            'x-resource': 'arm',
            'x-is-dangerous': True,
            'x-manual-execution': True,
            'x-stop': {'pending_states': ['arming', 'armed', 'streaming', 'disarming'],
                       'failed_states': ['stop_unconfirmed']},
            'x-hooks': {event: {'action': 'disarm'}
                        for event in ('on_interrupt_motion', 'on_interrupt_all')},
        })
        return tool(NAME, 'actuator', 'Stream six absolute PiPER joint positions in radians.',
                    schema, topic_in=[{'format': 'control/joint'}],
                    topic_out=[{'format': 'state/joint', 'topic': self._state_topic,
                                'desc': 'Measured PiPER joint positions in radians'}])

    def start(self):
        """Advertise passive feedback as soon as the driver bundle starts."""
        with self._lifecycle:
            ros = self.runtime.ros2
            if self._feedback_node is not None or ros is None or ros.executor_core is None:
                return
            from rclpy.node import Node
            from rclpy.qos import QoSProfile, ReliabilityPolicy
            from std_msgs.msg import String

            node = Node(NAME + '_feedback', context=ros.ctx_core)
            try:
                qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
                pub = node.create_publisher(String, self._state_topic, qos)
                node.create_timer(1 / RATE_HZ, lambda: self._publish_state(node, pub, String))
                if not ros.executor_core.add_node(node):
                    raise RuntimeError('Could not register PiPER feedback node.')
            except BaseException:
                node.destroy_node()
                raise
            with self._lock:
                self._feedback_node = node

    def _publish_state(self, node, publisher, message_type):
        try:
            snapshot = self.runtime.read_monitor_snapshot()
            if not snapshot['fresh']:
                return
            message = message_type()
            message.data = json.dumps({
                'schema': 'motus.control/1', 'kind': 'joint_state', 'dof': len(JOINT_NAMES),
                'joint_names': list(JOINT_NAMES), 'values': list(map(math.radians, snapshot['joints_deg'])),
                'stamp_ms': int(snapshot['feedback_time'] * 1000),
            })
            with self._lock:
                if self._feedback_node is not node:
                    return
            publisher.publish(message)
        except Exception:
            # Drop one broken sample without terminating the shared executor.
            return

    def dispatch(self, action, args):
        if action in ('info', NAME):
            return self.info()
        if action == 'start':
            return self._bind(args.get('input_topic', ''))
        if action == 'arm':
            confirm(args, 'workspace_clear')
            confirm(args, 'take_control')
            return self._arm()
        if action == 'disarm':
            return self.disarm()
        if action == 'stop':
            return self._unbind(stopping=True)
        raise ValueError(f'Unsupported {NAME} action: {action}')

    def info(self):
        with self._lock:
            result = {**self._status, 'input': self._topic, 'topic_out': [
                {'topic': self._state_topic, 'format': 'state/joint'}]}
        try:
            with self.runtime.connection_lock:
                driver = self.runtime.driver
                bounds = (driver.joint_bounds_deg() if driver is not None
                          else self.runtime.config.get('joint_limits_deg'))
                if bounds is None:
                    raise ValueError('Configure joint_limits_deg to advertise limits before CAN connects.')
                result['control_interface'] = descriptor(bounds)
        except (RuntimeError, ValueError) as exc:
            result.update(control_interface=None, descriptor_error=str(exc))
        return result

    def _set_status(self, **fields):
        with self._lock:
            if self._cancel.is_set() and fields.get('state') in ('armed', 'streaming'):
                fields.pop('state')
            if fields.get('hold_submitted'):
                self._status.pop('previous_hold_error', None)
            self._status.update(fields)

    def _bind(self, topic):
        if not isinstance(topic, str) or not topic.startswith('/') or topic == '/':
            raise ValueError('An absolute input_topic is required.')
        with self._lifecycle:
            if self._topic == topic:
                return self.info()
            result = self._unbind()
            if result['state'] == 'disarming':
                raise RuntimeError('Previous PiPER servo session is still stopping.')
            ros = self.runtime.ros2
            if ros is None or ros.executor_core is None:
                raise RuntimeError('Core ROS executor is unavailable.')
            from rclpy.node import Node
            from rclpy.qos import QoSProfile, ReliabilityPolicy
            from std_msgs.msg import String

            self.runtime.start(NAME)
            node = Node('piper_servo', context=ros.ctx_core)
            binding = object()
            try:
                node.create_subscription(String, topic, lambda msg: self._receive(binding, msg.data),
                                         QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
                if not ros.executor_core.add_node(node):
                    raise RuntimeError('Could not register PiPER servo ROS node.')
            except BaseException:
                node.destroy_node()
                raise
            with self._lock:
                self._node, self._binding, self._topic = node, binding, topic
                if self._status['state'] != 'stop_unconfirmed':
                    previous_hold_error = self._status.get('previous_hold_error')
                    self._status = {'state': 'ready'}
                    if previous_hold_error is not None:
                        self._status['previous_hold_error'] = previous_hold_error
            return self.info()

    def _receive(self, binding, payload):
        with self._lock:
            if binding is not self._binding or self._cancel.is_set():
                return
            if len(payload) > 4096:
                self._status['last_drop'] = 'Control frame exceeds 4096 bytes.'
            elif self._status['state'] in ('armed', 'streaming'):
                self._latest = payload

    def _arm(self):
        with self._lifecycle:
            if not self._topic:
                raise RuntimeError('Connect a control/joint topic before arming.')
            if self._thread is not None and self._thread.is_alive():
                raise RuntimeError('A PiPER servo session is already active.')
            self.runtime.require_motion_permission()
            with self._lock:
                self._latest = None
                self._cancel.clear()
                previous_hold_error = self._status.get('hold_error', self._status.get('previous_hold_error'))
                self._status = {'state': 'arming', 'applied_frames': 0}
                if previous_hold_error is not None:
                    self._status['previous_hold_error'] = previous_hold_error
            self._thread = threading.Thread(target=self._run, name=NAME, daemon=True)
            self._thread.start()
            return self.info()

    def disarm(self):
        with self._lifecycle:
            self._cancel.set()
            if self._thread is not None and self._thread.is_alive():
                with self._lock:
                    if self._status['state'] in ('arming', 'armed', 'streaming'):
                        self._status['state'] = 'disarming'
                self._thread.join(timeout=1.)
                if self._thread.is_alive():
                    return {**self.info(), 'state': 'disarming'}
            return self.info()

    def _unbind(self, *, stopping=False):
        with self._lifecycle:
            if stopping and self._topic:
                # Close manual permission even if the hold is still pending
                # when disarm returns. Changing topics uses disarm alone.
                with self.runtime.lifecycle:
                    self.runtime.revoke_manual_permission()
            result = self.disarm()
            if result['state'] == 'disarming':
                return result
            if stopping and self._topic:
                self.runtime.request_stop(NAME)
            with self._lock:
                node, self._node = self._node, None
                self._binding = self._latest = None
                self._topic = ''
                if self._status['state'] != 'stop_unconfirmed':
                    self._status['state'] = 'idle'
            if node is not None:
                self._destroy_node(node)
            return self.info()

    def _destroy_node(self, node):
        try:
            self.runtime.ros2.executor_core.remove_node(node)
        finally:
            node.destroy_node()

    def stop(self):
        with self._lifecycle:
            try:
                return self._unbind(stopping=True)
            finally:
                with self._lock:
                    node, self._feedback_node = self._feedback_node, None
                if node is not None:
                    self._destroy_node(node)

    def _active(self):
        if self._cancel.is_set() or self.runtime.cancel.is_set():
            raise RuntimeError('Servo session cancelled.')
        self.runtime.require_motion_permission()
        if self.runtime.driver is not None:
            self.runtime.driver._check_cancelled()

    def _run(self):
        try:
            with self.runtime.operation(NAME, 'stream'):
                self._active()
                driver = self.runtime.connected(cancel_event=self.runtime.cancel)
                state = checked_state(driver, ready=True)
                require_controller_idle(driver)
                terminal = self._stream(driver, state)
        except Exception as exc:
            terminal = {'state': 'disarmed', 'reason': str(exc)}
        self._set_status(**terminal)

    def _stream(self, driver, initial):
        attempted = False
        applied = 0
        last_target = initial.joints_deg

        def mark_attempted():
            nonlocal attempted
            self._active()
            attempted = True

        contract = parse_descriptor(descriptor(driver.joint_bounds_deg()))

        step_deg = tuple(map(math.degrees, contract.max_delta_per_step))

        def apply(values, _gripper):
            nonlocal last_target
            measured = checked_state(driver, ready=True).joints_deg
            target = []
            for value, actual, previous, step in zip(values, measured, last_target, step_deg):
                # The sink limits change from the previous target. Stop if
                # the two intervals (previous ± step and measured ± step)
                # are disjoint. Their centers can be at most two steps apart.
                if round(abs(actual - previous), 3) > round(2 * step, 3):
                    raise RuntimeError('Measured joints diverged from the last servo target.')
                lower = round(actual - step, 3)
                upper = round(actual + step, 3)
                target.append(round(min(max(math.degrees(value), lower), upper), 3))
            target = tuple(target)
            send_target(driver, target, SPEED_PERCENT, 'joints', self._active,
                        on_submission=mark_attempted, on_target_submission=self._active,
                        max_joint_error_deg=MAX_TRACKING_ERROR_DEG)
            last_target = target

        started = time.monotonic()
        first_frame_deadline = started + FIRST_FRAME_SECONDS
        next_frame = started
        sink = ControlSink(contract, apply, require_observation=True, require_live_lease=True,
                           min_stamp_ms=int(time.time() * 1000), future_tolerance_ms=10,
                           max_ttl_ms=WATCHDOG_MS, hold_on_command_expiry=True,
                           reject_out_of_range_targets=True)
        sink.rebase(tuple(map(math.radians, last_target)))
        self._set_status(state='armed')
        reason = 'disarmed'
        try:
            while True:
                self._active()
                now = time.monotonic()
                if not applied and now >= first_frame_deadline:
                    reason = 'first_command_timeout'
                    break
                if sink.tick() is not None:
                    reason = 'command_stream_expired'
                    break
                with self._lock:
                    payload = self._latest if now >= next_frame else None
                    if payload is not None:
                        self._latest = None
                if payload is not None:
                    outcome = self._submit(sink, payload)
                    if outcome is not None and outcome.applied:
                        # The measured lead clamp may further narrow the sink's proposal.
                        sink.rebase(tuple(map(math.radians, last_target)))
                        applied += 1
                        next_frame = time.monotonic() + 1 / RATE_HZ
                        self._set_status(state='streaming', applied_frames=applied)
                self._cancel.wait(.01)
        except Exception as exc:
            reason = str(exc)
        self._set_status(state='disarming', reason=reason)
        if attempted:
            def require_hold_owner():
                # This worker holds the operation gate until _stream returns.
                # A stop revokes new targets, while an owned measured hold can
                # still replace the last target if send_target sees healthy CAN.
                if self.runtime.active_card != NAME or self.runtime.driver is not driver:
                    raise RuntimeError('Servo no longer owns the arm.')

            try:
                send_target(driver, None, SPEED_PERCENT, 'joints', require_hold_owner, hold=True)
            except Exception as exc:
                return {'state': 'stop_unconfirmed', 'hold_error': str(exc)}
        return {'state': 'disarmed', 'hold_submitted': attempted}

    def _submit(self, sink, payload):
        try:
            message = json.loads(payload)
            if isinstance(message, dict) and message.get('gripper') is not None:
                raise ValueError('PiPER servo does not accept a gripper target.')
        except (ValueError, RecursionError) as exc:
            self._set_status(last_rejection=str(exc))
            return None
        outcome = sink.submit(message)
        if outcome.verdict in (Verdict.REJECTED, Verdict.ABORTED):
            self._set_status(last_rejection=outcome.reason)
        elif outcome.verdict == Verdict.DROPPED:
            self._set_status(last_drop=outcome.reason)
        return outcome
