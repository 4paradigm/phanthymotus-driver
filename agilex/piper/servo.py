"""Single-arm motus.control/1 adapter for the PiPER SDK joint position mode."""

import json
import math
import threading
import time

from common.control import ControlSink, parse_descriptor
from common.vendor_runtime import action_schema, tool
from agilex.piper.intent_motion import checked_state
from agilex.piper.monitor import JOINT_NAMES
from agilex.piper.runtime import confirm
from agilex.piper.user_motion import require_controller_idle, send_target


NAME = 'piper_servo'
RATE_HZ = 20
WATCHDOG_MS = 250
OBS_AGE_MS = 300
STEP_DEG = .1
MAX_TRACKING_ERROR_DEG = .5
SPEED_PERCENT = 1
FIRST_FRAME_SECONDS = 1.


def descriptor(driver):
    bounds = driver.joint_bounds_deg()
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
    def __init__(self, runtime):
        self.runtime = runtime
        self._lifecycle = threading.RLock()
        self._lock = threading.Lock()
        self._node = self._binding = self._thread = None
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
            'x-hooks': {event: {'action': 'disarm'}
                        for event in ('on_interrupt_motion', 'on_interrupt_all')},
        })
        return tool(NAME, 'actuator', 'Stream six absolute PiPER joint positions in radians.',
                    schema, topic_in=[{'format': 'control/joint'}])

    def start(self):
        pass  # The bundle starts before a canvas source is connected.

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
            return self.stop()
        raise ValueError(f'Unsupported {NAME} action: {action}')

    def info(self):
        with self._lock:
            result = {**self._status, 'input': self._topic}
        try:
            with self.runtime.connection_lock:
                driver = self.runtime.driver
                result['control_interface'] = descriptor(driver) if driver is not None else None
        except (RuntimeError, ValueError) as exc:
            result.update(control_interface=None, descriptor_error=str(exc))
        return result

    def _set_status(self, **fields):
        with self._lock:
            self._status.update(fields)

    def _bind(self, topic):
        if not isinstance(topic, str) or not topic.startswith('/') or topic == '/':
            raise ValueError('An absolute input_topic is required.')
        with self._lifecycle:
            if self._topic == topic:
                return self.info()
            result = self.stop()
            if result['state'] == 'stopping':
                raise RuntimeError('Previous PiPER servo session is still stopping.')
            ros = self.runtime.ros2
            if ros is None or ros.executor_core is None:
                raise RuntimeError('Core ROS executor is unavailable.')
            from rclpy.node import Node
            from rclpy.qos import QoSProfile, ReliabilityPolicy
            from std_msgs.msg import String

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
                    self._status = {'state': 'ready'}
            return self.info()

    def _receive(self, binding, payload):
        with self._lock:
            if binding is self._binding and not self._cancel.is_set() and len(payload) <= 4096:
                if self._status['state'] in ('armed', 'streaming'):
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
                self._status = {'state': 'arming', 'applied_frames': 0}
            self._thread = threading.Thread(target=self._run, name=NAME, daemon=True)
            self._thread.start()
            return self.info()

    def disarm(self):
        with self._lifecycle:
            self._cancel.set()
            if self._thread is not None and self._thread.is_alive():
                self._thread.join(timeout=1.)
                if self._thread.is_alive():
                    return {**self.info(), 'state': 'stopping'}
            return self.info()

    def stop(self):
        with self._lifecycle:
            result = self.disarm()
            if result['state'] == 'stopping':
                return result
            with self._lock:
                node, self._node = self._node, None
                self._binding = self._latest = None
                self._topic = ''
                if self._status['state'] == 'ready':
                    self._status = {'state': 'idle'}
            if node is not None:
                self.runtime.ros2.executor_core.remove_node(node)
                node.destroy_node()
            return self.info()

    def _active(self):
        if self._cancel.is_set() or self.runtime.cancel.is_set():
            raise RuntimeError('Servo session cancelled.')
        self.runtime.require_motion_permission()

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

        def mark_attempted():
            nonlocal attempted
            self._active()
            attempted = True

        contract = parse_descriptor(descriptor(driver))

        def apply(values, _gripper):
            target = tuple(round(math.degrees(value), 3) for value in values)
            actual = checked_state(driver, ready=True).joints_deg
            if any(abs(a - b) > MAX_TRACKING_ERROR_DEG for a, b in zip(actual, target)):
                raise RuntimeError('Target exceeds the measured joint tracking envelope.')
            send_target(driver, target, SPEED_PERCENT, 'joints', self._active,
                        on_submission=mark_attempted, on_target_submission=self._active)

        started = time.monotonic()
        deadline = started + FIRST_FRAME_SECONDS
        next_frame = started
        sink = ControlSink(contract, apply, require_observation=True, require_live_lease=True,
                           min_stamp_ms=int(time.time() * 1000), future_tolerance_ms=10,
                           max_ttl_ms=WATCHDOG_MS)
        sink.rebase(tuple(map(math.radians, initial.joints_deg)))
        self._set_status(state='armed')
        reason = 'disarmed'
        try:
            while True:
                self._active()
                now = time.monotonic()
                if now >= deadline or sink.tick() is not None:
                    reason = 'command_stream_expired' if applied else 'first_command_timeout'
                    break
                with self._lock:
                    payload = self._latest if now >= next_frame else None
                    if payload is not None:
                        self._latest = None
                if payload is not None:
                    outcome = self._submit(sink, contract, payload)
                    if outcome is not None and outcome.applied:
                        applied += 1
                        next_frame = now + 1 / RATE_HZ
                        deadline = outcome.expires_at_ms / 1000
                        self._set_status(state='streaming', applied_frames=applied)
                self._cancel.wait(.01)
        except Exception as exc:
            reason = str(exc)
        self._set_status(state='disarming', reason=reason)
        if attempted:
            try:
                actual = checked_state(driver, ready=True).joints_deg
                send_target(driver, actual, SPEED_PERCENT, 'joints',
                            self.runtime.require_motion_permission, hold=True)
            except Exception as exc:
                return {'state': 'stop_unconfirmed', 'hold_error': str(exc)}
        return {'state': 'disarmed', 'hold_submitted': attempted}

    def _submit(self, sink, contract, payload):
        try:
            message = json.loads(payload)
            if not isinstance(message, dict) or message.get('gripper') is not None:
                raise ValueError('Expected a joint command without a gripper target.')
            values = message.get('values')
            if (not isinstance(values, list) or len(values) != 6
                    or any(type(v) not in (int, float) or not lo <= v <= hi
                           for v, lo, hi in zip(values, contract.lower, contract.upper))):
                raise ValueError('Expected six finite joint angles inside the effective limits.')
        except (ValueError, RecursionError) as exc:
            self._set_status(last_rejection=str(exc))
            return None
        outcome = sink.submit(message)
        if not outcome.applied:
            self._set_status(last_rejection=outcome.reason)
        return outcome
