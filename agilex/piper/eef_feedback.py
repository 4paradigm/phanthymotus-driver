"""Read-only measured SDK end-effector pose stream on the shared CAN receiver."""
import math
import re
import threading
import time

from common.control.rotation import normalize
from common.vendor_runtime import tool
from agilex.piper.intent_motion import end_pose
from agilex.piper.monitor import _RosPublisher
from agilex.piper.runtime import PiperRuntime
from agilex.piper.status_card import ReadOnlyReceiver


def pose_sample(driver):
    pose = end_pose(driver)
    roll, pitch, yaw = (math.radians(angle) / 2 for angle in pose.orientation_deg)
    cr, cp, cy = map(math.cos, (roll, pitch, yaw))
    sr, sp, sy = map(math.sin, (roll, pitch, yaw))
    quaternion = normalize((sr * cp * cy - cr * sp * sy,
                            cr * sp * cy + sr * cp * sy,
                            cr * cp * sy - sr * sp * cy,
                            cr * cp * cy + sr * sp * sy))
    return {
        'timestamp': pose.feedback_time,
        'timestamp_ms': int(pose.feedback_time * 1000),
        'frame_id': 'base_link',
        'reference': 'sdk_end_pose',
        'position_m': [value / 1000 for value in pose.position_mm],
        'orientation_xyzw': list(quaternion),
    }


class EndPoseStream:
    def __init__(self, runtime, ros2, publisher_factory=None, *, side=None, instance_id=None):
        self.runtime = runtime
        self.ros2 = ros2
        self.namespace = runtime.topic.rsplit('/', 1)[0].strip('/')
        self.side = side
        self.publisher_name = self.namespace + '/eef_feedback'
        topic = {'topic': f'/{self.namespace}/state/eef_feedback', 'format': 'data/json'}
        if instance_id is not None:
            self.publisher_name += f'/{instance_id}'
            topic['topic'] = f'/{self.namespace}/{instance_id}/state/eef_feedback'
        self.topics = [topic]
        self.publisher_factory = publisher_factory or _RosPublisher
        self.lock = threading.RLock()
        self.running = False
        self.transport = None
        self.generation = 0
        self.last_timestamp = None
        self.error = None

    def start(self):
        with self.lock:
            if not self.running:
                self.generation += 1
                generation = self.generation
                if self.ros2 is not None:
                    self.transport = self.publisher_factory(
                        self.ros2, self.publisher_name, self.topics,
                        0.1, lambda: self.tick(generation))
                self.running = True
            return self.info()

    def stop(self):
        with self.lock:
            self.running = False
            self.generation += 1
            transport, self.transport = self.transport, None
            self.last_timestamp = None
            self.error = None
        if transport is not None:
            transport.close()
        return self.info()

    def info(self):
        with self.lock:
            state = 'idle'
            if self.running:
                state = 'error' if self.error else 'loading' if self.last_timestamp is None else 'running'
            return {'state': state,
                    'topic_out': self.topics, 'publish_hz': 10,
                    'publishing': self.transport is not None, 'read_only': True,
                    'last_timestamp': self.last_timestamp,
                    'data_age_ms': None if self.last_timestamp is None else
                    max(0, (time.time() - self.last_timestamp) * 1000),
                    'publish_error': self.error}

    def tick(self, generation):
        with self.lock:
            if not self.running or generation != self.generation or self.transport is None:
                return
            if not self.runtime.connection_lock.acquire(blocking=False):
                return
            try:
                if self.runtime.closed or self.runtime.driver is None:
                    self.last_timestamp = None
                    self.error = None
                    return
                sample = pose_sample(self.runtime.driver)
                if self.side is not None:
                    sample['arm'] = self.side
                if sample['timestamp'] != self.last_timestamp:
                    self.transport.publish('data/json', sample)
                    self.last_timestamp = sample['timestamp']
                self.error = None
            except Exception as exc:
                self.error = str(exc).replace('\n', ' ')[:200]
            finally:
                self.runtime.connection_lock.release()


class EefFeedback:
    """One publisher per canvas instance, with shared CAN runtimes by side."""

    def __init__(self, runtime, ros2, *, shared_receivers=None):
        self.lock = threading.RLock()
        self.runtime = runtime
        self.ros2 = ros2
        self.instances = {}
        self.closed = False
        config = runtime.config
        self.shared_receivers = set(shared_receivers.values()) if shared_receivers else {runtime}
        if shared_receivers:
            self.receivers = dict(shared_receivers)
            return
        interfaces = config.get('eef_feedback_can_interfaces')
        if interfaces is None:
            self.receivers = {None: runtime}
            return
        if (not isinstance(interfaces, dict) or set(interfaces) != {'left', 'right'}
                or any(not isinstance(name, str) or not re.fullmatch(r'[A-Za-z0-9_-]{1,15}', name)
                       for name in interfaces.values())
                or interfaces['left'] == interfaces['right']):
            raise ValueError('eef_feedback_can_interfaces requires distinct left and right CAN interface names')
        if config.get('can_transport', 'socketcan') != 'socketcan':
            raise ValueError('Dual-arm end-effector feedback requires SocketCAN')

        namespace = runtime.topic.rsplit('/piper/', 1)[0].strip('/')
        self.receivers = {}
        for side in ('left', 'right'):
            interface = interfaces[side]
            self.receivers[side] = runtime if interface == config.get('can_interface', 'can0') else PiperRuntime(
                {**config, 'can_interface': interface,
                 'data_dir': runtime.data_dir / 'eef_feedback' / interface},
                namespace, driver_factory=lambda can_name: runtime.factory(can_name))

    def get_tools(self):
        definition = tool(
            'eef_feedback', 'sensor',
            'Measured SDK end-effector pose for one arm at up to 10 Hz.',
            {'type': 'object', 'properties': {}, 'additionalProperties': False},
            topic_out=[{'format': 'data/json'}])
        definition.update(title='End-effector feedback', multiInstance=True)
        if None not in self.receivers:
            definition['configSchema'] = {
                'type': 'object', 'required': ['arm'], 'properties': {
                    'arm': {'type': 'string', 'title': 'Arm', 'scope': 'instance',
                            'enum': ['left', 'right'], 'enumNames': ['Left', 'Right']},
                }}
        return [definition]

    def start(self):
        """Reopen dispatch and defer publication until Core starts an instance."""
        with self.lock:
            self.closed = False

    def _stop_instance(self, receiver):
        receiver.stop()
        runtime = receiver.runtime
        if (runtime not in self.shared_receivers and not any(
                other.runtime is runtime and other.monitor.running
                for other in self.instances.values())):
            runtime.stop()

    def stop(self):
        with self.lock:
            self.closed = True
            errors = []
            for instance in self.instances.values():
                try:
                    self._stop_instance(instance)
                except Exception as exc:
                    errors.append(exc)
            if errors:
                raise errors[0]

    def _info(self, instance, instance_id):
        info = instance.info()
        if instance.monitor.running and info['connection_error']:
            info['state'] = 'error'
        return {**info, 'instance_id': instance_id,
                'arm': instance.monitor.side, 'can_interface': instance.runtime.config.get('can_interface', 'can0')}

    def dispatch(self, action, args):
        allowed = {'action', 'instance_id', '_tool_name', 'arm'}
        if args.get('input_topic') == '':
            allowed.add('input_topic')
        if set(args) - allowed or action not in {'eef_feedback', 'config', 'start', 'stop', 'info'}:
            raise ValueError('End-effector feedback only supports read-only lifecycle operations.')
        instance_id = args.get('instance_id', '')
        if not isinstance(instance_id, str) or (instance_id and not re.fullmatch(
                r'[A-Za-z_][A-Za-z0-9_-]{0,127}', instance_id)):
            raise ValueError('Invalid instance_id')
        topic_id = instance_id.replace('-', '_') or None
        with self.lock:
            if self.closed:
                raise RuntimeError('Driver is shutting down')
            if 'arm' in args and (not isinstance(args['arm'], str) or args['arm'] not in self.receivers):
                raise ValueError('Select a configured left or right arm')
            if topic_id is None and None not in self.receivers:
                if action in {'info', 'eef_feedback'}:
                    return {**self.get_tools()[0], 'state': 'idle', 'read_only': True}
                raise ValueError('A valid instance_id is required for dual-arm feedback')
            if any(key != instance_id and key.replace('-', '_') == topic_id for key in self.instances):
                raise ValueError("instance_id collides with another card's DDS topic")
            instance = self.instances.get(instance_id)
            if action == 'stop' and instance is not None:
                self._stop_instance(instance)
                return self._info(instance, instance_id)
            side = args.get('arm', instance.monitor.side if instance else None)
            if action in {'info', 'eef_feedback', 'stop'} and instance is None:
                stream = EndPoseStream(self.runtime, self.ros2, instance_id=topic_id)
                return {**stream.info(), 'instance_id': instance_id, 'arm': side}
            if action in {'config', 'start'}:
                if side not in self.receivers:
                    raise ValueError('Select left or right arm before starting')
                if instance is None or instance.monitor.side != side:
                    if instance is not None and (instance.monitor.running or instance.info()['connection_stopping']):
                        raise ValueError('Stop this card before changing its arm')
                    runtime = self.receivers[side]
                    monitor = EndPoseStream(runtime, self.ros2, side=side, instance_id=topic_id)
                    instance = ReadOnlyReceiver(runtime, monitor, auto_connect=True, reopen_runtime=True,
                                                protect_arm_control=runtime is self.runtime)
                    self.instances[instance_id] = instance
                if action == 'start':
                    instance.start()
            return self._info(instance, instance_id)
