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
from agilex.piper.status_card import PiperStatusCard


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
    def __init__(self, runtime, ros2, publisher_factory=None, *, side=None):
        self.runtime = runtime
        self.ros2 = ros2
        self.namespace = runtime.topic.rsplit('/', 1)[0].strip('/')
        self.side = side
        self.publisher_name = self.namespace + '/eef_feedback'
        topic = {'topic': f'/{self.namespace}/state/eef_feedback', 'format': 'data/json'}
        if side is not None:
            self.publisher_name += f'/{side}'
            topic['topic'] += f'/{side}'
            topic['description'] = f'{side.capitalize()} arm end-effector feedback'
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
            return {'state': 'running' if self.running else 'idle',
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
                    raise RuntimeError('Waiting for the shared PiPER receiver.')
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


class ArmFeedback(PiperStatusCard):
    def __init__(self, runtime, ros2, *, side=None, owns_runtime=False):
        super().__init__(runtime, EndPoseStream(runtime, ros2, side=side), auto_connect=True)
        self.owns_runtime = owns_runtime

    def stop(self):
        try:
            return super().stop()
        finally:
            if self.owns_runtime:
                self.runtime.stop()

    def start(self):
        with self.runtime.lifecycle:
            if self.runtime.closed:
                if self.runtime.gate.locked():
                    raise RuntimeError('The driver is stopping; retry after it completes.')
                self.runtime.closed = False
                self.runtime.stopped_cards.add('arm_control')
                self.runtime.cancel.clear()
        return super().start()

    def info(self):
        result = self.monitor.info()
        result.update(connection_error=self._connection_error,
                      connection_stopping=bool(self._connection_stop.is_set()
                          and self._connection_thread is not None and self._connection_thread.is_alive()))
        if result['connection_stopping']:
            result['state'] = 'stopping'
        return result

class EefFeedback:
    def __init__(self, runtime, ros2):
        self.lock = threading.RLock()
        config = runtime.config
        interfaces = config.get('eef_feedback_can_interfaces')
        if interfaces is None:
            self.arms = {None: ArmFeedback(runtime, ros2)}
            return
        if (not isinstance(interfaces, dict) or set(interfaces) != {'left', 'right'}
                or any(not isinstance(name, str) or not re.fullmatch(r'[A-Za-z0-9_-]{1,15}', name)
                       for name in interfaces.values())
                or interfaces['left'] == interfaces['right']):
            raise ValueError('eef_feedback_can_interfaces requires distinct left and right CAN interface names')
        if config.get('can_transport', 'socketcan') != 'socketcan':
            raise ValueError('Dual-arm end-effector feedback requires SocketCAN')

        namespace = runtime.topic.rsplit('/piper/', 1)[0].strip('/')
        self.arms = {}
        for side in ('left', 'right'):
            interface = interfaces[side]
            shared = interface == config.get('can_interface', 'can0')
            receiver = runtime if shared else PiperRuntime(
                {**config, 'can_interface': interface,
                 'data_dir': runtime.data_dir / 'eef_feedback' / interface},
                namespace, driver_factory=runtime.factory)
            self.arms[side] = ArmFeedback(receiver, ros2, side=side, owns_runtime=not shared)

    def topics(self):
        return [topic for arm in self.arms.values() for topic in arm.monitor.topics]

    def get_tools(self):
        definition = tool(
            'eef_feedback', 'sensor',
            'Measured SDK end-effector pose at up to 10 Hz per arm: base-frame position '
            'in metres, unit XYZW quaternion and SDK feedback time in Unix seconds and milliseconds.',
            {'type': 'object', 'properties': {}, 'additionalProperties': False},
            topic_out=self.topics())
        definition['title'] = 'End-effector feedback'
        return [definition]

    def start(self):
        with self.lock:
            try:
                for arm in self.arms.values():
                    arm.start()
            except Exception:
                self.stop()
                raise
            return self.info()

    def stop(self):
        with self.lock:
            errors = []
            for arm in self.arms.values():
                try:
                    arm.stop()
                except Exception as exc:
                    errors.append(exc)
            if errors:
                raise errors[0]
            return self.info()

    def info(self):
        with self.lock:
            if None in self.arms:
                return self.arms[None].info()
            arms = {
                side: {**arm.info(), 'can_interface': arm.runtime.config['can_interface']}
                for side, arm in self.arms.items()
            }
            states = {arm['state'] for arm in arms.values()}
            state = 'stopping' if 'stopping' in states else 'running' if 'running' in states else 'idle'
            return {'state': state, 'read_only': True, 'publish_hz': 10,
                    'publishing': any(arm['publishing'] for arm in arms.values()),
                    'topic_out': self.topics(), 'arms': arms}

    def dispatch(self, action, args):
        allowed = {'action', 'instance_id', '_tool_name'}
        if args.get('input_topic') == '':
            allowed.add('input_topic')
        if set(args) - allowed or action not in {'eef_feedback', 'start', 'stop', 'info'}:
            raise ValueError('End-effector feedback only supports read-only lifecycle operations.')
        return getattr(self, 'info' if action == 'eef_feedback' else action)()
