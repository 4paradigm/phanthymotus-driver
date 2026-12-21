"""Read-only measured SDK end-effector pose stream on the shared CAN receiver."""
import math
import threading
import time

from common.control.rotation import normalize
from common.vendor_runtime import tool
from agilex.piper.intent_motion import end_pose
from agilex.piper.monitor import _RosPublisher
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
    def __init__(self, runtime, ros2, publisher_factory=None):
        self.runtime = runtime
        self.ros2 = ros2
        self.namespace = runtime.topic.rsplit('/', 1)[0].strip('/')
        self.topics = [{'topic': f'/{self.namespace}/state/eef_feedback', 'format': 'data/json'}]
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
                        self.ros2, self.namespace + '/eef_feedback', self.topics,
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
                if sample['timestamp'] != self.last_timestamp:
                    self.transport.publish('data/json', sample)
                    self.last_timestamp = sample['timestamp']
                self.error = None
            except Exception as exc:
                self.error = str(exc).replace('\n', ' ')[:200]
            finally:
                self.runtime.connection_lock.release()


class EefFeedback(PiperStatusCard):
    def __init__(self, runtime, ros2):
        super().__init__(runtime, EndPoseStream(runtime, ros2), auto_connect=True)

    def get_tools(self):
        definition = tool('eef_feedback', 'sensor',
            'Measured SDK end-effector pose at 10 Hz: base-frame position in metres, '
            'unit XYZW quaternion and SDK feedback time in Unix seconds and milliseconds.',
            {'type': 'object', 'properties': {}, 'additionalProperties': False},
            topic_out=self.monitor.topics)
        definition['title'] = 'End-effector feedback'
        return [definition]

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

    def dispatch(self, action, args):
        allowed = {'action', 'instance_id', '_tool_name'}
        if args.get('input_topic') == '':
            allowed.add('input_topic')
        if set(args) - allowed or action not in {'eef_feedback', 'start', 'stop', 'info'}:
            raise ValueError('End-effector feedback only supports read-only lifecycle operations.')
        return getattr(self, 'info' if action == 'eef_feedback' else action)()
