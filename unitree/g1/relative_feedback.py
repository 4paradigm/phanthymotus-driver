"""Feedback cache and planar pose controller for direct relative locomotion."""
import json
import math
import threading
import time

from common.motion.relative import MotionSafety, SafetyViolation, wrap
from common.relative_motion import RelativeController


class PoseFeedback:
    """All control feedback comes from a single loco/state odometry sample."""
    def __init__(self, clock=time.monotonic, timeout=.5):
        self.clock, self.timeout = clock, float(timeout)
        self.lock = threading.Lock()
        self.odom = None
        self.last_yaw = None
        self.unwrapped = 0.
        self.odom_generation = 0

    def _reset(self):
        self.odom, self.last_yaw, self.unwrapped = None, None, 0.
        self.odom_generation += 1

    def update_odom(self, data):
        try:
            x, y = map(float, data['position'][:2])
            vx, vy = map(float, data['velocity'][:2])
            roll, pitch, yaw = map(float, data['imu']['rpy'][:3])
            rate = float(data['yaw_speed'])
            if not all(math.isfinite(v) for v in (x, y, vx, vy, roll, pitch, yaw, rate)):
                raise ValueError('Nonfinite odometry')
        except (ValueError, TypeError, KeyError, IndexError):
            with self.lock:
                self._reset()
            return
        with self.lock:
            now = self.clock()
            if self.odom and now - self.odom['odom_stamp'] > self.timeout:
                self._reset()
            self.unwrapped += wrap(yaw - self.last_yaw) if self.last_yaw is not None else yaw
            self.last_yaw = yaw
            self.odom = dict(x=x, y=y, vx=vx, vy=vy, speed=math.hypot(vx, vy),
                odom_yaw=yaw, yaw=self.unwrapped, raw_yaw=yaw, roll=roll, pitch=pitch,
                yaw_rate=rate, angular_speed=abs(rate), odom_stamp=now,
                odom_generation=self.odom_generation, feedback_source='loco/state',
                gyroscope=data['imu'].get('gyroscope'), quaternion=data['imu'].get('quaternion'),
                accelerometer=data['imu'].get('accelerometer'))

    def snapshot(self):
        with self.lock:
            if self.odom is None:
                raise SafetyViolation('feedback_missing', 'Odometry feedback is required')
            result = dict(self.odom)
        if self.clock() - result['odom_stamp'] > self.timeout:
            raise SafetyViolation('feedback_stale', 'Odometry feedback is stale')
        return result


def create_feedback_node(namespace, feedback):
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
    from std_msgs.msg import String
    node = Node('g1_relative_move_feedback')
    qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST)
    def receive(update, message):
        try:
            data = json.loads(message.data)
        except (ValueError, TypeError):
            data = {}
        update(data)
    node.create_subscription(String, f'/{namespace}/loco/state', lambda msg: receive(feedback.update_odom, msg), qos)
    return node
