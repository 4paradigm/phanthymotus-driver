"""Core-domain bridge for authenticated Q1 servo velocity frames."""

import json
import os

from common.control.bridge import validate_frame

TOPIC = "/primebot_q1/loco_servo/velocity"
MAX_PAYLOAD = 4096


class Q1VelocityBridge:
    """Forward only signed, fresh loco_servo frames into the isolated vendor process."""

    def __init__(self, ros, link, *, token=None):
        self.ros, self.link = ros, link
        self.token = os.environ.get("Q1_SERVO_BRIDGE_TOKEN", "") if token is None else token
        self.node = None
        self.rejected = 0

    def get_tools(self):
        return []

    def start(self):
        if self.ros.executor_core is None:
            print("[q1] Core DDS disabled; live navigation bridge unavailable", flush=True)
            return
        from std_msgs.msg import String
        from rclpy.qos import QoSProfile, QoSReliabilityPolicy
        self.node = self.ros.rclpy.create_node(
            "primebot_q1_loco_servo_bridge", context=self.ros.ctx_core,
            start_parameter_services=False)
        try:
            self.node.create_subscription(
                String, TOPIC, self._receive,
                QoSProfile(depth=1, reliability=QoSReliabilityPolicy.BEST_EFFORT))
            self.ros.executor_core.add_node(self.node)
        except Exception:
            self.node.destroy_node()
            self.node = None
            raise

    def _receive(self, message):
        try:
            if not isinstance(message.data, str) or len(message.data) > MAX_PAYLOAD:
                self.rejected += 1
                return
            frame = json.loads(message.data)
            reason = validate_frame(frame, self.token)
            if reason:
                self.rejected += 1
                return
            self.link.offer_velocity(frame)
        except (ValueError, TypeError, OverflowError, RecursionError):
            self.rejected += 1

    def stop(self):
        node, self.node = self.node, None
        if node is not None:
            self.ros.executor_core.remove_node(node)
            node.destroy_node()
