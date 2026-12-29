"""Publish sensor JSON and three RGB JPEG streams to Motus's loopback ROS2 bus."""
import json
import os
import re
import threading
import time
from pathlib import Path

IMAGE_FRAMES = {'/limx_tron2/camera': 'tron2_head_camera',
                '/limx_tron2/camera_left': 'tron2_left_wrist_camera',
                '/limx_tron2/camera_right': 'tron2_right_wrist_camera'}
DEPTH_FRAMES = {'/limx_tron2/camera_depth': 'top_depth_optical_frame',
                '/limx_tron2/camera_left_depth': 'left_depth_optical_frame',
                '/limx_tron2/camera_right_depth': 'right_depth_optical_frame'}


class JsonPublisher:
    def __init__(self, topics, image_topics=(), depth_topics=(), action_state_topics=()):
        profile = os.environ.get('FASTRTPS_DEFAULT_PROFILES_FILE', '')
        if not profile or not Path(profile).is_file():
            raise ValueError('Mount the Core DDS profile before starting this sensor driver')
        domain = os.environ.get('ROS_DOMAIN_ID', '')
        # The platform default remains strictly42. A nonstandard site must
        # explicitly bind the domain reviewed from its existing Core; merely
        # overriding ROS_DOMAIN_ID does not relax the default contract.
        core_domain = os.environ.get('TRON2_CORE_DOMAIN_ID', '42')
        if not re.fullmatch(r'0|[1-9][0-9]{0,2}', domain) or int(domain) > 232 or \
                domain != core_domain or \
                os.environ.get('RMW_IMPLEMENTATION') != 'rmw_fastrtps_cpp':
            raise ValueError('Motus sensor bus requires domain42 and FastDDS; a reviewed nonstandard Core requires matching TRON2_CORE_DOMAIN_ID')
        # The profile must be authoritative even if an inherited base env sets this.
        os.environ.pop('FASTDDS_BUILTIN_TRANSPORTS', None)
        import rclpy
        from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
        from std_msgs.msg import String
        self.rclpy, self.message_type = rclpy, String
        self.executor = self.spin_thread = None
        self.image_topics = set(image_topics)
        self.depth_topics = set(depth_topics)
        self.action_state_topics = set(action_state_topics)
        self.image_type = None
        if self.image_topics or self.depth_topics:
            from sensor_msgs.msg import CompressedImage
            self.image_type = CompressedImage
        rclpy.init()
        self.node = None
        try:
            self.node = rclpy.create_node('limx_tron2_readonly')
            qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT,
                             history=HistoryPolicy.KEEP_LAST, durability=DurabilityPolicy.VOLATILE)
            self.publishers = {topic: self.node.create_publisher(String, topic, qos) for topic in topics}
            if self.action_state_topics:
                as_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                    history=HistoryPolicy.KEEP_LAST, durability=DurabilityPolicy.VOLATILE)
                self.publishers.update({topic: self.node.create_publisher(String, topic, as_qos)
                                        for topic in self.action_state_topics})
            if self.image_topics or self.depth_topics:
                image_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                    history=HistoryPolicy.KEEP_LAST, durability=DurabilityPolicy.VOLATILE)
                self.publishers.update({topic: self.node.create_publisher(self.image_type, topic, image_qos)
                                        for topic in (self.image_topics | self.depth_topics)})
        except BaseException:
            self.close()
            raise

    def _apply_stamp(self, header, stamp_ns):
        """Preserve verified bridge capture timestamp if within sane wall-clock domain, else node clock."""
        if isinstance(stamp_ns, int) and not isinstance(stamp_ns, bool) and stamp_ns > 0:
            if abs(time.time_ns() - stamp_ns) <= 60_000_000_000:
                header.stamp.sec = int(stamp_ns // 1_000_000_000)
                header.stamp.nanosec = int(stamp_ns % 1_000_000_000)
                return
        header.stamp = self.node.get_clock().now().to_msg()

    def publish(self, topic, data, *, stamp_ns=None):
        if topic in self.image_topics:
            message = self.image_type()
            self._apply_stamp(message.header, stamp_ns)
            message.header.frame_id = IMAGE_FRAMES[topic]
            message.format, message.data = 'jpeg', data
        elif topic in self.depth_topics:
            message = self.image_type()
            self._apply_stamp(message.header, stamp_ns)
            message.header.frame_id = DEPTH_FRAMES[topic]
            message.format, message.data = '16UC1; compressedDepth zlib', data
        else:
            message = self.message_type()
            message.data = json.dumps(data, ensure_ascii=False, allow_nan=False)
        self.publishers[topic].publish(message)

    def subscribe_json(self, topic, callback):
        """One original ROS context, lazily spun only when a control wire starts."""
        if self.executor is None:
            from rclpy.executors import SingleThreadedExecutor
            self.executor = SingleThreadedExecutor()
            self.executor.add_node(self.node)
            self.spin_thread = threading.Thread(target=self.executor.spin,
                name='tron2_control_input', daemon=True)
            self.spin_thread.start()
        from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST, durability=DurabilityPolicy.VOLATILE)
        return self.node.create_subscription(self.message_type, topic,
            lambda message: callback(message.data), qos)

    def unsubscribe(self, subscription):
        self.node.destroy_subscription(subscription)

    def close(self):
        if self.executor is not None:
            self.executor.shutdown()
            self.spin_thread.join(timeout=5)
            self.executor = self.spin_thread = None
        if self.node:
            self.node.destroy_node()
            self.node = None
        if self.rclpy.ok():
            self.rclpy.shutdown()
