"""Relay sensor JSON and wrist depth/RGB images to Motus's loopback ROS2 bus."""
import json
import os
import re
import threading
from pathlib import Path

from depth_camera import DEPTH_FORMAT, DEPTH_SOURCES

IMAGE_FRAMES = {'/limx_tron2/camera': 'tron2_head_camera',
                '/limx_tron2/camera_left': 'tron2_left_wrist_camera',
                '/limx_tron2/camera_right': 'tron2_right_wrist_camera'}
DEPTH_FRAMES = {topic: side + '_depth_optical_frame' for topic, side in DEPTH_SOURCES.values()}


class JsonPublisher:
    def __init__(self, topics, image_topics=()):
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
        self.image_type = None
        if self.image_topics:
            from sensor_msgs.msg import CompressedImage
            self.image_type = CompressedImage
        rclpy.init()
        self.node = None
        try:
            self.node = rclpy.create_node('limx_tron2_readonly')
            qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT,
                             history=HistoryPolicy.KEEP_LAST, durability=DurabilityPolicy.VOLATILE)
            self.publishers = {topic: self.node.create_publisher(String, topic, qos) for topic in topics}
            if self.image_topics:
                image_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                    history=HistoryPolicy.KEEP_LAST, durability=DurabilityPolicy.VOLATILE)
                self.publishers.update({topic: self.node.create_publisher(self.image_type, topic, image_qos)
                                        for topic in self.image_topics})
        except BaseException:
            self.close()
            raise

    def publish(self, topic, data, *, stamp_ns=None):
        if topic in self.image_topics:
            message = self.image_type()
            if topic in DEPTH_FRAMES:
                message.header.stamp.sec, message.header.stamp.nanosec = divmod(stamp_ns, 10**9)
                message.header.frame_id = DEPTH_FRAMES[topic]
                message.format = DEPTH_FORMAT
            else:
                # RGB relay receipt time is not hardware capture time.
                message.header.stamp = self.node.get_clock().now().to_msg()
                message.header.frame_id = IMAGE_FRAMES[topic]
                message.format = 'jpeg'
            message.data = data
        else:
            message = self.message_type()
            message.data = json.dumps(data, ensure_ascii=False, allow_nan=False)
        self.publishers[topic].publish(message)

    def observation_sources(self, rgb, depth, objects=None):
        """Verify both local publishers, plus the VOP subscriber when requested."""
        if not {rgb, depth} <= self.image_topics:
            return None
        rows = [self.node.get_publishers_info_by_topic(t) for t in (rgb, depth)]
        if any(len(row) != 1 for row in rows):
            return None
        color, z = (row[0] for row in rows)
        local = self.node.get_name(), self.node.get_namespace()
        if any((p.node_name, p.node_namespace) != local for p in (color, z)):
            return None
        ids = (bytes(color.endpoint_gid), bytes(z.endpoint_gid))
        if not all(ids):
            return None
        if objects is None:
            return ids
        if objects != rgb + '/objects':
            return None
        publishers = self.node.get_publishers_info_by_topic(objects)
        if len(publishers) != 1:
            return None
        vop = publishers[0]
        subs = [s for s in self.node.get_subscriptions_info_by_topic(rgb)
                if (s.node_name, s.node_namespace) == (vop.node_name, vop.node_namespace)]
        if len(subs) != 1 or not vop.node_name.startswith('vop_'):
            return None
        ids += (bytes(vop.endpoint_gid), bytes(subs[0].endpoint_gid))
        return ids if all(ids) else None

    def subscribe_image(self, topic, callback):
        if topic not in self.image_topics:
            raise ValueError('Enable the corresponding local camera card first')
        return self._subscribe(self.image_type, topic, callback)

    def subscribe_json(self, topic, callback):
        return self._subscribe(self.message_type, topic, lambda message: callback(message.data))

    def _subscribe(self, message_type, topic, callback):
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
        return self.node.create_subscription(message_type, topic, callback, qos)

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
