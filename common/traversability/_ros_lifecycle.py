"""ROS resources and capture-time transform lookup for the terrain card."""

import math

from .geometry import OPTICAL_TO_CAMERA_LINK


def _transform(value):
    q = value.rotation
    magnitude = math.hypot(q.x, q.y, q.z, q.w)
    if not math.isfinite(magnitude) or magnitude < 1e-6:
        raise ValueError("invalid transform quaternion")
    x, y, z, w = (item / magnitude for item in (q.x, q.y, q.z, q.w))
    rotation = (
        (1 - 2 * (y*y + z*z), 2 * (x*y - z*w), 2 * (x*z + y*w)),
        (2 * (x*y + z*w), 1 - 2 * (x*x + z*z), 2 * (y*z - x*w)),
        (2 * (x*z - y*w), 2 * (y*z + x*w), 1 - 2 * (x*x + y*y)),
    )
    translation = value.translation
    return rotation, (translation.x, translation.y, translation.z)


class CaptureReference:
    """Use a configured gravity-aligned TF frame. Never substitute latest TF."""

    def __init__(self, node, gravity_frame):
        from tf2_ros import Buffer, TransformListener

        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, node, spin_thread=False)
        self.gravity_frame = gravity_frame

    def __call__(self, optical, stamp):
        from rclpy.time import Time
        from tf2_ros import TransformException

        fallback = "camera_link", None, None
        if not optical or (stamp.sec == 0 and stamp.nanosec == 0):
            return fallback
        time = Time.from_msg(stamp)

        def lookup(target, source):
            try:
                return _transform(self.buffer.lookup_transform(target, source, time).transform)
            except (TransformException, ValueError):
                return None

        base = lookup("base_link", optical)
        if base is not None:
            if self.gravity_frame == "base_link":
                return "base_link", base, (0.0, 0.0, 1.0)
            gravity = lookup("base_link", self.gravity_frame) if self.gravity_frame else None
            if gravity is not None:
                return "base_link", base, tuple(row[2] for row in gravity[0])
            return "base_link", base, None
        gravity = lookup(optical, self.gravity_frame) if self.gravity_frame else None
        if gravity is not None:
            x, y, z = (row[2] for row in gravity[0])
            return "camera_link", (OPTICAL_TO_CAMERA_LINK, (0.0, 0.0, 0.0)), (z, -x, -y)
        return fallback


class RosIO:
    def __init__(self, plugin, reference_factory, token):
        from rclpy.node import Node
        from rclpy.qos import QoSProfile, ReliabilityPolicy
        from sensor_msgs.msg import CameraInfo, CompressedImage
        from std_msgs.msg import String

        self.node = Node("traversability_" + plugin.namespace.replace("/", "_"))
        try:
            qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
            self.reference = reference_factory(self.node)
            self.node.create_subscription(
                CompressedImage, plugin.depth_topic, lambda msg: plugin.receive(msg, token), qos)
            self.node.create_subscription(
                CameraInfo, plugin.info_topic, lambda msg: plugin.calibrate(msg, token), qos)
            self.publisher = self.node.create_publisher(String, plugin.result_topic, 10)
            self.string = String
        except Exception:
            self.node.destroy_node()
            raise

    def publish(self, encoded):
        msg = self.string()
        msg.data = encoded
        self.publisher.publish(msg)
