"""Optional ROS depth image bridge for the 640x480 canvas format."""

from array import array
import time
import zlib

from common.vendor_runtime import tool


def depth_packet(image):
    if (image.width, image.height, image.encoding) != (640, 480, "16UC1"):
        raise ValueError("unsupported depth format")
    if not 1280 <= image.step <= 8192 or len(image.data) != image.step * 480:
        raise ValueError("invalid depth pitch or size")
    data = bytes(image.data)
    pixels = b"".join(data[row:row + 1280] for row in range(0, len(data), image.step))
    if image.is_bigendian:
        words = array("H")
        words.frombytes(pixels)
        words.byteswap()
        pixels = words.tobytes()
    return zlib.compress(pixels, level=1)


class DepthCamera:
    def __init__(self, nodes, namespace, source):
        from sensor_msgs.msg import Image, CompressedImage
        from rclpy.qos import qos_profile_sensor_data

        self.robot = nodes.robot
        self.image = Image
        self.compressed = CompressedImage
        self.qos = qos_profile_sensor_data
        self.source = source
        self.topic = f"/{namespace}/lynx_m20/depth_camera"
        self.publisher = nodes.core.create_publisher(CompressedImage, self.topic, 1)
        self.subscription = None
        self.last_frame = None
        self.invalid = False

    def get_tool(self):
        return tool("depth_camera", "sensor", "转发已核实的毫米深度图",
                    topic_out=[{"topic": self.topic, "format": "image/depth-zlib"}])

    def start(self): pass

    def stop(self):
        subscription, self.subscription = self.subscription, None
        if subscription is not None:
            self.robot.destroy_subscription(subscription)
        self.last_frame = None
        self.invalid = False

    def dispatch(self, action, args):
        if action == "start" and self.subscription is None:
            self.subscription = self.robot.create_subscription(
                self.image, self.source, self._receive, self.qos)
        elif action == "stop":
            self.stop()
        age = None if self.last_frame is None else time.monotonic() - self.last_frame
        if self.subscription is None:
            state = "idle"
        elif self.invalid:
            state = "invalid"
        elif age is None:
            state = "waiting"
        else:
            state = "received" if age <= 3 else "stale"
        return {"state": state, "sample_age_s": age, "topic_out": self.get_tool()["topic_out"]}

    def _receive(self, message):
        if self.subscription is None:
            return
        try:
            packet = depth_packet(message)
        except (ValueError, OverflowError):
            self.invalid = True
            return
        output = self.compressed()
        output.header = message.header
        output.format = "16UC1; compressedDepth zlib"
        output.data = packet
        self.publisher.publish(output)
        self.last_frame = time.monotonic()
        self.invalid = False
