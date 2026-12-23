"""Latest RGB frames and timestamped PiPER skeleton feedback on the Core domain."""

import json
from collections import deque
from contextlib import ExitStack
from threading import Lock

import cv2
import numpy as np

from agilex.piper_shared.monitor import JOINT_NAMES, MAX_FEEDBACK_AGE

from .geometry import ARMS, BOARD_URL, VIEWS


class Streams:
    def __init__(self, topics):
        self.topics = topics
        names = [*VIEWS, "left_joints", "right_joints"]
        if set(topics) != set(names) or len(set(topics.values())) != len(names):
            raise ValueError("Expected three distinct PiPER camera and two distinct joint topics")
        self.lock = Lock()
        self.joints = {s: deque(maxlen=32) for s in ARMS}
        self.images = {}
        self.board_jpeg = None

    def show_board(self):
        qr = cv2.QRCodeEncoder_create().encode(BOARD_URL)
        qr = cv2.copyMakeBorder(qr, 4, 4, 4, 4, cv2.BORDER_CONSTANT, value=255)
        pixels = cv2.resize(qr, None, fx=12, fy=12, interpolation=cv2.INTER_NEAREST)
        ok, data = cv2.imencode(".jpg", pixels, [cv2.IMWRITE_JPEG_QUALITY, 98])
        if not ok:
            raise ValueError("Could not encode the calibration board QR code.")
        self.board_jpeg = data.tobytes()

    def subscribe(self, ros, namespace, outputs, board_topic, frame, collect, detail):
        from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
        from rclpy.node import Node
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import CompressedImage
        from std_msgs.msg import String

        with ExitStack() as stack:
            node = Node(f"{namespace}_world", context=ros.ctx_core)
            stack.callback(node.destroy_node)
            for side in ARMS:
                node.create_subscription(
                    String,
                    self.topics[side + "_joints"],
                    lambda m, s=side: self.receive(s, m.data),
                    qos_profile_sensor_data,
                )
            for view in VIEWS:
                node.create_subscription(
                    CompressedImage,
                    self.topics[view],
                    lambda m, v=view: self.image(v, m),
                    qos_profile_sensor_data,
                )
            publishers = [
                node.create_publisher(String, out["topic"], qos_profile_sensor_data) for out in outputs
            ]
            board = node.create_publisher(CompressedImage, board_topic, qos_profile_sensor_data)

            def publish_board():
                jpeg = detail()
                if jpeg is None:
                    return
                msg = CompressedImage()
                msg.header.stamp = node.get_clock().now().to_msg()
                msg.format = "jpeg"
                msg.data = jpeg
                board.publish(msg)

            def publish():
                for pub, data in zip(publishers, frame()):
                    if data is not None:
                        pub.publish(String(data=json.dumps(data, ensure_ascii=False, allow_nan=False)))

            node.create_timer(0.1, publish, callback_group=MutuallyExclusiveCallbackGroup())
            node.create_timer(0.25, publish_board, callback_group=MutuallyExclusiveCallbackGroup())
            node.create_timer(0.4, collect, callback_group=MutuallyExclusiveCallbackGroup())
            ros.executor_core.add_node(node)
            stack.callback(ros.executor_core.remove_node, node)
            return stack.pop_all()

    def receive(self, side, data):
        try:
            msg = json.loads(data)
            if msg["position_unit"] != "rad":
                return
            stamp = int(msg["timestamp_ms"]) / 1000
            values = {j["name"]: j["q"] for j in msg["joints"]}
            q = np.array([values[k] for k in JOINT_NAMES], dtype=float)
            if q.shape != (6,) or not np.isfinite(q).all():
                return
        except (ValueError, KeyError, TypeError, OverflowError):
            return
        with self.lock:
            buf = self.joints[side]
            if not buf or stamp > buf[-1][0]:
                buf.append((stamp, q))

    def image(self, view, msg):
        stamp = msg.header.stamp
        with self.lock:
            self.images[view] = (stamp.sec + stamp.nanosec / 1e9, bytes(msg.data))

    def snapshot(self, now):
        with self.lock:
            return (
                {s: [(t, q) for t, q in buf if 0 <= now - t <= 1.2] for s, buf in self.joints.items()},
                {v: (t, jpg) for v, (t, jpg) in self.images.items() if 0 <= now - t <= MAX_FEEDBACK_AGE},
            )


def stationary(history, stamp):
    window = [(t, q) for t, q in history if stamp - 0.55 <= t <= stamp + 0.15]
    if len(window) < 4 or stamp - window[0][0] < 0.35 or abs(window[-1][0] - stamp) > 0.15:
        raise ValueError("Insufficient joint feedback near the wrist image timestamp.")
    times, angles = zip(*window)
    if max(np.diff(times)) > 0.22 or np.max(np.ptp(angles, axis=0)) > np.deg2rad(0.25):
        raise ValueError("Joint feedback has gaps or the arm has not settled.")
    return np.mean(angles, axis=0)


def decode(jpg):
    if not jpg:
        raise ValueError("没有图像数据")
    gray = cv2.imdecode(np.frombuffer(jpg, np.uint8), cv2.IMREAD_GRAYSCALE)
    if gray is None:
        raise ValueError("相机 JPEG 无法解码")
    return gray
