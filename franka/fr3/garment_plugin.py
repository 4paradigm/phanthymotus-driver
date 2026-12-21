"""FR3 garment processor. No motion commands or direct camera access."""
import hashlib
import json
import re
import threading
import time
from pathlib import Path


MODEL_SHA256 = "c319c15e86443ea61f70b40620909d737c47ff2a39381536503ac5c54772f8ac"


def load_detector(weights):
    """Validate operator-provided weights before loading a PyTorch checkpoint."""
    if not weights or not Path(weights).is_file():
        raise ValueError("Missing garment weights. Check the read-only /opt/models mount")
    digest = hashlib.sha256()
    with Path(weights).open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    if digest.hexdigest() != MODEL_SHA256:
        raise ValueError("Garment weights SHA256 mismatch. Check the mounted model")
    from franka.fr3.garment_detection import GarmentDetector
    return GarmentDetector(weights)


class GarmentPlugin:
    PREFIX = "garment_detection"

    def __init__(self, ros2, namespace="franka", weights=None, detector=None):
        self.ros2 = ros2
        self.prefix = "/" + namespace.strip("/") + "/"
        self.output = self.prefix + self.PREFIX + "/result"
        self.weights = weights
        self.detector = detector
        self.lock = threading.RLock()
        self.topic = None
        self.worker = None
        self.quit = threading.Event()
        self.latest = None
        self.error = None

    def get_tools(self):
        source = {"format": "image/jpeg", "desc": "FR3 ext_camera RGB"}
        if self.topic:
            source["topic"] = self.topic
        return [{
            "name": self.PREFIX, "type": "processor",
            "description": "Detect a flat T-shirt. Review 2D pixel candidates only.",
            "inputSchema": {"type": "object", "properties": {
                "action": {"type": "string", "enum": ["start", "info", "stop"]},
                "input_topics": {"type": "array", "items": {"type": "string"}},
            }},
            "topic_in": [source],
            "topic_out": [{"topic": self.output, "format": "data/json",
                           "desc": "Image coordinates, origin top left. No robot poses."}],
        }]

    def start(self):
        # Driver startup must not load the model or subscribe before wiring.
        pass

    def stop(self):
        with self.lock:
            self.quit.set()
            if self.worker:
                self.worker.join(timeout=10)
                if self.worker.is_alive():
                    raise RuntimeError("Garment worker is still stopping")
            self.worker = self.topic = self.latest = self.error = None

    def dispatch(self, action, args):
        with self.lock:
            if action == "stop":
                self.stop()
            elif action == "start":
                topics = args.get("input_topics")
                pattern = re.escape(self.prefix) + r"ext_camera/[A-Za-z0-9_]+/rgb"
                if not (isinstance(topics, list) and len(topics) == 1
                        and isinstance(topics[0], str) and re.fullmatch(pattern, topics[0])):
                    raise ValueError("Connect one ext_camera RGB topic")
                if self.worker and self.worker.is_alive():
                    if self.topic != topics[0] or self.quit.is_set():
                        raise RuntimeError("Stop the current subscription first")
                else:
                    if self.detector is None:
                        self.detector = load_detector(self.weights)
                    self.topic = topics[0]
                    self.error = self.latest = None
                    self.quit.clear()
                    self.worker = threading.Thread(target=self._run, daemon=True)
                    self.worker.start()
            elif action != "info":
                raise ValueError("Unknown garment action")
            tool = self.get_tools()[0]
            state = "error" if self.error else "stopped"
            latest = self.latest
            result = None
            if self.worker and self.worker.is_alive() and not self.error:
                state = "waiting_for_frame"
                if latest and time.monotonic() - latest[0] < 3:
                    state, result = "running", latest[1]
            return dict(state=state, error=self.error, result=result,
                        topic_in=tool["topic_in"], topic_out=tool["topic_out"])

    def analyze(self, jpeg, stamp):
        import cv2
        import numpy as np
        if not 0 < len(jpeg) <= 5 * 1024 * 1024:
            raise ValueError("Invalid frame size")
        image = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)
        if image is None:
            raise ValueError("Invalid camera frame")
        data = self.detector.detect(image)
        return {key: data[key] for key in ("status", "image_size", "candidates_px",
                "references_px", "collar_px")} | {
            "source": self.topic, "stamp_ns": stamp,
            "objects": [{k: obj[k] for k in ("category", "confidence", "bbox_xyxy")}
                        for obj in data["objects"]]}

    def _run(self):
        node = executor = None
        try:
            from collections import deque
            from rclpy.node import Node
            from rclpy.executors import SingleThreadedExecutor
            from rclpy.qos import QoSProfile, ReliabilityPolicy
            from sensor_msgs.msg import CompressedImage
            from std_msgs.msg import String
            node = Node("fr3_garment_detection", context=self.ros2.ctx_core)
            executor = SingleThreadedExecutor(context=self.ros2.ctx_core)
            frames = deque(maxlen=1)
            qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
            node.create_subscription(CompressedImage, self.topic, frames.append, qos)
            pub = node.create_publisher(String, self.output, 1)
            executor.add_node(node)
            while not self.quit.is_set():
                executor.spin_once(timeout_sec=.1)
                if not frames:
                    continue
                msg = frames.pop()
                received = time.monotonic()
                stamp = msg.header.stamp
                try:
                    result = self.analyze(msg.data, stamp.sec*10**9 + stamp.nanosec)
                except ValueError as exc:
                    result = {"status": "invalid_frame", "error": str(exc)}
                if not self.quit.is_set() and time.monotonic()-received < 3:
                    pub.publish(String(data=json.dumps(result, allow_nan=False)))
                    self.latest = (received, result)
        except Exception as exc:
            self.error = str(exc) or type(exc).__name__
        finally:
            if executor is not None:
                executor.shutdown()
            if node is not None:
                node.destroy_node()
