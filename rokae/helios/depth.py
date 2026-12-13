"""Loopback MCP bundle publishing Gemini camera depth streams."""

from array import array
import re
import threading
import time

from common.camera_info import build as camera_info
from common.vendor_runtime import action_schema, tool

from .orbbec import DEPTH_FORMAT, DEPTH_FPS, HEIGHT, WIDTH, capture


DEPTH_HINT = "image/depth-zlib"
DEPTH_MAX_FRAME_AGE = .2


class _DepthStream:
    """One capture worker and its latest sample."""

    def __init__(self, ros2, topic, frame_id, uid, camera_id, publish_fps):
        self.uid = uid
        self.ros2, self.frame_id = ros2, frame_id
        self.topic = {"topic": topic, "format": DEPTH_HINT}
        self.camera_id = camera_id
        self.publish_fps = publish_fps
        self.node = self.publisher = self.message_type = None
        self.lock = threading.RLock()
        self.thread = None
        self.stop_capture = threading.Event()
        self.received = self.device_stamp = self.intrinsics = None
        self.error = None
        self.count = 0

    def payload(self, active):
        with self.lock:
            age = None if not active or self.received is None else time.monotonic() - self.received
            if not self.uid:
                state = "unconfigured"
            elif not active or self.thread is None or self.stop_capture.is_set():
                state = "idle"
            elif self.error:
                state = "reconnecting"
            elif age is None:
                state = "waiting"
            else:
                state = "online" if age < 1 else "stale"
            return {"state": state, "available": state == "online",
                    "frame_id": self.frame_id, "frame_count": self.count if active else 0,
                    "age_ms": None if age is None else round(age * 1000),
                    "device_stamp_us": self.device_stamp if state == "online" else None,
                    "timestamp_ms": int(time.time() * 1000),
                    "error": self.error if active else None, "topic_out": [self.topic],
                    "width": WIDTH, "height": HEIGHT, "fps": self.publish_fps, "unit": "mm"}

    def start(self):
        if not self.uid:
            raise ValueError("configure distinct head and chest GMSL2 links in depth_cameras")
        with self.lock:
            previous = self.thread if self.stop_capture.is_set() else None
        if previous is not None:
            previous.join(timeout=3)
        with self.lock:
            if self.thread is not None and self.thread.is_alive():
                if self.stop_capture.is_set():
                    raise RuntimeError("camera is still stopping")
                return
            self._create_endpoint()
            self.stop_capture = threading.Event()
            self.received = self.device_stamp = self.intrinsics = self.error = None
            self.count = 0
            self.thread = threading.Thread(target=self.run, name=self.frame_id, daemon=True)
            try:
                self.thread.start()
            except RuntimeError:
                self.thread = None
                self._release_endpoint()
                raise

    def _create_endpoint(self):
        from rclpy.node import Node
        from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
        from sensor_msgs.msg import CompressedImage

        name = f"helios_depth_{self.uid.replace('-', '_')}"
        node = Node(name, context=self.ros2.ctx_core, start_parameter_services=False)
        try:
            qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                             history=HistoryPolicy.KEEP_LAST, depth=1,
                             durability=DurabilityPolicy.VOLATILE)
            publisher = node.create_publisher(CompressedImage, self.topic["topic"], qos)
            self.ros2.executor_core.add_node(node)
        except Exception:
            node.destroy_node()
            raise
        self.node, self.publisher, self.message_type = node, publisher, CompressedImage

    def _release_endpoint(self):
        node = self.node
        self.node = self.publisher = self.message_type = None
        self.ros2.executor_core.remove_node(node)
        node.destroy_node()

    def stop(self):
        with self.lock:
            self.stop_capture.set()
            self.received = self.device_stamp = self.error = None

    def join(self):
        if self.thread:
            self.thread.join(timeout=5)

    def publish_frame(self, received, stamp, data, geometry):
        with self.lock:
            if self.stop_capture.is_set() or time.monotonic() - received >= DEPTH_MAX_FRAME_AGE:
                return
            self.received, self.device_stamp = received, stamp
            self.count += 1
            self.error = None
            self.intrinsics = geometry
            msg = self.message_type()
            msg.header.frame_id = self.frame_id
            msg.header.stamp = self.node.get_clock().now().to_msg()
            msg.format = DEPTH_FORMAT
            msg.data = array("B", data)
            self.publisher.publish(msg)

    def run(self):
        try:
            self._capture_loop()
        finally:
            with self.lock:
                self._release_endpoint()

    def _capture_loop(self):
        while not self.stop_capture.is_set():
            try:
                capture(self.uid, self.stop_capture, self.publish_frame, self.publish_fps)
            except (OSError, RuntimeError, ValueError) as exc:
                # OSError includes capture timeouts, so a stalled camera also retries.
                with self.lock:
                    if self.stop_capture.is_set():
                        return
                    self.error = " ".join(str(exc).split())[:300]
                    self.received = self.device_stamp = None
                self.stop_capture.wait(3)

    def snapshot(self, active):
        with self.lock:
            return self.payload(active), self.geometry()

    def geometry(self):
        with self.lock:
            return camera_info(
                topic=self.topic["topic"], id=self.camera_id,
                format=DEPTH_HINT, width=WIDTH, height=HEIGHT,
                K=self.intrinsics, source="derived-from-K" if self.intrinsics else "unknown",
                pipeline=("native", "mm", "zlib"))


class DepthSensorCard:
    PREFIX = "camera_depth"
    HEAD_TOPIC_PATH = "camera/depth/visual_depth"
    CHEST_TOPIC_PATH = "camera/chest/depth/visual_depth"

    def __init__(self, head, chest):
        self.streams = {"head": head, "chest": chest}
        self.positions = {}
        self.active_positions = {}
        self.lifecycle_lock = threading.Lock()

    def get_tool(self):
        description = (
            "Helios native depth camera. Each instance selects the head or chest camera. "
            f"Captures on demand at {WIDTH}x{HEIGHT} and publishes zlib-compressed millimetre depth "
            f"at a target of {self.streams['head'].publish_fps} fps. Zero means no valid measurement."
        )
        position_schema = {
            "type": "string",
            "title": "Camera",
            "oneOf": [{"const": "head", "title": "Head"},
                      {"const": "chest", "title": "Chest"}],
        }
        schema = action_schema({
            "config": (["position"], "Save the depth camera position"),
            "start": ([], "Start the configured depth camera"),
            "stop": ([], "Stop this card's depth capture"),
            "info": ([], "Depth stream status and camera intrinsics"),
        }, {"position": position_schema})
        return {
            **tool(self.PREFIX, "sensor", description, schema, topic_out=[{"format": DEPTH_HINT}]),
            "multiInstance": True,
            "configSchema": {
                "type": "object",
                "properties": {"position": {**position_schema, "scope": "instance"}},
                "required": ["position"],
            },
        }

    def start(self):
        # Driver startup only registers the card. An instance opens its source.
        pass

    def stop(self):
        with self.lifecycle_lock:
            self.active_positions.clear()
            for stream in self.streams.values():
                stream.stop()

    def join(self):
        for stream in self.streams.values():
            stream.join()

    def dispatch(self, action, args):
        instance_id = args.get("instance_id", "")
        if not isinstance(instance_id, str) or len(instance_id) > 128:
            raise ValueError("instance_id must be a string of at most 128 characters")
        if action in ("config", "start", "stop") and not instance_id:
            raise ValueError("instance_id is required")
        with self.lifecycle_lock:
            if action == "info" and not instance_id:
                # Core can discover the two fixed topics before any card is started.
                return {"topic_out": [s.topic for s in self.streams.values()],
                        "camera_info": [s.geometry() for s in self.streams.values()]}
            position = self.positions.get(instance_id)
            if action == "stop":
                previous = self.active_positions.pop(instance_id, None)
                if previous is not None:
                    self.streams[previous].stop()
                return {"state": "idle"}
            if action == "config":
                position = args.get("position")
                if not isinstance(position, str) or position not in self.streams:
                    raise ValueError("position must be head or chest")
                self.positions[instance_id] = position
                return {"state": "configured", "position": position,
                        "topic_out": [self.streams[position].topic]}
            elif action in ("info", "read", self.PREFIX):
                position = self.active_positions.get(instance_id, position)
            elif action != "start":
                return None

            if position is None:
                if action == "start":
                    raise ValueError("select a camera in the instance settings first")
                return {"state": "unconfigured", "available": False, "topic_out": []}

            stream = self.streams[position]
            if action == "start":
                previous = self.active_positions.get(instance_id)
                if previous != position and position in self.active_positions.values():
                    raise ValueError(f"{position} camera is already in use by another instance")
                stream.start()
                self.active_positions[instance_id] = position
                if previous is not None and previous != position:
                    self.streams[previous].stop()
            result, geometry = stream.snapshot(self.active_positions.get(instance_id) == position)
            if action == "start":
                result["state"] = "running"
            return {**result, "position": position, "camera_info": [geometry]}


def create_depth_card(config, ros2, namespace):
    fps = config.get("depth_publish_fps")
    if type(fps) is not int or not 1 <= fps <= DEPTH_FPS:
        raise ValueError(f"depth_publish_fps must be an integer from 1 to {DEPTH_FPS}")
    cameras = config.get("depth_cameras")
    head, chest = (cameras.get(side) if isinstance(cameras, dict) else None
                   for side in ("head", "chest"))
    if head == chest or not all(isinstance(uid, str) and re.fullmatch(r"gmsl2-[0-9]+", uid)
                                for uid in (head, chest)):
        head = chest = ""
    return DepthSensorCard(
        _DepthStream(
            ros2, f"/{namespace}/{DepthSensorCard.HEAD_TOPIC_PATH}",
            "helios_gemini_depth_optical_frame",
            head, "rokae/helios-2.1/gemini335lg-depth", fps,
        ),
        _DepthStream(
            ros2, f"/{namespace}/{DepthSensorCard.CHEST_TOPIC_PATH}",
            "helios_gemini_chest_depth_optical_frame",
            chest, "rokae/helios-2.1/gemini335lg-chest-depth", fps,
        ),
    )
