"""Loopback MCP bundle publishing Gemini camera depth streams."""

from array import array
import socket
import threading
import time
from pathlib import Path

from common.camera_info import build as camera_info
from common.vendor_runtime import action_schema, tool

from .depth_socket import SOCKET_TIMEOUT, read_depth_frame
from .orbbec import DEPTH_FORMAT, DEPTH_FPS, HEIGHT, WIDTH


DEPTH_HINT = "image/depth-zlib"
DEPTH_MAX_FRAME_AGE = .2
DEPTH_SOCKET_DIR = Path("/run/helios-depth")


class _DepthStream:
    """One capture worker and its latest sample."""

    def __init__(self, node, topic, frame_id, depth_socket, camera_id):
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import CompressedImage

        self.depth_socket = Path(depth_socket)
        self.node, self.frame_id = node, frame_id
        self.topic = {"topic": topic, "format": DEPTH_HINT}
        self.camera_id = camera_id
        self.message_type = CompressedImage
        self.publisher = node.create_publisher(CompressedImage, topic, qos_profile_sensor_data)
        self.lock = threading.RLock()
        self.thread = None
        self.stop_capture = threading.Event()
        self.received = self.device_stamp = self.intrinsics = None
        self.error = None
        self.count = 0
        self.link = None

    def payload(self, active):
        with self.lock:
            age = None if not active or self.received is None else time.monotonic() - self.received
            if not self.depth_socket.is_socket():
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
                    "width": WIDTH, "height": HEIGHT, "fps": DEPTH_FPS, "unit": "mm"}

    def start(self):
        if not self.depth_socket.is_socket():
            raise ValueError(
                f"host depth socket is missing ({self.depth_socket.name}); "
                "run the one-time setup in Helios DEPTH_INTERFACE.md"
            )
        with self.lock:
            previous = self.thread if self.stop_capture.is_set() else None
        if previous is not None:
            previous.join(timeout=3)
        with self.lock:
            if self.thread is not None and self.thread.is_alive():
                if self.stop_capture.is_set():
                    raise RuntimeError("camera is still stopping")
                return
            self.stop_capture = threading.Event()
            self.received = self.device_stamp = self.intrinsics = self.error = None
            self.count = 0
            self.thread = threading.Thread(target=self.run, name=self.frame_id, daemon=True)
            self.thread.start()

    def stop(self):
        with self.lock:
            self.stop_capture.set()
            self.received = self.device_stamp = self.error = None
            link = self.link
        if link is not None:
            try:
                link.shutdown(socket.SHUT_RDWR)  # Wakes a blocked read at once.
            except OSError:
                pass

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

    def run_capture(self):
        # The host process owns the camera; reading its socket needs no process here.
        with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as link:
            with self.lock:
                if self.stop_capture.is_set():
                    return
                self.link = link
            try:
                link.settimeout(SOCKET_TIMEOUT)
                link.connect(str(self.depth_socket))
                while not self.stop_capture.is_set():
                    self.publish_frame(*read_depth_frame(link)[1:])
            finally:
                with self.lock:
                    self.link = None

    def run(self):
        while not self.stop_capture.is_set():
            try:
                self.run_capture()
            except (OSError, RuntimeError, ValueError) as exc:
                # OSError includes capture timeouts, so a stalled camera also retries.
                with self.lock:
                    if self.stop_capture.is_set():
                        return
                    self.error = str(exc)[:300]
                    self.received = self.device_stamp = None
                self.stop_capture.wait(3)

    def snapshot(self, active):
        with self.lock:
            return self.payload(active), camera_info(
                topic=self.topic["topic"], id=self.camera_id,
                format=DEPTH_HINT, width=WIDTH, height=HEIGHT,
                K=self.intrinsics, source="derived-from-K" if self.intrinsics else "unknown",
                pipeline=("native", "mm", "zlib"))


class DepthSensorCard:
    PREFIX = "camera_depth"
    HEAD_TOPIC_PATH = "camera/depth/visual_depth"
    CHEST_TOPIC_PATH = "camera/chest/depth/visual_depth"
    DESCRIPTION = (
        "Helios native depth camera. Each instance selects the head or chest camera. "
        f"Captures on demand at {WIDTH}x{HEIGHT}, {DEPTH_FPS} fps and publishes zlib-compressed "
        "millimetre depth; 0 means no valid measurement."
    )

    def __init__(self, head, chest):
        self.streams = {"head": head, "chest": chest}
        self.positions = {}
        self.active_positions = {}
        self.lifecycle_lock = threading.Lock()

    def get_tool(self):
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
            **tool(self.PREFIX, "sensor", self.DESCRIPTION, schema, topic_out=[{"format": DEPTH_HINT}]),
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
        instance_id = args.get("instance_id") or ""
        if not isinstance(instance_id, str):
            raise ValueError("invalid instance_id")
        with self.lifecycle_lock:
            if action == "info" and not instance_id:
                # Older Core releases discover topics only through this probe.
                # The instance tool schema still exposes just one output port.
                return {"topic_out": [s.topic for s in self.streams.values()]}
            # Start and stop without an instance target the legacy head source.
            position = self.positions.get(instance_id, None if instance_id else "head")
            if action == "stop":
                previous = self.active_positions.pop(instance_id, None)
                if previous is not None:
                    self.streams[previous].stop()
                return {"state": "idle"}
            if action == "config":
                if not instance_id:
                    raise ValueError("instance_id is required to select a camera")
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
            return {**result, "position": position, "camera_info": [geometry]}


def create_depth_card(node, namespace):
    return DepthSensorCard(
        _DepthStream(
            node, f"/{namespace}/{DepthSensorCard.HEAD_TOPIC_PATH}",
            "helios_gemini_depth_optical_frame",
            DEPTH_SOCKET_DIR / "head.sock", "rokae/helios-2.1/gemini335lg-depth",
        ),
        _DepthStream(
            node, f"/{namespace}/{DepthSensorCard.CHEST_TOPIC_PATH}",
            "helios_gemini_chest_depth_optical_frame",
            DEPTH_SOCKET_DIR / "chest.sock", "rokae/helios-2.1/gemini335lg-chest-depth",
        ),
    )
