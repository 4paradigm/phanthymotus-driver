"""Process-isolated, per-card Agent Core publishers for Panther."""

from __future__ import annotations

import json
import multiprocessing as mp
import os
import queue
import struct
import sys
import threading
from array import array


TOPIC_SUFFIXES = {
    "joints": ("joints", "sensor/skeleton"),
    "robot_state": ("robot_state", "data/json"),
    "battery": ("battery", "data/json"),
    "imu": ("imu", "data/json"),
    "camera_imu": ("camera/rgbd/imu", "sensor/imu"),
    "body_mount": ("camera/body_mount", "state/extrinsic"),
    "odom": ("state/odom", "state/odom"),
    # Keep the binary type off the legacy laser_scan JSON topic.
    "laser_scan": ("laser_scan/points", "sensor/pointcloud"),
    "camera_color": ("camera/rgb", "image/jpeg"),
    "camera_depth": ("camera/depth", "image/depth-zlib"),
    "camera_left": ("camera/left", "image/jpeg"),
    "camera_right": ("camera/right", "image/jpeg"),
}
XYZ_POINT_STEP = 12  # Three little-endian float32 coordinates.


def output_topics(namespace: str) -> dict[str, dict[str, str]]:
    prefix = f"/{namespace}/panther"
    return {
        name: {"topic": f"{prefix}/{suffix}", "format": data_format}
        for name, (suffix, data_format) in TOPIC_SUFFIXES.items()
    }


def encode_bridge_payload(card: str, payload) -> dict:
    """Encode one card payload using the same contract as its ROS publisher."""
    if card not in TOPIC_SUFFIXES:
        raise ValueError(f"unknown bridge card: {card}")
    data_format = TOPIC_SUFFIXES[card][1]
    if data_format == "sensor/pointcloud":
        if not isinstance(payload, bytes) or len(payload) % XYZ_POINT_STEP:
            raise ValueError(f"{card} requires packed XYZ float32 points")
        return {"kind": "pointcloud", "data": (
            struct.pack("<II", XYZ_POINT_STEP, len(payload) // XYZ_POINT_STEP) + payload
        )}
    if data_format.startswith("image/"):
        if not isinstance(payload, dict):
            raise ValueError(f"{card} image payload must be an object")
        raw = payload.get("data", b"")
        if not isinstance(raw, (bytes, bytearray, memoryview)):
            raise ValueError(f"{card} image data must be bytes")
        data = bytes(raw)
        message_format = str(payload.get("message_format", ""))
        if data_format == "image/jpeg":
            if message_format.lower() not in ("jpeg", "jpg"):
                raise ValueError(f"{card} must publish jpeg message_format")
            if not data.startswith(b"\xff\xd8"):
                raise ValueError(f"{card} payload is not JPEG data")
        return {
            "kind": "compressed_image",
            "message_format": message_format,
            "data": data,
            "frame_id": str(payload.get("frame_id", "")),
            "stamp": payload.get("stamp") or {},
        }
    return {
        "kind": "string",
        "data": json.dumps(payload, ensure_ascii=False, allow_nan=False),
    }


def _put_latest(messages, item) -> bool:
    try:
        messages.put_nowait(item)
        return True
    except queue.Full:
        pass
    try:
        messages.get_nowait()
    except queue.Empty:
        pass
    try:
        messages.put_nowait(item)
        return True
    except queue.Full:
        return False


class BridgeWorker:
    """Keep high-rate cards isolated so one stream cannot delay another."""

    def __init__(self, namespace: str):
        self._ctx = mp.get_context("spawn")
        self._namespace = namespace
        self._profile = "/opt/phanthy-motus/dds-local.xml"
        self._domain = int(os.environ.get("AGENT_CORE_ROS_DOMAIN_ID", "42"))
        self._lanes = {}
        self._lock = threading.RLock()
        self._started = False

    def start(self) -> None:
        if not os.path.isfile(self._profile):
            raise RuntimeError(f"required Agent Core DDS profile is missing: {self._profile}")
        self._started = True
        print("[bridge] Panther per-card bridge armed", flush=True)

    def _spawn(self, card: str):
        messages = self._ctx.Queue(maxsize=1)
        process = self._ctx.Process(
            target=_run_lane,
            args=(messages, self._profile, self._domain, self._namespace, card),
            name=f"panther_core_{card}",
            daemon=True,
        )
        process.start()
        previous = self._lanes.get(card)
        state = {
            "queue": messages, "process": process,
            "published": previous["published"] if previous else 0,
            "dropped": previous["dropped"] if previous else 0,
            "errors": previous["errors"] if previous else 0,
            "restarts": (previous["restarts"] + 1) if previous else 0,
            "last_error": previous["last_error"] if previous else None,
        }
        self._lanes[card] = state
        print(f"[bridge] started lane={card} pid={process.pid}", flush=True)
        return state

    def publish(self, card: str, payload) -> None:
        if card not in TOPIC_SUFFIXES:
            return
        with self._lock:
            if not self._started:
                return
            state = self._lanes.get(card)
            if state is None or not state["process"].is_alive():
                state = self._spawn(card)
            try:
                if _put_latest(state["queue"], payload):
                    state["published"] += 1
                else:
                    state["dropped"] += 1
            except Exception as exc:
                state["errors"] += 1
                state["last_error"] = f"{type(exc).__name__}: {exc}"
                if state["errors"] == 1 or state["errors"] % 100 == 0:
                    print(f"[bridge] enqueue failed lane={card}: {exc}", flush=True)

    def stats(self) -> dict:
        with self._lock:
            return {
                card: {
                    "alive": state["process"].is_alive(),
                    "published": state["published"], "dropped": state["dropped"],
                    "errors": state["errors"], "restarts": state["restarts"],
                    "last_error": state["last_error"],
                }
                for card, state in self._lanes.items()
            }

    def stop(self) -> None:
        with self._lock:
            self._started = False
            states = list(self._lanes.values())
        for state in states:
            _put_latest(state["queue"], None)
        for state in states:
            process = state["process"]
            process.join(timeout=3)
            if process.is_alive():
                process.terminate()
                process.join(timeout=2)
        print("[bridge] Panther per-card bridge stopped", flush=True)


def _run_lane(messages, profile: str, domain: int, namespace: str, card: str) -> None:
    try:
        from common import logsafe
        logsafe.install(check_fd=False)
    except ImportError as exc:
        sys.stderr.write(f"[bridge] logsafe unavailable ({exc})\n")

    os.environ["ROS_DOMAIN_ID"] = str(domain)
    os.environ["RMW_IMPLEMENTATION"] = "rmw_fastrtps_cpp"
    os.environ["FASTRTPS_DEFAULT_PROFILES_FILE"] = profile

    import rclpy
    from rclpy.node import Node
    from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import CompressedImage
    from std_msgs.msg import String

    rclpy.init(domain_id=domain)
    node = Node(f"panther_core_{card}", enable_rosout=False, start_parameter_services=False)
    qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                     history=HistoryPolicy.KEEP_LAST, depth=4 if card == "body_mount" else 1)
    spec = output_topics(namespace)[card]
    if spec["format"] == "sensor/pointcloud":
        from std_msgs.msg import UInt8MultiArray
        message_type = UInt8MultiArray
    elif spec["format"].startswith("image/"):
        message_type = CompressedImage
    else:
        message_type = String
    publisher = node.create_publisher(message_type, spec["topic"], qos)
    # Saved canvases may still subscribe to the original binary topic.
    legacy = None
    if card == "laser_scan":
        legacy = node.create_publisher(message_type, f"/{namespace}/panther/laser_scan/pointcloud", qos)
    print(f"[bridge] ready lane={card} domain={domain} topic={spec['topic']}", flush=True)
    try:
        while True:
            payload = messages.get()
            if payload is None:
                break
            if card == "body_mount" and isinstance(payload, list):
                for sample in payload:
                    message = String()
                    message.data = encode_bridge_payload(card, sample)["data"]
                    publisher.publish(message)
                continue
            wire = encode_bridge_payload(card, payload)
            if wire["kind"] == "pointcloud":
                message = message_type()
                message.data = array("B", wire["data"])
            elif wire["kind"] == "compressed_image":
                message = CompressedImage()
                message.format = wire["message_format"]
                message.data = wire["data"]
                message.header.frame_id = wire["frame_id"]
                stamp = wire["stamp"]
                message.header.stamp.sec = int(stamp.get("sec", 0))
                message.header.stamp.nanosec = int(stamp.get("nanosec", 0))
            else:
                message = String()
                message.data = wire["data"]
            publisher.publish(message)
            if legacy is not None:
                legacy.publish(message)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

