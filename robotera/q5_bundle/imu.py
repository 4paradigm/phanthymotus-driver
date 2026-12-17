"""Read-only Q5 RealSense camera IMU sensor card.

Consumes `/camera/camera/accel/sample` and `/camera/camera/gyro/sample` via
`Q5SdkClient.sensor_snapshot("imu")`, keeping per-vector frame_id, timestamps,
and freshness strictly independent. RealSense D455 exposes a 6-axis IMU without
orientation, so `orientation_xyzw` and `euler_rpy_rad` are always `None`.
"""

from __future__ import annotations

import json
import math
import time

from sensor_contract import topic_out

try:
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
    from std_msgs.msg import String

    _HAS_ROS2 = True
    _QOS = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                      history=HistoryPolicy.KEEP_LAST, depth=1,
                      durability=DurabilityPolicy.VOLATILE)
except Exception:
    _HAS_ROS2 = False

CARD = "imu"
TYPE = "sensor"
TOPIC = "/{ns}/q5/imu"
FMT = "data/json"
HZ = 10.0
NODE = "q5_imu"
SOURCE_TOPICS = {
    "linear_acceleration": "/camera/camera/accel/sample",
    "angular_velocity": "/camera/camera/gyro/sample",
}
DESC = "Q5 相机 IMU：RealSense 线加速度与角速度实时数据（10 Hz，只读，无姿态输出）"


def _finite_float(value):
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return None
    result = float(value)
    return result if math.isfinite(result) else None


def _vec3(raw):
    if isinstance(raw, dict):
        axes = (_finite_float(raw.get("x")), _finite_float(raw.get("y")), _finite_float(raw.get("z")))
    elif isinstance(raw, (list, tuple)) and len(raw) == 3:
        axes = tuple(_finite_float(item) for item in raw)
    else:
        return None
    return list(axes) if all(item is not None for item in axes) else None


def _clean_frame_id(raw):
    return raw if isinstance(raw, str) and raw else None


def _normalize_stream(stream: dict | None, default_topic: str) -> tuple[dict, list[float] | None]:
    stream = stream if isinstance(stream, dict) else {}
    raw_vec = _vec3(stream.get("value"))
    available = bool(stream.get("available", False))
    fresh = bool(stream.get("fresh", False)) and available and raw_vec is not None
    stale = bool(stream.get("stale", False)) if available else False
    if available and not fresh and not stale and raw_vec is None:
        available = False
    meta = {
        "available": available,
        "fresh": fresh,
        "stale": stale,
        "age_ms": stream.get("age_ms") if available else None,
        "received_at_ms": stream.get("received_at_ms") if available else None,
        "message_timestamp_ms": stream.get("message_timestamp_ms") if available else None,
        "frame_id": _clean_frame_id(stream.get("frame_id")) if available else None,
        "source_topic": stream.get("source_topic") or default_topic,
    }
    return meta, (raw_vec if fresh else None)


def build(snap: dict | None) -> dict:
    raw_streams = snap.get("streams") if isinstance(snap, dict) and isinstance(snap.get("streams"), dict) else {}
    accel_meta, accel_vec = _normalize_stream(
        raw_streams.get("linear_acceleration"), SOURCE_TOPICS["linear_acceleration"])
    gyro_meta, gyro_vec = _normalize_stream(
        raw_streams.get("angular_velocity"), SOURCE_TOPICS["angular_velocity"])

    streams = {
        "linear_acceleration": accel_meta,
        "angular_velocity": gyro_meta,
    }
    present = [meta for meta in streams.values() if meta["available"]]
    live = [meta for meta in streams.values() if meta["fresh"]]
    available = bool(present)
    stale = any(meta["stale"] for meta in present)
    # Require both accel and gyro streams to be live before marking the combined IMU payload fresh.
    fresh = accel_meta["fresh"] and gyro_meta["fresh"]

    ages = [meta["age_ms"] for meta in present if meta["age_ms"] is not None]
    received_times = [meta["received_at_ms"] for meta in present if meta["received_at_ms"] is not None]

    # Only report a top-level frame_id when both live vectors share the exact same frame.
    common_frame = (
        accel_meta["frame_id"]
        if fresh and accel_meta["frame_id"] and accel_meta["frame_id"] == gyro_meta["frame_id"]
        else None
    )

    source_topics = [accel_meta["source_topic"], gyro_meta["source_topic"]]
    data = {
        "timestamp_ms": int(time.time() * 1000),
        "received_at_ms": max(received_times) if received_times else None,
        "fresh": fresh,
        "available": available,
        "age_ms": max(ages) if ages else None,
        "stale": stale,
        "frame_id": common_frame,
        "accel_frame_id": accel_meta["frame_id"],
        "gyro_frame_id": gyro_meta["frame_id"],
        # RealSense D455 camera IMU exposes accel and gyro only; never fabricate orientation.
        "orientation_xyzw": None,
        "euler_rpy_rad": None,
        "linear_acceleration_m_s2": accel_vec,
        "angular_velocity_rad_s": gyro_vec,
        "streams": streams,
        "source_topic": ", ".join(source_topics),
        "source_topics": source_topics,
    }

    if not available:
        data["message"] = "未收到相机 IMU 消息（/camera/camera/accel/sample、/camera/camera/gyro/sample）"
    elif stale and live:
        expired = [name for name, meta in streams.items() if meta["stale"]]
        data["message"] = f"相机 IMU 部分数据已过期: {', '.join(expired)}"
    elif stale:
        data["message"] = "相机 IMU 消息已过期"
    elif accel_vec is None:
        data["message"] = "仅收到陀螺仪数据，等待加速度计消息"
    elif gyro_vec is None:
        data["message"] = "仅收到加速度计数据，等待陀螺仪消息"
    return data


class Plugin:
    def __init__(self, plugin_config, namespace, executor, client):
        self._client = client
        self._topic = TOPIC.format(ns=namespace)
        rate = (plugin_config or {}).get("publish_rate_hz", HZ)
        self._hz = float(rate) if isinstance(rate, (int, float)) and not isinstance(rate, bool) and rate > 0 else HZ
        self._node = None
        self._pub = None
        if _HAS_ROS2 and executor is not None:
            try:
                self._node = Node(NODE)
                self._pub = self._node.create_publisher(String, self._topic, _QOS)
                self._node.create_timer(1.0 / self._hz, self._tick)
                executor.add_node(self._node)
            except Exception as e:
                print(f"[{CARD}] ROS2 publisher unavailable: {e}", flush=True)
                self._node = None
                self._pub = None

    def _data(self):
        return build(self._client.sensor_snapshot("imu"))

    def _tick(self):
        if self._pub is None:
            return
        msg = String()
        msg.data = json.dumps(self._data(), ensure_ascii=False, allow_nan=False)
        self._pub.publish(msg)

    def get_tool(self):
        return {
            "name": CARD,
            "type": TYPE,
            "multiInstance": False,
            "description": DESC,
            "inputSchema": {
                "type": "object",
                "properties": {
                    "action": {"type": "string", "enum": ["info", "start", "stop"]},
                },
                "required": ["action"],
                "additionalProperties": False,
            },
            "topic_out": topic_out(self._topic, FMT),
        }

    def start(self):
        return {"state": "running"}

    def stop(self):
        return {"state": "idle"}

    def dispatch(self, action, args):
        del args
        if action == "start":
            return self.start()
        if action == "stop":
            return self.stop()
        if action in ("info", "read", "get", CARD):
            return {
                "state": "running",
                "data": self._data(),
                "topic_out": topic_out(self._topic, FMT),
            }
        return None


def make_plugin(plugin_config, namespace, executor, client):
    return Plugin(plugin_config, namespace, executor, client)
