"""Read-only Q5 RealSense camera IMU sensor card.

Consumes `/camera/camera/accel/sample` and `/camera/camera/gyro/sample` via
`Q5SdkClient.sensor_snapshot("imu")`, passing through the client's per-stream
freshness verdict. RealSense D455 exposes a 6-axis IMU without orientation, so
`orientation_xyzw` and `euler_rpy_rad` are always `None`.
"""

from __future__ import annotations

import json
import math
import time

from q5_sdk_client import IMU_SOURCE_TOPICS, empty_imu_stream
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
DESC = "Q5 相机 IMU：RealSense 线加速度与角速度实时数据（10 Hz，只读，无姿态输出；常驻采集，start/stop 不中断）"


def _vec3(raw) -> list[float] | None:
    if not isinstance(raw, dict):
        return None
    axes = []
    for axis in ("x", "y", "z"):
        value = raw.get(axis)
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            return None
        value = float(value)
        if not math.isfinite(value):
            return None
        axes.append(value)
    return axes


def _split_stream(stream: dict | None, default_topic: str) -> tuple[dict, list[float] | None]:
    meta = empty_imu_stream(default_topic)
    if isinstance(stream, dict):
        for key in meta:
            if key != "value" and key in stream:
                meta[key] = stream[key]
        meta["source_topic"] = stream.get("source_topic") or default_topic
        meta["available"] = bool(meta["available"])
        meta["fresh"] = bool(meta["fresh"])
        meta["stale"] = bool(meta["stale"])
    vec = _vec3(stream.get("value")) if isinstance(stream, dict) and meta["available"] and meta["fresh"] else None
    meta.pop("value")
    return meta, vec


def build(snap: dict | None) -> dict:
    snap = snap if isinstance(snap, dict) else {}
    raw_streams = snap.get("streams") if isinstance(snap.get("streams"), dict) else {}
    accel_meta, accel_vec = _split_stream(
        raw_streams.get("linear_acceleration"), IMU_SOURCE_TOPICS["linear_acceleration"])
    gyro_meta, gyro_vec = _split_stream(
        raw_streams.get("angular_velocity"), IMU_SOURCE_TOPICS["angular_velocity"])

    streams = {
        "linear_acceleration": accel_meta,
        "angular_velocity": gyro_meta,
    }
    available = bool(snap.get("available", False))
    fresh = bool(snap.get("fresh", False))
    stale = bool(snap.get("stale", False))

    # Only report a top-level frame_id when both live vectors share the exact same frame.
    common_frame = (
        accel_meta["frame_id"]
        if fresh and accel_meta["frame_id"] and accel_meta["frame_id"] == gyro_meta["frame_id"]
        else None
    )

    data = {
        "timestamp_ms": int(time.time() * 1000),
        "received_at_ms": snap.get("received_at_ms"),
        "fresh": fresh,
        "available": available,
        "age_ms": snap.get("age_ms"),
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
        "source_topics": [accel_meta["source_topic"], gyro_meta["source_topic"]],
    }

    if not available:
        data["message"] = "未收到相机 IMU 消息（/camera/camera/accel/sample、/camera/camera/gyro/sample）"
    elif stale and (accel_meta["fresh"] or gyro_meta["fresh"]):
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
        self._publish_errors = 0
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
        try:
            payload = json.dumps(self._data(), ensure_ascii=False, allow_nan=False)
            msg = String()
            msg.data = payload
            self._pub.publish(msg)
            self._publish_errors = 0
        except Exception as exc:
            # An exception escaping a timer callback stops the bundle's executor.
            self._publish_errors += 1
            if self._publish_errors == 1 or self._publish_errors % 100 == 0:
                print(f"[{CARD}] publish skipped ({self._publish_errors}): {exc}", flush=True)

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
