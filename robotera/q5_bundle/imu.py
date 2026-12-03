"""Compact Q5 IMU card backed by the RealSense accel/gyro sample streams.

Q5 has no standalone IMU topic: the vendor SDK forwards the D455's two sample
streams (``/camera/camera/accel/sample`` and ``/camera/camera/gyro/sample``) and
``q5_sdk_client`` merges them into one ``imu`` snapshot.  This card publishes
that snapshot as JSON so the canvas and skills can read it; it does not fuse,
integrate or correct anything — a fused pose is ``odom``'s job.

The two streams arrive independently, so one field can be present while the
other is still missing.  That case is reported as such rather than filled with
zeros, because a zero gyro reads as "not rotating" and would be a lie.

Field names are ``sensor_msgs/Imu``'s own (``linear_acceleration``,
``angular_velocity``) rather than shorter invented ones: the source messages are
exactly that type, so a reader can map a field back to the wire format without a
translation table.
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
DESC = "Q5 IMU：线加速度 (m/s²) 与角速度 (rad/s)，来自 RealSense accel/gyro 采样"
SOURCE_TOPICS = ["/camera/camera/accel/sample", "/camera/camera/gyro/sample"]

_AXES = ("x", "y", "z")


def _vector(raw):
    """Return a clean {"x","y","z"} dict, or None when nothing usable is there.

    A vector with a non-finite component is rejected whole: publishing
    ``NaN`` would poison every downstream mean, whereas a missing field just
    reads as "this half has not arrived yet".
    """
    if not isinstance(raw, dict):
        return None
    out = {}
    for axis in _AXES:
        value = raw.get(axis)
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            return None
        if not math.isfinite(float(value)):
            return None
        out[axis] = float(value)
    return out


def _magnitude(vec):
    if vec is None:
        return None
    return math.sqrt(sum(vec[axis] ** 2 for axis in _AXES))


def _publish_rate(raw):
    """Coerce a configured rate, falling back to HZ for anything unusable.

    A bad value in config.yaml must not take the card down at load time: the
    bundle imports every enabled module in one loop, so an exception here would
    also skip the cards after it.
    """
    try:
        value = float(raw)
    except (TypeError, ValueError):
        return HZ
    if not math.isfinite(value) or value <= 0.0:
        return HZ
    return value


def build(snap: dict) -> dict:
    data = {
        "timestamp_ms": int(time.time() * 1000),
        "received_at_ms": snap.get("received_at_ms"),
        "message_timestamp_ms": snap.get("message_timestamp_ms"),
        "fresh": bool(snap.get("fresh", False)),
        "available": bool(snap.get("available", False)),
        "age_ms": snap.get("age_ms"),
        "stale": bool(snap.get("stale", False)),
        "source_topics": list(SOURCE_TOPICS),
        # Stable shape: these keys are always present so a renderer never has
        # to tell "missing" from "not applicable".
        "linear_acceleration": None,
        "angular_velocity": None,
        "accel_norm_mps2": None,
        "gyro_norm_radps": None,
    }
    if not data["available"]:
        data["message"] = "未收到 IMU 消息"
        return data

    accel = _vector(snap.get("linear_acceleration"))
    gyro = _vector(snap.get("angular_velocity"))
    data["linear_acceleration"] = accel
    data["angular_velocity"] = gyro
    data["accel_norm_mps2"] = _magnitude(accel)
    data["gyro_norm_radps"] = _magnitude(gyro)

    if accel is None and gyro is None:
        data["message"] = "IMU 消息存在但没有可用的加速度/角速度分量"
    elif accel is None:
        data["message"] = "仅收到角速度，线加速度未上报"
    elif gyro is None:
        data["message"] = "仅收到线加速度，角速度未上报"
    elif not data["fresh"]:
        data["message"] = "IMU 消息已过期"
    return data


class Plugin:
    def __init__(self, plugin_config, namespace, executor, client):
        self._client = client
        self._topic = TOPIC.format(ns=namespace)
        self._hz = _publish_rate(plugin_config.get("publish_rate_hz"))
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
        msg = String()
        # allow_nan=False: a NaN that slipped past _vector must fail loud here
        # rather than reach a renderer as "NaN" text nobody notices.
        msg.data = json.dumps(self._data(), ensure_ascii=False, allow_nan=False)
        self._pub.publish(msg)

    def get_tool(self):
        return {
            "name": CARD, "type": TYPE, "multiInstance": False, "description": DESC,
            "inputSchema": {"type": "object", "properties": {
                "action": {"type": "string", "enum": ["info", "start", "stop"]},
            }, "required": ["action"], "additionalProperties": False},
            "topic_out": topic_out(self._topic, FMT),
        }

    def dispatch(self, action, args):
        if action == "start":
            return {"state": "running" if self._pub else "unavailable"}
        if action == "stop":
            return {"state": "idle"}
        if action in ("info", "read", "get", CARD):
            return {"state": "running" if self._pub else "unavailable", "data": self._data(),
                    "topic_out": topic_out(self._topic, FMT)}
        return None


def make_plugin(plugin_config, namespace, executor, client):
    return Plugin(plugin_config, namespace, executor, client)
