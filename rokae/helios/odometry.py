"""Vendor odometry pose and body-frame speed, in the loco_state layout."""

from __future__ import annotations

import json
import math
import os
import threading

from google.protobuf.message import DecodeError

from common.odom import build_interface, build_sample
from common.vendor_runtime import tool
from .chassis_pose_pb2 import UiDatagram
from .battery import parse_battery_frame
from .charger import parse_frame as parse_charger_frame
from .feedback import SharedStreamFeedback, positive_number
from .sdk_odometry import SdkOdometryClient
from .spatial_state import ChassisMapState


SPEED_AXES = ("vx", "vy", "wz")


def parse_speed_frame(raw):
    """Decode current_state.speed and its enclosing chassis timestamp."""
    message = UiDatagram()
    try:
        message.ParseFromString(raw)
    except DecodeError as exc:
        raise ValueError("invalid chassis state Protobuf frame") from exc
    if not message.HasField("current_state"):
        return None
    state = message.current_state
    stamp = state.timeStamp if state.timeStamp > 0 else None
    speed = None
    if state.HasField("speed") and stamp is not None:
        # Proto3 omits zero-valued scalars. Presence of the speed message
        # distinguishes a real stationary observation from a missing speed.
        speed = [value if math.isfinite(value) else None
                 for value in (state.speed.vx, state.speed.vy, state.speed.w)]
    return {"source_stamp_ms": stamp, "speed": speed}


class SpeedParser:
    def __init__(self):
        self._last_stamp = None

    def __call__(self, raw):
        feedback = parse_speed_frame(raw)
        if feedback is None:
            return None
        stamp = feedback["source_stamp_ms"]
        if stamp is not None and self._last_stamp is not None and stamp <= self._last_stamp:
            # Replayed frames must not keep a frozen observation fresh.
            return None
        if stamp is not None:
            self._last_stamp = stamp
        return feedback

    def reset(self):
        self._last_stamp = None


def chassis_feedback(config):
    """Share one AGVInfo connection across battery, charging, odometry and spatial cards."""
    url = os.getenv("HELIOS_BATTERY_STATE_URL") or config.get("battery_state_url", "ws://192.168.0.100/ws/AGVInfo")
    battery_stale = config.get("battery_stale_timeout_s", 3)
    speed_stale = config.get("odometry_stale_timeout_s", 1)
    location_stale = config.get("location_stale_timeout_s", 3)
    # The home card's charging state (charge_arrive, pack current) rides the same frames.
    charger_stale = (config.get("home") or {}).get("charger_stale_timeout_s", 3)
    stream = SharedStreamFeedback(
        url, {"batteries": parse_battery_frame, "speed_feedback": SpeedParser(),
              "charger": parse_charger_frame, "chassis": ChassisMapState()},
        binary=True, max_msg_size=8 * 1024 * 1024,
        stale_timeout_s=max(positive_number(battery_stale, "battery_stale_timeout_s"),
                            positive_number(speed_stale, "odometry_stale_timeout_s"),
                            positive_number(charger_stale, "charger_stale_timeout_s"),
                            positive_number(location_stale, "location_stale_timeout_s")),
        connect_timeout_s=config.get("connect_timeout_s", 3),
        reconnect_delay_s=config.get("reconnect_delay_s", 1),
    )
    return {key: stream.view(key, stale) for key, stale in
            (("batteries", battery_stale), ("speed_feedback", speed_stale),
             ("charger", charger_stale), ("chassis", location_stale))}


class HeliosOdometry:
    PREFIX = "loco_state"

    def __init__(self, config, namespace="rokae_helios", ros2=None, client=None, native=None):
        self._config = config
        self._ros2 = ros2
        self._node = None
        self._publishers = []
        self._lock = threading.RLock()
        self._hz = positive_number(config.get("odometry_publish_hz", 10), "odometry_publish_hz")
        if self._hz > 30:
            raise ValueError("odometry_publish_hz must not exceed 30")
        self._frame = f"{namespace}/odom"
        self._child = f"{namespace}/chassis_planar"
        self._topics = [
            {"topic": f"/{namespace}/loco/state", "format": "data/json"},
            {"topic": f"/{namespace}/state/odom", "format": "state/odom"},
        ]
        self.client = client or chassis_feedback(config)["speed_feedback"]
        self._native = native if native is not None else SdkOdometryClient(config, self.client.stale_timeout)

    def _odom_interface(self):
        return build_interface(
            provides=SPEED_AXES, frame="body", rate_hz=self._hz,
            pose_drift="unbounded" if self._native.installed else "none",
            timing={"stamp_source": "received"},
        )

    def get_tools(self):
        sensor = tool(
            self.PREFIX, "sensor",
            "Helios odometry: x, y and yaw in the vendor chassis frame (metres, radians) from the "
            "vendor SDK, plus body-frame velocity. The state/odom port also feeds Navi.",
            topic_out=self._topics,
        )
        return [sensor]

    def start(self):
        with self._lock:
            if self._node is None and self._ros2 is not None:
                from rclpy.node import Node
                from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
                from std_msgs.msg import String
                node = Node("helios_odometry", context=self._ros2.ctx_core)
                try:
                    qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                                     history=HistoryPolicy.KEEP_LAST, durability=DurabilityPolicy.VOLATILE)
                    self._publishers = [node.create_publisher(String, t["topic"], qos) for t in self._topics]
                    self._message_type = String
                    node.create_timer(1 / self._hz, self._publish)
                    self._ros2.executor_core.add_node(node)
                    self._node = node
                except Exception:
                    self._publishers = []
                    node.destroy_node()
                    raise
            self.client.start()
            self._native.start()

    def stop(self):
        with self._lock:
            self.client.stop()
            self._native.stop()
            if self._node is not None:
                self._ros2.executor_core.remove_node(self._node)
                self._node.destroy_node()
                self._node = None
            self._publishers = []

    def payload(self):
        with self._lock:
            return self._snapshot()

    def _snapshot(self):
        snap = self.client.snapshot()
        raw = snap["speed_feedback"] if snap["available"] else None
        speed = raw.get("speed") if raw else None
        vx, vy, wz = speed if speed is not None else (None, None, None)
        native = self._native.snapshot()
        speed_available = all(value is not None for value in (vx, vy, wz))
        available = native is not None and speed_available
        return {
            "position": [native["x"], native["y"], None] if native else None,
            "rpy": [None, None, native["yaw"]] if native else None,
            "velocity": [vx, vy, None],
            "yaw_speed": wz,
            "frame_id": self._frame,
            "child_frame_id": self._child,
            "units": {"linear": "m/s", "angular": "rad/s", "length": "m", "angle": "rad"},
            "available": available,
            "pose_state": ("online" if native else "waiting" if self._native.installed else "sdk_unavailable"),
            "speed_state": "unavailable" if snap["available"] and not speed_available else snap["state"],
            "sample_timestamps_ms": {
                "pose": native["stamp_ms"] if native else None,
                "speed": snap["received_at_ms"] if speed is not None else None,
            },
            "pose_source_stamp_ns": native["source_stamp_ns"] if native else None,
            "speed_source_stamp_ms": raw["source_stamp_ms"] if speed is not None else None,
        }

    def odom_payload(self, value):
        pose = None
        stamps = value["sample_timestamps_ms"]
        if value["position"] is not None:
            x, y, _ = value["position"]
            angle = value["rpy"][2]
            pose = {
                "stamp_ms": stamps["pose"], "frame_id": self._frame, "child_frame_id": self._child,
                "position": {"x": x, "y": y, "z": 0.0},
                "orientation": {"x": 0.0, "y": 0.0, "z": math.sin(angle / 2), "w": math.cos(angle / 2)},
            }
        # Preserve receipt time when republishing: an old observation must not
        # become fresh merely because a timer fired. Source time is separate.
        vx, vy, _ = value["velocity"]
        return build_sample(
            stamp_ms=stamps["speed"] or 0, frame="body",
            twist=[vx, vy, None, None, None, value["yaw_speed"]], pose=pose,
            vendor={"source_stamp_ms": value["speed_source_stamp_ms"], "stamp_source": "received",
                    "pose_source_stamp_ns": value["pose_source_stamp_ns"],
                    "pose_state": value["pose_state"], "speed_state": value["speed_state"],
                    "available": value["available"], "pose_source": "vmr_sdk_odometry",
                    "planar": True, "twist_source": "chassis_current_state_speed"},
        )

    def _publish(self):
        with self._lock:
            value = self._snapshot()
            for publisher, payload in zip(self._publishers, (value, self.odom_payload(value))):
                msg = self._message_type()
                msg.data = json.dumps(payload, ensure_ascii=False, allow_nan=False)
                publisher.publish(msg)

    def dispatch(self, action, args):
        if args.get("_tool_name", self.PREFIX) != self.PREFIX:
            return None
        with self._lock:
            if action == "info":
                return {**self.get_tools()[0], "odom_interface": self._odom_interface(),
                        "pose_source": "vmr_sdk_odometry", "planar": True,
                        "frame_id": self._frame, "child_frame_id": self._child,
                        "sdk_installed": self._native.installed}
            if action in (self.PREFIX, "read", "status"):
                return {"data": self.payload(), "topic_out": self._topics}
            if action in ("start", "config"):
                self.start()
                return {"state": "running" if action == "start" else "configured", "topic_out": self._topics}
            if action == "stop":
                # Stopping the card on the canvas leaves observation active.
                return {"state": "idle", "topic_out": self._topics}
            raise ValueError(f"unsupported {self.PREFIX} action: {action}")
