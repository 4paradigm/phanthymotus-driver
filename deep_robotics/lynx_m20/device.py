#!/usr/bin/env python3
"""山猫 M20 ROS 2/Fast DDS 与 basic_server 原生协议适配层。"""

from __future__ import annotations

import json
import math
import os
import struct
import threading
import time
from array import array

from basic_server import BasicServerClient
from common.vendor_runtime import action_schema, jsonable, tool


GAITS = {"basic": 0x1001, "standard_stairs": 0x1003, "agile_flat": 0x3002, "agile_stairs": 0x3003}
MOTION_STATES = {"idle": 0, "stand": 1, "soft_estop": 2, "damping": 3, "lie": 4, "rl_control": 17}
STREAM_STALE_AFTER_S = 3.0
MAX_LIDAR_POINTS = 10000
LIDAR_CARDS = ("lidar", "lidar_rear")
CHANGE_SENSORS = ("hard_estop", "charge_status")
STATUS_SENSORS = (*CHANGE_SENSORS, "gps")
MONITORED_STREAMS = (*STATUS_SENSORS, "motion_info")


def _state_json_value(value):
    if isinstance(value, dict):
        return {key: _state_json_value(item) for key, item in value.items()}
    if isinstance(value, list):
        return [_state_json_value(item) for item in value]
    return None if isinstance(value, float) and not math.isfinite(value) else value


def pack_lidar_cloud(msg, *, reject_combined=True):
    """Read strided PointCloud2 fields and pack the canvas's little-endian XYZ records."""
    import numpy as np

    w, h, step, row = msg.width, msg.height, msg.point_step, msg.row_step
    if min(w, h, step) <= 0 or row < w * step or len(msg.data) < h * row:
        raise ValueError("invalid PointCloud2 layout")
    fields = {field.name: field for field in msg.fields}

    def column(name):
        field = fields.get(name)
        if field is None or field.count != 1 or field.datatype not in (7, 8):
            raise ValueError(f"invalid PointCloud2 {name} field")
        dtype = np.dtype((">" if msg.is_bigendian else "<") + {7: "f4", 8: "f8"}[field.datatype])
        if not 0 <= field.offset <= step - dtype.itemsize:
            raise ValueError(f"invalid PointCloud2 {name} field offset")
        return np.ndarray((h, w), dtype, msg.data, field.offset, (row, step)).ravel()

    xyz = np.column_stack([column(axis) for axis in "xyz"])
    valid = (np.abs(xyz) <= np.finfo(np.float32).max).all(axis=1) & xyz.any(axis=1)
    if reject_combined and "timestamp" in fields and fields["timestamp"].datatype == 8:
        captured = column("timestamp")[valid]
        captured = captured[np.isfinite(captured)]
        # Lynx Pro's combined output contains overlapping or consecutive 100 ms sweeps.
        if captured.size and ((np.diff(captured) < -0.025).any() or np.ptp(captured) > 0.15):
            raise ValueError("combined LiDAR cloud: enable send_separately on the robot")
    indices = np.flatnonzero(valid)
    if not len(indices):
        raise ValueError("PointCloud2 has no valid XYZ points")
    if len(indices) > MAX_LIDAR_POINTS:
        indices = indices[np.arange(MAX_LIDAR_POINTS) * len(indices) // MAX_LIDAR_POINTS]
    xyz = xyz[indices]
    return struct.pack("<II", 12, len(xyz)) + xyz.astype("<f4", copy=False).tobytes(), len(xyz)


def resolve_model_variant(config):
    """Deployment environment overrides the image configuration."""
    default = os.getenv("M20_MODEL_VARIANT_DEFAULT", config.get("model_variant", "standard"))
    variant = str(os.getenv("M20_MODEL_VARIANT", default)).strip().lower()
    if variant not in ("standard", "pro"):
        raise ValueError("model_variant must be standard or pro")
    return variant


class M20Nodes:
    def __init__(self, config, namespace, ros2):
        from drdds.msg import Gait, JointsData, MotionInfo, MotionState, NavCmd, NavSat, StdMsgInt32, StdStatus
        from nav_msgs.msg import Odometry
        from sensor_msgs.msg import Imu, PointCloud2
        from std_msgs.msg import String, UInt8MultiArray
        from rclpy.node import Node
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
        from rclpy.qos_event import SubscriptionEventCallbacks

        self.config = config
        self.variant = str(config.get("model_variant", "standard")).lower()
        self.is_pro = self.variant == "pro"
        self._closed = False
        self.native = BasicServerClient(config)
        self.robot = Node("lynx_m20_driver_robot", context=ros2.ctx_robot)
        # Core domain 42 is published from a spawned process (see main.py):
        # one FastDDS profile per process, and this one is robot-facing.
        from domain_bridge import CoreBridge
        self.core = CoreBridge(os.environ.get("M20_CORE_FASTDDS_PROFILE", "/opt/phanthy-motus/dds-local.xml"))
        topics = config.get("topics", {})
        self.motion_state_pub = self.robot.create_publisher(MotionState, topics.get("motion_state", "/MOTION_STATE"), 10)
        self.gait_pub = self.robot.create_publisher(Gait, topics.get("gait", "/GAIT"), 10)
        self.nav_cmd_pub = self.robot.create_publisher(NavCmd, topics.get("nav_cmd", "/NAV_CMD"), 10)
        self.charge_pub = self.robot.create_publisher(StdMsgInt32, topics.get("charge", "/CHARGE"), 10)
        self.lock = threading.Lock()
        self._event_lock = threading.Lock()
        self._header_lock = threading.Lock()
        self.values = {}
        self._received_at = {}
        self._readers = {}
        self._bound = {}
        self._string_type = String
        self._history_node = self._retained_estop = None
        self._last_status = {}
        self._monitor_errors = {}
        self.streams = {}
        self.frame_id = 0
        self.native_velocity_command = 25
        self._motion_condition = threading.Condition(threading.Lock())
        self._motion_command = None
        self._motion_shutdown = False
        self.motion_event_topic = f"/{namespace}/lynx_m20/monitor/motion_events"
        self._raw_event_pub = self.core.create_publisher(String, f"/{namespace}/lynx_m20/motion_events", 50)
        self._monitor_publishers = {"motion_info": self.core.create_publisher(String, self.motion_event_topic, 1, latest_only=True)}
        self._last_motion_event = None
        self._motion_event_seq = 0
        self._active_motion = None
        self._last_motion_state = None
        self._last_gait = None
        self.rtsp_streams = {
            "camera_front": {"url": f"rtsp://{self.native.host}:8554/video1", "format": "video/h265"},
            "camera_rear": {"url": f"rtsp://{self.native.host}:8554/video2", "format": "video/h265"},
        }
        self._motion_thread = threading.Thread(
            target=self._motion_stream_loop,
            daemon=True,
            name="m20-motion-stream",
        )
        streams = [
            ("motion_info", MotionInfo, "/MOTION_INFO", "data/json", 20),
            ("imu", Imu, "/IMU", "data/json", 50),
            ("lidar", PointCloud2, "/LIDAR/POINTS", "sensor/pointcloud", 2),
            ("lidar_rear", PointCloud2, "/LIDAR/POINTS2", "sensor/pointcloud", 2),
            ("hard_estop", StdMsgInt32, "/HES_STATUS", "data/json", 10),
            ("charge_status", StdStatus, "/CHARGE_STATUS", "data/json", 10),
            ("gps", NavSat, "/GPS", "data/json", 10),
            ("joints", JointsData, "/JOINTS_DATA", "data/json", 20),
        ]
        if self.is_pro:
            streams.append(("odometry", Odometry, "/ODOM", "data/odometry", 10))
        for key, msg_type, default, fmt, depth in streams:
            robot_topic = topics.get(key, default)
            core_topic = f"/{namespace}/lynx_m20/{key}"
            self.streams[key] = {"robot_topic": robot_topic, "topic": core_topic, "format": fmt}
            if msg_type is PointCloud2:
                pub = self.core.create_publisher(UInt8MultiArray, core_topic, 1)
                callback = self._lidar_callback(key, pub, UInt8MultiArray, reject_combined=self.is_pro)
                qos = QoSProfile(depth=depth, reliability=ReliabilityPolicy.BEST_EFFORT)
                self.robot.create_subscription(msg_type, robot_topic, callback, qos)
                continue
            as_json = fmt == "data/json"
            core_msg_type = String if as_json else msg_type
            pub = self.core.create_publisher(core_msg_type, core_topic, depth)
            if key in MONITORED_STREAMS:
                qos = depth
                if key in STATUS_SENSORS:
                    monitor = self.streams[key]["topic"] = f"/{namespace}/lynx_m20/monitor/{key}"
                    self._monitor_publishers[key] = self.core.create_publisher(String, monitor, depth, latest_only=key == "gps")
                    reliability = ReliabilityPolicy.RELIABLE if key == "hard_estop" else ReliabilityPolicy.BEST_EFFORT
                    qos = QoSProfile(depth=depth, durability=DurabilityPolicy.VOLATILE, reliability=reliability)
                self._bound[key] = self._writers(key)
                events = SubscriptionEventCallbacks(liveliness=lambda event, k=key: self._invalidate(k, event))
                callback = self._callback(key, pub, as_json=True, string_type=String)
                self._readers[key] = self.robot.create_subscription(msg_type, robot_topic, callback, qos, event_callbacks=events)
                continue
            self.robot.create_subscription(
                msg_type,
                robot_topic,
                self._callback(key, pub, as_json=as_json, string_type=String),
                depth,
            )

        self._start_state_stream(String, f"/{namespace}/lynx_m20/state")
        self._motion_thread.start()

    def _start_state_stream(self, string_type, topic):
        self.state_output = [{"topic": topic, "format": "data/json"}]
        publisher = self.core.create_publisher(string_type, topic, 1)
        def publish():
            payload = json.dumps(self.snapshot(self._publish_monitors()), ensure_ascii=False, allow_nan=False)
            publisher.publish(string_type(data=payload))
        self.robot.create_timer(1.0, publish)

    def _invalidate(self, key, event=None):
        if event is not None and event.alive_count_change > 0:
            return
        self._bound[key] = None
        self._last_status.pop(key, None)
        with self.lock:
            self.values.pop(key, None)
            if key == "motion_info":
                self._last_motion_state = self._last_gait = None
        if key == "hard_estop":
            self._retained_estop = None
            self._close_history()

    def _record_stream(self, key, value, received_at):
        value = _state_json_value(value)
        with self.lock:
            self.values[key] = value
            if received_at is not None:
                self._received_at[key] = received_at
        return value

    def _lidar_callback(self, key, publisher, array_type, *, reject_combined=True):
        last_stamp, last_at, reset_stamp = 0, float("-inf"), None

        def publish(msg):
            nonlocal last_stamp, last_at, reset_stamp
            received_at = time.monotonic()
            stamp = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
            if last_stamp:
                if not stamp or stamp == last_stamp or 0 < stamp - last_stamp <= 5_000_000:
                    return
                if stamp < last_stamp:
                    # A clock reset requires a stale source and two advancing stamps in the new epoch.
                    if received_at - last_at < STREAM_STALE_AFTER_S:
                        return
                    previous, reset_stamp = reset_stamp, stamp
                    if previous is None or stamp <= previous + 5_000_000:
                        return
            value = dict(received=True, frame_id=msg.header.frame_id, timestamp=time.time(),
                         point_count=msg.width * msg.height, output_points=0)
            try:
                packet, value["output_points"] = pack_lidar_cloud(msg, reject_combined=reject_combined)
            except ValueError as exc:
                value["error"] = str(exc)
                received_at = None
            else:
                publisher.publish(array_type(data=array("B", packet)))
                last_stamp, last_at, reset_stamp = stamp, received_at, None
            self._record_stream(key, value, received_at)

        return publish

    def _callback(self, key, publisher, *, as_json=False, string_type=None):
        def callback(msg):
            received_at = time.monotonic()
            writers = None
            if key in MONITORED_STREAMS and key in self.streams:
                bound = self._bound[key]
                check = key in CHANGE_SENSORS or key not in self.values
                writers = self._writers(key, refresh=True) if check else bound
                if writers is not None and writers != bound:
                    return
            value = jsonable(msg)
            if key == "motion_info":
                header = value.get("header", {})
                if not any(header.get("stamp", {}).values()):
                    header.pop("stamp", None)
                    if not header.get("frame_id"):
                        value.pop("header", None)
                    value.update(timestamp=time.time(), stamp_source="received")
            value = self._record_stream(key, value, received_at)
            if as_json:
                if string_type is None:
                    raise RuntimeError("JSON state streams require std_msgs/msg/String")
                output = string_type()
                output.data = json.dumps(value, ensure_ascii=False, allow_nan=False)
                publisher.publish(output)
            else:
                publisher.publish(msg)
            if key == "motion_info" and writers:
                data = value.get("data", {}) if isinstance(value, dict) else {}
                motion_state = data.get("motion_state", {}).get("state")
                gait = data.get("gait_state", {}).get("gait")
                changed = (motion_state, gait) != (self._last_motion_state, self._last_gait)
                if changed and self._writers(key, refresh=True) != writers:
                    return
                if self._last_motion_state is None:
                    self._last_motion_state = motion_state
                if self._last_gait is None:
                    self._last_gait = gait
                if motion_state is not None and motion_state != self._last_motion_state:
                    previous = self._last_motion_state
                    self._last_motion_state = motion_state
                    self.publish_motion_event("motion_state_changed", previous=previous, current=motion_state, confirmed=True)
                if gait is not None and gait != self._last_gait:
                    previous = self._last_gait
                    self._last_gait = gait
                    self.publish_motion_event("gait_changed", previous=previous, current=gait, confirmed=True)
            if key in CHANGE_SENSORS:
                self._update_monitor(key, writers, self.native.status_reports(key)[-1])
        return callback

    def _close_history(self):
        if self._history_node:
            self._history_node.destroy_node()
            self._history_node = None

    def _read_history(self, endpoint, writers):
        from rclpy.node import Node
        from rclpy.qos import DurabilityPolicy, QoSProfile
        # A private reader can be discarded on writer changes without touching the executor.
        if "hard_estop" in self.values or endpoint.qos_profile.durability != DurabilityPolicy.TRANSIENT_LOCAL:
            return self._close_history()
        if not self._history_node:
            self._history_node = Node("lynx_m20_hes_history", context=self.robot.context, enable_rosout=False,
                                      start_parameter_services=False)
            live = self._readers["hard_estop"]
            qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self._history_sub = self._history_node.create_subscription(live.msg_type, live.topic_name, lambda _: None, qos)
        with self._history_sub.handle:
            pair = self._history_sub.handle.take_message(self._history_sub.msg_type, False)
        if pair:
            self._retained_estop = writers, jsonable(pair[0])
            self._close_history()

    def _writers(self, key: str, *, refresh=False, history=False) -> frozenset[bytes] | None:
        try:
            endpoints = self.robot.get_publishers_info_by_topic(self.streams[key]["robot_topic"])
            writers = frozenset(bytes(e.endpoint_gid) for e in endpoints)
            if refresh and self._bound[key] != writers:
                self._invalidate(key)
                # Humble omits MessageInfo. Flush the old queue in the same callback group.
                sub = self._readers[key]
                with sub.handle:
                    for _ in range(sub.qos_profile.depth):
                        if sub.handle.take_message(sub.msg_type, False) is None:
                            break
                self._bound[key] = writers
            if history and not self._closed and len(endpoints) == 1 and not self._retained_estop:
                self._read_history(endpoints[0], writers)
            return writers
        except RuntimeError:
            if history:
                self._close_history()
            return None

    def stream_observation(self, key, *, display=False):
        return self._observation(key, self._writers(key), self.native.status_reports(key)[-1], display)

    def _observation(self, key, writers, report, display=True):
        topic = self.streams[key]["robot_topic"]
        now = time.monotonic()
        count = len(writers) if writers is not None else None
        received = source = sample = None
        status = "waiting_for_sample" if writers else "no_publisher"
        with self.lock:
            last_dds, retained = self._received_at.get(key, -math.inf), self._retained_estop
            if writers is None:
                status = "graph_error"
            elif writers and writers == self._bound[key] and key in self.values:
                received, source, sample = last_dds, topic, self.values[key]
                expired = "last_known" if key == "hard_estop" else "stale"
                status = "received" if now - received < STREAM_STALE_AFTER_S else expired
            elif key == "hard_estop" and retained and retained[0] == writers:
                status, source, sample = "last_known", topic, retained[1]
        if report and status not in ("received", "graph_error") and report[0] > max(last_dds, now - STREAM_STALE_AFTER_S):
            received, source, sample = report
            status, sample = "received", _state_json_value(sample)
        age = round(max(0, now - received), 3) if received is not None else None
        result = dict(data_status=status, source=source, publisher_count=count, sample_age_sec=age,
                      sample=None if display and status == "stale" else sample)
        if key == "gps":
            quality = sample.get("data", {}).get("fixquality") if status == "received" else None
            result["fix_status"] = "unknown"
            if type(quality) is int and quality >= 0:
                result["fix_status"] = "reported" if quality else "no_fix"
            if display and result["sample"] and result["fix_status"] != "reported":
                result["sample"] = dict(sample, data=dict(sample.get("data", {}), latitude=None, longitude=None))
        if key == "motion_info":
            result["last_event"] = self._last_motion_event
        return result

    def _update_monitor(self, key, writers, report, *, periodic=False):
        frame = self._observation(key, writers, report)
        signature = frame["source"], frame["data_status"], frame["sample"]
        if periodic or (frame["data_status"] in ("received", "graph_error") and signature != self._last_status.get(key)):
            try:
                self._monitor_publishers[key].publish(self._string_type(data=json.dumps(frame, ensure_ascii=False, allow_nan=False)))
                self._last_status[key] = signature
                error = "graph_error" if writers is None else None
            except Exception as exc:
                error = type(exc).__name__
            if self._monitor_errors.get(key) != error:
                self._monitor_errors[key] = error
                print(f"[lynx_m20] monitor {key} {error or 'recovered'}", flush=True)
        return frame

    def _publish_monitors(self):
        frames = {}
        for key in self._monitor_publishers:
            writers = self._writers(key, refresh=True, history=key == "hard_estop")
            *changes, latest = self.native.status_reports(key, drain=True)
            for report in changes:
                self._update_monitor(key, writers, report)
            frames[key] = self._update_monitor(key, writers, latest, periodic=True)
        return frames

    def publish_motion_event(self, event: str, **data) -> dict:
        data = _state_json_value(jsonable(data))
        with self._event_lock:
            self._motion_event_seq += 1
            sequence = self._motion_event_seq
            payload = {**data, "event": event, "seq": sequence, "timestamp": time.time()}
            summary = {k: payload[k] for k in ("event", "seq", "timestamp", "reason", "action") if k in payload}
            command = data.get("current") or data.get("previous")
            if isinstance(command, dict) and "action" in command:
                summary.setdefault("action", command["action"])
            self._last_motion_event = summary
            self._raw_event_pub.publish(self._string_type(data=json.dumps(payload, ensure_ascii=False, allow_nan=False)))
        return payload

    def _header(self, msg):
        with self._header_lock:
            self.frame_id += 1
            frame_id = self.frame_id
        msg.header.frame_id = frame_id
        msg.header.stamp = self.robot.get_clock().now().to_msg()

    def publish_motion_state(self, state: int) -> dict:
        from drdds.msg import MotionState
        msg = MotionState(); self._header(msg); msg.data.state = int(state); self.motion_state_pub.publish(msg)
        return {"state": "published", "topic": self.config["topics"]["motion_state"], "motion_state": int(state)}

    def publish_gait(self, gait: int) -> dict:
        from drdds.msg import Gait
        msg = Gait(); self._header(msg); msg.data.gait = int(gait); self.gait_pub.publish(msg)
        return {"state": "published", "topic": self.config["topics"]["gait"], "gait": int(gait)}

    def set_ros_velocity(self, x: float, y: float, yaw: float, duration: float = 0) -> dict:
        velocity = (float(x), float(y), float(yaw))
        motion = {"action": "velocity", "transport": "ros2", "x": velocity[0], "y": velocity[1], "yaw": velocity[2], "duration": duration}
        previous = self._start_motion_stream("ros2", None, velocity, duration, motion)
        self.publish_motion_event("motion_updated" if previous else "motion_started", previous=previous, current=motion)
        return {
            "state": "streaming", "topic": self.config["topics"]["nav_cmd"],
            "frequency_hz": 10, "watchdog_seconds": self.config.get("velocity_command_timeout", 0.5),
            "duration": duration, "auto_stop": duration > 0,
        }

    def set_native_velocity(self, command: int, values: dict, duration: float = 0) -> dict:
        self.native_velocity_command = int(command)
        action = "axis" if int(command) == 21 else "velocity"
        motion = {"action": action, "transport": "native", "x": values.get("X", 0.0), "y": values.get("Y", 0.0), "yaw": values.get("Yaw", 0.0), "duration": duration}
        previous, result = self._start_motion_stream("native", int(command), dict(values), duration, motion, return_result=True)
        self.publish_motion_event("motion_updated" if previous else "motion_started", previous=previous, current=motion)
        return {
            **result, "state": "streaming", "frequency_hz": 20,
            "watchdog_seconds": self.config.get("velocity_command_timeout", 0.5),
            "duration": duration, "auto_stop": duration > 0,
        }

    def _publish_nav_cmd(self, velocity):
        from drdds.msg import NavCmd
        msg = NavCmd(); self._header(msg)
        msg.data.x_vel, msg.data.y_vel, msg.data.yaw_vel = velocity
        self.nav_cmd_pub.publish(msg)

    @staticmethod
    def _native_zero():
        return {key: 0.0 for key in ("X", "Y", "Z", "Roll", "Pitch", "Yaw")}

    def _send_stream_frame_locked(self, command, zero=False, repeats=1):
        values = (0.0, 0.0, 0.0) if zero and command["transport"] == "ros2" else command["values"]
        result = None
        for _ in range(repeats):
            if command["transport"] == "native":
                payload = self._native_zero() if zero else command["values"]
                result = self.native.send_velocity(command["command"], payload)
            else:
                self._publish_nav_cmd(values)
                result = {"state": "published", "topic": self.config["topics"]["nav_cmd"]}
        return result

    def _stop_stream_locked(self, command):
        # Repeat the zero frame like G1 SmartMotion's StopMove safeguard.  All
        # frames are serialized by the condition lock, so an old non-zero
        # command can never be sent after this stop sequence.
        self._send_stream_frame_locked(command, zero=True, repeats=3)

    def _start_motion_stream(self, transport, native_command, values, duration, motion, return_result=False):
        with self._motion_condition:
            if self._motion_shutdown:
                raise RuntimeError("Driver is stopping")
            previous_command = self._motion_command
            previous = previous_command["motion"] if previous_command else None
            if previous_command:
                self._stop_stream_locked(previous_command)
            command = {
                "transport": transport,
                "command": native_command,
                "values": values,
                "interval": 0.05 if transport == "native" else 0.1,
                "motion": motion,
            }
            result = self._send_stream_frame_locked(command)
            started = time.monotonic()
            command.update({
                "started": started,
                "deadline": started + duration if duration > 0 else float("inf"),
                "last_send": started,
                "next_send": started + command["interval"],
                "duration": duration,
            })
            self._motion_command = command
            self._active_motion = motion
            self._motion_condition.notify_all()
        return (previous, result) if return_result else previous

    def _motion_stream_loop(self):
        watchdog = float(self.config.get("velocity_command_timeout", 0.5))
        while True:
            event = None
            with self._motion_condition:
                while not self._motion_shutdown and self._motion_command is None:
                    self._motion_condition.wait()
                if self._motion_shutdown:
                    return
                command = self._motion_command
                now = time.monotonic()
                wake_at = min(command["next_send"], command["deadline"])
                if now < wake_at:
                    self._motion_condition.wait(wake_at - now)
                    continue
                if command is not self._motion_command:
                    continue
                try:
                    # If scheduling was delayed beyond the robot watchdog,
                    # fail closed.  Never revive a stale movement command.
                    if now - command["last_send"] >= watchdog:
                        self._stop_stream_locked(command)
                        self._motion_command = None
                        self._active_motion = None
                        event = ("motion_stopped", {
                            "reason": "stream_watchdog_expired",
                            "previous": command["motion"],
                            "stream_gap_seconds": now - command["last_send"],
                            "stop_frames": 3,
                        })
                    elif now >= command["deadline"]:
                        self._stop_stream_locked(command)
                        stopped = time.monotonic()
                        self._motion_command = None
                        self._active_motion = None
                        actual = stopped - command["started"]
                        event = ("motion_stopped", {
                            "reason": "duration_expired",
                            "previous": command["motion"],
                            "requested_duration": command["duration"],
                            "actual_stream_duration": actual,
                            "stop_delay": max(0.0, actual - command["duration"]),
                            "stop_frames": 3,
                        })
                    else:
                        self._send_stream_frame_locked(command)
                        sent = time.monotonic()
                        command["last_send"] = sent
                        command["next_send"] = sent + command["interval"]
                except OSError as exc:
                    self.native.last_error = str(exc)
                    self._motion_command = None
                    self._active_motion = None
                    event = ("motion_command_failed", {
                        "transport": command["transport"], "error": str(exc),
                    })
            if event:
                self.publish_motion_event(event[0], **event[1])

    def stop_velocity(self, reason="command"):
        with self._motion_condition:
            command = self._motion_command
            active = command["motion"] if command else self._active_motion
            if command:
                self._stop_stream_locked(command)
            else:
                # A stop remains useful even after an event was missed: clear
                # both possible transports, using the last native command.
                fallback = {"transport": "native", "command": self.native_velocity_command, "values": self._native_zero()}
                self._stop_stream_locked(fallback)
                for _ in range(3):
                    self._publish_nav_cmd((0.0, 0.0, 0.0))
            self._motion_command = None
            self._active_motion = None
            self._motion_condition.notify_all()
        self.publish_motion_event("motion_stopped", reason=reason, previous=active)

    def motion_summary(self):
        with self.lock:
            info = self.values.get("motion_info", {})
        data = info.get("data", {}) if isinstance(info, dict) else {}
        return {
            "state": data.get("motion_state", {}).get("state"),
            "gait": data.get("gait_state", {}).get("gait"),
            "vel_x": data.get("vel_x"), "vel_y": data.get("vel_y"), "vel_yaw": data.get("vel_yaw"),
        }

    def snapshot(self, frames=None):
        errors = self.core.errors()
        if frames is None:
            frames = {k: self.stream_observation(k, display=True) for k in self.streams if k in MONITORED_STREAMS}
        with self.lock:
            now = time.monotonic()
            values = dict(self.values, stream_status={key: self._stream_status(key, now, errors) for key in self.streams})
        for key, frame in frames.items():
            status = frame["data_status"]
            entry = values["stream_status"][key]
            entry.update(data_status=status, source=frame["source"], age_s=frame["sample_age_sec"])
            if entry["state"] != "publish_error" and status != "stale":
                entry["state"] = {"received": "fresh", "no_publisher": "waiting", "waiting_for_sample": "waiting"}.get(status, status)
            if frame["sample"] is not None:
                values[key] = frame["sample"]
            elif status in ("no_publisher", "waiting_for_sample"):
                values.pop(key, None)
        if errors:
            values["publish_errors"] = errors
        motion = values.get("motion_info", {})
        if motion.get("data", {}).get("payload") == 0:
            # Hide zero load only in the dashboard summary, never in the vendor stream.
            values["motion_info"] = dict(motion, data={k: v for k, v in motion["data"].items() if k != "payload"})
        values["basic_server"] = _state_json_value(self.native.snapshot())
        return values

    def _stream_status(self, key, now, errors):
        age = now - self._received_at[key] if key in self._received_at else None
        state = "fresh"
        if self.streams[key]["topic"] in errors:
            state = "publish_error"
        elif key in LIDAR_CARDS and self.values.get(key, {}).get("error"):
            state = "invalid"
        elif age is None:
            state = "waiting"
        elif age >= STREAM_STALE_AFTER_S:
            state = "last_known" if key in STATUS_SENSORS else "stale"
        return dict(robot_topic=self.streams[key]["robot_topic"], state=state,
                    age_s=None if age is None else round(age, 3))

    def lidar_status(self, key):
        errors = self.core.errors()
        with self.lock:
            status = {**self.values.get(key, {}), **self._stream_status(key, time.monotonic(), errors)}
        if status["state"] == "publish_error":
            status["error"] = errors[self.streams[key]["topic"]]
        status["source_publishers"] = self.robot.count_publishers(status["robot_topic"])
        return status

    def close(self, *, stop_motion=True):
        if self._closed:
            return
        self._closed = True
        with self._motion_condition:
            self._motion_shutdown = True
            self._motion_condition.notify_all()
        try:
            if stop_motion:
                self.stop_velocity(reason="driver_shutdown")
        finally:
            if self._motion_thread.is_alive():
                self._motion_thread.join(timeout=1.0)
            try:
                self.native.close()
            finally:
                try:
                    self._close_history()
                    self.robot.destroy_node()
                finally:
                    self.core.destroy_node()


class M20StatePlugin:
    def __init__(self, nodes): self.nodes = nodes

    def _topic_out(self, name):
        if name == "state":
            return self.nodes.state_output
        item = self.nodes.streams.get(name) or self.nodes.rtsp_streams.get(name)
        if item:
            return [{"topic": item.get("topic") or item["url"], "format": item["format"]}]

    def get_tools(self):
        result = [tool("state", "sensor", "山猫 M20 ROS 2 与 basic_server 聚合状态", topic_out=self._topic_out("state"))]
        result.extend(tool(key, "sensor", f"山猫 M20 {key} 数据流", topic_out=self._topic_out(key)) for key in self.nodes.streams)
        result.extend(tool(key, "sensor", f"山猫 M20 {key} RTSP 视频流", topic_out=self._topic_out(key)) for key in self.nodes.rtsp_streams)
        result.extend([
            tool("native_motion_status", "sensor", "查询运控与 16 关节状态（Type=1002 Cmd=4）"),
            tool("native_device_status", "sensor", "查询双电池、温度和相机状态（Type=1002 Cmd=5）；不含可用的灯光回读"),
            tool("native_basic_status", "sensor", "查询运动、步态、模式、充电和休眠状态（Type=1002 Cmd=6）"),
            tool("errors", "sensor", "查询设备异常列表（Type=1002 Cmd=3）"),
            tool("capabilities", "sensor", "查询按 M20/M20 Pro 区分的能力"), tool("ros_graph", "sensor", "查看 M20 实时 ROS 2 图"),
        ])
        return result
    def start(self): self.nodes.native.start()
    def stop(self): self.nodes.close()
    def dispatch(self, action, args):
        name = args.get("_tool_name")
        if name in STATUS_SENSORS and action not in ("start", "stop"):
            ports = self._topic_out(name)
            return {"state": "ready" if action == "info" else "running", **ports[0], "topic_out": ports,
                    "robot_topic": self.nodes.streams[name]["robot_topic"], **self.nodes.stream_observation(name)}
        if action in ("info", "start"):
            if output := self._topic_out(name):
                return {"state": "running" if action == "start" else "ready", "topic_out": output}
            return {"state": "ready"}
        if action == "stop": return {"state": "idle"}
        if name == "state": return self.nodes.snapshot()
        if name in LIDAR_CARDS: return {**self.nodes.streams[name], **self.nodes.lidar_status(name)}
        if name in self.nodes.streams: return {"state": "running", **self.nodes.streams[name]}
        if name in self.nodes.rtsp_streams: return {"state": "ready", **self.nodes.rtsp_streams[name]}
        native_queries = {"errors": (1002, 3), "native_motion_status": (1002, 4), "native_device_status": (1002, 5), "native_basic_status": (1002, 6)}
        if name in native_queries: return self.nodes.native.request(*native_queries[name])
        if name == "ros_graph": return {"topics": self.nodes.robot.get_topic_names_and_types(), "nodes": self.nodes.robot.get_node_names_and_namespaces()}
        if name == "capabilities": return {
            "model": "DEEPRobotics Lynx M20 Pro" if self.nodes.is_pro else "DEEPRobotics Lynx M20",
            "firmware_documented": "V1.1.8", "ros_middleware": "Fast DDS", "native_protocol": "basic_server TCP/UDP",
            "standard": ["stand", "lie", "soft_estop", "four_gaits", "normalized_axis", "navigation_velocity", "usage_mode", "sleep", "front_rear_lights", "motion_state", "sixteen_joint_state", "dual_battery_state", "temperature", "errors", "front_rear_rtsp", "lidar", "imu", "hard_estop", "optional_gps", "optional_autonomous_charging"],
            "pro_only_enabled": ["odometry", "localization", "navigation"] if self.nodes.is_pro else [],
            "unsupported_by_supplied_document": ["dance", "custom_stunt", "joint_position_control"],
            "hardware_validated": False,
        }


class M20MotionPlugin:
    ACTIONS = {
        "stand": (["transport"], "起立；原生协议自动推进状态机，ROS 2 按 1→17 推进"),
        "lie": (["transport"], "静止后趴下"),
        "soft_estop": (["transport"], "触发最高优先级软急停"),
        "gait": (["transport", "gait"], "切换四种官方步态"),
        "axis": (["x", "y", "yaw", "duration"], "原生 Cmd=21 归一化轴控制；duration>0 时到期自动停止，0 表示持续到显式 stopmotion"),
        "velocity": (["transport", "x", "y", "yaw", "duration"], "导航模式速度控制；duration>0 时到期自动停止，0 表示持续到显式 stopmotion"),
        "stopmotion": (["transport"], "立即发送零速度，停止当前移动或转向"),
    }
    def __init__(self, nodes):
        self.nodes = nodes
    def get_tool(self):
        return tool("motion", "actuator", "山猫 M20 官方运动状态、步态和速度控制", action_schema(self.ACTIONS, {
            "transport": {"type": "string", "enum": ["native", "ros2"], "default": "native", "description": "控制通道；推荐 native，axis 仅支持 native"},
            "gait": {"type": "string", "enum": list(GAITS), "description": "basic=基础，standard_stairs=标准楼梯，agile_flat=敏捷平地，agile_stairs=敏捷楼梯"},
            "x": {
                "type": "number", "minimum": -1, "maximum": 1,
                "examples": [1, -1],
                "description": "Use +/-1; blank=0. Forward/backward normalized axis [-1, 1].",
            },
            "y": {
                "type": "number", "minimum": -1, "maximum": 1,
                "examples": [0.5, -0.5],
                "description": "Use |y| >= 0.5; blank=0. Left/right normalized axis [-1, 1]; lower values may only tilt the body.",
            },
            "yaw": {
                "type": "number", "minimum": -1, "maximum": 1,
                "examples": [0.4, -0.4],
                "description": "Use +/-0.4; +/-1 ~= 45deg; blank=0. Normalized yaw axis [-1, 1], based on hardware testing.",
            },
            "duration": {"type": "number", "minimum": 0, "maximum": 60, "default": 1, "description": "持续秒数；留空默认 1 秒，1-60 秒后自动停止，明确输入 0 表示持续到显式 stopmotion"},
    }))
    def start(self): pass
    def stop(self): self.nodes.stop_velocity()
    def dispatch(self, action, args):
        try:
            return self._dispatch(action, args)
        except Exception as exc:
            self.nodes.publish_motion_event(
                "motion_command_failed", action=action,
                transport=args.get("transport", "native"), error=str(exc),
            )
            raise

    def _dispatch(self, action, args):
        if action in ("start", "info"): return {"state": "ready"}
        if action == "stop":
            self.nodes.stop_velocity(reason="command")
            return {"state": "idle"}
        transport = args.get("transport", "native")
        self.nodes.publish_motion_event("motion_requested", action=action, transport=transport, arguments={key: value for key, value in args.items() if not key.startswith("_")})
        if action in ("stand", "lie", "soft_estop"):
            target = {"stand": 1, "lie": 4, "soft_estop": 2}[action]
            if transport == "native":
                result = self.nodes.native.request(2, 22, {"MotionParam": target})
                self.nodes.publish_motion_event("motion_request_accepted", action=action, transport=transport, response=result)
                return result
            result = self.nodes.publish_motion_state(target)
            if action == "stand":
                def enter_rl():
                    deadline = time.monotonic() + 10
                    while time.monotonic() < deadline:
                        if self.nodes.motion_summary()["state"] == 1:
                            self.nodes.publish_motion_state(17); return
                        time.sleep(0.1)
                threading.Thread(target=enter_rl, daemon=True).start()
                result["transition"] = [1, 17]
            return result
        if action == "gait":
            gait = GAITS[args["gait"]]
            result = self.nodes.native.request(2, 23, {"GaitParam": gait}) if transport == "native" else self.nodes.publish_gait(gait)
            self.nodes.publish_motion_event("gait_requested", gait=args["gait"], gait_value=gait, transport=transport, accepted=True)
            return result
        values = {"X": float(args.get("x", 0)), "Y": float(args.get("y", 0)), "Z": 0.0, "Roll": 0.0, "Pitch": 0.0, "Yaw": float(args.get("yaw", 0))}
        duration = float(args["duration"]) if "duration" in args else 1.0
        if duration < 0 or duration > 60:
            raise ValueError("duration 必须在 [0, 60] 秒；0 表示持续到显式 stopmotion")
        if action == "axis":
            if transport != "native": raise ValueError("axis 仅对应 basic_server Cmd=21")
            if any(abs(values[key]) > 1 for key in ("X", "Y", "Yaw")): raise ValueError("axis 的 x/y/yaw 必须在 [-1, 1]")
            return self.nodes.set_native_velocity(21, values, duration)
        if action in ("velocity", "stopmotion"):
            if action == "stopmotion":
                self.nodes.stop_velocity(reason="command")
                return {"state": "stopped"}
            if transport == "native":
                return self.nodes.set_native_velocity(25, values, duration)
            return self.nodes.set_ros_velocity(values["X"], values["Y"], values["Yaw"], duration)


class M20MotionEventsPlugin:
    def __init__(self, nodes): self.nodes = nodes
    def get_tool(self):
        return tool(
            "motion_events", "sensor",
            "山猫 M20 实时运动反馈和最近一次运动事件",
            topic_out=[{"topic": self.nodes.motion_event_topic, "format": "data/json"}],
        )
    def start(self): pass
    def stop(self): pass
    def dispatch(self, action, args):
        if action == "stop":
            # The bundle owns the shared audit publisher, not an individual Canvas.
            return {"state": "idle"}
        feedback = {} if action in ("info", "start") else {"feedback": self.nodes.stream_observation("motion_info")}
        ports = self.get_tool()["topic_out"]
        return {"state": "ready" if action == "info" else "running",
                **ports[0], "topic_out": ports, **feedback}


class M20ChargePlugin:
    def __init__(self, nodes): self.nodes = nodes
    def get_tool(self):
        return tool("charging", "actuator", "山猫 M20 选配自主充电（机器人需已位于充电桩前）", action_schema(
            {"start_charging": ([], "进桩充电"), "stop_charging": ([], "退出充电"), "reset": ([], "异常时强制复位")},
            {"transport": {"type": "string", "enum": ["native", "ros2"], "default": "native"}},
        ))
    def start(self): pass
    def stop(self): pass
    def dispatch(self, action, args):
        if action in ("start", "info"): return {"state": "ready"}
        if action == "stop": return {"state": "idle"}
        values = {"stop_charging": 0, "start_charging": 1, "reset": 2}
        if action not in values:
            raise ValueError(f"Unsupported charging action: {action}")
        value = values[action]
        if args.get("transport", "native") == "native": return self.nodes.native.request(2, 24, {"Charge": value})
        from drdds.msg import StdMsgInt32
        msg = StdMsgInt32(); msg.value = value; self.nodes.charge_pub.publish(msg)
        return {"state": "published", "topic": self.nodes.config["topics"]["charge"], "value": value}


LIGHT_SWITCHES = {"off": False, "on": True}


def _light_reply(reply: object) -> dict:
    """Preserve the native envelope. Only explicit zero ErrorCode acknowledges."""
    if not isinstance(reply, dict):
        return {"state": "invalid_reply"}
    result = _state_json_value(reply)
    if result.get("state") == "disabled":
        return result
    body = result.get("PatrolDevice")
    # BasicServerClient.request already matched the reply's Type/Command.
    if not isinstance(body, dict):
        return {**result, "state": "invalid_reply"}
    acknowledged = False
    for section in (body.get("Items"), body, result):
        if not isinstance(section, dict) or "ErrorCode" not in section:
            continue
        code = section["ErrorCode"]
        if type(code) not in (int, str) or code == "":
            return {**result, "state": "invalid_reply"}
        if code not in (0, "0"):
            return {**result, "state": "rejected", "vendor_error_code": code}
        acknowledged = True
    if not acknowledged:
        return {**result, "state": "unconfirmed", "reason": "missing_result"}
    return {**result, "state": "acknowledged"}


def _send_lights(native, front: bool, rear: bool) -> dict:
    try:
        reply = native.request(1101, 2, {"Front": int(front), "Back": int(rear)})
    except TimeoutError:
        result = {"state": "unconfirmed", "reason": "reply_timeout"}
    except OSError:
        result = {"state": "unconfirmed", "reason": "transport_error"}
    except ValueError:
        result = {"state": "invalid_reply"}
    else:
        result = _light_reply(reply)
    return {
        **result,
        "requested_front": front,
        "requested_rear": rear,
        "physical_state_confirmed": False,
    }


def _light_switch_prop(description: str) -> dict:
    return {
        "type": "string",
        "enum": list(LIGHT_SWITCHES),
        "default": "off",
        "description": description,
    }


class M20LightsPlugin:
    def __init__(self, nodes): self.nodes = nodes

    def get_tool(self):
        return tool("lights", "actuator", "Lynx M20 front and rear lights control", {
            "type": "object",
            "properties": {
                "front": _light_switch_prop("Front lamp: on or off"),
                "rear": _light_switch_prop("Rear lamp: on or off"),
            },
            "required": ["front", "rear"],
        })

    def start(self): pass
    def stop(self): pass

    def dispatch(self, action, args):
        if action in ("start", "info"): return {"state": "ready"}
        if action == "stop": return {"state": "idle"}
        if action != "lights":
            raise ValueError(f"Unsupported lights action: {action}")
        front, rear = args.get("front"), args.get("rear")
        if (
            not isinstance(front, str)
            or front not in LIGHT_SWITCHES
            or not isinstance(rear, str)
            or rear not in LIGHT_SWITCHES
        ):
            raise ValueError("front and rear must each be 'on' or 'off'")
        return _send_lights(self.nodes.native, LIGHT_SWITCHES[front], LIGHT_SWITCHES[rear])


class M20DevicePlugin:
    def __init__(self, nodes): self.nodes = nodes
    def get_tool(self):
        return tool("device", "actuator", "山猫 M20 使用模式和休眠管理", action_schema(
            {
                "mode": (["mode"], "切换常规、导航或辅助模式"),
                "sleep": ([], "进入休眠；仅趴下且处于常规/辅助模式时允许"),
                "wake": ([], "退出休眠"),
                "auto_sleep": (["enabled"], "配置 5 到 30 分钟自动休眠"),
                "sleep_status": ([], "查询休眠状态"),
            },
            {
                "mode": {"type": "string", "enum": ["normal", "navigation", "assist"]},
                "enabled": {"type": "boolean"}, "minutes": {"type": "integer", "minimum": 5, "maximum": 30},
            },
        ))
    def start(self): pass
    def stop(self): pass
    def dispatch(self, action, args):
        if action in ("start", "info"): return {"state": "ready"}
        if action == "stop": return {"state": "idle"}
        if action == "mode": return self.nodes.native.request(1101, 5, {"Mode": {"normal": 0, "navigation": 1, "assist": 2}[args["mode"]]})
        if action == "sleep": return self.nodes.native.request(1101, 6, {"Sleep": True})
        if action == "wake": return self.nodes.native.request(1101, 6, {"Sleep": False})
        if action == "sleep_status": return self.nodes.native.request(1101, 7)
        if action != "auto_sleep":
            raise ValueError(f"Unsupported device action: {action}")
        items = {"Auto": bool(args["enabled"])}
        if items["Auto"]: items.update({"Sleep": False, "Time": int(args.get("minutes", 5))})
        return self.nodes.native.request(1101, 6, items)


class M20ProNavigationPlugin:
    def __init__(self, nodes): self.nodes = nodes
    def get_tool(self):
        return tool("navigation", "actuator", "仅 M20 Pro：原生单点导航、取消、状态与定位初始化", action_schema(
            {"goal": (["x", "y", "yaw"], "下发单点导航"), "cancel": ([], "取消任务"), "status": ([], "查询任务状态"), "localize": (["x", "y", "yaw"], "初始化定位")},
            {"x": {"type": "number"}, "y": {"type": "number"}, "z": {"type": "number"}, "yaw": {"type": "number"}, "point_type": {"type": "integer"}, "gait": {"type": "string", "enum": ["agile_flat", "agile_stairs"]}, "speed": {"type": "integer", "minimum": 0, "maximum": 2}, "reverse": {"type": "boolean"}, "avoid_obstacles": {"type": "boolean"}, "autonomous": {"type": "boolean"}},
        ))
    def start(self): pass
    def stop(self): pass
    def dispatch(self, action, args):
        if action in ("start", "info"): return {"state": "ready"}
        if action == "stop": return {"state": "idle"}
        if action == "cancel": return self.nodes.native.request(1004, 1)
        if action == "status": return self.nodes.native.request(1007, 1)
        if action == "localize": return self.nodes.native.request(2101, 1, {"PosX": args["x"], "PosY": args["y"], "PosZ": args.get("z", 0), "Yaw": args["yaw"]})
        if action != "goal":
            raise ValueError(f"Unsupported navigation action: {action}")
        items = {"Value": 0, "MapID": 0, "PosX": args["x"], "PosY": args["y"], "PosZ": args.get("z", 0), "AngleYaw": args["yaw"], "PointInfo": args.get("point_type", 1), "Gait": GAITS[args.get("gait", "agile_flat")], "Speed": args.get("speed", 0), "Manner": int(bool(args.get("reverse", False))), "ObsMode": 0 if args.get("avoid_obstacles", True) else 1, "NavMode": int(bool(args.get("autonomous", True)))}
        return self.nodes.native.request(1003, 1, items)


def build_plugins(config, namespace, ros2):
    config = dict(config)
    config["model_variant"] = resolve_model_variant(config)
    nodes = M20Nodes(config, namespace, ros2)
    plugins = [M20StatePlugin(nodes), M20MotionPlugin(nodes), M20MotionEventsPlugin(nodes), M20ChargePlugin(nodes), M20DevicePlugin(nodes), M20LightsPlugin(nodes)]
    if nodes.is_pro: plugins.append(M20ProNavigationPlugin(nodes))
    try:
        if config.get("battery", {}).get("enabled", True) is True:
            from deep_robotics.lynx_m20.battery_plugin import M20BatteryPlugin

            battery = M20BatteryPlugin(nodes, config, namespace)
            battery.prepare_publisher()
            plugins.append(battery)
        nodes.core.start()
        ros2.executor_robot.add_node(nodes.robot)
    except BaseException:
        # No native heartbeat or motion command has been started yet.
        nodes.close(stop_motion=False)
        raise
    return plugins
