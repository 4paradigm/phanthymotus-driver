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
MOTION_STATE_NAMES = {code: name for name, code in MOTION_STATES.items()}
STREAM_STALE_AFTER_S = 3.0
MAX_LIDAR_POINTS = 10000
LIDAR_CARDS = ("lidar", "lidar_rear")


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
        from rclpy.qos import QoSProfile, ReliabilityPolicy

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
        self.streams = {}
        self.frame_id = 0
        self.native_velocity_command = 25
        self._motion_condition = threading.Condition(threading.Lock())
        self._motion_command = None
        self._motion_shutdown = False
        self.motion_event_topic = f"/{namespace}/lynx_m20/motion_events"
        self.motion_event_pub = self.core.create_publisher(String, self.motion_event_topic, 50)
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
            payload = json.dumps(self.snapshot(), ensure_ascii=False, allow_nan=False)
            publisher.publish(string_type(data=payload))
        self.robot.create_timer(1.0, publish)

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
            if key == "motion_info":
                data = value.get("data", {}) if isinstance(value, dict) else {}
                motion_state = data.get("motion_state", {}).get("state")
                gait = data.get("gait_state", {}).get("gait")
                if motion_state is not None and motion_state != self._last_motion_state:
                    previous = self._last_motion_state
                    self._last_motion_state = motion_state
                    self.publish_motion_event("motion_state_changed", previous=previous, current=motion_state, confirmed=True)
                if gait is not None and gait != self._last_gait:
                    previous = self._last_gait
                    self._last_gait = gait
                    self.publish_motion_event("gait_changed", previous=previous, current=gait, confirmed=True)
        return callback

    def publish_motion_event(self, event: str, **data) -> dict:
        from std_msgs.msg import String
        with self._event_lock:
            self._motion_event_seq += 1
            sequence = self._motion_event_seq
        payload = {"event": event, "seq": sequence, "timestamp": time.time(), **data}
        msg = String(); msg.data = json.dumps(payload, ensure_ascii=False)
        self.motion_event_pub.publish(msg)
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

    def motion_active(self):
        with self._motion_condition:
            return self._active_motion is not None

    def motion_summary(self):
        with self.lock:
            info = self.values.get("motion_info", {})
            received_at = self._received_at.get("motion_info")
        data = info.get("data", {}) if isinstance(info, dict) else {}
        age_s = max(0.0, time.monotonic() - received_at) if received_at is not None else None
        return {
            "state": data.get("motion_state", {}).get("state"),
            "gait": data.get("gait_state", {}).get("gait"),
            "vel_x": data.get("vel_x"), "vel_y": data.get("vel_y"), "vel_yaw": data.get("vel_yaw"),
            "age_s": None if age_s is None else round(age_s, 3),
            "fresh": age_s is not None and age_s <= STREAM_STALE_AFTER_S,
        }

    def snapshot(self):
        errors = self.core.errors()
        with self.lock:
            now = time.monotonic()
            values = dict(self.values, stream_status={key: self._stream_status(key, now, errors) for key in self.streams})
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
            state = "last_known" if key in ("hard_estop", "charge_status", "gps") else "stale"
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
    def __init__(self, nodes, loco):
        self.nodes = nodes
        self.loco = loco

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
            if action in ("stand", "lie", "gait", "axis", "velocity"):
                return self.loco.run_motion(self._dispatch, action, args)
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
                            self.loco.run_motion(self.nodes.publish_motion_state, 17)
                            return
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
            "山猫 M20 运动生命周期事件：动作请求/接受、真实状态和步态变化、运动开始/更新/停止、定时结束及命令失败",
            topic_out=[{"topic": self.nodes.motion_event_topic, "format": "data/json"}],
        )
    def start(self): pass
    def stop(self): pass
    def dispatch(self, action, args):
        if action == "stop":
            # The bundle owns the shared audit publisher, not an individual Canvas.
            return {"state": "idle"}
        return {"state": "ready" if action == "info" else "running",
                "topic": self.nodes.motion_event_topic, "format": "data/json"}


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
DEVICE_MODES = {"normal": 0, "navigation": 1, "assist": 2}
MODE_NAMES = {code: name for name, code in DEVICE_MODES.items()}
AUTO_SLEEP_MIN_MINUTES = 5
AUTO_SLEEP_MAX_MINUTES = 30
LOCO_CONFIRM_MAX_WAIT_S = 15.0
LOCO_MOVING_EPS = 0.05


def _native_reply(reply: object) -> dict:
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


def _send_native_command(native, cmd_type: int, command: int, items: dict | None = None) -> dict:
    try:
        reply = native.request(cmd_type, command, items)
    except TimeoutError:
        return {"state": "unconfirmed", "reason": "reply_timeout"}
    except OSError:
        return {"state": "unconfirmed", "reason": "transport_error"}
    except ValueError:
        return {"state": "invalid_reply"}
    return _native_reply(reply)


def _send_lights(native, front: bool, rear: bool) -> dict:
    result = _send_native_command(native, 1101, 2, {"Front": int(front), "Back": int(rear)})
    return {
        **result,
        "requested_front": front,
        "requested_rear": rear,
        "physical_state_confirmed": False,
    }


def _parse_flag(value: object) -> bool | None:
    if isinstance(value, bool):
        return value
    if type(value) is int and value in (0, 1):
        return bool(value)
    return None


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


MODE_LABELS = {"normal": "常规模式", "navigation": "导航模式", "assist": "辅助模式"}
DEVICE_ACTIONS = {
    "check": ([], "检查休眠条件（只读）"),
    "mode": (["mode", "confirm"], "切换使用模式"),
    "sleep_status": (["clear_pending"], "查询休眠状态"),
    "sleep": (["confirm", "wait_confirm_s"], "进入休眠"),
    "wake": (["confirm", "wait_confirm_s"], "唤醒机器人"),
    "auto_sleep": (["enabled", "minutes", "confirm", "wait_confirm_s"], "设置自动休眠"),
}


def _device_choices(labels: dict, description: str) -> dict:
    # Canvas uses the first option initially and submits the original enum value.
    default = next(iter(labels))
    return {
        "type": "boolean" if isinstance(default, bool) else "string",
        "description": description,
        "enum": list(labels),
        "default": default,
        "oneOf": [{"const": key, "title": title} for key, title in labels.items()],
    }


def _reply_message(label: str, result: dict) -> str:
    state = result["state"]
    if state == "acknowledged":
        return f"控制服务已应答「{label}」。"
    if state == "rejected":
        return f"控制服务拒绝了「{label}」，错误码 {result['vendor_error_code']}。"
    if state == "disabled":
        return f"未启用 basic_server，未发送「{label}」。"
    reason = {
        "reply_timeout": "应答超时",
        "transport_error": "通信异常",
        "missing_result": "未返回执行结果",
    }.get(result.get("reason") if state == "unconfirmed" else None, "应答格式异常")
    return f"「{label}」{reason}，请先核实状态，避免重复操作。"


def _valid_auto_sleep_minutes(value: object, *, enabled: bool | None = True) -> bool:
    return type(value) is int and (
        AUTO_SLEEP_MIN_MINUTES <= value <= AUTO_SLEEP_MAX_MINUTES or (enabled is False and value == 0)
    )


def _sleep_summary(
    sleep: bool | None, auto_sleep: bool | None, minutes: int | None
) -> str:
    posture = {True: "休眠中", False: "已唤醒", None: "休眠状态未知"}[sleep]
    setting = {True: "已开启", False: "已关闭", None: "状态未知"}[auto_sleep]
    if auto_sleep and minutes is not None:
        setting = f"已开启（{minutes} 分钟）"
    return f"{posture}，自动休眠{setting}。"


def _device_write_reply(result: dict, message: str, *, physical_state_confirmed=False, **fields) -> dict:
    # Keep the operator summary above the native envelope in the Canvas result.
    response = {
        "state": result["state"],
        "message": message,
        **fields,
        "physical_state_confirmed": physical_state_confirmed,
    }
    for key, value in result.items():
        response.setdefault(key, value)
    return response


def _status_items(result: dict) -> dict | None:
    """Status reads may omit ErrorCode. Writes still require an explicit acknowledgement."""
    state = result["state"]
    if state == "acknowledged" or (state == "unconfirmed" and result["reason"] == "missing_result"):
        items = result["PatrolDevice"].get("Items")
        return items if isinstance(items, dict) else {}
    return None


def _reported_mode(report: object) -> str | None:
    items = _status_items(_native_reply(report))
    if not items:
        return None
    basic = items.get("BasicStatus", items)
    value = basic.get("ControlUsageMode") if isinstance(basic, dict) else None
    outer = items.get("ControlUsageMode", value)
    if type(value) is not int or type(outer) is not int or outer != value:
        return None
    return MODE_NAMES.get(value)


class M20LocoPlugin:
    MODE_CONFIRM_TIMEOUT_S = 3.0
    CONFIRM_POLL_INTERVAL_S = 0.25

    def __init__(self, nodes):
        self.nodes = nodes
        self._command_lock = threading.Lock()
        self._pending_sleep = None
        self._sleeping = None
        self._last_mode = None
        self._woke_at = 0.0
        self._mode_uncertain = False

    def get_tool(self):
        schema = action_schema(
            DEVICE_ACTIONS,
            {
                "mode": _device_choices(MODE_LABELS, "底盘静止后切换，自动等待实际模式上报（最多 3 秒）"),
                "enabled": _device_choices(
                    {True: "开启自动休眠", False: "关闭自动休眠"}, "自动休眠开关"
                ),
                "minutes": {
                    "type": "integer",
                    "minimum": AUTO_SLEEP_MIN_MINUTES,
                    "maximum": AUTO_SLEEP_MAX_MINUTES,
                    "default": AUTO_SLEEP_MIN_MINUTES,
                    "description": "空闲时长（5–30 分钟），留空为 5 分钟。关闭时忽略。",
                },
                "confirm": _device_choices(
                    {False: "暂不执行", True: "确认执行所选操作"},
                    "请先确认现场安全，再切换模式、休眠、唤醒或设置自动休眠",
                ),
                "wait_confirm_s": {
                    "type": "number",
                    "minimum": 0,
                    "maximum": LOCO_CONFIRM_MAX_WAIT_S,
                    "default": 0,
                    "examples": [0, 3, 5],
                    "description": "自动轮询确认等待时长（0–15 秒）；0 或留空表示立即返回，大于 0 时自动查询 1101/7 直到核实或超时。",
                },
                "clear_pending": _device_choices(
                    {False: "仅查询", True: "核实后解除待确认限制"},
                    "仅在已核实上次指令未生效时选择解除。不会撤销设备指令。",
                ),
            },
        )
        schema["properties"]["action"] = _device_choices(
            {key: title for key, (_, title) in DEVICE_ACTIONS.items()},
            "选择要执行的操作",
        )
        schema["x-is-dangerous"] = True
        schema["x-resource"] = "base"
        return tool(
            "loco",
            "actuator",
            "山猫 M20 使用模式切换、休眠条件检查和休眠管理（不含底盘运动控制与运动遥测）",
            schema,
        )

    def start(self):
        pass

    def stop(self):
        pass

    def run_motion(self, command, *args):
        # Never queue a new movement behind a slow query or a subsequent stop.
        if not self._command_lock.acquire(blocking=False):
            return {"state": "precondition_failed", "reason": "chassis_busy",
                    "message": "底盘正在处理其他请求，本次未执行。"}
        try:
            if self._pending_sleep or self._sleeping:
                return {"state": "precondition_failed", "reason": "sleep_not_cleared",
                        "message": "请查询休眠状态，确认已唤醒后再操作。"}
            return command(*args)
        finally:
            self._command_lock.release()

    def _read_mode(self, target: str | None = None) -> str | None:
        report = self.nodes.native.read_report(
            "1002:6", after="1101:5", since=self._woke_at, max_age=STREAM_STALE_AFTER_S,
            matches=lambda payload: _reported_mode(payload) == target,
            timeout=self.MODE_CONFIRM_TIMEOUT_S if target else 0,
        )
        return _reported_mode(report)

    def _readiness_locked(self, *, mode_only=False) -> dict:
        motion = self.nodes.motion_summary()
        state = motion.get("state")
        name = (
            MOTION_STATE_NAMES.get(state, "unknown")
            if type(state) is int
            else "unknown"
        )
        age = motion.get("age_s")
        fresh = (motion.get("fresh") is True and type(age) in (int, float)
                 and 0 <= age <= STREAM_STALE_AFTER_S)
        speeds = {key: motion.get(key) for key in ("vel_x", "vel_y", "vel_yaw")}
        valid = all(type(v) in (int, float) and math.isfinite(v) for v in speeds.values())
        measured_moving = fresh and valid and any(abs(v) > LOCO_MOVING_EPS for v in speeds.values())
        motion_active = self.nodes.motion_active()
        pending = self._pending_sleep
        blockers = {}
        if pending:
            blockers[f"pending_action:{pending['action']}"] = (
                f"请先查询休眠状态，核对「{pending['label']}」的结果。"
            )
        if self.nodes.native.enabled is False:
            blockers["disabled"] = "请先启用 basic_server。"
        if motion_active:
            blockers["chassis_motion_active"] = "底盘仍在接收速度指令，请先停止运动。"
        if not fresh:
            reason = "stale_motion_feedback" if mode_only else "fresh_lying_feedback_required"
            blockers[reason] = "运动反馈缺失或已过期，请等待 /MOTION_INFO 更新后重试。"
        elif not valid:
            blockers["invalid_velocity"] = "速度反馈不完整，无法确认静止，请检查 /MOTION_INFO。"
        elif measured_moving:
            blockers["robot_moving"] = "检测到机器人仍有实测运动速度，请等待完全静止后再操作。"
        if self._sleeping:
            blockers["sleeping"] = "机器人处于休眠状态，请先唤醒并核实。"
        if mode_only:
            return {"mode_switch_ready": not blockers, "reason": next(iter(blockers), None),
                    "message": "".join(blockers.values()), **_state_json_value(speeds)}
        mode_ready = not blockers
        actual_mode = self._read_mode()
        expected_mode = "normal" if self._woke_at else self._last_mode
        uncertain = self._mode_uncertain or (expected_mode is not None and actual_mode != expected_mode)
        if uncertain:
            blockers["mode_unconfirmed"] = "模式尚未核实，请检查最新反馈后再操作。"
        elif actual_mode == "navigation":
            blockers["navigation_mode_active"] = "请先退出导航，切换至常规或辅助模式。"
        if fresh and name != "lie":
            blockers["fresh_lying_feedback_required"] = (
                "尚未确认趴下，请在现场确认机器人安全趴下后再检查。"
            )
        message = (
            "".join(blockers.values())
            or "本地休眠条件检查通过。请确认现场安全后再选择进入休眠。"
        )
        if actual_mode:
            message += f"当前上报为{MODE_LABELS[actual_mode]}。"
        return {
            "message": message,
            "mode_switch_ready": mode_ready,
            "chassis_motion_active": motion_active,
            "measured_moving": measured_moving,
            "sleep_ready": not blockers,
            "sleep_blockers": list(blockers),
            "pending_action": pending["action"] if pending else None,
            "last_mode": self._last_mode,
            "actual_mode": actual_mode,
            "mode_uncertain": uncertain,
            "motion_state": state,
            "motion_state_name": name,
            "motion_fresh": fresh,
            "motion_age_s": _state_json_value(age),
        }

    def dispatch(self, action, args):
        if action == "start":
            return {"state": "ready"}
        if action in ("info", "check"):
            with self._command_lock:
                return {"state": "ready", **self._readiness_locked()}
        if action == "stop":
            return {"state": "idle"}
        if action == "sleep_status":
            return self._sleep_status(clear_pending=args.get("clear_pending", False))
        if action not in ("mode", "sleep", "wake", "auto_sleep"):
            raise ValueError(f"Unsupported loco action: {action}")
        if args.get("confirm") is not True:
            return {
                "state": "confirmation_required",
                "message": f"尚未发送「{DEVICE_ACTIONS[action][1]}」。请核对现场安全并选择「确认执行所选操作」。",
                "action": action,
                "physical_state_confirmed": False,
            }
        if action == "mode":
            return self._set_mode(args.get("mode"))
        return self._sleep_command(action, args)

    def _navigation_idle(self):
        result = _send_native_command(self.nodes.native, 1007, 1, None)
        # 1007/1 may report completion or cancellation in ErrorCode.
        if result["state"] == "rejected":
            code = result["vendor_error_code"]
            if isinstance(code, str):
                try:
                    code = int(code, 0)
                except ValueError:
                    return False
            if code not in (0x2300, 0x2302):
                return False
        elif result["state"] != "acknowledged":
            return False
        items = result["PatrolDevice"].get("Items")
        status = items.get("Status") if isinstance(items, dict) else None
        return type(status) is int and status in (0, 4)  # idle or completed

    def _blocked_locked(self, action):
        pending = self._pending_sleep
        if pending:
            return {"state": "command_unresolved", "action": action,
                    "message": f"请先查询休眠状态，核对「{pending['label']}」的结果。",
                    "pending_action": pending["action"], "physical_state_confirmed": False}
        if action not in ("mode", "sleep"):
            return None
        mode = action == "mode"
        ready = "mode_switch_ready" if mode else "sleep_ready"
        check = self._readiness_locked(mode_only=mode)
        if check[ready] and self.nodes.is_pro:
            if not self._navigation_idle():
                return {"state": "precondition_failed", "action": action,
                        "reason": "navigation_not_idle", "physical_state_confirmed": False,
                        "message": "未确认导航空闲，请先查询导航任务状态。"}
            check = self._readiness_locked(mode_only=mode)  # Recheck after blocking TCP I/O.
        if not check[ready]:
            if not mode:
                check["reason"] = check["sleep_blockers"][0]
            return {**check, "state": "precondition_failed", "action": action,
                    "physical_state_confirmed": False}
        return None

    def _set_mode(self, mode):
        if not isinstance(mode, str) or mode not in DEVICE_MODES:
            raise ValueError("请选择常规（normal）、导航（navigation）或辅助（assist）模式。")
        with self._command_lock:
            blocked = self._blocked_locked("mode")
            if blocked:
                return {**blocked, "requested_mode": mode}
            result = _send_native_command(
                self.nodes.native, 1101, 5, {"Mode": DEVICE_MODES[mode]}
            )
            message = _reply_message(f"切换至{MODE_LABELS[mode]}", result)
            if result["state"] != "acknowledged":
                if result["state"] in ("unconfirmed", "invalid_reply"):
                    self._mode_uncertain = True
                return _device_write_reply(result, message, requested_mode=mode)

            self._last_mode = mode
            self._woke_at = 0.0
            self._mode_uncertain = False
            actual = self._read_mode(mode)
            if actual == mode:
                return _device_write_reply(
                    result, f"已核实，当前为{MODE_LABELS[mode]}。",
                    state="confirmed", write_state=result["state"], requested_mode=mode,
                    actual_mode=actual, physical_state_confirmed=True,
                )
            message += f"最新上报为{MODE_LABELS[actual]}。" if actual else "未收到有效的新模式上报。"
            return _device_write_reply(
                result, message + "请执行「检查休眠条件」查看实际模式，无需重复切换。",
                requested_mode=mode, actual_mode=actual, confirmation_timed_out=True,
            )

    @staticmethod
    def _parse_wait_confirm(args: dict) -> float:
        raw = args.get("wait_confirm_s", 0)
        if raw in (None, ""):
            return 0.0
        if type(raw) not in (int, float) or not 0 <= raw <= LOCO_CONFIRM_MAX_WAIT_S:
            raise ValueError(
                f"确认等待时长须为 0 至 {int(LOCO_CONFIRM_MAX_WAIT_S)} 之间的有限数值（秒）。"
            )
        return float(raw)

    def _sleep_command(self, action, args):
        label = DEVICE_ACTIONS[action][1]
        wait_s = self._parse_wait_confirm(args)

        if action == "auto_sleep":
            enabled = args.get("enabled")
            if not isinstance(enabled, bool):
                raise ValueError("请选择开启或关闭自动休眠（enabled 必须为布尔值）。")
            items, expected = {"Auto": enabled}, {"auto_sleep": enabled}
            label = "关闭自动休眠"
            if enabled:
                minutes = args.get("minutes")
                if minutes in (None, ""):
                    minutes = AUTO_SLEEP_MIN_MINUTES
                if not _valid_auto_sleep_minutes(minutes):
                    raise ValueError("自动休眠时长须为 5 至 30 的整数，单位为分钟。")
                items.update({"Sleep": False, "Time": minutes})
                expected.update({"sleep": False, "minutes": minutes})
                label = f"开启自动休眠（{minutes} 分钟）"
        else:
            items, expected = {"Sleep": action == "sleep"}, {"sleep": action == "sleep"}

        with self._command_lock:
            blocked = self._blocked_locked(action)
            if blocked:
                return blocked
            result = _send_native_command(self.nodes.native, 1101, 6, items)
            message = _reply_message(label, result)
            pending_token = None
            if result["state"] not in ("disabled", "rejected"):
                pending_token = {
                    "action": action,
                    "expected": expected,
                    "label": label,
                }
                self._pending_sleep = pending_token
                message += "请选择「查询休眠状态」核对结果。"
            write_reply = _device_write_reply(
                result,
                message,
                action=action,
                pending_action=action if self._pending_sleep else None,
            )

        if wait_s <= 0 or pending_token is None:
            return write_reply
        return self._await_sleep_confirmation(pending_token, write_reply, wait_s)

    def _await_sleep_confirmation(self, token: dict, write_reply: dict, wait_s: float) -> dict:
        deadline = time.perf_counter() + wait_s
        last_status = None
        while True:
            status = self._sleep_status(token=token, deadline=deadline)
            if status is None:
                return {
                    **write_reply,
                    "confirmation_timed_out": True,
                    "last_status": last_status,
                    "message": f"「{token['label']}」在 {wait_s:g} 秒内尚未核实完成，请继续查询休眠状态。",
                }
            if status["state"] in ("confirmed", "pending_cleared"):
                return {**status, "action": token["action"], "write_state": write_reply["state"]}
            last_status = status
            remaining = deadline - time.perf_counter()
            if remaining > 0:
                time.sleep(min(self.CONFIRM_POLL_INTERVAL_S, remaining))

    def _sleep_status(self, *, clear_pending=False, token=None, deadline=None):
        if type(clear_pending) is not bool:
            raise ValueError(
                "请选择仅查询或核实后解除待确认限制（clear_pending 必须为布尔值）。"
            )

        with self._command_lock:
            if token is not None:
                if self._pending_sleep is not token:
                    return token["resolution"]
                if time.perf_counter() >= deadline:
                    return None
            result = _send_native_command(self.nodes.native, 1101, 7)
            pending = self._pending_sleep
            failure = {
                "state": "status_unavailable",
                "physical_state_confirmed": False,
                "pending_action": pending["action"] if pending else None,
            }
            state = result["state"]
            if state == "disabled":
                return {**failure, "state": "disabled", "message": "未启用 basic_server，无法查询休眠状态。"}
            if state == "rejected":
                code = result["vendor_error_code"]
                return {**failure, "vendor_error_code": code, "message": f"休眠状态查询被拒绝，错误码 {code}。"}

            items = _status_items(result)
            if items is None:
                reason = result["reason"] if state == "unconfirmed" else "invalid_reply"
                message = {
                    "reply_timeout": "查询休眠状态超时，请在通信恢复后重新查询。",
                    "transport_error": "查询失败，请检查与 basic_server 的连接。",
                }.get(reason, "休眠状态应答格式异常，请重新查询。")
                return {**failure, "reason": reason, "message": message}

            # The 1101/7 reply may carry a hexadecimal Code instead of ErrorCode.
            code = items.get("Code", 0)
            if type(code) not in (int, str) or code not in (0, "0", "0x0000"):
                return {**failure, "reason": "invalid_reply", "message": "休眠状态返回码异常，请重新查询。"}
            auto = _parse_flag(items.get("Auto"))
            minutes = items.get("Time")
            observed = {
                "sleep": _parse_flag(items.get("Sleep")),
                "auto_sleep": auto,
                "minutes": minutes if _valid_auto_sleep_minutes(minutes, enabled=auto) else None,
            }
            if not pending and observed["sleep"] is None and observed["auto_sleep"] is None:
                return {**failure, "reason": "missing_status", "message": "未读到有效的休眠状态，请检查设备反馈。"}
            return self._resolve_sleep_locked(observed, clear_pending)

    def _resolve_sleep_locked(self, observed: dict, clear_pending: bool) -> dict:
        if self._sleeping and observed["sleep"] is False:
            # Waking resets the controller to normal. Discard pre-wake mode reports.
            self._woke_at = time.perf_counter()
        if observed["sleep"] is not None:
            self._sleeping = observed["sleep"]
        response = {
            "state": "status",
            "message": _sleep_summary(**observed),
            "sleep": observed["sleep"],
            "auto_sleep": observed["auto_sleep"],
            "auto_sleep_minutes": observed["minutes"],
            "physical_state_confirmed": observed["sleep"] is not None,
            "pending_action": None,
        }
        pending = self._pending_sleep
        if not pending:
            return response

        target = pending["expected"]
        label = pending["label"]
        complete = all(observed[key] is not None for key in target)
        matched = all(observed[key] == value for key, value in target.items())
        response["physical_state_confirmed"] = matched
        if matched:
            response["state"] = "confirmed"
            response["message"] = "已核实。" + response["message"]
        elif clear_pending and complete:
            response["state"] = "pending_cleared"
            response["cleared_pending_action"] = pending["action"]
            response["message"] += f"已解除「{label}」的待确认限制，未撤销原指令。"
        else:
            response["state"] = "pending_feedback"
            response["pending_action"] = pending["action"]
            if not complete:
                response["message"] += f"「{label}」所需的反馈不完整，请重新查询。"
            else:
                response["message"] += f"与「{label}」不符，请稍后重新查询。"
            return response

        pending["resolution"] = response
        self._pending_sleep = None
        return response


class M20ProNavigationPlugin:
    def __init__(self, nodes, loco):
        self.nodes = nodes
        self.loco = loco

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
        return self.loco.run_motion(self.nodes.native.request, 1003, 1, items)


def build_plugins(config, namespace, ros2):
    config = dict(config)
    config["model_variant"] = resolve_model_variant(config)
    nodes = M20Nodes(config, namespace, ros2)
    loco = M20LocoPlugin(nodes)
    plugins = [M20StatePlugin(nodes), M20MotionPlugin(nodes, loco), M20MotionEventsPlugin(nodes),
               M20ChargePlugin(nodes), loco, M20LightsPlugin(nodes)]
    if nodes.is_pro:
        plugins.append(M20ProNavigationPlugin(nodes, loco))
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
