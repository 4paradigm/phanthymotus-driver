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

from basic_server import NAVIGATION_GOAL, BasicServerClient
from common.vendor_runtime import action_schema, jsonable, tool
from m20_model import JOINT_DIRECTIONS, JOINT_NAMES, JOINT_OFFSETS, kinematic_urdf, ordered_joints


GAITS = {"basic": 0x1001, "standard_stairs": 0x1003, "agile_flat": 0x3002, "agile_stairs": 0x3003}
MOTION_STATES = {"idle": 0, "stand": 1, "soft_estop": 2, "damping": 3, "lie": 4, "rl_control": 17}
STREAM_STALE_AFTER_S = 3.0
MAX_LIDAR_POINTS = 10000
LIDAR_CARDS = ("lidar", "lidar_rear")


def _state_json_value(value):
    if isinstance(value, dict):
        return {key: _state_json_value(item) for key, item in value.items()}
    if isinstance(value, list):
        return [_state_json_value(item) for item in value]
    return None if isinstance(value, float) and not math.isfinite(value) else value


def _joint_frame(value):
    data = value.get("data") if isinstance(value, dict) else None
    entries = data.get("joints_data") if isinstance(data, dict) else None
    if not isinstance(entries, list) or not entries:
        raise ValueError("missing joints_data")
    joints = []
    for index, raw in enumerate(ordered_joints(entries)):
        direction = JOINT_DIRECTIONS[index]
        name = JOINT_NAMES[index]
        joint = {"idx": index, "name": name, "q": None}
        position = raw.get("position")
        if type(position) in (int, float) and math.isfinite(position):
            angle = direction * position + JOINT_OFFSETS[index]
            joint["q"] = angle if name.endswith("_wheel_joint") else math.remainder(angle, math.tau)
        for field, source in (("dq", "velocity"), ("tau", "torque"), ("temperature", "motion_temp")):
            reading = raw.get(source)
            if type(reading) in (int, float) and math.isfinite(reading):
                joint[field] = reading if field == "temperature" else direction * reading
        joints.append(joint)
    return {"format": "sensor/skeleton", "joint_count": len(joints), "joints": joints}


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
        self._publish_errors = {}
        self._joint_invalid = False
        self._joint_drops = 0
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
        # Internal feedback for state and motion events.
        motion_topic = topics.get("motion_info", "/MOTION_INFO")
        self.streams["motion_info"] = {"robot_topic": motion_topic, "topic": None}
        self.robot.create_subscription(MotionInfo, motion_topic, self._callback("motion_info", None), 20)
        streams = [
            ("imu", Imu, "/IMU", "data/json", 50),
            ("lidar", PointCloud2, "/LIDAR/POINTS", "sensor/pointcloud", 2),
            ("lidar_rear", PointCloud2, "/LIDAR/POINTS2", "sensor/pointcloud", 2),
            ("hard_estop", StdMsgInt32, "/HES_STATUS", "data/json", 10),
            ("charge_status", StdStatus, "/CHARGE_STATUS", "data/json", 10),
            ("gps", NavSat, "/GPS", "data/json", 10),
            ("joints", JointsData, "/JOINTS_DATA", "sensor/skeleton", 20),
        ]
        if self.is_pro:
            streams.append(("odometry", Odometry, "/ODOM", "data/odometry", 10))
        for key, msg_type, default, fmt, depth in streams:
            robot_topic = topics.get(key, default)
            path = "state/joints" if key == "joints" else key
            core_topic = f"/{namespace}/lynx_m20/{path}"
            self.streams[key] = {"robot_topic": robot_topic, "topic": core_topic, "format": fmt}
            if msg_type is PointCloud2:
                pub = self.core.create_publisher(UInt8MultiArray, core_topic, 1)
                callback = self._lidar_callback(key, pub, UInt8MultiArray, reject_combined=self.is_pro)
                qos = QoSProfile(depth=depth, reliability=ReliabilityPolicy.BEST_EFFORT)
                self.robot.create_subscription(msg_type, robot_topic, callback, qos)
                continue
            as_json = fmt in ("data/json", "sensor/skeleton")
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

    def _publish_json(self, key, publisher, string_type, value):
        # Serialization and enqueue can fail before the DDS worker sees a sample.
        try:
            payload = json.dumps(value, ensure_ascii=False, allow_nan=False, separators=(",", ":"))
            publisher.publish(string_type(data=payload))
        except Exception as exc:
            with self.lock:
                self._publish_errors[key] = str(exc) or type(exc).__name__
            if key == "joints":
                self._log_joint_drop(exc)
            return
        with self.lock:
            self._publish_errors.pop(key, None)

    def _log_joint_drop(self, exc):
        self._joint_drops += 1
        if self._joint_drops == 1 or self._joint_drops % 100 == 0:
            print(f"[lynx-m20] dropped joints frame count={self._joint_drops} error={type(exc).__name__}", flush=True)

    def _publish_skeleton(self, msg, publisher, string_type, received_at):
        try:
            value = self._record_stream("joints", jsonable(msg), received_at)
            frame = _joint_frame(value)
            if not any(joint["q"] is not None for joint in frame["joints"]):
                raise ValueError("no usable joint positions")
        except Exception as exc:
            self._log_joint_drop(exc)
            with self.lock:
                self._joint_invalid = True
                self._publish_errors.pop("joints", None)
            return
        with self.lock:
            self._joint_invalid = False
        self._publish_json("joints", publisher, string_type, frame)

    def _callback(self, key, publisher, *, as_json=False, string_type=None):
        def callback(msg):
            received_at = time.monotonic()
            if key == "joints":
                return self._publish_skeleton(msg, publisher, string_type, received_at)
            value = jsonable(msg)
            if key == "motion_info":
                header = value.get("header", {})
                if not any(header.get("stamp", {}).values()):
                    header.pop("stamp", None)
                    if not header.get("frame_id"):
                        value.pop("header", None)
                    value.update(timestamp=time.time(), stamp_source="received")
            value = self._record_stream(key, value, received_at)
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
            elif as_json:
                self._publish_json(key, publisher, string_type, value)
            else:
                publisher.publish(msg)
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

    def motion_summary(self):
        with self.lock:
            info = self.values.get("motion_info", {})
        data = info.get("data", {}) if isinstance(info, dict) else {}
        return {
            "state": data.get("motion_state", {}).get("state"),
            "gait": data.get("gait_state", {}).get("gait"),
            "vel_x": data.get("vel_x"), "vel_y": data.get("vel_y"), "vel_yaw": data.get("vel_yaw"),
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
        failure = errors.get(self.streams[key]["topic"]) or self._publish_errors.get(key)
        if failure:
            state = "publish_error"
        elif key in LIDAR_CARDS and self.values.get(key, {}).get("error"):
            state = "invalid"
        elif key == "joints" and self._joint_invalid:
            state = "invalid"
        elif age is None:
            state = "waiting"
        elif age >= STREAM_STALE_AFTER_S:
            state = "last_known" if key in ("hard_estop", "charge_status", "gps") else "stale"
        result = dict(robot_topic=self.streams[key]["robot_topic"], state=state,
                      age_s=None if age is None else round(age, 3))
        if failure:
            result["error"] = failure
        return result

    def lidar_status(self, key):
        errors = self.core.errors()
        with self.lock:
            status = {**self.values.get(key, {}), **self._stream_status(key, time.monotonic(), errors)}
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
    LIFECYCLE_STATES = {"info": "ready", "start": "running", "stop": "idle"}

    def __init__(self, nodes):
        self.nodes = nodes
        self.streams = {key: stream for key, stream in nodes.streams.items() if stream["topic"]}

    def _topic_out(self, name):
        if name == "state":
            return self.nodes.state_output
        item = self.streams.get(name) or self.nodes.rtsp_streams.get(name)
        if item:
            return [{"topic": item.get("topic") or item["url"], "format": item["format"]}]

    def get_tools(self):
        result = [tool("state", "sensor", "山猫 M20 ROS 2 与 basic_server 聚合状态", topic_out=self._topic_out("state"))]
        result.extend(tool(key, "sensor", f"山猫 M20 {key} 数据流", topic_out=self._topic_out(key)) for key in self.streams)
        result.extend(tool(key, "sensor", f"山猫 M20 {key} RTSP 视频流", topic_out=self._topic_out(key)) for key in self.nodes.rtsp_streams)
        result.extend([
            tool("native_motion_status", "sensor", "查询运控与 16 关节状态（Type=1002 Cmd=4）"),
            tool("native_device_status", "sensor", "查询双电池、温度和相机状态（Type=1002 Cmd=5）；不含可用的灯光回读"),
            tool("native_basic_status", "sensor", "查询运动、步态、模式、充电和休眠状态（Type=1002 Cmd=6）"),
            tool("model", "resource", "云深处山猫 M20 关节骨架模型"),
        ])
        return result
    def start(self): self.nodes.native.start()
    def stop(self): self.nodes.close()
    def dispatch(self, action, args):
        name = args.get("_tool_name")
        if name == "model": return {"urdf": kinematic_urdf()}
        native_queries = {"native_motion_status": 4, "native_device_status": 5, "native_basic_status": 6}
        if name in native_queries:
            if action in ("info", "start"): return {"state": "ready"}
            if action == "stop": return {"state": "idle"}
            return self.nodes.native.request(1002, native_queries[name])
        if name != "state" and name not in self.streams and name not in self.nodes.rtsp_streams:
            return None
        if state := self.LIFECYCLE_STATES.get(action):
            return {"state": state, "topic_out": self._topic_out(name)}
        if name == "state": return self.nodes.snapshot()
        if name in LIDAR_CARDS: return {**self.streams[name], **self.nodes.lidar_status(name)}
        if name in self.streams: return {"state": "running", **self.streams[name]}
        if name in self.nodes.rtsp_streams: return {"state": "ready", **self.nodes.rtsp_streams[name]}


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


NAV_ACTIONS = {
    "status": ([], "查询导航状态（只读）"),
    "pose": ([], "获取当前坐标"),
    "goal": (["x", "y", "yaw", "map_id", "confirm"], "下发单点导航"),
    "cancel": ([], "取消当前导航"),
    "localize": (["x", "y", "z", "yaw", "confirm"], "初始化定位"),
}
NAV_REQUESTS = {
    "goal": NAVIGATION_GOAL,
    "cancel": (1004, 1),
    "status": (1007, 1),
    "pose": (1007, 2),
    "localize": (2101, 1),
}
NAV_STATES = {
    0: ("idle", "空闲"),
    1: ("leaving_dock", "正在退出充电桩"),
    2: ("preparing", "正在准备导航"),
    3: ("navigating", "正在导航"),
    4: ("completed", "导航完成"),
    5: ("entering_dock", "正在进入充电桩"),
    255: ("paused", "已暂停"),
}
NAV_TERMINAL_RESULTS = {
    0x2300: ("completed", "导航完成"),
    0x2302: ("cancelled", "导航已取消"),
}
NAV_TASK_ERRORS = {
    0x8605: "到点超时",
    0xA301: "运动状态异常",
    0xA302: "电量不足",
    0xA303: "电机过温",
    0xA305: "雷达数据异常",
    0xA313: "定位异常",
    0xA314: "地形图异常",
    0xA349: "切换地图失败",
    0xA34B: "持续遇障停车",
    0xA34C: "局部导航规划失败",
}


def _navigation_number(value: object) -> int | None:
    """Read a vendor code as an integer, accepting decimal and 0x strings."""
    if isinstance(value, str):
        raw = value.strip()
        try:
            value = int(raw, 16 if raw.lower().startswith("0x") else 10)
        except ValueError:
            return None
    return value if type(value) is int and 0 <= value <= 0xFFFFFFFF else None


def _finite_navigation_coordinates(values) -> bool:
    try:
        return all(
            type(value) in (int, float) and math.isfinite(value) for value in values
        )
    except OverflowError:
        return False


def _navigation_pose_reply(fields: dict) -> dict:
    # The documented 1007/2 pose reply may omit ErrorCode.
    if "ErrorCode" in fields:
        error = _navigation_number(fields["ErrorCode"])
        if error is None:
            return {
                "state": "unconfirmed",
                "reason": "invalid_reply",
                "message": "无法识别坐标应答的错误码，请重新获取坐标。",
            }
        if error != 0:
            return {
                "state": "rejected",
                "vendor_error_code": error,
                "message": f"设备拒绝坐标查询，错误码 0x{error:04X}。",
            }

    location = _navigation_number(fields.get("Location"))
    if location == 1:
        return {
            "state": "unavailable",
            "reason": "localization_lost",
            "message": "机器人定位已丢失，定位恢复后再获取坐标。",
        }
    if location != 0:
        return {
            "state": "unavailable",
            "reason": "unknown_localization",
            "message": "当前定位状态未知，请核对原厂定位状态。",
        }

    x, y, yaw = fields.get("PosX"), fields.get("PosY"), fields.get("Yaw")
    if not _finite_navigation_coordinates((x, y, yaw)):
        return {
            "state": "unconfirmed",
            "reason": "invalid_pose",
            "message": "设备未返回完整有效的 x、y 和 yaw，请重新获取坐标。",
        }
    return {
        "state": "reported",
        "message": "已读取当前地图坐标。x、y 的单位为米，yaw 的单位为弧度。",
        "x": x,
        "y": y,
        "yaw": yaw,
        "yaw_unit": "rad",
    }


def _navigation_reply(
    action: str, reply: object, target_value: int | None = None
) -> dict:
    result = {"state": "unconfirmed", "message": "", "action": action}
    if action in ("goal", "status"):
        result.update(task_state="unknown", arrival_confirmed=False)

    if isinstance(reply, dict) and reply.get("state") == "disabled":
        return {**result, "state": "disabled", "message": "请先启用 basic_server。"}

    body = reply.get("PatrolDevice") if isinstance(reply, dict) else None
    fields = body.get("Items") if isinstance(body, dict) else None
    if isinstance(body, dict) and action != "pose":
        result["PatrolDevice"] = body
    if (
        not isinstance(fields, dict)
        or type(body.get("Type")) is not int
        or type(body.get("Command")) is not int
        or (body["Type"], body["Command"]) != NAV_REQUESTS[action]
    ):
        return {
            **result,
            "reason": "invalid_reply",
            "message": (
                "坐标应答格式异常，请重新获取坐标。"
                if action == "pose"
                else "设备应答格式异常，请核对导航状态。"
            ),
        }

    if action == "pose":
        return {"action": action, **_navigation_pose_reply(fields)}

    error = _navigation_number(fields.get("ErrorCode"))
    result["vendor_error_code"] = error

    if action in ("cancel", "localize"):
        if error == 0:
            message = {
                "cancel": "设备已应答取消请求，请查询导航状态并确认机器人停止。",
                "localize": "设备已应答定位初始化请求，请核对定位是否收敛。",
            }[action]
            return {**result, "state": "acknowledged", "message": message}
        if error is not None:
            return {
                **result,
                "state": "rejected",
                "message": f"设备拒绝操作，错误码 0x{error:04X}。",
            }
        return {
            **result,
            "reason": "missing_result",
            "message": "设备未返回有效结果，请核对实际状态。",
        }

    status = _navigation_number(fields.get("Status"))
    target = _navigation_number(fields.get("Value"))
    result.update(status_code=status, target_value=target)
    if (
        action == "goal"
        and target != target_value
        and ("Value" in fields or error in NAV_TERMINAL_RESULTS or status == 4)
    ):
        return {
            **result,
            "reason": "target_mismatch",
            "message": "回执目标点编号不匹配，请查询导航状态。",
        }

    if error in NAV_TERMINAL_RESULTS:
        task_state, label = NAV_TERMINAL_RESULTS[error]
    elif error == 0 and status in NAV_STATES:
        task_state, label = NAV_STATES[status]
    elif error in NAV_TASK_ERRORS:
        task_state, label = "failed", NAV_TASK_ERRORS[error]
    elif error not in (None, 0, 0x000C):
        label = {0xA328: "当前不在导航模式", 0xA341: "已有导航任务正在执行"}.get(
            error, "设备拒绝操作"
        )
        return {
            **result,
            "state": "rejected",
            "message": f"{label}，错误码 0x{error:04X}。",
        }
    elif action == "goal" and error == 0 and "Status" not in fields:
        return {
            **result,
            "state": "acknowledged",
            "message": "设备已应答导航请求，请查询任务状态。",
        }
    else:
        return {
            **result,
            "reason": "unrecognized_status",
            "message": "设备未返回可识别的导航状态，请重新查询。",
        }

    message = f"设备报告{label}。"
    if task_state == "failed":
        message = f"设备报告导航失败（0x{error:04X}），{label}。"
    if action == "goal" and task_state not in ("completed", "cancelled", "failed"):
        message += "请查询任务状态。"
    return {**result, "state": "reported", "task_state": task_state, "message": message}


class M20ProNavigationPlugin:
    def __init__(self, nodes):
        self.nodes = nodes

    def get_tool(self):
        schema = action_schema(
            NAV_ACTIONS,
            {
                "x": {"type": "number", "description": "地图 X 坐标（米）"},
                "y": {"type": "number", "description": "地图 Y 坐标（米）"},
                "z": {
                    "type": "number",
                    "default": 0,
                    "description": "地图 Z 坐标（米）",
                },
                "yaw": {"type": "number", "description": "地图朝向（弧度）"},
                "map_id": {
                    "type": "integer",
                    "minimum": 0,
                    "default": 0,
                    "description": "已确认的地图编号，留空沿用原厂默认值 0",
                },
                "point_type": {
                    "type": "integer",
                    "default": 1,
                    "description": "0 过渡点、1 任务点、3 充电点",
                },
                "gait": {
                    "type": "string",
                    "enum": ["agile_flat", "agile_stairs"],
                    "default": "agile_flat",
                },
                "speed": {
                    "type": "integer",
                    "minimum": 0,
                    "maximum": 2,
                    "description": "0 常速、1 低速、2 高速。自主导航只支持低速。",
                },
                "reverse": {"type": "boolean", "default": False},
                "avoid_obstacles": {"type": "boolean", "default": True},
                "autonomous": {"type": "boolean", "default": True},
                "confirm": {
                    "type": "boolean",
                    "enum": [False, True],
                    "default": False,
                    "oneOf": [
                        {"const": False, "title": "暂不执行"},
                        {"const": True, "title": "确认执行"},
                    ],
                    "description": "确认实际位姿或目标、当前地图及现场条件后再执行",
                },
            },
        )
        schema["properties"]["action"].update(
            default="status",
            oneOf=[
                {"const": key, "title": label}
                for key, (_, label) in NAV_ACTIONS.items()
            ],
        )
        for action in ("status", "pose"):
            schema["x-action-params"][action]["readOnly"] = True
        return tool(
            "navigation",
            "actuator",
            "山猫 M20 Pro 单点导航、任务反馈、地图位姿查询与定位初始化",
            schema,
        )

    def start(self):
        pass

    def stop(self):
        pass

    def dispatch(self, action, args):
        if action in ("start", "info"):
            return {"state": "ready"}
        if action == "stop":
            return {"state": "idle"}
        if action not in NAV_REQUESTS:
            raise ValueError(f"Unsupported navigation action: {action}")
        if action in ("status", "pose", "cancel"):
            return self._request(action)

        values = (args.get("x"), args.get("y"), args.get("z", 0), args.get("yaw"))
        if not _finite_navigation_coordinates(values):
            return {
                "state": "error",
                "error": "invalid_pose",
                "message": "请填写有限数值的地图坐标和朝向。",
            }
        if args.get("confirm") is not True:
            return {
                "state": "confirmation_required",
                "message": "请先核对地图、位姿和现场条件，再选择确认执行。",
            }

        x, y, z, yaw = values
        if action == "localize":
            return self._request(action, {"PosX": x, "PosY": y, "PosZ": z, "Yaw": yaw})

        map_id = args.get("map_id", 0)
        if type(map_id) is not int or map_id < 0:
            return {
                "state": "error",
                "error": "invalid_map_id",
                "message": "地图编号必须为非负整数。",
            }
        reverse = args.get("reverse", False)
        obstacles = args.get("avoid_obstacles", True)
        autonomous = args.get("autonomous", True)
        speed = args.get("speed", 1 if autonomous is True else 0)
        point_type = args.get("point_type", 1)
        gait = args.get("gait", "agile_flat")
        if (
            not all(type(value) is bool for value in (reverse, obstacles, autonomous))
            or type(speed) is not int
            or speed not in (0, 1, 2)
            or type(point_type) is not int
            or point_type not in (0, 1, 3)
            or gait not in ("agile_flat", "agile_stairs")
        ):
            return {
                "state": "error",
                "error": "invalid_goal_options",
                "message": "请核对步态、速度、点位类型和开关参数。",
            }
        if autonomous and (speed != 1 or gait != "agile_flat"):
            return {
                "state": "error",
                "error": "invalid_goal_options",
                "message": "自主导航仅支持平地敏捷步态和低速。",
            }
        items = {
            "Value": 0,
            "MapID": map_id,
            "PosX": x,
            "PosY": y,
            "PosZ": z,
            "AngleYaw": yaw,
            "PointInfo": point_type,
            "Gait": GAITS[gait],
            "Speed": speed,
            "Manner": int(reverse),
            "ObsMode": int(not obstacles),
            "NavMode": int(autonomous),
        }
        result = self._request(action, items)
        result["requested_target"] = {
            "map_id": map_id,
            "x": x,
            "y": y,
            "z": z,
            "yaw": yaw,
        }
        return result

    def _request(self, action: str, items: dict | None = None) -> dict:
        native = self.nodes.native
        try:
            if action == "goal":
                reply = native.submit_navigation_goal(items)
                if reply["state"] == "submitted":
                    return {
                        **reply,
                        "message": "目标已发送。可查询状态或取消当前导航。",
                        "action": action,
                        "task_state": "unknown",
                        "arrival_confirmed": False,
                    }
            else:
                request = NAV_REQUESTS[action]
                reply = (
                    native.request(*request)
                    if items is None
                    else native.request(*request, items)
                )
            result = _navigation_reply(action, _state_json_value(reply))
        except TimeoutError:
            message = {
                "goal": "下发导航目标超时，请查询任务状态后再操作。",
                "pose": "获取当前坐标超时，请重新查询。",
            }.get(action, "等待设备回执超时，请查询任务状态。")
            result = {
                "state": "unconfirmed",
                "reason": "send_timeout" if action == "goal" else "reply_timeout",
                "message": message,
            }
        except OSError:
            result = {
                "state": "unconfirmed",
                "reason": "transport_error",
                "message": "与机器人控制服务通信失败，请检查连接并核对状态。",
            }
        except (ValueError, RecursionError):
            result = {
                "state": "unconfirmed",
                "reason": "invalid_reply",
                "message": (
                    "无法读取设备位姿，请重新获取坐标。"
                    if action == "pose"
                    else "无法处理设备报文，请查询任务状态。"
                ),
            }

        result.setdefault("action", action)
        if action in ("goal", "status"):
            result.setdefault("task_state", "unknown")
            result.setdefault("arrival_confirmed", False)
        if action == "status":
            last_goal = native.navigation_goal_feedback()
            if last_goal is not None:
                receipt = {
                    key: last_goal[key]
                    for key in ("request_id", "target_value", "reply_state")
                }
                if last_goal["reply_state"] == "received":
                    receipt["result"] = _navigation_reply(
                        "goal",
                        _state_json_value(last_goal["reply"]),
                        last_goal["target_value"],
                    )
                result["last_goal"] = receipt
        return result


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
