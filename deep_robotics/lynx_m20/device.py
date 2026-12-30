#!/usr/bin/env python3
"""山猫 M20 ROS 2/Fast DDS 与 basic_server 原生协议适配层。"""

from __future__ import annotations

import json
import logging
import math
import os
import struct
import threading
import time
from array import array
from contextlib import contextmanager, nullcontext

from deep_robotics.lynx_m20.basic_server import BasicServerClient
from common.vendor_runtime import action_schema, jsonable, tool
from deep_robotics.lynx_m20.heading_hold import HeadingHold
from deep_robotics.lynx_m20.heading_hold_plugin import HeadingHoldPlugin
from deep_robotics.lynx_m20.m20_model import JOINT_DIRECTIONS, JOINT_NAMES, JOINT_OFFSETS, kinematic_urdf, ordered_joints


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
    heading_hold = None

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
        from deep_robotics.lynx_m20.domain_bridge import CoreBridge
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
        self._chassis_requests = 0
        self.chassis_command_lock = threading.Lock()
        self.sleep_interlock = False
        self.sleep_state_known = False
        self.motion_event_topic = f"/{namespace}/lynx_m20/motion_events"
        self.motion_event_pub = self.core.create_publisher(String, self.motion_event_topic, 50)
        self._motion_event_seq = 0
        self._active_motion = None
        self._last_motion_state = None
        self._last_gait = None
        self.heading_hold = HeadingHold(config.get("heading_hold", {}))
        self.heading_hold_topic = "/lynx_m20/heading_hold/state"
        self.heading_hold_pub = self.core.create_publisher(String, self.heading_hold_topic, 10)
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
            if (self.heading_hold and self.heading_hold.config.get("enabled") is True
                    and key in ("imu", "joints", "hard_estop", "motion_info", "charge_status")):
                self._observe_heading_hold(key, msg)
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
            if self.heading_hold and self.heading_hold.active:
                raise ValueError("chassis busy: heading_hold")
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
            if transport == "native":
                self.native_velocity_command = native_command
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
        heartbeat = min(0.1, watchdog / 2)
        while True:
            event = None
            with self._motion_condition:
                while not self._motion_shutdown and self._motion_command is None and not (
                    self.heading_hold and self.heading_hold.active
                ):
                    self._motion_condition.wait()
                if self._motion_shutdown:
                    return
                if self.heading_hold and self.heading_hold.active:
                    self._run_heading_hold_locked(watchdog)
                    if self.heading_hold.active:
                        hold = self.heading_hold
                        now = time.monotonic()
                        wake_at = min(now + hold.INTERVAL, hold.deadline,
                                      hold.last_sent + heartbeat, hold.updated + watchdog)
                        self._motion_condition.wait(max(0, wake_at - now))
                    continue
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

    def _observe_heading_hold(self, key, msg):
        with self._motion_condition:
            now = time.monotonic()
            hold = self.heading_hold
            source_now = self.robot.get_clock().now().nanoseconds if key in ("imu", "joints") else None
            hold.observe(key, msg, now, source_now=source_now)
            if hold.active and (fault := hold.fault(now)):
                self._stop_heading_hold_locked(fault)

    def enable_heading_hold(self, **args):
        # Share the upstream sleep/wake lock before taking the stream condition.
        return self.run_motion(lambda: self._enable_heading_hold(**args))

    def _enable_heading_hold(self, **args):
        with self._motion_condition:
            if not self.sleep_state_known:
                raise ValueError("heading_hold requires confirmed awake state")
            if self._motion_shutdown or self._motion_command is not None or self._chassis_requests:
                raise ValueError("chassis busy or driver shutting down")
            if self.heading_hold.config.get("enabled") is not True:
                raise ValueError("heading_hold disabled by configuration")
            topic = self.nav_cmd_pub.topic_name
            endpoints = self.robot.get_publishers_info_by_topic(topic)
            count = self.robot.count_publishers(topic)
            local_node = (self.robot.get_name(), self.robot.get_namespace())
            if len(endpoints) > 1 or count > 1 or any(
                (endpoint.node_name, endpoint.node_namespace) != local_node for endpoint in endpoints
            ):
                raise ValueError(f"heading_hold preflight: other NAV_CMD publishers detected on {topic}")
            if not endpoints or count == 0:
                raise ValueError(f"heading_hold preflight: driver NAV_CMD publisher not yet discovered on {topic}; "
                                 "wait for DDS discovery and retry")
            self.heading_hold.enable(time.monotonic(), **args)
            self._motion_condition.notify_all()
            return self._publish_heading_hold_state()

    def heading_hold_state(self):
        with self._motion_condition:
            return self.heading_hold.state(time.monotonic())

    def disable_heading_hold(self, reason="disabled"):
        with self._motion_condition:
            self._stop_heading_hold_locked(reason)
            return self.heading_hold.state(time.monotonic())

    @contextmanager
    def chassis_request(self, *, emergency=False, invalidate=None):
        with self._motion_condition:
            if self.heading_hold and self.heading_hold.active:
                if not emergency:
                    raise ValueError("chassis busy: heading_hold")
                self._stop_heading_hold_locked("soft_estop")
            self._chassis_requests += 1
        try:
            yield
        finally:
            with self._motion_condition:
                if invalidate and self.heading_hold:
                    self.heading_hold.samples.pop(invalidate, None)
                self._chassis_requests -= 1

    def _publish_heading_hold_state(self):
        from std_msgs.msg import String
        state = self.heading_hold.state(time.monotonic())
        try:
            msg = String()
            msg.data = json.dumps(state, allow_nan=False)
            self.heading_hold_pub.publish(msg)
        except Exception as exc:
            self.core.get_logger().error(f"heading_hold state publication failed: {exc}")
        return state

    def _stop_heading_hold_locked(self, reason):
        hold = self.heading_hold
        if not hold or not hold.active:
            return
        try:
            self._stop_stream_locked({"transport": "ros2", "values": (0.0, 0.0, 0.0)})
        except Exception as exc:
            self.robot.get_logger().error(f"heading_hold zero-frame publication failed: {exc}")
        finally:
            hold.deactivate(time.monotonic())
            self._motion_condition.notify_all()
        self.robot.get_logger().info(f"heading_hold stopped: {reason}")
        self._publish_heading_hold_state()

    def _run_heading_hold_locked(self, watchdog):
        hold = self.heading_hold
        now = time.monotonic()
        previous = hold.updated
        try:
            reason = "stream_watchdog_expired" if now - previous >= watchdog else hold.tick(now, time.time())
            if reason:
                self._stop_heading_hold_locked(reason)
                return
            updated = hold.updated != previous
            if updated or now >= hold.last_sent + min(0.1, watchdog / 2):
                outstanding = now - hold.updated + watchdog
                if hold.travel + abs(hold.correction) * outstanding >= hold.MAX_TRAVEL:
                    self._stop_heading_hold_locked("cumulative_correction_limit")
                    return
                self._send_stream_frame_locked({
                    "transport": "ros2",
                    "values": (0.0, 0.0, hold.correction * hold.nav_yaw_scale),
                })
                hold.last_sent = time.monotonic()
            if updated:
                self._publish_heading_hold_state()
        except Exception as exc:
            self._stop_heading_hold_locked(f"control error: {exc}")

    def stop_velocity(self, reason="command"):
        with self._motion_condition:
            if self.heading_hold and self.heading_hold.active:
                self._stop_heading_hold_locked(reason)
                return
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
            received_at = self._received_at.get("motion_info")
        data = info.get("data", {}) if isinstance(info, dict) else {}
        age_s = None if received_at is None else max(0.0, time.monotonic() - received_at)
        return {
            "state": data.get("motion_state", {}).get("state"),
            "gait": data.get("gait_state", {}).get("gait"),
            "vel_x": data.get("vel_x"), "vel_y": data.get("vel_y"), "vel_yaw": data.get("vel_yaw"),
            "age_s": age_s,
        }

    def motion_active(self):
        with self._motion_condition:
            return self._motion_command is not None or bool(self.heading_hold and self.heading_hold.active)

    def run_motion(self, command, *args, allow_while_asleep=False):
        # Never queue a new movement behind a sleep or wake command.
        if not self.chassis_command_lock.acquire(blocking=False):
            return {"state": "precondition_failed", "reason": "chassis_busy", "message": "The chassis is busy."}
        try:
            if not allow_while_asleep and (not self.sleep_state_known or self.sleep_interlock):
                self.refresh_sleep_interlock()
            if self.sleep_interlock and not allow_while_asleep:
                if hasattr(self, "publish_motion_event"):
                    self.publish_motion_event("motion_command_blocked", reason="sleep_not_cleared")
                return {"state": "precondition_failed", "reason": "sleep_not_cleared",
                        "message": "Wake the robot and wait for confirmation first."}
            return command(*args)
        finally:
            self.chassis_command_lock.release()

    def refresh_sleep_interlock(self):
        result = _send_native_command(self.native, 1101, 7)
        items = _status_items(result)
        code = items.get("Code", 0)
        sleep = items.get("Sleep")
        if code not in (0, "0", "0x0000"):
            return False
        if type(sleep) is bool or (type(sleep) is int and sleep in (0, 1)):
            self.sleep_state_known = True
            self.sleep_interlock = bool(sleep)
            return True
        return False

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
        schema = action_schema(self.ACTIONS, {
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
        })
        schema["x-resource"] = "base"
        return tool("motion", "actuator", "山猫 M20 官方运动状态、步态和速度控制", schema)
    def start(self): pass
    def stop(self): self.nodes.stop_velocity()
    def dispatch(self, action, args):
        guard = getattr(self.nodes, "chassis_request", None)
        reserve = action in ("stand", "lie", "gait", "soft_estop")
        try:
            with guard(emergency=action == "soft_estop", invalidate="motion_info") if guard and reserve else nullcontext():
                if action in ("stand", "lie", "gait", "axis", "velocity"):
                    result = self.nodes.run_motion(self._dispatch, action, args)
                else:
                    result = self._dispatch(action, args)
            if action == "stand" and args.get("transport", "native") != "native" and "transition" in result:
                threading.Thread(target=self._enter_rl, daemon=True).start()
            return result
        except Exception as exc:
            self.nodes.publish_motion_event(
                "motion_command_failed", action=action,
                transport=args.get("transport", "native"), error=str(exc),
            )
            raise

    def _enter_rl(self):
        deadline = time.monotonic() + 10
        while time.monotonic() < deadline:
            if self.nodes.motion_summary()["state"] == 1:
                guard = getattr(self.nodes, "chassis_request", None)
                try:
                    with guard(invalidate="motion_info") if guard else nullcontext():
                        result = self.nodes.run_motion(self.nodes.publish_motion_state, 17)
                except ValueError:
                    result = {"state": "precondition_failed", "reason": "chassis_busy"}
                if result.get("state") == "precondition_failed":
                    self.nodes.publish_motion_event(
                        "motion_command_failed", action="stand", transport="ros2", error=result["reason"],
                    )
                return
            time.sleep(0.1)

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
        schema = action_schema(
            {"start_charging": ([], "进桩充电"), "stop_charging": ([], "退出充电"), "reset": ([], "异常时强制复位")},
            {"transport": {"type": "string", "enum": ["native", "ros2"], "default": "native"}},
        )
        schema["x-resource"] = "base"
        return tool("charging", "actuator", "山猫 M20 选配自主充电（机器人需已位于充电桩前）", schema)
    def start(self): pass
    def stop(self): pass
    def dispatch(self, action, args):
        if action in ("start", "info"): return {"state": "ready"}
        if action == "stop": return {"state": "idle"}
        guard = getattr(self.nodes, "chassis_request", None)
        with guard(invalidate="charge_status") if guard else nullcontext():
            return self._dispatch(action, args)

    def _dispatch(self, action, args):
        values = {"stop_charging": 0, "start_charging": 1, "reset": 2}
        if action not in values:
            raise ValueError(f"Unsupported charging action: {action}")
        # Reset clears the charging state. Only docking and undocking require motion.
        return self.nodes.run_motion(
            self._send_charge, values[action], args.get("transport", "native"),
            allow_while_asleep=action == "reset",
        )

    def _send_charge(self, value: int, transport: str) -> dict:
        if transport == "native":
            return self.nodes.native.request(2, 24, {"Charge": value})
        from drdds.msg import StdMsgInt32

        msg = StdMsgInt32()
        msg.value = value
        self.nodes.charge_pub.publish(msg)
        return {"state": "published", "topic": self.nodes.config["topics"]["charge"], "value": value}


LIGHT_SWITCHES = {"off": False, "on": True}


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


def _send_native_command(native, message_type: int, command: int, items: dict | None = None) -> dict:
    try:
        reply = native.request(message_type, command, items)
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
        schema = {
            "type": "object",
            "properties": {
                "front": _light_switch_prop("Front lamp: on or off"),
                "rear": _light_switch_prop("Rear lamp: on or off"),
            },
            "required": ["front", "rear"],
        }
        schema["x-resource"] = "lights"
        return tool("lights", "actuator", "Lynx M20 front and rear lights control", schema)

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


STATIONARY_SPEED_LIMIT = 0.05  # Conservative engineering threshold in m/s, not a hardware measurement.
STATIONARY_YAW_LIMIT = 0.05  # Conservative engineering threshold in rad/s, not a hardware measurement.
MODE_NAMES = {0: "normal", 1: "navigation", 2: "assist"}
HIBERNATION_ACTIONS = {
    "hibernate": ([], "Enter hibernation"),
    "wake": ([], "Wake robot"),
}


def _status_items(reply: dict) -> dict:
    """Read-only replies may carry data without an ErrorCode."""
    state = reply["state"]
    if state == "acknowledged" or (state == "unconfirmed" and reply.get("reason") == "missing_result"):
        items = reply["PatrolDevice"].get("Items")
        if isinstance(items, dict):
            return items
    return {}


def _reported_mode(report: dict) -> str | None:
    items = _status_items(report)
    basic = items.get("BasicStatus", items)
    mode = basic.get("ControlUsageMode") if isinstance(basic, dict) else None
    outer_mode = items.get("ControlUsageMode", mode)
    if type(mode) is int and type(outer_mode) is int and mode == outer_mode:
        return MODE_NAMES.get(mode)
    return None


class M20HibernatePlugin:
    CONFIRM_WAIT_S = 2.0  # Bounded retry window chosen for the synchronous MCP action.
    POLL_INTERVAL_S = 0.25

    def __init__(self, nodes):
        self.nodes = nodes
        self._woke_at = 0.0

    def get_tool(self):
        schema = action_schema(HIBERNATION_ACTIONS, {})
        schema["properties"]["action"].update(
            default="hibernate",
            oneOf=[{"const": action, "title": title} for action, (_, title) in HIBERNATION_ACTIONS.items()],
        )
        schema["x-is-dangerous"] = True
        schema["x-resource"] = "base"
        return tool("hibernation", "actuator", "Lynx M20 hibernation and wake control", schema)

    def start(self):
        pass

    def stop(self):
        pass

    def _check(self) -> dict:
        report = self.nodes.native.read_report(
            "1002:6", since=self._woke_at, max_age=STREAM_STALE_AFTER_S,
        )
        if report is None and self.nodes.native.enabled:
            report = _send_native_command(self.nodes.native, 1002, 6)
        else:
            report = _native_reply(report)
        mode = _reported_mode(report)
        # Sample posture after the potentially blocking mode query.
        motion = self.nodes.motion_summary()
        age = motion.get("age_s")
        fresh = type(age) in (int, float) and 0 <= age <= STREAM_STALE_AFTER_S
        speeds = [motion.get(key) for key in ("vel_x", "vel_y", "vel_yaw")]
        valid = all(type(speed) in (int, float) and math.isfinite(speed) for speed in speeds)
        moving = fresh and valid and (
            any(abs(speed) > STATIONARY_SPEED_LIMIT for speed in speeds[:2])
            or abs(speeds[2]) > STATIONARY_YAW_LIMIT
        )
        active = self.nodes.motion_active()
        blockers = {}
        if self.nodes.native.enabled is False:
            blockers["disabled"] = "Enable basic_server first."
        if self.nodes.sleep_interlock:
            blockers["sleep_not_cleared"] = "Wake the robot and wait for confirmation first."
        if active:
            blockers["chassis_motion_active"] = "Stop chassis motion first."
        if not fresh or motion.get("state") != MOTION_STATES["lie"]:
            blockers["fresh_lying_feedback_required"] = "Ensure the robot is lying down and /MOTION_INFO is up to date."
        elif not valid:
            blockers["invalid_velocity"] = "Velocity feedback is incomplete."
        elif moving:
            blockers["robot_moving"] = "Wait until the robot is stationary."
        if mode == "navigation":
            blockers["navigation_mode_active"] = "Exit navigation mode first."
        elif mode is None:
            blockers["mode_unconfirmed"] = "Wait for current mode feedback confirming normal or assist mode."
        return {
            "message": " ".join(blockers.values()) or "Local sleep readiness checks passed.",
            "sleep_ready": not blockers,
            "sleep_blockers": list(blockers),
            "actual_mode": mode,
            "motion_state": motion.get("state"),
            "motion_age_s": _state_json_value(age),
            "motion_fresh": fresh,
            "chassis_motion_active": active,
            "measured_moving": moving,
        }

    def _preflight(self) -> dict:
        check = self._check()
        if check["sleep_ready"] and self.nodes.is_pro:
            if not self._navigation_idle():
                return {**check, "sleep_ready": False, "sleep_blockers": ["navigation_not_idle"],
                        "message": "Ensure the navigation task has ended."}
            # Navigation I/O can outlast the previous motion sample.
            check = self._check()
        return check

    def dispatch(self, action, args):
        if action in ("start", "info"):
            return {"state": "ready"}
        if action == "stop":
            return {"state": "idle"}
        if action not in ("hibernate", "wake"):
            raise ValueError(f"Unsupported hibernation action: {action}")
        if not self.nodes.chassis_command_lock.acquire(blocking=False):
            return {"state": "precondition_failed", "reason": "chassis_busy",
                    "sleep_ready": False, "physical_state_confirmed": False,
                    "message": "The chassis is busy. Try again shortly."}
        try:
            if action == "wake" and getattr(getattr(self.nodes, "heading_hold", None), "active", False) is True:
                return {"state": "precondition_failed", "reason": "chassis_busy",
                        "sleep_ready": False, "physical_state_confirmed": False,
                        "message": "Stop heading hold first."}
            return self._execute(action)
        finally:
            self.nodes.chassis_command_lock.release()

    def _execute(self, action: str) -> dict:
        if action == "hibernate":
            check = self._preflight()
            if not check["sleep_ready"]:
                return {**check, "state": "precondition_failed", "reason": check["sleep_blockers"][0],
                        "physical_state_confirmed": False}

        sleep = action == "hibernate"
        was_blocked = self.nodes.sleep_interlock
        self.nodes.sleep_interlock = was_blocked or sleep
        reply = _send_native_command(self.nodes.native, 1101, 6, {"Sleep": sleep})
        if reply["state"] in ("disabled", "rejected"):
            self.nodes.sleep_interlock = was_blocked
            message = ("Enable basic_server first." if reply["state"] == "disabled"
                       else f"The robot rejected the command (error {reply['vendor_error_code']}).")
            return {**reply, "reason": reply["state"], "message": message,
                    "action": action, "physical_state_confirmed": False}

        # A timed-out write may still take effect. Only a verified wake clears the interlock.
        deadline = time.monotonic() + self.CONFIRM_WAIT_S
        while True:
            observed, read_error = self._readback()
            remaining = deadline - time.monotonic()
            if observed is sleep or remaining <= 0:
                break
            time.sleep(min(self.POLL_INTERVAL_S, remaining))
            if time.monotonic() >= deadline:
                break

        if observed is sleep:
            self.nodes.sleep_state_known = True
            self.nodes.sleep_interlock = sleep
            if not sleep:
                self._woke_at = time.monotonic()
                self.nodes.sleep_interlock = False
            return {"state": "success", "action": action, "sleep": observed,
                    "physical_state_confirmed": True}

        reason = reply.get("reason") or read_error or "sleep_state_mismatch"
        return {
            "state": "unconfirmed",
            "reason": reason,
            "message": "The robot did not report the requested sleep state. Check its status.",
            "write_state": reply["state"],
            "action": action,
            "sleep": observed,
            "physical_state_confirmed": False,
            "confirmation_timed_out": True,
        }

    def _readback(self) -> tuple[bool | None, str | None]:
        # 1101/7 replies use Items.Code for the query result, while write replies
        # may expose ErrorCode at the envelope or Items level.
        reply = _send_native_command(self.nodes.native, 1101, 7)
        items = _status_items(reply)
        if reply["state"] == "rejected":
            return None, "readback_rejected"
        if not items:
            return None, reply.get("reason") or "invalid_readback"
        code = items.get("Code", 0)
        if type(code) not in (int, str) or code not in (0, "0", "0x0000"):
            return None, "invalid_readback"
        sleep = items.get("Sleep")
        if type(sleep) is bool or (type(sleep) is int and sleep in (0, 1)):
            return bool(sleep), None
        return None, "invalid_readback"

    def _navigation_idle(self) -> bool:
        result = _send_native_command(self.nodes.native, 1007, 1)
        if result["state"] == "rejected":
            # Completion or cancellation may be returned in ErrorCode.
            if result["vendor_error_code"] not in (0x2300, 0x2302, "8960", "8962", "0x2300", "0x2302"):
                return False
        elif result["state"] != "acknowledged":
            return False
        items = result["PatrolDevice"].get("Items")
        status = items.get("Status") if isinstance(items, dict) else None
        return type(status) is int and status in (0, 4)


class M20ProNavigationPlugin:
    def __init__(self, nodes): self.nodes = nodes
    def get_tool(self):
        schema = action_schema(
            {"goal": (["x", "y", "yaw"], "下发单点导航"), "cancel": ([], "取消任务"), "status": ([], "查询任务状态"), "localize": (["x", "y", "yaw"], "初始化定位")},
            {"x": {"type": "number"}, "y": {"type": "number"}, "z": {"type": "number"}, "yaw": {"type": "number"}, "point_type": {"type": "integer"}, "gait": {"type": "string", "enum": ["agile_flat", "agile_stairs"]}, "speed": {"type": "integer", "minimum": 0, "maximum": 2}, "reverse": {"type": "boolean"}, "avoid_obstacles": {"type": "boolean"}, "autonomous": {"type": "boolean"}},
        )
        schema["x-resource"] = ["base", "map"]
        return tool("navigation", "actuator", "仅 M20 Pro：原生单点导航、取消、状态与定位初始化", schema)
    def start(self): pass
    def stop(self): pass
    def dispatch(self, action, args):
        if action in ("start", "info"): return {"state": "ready"}
        if action == "stop": return {"state": "idle"}
        guard = getattr(self.nodes, "chassis_request", None)
        with guard() if guard and action in ("goal", "localize") else nullcontext():
            return self._dispatch(action, args)

    def _dispatch(self, action, args):
        if action == "cancel": return self.nodes.native.request(1004, 1)
        if action == "status": return self.nodes.native.request(1007, 1)
        if action == "localize": return self.nodes.native.request(2101, 1, {"PosX": args["x"], "PosY": args["y"], "PosZ": args.get("z", 0), "Yaw": args["yaw"]})
        if action != "goal":
            raise ValueError(f"Unsupported navigation action: {action}")
        items = {"Value": 0, "MapID": 0, "PosX": args["x"], "PosY": args["y"], "PosZ": args.get("z", 0), "AngleYaw": args["yaw"], "PointInfo": args.get("point_type", 1), "Gait": GAITS[args.get("gait", "agile_flat")], "Speed": args.get("speed", 0), "Manner": int(bool(args.get("reverse", False))), "ObsMode": 0 if args.get("avoid_obstacles", True) else 1, "NavMode": int(bool(args.get("autonomous", True)))}
        return self.nodes.run_motion(self.nodes.native.request, 1003, 1, items)


def build_plugins(config, namespace, ros2):
    config = dict(config)
    config["model_variant"] = resolve_model_variant(config)
    nodes = M20Nodes(config, namespace, ros2)
    plugins = [
        M20StatePlugin(nodes), M20MotionPlugin(nodes), M20MotionEventsPlugin(nodes),
        M20ChargePlugin(nodes), M20HibernatePlugin(nodes), M20LightsPlugin(nodes),
    ]
    if nodes.is_pro:
        plugins.append(M20ProNavigationPlugin(nodes))
    try:
        if nodes.is_pro:
            try:
                from deep_robotics.lynx_m20.gas_sensor import GasSensorPlugin, gas_config

                gas_cfg = gas_config(config)
                if gas_cfg["enabled"] is True:
                    gas = GasSensorPlugin(nodes, gas_cfg, namespace)
                    gas.prepare_publisher()
                    plugins.append(gas)
            except Exception as exc:
                # Isolate the optional payload, never shared bridge startup.
                logging.getLogger(__name__).warning(
                    "Skipping gas_sensor during registration (%s)", type(exc).__name__
                )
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
    plugins.append(HeadingHoldPlugin(nodes))
    return plugins
