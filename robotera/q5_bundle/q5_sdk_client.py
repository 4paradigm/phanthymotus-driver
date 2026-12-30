"""
q5_sdk_client.py — RobotEra Q5 共享 ROS2 客户端（只读版）。

订阅 Q5 的 ROS2 topic（/joint_states 等），解析成一份线程安全的 snapshot() dict。
所有状态卡都读这同一份 snapshot，不各自开订阅。

【降级 / STUB】导入不到 rclpy（如开发机 Mac、无硬件）时进入 STUB：
不订阅、snapshot 为空（fresh=False）。MCP server 仍能起、注册、列 tool。
"""

from __future__ import annotations

import math
import threading
import time

# 消息新鲜度阈值（ms）
STALE_THRESHOLD_MS = 5000
# Estimated 1 s display staleness ceiling (~10 card periods at 10 Hz; live Q5 readings arrive in ~45-50 ms; read-only display card only, not a motion-safety bound).
IMU_STALE_THRESHOLD_MS = 1000
# Drop an unanswered /motion_manager/get_state request after 1.5 s so a single
# lost CycloneDDS UDP reply cannot permanently wedge lifecycle polling while
# head_servo / loco_servo enforce max_age_s=2.5.
LIFECYCLE_REQUEST_TIMEOUT_S = 1.5

_SENSOR_TOPICS = {
    "battery": "/battery_state",
    "imu_accel": "/camera/camera/accel/sample",
    "imu_gyro": "/camera/camera/gyro/sample",
}

IMU_SOURCE_TOPICS = {
    "linear_acceleration": _SENSOR_TOPICS["imu_accel"],
    "angular_velocity": _SENSOR_TOPICS["imu_gyro"],
}


def empty_imu_stream(source_topic: str) -> dict:
    """Canonical per-vector IMU stream shape; shared with the imu card."""
    return {
        "available": False,
        "fresh": False,
        "stale": False,
        "age_ms": None,
        "received_at_ms": None,
        "message_timestamp_ms": None,
        "frame_id": None,
        "source_topic": source_topic,
        "value": None,
    }


def summarize_imu_streams(streams: dict) -> dict:
    """Roll up per-vector IMU stream states into one top-level snapshot dict."""
    present = [item for item in streams.values() if item["available"]]
    if not present:
        return {
            "available": False,
            "fresh": False,
            "stale": False,
            "age_ms": None,
            "received_at_ms": None,
            "streams": streams,
        }

    ages = [item["age_ms"] for item in present if item.get("age_ms") is not None]
    received_times = [item["received_at_ms"] for item in present if item.get("received_at_ms") is not None]
    return {
        "available": True,
        "fresh": all(item["fresh"] for item in streams.values()),
        "stale": any(item["stale"] for item in present),
        "age_ms": max(ages) if ages else None,
        "received_at_ms": min(received_times) if received_times else None,
        "streams": streams,
    }


def snapshot_imu_streams(raw_streams: dict, source_topics: dict, now: float) -> dict:
    """Evaluate per-vector IMU freshness against IMU_STALE_THRESHOLD_MS."""
    streams = {}
    for field, source_topic in source_topics.items():
        stream = empty_imu_stream(source_topic)
        entry = raw_streams.get(field)
        if entry and entry.get("value") is not None:
            age_ms = max(0, round((now - entry["received_monotonic"]) * 1000))
            fresh = age_ms <= IMU_STALE_THRESHOLD_MS
            stream.update({
                "available": True,
                "fresh": fresh,
                "stale": not fresh,
                "age_ms": age_ms,
                "received_at_ms": entry["received_at_ms"],
                "message_timestamp_ms": entry["message_timestamp_ms"],
                "frame_id": entry["frame_id"],
                "source_topic": entry.get("source_topic") or source_topic,
                "value": dict(entry["value"]) if fresh else None,
            })
        streams[field] = stream
    return summarize_imu_streams(streams)


class Q5SdkClient:
    """Q5 只读 ROS2 客户端：订阅 /joint_states 等 topic → 线程安全 snapshot()。"""

    def __init__(self, joint_state_position_unit: str = "radians"):
        if joint_state_position_unit not in ("degrees", "radians"):
            raise ValueError("joint_state_position_unit must be 'degrees' or 'radians'")
        self.available = False
        self._lock = threading.Lock()
        self._running = False
        self._node = None
        self._snapshot: dict = {"fresh": False}
        self._last_joint_stamp = 0.0
        self._sensor_snapshots = {}
        self._last_sensor_received = {}
        self._imu_streams = {}
        self._lifecycle_state = "unknown"
        self._lifecycle_received_at = None
        self._lifecycle_source = "unavailable"
        self._lifecycle_client = None
        self._lifecycle_request_type = None
        self._lifecycle_pending_future = None
        self._lifecycle_request_sent_at = 0.0
        self._lifecycle_request_pending = False
        self._executor = None
        # ROS JointState and Q5 HybridJointCommand document radians. Keep the
        # configured source unit explicit so a vendor-specific deviation can
        # be handled only after it is confirmed from the raw topic payload.
        self._joint_state_position_unit = joint_state_position_unit

    def _init_ros2(self, executor):
        if executor is None:
            return
        try:
            from rclpy.node import Node
            from sensor_msgs.msg import JointState
            from sensor_msgs.msg import BatteryState, Imu
            from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, HistoryPolicy
            from lifecycle_msgs.srv import GetState

            self._node = Node("q5_sdk_client")
            # A BEST_EFFORT subscription is compatible with both Q5 publisher
            # modes. A RELIABLE subscription cannot receive a BEST_EFFORT
            # high-rate /joint_states publisher, which otherwise leaves every
            # motion card stuck at fresh=false.
            qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                             history=HistoryPolicy.KEEP_LAST, depth=1)

            self._node.create_subscription(
                JointState, "/joint_states", self._on_joint_state, qos)
            self._node.create_subscription(
                BatteryState, _SENSOR_TOPICS["battery"], self._on_battery, qos)
            self._node.create_subscription(
                Imu, _SENSOR_TOPICS["imu_accel"], self._on_imu_accel, qos)
            self._node.create_subscription(
                Imu, _SENSOR_TOPICS["imu_gyro"], self._on_imu_gyro, qos)
            self._lifecycle_client = self._node.create_client(
                GetState, "/motion_manager/get_state")
            self._lifecycle_request_type = GetState.Request
            self._node.create_timer(1.0, self._refresh_lifecycle_state)

            # RobotStatus is vendor-defined and published with TRANSIENT_LOCAL
            # durability, so it must be imported separately from the standard
            # state subscriptions above.
            try:
                from xbot_common_interfaces.msg import RobotStatus

                status_qos = QoSProfile(
                    reliability=ReliabilityPolicy.RELIABLE,
                    history=HistoryPolicy.KEEP_LAST,
                    depth=1,
                    durability=DurabilityPolicy.TRANSIENT_LOCAL,
                )
                self._node.create_subscription(
                    RobotStatus, "/xbot_state", self._on_robot_status, status_qos)
                print("[Q5SdkClient] RobotStatus subscription ready (/xbot_state)", flush=True)
            except Exception as e:
                print(f"[Q5SdkClient] RobotStatus unavailable: {e}", flush=True)

            executor.add_node(self._node)
            self._executor = executor
            self.available = True
            print("[Q5SdkClient] ROS2 subscriptions ready (/joint_states)", flush=True)
        except Exception as e:
            print(f"[Q5SdkClient] STUB (ROS2 subscription unavailable: {e})", flush=True)

    def _refresh_lifecycle_state(self):
        """Poll Q5 motion_manager lifecycle without invoking an initialization action."""
        client = self._lifecycle_client
        if client is None:
            return
        now = time.monotonic()
        with self._lock:
            pending_future = self._lifecycle_pending_future
            pending_flag = self._lifecycle_request_pending
            sent_at = self._lifecycle_request_sent_at
        if pending_future is not None:
            done_fn = getattr(pending_future, "done", None)
            if callable(done_fn) and done_fn():
                with self._lock:
                    if self._lifecycle_pending_future is pending_future:
                        self._lifecycle_pending_future = None
                        self._lifecycle_request_pending = False
            elif now - sent_at < LIFECYCLE_REQUEST_TIMEOUT_S:
                return
            else:
                remove_fn = getattr(client, "remove_pending_request", None)
                if callable(remove_fn):
                    try:
                        remove_fn(pending_future)
                    except Exception:
                        pass
                with self._lock:
                    if self._lifecycle_pending_future is pending_future:
                        self._lifecycle_pending_future = None
                        self._lifecycle_request_pending = False
                if self._node is not None:
                    self._node.get_logger().warn(
                        f"lifecycle query timed out after {LIFECYCLE_REQUEST_TIMEOUT_S:.1f}s; retrying"
                    )
        elif pending_flag:
            return
        if not client.service_is_ready():
            with self._lock:
                self._lifecycle_source = "service_unavailable"
            return
        try:
            future = client.call_async(self._lifecycle_request_type())
            with self._lock:
                self._lifecycle_pending_future = future
                self._lifecycle_request_sent_at = now
                self._lifecycle_request_pending = True
            future.add_done_callback(self._on_lifecycle_state)
        except Exception as e:
            with self._lock:
                self._lifecycle_pending_future = None
                self._lifecycle_request_pending = False
            if self._node is not None:
                self._node.get_logger().warn(f"lifecycle query failed: {e}")

    def _on_lifecycle_state(self, future):
        try:
            with self._lock:
                if self._lifecycle_pending_future is not None and self._lifecycle_pending_future is not future:
                    return
            cancelled = getattr(future, "cancelled", None)
            if callable(cancelled) and cancelled():
                return
            response = future.result()
            state = getattr(response, "current_state", None)
            label = str(getattr(state, "label", "unknown") or "unknown")
            with self._lock:
                if self._lifecycle_pending_future is not None and self._lifecycle_pending_future is not future:
                    return
                self._lifecycle_state = label
                self._lifecycle_received_at = time.monotonic()
                self._lifecycle_source = "/motion_manager/get_state"
        except Exception as e:
            if self._node is not None:
                self._node.get_logger().warn(f"lifecycle response failed: {e}")
        finally:
            with self._lock:
                if self._lifecycle_pending_future is None or self._lifecycle_pending_future is future:
                    self._lifecycle_pending_future = None
                    self._lifecycle_request_pending = False

    def _on_joint_state(self, msg):
        """JointState 回调 → 更新 snapshot。"""
        try:
            joint_map = {}
            velocity_map = {}
            effort_map = {}
            for i, name in enumerate(msg.name):
                if i < len(msg.position):
                    position = float(msg.position[i])
                    joint_map[name] = math.radians(position) if self._joint_state_position_unit == "degrees" else position
                if i < len(msg.velocity):
                    velocity = float(msg.velocity[i])
                    velocity_map[name] = math.radians(velocity) if self._joint_state_position_unit == "degrees" else velocity
                if i < len(msg.effort):
                    effort_map[name] = float(msg.effort[i])

            received_at_ms = int(time.time() * 1000)
            stamp = getattr(getattr(msg, "header", None), "stamp", None)
            message_timestamp_ms = None
            if stamp is not None and (stamp.sec or stamp.nanosec):
                message_timestamp_ms = int(stamp.sec * 1000 + stamp.nanosec / 1_000_000)
            with self._lock:
                self._last_joint_stamp = time.time()
                self._snapshot = {
                    "available": True,
                    "fresh": True,
                    "stale": False,
                    "timestamp_ms": received_at_ms,
                    "received_at_ms": received_at_ms,
                    "message_timestamp_ms": message_timestamp_ms,
                    "joints": joint_map,
                    "velocities": velocity_map,
                    "efforts": effort_map,
                    "joint_names": list(msg.name),
                    "position_unit": "rad",
                    "source_position_unit": "deg" if self._joint_state_position_unit == "degrees" else "rad",
                    "header_frame": msg.header.frame_id if hasattr(msg, 'header') else "",
                }
        except Exception as e:
            print(f"[Q5SdkClient] _on_joint_state error: {e}", flush=True)

    @staticmethod
    def _message_timestamp_ms(msg):
        stamp = getattr(getattr(msg, "header", None), "stamp", None)
        if stamp is not None and (stamp.sec or stamp.nanosec):
            return int(stamp.sec * 1000 + stamp.nanosec / 1_000_000)
        return None

    @staticmethod
    def _vector(msg, field):
        value = getattr(msg, field, None)
        if value is None:
            return None
        try:
            coords = (float(value.x), float(value.y), float(value.z))
        except (TypeError, ValueError):
            return None
        if not all(math.isfinite(axis) for axis in coords):
            return None
        return {"x": coords[0], "y": coords[1], "z": coords[2]}

    def _on_battery(self, msg):
        received_at_ms = int(time.time() * 1000)
        snapshot = {
            "available": True,
            "received_at_ms": received_at_ms,
            "message_timestamp_ms": self._message_timestamp_ms(msg),
            "voltage": float(msg.voltage),
            "temperature": float(msg.temperature),
            "current": float(msg.current),
            "charge": float(msg.charge),
            "capacity": float(msg.capacity),
            "design_capacity": float(msg.design_capacity),
            "percentage": float(msg.percentage),
            "power_supply_status": int(msg.power_supply_status),
            "power_supply_health": int(msg.power_supply_health),
            "power_supply_technology": int(msg.power_supply_technology),
            "present": bool(msg.present),
            "location": str(msg.location),
            "serial_number": str(msg.serial_number),
        }
        with self._lock:
            self._sensor_snapshots["battery"] = snapshot
            self._last_sensor_received["battery"] = time.time()

    def _on_robot_status(self, msg):
        received_at_ms = int(time.time() * 1000)
        snapshot = {
            "available": True,
            "received_at_ms": received_at_ms,
            "state": int(msg.state),
            "message": str(msg.msg),
        }
        with self._lock:
            self._sensor_snapshots["robot_status"] = snapshot
            self._last_sensor_received["robot_status"] = time.time()

    def _on_imu_accel(self, msg):
        self._update_imu("linear_acceleration", self._vector(msg, "linear_acceleration"), msg)

    def _on_imu_gyro(self, msg):
        self._update_imu("angular_velocity", self._vector(msg, "angular_velocity"), msg)

    def _update_imu(self, field, value, msg):
        if value is None:
            # A non-finite sample must immediately invalidate any previously cached vector.
            with self._lock:
                self._imu_streams.pop(field, None)
            return
        received_at_ms = int(time.time() * 1000)
        now_monotonic = time.monotonic()
        frame_id = getattr(getattr(msg, "header", None), "frame_id", None)
        with self._lock:
            self._imu_streams[field] = {
                "value": value,
                "frame_id": frame_id if isinstance(frame_id, str) and frame_id else None,
                "received_at_ms": received_at_ms,
                "message_timestamp_ms": self._message_timestamp_ms(msg),
                "received_monotonic": now_monotonic,
                "source_topic": IMU_SOURCE_TOPICS[field],
            }

    def start(self, executor=None):
        if not self._running:
            self._init_ros2(executor)
            self._running = self.available

    def stop(self):
        self._running = False
        if self._node is not None:
            try:
                if self._executor is not None:
                    self._executor.remove_node(self._node)
                self._node.destroy_node()
            except Exception:
                pass
            finally:
                with self._lock:
                    pending = self._lifecycle_pending_future
                    self._lifecycle_pending_future = None
                    self._lifecycle_request_sent_at = 0.0
                    self._lifecycle_request_pending = False
                if pending is not None and self._lifecycle_client is not None:
                    remove_fn = getattr(self._lifecycle_client, "remove_pending_request", None)
                    if callable(remove_fn):
                        try:
                            remove_fn(pending)
                        except Exception:
                            pass
                self._node = None
                self._executor = None
                self._lifecycle_client = None
                self._lifecycle_request_type = None

    def snapshot(self) -> dict:
        with self._lock:
            snap = dict(self._snapshot) if self._snapshot else {
                "available": False, "fresh": False, "stale": False, "age_ms": None,
            }
            last_joint_stamp = self._last_joint_stamp

        # 检查新鲜度
        if snap.get("fresh"):
            elapsed_ms = int((time.time() - last_joint_stamp) * 1000)
            snap["age_ms"] = elapsed_ms
            if elapsed_ms > STALE_THRESHOLD_MS:
                snap["fresh"] = False
                snap["stale"] = True
            else:
                snap["stale"] = False

        return snap

    def _imu_snapshot(self) -> dict:
        """Return per-vector IMU snapshots with independent frames and freshness."""
        with self._lock:
            raw_streams = {k: dict(v) for k, v in self._imu_streams.items()}
        return snapshot_imu_streams(raw_streams, IMU_SOURCE_TOPICS, time.monotonic())

    def sensor_snapshot(self, name: str) -> dict:
        """Return a sensor snapshot with a local receive-age/freshness verdict."""
        if name == "imu":
            return self._imu_snapshot()
        with self._lock:
            snap = dict(self._sensor_snapshots.get(name, {}))
            received = self._last_sensor_received.get(name)
        if not snap or received is None:
            return {"available": False, "fresh": False, "age_ms": None}
        age_ms = int((time.time() - received) * 1000)
        snap["age_ms"] = age_ms
        snap["fresh"] = age_ms <= STALE_THRESHOLD_MS
        if not snap["fresh"]:
            snap["stale"] = True
        else:
            snap["stale"] = False
        return snap

    @property
    def sensor_topics(self):
        return dict(_SENSOR_TOPICS)

    def get_lifecycle_state(self, *, max_age_s=None) -> str:
        with self._lock:
            if max_age_s is not None:
                received = self._lifecycle_received_at
                if received is None or time.monotonic() - received > max_age_s:
                    return "unknown"
            return self._lifecycle_state
