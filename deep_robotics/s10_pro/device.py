#!/usr/bin/env python3
"""云深处山猫 S10 原生 basic_server 驱动。"""

from __future__ import annotations

import array
from collections import deque
import threading
import time
import math
import json
import os
import ssl
import struct
import urllib.request
from uuid import uuid4
from pathlib import Path

from basic_server import BasicServerClient, _protocol_int
from common.vendor_runtime import action_schema, tool
from common.snapshot_archive import AdmittedAction, CompletionGate
from camera_imu import CameraImu, imu_preview
from domain_bridge import CoreBridge
from display_odometry import ControlPoseUnavailable, DisplayOdometry
from odom_state import OdomTelemetry
import relative_move
from media_workers import MediaWorkers, encode_pointcloud
from undistortion import CameraUndistortion
from chassis_settings import GAITS, MODES, NAVIGATION, S10ChassisSettings
from loco_servo import S10LocoServoPlugin
from spatial import S10ControlledSpatialPlugin
from common.odom import build_interface, build_sample
from common.camera_info import build as build_camera_info
from deep_robotics.s10_pro.front_depth import FrontDepthPlugin

CAMERA_LANES = ("camera_rear", "camera_left", "camera_front", "camera_right")
CAMERA_MOUNTS = {
    # DeepRobotics S10 Hardware Development Manual v1.0.2, sections 1.6/1.9.
    # The vendor table gives millimetres and no camera orientation.
    "camera_front": (0.27065, 0.0, 0.04673),
    "camera_rear": (-0.27065, 0.0, 0.04670),
    "camera_left": (0.0, 0.06480, 0.05990),
    "camera_right": (0.0, -0.06480, 0.05990),
}
CAMERA_INTRINSICS_RANGE = {
    # Vendor values are acceptance ranges for the original calibration and
    # are not a calibration for the 1024x576 RTSP/cropped output.
    "fx": [579.0, 639.0], "fy": [579.0, 639.0],
    "cx": [750.0, 850.0], "cy": [550.0, 650.0],
    "distortion_abs_max": 10.0,
    "source": "vendor-spec",
    "note": "Range only; K/D remain null until per-camera calibration at the published resolution.",
}
LIDAR_LANES = ("lidar_cloud", "lidar_map")
PREFERRED_LIDAR_SOURCE = "/ALIGNED_POINTS"
LIDAR_SOURCE_STALE_SECONDS = 0.5


def _mark_dangerous(result, actions):
    schema = result["inputSchema"]
    schema["x-is-dangerous"] = True
    schema["properties"]["confirm"] = {
        "type": "boolean", "description": "Required true to confirm this physical or safety-relevant action."}
    for action in actions:
        schema["x-action-params"][action]["params"].append("confirm")
    return result


def _plaintext_start_error(native):
    ensure = getattr(native, "ensure_plaintext_transport", None)
    if ensure is None:
        return None
    try:
        ensure()
    except Exception as exc:
        return {"state": "error", "message": str(exc)}
    return None


def _confirmation_error(action, args):
    if args.get("confirm") is True:
        return None
    return {"ok": False, "code": "INVALID_ARGUMENT",
            "error": f"{action} requires boolean confirm=true"}


def _post_acp_callback(action_id, status, result, tool_name):
    url = os.environ.get("AGENT_CORE_URL", "https://localhost:15678").rstrip("/")
    context = ssl.create_default_context(cafile=os.environ.get("AGENT_CORE_CA_CERT") or None)
    if not os.environ.get("AGENT_CORE_CA_CERT") and url.startswith(("https://localhost:", "https://127.0.0.1:")):
        context.check_hostname = False
        context.verify_mode = ssl.CERT_NONE
    payload = json.dumps({"action_id": action_id, "status": status, "result": result,
                          "tool": tool_name, "ts": time.time()}).encode()
    request = urllib.request.Request(url + "/api/acp/complete", data=payload,
                                     headers={"Content-Type": "application/json"}, method="POST")
    last_error = None
    for attempt in range(1, 4):
        try:
            with urllib.request.urlopen(request, timeout=3, context=context) as response:
                http_status = response.status
                if not 200 <= http_status < 300:
                    raise RuntimeError(f"Agent Core returned HTTP {http_status}")
            print(f"[ACP] {tool_name} action_id={action_id} status={status} "
                  f"http={http_status} attempt={attempt}", flush=True)
            return
        except Exception as exc:
            last_error = exc
            if attempt < 3:
                time.sleep(0.2 * attempt)
    raise RuntimeError(f"ACP callback failed after 3 attempts: {last_error}")


def _log_relative(action_id, status, result):
    # Preserve new result fields automatically. Never mutate the ACP payload.
    traces = ('turn_trace', 'reverse_trace')
    summary = {key: value for key, value in result.items() if key not in traces}
    for key in traces:
        rows = result.get(key, [])
        for index in range(0, len(rows), 12):
            block = json.dumps({key: rows[index:index+12]}, default=str)
            print(f'[relative-trace] {action_id} {index} {block}', flush=True)
    payload = json.dumps(summary, default=str)
    if len(payload) > 3800:
        # Large diagnostics can overflow even without traces. Reassemble by
        # action ID and character offset; keep a parseable terminal marker.
        for offset in range(0, len(payload), 3800):
            print(f'[relative-detail] {action_id} {offset} {payload[offset:offset+3800]}', flush=True)
        payload = json.dumps({'action': result.get('action'), 'reason': str(result.get('reason'))[:160],
                              'detail_chars': len(payload)}, default=str)
    print(f'[relative] {action_id} {status} {payload}', flush=True)


def _notify_acp_async(action_id, status, result, tool_name, gate=None):
    """Deliver completion without blocking the motion/navigation worker."""
    def worker():
        # Never wait on the control thread or while holding the chassis lock.
        if gate is not None and not gate.wait(action_id, 2.):
            print(f'[ACP] response barrier timed out: {action_id}', flush=True)
        if tool_name == relative_move.NAME and isinstance(result, dict):
            try:
                _log_relative(action_id, status, result)
            except Exception:
                # Diagnostic output must not prevent the completion callback.
                pass
        try:
            _post_acp_callback(action_id, status, result, tool_name)
        except Exception as exc:
            endpoint = os.environ.get("AGENT_CORE_URL", "https://localhost:15678").rstrip("/")
            print(f"[ACP] callback failed action_id={action_id} status={status} "
                  f"endpoint={endpoint}/api/acp/complete error={str(exc)[:180]}", flush=True)
    threading.Thread(target=worker, daemon=True, name=f"s10-acp-{tool_name}").start()


def _body_imu_payload(values):
    """Preserve the original flat ROS message and extract a usable measurement time."""
    if not isinstance(values, dict):
        return {}, None
    groups = ("orientation", "angular_velocity", "linear_acceleration")
    payload = {}
    for group in groups:
        vector = values.get(group)
        if isinstance(vector, dict):
            for axis in "xyzw":
                if axis in vector:
                    payload[f"{group}_{axis}"] = vector[axis]

    header = values.get("header")
    stamp = header.get("stamp") if isinstance(header, dict) else None
    stamp_ns = None
    if isinstance(stamp, dict):
        sec, ns = stamp.get("sec"), stamp.get("nanosec")
        if type(sec) is int and type(ns) is int and 0 <= ns < 1_000_000_000:
            # Keep signed ROS times on the old topic. The algorithm needs a positive stamp.
            payload.update(sec=sec, nanosec=ns)
            if sec >= 0:
                stamp_ns = sec * 1_000_000_000 + ns or None
    for key, value in values.items():
        if key != "header" and key not in groups:
            payload[key] = value
    return payload, stamp_ns


def _imu_roll_pitch(payload):
    """Extract body (roll, pitch) in radians via full-quadrant atan2."""
    if not isinstance(payload, dict):
        return None
    q_vals = [payload.get(f"orientation_{axis}") for axis in ("x", "y", "z", "w")]
    if all(isinstance(v, (int, float)) and type(v) is not bool and math.isfinite(v) for v in q_vals):
        qx, qy, qz, qw = (float(v) for v in q_vals)
        norm = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
        if norm >= 0.5:
            qx, qy, qz, qw = qx / norm, qy / norm, qz / norm, qw / norm
            ux = 2.0 * (qx * qz - qw * qy)
            uy = 2.0 * (qy * qz + qw * qx)
            uz = 1.0 - 2.0 * (qx * qx + qy * qy)
            if uz > 0.5:
                return math.atan2(uy, uz), math.atan2(-ux, math.hypot(uy, uz))
            return None
    a_vals = [payload.get(f"linear_acceleration_{axis}") for axis in ("x", "y", "z")]
    if all(isinstance(v, (int, float)) and type(v) is not bool and math.isfinite(v) for v in a_vals):
        ax, ay, az = (float(v) for v in a_vals)
        norm = math.sqrt(ax * ax + ay * ay + az * az)
        if 6.0 <= norm <= 13.5 and az > 0.5 * norm:
            return math.atan2(ay, az), math.atan2(-ax, math.hypot(ay, az))
    return None


class S10Nodes:
    """Forward robot-domain ROS samples and native TCP state into Agent Core DDS."""
    def __init__(self, config, namespace, ros2):
        import json
        import time
        from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
        from rclpy.node import Node
        from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
        from drdds.msg import BatteryData, JointsData, MotionInfo
        from sensor_msgs.msg import CompressedImage, Imu, PointCloud2
        from std_msgs.msg import String

        self.json = json
        self._ros2 = ros2
        self.robot = Node("s10_pro_driver_robot", context=ros2.ctx_robot)
        ros2.executor_robot.add_node(self.robot)
        self.bridge = CoreBridge(os.environ.get("S10_CORE_FASTDDS_PROFILE", "/tmp/s10-pro-core-fastdds.xml"),
                                 int(config.get("ros", {}).get("core_domain_id") or 42))
        prefix = f"/{namespace}/" if namespace else "/"
        base = prefix
        self.topics = {
            "imu": {"topic": base + "state/imu", "format": "data/json"},
            # Direct ROS subscribers keep the original topic outside the card's two ports.
            "imu_legacy": {"topic": base + "imu", "format": "data/json"},
            # The camera_ prefix is reserved for internal video lanes.
            "imu_camera": {"name": "camera_imu", "topic": base + "camera/rgbd/imu",
                           "format": "sensor/imu",
                           "desc": "机身 IMU 六轴数据，供后续视觉惯性里程计开发使用"},
            "joints": {"topic": base + "joints", "format": "sensor/skeleton"},
            "joint_state": {"topic": base + "joint_state", "format": "data/json"},
            "loco_state": {"topic": base + "loco_state", "format": "data/json"},
            "odom": {"topic": base + "state/odom", "format": "state/odom"},
            "battery": {"topic": base + "battery", "format": "data/json"},
            "lidar_cloud": {"topic": base + "lidar_cloud", "format": "sensor/pointcloud"},
            "lidar_map": {"topic": base + "lidar_map", "format": "sensor/pointcloud"},
        }
        # Reporting is read-only. Keep serialization and bridge recovery off
        # the 10 Hz chassis worker, even if Core is offline.
        self.motion_events = deque(maxlen=64)
        self.motion_event_topic = None
        self._motion_heartbeat_at = 0.
        self.motion_result_topic = self.motion_result = None
        self._last_result_sent = None
        self._result_repeat_at = 0.
        if str(config.get('model_variant', 'standard')).lower() == 'pro':
            topic = base + 'state/motion_events'
            try:
                self._motion_event_pub = self.bridge.create_publisher(
                    'motion_events', topic, String, queue_depth=32, latest_only=False)
                self._motion_event_timer = self.robot.create_timer(.05, self._flush_motion_events)
                self.motion_event_topic = topic
                result_topic = base + 'state/motion_result'
                self._motion_result_pub = self.bridge.create_publisher(
                    'motion_events', result_topic, String, queue_depth=32, latest_only=False)
                self.motion_result_topic = result_topic
            except Exception as exc:
                print(f'[s10] motion report output unavailable: {exc}', flush=True)
        self._rtsp_sources = dict(config.get("camera_rtsp", {}))
        if set(self._rtsp_sources) != set(CAMERA_LANES):
            raise ValueError("camera_rtsp must define front, rear, left, and right camera lanes")
        self.topics.update({key: {"topic": base + key, "format": "image/jpeg"}
                            for key in CAMERA_LANES})
        self.publishers = {
            key: self.bridge.create_publisher(key, spec["topic"], String)
            for key, spec in self.topics.items() if key not in LIDAR_LANES
            and not key.startswith("camera_") and key != "imu_camera"
        }
        try:
            # A 40-slot FIFO covers 200 ms at 200 Hz with nonblocking writes.
            self.publishers["imu_camera"] = self.bridge.create_publisher(
                "imu_camera", self.topics["imu_camera"]["topic"], String,
                queue_depth=40, latest_only=False)
        except Exception as error:
            del self.topics["imu_camera"]
            print(f"[ros2] camera IMU publisher unavailable: {type(error).__name__}", flush=True)
        from std_msgs.msg import UInt8MultiArray
        self.lidar_publishers = {
            lane: self.bridge.create_publisher(lane, self.topics[lane]["topic"], UInt8MultiArray)
            for lane in LIDAR_LANES
        }
        self.lidar_publisher = self.lidar_publishers["lidar_cloud"]
        from sensor_msgs.msg import CompressedImage
        self.camera_publishers = {
            lane: self.bridge.create_publisher(lane, self.topics[lane]["topic"], CompressedImage)
            for lane in CAMERA_LANES
        }
        # Create the optional output last. A failed publisher must not be
        # registered as a stream or take the original velocity port offline.
        self.odom_output_error = None
        self._odom_warning_at = {}
        odometry_topic = base + "state/odometry"
        try:
            self.publishers["odom_state"] = self.bridge.create_publisher(
                "odom_state", odometry_topic, String)
        except Exception as exc:
            self._odom_failure("publisher_init", exc)
        else:
            self.topics["odom_state"] = {"topic": odometry_topic, "format": "data/json"}
        self.media_workers = None
        self._front_camera_frame = None
        self.camera_undistortion = CameraUndistortion(CAMERA_LANES)
        if config.get("media_workers", False):
            self.media_workers = MediaWorkers(self._handle_media_result)
            self.media_workers.camera_undistortion = self.camera_undistortion
            self.camera_undistortion.on_change = self.media_workers.restart_rtsp_camera
            for lane in LIDAR_LANES:
                self.media_workers.add_lidar(lane)
        topics = config.get("topics", {})
        # Sensor streams may publish best-effort; the sensor-data profile is
        # compatible with both best-effort and reliable writers.
        stream_qos = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST,
                                reliability=ReliabilityPolicy.BEST_EFFORT,
                                durability=DurabilityPolicy.VOLATILE)
        self._sensor_qos = stream_qos
        # Keep the lidar lanes independent from sensor callbacks.
        self._media_callback_groups = {
            lane: MutuallyExclusiveCallbackGroup() for lane in LIDAR_LANES
        }
        self._stream_lock = threading.Lock()
        self._stream_stats = {
            name: {"received": 0, "published": 0, "dropped": 0,
                   "last_received": None, "last_published": None,
                   "last_rate_log": time.monotonic(), "last_rate_count": 0,
                   "received_hz": 0.0, "published_hz": 0.0}
            for name in self.topics
        }
        self._motion_lock = threading.Lock()
        self.motion_sequence = 0
        self.motion_state = None
        self.motion_received_at = None
        self.gait_state = None
        self.body_height_m = None
        self.body_height_received_at = None
        self._imu_samples = deque(maxlen=250)
        self.relative_imu = self.relative_speed = self.relative_battery = None
        self.relative_history = deque(maxlen=11)
        self.lio_speed_history = deque(maxlen=20)
        self._display_pose = DisplayOdometry()
        self._odom_telemetry = OdomTelemetry()
        self._imu_preview_last = -math.inf
        self._imu_notice_enabled = True
        self._imu_notice_due = None
        imu_topic = topics.get("imu", "/IMU")
        self._source_topics = {
            "imu": imu_topic,
            "imu_legacy": imu_topic,
            "imu_camera": imu_topic,
            "joints": topics.get("joints", "/JOINTS_DATA_10HZ"),
            "joint_state": topics.get("joints", "/JOINTS_DATA_10HZ"),
            "battery": topics.get("battery", "/BATTERY_DATA"),
            "loco_state": topics.get("motion_info", "/MOTION_INFO"),
            "odom": topics.get("motion_info", "/MOTION_INFO"),
            "odom_state": topics.get("motion_info", "/MOTION_INFO"),
            "lidar_cloud": topics.get("lidar_cloud", topics.get("lidar", "/DEPTH_POINTS")),
            "lidar_map": topics.get("lidar_map", "/ACCUMULATED_POINTS_MAP"),
        }
        self._source_topics.update(self._rtsp_sources)
        self.camera_imu = CameraImu(imu_topic, CAMERA_MOUNTS["camera_front"])
        if "imu_camera" not in self.publishers:
            self.camera_imu.record_failure("bridge")
        self.robot.create_subscription(Imu, imu_topic, self._forward_imu, stream_qos)
        self.robot.create_subscription(JointsData, topics.get("joints", "/JOINTS_DATA_10HZ"), self._forward_joints, stream_qos)
        self.robot.create_subscription(BatteryData, topics.get("battery", "/BATTERY_DATA"), self._forward_battery, stream_qos)
        self.robot.create_subscription(MotionInfo, topics.get("motion_info", "/MOTION_INFO"), self._forward_loco_state, stream_qos)
        lidar_topics = topics.get("lidar_cloud", topics.get("lidar", "/DEPTH_POINTS"))
        lidar_map_topic = topics.get("lidar_map", "/ACCUMULATED_POINTS_MAP")
        self._lidar_map_topic = str(lidar_map_topic)
        lidar_topics = [lidar_topics] if isinstance(lidar_topics, str) else list(lidar_topics)
        self._lidar_topics = list(dict.fromkeys(
            topic for topic in lidar_topics if topic != self._lidar_map_topic))
        self.front_depth_input = None
        self._active_lidar_source = None
        self._lidar_source_last_seen = {}
        self._lidar_topic_stats = {}
        self._lidar_source_lock = threading.Lock()
        self._lidar_callback_groups = {}
        self._media_topic_subscriptions = set()
        self._media_topic_types = {}
        self._media_subscription_handles = {}
        self._media_subscriptions = []
        self._scan_media_topics()
        for topic in self._lidar_topics:
            self._subscribe_lidar_candidate(topic, PointCloud2)
        if self._lidar_map_topic not in self._media_topic_subscriptions:
            handle = self.robot.create_subscription(
                PointCloud2, self._lidar_map_topic, self._forward_lidar_map, self._sensor_qos,
                callback_group=self._media_callback_groups["lidar_map"])
            self._media_subscriptions.append(handle)
            self._media_topic_subscriptions.add(self._lidar_map_topic)
            self._media_topic_types[self._lidar_map_topic] = PointCloud2
            self._media_subscription_handles[self._lidar_map_topic] = handle
        print(f"[ros2] media subscriptions ready: lidar_topics={len(self._media_topic_subscriptions)} "
              "camera_transport=rtsp", flush=True)
        if hasattr(self.robot, "create_timer"):
            self._imu_status_timer = self.robot.create_timer(0.5, self._imu_unavailable)
            self._media_discovery_timer = self.robot.create_timer(2.0, self._scan_media_topics)
            if "odom_state" in self.publishers:
                self._odom_status_timer = self.robot.create_timer(.5, lambda: self._publish_odom_state())
        if self.media_workers is None:
            raise ValueError("media_workers must be enabled for RTSP camera streams")
        self._camera_owners_lock = threading.Lock()
        self._camera_owners = {lane: set() for lane in self._rtsp_sources}
        print(f"[rtsp] camera streams ready on-demand lanes={','.join(sorted(self._rtsp_sources))}",
              flush=True)

    def acquire_camera(self, lane, owner="card"):
        """Start pulling and undistorting one camera lane when its first consumer starts."""
        url = self._rtsp_sources.get(lane)
        if not url or self.media_workers is None:
            return False
        with self._camera_owners_lock:
            owners = self._camera_owners.setdefault(lane, set())
            owners.add(owner)
            running = (self.media_workers.rtsp_running(lane)
                       if hasattr(self.media_workers, "rtsp_running")
                       else len(owners) > 1)
            if not running:
                self.media_workers.add_rtsp_camera(lane, url)
                print(f"[rtsp] pulling {lane} from {url} (owner={owner})", flush=True)
        return True

    def release_camera(self, lane, owner="card"):
        """Stop pulling and undistorting one camera lane after its last consumer stops."""
        if lane not in self._rtsp_sources:
            return False
        should_stop = False
        with self._camera_owners_lock:
            owners = self._camera_owners.get(lane)
            if not owners or owner not in owners:
                return False
            owners.discard(owner)
            if not owners:
                should_stop = True
                if lane == "camera_front":
                    self._front_camera_frame = None
        if should_stop and self.media_workers is not None and hasattr(self.media_workers, "stop_rtsp_camera"):
            self.media_workers.stop_rtsp_camera(lane)
            print(f"[rtsp] stopped {lane}", flush=True)
        return True

    def camera_active(self, lane):
        with self._camera_owners_lock:
            return bool(self._camera_owners.get(lane))

    def robot_executor_status(self):
        return self._ros2.s10_robot_executor.status()

    def _scan_media_topics(self):
        """Discover PointCloud2 inputs as robot nodes start; cameras use RTSP."""
        try:
            discovered = self.robot.get_topic_names_and_types()
        except (AttributeError, RuntimeError):
            return
        from sensor_msgs.msg import PointCloud2
        for topic, type_names in discovered:
            types = set(type_names)
            if "sensor_msgs/msg/PointCloud2" in types:
                # Probe every PointCloud2 source, but keep the configured map
                # lane separate and publish only the selected cloud candidate.
                self._subscribe_lidar_candidate(topic, PointCloud2, discovered=True)
        # Reuse the graph scan only for discovery. Odometry has its own reader
        # and never runs on a LiDAR or camera callback.
        if "odom_state" in self.publishers:
            self._display_pose.observe(self.robot, discovered, self._sensor_qos)

    def _subscribe_lidar_candidate(self, topic, message_type, discovered=False):
        from rclpy.callback_groups import MutuallyExclusiveCallbackGroup

        if topic == self._lidar_map_topic or topic in self._media_topic_subscriptions:
            return
        if topic not in self._lidar_topics:
            self._lidar_topics.append(topic)
            self._source_topics["lidar_cloud"] = list(self._lidar_topics)
        callback_group = MutuallyExclusiveCallbackGroup()
        handle = self.robot.create_subscription(
            message_type, topic,
            lambda msg, source=topic: self._forward_lidar(source, msg), self._sensor_qos,
            callback_group=callback_group)
        self._lidar_callback_groups[topic] = callback_group
        self._media_subscriptions.append(handle)
        self._media_topic_subscriptions.add(topic)
        self._media_topic_types[topic] = message_type
        self._media_subscription_handles[topic] = handle
        if discovered:
            print(f"[ros2] discovered lidar_cloud candidate: {topic}", flush=True)

    def _record_stream(self, key, stage):
        now = time.time()
        monotonic_now = time.monotonic()
        with self._stream_lock:
            stats = self._stream_stats[key]
            stats[stage] += 1
            if stage in ("received", "published"):
                stats[f"last_{stage}"] = now
                previous_count = stats.setdefault(f"_{stage}_rate_count", stats[stage])
                previous_time = stats.setdefault(f"_{stage}_rate_time", monotonic_now)
                interval = monotonic_now - previous_time
                if interval >= 2.0:
                    stats[f"{stage}_hz"] = round((stats[stage] - previous_count) / interval, 1)
                    stats[f"_{stage}_rate_count"] = stats[stage]
                    stats[f"_{stage}_rate_time"] = monotonic_now
            first = stats[stage] == 1
            report_rate = (key in {*CAMERA_LANES, *LIDAR_LANES} and
                           monotonic_now - stats.get("last_rate_log", monotonic_now) >= 10.0)
            if report_rate:
                stats["last_rate_log"] = monotonic_now
                received_hz = stats.get("received_hz", 0.0)
                published_hz = stats.get("published_hz", 0.0)
                counts = (stats["received"], stats["published"], stats["dropped"])
        if first and stage == "received":
            source = (self._active_lidar_source if key == "lidar_cloud"
                      else self._source_topics[key])
            print(f"[ros2] first {key} sample received from {source}", flush=True)
        if first and stage == "published":
            print(f"[ros2] first {key} sample published to {self.topics[key]['topic']}", flush=True)
        if report_rate:
            print(f"[ros2] media rate lane={key} received_hz={received_hz:.1f} "
                  f"published_hz={published_hz:.1f} received={counts[0]} "
                  f"published={counts[1]} dropped={counts[2]}", flush=True)

    def stream_status(self):
        with self._stream_lock:
            result = {key: dict(value) for key, value in self._stream_stats.items()}
        for key, spec in self.topics.items():
            if key.startswith("camera_"):
                result[key]["robot_publishers"] = None
            else:
                try:
                    source = self._source_topics[key]
                    if key == "lidar_cloud":
                        source = self._lidar_topics
                    sources = [source] if isinstance(source, str) else list(source)
                    result[key]["robot_publishers"] = sum(
                        self.robot.count_publishers(topic) for topic in sources)
                except (AttributeError, RuntimeError, TypeError, ValueError):
                    result[key]["robot_publishers"] = None
            if key == "odom_state":
                # MotionInfo triggers each snapshot. Pose is independently optional.
                info = self._odom_telemetry.info()
                pose_source = info["pose_source"]
                try:
                    pose_publishers = self.robot.count_publishers(pose_source) if pose_source else None
                except (AttributeError, RuntimeError, TypeError, ValueError):
                    pose_publishers = None
                result[key].update(motion_source=self._source_topics[key],
                                   motion_publishers=result[key]["robot_publishers"],
                                   pose_source=pose_source, pose_publishers=pose_publishers,
                                   pose_reason=info["errors"].get("pose"))
            lane = self.bridge.stats(key)
            result[key]["bridge_enqueued"] = lane["enqueued"]
            result[key]["bridge_dropped"] = lane["dropped"]
            result[key]["bridge_alive"] = lane["alive"]
            result[key]["bridge_errors"] = lane.get("errors", 0)
            result[key]["bridge_last_error"] = lane.get("last_error")
            if self.media_workers is not None:
                if key in LIDAR_LANES:
                    result[key]["worker_alive"] = self.media_workers.is_alive(key)
                elif key.startswith("camera_"):
                    result[key]["worker_alive"] = self.media_workers.rtsp_alive(key)
            if key == "lidar_cloud":
                with self._lidar_source_lock:
                    result[key]["active_source"] = self._active_lidar_source
                    result[key]["source_probe"] = {
                        topic: {"received": stats["received"],
                                "stale_dropped": stats["stale_dropped"],
                                "age_s": max(0.0, time.monotonic() - stats["last_seen"])
                                if stats["last_seen"] is not None else None}
                        for topic, stats in self._lidar_topic_stats.items()
                    }
                    candidates = list(self._lidar_topics)
                result[key]["source_publishers"] = {
                    topic: self._count_publishers(topic) for topic in candidates
                }
            elif key == "lidar_map":
                result[key]["source"] = self._lidar_map_topic
                result[key]["source_publishers"] = self._count_publishers(self._lidar_map_topic)
            elif key.startswith("camera_"):
                result[key]["active_source"] = self._rtsp_sources.get(key)
                source = result[key]["active_source"]
                result[key]["source_publishers"] = None
        return result

    def _count_publishers(self, topic):
        try:
            return self.robot.count_publishers(topic)
        except (AttributeError, RuntimeError, TypeError, ValueError):
            return None

    def _flush_motion_events(self):
        from std_msgs.msg import String
        # CoreBridge creates its DDS publisher lazily on the first message.
        # Advertise while idle, otherwise the very first start event is lost
        # during discovery. Heartbeats are never motion observations.
        now = time.monotonic()
        if not self.motion_events and now >= self._motion_heartbeat_at:
            self.motion_events.append({'schema': 'motus.motion_event/1', 'phase': 'heartbeat'})
            self._motion_heartbeat_at = now + 1.
        # Immutable-by-replacement single-slot snapshot. Repaint for late
        # viewers; setup actions and idle discovery never overwrite a run.
        result = self.motion_result
        if result is not None and (result is not self._last_result_sent or now >= self._result_repeat_at):
            self._result_repeat_at = now + 1.
            self._last_result_sent = result
            try:
                msg = String()
                msg.data = json.dumps(result, allow_nan=False, separators=(',', ':'))
                self._motion_result_pub.publish(msg)
            except Exception as exc:
                print(f'[s10] motion result dropped: {exc}', flush=True)
        for _ in range(8):
            if not self.motion_events:
                break
            event = self.motion_events.popleft()
            try:
                msg = String()
                msg.data = json.dumps(event, allow_nan=False, separators=(',', ':'))
                self._motion_event_pub.publish(msg)
            except Exception as exc:
                # The consumer detects sequence gaps, never fill in lost poses.
                print(f'[s10] motion event dropped: {exc}', flush=True)
                break

    def _publish_json(self, key, value):
        from std_msgs.msg import String
        message = String()
        message.data = self.json.dumps(value, ensure_ascii=False, separators=(",", ":"), default=str)
        if self.publishers[key].publish(message) is False:
            self._record_stream(key, "dropped")
            return False
        self._record_stream(key, "published")
        return True

    def _odom_failure(self, stage, exc=None):
        # Expose the stage and exception type, never the input or exception payload.
        reason = type(exc).__name__ if exc is not None else "bridge_rejected"
        self.odom_output_error = f"odom_{stage}_failed: {reason}"
        now = time.monotonic()
        if now - self._odom_warning_at.get(stage, -math.inf) >= 60.:
            self._odom_warning_at[stage] = now
            print(f"[s10] {self.odom_output_error}", flush=True)

    def _publish_odom_state(self, twist=None, robot_ms=None):
        if "odom_state" not in self.publishers:
            return
        stage = "snapshot"
        try:
            if twist is None:
                state = self._odom_telemetry.timeout_snapshot()
                if state is None:
                    return
            else:
                self._record_stream("odom_state", "received")
                state = self._odom_telemetry.motion(twist, robot_ms, self._display_pose)
            stage = "publish"
            if self._publish_json("odom_state", state) is False:
                self._odom_failure(stage)
                return
            # An invalidation from the timer does not establish recovery.
            if twist is not None:
                self.odom_output_error = None
        except Exception as exc:
            self._odom_failure(stage, exc)
            self._record_stream("odom_state", "dropped")

    def _forward_imu(self, msg):
        self._record_stream("imu", "received")
        from common.vendor_runtime import jsonable
        values = jsonable(msg)
        self._record_stream("imu_legacy", "received")
        payload, source_stamp_ns = _body_imu_payload(values)

        # Share the body measurement before preview throttling or camera clock
        # checks. Odometry uses its own receipt time and per-field validity.
        if "odom_state" in self.publishers:
            self._odom_telemetry.observe_body(values)

        attitude = _imu_roll_pitch(payload)
        now = time.monotonic()
        with self._motion_lock:
            self.relative_imu = (source_stamp_ns, now, payload)
            if attitude is not None:
                self._imu_samples.append((source_stamp_ns, now, *attitude))
            if self._imu_notice_enabled:
                self._imu_notice_due = now + 0.5
        if "imu_camera" in self.publishers:
            self._forward_camera_imu(values, source_stamp_ns)
        if now - self._imu_preview_last >= 1.0 / 30.0:
            self._imu_preview_last = now
            self._publish_json("imu", imu_preview(values, source_stamp_ns))
        self._publish_json("imu_legacy", payload)

    def set_imu_notices(self, enabled):
        # The shared subscription continues to serve passive monitors and depth.
        with self._motion_lock:
            self._imu_notice_enabled = enabled
            self._imu_notice_due = time.monotonic() + 0.5 if enabled else None

    def _imu_unavailable(self):
        # Replace stale readings with a single unavailable notice per outage.
        with self._motion_lock:
            if self._imu_notice_due is None or time.monotonic() < self._imu_notice_due:
                return
            self._imu_notice_due = None
        self._publish_json("imu", imu_preview(None, None))

    def _forward_camera_imu(self, values, source_stamp_ns):
        # Keep failures on this FIFO independent of the shared body subscription.
        from std_msgs.msg import String
        self._record_stream("imu_camera", "received")
        stage = "sample"
        try:
            packet = self.camera_imu.sample(values, source_stamp_ns, time.monotonic_ns())
            if packet is None:
                self._record_stream("imu_camera", "dropped")
                return
            stage = "encoding"
            message = String()
            message.data = self.json.dumps(packet, ensure_ascii=False, separators=(",", ":"), allow_nan=False)
            stage = "bridge"
            accepted = self.publishers["imu_camera"].publish(message)
        except Exception as error:
            self.camera_imu.record_failure(stage, error)
            self._record_stream("imu_camera", "dropped")
            return
        if accepted is False:
            self.camera_imu.record_failure("bridge")
            self._record_stream("imu_camera", "dropped")
            return
        self._record_stream("imu_camera", "published")

    def body_pose_sample(self, source_stamp_ns=None, max_age_s=1.0):
        """Return latest ground-relative body height and IMU roll/pitch, or None if stale."""
        now = time.monotonic()
        with self._motion_lock:
            if (self.body_height_m is None or self.body_height_received_at is None
                    or now - self.body_height_received_at > max_age_s
                    or not self._imu_samples):
                return None
            height_m = self.body_height_m
            samples = tuple(self._imu_samples)
        chosen = None
        if type(source_stamp_ns) is int and source_stamp_ns > 0:
            best_diff = 500_000_000
            for item in samples:
                imu_src = item[0]
                if imu_src is not None:
                    diff = abs(imu_src - source_stamp_ns)
                    if diff <= best_diff:
                        best_diff = diff
                        chosen = item
        if chosen is None:
            latest = samples[-1]
            if now - latest[1] > max_age_s:
                return None
            chosen = latest
        elif now - chosen[1] > max_age_s:
            return None
        return {"height_m": height_m, "roll_rad": chosen[2], "pitch_rad": chosen[3]}

    def _forward_joints(self, msg):
        self._record_stream("joints", "received")
        self._record_stream("joint_state", "received")
        from common.vendor_runtime import jsonable
        values = jsonable(msg)
        data = values.get("data", {})
        joints = values.get("joints_data", data.get("joints_data", []) if isinstance(data, dict) else data)
        ordered = _order_joints(joints)
        motor_status = {"Joint": ordered}
        self._publish_json("joints", _skeleton_payload({"MotorStatus": motor_status}, raw_joints=ordered))
        flat = {}
        for index, joint in enumerate(ordered):
            name = JOINT_NAMES[index]
            for field, aliases in {
                "q": ("q", "position"), "dq": ("dq", "velocity"),
                "tau": ("tau", "torque"), "temperature": ("temperature", "motion_temp"),
                "driver_temp": ("driver_temp",), "data_id": ("data_id",),
                "status_word": ("status_word",),
            }.items():
                value = _joint_value(joint, *aliases)
                if value is not None:
                    flat[f"{name}_{field}"] = value
        self._publish_json("joint_state", flat)

    def _forward_battery(self, msg):
        self._record_stream("battery", "received")
        from common.vendor_runtime import jsonable
        values = jsonable(msg)
        batteries = values.get("data", []) if isinstance(values, dict) else []
        slots = batteries if isinstance(batteries, list) else []
        # Keep actual packs and their fields addressable by slot. Fixed-size
        # arrays such as battery_serialnum contain reserved zero entries;
        # retain those as one compact field instead of expanding them into
        # dozens of dashboard values.
        payload = {}
        zero_placeholders = {}
        for index, battery in enumerate(slots):
            if not isinstance(battery, dict):
                if _all_zero_placeholder(battery):
                    zero_placeholders[f"battery_{index}"] = {"all_zero": True}
                else:
                    payload[f"battery_{index}"] = {"value": battery}
                continue
            if _all_zero_placeholder(battery):
                zero_placeholders[f"battery_{index}"] = {"all_zero": True}
                continue
            pack = {}
            for field, value in battery.items():
                if isinstance(value, (list, tuple)) and value and all(
                        _all_zero_placeholder(item) for item in value):
                    zero_placeholders[f"battery_{index}_{field}"] = {
                        "all_zero": True, "length": len(value)}
                else:
                    pack[field] = value
            if pack:
                payload[f"battery_{index}"] = pack
        if zero_placeholders:
            payload["zero_placeholders"] = zero_placeholders
        levels = [pack.get('battery_level') for key, pack in payload.items() if key.startswith('battery_')]
        with self._motion_lock:
            self.relative_battery = ((min(levels), time.monotonic()) if levels and all(
                type(v) is int and 0 <= v <= 100 for v in levels) else None)
        self._publish_json("battery", payload)

    def _forward_loco_state(self, msg):
        self._record_stream("loco_state", "received")
        self._record_stream("odom", "received")
        from common.vendor_runtime import jsonable
        values = jsonable(msg)
        data = values.get("data", values)
        motion = data.get("motion_state", {}) if isinstance(data, dict) else {}
        gait = data.get("gait_state", {}) if isinstance(data, dict) else {}
        with self._motion_lock:
            self.motion_sequence += 1
            self.motion_state = motion.get("state") if isinstance(motion, dict) else None
            self.motion_received_at = time.monotonic()
            self.gait_state = gait.get("gait") if isinstance(gait, dict) else None
        self._publish_json("loco_state", data)
        motion_info = data.get("motion_info", data) if isinstance(data, dict) else {}
        def number(*names):
            for name in names:
                value = motion_info.get(name) if isinstance(motion_info, dict) else None
                if value is not None:
                    try:
                            number = float(value)
                            return number if math.isfinite(number) else None
                    except (TypeError, ValueError):
                        return None
            return None
        height_m = number("height", "Height")
        if height_m is not None and 0.02 <= height_m <= 1.2:
            with self._motion_lock:
                self.body_height_m = height_m
                self.body_height_received_at = time.monotonic()
        twist = [number("vel_x", "VelX"), number("vel_y", "VelY"), None,
                 None, None, number("vel_yaw", "VelYaw")]
        stamp = values.get("header", {}).get("stamp") if isinstance(values, dict) else None
        vendor_ms = None
        if isinstance(stamp, dict):
            sec, nanosec = stamp.get("sec"), stamp.get("nanosec")
            if (type(sec) is int and type(nanosec) is int
                    and 0 <= nanosec < 1_000_000_000):
                vendor_ms = sec * 1000 + nanosec // 1_000_000
        with self._motion_lock:
            self.relative_speed = (vendor_ms, time.monotonic(), (twist[0], twist[1], twist[5]))
            self.lio_speed_history.append(self.relative_speed)
            if self.motion_state not in (1, 17) or self.gait_state != NAVIGATION['Gait']:
                self.relative_history.clear()
            else:
                self.relative_history.append(self.relative_speed)
        from common.odom import resolve_stamp_ms
        stamp_ms, stamp_provenance = resolve_stamp_ms(
            vendor_ms=vendor_ms, received_ms=int(time.time() * 1000))
        self._publish_json("odom", build_sample(
            stamp_ms=stamp_ms, twist=twist,
            vendor={"motion_state": motion, "gait_state": gait, **stamp_provenance}))

        self._odom_telemetry.observe_velocity(twist)
        self._publish_odom_state(twist, vendor_ms)

    def _forward_lidar(self, source, msg=None):
        if msg is None:
            msg, source = source, None
        if source is not None:
            if source not in self._lidar_topics:
                return
            now = time.monotonic()
            with self._lidar_source_lock:
                stats = self._lidar_topic_stats.setdefault(
                    source, {"received": 0, "stale_dropped": 0, "last_seen": None})
                stats["received"] += 1
                stats["last_seen"] = now
                first_source_sample = stats["received"] == 1
                if self._active_lidar_source is None:
                    self._active_lidar_source = source
                elif source != self._active_lidar_source:
                    active_seen = self._lidar_source_last_seen.get(self._active_lidar_source, 0.0)
                    if (source == PREFERRED_LIDAR_SOURCE or
                            now - active_seen >= LIDAR_SOURCE_STALE_SECONDS):
                        self._active_lidar_source = source
                selected = source == self._active_lidar_source
                if selected:
                    self._lidar_source_last_seen[source] = now
            if first_source_sample:
                print(f"[ros2] first lidar_cloud candidate sample received from {source}", flush=True)
            # Depth uses the calibrated raw source regardless of the display selection.
            depth_input = self.front_depth_input
            if depth_input is not None and source == depth_input[0]:
                depth_input[1](msg)
            if not selected:
                return
        self._forward_lidar_packet("lidar_cloud", msg)

    def _forward_lidar_map(self, msg):
        """Forward only the configured accumulated map; never mix it with raw lidar."""
        self._forward_lidar_packet("lidar_map", msg)

    def _forward_lidar_packet(self, lane, msg):
        self._record_stream(lane, "received")
        if self.media_workers is not None:
            fields = [(field.name, field.offset, field.datatype, field.count)
                      for field in msg.fields]
            header = getattr(msg, "header", None)
            stamp = getattr(header, "stamp", None)
            media_header = ((getattr(header, "frame_id", "") if header else ""),
                            getattr(stamp, "sec", 0) if stamp else 0,
                            getattr(stamp, "nanosec", 0) if stamp else 0)
            submitted = self.media_workers.submit(
                lane, (media_header,
                           fields, msg.is_bigendian, msg.width, msg.height,
                           msg.row_step, msg.point_step, bytes(msg.data)))
            if not submitted:
                self._record_stream(lane, "dropped")
            return
        packet = self._pointcloud_packet(msg)
        if packet is None:
            self._record_stream(lane, "dropped")
            return
        from std_msgs.msg import UInt8MultiArray
        output = UInt8MultiArray()
        output.data = array.array("B", packet)
        self.lidar_publishers[lane].publish(output)
        self._record_stream(lane, "published")

    def _handle_media_result(self, lane, header, packet):
        if packet is None:
            self._record_stream(lane, "dropped")
            return
        if lane in LIDAR_LANES:
            from std_msgs.msg import UInt8MultiArray
            output = UInt8MultiArray()
            output.data = array.array("B", packet)
            self.lidar_publishers[lane].publish(output)
        else:
            from sensor_msgs.msg import CompressedImage
            output = CompressedImage()
            if header is None:
                import time as wall_time
                stamp = wall_time.time()
                output.header.frame_id = lane
                output.header.stamp.sec = int(stamp)
                output.header.stamp.nanosec = int((stamp % 1) * 1e9)
                self._record_stream(lane, "received")
            else:
                output.header.frame_id = header[0]
                output.header.stamp.sec = header[1]
                output.header.stamp.nanosec = header[2]
            output.format = "jpeg"
            output.data = packet
            self.camera_publishers[lane].publish(output)
            if lane == 'camera_front' and len(packet) <= 2 * 1024 * 1024:
                self._front_camera_frame = (self.camera_undistortion.generation(lane),
                                            time.monotonic(), bytes(packet))
        self._record_stream(lane, "published")

    def front_camera_frame(self):
        return self._front_camera_frame

    @staticmethod
    def _pointcloud_packet(msg):
        """Encode a bounded, spatially distributed sample for the cloud renderer."""
        fields = [(field.name, field.offset, field.datatype, field.count)
                  for field in msg.fields]
        return encode_pointcloud(fields, msg.is_bigendian, msg.width, msg.height,
                                 msg.row_step, msg.point_step, bytes(msg.data),
                                 MAX_LIDAR_RENDER_POINTS)

    def close(self):
        self._display_pose.close()
        if self.media_workers is not None:
            self.media_workers.close()
        self.robot.destroy_node()
        self.bridge.stop()


LOCO_STATES = {"stand_up": 1, "damp": 2, "stand_down": 4}
JOINT_NAMES = (
    "fl_hipx_joint", "fl_hipy_joint", "fl_knee_joint", "fl_wheel_joint",
    "fr_hipx_joint", "fr_hipy_joint", "fr_knee_joint", "fr_wheel_joint",
    "hl_hipx_joint", "hl_hipy_joint", "hl_knee_joint", "hl_wheel_joint",
    "hr_hipx_joint", "hr_hipy_joint", "hr_knee_joint", "hr_wheel_joint",
)
URDF_PATH = Path(__file__).with_name("resource") / "S10_kinematic.urdf"
MAX_LIDAR_RENDER_POINTS = 10000
JOINT_DIRECTIONS = (1, 1, -1, 1, 1, -1, 1, -1,
                    -1, 1, -1, 1, -1, -1, 1, -1)
JOINT_OFFSETS_DEG = (-35, -145, 156, 0, 35, -145, 156, 0,
                     -35, 145, -156, 0, 35, 145, -156, 0)
MODEL_REFERENCE_ANGLES = (0.0, -0.35, 0.65, 0.0,
                          0.0, -0.35, 0.65, 0.0,
                          0.0, 0.35, -0.65, 0.0,
                          0.0, 0.35, -0.65, 0.0)


def _model_joint_position(value, index):
    if value is None:
        return None
    try:
        return (float(value) * JOINT_DIRECTIONS[index]
                + math.radians(JOINT_OFFSETS_DEG[index])
                - MODEL_REFERENCE_ANGLES[index])
    except (TypeError, ValueError):
        return value


def _joint_value(joint, *keys):
    if not isinstance(joint, dict):
        return None
    for key in keys:
        if key in joint:
            return joint[key]
    return None


def _joint_name(value):
    if isinstance(value, (list, tuple)):
        try:
            return bytes(int(item) & 0xff for item in value).decode("ascii", "ignore").rstrip("\x00").upper()
        except (TypeError, ValueError):
            return ""
    return str(value or "").strip().upper()


_JOINT_ALIASES = {name.upper(): index for index, name in enumerate(JOINT_NAMES)}
_JOINT_ALIASES.update({
    f"{prefix}{axis}": index
    for index, (prefix, axis) in enumerate((
        ("FL", "HX"), ("FL", "HY"), ("FL", "KN"), ("FL", "WH"),
        ("FR", "HX"), ("FR", "HY"), ("FR", "KN"), ("FR", "WH"),
        ("HL", "HX"), ("HL", "HY"), ("HL", "KN"), ("HL", "WH"),
        ("HR", "HX"), ("HR", "HY"), ("HR", "KN"), ("HR", "WH"),
    ))
})


def _joint_index(joint):
    if not isinstance(joint, dict):
        return None
    name = _joint_name(joint.get("name", joint.get("Name", "")))
    # S10 firmware encodes motor indices as ASCII bytes (for example
    # [49, 53] -> "15").  data_id is a vendor message id, not an index.
    if name.isdigit():
        numeric = int(name)
        if 0 <= numeric < len(JOINT_NAMES):
            return numeric
    if name in _JOINT_ALIASES:
        return _JOINT_ALIASES[name]
    compact = name.replace("_JOINT", "").replace("_", "")
    if compact in _JOINT_ALIASES:
        return _JOINT_ALIASES[compact]
    try:
        data_id = int(joint.get("data_id", joint.get("DataId", -1)))
    except (TypeError, ValueError):
        data_id = -1
    if 0 <= data_id < len(JOINT_NAMES):
        return data_id
    return None


def _order_joints(raw_joints):
    if not isinstance(raw_joints, list):
        return [None] * len(JOINT_NAMES)
    ordered = [None] * len(JOINT_NAMES)
    names = [_joint_name(joint.get("name", joint.get("Name", "")))
             if isinstance(joint, dict) else "" for joint in raw_joints]
    numeric_names = [int(name) for name in names if name.isdigit()]
    use_numeric_names = (len(numeric_names) == len(JOINT_NAMES)
                         and len(set(numeric_names)) == len(JOINT_NAMES)
                         and set(numeric_names) == set(range(len(JOINT_NAMES))))
    indexed = ([int(name) if name.isdigit() else None for name in names]
               if use_numeric_names else [_joint_index(joint) for joint in raw_joints])
    usable = sum(index is not None for index in indexed)
    if usable:
        # Some firmware revisions number data_id from one through sixteen;
        # detect that convention only when the complete set is present.
        raw_ids = []
        for joint in raw_joints:
            try:
                raw_ids.append(int(joint.get("data_id", joint.get("DataId", -1))))
            except (AttributeError, TypeError, ValueError):
                pass
        if len(raw_ids) == len(JOINT_NAMES) and set(raw_ids) == set(range(1, len(JOINT_NAMES) + 1)):
            indexed = [int(joint.get("data_id", joint.get("DataId"))) - 1
                       if isinstance(joint, dict) else None for joint in raw_joints]
        for joint, index in zip(raw_joints, indexed):
            if index is not None and 0 <= index < len(ordered) and ordered[index] is None:
                ordered[index] = joint
        return ordered
    return (raw_joints + [None] * len(JOINT_NAMES))[:len(JOINT_NAMES)]


def _flatten_fields(value, prefix, output, omit_zero_placeholders=False):
    if isinstance(value, dict):
        for key, child in value.items():
            _flatten_fields(child, f"{prefix}_{key}", output, omit_zero_placeholders)
    elif isinstance(value, (list, tuple)):
        for index, child in enumerate(value):
            # Battery firmware reserves fixed-size array slots and fills them
            # with zero-valued records. Do not expose those placeholders as
            # dozens of dashboard fields, while retaining real non-zero cells.
            if omit_zero_placeholders and _all_zero_placeholder(child):
                continue
            _flatten_fields(child, f"{prefix}_{index}", output, omit_zero_placeholders)
    else:
        output[prefix] = value


def _all_zero_placeholder(value):
    if value is None or value is False or value == "":
        return True
    if isinstance(value, dict):
        values = value.values()
        return bool(value) and all(_all_zero_placeholder(item) for item in values)
    if isinstance(value, (list, tuple)):
        return bool(value) and all(_all_zero_placeholder(item) for item in value)
    if isinstance(value, (bytes, bytearray)):
        return bool(value) and not any(value)
    if isinstance(value, str):
        return not value.strip("\x00 ")
    return isinstance(value, (int, float)) and not isinstance(value, bool) and value == 0


def _skeleton_payload(items, raw_joints=None):
    motor_status = items.get("MotorStatus", {})
    if raw_joints is None:
        raw_joints = motor_status.get("Joint", []) if isinstance(motor_status, dict) else []
    if isinstance(raw_joints, dict):
        raw_joints = raw_joints.get("Joint", raw_joints.get("Data", []))
    raw_joints = _order_joints(raw_joints)
    joints = []
    for idx, name in enumerate(JOINT_NAMES):
        raw = raw_joints[idx] if idx < len(raw_joints) else None
        joints.append({
            "idx": idx, "name": name,
            "q": _model_joint_position(
                _joint_value(raw, "q", "Q", "position", "Position", "Pos", "Angle"), idx),
            "dq": _joint_value(raw, "dq", "DQ", "velocity", "Velocity", "Speed"),
            "tau": _joint_value(raw, "tau", "Tau", "torque", "Torque", "TorqueEst"),
            "temperature": _joint_value(raw, "temperature", "Temperature", "Temp", "motion_temp", "driver_temp"),
        })
    # Match the standard skeleton contract used by the other robot drivers.
    payload = {"format": "sensor/skeleton", "joint_count": len(joints), "joints": joints}
    motion = items.get("MotionStatus", {})
    try:
        roll, pitch, yaw = (float(motion[key]) for key in ("Roll", "Pitch", "Yaw"))
        cr, sr = math.cos(roll / 2), math.sin(roll / 2)
        cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
        cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
        payload["imu_quat"] = [cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy,
                               cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy]
    except (KeyError, TypeError, ValueError):
        pass
    return payload


class S10ModelPlugin:
    def get_tool(self):
        return tool("model", "resource", "云深处山猫 S10 官方 URDF 运动学模型，用于 joints 骨架渲染")
    def start(self): pass
    def stop(self): pass
    def dispatch(self, action, args):
        if action == "start":
            return {"state": "ready"}
        if action == "stop":
            return {"state": "idle"}
        if action == "info":
            return {"state": "ready"}
        if action == "model":
            return {"urdf": URDF_PATH.read_text(encoding="utf-8")}
        return None


class S10StatePlugin:
    def __init__(self, native, nodes=None):
        self.native, self.nodes = native, nodes
        self.camera_undistortion = getattr(nodes, "camera_undistortion", None)
        if self.camera_undistortion is None:
            self.camera_undistortion = CameraUndistortion(CAMERA_LANES)

    def _camera_info(self, name):
        optics = self.camera_undistortion.declaration(name)
        details = optics.pop("undistortion", {})
        return build_camera_info(
            topic=self.nodes.topics[name]["topic"], id=f"deeprobotics/s10_pro/{name}",
            format="image/jpeg", width=640, height=360,
            vendor={"transport": "rtsp", "undistortion": details,
                    "mounting": {"frame_id": "body", "position_m": list(CAMERA_MOUNTS[name]),
                                 "orientation_xyzw": None, "source": "vendor-spec",
                                 "intrinsics_range": CAMERA_INTRINSICS_RANGE,
                                 "coordinate_convention": {"x": "forward", "y": "left", "z": "up",
                                     "origin": "body geometric center shown in section 1.6"},
                                 "reference": "DeepRobotics S10 Hardware Development Manual v1.0.2, sections 1.6 and 1.9",
                                 "stream": {"width": 640, "height": 360, "fps_max": 15,
                                     "codec": "mjpeg", "source": "driver_output",
                                     "source_resolution": {"width": 1024, "height": 576, "fps": 30},
                                     "source_codec": "h264"}}}, **optics)
    def get_tools(self):
        cards = {
            "imu": "山猫 S10 本体 IMU · 线加速度与角速度预览，六轴算法口为视觉惯性里程计开发预留",
            "joints": "山猫 S10 16 个轮足关节角度（原生协议 10Hz）",
            "joint_state": "山猫 S10 轮足关节位置、速度、力矩和温度（原生协议 10Hz）",
            "loco_state": "山猫 S10 运动状态、步态、模式和速度（原生协议 10Hz）",
            "odom": "山猫 S10 机体速度里程计，第二口提供位姿、相对位移和累计里程",
            "battery": "山猫 S10 电池电量、电压、温度和充电状态",
            "lidar_cloud": "山猫 S10 原始实时激光雷达点云",
            "lidar_map": "山猫 S10 累积/定位点云地图",
        }
        topics = self.nodes.topics if self.nodes else {}
        for camera in (key for key in topics if key.startswith("camera_")):
            cards[camera] = f"山猫 S10 机载相机 {camera.removeprefix('camera_')} 图像流"
        definitions = []
        for name, description in cards.items():
            outputs = self._outputs(name) or None
            definition = tool(name, "sensor", description, topic_out=outputs)
            if name in CAMERA_MOUNTS and outputs:
                definition["camera_info"] = [self._camera_info(name)]
                definition["inputSchema"] = action_schema({
                    "start": ([], "开始相机图像流"), "stop": ([], "停止卡片"),
                    "info": ([], "相机参数和去畸变状态"),
                    "config": (["undistort"], "修改本相机去畸变设置；修改后重启下游视觉卡"),
                }, {"undistort": {"type": "boolean",
                                  "description": "广角畸变校正：true 开启，false 关闭"}})
                settings = self.camera_undistortion.settings(name)
                definition["configSchema"] = {"type": "object", "properties": {
                    "undistort": {"type": "boolean", "title": "广角畸变校正", "scope": "instance",
                                  "default": settings["undistort"]},
                }}
            definitions.append(definition)
        return definitions

    def _outputs(self, name):
        # Canvas wires select by index. Keep the preview and velocity first.
        topics = self.nodes.topics if self.nodes else {}
        if name not in topics:
            return []
        outputs = [topics[name]]
        if name == "imu" and "imu_camera" in topics:
            outputs.append(topics["imu_camera"])
        if name == "odom" and "odom_state" in self.nodes.publishers:
            outputs.append(topics["odom_state"])
        return outputs

    def _topic_result(self, name, state):
        result = {"state": state}
        outputs = self._outputs(name)
        if outputs:
            result["topic_out"] = outputs
        if name == "imu" and state == "ready" and hasattr(self.nodes, "camera_imu"):
            result["imu_status"] = self.nodes.camera_imu.status()
        return result

    def start(self): self.native.start()
    def stop(self):
        if self.nodes: self.nodes.close()
        self.native.close()
    def dispatch(self, action, args):
        name = args.get("_tool_name", "")
        if name in CAMERA_MOUNTS and action == "config":
            try:
                values = dict(args.get("config") or {})
                values.update({k: args[k] for k in ("undistort", "calibration") if k in args})
                changed = self.camera_undistortion.configure(name, values)
            except (ValueError, TypeError) as exc:
                return {"state": "error", "message": str(exc)}
            result = self._topic_result(name, "configured")
            result.update(config=self.camera_undistortion.settings(name), changed=changed,
                          undistortion=self.camera_undistortion.status(name))
            if self.nodes:
                result["camera_info"] = [self._camera_info(name)]
            return result
        if action == "start":
            self.native.start()
            if name == "imu" and hasattr(self.nodes, "set_imu_notices"):
                self.nodes.set_imu_notices(True)
            if name in CAMERA_MOUNTS and self.nodes and hasattr(self.nodes, "acquire_camera"):
                self.nodes.acquire_camera(name, "card")
            return self._topic_result(name, "running")
        if action == "stop":
            # The TCP client is shared by every S10 card and is closed only
            # when the driver bundle itself shuts down.
            if name == "imu" and hasattr(self.nodes, "set_imu_notices"):
                self.nodes.set_imu_notices(False)
            if name in CAMERA_MOUNTS and self.nodes and hasattr(self.nodes, "release_camera"):
                self.nodes.release_camera(name, "card")
            return self._topic_result(name, "idle")
        # A sensor call with empty arguments is dispatched using the tool name.
        if action == "info" or name == action == "odom":
            result = self._topic_result(name, "ready")
            if name in CAMERA_MOUNTS and self.nodes:
                result["camera_info"] = [self._camera_info(name)]
                result["undistortion"] = self.camera_undistortion.status(name)
                result["config"] = self.camera_undistortion.settings(name)
            if name == "odom":
                telemetry = getattr(self.nodes, "_odom_telemetry", None)
                result.update((telemetry or OdomTelemetry()).info())
                error = self.nodes.odom_output_error if self.nodes else None
                if self.nodes and "odom_state" not in self.nodes.publishers:
                    error = error or "odom_publisher_unavailable"
                if error:
                    result["errors"]["output"] = error
                    result["available"] = False
                    result["state"] = "error"
                # Navi caches this declaration. Advertise the receipt-time fallback
                # and keep each sample's actual clock in vendor.stamp_source.
                result["odom_interface"] = build_interface(
                    provides=["vx", "vy", "wz"], frame="body", rate_hz=20,
                    pose_drift="none", timing={"stamp_source": "received"})
                if result.get("topic_out"):
                    result["odom_interface"]["topic"] = result["topic_out"][0]["topic"]
            if name == "loco_state":
                result["odom_interface"] = build_interface(
                    provides=["vx", "vy", "wz"], frame="body", rate_hz=10,
                    pose_drift="none")
            return result
        reports = self.native.snapshot()["reports"]
        keys = {"imu": "1048577:15728640", "joints": "1048577:15728640",
                "joint_state": "1048577:15728640", "loco_state": "1048577:15728640",
                "battery": "1048578:15728640",
                }
        if name in LIDAR_LANES and self.nodes:
            return {"state": "streaming", **self.nodes.topics[name]}
        if name.startswith("camera_") and self.nodes:
            return {"state": "streaming", **self.nodes.topics[name]}
        if name not in keys: return {"state": "unsupported_card", "card": name}
        report = reports.get(keys[name])
        # Some firmware revisions serialize Type/Command as decimal strings,
        # while others use numeric JSON values.  Match both representations.
        if report is None:
            expected = tuple(int(part) for part in keys[name].split(":"))
            for candidate in reports.values():
                body = candidate.get("PatrolDevice", {}) if isinstance(candidate, dict) else {}
                try:
                    if (_protocol_int(body.get("Type")), _protocol_int(body.get("Command"))) == expected:
                        report = candidate
                        break
                except (TypeError, ValueError):
                    continue
        if not report: return {"state": "waiting_for_report", "report_key": keys[name]}
        items = report.get("PatrolDevice", {}).get("Items", {})
        if name in ("imu", "joints", "joint_state", "loco_state"):
            data = items.get("MotionStatus", {})
            if name == "imu": return {"acceleration_m_s2": [data.get("AccX"), data.get("AccY"), data.get("AccZ")], "angular_velocity_rad_s": [data.get("OmegaX"), data.get("OmegaY"), data.get("OmegaZ")], "orientation_rad": [data.get("Roll"), data.get("Pitch"), data.get("Yaw")]}
            if name == "joints": return _skeleton_payload(items)
            if name == "joint_state": return items.get("MotorStatus", {})
            basic_report = reports.get("1048676:15728640", {})
            basic_items = basic_report.get("PatrolDevice", {}).get("Items", {})
            basic = basic_items.get("BasicStatus", {})
            return {"motion_state": data, "basic_state": basic}
        if name == "battery": return {"batteries": items.get("BatteryList", [])}
        return items


def _velocity_frame(vx, vy, yaw_rad_s, *, z=0., roll=0., pitch=0.):
    """Single S10 velocity wire format. Convert degrees only at the loco UI boundary."""
    values = {'X': vx, 'Y': vy, 'Z': z, 'Roll': roll, 'Pitch': pitch, 'Yaw': yaw_rad_s}
    if (not all(math.isfinite(value) for value in values.values())
            or abs(vx) > 1.67 or abs(vy) > .4 or abs(yaw_rad_s) > 1.):
        raise ValueError('velocity exceeds documented limits: X=1.67 m/s, Y=0.4 m/s, yaw=57.3 degrees/s')
    return 0x00100001, 0x00110002, values


class S10MotionPlugin:
    ACTIONS = {
        "move": (["vx", "vy", "yaw_rate_deg_s", "duration"], "导航模式下按速度移动；偏航角速度使用度/秒；duration=-1 最多持续 60 秒"),
        "stop_move": ([], "立即发送零速度停止运动"),
        "stand_up": ([], "切换到站立状态"), "stand_down": ([], "切换到趴下状态"),
        "damp": ([], "切换到关节阻尼状态"), "gait": (["gait"], "切换步态；请先确认机器人完全停止"),
        "mode": (["mode"], "切换常规、导航或辅助控制模式"),
        "manual_control": (["x", "y", "z", "roll", "pitch", "yaw", "duration"],
                           "六轴归一化手动控制，各分量为-1到1的控制强度，不是角度；仅常规/辅助模式有效"),
    }
    def __init__(self, native, nodes=None):
        self.native = native
        self.nodes = nodes
        self.settings = S10ChassisSettings(native, nodes)
        self._servo = None
        self._condition = threading.Condition()
        self._active = None
        self.relative_result = None
        self.relative_gate = CompletionGate()
        self.prepare_retry_at = 0.
        self.stand_down_pending_until = 0.
        self.prepare_outcome = self.last_setup_action = None
        self.relative_stop_pending = False
        self._transition_lock = threading.Lock()
        self._active_transition = None
        self._shutdown = False
        self._thread = threading.Thread(target=self._stream_loop, daemon=True, name="s10-motion-stream")

    def _acp_callback(self, action_id, status, result):
        _notify_acp_async(action_id, status, result, "loco")

    def attach_servo(self, plugin):
        self._servo = plugin

    def relative_busy(self):
        with self._condition:
            return self.relative_stop_pending or bool(self._active and 'relative' in self._active)

    def is_moving(self):
        with self._condition:
            if self._active is not None or self.relative_stop_pending:
                return True
        with self._transition_lock:
            return self._active_transition is not None

    def _finish(self, active, status, result):
        if active and active.get("action_id"):
            self._acp_callback(active["action_id"], status, result)

    def _reported_motion_value(self, field):
        if field == "Gait":
            return self.settings.reported(field)
        if self.nodes and field == "MotionState":
            with self.nodes._motion_lock:
                value = self.nodes.motion_state
                return value, self.nodes.motion_sequence
        reports = self.native.snapshot().get("reports", {})
        for report in reports.values():
            body = report.get("PatrolDevice", {}) if isinstance(report, dict) else {}
            items = body.get("Items", {}) if isinstance(body, dict) else {}
            basic = items.get("BasicStatus", {}) if isinstance(items, dict) else {}
            if field in basic:
                try:
                    return int(basic[field]), id(report)
                except (TypeError, ValueError):
                    return basic[field], id(report)
        return None, None

    def standing_problem(self, max_age_s=1.0):
        """Return why the robot is not known to be freshly standing."""
        state = received_at = None
        if self.nodes is not None:
            with self.nodes._motion_lock:
                state = self.nodes.motion_state
                received_at = self.nodes.motion_received_at
        else:
            snapshot = self.native.snapshot()
            reports = snapshot.get("reports", {})
            received = snapshot.get("report_received_at", {})
            for key, report in reports.items():
                body = report.get("PatrolDevice", {}) if isinstance(report, dict) else {}
                items = body.get("Items", {}) if isinstance(body, dict) else {}
                basic = items.get("BasicStatus", {}) if isinstance(items, dict) else {}
                if "MotionState" in basic:
                    state = basic["MotionState"]
                    received_at = received.get(key)
                    break
        if state is None or received_at is None:
            return "没有可用的 MotionState，拒绝速度命令"
        age = time.monotonic() - received_at
        if age < 0 or age > max_age_s:
            return f"MotionState 已过期（{max(0.0, age):.2f}s），拒绝速度命令"
        try:
            state = int(state)
        except (TypeError, ValueError):
            return "MotionState 无效，拒绝速度命令"
        if state not in {1, 17}:
            return f"机器人当前 MotionState={state}，不是站立状态，拒绝速度命令"
        return ""

    def _finish_transition(self, action_id, status, result):
        with self._transition_lock:
            if not self._active_transition or self._active_transition["action_id"] != action_id:
                return
            self._active_transition = None
        self._finish({"action_id": action_id}, status, result)

    def _cancel_transition(self):
        with self._transition_lock:
            active = self._active_transition
            self._active_transition = None
        if active:
            self._finish(active, "cancelled", {"state": "cancelled", "reason": "stopped_or_replaced"})

    def _wait_transition(self, transition):
        deadline = time.monotonic() + transition["timeout"]
        while time.monotonic() < deadline:
            with self._transition_lock:
                if not self._active_transition or self._active_transition["action_id"] != transition["action_id"]:
                    return
            value, report = self._reported_motion_value(transition["field"])
            fresh = (report is not None and report >= transition["sent_at"]
                     if transition["field"] == "Gait" else report != transition["baseline_report"])
            if fresh and value in transition["expected"]:
                self._finish_transition(transition["action_id"], "completed", {
                    "state": "completed", "action": transition["action"],
                    "observed": {transition["field"]: value},
                })
                return
            time.sleep(0.1)
        self._finish_transition(transition["action_id"], "error", {
            "state": "error", "action": transition["action"],
            "message": f"timed out waiting for S10 {transition['field']} to reach {sorted(transition['expected'])}",
        })

    def _start_transition(self, action, send, field, expected, timeout=15):
        self._stop_stream()
        action_id = f"s10_{action}_{uuid4().hex}"
        _value, baseline_report = self._reported_motion_value(field)
        sent_at = time.monotonic()
        sent = send()
        transition = {"action_id": action_id, "action": action, "field": field,
                      "expected": set(expected), "timeout": timeout,
                      "baseline_report": baseline_report, "sent_at": sent_at}
        with self._transition_lock:
            self._active_transition = transition
        threading.Thread(target=self._wait_transition, args=(transition,), daemon=True,
                         name=f"s10-{action}-completion").start()
        return {**sent, "state": "accepted", "action_id": action_id, "completion_timeout": timeout}
    def get_tool(self):
        result = tool("loco", "actuator", "山猫 S10 运动控制。move 在导航步态下按米/秒和度/秒移动；manual_control 是常规/辅助模式的归一化六轴指令；stand_up 通常会自动进入 RL 运控状态。", action_schema(self.ACTIONS, {
            "gait": {"type": "string", "enum": list(GAITS)},
            "mode": {"type": "string", "enum": list(MODES)},
            "x": {"type": "number", "minimum": -1, "maximum": 1, "description": "前后方向归一化控制强度，不是速度值"},
            "y": {"type": "number", "minimum": -1, "maximum": 1, "description": "左右方向归一化控制强度，不是速度值"},
            "z": {"type": "number", "minimum": -1, "maximum": 1, "description": "高度方向归一化控制强度；基础步态不响应"},
            "roll": {"type": "number", "minimum": -1, "maximum": 1, "description": "翻滚方向归一化控制强度；基础步态不响应"},
            "pitch": {"type": "number", "minimum": -1, "maximum": 1, "description": "俯仰方向归一化控制强度；基础步态不响应"},
            "yaw": {"type": "number", "minimum": -1, "maximum": 1, "description": "偏航归一化控制强度，不是角度"},
            "vx": {"type": "number", "minimum": -1.67, "maximum": 1.67, "description": "前后线速度，范围 -1.67 至 1.67 m/s"},
            "vy": {"type": "number", "minimum": -0.4, "maximum": 0.4, "description": "左右横移速度，范围 -0.4 至 0.4 m/s"},
            "yaw_rate_deg_s": {"type": "number", "minimum": -57.29577951308232, "maximum": 57.29577951308232,
                                "description": "偏航角速度，范围 -57.30 至 57.30 度/秒；发送前转换为弧度/秒"},
            "duration": {"type": "number", "minimum": -1, "maximum": 60, "default": 1,
                         "description": "Seconds; -1 is a compatibility alias for 60 seconds; 0 stops immediately"},
        }))
        schema = result["inputSchema"]
        schema["x-completion"] = {"actions": ["move", "manual_control", "stand_up", "stand_down",
                                               "damp", "gait"], "timeout": 65}
        schema["x-resource"] = "base"
        _mark_dangerous(result, ("damp", "gait", "mode"))
        return result
    def start(self):
        with self._condition:
            if self._thread.is_alive():
                return
            self._shutdown = False
            self._thread = threading.Thread(target=self._stream_loop, daemon=True,
                                             name="s10-motion-stream")
            self._thread.start()
    def stop(self):
        self._stop_stream()
        with self._condition:
            self._shutdown = True
            self._condition.notify_all()
        if self._thread.is_alive(): self._thread.join(timeout=1)
    def _send_zero(self, kind=None):
        zero = {"X": 0.0, "Y": 0.0, "Z": 0.0, "Roll": 0.0, "Pitch": 0.0, "Yaw": 0.0}
        if kind in (None, "axis"): self.native.send(0x00100001, 0x00100002, zero)
        if kind in (None, "velocity"):
            return self.native.send(*_velocity_frame(0., 0., 0.))

    def _report_relative(self, active, phase, terminal=None):
        # Reporting must not block cancellation, alter ACP or fail a tick.
        try:
            self._queue_relative_event(active, phase, terminal)
        except Exception:
            active['seq'] += 1  # leave a detectable gap, not a fabricated sample

    def _queue_relative_event(self, active, phase, terminal):
        c = active['relative']
        if not isinstance(c, relative_move.RelativeController) or not getattr(self.nodes, 'motion_event_topic', None):
            return
        # Only accepted samples from the same controller segment. Do not
        # substitute a rejected speed-guard frame or derive a pose from time.
        sample = c.observed_pose
        x, y, yaw = sample.position
        event = {'schema': 'motus.motion_event/1', 'action_id': active['action_id'],
                 'seq': active['seq'], 'phase': phase, 'action': 'rotate' if c.angle else 'move',
                 'speed': c.speed, 'target_x_m': c.x, 'target_yaw_deg': math.degrees(c.angle),
                 'pose_source': c.start.segment[0], 'x_m': x, 'y_m': y,
                 'lio_yaw_rad': yaw, 'imu_yaw_rad': sample.yaw,
                 'elapsed_s': time.monotonic()-active['accepted_at']}
        combo = active.get('combo')
        if combo:
            # v1 has a single-axis target and no waypoint semantics.
            event.update(schema='motus.motion_event/2', action='move', combined=True, segment=combo.phase,
                         target_x_m=combo.move.x, target_yaw_deg=math.degrees(combo.angle))
        if terminal is not None:
            event.update({key: terminal[key] for key in ('state', 'reason', 'stop_confirmed', 'settled')})
        self.nodes.motion_events.append(event)
        active['seq'] += 1
        if getattr(self.nodes, 'motion_result_topic', None):
            view = self._motion_snapshot(c, event, terminal)
            if combo:
                view.update(combo.summary())
                view['x_cm'] = round(100*view['net_x_m'], 2)
                view['y_cm'] = round(100*view['net_y_m'], 2)
                view['displacement_cm'] = round(100*math.hypot(view['net_x_m'], view['net_y_m']), 2)
            self.nodes.motion_result = view

    @staticmethod
    def _motion_snapshot(c, event, terminal):
        turn = bool(c.angle)
        state = terminal['state'] if terminal else 'running'
        target = math.degrees(c.angle) if turn else c.x*100
        measured = math.degrees(c.turn) if turn else c.dx*100
        error = abs(target-measured) if turn else math.hypot(c.x-c.dx, c.dy)*100
        view = {'action': event['action'], 'state': state, 'phase': event['phase'],
                'target_met': c.target_met(),
                'unit': 'deg' if turn else 'cm', 'target': round(target, 2),
                'measured': round(measured, 2), 'abs_error': round(error, 2),
                'x_cm': round(c.dx*100, 2), 'y_cm': round(c.dy*100, 2),
                'displacement_cm': round(math.hypot(c.dx, c.dy)*100, 2),
                'imu_deg': round(math.degrees(c.turn), 2), 'lio_deg': round(math.degrees(c.heading), 2),
                'elapsed_s': round(terminal['elapsed_s'] if terminal else event['elapsed_s'], 2),
                'speed': c.speed, 'action_id': event['action_id']}
        if terminal:
            for key in ('reason', 'stop_confirmed', 'settled', 'zero_commands_sent',
                        'coast_radius_used', 'quiet_recovery', 'coast_spike_observed',
                        'lagged_launch', 'counter_pulse', 'lio_waited', 'lio_problem'):
                if key in terminal:
                    view[key] = terminal[key]
            for key in ('coast_x_m', 'rebound_m', 'reverse_lead_credit_m', 'reverse_stop_credit_m',
                        'reverse_plan_offset_m'):
                if terminal.get(key) is not None:
                    view[key[:-2]+'_cm'] = round(100*terminal[key], 2)
            if terminal.get('coast_angle_deg') is not None:
                view['coast_angle_deg'] = round(terminal['coast_angle_deg'], 2)
        return view

    def _relative_zero(self, active=None):
        self.relative_stop_pending = True
        result = self._send_zero('velocity')
        if result.get('state') != 'sent':
            raise RuntimeError('zero velocity not sent')
        self.relative_stop_pending = False
        if active is not None:
            active['zero_count'] += 1

    def _end_relative(self, status, reason):
        # Under _condition: serialize the last zero with cancellation and all ticks.
        active = self._active
        self._active = None
        if isinstance(active['relative'], relative_move.Preparation):
            prep = active['relative']
            prep.finish()
            self.prepare_outcome = (status, reason)
            self.last_setup_action = prep.action
            # Coalesce clicks crossing completion. Cancellation cannot recall an in-flight write.
            self.prepare_retry_at = time.monotonic() + 2.
            if prep.waiting:
                if prep.waiting == 'stand_down':
                    self.stand_down_pending_until = prep.since + 15.
                self.prepare_retry_at = max(self.prepare_retry_at, prep.since + (8 if prep.waiting == 'stand_up' else 4))
        else:
            try:
                self._relative_zero(active)
            except Exception as exc:
                status, reason = 'error', f'STOP_UNCONFIRMED: {exc}; {reason}'
        self.relative_result = {**active.get('combo', active['relative']).result(), 'action_id': active['action_id'],
                                'state': status, 'reason': reason}
        self.relative_result['elapsed_s'] = time.monotonic()-active['accepted_at']
        if isinstance(active['relative'], relative_move.RelativeController):
            # TCP send confirmation is not a physical stop acknowledgement.
            self.relative_result.update(zero_commands_sent=active['zero_count'],
                                        stop_confirmed=not self.relative_stop_pending and active['zero_count'] > 0)
            self._report_relative(active, 'terminal', self.relative_result)
        _notify_acp_async(active['action_id'], status, self.relative_result.copy(), relative_move.NAME,
                          self.relative_gate)

    def _relative_tick(self, command):
        controller = command['relative']
        try:
            if isinstance(controller, relative_move.Preparation):
                if controller.step(self):
                    self._end_relative('completed', controller.success_reason)
                else:
                    command['next_send'] = time.monotonic() + .1
                return
            try:
                sample = relative_move.feedback(self, controller.trial_bias, source=controller.start.segment[0])
            except ControlPoseUnavailable as exc:
                controller.lio_problem = exc.reason
                now = time.monotonic()
                if not (exc.briefly_stale and command['zero_count'] > 0 and controller.wait_for_lio(now)):
                    raise
                # Retain ownership but do not publish the old pose as a new observation.
                self._relative_zero(command)
                command['next_send'] = now + .1
                return
            now = time.monotonic()
            if controller.guard_zero_at is not None:
                observed = controller.observe_guard_stop(sample, now)
                self._report_relative(command, 'coasting')
                if observed:
                    self._end_relative('error', 'UNEXPECTED_MOTION')
                else:
                    command['next_send'] = now + .1
                return
            combo = command.get('combo')
            if combo and combo.phase == 'handoff' and not combo.check_handoff(sample, now):
                self._relative_zero(command)
                command['next_send'] = time.monotonic() + .1
                return
            velocity = controller.step(sample, now)
            if velocity is None and combo and combo.phase == 'translate':
                # Keep the same lease, action ID, source, deadline and ACP gate.
                # Never issue yaw on the tick that completes translation.
                self._relative_zero(command)
                command['relative'] = combo.begin_turn(sample, time.monotonic(), command['zero_count'])
                self._report_relative(command, 'coasting')
                command['next_send'] = time.monotonic() + .1
                return
            if velocity is not None:
                vx, vy, wz = velocity
                if vy != 0. or (controller.angle and vx != 0.):
                    raise ValueError('UNSUPPORTED_MOTION_AXES')
                expiry = min(controller.deadline, now + .1, *(at + relative_move.MAX_AGE for _, at in sample.clocks))
                sent = self.native.send(*_velocity_frame(vx, 0., wz), valid_until=expiry)
                if sent.get('state') != 'sent':
                    raise RuntimeError('velocity not sent')
                if velocity == relative_move.ZERO and controller.zero_since is not None:
                    command['zero_count'] += 1
                self._report_relative(command, 'coasting' if controller.zero_since is not None else 'tracking')
                command['next_send'] = now + .1
                return
        except Exception as exc:
            reason = str(exc)
            if isinstance(controller, relative_move.RelativeController) and controller.angle:
                if controller.guard_zero_at is not None:
                    reason = f'UNEXPECTED_MOTION; observation: {reason}'
                elif reason == 'UNEXPECTED_MOTION' and controller.motion_guard is not None:
                    # First stop immediately. Keep base ownership only for a short
                    # read-only coast measurement; this action can never resume.
                    try:
                        self._relative_zero(command)
                    except Exception as stop_exc:
                        reason = f'UNEXPECTED_MOTION; first zero failed: {stop_exc}'
                    else:
                        controller.guard_stopped(time.monotonic())
                        self._report_relative(command, 'coasting')
                        command['next_send'] = controller.guard_zero_at + .1
                        return
            self._end_relative('error', reason)
            return
        self._end_relative('completed', 'target_settled')

    def _stop_stream(self, send_both=False):
        self._cancel_transition()
        with self._condition:
            if self.relative_busy():
                if self._active:
                    self._end_relative('cancelled', 'stop_move')
                else:
                    self._relative_zero()
                if self.relative_stop_pending:
                    raise RuntimeError('STOP_UNCONFIRMED')
                if send_both:
                    self._send_zero('axis')
                return
            active = self._active
            self._active = None
            self._condition.notify_all()
        stop_error = None
        try:
            if send_both: self._send_zero()
            elif active: self._send_zero(active["kind"])
        except Exception as exc:
            stop_error = exc
        if active:
            if stop_error:
                self._finish(active, "error", {"state": "error", "message": f"zero command failed: {stop_error}"})
            else:
                self._finish(active, "cancelled", {"state": "cancelled", "reason": "stopped_or_replaced"})
        if stop_error:
            raise stop_error
    def _stream_loop(self):
        while True:
            with self._condition:
                while not self._shutdown and self._active is None: self._condition.wait()
                if self._shutdown: return
                command = self._active
                now = time.monotonic()
                if 'relative' in command:
                    delay = command['next_send'] - now
                    if delay > 0:
                        self._condition.wait(delay)
                    else:
                        self._relative_tick(command)
                    continue
                if now >= command["deadline"]:
                    self._active = None
                    try:
                        self._send_zero(command["kind"])
                    except Exception as exc:
                        self._finish(command, "error", {"state": "error", "message": f"zero command failed: {exc}"})
                    else:
                        self._finish(command, "completed", {"state": "completed", "reason": "duration_elapsed"})
                    continue
                delay = command["next_send"] - now
                if delay > 0:
                    self._condition.wait(min(delay, command["deadline"] - now))
                    continue
                try:
                    self.native.send(command["type"], command["command"], command["items"])
                    command["next_send"] = time.monotonic() + 0.1
                except Exception as exc:
                    self._active = None
                    try:
                        self._send_zero(command["kind"])
                    except Exception as stop_exc:
                        exc = RuntimeError(f"{exc}; zero command failed: {stop_exc}")
                    self._finish(command, "error", {"state": "error", "message": str(exc)})
    def dispatch(self, action, args):
        # Keep servo resume/start outside the pause-to-ownership transition.
        if self._servo is not None and action not in {"start", "info"}:
            with self._servo.chassis_lifecycle:
                return self._dispatch(action, args)
        return self._dispatch(action, args)

    def _dispatch(self, action, args):
        duration = None
        if action in {'move', 'manual_control', 'axis'}:
            raw = args.get('duration', 1)
            try:
                duration = float(raw)
            except (TypeError, ValueError, OverflowError):
                raise ValueError('duration must be within [-1, 60]') from None
            if isinstance(raw, bool) or not -1 <= duration <= 60:
                raise ValueError('duration must be within [-1, 60]')
        if duration != 0 and action not in {'info', 'stop', 'stop_move', 'damp'} and self.relative_busy():
            return {'ok': False, 'code': 'BASE_BUSY', 'error': 'stop loco_relative_move first'}
        if action in {"damp", "gait", "mode"}:
            error = _confirmation_error(action, args)
            if error:
                return error
        if self._servo is not None and action not in {"start", "info"}:
            error = self._servo.pause_for_explicit_command(action)
            if error and duration != 0 and action not in {"stop", "stop_move"}:
                return error
        if action == "start":
            error = _plaintext_start_error(self.native)
            if error:
                return error
            self.start()
            return {"state": "ready"}
        if action == "stop":
            self._stop_stream()
            return {"state": "idle"}
        if action == "info": return {"state": "ready"}
        if action == "stop_move":
            self._stop_stream(send_both=True)
            return {"state": "stopped", "sent_zero_to": ["axis", "velocity"]}
        transition_actions = {
            "stand_up": ("MotionState", {1, 17}),
            "stand_down": ("MotionState", {4}),
            "damp": ("MotionState", {2}),
        }
        if action in LOCO_STATES:
            field, expected = transition_actions.get(action, (None, None))
            if field:
                return self._start_transition(action, lambda: self.native.send(
                    0x00100001, 0x00200002, {"MotionParam": LOCO_STATES[action]}), field, expected)
        if action == "gait":
            value = GAITS[args["gait"]]
            return self._start_transition(action, lambda: self.settings.send("Gait", value), "Gait", {value})
        if action == "mode":
            self._stop_stream()
            return self.settings.send("ControlUsageMode", MODES[args["mode"]])
        if action in ("manual_control", "axis", "move"):
            axes = ("x", "y", "z", "roll", "pitch", "yaw")
            wire_names = {"x": "X", "y": "Y", "z": "Z", "roll": "Roll", "pitch": "Pitch", "yaw": "Yaw"}
            is_manual = action in ("manual_control", "axis")
            yaw_rate = args.get("yaw_rate_deg_s", math.degrees(float(args.get("vyaw", 0))))
            items = {wire_names[key]: float(args.get(key if is_manual else {"x": "vx", "y": "vy", "yaw": "_yaw_rate"}.get(key, key), 0)) for key in axes}
            if action == "move":
                kind = 'velocity'
                message_type, command, items = _velocity_frame(
                    items['X'], items['Y'], math.radians(float(yaw_rate)),
                    z=items['Z'], roll=items['Roll'], pitch=items['Pitch'])
            else:
                if any(abs(value) > 1 for value in items.values()): raise ValueError("axis values must be within [-1, 1]")
                kind, message_type, command = "axis", 0x00100001, 0x00100002
            if duration == 0:
                self._stop_stream(send_both=True)
                return {"state": "stopped", "sent_zero_to": ["axis", "velocity"]}
            self._stop_stream()
            if action == "move":
                for field, value in NAVIGATION.items():
                    self.settings.send(field, value)
            action_name = "manual_control" if is_manual else action
            action_id = f"s10_{action_name}_{uuid4().hex}"
            sent = self.native.send(message_type, command, items)
            with self._condition:
                now = time.monotonic()
                self._active = {"kind": kind, "type": message_type, "command": command, "items": items,
                                "deadline": now + (60 if duration == -1 else duration), "next_send": now + 0.1,
                                "action_id": action_id}
                self._condition.notify_all()
            return {**sent, "state": "streaming", "frequency_hz": 10,
                    "duration": 60 if duration == -1 else duration, "auto_stop": True,
                    "action_id": action_id}
        return None


class S10RelativeMovePlugin:
    """Expose a separate card, but let loco's single velocity worker own the base."""
    def __init__(self, motion, servo, config):
        self.motion, self.servo = motion, servo
        self.allow_live = config.get('allow_live') is True
        self.rotation_test_only = config.get('rotation_test_only') is not False
        # Never carry an old rotation-only calibration over to unrestricted motion.
        self.trial_bias = config.get('rotation_test_bias_m_s' if self.rotation_test_only else 'standing_bias_m_s')
        self.lio_enable = relative_move.LioEnable(config.get('lio_enable_command'), servo)
        self.lio_on_start = config.get('lio_enable_on_start') is True
        self.lio_on_prepare = config.get('lio_enable_on_prepare') is True
        self.allow_trim = config.get('allow_translation_trim') is True
        self.allow_move_rotate = config.get('allow_move_rotate') is True and not self.rotation_test_only

    def get_tool(self):
        definition = relative_move.definition(allow_move_rotate=self.allow_move_rotate)
        topic = getattr(self.motion.nodes, 'motion_event_topic', None)
        if topic:
            definition['topic_out'] = [{'topic': topic, 'format': 'data/json',
                                        'desc': '原始运动事件与实测位姿'}]
            result = getattr(self.motion.nodes, 'motion_result_topic', None)
            if result:
                # Canvas 查看数据流 opens the first resolved output, not a picker.
                definition['topic_out'].insert(0, {'topic': result, 'format': 'data/json',
                                                   'desc': '运动结果：目标、实测、误差、停稳（cm / °）'})
        return definition

    def response_sent(self, action_id):
        if isinstance(action_id, AdmittedAction):
            self.motion.relative_gate.release(action_id)

    def start(self):
        if self.lio_on_start:
            with self.servo.chassis_lifecycle:
                self.lio_enable.request(self.motion.nodes)

    def stop(self):
        self.dispatch('stop_move', {})

    def _new_controller(self, goal, speed='normal'):
        sample = relative_move.feedback(self.motion, self.trial_bias)
        return relative_move.RelativeController(goal, sample, time.monotonic(),
                                                rotation_test_only=self.rotation_test_only,
                                                trial_bias=self.trial_bias, speed=speed, allow_trim=self.allow_trim)

    def _check_rotation(self):
        # Check the same admission path without allocating an action or sending a command.
        blockers = []
        if not self.allow_live:
            blockers.append('LIVE_DISABLED')
        if os.getenv('S10_MOTION_ENABLED') != '1':
            blockers.append('MOTION_DISABLED')
        with self.servo.chassis_lifecycle:
            if self.servo.base_in_use():
                blockers.append('BASE_BUSY')
            if self.motion._shutdown or not self.motion._thread.is_alive():
                blockers.append('WORKER_UNAVAILABLE')
            try:
                self._new_controller((0., 0., math.radians(5)))
            except (ValueError, RuntimeError) as exc:
                blockers.append(str(exc))
        return {'ready': not blockers, 'blockers': blockers, 'allow_live': self.allow_live,
                'rotation_test_only': self.rotation_test_only,
                'trial_bias_configured': self.trial_bias is not None,
                'max_angle_deg': relative_move.TEST_ANGLE_DEG if self.rotation_test_only else 360,
                'max_yaw_rate_rad_s': relative_move.TEST_YAW_RATE if self.rotation_test_only else .4}

    def dispatch(self, action, args):
        motion = self.motion
        if action == 'start':
            return {'state': 'ready', 'allow_live': self.allow_live, 'rotation_test_only': self.rotation_test_only}
        if action == 'check_rotation':
            return self._check_rotation()
        if action == 'check_lio':
            nodes = motion.nodes
            if nodes is None:
                return {'lio_ready': False, 'code': 'ROS_UNAVAILABLE'}
            result = nodes._display_pose.control_diagnostics()
            try:
                services = dict(nodes.robot.get_service_names_and_types())
                visible = 'drdds/srv/StdSrvInt32' in services.get('/LIO_ENABLE', ())
            except (AttributeError, RuntimeError):
                visible = None
            with self.servo.chassis_lifecycle, motion._condition:
                request = self.lio_enable.status()
            return {**result, 'enable_service_visible': visible, 'request': request,
                    'enable_on_prepare': self.lio_on_prepare, 'enable_on_start': self.lio_on_start}
        if action in {'stand_up', 'prepare', 'stand_down', 'enable_lio'}:
            try:
                args = relative_move.action_args(action, args)
            except ValueError as exc:
                return {'ok': False, 'code': 'INVALID_ARGUMENT', 'error': str(exc)}
            error = _confirmation_error(action, args)
            if error:
                return error
        if action == 'enable_lio':
            with self.servo.chassis_lifecycle:
                if self.servo.base_in_use():
                    return {'ok': False, 'code': 'BASE_BUSY'}
                return self.lio_enable.request(motion.nodes)
        if action in {'status', 'info'}:
            with motion._condition:
                current = motion._active or {}
                if 'relative' in current:
                    result = {**current.get('combo', current['relative']).result(), 'state': 'running',
                              'action_id': current['action_id']}
                else:
                    result = motion.relative_result or {'state': 'idle'}
                ports = ({'topic_out': self.get_tool().get('topic_out', []), 'allow_move_rotate': self.allow_move_rotate}
                         if action == 'info' else {})
                return {**result, **ports, 'allow_live': self.allow_live,
                        'rotation_test_only': self.rotation_test_only, 'stop_pending': motion.relative_stop_pending}
        if action in {'stop_move', 'stop'}:
            with self.servo.chassis_lifecycle, motion._condition:
                self.lio_enable.cancel()
                if motion.relative_busy():
                    try:
                        motion._stop_stream()
                    except Exception as exc:
                        return {'ok': False, 'code': 'STOP_UNCONFIRMED', 'error': str(exc)}
                return {'state': 'idle'}
        preparing = action in ('stand_up', 'prepare', 'stand_down')
        if not preparing and action not in {'move', 'rotate'}:
            return None
        try:
            goal = None if preparing else relative_move.target(action, args)
        except ValueError as exc:
            return {'ok': False, 'code': 'INVALID_ARGUMENT', 'error': str(exc)}
        if not self.allow_live:
            return {'ok': False, 'code': 'LIVE_DISABLED', 'error': 'loco_relative_move.allow_live is false'}
        if os.getenv('S10_MOTION_ENABLED') != '1':
            return {'ok': False, 'code': 'MOTION_DISABLED', 'error': 'S10_MOTION_ENABLED must be 1'}
        if not preparing and self.rotation_test_only and (
                action != 'rotate' or abs(goal[2]) > math.radians(relative_move.TEST_ANGLE_DEG)):
            return {'ok': False, 'code': 'ROTATION_TEST_ONLY',
                    'error': 'Commissioning only permits rotate with magnitude 5–15 degrees'}
        combined = action == 'move' and goal[2] != 0.
        if combined and not self.allow_move_rotate:
            return {'ok': False, 'code': 'COMBINED_MOVE_DISABLED'}
        if not preparing:
            error = _confirmation_error(action, args)
            if error:
                return error
        with self.servo.chassis_lifecycle:
            if preparing:
                with motion._condition:
                    active = motion._active or {}
                    prep = active.get('relative')
                    if isinstance(prep, relative_move.Preparation) and prep.action == action:
                        # A second action_id would register another pending ACP completion.
                        return {**prep.result(), 'state': 'running', 'duplicate': True,
                                'current_action_id': active['action_id']}
            if self.servo.base_in_use():
                return {'ok': False, 'code': 'BASE_BUSY', 'error': 'stop other base tasks first'}
            with motion._condition:
                if motion._shutdown or not motion._thread.is_alive():
                    return {'ok': False, 'code': 'WORKER_UNAVAILABLE'}
                try:
                    if time.monotonic() < motion.stand_down_pending_until:
                        return {'ok': False, 'code': 'STAND_DOWN_PENDING'}
                    if self.lio_enable.timer is not None:
                        return {'ok': False, 'code': 'LIO_REQUEST_PENDING'}
                    if preparing:
                        remaining = motion.prepare_retry_at - time.monotonic()
                        next_step = (action in ('prepare', 'stand_down') and motion.last_setup_action == 'stand_up'
                                     and motion.prepare_outcome == ('completed', 'standing_confirmed'))
                        if remaining > 0 and not next_step:
                            last_state, last_reason = motion.prepare_outcome
                            return {'state': 'debounced', 'duplicate': True, 'retry_after_ms': math.ceil(remaining*1000),
                                    'last_state': last_state, 'last_reason': last_reason}
                        if action == 'stand_up':
                            controller = relative_move.StandUp(motion, self.trial_bias)
                        elif action == 'stand_down':
                            controller = relative_move.StandDown(motion, self.trial_bias)
                        else:
                            if self.lio_on_prepare and self.lio_enable.command is None:
                                return {'ok': False, 'code': 'LIO_ENABLE_NOT_CONFIGURED'}
                            controller = relative_move.Preparation(
                                motion, self.trial_bias, self.lio_enable if self.lio_on_prepare else None)
                    else:
                        first = (goal[0], 0., 0.) if combined else goal
                        controller = self._new_controller(first, args.get('speed', 'normal'))
                        if combined:
                            combo = relative_move.MoveRotate(controller, goal[2])
                except (ValueError, RuntimeError) as exc:
                    return {'ok': False, 'code': 'NOT_READY', 'error': str(exc)}
                action_id = f's10_relative_{uuid4().hex}'
                accepted = time.monotonic()
                motion.relative_gate.open(action_id)
                motion._active = {'relative': controller, 'action_id': action_id, 'accepted_at': accepted,
                                  'zero_count': 0, 'seq': 0, 'next_send': accepted + .1}
                if combined:
                    motion._active['combo'] = combo
                motion._report_relative(motion._active, 'start')
                motion._condition.notify_all()
                return {'state': 'accepted', 'action_id': AdmittedAction(action_id)}


class S10NavigationPlugin:
    CONFIRM_ACTIONS = {"goal", "route", "localize"}
    ACTIONS = {
        "goal": (["x", "y", "z", "yaw_degrees", "point_type", "gait", "speed", "reverse", "avoid_obstacles", "autonomous"], "前往设备当前已加载地图中的目标点；不负责建图；航向角使用角度制"),
        "route": (["waypoints", "gait", "speed", "reverse", "avoid_obstacles", "autonomous"], "按顺序执行多个地图目标点；各点使用米和度；不负责建图"),
        "cancel": ([], "取消当前导航任务"), "status": ([], "查询导航任务状态"),
        "localize": (["x", "y", "z", "yaw_degrees"], "按地图坐标初始化/重置定位；航向角使用角度制"),
        "pose": ([], "查询机器人地图坐标和姿态"),
        "perception_status": ([], "查询定位与避障状态"),
    }
    def __init__(self, native):
        self.native = native
        self._servo = None
        self._goal_lock = threading.Lock()
        self._active_goal = None
        self._localizing = 0

    def attach_servo(self, plugin):
        self._servo = plugin

    def is_moving(self):
        with self._goal_lock:
            return self._active_goal is not None or self._localizing > 0

    def get_tool(self):
        result = tool("navigation", "actuator", "山猫 S10 Pro 地图导航：使用设备当前已加载的地图和定位，不提供建图；目标导航和定位初始化需要显式 confirm=true。角度输入/输出均为度。", action_schema(self.ACTIONS, {
            "x": {"type": "number"}, "y": {"type": "number"}, "z": {"type": "number", "default": 0},
            "yaw_degrees": {"type": "number", "description": "地图坐标系中的目标朝向，单位为度"}, "point_type": {"type": "integer", "enum": [0, 1, 2, 3, 4], "default": 1},
            "gait": {"type": "string", "enum": ["navigation_flat", "navigation_stairs"], "default": "navigation_flat"},
            "speed": {"type": "integer", "enum": [0, 1, 2], "default": 0}, "reverse": {"type": "boolean", "default": False},
            "avoid_obstacles": {"type": "boolean", "default": True}, "autonomous": {"type": "boolean", "default": False},
            "waypoints": {"type": "array", "minItems": 1, "maxItems": 64,
                          "items": {"type": "object", "required": ["x", "y", "yaw_degrees"],
                                    "properties": {"x": {"type": "number"}, "y": {"type": "number"},
                                                   "z": {"type": "number", "default": 0},
                                                   "yaw_degrees": {"type": "number"},
                                                   "point_type": {"type": "integer", "enum": [0, 1, 2, 3, 4], "default": 1}}}},
            "confirm": {"type": "boolean", "description": "Required true for goal navigation and localization changes."},
        }))
        _mark_dangerous(result, self.CONFIRM_ACTIONS)
        timeout = max(10, math.ceil(float(self.native.config.get("navigation_task_timeout", 180))) + 10)
        result["inputSchema"]["x-completion"] = {"actions": ["goal", "route"], "timeout": timeout}
        result["inputSchema"]["x-resource"] = ["base", "map"]
        return result

    def _acp_callback(self, action_id, status, result):
        _notify_acp_async(action_id, status, result, "navigation")

    def _finish_goal(self, action_id, status, result):
        with self._goal_lock:
            if self._active_goal != action_id:
                return False
            self._active_goal = None
        self._acp_callback(action_id, status, result)
        return True

    @staticmethod
    def _response_error(response):
        body = response.get("PatrolDevice", response) if isinstance(response, dict) else {}
        items = body.get("Items", body) if isinstance(body, dict) else {}
        code = items.get("ErrorCode") if isinstance(items, dict) else None
        if code is None:
            return None
        try:
            raw_code = str(code).strip().lower()
            value = int(raw_code, 16 if raw_code.startswith("0x") else 10)
        except (TypeError, ValueError):
            return str(code)
        return None if value in {0, 0x2300, 0x2302} else value

    def _run_goal(self, action_id, items, timeout):
        try:
            deadline = time.monotonic() + timeout
            response = self.native.request(0x00100003, 0x00100002, {"Item": items}, response_timeout=timeout)
            error = self._response_error(response)
            if error is not None:
                self._finish_goal(action_id, "error", {"state": "error", "error_code": error, "response": response})
                return
            terminal = self._navigation_terminal(response)
            if terminal is not None:
                state, detail = terminal
                self._finish_goal(action_id, state, {"state": state, "response": response, **detail})
                return
            while time.monotonic() < deadline:
                status = self.native.request(0x00100003, 0x00100001)
                terminal = self._navigation_terminal(status)
                if terminal is not None:
                    state, detail = terminal
                    self._finish_goal(action_id, state, {"state": state, "response": status,
                                                         "command_response": response, **detail})
                    return
                time.sleep(0.2)
            self._finish_goal(action_id, "error", {"state": "error", "message": "navigation status timed out",
                                                    "command_response": response})
        except Exception as exc:
            self._finish_goal(action_id, "error", {"state": "error", "message": str(exc)})

    @staticmethod
    def _navigation_terminal(response):
        """Translate vendor navigation status into an ACP terminal state."""
        body = response.get("PatrolDevice", response) if isinstance(response, dict) else {}
        items = body.get("Items", body) if isinstance(body, dict) else {}
        if not isinstance(items, dict):
            return None
        nav_status = items.get("NavStatus", {})
        nav_status = nav_status if isinstance(nav_status, dict) else {}
        error_code = nav_status.get("ErrorCode", items.get("ErrorCode"))
        if error_code is not None:
            try:
                raw_error = str(error_code).strip().lower()
                code = int(raw_error, 16 if raw_error.startswith("0x") else 10)
            except (TypeError, ValueError):
                code = None
            if code == 0x2300:
                return "completed", {}
            if code == 0x2302:
                return "cancelled", {"reason": "navigation_cancelled"}
            if code not in (None, 0):
                return "error", {"message": "navigation task failed", "error_code": code}
        raw = next((value for value in (
                    nav_status.get("Status"), items.get("NavigationState"),
                    items.get("NavState"), items.get("TaskState"),
                    items.get("Status"), items.get("State")) if value is not None), None)
        if raw is None:
            return None
        value = str(raw).strip().lower()
        if value in {"completed", "complete", "success", "succeeded", "4"}:
            return "completed", {}
        if value in {"cancelled", "canceled", "cancel"}:
            return "cancelled", {"reason": "navigation_cancelled"}
        if value in {"failed", "failure", "error", "aborted"}:
            return "error", {"message": "navigation task failed", "status": raw}
        return None

    def _cancel_goal(self):
        with self._goal_lock:
            action_id = self._active_goal
        if action_id is None:
            return None
        try:
            response = self.native.request(0x00100003, 0x00100004)
        except Exception as exc:
            result = {"state": "error", "reason": "navigation_cancel_failed", "message": str(exc)}
            self._finish_goal(action_id, "error", result)
            return result
        self._finish_goal(action_id, "cancelled", {"state": "cancelled", "reason": "navigation_cancelled"})
        return response

    def start(self): pass
    def stop(self):
        if self._active_goal is not None:
            self._cancel_goal()

    def dispatch(self, action, args):
        # Keep servo resume/start outside the pause-to-ownership transition.
        if self._servo is not None and action in {"goal", "route"}:
            with self._servo.chassis_lifecycle:
                return self._dispatch(action, args)
        return self._dispatch(action, args)

    def _dispatch(self, action, args):
        if action in self.CONFIRM_ACTIONS:
            error = _confirmation_error(action, args)
            if error:
                return error
        if action == "start":
            return _plaintext_start_error(self.native) or {"state": "ready"}
        if action == "stop":
            self.stop()
            return {"state": "idle"}
        if action == "info": return {"state": "ready"}
        if action == "status": return self.native.request(0x00100003, 0x00100001)
        if action == "cancel":
            response = self._cancel_goal()
            return response if response is not None else self.native.request(0x00100003, 0x00100004)
        if action == "pose":
            response = self.native.request(0x00100003, 0x00200001)
            body = response.get("PatrolDevice", {}) if isinstance(response, dict) else {}
            items = body.get("Items", {}) if isinstance(body, dict) else {}
            if isinstance(items, dict):
                for angle in ("Roll", "Pitch", "Yaw"):
                    if angle in items:
                        try:
                            items[f"{angle}Degrees"] = math.degrees(float(items.pop(angle)))
                        except (TypeError, ValueError):
                            pass
            return response
        if action == "perception_status": return self.native.request(0x00100003, 0x00110001)
        if action == "localize":
            items = {"PosX": args["x"], "PosY": args["y"], "PosZ": args.get("z", 0),
                     "Yaw": math.radians(float(args["yaw_degrees"]))}
            if self._servo is None:
                return self.native.request(0x00100003, 0x00200002, items)
            with self._servo.chassis_lifecycle:
                error = self._servo.pause_for_explicit_command(action, require_relative_idle=True)
                if error:
                    return error
                with self._goal_lock:
                    self._localizing += 1
            try:
                return self.native.request(0x00100003, 0x00200002, items)
            finally:
                with self._goal_lock:
                    self._localizing -= 1
        if action in {"goal", "route"}:
            points = [args] if action == "goal" else args.get("waypoints")
            if not isinstance(points, list) or not points or len(points) > 64:
                return {"ok": False, "code": "INVALID_ARGUMENT", "error": "route requires 1 to 64 waypoints"}
            items = []
            for point in points:
                if not isinstance(point, dict) or not all(key in point for key in ("x", "y", "yaw_degrees")):
                    return {"ok": False, "code": "INVALID_ARGUMENT", "error": "each waypoint requires x, y, and yaw_degrees"}
                xyz_yaw = [point["x"], point["y"], point.get("z", 0), point["yaw_degrees"]]
                if any(isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v)
                       for v in xyz_yaw):
                    return {"ok": False, "code": "INVALID_ARGUMENT", "error": "waypoint coordinates and yaw must be finite numbers"}
                items.append({"Value": len(items), "MapID": 0,
                    "PosX": float(point["x"]), "PosY": float(point["y"]), "PosZ": float(point.get("z", 0)),
                    "AngleYaw": math.radians(float(point["yaw_degrees"])),
                    "PointInfo": int(point.get("point_type", args.get("point_type", 1))),
                    "Gait": GAITS[args.get("gait", "navigation_flat")], "Speed": int(args.get("speed", 0)),
                    "Manner": int(bool(args.get("reverse", False))), "ObsMode": 0 if args.get("avoid_obstacles", True) else 1,
                    "NavMode": int(bool(args.get("autonomous", False))), "Terrain": 0, "Posture": 0, "Waypoints": {}})
            timeout = float(self.native.config.get("navigation_task_timeout", 180))
            action_id = f"s10_navigation_{uuid4().hex}"
            if self._servo is not None:
                error = self._servo.pause_for_explicit_command(action, require_relative_idle=True)
                if error:
                    return error
            with self._goal_lock:
                if self._active_goal is not None:
                    return {"ok": False, "code": "ACTION_IN_PROGRESS", "action_id": self._active_goal,
                            "error": "navigation goal already active; cancel it before sending another goal"}
                self._active_goal = action_id
            worker = threading.Thread(target=self._run_goal, args=(action_id, items, timeout),
                                      daemon=True, name="s10-navigation-goal")
            try:
                worker.start()
            except Exception as exc:
                with self._goal_lock:
                    if self._active_goal == action_id:
                        self._active_goal = None
                return {"ok": False, "code": "WORKER_START_FAILED", "error": str(exc)}
            return {"state": "accepted", "action": action, "waypoint_count": len(items),
                    "action_id": action_id, "task_timeout": timeout}
        return None


LIGHT_COLORS = {"黑色": 0, "白色": 1, "绿色": 2, "蓝色": 3}
LIGHT_ACTION_EFFECTS = {
    "constant": ("常亮", 0), "fill_flow": ("填充流水", 1),
    "moving_flow": ("移动流水", 2), "gradient_flow": ("渐变流水", 3),
    "breathe": ("呼吸", 4), "blink": ("闪烁", 5),
}
LIGHT_EFFECTS = {name: code for name, code in LIGHT_ACTION_EFFECTS.values()}


class S10SingleLightPlugin:
    """Independent head/tail light card with effect-scoped parameters."""
    ACTIONS = {
        "constant": (['color'], "常亮"),
        "fill_flow": (['color'], "填充流水"),
        "moving_flow": (['color'], "移动流水"),
        "gradient_flow": (['color'], "按所选颜色执行渐变流水"),
        "breathe": (['color', 'cycle_seconds'], "呼吸"),
        "blink": (['color', 'cycle_seconds'], "闪烁"),
    }
    _state_lock = threading.Lock()
    _led_state = [
        {"Type": LIGHT_EFFECTS["常亮"], "Color": [LIGHT_COLORS["白色"]]},
        {"Type": LIGHT_EFFECTS["常亮"], "Color": [LIGHT_COLORS["白色"]]},
    ]

    def __init__(self, native, side):
        self.native = native
        self.side = side

    def get_tool(self):
        result = tool(f"{self.side}_light", "actuator",
                      f"山猫 S10 {self.side}灯控制；周期参数只用于呼吸和闪烁",
                      action_schema(self.ACTIONS, {
                          "color": {"type": "string", "enum": list(LIGHT_COLORS), "default": "白色"},
                          "cycle_seconds": {"type": "integer", "minimum": 1, "default": 1,
                                             "description": "该灯呼吸或闪烁周期（秒）"},
                      }))
        result["inputSchema"]["x-resource"] = f"{self.side}_light"
        return result

    def start(self):
        pass

    def stop(self):
        pass

    def dispatch(self, action, args):
        if action == "start":
            return _plaintext_start_error(self.native) or {"state": "ready"}
        if action == "stop":
            return {"state": "idle"}
        if action == "info":
            return {"state": "ready"}
        if action not in self.ACTIONS:
            return None
        effect_code = LIGHT_ACTION_EFFECTS[action][1]
        led = {"Type": effect_code}
        color = args.get("color", "白色")
        if color not in LIGHT_COLORS:
            return {"ok": False, "code": "INVALID_ARGUMENT", "error": "unsupported color"}
        led["Color"] = [LIGHT_COLORS[color]]
        if action in {"breathe", "blink"}:
            cycle = args.get("cycle_seconds", 1)
            if isinstance(cycle, bool) or not isinstance(cycle, int) or cycle < 1:
                return {"ok": False, "code": "INVALID_ARGUMENT",
                        "error": "cycle_seconds must be a positive integer"}
            led["Cycle"] = cycle
        index = 0 if self.side == "head" else 1
        with self._state_lock:
            self._led_state[index] = led
            leds = [dict(item) for item in self._led_state]
        return self.native.send(0x00100005, 0x00200002,
                                {"CustomMode": True, "Led": leds})


class S10ChargePlugin:
    CONFIRM_ACTIONS = {"start_charging", "stop_charging"}
    def __init__(self, native, servo=None):
        self.native, self.servo = native, servo
    def get_tool(self):
        result = tool("charging", "actuator", "山猫 S10 自主充电控制；开始自主充电需要显式 confirm=true", action_schema(
            {"start_charging": ([], "开始自主充电"), "stop_charging": ([], "停止自主充电")}, {
                "confirm": {"type": "boolean", "description": "Required true to start autonomous charging."},
            }))
        result["inputSchema"]["x-resource"] = "base"
        return _mark_dangerous(result, self.CONFIRM_ACTIONS)
    def start(self): pass
    def stop(self): pass
    def dispatch(self, action, args):
        if action in self.CONFIRM_ACTIONS:
            error = _confirmation_error(action, args)
            if error:
                return error
        if action == "start":
            return _plaintext_start_error(self.native) or {"state": "ready"}
        if action == "stop": return {"state": "idle"}
        if action == "info": return {"state": "ready"}
        if action == 'start_charging':
            if self.servo is None:
                return self.native.request(0x00100004, 0x00100002, {'Charge': 1})
            with self.servo.chassis_lifecycle:
                if self.servo.base_in_use():
                    return {'ok': False, 'code': 'BASE_BUSY', 'error': 'stop other base tasks first'}
                return self.native.request(0x00100004, 0x00100002, {'Charge': 1})
        if action == "stop_charging": return self.native.request(0x00100004, 0x00100002, {"Charge": 0})
        return None


def build_plugins(config, namespace=None, ros2=None):
    if ros2 is not None:
        from deep_robotics.s10_pro.ros_runtime import install_robot_executor_guard
        install_robot_executor_guard(ros2)
    native = BasicServerClient(config)
    nodes = S10Nodes(config, namespace or "", ros2) if ros2 is not None else None
    motion = S10MotionPlugin(native, nodes)
    servo = S10LocoServoPlugin(native, ros2, motion, config=config.get("loco_servo", {}))
    motion.attach_servo(servo)
    navigation = (S10NavigationPlugin(native)
                  if str(config.get("model_variant", "standard")).lower() == "pro" else None)
    if navigation is not None:
        navigation.attach_servo(servo)
        servo.attach_navigation(navigation)
    plugins = [S10ModelPlugin(), S10StatePlugin(native, nodes), motion,
               servo,
               S10SingleLightPlugin(native, "head"),
               S10SingleLightPlugin(native, "tail"),
               S10ChargePlugin(native, servo)]
    if str(config.get("model_variant", "standard")).lower() == "pro":
        from audio import S10MicPlugin, S10SpeakerPlugin
        plugins.extend([S10ControlledSpatialPlugin(config, navigation),
                        S10MicPlugin(config, namespace or "", nodes), S10SpeakerPlugin(config),
                        FrontDepthPlugin(config, namespace or "", nodes)])
        plugins.append(S10RelativeMovePlugin(motion, servo, config.get('loco_relative_move', {})))
    return plugins
