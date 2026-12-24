"""Panther ROS 2 device adapter.

All robot-facing endpoints live on CycloneDDS/domain 0.  Sensor payloads are
normalized and handed to ``core_bridge.BridgeWorker``; no robot command topic
is forwarded into Agent Core's DDS domain.
"""

from __future__ import annotations

import hashlib
import json
import math
import os
import ssl
import struct
import threading
import time
import urllib.request
from array import array
from pathlib import Path
from uuid import uuid4

from contracts import (
    ARM_JOINT_FIELDS,
    ARM_MAX_SPEED_DEG_S,
    ARM_MIRROR_SIGNS,
    HEAD_GESTURE_ACTIONS,
    HEAD_JOINTS,
    LEFT_ARM_JOINTS,
    ODOM_MAX_MEASUREMENT_DELAY_MS,
    ODOM_RATE_HZ,
    RIGHT_ARM_JOINTS,
    age_ms,
    byte_value,
    degrees_vector_to_radians,
    effective_head_cfg_bounds_deg,
    finite_number,
    fresh,
    head_gesture_duration_s,
    head_gesture_segment_steps,
    head_gesture_speeds_deg_s,
    head_home_pose_deg,
    head_target_from_degrees,
    intersect_joint_limits,
    json_float,
    odom_interface,
    parse_joint_indices,
    parse_laser_mounts,
    parse_joint_limits,
    plan_head_gesture,
    populate_switch_request,
    validate_drive,
    validate_joint_target,
)
from common.odom import build_sample, mean_twist, resolve_stamp_ms
from common.snapshot_archive import AdmittedAction, CompletionGate
from core_bridge import BridgeWorker, XYZ_POINT_STEP, output_topics
from joint_display import dedicated_row, display_gripper_row, joint_row, render_model
from panther_media import VisionCapture
from spatial_inputs import body_drift, odom_pose, stamp_ns


MODEL_PATH = Path(__file__).with_name("resource") / "panther.urdf"
HEAD_GESTURE_RESPONSE_BARRIER_S = 5.0
# Deliberate trade-off over a tighter ~2.2 s bound: _poll_controllers runs on a
# 1.0 s timer and skips ticks when a prior future is still in flight or errors,
# so one slow list_controllers round trip plus a skipped tick eats ~2 s.
# 3.5 s tolerates 2 missed polls so a healthy 20 Hz gesture does not abort,
# while an inactive controller ignores setpoints and still fails closed <= 3.5 s.
HEAD_GESTURE_CONTROLLER_CACHE_MAX_AGE_S = 3.5


class ArmControllerFault(RuntimeError):
    """An arm action could not put the controllers back; arm motion stays blocked."""

    code = "ARM_CONTROLLER_FAULT"


class BodyMoved(RuntimeError):
    """The base or lift moved, or stopped reporting, while an arm claim held the body frame."""

    code = "BODY_MOVED_DURING_ARM_MOTION"


def _notify_completion(action_id, status: str, result: dict, tool: str) -> None:
    """Report a long-running card result without blocking the motion worker."""
    if not action_id:
        return
    payload = json.dumps(
        {"action_id": action_id, "status": status, "result": result,
         "tool": tool, "ts": time.time()},
        ensure_ascii=False, allow_nan=False,
    ).encode()
    endpoint = os.environ.get("AGENT_CORE_URL", "https://localhost:15678").rstrip("/")

    def deliver():
        try:
            request = urllib.request.Request(
                f"{endpoint}/api/acp/complete",
                data=payload,
                headers={"Content-Type": "application/json"},
                method="POST",
            )
            ca_file = os.environ.get("AGENT_CORE_CA_CERT") or None
            context = ssl.create_default_context(cafile=ca_file)
            context.check_hostname = False
            if ca_file is None:
                context.verify_mode = ssl.CERT_NONE
            error = None
            for attempt in range(1, 4):
                try:
                    urllib.request.urlopen(request, timeout=3, context=context).close()
                    return
                except Exception as exc:
                    error = exc
                    if attempt < 3:
                        time.sleep(0.2 * attempt)
            raise RuntimeError(f"callback failed after 3 attempts: {error}")
        except Exception as exc:
            print(f"[completion] {tool} action_id={action_id} failed: {exc}", flush=True)

    threading.Thread(target=deliver, daemon=True, name=f"panther_acp_{tool}").start()


def _message_dict(value):
    if hasattr(value, "tolist"):  # rclpy returns numeric arrays as array.array or numpy
        value = value.tolist()
    if value is None or isinstance(value, (str, int, bool)):
        return value
    if isinstance(value, float):
        return json_float(value)
    if isinstance(value, (bytes, bytearray)):
        return list(value)
    if isinstance(value, (list, tuple)):
        return [_message_dict(item) for item in value]
    fields = getattr(value, "get_fields_and_field_types", None)
    if callable(fields):
        return {name: _message_dict(getattr(value, name)) for name in fields()}
    return str(value)


def _mount_rotation(rpy) -> tuple:
    """Rotation matrix for URDF fixed-axis roll, pitch, yaw (R = Rz * Ry * Rx)."""
    roll, pitch, yaw = rpy
    cr, sr, cp, sp, cy, sy = (math.cos(roll), math.sin(roll), math.cos(pitch),
                              math.sin(pitch), math.cos(yaw), math.sin(yaw))
    return ((cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr),
            (sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr),
            (-sp, cp * sr, cp * cr))


def project_laser_scan(msg, mount=None) -> bytes:
    """Pack valid lidar returns as XYZ float32.

    Points are in the scan frame, or in the body frame when ``mount`` holds the
    sensor's fixed ``(xyz, rpy)`` pose relative to it.
    """
    if not all(math.isfinite(v) for v in (msg.angle_min, msg.angle_increment)):
        raise ValueError("LaserScan angles must be finite")
    if mount is not None:
        (tx, ty, tz), rotation = mount[0], _mount_rotation(mount[1])
    points = bytearray()
    for i, distance in enumerate(msg.ranges):
        if not math.isfinite(distance) or not msg.range_min <= distance <= msg.range_max:
            continue
        angle = msg.angle_min + i * msg.angle_increment
        x, y, z = distance * math.cos(angle), distance * math.sin(angle), 0.0
        if mount is not None:
            x, y, z = (rotation[0][0] * x + rotation[0][1] * y + rotation[0][2] * z + tx,
                       rotation[1][0] * x + rotation[1][1] * y + rotation[1][2] * z + ty,
                       rotation[2][0] * x + rotation[2][1] * y + rotation[2][2] * z + tz)
        points.extend(struct.pack("<fff", x, y, z))
    return bytes(points)


class PantherDevice:
    # Defaults for a device that has not subscribed to scans yet; __init__ sets
    # the real per-instance values and nothing mutates these.
    _laser_source = None
    # Replaced as a whole by _on_robot_description, never mutated in place, so a
    # scan callback can read it without a lock.
    _laser_mounts: dict = {}
    _laser_mount_errors: dict = {}
    _laser_mount_joints: dict = {}

    _arm_fault = None
    _teleop_active = False
    _teleop_grippers_owned = False

    def __init__(self, config: dict, namespace: str, executor):
        import rclpy
        from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
        from geometry_msgs.msg import Twist
        from nav_msgs.msg import Odometry
        from rclpy.action import ActionClient
        from rclpy.node import Node
        from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
        from sensor_msgs.msg import BatteryState, Imu, JointState, LaserScan, PointCloud2, PointField
        from std_msgs.msg import Float64MultiArray, String
        from control_msgs.action import FollowJointTrajectory
        from controller_manager_msgs.srv import ListControllers, SwitchController
        from unix_msgs.msg import GripperCommand
        from camera import PantherCameraRuntime

        self._rclpy = rclpy
        self._cfg = config
        self.namespace = namespace
        self._lock = threading.RLock()
        self._base_gate = threading.RLock()
        self._base_servo = None
        self._controlled_spatial = None
        self._cache: dict[str, tuple[object, float]] = {}
        self._last_card_publish: dict[str, float] = {}
        self._callback_errors: dict[str, dict] = {}
        self._laser_lock = threading.Lock()
        laser = config.get("plugins", {}).get("laser_scan", {})
        # Prefer the merged scan; fall back to the front lidar on units where
        # the merger publishes nothing.
        self._laser_topics = tuple(laser.get("topics", ("/scan", "/lidar_front/scan")))
        self._laser_source = None
        self._laser_seen = {}
        self._model_urdf = MODEL_PATH.read_text(encoding="utf-8")
        # A scan whose frame_id is listed under `mounts` is moved into base_link
        # by that fixed joint of the robot's live model. Until the live model
        # arrives (or if it lacks the joint) such scans keep their own frame.
        self._laser_mount_joints = dict(laser.get("mounts") or {})
        self._laser_mounts = {}
        self._laser_mount_errors = {
            frame: "waiting for the live robot model" for frame in self._laser_mount_joints}
        self._model_joint_limits = parse_joint_limits(self._model_urdf)
        self._urdf = ""
        self._joint_limits: dict[str, tuple[float, float]] = {}
        # The live control URDF can have fixed lift and finger joints. Keep the
        # articulated display model separate from live motion validation.
        self._render_urdf, self._render_mimics = render_model(self._model_urdf)
        self._render_joint_indices = parse_joint_indices(self._render_urdf)
        self._render_source = "bundled articulated display model"
        self._render_model_sha256 = hashlib.sha256(self._render_urdf.encode()).hexdigest()
        self._odom_window: list[list] = []
        self._odom_vendor_ms = None
        self._odom_vendor_meta: dict = {}
        self._odom_segment = uuid4().hex
        self._odom_last_stamp = 0
        self._odom_frames = None
        self._drive_lock = threading.Lock()
        self._drive_generation = 0
        self._drive_action_id = None
        self._drive_topic = None
        self._drive_pub = None
        self._drive_stop_request = None
        self._drive_stop_thread = None
        self._controller_query_lock = threading.Lock()
        self._arm_lock = threading.RLock()
        self._arm_active = None
        self._arm_fault = None
        self._teleop_active = False
        self._teleop_grippers_owned = False
        self._head_lock = threading.RLock()
        self._head_arb_lock = threading.RLock()
        self._head_gesture_gate = CompletionGate()
        self._head_active = None
        self._closed = False
        self._node = Node("panther_motus_driver")
        executor.add_node(self._node)
        self._executor = executor
        self._bridge = BridgeWorker(namespace)
        self._topics = output_topics(namespace)

        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        reliable_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )
        latched_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        def guarded(card, callback):
            return lambda *args: self._safe_callback(card, callback, *args)

        self._node.create_subscription(
            JointState, "/joint_states", guarded("joints", self._on_joints), sensor_qos
        )
        self._node.create_subscription(
            BatteryState,
            "/battery_state_broadcaster/battery_state",
            guarded("battery", self._on_battery),
            sensor_qos,
        )
        self._node.create_subscription(
            Imu,
            "/imu_sensor_broadcaster/imu",
            guarded("imu", lambda msg: self._store_and_publish("imu", msg, self._imu_payload)),
            sensor_qos,
        )
        self._node.create_subscription(Odometry, "/odom", guarded("odom", self._on_odom), sensor_qos)
        self._node.create_timer(1.0 / ODOM_RATE_HZ, guarded("odom", self._publish_odom_window))
        self._node.create_subscription(
            DiagnosticArray, "/diagnostics", guarded("robot_state", self._on_diagnostics), sensor_qos
        )
        self._node.create_subscription(
            DiagnosticArray, "/hardware_states", guarded("robot_state", self._on_hardware_states), sensor_qos
        )
        self._node.create_subscription(
            DiagnosticStatus, "/hardware_events", guarded("robot_state", self._on_hardware_event), reliable_qos
        )
        self._node.create_subscription(
            JointState, "/left_gripper/joint_states",
            guarded("robot_state", lambda msg: self._on_gripper("left", msg)), sensor_qos
        )
        self._node.create_subscription(
            JointState, "/right_gripper/joint_states",
            guarded("robot_state", lambda msg: self._on_gripper("right", msg)), sensor_qos
        )
        self._node.create_subscription(
            JointState,
            "/lifting_controller/joint_states",
            guarded("robot_state", self._on_lifting),
            sensor_qos,
        )
        self._node.create_subscription(
            String, "/robot_description", guarded("model", self._on_robot_description), latched_qos
        )
        self._laser_cloud_type = PointCloud2
        self._laser_cloud_fields = [
            PointField(name=axis, offset=index * 4, datatype=PointField.FLOAT32, count=1)
            for index, axis in enumerate(("x", "y", "z"))
        ]
        self._laser_cloud_pub = self._node.create_publisher(
            PointCloud2, f"/{namespace}/panther/laser_scan/points", sensor_qos
        )
        self._subscribe_laser(LaserScan, sensor_qos)

        self._twist_type = Twist
        self._drive_qos = reliable_qos
        self._head_pub = self._node.create_publisher(
            Float64MultiArray, "/head_forward_position_controller/commands", reliable_qos
        )
        self._dual_arm_pub = self._node.create_publisher(
            Float64MultiArray, "/dual_arm_forward_position_controller/commands", reliable_qos
        )
        self._lifting_pub = self._node.create_publisher(
            JointState, "/lifting_controller/commands", reliable_qos
        )
        self._left_gripper_pub = self._node.create_publisher(
            GripperCommand, "/left_gripper/gripper_command", reliable_qos
        )
        self._right_gripper_pub = self._node.create_publisher(
            GripperCommand, "/right_gripper/gripper_command", reliable_qos
        )

        self._list_controllers = self._node.create_client(
            ListControllers, "/controller_manager/list_controllers"
        )
        self._switch_controllers = self._node.create_client(
            SwitchController, "/controller_manager/switch_controller"
        )
        self._arm_actions = {
            "left": ActionClient(
                self._node,
                FollowJointTrajectory,
                "/left_arm_joint_trajectory_position_controller/follow_joint_trajectory",
            ),
            "right": ActionClient(
                self._node,
                FollowJointTrajectory,
                "/right_arm_joint_trajectory_position_controller/follow_joint_trajectory",
            ),
        }
        self._controller_poll_future = None
        self._node.create_timer(1.0, guarded("robot_state", self._poll_controllers))
        self._camera = PantherCameraRuntime(
            self._node, self._bridge, config.get("plugins", {}).get("camera", {}), sensor_qos
        )
        self._vision = VisionCapture(self._camera, config.get("plugins", {}).get("vision_capture", {}),
                                     _notify_completion)
        plugins = config.get("plugins", {})
        self._stereo_camera = None
        if any(plugins.get(card, {}).get("enabled") for card in ("camera_left", "camera_right")):
            from stereo_camera import StereoCameraRuntime
            self._stereo_camera = StereoCameraRuntime(
                self._node, self._bridge, plugins.get("stereo_camera", {}), sensor_qos
            )

    @property
    def topics(self):
        return self._topics

    def schema_joint_limits_deg(self) -> dict[str, tuple[float, float]]:
        """Expose bundled limits for registration-time UI hints only."""
        return {
            name: (math.degrees(lower), math.degrees(upper))
            for name, (lower, upper) in self._model_joint_limits.items()
        }

    def start(self) -> None:
        self._bridge.start()

    def close(self) -> None:
        if self._closed:
            return
        if self._base_servo is not None:
            self._base_servo.stop()
        base_cfg = self._cfg.get("plugins", {}).get("base_drive", {})
        stop_wait = (float(base_cfg.get("stop_match_timeout_s", 3.0))
                     + float(base_cfg.get("stop_publish_duration_s", 1.0)))
        self.cancel_drive("driver_shutdown", force=True, wait_s=stop_wait)
        self._closed = True
        self._stop_arm("driver_shutdown", wait_s=20.0)
        self._stop_head("driver_shutdown", wait_s=5.0)
        self._vision.close()
        if self._stereo_camera is not None:
            self._stereo_camera.close()
        self._camera.close()
        self._bridge.stop()
        pending_stop = self._wait_for_pending_drive_stop(0.0)
        if pending_stop is not None and not pending_stop.get("stop_confirmed"):
            with self._drive_lock:
                request = self._drive_stop_request
                self._drive_stop_request = None
                if request is not None:
                    request["event"].set()
            if request is not None:
                print(
                    "[base_drive] shutdown stop is unconfirmed; no matched "
                    "subscriber received the zero-velocity sequence",
                    flush=True,
                )
        try:
            self._executor.remove_node(self._node)
        except Exception:
            pass
        self._node.destroy_node()

    def _put(self, key: str, value) -> float:
        received = time.monotonic()
        with self._lock:
            self._cache[key] = (value, received)
        return received

    def _get(self, key: str):
        with self._lock:
            return self._cache.get(key, (None, None))

    def _safe_callback(self, card: str, callback, *args) -> None:
        """Keep one malformed ROS message from stopping every Panther card."""
        try:
            callback(*args)
        except Exception as exc:
            now = int(time.time() * 1000)
            with self._lock:
                record = self._callback_errors.setdefault(
                    card, {"count": 0, "last_error": None, "last_error_at_ms": None}
                )
                record["count"] += 1
                record["last_error"] = f"{type(exc).__name__}: {exc}"
                record["last_error_at_ms"] = now
                count = record["count"]
            if count == 1 or count % 100 == 0:
                print(
                    f"[{card}] ROS callback failed #{count}: {type(exc).__name__}: {exc}",
                    flush=True,
                )

    def _callback_health(self, card: str) -> dict:
        with self._lock:
            record = dict(self._callback_errors.get(card, {}))
        return {
            "callback_errors": int(record.get("count", 0)),
            "last_callback_error": record.get("last_error"),
            "last_callback_error_at_ms": record.get("last_error_at_ms"),
        }

    def _store_and_publish(self, card: str, msg, builder) -> None:
        received = self._put(card, msg)
        self._publish_limited(card, builder(msg, received), 10.0)

    def _publish_limited(self, card: str, payload: dict, rate_hz: float, force: bool = False) -> bool:
        now = time.monotonic()
        with self._lock:
            previous = self._last_card_publish.get(card, 0.0)
            if not force and now - previous < 1.0 / rate_hz:
                return False
            self._last_card_publish[card] = now
        self._bridge.publish(card, payload)
        return True

    def _on_robot_description(self, msg) -> None:
        try:
            limits = parse_joint_limits(msg.data)
            indices = parse_joint_indices(msg.data)
        except Exception as exc:
            print(f"[model] rejected robot_description: {exc}", flush=True)
            return
        mounts, mount_errors = parse_laser_mounts(msg.data, self._laser_mount_joints)
        with self._lock:
            self._urdf = msg.data
            self._joint_limits = limits
            self._laser_mounts = mounts
            self._laser_mount_errors = mount_errors
        for frame, reason in mount_errors.items():
            print(f"[model] scan frame {frame} is not mounted into base_link: {reason}", flush=True)
        changed = sorted(
            name for name in set(self._model_joint_limits) | set(limits)
            if self._model_joint_limits.get(name) != limits.get(name)
        )
        print(
            f"[model] loaded live URDF with {len(indices)} kinematic joints "
            f"and {len(limits)} joint limits"
            + (f"; limits differ from bundled model: {', '.join(changed)}" if changed else ""),
            flush=True,
        )

    def _on_joints(self, msg) -> None:
        received = self._put("joints", msg)
        self._publish_limited("joints", self._joints_payload(msg, received), 30.0)

    def _on_diagnostics(self, msg) -> None:
        self._put("diagnostics", msg)
        self._publish_robot_state(force=True)

    def _on_hardware_states(self, msg) -> None:
        self._put("hardware_states", msg)
        self._publish_robot_state()

    def _on_hardware_event(self, msg) -> None:
        self._put("hardware_event", msg)
        self._publish_robot_state(force=True)

    def _on_battery(self, msg) -> None:
        received = self._put("battery", msg)
        self._publish_limited(
            "battery",
            {"available": True, **self._battery_payload(msg, received)},
            2.0,
        )

    def _on_gripper(self, side: str, msg) -> None:
        self._put(f"gripper_{side}", msg)
        self._publish_cached_joints()
        self._publish_robot_state()

    def _on_lifting(self, msg) -> None:
        self._put("lifting", msg)
        self._publish_cached_joints()
        self._publish_robot_state()

    def _publish_cached_joints(self):
        msg, received = self._get("joints")
        if msg is not None and fresh(received):
            self._publish_limited("joints", self._joints_payload(msg, received), 10.0)

    def _on_odom(self, msg) -> None:
        received_ms = time.time_ns() // 1_000_000
        self._put("odom", msg)
        twist = msg.twist.twist
        header = msg.header.stamp
        vendor_ms = int(header.sec) * 1000 + int(header.nanosec) // 1_000_000
        with self._lock:
            source_stamp = stamp_ns(msg)
            frames = (msg.header.frame_id, msg.child_frame_id)
            if source_stamp < self._odom_last_stamp or frames != self._odom_frames:
                self._odom_segment = uuid4().hex
            self._odom_last_stamp = source_stamp
            self._odom_frames = frames
            pose, quality = odom_pose(msg, self._odom_segment)
            self._odom_window.append([
                json_float(twist.linear.x), json_float(twist.linear.y), None,
                None, None, json_float(twist.angular.z),
            ])
            self._odom_vendor_ms = vendor_ms
            self._odom_vendor_meta = {
                "received_ms": received_ms,
                "frame_id": msg.header.frame_id,
                "child_frame_id": msg.child_frame_id,
                "pose": pose, "motus_slam": quality,
            }

    def _subscribe_laser(self, message_type, qos) -> None:
        """Subscribe to every configured scan topic; each reports its own name."""
        for topic in self._laser_topics:
            self._node.create_subscription(
                message_type, topic,
                lambda msg, topic=topic: self._safe_callback(
                    "laser_scan", self._on_laser_topic, msg, topic),
                qos,
            )

    def _on_laser_topic(self, msg, topic) -> None:
        """Use the first fresh topic in preference order, then publish its scan."""
        with self._laser_lock:
            now = time.monotonic()
            self._laser_seen[topic] = now
            preferred = next(t for t in self._laser_topics
                             if now - self._laser_seen.get(t, -math.inf) < 1.0)
            if topic != preferred:
                return
            self._laser_source = topic
        self._on_laser(msg)

    def _on_laser(self, msg) -> None:
        self._put("laser_scan", msg)
        now = time.monotonic()
        with self._lock:
            if now - self._last_card_publish.get("laser_scan", -math.inf) < 0.2:
                return
            self._last_card_publish["laser_scan"] = now

        # Chosen from this message's own frame_id, never from state another
        # scan callback can change while this one runs.
        mount = self._laser_mounts.get(msg.header.frame_id)
        points = project_laser_scan(msg, mount)
        cloud = self._laser_cloud_type()
        cloud.header = msg.header
        if mount is not None:
            # Same capture time, but the points now live in the body frame.
            cloud.header = type(msg.header)()
            cloud.header.stamp = msg.header.stamp
            cloud.header.frame_id = "base_link"
        cloud.height = 1
        cloud.width = len(points) // XYZ_POINT_STEP
        cloud.fields = self._laser_cloud_fields
        cloud.is_bigendian = False
        cloud.point_step = XYZ_POINT_STEP
        cloud.row_step = len(points)
        cloud.data = array("B", points)
        cloud.is_dense = True
        self._laser_cloud_pub.publish(cloud)
        self._bridge.publish("laser_scan", points)

    def _publish_odom_window(self) -> None:
        with self._lock:
            readings = self._odom_window
            self._odom_window = []
            vendor_ms = self._odom_vendor_ms
            vendor = dict(self._odom_vendor_meta)
        if not readings:
            return
        received_ms = vendor.pop("received_ms")
        stamp, stamp_meta = resolve_stamp_ms(vendor_ms=vendor_ms, received_ms=received_ms)
        now_ms = time.time_ns() // 1_000_000
        if now_ms - min(stamp, received_ms) > ODOM_MAX_MEASUREMENT_DELAY_MS:
            return
        sample = build_sample(
            stamp_ms=stamp,
            twist=mean_twist(readings),
            frame="body",
            pose=vendor.pop("pose", None),
            vendor={**vendor, **stamp_meta, "source_topic": "/odom"},
        )
        self._put("odom_sample", sample)
        self._bridge.publish("odom", sample)

    def _publish_robot_state(self, force: bool = False) -> None:
        self._publish_limited("robot_state", self.robot_state(), 2.0, force=force)

    def _joints_payload(self, msg, received) -> dict:
        with self._lock:
            joint_indices = dict(self._render_joint_indices)
            model_source = self._render_source
            model_sha256 = self._render_model_sha256
            dedicated = {key: self._cache.get(key, (None, None))
                         for key in ("lifting", "gripper_left", "gripper_right")}
        rows = {}
        sources = {}
        dropped = 0
        for index, name in enumerate(msg.name):
            if name not in joint_indices:
                continue
            row = joint_row(msg, index)
            if row is None:
                dropped += 1
            else:
                rows[name] = row
        for key, name in (("lifting", "body_joint"), ("gripper_left", "joint_lf"),
                          ("gripper_right", "joint_rf")):
            feedback, at = dedicated[key]
            if feedback is not None and fresh(at):
                row = dedicated_row(feedback, name, gripper=key.startswith("gripper_"))
                if row is not None:
                    rows[name] = row
                    sources[name] = key
        # Canvas consumes one value per animated joint; resolve the bundled
        # gripper linkage even when only its master channel is published.
        for name in ("joint_lf", "joint_rf"):
            if name in rows:
                rows[name] = display_gripper_row(rows[name])
        for name, (master, multiplier, offset) in self._render_mimics.items():
            if master in rows:
                rows[name] = {"q": rows[master]["q"] * multiplier + offset}
        joints = [{"idx": joint_indices[name], "name": name, **row}
                  for name, row in rows.items() if name in joint_indices]
        payload = {
            "timestamp_ms": int(time.time() * 1000),
            "fresh": fresh(received),
            "available": True,
            "age_ms": age_ms(received),
            "format": "sensor/skeleton",
            "position_unit": "rad",
            "position_unit_by_joint": {"body_joint": "m"},
            "source_topic": "/joint_states",
            "feedback_overrides": sources,
            "missing_display_joints": [name for name in (*HEAD_JOINTS, "body_joint", "joint_lf", "joint_rf")
                                       if name not in rows],
            "model_source": model_source,
            "model_sha256": model_sha256,
            "joint_count": len(joints),
            "dropped": dropped,
            "joints": joints,
        }
        return payload

    @staticmethod
    def _battery_payload(msg, received) -> dict:
        percentage = json_float(msg.percentage)
        if percentage is not None and 0.0 <= percentage <= 1.0:
            percentage *= 100.0
        return {
            "timestamp_ms": int(time.time() * 1000),
            "fresh": fresh(received),
            "age_ms": age_ms(received),
            "source_topic": "/battery_state_broadcaster/battery_state",
            "percentage": percentage,
            "voltage_v": json_float(msg.voltage),
            "current_a": json_float(msg.current),
            "temperature_c": json_float(msg.temperature),
            "power_supply_status": byte_value(msg.power_supply_status, "power_supply_status"),
            "present": bool(msg.present),
        }

    @staticmethod
    def _imu_payload(msg, received) -> dict:
        def known(covariance) -> bool:
            try:
                if covariance is None or len(covariance) == 0:
                    return True
                first = float(covariance[0])
                return math.isfinite(first) and first != -1.0
            except (TypeError, ValueError, IndexError):
                return False

        orientation = None
        euler = None
        if known(msg.orientation_covariance):
            raw = [json_float(msg.orientation.x), json_float(msg.orientation.y),
                   json_float(msg.orientation.z), json_float(msg.orientation.w)]
            if all(value is not None for value in raw):
                norm = math.sqrt(sum(value * value for value in raw))
                if norm > 0.5:
                    x, y, z, w = [value / norm for value in raw]
                    orientation = [x, y, z, w]
                    euler = [
                        math.atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y)),
                        math.asin(max(-1.0, min(1.0, 2.0 * (w * y - z * x)))),
                        math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z)),
                    ]
        angular = ([json_float(msg.angular_velocity.x), json_float(msg.angular_velocity.y),
                    json_float(msg.angular_velocity.z)]
                   if known(msg.angular_velocity_covariance) else None)
        acceleration = ([json_float(msg.linear_acceleration.x), json_float(msg.linear_acceleration.y),
                         json_float(msg.linear_acceleration.z)]
                        if known(msg.linear_acceleration_covariance) else None)
        return {
            "timestamp_ms": int(time.time() * 1000),
            "fresh": fresh(received),
            "age_ms": age_ms(received),
            "source_topic": "/imu_sensor_broadcaster/imu",
            "frame_id": msg.header.frame_id,
            "orientation_xyzw": orientation,
            "euler_rpy_rad": euler,
            "angular_velocity_rad_s": angular,
            "linear_acceleration_m_s2": acceleration,
        }

    @staticmethod
    def _laser_payload(msg, received, topic="/scan") -> dict:
        raw = list(msg.ranges)
        bins = min(360, max(1, len(raw)))
        stride = max(1, math.ceil(len(raw) / bins))
        ranges = []
        for start in range(0, len(raw), stride):
            valid = [float(value) for value in raw[start:start + stride]
                     if json_float(value) is not None and msg.range_min <= float(value) <= msg.range_max]
            ranges.append(min(valid) if valid else None)
        finite = [value for value in ranges if value is not None]
        return {
            "timestamp_ms": int(time.time() * 1000),
            "fresh": fresh(received),
            "age_ms": age_ms(received),
            "source_topic": topic,
            "merged": topic == "/scan",
            "frame_id": msg.header.frame_id,
            "angle_min": json_float(msg.angle_min),
            "angle_max": json_float(msg.angle_max),
            "angle_increment": json_float(msg.angle_increment * stride),
            "range_min": json_float(msg.range_min),
            "range_max": json_float(msg.range_max),
            "source_beams": len(raw),
            "bins": len(ranges),
            "valid_ratio": round(len(finite) / len(ranges), 3) if ranges else 0.0,
            "nearest_m": min(finite) if finite else None,
            "ranges": ranges,
        }

    @staticmethod
    def _lifting_payload(msg, received) -> dict:
        return {
            "timestamp_ms": int(time.time() * 1000),
            "fresh": fresh(received),
            "age_ms": age_ms(received),
            "name": list(msg.name),
            "position": [json_float(v) for v in msg.position],
            "velocity": [json_float(v) for v in msg.velocity],
            "effort": [json_float(v) for v in msg.effort],
            "source_topic": "/lifting_controller/joint_states",
        }

    def _lifting_limits(self):
        """Use configured SDK limits; the live URDF may encode lift as fixed."""
        configured = self._cfg["plugins"]["lifting"]
        configured_min = float(configured.get("min_position_m", 0.0))
        configured_max = float(configured["max_position_m"])
        feedback, _ = self._get("lifting")
        joint_name = next((name for name in getattr(feedback, "name", []) if name), None)
        return configured_min, configured_max, "Panther SDK configured limit", joint_name

    def sensor_info(self, card: str) -> dict:
        if card == "robot_state":
            return self.robot_state()
        if card == "model":
            with self._lock:
                render_urdf = self._render_urdf
                render_source = self._render_source
                render_sha256 = self._render_model_sha256
                render_joint_count = len(self._render_joint_indices)
                live_limits = dict(self._joint_limits)
                live_available = bool(self._urdf)
            different = sorted(
                name for name in set(self._model_joint_limits) | set(live_limits)
                if self._model_joint_limits.get(name) != live_limits.get(name)
            ) if live_limits else []
            return {"model": "UniX AI Panther", "urdf": render_urdf,
                    "skeleton_visual_links": ["base_link"],
                    "available": True, "source": render_source,
                    "model_sha256": render_sha256,
                    "render_joint_count": render_joint_count,
                    "live_robot_description_available": live_available,
                    "live_limit_differences": different,
                    **self._callback_health("model")}
        if card == "odom":
            sample, received = self._get("odom_sample")
            return {
                "available": sample is not None,
                "fresh": fresh(received),
                "age_ms": age_ms(received),
                "data": sample,
                "odom_interface": odom_interface(self._topics["odom"]["topic"]),
                "slam_pose": {"available": True, "profile": "motus_slam/1",
                              "clock_mapping_verified": False},
                **self._callback_health("odom"),
            }
        if card == "laser_scan":
            msg, received = self._get(card)
            if msg is None:
                return {"available": False, "fresh": False, "source": card,
                        **self._callback_health(card)}
            frame = msg.header.frame_id
            mounted = frame in self._laser_mounts
            cloud = {"cloud_frame": "base_link" if mounted else frame}
            if not mounted and frame in self._laser_mount_errors:
                cloud["mount_error"] = self._laser_mount_errors[frame]
            return {"available": True, **self._laser_payload(msg, received, self._laser_source or "/scan"),
                    **cloud,
                    **self._callback_health(card)}
        msg, received = self._get(card)
        if msg is None:
            return {"available": False, "fresh": False, "source": card,
                    **self._callback_health(card)}
        builders = {
            "joints": self._joints_payload,
            "battery": self._battery_payload,
            "imu": self._imu_payload,
        }
        return {"available": True, **builders[card](msg, received),
                **self._callback_health(card)}

    def robot_state(self) -> dict:
        diagnostics, diag_at = self._get("diagnostics")
        hardware, hardware_at = self._get("hardware_states")
        event, event_at = self._get("hardware_event")
        joints, joints_at = self._get("joints")
        controllers, controllers_at = self._get("controllers")
        reasons = []
        if not fresh(joints_at):
            reasons.append("no fresh /joint_states")
        if not fresh(hardware_at, 5.0):
            reasons.append("no fresh /hardware_states")
        if not fresh(controllers_at, 3.0):
            reasons.append("no fresh controller_manager response")
        diagnostic_summary = None
        if diagnostics is not None:
            statuses = list(getattr(diagnostics, "status", ()))
            levels = [(item, byte_value(item.level, f"diagnostics[{index}].level"))
                      for index, item in enumerate(statuses)]
            problems = [f"{item.name}: {item.message}" for item, level in levels if level != 0]
            worst = max((level for _item, level in levels), default=0)
            diagnostic_summary = {
                "count": len(statuses), "worst_level": worst,
                "problems": sorted(problems),
            }
        state_available = any(item is not None for item in (diagnostics, hardware, joints))
        newest = max((stamp for stamp in (diag_at, hardware_at, joints_at)
                      if stamp is not None), default=None)
        available = state_available and controllers is not None
        state_fresh = fresh(newest, 5.0)
        return {
            "timestamp_ms": int(time.time() * 1000),
            "available": available,
            "fresh": state_fresh and fresh(controllers_at, 3.0),
            "age_ms": age_ms(newest),
            "ready_for_motion": not reasons,
            "not_ready_reasons": reasons,
            "joint_state": {"available": joints is not None, "fresh": fresh(joints_at), "age_ms": age_ms(joints_at)},
            "controllers": {
                "available": controllers is not None,
                "fresh": fresh(controllers_at, 3.0),
                "age_ms": age_ms(controllers_at),
                "states": controllers or {},
                "last_error": self._get("controller_error")[0],
            },
            "diagnostics": {"available": diagnostics is not None, "fresh": fresh(diag_at, 5.0),
                            "age_ms": age_ms(diag_at), "summary": diagnostic_summary},
            "hardware_states": {"available": hardware is not None, "fresh": fresh(hardware_at, 5.0),
                                "age_ms": age_ms(hardware_at)},
            "last_hardware_event": {"available": event is not None, "age_ms": age_ms(event_at),
                                    "name": getattr(event, "name", None),
                                    "level": (byte_value(event.level, "hardware_event.level")
                                              if event is not None else None),
                                    "message": getattr(event, "message", None)},
            "estop": {"reported": False, "message": "No ROS emergency-stop state was identified"},
            **self._callback_health("robot_state"),
        }

    def lifting_state(self) -> dict:
        message, received = self._get("lifting")
        if message is None:
            return {"available": False, "fresh": False, "age_ms": None,
                    "source_topic": "/lifting_controller/joint_states"}
        return {"available": True, **self._lifting_payload(message, received)}

    def gripper_state(self) -> dict:
        out = {"timestamp_ms": int(time.time() * 1000), "source_topics": {}}
        for side in ("left", "right"):
            msg, received = self._get(f"gripper_{side}")
            out[side] = {
                "available": msg is not None,
                "fresh": fresh(received),
                "age_ms": age_ms(received),
                "data": _message_dict(msg),
            }
            out["source_topics"][side] = f"/{side}_gripper/joint_states"
        return out

    def _ensure_motion_ready(self) -> None:
        status = self.robot_state()
        if not status["ready_for_motion"]:
            raise RuntimeError("motion rejected: fresh joint and hardware state are required")

    def _wait_future(self, future, timeout_s: float):
        event = threading.Event()
        future.add_done_callback(lambda _: event.set())
        if not event.wait(timeout_s):
            raise TimeoutError(f"ROS operation timed out after {timeout_s:g}s")
        exception = future.exception()
        if exception is not None:
            raise exception
        return future.result()

    def _poll_controllers(self) -> None:
        from controller_manager_msgs.srv import ListControllers

        if self._controller_poll_future is not None or not self._list_controllers.service_is_ready():
            return
        future = self._list_controllers.call_async(ListControllers.Request())
        self._controller_poll_future = future

        def completed(done):
            self._controller_poll_future = None
            try:
                result = done.result()
                states = {entry.name: entry.state for entry in result.controller}
                self._put("controllers", states)
                self._put("controller_error", None)
                self._publish_robot_state()
            except Exception as exc:
                self._put("controller_error", f"{type(exc).__name__}: {exc}")
                print(f"[robot_state] controller poll failed: {exc}", flush=True)

        future.add_done_callback(completed)

    def controller_states(self, max_cache_age_s: float = 2.0) -> dict[str, str]:
        from controller_manager_msgs.srv import ListControllers
        cached, received = self._get("controllers")
        if cached is not None and fresh(received, max_cache_age_s):
            return dict(cached)
        # Canvas starts cards concurrently. Serialize the fallback query so one
        # controller-manager response populates the cache for every card.
        with self._controller_query_lock:
            cached, received = self._get("controllers")
            if cached is not None and fresh(received, max_cache_age_s):
                return dict(cached)
            if not self._list_controllers.wait_for_service(timeout_sec=2.0):
                raise RuntimeError("/controller_manager/list_controllers is unavailable")
            result = self._wait_future(
                self._list_controllers.call_async(ListControllers.Request()), 3.0
            )
            states = {entry.name: entry.state for entry in result.controller}
            self._put("controllers", states)
            self._put("controller_error", None)
            return states

    @staticmethod
    def _require_states(states: dict[str, str], expected: dict[str, str]) -> None:
        failures = [f"{name}={states.get(name)!r}, expected {state!r}"
                    for name, state in expected.items() if states.get(name) != state]
        if failures:
            raise RuntimeError("controller readiness failed: " + "; ".join(failures))

    @staticmethod
    def _require_controllers(states: dict[str, str], names) -> None:
        missing = [name for name in names if name not in states]
        if missing:
            raise RuntimeError("controllers not reported by controller_manager: " + ", ".join(missing))

    def _require_controller(self, name: str, state: str = "active") -> None:
        actual = self.controller_states().get(name)
        if actual != state:
            raise RuntimeError(f"controller {name} is {actual!r}, expected {state!r}")

    def _drive_candidates(self) -> list[str]:
        config = self._cfg["plugins"]["base_drive"]
        candidates = config.get("cmd_topics") or [config.get("topic", "/cmd_vel")]
        return [str(topic) for topic in candidates if topic]

    def _drive_topic_status(self) -> dict[str, int]:
        return {topic: int(self._node.count_subscribers(topic))
                for topic in self._drive_candidates()}

    def _select_drive_topic(self, timeout_s: float = 3.0):
        deadline = time.monotonic() + timeout_s
        counts = self._drive_topic_status()
        selected = next((topic for topic in self._drive_candidates() if counts.get(topic, 0) > 0), None)
        while selected is None and time.monotonic() < deadline:
            time.sleep(0.1)
            counts = self._drive_topic_status()
            selected = next(
                (topic for topic in self._drive_candidates() if counts.get(topic, 0) > 0),
                None,
            )
        if selected is None:
            raise RuntimeError(f"no Panther base command topic has subscribers: {counts}")
        with self._drive_lock:
            if self._drive_pub is None or self._drive_topic != selected:
                self._drive_pub = self._node.create_publisher(
                    self._twist_type, selected, self._drive_qos
                )
                self._drive_topic = selected
            publisher = self._drive_pub
        match_deadline = time.monotonic() + timeout_s
        while not self._drive_publisher_matched(publisher) and time.monotonic() < match_deadline:
            time.sleep(0.05)
        if not self._drive_publisher_matched(publisher):
            raise RuntimeError(f"Panther base publisher did not match a subscriber on {selected}")
        return selected, self._drive_topic_status()

    @staticmethod
    def _drive_publisher_matched(publisher) -> bool:
        try:
            return publisher is not None and publisher.get_subscription_count() > 0
        except Exception:
            return False

    def _wait_for_pending_drive_stop(self, timeout_s: float) -> dict | None:
        with self._drive_lock:
            request = self._drive_stop_request
        if request is None:
            return None
        request["event"].wait(max(0.0, timeout_s))
        if request["result"] is not None:
            return dict(request["result"])
        return {"state": "stop_unconfirmed", "stop_confirmed": False,
                "topic": self._drive_topic, "reason": request["reason"],
                "action_id": request["action_id"],
                "last_error": request.get("last_error"),
                "message": "waiting for a matched subscriber before sending zero velocity"}

    def _drive_stop_worker(self, request: dict) -> None:
        from geometry_msgs.msg import Twist
        cfg = self._cfg["plugins"]["base_drive"]
        rate = max(1.0, float(cfg.get("publish_rate_hz", 20.0)))
        duration = max(0.1, float(cfg.get("stop_publish_duration_s", 1.0)))
        repetitions = max(1, int(cfg.get("stop_repetitions", 5)))
        period = 1.0 / rate
        sent = 0
        # Shutdown marks the device closed while other actuator workers are
        # still winding down. Keep the zero-velocity path alive until it is
        # confirmed or close() explicitly surfaces and retires it.
        while True:
            with self._drive_lock:
                if self._drive_stop_request is not request:
                    return
                publisher = self._drive_pub
                topic = self._drive_topic
            if not self._drive_publisher_matched(publisher):
                if request.get("publish_while_unmatched") and publisher is not None:
                    try:
                        publisher.publish(Twist())
                        request["unmatched_zero_attempts"] += 1
                    except Exception as exc:
                        request["last_error"] = f"{type(exc).__name__}: {exc}"
                time.sleep(0.05)
                continue
            deadline = time.monotonic() + duration
            sent = 0
            while time.monotonic() < deadline or sent < repetitions:
                with self._drive_lock:
                    if self._drive_stop_request is not request:
                        return
                if not self._drive_publisher_matched(publisher):
                    sent = 0
                    break
                try:
                    publisher.publish(Twist())
                except Exception as exc:
                    request["last_error"] = f"{type(exc).__name__}: {exc}"
                    sent = 0
                    break
                sent += 1
                time.sleep(period)
            if sent < repetitions:
                continue
            result = {"state": "idle", "stop_confirmed": True, "topic": topic,
                      "zero_commands_sent": sent, "reason": request["reason"],
                      "action_id": request["action_id"]}
            with self._drive_lock:
                if self._drive_stop_request is not request:
                    return
                request["result"] = result
                self._drive_stop_request = None
                request["event"].set()
            action_id = request["action_id"]
            if action_id:
                status = request["completion_status"]
                completion = dict(request.get("completion_result") or {})
                completion.update({"reason": request["reason"], "stop_confirmed": True,
                                   "zero_commands_sent": sent})
                _notify_completion(action_id, status, completion, "base_drive")
            return

    def base_check_available(self, owner):
        """Called under _base_gate: a resource label alone is not a motor lock."""
        if self._closed:
            raise RuntimeError("Panther device is closing")
        if owner != "base_servo" and self._base_servo is not None and self._base_servo._reserved:
            raise RuntimeError("base_servo owns the chassis; confirm its stop first")
        if owner != "controlled_spatial" and self._controlled_spatial is not None and self._controlled_spatial.nav:
            raise RuntimeError("Nav2 owns the chassis; stop navigation and await its terminal result")
        if self._drive_stop_request is not None or (owner != "base_drive" and self._drive_action_id is not None):
            raise RuntimeError("base_drive motion or its zero-output stop is still active")
        holder = self._body_holder()
        if holder is not None:
            raise RuntimeError(f"{holder} is moving an arm in the body frame; base motion waits until it ends")

    def _body_holder(self):
        """The owner of an arm claim that holds the base and lift still, if any."""
        with self._arm_lock:
            active = self._arm_active
            return active["action"] if active is not None and active.get("body") is not None else None

    def _body_reference(self):
        """Lift position and odometry pose now, or None when either is not fresh."""
        lift = self.lifting_state()
        values = lift.get("position") or []
        odom = self.odom_pose()
        if not lift.get("fresh") or not values or values[0] is None or odom is None:
            return None
        return {"lift_m": float(values[0]), "odom": odom}

    def _check_body_still(self, active) -> None:
        """Raise BodyMoved when the body left the pose recorded by claim_arm."""
        reference = active["body"]
        now = self._body_reference()
        if now is None:
            raise BodyMoved("base odometry or lift feedback went stale during the arm motion")
        moved = body_drift(reference["lift_m"], reference["odom"], now["lift_m"], now["odom"])
        if moved is not None:
            raise BodyMoved(f"the {moved} moved during the arm motion")

    def servo_prepare(self, dry_run=False):
        if not dry_run:
            self._ensure_motion_ready()
            self._require_controller("movebase3_drive_controller")
            from rcl_interfaces.srv import GetParameters
            client = self._node.create_client(GetParameters, "/movebase3_drive_controller/get_parameters")
            try:
                if not client.wait_for_service(timeout_sec=2):
                    raise RuntimeError("cannot verify the base controller command timeout")
                request = GetParameters.Request()
                request.names = ["cmd_vel_timeout"]
                result = self._wait_future(client.call_async(request), 3.)
                value = result.values[0]
                timeout = value.double_value if value.type == 3 else value.integer_value if value.type == 2 else None
                if timeout is None or not math.isfinite(timeout) or not 0 < timeout <= .5:
                    raise RuntimeError("base_servo requires controller cmd_vel_timeout in (0, 0.5] seconds")
            finally:
                self._node.destroy_client(client)
            self._select_drive_topic()

    def servo_publish(self, values):
        """All stream output stays on the robot domain and uses the existing route."""
        moving = any(values)
        if moving:
            self._ensure_motion_ready()
            states, received = self._get("controllers")
            if not fresh(received, 3.) or not states or states.get("movebase3_drive_controller") != "active":
                raise RuntimeError("base controller state is stale or inactive")
        with self._drive_lock:
            matched = self._drive_publisher_matched(self._drive_pub)
            if moving and (not matched or self._closed):
                raise RuntimeError("base command subscriber disappeared or device is closing")
            if self._drive_pub is not None:
                msg = self._twist_type()
                msg.linear.x, msg.linear.y, msg.angular.z = values[0], values[1], values[5]
                self._drive_pub.publish(msg)
            return matched

    def drive(self, args: dict) -> dict:
        if args.get("action", "move") == "move":
            self._ensure_motion_ready()
        with self._base_gate:
            action = args.get("action", "move")
            if action in ("move", "stop", "cancel"):
                if self._base_servo is not None:
                    self._base_servo.pause_for_explicit_command()
                if action in ("stop", "cancel") and self._controlled_spatial is not None and self._controlled_spatial.nav:
                    return self._controlled_spatial.stop_nav()
                if action == "move":
                    self.base_check_available("base_drive")
            return self._drive_impl(args)

    def _drive_impl(self, args: dict) -> dict:
        action = args.get("action", "move")
        if action in ("cancel", "stop"):
            return self.cancel_drive("cancelled_by_request", force=True)
        if action in ("start", "info"):
            states = self.controller_states()
            self._require_states(states, {"movebase3_drive_controller": "active"})
            topic, subscribers = self._select_drive_topic()
            return {"state": "ready", "controllers": states, "topic": topic,
                    "cmd_topics": subscribers}
        if action != "move":
            raise ValueError(f"unsupported base_drive action: {action}")
        self._ensure_motion_ready()
        from geometry_msgs.msg import Twist
        self._require_controller("movebase3_drive_controller")
        topic, subscribers = self._select_drive_topic()
        cfg = self._cfg["plugins"]["base_drive"]
        vx, vy, wz, duration = validate_drive(args, cfg)
        wz_deg_s = math.degrees(wz)
        rate = float(cfg["publish_rate_hz"])
        replaced = self.cancel_drive("replaced_by_new_command")
        if replaced.get("state") not in ("idle", "no_active_motion"):
            raise RuntimeError(
                "previous base stop is not confirmed; refusing a new velocity command"
            )
        action_id = str(args.get("action_id") or f"panther_base_{uuid4().hex[:12]}")
        with self._drive_lock:
            self._drive_generation += 1
            generation = self._drive_generation
            self._drive_action_id = action_id

        def run():
            try:
                period = 1.0 / rate
                deadline = time.monotonic() + duration
                while time.monotonic() < deadline:
                    with self._drive_lock:
                        if generation != self._drive_generation:
                            return
                        publisher = self._drive_pub
                        if not self._drive_publisher_matched(publisher):
                            subscriber_lost = True
                        else:
                            subscriber_lost = False
                        msg = Twist(); msg.linear.x = vx; msg.linear.y = vy; msg.angular.z = wz
                        if not subscriber_lost:
                            publisher.publish(msg)
                    if subscriber_lost:
                        self.cancel_drive(
                            "subscriber_lost", completion_status="error",
                            completion_result={"error": "base command subscriber disappeared"},
                        )
                        return
                    time.sleep(period)
                self.cancel_drive("duration_expired", completion_status="completed",
                                  completion_result={
                    "linear_x": vx, "linear_y": vy, "angular_z_deg_s": wz_deg_s,
                    "duration_s": duration, "stopped_automatically": True,
                })
            except Exception as exc:
                self.cancel_drive(
                    "motion_error", completion_status="error",
                    completion_result={"error": f"{type(exc).__name__}: {exc}"},
                )

        threading.Thread(target=run, daemon=True, name="panther_drive").start()
        return {"state": "queued", "action_id": action_id,
                "linear_x": vx, "linear_y": vy, "angular_z_deg_s": wz_deg_s,
                "duration_s": duration, "topic": topic, "cmd_topics": subscribers,
                "auto_stop": True}

    def cancel_drive(self, reason: str = "cancelled", *, force: bool = False,
                     completion_status: str = "cancelled",
                     completion_result: dict | None = None,
                     wait_s: float | None = None) -> dict:
        cfg = self._cfg["plugins"]["base_drive"]
        default_wait = (float(cfg.get("stop_match_timeout_s", 3.0))
                        + float(cfg.get("stop_publish_duration_s", 1.0)))
        pending = self._wait_for_pending_drive_stop(default_wait if wait_s is None else wait_s)
        if pending is not None:
            return pending
        with self._drive_lock:
            action_id = self._drive_action_id
            publisher = self._drive_pub
            if action_id is None and not force:
                return {"state": "no_active_motion", "stop_confirmed": True,
                        "topic": self._drive_topic, "action_id": None}
            if publisher is None:
                return {"state": "idle" if action_id is None else "stop_unconfirmed",
                        "stop_confirmed": action_id is None, "topic": self._drive_topic,
                        "reason": reason, "action_id": action_id}
            self._drive_action_id = None
            self._drive_generation += 1
            previous = self._drive_stop_request
            if previous is not None:
                previous["event"].set()
            request = {
                "action_id": action_id,
                "reason": reason,
                "completion_status": completion_status,
                "completion_result": completion_result or {},
                "event": threading.Event(),
                "result": None,
                "last_error": None,
                "publish_while_unmatched": reason == "driver_shutdown",
                "unmatched_zero_attempts": 0,
            }
            self._drive_stop_request = request
            thread = threading.Thread(
                target=self._drive_stop_worker, args=(request,), daemon=True,
                name="panther_drive_stop",
            )
            self._drive_stop_thread = thread
            thread.start()
        timeout = default_wait if wait_s is None else max(0.0, wait_s)
        request["event"].wait(timeout)
        if request["result"] is not None:
            return dict(request["result"])
        return {"state": "stop_unconfirmed", "stop_confirmed": False,
                "topic": self._drive_topic, "reason": reason,
                "action_id": action_id,
                "last_error": request.get("last_error"),
                "message": "waiting for a matched subscriber before sending zero velocity"}

    def _switch_controllers_exact(self, activate: list[str], deactivate: list[str]) -> None:
        from controller_manager_msgs.srv import SwitchController
        if not activate and not deactivate:
            return
        if not self._switch_controllers.wait_for_service(timeout_sec=2.0):
            raise RuntimeError("/controller_manager/switch_controller is unavailable")
        request = SwitchController.Request()
        populate_switch_request(request, activate, deactivate)
        response = self._wait_future(self._switch_controllers.call_async(request), 7.0)
        if not response.ok:
            raise RuntimeError("controller manager rejected arm mode switch")

    def arm(self, args: dict) -> dict:
        action = args.get("action", "move")
        if action in ("start", "info"):
            with self._arm_lock:
                active = ({key: self._arm_active[key] for key in
                           ("action_id", "action", "side", "duration_s")}
                          if self._arm_active else None)
            states = self.controller_states()
            self._require_controllers(states, (
                "dual_arm_forward_position_controller",
                "left_arm_joint_trajectory_position_controller",
                "right_arm_joint_trajectory_position_controller",
            ))
            if not fresh(self._get("joints")[1]):
                raise RuntimeError("fresh /joint_states is required for arm_control")
            if not self._joint_limits:
                raise RuntimeError("live /robot_description limits are required for arm_control")
            with self._arm_lock:
                fault = dict(self._arm_fault) if self._arm_fault else None
            return {"state": "fault" if fault else ("moving" if active else "ready"), "active": active,
                    "controller_fault": fault, "controllers": states,
                    "joint_state_fresh": fresh(self._get("joints")[1]),
                    "limits_loaded": bool(self._joint_limits)}
        if action in ("stop", "cancel"):
            return self._stop_arm("cancelled_by_request", wait_s=10.0)
        if action == "recover":
            return self._recover_arm_controllers()
        if action not in ("move", "move_separate", "home"):
            raise ValueError(f"unsupported arm_control action: {action}")
        self._ensure_motion_ready()
        self._check_arm_fault()
        cfg = self._cfg["plugins"]["arm_control"]
        max_duration = float(cfg["max_duration_s"])
        side = "both" if action == "move_separate" else args.get(
            "side", "both" if action == "home" else "left"
        )
        if side not in ("left", "right", "both"):
            raise ValueError("side must be left, right, or both")
        joint_msg, received = self._get("joints")
        if not fresh(received):
            raise RuntimeError("fresh /joint_states is required")
        current = {name: value for name, value in zip(joint_msg.name, joint_msg.position)}
        hold_limit_tolerance = math.radians(float(cfg.get("hold_limit_tolerance_deg", 0.5)))
        targets: dict[str, list[float]] = {}

        def read_joint_value(primary: str, legacy: str):
            primary_value = args.get(primary)
            legacy_value = args.get(legacy)
            if primary_value is not None and legacy_value is not None:
                raise ValueError(f"use {primary} or legacy {legacy}, not both")
            if primary_value is not None:
                return finite_number(primary_value, primary)
            if legacy_value is not None:
                return finite_number(legacy_value, legacy)
            return None

        shared_updates = {}
        for index, field in enumerate(ARM_JOINT_FIELDS):
            value = read_joint_value(field, f"j{index}_deg")
            if value is not None:
                shared_updates[index] = value

        def target_for(arm_side: str, names: tuple[str, ...]) -> list[float]:
            legacy_field = "positions_deg" if side == arm_side else f"{arm_side}_positions_deg"
            legacy = args.get(legacy_field)
            if legacy is not None:
                values = degrees_vector_to_radians(legacy, legacy_field, len(names))
                commanded_names = set(names)
            elif action == "home":
                home = cfg.get("home_pose_deg")
                if not isinstance(home, dict) or not home:
                    raise RuntimeError("arm_control home_pose_deg is not configured; refusing unverified home")
                values = [current.get(name) if home.get(name) is None
                          else math.radians(finite_number(home[name], f"home_pose_deg.{name}"))
                          for name in names]
                commanded_names = {name for name in names if home.get(name) is not None}
            elif action == "move" and shared_updates:
                updates = {
                    name: math.radians(
                        shared_updates[index]
                        * (ARM_MIRROR_SIGNS[index]
                           if side == "both" and arm_side == "right" else 1.0)
                    )
                    for index, name in enumerate(names)
                    if index in shared_updates
                }
                values = [updates.get(name, current.get(name)) for name in names]
                commanded_names = set(updates)
            else:
                prefix = "la" if arm_side == "left" else "ra"
                side_prefix = "l" if arm_side == "left" else "r"
                updates = {}
                for index, (name, field) in enumerate(zip(names, ARM_JOINT_FIELDS)):
                    value = read_joint_value(f"{side_prefix}_{field}", f"{prefix}{index}_deg")
                    if value is not None:
                        updates[name] = math.radians(value)
                if not updates:
                    if action == "move":
                        raise ValueError("at least one arm joint target is required")
                    raise ValueError(f"at least one {arm_side} arm joint target is required")
                values = [updates.get(name, current.get(name)) for name in names]
                commanded_names = set(updates)
            effective_limits = intersect_joint_limits(
                names, self._model_joint_limits, self._joint_limits
            )
            return validate_joint_target(
                names, values, effective_limits, current,
                commanded_joint_names=commanded_names,
                hold_limit_tolerance_rad=hold_limit_tolerance,
            )

        if side in ("left", "both"):
            targets["left"] = target_for("left", LEFT_ARM_JOINTS)
        if side in ("right", "both"):
            targets["right"] = target_for("right", RIGHT_ARM_JOINTS)

        distance = max(abs(value - float(current[name]))
                       for arm_side, values in targets.items()
                       for name, value in zip(LEFT_ARM_JOINTS if arm_side == "left" else RIGHT_ARM_JOINTS,
                                              values))
        requested = None
        if args.get("duration_s") is None:
            speed = math.radians(float(cfg.get("speed_deg_s", 20.0)))
            duration = min(max_duration, max(float(cfg.get("min_duration_s", 1.0)), distance / speed))
        else:
            requested = duration = finite_number(args.get("duration_s"), "duration_s")
            if not 1.0 <= duration <= max_duration:
                raise ValueError(f"duration_s must be in [1.0, {max_duration}]")
        # No per-command angle cap any more, so the joint speed is bounded here:
        # a short duration_s is stretched until the largest joint stays within it.
        max_speed = finite_number(cfg.get("max_speed_deg_s", ARM_MAX_SPEED_DEG_S), "max_speed_deg_s")
        if max_speed <= 0:
            raise ValueError("max_speed_deg_s must be positive")
        duration = max(duration, distance / math.radians(max_speed))
        if duration > max_duration:
            raise ValueError(
                f"moving {math.degrees(distance):.1f} deg at no more than {max_speed:g} deg/s "
                f"needs {duration:.1f} s, above max_duration_s {max_duration:g}; split the move"
            )

        with self._arm_lock:
            if self._arm_active:
                raise RuntimeError("an arm move is already active; call stop first")
            self._check_arm_fault()
            if self._teleop_active:
                raise RuntimeError("arm_control cannot run while teleop_control is active")
            action_id = str(args.get("action_id") or f"panther_arm_{uuid4().hex[:12]}")
            active = {"action_id": action_id, "action": action, "side": side,
                      "duration_s": duration, "stop": threading.Event(), "handles": {},
                      "thread": None}
            self._arm_active = active
            thread = threading.Thread(
                target=self._run_arm,
                args=(active, targets),
                daemon=True,
                name="panther_arm_motion",
            )
            active["thread"] = thread
            thread.start()
        result = {"state": "queued", "action_id": action_id, "action": action,
                  "side": side, "duration_s": duration}
        if requested is not None and duration > requested:
            result["requested_duration_s"] = requested
            result["note"] = f"duration lengthened to keep every joint at or below {max_speed:g} deg/s"
        return result

    def _run_arm(self, active: dict, targets: dict[str, list[float]]) -> None:
        from builtin_interfaces.msg import Duration
        from control_msgs.action import FollowJointTrajectory
        from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

        action_id = active["action_id"]
        restore_activate: list[str] = []
        restore_deactivate: list[str] = []
        switched = False
        result: dict = {"side": active["side"], "duration_s": active["duration_s"]}
        status = "error"
        try:
            states = self.controller_states()
            forward = "dual_arm_forward_position_controller"
            requested = [f"{side}_arm_joint_trajectory_position_controller" for side in targets]
            activate = [name for name in requested if states.get(name) != "active"]
            deactivate = [forward] if states.get(forward) == "active" else []
            restore_activate = list(deactivate)
            restore_deactivate = list(activate)
            if active["stop"].is_set():
                status = "cancelled"
                return
            self._switch_controllers_exact(activate, deactivate)
            switched = bool(activate or deactivate)
            for arm_side, positions in targets.items():
                if active["stop"].is_set():
                    status = "cancelled"
                    return
                client = self._arm_actions[arm_side]
                if not client.wait_for_server(timeout_sec=3.0):
                    raise RuntimeError(f"{arm_side} FollowJointTrajectory action is unavailable")
                trajectory = JointTrajectory()
                trajectory.joint_names = list(LEFT_ARM_JOINTS if arm_side == "left" else RIGHT_ARM_JOINTS)
                point = JointTrajectoryPoint(); point.positions = positions
                duration = active["duration_s"]
                point.time_from_start = Duration(sec=int(duration),
                                                   nanosec=int((duration % 1.0) * 1_000_000_000))
                trajectory.points = [point]
                goal = FollowJointTrajectory.Goal(); goal.trajectory = trajectory
                handle = self._wait_future(client.send_goal_async(goal), 5.0)
                if not handle.accepted:
                    raise RuntimeError(f"{arm_side} trajectory goal was rejected")
                with self._arm_lock:
                    active["handles"][arm_side] = handle
            results = {}
            for arm_side, handle in list(active["handles"].items()):
                wrapped = self._wait_future(handle.get_result_async(), active["duration_s"] + 8.0)
                results[arm_side] = {"status": int(wrapped.status),
                                     "error_code": int(wrapped.result.error_code),
                                     "error_string": wrapped.result.error_string}
                if wrapped.result.error_code != 0 and not active["stop"].is_set():
                    raise RuntimeError(f"{arm_side} trajectory failed: {wrapped.result.error_string}")
            result["result"] = results
            status = "cancelled" if active["stop"].is_set() else "completed"
        except Exception as exc:
            result["error"] = f"{type(exc).__name__}: {exc}"
            status = "cancelled" if active["stop"].is_set() else "error"
        finally:
            try:
                if switched:
                    self._switch_controllers_exact(restore_activate, restore_deactivate)
                result["controllers_restored"] = True
            except Exception as exc:
                result["controllers_restored"] = False
                result["restore_error"] = f"{type(exc).__name__}: {exc}"
                self._latch_arm_fault(result["restore_error"], restore_activate, restore_deactivate)
                status = "error"
            with self._arm_lock:
                if self._arm_active is active:
                    self._arm_active = None
            _notify_completion(action_id, status, result, "arm_control")

    def _latch_arm_fault(self, error: str, activate, deactivate) -> None:
        """Remember the controller modes a failed restore owed; arm motion waits for recover."""
        with self._arm_lock:
            fault = self._arm_fault or {"expected": {}}
            expected = dict(fault["expected"])
            expected.update({name: "active" for name in activate})
            expected.update({name: "inactive" for name in deactivate})
            self._arm_fault = {"error": error, "expected": expected, "at_ms": int(time.time() * 1000)}
        print(f"[arm_control] controller restore failed, arm motion blocked until recover: {error}", flush=True)

    def _check_arm_fault(self) -> None:
        with self._arm_lock:
            fault = self._arm_fault
        if fault:
            raise ArmControllerFault(
                f"arm controllers were not restored after an earlier arm action ({fault['error']}); "
                "check them, then run arm_control recover before moving the arms")

    def _recover_arm_controllers(self) -> dict:
        """Put the controllers back in the modes the failed restore owed, and verify before unblocking."""
        with self._arm_lock:
            if self._arm_active:
                raise RuntimeError("an arm move is active; call stop first")
            fault = self._arm_fault
        if fault is None:
            return {"state": "ready", "recovered": False, "message": "no arm controller fault is latched"}
        expected = fault["expected"]
        states = self.controller_states(max_cache_age_s=0.0)
        self._require_controllers(states, expected)
        self._switch_controllers_exact(
            [name for name, mode in expected.items() if mode == "active" and states[name] != "active"],
            [name for name, mode in expected.items() if mode == "inactive" and states[name] == "active"])
        states = self.controller_states(max_cache_age_s=0.0)
        wrong = {name: states.get(name) for name, mode in expected.items()
                 if (states.get(name) == "active") != (mode == "active")}
        if wrong:
            raise ArmControllerFault(f"arm controllers are still not in the expected modes: {wrong}")
        with self._arm_lock:
            if self._arm_fault is fault:
                self._arm_fault = None
        return {"state": "ready", "recovered": True, "controllers": {name: states[name] for name in expected}}

    def _stop_arm(self, reason: str, wait_s: float) -> dict:
        with self._arm_lock:
            active = self._arm_active
            if not active:
                return {"state": "idle", "stopped": False}
            active["stop"].set()
            handles = list(active["handles"].values())
            thread = active.get("thread")
            action_id = active["action_id"]
        for handle in handles:
            try:
                handle.cancel_goal_async()
            except Exception as exc:
                print(f"[arm_control] cancel failed: {exc}", flush=True)
        if thread is not None and thread is not threading.current_thread():
            thread.join(timeout=wait_s)
        return {"state": "idle" if not thread or not thread.is_alive() else "stopping",
                "stopped": True, "reason": reason, "action_id": action_id}

    def arm_joint_positions(self, *, max_age_s: float = 2.0) -> list[float] | None:
        joint_msg, received = self._get("joints")
        if joint_msg is None or not fresh(received, max_age_s):
            return None
        by_name = {name: float(val) for name, val in zip(joint_msg.name, joint_msg.position)}
        ordered = (*LEFT_ARM_JOINTS, *RIGHT_ARM_JOINTS)
        if any(name not in by_name for name in ordered):
            return None
        result = [by_name[name] for name in ordered]
        return result if all(map(math.isfinite, result)) else None

    def teleop_replay_positions(self) -> list[float]:
        self._ensure_motion_ready()
        states, received = self._get("controllers")
        if not fresh(received, 3.0) or (states or {}).get("dual_arm_forward_position_controller") != "active":
            raise RuntimeError("replay_forward_controller_not_active")
        positions = self.arm_joint_positions(max_age_s=0.2)
        if positions is None:
            raise RuntimeError("replay_joint_feedback_unavailable")
        return positions

    def teleop_joint_limits(self):
        return dict(self._joint_limits or {})

    def teleop_prepare(self, live: bool = True, *, enable_gripper: bool = True) -> dict:
        with self._arm_lock:
            if live and self._arm_active is not None:
                raise RuntimeError("teleop_control cannot start while arm_control motion is active")
            if live:
                self._check_arm_fault()
            if self.arm_joint_positions() is None:
                raise RuntimeError("fresh /joint_states for all 16 arm joints is required")
            ordered = (*LEFT_ARM_JOINTS, *RIGHT_ARM_JOINTS)
            if not self._joint_limits:
                raise RuntimeError("live /robot_description limits are required for teleop_control")
            missing_limits = [name for name in ordered if name not in self._joint_limits]
            if missing_limits:
                raise RuntimeError(
                    f"live /robot_description limits missing arm joints: {', '.join(missing_limits)}"
                )
            states = self.controller_states()
            if live:
                self._ensure_motion_ready()
                forward = "dual_arm_forward_position_controller"
                if states.get(forward) != "active":
                    deactivate = [
                        name for name in (
                            "left_arm_joint_trajectory_position_controller",
                            "right_arm_joint_trajectory_position_controller",
                        )
                        if states.get(name) == "active"
                    ]
                    self._switch_controllers_exact([forward], deactivate)
                    states = self.controller_states()
                    if states.get(forward) != "active":
                        raise RuntimeError(f"{forward} failed to activate")
                self._teleop_active = True
                self._teleop_grippers_owned = enable_gripper
        return {"controllers": states}

    def teleop_set_gripper_enabled(self, enabled: bool) -> None:
        with self._arm_lock:
            self._teleop_grippers_owned = self._teleop_active and enabled

    def teleop_release(self) -> None:
        with self._arm_lock:
            self._teleop_active = False
            self._teleop_grippers_owned = False

    def teleop_publish_arms(self, positions_16: list[float]) -> None:
        if len(positions_16) != 16:
            raise ValueError("dual_arm_forward_position_controller requires 16 joint positions")
        from std_msgs.msg import Float64MultiArray
        msg = Float64MultiArray()
        msg.data = [float(v) for v in positions_16]
        with self._arm_lock:
            if not self._teleop_active:
                raise RuntimeError("teleop_control does not own the Panther arms")
            self._dual_arm_pub.publish(msg)

    def teleop_publish_gripper(self, side: str, position: float) -> None:
        with self._arm_lock:
            if not self._teleop_grippers_owned:
                raise RuntimeError("teleop_control does not own the Panther grippers")
            self._publish_gripper_position(side, min(1.0, max(0.0, float(position))))

    def _publish_gripper_position(self, side: str, position: float) -> None:
        from sensor_msgs.msg import JointState
        from unix_msgs.msg import GripperCommand
        msg = GripperCommand()
        msg.mode = "parallel"
        cmd = JointState()
        cmd.name = [""]
        cmd.position = [position]
        msg.command = cmd
        (self._left_gripper_pub if side == "left" else self._right_gripper_pub).publish(msg)

    def gripper(self, args: dict) -> dict:
        action = args.get("action", "set")
        if action == "stop":
            return {
                "state": "idle",
                "note": "single position command: nothing is in flight in this driver, and no further command will be sent",
            }
        if action in ("start", "info"):
            states = self.controller_states()
            self._require_states(states, {
                "left_unix_gripper3_controller": "active",
                "right_unix_gripper3_controller": "active",
            })
            feedback = self.gripper_state()
            stale = [side for side in ("left", "right") if not feedback[side]["fresh"]]
            if stale:
                raise RuntimeError("fresh gripper feedback is required for: " + ", ".join(stale))
            return {"state": "ready", "feedback": feedback, "controllers": states}
        if action not in ("set", "open", "close"):
            raise ValueError(f"unsupported gripper action: {action}")
        self._ensure_motion_ready()
        side = args.get("side", "both")
        if side not in ("left", "right", "both"):
            raise ValueError("side must be left, right, or both")
        sides = ("left", "right") if side == "both" else (side,)
        states = self.controller_states()
        unavailable = [name for name in (f"{item}_unix_gripper3_controller" for item in sides)
                       if states.get(name) != "active"]
        if unavailable:
            raise RuntimeError("inactive gripper controllers: " + ", ".join(unavailable))
        cfg = self._cfg["plugins"].get("gripper", {})
        position = (float(cfg.get("open_position", 0.0)) if action == "open" else
                    float(cfg.get("closed_position", 1.0)) if action == "close" else
                    finite_number(args.get("position"), "position"))
        if not 0.0 <= position <= 1.0:
            raise ValueError("position must be in [0, 1]")
        with self._arm_lock:
            if self._teleop_grippers_owned:
                raise RuntimeError("Panther grippers are reserved by teleop_control")
            for item in sides:
                self._publish_gripper_position(item, position)
        return {"state": "commanded", "side": side, "mode": "parallel", "position": position}

    def lifting(self, args: dict) -> dict:
        action = args.get("action", "set_position")
        if action == "stop":
            return {
                "state": "idle",
                "note": "single position command: nothing is in flight in this driver, and no further command will be sent",
            }
        if action in ("start", "info"):
            states = self.controller_states()
            self._require_states(states, {"lifting_controller": "active"})
            feedback = self.lifting_state()
            if not feedback["fresh"]:
                raise RuntimeError("fresh /lifting_controller/joint_states is required")
            minimum, maximum, limit_source, joint_name = self._lifting_limits()
            return {"state": "ready", "feedback": feedback, "controllers": states,
                    "limits_m": [minimum, maximum], "limit_source": limit_source,
                    "joint_name": joint_name}
        if action not in ("set_position", "home"):
            raise ValueError(f"unsupported lifting action: {action}")
        self._ensure_motion_ready()
        from sensor_msgs.msg import JointState
        self._require_controller("lifting_controller")
        configured = self._cfg["plugins"].get("lifting", {})
        position = (finite_number(configured.get("home_position_m", 0.6), "home_position_m")
                    if action == "home" else
                    finite_number(args.get("position_m"), "position_m"))
        minimum, maximum, limit_source, joint_name = self._lifting_limits()
        if maximum < minimum:
            raise RuntimeError("lifting limits are invalid; refusing motion")
        if not minimum <= position <= maximum:
            raise ValueError(f"position_m must be in [{minimum}, {maximum}]")
        message = JointState()
        message.header.stamp = self._node.get_clock().now().to_msg()
        message.name = [""]; message.position = [position]
        message.velocity = []; message.effort = []
        with self._arm_lock:  # claim_arm sets the body hold under this lock
            holder = self._body_holder()
            if holder is not None:
                raise RuntimeError(f"{holder} is moving an arm in the body frame; lifting waits until it ends")
            self._lifting_pub.publish(message)
        return {"state": "commanded", "action": action, "position_m": position,
                "limits_m": [minimum, maximum], "limit_source": limit_source,
                "joint_name": joint_name}

    def _head_info(self, card_name: str) -> dict:
        with self._head_lock:
            active = ({key: self._head_active[key] for key in
                       ("action_id", "action", "speed", "speed_deg_s")
                       if key in self._head_active}
                      if self._head_active else None)
        states = self.controller_states()
        self._require_states(states, {"head_forward_position_controller": "active"})
        joint_msg, received = self._get("joints")
        if joint_msg is None or not fresh(received):
            raise RuntimeError(f"fresh /joint_states is required for {card_name}")
        with self._lock:
            live_limits = dict(self._joint_limits)
        missing = [name for name in HEAD_JOINTS if name not in live_limits]
        if missing:
            raise RuntimeError("live URDF limits are required for: " + ", ".join(missing))
        return {"state": "moving" if active else "ready", "active": active,
                "limits_loaded": True, "controllers": states}

    def _head_preflight(
        self, plugin_name: str
    ) -> tuple[dict[str, float], dict, dict[str, tuple[float, float]]]:
        """Validate readiness, controller, fresh joints, and effective head limits."""
        self._ensure_motion_ready()
        self._require_controller("head_forward_position_controller")
        joint_msg, received = self._get("joints")
        if joint_msg is None or not fresh(received):
            raise RuntimeError("fresh /joint_states is required")
        current = {name: value for name, value in zip(joint_msg.name, joint_msg.position)}
        with self._lock:
            live_limits = dict(self._joint_limits)
        # Raise RuntimeError (-32603 not-ready), not ValueError (-32602 invalid params), matching _head_info.
        missing = [name for name in HEAD_JOINTS if name not in live_limits]
        if missing:
            raise RuntimeError("live URDF limits are required for: " + ", ".join(missing))
        urdf_limits = intersect_joint_limits(HEAD_JOINTS, self._model_joint_limits, live_limits)
        plugins_cfg = self._cfg.get("plugins", {})
        cfg = dict(plugins_cfg.get("head", {}))
        if plugin_name != "head":
            cfg.update(plugins_cfg.get(plugin_name, {}))
        yaw_min, yaw_max, pitch_min, pitch_max = effective_head_cfg_bounds_deg(cfg)
        configured_limits = {
            HEAD_JOINTS[0]: (math.radians(yaw_min), math.radians(yaw_max)),
            HEAD_JOINTS[1]: (math.radians(pitch_min), math.radians(pitch_max)),
        }
        effective_limits = intersect_joint_limits(HEAD_JOINTS, configured_limits, urdf_limits)
        return current, cfg, effective_limits

    @staticmethod
    def _head_publish_rate_hz(cfg: dict) -> float:
        publish_rate_hz = finite_number(
            cfg.get("publish_rate_hz", 20.0),
            "publish_rate_hz",
        )
        if publish_rate_hz <= 0:
            raise ValueError("publish_rate_hz must be positive")
        return publish_rate_hz

    @staticmethod
    def _head_motion_timing(cfg: dict, speed_name: str) -> tuple[float, float]:
        if speed_name not in ("low", "high"):
            raise ValueError("speed must be low or high")
        speed_deg_s = finite_number(
            cfg.get(f"{speed_name}_speed_deg_s"),
            f"{speed_name}_speed_deg_s",
        )
        if speed_deg_s <= 0:
            raise ValueError(f"{speed_name}_speed_deg_s must be positive")
        return speed_deg_s, PantherDevice._head_publish_rate_hz(cfg)

    @staticmethod
    def _head_gesture_motion_timing(cfg: dict, speed_name: str) -> tuple[float, float]:
        speeds = head_gesture_speeds_deg_s(cfg)
        if speed_name not in speeds:
            raise ValueError("speed must be low, medium, or high")
        return speeds[speed_name], PantherDevice._head_publish_rate_hz(cfg)

    def head(self, args: dict) -> dict:
        action = args.get("action", "look")
        if action in ("start", "info"):
            return self._head_info("head")
        if action in ("stop", "cancel"):
            return self._stop_head("cancelled_by_request", wait_s=5.0)
        if action not in ("look", "home"):
            raise ValueError(f"unsupported head action: {action}")
        current, cfg, effective_limits = self._head_preflight("head")
        if action == "home":
            home_yaw_deg, home_pitch_deg = head_home_pose_deg(cfg)
            target = [math.radians(home_yaw_deg), math.radians(home_pitch_deg)]
        else:
            target = head_target_from_degrees(args, current)
        yaw_min, yaw_max, pitch_min, pitch_max = effective_head_cfg_bounds_deg(cfg)
        target_deg = [math.degrees(value) if value is not None else None for value in target]
        if target_deg[0] is not None and not yaw_min <= target_deg[0] <= yaw_max:
            raise ValueError(f"yaw_deg must be in [{yaw_min}, {yaw_max}]")
        if target_deg[1] is not None and not pitch_min <= target_deg[1] <= pitch_max:
            raise ValueError(f"pitch_deg must be in [{pitch_min}, {pitch_max}]")
        for name, value in zip(HEAD_JOINTS, target):
            if value is None:
                raise RuntimeError(f"fresh joint state is missing {name}")
            lower, upper = effective_limits[name]
            if not lower <= value <= upper:
                raise ValueError(
                    f"{name} target {math.degrees(value):.2f} deg is outside URDF limit "
                    f"[{math.degrees(lower):.2f}, {math.degrees(upper):.2f}] deg"
                )
        for name in HEAD_JOINTS:
            if name not in current:
                raise RuntimeError(f"fresh joint state is missing {name}")
        start_pos = [finite_number(current[name], f"current.{name}") for name in HEAD_JOINTS]
        speed_name = "low" if action == "home" else str(args.get("speed", "high"))
        speed_deg_s, publish_rate_hz = self._head_motion_timing(cfg, speed_name)

        action_id = str(args.get("action_id") or f"panther_head_{uuid4().hex[:12]}")
        active = {"action_id": action_id, "action": action, "speed": speed_name,
                  "speed_deg_s": speed_deg_s, "publish_rate_hz": publish_rate_hz,
                  "stop": threading.Event(), "thread": None}
        self._start_head_worker(
            active,
            self._run_head_motion,
            (active, start_pos, target),
            f"panther_head_{action}",
        )
        return {"state": "queued", "action_id": action_id,
                "action": action, "speed": speed_name, "speed_deg_s": speed_deg_s,
                "yaw_deg": math.degrees(target[0]), "pitch_deg": math.degrees(target[1])}

    def _run_head_motion(self, active: dict, start: list[float], target: list[float]) -> None:
        from std_msgs.msg import Float64MultiArray
        rate = active["publish_rate_hz"]
        speed = math.radians(active["speed_deg_s"])
        distance = max(abs(b - a) for a, b in zip(start, target))
        steps = max(1, math.ceil(distance / speed * rate))
        status = "completed"
        result = {"action": active["action"], "speed": active["speed"],
                  "speed_deg_s": active["speed_deg_s"],
                  "yaw_deg": math.degrees(target[0]), "pitch_deg": math.degrees(target[1])}
        try:
            for index in range(1, steps + 1):
                if active["stop"].wait(1.0 / rate):
                    status = "cancelled"
                    break
                message = Float64MultiArray()
                message.data = [a + (b - a) * index / steps for a, b in zip(start, target)]
                self._head_pub.publish(message)
        except Exception as exc:
            status = "error"
            result["error"] = f"{type(exc).__name__}: {exc}"
        finally:
            with self._head_lock:
                if self._head_active is active:
                    self._head_active = None
            _notify_completion(active["action_id"], status, result, "head")

    def head_gesture_response_sent(self, action_id) -> None:
        if isinstance(action_id, AdmittedAction):
            self._head_gesture_gate.release(str(action_id))

    def _start_head_worker(self, active: dict, target, args: tuple, name: str) -> None:
        """Atomically stop any active head worker, wait for exit, and start its replacement."""
        with self._head_arb_lock:
            stopped = self._stop_head("replaced_by_new_command", wait_s=5.0)
            if stopped.get("state") == "stopping":
                raise RuntimeError("previous head motion is still stopping; call stop and retry")
            with self._head_lock:
                thread = threading.Thread(target=target, args=args, daemon=True, name=name)
                active["thread"] = thread
                self._head_active = active
                try:
                    thread.start()
                except Exception:
                    if self._head_active is active:
                        self._head_active = None
                    active["thread"] = None
                    raise

    def _stop_head(self, reason: str, wait_s: float) -> dict:
        # Serialize with _start_head_worker (re-entrant RLock) so a stop cannot
        # report idle while a replacement head/head_gesture worker is starting.
        with self._head_arb_lock:
            with self._head_lock:
                active = self._head_active
                if not active:
                    return {"state": "idle", "stopped": False}
                active["stop"].set()
                thread = active.get("thread")
                action_id = active["action_id"]
            if thread is not None and thread is not threading.current_thread():
                thread.join(timeout=wait_s)
            return {"state": "idle" if not thread or not thread.is_alive() else "stopping",
                    "stopped": True, "reason": reason, "action_id": action_id}

    def head_gesture(self, args: dict) -> dict:
        action = args.get("action", "nod")
        if action in ("start", "info"):
            return self._head_info("head_gesture")
        if action in ("stop", "cancel"):
            return self._stop_head("cancelled_by_request", wait_s=5.0)
        if action not in HEAD_GESTURE_ACTIONS:
            raise ValueError(f"unsupported head_gesture action: {action}")
        current, cfg, effective_limits = self._head_preflight("head_gesture")
        start_pos = []
        for name in HEAD_JOINTS:
            if name not in current:
                raise RuntimeError(f"fresh joint state is missing {name}")
            start_pos.append(finite_number(current[name], f"current.{name}"))

        # Fail closed on out-of-limit starting pose (including encoder-noise
        # overshoot via hold_limit_tolerance_rad=0.0); `head home` remains the
        # recovery path when the head rests slightly past a bound.
        start_pos = validate_joint_target(
            HEAD_JOINTS,
            start_pos,
            effective_limits,
            current,
            commanded_joint_names=set(),
            hold_limit_tolerance_rad=0.0,
        )

        waypoints, meta = plan_head_gesture(
            action, args, cfg, model_limits_deg=self.schema_joint_limits_deg()
        )
        for yaw_rad, pitch_rad, _hold_s in waypoints:
            validate_joint_target(
                HEAD_JOINTS, [yaw_rad, pitch_rad], effective_limits, current
            )

        speed_name = meta["speed"]
        speed_deg_s, publish_rate_hz = self._head_gesture_motion_timing(cfg, speed_name)

        estimated_s = head_gesture_duration_s(
            start_pos, waypoints, math.radians(speed_deg_s), publish_rate_hz
        )
        # Always mint a fresh action_id so a client-supplied duplicate cannot
        # overwrite an open CompletionGate entry owned by an earlier worker.
        action_id = f"panther_head_gesture_{uuid4().hex[:12]}"
        active = {
            "action_id": action_id,
            "action": action,
            "speed": speed_name,
            "speed_deg_s": speed_deg_s,
            "publish_rate_hz": publish_rate_hz,
            "stop": threading.Event(),
            "thread": None,
        }
        self._head_gesture_gate.open(action_id)
        try:
            self._start_head_worker(
                active,
                self._run_head_gesture,
                (active, start_pos, waypoints, meta),
                f"panther_head_gesture_{action}",
            )
        except Exception:
            self._head_gesture_gate.close(action_id)
            raise
        response = {
            "state": "queued",
            "action_id": AdmittedAction(action_id),
            "action": action,
            "speed": speed_name,
            "speed_deg_s": speed_deg_s,
            "waypoints": len(waypoints),
            "estimated_duration_s": round(estimated_s, 2),
        }
        for key in ("cycles", "amplitude_deg", "hold_s"):
            if key in meta:
                response[key] = meta[key]
        return response

    def _check_head_gesture_runtime_ready(self) -> None:
        joint_msg, received = self._get("joints")
        if joint_msg is None or not fresh(received):
            raise RuntimeError("fresh /joint_states lost during head_gesture")
        controllers, controllers_at = self._get("controllers")
        if not fresh(controllers_at, HEAD_GESTURE_CONTROLLER_CACHE_MAX_AGE_S) or not controllers:
            raise RuntimeError("fresh controller_manager state lost during head_gesture")
        if controllers.get("head_forward_position_controller") != "active":
            raise RuntimeError("head_forward_position_controller is no longer active")

    def _run_head_gesture(
        self,
        active: dict,
        start: list[float],
        waypoints: list[tuple[float, float, float]],
        meta: dict,
    ) -> None:
        from std_msgs.msg import Float64MultiArray

        rate = active["publish_rate_hz"]
        speed_rad_s = math.radians(active["speed_deg_s"])
        status = "completed"
        result = {
            "action": active["action"],
            "speed": active["speed"],
            "speed_deg_s": active["speed_deg_s"],
            "waypoints": len(waypoints),
            "completed_waypoints": 0,
        }
        for key in ("cycles", "amplitude_deg", "hold_s"):
            if key in meta:
                result[key] = meta[key]
        current_cmd = [float(start[0]), float(start[1])]
        try:
            for yaw_rad, pitch_rad, hold_s in waypoints:
                target = [yaw_rad, pitch_rad]
                steps, _ = head_gesture_segment_steps(current_cmd, target, speed_rad_s, rate)
                for index in range(1, steps + 1):
                    if active["stop"].wait(1.0 / rate):
                        status = "cancelled"
                        break
                    self._check_head_gesture_runtime_ready()
                    alpha = 0.5 * (1.0 - math.cos(math.pi * index / steps))
                    message = Float64MultiArray()
                    message.data = [
                        a + (b - a) * alpha for a, b in zip(current_cmd, target)
                    ]
                    self._head_pub.publish(message)
                if status != "completed":
                    break
                current_cmd = target
                if hold_s > 0.0:
                    deadline = time.monotonic() + hold_s
                    while True:
                        remaining = deadline - time.monotonic()
                        if remaining <= 0.0:
                            break
                        if active["stop"].wait(min(0.1, remaining)):
                            status = "cancelled"
                            break
                        self._check_head_gesture_runtime_ready()
                if status != "completed":
                    break
                result["completed_waypoints"] += 1
        except Exception as exc:
            status = "error"
            result["error"] = f"{type(exc).__name__}: {exc}"
        finally:
            with self._head_lock:
                if self._head_active is active:
                    self._head_active = None
            if not self._head_gesture_gate.wait(
                active["action_id"], HEAD_GESTURE_RESPONSE_BARRIER_S
            ):
                print(
                    f"[completion] head_gesture action_id={active['action_id']} "
                    f"response barrier timed out after {HEAD_GESTURE_RESPONSE_BARRIER_S}s; "
                    "sending completion anyway",
                    flush=True,
                )
            _notify_completion(active["action_id"], status, result, "head_gesture")

    # ── Arm access for the same-driver vision_pick_and_drop card ─────────────
    # The card plans its own joint waypoints. These methods keep every ROS
    # command, controller switch and limit check in this adapter, and share
    # arm_control's exclusivity record: neither card can move an arm while the
    # other does, and arm_control stop/interrupt also stops the card's motion.

    def live_robot_description(self) -> str:
        with self._lock:
            return self._urdf

    def arm_limits(self, side: str) -> dict[str, tuple[float, float]]:
        names = LEFT_ARM_JOINTS if side == "left" else RIGHT_ARM_JOINTS
        with self._lock:
            live = dict(self._joint_limits)
        if not live:
            raise RuntimeError("live /robot_description limits are required")
        return intersect_joint_limits(names, self._model_joint_limits, live)

    def joint_positions(self, max_age_s: float = 0.5) -> dict[str, float]:
        message, received = self._get("joints")
        if message is None or not fresh(received, max_age_s):
            raise RuntimeError("fresh /joint_states is required")
        return {name: float(value) for name, value in zip(message.name, message.position)}

    def ensure_motion_ready(self) -> None:
        self._ensure_motion_ready()

    def odom_pose(self) -> dict | None:
        message, received = self._get("odom")
        if message is None or not fresh(received):
            return None
        position = message.pose.pose.position
        q = message.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        return {"frame_id": message.header.frame_id, "x": float(position.x),
                "y": float(position.y), "yaw": float(yaw)}

    def claim_arm(self, side: str, owner: str) -> dict:
        """Reserve one arm and activate its trajectory controller until release_arm.

        The claim also holds the body: its trajectories are planned in body_link, so
        base and lift commands are refused until release_arm, and follow_arm_trajectory
        stops if the base or lift moves anyway (for example from outside this driver).
        """
        if side not in ("left", "right"):
            raise ValueError("side must be left or right")
        with self._base_gate, self._arm_lock:
            if self._arm_active:
                raise RuntimeError("an arm move is already active; call stop first")
            self._check_arm_fault()
            if self._teleop_active:
                raise RuntimeError(f"{owner} cannot take an arm while teleop_control is active")
            self.base_check_available(owner)
            body = self._body_reference()
            if body is None:
                raise RuntimeError("fresh base odometry and lift feedback are required to claim an arm")
            active = {"action_id": f"{owner}_{uuid4().hex[:12]}", "action": owner, "side": side,
                      "duration_s": None, "stop": threading.Event(), "handles": {},
                      "thread": threading.current_thread(), "restore": None, "body": body}
            self._arm_active = active
        try:
            states = self.controller_states()
            forward = "dual_arm_forward_position_controller"
            trajectory = f"{side}_arm_joint_trajectory_position_controller"
            self._require_controllers(states, (forward, trajectory))
            activate = [trajectory] if states.get(trajectory) != "active" else []
            deactivate = [forward] if states.get(forward) == "active" else []
            self._switch_controllers_exact(activate, deactivate)
            active["restore"] = (deactivate, activate)
        except Exception:
            with self._arm_lock:
                if self._arm_active is active:
                    self._arm_active = None
            raise
        return active

    def release_arm(self, active: dict) -> None:
        """Restore the controllers claim_arm switched; a failure latches an arm fault."""
        try:
            restore = active.get("restore")
            if restore and (restore[0] or restore[1]):
                try:
                    self._switch_controllers_exact(*restore)
                except Exception as exc:
                    self._latch_arm_fault(f"{type(exc).__name__}: {exc}", *restore)
                    raise
        finally:
            with self._arm_lock:
                if self._arm_active is active:
                    self._arm_active = None

    def follow_arm_trajectory(self, active: dict, waypoints, times, cancel) -> dict:
        """Run one multi-point joint trajectory on a claimed arm and wait for it.

        Every waypoint is an explicit eight-joint target, so each must lie inside
        the vendor/live URDF overlap with no hold tolerance, and no segment may
        exceed arm_control.max_speed_deg_s.
        """
        from builtin_interfaces.msg import Duration
        from control_msgs.action import FollowJointTrajectory
        from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

        side = active["side"]
        names = LEFT_ARM_JOINTS if side == "left" else RIGHT_ARM_JOINTS
        with self._arm_lock:
            if self._arm_active is not active:
                raise RuntimeError("arm claim was released")
        if not waypoints or len(waypoints) != len(times):
            raise ValueError("trajectory needs one time per waypoint")
        self._ensure_motion_ready()
        limits = self.arm_limits(side)
        current = self.joint_positions()
        targets = [validate_joint_target(names, point, limits, current) for point in waypoints]
        cfg = self._cfg["plugins"]["arm_control"]
        max_speed = math.radians(float(cfg.get("max_speed_deg_s", ARM_MAX_SPEED_DEG_S)))
        previous_time = 0.0
        previous = [current[name] for name in names]
        for target, moment in zip(targets, times):
            moment = finite_number(moment, "time_from_start")
            if moment <= previous_time:
                raise ValueError("trajectory times must increase")
            fastest = max(abs(a - b) for a, b in zip(target, previous)) / (moment - previous_time)
            if fastest > max_speed * 1.01:
                raise ValueError(f"trajectory segment needs {math.degrees(fastest):.1f} deg/s, "
                                 f"above {math.degrees(max_speed):g} deg/s")
            previous_time, previous = moment, target
        if cancel.is_set() or active["stop"].is_set():
            raise RuntimeError("arm motion cancelled")
        self._check_body_still(active)
        client = self._arm_actions[side]
        if not client.wait_for_server(timeout_sec=3.0):
            raise RuntimeError(f"{side} FollowJointTrajectory action is unavailable")
        trajectory = JointTrajectory()
        trajectory.joint_names = list(names)
        for target, moment in zip(targets, times):
            point = JointTrajectoryPoint()
            point.positions = list(target)
            point.time_from_start = Duration(sec=int(moment), nanosec=int((moment % 1.0) * 1_000_000_000))
            trajectory.points.append(point)
        goal = FollowJointTrajectory.Goal()
        goal.trajectory = trajectory
        handle = self._wait_future(client.send_goal_async(goal), 5.0)
        if not handle.accepted:
            raise RuntimeError(f"{side} trajectory goal was rejected")
        with self._arm_lock:
            active["handles"][side] = handle
        result = handle.get_result_async()
        deadline = time.monotonic() + previous_time + 8.0
        cancelled = False
        moved = None
        try:
            while not result.done():
                if not cancelled:
                    try:
                        self._check_body_still(active)
                    except BodyMoved as exc:
                        moved = exc
                if not cancelled and (moved is not None or cancel.is_set() or active["stop"].is_set()):
                    handle.cancel_goal_async()
                    cancelled = True
                    deadline = min(deadline, time.monotonic() + 5.0)
                if time.monotonic() > deadline:
                    raise TimeoutError(f"{side} trajectory result did not arrive")
                time.sleep(0.02)
        finally:
            with self._arm_lock:
                active["handles"].pop(side, None)
        if moved is not None:
            raise moved
        wrapped = result.result()
        if cancelled or active["stop"].is_set():
            raise RuntimeError("arm motion cancelled")
        if wrapped.result.error_code != 0:
            raise RuntimeError(f"{side} trajectory failed: {wrapped.result.error_string}")
        return {"status": int(wrapped.status), "error_code": int(wrapped.result.error_code),
                "duration_s": previous_time}

    def camera_transform(self, parent_frame: str, frame_id: str, stamp_ns_value: int, wait_s: float = 0.0):
        """``parent_from_optical`` at one capture time, by the body_mount TF/CAD rule."""
        return self._camera.capture_transform(parent_frame, frame_id, stamp_ns_value, wait_s=wait_s)

    def camera_info(self, kind):
        card = "camera_color" if kind == "rgb" else "camera_depth"
        return self._camera.declaration(kind, self.topics[card])

    def camera_imu(self, action):
        if action == "start":
            try:
                return self._camera.arm_imu()
            except Exception as exc:
                return {"state": "unavailable", "reason": str(exc)[:200]}
        if action == "stop":
            return self._camera.stop("imu")
        return self._camera.info("imu")

    def camera(self, kind: str, args: dict) -> dict:
        action = args.get("action", "info")
        if action == "start":
            return self._camera.start(kind)
        if action == "stop":
            return self._camera.stop(kind)
        if action == "info":
            return self._camera.info(kind)
        raise ValueError(f"unsupported camera action: {action}")

    def vision_capture(self, args: dict) -> dict:
        return self._vision.dispatch(args)

