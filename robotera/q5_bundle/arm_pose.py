"""Single-arm Cartesian IK with direct Q5 joint commands."""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
from functools import lru_cache
from itertools import islice
import json
import math
import re
import threading
import time
from uuid import uuid4
import xml.etree.ElementTree as ET

import numpy as np

from body_command import get_router
from joint_limits import URDF_PATH
from q5_acp import notify

CARD = "arm_pose"
CHANNELS = ("left_pose", "right_pose", "head_pose")
ARM_CHANNELS = ("left_pose", "right_pose")
FRAME = "base_link"
DEPTH_TOPIC = "/camera/camera/aligned_depth_to_color/image_raw"
CAMERA_INFO_TOPIC = "/camera/camera/color/camera_info"
DEPTH_MAX_AGE_S = 0.5
CAMERA_SAMPLE_WAIT_S = 4.0
DEPTH_RECONNECT_AFTER_S = 5.0
CAMERA_TF_WAIT_S = 0.5
HEAD_CAMERA_MOUNT = "head_rs_link"
CAMERA_ROOT = "camera_link"
ACTION_TIMEOUT_S = 60.0
SETTLE_TIMEOUT_S = 3.0
ACP_RESERVE_S = 6.0
FEEDBACK_MAX_AGE_S = 0.5
CONTROL_STATE_MAX_AGE_S = 2.5
MAX_CARTESIAN_STEP_M = 0.008
MAX_CARTESIAN_SPEED_M_S = 0.08
MAX_JOINT_SPEED_RAD_S = 0.15
MAX_JOINT_TRACKING_GAP_RAD = 0.02
HOLD_REPETITIONS = 3
STOP_JOIN_TIMEOUT_S = 1.0
NON_TARGET_POSITION_LIMIT_M = 0.02
NON_TARGET_JOINT_LIMIT_RAD = 0.02
FIXED_BODY_JOINTS = ("ankle_joint", "knee_joint", "hip_joint", "waist_yaw_joint")
IK_PREFLIGHT_TIMEOUT_S = 10.0
IK_POSITION_TOLERANCE_M = 0.00002
PALM_IK_TOLERANCE_M = 0.00005  # 0.05 mm, numerical convergence only
# Distance from the wrist mounting-face center (*_arm_flange_link) to the vendor
# virtual point (*_hand_ee_link), measured along the flange +Z axis.
HAND_EE_OFFSET_M = 0.064
PALM_OFFSET_M = 0.060
IMAGE_FIELDS = ("image_x", "image_y")
VOP_MAX_AGE_S = 1.0
# Canvas injects connected topics on manual execution. Only start binds them.
ACTION_FIELDS = {"operation", "selector", "side", "target", "instance_id", *IMAGE_FIELDS,
                 "offset_m", "input_topic", "input_topics"}

IMAGE_RANK = {
    "leftmost": lambda xy: xy[0],
    "rightmost": lambda xy: -xy[0],
    "topmost": lambda xy: xy[1],
    "bottommost": lambda xy: -xy[1],
    "center": lambda xy: math.hypot(*xy),
}
SELECTORS = ("unique", *IMAGE_RANK, "nearest", "farthest")


def _select_best(positions, score):
    scores = [score(xy) for xy in positions]
    best = min(scores)
    if sum(math.isclose(value, best, abs_tol=1e-12) for value in scores) != 1:
        raise MotionError("TARGET_AMBIGUOUS", "Multiple objects tie for the selected position")
    return positions[scores.index(best)]


class InvalidPath(Exception):
    pass


@dataclass(frozen=True)
class Waypoint:
    position: tuple[float, float, float]
    orientation: tuple[float, float, float, float]
    joints: tuple[float, ...] = ()


@dataclass(frozen=True)
class ImageApproach:
    surface_x: float
    min_clearance_m: float

    def palm_clearance(self, palm):
        return self.surface_x - palm[0]


def _palm_position(pose):
    axis = _quaternion_matrix(_xyzw(pose))[:, 2]
    return tuple(map(float, np.asarray(_xyz(pose)) + PALM_OFFSET_M * axis))


def trajectory(start, target, speed, rate, max_step):
    """Yield quintic position setpoints, excluding the start and including the goal."""
    distance = math.dist(start, target)
    if not distance:
        return
    # Peak derivative of 6s^5 - 15s^4 + 10s^3 is 1.875. Bound the
    # peak speed as well as the distance between any two sampled points.
    steps = math.ceil(1.875 * distance / min(speed / rate, max_step))
    for index in range(1, steps):
        s = index / steps
        fraction = s**3 * (10.0 + s * (-15.0 + 6.0 * s))
        yield tuple(a + (b - a) * fraction for a, b in zip(start, target))
    yield target


def _xyz(pose):
    p = pose.pose.position
    return p.x, p.y, p.z


def _xyzw(pose):
    q = pose.pose.orientation
    return q.x, q.y, q.z, q.w


def _stamp(pose):
    stamp = pose.header.stamp
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def _valid(pose):
    q = pose.pose.orientation
    rotation = (q.x, q.y, q.z, q.w)
    return (pose.header.frame_id == FRAME and _stamp(pose) > 0
            and all(math.isfinite(x) for x in (*_xyz(pose), *rotation))
            and math.isclose(math.hypot(*rotation), 1.0, abs_tol=0.01))


class CameraError(Exception):
    def __init__(self, code, message):
        super().__init__(message)
        self.code = code


class MotionError(Exception):
    def __init__(self, code, message, *, details=None):
        super().__init__(message)
        self.code = code
        self.details = details


def _error(code, message):
    return {"state": "error", "error_code": code, "message": message}


def _hand_ee(pose):
    """Vendor virtual point: mounting face plus HAND_EE_OFFSET_M along flange +Z."""
    offset = _quaternion_matrix(_xyzw(pose)) @ np.array((0.0, 0.0, HAND_EE_OFFSET_M))
    return tuple(a + b for a, b in zip(_xyz(pose), offset))


def _transform_camera_point(transform, point):
    q, t = transform.rotation, transform.translation
    rotation = (q.x, q.y, q.z, q.w)
    translation = np.array((t.x, t.y, t.z))
    if not math.isclose(math.hypot(*rotation), 1.0, abs_tol=0.01) or not np.isfinite(translation).all():
        raise CameraError("CAMERA_TF_UNAVAILABLE", "Invalid camera transform")
    return _quaternion_matrix(rotation) @ point + translation


def _back_project_depth(depth, info, image_x, image_y):
    """Back-project a VOP color-image point into the color optical frame, in meters.

    VOP uses unitless coordinates in [-1, 1], centered on the image.
    Image X increases to the right and image Y increases downward.
    The optical frame starts at the camera's optical center, with X right,
    Y down and Z forward along the optical axis.
    """
    if (not depth.header.frame_id or depth.header.frame_id != info.header.frame_id
            or (depth.width, depth.height) != (info.width, info.height)):
        raise CameraError("CAMERA_CALIBRATION", "Aligned depth and camera intrinsics do not match")
    fx, fy, cx, cy = (info.k[index] for index in (0, 4, 2, 5))
    if not all(math.isfinite(value) for value in (fx, fy, cx, cy)) or min(fx, fy) <= 0:
        raise CameraError("CAMERA_CALIBRATION", "Invalid color camera intrinsics")
    if depth.encoding not in ("16UC1", "mono16") or (
            min(depth.width, depth.height) <= 0 or depth.step < depth.width * 2
            or len(depth.data) < depth.step * depth.height):
        raise CameraError("DEPTH_INVALID", "Expected a 16-bit aligned depth image in millimeters")
    u = min(round((image_x + 1) * depth.width / 2), depth.width - 1)
    v = min(round((image_y + 1) * depth.height / 2), depth.height - 1)
    offset = v * depth.step + u * 2
    z = int.from_bytes(depth.data[offset:offset + 2], "big" if depth.is_bigendian else "little") / 1000
    if z <= 0:
        raise CameraError("DEPTH_INVALID", "The selected image point has no depth measurement")
    x_distorted, y_distorted = (u - cx) / fx, (v - cy) / fy
    x, y = x_distorted, y_distorted
    if any(info.d):
        if (info.distortion_model != "plumb_bob" or len(info.d) != 5
                or not all(math.isfinite(value) for value in info.d)):
            raise CameraError("CAMERA_CALIBRATION", "Unsupported color camera distortion model")
        k1, k2, p1, p2, k3 = info.d
        for _ in range(12):
            r2 = x * x + y * y
            radial = 1 + r2 * (k1 + r2 * (k2 + r2 * k3))
            dx = 2 * p1 * x * y + p2 * (r2 + 2 * x * x)
            dy = p1 * (r2 + 2 * y * y) + 2 * p2 * x * y
            if math.hypot(x * radial + dx - x_distorted, y * radial + dy - y_distorted) < 1e-7:
                break
            if not math.isfinite(radial) or radial <= 0:
                raise CameraError("CAMERA_CALIBRATION", "Color camera undistortion failed")
            x, y = (x_distorted - dx) / radial, (y_distorted - dy) / radial
        else:
            raise CameraError("CAMERA_CALIBRATION", "Color camera undistortion did not converge")
    return np.array((x * z, y * z, z)), (u, v)


class DepthCamera:
    """Depth + intrinsics + TF for one camera; owned by one ROS node."""

    @classmethod
    def start(cls, depth_max_age_s, *, cancel_event):
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.node import Node

        node = Node("q5_arm_pose_camera")
        executor = None
        try:
            camera = cls(node, depth_max_age_s, cancel_event=cancel_event)
            executor = SingleThreadedExecutor(context=node.context)
            executor.add_node(node)
            camera._executor = executor
            camera._thread = threading.Thread(target=camera._spin, name="q5_arm_pose_camera", daemon=True)
            camera._thread.start()
            return camera
        except Exception:
            if executor is not None:
                executor.shutdown()
            node.destroy_node()
            raise

    def _spin(self):
        try:
            while not self._stopped.is_set() and self.node.context.ok():
                self._executor.spin_once(timeout_sec=0.02)
        except Exception as exc:
            if not self._stopped.is_set() and self.node.context.ok():
                self.node.get_logger().error(f"arm_pose camera executor stopped: {exc!r}")
        finally:
            self._stopped.set()
            self.wake()
            # Only the spin thread can know that the last callback has returned.
            try:
                self._executor.remove_node(self.node)
                self._executor.shutdown()
            finally:
                self.node.destroy_node()

    def running(self):
        return not self._stopped.is_set()

    def close(self):
        self._stopped.set()
        self._thread.join(timeout=STOP_JOIN_TIMEOUT_S)
        if self._thread.is_alive():
            print(f"[{CARD}] Camera shutdown timed out; cleanup pending on spin thread", flush=True)

    def __init__(self, node, depth_max_age_s=DEPTH_MAX_AGE_S, *, cancel_event=None):
        from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
        from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
        from sensor_msgs.msg import CameraInfo, Image
        from tf2_ros import Buffer, TransformListener

        self.node = node
        self._stopped = threading.Event()
        self._depth_max_age_s = depth_max_age_s
        self._cancel = cancel_event if cancel_event is not None else threading.Event()
        self._camera_data = threading.Condition()
        self._depth = None
        self._camera_info = None
        self._image_type = Image
        self._depth_frames = 0
        self._info_received_at = None
        # Keep both subscriptions in the same group across depth reconnects.
        self._camera_group = MutuallyExclusiveCallbackGroup()
        self._depth_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST,
            depth=1, durability=DurabilityPolicy.VOLATILE)
        self._depth_subscribed_at = time.monotonic()
        self._tf = Buffer()
        self._tf_listener = TransformListener(self._tf, node)
        self._depth_subscription = self._subscribe_depth()
        node.create_subscription(CameraInfo, CAMERA_INFO_TOPIC, self._on_camera_info,
                                 qos_profile_sensor_data, callback_group=self._camera_group)

    def _subscribe_depth(self):
        return self.node.create_subscription(self._image_type, DEPTH_TOPIC, self._on_depth,
                                             self._depth_qos, callback_group=self._camera_group)

    def _on_depth(self, depth):
        with self._camera_data:
            self._depth = depth, time.monotonic()
            self._depth_frames += 1
            self._camera_data.notify_all()

    def _on_camera_info(self, info):
        with self._camera_data:
            self._camera_info = info
            self._info_received_at = time.monotonic()
            self._camera_data.notify_all()

    def wake(self):
        with self._camera_data:
            self._camera_data.notify_all()

    def _depth_retry_at(self):
        last_frame = self._depth[1] if self._depth is not None else self._depth_subscribed_at
        return max(last_frame, self._depth_subscribed_at) + max(DEPTH_RECONNECT_AFTER_S, self._depth_max_age_s)

    def _recover_depth_subscription(self):
        # Called with the camera condition held so concurrent requests share one retry.
        now = time.monotonic()
        last_frame = self._depth[1] if self._depth is not None else self._depth_subscribed_at
        if now < self._depth_retry_at():
            return
        # Keep the last receive timestamp for diagnostics if the replacement also stalls.
        self._depth_subscribed_at = now
        try:
            replacement = self._subscribe_depth()
        except Exception as exc:
            self.node.get_logger().warning(f"Could not recreate aligned depth subscription: {exc}")
            return
        self.node.destroy_subscription(self._depth_subscription)
        self._depth_subscription = replacement
        self.node.get_logger().info(f"Recreated aligned depth subscription after {now - last_frame:.1f} s without depth")

    def locate(self, x, y, *, candidates=None, selector=None):
        """Return the surface point and color optical origin in base_link."""
        from rclpy.time import Time
        from tf2_ros import ExtrapolationException

        if any(type(value) not in (int, float) or not -1 <= value <= 1 for value in (x, y)):
            raise CameraError("BAD_ARGUMENT", "Provide image_x and image_y in [-1, 1]")
        depth_max_age_s = self._depth_max_age_s
        deadline = time.monotonic() + CAMERA_SAMPLE_WAIT_S
        previous_stamp_ns = None
        tf_error = None

        def camera_ready():
            return (self._depth is not None and self._camera_info is not None
                    and time.monotonic() - self._depth[1] <= depth_max_age_s
                    and (previous_stamp_ns is None
                         or Time.from_msg(self._depth[0].header.stamp).nanoseconds > previous_stamp_ns))

        while True:
            with self._camera_data:
                wake_at = deadline
                if not self._cancel.is_set() and tf_error is None and not camera_ready():
                    self._recover_depth_subscription()
                    # A stalled stream can cross the retry threshold during this request.
                    wake_at = min(deadline, self._depth_retry_at())
                ready = self._camera_data.wait_for(
                    lambda: self._cancel.is_set() or self._stopped.is_set() or camera_ready(),
                    timeout=max(0.0, wake_at - time.monotonic()))
                if self._cancel.is_set():
                    raise CameraError("CANCELLED", "Move cancelled while waiting for camera data")
                if self._stopped.is_set():
                    raise CameraError("DEPTH_UNAVAILABLE", "Camera executor stopped")
                if not ready and wake_at <= time.monotonic() < deadline:
                    continue
                sample, info = self._depth, self._camera_info
                frames, info_at = self._depth_frames, self._info_received_at
            if not ready:
                if tf_error is not None:
                    raise tf_error
                depth_age = "no depth received" if sample is None else f"{time.monotonic() - sample[1]:.3f} s"
                info_age = "never" if info_at is None else f"{time.monotonic() - info_at:.3f} s"
                self.node.get_logger().warning(
                    f"Could not get camera data: depth age={depth_age}, "
                    f"camera_info_received={info is not None}, max_depth_age={depth_max_age_s:g} s, "
                    f"depth_frames={frames}, camera_info_age={info_age}"
                )
                raise CameraError("DEPTH_UNAVAILABLE", "No recent aligned depth and color camera calibration")
            depth = sample[0]
            stamp = Time.from_msg(depth.header.stamp)
            if not stamp.nanoseconds:
                raise CameraError("DEPTH_INVALID", "The depth image has no capture timestamp")
            try:
                if candidates:
                    # Compare optical Z from one aligned frame. Missing depth on
                    # any candidate makes the ordering unknown. Re-rank on TF retry.
                    def score(xy):
                        z = float(_back_project_depth(depth, info, *xy)[0][2])
                        return z if selector == "nearest" else -z

                    x, y = _select_best(candidates, score)
                result = self._locate_frame(depth, info, x, y, stamp)
                if candidates:
                    result["position"] = (x, y)
                return result
            except CameraError as exc:
                if not isinstance(exc.__cause__, ExtrapolationException) or time.monotonic() >= deadline:
                    raise
                # The TF buffer may have started after this depth frame was captured.
                previous_stamp_ns = stamp.nanoseconds
                tf_error = exc

    def _locate_frame(self, depth, info, x, y, stamp):
        from rclpy.duration import Duration
        from tf2_ros import ExtrapolationException, LookupException, TransformException

        point, pixel = _back_project_depth(depth, info, x, y)
        if not np.isfinite(point).all():
            raise CameraError("CAMERA_CALIBRATION", "Back-projected camera point is not finite")
        optical_frame = depth.header.frame_id

        def lookup(target, source):
            try:
                return self._tf.lookup_transform(target, source, stamp).transform
            except (LookupException, ExtrapolationException):
                # ROS callbacks keep receiving TF on the executor while the MCP request waits.
                return self._tf.lookup_transform(
                    target, source, stamp, timeout=Duration(seconds=CAMERA_TF_WAIT_S)).transform

        target, source = CAMERA_ROOT, optical_frame
        try:
            camera_from_optical = lookup(target, source)
            camera_point = _transform_camera_point(camera_from_optical, point)
            camera_origin = _transform_camera_point(camera_from_optical, np.zeros(3))
            # Robotera confirmed camera_link and head_rs_link share origin and axes.
            target, source = FRAME, HEAD_CAMERA_MOUNT
            base_from_mount = lookup(target, source)
            position = _transform_camera_point(base_from_mount, camera_point)
            origin = _transform_camera_point(base_from_mount, camera_origin)
        except TransformException as exc:
            self.node.get_logger().warning(
                f"TF {target} <- {source} at depth stamp {stamp.nanoseconds} ns: {type(exc).__name__}: {exc}",
            )
            raise CameraError("CAMERA_TF_UNAVAILABLE", "Camera-to-base_link transform unavailable") from exc
        if not (np.isfinite(position).all() and np.isfinite(origin).all()):
            raise CameraError("CAMERA_TF_UNAVAILABLE", "Transformed camera coordinates are not finite")
        return {"state": "located", "frame_id": FRAME, "point": dict(zip("xyz", map(float, position))),
                "camera_origin": dict(zip("xyz", map(float, origin))),
                "depth_m": float(point[2]), "pixel": dict(zip(("u", "v"), pixel)),
                "depth_stamp_ns": stamp.nanoseconds, "transform_source": "vendor_confirmed_coincident_mount"}


class _RosTransport:
    def __init__(self, executor, feedback):
        from lifecycle_msgs.srv import GetState
        from rclpy.node import Node
        from rclpy.qos import qos_profile_sensor_data
        from xbot_common_interfaces.msg import ServoPose
        from xbot_common_interfaces.srv import StringMessage

        self.node = Node("q5_arm_pose")
        self.service_type = StringMessage
        self.subscription = self.node.create_subscription(
            ServoPose, "/get_pose", feedback, qos_profile_sensor_data)
        self.service = self.node.create_client(StringMessage, "/teleoperation/service")
        self.lifecycle_service = self.node.create_client(GetState, "/motion_manager/get_state")
        self.lifecycle_request = GetState.Request
        self._prepare_clients = {}
        executor.add_node(self.node)

    def prepare_step(self, service_name, deadline, check_state):
        from std_srvs.srv import Trigger
        from xbot_common_interfaces.srv import DynamicLaunch

        launch = service_name == "/dynamic_launch"
        kind = DynamicLaunch if launch else Trigger
        if service_name not in self._prepare_clients:
            self._prepare_clients[service_name] = self.node.create_client(kind, service_name)
        client = self._prepare_clients[service_name]
        if not client.wait_for_service(timeout_sec=min(5, max(0, deadline - time.monotonic()))):
            raise MotionError("PREPARE_UNAVAILABLE", f"{service_name} unavailable")
        check_state()
        request = kind.Request()
        if launch:
            request.app_name, request.sync_control, request.launch_mode = "", False, "pos"
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            raise MotionError("PREPARE_TIMEOUT", "Preparation deadline exceeded")
        # stop can prevent subsequent calls, but cannot recall an in-flight
        # vendor service. Wait for its response or the preparation deadline.
        response = self._service_result(client, request, remaining, "PREPARE_TIMEOUT",
                                        f"{service_name} timed out; check robot state")
        if not response.success:
            raise MotionError("PREPARE_FAILED", f"{service_name}: {response.message}")

    def query_mpc(self):
        """Read the controller interlock for direct joint commands."""
        if not self.service.wait_for_service(timeout_sec=1.0):
            raise MotionError("MPC_UNAVAILABLE", "MPC service is unavailable")
        request = self.service_type.Request()
        request.data = json.dumps({"type": "mpc", "message": json.dumps({"command": "query"})})
        return self._service_result(self.service, request, 2.0, "MPC_REQUEST_TIMEOUT", "MPC status query timed out")

    def query_motion_manager(self):
        if not self.lifecycle_service.service_is_ready():
            raise MotionError("LIFECYCLE_NOT_ACTIVE", "Q5 motion_manager state service is unavailable")
        response = self._service_result(self.lifecycle_service, self.lifecycle_request(), 0.5,
                                        "LIFECYCLE_NOT_ACTIVE", "Q5 motion_manager state query timed out")
        return response.current_state.label

    @staticmethod
    def _service_result(service, request, timeout, code, message):
        future = service.call_async(request)
        # The bundle's executor handles the response. Never spin its node here.
        finished = threading.Event()
        future.add_done_callback(lambda _: finished.set())
        if not finished.wait(timeout):
            future.cancel()
            raise MotionError(code, message)
        try:
            return future.result()
        except Exception as exc:
            raise MotionError(code, message) from exc


def _valid_image_position(position):
    return (isinstance(position, (list, tuple)) and len(position) == 2
            and all(type(v) in (int, float) and -1 <= v <= 1 for v in position))


def _check_vop_age(received, stamp):
    now = time.time()
    if (type(stamp) not in (int, float) or not now - VOP_MAX_AGE_S <= stamp <= now
            or not 0 <= time.monotonic() - received <= VOP_MAX_AGE_S):
        raise MotionError("VOP_STALE", "VOP result is expired or has an invalid publication timestamp")


class Plugin:
    def __init__(self, config, namespace, executor, client):
        del namespace
        self._executor = executor
        self._client = client
        self._vop_bridge = getattr(client, "arm_pose_bridge", None)
        self._vop_topic = None
        self._router = get_router(client, executor)
        self._hardware_enable = config.get("hardware_enable") is True
        self._transport = None
        self._camera = None
        self._close_camera_on_idle = False
        self._state_lock = threading.Lock()
        self._active = None
        self._preparing = False
        self._cancel = threading.Event()
        self._latest = None
        self._moving_joints = ()
        self._last_positions = None
        self._worker = None
        self._rate = 10.0
        self._tolerance = 0.01
        self._speed = float(config.get("max_cartesian_speed_m_s", MAX_CARTESIAN_SPEED_M_S))
        self._max_step = float(config.get("max_cartesian_step_m", MAX_CARTESIAN_STEP_M))
        self._joint_speed = float(config.get("max_joint_speed_rad_s", MAX_JOINT_SPEED_RAD_S))
        self._tracking_timeout = float(config.get("tracking_timeout_s", 1.0))
        self._depth_max_age = float(config.get("depth_max_age_s", DEPTH_MAX_AGE_S))
        self._palm_clearance_m = float(config.get("image_palm_clearance_m", 0.03))
        for name, value in (
            ("max_cartesian_speed_m_s", self._speed),
            ("max_cartesian_step_m", self._max_step),
            ("max_joint_speed_rad_s", self._joint_speed),
            ("tracking_timeout_s", self._tracking_timeout),
            ("depth_max_age_s", self._depth_max_age),
            ("image_palm_clearance_m", self._palm_clearance_m),
        ):
            if not math.isfinite(value) or value <= 0:
                raise ValueError(f"arm_pose {name} must be finite and positive")
        self._max_step = min(self._max_step, MAX_CARTESIAN_STEP_M)
        self._speed = min(self._speed, MAX_CARTESIAN_SPEED_M_S)
        self._joint_speed = min(self._joint_speed, MAX_JOINT_SPEED_RAD_S)

    def get_tool(self):
        return {
            "name": CARD, "type": "actuator", "multiInstance": False,
            "topic_in": [{"format": "data/json", "desc": "Optional VOP objects from the Q5 RGB camera"}],
            "description": (
                "Move a Q5 palm center to an image coordinate or a named VOP object in a stationary scene, "
                "allowing the wrist orientation to adapt along the path. "
                "In Motus, motion reserves both arms, the waist and the legs. "
                "Head motions can run at the same time."
            ),
            "inputSchema": {
                "type": "object", "properties": {
                    "action": {"type": "string",
                               "enum": ["control", "move_to_object", "move_to_image", "start", "stop", "info"]},
                    "operation": {"type": "string", "enum": ["pose", "prepare"], "default": "pose",
                                  "description": "Read both wrist positions or prepare position control."},
                    "side": {"type": "string", "enum": ["left", "right"]},
                    "image_x": {"type": "number", "minimum": -1, "maximum": 1,
                                "description": "Normalized Q5 color-image coordinate, positive to the right."},
                    "image_y": {"type": "number", "minimum": -1, "maximum": 1,
                                "description": "Normalized Q5 color-image coordinate, positive downward."},
                    "offset_m": {"type": "number", "exclusiveMinimum": 0,
                                 "default": self._palm_clearance_m + self._tolerance,
                                 "description": "Palm standoff in meters along negative base_link X. Surface Y and Z are unchanged. This is not a collision clearance."},
                    "target": {"type": "string", "minLength": 1, "description": "VOP object name."},
                    "selector": {"type": "string", "enum": list(SELECTORS), "default": "unique",
                                 "description": "Image directions and center use normalized coordinates. Nearest/farthest use optical depth."},
                    "input_topic": {"type": "string"},
                    "input_topics": {"type": "array", "items": {"type": "string"}},
                    "instance_id": {"type": "string"},
                },
                "required": ["action"],
                "additionalProperties": False,
                "allOf": [{
                    "if": {"properties": {"action": {"const": "move_to_image"}}},
                    "then": {"required": ["side", *IMAGE_FIELDS]},
                }, {
                    "if": {"properties": {"action": {"const": "move_to_object"}}},
                    "then": {"required": ["side", "target"]},
                }],
                "x-is-dangerous": True,
                "x-action-params": {
                    "start": {"params": []},
                    "move_to_object": {"params": ["side", "target", "selector", "offset_m"],
                                       "description": "Move once to a selected named object from the connected VOP."},
                    "move_to_image": {"params": ["side", *IMAGE_FIELDS, "offset_m"],
                                      "description": "Move the palm center to (surface_x - offset_m, surface_y, surface_z) in base_link for a stationary scene."},
                    "control": {"params": ["operation"],
                                "description": "pose reads both wrists. prepare requests position control without preset trajectories."},
                    "stop": {"params": []}, "info": {"params": []},
                },
                "x-completion": {"actions": ["control", "move_to_object", "move_to_image"], "timeout": ACTION_TIMEOUT_S},
                "x-resource": ["arm_l", "arm_r", "waist", "leg"],
            },
        }

    def _bind_vop(self, topic):
        if topic == self._vop_topic:
            return True
        self._vop_topic = None
        if self._vop_bridge is None or not self._vop_bridge.configure_vop(topic):
            return topic is None
        self._vop_topic = topic
        return True

    def _reject_vop_input(self, message):
        # A rejected canvas edit must not leave the previous camera selectable.
        with self._state_lock:
            self._bind_vop(None)
        return _error("BAD_ARGUMENT", message)

    def start(self, topic=None):
        with self._state_lock:
            if self._active and topic != self._vop_topic:
                return _error("BUSY", "Cannot change VOP input during arm motion")
            if not self._bind_vop(topic):
                return _error("VOP_UNAVAILABLE", "Could not subscribe to the canvas VOP input")
            if self._transport is None and self._executor is not None:
                try:
                    self._transport = _RosTransport(self._executor, self._on_feedback)
                except ImportError:
                    pass
            node = getattr(self._transport, "node", None)
            if node is not None and not self._active:
                try:
                    self._ensure_camera()
                except Exception as exc:
                    node.get_logger().warning(f"Could not initialize arm_pose camera: {exc}")
            return {"state": "ready" if self._transport is not None else "unavailable"}

    def _ensure_camera(self):
        # Caller holds _state_lock. Warm up TF before the first image request.
        if self._camera is not None and not self._camera.running():
            self._close_camera()
        if self._camera is None:
            self._camera = DepthCamera.start(self._depth_max_age, cancel_event=self._cancel)
        return self._camera

    def stop(self):
        result = self._cancel_motion()
        with self._state_lock:
            if self._active:
                # The move may still be inside a TF lookup after the bounded join.
                self._close_camera_on_idle = True
            else:
                self._close_camera()
        return result

    def _close_camera(self):
        self._close_camera_on_idle = False
        if self._camera is not None:
            self._camera.close()
            self._camera = None

    def _cancel_motion(self):
        with self._state_lock:
            self._cancel.set()
            self._bind_vop(None)
            worker = self._worker
            camera = self._camera
        if camera is not None:
            camera.wake()
        # The worker publishes a current-position hold before it releases the
        # body-command lease, so wait for it instead of reporting idle while the
        # controller may still travel to the last setpoint.
        if worker is not None and worker is not threading.current_thread():
            worker.join(timeout=STOP_JOIN_TIMEOUT_S)
        with self._state_lock:
            if self._active:
                return {"state": self._info()["state"], "action_id": self._active}
            return {"state": "idle"}

    def _info(self):
        state = "idle"
        if self._active:
            state = "preparing" if self._preparing else "moving"
            if self._cancel.is_set():
                state = "stopping"
        return {"state": state,
                "topic_in": ([{"format": "data/json", "topic": self._vop_topic}] if self._vop_topic else []),
                "hardware_enable": self._hardware_enable, "ros_available": self._transport is not None,
                "action_id": self._active}

    def _poses(self):
        # Read-only: report the cached /get_pose wrist positions without ROS calls.
        with self._state_lock:
            latest = self._latest
        if latest is None:
            return _error("POSE_UNAVAILABLE", "Start the card before reading the wrist positions")
        age_s = time.monotonic() - latest[1]
        if age_s > FEEDBACK_MAX_AGE_S:
            return {**_error("POSE_UNAVAILABLE", "Wrist pose feedback went stale"),
                    "feedback_age_s": round(age_s, 4)}

        def point(values):
            return dict(zip("xyz", map(float, values)))

        left, right = latest[0].left_pose, latest[0].right_pose
        return {"state": "ok", "frame_id": FRAME,
                "left": point(_xyz(left)),
                "right": point(_xyz(right)),
                "points": {"hand_ee": {"left": point(_hand_ee(left)),
                                       "right": point(_hand_ee(right))}},
                "feedback_age_s": round(age_s, 4)}

    @staticmethod
    def _canvas_topic(args):
        topics = args.get("input_topics", [])
        if not isinstance(topics, list):
            raise ValueError("input_topics must be an array")
        single = args.get("input_topic")
        if single is not None and single != "":
            topics = [single, *topics]
        if any(not isinstance(t, str) or not re.fullmatch(r"(/[A-Za-z_][A-Za-z_0-9]*)+", t)
               for t in topics) or len(set(topics)) > 1:
            raise ValueError("Connect a single absolute VOP objects topic")
        return topics[0] if topics else None

    def dispatch(self, action, args):
        topic = None
        if action in ("start", "move_to_object"):
            try:
                topic = self._canvas_topic(args)
            except ValueError as exc:
                if action == "start":
                    return self._reject_vop_input(str(exc))
                return _error("BAD_ARGUMENT", str(exc))
            if action == "start":
                return self.start(topic)
        if action == "stop":
            # Canvas cancellation keeps depth and TF warm until bundle shutdown.
            return self._cancel_motion()
        if action == "info":
            with self._state_lock:
                return self._info()
        if action in ("control", "pose"):
            # Older saved canvases can still query pose. Never let a hidden
            # operation parameter turn that read-only request into preparation.
            if set(args) - ACTION_FIELDS:
                return _error("BAD_ARGUMENT", "Unexpected control argument")
            operation = "pose" if action == "pose" else args.get("operation", "pose")
            if operation == "pose":
                return self._poses()
            if operation == "prepare":
                return self._launch(self._prepare)
            return _error("BAD_ARGUMENT", "Expected pose or prepare")
        if action not in ("move_to_object", "move_to_image"):
            return _error("BAD_ARGUMENT", "Expected control, move_to_object, move_to_image, start, stop or info")
        selector = args.get("selector", "unique") if action == "move_to_object" else "unique"
        if selector not in SELECTORS:
            return _error("BAD_ARGUMENT", "Unknown object selector")
        side = args.get("side")
        if side not in ("left", "right"):
            return _error("BAD_ARGUMENT", "Provide side (left or right)")
        if set(args) - ACTION_FIELDS:
            return _error("BAD_ARGUMENT", "Unexpected arm motion argument")
        if action == "move_to_image":
            target = tuple(args.get(field) for field in IMAGE_FIELDS)
            if not _valid_image_position(target):
                return _error("BAD_ARGUMENT", "Provide image_x and image_y in [-1, 1]")
        else:
            target = args.get("target")
            if not isinstance(target, str) or not target.strip():
                return _error("BAD_ARGUMENT", "Provide a non-empty VOP target name")
            target = target.strip()
        offset = args.get("offset_m", self._palm_clearance_m + self._tolerance)
        try:
            if type(offset) not in (int, float):
                raise ValueError
            image_offset_m = float(offset)
            if not math.isfinite(image_offset_m) or image_offset_m <= 0:
                raise ValueError
        except (ValueError, OverflowError):
            return _error("BAD_ARGUMENT", "Provide a finite positive offset_m in meters")
        return self._launch(self._move, f"{side}_pose", target,
                            topic=topic,
                            image_offset_m=image_offset_m, selector=selector)

    def _launch(self, task, *args, topic=None, **kwargs):
        preparing = task == self._prepare
        with self._state_lock:
            if self._active:
                return _error("BUSY", "Another arm_pose operation is in progress")
            if topic and self._vop_topic and topic != self._vop_topic:
                return _error("VOP_TOPIC_MISMATCH", "Canvas input changed. Restart arm_pose to bind the new topic")
            if not self._hardware_enable:
                return _error("ARM_POSE_DISABLED", "arm_pose hardware_enable is disabled")
            if self._transport is None:
                return _error("ROS_UNAVAILABLE", "Q5 ROS interfaces unavailable")
            action_id = f"{CARD}_{uuid4().hex}"
            self._active = action_id
            self._cancel.clear()
            self._preparing = preparing
            worker = threading.Thread(target=task, args=(action_id, *args), kwargs=kwargs,
                                      name="q5_arm_pose_prepare" if preparing else "q5_arm_pose_move", daemon=True)
            try:
                worker.start()
            except RuntimeError:
                self._active = None
                self._preparing = False
                return _error("INTERNAL_ERROR", "Could not start arm_pose worker")
            self._worker = worker
        return {"state": "preparing" if preparing else "moving", "action_id": action_id}

    def _on_feedback(self, message):
        poses = [getattr(message, name) for name in CHANNELS]
        if not all(_valid(pose) for pose in poses):
            return
        stamps = tuple(_stamp(pose) for pose in poses)
        with self._state_lock:
            if self._latest and any(new <= old for new, old in zip(stamps, self._latest[2])):
                return
            self._latest = (message, time.monotonic(), stamps)

    def _fsm_state(self):
        if self._cancel.is_set():
            raise MotionError("CANCELLED", "Operation cancelled")
        fsm = self._client.sensor_snapshot("robot_status")
        age_ms = fsm.get("age_ms")
        if not (fsm.get("available") and fsm.get("fresh") and age_ms is not None
                and 0 <= age_ms <= CONTROL_STATE_MAX_AGE_S * 1000):
            raise MotionError("NOT_READY", "Fresh Q5 FSM feedback required")
        return fsm.get("state")

    def _guard(self):
        if self._fsm_state() != 4:
            raise MotionError("NOT_READY", "Q5 FSM must report fresh ACTIVE")

    def _wait_transition(self, previous, expected, deadline):
        while True:
            state = self._fsm_state()
            if state == expected:
                return
            if state != previous:
                raise MotionError("NOT_READY", f"Unexpected Q5 FSM state {state}")
            if time.monotonic() >= deadline:
                raise MotionError("PREPARE_TIMEOUT", f"Q5 did not reach state {expected}")
            self._cancel.wait(0.1)

    def _prepare_step(self, service, expected, deadline):
        def check_state():
            if self._fsm_state() != expected:
                raise MotionError("NOT_READY", f"Q5 state changed before {service}")

        check_state()
        self._transport.prepare_step(service, deadline, check_state)

    def _require_prepare_feedback(self, names):
        self._joint_feedback(names)
        if self._feedback() is None:
            raise MotionError("NOT_READY", "Fresh wrist poses required")

    def _prepare(self, action_id):
        # No SimpleActions, joint commands or shared arm_control preparation flag.
        deadline = time.monotonic() + ACTION_TIMEOUT_S - ACP_RESERVE_S
        acquired = False
        status = "error"
        try:
            acquired = self._router.acquire(CARD)
            if not acquired:
                raise MotionError("COMMAND_IN_PROGRESS", "Another Q5 body card owns control")
            state = self._fsm_state()
            if state not in (2, 3, 4):
                raise MotionError("NOT_READY", "Preparation requires IDLE, READY or ACTIVE")
            self._require_exclusive_publisher()
            if state == 2:
                self._prepare_step("/dynamic_launch", 2, deadline)
                self._prepare_step("/ready_service", 2, deadline)
                self._wait_transition(2, 3, deadline)
            if state != 4:
                self._prepare_step("/activate_service", 3, deadline)
                self._wait_transition(3, 4, deadline)
            names = FIXED_BODY_JOINTS + _arm_joint_names("left") + _arm_joint_names("right")
            feedback_deadline = min(deadline, time.monotonic() + 5)
            while True:
                self._guard()
                try:
                    self._require_active_motion_manager()
                    self._require_prepare_feedback(names)
                    break
                except MotionError as exc:
                    if exc.code not in ("NOT_READY", "LIFECYCLE_NOT_ACTIVE") or time.monotonic() >= feedback_deadline:
                        raise
                    self._cancel.wait(0.1)
            self._require_mpc_idle()
            self._guard()
            if time.monotonic() >= deadline:
                raise MotionError("PREPARE_TIMEOUT", "Preparation deadline exceeded")
            # The MPC query can outlast the feedback freshness window.
            self._require_prepare_feedback(names)
            status = "completed"
            result = {"state": "ready", "fsm": "ACTIVE", "already_active": state == 4}
        except MotionError as exc:
            status = "cancelled" if exc.code == "CANCELLED" else "error"
            result = _error(exc.code, str(exc))
            if status == "cancelled":
                result["state"] = "cancelled"
        except Exception as exc:
            result = _error("INTERNAL_ERROR", str(exc))
        finally:
            self._finish_worker(acquired)
        notify(action_id, status, result, CARD)

    def _finish_worker(self, acquired):
        with self._state_lock:
            if acquired:
                self._router.release(CARD)
            self._active = None
            self._preparing = False
            if self._worker is threading.current_thread():
                self._worker = None
            if self._close_camera_on_idle:
                self._close_camera()

    def _require_active_motion_manager(self):
        if self._transport.query_motion_manager() != "active":
            raise MotionError("LIFECYCLE_NOT_ACTIVE", "Q5 motion_manager must report active")

    def _feedback(self):
        with self._state_lock:
            latest = self._latest
        if not latest or time.monotonic() - latest[1] > FEEDBACK_MAX_AGE_S:
            return None
        return latest

    def _require_mpc_idle(self):
        response = self._transport.query_mpc()
        try:
            status = json.loads(response.message)["status"]
        except (ValueError, TypeError, KeyError):
            status = None
        if not response.result or type(status) is not int or status not in (0, 1):
            raise MotionError("MPC_UNAVAILABLE", "MPC query did not return status 0 or 1")
        if status != 0:
            raise MotionError("MPC_ACTIVE", "Stop the Q5 MPC before issuing direct arm commands")

    def _require_exclusive_publisher(self):
        """Reject a second Q5 driver, but tolerate the vendor's idle endpoints.

        The Q5 stack keeps mpc_policy_node registered as a publisher on the body
        command topic even with MPC stopped, and it sends nothing in that state
        (verified on the robot: silence for 10 s). MPC activity is gated on every
        frame by _require_mpc_idle, so any remaining publisher is reported for
        diagnostics instead of blocking motion.
        """
        status = self._router.status()
        if not (status["ros_publisher_available"] and status["endpoint_query_available"]):
            raise MotionError("ROS_UNAVAILABLE", "Cannot verify the Q5 body command publisher")
        if status["same_name_publisher_count"] > 1:
            raise MotionError("COMMAND_IN_PROGRESS", "Another Q5 body command publisher is present")
        if status["same_name_publisher_count"] != 1:
            raise MotionError("ROS_UNAVAILABLE", "Q5 body command publisher is missing from the ROS graph")
        return tuple(status["other_publishers"])

    def _joint_feedback(self, names=()):
        snapshot = self._client.snapshot()
        age_ms = snapshot.get("age_ms")
        joints = snapshot.get("joints", {})
        if (not snapshot.get("fresh") or age_ms is None or not 0 <= age_ms <= FEEDBACK_MAX_AGE_S * 1000
                or any(name not in joints or not math.isfinite(joints[name]) for name in names)):
            raise MotionError("NOT_READY", "Fresh, complete Q5 joint feedback is required")
        return joints

    def _hold(self, names, positions=None):
        """Command a final position for the moved joints so a cancel or fault does
        not leave the controller travelling to the last published setpoint."""
        if positions is None:
            snapshot = self._client.snapshot()
            joints = snapshot.get("joints", {})
            if not snapshot.get("fresh") or any(name not in joints for name in names):
                return False
            positions = {name: float(joints[name]) for name in names}
        published = False
        for index in range(HOLD_REPETITIONS):
            with self._state_lock:
                published = self._router.publish(positions) or published
            if index + 1 < HOLD_REPETITIONS:
                time.sleep(1.0 / self._rate)
        return published

    def _check_reach(self, chain, target):
        try:
            shoulder, radius = chain.shoulder_and_radius()
        except (KeyError, TypeError, ValueError) as exc:
            raise MotionError("NOT_READY", "Unable to determine the current shoulder position") from exc
        # Allow for model error and reject only points beyond the generous bound.
        distance = math.dist(shoulder, target)
        if distance > radius + 0.01:
            raise MotionError("UNREACHABLE",
                              f"Target is {distance:.3f} m from the shoulder; limit is {radius + 0.01:.3f} m")

    def _already_at_target(self, reached, target, tolerance):
        residual = math.dist(reached, target)
        if residual <= tolerance:
            return {"state": "already_at_target", "target": target, "reached": reached,
                    "residual_m": residual, "frame_id": FRAME}
        return None

    def _image_location(self, coordinates, **selection):
        with self._state_lock:
            if self._cancel.is_set():
                raise MotionError("CANCELLED", "Move cancelled before camera localization")
            try:
                camera = self._ensure_camera()
            except Exception as exc:
                raise MotionError("DEPTH_UNAVAILABLE", f"Could not start camera: {exc}") from exc
        try:
            return camera.locate(*coordinates, **selection)
        except CameraError as exc:
            raise MotionError(exc.code, str(exc)) from exc

    def _object_positions(self, name, selector):
        if not self._vop_topic:
            raise MotionError("VOP_NOT_CONNECTED", "Connect VOP objects to arm_pose")
        frame = self._vop_bridge.latest_vop()
        if frame is None:
            raise MotionError("VOP_UNAVAILABLE", "No VOP frame received")
        received, raw = frame
        try:
            payload = json.loads(raw)
            objects = payload.get("objects") if isinstance(payload, dict) else None
            if not isinstance(objects, list) or not all(
                    isinstance(obj, dict) and isinstance(obj.get("name"), str) for obj in objects):
                raise ValueError
        except (ValueError, RecursionError) as exc:
            raise MotionError("VOP_UNAVAILABLE", "Malformed VOP frame") from exc
        stamp = payload.get("timestamp")
        _check_vop_age(received, stamp)
        matches = [obj for obj in objects if obj["name"].strip().casefold() == name.casefold()]
        if not matches:
            raise MotionError("TARGET_NOT_FOUND", f"No VOP object named {name}")
        if selector == "unique" and len(matches) != 1:
            raise MotionError("TARGET_AMBIGUOUS", f"Multiple VOP objects named {name}")
        if not all(_valid_image_position(obj.get("position")) for obj in matches):
            raise MotionError("INVALID_TARGET_POSITION", "Expected a normalized VOP position")
        positions = [tuple(obj["position"]) for obj in matches]
        if selector in IMAGE_RANK:
            positions = [_select_best(positions, IMAGE_RANK[selector])]
        return positions, (received, stamp)

    def _move(self, action_id, channel, target, *, image_offset_m, selector="unique"):
        started = time.monotonic()
        action_deadline = started + ACTION_TIMEOUT_S
        acquired = False
        status = "error"
        vision = {}
        observation = None
        try:
            self._guard()
            self._require_active_motion_manager()
            acquired = self._router.acquire(CARD)
            if not acquired:
                raise MotionError("COMMAND_IN_PROGRESS", "Another Q5 body card owns arm control")
            if isinstance(target, str):
                vision.update(object_name=target, selector=selector)
                positions, observation = self._object_positions(target, selector)
                selection = {"candidates": positions, "selector": selector} if len(positions) > 1 else {}
                location = self._image_location(positions[0], **selection)
            else:
                location = self._image_location(target)
            self._guard()
            if observation:
                _check_vop_age(*observation)
                vision.update(position=location["position"] if selection else positions[0],
                              vop_timestamp=observation[1])
            vision.update(frame_id=FRAME, surface_point=location["point"], offset_m=image_offset_m,
                          camera_origin=location["camera_origin"], pixel=location["pixel"],
                          depth_m=location["depth_m"], depth_stamp_ns=location["depth_stamp_ns"],
                          transform_source=location["transform_source"])
            feedback = self._feedback()
            if feedback is None:
                raise MotionError("NOT_READY", "No fresh valid base_link /get_pose feedback")
            pose = getattr(feedback[0], channel)
            tolerance = min(self._tolerance, image_offset_m / 2)
            surface = location["point"]
            if surface["x"] <= image_offset_m:
                raise MotionError("IMAGE_STANDOFF_UNAVAILABLE", "Palm target must remain in front of base_link")
            approach = ImageApproach(surface["x"], image_offset_m - tolerance)
            start = _palm_position(pose)
            target = (surface["x"] - image_offset_m, surface["y"], surface["z"])
            vision["palm_target"] = target
            vision["offset_axis"] = "-base_link.x"
            result = self._already_at_target(start, target, tolerance)
            if result is not None:
                clearance = approach.palm_clearance(start)
                if clearance < approach.min_clearance_m:
                    result = None
                else:
                    result["palm_clearance_estimate_m"] = clearance
                    result["wrist_target"] = result["wrist_reached"] = _xyz(pose)
            if result is None:
                self._require_mpc_idle()
                result = self._follow(channel, target, feedback[0], action_deadline - ACP_RESERVE_S,
                                      tolerance, self._speed, approach=approach)
            result["palm_reached"] = result["reached"]
            status = "completed"
        except MotionError as exc:
            result = _error(exc.code, str(exc))
            if exc.details is not None:
                result["details"] = exc.details
                print(f"[{CARD}] action_id={action_id} {exc.code} {json.dumps(result['details'])}", flush=True)
            if exc.code == "CANCELLED":
                status = "cancelled"
                result["state"] = "cancelled"
        except Exception as exc:
            result = _error("INTERNAL_ERROR", str(exc))
        finally:
            with self._state_lock:
                names = self._moving_joints
                exact = self._last_positions if status == "completed" else None
                self._moving_joints = ()
                self._last_positions = None
            if acquired and names:
                # Re-command the moved joints so cancel/error/success never leaves
                # the Q5 controller travelling to the last published setpoint. A
                # completed move holds the planned target instead of the lagging
                # measurement, matching the other Q5 body cards.
                try:
                    held = self._hold(names, exact)
                    hold_error = "No hold command was published"
                except Exception as exc:
                    held = False
                    hold_error = str(exc)
                if not held:
                    print(f"[{CARD}] action_id={action_id} HOLD_FAILED: {hold_error}", flush=True)
                    if status == "completed":
                        status = "error"
                        result.update(_error("HOLD_FAILED", hold_error))
                    else:
                        result["hold_error"] = hold_error
            self._finish_worker(acquired)
        if status == "completed":
            summary = {"side": channel.removesuffix("_pose"), "depth_m": vision["depth_m"],
                       "palm_target": [round(v, 5) for v in vision["palm_target"]],
                       "residual_m": round(result["residual_m"], 6),
                       "planning_elapsed_s": round(result.get("planning_elapsed_s", 0.0), 3),
                       "total_elapsed_s": round(time.monotonic() - started, 3)}
            if "object_name" in vision:
                summary["target"] = vision["object_name"]
            print(f"[{CARD}] action_id={action_id} completed {json.dumps(summary)}", flush=True)
        notify(action_id, status, {**result, **vision}, CARD)

    def _follow(self, channel, target, baseline, settle_deadline, tolerance, speed, *, approach):
        side = channel.removesuffix("_pose")
        other_side = "right" if side == "left" else "left"
        names = _arm_joint_names(side)
        non_target_names = FIXED_BODY_JOINTS + _arm_joint_names(other_side)
        joints = self._joint_feedback(names + non_target_names)
        stationary = {name: joints[name] for name in non_target_names}
        start_pose = getattr(baseline, channel)
        start = _palm_position(start_pose)
        try:
            chain = FlangeChain(side, joints, palm=True)
        except (KeyError, TypeError, ValueError, OSError, ET.ParseError) as exc:
            raise MotionError("NOT_READY", "Unable to initialize Q5 flange IK") from exc
        self._check_reach(chain, target)
        motion_deadline = settle_deadline - SETTLE_TIMEOUT_S
        planning_start = time.monotonic()
        points = self._plan(channel, baseline, start, target, motion_deadline=motion_deadline,
                            speed=speed, chain=chain)
        planning_s = time.monotonic() - planning_start
        position, _, _ = chain.forward(points[-1].joints)
        if approach.palm_clearance(position) < approach.min_clearance_m or math.dist(position, target) > tolerance:
            raise MotionError("IMAGE_CLEARANCE_UNREACHABLE", "Planned palm position or standoff is outside tolerance")
        period = 1.0 / self._rate
        if time.monotonic() + len(points) * period > motion_deadline:
            raise MotionError("ACTION_TIMEOUT", "Trajectory no longer fits the remaining action time")
        current = self._feedback()
        if current is None or math.dist(_xyz(getattr(current[0], channel)), _xyz(start_pose)) > 0.005:
            raise MotionError("NOT_READY", "Starting flange pose changed during preflight")
        if math.dist(_palm_position(getattr(current[0], channel)), start) > 0.005:
            raise MotionError("NOT_READY", "Starting palm pose changed during preflight")
        tracking = {
            "frame_id": FRAME, "side": channel.removesuffix("_pose"),
            "start_m": _xyz(start_pose), "target_m": points[-1].position, "planned_points": len(points),
            "published_frames": 0, "last_published_m": None,
        }
        for point in points:
            if time.monotonic() + period > motion_deadline:
                raise MotionError("ACTION_TIMEOUT", "Motion exceeded the action deadline")
            self._send(baseline, channel, names, stationary, point, tracking, deadline=motion_deadline - period)
            self._cancel.wait(period)

        deadline = min(settle_deadline, time.monotonic() + SETTLE_TIMEOUT_S)
        last_stamp = None
        settled = 0
        residual = math.dist(start, target)
        clearance = None
        final = points[-1]
        while time.monotonic() < deadline:
            current, _, stamps = self._send(baseline, channel, names, stationary, final, tracking, deadline=deadline,
                                             deadline_code="TIMEOUT")
            pose = getattr(current, channel)
            reached = _palm_position(pose)
            residual = math.dist(reached, target)
            clearance = approach.palm_clearance(reached)
            within_target = residual <= tolerance and clearance >= approach.min_clearance_m
            if stamps != last_stamp:
                settled = settled + 1 if within_target else 0
                last_stamp = stamps
                if settled >= 3:
                    result = {"state": "done", "target": target, "reached": reached,
                              "residual_m": residual, "frame_id": FRAME}
                    result["palm_clearance_estimate_m"] = clearance
                    result["planning_elapsed_s"] = planning_s
                    result["wrist_target"] = final.position
                    result["wrist_reached"] = _xyz(pose)
                    return result
            self._cancel.wait(1.0 / self._rate)
        if clearance is not None and residual <= tolerance and clearance < approach.min_clearance_m:
            raise MotionError("IMAGE_CLEARANCE_NOT_REACHED", "Measured palm clearance is below the requested minimum",
                              details={"wrist_reached": _xyz(pose), "palm_clearance_estimate_m": clearance})
        raise MotionError("TIMEOUT", f"Target was not reached; last residual {residual:.4f} m")

    def _plan(self, channel, baseline, start, target, *, motion_deadline=None, speed=None,
              chain=None, joints=None):
        if chain is None:
            if joints is None:
                joints = self._joint_feedback()
            try:
                chain = FlangeChain(channel.removesuffix("_pose"), joints)
            except (KeyError, TypeError, ValueError, OSError, ET.ParseError) as exc:
                raise MotionError("NOT_READY", "Unable to initialize Q5 flange IK") from exc
        quaternion = _xyzw(getattr(baseline, channel))
        now = time.monotonic()
        if motion_deadline is None:
            motion_deadline = now + ACTION_TIMEOUT_S - SETTLE_TIMEOUT_S - ACP_RESERVE_S
        deadline = min(now + IK_PREFLIGHT_TIMEOUT_S, motion_deadline)
        speed = self._speed if speed is None else speed
        progress = {}
        try:
            self._guard()
            frame_budget = math.floor((motion_deadline - time.monotonic()) * self._rate)
            points = list(islice(trajectory(start, target, speed, self._rate, self._max_step),
                                 max(frame_budget + 1, 0)))
            samples = []
            retimed_points = []
            checked_points(chain, start, quaternion, points, self._rate, self._joint_speed, deadline,
                           joint_samples=samples, retimed_points=retimed_points,
                           frame_budget=frame_budget, guard=self._guard, progress=progress,
                           max_step=min(self._max_step, speed / self._rate))
            return [Waypoint(point, (), tuple(float(v) for v in values))
                    for point, values in zip(retimed_points, samples, strict=True)]
        except PlanningTimeout as exc:
            details = {
                "frame_id": FRAME, "side": channel.removesuffix("_pose"),
                **progress,
                "planning_point": "palm" if chain.palm else "wrist",
                "start_m": start, "target_m": target, "published_frames": 0,
                "planning_elapsed_s": round(time.monotonic() - now, 3),
                "start_orientation_xyzw": quaternion,
                "start_joint_positions_rad": {
                    name: float(chain.joints[name]) for name in (*FIXED_BODY_JOINTS, *chain.names)
                },
            }
            raise MotionError("PLANNING_TIMEOUT", str(exc), details=details) from exc
        except StepRateExceeded as exc:
            raise MotionError("IK_PATH_UNRESOLVED", str(exc)) from exc
        except WaypointJump as exc:
            raise MotionError("IK_JOINT_JUMP", str(exc)) from exc
        except UnsolvedWaypoint as exc:
            raise self._explain_unsolved_target(chain, target, exc, deadline) from exc
        except InvalidPath as exc:
            raise MotionError("START_POSE_INVALID", str(exc)) from exc

    def _explain_unsolved_target(self, chain, target, failed_point, deadline):
        # Endpoint solving here is diagnostic only. A different feasible
        # configuration cannot make an unchecked connecting path executable.
        for seed in (chain.initial, failed_point.seed, (chain.lower + chain.upper) / 2):
            self._guard()
            try:
                chain.solve(target, seed, deadline)
            except PlanningTimeout:
                return MotionError("IK_PATH_UNRESOLVED", f"{failed_point}; endpoint diagnostic timed out")
            except InvalidPath:
                continue
            return MotionError("IK_PATH_UNRESOLVED", f"{failed_point}; endpoint alone has a solution")
        return MotionError("TARGET_IK_FAILED", f"{failed_point}; endpoint search found no solution")

    def _motion_feedback(self, baseline, channel, stationary, joints, tracking):
        feedback = self._feedback()
        if feedback is None:
            raise MotionError("NOT_READY", "Pose feedback became stale")
        joint_changes = {name: joints[name] - start for name, start in stationary.items()}
        # The head is not on the base_link -> flange chain, so neck motion during a
        # move is harmless and never aborts the arm.
        for other in ARM_CHANNELS:
            if other == channel:
                continue
            start = _xyz(getattr(baseline, other))
            actual = _xyz(getattr(feedback[0], other))
            displacement = math.dist(start, actual)
            if displacement > NON_TARGET_POSITION_LIMIT_M:
                raise MotionError("NON_TARGET_MOVED", f"{other} moved from its starting position",
                                  details={**tracking, "non_target": other, "non_target_start_m": start,
                                           "non_target_actual_m": actual, "non_target_displacement_m": displacement,
                                           "non_target_joint_delta_rad": joint_changes})
        moved = max(joint_changes, key=lambda name: abs(joint_changes[name]))
        if abs(joint_changes[moved]) > NON_TARGET_JOINT_LIMIT_RAD:
            raise MotionError("NON_TARGET_MOVED", f"{moved} moved from its starting position",
                              details={**tracking, "non_target": moved, "non_target_joint_delta_rad": joint_changes})
        return feedback

    def _send(self, baseline, channel, names, stationary, waypoint, tracking, *,
              deadline, deadline_code="ACTION_TIMEOUT"):
        positions = dict(zip(names, waypoint.joints, strict=True))
        tracking_deadline = time.monotonic() + self._tracking_timeout
        while True:
            self._guard()
            self._require_mpc_idle()
            self._require_active_motion_manager()
            others = self._require_exclusive_publisher()
            if others and "other_body_publishers" not in tracking:
                tracking["other_body_publishers"] = [
                    {"node_name": other.get("node_name"), "node_namespace": other.get("node_namespace")}
                    for other in others
                ]
            joints = self._joint_feedback(names + tuple(stationary))
            feedback = self._motion_feedback(baseline, channel, stationary, joints, tracking)
            now = time.monotonic()
            if now >= deadline:
                raise MotionError(deadline_code, "Ran out of time waiting for the flange to track")
            actual_pose = getattr(feedback[0], channel)
            actual = _xyz(actual_pose)
            gap = math.dist(actual, waypoint.position)
            joint_gap = max(abs(positions[name] - joints[name]) for name in names)
            # One planned step plus a lag allowance. Equalling the step budget made
            # the gate require zero tracking error, so a 2.3 urad steady-state lag
            # with the arm sitting exactly on the last published point stalled the
            # stream until TRACKING_LOST. The Cartesian gate below still caps how far
            # ahead the stream may run, so this only tolerates lag.
            joint_limit = min(self._joint_speed / self._rate + MAX_JOINT_TRACKING_GAP_RAD,
                              MAX_JOINT_TRACKING_GAP_RAD * 2)
            if now >= tracking_deadline:
                details = {
                    **tracking,
                    "actual_m": actual, "next_setpoint_m": waypoint.position,
                    "actual_displacement_m": math.dist(tracking["start_m"], actual),
                    "next_setpoint_gap_m": gap, "max_setpoint_gap_m": self._max_step,
                    "max_joint_gap_rad": joint_gap, "joint_gap_limit_rad": joint_limit,
                    "feedback_stamp_ns": _stamp(actual_pose), "feedback_age_s": now - feedback[1],
                }
                raise MotionError("TRACKING_LOST",
                                  "Tracking deadline expired before the next point could be sent", details=details)
            if gap <= self._max_step + 1e-9 and joint_gap <= joint_limit + 1e-9:
                with self._state_lock:
                    self._guard()
                    if not self._router.publish(positions):
                        raise MotionError("ROS_UNAVAILABLE", "Q5 arm command could not be published")
                    # Only an arm that has received a command needs the final hold.
                    self._moving_joints = names
                    self._last_positions = positions
                tracking["published_frames"] += 1
                tracking["last_published_m"] = waypoint.position
                return feedback
            self._cancel.wait(min(1.0 / self._rate, tracking_deadline - now, deadline - now))


# Q5 flange geometry and bounded inverse kinematics.

FLANGE_LINKS = {side: f"{side}_arm_flange_link" for side in ("left", "right")}


class UnsolvedWaypoint(InvalidPath):
    def __init__(self, index, count, seed):
        super().__init__(f"No IK solution at waypoint {index}/{count} within joint limits")
        self.seed = seed


class WaypointJump(InvalidPath):
    pass


class StepRateExceeded(InvalidPath):
    pass


class PlanningTimeout(Exception):
    pass


def _skew(v):
    x, y, z = v
    return np.array(((0, -z, y), (z, 0, -x), (-y, x, 0)))


def _rotation(axis, angle):
    k = _skew(axis)
    return np.eye(3) + math.sin(angle) * k + (1 - math.cos(angle)) * (k @ k)


def _quaternion_matrix(q):
    q = np.asarray(q, dtype=float)
    q = q / np.linalg.norm(q)
    v, w = q[:3], q[3]
    return np.eye(3) + 2 * (w * _skew(v) + _skew(v) @ _skew(v))


def _rotation_angle(matrix):
    return math.acos(float(np.clip((matrix.trace() - 1) / 2, -1, 1)))


@lru_cache(maxsize=2)
def _flange_model(side):
    root = ET.parse(URDF_PATH).getroot()
    by_child = {joint.find("child").get("link"): joint for joint in root.findall("joint")}
    flange = FLANGE_LINKS[side]
    chain = []
    while flange != "base_link":
        joint = by_child[flange]
        origin = joint.find("origin")
        offset = np.fromstring(origin.get("xyz", "0 0 0"), sep=" ")
        angles = np.fromstring(origin.get("rpy", "0 0 0"), sep=" ")
        rotations = [_rotation(axis, angle) for axis, angle in zip(np.eye(3), angles)]
        axis, limits = None, None
        if joint.get("type") == "revolute":
            axis = np.fromstring(joint.find("axis").get("xyz"), sep=" ")
            axis = axis / np.linalg.norm(axis)
            if joint.get("name").startswith(f"{side}_"):
                limit = joint.find("limit")
                limits = tuple(float(limit.get(field)) for field in ("lower", "upper", "velocity"))
        elif joint.get("type") != "fixed":
            raise ValueError("Unexpected joint in Q5 flange chain")
        chain.append((joint.get("name"), offset, rotations[2] @ rotations[1] @ rotations[0], axis, limits))
        flange = joint.find("parent").get("link")
    return tuple(reversed(chain))


def _arm_joint_names(side):
    return tuple(name for name, _, _, _, limits in _flange_model(side) if limits is not None)


def _bounded_step(jacobian, residual, lower, upper):
    """Minimize the linearized residual with box constraints on the joint step."""
    hessian = jacobian.T @ jacobian
    gradient = jacobian.T @ residual
    step = np.zeros_like(gradient)
    active = np.zeros(len(step), dtype=int)
    for _ in range(4 * len(step)):
        free = active == 0
        direction = np.zeros_like(step)
        if np.any(free):
            direction[free] = np.linalg.solve(hessian[np.ix_(free, free)],
                                              -(gradient + hessian @ step)[free])
        trial = step + direction
        below, above = trial < lower, trial > upper
        if np.any(below | above):
            fractions = np.full(len(step), np.inf)
            fractions[below] = (lower[below] - step[below]) / direction[below]
            fractions[above] = (upper[above] - step[above]) / direction[above]
            bound = int(np.argmin(fractions))
            step = np.clip(step + fractions[bound] * direction, lower, upper)
            active[bound] = -1 if below[bound] else 1
            step[bound] = lower[bound] if below[bound] else upper[bound]
            continue
        step = trial
        # Release a bound if moving back inside would decrease the cost.
        violations = active * (gradient + hessian @ step)
        bound = int(np.argmax(violations))
        if violations[bound] <= 1e-12:
            break
        active[bound] = 0
    return step


class FlangeChain:
    def __init__(self, side, joints, *, palm=False):
        self.side = side
        self.palm = palm
        self.tolerance = PALM_IK_TOLERANCE_M if palm else IK_POSITION_TOLERANCE_M
        self.chain = _flange_model(side)
        self.joints = dict(joints)
        self.names = tuple(name for name, _, _, _, limits in self.chain if limits is not None)
        self.initial = np.array([self.joints[name] for name in self.names], dtype=float)
        self.lower, self.upper, self.velocity = np.array(
            [limits for _, _, _, _, limits in self.chain if limits is not None]).T
        for name, _, _, axis, _ in self.chain:
            if axis is not None and not math.isfinite(self.joints[name]):
                raise ValueError(f"Invalid feedback for {name}")
        # The body is fixed for the whole plan. Compute its transform only once.
        point, rotation = np.zeros(3), np.eye(3)
        for index, (name, offset, origin_rotation, axis, limits) in enumerate(self.chain):
            if limits is not None:
                self._arm_chain = self.chain[index:]
                break
            point = point + rotation @ offset
            rotation = rotation @ origin_rotation
            if axis is not None:
                rotation = rotation @ _rotation(axis, self.joints[name])
        self._base_point, self._base_rotation = point, rotation

    def _kinematic_state(self, values):
        point, rotation = self._base_point, self._base_rotation
        axes, origins = [], []
        angles = iter(values)
        for name, offset, origin_rotation, axis, limits in self._arm_chain:
            point = point + rotation @ offset
            rotation = rotation @ origin_rotation
            if axis is not None:
                if limits is not None:
                    axes.append(rotation @ axis)
                    origins.append(point)
                angle = next(angles) if limits is not None else self.joints[name]
                rotation = rotation @ _rotation(axis, angle)
        return point, rotation, axes, origins

    def shoulder_and_radius(self):
        """Return (shoulder origin in base_link, max shoulder-flange radius)."""
        shoulder_joint = f"{self.side}_shoulder_pitch_joint"
        point, rotation = np.zeros(3), np.eye(3)
        for index, (name, offset, origin_rotation, axis, _) in enumerate(self.chain):
            point = point + rotation @ offset
            if name == shoulder_joint:
                # The shoulder angle does not affect its origin. Sum the remaining
                # offsets to bound the distance from the shoulder to the flange.
                radius = sum(math.hypot(*link_offset) for _, link_offset, _, _, _ in self.chain[index + 1:])
                return tuple(map(float, point)), radius + (PALM_OFFSET_M if self.palm else 0.0)
            rotation = rotation @ origin_rotation
            if axis is not None:
                rotation = rotation @ _rotation(axis, self.joints[name])
        raise ValueError(f"Q5 flange chain is missing {shoulder_joint}")

    def forward(self, values):
        point, rotation, axes, origins = self._kinematic_state(values)
        # The translational Jacobian must use the same point as the IK residual.
        if self.palm:
            point = point + PALM_OFFSET_M * rotation[:, 2]
        angular = np.asarray(axes)
        linear = np.cross(angular, point - np.asarray(origins))
        return point, rotation, np.vstack((linear.T, angular.T))

    def solve(self, target, seed, deadline, *, max_delta=None):
        """Solve within URDF limits and, optionally, this frame's joint travel."""
        seed = np.asarray(seed, dtype=float)
        lower, upper = self.lower, self.upper
        if max_delta is not None:
            lower = np.maximum(lower, seed - max_delta)
            upper = np.minimum(upper, seed + max_delta)
        initial = np.clip(seed, lower, upper)
        # Regularization favors the previous joint solution and makes the
        # linearized least-squares system full rank.
        regularization = 0.0005 * np.eye(len(seed))

        def state(values):
            if time.monotonic() >= deadline:
                raise PlanningTimeout("Flange IK exceeded the preflight time budget")
            point, _, jacobian = self.forward(values)
            error = point - target
            joint_bias = regularization @ (values - initial)
            return np.r_[error, joint_bias], np.vstack((jacobian[:3], regularization))

        values = initial
        residual, jacobian = state(values)
        for _ in range(40):
            if self.palm and np.linalg.norm(residual[:3]) <= self.tolerance:
                return values
            step = _bounded_step(jacobian, residual, np.maximum(lower - values, -0.3),
                                 np.minimum(upper - values, 0.3))
            if np.linalg.norm(step, ord=np.inf) <= 1e-8:
                break
            cost = residual @ residual
            for scale in (1.0, 0.5, 0.25, 0.125, 0.0625):
                trial = np.clip(values + scale * step, lower, upper)
                trial_residual, trial_jacobian = state(trial)
                if trial_residual @ trial_residual < cost:
                    values, residual, jacobian = trial, trial_residual, trial_jacobian
                    break
            else:
                break

        position_ok = np.linalg.norm(residual[:3]) <= self.tolerance
        if position_ok:
            return values
        raise InvalidPath("Q5 flange IK did not converge within joint limits")


def checked_points(chain, start, quaternion, points, rate, joint_speed, deadline, *,
                   joint_samples=None, diagnose=True, retimed_points=None,
                   frame_budget=None, guard=None, progress=None, max_step=MAX_CARTESIAN_STEP_M):
    """Validate the path, optionally adding frames wherever the arm needs more time."""
    orientation = _quaternion_matrix(quaternion)
    point, rotation, _ = chain.forward(chain.initial)
    if np.linalg.norm(point - start) > 0.01 or _rotation_angle(orientation @ rotation.T) > 0.05:
        raise InvalidPath("Joint feedback/FK disagrees with the starting flange pose")
    if np.any(chain.initial < chain.lower) or np.any(chain.initial > chain.upper):
        raise InvalidPath("Starting joints are outside model limits")
    values = chain.initial
    step_budget = np.minimum(np.minimum(chain.velocity, joint_speed) / rate, 0.10)
    pending = deque(enumerate(points, 1))
    previous = start
    previous_palm = start
    previous_wrist = np.asarray(start) - PALM_OFFSET_M * orientation[:, 2] if chain.palm else start
    accepted = 0
    while pending:
        if frame_budget is not None and accepted + len(pending) > frame_budget:
            raise MotionError("ACTION_TIMEOUT", "Trajectory cannot fit within the remaining time at safe joint speeds")
        if guard is not None:
            guard()
        index, target = pending.popleft()
        if progress is not None:
            progress.update(nominal_waypoint=index, nominal_waypoints=len(points),
                            solved_frames=accepted, subdivisions=accepted + 1 + len(pending) - len(points),
                            last_solved_m=previous, next_setpoint_m=target)
        wrist = target
        try:
            new_values = chain.solve(target, values, deadline, max_delta=step_budget)
            if chain.palm:
                flange, rotation, _, _ = chain._kinematic_state(new_values)
                wrist = tuple(map(float, flange))
                palm = flange + PALM_OFFSET_M * rotation[:, 2]
                if max(math.dist(previous_wrist, wrist), math.dist(previous_palm, palm)) > max_step + 1e-9:
                    raise StepRateExceeded(f"Cartesian step exceeds the limit at waypoint {index}/{len(points)}")
                previous_palm = palm
        except InvalidPath as exc:
            # Keep the same Cartesian segment and give its joints another frame.
            # Below the solver's position tolerance, subdivision adds no useful resolution.
            if retimed_points is not None and math.dist(previous, target) > 2 * chain.tolerance:
                midpoint = tuple((a + b) / 2 for a, b in zip(previous, target))
                pending.appendleft((index, target))
                pending.appendleft((index, midpoint))
                continue
            if isinstance(exc, StepRateExceeded):
                raise
            if not diagnose:
                raise UnsolvedWaypoint(index, len(points), values) from exc
            # A wider solve is diagnostic only. Its result is never published.
            try:
                chain.solve(target, values, deadline, max_delta=0.10)
            except InvalidPath:
                try:
                    chain.solve(target, values, deadline)
                except InvalidPath:
                    raise UnsolvedWaypoint(index, len(points), values) from exc
                raise WaypointJump(f"Joint step would jump at waypoint {index}/{len(points)}") from exc
            raise StepRateExceeded(f"Waypoint {index}/{len(points)} needs more time under joint-speed limits") from exc
        values = new_values
        previous = target
        previous_wrist = wrist
        accepted += 1
        if retimed_points is not None:
            # The controller and its tracking gate always consume flange positions.
            retimed_points.append(wrist)
        if joint_samples is not None:
            joint_samples.append(values)


def make_plugin(config, namespace, executor, client):
    return Plugin(config, namespace, executor, client)
