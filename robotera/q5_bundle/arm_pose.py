"""Single-arm Cartesian IK with direct Q5 joint commands."""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
from functools import lru_cache
from itertools import islice
import json
import math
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
FRAME = "base_link"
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
FIXED_BODY_JOINTS = ("ankle_joint", "knee_joint", "hip_joint", "waist_yaw_joint",
                     "neck_yaw_joint", "neck_pitch_joint")
IK_PREFLIGHT_TIMEOUT_S = 5.0
IK_POSITION_TOLERANCE_M = 0.00002
DEPTH_TOPIC = "/camera/camera/aligned_depth_to_color/image_raw"
CAMERA_INFO_TOPIC = "/camera/camera/color/camera_info"
DEPTH_MAX_AGE_S = 0.5
CAMERA_SAMPLE_WAIT_S = 2.0
DEPTH_RECONNECT_AFTER_S = 5.0
CAMERA_TF_WAIT_S = 0.5
HEAD_CAMERA_MOUNT = "head_rs_link"
CAMERA_ROOT = "camera_link"
JOG_AXES = {
    "forward": (1, 0, 0), "backward": (-1, 0, 0),
    "left": (0, 1, 0), "right": (0, -1, 0),
    "up": (0, 0, 1), "down": (0, 0, -1),
}
MIN_JOG_DISTANCE_M = 0.001
MAX_JOG_DISTANCE_M = 0.05
MAX_JOG_SPEED_M_S = 0.02
ACTION_FIELDS = {"image_x", "image_y", "side", "x", "y", "z", "direction", "distance_m"}


class InvalidPath(Exception):
    pass


@dataclass(frozen=True)
class Waypoint:
    position: tuple[float, float, float]
    orientation: tuple[float, float, float, float]
    joints: tuple[float, ...] = ()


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


class MotionError(Exception):
    def __init__(self, code, message, *, details=None):
        super().__init__(message)
        self.code = code
        self.details = details


def _error(code, message):
    return {"state": "error", "error_code": code, "message": message}


def _transform_point(transform, point):
    q, t = transform.rotation, transform.translation
    rotation = (q.x, q.y, q.z, q.w)
    translation = np.array((t.x, t.y, t.z))
    if not math.isclose(math.hypot(*rotation), 1.0, abs_tol=0.01) or not np.isfinite(translation).all():
        raise MotionError("CAMERA_TF_UNAVAILABLE", "Invalid camera transform")
    return _quaternion_matrix(rotation) @ point + translation


def _depth_point(depth, info, image_x, image_y):
    """Back-project a VOP color-image point into the color optical frame, in meters.

    VOP uses unitless coordinates in [-1, 1], centered on the image.
    Image X increases to the right and image Y increases downward.
    The optical frame starts at the camera's optical center, with X right,
    Y down and Z forward along the optical axis.
    """
    if (not depth.header.frame_id or depth.header.frame_id != info.header.frame_id
            or (depth.width, depth.height) != (info.width, info.height)):
        raise MotionError("CAMERA_CALIBRATION", "Aligned depth and camera intrinsics do not match")
    fx, fy, cx, cy = (info.k[index] for index in (0, 4, 2, 5))
    if not all(math.isfinite(value) for value in (fx, fy, cx, cy)) or min(fx, fy) <= 0:
        raise MotionError("CAMERA_CALIBRATION", "Invalid color camera intrinsics")
    if depth.encoding not in ("16UC1", "mono16") or (
            min(depth.width, depth.height) <= 0 or depth.step < depth.width * 2
            or len(depth.data) < depth.step * depth.height):
        raise MotionError("DEPTH_INVALID", "Expected a 16-bit aligned depth image in millimeters")
    u = min(round((image_x + 1) * depth.width / 2), depth.width - 1)
    v = min(round((image_y + 1) * depth.height / 2), depth.height - 1)
    offset = v * depth.step + u * 2
    z = int.from_bytes(depth.data[offset:offset + 2], "big" if depth.is_bigendian else "little") / 1000
    if z <= 0:
        raise MotionError("DEPTH_INVALID", "The selected image point has no depth measurement")
    x_distorted, y_distorted = (u - cx) / fx, (v - cy) / fy
    x, y = x_distorted, y_distorted
    if any(info.d):
        if (info.distortion_model != "plumb_bob" or len(info.d) != 5
                or not all(math.isfinite(value) for value in info.d)):
            raise MotionError("CAMERA_CALIBRATION", "Unsupported color camera distortion model")
        k1, k2, p1, p2, k3 = info.d
        for _ in range(12):
            r2 = x * x + y * y
            radial = 1 + r2 * (k1 + r2 * (k2 + r2 * k3))
            dx = 2 * p1 * x * y + p2 * (r2 + 2 * x * x)
            dy = p1 * (r2 + 2 * y * y) + 2 * p2 * x * y
            if math.hypot(x * radial + dx - x_distorted, y * radial + dy - y_distorted) < 1e-7:
                break
            if not math.isfinite(radial) or radial <= 0:
                raise MotionError("CAMERA_CALIBRATION", "Color camera undistortion failed")
            x, y = (x_distorted - dx) / radial, (y_distorted - dy) / radial
        else:
            raise MotionError("CAMERA_CALIBRATION", "Color camera undistortion did not converge")
    return np.array((x * z, y * z, z)), (u, v)


class _RosTransport:
    def __init__(self, executor, feedback):
        from lifecycle_msgs.srv import GetState
        from rclpy.node import Node
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import CameraInfo, Image
        from tf2_ros import Buffer, TransformListener
        from xbot_common_interfaces.msg import ServoPose
        from xbot_common_interfaces.srv import StringMessage

        self.node = Node("q5_arm_pose")
        self.service_type = StringMessage
        self.subscription = self.node.create_subscription(
            ServoPose, "/get_pose", feedback, qos_profile_sensor_data)
        self.service = self.node.create_client(StringMessage, "/teleoperation/service")
        self.lifecycle_service = self.node.create_client(GetState, "/motion_manager/get_state")
        self.lifecycle_request = GetState.Request
        self._camera_data = threading.Condition()
        self._depth = None
        self._camera_info = None
        self._image_type = Image
        self._depth_qos = qos_profile_sensor_data
        self._depth_subscribed_at = time.monotonic()
        self._tf = Buffer()
        self._tf_listener = TransformListener(self._tf, self.node)
        self._depth_subscription = self.node.create_subscription(Image, DEPTH_TOPIC, self._on_depth,
                                                                 qos_profile_sensor_data)
        self.node.create_subscription(CameraInfo, CAMERA_INFO_TOPIC, self._on_camera_info, qos_profile_sensor_data)
        executor.add_node(self.node)

    def _on_depth(self, depth):
        with self._camera_data:
            self._depth = depth, time.monotonic()
            self._camera_data.notify_all()

    def _on_camera_info(self, info):
        with self._camera_data:
            self._camera_info = info
            self._camera_data.notify_all()

    def _recover_depth_subscription(self, depth_max_age_s):
        # Called with the camera condition held so concurrent requests share one retry.
        now = time.monotonic()
        last_frame = self._depth[1] if self._depth is not None else self._depth_subscribed_at
        if now - max(last_frame, self._depth_subscribed_at) < max(DEPTH_RECONNECT_AFTER_S, depth_max_age_s):
            return
        # Keep the last receive timestamp for diagnostics if the replacement also stalls.
        self._depth_subscribed_at = now
        try:
            replacement = self.node.create_subscription(self._image_type, DEPTH_TOPIC, self._on_depth,
                                                        self._depth_qos)
        except Exception as exc:
            self.node.get_logger().warning(f"Could not recreate aligned depth subscription: {exc}")
            return
        self.node.destroy_subscription(self._depth_subscription)
        self._depth_subscription = replacement
        self.node.get_logger().info(f"Recreated aligned depth subscription after {now - last_frame:.1f} s without depth")

    def locate(self, x, y, *, depth_max_age_s=DEPTH_MAX_AGE_S,
               allow_mount_estimate=False, camera_link_from_optical=None):
        from rclpy.duration import Duration
        from rclpy.time import Time
        from tf2_ros import ConnectivityException, ExtrapolationException, LookupException, TransformException

        def camera_ready():
            return (self._depth is not None and self._camera_info is not None
                    and time.monotonic() - self._depth[1] <= depth_max_age_s)

        with self._camera_data:
            if not camera_ready():
                self._recover_depth_subscription(depth_max_age_s)
            ready = self._camera_data.wait_for(camera_ready, timeout=CAMERA_SAMPLE_WAIT_S)
            sample, info = self._depth, self._camera_info
        if not ready:
            depth_age = "no depth received" if sample is None else f"{time.monotonic() - sample[1]:.3f} s"
            self.node.get_logger().warning(
                f"locate_xy could not get camera data: depth age={depth_age}, "
                f"camera_info_received={info is not None}, max_depth_age={depth_max_age_s:g} s"
            )
            raise MotionError("DEPTH_UNAVAILABLE", "No recent aligned depth and color camera calibration")
        depth = sample[0]
        stamp = Time.from_msg(depth.header.stamp)
        if not stamp.nanoseconds:
            raise MotionError("DEPTH_INVALID", "The depth image has no capture timestamp")
        point, pixel = _depth_point(depth, info, x, y)
        optical_frame = depth.header.frame_id
        transform_source = "tf"
        target, source = FRAME, optical_frame

        def lookup(target, source):
            try:
                return self._tf.lookup_transform(target, source, stamp).transform
            except (LookupException, ExtrapolationException):
                # ROS callbacks keep receiving TF on the executor while the MCP request waits.
                return self._tf.lookup_transform(
                    target, source, stamp, timeout=Duration(seconds=CAMERA_TF_WAIT_S)).transform

        try:
            try:
                base_from_optical = lookup(target, source)
                position = _transform_point(base_from_optical, point)
            except (ConnectivityException, LookupException):
                if not allow_mount_estimate:
                    raise
                # Test-only assumption: head_rs_link and camera_link share origin and axes.
                target, source = FRAME, HEAD_CAMERA_MOUNT
                base_from_mount = lookup(target, source)
                if camera_link_from_optical is None:
                    target, source = CAMERA_ROOT, optical_frame
                    camera_point = _transform_point(lookup(target, source), point)
                    transform_source = "assumed_coincident_mount"
                else:
                    configured_frame, rotation, translation = camera_link_from_optical
                    if optical_frame != configured_frame:
                        raise MotionError("CAMERA_CALIBRATION",
                                          "Configured optical frame does not match the depth frame")
                    camera_point = rotation @ point + translation
                    transform_source = "configured_camera_tf_assumed_coincident_mount"
                position = _transform_point(base_from_mount, camera_point)
        except TransformException as exc:
            self.node.get_logger().warning(
                f"TF {target} <- {source} at depth stamp {stamp.nanoseconds} ns: {type(exc).__name__}: {exc}",
            )
            raise MotionError("CAMERA_TF_UNAVAILABLE", "Camera-to-base_link transform unavailable") from exc
        state = "located" if transform_source == "tf" else "estimated"
        return {"state": state, "frame_id": FRAME, "point": dict(zip("xyz", map(float, position))),
                "depth_m": float(point[2]), "pixel": dict(zip(("u", "v"), pixel)),
                "depth_stamp_ns": stamp.nanoseconds, "transform_source": transform_source}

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


class Plugin:
    def __init__(self, config, namespace, executor, client):
        del namespace
        self._executor = executor
        self._client = client
        self._router = get_router(client, executor)
        self._hardware_enable = config.get("hardware_enable") is True
        self._allow_camera_mount_estimate = config.get("allow_camera_mount_estimate") is True
        self._camera_link_from_optical = None
        fixed_camera_tf = config.get("camera_link_from_optical")
        if fixed_camera_tf is not None:
            if not isinstance(fixed_camera_tf, dict):
                raise ValueError("arm_pose camera_link_from_optical must be a mapping")
            optical_frame = fixed_camera_tf.get("optical_frame")
            rotation = np.asarray(fixed_camera_tf.get("rotation_xyzw"), dtype=float)
            translation = np.asarray(fixed_camera_tf.get("translation_xyz_m"), dtype=float)
            if (not isinstance(optical_frame, str) or not optical_frame.strip()
                    or rotation.shape != (4,) or translation.shape != (3,)
                    or not math.isclose(math.hypot(*rotation), 1.0, abs_tol=0.01)
                    or not np.isfinite(translation).all()):
                raise ValueError("arm_pose camera_link_from_optical needs a frame, unit quaternion and finite translation")
            self._camera_link_from_optical = optical_frame, _quaternion_matrix(rotation), translation
        self._transport = None
        self._state_lock = threading.Lock()
        self._active = None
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
        self._depth_max_age_s = float(config.get("depth_max_age_s", DEPTH_MAX_AGE_S))
        for name, value in (
            ("max_cartesian_speed_m_s", self._speed),
            ("max_cartesian_step_m", self._max_step),
            ("max_joint_speed_rad_s", self._joint_speed),
            ("tracking_timeout_s", self._tracking_timeout),
            ("depth_max_age_s", self._depth_max_age_s),
        ):
            if not math.isfinite(value) or value <= 0:
                raise ValueError(f"arm_pose {name} must be finite and positive")
        self._max_step = min(self._max_step, MAX_CARTESIAN_STEP_M)
        self._speed = min(self._speed, MAX_CARTESIAN_SPEED_M_S)
        self._joint_speed = min(self._joint_speed, MAX_JOINT_SPEED_RAD_S)

    def get_tool(self):
        return {
            "name": CARD, "type": "actuator", "multiInstance": False,
            "description": (
                "Move one Q5 wrist flange to a position in base_link (meters), "
                "allowing the wrist orientation to adapt along the path. "
                "In Motus, move reserves both arms and the head. "
                "Schedule head and other arm actions separately. "
                "locate_xy reports a surface point in base_link (meters) without moving the robot."
            ),
            "inputSchema": {
                "type": "object", "properties": {
                    "action": {"type": "string", "enum": ["start", "move", "jog", "locate_xy", "stop", "info"]},
                    "side": {"type": "string", "enum": ["left", "right"]},
                    "direction": {"type": "string", "enum": list(JOG_AXES),
                                  "description": "Direction relative to the Q5 chassis."},
                    "distance_m": {"type": "number", "minimum": MIN_JOG_DISTANCE_M,
                                   "maximum": MAX_JOG_DISTANCE_M,
                                   "description": "Wrist displacement in meters."},
                    # Absolute wrist-flange target in the URDF chassis frame.
                    # Zero is the base_link origin. Directions are relative to Q5.
                    "x": {"type": "number", "description": "Wrist-flange X in base_link (meters), positive forward."},
                    "y": {"type": "number", "description": "Wrist-flange Y in base_link (meters), positive to the robot's left."},
                    "z": {"type": "number", "description": "Wrist-flange Z in base_link (meters), positive up."},
                    "image_x": {"type": "number", "minimum": -1, "maximum": 1,
                                "description": "VOP color-image X, unitless: left -1, center 0, right +1."},
                    "image_y": {"type": "number", "minimum": -1, "maximum": 1,
                                "description": "VOP color-image Y, unitless: top -1, center 0, bottom +1."},
                },
                "required": ["action"],
                "additionalProperties": False,
                "allOf": [{
                    "if": {"properties": {"action": {"const": "locate_xy"}}},
                    "then": {"required": ["image_x", "image_y"]},
                }, {
                    "if": {"properties": {"action": {"const": "jog"}}},
                    "then": {"required": ["side", "direction", "distance_m"]},
                }],
                "x-is-dangerous": True,
                "x-action-params": {
                    "start": {"params": []},
                    "move": {"params": ["side", "x", "y", "z"],
                             "description": "Move the wrist flange to an absolute XYZ target in the Q5 chassis frame."},
                    "jog": {"params": ["side", "direction", "distance_m"],
                            "description": "Move the wrist flange relative to its current position."},
                    "locate_xy": {"params": ["image_x", "image_y"],
                                  "description": "Use recent aligned depth to return a stationary surface point in base_link (meters)."},
                    "stop": {"params": []}, "info": {"params": []},
                },
                "x-completion": {"actions": ["move", "jog"], "timeout": ACTION_TIMEOUT_S},
                "x-resource": ["arm_l", "arm_r", "head", "waist", "leg", "base"],
            },
        }

    def start(self):
        # Card startup wires up ROS only. Physical motion begins on move.
        with self._state_lock:
            if self._transport is None and self._executor is not None:
                try:
                    self._transport = _RosTransport(self._executor, self._on_feedback)
                except ImportError:
                    pass
            return {"state": "ready" if self._transport is not None else "unavailable"}

    def stop(self):
        with self._state_lock:
            self._cancel.set()
            worker = self._worker
        # The worker publishes a current-position hold before it releases the
        # body-command lease, so wait for it instead of reporting idle while the
        # controller may still travel to the last setpoint.
        if worker is not None and worker is not threading.current_thread():
            worker.join(timeout=STOP_JOIN_TIMEOUT_S)
        return {"state": "idle"}

    def _info(self):
        return {"state": "moving" if self._active else "idle",
                "hardware_enable": self._hardware_enable, "ros_available": self._transport is not None,
                "action_id": self._active}

    def dispatch(self, action, args):
        if action == "start":
            return self.start()
        if action == "stop":
            return self.stop()
        if action == "info":
            with self._state_lock:
                return self._info()
        if action == "locate_xy":
            x, y = args.get("image_x"), args.get("image_y")
            # Canvas hides fields for other actions but still sends their values.
            # Only the image coordinates participate in this read-only action.
            if set(args) - ACTION_FIELDS or not all(
                    type(value) in (int, float) and -1 <= value <= 1 for value in (x, y)):
                return _error("BAD_ARGUMENT", "Provide image_x and image_y in the VOP range [-1, 1]")
            if self._transport is None:
                return _error("DEPTH_UNAVAILABLE", "Start the card before locating an image point")
            try:
                return self._transport.locate(
                    x, y, depth_max_age_s=self._depth_max_age_s,
                    allow_mount_estimate=self._allow_camera_mount_estimate,
                    camera_link_from_optical=self._camera_link_from_optical,
                )
            except MotionError as exc:
                return _error(exc.code, str(exc))
        if action not in ("move", "jog"):
            return _error("BAD_ARGUMENT", "Expected start, move, jog, locate_xy, stop or info")
        side = args.get("side")
        if side not in ("left", "right"):
            return _error("BAD_ARGUMENT", "Provide side (left or right)")
        if set(args) - ACTION_FIELDS:
            return _error("BAD_ARGUMENT", "Unexpected arm motion argument")
        relative = action == "jog"
        if relative:
            direction, distance = args.get("direction"), args.get("distance_m")
            if (not isinstance(direction, str) or direction not in JOG_AXES
                    or type(distance) not in (int, float)
                    or not MIN_JOG_DISTANCE_M <= distance <= MAX_JOG_DISTANCE_M):
                return _error("BAD_ARGUMENT", "Provide a chassis direction and distance_m from 0.001 to 0.05")
            target = tuple(distance * axis for axis in JOG_AXES[direction])
        else:
            try:
                coordinates = tuple(args[axis] for axis in "xyz")
                if any(type(value) not in (int, float) for value in coordinates):
                    raise ValueError
                target = tuple(float(value) for value in coordinates)
                if not all(math.isfinite(value) for value in target):
                    raise ValueError
            except (KeyError, OverflowError, ValueError):
                return _error("BAD_ARGUMENT", "Provide finite x, y, z")
        with self._state_lock:
            if self._active:
                return _error("BUSY", "Another arm_pose move is in progress")
            if not self._hardware_enable:
                return _error("ARM_POSE_DISABLED", "arm_pose hardware_enable is disabled")
            if self._transport is None:
                return _error("ROS_UNAVAILABLE", "Q5 ROS interfaces unavailable")
            action_id = f"{CARD}_{uuid4().hex}"
            self._active = action_id
            self._cancel.clear()
            worker = threading.Thread(target=self._move, args=(action_id, f"{side}_pose", target),
                                      kwargs={"relative": True} if relative else {},
                                      name="q5_arm_pose_move", daemon=True)
            try:
                worker.start()
            except RuntimeError:
                self._active = None
                return _error("INTERNAL_ERROR", "Could not start arm_pose worker")
            self._worker = worker
        return {"state": "moving", "action_id": action_id}

    def _on_feedback(self, message):
        poses = [getattr(message, name) for name in CHANNELS]
        if not all(_valid(pose) for pose in poses):
            return
        stamps = tuple(_stamp(pose) for pose in poses)
        with self._state_lock:
            if self._latest and any(new <= old for new, old in zip(stamps, self._latest[2])):
                return
            self._latest = (message, time.monotonic(), stamps)

    def _guard(self):
        if self._cancel.is_set():
            raise MotionError("CANCELLED", "Move cancelled")
        fsm = self._client.sensor_snapshot("robot_status")
        age_ms = fsm.get("age_ms")
        if not (fsm.get("available") and fsm.get("fresh") and fsm.get("state") == 4
                and age_ms is not None and 0 <= age_ms <= CONTROL_STATE_MAX_AGE_S * 1000):
            raise MotionError("NOT_READY", "Q5 FSM must report fresh ACTIVE")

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

    def _check_reach(self, channel, target, joints):
        try:
            shoulder, radius = reach_bound(channel.removesuffix("_pose"), joints)
        except (KeyError, TypeError, ValueError, OSError, ET.ParseError) as exc:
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

    def _move(self, action_id, channel, target, *, relative=False):
        action_deadline = time.monotonic() + ACTION_TIMEOUT_S
        acquired = False
        status = "error"
        try:
            self._guard()
            self._require_active_motion_manager()
            acquired = self._router.acquire(CARD)
            if not acquired:
                raise MotionError("COMMAND_IN_PROGRESS", "Another Q5 body card owns arm control")
            feedback = self._feedback()
            if feedback is None:
                raise MotionError("NOT_READY", "No fresh valid base_link /get_pose feedback")
            start = _xyz(getattr(feedback[0], channel))
            tolerance = self._tolerance
            speed = self._speed
            if relative:
                # The absolute-move tolerance would swallow small jogs.
                tolerance = min(tolerance, math.hypot(*target) / 4)
                speed = min(speed, MAX_JOG_SPEED_M_S)
                target = tuple(position + delta for position, delta in zip(start, target))
            result = self._already_at_target(start, target, tolerance)
            if result is None:
                self._require_mpc_idle()
                self._require_exclusive_publisher()
                result = self._follow(channel, target, feedback[0], action_deadline - ACP_RESERVE_S,
                                      tolerance, speed)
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
                    self._hold(names, exact)
                except Exception:
                    pass
            with self._state_lock:
                if acquired:
                    self._router.release(CARD)
                self._active = None
                if self._worker is threading.current_thread():
                    self._worker = None
        notify(action_id, status, result, CARD)

    def _follow(self, channel, target, baseline, settle_deadline, tolerance, speed):
        side = channel.removesuffix("_pose")
        other_side = "right" if side == "left" else "left"
        names = _arm_joint_names(side)
        non_target_names = FIXED_BODY_JOINTS + _arm_joint_names(other_side)
        joints = self._joint_feedback(names + non_target_names)
        stationary = {name: joints[name] for name in non_target_names}
        start = _xyz(getattr(baseline, channel))
        self._check_reach(channel, target, joints)
        motion_deadline = settle_deadline - SETTLE_TIMEOUT_S
        points = self._plan(channel, baseline, start, target, motion_deadline=motion_deadline,
                            speed=speed, joints=joints)
        period = 1.0 / self._rate
        if time.monotonic() + len(points) * period > motion_deadline:
            raise MotionError("ACTION_TIMEOUT", "Trajectory no longer fits the remaining action time")
        current = self._feedback()
        if current is None or math.dist(_xyz(getattr(current[0], channel)), start) > 0.005:
            raise MotionError("NOT_READY", "Starting flange pose changed during preflight")
        tracking = {
            "frame_id": FRAME, "side": channel.removesuffix("_pose"),
            "start_m": start, "target_m": target, "planned_points": len(points),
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
        final = points[-1]
        while time.monotonic() < deadline:
            current, _, stamps = self._send(baseline, channel, names, stationary, final, tracking, deadline=deadline,
                                             deadline_code="TIMEOUT")
            reached = _xyz(getattr(current, channel))
            residual = math.dist(reached, target)
            if stamps != last_stamp:
                settled = settled + 1 if residual <= tolerance else 0
                last_stamp = stamps
                if settled >= 3:
                    return {"state": "done", "target": target, "reached": reached,
                            "residual_m": residual, "frame_id": FRAME}
            self._cancel.wait(1.0 / self._rate)
        raise MotionError("TIMEOUT", f"Target was not reached; last residual {residual:.4f} m")

    def _plan(self, channel, baseline, start, target, *, motion_deadline=None, speed=None, joints=None):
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
        try:
            self._guard()
            frame_budget = math.floor((motion_deadline - time.monotonic()) * self._rate)
            if frame_budget < 1:
                raise MotionError("ACTION_TIMEOUT", "No time left to execute the trajectory")
            points = list(islice(trajectory(start, target, speed, self._rate, self._max_step),
                                 frame_budget + 1))
            samples = []
            retimed_points = []
            checked_points(chain, start, quaternion, points, self._rate, self._joint_speed, deadline,
                           joint_samples=samples, keep_orientation=False, retimed_points=retimed_points,
                           frame_budget=frame_budget, guard=self._guard)
            plan = []
            previous = quaternion
            for point, values in zip(retimed_points, samples, strict=True):
                if time.monotonic() >= deadline:
                    raise PlanningTimeout("Flange IK exceeded the preflight time budget")
                _, rotation, _ = chain.forward(values)
                orientation = quaternion_from_matrix(rotation)
                if sum(a * b for a, b in zip(previous, orientation)) < 0:
                    orientation = -orientation
                previous = tuple(float(v) for v in orientation)
                plan.append(Waypoint(point, previous, tuple(float(v) for v in values)))
            return plan
        except PlanningTimeout as exc:
            raise MotionError("PLANNING_TIMEOUT", str(exc)) from exc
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
                chain.solve(target, None, seed, deadline)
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
        for other in CHANNELS:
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
            self._guard()
            joints = self._joint_feedback(names + tuple(stationary))
            feedback = self._motion_feedback(baseline, channel, stationary, joints, tracking)
            now = time.monotonic()
            if now >= deadline:
                raise MotionError(deadline_code, "Ran out of time waiting for the flange to track")
            actual_pose = getattr(feedback[0], channel)
            actual = _xyz(actual_pose)
            gap = math.dist(actual, waypoint.position)
            joint_gap = max(abs(positions[name] - joints[name]) for name in names)
            joint_limit = min(self._joint_speed / self._rate, MAX_JOINT_TRACKING_GAP_RAD)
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


def quaternion_from_matrix(matrix):
    """Extract a unit quaternion in ROS xyzw order, including near 180 degrees."""
    antisymmetric = matrix - matrix.T
    trace = matrix.trace()
    symmetric = np.empty((4, 4))
    symmetric[:3, :3] = matrix + matrix.T - np.eye(3) * trace
    symmetric[:3, 3] = symmetric[3, :3] = [
        antisymmetric[2, 1], antisymmetric[0, 2], antisymmetric[1, 0]]
    symmetric[3, 3] = trace
    return np.linalg.eigh(symmetric)[1][:, -1]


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


def reach_bound(side, joints):
    """Return (shoulder in base_link, max radius) for a fresh joint snapshot."""
    chain = _flange_model(side)
    shoulder_joint = f"{side}_shoulder_pitch_joint"
    point, rotation = np.zeros(3), np.eye(3)
    for index, (name, offset, origin_rotation, axis, _) in enumerate(chain):
        point += rotation @ offset
        if name == shoulder_joint:
            # The shoulder angle does not affect its origin. Sum the remaining
            # offsets to bound the distance from the shoulder to the flange.
            radius = sum(math.hypot(*link_offset) for _, link_offset, _, _, _ in chain[index + 1:])
            return tuple(map(float, point)), radius
        rotation = rotation @ origin_rotation
        if axis is not None:
            angle = joints[name]
            if not math.isfinite(angle):
                raise ValueError(f"Invalid joint position for {name}")
            rotation = rotation @ _rotation(axis, angle)
    raise ValueError(f"Q5 flange chain is missing {shoulder_joint}")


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
    def __init__(self, side, joints):
        self.chain = _flange_model(side)
        self.joints = dict(joints)
        self.names = tuple(name for name, _, _, _, limits in self.chain if limits is not None)
        self.initial = np.array([self.joints[name] for name in self.names], dtype=float)
        self.lower, self.upper, self.velocity = np.array(
            [limits for _, _, _, _, limits in self.chain if limits is not None]).T
        for name, _, _, axis, _ in self.chain:
            if axis is not None and not math.isfinite(self.joints[name]):
                raise ValueError(f"Invalid feedback for {name}")

    def _kinematic_state(self, values):
        angles = {**self.joints, **dict(zip(self.names, values))}
        point, axes, origins = np.zeros(3), [], []
        rotation = np.eye(3)
        for name, offset, origin_rotation, axis, limits in self.chain:
            point = point + rotation @ offset
            rotation = rotation @ origin_rotation
            if axis is not None:
                if limits is not None:
                    axes.append(rotation @ axis)
                    origins.append(point)
                rotation = rotation @ _rotation(axis, angles[name])
        return point, rotation, axes, origins

    def arm_points(self, values):
        """Return only the shoulder, elbow, wrist and flange for offline display."""
        flange, _, _, origins = self._kinematic_state(values)
        # Q5's seven movable arm joints run from shoulder pitch to wrist roll.
        return np.array([origins[0], origins[3], origins[-1], flange])

    def forward(self, values):
        point, rotation, axes, origins = self._kinematic_state(values)
        angular = np.asarray(axes)
        linear = np.cross(angular, point - np.asarray(origins))
        return point, rotation, np.vstack((linear.T, angular.T))

    def solve(self, target, orientation, seed, deadline, *, max_delta=None):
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
            point, rotation, jacobian = self.forward(values)
            error = point - target
            joint_bias = regularization @ (values - initial)
            if orientation is None:
                return np.r_[error, joint_bias], np.vstack((jacobian[:3], regularization))
            relative = rotation @ orientation.T
            angle = _rotation_angle(relative)
            angular = quaternion_from_matrix(relative)
            if angular[3] < 0:
                angular = -angular
            axis_norm = np.linalg.norm(angular[:3])
            rotation_error = angular[:3] * (angle / axis_norm) if axis_norm else np.zeros(3)
            return (np.r_[error, 0.25 * rotation_error, joint_bias],
                    np.vstack((jacobian[:3], 0.25 * jacobian[3:], regularization)))

        values = initial
        residual, jacobian = state(values)
        for _ in range(40):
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

        position_ok = np.linalg.norm(residual[:3]) <= IK_POSITION_TOLERANCE_M
        if position_ok and (orientation is None or np.linalg.norm(residual[3:6]) <= 0.00005):
            return values
        raise InvalidPath("Q5 flange IK did not converge within joint limits")


def checked_points(chain, start, quaternion, points, rate, joint_speed, deadline, *,
                   joint_samples=None, keep_orientation=True, diagnose=True,
                   retimed_points=None, frame_budget=None, guard=None):
    """Validate the path, optionally adding frames wherever the arm needs more time."""
    orientation = _quaternion_matrix(quaternion)
    point, rotation, _ = chain.forward(chain.initial)
    if np.linalg.norm(point - start) > 0.01 or _rotation_angle(orientation @ rotation.T) > 0.05:
        raise InvalidPath("Joint feedback/FK disagrees with the starting flange pose")
    if np.any(chain.initial < chain.lower) or np.any(chain.initial > chain.upper):
        raise InvalidPath("Starting joints are outside model limits")
    values = chain.initial
    step_budget = np.minimum(np.minimum(chain.velocity, joint_speed) / rate, 0.10)
    target_orientation = orientation if keep_orientation else None
    pending = deque(enumerate(points, 1))
    previous = start
    accepted = 0
    while pending:
        if frame_budget is not None and accepted + len(pending) > frame_budget:
            raise MotionError("ACTION_TIMEOUT", "Trajectory cannot fit within the remaining time at safe joint speeds")
        if guard is not None:
            guard()
        index, target = pending.popleft()
        try:
            new_values = chain.solve(target, target_orientation, values, deadline, max_delta=step_budget)
        except InvalidPath as exc:
            # Keep the same Cartesian segment and give its joints another frame.
            # Below the solver's position tolerance, subdivision adds no useful resolution.
            if retimed_points is not None and math.dist(previous, target) > 2 * IK_POSITION_TOLERANCE_M:
                midpoint = tuple((a + b) / 2 for a, b in zip(previous, target))
                pending.appendleft((index, target))
                pending.appendleft((index, midpoint))
                continue
            if not diagnose:
                raise UnsolvedWaypoint(index, len(points), values) from exc
            # A wider solve is diagnostic only. Its result is never published.
            try:
                chain.solve(target, target_orientation, values, deadline, max_delta=0.10)
            except InvalidPath:
                try:
                    chain.solve(target, target_orientation, values, deadline)
                except InvalidPath:
                    raise UnsolvedWaypoint(index, len(points), values) from exc
                raise WaypointJump(f"Joint step would jump at waypoint {index}/{len(points)}") from exc
            raise StepRateExceeded(f"Waypoint {index}/{len(points)} needs more time under joint-speed limits") from exc
        values = new_values
        previous = target
        accepted += 1
        if retimed_points is not None:
            retimed_points.append(target)
        if joint_samples is not None:
            joint_samples.append(values)


def make_plugin(config, namespace, executor, client):
    return Plugin(config, namespace, executor, client)
