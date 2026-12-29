"""TRON2 (+ RUA) VLA data collection contract constants and payload builders."""

from __future__ import annotations

import math
from typing import Any, Dict, List, Optional, Sequence, Tuple

TARGET_HZ = 15.0
DEPTH_WIDTH = 640
DEPTH_HEIGHT = 480
DEPTH_BYTES = DEPTH_HEIGHT * DEPTH_WIDTH * 2  # 614,400 bytes (<u2 mm)
MAX_SKEW_NS = 40_000_000  # 40 ms
MAX_SKEW_OUT_OF_TOL_RATIO = 0.02

GRIPPER_CONVENTION = "opening_0_closed_1_open"
DEPTH_MSG_FORMAT = "16UC1; compressedDepth zlib"
RGB_MSG_FORMAT = "jpeg"
ACTION_STATES_ID = "rua"

# Exact 18D joint order matching limx/tron2/arm_servo.py (loco_servo_arm) and VLA data contract.
EXPECTED_18D: Tuple[str, ...] = (
    "proximal_pitch_L_Joint",
    "proximal_roll_L_Joint",
    "proximal_yaw_L_Joint",
    "elbow_L_Joint",
    "wrist_yaw_L_Joint",
    "wrist_pitch_L_Joint",
    "wrist_roll_L_Joint",
    "left_gripper",
    "proximal_pitch_R_Joint",
    "proximal_roll_R_Joint",
    "proximal_yaw_R_Joint",
    "elbow_R_Joint",
    "wrist_yaw_R_Joint",
    "wrist_pitch_R_Joint",
    "wrist_roll_R_Joint",
    "right_gripper",
    "head_pitch_Joint",
    "head_yaw_Joint",
)

# Mapping from legacy Tron2_ros2.py joint names and current URDF names -> 16-axis SDK index.
JOINT_NAME_TO_16_INDEX: Dict[str, int] = {
    # Legacy Tron2_ros2.py names
    "abad_L_Joint": 0,
    "hip_L_Joint": 1,
    "yaw_L_Joint": 2,
    "knee_L_Joint": 3,
    "wrist_yaw_L_Joint": 4,
    "wrist_pitch_L_Joint": 5,
    "wrist_roll_L_Joint": 6,
    "abad_R_Joint": 7,
    "hip_R_Joint": 8,
    "yaw_R_Joint": 9,
    "knee_R_Joint": 10,
    "wrist_yaw_R_Joint": 11,
    "wrist_pitch_R_Joint": 12,
    "wrist_roll_R_Joint": 13,
    "head_pitch_Joint": 14,
    "head_yaw_Joint": 15,
    # Current URDF / loco_servo_arm names
    "proximal_pitch_L_Joint": 0,
    "proximal_roll_L_Joint": 1,
    "proximal_yaw_L_Joint": 2,
    "elbow_L_Joint": 3,
    "proximal_pitch_R_Joint": 7,
    "proximal_roll_R_Joint": 8,
    "proximal_yaw_R_Joint": 9,
    "elbow_R_Joint": 10,
}

TOPIC_HEAD_RGB = "/limx_tron2/camera"
TOPIC_LEFT_RGB = "/limx_tron2/camera_left"
TOPIC_RIGHT_RGB = "/limx_tron2/camera_right"
TOPIC_HEAD_DEPTH = "/limx_tron2/camera_depth"
TOPIC_LEFT_DEPTH = "/limx_tron2/camera_left_depth"
TOPIC_RIGHT_DEPTH = "/limx_tron2/camera_right_depth"
TOPIC_STATE_JOINTS = f"/limx_tron2/action_states_{ACTION_STATES_ID}/state/joints"
TOPIC_ACTION_JOINTS = f"/limx_tron2/action_states_{ACTION_STATES_ID}/action/joints"
TOPIC_STATE_EEF = f"/limx_tron2/action_states_{ACTION_STATES_ID}/state/eef"
TOPIC_ACTION_EEF = f"/limx_tron2/action_states_{ACTION_STATES_ID}/action/eef"

CAMERA_TOPIC_MAP: Dict[str, Tuple[str, str]] = {
    "head": (TOPIC_HEAD_RGB, TOPIC_HEAD_DEPTH),
    "left_wrist": (TOPIC_LEFT_RGB, TOPIC_LEFT_DEPTH),
    "right_wrist": (TOPIC_RIGHT_RGB, TOPIC_RIGHT_DEPTH),
}

CAMERA_FRAME_IDS: Dict[str, Tuple[str, str]] = {
    "head": ("tron2_head_camera", "top_depth_optical_frame"),
    "left_wrist": ("tron2_left_wrist_camera", "left_depth_optical_frame"),
    "right_wrist": ("tron2_right_wrist_camera", "right_depth_optical_frame"),
}

SYNC_PAIRS: Tuple[Tuple[str, str], ...] = (
    (TOPIC_HEAD_RGB, TOPIC_HEAD_DEPTH),
    (TOPIC_LEFT_RGB, TOPIC_LEFT_DEPTH),
    (TOPIC_RIGHT_RGB, TOPIC_RIGHT_DEPTH),
)

RECORD_TOPICS: Tuple[Dict[str, Any], ...] = (
    {
        "topic": TOPIC_HEAD_RGB,
        "label": "头部 RGB",
        "ros_type": "sensor_msgs/msg/CompressedImage",
        "format": "image/jpeg",
        "category": "rgb",
        "camera": "head",
    },
    {
        "topic": TOPIC_LEFT_RGB,
        "label": "左腕 RGB",
        "ros_type": "sensor_msgs/msg/CompressedImage",
        "format": "image/jpeg",
        "category": "rgb",
        "camera": "left_wrist",
    },
    {
        "topic": TOPIC_RIGHT_RGB,
        "label": "右腕 RGB",
        "ros_type": "sensor_msgs/msg/CompressedImage",
        "format": "image/jpeg",
        "category": "rgb",
        "camera": "right_wrist",
    },
    {
        "topic": TOPIC_HEAD_DEPTH,
        "label": "头部深度",
        "ros_type": "sensor_msgs/msg/CompressedImage",
        "format": "image/depth-zlib",
        "category": "depth",
        "camera": "head",
    },
    {
        "topic": TOPIC_LEFT_DEPTH,
        "label": "左腕深度",
        "ros_type": "sensor_msgs/msg/CompressedImage",
        "format": "image/depth-zlib",
        "category": "depth",
        "camera": "left_wrist",
    },
    {
        "topic": TOPIC_RIGHT_DEPTH,
        "label": "右腕深度",
        "ros_type": "sensor_msgs/msg/CompressedImage",
        "format": "image/depth-zlib",
        "category": "depth",
        "camera": "right_wrist",
    },
    {
        "topic": TOPIC_STATE_JOINTS,
        "label": "18D 关节状态",
        "ros_type": "std_msgs/msg/String",
        "format": "state/joint",
        "category": "state",
        "camera": None,
    },
    {
        "topic": TOPIC_ACTION_JOINTS,
        "label": "18D 关节目标",
        "ros_type": "std_msgs/msg/String",
        "format": "control/joint",
        "category": "action",
        "camera": None,
    },
    {
        "topic": TOPIC_STATE_EEF,
        "label": "双臂末端状态",
        "ros_type": "std_msgs/msg/String",
        "format": "state/eef",
        "category": "state",
        "camera": None,
    },
    {
        "topic": TOPIC_ACTION_EEF,
        "label": "双臂末端目标",
        "ros_type": "std_msgs/msg/String",
        "format": "control/eef_pose",
        "category": "action",
        "camera": None,
    },
)

DEFAULT_OFFERED_QOS_YAML = (
    "- history: 1\n"
    "  depth: 1\n"
    "  reliability: 2\n"
    "  durability: 2\n"
    "  deadline:\n"
    "    sec: 9223372036\n"
    "    nsec: 854775807\n"
    "  lifespan:\n"
    "    sec: 9223372036\n"
    "    nsec: 854775807\n"
    "  liveliness: 1\n"
    "  liveliness_lease_duration:\n"
    "    sec: 9223372036\n"
    "    nsec: 854775807\n"
    "  avoid_ros_namespace_conventions: false\n"
)


def clamp_gripper_norm(val: float) -> float:
    if not isinstance(val, (int, float)) or isinstance(val, bool) or not math.isfinite(val):
        return 0.0
    return max(0.0, min(1.0, float(val)))


def raw_gripper_to_norm(raw_0_100: float) -> float:
    """Convert TRON2 raw gripper opening (0..100) to normalized [0, 1] (opening_0_closed_1_open)."""
    return clamp_gripper_norm(float(raw_0_100) / 100.0)


def reorder_ros_joints_to_16(
    names: Optional[Sequence[str]],
    values: Optional[Sequence[float]],
) -> Optional[List[float]]:
    """Map ROS2 JointState (legacy Tron2_ros2.py or URDF names) into canonical 16-axis SDK order."""
    if not values or len(values) < 16:
        return None
    if not names or len(names) < 16:
        out = [float(v) for v in values[:16]]
        return out if all(math.isfinite(v) for v in out) else None

    mapped: List[Optional[float]] = [None] * 16
    for nm, val in zip(names, values):
        idx = JOINT_NAME_TO_16_INDEX.get(str(nm))
        if idx is not None and math.isfinite(float(val)):
            mapped[idx] = float(val)
    if all(v is not None for v in mapped):
        return [float(v) for v in mapped]  # type: ignore[arg-type]

    # Positional fallback if firmware uses custom names while preserving 16-axis SDK layout.
    out = [float(v) for v in values[:16]]
    return out if all(math.isfinite(v) for v in out) else None


def assemble_18d(
    q16: Sequence[float],
    left_gripper_norm: float,
    right_gripper_norm: float,
) -> List[float]:
    """Assemble 18D vector in exact EXPECTED_18D order (L7, L_grip, R7, R_grip, Head2)."""
    if len(q16) < 16:
        raise ValueError(f"Expected 16 body joint values, got {len(q16)}")
    vals = [
        *[float(v) for v in q16[:7]],
        clamp_gripper_norm(left_gripper_norm),
        *[float(v) for v in q16[7:14]],
        clamp_gripper_norm(right_gripper_norm),
        float(q16[14]),
        float(q16[15]),
    ]
    if not all(math.isfinite(v) for v in vals):
        raise ValueError("Non-finite value in 18D joint vector")
    return vals


def normalize_pose_xyzw(pose: Sequence[float]) -> List[float]:
    """Validate and normalize [x, y, z, qx, qy, qz, qw] pose."""
    if len(pose) != 7 or not all(
        isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v) for v in pose
    ):
        raise ValueError("Invalid 7D EEF pose")
    qx, qy, qz, qw = (float(pose[3]), float(pose[4]), float(pose[5]), float(pose[6]))
    norm = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    if norm <= 1e-9:
        qx, qy, qz, qw = 0.0, 0.0, 0.0, 1.0
    else:
        qx, qy, qz, qw = qx / norm, qy / norm, qz / norm, qw / norm
    return [float(pose[0]), float(pose[1]), float(pose[2]), qx, qy, qz, qw]


def build_camera_info_entry(
    topic_spec: Dict[str, Any],
    bridge_cam_meta: Optional[Dict[str, Any]],
) -> Dict[str, Any]:
    """Build motus.camera/1 camera_info dictionary for manifest.json."""
    cam_name = str(topic_spec["camera"])
    is_depth = topic_spec["category"] == "depth"
    meta = bridge_cam_meta or {}
    rgb_i = meta.get("rgb_intrinsics")
    dep_i = meta.get("depth_intrinsics")
    ext = meta.get("depth_to_color")

    if not is_depth:
        return {
            "schema": "motus.camera/1",
            "topic": topic_spec["topic"],
            "id": f"limx/tron2/{cam_name}_rgb",
            "format": "image/jpeg",
            "width": rgb_i.get("width") if isinstance(rgb_i, dict) else None,
            "height": rgb_i.get("height") if isinstance(rgb_i, dict) else None,
            "distortion_model": (rgb_i.get("distortion_model") if isinstance(rgb_i, dict) else None) or "unknown",
            "D": rgb_i.get("D") if isinstance(rgb_i, dict) else None,
            "K": rgb_i.get("K") if isinstance(rgb_i, dict) else None,
            "source": "tron2_realsense_10.192.1.4" if isinstance(rgb_i, dict) else "unknown",
            "pipeline": ["tron4_readonly_bridge", "rua/recorder"],
            "vendor": {
                "serial_number": meta.get("serial_number"),
                "frame_id": CAMERA_FRAME_IDS[cam_name][0],
                "native_frame_id": rgb_i.get("frame_id") if isinstance(rgb_i, dict) else None,
            },
        }

    return {
        "schema": "motus.camera/1",
        "topic": topic_spec["topic"],
        "id": f"limx/tron2/{cam_name}_depth",
        "format": "image/depth-zlib",
        "width": DEPTH_WIDTH,
        "height": DEPTH_HEIGHT,
        "distortion_model": (dep_i.get("distortion_model") if isinstance(dep_i, dict) else None) or "unknown",
        "D": dep_i.get("D") if isinstance(dep_i, dict) else None,
        "K": dep_i.get("K") if isinstance(dep_i, dict) else None,
        "depth_aligned_to_rgb": False,
        "depth_scale_m": 0.001,
        "depth_unit": "mm",
        "invalid_depth_values": [0, 65535],
        "rgb_intrinsics": rgb_i if isinstance(rgb_i, dict) else None,
        "depth_intrinsics": dep_i if isinstance(dep_i, dict) else None,
        "extrinsics": {"depth_to_color": ext} if isinstance(ext, dict) else None,
        "depth_to_color": ext if isinstance(ext, dict) else None,
        "source": "tron2_realsense_10.192.1.4" if isinstance(dep_i, dict) else "unknown",
        "pipeline": ["tron4_readonly_bridge", "rua/recorder"],
        "vendor": {
            "serial_number": meta.get("serial_number"),
            "frame_id": CAMERA_FRAME_IDS[cam_name][1],
        },
    }


def build_state_joints_doc(
    *,
    stamp_ms: int,
    values_18: List[float],
    velocities_18: Optional[List[float]],
    efforts_18: Optional[List[float]],
    telemetry_source: str,
    motion_active: bool,
    phase: str,
) -> Dict[str, Any]:
    doc: Dict[str, Any] = {
        "schema": "motus.control/1",
        "kind": "joint_state",
        "stamp_ms": int(stamp_ms),
        "dof": 18,
        "joint_names": list(EXPECTED_18D),
        "values": values_18,
        "gripper_convention": GRIPPER_CONVENTION,
        "telemetry_source": telemetry_source,
        "motion_active": bool(motion_active),
        "phase": str(phase),
    }
    if velocities_18 is not None and len(velocities_18) == 18:
        doc["velocities"] = velocities_18
    if efforts_18 is not None and len(efforts_18) == 18:
        doc["efforts"] = efforts_18
    return doc


def build_action_joints_doc(
    *,
    seq: int,
    stamp_ms: int,
    obs_stamp_ms: int,
    values_18: List[float],
    action_source: str,
    telemetry_source: str,
    motion_active: bool,
    phase: str,
) -> Dict[str, Any]:
    names = list(EXPECTED_18D)
    return {
        "schema": "motus.control/1",
        "mode": "joint_position",
        "seq": int(seq),
        "stamp_ms": int(stamp_ms),
        "obs_stamp_ms": int(obs_stamp_ms),
        "ttl_ms": 500,
        "source": "tron2.action_states",
        "action_source": str(action_source),
        "telemetry_source": telemetry_source,
        "priority": 50,
        "dof": 18,
        "joint_names": names,
        "names": names,
        "values": values_18,
        "gripper_convention": GRIPPER_CONVENTION,
        "motion_active": bool(motion_active),
        "phase": str(phase),
    }


def build_state_eef_doc(
    *,
    stamp_ms: int,
    left_pose: List[float],
    left_gripper: float,
    right_pose: List[float],
    right_gripper: float,
    telemetry_source: str,
    motion_active: bool,
    phase: str,
) -> Dict[str, Any]:
    return {
        "schema": "motus.eef/1",
        "kind": "eef_state",
        "stamp_ms": int(stamp_ms),
        "frame": "base_Link",
        "left": {
            "tcp_frame": "MoveP_left_TCP",
            "pose": normalize_pose_xyzw(left_pose),
            "gripper": clamp_gripper_norm(left_gripper),
        },
        "right": {
            "tcp_frame": "MoveP_right_TCP",
            "pose": normalize_pose_xyzw(right_pose),
            "gripper": clamp_gripper_norm(right_gripper),
        },
        "gripper_convention": GRIPPER_CONVENTION,
        "telemetry_source": telemetry_source,
        "motion_active": bool(motion_active),
        "phase": str(phase),
    }


def build_action_eef_doc(
    *,
    seq: int,
    stamp_ms: int,
    obs_stamp_ms: int,
    left_pose: List[float],
    left_gripper: float,
    right_pose: List[float],
    right_gripper: float,
    action_source: str,
    telemetry_source: str,
    motion_active: bool,
    phase: str,
) -> Dict[str, Any]:
    return {
        "schema": "motus.eef/1",
        "kind": "eef_action",
        "seq": int(seq),
        "stamp_ms": int(stamp_ms),
        "obs_stamp_ms": int(obs_stamp_ms),
        "frame": "base_Link",
        "action_source": str(action_source),
        "left": {
            "tcp_frame": "MoveP_left_TCP",
            "pose": normalize_pose_xyzw(left_pose),
            "gripper": clamp_gripper_norm(left_gripper),
        },
        "right": {
            "tcp_frame": "MoveP_right_TCP",
            "pose": normalize_pose_xyzw(right_pose),
            "gripper": clamp_gripper_norm(right_gripper),
        },
        "gripper_convention": GRIPPER_CONVENTION,
        "telemetry_source": telemetry_source,
        "motion_active": bool(motion_active),
        "phase": str(phase),
    }
