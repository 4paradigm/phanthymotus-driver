"""Hardware constants, joint limits, coordinate conventions, and default poses for LimX TRON2."""

from __future__ import annotations

import math
from typing import Dict, Tuple

# Joint metadata matching TRON2 DACH SDK order: left 7, right 7, head 2 (pitch, yaw).
LEFT_ARM_JOINTS: Tuple[str, ...] = (
    "proximal_pitch_L_Joint",
    "proximal_roll_L_Joint",
    "proximal_yaw_L_Joint",
    "elbow_L_Joint",
    "wrist_yaw_L_Joint",
    "wrist_pitch_L_Joint",
    "wrist_roll_L_Joint",
)

RIGHT_ARM_JOINTS: Tuple[str, ...] = (
    "proximal_pitch_R_Joint",
    "proximal_roll_R_Joint",
    "proximal_yaw_R_Joint",
    "elbow_R_Joint",
    "wrist_yaw_R_Joint",
    "wrist_pitch_R_Joint",
    "wrist_roll_R_Joint",
)

HEAD_JOINTS: Tuple[str, ...] = ("head_pitch_Joint", "head_yaw_Joint")

ARM_JOINT_NAMES: Tuple[str, ...] = LEFT_ARM_JOINTS + RIGHT_ARM_JOINTS
ALL_JOINT_NAMES: Tuple[str, ...] = ARM_JOINT_NAMES + HEAD_JOINTS

ARM_JOINT_LABELS_ZH: Tuple[str, ...] = (
    "J1 肩俯仰",
    "J2 肩滚转",
    "J3 肩偏航",
    "J4 肘关节",
    "J5 腕偏航",
    "J6 腕俯仰",
    "J7 腕滚转",
)

# LimX SDK 3.6.1 arm joint limits (radians): left 7 then right 7.
ARM_LOWER_RAD: Tuple[float, ...] = (
    -3.1416, -0.2618, -3.6652, -2.6180, -1.7453, -0.7854, -1.5708,
    -3.1416, -3.1940, -1.4835, -2.6180, -1.3963, -0.7854, -1.5708,
)
ARM_UPPER_RAD: Tuple[float, ...] = (
    2.6005, 3.1940, 1.4835, 0.2618, 1.3963, 0.7854, 1.5708,
    2.6005, 0.2618, 3.6652, 0.2618, 1.7453, 0.7854, 1.5708,
)
ARM_LOWER_DEG: Tuple[float, ...] = tuple(round(math.degrees(v), 2) for v in ARM_LOWER_RAD)
ARM_UPPER_DEG: Tuple[float, ...] = tuple(round(math.degrees(v), 2) for v in ARM_UPPER_RAD)

# LimX SDK 3.6.3 MoveP workspace bounds in base_Link (metres): +X forward, +Y left, +Z up.
MOVE_P_BOUNDS_M: Dict[str, Tuple[Tuple[float, float], Tuple[float, float], Tuple[float, float]]] = {
    "left": ((0.250, 0.732), (-0.213, 0.900), (-0.673, 0.500)),
    "right": ((0.250, 0.732), (-0.900, 0.213), (-0.673, 0.500)),
}

BASE_FRAME = "base_Link"
TCP_FRAMES = {"left": "MoveP_left_TCP", "right": "MoveP_right_TCP"}

# Head coordinate convention:
# - User pitch_deg: positive UP, negative DOWN; range [-60, 45] deg.
# - User yaw_deg: positive robot LEFT, negative robot RIGHT; range [-88, 88] deg.
# - Vendor pitch rad is inverted (positive DOWN, [-45, 60] deg).
HEAD_COORDINATE_CONVENTION = "pitch_up_positive_yaw_robot_left_positive"
HEAD_PITCH_DEG_LIMITS: Tuple[float, float] = (-60.0, 45.0)
HEAD_YAW_DEG_LIMITS: Tuple[float, float] = (-88.0, 88.0)
HEAD_VENDOR_RAD_LIMITS: Tuple[Tuple[float, float], Tuple[float, float]] = (
    (math.radians(-45.0), math.radians(60.0)),
    (-math.pi / 2.0, math.pi / 2.0),
)

# Gripper nominal mapping: 0..85 mm <-> 0..94 raw.
GRIPPER_MAX_OPENING_MM = 85.0
GRIPPER_MAX_RAW = 94.0
GRIPPER_MAX_OPENING_M = GRIPPER_MAX_OPENING_MM / 1000.0

# User-specified default poses.
DEFAULT_HEAD_PITCH_DEG = -50.0
DEFAULT_HEAD_YAW_DEG = 0.0

DEFAULT_LEFT_ARM_DEG: Tuple[float, ...] = (-40.0, 60.0, -60.0, -60.0, 30.0, -30.0, -30.0)
DEFAULT_RIGHT_ARM_DEG: Tuple[float, ...] = (-40.0, -60.0, 60.0, -60.0, -30.0, -30.0, 30.0)
DEFAULT_BOTH_ARMS_DEG: Tuple[float, ...] = DEFAULT_LEFT_ARM_DEG + DEFAULT_RIGHT_ARM_DEG

DEFAULT_GRIPPER_OPENING_MM = 0.0
DEFAULT_GRIPPER_SPEED = 30
DEFAULT_GRIPPER_FORCE = 30

# Cameras ordered left_wrist | head | right_wrist.
CAMERA_ORDER: Tuple[str, ...] = ("left_wrist", "head", "right_wrist")
CAMERA_TOPICS: Dict[str, str] = {
    "left_wrist": "/camera/left/color/image_rect_raw/compressed",
    "head": "/camera/top/color/image_raw/compressed",
    "right_wrist": "/camera/right/color/image_rect_raw/compressed",
}
CAMERA_LABELS: Dict[str, str] = {
    "left_wrist": "左腕相机",
    "head": "头部相机",
    "right_wrist": "右腕相机",
}

STATUS_FIELDS: Tuple[str, ...] = (
    "imu",
    "camera",
    "motor",
    "sw_version",
    "status",
    "tele_operation",
    "working_mode",
    "working_mode_valid",
    "collision_enable",
    "collision_enable_valid",
    "compliant_enable",
    "compliant_enable_valid",
)


def gripper_mm_to_raw(opening_mm: float) -> float:
    return round(float(opening_mm) * GRIPPER_MAX_RAW / GRIPPER_MAX_OPENING_MM, 6)


def gripper_raw_to_mm(raw: float) -> float:
    return round(float(raw) * GRIPPER_MAX_OPENING_MM / GRIPPER_MAX_RAW, 2)


def head_vendor_rad_to_user_deg(vendor_pitch_rad: float, vendor_yaw_rad: float) -> Tuple[float, float]:
    """Convert TRON2 joint_state[14,15] (pitch down+, yaw left+) to user degrees (pitch up+, yaw left+)."""
    return (-math.degrees(vendor_pitch_rad), math.degrees(vendor_yaw_rad))


def head_user_deg_to_vendor_rad(pitch_deg: float, yaw_deg: float) -> Tuple[float, float]:
    """Convert user degrees (pitch up+, yaw left+) to TRON2 vendor radians (pitch down+, yaw left+)."""
    return (math.radians(-pitch_deg), math.radians(yaw_deg))
