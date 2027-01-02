"""Synchronized 7-DOF arm motion and Cartesian palm-pose card for RobotEra Q5.

Bridges the gap between single-joint ``arm_control`` (0.033 rad/s one axis at a
time) and fixed social ``arm_gesture`` presets so Q5 can smoothly reach,
approach, and lift tabletop objects such as mineral water bottles:

  - ``tabletop_ready``: moves the chosen arm to an upright horizontal
    ``side_grasp`` pre-grasp pose in front of the torso without swinging into a
    nearby table.
  - ``move_eef``: solves URDF inverse kinematics and plans a pre-validated
    straight-line 3D Cartesian path for ``*_hand_palm_link`` in ``torso``
    (``waist_yaw_link``), ``base`` (``base_link``), or ``camera``
    (``head_rs_link``) coordinates.
  - ``move_relative``: straight-line Cartesian translation ``(dx_m, dy_m, dz_m)``
    from the live palm pose while holding palm orientation level — ideal for
    linear forward approach into a bottle and vertical lift off the table.
  - ``move_joints``: synchronized 7-DOF quintic joint-angle motion in degrees
    (omitted joints keep their current angles).
  - ``reset``: returns the selected arm(s) smoothly to a safe front rest pose.
  - ``info``: reports live 3D palm and head-camera poses via forward kinematics.
"""

from __future__ import annotations

import math
import threading
import time
import uuid

import numpy as np

from body_command import get_router as _get_body_router
from control_contract import q5_active_status, q5_ensure_active, q5_is_control_ready
from joint_limits import JOINT_LIMITS, limits_for
from q5_acp import notify as _acp_notify
from q5_kinematics import (
    ARM_JOINTS_BY_SIDE,
    LEFT_ARM_JOINTS,
    LEG_WAIST_JOINTS,
    NECK_JOINTS,
    PALM_LINKS,
    RIGHT_ARM_JOINTS,
    KinematicsError,
    get_kinematics,
    rot_rpy,
)

try:
    from rclpy.node import Node

    _HAS_ROS2 = True
except Exception:
    Node = None
    _HAS_ROS2 = False

CARD = "arm_move"
TYPE = "actuator"
ALL_ARM_JOINTS = LEFT_ARM_JOINTS + RIGHT_ARM_JOINTS
ARM_SIDES = ("right", "left")
RESET_SIDES = ("right", "left", "both")
COORD_FRAMES = ("torso", "base", "camera")
GRASP_POSES = ("side_grasp", "keep_current", "custom_rpy")
SPEED_RADPS = {
    "slow": 0.18,
    "normal": 0.30,
    "fast": 0.45,
}

# Safe front resting pose (degrees) and tabletop pre-grasp target in torso frame (meters).
SAFE_REST_DEG = {
    "left": (-25.0, 10.0, 0.0, -25.0, 0.0, 0.0, 0.0),
    "right": (-25.0, -10.0, 0.0, -25.0, 0.0, 0.0, 0.0),
}
TABLETOP_READY_TORSO_M = {
    "left": (0.32, 0.18, -0.10),
    "right": (0.32, -0.18, -0.10),
}

JOINT_FIELD_SPECS = (
    ("shoulder_pitch_deg", 0, "肩俯仰 (°)"),
    ("shoulder_roll_deg", 1, "肩横滚 (°)"),
    ("arm_yaw_deg", 2, "上臂偏航 (°)"),
    ("elbow_pitch_deg", 3, "肘俯仰 (°)"),
    ("elbow_yaw_deg", 4, "肘偏航 (°)"),
    ("wrist_pitch_deg", 5, "腕俯仰 (°)"),
    ("wrist_roll_deg", 6, "腕横滚 (°)"),
)

_QUINTIC_PEAK_SLOPE = 1.875
_MIN_SCALED_TOL_RAD = 0.020
_SCALED_TOL_RATIO = 0.35

DESC = (
    "Q5 单臂七轴同步平滑运动与末端三维笛卡尔位姿控制：支持桌面抓水瓶侧抓预备位（tabletop_ready）、"
    "末端三维坐标直线逆解（move_eef，支持躯干/底盘/头部相机坐标系）、末端直线相对前推与上提（move_relative）、"
    "七轴同步角度设置（move_joints）及实时手掌三维坐标查询（info）。"
)


def _failure(code: str, message: str, **details) -> dict:
    return {"ok": False, "code": code, "message": message, "details": details}


def _finite_number(value, field: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"{field} must be a number")
    out = float(value)
    if not math.isfinite(out):
        raise ValueError(f"{field} must be finite")
    return out


def _quintic(u: float) -> float:
    u = max(0.0, min(1.0, u))
    return u * u * u * (10.0 + u * (-15.0 + 6.0 * u))


def _effective_settle_tol(base_tol_rad: float, total_delta_rad: float) -> float:
    if total_delta_rad > 1e-6:
        return min(base_tol_rad, max(_MIN_SCALED_TOL_RAD, _SCALED_TOL_RATIO * total_delta_rad))
    return base_tol_rad


def _validate_joint_dict(pose: dict[str, float], margin_rad: float) -> list[str]:
    violations = []
    for joint, target in pose.items():
        if not math.isfinite(target):
            violations.append(f"{joint}: non-finite target")
            continue
        lim = JOINT_LIMITS.get(joint)
        if lim is None:
            violations.append(f"{joint}: missing URDF limit")
            continue
        lo, hi = lim[0] + margin_rad, lim[1] - margin_rad
        if target < lo - 1e-6 or target > hi + 1e-6:
            violations.append(
                f"{joint}: {math.degrees(target):.1f}deg outside "
                f"[{math.degrees(lo):.1f}, {math.degrees(hi):.1f}]deg"
            )
    return violations


class Plugin:
    """Guarded 7-DOF synchronized and Cartesian arm-motion card for Q5."""

    def __init__(
        self,
        plugin_config: dict,
        namespace: str,
        executor,
        client,
        *,
        gate_http_responses: bool = False,
    ):
        del namespace
        self._client = client
        self._router = _get_body_router(client, executor)
        self._kin = get_kinematics()
        self._gate_http_responses = bool(gate_http_responses)

        self._node = None
        self._activate_client = None
        if _HAS_ROS2 and executor is not None:
            try:
                self._node = Node(f"q5_{CARD}")
                executor.add_node(self._node)
            except Exception:
                self._node = None

        self._max_step = _finite_number(plugin_config.get("max_step_rad", 0.030), "max_step_rad")
        self._rate = _finite_number(plugin_config.get("publish_rate_hz", 20.0), "publish_rate_hz")
        self._hold_repetitions = int(plugin_config.get("hold_repetitions", 3))
        self._limit_margin = _finite_number(plugin_config.get("limit_margin_rad", 0.015), "limit_margin_rad")
        self._settle_tol = _finite_number(plugin_config.get("settle_tolerance_rad", 0.045), "settle_tolerance_rad")
        self._settle_timeout = _finite_number(plugin_config.get("settle_timeout_s", 1.5), "settle_timeout_s")
        self._max_relative_m = _finite_number(plugin_config.get("max_relative_step_m", 0.35), "max_relative_step_m")
        self._response_gate_timeout_s = _finite_number(
            plugin_config.get("response_gate_timeout_s", 2.0), "response_gate_timeout_s"
        )

        if min(self._max_step, self._rate, self._settle_tol, self._settle_timeout, self._max_relative_m) <= 0.0:
            raise ValueError("arm_move limits, rate, and settle parameters must be positive")
        if self._hold_repetitions < 1 or self._limit_margin < 0.0:
            raise ValueError("arm_move hold_repetitions >= 1 and limit_margin_rad >= 0 required")

        self._lock = threading.Lock()
        self._activating = False
        self._stop_event: threading.Event | None = None
        self._motion_thread: threading.Thread | None = None
        self._status: dict = {
            "state": "idle",
            "action": None,
            "updated_at_ms": int(time.time() * 1000),
        }
        self._response_gates_lock = threading.Lock()
        self._response_gates: dict[str, threading.Event] = {}

    def get_tool(self) -> dict:
        joint_props = {}
        for field, idx, label in JOINT_FIELD_SPECS:
            l_lim = JOINT_LIMITS[LEFT_ARM_JOINTS[idx]]
            r_lim = JOINT_LIMITS[RIGHT_ARM_JOINTS[idx]]
            min_deg = round(math.degrees(min(l_lim[0], r_lim[0])), 1)
            max_deg = round(math.degrees(max(l_lim[1], r_lim[1])), 1)
            joint_props[field] = {
                "type": "number",
                "title": label,
                "minimum": min_deg,
                "maximum": max_deg,
                "description": f"{label}目标角度（省略则保持该关节当前角度）。",
            }

        return {
            "name": CARD,
            "type": TYPE,
            "multiInstance": False,
            "description": DESC,
            "inputSchema": {
                "type": "object",
                "properties": {
                    "action": {
                        "type": "string",
                        "enum": [
                            "start",
                            "tabletop_ready",
                            "move_eef",
                            "move_relative",
                            "move_joints",
                            "reset",
                            "cancel",
                            "info",
                        ],
                        "oneOf": [
                            {"const": "start", "title": "检查连接状态"},
                            {"const": "tabletop_ready", "title": "桌面抓水侧抓预备位"},
                            {"const": "move_eef", "title": "末端移动到三维坐标 (IK)"},
                            {"const": "move_relative", "title": "末端直线相对平移（前推/上提）"},
                            {"const": "move_joints", "title": "七轴同步关节角控制 (°)"},
                            {"const": "reset", "title": "安全收臂归位"},
                            {"const": "cancel", "title": "取消并保持当前位置"},
                            {"const": "info", "title": "查看状态与手掌实时三维坐标"},
                        ],
                    },
                    "side": {
                        "type": "string",
                        "title": "执行手臂",
                        "enum": list(RESET_SIDES),
                        "oneOf": [
                            {"const": "right", "title": "右臂"},
                            {"const": "left", "title": "左臂"},
                            {"const": "both", "title": "双臂（仅 reset 归位支持）"},
                        ],
                        "default": "right",
                        "description": "执行手臂（默认右臂 right；both 仅用于 reset 安全归位）。",
                    },
                    "frame": {
                        "type": "string",
                        "title": "参考坐标系",
                        "enum": list(COORD_FRAMES),
                        "oneOf": [
                            {"const": "torso", "title": "躯干系 waist_yaw_link（+X前 +Y左 +Z上）"},
                            {"const": "base", "title": "底盘系 base_link（+X前 +Y左 +Z离地高度）"},
                            {"const": "camera", "title": "头部相机系 head_rs_link（+X前深度 +Y左 +Z上）"},
                        ],
                        "default": "torso",
                        "description": "三维坐标所在的参考系，统一遵循右手系（+X前、+Y左、+Z上）。",
                    },
                    "x_m": {
                        "type": "number",
                        "title": "目标 X (m，前方)",
                        "minimum": -0.20,
                        "maximum": 0.75,
                        "default": 0.38,
                        "description": "手掌中心在所选坐标系下的 X 坐标（米，正值为前方）。",
                    },
                    "y_m": {
                        "type": "number",
                        "title": "目标 Y (m，左正右负)",
                        "minimum": -0.65,
                        "maximum": 0.65,
                        "default": -0.18,
                        "description": "手掌中心 Y 坐标（米，左正右负；右臂甜点区约 -0.25 ~ -0.12）。",
                    },
                    "z_m": {
                        "type": "number",
                        "title": "目标 Z (m，上下)",
                        "minimum": -0.50,
                        "maximum": 1.50,
                        "default": -0.10,
                        "description": "手掌中心 Z 坐标（米；torso 系桌面高度约 -0.18 ~ +0.05，base 系离地约 0.70 ~ 1.05）。",
                    },
                    "dx_m": {
                        "type": "number",
                        "title": "相对前移 dx (m)",
                        "minimum": -0.35,
                        "maximum": 0.35,
                        "default": 0.0,
                        "description": "相对当前手掌位置的 X 位移（米，正=向前推进，负=向后撤回）。",
                    },
                    "dy_m": {
                        "type": "number",
                        "title": "相对左移 dy (m)",
                        "minimum": -0.35,
                        "maximum": 0.35,
                        "default": 0.0,
                        "description": "相对当前手掌位置的 Y 位移（米，正=向左，负=向右）。",
                    },
                    "dz_m": {
                        "type": "number",
                        "title": "相对上提 dz (m)",
                        "minimum": -0.35,
                        "maximum": 0.35,
                        "default": 0.0,
                        "description": "相对当前手掌位置的 Z 位移（米，正=竖直向上提起水瓶，负=向下放回桌面）。",
                    },
                    "grasp_pose": {
                        "type": "string",
                        "title": "手掌姿态约束",
                        "enum": list(GRASP_POSES),
                        "oneOf": [
                            {"const": "side_grasp", "title": "水平侧抓立瓶（拇指朝上、虎口朝前）"},
                            {"const": "keep_current", "title": "保持当前手掌朝向（平移不歪腕）"},
                            {"const": "custom_rpy", "title": "自定义欧拉角 (roll/pitch/yaw)"},
                        ],
                        "default": "side_grasp",
                        "description": "move_eef 默认 side_grasp 水平侧抓；move_relative 默认保持当前姿态平移。",
                    },
                    "approach_yaw_deg": {
                        "type": "number",
                        "title": "水平接近偏角 (°)",
                        "minimum": -45.0,
                        "maximum": 45.0,
                        "default": 0.0,
                        "description": "side_grasp 模式下手掌在水平面内的偏航微调角（度，默认 0° 正前方）。",
                    },
                    "roll_deg": {"type": "number", "title": "自定义 Roll (°)", "minimum": -180.0, "maximum": 180.0, "default": 0.0},
                    "pitch_deg": {"type": "number", "title": "自定义 Pitch (°)", "minimum": -180.0, "maximum": 180.0, "default": 0.0},
                    "yaw_deg": {"type": "number", "title": "自定义 Yaw (°)", "minimum": -180.0, "maximum": 180.0, "default": 0.0},
                    "speed": {
                        "type": "string",
                        "title": "运动速度",
                        "enum": list(SPEED_RADPS),
                        "oneOf": [
                            {"const": "slow", "title": "慢速（精细贴瓶/提重物）"},
                            {"const": "normal", "title": "标准"},
                            {"const": "fast", "title": "较快"},
                        ],
                        "default": "normal",
                        "description": "关节与末端插补速度档位，默认 normal。",
                    },
                    **joint_props,
                },
                "required": ["action"],
                "additionalProperties": False,
                "x-action-params": {
                    "start": {"params": [], "description": "检查 ROS 连接与安全门禁。"},
                    "tabletop_ready": {
                        "params": ["side", "speed"],
                        "description": "将选定手臂平滑摆到胸前桌面侧抓预备位（手掌竖直立起、拇指朝上）。",
                    },
                    "move_eef": {
                        "params": ["side", "frame", "x_m", "y_m", "z_m", "grasp_pose", "approach_yaw_deg", "speed"],
                        "description": "按三维坐标直线移动手掌中心（*_hand_palm_link），先做全路径逆解与限位预检再执行。",
                    },
                    "move_relative": {
                        "params": ["side", "frame", "dx_m", "dy_m", "dz_m", "speed"],
                        "description": "保持手掌水平不倾斜，沿直线相对前推贴瓶（dx_m>0）或竖直上提水瓶（dz_m>0）。",
                    },
                    "move_joints": {
                        "params": ["side", *[f for f, _, _ in JOINT_FIELD_SPECS], "speed"],
                        "description": "同时设置单臂最多 7 个关节角度（度），省略的关节保持当前角度。",
                    },
                    "reset": {
                        "params": ["side", "speed"],
                        "description": "将右臂、左臂或双臂平滑收回身前安全休息位。",
                    },
                    "cancel": {"params": [], "description": "立即中断当前手臂运动并保持当前指令位置。"},
                    "info": {"params": [], "description": "查看运动状态、安全条件以及左右手掌/头部相机的实时三维坐标。"},
                },
                "x-completion": {
                    "actions": ["tabletop_ready", "move_eef", "move_relative", "move_joints", "reset"],
                    "timeout": 45,
                },
                "x-resource": "arm",
            },
        }

    def response_sent(self, action_id: str) -> None:
        with self._response_gates_lock:
            gate = self._response_gates.get(action_id)
        if gate is not None:
            gate.set()

    def _register_gate(self, action_id: str) -> threading.Event:
        gate = threading.Event()
        if not self._gate_http_responses:
            gate.set()
        with self._response_gates_lock:
            self._response_gates[action_id] = gate
        return gate

    def _await_and_pop_gate(self, action_id: str) -> None:
        with self._response_gates_lock:
            gate = self._response_gates.get(action_id)
        if gate is not None:
            gate.wait(timeout=self._response_gate_timeout_s)
        with self._response_gates_lock:
            self._response_gates.pop(action_id, None)

    def _safety(self) -> dict:
        q5_fsm = q5_active_status(self._client)
        snap = self._client.snapshot()
        status = self._router.status()
        status.update({
            "control_mode": "synchronized_arm_and_cartesian_ik",
            "command_message": "xbot_common_interfaces/msg/HybridJointCommand",
            "lifecycle_state": self._client.get_lifecycle_state(),
            "joint_state_fresh": bool(snap.get("fresh", False)),
            "q5_fsm": q5_fsm,
            "control_active": bool(q5_fsm.get("fresh") and q5_fsm.get("state") == 4),
            "palm_links": dict(PALM_LINKS),
            "limits": limits_for(ALL_ARM_JOINTS),
        })
        return status

    def _live_kinematics_summary(self) -> dict | None:
        snap = self._client.snapshot()
        if not snap.get("fresh"):
            return None
        joints = snap.get("joints")
        if not isinstance(joints, dict) or not joints:
            return None
        finite_joints = {
            k: float(v)
            for k, v in joints.items()
            if not isinstance(v, bool) and isinstance(v, (int, float)) and math.isfinite(float(v))
        }
        try:
            return self._kin.describe_live_frames(finite_joints)
        except Exception:
            return None

    def _read_joints(self, required_joints: tuple[str, ...], *, require_active: bool) -> tuple[dict[str, float] | None, dict | None]:
        lifecycle_state = self._client.get_lifecycle_state()
        if lifecycle_state != "active":
            return None, _failure(
                "LIFECYCLE_NOT_ACTIVE",
                "Q5 motion_manager must be active before arm motion",
                lifecycle_state=lifecycle_state,
            )
        snap = self._client.snapshot()
        if not snap.get("fresh"):
            code = "JOINT_STATE_STALE" if require_active else "JOINT_STATE_UNAVAILABLE"
            return None, _failure(code, "Q5 /joint_states is not fresh")
        if require_active:
            q5_fsm = q5_active_status(self._client)
            if not (q5_fsm.get("fresh") and q5_fsm.get("state") == 4):
                return None, _failure(
                    "Q5_FSM_NOT_READY",
                    "Q5 /xbot_state left ACTIVE during arm motion",
                    q5_fsm=q5_fsm,
                )
        else:
            ready, q5_fsm = q5_is_control_ready(self._client)
            if not ready:
                return None, _failure(
                    "Q5_FSM_NOT_READY",
                    "Q5 /xbot_state must be fresh and READY or ACTIVE before arm motion",
                    q5_fsm=q5_fsm,
                )
        joints = snap.get("joints") or {}
        missing = [j for j in required_joints if j not in joints]
        if missing:
            return None, _failure(
                "JOINT_UNAVAILABLE",
                "Required kinematic joints are missing from /joint_states",
                missing_joints=missing,
            )
        invalid = [
            j for j in required_joints
            if isinstance(joints[j], bool)
            or not isinstance(joints[j], (int, float))
            or not math.isfinite(float(joints[j]))
        ]
        if invalid:
            return None, _failure(
                "JOINT_STATE_INVALID",
                "Q5 /joint_states contains non-finite joint position",
                invalid_joints=invalid,
            )
        finite_out = {
            k: float(v)
            for k, v in joints.items()
            if not isinstance(v, bool) and isinstance(v, (int, float)) and math.isfinite(float(v))
        }
        return finite_out, None

    def _preflight_joints(self, required_joints: tuple[str, ...]) -> tuple[dict[str, float] | None, dict | None]:
        status = self._safety()
        if not status["ros_publisher_available"]:
            return None, _failure("ROS_UNAVAILABLE", "Q5 body command publisher is unavailable", status=status)
        joints, err = self._read_joints(required_joints, require_active=False)
        if err is not None:
            return None, {**err, "details": {**err.get("details", {}), "status": status}}
        return joints, None

    def _plan_trajectory(
        self,
        action: str,
        args: dict,
        live_joints: dict[str, float],
    ) -> tuple[tuple[str, ...] | None, list[dict[str, float]] | None, dict | None, dict | None]:
        """Validate arguments and build dense pre-validated joint waypoints [{joint: rad}, ...].

        Returns (active_joint_names, waypoints, plan_meta, error_dict).
        """
        speed_name = args.get("speed", "normal")
        if not isinstance(speed_name, str) or speed_name not in SPEED_RADPS:
            return None, None, None, _failure("INVALID_ARGUMENT", f"speed must be one of {list(SPEED_RADPS)}")

        side = args.get("side", "right")
        if action == "reset":
            if side not in RESET_SIDES:
                return None, None, None, _failure("INVALID_ARGUMENT", f"side must be one of {list(RESET_SIDES)}")
            sides = ("left", "right") if side == "both" else (side,)
            active_names = tuple(j for s in sides for j in ARM_JOINTS_BY_SIDE[s])
            start_pose = {j: live_joints[j] for j in active_names}
            target_pose: dict[str, float] = {}
            for s in sides:
                for name, deg in zip(ARM_JOINTS_BY_SIDE[s], SAFE_REST_DEG[s]):
                    target_pose[name] = math.radians(deg)
            violations = _validate_joint_dict(target_pose, self._limit_margin)
            if violations:
                return None, None, None, _failure("LIMIT_EXCEEDED", "Reset pose exceeds URDF limits", violations=violations)
            return active_names, [start_pose, target_pose], {"side": side, "speed": speed_name}, None

        if side not in ARM_SIDES:
            return None, None, None, _failure("INVALID_ARGUMENT", f"side for {action} must be 'right' or 'left'")
        arm_names = ARM_JOINTS_BY_SIDE[side]
        q_start = np.array([live_joints[j] for j in arm_names], dtype=np.float64)

        if action == "move_joints":
            target_pose = {j: live_joints[j] for j in arm_names}
            specified = 0
            for field, idx, _ in JOINT_FIELD_SPECS:
                if field in args and args[field] is not None:
                    try:
                        deg_val = _finite_number(args[field], field)
                    except ValueError as exc:
                        return None, None, None, _failure("INVALID_ARGUMENT", str(exc))
                    target_pose[arm_names[idx]] = math.radians(deg_val)
                    specified += 1
            if specified == 0:
                return None, None, None, _failure(
                    "INVALID_ARGUMENT",
                    "move_joints requires at least one joint angle parameter (*_deg)",
                )
            violations = _validate_joint_dict(target_pose, self._limit_margin)
            if violations:
                return None, None, None, _failure(
                    "LIMIT_EXCEEDED",
                    "Requested joint angles exceed Q5 URDF safety limits",
                    violations=violations,
                )
            start_pose = {j: live_joints[j] for j in arm_names}
            return arm_names, [start_pose, target_pose], {"side": side, "speed": speed_name}, None

        try:
            if action == "tabletop_ready":
                target_torso = np.array(TABLETOP_READY_TORSO_M[side], dtype=np.float64)
                R_target = self._kin.side_grasp_rotation_in_torso(side, live_joints, approach_yaw_deg=0.0)
                q_goal = self._kin.solve_ik(
                    side,
                    target_torso,
                    R_target,
                    seed_q=q_start,
                    margin_rad=self._limit_margin,
                    allow_fallback_seeds=True,
                )
                start_pose = {j: float(q_start[i]) for i, j in enumerate(arm_names)}
                goal_pose = {j: float(q_goal[i]) for i, j in enumerate(arm_names)}
                p_goal, _, _ = self._kin.arm_fk_jacobian(side, q_goal)
                meta = {
                    "side": side,
                    "speed": speed_name,
                    "frame": "torso",
                    "target_palm_m": {axis: round(float(p_goal[i]), 4) for i, axis in enumerate(("x", "y", "z"))},
                }
                return arm_names, [start_pose, goal_pose], meta, None

            if action == "move_eef":
                frame = args.get("frame", "torso")
                if frame not in COORD_FRAMES:
                    return None, None, None, _failure("INVALID_ARGUMENT", f"frame must be one of {list(COORD_FRAMES)}")
                for key in ("x_m", "y_m", "z_m"):
                    if key not in args or args[key] is None:
                        return None, None, None, _failure("INVALID_ARGUMENT", f"move_eef requires {key}")
                x_m = _finite_number(args["x_m"], "x_m")
                y_m = _finite_number(args["y_m"], "y_m")
                z_m = _finite_number(args["z_m"], "z_m")
                grasp_pose = args.get("grasp_pose", "side_grasp")
                if grasp_pose not in GRASP_POSES:
                    return None, None, None, _failure("INVALID_ARGUMENT", f"grasp_pose must be one of {list(GRASP_POSES)}")

                target_torso = self._kin.target_to_torso(
                    frame=frame,
                    pos_xyz=(x_m, y_m, z_m),
                    joint_angles=live_joints,
                )
                if grasp_pose == "side_grasp":
                    yaw_deg = _finite_number(args.get("approach_yaw_deg", 0.0), "approach_yaw_deg")
                    if not -45.0 <= yaw_deg <= 45.0:
                        return None, None, None, _failure("INVALID_ARGUMENT", "approach_yaw_deg must be within [-45, 45]")
                    R_target = self._kin.side_grasp_rotation_in_torso(side, live_joints, approach_yaw_deg=yaw_deg)
                elif grasp_pose == "keep_current":
                    _, R_target, _ = self._kin.arm_fk_jacobian(side, q_start)
                else:
                    r_deg = _finite_number(args.get("roll_deg", 0.0), "roll_deg")
                    p_deg = _finite_number(args.get("pitch_deg", 0.0), "pitch_deg")
                    y_deg = _finite_number(args.get("yaw_deg", 0.0), "yaw_deg")
                    R_local = rot_rpy(math.radians(r_deg), math.radians(p_deg), math.radians(y_deg))
                    if frame == "torso":
                        R_target = R_local
                    elif frame == "base":
                        T_bt = self._kin.base_to_torso(live_joints)
                        R_target = T_bt[:3, :3].T @ R_local
                    else:
                        T_tc = self._kin.torso_to_camera(live_joints)
                        R_target = T_tc[:3, :3] @ R_local

                ik_waypoints = self._kin.plan_cartesian_path(
                    side,
                    q_start,
                    target_torso,
                    R_target,
                    margin_rad=self._limit_margin,
                )
                dict_waypoints = [
                    {j: float(q_wp[i]) for i, j in enumerate(arm_names)}
                    for q_wp in ik_waypoints
                ]
                meta = {
                    "side": side,
                    "speed": speed_name,
                    "frame": frame,
                    "grasp_pose": grasp_pose,
                    "target_torso_m": {axis: round(float(target_torso[i]), 4) for i, axis in enumerate(("x", "y", "z"))},
                    "cartesian_waypoints": len(dict_waypoints),
                }
                return arm_names, dict_waypoints, meta, None

            if action == "move_relative":
                frame = args.get("frame", "torso")
                if frame not in ("torso", "base"):
                    return None, None, None, _failure("INVALID_ARGUMENT", "move_relative frame must be 'torso' or 'base'")
                dx = _finite_number(args.get("dx_m", 0.0), "dx_m")
                dy = _finite_number(args.get("dy_m", 0.0), "dy_m")
                dz = _finite_number(args.get("dz_m", 0.0), "dz_m")
                if max(abs(dx), abs(dy), abs(dz)) > self._max_relative_m + 1e-9:
                    return None, None, None, _failure(
                        "LIMIT_EXCEEDED",
                        f"Relative translation exceeds +/-{self._max_relative_m:g} m per call",
                        max_relative_step_m=self._max_relative_m,
                    )
                delta = np.array([dx, dy, dz], dtype=np.float64)
                if float(np.linalg.norm(delta)) < 1e-4:
                    return None, None, None, _failure(
                        "INVALID_ARGUMENT",
                        "move_relative requires a non-zero displacement (dx_m, dy_m, or dz_m)",
                    )
                p_cur, R_cur, _ = self._kin.arm_fk_jacobian(side, q_start)
                if frame == "base":
                    T_bt = self._kin.base_to_torso(live_joints)
                    delta_torso = T_bt[:3, :3].T @ delta
                else:
                    delta_torso = delta
                target_torso = p_cur + delta_torso

                grasp_pose = args.get("grasp_pose", "keep_current")
                if grasp_pose == "side_grasp":
                    R_target = self._kin.side_grasp_rotation_in_torso(side, live_joints, approach_yaw_deg=0.0)
                elif grasp_pose == "keep_current":
                    R_target = R_cur
                else:
                    return None, None, None, _failure(
                        "INVALID_ARGUMENT",
                        "move_relative grasp_pose must be 'keep_current' or 'side_grasp'",
                    )

                ik_waypoints = self._kin.plan_cartesian_path(
                    side,
                    q_start,
                    target_torso,
                    R_target,
                    margin_rad=self._limit_margin,
                )
                dict_waypoints = [
                    {j: float(q_wp[i]) for i, j in enumerate(arm_names)}
                    for q_wp in ik_waypoints
                ]
                meta = {
                    "side": side,
                    "speed": speed_name,
                    "frame": frame,
                    "delta_m": {"dx": dx, "dy": dy, "dz": dz},
                    "target_torso_m": {axis: round(float(target_torso[i]), 4) for i, axis in enumerate(("x", "y", "z"))},
                    "cartesian_waypoints": len(dict_waypoints),
                }
                return arm_names, dict_waypoints, meta, None

        except ValueError as exc:
            return None, None, None, _failure("INVALID_ARGUMENT", str(exc))
        except KinematicsError as exc:
            return None, None, None, _failure(exc.code, str(exc), **exc.details)

        return None, None, None, _failure("INVALID_ARGUMENT", f"Unsupported action: {action}")

    def _hold_pose(self, pose: dict[str, float], stop_event: threading.Event | None = None) -> bool:
        ok = False
        dt = 1.0 / self._rate
        for idx in range(self._hold_repetitions):
            if stop_event is not None and stop_event.is_set():
                break
            ok = bool(self._router.publish(pose)) or ok
            if idx + 1 < self._hold_repetitions:
                if stop_event is not None:
                    if stop_event.wait(dt):
                        break
                else:
                    time.sleep(dt)
        return ok

    def _hold_if_safe(self, active_joints: tuple[str, ...], pose: dict[str, float] | None) -> bool:
        live, err = self._read_joints(active_joints, require_active=True)
        if err is not None or live is None:
            return False
        target = pose if pose is not None else {j: live[j] for j in active_joints}
        return self._hold_pose(target)

    def _wait_settled(
        self,
        active_joints: tuple[str, ...],
        target: dict[str, float],
        stop_event: threading.Event,
        total_delta_rad: float,
    ) -> dict | None:
        tol = _effective_settle_tol(self._settle_tol, total_delta_rad)
        deadline = time.monotonic() + self._settle_timeout
        period = 1.0 / self._rate
        while True:
            if stop_event.is_set():
                return None
            live, err = self._read_joints(active_joints, require_active=True)
            if err is not None or live is None:
                return err
            max_err = max(abs(live[j] - target[j]) for j in active_joints)
            if max_err <= tol:
                return None
            if time.monotonic() >= deadline:
                return _failure(
                    "SETTLE_TIMEOUT",
                    "Arm joints did not reach target within settle tolerance",
                    max_error_rad=round(max_err, 4),
                    tolerance_rad=round(tol, 4),
                )
            if not self._router.publish(target):
                return _failure("PUBLISH_FAILED", "Failed to publish arm hold command while settling")
            stop_event.wait(period)

    def _run_trajectory(
        self,
        stop_event: threading.Event,
        active_joints: tuple[str, ...],
        waypoints: list[dict[str, float]],
        speed_radps: float,
        action_name: str,
        meta: dict,
        action_id: str,
    ) -> None:
        error: dict | None = None
        last_cmd: dict[str, float] | None = None
        K = max(len(waypoints) - 1, 1)
        seg_deltas = [
            max((abs(waypoints[i][j] - waypoints[i - 1][j]) for j in active_joints), default=0.0)
            for i in range(1, len(waypoints))
        ]
        max_seg_delta = max(seg_deltas, default=0.0)
        total_path_rad = sum(seg_deltas)

        # Bound duration so peak quintic slope over piecewise-linear IK waypoints never exceeds max_step_rad/tick.
        peak_equiv_delta = K * max_seg_delta
        if peak_equiv_delta > 1e-6:
            min_duration = (_QUINTIC_PEAK_SLOPE * peak_equiv_delta) / (self._max_step * self._rate)
            raw_duration = max(0.25, total_path_rad / speed_radps, min_duration)
        else:
            raw_duration = 0.15
        steps = max(int(math.ceil(raw_duration * self._rate)), 1)
        dt = max(raw_duration / steps, 1.0 / self._rate)
        final_target = waypoints[-1]

        try:
            for step in range(1, steps + 1):
                if stop_event.is_set():
                    break
                _, err = self._read_joints(active_joints, require_active=True)
                if err is not None:
                    error = err
                    break
                u = _quintic(step / steps)
                scaled = u * K
                seg_idx = min(int(math.floor(scaled)), K - 1)
                local_u = scaled - seg_idx
                wp0 = waypoints[seg_idx]
                wp1 = waypoints[seg_idx + 1]
                cmd = {j: wp0[j] + (wp1[j] - wp0[j]) * local_u for j in active_joints}
                if not self._router.publish(cmd):
                    error = _failure("PUBLISH_FAILED", "Failed to publish arm_move trajectory step")
                    break
                last_cmd = cmd
                if step < steps and stop_event.wait(dt):
                    break

            if error is None and not stop_event.is_set():
                if not self._hold_pose(final_target, stop_event):
                    if not stop_event.is_set():
                        error = _failure("PUBLISH_FAILED", "Failed to hold final arm_move target")
                else:
                    last_cmd = dict(final_target)
                    settle_err = self._wait_settled(active_joints, final_target, stop_event, total_path_rad)
                    if settle_err is not None:
                        error = settle_err
        except Exception as exc:
            error = _failure("UNEXPECTED_ERROR", f"{type(exc).__name__}: {exc}")
        finally:
            try:
                if stop_event.is_set():
                    self._hold_if_safe(active_joints, last_cmd)
            except Exception:
                pass
            finally:
                self._router.release(CARD)

            kin_after = self._live_kinematics_summary()
            if error is not None:
                final_state, acp_status = "error", "error"
                payload = {"action": action_name, "error": error, **meta}
            elif stop_event.is_set():
                final_state, acp_status = "cancelled", "cancelled"
                payload = {"action": action_name, **meta}
            else:
                final_state, acp_status = "idle", "completed"
                payload = {
                    "action": action_name,
                    "feedback_verified": True,
                    **meta,
                    "live_frames": kin_after,
                }

            with self._lock:
                self._status = {
                    "state": final_state,
                    "action": action_name,
                    "error": error,
                    "last_result": payload,
                    "updated_at_ms": int(time.time() * 1000),
                }
                if self._stop_event is stop_event:
                    self._stop_event = None
                    self._motion_thread = None

            self._await_and_pop_gate(action_id)
            _acp_notify(action_id, acp_status, payload, CARD)

    def _abort_activation(self, stop_event: threading.Event, action: str) -> dict:
        self._router.release(CARD)
        with self._lock:
            self._activating = False
            if self._stop_event is stop_event:
                self._stop_event = None
            self._status = {
                "state": "cancelled",
                "action": action,
                "error": None,
                "updated_at_ms": int(time.time() * 1000),
            }
        return _failure("CANCELLED", f"{CARD} {action} cancelled while activating")

    def _signal_stop(self) -> None:
        with self._lock:
            event = self._stop_event
        if event is not None:
            event.set()

    def start(self) -> dict:
        return {"state": "ready" if self._router.status()["ros_publisher_available"] else "unavailable"}

    def stop(self) -> dict:
        self._signal_stop()
        return {"state": "idle"}

    def dispatch(self, action: str, args: dict) -> dict | None:
        if action == "start":
            return {**self.start(), "safety": self._safety(), "live_frames": self._live_kinematics_summary()}
        if action == "info":
            with self._lock:
                status = dict(self._status)
            return {
                "ok": True,
                "state": status["state"],
                "status": status,
                "live_frames": self._live_kinematics_summary(),
                "safety": self._safety(),
            }
        if action == "stop":
            return self.stop()
        if action == "cancel":
            self._signal_stop()
            return {"ok": True, "state": "idle"}
        if action not in ("tabletop_ready", "move_eef", "move_relative", "move_joints", "reset"):
            return None

        # 1. Pure read-only parameter, IK, and full-path limit check BEFORE acquiring lease or calling services.
        side = args.get("side", "right")
        if action == "reset":
            if side not in RESET_SIDES:
                return _failure("INVALID_ARGUMENT", f"side must be one of {list(RESET_SIDES)}")
            arm_req = ALL_ARM_JOINTS if side == "both" else ARM_JOINTS_BY_SIDE[side]
        else:
            if side not in ARM_SIDES:
                return _failure("INVALID_ARGUMENT", f"side for {action} must be 'right' or 'left'")
            arm_req = ARM_JOINTS_BY_SIDE[side]

        chain_req: list[str] = list(arm_req)
        frame_arg = args.get("frame", "torso")
        grasp_pose_arg = args.get("grasp_pose", "side_grasp" if action == "move_eef" else "keep_current")
        if action == "move_eef" and frame_arg == "camera":
            chain_req.extend(NECK_JOINTS)
        if (
            action == "tabletop_ready"
            or (action in ("move_eef", "move_relative") and frame_arg == "base")
            or (action in ("move_eef", "move_relative") and grasp_pose_arg == "side_grasp")
        ):
            chain_req.extend(LEG_WAIST_JOINTS)
        req_joints = tuple(dict.fromkeys(chain_req))

        live_joints, err = self._preflight_joints(req_joints)
        if err is not None or live_joints is None:
            return err

        active_joints, waypoints, meta, plan_err = self._plan_trajectory(action, args, live_joints)
        if plan_err is not None or active_joints is None or waypoints is None or meta is None:
            return plan_err

        # 2. Acquire exclusive body command lease.
        stop_event = threading.Event()
        with self._lock:
            if self._activating or (self._motion_thread is not None and self._motion_thread.is_alive()):
                return _failure(
                    "MOTION_IN_PROGRESS",
                    "An arm_move command is already active; call cancel before starting another",
                )
            if not self._router.acquire(CARD):
                return _failure(
                    "COMMAND_IN_PROGRESS",
                    "Another Q5 body card currently owns the command publisher",
                    status=self._router.status(),
                )
            self._activating = True
            self._stop_event = stop_event

        # 3. Lightweight READY -> ACTIVE transition via /activate_service (never swings arms).
        try:
            self._activate_client, activate_err = q5_ensure_active(
                self._client,
                self._node,
                self._activate_client,
                stop_event,
            )
            if stop_event.is_set():
                return self._abort_activation(stop_event, action)
            if activate_err is not None:
                self._router.release(CARD)
                return activate_err

            # Re-read fresh ACTIVE joint pose and re-plan in case activation shifted joint readings slightly.
            live_joints, err = self._read_joints(req_joints, require_active=True)
            if stop_event.is_set():
                return self._abort_activation(stop_event, action)
            if err is not None or live_joints is None:
                self._router.release(CARD)
                return err

            active_joints, waypoints, meta, plan_err = self._plan_trajectory(action, args, live_joints)
            if plan_err is not None or active_joints is None or waypoints is None or meta is None:
                self._router.release(CARD)
                return plan_err

            action_id = f"{CARD}_{action}_{uuid.uuid4().hex[:12]}"
            speed_radps = SPEED_RADPS[meta["speed"]]
            with self._lock:
                if stop_event.is_set():
                    cancelled_before_start = True
                else:
                    cancelled_before_start = False
                    self._activating = False
                    self._register_gate(action_id)
                    self._status = {
                        "state": "running",
                        "action": action,
                        **meta,
                        "action_id": action_id,
                        "updated_at_ms": int(time.time() * 1000),
                    }
                    self._motion_thread = threading.Thread(
                        target=self._run_trajectory,
                        args=(stop_event, active_joints, waypoints, speed_radps, action, meta, action_id),
                        daemon=True,
                        name=f"q5_{CARD}",
                    )
                    self._motion_thread.start()
            if cancelled_before_start:
                return self._abort_activation(stop_event, action)
        except Exception:
            self._router.release(CARD)
            raise
        finally:
            with self._lock:
                if self._activating:
                    self._activating = False
                    if self._stop_event is stop_event and self._motion_thread is None:
                        self._stop_event = None

        return {
            "ok": True,
            "state": "running",
            "action": action,
            **meta,
            "action_id": action_id,
        }


def make_plugin(plugin_config, namespace, executor, client):
    return Plugin(plugin_config, namespace, executor, client, gate_http_responses=True)
