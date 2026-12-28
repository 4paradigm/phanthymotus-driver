"""Locomotion and password-protected mode switching plugins for X-humanoid Omni.

Safety & capability boundaries verified against Omni's real rl_control runtime
(deploy_omni_sim_real/main.py + PassiveMode.py + FixedPose.py + LocoMode.py +
libcommunication.so @ omni-87):

1. /hric/robot/cmd_vel (geometry_msgs/TwistStamped, verified in libcommunication.so)
   is ONLY honored when rl_control is in AUTO mode (`is_console_control == True`,
   verified in CommunicationNav::publishMotionStatus @ 0x13a520:
   `is_console_control = (device_type == CtrlDeviceType::NAV_CTRL)`) AND in
   balanced LOCOMODE.
2. /hric/motion/set_motion_mode (hric_msgs/SetMotionMode) maps:
     - 1 (STOP): ONE-WAY irreversible emergency damping latch (`env_stopped=True`).
       Drops balance immediately and requires restarting rl_control.
       NEVER called by ordinary `stop_move`! Reserved strictly for `emergency_stop`.
     - 3 (STAND -> LOCO): Transitions FIXEDPOSE (or RUN_MODE after settle guard) ->
       LOCOMODE. Only accepted in AUTO mode (`is_console_control == True`).
3. Password-protected virtual RC actions on /sbus_data/event (`bodyctrl_msgs/SbusData`,
   same operator-password gate pattern as x-humanoid/tianyi2.0/controlled_spatial.py):
     - `enable_auto` / `disable_auto` (E+F+A): closed-loop single-pulse toggle verified
       against `/hric/motion/status` `is_console_control`.
     - `enter_fixed_pose` (D): ONLY allowed in `PASSIVE` + `MANUAL` + non-estop when
       a human operator confirms the robot is suspended/supported.
     - `return_passive` (C): recoverable return to `PASSIVE` damping protection
       (reverts `AUTO -> MANUAL`, does NOT latch `env_stopped=True`).
4. `RUN_MODE` (high-speed up to 8-10.5 m/s) is deliberately NOT exposed to the Agent.
"""
from __future__ import annotations

import hmac
import json
import math
import os
import ssl
import sys
import threading
import time
import urllib.request
from typing import Any
from uuid import uuid4

from joints_spec import (
    FIXED_POSE_TARGET_BY_MOTOR_ID,
    FSM_FIXED_POSE,
    FSM_LOCO_MODE,
    FSM_PASSIVE,
    FSM_RUN_MODE,
    FSM_TRANSITIONAL,
    FSM_UNKNOWN,
    LOCO_BALANCED_MODES,
    PRIMARY_LEG_MOTOR_IDS,
    SbusKeyEvent,
    SetModeRequest,
    WalkMode,
    walk_mode_description,
    walk_mode_name,
)


def _acp_notify(action_id: str, status: str, result: dict, tool: str = "loco") -> None:
    """POST async action completion to Agent Core's ACP endpoint."""
    agent_core_url = os.environ.get("AGENT_CORE_URL", "https://localhost:15678")
    ctx = ssl.create_default_context()
    ctx.check_hostname = False
    ctx.verify_mode = ssl.CERT_NONE
    payload = json.dumps({
        "action_id": action_id,
        "status": status,
        "result": result,
        "tool": tool,
        "ts": time.time(),
    }, ensure_ascii=False).encode("utf-8")
    try:
        req = urllib.request.Request(
            f"{agent_core_url}/api/acp/complete",
            data=payload,
            headers={"Content-Type": "application/json"},
            method="POST",
        )
        with urllib.request.urlopen(req, timeout=5, context=ctx):
            pass
    except Exception as exc:
        print(f"[ACP] callback failed for {action_id} ({tool}): {exc}", file=sys.stderr, flush=True)


# ── Robot-side Motion Backend (domain 0) ─────────────────────────────────────

class OmniMotionBackend:
    """Thin ROS 2 domain-0 client for cmd_vel (TwistStamped), SetMotionMode, and SbusData."""

    def __init__(
        self,
        ros2: Any = None,
        *,
        cmd_vel_topic: str = "/hric/robot/cmd_vel",
        set_mode_service: str = "/hric/motion/set_motion_mode",
        sbus_topic: str = "/sbus_data/event",
        service_timeout_s: float = 3.0,
    ):
        self._ros2 = ros2
        self._cmd_vel_topic = cmd_vel_topic
        self._set_mode_service = set_mode_service
        self._sbus_topic = sbus_topic
        self._service_timeout_s = float(service_timeout_s)

        self._lock = threading.Lock()
        self._node = None
        self._cmd_pub = None
        self._sbus_pub = None
        self._mode_client = None
        self._started = False

    def start(self) -> None:
        with self._lock:
            if self._started or self._ros2 is None:
                return
            self._started = True

        from geometry_msgs.msg import TwistStamped
        from rclpy.node import Node
        from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

        qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
            durability=DurabilityPolicy.VOLATILE,
        )
        self._node = Node("omni_motion_client", context=self._ros2.ctx_robot)
        self._ros2.executor_robot.add_node(self._node)
        self._cmd_pub = self._node.create_publisher(TwistStamped, self._cmd_vel_topic, qos)

        try:
            from hric_msgs.srv import SetMotionMode
            self._mode_client = self._node.create_client(SetMotionMode, self._set_mode_service)
        except Exception as exc:
            print(f"[motion] WARNING: hric_msgs SetMotionMode unavailable: {exc}", flush=True)
            self._mode_client = None

        try:
            from bodyctrl_msgs.msg import SbusData
            self._sbus_pub = self._node.create_publisher(SbusData, self._sbus_topic, qos)
        except Exception as exc:
            print(f"[motion] WARNING: bodyctrl_msgs SbusData publisher unavailable: {exc}", flush=True)
            self._sbus_pub = None

    def stop(self) -> None:
        try:
            self.publish_velocity(0.0, 0.0, 0.0)
        except Exception:
            pass
        with self._lock:
            self._started = False
            node = self._node
            self._node = None
            self._cmd_pub = None
            self._sbus_pub = None
            self._mode_client = None
        if node is not None and self._ros2 is not None:
            try:
                self._ros2.executor_robot.remove_node(node)
                node.destroy_node()
            except Exception:
                pass

    def publish_velocity(self, vx: float, vy: float, wz: float) -> bool:
        pub = self._cmd_pub
        if pub is None:
            return False
        from geometry_msgs.msg import TwistStamped
        msg = TwistStamped()
        if self._node is not None:
            msg.header.stamp = self._node.get_clock().now().to_msg()
        msg.header.frame_id = "base_link"
        msg.twist.linear.x = float(vx)
        msg.twist.linear.y = float(vy)
        msg.twist.linear.z = 0.0
        msg.twist.angular.x = 0.0
        msg.twist.angular.y = 0.0
        msg.twist.angular.z = float(wz)
        pub.publish(msg)
        return True

    def publish_sbus_command(
        self,
        *,
        a: int = -1,
        b: int = -1,
        c: int = -1,
        d: int = -1,
        e: int = 0,
        f: int = 0,
        g: int = 0,
        h: int = 0,
        key_event_new: int = SbusKeyEvent.KEY_NONE,
        key_event_old: int = SbusKeyEvent.KEY_NONE,
    ) -> bool:
        pub = self._sbus_pub
        if pub is None:
            return False
        from bodyctrl_msgs.msg import SbusData
        msg = SbusData()
        if self._node is not None:
            msg.header.stamp = self._node.get_clock().now().to_msg()
        msg.key_event_new = int(key_event_new)
        msg.key_event_old = int(key_event_old)
        msg.button_a = int(a)
        msg.button_b = int(b)
        msg.button_c = int(c)
        msg.button_d = int(d)
        msg.button_e = int(e)
        msg.button_f = int(f)
        msg.button_g = int(g)
        msg.button_h = int(h)
        msg.x1 = 0.0
        msg.y1 = 0.0
        msg.x2 = 0.0
        msg.y2 = 0.0
        pub.publish(msg)
        return True

    def call_set_motion_mode(self, walk_mode_request: int, swing_arm: bool = False) -> dict:
        cli = self._mode_client
        if cli is None:
            return {"success": False, "error": "SetMotionMode service client unavailable"}
        if not cli.wait_for_service(timeout_sec=min(self._service_timeout_s, 1.5)):
            return {
                "success": False,
                "error": f"Service {self._set_mode_service} not available (is rl_control running?)",
            }
        from hric_msgs.srv import SetMotionMode
        req = SetMotionMode.Request()
        req.walk_mode_request = int(walk_mode_request)
        req.is_need_swing_arm = bool(swing_arm)

        done = threading.Event()
        holder: dict[str, Any] = {}

        def _on_done(fut):
            try:
                resp = fut.result()
                holder["resp"] = {
                    "success": bool(resp.success),
                    "error_code": int(resp.error_code),
                }
            except Exception as exc:
                holder["resp"] = {"success": False, "error": f"{type(exc).__name__}: {exc}"}
            finally:
                done.set()

        fut = cli.call_async(req)
        fut.add_done_callback(_on_done)
        if not done.wait(timeout=self._service_timeout_s):
            return {"success": False, "error": f"SetMotionMode({walk_mode_request}) timed out after {self._service_timeout_s}s"}
        return holder.get("resp", {"success": False, "error": "empty service response"})


# ── LocoPlugin (loco + switch_mode) ──────────────────────────────────────────

class LocoPlugin:
    PREFIX = "loco"

    _FORBIDDEN_RAW_MODES = {
        "damp", "zero_torque", "passive", "passive_stop",
        "run", "run_mode", "fixed_pose", "zero",
    }

    # Leg actuation diagnostic thresholds (measured on omni-87, 2026-12-22):
    # - _MIN_LEG_VOLTAGE_V (35.0 V): hardware basis from Omni's TA300 Robot 13S-16S charger
    #   output floor (35 V) and 13S LiPo cutoff (13 * 2.7 V = 35.1 V; nominal pack verified
    #   42.9..54.6 V across 34 omni-87 rosbags).
    # - _MIN_LEG_KP (1e-3): positive stiffness guard on primary leg joints (51, 54, 61, 64);
    #   FixedPose commands kp=150..200 while zero-torque PASSIVE commands kp=0.
    # - _MIN_HOLD_CURRENT_A (0.10 A) / _MIN_HOLD_TORQUE_NM (0.20 Nm): positive holding-effort
    #   floor separating unpowered/severed-SHM legs (<= 0.04 A / <= 0.10 Nm on omni-87) from
    #   actuated FixedPose legs (7.5..10.0 A / 10.7..14.3 Nm on omni-87), catching a zero-torque
    #   robot whose legs happen to rest near the FixedPose target angles.
    # - _OBSTRUCTION_CURRENT_A (2.0 A) / _OBSTRUCTION_TORQUE_NM (5.0 Nm): cleanly above
    #   omni-87's unactuated 0-cmd baseline (<= 0.04 A / <= 0.10 Nm) and PASSIVE idle
    #   (0.3..1.1 A / 0.6..2.6 Nm), and well below actuated FixedPose holding
    #   (7.5..10.0 A / 10.7..14.3 Nm) to distinguish mechanically obstructed active legs
    #   from severed /body/cmd_ctrl.
    _MIN_LEG_VOLTAGE_V = 35.0
    _MIN_LEG_KP = 1e-3
    _MIN_HOLD_CURRENT_A = 0.10
    _MIN_HOLD_TORQUE_NM = 0.20
    _OBSTRUCTION_CURRENT_A = 2.0
    _OBSTRUCTION_TORQUE_NM = 5.0

    _PROTECTED_MODES = frozenset({
        "enable_auto",
        "disable_auto",
        "enter_fixed_pose",
        "return_passive",
    })

    _SWITCH_MODES = (
        "get_current_mode",
        "enable_auto",
        "disable_auto",
        "enter_fixed_pose",
        "enter_loco",
        "return_passive",
        "emergency_stop",
    )

    def __init__(
        self,
        plugin_config: dict,
        namespace: str,
        hub: Any,
        backend: Any,
        *,
        acp_notify=None,
    ):
        self._cfg = dict(plugin_config or {})
        self._namespace = namespace
        self._hub = hub
        self._backend = backend
        self._acp_notify = acp_notify or _acp_notify

        # Provision operator confirmation password out-of-band via OMNI_MODE_SWITCH_PASSWORD
        # env var, host config.yaml, or dashboard ⚙ settings (never hardcoded in repo, never
        # echoed in tool schemas). Reject unexpanded compose placeholders like `${...}` and
        # fail closed when empty.
        env_pwd = os.environ.get("OMNI_MODE_SWITCH_PASSWORD", "").strip()
        if env_pwd.startswith("${") and env_pwd.endswith("}"):
            env_pwd = ""
        cfg_pwd = str(self._cfg.get("mode_switch_password") or "").strip()
        if cfg_pwd.startswith("${") and cfg_pwd.endswith("}"):
            cfg_pwd = ""
        self._mode_switch_password = env_pwd or cfg_pwd
        self._max_vx_fwd = float(self._cfg.get("max_vx_forward", 0.6))
        self._max_vx_bwd = float(self._cfg.get("max_vx_backward", 0.4))
        self._max_vy = float(self._cfg.get("max_vy", 0.3))
        if "max_vyaw_deg" in self._cfg:
            self._max_vyaw_deg = float(self._cfg["max_vyaw_deg"])
        elif "max_vyaw" in self._cfg:
            self._max_vyaw_deg = round(math.degrees(float(self._cfg["max_vyaw"])), 2)
        else:
            self._max_vyaw_deg = 45.0
        self._max_move_duration_s = float(self._cfg.get("max_move_duration_s", 15.0))
        self._default_move_duration_s = max(
            0.1, min(self._max_move_duration_s, float(self._cfg.get("default_move_duration_s", 2.0)))
        )
        self._move_ramp_s = max(0.0, float(self._cfg.get("move_ramp_s", 0.4)))
        self._cmd_publish_hz = max(5.0, float(self._cfg.get("cmd_publish_hz", 20.0)))
        self._status_stale_s = float(self._cfg.get("status_stale_s", 0.5))
        self._leg_telemetry_stale_s = max(0.05, float(self._cfg.get("leg_telemetry_stale_s", 0.2)))
        self._max_enter_loco_tilt_deg = float(self._cfg.get("max_enter_loco_tilt_deg", 20.0))
        self._enter_loco_timeout_s = float(self._cfg.get("enter_loco_timeout_s", 15.0))
        self._enter_loco_settle_s = max(0.0, float(self._cfg.get("enter_loco_settle_s", 1.0)))
        self._fixed_pose_ramp_s = max(0.0, float(self._cfg.get("fixed_pose_ramp_s", 2.5)))
        self._fixed_pose_settle_s = max(0.0, float(self._cfg.get("fixed_pose_settle_s", 2.0)))
        self._max_fixed_pose_tracking_err_rad = max(
            0.05, float(self._cfg.get("max_fixed_pose_tracking_error_rad", 0.25))
        )
        self._sbus_pulse_timeout_s = max(0.2, float(self._cfg.get("sbus_pulse_timeout_s", 2.0)))

        # Active move worker state
        self._move_lock = threading.Lock()
        self._move_cancel: threading.Event | None = None
        self._move_vel_done: threading.Event | None = None
        self._move_thread: threading.Thread | None = None
        self._move_active: bool = False
        self._move_action_id: str | None = None
        self._move_vel: tuple[float, float, float] = (0.0, 0.0, 0.0)

        # Single-flight mode transition guard (matches R1's _fsm_busy)
        self._fsm_busy = threading.Lock()
        self._fsm_active: str | None = None

    def get_tools(self) -> list[dict]:
        return [self._loco_tool(), self._switch_mode_tool()]

    def _loco_tool(self) -> dict:
        limits_text = (
            f"速度范围：vx [{-self._max_vx_bwd}, {self._max_vx_fwd}] m/s（正前负后），"
            f"vy [{-self._max_vy}, {self._max_vy}] m/s（正左负右），"
            f"vyaw [{-self._max_vyaw_deg}, {self._max_vyaw_deg}] deg/s（角度制，正左转负右转），"
            f"duration (0, {self._max_move_duration_s}] s（<=0 持续行走到 stop_move）"
        )
        return {
            "name": "loco",
            "type": "actuator",
            "multiInstance": False,
            "description": (
                f"Omni 双足行走控制 — move / stop_move / get_motion_state。{limits_text}。"
                "要求 rl_control 处于 LOCOMODE 平衡行走态、已切 AUTO 上位机权限且急停 telemetry 有效未触发。"
                "stop_move 仅发送零速保持平衡站立（不会触发阻尼急停）。"
            ),
            "inputSchema": {
                "type": "object",
                "properties": {
                    "action": {
                        "type": "string",
                        "enum": ["move", "stop_move", "get_motion_state"],
                        "description": "Action to perform",
                    },
                    "vx": {
                        "type": "number",
                        "minimum": -self._max_vx_bwd,
                        "maximum": self._max_vx_fwd,
                        "description": f"前后线速度 m/s，范围 [{-self._max_vx_bwd}, {self._max_vx_fwd}]（正值前进，负值后退）",
                    },
                    "vy": {
                        "type": "number",
                        "minimum": -self._max_vy,
                        "maximum": self._max_vy,
                        "description": f"左右平移速度 m/s，范围 [{-self._max_vy}, {self._max_vy}]（正值向左，负值向右）",
                    },
                    "vyaw": {
                        "type": "number",
                        "minimum": -self._max_vyaw_deg,
                        "maximum": self._max_vyaw_deg,
                        "description": f"旋转角速度 deg/s（角度制，非弧度），范围 [{-self._max_vyaw_deg}, {self._max_vyaw_deg}]（正值逆时针左转，负值顺时针右转）",
                    },
                    "duration": {
                        "type": "number",
                        "maximum": self._max_move_duration_s,
                        "description": (
                            f"行走时长（秒，必填），定时移动范围 (0, {self._max_move_duration_s}]（到期自动停步；"
                            f"若底层调用省略则安全回退为 {self._default_move_duration_s} s）；"
                            "显式传入 0 或负数表示持续行走直至调用 stop_move"
                        ),
                    },
                },
                "required": ["action"],
                "x-completion": {
                    "actions": ["move"],
                    "timeout": int(self._max_move_duration_s) + 15,
                },
                "x-resource": "base",
                "x-hooks": {
                    "on_interrupt_motion": {"action": "stop_move"},
                    "on_interrupt_all": {"action": "stop_move"},
                },
                "x-action-params": {
                    "move": {
                        "params": ["vx", "vy", "vyaw", "duration"],
                        "required": ["duration"],
                        "description": f"按指定速度行走（超限自动钳位）。{limits_text}。",
                    },
                    "stop_move": {
                        "params": [],
                        "description": "Stop walking safely (zero velocity, remain balanced in LOCOMODE)",
                    },
                    "get_motion_state": {
                        "params": [],
                        "description": "Query current FSM state, AUTO/MANUAL authority, estop, posture, and next action",
                    },
                },
            },
        }

    def _switch_mode_tool(self) -> dict:
        return {
            "name": "switch_mode",
            "type": "actuator",
            "multiInstance": False,
            "description": (
                "⚠ 受保护模式切换需要现场操作员确认并提供密码：执行 enable_auto / disable_auto / "
                "enter_fixed_pose / return_passive 前，必须先向现场人员确认安全（尤其是 enter_fixed_pose 必须有人扶机或吊架保护，"
                "return_passive 会立即断平衡）并索取密码通过 password 参数传入。\n\n"
                "Omni 安全状态机切换标准流程："
                "PASSIVE(零力矩, MANUAL) --[enter_fixed_pose, 需密码]--> FIXEDPOSE(站立回零) "
                "--[enable_auto, 需密码]--> AUTO 权限 --[enter_loco, 需直立]--> LOCOMODE(平衡行走)。\n"
                "日常停步用 loco.stop_move（已注册 on_interrupt_motion 钩子，运动中可免 barrier 立即打断）；"
                "可恢复退回保护态用 return_passive（需密码）；"
                "紧急制动用 emergency_stop（驱动侧免密同步下发、单向锁死需重启 rl_control；注意：经大模型调用时受全身 ACP barrier 约束，实时停机请先 loco.stop_move 或使用遥控器 C 键/物理急停）。"
            ),
            "configSchema": {
                "type": "object",
                "properties": {
                    "password": {
                        "type": "string",
                        "title": "操作员确认密码",
                        "description": (
                            "受保护模式切换（enable_auto / disable_auto / enter_fixed_pose / return_passive）"
                            "所需的操作员安全确认密码（未配置时锁定受保护切换；可在此工具级设置中直接填写，"
                            "或通过环境变量 OMNI_MODE_SWITCH_PASSWORD 预置）。"
                        ),
                        "format": "password",
                        "x-sensitive": True,
                        "scope": "shared",
                    },
                },
            },
            "inputSchema": {
                "type": "object",
                "properties": {
                    "mode": {
                        "type": "string",
                        "enum": list(self._SWITCH_MODES),
                        "description": "Target mode or get_current_mode",
                    },
                    "password": {
                        "type": "string",
                        "description": (
                            "🔒 向现场操作员确认物理安全并索取密码后传入。"
                            "执行 enable_auto / disable_auto / enter_fixed_pose / return_passive 时必填；"
                            "get_current_mode / enter_loco / emergency_stop 不需要密码。"
                        ),
                    },
                },
                "required": ["mode"],
                # Deliberately no x-resource (matches G1 & R1): whole-body FSM transitions move
                # all 21 joints and must remain exclusive against every other actuator.
                # Note on ACP barrier: because switch_mode is undeclared (whole-body exclusive),
                # LLM-originated calls to switch_mode(mode="emergency_stop") still wait behind
                # pending async actions (e.g. a timed loco.move). To interrupt an in-flight
                # move immediately, call loco(action="stop_move") first (exempt from the barrier
                # via x-hooks: on_interrupt_motion) or use physical RC C / physical e-stop.
                # No "actions" filter because parameter is named "mode" (same reason as R1):
                # only enter_fixed_pose and enter_loco return an action_id.
                "x-completion": {
                    "timeout": int(max(self._enter_loco_timeout_s, self._fixed_pose_ramp_s)) + 15,
                },
                "x-action-params": {
                    "get_current_mode": {
                        "params": [],
                        "description": "查询当前 FSM 模式、AUTO/MANUAL 权限、急停、姿态与推荐下一步操作（免密）",
                    },
                    "enable_auto": {
                        "params": ["password"],
                        "required": ["password"],
                        "description": "🔒 切到 AUTO 上位机权限（对应 E+F+A，需操作员密码）",
                    },
                    "disable_auto": {
                        "params": ["password"],
                        "required": ["password"],
                        "description": "🔒 切回 MANUAL 遥控器权限（对应 E+F+A，需操作员密码；先停步）",
                    },
                    "enter_fixed_pose": {
                        "params": ["password"],
                        "required": ["password"],
                        "description": "🔒 从 PASSIVE 回零站立进入 FIXEDPOSE（对应 D 键；仅限 MANUAL + PASSIVE + 无急停，需人工扶机/吊架并提供密码）",
                    },
                    "enter_loco": {
                        "params": [],
                        "description": "从 FIXEDPOSE(或 RUN_MODE) 切入 LOCOMODE 平衡行走（仅限 AUTO + 直立 + 无急停；免密）",
                    },
                    "return_passive": {
                        "params": ["password"],
                        "required": ["password"],
                        "description": "🔒 可恢复地退回 PASSIVE 阻尼保护态并交回 MANUAL（对应 C 键；会断平衡，需有人扶机/吊架并提供密码）",
                    },
                    "emergency_stop": {
                        "params": [],
                        "description": "紧急阻尼锁死（驱动侧免密无前置校验、单向锁死需重启 rl_control；经 LLM 调用时受全身 ACP barrier 约束，有在途定时运动请先 loco.stop_move 或直接用遥控器 C/物理急停）",
                    },
                },
            },
        }

    def start(self) -> None:
        self._backend.start()

    def stop(self) -> None:
        self._cancel_active_move(send_zero=True)
        self._backend.stop()

    # ── Shared state & safety snapshot ───────────────────────────────────────

    def _snapshot(self) -> dict:
        motion, motion_age = self._hub.get_motion()
        fresh = motion is not None and motion_age is not None and motion_age <= self._status_stale_s
        estop_active, estop_detail = self._hub.is_estop_active(max_age_s=self._status_stale_s)
        posture = self._hub.get_posture(max_age_s=self._status_stale_s)
        walk_mode = int(motion["walk_mode"]) if motion is not None else None
        # Verified in libcommunication.so (CommunicationNav::publishMotionStatus @ 0x13a520):
        #   is_console_control == True  -> NAV_CTRL (AUTO / host console)
        #   is_console_control == False -> REMOTE_CTRL (MANUAL / handheld RC)
        is_console = bool(motion["is_console_control"]) if motion is not None else None
        authority = ("AUTO" if is_console else "MANUAL") if is_console is not None else "UNKNOWN"
        fsm_state, fsm_source = (
            self._hub.resolve_fsm_state(
                max_age_s=self._status_stale_s,
                cmd_ctrl_max_age_s=self._leg_telemetry_stale_s,
            )
            if hasattr(self._hub, "resolve_fsm_state")
            else (FSM_UNKNOWN, "unavailable")
        )
        env_latched = (
            self._hub.is_env_stopped_latched()
            if hasattr(self._hub, "is_env_stopped_latched")
            else False
        )
        balanced = (
            (fsm_state == FSM_LOCO_MODE)
            if hasattr(self._hub, "resolve_fsm_state")
            else (fresh and walk_mode in LOCO_BALANCED_MODES)
        )
        fsm_desc_map = {
            FSM_PASSIVE: "PASSIVE 保护态（无动态平衡；需在 MANUAL 权限且有人扶机/吊架下执行 enter_fixed_pose）",
            FSM_FIXED_POSE: "FIXEDPOSE 回零站姿保持（尚无动态平衡；切 AUTO 且直立 <= 20° 后执行 enter_loco）",
            FSM_LOCO_MODE: "LOCOMODE 平衡行走态（切 AUTO 后可执行 loco.move）",
            FSM_RUN_MODE: "RUN_MODE 高速奔跑态（未暴露给 Agent，请减速后切回 LOCOMODE）",
            FSM_TRANSITIONAL: "模式切换过渡中，请等待稳定",
        }
        if walk_mode == WalkMode.STOP and fsm_state in fsm_desc_map:
            desc = fsm_desc_map[fsm_state]
        else:
            desc = walk_mode_description(walk_mode)

        actuation_checked = fsm_state == FSM_FIXED_POSE and not self._fsm_busy.locked()
        actuation_diag = self._diagnose_leg_actuation() if actuation_checked else None
        snap = {
            "fsm_state": fsm_state,
            "authority": authority,
            "balanced": balanced,
            # None ("not checked") outside FIXEDPOSE so callers never read an unchecked state as healthy.
            "actuation_healthy": (actuation_diag is None) if actuation_checked else None,
            "posture": posture.get("posture"),
            "tilt_deg": posture.get("tilt_deg"),
            "upright": bool(posture.get("upright", False)),
            "estop_active": estop_active,
            "recommended_next_action": "",
            "description": desc,
            "fsm_state_source": fsm_source,
            "walk_mode": walk_mode,
            "walk_mode_name": walk_mode_name(walk_mode),
            "is_console_control": is_console,
            "motion_available": fresh,
            "motion_age_s": round(motion_age, 3) if motion_age is not None else None,
            "estop_detail": estop_detail,
            "env_stopped_latched": env_latched,
            "posture_detail": posture,
            "fsm_transition_in_flight": self._fsm_busy.locked(),
        }
        if actuation_diag is not None:
            if actuation_diag.get("max_leg_tracking_error_rad") is not None:
                snap["leg_tracking_error_rad"] = actuation_diag["max_leg_tracking_error_rad"]
            snap["actuation_cause"] = actuation_diag["cause"]
            snap["actuation_solution"] = actuation_diag["solution"]
            snap["recommended_next_action"] = f"⚠ {actuation_diag['error']} {actuation_diag['solution']}"
        else:
            snap["recommended_next_action"] = self._recommend_next_action(snap)
        hs_res = (
            self._hub.get_host_services_result()
            if hasattr(self._hub, "get_host_services_result")
            else None
        )
        if isinstance(hs_res, dict) and hs_res.get("shm_warning"):
            snap["host_services_warning"] = hs_res["shm_warning"]
        if isinstance(hs_res, dict) and hs_res.get("healthy") is False:
            # Which host unit is down, so the operator is not left reading stale telemetry
            snap["host_services_unhealthy"] = {
                unit: info.get("health")
                for unit, info in (hs_res.get("units") or {}).items()
                if info.get("health") != "ok"
            }
        return snap

    @staticmethod
    def _recommend_next_action(snap: dict) -> str:
        if snap.get("env_stopped_latched"):
            return "已触发不可逆 emergency_stop 锁死，请重启宿主机 rl_control.service 后重新开始。"
        if snap.get("estop_active") is True:
            return "急停已触发，请先解除物理/遥控急停。"
        if not snap.get("motion_available"):
            return "未收到 /hric/motion/status，请确认宿主机 rl_control.service 正在运行。"
        fsm = snap.get("fsm_state")
        auth = snap.get("authority")
        if fsm == FSM_PASSIVE:
            if auth == "AUTO":
                return "先调用 switch_mode(mode='disable_auto', password=...) 切回 MANUAL，再在人工扶机/吊架下调用 switch_mode(mode='enter_fixed_pose', password=...) 回零站立。"
            return "确认有人扶机或吊架保护后，调用 switch_mode(mode='enter_fixed_pose', password=...)（或遥控器按 D）进入 FIXEDPOSE 回零站立。"
        if fsm == FSM_FIXED_POSE:
            if auth != "AUTO":
                return "调用 switch_mode(mode='enable_auto', password=...)（或遥控器按 E下+F下+A）切到 AUTO，再调用 switch_mode(mode='enter_loco') 进入平衡行走。"
            if snap.get("tilt_deg") is None:
                return "无法读取机身 IMU 姿态倾角（/body/status 缺失或过期），请确认 body_control.service 正常后再调用 switch_mode(mode='enter_loco')。"
            if not snap.get("upright"):
                return f"当前机身倾角 {snap['tilt_deg']:.1f}° 过大，请扶正直立站稳后再调用 switch_mode(mode='enter_loco')。"
            return "可直接调用 switch_mode(mode='enter_loco') 进入 LOCOMODE 平衡行走。"
        if fsm == FSM_LOCO_MODE:
            if auth != "AUTO":
                return "当前在 LOCOMODE 但权限为 MANUAL，调用 switch_mode(mode='enable_auto', password=...) 后即可用 loco.move 控制行走。"
            return "已就绪：可调用 loco.move 控制行走、loco.stop_move 安全停步，或停止后在护机下调用 return_passive 回保护态。"
        if fsm == FSM_RUN_MODE:
            if auth == "AUTO":
                return "当前在高速 RUN_MODE，请先减速停稳并调用 switch_mode(mode='enter_loco') 安全切回 LOCOMODE。"
            return "当前在高速 RUN_MODE（MANUAL），请先遥控器减速停稳切回 LOCOMODE 或先按 C 回 PASSIVE。"
        if fsm == FSM_TRANSITIONAL:
            return "当前正在模式切换过渡中，请等待过渡完成。"
        if fsm == FSM_UNKNOWN and snap.get("fsm_state_source") in (
            "cmd_ctrl_missing", "cmd_ctrl_stale", "cmd_ctrl_incomplete"
        ):
            return (
                "无法确认当前处于 PASSIVE 还是平衡态（/body/cmd_ctrl 缺失或过期，Fail-Closed）。"
                "请保持扶机/吊架安全，检查 body_control.service 与 rl_control.service（及 FastDDS SHM 权限），"
                "或在护机下执行 return_passive / 遥控器 C 退回 PASSIVE。"
            )
        return "先调用 switch_mode(mode='get_current_mode') 确认状态。"

    @staticmethod
    def _estop_gate_error(snap: dict) -> str | None:
        estop_active = snap.get("estop_active")
        detail = snap.get("estop_detail") or {}
        if estop_active is True:
            return "急停已触发（estop_active=true）。请先解除物理/遥控急停后再重试。"
        if estop_active is None or not detail.get("available"):
            if detail.get("reason") == "estop_field_missing":
                return "无法确认急停状态：/power/status 缺少 estop 字段（Fail-Closed）。请检查电源板固件与 body_control.service。"
            return "无法确认急停状态：未收到 /power/status（Fail-Closed）。请确认宿主机 body_control.service 正常运行。"
        if detail.get("stale"):
            return f"无法确认急停状态：/power/status 已过期（{detail.get('age_s')}s，Fail-Closed）。请检查电源板与 body_control.service。"
        return None

    @staticmethod
    def _const_time_eq(a: str, b: str) -> bool:
        """Constant-time UTF-8 comparison (hmac.compare_digest rejects non-ASCII str)."""
        return hmac.compare_digest(a.encode("utf-8"), b.encode("utf-8"))

    def _check_mode_password(self, args: dict, mode: str) -> str | None:
        if not self._mode_switch_password:
            return (
                f"模式切换 '{mode}' 已锁定：尚未配置操作员安全密码（Fail-Closed）。"
                "请由现场操作员在画布 switch_mode 卡片的 ⚙ 工具级设置中配置密码"
                "（或通过宿主机环境变量 OMNI_MODE_SWITCH_PASSWORD 预置）后再重试。"
            )
        pwd = str(args.get("password") or "")
        if not pwd:
            extra = ""
            if mode == "enter_fixed_pose":
                extra = "注意：回零站立（FIXEDPOSE）会以大刚度驱动关节，请先向现场人员确认机器人已吊挂或有人扶稳，再索取密码。"
            elif mode == "return_passive":
                extra = "注意：退回 PASSIVE 会立即断开平衡控制，请先向现场人员确认有人扶机/吊架，再索取密码。"
            return (
                f"模式切换 '{mode}' 为受保护操作，需要操作员密码。{extra}"
                "请向现场操作员确认安全并索取密码后，通过 password 参数传入。"
            )
        if not self._const_time_eq(pwd, self._mode_switch_password):
            return "密码错误（Incorrect password）。请向现场操作员确认正确密码后重试。"
        return None

    @staticmethod
    def _reply(snap: dict, **front: Any) -> dict:
        """Build response with outcome fields (error/info/next_action) first so UI previews never truncate them."""
        out = dict(front)
        out.update(snap)
        return out

    def _check_base_guards(
        self,
        snap: dict,
        action_label: str,
        *,
        check_estop: bool = True,
        estop_prefix: str = "",
        latch_next: str = "重启宿主机 rl_control.service",
        motion_next: str = "检查宿主机 rl_control.service 状态",
    ) -> dict | None:
        """Shared fail-closed checks: irreversible estop latch, power estop, fresh motion_status."""
        if snap["env_stopped_latched"]:
            return self._reply(
                snap,
                error=f"已触发不可逆 emergency_stop 锁死，无法执行 {action_label}。请先重启宿主机 rl_control.service。",
                next_action=latch_next,
            )
        if check_estop:
            estop_err = self._estop_gate_error(snap)
            if estop_err is not None:
                msg = f"{estop_prefix}{estop_err}" if estop_prefix else estop_err
                return self._reply(snap, error=msg, next_action="解除急停并确认 /power/status 正常")
        if not snap["motion_available"]:
            return self._reply(
                snap,
                error=f"未收到实时 /hric/motion/status，拒绝执行 {action_label}。请确认宿主机 rl_control.service 正在运行。",
                next_action=motion_next,
            )
        return None

    @staticmethod
    def _passive_to_loco_steps(authority: str) -> tuple[str, str]:
        if authority == "AUTO":
            return (
                "disable_auto -> enter_fixed_pose -> enable_auto -> enter_loco",
                (
                    "① switch_mode(mode='disable_auto', password=...) 切回 MANUAL → "
                    "② 确认有人扶机/吊架后 switch_mode(mode='enter_fixed_pose', password=...) 回零站稳 → "
                    "③ switch_mode(mode='enable_auto', password=...) 切回 AUTO → "
                    "④ switch_mode(mode='enter_loco') 进入平衡行走。"
                ),
            )
        return (
            "enter_fixed_pose -> enable_auto -> enter_loco",
            (
                "① 确认有人扶机/吊架后 switch_mode(mode='enter_fixed_pose', password=...) 回零站稳 → "
                "② switch_mode(mode='enable_auto', password=...) 切到 AUTO → "
                "③ switch_mode(mode='enter_loco') 进入平衡行走。"
            ),
        )

    def _send_sbus_pulse(self, down_kw: dict[str, int], up_kw: dict[str, int], hold_s: float = 0.04) -> bool:
        """Emit one RC button press + neutral release frame on /sbus_data/event."""
        if not self._backend.publish_sbus_command(**down_kw):
            return False
        time.sleep(hold_s)
        self._backend.publish_sbus_command(**up_kw)
        return True

    def _check_loco_walk_admission(self) -> tuple[bool, dict]:
        snap = self._snapshot()
        blocked = self._check_base_guards(
            snap,
            "loco.move",
            latch_next="重启 rl_control.service -> enter_fixed_pose -> enable_auto -> enter_loco",
        )
        if blocked is not None:
            return False, blocked
        fsm = snap["fsm_state"]
        auth = snap["authority"]
        if not snap["balanced"]:
            if fsm == FSM_PASSIVE:
                step_hint, detail_steps = self._passive_to_loco_steps(auth)
                return False, self._reply(
                    snap,
                    error=f"当前处于 PASSIVE（零力矩保护态，{auth}），不能直接行走。请按顺序执行：{detail_steps}",
                    next_action=step_hint,
                )
            if fsm == FSM_FIXED_POSE:
                if auth != "AUTO":
                    return False, self._reply(
                        snap,
                        error=(
                            "当前处于 FIXEDPOSE（站立回零态，MANUAL 权限），不能直接行走。"
                            "请先调用 switch_mode(mode='enable_auto', password=...) 切到 AUTO，"
                            "再确认直立后调用 switch_mode(mode='enter_loco') 进入 LOCOMODE。"
                        ),
                        next_action="switch_mode(mode='enable_auto', password=...) -> switch_mode(mode='enter_loco')",
                    )
                return False, self._reply(
                    snap,
                    error=(
                        "当前处于 FIXEDPOSE（站立回零态，尚无动态平衡），不能直接行走。"
                        "请先确认机身直立后调用 switch_mode(mode='enter_loco') 进入 LOCOMODE。"
                    ),
                    next_action="switch_mode(mode='enter_loco')",
                )
            if fsm == FSM_RUN_MODE:
                if auth != "AUTO":
                    return False, self._reply(
                        snap,
                        error=(
                            "当前处于高速 RUN_MODE（MANUAL 权限），禁止直接下发 loco.move。"
                            "请先由操作员用遥控器减速停稳切回 LOCOMODE（或按 C 回 PASSIVE）。"
                        ),
                        next_action="遥控器减速切回 LOCOMODE 或按 C 回 PASSIVE",
                    )
                return False, self._reply(
                    snap,
                    error=(
                        "当前处于高速 RUN_MODE，禁止直接下发 loco.move。"
                        "请先减速停稳并调用 switch_mode(mode='enter_loco') 切回 LOCOMODE。"
                    ),
                    next_action="switch_mode(mode='enter_loco')",
                )
            return False, self._reply(
                snap,
                error=(
                    f"当前状态为 {fsm}（walk_mode={snap['walk_mode_name']}），不在平衡 LOCOMODE，"
                    "拒绝下发速度。请先切入 LOCOMODE 后再移动。"
                ),
                next_action=snap["recommended_next_action"],
            )
        if auth != "AUTO":
            return False, self._reply(
                snap,
                error=(
                    "当前处于 LOCOMODE 但权限为 MANUAL（遥控器控制，is_console_control=false），无法接收画布速度指令。"
                    "请先调用 switch_mode(mode='enable_auto', password=...)（或遥控器按 E下+F下+A）切换到 AUTO 权限。"
                ),
                next_action="switch_mode(mode='enable_auto', password=...)",
            )
        if self._fsm_busy.locked():
            return False, self._reply(
                snap,
                error=f"当前有模式切换任务（{self._fsm_active}）正在执行，请等待完成后再移动。",
                next_action="等待当前模式切换完成",
            )
        return True, snap

    # ── Move worker lifecycle ────────────────────────────────────────────────

    def _send_zero_burst(self, count: int = 3, gap_s: float = 0.02) -> None:
        for i in range(count):
            self._backend.publish_velocity(0.0, 0.0, 0.0)
            if i + 1 < count:
                time.sleep(gap_s)

    def _cancel_active_move(self, *, send_zero: bool = True) -> bool:
        with self._move_lock:
            cancel = self._move_cancel
            vel_done = self._move_vel_done
            thread = self._move_thread
            was_active = self._move_active
            self._move_cancel = None
            self._move_vel_done = None
            self._move_thread = None
            self._move_active = False
            self._move_action_id = None
            self._move_vel = (0.0, 0.0, 0.0)
        if cancel is not None:
            cancel.set()
        if thread is not None and thread is not threading.current_thread():
            thread.join(timeout=1.0)
            if thread.is_alive() and vel_done is not None:
                # Worker may still be blocked in post-velocity `_acp_notify`; confirm velocity loop ended.
                vel_done.wait(timeout=0.5)
        if send_zero:
            self._send_zero_burst()
        return was_active

    def _run_move_loop(
        self,
        vx: float,
        vy: float,
        vyaw: float,
        duration: float,
        cancel: threading.Event,
        action_id: str | None,
        vel_done: threading.Event | None = None,
    ) -> None:
        period = 1.0 / self._cmd_publish_hz
        start_mono = time.monotonic()
        deadline = (start_mono + duration) if duration > 0.0 else None
        effective_ramp_s = (
            min(self._move_ramp_s, duration * 0.5) if duration > 0.0 else self._move_ramp_s
        )
        status = "completed"
        detail: dict[str, Any] = {
            "vx": vx,
            "vy": vy,
            "vyaw": round(math.degrees(vyaw), 2),
            "vyaw_unit": "deg/s",
            "vyaw_rad_s": round(vyaw, 4),
            "duration": duration,
        }

        try:
            while not cancel.is_set():
                ok, snap = self._check_loco_walk_admission_during_move()
                if not ok:
                    status = "error"
                    detail["error"] = snap["error"]
                    break

                # Linear soft-start ramp from 0 over effective_ramp_s
                # (official manual: "先站稳、慢推，禁止满杆起步"; first tick at t=0 is period/ramp).
                if effective_ramp_s > 0.0:
                    elapsed = max(0.0, time.monotonic() - start_mono)
                    alpha = min(1.0, (elapsed + period) / effective_ramp_s)
                else:
                    alpha = 1.0
                self._backend.publish_velocity(vx * alpha, vy * alpha, vyaw * alpha)

                if deadline is not None and time.monotonic() >= deadline:
                    break
                cancel.wait(period)

            if cancel.is_set():
                status = "cancelled"
                detail["reason"] = "interrupted"
        except Exception as exc:
            status = "error"
            detail["error"] = f"{type(exc).__name__}: {exc}"
        finally:
            self._send_zero_burst()
            if vel_done is not None:
                vel_done.set()
            with self._move_lock:
                if self._move_cancel is cancel:
                    self._move_active = False
                    self._move_cancel = None
                    self._move_vel_done = None
                    self._move_thread = None
                    self._move_action_id = None
                    self._move_vel = (0.0, 0.0, 0.0)
            if action_id is not None:
                self._acp_notify(action_id, status, detail, tool="loco")

    def _check_loco_walk_admission_during_move(self) -> tuple[bool, dict]:
        snap = self._snapshot()
        if snap["env_stopped_latched"]:
            return False, {"error": "Emergency stop latched during move"}
        estop_err = self._estop_gate_error(snap)
        if estop_err is not None:
            return False, {"error": f"E-stop gate tripped during move: {estop_err}"}
        if not snap["motion_available"]:
            return False, {"error": "Lost /hric/motion/status during move"}
        if snap["authority"] != "AUTO":
            return False, {"error": "Authority returned to MANUAL during move"}
        if not snap["balanced"]:
            return False, {"error": f"Left LOCOMODE during move (now {snap['fsm_state']})"}
        return True, snap

    # ── Closed-loop SBUS authority toggle (enable_auto / disable_auto) ───────

    def _toggle_authority_closed_loop(self, target_auto: bool) -> dict:
        target_label = "AUTO" if target_auto else "MANUAL"
        if not self._fsm_busy.acquire(blocking=False):
            return {
                "error": f"当前有模式切换任务（{self._fsm_active}）正在执行，请等待完成后再切换权限。",
                "next_action": "等待当前模式切换完成",
            }
        self._fsm_active = "enable_auto" if target_auto else "disable_auto"
        try:
            if not target_auto:
                # Yield velocity cleanly before handing authority back to MANUAL
                self._cancel_active_move(send_zero=True)

            deadline = time.monotonic() + self._sbus_pulse_timeout_s
            attempts = 0
            while time.monotonic() < deadline and attempts < 8:
                if hasattr(self._hub, "is_env_stopped_latched") and self._hub.is_env_stopped_latched():
                    return self._reply(
                        self._snapshot(),
                        error="已触发 emergency_stop 锁死，中止权限切换。",
                        next_action="重启宿主机 rl_control.service",
                    )
                if target_auto:
                    pre_snap = self._snapshot()
                    estop_err = self._estop_gate_error(pre_snap)
                    if estop_err is not None:
                        return self._reply(
                            pre_snap,
                            error=f"中止切换 AUTO：{estop_err}",
                            next_action="解除物理/遥控急停并确认 /power/status 正常后再重试",
                        )
                attempts += 1
                sent = self._send_sbus_pulse(
                    {"a": 1, "e": 1, "f": 1, "key_event_new": SbusKeyEvent.KEY_A_DOWN, "key_event_old": SbusKeyEvent.KEY_A_UP},
                    {"a": -1, "e": 0, "f": 0, "key_event_new": SbusKeyEvent.KEY_A_UP, "key_event_old": SbusKeyEvent.KEY_A_DOWN},
                    hold_s=0.03,
                )
                if not sent:
                    return {
                        "error": "无法发布 /sbus_data/event（bodyctrl_msgs.msg.SbusData 发布器不可用）。请使用物理遥控器 E下+F下+A 切换权限。",
                        "next_action": "使用物理遥控器 E下+F下+A 切换权限",
                    }
                # Closed-loop wait: stop IMMEDIATELY once is_console_control matches target
                wait_end = min(deadline, time.monotonic() + 0.22)
                while time.monotonic() < wait_end:
                    snap = self._snapshot()
                    if target_auto:
                        estop_err = self._estop_gate_error(snap)
                        if estop_err is not None:
                            return self._reply(
                                snap,
                                error=f"中止切换 AUTO：{estop_err}",
                                next_action="解除物理/遥控急停并确认 /power/status 正常后再重试",
                            )
                    if snap["is_console_control"] is target_auto:
                        return {
                            "status": "completed",
                            "mode": "enable_auto" if target_auto else "disable_auto",
                            "authority": target_label,
                            "is_console_control": target_auto,
                            "attempts": attempts,
                            "fsm_state": snap["fsm_state"],
                            "next_action": snap["recommended_next_action"],
                        }
                    time.sleep(0.02)

            final = self._snapshot()
            return self._reply(
                final,
                error=(
                    f"发送 E+F+A 权限切换脉冲 {attempts} 次后仍未确认切到 {target_label}（当前 {final['authority']}）。"
                    "请检查 rl_control.service 是否正常接收 /sbus_data/event，或直接使用物理遥控器 E下+F下+A。"
                ),
                next_action="检查 rl_control.service 日志或使用物理遥控器 E下+F下+A",
            )
        finally:
            self._fsm_active = None
            self._fsm_busy.release()

    # ── Async enter_fixed_pose worker (D key) ────────────────────────────────

    def _launch_enter_fixed_pose(self) -> dict:
        if not self._fsm_busy.acquire(blocking=False):
            return {
                "error": f"当前有模式切换任务（{self._fsm_active}）正在执行，请等待完成。",
                "next_action": "等待当前模式切换完成",
            }
        action_id = f"omni_fsm_{uuid4().hex[:8]}"
        self._fsm_active = action_id
        try:
            t = threading.Thread(
                target=self._run_enter_fixed_pose_worker,
                args=(action_id,),
                daemon=True,
                name=f"omni_fixed_pose_{action_id}",
            )
            t.start()
        except Exception as exc:
            self._fsm_active = None
            self._fsm_busy.release()
            return {"error": f"Failed to launch enter_fixed_pose: {exc}"}
        return {
            "status": "executing",
            "mode": "enter_fixed_pose",
            "action_id": action_id,
            "note": (
                f"已下发 D 键回零站立脉冲，正在等待约 {self._fixed_pose_ramp_s:.1f} 秒回零斜坡完成，"
                "请保持扶机/吊架安全。"
            ),
        }

    def _run_enter_fixed_pose_worker(self, action_id: str) -> None:
        status = "error"
        result: dict[str, Any] = {"mode": "enter_fixed_pose"}
        try:
            deadline = time.monotonic() + self._sbus_pulse_timeout_s
            confirmed = False
            ramp_started = False
            attempts = 0
            while time.monotonic() < deadline and attempts < 8:
                if hasattr(self._hub, "is_env_stopped_latched") and self._hub.is_env_stopped_latched():
                    result["error"] = "回零过程中已触发 emergency_stop 锁死，中止操作。"
                    return
                attempts += 1
                sent = self._send_sbus_pulse(
                    {"d": 1, "key_event_new": SbusKeyEvent.KEY_D_DOWN, "key_event_old": SbusKeyEvent.KEY_D_UP},
                    {"d": -1, "key_event_new": SbusKeyEvent.KEY_D_UP, "key_event_old": SbusKeyEvent.KEY_D_DOWN},
                    hold_s=0.04,
                )
                if not sent:
                    result["error"] = "无法发布 /sbus_data/event（SbusData 发布器不可用）。请使用物理遥控器 D 键回零。"
                    return
                wait_end = min(deadline, time.monotonic() + 0.25)
                while time.monotonic() < wait_end:
                    snap = self._snapshot()
                    if snap["env_stopped_latched"]:
                        result["error"] = "回零过程中已触发 emergency_stop 锁死，中止操作。"
                        return
                    estop_err = self._estop_gate_error(snap)
                    if estop_err is not None:
                        result["error"] = f"回零过程中触发急停保护：{estop_err}"
                        return
                    if snap["fsm_state"] == FSM_FIXED_POSE:
                        confirmed = True
                        break
                    if snap["fsm_state"] == FSM_TRANSITIONAL:
                        ramp_started = True
                        break
                    time.sleep(0.03)
                if confirmed or ramp_started:
                    break

            # Hold through FixedPose interpolation ramp while watching safety & confirmation
            if (confirmed or ramp_started) and self._fixed_pose_ramp_s > 0.0:
                ramp_end = time.monotonic() + self._fixed_pose_ramp_s
                while time.monotonic() < ramp_end:
                    s2 = self._snapshot()
                    if s2["env_stopped_latched"]:
                        result["error"] = "回零斜坡期间已触发 emergency_stop 锁死，中止操作。"
                        return
                    estop_err2 = self._estop_gate_error(s2)
                    if estop_err2 is not None:
                        result["error"] = f"回零斜坡期间触发急停：{estop_err2}"
                        return
                    if s2["fsm_state"] == FSM_FIXED_POSE:
                        confirmed = True
                    if s2["fsm_state"] == FSM_PASSIVE and confirmed:
                        result["error"] = "回零期间机器人退回了 PASSIVE，请检查硬件/遥控器 C 键。"
                        return
                    time.sleep(min(0.1, max(0.01, ramp_end - time.monotonic())))

            # Post-ramp settle poll: omni-87's real D-key ramp takes ~2.3-2.5s before
            # key_ids converge within <= 0.005 rad of FixedPose target; poll briefly so
            # slight ramp jitter never triggers a false "transitional" error.
            if ramp_started and not confirmed and self._fixed_pose_settle_s > 0.0:
                settle_end = time.monotonic() + self._fixed_pose_settle_s
                while time.monotonic() < settle_end:
                    s3 = self._snapshot()
                    if s3["env_stopped_latched"]:
                        result["error"] = "回零收敛期间已触发 emergency_stop 锁死，中止操作。"
                        return
                    estop_err3 = self._estop_gate_error(s3)
                    if estop_err3 is not None:
                        result["error"] = f"回零收敛期间触发急停：{estop_err3}"
                        return
                    if s3["fsm_state"] == FSM_FIXED_POSE:
                        confirmed = True
                        break
                    if s3["fsm_state"] == FSM_PASSIVE:
                        result["error"] = "回零收敛期间机器人退回了 PASSIVE，请检查硬件/遥控器 C 键。"
                        return
                    time.sleep(min(0.05, max(0.01, settle_end - time.monotonic())))

            final = self._snapshot()
            if final["fsm_state"] == FSM_FIXED_POSE:
                confirmed = True

            # NEVER fabricate tracked FSM_FIXED_POSE when telemetry never confirmed the transition!
            if not confirmed:
                solution = (
                    "请检查：① 宿主机 rl_control.service 是否正在运行并正常接收 /sbus_data/event；"
                    "② 机器人是否处于 PASSIVE + MANUAL 权限且急停未触发；"
                    "③ 可先尝试物理遥控器按 D 键确认本体是否响应。"
                )
                status = "error"
                result = {
                    "mode": "enter_fixed_pose",
                    "error": (
                        f"已发送 {attempts} 次 D 键回零脉冲，但遥测未确认切入 FIXEDPOSE"
                        f"（当前实测状态仍为 {final['fsm_state']} / {final['walk_mode_name']}）。"
                    ),
                    "solution": solution,
                    "next_action": solution,
                    "confirmed_by_telemetry": False,
                    "fsm_state": final["fsm_state"],
                    "walk_mode": final["walk_mode"],
                    "walk_mode_name": final["walk_mode_name"],
                    "authority": final["authority"],
                    "attempts": attempts,
                }
                return

            if final["walk_mode"] == WalkMode.STOP and hasattr(self._hub, "set_tracked_fsm_state"):
                self._hub.set_tracked_fsm_state(FSM_FIXED_POSE)

            # Hard verification: physical leg joints MUST track FixedPose targets after the ramp
            diag, tracking_err_rad = self._diagnose_leg_actuation(return_error=True)
            if diag is not None:
                status = "error"
                result = {
                    "mode": "enter_fixed_pose",
                    "error": diag["error"],
                    "solution": diag["solution"],
                    "next_action": diag["next_action"],
                    "cause": diag["cause"],
                    "fsm_state": final["fsm_state"],
                    "authority": final["authority"],
                    "confirmed_by_telemetry": confirmed,
                    "ramp_s": self._fixed_pose_ramp_s,
                }
                for extra_k in (
                    "max_leg_tracking_error_rad",
                    "worst_joint",
                    "min_leg_voltage_v",
                    "max_leg_abs_current_a",
                    "max_leg_abs_torque_nm",
                    "faults",
                ):
                    if extra_k in diag:
                        result[extra_k] = diag[extra_k]
                return

            status = "completed"
            result["fsm_state"] = final["fsm_state"]
            result["authority"] = final["authority"]
            result["confirmed_by_telemetry"] = confirmed
            result["ramp_s"] = self._fixed_pose_ramp_s
            if tracking_err_rad is not None:
                result["max_leg_tracking_error_rad"] = round(tracking_err_rad, 4)
            result["next_action"] = final["recommended_next_action"]
        except Exception as exc:
            result["error"] = f"{type(exc).__name__}: {exc}"
        finally:
            self._fsm_active = None
            self._fsm_busy.release()
            self._acp_notify(action_id, status, result, tool="switch_mode")

    # ── Async enter_loco worker (SetMotionMode(3)) ───────────────────────────

    def _launch_enter_loco(self, start_fsm: str, start_walk_mode: int) -> dict:
        if not self._fsm_busy.acquire(blocking=False):
            return {
                "error": f"当前有模式切换任务（{self._fsm_active}）正在执行，请等待完成。",
                "next_action": "等待当前模式切换完成",
            }
        action_id = f"omni_fsm_{uuid4().hex[:8]}"
        self._fsm_active = action_id
        try:
            t = threading.Thread(
                target=self._run_enter_loco_worker,
                args=(action_id, start_fsm, start_walk_mode),
                daemon=True,
                name=f"omni_enter_loco_{action_id}",
            )
            t.start()
        except Exception as exc:
            self._fsm_active = None
            self._fsm_busy.release()
            return {"error": f"Failed to launch mode transition: {exc}"}
        return {
            "status": "executing",
            "mode": "enter_loco",
            "from_fsm_state": start_fsm,
            "from_walk_mode": start_walk_mode,
            "from_walk_mode_name": walk_mode_name(start_walk_mode),
            "action_id": action_id,
        }

    def _diagnose_leg_actuation(self, *, return_error: bool = False) -> Any:
        """Fail-closed check that physical legs follow `/body/cmd_ctrl` in FIXEDPOSE.

        Returns None (or `(None, max_err)` when `return_error=True`) ONLY when BOTH
        `/body/cmd_ctrl` and `/body/status` are fresh (`<= self._leg_telemetry_stale_s`),
        contain primary leg joints (51, 54, 61, 64), and track within `_max_fixed_pose_tracking_err_rad`.
        Missing/stale telemetry fails closed with `cause="telemetry_unavailable"`.
        """
        def _ret(diag: dict[str, Any] | None, err_val: float | None = None):
            return (diag, err_val) if return_error else diag

        cmd_ctrl, cmd_age = (
            self._hub.get_cmd_ctrl()
            if hasattr(self._hub, "get_cmd_ctrl")
            else (None, None)
        )
        body, body_age = self._hub.get_body()
        stale_limit = self._leg_telemetry_stale_s
        missing_parts: list[str] = []
        if cmd_ctrl is None:
            missing_parts.append("/body/cmd_ctrl 缺失")
        elif cmd_age is not None and cmd_age > stale_limit:
            missing_parts.append(f"/body/cmd_ctrl 已过期 ({cmd_age:.2f}s > {stale_limit:.1f}s)")
        if body is None:
            missing_parts.append("/body/status 缺失")
        elif body_age is not None and body_age > stale_limit:
            missing_parts.append(f"/body/status 已过期 ({body_age:.2f}s > {stale_limit:.1f}s)")
        if missing_parts:
            reason_str = "，".join(missing_parts)
            solution = (
                "1) 保持扶机/吊架安全，切勿松手；"
                "2) 检查宿主机 body_control.service（/body/status）与 rl_control.service（/body/cmd_ctrl）"
                "是否均在运行且 FastDDS SHM/信号量权限正常；"
                "3) 建议整机重启机器人（或宿主机重启 body_control 与 rl_control 后重启驱动容器），待实时遥测恢复后重试。"
            )
            return _ret({
                "cause": "telemetry_unavailable",
                "error": (
                    f"无法验证腿部关节是否实际出力跟踪 FIXEDPOSE（Fail-Closed：{reason_str}），"
                    "拒绝继续切换。"
                ),
                "solution": solution,
                "next_action": solution,
            })

        motors_by_id = body.get("motors_by_id") or {}
        leg_ids = PRIMARY_LEG_MOTOR_IDS
        present = [mid for mid in leg_ids if mid in cmd_ctrl and mid in motors_by_id]
        if len(present) < len(leg_ids):
            missing_ids = [mid for mid in leg_ids if mid not in present]
            solution = (
                "1) 保持扶机/吊架安全；"
                "2) 检查 motors 卡片与宿主机 body_control.service / rl_control.service 是否上报全部 21 个关节；"
                "3) 必要时重启机器人后再重新执行 enter_fixed_pose。"
            )
            return _ret({
                "cause": "telemetry_unavailable",
                "error": (
                    f"腿部关键关节遥测不完整（缺少电机 ID {missing_ids}，Fail-Closed），"
                    "无法确认腿部已实际出力跟踪 FIXEDPOSE，拒绝继续切换。"
                ),
                "solution": solution,
                "next_action": solution,
            })

        errs = {mid: abs(float(cmd_ctrl[mid]) - float(motors_by_id[mid]["q"])) for mid in present}
        max_mid = max(errs, key=lambda m: errs[m])
        max_err = errs[max_mid]

        cmd_kp, _ = (
            self._hub.get_cmd_ctrl_kp()
            if hasattr(self._hub, "get_cmd_ctrl_kp")
            else (None, None)
        )
        leg_kps = {mid: float(cmd_kp[mid]) for mid in present if cmd_kp and mid in cmd_kp}
        faults = [
            f"{motors_by_id[mid].get('name', mid)}(err={int(motors_by_id[mid].get('error', 0))})"
            for mid in present
            if int(motors_by_id[mid].get("error", 0)) != 0
        ]
        volts = [float(motors_by_id[mid].get("voltage", 0.0)) for mid in present]
        min_volt = min(volts) if volts else 0.0
        max_abs_curr = max(abs(float(motors_by_id[mid].get("current", 0.0))) for mid in present)
        max_abs_tau = max(abs(float(motors_by_id[mid].get("tau", 0.0))) for mid in present)
        worst_name = str(motors_by_id[max_mid].get("name", f"motor_{max_mid}"))

        # Positive actuation checks run BEFORE accepting small tracking error, so a faulted,
        # unpowered, or zero-torque robot resting near FixedPose angles can NEVER pass healthy.
        if faults:
            fault_str = ", ".join(faults)
            solution = (
                "1) 确认有人扶稳或安全放平机器人；"
                "2) 排查急停、过流或过温原因并断电重启机器人清除电机报错；"
                "3) 开机后确认 motors 卡片 fault_count=0 再重新执行 enter_fixed_pose。"
            )
            return _ret({
                "cause": "motor_fault",
                "max_leg_tracking_error_rad": round(max_err, 4),
                "worst_joint": worst_name,
                "faults": fault_str,
                "error": (
                    f"腿部关节检测到电机报错：{fault_str}（{worst_name} 跟踪误差 {max_err:.2f} rad），"
                    "拒绝继续切换。"
                ),
                "solution": solution,
                "next_action": solution,
            }, max_err)

        if min_volt < self._MIN_LEG_VOLTAGE_V:
            solution = (
                "1) 检查电池开关是否开启、主电池是否插紧及急停按钮是否复位；"
                "2) 查看 battery 卡片确认电压恢复至 42 V 以上；"
                "3) 供电恢复后重启宿主机 body_control.service 与 rl_control.service（或整机重启）再重试。"
            )
            return _ret({
                "cause": "low_motor_voltage",
                "max_leg_tracking_error_rad": round(max_err, 4),
                "worst_joint": worst_name,
                "min_leg_voltage_v": round(min_volt, 2),
                "error": (
                    f"腿部电机供电电压异常（最低 {min_volt:.1f} V < {self._MIN_LEG_VOLTAGE_V:.0f} V，"
                    f"{worst_name} 跟踪误差 {max_err:.2f} rad），关节无法上电出力，拒绝继续切换。"
                ),
                "solution": solution,
                "next_action": solution,
            }, max_err)

        if len(leg_kps) < len(present) or min(leg_kps.values()) <= self._MIN_LEG_KP:
            min_kp = min(leg_kps.values()) if leg_kps else 0.0
            solution = (
                "1) 保持扶机/吊架安全，切勿松手；"
                "2) 当前腿部控制刚度 kp 为 0 或缺失（零力矩被动状态），请先确认处于 MANUAL + PASSIVE 后重新执行 "
                "switch_mode(mode='enter_fixed_pose', password=...) 或遥控器按 D 键重新回零上刚度。"
            )
            return _ret({
                "cause": "zero_stiffness_passive",
                "max_leg_tracking_error_rad": round(max_err, 4),
                "worst_joint": worst_name,
                "min_leg_kp": round(min_kp, 4),
                "error": (
                    f"腿部关键关节控制刚度异常（min_kp={min_kp:.3f} <= {self._MIN_LEG_KP:.3f}），"
                    "无法确认机器人已上刚度持姿（即使关节角度恰好接近 FIXEDPOSE 目标），拒绝继续切换。"
                ),
                "solution": solution,
                "next_action": solution,
            }, max_err)

        if max_err <= self._max_fixed_pose_tracking_err_rad:
            if max_abs_curr < self._MIN_HOLD_CURRENT_A and max_abs_tau < self._MIN_HOLD_TORQUE_NM:
                solution = (
                    "1) 保持扶机/吊架安全，切勿松手；"
                    "2) 当前腿部虽接近 FIXEDPOSE 角度，但实测电流与力矩均接近零（疑似被动/未使能或 /body/cmd_ctrl 未生效）；"
                    "3) 请先调用 switch_mode(mode='return_passive', password=...) 或重启宿主机 body_control/rl_control 后重新执行 enter_fixed_pose。"
                )
                return _ret({
                    "cause": "no_holding_effort",
                    "max_leg_tracking_error_rad": round(max_err, 4),
                    "worst_joint": worst_name,
                    "max_leg_current_a": round(max_abs_curr, 3),
                    "max_leg_torque_nm": round(max_abs_tau, 3),
                    "error": (
                        f"腿部虽接近 FIXEDPOSE 目标角（误差 {max_err:.2f} rad），但实测持姿电流/力矩接近零"
                        f"（max|I|={max_abs_curr:.2f} A < {self._MIN_HOLD_CURRENT_A:.2f} A 且 "
                        f"max|tau|={max_abs_tau:.2f} Nm < {self._MIN_HOLD_TORQUE_NM:.2f} Nm），"
                        "无法确认腿部已真实上电出力，拒绝继续切换。"
                    ),
                    "solution": solution,
                    "next_action": solution,
                }, max_err)
            return _ret(None, max_err)

        if max_abs_curr >= self._OBSTRUCTION_CURRENT_A or max_abs_tau >= self._OBSTRUCTION_TORQUE_NM:
            solution = (
                "1) 检查机器人的腿部/脚部是否被吊架、地面或障碍物顶住卡滞；"
                "2) 确认机器人悬空或扶正站稳无机械干涉；"
                "3) 如需重新归零，请先在护机下调用 switch_mode(mode='return_passive', password=...) 退回 PASSIVE，排除阻挡后再执行 enter_fixed_pose。"
            )
            return _ret({
                "cause": "leg_obstructed",
                "max_leg_tracking_error_rad": round(max_err, 4),
                "worst_joint": worst_name,
                "min_leg_voltage_v": round(min_volt, 2),
                "max_leg_abs_current_a": round(max_abs_curr, 3),
                "max_leg_abs_torque_nm": round(max_abs_tau, 3),
                "error": (
                    f"腿部电机已在出力（最大电流 {max_abs_curr:.2f} A / 力矩 {max_abs_tau:.2f} Nm），"
                    f"但未到达 FIXEDPOSE 目标角（{worst_name} 误差 {max_err:.2f} rad > "
                    f"{self._max_fixed_pose_tracking_err_rad:.2f} rad），疑似机械受阻或卡滞，拒绝继续切换。"
                ),
                "solution": solution,
                "next_action": solution,
            }, max_err)

        solution = (
            "请在确保机器人已有人扶机/吊架托稳或安全退回 PASSIVE 放平的前提下，按以下任一方案恢复后再重新回零："
            "① 整机重启机器人（推荐：开机后驱动容器会自动按正确顺序设置 root:nvidia 0660 FastDDS SHM/信号量权限并拉起 body_control 和 rl_control）；"
            "② 确认已扶稳/放平后，宿主机 SSH 执行：sudo systemctl stop rl_control.service && sudo systemctl restart body_control.service，"
            "随后重启驱动容器（或手动执行 sudo chgrp nvidia /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_* && "
            "sudo chmod 0660 /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_* && sudo systemctl start rl_control.service）。"
        )
        return _ret({
            "cause": "cmd_ctrl_not_actuated",
            "max_leg_tracking_error_rad": round(max_err, 4),
            "worst_joint": worst_name,
            "min_leg_voltage_v": round(min_volt, 2),
            "max_leg_abs_current_a": round(max_abs_curr, 3),
            "max_leg_abs_torque_nm": round(max_abs_tau, 3),
            "error": (
                f"rl_control 已切入 FIXEDPOSE，但物理腿部关节未实际出力跟踪指令"
                f"（{worst_name} 误差 {max_err:.2f} rad > {self._max_fixed_pose_tracking_err_rad:.2f} rad，"
                f"电压 {min_volt:.1f} V 正常但实测最大电流仅 {max_abs_curr:.2f} A / 力矩 {max_abs_tau:.2f} Nm），拒绝继续进入行走模式。"
                "常见原因：body_control 未收到 rl_control 发布的 /body/cmd_ctrl（例如升级驱动镜像后未重启宿主机服务，"
                "旧进程仍沿用无权访问 /dev/shm/sem.fastrtps_* 信号量锁的断开通道）。"
            ),
            "solution": solution,
            "next_action": solution,
        }, max_err)

    def _actuation_refusal(self, snap: dict, diag: dict[str, Any]) -> dict:
        extra = {
            k: diag[k]
            for k in (
                "cause",
                "max_leg_tracking_error_rad",
                "worst_joint",
                "min_leg_voltage_v",
                "max_leg_abs_current_a",
                "max_leg_abs_torque_nm",
                "faults",
            )
            if k in diag
        }
        return self._reply(
            snap,
            error=diag["error"],
            solution=diag["solution"],
            next_action=diag["next_action"],
            **extra,
        )

    def _cmd_ctrl_left_static_fixed_pose(self) -> bool:
        """True when live /body/cmd_ctrl has moved away from static FixedPose default angles."""
        if not hasattr(self._hub, "get_cmd_ctrl"):
            return False
        cmd_ctrl, age = self._hub.get_cmd_ctrl()
        if cmd_ctrl is None or age is None or age > self._leg_telemetry_stale_s:
            return False
        key_ids = PRIMARY_LEG_MOTOR_IDS
        present = [mid for mid in key_ids if mid in cmd_ctrl and mid in FIXED_POSE_TARGET_BY_MOTOR_ID]
        if not present:
            return False
        err_default = max(abs(cmd_ctrl[mid] - FIXED_POSE_TARGET_BY_MOTOR_ID[mid]) for mid in present)
        # Measured on omni-87 (1,956 standing LOCOMODE samples): key |cmd - default| >= 0.0283 rad
        # vs 0.0000 rad in FixedPose; 0.015 rad sits cleanly between them.
        return err_default > 0.015

    def _run_enter_loco_worker(self, action_id: str, start_fsm: str, start_walk_mode: int) -> None:
        status = "error"
        result: dict[str, Any] = {
            "mode": "enter_loco",
            "from_fsm_state": start_fsm,
            "from_walk_mode": start_walk_mode,
        }
        try:
            self._send_zero_burst(count=2, gap_s=0.02)
            resp = self._backend.call_set_motion_mode(SetModeRequest.LOCO, swing_arm=False)
            result["service_response"] = resp
            if not resp.get("success"):
                result["error"] = resp.get("error") or f"SetMotionMode(LOCO) rejected (error_code={resp.get('error_code')})"
                return

            deadline = time.monotonic() + self._enter_loco_timeout_s
            while time.monotonic() < deadline:
                snap = self._snapshot()
                if snap["env_stopped_latched"]:
                    result["error"] = "Emergency stop latched during enter_loco"
                    result["walk_mode"] = snap["walk_mode"]
                    return
                estop_err = self._estop_gate_error(snap)
                if estop_err is not None:
                    result["error"] = f"E-stop gate tripped during enter_loco: {estop_err}"
                    result["walk_mode"] = snap["walk_mode"]
                    return
                if snap["authority"] != "AUTO":
                    result["error"] = "Authority reverted to MANUAL during enter_loco"
                    result["walk_mode"] = snap["walk_mode"]
                    return

                entered_loco = snap["fsm_state"] == FSM_LOCO_MODE
                # On omni-87 where libcommunication.so leaves walk_mode==0 for all 4 policies,
                # confirm LOCOMODE entry once live /body/cmd_ctrl leaves static FixedPose angles.
                if not entered_loco and snap["walk_mode"] == WalkMode.STOP and self._cmd_ctrl_left_static_fixed_pose():
                    if hasattr(self._hub, "set_tracked_fsm_state"):
                        self._hub.set_tracked_fsm_state(FSM_LOCO_MODE)
                    entered_loco = True

                if entered_loco:
                    if self._enter_loco_settle_s > 0.0:
                        settle_end = time.monotonic() + self._enter_loco_settle_s
                        while time.monotonic() < settle_end:
                            s2 = self._snapshot()
                            if s2["env_stopped_latched"]:
                                result["error"] = "Emergency stop latched during enter_loco settle"
                                result["walk_mode"] = s2["walk_mode"]
                                return
                            self._backend.publish_velocity(0.0, 0.0, 0.0)
                            estop_err2 = self._estop_gate_error(s2)
                            if estop_err2 is not None:
                                result["error"] = f"E-stop gate tripped during enter_loco settle: {estop_err2}"
                                result["walk_mode"] = s2["walk_mode"]
                                return
                            if s2["authority"] != "AUTO":
                                result["error"] = "Authority reverted to MANUAL during enter_loco settle"
                                result["walk_mode"] = s2["walk_mode"]
                                return
                            if not s2["balanced"]:
                                result["error"] = f"Left LOCOMODE during settle (now {s2['fsm_state']})"
                                result["walk_mode"] = s2["walk_mode"]
                                return
                            time.sleep(0.1)
                    final_ok = self._snapshot()
                    status = "completed"
                    result["fsm_state"] = final_ok["fsm_state"]
                    result["walk_mode"] = final_ok["walk_mode"]
                    result["walk_mode_name"] = final_ok["walk_mode_name"]
                    result["settled_s"] = self._enter_loco_settle_s
                    result["next_action"] = final_ok["recommended_next_action"]
                    return
                if snap["fsm_state"] == FSM_PASSIVE and start_fsm != FSM_PASSIVE:
                    result["error"] = f"Robot dropped to {snap['fsm_state']} during enter_loco"
                    result["walk_mode"] = snap["walk_mode"]
                    return
                time.sleep(0.15)

            final = self._snapshot()
            result["fsm_state"] = final["fsm_state"]
            result["walk_mode"] = final["walk_mode"]
            result["walk_mode_name"] = final["walk_mode_name"]
            result["error"] = (
                f"Timed out after {self._enter_loco_timeout_s}s waiting for LOCOMODE "
                f"(current={final['fsm_state']}/{final['walk_mode_name']})"
            )
        except Exception as exc:
            result["error"] = f"{type(exc).__name__}: {exc}"
        finally:
            self._fsm_active = None
            self._fsm_busy.release()
            self._acp_notify(action_id, status, result, tool="switch_mode")

    # ── Recoverable return_passive (C key) ───────────────────────────────────

    def _handle_return_passive(self) -> dict:
        if not self._fsm_busy.acquire(blocking=False):
            return {
                "error": f"当前有模式切换任务（{self._fsm_active}）正在执行，请等待完成（紧急情况请直接调用 emergency_stop）。",
                "next_action": "等待完成，或紧急时直接调用 switch_mode(mode='emergency_stop')",
            }
        self._fsm_active = "return_passive"
        try:
            start_snap = self._snapshot()
            start_wm = start_snap.get("walk_mode")
            self._cancel_active_move(send_zero=True)

            confirmed = False
            attempts = 0
            max_attempts = 2
            while attempts < max_attempts and not confirmed:
                attempts += 1
                sent = self._send_sbus_pulse(
                    {"c": 1, "key_event_new": SbusKeyEvent.KEY_C_DOWN, "key_event_old": SbusKeyEvent.KEY_C_UP},
                    {"c": -1, "key_event_new": SbusKeyEvent.KEY_C_UP, "key_event_old": SbusKeyEvent.KEY_C_DOWN},
                    hold_s=0.04,
                )
                if not sent:
                    return {
                        "error": "无法发布 /sbus_data/event（SbusData 发布器不可用）。请按遥控器 C 键或紧急时调用 emergency_stop。",
                        "next_action": "按物理遥控器 C 键，或紧急时调用 emergency_stop",
                    }
                # Poll for REAL telemetry confirmation before reporting `confirmed_by_telemetry=True`.
                # Even though our own `/sbus_data/event` pulse echoes into `_update_tracked_fsm_from_sbus_locked`,
                # `resolve_fsm_state()` never trusts uncorroborated tracked state for PASSIVE — it only
                # returns FSM_PASSIVE when corroborated by live `/body/cmd_ctrl` (or a walk_mode change).
                wait_end = time.monotonic() + 0.25
                while time.monotonic() < wait_end:
                    s = self._snapshot()
                    if s["fsm_state"] == FSM_PASSIVE and s["authority"] == "MANUAL":
                        confirmed = True
                        break
                    # Standard firmware where walk_mode transitions from non-zero -> STOP (0) + MANUAL
                    if (
                        start_wm not in (None, WalkMode.STOP)
                        and s["walk_mode"] == WalkMode.STOP
                        and s["authority"] == "MANUAL"
                    ):
                        confirmed = True
                        break
                    time.sleep(0.03)

            if confirmed:
                if hasattr(self._hub, "set_tracked_fsm_state"):
                    self._hub.set_tracked_fsm_state(FSM_PASSIVE)
                final = self._snapshot()
                return {
                    "status": "completed",
                    "mode": "return_passive",
                    "confirmed_by_telemetry": True,
                    "fsm_state": final["fsm_state"],
                    "authority": final["authority"],
                    "recoverable": True,
                    "attempts": attempts,
                    "note": "已发送 C 键并经遥测确认退回可恢复的 PASSIVE 阻尼保护态（未触发不可逆锁死，无需重启 rl_control）。",
                    "next_action": final["recommended_next_action"],
                }

            # Telemetry did NOT confirm PASSIVE — report the real unconfirmed state!
            final = self._snapshot()
            solution = (
                "请保持扶机/吊架保护，检查 rl_control.service 是否正常接收 /sbus_data/event，"
                "或直接使用物理遥控器按 C 键退回 PASSIVE；如遇紧急情况请立即调用 switch_mode(mode='emergency_stop')。"
            )
            return self._reply(
                final,
                error=(
                    f"已发送 {attempts} 次 C 键退回 PASSIVE 脉冲，但遥测未确认切入 PASSIVE"
                    f"（当前实测仍为 {final['fsm_state']} / {final['authority']}）。机器人可能仍在维持平衡，切勿松手护机。"
                ),
                solution=solution,
                next_action="使用物理遥控器按 C 键，或紧急时调用 switch_mode(mode='emergency_stop')",
                mode="return_passive",
                confirmed_by_telemetry=False,
                attempts=attempts,
            )
        finally:
            self._fsm_active = None
            self._fsm_busy.release()

    # ── MCP dispatch ─────────────────────────────────────────────────────────

    def get_info_snapshot(self) -> dict:
        """Explicit state accessor."""
        snap = self._snapshot()
        with self._move_lock:
            snap["moving"] = self._move_active
            snap["cmd_vel"] = list(self._move_vel)
        return {"state": "ready", **snap}

    def stop_walking(self) -> dict:
        """Safe balanced stop (zero velocity, never triggers damping latch)."""
        had_move = self._cancel_active_move(send_zero=True)
        return {
            "state": "idle",
            "stopped": True,
            "had_active_move": had_move,
            "mode_note": "Zero velocity sent; robot remains balanced in LOCOMODE",
        }

    def dispatch(self, action: str, args: dict) -> dict | None:
        if action == "config":
            # Defense-in-depth password update gate:
            # 1) Reject any LLM-traced (`_trace_id`) or mode-piggybacked call.
            # 2) Allow bootstrapping from empty (fresh deploy or container restart restore from
            #    dashboard ⚙) and idempotent same-password replays, but once a password is active,
            #    require matching `current_password` to rotate it — so protection does not rely
            #    solely on Agent Core's `_trace_id` injection.
            # Cross-repo provenance: Agent Core stamps `_trace_id` on every LLM tool call
            # (agent-core/src/event/llm.py:3081, re-attached at mcp_client.py:1057-1059),
            # whereas dashboard ⚙ saves and reconnect restores dispatch `{"action": "config",
            # "password": "..."}` with neither `_trace_id` nor `mode` (verified live on omni-87
            # and asserted in tests/test_omni_driver.py::test_switch_mode_password_protection_and_config_update).
            if args.get("_trace_id") or args.get("mode"):
                return {
                    "error": (
                        "禁止通过大模型工具调用修改操作员安全密码；"
                        "请由操作员在画布 switch_mode 卡片 ⚙ 工具级设置中配置。"
                    ),
                }
            tool_name = args.get("_tool_name")
            if "password" not in args or args["password"] is None:
                return {"status": "unchanged", "note": "No password provided"}
            if tool_name not in (None, "switch_mode"):
                return {"error": f"Tool '{tool_name}' does not accept password configuration."}
            new_pwd = str(args["password"]).strip()
            if not new_pwd:
                return {
                    "error": "操作员安全密码不能为空，受保护模式切换保持锁定（Fail-Closed）。",
                }
            if not self._mode_switch_password:
                self._mode_switch_password = new_pwd
            elif self._const_time_eq(new_pwd, self._mode_switch_password):
                pass
            else:
                cur = str(args.get("current_password") or "").strip()
                if not cur or not self._const_time_eq(cur, self._mode_switch_password):
                    return {
                        "error": (
                            "安全密码已生效，修改已有密码需提供匹配的 current_password"
                            "（或在画布 switch_mode ⚙ 中保存新密码后重启驱动容器生效）。"
                        ),
                    }
                self._mode_switch_password = new_pwd
            return {"status": "configured"}
        if action == "start":
            return {"state": "ready"}
        if action == "stop":
            self._cancel_active_move(send_zero=True)
            return {"state": "idle"}
        if action == "info":
            return self.get_info_snapshot()

        if action == "get_motion_state":
            return self._snapshot()

        if action == "stop_move":
            return self.stop_walking()

        if action == "move":
            try:
                vx = float(args.get("vx", 0.0))
                vy = float(args.get("vy", 0.0))
                vyaw_deg = float(args.get("vyaw", 0.0))
                raw_dur = args.get("duration")
                duration = self._default_move_duration_s if raw_dur is None else float(raw_dur)
            except (TypeError, ValueError):
                return {"error": "Motion parameters must be numeric"}
            if not all(math.isfinite(v) for v in (vx, vy, vyaw_deg, duration)):
                return {"error": "Motion parameters must be finite"}

            if duration > self._max_move_duration_s:
                return {
                    "error": f"duration={duration}s exceeds max_move_duration_s={self._max_move_duration_s}s",
                }

            ok, snap = self._check_loco_walk_admission()
            if not ok:
                return snap

            vx = max(-self._max_vx_bwd, min(self._max_vx_fwd, vx))
            vy = max(-self._max_vy, min(self._max_vy, vy))
            vyaw_deg = max(-self._max_vyaw_deg, min(self._max_vyaw_deg, vyaw_deg))
            vyaw_rad = math.radians(vyaw_deg)

            with self._move_lock:
                prev_thread = self._move_thread
                prev_vel_done = self._move_vel_done
            self._cancel_active_move(send_zero=False)
            if (
                prev_thread is not None
                and prev_thread.is_alive()
                and (prev_vel_done is None or not prev_vel_done.is_set())
            ):
                return {
                    "error": "上一次移动任务的速度发布线程尚未退出，已拒绝启动并发移动以防速度冲突。",
                }

            cancel = threading.Event()
            vel_done = threading.Event()
            # Matches unitree/g1/device.py: continuous moves (duration <= 0) enter an
            # unbounded motion state until `stop_move`, so omit `action_id` and let
            # Agent Core skip registering an ACP completion barrier (which would
            # otherwise block `stop_move` on the shared `base` resource).
            action_id = f"omni_move_{uuid4().hex[:8]}" if duration > 0.0 else None
            thread = threading.Thread(
                target=self._run_move_loop,
                args=(vx, vy, vyaw_rad, duration, cancel, action_id, vel_done),
                daemon=True,
                name="omni_loco_move",
            )
            with self._move_lock:
                self._move_cancel = cancel
                self._move_vel_done = vel_done
                self._move_thread = thread
                self._move_active = True
                self._move_action_id = action_id
                self._move_vel = (vx, vy, vyaw_rad)
            thread.start()

            out = {
                "state": "moving",
                "vx": vx,
                "vy": vy,
                "vyaw": vyaw_deg,
                "vyaw_unit": "deg/s",
                "vyaw_rad_s": round(vyaw_rad, 4),
                "duration": duration,
            }
            if action_id is not None:
                out["action_id"] = action_id
            return out

        # ── switch_mode (x-action-params split or legacy mode= arg) ──────────
        if action == "switch_mode" or action in self._SWITCH_MODES:
            mode = action if action != "switch_mode" else str(args.get("mode", "")).strip()
            return self._handle_switch_mode(mode, args)

        tool_label = str(args.get("_tool_name") or "loco")
        return {"error": f"Unknown action '{action}' for tool '{tool_label}'"}

    def _handle_switch_mode(self, mode: str, args: dict) -> dict:
        if mode == "get_current_mode":
            return self._snapshot()

        if mode == "emergency_stop":
            # NEVER requires password; unconditional & synchronous.
            # Signal move cancellation non-blocking FIRST, then issue SetMotionMode(STOP)
            # immediately with ZERO thread-join or zero-burst delay; join & send zero afterwards.
            with self._move_lock:
                if self._move_cancel is not None:
                    self._move_cancel.set()
            resp = self._backend.call_set_motion_mode(SetModeRequest.STOP, swing_arm=False)
            succeeded = bool(isinstance(resp, dict) and resp.get("success") is True)
            if succeeded:
                if hasattr(self._hub, "set_env_stopped_latched"):
                    self._hub.set_env_stopped_latched(True)
                if hasattr(self._hub, "set_tracked_fsm_state"):
                    self._hub.set_tracked_fsm_state(FSM_PASSIVE)
            self._cancel_active_move(send_zero=True)
            if succeeded:
                return {
                    "success": True,
                    "status": "completed",
                    "mode": "emergency_stop",
                    "service_response": resp,
                    "warning": (
                        "Emergency STOP (damping latch) confirmed by rl_control. "
                        "Balance is disabled (robot may fall) and rl_control must be restarted to recover."
                    ),
                }
            err_detail = (
                resp.get("error")
                if isinstance(resp, dict) and resp.get("error")
                else f"error_code={resp.get('error_code') if isinstance(resp, dict) else 'unknown'}"
            )
            return {
                "error": (
                    f"emergency_stop 调用失败（/hric/motion/set_motion_mode(STOP) 未成功：{err_detail}），"
                    "机器人可能仍处于平衡态！驱动已取消在途移动并发送零速停步，但未能确认进入阻尼急停。"
                ),
                "next_action": "立即按下物理急停按钮或使用遥控器按 C 键，并保持扶机/吊架保护！",
                "success": False,
                "status": "error",
                "mode": "emergency_stop",
                "service_response": resp,
            }

        if mode in self._FORBIDDEN_RAW_MODES:
            return {
                "error": (
                    f"模式 '{mode}' 未直接暴露。请使用标准安全动作："
                    "get_current_mode / enable_auto / disable_auto / enter_fixed_pose / "
                    "enter_loco / return_passive / emergency_stop（停步请用 loco.stop_move）。"
                ),
            }

        if mode not in self._SWITCH_MODES:
            return {
                "error": f"Unknown mode: '{mode}'. Available: {', '.join(self._SWITCH_MODES)}",
            }

        # Password gate for protected operations (tianyi2.0 controlled_spatial convention)
        if mode in self._PROTECTED_MODES:
            pwd_err = self._check_mode_password(args, mode)
            if pwd_err is not None:
                return {"error": pwd_err, "mode": mode, "requires_password": True}

        snap = self._snapshot()
        handlers = {
            "enable_auto": self._guard_enable_auto,
            "disable_auto": self._guard_disable_auto,
            "return_passive": self._guard_return_passive,
            "enter_fixed_pose": self._guard_enter_fixed_pose,
            "enter_loco": self._guard_enter_loco,
        }
        return handlers[mode](snap)

    def _guard_enable_auto(self, snap: dict) -> dict:
        blocked = self._check_base_guards(snap, "enable_auto", estop_prefix="无法切入 AUTO：")
        if blocked is not None:
            return blocked
        if snap["authority"] == "AUTO":
            return self._reply(snap, info="当前已是 AUTO 上位机控制权限，无需重复切换。", next_action=snap["recommended_next_action"])
        fsm = snap["fsm_state"]
        if fsm == FSM_PASSIVE:
            return self._reply(
                snap,
                error=(
                    "当前处于 PASSIVE（零力矩保护态），拒绝提前切入 AUTO："
                    "rl_control 在 AUTO 权限下会忽略 D 键回零指令，且不允许从 PASSIVE 直接 enter_loco。"
                    "请先确认有人扶机/吊架后调用 switch_mode(mode='enter_fixed_pose', password=...) 进入 FIXEDPOSE 回零站立，"
                    "再调用 enable_auto。"
                ),
                next_action="switch_mode(mode='enter_fixed_pose', password=...) -> switch_mode(mode='enable_auto', password=...) -> switch_mode(mode='enter_loco')",
            )
        if fsm == FSM_RUN_MODE:
            return self._reply(
                snap,
                error="当前处于高速 RUN_MODE（MANUAL 权限），拒绝直接切入 AUTO 交权。请先由操作员用遥控器减速停稳切回 LOCOMODE（E拨中+按A），或按 C 退回 PASSIVE。",
                next_action="遥控器减速切回 LOCOMODE 后再调用 enable_auto",
            )
        if fsm == FSM_TRANSITIONAL:
            return self._reply(snap, error=f"当前处于过渡态（{snap['walk_mode_name']}），请等待过渡完成后再切换 AUTO 权限。", next_action="等待当前过渡完成")
        if fsm not in (FSM_FIXED_POSE, FSM_LOCO_MODE):
            return self._reply(snap, error=f"当前状态为 {fsm}，仅允许在 FIXEDPOSE 或 LOCOMODE 下切入 AUTO 权限。", next_action=snap["recommended_next_action"])
        if fsm == FSM_FIXED_POSE:
            diag = self._diagnose_leg_actuation()
            if diag is not None:
                return self._actuation_refusal(snap, diag)
        return self._toggle_authority_closed_loop(True)

    def _guard_disable_auto(self, snap: dict) -> dict:
        blocked = self._check_base_guards(snap, "disable_auto", check_estop=False)
        if blocked is not None:
            return blocked
        if snap["authority"] == "MANUAL":
            return self._reply(snap, info="当前已是 MANUAL 遥控器控制权限，无需重复切换。", next_action=snap["recommended_next_action"])
        return self._toggle_authority_closed_loop(False)

    def _guard_return_passive(self, snap: dict) -> dict:
        blocked = self._check_base_guards(
            snap, "return_passive", check_estop=False,
            motion_next="检查 rl_control.service，或紧急时直接调用 switch_mode(mode='emergency_stop')",
        )
        if blocked is not None:
            return blocked
        if snap["fsm_state"] == FSM_PASSIVE and snap["authority"] == "MANUAL":
            return self._reply(snap, info="当前已在 PASSIVE 保护态（MANUAL 权限），无需重复操作。", next_action=snap["recommended_next_action"])
        return self._handle_return_passive()

    def _guard_enter_fixed_pose(self, snap: dict) -> dict:
        blocked = self._check_base_guards(snap, "enter_fixed_pose", estop_prefix="拒绝回零起立：")
        if blocked is not None:
            return blocked
        fsm = snap["fsm_state"]
        if fsm == FSM_FIXED_POSE:
            diag = self._diagnose_leg_actuation()
            if diag is not None:
                return self._actuation_refusal(snap, diag)
            return self._reply(snap, info="当前已在 FIXEDPOSE 回零站立态，无需重复回零。", next_action=snap["recommended_next_action"])
        if fsm in (FSM_LOCO_MODE, FSM_RUN_MODE):
            return self._reply(
                snap,
                error=(
                    f"当前处于 {fsm} 行走/奔跑模式，严禁直接回零（官方安全规范：行走/奔跑中不能直接按 D）。"
                    "请先调用 loco.stop_move 停步，确认有人扶机/吊架后调用 switch_mode(mode='return_passive', password=...) 回到 PASSIVE，再执行 enter_fixed_pose。"
                ),
                next_action="loco.stop_move -> switch_mode(mode='return_passive', password=...) -> switch_mode(mode='enter_fixed_pose', password=...)",
            )
        if fsm == FSM_TRANSITIONAL:
            return self._reply(snap, error=f"当前处于过渡态（{snap['walk_mode_name']}），请等待过渡完成后再操作。", next_action="等待当前状态过渡完成")
        if fsm != FSM_PASSIVE:
            return self._reply(snap, error=f"当前状态为 {fsm}，仅允许从 PASSIVE 保护态执行 enter_fixed_pose。", next_action="先在护机下调用 switch_mode(mode='return_passive', password=...) 回到 PASSIVE")
        # Critical rl_control rule (main.py:332): D key is ignored while in AUTO mode!
        if snap["authority"] != "MANUAL":
            return self._reply(
                snap,
                error=(
                    "当前处于 AUTO（上位机控制，is_console_control=true），rl_control 底层会忽略 D 键回零指令。"
                    "请先调用 switch_mode(mode='disable_auto', password=...) 切回 MANUAL 权限，再调用 enter_fixed_pose。"
                ),
                next_action="switch_mode(mode='disable_auto', password=...) -> switch_mode(mode='enter_fixed_pose', password=...)",
            )
        return self._launch_enter_fixed_pose()

    def _guard_enter_loco(self, snap: dict) -> dict:
        blocked = self._check_base_guards(snap, "enter_loco", estop_prefix="Cannot enter_loco: ")
        if blocked is not None:
            return blocked
        fsm = snap["fsm_state"]
        if fsm == FSM_LOCO_MODE:
            return self._reply(snap, info=f"当前已在 LOCOMODE 平衡行走模式（{snap['walk_mode_name']}）。", next_action=snap["recommended_next_action"])
        if fsm == FSM_TRANSITIONAL:
            return self._reply(snap, error=f"Robot is mid-transition ({snap['walk_mode_name']}). Wait for transition to finish.", next_action="等待当前过渡完成")
        if fsm == FSM_PASSIVE:
            _hint, detail_steps = self._passive_to_loco_steps(snap["authority"])
            return self._reply(snap, error=f"当前处于 PASSIVE（零力矩保护态），不能直接进 LOCOMODE。请按顺序执行：{detail_steps}", next_action=detail_steps)
        if fsm not in (FSM_FIXED_POSE, FSM_RUN_MODE):
            return self._reply(snap, error=f"当前状态 {fsm}（walk_mode={snap['walk_mode']}）不允许直接 enter_loco。", next_action=snap["recommended_next_action"])
        # Hard actuation gate: never claim/enter LOCOMODE if physical legs did not track FIXEDPOSE!
        if fsm == FSM_FIXED_POSE:
            diag = self._diagnose_leg_actuation()
            if diag is not None:
                return self._actuation_refusal(snap, diag)
        if snap["authority"] != "AUTO":
            return self._reply(
                snap,
                error=(
                    "当前处于 MANUAL（遥控器控制，is_console_control=false），rl_control 会拒绝 ROS SetMotionMode。"
                    "请先调用 switch_mode(mode='enable_auto', password=...)（或遥控器按 E下+F下+A）切换到 AUTO 权限后再执行 enter_loco。"
                ),
                next_action="switch_mode(mode='enable_auto', password=...) -> switch_mode(mode='enter_loco')",
            )
        tilt = snap.get("tilt_deg")
        if tilt is None:
            return self._reply(
                snap,
                error=(
                    "无法读取机身 IMU 姿态倾角（tilt_deg 缺失或 /body/status 已过期，Fail-Closed）。"
                    "出于安全禁止在姿态未知时进入 LOCOMODE。"
                ),
                next_action="保持扶机/吊架安全，检查宿主机 body_control.service（/body/status）恢复姿态遥测后再重试 switch_mode(mode='enter_loco')",
            )
        if tilt > self._max_enter_loco_tilt_deg:
            return self._reply(
                snap,
                error=(
                    f"机身倾角为 {tilt:.1f}°（超过安全上限 {self._max_enter_loco_tilt_deg:.1f}°，posture={snap['posture']}）。"
                    "请先扶正机器人直立站稳后再执行 enter_loco。"
                ),
                next_action="扶正机器人保持直立（倾角 <= 20°）后重试 switch_mode(mode='enter_loco')",
            )
        self._cancel_active_move(send_zero=True)
        return self._launch_enter_loco(fsm, int(snap["walk_mode"]))
