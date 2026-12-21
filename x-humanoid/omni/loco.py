"""Locomotion, safe mode switching, and unified interrupt plugins for X-humanoid Omni.

Safety & capability boundaries verified against Omni's real rl_control runtime
(deploy_omni_sim_real/main.py + PassiveMode.py + FixedPose.py + LocoMode.py):

1. /hric/robot/cmd_vel (geometry_msgs/Twist) is ONLY honored when rl_control is in
   AUTO mode (is_console_control == False, toggled by physical RC E+F+A) and in a
   balanced locomotion mode (STAND=3 / WALK=5).
2. /hric/motion/set_motion_mode (hric_msgs/SetMotionMode) maps:
     - 1 (STOP): ONE-WAY irreversible emergency damping latch (`env_stopped=True`).
       Drops balance immediately and requires restarting rl_control.
       NEVER called by ordinary `stop_move`! Reserved strictly for `emergency_stop`.
     - 3 (LOCO): Transitions FIXEDPOSE (or RUN_MODE after settle guard) -> LOCOMODE.
       Only accepted in AUTO mode; CANNOT be entered directly from PASSIVE (human
       operator must use RC button D to move PASSIVE -> FIXEDPOSE first).
3. `RUN_MODE` (high-speed up to 8 m/s) and raw `PASSIVE`/`zero_torque`/`damp` are
   deliberately NOT exposed to the Agent.
"""
from __future__ import annotations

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
    ENTER_LOCO_ALLOWED_MODES,
    LOCO_BALANCED_MODES,
    PASSIVE_MODES,
    SetModeRequest,
    TRANSITIONAL_MODES,
    WalkMode,
    walk_mode_description,
    walk_mode_name,
)


def _acp_notify(action_id: str, status: str, result: dict, tool: str = "loco") -> None:
    """POST async action completion to Agent Core's ACP endpoint."""
    import os as _os

    agent_core_url = _os.environ.get("AGENT_CORE_URL", "https://localhost:15678")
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
    """Thin ROS 2 domain-0 client for /hric/robot/cmd_vel and /hric/motion/set_motion_mode."""

    def __init__(
        self,
        ros2: Any = None,
        *,
        cmd_vel_topic: str = "/hric/robot/cmd_vel",
        set_mode_service: str = "/hric/motion/set_motion_mode",
        service_timeout_s: float = 3.0,
    ):
        self._ros2 = ros2
        self._cmd_vel_topic = cmd_vel_topic
        self._set_mode_service = set_mode_service
        self._service_timeout_s = float(service_timeout_s)

        self._lock = threading.Lock()
        self._node = None
        self._cmd_pub = None
        self._mode_client = None
        self._started = False

    def start(self) -> None:
        with self._lock:
            if self._started or self._ros2 is None:
                return
            self._started = True

        from geometry_msgs.msg import Twist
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
        self._cmd_pub = self._node.create_publisher(Twist, self._cmd_vel_topic, qos)

        try:
            from hric_msgs.srv import SetMotionMode
            self._mode_client = self._node.create_client(SetMotionMode, self._set_mode_service)
        except Exception as exc:
            print(f"[motion] WARNING: hric_msgs SetMotionMode unavailable: {exc}", flush=True)
            self._mode_client = None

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
        from geometry_msgs.msg import Twist
        msg = Twist()
        msg.linear.x = float(vx)
        msg.linear.y = float(vy)
        msg.linear.z = 0.0
        msg.angular.x = 0.0
        msg.angular.y = 0.0
        msg.angular.z = float(wz)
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
    STOP_PRIORITY = 0

    _FORBIDDEN_RAW_MODES = {
        "damp", "zero_torque", "passive", "passive_stop",
        "run", "run_mode", "fixed_pose", "zero",
        "lie2standup", "standup2lie", "standup2squat", "squat2standup",
    }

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

        # Fail closed by default until verified on real hardware (emergency_stop is ALWAYS live)
        self._dry_run = bool(self._cfg.get("dry_run", True))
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
        self._move_ramp_s = max(0.0, float(self._cfg.get("move_ramp_s", 0.4)))
        self._cmd_publish_hz = max(5.0, float(self._cfg.get("cmd_publish_hz", 20.0)))
        self._status_stale_s = float(self._cfg.get("status_stale_s", 1.5))
        self._max_enter_loco_tilt_deg = float(self._cfg.get("max_enter_loco_tilt_deg", 20.0))
        self._enter_loco_timeout_s = float(self._cfg.get("enter_loco_timeout_s", 15.0))
        self._enter_loco_settle_s = max(0.0, float(self._cfg.get("enter_loco_settle_s", 1.0)))

        self._loco_servo = None

        # Active move worker state
        self._move_lock = threading.Lock()
        self._move_cancel: threading.Event | None = None
        self._move_thread: threading.Thread | None = None
        self._move_active: bool = False
        self._move_action_id: str | None = None
        self._move_vel: tuple[float, float, float] = (0.0, 0.0, 0.0)

        # Single-flight mode transition guard (matches R1's _fsm_busy)
        self._fsm_busy = threading.Lock()
        self._fsm_active: str | None = None

    def set_loco_servo(self, servo_plugin: Any) -> None:
        self._loco_servo = servo_plugin

    def is_base_available(self) -> dict:
        """Queried by loco_servo before starting velocity streaming."""
        with self._move_lock:
            moving = self._move_active
        busy_fsm = self._fsm_busy.locked()
        if moving:
            return {"available": False, "reason": "loco move in flight"}
        if busy_fsm:
            return {"available": False, "reason": f"mode transition in flight ({self._fsm_active})"}
        return {"available": True}

    def _pause_loco_servo(self, reason: str) -> bool:
        if self._loco_servo is None:
            return False
        try:
            res = self._loco_servo.pause_for_handover(reason)
            return bool(res)
        except Exception:
            return False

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
                "默认 dry_run=true（仅做准入与限幅校验，不下发真实运动指令），实机联调通过后在设置中关闭 dry_run。"
                "要求 rl_control 处于 LOCOMODE (STAND/WALK)、遥控器已切 AUTO (E+F+A) 且无急停。"
                "stop_move 仅发送零速保持平衡站立（不会触发阻尼急停）。"
            ),
            "configSchema": {
                "type": "object",
                "properties": {
                    "dry_run": {
                        "type": "boolean",
                        "default": self._dry_run,
                        "description": "空跑保护模式（默认 true）：move 与 enter_loco 仅校验不下发真实运动指令；emergency_stop 始终生效",
                    },
                },
            },
            "inputSchema": {
                "type": "object",
                "properties": {
                    "action": {
                        "type": "string",
                        "enum": ["move", "stop_move", "get_motion_state", "config"],
                        "description": "Action to perform",
                    },
                    "dry_run": {
                        "type": "boolean",
                        "description": "Toggle dry-run safety mode (only used by action=config)",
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
                            f"行走时长（秒），定时移动范围 (0, {self._max_move_duration_s}]（到期自动停步）；"
                            "0 或负数表示持续行走直至调用 stop_move"
                        ),
                    },
                },
                "required": ["action"],
                "x-completion": {
                    "actions": ["move"],
                    "timeout": int(self._max_move_duration_s) + 15,
                },
                "x-resource": "base",
                "x-action-params": {
                    "move": {
                        "params": ["vx", "vy", "vyaw", "duration"],
                        "description": f"按指定速度行走（超限自动钳位）。{limits_text}。",
                    },
                    "stop_move": {
                        "params": [],
                        "description": "Stop walking safely (zero velocity, remain balanced in LOCOMODE)",
                    },
                    "get_motion_state": {
                        "params": [],
                        "description": "Query current walk_mode, AUTO/MANUAL authority, estop, and posture",
                    },
                    "config": {
                        "params": ["dry_run"],
                        "description": "Toggle dry_run safety mode (default true until hardware verification)",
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
                "Omni safe locomotion mode switch. "
                "get_current_mode=查询当前模式/权限/姿态/急停状态; "
                "enter_loco=从 FIXEDPOSE (或 RUN_MODE) 安全切入 LOCOMODE 平衡站立行走(需遥控器已切 AUTO 且机身直立、未急停; 异步返回 action_id); "
                "emergency_stop=紧急阻尼锁死(任何状态无条件立即执行，会断平衡可能倒地，且单向锁死需重启 rl_control 才能恢复)。"
                "注意：Omni 无自主倒地起立/躺下策略，PASSIVE→FIXEDPOSE 必须由现场人员确认安全后按遥控器 D 键完成；"
                "日常停步请调用 loco.stop_move 而非 emergency_stop。"
            ),
            "inputSchema": {
                "type": "object",
                "properties": {
                    "mode": {
                        "type": "string",
                        "enum": ["enter_loco", "emergency_stop", "get_current_mode"],
                        "description": "Target mode or get_current_mode",
                    },
                },
                "required": ["mode"],
                # Deliberately no x-resource (matches G1): whole-body mode transition
                # is exclusive against every other actuator.
                # No "actions" filter because parameter is named "mode" (same reason as R1):
                # only enter_loco returns an action_id, so get_current_mode and emergency_stop
                # remain synchronous and never arm the ACP barrier.
                "x-completion": {
                    "timeout": int(self._enter_loco_timeout_s) + 15,
                },
                "x-action-params": {
                    "enter_loco": {
                        "params": [],
                        "description": "安全切入 LOCOMODE 平衡行走模式 (仅限 FIXEDPOSE/RUN_MODE + AUTO + 直立 + 无急停)",
                    },
                    "emergency_stop": {
                        "params": [],
                        "description": "无条件紧急阻尼锁死 (高风险：立即断平衡并单向锁死，仅紧急情况使用)",
                    },
                    "get_current_mode": {
                        "params": [],
                        "description": "查询当前运动模式、AUTO/MANUAL 权限、急停状态与 IMU 姿态",
                    },
                },
            },
        }

    def start(self) -> None:
        self._backend.start()

    def stop(self) -> None:
        self._cancel_active_move(send_zero=True, notify_cancelled=True)
        self._backend.stop()

    # ── Shared state & safety snapshot ───────────────────────────────────────

    def _snapshot(self) -> dict:
        motion, motion_age = self._hub.get_motion()
        fresh = motion is not None and motion_age is not None and motion_age <= self._status_stale_s
        estop_active, estop_detail = self._hub.is_estop_active()
        posture = self._hub.get_posture()
        walk_mode = int(motion["walk_mode"]) if motion is not None else None
        is_console = bool(motion["is_console_control"]) if motion is not None else None
        return {
            "motion_available": fresh,
            "motion_age_s": round(motion_age, 3) if motion_age is not None else None,
            "walk_mode": walk_mode,
            "walk_mode_name": walk_mode_name(walk_mode),
            "description": walk_mode_description(walk_mode),
            "is_console_control": is_console,
            "authority": ("MANUAL" if is_console else "AUTO") if is_console is not None else "UNKNOWN",
            "balanced": (walk_mode in LOCO_BALANCED_MODES) if walk_mode is not None else False,
            "estop_active": estop_active,
            "estop_detail": estop_detail,
            "posture": posture.get("posture"),
            "tilt_deg": posture.get("tilt_deg"),
            "upright": bool(posture.get("upright", False)),
            "posture_detail": posture,
            "fsm_transition_in_flight": self._fsm_busy.locked(),
        }

    @staticmethod
    def _estop_gate_error(snap: dict) -> str | None:
        estop_active = snap.get("estop_active")
        detail = snap.get("estop_detail") or {}
        if estop_active is True:
            return "E-stop is active. Clear estop before moving."
        if estop_active is None or not detail.get("available"):
            return "Cannot confirm e-stop state: no /power/status received from body_control (fail-closed)."
        if detail.get("stale"):
            return f"Cannot confirm e-stop state: /power/status is stale ({detail.get('age_s')}s; fail-closed)."
        return None

    def _check_loco_walk_admission(self) -> tuple[bool, dict]:
        snap = self._snapshot()
        estop_err = self._estop_gate_error(snap)
        if estop_err is not None:
            return False, {**snap, "error": estop_err}
        if not snap["motion_available"]:
            return False, {
                **snap,
                "error": "No fresh /hric/motion/status from rl_control. Refusing to send velocity.",
            }
        if snap["is_console_control"] is True:
            return False, {
                **snap,
                "error": "Robot is in MANUAL mode (is_console_control=true). Press E+F+A on RC to grant AUTO authority.",
            }
        if snap["walk_mode"] not in LOCO_BALANCED_MODES:
            return False, {
                **snap,
                "error": (
                    f"Robot is in {snap['walk_mode_name']} (walk_mode={snap['walk_mode']}), "
                    "not balanced LOCOMODE (STAND/WALK). Enter LOCOMODE first."
                ),
            }
        if self._fsm_busy.locked():
            return False, {**snap, "error": f"Mode transition ({self._fsm_active}) is in progress."}
        return True, snap

    # ── Move worker lifecycle ────────────────────────────────────────────────

    def _send_zero_burst(self, count: int = 3, gap_s: float = 0.02) -> None:
        for i in range(count):
            self._backend.publish_velocity(0.0, 0.0, 0.0)
            if i + 1 < count:
                time.sleep(gap_s)

    def _cancel_active_move(self, *, send_zero: bool = True, notify_cancelled: bool = False) -> bool:
        with self._move_lock:
            cancel = self._move_cancel
            thread = self._move_thread
            was_active = self._move_active
            action_id = self._move_action_id
            self._move_cancel = None
            self._move_thread = None
            self._move_active = False
            self._move_action_id = None
            self._move_vel = (0.0, 0.0, 0.0)
        if cancel is not None:
            cancel.set()
        if thread is not None and thread is not threading.current_thread():
            thread.join(timeout=1.0)
        if send_zero:
            self._send_zero_burst()
        if notify_cancelled and was_active and action_id is not None:
            self._acp_notify(action_id, "cancelled", {"reason": "cancelled"}, tool="loco")
        return was_active

    def _run_move_loop(
        self,
        vx: float,
        vy: float,
        vyaw: float,
        duration: float,
        cancel: threading.Event,
        action_id: str | None,
    ) -> None:
        period = 1.0 / self._cmd_publish_hz
        start_mono = time.monotonic()
        deadline = (start_mono + duration) if duration > 0.0 else None
        effective_ramp_s = (
            min(self._move_ramp_s, duration * 0.5) if duration > 0.0 else self._move_ramp_s
        )
        status = "completed"
        detail: dict[str, Any] = {"vx": vx, "vy": vy, "vyaw": vyaw, "duration": duration}

        try:
            while not cancel.is_set():
                # Re-verify safety continuously while moving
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
            with self._move_lock:
                if self._move_cancel is cancel:
                    self._move_active = False
                    self._move_cancel = None
                    self._move_thread = None
                    self._move_action_id = None
                    self._move_vel = (0.0, 0.0, 0.0)
            if action_id is not None:
                self._acp_notify(action_id, status, detail, tool="loco")

    def _check_loco_walk_admission_during_move(self) -> tuple[bool, dict]:
        snap = self._snapshot()
        estop_err = self._estop_gate_error(snap)
        if estop_err is not None:
            return False, {"error": f"E-stop gate tripped during move: {estop_err}"}
        if not snap["motion_available"]:
            return False, {"error": "Lost /hric/motion/status during move"}
        if snap["is_console_control"] is True:
            return False, {"error": "Authority returned to MANUAL during move"}
        if snap["walk_mode"] not in LOCO_BALANCED_MODES:
            return False, {"error": f"Left LOCOMODE during move (now {snap['walk_mode_name']})"}
        return True, snap

    # ── Async enter_loco worker ──────────────────────────────────────────────

    def _launch_enter_loco(self, start_mode: int) -> dict:
        if not self._fsm_busy.acquire(blocking=False):
            return {
                "error": f"A mode transition ({self._fsm_active}) is already running. Wait for completion.",
            }
        action_id = f"omni_fsm_{uuid4().hex[:8]}"
        self._fsm_active = action_id
        try:
            t = threading.Thread(
                target=self._run_enter_loco_worker,
                args=(action_id, start_mode),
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
            "from_walk_mode": start_mode,
            "from_walk_mode_name": walk_mode_name(start_mode),
            "action_id": action_id,
        }

    def _run_enter_loco_worker(self, action_id: str, start_mode: int) -> None:
        status = "error"
        result: dict[str, Any] = {"mode": "enter_loco", "from_walk_mode": start_mode}
        try:
            # Ensure zero velocity before switching into LOCOMODE
            self._send_zero_burst(count=2, gap_s=0.02)
            resp = self._backend.call_set_motion_mode(SetModeRequest.LOCO, swing_arm=False)
            result["service_response"] = resp
            if not resp.get("success"):
                result["error"] = resp.get("error") or f"SetMotionMode(LOCO) rejected (error_code={resp.get('error_code')})"
                return

            deadline = time.monotonic() + self._enter_loco_timeout_s
            while time.monotonic() < deadline:
                snap = self._snapshot()
                estop_err = self._estop_gate_error(snap)
                if estop_err is not None:
                    result["error"] = f"E-stop gate tripped during enter_loco: {estop_err}"
                    result["walk_mode"] = snap["walk_mode"]
                    return
                if snap["is_console_control"] is True:
                    result["error"] = "Authority reverted to MANUAL during enter_loco"
                    result["walk_mode"] = snap["walk_mode"]
                    return
                if snap["walk_mode"] in LOCO_BALANCED_MODES:
                    # Brief zero-velocity settle hold after entering LOCOMODE
                    # (official Omni manual: "切入 Loco 后还会短暂零速保持再缓加速，请继续松杆等待")
                    if self._enter_loco_settle_s > 0.0:
                        settle_end = time.monotonic() + self._enter_loco_settle_s
                        while time.monotonic() < settle_end:
                            self._backend.publish_velocity(0.0, 0.0, 0.0)
                            s2 = self._snapshot()
                            estop_err2 = self._estop_gate_error(s2)
                            if estop_err2 is not None:
                                result["error"] = f"E-stop gate tripped during enter_loco settle: {estop_err2}"
                                result["walk_mode"] = s2["walk_mode"]
                                return
                            if s2["is_console_control"] is True:
                                result["error"] = "Authority reverted to MANUAL during enter_loco settle"
                                result["walk_mode"] = s2["walk_mode"]
                                return
                            if s2["walk_mode"] not in LOCO_BALANCED_MODES:
                                result["error"] = f"Left LOCOMODE during settle (now {s2['walk_mode_name']})"
                                result["walk_mode"] = s2["walk_mode"]
                                return
                            time.sleep(0.1)
                    final_ok = self._snapshot()
                    status = "completed"
                    result["walk_mode"] = final_ok["walk_mode"]
                    result["walk_mode_name"] = final_ok["walk_mode_name"]
                    result["settled_s"] = self._enter_loco_settle_s
                    return
                if snap["walk_mode"] in PASSIVE_MODES and start_mode not in PASSIVE_MODES:
                    result["error"] = f"Robot dropped to {snap['walk_mode_name']} during enter_loco"
                    result["walk_mode"] = snap["walk_mode"]
                    return
                time.sleep(0.15)

            final = self._snapshot()
            result["walk_mode"] = final["walk_mode"]
            result["walk_mode_name"] = final["walk_mode_name"]
            result["error"] = (
                f"Timed out after {self._enter_loco_timeout_s}s waiting for LOCOMODE "
                f"(current={final['walk_mode_name']})"
            )
        except Exception as exc:
            result["error"] = f"{type(exc).__name__}: {exc}"
        finally:
            self._fsm_active = None
            self._fsm_busy.release()
            self._acp_notify(action_id, status, result, tool="switch_mode")

    # ── MCP dispatch ─────────────────────────────────────────────────────────

    def get_info_snapshot(self) -> dict:
        """Explicit state accessor (also used by SmartMotionPlugin)."""
        snap = self._snapshot()
        with self._move_lock:
            snap["moving"] = self._move_active
            snap["cmd_vel"] = list(self._move_vel)
        snap["dry_run"] = self._dry_run
        return {"state": "ready", **snap}

    def stop_walking(self) -> dict:
        """Safe balanced stop (zero velocity, never triggers damping latch)."""
        preempted = self._pause_loco_servo("loco.stop_move")
        had_move = self._cancel_active_move(send_zero=not self._dry_run, notify_cancelled=False)
        out: dict[str, Any] = {
            "state": "idle",
            "stopped": True,
            "had_active_move": had_move,
            "dry_run": self._dry_run,
            "mode_note": "Zero velocity sent; robot remains balanced in LOCOMODE"
            if not self._dry_run
            else "dry_run=true: cleared active move state without publishing cmd_vel",
        }
        if preempted:
            out["preempted_loco_servo"] = True
        return out

    def dispatch(self, action: str, args: dict) -> dict | None:
        if action == "start":
            return {"state": "ready", "dry_run": self._dry_run}
        if action == "stop":
            self._cancel_active_move(send_zero=not self._dry_run, notify_cancelled=False)
            return {"state": "idle"}
        if action == "info":
            return self.get_info_snapshot()
        if action == "config":
            if "dry_run" in args and args["dry_run"] is not None:
                self._dry_run = bool(args["dry_run"])
            return {"ok": True, "dry_run": self._dry_run}

        if action == "get_motion_state":
            snap = self._snapshot()
            snap["dry_run"] = self._dry_run
            return snap

        if action == "stop_move":
            return self.stop_walking()

        if action == "move":
            try:
                vx = float(args.get("vx", 0.0))
                vy = float(args.get("vy", 0.0))
                vyaw_deg = float(args.get("vyaw", 0.0))
                duration = float(args.get("duration", 0.0))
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

            if self._dry_run:
                return {
                    "state": "dry_run",
                    "dry_run": True,
                    "vx": vx,
                    "vy": vy,
                    "vyaw": vyaw_deg,
                    "vyaw_unit": "deg/s",
                    "vyaw_rad_s": round(vyaw_rad, 4),
                    "duration": duration,
                    "note": "dry_run=true: admission & clamping verified; no velocity published to /hric/robot/cmd_vel",
                }

            # Explicit call-shaped command always preempts streaming loco_servo first
            preempted = self._pause_loco_servo(f"loco.move({vx}, {vy}, {vyaw_deg}deg/s)")
            self._cancel_active_move(send_zero=False, notify_cancelled=True)

            cancel = threading.Event()
            action_id = f"omni_move_{uuid4().hex[:8]}" if duration > 0.0 else None
            thread = threading.Thread(
                target=self._run_move_loop,
                args=(vx, vy, vyaw_rad, duration, cancel, action_id),
                daemon=True,
                name="omni_loco_move",
            )
            with self._move_lock:
                self._move_cancel = cancel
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
            if preempted:
                out["preempted_loco_servo"] = True
            return out

        # ── switch_mode (x-action-params split or legacy mode= arg) ──────────
        if action in ("switch_mode", "enter_loco", "emergency_stop", "get_current_mode"):
            mode = action if action != "switch_mode" else str(args.get("mode", "")).strip()
            return self._handle_switch_mode(mode)

        return None

    def _handle_switch_mode(self, mode: str) -> dict:
        if mode == "get_current_mode":
            return self._snapshot()

        if mode == "emergency_stop":
            # Unconditional: bypasses AUTO/MANUAL, staleness, posture, and busy guards.
            self._pause_loco_servo("switch_mode.emergency_stop")
            self._cancel_active_move(send_zero=True, notify_cancelled=True)
            resp = self._backend.call_set_motion_mode(SetModeRequest.STOP, swing_arm=False)
            return {
                "mode": "emergency_stop",
                "service_response": resp,
                "warning": (
                    "Emergency STOP (damping latch) requested unconditionally. "
                    "Balance is disabled (robot may fall) and rl_control must be restarted to recover."
                ),
            }

        if mode in self._FORBIDDEN_RAW_MODES:
            return {
                "error": (
                    f"Mode '{mode}' is not available on Omni for safety/hardware reasons. "
                    "Use loco.stop_move to stop walking safely, switch_mode(enter_loco) "
                    "to enter LOCOMODE from FIXEDPOSE, or switch_mode(emergency_stop) "
                    "only for true emergencies."
                ),
            }

        if mode != "enter_loco":
            return {
                "error": f"Unknown mode: '{mode}'. Available: enter_loco, emergency_stop, get_current_mode",
            }

        # ── Strict safety gates for enter_loco ───────────────────────────────
        snap = self._snapshot()

        estop_err = self._estop_gate_error(snap)
        if estop_err is not None:
            return {**snap, "error": f"Cannot enter_loco: {estop_err}"}

        if not snap["motion_available"]:
            return {
                **snap,
                "error": "Cannot read fresh /hric/motion/status from rl_control. Refusing mode switch.",
            }

        if snap["is_console_control"] is True:
            return {
                **snap,
                "error": (
                    "Robot is in MANUAL mode (is_console_control=true). "
                    "Press E+F+A on the physical RC transmitter to enable AUTO authority first."
                ),
            }

        cur_mode = snap["walk_mode"]
        if cur_mode in LOCO_BALANCED_MODES:
            return {**snap, "info": f"Robot is already in LOCOMODE ({snap['walk_mode_name']})."}

        if cur_mode in TRANSITIONAL_MODES:
            return {
                **snap,
                "error": f"Robot is mid-transition ({snap['walk_mode_name']}). Wait for transition to finish.",
            }

        if cur_mode in PASSIVE_MODES:
            return {
                **snap,
                "error": (
                    f"Cannot enter_loco directly from {snap['walk_mode_name']} (PASSIVE). "
                    "An operator must safely support the robot and press RC button D to enter FIXEDPOSE first."
                ),
            }

        if cur_mode not in ENTER_LOCO_ALLOWED_MODES:
            return {
                **snap,
                "error": f"Unrecognized or disallowed walk_mode={cur_mode} ({snap['walk_mode_name']}). Refusing enter_loco.",
            }

        # Check posture/tilt if IMU is available; refuse if tilted or fallen
        tilt = snap.get("tilt_deg")
        if tilt is not None and tilt > self._max_enter_loco_tilt_deg:
            return {
                **snap,
                "error": (
                    f"Robot tilt is {tilt:.1f} deg (> {self._max_enter_loco_tilt_deg:.1f} deg limit; "
                    f"posture={snap['posture']}). Refusing enter_loco for safety."
                ),
            }

        if self._dry_run:
            return {
                "state": "dry_run",
                "dry_run": True,
                "mode": "enter_loco",
                "from_walk_mode": cur_mode,
                "from_walk_mode_name": walk_mode_name(cur_mode),
                "note": "dry_run=true: safety gates verified; SetMotionMode(3) not called",
            }

        self._pause_loco_servo("switch_mode.enter_loco")
        self._cancel_active_move(send_zero=True, notify_cancelled=True)
        return self._launch_enter_loco(cur_mode)


# ── SmartMotionPlugin (unified interrupt hooks) ──────────────────────────────

class SmartMotionPlugin:
    """Unified interrupt card coordinating loco, loco_servo, and speaker.

    Always performs a *safe balanced stop* (zero velocity + pause streaming + stop audio)
    and NEVER invokes irreversible emergency_stop damping.
    """

    PREFIX = "smart_motion"
    STOP_PRIORITY = 0

    def __init__(
        self,
        namespace: str,
        *,
        loco_plugin: LocoPlugin | None = None,
        loco_servo_plugin: Any = None,
        speaker_plugin: Any = None,
    ):
        self._namespace = namespace
        self._loco = loco_plugin
        self._loco_servo = loco_servo_plugin
        self._speaker = speaker_plugin

    def get_tool(self) -> dict:
        return {
            "name": "smart_motion",
            "type": "actuator",
            "multiInstance": False,
            "description": "Omni 统一打断控制 — 安全停止行走、暂停速度伺服、停止播报（不触发不可逆急停阻尼）",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "action": {
                        "type": "string",
                        "enum": ["interrupt_motion", "interrupt_speak", "interrupt_all", "status"],
                        "description": "Action to perform",
                    },
                },
                "required": ["action"],
                "x-action-params": {
                    "interrupt_motion": {"params": [], "description": "安全停止当前行走并暂停 loco_servo"},
                    "interrupt_speak":  {"params": [], "description": "打断当前扬声器播报"},
                    "interrupt_all":    {"params": [], "description": "同时打断运动和播报"},
                    "status":           {"params": [], "description": "查询当前运动状态"},
                },
                "x-hooks": {
                    "on_interrupt_motion": {"action": "interrupt_motion"},
                    "on_interrupt_speak":  {"action": "interrupt_speak"},
                    "on_interrupt_all":    {"action": "interrupt_all"},
                },
            },
        }

    def start(self) -> None:
        pass

    def stop(self) -> None:
        pass

    def dispatch(self, action: str, args: dict) -> dict | None:
        if action == "start":
            return {"state": "ready"}
        if action == "stop":
            return {"state": "idle"}
        if action == "info" or action == "status":
            return {
                "state": "ready",
                "namespace": self._namespace,
                "motion": self._loco.get_info_snapshot() if self._loco else None,
            }
        if action == "interrupt_motion":
            return self._interrupt_motion()
        if action == "interrupt_speak":
            return self._interrupt_speak()
        if action == "interrupt_all":
            return {
                "motion": self._interrupt_motion(),
                "speak": self._interrupt_speak(),
            }
        return None

    def _interrupt_motion(self) -> dict:
        out: dict[str, Any] = {}
        if self._loco_servo is not None:
            try:
                out["loco_servo"] = self._loco_servo.pause_for_handover("smart_motion.interrupt")
            except Exception as exc:
                out["loco_servo_error"] = str(exc)
        if self._loco is not None:
            out["loco"] = self._loco.stop_walking()
        return out

    def _interrupt_speak(self) -> dict:
        if self._speaker is not None:
            return self._speaker.clear_playback()
        return {"cleared": False, "reason": "no speaker plugin"}
