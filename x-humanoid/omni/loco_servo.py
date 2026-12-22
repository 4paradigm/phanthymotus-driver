"""Continuous velocity-stream actuator (`control/velocity`, motus.control/1) for Omni.

Follows the unitree/g1 and unitree/r1 loco_servo contract:
  * All incoming commands pass through `common.control.ControlSink` (schema,
    freshness, observation age, priority arbitration, step clamp, hard limits,
    300 ms watchdog, `zero_immediate: true`).
  * `dry_run: true` by default — wiring/starting the card validates and logs
    commands without moving hardware until explicitly disabled.
  * Admission gates: requires fresh `/hric/motion/status` in balanced LOCOMODE
    (STAND/WALK), AUTO authority (`is_console_control == True`, verified in
    vendor `libcommunication.so`), and no estop.
  * Explicit arbitration with call-shaped `LocoPlugin`: `loco` always outranks
    streaming policies and pauses `loco_servo` first.
"""
from __future__ import annotations

import json
import math
import threading
import time
from typing import Any

from common.control import ControlSink, parse_descriptor
from joints_spec import FSM_LOCO_MODE, LOCO_BALANCED_MODES, walk_mode_name

AXIS_NAMES = ["vx", "vy", "vz", "wx", "wy", "wz"]
DEFAULT_EXPECTED_HZ = 10.0
MAX_HZ = 20.0
# Estimated defaults (verify on real hardware, overridable via config.yaml):
# - DEFAULT_WATCHDOG_MS=300: 3 ticks at 10 Hz and strictly below Omni rl_control's
#   500 ms cmd_vel timeout, so a stalled upstream zeroes before rl_control drops.
# - DEFAULT_MAX_OBS_AGE_MS=500: 5 ticks at 10 Hz (aligned with unitree/g1 & r1).
DEFAULT_WATCHDOG_MS = 300
DEFAULT_MAX_OBS_AGE_MS = 500
PINNED_ACCEL = 1e-6


def _step_limit(accel_per_s2: float, expected_hz: float, floor: float) -> float:
    return max(float(accel_per_s2) / float(expected_hz), float(floor), 1e-6)


def build_descriptor(
    expected_hz: float = DEFAULT_EXPECTED_HZ,
    *,
    watchdog_ms: int = DEFAULT_WATCHDOG_MS,
    max_obs_age_ms: int = DEFAULT_MAX_OBS_AGE_MS,
    max_vx_forward: float = 0.6,
    max_vx_backward: float = 0.4,
    max_vy: float = 0.3,
    max_wz: float = 0.8,
    vx_accel: float = 0.8,
    vy_accel: float = 0.5,
    wz_accel: float = 1.5,
    min_vx: float = 0.05,
    min_vy: float = 0.05,
    min_wz: float = 0.05,
    footprint_half_width: float = 0.24,
    footprint_front: float = 0.14,
    footprint_rear: float = 0.14,
    footprint_height: float = 1.40,
    footprint_source: str = "estimate",
) -> dict:
    """Authoritative motus.control/1 twist descriptor for X-humanoid Omni."""
    if not math.isfinite(expected_hz) or expected_hz <= 0.0:
        raise ValueError(f"expected_hz must be positive, got {expected_hz}")
    if int(watchdog_ms) <= 0:
        raise ValueError(f"watchdog_ms must be positive, got {watchdog_ms}")
    if int(max_obs_age_ms) <= 0:
        raise ValueError(f"max_obs_age_ms must be positive, got {max_obs_age_ms}")
    return {
        "control_interface": "motus.control/1",
        "mode": "twist",
        "dof": 6,
        "joint_names": list(AXIS_NAMES),
        "units": {"linear": "m/s", "angular": "rad/s", "time": "s"},
        "limits": {
            "lower": [-float(max_vx_backward), -float(max_vy), 0.0, 0.0, 0.0, -float(max_wz)],
            "upper": [float(max_vx_forward), float(max_vy), 0.0, 0.0, 0.0, float(max_wz)],
            "max_delta_per_step": [
                _step_limit(vx_accel, expected_hz, min_vx),
                _step_limit(vy_accel, expected_hz, min_vy),
                PINNED_ACCEL,
                PINNED_ACCEL,
                PINNED_ACCEL,
                _step_limit(wz_accel, expected_hz, min_wz),
            ],
            "min_magnitude": [float(min_vx), float(min_vy), 0.0, 0.0, 0.0, float(min_wz)],
            "zero_immediate": True,
        },
        "footprint": {
            "shape": "box",
            "half_width": float(footprint_half_width),
            "front": float(footprint_front),
            "rear": float(footprint_rear),
            "height": float(footprint_height),
            "source": str(footprint_source),
            "arms": "at-rest",
        },
        "groups": [
            {"name": "base_linear", "offset": 0, "count": 3, "unit": "m/s", "resource": "base"},
            {"name": "base_angular", "offset": 3, "count": 3, "unit": "rad/s", "resource": "base"},
        ],
        "frame": "base_link",
        "rate": {
            "max_hz": MAX_HZ,
            "expected_hz": float(expected_hz),
            "watchdog_ms": int(watchdog_ms),
            "max_obs_age_ms": int(max_obs_age_ms),
        },
        "force_torque": None,
        "urdf_ref": "mcp__omni-driver__model",
    }


class OmniLocoServoPlugin:
    PREFIX = "loco_servo"
    STOP_PRIORITY = 0

    def __init__(
        self,
        plugin_config: dict,
        namespace: str,
        ros2: Any,
        hub: Any,
        backend: Any,
        *,
        can_start=None,
        clock=None,
        wall_clock=None,
    ):
        cfg = dict(plugin_config or {})
        self._namespace = namespace
        self._ros2 = ros2
        self._hub = hub
        self._backend = backend
        self._can_start = can_start
        self._clock = clock
        self._wall_clock = wall_clock

        self._expected_hz = float(cfg.get("expected_hz", DEFAULT_EXPECTED_HZ))
        if not math.isfinite(self._expected_hz) or not (0.0 < self._expected_hz <= MAX_HZ):
            raise ValueError(f"loco_servo.expected_hz must be in (0, {MAX_HZ}]")

        self._dry_run = bool(cfg.get("dry_run", True))
        self._rotate_only = bool(cfg.get("rotate_only", False))
        self._status_stale_s = float(cfg.get("status_stale_s", 1.5))

        self._descriptor_raw = build_descriptor(
            self._expected_hz,
            watchdog_ms=int(cfg.get("watchdog_ms", DEFAULT_WATCHDOG_MS)),
            max_obs_age_ms=int(cfg.get("max_obs_age_ms", DEFAULT_MAX_OBS_AGE_MS)),
            max_vx_forward=float(cfg.get("max_vx_forward", 0.6)),
            max_vx_backward=float(cfg.get("max_vx_backward", 0.4)),
            max_vy=float(cfg.get("max_vy", 0.3)),
            max_wz=float(cfg.get("max_wz", 0.8)),
            vx_accel=float(cfg.get("vx_accel", 0.8)),
            vy_accel=float(cfg.get("vy_accel", 0.5)),
            wz_accel=float(cfg.get("wz_accel", 1.5)),
            min_vx=float(cfg.get("min_vx", 0.05)),
            min_vy=float(cfg.get("min_vy", 0.05)),
            min_wz=float(cfg.get("min_wz", 0.05)),
            footprint_half_width=float(cfg.get("footprint_half_width", 0.24)),
            footprint_front=float(cfg.get("footprint_front", 0.14)),
            footprint_rear=float(cfg.get("footprint_rear", 0.14)),
            footprint_height=float(cfg.get("footprint_height", 1.40)),
            footprint_source=str(cfg.get("footprint_source", "estimate")),
        )
        self._descriptor = parse_descriptor(self._descriptor_raw)

        self._lock = threading.RLock()
        self._state = "idle"  # idle | running | paused
        self._input_topic: str | None = None
        self._node = None
        self._sub = None
        self._tick_stop = threading.Event()
        self._tick_thread: threading.Thread | None = None

        self._sink = self._make_sink()
        self._counts = {
            "received": 0,
            "applied": 0,
            "dry_run_commands": 0,
            "admission_blocked": 0,
            "rotate_only_clamped": 0,
            "watchdog_stops": 0,
        }
        self._last_verdict: str | None = None
        self._last_output: list[float] | None = None
        self._last_block_reason: str | None = None

    def _make_sink(self) -> ControlSink:
        kw: dict[str, Any] = {}
        if self._clock is not None:
            kw["clock"] = self._clock
        if self._wall_clock is not None:
            kw["wall_clock"] = self._wall_clock
        sink = ControlSink(
            self._descriptor,
            self._apply,
            on_watchdog=self._on_watchdog,
            on_abort=self._on_abort,
            **kw,
        )
        sink.rebase([0.0] * 6)
        return sink

    def get_tool(self) -> dict:
        return {
            "name": "loco_servo",
            "type": "actuator",
            "multiInstance": False,
            "description": (
                "Omni 连续速度伺服卡片（motus.control/1 twist，默认 dry_run=true）。"
                "接收导航/策略的 control/velocity 话题，经 ControlSink 校验与看门狗保护后转发到 /hric/robot/cmd_vel。"
            ),
            "topic_in": [{"format": "control/velocity"}],
            "configSchema": {
                "type": "object",
                "properties": {
                    "dry_run": {
                        "type": "boolean",
                        "default": True,
                        "description": "空跑模式（默认 true）：只做校验与计数，不下发真实速度",
                    },
                    "rotate_only": {
                        "type": "boolean",
                        "default": False,
                        "description": "原地转向模式：抑制线速度 vx/vy，仅允许转向 wz",
                    },
                },
            },
            "inputSchema": {
                "type": "object",
                "properties": {
                    "action": {
                        "type": "string",
                        "enum": ["start", "stop", "pause", "resume", "config", "info"],
                        "description": "Action to perform",
                    },
                    "input_topic": {"type": "string", "description": "Incoming control/velocity topic"},
                    "dry_run": {"type": "boolean", "description": "Toggle dry-run mode"},
                    "rotate_only": {"type": "boolean", "description": "Toggle rotate-only mode"},
                },
                "required": ["action"],
                "x-resource": ["base"],
                "x-hooks": {
                    "on_interrupt_motion": {"action": "pause"},
                    "on_interrupt_all": {"action": "pause"},
                },
                "x-action-params": {
                    "start":  {"params": ["input_topic", "dry_run", "rotate_only"], "description": "Subscribe and start velocity servo"},
                    "stop":   {"params": [], "description": "Stop velocity servo and send zero velocity"},
                    "pause":  {"params": [], "description": "Pause velocity forwarding and hold zero"},
                    "resume": {"params": [], "description": "Resume paused velocity servo"},
                    "config": {"params": ["dry_run", "rotate_only"], "description": "Update dry_run / rotate_only settings (AUTO & LOCOMODE gates are always enforced)"},
                    "info":   {"params": [], "description": "Inspect descriptor, settings, and counters"},
                },
            },
        }

    def start(self) -> None:
        # Inert on bundle boot: only subscribes when canvas/MCP explicitly calls start.
        pass

    def stop(self) -> None:
        self._stop_session()

    def pause_for_handover(self, reason: str = "handover") -> bool:
        """Called by LocoPlugin / SmartMotionPlugin to yield chassis ownership."""
        with self._lock:
            if self._state != "running":
                return False
            self._state = "paused"
            self._last_block_reason = f"paused: {reason}"
            self._sink.rebase([0.0] * 6)
        if not self._dry_run:
            self._backend.publish_velocity(0.0, 0.0, 0.0)
        return True

    def _check_hardware_admission(self) -> str | None:
        # Fail-closed hardware safety contract: always require fresh, non-estop
        # /power/status AND fresh /hric/motion/status in AUTO + balanced LOCOMODE.
        estop_active, estop_detail = self._hub.is_estop_active(max_age_s=self._status_stale_s)
        if estop_active is True:
            return "estop_active"
        if estop_active is None or not estop_detail.get("available"):
            return "estop_status_unavailable"
        if estop_detail.get("stale"):
            return "estop_status_stale"
        motion, age = self._hub.get_motion()
        if motion is None or age is None or age > self._status_stale_s:
            return "motion_status_stale"
        if hasattr(self._hub, "is_env_stopped_latched") and self._hub.is_env_stopped_latched():
            return "emergency_stop_latched"
        # Verified in vendor libcommunication.so: is_console_control == (device_type == NAV_CTRL)
        # True = AUTO (host/console control), False = MANUAL (handheld RC).
        if motion.get("is_console_control") is not True:
            return "manual_mode_only"
        fsm_state, _ = (
            self._hub.resolve_fsm_state(max_age_s=self._status_stale_s)
            if hasattr(self._hub, "resolve_fsm_state")
            else (FSM_LOCO_MODE if motion.get("walk_mode") in LOCO_BALANCED_MODES else walk_mode_name(motion.get("walk_mode")), "motion_status")
        )
        if fsm_state != FSM_LOCO_MODE:
            return f"not_in_loco_mode({fsm_state})"
        return None

    def _apply(self, values: list[float], _gripper: Any = None) -> None:
        vx, vy, wz = float(values[0]), float(values[1]), float(values[5])
        if self._rotate_only and (vx != 0.0 or vy != 0.0):
            vx, vy = 0.0, 0.0
            self._counts["rotate_only_clamped"] += 1
        self._last_output = [vx, vy, 0.0, 0.0, 0.0, wz]
        if self._dry_run:
            self._counts["dry_run_commands"] += 1
            return
        self._backend.publish_velocity(vx, vy, wz)
        self._counts["applied"] += 1

    def _on_watchdog(self) -> None:
        self._counts["watchdog_stops"] += 1
        self._sink.rebase([0.0] * 6)
        if not self._dry_run:
            self._backend.publish_velocity(0.0, 0.0, 0.0)

    def _on_abort(self, _reason: str = "") -> None:
        self._sink.rebase([0.0] * 6)
        if not self._dry_run:
            self._backend.publish_velocity(0.0, 0.0, 0.0)

    def submit_command(self, msg: dict) -> dict:
        """Process one decoded motus.control/1 command (also directly unit-testable)."""
        with self._lock:
            self._counts["received"] += 1
            if self._state != "running":
                self._last_verdict = "PAUSED"
                return {"verdict": "PAUSED", "state": self._state}

            if not self._dry_run:
                problem = self._check_hardware_admission()
                if problem is not None:
                    self._counts["admission_blocked"] += 1
                    self._last_block_reason = problem
                    self._last_verdict = "BLOCKED"
                    self._sink.rebase([0.0] * 6)
                    self._backend.publish_velocity(0.0, 0.0, 0.0)
                    return {"verdict": "BLOCKED", "reason": problem}
                self._last_block_reason = None

            outcome = self._sink.submit(msg)
            v = getattr(outcome, "verdict", outcome)
            verdict = v.value if hasattr(v, "value") else str(v)
            self._last_verdict = verdict
            return {
                "verdict": verdict,
                "reason": getattr(outcome, "reason", None),
                "dry_run": self._dry_run,
            }

    def _on_ros_msg(self, msg: Any) -> None:
        try:
            payload = json.loads(msg.data)
        except Exception:
            return
        if isinstance(payload, dict):
            self.submit_command(payload)

    def _tick_loop(self) -> None:
        while not self._tick_stop.is_set():
            with self._lock:
                if self._state == "running":
                    self._sink.tick()
            self._tick_stop.wait(0.05)

    def _start_session(self, input_topic: str) -> dict:
        if self._can_start is not None:
            avail = self._can_start()
            if not avail.get("available", True):
                return {"error": f"Chassis busy: {avail.get('reason', 'unavailable')}", "state": self._state}

        if not self._dry_run:
            problem = self._check_hardware_admission()
            if problem is not None:
                return {"error": f"Cannot start loco_servo in live mode: {problem}", "state": self._state}

        self._stop_session()

        with self._lock:
            self._input_topic = input_topic
            self._sink = self._make_sink()
            self._state = "running"
            self._last_block_reason = None

        if self._ros2 is not None:
            from rclpy.node import Node
            from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
            from std_msgs.msg import String

            qos = QoSProfile(
                reliability=ReliabilityPolicy.BEST_EFFORT,
                history=HistoryPolicy.KEEP_LAST,
                depth=10,
                durability=DurabilityPolicy.VOLATILE,
            )
            self._node = Node("omni_loco_servo_sub", context=self._ros2.ctx_core)
            self._ros2.executor_core.add_node(self._node)
            self._sub = self._node.create_subscription(String, input_topic, self._on_ros_msg, qos)

        self._tick_stop.clear()
        self._tick_thread = threading.Thread(target=self._tick_loop, daemon=True, name="omni_loco_servo_tick")
        self._tick_thread.start()
        return {"state": "running", "input_topic": input_topic, "dry_run": self._dry_run}

    def _stop_session(self) -> None:
        self._tick_stop.set()
        if self._tick_thread is not None:
            self._tick_thread.join(timeout=1.0)
            self._tick_thread = None
        if self._node is not None and self._ros2 is not None:
            try:
                self._ros2.executor_core.remove_node(self._node)
                self._node.destroy_node()
            except Exception:
                pass
            self._node = None
            self._sub = None
        with self._lock:
            was_live = self._state == "running" and not self._dry_run
            self._state = "idle"
            self._sink.rebase([0.0] * 6)
        if was_live:
            self._backend.publish_velocity(0.0, 0.0, 0.0)

    def _apply_config_args(self, args: dict) -> None:
        if "dry_run" in args and args["dry_run"] is not None:
            new_dry = bool(args["dry_run"])
            if new_dry and not self._dry_run:
                self._backend.publish_velocity(0.0, 0.0, 0.0)
                self._sink.rebase([0.0] * 6)
            self._dry_run = new_dry
        if "rotate_only" in args and args["rotate_only"] is not None:
            self._rotate_only = bool(args["rotate_only"])

    def dispatch(self, action: str, args: dict) -> dict | None:
        if action == "info":
            with self._lock:
                return {
                    "state": self._state,
                    "input_topic": self._input_topic,
                    "topic_in": [{"format": "control/velocity"}],
                    "control_interface": self._descriptor_raw,
                    "settings": {
                        "dry_run": self._dry_run,
                        "rotate_only": self._rotate_only,
                        "enforced_gates": ["fresh_power_no_estop", "auto_authority", "balanced_loco_mode"],
                    },
                    "counts": dict(self._counts),
                    "sink_stats": self._sink.stats(),
                    "last_verdict": self._last_verdict,
                    "last_output": self._last_output,
                    "last_block_reason": self._last_block_reason,
                }

        if action == "config":
            with self._lock:
                wants_live = (
                    "dry_run" in args
                    and args["dry_run"] is not None
                    and not bool(args["dry_run"])
                )
                if wants_live and self._state == "running":
                    problem = self._check_hardware_admission()
                    if problem is not None:
                        self._last_block_reason = problem
                        return {
                            "error": f"Cannot switch running loco_servo to live mode: {problem}",
                            "state": self._state,
                            "dry_run": self._dry_run,
                            "rotate_only": self._rotate_only,
                        }
                self._apply_config_args(args)
                return {
                    "state": self._state,
                    "dry_run": self._dry_run,
                    "rotate_only": self._rotate_only,
                }

        if action == "start":
            with self._lock:
                self._apply_config_args(args)
            topic = (
                str(args.get("input_topic") or "").strip()
                or str((args.get("input_topics") or [""])[0] or "").strip()
                or str(self._input_topic or "").strip()
            )
            if not topic:
                msg = "缺少 input_topic —— 请在画布上把一路 control/velocity 源连到这张卡片"
                return {"state": "error", "error": msg, "message": msg}
            return self._start_session(topic)

        if action == "stop":
            self._stop_session()
            return {"state": "idle"}

        if action == "pause":
            self.pause_for_handover("mcp.pause")
            return {"state": self._state}

        if action == "resume":
            with self._lock:
                if self._state != "paused":
                    return {"state": self._state}
                if self._can_start is not None:
                    avail = self._can_start()
                    if not avail.get("available", True):
                        return {
                            "error": f"Cannot resume loco_servo: chassis busy ({avail.get('reason', 'unavailable')})",
                            "state": self._state,
                        }
                if not self._dry_run:
                    problem = self._check_hardware_admission()
                    if problem is not None:
                        return {"error": f"Cannot resume loco_servo: {problem}", "state": self._state}
                self._sink.rebase([0.0] * 6)
                self._state = "running"
                self._last_block_reason = None
                return {"state": "running"}

        return None
