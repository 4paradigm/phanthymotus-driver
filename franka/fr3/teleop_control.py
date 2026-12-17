"""Unified Franka FR3 teleoperation actuator card (`teleop_control`).

Currently consumes the unified `motus.teleop.command/1` gamepad modality
(`format: "data/teleop-gamepad"`, `kind: "gamepad"`) and drives single-arm or
dual-arm FR3 + Franka Hand at 1 kHz using `libfranka` `CartesianVelocities`
under the shared single-owner `RobotSession` motion lock. Future VR
(`data/teleop-cmd`) teleop will extend this same card.

Safety threshold basis (initial conservative estimates pending FR3 hardware
validation):
- Watchdog `150 ms` (`MAX_GAMEPAD_AGE_NS`): 7.5 missed packets at the 50 Hz
  DualSense publish rate before ramping smoothly to zero.
- Default speeds `0.08 m/s` linear, `0.35 rad/s` angular: desktop
  fine-positioning pace.
- Boost speeds `0.18 m/s` linear, `0.65 rad/s` angular: coarse repositioning,
  hard-clamped strictly below the native C++ hard ceilings (`0.25 m/s` linear,
  `0.80 rad/s` angular — ISO/TS 15066 low-speed human-proximity ceiling).
- Native slew limits `0.8 m/s^2` linear, `2.5 rad/s^2` angular: <= 320 ms
  smooth ramp-down from max velocity without triggering libfranka reflexes.
"""

from __future__ import annotations

import asyncio
from collections import deque
import copy
import json
import logging
import math
import threading
import time
from typing import Any, Callable

from common.teleop_contract import (
    COMMAND_SCHEMA,
    GAMEPAD_AXES,
    GAMEPAD_BUTTONS,
    GAMEPAD_FORMAT,
    GAMEPAD_TOPIC,
    MAX_GAMEPAD_AGE_NS,
    host_clock_id,
    validate_gamepad_input,
)
from common.vendor_runtime import action_schema, tool
from franka.fr3.arm_ips import mapping as validate_arm_mapping
from hardware import (
    CART_VEL_HARD_MAX_ANG,
    CART_VEL_HARD_MAX_LIN,
    TERMINAL_STATUSES,
    SessionManager,
    canonical_ip,
)


log = logging.getLogger(__name__)

# 150 ms = 7.5 missed frames at 50 Hz DualSense publish rate.
WATCHDOG_MS = MAX_GAMEPAD_AGE_NS / 1_000_000.0
FEED_PERIOD_S = 0.02  # 50 Hz control/watchdog tick

# Initial conservative speed limits pending FR3 hardware validation.
DEFAULT_LIN_SPEED = 0.08   # m/s (desktop fine positioning)
DEFAULT_ANG_SPEED = 0.35   # rad/s
DEFAULT_BOOST_LIN = 0.18   # m/s (coarse repositioning)
DEFAULT_BOOST_ANG = 0.65   # rad/s

# Hard Python ceilings strictly below native C++ ISO/TS 15066 ceilings (0.25 m/s, 0.80 rad/s).
MAX_SAFE_LIN_SPEED = 0.24
MAX_SAFE_ANG_SPEED = 0.78

GRIPPER_OPEN_WIDTH_M = 0.08
GRIPPER_SPEED_M_S = 0.05
GRIPPER_GRASP_FORCE_N = 30.0
GRIPPER_JOIN_TIMEOUT_S = 0.5
FAILURE_RETRY_COOLDOWN_NS = 250_000_000  # 250 ms cooldown after native failure
RECENT_EVENTS_MAXLEN = 40


def _finite_number(value: Any, name: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise ValueError(f"{name} must be a finite number")
    return float(value)


def extract_gamepad_axes(packet: dict[str, Any]) -> dict[str, float]:
    """Extract normalized scalar axes from a validated `motus.teleop.command/1` gamepad frame."""
    raw = packet["controls"]["axes"]
    return {name: float(raw[name]["value"][0]) for name in GAMEPAD_AXES}


def extract_gamepad_buttons(packet: dict[str, Any]) -> dict[str, bool]:
    """Extract boolean button states from a validated `motus.teleop.command/1` gamepad frame."""
    raw = packet["controls"]["buttons"]
    return {name: bool(raw[name]["pressed"]) for name in GAMEPAD_BUTTONS}


def compute_twist(
    axes: dict[str, float],
    *,
    boost_active: bool,
    linear_speed: float = DEFAULT_LIN_SPEED,
    angular_speed: float = DEFAULT_ANG_SPEED,
    boost_linear: float = DEFAULT_BOOST_LIN,
    boost_angular: float = DEFAULT_BOOST_ANG,
) -> tuple[float, float, float, float, float, float]:
    """Map validated gamepad axes into a clamped base-frame 6-DoF Cartesian velocity."""
    lin_ceiling = min(boost_linear, MAX_SAFE_LIN_SPEED, CART_VEL_HARD_MAX_LIN)
    ang_ceiling = min(boost_angular, MAX_SAFE_ANG_SPEED, CART_VEL_HARD_MAX_ANG)
    lin_scale = min(boost_linear if boost_active else linear_speed, lin_ceiling)
    ang_scale = min(boost_angular if boost_active else angular_speed, ang_ceiling)

    vx = max(-lin_ceiling, min(lin_ceiling, axes["ly"] * lin_scale))
    vy = max(-lin_ceiling, min(lin_ceiling, -axes["lx"] * lin_scale))
    vz = max(-lin_ceiling, min(lin_ceiling, (axes["r2"] - axes["l2"]) * lin_scale))
    wx = max(-ang_ceiling, min(ang_ceiling, axes["dpad_x"] * ang_scale))
    wy = max(-ang_ceiling, min(ang_ceiling, axes["ry"] * ang_scale))
    wz = max(-ang_ceiling, min(ang_ceiling, axes["rx"] * ang_scale))
    return (vx, vy, vz, wx, wy, wz)


class RosGamepadSubscriber:
    """Subscribe to `std_msgs/msg/String` (`data/teleop-gamepad`) on the Core DDS domain."""

    def __init__(self, ros2: Any, topic: str, callback: Callable[[str], None]):
        from rclpy.node import Node
        from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
        from std_msgs.msg import String

        if ros2 is None or getattr(ros2, "ctx_core", None) is None:
            raise RuntimeError("Core ROS 2 context is required to subscribe to teleop topics")
        self._ros2 = ros2
        self._node = Node(
            "franka_teleop_control_" + topic.strip("/").replace("/", "_")[:48],
            context=ros2.ctx_core,
        )
        qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            durability=DurabilityPolicy.VOLATILE,
        )
        try:
            self._sub = self._node.create_subscription(
                String, topic, lambda msg: callback(msg.data), qos
            )
            if getattr(ros2, "executor_core", None) is not None:
                ros2.executor_core.add_node(self._node)
        except Exception:
            self._node.destroy_node()
            self._node = None
            raise

    def close(self) -> None:
        node, self._node = self._node, None
        if node is None:
            return
        executor = getattr(self._ros2, "executor_core", None)
        if executor is not None:
            try:
                executor.remove_node(node)
            except Exception:
                pass
        try:
            node.destroy_node()
        except Exception:
            pass


class _ArmTeleopState:
    def __init__(self, side: str, address: str, *, gripper_closed: bool = False):
        self.side = side
        self.address = address
        self.session: Any = None
        self.command_id: str | None = None
        self.stopping_command_id: str | None = None
        self.waiting_stopping_since_ns: int | None = None
        self.last_twist: tuple[float, float, float, float, float, float] = (0.0,) * 6
        self.last_motion_id: str | None = None
        self.last_motion_status: str | None = None
        self.last_motion_error: str | None = None
        self.motion_starts: int = 0
        self.motion_failures: int = 0
        self.watchdog_exits: int = 0
        self.retry_after_ns: int = 0
        self.gripper_lock = threading.Lock()
        self.gripper_session: Any = None
        self.gripper_thread: threading.Thread | None = None
        self.gripper_closed: bool = gripper_closed
        self.gripper_busy: bool = False
        self.last_gripper_action: str | None = None
        self.last_gripper_error: str | None = None


class TeleopControlPlugin:
    """Unified FR3 teleoperation actuator card (`teleop_control`).

    All blocking `RobotSession` I/O runs outside `self._lock` on a dedicated
    control/watchdog worker so ROS callbacks and `info()` never stall during
    FIFO backpressure. Completed Franka Hand grasps retain holding force across
    teleop stop/re-arm cycles; active gripper worker threads are joined cleanly
    before releasing sessions.
    """

    PREFIX = "teleop_control"

    def __init__(
        self,
        config: dict[str, Any],
        namespace: str = "franka",
        ros2: Any = None,
        *,
        manager: SessionManager | None = None,
        gripper_manager: SessionManager | None = None,
        controller_configuration: Any = None,
        subscriber_factory: Callable[[str, Callable[[str], None]], Any] | None = None,
        gripper_executor: Callable[[str, str, str], None] | None = None,
        clock_ns: Callable[[], int] = time.monotonic_ns,
        clock_id: str | None = None,
    ):
        self._namespace = namespace.strip("/") or "franka"
        self._ros2 = ros2
        self._manager = manager if manager is not None else SessionManager()
        self._gripper_manager = gripper_manager
        self._controller_configuration = controller_configuration
        self._subscriber_factory = subscriber_factory or (
            lambda topic, cb: RosGamepadSubscriber(ros2, topic, cb)
        )
        self._gripper_executor = gripper_executor
        self._clock_ns = clock_ns
        self._clock_id = clock_id or host_clock_id()

        raw_arm_ips = config.get("motion_arm_ips", {})
        self._arm_ips: dict[str, str] = (
            validate_arm_mapping(raw_arm_ips) if raw_arm_ips else {}
        )
        teleop_cfg = config.get("teleop_control", {}) or {}
        self._config: dict[str, Any] = {
            "robot_ip": "",
            "arm": "both",
            "linear_speed_m_s": self._clamp_speed(
                teleop_cfg.get("linear_speed_m_s", DEFAULT_LIN_SPEED),
                "linear_speed_m_s",
                MAX_SAFE_LIN_SPEED,
            ),
            "angular_speed_rad_s": self._clamp_speed(
                teleop_cfg.get("angular_speed_rad_s", DEFAULT_ANG_SPEED),
                "angular_speed_rad_s",
                MAX_SAFE_ANG_SPEED,
            ),
            "boost_linear_m_s": self._clamp_speed(
                teleop_cfg.get("boost_linear_m_s", DEFAULT_BOOST_LIN),
                "boost_linear_m_s",
                MAX_SAFE_LIN_SPEED,
            ),
            "boost_angular_rad_s": self._clamp_speed(
                teleop_cfg.get("boost_angular_rad_s", DEFAULT_BOOST_ANG),
                "boost_angular_rad_s",
                MAX_SAFE_ANG_SPEED,
            ),
        }

        self._lock = threading.RLock()
        self._closed = False
        self._running = False
        self._aborted = False
        self._input_topic = GAMEPAD_TOPIC
        self._subscriber: Any = None
        self._arms: dict[str, _ArmTeleopState] = {}
        self._last_arms_info: dict[str, dict[str, Any]] = {}
        # Remember per-IP gripper closed state across stop/re-arm so held objects are preserved.
        self._gripper_closed_by_ip: dict[str, bool] = {}

        self._boost_toggled = False
        self._prev_buttons: dict[str, bool] = {k: False for k in GAMEPAD_BUTTONS}
        self._prev_input_flags: dict[str, bool] = {
            "connected": False,
            "active": False,
            "deadman_left": False,
            "deadman_right": False,
        }
        self._source_cursor: dict[tuple[str, str], tuple[int, int]] = {}
        self._latest_packet: dict[str, Any] | None = None
        self._latest_packet_ns: int | None = None
        self._pending_packet_seq = 0
        self._processed_packet_seq = 0
        self._pending_halt_reason: str | None = None
        self._pending_halt_emergency = False

        self._last_error: str | None = None
        self._last_event: str | None = None
        self._recent_events: deque[dict[str, Any]] = deque(maxlen=RECENT_EVENTS_MAXLEN)
        self._packets_received = 0
        self._packets_rejected = 0
        self._watchdog_trips = 0

        self._control_stop = threading.Event()
        self._control_wake = threading.Event()
        self._control_thread: threading.Thread | None = None

    def _record_event(
        self,
        kind: str,
        *,
        side: str | None = None,
        detail: str | None = None,
        error: str | None = None,
        emit_log: bool = True,
    ) -> None:
        mono_s = round(self._clock_ns() / 1_000_000_000.0, 3)
        entry: dict[str, Any] = {
            "ts_ms": int(time.time() * 1000),
            "mono_s": mono_s,
            "event": kind,
        }
        if side is not None:
            entry["side"] = side
        if detail is not None:
            entry["detail"] = detail
        if error is not None:
            entry["error"] = str(error)[:240]
        with self._lock:
            self._recent_events.append(entry)
        if emit_log:
            parts = [f"[teleop_control] {kind}"]
            if side is not None:
                parts.append(f"side={side}")
            if detail is not None:
                parts.append(detail)
            if error is not None:
                parts.append(f"error={str(error)[:240]}")
            print(" ".join(parts), flush=True)

    @staticmethod
    def _arm_info_dict(arm: _ArmTeleopState, *, active_override: bool | None = None) -> dict[str, Any]:
        snap = {}
        if arm.session is not None:
            try:
                snap = arm.session.snapshot() or {}
            except Exception:
                snap = {}
        return {
            "robot_ip": arm.address,
            "active": (arm.command_id is not None) if active_override is None else active_override,
            "command_id": arm.command_id,
            "stopping_command_id": arm.stopping_command_id,
            "last_twist": list(arm.last_twist),
            "last_motion_id": arm.last_motion_id,
            "last_motion_status": arm.last_motion_status,
            "last_motion_error": arm.last_motion_error,
            "motion_starts": arm.motion_starts,
            "motion_failures": arm.motion_failures,
            "watchdog_exits": arm.watchdog_exits,
            "session_state": snap.get("state"),
            "robot_mode": snap.get("robot_mode"),
            "control_ready": snap.get("control_ready"),
            "control_error": snap.get("control_error"),
            "gripper_closed": arm.gripper_closed,
            "gripper_busy": arm.gripper_busy,
            "last_gripper_action": arm.last_gripper_action,
            "last_gripper_error": arm.last_gripper_error,
        }

    @staticmethod
    def _clamp_speed(value: Any, name: str, hard_max: float) -> float:
        num = _finite_number(value, name)
        if num <= 0.0 or num > hard_max:
            raise ValueError(f"{name} must be in (0, {hard_max:g}]")
        return num

    def _owner_key(self, side: str) -> tuple[str, str]:
        return (self.PREFIX, side)

    def _is_dual_arm_mode(self) -> bool:
        return bool(self._arm_ips or self._controller_configuration is not None)

    def get_tools(self) -> list[dict[str, Any]]:
        dual = self._is_dual_arm_mode()
        config_props: dict[str, Any] = {
            "linear_speed_m_s": {
                "type": "number",
                "title": "Default linear speed (m/s)",
                "scope": "instance",
                "minimum": 0.01,
                "maximum": MAX_SAFE_LIN_SPEED,
                "default": self._config["linear_speed_m_s"],
                "description": "Default Cartesian linear speed for fine positioning (m/s).",
            },
            "angular_speed_rad_s": {
                "type": "number",
                "title": "Default angular speed (rad/s)",
                "scope": "instance",
                "minimum": 0.05,
                "maximum": MAX_SAFE_ANG_SPEED,
                "default": self._config["angular_speed_rad_s"],
                "description": "Default Cartesian angular speed (rad/s).",
            },
            "boost_linear_m_s": {
                "type": "number",
                "title": "Boost linear speed (m/s)",
                "scope": "instance",
                "minimum": 0.01,
                "maximum": MAX_SAFE_LIN_SPEED,
                "default": self._config["boost_linear_m_s"],
                "description": "Boost Cartesian linear speed (strictly below 0.25 m/s native ceiling).",
            },
            "boost_angular_rad_s": {
                "type": "number",
                "title": "Boost angular speed (rad/s)",
                "scope": "instance",
                "minimum": 0.05,
                "maximum": MAX_SAFE_ANG_SPEED,
                "default": self._config["boost_angular_rad_s"],
                "description": "Boost Cartesian angular speed (strictly below 0.80 rad/s native ceiling).",
            },
        }
        if dual:
            config_props["arm"] = {
                "type": "string",
                "title": "Arm",
                "scope": "instance",
                "enum": ["both", "left", "right"],
                "default": "both",
                "description": "Select both arms (L1=left, R1=right) or restrict to a single arm.",
            }
            config_param_names = [
                "arm",
                "linear_speed_m_s",
                "angular_speed_rad_s",
                "boost_linear_m_s",
                "boost_angular_rad_s",
            ]
        else:
            config_props["robot_ip"] = {
                "type": "string",
                "title": "Robot IP",
                "scope": "instance",
                "x-sensitive": True,
                "description": "FR3 controller IP address for single-arm teleoperation.",
            }
            config_param_names = [
                "robot_ip",
                "linear_speed_m_s",
                "angular_speed_rad_s",
                "boost_linear_m_s",
                "boost_angular_rad_s",
            ]

        action_props = copy.deepcopy(config_props)
        action_props["input_topic"] = {
            "type": "string",
            "title": "Teleop Input Topic",
            "default": GAMEPAD_TOPIC,
            "description": "ROS 2 topic publishing motus.teleop.command/1 gamepad packets (data/teleop-gamepad).",
        }

        schema = action_schema(
            {
                "config": (
                    list(config_param_names),
                    "Configure target arm/IP and safe Cartesian speed limits while idle.",
                ),
                "start": (
                    ["input_topic", *config_param_names],
                    "Subscribe to motus.teleop.command/1 (data/teleop-gamepad) and arm 1 kHz Cartesian-velocity teleop.",
                ),
                "stop": ([], "Disarm teleop, stop active arm motion cleanly, and release arm sessions (preserving completed grasps)."),
                "stopmotion": ([], "Immediately stop all active arm motions."),
                "info": ([], "Inspect teleop state, active arms, watchdog status and speed limits."),
            },
            action_props,
        )
        schema["x-resource"] = "arm"
        schema["x-is-dangerous"] = True
        schema["x-hooks"] = {
            "on_interrupt_motion": {"action": "stopmotion"},
            "on_interrupt_all": {"action": "stopmotion"},
        }
        definition = tool(
            self.PREFIX,
            "actuator",
            (
                "Franka FR3 unified teleoperation card: 1 kHz Cartesian-velocity "
                "control from motus.teleop.command/1 (currently data/teleop-gamepad; "
                "L1/R1 deadman, 150 ms watchdog, non-blocking Franka Hand trigger)."
            ),
            schema,
            topic_in=[
                {
                    "port_id": "gamepad",
                    "format": GAMEPAD_FORMAT,
                    "schema": COMMAND_SCHEMA,
                    "desc": "motus.teleop.command/1 gamepad stream",
                }
            ],
        )
        definition["multiInstance"] = False
        definition["configSchema"] = {
            "type": "object",
            "properties": config_props,
            **({"required": ["robot_ip"]} if not dual else {}),
        }
        return [definition]

    def start(self) -> None:
        # Teleop arms lazily via explicit MCP `start` action.
        pass

    def stop(self) -> None:
        """Non-blocking teardown safe to call from asyncio or sync shutdown."""
        with self._lock:
            self._closed = True
        self._stop_teleop(release_sessions=True, emergency=False)

    def _resolve_target_arms(self, args: dict[str, Any]) -> dict[str, str]:
        if self._controller_configuration is not None:
            _, addresses, _, _ = self._controller_configuration.snapshot()
            mapped = validate_arm_mapping(addresses)
            self._arm_ips = dict(mapped)
            selected = args.get("arm", self._config.get("arm", "both"))
            if selected not in ("both", "left", "right"):
                raise ValueError("arm must be both, left, or right")
            return dict(mapped) if selected == "both" else {selected: mapped[selected]}

        if self._arm_ips:
            selected = args.get("arm", self._config.get("arm", "both"))
            if selected not in ("both", "left", "right"):
                raise ValueError("arm must be both, left, or right")
            return dict(self._arm_ips) if selected == "both" else {selected: self._arm_ips[selected]}

        robot_ip = args.get("robot_ip") or self._config.get("robot_ip", "")
        if not robot_ip:
            raise ValueError("robot_ip is required for single-arm teleop_control")
        return {"single": canonical_ip(robot_ip)}

    def _extract_input_topic(self, args: dict[str, Any]) -> str:
        topic = args.get("input_topic")
        if not topic:
            topics = args.get("topics")
            if isinstance(topics, list) and topics:
                first = topics[0]
                topic = first.get("topic") if isinstance(first, dict) else first
            elif isinstance(topics, dict):
                topic = topics.get("gamepad") or topics.get(GAMEPAD_FORMAT)
        if not topic:
            topic = self._input_topic or GAMEPAD_TOPIC
        if not isinstance(topic, str) or not topic.strip():
            raise ValueError("input_topic is required to start teleop_control")
        return topic.strip()

    def _apply_config_locked(self, args: dict[str, Any]) -> None:
        for key, hard_max in (
            ("linear_speed_m_s", MAX_SAFE_LIN_SPEED),
            ("angular_speed_rad_s", MAX_SAFE_ANG_SPEED),
            ("boost_linear_m_s", MAX_SAFE_LIN_SPEED),
            ("boost_angular_rad_s", MAX_SAFE_ANG_SPEED),
        ):
            if key in args and args[key] is not None:
                self._config[key] = self._clamp_speed(args[key], key, hard_max)
        if self._config["boost_linear_m_s"] < self._config["linear_speed_m_s"]:
            self._config["boost_linear_m_s"] = self._config["linear_speed_m_s"]
        if self._config["boost_angular_rad_s"] < self._config["angular_speed_rad_s"]:
            self._config["boost_angular_rad_s"] = self._config["angular_speed_rad_s"]
        if "robot_ip" in args and args["robot_ip"]:
            self._config["robot_ip"] = canonical_ip(args["robot_ip"])
        if "arm" in args and args["arm"] is not None:
            if args["arm"] not in ("both", "left", "right"):
                raise ValueError("arm must be both, left, or right")
            self._config["arm"] = args["arm"]

    def dispatch(self, action: str, args: dict[str, Any]) -> dict[str, Any] | None:
        if args.get("_tool_name", action) != self.PREFIX:
            return None
        if action == "Stop":
            action = "stopmotion"
        if action == "info":
            return self._info()
        if action == "config":
            with self._lock:
                if self._closed:
                    raise RuntimeError("Driver is shutting down")
                if self._running:
                    raise ValueError("Stop teleop_control before changing configuration")
                self._apply_config_locked(args)
                if args.get("input_topic"):
                    self._input_topic = str(args["input_topic"]).strip()
            return self._info()
        if action == "start":
            return self._start_teleop(args)
        if action == "stop":
            self._stop_teleop(release_sessions=True, emergency=False)
            return self._info()
        if action == "stopmotion":
            self._halt_all_arms_direct(emergency=True, reason="stopmotion")
            return self._info()
        return None

    def _start_teleop(self, args: dict[str, Any]) -> dict[str, Any]:
        with self._lock:
            if self._closed:
                raise RuntimeError("Driver is shutting down")
            was_running = self._running
        if was_running:
            self._stop_teleop(release_sessions=True, emergency=False)

        with self._lock:
            if self._closed:
                raise RuntimeError("Driver is shutting down")
            self._apply_config_locked(args)
            topic = self._extract_input_topic(args)
            target_arms = self._resolve_target_arms(args)
            closed_map = dict(self._gripper_closed_by_ip)

        # Acquire sessions and subscriber outside self._lock to avoid stalling info()/callbacks.
        arms: dict[str, _ArmTeleopState] = {}
        acquired: list[tuple[str, str]] = []
        try:
            for side, address in target_arms.items():
                arm_state = _ArmTeleopState(
                    side,
                    address,
                    gripper_closed=closed_map.get(address, False),
                )
                arm_state.session = self._manager.acquire(address, self._owner_key(side))
                acquired.append((side, address))
                arms[side] = arm_state
            subscriber = self._subscriber_factory(topic, self.on_raw_message)
        except Exception:
            for side, address in acquired:
                try:
                    self._manager.release(address, self._owner_key(side))
                except Exception:
                    pass
            raise

        with self._lock:
            if self._closed:
                # Shutdown raced with startup; tear down acquired resources outside lock.
                rollback = True
            else:
                rollback = False
                self._arms = arms
                self._last_arms_info = {}
                self._input_topic = topic
                self._subscriber = subscriber
                self._running = True
                self._aborted = False
                self._boost_toggled = False
                self._prev_buttons = {k: False for k in GAMEPAD_BUTTONS}
                self._prev_input_flags = {
                    "connected": False,
                    "active": False,
                    "deadman_left": False,
                    "deadman_right": False,
                }
                self._source_cursor.clear()
                self._latest_packet = None
                self._latest_packet_ns = None
                self._pending_packet_seq = 0
                self._processed_packet_seq = 0
                self._pending_halt_reason = None
                self._pending_halt_emergency = False
                self._last_error = None
                self._last_event = "started"
                self._recent_events.clear()
                self._control_stop = threading.Event()
                self._control_wake = threading.Event()
                self._control_thread = threading.Thread(
                    target=self._control_loop,
                    name="fr3-teleop-control",
                    daemon=True,
                )
                self._control_thread.start()

        if rollback:
            try:
                subscriber.close()
            except Exception:
                pass
            for side, address in acquired:
                try:
                    self._manager.release(address, self._owner_key(side))
                except Exception:
                    pass
            raise RuntimeError("Driver is shutting down")

        self._record_event(
            "started",
            detail=(
                f"topic={topic} arms={target_arms} "
                f"lin={self._config['linear_speed_m_s']}/{self._config['boost_linear_m_s']} "
                f"ang={self._config['angular_speed_rad_s']}/{self._config['boost_angular_rad_s']}"
            ),
        )
        return self._info()

    @staticmethod
    def _in_asyncio_loop() -> bool:
        try:
            asyncio.get_running_loop()
            return True
        except RuntimeError:
            return False

    def _stop_teleop(self, *, release_sessions: bool, emergency: bool) -> None:
        with self._lock:
            was_running = self._running
            self._running = False
            subscriber, self._subscriber = self._subscriber, None
            control_stop = self._control_stop
            control_wake = self._control_wake
            control_thread, self._control_thread = self._control_thread, None
            arms = list(self._arms.values())
            rx_count = self._packets_received
            rej_count = self._packets_rejected
            wd_count = self._watchdog_trips
            for arm in arms:
                self._gripper_closed_by_ip[arm.address] = arm.gripper_closed
            if release_sessions:
                self._arms = {}

        control_stop.set()
        control_wake.set()
        if subscriber is not None:
            try:
                subscriber.close()
            except Exception as exc:
                log.warning("teleop_control subscriber close error: %s", exc)

        in_loop = self._in_asyncio_loop()
        if (
            not in_loop
            and control_thread is not None
            and control_thread is not threading.current_thread()
        ):
            control_thread.join(timeout=0.2)

        for arm in arms:
            self._halt_arm_unlocked(arm, emergency=emergency, reason="stop")
            if release_sessions:
                # Snapshot final per-arm diagnostics before releasing session so
                # post-stop info() retains last_motion_status / last_motion_error.
                with self._lock:
                    self._last_arms_info[arm.side] = self._arm_info_dict(arm, active_override=False)
                # Join any active gripper worker thread before releasing its session.
                gthread = arm.gripper_thread
                if (
                    not in_loop
                    and gthread is not None
                    and gthread is not threading.current_thread()
                    and gthread.is_alive()
                ):
                    gthread.join(timeout=GRIPPER_JOIN_TIMEOUT_S)
                if arm.session is not None:
                    try:
                        self._manager.release(arm.address, self._owner_key(arm.side))
                    except Exception as exc:
                        log.warning("teleop_control arm release error (%s): %s", arm.side, exc)
                    arm.session = None
                with arm.gripper_lock:
                    gsess, arm.gripper_session = arm.gripper_session, None
                if gsess is not None and self._gripper_manager is not None:
                    # Releasing GripperSession stops only in-flight motion; a
                    # completed grasp preserves holding force on Franka Hand.
                    try:
                        self._gripper_manager.release(arm.address, self._owner_key(arm.side))
                    except Exception as exc:
                        log.warning("teleop_control gripper release error (%s): %s", arm.side, exc)

        if was_running:
            self._record_event(
                "stopped",
                detail=f"rx={rx_count} rejected={rej_count} watchdog_trips={wd_count}",
            )

    def _halt_all_arms_direct(self, *, emergency: bool, reason: str) -> None:
        with self._lock:
            arms = list(self._arms.values())
            self._last_event = reason
            if reason == "ps_abort":
                self._aborted = True
        self._record_event(reason, detail=f"emergency={emergency}")
        for arm in arms:
            self._halt_arm_unlocked(arm, emergency=emergency, reason=reason)

    def _observe_terminal_motion(
        self,
        arm: _ArmTeleopState,
        cmd_id: str,
        motion: dict[str, Any],
        session: Any,
    ) -> None:
        status = motion.get("status")
        err = motion.get("error")
        snap = {}
        try:
            snap = session.snapshot() or {}
        except Exception:
            snap = {}
        robot_mode = snap.get("robot_mode")
        now_ns = self._clock_ns()
        with self._lock:
            arm.last_motion_id = cmd_id
            arm.last_motion_status = status
            if err is not None:
                arm.last_motion_error = str(err)[:240]
            if isinstance(err, str) and "native_watchdog_timeout" in err:
                arm.watchdog_exits += 1
            if status == "failed":
                arm.motion_failures += 1
                msg = str(err or "native_motion_failed")[:240]
                arm.last_motion_error = msg
                self._last_error = msg
                arm.retry_after_ns = now_ns + FAILURE_RETRY_COOLDOWN_NS
        self._record_event(
            "cart_vel_terminal",
            side=arm.side,
            detail=f"id={cmd_id[:8]} status={status} robot_mode={robot_mode}",
            error=str(err) if err else None,
        )

    def _halt_arm_unlocked(
        self,
        arm: _ArmTeleopState,
        *,
        emergency: bool,
        reason: str = "halt",
    ) -> None:
        """Stop an arm's active Cartesian velocity stream. MUST be called outside `self._lock`."""
        with self._lock:
            session = arm.session
            cmd_id = arm.command_id
            arm.last_twist = (0.0,) * 6
            arm.command_id = None
            if cmd_id is not None and not emergency:
                arm.stopping_command_id = cmd_id
        if session is None or cmd_id is None:
            return
        self._record_event(
            "cart_vel_halt",
            side=arm.side,
            detail=f"id={cmd_id[:8]} emergency={emergency} reason={reason}",
        )
        owner = self._owner_key(arm.side)
        try:
            if not emergency:
                try:
                    session.send_cartesian_vel(owner, cmd_id, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
                except Exception:
                    pass
                motion = session.stop_cartesian_vel(owner, cmd_id)
            else:
                motion = session.stop_motion(owner=owner, command_id=cmd_id)
            if isinstance(motion, dict) and motion.get("status") in TERMINAL_STATUSES:
                self._observe_terminal_motion(arm, cmd_id, motion, session)
                with self._lock:
                    if arm.stopping_command_id == cmd_id:
                        arm.stopping_command_id = None
                        arm.waiting_stopping_since_ns = None
        except Exception as exc:
            err = str(exc)[:240]
            with self._lock:
                self._last_error = err
                arm.last_motion_error = err
            self._record_event("cart_vel_halt_error", side=arm.side, error=err)

    def _drive_arm_unlocked(
        self,
        arm: _ArmTeleopState,
        twist: tuple[float, float, float, float, float, float],
        max_lin: float,
        max_ang: float,
    ) -> None:
        """Start or feed a Cartesian velocity stream. MUST be called outside `self._lock`."""
        now_ns = self._clock_ns()
        with self._lock:
            session = arm.session
            cmd_id = arm.command_id
            stopping_id = arm.stopping_command_id
            retry_after_ns = arm.retry_after_ns
        if session is None:
            return
        owner = self._owner_key(arm.side)

        # If a prior smooth CART_VEL_STOP ramp-down owned by us is still settling,
        # wait benignly without surfacing a spurious error until it terminates.
        if cmd_id is None and stopping_id is not None:
            try:
                prev_motion = session.motion(stopping_id)
            except Exception:
                prev_motion = {"status": "idle"}
            prev_status = prev_motion.get("status")
            if prev_status not in ("idle", *TERMINAL_STATUSES):
                log_enter = False
                with self._lock:
                    if arm.waiting_stopping_since_ns is None:
                        arm.waiting_stopping_since_ns = now_ns
                        log_enter = True
                if log_enter:
                    self._record_event(
                        "cart_vel_wait_stopping",
                        side=arm.side,
                        detail=f"id={stopping_id[:8]} status={prev_status}",
                    )
                return
            with self._lock:
                wait_since = arm.waiting_stopping_since_ns
                if arm.stopping_command_id == stopping_id:
                    arm.stopping_command_id = None
                    arm.waiting_stopping_since_ns = None
            if prev_status in TERMINAL_STATUSES:
                self._observe_terminal_motion(arm, stopping_id, prev_motion, session)
            if wait_since is not None:
                wait_ms = round(max(0.0, (now_ns - wait_since) / 1_000_000.0), 1)
                self._record_event(
                    "cart_vel_stopping_cleared",
                    side=arm.side,
                    detail=f"id={stopping_id[:8]} wait_ms={wait_ms} status={prev_status}",
                    error=prev_motion.get("error"),
                )
            with self._lock:
                retry_after_ns = arm.retry_after_ns

        if cmd_id is not None:
            try:
                motion = session.motion(cmd_id)
                if motion.get("status") in TERMINAL_STATUSES:
                    self._observe_terminal_motion(arm, cmd_id, motion, session)
                    cmd_id = None
                    with self._lock:
                        arm.command_id = None
                        retry_after_ns = arm.retry_after_ns
            except Exception as exc:
                err = str(exc)[:240]
                cmd_id = None
                with self._lock:
                    arm.command_id = None
                    arm.last_motion_error = err
                    self._last_error = err
                self._record_event("cart_vel_poll_error", side=arm.side, error=err)

        if cmd_id is None:
            if now_ns < retry_after_ns:
                return
            try:
                cmd_id = session.start_cartesian_vel(
                    owner,
                    max_lin_m_s=max_lin,
                    max_ang_rad_s=max_ang,
                    watchdog_ms=WATCHDOG_MS,
                )
            except Exception as exc:
                err = str(exc)[:240]
                with self._lock:
                    self._last_error = err
                    arm.last_motion_error = err
                    arm.motion_failures += 1
                    arm.retry_after_ns = now_ns + FAILURE_RETRY_COOLDOWN_NS
                self._record_event("cart_vel_start_error", side=arm.side, error=err)
                return
            snap = {}
            try:
                snap = session.snapshot() or {}
            except Exception:
                snap = {}
            with self._lock:
                arm.command_id = cmd_id
                arm.stopping_command_id = None
                arm.waiting_stopping_since_ns = None
                arm.last_motion_id = cmd_id
                arm.last_motion_status = "running"
                arm.motion_starts += 1
            self._record_event(
                "cart_vel_start",
                side=arm.side,
                detail=(
                    f"id={cmd_id[:8]} max_lin={max_lin} max_ang={max_ang} "
                    f"session_state={snap.get('state')} robot_mode={snap.get('robot_mode')} "
                    f"control_ready={snap.get('control_ready')}"
                ),
            )

        try:
            clamped = session.send_cartesian_vel(owner, cmd_id, *twist)
        except Exception as exc:
            err = str(exc)[:240]
            with self._lock:
                self._last_error = err
                arm.last_motion_error = err
                arm.motion_failures += 1
                arm.retry_after_ns = now_ns + FAILURE_RETRY_COOLDOWN_NS
            self._record_event("cart_vel_send_error", side=arm.side, error=err)
            self._halt_arm_unlocked(arm, emergency=False, reason="send_error")
            return

        with self._lock:
            arm.last_twist = clamped
            self._last_error = None

    def _trigger_gripper_async(self, arm: _ArmTeleopState, action: str) -> None:
        with self._lock:
            if arm.gripper_busy:
                return
            arm.gripper_busy = True
            arm.last_gripper_action = action
        self._record_event("gripper_trigger", side=arm.side, detail=f"action={action}")

        def _worker() -> None:
            try:
                if self._gripper_executor is not None:
                    self._gripper_executor(arm.side, arm.address, action)
                else:
                    self._run_gripper_command(arm, action)
                with self._lock:
                    arm.gripper_closed = action == "close"
                    self._gripper_closed_by_ip[arm.address] = arm.gripper_closed
                    arm.last_gripper_error = None
                self._record_event("gripper_done", side=arm.side, detail=f"action={action}")
            except Exception as exc:
                err = str(exc)[:240]
                with self._lock:
                    arm.last_gripper_error = err
                self._record_event("gripper_error", side=arm.side, detail=f"action={action}", error=err)
            finally:
                with self._lock:
                    arm.gripper_busy = False

        thread = threading.Thread(
            target=_worker,
            name=f"fr3-teleop-gripper-{arm.side}",
            daemon=True,
        )
        with self._lock:
            arm.gripper_thread = thread
        thread.start()

    def _run_gripper_command(self, arm: _ArmTeleopState, action: str) -> None:
        if self._gripper_manager is None:
            raise RuntimeError("Gripper manager is not configured")
        owner = self._owner_key(arm.side)
        with arm.gripper_lock:
            if not self._running or self._closed:
                return
            if arm.gripper_session is None:
                arm.gripper_session = self._gripper_manager.acquire(arm.address, owner)
            session = arm.gripper_session
        snapshot = session.snapshot()
        if not snapshot.get("connected") or not snapshot.get("control_ready"):
            raise RuntimeError(snapshot.get("control_error") or "Gripper is not ready")
        max_width = snapshot.get("max_width")
        if action == "open":
            width = GRIPPER_OPEN_WIDTH_M
            if isinstance(max_width, (int, float)) and max_width > 0:
                width = min(width, float(max_width))
            cmd_id = session.command(
                owner,
                "set_position",
                width_m=width,
                speed_m_s=GRIPPER_SPEED_M_S,
                timeout_s=10.0,
            )
        elif action == "close":
            cmd_id = session.command(
                owner,
                "grasp",
                width_m=0.0,
                speed_m_s=GRIPPER_SPEED_M_S,
                force_n=GRIPPER_GRASP_FORCE_N,
                epsilon_inner_m=GRIPPER_OPEN_WIDTH_M,
                epsilon_outer_m=GRIPPER_OPEN_WIDTH_M,
                timeout_s=10.0,
            )
        else:
            raise ValueError(f"Unsupported gripper action: {action}")
        session.wait(cmd_id, timeout=12.0)

    def _arm_deadman_pressed(self, side: str, packet: dict[str, Any]) -> bool:
        if side == "left":
            return bool(packet["deadman_left"])
        if side == "right":
            return bool(packet["deadman_right"])
        return bool(packet["deadman_left"] or packet["deadman_right"])

    def on_raw_message(self, raw_data: str) -> None:
        """Strictly non-blocking ROS2 `std_msgs/msg/String` callback."""
        try:
            payload = json.loads(raw_data)
        except Exception as exc:
            err = f"Invalid gamepad JSON: {type(exc).__name__}"
            with self._lock:
                self._packets_rejected += 1
                self._last_error = err
                self._pending_halt_reason = "invalid_json"
                self._pending_halt_emergency = False
            self._record_event("invalid_json", error=err)
            self._control_wake.set()
            return
        self.on_packet(payload)

    def on_packet(self, payload: dict[str, Any], *, now_ns: int | None = None) -> None:
        """Strictly non-blocking packet validation & mailbox enqueue (zero RobotSession I/O)."""
        ts_ns = self._clock_ns() if now_ns is None else int(now_ns)
        try:
            packet = validate_gamepad_input(
                payload,
                clock_id=self._clock_id,
                now_ns=ts_ns,
                max_age_ns=MAX_GAMEPAD_AGE_NS,
            )
        except ValueError as exc:
            err = str(exc)
            with self._lock:
                self._packets_rejected += 1
                self._last_error = err
                self._pending_halt_reason = "invalid_packet"
                self._pending_halt_emergency = False
            self._record_event("invalid_packet", error=err)
            self._control_wake.set()
            return

        source_key = (packet["instance_id"], packet["device_id"])
        epoch = packet["connection_epoch"]
        seq = packet["sequence"]

        with self._lock:
            if not self._running or self._closed:
                return
            prev_cursor = self._source_cursor.get(source_key)
            if prev_cursor is not None:
                prev_epoch, prev_seq = prev_cursor
                if epoch < prev_epoch or (epoch == prev_epoch and seq <= prev_seq):
                    self._packets_rejected += 1
                    self._last_error = "out_of_order_sequence"
                    log_ooo = self._packets_rejected <= 3 or self._packets_rejected % 50 == 0
                    if log_ooo:
                        self._record_event(
                            "out_of_order_sequence",
                            detail=f"epoch={epoch}/{prev_epoch} seq={seq}/{prev_seq}",
                        )
                    return
            self._source_cursor[source_key] = (epoch, seq)
            self._packets_received += 1
            self._latest_packet = packet
            self._latest_packet_ns = ts_ns
            self._pending_packet_seq += 1
            self._pending_halt_reason = None
        self._control_wake.set()

    def process_once(self, *, now_ns: int | None = None) -> bool:
        """Execute one control/watchdog step; all RobotSession I/O runs outside `self._lock`.

        Returns True if the 150 ms watchdog tripped on this step.
        """
        ts_ns = self._clock_ns() if now_ns is None else int(now_ns)
        actions: list[tuple[str, _ArmTeleopState, Any]] = []
        gripper_actions: list[tuple[_ArmTeleopState, str]] = []
        edge_events: list[tuple[str, str | None]] = []
        watchdog_tripped = False
        max_lin = DEFAULT_BOOST_LIN
        max_ang = DEFAULT_BOOST_ANG

        with self._lock:
            if not self._running or self._closed:
                return False
            arms = list(self._arms.values())
            max_lin = self._config["boost_linear_m_s"]
            max_ang = self._config["boost_angular_rad_s"]

            if self._pending_halt_reason is not None:
                reason = self._pending_halt_reason
                emergency = self._pending_halt_emergency
                self._pending_halt_reason = None
                self._pending_halt_emergency = False
                self._last_event = reason
                for arm in arms:
                    actions.append(("halt", arm, (emergency, reason)))
            elif self._pending_packet_seq != self._processed_packet_seq and self._latest_packet is not None:
                self._processed_packet_seq = self._pending_packet_seq
                packet = self._latest_packet
                prev = self._prev_buttons
                curr = extract_gamepad_buttons(packet)
                self._prev_buttons = dict(curr)

                for flag in ("connected", "active", "deadman_left", "deadman_right"):
                    new_val = bool(packet[flag])
                    if new_val != self._prev_input_flags[flag]:
                        self._prev_input_flags[flag] = new_val
                        edge_events.append((f"input_{flag}", f"{flag}={new_val}"))

                if curr["ps"]:
                    if not self._aborted:
                        edge_events.append(("ps_abort", "ps_button_pressed"))
                    self._aborted = True
                    self._boost_toggled = False
                    self._last_event = "ps_abort"
                    for arm in arms:
                        actions.append(("halt", arm, (True, "ps_abort")))
                elif self._aborted:
                    pass
                elif not packet["connected"] or not packet["active"]:
                    self._last_event = "inactive_or_disconnected"
                    for arm in arms:
                        actions.append(("halt", arm, (False, "inactive_or_disconnected")))
                else:
                    if curr["triangle"] and not prev.get("triangle", False):
                        self._boost_toggled = not self._boost_toggled
                    boost_active = bool(packet["boost"] or self._boost_toggled)
                    twist = compute_twist(
                        extract_gamepad_axes(packet),
                        boost_active=boost_active,
                        linear_speed=self._config["linear_speed_m_s"],
                        angular_speed=self._config["angular_speed_rad_s"],
                        boost_linear=max_lin,
                        boost_angular=max_ang,
                    )
                    cross_rise = curr["cross"] and not prev.get("cross", False)
                    circle_rise = curr["circle"] and not prev.get("circle", False)
                    square_rise = curr["square"] and not prev.get("square", False)

                    for arm in arms:
                        if self._arm_deadman_pressed(arm.side, packet):
                            actions.append(("drive", arm, twist))
                            if circle_rise:
                                gripper_actions.append((arm, "open"))
                            elif square_rise:
                                gripper_actions.append((arm, "close"))
                            elif cross_rise:
                                next_act = "open" if arm.gripper_closed else "close"
                                gripper_actions.append((arm, next_act))
                        else:
                            actions.append(("halt", arm, (False, "deadman_released")))
            elif self._latest_packet_ns is not None and (ts_ns - self._latest_packet_ns) > MAX_GAMEPAD_AGE_NS:
                if any(arm.command_id is not None for arm in arms):
                    self._watchdog_trips += 1
                    self._last_event = "watchdog_timeout"
                    watchdog_tripped = True
                    age_ms = round((ts_ns - self._latest_packet_ns) / 1_000_000.0, 1)
                    edge_events.append(("watchdog_timeout", f"age_ms={age_ms}"))
                    for arm in arms:
                        actions.append(("halt", arm, (False, "watchdog_timeout")))

        for ev_kind, ev_detail in edge_events:
            self._record_event(ev_kind, detail=ev_detail)

        # Execute all blocking RobotSession calls outside self._lock!
        for kind, arm, payload in actions:
            if kind == "halt":
                emergency, reason = payload
                self._halt_arm_unlocked(arm, emergency=bool(emergency), reason=str(reason))
            elif kind == "drive":
                self._drive_arm_unlocked(arm, payload, max_lin, max_ang)

        for arm, g_action in gripper_actions:
            self._trigger_gripper_async(arm, g_action)

        return watchdog_tripped

    def check_watchdog(self, *, now_ns: int | None = None) -> bool:
        """Check 150 ms freshness on local monotonic clock; returns True if tripped."""
        return self.process_once(now_ns=now_ns)

    def _control_loop(self) -> None:
        while not self._control_stop.is_set():
            self._control_wake.wait(timeout=FEED_PERIOD_S)
            self._control_wake.clear()
            if self._control_stop.is_set():
                break
            try:
                self.process_once()
            except Exception as exc:
                log.warning("teleop_control worker error: %s", exc)

    def _info(self) -> dict[str, Any]:
        with self._lock:
            now_ns = self._clock_ns()
            age_ms = (
                None
                if self._latest_packet_ns is None
                else round(max(0.0, (now_ns - self._latest_packet_ns) / 1_000_000.0), 1)
            )
            fresh = age_ms is not None and age_ms <= WATCHDOG_MS
            any_moving = any(arm.command_id is not None for arm in self._arms.values())
            if self._aborted:
                state = "aborted"
            elif self._running:
                state = "running" if any_moving else "ready"
            else:
                state = "idle"
            topic_in = [
                {
                    "port_id": "gamepad",
                    "format": GAMEPAD_FORMAT,
                    "schema": COMMAND_SCHEMA,
                    **({"topic": self._input_topic} if self._input_topic else {}),
                }
            ]
            arms_info = (
                {side: self._arm_info_dict(arm) for side, arm in self._arms.items()}
                if self._arms
                else copy.deepcopy(self._last_arms_info)
            )
            return {
                "state": state,
                "input_topic": self._input_topic,
                "topic_in": topic_in,
                "topic_out": [],
                "config": copy.deepcopy(self._config),
                "arms": arms_info,
                "boost_toggled": self._boost_toggled,
                "aborted": self._aborted,
                "packet_fresh": fresh,
                "last_packet_age_ms": age_ms,
                "connected": bool((self._latest_packet or {}).get("connected", False)) and fresh,
                "active": bool((self._latest_packet or {}).get("active", False)) and fresh,
                "last_event": self._last_event,
                "recent_events": copy.deepcopy(list(self._recent_events)),
                "error": self._last_error,
                "stats": {
                    "packets_received": self._packets_received,
                    "packets_rejected": self._packets_rejected,
                    "watchdog_trips": self._watchdog_trips,
                },
            }
