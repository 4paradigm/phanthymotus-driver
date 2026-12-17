"""Safe 1 kHz Cartesian-velocity PS5 DualSense teleop actuator card for Franka FR3."""

from __future__ import annotations

import asyncio
import copy
import json
import logging
import math
import threading
import time
from typing import Any, Callable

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

GAMEPAD_SCHEMA = "motus.gamepad/1"
GAMEPAD_FORMAT = "data/gamepad-cmd"

WATCHDOG_MS = 150.0
WATCHDOG_S = WATCHDOG_MS / 1000.0
FEED_PERIOD_S = 0.02  # 50 Hz watchdog & command keepalive tick

DEFAULT_LIN_SPEED = 0.08
DEFAULT_ANG_SPEED = 0.35
DEFAULT_BOOST_LIN = 0.18
DEFAULT_BOOST_ANG = 0.65

# Hard Python ceilings strictly below C++ hard limits (0.25 m/s, 0.80 rad/s).
MAX_SAFE_LIN_SPEED = 0.24
MAX_SAFE_ANG_SPEED = 0.78

GRIPPER_OPEN_WIDTH_M = 0.08
GRIPPER_SPEED_M_S = 0.05
GRIPPER_GRASP_FORCE_N = 30.0

REQUIRED_AXES = ("lx", "ly", "rx", "ry", "l2", "r2", "dpad_x", "dpad_y")
REQUIRED_BUTTONS = (
    "cross",
    "circle",
    "triangle",
    "square",
    "l1",
    "r1",
    "l3",
    "r3",
    "options",
    "create",
    "ps",
)


def _finite_number(value: Any, name: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise ValueError(f"{name} must be a finite number")
    return float(value)


def _strict_bool(value: Any, name: str) -> bool:
    if not isinstance(value, bool):
        raise ValueError(f"{name} must be a boolean")
    return value


def validate_gamepad_packet(payload: Any) -> dict[str, Any]:
    """Validate a `motus.gamepad/1` wire packet; raises ValueError on any contract violation."""
    if not isinstance(payload, dict):
        raise ValueError("Gamepad packet must be a JSON object")
    if payload.get("schema") != GAMEPAD_SCHEMA:
        raise ValueError(f"Unsupported gamepad schema: {payload.get('schema')!r}")

    seq = payload.get("seq")
    if isinstance(seq, bool) or not isinstance(seq, int) or seq < 0:
        raise ValueError("seq must be a non-negative integer")
    stamp_ms = _finite_number(payload.get("stamp_ms"), "stamp_ms")
    mono_ns = payload.get("mono_ns")
    if isinstance(mono_ns, bool) or not isinstance(mono_ns, int) or mono_ns < 0:
        raise ValueError("mono_ns must be a non-negative integer")
    device = payload.get("device")
    if not isinstance(device, str):
        raise ValueError("device must be a string")

    connected = _strict_bool(payload.get("connected"), "connected")
    active = _strict_bool(payload.get("active"), "active")
    deadman_left = _strict_bool(payload.get("deadman_left"), "deadman_left")
    deadman_right = _strict_bool(payload.get("deadman_right"), "deadman_right")
    boost = _strict_bool(payload.get("boost"), "boost")

    raw_axes = payload.get("axes")
    if not isinstance(raw_axes, dict):
        raise ValueError("axes must be a JSON object")
    axes: dict[str, float] = {}
    for key in REQUIRED_AXES:
        if key not in raw_axes:
            raise ValueError(f"Missing required axis: {key}")
        val = _finite_number(raw_axes[key], f"axes.{key}")
        if key in ("l2", "r2"):
            axes[key] = max(0.0, min(1.0, val))
        elif key in ("dpad_x", "dpad_y"):
            if val not in (-1.0, 0.0, 1.0):
                raise ValueError(f"axes.{key} must be -1, 0, or 1")
            axes[key] = val
        else:
            axes[key] = max(-1.0, min(1.0, val))

    raw_buttons = payload.get("buttons")
    if not isinstance(raw_buttons, dict):
        raise ValueError("buttons must be a JSON object")
    buttons: dict[str, bool] = {}
    for key in REQUIRED_BUTTONS:
        if key not in raw_buttons:
            raise ValueError(f"Missing required button: {key}")
        buttons[key] = _strict_bool(raw_buttons[key], f"buttons.{key}")

    return {
        "schema": GAMEPAD_SCHEMA,
        "seq": seq,
        "stamp_ms": stamp_ms,
        "mono_ns": mono_ns,
        "device": device,
        "connected": connected,
        "active": active,
        "deadman_left": deadman_left,
        "deadman_right": deadman_right,
        "boost": boost,
        "axes": axes,
        "buttons": buttons,
    }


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
    """Subscribe to `std_msgs/msg/String` (`data/gamepad-cmd`) on the Core DDS domain."""

    def __init__(self, ros2: Any, topic: str, callback: Callable[[str], None]):
        from rclpy.node import Node
        from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
        from std_msgs.msg import String

        if ros2 is None or getattr(ros2, "ctx_core", None) is None:
            raise RuntimeError("Core ROS 2 context is required to subscribe to gamepad topics")
        self._ros2 = ros2
        self._node = Node(
            "franka_gamepad_teleop_" + topic.strip("/").replace("/", "_")[:48],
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
    def __init__(self, side: str, address: str):
        self.side = side
        self.address = address
        self.session: Any = None
        self.command_id: str | None = None
        self.last_twist: tuple[float, float, float, float, float, float] = (0.0,) * 6
        self.gripper_session: Any = None
        self.gripper_closed: bool = False
        self.gripper_busy: bool = False
        self.last_gripper_action: str | None = None
        self.last_gripper_error: str | None = None


class GamepadTeleopPlugin:
    """PS5 DualSense 1 kHz Cartesian-velocity teleop card sharing RobotSession ownership."""

    PREFIX = "gamepad_teleop"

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
        clock: Callable[[], float] = time.monotonic,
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
        self._clock = clock

        raw_arm_ips = config.get("motion_arm_ips", {})
        self._arm_ips: dict[str, str] = (
            validate_arm_mapping(raw_arm_ips) if raw_arm_ips else {}
        )
        teleop_cfg = config.get("gamepad_teleop", {}) or {}
        self._config: dict[str, Any] = {
            "robot_ip": "",
            "arm": "both" if self._arm_ips else "single",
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
        self._input_topic = ""
        self._subscriber: Any = None
        self._arms: dict[str, _ArmTeleopState] = {}
        self._boost_toggled = False
        self._prev_buttons: dict[str, bool] = {k: False for k in REQUIRED_BUTTONS}
        self._last_packet: dict[str, Any] | None = None
        self._last_packet_mono: float | None = None
        self._last_error: str | None = None
        self._last_event: str | None = None
        self._packets_received = 0
        self._packets_rejected = 0
        self._watchdog_trips = 0

        self._watchdog_stop = threading.Event()
        self._watchdog_thread: threading.Thread | None = None

    @staticmethod
    def _clamp_speed(value: Any, name: str, hard_max: float) -> float:
        num = _finite_number(value, name)
        if num <= 0.0 or num > hard_max:
            raise ValueError(f"{name} must be in (0, {hard_max:g}]")
        return num

    def _owner_key(self, side: str) -> tuple[str, str]:
        return (self.PREFIX, side)

    def get_tools(self) -> list[dict[str, Any]]:
        properties: dict[str, Any] = {
            "input_topic": {
                "type": "string",
                "title": "Gamepad Input Topic",
                "description": "ROS 2 topic publishing motus.gamepad/1 JSON packets (data/gamepad-cmd).",
            },
            "linear_speed_m_s": {
                "type": "number",
                "title": "Default linear speed (m/s)",
                "minimum": 0.01,
                "maximum": MAX_SAFE_LIN_SPEED,
                "default": self._config["linear_speed_m_s"],
            },
            "angular_speed_rad_s": {
                "type": "number",
                "title": "Default angular speed (rad/s)",
                "minimum": 0.05,
                "maximum": MAX_SAFE_ANG_SPEED,
                "default": self._config["angular_speed_rad_s"],
            },
            "boost_linear_m_s": {
                "type": "number",
                "title": "Boost linear speed (m/s)",
                "minimum": 0.01,
                "maximum": MAX_SAFE_LIN_SPEED,
                "default": self._config["boost_linear_m_s"],
            },
            "boost_angular_rad_s": {
                "type": "number",
                "title": "Boost angular speed (rad/s)",
                "minimum": 0.05,
                "maximum": MAX_SAFE_ANG_SPEED,
                "default": self._config["boost_angular_rad_s"],
            },
        }
        if self._arm_ips or self._controller_configuration is not None:
            properties["arm"] = {
                "type": "string",
                "title": "Arm",
                "enum": ["both", "left", "right"],
                "default": "both",
                "description": "Select both arms (L1=left, R1=right) or restrict to a single arm.",
            }
        else:
            properties["robot_ip"] = {
                "type": "string",
                "title": "Robot IP",
                "x-sensitive": True,
                "description": "FR3 controller IP address for single-arm gamepad teleop.",
            }

        schema = action_schema(
            {
                "start": (
                    ["input_topic"],
                    "Subscribe to motus.gamepad/1 and arm 1 kHz Cartesian-velocity teleop.",
                ),
                "stop": ([], "Disarm teleop, stop all active arms cleanly, and release connections."),
                "stopmotion": ([], "Immediately stop all active arm motions."),
                "info": ([], "Inspect teleop state, active arms, watchdog status and speed limits."),
            },
            properties,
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
            "Franka FR3 PS5 DualSense 1 kHz Cartesian-velocity teleop (L1/R1 deadman, 150 ms watchdog, Franka Hand trigger).",
            schema,
            topic_in=[{"format": GAMEPAD_FORMAT, "desc": "motus.gamepad/1 DualSense stream"}],
        )
        definition["multiInstance"] = False
        return [definition]

    def start(self) -> None:
        # Teleop arms lazily via explicit MCP `start` action with input_topic.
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
            if selected == "both":
                return dict(mapped)
            return {selected: mapped[selected]}

        if self._arm_ips:
            selected = args.get("arm", self._config.get("arm", "both"))
            if selected not in ("both", "left", "right"):
                raise ValueError("arm must be both, left, or right")
            if selected == "both":
                return dict(self._arm_ips)
            return {selected: self._arm_ips[selected]}

        robot_ip = args.get("robot_ip") or self._config.get("robot_ip", "")
        if not robot_ip:
            raise ValueError("robot_ip is required for single-arm gamepad_teleop")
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
            topic = self._input_topic
        if not isinstance(topic, str) or not topic.strip():
            raise ValueError("input_topic is required to start gamepad_teleop")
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
            if args["arm"] not in ("both", "left", "right", "single"):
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
                    raise ValueError("Stop gamepad_teleop before changing configuration")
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
            self._stop_all_arms(emergency=True, reason="stopmotion")
            return self._info()
        return None

    def _start_teleop(self, args: dict[str, Any]) -> dict[str, Any]:
        with self._lock:
            if self._closed:
                raise RuntimeError("Driver is shutting down")
            if self._running:
                self._stop_teleop(release_sessions=True, emergency=False)
            self._apply_config_locked(args)
            topic = self._extract_input_topic(args)
            target_arms = self._resolve_target_arms(args)

            arms: dict[str, _ArmTeleopState] = {}
            acquired: list[tuple[str, str]] = []
            try:
                for side, address in target_arms.items():
                    arm_state = _ArmTeleopState(side, address)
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

            self._arms = arms
            self._input_topic = topic
            self._subscriber = subscriber
            self._running = True
            self._aborted = False
            self._boost_toggled = False
            self._prev_buttons = {k: False for k in REQUIRED_BUTTONS}
            self._last_packet = None
            self._last_packet_mono = None
            self._last_error = None
            self._last_event = "started"
            self._watchdog_stop = threading.Event()
            self._watchdog_thread = threading.Thread(
                target=self._watchdog_loop,
                name="fr3-gamepad-watchdog",
                daemon=True,
            )
            self._watchdog_thread.start()
        return self._info()

    def _stop_teleop(self, *, release_sessions: bool, emergency: bool) -> None:
        with self._lock:
            self._running = False
            subscriber, self._subscriber = self._subscriber, None
            watchdog_stop = self._watchdog_stop
            watchdog_thread, self._watchdog_thread = self._watchdog_thread, None
            arms = list(self._arms.values())
            if release_sessions:
                self._arms = {}

        watchdog_stop.set()
        if subscriber is not None:
            try:
                subscriber.close()
            except Exception as exc:
                log.warning("gamepad_teleop subscriber close error: %s", exc)

        for arm in arms:
            self._halt_arm(arm, emergency=emergency)
            if release_sessions:
                if arm.session is not None:
                    try:
                        self._manager.release(arm.address, self._owner_key(arm.side))
                    except Exception as exc:
                        log.warning("gamepad_teleop arm release error (%s): %s", arm.side, exc)
                    arm.session = None
                if arm.gripper_session is not None and self._gripper_manager is not None:
                    try:
                        self._gripper_manager.release(arm.address, self._owner_key(arm.side))
                    except Exception as exc:
                        log.warning("gamepad_teleop gripper release error (%s): %s", arm.side, exc)
                    arm.gripper_session = None

        # Never block an asyncio event loop with a synchronous thread.join().
        if watchdog_thread is not None and watchdog_thread is not threading.current_thread():
            in_event_loop = False
            try:
                asyncio.get_running_loop()
                in_event_loop = True
            except RuntimeError:
                in_event_loop = False
            if not in_event_loop:
                watchdog_thread.join(timeout=0.1)

    def _stop_all_arms(self, *, emergency: bool, reason: str) -> None:
        with self._lock:
            arms = list(self._arms.values())
            self._last_event = reason
            if reason == "ps_abort":
                self._aborted = True
        for arm in arms:
            self._halt_arm(arm, emergency=emergency)

    def _halt_arm(self, arm: _ArmTeleopState, *, emergency: bool) -> None:
        session = arm.session
        cmd_id = arm.command_id
        arm.last_twist = (0.0,) * 6
        if session is None or cmd_id is None:
            return
        owner = self._owner_key(arm.side)
        try:
            # Always push an explicit zero velocity first when smoothly stopping.
            if not emergency:
                try:
                    session.send_cartesian_vel(owner, cmd_id, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
                except Exception:
                    pass
                session.stop_cartesian_vel(owner, cmd_id)
            else:
                session.stop_motion(owner=owner, command_id=cmd_id)
        except Exception as exc:
            with self._lock:
                self._last_error = str(exc)[:240]
        finally:
            arm.command_id = None

    def _is_arm_stream_active(self, arm: _ArmTeleopState) -> bool:
        if arm.session is None or arm.command_id is None:
            return False
        try:
            motion = arm.session.motion(arm.command_id)
        except Exception:
            arm.command_id = None
            return False
        if motion.get("status") in TERMINAL_STATUSES:
            arm.command_id = None
            return False
        return True

    def _drive_arm(
        self,
        arm: _ArmTeleopState,
        twist: tuple[float, float, float, float, float, float],
    ) -> None:
        if arm.session is None:
            return
        owner = self._owner_key(arm.side)
        if not self._is_arm_stream_active(arm):
            cmd_id = arm.session.start_cartesian_vel(
                owner,
                max_lin_m_s=self._config["boost_linear_m_s"],
                max_ang_rad_s=self._config["boost_angular_rad_s"],
                watchdog_ms=WATCHDOG_MS,
            )
            arm.command_id = cmd_id
        clamped = arm.session.send_cartesian_vel(owner, arm.command_id, *twist)
        arm.last_twist = clamped

    def _trigger_gripper_async(self, arm: _ArmTeleopState, action: str) -> None:
        if arm.gripper_busy:
            return
        arm.gripper_busy = True
        arm.last_gripper_action = action

        def _worker() -> None:
            try:
                if self._gripper_executor is not None:
                    self._gripper_executor(arm.side, arm.address, action)
                else:
                    self._run_gripper_command(arm, action)
                with self._lock:
                    arm.gripper_closed = action == "close"
                    arm.last_gripper_error = None
            except Exception as exc:
                with self._lock:
                    arm.last_gripper_error = str(exc)[:240]
            finally:
                with self._lock:
                    arm.gripper_busy = False

        threading.Thread(
            target=_worker,
            name=f"fr3-gamepad-gripper-{arm.side}",
            daemon=True,
        ).start()

    def _run_gripper_command(self, arm: _ArmTeleopState, action: str) -> None:
        if self._gripper_manager is None:
            raise RuntimeError("Gripper manager is not configured")
        owner = self._owner_key(arm.side)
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
        # Single-arm mode: either L1 or R1 engages deadman.
        return bool(packet["deadman_left"] or packet["deadman_right"])

    def on_raw_message(self, raw_data: str) -> None:
        """Entry point for ROS2 `std_msgs/msg/String` callbacks."""
        try:
            payload = json.loads(raw_data)
        except Exception as exc:
            with self._lock:
                self._packets_rejected += 1
                self._last_error = f"Invalid gamepad JSON: {type(exc).__name__}"
            self._stop_all_arms(emergency=False, reason="invalid_json")
            return
        self.on_packet(payload)

    def on_packet(self, payload: dict[str, Any], *, now_mono: float | None = None) -> None:
        """Validate and process one `motus.gamepad/1` packet."""
        now = self._clock() if now_mono is None else now_mono
        try:
            packet = validate_gamepad_packet(payload)
        except ValueError as exc:
            with self._lock:
                self._packets_rejected += 1
                self._last_error = str(exc)
            self._stop_all_arms(emergency=False, reason="invalid_packet")
            return

        with self._lock:
            if not self._running or self._closed:
                return
            self._packets_received += 1
            self._last_packet = packet
            self._last_packet_mono = now

            prev = self._prev_buttons
            curr = packet["buttons"]
            self._prev_buttons = dict(curr)

            # PS button triggers immediate safe stop and latches abort until re-armed.
            if curr["ps"]:
                self._aborted = True
                self._boost_toggled = False
                self._last_event = "ps_abort"
                arms = list(self._arms.values())
                for arm in arms:
                    self._halt_arm(arm, emergency=True)
                return

            if self._aborted:
                return

            if not packet["connected"] or not packet["active"]:
                self._last_event = "inactive_or_disconnected"
                for arm in self._arms.values():
                    self._halt_arm(arm, emergency=False)
                return

            # Rising edge of triangle toggles boost mode.
            if curr["triangle"] and not prev.get("triangle", False):
                self._boost_toggled = not self._boost_toggled

            boost_active = bool(packet["boost"] or self._boost_toggled)
            twist = compute_twist(
                packet["axes"],
                boost_active=boost_active,
                linear_speed=self._config["linear_speed_m_s"],
                angular_speed=self._config["angular_speed_rad_s"],
                boost_linear=self._config["boost_linear_m_s"],
                boost_angular=self._config["boost_angular_rad_s"],
            )

            cross_rise = curr["cross"] and not prev.get("cross", False)
            circle_rise = curr["circle"] and not prev.get("circle", False)
            square_rise = curr["square"] and not prev.get("square", False)

            for arm in self._arms.values():
                if self._arm_deadman_pressed(arm.side, packet):
                    try:
                        self._drive_arm(arm, twist)
                        self._last_error = None
                    except Exception as exc:
                        self._last_error = str(exc)[:240]
                        self._halt_arm(arm, emergency=False)
                        continue
                    if circle_rise:
                        self._trigger_gripper_async(arm, "open")
                    elif square_rise:
                        self._trigger_gripper_async(arm, "close")
                    elif cross_rise:
                        next_action = "open" if arm.gripper_closed else "close"
                        self._trigger_gripper_async(arm, next_action)
                else:
                    self._halt_arm(arm, emergency=False)

    def check_watchdog(self, *, now_mono: float | None = None) -> bool:
        """Enforce 150 ms freshness on local monotonic clock; returns True if tripped."""
        now = self._clock() if now_mono is None else now_mono
        with self._lock:
            if not self._running or self._closed:
                return False
            if self._last_packet_mono is None:
                return False
            age_s = now - self._last_packet_mono
            if age_s <= WATCHDOG_S:
                return False
            had_active = any(arm.command_id is not None for arm in self._arms.values())
            if not had_active:
                return False
            self._watchdog_trips += 1
            self._last_event = "watchdog_timeout"
            for arm in self._arms.values():
                self._halt_arm(arm, emergency=False)
            return True

    def _watchdog_loop(self) -> None:
        while not self._watchdog_stop.wait(FEED_PERIOD_S):
            try:
                self.check_watchdog()
            except Exception as exc:
                log.warning("gamepad_teleop watchdog error: %s", exc)

    def _info(self) -> dict[str, Any]:
        with self._lock:
            now = self._clock()
            age_ms = (
                None
                if self._last_packet_mono is None
                else round(max(0.0, (now - self._last_packet_mono) * 1000.0), 1)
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
                    "format": GAMEPAD_FORMAT,
                    **({"topic": self._input_topic} if self._input_topic else {}),
                }
            ]
            arms_info = {
                side: {
                    "robot_ip": arm.address,
                    "active": arm.command_id is not None,
                    "command_id": arm.command_id,
                    "last_twist": list(arm.last_twist),
                    "gripper_closed": arm.gripper_closed,
                    "gripper_busy": arm.gripper_busy,
                    "last_gripper_action": arm.last_gripper_action,
                    "last_gripper_error": arm.last_gripper_error,
                }
                for side, arm in self._arms.items()
            }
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
                "connected": bool((self._last_packet or {}).get("connected", False)) and fresh,
                "active": bool((self._last_packet or {}).get("active", False)) and fresh,
                "last_event": self._last_event,
                "error": self._last_error,
                "stats": {
                    "packets_received": self._packets_received,
                    "packets_rejected": self._packets_rejected,
                    "watchdog_trips": self._watchdog_trips,
                },
            }
