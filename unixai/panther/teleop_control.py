"""PICO 4 Ultra dual-arm teleoperation card (teleop_control) for UniX AI Panther.

Consumes standard ``motus.teleop.command/1`` input from ``/teleop/command`` on
Agent Core's isolated local DDS domain (domain 42, FastRTPS) via a spawned
bridge subprocess (matching ``base_servo.py`` and ``core_bridge.py``), solves
8-DOF per-arm DLS IK against ``resource/panther.urdf``, and streams rate-limited
joint targets to ``/dual_arm_forward_position_controller/commands`` on Panther's
robot ROS domain (domain 0, CycloneDDS) while optionally mapping left/right
controller triggers to Panther's OmniPicker grippers.
"""

from __future__ import annotations

import copy
import html
import json
import math
import multiprocessing as mp
import os
import queue
import secrets
import threading
import time
from http.client import HTTPConnection, HTTPException
from pathlib import Path

import numpy as np

from common.teleop_contract import (
    COMMAND_FORMAT,
    COMMAND_TOPIC,
    FEEDBACK_FORMAT,
    FEEDBACK_SCHEMA,
    MAX_INPUT_AGE_NS,
    STATE_TOPIC,
    binding_from_topic,
    canonical_instance,
    validate_input,
)
from teleop_kinematics import DEFAULT_URDF_PATH, PantherArmKinematics, RelativeMapping


DEFAULT_DDS_PROFILE = "/opt/phanthy-motus/dds-local.xml"
DEFAULT_CORE_DOMAIN_ID = 42
PICO_MCP_PORT = 15742
BUTTON_HOLD_NS = 1_000_000_000
BUTTON_GAP_NS = 300_000_000
GRIP_ENGAGE_THRESHOLD = 0.5
GRIPPER_DEADBAND = 0.03
GRIPPER_MIN_INTERVAL_S = 0.1
FEEDBACK_INTERVAL_S = 0.05  # 20 Hz state feedback for Canvas & PICO HUD


def host_clock_id() -> str:
    boot_id = Path("/proc/sys/kernel/random/boot_id")
    if boot_id.exists():
        return boot_id.read_text(encoding="utf-8").strip()
    return "unknown-boot"


def _read_pico_source() -> tuple[str, str] | None:
    """Read the paired headset identity from the same-host PICO Driver."""
    request = {
        "jsonrpc": "2.0",
        "id": 1,
        "method": "tools/call",
        "params": {"name": "teleop_device", "arguments": {"action": "info"}},
    }
    connection = HTTPConnection("127.0.0.1", PICO_MCP_PORT, timeout=1.0)
    try:
        connection.request("POST", "/mcp", json.dumps(request), {"Content-Type": "application/json"})
        response = connection.getresponse()
        if response.status != 200:
            raise ValueError("unexpected HTTP status")
        reply = json.loads(response.read(65_536))
        result = reply["result"]
        if not isinstance(result, dict) or result.get("isError"):
            raise ValueError("invalid teleop_device result")
        status = json.loads(result["content"][0]["text"])
        if not isinstance(status, dict):
            raise ValueError("invalid teleop_device status")
        if status.get("state") != "running":
            return None
        capture = status["capture"]
        if capture["connected"] is not True:
            return None
        device_id = capture["capture_id"]
        if not isinstance(device_id, str) or not 0 < len(device_id) <= 256:
            raise ValueError("invalid capture_id")
        return canonical_instance(status["instance_id"]), device_id
    except (HTTPException, OSError, ValueError, KeyError, IndexError, TypeError) as exc:
        raise RuntimeError("pico_device_info_unavailable") from exc
    finally:
        connection.close()


def _put_latest(q, item) -> None:
    try:
        q.put_nowait(item)
        return
    except queue.Full:
        pass
    try:
        q.get_nowait()
    except queue.Empty:
        pass
    try:
        q.put_nowait(item)
    except queue.Full:
        pass


def _teleop_bus_worker(
    command_topic: str,
    state_topic: str,
    domain: int,
    profile: str,
    inbox,
    outbox,
    ready,
    closing,
) -> None:
    """Spawned Domain-42 ROS 2 worker bridging /teleop/command and /teleop/state."""
    from common import logsafe

    logsafe.install(check_fd=False)
    os.environ["ROS_DOMAIN_ID"] = str(domain)
    os.environ["RMW_IMPLEMENTATION"] = "rmw_fastrtps_cpp"
    os.environ["FASTRTPS_DEFAULT_PROFILES_FILE"] = profile

    import rclpy
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
    from std_msgs.msg import String

    rclpy.init(domain_id=domain)
    node = Node("panther_teleop_control_bus", enable_rosout=False, start_parameter_services=False)
    qos = QoSProfile(
        depth=16,
        reliability=ReliabilityPolicy.RELIABLE,
        history=HistoryPolicy.KEEP_LAST,
        durability=DurabilityPolicy.VOLATILE,
    )
    pub = node.create_publisher(String, state_topic, qos)

    def _on_command(msg: String) -> None:
        raw = msg.data
        if not isinstance(raw, str) or len(raw.encode("utf-8")) > 65_536:
            return
        try:
            parsed = json.loads(raw)
        except (ValueError, TypeError):
            return
        if isinstance(parsed, dict):
            _put_latest(inbox, parsed)

    node.create_subscription(String, command_topic, _on_command, qos)
    ready.set()
    try:
        while not closing.is_set():
            rclpy.spin_once(node, timeout_sec=0.01)
            latest_out = None
            while True:
                try:
                    latest_out = outbox.get_nowait()
                except queue.Empty:
                    break
            if latest_out is not None:
                out_msg = String()
                out_msg.data = latest_out
                pub.publish(out_msg)
    finally:
        node.destroy_node()
        rclpy.shutdown()


class TeleopControlPlugin:
    """Panther dual-arm PICO teleoperation actuator card."""

    PREFIX = "teleop_control"
    CAPABILITIES = ("dual_arm", "gripper")

    def __init__(
        self,
        device,
        config: dict | None = None,
        *,
        urdf_path: Path | str = DEFAULT_URDF_PATH,
        clock=time.monotonic_ns,
        clock_id: str | None = None,
        use_bus: bool = True,
    ):
        self.device = device
        self._cfg = dict(config or {})
        self._clock = clock
        self._clock_id = clock_id if clock_id is not None else host_clock_id()
        self._use_bus = bool(use_bus)
        self._urdf_path = Path(urdf_path)
        self._kinematics: PantherArmKinematics | None = None

        self._mode = str(self._cfg.get("mode", "shadow"))
        self._position_scale = float(self._cfg.get("position_scale", 0.7))
        self._enable_gripper = bool(self._cfg.get("enable_gripper", True))
        raw_rate_hz = self._cfg.get("rate_hz", 50.0)
        if type(raw_rate_hz) not in (int, float) or not math.isfinite(raw_rate_hz) or float(raw_rate_hz) <= 0.0:
            raise ValueError("rate_hz must be a finite positive number")
        raw_max_speed = self._cfg.get("max_joint_speed_deg_s", 45.0)
        if type(raw_max_speed) not in (int, float) or not math.isfinite(raw_max_speed) or float(raw_max_speed) <= 0.0:
            raise ValueError("max_joint_speed_deg_s must be a finite positive number")
        self._rate_hz = float(raw_rate_hz)
        self._max_joint_speed_rad_s = math.radians(float(raw_max_speed))
        self._validate_settings(self._mode, self._position_scale, self._enable_gripper)

        self.mapping = RelativeMapping(scale=self._position_scale)
        self.instance_id = self.PREFIX
        self.server_epoch = secrets.token_hex(8)
        self._lock = threading.RLock()
        self._lifecycle_lock = threading.RLock()

        # Domain-42 bridge subprocess handles
        self._ctx = mp.get_context("spawn")
        self._process = None
        self._inbox = None
        self._outbox = None
        self._closing = None

        # Runtime state
        self._thread: threading.Thread | None = None
        self._stop_event = threading.Event()
        self._stop_event.set()
        self._binding: dict | None = None
        self._state = "idle"
        self._reason: str | None = None
        self._operator_session_id: str | None = None
        self._latest: dict | None = None
        self._input_epochs: tuple[int, int] | None = None
        self._mapping_epochs: tuple[int, int] | None = None
        self._input_sequence = -1
        self._feedback_sequence = 0
        self._applied_sequence = 0
        self._rejected_count = 0
        self._last_error: str | None = None
        self._needs_calibration = True
        self._release_seen = False
        self._buttons: dict[str, tuple[int, int, bool]] = {}
        self._cmd_q: dict[str, np.ndarray] | None = None
        self._nominal_q: dict[str, np.ndarray] | None = None
        self._last_step_ns: int | None = None
        self._last_feedback_ns = 0
        self._last_gripper_cmd: dict[str, tuple[float, float]] = {}
        self._authority_reserved = False
        self._last_ik_err_m = {"left": 0.0, "right": 0.0}

    @staticmethod
    def _validate_settings(mode: str, position_scale: float, enable_gripper: bool) -> None:
        if mode not in ("live", "shadow"):
            raise ValueError("mode must be 'live' or 'shadow'")
        if (
            type(position_scale) not in (int, float)
            or not math.isfinite(position_scale)
            or not 0.1 <= float(position_scale) <= 1.0
        ):
            raise ValueError("position_scale must be in [0.1, 1.0]")
        if type(enable_gripper) is not bool:
            raise ValueError("enable_gripper must be a boolean")

    @property
    def live(self) -> bool:
        return self._mode == "live"

    def _build_kinematics(self) -> PantherArmKinematics:
        live_limits = getattr(self.device, "_joint_limits", None) or None
        return PantherArmKinematics(
            self._urdf_path,
            live_limits=live_limits,
            require_live_limits=True,
        )

    def _get_kinematics(self) -> PantherArmKinematics:
        if self._kinematics is None:
            self._kinematics = self._build_kinematics()
        return self._kinematics

    def get_tool(self) -> dict:
        config_props = {
            "mode": {
                "type": "string",
                "title": "运行模式",
                "enum": ["live", "shadow"],
                "default": self._mode,
                "description": "live 下发真机控制；shadow 仅解算 IK 与回显状态不下发",
                "scope": "instance",
            },
            "position_scale": {
                "type": "number",
                "title": "位移缩放比例",
                "minimum": 0.1,
                "maximum": 1.0,
                "default": self._position_scale,
                "description": "手柄相对位移到机械臂末端的缩放系数 [0.1, 1.0]",
                "scope": "instance",
            },
            "enable_gripper": {
                "type": "boolean",
                "title": "联动夹爪",
                "default": self._enable_gripper,
                "description": "启用左右手柄扳机 (trigger) 控制 Panther 左右夹爪",
                "scope": "instance",
            },
        }
        return {
            "name": self.PREFIX,
            "type": "actuator",
            "multiInstance": False,
            "description": (
                "Panther PICO 双臂遥操：在画布连接 teleop_device → teleop_control。"
                "先连接已配对的 PICO 头显，再启动项目。双臂自然下垂，松开双握把长按 X+A 一秒标定基准；"
                "松键后按住双 Grip 握把接通双臂实时跟随，扳机控制左右夹爪；"
                "松开任一 Grip 立即暂停保持；长按 Y+B 一秒清除基准并交还控制权。"
            ),
            "configSchema": {
                "type": "object",
                "additionalProperties": False,
                "properties": config_props,
            },
            "inputSchema": {
                "type": "object",
                "required": ["action"],
                "properties": {
                    "action": {
                        "type": "string",
                        "enum": ["info", "config", "start", "stop"],
                    },
                    "input_topic": {"type": "string"},
                    "instance_id": {"type": "string"},
                    "mode": {"type": "string", "enum": ["live", "shadow"]},
                    "position_scale": {"type": "number", "minimum": 0.1, "maximum": 1.0},
                    "enable_gripper": {"type": "boolean"},
                },
                "x-resource": ["arm_l", "arm_r", "hand_l", "hand_r"],
                "x-action-params": {
                    "info": {"params": []},
                    "config": {"params": ["mode", "position_scale", "enable_gripper"]},
                    "start": {"params": ["input_topic"]},
                    "stop": {"params": []},
                },
            },
            "topic_in": [
                {
                    "port_id": "command",
                    "format": COMMAND_FORMAT,
                    "topic": COMMAND_TOPIC,
                }
            ],
            "topic_out": [
                {
                    "port_id": "state",
                    "format": FEEDBACK_FORMAT,
                    "topic": STATE_TOPIC,
                }
            ],
        }

    def start(self) -> None:
        """Bundle lifecycle hook (card starts only on explicit MCP start action)."""
        return None

    def stop(self) -> dict:
        """Stop teleop loop, close Domain-42 bridge, and release device arm lock."""
        with self._lifecycle_lock:
            self._stop_event.set()
            thread = self._thread
            if thread is not None:
                if thread is not threading.current_thread():
                    thread.join(timeout=2.0)
                if thread.is_alive():
                    return {
                        "state": "error",
                        "code": "teleop_stop_timeout",
                        "error": "teleop_control is still stopping; retry stop before restarting",
                        "authority_released": False,
                    }
            self._thread = None
            self._stop_bus()
            with self._lock:
                self._binding = None
                self._latest = None
                self._input_epochs = None
                self._mapping_epochs = None
                self._input_sequence = -1
                self._operator_session_id = None
                self._needs_calibration = True
                self.mapping.anchor = None
                self._buttons.clear()
                self._cmd_q = None
                self._nominal_q = None
                self._last_step_ns = None
                self._state = "idle"
                self._reason = None
            if hasattr(self.device, "teleop_release"):
                self.device.teleop_release()
            self._authority_reserved = False
            return {"state": "idle", "authority_released": True}

    def dispatch(self, action: str, args: dict | None = None) -> dict:
        args = args or {}
        try:
            if action == "info":
                return self.info()
            if action == "config":
                return self._configure(args)
            if action == "start":
                return self._start_session(args)
            if action == "stop":
                return self.stop()
            return {"state": "error", "code": "unsupported_action", "error": f"unsupported action: {action}"}
        except (ValueError, RuntimeError, OSError) as exc:
            return {"state": "error", "code": str(exc), "error": str(exc)}

    def _configure(self, args: dict) -> dict:
        with self._lifecycle_lock:
            with self._lock:
                mode = args.get("mode", self._mode)
                scale = float(args.get("position_scale", self._position_scale))
                gripper = args.get("enable_gripper", self._enable_gripper)
                self._validate_settings(mode, scale, gripper)
                if mode != self._mode and self._state != "idle":
                    raise RuntimeError(
                        "cannot switch teleop mode while session is running; stop teleop_control first"
                    )
                if gripper != self._enable_gripper:
                    if self._authority_reserved:
                        self.device.teleop_set_gripper_enabled(mode == "live" and gripper)
                    self._last_gripper_cmd.clear()
                self._mode = mode
                self._position_scale = scale
                self._enable_gripper = gripper
                self.mapping.scale = scale
        return self.info()

    def _start_session(self, args: dict) -> dict:
        with self._lifecycle_lock:
            with self._lock:
                if self._state != "idle" or self._thread is not None:
                    return {
                        "state": "error",
                        "code": "teleop_already_started",
                        "error": "teleop_control already has a session; stop it before restarting",
                    }
            input_topic = args.get("input_topic")
            if not input_topic:
                return {
                    **self.info(),
                    "state": "error",
                    "reason": "input_topic_required",
                    "error": "没有有效输入 topic，请连接 teleop_device → teleop_control",
                }
            binding_from_topic(input_topic)
            source = _read_pico_source()
            if source is None:
                return {
                    "state": "error",
                    "code": "pico_headset_not_connected",
                    "error": "请先在已配对的 PICO 头显上打开 App 并连接，再启动项目",
                }
            if args.get("instance_id"):
                self.instance_id = str(args["instance_id"])

            # Verify hardware readiness (including live /robot_description limits), then build IK
            if hasattr(self.device, "teleop_prepare"):
                self.device.teleop_prepare(live=self.live, enable_gripper=self._enable_gripper)
                self._authority_reserved = True
            try:
                self._kinematics = self._build_kinematics()
            except Exception:
                if hasattr(self.device, "teleop_release"):
                    self.device.teleop_release()
                self._authority_reserved = False
                raise

            with self._lock:
                self._binding = {
                    "command_topic": COMMAND_TOPIC,
                    "feedback_topic": STATE_TOPIC,
                    "source_instance_id": source[0],
                    "source_device_id": source[1],
                }
                self._latest = None
                self._input_epochs = None
                self._mapping_epochs = None
                self._input_sequence = -1
                self._operator_session_id = None
                self._needs_calibration = True
                self.mapping.anchor = None
                self._buttons.clear()
                self._cmd_q = None
                self._nominal_q = None
                self._last_step_ns = None
                self._last_gripper_cmd.clear()
                self._state = "ready"
                self._reason = "waiting_baseline_confirmation"
                self._stop_event.clear()

            if self._use_bus:
                try:
                    self._start_bus()
                    thread = threading.Thread(
                        target=self._run_loop,
                        name="panther_teleop_control",
                        daemon=True,
                    )
                    thread.start()
                    self._thread = thread
                except Exception:
                    self.stop()
                    raise
            return self.info()

    def _start_bus(self) -> None:
        self._stop_bus()
        profile = os.environ.get("FASTRTPS_DEFAULT_PROFILES_FILE", DEFAULT_DDS_PROFILE)
        if not os.path.isfile(profile):
            raise RuntimeError(f"required Agent Core DDS profile is missing: {profile}")
        domain = int(os.environ.get("AGENT_CORE_ROS_DOMAIN_ID", str(DEFAULT_CORE_DOMAIN_ID)))
        self._inbox = self._ctx.Queue(maxsize=1)
        self._outbox = self._ctx.Queue(maxsize=1)
        self._closing = self._ctx.Event()
        ready = self._ctx.Event()
        self._process = self._ctx.Process(
            target=_teleop_bus_worker,
            args=(
                COMMAND_TOPIC,
                STATE_TOPIC,
                domain,
                profile,
                self._inbox,
                self._outbox,
                ready,
                self._closing,
            ),
            name="panther_teleop_bus",
            daemon=True,
        )
        self._process.start()
        if not ready.wait(timeout=5.0):
            self._stop_bus()
            raise RuntimeError("panther teleop Domain-42 bus failed to start")

    def _stop_bus(self) -> None:
        if self._closing is not None:
            self._closing.set()
        if self._process is not None:
            self._process.join(timeout=2.0)
            if self._process.is_alive():
                self._process.terminate()
                self._process.join(timeout=1.0)
        self._process = None
        self._inbox = None
        self._outbox = None
        self._closing = None

    def _run_loop(self) -> None:
        period = 1.0 / max(1.0, self._rate_hz)
        while not self._stop_event.is_set():
            tick_start = time.monotonic()
            if self._inbox is not None:
                latest_msg = None
                while True:
                    try:
                        latest_msg = self._inbox.get_nowait()
                    except queue.Empty:
                        break
                if latest_msg is not None:
                    self.receive(latest_msg)
            self.step()
            now_ns = self._clock()
            if self._outbox is not None and (now_ns - self._last_feedback_ns) >= int(FEEDBACK_INTERVAL_S * 1e9):
                self._last_feedback_ns = now_ns
                fb = self.feedback()
                _put_latest(self._outbox, json.dumps(fb, ensure_ascii=False, allow_nan=False))
            elapsed = time.monotonic() - tick_start
            remaining = period - elapsed
            if remaining > 0.0:
                self._stop_event.wait(timeout=remaining)

    def receive(self, value: dict) -> bool:
        """Validate and admit one incoming motus.teleop.command/1 frame."""
        with self._lock:
            if self._binding is None or self._stop_event.is_set():
                return False
            try:
                frame = validate_input(
                    value,
                    clock_id=self._clock_id,
                    now_ns=self._clock(),
                    instance_id=self._binding["source_instance_id"],
                    max_age_ns=MAX_INPUT_AGE_NS,
                )
                if frame["device_id"] != self._binding["source_device_id"]:
                    raise ValueError("input_binding_mismatch")
            except ValueError as exc:
                self._rejected_count += 1
                self._last_error = str(exc)
                return False

            epochs = frame["connection_epoch"], frame["space_epoch"]
            if self._input_epochs is not None and epochs < self._input_epochs:
                self._rejected_count += 1
                self._last_error = "stale_input_epoch"
                return False
            if epochs == self._input_epochs and frame["sequence"] <= self._input_sequence:
                self._rejected_count += 1
                self._last_error = "non_monotonic_sequence"
                return False

            if epochs != self._input_epochs:
                self._buttons.clear()
            if self._mapping_epochs is not None and epochs != self._mapping_epochs:
                self._mapping_epochs = None
                self._needs_calibration = True
                self.mapping.anchor = None
                self._operator_session_id = None
                self._state = "hold"
                self._reason = "space_changed_recalibrate"

            self._input_epochs = epochs
            self._input_sequence = frame["sequence"]
            self._latest = frame
            self._last_error = None
            return True

    @staticmethod
    def _combo_pressed(frame: dict, left_btn: str, right_btn: str) -> bool:
        def _is_pressed(side: str, name: str) -> bool:
            btn = frame[side].get("controls", {}).get("buttons", {}).get(name, {})
            return btn.get("available") is True and btn.get("pressed") is True

        return _is_pressed("left", left_btn) and _is_pressed("right", right_btn)

    def _button_hold_event(self, frame: dict, name: str, pressed: bool) -> bool:
        if not pressed:
            self._buttons.pop(name, None)
            return False
        stamp = int(frame["received_monotonic_ns"])
        start, last, fired = self._buttons.get(name, (stamp, stamp, False))
        if stamp - last > BUTTON_GAP_NS:
            start = stamp
        fired_now = (not fired) and (stamp - start >= BUTTON_HOLD_NS)
        self._buttons[name] = (start, stamp, fired or fired_now)
        return fired_now

    def _read_arm_joints(self) -> tuple[np.ndarray, np.ndarray] | None:
        q16 = self.device.arm_joint_positions()
        if q16 is None or len(q16) != 16:
            return None
        return np.asarray(q16[:8], dtype=np.float64), np.asarray(q16[8:16], dtype=np.float64)

    def _calibrate(self, frame: dict) -> None:
        if not (
            frame["head_reference"]["tracked"]
            and frame["left"]["tracked"]
            and frame["right"]["tracked"]
        ):
            self._state = "hold"
            self._reason = "tracking_lost"
            return
        joints = self._read_arm_joints()
        if joints is None:
            self._state = "hold"
            self._reason = "joint_state_unavailable"
            return
        if not self._authority_reserved and hasattr(self.device, "teleop_prepare"):
            try:
                self.device.teleop_prepare(live=self.live, enable_gripper=self._enable_gripper)
                self._authority_reserved = True
            except (ValueError, RuntimeError, OSError) as exc:
                self._state = "hold"
                self._reason = "device_unavailable"
                self._last_error = str(exc)
                return
        kin = self._get_kinematics()
        left_q, right_q = joints
        left_pose = kin.ee_pose_7("left", left_q)
        right_pose = kin.ee_pose_7("right", right_q)
        self.mapping.calibrate(frame, (left_pose, right_pose))
        self._mapping_epochs = frame["connection_epoch"], frame["space_epoch"]
        self._needs_calibration = False
        self._operator_session_id = secrets.token_hex(16)
        self._cmd_q = {"left": left_q.copy(), "right": right_q.copy()}
        self._nominal_q = {"left": left_q.copy(), "right": right_q.copy()}
        self._last_step_ns = self._clock()
        self._release_seen = not (
            frame["left"]["grip"] >= GRIP_ENGAGE_THRESHOLD
            and frame["right"]["grip"] >= GRIP_ENGAGE_THRESHOLD
        )
        self._state = "ready"
        self._reason = "release_buttons_then_regrip"

    def _reset_session(self) -> None:
        self._operator_session_id = None
        self._mapping_epochs = None
        self._needs_calibration = True
        self.mapping.anchor = None
        self._cmd_q = None
        self._nominal_q = None
        self._last_step_ns = None
        self._last_gripper_cmd.clear()
        self._state = "ready"
        self._reason = "waiting_baseline_confirmation"
        if self._authority_reserved and hasattr(self.device, "teleop_release"):
            self.device.teleop_release()
        self._authority_reserved = False

    def _maybe_update_grippers(self, frame: dict) -> None:
        if not self._enable_gripper or not self.live:
            return
        now = time.monotonic()
        for side in ("left", "right"):
            target = float(min(1.0, max(0.0, frame[side]["trigger"])))
            prev = self._last_gripper_cmd.get(side)
            if prev is not None:
                prev_pos, prev_t = prev
                if abs(target - prev_pos) < GRIPPER_DEADBAND or (now - prev_t) < GRIPPER_MIN_INTERVAL_S:
                    continue
            self.device.teleop_publish_gripper(side, target)
            self._last_gripper_cmd[side] = (target, now)

    def step(self) -> None:
        """Advance teleop state machine and emit one rate-limited IK command when active."""
        with self._lock:
            if self._stop_event.is_set() or self._binding is None:
                return
            frame = self._latest
            now_ns = self._clock()
            if frame is None:
                return
            age_ns = now_ns - int(frame["received_monotonic_ns"])
            if age_ns < 0 or age_ns > MAX_INPUT_AGE_NS:
                if self._state == "active":
                    self._state = "hold"
                    self._reason = "input_stale"
                self._last_step_ns = None
                return

            both_grips = (
                frame["left"]["grip"] >= GRIP_ENGAGE_THRESHOLD
                and frame["right"]["grip"] >= GRIP_ENGAGE_THRESHOLD
            )
            any_grip = (
                frame["left"]["grip"] >= GRIP_ENGAGE_THRESHOLD
                or frame["right"]["grip"] >= GRIP_ENGAGE_THRESHOLD
            )

            xa_pressed = (not any_grip) and self._combo_pressed(frame, "x", "a")
            yb_pressed = (not any_grip) and self._combo_pressed(frame, "y", "b")

            if self._button_hold_event(frame, "reset", yb_pressed):
                self._reset_session()
                return
            if self._button_hold_event(frame, "confirm", xa_pressed):
                self._calibrate(frame)
                return

            if self._needs_calibration or self.mapping.anchor is None:
                return

            if not (frame["left"]["tracked"] and frame["right"]["tracked"]):
                self._state = "hold"
                self._reason = "tracking_lost"
                self._last_step_ns = None
                return

            if not both_grips:
                self._release_seen = True
                if self._state == "active":
                    self._state = "hold"
                    self._reason = "operator_pause"
                self._last_step_ns = None
                return

            if not self._release_seen:
                # Require operator to release grips at least once after calibration
                return

            # Active tracking: solve IK for both arms and enforce per-step speed cap
            kin = self._get_kinematics()
            if self._cmd_q is None:
                joints = self._read_arm_joints()
                if joints is None:
                    self._state = "hold"
                    self._reason = "joint_state_unavailable"
                    return
                self._cmd_q = {"left": joints[0].copy(), "right": joints[1].copy()}
                self._nominal_q = {"left": joints[0].copy(), "right": joints[1].copy()}

            left_target, right_target = self.mapping.targets(frame)
            dt_s = (
                max(0.005, min(0.1, (now_ns - self._last_step_ns) / 1e9))
                if self._last_step_ns is not None
                else (1.0 / max(1.0, self._rate_hz))
            )
            max_step = self._max_joint_speed_rad_s * dt_s

            next_q: dict[str, np.ndarray] = {}
            for side, target in (("left", left_target), ("right", right_target)):
                q_prev = self._cmd_q[side]
                q_sol, pos_err, _ = kin.solve_ik(
                    side,
                    q_prev,
                    target,
                    q_nominal=self._nominal_q[side] if self._nominal_q else q_prev,
                )
                delta = np.clip(q_sol - q_prev, -max_step, max_step)
                next_q[side] = kin.clamp(side, q_prev + delta)
                self._last_ik_err_m[side] = round(pos_err, 4)

            self._cmd_q = next_q
            self._last_step_ns = now_ns
            self._state = "active"
            self._reason = None
            self._applied_sequence += 1

            if self.live:
                q16 = [*next_q["left"].tolist(), *next_q["right"].tolist()]
                self.device.teleop_publish_arms(q16)
            self._maybe_update_grippers(frame)

    def input_status(self) -> dict:
        with self._lock:
            age_ms = (
                None
                if self._latest is None
                else max(0.0, (self._clock() - int(self._latest["received_monotonic_ns"])) / 1e6)
            )
            if self._binding is None:
                state, hint = "waiting_binding", "请连接 teleop_device → teleop_control 并启动项目"
            elif self._stop_event.is_set():
                state, hint = "stopped", "请从 Canvas 启动项目"
            elif age_ms is None:
                state, hint = "waiting_input", "已绑定，等待 teleop_device 新输入"
            elif age_ms > (MAX_INPUT_AGE_NS / 1e6):
                state, hint = "input_stale", "输入超时 (>300 ms)，已自动暂停"
            else:
                state, hint = "fresh", ""
            return {
                "state": state,
                "hint": hint,
                "age_ms": round(age_ms, 2) if age_ms is not None else None,
                "rejected_count": self._rejected_count,
                "last_error": self._last_error,
            }

    def feedback(self) -> dict:
        with self._lock:
            self._feedback_sequence += 1
            in_status = self.input_status()
            output_active = bool(self.live and self._state == "active")
            instance_id = (
                self._binding["source_instance_id"]
                if self._binding is not None
                else "teleop_device"
            )
            status_text = (
                f"Panther 遥操：{self._state} | 输入：{in_status['state']} | "
                f"模式：{self._mode} | 下发帧：{self._applied_sequence} | "
                f"误差(m)：L={self._last_ik_err_m['left']:.3f} R={self._last_ik_err_m['right']:.3f} | "
                f"提示：{self._reason or in_status['hint'] or '正常跟随中'}"
            )
            return {
                "schema": FEEDBACK_SCHEMA,
                "text": html.escape(status_text),
                "instance_id": instance_id,
                "control_instance_id": self.instance_id,
                "server_epoch": self.server_epoch,
                "sequence": self._feedback_sequence,
                "emitted_monotonic_ns": self._clock(),
                "clock_id": self._clock_id,
                "source_sequence": self._input_sequence,
                "connection_epoch": self._input_epochs[0] if self._input_epochs else 0,
                "space_epoch": self._input_epochs[1] if self._input_epochs else 0,
                "operator_session_id": self._operator_session_id,
                "mapping_epoch": self.mapping.epoch,
                "state": self._state,
                "reason": self._reason,
                "capabilities": list(self.CAPABILITIES),
                "input_status": in_status,
                "execution": {
                    "state": self._state,
                    "reason": self._reason,
                    "output_active": output_active,
                    "armed": bool(self._binding and not self._stop_event.is_set()),
                    "started": bool(self._operator_session_id),
                    "mode": self._mode,
                    "applied_sequence": self._applied_sequence,
                    "ik_pos_error_m": dict(self._last_ik_err_m),
                },
                "receipts": [],
            }

    def info(self) -> dict:
        with self._lock:
            tool = self.get_tool()
            return {
                "state": self._state,
                "reason": self._reason,
                "mode": self._mode,
                "position_scale": self._position_scale,
                "enable_gripper": self._enable_gripper,
                "binding": copy.deepcopy(self._binding),
                "input_status": self.input_status(),
                "mapping_epoch": self.mapping.epoch,
                "operator_session_id": self._operator_session_id,
                "mapped": bool(self.mapping.anchor and not self._needs_calibration),
                "applied_sequence": self._applied_sequence,
                "ik_pos_error_m": dict(self._last_ik_err_m),
                "capabilities": list(self.CAPABILITIES),
                "feedback": self.feedback() if self._binding else None,
                "topic_in": tool["topic_in"],
                "topic_out": tool["topic_out"],
            }
