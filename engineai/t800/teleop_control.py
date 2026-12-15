"""EngineAI T800 PICO 4 Ultra dual-arm teleoperation card (``teleop_control``).

Consumes ``/teleop/command`` (``motus.teleop.command/1``) from the standard
``pico/4ultra`` ``teleop_device`` card on Agent Core domain 42, solves 2x5-DOF
damped least-squares IK against ``resource/serial_t800.urdf``, publishes
30 Hz AR skeleton/alignment feedback on ``/teleop/state``
(``motus.teleop.feedback/1``), and in ``live`` mode streams rate-limited 100 Hz
``JointOverrideCommand`` targets for ``J13..J22`` on robot domain 69.

Safety contract:
  * Ships with ``mode: "shadow"`` by default — zero motor commands until an
    operator explicitly selects ``mode: "live"``.
  * Live admission requires fresh joint feedback, ``lower_body_balance``
    motion state, no competing active motion in ``MotionInterruptGroup``, and
    no arm motor faults.
  * Locks onto the first admitted PICO ``instance_id``/``device_id`` for the
    duration of a session; rejects packets from other sources and frames older
    than 300 ms.
  * Standard PICO operator gestures:
      - ``X+A`` held 1.0 s (grips released): capture relative wrist anchor.
      - Both ``Grip`` >= 0.5: engage smooth following (0.4 s entry blend).
      - Release either ``Grip`` / tracking loss / >300 ms stall: hold immediately.
      - ``Y+B`` held 1.0 s (grips released): ramp ``weight`` to 0.0, publish
        explicit override release, and relinquish dual-arm authority.
"""

from __future__ import annotations

import copy
import json
import math
import multiprocessing
import queue
import os
import secrets
import threading
import time
from pathlib import Path
from typing import Callable, Sequence

import numpy as np

try:
    from common.teleop_contract import (
        COMMAND_FORMAT,
        COMMAND_TOPIC,
        FEEDBACK_FORMAT,
        FEEDBACK_SCHEMA,
        MAX_INPUT_AGE_NS,
        MAX_WIRE_BYTES,
        STATE_TOPIC,
        binding_from_topic,
        canonical_instance,
        validate_input,
    )
except ImportError:  # local checkout without /work on sys.path
    import sys as _sys

    _sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
    from common.teleop_contract import (
        COMMAND_FORMAT,
        COMMAND_TOPIC,
        FEEDBACK_FORMAT,
        FEEDBACK_SCHEMA,
        MAX_INPUT_AGE_NS,
        MAX_WIRE_BYTES,
        STATE_TOPIC,
        binding_from_topic,
        canonical_instance,
        validate_input,
    )

from control import action_schema
from teleop_execution import ARM_BOUNDS, ArmOutput, EnvelopeError, live_feedback_error, read_joints
from teleop_kinematics import (
    ARM_INDICES,
    DUAL_ARM_INDICES,
    TORSO_JOINT_INDEX,
    IKResult,
    RelativeMapping,
    T800ArmKinematics,
)

# Official T800 dual-arm gains (J13..J17 left arm, J18..J22 right arm),
# aligned with config.yaml motion_recorder playback_stiffness[1:11].
DEFAULT_ARM_STIFFNESS = (30.0, 30.0, 15.0, 30.0, 15.0, 40.0, 40.0, 20.0, 40.0, 20.0)
DEFAULT_ARM_DAMPING = (1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0)

HOLD_CONFIRM_NS = 1_000_000_000  # 1.0 s hold for X+A calibration and Y+B release
ALIGN_POS_TOL_M = 0.03
ALIGN_ROT_TOL_RAD = math.radians(15)


def _host_clock_id() -> str:
    boot_id = Path("/proc/sys/kernel/random/boot_id")
    if boot_id.is_file():
        text = boot_id.read_text(encoding="utf-8").strip()
        if text:
            return text
    return "local-host-clock"


def _unique_json_pairs(pairs):
    out = {}
    for key, value in pairs:
        if key in out:
            raise ValueError("duplicate_field")
        out[key] = value
    return out


def _positive_finite(value, name: str, *, lower: float = 0.0, upper: float = 1e6, inclusive_lower: bool = False) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"invalid_{name}")
    num = float(value)
    if not math.isfinite(num):
        raise ValueError(f"invalid_{name}")
    if inclusive_lower:
        if num < lower or num > upper:
            raise ValueError(f"invalid_{name}")
    else:
        if num <= lower or num > upper:
            raise ValueError(f"invalid_{name}")
    return num


def _validate_gain_vector(values, name: str, size: int = 10) -> list[float]:
    if not isinstance(values, (list, tuple)) or len(values) != size:
        raise ValueError(f"invalid_{name}")
    out = []
    for item in values:
        out.append(_positive_finite(item, name, lower=0.0, upper=1000.0, inclusive_lower=True))
    return out


def _button_pressed(frame: dict, side: str, button: str) -> bool:
    controls = frame.get(side, {}).get("controls")
    if not isinstance(controls, dict):
        return False
    buttons = controls.get("buttons")
    if not isinstance(buttons, dict):
        return False
    state = buttons.get(button)
    if not isinstance(state, dict):
        return False
    return state.get("available") is True and state.get("pressed") is True


def _combo_pressed(frame: dict, left_btn: str, right_btn: str) -> bool:
    return _button_pressed(frame, "left", left_btn) and _button_pressed(frame, "right", right_btn)


def _held_combo(frame):
    if any(frame[side]["grip"] >= .5 for side in ("left", "right")):
        return None
    confirm = _combo_pressed(frame, "x", "a")
    reset = _combo_pressed(frame, "y", "b")
    if confirm != reset:
        return "confirm" if confirm else "reset"
    return None


DEFAULT_FASTDDS_PROFILE = "/opt/phanthy-motus/dds-local.xml"


def _fastdds_bridge_worker(profile_path: str, domain_id: int, conn, feedback) -> None:
    """Isolated Domain-42 FastDDS bridge child process for PICO teleop interop.

    T800's main driver process uses CycloneDDS on eth1 (domain 69), whereas
    ``pico/4ultra`` uses FastDDS with the host loopback profile on domain 42.
    Running the domain-42 pub/sub in a spawned child lets both RMWs coexist
    cleanly without cross-contamination.
    """
    try:
        from common import logsafe
        logsafe.install(check_fd=False)
    except Exception:  # noqa: BLE001
        pass

    os.environ["RMW_IMPLEMENTATION"] = "rmw_fastrtps_cpp"
    os.environ["ROS_DOMAIN_ID"] = str(int(domain_id))
    os.environ["FASTRTPS_DEFAULT_PROFILES_FILE"] = profile_path
    os.environ.pop("CYCLONEDDS_URI", None)

    import rclpy
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
    from std_msgs.msg import String

    rclpy.init()
    node = Node("t800_teleop_fastdds_bridge")
    qos = QoSProfile(
        depth=16,
        reliability=ReliabilityPolicy.RELIABLE,
        history=HistoryPolicy.KEEP_LAST,
        durability=DurabilityPolicy.VOLATILE,
    )
    pub = node.create_publisher(String, STATE_TOPIC, qos)

    def on_cmd(msg):
        try:
            conn.send(("cmd", str(msg.data)))
        except (BrokenPipeError, EOFError, OSError):
            pass

    node.create_subscription(String, COMMAND_TOPIC, on_cmd, qos)
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.01)
            if conn.poll() and conn.recv() is None:
                return
            try:
                payload = feedback.get_nowait()
            except queue.Empty:
                continue
            msg = String()
            msg.data = payload
            pub.publish(msg)
    except (EOFError, BrokenPipeError, KeyboardInterrupt):
        pass
    finally:
        try:
            node.destroy_node()
        except Exception:  # noqa: BLE001
            pass
        try:
            if rclpy.ok():
                rclpy.shutdown()
        except Exception:  # noqa: BLE001
            pass
        try:
            conn.close()
        except Exception:  # noqa: BLE001
            pass


class _FastDdsTeleopBridge:
    """Parent-side handle to the isolated Domain-42 FastDDS bridge process."""

    def __init__(self, profile_path: str, domain_id: int, on_raw_command: Callable[[str], None]):
        self._profile_path = profile_path
        self._domain_id = int(domain_id)
        self._on_raw_command = on_raw_command
        self._lock = threading.Lock()
        self._closed = threading.Event()
        self._conn = None
        self._feedback = None
        self._proc = None
        self._reader: threading.Thread | None = None

    def start(self) -> None:
        with self._lock:
            if self._proc is not None and self._proc.is_alive():
                return
            self._closed.clear()
            ctx = multiprocessing.get_context("spawn")
            parent_conn, child_conn = ctx.Pipe(duplex=True)
            self._feedback = ctx.Queue(maxsize=1)
            proc = ctx.Process(
                target=_fastdds_bridge_worker,
                args=(self._profile_path, self._domain_id, child_conn, self._feedback),
                name="t800-teleop-fastdds",
                daemon=True,
            )
            proc.start()
            child_conn.close()
            self._conn = parent_conn
            self._proc = proc
            self._reader = threading.Thread(
                target=self._read_loop, args=(parent_conn,), name="t800-teleop-bridge-rx", daemon=True
            )
            self._reader.start()

    def _read_loop(self, conn) -> None:
        while not self._closed.is_set():
            try:
                if not conn.poll(0.05):
                    continue
                item = conn.recv()
            except (EOFError, OSError):
                return
            if not item:
                continue
            kind, raw = item
            if kind == "cmd":
                self._on_raw_command(raw)

    def publish_state(self, payload_str: str) -> None:
        with self._lock:
            if self._feedback is None or self._closed.is_set():
                return
            try:
                self._feedback.put_nowait(payload_str)
            except queue.Full:
                pass  # Never stall joint output on headset feedback.

    def stop(self) -> None:
        self._closed.set()
        with self._lock:
            conn, self._conn = self._conn, None
            if self._feedback is not None:
                self._feedback.cancel_join_thread()
                self._feedback.close()
                self._feedback = None
            proc, self._proc = self._proc, None
            reader, self._reader = self._reader, None
        if conn is not None:
            try:
                conn.send(None)
            except Exception:  # noqa: BLE001
                pass
            try:
                conn.close()
            except Exception:  # noqa: BLE001
                pass
        if proc is not None and proc.is_alive():
            proc.join(timeout=1.5)
            if proc.is_alive():
                proc.terminate()
                proc.join(timeout=0.5)
        if reader is not None and reader.is_alive():
            reader.join(timeout=0.5)


def _solve_pair(model, request):
    targets, seed, yaw, weight = request
    return tuple(
        model.solve_arm_ik(side, *targets[side], seed[start:start+5],
                           torso_yaw=yaw, orientation_weight=weight)
        for side, start in (("left", 0), ("right", 5))
    )


def _ik_worker(conn, model):
    # No ROS handles or execution authority in the numerical child.
    try:
        while True:
            request = conn.recv()
            if request is None:
                return
            try:
                result = _solve_pair(model, request)
            except Exception as exc:
                result = str(exc)
            conn.send(result)
    except (EOFError, OSError):
        pass
    finally:
        conn.close()


class _LatestIK:
    """One solve in flight. The next request is always the newest input."""
    def __init__(self, model, asynchronous):
        self.model = model
        self.conn = self.proc = None
        self.busy = self.last_key = self.result = None
        if asynchronous:
            ctx = multiprocessing.get_context("spawn")
            self.conn, child = ctx.Pipe()
            self.proc = ctx.Process(target=_ik_worker, args=(child, model),
                                    name="t800-ik", daemon=True)
            self.proc.start()
            child.close()

    def update(self, key, stamp, request, measured):
        if self.conn is not None and self.busy and self.conn.poll():
            done = self.busy
            self.busy = None
            pair = self.conn.recv()
            if done[0][:-1] == key[:-1]:
                self.result = (*done, pair)
        if not self.busy and key != self.last_key:
            job = (key, stamp, (request[0], measured, request[1].copy()))
            if self.conn is None:
                self.result = (*job, _solve_pair(self.model, request))
            else:
                self.conn.send(request)
                self.busy = job
            self.last_key = key
        if self.result and self.result[0][:-1] == key[:-1]:
            return self.result
        return None

    def close(self):
        if self.conn is not None:
            try:
                self.conn.send(None)
            except OSError:
                pass
            self.conn.close()
            self.proc.join(timeout=1)
            if self.proc.is_alive():
                self.proc.terminate()
                self.proc.join(timeout=1)


class TeleopControlPlugin:
    """T800 dual-arm PICO teleoperation actuator plugin."""

    PREFIX = "teleop_control"
    CAPABILITIES = ["dual_arm"]

    def __init__(
        self,
        config: dict,
        namespace: str,
        ros2,
        state,
        *,
        kinematics: T800ArmKinematics | None = None,
        clock: Callable[[], int] = time.monotonic_ns,
        clock_id: str | None = None,
        auto_loop: bool = True,
    ):
        self._config = config
        self._ns = namespace
        self._ros2 = ros2
        self._state = state
        self._clock = clock
        self._clock_id = clock_id or _host_clock_id()
        self._auto_loop = bool(auto_loop)
        self._solver = None
        self._generation = 0
        self._input_pause = None
        self._solution_stamp = None
        self._tick_lock = threading.RLock()
        self._session_lock = threading.RLock()
        self._server_epoch = secrets.token_hex(16)
        self._kinematics = kinematics or T800ArmKinematics()

        plugin_cfg = dict((config.get("plugins") or {}).get("teleop_control") or {})
        self._mode = "shadow"
        self._position_scale = 1.0
        self._max_joint_speed_rad_s = 1.0
        self._orientation_weight = 0.12
        self._entry_blend_sec = 0.4
        self._release_ramp_sec = 0.3
        self._rate_hz = 100.0
        self._feedback_hz = 30.0
        self._arm_stiffness = list(DEFAULT_ARM_STIFFNESS)
        self._arm_damping = list(DEFAULT_ARM_DAMPING)
        self._apply_initial_config(plugin_cfg)

        self._mapping = RelativeMapping(self._position_scale)
        self._lock = threading.RLock()
        self._interrupt_group = None

        # Session lifecycle & input binding
        self._started = False
        self._closed = threading.Event()
        self._thread: threading.Thread | None = None
        self._binding: dict | None = None
        self._instance_id = self.PREFIX
        self._bound_instance_id: str | None = None
        self._bound_device_id: str | None = None
        self._input_identity: tuple | None = None
        self._input_sequence: int = -1
        self._operator_session_id: str | None = None
        self._latest_frame: dict | None = None
        self._button_since: dict[str, int] = {}

        # Control state
        self._session_state = "idle"
        self._session_reason: str | None = None
        self._ready_after_release = False
        self._reset_latched = False
        self._engaged = False
        self._output = ArmOutput(self._publish_override, self._entry_blend_sec, self._release_ramp_sec)
        self._first_fault = None
        self._last_error: str | None = None
        self._preview_arms = None
        self._preview_targets = {}
        self._last_ik: dict[str, IKResult] | None = None
        self._last_measured_fk: dict | None = None
        self._last_feedback: dict | None = None
        self._feedback_sequence: int = 0
        self._last_feedback_pub_ns: int = 0
        self._received_count: int = 0
        self._rejected_count: int = 0
        self._override_sent_count: int = 0

        # ROS handles (None in ROS-free unit tests)
        self._core_node = None
        self._robot_node = None
        self._cmd_sub = None
        self._state_pub = None
        self._fastdds_bridge: _FastDdsTeleopBridge | None = None
        self._override_pub = None
        self._override_msg_type = None
        self._string_msg_type = None
        self._ros_initialized = False

        # Optional test hooks for ROS-free verification
        self._override_sink: Callable[[dict], None] | None = None
        self._feedback_sink: Callable[[dict], None] | None = None

    def _apply_initial_config(self, cfg: dict) -> None:
        mode = str(cfg.get("mode", "shadow")).strip().lower()
        if mode not in ("shadow", "live"):
            raise ValueError(f"invalid_mode: {mode!r}")
        self._mode = mode
        self._position_scale = _positive_finite(cfg.get("position_scale", 1.0), "position_scale", lower=0.0, upper=1.0)
        self._max_joint_speed_rad_s = _positive_finite(
            cfg.get("max_joint_speed_rad_s", 1.0), "max_joint_speed_rad_s", lower=0.05, upper=1.0
        )
        self._orientation_weight = _positive_finite(
            cfg.get("orientation_weight", 0.12), "orientation_weight", lower=0.0, upper=1.0, inclusive_lower=True
        )
        self._entry_blend_sec = _positive_finite(
            cfg.get("entry_blend_sec", 0.4), "entry_blend_sec", lower=0.05, upper=2.0, inclusive_lower=True
        )
        self._release_ramp_sec = _positive_finite(
            cfg.get("release_ramp_sec", 0.3), "release_ramp_sec", lower=0.05, upper=2.0, inclusive_lower=True
        )
        self._rate_hz = _positive_finite(cfg.get("rate_hz", 100.0), "rate_hz", lower=20.0, upper=200.0, inclusive_lower=True)
        self._feedback_hz = _positive_finite(
            cfg.get("feedback_hz", 30.0), "feedback_hz", lower=5.0, upper=60.0, inclusive_lower=True
        )
        if "arm_stiffness" in cfg:
            self._arm_stiffness = _validate_gain_vector(cfg["arm_stiffness"], "arm_stiffness")
        if "arm_damping" in cfg:
            self._arm_damping = _validate_gain_vector(cfg["arm_damping"], "arm_damping")

    # ── Plugin registration & tool schema ─────────────────────────────────────

    def set_interrupt_group(self, group) -> None:
        self._interrupt_group = group

    def output_reserved(self) -> bool:
        # Reserve before the first grip, including pauses between commands.
        with self._lock:
            return (self._started and self._mode == "live") or self._output.active or bool(self._output.release_error)

    def motion_active(self) -> bool:
        with self._lock:
            return self._output.active or bool(self._output.release_error)

    def get_tool(self) -> dict:
        schema = action_schema(
            {
                "info": ([], "查询 T800 双臂遥操状态与配置"),
                "status": ([], "查询 T800 双臂遥操实时状态"),
                "start": (["input_topic"], "启动 T800 双臂遥操会话（需连接 teleop_device）"),
                "stop": ([], "停止遥操并立即释放手臂覆盖控制权"),
                "config": (
                    ["mode", "position_scale", "max_joint_speed_rad_s"],
                    "配置影子预览/真机模式、位移缩放与最大关节角速度",
                ),
            },
            {
                "input_topic": {
                    "type": "string",
                    "description": "PICO teleop_device 输出话题（固定为 /teleop/command）",
                },
                "mode": {
                    "type": "string",
                    "enum": ["shadow", "live"],
                    "default": self._mode,
                    "description": "shadow=仅在头显预览骨架不发电机命令；live=吊架保护下真机 100Hz 双臂跟随",
                },
                "position_scale": {
                    "type": "number",
                    "minimum": 0.1,
                    "maximum": 1.0,
                    "default": self._position_scale,
                    "description": "人手相对位移缩放比例 (0, 1.0]",
                },
                "max_joint_speed_rad_s": {
                    "type": "number",
                    "minimum": 0.1,
                    "maximum": 1.0,
                    "default": self._max_joint_speed_rad_s,
                    "description": "双臂单关节最大角速度限制（rad/s）",
                },
            },
            "T800 PICO 双臂遥操动作",
        )
        schema["x-resource"] = ["arm_l", "arm_r"]
        schema["x-hooks"] = {
            "on_interrupt_motion": {"action": "stop"},
            "on_interrupt_all": {"action": "stop"},
        }
        return {
            "name": self.PREFIX,
            "type": "actuator",
            "multiInstance": False,
            "description": (
                "EngineAI T800 双臂 PICO 4 Ultra 遥操控制卡：在画布上连接 teleop_device → teleop_control。"
                "默认 shadow 影子预览模式（头显显示橙色 IK 目标骨架，不发电机指令）；"
                "确认方向无误且机器人在吊架保护下进入 lower_body_balance 后，可在配置中切为 live 真机跟随。"
                "手柄操作：双臂自然下垂松握长按 X+A 1 秒确认基准 → 松键后双握 Grip 跟随 → 松开任一 Grip 立即暂停 → "
                "松握长按 Y+B 1 秒平滑交还控制权（weight=0 释放覆盖）。"
            ),
            "configSchema": {
                "type": "object",
                "additionalProperties": False,
                "properties": {
                    "mode": {
                        "type": "string",
                        "enum": ["shadow", "live"],
                        "default": self._mode,
                        "scope": "instance",
                        "title": "控制模式（shadow 预览 / live 真机）",
                    },
                    "position_scale": {
                        "type": "number",
                        "minimum": 0.1,
                        "maximum": 1.0,
                        "default": self._position_scale,
                        "scope": "instance",
                        "title": "手部位移缩放比例",
                    },
                    "max_joint_speed_rad_s": {
                        "type": "number",
                        "minimum": 0.1,
                        "maximum": 1.0,
                        "default": self._max_joint_speed_rad_s,
                        "scope": "instance",
                        "title": "最大关节角速度（rad/s）",
                    },
                },
            },
            "inputSchema": schema,
            "topic_in": [
                {
                    "port_id": "command",
                    "format": COMMAND_FORMAT,
                    "topic": COMMAND_TOPIC,
                    "desc": "来自 PICO teleop_device 的 motus.teleop.command/1 输入流",
                }
            ],
            "topic_out": [
                {
                    "port_id": "state",
                    "format": FEEDBACK_FORMAT,
                    "topic": STATE_TOPIC,
                    "desc": "发往 PICO 头显的 motus.teleop.feedback/1 状态与骨架反馈流",
                }
            ],
        }

    # ── Driver bundle lifecycle ───────────────────────────────────────────────

    def start(self) -> None:
        """Bundle startup: initialize ROS handles lazily; stays idle until canvas start."""
        if self._ros2 is None or self._ros_initialized:
            return
        from interface_protocol.msg import JointOverrideCommand
        from rclpy.node import Node
        from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
        from std_msgs.msg import String

        teleop_qos = QoSProfile(
            depth=16,
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            durability=DurabilityPolicy.VOLATILE,
        )
        override_qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            durability=DurabilityPolicy.VOLATILE,
        )
        self._string_msg_type = String
        self._override_msg_type = JointOverrideCommand
        self._robot_node = Node("t800_teleop_robot", context=self._ros2.ctx_robot)
        override_topic = self._config["topics"]["joint_override"]
        self._override_pub = self._robot_node.create_publisher(
            JointOverrideCommand, override_topic, override_qos
        )
        self._ros2.executor_robot.add_node(self._robot_node)

        fastdds_profile = os.environ.get("FASTRTPS_DEFAULT_PROFILES_FILE", DEFAULT_FASTDDS_PROFILE)
        core_domain = int((self._config.get("ros") or {}).get("core_domain_id", 42))
        if Path(fastdds_profile).is_file():
            self._fastdds_bridge = _FastDdsTeleopBridge(
                fastdds_profile, core_domain, self._on_raw_command_str
            )
            self._fastdds_bridge.start()
        else:
            self._core_node = Node("t800_teleop_core", context=self._ros2.ctx_core)
            self._state_pub = self._core_node.create_publisher(String, STATE_TOPIC, teleop_qos)
            self._cmd_sub = self._core_node.create_subscription(
                String, COMMAND_TOPIC, self._on_ros_command, teleop_qos
            )
            self._ros2.executor_core.add_node(self._core_node)
        self._ros_initialized = True

    def halt(self) -> dict:
        """Immediate safe stop without tearing down ROS nodes."""
        return self._stop_session(reason="motion_interrupt")

    def stop(self) -> None:
        """Bundle shutdown: stop session, release override, and join worker thread."""
        self._stop_session(reason="driver_shutdown")
        if self._fastdds_bridge is not None:
            self._fastdds_bridge.stop()

    # ── MCP dispatch ──────────────────────────────────────────────────────────

    def dispatch(self, action: str, args: dict) -> dict:
        if action in ("info", "status", self.PREFIX):
            return self.info()
        if action == "start":
            with self._session_lock:
                return self._start_session(args or {})
        if action == "stop":
            return self._stop_session(reason="operator_stop")
        if action == "config":
            with self._session_lock, self._tick_lock:
                return self._configure(args or {})
        return {"state": "error", "code": "unknown_action", "error": f"unknown teleop_control action: {action}"}

    def info(self) -> dict:
        with self._lock:
            lifecycle = "ready" if self._started else "idle"
            return {
                "state": lifecycle,
                "session_state": self._session_state,
                "reason": self._session_reason,
                "mode": self._mode,
                "position_scale": self._position_scale,
                "max_joint_speed_rad_s": self._max_joint_speed_rad_s,
                "live_authority": self._output.active,
                "engaged": self._engaged,
                "calibrated": self._mapping.anchor is not None,
                "mapping_epoch": self._mapping.epoch,
                "bound_instance_id": self._bound_instance_id,
                "bound_device_id": self._bound_device_id,
                "received_count": self._received_count,
                "rejected_count": self._rejected_count,
                "override_sent_count": self._override_sent_count,
                "release_failed": bool(self._output.release_error),
                "first_fault": self._first_fault,
                "last_error": self._output.release_error or self._last_error,
                "topic_in": [{"port_id": "command", "format": COMMAND_FORMAT, "topic": COMMAND_TOPIC}],
                "topic_out": [{"port_id": "state", "format": FEEDBACK_FORMAT, "topic": STATE_TOPIC}],
            }

    def _start_session(self, args: dict) -> dict:
        input_topic = str(args.get("input_topic") or "").strip()
        if not input_topic:
            input_topics = args.get("input_topics") or []
            if isinstance(input_topics, list) and input_topics:
                input_topic = str(input_topics[0] or "").strip()
        if not input_topic:
            return {
                **self.info(),
                "state": "error",
                "code": "input_topic_required",
                "error": "没有有效输入 topic，请先在画布上连接 teleop_device → teleop_control",
            }
        try:
            binding_from_topic(input_topic)
        except ValueError as exc:
            return {
                **self.info(),
                "state": "error",
                "code": str(exc),
                "error": f"无效的遥操输入话题 {input_topic!r}（必须为 {COMMAND_TOPIC}）",
            }

        with self._lock:
            if self._output.release_error:
                return {**self.info(), "state": "error", "code": "override_release_failed"}
            if self._started:
                return self.info()
            if self._mode == "live":
                problem = self._check_live_admission()
                if problem is not None:
                    self._last_error = problem
                    return {
                        **self.info(),
                        "state": "error",
                        "code": "live_admission_refused",
                        "error": problem,
                    }
            self._binding = {"command_topic": input_topic, "feedback_topic": STATE_TOPIC}
            self._instance_id = str(args.get("instance_id") or self.PREFIX)
            self._bound_instance_id = None
            self._bound_device_id = None
            self._input_identity = None
            self._input_sequence = -1
            self._operator_session_id = None
            self._latest_frame = None
            self._button_since.clear()
            self._mapping.clear()
            self._engaged = False
            self._ready_after_release = False
            self._reset_latched = False
            self._preview_arms = None
            self._first_fault = None
            self._last_ik = None
            self._last_feedback = None
            self._last_feedback_pub_ns = 0
            self._last_error = None
            self._session_state = "ready"
            self._session_reason = "waiting_baseline_confirmation"
            self._solver = _LatestIK(self._kinematics, self._auto_loop)
            self._generation += 1
            self._input_pause = None
            self._solution_stamp = None
            self._confirm_latched = False
            self._started = True
            self._closed.clear()
            if self._auto_loop and (self._thread is None or not self._thread.is_alive()):
                self._thread = threading.Thread(
                    target=self._loop, name="t800-teleop-control", daemon=True
                )
                self._thread.start()
        return self.info()

    def _stop_session(self, *, reason: str) -> dict:
        with self._session_lock:
            return self._shutdown_session(reason)

    def _shutdown_session(self, reason):
        self._closed.set()
        with self._tick_lock, self._lock:
            was_live = self._output.active
            self._started = False
            self._engaged = False
            self._ready_after_release = False
            self._session_state = "idle"
            self._session_reason = reason
            self._mapping.clear()
            self._button_since.clear()
            self._latest_frame = None
            self._bound_instance_id = None
            self._bound_device_id = None
            self._input_identity = None
            self._input_sequence = -1
            self._operator_session_id = None
            self._closed.set()
            thread = self._thread
            solver, self._solver = self._solver, None

        if thread is not None and thread is not threading.current_thread() and thread.is_alive():
            thread.join(timeout=1.5)

        if was_live or self._output.release_error:
            self._publish_override_release()
        if solver is not None:
            solver.close()

        if self._output.release_error:
            return {**self.info(), "state": "error", "code": "override_release_failed"}
        return self.info()

    def _configure(self, args: dict) -> dict:
        with self._lock:
            new_mode = self._mode
            new_scale = self._position_scale
            new_speed = self._max_joint_speed_rad_s

            try:
                if "mode" in args and args["mode"] is not None:
                    candidate_mode = str(args["mode"]).strip().lower()
                    if candidate_mode not in ("shadow", "live"):
                        raise ValueError("invalid_mode")
                    new_mode = candidate_mode
                if "position_scale" in args and args["position_scale"] is not None:
                    new_scale = _positive_finite(args["position_scale"], "position_scale", lower=0.0, upper=1.0)
                if "max_joint_speed_rad_s" in args and args["max_joint_speed_rad_s"] is not None:
                    new_speed = _positive_finite(
                        args["max_joint_speed_rad_s"], "max_joint_speed_rad_s", lower=0.05, upper=1.0
                    )
            except ValueError as exc:
                return {"state": "error", "code": str(exc), "error": f"无效配置参数：{exc}"}

            # Dynamic shadow -> live switch must re-check live admission before arming motors.
            if new_mode == "live" and self._mode != "live" and self._started:
                problem = self._check_live_admission()
                if problem is not None:
                    self._last_error = problem
                    return {
                        **self.info(),
                        "state": "error",
                        "code": "live_admission_refused",
                        "error": problem,
                    }

            # Switching live -> shadow immediately releases physical arm override first.
            need_release = new_mode == "shadow" and self._output.active
            if new_mode != self._mode or new_scale != self._position_scale:
                self._generation += 1
                self._last_ik = None
                self._ready_after_release = True
            if new_mode != self._mode:
                self._preview_arms = None
                self._engaged = False
            self._mode = new_mode
            self._position_scale = new_scale
            self._mapping.set_scale(new_scale)
            self._max_joint_speed_rad_s = new_speed
            if need_release:
                self._engaged = False
                self._session_state = "hold" if self._started else "idle"
                self._session_reason = "switched_to_shadow"

        if need_release:
            self._publish_override_release()
            if self._output.release_error:
                return {**self.info(), "state": "error", "code": "override_release_failed"}

        return self.info()

    # ── Robot state & live admission helpers ──────────────────────────────────

    def _feedback_snapshot(self):
        return self._state.teleop_snapshot() if hasattr(self._state, "teleop_snapshot") else {}

    def _check_live_admission(self):
        snapshot = self._feedback_snapshot()
        q, error = read_joints(snapshot)
        return error or self._live_error(snapshot, q)

    def _live_error(self, snapshot, q):
        if self._output.release_error:
            return self._output.release_error
        if self._interrupt_group is None:
            return "motion_interrupt_group_required"
        blockers = [name for name in self._interrupt_group.blocking_outputs() if name != self.PREFIX]
        if blockers:
            return "motion_busy:" + ",".join(blockers)
        return live_feedback_error(snapshot, q)

    def _fault(self, reason, detail):
        with self._lock:
            self._first_fault = self._first_fault or detail
            self._last_error = detail
            self._session_state = "hold"
            self._session_reason = reason
            self._generation += 1
            self._clear_mapping()
            self._button_since.clear()
            may_have_written = self._output.active or (reason == "control_error" and self._mode == "live")
            if may_have_written and not self._output.release_error:
                self._publish_override_release()

    def _on_ros_command(self, msg) -> None:
        raw = getattr(msg, "data", "")
        if isinstance(raw, str):
            self._on_raw_command_str(raw)

    def _on_raw_command_str(self, raw: str) -> None:
        try:
            if len(raw.encode("utf-8")) > MAX_WIRE_BYTES:
                raise ValueError("packet_too_large")
            payload = json.loads(raw, object_pairs_hook=_unique_json_pairs)
            if not isinstance(payload, dict):
                raise ValueError("invalid_packet")
            self.receive(payload)
        except Exception as exc:  # noqa: BLE001
            with self._lock:
                self._rejected_count += 1
                self._last_error = str(exc)

    def receive(self, payload: dict) -> bool:
        """Validate and admit one PICO ``motus.teleop.command/1`` input frame."""
        with self._lock:
            if not self._started or self._closed.is_set():
                return False
            bound_instance = self._bound_instance_id
            bound_device = self._bound_device_id

        frame = validate_input(
            payload,
            clock_id=self._clock_id,
            now_ns=self._clock(),
            instance_id=bound_instance,
            max_age_ns=MAX_INPUT_AGE_NS,
        )
        identity = (frame["device_id"], frame["connection_epoch"], frame["space_epoch"])

        with self._lock:
            if not self._started or self._closed.is_set():
                return False
            if bound_device is not None and frame["device_id"] != bound_device:
                self._rejected_count += 1
                raise ValueError("device_binding_mismatch")
            old = self._input_identity
            if old is not None and (identity[1] < old[1] or identity[2] < old[2]):
                self._rejected_count += 1
                raise ValueError("old_input_generation")
            if old == identity and frame["sequence"] <= self._input_sequence:
                return False

            if self._bound_instance_id is None:
                self._bound_instance_id = canonical_instance(frame["instance_id"])
                self._bound_device_id = frame["device_id"]

            if old is not None and old != identity:
                self._confirm_latched = False
                self._input_pause = "input_generation_changed"
                # Reconnect or tracking-space reset: require fresh X+A baseline confirmation.
                self._clear_mapping()
                self._button_since.clear()
                self._session_state = "ready"
                self._session_reason = "waiting_baseline_confirmation"

            # Like G1, reset interrupted holds on every accepted frame.
            combo = _held_combo(frame)
            for name in ("confirm", "reset"):
                if combo != name:
                    self._button_since.pop(name, None)
            self._input_identity = identity
            self._input_sequence = frame["sequence"]
            previous = self._latest_frame
            if previous is not None:
                def gripped(f):
                    return all(f[side]["grip"] >= .5 for side in ("left", "right"))
                if frame["received_monotonic_ns"] - previous["received_monotonic_ns"] > MAX_INPUT_AGE_NS:
                    self._input_pause = "input_stale"
                elif gripped(previous) and not gripped(frame):
                    self._input_pause = self._input_pause or "operator_pause"
            if not all(frame[k]["tracked"] for k in ("head_reference", "left", "right")):
                self._input_pause = "tracking_lost"
            if self._input_pause:
                self._button_since.clear()
                self._generation += 1
            self._latest_frame = frame
            self._received_count += 1
            return True

    # ── Control & feedback loop ───────────────────────────────────────────────

    def _loop(self) -> None:
        period_s = 1.0 / self._rate_hz
        deadline = time.perf_counter()
        while not self._closed.is_set():
            self.step()
            # Schedule against the monotonic clock, skipping missed slots.
            # Windows Event.wait can round a 10 ms tick up to ~16 ms.
            deadline += period_s
            now = time.perf_counter()
            if deadline < now:
                deadline += (1 + int((now - deadline) / period_s)) * period_s
            time.sleep(max(0., deadline - now))

    def step(self) -> dict | None:
        with self._tick_lock:
            try:
                return self._tick()
            except Exception as exc:
                self._fault("control_error", f"teleop step error: {exc}")
                return None

    def _tick(self):
        now_ns = self._clock()
        with self._lock:
            if not self._started:
                return None
            frame = copy.deepcopy(self._latest_frame) if self._latest_frame is not None else None
            mode = self._mode
            pause, self._input_pause = self._input_pause, None
            generation = self._generation
            was_engaged = self._engaged
            was_live = self._output.active

        # Always refresh measured FK when joint state is fresh.
        snapshot = self._feedback_snapshot()
        q_25, joint_err = read_joints(snapshot)
        if self._output.release_error:
            return self._maybe_publish_feedback(frame, None, now_ns, stale=True) if frame else None
        if mode == "live":
            problem = joint_err or self._live_error(snapshot, q_25)
            if problem:
                self._fault("live_admission_lost", problem)
                return self._maybe_publish_feedback(frame, None, now_ns, stale=True) if frame else None
            if self._output.release_start is not None:
                with self._lock:
                    if self._output.advance_release(now_ns):
                        self._session_state, self._session_reason = "ready", "authority_released"
                    elif self._output.release_error:
                        self._release_failure()
                return self._maybe_publish_feedback(frame, None, now_ns, stale=True) if frame else None
        measured_fk = self._kinematics.fk_dual_arm(q_25) if q_25 is not None else None
        with self._lock:
            self._last_measured_fk = measured_fk

        if frame is None:
            with self._lock:
                self._session_state = "ready"
                self._session_reason = "waiting_pico_input"
            return None

        # Check input staleness and tracking validity.
        age_ns = now_ns - int(frame["received_monotonic_ns"])
        stale = age_ns < 0 or age_ns > MAX_INPUT_AGE_NS
        tracked = all(bool(frame[k]["tracked"]) for k in ("head_reference", "left", "right"))

        if pause == "operator_pause" and was_engaged:
            self._enter_hold(pause, q_25=q_25, now_ns=now_ns)
            return self._maybe_publish_feedback(frame, measured_fk, now_ns, stale=True)
        if stale or not tracked or pause not in (None, "operator_pause"):
            self._generation += 1
            self._ready_after_release = True
            self._button_since.clear()
            self._last_ik = None
            hold_reason = "input_stale" if stale else (pause or "tracking_lost")
            self._enter_hold(hold_reason, q_25=q_25, now_ns=now_ns)
            return self._maybe_publish_feedback(frame, measured_fk, now_ns, stale=True)

        left_grip = float(frame["left"]["grip"])
        right_grip = float(frame["right"]["grip"])
        both_gripped = left_grip >= 0.5 and right_grip >= 0.5
        both_released = left_grip < 0.5 and right_grip < 0.5
        combo = _held_combo(frame)
        confirm_combo = combo == "confirm"
        reset_combo = combo == "reset"

        # 1. Handle Y+B (1.0 s hold with grips released): relinquish authority & clear baseline.
        if reset_combo:
            self._button_since.pop("confirm", None)
            if self._reset_latched:
                return self._maybe_publish_feedback(frame, measured_fk, now_ns, stale=False)
            since = self._button_since.setdefault("reset", frame["received_monotonic_ns"])
            if frame["received_monotonic_ns"] - since >= HOLD_CONFIRM_NS:
                self._button_since.pop("reset", None)
                self._reset_latched = True
                self._relinquish_authority(now_ns)
            else:
                self._enter_hold("holding_reset_combo", q_25=q_25, now_ns=now_ns)
            return self._maybe_publish_feedback(frame, measured_fk, now_ns, stale=False)
        else:
            self._button_since.pop("reset", None)
            self._reset_latched = False

        # 2. Handle X+A (1.0 s hold with grips released): baseline calibration.
        if confirm_combo:
            if self._confirm_latched:
                return self._maybe_publish_feedback(frame, measured_fk, now_ns, stale=False)
            since = self._button_since.setdefault("confirm", frame["received_monotonic_ns"])
            if frame["received_monotonic_ns"] - since >= HOLD_CONFIRM_NS:
                self._button_since.pop("confirm", None)
                if measured_fk is None:
                    with self._lock:
                        self._session_state = "hold"
                        self._session_reason = joint_err or "joint_state_unavailable"
                else:
                    with self._lock:
                        self._confirm_latched = True
                        self._mapping.calibrate(frame, measured_fk["poses"])
                        self._last_ik = None
                        self._operator_session_id = self._operator_session_id or secrets.token_hex(12)
                        self._ready_after_release = True
                        self._engaged = False
                        self._session_state = "ready"
                        self._session_reason = "release_buttons_then_regrip"
                        self._preview_arms = None
            return self._maybe_publish_feedback(frame, measured_fk, now_ns, stale=False)
        else:
            self._button_since.pop("confirm", None)
            self._confirm_latched = False
            if self._ready_after_release and both_released:
                with self._lock:
                    self._ready_after_release = False
                    if self._session_reason == "release_buttons_then_regrip":
                        self._session_reason = "regrip_required"

        # 3. Not calibrated yet -> wait for X+A.
        with self._lock:
            calibrated = self._mapping.anchor is not None
        if not calibrated:
            with self._lock:
                self._session_state = "ready"
                self._session_reason = "waiting_baseline_confirmation"
            return self._maybe_publish_feedback(frame, measured_fk, now_ns, stale=False)

        # 4. Solve preview/target dual-arm IK continuously once calibrated.
        if q_25 is None:
            self._enter_hold(joint_err or "joint_state_unavailable", q_25=None, now_ns=now_ns)
            return self._maybe_publish_feedback(frame, measured_fk, now_ns, stale=False)

        torso_yaw = float(q_25[TORSO_JOINT_INDEX])
        targets = self._mapping.targets(frame)
        with self._lock:
            previous = self._output.previous if mode == "live" else self._preview_arms
            seed_all = previous.copy() if previous is not None else np.array([q_25[i] for i in DUAL_ARM_INDICES])
            ori_w = self._orientation_weight

        # As in G1, do not reuse a preview for execution or carry a solve
        # across a grip edge, calibration, mode switch or tracking gap.
        key = (generation, self._input_identity, self._mapping.epoch, mode,
               self._position_scale, both_gripped, frame["sequence"])
        result = self._solver.update(key, frame["received_monotonic_ns"],
                                     (targets, seed_all, torso_yaw, ori_w),
                                     np.array([q_25[i] for i in DUAL_ARM_INDICES]))
        now_ns = self._clock()
        if (result is None or not 0 <= now_ns - result[1] < MAX_INPUT_AGE_NS
                or isinstance(result[3], str)):
            self._last_ik = None
            if result is None:
                reason = "ik_pending"
            else:
                reason = "ik_failed" if isinstance(result[3], str) else "ik_stale"
                self._ready_after_release = True
            self._enter_hold(reason, q_25=q_25, now_ns=now_ns)
            return self._maybe_publish_feedback(frame, measured_fk, now_ns, stale=False)
        _, self._solution_stamp, (solved_targets, measured_at_solve, seed_at_solve), (ik_left, ik_right) = result
        with self._lock:
            self._preview_targets = solved_targets
            self._last_ik = {"left": ik_left, "right": ik_right}

        # 5. Grip deadman switch: hold if either grip released or waiting for X+A button release.
        if not both_gripped or self._ready_after_release:
            if was_engaged:
                self._enter_hold("operator_pause", q_25=q_25, now_ns=now_ns)
            else:
                with self._lock:
                    self._session_state = "ready"
                    self._session_reason = (
                        "release_buttons_then_regrip" if self._ready_after_release else "regrip_required"
                    )
                if was_live and mode == "live":
                    self._enter_hold("regrip_required", q_25=q_25, now_ns=now_ns)
            return self._maybe_publish_feedback(frame, measured_fk, now_ns, stale=False)

        # 6. Both grips held -> engage shadow or live execution!
        if mode == "shadow":
            with self._lock:
                self._engaged = True
                self._session_state = "active"
                self._session_reason = None
                self._preview_arms = np.array(ik_left.q_arm + ik_right.q_arm, dtype=np.float64)
            return self._maybe_publish_feedback(frame, measured_fk, now_ns, stale=False)

        # Never follow an unreachable solution hidden by the headset.
        # Require both grips to be released before another engagement.
        if not (ik_left.reachable and ik_right.reachable):
            with self._lock:
                self._ready_after_release = True
            self._enter_hold("ik_target_unreachable", q_25=q_25, now_ns=now_ns)
            return self._maybe_publish_feedback(frame, measured_fk, now_ns, stale=False)

        target_arms = np.array(ik_left.q_arm + ik_right.q_arm, dtype=np.float64)
        with self._lock:
            if self._closed.is_set() or generation != self._generation:
                return None
            if self._clock() - self._solution_stamp >= MAX_INPUT_AGE_NS:
                self._ready_after_release = True
                self._enter_hold("ik_stale", q_25=q_25, now_ns=now_ns)
            else:
                self._emit_live_target(target_arms, q_25, now_ns, freshly_engaged=not was_engaged,
                                       snapshot=(measured_at_solve, seed_at_solve))
        return self._maybe_publish_feedback(frame, measured_fk, now_ns, stale=False)

    def _emit_live_target(
        self, target_arms: np.ndarray, q_25: list[float], now_ns: int, *, freshly_engaged: bool,
        snapshot: tuple[np.ndarray, np.ndarray],
    ) -> None:
        measured = np.array([q_25[i] for i in DUAL_ARM_INDICES], dtype=np.float64)
        with self._lock:
            try:
                self._output.move(target_arms, measured, now_ns, freshly_engaged, snapshot,
                                  self._max_joint_speed_rad_s)
            except EnvelopeError as exc:
                self._ready_after_release = True
                self._enter_hold(str(exc), q_25=q_25, now_ns=now_ns)
                return
            self._engaged = True
            self._session_state, self._session_reason = "active", None

    def _enter_hold(self, reason: str, *, q_25, now_ns: int) -> None:
        with self._lock:
            self._engaged = False
            self._session_state, self._session_reason = "hold", reason
            if self._output.active and self._mode == "live" and q_25 is not None:
                self._output.hold(now_ns)

    def _clear_mapping(self):
        self._engaged = False
        self._ready_after_release = False
        self._mapping.clear()
        self._operator_session_id = None
        self._last_ik = None
        self._preview_arms = None

    def _relinquish_authority(self, now_ns: int) -> None:
        with self._lock:
            self._clear_mapping()
            if self._output.active:
                self._output.release_start = now_ns
                self._session_state, self._session_reason = "hold", "releasing"
            else:
                self._session_state, self._session_reason = "ready", "authority_released"

    def _publish_override(self, position: Sequence[float], velocity: Sequence[float], *, weight: float) -> None:
        if weight > 0:
            q = np.asarray(position, dtype=float)
            v = np.asarray(velocity, dtype=float)
            if (q.shape != (len(DUAL_ARM_INDICES),) or v.shape != q.shape
                    or not np.all((ARM_BOUNDS[:, 0] <= q) & (q <= ARM_BOUNDS[:, 1]))
                    or not np.all(np.abs(v) <= self._max_joint_speed_rad_s + 1e-12)):
                raise ValueError("motion_envelope_exceeded")
        payload = {
            "joint_indices": list(DUAL_ARM_INDICES),
            "position": [float(v) for v in position],
            "velocity": [float(v) for v in velocity],
            "feed_forward_torque": [0.0] * len(DUAL_ARM_INDICES),
            "torque": [0.0] * len(DUAL_ARM_INDICES),
            "stiffness": list(self._arm_stiffness),
            "damping": list(self._arm_damping),
            "weight": float(max(0.0, min(1.0, weight))),
        }
        if self._override_sink is not None:
            self._override_sink(payload)
            with self._lock:
                self._override_sent_count += 1
            return
        if self._override_pub is None or self._override_msg_type is None:
            raise RuntimeError("override_publisher_unavailable")
        msg = self._override_msg_type()
        msg.header.stamp = self._robot_node.get_clock().now().to_msg()
        msg.header.frame_id = ""
        msg.weight = payload["weight"]
        msg.joint_indices = payload["joint_indices"]
        msg.position = payload["position"]
        msg.velocity = payload["velocity"]
        msg.feed_forward_torque = payload["feed_forward_torque"]
        msg.torque = payload["torque"]
        msg.stiffness = payload["stiffness"]
        msg.damping = payload["damping"]
        self._override_pub.publish(msg)
        with self._lock:
            self._override_sent_count += 1

    def _release_failure(self):
        self._session_state, self._session_reason = "error", "override_release_failed"
        self._first_fault = self._first_fault or self._output.release_error

    def _publish_override_release(self):
        with self._lock:
            if not self._output.release():
                self._release_failure()

    def _maybe_publish_feedback(
        self, frame: dict, measured_fk: dict | None, now_ns: int, *, stale: bool
    ) -> dict | None:
        min_period_ns = int(1e9 / self._feedback_hz)
        with self._lock:
            if self._last_feedback_pub_ns and now_ns - self._last_feedback_pub_ns < min_period_ns:
                return self._last_feedback
            self._feedback_sequence += 1
            seq = self._feedback_sequence
            self._last_feedback_pub_ns = now_ns
            ik = copy.deepcopy(self._last_ik) if self._last_ik is not None else None
            requested = self._preview_targets if ik is not None else []
            state_str = self._session_state
            reason = self._session_reason
            mode = self._mode
            engaged = self._engaged
            live_auth = self._output.active
            op_id = self._operator_session_id
            mapping_epoch = self._mapping.epoch
            instance_id = self._bound_instance_id or canonical_instance(frame["instance_id"])

        stamp = self._solution_stamp if ik is not None else frame["received_monotonic_ns"]
        intent_age_ms = max(0, int((now_ns - stamp) // 1_000_000))
        # Match G1: retain requested hand markers, never substitute a failed solve.
        preview = ik is not None and not stale and measured_fk is not None and intent_age_ms < 300
        markers = [pos for pos, _ in requested.values() if all(abs(v) <= 4 for v in pos)] if preview else []
        vis = {
            "available": measured_fk is not None,
            "stale": bool(stale or measured_fk is None),
            "feedback_fresh": measured_fk is not None and not stale,
            "intent_age_ms": intent_age_ms,
            "measured": (
                [measured_fk[side]["chain_points"] for side in ("left", "right")]
                if measured_fk is not None else []
            ),
            "ik": (
                [ik[side].chain_points for side in ("left", "right")]
                if preview and ik["left"].reachable and ik["right"].reachable
                else []
            ),
            "targets": markers,
            "torso": measured_fk["torso"] if measured_fk is not None else [],
            "shoulder_height": measured_fk["shoulder_height"] if measured_fk is not None else 0.0,
        }

        if not preview:
            alignment = {"state": "unavailable", "ready": False}
        else:
            both_reachable = ik["left"].reachable and ik["right"].reachable
            # G1 displays measured-to-target alignment independently of IK residual.
            errors = {}
            for side, result in ik.items():
                pos, quat = (result.tip_position, result.tip_orientation_xyzw) if both_reachable else requested[side]
                measured = measured_fk[side]
                dot = abs(float(np.dot(measured["orientation_xyzw"], quat)))
                errors[side] = {
                    "position_error_m": math.dist(measured["position"], pos),
                    "orientation_error_rad": 2 * math.acos(min(1., dot)),
                    "position_tolerance_m": ALIGN_POS_TOL_M,
                    "orientation_tolerance_rad": ALIGN_ROT_TOL_RAD,
                }
            ready = both_reachable and all(
                e["position_error_m"] <= ALIGN_POS_TOL_M and e["orientation_error_rad"] <= ALIGN_ROT_TOL_RAD
                for e in errors.values()
            )
            alignment = {
                "state": "unreachable" if not both_reachable else "ready" if ready else "unaligned",
                "ready": ready, **errors,
            }

        feedback = {
            "schema": FEEDBACK_SCHEMA,
            "instance_id": instance_id,
            "control_instance_id": self._instance_id,
            "server_epoch": self._server_epoch,
            "sequence": seq,
            "emitted_monotonic_ns": now_ns,
            "clock_id": self._clock_id,
            "source_sequence": int(frame["sequence"]),
            "connection_epoch": int(frame["connection_epoch"]),
            "space_epoch": int(frame["space_epoch"]),
            "operator_session_id": op_id,
            "mapping_epoch": mapping_epoch,
            "state": state_str,
            "reason": reason,
            "capabilities": list(self.CAPABILITIES),
            "execution": {
                "armed": mode == "live",
                "started": bool(engaged or live_auth),
                "mode": mode,
            },
            "receipts": [],
            "visualization": vis,
            "alignment": alignment,
        }
        with self._lock:
            self._last_feedback = feedback

        if self._feedback_sink is not None:
            self._feedback_sink(feedback)
        elif self._fastdds_bridge is not None:
            self._fastdds_bridge.publish_state(
                json.dumps(feedback, allow_nan=False, separators=(",", ":"))
            )
        elif self._state_pub is not None and self._string_msg_type is not None:
            msg = self._string_msg_type()
            msg.data = json.dumps(feedback, allow_nan=False, separators=(",", ":"))
            self._state_pub.publish(msg)
        return feedback
