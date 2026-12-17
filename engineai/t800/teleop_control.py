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

Design note on ``common/control.ControlSink``:
  * ``ControlSink`` implements the ``motus.control/1`` streaming actuator
    contract, whereas PICO teleoperation speaks ``common/teleop_contract.py``
    (``motus.teleop.command/1`` + ``motus.teleop.feedback/1``, including source
    locking, ``X+A``/``Grip``/``Y+B`` operator gestures, and 30 Hz AR skeleton
    feedback). Keeping the teleop session and joint override path here matches
    the merged ``unitree/g1/teleop_control.py`` architecture.
"""

from __future__ import annotations

import copy
import ipaddress
import json
import math
import multiprocessing
import queue
import os
import secrets
import threading
import time
import xml.etree.ElementTree as ET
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

from control import T800_JOINT_NAMES, T800_JOINT_POSITION_LIMITS, action_schema, validate_joint_positions
from teleop_kinematics import (
    DUAL_ARM_INDICES,
    TORSO_JOINT_INDEX,
    IKResult,
    RelativeMapping,
    T800ArmKinematics,
)

# Official T800 dual-arm gains (J13..J17 left arm, J18..J22 right arm),
# [vendor_baseline] aligned with config.yaml motion_recorder playback_stiffness[1:11].
DEFAULT_ARM_STIFFNESS = (30.0, 30.0, 15.0, 30.0, 15.0, 40.0, 40.0, 20.0, 40.0, 20.0)
DEFAULT_ARM_DAMPING = (1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0)
# [estimated] Non-zero floor preventing zero-stiffness / zero-damping live override
# (kp=0 with weight=1.0 would drop arm holding torque under gravity).
MIN_ARM_STIFFNESS = 5.0
MIN_ARM_DAMPING = 0.1

# Threshold provenance:
#   - [contract] HOLD_CONFIRM_NS: 1.0 s hold for X+A calibration and Y+B release.
#   - [estimated] MAX_JOINT_FEEDBACK_AGE_S: 200 ms joint feedback freshness (aligned with G1 PR #330).
#   - [contract] JOINT_GAP_FAULT_NS: 300 ms gap ceiling aligned with MAX_INPUT_AGE_NS;
#     retains only the baseline during a brief gap and never extends output validity.
#   - [estimated] ALIGN_POS_TOL_M / ALIGN_ROT_TOL_RAD: AR visual alignment cue only
#     (does not relax joint limits or safety holds).
HOLD_CONFIRM_NS = 1_000_000_000
MAX_JOINT_FEEDBACK_AGE_S = 0.2
JOINT_GAP_FAULT_NS = 300_000_000
ARM_BOUNDS = np.array([T800_JOINT_POSITION_LIMITS[i] for i in DUAL_ARM_INDICES])
ALIGN_POS_TOL_M = 0.04
ALIGN_ROT_TOL_RAD = 0.25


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


def _validate_gain_vector(values, name: str, size: int = 10, *, lower: float = MIN_ARM_DAMPING) -> list[float]:
    if not isinstance(values, (list, tuple)) or len(values) != size:
        raise ValueError(f"invalid_{name}")
    out = []
    for item in values:
        out.append(_positive_finite(item, name, lower=lower, upper=1000.0, inclusive_lower=True))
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


def _operator_controls(frame):
    left, right = frame["left"]["grip"] >= .5, frame["right"]["grip"] >= .5
    confirm = _button_pressed(frame, "left", "x") and _button_pressed(frame, "right", "a")
    reset = _button_pressed(frame, "left", "y") and _button_pressed(frame, "right", "b")
    released = not (left or right)
    combo = None
    if confirm or reset:
        combo = "confirm" if confirm else "reset"
        if not released or (confirm and reset):
            combo = "conflict"
    return left and right, combo


DEFAULT_FASTDDS_PROFILE = "/opt/phanthy-motus/dds-local.xml"


def _local_dds_profile(path):
    """Match pico/4ultra's loopback transport contract before creating any DDS entities."""
    try:
        root = ET.parse(path).getroot()
    except (OSError, ET.ParseError, ValueError):
        return False
    for element in root.iter():
        element.tag = element.tag.split("}")[-1]
    defaults = root.findall(".//participant[@is_default_profile='true']")
    if len(defaults) != 1 or (defaults[0].findtext("rtps/useBuiltinTransports") or "").strip().lower() != "false":
        return False
    transports = {}
    for descriptor in root.findall(".//transport_descriptor"):
        tid = (descriptor.findtext("transport_id") or "").strip()
        if not tid or tid in transports:
            return False
        transports[tid] = descriptor
    ids = [(node.text or "").strip() for node in defaults[0].findall("rtps/userTransports/transport_id")]
    if not ids or any(not tid or tid not in transports for tid in ids):
        return False
    for tid in ids:
        transport = transports[tid]
        if (transport.findtext("type") or "").strip() != "UDPv4":
            return False
        addrs = [(node.text or "").strip() for node in transport.findall("interfaceWhiteList/*")]
        if not addrs:
            return False
        try:
            if not all(ipaddress.ip_address(addr).is_loopback for addr in addrs):
                return False
        except ValueError:
            return False
    return True


def _fastdds_bridge_worker(profile_path: str, domain_id: int, conn, feedback) -> None:
    """Isolated Domain-42 FastDDS bridge child process for PICO teleop interop.

    T800's main driver process uses CycloneDDS on eth1 (domain 69), whereas
    ``pico/4ultra`` uses FastDDS with the host loopback profile on domain 42.
    Running the domain-42 pub/sub in a spawned child lets both RMWs coexist
    cleanly without cross-contamination.
    """
    from common import logsafe
    logsafe.install(check_fd=False)
    if domain_id != 42 or not _local_dds_profile(profile_path):
        raise RuntimeError("teleop_bridge_unavailable")

    os.environ["RMW_IMPLEMENTATION"] = "rmw_fastrtps_cpp"
    os.environ["ROS_DOMAIN_ID"] = str(int(domain_id))
    os.environ["FASTRTPS_DEFAULT_PROFILES_FILE"] = profile_path
    os.environ["FASTDDS_DEFAULT_PROFILES_FILE"] = profile_path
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

    @property
    def running(self):
        return bool(self._proc and self._proc.is_alive() and self._reader and self._reader.is_alive())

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


def _solve_pair(model, job):
    (targets, seed, yaw, weight), deadline_ns = job
    started = time.monotonic_ns()
    try:
        pair = tuple(
            model.solve_arm_ik(side, *targets[side], seed[start:start+5],
                               torso_yaw=yaw, orientation_weight=weight, deadline_ns=deadline_ns)
            for side, start in (("left", 0), ("right", 5))
        )
    except Exception as exc:
        pair = str(exc)
    finished = time.monotonic_ns()
    return ("ik_timeout" if finished >= deadline_ns else pair), started, finished


def _ik_worker(conn, model):
    from common import logsafe
    logsafe.install(check_fd=False)
    # No ROS handles or execution authority in the numerical child.
    try:
        while True:
            request = conn.recv()
            if request is None:
                return
            conn.send(_solve_pair(model, request))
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
        self.timing = None
        if asynchronous:
            ctx = multiprocessing.get_context("spawn")
            self.conn, child = ctx.Pipe()
            self.proc = ctx.Process(target=_ik_worker, args=(child, model),
                                    name="t800-ik", daemon=True)
            self.proc.start()
            child.close()

    def _complete(self, job, reply):
        key, stamp, targets, submitted, input_age = job
        pair, started, finished = reply
        self.timing = {
            "sequence": key[-1],
            "input_age_at_submit_ms": round(input_age / 1e6, 2),
            "queue_ms": round((started - submitted) / 1e6, 2),
            "solve_ms": round((finished - started) / 1e6, 2),
            "pickup_ms": round((time.monotonic_ns() - finished) / 1e6, 2),
        }
        self.result = (key, stamp, targets, pair)

    def update(self, key, stamp, request, clock):
        if self.conn is not None and self.busy and self.conn.poll():
            done = self.busy
            self.busy = None
            reply = self.conn.recv()
            if done[0][:-1] == key[:-1]:
                self._complete(done, reply)
        if not self.busy and key != self.last_key:
            # Translate the remaining source-frame budget to the worker clock.
            # Neither a late dispatch nor the second arm gets another 300 ms.
            submitted = time.monotonic_ns()
            input_age = clock() - stamp
            job = (key, stamp, request[0], submitted, input_age)
            packet = (request, submitted + MAX_INPUT_AGE_NS - input_age)
            if self.conn is None:
                self._complete(job, _solve_pair(self.model, packet))
            else:
                self.conn.send(packet)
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
        # [estimated] conservative default joint speed limit (rad/s)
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
        self._button_since: dict[str, int | None] = {}

        # Control state
        self._session_state = "idle"
        self._session_reason: str | None = None
        self._ready_after_release = False
        self._engaged = False
        self._live_authority = False
        self._release_failed = False
        self._last_error: str | None = None
        self._commanded_arms: np.ndarray | None = None
        self._release_start_ns: int | None = None
        self._ik_timeout_ms = None
        self._ik_timeout_count = 0
        self._last_timeout = self._ik_timing = None
        self._joint_gap_deadline = None
        self._joint_gap_count = 0
        self._regrip_after_ns = 0
        self._blend_start_ns: int = 0
        self._override_weight: float = 0.0
        self._preview_targets = []
        self._last_ik: dict[str, IKResult] | None = None
        self._last_feedback: dict | None = None
        self._feedback_sequence: int = 0
        self._last_feedback_pub_ns: int = 0
        self._last_override_pub_ns: int = 0
        self._received_count: int = 0
        self._rejected_count: int = 0
        self._override_sent_count: int = 0

        # ROS handles (None in ROS-free unit tests)
        self._robot_node = None
        self._fastdds_bridge: _FastDdsTeleopBridge | None = None
        self._override_pub = None
        self._override_msg_type = None
        self._ros_initialized = False

        # Optional test hooks for ROS-free verification
        self._override_sink: Callable[[dict], None] | None = None
        self._feedback_sink: Callable[[dict], None] | None = None

    def _apply_initial_config(self, cfg: dict) -> None:
        mode = str(cfg.get("mode", "shadow")).strip().lower()
        if mode not in ("shadow", "live"):
            raise ValueError(f"invalid_mode: {mode!r}")
        self._mode = mode
        self._position_scale = _positive_finite(
            cfg.get("position_scale", 1.0), "position_scale", lower=0.1, upper=1.0, inclusive_lower=True
        )
        self._max_joint_speed_rad_s = _positive_finite(
            cfg.get("max_joint_speed_rad_s", 1.0), "max_joint_speed_rad_s", lower=0.1, upper=5.0, inclusive_lower=True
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
            self._arm_stiffness = _validate_gain_vector(
                cfg["arm_stiffness"], "arm_stiffness", lower=MIN_ARM_STIFFNESS
            )
        if "arm_damping" in cfg:
            self._arm_damping = _validate_gain_vector(
                cfg["arm_damping"], "arm_damping", lower=MIN_ARM_DAMPING
            )

    # ── Plugin registration & tool schema ─────────────────────────────────────

    def set_interrupt_group(self, group) -> None:
        self._interrupt_group = group

    def _bridge_available(self) -> bool:
        return self._ros2 is None or (self._fastdds_bridge is not None and self._fastdds_bridge.running)

    @property
    def admission_lock(self):
        return self._session_lock

    @staticmethod
    def needs_exclusive_output(action: str, args: dict) -> bool:
        # Only start/config can reserve motion. Admission is checked inside the session lock.
        return action == "start" or (action == "config" and str(args.get("mode")).strip().lower() == "live")

    def output_reserved(self) -> bool:
        # Reserve before the first grip, including pauses between commands.
        with self._lock:
            return (self._started and self._mode == "live") or self._live_authority or self._release_failed

    def motion_active(self) -> bool:
        with self._lock:
            return self._live_authority or self._release_failed

    def get_tool(self) -> dict:
        schema = action_schema(
            {
                "info": ([], "查询 T800 双臂遥操状态与配置"),
                "status": ([], "查询 T800 双臂遥操实时状态"),
                "start": (["input_topic"], "启动 T800 双臂遥操会话（需连接 teleop_device）"),
                "stop": ([], "停止遥操并立即释放手臂覆盖控制权"),
                "config": (
                    ["mode", "position_scale", "max_joint_speed_rad_s", "arm_stiffness", "arm_damping"],
                    "配置影子预览/真机模式、位移缩放、最大关节角速度与双臂刚度阻尼",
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
                    "description": "人手相对位移缩放比例 [0.1, 1.0]",
                },
                "max_joint_speed_rad_s": {
                    "type": "number",
                    "minimum": 0.1,
                    "maximum": 5.0,
                    "default": self._max_joint_speed_rad_s,
                    "description": "双臂单关节最大角速度限制（rad/s）",
                },
                "arm_stiffness": {
                    "type": "array",
                    "items": {"type": "number", "minimum": MIN_ARM_STIFFNESS, "maximum": 1000.0},
                    "minItems": 10,
                    "maxItems": 10,
                    "default": list(self._arm_stiffness),
                    "description": "双臂 10 关节位置刚度 kp（J13..J22，N·m/rad，>=5.0，仅非 live 状态下可调整）",
                },
                "arm_damping": {
                    "type": "array",
                    "items": {"type": "number", "minimum": MIN_ARM_DAMPING, "maximum": 1000.0},
                    "minItems": 10,
                    "maxItems": 10,
                    "default": list(self._arm_damping),
                    "description": "双臂 10 关节速度阻尼 kd（J13..J22，N·m·s/rad，>=0.1，仅非 live 状态下可调整）",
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
                        "maximum": 5.0,
                        "default": self._max_joint_speed_rad_s,
                        "scope": "instance",
                        "title": "最大关节角速度（rad/s）",
                    },
                    "arm_stiffness": {
                        "type": "array",
                        "items": {"type": "number", "minimum": MIN_ARM_STIFFNESS, "maximum": 1000.0},
                        "minItems": 10,
                        "maxItems": 10,
                        "default": list(self._arm_stiffness),
                        "scope": "instance",
                        "title": "双臂位置刚度 kp（J13..J22）",
                    },
                    "arm_damping": {
                        "type": "array",
                        "items": {"type": "number", "minimum": MIN_ARM_DAMPING, "maximum": 1000.0},
                        "minItems": 10,
                        "maxItems": 10,
                        "default": list(self._arm_damping),
                        "scope": "instance",
                        "title": "双臂速度阻尼 kd（J13..J22）",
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
        """Bundle startup: initialize ROS handles lazily; stays idle until canvas start.

        If the FastDDS loopback profile is absent or invalid, stay registered in
        an unavailable state instead of raising so the remaining T800 cards keep
        ``GET /health`` healthy (200). ``dispatch("start", ...)`` and switching
        to ``mode="live"`` still fail closed with ``teleop_bridge_unavailable``.
        """
        if self._ros2 is None or self._ros_initialized:
            return
        profile = DEFAULT_FASTDDS_PROFILE
        domain = int((self._config.get("ros") or {}).get("core_domain_id", 42))
        if domain != 42 or not _local_dds_profile(profile):
            with self._lock:
                self._last_error = "teleop_bridge_unavailable"
                self._session_reason = "teleop_bridge_unavailable"
            return
        from interface_protocol.msg import JointOverrideCommand
        from rclpy.node import Node
        from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

        override_qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            durability=DurabilityPolicy.VOLATILE,
        )
        self._override_msg_type = JointOverrideCommand
        self._robot_node = Node("t800_teleop_robot", context=self._ros2.ctx_robot)
        override_topic = self._config["topics"]["joint_override"]
        self._override_pub = self._robot_node.create_publisher(
            JointOverrideCommand, override_topic, override_qos
        )
        self._ros2.executor_robot.add_node(self._robot_node)

        self._fastdds_bridge = _FastDdsTeleopBridge(profile, domain, self._on_raw_command_str)
        self._fastdds_bridge.start()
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
                "bridge_available": self._bridge_available(),
                "position_scale": self._position_scale,
                "max_joint_speed_rad_s": self._max_joint_speed_rad_s,
                "arm_stiffness": list(self._arm_stiffness),
                "arm_damping": list(self._arm_damping),
                "live_authority": self._live_authority,
                "engaged": self._engaged,
                "calibrated": self._mapping.anchor is not None,
                "mapping_epoch": self._mapping.epoch,
                "bound_instance_id": self._bound_instance_id,
                "bound_device_id": self._bound_device_id,
                "received_count": self._received_count,
                "rejected_count": self._rejected_count,
                "override_sent_count": self._override_sent_count,
                "release_failed": self._release_failed,
                "last_error": self._last_error,
                "ik_timeout_ms": self._ik_timeout_ms,
                "ik_timeout_count": self._ik_timeout_count,
                "last_ik_timeout": self._last_timeout,
                "last_ik_timing": self._ik_timing,
                "joint_gap_count": self._joint_gap_count,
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
            if self._release_failed:
                return {**self.info(), "state": "error", "code": "override_release_failed"}
            if not self._bridge_available():
                return {**self.info(), "state": "error", "code": "teleop_bridge_unavailable"}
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
            self._live_authority = False
            self._override_weight = 0.0
            self._commanded_arms = None
            self._release_start_ns = None
            self._ik_timeout_ms = None
            self._ik_timeout_count = self._joint_gap_count = 0
            self._regrip_after_ns = 0
            self._last_timeout = self._ik_timing = self._joint_gap_deadline = None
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
            self._session_start_ns = self._clock()
            self._started = True
            self._closed = threading.Event()
            if self._auto_loop:
                self._thread = threading.Thread(
                    target=self._loop, args=(self._closed,), name="t800-teleop-control", daemon=True
                )
                self._thread.start()
        return self.info()

    def _stop_session(self, *, reason: str) -> dict:
        with self._session_lock:
            return self._shutdown_session(reason)

    def _shutdown_session(self, reason):
        self._closed.set()
        with self._tick_lock, self._lock:
            was_live = self._live_authority or self._override_weight > 0.0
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
            thread = self._thread
            solver, self._solver = self._solver, None

        if was_live or self._release_failed:
            self._publish_override_release()
        if thread is not None and thread is not threading.current_thread() and thread.is_alive():
            thread.join(timeout=1.5)
        if solver is not None:
            solver.close()

        return self.info()

    def _configure(self, args: dict) -> dict:
        with self._lock:
            new_mode = self._mode
            new_scale = self._position_scale
            new_speed = self._max_joint_speed_rad_s
            new_stiffness = self._arm_stiffness
            new_damping = self._arm_damping
            gains_changed = False

            try:
                if "mode" in args and args["mode"] is not None:
                    candidate_mode = str(args["mode"]).strip().lower()
                    if candidate_mode not in ("shadow", "live"):
                        raise ValueError("invalid_mode")
                    new_mode = candidate_mode
                if "position_scale" in args and args["position_scale"] is not None:
                    new_scale = _positive_finite(
                        args["position_scale"], "position_scale", lower=0.1, upper=1.0, inclusive_lower=True
                    )
                if "max_joint_speed_rad_s" in args and args["max_joint_speed_rad_s"] is not None:
                    new_speed = _positive_finite(
                        args["max_joint_speed_rad_s"], "max_joint_speed_rad_s", lower=0.1, upper=5.0, inclusive_lower=True
                    )
                if "arm_stiffness" in args and args["arm_stiffness"] is not None:
                    new_stiffness = _validate_gain_vector(
                        args["arm_stiffness"], "arm_stiffness", lower=MIN_ARM_STIFFNESS
                    )
                    gains_changed = gains_changed or (new_stiffness != self._arm_stiffness)
                if "arm_damping" in args and args["arm_damping"] is not None:
                    new_damping = _validate_gain_vector(
                        args["arm_damping"], "arm_damping", lower=MIN_ARM_DAMPING
                    )
                    gains_changed = gains_changed or (new_damping != self._arm_damping)
            except ValueError as exc:
                return {"state": "error", "code": str(exc), "error": f"无效配置参数：{exc}"}

            if gains_changed and (self._live_authority or (self._started and self._mode == "live")):
                return {
                    **self.info(),
                    "state": "error",
                    "code": "gains_locked_while_live",
                    "error": "live 模式下禁止热修改双臂刚度/阻尼，请先停止或切回 shadow 模式",
                }

            if new_mode == "live" and not self._bridge_available():
                return {**self.info(), "state": "error", "code": "teleop_bridge_unavailable"}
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
            need_release = new_mode == "shadow" and (self._live_authority or self._override_weight > 0.0)
            if new_mode != self._mode or new_scale != self._position_scale:
                self._generation += 1
                self._last_ik = None
                self._ready_after_release = True
            if new_mode != self._mode:
                self._joint_gap_deadline = None
                self._mapping.clear()
                self._commanded_arms = None
                self._engaged = False
                self._button_since.clear()
                self._operator_session_id = None
                self._session_reason = "waiting_baseline_confirmation"
            self._mode = new_mode
            self._position_scale = new_scale
            self._mapping.set_scale(new_scale)
            self._max_joint_speed_rad_s = new_speed
            self._arm_stiffness = list(new_stiffness)
            self._arm_damping = list(new_damping)
            if need_release:
                self._engaged = False
                self._session_state = "hold" if self._started else "idle"
                self._session_reason = "switched_to_shadow"

        if need_release:
            self._publish_override_release()

        return self.info()

    # ── Robot state & live admission helpers ──────────────────────────────────

    def _read_robot_joints(self) -> tuple[list[float] | None, str | None, float | None]:
        """Only complete, finite samples can report a recoverable age."""
        if self._state is None:
            return None, "robot state plugin unavailable", None
        snap = self._state.dispatch("joints", {})
        age = snap.get("age_sec")
        if snap.get("stale", True) or type(age) not in (int, float) or not math.isfinite(age) or age < 0:
            return None, "joint_state_stale", None
        # Use the same sample for age and positions. The driver's convenience
        # array retains old values when a packet has fewer than 25 joints.
        rows = snap.get("joints") or []
        if len(rows) != len(T800_JOINT_NAMES) or any(row.get("idx") != i for i, row in enumerate(rows)):
            return None, "joint_state_incomplete", None
        positions = [float(row["q"]) for row in rows]
        if not all(map(math.isfinite, positions)):
            return None, "joint_state_non_finite", None
        if age > MAX_JOINT_FEEDBACK_AGE_S:
            return None, "joint_state_stale", age
        return positions, None, age

    def _check_live_admission(self) -> str | None:
        _, joint_err, _ = self._read_robot_joints()
        if joint_err is not None:
            return f"无法进入 live 遥操：{joint_err}"
        return self._check_live_health()

    def _check_live_health(self) -> str | None:
        motion = self._state.dispatch("motion_state", {})
        if motion.get("stale", True):
            return "motion_state_stale"
        if motion.get("current_motion_task") != "lower_body_balance":
            return "lower_body_balance_required"
        if not self._bridge_available():
            return "teleop_bridge_unavailable"
        if self._interrupt_group is None:
            return "motion_interrupt_group_required"
        blockers = self._interrupt_group.blocking_outputs(exclude=(self.PREFIX, "speaker"))
        if blockers:
            return "motion_busy:" + ",".join(blockers)
        motor = self._state.dispatch("motor_health", {})
        if motor.get("stale", True):
            return "motor_health_stale"
        for field, expected in (("offline", 0), ("enabled", 1), ("error_code", 0)):
            values = motor.get(field) or []
            if len(values) != len(T800_JOINT_NAMES):
                return "motor_health_incomplete:" + field
            for idx in DUAL_ARM_INDICES:
                if values[idx] != expected:
                    return f"J{idx:02d}:{field}={values[idx]}"
        return None

    def _live_joints(self) -> list[float] | None:
        """Only a short gap in otherwise valid feedback may preserve calibration."""
        now = self._clock()
        joints, error, age = self._read_robot_joints()
        problem = self._check_live_health()
        with self._lock:
            if self._mode != "live" or self._closed.is_set():
                return None
            deadline = self._joint_gap_deadline
            if problem or (deadline is not None and now >= deadline):
                self._fault("live_admission_lost", problem or "joint_state_stale")
                return None
            if error:
                if (age is None or age * 1e9 >= JOINT_GAP_FAULT_NS
                        or self._release_start_ns is not None):
                    self._fault("live_admission_lost", error)
                    return None
                if deadline is None:
                    # Count from the last sample, never from the detection tick.
                    self._joint_gap_deadline = now - int(age * 1e9) + JOINT_GAP_FAULT_NS
                    self._joint_gap_count += 1
                    self._generation += 1
                    self._engaged = False
                    self._ready_after_release = True
                    self._last_ik = self._commanded_arms = None
                    self._button_since.clear()
                    self._session_state, self._session_reason = "hold", error
                    if self._live_authority:
                        self._publish_override_release()
                return None
            if deadline is not None:
                self._joint_gap_deadline = None
                # Require a new, released input after feedback has recovered.
                self._regrip_after_ns = self._clock()
                self._session_state, self._session_reason = "hold", "release_buttons_then_regrip"
                return None
            return joints

    # ── PICO input admission ──────────────────────────────────────────────────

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
            session = self._solver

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
            if session is not self._solver or frame["received_monotonic_ns"] < self._session_start_ns:
                return False
            if self._bound_instance_id and canonical_instance(frame["instance_id"]) != self._bound_instance_id:
                raise ValueError("input_binding_mismatch")
            if self._bound_device_id is not None and frame["device_id"] != self._bound_device_id:
                raise ValueError("device_binding_mismatch")
            old = self._input_identity
            if old is not None and (identity[1] < old[1] or identity[2] < old[2]):
                raise ValueError("old_input_generation")
            if old == identity:
                if frame["sequence"] <= self._input_sequence:
                    return False
                if frame["received_monotonic_ns"] < self._latest_frame["received_monotonic_ns"]:
                    return False

            if self._bound_instance_id is None:
                self._bound_instance_id = canonical_instance(frame["instance_id"])
                self._bound_device_id = frame["device_id"]

            if old is not None and old != identity:
                self._input_pause = "input_generation_changed"
                # Reconnect or tracking-space reset: require fresh X+A baseline confirmation.
                self._mapping.clear()
                self._last_ik = None
                self._button_since.clear()
                self._engaged = False
                self._ready_after_release = False
                self._session_state = "ready"
                self._session_reason = "waiting_baseline_confirmation"

            self._input_identity = identity
            self._input_sequence = frame["sequence"]
            # G1 #330: coalesce poses, but retain every interruption between ticks.
            previous = self._latest_frame
            held, combo = _operator_controls(frame)
            stamp = frame["received_monotonic_ns"]
            gap = previous and stamp - previous["received_monotonic_ns"] > MAX_INPUT_AGE_NS
            tracked = all(frame[k]["tracked"] for k in ("head_reference", "left", "right"))
            if gap or not tracked:
                self._input_pause = "input_stale" if gap else "tracking_lost"
            elif previous and _operator_controls(previous)[0] and (not held or combo):
                self._input_pause = self._input_pause or "operator_pause"
            if combo not in self._button_since or gap or not tracked:
                self._button_since.clear()
            if tracked and combo in ("confirm", "reset"):
                self._button_since.setdefault(combo, stamp)
            if self._input_pause:
                self._generation += 1
            self._latest_frame = frame
            self._received_count += 1
            return True

    # ── Control & feedback loop ───────────────────────────────────────────────

    def _loop(self, closed) -> None:
        period_s = 1.0 / self._rate_hz
        deadline = time.perf_counter()
        while not closed.is_set():
            self.step(closed)
            # Schedule against the monotonic clock, skipping missed slots.
            # Windows Event.wait can round a 10 ms tick up to ~16 ms.
            deadline += period_s
            now = time.perf_counter()
            if deadline < now:
                deadline += (1 + int((now - deadline) / period_s)) * period_s
            closed.wait(max(0., deadline - now))

    def step(self, closed=None) -> dict | None:
        with self._tick_lock:
            if closed is not None and closed.is_set():
                return None
            try:
                return self._tick()
            except Exception as exc:
                self._fault("control_error", str(exc))
                return None

    def _fault(self, reason, detail):
        with self._lock:
            self._joint_gap_deadline = None
            self._last_error = detail
            self._engaged = False
            self._ready_after_release = True
            self._generation += 1
            self._mapping.clear()
            self._last_ik = None
            self._button_since.clear()
            self._session_state, self._session_reason = "hold", reason
            if self._live_authority or (reason == "control_error" and self._mode == "live"):
                self._publish_override_release()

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
            was_live = self._live_authority
            monitor_live = was_live or self._joint_gap_deadline is not None or self._mapping.anchor is not None

        if self._release_failed or self._closed.is_set():
            return None
        if mode == "live" and monitor_live:
            q_25 = self._live_joints()
            if q_25 is None:
                return self._maybe_publish_feedback(frame, None, now_ns, stale=True) if frame else None
        else:
            q_25, joint_err, _ = self._read_robot_joints()
        measured_fk = self._kinematics.fk_dual_arm(q_25) if q_25 is not None else None
        if mode == "live" and self._release_start_ns is not None:
            self._advance_release(now_ns)
            return self._maybe_publish_feedback(frame, measured_fk, now_ns, stale=False)

        if frame is None:
            with self._lock:
                self._session_state = "ready"
                self._session_reason = "waiting_pico_input"
            return None

        # Check input staleness and tracking validity.
        age_ns = now_ns - int(frame["received_monotonic_ns"])
        stale = age_ns < 0 or age_ns > MAX_INPUT_AGE_NS
        tracked = all(bool(frame[k]["tracked"]) for k in ("head_reference", "left", "right"))

        both_gripped, combo = _operator_controls(frame)
        if stale or not tracked:
            pause = "input_stale" if stale else "tracking_lost"
        if pause == "operator_pause" and not both_gripped:
            # An observed release is already the first half of a new grip.
            # A release hidden between ticks must instead wait for a new edge.
            if not was_engaged or combo:
                pause = None
        if pause or combo == "conflict":
            with self._lock:
                self._generation += 1
                self._ready_after_release = both_gripped or pause != "operator_pause"
                self._last_ik = None
                self._button_since.clear()
            self._enter_hold(pause or "release_buttons_then_regrip", q_25=q_25, now_ns=now_ns)
            return self._maybe_publish_feedback(frame, measured_fk, now_ns, stale=stale or not tracked)

        if combo:
            with self._lock:
                if generation != self._generation or self._closed.is_set():
                    return None
                since = self._button_since.get(combo)
                if since is not None and frame["received_monotonic_ns"] - since >= HOLD_CONFIRM_NS:
                    # One event per continuous press, even if multiple ticks see the same frame.
                    self._button_since[combo] = None
                    if combo == "reset":
                        self._relinquish_authority(now_ns)
                    elif measured_fk is None:
                        self._session_state, self._session_reason = "hold", joint_err
                    else:
                        self._confirm_baseline(frame, measured_fk, q_25)
                elif since is not None and (combo == "reset" or was_live or was_engaged):
                    self._enter_hold(f"holding_{combo}_combo", q_25=q_25, now_ns=now_ns)
            return self._maybe_publish_feedback(frame, measured_fk, now_ns, stale=False)

        # G1 #330: either grip can break the hold. Only a fresh double grip resumes.
        if not both_gripped and frame["received_monotonic_ns"] > self._regrip_after_ns:
            with self._lock:
                self._ready_after_release = False
                if self._session_reason == "release_buttons_then_regrip":
                    self._session_reason = "regrip_required"

        # Wait for X+A before mapping either hand.
        with self._lock:
            calibrated = self._mapping.anchor is not None
        if not calibrated:
            with self._lock:
                self._session_state = "ready"
                self._session_reason = "waiting_baseline_confirmation"
            return self._maybe_publish_feedback(frame, measured_fk, now_ns, stale=False)

        # Solve preview/target dual-arm IK continuously once calibrated.
        if q_25 is None:
            self._enter_hold(joint_err or "joint_state_unavailable", q_25=None, now_ns=now_ns)
            return self._maybe_publish_feedback(frame, measured_fk, now_ns, stale=False)

        torso_yaw = float(q_25[TORSO_JOINT_INDEX])
        targets = self._mapping.targets(frame)
        with self._lock:
            seed_all = (
                self._commanded_arms.copy()
                if self._commanded_arms is not None
                else np.array([q_25[i] for i in DUAL_ARM_INDICES], dtype=np.float64)
            )
            ori_w = self._orientation_weight

        # As in G1, do not reuse a preview for execution or carry a solve
        # across a grip edge, calibration, mode switch or tracking gap.
        key = (generation, self._input_identity, self._mapping.epoch, mode,
               self._position_scale, both_gripped, frame["sequence"])
        prior = self._solver.result
        result = self._solver.update(key, frame["received_monotonic_ns"],
                                     (targets, seed_all, torso_yaw, ori_w), self._clock)
        self._ik_timing = self._solver.timing
        now_ns = self._clock()
        # Servo ticks may outnumber solves. Reuse only an unexpired result
        # from this grip and calibration. Never refresh its original timestamp.
        pending = self._solver.busy
        if pending and pending[0][:-1] != key[:-1]:
            pending = None
        if result is prior and pending and result and now_ns - result[1] >= MAX_INPUT_AGE_NS:
            result = None
        waiting = result is None
        job = result or pending
        stamp = job[1] if job else None
        if stamp is not None and (not 0 <= now_ns - stamp < MAX_INPUT_AGE_NS
                                  or (result and result[3] == "ik_timeout")):
            self._expire_ik(job, now_ns, q_25, pending=waiting)
            return self._maybe_publish_feedback(frame, measured_fk, now_ns, stale=False)
        if waiting or isinstance(result[3], str):
            self._last_ik = None
            reason = "ik_pending"
            if not waiting:
                reason = "ik_failed"
                self._ready_after_release = True
            elif self._ready_after_release and self._session_reason:
                reason = self._session_reason
            self._enter_hold(reason, q_25=q_25, now_ns=now_ns)
            return self._maybe_publish_feedback(frame, measured_fk, now_ns, stale=False)
        _, self._solution_stamp, solved_targets, (ik_left, ik_right) = result
        with self._lock:
            if self._closed.is_set() or generation != self._generation:
                return None
            self._preview_targets = [solved_targets[side][0] for side in ("left", "right")]
            self._last_ik = {"left": ik_left, "right": ik_right}

        # As in G1, preview updates must not erase the reason for a hold.
        if not both_gripped or self._ready_after_release:
            if self._session_state == "hold" and self._ready_after_release:
                reason = self._session_reason
            else:
                reason = "release_buttons_then_regrip" if self._ready_after_release else "regrip_required"
            if was_live or was_engaged:
                self._enter_hold(reason, q_25=q_25, now_ns=now_ns)
            elif self._session_state != "hold" or not self._ready_after_release:
                with self._lock:
                    self._session_state, self._session_reason = "ready", reason
            return self._maybe_publish_feedback(frame, measured_fk, now_ns, stale=False)

        if mode == "shadow":
            with self._lock:
                self._engaged = True
                self._session_state = "active"
                self._session_reason = None
                self._commanded_arms = np.array(ik_left.q_arm + ik_right.q_arm, dtype=np.float64)
            return self._maybe_publish_feedback(frame, measured_fk, now_ns, stale=False)

        # Live mode: check admission every tick (fail closed if motion state left lower_body_balance).
        q_25 = self._live_joints()
        if q_25 is None:
            return self._maybe_publish_feedback(frame, measured_fk, now_ns, stale=True)

        # Never follow an unreachable solution hidden by the headset.
        # Require a new double grip before another engagement.
        if not (ik_left.reachable and ik_right.reachable):
            with self._lock:
                self._ready_after_release = True
            self._enter_hold("ik_target_unreachable", q_25=q_25, now_ns=now_ns)
            return self._maybe_publish_feedback(frame, measured_fk, now_ns, stale=False)

        target_arms = np.array(ik_left.q_arm + ik_right.q_arm, dtype=np.float64)
        with self._lock:
            if self._closed.is_set() or generation != self._generation:
                return None
            now_ns = self._clock()
            if not 0 <= now_ns - self._solution_stamp < MAX_INPUT_AGE_NS:
                self._expire_ik(result, now_ns, q_25, pending=False)
            else:
                self._emit_live_target(target_arms, q_25, now_ns, freshly_engaged=not was_engaged)
        return self._maybe_publish_feedback(frame, measured_fk, now_ns, stale=False)

    def _confirm_baseline(self, frame, measured_fk, q_25):
        # Recalibration ends the previous operator session, as in G1 _begin_locked.
        # T800 hands back through the same zero-weight release as canvas stop.
        self._generation += 1
        self._engaged = False
        self._ready_after_release = True
        self._last_ik = None
        if self._live_authority and not self._publish_override_release():
            self._mapping.clear()
            return
        self._mapping.calibrate(frame, measured_fk["poses"])
        self._operator_session_id = secrets.token_hex(12)
        self._commanded_arms = np.array([q_25[i] for i in DUAL_ARM_INDICES], dtype=np.float64)
        self._session_state, self._session_reason = "ready", "release_buttons_then_regrip"

    def _expire_ik(self, job, now_ns, q_25, *, pending):
        key, stamp = job[:2]
        with self._lock:
            # Count one expired request, even if several servo ticks see it.
            event = self._last_timeout
            if not event or (event["source_ns"], event["sequence"]) != (stamp, key[-1]):
                self._ik_timeout_count += 1
                self._ik_timeout_ms = (now_ns - stamp) // 1_000_000
                self._last_timeout = {
                    "sequence": key[-1], "source_ns": stamp, "age_ms": self._ik_timeout_ms,
                    "stage": "pending" if pending else "solver" if job[3] == "ik_timeout" else "result",
                    "timing": None if pending else self._ik_timing,
                }
            elif not pending and event["timing"] is None:
                # Late replies are diagnostic only. Keep the original detection age.
                self._last_timeout = {**event, "timing": self._ik_timing}
            self._last_ik = None
            self._ready_after_release = True
        self._enter_hold("ik_stale", q_25=q_25, now_ns=now_ns)

    def _emit_live_target(
        self, target_arms: np.ndarray, q_25: list[float], now_ns: int, *, freshly_engaged: bool
    ) -> None:
        measured_arms = np.array([q_25[i] for i in DUAL_ARM_INDICES], dtype=np.float64)
        with self._lock:
            if target_arms.shape != measured_arms.shape or not np.isfinite(target_arms).all():
                raise ValueError("invalid_ik_target")
            # T800 uses a 10-joint position/velocity override. Anchor once at
            # takeover, then integrate from the last successful command (G1 #330).
            previous = self._commanded_arms if self._live_authority else measured_arms
            if not self._live_authority and not np.all(
                (ARM_BOUNDS[:, 0] <= previous) & (previous <= ARM_BOUNDS[:, 1])
            ):
                # An out-of-range takeover reference cannot seed a safe first command.
                # Keep the mapping, but require a new grip before retrying.
                self._ready_after_release = True
                self._enter_hold("motion_envelope_exceeded", q_25=q_25, now_ns=now_ns)
                return
            if freshly_engaged or not self._live_authority:
                self._blend_start_ns = now_ns
            dt = max(0., min(.05, (now_ns - self._last_override_pub_ns) / 1e9))
            alpha = min(1., max(0., (now_ns - self._blend_start_ns) / (self._entry_blend_sec * 1e9)))
            smooth = alpha**3 * (10. + alpha * (-15. + 6. * alpha))
            target = np.clip(target_arms, ARM_BOUNDS[:, 0], ARM_BOUNDS[:, 1])
            max_step = self._max_joint_speed_rad_s * dt
            delta = np.clip(smooth * (target - previous), -max_step, max_step)
            next_arms = previous + delta
            vel = delta / dt if dt else np.zeros_like(delta)
            self._publish_override(next_arms.tolist(), vel.tolist(), weight=1.0)
            self._commanded_arms = next_arms
            self._override_weight = 1.0
            self._live_authority = True
            self._engaged = True
            self._session_state = "active"
            self._session_reason = None
            self._last_override_pub_ns = now_ns

    def _enter_hold(self, reason: str, *, q_25: list[float] | None, now_ns: int) -> None:
        with self._lock:
            self._engaged = False
            self._session_state = "hold"
            self._session_reason = reason
            live_active = self._live_authority
            mode = self._mode
        if live_active and mode == "live":
            if self._live_joints() is not None and q_25 is not None:
                self._hold_live_position(q_25, now_ns)

    def _hold_live_position(self, q_25: list[float], now_ns: int) -> None:
        with self._lock:
            hold_pos = (
                self._commanded_arms.tolist()
                if self._commanded_arms is not None
                else [float(q_25[i]) for i in DUAL_ARM_INDICES]
            )
            self._last_override_pub_ns = now_ns
        self._publish_override(hold_pos, [0.0] * len(DUAL_ARM_INDICES), weight=1.0)

    def _relinquish_authority(self, now_ns: int) -> None:
        with self._lock:
            self._engaged = False
            self._ready_after_release = False
            self._mapping.clear()
            self._operator_session_id = None
            self._last_ik = None
            self._generation += 1
            if self._live_authority:
                self._release_start_ns = now_ns
                self._session_state, self._session_reason = "hold", "releasing"
            else:
                self._session_state, self._session_reason = "ready", "authority_released"

    def _advance_release(self, now_ns):
        with self._lock:
            elapsed = (now_ns - self._release_start_ns) / 1e9
            if 0 <= elapsed < self._release_ramp_sec:
                self._publish_override(self._commanded_arms.tolist(), [0.] * len(DUAL_ARM_INDICES),
                                       weight=1. - elapsed / self._release_ramp_sec)
            elif self._publish_override_release():
                self._session_state, self._session_reason = "ready", "authority_released"

    def _publish_override(self, position: Sequence[float], velocity: Sequence[float], *, weight: float) -> None:
        if weight > 0:
            if self._closed.is_set():
                raise RuntimeError("teleop_session_closing")
            validate_joint_positions(list(DUAL_ARM_INDICES), list(position))
            if len(velocity) != len(DUAL_ARM_INDICES) or not all(
                math.isfinite(v) and abs(v) <= self._max_joint_speed_rad_s + 1e-12 for v in velocity
            ):
                raise ValueError("invalid_override_velocity")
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

    def _publish_override_release(self) -> bool:
        zeros = [0.0] * len(DUAL_ARM_INDICES)
        try:
            self._publish_override(zeros, zeros, weight=0.0)
        except Exception as exc:  # noqa: BLE001
            with self._lock:
                self._last_error = f"override release failed: {exc}"
                self._release_failed = True
                self._session_state, self._session_reason = "error", "override_release_failed"
            return False
        with self._lock:
            self._release_start_ns = None
            self._override_weight = 0.0
            self._live_authority = False
            self._release_failed = False
        return True

    # ── PICO AR feedback publication ──────────────────────────────────────────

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
            live_auth = self._live_authority
            op_id = self._operator_session_id
            mapping_epoch = self._mapping.epoch
            instance_id = self._bound_instance_id or canonical_instance(frame["instance_id"])

        stamp = self._solution_stamp if ik is not None else frame["received_monotonic_ns"]
        intent_age_ms = max(0, int((now_ns - stamp) // 1_000_000))
        # Match G1: retain requested hand markers, never substitute a failed solve.
        preview = ik is not None and not stale and measured_fk is not None and intent_age_ms < 300
        markers = [point for point in requested if all(abs(v) <= 4 for v in point)] if preview else []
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
            aligned = (
                both_reachable
                and ik["left"].position_error_m <= ALIGN_POS_TOL_M
                and ik["right"].position_error_m <= ALIGN_POS_TOL_M
            )
            align_state = (
                "unreachable" if not both_reachable
                else "active" if engaged
                else "ready" if aligned
                else "unaligned"
            )
            alignment = {
                "state": align_state,
                "ready": align_state == "ready",
                "left": {
                    "position_error_m": round(ik["left"].position_error_m, 4),
                    "orientation_error_rad": round(ik["left"].orientation_error_rad, 4),
                    "position_tolerance_m": ALIGN_POS_TOL_M,
                    "orientation_tolerance_rad": ALIGN_ROT_TOL_RAD,
                },
                "right": {
                    "position_error_m": round(ik["right"].position_error_m, 4),
                    "orientation_error_rad": round(ik["right"].orientation_error_rad, 4),
                    "position_tolerance_m": ALIGN_POS_TOL_M,
                    "orientation_tolerance_rad": ALIGN_ROT_TOL_RAD,
                },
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
        return feedback
