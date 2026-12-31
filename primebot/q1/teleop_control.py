"""PrimeBot Q1 PICO 4 Ultra dual-arm teleoperation card (`teleop_control`).

Consumes `/teleop/command` (`motus.teleop.command/1`) from the standard
`pico/4ultra` `teleop_device` card on Agent Core domain 42, solves 2x4-DOF
damped least-squares IK against Q1's kinematic model (`q1_v3.urdf`), publishes
30 Hz AR skeleton/alignment feedback on `/teleop/state`
(`motus.teleop.feedback/1`), and in `live` mode streams rate-limited upper-body
joint targets (`McCustomJointCommand`) in `BIPED_CUSTOM_UPPER` (1014) via
`VendorLink`.

Safety contract (aligned with merged G1 #330 and T800 PR #882 reviews):
  * Ships with `mode: "shadow"` by default — zero motor commands until an
    operator explicitly selects `mode: "live"` via `config` (never via `start`).
  * Live admission requires fresh 22-joint feedback (<= 200 ms), upper-body
    joints inside URDF bounds, standing bipedal mode (not fallen / not lifted),
    fresh motion telemetry (<= 300 ms), and no competing active locomotion or
    preset motion; re-checked again immediately after IK before issuing output.
  * Mode switches clear calibration, latest frame, and session timestamp so
    preview frames or anchors can never cross into live execution.
  * Locks onto the first admitted PICO `instance_id`/`device_id` for the
    duration of a session; rejects frames from other sources, pre-session
    frames, non-monotonic sequences, and frames older than 300 ms.
  * Standard PICO operator gestures:
      - `X+A` held 1.0 s (grips released): capture relative wrist anchor.
      - Both `Grip >= 0.5`: engage smooth following (0.4 s quintic entry blend,
        default max joint speed 1.0 rad/s).
      - Release either `Grip` / combo while gripped / tracking loss / >300 ms
        stall / unreachable target: hold immediately and require regrip.
      - `Y+B` held 1.0 s (grips released): release `BIPED_CUSTOM_UPPER` and
        relinquish dual-arm authority back to `BIPED_WALK_RUN`.
"""
from __future__ import annotations

import copy
import json
import math
import os
import secrets
from contextlib import contextmanager
import threading
import time
from pathlib import Path
from typing import Callable, Sequence

import numpy as np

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
    host_clock_id,
    operator_controls,
    positive_finite,
    unique_json_pairs,
    validate_input,
)
from teleop_input import admit_frame, check_loopback_profile, consume_operator_hold, track_operator_hold
from common.vendor_runtime import action_schema
from joints import JOINT_NAMES
from common.control import ControlSink, Verdict
from teleop_robot import ALLOWED_ENTRY_MODES
from waist import DAMPING, JOINT_FRESH_S, STIFFNESS

from teleop_kinematics import (
    DEFAULT_URDF_PATH,
    DUAL_ARM_INDICES,
    DUAL_ARM_JOINTS,
    UPPER_BODY_JOINTS,
    WAIST_INDICES,
    Q1ArmKinematics,
    RelativeMapping,
)

# Measured /aima/hal/joint/state: 18 Hz, largest gap 102 ms (waist.py). A lapse is not
# a dropped frame here: it ends live control, so use the waist's measured 0.3 s.
MAX_JOINT_FEEDBACK_AGE_S = JOINT_FRESH_S
MAX_MOTION_STATE_AGE_S = 0.3
MAX_TRAJECTORY_STEP_S = 0.05
MAX_CONFIGURED_JOINT_SPEED_RAD_S = 10.0
ALIGN_POS_TOL_M = 0.04
ALIGN_ROT_TOL_RAD = 0.25
DEFAULT_FASTDDS_PROFILE = "/opt/phanthy-motus/dds-local.xml"

DEFAULT_STIFFNESS = [STIFFNESS] * len(UPPER_BODY_JOINTS)
DEFAULT_DAMPING = [DAMPING] * len(UPPER_BODY_JOINTS)


def _validate_upper_body_bounds(q_22: Sequence[float], limits) -> str | None:
    """Validate the measured upper body against the same model used by IK."""
    for name, idx in zip(UPPER_BODY_JOINTS, WAIST_INDICES + DUAL_ARM_INDICES):
        low, high = limits[name]
        val = float(q_22[idx])
        if not math.isfinite(val) or not (low <= val <= high):
            return f"joint_out_of_bounds:{name}"
    return None


def make_joints_reader(joints_card) -> Callable[[], tuple[list[float] | None, str | None, float | None]]:
    """Read fresh 22-joint positions (rad) and sample age (s) from Q1's JointsCard.

    Validates BOTH local receive freshness AND the vendor header.stamp so a
    republished or DDS-backlogged historical joint message can never pass.
    """
    from joints import STAMP_MAX_FUTURE

    def _read():
        data = joints_card.dispatch("status", {})["data"]
        local_age = data.get("age_s")
        if local_age is None:
            return None, "joint_state_waiting", None
        # The status interface rounds receive age to milliseconds.
        local_age += 0.0005
        if local_age > MAX_JOINT_FEEDBACK_AGE_S:
            return None, "joint_state_stale", local_age
        if data.get("stale") or not data.get("stamp_valid", False):
            return None, data.get("error") or "joint_source_stamp_invalid", local_age
        stamp = data.get("stamp") or {}
        source_age = time.time() - (stamp.get("sec", 0) + stamp.get("nanosec", 0) / 1e9)
        if source_age < -STAMP_MAX_FUTURE:
            return None, "joint_source_stamp_future", local_age
        if source_age > MAX_JOINT_FEEDBACK_AGE_S:
            return None, "joint_source_stamp_stale", max(local_age, source_age)
        age = max(local_age, max(0.0, source_age))
        rows = data.get("joints") or []
        by_name = {row.get("name"): row.get("q") for row in rows if isinstance(row, dict)}
        if len(by_name) < len(JOINT_NAMES):
            return None, "joint_state_incomplete", age
        positions = []
        for name in JOINT_NAMES:
            val = by_name.get(name)
            if isinstance(val, bool) or not isinstance(val, (int, float)) or not math.isfinite(val):
                return None, "joint_state_non_finite", age
            positions.append(float(val))
        return positions, None, age
    return _read


def make_motion_reader(loco_state_card) -> Callable[[], dict]:
    """Read fresh motion/posture snapshot from Q1's LocoStateCard."""
    def _read() -> dict:
        status = loco_state_card.dispatch("info", {})
        motion = (status.get("data") or {}).get("motion")
        if not isinstance(motion, dict):
            return {}
        stamp_ms = motion.get("stamp_ms")
        return {
            "mode": motion.get("mode"),
            "is_moving": motion.get("is_moving"),
            "is_fallen": motion.get("is_fallen"),
            "is_lifted": motion.get("is_lifted"),
            "ts": (stamp_ms / 1000.0) if isinstance(stamp_ms, (int, float)) else None,
        }
    return _read


class Q1TeleopLinkClient:
    """Adapter from Q1TeleopControlCard to VendorLink's `teleop` channel."""

    def __init__(self, link, source_timeout_ms: int = 500, *, owner: str | None = None):
        self._link = link
        self._source_timeout_ms = int(source_timeout_ms)
        self._owner = {"owner": owner} if owner is not None else {}

    def availability(self) -> dict:
        res = self._link.request("teleop", ("availability", self._owner), 0.5)
        if not isinstance(res, dict):
            return {"available": False, "reason": "运控仲裁状态不可读"}
        if "available" in res:
            return res
        if res.get("state") in {"initializing", "busy", "unknown"}:
            return {"available": False, "reason": res.get("message") or res.get("state")}
        return {"available": False, "reason": "运控仲裁状态不可读"}

    def acquire(self, cancelled=None, *, circle=False) -> dict:
        args = {**self._owner, "timeout_ms": self._source_timeout_ms}
        if circle:
            args["circle"] = True
        return self._link.request("teleop", ("acquire", args), 10.0, cancelled=cancelled)

    def send_command(self, payload: dict, send_guard) -> dict:
        body = {**payload, **self._owner, "timeout_ms": self._source_timeout_ms}
        return self._link.request("teleop", ("command", body), 0.35, send_guard=send_guard)

    def release(self, *, restore_walk: bool = True) -> dict:
        args = {**self._owner, "restore_walk": bool(restore_walk)}
        return self._link.request("teleop", ("release", args), 6.0)


class Q1TeleopControlCard:
    PREFIX = "teleop_control"
    CAPABILITIES = ["dual_arm"]

    def __init__(
        self,
        plugin_cfg: dict | None,
        ros,
        link_client,
        joint_reader: Callable[[], tuple],
        motion_reader: Callable[[], dict],
        *,
        urdf_path: str | Path | None = DEFAULT_URDF_PATH,
        clock: Callable[[], int] = time.monotonic_ns,
        clock_id: str | None = None,
        feedback_sink: Callable[[dict], None] | None = None,
        auto_loop: bool = True,
    ):
        cfg = dict(plugin_cfg or {})
        self._ros = ros
        self._link = link_client
        self._joint_reader = joint_reader
        self._motion_reader = motion_reader
        self._clock = clock
        self._clock_id = clock_id or host_clock_id()
        self._feedback_sink = feedback_sink
        self._auto_loop = bool(auto_loop)

        mode = str(cfg.get("mode", "shadow")).strip().lower()
        if mode not in ("shadow", "live"):
            raise ValueError("invalid_mode")
        self._mode = mode
        self._position_scale = positive_finite(
            cfg.get("position_scale", 0.5), "position_scale", lower=0.1, upper=1.0, inclusive_lower=True
        )
        self._max_joint_speed_rad_s = positive_finite(
            cfg.get("max_joint_speed_rad_s", 1.0), "max_joint_speed_rad_s", lower=0.1, upper=MAX_CONFIGURED_JOINT_SPEED_RAD_S, inclusive_lower=True
        )
        self._entry_blend_sec = positive_finite(
            cfg.get("entry_blend_sec", 0.4), "entry_blend_sec", lower=0.05, upper=3.0, inclusive_lower=True
        )
        self._rate_hz = positive_finite(cfg.get("rate_hz", 50.0), "rate_hz", lower=10.0, upper=100.0, inclusive_lower=True)
        self._feedback_hz = positive_finite(
            cfg.get("feedback_hz", 30.0), "feedback_hz", lower=5.0, upper=60.0, inclusive_lower=True
        )
        self._orientation_weight = positive_finite(
            cfg.get("orientation_weight", 0.08), "orientation_weight", lower=0.0, upper=1.0, inclusive_lower=True
        )
        self._stiffness = list(cfg.get("stiffness", DEFAULT_STIFFNESS))
        self._damping = list(cfg.get("damping", DEFAULT_DAMPING))
        if len(self._stiffness) != len(UPPER_BODY_JOINTS) or len(self._damping) != len(UPPER_BODY_JOINTS):
            raise ValueError("invalid_gain_vector")

        self._kinematics = Q1ArmKinematics(urdf_path)
        # urdf_path=None selects the built-in model on purpose (tests, offline review).
        # A configured path that is missing must never drive the arms with substitute numbers.
        self._live_model_problem = (
            f"kinematics_model_missing:{self._kinematics.requested_path}"
            if urdf_path is not None and not self._kinematics.from_urdf else None
        )
        self._mapping = RelativeMapping(self._position_scale)
        self._server_epoch = secrets.token_hex(16)

        self._lock = threading.RLock()
        self._session_lock = threading.Lock()
        self._tick_lock = threading.Lock()
        self._acquire_cancel = threading.Event()
        self._acquire_cleanup_pending = False
        self._acquiring = False
        self._closed = threading.Event()
        self._closed.set()
        self._thread: threading.Thread | None = None

        self._ros_node = None
        self._cmd_sub = None
        self._state_pub = None
        self._core_domain = cfg.get("core_domain_id", 42)
        self._ros_initialized = False

        self._started = False
        self._session_token = 0
        self._instance_id = self.PREFIX
        self._binding: dict | None = None
        self._bound_instance_id: str | None = None
        self._bound_device_id: str | None = None
        self._input_identity = None
        self._input_sequence = -1
        self._operator_session_id: str | None = None
        self._latest_frame: dict | None = None
        self._input_pause: str | None = None
        self._button_since: dict[str, int | None] = {}
        self._generation = 0
        self._session_start_ns = 0

        self._engaged = False
        self._ready_after_release = False
        self._live_authority = False
        self._release_failed = False
        self._commanded_arms: np.ndarray | None = None
        self._held_waist: list[float] | None = None
        self._blend_start_ns = 0
        self._last_cmd_pub_ns = 0
        self._last_hold_ns = None
        # Refresh at least four times per configured lease, capped at 100 ms.
        self._source_timeout_ms = int(cfg.get("source_timeout_ms", 500))
        self._hold_interval_ns = min(100_000_000, self._source_timeout_ms * 250_000)
        self._sink_sequence = 0
        self._sink = ControlSink(
            self._control_descriptor(), self._apply_sink_position,
            on_abort=lambda: self._fault("control_watchdog", "joint command lease expired"),
            escalate_after=1, clock=self._control_clock_ms, wall_clock=self._control_clock_ms,
            require_observation=True, require_live_lease=True, future_tolerance_ms=0,
        )
        self._sink_position = None
        self._joint_stamp_ns: int | None = None

        self._last_ik: dict | None = None
        self._preview_targets: list[list[float]] = []
        self._last_feedback: dict | None = None
        self._last_feedback_pub_ns = 0
        self._feedback_sequence = 0

        self._received_count = 0
        self._rejected_count = 0
        self._command_sent_count = 0
        self._tracking_lost_since_ns: int | None = None
        self._first_fault: str | None = None
        self._last_error: str | None = None
        self._session_state = "idle"
        self._session_reason: str | None = None

    # ── MCP tool schema ──────────────────────────────────────────────────────

    def get_tool(self) -> dict:
        schema = action_schema(
            {
                "info": ([], "查询启元 Q1 双臂遥操状态与配置"),
                "status": ([], "查询启元 Q1 双臂遥操实时状态"),
                "start": (
                    ["input_topic", "instance_id", "mode", "position_scale", "max_joint_speed_rad_s"],
                    "按画布实例配置启动启元 Q1 双臂遥操会话（需连接 teleop_device）",
                ),
                "stop": ([], "停止遥操并立即释放上肢控制权"),
                "config": (
                    ["mode", "position_scale", "max_joint_speed_rad_s"],
                    "配置影子预览/真机模式、位移缩放与最大关节角速度",
                ),
            },
            {
                "instance_id": {"type": "string", "description": "画布控制卡实例 ID"},
                "input_topic": {
                    "type": "string",
                    "description": "PICO teleop_device 输出话题（固定为 /teleop/command）",
                },
                "mode": {
                    "type": "string",
                    "enum": ["shadow", "live"],
                    "default": self._mode,
                    "description": "shadow=仅在头显预览骨架不发关节指令；live=待验收的真机双臂跟随，仅用于受控实机验证，切换后须重新确认基准",
                },
                "position_scale": {
                    "type": "number",
                    "minimum": 0.1,
                    "maximum": 1.0,
                    "default": self._position_scale,
                    "description": "人手相对位移缩放比例 [0.1, 1.0]（Q1 臂展较紧凑，默认 0.5）",
                },
                "max_joint_speed_rad_s": {
                    "type": "number",
                    "minimum": 0.1,
                    "maximum": MAX_CONFIGURED_JOINT_SPEED_RAD_S,
                    "default": self._max_joint_speed_rad_s,
                    "description": f"双臂单关节最大角速度限制 [0.1, {MAX_CONFIGURED_JOINT_SPEED_RAD_S}] rad/s",
                },
            },
        )
        schema["x-resource"] = ["base", "arm_l", "arm_r"]
        schema["x-is-dangerous"] = True
        schema["x-hooks"] = {
            "on_interrupt_motion": {"action": "stop"},
            "on_interrupt_all": {"action": "stop"},
        }
        return {
            "name": self.PREFIX,
            "type": "actuator",
            "multiInstance": False,
            "description": (
                "启元 Q1 双臂 PICO 4 Ultra 遥操控制卡：在画布上连接 teleop_device → teleop_control。"
                "默认 shadow 影子预览模式（头显显示 IK 目标骨架，不发关节指令）；"
                "真机需稳定站立，切换 live 后须用手柄重新确认基准。"
                "手柄操作：双臂自然下垂松握长按 X+A 1 秒确认基准 → 松键后双握 Grip 跟随 → 松开任一 Grip 立即暂停 → "
                "松握长按 Y+B 1 秒交还控制权并恢复走跑模式。"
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
                        "maximum": MAX_CONFIGURED_JOINT_SPEED_RAD_S,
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

    # ── Bundle lifecycle ─────────────────────────────────────────────────────

    def start(self) -> None:
        """Register domain-42 pub/sub lazily; stays idle until canvas `start`."""
        if self._ros is None or self._ros_initialized:
            return
        profile = os.environ.get("FASTRTPS_DEFAULT_PROFILES_FILE", DEFAULT_FASTDDS_PROFILE)
        try:
            check_loopback_profile(profile, self._core_domain)
        except (ValueError, TypeError) as exc:
            self._last_error = str(exc)
            return
        from rclpy.node import Node
        from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
        from std_msgs.msg import String

        qos = QoSProfile(
            depth=16,
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            durability=DurabilityPolicy.VOLATILE,
        )
        self._ros_node = Node("primebot_q1_teleop_control", context=self._ros.ctx_core)
        self._cmd_sub = self._ros_node.create_subscription(
            String, COMMAND_TOPIC, lambda msg: self._on_raw_command_str(msg.data), qos
        )
        self._state_pub = self._ros_node.create_publisher(String, STATE_TOPIC, qos)
        self._ros.executor_core.add_node(self._ros_node)
        self._ros_initialized = True

    def stop(self) -> None:
        self._stop_session(reason="driver_shutdown")
        if self._ros_node is not None:
            try:
                self._ros.executor_core.remove_node(self._ros_node)
            except Exception:
                pass
            try:
                self._ros_node.destroy_node()
            except Exception:
                pass
            self._ros_node = self._cmd_sub = self._state_pub = None
            self._ros_initialized = False

    # ── MCP dispatch ─────────────────────────────────────────────────────────

    def dispatch(self, action: str, args: dict) -> dict:
        if action in ("info", "status", self.PREFIX):
            return self.info()
        if action == "start":
            with self._session_lock:
                return self._start_session(args or {})
        if action == "stop":
            return self._stop_session(reason="operator_stop")
        if action == "config":
            with self._session_lock:
                if str((args or {}).get("mode", "")).strip().lower() == "shadow":
                    self._acquire_cancel.set()
                try:
                    with self._tick_lock:
                        return self._configure(args or {})
                finally:
                    self._acquire_cancel.clear()
        return {"state": "error", "code": "unknown_action", "error": f"unknown teleop_control action: {action}"}

    def info(self) -> dict:
        with self._lock:
            if self._ros is not None and not self._ros_initialized:
                return {"state": "unavailable", "session_state": "unavailable",
                        "reason": self._last_error or "teleop_dds_unavailable", "mode": self._mode}
            return {
                "state": "error" if self._release_failed else ("ready" if self._started else "idle"),
                "session_state": self._session_state,
                "reason": self._session_reason,
                "mode": self._mode,
                "position_scale": self._position_scale,
                "max_joint_speed_rad_s": self._max_joint_speed_rad_s,
                "live_authority": self._live_authority,
                "engaged": self._engaged,
                "calibrated": self._mapping.anchor is not None,
                "kinematics_model": self._kinematics.source,
                "mapping_epoch": self._mapping.epoch,
                "bound_instance_id": self._bound_instance_id,
                "bound_device_id": self._bound_device_id,
                "received_count": self._received_count,
                "rejected_count": self._rejected_count,
                "command_sent_count": self._command_sent_count,
                "release_failed": self._release_failed,
                "first_fault": self._first_fault,
                "last_error": self._last_error,
                "topic_in": [{"port_id": "command", "format": COMMAND_FORMAT, "topic": COMMAND_TOPIC}],
                "topic_out": [{"port_id": "state", "format": FEEDBACK_FORMAT, "topic": STATE_TOPIC}],
            }

    def _start_session(self, args: dict) -> dict:
        if self._ros is not None and not self._ros_initialized:
            return {**self.info(), "state": "error", "code": "teleop_dds_unavailable"}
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
                return {**self.info(), "state": "error", "code": "release_failed"}
            if self._started:
                return self.info()
        # Canvas applies saved instance settings when invoking the lifecycle start.
        configured = self._configure(args, starting=True)
        if configured.get("state") == "error":
            return configured
        with self._lock:
            self._binding = {"command_topic": input_topic, "feedback_topic": STATE_TOPIC}
            self._instance_id = str(args.get("instance_id") or self.PREFIX)
            self._bound_instance_id = None
            self._bound_device_id = None
            self._input_identity = None
            self._input_sequence = -1
            self._operator_session_id = None
            self._latest_frame = None
            self._input_pause = None
            self._tracking_lost_since_ns = None
            self._button_since.clear()
            self._mapping.clear()
            self._engaged = False
            self._ready_after_release = False
            self._live_authority = False
            self._commanded_arms = None
            self._held_waist = None
            self._last_ik = None
            self._preview_targets = []
            self._last_feedback = None
            self._last_feedback_pub_ns = 0
            self._first_fault = None
            self._last_error = None
            self._session_state = "ready"
            self._session_reason = "waiting_baseline_confirmation"
            self._generation += 1
            self._session_token += 1
            self._session_start_ns = self._clock()
            self._started = True
            self._closed = threading.Event()
            self._acquire_cancel.clear()
            if self._auto_loop:
                self._thread = threading.Thread(
                    target=self._loop, args=(self._closed,), name="q1-teleop-control", daemon=True
                )
                self._thread.start()
        return self.info()

    def _stop_session(self, *, reason: str) -> dict:
        with self._session_lock:
            self._closed.set()
            self._acquire_cancel.set()
            with self._tick_lock, self._lock:
                was_live = self._live_authority
                self._started = False
                self._session_token += 1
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
                need_release = was_live or self._release_failed or self._acquire_cleanup_pending
            if need_release:
                self._release_authority()
            if thread is not None and thread is not threading.current_thread() and thread.is_alive():
                thread.join(timeout=1.5)
            return self.info()

    def _configure(self, args: dict, *, starting: bool = False) -> dict:
        with self._lock:
            if self._release_failed:
                return {**self.info(), "state": "error", "code": "release_failed"}
            new_mode = self._mode
            new_scale = self._position_scale
            new_speed = self._max_joint_speed_rad_s
            try:
                if "mode" in args and args["mode"] is not None:
                    candidate = str(args["mode"]).strip().lower()
                    if candidate not in ("shadow", "live"):
                        raise ValueError("invalid_mode")
                    new_mode = candidate
                if "position_scale" in args and args["position_scale"] is not None:
                    new_scale = positive_finite(
                        args["position_scale"], "position_scale", lower=0.1, upper=1.0, inclusive_lower=True
                    )
                if "max_joint_speed_rad_s" in args and args["max_joint_speed_rad_s"] is not None:
                    new_speed = positive_finite(
                        args["max_joint_speed_rad_s"], "max_joint_speed_rad_s", lower=0.1, upper=MAX_CONFIGURED_JOINT_SPEED_RAD_S, inclusive_lower=True
                    )
            except ValueError as exc:
                return {"state": "error", "code": str(exc), "error": f"无效配置参数：{exc}"}

        if new_mode == "live" and (starting or (self._mode != "live" and self._started)):
            problem = self._check_live_admission()
            if problem is not None:
                with self._lock:
                    self._last_error = problem
                return {
                    **self.info(),
                    "state": "error",
                    "code": "live_admission_refused",
                    "error": problem,
                }

        with self._lock:
            need_release = new_mode == "shadow" and (self._live_authority or self._acquire_cleanup_pending)
            if new_mode != self._mode or new_scale != self._position_scale:
                self._generation += 1
                self._last_ik = None
                self._ready_after_release = True
            if new_mode != self._mode:
                # PR #882: mode switch invalidates preview anchor & stale frames so
                # preview calibration can never carry into live motor output.
                self._session_token += 1
                self._session_start_ns = self._clock()
                self._latest_frame = None
                self._mapping.clear()
                self._commanded_arms = None
                self._held_waist = None
                self._engaged = False
                self._button_since.clear()
                self._operator_session_id = None
                self._session_reason = "waiting_baseline_confirmation"
            self._mode = new_mode
            self._position_scale = new_scale
            self._mapping.set_scale(new_scale)
            self._max_joint_speed_rad_s = new_speed
            self._sink.reconfigure(self._control_descriptor())
            if need_release:
                self._engaged = False
                self._session_state = "hold" if self._started else "idle"
                self._session_reason = "switched_to_shadow"
        if need_release:
            self._release_authority()
        return self.info()

    # ── Robot state & live admission ─────────────────────────────────────────

    def _read_joints(self) -> tuple[list[float] | None, str | None, float | None]:
        raw = self._joint_reader()
        if len(raw) == 3:
            return raw[0], raw[1], raw[2]
        return raw[0], raw[1], 0.0 if raw[0] is not None else None

    def _control_clock_ms(self):
        # These envelopes never leave the process. Both timestamps use the
        # local monotonic clock, including the original PICO receive time.
        return self._clock() / 1e6

    def _control_descriptor(self):
        limits = [self._kinematics.upper_body_limits[name] for name in UPPER_BODY_JOINTS]
        speed = self._max_joint_speed_rad_s
        return {
            "control_interface": "motus.control/1",
            "mode": "joint_position",
            "dof": len(UPPER_BODY_JOINTS),
            "joint_names": list(UPPER_BODY_JOINTS),
            "units": {"angle": "rad", "time": "s"},
            "frame": "base_link",
            "limits": {
                "lower": [lo for lo, _ in limits],
                "upper": [hi for _, hi in limits],
                "max_velocity": [speed + 1e-9] * len(limits),
                "max_delta_per_step": [speed * MAX_TRAJECTORY_STEP_S + 1e-10] * len(limits),
            },
            "rate": {
                "expected_hz": self._rate_hz,
                "watchdog_ms": self._source_timeout_ms,
                "max_obs_age_ms": int(MAX_JOINT_FEEDBACK_AGE_S * 1000),
            },
            "force_torque": None,
        }

    def _apply_sink_position(self, values, _gripper):
        self._sink_position = values

    def _check_live_admission(self, q_22: list[float] | None = None, *, probe=True) -> str | None:
        if self._live_model_problem is not None:
            return self._live_model_problem
        if q_22 is None:
            q_22, joint_err, _ = self._read_joints()
            if joint_err is not None or q_22 is None:
                return f"无法进入 live 遥操：{joint_err or 'joint_state_unavailable'}"
        bounds_err = _validate_upper_body_bounds(q_22, self._kinematics.upper_body_limits)
        if bounds_err is not None:
            return bounds_err
        motion = self._motion_reader() or {}
        ts = motion.get("ts")
        if not isinstance(ts, (int, float)) or not math.isfinite(ts) or not (0.0 <= time.time() - ts <= MAX_MOTION_STATE_AGE_S):
            return "motion_state_stale"
        if motion.get("is_fallen") is True:
            return "robot_fallen"
        if motion.get("is_lifted") is True:
            return "robot_lifted"
        if motion.get("mode") not in ALLOWED_ENTRY_MODES:
            return f"unsupported_mode:{motion.get('mode') or 'unknown'}"
        if probe and self._link is not None:
            avail = self._link.availability()
            if not isinstance(avail, dict):
                return "motion_unavailable"
            if avail.get("available") is not True:
                return avail.get("reason") or "motion_busy"
        return None

    # ── PICO input admission ─────────────────────────────────────────────────

    def _on_raw_command_str(self, raw: str) -> None:
        try:
            if len(raw.encode("utf-8")) > MAX_WIRE_BYTES:
                raise ValueError("packet_too_large")
            payload = json.loads(raw, object_pairs_hook=unique_json_pairs)
            if not isinstance(payload, dict):
                raise ValueError("invalid_packet")
            self.receive(payload)
        except Exception as exc:
            with self._lock:
                self._rejected_count += 1
                self._last_error = str(exc)

    def receive(self, payload: dict) -> bool:
        with self._lock:
            if not self._started or self._closed.is_set():
                return False
            bound_instance = self._bound_instance_id
            token = self._session_token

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
            # PR #882: reject frames validated across a session stop/restart or mode switch.
            if self._session_token != token or frame["received_monotonic_ns"] < self._session_start_ns:
                return False
            old = self._input_identity
            if not admit_frame(frame, identity, self._bound_instance_id, self._bound_device_id,
                               old, self._input_sequence, self._latest_frame):
                return False

            if self._bound_instance_id is None:
                self._bound_instance_id = canonical_instance(frame["instance_id"])
                self._bound_device_id = frame["device_id"]

            if old is not None and old != identity:
                self._input_pause = "input_generation_changed"
                self._mapping.clear()
                self._last_ik = None
                self._button_since.clear()
                self._engaged = False
                self._ready_after_release = False
                self._session_state = "ready"
                self._session_reason = "waiting_baseline_confirmation"

            self._input_identity = identity
            self._input_sequence = frame["sequence"]
            previous = self._latest_frame
            held, combo = operator_controls(frame)
            stamp = frame["received_monotonic_ns"]
            gap = previous is not None and stamp - previous["received_monotonic_ns"] > MAX_INPUT_AGE_NS
            tracked = all(frame[k]["tracked"] for k in ("head_reference", "left", "right"))
            if gap or not tracked:
                self._input_pause = "input_stale" if gap else "tracking_lost"
            elif (previous is not None and operator_controls(previous)[0] and (not held or combo)) or (combo and self._engaged):
                # PR #882: pressing a combo while gripped overrides engagement and requires regrip.
                self._input_pause = self._input_pause or "operator_pause"
                if combo:
                    self._ready_after_release = True
            track_operator_hold(self._button_since, combo if tracked else None, stamp,
                                interrupted=gap or not tracked)
            if self._input_pause:
                self._generation += 1
            self._latest_frame = frame
            self._received_count += 1
            return True

    # ── Control & feedback loop ──────────────────────────────────────────────

    def _loop(self, closed: threading.Event) -> None:
        period_s = 1.0 / self._rate_hz
        deadline = time.perf_counter()
        while not closed.is_set():
            self.step(closed)
            deadline += period_s
            now = time.perf_counter()
            if deadline < now:
                deadline += (1 + int((now - deadline) / period_s)) * period_s
            closed.wait(max(0.0, deadline - now))

    def step(self, closed: threading.Event | None = None) -> dict | None:
        with self._tick_lock:
            if self._acquiring or (closed is not None and closed.is_set()):
                return None
            try:
                return self._tick()
            except Exception as exc:
                self._fault("control_error", str(exc))
                return None

    def _fault(self, reason: str, detail: str) -> None:
        with self._lock:
            if self._session_state == "hold" and self._session_reason == reason and self._last_error == detail:
                return
            self._first_fault = self._first_fault or detail
            self._last_error = detail
            self._engaged = False
            self._ready_after_release = True
            self._generation += 1
            self._mapping.clear()
            self._last_ik = None
            self._button_since.clear()
            self._session_state, self._session_reason = "hold", reason
            need_release = self._live_authority and not self._release_failed
        if need_release:
            self._release_authority()

    def _tick(self) -> dict | None:
        now_ns = self._clock()
        with self._lock:
            if not self._started or self._release_failed or self._closed.is_set():
                return None
            frame = copy.deepcopy(self._latest_frame) if self._latest_frame is not None else None
            mode = self._mode
            pause, self._input_pause = self._input_pause, None
            generation = self._generation
            was_engaged = self._engaged
            was_live = self._live_authority

        if was_live and self._sink.tick() is not None:
            return None

        q_22, joint_err, joint_age_s = self._read_joints()
        self._joint_stamp_ns = (
            now_ns - int(1e9 * joint_age_s) if (q_22 is not None and joint_age_s is not None) else None
        )
        measured_fk = self._kinematics.fk_dual_arm(q_22) if q_22 is not None else None

        if mode == "live" and (was_live or self._mapping.anchor is not None):
            problem = joint_err or self._check_live_admission(q_22, probe=False)
            if problem is not None:
                self._fault("live_admission_lost", problem)
                return self._maybe_publish_feedback(frame, measured_fk, now_ns, stale=True) if frame else None

        if frame is None:
            with self._lock:
                self._session_state = "ready"
                self._session_reason = "waiting_pico_input"
            return None

        age_ns = now_ns - int(frame["received_monotonic_ns"])
        stale = age_ns < 0 or age_ns > MAX_INPUT_AGE_NS
        tracked = all(bool(frame[k]["tracked"]) for k in ("head_reference", "left", "right"))
        both_gripped, combo = operator_controls(frame)
        with self._lock:
            if tracked:
                self._tracking_lost_since_ns = None
            elif self._tracking_lost_since_ns is None:
                self._tracking_lost_since_ns = now_ns
            tracking_lost_since = self._tracking_lost_since_ns
        if was_live and (
            age_ns >= MAX_INPUT_AGE_NS + 500_000_000
            or (tracking_lost_since is not None and now_ns - tracking_lost_since >= 500_000_000)
        ):
            self._relinquish_authority()
            return self._maybe_publish_feedback(frame, measured_fk, now_ns, stale=True)
        if stale or not tracked:
            pause = "input_stale" if stale else "tracking_lost"
        if pause == "operator_pause" and not both_gripped:
            if not was_engaged or combo:
                pause = None
        if pause or combo == "conflict":
            with self._lock:
                self._generation += 1
                self._ready_after_release = both_gripped or pause != "operator_pause"
                self._last_ik = None
                self._button_since.clear()
            self._enter_hold(pause or "release_buttons_then_regrip", q_22=q_22, now_ns=now_ns)
            return self._maybe_publish_feedback(frame, measured_fk, now_ns, stale=stale or not tracked)

        if combo:
            with self._lock:
                if generation != self._generation or self._closed.is_set():
                    return None
                since, confirmed = consume_operator_hold(
                    self._button_since, combo, frame["received_monotonic_ns"]
                )
                refresh_hold = since is None and combo == "confirm" and self._live_authority and mode == "live"
            if confirmed:
                if combo == "reset":
                    self._relinquish_authority()
                elif measured_fk is None:
                    with self._lock:
                        self._session_state, self._session_reason = "hold", joint_err
                else:
                    self._confirm_baseline(frame, measured_fk, q_22, now_ns, generation)
                    if self._closed.is_set() or mode != self._mode:
                        return None
            elif since is not None and (combo == "reset" or was_live or was_engaged):
                self._enter_hold(f"holding_{combo}_combo", q_22=q_22, now_ns=now_ns)
            elif refresh_hold:
                self._refresh_live_hold(q_22=q_22, now_ns=now_ns)
            return self._maybe_publish_feedback(frame, measured_fk, now_ns, stale=False)

        if not both_gripped:
            with self._lock:
                self._ready_after_release = False
                if self._session_reason == "release_buttons_then_regrip":
                    self._session_reason = "regrip_required"

        with self._lock:
            calibrated = self._mapping.anchor is not None
        if not calibrated:
            if was_live:
                self._relinquish_authority()
            with self._lock:
                self._session_state = "ready"
                self._session_reason = "waiting_baseline_confirmation"
            return self._maybe_publish_feedback(frame, measured_fk, now_ns, stale=False)

        if q_22 is None:
            self._enter_hold(joint_err or "joint_state_unavailable", q_22=None, now_ns=now_ns)
            return self._maybe_publish_feedback(frame, measured_fk, now_ns, stale=False)

        waist = (float(q_22[WAIST_INDICES[0]]), float(q_22[WAIST_INDICES[1]]))
        targets = self._mapping.targets(frame)
        with self._lock:
            seed_all = (
                self._commanded_arms.copy()
                if self._commanded_arms is not None
                else np.array([q_22[i] for i in DUAL_ARM_INDICES], dtype=np.float64)
            )
            ori_w = self._orientation_weight

        deadline_ns = frame["received_monotonic_ns"] + MAX_INPUT_AGE_NS
        try:
            ik_left = self._kinematics.solve_arm_ik(
                "left", targets["left"][0], targets["left"][1], seed_all[:4],
                waist=waist, orientation_weight=ori_w, deadline_ns=deadline_ns, clock_ns=self._clock,
            )
            ik_right = self._kinematics.solve_arm_ik(
                "right", targets["right"][0], targets["right"][1], seed_all[4:],
                waist=waist, orientation_weight=ori_w, deadline_ns=deadline_ns, clock_ns=self._clock,
            )
            if self._clock() >= deadline_ns:
                raise TimeoutError("ik_timeout")
        except TimeoutError:
            with self._lock:
                if self._closed.is_set() or generation != self._generation:
                    return None
                self._ready_after_release = True
                self._last_ik = None
            now_ns = self._clock()
            fresh_q, fresh_err, fresh_age = self._read_joints()
            if fresh_q is not None and fresh_age is not None:
                self._joint_stamp_ns = now_ns - round(fresh_age * 1e9)
            problem = (fresh_err or self._check_live_admission(fresh_q, probe=False)) if was_live else None
            if problem:
                self._fault("live_admission_lost", problem)
            else:
                self._enter_hold("ik_stale", q_22=fresh_q, now_ns=now_ns)
            return self._maybe_publish_feedback(frame, measured_fk, now_ns, stale=True)
        with self._lock:
            if self._closed.is_set() or generation != self._generation:
                return None
            self._preview_targets = [targets["left"][0], targets["right"][0]]
            self._last_ik = {"left": ik_left, "right": ik_right}

        if not both_gripped or self._ready_after_release:
            reason = (
                self._session_reason
                if self._session_state == "hold" and self._ready_after_release
                else ("release_buttons_then_regrip" if self._ready_after_release else "regrip_required")
            )
            if was_live or was_engaged:
                self._enter_hold(reason, q_22=q_22, now_ns=now_ns)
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

        if not (ik_left.reachable and ik_right.reachable):
            with self._lock:
                self._ready_after_release = True
            self._enter_hold("ik_target_unreachable", q_22=q_22, now_ns=now_ns)
            return self._maybe_publish_feedback(frame, measured_fk, now_ns, stale=False)

        # PR #882 / P0-1: re-check joint feedback, live health AND generation/input_pause
        # AFTER IK solve so a release/tracking-loss frame or fault arriving during IK or
        # admission check can never emit motion. Input age is judged once, by ControlSink's
        # ttl_ms on the frame's receipt time; an "expired:" verdict enters input_stale hold.
        observation_read_ns = self._clock()
        current_q, current_err, current_age = self._read_joints()
        post_problem = current_err or self._check_live_admission(current_q, probe=False)
        if post_problem is not None:
            self._fault("live_admission_lost", post_problem)
            return self._maybe_publish_feedback(frame, None, self._clock(), stale=True)
        with self._lock:
            if self._closed.is_set() or generation != self._generation or self._input_pause is not None:
                return None
            now_ns = self._clock()

        self._joint_stamp_ns = observation_read_ns - round(current_age * 1e9)
        target_arms = np.array(ik_left.q_arm + ik_right.q_arm, dtype=np.float64)
        self._emit_live_target(target_arms, current_q, now_ns, freshly_engaged=not was_engaged, generation=generation,
                               intent_ns=frame["received_monotonic_ns"])
        return self._maybe_publish_feedback(frame, measured_fk, now_ns, stale=False)

    def _confirm_baseline(self, frame: dict, measured_fk: dict, q_22: list[float], now_ns: int, generation: int) -> None:
        with self._lock:
            if generation != self._generation or self._closed.is_set():
                return
            self._generation += 1
            generation = self._generation
            self._engaged = False
            self._ready_after_release = True
            self._last_ik = None
        if self._live_authority and not self._release_authority():
            return
        use_q = q_22
        use_fk = measured_fk
        if self._mode == "live":
            # P1-5: Full live admission check BEFORE acquire(), then re-read fresh
            # measured joints and re-check admission AFTER acquire().
            pre_problem = self._check_live_admission(q_22)
            if pre_problem is not None:
                self._fault("live_admission_lost", pre_problem)
                return
            if hasattr(self._link, "acquire"):
                with self._lock:
                    session_token = self._session_token
                    self._acquire_cleanup_pending = True
                # Keep another tick out while allowing stop/config to close
                # the session and queue cleanup on the same vendor channel.
                self._acquiring = True
                self._tick_lock.release()
                try:
                    acq = self._link.acquire(cancelled=self._acquire_cancel)
                except Exception as exc:
                    acq = {"ok": False, "error": str(exc)}
                finally:
                    self._tick_lock.acquire()
                    self._acquiring = False
                with self._lock:
                    if session_token != self._session_token or self._closed.is_set():
                        return
                if isinstance(acq, dict) and acq.get("cancelled"):
                    return
                if not (isinstance(acq, dict) and acq.get("ok")):
                    # A lost acquire reply can leave a registered source in the child.
                    if not self._release_authority():
                        return
                    err = (acq or {}).get("error") or "acquire_custom_upper_failed"
                    self._fault("live_admission_lost", err)
                    return
                with self._lock:
                    self._live_authority = True
                    self._acquire_cleanup_pending = False
            observation_read_ns = self._clock()
            fresh_q, fresh_err, fresh_age = self._read_joints()
            post_problem = fresh_err or self._check_live_admission(fresh_q, probe=False)
            if post_problem is not None:
                self._fault("live_admission_lost", post_problem)
                return
            self._joint_stamp_ns = observation_read_ns - round(fresh_age * 1e9)
            use_q = fresh_q
            use_fk = self._kinematics.fk_dual_arm(fresh_q)
        with self._lock:
            interrupted = (generation != self._generation or self._closed.is_set()
                           or self._clock() - frame["received_monotonic_ns"] > MAX_INPUT_AGE_NS)
            if not interrupted:
                self._mapping.calibrate(frame, use_fk["poses"])
                self._operator_session_id = secrets.token_hex(12)
                self._commanded_arms = np.array([use_q[i] for i in DUAL_ARM_INDICES], dtype=np.float64)
                self._held_waist = [float(use_q[i]) for i in WAIST_INDICES]
                self._sink.rebase(self._held_waist + self._commanded_arms.tolist())
                self._session_state, self._session_reason = "ready", "release_buttons_then_regrip"
        if interrupted:
            self._fault("calibration_interrupted", "input_changed_during_acquire")
            return
        if self._mode == "live" and self._live_authority:
            # P1-6: Immediately prime the 500 ms input-source lease with a zero-velocity hold.
            self._refresh_live_hold(q_22=use_q, now_ns=now_ns)

    def _emit_live_target(
        self,
        target_arms: np.ndarray,
        q_22: list[float],
        now_ns: int,
        *,
        freshly_engaged: bool,
        generation: int,
        intent_ns: int,
    ) -> None:
        measured_arms = np.array([q_22[i] for i in DUAL_ARM_INDICES], dtype=np.float64)
        with self._lock:
            if self._closed.is_set() or generation != self._generation or self._input_pause is not None:
                return
            if target_arms.shape != measured_arms.shape or not np.isfinite(target_arms).all():
                raise ValueError("invalid_ik_target")
            previous = self._commanded_arms if self._live_authority and self._commanded_arms is not None else measured_arms
            if freshly_engaged or not self._live_authority:
                self._blend_start_ns = now_ns
            # Use elapsed send time so a late tick still advances at the configured speed.
            elapsed = ((now_ns - self._last_cmd_pub_ns) / 1e9
                       if self._last_cmd_pub_ns else 1.0 / self._rate_hz)
            dt = max(0.0, min(MAX_TRAJECTORY_STEP_S, elapsed))
            alpha = min(1.0, max(0.0, (now_ns - self._blend_start_ns) / (self._entry_blend_sec * 1e9)))
            smooth = alpha ** 3 * (10.0 + alpha * (-15.0 + 6.0 * alpha))
            max_step = self._max_joint_speed_rad_s * dt
            delta = np.clip(smooth * (target_arms - previous), -max_step, max_step)
            next_arms = previous + delta
            waist = list(self._held_waist) if self._held_waist is not None else [float(q_22[i]) for i in WAIST_INDICES]

        res = self._send_upper_body(
            waist, next_arms.tolist(), previous_arms=previous, step_seconds=dt,
            expected_generation=generation, intent_ns=intent_ns,
        )
        if res.get("stale_generation"):
            return
        if res.get("input_expired"):
            with self._lock:
                if self._closed.is_set() or generation != self._generation or self._input_pause is not None:
                    return
                self._ready_after_release = True
                self._last_ik = None
            self._enter_hold("input_stale", q_22=q_22, now_ns=self._clock())
            return
        if not res.get("ok"):
            self._fault("sdk_command_failed", res.get("error") or "McCustomJointCommand failed")
            return
        with self._lock:
            if self._closed.is_set() or generation != self._generation or self._input_pause is not None:
                return
            self._commanded_arms = np.array(self._sink_position[len(WAIST_INDICES):])
            self._live_authority = True
            self._engaged = True
            self._session_state = "active"
            self._session_reason = None
            self._last_hold_ns = None

    def _refresh_live_hold(self, *, q_22: list[float] | None, now_ns: int) -> None:
        """Send a zero-velocity hold command in live mode without changing session_state."""
        with self._lock:
            if self._last_hold_ns is not None and now_ns - self._last_hold_ns < self._hold_interval_ns:
                return
            live_active = self._live_authority
            mode = self._mode
            hold_arms = (
                self._commanded_arms.tolist()
                if self._commanded_arms is not None
                else ([float(q_22[i]) for i in DUAL_ARM_INDICES] if q_22 is not None else None)
            )
            hold_waist = (
                list(self._held_waist)
                if self._held_waist is not None
                else ([float(q_22[i]) for i in WAIST_INDICES] if q_22 is not None else None)
            )
        if live_active and mode == "live" and hold_arms is not None and hold_waist is not None:
            res = self._send_upper_body(hold_waist, hold_arms)
            if not (isinstance(res, dict) and res.get("ok")):
                # P1-4: Never silently ignore a failed hold command; fault and release.
                self._fault("hold_command_failed", (res or {}).get("error") or "hold command failed")
                return
            with self._lock:
                self._last_hold_ns = now_ns

    def _enter_hold(self, reason: str, *, q_22: list[float] | None, now_ns: int) -> None:
        with self._lock:
            self._engaged = False
            self._session_state = "hold"
            self._session_reason = reason
        self._refresh_live_hold(q_22=q_22, now_ns=now_ns)

    def _send_upper_body(
        self,
        waist_pos: Sequence[float],
        arm_pos: Sequence[float],
        *,
        previous_arms: np.ndarray | None = None,
        step_seconds: float = 0.0,
        expected_generation: int | None = None,
        intent_ns: int | None = None,
    ) -> dict:
        payload = {
            "waist_position": [float(v) for v in waist_pos],
            "arm_position": [float(v) for v in arm_pos],
            "arm_velocity": [0.0] * len(DUAL_ARM_JOINTS),
            "stiffness": list(self._stiffness),
            "damping": list(self._damping),
        }
        stamp_ms = self._control_clock_ms() if intent_ns is None else intent_ns / 1e6

        @contextmanager
        def send_guard():
            # Serialize invalidation with pipe submission, never with the response wait.
            with self._lock:
                if self._closed.is_set():
                    yield {"ok": False, "error": "teleop_session_closing"}
                elif expected_generation is not None and (
                    expected_generation != self._generation or self._input_pause is not None
                ):
                    yield {"ok": False, "stale_generation": True}
                else:
                    self._sink_sequence += 1
                    outcome = self._sink.submit({
                        "schema": "motus.control/1",
                        "mode": "joint_position",
                        "dof": len(UPPER_BODY_JOINTS),
                        "values": payload["waist_position"] + payload["arm_position"],
                        "source": self._operator_session_id or self.PREFIX,
                        "seq": self._sink_sequence,
                        "stamp_ms": stamp_ms,
                        "ttl_ms": MAX_INPUT_AGE_NS / 1e6,
                        "obs_stamp_ms": self._joint_stamp_ns / 1e6 if self._joint_stamp_ns is not None else None,
                    })
                    if (intent_ns is not None and outcome.verdict == Verdict.DROPPED
                            and outcome.reason.startswith("expired:")):
                        yield {"ok": False, "input_expired": True}
                    elif not outcome.applied:
                        yield {"ok": False, "error": f"ControlSink: {outcome.reason}"}
                    else:
                        count = len(WAIST_INDICES)
                        payload["waist_position"][:] = self._sink_position[:count]
                        payload["arm_position"][:] = self._sink_position[count:]
                        if previous_arms is not None and step_seconds > 0:
                            # Use the admitted position and the same trajectory interval.
                            payload["arm_velocity"] = [
                                (position - float(previous)) / step_seconds
                                for position, previous in zip(payload["arm_position"], previous_arms)
                            ]
                        self._last_cmd_pub_ns = self._clock()
                        yield None

        res = self._link.send_command(payload, send_guard)
        if isinstance(res, dict) and res.get("ok"):
            with self._lock:
                self._command_sent_count += 1
        return res if isinstance(res, dict) else {"ok": False, "error": "invalid_reply"}

    def _relinquish_authority(self) -> None:
        with self._lock:
            self._engaged = False
            self._ready_after_release = False
            self._mapping.clear()
            self._operator_session_id = None
            self._last_ik = None
            self._generation += 1
            was_live = self._live_authority
        if was_live:
            if self._release_authority():
                with self._lock:
                    self._session_state, self._session_reason = "ready", "authority_released"
        else:
            with self._lock:
                self._session_state, self._session_reason = "ready", "authority_released"

    def _release_authority(self) -> bool:
        with self._lock:
            self._sink.reset()
            self._last_cmd_pub_ns = 0
        try:
            res = self._link.release(restore_walk=True)
            if not (isinstance(res, dict) and res.get("ok")):
                raise RuntimeError((res or {}).get("error") or "release_failed")
        except Exception as exc:
            with self._lock:
                self._first_fault = self._first_fault or f"authority release failed: {exc}"
                self._last_error = f"authority release failed: {exc}"
                self._release_failed = True
                self._mapping.clear()
                self._session_state, self._session_reason = "error", "release_failed"
            return False
        with self._lock:
            self._live_authority = False
            self._acquire_cleanup_pending = False
            self._last_hold_ns = None
            self._release_failed = False
            self._commanded_arms = None
            self._held_waist = None
        return True

    # ── PICO AR feedback publication ─────────────────────────────────────────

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
            requested = list(self._preview_targets) if ik is not None else []
            state_str = self._session_state
            reason = self._session_reason
            mode = self._mode
            engaged = self._engaged
            live_auth = self._live_authority
            op_id = self._operator_session_id
            mapping_epoch = self._mapping.epoch
            instance_id = self._bound_instance_id or canonical_instance(frame["instance_id"])

        intent_age_ms = max(0, int((now_ns - int(frame["received_monotonic_ns"])) // 1_000_000))
        feedback_age_ms = (
            round((now_ns - self._joint_stamp_ns) / 1e6, 2)
            if self._joint_stamp_ns is not None
            else 0
        )
        preview = ik is not None and not stale and measured_fk is not None and intent_age_ms < 300
        markers = [pt for pt in requested if all(abs(v) <= 4 for v in pt)] if preview else []
        vis = {
            "available": measured_fk is not None,
            "stale": bool(stale or measured_fk is None),
            "feedback_fresh": measured_fk is not None and not stale,
            "intent_age_ms": intent_age_ms,
            "feedback_age_ms": feedback_age_ms,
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
                "armed": mode == "live" and state_str not in ("error", "idle") and reason != "live_admission_lost",
                "ownership_held": live_auth,
                "output_active": live_auth and engaged,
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
        elif self._state_pub is not None:
            from std_msgs.msg import String

            self._state_pub.publish(String(data=json.dumps(feedback, allow_nan=False, separators=(",", ":"))))
        return feedback
