"""Tianyi 2.0 head continuous angular velocity servo: domain 42 twist -> domain 0 /head/cmd_pos.

Consumes `motus.control/1` `twist` messages (e.g. from ActuCore `navi` in
`rotate_to` mode) on domain 42 (`ctx_core`) and converts angular velocity
`(wy, wz)` into bounded position increments on domain 0 (`ctx_tianyi`):

- `wy` (index 4): head pitch angular velocity, rad/s, down-positive
  (matches Tianyi motor 2 `head_pitch_joint` and `HeadPlugin` convention).
- `wz` (index 5): head yaw angular velocity, rad/s, left-positive
  (matches Tianyi motor 3 `head_yaw_joint` and `HeadPlugin` convention).
- `vx`, `vy`, `vz`, `wx` are pinned to `[0, 0]` in the descriptor so `navi`
  automatically disables linear translation and enables pitch + yaw following.

No motion occurs on bundle startup; only MCP `action: "start"` subscribes.
"""

from __future__ import annotations

import copy
import json
import math
import re
import threading
import time

from common.control import ControlSink, parse_descriptor
from device import _RATED_MOTOR_CURRENT_A

HEAD_CMD_TOPIC = "/head/cmd_pos"
HEAD_STATUS_TOPIC = "/head/status"
POWER_STATUS_TOPIC = "/power/board/key_status"

# Safety & timing thresholds (explicit provenance):
# - WATCHDOG_MS / MAX_OBS_AGE_MS: estimated for head (carried over from Tianyi
#   loco_servo.py, 500 ms / 600 ms); MAX_OBS_AGE_MS > WATCHDOG_MS allows one
#   camera+VOP pipeline latency (~150-300 ms) on a fresh command while watchdog
#   still stops the head if commands cease for 500 ms.
# - STATUS_MAX_AGE_S: conservative 1.0 s freshness gate for /head/status and
#   /power/board/key_status (both publish >=10 Hz on Tianyi domain 0).
WATCHDOG_MS = 500
MAX_OBS_AGE_MS = 600
STATUS_MAX_AGE_S = 1.0
MAX_HZ = 30.0
DEFAULT_HZ = 15.0

# Tianyi 2.0 head motor IDs & rated currents (imported from device._RATED_MOTOR_CURRENT_A).
MOTOR_ROLL = 1
MOTOR_PITCH = 2
MOTOR_YAW = 3
RATED_HEAD_CURRENT_A = {
    mid: _RATED_MOTOR_CURRENT_A[mid]
    for mid in (MOTOR_ROLL, MOTOR_PITCH, MOTOR_YAW)
}

# Mechanical hard stops from Tianyi 2.0 head specification.
HARD_PITCH_MIN_DEG = -25.0
HARD_PITCH_MAX_DEG = 25.0
HARD_YAW_MIN_DEG = -90.0
HARD_YAW_MAX_DEG = 90.0

# Conservative default soft limits (estimated margin before mechanical hard stops;
# empirically measured on Tianyi 2.0 that pushing against -25 deg upward pitch
# triggers motor 2 over_current).
DEFAULT_PITCH_MIN_DEG = -18.0
DEFAULT_PITCH_MAX_DEG = 22.0
DEFAULT_YAW_MIN_DEG = -85.0
DEFAULT_YAW_MAX_DEG = 85.0

# Default velocity/acceleration/lead bounds validated on Tianyi 2.0 (15 Hz head
# following without overshoot or motor over-current).
DEFAULT_MAX_WY = 0.6
DEFAULT_MAX_WZ = 1.0
MAX_WY_CEILING = 1.5
MAX_WZ_CEILING = 2.0
DEFAULT_ANGULAR_ACCEL = 3.0
DEFAULT_MAX_LEAD_DEG = 8.0
MIN_MOTOR_SPD = 0.25


def _positive(value, name: str, ceiling: float | None = None) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"head_servo.{name} must be a positive finite number")
    val = float(value)
    if not math.isfinite(val) or val <= 0.0:
        raise ValueError(f"head_servo.{name} must be a positive finite number")
    if ceiling is not None and val > ceiling:
        raise ValueError(f"head_servo.{name} must be <= {ceiling:g}")
    return val


def _finite_range(low, high, hard_low: float, hard_high: float, name: str) -> tuple[float, float]:
    for val in (low, high):
        if isinstance(val, bool) or not isinstance(val, (int, float)) or not math.isfinite(float(val)):
            raise ValueError(f"head_servo.{name} limits must be finite numbers")
    lo, hi = float(low), float(high)
    if lo >= hi:
        raise ValueError(f"head_servo.{name}_min_deg must be < {name}_max_deg")
    if lo < hard_low or hi > hard_high:
        raise ValueError(
            f"head_servo.{name} limits [{lo:g}, {hi:g}] exceed hardware [{hard_low:g}, {hard_high:g}]")
    return lo, hi


def build_descriptor(hz: float = DEFAULT_HZ, max_wy: float = DEFAULT_MAX_WY,
                     max_wz: float = DEFAULT_MAX_WZ,
                     angular_acceleration: float = DEFAULT_ANGULAR_ACCEL) -> dict:
    """Build the `motus.control/1` descriptor advertised to `navi`."""
    hz = _positive(hz, "expected_hz", MAX_HZ)
    max_wy = _positive(max_wy, "max_wy", MAX_WY_CEILING)
    max_wz = _positive(max_wz, "max_wz", MAX_WZ_CEILING)
    accel = _positive(angular_acceleration, "angular_acceleration")
    step = accel / hz
    return {
        "control_interface": "motus.control/1",
        "mode": "twist",
        "dof": 6,
        "joint_names": ["vx", "vy", "vz", "wx", "wy", "wz"],
        "frame": "head_link",
        "units": {"linear": "m/s", "angular": "rad/s", "time": "s"},
        "limits": {
            "lower": [0.0, 0.0, 0.0, 0.0, -max_wy, -max_wz],
            "upper": [0.0, 0.0, 0.0, 0.0, max_wy, max_wz],
            "min_magnitude": [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            "max_delta_per_step": [step, step, step, step, step, step],
            "zero_immediate": True,
        },
        "groups": [{"name": "head", "offset": 0, "count": 6,
                    "unit": "rad/s", "resource": "head"}],
        "rate": {
            "max_hz": MAX_HZ,
            "expected_hz": hz,
            "watchdog_ms": WATCHDOG_MS,
            "max_obs_age_ms": MAX_OBS_AGE_MS,
        },
        "force_torque": None,
    }


def _clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


def _next_stamp_ms() -> int:
    # The sink's lower bound is inclusive. Exclude the transition millisecond.
    return int(time.time() * 1000) + 1


def _validated_input_topic(args: dict) -> str:
    """Validate the same wiring before spawning a worker and before subscribing."""
    topic = args.get("input_topic")
    if "input_topics" in args:
        topics = args["input_topics"]
        if not isinstance(topics, list) or len(topics) != 1:
            raise ValueError("input_topics must contain one control/head_velocity topic")
        if "input_topic" in args and topic != topics[0]:
            raise ValueError("input_topic and input_topics disagree")
        topic = topics[0]
    if not isinstance(topic, str) or not topic.strip():
        raise ValueError("input_topic is required; connect a control/head_velocity source")
    topic = topic.strip()
    if not re.fullmatch(r"(?:/[A-Za-z_][A-Za-z0-9_]*)+", topic):
        raise ValueError("input_topic must be an absolute ROS topic")
    if topic.endswith("/navi/cmd"):
        raise ValueError("input_topic must use Navi head_cmd, not the chassis cmd port")
    return topic


def _head_stream_problem(payload, descriptor) -> str | None:
    if not isinstance(payload, dict):
        return "head command must be an object"
    # Legacy port 0 yaw is ambiguous between descriptor echoes. A remapped
    # port 0 needs both per-frame head tags, regardless of earlier messages.
    if payload.get("source") == "mcp__actucore__navi" and (
            payload.get("format") != "control/head_velocity" or payload.get("resource") != "head"):
        return "ambiguous or chassis Navi cmd cannot drive the head; connect head_cmd"
    echo = payload.get("control_interface", {})
    if not isinstance(echo, dict):
        return "control_interface must be an object"
    for key in ("control_interface", "mode", "dof", "joint_names"):
        if key in echo and echo[key] != descriptor[key]:
            return f"control_interface.{key} conflicts with head twist"
    for prefix, fields in (("", payload), ("control_interface.", echo)):
        units = fields.get("units", {})
        if not isinstance(units, dict):
            return f"{prefix}units must be an object"
        for key, expected in descriptor["units"].items():
            if key in units and units[key] != expected:
                return f"{prefix}units.{key} must be {expected}"
        if "format" in fields and fields["format"] != "control/head_velocity":
            return f"{prefix}format must be control/head_velocity"
        for key in ("frame", "frame_id"):
            if key in fields and fields[key] != "head_link":
                return f"{prefix}{key} must match head_link"
        if "resource" in fields and fields["resource"] != "head":
            return f"{prefix}resource must target the head"
        groups = fields.get("groups", [])
        if not isinstance(groups, list):
            return f"{prefix}groups must target the head"
        for index, group in enumerate(groups):
            if (not isinstance(group, dict) or group.get("resource", "head") != "head"
                    or group.get("format", "control/head_velocity") != "control/head_velocity"
                    or group.get("frame", "head_link") != "head_link"
                    or group.get("frame_id", "head_link") != "head_link"):
                return f"{prefix}groups[{index}] must target the head"
    return None


class HeadServoPlugin:
    """Continuous head pitch/yaw angular-velocity servo for Tianyi 2.0."""

    PREFIX = "head_servo"

    def __init__(self, config: dict, namespace: str, ros2, conflict=None):
        self._cfg = dict(config or {})
        self._ns = namespace
        self._ros2 = ros2
        self._conflict = conflict or (lambda: "")
        self._lock = threading.RLock()

        self._hz = _positive(self._cfg.get("expected_hz", DEFAULT_HZ),
                             "expected_hz", MAX_HZ)
        self._angular_accel = _positive(
            self._cfg.get("angular_acceleration", DEFAULT_ANGULAR_ACCEL),
            "angular_acceleration")
        self._max_wy = _positive(self._cfg.get("max_wy", DEFAULT_MAX_WY),
                                 "max_wy", MAX_WY_CEILING)
        self._max_wz = _positive(self._cfg.get("max_wz", DEFAULT_MAX_WZ),
                                 "max_wz", MAX_WZ_CEILING)
        self._pitch_min_deg, self._pitch_max_deg = _finite_range(
            self._cfg.get("pitch_min_deg", DEFAULT_PITCH_MIN_DEG),
            self._cfg.get("pitch_max_deg", DEFAULT_PITCH_MAX_DEG),
            HARD_PITCH_MIN_DEG, HARD_PITCH_MAX_DEG, "pitch")
        self._yaw_min_deg, self._yaw_max_deg = _finite_range(
            self._cfg.get("yaw_min_deg", DEFAULT_YAW_MIN_DEG),
            self._cfg.get("yaw_max_deg", DEFAULT_YAW_MAX_DEG),
            HARD_YAW_MIN_DEG, HARD_YAW_MAX_DEG, "yaw")
        self._max_lead_deg = _positive(
            self._cfg.get("max_lead_deg", DEFAULT_MAX_LEAD_DEG),
            "max_lead_deg", 30.0)
        dry_run = self._cfg.get("dry_run", True)
        if not isinstance(dry_run, bool):
            raise ValueError("head_servo.dry_run must be boolean")
        self._dry_run = dry_run

        self._descriptor = build_descriptor(
            self._hz, self._max_wy, self._max_wz, self._angular_accel)
        self._parsed_descriptor = parse_descriptor(self._descriptor)

        self._running = False
        self._paused = False
        self._holding_state = ""
        self._watchdog_hold_published = False
        self._waiting_for_command = False
        self._events: list[dict] = []
        self._input_topic = ""
        self._sink = None
        self._sub_node = None
        self._cmd_sub = None
        self._pub_node = None
        self._cmd_pub = None
        self._watchdog_stop = threading.Event()
        self._watchdog_thread: threading.Thread | None = None

        self._head_status: dict[int, dict] = {}
        self._head_status_at: float | None = None
        self._power_status: dict = {}
        self._power_status_at: float | None = None

        self._target_rad: dict[int, float] | None = None
        self._moving_cmd = False
        self._last_apply_at: float | None = None
        self._last_command: list[float] = [0.0] * 6
        self._last: dict | None = None
        self._last_error = ""
        self._counts = {
            "received": 0,
            "accepted": 0,
            "published": 0,
            "dry_run_commands": 0,
            "rejected": 0,
            "dropped": 0,
            "holds": 0,
            "blocked": 0,
            "publish_errors": 0,
        }

    # ── tool schema ──────────────────────────────────────────────────────────

    def get_tool(self) -> dict:
        tool = {
            "name": "head_servo",
            "type": "actuator",
            "multiInstance": False,
            "description": (
                "天轶2.0 头部连续角速度伺服：接收 navi（rotate_to）的 twist 速度流，"
                "按 wy（俯仰下正上负）和 wz（偏航左正右负）平滑积分驱动头部跟踪目标；"
                "默认空跑（dry_run=true）。"
            ),
            "inputSchema": {
                "type": "object",
                "required": ["action"],
                "properties": {
                    "action": {
                        "type": "string",
                        "enum": ["start", "stop", "pause", "resume", "info", "config"],
                    },
                    "input_topic": {"type": "string"},
                },
                "x-resource": ["head"],
                "x-is-dangerous": True,
                "x-hooks": {
                    "on_interrupt_motion": {"action": "pause"},
                    "on_interrupt_all": {"action": "pause"},
                },
                # `start`/`stop`/`config` are absent on purpose: agent-core expands
                # each entry into an LLM-callable function. `start` needs a canvas-
                # wired `input_topic`, and `config` can flip `dry_run` to false —
                # only the operator via the canvas gear form should arm physical
                # head motion.
                "x-action-params": {
                    "pause": {"params": [], "description": "暂停头部伺服并保持当前姿态"},
                    "resume": {"params": [], "description": "恢复头部伺服"},
                    "info": {"params": [], "description": "查看头部伺服状态、限位与计数"},
                },
            },
            "topic_in": [{
                "format": "control/head_velocity",
                "desc": "motus.control/1 twist 头部角速度流（使用 wy 俯仰与 wz 偏航；vx/vy/vz/wx 置零）",
            }],
            "configSchema": {
                "type": "object",
                "properties": {
                    "dry_run": {
                        "type": "boolean",
                        "default": self._dry_run,
                        "description": "空跑：照常接收、检查与计数，但不下发 /head/cmd_pos。",
                    },
                    "max_wy": {
                        "type": "number",
                        "default": self._max_wy,
                        "exclusiveMinimum": 0,
                        "maximum": MAX_WY_CEILING,
                        "description": "头部俯仰最大角速度（rad/s），默认 0.6。",
                    },
                    "max_wz": {
                        "type": "number",
                        "default": self._max_wz,
                        "exclusiveMinimum": 0,
                        "maximum": MAX_WZ_CEILING,
                        "description": "头部偏航最大角速度（rad/s），默认 1.0。",
                    },
                    "angular_acceleration": {
                        "type": "number",
                        "default": self._angular_accel,
                        "exclusiveMinimum": 0,
                        "description": "头部角加速度上限（rad/s²），默认 3.0；决定每步增量上限。",
                    },
                    "pitch_min_deg": {
                        "type": "number",
                        "default": self._pitch_min_deg,
                        "minimum": HARD_PITCH_MIN_DEG,
                        "maximum": HARD_PITCH_MAX_DEG,
                        "description": "俯仰软下限（度，负为抬头），硬件范围 [-25, 25]。",
                    },
                    "pitch_max_deg": {
                        "type": "number",
                        "default": self._pitch_max_deg,
                        "minimum": HARD_PITCH_MIN_DEG,
                        "maximum": HARD_PITCH_MAX_DEG,
                        "description": "俯仰软上限（度，正为低头），硬件范围 [-25, 25]。",
                    },
                    "yaw_min_deg": {
                        "type": "number",
                        "default": self._yaw_min_deg,
                        "minimum": HARD_YAW_MIN_DEG,
                        "maximum": HARD_YAW_MAX_DEG,
                        "description": "偏航软下限（度，负为右转），硬件范围 [-90, 90]。",
                    },
                    "yaw_max_deg": {
                        "type": "number",
                        "default": self._yaw_max_deg,
                        "minimum": HARD_YAW_MIN_DEG,
                        "maximum": HARD_YAW_MAX_DEG,
                        "description": "偏航软上限（度，正为左转），硬件范围 [-90, 90]。",
                    },
                    "max_lead_deg": {
                        "type": "number",
                        "default": self._max_lead_deg,
                        "exclusiveMinimum": 0,
                        "maximum": 30.0,
                        "description": "位置前瞻钳位上限（度），防止目标角超前实际角导致甩尾。",
                    },
                },
            },
        }
        # configSchema alone does not advertise a dispatchable config action.
        # Copy the constraints/descriptions into the action schema, but never the
        # form defaults: the canvas gear form saves and sends them as `config`.
        action_settings = copy.deepcopy(tool["configSchema"]["properties"])
        for field in action_settings.values():
            field.pop("default", None)
        tool["inputSchema"]["properties"].update(action_settings)
        return tool

    # ── lifecycle ────────────────────────────────────────────────────────────

    def start(self):
        """Bundle lazy-start hook, intentionally inert."""

    def reserves_head(self) -> bool:
        with self._lock:
            return self._running and not self._paused

    def dispatch(self, action: str, args: dict):
        args = args or {}
        if action == "start":
            return self._start(args)
        if action == "stop":
            return self.stop()
        if action == "pause":
            return self._pause()
        if action == "resume":
            return self._resume()
        if action == "info":
            return self._info()
        if action == "config":
            return self._config(args)
        return None

    def _validate_config(self, args: dict):
        dry_run = args.get("dry_run", self._dry_run)
        if not isinstance(dry_run, bool):
            return None, "head_servo.dry_run must be boolean"
        try:
            max_wy = _positive(args.get("max_wy", self._max_wy), "max_wy", MAX_WY_CEILING)
            max_wz = _positive(args.get("max_wz", self._max_wz), "max_wz", MAX_WZ_CEILING)
            pitch_min, pitch_max = _finite_range(
                args.get("pitch_min_deg", self._pitch_min_deg),
                args.get("pitch_max_deg", self._pitch_max_deg),
                HARD_PITCH_MIN_DEG, HARD_PITCH_MAX_DEG, "pitch")
            yaw_min, yaw_max = _finite_range(
                args.get("yaw_min_deg", self._yaw_min_deg),
                args.get("yaw_max_deg", self._yaw_max_deg),
                HARD_YAW_MIN_DEG, HARD_YAW_MAX_DEG, "yaw")
            max_lead = _positive(args.get("max_lead_deg", self._max_lead_deg),
                                 "max_lead_deg", 30.0)
            angular_accel = _positive(
                args.get("angular_acceleration", self._angular_accel),
                "angular_acceleration")
            descriptor = build_descriptor(self._hz, max_wy, max_wz, angular_accel)
            parsed = parse_descriptor(descriptor)
        except ValueError as exc:
            return None, str(exc)
        return (dry_run, max_wy, max_wz, pitch_min, pitch_max,
                yaw_min, yaw_max, max_lead, angular_accel, descriptor, parsed), None

    def _commit_config(self, validated):
        (dry_run, max_wy, max_wz, pitch_min, pitch_max,
         yaw_min, yaw_max, max_lead, angular_accel, descriptor, parsed) = validated
        self._dry_run = dry_run
        self._max_wy = max_wy
        self._max_wz = max_wz
        self._pitch_min_deg, self._pitch_max_deg = pitch_min, pitch_max
        self._yaw_min_deg, self._yaw_max_deg = yaw_min, yaw_max
        self._max_lead_deg = max_lead
        self._angular_accel = angular_accel
        self._descriptor = descriptor
        self._parsed_descriptor = parsed

    def _config(self, args: dict) -> dict:
        with self._lock:
            was_dry_run = self._dry_run
            validated, err = self._validate_config(args)
            if err:
                return {"state": "error", "error": err}
            new_dry_run = validated[0]
            parsed = validated[-1]
            if self._sink is not None:
                try:
                    self._sink.reconfigure(parsed)
                except ValueError as exc:
                    return {"state": "error", "error": str(exc)}
            # Switching live -> dry_run while actively owning the head must brake
            # before silencing /head/cmd_pos so firmware does not coast to
            # max_lead_deg. Never publish when paused (another card may own the head).
            if self._running and not self._paused and not was_dry_run and new_dry_run:
                self._hold(source="config")
            self._commit_config(validated)
            if was_dry_run != self._dry_run:
                self._target_rad = None
                self._last_apply_at = None
                self._last_command = [0.0] * 6
                self._watchdog_hold_published = False
                self._rearm()
        return self._info()

    def _rearm(self):
        if self._sink is not None:
            self._sink.rearm(min_stamp_ms=_next_stamp_ms())
            self._sink.rebase([0.0] * 6)
            # Keep arbitration and sequence history. A dry or already braked
            # command must not generate a new watchdog hold after resume.
            self._waiting_for_command = not self._moving_cmd

    def _new_sink(self) -> ControlSink:
        sink = ControlSink(
            self._parsed_descriptor,
            self._apply,
            on_watchdog=self._hold,
            on_abort=self._hold,
            hold_on_command_expiry=True,
            require_observation=True,
            max_ttl_ms=WATCHDOG_MS,
            future_tolerance_ms=50,
            min_stamp_ms=_next_stamp_ms(),
        )
        sink.rebase([0.0] * 6)
        return sink

    def _start(self, args: dict) -> dict:
        try:
            topic = _validated_input_topic(args)
        except ValueError as exc:
            return {"state": "error", "error": str(exc)}

        with self._lock:
            if self._running:
                if self._input_topic != topic:
                    return {"state": "error", "error": "stop before changing input_topic"}
                return self._config(args)
            conflict = self._conflict()
            if conflict:
                return {"state": "error", "error": conflict}
            validated, err = self._validate_config(args)
            if err:
                return {"state": "error", "error": err}
            try:
                self._open_ros(topic)
            except Exception as exc:
                cmd_sub, self._cmd_sub = self._cmd_sub, None
                self._destroy_subscription(cmd_sub)
                return {"state": "error", "error": f"head_servo ROS init failed: {exc}"}
            self._commit_config(validated)
            self._sink = self._new_sink()
            self._waiting_for_command = False
            self._input_topic = topic
            self._running = True
            self._paused = False
            self._holding_state = ""
            self._watchdog_hold_published = False
            self._target_rad = None
            self._moving_cmd = False
            self._last_apply_at = None
            self._last_command = [0.0] * 6
            self._last = None
            self._last_error = ""
            self._start_watchdog()
        print(f"[head_servo] streaming from {topic} (dry_run={self._dry_run})", flush=True)
        return self._info()

    def stop(self) -> dict:
        with self._lock:
            if not self._running:
                return {"state": "idle"}
            was_paused = self._paused
            self._running = False
            self._paused = False
            self._holding_state = ""
            self._watchdog_hold_published = False
            # Only publish a stop hold if head_servo still owns the head; when
            # paused, ownership was already released to head / head_gesture.
            if not was_paused:
                self._hold(source="stop")
            self._moving_cmd = False
            self._last_command = [0.0] * 6
            self._last_apply_at = None
            self._target_rad = None
            self._sink = None
            topic = self._input_topic
            self._input_topic = ""
            cmd_sub, self._cmd_sub = self._cmd_sub, None
            self._watchdog_stop.set()
            watchdog, self._watchdog_thread = self._watchdog_thread, None
        # Tear down subscription and watchdog outside _lock; keep persistent
        # domain-0/domain-42 nodes intact so executor_tianyi/executor_core spin
        # threads are never disrupted by concurrent remove_node/destroy_node.
        self._destroy_subscription(cmd_sub)
        if watchdog is not None and watchdog is not threading.current_thread():
            watchdog.join(timeout=1.0)
        print(f"[head_servo] stopped ({topic})", flush=True)
        return {"state": "idle"}

    def _announce(self, event: str, reason: str = "") -> dict:
        """Emit an unthrottled state-transition announcement (not per-command)."""
        entry = {
            "event": event,
            "reason": reason,
            "ts_ms": int(time.time() * 1000),
        }
        self._events.append(entry)
        if len(self._events) > 32:
            del self._events[:-32]
        msg = f"[head_servo] {event}" + (f": {reason}" if reason else "")
        print(msg, flush=True)
        return entry

    def _pause(self) -> dict:
        with self._lock:
            if not self._running:
                return {"state": "idle"}
            was_paused = self._paused
            self._paused = True
            self._holding_state = "paused"
            self._watchdog_hold_published = False
            if not was_paused:
                self._hold(source="pause")
                self._rearm()
                self._announce("paused", "explicit pause")
        return self._info()

    def _resume(self) -> dict:
        with self._lock:
            if not self._running:
                return {"state": "idle", "message": "head_servo is not running"}
            conflict = self._conflict()
            if conflict:
                return {"state": "error", "error": conflict}
            if not self._paused:
                return self._info()
            self._paused = False
            self._holding_state = ""
            self._watchdog_hold_published = False
            self._target_rad = None
            self._last_apply_at = None
            self._rearm()
            self._announce("resumed_from_pause", "explicit resume")
        return self._info()

    def _info(self) -> dict:
        with self._lock:
            state = ("paused" if self._running and self._paused
                     else "running" if self._running else "idle")
            descriptor = copy.deepcopy(self._descriptor)
            descriptor["dry_run"] = self._dry_run
            status_age = (round(time.monotonic() - self._head_status_at, 3)
                          if self._head_status_at is not None else None)
            actual_deg = None
            if all(mid in self._head_status for mid in (MOTOR_ROLL, MOTOR_PITCH, MOTOR_YAW)):
                actual_deg = {
                    "roll": round(math.degrees(self._head_status[MOTOR_ROLL]["pos"]), 2),
                    "pitch": round(math.degrees(self._head_status[MOTOR_PITCH]["pos"]), 2),
                    "yaw": round(math.degrees(self._head_status[MOTOR_YAW]["pos"]), 2),
                }
            target_deg = (
                {
                    "roll": round(math.degrees(self._target_rad[MOTOR_ROLL]), 2),
                    "pitch": round(math.degrees(self._target_rad[MOTOR_PITCH]), 2),
                    "yaw": round(math.degrees(self._target_rad[MOTOR_YAW]), 2),
                }
                if self._target_rad is not None else None
            )
            motor_errors = {
                mid: self._head_status[mid]["error"]
                for mid in (MOTOR_ROLL, MOTOR_PITCH, MOTOR_YAW)
                if mid in self._head_status and self._head_status[mid]["error"] != 0
            }
            return {
                "state": state,
                "input_topic": self._input_topic,
                "topic_in": (
                    [{"topic": self._input_topic, "format": "control/head_velocity"}]
                    if self._input_topic
                    else [{"format": "control/head_velocity"}]
                ),
                "dry_run": self._dry_run,
                "control_interface": descriptor,
                "limits_deg": {
                    "pitch": [self._pitch_min_deg, self._pitch_max_deg],
                    "yaw": [self._yaw_min_deg, self._yaw_max_deg],
                    "max_lead": self._max_lead_deg,
                },
                "head_status_age_s": status_age,
                "actual_deg": actual_deg,
                "target_deg": target_deg,
                "motor_errors": motor_errors,
                "last_command": list(self._last_command),
                "last": copy.deepcopy(self._last),
                "holding_state": self._holding_state,
                "events": copy.deepcopy(self._events),
                "counts": dict(self._counts),
                # Never return top-level "error" from info(): main.py flags any
                # truthy "error" field as MCP isError=True even when running.
                "last_error": self._last_error,
            }

    # ── ROS 2 wiring ─────────────────────────────────────────────────────────

    def _open_ros(self, topic: str):
        from bodyctrl_msgs.msg import (
            CmdSetMotorPosition,
            MotorStatusMsg,
            PowerBoardKeyStatus,
        )
        from rclpy.node import Node
        from rclpy.qos import (
            DurabilityPolicy,
            HistoryPolicy,
            QoSProfile,
            ReliabilityPolicy,
        )
        from std_msgs.msg import String

        cmd_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            durability=DurabilityPolicy.VOLATILE,
        )
        reliable_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
            durability=DurabilityPolicy.VOLATILE,
        )

        # Persistent domain-0 node (never removed/destroyed on stop) so
        # executor_tianyi is never disturbed and /head/status stays warm.
        if self._pub_node is None:
            pub_node = Node("tianyi2_head_servo_pub", context=self._ros2.ctx_tianyi)
            try:
                cmd_pub = pub_node.create_publisher(
                    CmdSetMotorPosition, HEAD_CMD_TOPIC, reliable_qos)
                pub_node.create_subscription(
                    MotorStatusMsg, HEAD_STATUS_TOPIC, self._on_head_status, reliable_qos)
                pub_node.create_subscription(
                    PowerBoardKeyStatus, POWER_STATUS_TOPIC, self._on_power_status, reliable_qos)
                self._ros2.executor_tianyi.add_node(pub_node)
            except Exception:
                if hasattr(pub_node, "destroy_node"):
                    try:
                        pub_node.destroy_node()
                    except Exception:
                        pass
                raise
            self._pub_node = pub_node
            self._cmd_pub = cmd_pub

        # Persistent domain-42 node (added once to executor_core, never
        # removed/destroyed on stop); only the subscription is created on start
        # and destroyed on stop.
        if self._sub_node is None:
            sub_node = Node("tianyi2_head_servo_sub", context=self._ros2.ctx_core)
            self._ros2.executor_core.add_node(sub_node)
            self._sub_node = sub_node
        self._destroy_subscription(self._cmd_sub)
        self._cmd_sub = self._sub_node.create_subscription(
            String, topic, self._on_message, cmd_qos)

    def _destroy_subscription(self, sub):
        if sub is None:
            return
        destroyed = False
        # Prefer node.destroy_subscription() first so real rclpy subscriptions
        # are unregistered from Node._subscriptions before destroying the handle;
        # BridgedSubscription returns False here and falls through to sub.destroy().
        if self._sub_node is not None and hasattr(self._sub_node, "destroy_subscription"):
            try:
                destroyed = bool(self._sub_node.destroy_subscription(sub))
            except Exception:
                destroyed = False
        if not destroyed and hasattr(sub, "destroy"):
            try:
                sub.destroy()
            except Exception:
                pass
        if self._sub_node is not None:
            bridged = self._sub_node.__dict__.get("_bridged_subscriptions")
            if isinstance(bridged, list):
                try:
                    bridged.remove(sub)
                except ValueError:
                    pass

    def _start_watchdog(self):
        self._watchdog_stop = threading.Event()
        stop_ev = self._watchdog_stop

        def _loop():
            interval = min(0.05, 1.0 / self._hz)
            while not stop_ev.wait(interval):
                self._tick()

        thread = threading.Thread(target=_loop, name="tianyi-head-servo-wd", daemon=True)
        self._watchdog_thread = thread
        thread.start()

    # ── callbacks & control execution ────────────────────────────────────────

    def _on_head_status(self, msg):
        now = time.monotonic()
        with self._lock:
            valid = False
            for motor in msg.status:
                mid = int(motor.name)
                if mid in (MOTOR_ROLL, MOTOR_PITCH, MOTOR_YAW):
                    pos = float(motor.pos)
                    if not math.isfinite(pos):
                        self._head_status.pop(mid, None)
                        continue
                    self._head_status[mid] = {
                        "pos": pos,
                        "speed": float(motor.speed),
                        "current": float(motor.current),
                        "error": int(motor.error),
                        "at": now,
                    }
                    valid = True
            if valid:
                self._head_status_at = now

    def _on_power_status(self, msg):
        now = time.monotonic()
        with self._lock:
            self._power_status = {
                "is_estop": bool(msg.is_estop.data),
                "is_remote_estop": bool(msg.is_remote_estop.data),
                "is_power_on": bool(msg.is_power_on.data),
            }
            self._power_status_at = now

    def _handle_safety_block(self, err: str, sink=None) -> None:
        self._last_command = [0.0] * 6
        self._target_rad = None
        self._last_apply_at = None
        self._last_error = err
        self._last = {"verdict": "BLOCKED", "reason": err}
        if not self._dry_run:
            self._counts["blocked"] += 1
        if sink is not None:
            sink.rebase([0.0] * 6)

    def _on_message(self, message):
        with self._lock:
            sink = self._sink
            if sink is None or not self._running or self._paused:
                return
            self._counts["received"] += 1
            try:
                payload = json.loads(message.data)
            except (ValueError, TypeError) as exc:
                self._counts["rejected"] += 1
                self._last_error = f"invalid JSON: {exc}"
                return
            # Preflight hardware/power safety BEFORE submitting to ControlSink so
            # blocked commands never advance the slew baseline or mark sink active.
            err = self._safety_check(time.monotonic())
            if err:
                self._handle_safety_block(err, sink=sink)
                return
            problem = _head_stream_problem(payload, self._descriptor)
            if problem:
                self._counts["rejected"] += 1
                self._last_error = problem
                self._last = {"verdict": "REJECTED", "reason": problem}
                return
            outcome = sink.submit(payload)
            if outcome.applied:
                if self._last is not None and self._last.get("verdict") in ("BLOCKED", "ERROR"):
                    self._last_command = [0.0] * 6
                    self._target_rad = None
                    self._last_apply_at = None
                    sink.rebase([0.0] * 6)
                else:
                    self._counts["accepted"] += 1
            elif outcome.verdict.value == "dropped":
                self._counts["dropped"] += 1
                self._last = {"verdict": "DROPPED", "reason": outcome.reason or ""}
            else:
                self._counts["rejected"] += 1
                self._last = {"verdict": outcome.verdict.value.upper(), "reason": outcome.reason or ""}
                if outcome.reason:
                    self._last_error = outcome.reason

    def _tick(self):
        with self._lock:
            sink = self._sink
            if sink is None or not self._running or self._paused or self._waiting_for_command:
                return
            sink.tick()

    def _safety_check(self, now: float, *, require_fresh: bool = True) -> str | None:
        """Return a block reason, or None when a command may be published.

        `require_fresh=False` is for the brake hold: a hold anchors to the last
        known feedback and is exactly the brake that must still fire when
        `/head/status` goes stale. An explicit e-stop, power-off or motor fault
        still blocks it.
        """
        if require_fresh and (self._power_status_at is None or (now - self._power_status_at) > STATUS_MAX_AGE_S):
            return f"head_servo waiting for fresh {POWER_STATUS_TOPIC}"
        if self._power_status.get("is_estop") or self._power_status.get("is_remote_estop"):
            return "head_servo blocked: emergency stop is active"
        if self._power_status.get("is_power_on") is not True:
            return "head_servo blocked: robot power is off"
        if require_fresh and (self._head_status_at is None or (now - self._head_status_at) > STATUS_MAX_AGE_S):
            return "head_servo waiting for fresh /head/status"
        for mid in (MOTOR_ROLL, MOTOR_PITCH, MOTOR_YAW):
            st = self._head_status.get(mid)
            if st is None:
                return f"head_servo missing motor {mid} in /head/status"
            if require_fresh and (now - st.get("at", 0.0)) > STATUS_MAX_AGE_S:
                return f"head_servo waiting for fresh motor {mid} in /head/status"
            if st["error"] != 0:
                return f"head_servo motor {mid} fault (error={st['error']})"
        return None

    def _apply(self, values: list[float], _raw: dict | None = None):
        """Convert validated 6-DOF twist `[0, 0, 0, 0, wy, wz]` into head position."""
        now = time.monotonic()
        wy = float(values[4])
        wz = float(values[5])

        err = self._safety_check(now)
        if err:
            self._handle_safety_block(err)
            return

        self._waiting_for_command = False
        self._last_command = [0.0, 0.0, 0.0, 0.0, wy, wz]
        target = self._integrate_target(wy, wz, now)
        self._watchdog_hold_published = False
        if self._holding_state == "watchdog_hold":
            self._holding_state = ""
            self._announce(
                "resumed_from_watchdog",
                "fresh command received after watchdog hold",
            )

        if self._dry_run:
            self._counts["dry_run_commands"] += 1
            self._last_error = ""
            self._last = {"verdict": "DRY_RUN", "reason": ""}
            return

        # Zero velocity anchors target to actual angle; publish one feedback-anchored
        # brake hold right after active motion so firmware does not finish the 8-deg
        # lead target, then stay silent on repeated zero keepalives. Keep _moving_cmd
        # set if publishing fails so the next zero command or watchdog retries braking.
        if abs(wy) < 1e-6 and abs(wz) < 1e-6:
            if self._moving_cmd:
                if self._publish_head_pos(
                    roll_rad=target[MOTOR_ROLL],
                    pitch_rad=target[MOTOR_PITCH],
                    yaw_rad=target[MOTOR_YAW],
                    pitch_spd=MIN_MOTOR_SPD,
                    yaw_spd=MIN_MOTOR_SPD,
                    verdict="HOLD",
                    reason="zero velocity",
                ):
                    self._moving_cmd = False
            else:
                self._last_error = ""
                self._last = {"verdict": "HOLD", "reason": "zero velocity"}
            return

        if self._publish_head_pos(
            roll_rad=target[MOTOR_ROLL],
            pitch_rad=target[MOTOR_PITCH],
            yaw_rad=target[MOTOR_YAW],
            pitch_spd=max(MIN_MOTOR_SPD, abs(wy)),
            yaw_spd=max(MIN_MOTOR_SPD, abs(wz)),
        ):
            self._moving_cmd = True

    def _integrate_target(self, wy: float, wz: float, now: float) -> dict[int, float] | None:
        if not all(mid in self._head_status for mid in (MOTOR_ROLL, MOTOR_PITCH, MOTOR_YAW)):
            return None

        actual = {
            mid: self._head_status[mid]["pos"]
            for mid in (MOTOR_ROLL, MOTOR_PITCH, MOTOR_YAW)
        }
        if self._target_rad is None:
            self._target_rad = dict(actual)
        else:
            self._target_rad[MOTOR_ROLL] = actual[MOTOR_ROLL]

        if abs(wy) < 1e-6 and abs(wz) < 1e-6:
            # Explicit zero: anchor target to actual feedback (anti-windup).
            self._target_rad[MOTOR_PITCH] = actual[MOTOR_PITCH]
            self._target_rad[MOTOR_YAW] = actual[MOTOR_YAW]
            self._last_apply_at = now
            return self._target_rad

        if self._last_apply_at is None:
            dt = 1.0 / self._hz
        else:
            dt = _clamp(now - self._last_apply_at, 1.0 / (self._hz * 4.0), 0.25)
        self._last_apply_at = now

        pitch_min = math.radians(self._pitch_min_deg)
        pitch_max = math.radians(self._pitch_max_deg)
        yaw_min = math.radians(self._yaw_min_deg)
        yaw_max = math.radians(self._yaw_max_deg)
        max_lead = math.radians(self._max_lead_deg)

        # If actual feedback starts outside soft limits (e.g. after head.look_at
        # or tightened config), never push further outward and never snap an
        # uncommanded axis or violate max_lead_deg when recovering inward.
        eff_pitch_min = min(pitch_min, actual[MOTOR_PITCH])
        eff_pitch_max = max(pitch_max, actual[MOTOR_PITCH])
        eff_yaw_min = min(yaw_min, actual[MOTOR_YAW])
        eff_yaw_max = max(yaw_max, actual[MOTOR_YAW])

        next_pitch = _clamp(self._target_rad[MOTOR_PITCH] + wy * dt, eff_pitch_min, eff_pitch_max)
        next_yaw = _clamp(self._target_rad[MOTOR_YAW] + wz * dt, eff_yaw_min, eff_yaw_max)

        next_pitch = _clamp(next_pitch, actual[MOTOR_PITCH] - max_lead,
                            actual[MOTOR_PITCH] + max_lead)
        next_yaw = _clamp(next_yaw, actual[MOTOR_YAW] - max_lead,
                          actual[MOTOR_YAW] + max_lead)

        self._target_rad[MOTOR_PITCH] = next_pitch
        self._target_rad[MOTOR_YAW] = next_yaw
        return self._target_rad

    def _publish_head_pos(self, *, roll_rad: float, pitch_rad: float, yaw_rad: float,
                          pitch_spd: float, yaw_spd: float,
                          verdict: str = "APPLIED", reason: str = "") -> bool:
        if self._cmd_pub is None:
            return False
        try:
            from bodyctrl_msgs.msg import CmdSetMotorPosition, SetMotorPosition
            msg = CmdSetMotorPosition()
            cmds = []
            for motor_id, pos, spd in (
                (MOTOR_ROLL, roll_rad, MIN_MOTOR_SPD),
                (MOTOR_PITCH, pitch_rad, pitch_spd),
                (MOTOR_YAW, yaw_rad, yaw_spd),
            ):
                cmd = SetMotorPosition()
                cmd.name = motor_id
                cmd.pos = float(pos)
                cmd.spd = float(spd)
                cmd.cur = RATED_HEAD_CURRENT_A[motor_id]
                cmds.append(cmd)
            msg.cmds = cmds
            self._cmd_pub.publish(msg)
            self._counts["published"] += 1
            self._last_error = ""
            self._last = {"verdict": verdict, "reason": reason}
            return True
        except Exception as exc:
            self._counts["publish_errors"] += 1
            self._last_error = f"publish failed: {exc}"
            self._last = {"verdict": "ERROR", "reason": self._last_error}
            return False

    def _hold(self, source: str = "watchdog"):
        """Watchdog / pause / stop hold: anchor target to current feedback and publish hold."""
        self._counts["holds"] += 1
        self._last_command = [0.0] * 6
        self._last_apply_at = None
        if self._sink is not None:
            self._sink.rebase([0.0] * 6)
        has_status = all(mid in self._head_status for mid in (MOTOR_ROLL, MOTOR_PITCH, MOTOR_YAW))
        if has_status:
            self._target_rad = {
                mid: self._head_status[mid]["pos"]
                for mid in (MOTOR_ROLL, MOTOR_PITCH, MOTOR_YAW)
            }
        else:
            self._target_rad = None

        already_held = (source == "watchdog" and self._watchdog_hold_published)
        if source == "watchdog" and self._running and not self._paused:
            if self._holding_state != "watchdog_hold":
                self._holding_state = "watchdog_hold"
                self._announce("watchdog_hold", "command stream timeout or abort")

        if self._dry_run:
            self._moving_cmd = False
            if source == "watchdog":
                self._watchdog_hold_published = True
            return
        if self._cmd_pub is None or already_held:
            return

        now = time.monotonic()
        # Freshness of /head/status must not suppress the brake: the hold is
        # anchored to the last known feedback and fires precisely when feedback
        # stops arriving. E-stop, power-off and motor faults still block it.
        err = self._safety_check(now, require_fresh=False)
        if err:
            if self._counts["published"] > 0 or self._moving_cmd:
                self._counts["blocked"] += 1
                self._last_error = f"{source} hold blocked: {err}"
                self._last = {"verdict": "BLOCKED", "reason": self._last_error}
            return

        if self._target_rad is None:
            return
        if self._publish_head_pos(
            roll_rad=self._target_rad[MOTOR_ROLL],
            pitch_rad=self._target_rad[MOTOR_PITCH],
            yaw_rad=self._target_rad[MOTOR_YAW],
            pitch_spd=MIN_MOTOR_SPD,
            yaw_spd=MIN_MOTOR_SPD,
            verdict="HOLD",
            reason=f"{source} hold",
        ):
            self._moving_cmd = False
            if source == "watchdog":
                self._watchdog_hold_published = True
