"""Tianyi 2.0 arms-only `motus.control/1` (`joint_position`) servo card for IK / armnavi.

Why a dedicated `arm_servo` card alongside the existing 26-DoF `servo` card:
- `servo` (`servo.py`) is a 26-DoF whole-upper-body VLA card (14 arm + 12 Inspire
  finger channels) that claims `x-resource: ["arm_l", "arm_r", "hand_l", "hand_r"]`
  and writes `/inspire_hand/ctrl/*` on every tick, uses shortened non-URDF joint
  names, and declares `frame: "base_link"`.
- `arm_servo` separates arm continuous control from whole-upper-body VLA:
  * **14-DoF arms only** (`x-resource: ["arm_l", "arm_r"]`) — never claims or
    writes `hand_l` / `hand_r`, so `eef_grasp` / `HandPlugin` stay completely free
    to pre-shape, grasp, hold, and release while `armnavi -> ik -> arm_servo` controls
    the arms.
  * **Exact URDF joint names** (`left_shoulder_pitch_joint..right_wrist_roll_joint`),
    matching `resource/tianyi2_model.urdf` and `StatePlugin` (`joints` card).
  * **`frame: "torso_link"`** (with `ik` inferring per-arm `tip_link` directly
    from the latched URDF chains: `left_palm_link`, `right_palm_link`) so `ik`
    chains contain zero non-active leg/waist joints.
  * **Latched URDF topic** (`/{ns}/arm_servo/urdf`) published via
    `common.control.LatchedUrdfPublisher` (RELIABLE + TRANSIENT_LOCAL), so ActuCore
    `ik` fetches Tianyi's URDF over DDS with zero path configuration.
  * **Dual-domain isolation**: subscribes `control/joint` on domain 42 (`ctx_core`)
    and publishes `/arm/cmd_pos` (`CmdSetMotorPosition`, rad) on domain 0
    (`ctx_tianyi`), gated by `common.control.ControlSink` + optional `dry_run`.
  * **Reuses `joints` card (`sensor/skeleton`)** for real-time joint feedback,
    avoiding canvas cycles.
"""

from __future__ import annotations

import json
import math
import threading
import time
from pathlib import Path

from common.control import ControlSink, LatchedUrdfPublisher, Verdict, parse_descriptor
from device import (
    LEFT_ARM_POSE_LIMITS_DEG,
    RIGHT_ARM_POSE_LIMITS_DEG,
    _RATED_MOTOR_CURRENT_A,
    _RELIABLE_QOS,
)

# ── Action space (exact URDF joint names) ────────────────────────────────────

LEFT_ARM_JOINTS = (
    "left_shoulder_pitch_joint",
    "left_shoulder_roll_joint",
    "left_shoulder_yaw_joint",
    "left_elbow_pitch_joint",
    "left_wrist_yaw_joint",
    "left_wrist_pitch_joint",
    "left_wrist_roll_joint",
)
RIGHT_ARM_JOINTS = (
    "right_shoulder_pitch_joint",
    "right_shoulder_roll_joint",
    "right_shoulder_yaw_joint",
    "right_elbow_pitch_joint",
    "right_wrist_yaw_joint",
    "right_wrist_pitch_joint",
    "right_wrist_roll_joint",
)
ARM_JOINT_NAMES = LEFT_ARM_JOINTS + RIGHT_ARM_JOINTS
DOF = len(ARM_JOINT_NAMES)  # 14

LEFT_ARM = slice(0, 7)
RIGHT_ARM = slice(7, 14)

ARM_MOTOR_BASE = {"left": 11, "right": 21}

ARM_STATUS_TOPIC = "/arm/status"
POWER_STATUS_TOPIC = "/power/board/key_status"
STATUS_MAX_AGE_S = 1.0
ALL_ARM_MOTOR_IDS = tuple(range(11, 18)) + tuple(range(21, 28))

# Control timing & speed bounds (basis):
# - ARM_SPEED_RANGE (0.2..1.5 rad/s): vendor /arm/cmd_pos motor speed envelope
#   shared with ArmPlugin & servo.py.
# - DEFAULT_ARM_SPEED (0.5 rad/s): conservative real-hardware streaming limit
#   verified on Tianyi 2.0 (10.100.129.72, 2026-12-23, 0 motor faults).
# - DEFAULT_EXPECTED_HZ (30.0 Hz) / MAX_HZ (50.0 Hz): matches ActuCore `ik`
#   streaming cadence (measured 27–33 ms timer ticks on Jetson).
# - WATCHDOG_MS (200 ms, ~6 ticks @ 30 Hz): chosen above measured 14–20 ms
#   cross-domain socket-bridge bursts and 150 ms IK command TTL cap (66 ms TTL
#   dropped 21.5% frames and caused 5 false watchdog holds on 10.100.129.72).
# - MAX_OBS_AGE_MS (300 ms, estimated — inherited from servo.py): enforced
#   fail-closed via `ControlSink(..., require_observation=True)` so stale
#   `/arm/status` + IK commands whose `obs_stamp_ms` is > 300 ms old are
#   rejected before reaching the motors (upstream `armnavi` also adopts this
#   budget for `max_eef_age_ms`).
# - `burst_velocity_window=True`: uses ControlSink's 0.6-tick (~20 ms @ 30 Hz)
#   default jitter slack, matching 14–20 ms socket-bridge bursts measured on
#   Tianyi 2.0 (`10.100.129.72`, 2026-12-23). Trade-off: over the 2-tick anchor
#   horizon short-term burst rate may reach `<= 1.30 × max_velocity` (~0.65 rad/s
#   at default `arm_speed=0.5`, bounded to `<= 1.15 ×` over the 4-tick retention
#   window), while `max_delta_per_step` reserves `_STEP_JITTER_HEADROOM=0.80` so
#   nominal-cadence streams remain `<= 0.80 × arm_speed`.
ARM_SPEED_RANGE = (0.2, 1.5)
DEFAULT_ARM_SPEED = 0.5
DEFAULT_EXPECTED_HZ = 30.0
MAX_HZ = 50.0
WATCHDOG_MS = 200
MAX_OBS_AGE_MS = 300

FRAME = "torso_link"
LEFT_TIP_LINK = "left_palm_link"
RIGHT_TIP_LINK = "right_palm_link"

_URDF_PATH = Path(__file__).resolve().parent / "resource" / "tianyi2_model.urdf"

# Reserve 20% per-step velocity headroom below `arm_speed` so normal Jetson 30 Hz
# timer jitter (27–33 ms between consecutive `stamp_ms` frames, observed on
# 10.100.129.72 at 07:24:10 UTC) never trips ControlSink's `max_velocity` check
# when IK saturates `max_delta_per_step`.
_STEP_JITTER_HEADROOM = 0.80


# Streaming-only inward shoulder-roll clamp (deg):
# `device.py` / `weigh.py` / URDF retain the full vendor mechanical range (-15..150 /
# -150..15 deg) because `weigh.py`'s hanging-arm `pose_deg` reaches ±5.6 deg safely.
# During forward-reaching streaming IK (`shoulder_pitch ≈ -60 deg`), motor 12 physically
# stalled against the torso cover at -3.6 deg (err=5 on 10.100.129.72, 2026-12-23), so
# `arm_servo` clamps its own streaming descriptor & ControlSink inward bound to ±2.0 deg.
_LEFT_SHOULDER_ROLL_MIN_DEG = -2.0
_RIGHT_SHOULDER_ROLL_MAX_DEG = 2.0


def _arm_limits_rad() -> tuple[list[float], list[float]]:
    """Streaming joint limits derived from `device.py`'s deg tables -> rad, with the
    streaming-only ±2.0 deg inward shoulder-roll clamp applied."""
    lower, upper = [], []
    for side_idx, table in enumerate((LEFT_ARM_POSE_LIMITS_DEG, RIGHT_ARM_POSE_LIMITS_DEG)):
        for j_idx, (lo_deg, hi_deg) in enumerate(table):
            lo = float(lo_deg)
            hi = float(hi_deg)
            if j_idx == 1:  # shoulder_roll
                if side_idx == 0:
                    lo = max(lo, _LEFT_SHOULDER_ROLL_MIN_DEG)
                else:
                    hi = min(hi, _RIGHT_SHOULDER_ROLL_MAX_DEG)
            lower.append(round(math.radians(lo), 6))
            upper.append(round(math.radians(hi), 6))
    return lower, upper


def build_descriptor(
    *,
    expected_hz: float = DEFAULT_EXPECTED_HZ,
    arm_speed: float = DEFAULT_ARM_SPEED,
    urdf_topic: str = "",
) -> dict:
    """Build and validate Tianyi 2.0's 14-DoF arms-only `motus.control/1` descriptor."""
    lower, upper = _arm_limits_rad()
    max_vel = [float(arm_speed)] * DOF
    # Floored integer-ms period * 0.80 jitter headroom guarantees `max_delta / dt <= max_vel`
    # even when upstream 30 Hz sender ticks jitter down to ~26.5 ms on Jetson.
    period = max(1, math.floor(1000.0 / float(expected_hz))) / 1000.0
    max_delta = [
        math.floor(v * period * _STEP_JITTER_HEADROOM * 1_000_000.0) / 1_000_000.0
        for v in max_vel
    ]

    raw = {
        "control_interface": "motus.control/1",
        "mode": "joint_position",
        "dof": DOF,
        "joint_names": list(ARM_JOINT_NAMES),
        "units": {"angle": "rad", "time": "s"},
        "frame": FRAME,
        "limits": {
            "lower": lower,
            "upper": upper,
            "max_velocity": max_vel,
            "max_delta_per_step": max_delta,
        },
        "groups": [
            {
                "name": "arm_l",
                "offset": 0,
                "count": 7,
                "unit": "rad",
                "resource": "arm_l",
            },
            {
                "name": "arm_r",
                "offset": 7,
                "count": 7,
                "unit": "rad",
                "resource": "arm_r",
            },
        ],
        "rate": {
            "expected_hz": float(expected_hz),
            "max_hz": MAX_HZ,
            "watchdog_ms": WATCHDOG_MS,
            "max_obs_age_ms": MAX_OBS_AGE_MS,
        },
        # Wrist FT sensors are not yet wired into this card's sink; report null honestly.
        "force_torque": None,
    }
    if urdf_topic:
        raw["urdf_topic"] = str(urdf_topic)
    parse_descriptor(raw)
    return raw


class TianyiArmServoPlugin:
    """14-DoF dual-arm streaming control card for ActuCore `ik` + `armnavi`.

    Deliberately inert at bundle startup (`start()` is a no-op except ensuring
    the latched URDF topic is ready when queried). Motion only starts when
    wired to a `control/joint` source on the canvas and started via MCP.
    """

    PREFIX = "arm_servo"

    def __init__(
        self,
        plugin_config: dict,
        namespace: str,
        ros2,
        *,
        urdf_path: Path | None = None,
        conflict=None,
    ):
        cfg = dict(plugin_config or {})
        self._ns = (namespace or "tianyi2").strip("/")
        self._ros2 = ros2
        self._conflict = conflict

        expected_hz = float(cfg.get("expected_hz", DEFAULT_EXPECTED_HZ))
        if not math.isfinite(expected_hz) or not 0.0 < expected_hz <= MAX_HZ:
            raise ValueError(f"arm_servo.expected_hz must be in (0, {MAX_HZ}], got {expected_hz!r}")
        arm_speed = float(cfg.get("arm_speed", DEFAULT_ARM_SPEED))
        if not math.isfinite(arm_speed) or not ARM_SPEED_RANGE[0] <= arm_speed <= ARM_SPEED_RANGE[1]:
            raise ValueError(
                f"arm_servo.arm_speed must be in [{ARM_SPEED_RANGE[0]}, {ARM_SPEED_RANGE[1]}] rad/s, "
                f"got {arm_speed!r}"
            )
        dry_run = cfg.get("dry_run", True)
        if type(dry_run) is not bool:
            raise ValueError("arm_servo.dry_run must be boolean")
        raw_slack = cfg.get("burst_jitter_slack_ticks", 0.6)
        if type(raw_slack) is bool or not isinstance(raw_slack, (int, float)):
            raise ValueError("arm_servo.burst_jitter_slack_ticks must be a finite number in [0.0, 1.0]")
        burst_slack = float(raw_slack)
        if not math.isfinite(burst_slack) or not (0.0 <= burst_slack <= 1.0):
            raise ValueError("arm_servo.burst_jitter_slack_ticks must be a finite number in [0.0, 1.0]")

        self._expected_hz = expected_hz
        self._arm_speed = arm_speed
        self._dry_run = dry_run
        self._burst_jitter_slack_ticks = burst_slack
        self._urdf_topic = f"/{self._ns}/arm_servo/urdf"
        self._urdf_path = Path(urdf_path) if urdf_path is not None else _URDF_PATH

        self._descriptor_raw = build_descriptor(
            expected_hz=self._expected_hz,
            arm_speed=self._arm_speed,
            urdf_topic=self._urdf_topic,
        )
        self._descriptor = parse_descriptor(self._descriptor_raw)

        self._lock = threading.RLock()
        self._sink_lock = threading.RLock()
        self._running = False
        self._paused = False
        self._stream_gen = 0
        self._input_topic = ""
        self._sink: ControlSink | None = None
        self._sub_node = None
        self._pub_node = None
        self._arm_pub = None
        self._safety_sub_error: str = ""

        self._urdf_node = None
        self._urdf_pub = LatchedUrdfPublisher(
            self._urdf_topic,
            urdf_path=self._urdf_path,
        )

        self._applied = 0
        self._dry_run_applied = 0
        self._safety_blocked = 0
        self._hold_commands = 0
        self._publish_fail_count = 0
        self._last_values: list[float] | None = None
        self._last_outcome: dict | None = None
        self._last_safety_error: str = ""
        self._apply_aborted: bool = False
        self._rejects: list[str] = []

        # Live domain-0 safety & feedback state (aligned with PR #790 head_servo).
        self._fb_lock = threading.Lock()
        self._arm_pos: dict[int, float] = {}
        self._arm_errors: dict[int, int] = {}
        self._arm_status_mono: float = 0.0
        self._power_status: dict | None = None
        self._power_status_mono: float = 0.0

    # ── Tool schema ──────────────────────────────────────────────────────────

    def get_tool(self) -> dict:
        return {
            "name": self.PREFIX,
            "type": "actuator",
            "multiInstance": False,
            "description": (
                "天轶2.0 双臂 14-DoF 连续位置伺服（motus.control/1 joint_position）："
                "仅控制双臂关节，不占用灵巧手通道，可直接连接 ActuCore ik 与 armnavi 卡片；"
                "自带 URDF 话题广播（urdf_topic）与 ControlSink 限位/看门狗安全门禁。"
                "默认 dry_run=true（演练模式），仅可通过 start 或 config 显式设置 dry_run=false 后向真机电机下发指令。"
            ),
            "topic_in": [
                {
                    "format": "control/joint",
                    "desc": (
                        "14维双臂目标关节角 "
                        "[left_shoulder_pitch_joint..left_wrist_roll_joint, "
                        "right_shoulder_pitch_joint..right_wrist_roll_joint] (rad)"
                    ),
                },
            ],
            "inputSchema": {
                "type": "object",
                "properties": {
                    "action": {
                        "type": "string",
                        "enum": ["start", "pause", "resume", "stop", "info", "config"],
                        "default": "info",
                    },
                    "input_topic": {
                        "type": "string",
                        "description": "上游 control/joint 话题（必须以 '/' 开头）",
                    },
                    "input_topics": {
                        "type": "array",
                        "items": {"type": "string"},
                        "description": "画布自动传入的输入话题列表",
                    },
                    "dry_run": {
                        "type": "boolean",
                        "description": "演练模式：通过全部安全校验但不向真机电机下发指令",
                    },
                    "arm_speed": {
                        "type": "number",
                        "minimum": ARM_SPEED_RANGE[0],
                        "maximum": ARM_SPEED_RANGE[1],
                        "description": "关节角速度上限 (rad/s，范围 [0.2, 1.5])",
                    },
                },
                "required": ["action"],
                "x-is-dangerous": True,
                # Arms only — leaves hand_l / hand_r free for HandPlugin grasp/hold!
                "x-resource": list(self._descriptor.resources),
                "x-hooks": {
                    "on_interrupt_all": {"action": "pause"},
                    "on_interrupt_motion": {"action": "pause"},
                },
                # Omit start/stop/config from x-action-params (matching PR #790 head_servo &
                # loco_servo) so decision_core omits lifecycle/config actions from LLM tool
                # exposure; canvas/MCP operators can still toggle `dry_run` via start/config,
                # and config.yaml ships `dry_run: true` by default (fail-closed).
                "x-action-params": {
                    "pause": {"params": [], "description": "暂停消费指令流并发送当前实测位置保持指令"},
                    "resume": {"params": [], "description": "恢复消费指令流"},
                    "info": {"params": [], "description": "查询状态、descriptor 与安全门禁统计"},
                },
            },
            "configSchema": {
                "type": "object",
                "properties": {
                    "dry_run": {
                        "type": "boolean",
                        "default": True,
                        "description": "演练模式（校验指令但不驱动真机电机，默认 true）",
                        "scope": "instance",
                    },
                    "arm_speed": {
                        "type": "number",
                        "default": DEFAULT_ARM_SPEED,
                        "minimum": ARM_SPEED_RANGE[0],
                        "maximum": ARM_SPEED_RANGE[1],
                        "description": "关节角速度上限 (rad/s)",
                        "scope": "instance",
                    },
                },
                "required": [],
            },
        }

    # ── Bundle lifecycle ─────────────────────────────────────────────────────

    def start(self):
        """Bundle lifecycle — inert until MCP start; publish latched URDF if ROS is ready."""
        self._ensure_urdf_published()

    def stop(self):
        """Shutdown hook: stop streaming and tear down the latched URDF node."""
        self._stop_stream()
        urdf_node = None
        with self._lock:
            urdf_node = self._urdf_node
            self._urdf_node = None
            self._urdf_pub.reset()
        if urdf_node is not None:
            try:
                if self._ros2 is not None and getattr(self._ros2, "executor_core", None) is not None:
                    self._ros2.executor_core.remove_node(urdf_node)
            except Exception:
                pass
            try:
                urdf_node.destroy_node()
            except Exception:
                pass

    def _ensure_urdf_published(self) -> bool:
        """Lazily create a persistent domain-42 node and publish (or refresh) latched URDF."""
        if self._ros2 is None or getattr(self._ros2, "ctx_core", None) is None:
            return False
        with self._lock:
            if self._urdf_node is None:
                try:
                    from rclpy.node import Node

                    node = Node("tianyi2_arm_servo_urdf", context=self._ros2.ctx_core)
                    if getattr(self._ros2, "executor_core", None) is not None:
                        self._ros2.executor_core.add_node(node)
                    self._urdf_node = node
                except Exception:
                    return False
            # Periodic refresh handles domain-bridge restarts (TRANSIENT_LOCAL latch
            # already serves late-joining subscribers on an unbroken DDS transport).
            return self._urdf_pub.republish_if_stale(self._urdf_node, interval_s=5.0)

    def reserves_arms(self) -> bool:
        """True while actively subscribed and unpaused (blocks discrete arm/arm_gesture races)."""
        with self._lock:
            return self._running and not self._paused

    # ── MCP dispatch ─────────────────────────────────────────────────────────

    def dispatch(self, action: str, args: dict) -> dict:
        args = args or {}
        if action == "start":
            return self._start_stream(args)
        if action == "stop":
            return self._stop_stream()
        if action == "pause":
            return self._pause()
        if action == "resume":
            return self._resume()
        if action == "info":
            return self._info()
        if action == "config":
            return self._config(args)
        return {"state": "error", "error": f"Unknown action: {action}"}

    @staticmethod
    def _validate_motion_args(args: dict) -> tuple[bool | None, float | None, str]:
        """Validate optional `dry_run` and `arm_speed` before mutating card state."""
        new_dry_run: bool | None = None
        if "dry_run" in args and args["dry_run"] is not None:
            val = args["dry_run"]
            if type(val) is not bool:
                return None, None, "dry_run must be boolean"
            new_dry_run = val

        new_speed: float | None = None
        if "arm_speed" in args and args["arm_speed"] is not None:
            try:
                if type(args["arm_speed"]) is bool:
                    raise TypeError("bool")
                spd = float(args["arm_speed"])
            except (TypeError, ValueError):
                return None, None, f"invalid arm_speed: {args['arm_speed']!r}"
            if not math.isfinite(spd) or not ARM_SPEED_RANGE[0] <= spd <= ARM_SPEED_RANGE[1]:
                return (
                    None,
                    None,
                    f"arm_speed must be in [{ARM_SPEED_RANGE[0]}, {ARM_SPEED_RANGE[1]}] rad/s",
                )
            new_speed = spd
        return new_dry_run, new_speed, ""

    def _config(self, args: dict) -> dict:
        # 1. Validate ALL arguments up front before mutating any state.
        new_dry_run, new_speed, err = self._validate_motion_args(args)
        if err:
            return {"state": "error", "error": err}

        # 2. Enforce lock order `_sink_lock -> _lock` (never acquire `_sink_lock` inside `_lock`).
        updated = {}
        with self._sink_lock:
            with self._lock:
                running = self._running
                was_dry_run = self._dry_run
                sink = self._sink

            # Transitioning dry_run True -> False while running must pass safety check and
            # re-anchor ControlSink to fresh measured arm joints so dry-run commands cannot
            # walk the slew baseline away from the stationary physical arm.
            if new_dry_run is False and running:
                pre_safety = self._safety_problem(require_fresh=True)
                if pre_safety:
                    return {"state": "error", "error": pre_safety}
                if was_dry_run and sink is not None:
                    measured = self._fresh_measured_arm_pose()
                    if measured is not None:
                        sink.rebase(measured[0] + measured[1])
                    else:
                        # No live arm pose yet: clear dry-run baseline so first live frame
                        # waits for fresh telemetry and rebases before applying.
                        sink.reset()

            new_desc_raw = None
            new_desc = None
            if new_speed is not None:
                new_desc_raw = build_descriptor(
                    expected_hz=self._expected_hz,
                    arm_speed=new_speed,
                    urdf_topic=self._urdf_topic,
                )
                new_desc = parse_descriptor(new_desc_raw)
                if sink is not None:
                    sink.reconfigure(new_desc)

            with self._lock:
                if new_dry_run is not None:
                    self._dry_run = new_dry_run
                    updated["dry_run"] = new_dry_run
                if new_speed is not None:
                    self._arm_speed = new_speed
                    self._descriptor_raw = new_desc_raw
                    self._descriptor = new_desc
                    updated["arm_speed"] = new_speed
        return {"status": "ok", "updated": updated, **self._info()}

    def _start_stream(self, args: dict) -> dict:
        topic = args.get("input_topic") or ""
        if not topic and isinstance(args.get("input_topics"), (list, tuple)) and args["input_topics"]:
            topic = args["input_topics"][0]
        topic = str(topic).strip()
        if not topic:
            return {
                "state": "error",
                "error": "未指定 input_topic：请在画布上将 ik 卡片的 control/joint 输出连到 arm_servo",
            }
        if not topic.startswith("/"):
            return {
                "state": "error",
                "error": f"input_topic 必须是绝对 ROS 话题路径（以 '/' 开头），收到 {topic!r}",
            }

        # Validate optional dry_run & arm_speed BEFORE any state mutation.
        arg_dry_run, arg_speed, err = self._validate_motion_args(args)
        if err:
            return {"state": "error", "error": err}

        self._ensure_urdf_published()

        if self._conflict is not None:
            problem = self._conflict()
            if problem:
                return {"state": "error", "error": str(problem)}

        effective_dry_run = arg_dry_run if arg_dry_run is not None else self._dry_run
        if not effective_dry_run:
            # Domain-0 safety subscriptions open in `_open(topic)` below; reject any already-latched
            # fault here, while `_on_message` enforces `require_fresh=True` on every live command.
            pre_safety = self._safety_problem(require_fresh=False)
            if pre_safety:
                return {"state": "error", "error": pre_safety}

        delegate_config = False
        delegate_info = False
        prev_state = None
        my_gen = 0
        with self._sink_lock:
            with self._lock:
                if self._running:
                    if topic == self._input_topic:
                        if arg_dry_run is not None or arg_speed is not None:
                            delegate_config = True
                        else:
                            delegate_info = True
                    else:
                        return {"state": "error", "error": "arm_servo 正在运行，切换 input_topic 前请先 stop"}
                else:
                    prev_state = (
                        self._dry_run,
                        self._arm_speed,
                        self._descriptor_raw,
                        self._descriptor,
                    )
                    if arg_dry_run is not None:
                        self._dry_run = arg_dry_run
                    if arg_speed is not None:
                        self._arm_speed = arg_speed
                        self._descriptor_raw = build_descriptor(
                            expected_hz=self._expected_hz,
                            arm_speed=self._arm_speed,
                            urdf_topic=self._urdf_topic,
                        )
                        self._descriptor = parse_descriptor(self._descriptor_raw)

                    self._sink = ControlSink(
                        self._descriptor,
                        self._apply,
                        on_watchdog=self._hold,
                        require_observation=True,
                        burst_velocity_window=True,
                        burst_jitter_slack_ticks=self._burst_jitter_slack_ticks,
                        allow_inward_recovery=True,
                    )
                    measured = self._fresh_measured_arm_pose()
                    if measured is not None:
                        self._sink.rebase(measured[0] + measured[1])
                    self._stream_gen += 1
                    my_gen = self._stream_gen
                    self._input_topic = topic
                    self._last_outcome = None
                    self._rejects.clear()
                    self._paused = False

        # Delegate outside `_sink_lock` / `_lock` so lock order is never inverted.
        if delegate_config:
            return self._config(args)
        if delegate_info:
            return self._info()

        try:
            self._open(topic)
        except Exception as exc:
            self._stop_stream()
            if prev_state is not None:
                with self._sink_lock:
                    with self._lock:
                        (
                            self._dry_run,
                            self._arm_speed,
                            self._descriptor_raw,
                            self._descriptor,
                        ) = prev_state
            return {"state": "error", "error": f"启动 arm_servo 失败：{exc}"}

        aborted_by_stop = False
        with self._sink_lock:
            with self._lock:
                if self._stream_gen != my_gen or self._sink is None:
                    aborted_by_stop = True
                else:
                    self._running = True
        if aborted_by_stop:
            self._stop_stream()
            return self._info()

        print(
            f"[arm_servo] streaming {topic} -> /arm/cmd_pos "
            f"(14-DoF, frame={FRAME}, dry_run={self._dry_run})",
            flush=True,
        )
        return self._info()

    def _pause(self) -> dict:
        with self._sink_lock:
            with self._lock:
                if not self._running:
                    return {"state": "idle"}
                self._paused = True
            # Hold inside `_sink_lock` so an in-flight `_on_message` cannot publish
            # a target command AFTER the feedback-anchored hold command.
            self._hold()
        return self._info()

    def _resume(self) -> dict:
        if self._conflict is not None:
            problem = self._conflict()
            if problem:
                return {"state": "error", "error": str(problem)}
        if not self._dry_run:
            pre_safety = self._safety_problem(require_fresh=True)
            if pre_safety:
                return {"state": "error", "error": pre_safety}
        with self._sink_lock:
            with self._lock:
                if not self._running or self._sink is None:
                    return {"state": "error", "error": "arm_servo 未启动，请先在画布启动后再 resume"}
                sink = self._sink
            # Re-anchor slew baseline BEFORE clearing `_paused` so no command slips in
            # against a stale pre-pause baseline. In live mode without fresh feedback,
            # reset the sink so `_on_message` refuses commands until `/arm/status` arrives.
            measured = self._fresh_measured_arm_pose()
            if measured is not None:
                sink.rebase(measured[0] + measured[1])
            elif not self._dry_run:
                sink.reset()
            with self._lock:
                self._paused = False
        return self._info()

    def _stop_stream(self) -> dict:
        with self._sink_lock:
            with self._lock:
                was_running = self._running
                topic = self._input_topic
                self._stream_gen += 1
                self._running = False
                self._paused = False
            try:
                self._hold()
            except Exception as exc:
                print(f"[arm_servo] WARNING: hold during stop failed ({exc})", flush=True)
            with self._lock:
                self._input_topic = ""
                sink = self._sink
                self._sink = None
                sub_node, self._sub_node = self._sub_node, None
                pub_node, self._pub_node = self._pub_node, None
                self._arm_pub = None
            if sink is not None:
                sink.reset()
        with self._fb_lock:
            self._safety_sub_error = ""

        for node, executor in (
            (sub_node, getattr(self._ros2, "executor_core", None)),
            (pub_node, getattr(self._ros2, "executor_tianyi", None)),
        ):
            if node is None:
                continue
            try:
                if executor is not None:
                    executor.remove_node(node)
            except Exception:
                pass
            try:
                node.destroy_node()
            except Exception:
                pass

        if was_running:
            print(f"[arm_servo] stopped ({topic})", flush=True)
        return {"state": "idle"}

    def _info(self) -> dict:
        self._ensure_urdf_published()
        with self._sink_lock:
            with self._lock:
                sink = self._sink
                running = self._running
                paused = self._paused
                topic = self._input_topic
                last = dict(self._last_outcome) if self._last_outcome else None
                rejects = list(self._rejects)
                applied = self._applied
                dry_applied = self._dry_run_applied
                safety_blocked = self._safety_blocked
                hold_commands = self._hold_commands
                safety_error = self._last_safety_error
                last_vals = list(self._last_values) if self._last_values is not None else None
            sink_stats = sink.stats() if sink is not None else None
        return {
            "state": ("paused" if paused else "running") if running else "idle",
            "input": topic,
            "urdf_topic": self._urdf_topic,
            "urdf_published": self._urdf_pub.published,
            "dry_run": self._dry_run,
            "arm_speed": self._arm_speed,
            "effective_max_arm_speed": round(
                self._arm_speed * (1.0 + self._burst_jitter_slack_ticks / 2.0), 3
            ),
            "control_interface": self._descriptor_raw,
            "committed_window_ms": int(1000.0 / self._expected_hz),
            "applied": applied,
            "dry_run_applied": dry_applied,
            "safety_blocked": safety_blocked,
            "hold_commands": hold_commands,
            "last_safety_error": safety_error,
            "last_values": last_vals,
            "sink": sink_stats,
            "last_outcome": last,
            "recent_rejects": rejects,
        }

    # ── Dual-domain ROS plumbing ─────────────────────────────────────────────

    def _open(self, topic: str):
        from rclpy.node import Node
        from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
        from std_msgs.msg import String
        from bodyctrl_msgs.msg import CmdSetMotorPosition

        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            durability=DurabilityPolicy.VOLATILE,
        )

        # Build domain-0 publisher & safety subscriptions FIRST so `_arm_pub` is ready
        # before any domain-42 command callback can fire, and clean up locals on any failure.
        pub_node = None
        sub_node = None
        pub_added = False
        sub_added = False
        try:
            pub_node = Node("tianyi2_arm_servo_pub", context=self._ros2.ctx_tianyi)
            arm_pub = pub_node.create_publisher(CmdSetMotorPosition, "/arm/cmd_pos", _RELIABLE_QOS)
            sub_errors: list[str] = []
            try:
                from bodyctrl_msgs.msg import MotorStatusMsg
                pub_node.create_subscription(
                    MotorStatusMsg, ARM_STATUS_TOPIC, self._on_arm_status, _RELIABLE_QOS
                )
            except Exception as exc:
                sub_errors.append(f"无法订阅 {ARM_STATUS_TOPIC} ({exc})")
            try:
                from bodyctrl_msgs.msg import PowerBoardKeyStatus
                pub_node.create_subscription(
                    PowerBoardKeyStatus, POWER_STATUS_TOPIC, self._on_power_status, _RELIABLE_QOS
                )
            except Exception as exc:
                sub_errors.append(f"无法订阅 {POWER_STATUS_TOPIC} ({exc})")
            with self._fb_lock:
                self._safety_sub_error = "; ".join(sub_errors)
            if sub_errors and not self._dry_run:
                raise RuntimeError(f"安全状态订阅初始化失败（fail-closed）：{'; '.join(sub_errors)}")

            with self._lock:
                self._pub_node = pub_node
                self._arm_pub = arm_pub
            self._ros2.executor_tianyi.add_node(pub_node)
            pub_added = True

            sub_node = Node("tianyi2_arm_servo_sub", context=self._ros2.ctx_core)
            sub_node.create_subscription(String, topic, self._on_message, qos)
            sub_node.create_timer(WATCHDOG_MS / 2000.0, self._tick)
            with self._lock:
                self._sub_node = sub_node
            self._ros2.executor_core.add_node(sub_node)
            sub_added = True
        except Exception:
            with self._lock:
                if self._sub_node is sub_node:
                    self._sub_node = None
                if self._pub_node is pub_node:
                    self._pub_node = None
                    self._arm_pub = None
            for node, added, executor in (
                (sub_node, sub_added, getattr(self._ros2, "executor_core", None)),
                (pub_node, pub_added, getattr(self._ros2, "executor_tianyi", None)),
            ):
                if node is None:
                    continue
                if added and executor is not None:
                    try:
                        executor.remove_node(node)
                    except Exception:
                        pass
                try:
                    node.destroy_node()
                except Exception:
                    pass
            raise

    def _on_message(self, message):
        try:
            raw_data = getattr(message, "data", "")
            if not isinstance(raw_data, str) or len(raw_data) > 16384:
                self._record(Verdict.REJECTED.value, "载荷过长或非字符串")
                return
            payload = json.loads(raw_data)
        except Exception as exc:
            self._record(Verdict.REJECTED.value, f"无法解析的载荷: {exc}")
            return
        if not isinstance(payload, dict):
            self._record(Verdict.REJECTED.value, "载荷必须为 JSON 对象")
            return

        with self._sink_lock:
            with self._lock:
                sink = self._sink
                running = self._running
                paused = self._paused
                dry_run = self._dry_run
            if sink is None or not running or paused:
                return
            # Check safety gate BEFORE sink.submit() so blocked commands NEVER advance
            # ControlSink._last_values or overwrite _last_outcome to APPLIED.
            if not dry_run:
                problem = self._safety_problem()
                if problem:
                    with self._lock:
                        self._safety_blocked += 1
                        self._last_safety_error = problem
                    self._record(Verdict.ABORTED.value, problem)
                    return
                # On cold-start first live frame (once /arm/status has arrived), rebase
                # ControlSink onto the physical measured arm joints so the very first
                # command is step-clamped against reality.
                if not sink.has_baseline:
                    measured = self._fresh_measured_arm_pose()
                    if measured is None:
                        msg = "等待完整的 14-DoF 双臂实测关节角（/arm/status），拒绝无基线首帧下发"
                        with self._lock:
                            self._safety_blocked += 1
                            self._last_safety_error = msg
                        self._record(Verdict.ABORTED.value, msg)
                        return
                    sink.rebase(measured[0] + measured[1])
            self._apply_aborted = False
            outcome = sink.submit(payload)
            if self._apply_aborted:
                # `_apply` intercepted a mid-submit safety fault or publish failure;
                # restore sink baseline to physical reality so `_last_values` never
                # advances to an unsent command.
                measured = self._fresh_measured_arm_pose()
                if measured is not None:
                    sink.rebase(measured[0] + measured[1])
                else:
                    sink.reset()
                return
        self._record(outcome.verdict.value, outcome.reason, outcome.warnings)

    def _tick(self):
        # Periodically refresh the latched URDF topic (throttled internally to 5 s)
        # so a restarted domain-42 socket bridge recovers the latch without needing info().
        self._ensure_urdf_published()
        with self._sink_lock:
            with self._lock:
                sink = self._sink
                running = self._running
                paused = self._paused
            if sink is None or not running or paused:
                return
            outcome = sink.tick()
        if outcome is not None:
            self._record(outcome.verdict.value, outcome.reason)

    def _record(self, verdict: str, reason: str = "", warnings=None):
        entry = {"verdict": verdict, "reason": reason, "at_ms": int(time.time() * 1000)}
        if warnings:
            entry["warnings"] = list(warnings)
        with self._lock:
            self._last_outcome = entry
            if verdict in (Verdict.REJECTED.value, Verdict.ABORTED.value):
                self._rejects.append(f"{verdict}: {reason}")
                del self._rejects[:-10]

    # ── Domain-0 safety & feedback callbacks ─────────────────────────────────

    def _on_arm_status(self, message) -> None:
        now = time.monotonic()
        saw_arm_motor = False
        with self._fb_lock:
            for s in getattr(message, "status", ()) or ():
                try:
                    mid = int(s.name)
                    err = int(getattr(s, "error", 0) or 0)
                except (TypeError, ValueError):
                    continue
                if mid not in ALL_ARM_MOTOR_IDS:
                    continue
                saw_arm_motor = True
                # Always record motor fault code even if `pos` is non-finite.
                self._arm_errors[mid] = err
                try:
                    pos = float(s.pos)
                except (TypeError, ValueError):
                    continue
                if math.isfinite(pos):
                    self._arm_pos[mid] = pos
            if saw_arm_motor:
                self._arm_status_mono = now

    def _on_power_status(self, message) -> None:
        now = time.monotonic()
        def _flag(obj):
            return bool(getattr(obj, "data", obj))
        with self._fb_lock:
            self._power_status = {
                "is_estop": _flag(getattr(message, "is_estop", False)),
                "is_remote_estop": _flag(getattr(message, "is_remote_estop", False)),
                "is_power_on": _flag(getattr(message, "is_power_on", True)),
            }
            self._power_status_mono = now

    def _safety_problem(self, *, require_fresh: bool = True) -> str:
        """Fail-closed check against live e-stop, power-off, stale telemetry, and arm motor faults."""
        now = time.monotonic()
        with self._fb_lock:
            sub_error = self._safety_sub_error
            power = dict(self._power_status) if self._power_status is not None else None
            power_mono = self._power_status_mono
            arm_errors = dict(self._arm_errors)
            arm_mono = self._arm_status_mono

        if sub_error:
            return f"安全状态订阅不可用（{sub_error}），拒绝下发双臂伺服指令"

        power_fresh = power is not None and (now - power_mono) <= STATUS_MAX_AGE_S
        arm_fresh = bool(arm_mono) and (now - arm_mono) <= STATUS_MAX_AGE_S

        if require_fresh and not power_fresh:
            return f"等待新鲜的本体电源/急停状态（{POWER_STATUS_TOPIC} 超时或未收到），拒绝下发双臂伺服指令"
        if require_fresh and not arm_fresh:
            return f"等待新鲜的双臂电机状态（{ARM_STATUS_TOPIC} 超时或未收到），拒绝下发双臂伺服指令"

        if power is not None:
            if power.get("is_estop") or power.get("is_remote_estop"):
                return "急停已触发，拒绝下发双臂伺服指令"
            if not power.get("is_power_on", True):
                return "本体未上电，拒绝下发双臂伺服指令"
        if arm_errors:
            faulted = sorted(mid for mid, err in arm_errors.items() if err != 0)
            if faulted:
                return f"双臂电机存在故障码（motor_ids={faulted}），拒绝下发指令"
        return ""

    def _fresh_measured_arm_pose(self) -> tuple[list[float], list[float]] | None:
        now = time.monotonic()
        with self._fb_lock:
            if not self._arm_status_mono or (now - self._arm_status_mono) > STATUS_MAX_AGE_S:
                return None
            if not all(mid in self._arm_pos for mid in ALL_ARM_MOTOR_IDS):
                return None
            left = [self._arm_pos[11 + i] for i in range(7)]
            right = [self._arm_pos[21 + i] for i in range(7)]
            return left, right

    # ── Hardware command output ──────────────────────────────────────────────

    def _apply(self, values, gripper):
        """Invoked only for commands that passed every check in `ControlSink`."""
        del gripper  # Arms-only card; hands are owned by HandPlugin.
        with self._lock:
            if self._paused or not self._running:
                self._apply_aborted = True
                return
            dry_run = self._dry_run
            arm_speed = self._arm_speed
            if dry_run:
                self._last_values = [float(v) for v in values]
                self._dry_run_applied += 1
                return
        problem = self._safety_problem()
        if problem:
            self._apply_aborted = True
            with self._lock:
                self._safety_blocked += 1
                self._last_safety_error = problem
            self._record(Verdict.ABORTED.value, problem)
            return
        if not self._publish_arms(values[LEFT_ARM], values[RIGHT_ARM], arm_speed=arm_speed):
            self._apply_aborted = True
            self._record(Verdict.ABORTED.value, "双臂指令发布失败（/arm/cmd_pos publish error）")
            return
        with self._lock:
            self._last_values = [float(v) for v in values]
            self._applied += 1
            self._last_safety_error = ""

    def _publish_arms(self, left, right, *, arm_speed: float | None = None) -> bool:
        publisher = self._arm_pub
        if publisher is None:
            return False
        try:
            from bodyctrl_msgs.msg import CmdSetMotorPosition, SetMotorPosition

            spd = float(self._arm_speed if arm_speed is None else arm_speed)
            message = CmdSetMotorPosition()
            commands = []
            for base_id, pose in ((ARM_MOTOR_BASE["left"], left), (ARM_MOTOR_BASE["right"], right)):
                for i, radians in enumerate(pose):
                    cmd = SetMotorPosition()
                    motor_id = base_id + i
                    cmd.name = motor_id
                    cmd.pos = float(radians)
                    cmd.spd = spd
                    cmd.cur = _RATED_MOTOR_CURRENT_A[motor_id]
                    commands.append(cmd)
            message.cmds = commands
            publisher.publish(message)
            return True
        except Exception as exc:
            with self._lock:
                self._publish_fail_count += 1
                n_fail = self._publish_fail_count
            if n_fail == 1 or n_fail % 100 == 0:
                print(
                    f"[arm_servo] WARNING: /arm/cmd_pos publish failed (#{n_fail}: {exc})",
                    flush=True,
                )
            return False

    def _hold(self):
        """Hold current pose on pause / watchdog expiry / stop.

        Following PR #790 (`head_servo`), when fresh `/arm/status` feedback is
        available (and not in dry_run or active fault/e-stop/power-off), publish
        a single feedback-anchored position command at the measured joint angles
        so the controller halts immediately instead of coasting to a prior
        lookahead target.

        Safety-gate nuance: we pass `require_fresh=False` to `_safety_problem`
        here so a transient `/power/board/key_status` gap does NOT disable the
        watchdog brake while `/arm/status` is still live (leaving motors chasing
        an old target is worse than commanding the current measured angles). Any
        latched e-stop, power-off, motor fault, or subscription error still
        blocks `_hold()` unconditionally.
        """
        with self._lock:
            if self._dry_run or self._arm_pub is None:
                return
        hold_problem = self._safety_problem(require_fresh=False)
        if hold_problem:
            self._record(Verdict.ABORTED.value, f"hold skipped: {hold_problem}")
            return
        measured = self._fresh_measured_arm_pose()
        if measured is None:
            return
        left, right = measured
        if self._publish_arms(left, right, arm_speed=ARM_SPEED_RANGE[0]):
            with self._lock:
                self._hold_commands += 1
                sink = self._sink
            # Re-anchor sink baseline to the measured pose the arm was just pinned to
            # (caller already holds `_sink_lock` via `tick()` / `_pause()` / `_stop_stream()`).
            if sink is not None:
                try:
                    sink.rebase(left + right)
                except ValueError:
                    pass
