"""EngineAI T800 head continuous angular velocity servo: domain 42 twist -> domain 69 /motion/joint_override_command.

`head` in device.py is the call-shaped path (`look`, `nod`, one `tools/call`
per motion). This card is the stream-shaped path, the head counterpart of
`unitree/r1/loco_servo.py`: a policy (ActuCore `navi`'s `head_cmd` port)
streams a `motus.control/1` `twist` on domain 42 (`ctx_core`), and the card
turns angular velocity `(wy, wz)` into bounded head joint position targets on
domain 69 (`ctx_robot`):

- `wy` (index 4): head pitch angular velocity, rad/s, down-positive
  (matches T800 `J23_HEAD_PITCH` and `HeadActuatorPlugin` convention: up < 0, down > 0).
- `wz` (index 5): head yaw angular velocity, rad/s, left-positive
  (matches T800 `J24_HEAD_YAW` and `HeadActuatorPlugin` convention: left > 0, right < 0).
- `vx`, `vy`, `vz`, `wx` are pinned to `[0, 0]` in the descriptor so `navi`
  automatically disables linear translation and enables pitch + yaw following.

No motion occurs on bundle startup; only MCP `action: "start"` subscribes.
Hardware output requires T800 to be in `lower_body_balance` mode and releases
head joint override (`weight=0.0`) on pause, stop, interrupt, or safety block.

── velocity in, position out ──────────────────────────────────────────────

R1's chassis takes a velocity, so `loco_servo` forwards one. T800's head is
only reachable through `JointOverrideCommand`, which carries a **position**.
So the twist is integrated into a target angle by a fixed-rate control loop
(`control_rate_hz`, default 100 Hz) that is independent of the input rate
(`expected_hz`, ~15 Hz from vision). That loop is the reason this file is
longer than R1's; `ControlSink` still owns admission, step clamping and the
command watchdog, exactly as on R1.

`max_lead_deg` bounds how far the integrated target may run ahead of the
measured angle. Without it a head that is slower than the command (or briefly
blocked) accumulates lead, and when the command reverses the joint keeps
swinging the old way until the target crosses back — the "甩尾" seen on the
first rig runs.

── an explicit command outranks the stream ────────────────────────────────

Same rule as R1 (README_dev § "x-resource is a label, not a lock"): when a
person or the LLM drives the head — or anything else that moves joints — the
bundle calls `pause_for_explicit_command()` first, which releases the override
before that command runs. The servo never refuses an explicit command. If the
release itself fails, `motion_active()` turns true and the bundle's ordinary
"motion output is active" gate refuses the explicit command instead: fail
closed, not fight over the joints.

The descriptor declares `force_torque: null` and no `footprint` on purpose: a
head reports no force-torque, and what it would hit things with is the body,
which this card does not move.
"""

from __future__ import annotations

import copy
import json
import math
import threading
import time

from common.control import ControlSink, parse_descriptor

INPUT_TOPIC = "/actucore/navi/head_cmd"  # navi port 2, not its chassis `cmd`
TOPIC_FORMAT = "control/head_velocity"
DEFAULT_OVERRIDE_TOPIC = "/motion/joint_override_command"

HEAD_PITCH_INDEX = 23  # J23_HEAD_PITCH
HEAD_YAW_INDEX = 24    # J24_HEAD_YAW
HEAD_INDICES = (HEAD_PITCH_INDEX, HEAD_YAW_INDEX)

WATCHDOG_MS = 500
MAX_OBS_AGE_MS = 600
MAX_TTL_MS = WATCHDOG_MS
FUTURE_TOLERANCE_MS = 50
STATUS_MAX_AGE_S = 2.0
MAX_HZ = 30.0
DEFAULT_HZ = 15.0
DEFAULT_CONTROL_HZ = 100.0
MAX_CONTROL_HZ = 200.0

# T800 head hardware limits (slightly inside HeadActuatorPlugin ±0.5 rad / ±1.0 rad).
HARD_PITCH_MIN_DEG = -28.6
HARD_PITCH_MAX_DEG = 28.6
HARD_YAW_MIN_DEG = -57.0
HARD_YAW_MAX_DEG = 57.0

DEFAULT_PITCH_MIN_DEG = -25.0
DEFAULT_PITCH_MAX_DEG = 25.0
DEFAULT_YAW_MIN_DEG = -55.0
DEFAULT_YAW_MAX_DEG = 55.0

DEFAULT_MAX_WY = 0.6
DEFAULT_MAX_WZ = 1.0
MAX_WY_CEILING = 1.5
MAX_WZ_CEILING = 2.0
DEFAULT_ANGULAR_ACCEL = 3.0
# Pinned axes still need a positive `max_delta_per_step` (parse_descriptor), but
# lower == upper == 0 already rejects any non-zero value; keep the step tiny so
# nothing reads it as an allowance. Same as R1's PINNED_ACCEL.
PINNED_STEP = 1e-6
DEFAULT_MAX_LEAD_DEG = 8.0

# Official T800 head PD gains matching config.yaml motion_recorder last two joints.
DEFAULT_STIFFNESS = (100.0, 100.0)
DEFAULT_DAMPING = (3.0, 3.0)
REQUIRED_MOTION_STATE = "lower_body_balance"

CONFIG_KEYS = (
    "dry_run",
    "max_wy",
    "max_wz",
    "pitch_min_deg",
    "pitch_max_deg",
    "yaw_min_deg",
    "yaw_max_deg",
    "max_lead_deg",
)


def _positive(value, name: str, ceiling: float | None = None) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise TypeError(f"head_servo.{name} must be a positive finite number")
    val = float(value)
    if not math.isfinite(val) or val <= 0.0:
        raise ValueError(f"head_servo.{name} must be a positive finite number")
    if ceiling is not None and val > ceiling:
        raise ValueError(f"head_servo.{name} must be <= {ceiling:g}")
    return val


def _finite_range(
    low,
    high,
    hard_low: float,
    hard_high: float,
    name: str,
) -> tuple[float, float]:
    for val in (low, high):
        if isinstance(val, bool) or not isinstance(val, (int, float)) or not math.isfinite(float(val)):
            raise ValueError(f"head_servo.{name} limits must be finite numbers")
    lo, hi = float(low), float(high)
    if lo >= hi:
        raise ValueError(f"head_servo.{name}_min_deg must be < {name}_max_deg")
    if lo < hard_low or hi > hard_high:
        raise ValueError(
            f"head_servo.{name} limits [{lo:g}, {hi:g}] exceed hardware [{hard_low:g}, {hard_high:g}]"
        )
    return lo, hi


def _gain_pair(value, default: tuple[float, float], name: str) -> tuple[float, float]:
    if value is None:
        return default
    if not isinstance(value, (list, tuple)) or len(value) != 2:
        raise ValueError(f"head_servo.{name} must be a 2-element list for [pitch, yaw]")
    out = []
    for item in value:
        if isinstance(item, bool) or not isinstance(item, (int, float)):
            raise TypeError(f"head_servo.{name} values must be finite non-negative numbers")
        val = float(item)
        if not math.isfinite(val) or val < 0.0:
            raise ValueError(f"head_servo.{name} values must be finite non-negative numbers")
        out.append(val)
    return (out[0], out[1])


def build_descriptor(
    hz: float = DEFAULT_HZ,
    max_wy: float = DEFAULT_MAX_WY,
    max_wz: float = DEFAULT_MAX_WZ,
    angular_acceleration: float = DEFAULT_ANGULAR_ACCEL,
) -> dict:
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
            "max_delta_per_step": [PINNED_STEP] * 4 + [step, step],
            "zero_immediate": True,
        },
        "groups": [
            {
                "name": "head",
                "offset": 0,
                "count": 6,
                "unit": "rad/s",
                "resource": "head",
            }
        ],
        "rate": {
            "max_hz": MAX_HZ,
            "expected_hz": hz,
            "watchdog_ms": WATCHDOG_MS,
            "max_obs_age_ms": MAX_OBS_AGE_MS,
        },
        "force_torque": None,
    }


def head_conflict(peers: dict) -> str:
    """Why head_servo may not start/resume now, given the bundle's other cards.

    Only cards that can drive J23/J24 matter; each reports through its own
    `motion_active()` (or `joint_plan.head_status()` for planner ownership), so
    nothing here guesses from action names.
    """
    for key in ("head", "dance", "gesture", "motion_recorder", "joint_override", "joint_bridge"):
        plugin = peers.get(key)
        active = getattr(plugin, "motion_active", None)
        if callable(active) and active():
            return f"{key} is currently active; stop {key} before starting/resuming head_servo"
    for key in ("point2point_teach", "trajectory_teach"):
        plugin = peers.get(key)
        head_active = getattr(plugin, "controls_head_active", None) or getattr(plugin, "motion_active", None)
        if callable(head_active) and head_active():
            return f"{key} is currently active; stop {key} before starting/resuming head_servo"
    joint_plan = peers.get("joint_plan")
    head_status = getattr(joint_plan, "head_status", None)
    owner = (head_status() or {}).get("owner") if callable(head_status) else None
    if owner:
        return f"joint_plan head is owned by {owner}; stop {owner} before starting/resuming head_servo"
    return ""


def _clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


class HeadServoPlugin:
    """Continuous head pitch/yaw angular-velocity servo for EngineAI T800."""

    PREFIX = "head_servo"
    # These actions move nothing by themselves; every command that would move the
    # head is checked against `conflict` and the safety gate as it arrives. So the
    # bundle's generic settling gate (which also counts the speaker's start-project
    # chime) does not apply to them — the canvas runs config -> start at startup.
    SELF_ARBITRATED_ACTIONS = frozenset({"config", "start", "resume"})

    def __init__(
        self,
        config: dict,
        namespace: str,
        ros2,
        state=None,
        conflict=None,
        on_activity=None,
    ):
        raw_cfg = dict(config or {})
        if isinstance(raw_cfg.get("plugins"), dict):
            plugin_cfg = dict(raw_cfg["plugins"].get("head_servo") or {})
            topics_cfg = dict(raw_cfg.get("topics") or {})
        else:
            plugin_cfg = raw_cfg
            topics_cfg = dict(raw_cfg.get("topics") or {})

        self._cfg = plugin_cfg
        self._override_topic = str(
            topics_cfg.get("joint_override", DEFAULT_OVERRIDE_TOPIC)
        )
        self._ns = str(namespace or "t800").strip("/") or "t800"
        self._ros2 = ros2
        self._state = state
        self._conflict = conflict or (lambda: "")
        self._on_activity = on_activity
        self._interrupt_group = None
        self._lock = threading.RLock()

        self._hz = _positive(
            self._cfg.get("expected_hz", DEFAULT_HZ),
            "expected_hz",
            MAX_HZ,
        )
        self._angular_accel = _positive(
            self._cfg.get("angular_acceleration", DEFAULT_ANGULAR_ACCEL),
            "angular_acceleration",
        )
        self._control_hz = _positive(
            self._cfg.get("control_rate_hz", DEFAULT_CONTROL_HZ),
            "control_rate_hz",
            MAX_CONTROL_HZ,
        )
        if self._control_hz < 50.0:
            raise ValueError("head_servo.control_rate_hz must be >= 50")
        self._max_wy = _positive(
            self._cfg.get("max_wy", DEFAULT_MAX_WY),
            "max_wy",
            MAX_WY_CEILING,
        )
        self._max_wz = _positive(
            self._cfg.get("max_wz", DEFAULT_MAX_WZ),
            "max_wz",
            MAX_WZ_CEILING,
        )
        self._pitch_min_deg, self._pitch_max_deg = _finite_range(
            self._cfg.get("pitch_min_deg", DEFAULT_PITCH_MIN_DEG),
            self._cfg.get("pitch_max_deg", DEFAULT_PITCH_MAX_DEG),
            HARD_PITCH_MIN_DEG,
            HARD_PITCH_MAX_DEG,
            "pitch",
        )
        self._yaw_min_deg, self._yaw_max_deg = _finite_range(
            self._cfg.get("yaw_min_deg", DEFAULT_YAW_MIN_DEG),
            self._cfg.get("yaw_max_deg", DEFAULT_YAW_MAX_DEG),
            HARD_YAW_MIN_DEG,
            HARD_YAW_MAX_DEG,
            "yaw",
        )
        self._max_lead_deg = _positive(
            self._cfg.get("max_lead_deg", DEFAULT_MAX_LEAD_DEG),
            "max_lead_deg",
            30.0,
        )
        self._stiffness = _gain_pair(
            self._cfg.get("stiffness"),
            DEFAULT_STIFFNESS,
            "stiffness",
        )
        self._damping = _gain_pair(
            self._cfg.get("damping"),
            DEFAULT_DAMPING,
            "damping",
        )
        dry_run = self._cfg.get("dry_run", True)
        if not isinstance(dry_run, bool):
            raise TypeError("head_servo.dry_run must be boolean")
        self._dry_run = dry_run

        self._descriptor = build_descriptor(
            self._hz,
            self._max_wy,
            self._max_wz,
            self._angular_accel,
        )
        self._parsed_descriptor = parse_descriptor(self._descriptor)

        self._running = False
        self._paused = False
        self._override_active = False
        self._release_failed = False
        self._holding_state = ""
        self._events: list[dict] = []
        self._input_topic = ""
        self._sink = None
        self._sub_node = None
        self._cmd_sub = None
        self._pub_node = None
        self._cmd_pub = None
        self._loop_stop = threading.Event()
        self._loop_thread: threading.Thread | None = None

        self._target_rad: dict[int, float] | None = None
        self._last_apply_at: float | None = None
        self._held_axes: set[int] = set()
        self._desired_command: list[float] = [0.0] * 6
        self._requested_nonzero: tuple[bool, bool] = (False, False)
        self._lease_expires_at_ms: float | None = None
        self._session_stamp_ms = 0
        self._last_published: dict | None = None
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
            "releases": 0,
            "publish_errors": 0,
        }

    # ── interrupt group & tool schema ────────────────────────────────────────

    def set_interrupt_group(self, group) -> None:
        self._interrupt_group = group

    def motion_active(self) -> bool:
        """Fail-closed only if an override release failed; normal servo does not block speaker/loco."""
        with self._lock:
            return self._release_failed

    def pause_for_explicit_command(self, reason: str = "") -> bool:
        """Called by the bundle before an explicit motion command runs.

        Releases the head override so the explicit command owns the joints.
        Returns whether this card was actually streaming, so the caller can say so.
        A failed release leaves `motion_active()` true, which makes the bundle
        refuse the explicit command rather than let two writers fight.
        """
        return self._pause_and_release("explicit command" + (f" {reason}" if reason else ""))

    def halt(self) -> None:
        """Immediately pause head servo and release any active JointOverrideCommand."""
        self._pause_and_release("motion interrupt")

    def _pause_and_release(self, why: str) -> bool:
        with self._lock:
            if not self._running:
                if self._override_active or self._release_failed:
                    self._publish_release()
                return False
            was_paused = self._paused
            self._paused = True
            self._holding_state = "paused"
            self._hold(source="halt", release_override=True)
            if not was_paused:
                self._announce("paused", why)
            return not was_paused

    def get_tool(self) -> dict:
        tool = {
            "name": "head_servo",
            "type": "actuator",
            "multiInstance": False,
            "description": (
                "众擎 T800 头部连续角速度伺服：接收 navi 头部端口（head_cmd）的 twist 速度流，"
                "按 wy（俯仰下正上负）和 wz（偏航左正右负）平滑积分驱动 J23/J24 头部跟踪目标；"
                "真机输出需处于 lower_body_balance 模式，默认空跑（dry_run=true）；其它卡的明确运动指令会先暂停本卡，需要时 resume。"
            ),
            "inputSchema": {
                "type": "object",
                "required": ["action"],
                "properties": {
                    "action": {
                        "type": "string",
                        "enum": ["start", "stop", "pause", "resume", "info", "config"],
                    },
                    "input_topic": {"type": "string", "default": INPUT_TOPIC},
                    "confirm": {
                        "type": "boolean",
                        "default": False,
                        "description": "启用或恢复真机输出（dry_run=false）时必须显式传入 confirm=true 确认安全。",
                    },
                },
                "x-resource": ["head"],
                "x-is-dangerous": True,
                "x-hooks": {
                    "on_interrupt_motion": {"action": "pause"},
                    "on_interrupt_all": {"action": "pause"},
                },
                "x-action-params": {
                    "start": {
                        "params": ["input_topic", *CONFIG_KEYS, "confirm"],
                        "description": "应用配置并订阅速度话题，准备接收头部角速度指令；dry_run=false 时需 confirm=true",
                    },
                    "stop": {
                        "params": [],
                        "description": "停止头部伺服、释放头部覆盖并取消速度订阅",
                    },
                    "pause": {
                        "params": [],
                        "description": "暂停头部伺服并释放头部覆盖保持当前姿态",
                    },
                    "resume": {
                        "params": ["confirm"],
                        "description": "恢复头部伺服；处于 dry_run=false 真机模式时需 confirm=true",
                    },
                    "info": {
                        "params": [],
                        "description": "查看头部伺服状态、限位、模式与计数",
                    },
                    "config": {
                        "params": [*CONFIG_KEYS, "confirm"],
                        "description": "更新头部伺服参数（dry_run、角速度上限与软限位）；切换 dry_run=false 时需 confirm=true",
                    },
                },
            },
            "topic_in": [
                {
                    "format": TOPIC_FORMAT,
                    "desc": "motus.control/1 twist 头部角速度流（使用 wy 俯仰与 wz 偏航；vx/vy/vz/wx 置零）",
                }
            ],
            "configSchema": {
                "type": "object",
                "properties": {
                    "dry_run": {
                        "type": "boolean",
                        "default": self._dry_run,
                        "description": "空跑：照常接收、检查与计数，但不下发 /motion/joint_override_command。",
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
                    "pitch_min_deg": {
                        "type": "number",
                        "default": self._pitch_min_deg,
                        "minimum": HARD_PITCH_MIN_DEG,
                        "maximum": HARD_PITCH_MAX_DEG,
                        "description": "俯仰软下限（度，负为抬头），硬件范围 [-28.6, 28.6]。",
                    },
                    "pitch_max_deg": {
                        "type": "number",
                        "default": self._pitch_max_deg,
                        "minimum": HARD_PITCH_MIN_DEG,
                        "maximum": HARD_PITCH_MAX_DEG,
                        "description": "俯仰软上限（度，正为低头），硬件范围 [-28.6, 28.6]。",
                    },
                    "yaw_min_deg": {
                        "type": "number",
                        "default": self._yaw_min_deg,
                        "minimum": HARD_YAW_MIN_DEG,
                        "maximum": HARD_YAW_MAX_DEG,
                        "description": "偏航软下限（度，负为右转），硬件范围 [-57, 57]。",
                    },
                    "yaw_max_deg": {
                        "type": "number",
                        "default": self._yaw_max_deg,
                        "minimum": HARD_YAW_MIN_DEG,
                        "maximum": HARD_YAW_MAX_DEG,
                        "description": "偏航软上限（度，正为左转），硬件范围 [-57, 57]。",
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
        action_settings = copy.deepcopy(tool["configSchema"]["properties"])
        for field in action_settings.values():
            field.pop("default", None)
        tool["inputSchema"]["properties"].update(action_settings)
        return tool

    # ── lifecycle ────────────────────────────────────────────────────────────

    def start(self) -> None:
        """Bundle startup hook, intentionally inert (no subscription or motion)."""

    def dispatch(self, action: str, args: dict):
        args = args or {}
        if action == "start":
            return self._start(args)
        if action == "stop":
            return self.stop()
        if action == "pause":
            return self._pause()
        if action == "resume":
            return self._resume(args)
        if action == "info":
            return self._info()
        if action == "config":
            return self._config(args)
        return None

    def _apply_config(self, args: dict, *, starting: bool = False) -> str | None:
        dry_run = args.get("dry_run", self._dry_run)
        if not isinstance(dry_run, bool):
            return "head_servo.dry_run must be boolean"
        confirm = args.get("confirm", False)
        if not isinstance(confirm, bool):
            return "head_servo.confirm must be boolean"
        enabling_live = (not dry_run) and (
            starting or self._dry_run or ("dry_run" in args and args["dry_run"] is False)
        )
        if enabling_live and confirm is not True:
            return "enabling live head_servo output (dry_run=false) requires confirm=true"
        try:
            max_wy = _positive(args.get("max_wy", self._max_wy), "max_wy", MAX_WY_CEILING)
            max_wz = _positive(args.get("max_wz", self._max_wz), "max_wz", MAX_WZ_CEILING)
            pitch_min, pitch_max = _finite_range(
                args.get("pitch_min_deg", self._pitch_min_deg),
                args.get("pitch_max_deg", self._pitch_max_deg),
                HARD_PITCH_MIN_DEG,
                HARD_PITCH_MAX_DEG,
                "pitch",
            )
            yaw_min, yaw_max = _finite_range(
                args.get("yaw_min_deg", self._yaw_min_deg),
                args.get("yaw_max_deg", self._yaw_max_deg),
                HARD_YAW_MIN_DEG,
                HARD_YAW_MAX_DEG,
                "yaw",
            )
            max_lead = _positive(
                args.get("max_lead_deg", self._max_lead_deg),
                "max_lead_deg",
                30.0,
            )
            descriptor = build_descriptor(self._hz, max_wy, max_wz, self._angular_accel)
            parsed = parse_descriptor(descriptor)
        except (TypeError, ValueError) as exc:
            return str(exc)

        angle_limits_changed = (pitch_min, pitch_max, yaw_min, yaw_max) != (
            self._pitch_min_deg, self._pitch_max_deg, self._yaw_min_deg, self._yaw_max_deg
        )
        if self._running and angle_limits_changed:
            actual, _, stale = self._read_head_snapshot()
            if actual is None or stale:
                return "changing head_servo angle limits requires fresh joint feedback"
            for label, candidate in (("actual", actual), ("target", self._target_rad)):
                if candidate is None:
                    continue
                if not (
                    math.radians(pitch_min) - 1e-9 <= candidate[HEAD_PITCH_INDEX] <= math.radians(pitch_max) + 1e-9
                    and math.radians(yaw_min) - 1e-9 <= candidate[HEAD_YAW_INDEX] <= math.radians(yaw_max) + 1e-9
                ):
                    return f"new head_servo angle limits exclude the current {label} position"
        tightened = (
            max_wy < self._max_wy or max_wz < self._max_wz
            or pitch_min > self._pitch_min_deg or pitch_max < self._pitch_max_deg
            or yaw_min > self._yaw_min_deg or yaw_max < self._yaw_max_deg
            or max_lead < self._max_lead_deg
        )

        switching_mode = dry_run != self._dry_run
        # Release any active hardware override BEFORE switching back to dry_run.
        if dry_run and not self._dry_run and self._override_active:
            self._publish_release()

        self._dry_run = dry_run
        self._max_wy = max_wy
        self._max_wz = max_wz
        self._pitch_min_deg, self._pitch_max_deg = pitch_min, pitch_max
        self._yaw_min_deg, self._yaw_max_deg = yaw_min, yaw_max
        self._max_lead_deg = max_lead
        self._descriptor = descriptor
        self._parsed_descriptor = parsed
        if switching_mode and self._sink is not None:
            self._sink.rebase([0.0] * 6)
            self._desired_command = [0.0] * 6
            self._requested_nonzero = (False, False)
            self._lease_expires_at_ms = None
            self._session_stamp_ms = int(time.time() * 1000)
            self._target_rad = None
            self._last_apply_at = None
            self._held_axes.clear()
        elif tightened and self._running and self._sink is not None:
            # 收紧门限时撤销旧命令，先真实保持，再等待按新门限准入的输入。
            self._session_stamp_ms = int(time.time() * 1000)
            self._hold()
        return None

    def _config(self, args: dict) -> dict:
        with self._lock:
            err = self._apply_config(args)
            if err:
                return {"state": "error", "error": err}
            if self._sink is not None:
                try:
                    self._sink.reconfigure(self._parsed_descriptor)
                except ValueError as exc:
                    return {"state": "error", "error": str(exc)}
        return self._info()

    def _start(self, args: dict) -> dict:
        topic = (args.get("input_topic") or "").strip()
        if not topic:
            topics = args.get("input_topics")
            if isinstance(topics, list) and topics:
                topic = str(topics[0]).strip()
        if not topic:
            topic = INPUT_TOPIC

        with self._lock:
            if self._release_failed:
                return {
                    "state": "error",
                    "error": "previous head_servo override release failed; retry stop or pause",
                }
            if self._running:
                return {"state": "error", "error": "head_servo is already running"}
            conflict = self._conflict()
            if conflict:
                return {"state": "error", "error": conflict}
            err = self._apply_config(args, starting=True)
            if err:
                return {"state": "error", "error": err}
            try:
                self._open_ros(topic)
            except (ImportError, RuntimeError, OSError, ValueError, TypeError, AttributeError) as exc:
                self._close_ros()
                return {"state": "error", "error": f"head_servo ROS init failed: {exc}"}
            self._session_stamp_ms = int(time.time() * 1000)
            self._sink = ControlSink(
                self._parsed_descriptor,
                self._stage_command,
                on_watchdog=self._hold,
                on_abort=self._hold,
                max_ttl_ms=MAX_TTL_MS,
                future_tolerance_ms=FUTURE_TOLERANCE_MS,
                require_observation=True,
                require_live_lease=True,
                min_stamp_ms=self._session_stamp_ms,
            )
            self._sink.rebase([0.0] * 6)
            self._input_topic = topic
            self._running = True
            self._paused = False
            self._holding_state = ""
            self._target_rad = None
            self._last_apply_at = None
            self._held_axes.clear()
            self._desired_command = [0.0] * 6
            self._requested_nonzero = (False, False)
            self._lease_expires_at_ms = None
            self._last = None
            self._last_error = ""
            self._start_control_loop()
        print(f"[head_servo] streaming from {topic} (dry_run={self._dry_run})", flush=True)
        return self._info()

    def stop(self) -> dict:
        with self._lock:
            if not self._running:
                if self._override_active or self._release_failed:
                    self._publish_release()
                return {
                    "state": "error" if self._release_failed else "idle",
                    **({"error": self._last_error} if self._release_failed else {}),
                }
            self._running = False
            self._paused = False
            self._holding_state = ""
            self._hold(source="stop", release_override=True)
            self._sink = None
            topic = self._input_topic
            self._input_topic = ""
            cmd_sub, self._cmd_sub = self._cmd_sub, None
            self._loop_stop.set()
            loop, self._loop_thread = self._loop_thread, None
            release_failed = self._release_failed
            last_error = self._last_error
        # Tear down subscription and control loop outside _lock; keep persistent
        # domain-69/domain-42 nodes intact so executor spin threads are never disturbed.
        self._destroy_subscription(cmd_sub)
        if loop is not None and loop is not threading.current_thread():
            loop.join(timeout=1.0)
        print(f"[head_servo] stopped ({topic})", flush=True)
        if release_failed:
            return {"state": "error", "error": last_error}
        return {"state": "idle"}

    def _announce(self, event: str, reason: str = "") -> dict:
        """Emit an unthrottled state-transition announcement (not per-command)."""
        msg = f"[head_servo] {event}" + (f": {reason}" if reason else "")
        entry = {
            "source": "head_servo",
            "event": event,
            "reason": reason,
            "dry_run": self._dry_run,
            "summary": msg,
            "ts_ms": int(time.time() * 1000),
        }
        self._events.append(entry)
        if len(self._events) > 32:
            del self._events[:-32]
        print(msg, flush=True)
        cb = self._on_activity
        if cb is not None:
            try:
                cb(dict(entry))
            except (RuntimeError, ValueError, TypeError, OSError) as exc:
                print(f"[head_servo] activity callback error: {exc}", flush=True)
        return entry

    def _pause(self) -> dict:
        with self._lock:
            if not self._running:
                if self._override_active or self._release_failed:
                    self._publish_release()
                return self._info()
            was_paused = self._paused
            self._paused = True
            self._holding_state = "paused"
            self._hold(source="pause", release_override=True)
            if not was_paused:
                self._announce("paused", "explicit pause")
        return self._info()

    def _resume(self, args: dict | None = None) -> dict:
        args = args or {}
        with self._lock:
            if self._release_failed:
                return {
                    "state": "error",
                    "error": "previous head_servo override release failed; retry stop or pause",
                }
            if not self._running:
                return {"state": "idle", "message": "head_servo is not running"}
            confirm = args.get("confirm", False)
            if not isinstance(confirm, bool):
                return {"state": "error", "error": "head_servo.confirm must be boolean"}
            if not self._dry_run and confirm is not True:
                return {
                    "state": "error",
                    "error": "resuming live head_servo output (dry_run=false) requires confirm=true",
                }
            conflict = self._conflict()
            if conflict:
                return {"state": "error", "error": conflict}
            was_paused = self._paused
            self._paused = False
            self._holding_state = ""
            self._target_rad = None
            self._last_apply_at = None
            self._held_axes.clear()
            self._desired_command = [0.0] * 6
            self._requested_nonzero = (False, False)
            self._lease_expires_at_ms = None
            self._session_stamp_ms = int(time.time() * 1000)
            if self._sink is not None:
                self._sink.rebase([0.0] * 6)
            if self._loop_thread is None or not self._loop_thread.is_alive():
                self._start_control_loop()
            if was_paused:
                self._announce("resumed_from_pause", "explicit resume")
        return self._info()

    def _read_head_snapshot(self) -> tuple[dict[int, float] | None, float | None, bool]:
        """Read current J23/J24 angles and freshness from StatePlugin."""
        if self._state is None:
            return None, None, True
        try:
            return self._parse_head_snapshot(self._state.dispatch("joints", {}))
        except Exception:  # noqa: BLE001 - 遥测异常按反馈不可用处理，释放仍可走缓存。
            return None, None, True

    @staticmethod
    def _parse_head_snapshot(snap) -> tuple[dict[int, float] | None, float | None, bool]:
        if not isinstance(snap, dict):
            return None, None, True
        age = snap.get("age_sec")
        stale = bool(snap.get("stale", True))
        if age is not None and isinstance(age, (int, float)) and math.isfinite(age):
            age_val = float(age)
            if age_val > STATUS_MAX_AGE_S:
                stale = True
        else:
            age_val = None
            stale = True

        pitch: float | None = None
        yaw: float | None = None

        # Real T800 StatePlugin.dispatch("joints", {}) returns:
        # {"joints": [{"idx": 0, "name": "...", "q": ..., "dq": ..., "tau": ...}, ...], ...}
        joints_list = snap.get("joints")
        if isinstance(joints_list, list):
            for entry in joints_list:
                if not isinstance(entry, dict):
                    continue
                idx = entry.get("idx")
                q = entry.get("q")
                if idx == HEAD_PITCH_INDEX and q is not None:
                    try:
                        pitch = float(q)
                    except (TypeError, ValueError):
                        return None, age_val, True
                elif idx == HEAD_YAW_INDEX and q is not None:
                    try:
                        yaw = float(q)
                    except (TypeError, ValueError):
                        return None, age_val, True

        # Fallback for flat positions list format (e.g. direct array snapshots).
        if pitch is None or yaw is None:
            positions = snap.get("positions")
            if isinstance(positions, list) and len(positions) > HEAD_YAW_INDEX:
                try:
                    pitch = float(positions[HEAD_PITCH_INDEX])
                    yaw = float(positions[HEAD_YAW_INDEX])
                except (TypeError, ValueError):
                    return None, age_val, True

        if (
            pitch is None
            or yaw is None
            or not (math.isfinite(pitch) and math.isfinite(yaw))
        ):
            return None, age_val, True
        return {HEAD_PITCH_INDEX: pitch, HEAD_YAW_INDEX: yaw}, age_val, stale

    def _info(self) -> dict:
        with self._lock:
            state = (
                "paused"
                if self._running and self._paused
                else "running"
                if self._running
                else "idle"
            )
            descriptor = copy.deepcopy(self._descriptor)
            descriptor["dry_run"] = self._dry_run
            actual, status_age, _ = self._read_head_snapshot()
            actual_deg = (
                {
                    "pitch": round(math.degrees(actual[HEAD_PITCH_INDEX]), 2),
                    "yaw": round(math.degrees(actual[HEAD_YAW_INDEX]), 2),
                }
                if actual is not None
                else None
            )
            target_deg = (
                {
                    "pitch": round(math.degrees(self._target_rad[HEAD_PITCH_INDEX]), 2),
                    "yaw": round(math.degrees(self._target_rad[HEAD_YAW_INDEX]), 2),
                }
                if self._target_rad is not None
                else None
            )
            current_motion = ""
            if self._state is not None and hasattr(self._state, "current_motion"):
                try:
                    current_motion, _ = self._state.current_motion()
                except Exception:  # noqa: BLE001 - 状态源不可读时仍需返回覆盖和故障状态。
                    current_motion = ""
            return {
                "state": state,
                "input_topic": self._input_topic,
                "topic_in": [{"topic": self._input_topic or INPUT_TOPIC, "format": TOPIC_FORMAT}],
                "max_ttl_ms": MAX_TTL_MS,
                "control_rate_hz": self._control_hz,
                "control_thread_alive": (
                    self._loop_thread is not None and self._loop_thread.is_alive()
                ),
                "lease_remaining_ms": (
                    max(0.0, round(self._lease_expires_at_ms - time.monotonic() * 1000, 1))
                    if self._lease_expires_at_ms is not None else 0.0
                ),
                "dry_run": self._dry_run,
                "control_interface": descriptor,
                "required_motion_state": REQUIRED_MOTION_STATE,
                "current_motion_state": current_motion or "unknown",
                "override_active": self._override_active,
                "release_failed": self._release_failed,
                "limits_deg": {
                    "pitch": [self._pitch_min_deg, self._pitch_max_deg],
                    "yaw": [self._yaw_min_deg, self._yaw_max_deg],
                    "max_lead": self._max_lead_deg,
                },
                "head_status_age_s": round(status_age, 3) if status_age is not None else None,
                "actual_deg": actual_deg,
                "target_deg": target_deg,
                "last_command": list(self._last_command),
                "desired_command": list(self._desired_command),
                "last_published": copy.deepcopy(self._last_published),
                "last": copy.deepcopy(self._last),
                "holding_state": self._holding_state,
                "events": copy.deepcopy(self._events),
                "counts": dict(self._counts),
                # Never return top-level "error" from info(): main.py flags any
                # truthy "error" field as MCP isError=True even when running.
                "last_error": self._last_error,
            }

    # ── ROS 2 wiring ─────────────────────────────────────────────────────────

    def _open_ros(self, topic: str) -> None:
        from interface_protocol.msg import JointOverrideCommand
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

        # Persistent domain-69 node so executor_robot is never disturbed on stop.
        if self._pub_node is None:
            pub_node = Node("t800_head_servo_pub", context=self._ros2.ctx_robot)
            cmd_pub = pub_node.create_publisher(
                JointOverrideCommand, self._override_topic, reliable_qos
            )
            self._ros2.executor_robot.add_node(pub_node)
            self._pub_node = pub_node
            self._cmd_pub = cmd_pub

        # Persistent domain-42 node; only the velocity subscription is cycled.
        if self._sub_node is None:
            sub_node = Node("t800_head_servo_sub", context=self._ros2.ctx_core)
            self._ros2.executor_core.add_node(sub_node)
            self._sub_node = sub_node
        self._destroy_subscription(self._cmd_sub)
        self._cmd_sub = self._sub_node.create_subscription(
            String, topic, self._on_message, cmd_qos
        )

    def _close_ros(self) -> None:
        cmd_sub, self._cmd_sub = self._cmd_sub, None
        self._destroy_subscription(cmd_sub)

    def _destroy_subscription(self, sub) -> None:
        if sub is None:
            return
        if hasattr(sub, "destroy"):
            try:
                sub.destroy()
            except (RuntimeError, OSError, AttributeError) as exc:
                print(f"[head_servo] subscription destroy ignored: {exc}", flush=True)
        elif self._sub_node is not None:
            try:
                self._sub_node.destroy_subscription(sub)
            except (RuntimeError, OSError, AttributeError) as exc:
                print(f"[head_servo] node destroy_subscription ignored: {exc}", flush=True)

    def _start_control_loop(self) -> None:
        """Start the fixed-rate integration loop (see module docstring); input and output rates differ."""
        self._loop_stop = threading.Event()
        stop_ev = self._loop_stop

        def _loop() -> None:
            period = 1.0 / self._control_hz
            deadline = time.monotonic()
            while not stop_ev.is_set():
                try:
                    self._tick(stop_ev)
                except Exception as exc:  # noqa: BLE001 - 执行线程边界必须对意外异常释放覆盖。
                    with self._lock:
                        if self._loop_stop is not stop_ev:
                            return
                        self._paused = True
                        self._holding_state = "paused"
                        self._hold(source="control_error", release_override=True)
                        self._last_error = f"head_servo control loop failed: {exc}"
                        self._last = {"verdict": "ERROR", "reason": self._last_error}
                    return
                deadline += period
                delay = deadline - time.monotonic()
                if delay <= 0:
                    # 不补发错过的周期，避免调度延迟后突发补跑旧速度。
                    delay = period
                    deadline = time.monotonic() + period
                if stop_ev.wait(delay):
                    return

        thread = threading.Thread(
            target=_loop, name="t800-head-servo-control", daemon=True
        )
        self._loop_thread = thread
        thread.start()

    # ── callbacks & control execution ────────────────────────────────────────

    def _stage_command(self, values, _gripper=None) -> None:
        """只保存经 ControlSink 准入与步进钳位后的速度，硬件积分发布由执行循环负责。"""
        self._desired_command = list(values)

    def _block_output(self, reason: str) -> None:
        self._desired_command = [0.0] * 6
        self._requested_nonzero = (False, False)
        self._lease_expires_at_ms = None
        self._last_apply_at = None
        self._held_axes.clear()
        if self._sink is not None:
            self._sink.rebase([0.0] * 6)
        if self._override_active or self._release_failed:
            self._publish_release()
        self._target_rad = None
        self._last_error = reason
        self._last = {"verdict": "BLOCKED", "reason": reason}
        self._counts["publish_errors"] += 1

    def _checked_state(self):
        try:
            conflict = self._conflict()
            if conflict:
                return conflict, None
            return self._safety_check()
        except (RuntimeError, ValueError, TypeError, OSError, AttributeError, KeyError, OverflowError) as exc:
            return f"head_servo safety check failed: {exc}", None

    def _on_message(self, message) -> None:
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
            stamp = payload.get("stamp_ms") if isinstance(payload, dict) else None
            try:
                valid_stamp = (
                    isinstance(stamp, (int, float)) and not isinstance(stamp, bool)
                    and math.isfinite(stamp)
                )
            except OverflowError:
                valid_stamp = False
            if valid_stamp and stamp < self._session_stamp_ms:
                self._counts["rejected"] += 1
                self._last_error = "command predates the current start/resume"
                self._last = {"verdict": "REJECTED", "reason": self._last_error}
                return
            if self._release_failed:
                self._block_output("previous head_servo override release failed; retry stop or pause")
                return
            if not self._dry_run:
                # Preflight hardware/state safety BEFORE submitting to ControlSink
                # so blocked commands never advance the step-clamp ramp or renew
                # the watchdog timer.
                err, _ = self._checked_state()
                if err:
                    self._block_output(err)
                    return
            outcome = sink.submit(payload)
            if outcome.applied:
                self._lease_expires_at_ms = outcome.expires_at_ms
                raw_vals = payload.get("values") if isinstance(payload, dict) else None
                if isinstance(raw_vals, (list, tuple)) and len(raw_vals) == 6:
                    self._requested_nonzero = (
                        abs(float(raw_vals[4])) >= 1e-6,
                        abs(float(raw_vals[5])) >= 1e-6,
                    )
                else:
                    self._requested_nonzero = (
                        abs(self._desired_command[4]) >= 1e-6,
                        abs(self._desired_command[5]) >= 1e-6,
                    )
                self._counts["accepted"] += 1
            elif outcome.verdict.value == "dropped":
                self._counts["dropped"] += 1
                self._last = {"verdict": "DROPPED", "reason": outcome.reason or ""}
            else:
                self._counts["rejected"] += 1
                self._last = {
                    "verdict": outcome.verdict.value.upper(),
                    "reason": outcome.reason or "",
                }
                if outcome.reason:
                    self._last_error = outcome.reason

    def _tick(self, stop_event=None) -> None:
        with self._lock:
            if stop_event is not None and (
                stop_event is not self._loop_stop or stop_event.is_set()
            ):
                return
            sink = self._sink
            if sink is None or not self._running or self._paused:
                return
            if self._release_failed:
                self._block_output("previous head_servo override release failed; retry stop or pause")
                return
            now = time.monotonic()
            if self._lease_expires_at_ms is not None and now * 1000 >= self._lease_expires_at_ms:
                self._hold()
                return
            before_holds = self._counts["holds"]
            sink.tick()
            if self._counts["holds"] != before_holds:
                return
            if self._lease_expires_at_ms is None:
                if self._override_active:
                    self._apply([0.0] * 6)
                return
            self._apply(list(self._desired_command))

    def _safety_check(self) -> tuple[str | None, dict[int, float] | None]:
        if self._state is None:
            return "head_servo state plugin is unavailable", None

        motion_snap = self._state.dispatch("motion_state", {})
        if not isinstance(motion_snap, dict) or motion_snap.get("stale", True):
            return "head_servo waiting for fresh /motion/motion_state", None

        motion, _ = self._state.current_motion()
        if motion != REQUIRED_MOTION_STATE:
            return (
                f"head_servo requires {REQUIRED_MOTION_STATE} "
                f"(current: {motion or 'unknown'})"
            ), None

        battery = self._state.dispatch("battery", {})
        if not isinstance(battery, dict) or battery.get("stale", True):
            return "head_servo waiting for fresh /hardware/power_info", None
        if battery.get("enabled") is not True:
            return "head_servo blocked: robot power is disabled", None
        if int(battery.get("error_code", 0) or 0) != 0:
            return (
                f"head_servo blocked: power error_code={battery.get('error_code')}"
            ), None

        actual, _, stale = self._read_head_snapshot()
        if actual is None or stale:
            return "head_servo waiting for fresh /hardware/joint_state", None
        if not (
            math.radians(self._pitch_min_deg) - 1e-9 <= actual[HEAD_PITCH_INDEX] <= math.radians(self._pitch_max_deg) + 1e-9
            and math.radians(self._yaw_min_deg) - 1e-9 <= actual[HEAD_YAW_INDEX] <= math.radians(self._yaw_max_deg) + 1e-9
        ):
            return "head_servo actual head position is outside configured soft limits", None

        faults = self._state.dispatch("fault_summary", {})
        if not isinstance(faults, dict) or faults.get("source_stale", True):
            return "head_servo waiting for fresh fault_summary", None
        head_set = set(HEAD_INDICES)
        offline = sorted(head_set & set(faults.get("offline_joints", [])))
        if offline:
            return f"head_servo blocked: head joint offline ({offline})", None
        disabled = sorted(head_set & set(faults.get("disabled_joints", [])))
        if disabled:
            return f"head_servo blocked: head joint disabled ({disabled})", None
        errors = [
            item
            for item in faults.get("motor_errors", [])
            if isinstance(item, dict) and item.get("joint_index") in head_set
        ]
        if errors:
            return f"head_servo blocked: head motor fault ({errors})", None
        hot = [
            item
            for item in faults.get("hot_motors", [])
            if isinstance(item, dict) and item.get("joint_index") in head_set
        ]
        if hot:
            return f"head_servo blocked: head motor over-temperature ({hot})", None

        return None, actual

    def _apply(self, values: list[float], _raw: dict | None = None) -> None:
        """执行一个控制周期，并只把成功发布的速度写入 last_command。"""
        now = time.monotonic()
        wy = _clamp(float(values[4]), -self._max_wy, self._max_wy)
        wz = _clamp(float(values[5]), -self._max_wz, self._max_wz)

        if self._dry_run:
            actual, _, stale = self._read_head_snapshot()
            self._integrate_target(
                wy, wz, now, actual=None if stale else actual, require_status=False
            )
            self._counts["dry_run_commands"] += 1
            self._last_error = ""
            self._last = {"verdict": "DRY_RUN", "reason": ""}
            self._announce_resume()
            return

        err, actual = self._checked_state()
        if err:
            self._block_output(err)
            return

        now = time.monotonic()
        if self._lease_expires_at_ms is not None and now * 1000 >= self._lease_expires_at_ms:
            self._hold()
            return

        previous = dict(self._target_rad) if self._target_rad is not None else dict(actual)
        dt = self._control_dt(now)
        target = self._integrate_target(wy, wz, now, actual=actual, require_status=True)
        if target is None:
            return

        velocities = []
        for index, requested in zip(HEAD_INDICES, (wy, wz)):
            effective = (target[index] - previous[index]) / dt if dt > 0 else 0.0
            # 位置限幅后不继续给出朝限位外的速度，也不因反馈回收目标而反向突跳。
            velocities.append(
                math.copysign(min(abs(requested), abs(effective)), requested)
                if requested * effective > 0 else 0.0
            )

        if self._lease_expires_at_ms is not None and time.monotonic() * 1000 >= self._lease_expires_at_ms:
            self._hold()
            return

        published = self._publish_head_override(
            pitch_rad=target[HEAD_PITCH_INDEX],
            yaw_rad=target[HEAD_YAW_INDEX],
            wy=velocities[0],
            wz=velocities[1],
        )
        if published:
            if (
                self._sink is not None
                and (
                    abs(velocities[0] - wy) > 1e-9
                    or abs(velocities[1] - wz) > 1e-9
                )
            ):
                self._sink.rebase([0.0, 0.0, 0.0, 0.0, *velocities])
            self._announce_resume()
            if not any(velocities):
                self._last = {"verdict": "HOLD", "reason": "zero or limited velocity"}
        else:
            self._desired_command = [0.0] * 6
            self._requested_nonzero = (False, False)
            self._lease_expires_at_ms = None
            if self._sink is not None:
                self._sink.rebase([0.0] * 6)

    def _announce_resume(self) -> None:
        if self._holding_state == "watchdog_hold" and self._lease_expires_at_ms is not None:
            self._holding_state = ""
            self._announce("resumed_from_watchdog", "fresh command received after watchdog hold")

    def _control_dt(self, now: float) -> float:
        if self._last_apply_at is None:
            return 1.0 / self._control_hz
        # 正常使用真实 dt；长时间失调度后最多推进两个周期，避免一次大步追赶积压。
        return _clamp(now - self._last_apply_at, 0.0, 2.0 / self._control_hz)

    def _integrate_target(
        self,
        wy: float,
        wz: float,
        now: float,
        *,
        actual: dict[int, float] | None,
        require_status: bool,
    ) -> dict[int, float] | None:
        has_status = actual is not None
        if require_status and not has_status:
            return None

        measured = (
            dict(actual)
            if has_status
            else {HEAD_PITCH_INDEX: 0.0, HEAD_YAW_INDEX: 0.0}
        )
        if self._target_rad is None:
            self._target_rad = dict(measured)

        dt = self._control_dt(now)
        self._last_apply_at = now

        pitch_min = math.radians(self._pitch_min_deg)
        pitch_max = math.radians(self._pitch_max_deg)
        yaw_min = math.radians(self._yaw_min_deg)
        yaw_max = math.radians(self._yaw_max_deg)
        max_lead = math.radians(self._max_lead_deg)

        next_pitch = _clamp(
            self._target_rad[HEAD_PITCH_INDEX] + wy * dt, pitch_min, pitch_max
        )
        next_yaw = _clamp(
            self._target_rad[HEAD_YAW_INDEX] + wz * dt, yaw_min, yaw_max
        )

        # 只有显式请求停轴时才锚定实测角；换向被 ControlSink 步进钳位经过零速时沿用上一拍目标角。
        for index, velocity, desired, req_nonzero in zip(
            HEAD_INDICES,
            (wy, wz),
            self._desired_command[4:6],
            self._requested_nonzero,
        ):
            if abs(velocity) < 1e-6 and abs(desired) < 1e-6 and not req_nonzero:
                if index not in self._held_axes and has_status:
                    self._target_rad[index] = measured[index]
                self._held_axes.add(index)
            else:
                self._held_axes.discard(index)
        if HEAD_PITCH_INDEX in self._held_axes:
            next_pitch = self._target_rad[HEAD_PITCH_INDEX]
        if HEAD_YAW_INDEX in self._held_axes:
            next_yaw = self._target_rad[HEAD_YAW_INDEX]

        if has_status:
            next_pitch = _clamp(
                next_pitch,
                measured[HEAD_PITCH_INDEX] - max_lead,
                measured[HEAD_PITCH_INDEX] + max_lead,
            )
            next_yaw = _clamp(
                next_yaw,
                measured[HEAD_YAW_INDEX] - max_lead,
                measured[HEAD_YAW_INDEX] + max_lead,
            )
            next_pitch = _clamp(next_pitch, pitch_min, pitch_max)
            next_yaw = _clamp(next_yaw, yaw_min, yaw_max)

        self._target_rad[HEAD_PITCH_INDEX] = next_pitch
        self._target_rad[HEAD_YAW_INDEX] = next_yaw
        return self._target_rad

    def _stamp_header(self, msg) -> None:
        if self._pub_node is not None and hasattr(self._pub_node, "get_clock"):
            msg.header.stamp = self._pub_node.get_clock().now().to_msg()

    def _publish_head_override(
        self,
        *,
        pitch_rad: float,
        yaw_rad: float,
        wy: float,
        wz: float,
    ) -> bool:
        if self._cmd_pub is None:
            self._last_error = "head_servo command publisher is unavailable"
            self._last = {"verdict": "ERROR", "reason": self._last_error}
            self._counts["publish_errors"] += 1
            return False
        try:
            from interface_protocol.msg import JointOverrideCommand

            msg = JointOverrideCommand()
            self._stamp_header(msg)
            msg.weight = 1.0
            msg.joint_indices = list(HEAD_INDICES)
            msg.position = [float(pitch_rad), float(yaw_rad)]
            msg.velocity = [float(wy), float(wz)]
            msg.feed_forward_torque = [0.0, 0.0]
            msg.torque = [0.0, 0.0]
            msg.stiffness = list(self._stiffness)
            msg.damping = list(self._damping)
            self._cmd_pub.publish(msg)
            self._override_active = True
            self._release_failed = False
            self._counts["published"] += 1
            self._last_command = [0.0, 0.0, 0.0, 0.0, float(wy), float(wz)]
            self._last_published = {
                "stamp_ms": int(time.time() * 1000),
                "weight": 1.0,
                "position_rad": [float(pitch_rad), float(yaw_rad)],
                "velocity_rad_s": [float(wy), float(wz)],
            }
            self._last_error = ""
            self._last = {"verdict": "APPLIED", "reason": ""}
            return True
        except (ImportError, RuntimeError, OSError, ValueError, TypeError, AttributeError) as exc:
            self._counts["publish_errors"] += 1
            self._release_failed = True
            self._last_error = f"publish failed: {exc}"
            self._last = {"verdict": "ERROR", "reason": self._last_error}
            return False

    def _publish_release(self) -> bool:
        """Publish weight=0.0 to release head joint override."""
        if self._cmd_pub is None:
            if self._override_active or self._release_failed:
                self._release_failed = True
                self._last_error = "override release failed: command publisher is unavailable"
                self._last = {"verdict": "ERROR", "reason": self._last_error}
                return False
            return True
        try:
            from interface_protocol.msg import JointOverrideCommand

            actual, _, stale = self._read_head_snapshot()
            if actual is not None and not stale:
                pos = [actual[HEAD_PITCH_INDEX], actual[HEAD_YAW_INDEX]]
            elif self._last_published is not None:
                # stop 重试时积分目标可能已清空，上次成功发布的位置仍可填入零权重包。
                pos = list(self._last_published["position_rad"])
            elif self._target_rad is not None:
                pos = [
                    self._target_rad[HEAD_PITCH_INDEX],
                    self._target_rad[HEAD_YAW_INDEX],
                ]
            else:
                pos = [0.0, 0.0]

            msg = JointOverrideCommand()
            self._stamp_header(msg)
            msg.weight = 0.0
            msg.joint_indices = list(HEAD_INDICES)
            msg.position = pos
            msg.velocity = [0.0, 0.0]
            msg.feed_forward_torque = [0.0, 0.0]
            msg.torque = [0.0, 0.0]
            msg.stiffness = [0.0, 0.0]
            msg.damping = [0.0, 0.0]
            self._cmd_pub.publish(msg)
            self._override_active = False
            self._release_failed = False
            self._last_command = [0.0] * 6
            self._last_published = {
                "stamp_ms": int(time.time() * 1000),
                "weight": 0.0,
                "position_rad": list(pos),
                "velocity_rad_s": [0.0, 0.0],
            }
            self._last_error = ""
            self._last = {"verdict": "RELEASED", "reason": ""}
            self._counts["releases"] += 1
            return True
        except (ImportError, RuntimeError, OSError, ValueError, TypeError, AttributeError) as exc:
            self._release_failed = True
            self._counts["publish_errors"] += 1
            self._last_error = f"override release failed: {exc}"
            self._last = {"verdict": "ERROR", "reason": self._last_error}
            return False

    def _hold(self, source: str = "watchdog", *, release_override: bool = False) -> None:
        """撤销运动租约；到期发送真实零速保持，中断/停机释放覆盖。"""
        self._counts["holds"] += 1
        self._desired_command = [0.0] * 6
        self._requested_nonzero = (False, False)
        self._lease_expires_at_ms = None
        self._last_apply_at = None
        if self._sink is not None:
            self._sink.rebase([0.0] * 6)
        if source == "watchdog" and self._running and not self._paused:
            if self._holding_state != "watchdog_hold":
                actual, _, stale = self._read_head_snapshot()
                if actual is not None and not stale:
                    self._target_rad = dict(actual)
                    self._held_axes = set(HEAD_INDICES)
                self._holding_state = "watchdog_hold"
                self._announce("watchdog_hold", "command lease expired or command stream timeout")
            if not self._dry_run and (self._override_active or self._release_failed):
                self._apply([0.0] * 6)
        else:
            if release_override and (self._override_active or self._release_failed):
                self._publish_release()
            self._target_rad = None
            self._held_axes.clear()
