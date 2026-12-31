#!/usr/bin/env python3
"""loco_servo.py — EngineAI T800 guarded velocity-stream actuator (`control/velocity`).

Subscribes to a `motus.control/1` twist stream on the Agent Core ROS2 domain
(Domain 42, e.g. `/actucore/navi/cmd`), validates every command through
`common.control.ControlSink` (schema, freshness, step clamp, hard limits,
300ms watchdog), and publishes continuous 100 Hz `interface_protocol/BodyVelCmd`
messages on the T800 robot ROS2 domain (Domain 69, `/motion/body_vel_cmd`).

Safety properties:
  * **300ms software watchdog + client-side repeat lease**: if the upstream
    Navi policy stops publishing or a command expires, the repeat loop
    immediately publishes zero velocity and stops forwarding non-zero commands.
    (Unlike SDKs with a per-command duration field, `BodyVelCmd` carries only
    header and twist; `cmd_duration_s` bounds this process's repeat loop,
    while process-crash stop relies on the onboard T800 motion controller.)
  * **Serialized publish lock + epoch fencing**: pause, stop, watchdog, abort,
    and posture-loss transitions advance `_epoch` before acquiring `_pub_lock`
    so no stale in-flight velocity command can land after a zero brake.
  * **`dry_run: true` by default**: wiring and starting the card never moves
    hardware until an operator explicitly disables `dry_run`.
  * **Walk-state admission**: requires fresh `/motion/motion_state` in
    `WALK_MOTION_STATES` (`rl_basic`, `walk`, `lower_body_balance`) when
    `require_standing` is enabled.
  * **Bundle motion arbitration**: integrates with `T800DeviceBundle`'s
    `MotionInterruptGroup`, `_motion_gate`, and `SafetyControlPlugin`.

Separation from `head_servo.py`:
  `loco_servo` and `head_servo` intentionally remain separate plugin classes in
  this PR rather than sharing a common base. `loco_servo` drives chassis
  locomotion (`BodyVelCmd` via a 100 Hz repeat loop, walk-state posture
  admission, `dry_run`/`rotate_only`/`require_standing` toggles, and
  `MotionInterruptGroup` `halt() -> dict` with release-failure latching),
  whereas `head_servo` drives 2-axis neck joint overrides with independent
  head-only arbitration and a void `halt() -> None`. Keeping them decoupled
  avoids coupling chassis safety-latch semantics into neck control or
  refactoring an already-merged card inside this PR.
"""
from __future__ import annotations

import json
import math
import threading
import time
from typing import Callable

from common.control import ControlSink, parse_descriptor
from control import WALK_MOTION_STATES

AXIS_NAMES = ["vx", "vy", "vz", "wx", "wy", "wz"]
DEFAULT_EXPECTED_HZ = 10.0
MAX_HZ = 20.0
WATCHDOG_MS = 300
MAX_OBS_AGE_MS = 500
DEFAULT_CMD_DURATION_S = 0.5
DEFAULT_PUBLISH_RATE_HZ = 100.0
# Independent admission timeout (strictly tighter than ros.source_timeout_sec = 1.0 s).
# On real T800, /motion/motion_state publishes at ~5 Hz (10 s measured max age 0.203 s),
# so 0.5 s gives a ~2.5x cadence margin while stopping live commands within ~2-3 missed ticks.
MOTION_STATE_MAX_AGE_S = 0.5

# Bare static envelope measured on physical standing T800 (2026-12-29);
# consumers such as actucore/navi add their own clearance margin on top.
#   - width: 0.65 m -> half_width = 0.325 m
#   - depth: 0.25 m -> half_length = 0.125 m
#   - height: 1.74 m measured standing height
FOOTPRINT_HALF_WIDTH_M = 0.325
FOOTPRINT_HALF_LENGTH_M = 0.125
FOOTPRINT_HEIGHT_M = 1.74

# Autonomous navigation velocity bounds (always capped by config.yaml
# control.max_vx / max_vy / max_vyaw). Lateral vy is pinned to 0.0 until
# lateral gait response is measured on T800; max_wz=1.00 is an inherited
# G1 ceiling estimate (not an independent yaw sweep measurement) that covers
# the measured 0.50 rad/s turn deadband and was exercised in T800 navigate_to runs.
DEFAULT_MAX_VX_FORWARD = 0.60
DEFAULT_MAX_VX_BACKWARD = 0.50
DEFAULT_MAX_VY = 0.0
DEFAULT_MAX_WZ = 1.00

# SI acceleration limits (m/s^2 and rad/s^2); divided by expected_hz in
# build_descriptor() to obtain per-step deltas, then floored at each axis's
# standstill deadband per README_dev.md § limits.min_magnitude so ControlSink
# never clamps a standstill launch command back below the gait deadband.
# Note: at 10 Hz these SI values (0.15 m/s, 0.25 rad/s per step) are dominated
# by the measured deadband floors (0.40 m/s, 0.50 rad/s), allowing single-step
# launch out of standstill.
VX_ACCEL_MPS2 = 1.5
VY_ACCEL_MPS2 = 1.0
WZ_ACCEL_RADPS2 = 2.5
PINNED_ACCEL = 1e-6

# Measured on T800 rl_basic: vx=0.35 m/s does not step; vx=0.40 m/s walks reliably.
# wz=0.3/0.4 rad/s produces no standstill turn; wz=0.50 rad/s turns reliably.
# Unmeasured deadbands (lateral vy and while-moving floors) are declared 0.0;
# when rotate_only=True, _interface() lifts the moving yaw floor to the
# measured standstill deadband min_wz (0.50 rad/s) because the robot turns in place.
DEFAULT_MIN_VX = 0.40
DEFAULT_MIN_VY = 0.0
DEFAULT_MIN_WZ = 0.50
DEFAULT_MIN_VX_MOVING = 0.0
DEFAULT_MIN_VY_MOVING = 0.0
DEFAULT_MIN_WZ_MOVING = 0.0

_ZERO_TWIST = (0.0, 0.0, 0.0)


def _step_limit(accel_per_s2: float, expected_hz: float, floor: float) -> float:
    """Convert SI acceleration to per-step delta at expected_hz, floored at deadband."""
    per_step = float(accel_per_s2) / float(expected_hz)
    return max(per_step, float(floor))


def _is_zero_twist(vx: float, vy: float, wz: float) -> bool:
    return abs(vx) <= 1e-6 and abs(vy) <= 1e-6 and abs(wz) <= 1e-6


def build_descriptor(
    expected_hz: float = DEFAULT_EXPECTED_HZ,
    *,
    max_vx_forward: float = DEFAULT_MAX_VX_FORWARD,
    max_vx_backward: float = DEFAULT_MAX_VX_BACKWARD,
    max_vy: float = DEFAULT_MAX_VY,
    max_wz: float = DEFAULT_MAX_WZ,
    min_vx: float = DEFAULT_MIN_VX,
    min_wz: float = DEFAULT_MIN_WZ,
    footprint_half_width: float = FOOTPRINT_HALF_WIDTH_M,
    footprint_half_length: float = FOOTPRINT_HALF_LENGTH_M,
    footprint_height: float = FOOTPRINT_HEIGHT_M,
    footprint_source: str = "measured",
    rotate_only: bool = False,
) -> dict:
    """Authoritative motus.control/1 descriptor for EngineAI T800 base twist."""
    if not math.isfinite(expected_hz) or expected_hz <= 0.0:
        raise ValueError(f"expected_hz must be positive, got {expected_hz}")
    vx_fwd = 0.0 if rotate_only else float(max_vx_forward)
    vx_bwd = 0.0 if rotate_only else float(max_vx_backward)
    vy_bound = 0.0 if rotate_only else float(max_vy)
    vx_step = _step_limit(VX_ACCEL_MPS2, expected_hz, min_vx) if (vx_fwd > 0.0 or vx_bwd > 0.0) else PINNED_ACCEL
    vy_step = _step_limit(VY_ACCEL_MPS2, expected_hz, DEFAULT_MIN_VY) if vy_bound > 0.0 else PINNED_ACCEL
    min_vx_eff = 0.0 if rotate_only else float(min_vx)
    wz_moving = float(min_wz) if rotate_only else min(DEFAULT_MIN_WZ_MOVING, float(min_wz))
    return {
        "control_interface": "motus.control/1",
        "mode": "twist",
        "dof": 6,
        "joint_names": list(AXIS_NAMES),
        "units": {"linear": "m/s", "angular": "rad/s", "time": "s"},
        "limits": {
            "lower": [-vx_bwd, -vy_bound, 0.0, 0.0, 0.0, -float(max_wz)],
            "upper": [vx_fwd, vy_bound, 0.0, 0.0, 0.0, float(max_wz)],
            "max_delta_per_step": [
                vx_step,
                vy_step,
                PINNED_ACCEL,
                PINNED_ACCEL,
                PINNED_ACCEL,
                _step_limit(WZ_ACCEL_RADPS2, expected_hz, min_wz),
            ],
            "min_magnitude": [min_vx_eff, DEFAULT_MIN_VY, 0.0, 0.0, 0.0, float(min_wz)],
            "min_magnitude_moving": [
                min(DEFAULT_MIN_VX_MOVING, min_vx_eff),
                DEFAULT_MIN_VY_MOVING,
                0.0,
                0.0,
                0.0,
                wz_moving,
            ],
            # Explicit zero on any velocity axis must bypass max_delta_per_step
            # slew clamping so a single stop command brakes immediately.
            "zero_immediate": True,
        },
        "footprint": {
            "shape": "box",
            "half_width": float(footprint_half_width),
            "half_length": float(footprint_half_length),
            "front": float(footprint_half_length),
            "rear": float(footprint_half_length),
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
            "expected_hz": expected_hz,
            "watchdog_ms": WATCHDOG_MS,
            "max_obs_age_ms": MAX_OBS_AGE_MS,
        },
        "force_torque": None,
    }


def _default_motion_reader(state) -> Callable[[], dict]:
    """Read current T800 motion state and freshness from StatePlugin's public API."""
    def _read() -> dict:
        if state is None:
            return {"motion": "", "age_sec": None, "stale": True}
        status_fn = getattr(state, "motion_state_status", None)
        if callable(status_fn):
            snap = status_fn() or {}
            return {
                "motion": str(snap.get("motion") or ""),
                "age_sec": snap.get("age_sec"),
                "stale": bool(snap.get("stale", True)),
            }
        # Fail closed if no timestamped motion-state provider is available.
        return {"motion": "", "age_sec": None, "stale": True}
    return _read


class T800LocoServoPlugin:
    PREFIX = "loco_servo"
    SOFT_STOP_ELIGIBLE = True
    _TOGGLES = ("dry_run", "rotate_only", "require_standing")

    def __init__(
        self,
        config: dict,
        namespace: str,
        ros2,
        state=None,
        *,
        plugin_cfg: dict | None = None,
        motion_reader: Callable[[], dict] | None = None,
        velocity_publisher: Callable[[float, float, float], None] | None = None,
        clock: Callable[[], float] | None = None,
    ):
        self._root_config = dict(config or {})
        cfg = dict(
            plugin_cfg
            if plugin_cfg is not None
            else self._root_config.get("plugins", {}).get("loco_servo", {})
        )
        control_cfg = self._root_config.get("control", {})
        topics_cfg = self._root_config.get("topics", {})

        self._namespace = namespace
        self._ros2 = ros2
        self._state = state
        self._motion_reader = motion_reader or _default_motion_reader(state)
        self._custom_publisher = velocity_publisher
        self._custom_clock = clock
        self._clock = clock or time.monotonic
        self._body_vel_topic = str(topics_cfg.get("body_velocity", "/motion/body_vel_cmd"))

        self._expected_hz = float(cfg.get("expected_hz", DEFAULT_EXPECTED_HZ))
        if not math.isfinite(self._expected_hz) or not (0.0 < self._expected_hz <= MAX_HZ):
            raise ValueError(f"loco_servo.expected_hz must be in (0, {MAX_HZ}]")

        self._cmd_duration_s = float(cfg.get("cmd_duration_s", DEFAULT_CMD_DURATION_S))
        if not math.isfinite(self._cmd_duration_s) or not (0.15 <= self._cmd_duration_s <= 1.0):
            raise ValueError("loco_servo.cmd_duration_s must be in [0.15, 1.0]")

        self._publish_rate_hz = float(
            cfg.get("publish_rate_hz", control_cfg.get("velocity_rate_hz", DEFAULT_PUBLISH_RATE_HZ))
        )
        if not math.isfinite(self._publish_rate_hz) or not (10.0 <= self._publish_rate_hz <= 200.0):
            raise ValueError("loco_servo.publish_rate_hz must be in [10, 200]")

        # Dedicated admission timeout (never borrowed from ros.source_timeout_sec,
        # which controls unrelated dashboard state-topic staleness).
        self._motion_max_age_s = float(cfg.get("motion_state_max_age_s", MOTION_STATE_MAX_AGE_S))
        if not math.isfinite(self._motion_max_age_s) or self._motion_max_age_s <= 0.0:
            raise ValueError("loco_servo.motion_state_max_age_s must be positive")

        hard_vx = abs(float(control_cfg.get("max_vx", 2.0)))
        hard_vy = abs(float(control_cfg.get("max_vy", 1.0)))
        hard_wz = abs(float(control_cfg.get("max_vyaw", 2.0)))

        max_vx_fwd = min(abs(float(cfg.get("max_vx_forward", DEFAULT_MAX_VX_FORWARD))), hard_vx)
        max_vx_bwd = min(abs(float(cfg.get("max_vx_backward", DEFAULT_MAX_VX_BACKWARD))), hard_vx)
        max_vy = min(abs(float(cfg.get("max_vy", DEFAULT_MAX_VY))), hard_vy)
        max_wz = min(abs(float(cfg.get("max_wz", DEFAULT_MAX_WZ))), hard_wz)
        if (
            not all(math.isfinite(v) and v > 0.0 for v in (max_vx_fwd, max_vx_bwd, max_wz))
            or not (math.isfinite(max_vy) and max_vy >= 0.0)
        ):
            raise ValueError("loco_servo velocity limits must be finite (vx/wz > 0, vy >= 0)")

        self._min_vx = float(cfg.get("min_vx", DEFAULT_MIN_VX))
        self._min_wz = float(cfg.get("min_wz", DEFAULT_MIN_WZ))
        if not (math.isfinite(self._min_vx) and 0.0 <= self._min_vx <= max_vx_fwd):
            raise ValueError(f"loco_servo.min_vx must be in [0.0, {max_vx_fwd}]")
        if not (math.isfinite(self._min_wz) and 0.0 <= self._min_wz <= max_wz):
            raise ValueError(f"loco_servo.min_wz must be in [0.0, {max_wz}]")

        def _bool_cfg(key: str, default: bool) -> bool:
            raw = cfg.get(key, default)
            if raw is None:
                return default
            if not isinstance(raw, bool):
                raise ValueError(f"loco_servo.{key} must be a boolean")
            return raw

        self._dry_run = _bool_cfg("dry_run", True)
        self._rotate_only = _bool_cfg("rotate_only", False)
        self._require_standing = _bool_cfg("require_standing", True)

        self._descriptor_params = {
            "max_vx_forward": max_vx_fwd,
            "max_vx_backward": max_vx_bwd,
            "max_vy": max_vy,
            "max_wz": max_wz,
            "min_vx": self._min_vx,
            "min_wz": self._min_wz,
            "footprint_half_width": float(cfg.get("footprint_half_width", FOOTPRINT_HALF_WIDTH_M)),
            "footprint_half_length": float(cfg.get("footprint_half_length", FOOTPRINT_HALF_LENGTH_M)),
            "footprint_height": float(cfg.get("footprint_height", FOOTPRINT_HEIGHT_M)),
            "footprint_source": str(cfg.get("footprint_source", "measured")),
        }
        self._descriptor_raw = build_descriptor(
            self._expected_hz, rotate_only=self._rotate_only, **self._descriptor_params
        )
        self._descriptor = parse_descriptor(self._descriptor_raw)

        self._lock = threading.RLock()
        self._session_lock = threading.RLock()
        self._submit_lock = threading.RLock()
        self._pub_lock = threading.Lock()
        self._epoch = 0
        self._lifecycle_token = 0
        self._session_id = 0
        self._session_stamp_ms = 0
        self._submit_epoch: int | None = None
        self._holding_count = 0

        self._interrupt_group = None
        self._robot_node = None
        self._body_pub = None
        self._body_msg_type = None

        self._sub_node = None
        self._ticker = None
        self._sink: ControlSink | None = None
        self._running = False
        self._paused = False
        self._shutdown = False
        self._input_topic = ""

        # Continuous 100 Hz repeat-loop state (driven while live twist is non-zero).
        self._repeat_stop = threading.Event()
        self._repeat_wakeup = threading.Event()
        self._repeat_thread: threading.Thread | None = None
        self._live_twist: tuple[float, float, float] | None = None
        self._live_deadline: float = 0.0
        self._live_epoch: int = 0

        # Telemetry & diagnostics
        self._applied = 0
        self._published = 0
        self._holds = 0
        self._refused = 0
        self._publish_errors = 0
        self._last_command: dict | None = None
        self._last_twist: tuple[float, float, float] | None = None
        self._active_motion = False
        self._watchdog_held = False
        self._apply_rejected_posture = ""
        self._apply_publish_error = ""
        self._apply_zero_brake = False
        self._pub_err_streak = 0
        self._stop_err_streak = 0
        self._release_failed = False
        self._release_error: str | None = None

    # ── bundle lifecycle & arbitration hooks ─────────────────────────────────

    def set_interrupt_group(self, group) -> None:
        self._interrupt_group = group

    @property
    def admission_lock(self):
        return self._session_lock

    def needs_exclusive_output(self, action: str, args: dict) -> bool:
        if action == "config":
            return args.get("dry_run") is False
        if action == "start":
            with self._lock:
                dry_run = self._dry_run
            target_dry_run = args["dry_run"] if isinstance(args.get("dry_run"), bool) else dry_run
            return not target_dry_run
        if action == "resume":
            with self._lock:
                return not self._dry_run
        return False

    def output_reserved(self) -> bool:
        with self._lock:
            return (
                (self._running and not self._paused and not self._dry_run)
                or self._active_motion
                or self._holding_count > 0
                or self._release_failed
            )

    def motion_active(self) -> bool:
        with self._lock:
            return self._active_motion or self._holding_count > 0 or self._release_failed

    def start(self) -> None:
        """Prepare robot-side BodyVelCmd publisher; never subscribe or move on boot."""
        if self._custom_publisher is not None or self._ros2 is None:
            return
        from interface_protocol.msg import BodyVelCmd
        from rclpy.node import Node
        from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy

        with self._pub_lock:
            if self._body_pub is not None:
                return
            self._robot_node = Node("t800_loco_servo_pub", context=self._ros2.ctx_robot)
            self._ros2.executor_robot.add_node(self._robot_node)
            qos = QoSProfile(
                depth=10,
                history=HistoryPolicy.KEEP_LAST,
                reliability=ReliabilityPolicy.RELIABLE,
            )
            self._body_msg_type = BodyVelCmd
            self._body_pub = self._robot_node.create_publisher(BodyVelCmd, self._body_vel_topic, qos)

    def pause_for_explicit_command(self, reason: str = "") -> bool:
        """Preempt a running servo stream when an explicit motion card acts."""
        with self._session_lock:
            with self._lock:
                if not self._running or self._paused:
                    return False
        res = self._halt_action(True)
        if reason:
            print(f"[loco_servo] paused for explicit command: {reason}", flush=True)
        return res.get("state") == "paused"

    def halt(self) -> dict:
        """Immediate safe stop without tearing down ROS publisher."""
        with self._session_lock:
            with self._lock:
                # An interrupt must also cancel an in-flight subscription open.
                self._lifecycle_token += 1
                was_running = self._running
                was_live = self._active_motion or self._release_failed or not self._dry_run
                if not was_running and not self._active_motion and not self._release_failed and self._holding_count == 0:
                    return {"state": "idle", "was_active": False}
                self._paused = True
                self._epoch += 1
                if was_live:
                    self._holding_count += 1
        # In dry_run mode (with no active live motion or pending failed release),
        # never emit a zero BodyVelCmd onto the robot domain.
        self._hold(force_live=was_live, _pre_reserved=was_live)
        self._rebase_zero()
        with self._lock:
            if self._release_failed:
                return {
                    "state": "error",
                    "error": f"zero velocity release failed: {self._release_error}",
                    "release_failed": True,
                }
        return {"state": "paused" if was_running else "idle", "was_active": True}

    def stop(self) -> None:
        """Bundle shutdown: stop session, publish zero, join repeat loop, teardown ROS nodes."""
        with self._lock:
            self._shutdown = True
            self._lifecycle_token += 1
            self._session_id += 1
        self._stop()
        self._stop_repeat_thread()
        with self._pub_lock:
            node = self._robot_node
            self._robot_node = None
            self._body_pub = None
            self._body_msg_type = None
        if node is not None and self._ros2 is not None:
            try:
                self._ros2.executor_robot.remove_node(node)
            except Exception:
                pass
            try:
                node.destroy_node()
            except Exception:
                pass

    # ── MCP tool schema & dispatch ───────────────────────────────────────────

    def get_tool(self) -> dict:
        return {
            "name": "loco_servo",
            "type": "actuator",
            "multiInstance": False,
            "description": (
                "T800 底盘连续速度伺服（control/velocity）：接收 navi 等策略发来的 "
                "motus.control/1 twist 流，经 ControlSink 限幅、300ms 看门狗与 "
                "100Hz /motion/body_vel_cmd 下发给底盘。默认开启 dry_run 空跑，确认决策正常后再关闭。"
                "注：BodyVelCmd 不含固件 duration 字段，cmd_duration_s 为客户端重发租约；"
                "真机实测 /motion/body_vel_cmd 断流后原厂运控约 1.5s 自动停机。"
            ),
            "inputSchema": {
                "type": "object",
                "properties": {
                    "action": {
                        "type": "string",
                        # `config` is handled by dispatch() for the canvas
                        # configSchema modal, but deliberately omitted from
                        # the tool enum and x-action-params so an LLM cannot
                        # disable dry_run / require_standing / rotate_only.
                        "enum": ["start", "stop", "pause", "resume", "info"],
                    },
                    "input_topic": {
                        "type": "string",
                        "description": "control/velocity 指令流话题（如 /actucore/navi/cmd）",
                    },
                },
                "required": ["action"],
                "x-action-params": {
                    "pause": {
                        "params": [],
                        "description": "立即停稳底盘并暂停消费指令流",
                    },
                    "resume": {
                        "params": [],
                        "description": "恢复消费指令流",
                    },
                },
                "x-hooks": {
                    "on_interrupt_motion": {"action": "pause"},
                    "on_interrupt_all": {"action": "pause"},
                },
                "x-is-dangerous": True,
                "x-resource": ["base"],
            },
            "topic_in": [
                {
                    "format": "control/velocity",
                    "desc": "motus.control/1 twist [vx, vy, vz, wx, wy, wz]",
                },
            ],
            "configSchema": {
                "type": "object",
                "properties": {
                    "dry_run": {
                        "type": "boolean",
                        "default": True,
                        "title": "空跑模式 (dry_run)",
                        "description": "开启时只校验和计数，不向底盘发送任何速度指令",
                        "scope": "instance",
                    },
                    "rotate_only": {
                        "type": "boolean",
                        "default": False,
                        "title": "仅转向模式 (rotate_only)",
                        "description": "开启时强制 vx=vy=0，只允许原地转向 wz",
                        "scope": "instance",
                    },
                    "require_standing": {
                        "type": "boolean",
                        "default": True,
                        "title": "要求可行走运控态 (require_standing)",
                        "description": "校验 T800 motion_state 处于 rl_basic/walk/lower_body_balance 才执行",
                        "scope": "instance",
                    },
                },
            },
        }

    def dispatch(self, action: str, args: dict):
        if action in ("info", "status"):
            return self._info()
        if action == "start":
            return self._start(args)
        if action == "stop":
            return self._stop()
        if action == "pause":
            return self._halt_action(True)
        if action == "resume":
            return self._halt_action(False)
        if action == "config":
            return self._config(args)
        return {"error": f"unknown loco_servo action: {action}", "code": "INVALID_ARGUMENT"}

    # ── actions ──────────────────────────────────────────────────────────────

    def _wall_ms(self) -> int:
        if self._custom_clock is not None:
            return int(self._custom_clock() * 1000)
        return int(time.time() * 1000)

    def _blocking_outputs(self) -> list[str]:
        if self._interrupt_group is None:
            return []
        try:
            # Exclude speaker alongside self (matching teleop_control and
            # main._NON_JOINT_OUTPUTS): audio playback never moves the chassis.
            return list(self._interrupt_group.blocking_outputs(exclude=("loco_servo", "speaker")))
        except Exception as exc:
            # Fail closed if the interrupt group cannot be queried.
            return [f"interrupt_group_error:{exc}"]

    def _validate_toggles(self, args: dict) -> tuple[dict | None, dict | None]:
        changed = {}
        for key in self._TOGGLES:
            if key in args and args[key] is not None:
                if not isinstance(args[key], bool):
                    return None, {"error": f"{key} 必须是布尔值", "code": "INVALID_ARGUMENT"}
                changed[key] = args[key]
        return changed, None

    def _apply_toggles(self, changed: dict, *, check_arbitration: bool = False) -> dict | None:
        if not changed:
            return {}
        need_brake = False
        enabled_live = False
        reconfigured_desc = None
        if check_arbitration and "dry_run" in changed and not changed["dry_run"]:
            with self._lock:
                if self._release_failed:
                    return {
                        "error": f"previous zero velocity release failed: {self._release_error}",
                        "code": "RELEASE_FAILED",
                        "release_failed": True,
                    }
                need_blocker_check = self._dry_run and self._running and not self._paused
            if need_blocker_check:
                # Query MotionInterruptGroup outside self._lock to avoid
                # lock-order inversion with interrupt callbacks calling halt().
                blockers = self._blocking_outputs()
                if blockers:
                    return {
                        "error": "motion output is active or still settling",
                        "code": "MOTION_BUSY",
                        "blocking_outputs": blockers,
                    }
        with self._lock:
            if check_arbitration and "dry_run" in changed and not changed["dry_run"] and self._release_failed:
                return {
                    "error": f"previous zero velocity release failed: {self._release_error}",
                    "code": "RELEASE_FAILED",
                    "release_failed": True,
                }
            owns_chassis = (
                (self._running and not self._paused and not self._dry_run)
                or self._active_motion
                or self._release_failed
            )
            if "dry_run" in changed:
                if not self._dry_run and changed["dry_run"] and owns_chassis:
                    need_brake = True
                if self._dry_run and not changed["dry_run"]:
                    enabled_live = True
                    # Invalidate any in-flight command received during dry_run
                    # and clear cached twist so live mode only executes fresh commands.
                    self._epoch += 1
                    self._session_stamp_ms = self._wall_ms()
                    self._live_twist = None
                    self._live_deadline = 0.0
                    self._last_twist = _ZERO_TWIST
                self._dry_run = changed["dry_run"]
            if "rotate_only" in changed:
                if not self._rotate_only and changed["rotate_only"] and owns_chassis:
                    need_brake = True
                if self._rotate_only != changed["rotate_only"]:
                    self._rotate_only = changed["rotate_only"]
                    self._descriptor_raw = build_descriptor(
                        self._expected_hz, rotate_only=self._rotate_only, **self._descriptor_params
                    )
                    self._descriptor = parse_descriptor(self._descriptor_raw)
                    reconfigured_desc = self._descriptor
            if "require_standing" in changed:
                if not self._require_standing and changed["require_standing"] and owns_chassis:
                    need_brake = True
                self._require_standing = changed["require_standing"]
            if need_brake:
                self._holding_count += 1
        if reconfigured_desc is not None:
            with self._submit_lock:
                with self._lock:
                    sink = self._sink
                if sink is not None:
                    sink.reconfigure(reconfigured_desc)
        if enabled_live:
            self._advance_sink_min_stamp()
            self._rebase_zero()
            print("[loco_servo] live control enabled (dry_run=False)", flush=True)
        if need_brake:
            # Output was live before applying the new limits, even if it is dry now.
            self._hold(force_live=True, _pre_reserved=True)
            self._rebase_zero()
            with self._lock:
                if self._release_failed:
                    return {
                        "error": f"zero velocity release failed: {self._release_error}",
                        "code": "RELEASE_FAILED",
                        "release_failed": True,
                    }
        return changed

    def _status_summary(self) -> dict:
        posture_problem = self._posture_problem()
        motion_snapshot = {}
        try:
            raw = self._motion_reader() or {}
            motion_snapshot = {
                "current_motion": raw.get("motion") or "unknown",
                "age_sec": round(float(raw["age_sec"]), 3) if isinstance(raw.get("age_sec"), (int, float)) else None,
                "stale": bool(raw.get("stale", True)),
            }
        except Exception:
            motion_snapshot = {"current_motion": "unknown", "age_sec": None, "stale": True}
        with self._lock:
            state = ("paused" if self._paused else "running") if self._running else "idle"
            return {
                "state": state,
                "input": self._input_topic,
                "dry_run": self._dry_run,
                "rotate_only": self._rotate_only,
                "require_standing": self._require_standing,
                "applied": self._applied,
                "published": self._published,
                "holds": self._holds,
                "refused": self._refused,
                "publish_errors": self._publish_errors,
                "last_twist": list(self._last_twist) if self._last_twist else None,
                "motion_state": motion_snapshot,
                "posture_problem": posture_problem,
                "release_failed": self._release_failed,
                "release_error": self._release_error,
                "last": self._last_command,
            }

    def _config(self, args: dict) -> dict:
        changed, err = self._validate_toggles(args)
        if err is not None:
            summary = self._status_summary()
            return {
                "ok": False,
                "state": summary["state"],
                "code": err.get("code", "INVALID_ARGUMENT"),
                "message": err["error"],
                "dry_run": summary["dry_run"],
                "require_standing": summary["require_standing"],
            }
        applied = self._apply_toggles(changed, check_arbitration=True)
        if isinstance(applied, dict) and "error" in applied:
            summary = self._status_summary()
            reply = {
                "ok": False,
                "state": summary["state"],
                "code": applied.get("code", "MOTION_BUSY"),
                "error": applied["error"],
                "blocking_outputs": applied.get("blocking_outputs", []),
            }
            if applied.get("release_failed"):
                reply["release_failed"] = True
            return reply
        return {
            "ok": True,
            "status": "configured",
            "config": applied or {},
            **self._status_summary(),
        }

    def _start(self, args: dict) -> dict:
        changed, err = self._validate_toggles(args)
        if err is not None:
            return {
                "ok": False,
                "state": "error",
                "code": err.get("code", "INVALID_ARGUMENT"),
                "message": err["error"],
            }

        topic = (args.get("input_topic") or "").strip()
        if not topic:
            topics = args.get("input_topics") or []
            if topics:
                topic = str(topics[0] or "").strip()
        if not topic:
            return {
                "state": "error",
                "message": "缺少 input_topic，请在画布上将 control/velocity 连入 loco_servo",
            }

        with self._lock:
            target_dry_run = changed["dry_run"] if "dry_run" in changed else self._dry_run
            if self._release_failed:
                return {
                    "state": "error",
                    "error": f"previous zero velocity release failed: {self._release_error}",
                    "release_failed": True,
                }
            token = self._lifecycle_token

        if not target_dry_run:
            # Query outside self._lock to avoid lock-order inversion with MotionInterruptGroup.
            blockers = self._blocking_outputs()
            if blockers:
                return {
                    "state": "error",
                    "error": "motion output is active or still settling",
                    "blocking_outputs": blockers,
                }

        applied = self._apply_toggles(changed, check_arbitration=False)
        if isinstance(applied, dict) and "error" in applied:
            return {
                "state": "error",
                "code": applied.get("code", "RELEASE_FAILED"),
                "error": applied["error"],
                "release_failed": bool(applied.get("release_failed", False)),
            }

        with self._lock:
            if self._shutdown:
                return {"state": "error", "message": "驱动正在关闭"}
            if self._lifecycle_token != token:
                return {"state": "idle", "message": "启动已被中断"}
            if self._running and topic == self._input_topic:
                unpaused = False
                if self._paused:
                    self._paused = False
                    self._session_stamp_ms = self._wall_ms()
                    unpaused = True
                if unpaused:
                    self._advance_sink_min_stamp()
                return self._start_reply()
            self._lifecycle_token += 1
            token = self._lifecycle_token
            self._session_id += 1
            session_id = self._session_id
            if self._running:
                old_node, old_ticker = self._sub_node, self._ticker
                rewire_owning = (
                    (not self._paused and not self._dry_run)
                    or self._active_motion
                    or self._release_failed
                )
                self._sub_node = self._ticker = self._sink = None
                self._running = self._paused = False
                self._epoch += 1
                if rewire_owning:
                    self._holding_count += 1
            else:
                old_node = old_ticker = None
                rewire_owning = False

        if rewire_owning:
            self._hold(force_live=True, _pre_reserved=True)
        if old_node is not None:
            self._close_node(old_node, old_ticker)

        with self._lock:
            if self._shutdown or self._lifecycle_token != token:
                return {"state": "idle", "message": "启动已被中断"}
            if self._release_failed:
                return {
                    "state": "error",
                    "error": f"zero velocity release failed while switching input_topic: {self._release_error}",
                    "release_failed": True,
                }
            is_dry_run = self._dry_run

        if not is_dry_run:
            blockers = self._blocking_outputs()
            if blockers:
                return {
                    "state": "error",
                    "error": "motion output is active or still settling",
                    "blocking_outputs": blockers,
                }

        with self._lock:
            if self._shutdown or self._lifecycle_token != token:
                return {"state": "idle", "message": "启动已被中断"}
            if self._release_failed:
                return {
                    "state": "error",
                    "error": f"zero velocity release failed while switching input_topic: {self._release_error}",
                    "release_failed": True,
                }
            self._session_stamp_ms = self._wall_ms()
            sink_kwargs: dict = {
                "apply": self._apply,
                "on_watchdog": self._on_watchdog,
                "on_abort": self._on_abort,
                "hold_on_command_expiry": True,
                "min_stamp_ms": self._session_stamp_ms,
            }
            if self._custom_clock is not None:
                clock_ms = lambda: int(self._custom_clock() * 1000)
                sink_kwargs["clock"] = clock_ms
                sink_kwargs["wall_clock"] = clock_ms
            sink = ControlSink(self._descriptor, **sink_kwargs)
            sink.rebase((0.0,) * 6)

        try:
            opened = self._open(topic, session_id)
            if isinstance(opened, tuple) and len(opened) == 2:
                node, ticker = opened
            else:
                node, ticker = opened, None
        except Exception as exc:
            return {"state": "error", "message": f"订阅 {topic} 失败：{exc}"}

        with self._session_lock:
            with self._lock:
                cancelled = self._shutdown or self._lifecycle_token != token
                if not cancelled:
                    self._epoch += 1
                    self._session_stamp_ms = self._wall_ms()
                    sink.advance_min_stamp_ms(self._session_stamp_ms)
                    self._input_topic = topic
                    self._paused = False
                    self._watchdog_held = False
                    self._sink = sink
                    self._sub_node = node
                    self._ticker = ticker
                    self._running = True
                    self._ensure_repeat_thread()
                    reply = self._start_reply()
        if cancelled:
            self._close_node(node, ticker)
            return {"state": "idle", "message": "启动已被中断"}
        return reply

    def _start_reply(self) -> dict:
        summary = self._status_summary()
        return {
            **summary,
            # Actuator lifecycle contract: `start` returns state="ready", `stop` returns state="idle".
            "state": "ready",
            "stream_state": summary["state"],
            "publish_rate_hz": self._publish_rate_hz,
            "cmd_duration_s": self._cmd_duration_s,
            "control_interface": self._interface(),
        }

    def _halt_action(self, halted: bool) -> dict:
        if not halted:
            with self._lock:
                if self._release_failed:
                    return {
                        "state": "error",
                        "error": f"previous zero velocity release failed: {self._release_error}",
                        "release_failed": True,
                    }
                is_dry_run = self._dry_run
            if not is_dry_run:
                blockers = self._blocking_outputs()
                if blockers:
                    return {
                        "state": "error",
                        "error": "motion output is active or still settling",
                        "blocking_outputs": blockers,
                    }
        resumed = False
        need_hold = False
        hold_live = False
        with self._session_lock:
            with self._lock:
                if halted:
                    self._lifecycle_token += 1
                if self._shutdown and not halted:
                    return {"state": "error", "message": "驱动正在关闭"}
                if not self._running:
                    return {"state": "idle", "message": "卡片未在运行"}
                if halted:
                    # Idempotent pause: if already paused with no active motion or failed
                    # release, never emit another zero velocity that could disturb another card.
                    was_owning = (
                        (not self._paused and not self._dry_run)
                        or self._active_motion
                        or self._release_failed
                    )
                    if self._paused and not was_owning:
                        return self._status_summary()
                    self._paused = True
                    self._epoch += 1
                    need_hold = True
                    hold_live = was_owning
                    if hold_live:
                        self._holding_count += 1
                else:
                    if self._paused:
                        resumed = True
                        self._session_stamp_ms = self._wall_ms()
                    self._paused = False
        if need_hold:
            self._hold(force_live=hold_live, _pre_reserved=hold_live)
            self._rebase_zero()
        elif resumed:
            self._advance_sink_min_stamp()
            print("[loco_servo] resumed: fresh valid commands may move the chassis", flush=True)
        return self._status_summary()

    def _stop(self) -> dict:
        with self._session_lock:
            with self._lock:
                # Always advance lifecycle/session tokens even if not yet running so
                # any concurrent start() blocked in rewire teardown or _open() is cancelled.
                self._lifecycle_token += 1
                self._session_id += 1
                was_running = self._running
                was_owning = (
                    (self._running and not self._paused and not self._dry_run)
                    or self._active_motion
                    or self._holding_count > 0
                    or self._release_failed
                )
                if not was_running and not was_owning:
                    return {"state": "idle"}
                self._running = False
                self._paused = False
                self._watchdog_held = False
                self._epoch += 1
                self._live_twist = None
                self._live_deadline = 0.0
                self._sink = None
                if was_owning:
                    self._holding_count += 1
                else:
                    self._active_motion = False
                node, ticker = self._sub_node, self._ticker
                self._sub_node = self._ticker = None
        try:
            # Only publish zero velocity if this card still owned the chassis
            # or is retrying a previously failed zero-velocity release.
            if was_owning:
                self._hold(force_live=True, _pre_reserved=True)
        finally:
            if was_running:
                self._close_node(node, ticker)
        with self._lock:
            if self._release_failed:
                return {
                    "state": "error",
                    "error": f"zero velocity release failed: {self._release_error}",
                    "release_failed": True,
                }
        return {"state": "idle"}

    def _interface(self) -> dict:
        with self._lock:
            out = dict(self._descriptor_raw)
            if self._dry_run:
                out["dry_run"] = True
            if self._rotate_only:
                out["rotate_only"] = True
        return out

    def _info(self) -> dict:
        summary = self._status_summary()
        with self._lock:
            return {
                **summary,
                "publish_rate_hz": self._publish_rate_hz,
                "cmd_duration_s": self._cmd_duration_s,
                "lease_scope": "client_repeat_loop",
                "firmware_stop_on_silence": "measured_1.5s",
                "control_interface": self._interface(),
            }

    # ── ROS2 subscription (core domain) & watchdog ───────────────────────────

    def _open(self, topic: str, session_id: int | None = None):
        if self._ros2 is None:
            return None, None
        from rclpy.node import Node
        from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
        from std_msgs.msg import String

        node = Node(f"t800_loco_servo_{abs(hash(topic)) % 100000}", context=self._ros2.ctx_core)
        qos = QoSProfile(
            depth=1,
            history=HistoryPolicy.KEEP_LAST,
            reliability=ReliabilityPolicy.BEST_EFFORT,
        )
        try:
            node.create_subscription(
                String, topic, lambda msg: self._on_message(msg, session_id=session_id), qos
            )
            ticker = node.create_timer(
                WATCHDOG_MS / 2000.0, lambda: self._tick(session_id=session_id)
            )
            self._ros2.executor_core.add_node(node)
        except Exception:
            self._close_node(node, None)
            raise
        return node, ticker

    def _close_node(self, node, ticker) -> None:
        if node is None:
            return
        if ticker is not None:
            try:
                node.destroy_timer(ticker)
            except Exception:
                pass
        if self._ros2 is not None:
            try:
                self._ros2.executor_core.remove_node(node)
            except Exception:
                pass
        try:
            node.destroy_node()
        except Exception:
            pass

    def _on_message(self, message, *, session_id: int | None = None) -> None:
        # The subscription survives pause/resume and dry-run changes. Capture
        # the command epoch before decoding, not just the subscription identity.
        with self._lock:
            if self._paused or not self._running or self._shutdown:
                return
            if session_id is not None and self._session_id != session_id:
                return
            received_epoch = self._epoch
        raw_data = message.data if hasattr(message, "data") else message
        if isinstance(raw_data, dict):
            command = raw_data
        else:
            try:
                command = json.loads(raw_data)
            except (ValueError, TypeError):
                return
        self.handle_command(command, session_id=session_id, received_epoch=received_epoch)

    def handle_command(
        self, command: dict, *, session_id: int | None = None, received_epoch: int | None = None
    ) -> None:
        """Process one decoded `motus.control/1` command dict (also used in offline tests)."""
        with self._lock:
            sink = self._sink
            dry_run = self._dry_run
            epoch = self._epoch
            if (
                self._shutdown
                or not self._running
                or self._paused
                or sink is None
                or self._holding_count
                or self._release_failed
                or (received_epoch is not None and epoch != received_epoch)
                or (session_id is not None and self._session_id != session_id)
            ):
                return
        if not dry_run:
            problem = self._posture_problem()
            if problem:
                with self._lock:
                    if (
                        self._epoch != epoch
                        or self._sink is not sink
                        or (session_id is not None and self._session_id != session_id)
                    ):
                        return
                    self._refused += 1
                    self._last_command = {
                        "verdict": "REFUSED",
                        "reason": problem,
                        "at": time.time(),
                    }
                    need_brake = self._active_motion
                    if need_brake:
                        self._holding_count += 1
                if need_brake:
                    self._hold(force_live=True, _pre_reserved=True)
                self._rebase_zero()
                return
        with self._submit_lock:
            with self._lock:
                if (
                    self._shutdown
                    or not self._running
                    or self._paused
                    or self._epoch != epoch
                    or self._sink is not sink
                    or (session_id is not None and self._session_id != session_id)
                ):
                    return
                self._apply_rejected_posture = ""
                self._apply_publish_error = ""
                self._apply_zero_brake = False
                self._submit_epoch = epoch
            try:
                outcome = sink.submit(command)
            finally:
                with self._lock:
                    self._submit_epoch = None
            need_rebase = False
            with self._lock:
                if (
                    (
                        self._epoch != epoch
                        and not self._apply_rejected_posture
                        and not self._apply_publish_error
                        and not self._apply_zero_brake
                    )
                    or (session_id is not None and self._session_id != session_id)
                ):
                    return
                if self._apply_rejected_posture:
                    need_rebase = True
                    self._last_command = {
                        "verdict": "REFUSED",
                        "reason": self._apply_rejected_posture,
                        "at": time.time(),
                    }
                elif self._apply_publish_error:
                    need_rebase = True
                    self._last_command = {
                        "verdict": "PUBLISH_FAILED",
                        "reason": self._apply_publish_error,
                        "at": time.time(),
                    }
                else:
                    self._last_command = {
                        "verdict": str(getattr(outcome.verdict, "name", outcome.verdict)),
                        "reason": outcome.reason,
                        "at": time.time(),
                    }
                    if not outcome.applied:
                        self._refused += 1
                    else:
                        expires_at_ms = getattr(outcome, "expires_at_ms", None)
                        if (
                            self._live_twist is not None
                            and isinstance(expires_at_ms, (int, float))
                            and not isinstance(expires_at_ms, bool)
                        ):
                            # outcome.expires_at_ms uses ControlSink's monotonic clock
                            # (same epoch as self._clock()), NOT wall-clock time.time().
                            self._live_deadline = min(self._live_deadline, float(expires_at_ms) / 1000.0)
            if need_rebase:
                self._rebase_zero()

    def _tick(self, *, session_id: int | None = None) -> None:
        with self._lock:
            if session_id is not None and self._session_id != session_id:
                return
            epoch = self._epoch
            active_live = self._active_motion and not self._dry_run
        if active_live and self._posture_problem():
            if self._hold(expected_epoch=epoch):
                self._rebase_zero()
            return
        with self._submit_lock:
            with self._lock:
                if session_id is not None and self._session_id != session_id:
                    return
                if not self._running or self._paused or self._epoch != epoch or self._sink is None:
                    return
                sink = self._sink
                self._submit_epoch = epoch
            try:
                sink.tick()
            finally:
                with self._lock:
                    self._submit_epoch = None

    def _advance_sink_min_stamp(self) -> None:
        with self._submit_lock:
            with self._lock:
                sink = self._sink
                stamp_ms = self._session_stamp_ms
            if sink is not None and stamp_ms > 0:
                sink.advance_min_stamp_ms(stamp_ms)

    def _rebase_zero(self) -> None:
        with self._submit_lock:
            with self._lock:
                sink = self._sink
            if sink is not None:
                try:
                    sink.rebase((0.0,) * 6)
                except Exception:
                    pass

    def _on_watchdog(self) -> None:
        with self._lock:
            epoch = self._submit_epoch
            if epoch is None or epoch != self._epoch:
                return
            self._watchdog_held = True
        if self._hold(expected_epoch=epoch):
            self._rebase_zero()

    def _on_abort(self, _reason: str = "") -> None:
        self._on_watchdog()

    # ── motion-state admission & continuous 100Hz publishing ─────────────────

    def _posture_problem(self) -> str:
        if not self._require_standing:
            return ""
        try:
            snap = self._motion_reader() or {}
            motion = str(snap.get("motion") or "")
            age = snap.get("age_sec")
            age_ok = (
                isinstance(age, (int, float)) and not isinstance(age, bool)
                and 0.0 <= age <= self._motion_max_age_s
            )
            if not motion or snap.get("stale") or not age_ok:
                return "motion_state 缺失或过期（等待 /motion/motion_state）"
            if motion not in WALK_MOTION_STATES:
                return (
                    f"T800 motion_state={motion}，"
                    f"不在可行走运控态（{'/'.join(WALK_MOTION_STATES)}）"
                )
            return ""
        except Exception as exc:
            return f"读取 motion_state 失败：{exc}"

    def _ensure_repeat_thread(self) -> None:
        with self._lock:
            if self._repeat_thread is not None and self._repeat_thread.is_alive():
                return
            self._repeat_stop.clear()
            self._repeat_thread = threading.Thread(
                target=self._repeat_loop,
                daemon=True,
                name="t800_loco_servo_repeat",
            )
            self._repeat_thread.start()

    def _stop_repeat_thread(self) -> None:
        self._repeat_stop.set()
        self._repeat_wakeup.set()
        with self._lock:
            thread = self._repeat_thread
            self._repeat_thread = None
        if thread is not None and thread.is_alive():
            thread.join(timeout=1.0)

    def _repeat_loop(self) -> None:
        period = 1.0 / self._publish_rate_hz
        while not self._repeat_stop.is_set():
            with self._lock:
                twist = self._live_twist
                deadline = self._live_deadline
                epoch = self._live_epoch
                running = (
                    self._running
                    and not self._paused
                    and not self._shutdown
                    and not self._dry_run
                    and not self._release_failed
                )
            if not running or twist is None:
                self._repeat_wakeup.wait(timeout=0.05)
                self._repeat_wakeup.clear()
                continue
            if self._clock() >= deadline or self._posture_problem():
                # A newer command can renew this lease while the state read runs.
                if self._hold(expected_epoch=epoch, expected_deadline=deadline):
                    self._rebase_zero()
                continue
            self._publish_live_once(epoch)
            self._repeat_stop.wait(timeout=period)

    def _publish_body_vel(self, vx: float, vy: float, wz: float) -> None:
        if self._custom_publisher is not None:
            self._custom_publisher(vx, vy, wz)
            return
        if self._body_pub is None or self._body_msg_type is None or self._robot_node is None:
            raise RuntimeError("loco_servo BodyVelCmd publisher is not initialized")
        msg = self._body_msg_type()
        msg.header.stamp = self._robot_node.get_clock().now().to_msg()
        msg.header.frame_id = "body"
        msg.linear_velocity = [float(vx), float(vy)]
        msg.yaw_velocity = float(wz)
        self._body_pub.publish(msg)

    def _publish_live_once(self, epoch: int) -> None:
        with self._pub_lock:
            # Read the latest _live_twist inside _pub_lock so the repeat thread
            # can never write back an older twist after _apply() updates it.
            with self._lock:
                if (
                    self._shutdown
                    or not self._running
                    or self._paused
                    or self._dry_run
                    or self._release_failed
                    or self._epoch != epoch
                    or self._live_twist is None
                    or self._clock() >= self._live_deadline
                ):
                    return
                vx, vy, wz = self._live_twist
            try:
                self._publish_body_vel(vx, vy, wz)
                with self._lock:
                    self._published += 1
                    self._pub_err_streak = 0
            except Exception as exc:
                with self._lock:
                    self._publish_errors += 1
                    self._pub_err_streak += 1
                    self._live_twist = None
                    self._live_deadline = 0.0
                    streak = self._pub_err_streak
                if streak == 1 or streak % 100 == 0:
                    print(f"[loco_servo] BodyVelCmd publish failed (n={streak}): {exc}", flush=True)

    def _apply(self, values, _gripper=None) -> None:
        with self._lock:
            epoch = self._submit_epoch if self._submit_epoch is not None else self._epoch
            if (
                self._shutdown
                or not self._running
                or self._paused
                or self._release_failed
                or self._epoch != epoch
            ):
                return
            dry_run = self._dry_run
            duration_s = self._cmd_duration_s

        vx, vy, wz = float(values[0]), float(values[1]), float(values[5])
        if dry_run:
            with self._lock:
                self._applied += 1
                self._last_twist = (vx, vy, wz)
            return

        problem = self._posture_problem()
        if problem:
            with self._lock:
                if self._epoch != epoch:
                    return
                self._refused += 1
                self._apply_rejected_posture = problem
                need_brake = self._active_motion
            if need_brake:
                self._hold(expected_epoch=epoch)
            return

        if _is_zero_twist(vx, vy, wz):
            with self._lock:
                self._apply_zero_brake = True
            self._hold(expected_epoch=epoch)
            return

        with self._pub_lock:
            resuming_from_hold = False
            with self._lock:
                if (
                    self._shutdown
                    or not self._running
                    or self._paused
                    or self._release_failed
                    or self._epoch != epoch
                    or self._dry_run
                ):
                    return
                if self._watchdog_held:
                    self._watchdog_held = False
                    resuming_from_hold = True
            if resuming_from_hold:
                print(
                    f"[loco_servo] resuming live motion after watchdog/abort hold "
                    f"(vx={vx:+.2f}, vy={vy:+.2f}, wz={wz:+.2f})",
                    flush=True,
                )
            try:
                self._publish_body_vel(vx, vy, wz)
                with self._lock:
                    self._published += 1
                    if self._epoch != epoch:
                        # A brake is already queued behind this publish.
                        return
                    self._applied += 1
                    self._last_twist = (vx, vy, wz)
                    self._live_twist = (vx, vy, wz)
                    self._live_deadline = self._clock() + duration_s
                    self._live_epoch = epoch
                    self._active_motion = True
                    self._pub_err_streak = 0
                self._repeat_wakeup.set()
            except Exception as exc:
                with self._lock:
                    self._publish_errors += 1
                    self._pub_err_streak += 1
                    # Never keep re-publishing an older non-zero twist after a
                    # newer command fails to publish.
                    self._live_twist = None
                    self._live_deadline = 0.0
                    self._apply_publish_error = str(exc)
                    streak = self._pub_err_streak
                if streak == 1 or streak % 100 == 0:
                    print(f"[loco_servo] BodyVelCmd publish failed (n={streak}): {exc}", flush=True)

    def _hold(
        self, *, force_live: bool = False, _pre_reserved: bool = False,
        expected_epoch: int | None = None, expected_deadline: float | None = None,
    ) -> bool:
        """Return whether this brake was current. Publish failures latch _release_failed."""
        # Advance _epoch under _lock before waiting on _pub_lock so any
        # in-flight _apply() or repeat-loop publish is invalidated and cannot
        # emit a non-zero command after zero brake. Keep chassis ownership
        # reserved via _holding_count until the zero-velocity publish completes.
        with self._lock:
            if expected_epoch is not None and expected_epoch != self._epoch:
                return False
            if expected_deadline is not None and expected_deadline != self._live_deadline:
                return False
            self._epoch += 1
            self._live_twist = None
            self._live_deadline = 0.0
            if self._dry_run and not force_live:
                self._active_motion = False
                self._holds += 1
                self._last_twist = _ZERO_TWIST
                if _pre_reserved:
                    self._holding_count = max(0, self._holding_count - 1)
                return True
            if not _pre_reserved:
                self._holding_count += 1
        try:
            with self._pub_lock:
                try:
                    self._publish_body_vel(0.0, 0.0, 0.0)
                    with self._lock:
                        self._holds += 1
                        self._published += 1
                        self._last_twist = _ZERO_TWIST
                        self._active_motion = False
                        self._release_failed = False
                        self._release_error = None
                        self._stop_err_streak = 0
                except Exception as exc:
                    with self._lock:
                        self._publish_errors += 1
                        self._stop_err_streak += 1
                        self._active_motion = False
                        self._release_failed = True
                        self._release_error = str(exc)
                        streak = self._stop_err_streak
                    if streak == 1 or streak % 100 == 0:
                        print(f"[loco_servo] zero brake publish failed (n={streak}): {exc}", flush=True)
        finally:
            with self._lock:
                self._holding_count = max(0, self._holding_count - 1)
        return True
