#!/usr/bin/env python3
"""Continuous chassis velocity control (`motus.control/1` twist) for RobotEra Q5.

Follows the Unitree R1 `loco_servo` card contract (stream-shaped peer to
`base_drive`, inert bundle `start()`, LLM-facing `pause`/`resume` only, live
canvas toggles, command-level readiness gate, explicit-command preemption)
adapted to Q5's differential wheeled base and dual-DDS architecture:

  * **Differential wheeled limits**: `vy`, `vz`, `wx`, `wy` are pinned
    `lower == upper == 0` so lateral/vertical requests are loudly rejected and
    `actucore/navi` disables lateral motion automatically; `zero_immediate`
    lets an explicit stop bypass acceleration slew clamping.
  * **Dual-DDS bridge**: Domain 42 / FastDDS `control/velocity` messages are
    received in `q5_media_bridge.BridgeWorker` without altering producer
    timestamps, drained through a zero-priority bounded inbox into
    `common.control.ControlSink`, and dispatched over the shared Domain 211 /
    CycloneDDS `BaseCommandRouter` (`TwistStamped`, empty `frame_id`, zero stamp).
  * **Arbitration with `base_drive` / `loco_relative_move`**: all base cards
    share one `BaseCommandRouter`. Explicit `base_drive` / `loco_relative_move`
    actions preempt and pause `loco_servo` first; `loco_servo` refuses to start
    or resume while an explicit base card owns the chassis.
"""

from __future__ import annotations

import copy
import json
import math
import re
import threading
import time

from base_command import (
    BaseCommandRouter,
    MAX_ANGULAR_Z_RADPS as WZ_CEILING,
    MAX_LINEAR_X_MPS as VX_CEILING,
    create_base_router,
)
from common.control import ControlSink, parse_descriptor
from control_contract import q5_is_control_ready

CARD = "loco_servo"
TYPE = "actuator"
AXIS_NAMES = ["vx", "vy", "vz", "wx", "wy", "wz"]
DOF = 6
ZERO = (0.0,) * DOF

_TOPIC_RE = re.compile(r"^/[A-Za-z_][A-Za-z0-9_/]*$")

# Speed presets with paired observation-age, watchdog, and subprocess lease limits.
# Default is "slow" (0.15 m/s), matching the path verified on Beijing Q5 #010.
# With hold_on_command_expiry=False, worst-case travel on a stale perception
# frame is v * (max_obs_age_ms + watchdog_ms), and the process-crash backstop
# is v * command_lease_s (one frame beyond watchdog_ms). All presets stay
# <= 0.25 m on both paths:
#   slow:   0.15 * (0.60 + 0.50) = 0.165 m, lease 0.60 s -> 0.090 m
#   normal: 0.30 * (0.40 + 0.40) = 0.240 m, lease 0.50 s -> 0.150 m
#   fast:   0.50 * (0.25 + 0.25) = 0.250 m, lease 0.35 s -> 0.175 m
MAX_STALE_TRAVEL_M = 0.25
SPEED_PRESETS = {"slow": 0.15, "normal": 0.30, "fast": 0.50}
PRESET_MAX_OBS_AGE_MS = {"slow": 600, "normal": 400, "fast": 250}
PRESET_WATCHDOG_MS = {"slow": 500, "normal": 400, "fast": 250}
PRESET_COMMAND_LEASE_S = {"slow": 0.60, "normal": 0.50, "fast": 0.35}
DEFAULT_SPEED_PRESET = "slow"

DEFAULT_EXPECTED_HZ = 10.0
MAX_HZ = 20.0
WATCHDOG_MS = PRESET_WATCHDOG_MS[DEFAULT_SPEED_PRESET]
MAX_OBS_AGE_MS = PRESET_MAX_OBS_AGE_MS[DEFAULT_SPEED_PRESET]
MAX_TTL_MS = 600
FUTURE_TOLERANCE_MS = 50
DEFAULT_COMMAND_LEASE_S = PRESET_COMMAND_LEASE_S[DEFAULT_SPEED_PRESET]
LIFECYCLE_MAX_AGE_S = 2.5

# Conservative chosen software acceleration caps (not hardware maximums
# measured on Q5; chosen so a policy cannot kick the chassis and verified for
# smooth 4-step ramp-up to 0.15 m/s on Beijing Q5 #010).
DEFAULT_LINEAR_ACCEL = 0.30   # m/s^2 -> 0.03 m/s per frame @ 10 Hz
DEFAULT_ANGULAR_ACCEL = 1.50  # rad/s^2 -> 0.15 rad/s per frame @ 10 Hz
PINNED_ACCEL = 1e-6

DEFAULT_MIN_VX = 0.0
DEFAULT_MIN_WZ = 0.0
DEFAULT_MIN_WZ_MOVING = 0.0

# Static envelope from RobotEra Q5 Product Manual V2.0 (standing dimensions
# 582 x 519 x 1650 mm; resting arms/hands sit within the 519 mm base width).
DEFAULT_FOOTPRINT_HALF_WIDTH_M = 0.260  # 519 mm / 2 rounded conservatively up
DEFAULT_FOOTPRINT_HALF_LENGTH_M = 0.291 # 582 mm / 2 (navi reads half_length)
DEFAULT_FOOTPRINT_FRONT_M = DEFAULT_FOOTPRINT_HALF_LENGTH_M
DEFAULT_FOOTPRINT_REAR_M = DEFAULT_FOOTPRINT_HALF_LENGTH_M
# Estimated rounded-corner turning radius for Q5's 582 x 519 mm wheeled base
# (semi-major axis 0.291 m; avoids inflating a sharp-box 0.390 m diagonal;
# refine via config.yaml after measuring the corner fillet; navi adds its own
# 10% dynamic clearance margin -> 0.326 m turn circle).
DEFAULT_FOOTPRINT_TURN_RADIUS_M = 0.30
DEFAULT_FOOTPRINT_HEIGHT_M = 1.65       # 1650 mm
DEFAULT_FOOTPRINT_SOURCE = "vendor-spec"
VALID_FOOTPRINT_SOURCES = ("estimate", "vendor-spec", "measured")

_WORKER_PERIOD_S = 0.02
# Required silence after an interrupted velocity stream before a brand-new navi
# session may auto-resume a yielded/paused loco_servo (2x slow watchdog).
AUTO_RESUME_QUIET_S = 1.0
_CONFIG_KEYS = ("dry_run", "rotate_only", "speed_preset", "require_fsm_ready")


def _positive_finite(value, name: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"loco_servo.{name} must be a positive finite number")
    val = float(value)
    if not math.isfinite(val) or val <= 0.0:
        raise ValueError(f"loco_servo.{name} must be a positive finite number")
    return val


def _nonneg_finite(value, name: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"loco_servo.{name} must be a nonnegative finite number")
    val = float(value)
    if not math.isfinite(val) or val < 0.0:
        raise ValueError(f"loco_servo.{name} must be a nonnegative finite number")
    return val


def _step_limit(accel_per_s2: float, expected_hz: float, floor: float) -> float:
    return max(float(accel_per_s2) / float(expected_hz), float(floor))


def _is_zero_twist_json(raw: str) -> bool:
    try:
        payload = json.loads(raw)
        values = payload.get("values") if isinstance(payload, dict) else None
        return (
            isinstance(values, list)
            and len(values) == DOF
            and all(
                isinstance(v, (int, float)) and not isinstance(v, bool) and v == 0
                for v in values
            )
        )
    except (ValueError, TypeError, AttributeError):
        return False


class _LatestControlInbox:
    """Bounded receiver mailbox: one priority zero slot plus one latest motion slot."""

    def __init__(self):
        self._lock = threading.Lock()
        self._active = False
        self._generation = 0
        self._motion = None
        self._zero = None
        self._received = 0
        self._coalesced = 0
        self._cleared = 0
        self._processed = 0

    def activate(self, generation: int, active: bool) -> None:
        with self._lock:
            self._cleared += int(self._motion is not None) + int(self._zero is not None)
            self._motion = None
            self._zero = None
            self._generation = int(generation)
            self._active = bool(active)

    def put(self, raw_json: str, generation: int | None = None) -> bool:
        if not isinstance(raw_json, str) or len(raw_json) > 65536:
            return False
        zero = _is_zero_twist_json(raw_json)
        with self._lock:
            if not self._active:
                return False
            if generation is not None and generation != self._generation:
                return False
            self._received += 1
            if zero:
                self._coalesced += int(self._motion is not None) + int(self._zero is not None)
                self._motion = None
                self._zero = raw_json
            else:
                self._coalesced += int(self._motion is not None)
                self._motion = raw_json
            return True

    def take(self) -> str | None:
        with self._lock:
            if not self._active:
                return None
            if self._zero is not None:
                entry, self._zero = self._zero, None
            elif self._motion is not None:
                entry, self._motion = self._motion, None
            else:
                return None
            self._processed += 1
            return entry

    def info(self) -> dict:
        with self._lock:
            return {
                "active": self._active,
                "received": self._received,
                "processed": self._processed,
                "coalesced": self._coalesced,
                "cleared": self._cleared,
                "pending": int(self._motion is not None) + int(self._zero is not None),
            }


def build_descriptor(
    expected_hz: float = DEFAULT_EXPECTED_HZ,
    *,
    max_vx: float = SPEED_PRESETS[DEFAULT_SPEED_PRESET],
    max_wz: float = WZ_CEILING,
    linear_acceleration: float = DEFAULT_LINEAR_ACCEL,
    angular_acceleration: float = DEFAULT_ANGULAR_ACCEL,
    min_vx: float = DEFAULT_MIN_VX,
    min_wz: float = DEFAULT_MIN_WZ,
    min_wz_moving: float = DEFAULT_MIN_WZ_MOVING,
    watchdog_ms: int = WATCHDOG_MS,
    max_obs_age_ms: int = MAX_OBS_AGE_MS,
    footprint_half_width: float = DEFAULT_FOOTPRINT_HALF_WIDTH_M,
    footprint_half_length: float = DEFAULT_FOOTPRINT_HALF_LENGTH_M,
    footprint_turn_radius_m: float | None = DEFAULT_FOOTPRINT_TURN_RADIUS_M,
    footprint_source: str = DEFAULT_FOOTPRINT_SOURCE,
) -> dict:
    """Authoritative motus.control/1 twist descriptor for Q5 differential base."""
    expected_hz = _positive_finite(expected_hz, "expected_hz")
    if expected_hz > MAX_HZ:
        raise ValueError(f"loco_servo.expected_hz must be <= {MAX_HZ}")
    max_vx = _positive_finite(max_vx, "max_vx")
    max_wz = _positive_finite(max_wz, "max_wz")
    if max_vx > VX_CEILING:
        raise ValueError(f"loco_servo.max_vx must be <= {VX_CEILING}")
    if max_wz > WZ_CEILING + 1e-6:
        raise ValueError(f"loco_servo.max_wz must be <= {WZ_CEILING:.6f}")
    linear_acceleration = _positive_finite(linear_acceleration, "linear_acceleration")
    angular_acceleration = _positive_finite(angular_acceleration, "angular_acceleration")
    min_vx = _nonneg_finite(min_vx, "min_vx")
    min_wz = _nonneg_finite(min_wz, "min_wz")
    min_wz_moving = _nonneg_finite(min_wz_moving, "min_wz_moving")
    if min_vx > max_vx:
        raise ValueError("loco_servo.min_vx must not exceed max_vx")
    if min_wz > max_wz or min_wz_moving > max_wz:
        raise ValueError("loco_servo.min_wz must not exceed max_wz")
    watchdog_ms = int(_positive_finite(watchdog_ms, "watchdog_ms"))
    max_obs_age_ms = int(_positive_finite(max_obs_age_ms, "max_obs_age_ms"))
    footprint_half_width = _positive_finite(footprint_half_width, "footprint_half_width")
    footprint_half_length = _positive_finite(footprint_half_length, "footprint_half_length")
    if footprint_turn_radius_m is not None:
        footprint_turn_radius_m = _positive_finite(
            footprint_turn_radius_m, "footprint_turn_radius_m"
        )
        min_turn_r = max(footprint_half_width, footprint_half_length)
        if footprint_turn_radius_m < min_turn_r:
            raise ValueError(
                f"loco_servo.footprint_turn_radius_m ({footprint_turn_radius_m}) "
                f"must be >= max(half_width, half_length) ({min_turn_r})"
            )
    if footprint_source not in VALID_FOOTPRINT_SOURCES:
        raise ValueError(f"loco_servo.footprint_source must be one of {VALID_FOOTPRINT_SOURCES}")

    footprint = {
        "shape": "box",
        "half_width": footprint_half_width,
        "half_length": footprint_half_length,
        "front": footprint_half_length,
        "rear": footprint_half_length,
        "height": DEFAULT_FOOTPRINT_HEIGHT_M,
        "source": footprint_source,
        "arms": "at-rest",
    }
    if footprint_turn_radius_m is not None:
        footprint["turn_radius_m"] = footprint_turn_radius_m

    descriptor = {
        "control_interface": "motus.control/1",
        "mode": "twist",
        "dof": DOF,
        "joint_names": list(AXIS_NAMES),
        "units": {"linear": "m/s", "angular": "rad/s", "time": "s"},
        "limits": {
            "lower": [-max_vx, 0.0, 0.0, 0.0, 0.0, -max_wz],
            "upper": [max_vx, 0.0, 0.0, 0.0, 0.0, max_wz],
            # Acceleration per frame at expected_hz (no max_velocity — that
            # would be jerk in a velocity space).
            "max_delta_per_step": [
                _step_limit(linear_acceleration, expected_hz, min_vx),
                PINNED_ACCEL,
                PINNED_ACCEL,
                PINNED_ACCEL,
                PINNED_ACCEL,
                _step_limit(angular_acceleration, expected_hz, min_wz),
            ],
            "min_magnitude": [min_vx, 0.0, 0.0, 0.0, 0.0, min_wz],
            "min_magnitude_moving": [min_vx, 0.0, 0.0, 0.0, 0.0, min_wz_moving],
            # Explicit zero bypasses acceleration slew clamping for instant braking.
            "zero_immediate": True,
        },
        "groups": [
            {"name": "base", "offset": 0, "count": DOF, "unit": "m/s", "resource": "base"},
        ],
        "frame": "base_link",
        "rate": {
            "max_hz": MAX_HZ,
            "expected_hz": expected_hz,
            "watchdog_ms": watchdog_ms,
            "max_obs_age_ms": max_obs_age_ms,
        },
        "force_torque": None,
        "footprint": footprint,
    }
    parse_descriptor(descriptor)
    return descriptor


def _validate_topic(topic) -> str:
    if not isinstance(topic, str):
        raise ValueError("input_topic 必须是字符串")
    topic = topic.strip()
    if not topic or not _TOPIC_RE.fullmatch(topic) or "//" in topic or topic.endswith("/"):
        raise ValueError("input_topic 必须是合法的绝对 ROS 话题（如 /actucore/navi/cmd）")
    return topic


class Plugin:
    """Q5 continuous chassis velocity servo card (`loco_servo`)."""

    PREFIX = CARD

    def __init__(
        self,
        plugin_config: dict | None,
        namespace: str,
        executor,
        client,
        *,
        router: BaseCommandRouter | None = None,
        transport=None,
        clock=None,
        wall_clock=None,
    ):
        cfg = dict(plugin_config or {})
        self._ns = namespace
        self._executor = executor
        self._client = client
        self._clock = clock or (lambda: int(time.monotonic() * 1000))
        self._wall_clock = wall_clock or (lambda: int(time.time() * 1000))

        self._router = (
            router if router is not None
            else (transport if transport is not None else create_base_router(executor))
        )
        self._transport = self._router
        default_vx_ceiling = getattr(self._router, "max_linear_x_mps", VX_CEILING)
        default_wz_ceiling = getattr(self._router, "max_angular_z_radps", WZ_CEILING)

        self._expected_hz = _positive_finite(cfg.get("expected_hz", DEFAULT_EXPECTED_HZ), "expected_hz")
        if self._expected_hz > MAX_HZ:
            raise ValueError(f"loco_servo.expected_hz must be <= {MAX_HZ}")
        self._max_vx_ceiling = _positive_finite(cfg.get("max_vx", default_vx_ceiling), "max_vx")
        if self._max_vx_ceiling > VX_CEILING:
            raise ValueError(f"loco_servo.max_vx must be <= {VX_CEILING}")
        self._max_wz = _positive_finite(cfg.get("max_wz", default_wz_ceiling), "max_wz")
        if self._max_wz > WZ_CEILING + 1e-6:
            raise ValueError(f"loco_servo.max_wz must be <= {WZ_CEILING:.6f}")

        self._linear_accel = _positive_finite(
            cfg.get("linear_acceleration", DEFAULT_LINEAR_ACCEL), "linear_acceleration"
        )
        self._angular_accel = _positive_finite(
            cfg.get("angular_acceleration", DEFAULT_ANGULAR_ACCEL), "angular_acceleration"
        )
        self._min_vx = _nonneg_finite(cfg.get("min_vx", DEFAULT_MIN_VX), "min_vx")
        self._min_wz = _nonneg_finite(cfg.get("min_wz", DEFAULT_MIN_WZ), "min_wz")
        self._min_wz_moving = _nonneg_finite(
            cfg.get("min_wz_moving", min(DEFAULT_MIN_WZ_MOVING, self._min_wz)), "min_wz_moving"
        )
        self._footprint_half_width = _positive_finite(
            cfg.get("footprint_half_width", DEFAULT_FOOTPRINT_HALF_WIDTH_M), "footprint_half_width"
        )
        self._footprint_half_length = _positive_finite(
            cfg.get("footprint_half_length", DEFAULT_FOOTPRINT_HALF_LENGTH_M), "footprint_half_length"
        )
        raw_turn_r = cfg.get("footprint_turn_radius_m", DEFAULT_FOOTPRINT_TURN_RADIUS_M)
        self._footprint_turn_radius_m = (
            None if raw_turn_r is None else _positive_finite(raw_turn_r, "footprint_turn_radius_m")
        )
        self._footprint_source = str(cfg.get("footprint_source", DEFAULT_FOOTPRINT_SOURCE))
        self._command_lease_s = _positive_finite(
            cfg.get("command_lease_s", DEFAULT_COMMAND_LEASE_S), "command_lease_s"
        )
        if not (0.2 <= self._command_lease_s <= 2.0):
            raise ValueError("loco_servo.command_lease_s must be in [0.2, 2.0]")

        speed_preset = cfg.get("speed_preset", DEFAULT_SPEED_PRESET)
        if not isinstance(speed_preset, str) or speed_preset not in SPEED_PRESETS:
            raise ValueError(f"loco_servo.speed_preset must be one of {tuple(SPEED_PRESETS)}")
        self._speed_preset = speed_preset

        for key, default in (("dry_run", True), ("rotate_only", False), ("require_fsm_ready", True)):
            val = cfg.get(key, default)
            if type(val) is not bool:
                raise ValueError(f"loco_servo.{key} must be a boolean")
            setattr(self, f"_{key}", val)

        self._descriptor_raw = self._build_current_descriptor()
        self._descriptor = parse_descriptor(self._descriptor_raw)

        self._transport.register_servo(self)

        self._lock = threading.RLock()
        self._lifecycle_lock = threading.RLock()
        self._inbox = _LatestControlInbox()
        self._pending_io: list[tuple] | None = None
        self._worker_stop = threading.Event()
        self._worker_thread: threading.Thread | None = None

        self._sink: ControlSink | None = None
        self._generation = 0
        self._sub_generation = 0
        self._running = False
        self._paused = False
        self._auto_resume_armed = False
        self._pause_reason = ""
        self._resume_not_before_wall_ms = 0
        self._last_cmd_mono: float | None = None
        self._last_blocked_cmd_mono: float | None = None
        self._input_topic = ""
        self._hardware_moving = False

        self._applied = 0
        self._holds = 0
        self._refused = 0
        self._publish_errors = 0
        self._stop_failures = 0
        self._suppressed_translations = 0
        self._readiness_problem_msg = ""
        self._last_applied_values = ZERO
        self._last_command: dict | None = None
        self._last_error = ""

    def _effective_vx_limit(self) -> float:
        return min(SPEED_PRESETS[self._speed_preset], self._max_vx_ceiling)

    def _effective_command_lease_s(self) -> float:
        return min(self._command_lease_s, PRESET_COMMAND_LEASE_S[self._speed_preset])

    def _build_current_descriptor(self) -> dict:
        vx_limit = self._effective_vx_limit()
        return build_descriptor(
            self._expected_hz,
            max_vx=vx_limit,
            max_wz=self._max_wz,
            linear_acceleration=self._linear_accel,
            angular_acceleration=self._angular_accel,
            min_vx=min(self._min_vx, vx_limit),
            min_wz=self._min_wz,
            min_wz_moving=self._min_wz_moving,
            watchdog_ms=PRESET_WATCHDOG_MS[self._speed_preset],
            max_obs_age_ms=PRESET_MAX_OBS_AGE_MS[self._speed_preset],
            footprint_half_width=self._footprint_half_width,
            footprint_half_length=self._footprint_half_length,
            footprint_turn_radius_m=self._footprint_turn_radius_m,
            footprint_source=self._footprint_source,
        )

    def _new_sink(self, *, min_stamp_ms: float | None = None) -> ControlSink:
        # Keep hold_on_command_expiry=False (matching R1 and Tianyi 2.0):
        # ttl_ms and max_obs_age_ms gate admission on submit(), while live
        # motion is bounded by WATCHDOG_MS and the subprocess command_lease_s.
        # On Q5's Orin running vop + visual_depth (~300-450 ms obs age),
        # per-frame expiry holds fired between 10 Hz packets and reset the
        # slew ramp to 0, causing noticeable stutter during low-speed rotation.
        sink = ControlSink(
            self._descriptor,
            self._apply,
            on_watchdog=lambda: self._hold("watchdog"),
            on_abort=lambda: self._hold("abort"),
            clock=self._clock,
            wall_clock=self._wall_clock,
            hold_on_command_expiry=False,
            max_ttl_ms=MAX_TTL_MS,
            future_tolerance_ms=FUTURE_TOLERANCE_MS,
            require_observation=True,
            min_stamp_ms=self._wall_clock() if min_stamp_ms is None else min_stamp_ms,
            require_live_lease=True,
        )
        sink.rebase(ZERO)
        return sink

    # ── bundle lifecycle (deliberately inert on container boot) ──────────────

    def start(self):
        """Do not subscribe or drive wheels on container boot."""

    def stop(self):
        self._stop()

    # ── MCP tool schema & dispatch ───────────────────────────────────────────

    def get_tool(self) -> dict:
        watchdog_ms = PRESET_WATCHDOG_MS[self._speed_preset]
        return {
            "name": CARD,
            "type": TYPE,
            "multiInstance": False,
            "description": (
                "Q5 差速底盘连续速度控制（control/velocity）：订阅一路 motus.control/1 twist "
                f"指令流（6 维，仅接受 vx/wz，≤{self._expected_hz:g} Hz），经 ControlSink 校验与 "
                f"{watchdog_ms}ms 看门狗保护后驱动底盘。普通定长走动请用 base_drive，本卡专供 "
                "actucore/navi 等策略使用；默认开启 dry_run 空跑，首次真机实走前请在卡片齿轮配置中关闭空跑保护。"
            ),
            "inputSchema": {
                "type": "object",
                "properties": {
                    "action": {
                        "type": "string",
                        # `config` is handled by dispatch() from configSchema;
                        # omitted here so the LLM cannot toggle safety switches.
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
                        "description": "立即发送零速停止底盘、让出控制权并暂停（直到手动 resume）",
                    },
                    "resume": {
                        "params": [],
                        "description": "恢复接收新的速度指令流",
                    },
                },
                "x-hooks": {
                    "on_interrupt_motion": {"action": "pause", "params": {"reason": "interrupt"}},
                    "on_interrupt_all": {"action": "pause", "params": {"reason": "interrupt"}},
                },
                "x-is-dangerous": True,
                "x-resource": "base",
            },
            "topic_in": [
                {
                    "format": "control/velocity",
                    "desc": "motus.control/1 twist，6 维 [vx,vy,vz,wx,wy,wz]（仅 vx/wz）",
                }
            ],
            "configSchema": {
                "type": "object",
                "properties": {
                    "dry_run": {
                        "type": "boolean",
                        "default": self._dry_run,
                        "description": (
                            "空跑保护：照常接收、校验与计数，但不向底盘发送物理速度。"
                            "首次在真机联调 navi 时保持开启，确认方向与数值无误后再关闭"
                        ),
                    },
                    "rotate_only": {
                        "type": "boolean",
                        "default": self._rotate_only,
                        "description": "只转不走：发送前清零 vx，仅执行 wz 原地转向测试",
                    },
                    "speed_preset": {
                        "type": "string",
                        "enum": list(SPEED_PRESETS),
                        "default": self._speed_preset,
                        "description": (
                            "前进速度上限档位：slow=0.15(obs≤600ms) / normal=0.30(obs≤400ms) / "
                            "fast=0.50 m/s(obs≤250ms)（默认 slow 为真机实测档位，修改后重启 navi 读取新上限）"
                        ),
                    },
                    "require_fsm_ready": {
                        "type": "boolean",
                        "default": self._require_fsm_ready,
                        "description": (
                            "要求 Q5 motion_manager 为 active、/xbot_state 为 READY/ACTIVE "
                            "且 /joint_states 新鲜才允许物理输出（仅无真机台架调试时关闭）"
                        ),
                    },
                },
            },
            "control_interface": copy.deepcopy(self._interface()),
        }

    def dispatch(self, action: str, args: dict):
        args = dict(args or {})
        if action == "info":
            return self._info()
        with self._lifecycle_lock:
            if action == "config":
                return self._config(args)
            if action == "start":
                return self._start(args)
            if action == "stop":
                return self._stop()
            if action == "pause":
                return self._halt(True, auto_resume=(args.get("reason") == "interrupt"))
            if action == "resume":
                return self._halt(False)
        return None

    # ── actions ──────────────────────────────────────────────────────────────

    def _config(self, args: dict) -> dict:
        nested = args.get("config")
        if nested is not None and not isinstance(nested, dict):
            return {"ok": False, "state": "error", "message": "config must be an object"}
        updates = {}
        if isinstance(nested, dict):
            updates.update(nested)
        for key in _CONFIG_KEYS:
            if key in args:
                updates[key] = args[key]

        changed = {}
        need_hold = False
        pause_after_live_switch = False

        with self._lock:
            new_dry_run = self._dry_run
            new_rotate_only = self._rotate_only
            new_preset = self._speed_preset
            new_require_fsm = self._require_fsm_ready

            if "dry_run" in updates:
                if type(updates["dry_run"]) is not bool:
                    return {"ok": False, "state": "error", "message": "dry_run must be a boolean"}
                new_dry_run = updates["dry_run"]
            if "rotate_only" in updates:
                if type(updates["rotate_only"]) is not bool:
                    return {"ok": False, "state": "error", "message": "rotate_only must be a boolean"}
                new_rotate_only = updates["rotate_only"]
            if "require_fsm_ready" in updates:
                if type(updates["require_fsm_ready"]) is not bool:
                    return {"ok": False, "state": "error", "message": "require_fsm_ready must be a boolean"}
                new_require_fsm = updates["require_fsm_ready"]
            if "speed_preset" in updates:
                preset = updates["speed_preset"]
                if not isinstance(preset, str) or preset not in SPEED_PRESETS:
                    return {
                        "ok": False,
                        "state": "error",
                        "message": f"speed_preset must be one of {tuple(SPEED_PRESETS)}",
                    }
                new_preset = preset

            was_dry_run = self._dry_run
            preset_changed = new_preset != self._speed_preset

            if new_dry_run != self._dry_run:
                changed["dry_run"] = new_dry_run
            if new_rotate_only != self._rotate_only:
                changed["rotate_only"] = new_rotate_only
            if new_require_fsm != self._require_fsm_ready:
                changed["require_fsm_ready"] = new_require_fsm
            if preset_changed:
                changed["speed_preset"] = new_preset

            # If disabling dry_run while already streaming, pause first so
            # saving a form never launches live motion without explicit resume.
            if self._running and was_dry_run and not new_dry_run:
                pause_after_live_switch = True
            # If enabling dry_run or changing speed preset while moving, brake first.
            if self._running and ((not was_dry_run and new_dry_run) or preset_changed):
                need_hold = True

            self._dry_run = new_dry_run
            self._rotate_only = new_rotate_only
            self._require_fsm_ready = new_require_fsm
            self._speed_preset = new_preset

            if preset_changed:
                self._descriptor_raw = self._build_current_descriptor()
                self._descriptor = parse_descriptor(self._descriptor_raw)

            if pause_after_live_switch:
                self._paused = True
                self._auto_resume_armed = False
                self._pause_reason = "dry_run_switched_live"
                self._last_blocked_cmd_mono = None
                self._generation += 1
                self._inbox.activate(self._sub_generation, False)

            if self._running and self._sink is not None and preset_changed:
                self._sink.reconfigure(self._descriptor)
                self._sink.rebase(ZERO)

        if need_hold:
            # Always send physical zeros if we were previously live.
            self._hold("config_changed", force_physical=not was_dry_run)

        if changed:
            print(
                "[loco_servo] config updated: "
                + ", ".join(f"{k}={v}" for k, v in changed.items()),
                flush=True,
            )

        with self._lock:
            state = self._state_name()
            return {
                "ok": True,
                "state": state,
                "dry_run": self._dry_run,
                "rotate_only": self._rotate_only,
                "speed_preset": self._speed_preset,
                "require_fsm_ready": self._require_fsm_ready,
                "control_interface": self._interface(),
            }

    def _start(self, args: dict) -> dict:
        raw_topic = args.get("input_topic")
        if not raw_topic:
            topics = args.get("input_topics")
            if isinstance(topics, (list, tuple)) and topics:
                raw_topic = topics[0]
        try:
            topic = _validate_topic(raw_topic)
        except ValueError as exc:
            return {"state": "error", "message": str(exc)}

        if self._router.explicit_owner_active():
            owner = self._router.active_owner() or "base_drive"
            return {
                "state": "error",
                "message": f"{owner} 正在驱动底盘，请先停止 {owner} 后再启动 loco_servo",
            }

        cfg_sub = getattr(self._client, "configure_velocity_input", None)
        pop_vel = getattr(self._client, "pop_velocity_commands", None)
        if not callable(cfg_sub) or not callable(pop_vel):
            return {
                "state": "error",
                "message": "Domain 42 速度桥接（q5_media_bridge）不可用，无法订阅 control/velocity",
            }

        with self._lock:
            if self._running:
                if topic == self._input_topic:
                    return {
                        "state": "paused" if self._paused else "running",
                        "input": self._input_topic,
                        "dry_run": self._dry_run,
                        "rotate_only": self._rotate_only,
                        "speed_preset": self._speed_preset,
                        "control_interface": self._interface(),
                    }
                return {
                    "state": "error",
                    "message": f"已在运行（{self._input_topic}），更换话题前请先 stop",
                }
            dry_run = self._dry_run

        if not dry_run and not self._transport.start():
            return {
                "state": "error",
                "message": "Q5 底盘 CycloneDDS Domain 211 发布子进程未就绪",
            }

        with self._lock:
            self._generation += 1
            generation = self._generation
            self._sub_generation = generation
            self._sink = self._new_sink()
            self._input_topic = topic
            self._running = True
            self._paused = False
            self._auto_resume_armed = False
            self._pause_reason = ""
            self._resume_not_before_wall_ms = 0
            self._last_cmd_mono = None
            self._last_blocked_cmd_mono = None
            self._hardware_moving = False
            self._applied = 0
            self._holds = 0
            self._refused = 0
            self._publish_errors = 0
            self._stop_failures = 0
            self._suppressed_translations = 0
            self._readiness_problem_msg = ""
            self._last_applied_values = ZERO
            self._last_command = None
            self._last_error = ""
            self._inbox.activate(generation, True)
            self._worker_stop.clear()

        try:
            cfg_sub(topic, generation)
            worker = threading.Thread(
                target=self._worker_loop,
                daemon=True,
                name="q5_loco_servo",
            )
            with self._lock:
                self._worker_thread = worker
            worker.start()
        except Exception as exc:
            with self._lock:
                self._running = False
                self._sink = None
                self._inbox.activate(self._generation, False)
                self._last_error = str(exc)
            return {"state": "error", "message": f"启动失败: {exc}"}

        print(
            f"[loco_servo] streaming from {topic} "
            f"(dry_run={self._dry_run}, speed_preset={self._speed_preset})",
            flush=True,
        )
        return {
            "state": "running",
            "input": topic,
            "dry_run": self._dry_run,
            "rotate_only": self._rotate_only,
            "speed_preset": self._speed_preset,
            "control_interface": self._interface(),
        }

    def _halt(self, halted: bool, *, auto_resume: bool = False) -> dict:
        with self._lock:
            if not self._running:
                return {"state": "idle", "message": "卡片未在运行"}
            if not halted:
                if self._router.explicit_owner_active():
                    owner = self._router.active_owner() or "base_drive"
                    return {
                        "state": "error",
                        "message": f"{owner} 正在驱动底盘，请先停止 {owner} 后再恢复",
                    }
                dry_run = self._dry_run
            else:
                dry_run = True

        if not halted and not dry_run and not self._transport.start():
            return {
                "state": "error",
                "message": "Q5 底盘 CycloneDDS Domain 211 发布子进程未就绪",
            }

        if halted:
            with self._lock:
                self._paused = True
                self._generation += 1
                self._inbox.activate(self._sub_generation, False)
                if auto_resume:
                    # System interrupt hooks arm silence-gated auto-resume unless
                    # an explicit manual pause or safety lock is already active.
                    if self._pause_reason not in (
                        "dry_run_switched_live",
                        "worker_error",
                        "manual_pause",
                    ):
                        self._auto_resume_armed = True
                        self._pause_reason = "interrupt"
                        self._resume_not_before_wall_ms = max(
                            self._resume_not_before_wall_ms, self._wall_clock()
                        )
                        self._last_blocked_cmd_mono = self._clock() / 1000.0
                else:
                    # Manual operator pause explicitly yields control and stays
                    # paused until a manual resume (never auto-resumes on navi).
                    self._auto_resume_armed = False
                    if self._pause_reason not in ("dry_run_switched_live", "worker_error"):
                        self._pause_reason = "manual_pause"
                    self._last_blocked_cmd_mono = None
            self._hold("pause")
            with self._lock:
                if self._sink is not None:
                    self._sink.rebase(ZERO)
            return {"state": "paused", "input": self._input_topic}

        # Resuming: create a fresh sink with updated min_stamp_ms so commands
        # emitted before pause/stop can never move the robot upon resume.
        with self._lock:
            self._generation += 1
            generation = self._generation
            self._sub_generation = generation
            self._sink = self._new_sink()
            self._paused = False
            self._auto_resume_armed = False
            self._pause_reason = ""
            self._last_blocked_cmd_mono = None
            self._last_error = ""
            self._inbox.activate(generation, True)
            topic = self._input_topic

        cfg_sub = getattr(self._client, "configure_velocity_input", None)
        if callable(cfg_sub):
            cfg_sub(topic, generation)
        print(f"[loco_servo] resumed streaming from {topic}", flush=True)
        return {"state": "running", "input": topic}

    def _stop(self) -> dict:
        with self._lock:
            was_running = self._running
            was_moving = self._hardware_moving
            self._running = False
            self._paused = False
            self._auto_resume_armed = False
            self._pause_reason = ""
            self._resume_not_before_wall_ms = 0
            self._last_cmd_mono = None
            self._last_blocked_cmd_mono = None
            self._generation += 1
            self._inbox.activate(self._generation, False)
            self._worker_stop.set()
            worker = self._worker_thread
            self._worker_thread = None

        # Brake before tearing down so wheels never coast, unless base_drive
        # currently owns the shared chassis (avoid cancelling an in-flight
        # base_drive move when stopping a paused loco_servo card).
        if (was_running or was_moving) and not self._router.explicit_owner_active():
            self._hold("stop")
        else:
            with self._lock:
                self._hardware_moving = False
                self._last_applied_values = ZERO

        clear_sub = getattr(self._client, "clear_velocity_input", None)
        if callable(clear_sub):
            try:
                clear_sub()
            except Exception:
                pass

        if worker is not None and worker is not threading.current_thread():
            worker.join(timeout=1.0)

        with self._lock:
            self._sink = None
            self._input_topic = ""
        # Return a clean lifecycle dict (diagnostics remain available via info).
        return {"state": "idle"}

    # ── arbitration with base_drive ──────────────────────────────────────────

    def on_explicit_owner_released(self, owner: str) -> None:
        """Advance the auto-resume timestamp floor when an explicit base card finishes."""
        if owner == CARD:
            return
        with self._lock:
            if self._running and self._paused and self._auto_resume_armed:
                self._resume_not_before_wall_ms = max(
                    self._resume_not_before_wall_ms, self._wall_clock()
                )

    def pause_for_explicit_command(self, reason: str = "", *, brake: bool = True) -> bool:
        """Called when explicit base_drive motion takes ownership of the chassis.

        ``brake=True`` (the default, used by ``base_drive`` *before* queuing its
        own move) sends a physical stop first. ``brake=False`` is used by
        ``_apply`` when ``base_drive`` is already active so the servo yields
        without cancelling the in-flight ``base_drive`` command on the shared
        subprocess queue.
        """
        with self._lock:
            if not self._running:
                return False
            if self._paused:
                if self._auto_resume_armed:
                    self._resume_not_before_wall_ms = max(
                        self._resume_not_before_wall_ms, self._wall_clock()
                    )
                return False
            self._paused = True
            self._auto_resume_armed = True
            self._pause_reason = f"preempted:{reason}" if reason else "preempted"
            self._resume_not_before_wall_ms = self._wall_clock()
            # Seed the quiet-window timer from the last seen stream frame:
            # - Idle navi (no recent frame) resumes with zero wait after release.
            # - Actively streaming navi stays suppressed until >= AUTO_RESUME_QUIET_S
            #   of continuous silence proves the interrupted run ended.
            self._last_blocked_cmd_mono = self._last_cmd_mono
            self._generation += 1
            self._inbox.activate(self._sub_generation, False)
            was_moving = self._hardware_moving
            dry_run = self._dry_run
            need_hold = bool(brake and was_moving and not dry_run)
            if not need_hold:
                self._hardware_moving = False
                self._last_applied_values = ZERO
            if self._sink is not None:
                self._sink.rebase(ZERO)
        if need_hold:
            self._hold(f"preempted:{reason}" if reason else "preempted")
        print(
            "[loco_servo] paused by explicit base command"
            + (f": {reason}" if reason else ""),
            flush=True,
        )
        return True

    # ── worker & command processing ──────────────────────────────────────────

    def _worker_loop(self) -> None:
        while not self._worker_stop.wait(_WORKER_PERIOD_S):
            try:
                self.poll_once()
            except Exception as exc:
                with self._lock:
                    self._last_error = str(exc).encode("unicode_escape").decode("ascii")[:300]
                    self._paused = True
                    self._auto_resume_armed = False
                    self._pause_reason = "worker_error"
                    self._last_blocked_cmd_mono = None
                    self._generation += 1
                    self._inbox.activate(self._sub_generation, False)
                self._hold("worker_error")

    def _is_fresh_resume_command(self, command: dict, now_wall_ms: float) -> bool:
        """True only for a structurally valid, fresh motus.control/1 command after release."""
        if not isinstance(command, dict) or command.get("schema") != "motus.control/1":
            return False
        stamp = command.get("stamp_ms")
        obs = command.get("obs_stamp_ms")
        ttl = command.get("ttl_ms")
        for val in (stamp, obs, ttl):
            if isinstance(val, bool) or not isinstance(val, (int, float)) or not math.isfinite(val):
                return False
        if not 0 < ttl <= MAX_TTL_MS:
            return False
        if stamp <= self._resume_not_before_wall_ms:
            return False
        age = now_wall_ms - stamp
        obs_age = now_wall_ms - obs
        if age < -FUTURE_TOLERANCE_MS or obs_age < -FUTURE_TOLERANCE_MS:
            return False
        if age >= ttl or obs_age >= self._descriptor.max_obs_age_ms:
            return False
        return True

    def poll_once(self) -> None:
        """Drain bridged Domain 42 frames, submit one latest command, and tick watchdog.

        Exposed as a public step method so offline tests can drive the exact
        receive -> inbox -> ControlSink -> watchdog loop deterministically.
        """
        incoming: list[tuple[int | None, str]] = []
        pop_vel = getattr(self._client, "pop_velocity_commands", None)
        if callable(pop_vel):
            for item in pop_vel():
                if isinstance(item, tuple) and len(item) >= 2:
                    incoming.append((item[0], item[1]))
                elif isinstance(item, str):
                    incoming.append((None, item))

        resume_trigger: list[tuple[int | None, str]] | None = None
        resume_floor_ms = 0
        need_transport_start = False

        with self._lock:
            if not self._running:
                return
            if self._paused:
                if not self._auto_resume_armed or not incoming:
                    return
                now_mono = self._clock() / 1000.0
                now_wall_ms = self._wall_clock()
                explicit_active = self._router.explicit_owner_active()
                if explicit_active:
                    self._resume_not_before_wall_ms = max(
                        self._resume_not_before_wall_ms, now_wall_ms
                    )
                for idx, (gen, raw) in enumerate(incoming):
                    if gen is not None and gen != self._sub_generation:
                        continue
                    try:
                        parsed_msg = json.loads(raw)
                    except (ValueError, TypeError):
                        continue
                    if not isinstance(parsed_msg, dict) or parsed_msg.get("schema") != "motus.control/1":
                        continue
                    if explicit_active:
                        self._last_blocked_cmd_mono = now_mono
                        continue
                    if not self._is_fresh_resume_command(parsed_msg, now_wall_ms):
                        # Stale/pre-pause frames cannot resume; refresh blocked
                        # timestamp if a recent pre-release frame just arrived.
                        stamp = parsed_msg.get("stamp_ms")
                        if (
                            not isinstance(stamp, bool)
                            and isinstance(stamp, (int, float))
                            and math.isfinite(stamp)
                            and now_wall_ms - stamp <= WATCHDOG_MS
                        ):
                            self._last_blocked_cmd_mono = now_mono
                        continue
                    if (
                        self._last_blocked_cmd_mono is not None
                        and now_mono - self._last_blocked_cmd_mono < AUTO_RESUME_QUIET_S
                    ):
                        # Unfinished interrupted stream is still talking: keep blocking!
                        self._last_blocked_cmd_mono = now_mono
                        continue
                    resume_trigger = incoming[idx:]
                    resume_floor_ms = self._resume_not_before_wall_ms
                    need_transport_start = not self._dry_run
                    break
                if resume_trigger is None:
                    return
            else:
                for gen, raw in incoming:
                    self._inbox.put(raw, generation=gen)

        # Start subprocess transport outside self._lock before completing auto-resume.
        if resume_trigger is not None:
            if need_transport_start and not self._transport.start():
                return
            with self._lock:
                if (
                    not self._running
                    or not self._paused
                    or not self._auto_resume_armed
                    or self._resume_not_before_wall_ms != resume_floor_ms
                    or self._router.explicit_owner_active()
                ):
                    return
                prev_reason = self._pause_reason
                self._generation += 1
                self._sink = self._new_sink(min_stamp_ms=self._resume_not_before_wall_ms + 1)
                self._paused = False
                self._auto_resume_armed = False
                self._pause_reason = ""
                self._last_blocked_cmd_mono = None
                self._last_error = ""
                self._inbox.activate(self._sub_generation, True)
                for gen, raw in resume_trigger:
                    self._inbox.put(raw, generation=gen)
            print(
                f"[loco_servo] auto-resumed on fresh command after {prev_reason or 'pause'}",
                flush=True,
            )

        actions: list[tuple] = []
        with self._lock:
            if not self._running or self._paused or self._sink is None:
                return
            sink = self._sink
            self._pending_io = actions
            try:
                raw_json = self._inbox.take()
                if raw_json is not None:
                    self._submit_raw(raw_json, sink)

                if self._running and not self._paused and self._sink is sink:
                    outcome = sink.tick()
                    if outcome is not None and not outcome.applied:
                        sink.rebase(ZERO)
                        self._last_command = {
                            "verdict": outcome.verdict.value,
                            "reason": outcome.reason,
                            "at": time.time(),
                        }
            finally:
                self._pending_io = None

        # Dispatch subprocess publish/stop calls strictly outside self._lock so
        # pause/stop/info (including on_interrupt_motion) can never stall behind
        # a CycloneDDS publisher respawn.
        for item in actions:
            kind = item[0]
            if kind == "move":
                _, vx, wz, lease_s, applied, generation = item
                with self._lock:
                    still_active = (
                        self._running
                        and not self._paused
                        and self._generation == generation
                    )
                if not still_active or self._router.explicit_owner_active():
                    continue
                ok = self._transport.stream_velocity(vx, wz, lease_s)
                post_stop = False
                with self._lock:
                    if ok:
                        if (
                            self._running
                            and not self._paused
                            and self._generation == generation
                        ):
                            self._hardware_moving = True
                        else:
                            # Paused/stopped concurrently while stream_velocity
                            # was in flight; ensure the chassis does not coast.
                            self._hardware_moving = False
                            post_stop = True
                        if applied == 1 or applied % 50 == 0:
                            print(
                                f"[loco_servo] Twist(vx={vx:+.3f}, wz={wz:+.3f}) [#{applied}]",
                                flush=True,
                            )
                    else:
                        self._publish_errors += 1
                        errs = self._publish_errors
                        if errs == 1 or errs % 100 == 0:
                            print(
                                f"[loco_servo] 底盘发布失败（第 {errs} 次）："
                                f"vx={vx:+.3f}, wz={wz:+.3f}",
                                flush=True,
                            )
                if post_stop and not self._router.explicit_owner_active():
                    self._transport.stop()
            elif kind == "stop":
                _, reason, force_physical = item
                self._execute_physical_stop(reason, force_physical=force_physical)

    def _submit_raw(self, raw_json: str, sink: ControlSink) -> None:
        try:
            command = json.loads(raw_json)
        except (ValueError, TypeError):
            self._last_command = {
                "verdict": "rejected",
                "reason": "malformed json",
                "at": time.time(),
            }
            return
        if isinstance(command, dict) and command.get("schema") == "motus.control/1":
            self._last_cmd_mono = self._clock() / 1000.0
        outcome = sink.submit(command)
        if outcome is not None and outcome.applied:
            if outcome.values is not None and not any(outcome.values):
                sink.rebase(ZERO)
            elif self._last_applied_values != outcome.values:
                # Keep the slew baseline synchronized with the actual output
                # (for example when rotate_only zeroes vx, preempted, or readiness refused).
                sink.rebase(self._last_applied_values)
        if outcome is not None:
            self._last_command = {
                "verdict": outcome.verdict.value,
                "reason": outcome.reason,
                "at": time.time(),
            }

    # ── Q5 readiness gate & motor boundary ───────────────────────────────────

    def _readiness_problem(self) -> str:
        if not self._require_fsm_ready:
            return ""
        lifecycle = getattr(self._client, "get_lifecycle_state", None)
        state = lifecycle(max_age_s=LIFECYCLE_MAX_AGE_S) if callable(lifecycle) else "unknown"
        if state != "active":
            return f"Q5 motion_manager lifecycle={state}（需要新鲜的 active，≤{LIFECYCLE_MAX_AGE_S:g}s）"
        ready, fsm = q5_is_control_ready(self._client)
        if not ready:
            return (
                f"Q5 /xbot_state 未就绪（state={fsm.get('state_label')}, "
                f"fresh={fsm.get('fresh')}，需要新鲜的 READY/ACTIVE）"
            )
        snap = getattr(self._client, "snapshot", None)
        joint_fresh = bool((snap() if callable(snap) else {}).get("fresh", False))
        if not joint_fresh:
            return "Q5 /joint_states 反馈不新鲜，拒绝执行底盘速度指令"
        return ""

    def _apply(self, values, _gripper=None) -> None:
        vx, wz = float(values[0]), float(values[5])

        with self._lock:
            if self._paused or not self._running:
                self._last_applied_values = ZERO
                return
            rotate_only = self._rotate_only
            dry_run = self._dry_run

            if self._router.explicit_owner_active():
                # An explicit base card already owns the chassis and has queued
                # its move; yield without issuing a stop that would cancel it.
                owner = self._router.active_owner() or "explicit_base"
                self._last_applied_values = ZERO
                self.pause_for_explicit_command(f"{owner}_active", brake=False)
                return

            if rotate_only and vx != 0.0:
                if self._suppressed_translations == 0:
                    print(
                        f"[loco_servo] rotate_only: 抑制平移 vx={vx:+.3f}，仅执行 wz={wz:+.3f}",
                        flush=True,
                    )
                self._suppressed_translations += 1
                vx = 0.0

            actual_values = (vx, 0.0, 0.0, 0.0, 0.0, wz)

            # Dry run validates and counts commands without requiring physical
            # robot readiness (matches configSchema: 才允许物理输出).
            if dry_run:
                self._readiness_problem_msg = ""
                self._applied += 1
                self._last_applied_values = actual_values
                applied = self._applied
                if applied == 1 or applied % 50 == 0:
                    print(
                        f"[loco_servo] DRY RUN Twist(vx={vx:+.3f}, wz={wz:+.3f}) "
                        f"[#{applied}]",
                        flush=True,
                    )
                return

            problem = self._readiness_problem()
            if problem:
                self._refused += 1
                self._readiness_problem_msg = problem
                self._last_applied_values = ZERO
                count = self._refused
                was_moving = self._hardware_moving
                if count == 1 or count % 100 == 0:
                    print(f"[loco_servo] 拒绝执行（第 {count} 条）：{problem}", flush=True)
                if was_moving:
                    self._hold("readiness_lost")
                return

            self._readiness_problem_msg = ""
            self._applied += 1
            self._last_applied_values = actual_values
            applied = self._applied

            if vx == 0.0 and wz == 0.0:
                self._hold("zero_command")
                return

            lease_s = self._effective_command_lease_s()
            generation = self._generation
            if self._pending_io is not None:
                self._pending_io.append(("move", vx, wz, lease_s, applied, generation))
                return

        ok = self._transport.stream_velocity(vx, wz, lease_s)
        with self._lock:
            if ok:
                self._hardware_moving = True
                if applied == 1 or applied % 50 == 0:
                    print(
                        f"[loco_servo] Twist(vx={vx:+.3f}, wz={wz:+.3f}) [#{applied}]",
                        flush=True,
                    )
            else:
                self._publish_errors += 1
                errs = self._publish_errors
                if errs == 1 or errs % 100 == 0:
                    print(
                        f"[loco_servo] 底盘发布失败（第 {errs} 次）："
                        f"vx={vx:+.3f}, wz={wz:+.3f}",
                        flush=True,
                    )

    def _hold(self, reason: str = "", *, force_physical: bool = False) -> bool:
        with self._lock:
            self._holds += 1
            self._last_applied_values = ZERO
            if self._pending_io is not None:
                self._pending_io.append(("stop", reason, force_physical))
                return True
        return self._execute_physical_stop(reason, force_physical=force_physical)

    def _execute_physical_stop(self, reason: str = "", *, force_physical: bool = False) -> bool:
        with self._lock:
            dry_run = self._dry_run and not force_physical

        # Never queue a physical stop onto the shared subprocess while an
        # explicit base card owns the chassis (e.g. pause/config/stop while preempted).
        if dry_run or self._router.explicit_owner_active():
            with self._lock:
                self._hardware_moving = False
            return True

        ok = self._transport.stop()
        with self._lock:
            if ok:
                self._hardware_moving = False
            else:
                self._stop_failures += 1
                fails = self._stop_failures
                if fails == 1 or fails % 50 == 0:
                    print(
                        f"[loco_servo] 零速停车未被确认（第 {fails} 次, reason={reason}）",
                        flush=True,
                    )
        return ok

    # ── info / telemetry ─────────────────────────────────────────────────────

    def _state_name(self) -> str:
        if self._running and not self._paused:
            return "running"
        if self._running:
            return "paused"
        return "idle"

    def _interface(self) -> dict:
        out = copy.deepcopy(self._descriptor_raw)
        if self._dry_run:
            out["dry_run"] = True
        if self._rotate_only:
            out["rotate_only"] = True
        return out

    def _info(self) -> dict:
        with self._lock:
            return {
                "state": self._state_name(),
                "input": self._input_topic,
                "auto_resume_armed": self._auto_resume_armed,
                "pause_reason": self._pause_reason,
                "dry_run": self._dry_run,
                "rotate_only": self._rotate_only,
                "speed_preset": self._speed_preset,
                "vx_limit": self._effective_vx_limit(),
                "wz_limit": self._max_wz,
                "require_fsm_ready": self._require_fsm_ready,
                "command_lease_s": self._effective_command_lease_s(),
                "suppressed_translations": self._suppressed_translations,
                "applied": self._applied,
                "holds": self._holds,
                "refused": self._refused,
                "publish_errors": self._publish_errors,
                "stop_failures": self._stop_failures,
                "readiness_problem": self._readiness_problem_msg,
                "last_error": self._last_error,
                "last": copy.deepcopy(self._last_command),
                "inbox": self._inbox.info(),
                "sink": self._sink.stats() if self._sink is not None else {},
                "transport": self._transport.get_status(),
                "control_interface": self._interface(),
            }


LocoServoPlugin = Plugin


def make_plugin(plugin_config, namespace, executor, client, router: BaseCommandRouter | None = None):
    return Plugin(plugin_config, namespace, executor, client, router=router)
