#!/usr/bin/env python3
"""Continuous chassis control for Noetix Bumi — the `motus.control/1` twist sink.

`loco` in device.py is the call-shaped path: one `tools/call` per motion, chosen
by a person or an LLM. Right for "walk forward for two seconds", wrong for a
navigation policy, which emits a velocity ten times a second and is not waiting
for an answer to each one. Same split as R1's `loco` / `loco_servo` and G1's
`arm` / `servo`; the reasoning is in `unitree/r1/loco_servo.py`.

This card is the stream-shaped path, and the action space is the same six
numbers in the same body frame: `[vx, vy, vz, wx, wy, wz]`. Bumi actuates three.

── twist is a velocity space, and the sink was built for position spaces ─────

`ControlSink`'s chain is unchanged but two limit fields change meaning:

* `limits.lower/upper` bound the **velocity** — still exactly right.
* `max_delta_per_step` is the difference between consecutive commands, so here
  it is an **acceleration** cap. Also right, and the field that keeps a policy
  from kicking the chassis.
* `max_velocity` would be delta over dt, i.e. **jerk**, which has no useful
  meaning. Deliberately not declared — `parse_descriptor` takes it as optional.

── two things Bumi does differently from R1, both structural ─────────────────

**1. The chassis command is normalised, not metric.** `publish_cmd(x, y, z, …)`
takes three numbers that the vendor's own example feeds straight from a
joystick's axes, and the existing `loco` card declares them `[-1, 1]`. The
protocol requires m/s and rad/s, so this file owns the conversion — and the
conversion factor is a **measurement nobody has taken**. See `Calibration`.

**2. A command does not persist.** R1's `Move(…, True)` sets a velocity that
stands until `StopMove`. `publish_cmd` is a single DDS message: the vendor
example and `LocoPlugin._do_move` both keep a thread republishing at 50 Hz. So
this card carries a repeat thread, and "hold" means *keep publishing zero*
rather than stop publishing. That is the one way a chassis differs from every
arm card in this repo — an arm holds by being left alone, a chassis keeps going.

── one body, several cards ───────────────────────────────────────────────────

`loco`, `stand_up_lie_prone`, `semantic_action` and `action_recording` all move
the same robot, and the last three also change `workmode` out from under a
running stream. A matching `x-resource` does **not** keep them apart — ACP
arbitrates its own scheduling, not several routes to one set of motors. So every
one of them pauses this card before it acts, and this card refuses to start
while `loco` has a motion in flight. An explicit instruction from a person
outranks a running policy, never the other way round.
"""

from __future__ import annotations

import copy
import json
import math
import secrets
import threading
import time

from common.control import ControlSink, parse_descriptor
from common.control.sink import Outcome, Verdict

AXIS_NAMES = ["vx", "vy", "vz", "wx", "wy", "wz"]
DOF = 6

# ── the calibration, and why it is a config block rather than five constants ─
#
# Everything below describes **this chassis' velocity space**. All seven values
# were measured on the Bumi hardware on 2026-10-09.
#
# `full_scale_*` answer "what does x = 1.0 mean in m/s". The conversion divides
# a metric request by this value, so setting it too low makes the normalised
# command too large and the robot over-runs the requested speed. Repeated trials
# are used rather than a single gait cycle because the stopping foot changes the
# measured displacement.
#
# `min_magnitude*` are the deadband — below these a legged robot does nothing at
# all, because from a standstill it has to assemble a whole gait cycle and there
# is no "creep slowly" regime the way a wheeled base has. **This number's
# failure modes are not one-sided**, which is why it is declared as an estimate
# rather than left at zero: too high and every small correction overshoots, too
# low and the policy's commands are accepted, counted, and produce no motion.
# Zero is not the safe choice here, it is the claim that this robot can creep.
#
# On R1 the same deadband collapsed by 20x once the robot was already walking
# (1.0 rad/s standing, 0.05 rad/s mid-stride), which is why there are two. On
# this Bumi the measured normalised thresholds are 0.40 standing and 0.30 while
# walking; multiplying by 0.83 rad/s gives the two metric values below.
#
# README.md § "标定 loco_servo" has the procedure. It is about twenty minutes.
DEFAULTS = {
    "full_scale_vx_mps": 0.55,
    "full_scale_vy_mps": 0.20,
    "full_scale_wz_rads": 0.83,
    "min_vx_mps": 0.25,
    "min_vy_mps": 0.12,
    "min_wz_rads": 0.33,
    "min_wz_moving_rads": 0.25,
}

# `measured` | `estimate`. Rides along in `control_interface` so the policy
# upstream can say so in its own `degraded` list — it has no other way to find
# out that the velocity space it is commanding into is a guess.
CALIBRATION_SOURCES = ("estimate", "measured")

# Acceleration caps, per step at `expected_hz`, in m/s and rad/s. Conservative
# and chosen here rather than derived from the hardware maximum: the SDK will
# accept a jump from rest to full speed, and "the chassis can survive it" is not
# the same statement as "a policy may ask for it".
VX_ACCEL = 0.15
VY_ACCEL = 0.15
WZ_ACCEL = 0.30

# Pinned axes still need a positive `max_delta_per_step` — `parse_descriptor`
# rejects zero, and their real bound is the `lower == upper == 0` above anyway.
PINNED_ACCEL = 1e-6

# ── the space this robot occupies ────────────────────────────────────────────
#
# Declared for the same reason the deadband is: it is a fact about the robot,
# and a policy that hard-codes it is a policy that is wrong on the next chassis.
# navi's avoidance corridor is metric, so it needs this to turn a range of image
# columns into "is there room for my shoulders".
#
# Measured on the Bumi hardware with both arms resting naturally: the maximum
# outside width is 0.42 m, so navi's symmetric half-width is 0.21 m.
FOOTPRINT_HALF_WIDTH = 0.21
FOOTPRINT_FRONT = 0.12
FOOTPRINT_REAR = 0.12
FOOTPRINT_HEIGHT = 0.95

DEFAULT_EXPECTED_HZ = 10.0
MAX_HZ = 20.0
# Generous next to an arm's 200 ms because a chassis at 0.4 m/s travels 12 cm in
# this window, and because the upstream is a perception pipeline whose frame
# cadence is lumpier than a policy's.
WATCHDOG_MS = 300
MAX_OBS_AGE_MS = 500
# Producers must share Unix time. No measured positive skew budget exists
# for this chassis; accepting a future stamp would extend its motion lease.
FUTURE_TOLERANCE_MS = 0
CONFIRMATION_TTL_MS = 30_000

# Scheduling target from the vendor example, not a guaranteed publish rate.
# Every live refresh with posture protection needs a new workmode sample.
REPEAT_HZ = 50.0

# workmode 2 — walking. Anything else and the robot is disabled, getting ready,
# mid-preset-action, or in protection.
WALKING_MODE = 2
PROTECTION_MODE = 26

# The largest normalised value the SDK takes on any axis.
FULL_SCALE = 1.0


class CalibrationError(ValueError):
    """A velocity calibration that would silently misdrive the chassis."""


class Calibration:
    """m/s and rad/s in, normalised `publish_cmd` arguments out.

    Kept as a small object rather than three floats so that the descriptor, the
    conversion and the "is this measured" declaration cannot drift apart — the
    limits a policy is told about have to be the same numbers the commands are
    divided by, or the policy is clamped against a ceiling that does not exist.
    """

    def __init__(self, config: dict = None):
        config = config or {}
        values = {}
        for key, default in DEFAULTS.items():
            raw = config.get(key, default)
            try:
                if isinstance(raw, bool):
                    raise TypeError
                value = float(raw)
            except (TypeError, ValueError, OverflowError):
                raise CalibrationError(f"loco_servo.{key} must be a number, got {raw!r}")
            if not math.isfinite(value):
                raise CalibrationError(
                    f"loco_servo.{key} must be finite, got {value!r}")
            if not value > 0:
                # Zero is rejected rather than read as "no limit". A full scale
                # of zero would divide by zero; a deadband of zero would claim
                # this legged robot can creep, which is the claim that makes a
                # policy's small corrections vanish without a trace.
                raise CalibrationError(
                    f"loco_servo.{key} must be positive, got {value!r} — "
                    "zero is not 'no threshold' here, see DEFAULTS")
            values[key] = value
        self._values = values

        source = str(config.get("calibration_source", "estimate"))
        if source not in CALIBRATION_SOURCES:
            raise CalibrationError(
                f"loco_servo.calibration_source must be one of "
                f"{', '.join(CALIBRATION_SOURCES)}, got {source!r} — whether "
                "these numbers were measured is most of what says whether the "
                "robot will do what the policy asked")
        self.source = source

        for axis, floor, ceiling in (
            ("vx", "min_vx_mps", "full_scale_vx_mps"),
            ("vy", "min_vy_mps", "full_scale_vy_mps"),
            ("wz", "min_wz_rads", "full_scale_wz_rads"),
            ("wz while walking", "min_wz_moving_rads", "full_scale_wz_rads"),
        ):
            if values[floor] >= values[ceiling]:
                # A floor at or above the ceiling leaves exactly one commandable
                # speed, which is a switch and not a controller. It also makes
                # `_lift` in the policy produce a value the sink then rejects on
                # the hard limit, which reads as "every command refused".
                raise CalibrationError(
                    f"loco_servo: {floor}={values[floor]:g} is not below "
                    f"{ceiling}={values[ceiling]:g} — the {axis} axis would have "
                    "a single commandable speed")

    def __getitem__(self, key: str) -> float:
        return self._values[key]

    @property
    def measured(self) -> bool:
        return self.source == "measured"

    def to_normalised(self, vx: float, vy: float, wz: float) -> tuple:
        """Three metric axes as the `[-1, 1]` arguments `publish_cmd` takes.

        Clamped, because the descriptor's `upper` is the full scale and the sink
        has already enforced it — a value past `1.0` here would mean the two
        disagree, and sending it on would let the SDK decide what a chassis does
        with an out-of-range stick.
        """
        return (_clamp(vx / self._values["full_scale_vx_mps"], FULL_SCALE),
                _clamp(vy / self._values["full_scale_vy_mps"], FULL_SCALE),
                _clamp(wz / self._values["full_scale_wz_rads"], FULL_SCALE))

    def as_dict(self) -> dict:
        out = dict(self._values)
        out["calibration_source"] = self.source
        return out


def _clamp(value: float, limit: float) -> float:
    return max(-limit, min(limit, value))


def _step_limit(accel: float, floor: float) -> float:
    """The acceleration cap, widened to at least the axis' deadband.

    **An acceleration cap finer than the deadband is not a cap — it is dead
    time.** The step clamp applies to the command the policy sends, so a
    0.30 rad/s cap against a 1.0 rad/s floor ramps 0.30 → 0.60 → 0.90 → 1.0 and
    the robot executes precisely none of the first three: three ticks of
    silence, then the turn starts at full speed. That asymmetry — slow to start,
    instant to stop, because the ramp *down* crosses the floor on its first
    step — is what a lurch is made of, and nothing reports it, because from the
    sink's side every command was accepted.

    Shaping acceleration below the floor is the gait controller's job, not ours.
    """
    return max(accel, floor)


def build_descriptor(calibration: Calibration,
                     expected_hz: float = DEFAULT_EXPECTED_HZ) -> dict:
    """The action space, in SI units, whatever the SDK happens to take.

    A pure function over the calibration so it can be loaded and asserted
    without rclpy, the Noetix SDK or a robot — same shape as R1's.
    """
    vx = calibration["full_scale_vx_mps"]
    vy = calibration["full_scale_vy_mps"]
    wz = calibration["full_scale_wz_rads"]
    min_vx = calibration["min_vx_mps"]
    min_vy = calibration["min_vy_mps"]
    min_wz = calibration["min_wz_rads"]
    min_wz_moving = calibration["min_wz_moving_rads"]
    return {
        "control_interface": "motus.control/1",
        "mode": "twist",
        "dof": DOF,
        "joint_names": list(AXIS_NAMES),
        "units": {"linear": "m/s", "angular": "rad/s", "time": "s"},
        "limits": {
            # The full stick, in metric. Asking for more than this is not a
            # thing the chassis can be told, so it is a hard limit rather than
            # something quietly clamped.
            "lower": [-vx, -vy, 0.0, 0.0, 0.0, -wz],
            "upper": [vx, vy, 0.0, 0.0, 0.0, wz],
            "zero_immediate": True,
            # Acceleration, not velocity — see the module docstring. Never finer
            # than the deadband on the same axis; see `_step_limit`.
            "max_delta_per_step": [_step_limit(VX_ACCEL, min_vx),
                                   _step_limit(VY_ACCEL, min_vy),
                                   PINNED_ACCEL, PINNED_ACCEL, PINNED_ACCEL,
                                   _step_limit(WZ_ACCEL, min_wz)],
            # The deadband, per axis, standing still. Consumers should either
            # command 0 or at least this much.
            "min_magnitude": [min_vx, min_vy, 0.0, 0.0, 0.0, min_wz],
            # ...and the same thing while translation is already under way,
            # which on a legged robot is a different number entirely.
            "min_magnitude_moving": [min_vx, min_vy, 0.0, 0.0, 0.0,
                                     min_wz_moving],
            # no max_velocity: it would be jerk here, and a declared limit
            # nobody can interpret is worse than an absent one.
        },
        # One twist resource for negotiation. Linear/angular SI units are
        # declared separately in units, not as two independently owned groups.
        "groups": [{"name": "base", "offset": 0, "count": DOF, "resource": "base"}],
        "frame": "base_link",
        "rate": {
            "max_hz": MAX_HZ,
            "expected_hz": expected_hz,
            "watchdog_ms": WATCHDOG_MS,
            "max_command_ttl_ms": WATCHDOG_MS,
            "max_obs_age_ms": MAX_OBS_AGE_MS,
        },
        # The chassis reports no force-torque. Declared null rather than omitted
        # so the absent protection is visible; `parse_descriptor` requires it.
        "force_torque": None,
        # What this robot will hit things with. See FOOTPRINT_HALF_WIDTH.
        "footprint": {
            "shape": "box",
            "half_width": FOOTPRINT_HALF_WIDTH,
            "half_length": max(FOOTPRINT_FRONT, FOOTPRINT_REAR),
            "front": FOOTPRINT_FRONT,
            "rear": FOOTPRINT_REAR,
            "height": FOOTPRINT_HEIGHT,
            # "vendor-spec" | "measured" | "estimate".
            "source": "measured",
            "arms": "at-rest",
        },
        # Whether the calibrated metric ceilings came from measured trials or
        # are still estimates. The policy upstream has no other way to assess
        # that provenance.
        "calibration": calibration.as_dict(),
    }


class _OutputError(RuntimeError):
    """Report an SDK failure to the streaming callback."""


class _LeaseExpired(RuntimeError):
    """A nonzero output missed the deadline while waiting to publish."""


class LocoServoPlugin:
    """One card, one input topic, one sink, one repeat thread."""

    PREFIX = "locoservo"      # no underscore — dispatch routes on partition("_")

    def __init__(self, plugin_config: dict, namespace: str, executor,
                 high_ctrl, loco_plugin=None):
        self._ns = namespace
        self._executor = executor
        self._high_ctrl = high_ctrl
        self._loco = loco_plugin
        config = plugin_config or {}

        rate = config.get("expected_hz", DEFAULT_EXPECTED_HZ)
        try:
            if isinstance(rate, bool):
                raise TypeError
            self._expected_hz = float(rate)
        except (TypeError, ValueError, OverflowError) as exc:
            raise ValueError("loco_servo.expected_hz must be a number") from exc
        if not 0 < self._expected_hz <= MAX_HZ:
            raise ValueError(f"loco_servo.expected_hz must be in (0, {MAX_HZ}]")

        # Neither settings from disk nor an old saved confirmation authorize
        # live control. Validate old switches before forcing safe boot values.
        for key in self._TOGGLES:
            if key in config and type(config[key]) is not bool:
                raise ValueError(f"loco_servo.{key} must be a boolean")
        if (any(k in config for k in ("confirm", "confirmation_id", "config"))
                or any(config.get(k) is False for k in self._PROTECTIONS)):
            print("[loco_servo] 忽略持久化实控授权，启动使用 dry_run=true、require_standing=true")
        self._restore_protections()
        # Turn in place only: vx and vy are zeroed before they reach the SDK.
        #
        # A deliberate restriction of the robot, not a rejection of the policy —
        # which is why it clamps rather than refusing. Pinning vx/vy in the
        # descriptor instead would make `ControlSink` reject the *whole* command
        # whenever the policy asked to move forward, taking the yaw with it, so
        # the robot would not even turn. The point of this switch is that it
        # still turns.
        self._rotate_only = bool(config.get("rotate_only", False))
        self._suppressed = 0

        self._calibration = Calibration(config)
        self._descriptor_raw = build_descriptor(self._calibration, self._expected_hz)
        self._descriptor = parse_descriptor(self._descriptor_raw)
        # ControlSink already checks the command's schema, mode and dof.
        self._wire_fields = {"frame": self._descriptor.frame, "frame_id": self._descriptor.frame,
                             "joint_names": self._descriptor_raw["joint_names"], "format": "control/velocity"}
        self._echo_fields = {**self._wire_fields, "mode": self._descriptor.mode, "dof": self._descriptor.dof,
                             "control_interface": self._descriptor_raw["control_interface"],
                             "schema": self._descriptor_raw["control_interface"]}

        self._lock = threading.RLock()
        # One controller reader per card, even across a stop/restart while
        # the SDK is blocked. Neither the watchdog nor ROS waits for it.
        self._mode_ready = threading.Condition(self._lock)
        self._mode_thread = None
        self._mode_request = None
        self._mode_busy_since = None
        self._reset_refresh_stats()
        self._motion_generation = 0
        self._sink = None
        self._staged_values = None
        self._expires_at_ms = None
        self._sub_node = None
        self._input_topic = ""
        self._running = False
        self._stopping = False
        self._validation_ms = None
        self._last_clock_rejection = None
        self._clock_rejections = 0
        self._output_fault = ""
        self._paused = False
        # A call-shaped loco.move owns the velocity publisher only after its
        # own 50 Hz loop is running. Before that, paused servo keeps refreshing
        # zero so Bumi's non-persistent command cannot revive prior motion.
        self._explicit_velocity_owner = False
        self._last_command = None
        # Surfaced through ``info`` on every safety transition.  A watchdog
        # hold is not a terminal state: the next fresh command resumes motion,
        # and that restart must be visible to both an operator and upstream.
        self._activity = {"state": "idle", "event": "created", "reason": "",
                          "at": time.time()}
        self._applied = 0
        self._holds = 0
        self._refused = 0
        self._sdk_errors = 0
        self._posture_problem_text = ""

        # The standing target the repeat thread keeps sending, already
        # normalised. Zero is a real command here, not an absence — see
        # `_hold`.
        self._target = (0.0, 0.0, 0.0)
        self._repeat_thread = None
        self._repeat_stop = threading.Event()
        self._published = 0
        self._last_dry_run_target = None
        self._dry_run_log_count = 0
        self._lifecycle_token = 0

        if loco_plugin is not None and hasattr(loco_plugin, "attach_servo"):
            # Lets every call-shaped card pause this one before it acts.
            loco_plugin.attach_servo(self)

    def distance_full_scale(self) -> dict:
        """Normalised command -> m/s for the pure-IMU distance cross-check.

        Same measured calibration this card converts with. The distance worker
        uses it as an independent travel estimate; it never routes motion
        through this card.
        """
        vx = self._calibration["full_scale_vx_mps"]
        vy = self._calibration["full_scale_vy_mps"]
        return {'forward': vx, 'backward': vx, 'left': vy, 'right': vy}

    # ── tool ─────────────────────────────────────────────────────────────────

    def get_tool(self) -> dict:
        return {
            "name": "loco_servo",
            "type": "actuator",
            "multiInstance": False,
            "description": (
                "Bumi 底盘的连续速度控制：订阅一路 motus.control/1 twist 指令流"
                f"（6 维，≤{self._expected_hz:g} Hz）驱动底盘。"
                "普通走动用 loco 的 move，这张卡片是给导航/执行模型用的。"
                "此卡片仅在 lower_body 模式下可用。"
            ),
            "inputSchema": {
                "type": "object",
                "properties": {
                    "action": {"type": "string",
                               "enum": ["start", "stop", "pause", "resume", "info", "config",
                                        "request_confirmation"]},
                    "input_topic": {"type": "string",
                                    "description": "control/velocity 指令流话题"},
                    "input_topics": {"type": "array", "items": {"type": "string"},
                                     "minItems": 1, "maxItems": 1},
                    "config": {
                        "type": "object", "additionalProperties": False,
                        "properties": {key: {"type": "boolean"} for key in self._TOGGLES},
                        "description": "操作员本次 config 调用的设置，不写入卡片保存项。",
                    },
                    "confirm": {"type": "boolean",
                                "description": "仅本次 config 请求可确认关闭空跑或姿态保护。"},
                    "confirmation_id": {"type": "string",
                                        "description": "操作员在本次订阅中为相同 config 取得的一次性标识。"},
                },
                "required": ["action"],
                # Core expands these into model-callable functions. Only the
                # operator can resume motion or change safety settings.
                "x-action-params": {
                    "pause": {"params": [],
                              "description": "立即停止底盘并保持订阅；resume 可继续"},
                    "info": {"params": [], "description": "查看底盘速度卡状态"},
                },
                "x-hooks": {"on_interrupt_motion": {"action": "pause"},
                            "on_interrupt_all": {"action": "pause"}},
                "x-is-dangerous": True,
                "x-resource": ["base"],
            },
            "topic_in": [{"format": "control/velocity",
                          "desc": "motus.control/1 twist，6 维 [vx,vy,vz,wx,wy,wz]"}],
            # Core persists and automatically replays these fields. Keep
            # operator-only settings and confirmation out of this object.
            "configSchema": {
                "type": "object",
                "properties": {
                    "dry_run": {
                        "type": "boolean", "enum": [True], "default": True,
                        "description": "保存项只能开启空跑。检查并计数，不发送底盘速度。",
                    },
                    "rotate_only": {
                        "type": "boolean",
                        "default": False,
                        "description": "只转不走：vx / vy 在到达 SDK 前被清零，"
                                       "保留 vyaw。场地窄或只想验转向时用",
                    },
                    "require_standing": {
                        "type": "boolean", "enum": [True], "default": True,
                        "description": "保存项只能开启姿态保护，每次非零输出要求 workmode=2。",
                    },
                },
            },
        }

    def dispatch(self, action: str, args: dict):
        if action == "request_confirmation":
            return self._config(args, request_confirmation=True)
        if action == "config":
            with self._lock:
                result = self._config(args)
                if not result["ok"] and not self._running:
                    self._restore_protections()
                # Core replays saved config before pause too. If that fails,
                # the following pause won't reach this driver.
                if not result["ok"] and self._running and not self._paused:
                    brake = self._halt(True)
                    if brake["state"] == "error":
                        return {"ok": False, "state": "error",
                                "error": f"{result['error']}。制动失败，{brake['message']}",
                                "output_fault": self._output_fault}
                    result["state"] = brake["state"]
                return result
        if action == "start":
            with self._lock:
                self._confirmation = None
            result = self._start(args)
            if result["state"] == "error":
                with self._lock:
                    if not self._running:
                        self._restore_protections()
            return result
        if action == "stop":
            return self._stop()
        if action == "pause":
            return self._halt(True)
        if action == "resume":
            return self._halt(False)
        if action == "info":
            return self._info()
        return None

    # `configSchema` fields, and the only keys `config` is allowed to touch.
    # Named rather than "whatever arrived": `config` and `start` share an
    # argument dict on this card, so an unfiltered assignment would let a stray
    # `input_topic` or `action` become an attribute.
    _PROTECTIONS = ("dry_run", "require_standing")
    _TOGGLES = (*_PROTECTIONS, "rotate_only")

    def _restore_protections(self):
        """A stopped or failed stream cannot authorize a subsequent start."""
        self._dry_run = self._require_standing = True
        self._confirmation = None

    def _config(self, args: dict, *, request_confirmation=False) -> dict:
        """Apply the operator's switches, **including while streaming**.

        Taking effect only at the next `start` is the tempting implementation
        and the wrong one: `dry_run` is reached for when a robot is doing
        something the operator wants stopped *now*, and a toggle that flips in
        the UI, reports success and changes nothing until a restart is the exact
        failure this bundle keeps running into.

        The reverse direction is live too, and is the one to be careful about:
        clearing `dry_run` on a card that is already subscribed hands a running
        command stream to the motors with no further deliberate act. That is the
        operator's decision to make, so it is honoured — and logged, because a
        robot that starts moving with nothing in the log saying why is worse.

        Only keys actually present are applied. A form rendering an unchecked
        box for a field the caller never set would otherwise send
        `require_standing: false` and silently drop a posture check.
        """
        changed = {}
        with self._lock:
            # Every attempt consumes the previous offer, even on malformed
            # input or a failed brake. Never expose the ID in info or logs.
            offer, self._confirmation = self._confirmation, None
            if self._stopping:
                return {"ok": False, "state": "error", "error": "正在停止"}
            # Old tool caches can replay confirm=true or an entire nested
            # request. Require a new, session-bound offer for each relaxation.
            transient = "config" in args
            settings = args.get("config", args)
            if transient and (not isinstance(settings, dict)
                              or any(k not in self._TOGGLES for k in settings)
                              or any(k in args for k in self._TOGGLES)):
                return {"ok": False, "state": "error",
                        "error": "config 必须为开关对象，不可与顶层开关混用"}
            if any(key in settings and type(settings[key]) is not bool for key in self._TOGGLES):
                return {"ok": False, "state": "error", "error": "开关必须为布尔值"}
            # Tightening protection cannot clear a brake failure. No switch
            # may be relaxed, even with confirm, until stop reaches the SDK.
            if self._output_fault and any(
                    settings.get(key) is False and getattr(self, f"_{key}")
                    for key in self._TOGGLES):
                return {"ok": False, "state": "error", "error": self._output_fault}
            relax = any(settings.get(key) is False for key in self._PROTECTIONS)
            if request_confirmation or relax:
                if (not transient or not relax or not self._running or self._sub_node is None
                        or self._sink is None or self._output_fault or self._explicit_velocity_owner
                        or not (self._dry_run or self._paused) or self._chassis_conflict()):
                    return {"ok": False, "state": self._stream_state(),
                            "error": "请先启动空跑或暂停当前订阅，使用 request_confirmation 为本次 config 申请确认"}
                if request_confirmation:
                    if "confirmation_id" in args or "confirm" in args:
                        return {"ok": False, "state": self._stream_state(),
                                "error": "申请确认时只提供本次 config，核对后再单独确认"}
                    identifier = secrets.token_urlsafe(24)
                    self._confirmation = (identifier, self._clock_ms() + CONFIRMATION_TTL_MS,
                                          self._lifecycle_token, dict(settings))
                    return {"ok": True, "state": self._stream_state(), "input": self._input_topic,
                            "confirmation_id": identifier, "expires_in_ms": CONFIRMATION_TTL_MS,
                            "config": dict(settings)}
                if not self._valid_confirmation(offer, args, settings):
                    return {"ok": False, "state": self._stream_state(),
                            "error": "需要本订阅相同 config 的有效一次性 confirmation_id 和 confirm=true"}
            for key in self._TOGGLES:
                if key not in settings:
                    continue
                new = settings[key]
                attr = f"_{key}"
                old = getattr(self, attr)
                if old != new:
                    changed[key] = new
            if changed:
                # A dry-run target must never become a 50 Hz live target.
                if any(self._target) and not self._hold():
                    return {"ok": False, "state": "error", "error": self._output_fault}
                if self._sink is not None:
                    self._sink.rebase([0.] * DOF)
                    self._rearm()
                for key, value in changed.items():
                    setattr(self, f"_{key}", value)
            state = self._stream_state()
            result = {"ok": True, "state": state, "output_fault": self._output_fault,
                      **{key: getattr(self, f"_{key}") for key in self._TOGGLES}}
        if changed:
            print(f"[loco_servo] config changed while {state}: "
                  + ", ".join(f"{k}={v}" for k, v in changed.items()), flush=True)
        return result

    def _valid_confirmation(self, offer, args, settings):
        if offer is None or args.get("confirm") is not True:
            return False
        expected_id, expires_at_ms, session, requested = offer
        supplied = args.get("confirmation_id")
        return (session == self._lifecycle_token and self._clock_ms() < expires_at_ms
                and requested == settings and isinstance(supplied, str)
                and supplied.isascii() and secrets.compare_digest(supplied, expected_id))

    # ── lifecycle ────────────────────────────────────────────────────────────

    def _rearm(self):
        # ControlSink accepts the lower bound inclusively. Start at the next
        # Unix millisecond so even same-ms queued frames remain ineligible.
        self._motion_generation += 1
        self._mode_request = None
        self._sink.rearm(min_stamp_ms=int(time.time() * 1000) + 1)

    def start(self):
        """Bundle lifecycle. Deliberately inert.

        A card that moves a chassis must not start moving because a container
        restarted. It subscribes when someone starts the project, and that is a
        person's action.
        """

    def stop(self):
        self._stop()

    # ── actions ──────────────────────────────────────────────────────────────

    def _start(self, args: dict):
        topics = args.get("input_topics", [])
        if not isinstance(topics, list) or len(topics) > 1:
            return {"state": "error", "message": "只能接一路 control/velocity 输入"}
        if "input_topic" in args:
            topics = [args["input_topic"], *topics]
        if not topics or not all(isinstance(t, str) and t.strip() for t in topics):
            return {"state": "error",
                    "message": "缺少 input_topic —— 请在画布上把一路 control/velocity "
                               "源连到这张卡片"}
        topic = topics[0].strip()
        if any(t.strip() != topic for t in topics):
            return {"state": "error", "message": "input_topic 和 input_topics 不一致"}
        # The gate about the *robot* comes before the one about this process. An
        # operator whose robot is mid-dance, told "没有 ROS 上下文", goes looking
        # in the wrong place entirely.
        conflict = self._chassis_conflict()
        if conflict:
            return {"state": "error", "message": conflict}

        if self._executor is None:
            return {"state": "error", "message": "没有 ROS 上下文，无法订阅"}

        sink = ControlSink(self._descriptor, self._stage_values, clock=self._clock_ms,
                           on_watchdog=self._hold, on_abort=self._hold,
                           hold_on_command_expiry=True, require_live_lease=True,
                           require_observation=True, reject_raw_bounds=True,
                           wall_clock=self._validation_time,
                           future_tolerance_ms=FUTURE_TOLERANCE_MS)
        sink.rebase([0.] * DOF)
        # Register before starting, so a concurrent stop can find and cancel it.
        with self._lock:
            if self._running or self._stopping:
                return {"state": "error",
                        "message": f"已经在运行（{self._input_topic}）"}
            if self._output_fault:
                return {"state": "error", "message": self._output_fault}
            # Ownership may have changed since the early check before ROS setup.
            conflict = self._chassis_conflict()
            if conflict:
                return {"state": "error", "message": conflict}
            self._sink = sink
            self._input_topic = topic
            self._running = True
            self._paused = False
            self._explicit_velocity_owner = False
            self._applied = 0
            self._holds = 0
            self._published = 0
            self._expires_at_ms = None
            self._reset_refresh_stats()
            self._target = (0.0, 0.0, 0.0)
            self._lifecycle_token += 1
            token = self._lifecycle_token

        try:
            node = self._open(topic)
        except Exception as exc:                              # noqa: BLE001
            with self._lock:
                if self._lifecycle_token == token:
                    self._running = False
                    self._sink = None
            return {"state": "error", "message": f"启动失败: {exc}"}

        startup_error = ""
        with self._lock:
            cancelled = not self._running or self._lifecycle_token != token
            if not cancelled:
                # Callbacks may only see this node once its watchdog exists.
                try:
                    self._start_repeat()
                except Exception as exc:
                    self._repeat_stop.set()
                    self._repeat_thread = None
                    self._running = False
                    self._sink = None
                    self._input_topic = ""
                    startup_error = f"重发线程启动失败: {exc}"
                else:
                    self._sub_node = node
                    self._rearm()
                    self._last_command = None
                    self._set_activity("waiting", "started",
                                       "waiting for a valid command")
        if startup_error:
            self._destroy_node(node)
            return {"state": "error", "message": startup_error}
        if cancelled:
            self._destroy_node(node)
            return {"state": "idle", "message": "启动已被 stop 取消"}

        print(f"[loco_servo] streaming from {topic} "
              f"(dry_run={self._dry_run}, "
              f"calibration={self._calibration.source})", flush=True)
        return {"state": "running", "input": topic, "topic_in": self._topic_in(topic),
                "dry_run": self._dry_run,
                "rotate_only": self._rotate_only,
                "control_interface": self._interface()}

    @staticmethod
    def _topic_in(topic):
        return [{"topic": topic, "format": "control/velocity"}]

    def _halt(self, halted: bool):
        """`pause` / `resume`. Stops the chassis but keeps the subscription.

        Unlike an arm — which holds its last joint targets, so "stop sending" is
        itself the hold — a chassis given a velocity keeps travelling. So a
        pause here has to command zero, and keep commanding it.
        """
        with self._lock:
            self._confirmation = None
            if self._output_fault and (not halted or not self._running):
                return {"state": "error", "message": self._output_fault}
            if not self._running:
                return {"state": "idle", "message": "卡片未在运行"}
            if not halted:
                conflict = self._chassis_conflict() or (
                    "loco 仍持有速度发布权" if self._explicit_velocity_owner else "")
                if conflict:
                    return {"state": "paused", "message": conflict,
                            "input": self._input_topic}
                if not self._paused:
                    return {"state": "running", "input": self._input_topic}
            self._paused = bool(halted)
            if not halted and self._sink is not None:
                self._rearm()
            # A pause may be caused by a card that changes workmode; clear its
            # displayed status before the next per-command controller read.
            self._invalidate_mode_cache()
            if halted:
                self._set_activity("paused", "paused", "operator paused the stream")
                # Brake even on a latched fault. Only a successful stop clears it.
                if not self._hold() or self._output_fault:
                    return {"state": "error", "message": self._output_fault}
            else:
                self._set_activity("waiting", "resume_armed",
                                   "waiting for a fresh valid command")
        return {"state": "paused" if halted else "running",
                "input": self._input_topic}

    def _stop(self):
        with self._lock:
            if self._stopping:
                return {"state": "error", "message": "正在停止，请等待当前操作完成"}
            if not self._running and not self._output_fault:
                self._restore_protections()
                return {"state": "idle"}
            self._paused = True
            self._stopping = True
            self._repeat_stop.set()
            # Disconnect even if braking fails. Only a successful explicit
            # stop clears the fault and lets a new stream take ownership.
            stopped = self._hold(retry_fault=True)
            self._restore_protections()
            self._running = False
            self._lifecycle_token += 1
            node = self._sub_node
            self._sink = None
            self._sub_node = None
            self._input_topic = ""

        self._stop_repeat()
        self._destroy_node(node)
        with self._lock:
            self._stopping = False
            if not stopped:
                return {"state": "error", "message": self._output_fault}
            self._output_fault = ""
            self._paused = False
        # Actuator lifecycle: a successfully torn-down stream is idle and may
        # be started again.  ``stopped`` is not a lifecycle state understood by
        # the canvas/framework and leaves the card looking non-restartable.
        return {"state": "idle"}

    def _stream_state(self):
        """Read under the same lock for config results and info."""
        if self._output_fault:
            return "error"
        if not self._running:
            return "idle"
        if self._paused:
            return "paused"
        if self._dry_run or not any(self._target) or self._expired():
            return "ready"
        return "running"

    def _info(self):
        with self._lock:
            busy = self._mode_busy_since
            state = self._stream_state()
            activity = dict(self._activity)
            message = self._output_fault or activity["reason"]
            if state == "idle":
                message = "卡片未在运行"
            elif state == "paused":
                message = "速度流已暂停"
            if state == "ready":
                if self._expired():
                    # A read-only query can observe expiry before the next tick.
                    message = "速度指令已到期，等待看门狗制动"
                    activity.update(state="holding", event="expired", reason=message)
                elif busy is not None or self._mode_request is not None:
                    message = "等待工作模式检查，尚无有效非零输出"
                elif self._dry_run:
                    message = "空跑，不向底盘输出速度"
                elif activity["state"] == "running":
                    message = "非零目标已清除，等待新指令"
                    activity.update(state="waiting", event="zero", reason=message)
            return {
                "state": state, "message": message,
                "mode_refresh": {
                    **self._refresh_stats, "target_hz": REPEAT_HZ,
                    "busy_ms": None if busy is None else round((time.monotonic() - busy) * 1000, 1),
                },
                "input": self._input_topic,
                "topic_in": self._topic_in(self._input_topic) if self._running else [],
                "output_fault": self._output_fault,
                "future_tolerance_ms": FUTURE_TOLERANCE_MS,
                "clock_rejections": self._clock_rejections,
                "last_clock_rejection": self._last_clock_rejection,
                "dry_run": self._dry_run,
                # Visible, always — an operator looking at a robot that only
                # spins needs this on the same screen as the command values.
                "rotate_only": self._rotate_only,
                "require_standing": self._require_standing,
                "suppressed_translations": self._suppressed,
                "applied": self._applied,
                "holds": self._holds,
                "refused": self._refused,
                "sdk_errors": self._sdk_errors,
                # Commands actually handed to the SDK. Unlike `applied` this
                # counts the repeat thread's work, so a card that is "applying"
                # while nothing reaches the robot is visible as the two numbers
                # disagreeing.
                "published": self._published,
                # Empty when the posture is fine. A card that is subscribed and
                # running but refusing every command looks identical from the
                # canvas to one that is working, and this is the difference.
                "posture_problem": self._posture_problem_text,
                "last": self._last_command,
                "activity": activity,
                "control_interface": self._interface(),
            }

    def _interface(self) -> dict:
        """The descriptor, plus whether this chassis is currently a no-op.

        `dry_run` and `rotate_only` ride along because the card upstream has no
        other way to find out. A policy whose commands are being swallowed looks
        exactly like one that is working — same verdicts, same counters, same
        silence — and the upstream card's `degraded` list is the only place that
        difference can reach an operator. `calibration` is in the descriptor for
        the same reason.
        """
        out = copy.deepcopy(self._descriptor_raw)
        if self._dry_run:
            out["dry_run"] = True
        if self._rotate_only:
            out["rotate_only"] = True
        return out

    # ── arbitration with the call-shaped cards ───────────────────────────────

    def _chassis_conflict(self) -> str:
        """Refuse to start while `loco` is driving the same chassis.

        Starting anyway produces two threads publishing velocities at different
        rates into one SDK, which reads on the robot as a stutter and in the
        logs as nothing at all.
        """
        if self._loco is None or not getattr(self._loco, "is_moving", None):
            return ""
        if self._loco.is_moving():
            return ("loco 卡片正在驱动底盘（move 未 stop_move）—— 两张卡片同时"
                    "写同一个底盘会互相打架。请先调用 loco 的 stop_move。")
        return ""

    def _posture_problem(self) -> str:
        """Why this chassis must not be driven right now, or "".

        **Checked per command, not at start.** Starting is a wiring event: a
        project comes up when someone opens the canvas, and the robot is very
        often lying down or disabled at that moment. Refusing to start then
        blocks the whole canvas — every other card with it — over a posture that
        says nothing about whether the wiring is right, and by the time a
        command arrives the robot may well have stood up anyway.

        This reads the controller for every nonzero streamed command. A cached
        ``walking`` result can outlive an asynchronous fall or protection
        transition; waiting even one policy tick would keep publishing motion
        after the state that authorises it has disappeared.
        """
        try:
            mode = self._high_ctrl.get_mode()
            if isinstance(mode, bool) or int(mode) != mode:
                raise ValueError("workmode 不是整数")
            mode = int(mode)
        except Exception as exc:                              # noqa: BLE001
            # Acting on a failed read is how a "safe" call becomes a fall.
            return f"读不到 workmode（{exc}）"
        else:
            if mode == PROTECTION_MODE:
                return (
                    "机器人处于保护模式（workmode=26），不执行速度指令。"
                    "请把它平放、面朝上，再用 stand_up_lie_prone 的 stand_up 起身")
            elif mode != WALKING_MODE:
                return (
                    f"机器人当前 workmode={mode}，不是 walking({WALKING_MODE})，"
                    "不执行速度指令。请先用 stand_up_lie_prone 的 stand_up 让它站起来")
        return ""

    def handoff_problem(self) -> str:
        """Only a confirmed brake permits a new explicit motion."""
        with self._lock:
            if self._output_fault:
                return self._output_fault
            if self._stopping or (self._running and not self._paused):
                return "loco_servo 尚未暂停，不能交出控制权"
            return ""

    def pause_for_explicit_command(self, reason: str = "") -> bool:
        """Called by the call-shaped cards before they move the robot themselves.

        A person or the LLM saying "move" outranks a policy that is streaming.
        Returns whether this card was actually running, so the caller can say so.
        """
        with self._lock:
            self._confirmation = None
            if not self._running or self._paused or self._output_fault:
                return False
            self._paused = True
            self._explicit_velocity_owner = False
            # The explicit card may change workmode immediately after this
            # returns. Clear the prior status before the next controller read.
            self._invalidate_mode_cache()
            if not self._hold():
                return False
        print(f"[loco_servo] paused by an explicit command"
              f"{': ' + reason if reason else ''}", flush=True)
        return True

    def set_explicit_velocity_owner(self, owned: bool) -> bool:
        """Let ``loco.move`` take/release the 50 Hz velocity publisher.

        Pausing alone is not ownership: posture and preset actions need this
        card to keep refreshing zero while they change modes.  ``loco.move``
        calls this only when its own loop is about to publish, preventing zero
        and motion commands from interleaving on the shared controller.
        """
        with self._lock:
            self._confirmation = None
            if not self._paused or (owned and self.handoff_problem()):
                return False
            self._explicit_velocity_owner = bool(owned)
        return True

    # ── wiring ───────────────────────────────────────────────────────────────

    def _open(self, topic: str):
        from rclpy.node import Node
        from std_msgs.msg import String

        node = Node(f"bumi_loco_servo_{abs(hash(topic)) % 100000}")
        try:
            node.create_subscription(String, topic, lambda msg: self._on_message(msg, node), 1)
            self._executor.add_node(node)
        except Exception:
            node.destroy_node()
            raise
        return node

    def _destroy_node(self, node):
        if node is None:
            return
        try:
            self._executor.remove_node(node)
        except Exception:                                     # noqa: BLE001
            pass
        try:
            node.destroy_node()
        except Exception:                                     # noqa: BLE001
            pass

    def _validation_time(self):
        """Keep the exact wall sample used by ControlSink for diagnostics."""
        self._validation_ms = int(time.time() * 1000)
        return self._validation_ms

    def _report_clock_skew(self, command):
        # Diagnostics depend on the sample used for this validation, never
        # on wording in an Outcome or on a previous packet's clock sample.
        if self._validation_ms is None or not isinstance(command, dict):
            return
        leads = {}
        for key in ("stamp_ms", "obs_stamp_ms"):
            stamp = command.get(key)
            try:
                if type(stamp) not in (int, float) or not math.isfinite(stamp):
                    continue
            except OverflowError:
                continue
            if stamp > self._validation_ms + FUTURE_TOLERANCE_MS:
                leads[key] = stamp - self._validation_ms
        if not leads:
            return
        self._clock_rejections += 1
        self._last_clock_rejection = {"driver_ms": self._validation_ms, "lead_ms": leads}
        reason = f"时间戳超前（毫秒）{leads}，请核对 Navi、观测源与驱动的系统时间"
        self._set_activity("holding", "clock_skew", reason)

    def _on_message(self, message, node=None):
        try:
            command = json.loads(message.data)
        except Exception:  # noqa: BLE001
            command = None

        with self._lock:
            sink = self._sink
            if (sink is None or self._paused or self._output_fault
                    or (node is not None and node is not self._sub_node)):
                return
            self._validation_ms = None
            if isinstance(sink, ControlSink):
                invalid = sink.validate(command, record_rejection=True)
                if invalid is None:
                    invalid = self._contract_problem(command)
                if invalid is not None:
                    self._tick_watchdog(sink)
                    self._record_outcome(invalid, command)
                    return
            # A valid zero must still win arbitration, but never waits on a
            # DDS workmode query. It invalidates all outstanding mode reads.
            if not self._require_standing or not any(command["values"]):
                self._record_outcome(self._submit(sink, command), command)
                return
            if isinstance(sink, ControlSink):
                # Brake any previous expired lease before queuing work. A
                # brake while a read is in progress revokes that read.
                self._tick_watchdog(sink)
                if self._output_fault:
                    self._record_outcome(Outcome(Verdict.REJECTED, self._output_fault), command)
                    return
            generation = self._motion_generation
            if self._queue_mode_read(generation, sink, command):
                return
        self._check_mode(generation, sink, command)

    def _record_outcome(self, outcome, command):
        prior_clock_rejections = self._clock_rejections
        if outcome.verdict is Verdict.REJECTED:
            if any(self._target):
                self._hold()
            else:
                # Also revoke a pending mode read for the first nonzero
                # command, before there is any published target to brake.
                self._motion_generation += 1
            self._report_clock_skew(command)
        event = None
        if (not any(self._target) and not self._output_fault and not outcome.applied
                and self._clock_rejections == prior_clock_rejections):
            event = "command_dropped" if outcome.verdict is Verdict.DROPPED else "command_refused"
            self._set_activity("holding", event, outcome.reason)
        if outcome.applied:
            resumed = self._activity["state"] in ("holding", "stood_down")
            event = "resumed" if resumed else "command"
            self._set_activity("running", event, "fresh valid command resumed motion"
                               if resumed else "valid command accepted")
        self._last_command = {"verdict": outcome.verdict.name, "reason": outcome.reason,
                              "activity_event": event, "at": time.time()}
        if isinstance(command, dict):
            if isinstance(command.get("source"), str):
                self._last_command["source"] = command["source"]
            if type(command.get("seq")) is int:
                self._last_command["seq"] = command["seq"]

    def _contract_problem(self, command):
        # A ROS String publisher can bypass the canvas format negotiation.
        # Core's head channel uses the same twist schema as a chassis command.
        # Its suffix is a wiring convention, supplementary to the field checks.
        if command["source"].strip().casefold().endswith("_head"):
            return Outcome(Verdict.REJECTED, "头部指令不能接到底盘，请连接底盘速度输出")
        interface = command.get("control_interface", {})
        if not isinstance(interface, dict):
            return Outcome(Verdict.REJECTED, "control_interface 必须为接口描述")
        # Core emits these optional declarations in its echo. A direct ROS
        # publisher may supply them separately. Check only explicit claims.
        for fields, declarations in ((command, self._wire_fields), (interface, self._echo_fields)):
            for key, expected in declarations.items():
                if key in fields and fields[key] != expected:
                    return Outcome(Verdict.REJECTED, f"底盘速度要求 {key}={expected}")
            if "units" in fields:
                supplied, units = fields["units"], self._descriptor_raw["units"]
                if (not isinstance(supplied, dict) or not supplied
                        or any(key not in units or value != units[key] for key, value in supplied.items())):
                    return Outcome(Verdict.REJECTED, "底盘速度单位必须为 m/s、rad/s 和 s")
        return None

    def _invalidate_mode_cache(self):
        """Clear the displayed posture status after an explicit mode change.

        Workmode is now read on every streamed command; the method remains the
        handoff point for callers that change it asynchronously.
        """
        self._posture_problem_text = ""

    def _refuse_posture(self, posture: str) -> Outcome:
        """Reject before the sink can record the command as applied."""
        self._refused += 1
        if self._refused == 1 or self._refused % 100 == 0:
            print(f"[loco_servo] 拒绝执行（第 {self._refused} 条）：{posture}",
                  flush=True)
        self._last_command = {"verdict": "REJECTED", "reason": posture,
                              "at": time.time()}
        # The repeat thread may still be sending the prior target.
        self._hold()
        return Outcome(Verdict.REJECTED, posture)

    @staticmethod
    def _clock_ms():
        return int(time.monotonic() * 1000)

    def _stage_values(self, values, _gripper=None):
        # Wait for submit's monotonic lease before crossing the SDK boundary.
        self._staged_values = values

    def _expired(self):
        return self._expires_at_ms is not None and self._clock_ms() >= self._expires_at_ms

    def check_velocity_lease(self):
        """Called under the shared velocity lock after its rate-limit wait."""
        if self._expired():
            raise _LeaseExpired("速度指令到期，禁止非零输出")

    def _submit(self, sink: ControlSink, command: dict) -> Outcome:
        """Recheck expiry after any posture read and before accepting new motion."""
        if isinstance(sink, ControlSink):
            self._tick_watchdog(sink)
            if self._output_fault:
                return Outcome(Verdict.REJECTED, self._output_fault)
        try:
            outcome = sink.submit(command)
            if outcome.applied and self._staged_values is not None:
                values, self._staged_values = self._staged_values, None
                self._expires_at_ms = outcome.expires_at_ms if any(values) else None
                self._apply(values)
        except _LeaseExpired as exc:
            return Outcome(Verdict.DROPPED, str(exc))
        except _OutputError as exc:
            self._hold()
            return Outcome(Verdict.REJECTED, str(exc))
        if outcome.applied and self._rotate_only and isinstance(sink, ControlSink):
            sink.rebase([0., 0., 0., 0., 0., outcome.values[5]])
        return outcome

    # ── the repeat thread ────────────────────────────────────────────────────

    def _reset_refresh_stats(self):
        # A stuck reader can outlive stop/start. Keep its busy timestamp until
        # it exits but do not attribute its result to the new subscription.
        self._last_nonzero_at = None
        self._refresh_stats = {
            "skipped_ticks": 0, "superseded_inputs": 0,
            "last_read_ms": None, "max_read_ms": None,
            "last_nonzero_gap_ms": None, "max_nonzero_gap_ms": None,
        }

    def _note_duration(self, metric, seconds):
        """Per-subscription diagnostics only, never an authorization to move."""
        ms = round(seconds * 1000, 1)
        self._refresh_stats[f"last_{metric}_ms"] = ms
        peak = f"max_{metric}_ms"
        self._refresh_stats[peak] = max(self._refresh_stats[peak] or 0, ms)

    def _start_repeat(self):
        # A restart must not wake a previous worker after a timed-out join.
        with self._mode_ready:
            self._repeat_stop = threading.Event()
            self._mode_request = None
            try:
                if self._mode_thread is None:
                    reader = threading.Thread(target=self._mode_loop, daemon=True, name="bumi_workmode")
                    reader.start()
                    self._mode_thread = reader
                thread = threading.Thread(target=self._repeat_loop, args=(self._repeat_stop,), daemon=True,
                                          name="bumi_loco_servo")
                thread.start()
                self._repeat_thread = thread
            except Exception:
                self._repeat_stop.set()
                self._mode_ready.notify_all()
                raise

    def _stop_repeat(self):
        with self._mode_ready:
            self._repeat_stop.set()
            self._motion_generation += 1
            self._mode_request = None
            self._mode_ready.notify_all()
            workers = (self._repeat_thread, self._mode_thread)
            self._repeat_thread = None
        for thread in workers:
            if thread is not None and thread is not threading.current_thread():
                # A hung SDK read is not cancellable. Keep its slot reserved
                # until it returns rather than spawning another on restart.
                thread.join(timeout=0.05)

    def _repeat_loop(self, stop):
        """Refresh the target and watchdog, serialized with preemption."""
        period = 1.0 / REPEAT_HZ
        while not stop.is_set():
            self._repeat_once(stop)
            stop.wait(period)

    def _repeat_once(self, stop):
        with self._lock:
            if stop.is_set():
                return
            if self._paused:
                self._publish_zero()
                return
            holds = self._holds
            if self._sink is not None:
                self._tick_watchdog(self._sink)
            if self._dry_run or self._holds != holds:
                return  # The watchdog already sent this tick's brake.
            if not self._require_standing or not any(self._target):
                self._publish(*self._target)
                return
            generation = self._motion_generation

            sink = self._sink
            if self._queue_mode_read(generation, sink, None):
                return
        self._check_mode(generation, sink, None)

    def _queue_mode_read(self, generation, sink, command):
        """Called under the velocity lock; one in flight and at most one pending."""
        if self._mode_thread is None:
            return False  # Synchronous callers without a background loop.
        # Never accumulate periodic work, and never displace an input with
        # a refresh. Pending ROS frames follow the subscription's depth of 1.
        pending = self._mode_request
        if command is not None or (self._mode_busy_since is None and pending is None):
            if pending is not None and pending[0] == generation and pending[2] is not None:
                self._refresh_stats["superseded_inputs"] += 1
            self._mode_request = (generation, sink, command)
            self._mode_ready.notify()
        else:
            self._refresh_stats["skipped_ticks"] += 1
        return True

    def _mode_loop(self):
        while True:
            with self._mode_ready:
                self._mode_ready.wait_for(lambda: self._repeat_stop.is_set() or self._mode_request is not None)
                if self._repeat_stop.is_set():
                    self._mode_thread = None
                    return
                generation, sink, command = self._mode_request
                self._mode_request = None
                if generation != self._motion_generation or self._paused or self._output_fault:
                    continue
                self._mode_busy_since = time.monotonic()
            try:
                self._check_mode(generation, sink, command)
            except Exception as exc:
                # Do not leave a live subscription with a dead mode worker.
                with self._lock:
                    if generation == self._motion_generation and sink is self._sink:
                        self._confirmation = None
                        self._paused = True
                        self._hold()
                        self._last_command = {"verdict": "REJECTED", "reason": str(exc), "at": time.time()}
            finally:
                with self._lock:
                    self._mode_busy_since = None

    def _check_mode(self, generation, sink, command):
        # A queued input may already have expired behind a slow mode read.
        if command is not None and isinstance(sink, ControlSink):
            with self._lock:
                if generation != self._motion_generation or sink is not self._sink:
                    return
                invalid = sink.validate(command, record_rejection=True)
                if invalid is not None:
                    self._tick_watchdog(sink)
                    self._record_outcome(invalid, command)
                    return
        started = time.monotonic()
        posture = self._posture_problem()
        duration = time.monotonic() - started
        with self._lock:
            if self._sink is sink:
                self._note_duration("read", duration)
            if (generation != self._motion_generation or self._sink is not sink
                    or self._paused or self._output_fault):
                return
            self._posture_problem_text = posture
            if posture:
                outcome = self._refuse_posture(posture)
                if command is not None:
                    self._validation_ms = None
                    self._record_outcome(outcome, command)
                return
            if isinstance(sink, ControlSink):
                # A read can finish between the deadline and the next tick.
                # tick clears a consumed deadline and rate-limits strikes.
                self._tick_watchdog(sink)
                if generation != self._motion_generation:
                    return
            if self._mode_request is not None:
                if command is not None:
                    self._refresh_stats["superseded_inputs"] += 1
                return  # A newer input needs its own posture check.
            if command is None:
                if not self._dry_run:
                    self._publish(*self._target)
            else:
                self._validation_ms = None
                self._record_outcome(self._submit(sink, command), command)

    def _set_activity(self, state: str, event: str, reason: str = ""):
        """Expose control safety transitions through the card's info state."""
        with self._lock:
            previous = self._activity.get("state")
            previous_event = self._activity.get("event")
            self._activity = {"state": state, "event": event,
                              "reason": reason, "at": time.time()}
        if event == "clock_skew" or (previous_event == "clock_skew" and event == "resumed"):
            if self._clock_rejections > 1 and self._clock_rejections % 100:
                return
        if previous != state or event == "resumed":
            print(f"[loco_servo] activity {previous or 'none'} -> {state}: {reason}",
                  flush=True)

    def _tick_watchdog(self, sink: ControlSink):
        """Drive and report watchdog transitions from the repeat-thread clock."""
        try:
            outcome = sink.tick()
        except Exception as exc:                              # noqa: BLE001
            print(f"[loco_servo] watchdog tick failed: {exc}", flush=True)
            self._hold()
            return None
        if outcome is None:
            return None
        stood_down = outcome.verdict is Verdict.ABORTED
        state = "stood_down" if stood_down else "holding"
        event = "watchdog_stand_down" if stood_down else "watchdog_hold"
        self._set_activity(state, event, outcome.reason)
        self._last_command = {"verdict": str(outcome.verdict.name),
                              "reason": outcome.reason, "activity_event": event,
                              "at": time.time()}
        return outcome

    def _publish(self, nx: float, ny: float, nz: float):
        """Hand one normalised command to the SDK, through `loco`'s rate limiter.

        Routed via the `loco` plugin rather than straight at `high_ctrl` so the
        two cards share one lock and one >=2 ms spacing. Two writers with
        separate limiters can interleave inside a single publish, and the SDK
        has no way to tell us that happened.
        """
        try:
            if nx or ny or nz:
                self.check_velocity_lease()
            if self._loco is not None and hasattr(self._loco, "publish_velocity"):
                self._loco.publish_velocity(nx, ny, nz)
            elif self._high_ctrl is not None:
                action = _default_cmd()
                if nx or ny or nz:
                    self.check_velocity_lease()
                self._high_ctrl.publish_cmd(nx, ny, nz, action, 0)
            else:
                raise RuntimeError("无可用的底盘控制接口")
        except _LeaseExpired:
            # The publish lock has now been released. Reuse the watchdog's
            # brake and rebase path, including its SDK fault reporting.
            self._tick_watchdog(self._sink)
            return False
        except Exception as exc:                              # noqa: BLE001
            self._sdk_errors += 1
            self._target = (0., 0., 0.)
            self._paused = True
            self._confirmation = None
            self._output_fault = f"底盘发送失败，请检查并停止后重新启动: {exc}"
            # Logged on the transition and every hundredth after: at 50 Hz a
            # line per command buries every other log the robot produces, and
            # the first one already says everything the rest would.
            if self._sdk_errors == 1 or self._sdk_errors % 100 == 0:
                print(f"[loco_servo] publish_cmd 失败（第 {self._sdk_errors} 条）："
                      f"({nx:+.3f}, {ny:+.3f}, {nz:+.3f}) -> {exc}", flush=True)
            return False
        if self._sdk_errors:
            print(f"[loco_servo] SDK 恢复接受指令（此前失败 "
                  f"{self._sdk_errors} 条）", flush=True)
            self._sdk_errors = 0
        self._published += 1
        if nx or ny or nz:
            # The SDK may return after the lease even if it began on time.
            # Count the actual call but brake before reporting any success.
            if self._expired():
                self._tick_watchdog(self._sink)
                return False
            now = time.monotonic()
            if self._last_nonzero_at is not None:
                self._note_duration("nonzero_gap", now - self._last_nonzero_at)
            self._last_nonzero_at = now
        else:
            self._last_nonzero_at = None
        return True

    def _publish_zero(self, *, retry_fault=False):
        """One zero, now, outside the repeat loop. Used at teardown."""
        # Ordinary dry runs never write. If a live brake previously failed,
        # changing to dry_run cannot waive the explicit stop retry.
        if self._explicit_velocity_owner or (
                self._dry_run and not (retry_fault and self._output_fault)):
            return not self._output_fault
        return self._publish(0.0, 0.0, 0.0)

    # ── the command path ─────────────────────────────────────────────────────

    def _apply(self, values, _gripper=None):
        vx, vy, wz = float(values[0]), float(values[1]), float(values[5])

        with self._lock:
            self._motion_generation += 1
            self._mode_request = None
            if self._rotate_only and (vx or vy):
                if self._suppressed == 0:
                    print(
                        f"[loco_servo] rotate_only: 抑制平移 vx={vx:+.3f} "
                        f"vy={vy:+.3f}，只执行 vyaw={wz:+.3f}",
                        flush=True,
                    )
                self._suppressed += 1
                vx = vy = 0.0

            self._refused = 0
            target = self._calibration.to_normalised(vx, vy, wz)
            self._target = target
            if not any(target):
                self._expires_at_ms = None

            if self._dry_run:
                self._applied += 1
                if target != self._last_dry_run_target:
                    self._last_dry_run_target = target
                    self._dry_run_log_count += 1
                    if self._dry_run_log_count == 1 or self._dry_run_log_count % 100 == 0:
                        print(
                            f"[loco_servo] DRY RUN vx={vx:+.3f} m/s "
                            f"vy={vy:+.3f} m/s wz={wz:+.3f} rad/s "
                            f"-> publish_cmd({target[0]:+.3f}, "
                            f"{target[1]:+.3f}, {target[2]:+.3f})",
                            flush=True,
                        )
                return

            if not self._publish(*target):
                if not self._output_fault:
                    raise _LeaseExpired("速度指令已到期，已请求制动")
                raise _OutputError(self._output_fault)
            self._applied += 1

    def _hold(self, *_args, retry_fault=False):
        """Clear and publish zero atomically with the command path."""
        with self._lock:
            self._motion_generation += 1
            self._mode_request = None
            self._holds += 1
            self._target = (0.0, 0.0, 0.0)
            self._expires_at_ms = None
            self._last_dry_run_target = None
            self._dry_run_log_count = 0

            sent = self._publish_zero(retry_fault=retry_fault)
            if sent and isinstance(self._sink, ControlSink):
                self._sink.rebase([0.] * DOF)
            return sent


def _default_cmd():
    """`ControlCmd.DEFAULT`, imported only when there is no `loco` to route through.

    Kept out of the module body on purpose: the SDK does not exist on a laptop,
    and this file has to be loadable there or its descriptor can only be
    asserted on a robot.
    """
    from highcontrol_py import ControlCmd

    return ControlCmd.DEFAULT
