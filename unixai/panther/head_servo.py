"""Continuous domain-42 motus.control/1 twist input -> Panther head position targets.

Only the isolated spawned receiver uses FastDDS on domain 42. Validation,
velocity-to-position integration, lead-angle clamping, expiry, and latched
position-hold output run on a separate local thread, independent of ROS
executor progress. Bundle startup never attaches the input or reserves the head.
"""
from __future__ import annotations

import copy
import math
import time

from common.control import parse_descriptor
from servo_stream import (
    ControlStreamPlugin,
    MAX_HZ,
    STOP_CONFIRM_REPETITIONS,
    WATCHDOG_MS,
    ZERO,
    positive_finite,
)

INPUT_TOPIC = "/actucore/navi/head_cmd"
INPUT_FORMAT = "control/head_velocity"
# Provisional / unmeasured dry-run parameters (not yet measured on physical
# Panther hardware; live motion stays hard-locked until VALIDATION.md records
# machine name, controller/feedback latency, low-speed stop distance, and axis signs):
# - MAX_INTEGRATION_S = 0.15 s: estimated upper bound on per-step integration dt
#   (1.5x the default 10 Hz period) to prevent large jumps on scheduler stalls.
# - HEAD_MAX_OBS_AGE_MS = 200 ms: head-specific observation-age gate matching
#   LEAD_HORIZON_S = 0.20 s (at max_wy/wz = 0.34 rad/s, 0.20 s limits stale
#   observation travel to ~3.9 deg < DEFAULT_MAX_LEAD_DEG = 5.0 deg, avoiding
#   base_servo's 500 ms ~9.7 deg ceiling). Provisional pending hardware
#   observation-latency measurement in VALIDATION.md.
# - FEEDBACK_MAX_AGE_S = 0.15 s: dedicated /joint_states freshness bound
#   (independent of HEAD_MAX_OBS_AGE_MS and base_servo's MAX_OBS_AGE_MS). At
#   max_wy/wz = 0.34 rad/s (~19.5 deg/s), 0.15 s limits pose lag to ~2.9 deg,
#   strictly inside DEFAULT_MAX_LEAD_DEG = 5.0 deg so lead clamping cannot
#   invert behind the head.
# - DEFAULT_MAX_LEAD_DEG = 5.0 deg: estimated conservative position lead ceiling
#   ahead of /joint_states feedback (and descriptor defaults max_wy/wz = 0.34 rad/s
#   <= head.high_speed_deg_s = 20 deg/s, angular_acceleration = 1.0 rad/s^2,
#   WATCHDOG_MS are provisional pending hardware measurement).
# - LEAD_HORIZON_S = 0.20 s: scales allowed forward lead proportionally to the
#   commanded angular velocity (|w| * LEAD_HORIZON_S, capped at max_lead_deg) so
#   slow commands never accumulate a fixed 5 deg error. Set to FEEDBACK_MAX_AGE_S
#   plus one 20 Hz republish tick (0.05 s) so feedback lag up to 0.15 s cannot
#   invert the lead behind a moving joint. /joint_states publish rate,
#   observation latency, effective speed/acceleration, controller/feedback
#   latency, and low-speed stop distance must be recorded in VALIDATION.md
#   before flipping LIVE_MOTION_VALIDATED.
MAX_INTEGRATION_S = 0.15
FEEDBACK_MAX_AGE_S = 0.15
HEAD_MAX_OBS_AGE_MS = 200
LEAD_HORIZON_S = 0.20
DEFAULT_MAX_LEAD_DEG = 5.0
# Live head motion stays locked to dry_run=True until controller/feedback
# latency, low-speed stop distance, and axis signs are measured on physical
# Panther hardware and recorded in VALIDATION.md.
LIVE_MOTION_VALIDATED = False


def _clamp(value: float, lower: float, upper: float) -> float:
    return max(lower, min(value, upper))


def descriptor(config: dict, head_config: dict) -> dict:
    hz = positive_finite(config, "expected_hz", 10.0, "head_servo")
    head_speed_rad_s = math.radians(
        positive_finite(head_config, "high_speed_deg_s", 20.0, "head_servo")
    )
    max_wy = positive_finite(config, "max_wy_rad_s", head_speed_rad_s, "head_servo")
    max_wz = positive_finite(config, "max_wz_rad_s", head_speed_rad_s, "head_servo")
    if hz > MAX_HZ or max_wy > head_speed_rad_s + 1e-9 or max_wz > head_speed_rad_s + 1e-9:
        raise ValueError("head_servo rate/speed exceeds Panther head limits")
    # Per README_dev.md motus.control/1 twist contract, per-step ramp is
    # acceleration / expected_hz; max_hz == expected_hz caps nonzero admission
    # in ControlStreamPlugin._step() so higher-rate bursts cannot exceed the
    # configured acceleration ceiling.
    angular_step = positive_finite(
        config, "angular_acceleration_rad_s2", 1.0, "head_servo"
    ) / hz
    result = {
        "control_interface": "motus.control/1",
        "mode": "twist",
        "dof": 6,
        "joint_names": ["vx", "vy", "vz", "wx", "wy", "wz"],
        "units": {"linear": "m/s", "angular": "rad/s", "time": "s"},
        "frame": "link_head0",
        "force_torque": None,
        "limits": {
            "lower": [0.0, 0.0, 0.0, 0.0, -max_wy, -max_wz],
            "upper": [0.0, 0.0, 0.0, 0.0, max_wy, max_wz],
            "max_delta_per_step": [1e-6, 1e-6, 1e-6, 1e-6, angular_step, angular_step],
            "zero_immediate": True,
        },
        "groups": [{"name": "head", "offset": 0, "count": 6, "unit": "rad/s", "resource": "head"}],
        "rate": {
            "max_hz": hz,
            "expected_hz": hz,
            "watchdog_ms": WATCHDOG_MS,
            "max_obs_age_ms": HEAD_MAX_OBS_AGE_MS,
        },
    }
    parse_descriptor(result)
    return result


class HeadServoPlugin(ControlStreamPlugin):
    card_name = "head_servo"
    input_topic_default = INPUT_TOPIC
    receiver_node_name = "panther_head_servo_input"
    thread_name = "panther_head_servo"
    resume_unconfirmed_error = "previous head hold stop is unconfirmed"
    config_busy_error = "pause/stop and confirm hold before configuration"
    handover_unconfirmed_error = "head_servo hold is unconfirmed; explicit head motion refused"
    emit_on_watchdog = True
    emit_on_halt = True
    emit_on_receiver_exit = True
    emit_on_loop_error = True
    stop_terminates_unconfirmed_thread = True

    def __init__(self, device, config: dict):
        head_cfg = device._cfg.get("plugins", {}).get("head", {})
        raw = descriptor(config, head_cfg)
        super().__init__(device, device._head_arb_lock, raw)
        self._expected_hz = self._raw["rate"]["expected_hz"]
        self._dry_run = config.get("dry_run", True)
        if type(self._dry_run) is not bool:
            raise ValueError("head_servo dry_run must be a boolean")
        if not self._dry_run and not LIVE_MOTION_VALIDATED:
            raise RuntimeError(
                "head_servo live motion (dry_run=false) is unavailable until Panther "
                "controller/feedback latency and low-speed stop behavior are measured on hardware"
            )
        max_lead_deg = positive_finite(config, "max_lead_deg", DEFAULT_MAX_LEAD_DEG, "head_servo")
        if max_lead_deg > DEFAULT_MAX_LEAD_DEG:
            raise ValueError(f"head_servo.max_lead_deg must be <= {DEFAULT_MAX_LEAD_DEG:g}")
        self._max_lead_rad = math.radians(max_lead_deg)
        upper = self._raw["limits"]["upper"]
        max_angular_rad_s = max(abs(upper[4]), abs(upper[5]))
        if max_angular_rad_s * FEEDBACK_MAX_AGE_S >= self._max_lead_rad:
            raise ValueError(
                "head_servo.max_lead_deg must exceed max speed * FEEDBACK_MAX_AGE_S "
                "so /joint_states lag cannot invert the lead clamp"
            )
        self._target = None
        self._hold_target = None
        self._axis_hold = [None, None]
        self._last_safe_hold = None
        self._measured_stale = False
        self._last_integrate = 0.0

    def get_tool(self):
        toggles = {"dry_run": {"type": "boolean", "default": self._dry_run}}
        return {
            "name": "head_servo",
            "type": "actuator",
            "multiInstance": False,
            "description": (
                "Panther continuous head pitch/yaw velocity control (motus.control/1 wy/wz) "
                "integrated into bounded position targets with latched position hold"
            ),
            "inputSchema": {
                "type": "object",
                "required": ["action"],
                "additionalProperties": False,
                "properties": {
                    "action": {
                        "type": "string",
                        "enum": ["start", "stop", "pause", "resume", "info", "config"],
                    },
                    "input_topic": {"type": "string", "default": INPUT_TOPIC},
                    **toggles,
                },
                "x-action-params": {
                    "start": {
                        "params": ["input_topic"],
                        "description": "Attach the control stream and arm head servo",
                    },
                    "stop": {"params": [], "description": "Hold current head pose and release stream"},
                    "pause": {"params": [], "description": "Hold current head pose and pause motion"},
                    "resume": {"params": [], "description": "Resume accepting head velocity commands"},
                    "info": {"params": [], "description": "Read head servo status and counters"},
                    "config": {
                        "params": ["dry_run"],
                        "description": "Toggle dry_run while paused or stopped",
                    },
                },
                "x-resource": "head",
                "x-hooks": {
                    "on_interrupt_motion": {"action": "pause"},
                    "on_interrupt_all": {"action": "pause"},
                },
            },
            "configSchema": {
                "type": "object",
                "properties": toggles,
                "additionalProperties": False,
            },
            "topic_in": [{"format": INPUT_FORMAT, "default_topic": INPUT_TOPIC}],
            "control_interface": copy.deepcopy(self._raw),
        }

    def _check_available(self):
        self.device.head_check_available("head_servo")

    def _prepare(self):
        self.device.head_servo_prepare(self._dry_run, max_age_s=FEEDBACK_MAX_AGE_S)

    def pause_for_explicit_command(self, *, require_confirmed: bool = True) -> dict:
        result = super().pause_for_explicit_command(
            require_confirmed=require_confirmed and not self._dry_run
        )
        with self._lock:
            if self._dry_run and self._reserved:
                # Dry-run never published to hardware, so release ownership and
                # clear the unconfirmed-stop latch so resume/pause/stop recover
                # without stop+start while preserving measured_stale and error.
                self._reserved = False
                # Synthesized (not hardware-observed) because dry-run never publishes.
                self._stop_confirmed = True
                self._confirm_count = STOP_CONFIRM_REPETITIONS
                self._stopped.set()
                result["reserved"] = False
                result["stop_confirmed"] = True
        return result

    def _apply_config(self, args: dict):
        if "dry_run" not in args:
            return
        if type(args["dry_run"]) is not bool:
            raise ValueError("dry_run must be a boolean")
        if not args["dry_run"] and not LIVE_MOTION_VALIDATED:
            raise RuntimeError(
                "head_servo live motion (dry_run=false) is unavailable until Panther "
                "controller/feedback latency and low-speed stop behavior are measured on hardware"
            )
        self._dry_run = args["dry_run"]

    def _validate_values(self, values):
        if (isinstance(values, (list, tuple)) and len(values) == 6
                and any(values[i] != 0 for i in (0, 1, 2, 3))):
            raise ValueError("vx, vy, vz and wx are unsupported and must be zero")

    def _on_arm(self):
        self._target = None
        self._hold_target = None
        self._axis_hold = [None, None]
        self._last_safe_hold = None
        self._measured_stale = False
        self._last_integrate = 0.0

    def _on_hold(self):
        self._target = None
        self._axis_hold = [None, None]

    def _integrate_and_publish(self, values, now: float) -> None:
        (meas_yaw, meas_pitch), (yaw_lim, pitch_lim), stale = self.device.head_servo_state(
            dry_run=self._dry_run, max_age_s=FEEDBACK_MAX_AGE_S
        )
        self._measured_stale = stale
        # Cache the most recent verified measured pose (clamped to limits) so a
        # subsequent stop/watchdog still has a safe hold target if /joint_states stalls.
        if not stale:
            self._last_safe_hold = (
                _clamp(meas_yaw, yaw_lim[0], yaw_lim[1]),
                _clamp(meas_pitch, pitch_lim[0], pitch_lim[1]),
            )
        if self._target is None:
            base_yaw, base_pitch = meas_yaw, meas_pitch
            dt = min(MAX_INTEGRATION_S, 1.0 / self._expected_hz)
        else:
            base_yaw, base_pitch = self._target
            dt = min(MAX_INTEGRATION_S, max(0.0, now - self._last_integrate))
        # Axis mapping (wz -> joint_head0, wy -> joint_head1); velocity-proportional
        # directional lead prevents small commands from saturating a fixed 5 deg error.
        # Full hardware metrics must still be recorded in VALIDATION.md before flipping
        # LIVE_MOTION_VALIDATED.
        cands = []
        for idx, base, meas, w, lim in (
            (0, base_yaw, meas_yaw, values[5], yaw_lim),
            (1, base_pitch, meas_pitch, values[4], pitch_lim),
        ):
            if w == 0.0:
                if self._axis_hold[idx] is None and not stale:
                    self._axis_hold[idx] = _clamp(meas, lim[0], lim[1])
                cand = self._axis_hold[idx] if self._axis_hold[idx] is not None else meas
                cand = _clamp(cand, meas - self._max_lead_rad, meas + self._max_lead_rad)
            else:
                self._axis_hold[idx] = None
                axis_lead = min(self._max_lead_rad, abs(w) * LEAD_HORIZON_S)
                cand = base + w * dt
                if w > 0.0:
                    cand = _clamp(cand, meas, meas + axis_lead)
                else:
                    cand = _clamp(cand, meas - axis_lead, meas)
            cands.append(_clamp(cand, lim[0], lim[1]))
        cand_yaw, cand_pitch = cands
        if not self._dry_run:
            matched = self.device.head_servo_publish(
                cand_yaw, cand_pitch, moving=True
            )
            if not matched:
                raise RuntimeError("nonzero head stream output has no matched subscriber")
        self._target = None if stale else (cand_yaw, cand_pitch)
        self._last_integrate = now
        self._last_publish = now

    def _apply(self, values, _gripper=None):
        values = tuple(values)
        now = time.monotonic()
        if any(values):
            # Leaving hold: clear any latched hold pose so the next hold entry re-anchors once.
            self._hold_target = None
            self._integrate_and_publish(values, now)
            self._values = values
            self._last_apply = now
            self._confirm_count = 0
            self._stop_confirmed = False
            self._applied += 1
            self._log_resume_if_needed(now)
        else:
            self._values = ZERO
            self._target = None
            self._axis_hold = [None, None]
            self._lease_until = 0.0
            self._last_apply = now
            self._applied += 1
            self._emit_stop()

    def _emit_stop(self):
        try:
            # Latch the hold pose once on entry so the position controller
            # maintains restoring torque instead of drifting with measured motion.
            if self._hold_target is None:
                err = None
                try:
                    (meas_yaw, meas_pitch), (yaw_lim, pitch_lim), stale = (
                        self.device.head_servo_state(
                            dry_run=self._dry_run, max_age_s=FEEDBACK_MAX_AGE_S
                        )
                    )
                except Exception as state_exc:
                    err = state_exc
                else:
                    if stale:
                        err = RuntimeError(
                            f"fresh /joint_states (<= {FEEDBACK_MAX_AGE_S:g}s) "
                            "is unavailable during dry-run hold"
                        )
                if err is not None:
                    # Feedback is stale or unavailable: in live mode still pull the
                    # head controller off any prior forward lead target using the
                    # last verified safe pose, while keeping stop_confirmed=False
                    # and surfacing the feedback error visibly.
                    self._measured_stale = True
                    self._confirm_count = 0
                    self._stop_confirmed = False
                    self._error = str(err)
                    if not self._dry_run and self._last_safe_hold is not None:
                        fallback_yaw, fallback_pitch = self._last_safe_hold
                        self.device.head_servo_publish(
                            fallback_yaw,
                            fallback_pitch,
                            moving=False,
                        )
                        self._target = self._last_safe_hold
                    self._last_publish = time.monotonic()
                    return
                self._measured_stale = False
                hold_pose = (
                    _clamp(meas_yaw, yaw_lim[0], yaw_lim[1]),
                    _clamp(meas_pitch, pitch_lim[0], pitch_lim[1]),
                )
                self._hold_target = hold_pose
                self._last_safe_hold = hold_pose
            if self._dry_run:
                self._target = self._hold_target
                matched = True
            else:
                hold_yaw, hold_pitch = self._hold_target
                matched = self.device.head_servo_publish(
                    hold_yaw, hold_pitch, moving=False
                )
                if matched:
                    self._target = self._hold_target
            self._record_stop_confirm(matched)
        except Exception as exc:
            self._confirm_count = 0
            self._stop_confirmed = False
            self._error = str(exc)
            self._last_publish = time.monotonic()

    def _republish_active(self, now: float):
        self._integrate_and_publish(self._values, now)

    def _extra_info(self) -> dict:
        target_deg = (
            [round(math.degrees(self._target[0]), 2), round(math.degrees(self._target[1]), 2)]
            if self._target is not None else None
        )
        return {
            "max_lead_deg": round(math.degrees(self._max_lead_rad), 2),
            "target_deg": target_deg,
            "measured_stale": self._measured_stale,
        }
