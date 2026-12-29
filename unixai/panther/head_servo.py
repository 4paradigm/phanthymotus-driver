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
    MAX_OBS_AGE_MS,
    STOP_CONFIRM_REPETITIONS,
    WATCHDOG_MS,
    ZERO,
    positive_finite,
)

INPUT_TOPIC = "/actucore/navi/head_cmd"
INPUT_FORMAT = "control/head_velocity"
# Hardware-calibrated parameters measured on Beijing 3F Panther Pro t-desktop
# (10.100.129.74) on 2026-12-28 (see VALIDATION.md):
# - /joint_states cadence: 99.95-100.68 Hz (ros2 topic hz, max dt 15 ms) and
#   104.74 Hz (2 s probe, max dt 15.1 ms) -> >10x margin inside FEEDBACK_MAX_AGE_S.
# - Verified axis polarities: +wz = left (+joint_head0), +wy = down (+joint_head1).
# - Validated speed ceiling: 0.30 rad/s (17.19 deg/s; eff 16.98 deg/s yaw,
#   8.22-8.29 deg/s at 0.15 rad/s), stop distances 0.43-1.24 deg, settling
#   105-110 ms, 1.5 s gravity-loaded pitch hold drift +0.00 deg.
# - MAX_INTEGRATION_S = 0.15 s: upper bound on per-step integration dt
#   (1.5x the default 10 Hz period) to prevent large jumps on scheduler stalls.
# - FEEDBACK_MAX_AGE_S = 0.15 s: dedicated /joint_states freshness bound. At
#   max_wy/wz = 0.30 rad/s (~17.2 deg/s), 0.15 s limits pose lag to ~2.6 deg,
#   strictly inside DEFAULT_MAX_LEAD_DEG = 5.0 deg.
# - MAX_OBS_AGE_MS = 500 ms (shared with base_servo): sized from the live
#   ActuCore Navi capture on t-desktop (2026-12-29, VALIDATION.md), where 3-4 Hz
#   VOP detection cadence produced obs_age = 4-312 ms and 10 Hz arrival dt up to
#   128.6 ms (0-19 ms was only observed once settled/locked). Because ControlSink
#   caps the active lease to max_obs_age_ms - obs_age, surviving a 312 ms frame
#   plus a 128.6 ms gap needs >= 440.6 ms; 500 ms keeps ~59 ms (~13%) margin,
#   avoids dropping healthy 204-312 ms frames, and matches base_servo and
#   ActuCore Navi's 500 ms gate.
# - LEAD_HORIZON_S = 0.20 s: scales allowed forward lead proportionally to the
#   commanded angular velocity (|w| * LEAD_HORIZON_S, capped at max_lead_deg).
MAX_INTEGRATION_S = 0.15
FEEDBACK_MAX_AGE_S = 0.15
LEAD_HORIZON_S = 0.20
DEFAULT_MAX_LEAD_DEG = 5.0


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
    # Divide acceleration by expected_hz per the motus.control/1 twist contract
    # (README_dev.md, base_servo.py, x-humanoid/tianyi2.0/head_servo.py). Keep
    # max_hz at MAX_HZ (20 Hz, matching base_servo and the 20 Hz republish loop)
    # so jittered 10 Hz Navi streams with 200 ms TTL do not ratchet into false
    # command-expiry holds.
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
            "max_hz": MAX_HZ,
            "expected_hz": hz,
            "watchdog_ms": WATCHDOG_MS,
            "max_obs_age_ms": MAX_OBS_AGE_MS,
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
    emit_hold_immediately = True
    stop_terminates_unconfirmed_thread = True

    def __init__(self, device, config: dict):
        head_cfg = device._cfg.get("plugins", {}).get("head", {})
        raw = descriptor(config, head_cfg)
        super().__init__(device, device._head_arb_lock, raw)
        self._expected_hz = self._raw["rate"]["expected_hz"]
        self._dry_run = config.get("dry_run", False)
        if type(self._dry_run) is not bool:
            raise ValueError("head_servo dry_run must be a boolean")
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

    def _release_dry_run_reservation(self) -> bool:
        """Release ownership on stale-/joint_states dry-run bailouts.

        Dry-run never publishes to hardware, so clearing _reserved and the
        unconfirmed-stop latch lets handover/stop recover while preserving
        _measured_stale and _error. Must be called with self._lock held.
        """
        if self._dry_run and self._reserved:
            self._reserved = False
            # Synthesized (not hardware-observed) because dry-run never publishes.
            self._stop_confirmed = True
            self._confirm_count = STOP_CONFIRM_REPETITIONS
            self._stopped.set()
            return True
        return False

    def _after_stop_hold(self) -> None:
        self._release_dry_run_reservation()

    def pause_for_explicit_command(self, *, require_confirmed: bool = True) -> dict:
        result = super().pause_for_explicit_command(
            require_confirmed=require_confirmed and not self._dry_run
        )
        with self._lock:
            # Covers the stale-/joint_states bailout in _emit_stop (non-stale
            # dry-run already releases _reserved inside _record_stop_confirm).
            if self._release_dry_run_reservation():
                result["reserved"] = False
                result["stop_confirmed"] = True
        return result

    def _apply_config(self, args: dict):
        if "dry_run" not in args:
            return
        if type(args["dry_run"]) is not bool:
            raise ValueError("dry_run must be a boolean")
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
            self.device.head_servo_publish(
                cand_yaw, cand_pitch, moving=True
            )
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
