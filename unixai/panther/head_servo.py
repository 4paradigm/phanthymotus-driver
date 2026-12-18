"""Continuous domain-42 motus.control/1 twist input -> Panther head position targets.

Only the isolated spawned receiver uses FastDDS on domain 42. Validation,
velocity-to-position integration, lead-angle clamping, expiry, and feedback-
anchored hold output run on a separate local thread, independent of ROS
executor progress. Bundle startup never attaches the input or reserves the head.
"""
from __future__ import annotations

import copy
import math
import multiprocessing as mp
import os
import queue
import re
import threading
import time

from base_servo import _receive
from common.control import ControlSink, Verdict, parse_descriptor

INPUT_TOPIC = "/actucore/navi/head_cmd"
MAX_HZ = 20.0
MAX_INTEGRATION_S = 0.15
WATCHDOG_MS = 300
MAX_OBS_AGE_MS = 500
FEEDBACK_MAX_AGE_S = MAX_OBS_AGE_MS / 1000.0
MAX_TTL_MS = 500
FUTURE_TOLERANCE_MS = 50
RESUME_LOG_INTERVAL_S = 2.0
HOLD_CONFIRM_REPETITIONS = 3
DEFAULT_MAX_LEAD_DEG = 5.0
# Live head motion stays locked to dry_run=True until controller/feedback
# latency and low-speed stop behavior are measured on physical Panther hardware.
LIVE_MOTION_VALIDATED = False
ZERO = (0.0,) * 6


def _clamp(value: float, lower: float, upper: float) -> float:
    return max(lower, min(value, upper))


def _positive(config: dict, key: str, default: float) -> float:
    value = config.get(key, default)
    if (isinstance(value, bool) or not isinstance(value, (int, float))
            or not math.isfinite(value) or value <= 0):
        raise ValueError(f"head_servo.{key} must be positive and finite")
    return float(value)


def descriptor(config: dict, head_config: dict) -> dict:
    hz = _positive(config, "expected_hz", 10.0)
    head_speed_rad_s = math.radians(_positive(head_config, "high_speed_deg_s", 20.0))
    max_wy = _positive(config, "max_wy_rad_s", head_speed_rad_s)
    max_wz = _positive(config, "max_wz_rad_s", head_speed_rad_s)
    if hz > MAX_HZ or max_wy > head_speed_rad_s + 1e-9 or max_wz > head_speed_rad_s + 1e-9:
        raise ValueError("head_servo rate/speed exceeds Panther head limits")
    # Per README_dev.md motus.control/1 twist contract, per-step ramp is
    # acceleration / expected_hz; _step() also caps nonzero admission at expected_hz
    # so higher-rate bursts cannot exceed the configured acceleration ceiling.
    angular_step = _positive(config, "angular_acceleration_rad_s2", 1.0) / hz
    result = {
        "control_interface": "motus.control/1",
        "mode": "twist",
        "dof": 6,
        "joint_names": ["vx", "vy", "vz", "wx", "wy", "wz"],
        "units": {"linear": "m/s", "angular": "rad/s", "time": "s"},
        "frame": "link_head1",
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
            "max_obs_age_ms": MAX_OBS_AGE_MS,
        },
    }
    parse_descriptor(result)
    return result


class HeadServoPlugin:
    name = "head_servo"

    def __init__(self, device, config: dict):
        self.device = device
        self._lock = device._head_gate
        self._lifecycle_lock = threading.RLock()
        head_cfg = device._cfg["plugins"]["head"]
        self._raw = descriptor(config, head_cfg)
        self._descriptor = parse_descriptor(self._raw)
        self._expected_hz = self._raw["rate"]["expected_hz"]
        self._dry_run = config.get("dry_run", True)
        if type(self._dry_run) is not bool:
            raise ValueError("head_servo dry_run must be a boolean")
        if not self._dry_run and not LIVE_MOTION_VALIDATED:
            raise RuntimeError(
                "head_servo live motion (dry_run=false) is unavailable until Panther "
                "controller/feedback latency and low-speed stop behavior are measured on hardware"
            )
        max_lead_deg = _positive(config, "max_lead_deg", DEFAULT_MAX_LEAD_DEG)
        if max_lead_deg > DEFAULT_MAX_LEAD_DEG:
            raise ValueError(f"head_servo.max_lead_deg must be <= {DEFAULT_MAX_LEAD_DEG:g}")
        self._max_lead_rad = math.radians(max_lead_deg)
        self._ctx = mp.get_context("spawn")
        self._process = self._inbox = self._closing = None
        self._thread = None
        self._thread_end = threading.Event()
        self._stopped = threading.Event()
        self._stopped.set()
        self._running = self._paused = self._reserved = False
        self._sink = None
        self._input = ""
        self._values = ZERO
        self._target = None
        self._last_safe_hold = None
        self._measured_stale = False
        self._last_integrate = 0.0
        self._lease_until = 0.0
        self._arm_time = 0.0
        self._last_publish = self._last_apply = 0.0
        self._pending = None
        self._hold_count = 0
        self._stop_confirmed = True
        self._error = ""
        self._last_command = None
        self._resume_reason = None
        self._last_resume_log = float("-inf")
        self._applied = self._holds = self._rejected = 0

    def get_tool(self):
        toggles = {"dry_run": {"type": "boolean", "default": self._dry_run}}
        return {
            "name": "head_servo",
            "type": "actuator",
            "multiInstance": False,
            "description": (
                "Panther continuous head pitch/yaw velocity control (motus.control/1 wy/wz) "
                "integrated into bounded position targets with feedback-anchored hold"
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
                    "start": {"params": ["input_topic"],
                              "description": "Attach the control stream and arm head servo"},
                    "stop": {"params": [], "description": "Hold current head pose and release stream"},
                    "pause": {"params": [], "description": "Hold current head pose and pause motion"},
                    "resume": {"params": [], "description": "Resume accepting head velocity commands"},
                    "info": {"params": [], "description": "Read head servo status and counters"},
                    "config": {"params": ["dry_run"],
                               "description": "Toggle dry_run while paused or stopped"},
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
            "topic_in": [{"format": "control/velocity", "default_topic": INPUT_TOPIC}],
            "control_interface": copy.deepcopy(self._raw),
        }

    @property
    def reserved(self) -> bool:
        return self._reserved

    def start(self):
        pass  # DriverBundle.start_all must never arm continuous motion.

    def stop(self):
        return self.dispatch("stop", {})

    def dispatch(self, action, args):
        with self._lifecycle_lock:
            return self._dispatch(action, args)

    def _dispatch(self, action, args):
        try:
            if action == "start":
                return self._start(args)
            if action in ("stop", "pause"):
                return self._halt(stop=action == "stop")
            with self._lock:
                if action == "resume":
                    if not self._running:
                        raise RuntimeError("start head_servo before resume")
                    if not self._stop_confirmed:
                        raise RuntimeError("previous head hold stop is unconfirmed")
                    self.device.head_check_available("head_servo")
                    self.device.head_servo_prepare(self._dry_run)
                    if self._process is None or not self._process.is_alive():
                        raise RuntimeError("control input receiver exited; stop and start again")
                    self._arm(resume_reason="explicit resume")
                elif action == "config":
                    if self._reserved:
                        raise RuntimeError("pause/stop and confirm hold before configuration")
                    if "dry_run" in args:
                        if type(args["dry_run"]) is not bool:
                            raise ValueError("dry_run must be a boolean")
                        if not args["dry_run"] and not LIVE_MOTION_VALIDATED:
                            raise RuntimeError(
                                "head_servo live motion (dry_run=false) is unavailable until Panther "
                                "controller/feedback latency and low-speed stop behavior are measured on hardware"
                            )
                        self._dry_run = args["dry_run"]
                elif action != "info":
                    return {"state": "error", "error": "unknown action"}
                return self.info()
        except Exception as exc:
            return {"state": "error", "error": str(exc), "stop_confirmed": self._stop_confirmed}

    def _arm(self, resume_reason=None):
        self._arm_time = time.monotonic()
        self._sink = ControlSink(
            self._descriptor,
            self._apply,
            on_watchdog=lambda: self._hold("watchdog hold", emit=True),
            on_abort=lambda: self._hold("watchdog stand-down", emit=True),
            clock=lambda: time.monotonic() * 1000,
            wall_clock=lambda: time.time() * 1000,
            max_ttl_ms=MAX_TTL_MS,
            future_tolerance_ms=FUTURE_TOLERANCE_MS,
            require_observation=True,
            min_stamp_ms=time.time() * 1000,
            require_live_lease=True,
        )
        self._resume_reason = resume_reason
        self._sink.rebase(ZERO)
        self._paused = False
        self._reserved = True
        self._pending = None
        self._values = ZERO
        self._target = None
        self._last_integrate = 0.0
        self._lease_until = 0.0
        self._hold_count = 0
        self._stop_confirmed = False
        self._error = ""
        self._stopped.clear()

    def _start(self, args):
        topic = args.get("input_topic") or INPUT_TOPIC
        if (not isinstance(topic, str)
                or not re.fullmatch(r"/[A-Za-z_][A-Za-z0-9_/]*", topic)
                or "//" in topic or topic.endswith("/")):
            raise ValueError("input_topic must be an absolute ROS topic")
        with self._lock:
            if self._running:
                if topic != self._input:
                    raise RuntimeError("stop before changing the input topic")
                if self._paused:
                    raise RuntimeError("head_servo is paused; use resume")
                return {**self.info(), "state": "ready"}
            if self._reserved:
                raise RuntimeError("previous stop is unconfirmed")
            self.device.head_check_available("head_servo")
            self.device.head_servo_prepare(self._dry_run)
            self._arm()
            self._running = True
            self._input = topic
            self._inbox = self._ctx.Queue(maxsize=1)
            self._closing = self._ctx.Event()
            ready = self._ctx.Event()
            self._process = self._ctx.Process(
                target=_receive,
                args=(
                    topic,
                    int(os.environ.get("AGENT_CORE_ROS_DOMAIN_ID", "42")),
                    "/opt/phanthy-motus/dds-local.xml",
                    self._inbox,
                    ready,
                    self._closing,
                    "panther_head_servo_input",
                ),
                daemon=True,
            )
            self._thread_end.clear()
            self._thread = threading.Thread(
                target=self._loop, daemon=True, name="panther_head_servo"
            )
            try:
                self._process.start()
                self._thread.start()
            except Exception:
                self._running = False
                self._paused = True
                self._reserved = False
                self._closing.set()
                self._stopped.set()
                if self._process.pid is not None and self._process.is_alive():
                    self._process.terminate()
                    self._process.join(timeout=2)
                raise
        if not ready.wait(8) or not self._process.is_alive():
            self._halt(stop=True)
            raise RuntimeError("control input receiver did not start")
        return {**self.info(), "state": "ready"}

    def _halt(self, stop=False):
        with self._lock:
            self._paused = True
            self._pending = None
            was_reserved = self._reserved
            self._hold("explicit stop" if stop else "explicit pause", emit=was_reserved)
            if stop:
                self._running = False
                if self._closing is not None:
                    self._closing.set()
            process = self._process if stop else None
            thread = self._thread if stop else None
        self._stopped.wait(1.0)
        if stop:
            # Always end the servo thread on stop, even if hold confirmation failed,
            # so no background loop outlives the stopped card while _reserved remains True.
            self._thread_end.set()
        if process is not None:
            process.join(timeout=2)
            if process.is_alive():
                process.terminate()
                process.join(timeout=2)
        if thread is not None and thread is not threading.current_thread():
            thread.join(timeout=2)
        if stop:
            with self._lock:
                if thread is not None and not thread.is_alive():
                    self._thread = None
                if process is not None:
                    self._process = None
                    if self._inbox is not None:
                        self._inbox.close()
                        self._inbox = None
        with self._lock:
            return self.info()

    def pause_for_explicit_command(self, *, require_confirmed: bool = True) -> dict:
        if self._reserved:
            self._paused = True
            self._hold("explicit head command", emit=False)
            for _ in range(HOLD_CONFIRM_REPETITIONS):
                self._emit_hold()
                if self._stop_confirmed:
                    break
                time.sleep(0.05)
            if require_confirmed and not self._stop_confirmed:
                raise RuntimeError("head_servo hold is unconfirmed; explicit head motion refused")
        return {
            "reserved": self._reserved,
            "stop_confirmed": self._stop_confirmed,
            "error": self._error,
        }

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
            dt = 1.0 / self._expected_hz
        else:
            base_yaw, base_pitch = self._target
            dt = min(MAX_INTEGRATION_S, max(0.0, now - self._last_integrate))
        # Panther verified mapping: wz (+left) -> joint_head0, wy (+down) -> joint_head1.
        cand_yaw = base_yaw + values[5] * dt
        cand_pitch = base_pitch + values[4] * dt
        cand_yaw = _clamp(cand_yaw, meas_yaw - self._max_lead_rad, meas_yaw + self._max_lead_rad)
        cand_pitch = _clamp(
            cand_pitch, meas_pitch - self._max_lead_rad, meas_pitch + self._max_lead_rad
        )
        cand_yaw = _clamp(cand_yaw, yaw_lim[0], yaw_lim[1])
        cand_pitch = _clamp(cand_pitch, pitch_lim[0], pitch_lim[1])
        if not self._dry_run:
            matched = self.device.head_servo_publish(
                cand_yaw, cand_pitch, moving=True, max_age_s=FEEDBACK_MAX_AGE_S
            )
            if not matched:
                raise RuntimeError("nonzero head stream output has no matched subscriber")
        self._target = (cand_yaw, cand_pitch)
        self._last_integrate = now
        self._last_publish = now

    def _apply(self, values, _gripper=None):
        values = tuple(values)
        now = time.monotonic()
        if any(values):
            self._integrate_and_publish(values, now)
            self._values = values
            self._last_apply = now
            self._hold_count = 0
            self._stop_confirmed = False
            self._applied += 1
            if self._resume_reason:
                reason, self._resume_reason = self._resume_reason, None
                if self._last_apply - self._last_resume_log >= RESUME_LOG_INTERVAL_S:
                    self._last_resume_log = self._last_apply
                    print(
                        f"[head_servo] nonzero control resumed after {reason} "
                        f"(dry_run={self._dry_run})",
                        flush=True,
                    )
        else:
            self._values = ZERO
            self._target = None
            self._lease_until = 0.0
            self._last_apply = now
            self._applied += 1
            self._emit_hold()

    def _hold(self, resume_reason=None, *, emit=False):
        if resume_reason:
            self._resume_reason = resume_reason
        self._values = ZERO
        self._target = None
        self._lease_until = 0.0
        self._holds += 1
        if self._sink is not None:
            self._sink.rebase(ZERO)
        if emit:
            self._emit_hold()

    def _emit_hold(self):
        try:
            if self._dry_run:
                matched = True
                try:
                    (meas_yaw, meas_pitch), (yaw_lim, pitch_lim), stale = self.device.head_servo_state(
                        dry_run=True, max_age_s=FEEDBACK_MAX_AGE_S
                    )
                    self._measured_stale = stale
                    hold_pose = (
                        _clamp(meas_yaw, yaw_lim[0], yaw_lim[1]),
                        _clamp(meas_pitch, pitch_lim[0], pitch_lim[1]),
                    )
                    if not stale:
                        self._last_safe_hold = hold_pose
                    self._target = hold_pose
                except Exception:
                    pass
            else:
                try:
                    (meas_yaw, meas_pitch), (yaw_lim, pitch_lim), _stale = self.device.head_servo_state(
                        dry_run=False, max_age_s=FEEDBACK_MAX_AGE_S
                    )
                    self._measured_stale = False
                except Exception as state_exc:
                    # Feedback is stale or unavailable: still pull the head controller
                    # off any prior forward lead target by publishing the last verified
                    # measured safe pose, while keeping stop_confirmed=False and surfacing
                    # the feedback error visibly.
                    self._measured_stale = True
                    self._hold_count = 0
                    self._stop_confirmed = False
                    self._error = str(state_exc)
                    if self._last_safe_hold is not None:
                        fallback_yaw, fallback_pitch = self._last_safe_hold
                        self.device.head_servo_publish(
                            fallback_yaw, fallback_pitch, moving=False, max_age_s=FEEDBACK_MAX_AGE_S
                        )
                        self._target = self._last_safe_hold
                        self._last_publish = time.monotonic()
                    return
                hold_yaw = _clamp(meas_yaw, yaw_lim[0], yaw_lim[1])
                hold_pitch = _clamp(meas_pitch, pitch_lim[0], pitch_lim[1])
                self._last_safe_hold = (hold_yaw, hold_pitch)
                matched = self.device.head_servo_publish(
                    hold_yaw, hold_pitch, moving=False, max_age_s=FEEDBACK_MAX_AGE_S
                )
                if matched:
                    self._target = (hold_yaw, hold_pitch)
            self._hold_count = self._hold_count + 1 if matched else 0
            if not matched:
                self._stop_confirmed = False
            self._last_publish = time.monotonic()
            if self._hold_count >= HOLD_CONFIRM_REPETITIONS:
                self._stop_confirmed = True
                if self._paused or not self._running:
                    self._reserved = False
                    self._stopped.set()
        except Exception as exc:
            self._hold_count = 0
            self._stop_confirmed = False
            self._error = str(exc)

    def _accept(self, command, received):
        try:
            if received < self._arm_time:
                raise ValueError("command arrived before the current start/resume")
            values = command.get("values") if isinstance(command, dict) else None
            if (isinstance(values, (list, tuple)) and len(values) == 6
                    and any(values[i] != 0 for i in (0, 1, 2, 3))):
                raise ValueError("vx, vy, vz and wx are unsupported and must be zero")
            outcome = self._sink.submit(command)
            self._last_command = {"verdict": outcome.verdict.value, "reason": outcome.reason}
            if outcome.applied:
                self._lease_until = outcome.expires_at_ms / 1000.0 if any(self._values) else 0.0
            else:
                self._rejected += 1
        except (ValueError, TypeError) as exc:
            self._rejected += 1
            self._last_command = {"verdict": Verdict.REJECTED.value, "reason": str(exc)}

    def _step(self):
        with self._lock:
            now = time.monotonic()
            if self._running and not self._paused:
                if self._process is not None and not self._process.is_alive():
                    self._error = "control input receiver exited"
                    self._paused = True
                    self._hold("receiver exited", emit=True)
                else:
                    if any(self._values) and now >= self._lease_until:
                        self._hold("command expiry", emit=True)
                    if self._inbox is not None:
                        try:
                            self._pending = self._inbox.get_nowait()
                        except queue.Empty:
                            pass
                    if self._pending is not None:
                        cmd, received = self._pending
                        explicit_zero = isinstance(cmd, dict) and cmd.get("values") == list(ZERO)
                        if explicit_zero or now - self._last_apply + 1e-9 >= 1.0 / self._expected_hz:
                            self._pending = None
                            self._accept(cmd, received)
                    self._sink.tick()
            now = time.monotonic()
            if self._reserved and now - self._last_publish >= 1.0 / MAX_HZ:
                if self._running and not self._paused and self._lease_until > now and any(self._values):
                    self._integrate_and_publish(self._values, now)
                else:
                    if any(self._values):
                        self._hold("command expiry", emit=False)
                    self._emit_hold()

    def _loop(self):
        while not self._thread_end.wait(0.01):
            try:
                self._step()
            except Exception as exc:
                with self._lock:
                    self._error = str(exc)
                    self._paused = True
                    self._hold("runtime error", emit=True)
            with self._lock:
                if not self._running and not self._reserved:
                    return

    def info(self):
        with self._lock:
            if self._reserved and self._paused and not self._stop_confirmed:
                state = "stop_unconfirmed"
            elif not self._running:
                state = "idle"
            elif self._paused:
                state = "paused"
            elif self._lease_until > time.monotonic() and any(self._values):
                state = "running"
            else:
                state = "ready"
            target_deg = (
                [round(math.degrees(self._target[0]), 2), round(math.degrees(self._target[1]), 2)]
                if self._target is not None else None
            )
            return {
                "state": state,
                "input_topic": self._input,
                "dry_run": self._dry_run,
                "max_lead_deg": round(math.degrees(self._max_lead_rad), 2),
                "target_deg": target_deg,
                "measured_stale": self._measured_stale,
                "reserved": self._reserved,
                "stop_confirmed": self._stop_confirmed,
                "error": self._error,
                "applied": self._applied,
                "holds": self._holds,
                "rejected": self._rejected,
                "last_command": self._last_command,
                "sink": self._sink.stats() if self._sink else None,
                "control_interface": copy.deepcopy(self._raw),
            }
