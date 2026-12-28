"""Closed-loop relative displacement and heading control card for Unitree Go1.

Reuses Go1's existing HIGHLEVEL UDP velocity control (`move` / `stop_move`) and
`HighState` telemetry (`position`, `velocity`, `yaw_speed`, `imu.rpy_rad`) via
the shared `client` (`SdkProxy` / `Go1HighSdkClient`).

Execution model:
- Targets `(x, y, angle, direction)` are defined in the robot's starting body
  frame (`+x` forward, `+y` left, `left` = positive counterclockwise yaw).
- Translation and rotation are strictly decoupled: never command linear and
  angular velocity together.
- For goals with translation: translate to `(x, y)`, command stop and confirm
  standstill over fresh advancing samples, then rotate to the final heading (and
  re-correct position drift if needed, up to bounded passes).
- For pure turns: rotate in place, settle, and correct any position drift beyond
  tolerance.
- Local safety checks abort and stop on missing/stale telemetry, non-standing
  `HighState.mode`, body tilt, odometry jumps/resets, overspeed, stall, or
  deadline expiration, and report terminal completion via ACP.
"""

from __future__ import annotations

from collections import deque
import json
import math
import os
from pathlib import Path
import ssl
import threading
import time
import urllib.parse
import urllib.request
from uuid import uuid4


CARD_LOCO_RELATIVE_MOVE = "loco_relative_move"

# Go1 HighState.mode values permitted to start / continue closed-loop motion:
#   0 = idle (Go1 default planted stand in HIGHLEVEL),
#   1 = force_stand, 2 = walk, 6 = stand_up.
# Modes 5 (stand_down), 7 (damp), 8 (recovery), 10 (jump_yaw), 11 (straight_hand)
# are rejected.
ADMITTED_MODES = frozenset({0, 1, 2, 6})

_TROT_GAIT = 1
_AGENT_CORE_URL = os.environ.get("AGENT_CORE_URL", "https://localhost:15678")


def wrap(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def acp_notify(action_id: str, status: str, result: dict,
               tool: str = CARD_LOCO_RELATIVE_MOVE) -> None:
    """POST terminal ACP completion event to Agent Core."""
    url = os.environ.get("AGENT_CORE_URL", _AGENT_CORE_URL).rstrip("/")
    ctx = ssl.create_default_context()
    parsed = urllib.parse.urlsplit(url)
    if parsed.scheme == "https" and parsed.hostname in ("localhost", "127.0.0.1", "::1"):
        ctx.check_hostname = False
        ctx.verify_mode = ssl.CERT_NONE
    payload = json.dumps({
        "action_id": action_id,
        "status": status,
        "result": result,
        "tool": tool,
        "ts": time.time(),
    }).encode("utf-8")
    try:
        req = urllib.request.Request(
            f"{url}/api/acp/complete",
            data=payload,
            headers={"Content-Type": "application/json"},
            method="POST",
        )
        with urllib.request.urlopen(req, timeout=5, context=ctx) as resp:
            print(f"[loco_relative_move] ACP notify {action_id} ({status}) -> {resp.status}",
                  flush=True)
    except Exception as exc:  # noqa: BLE001
        print(f"[loco_relative_move] ACP notify FAILED for {action_id}: "
              f"{type(exc).__name__}: {exc}", flush=True)


class SafetyViolation(RuntimeError):
    def __init__(self, reason: str, message: str, details: dict | None = None):
        super().__init__(message)
        self.reason = reason
        self.details = dict(details or {})


class MotionTrace:
    """Bounded rolling preview plus full diagnostic history on error."""

    def __init__(self, initial: dict, target: dict, settings: dict):
        self.started = time.monotonic()
        self.wall_time = time.time()
        self.records: deque = deque(maxlen=400)
        self.total = 0
        self.all_records: list = []
        self.initial = dict(initial)
        self.target = dict(target)
        self.settings = dict(settings)

    def add(self, event: str, **fields) -> dict:
        now = time.monotonic()
        record = {"event": event, "elapsed_s": round(now - self.started, 4), **fields}
        self.records.append(record)
        self.all_records.append(record)
        self.total += 1
        return record

    def export(self, full: bool = False) -> dict:
        def clean(value):
            if isinstance(value, float) and not math.isfinite(value):
                return None
            if isinstance(value, dict):
                return {k: clean(v) for k, v in value.items()}
            if isinstance(value, (list, tuple, deque)):
                return [clean(v) for v in value]
            return value

        return clean({
            "version": 1,
            "started_unix_s": self.wall_time,
            "started_monotonic_s": self.started,
            "time_basis": "udp_receive_monotonic",
            "initial": self.initial,
            "requested_target": self.target,
            "settings": self.settings,
            "record_count": self.total,
            "dropped_records": 0 if full else max(0, self.total - len(self.records)),
            "records": self.all_records if full else list(self.records),
        })


class MotionSafety:
    """Latched per-job safety monitor driven by fresh sensor timestamps."""

    DEFAULTS = {
        "feedback_timeout_s": 0.5,
        "tilt_threshold_deg": 25.0,
        "tilt_stop_deg": 35.0,
        "tilt_hold_s": 0.15,
        "speed_factor": 1.6,
        "speed_margin_m_s": 0.15,
        "yaw_margin_rad_s": 0.25,
        "overspeed_hold_s": 0.2,
        "position_jump_slack_m": 0.15,
        "angle_jump_slack_deg": 12.0,
    }

    def __init__(self, speed: float, yaw_speed: float, config: dict | None = None):
        self.config = {**self.DEFAULTS, **(config or {})}
        for key, value in list(self.config.items()):
            if (key not in self.DEFAULTS
                    or isinstance(value, bool)
                    or not isinstance(value, (int, float))
                    or not math.isfinite(float(value))
                    or float(value) <= 0.0):
                raise ValueError(f"Invalid motion safety setting: {key}")
            self.config[key] = float(value)
        if self.config["tilt_stop_deg"] < self.config["tilt_threshold_deg"]:
            raise ValueError("tilt_stop_deg must not be below tilt_threshold_deg")
        self.speed_limit = speed * self.config["speed_factor"] + self.config["speed_margin_m_s"]
        self.angular_limit = yaw_speed * self.config["speed_factor"] + self.config["yaw_margin_rad_s"]
        self.previous: dict | None = None
        self.since: dict[str, float] = {}
        self.last_stamp: dict[str, float] = {}
        self.violation: SafetyViolation | None = None

    def _fail(self, reason: str, message: str, details: dict | None = None) -> None:
        self.violation = SafetyViolation(reason, message, details)
        raise self.violation

    def _sustained(self, name: str, exceeded: bool, stamp: float, duration: float) -> None:
        if self.last_stamp.get(name) == stamp:
            return
        self.last_stamp[name] = stamp
        if not exceeded:
            self.since.pop(name, None)
        else:
            start = self.since.setdefault(name, stamp)
            if stamp - start >= duration - 1e-9:
                self._fail(name, f"{name} persisted for {stamp - start:.3f}s")

    def check(self, pose: dict, now: float) -> None:
        if self.violation is not None:
            raise self.violation
        c = self.config
        required = ("x", "y", "yaw", "roll", "pitch", "speed",
                    "yaw_rate", "angular_speed", "odom_stamp")
        if any(k not in pose or isinstance(pose[k], bool) or not math.isfinite(pose[k])
               for k in required):
            self._fail("feedback_invalid", "Missing or nonfinite safety feedback")
        if now - pose["odom_stamp"] < -1e-6:
            self._fail("feedback_invalid", "Feedback timestamp is in the future")
        if now - pose["odom_stamp"] > c["feedback_timeout_s"]:
            self._fail("feedback_stale",
                       f"HighState feedback is stale ({now - pose['odom_stamp']:.3f}s)")
        tilt_deg = math.degrees(max(abs(pose["roll"]), abs(pose["pitch"])))
        if tilt_deg >= c["tilt_stop_deg"]:
            self._fail("tilt", f"Severe body tilt: {tilt_deg:.1f} deg")
        prev = self.previous
        if prev is not None:
            if pose.get("odom_generation", 0) != prev.get("odom_generation", 0):
                self._fail("odom_reset",
                           "Odometry reference reinitialized during active motion")
            dt = pose["odom_stamp"] - prev["odom_stamp"]
            if dt < -1e-9:
                self._fail("feedback_invalid", "Feedback timestamps moved backwards")
            dt = max(0.0, dt)
            step_dist = math.hypot(pose["x"] - prev["x"], pose["y"] - prev["y"])
            if step_dist > self.speed_limit * dt + c["position_jump_slack_m"]:
                self._fail("position_jump",
                           f"Odometry position jumped {step_dist:.3f}m in {dt:.3f}s")
            yaw_delta = abs(pose["yaw"] - prev["yaw"])
            max_yaw_delta = self.angular_limit * dt + math.radians(c["angle_jump_slack_deg"])
            if yaw_delta > max_yaw_delta:
                self._fail("attitude_jump",
                           "Odometry heading changed beyond sample-time limit",
                           {"odom_heading_jump": {
                               "previous_raw_yaw_deg": (math.degrees(prev["raw_yaw"])
                                                        if "raw_yaw" in prev else None),
                               "current_raw_yaw_deg": (math.degrees(pose["raw_yaw"])
                                                       if "raw_yaw" in pose else None),
                               "previous_unwrapped_yaw_deg": math.degrees(prev["yaw"]),
                               "current_unwrapped_yaw_deg": math.degrees(pose["yaw"]),
                               "sample_interval_s": dt,
                               "actual_change_deg": math.degrees(yaw_delta),
                               "allowed_change_deg": math.degrees(max_yaw_delta),
                               "yaw_speed_rad_s": pose["yaw_rate"],
                           }})
            rp_delta = max(abs(pose["roll"] - prev["roll"]),
                           abs(pose["pitch"] - prev["pitch"]))
            if rp_delta > max_yaw_delta:
                self._fail("attitude_jump",
                           "Body roll/pitch changed beyond sample-time limit")
        self.previous = dict(pose)
        self._sustained("tilt", tilt_deg >= c["tilt_threshold_deg"],
                        pose["odom_stamp"], c["tilt_hold_s"])
        self._sustained("linear_overspeed", pose["speed"] > self.speed_limit,
                        pose["odom_stamp"], c["overspeed_hold_s"])
        self._sustained("angular_overspeed", pose["angular_speed"] > self.angular_limit,
                        pose["odom_stamp"], c["overspeed_hold_s"])


class Go1PoseTracker:
    """Extracts, validates, and unwraps planar pose feedback from Go1 `snapshot()`."""

    def __init__(self, client, *, clock=time.monotonic, timeout: float = 0.5,
                 distance_scale: float = 1.0):
        if (isinstance(distance_scale, bool)
                or not isinstance(distance_scale, (int, float))
                or not math.isfinite(float(distance_scale))
                or float(distance_scale) <= 0.0):
            raise ValueError("distance_scale must be a finite positive number")
        self._client = client
        self._clock = clock
        self._timeout = float(timeout)
        self._distance_scale = float(distance_scale)
        self._lock = threading.Lock()
        self._last_yaw: float | None = None
        self._unwrapped = 0.0
        self._last_stamp: float | None = None
        self._last_seq: int | None = None
        self.odom_generation = 0

    def _reset_locked(self) -> None:
        self._last_yaw = None
        self._unwrapped = 0.0
        self._last_stamp = None
        self._last_seq = None
        self.odom_generation += 1

    def read_pose(self) -> tuple[dict, dict]:
        """Return `(pose, raw_snapshot)` or raise `SafetyViolation`."""
        snap = self._client.snapshot() if self._client is not None else {"fresh": False}
        now = self._clock()
        if not isinstance(snap, dict) or snap.get("fresh") is not True:
            raise SafetyViolation(
                "feedback_missing",
                "No fresh Go1 HighState telemetry (sport channel not acquired or STUB mode)",
            )
        stamp = snap.get("received_monotonic_s")
        if (isinstance(stamp, bool)
                or not isinstance(stamp, (int, float))
                or not math.isfinite(float(stamp))
                or float(stamp) <= 0.0):
            raise SafetyViolation(
                "feedback_invalid",
                "HighState snapshot lacks a valid UDP receive timestamp",
            )
        stamp = float(stamp)
        if now - stamp < -1e-6:
            raise SafetyViolation("feedback_invalid", "Feedback timestamp is in the future")
        if now - stamp > self._timeout:
            raise SafetyViolation(
                "feedback_stale",
                f"HighState telemetry is stale ({now - stamp:.3f}s > {self._timeout:.3f}s)",
            )

        imu = snap.get("imu")
        pos = snap.get("position")
        vel = snap.get("velocity")
        yaw_rate_raw = snap.get("yaw_speed")
        if not isinstance(imu, dict) or not isinstance(pos, (list, tuple)) or not isinstance(vel, (list, tuple)):
            with self._lock:
                self._reset_locked()
            raise SafetyViolation("feedback_invalid", "HighState is missing position/velocity/imu")

        quat = imu.get("quaternion_wxyz")
        if quat is not None:
            try:
                q_vals = [float(v) for v in list(quat)[:4]]
                if len(q_vals) < 4 or not all(math.isfinite(v) for v in q_vals):
                    raise ValueError("invalid quaternion")
                q_norm = math.hypot(*q_vals)
                if not 0.5 <= q_norm <= 1.5:
                    raise ValueError(f"quaternion norm {q_norm:.3f} out of range")
            except (TypeError, ValueError) as exc:
                with self._lock:
                    self._reset_locked()
                raise SafetyViolation(
                    "feedback_invalid",
                    f"HighState IMU quaternion invalid ({exc}); sport telemetry not live",
                ) from exc

        try:
            rpy = imu["rpy_rad"]
            x = float(pos[0]) * self._distance_scale
            y = float(pos[1]) * self._distance_scale
            vx = float(vel[0]) * self._distance_scale
            vy = float(vel[1]) * self._distance_scale
            roll, pitch, raw_yaw = float(rpy[0]), float(rpy[1]), float(rpy[2])
            yaw_rate = float(yaw_rate_raw)
            if not all(math.isfinite(v) for v in (x, y, vx, vy, roll, pitch, raw_yaw, yaw_rate)):
                raise ValueError("nonfinite odometry scalar")
        except (KeyError, IndexError, TypeError, ValueError) as exc:
            with self._lock:
                self._reset_locked()
            raise SafetyViolation("feedback_invalid", f"Malformed HighState odometry: {exc}") from exc

        seq = snap.get("recv_seq")
        seq_int = int(seq) if isinstance(seq, int) and not isinstance(seq, bool) else None

        with self._lock:
            if self._last_stamp is not None:
                if stamp < self._last_stamp - 1e-9:
                    self._reset_locked()
                    raise SafetyViolation("feedback_invalid", "Feedback timestamps moved backwards")
                if stamp - self._last_stamp > self._timeout:
                    self._reset_locked()
            is_new_packet = (
                self._last_yaw is None
                or (seq_int is not None and seq_int != self._last_seq)
                or (seq_int is None and (self._last_stamp is None or stamp > self._last_stamp))
            )
            if self._last_yaw is None:
                self._unwrapped = raw_yaw
            elif is_new_packet:
                self._unwrapped += wrap(raw_yaw - self._last_yaw)
            self._last_yaw = raw_yaw
            self._last_stamp = stamp
            self._last_seq = seq_int
            unwrapped = self._unwrapped
            gen = self.odom_generation

        pose = {
            "x": x,
            "y": y,
            "vx": vx,
            "vy": vy,
            "speed": math.hypot(vx, vy),
            "odom_yaw": raw_yaw,
            "yaw": unwrapped,
            "raw_yaw": raw_yaw,
            "roll": roll,
            "pitch": pitch,
            "yaw_rate": yaw_rate,
            "angular_speed": abs(yaw_rate),
            "odom_stamp": stamp,
            "recv_seq": seq_int,
            "odom_generation": gen,
            "mode": snap.get("mode"),
            "mode_name": snap.get("mode_name", "unknown"),
        }
        return pose, snap


class RelativeController:
    """Two-stage decoupled planar pose controller (translate -> settle -> rotate -> settle)."""

    DEFAULT_POSITION_TOLERANCE = 0.08
    DEFAULT_ANGLE_TOLERANCE_DEG = 5.0
    DEFAULT_SETTLE_SECONDS = 0.5
    DEFAULT_STOP_SPEED = 0.05
    DEFAULT_STOP_YAW_RATE = 0.05
    DEFAULT_STALL_SECONDS = 10.0
    MAX_CORRECTIONS = 3

    def __init__(
        self,
        initial: dict,
        target: dict,
        speed: float,
        yaw_speed: float,
        now: float,
        *,
        min_speed: float = 0.18,
        min_yaw_speed: float = 0.25,
        position_tolerance: float = DEFAULT_POSITION_TOLERANCE,
        angle_tolerance_rad: float = math.radians(DEFAULT_ANGLE_TOLERANCE_DEG),
        settle_seconds: float = DEFAULT_SETTLE_SECONDS,
        stop_speed: float = DEFAULT_STOP_SPEED,
        stop_yaw_rate: float = DEFAULT_STOP_YAW_RATE,
        stall_seconds: float = DEFAULT_STALL_SECONDS,
        allow_lateral: bool = True,
    ):
        if not math.isfinite(min_speed) or not 0 < min_speed <= speed:
            raise ValueError("min_translation_speed must be in (0, translation_speed]")
        if not math.isfinite(min_yaw_speed) or not 0 < min_yaw_speed <= yaw_speed:
            raise ValueError("min_rotation_speed must be in (0, rotation_speed]")
        if not math.isfinite(position_tolerance) or position_tolerance <= 0:
            raise ValueError("position_tolerance_m must be positive")
        if not math.isfinite(angle_tolerance_rad) or angle_tolerance_rad <= 0:
            raise ValueError("angle_tolerance_deg must be positive")

        self.position_tolerance = float(position_tolerance)
        self.angle_tolerance = float(angle_tolerance_rad)
        self.settle_seconds = float(settle_seconds)
        self.stop_speed = float(stop_speed)
        self.stop_yaw_rate = float(stop_yaw_rate)
        self.stall_seconds = float(stall_seconds)

        self.allow_lateral = allow_lateral
        self.initial = dict(initial)
        c, s = math.cos(initial["odom_yaw"]), math.sin(initial["odom_yaw"])
        self.x = initial["x"] + c * target["x"] - s * target["y"]
        self.y = initial["y"] + s * target["x"] + c * target["y"]
        self.yaw = initial["yaw"] + target["yaw"]
        self.requested_turn = target["yaw"]
        self.speed = float(speed)
        self.yaw_speed = float(yaw_speed)
        self.min_speed = float(min_speed)
        self.min_yaw_speed = float(min_yaw_speed)

        has_translation = target["x"] != 0.0 or target["y"] != 0.0
        self.pure_turn = not has_translation and target["yaw"] != 0.0
        self.final_turn_started = not has_translation
        self.phase = "rotate" if (not has_translation and target["yaw"] != 0.0) else "translate"
        self.corrections = 0
        self.settle_since: float | None = None
        self.best = float("inf")
        self.progress_time = now
        self.error: dict = {}

    def update_error(self, pose: dict) -> tuple[float, float, float, float]:
        ex, ey = self.x - pose["x"], self.y - pose["y"]
        heading_target = self.yaw if self.final_turn_started else self.initial["yaw"]
        ea = wrap(heading_target - pose["yaw"])
        # Preserve requested direction around the 180-degree wrap tie.
        if (abs(abs(self.requested_turn) - math.pi) < 1e-9
                and abs(abs(ea) - math.pi) <= self.angle_tolerance
                and ea * self.requested_turn < 0):
            ea = math.copysign(2.0 * math.pi - abs(ea), self.requested_turn)
        distance = math.hypot(ex, ey)
        self.error = {
            "position_error_m": distance,
            "angle_error_deg": math.degrees(wrap(self.yaw - pose["yaw"])),
            "heading_error_deg": math.degrees(ea),
            "phase": self.phase,
            "corrections": self.corrections,
        }
        return ex, ey, ea, distance

    def step(self, pose: dict, now: float) -> tuple[tuple[float, float, float], bool]:
        ex, ey, ea, distance = self.update_error(pose)
        if self.phase == "rotate":
            settling_error = None
            if abs(ea) <= self.angle_tolerance:
                settling_error = (
                    "Rotation settling timed out: angle within tolerance, "
                    f"speed={pose['speed']:.3f} m/s, "
                    f"angular_speed={pose['angular_speed']:.3f} rad/s"
                )
            self._progress(0.2 * abs(ea), now, settling_error)
            if abs(ea) <= self.angle_tolerance:
                if self._settled(pose):
                    if distance <= self.position_tolerance:
                        return (0.0, 0.0, 0.0), True
                    if (not self.allow_lateral and self.pure_turn
                            or self.corrections >= self.MAX_CORRECTIONS):
                        raise SafetyViolation(
                            "position_residual",
                            f"Position drift {distance:.3f}m remained outside "
                            f"{self.position_tolerance:.3f}m after {self.corrections} corrections",
                            {"position_error_m": round(distance, 4)},
                        )
                    self.corrections += 1
                    self._transition("translate", now)
                return (0.0, 0.0, 0.0), False
            self.settle_since = None
            rot = math.copysign(
                min(self.yaw_speed, max(self.min_yaw_speed, 1.2 * abs(ea))),
                ea,
            )
            return (0.0, 0.0, rot), False

        # Translate phase
        settling_error = None
        if distance <= self.position_tolerance:
            settling_error = (
                "Translation settling timed out: position within tolerance, "
                f"speed={pose['speed']:.3f} m/s, "
                f"angular_speed={pose['angular_speed']:.3f} rad/s"
            )
        self._progress(distance, now, settling_error)
        if distance <= self.position_tolerance:
            settled = self._settled(pose)
            if settled and (not self.final_turn_started or abs(ea) > self.angle_tolerance):
                if self.final_turn_started:
                    if self.corrections >= self.MAX_CORRECTIONS:
                        raise SafetyViolation(
                            "heading_residual",
                            f"Heading error {math.degrees(abs(ea)):.2f} deg remained outside "
                            f"{math.degrees(self.angle_tolerance):.1f} deg after {self.corrections} corrections",
                            {"angle_error_deg": round(math.degrees(ea), 3)},
                        )
                    self.corrections += 1
                self.final_turn_started = True
                self._transition("rotate", now)
                return (0.0, 0.0, 0.0), False
            return (0.0, 0.0, 0.0), settled

        self.settle_since = None
        heading = self.initial["odom_yaw"] + (pose["yaw"] - self.initial["yaw"])
        c, s = math.cos(heading), math.sin(heading)
        errors = [c * ex + s * ey, -s * ex + c * ey]
        axis_deadband = self.position_tolerance / math.sqrt(2.0)
        if not self.allow_lateral:
            longitudinal = errors[0]
            if abs(longitudinal) <= axis_deadband:
                raise SafetyViolation(
                    "lateral_residual",
                    "Position remains outside tolerance with lateral correction disabled",
                    {"position_error_m": round(distance, 4),
                     "longitudinal_error_m": round(longitudinal, 4),
                     "lateral_error_m": round(errors[1], 4)},
                )
            speed = min(self.speed, max(self.min_speed, 0.8 * abs(longitudinal)))
            return (math.copysign(speed, longitudinal), 0.0, 0.0), False
        velocity = [0.0, 0.0]
        active = [i for i in range(2) if abs(errors[i]) > axis_deadband]
        if not active:
            active = [max(range(2), key=lambda i: abs(errors[i]))]
        if len(active) == 2 and self.speed < math.sqrt(2.0) * self.min_speed:
            active = [max(active, key=lambda i: abs(errors[i]))]
        magnitudes = [max(self.min_speed, 0.8 * abs(errors[i])) for i in active]
        base = len(active) * (self.min_speed ** 2)
        extra = sum(val ** 2 - self.min_speed ** 2 for val in magnitudes)
        scale = min(1.0, max(0.0, self.speed ** 2 - base) / extra) if extra > 0 else 1.0
        for i, val in zip(active, magnitudes):
            bounded = math.sqrt(self.min_speed ** 2 + scale * (val ** 2 - self.min_speed ** 2))
            velocity[i] = math.copysign(bounded, errors[i])
        return (velocity[0], velocity[1], 0.0), False

    def _transition(self, phase: str, now: float) -> None:
        self.phase = phase
        self.error["phase"] = phase
        self.settle_since = None
        self.best = float("inf")
        self.progress_time = now

    def _progress(self, score: float, now: float, stalled_message: str | None = None) -> None:
        if score < self.best - 0.005:
            self.best = score
            self.progress_time = now
        if now - self.progress_time > self.stall_seconds:
            raise RuntimeError(stalled_message or f"No progress in {self.phase} phase")

    def _settled(self, pose: dict) -> bool:
        if pose["speed"] > self.stop_speed or pose["angular_speed"] > self.stop_yaw_rate:
            self.settle_since = None
            return False
        if self.settle_since is None:
            self.settle_since = pose["odom_stamp"]
        # Requires odom_stamp itself to advance across fresh UDP packets.
        return pose["odom_stamp"] - self.settle_since >= self.settle_seconds


class LocoRelativeMovePlugin:
    """Go1 closed-loop relative displacement and turn card."""

    PREFIX = CARD_LOCO_RELATIVE_MOVE
    TIMEOUT = 300
    MAX_MOTION_SECONDS = 120.0
    HANDOFF_TIMEOUT = 4.0
    CONTROL_PERIOD_S = 0.05  # 20 Hz closed-loop control, well inside 0.5 s SDK move watchdog

    #Safety reasons caused by goal convergence/progress limits rather than hardware/telemetry fault.
    # Goal residuals still fail the action, but do not block a new target after confirmed standstill.
    _NON_LATCHING_REASONS = frozenset({"position_residual", "heading_residual", "lateral_residual"})

    def __init__(
        self,
        plugin_config: dict | None,
        namespace: str,
        executor,
        client,
        *,
        notify=acp_notify,
        clock=time.monotonic,
        peer_plugins: list | None = None,
    ):
        del namespace, executor
        cfg = dict(plugin_config or {})
        self._client = client
        self._notify = notify
        self._clock = clock
        self._peers: list = list(peer_plugins or [])

        self.speed = float(cfg.get("translation_speed", 0.30))
        self.yaw_speed = float(cfg.get("rotation_speed", 0.50))
        self.min_speed = float(cfg.get("min_translation_speed", 0.18))
        self.min_yaw_speed = float(cfg.get("min_rotation_speed", 0.25))
        self.min_distance = float(cfg.get("min_distance_m", 0.15))
        self.max_distance = float(cfg.get("max_distance_m", 5.0))
        self.min_angle_deg = float(cfg.get("min_angle_deg", 10.0))
        self.max_angle_deg = float(cfg.get("max_angle_deg", 360.0))
        self.position_tolerance = float(
            cfg.get("position_tolerance_m", RelativeController.DEFAULT_POSITION_TOLERANCE)
        )
        self.angle_tolerance_deg = float(
            cfg.get("angle_tolerance_deg", RelativeController.DEFAULT_ANGLE_TOLERANCE_DEG)
        )
        self.settle_seconds = float(
            cfg.get("settle_seconds", RelativeController.DEFAULT_SETTLE_SECONDS)
        )
        self.stall_seconds = float(
            cfg.get("stall_seconds", RelativeController.DEFAULT_STALL_SECONDS)
        )
        self.distance_scale = float(cfg.get("distance_scale", 1.0))
        self.allow_lateral = bool(cfg.get("allow_lateral", True))
        self.diagnostics_dir = Path(cfg.get("diagnostics_dir", "/tmp/go1-relative-motion"))

        if not (math.isfinite(self.speed) and 0 < self.speed <= 1.0
                and math.isfinite(self.yaw_speed) and 0 < self.yaw_speed <= 2.0):
            raise ValueError("speeds must be finite: translation in (0, 1.0], rotation in (0, 2.0]")
        if not math.isfinite(self.min_speed) or not 0 < self.min_speed <= self.speed:
            raise ValueError("min_translation_speed must be in (0, translation_speed]")
        if not math.isfinite(self.min_yaw_speed) or not 0 < self.min_yaw_speed <= self.yaw_speed:
            raise ValueError("min_rotation_speed must be in (0, rotation_speed]")
        if not (math.isfinite(self.position_tolerance) and self.position_tolerance > 0):
            raise ValueError("position_tolerance_m must be positive")
        if not (math.isfinite(self.min_distance)
                and self.position_tolerance < self.min_distance <= self.max_distance <= 10.0):
            raise ValueError("min_distance_m must exceed position_tolerance_m and be <= max_distance_m")
        if not (math.isfinite(self.angle_tolerance_deg) and self.angle_tolerance_deg > 0):
            raise ValueError("angle_tolerance_deg must be positive")
        if not (math.isfinite(self.min_angle_deg)
                and self.angle_tolerance_deg < self.min_angle_deg <= self.max_angle_deg <= 360.0):
            raise ValueError("min_angle_deg must exceed angle_tolerance_deg and be <= max_angle_deg")

        self.safety_config = dict(cfg.get("safety") or {})
        MotionSafety(self.speed, self.yaw_speed, self.safety_config)
        self._feedback_timeout = float(
            self.safety_config.get("feedback_timeout_s",
                                   MotionSafety.DEFAULTS["feedback_timeout_s"])
        )
        self._tracker = Go1PoseTracker(
            self._client,
            clock=self._clock,
            timeout=self._feedback_timeout,
            distance_scale=self.distance_scale,
        )

        self.command_lock = threading.RLock()
        self.handoff_lock = threading.RLock()
        self.active: dict | None = None
        self.faulted = False
        self.closed = False
        self.last_result: dict | None = None

    @property
    def busy(self) -> bool:
        return self.active is not None

    def register_peers(self, peers: list) -> None:
        self._peers = [p for p in peers if p is not None and p is not self]

    def _busy_peer_name(self) -> str:
        for peer in self._peers:
            checker = getattr(peer, "is_busy", None)
            if callable(checker):
                try:
                    if checker():
                        tool_def = peer.get_tool() if hasattr(peer, "get_tool") else {}
                        return str(tool_def.get("name") or type(peer).__name__)
                except Exception:  # noqa: BLE001
                    continue
        return ""

    def get_tool(self) -> dict:
        props: dict = {
            "action": {
                "type": "string",
                "enum": ["move", "stop_move", "info"],
                "description": "Action to perform",
            },
            "x": {
                "type": "number",
                "title": "X 前后距离 (m)",
                "default": 0,
                "minimum": -self.max_distance,
                "maximum": self.max_distance,
                "description": (
                    f"起始机身坐标系前后相对距离（米，+前进 / -后退）。0 表示不前后移动；"
                    f"非 0 时绝对值须在 [{self.min_distance}, {self.max_distance}] 米之间。"
                ),
            },
            "y": {
                "type": "number",
                "title": "Y 横移距离 (m)",
                "default": 0,
                "minimum": -self.max_distance if self.allow_lateral else 0,
                "maximum": self.max_distance if self.allow_lateral else 0,
                "description": (
                    (
                        f"起始机身坐标系左右相对位移（米，+左移 / -右移）。0 表示不横移；"
                        f"非 0 时绝对值须在 [{self.min_distance}, {self.max_distance}] 米之间。"
                    )
                    if self.allow_lateral
                    else "当前配置已禁用横移（allow_lateral=false），仅允许传 0。"
                ),
            },
            "angle": {
                "type": "number",
                "title": "转向角度 (°)",
                "default": 0,
                "minimum": -self.max_angle_deg,
                "maximum": self.max_angle_deg,
                "description": (
                    f"相对起始朝向的目标转角（度）。0 表示保持原朝向；非 0 时绝对值须在 "
                    f"[{self.min_angle_deg:.0f}, {self.max_angle_deg:.0f}] 度之间。"
                    "正值配合 direction(left/right) 指定左/右转；也可不传 direction 直接用正负号（+左转 / -右转）。"
                ),
            },
            "direction": {
                "type": "string",
                "title": "转向方向",
                "enum": ["left", "right"],
                "default": "left",
                "description": "当 angle > 0 时指定转向方向：left 为左转(+vyaw)，right 为右转(-vyaw)。",
            },
        }
        return {
            "name": self.PREFIX,
            "type": "actuator",
            "multiInstance": False,
            "description": (
                "Go1 闭环相对位移与精确转向（HIGHLEVEL）。以接到指令时的机身位置和朝向为基准，"
                f"支持按米前进/后退/横移与按角度原地转向，基于 HighState 位置与 IMU 航向实时闭环修正，"
                f"到位（±{self.position_tolerance * 100:.0f}cm / ±{self.angle_tolerance_deg:.0f}°）"
                "且确认停稳后通过 ACP 返回结果；支持 stop_move 主动取消及反馈超时/倾角/跳变自动保护停机。"
            ),
            "inputSchema": {
                "type": "object",
                "required": ["action"],
                "properties": props,
                "x-action-params": {
                    "move": {
                        "params": ["x", "y", "angle", "direction"],
                        "description": (
                            "执行相对位移与转向：先平移到位并停稳，再原地转向到目标朝向（纯转向直接原地转），"
                            "单次最长执行 120 秒。"
                        ),
                    },
                    "stop_move": {
                        "params": [],
                        "description": "立即取消当前相对移动并确认停稳。",
                    },
                    "info": {
                        "params": [],
                        "description": "查看卡片状态、反馈新鲜度、配置参数与最近一次执行结果。",
                    },
                },
                "x-resource": "base",
                "x-hooks": {
                    "on_interrupt_motion": {"action": "stop_move"},
                    "on_interrupt_all": {"action": "stop_move"},
                },
                "x-completion": {"actions": ["move"], "timeout": self.TIMEOUT},
            },
        }

    def plan(self, args: dict) -> dict:
        raw_x = args.get("x", 0)
        raw_y = args.get("y", 0)
        raw_angle = args.get("angle", 0)
        explicit_dir = "direction" in args and args.get("direction") is not None
        direction = args.get("direction", "left")

        for label, raw in (("x", raw_x), ("y", raw_y), ("angle", raw_angle)):
            if isinstance(raw, bool):
                raise ValueError(f"{label} must be a finite number")

        try:
            x = float(0 if raw_x is None else raw_x)
            y = float(0 if raw_y is None else raw_y)
            angle = float(0 if raw_angle is None else raw_angle)
        except (TypeError, ValueError, OverflowError):
            raise ValueError("x, y, and angle must be finite numbers") from None

        if not all(math.isfinite(v) for v in (x, y, angle)):
            raise ValueError("x, y, and angle must be finite")

        if y != 0.0 and not self.allow_lateral:
            raise ValueError("Lateral displacement y is disabled in current configuration")

        for axis, dist in (("x", x), ("y", y)):
            if dist != 0.0 and not (self.min_distance <= abs(dist) <= self.max_distance):
                raise ValueError(
                    f"{axis} must be 0 or have absolute value between "
                    f"{self.min_distance} and {self.max_distance} m"
                )

        if direction not in ("left", "right"):
            raise ValueError("direction must be 'left' or 'right'")

        if angle < 0.0 and explicit_dir and direction == "right":
            raise ValueError(
                "Ambiguous negative angle with direction='right'; "
                "pass a non-negative angle with direction='right', or omit direction"
            )

        if angle != 0.0 and not (self.min_angle_deg <= abs(angle) <= self.max_angle_deg):
            raise ValueError(
                f"angle must be 0 or have absolute value between "
                f"{self.min_angle_deg:g} and {self.max_angle_deg:g} degrees"
            )

        if angle == 0.0:
            yaw_rad = 0.0
        elif angle < 0.0:
            yaw_rad = math.radians(angle)
        else:
            yaw_rad = math.radians(angle) * (1.0 if direction == "left" else -1.0)

        return {
            "x": x,
            "y": y,
            "yaw": yaw_rad,
            "yaw_deg": round(math.degrees(yaw_rad), 3),
        }

    def start(self) -> None:
        pass

    def stop(self) -> None:
        with self.handoff_lock:
            self._shutdown()

    def shutdown(self) -> None:
        self.stop()

    def _shutdown(self) -> None:
        self.closed = True
        job = self.active
        if job is not None or self.faulted:
            self._cancel_and_stop()
        if job is not None:
            worker = job.get("worker")
            if worker is not None and worker is not threading.current_thread():
                worker.join(timeout=8.0)

    def dispatch(self, action: str, args: dict | None) -> dict | None:
        with self.handoff_lock:
            return self._dispatch(action, dict(args or {}))

    def _dispatch(self, action: str, args: dict) -> dict | None:
        if action == "start":
            return {"state": "ready"}
        if action == "info":
            return self._info()
        if action in ("stop", "stop_move"):
            peer_stop_acknowledged_at = None
            if not self.busy:
                for peer in self._peers:
                    stop_peer = getattr(peer, "stop_for_handoff", None)
                    if callable(stop_peer) and peer.is_busy():
                        reply = stop_peer()
                        if reply.get("ok") is not True:
                            if action == "stop":
                                with self.command_lock:
                                    self.faulted = True
                                return {"state": "idle"}
                            return {**reply, "card": self.PREFIX, "owner": "loco",
                                    "ret": None, "state": "stop_failed",
                                    "stop_confirmed_by_feedback": False}
                        peer_stop_acknowledged_at = self._clock()
            stop_result = self._cancel_and_stop(
                peer_stop_acknowledged_at=peer_stop_acknowledged_at
            )
            if action == "stop":
                # Lifecycle state is separate from physical stop acknowledgement;
                # any unconfirmed stop stays latched internally in self.faulted.
                return {"state": "idle"}
            return stop_result
        if action != "move":
            return None

        response_sent_event = args.pop("_response_sent_event", None)
        try:
            target = self.plan(args)
        except (ValueError, TypeError, OverflowError) as exc:
            return {"ok": False, "code": "INVALID_ARGUMENT", "error": str(exc), "message": str(exc)}

        with self.command_lock:
            if self.closed:
                return {"ok": False, "code": "SHUT_DOWN",
                        "error": "loco_relative_move is shut down",
                        "message": "loco_relative_move is shut down"}
            if self.faulted:
                msg = "Previous stop or safety check was not cleared; call stop_move first"
                return {"ok": False, "code": "FAULT_LATCHED", "error": msg, "message": msg}
            if self.busy:
                msg = "loco_relative_move is already running"
                return {"ok": False, "code": "BASE_BUSY", "error": msg, "message": msg}
            if target["x"] == 0.0 and target["y"] == 0.0 and target["yaw"] == 0.0:
                return {"ok": True, "ret": 0, "card": self.PREFIX,
                        "state": "idle", "noop": True}

            busy_peer = self._busy_peer_name()
            if busy_peer:
                msg = f"Base is busy ({busy_peer} is running); stop it first"
                return {"ok": False, "code": "BASE_BUSY", "error": msg, "message": msg,
                        "owner": busy_peer}

            try:
                initial, snap = self._tracker.read_pose()
                admission = self._check_admission(snap)
                safety = MotionSafety(self.speed, self.yaw_speed, self.safety_config)
                safety.check(initial, self._clock())
            except SafetyViolation as exc:
                return {
                    "ok": False,
                    "code": "PRECONDITION_FAILED",
                    "error": str(exc),
                    "message": str(exc),
                    "safety_reason": exc.reason,
                    **exc.details,
                }
            except Exception as exc:  # noqa: BLE001
                return {"ok": False, "code": "INTERNAL_ERROR",
                        "error": str(exc), "message": str(exc)}

            now = self._clock()
            job = {
                "id": f"go1_rel_{uuid4().hex[:8]}",
                "cancel": threading.Event(),
                "motion_done": threading.Event(),
                "response_sent": response_sent_event,
                "stop_confirmed": False,
                "deadline": now + self.MAX_MOTION_SECONDS,
                "initial": initial,
                "safety": safety,
                "admission": admission,
            }
            self.active = job
            try:
                worker = threading.Thread(
                    target=self._run,
                    args=(job, target),
                    daemon=True,
                    name=f"go1_rel_{job['id']}",
                )
                job["worker"] = worker
                worker.start()
            except Exception:
                self.active = None
                raise

        return {
            "ok": True,
            "ret": 0,
            "card": self.PREFIX,
            "state": "moving",
            "action_id": job["id"],
            "target": target,
            "control": "closed_loop",
        }

    def dispatch_peer(self, plugin, tool_name: str, action: str, args: dict) -> dict | None:
        """Arbitrate peer base cards (`loco`, `body_pose`, `gesture`, `special_motion`, `switch_gait`)."""
        with self.handoff_lock:
            stopping = action in ("stop", "stop_move", "damp",
                                  "interrupt_motion", "interrupt_all")
            cancelled = None
            if stopping and (self.busy or self.faulted):
                cancelled = self._cancel_and_stop()

            lifecycle_or_read = action in ("start", "info", "pause")
            with self.command_lock:
                if (self.busy or self.faulted) and not stopping and not lifecycle_or_read:
                    msg = (f"loco_relative_move is {'running' if self.busy else 'fault-latched'}; "
                           f"call stop_move before '{tool_name}.{action}'")
                    return {"ok": False, "code": "BASE_BUSY", "error": msg, "message": msg}
                result = plugin.dispatch(action, args)
                if cancelled is not None and cancelled.get("ret") != 0:
                    return {**cancelled, "peer_result": result}
                return result

    def _check_admission(self, snap: dict) -> dict:
        mode = snap.get("mode")
        mode_name = snap.get("mode_name", "unknown")
        admitted = isinstance(mode, int) and not isinstance(mode, bool) and mode in ADMITTED_MODES
        state = {"admitted": admitted, "mode": mode, "mode_name": mode_name}
        if not admitted:
            raise SafetyViolation(
                "locomotion_not_ready",
                f"Go1 mode {mode} ({mode_name}) cannot execute relative move; stand up first",
                {"locomotion_admission": state},
            )
        return state

    def _info(self) -> dict:
        with self.command_lock:
            state = ("moving" if self.busy else
                     "stop_failed" if self.faulted else "idle")
            active_id = self.active["id"] if self.active else None
            last = dict(self.last_result) if self.last_result else None

        snap = self._client.snapshot() if self._client is not None else {"fresh": False}
        fresh = bool(isinstance(snap, dict) and snap.get("fresh") is True)
        mode = snap.get("mode") if isinstance(snap, dict) else None
        mode_name = snap.get("mode_name", "unknown") if isinstance(snap, dict) else "unknown"
        age = snap.get("telemetry_age_sec") if isinstance(snap, dict) else None

        return {
            "ok": True,
            "card": self.PREFIX,
            "action": "info",
            "state": state,
            "busy": self.busy,
            "faulted": self.faulted,
            "active_action_id": active_id,
            "feedback": {
                "fresh": fresh,
                "mode": mode,
                "mode_name": mode_name,
                "telemetry_age_sec": age,
                "admitted": bool(fresh and mode in ADMITTED_MODES),
            },
            "settings": {
                "translation_speed_m_s": self.speed,
                "min_translation_speed_m_s": self.min_speed,
                "rotation_speed_rad_s": self.yaw_speed,
                "min_rotation_speed_rad_s": self.min_yaw_speed,
                "position_tolerance_m": self.position_tolerance,
                "angle_tolerance_deg": self.angle_tolerance_deg,
                "min_distance_m": self.min_distance,
                "max_distance_m": self.max_distance,
                "distance_scale": self.distance_scale,
                "allow_lateral": self.allow_lateral,
            },
            "last_result": last,
            "timestamp_ms": int(time.time() * 1000),
        }

    def cancel_and_stop(self) -> dict:
        with self.handoff_lock:
            return self._cancel_and_stop()

    def _cancel_and_stop(self, *, peer_stop_acknowledged_at: float | None = None) -> dict:
        with self.command_lock:
            job = self.active
            if job is not None:
                job["cancel"].set()
            if job is None and peer_stop_acknowledged_at is not None:
                result = {"ret": 0, "stop_acknowledged": True, "error": None}
                acknowledged_at = peer_stop_acknowledged_at
            else:
                result = self._send_stop()
                acknowledged_at = self._clock()
            if job is None:
                stopped = result["ret"] == 0 and self._confirm_stop(
                    acknowledged_at=acknowledged_at,
                )
                if stopped:
                    try:
                        pose, _ = self._tracker.read_pose()
                        safety = MotionSafety(self.speed, self.yaw_speed, self.safety_config)
                        safety.check(pose, self._clock())
                        tilt_limit = math.radians(safety.config["tilt_threshold_deg"])
                        if max(abs(pose["roll"]), abs(pose["pitch"])) >= tilt_limit:
                            stopped = False
                    except Exception:  # noqa: BLE001
                        stopped = False
                self.faulted = not stopped
                result.update(
                    ok=stopped,
                    card=self.PREFIX,
                    state="idle" if stopped else "stop_failed",
                    stop_confirmed_by_feedback=stopped,
                )
                if not stopped:
                    err = result.get("error") or (
                        "SDK acknowledged the stop, but fresh HighState did not confirm standstill"
                    )
                    result.update(ret=None, error=err, message=err)
                return result

        # Wait outside command_lock so worker can finish its stop sequence and release active.
        finished = job["motion_done"].wait(self.HANDOFF_TIMEOUT)
        with self.command_lock:
            stopped = bool(finished and job["stop_confirmed"] and not self.faulted)
            if not stopped:
                self.faulted = True
            err = None if stopped else (
                "Cancelled motion did not release the base with a confirmed stop"
            )
            result.update(
                ok=stopped,
                card=self.PREFIX,
                ret=0 if stopped else None,
                state="idle" if stopped else "stop_failed",
                stop_confirmed_by_feedback=bool(finished and job["stop_confirmed"]),
                error=err,
            )
            if err:
                result["message"] = err
        return result

    def _send_command(self, vx: float, vy: float, vyaw: float) -> int:
        if vx == 0.0 and vy == 0.0 and vyaw == 0.0:
            return 0 if self._send_stop()["ret"] == 0 else -1
        applied = self._client.move(vx, vy, vyaw, gait=_TROT_GAIT)
        if not isinstance(applied, dict):
            return -1
        return 0

    def _send_stop(self) -> dict:
        trace = self.active.get("trace") if self.active else None
        record = trace.add("stop_send", command=[0.0, 0.0, 0.0]) if trace else None
        started = self._clock()
        try:
            res = self._client.stop_move()
            if not isinstance(res, dict) or res.get("stopped") is not True or res.get("error"):
                raise RuntimeError(f"stop_move failed: {res}")
            if record is not None:
                record.update(send_ret=0, send_elapsed_s=self._clock() - started)
            return {
                "ret": 0,
                "state": "stop_pending",
                "stop_acknowledged": True,
                "error": None,
            }
        except Exception as exc:  # noqa: BLE001
            if record is not None:
                record.update(send_error=str(exc), send_elapsed_s=self._clock() - started)
            return {
                "ret": None,
                "state": "stop_failed",
                "stop_acknowledged": False,
                "error": str(exc),
            }

    def _confirm_stop(self, *, acknowledged_at: float | None = None) -> bool:
        if acknowledged_at is None:
            with self.command_lock:
                if self._send_stop()["ret"] != 0:
                    return False
                acknowledged_at = self._clock()
        deadline = self._clock() + 3.0
        stable_since: float | None = None
        while self._clock() < deadline:
            try:
                pose, _ = self._tracker.read_pose()
            except Exception as exc:  # noqa: BLE001
                if self.active and self.active.get("trace"):
                    self.active["trace"].add("stop_feedback_error", error=str(exc))
                return False
            if pose["odom_stamp"] <= acknowledged_at:
                time.sleep(self.CONTROL_PERIOD_S)
                continue
            if self.active and self.active.get("trace"):
                self.active["trace"].add(
                    "stop_feedback",
                    pose=dict(pose),
                    stable_since_monotonic_s=stable_since,
                )
            if (pose["speed"] <= RelativeController.DEFAULT_STOP_SPEED
                    and pose["angular_speed"] <= RelativeController.DEFAULT_STOP_YAW_RATE):
                if stable_since is None:
                    stable_since = pose["odom_stamp"]
                if pose["odom_stamp"] - stable_since >= self.settle_seconds:
                    return True
            else:
                stable_since = None
            time.sleep(self.CONTROL_PERIOD_S)
        return False

    def _save_diagnostics(self, action_id: str, status: str, result: dict) -> dict:
        """Persist full trace locally on failure and keep ACP payload compact (<560 chars)."""
        if status != "error" and not result.get("error"):
            result = {k: v for k, v in result.items() if k != "motion_trace"}
        payload = json.dumps(
            {"action_id": action_id, "status": status, "result": result},
            ensure_ascii=True,
            allow_nan=False,
        )
        summary: dict = {"card": self.PREFIX}
        for key in ("safety_reason", "stop_confirmed_by_feedback"):
            if key in result:
                summary[key] = result[key]
        if result.get("error"):
            summary["error"] = str(result["error"])[:120]
        for key in ("position_error_m", "angle_error_deg", "phase", "corrections"):
            if key in result:
                val = result[key]
                summary[key] = round(val, 4) if isinstance(val, float) else val

        if status == "error" or result.get("error"):
            temp_path = None
            try:
                self.diagnostics_dir.mkdir(parents=True, exist_ok=True)
                dest = self.diagnostics_dir / f"{action_id}.json"
                temp_path = dest.with_suffix(f".{uuid4().hex}.tmp")
                with temp_path.open("x", encoding="utf-8") as fh:
                    fh.write(payload)
                    fh.flush()
                    os.fsync(fh.fileno())
                os.replace(temp_path, dest)
                summary["diagnostics_file"] = str(dest)
                print(f"[loco_relative_move] action_id={action_id} status={status} "
                      f"error={summary.get('error')} diagnostics_file={dest}", flush=True)
            except Exception as exc:  # noqa: BLE001
                if temp_path is not None:
                    try:
                        temp_path.unlink(missing_ok=True)
                    except OSError:
                        pass
                print(f"[loco_relative_move] diagnostics write failed for {action_id}: {exc}",
                      flush=True)
                summary["diagnostics_error"] = "Failed to save trace file"

        if len(json.dumps(summary, ensure_ascii=True)) > 560:
            summary = {
                "card": self.PREFIX,
                "action_id": action_id,
                "stop_confirmed_by_feedback": result.get("stop_confirmed_by_feedback"),
                **({"error": str(result["error"])[:100]} if result.get("error") else {}),
            }
        return summary

    def _run(self, job: dict, target: dict) -> None:
        status = "error"
        result: dict = {}
        now0 = self._clock()
        controller = RelativeController(
            job["initial"],
            target,
            self.speed,
            self.yaw_speed,
            now0,
            min_speed=self.min_speed,
            min_yaw_speed=self.min_yaw_speed,
            position_tolerance=self.position_tolerance,
            angle_tolerance_rad=math.radians(self.angle_tolerance_deg),
            settle_seconds=self.settle_seconds,
            stall_seconds=self.stall_seconds,
            allow_lateral=self.allow_lateral,
        )
        trace = MotionTrace(
            job["initial"],
            target,
            {
                "translation_speed": self.speed,
                "rotation_speed": self.yaw_speed,
                "min_translation_speed": self.min_speed,
                "min_rotation_speed": self.min_yaw_speed,
                "position_tolerance_m": self.position_tolerance,
                "angle_tolerance_deg": self.angle_tolerance_deg,
                "distance_scale": self.distance_scale,
                "safety": dict(job["safety"].config),
            },
        )
        job["trace"] = trace
        trace.add(
            "start",
            absolute_target={"x": controller.x, "y": controller.y, "yaw": controller.yaw},
            locomotion_admission=job["admission"],
        )
        previous_tick = None
        last_velocity = (0.0, 0.0, 0.0)
        try:
            while True:
                with self.command_lock:
                    if job["cancel"].is_set():
                        break
                    now = self._clock()
                    tick = trace.add(
                        "control",
                        phase=controller.phase,
                        loop_interval_s=None if previous_tick is None else now - previous_tick,
                        previous_command=list(last_velocity),
                    )
                    previous_tick = now
                    if now >= job["deadline"]:
                        raise TimeoutError("Relative movement deadline expired")

                    pose, snap = self._tracker.read_pose()
                    tick["locomotion_admission"] = self._check_admission(snap)
                    observed = self._clock()
                    tick.update(
                        pose=dict(pose),
                        odom_age_s=observed - pose["odom_stamp"],
                    )
                    controller.update_error(pose)
                    tick["error"] = dict(controller.error)

                    job["safety"].check(pose, observed)
                    velocity, done = controller.step(pose, now)
                    tick.update(
                        command=list(velocity),
                        phase_after_step=controller.phase,
                        error=dict(controller.error),
                        done=done,
                    )
                    ret = self._send_command(*velocity)
                    tick["send_ret"] = ret
                    last_velocity = velocity
                    if ret != 0:
                        raise RuntimeError(f"Velocity command send failed: {ret}")
                    if done:
                        status = "completed"
                        break
                job["cancel"].wait(self.CONTROL_PERIOD_S)
            if job["cancel"].is_set() and status != "completed":
                status = "cancelled"
        except Exception as exc:  # noqa: BLE001
            trace.add("exception", error=str(exc), exception_type=type(exc).__name__)
            result["error"] = str(exc)
            job["cancel"].set()
            if isinstance(exc, SafetyViolation):
                result["safety_reason"] = exc.reason
                result.update(exc.details)
        finally:
            if status != "completed":
                stopped = self._confirm_stop()
                if not stopped:
                    status = "error"
                    result.setdefault("error", "Stop could not be confirmed from fresh HighState feedback")
            else:
                # Ensure idle stop command is latched at completion too.
                with self.command_lock:
                    stop_result = self._send_stop()
                stopped = stop_result["ret"] == 0
                if not stopped:
                    status = "error"
                    result["error"] = stop_result["error"]

            result.update(controller.error)
            result["stop_confirmed_by_feedback"] = stopped
            result["target"] = {
                "x": round(controller.x, 4),
                "y": round(controller.y, 4),
                "yaw_rad": round(controller.yaw, 4),
            }
            trace.add(
                "terminal",
                status=status,
                stop_confirmed_by_feedback=stopped,
                error=result.get("error"),
            )
            if status == "error" or result.get("error"):
                result["motion_trace"] = trace.export(full=True)

            safety_reason = result.get("safety_reason")
            latch_fault = (
                not stopped
                or (safety_reason is not None and safety_reason not in self._NON_LATCHING_REASONS)
            )
            try:
                summary = self._save_diagnostics(job["id"], status, result)
            except Exception as exc:
                print(f"[loco_relative_move] diagnostics failed for {job['id']}: {exc}", flush=True)
                summary = {
                    "card": self.PREFIX,
                    "stop_confirmed_by_feedback": stopped,
                    "diagnostics_error": "Failed to serialize motion diagnostics",
                }
                if result.get("error"):
                    summary["error"] = str(result["error"])[:120]
            with self.command_lock:
                self.faulted = self.faulted or latch_fault
                job["stop_confirmed"] = stopped
                self.last_result = {"action_id": job["id"], "status": status, **summary}
                if self.active is job:
                    self.active = None
                job["motion_done"].set()

            response_event = job.get("response_sent")
            if isinstance(response_event, threading.Event):
                response_event.wait(timeout=5.0)
            self._notify(job["id"], status, summary, tool=self.PREFIX)


def make_loco_relative_move(plugin_config, namespace, executor, client, **kwargs):
    return LocoRelativeMovePlugin(plugin_config, namespace, executor, client, **kwargs)
