"""Shared planar closed-loop relative motion controller and safety monitor.

Used by closed-loop ``loco_relative_move`` cards (e.g. Unitree G1 and Go1) so
safety guards, yaw-wrap handling, decoupled translate/rotate staging, and
timestamp-driven standstill confirmation stay in one place without drifting.
"""

from __future__ import annotations

from collections import deque
import contextlib
import json
import math
import os
from pathlib import Path
import threading
import time
from uuid import uuid4


from common.motion.relative import (
    MotionSafety,
    SafetyViolation,
    wrap,
)


class RelativeController:
    """Two-stage decoupled planar pose controller (translate -> settle -> rotate -> settle)."""

    POSITION_TOLERANCE = 0.08
    ANGLE_TOLERANCE = math.radians(5)
    SETTLE_SECONDS = 0.5
    STOP_SPEED = 0.05
    STOP_YAW_RATE = 0.05
    STALL_SECONDS = 10.0

    def __init__(
        self,
        initial: dict,
        target: dict,
        speed: float,
        yaw_speed: float,
        now: float,
        min_speed: float = 0.2,
        min_yaw_speed: float = 0.3,
        *,
        position_tolerance: float | None = None,
        angle_tolerance_rad: float | None = None,
        settle_seconds: float | None = None,
        stop_speed: float | None = None,
        stop_yaw_rate: float | None = None,
        stall_seconds: float | None = None,
        allow_lateral: bool = True,
        max_corrections: int | None = None,
    ):
        if not math.isfinite(min_speed) or not 0 < min_speed <= speed:
            raise ValueError(
                "Minimum translation speed must be positive and no higher than the speed cap"
            )
        if not math.isfinite(min_yaw_speed) or not 0 < min_yaw_speed <= yaw_speed:
            raise ValueError(
                "Minimum rotation speed must be positive and no higher than the angular speed cap"
            )
        pos_tol = self.POSITION_TOLERANCE if position_tolerance is None else float(position_tolerance)
        ang_tol = self.ANGLE_TOLERANCE if angle_tolerance_rad is None else float(angle_tolerance_rad)
        settle_s = self.SETTLE_SECONDS if settle_seconds is None else float(settle_seconds)
        stop_v = self.STOP_SPEED if stop_speed is None else float(stop_speed)
        stop_w = self.STOP_YAW_RATE if stop_yaw_rate is None else float(stop_yaw_rate)
        stall_s = self.STALL_SECONDS if stall_seconds is None else float(stall_seconds)

        if not math.isfinite(pos_tol) or pos_tol <= 0.0:
            raise ValueError("position_tolerance_m must be positive")
        if not math.isfinite(ang_tol) or ang_tol <= 0.0:
            raise ValueError("angle_tolerance_deg must be positive")

        self.position_tolerance = pos_tol
        self.angle_tolerance = ang_tol
        self.settle_seconds = settle_s
        self.stop_speed = stop_v
        self.stop_yaw_rate = stop_w
        self.stall_seconds = stall_s
        self.allow_lateral = allow_lateral
        self.max_corrections = max_corrections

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

        has_translation = target["x"] != 0 or target["y"] != 0
        self.pure_turn = not has_translation and target["yaw"] != 0
        self.final_turn_started = not has_translation
        self.phase = "rotate" if self.pure_turn else "translate"
        self.corrections = 0
        self.settle_since: float | None = None
        self.best = float("inf")
        self.progress_time = now
        self.error: dict = {}

    def update_error(self, pose: dict) -> tuple[float, float, float, float]:
        """Observe errors without advancing phases or generating commands."""
        ex, ey = self.x - pose["x"], self.y - pose["y"]
        heading_target = self.yaw if self.final_turn_started else self.initial["yaw"]
        ea = wrap(heading_target - pose["yaw"])
        # At a half-turn both directions describe the same heading. Preserve the
        # requested direction around that tie, including small startup noise.
        if (abs(abs(self.requested_turn) - math.pi) < 1e-9
                and abs(abs(ea) - math.pi) <= self.angle_tolerance
                and ea * self.requested_turn < 0):
            ea = math.copysign(2.0 * math.pi - abs(ea), self.requested_turn)
        distance = math.hypot(ex, ey)
        err = {
            "position_error_m": distance,
            "angle_error_deg": math.degrees(wrap(self.yaw - pose["yaw"])),
            "heading_error_deg": math.degrees(ea),
            "phase": self.phase,
        }
        if self.max_corrections is not None:
            err["corrections"] = self.corrections
        self.error = err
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
                    if self.max_corrections is not None:
                        if ((not self.allow_lateral and self.pure_turn)
                                or self.corrections >= self.max_corrections):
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
            rotation = math.copysign(
                min(self.yaw_speed, max(self.min_yaw_speed, 1.2 * abs(ea))),
                ea,
            )
            return (0.0, 0.0, rotation), False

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
            # Correct heading only after reaching and settling at the position.
            if settled and (not self.final_turn_started or abs(ea) > self.angle_tolerance):
                if self.final_turn_started and self.max_corrections is not None:
                    if self.corrections >= self.max_corrections:
                        raise SafetyViolation(
                            "heading_residual",
                            f"Heading error {math.degrees(abs(ea)):.2f} deg remained outside "
                            f"{math.degrees(self.angle_tolerance):.1f} deg after "
                            f"{self.corrections} corrections",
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
                    {
                        "position_error_m": round(distance, 4),
                        "longitudinal_error_m": round(longitudinal, 4),
                        "lateral_error_m": round(errors[1], 4),
                    },
                )
            speed = min(self.speed, max(self.min_speed, 0.8 * abs(longitudinal)))
            return (math.copysign(speed, longitudinal), 0.0, 0.0), False

        velocity = [0.0, 0.0]
        # Per-axis deadband keeps the combined position error within the
        # circular tolerance, without commanding ineffective small components.
        active = [i for i in range(2) if abs(errors[i]) > axis_deadband]
        if not active:
            # Defensive guard for IEEE-754 rounding near 45 deg where distance > tol
            # can still leave both rotated axis components <= tol / sqrt(2).
            active = [max(range(2), key=lambda i: abs(errors[i]))]
        if len(active) == 2 and self.speed < math.sqrt(2.0) * self.min_speed:
            active = [max(active, key=lambda i: abs(errors[i]))]
        magnitudes = [max(self.min_speed, 0.8 * abs(errors[i])) for i in active]
        base = len(active) * (self.min_speed ** 2)
        extra = sum(value ** 2 - self.min_speed ** 2 for value in magnitudes)
        scale = min(1.0, max(0.0, self.speed ** 2 - base) / extra) if extra > 0 else 1.0
        for i, value in zip(active, magnitudes):
            bounded = math.sqrt(self.min_speed ** 2 + scale * (value ** 2 - self.min_speed ** 2))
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
        # Keying settle_since off odom_stamp requires fresh advancing telemetry samples.
        return pose["odom_stamp"] - self.settle_since >= self.settle_seconds


class MotionTrace:
    """Bounded rolling preview plus capped full diagnostic history on error; no per-tick stdout."""

    def __init__(
        self,
        initial: dict,
        target: dict,
        settings: dict,
        *,
        time_basis: str = "local_callback_receive; source_capture_time_unavailable",
        max_full_records: int = 3000,
    ):
        self.started = time.monotonic()
        self.wall_time = time.time()
        self.records: deque = deque(maxlen=400)
        self.total = 0
        self._head_limit = min(64, max_full_records // 4) if max_full_records > 0 else 0
        self._head_records: list = []
        self._tail_records: deque = deque(maxlen=max(0, max_full_records - self._head_limit))
        self.initial = dict(initial)
        self.target = dict(target)
        self.settings = dict(settings)
        self.time_basis = time_basis

    def add(self, event: str, **fields) -> dict:
        now = time.monotonic()
        record = {"event": event, "elapsed_s": now - self.started, **fields}
        self.records.append(record)
        if len(self._head_records) < self._head_limit:
            self._head_records.append(record)
        else:
            self._tail_records.append(record)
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

        selected = (self._head_records + list(self._tail_records)) if full else list(self.records)
        return clean({
            "version": 1,
            "started_unix_s": self.wall_time,
            "started_monotonic_s": self.started,
            "time_basis": self.time_basis,
            "initial": self.initial,
            "requested_target": self.target,
            "settings": self.settings,
            "record_count": self.total,
            "dropped_records": max(0, self.total - len(selected)),
            "records": selected,
        })


def save_motion_diagnostics(
    diagnostics_dir: Path,
    action_id: str,
    status: str,
    result: dict,
    *,
    extra_summary: dict | None = None,
    log_prefix: str = "[RelativeMotion]",
    dump_chunks_on_failure: bool = False,
    max_fallback_log_bytes: int | None = 16384,
) -> dict:
    """Persist motion diagnostics locally and keep the ACP summary below 600 chars."""
    if status != "error" and not result.get("error"):
        result = {k: v for k, v in result.items() if k != "motion_trace"}
    summary: dict = dict(extra_summary or {})
    for key in ("safety_reason", "stop_confirmed_by_feedback"):
        if key in result:
            summary[key] = result[key]
    if result.get("error"):
        summary["error"] = str(result["error"])[:120]
    for key in ("position_error_m", "angle_error_deg", "phase", "corrections"):
        if key in result:
            value = result[key]
            summary[key] = round(value, 4) if isinstance(value, float) else value

    payload = ""
    temporary = None
    try:
        payload = json.dumps(
            {"action_id": action_id, "status": status, "result": result},
            ensure_ascii=True,
            allow_nan=False,
        )
        diagnostics_dir.mkdir(parents=True, exist_ok=True)
        destination = diagnostics_dir / f"{action_id}.json"
        temporary = destination.with_suffix(f".{uuid4().hex}.tmp")
        with temporary.open("x", encoding="utf-8") as stream:
            stream.write(payload)
            stream.flush()
            os.fsync(stream.fileno())
        os.replace(temporary, destination)
        summary["diagnostics_file"] = str(destination)
        if len(json.dumps(summary, ensure_ascii=True)) > 560:
            summary = {"diagnostics_file": str(destination)}
        if len(json.dumps(summary, ensure_ascii=True)) > 560:
            summary = {"diagnostics": "See container log for file path", "action_id": action_id}
        if status == "error" or result.get("error"):
            print(
                f"{log_prefix} action_id={action_id} status={status} "
                f"error={summary.get('error')} diagnostics_file={destination}",
                flush=True,
            )
    except Exception as exc:  # noqa: BLE001
        if temporary is not None:
            try:
                temporary.unlink(missing_ok=True)
            except OSError:
                pass
        payload_bytes = len(payload.encode("utf-8"))
        chunk_count = (len(payload) + 699) // 700 if payload else 0
        env_dump = os.environ.get("RELATIVE_MOTION_LOG_DIAGNOSTICS_FALLBACK", "").strip().lower() in (
            "1", "true", "yes",
        )
        within_cap = max_fallback_log_bytes is None or payload_bytes <= max_fallback_log_bytes
        should_dump = bool(payload) and (
            env_dump or (dump_chunks_on_failure and within_cap)
        )
        failure_kind = "diagnostics_serialize_failed" if not payload else "diagnostics_write_failed"
        print(
            f"{log_prefix} action_id={action_id} {failure_kind}={str(exc)[:160]} "
            f"bytes={payload_bytes} chunks={chunk_count}",
            flush=True,
        )
        if should_dump:
            chunks = [payload[i:i + 700] for i in range(0, len(payload), 700)]
            for index, chunk in enumerate(chunks, 1):
                print(f"[RelativeMotionData] {action_id} {index}/{len(chunks)} {chunk}", flush=True)
            diag_err = "Failed to save trace file; see container log"
        else:
            diag_err = (
                "Failed to save trace file; trace dump omitted "
                "(set RELATIVE_MOTION_LOG_DIAGNOSTICS_FALLBACK=1 to log chunks)"
            )
        summary["diagnostics_error"] = diag_err
        if len(json.dumps(summary, ensure_ascii=True)) > 560:
            summary = {
                "diagnostics_error": diag_err,
                "action_id": action_id,
            }
    return summary


class PeerBaseGuard:
    """Result yielded by `BasePeerArbitrator.guard()` for a sibling base card."""

    def __init__(self, blocked: dict | None = None, cancelled: dict | None = None):
        self.blocked = blocked
        self.cancelled = cancelled

    def finalize(self, peer_result: dict | None) -> dict | None:
        if self.cancelled is not None and self.cancelled.get("ret") != 0:
            return {**self.cancelled, "peer_result": peer_result}
        return peer_result


class BasePeerArbitrator:
    """Shared driver-local base arbitration for closed-loop relative-move cards.

    Used by both `unitree/g1` and `unitree/go1` so `Bundle.dispatch()` stays the
    sole caller of every card's `dispatch()`. Both `handoff_lock` and
    `command_lock` are released before yielding to the peer's `dispatch()` so a
    synchronous peer call cannot block concurrent `stop_move` / interrupt handoff,
    while `_in_flight` prevents a concurrent closed-loop move from starting in the
    handoff window.
    """

    def __init__(self, handoff_lock, command_lock):
        self._handoff_lock = handoff_lock
        self._command_lock = command_lock
        self._peer_lock = threading.RLock()
        self._in_flight_lock = threading.Lock()
        self._in_flight: dict[str, int] = {}

    def _enter_in_flight(self, tool_name: str) -> None:
        with self._in_flight_lock:
            self._in_flight[tool_name] = self._in_flight.get(tool_name, 0) + 1

    def _exit_in_flight(self, tool_name: str) -> None:
        with self._in_flight_lock:
            remaining = self._in_flight.get(tool_name, 0) - 1
            if remaining > 0:
                self._in_flight[tool_name] = remaining
            else:
                self._in_flight.pop(tool_name, None)

    def in_flight_owner(self) -> str:
        with self._in_flight_lock:
            return next(iter(self._in_flight), "")

    @contextlib.contextmanager
    def guard(
        self,
        tool_name: str,
        *,
        stopping: bool,
        passthrough: bool,
        is_busy_or_faulted,
        cancel_and_stop,
        make_blocked_error,
        immediate: bool = False,
    ):
        if passthrough:
            yield PeerBaseGuard()
            return
        if immediate:
            self._enter_in_flight(tool_name)
            try:
                cancelled = cancel_and_stop() if is_busy_or_faulted() else None
                yield PeerBaseGuard(cancelled=cancelled)
            finally:
                self._exit_in_flight(tool_name)
            return
        if stopping:
            with self._handoff_lock:
                cancelled = cancel_and_stop() if is_busy_or_faulted() else None
                self._enter_in_flight(tool_name)
            try:
                yield PeerBaseGuard(cancelled=cancelled)
            finally:
                self._exit_in_flight(tool_name)
            return
        # Serialize non-stopping sibling base peers against each other with
        # `_peer_lock` while releasing `handoff_lock` / `command_lock` before
        # yielding so `stop_move` / stopping peers can still interrupt immediately.
        # Strict lock order: `_peer_lock` -> `_handoff_lock` -> `_command_lock`.
        with self._peer_lock:
            blocked = None
            with self._handoff_lock:
                with self._command_lock:
                    if is_busy_or_faulted():
                        blocked = make_blocked_error()
                    else:
                        self._enter_in_flight(tool_name)
            if blocked is not None:
                yield PeerBaseGuard(blocked=blocked)
                return
            try:
                yield PeerBaseGuard()
            finally:
                self._exit_in_flight(tool_name)
