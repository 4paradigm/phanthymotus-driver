"""Persistent timestamped recordings named by the user, played back as a ServoJ stream.

Nothing is uploaded to the controller: recordings stay local (50 ms joint samples
in degrees) and the teach card streams them over the Dashboard connection.
"""

from __future__ import annotations

import copy
import json
import math
import os
import queue
import threading
import time

from common.teaching import (
    MAX_BYTES,
    MAX_POINTS,
    SAMPLE_MS,
    BaseTrajectoryRecorder,
    BaseTrajectoryStore,
    # Re-exported for existing callers (tests/test_dobot_teach.py:16) without modifying
    # Dobot test files in this PR (which would be collected inside the RM75 image).
    atomic_json as atomic_json,
)

__all__ = [
    "SAMPLE_MS",
    "MAX_POINTS",
    "MAX_BYTES",
    "atomic_json",
    "JOINT_LIMITS_DEG",
    "REST_SPEED_DEG_S",
    "DRAG_EXIT_RUNNING_MS",
    "DRAG_EXIT_MS",
    "protection_fault",
    "interval_fault",
    "drag_state_fault",
    "at_rest_after_drag",
    "check_joints",
    "TrajectoryStore",
    "TrajectoryRecorder",
]

if __package__:
    from .control import JOINT_LIMITS_DEG
else:
    from control import JOINT_LIMITS_DEG

REST_SPEED_DEG_S = 0.1
# Field capture: one mode-5 packet with running_status=1 right after leaving drag.
DRAG_EXIT_RUNNING_MS = 100
# Mode 5 this long after the drag began means the drag was left (e.g. the arm button).
DRAG_EXIT_MS = 24


def protection_fault(state):
    """Protection reasons that end a recording regardless of mode 5/6."""
    if not state["enable_status"]:
        return "robot disabled"
    if state["error_status"]:
        return "controller alarm"
    if state["collision_state"]:
        return "collision detected"
    if any(state[f"{part}_approach_state"] for part in ("arm", "j4", "j5", "j6")):
        return "safe skin triggered"
    if any(state["brake_released"]):
        return "brakes released"
    if state["robot_type"] != 113:
        return "controller is not CR3A (type 113)"
    return None


def interval_fault(state):
    """Mode 5 is only an acceptable pause between drags when nothing else runs."""
    if state["running_status"]:
        return "robot is running"
    if state["jog_status"]:
        return "robot is jogging"
    if state["run_queued_cmd"]:
        return "command queue is active"
    if state["pause_cmd_flag"]:
        return "command queue is paused"
    return None


def drag_state_fault(state):
    """Mode 6 without drag_status: the arm stays back-drivable/damped but the
    controller no longer reports drag (seen after StopDrag during a button drag)."""
    if state["robot_mode"] == 6 and not state["drag_status"]:
        return ("controller drag state inconsistent (mode 6 without drag status); "
                "recover drag on the arm or teach pendant")
    return None


def at_rest_after_drag(state):
    return (state["robot_mode"] == 5 and state["enable_status"] and not state["drag_status"]
            and interval_fault(state) is None
            and all(abs(v) <= REST_SPEED_DEG_S for v in state["joint_state"]["qd_actual"]))


def check_joints(values):
    if not isinstance(values, (list, tuple)) or len(values) != 6:
        raise ValueError("six joint angles are required")
    if any(type(v) not in (float, int) or not math.isfinite(v) or not lo <= v <= hi
           for v, (lo, hi) in zip(values, JOINT_LIMITS_DEG)):
        raise ValueError("joint angles must be finite and within CR3A travel")
    return [float(v) for v in values]


class TrajectoryStore(BaseTrajectoryStore):
    """Dobot CR3A trajectory store backed by `common.teaching.BaseTrajectoryStore`."""

    # native.csv: left by earlier versions that exported controller CSV files.
    EXTRA_DISCARD_FILES = ("native.csv",)

    def create(self, name, address):
        return self._create_record(
            name,
            {"version": 2, "controller_ip": address, "robot_type": 113},
        )

    def samples(self, name):
        _, data = self._load_verified_samples(name)
        for point in data["points"]:
            check_joints(point["joints_deg"])
        return data

    def playback(self, name, address):
        """Verified local samples for joint-space ServoJ playback on this controller."""
        data = self.samples(name)
        record = self.load(name)
        if record["controller_ip"] != address:
            raise RuntimeError("trajectory belongs to a different controller")
        return record, data


class TrajectoryRecorder(BaseTrajectoryRecorder):
    """One recording: the driver has asked the arm to enter drag; points start with the
    first drag packet and end at a stop request, the limit, or the arm leaving drag."""

    def __init__(self, store, record, subscription, on_finished, *, max_gap_ms=50, max_duration_s=500,
                 max_wait_s=None, clock=time.monotonic):
        super().__init__(
            store,
            record,
            on_finished,
            thread_name="dobot-teach-recorder",
            max_duration_s=max_duration_s,
            clock=clock,
        )
        self.subscription = subscription
        self.max_gap_ms = max_gap_ms
        self.max_wait_s = max_duration_s if max_wait_s is None else max_wait_s
        self.drag_started = threading.Event()
        # The arm left drag by itself (e.g. the operator pressed the arm's drag button).
        self.drag_exited = False
        self._exit_since = None
        self._last_drag_ms = None
        self._previous = None
        self._origin = None
        self._frames = None

    def _consume(self, item):
        """Return the raw sample, or None while still waiting for the first drag."""
        state = item["data"]
        # Protection first: mode 0/5/6 never bypasses it.
        fault = protection_fault(state) or drag_state_fault(state)
        if fault:
            raise RuntimeError(f"recording interrupted: {fault}")
        timestamp = state["timestamp"]
        if type(timestamp) is not int or timestamp < 0:
            raise ValueError("invalid controller timestamp")
        mode = state["robot_mode"]
        if mode not in (0, 5, 6):
            raise RuntimeError(f"recording interrupted by controller mode {mode}")
        if mode == 6:
            self._last_drag_ms = timestamp
        else:
            fault = interval_fault(state)
            # Leaving drag, the controller may report running_status for a packet.
            blip = (fault == "robot is running" and self._last_drag_ms is not None and
                    interval_fault({**state, "running_status": 0}) is None and
                    timestamp - self._last_drag_ms <= DRAG_EXIT_RUNNING_MS)
            if fault and not blip:
                raise RuntimeError(f"recording interrupted: {fault}")
        if mode in (0, 6):
            self.drag_started.set()
            self._exit_since = None
        elif self.drag_started.is_set():
            self._exit_since = timestamp if self._exit_since is None else self._exit_since
            if timestamp - self._exit_since >= DRAG_EXIT_MS:
                self.drag_exited = True
        if self._previous is None and mode == 5:
            return None
        joints = check_joints(state["joint_state"]["q_actual"])
        frames = {"user": state["user_coordinate"], "tool": state["tool_coordinate"],
                  "user_value": state["user_value"], "tool_value": state["tool_value"]}
        if self._frames is not None and frames != self._frames:
            raise RuntimeError("user/tool frame changed during recording")
        if self._origin is None:
            self._origin, self._frames = timestamp, copy.deepcopy(frames)
        elapsed = timestamp - self._origin
        if self._previous is not None:
            gap = timestamp - self._previous["timestamp_ms"]
            if not 0 < gap <= self.max_gap_ms:
                raise RuntimeError("recording timestamps are discontinuous or feedback is missing")
        raw = {"timestamp_ms": timestamp, "time_ms": elapsed, "robot_mode": mode, "joints_deg": joints}
        if self._previous is None:
            self._points.append({"time_ms": 0, "joints_deg": joints})
        else:
            while len(self._points) < MAX_POINTS and len(self._points) * SAMPLE_MS <= elapsed:
                target_time = len(self._points) * SAMPLE_MS
                alpha = (target_time - self._previous["time_ms"]) / (elapsed - self._previous["time_ms"])
                values = [a + alpha * (b - a) for a, b in zip(self._previous["joints_deg"], joints)]
                self._points.append({"time_ms": target_time, "joints_deg": values})
        self._previous = raw
        # Limits count from the first drag and include every idle pause.
        if len(self._points) >= MAX_POINTS or elapsed >= self.max_duration_s * 1000:
            self.limit_reached = True
        return raw

    def _run(self):
        reason = None
        armed = last_packet = self._clock()
        directory = self.store._directory(self.record["name"])
        try:
            with (directory / "raw.jsonl").open("x", encoding="utf-8") as file:
                while not self.stop_event.is_set():
                    try:
                        item = self.subscription.read(timeout=0.05)
                    except queue.Empty:
                        if self._clock() - last_packet > 0.25:
                            raise RuntimeError("feedback missing during recording")
                        continue
                    last_packet = self._clock()
                    if last_packet - item["received_at"] > 0.25:
                        raise RuntimeError("recording consumer fell behind feedback")
                    raw = self._consume(item)
                    if raw is None:
                        if last_packet - armed >= self.max_wait_s:
                            raise RuntimeError(f"arm did not enter drag within {self.max_wait_s:g} s")
                        continue
                    file.write(json.dumps(raw, allow_nan=False, separators=(",", ":")) + "\n")
                    file.flush()
                    if file.tell() > MAX_BYTES:
                        raise RuntimeError("recording exceeds storage size limit")
                    if self.limit_reached or self.drag_exited:
                        break
                file.flush()
                os.fsync(file.fileno())
            reason = self.reason
        except Exception as exc:
            reason = str(exc)
        finally:
            self.subscription.close()
            if not self._points:
                reason = reason or "the arm did not enter drag before the recording ended"
            elif len(self._points) < 2:
                reason = reason or "recording needs at least two samples (50 ms apart)"
            try:
                # Leave drag if still in it and confirm rest from post-stop feedback.
                cleanup_error = self.on_finished()
            except Exception as exc:
                cleanup_error = f"could not confirm exit from drag: {exc}"
            if cleanup_error:
                reason = f"{reason}; {cleanup_error}" if reason else cleanup_error
            # stop_motion/shutdown may arrive while the exit is being confirmed.
            reason = self._seal(reason)
            end_reason = "interrupted" if reason else (
                "limit_reached" if self.limit_reached else "drag_exited" if self.drag_exited else "stop_trajectory")
            payload = {"version": 1, "sample_ms": SAMPLE_MS, "frames": self._frames, "points": self._points}
            extra = (
                {"note": "the arm left drag; recording stopped automatically and is usable"}
                if end_reason == "drag_exited"
                else None
            )
            self._persist_recording(directory, payload, reason=reason, end_reason=end_reason, extra_record=extra)
