"""Panther joint recordings, using the G1-style bounded JSONL writer."""

from __future__ import annotations

import hashlib
import json
import math
import os
import queue
import re
import stat
import threading
from pathlib import Path
from uuid import uuid4

from contracts import LEFT_ARM_JOINTS, RIGHT_ARM_JOINTS


JOINT_NAMES = [*LEFT_ARM_JOINTS, *RIGHT_ARM_JOINTS]
SCHEMA = "motus.panther.trajectory/1"
UNITS = {"q": "rad", "time": "ns", "grippers": "normalized"}
MAX_DURATION_S = 600
MAX_DURATION_NS = MAX_DURATION_S * 1_000_000_000
MAX_FRAMES = 120_000
MAX_BYTES = 64 * 1024 * 1024
MAX_LINE = 16_384
FILENAME = re.compile(r"panther-[0-9a-f]{32}\.jsonl")


def _encode(value):
    return (json.dumps(value, allow_nan=False, separators=(",", ":")) + "\n").encode()


def _number(value):
    return type(value) in (int, float) and -math.inf < value < math.inf


def _joint_vector(values):
    return isinstance(values, list) and len(values) == len(JOINT_NAMES) and all(map(_number, values))


def _check_frame(frame, previous, limits):
    if (set(frame) != {"type", "kind", "t_ns", "target_q", "feedback_q", "grippers"}
            or frame["type"] != "frame" or frame["kind"] not in ("target", "hold")):
        raise ValueError("invalid_trajectory_frame")
    stamp = frame["t_ns"]
    if (type(stamp) is not int or not 0 <= stamp <= MAX_DURATION_NS
            or previous is not None and stamp <= previous["t_ns"]):
        raise ValueError("invalid_trajectory_time")
    target, feedback, grippers = frame["target_q"], frame["feedback_q"], frame["grippers"]
    if not _joint_vector(target) or (feedback is not None and not _joint_vector(feedback)):
        raise ValueError("invalid_trajectory_joints")
    if any(not lo <= q <= hi for q, (lo, hi) in zip(target, limits)):
        raise ValueError("trajectory_joint_limit")
    if (not isinstance(grippers, dict) or any(
            side not in ("left", "right") or not _number(value) or not 0 <= value <= 1
            for side, value in grippers.items())):
        raise ValueError("invalid_trajectory_grippers")
    if frame["kind"] == "hold" and (
            previous is None or previous["kind"] != "target" or target != previous["target_q"]
            or grippers != previous["grippers"]):
        raise ValueError("invalid_trajectory_hold")


def read_recording(directory, filename, binding, limits):
    """Check the complete clip before returning targets to the replay worker."""
    if not isinstance(filename, str) or not FILENAME.fullmatch(filename):
        raise ValueError("invalid_recording_filename")
    try:
        fd = os.open(Path(directory) / filename, os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK)
    except FileNotFoundError as exc:
        raise ValueError("recording_not_found") from exc
    with os.fdopen(fd, "rb") as stream:
        meta = os.fstat(stream.fileno())
        if not stat.S_ISREG(meta.st_mode) or meta.st_size > MAX_BYTES:
            raise ValueError("invalid_recording_file")
        digest, full = hashlib.sha256(), hashlib.sha256()
        frames, footer, total = [], None, 0
        for index in range(MAX_FRAMES + 3):
            raw = stream.readline(MAX_LINE + 1)
            if not raw:
                break
            total += len(raw)
            if total > MAX_BYTES or len(raw) > MAX_LINE or not raw.endswith(b"\n"):
                raise ValueError("invalid_recording_size")
            value = json.loads(raw)
            if not isinstance(value, dict) or footer is not None:
                raise ValueError("invalid_recording_layout")
            full.update(raw)
            if index == 0:
                if value != _header(binding):
                    raise ValueError("recording_model_or_joint_order_mismatch")
            elif value.get("type") == "complete":
                duration = value.get("duration_ns")
                if (set(value) != {"type", "frames", "sha256", "duration_ns"}
                        or type(value["frames"]) is not int or value["frames"] != len(frames)
                        or len(frames) < 2 or type(duration) is not int
                        or not frames[-1]["t_ns"] <= duration <= MAX_DURATION_NS):
                    raise ValueError("invalid_recording_footer")
                digest.update(str(duration).encode())
                if value["sha256"] != digest.hexdigest():
                    raise ValueError("recording_checksum_mismatch")
                footer = value
                continue
            else:
                if len(frames) >= MAX_FRAMES:
                    raise ValueError("trajectory_too_long")
                _check_frame(value, frames[-1] if frames else None, limits)
                frames.append(value)
            digest.update(raw)
        if footer is None or sum(frame["kind"] == "target" for frame in frames) < 2:
            raise ValueError("recording_incomplete")
    return {"filename": filename, "sha256": full.hexdigest(), "binding": binding,
            "joint_names": JOINT_NAMES.copy(), "frames": frames, "duration_ns": footer["duration_ns"]}


def list_recordings(directory):
    entries = []
    for path in Path(directory).glob("panther-*.jsonl"):
        if not FILENAME.fullmatch(path.name):
            continue
        try:
            meta = path.lstat()
        except FileNotFoundError:
            continue
        if stat.S_ISREG(meta.st_mode):
            entries.append((meta.st_mtime_ns, path.name, meta.st_size))
    entries.sort(reverse=True)
    return [{"filename": name, "bytes": size, "complete": True} for _, name, size in entries]


def _header(binding):
    return {"type": "header", "schema": SCHEMA, "joint_names": JOINT_NAMES, "units": UNITS, "binding": binding}


class TrajectoryRecorder:
    """Enqueue published targets; serialize and finalize away from the IK loop."""

    def __init__(self, directory, binding, limits, clock):
        self.directory = Path(directory)
        self.filename = "panther-" + uuid4().hex + ".jsonl"
        self.partial = self.directory / (self.filename + ".partial")
        self.clock = clock
        self.started_ns = clock()
        self._end_ns = None
        self._last = None
        self._count = 0
        self._complete = False
        self._error = None
        self._stopping = threading.Event()
        self._queue = queue.Queue(maxsize=256)
        self._lock = threading.Lock()
        self.thread = threading.Thread(target=self._write, args=(binding, limits), name="panther_trajectory_writer", daemon=True)
        self.thread.start()

    def _enqueue(self, frame):
        if self._stopping.is_set() or (self._last and frame["t_ns"] <= self._last["t_ns"]):
            return
        try:
            self._queue.put_nowait(frame)
            self._last = frame
        except queue.Full:
            self._error = "recording_queue_full"
            self._stopping.set()

    def capture(self, now_ns, target, feedback, grippers):
        with self._lock:
            self._enqueue({"type": "frame", "kind": "target", "t_ns": now_ns - self.started_ns,
                           "target_q": target, "feedback_q": feedback, "grippers": grippers})

    def pause(self, now_ns):
        with self._lock:
            if self._last and self._last["kind"] == "target":
                self._enqueue(dict(self._last, kind="hold", t_ns=now_ns - self.started_ns))

    def finish(self):
        with self._lock:
            if not self._stopping.is_set():
                self._end_ns = self.clock()
                self._stopping.set()

    @property
    def recording(self):
        return not self._stopping.is_set() and self.thread.is_alive()

    def status(self):
        with self._lock:
            stopping = self._stopping.is_set()
            active = self.thread.is_alive()
            return {"filename": self.filename if self._complete else self.partial.name, "frames": self._count,
                    "complete": self._complete, "error": self._error, "started_monotonic_ns": self.started_ns,
                    "recording": active and not stopping, "stopping": active and stopping}

    def wait(self, timeout=2.0):
        self.thread.join(timeout)
        return self.status()

    def _write(self, binding, limits):
        try:
            self.directory.mkdir(parents=True, exist_ok=True, mode=0o700)
            fd = os.open(self.partial, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600)
            with os.fdopen(fd, "wb") as stream:
                raw = _encode(_header(binding))
                stream.write(raw)
                digest, total, previous, targets = hashlib.sha256(raw), len(raw), None, 0
                while not self._stopping.is_set() or not self._queue.empty():
                    if self._error:
                        return
                    try:
                        frame = self._queue.get(timeout=0.05)
                    except queue.Empty:
                        if self.clock() - self.started_ns > MAX_DURATION_NS:
                            raise ValueError("recording_duration_limit")
                        continue
                    _check_frame(frame, previous, limits)
                    raw = _encode(frame)
                    total += len(raw)
                    if self._count >= MAX_FRAMES or total + MAX_LINE > MAX_BYTES or len(raw) > MAX_LINE:
                        raise ValueError("recording_size_limit")
                    stream.write(raw)
                    digest.update(raw)
                    previous = frame
                    targets += frame["kind"] == "target"
                    with self._lock:
                        self._count += 1
                if self._error:
                    return
                duration = self._end_ns - self.started_ns
                if targets < 2 or duration > MAX_DURATION_NS:
                    raise ValueError("recording_duration_or_count")
                digest.update(str(duration).encode())
                stream.write(_encode({"type": "complete", "frames": self._count, "duration_ns": duration,
                                      "sha256": digest.hexdigest()}))
                stream.flush()
                os.fsync(stream.fileno())
            os.replace(self.partial, self.directory / self.filename)
            with self._lock:
                self._complete = True
        except (OSError, ValueError, OverflowError) as exc:
            with self._lock:
                self._error = self._error or str(exc)
                self._stopping.set()
