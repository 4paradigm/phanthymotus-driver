"""A3 双臂遥操轨迹的采样与持久化。"""

from __future__ import annotations

import hashlib
import json
import math
import os
import re
import stat
import tempfile
from pathlib import Path
from uuid import uuid4

from common.teleop_contract import MAX_INPUT_AGE_NS


DEFAULT_RECORDING_DIR = "/opt/phanthy-motus/data/agibot-a3/recordings"
SCHEMA = "motus.a3.trajectory/1"
MAX_DURATION_NS = 30_000_000_000
MAX_FRAMES = 3001
MAX_BYTES = 2 * 1024 * 1024
MAX_JOINT_EXCURSION = 0.4  # rad，相对于每段轨迹的起点。
RECORDING_NAME = re.compile(r"a3-[0-9a-f]{32}\.json")


def _encode(value):
    return json.dumps(value, separators=(",", ":"), allow_nan=False).encode()


class TargetLimit(ValueError):
    """可恢复的目标范围限制，区别于反馈、求解和通信故障。"""

    def __init__(self, reason, **details):
        super().__init__(reason)
        self.details = details


def beyond_limit(value, maximum):
    # 矩阵旋转、角度相减和逐步求解在端点可能产生浮点舍入误差。
    return value > maximum + 1e-12


def exceeds_excursion(origin, positions):
    return any(beyond_limit(abs(q - start), MAX_JOINT_EXCURSION) for start, q in zip(origin, positions))


class Capture:
    """控制循环只追加成功下发的参考值，文件 IO 由卡片操作执行。"""

    def __init__(self):
        self.filename = f"a3-{uuid4().hex}.json"
        self.origin_ns = None
        self.frames = []
        self.reason = None

    def append(self, stamp_ns, positions):
        if self.reason is not None:
            return
        if self.origin_ns is None:
            self.origin_ns = stamp_ns
        elapsed_ns = stamp_ns - self.origin_ns
        if elapsed_ns > MAX_DURATION_NS or len(self.frames) >= MAX_FRAMES:
            self.reason = "recording_limit"
            return
        if self.frames and exceeds_excursion(self.frames[0][1], positions):
            self.reason = "recording_excursion_limit"
            return
        self.frames.append((elapsed_ns, tuple(positions)))

    def finish(self, reason):
        if self.reason is None:
            self.reason = reason

    def status(self):
        return {"filename": self.filename, "active": self.reason is None,
                "frames": len(self.frames), "reason": self.reason}


class TrajectoryStore:
    def __init__(self, directory, model_path, joint_limits, *, max_gap_ns, max_step):
        self.directory = Path(directory)
        self._model_path = Path(model_path)
        self._joint_limits = joint_limits
        self._max_gap_ns = max_gap_ns
        self._max_step = max_step

    def _header(self):
        return {"schema": SCHEMA, "model_sha256": hashlib.sha256(self._model_path.read_bytes()).hexdigest(),
                "joint_names": list(self._joint_limits)}

    def _validate_frames(self, frames):
        if not isinstance(frames, (list, tuple)) or not 2 <= len(frames) <= MAX_FRAMES:
            raise ValueError("trajectory_frame_count")
        limits = self._joint_limits.values()
        validated = []
        for frame in frames:
            if not isinstance(frame, (list, tuple)) or len(frame) != 2:
                raise ValueError("trajectory_frame")
            stamp_ns, values = frame
            if type(stamp_ns) is not int or not 0 <= stamp_ns <= MAX_DURATION_NS:
                raise ValueError("trajectory_time")
            if not isinstance(values, (tuple, list)) or len(values) != len(limits):
                raise ValueError("trajectory_joint_count")
            if any(type(q) not in (int, float) or not low <= q <= high or not math.isfinite(q)
                   for q, (low, high) in zip(values, limits)):
                raise ValueError("trajectory_joint_limit")
            values = tuple(values)
            if validated:
                previous_ns, previous = validated[-1]
                gap_ns = stamp_ns - previous_ns
                # 保留实际时间戳。长间隔仅允许所有关节指令完全不变，回放仍按原周期发令。
                if not 0 < gap_ns <= MAX_INPUT_AGE_NS or (gap_ns >= self._max_gap_ns and values != previous):
                    raise ValueError("trajectory_time_gap")
                if any(abs(q - prior) > self._max_step for q, prior in zip(values, previous)):
                    raise ValueError("trajectory_joint_step")
                if exceeds_excursion(validated[0][1], values):
                    raise ValueError("trajectory_joint_excursion")
            elif stamp_ns != 0:
                raise ValueError("trajectory_time_origin")
            validated.append((stamp_ns, values))
        return validated

    def names(self):
        return sorted(path.name for path in self.directory.glob("a3-*.json")
                      if RECORDING_NAME.fullmatch(path.name) and not path.is_symlink() and path.is_file())

    def inspect(self, filename):
        frames, checksum, binding = self.read(filename)
        duration = frames[-1][0] / 1e9
        sampled = frames[::math.ceil(len(frames) / 180)]
        if sampled[-1][0] != frames[-1][0]:
            sampled.append(frames[-1])
        # A3 仅录制成功下发的关节参考，预览中没有对应的实测关节角。
        preview = [{"t": stamp / 1e9, "kind": "target", "target_q": list(values), "feedback_q": None}
                   for stamp, values in sampled]
        return {"filename": filename, "frames": len(frames), "duration_s": duration,
                "start_joints_rad": dict(zip(self._joint_limits, frames[0][1])),
                "sha256": checksum, "binding": binding, "joint_names": binding["joint_names"],
                "duration_seconds": duration, "complete": True, "preview": preview}

    def save(self, capture):
        frames = self._validate_frames(capture.frames)
        value = {**self._header(), "frames": frames}
        value["sha256"] = hashlib.sha256(_encode(value)).hexdigest()
        raw = _encode(value)
        if len(raw) > MAX_BYTES:
            raise ValueError("trajectory_file_too_large")
        self.directory.mkdir(parents=True, exist_ok=True, mode=0o700)
        with tempfile.NamedTemporaryFile(dir=self.directory, delete=False) as handle:
            temporary = Path(handle.name)
            try:
                handle.write(raw)
                handle.flush()
                os.fsync(handle.fileno())
                os.replace(temporary, self.directory / capture.filename)
            finally:
                temporary.unlink(missing_ok=True)
        return {**capture.status(), "complete": True, "duration_s": frames[-1][0] / 1e9}

    def load(self, filename):
        frames, _, _ = self.read(filename)
        return frames

    def read(self, filename):
        if not isinstance(filename, str) or not RECORDING_NAME.fullmatch(filename):
            raise ValueError("invalid_trajectory_filename")
        fd = os.open(self.directory / filename, os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK)
        try:
            if not stat.S_ISREG(os.fstat(fd).st_mode):
                raise ValueError("invalid_trajectory_file")
            with os.fdopen(fd, "rb", closefd=False) as handle:
                raw = handle.read(MAX_BYTES + 1)
        finally:
            os.close(fd)
        if len(raw) > MAX_BYTES:
            raise ValueError("trajectory_file_too_large")
        value = json.loads(raw)
        if not isinstance(value, dict):
            raise ValueError("invalid_trajectory_file")
        checksum = value.pop("sha256", None)
        if checksum != hashlib.sha256(_encode(value)).hexdigest():
            raise ValueError("trajectory_checksum_mismatch")
        frames = value.pop("frames", None)
        if value != self._header():
            raise ValueError("trajectory_model_mismatch")
        return self._validate_frames(frames), checksum, value
