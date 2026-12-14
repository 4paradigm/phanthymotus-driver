"""A3 双臂遥操轨迹的采样与持久化。"""

from __future__ import annotations

import hashlib
import json
import math
import os
import re
import stat
import tempfile
from functools import lru_cache
from pathlib import Path
from uuid import uuid4

from common.teleop_contract import MAX_INPUT_AGE_NS


DEFAULT_RECORDING_DIR = "/opt/phanthy-motus/data/agibot-a3/recordings"
SCHEMA = "motus.a3.trajectory/1"
MAX_DURATION_NS = 30_000_000_000
MAX_FRAMES = 3001
MAX_BYTES = 2 * 1024 * 1024
RECORDING_NAME = re.compile(r"a3-[0-9a-f]{32}\.json")


def _encode(value):
    return json.dumps(value, separators=(",", ":"), allow_nan=False).encode()


def _recording_bytes(binding, frames):
    value = {**binding, "frames": frames}
    value["sha256"] = hashlib.sha256(_encode(value)).hexdigest()
    raw = _encode(value)
    if len(raw) > MAX_BYTES:
        raise ValueError("trajectory_file_too_large")
    return raw


@lru_cache(maxsize=1)
def model_limits():
    from .teleop_kinematics import JOINT_NAMES, MODEL, MODEL_SHA256, POSITION_LIMITS
    import xml.etree.ElementTree as ET

    raw = MODEL.read_bytes()
    if hashlib.sha256(raw).hexdigest() != MODEL_SHA256:
        raise ValueError("a3_model_hash_mismatch")
    model = {joint.get("name"): joint.find("limit") for joint in ET.fromstring(raw).findall("joint")}
    return tuple((max(lo, float(model[name].get("lower"))), min(hi, float(model[name].get("upper"))))
                 for name, (lo, hi) in zip(JOINT_NAMES, POSITION_LIMITS))


def trajectory_store(directory=DEFAULT_RECORDING_DIR):
    from .teleop_kinematics import JOINT_NAMES, MODEL
    limits = dict(zip(JOINT_NAMES, model_limits()))
    # 与 #699 相同，0.5 rad/s，每步最多按 20 ms 积分。
    return TrajectoryStore(directory, MODEL, limits, max_gap_ns=30_000_000, max_step=.010000001)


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
                if not 0 < gap_ns <= MAX_INPUT_AGE_NS or (gap_ns > self._max_gap_ns and values != previous):
                    raise ValueError("trajectory_time_gap")
                if any(abs(q - prior) > self._max_step for q, prior in zip(values, previous)):
                    raise ValueError("trajectory_joint_step")
            elif stamp_ns != 0:
                raise ValueError("trajectory_time_origin")
            validated.append((stamp_ns, values))
        return validated

    def names(self):
        return sorted(path.name for path in self.directory.glob("a3-*.json")
                      if RECORDING_NAME.fullmatch(path.name) and not path.is_symlink() and path.is_file())

    def compatibility(self):
        from unitree.g1.skill_workbench.package import SCHEMA as PACKAGE_SCHEMA

        binding = self._header()
        return {"manufacturer": "agibot", "model": "A3", "variant": "A3_ULTRA_T3D0",
                "labels": ["智元 A3 Ultra T3D0", "双臂", "14 关节"],
                "scope": "dual_arm", "end_effectors": "palm",
                "joint_names": binding["joint_names"], "model_sha256": binding["model_sha256"],
                "driver": "agibot/A3", "tool": "a3_teaching", "package_api": PACKAGE_SCHEMA,
                "recording_schema": SCHEMA, "driver_version": os.environ.get("IMAGE_TAG", "unknown"),
                "requires_local_trial": True}

    def export_recording(self, recording):
        frames, checksum, binding = self.read(recording["filename"])
        if checksum != recording["sha256"]:
            raise ValueError("recording_changed_record_again")
        return _recording_bytes(binding, frames)

    def import_recording(self, manifest, data):
        current, required = self.compatibility(), manifest["compatibility"]
        fields = current.keys() - {"driver_version", "labels"}
        if not fields <= required.keys():
            raise ValueError("invalid_package_compatibility")
        for key in fields:
            if type(required[key]) is not type(current[key]) or required[key] != current[key]:
                raise ValueError("incompatible_robot_" + key)
        if manifest["recording"]["schema"] != SCHEMA:
            raise ValueError("incompatible_recording_schema")
        # 包内没有本机文件名。沿用录制的校验和原子保存流程，为每次导入分配新文件。
        capture = Capture()
        capture.frames, _, _ = self._decode(data)
        self.save(capture)
        return capture.filename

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
        raw = _recording_bytes(self._header(), frames)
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
        return self._decode(raw)

    def _decode(self, raw):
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
