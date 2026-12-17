"""A3 双臂遥操轨迹的采样与持久化。"""

from __future__ import annotations

import fcntl
import hashlib
import io
import json
import math
import os
import re
import stat
import tempfile
from contextlib import contextmanager
from functools import lru_cache
from pathlib import Path
from uuid import uuid4

from common.teleop_contract import MAX_INPUT_AGE_NS


DEFAULT_RECORDING_DIR = "/opt/phanthy-motus/data/agibot-a3/recordings"
SCHEMA = "motus.a3.trajectory/1"
MAX_DURATION_NS = 600_000_000_000
MAX_FRAMES = 120_000
MAX_BYTES = 64 * 1024 * 1024
TRANSITION_PERIOD_NS = 10_000_000
TRANSITION_STEP_RAD = .005  # 0.5 rad/s，每 10 ms 一拍。
_TITLE = r"[\u3400-\u4dbf\u4e00-\u9fffA-Za-z0-9_ -]{1,48}"
RECORDING_NAME = re.compile(rf"a3-(?:(?P<title>{_TITLE})-)?(?P<id>[0-9a-f]{{32}})\.json")


def _recording_name(filename):
    match = RECORDING_NAME.fullmatch(filename) if isinstance(filename, str) else None
    if not match or (match["title"] and not match["title"].strip()):
        raise ValueError("invalid_trajectory_filename")
    return match


def _validated_title(title):
    title = title.strip() if isinstance(title, str) else ""
    if not re.fullmatch(_TITLE, title):
        raise ValueError("invalid_recording_title")
    return title


def _identity(meta, links=1):
    if not stat.S_ISREG(meta.st_mode) or meta.st_nlink != links:
        raise ValueError("invalid_trajectory_file")
    return meta.st_dev, meta.st_ino, meta.st_size, meta.st_mtime_ns, meta.st_ctime_ns


def _check_identity(fd, filename, expected):
    current = _identity(os.lstat(filename, dir_fd=fd))
    if current != expected:
        raise ValueError("recording_changed")
    return current


def _encode(value):
    return json.dumps(value, separators=(",", ":"), allow_nan=False).encode()


def _recording_parts(value):
    """按原字段顺序生成紧凑 JSON，保留最后的右花括号供校验和使用。"""
    yield b"{"
    for index, (key, item) in enumerate(value.items()):
        yield (b"," if index else b"") + _encode(key) + b":"
        if key != "frames" or not isinstance(item, (list, tuple)):
            yield _encode(item)
            continue
        # 十分钟的双臂录制有约 84 万个关节值。分批编码，避免同时构造多份完整 JSON。
        yield b"["
        for start in range(0, len(item), 256):
            if start:
                yield b","
            yield _encode(item[start:start + 256])[1:-1]
        yield b"]"


def _recording_checksum(value, output=None):
    digest = hashlib.sha256()
    for part in _recording_parts(value):
        digest.update(part)
        if output is not None:
            if output.tell() + len(part) > MAX_BYTES:
                raise ValueError("trajectory_file_too_large")
            output.write(part)
    digest.update(b"}")
    checksum = digest.hexdigest()
    if output is not None:
        tail = b',"sha256":' + _encode(checksum) + b"}"
        if output.tell() + len(tail) > MAX_BYTES:
            raise ValueError("trajectory_file_too_large")
        output.write(tail)
    return checksum


@lru_cache(maxsize=1)
def model_limits():
    from .teleop_kinematics import load_arm_model
    _, limits = load_arm_model()
    return limits


def trajectory_store(directory=DEFAULT_RECORDING_DIR):
    from .teleop_kinematics import JOINT_NAMES, MODEL
    limits = dict(zip(JOINT_NAMES, model_limits()))
    # 0.5 rad/s，每步最多按 20 ms 积分。
    return TrajectoryStore(directory, MODEL, limits, max_gap_ns=30_000_000, max_step=.010000001)


class Capture:
    """控制循环只追加成功下发的参考值，文件 IO 由卡片操作执行。"""

    def __init__(self, teaching_mapping=None):
        self.filename = f"a3-{uuid4().hex}.json"
        self.teaching_mapping = teaching_mapping
        self.last_mapping = teaching_mapping
        self.origin_ns = None
        self.frames = []
        self.reason = None
        self.paused = False
        self._joins = {}
        self._transition_frames = 0

    def pause(self):
        if self.reason is None and self.frames:
            self.paused = True

    def append(self, stamp_ns, positions):
        if self.reason is not None:
            return
        if self.origin_ns is None:
            self.origin_ns = stamp_ns
        elapsed_ns = stamp_ns - self.origin_ns
        positions = tuple(positions)
        steps = 1
        if self.paused:
            # 仅替换松握接点处的空白，随后各帧保留真实发令间隔。
            prior_ns, prior = self.frames[-1]
            if elapsed_ns <= prior_ns:
                return self.finish("recording_resume_time_invalid")
            delta = max(abs(q - p) for p, q in zip(prior, positions))
            # 三次平滑插值的最大斜率是 1.5。单步可达时无需插入过渡帧。
            if delta > TRANSITION_STEP_RAD:
                steps = math.ceil(1.5 * delta / TRANSITION_STEP_RAD)
            elapsed_ns = prior_ns + steps * TRANSITION_PERIOD_NS
        if elapsed_ns > MAX_DURATION_NS or len(self.frames) + self._transition_frames + steps > MAX_FRAMES:
            return self.finish("recording_limit")
        if self.paused:
            self.origin_ns = stamp_ns - elapsed_ns
            if steps > 1:
                self._joins[len(self.frames)] = steps
                self._transition_frames += steps - 1
            self.paused = False
        self.frames.append((elapsed_ns, positions))

    def frames_for_save(self):
        """只在已标记的松握接点补过渡点。普通间隔仍交给文件校验直接检查。"""
        if not self._joins:
            return self.frames
        result = []
        for index, frame in enumerate(self.frames):
            if index in self._joins:
                steps = self._joins[index]
                _, target = frame
                prior_ns, prior = self.frames[index - 1]
                for i in range(1, steps):
                    u = i / steps
                    weight = u * u * (3 - 2 * u)
                    result.append((prior_ns + i * TRANSITION_PERIOD_NS,
                                   tuple(p + (q - p) * weight for p, q in zip(prior, target))))
            result.append(frame)
        return result

    def finish(self, reason):
        if self.reason is None:
            self.reason = reason
            self.paused = False

    def status(self):
        return {"filename": self.filename, "active": self.reason is None,
                "paused": self.paused, "frames": len(self.frames) + self._transition_frames,
                "reason": self.reason, "sent_frames": len(self.frames), "transition_frames": self._transition_frames,
                "duration_s": self.frames[-1][0] / 1e9 if self.frames else 0.}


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

    @contextmanager
    def _folder(self, *, write=False):
        fd = os.open(self.directory, os.O_RDONLY | os.O_DIRECTORY | os.O_NOFOLLOW)
        try:
            # 协调进程和工作台共用目录。重名检查和最终变更须在同一把锁内完成。
            fcntl.flock(fd, fcntl.LOCK_EX if write else fcntl.LOCK_SH)
            yield fd
        finally:
            os.close(fd)

    @staticmethod
    def title(filename):
        return (_recording_name(filename)["title"] or "").strip()

    def _names(self, fd, *, exclude=None, title=None):
        names = []
        for name in os.listdir(fd):
            try:
                display = self.title(name)
                if name == exclude or (title is not None and display != title):
                    continue
                _identity(os.lstat(name, dir_fd=fd))
            except (FileNotFoundError, ValueError):
                continue
            names.append(name)
        return sorted(names)

    def names(self):
        try:
            with self._folder() as fd:
                return self._names(fd)
        except FileNotFoundError:
            return []

    def conflicts(self, filename, title):
        _recording_name(filename)
        title = _validated_title(title)
        with self._folder() as fd:
            _identity(os.lstat(filename, dir_fd=fd))
            return self._names(fd, exclude=filename, title=title)

    def identity(self, filename):
        _recording_name(filename)
        with self._folder() as fd:
            return _identity(os.lstat(filename, dir_fd=fd))

    def rename(self, filename, title, expected_identity):
        match = _recording_name(filename)
        title = _validated_title(title)
        target = f"a3-{title}-{match['id']}.json"
        with self._folder(write=True) as fd:
            matches = self._names(fd, exclude=filename, title=title)
            original = _check_identity(fd, filename, expected_identity)
            if self.title(filename) == title:
                return filename
            if matches:
                raise ValueError("recording_name_exists")
            try:
                os.link(filename, target, src_dir_fd=fd, dst_dir_fd=fd, follow_symlinks=False)
            except FileExistsError as exc:
                raise ValueError("recording_name_exists") from exc
            linked = os.lstat(target, dir_fd=fd)
            try:
                # link 会更新 ctime。新旧名称必须仍然指向同一个已确认的文件。
                current = _identity(linked, links=2)
                if current[:-1] != original[:-1] or _identity(os.lstat(filename, dir_fd=fd), links=2) != current:
                    raise ValueError("recording_changed")
                os.unlink(filename, dir_fd=fd)
            except Exception:
                # 回滚只清理本次建立的链接，不能误删被替换的新文件或最后一个名称。
                remaining = os.lstat(target, dir_fd=fd)
                if remaining.st_nlink > 1 and os.path.samestat(remaining, linked):
                    os.unlink(target, dir_fd=fd)
                raise
        return target

    def overwrite(self, filename, target, expected_identity, target_identity):
        _recording_name(filename)
        title = self.title(target)
        if not title or filename == target or expected_identity == target_identity:
            raise ValueError("invalid_overwrite_target")
        with self._folder(write=True) as fd:
            matches = self._names(fd, exclude=filename, title=title)
            # 扫描后再检查两份文件，确认期间换过内容或身份都不能覆盖。
            _check_identity(fd, filename, expected_identity)
            _check_identity(fd, target, target_identity)
            if matches != [target]:
                raise ValueError("recording_name_exists")
            os.replace(filename, target, src_dir_fd=fd, dst_dir_fd=fd)
        return target

    def delete(self, filename, expected_identity):
        _recording_name(filename)
        with self._folder(write=True) as fd:
            _check_identity(fd, filename, expected_identity)
            os.unlink(filename, dir_fd=fd)

    def compatibility(self):
        from common.skill_workbench.package import SCHEMA as PACKAGE_SCHEMA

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
        output = io.BytesIO()
        _recording_checksum({**binding, "frames": frames}, output)
        return output.getvalue()

    def import_recording(self, manifest, data):
        from .teleop_kinematics import ARM_REFERENCE_LIMIT_RAD_S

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
        # A small joint step can still encode a very high rate at a short interval.
        # Only apply this admission check to new imports. Replay independently
        # limits every reference, including those from historical local files.
        for (t0, start), (t1, end) in zip(capture.frames, capture.frames[1:]):
            limit = ARM_REFERENCE_LIMIT_RAD_S * (t1 - t0) / 1e9
            if any(abs(q - p) > limit + 1e-12 for p, q in zip(start, end)):
                raise ValueError("imported_trajectory_speed_limit")
        self.save(capture)
        return capture.filename

    def inspect(self, filename):
        from .teleop_replay import recording_speed_bounds

        frames, checksum, binding = self.read(filename)
        minimum, maximum = recording_speed_bounds(frames)
        duration = frames[-1][0] / 1e9
        sampled = frames[::math.ceil(len(frames) / 180)]
        if sampled[-1][0] != frames[-1][0]:
            sampled.append(frames[-1])
        # 预览是下发的关节参考与续录衔接帧，没有对应的实测关节角。
        preview = [{"t": stamp / 1e9, "kind": "target", "target_q": list(values), "feedback_q": None}
                   for stamp, values in sampled]
        return {"filename": filename, "frames": len(frames), "duration_s": duration,
                "min_speed_scale": minimum, "max_speed_scale": maximum,
                "start_joints_rad": dict(zip(self._joint_limits, frames[0][1])),
                "sha256": checksum, "binding": binding, "joint_names": binding["joint_names"],
                "duration_seconds": duration, "complete": True, "preview": preview}

    def save(self, capture):
        _recording_name(capture.filename)
        frames = self._validate_frames(capture.frames_for_save())
        self.directory.mkdir(parents=True, exist_ok=True, mode=0o700)
        with tempfile.NamedTemporaryFile(dir=self.directory, delete=False) as handle:
            temporary = Path(handle.name)
            try:
                _recording_checksum({**self._header(), "frames": frames}, handle)
                handle.flush()
                os.fsync(handle.fileno())
                with self._folder(write=True) as fd:
                    os.replace(temporary.name, capture.filename, src_dir_fd=fd, dst_dir_fd=fd)
            finally:
                temporary.unlink(missing_ok=True)
        return {**capture.status(), "complete": True, "frames": len(frames),
                "duration_s": frames[-1][0] / 1e9}

    def load(self, filename):
        frames, _, _ = self.read(filename)
        return frames

    def read(self, filename):
        _recording_name(filename)
        with self._folder() as directory:
            fd = os.open(filename, os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK, dir_fd=directory)
        try:
            meta = os.fstat(fd)
            _identity(meta)
            if meta.st_size > MAX_BYTES:
                raise ValueError("trajectory_file_too_large")
            with os.fdopen(fd, "rb", closefd=False) as handle:
                raw = handle.read(meta.st_size + 1)
                if len(raw) != meta.st_size:
                    raise ValueError("invalid_trajectory_file")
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
        if checksum != _recording_checksum(value):
            raise ValueError("trajectory_checksum_mismatch")
        frames = value.pop("frames", None)
        if value != self._header():
            raise ValueError("trajectory_model_mismatch")
        return self._validate_frames(frames), checksum, value
