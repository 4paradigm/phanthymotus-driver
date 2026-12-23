"""Persistent timestamped TRON2 teach recordings named by the user.

Mirrors the Dobot CRA TrajectoryStore contract (NFC-normalized names mapped to
atomic SHA-256 directories, raw capture log, resampled uniform grid with
SHA-256 integrity verification, and startup recovery for interrupted takes)
while validating TRON2's 16 native upper-limb joint angles (radians) and
optional paired normalized gripper openings.
"""

from __future__ import annotations

import hashlib
import json
import math
import os
import threading
import unicodedata
from datetime import datetime
from pathlib import Path

from vendor import ARM_LOWER, ARM_UPPER, HEAD_RAD_LIMITS

SAMPLE_MS = 50
MAX_POINTS = 10000
MAX_BYTES = 32 * 1024 * 1024
DEFAULT_MAX_RECORDING_S = 120.0
MAX_RECORDING_S_LIMIT = 300.0

SERVO_LOWER = tuple(ARM_LOWER) + tuple(low for low, _ in HEAD_RAD_LIMITS)
SERVO_UPPER = tuple(ARM_UPPER) + tuple(high for _, high in HEAD_RAD_LIMITS)


def check_joints(values) -> list[float]:
    """Validate 16 native upper-limb radians (left 7, right 7, head pitch/yaw)."""
    if not isinstance(values, (list, tuple)) or len(values) != 16:
        raise ValueError('16 upper-limb joint angles in radians are required')
    out: list[float] = []
    for value, low, high in zip(values, SERVO_LOWER, SERVO_UPPER):
        if isinstance(value, bool) or not isinstance(value, (int, float)) \
                or not math.isfinite(value) or not low <= value <= high:
            raise ValueError('joint angles must be finite and within TRON2 DACH limits')
        out.append(float(value))
    return out


def check_grippers(values) -> list[float] | None:
    """Validate optional paired normalized gripper openings [left, right] in [0, 1]."""
    if values is None:
        return None
    if not isinstance(values, (list, tuple)) or len(values) != 2:
        raise ValueError('grippers must be a 2-element list [left, right] in [0, 1]')
    out: list[float] = []
    for value in values:
        if isinstance(value, bool) or not isinstance(value, (int, float)) \
                or not math.isfinite(value) or not 0.0 <= value <= 1.0:
            raise ValueError('gripper openings must be finite numbers in [0, 1]')
        out.append(float(value))
    return out


def atomic_json(path: Path, value) -> None:
    """Atomically persist JSON without NaN/Infinity."""
    temporary = path.with_name(path.name + '.tmp')
    with temporary.open('w', encoding='utf-8') as handle:
        json.dump(value, handle, ensure_ascii=False, allow_nan=False, separators=(',', ':'))
        handle.flush()
        os.fsync(handle.fileno())
    os.replace(temporary, path)


def resample_raw_samples(raw_samples: list[dict], *, sample_ms: int = SAMPLE_MS,
                         max_points: int = MAX_POINTS) -> list[dict]:
    """Resample monotonic timestamped raw samples onto a uniform `sample_ms` grid."""
    if not isinstance(sample_ms, int) or isinstance(sample_ms, bool) or not 10 <= sample_ms <= 500:
        raise ValueError('sample_ms must be an integer between 10 and 500')
    if not raw_samples:
        raise ValueError('recording captured no samples')

    points: list[dict] = []
    previous: dict | None = None
    for raw in raw_samples:
        t_ms = raw.get('time_ms')
        if isinstance(t_ms, bool) or not isinstance(t_ms, (int, float)) or not math.isfinite(t_ms) or t_ms < 0:
            raise ValueError('invalid raw sample timestamp')
        joints = check_joints(raw.get('joints_rad'))
        grippers = check_grippers(raw.get('grippers'))
        entry = {'time_ms': float(t_ms), 'joints_rad': joints, 'grippers': grippers}
        if previous is None:
            if entry['time_ms'] != 0.0:
                raise ValueError('first raw sample must start at time_ms=0')
            points.append({'time_ms': 0, 'joints_rad': joints, 'grippers': grippers})
        else:
            if entry['time_ms'] <= previous['time_ms']:
                raise ValueError('raw sample timestamps must strictly increase')
            span = entry['time_ms'] - previous['time_ms']
            while len(points) < max_points and len(points) * sample_ms <= entry['time_ms']:
                target_ms = len(points) * sample_ms
                alpha = (target_ms - previous['time_ms']) / span
                interp_q = [a + alpha * (b - a)
                            for a, b in zip(previous['joints_rad'], entry['joints_rad'])]
                check_joints(interp_q)
                if previous['grippers'] is not None and entry['grippers'] is not None:
                    interp_g = [a + alpha * (b - a)
                                for a, b in zip(previous['grippers'], entry['grippers'])]
                    check_grippers(interp_g)
                else:
                    interp_g = entry['grippers'] if entry['grippers'] is not None else previous['grippers']
                points.append({'time_ms': target_ms, 'joints_rad': interp_q, 'grippers': interp_g})
        previous = entry

    if len(points) < 2:
        raise ValueError(f'recording needs at least two samples ({sample_ms} ms apart)')
    return points


class TrajectoryStore:
    """One directory per trajectory name, addressed by SHA-256[:32] of NFC name."""

    def __init__(self, directory: str | Path):
        self.root = Path(directory).expanduser().resolve()
        self._lock = threading.RLock()
        self._recovered = False

    @staticmethod
    def normalize(name) -> str:
        if not isinstance(name, str):
            raise ValueError('name must contain 1..80 printable characters')
        normalized = unicodedata.normalize('NFC', name).strip()
        if not normalized or len(normalized) > 80 or any(ord(c) < 32 or ord(c) == 127 for c in normalized):
            raise ValueError('name must contain 1..80 printable characters')
        return normalized

    def _directory(self, name: str) -> Path:
        digest = hashlib.sha256(self.normalize(name).encode('utf-8')).hexdigest()[:32]
        path = self.root / digest
        if path.is_symlink():
            raise ValueError('trajectory directory may not be a symlink')
        return path

    def exists(self, name: str) -> bool:
        return self._directory(name).exists()

    def check_new(self, name: str) -> str:
        normalized = self.normalize(name)
        if self.exists(normalized):
            raise ValueError(f'trajectory name already exists: {normalized}')
        return normalized

    @staticmethod
    def _read(path: Path) -> dict:
        if path.is_symlink() or not path.is_file() or path.stat().st_size > MAX_BYTES:
            raise ValueError('invalid or oversized trajectory file')
        parsed = json.loads(path.read_text(encoding='utf-8'))
        if not isinstance(parsed, dict):
            raise ValueError('trajectory metadata must be a JSON object')
        return parsed

    def recover(self) -> None:
        with self._lock:
            if self._recovered:
                return
            self.root.mkdir(parents=True, exist_ok=True)
            for path in self.root.glob('*/manifest.json'):
                if path.parent.is_symlink() or path.is_symlink():
                    continue
                try:
                    record = self._read(path)
                    if record.get('state') == 'recording':
                        record.update(state='incomplete', end_reason='interrupted',
                                      reason='driver restarted during recording')
                        atomic_json(path, record)
                except (ValueError, OSError):
                    continue
            self._recovered = True

    def create(self, name: str, *, robot_serial: str, config_mode: str = 'upper_limb',
               sample_ms: int = SAMPLE_MS, include_gripper: bool = True) -> dict:
        normalized = self.normalize(name)
        self.recover()
        with self._lock:
            directory = self._directory(normalized)
            try:
                directory.mkdir()
            except FileExistsError:
                raise ValueError(f'trajectory name already exists: {normalized}') from None
            now = datetime.now().astimezone()
            record = {
                'name': normalized,
                'version': 1,
                'robot_serial': robot_serial or '',
                'config_mode': config_mode,
                'state': 'recording',
                'recorded_at': now.isoformat(timespec='seconds'),
                'created_at_ms': int(now.timestamp() * 1000),
                'sample_ms': int(sample_ms),
                'include_gripper': bool(include_gripper),
                'point_count': 0,
                'duration_s': 0.0,
            }
            atomic_json(directory / 'manifest.json', record)
            return record

    def raw_path(self, name: str) -> Path:
        return self._directory(name) / 'raw.jsonl'

    def load(self, name: str) -> dict:
        self.recover()
        with self._lock:
            path = self._directory(name) / 'manifest.json'
            if not path.exists():
                raise ValueError(f'trajectory not found: {self.normalize(name)}')
            return self._read(path)

    def save(self, record: dict) -> None:
        with self._lock:
            atomic_json(self._directory(record['name']) / 'manifest.json', record)

    def save_samples(self, record: dict, points: list[dict], *, sample_ms: int = SAMPLE_MS) -> dict:
        with self._lock:
            directory = self._directory(record['name'])
            data = {'version': 1, 'sample_ms': int(sample_ms), 'joint_count': 16, 'points': points}
            path = directory / 'samples.json'
            atomic_json(path, data)
            digest = hashlib.sha256(path.read_bytes()).hexdigest()
            record['sample_ms'] = int(sample_ms)
            record['point_count'] = len(points)
            record['duration_s'] = round((len(points) - 1) * sample_ms / 1000.0, 3) if points else 0.0
            record['samples_sha256'] = digest
            self.save(record)
            return record

    def samples(self, name: str) -> dict:
        record = self.load(name)
        if record.get('state') != 'recorded':
            raise ValueError(f"trajectory is not complete: {record.get('reason', record.get('state'))}")
        path = self._directory(name) / 'samples.json'
        if path.is_symlink() or not path.is_file() or path.stat().st_size > MAX_BYTES:
            raise ValueError('invalid or oversized trajectory samples file')
        raw_bytes = path.read_bytes()
        if hashlib.sha256(raw_bytes).hexdigest() != record.get('samples_sha256'):
            raise ValueError('recorded trajectory checksum mismatch')
        data = json.loads(raw_bytes.decode('utf-8'))
        if not isinstance(data, dict):
            raise ValueError('trajectory samples must be a JSON object')
        sample_ms = data.get('sample_ms', record.get('sample_ms', SAMPLE_MS))
        if isinstance(sample_ms, bool) or not isinstance(sample_ms, int) or not 10 <= sample_ms <= 500:
            raise ValueError('invalid trajectory sample_ms')
        points = data.get('points')
        if not isinstance(points, list) or not 2 <= len(points) <= MAX_POINTS:
            raise ValueError('trajectory requires 2..10000 points')
        for index, point in enumerate(points):
            if not isinstance(point, dict) or point.get('time_ms') != index * sample_ms:
                raise ValueError('trajectory sampling times are not uniformly spaced')
            check_joints(point.get('joints_rad'))
            check_grippers(point.get('grippers'))
        return data

    def playback(self, name: str, *, robot_serial: str, config_mode: str = 'upper_limb') -> tuple[dict, dict]:
        data = self.samples(name)
        record = self.load(name)
        if record.get('config_mode') != config_mode:
            raise ValueError(f"trajectory config_mode mismatch: expected {config_mode}")
        recorded_serial = record.get('robot_serial') or ''
        if recorded_serial and robot_serial and recorded_serial != robot_serial:
            raise ValueError('trajectory belongs to a different TRON2 robot')
        return record, data

    def list_trajectories(self) -> list[dict]:
        self.recover()
        records: list[dict] = []
        with self._lock:
            for path in sorted(self.root.glob('*/manifest.json')):
                try:
                    record = self._read(path)
                    if path.parent != self._directory(record['name']):
                        continue
                    records.append(self.summary(record))
                except (KeyError, ValueError, OSError):
                    continue
        return sorted(records, key=lambda item: (item.get('recorded_at', ''), item.get('created_at_ms', 0)),
                      reverse=True)

    @staticmethod
    def summary(record: dict) -> dict:
        keys = ('name', 'state', 'end_reason', 'recorded_at', 'sample_ms', 'duration_s',
                'point_count', 'include_gripper', 'reason', 'note')
        return {key: record[key] for key in keys if key in record}

    def delete(self, name: str) -> dict:
        record = self.load(name)
        if record.get('state') == 'recording':
            raise ValueError('stop recording before deleting it')
        self.discard(name)
        return {'name': record['name'], 'state': 'deleted'}

    def discard(self, name: str) -> None:
        with self._lock:
            directory = self._directory(name)
            if not directory.exists():
                return
            files = ('raw.jsonl', 'samples.json', 'manifest.json',
                     'manifest.json.tmp', 'samples.json.tmp')
            if any((directory / item).is_symlink() for item in files):
                raise ValueError('trajectory files may not be symlinks')
            for item in files:
                (directory / item).unlink(missing_ok=True)
            try:
                directory.rmdir()
            except OSError:
                pass
