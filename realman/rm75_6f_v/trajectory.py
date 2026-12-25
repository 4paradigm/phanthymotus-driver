"""Persistent timestamped 7-DOF recordings named by the user, played back via CANFD passthrough.

Recordings stay local (uniform 50 ms joint samples in degrees) and are never
uploaded to the controller, so both Gen-3 and Gen-4 RM75 controllers behave
identically.
"""

from __future__ import annotations

from datetime import datetime
import hashlib
import json
import math
import os
from pathlib import Path
import sys
import threading
import time
import unicodedata

try:
    import hardware as _hardware
except ModuleNotFoundError as exc:
    if exc.name != "hardware":
        raise
    from realman.rm75_6f_v import hardware as _hardware
    sys.modules["hardware"] = _hardware

JOINT_LIMITS_DEG = _hardware.JOINT_LIMITS_DEG
JOINT_MAX_SPEED_DEG_S = _hardware.JOINT_MAX_SPEED_DEG_S
JOINT_MAX_ACCEL_DEG_S2 = _hardware.JOINT_MAX_ACCEL_DEG_S2

ARM_DOF = len(JOINT_LIMITS_DEG)
SAMPLE_MS = 50
MAX_POINTS = 10000
MAX_BYTES = 32 * 1024 * 1024
REST_SPEED_DEG_S = 0.5
MIN_RAW_JUMP_GUARD_DEG = 1.0


def _extract_joint_row(point, limits=None) -> list[float]:
    raw = point.get("joints_deg") if isinstance(point, dict) else point
    return check_joints(raw, limits=limits)


def analyze_trajectory_dynamics(
    points: list,
    *,
    sample_ms: int = SAMPLE_MS,
    limits=None,
) -> dict:
    """Compute per-joint peak angular speed and acceleration across uniform samples."""
    if not isinstance(points, list) or len(points) < 2:
        raise ValueError("trajectory requires at least 2 points for dynamic analysis")
    dt = float(sample_ms) / 1000.0
    if dt <= 0:
        raise ValueError("sample_ms must be positive")

    rows = [_extract_joint_row(point, limits=limits) for point in points]
    peak_speed = [0.0] * ARM_DOF
    peak_accel = [0.0] * ARM_DOF
    peak_speed_ratio = 0.0
    peak_accel_ratio = 0.0

    prev_dq: list[float] | None = None
    for idx in range(1, len(rows)):
        curr_dq = [rows[idx][j] - rows[idx - 1][j] for j in range(ARM_DOF)]
        for j, dq in enumerate(curr_dq):
            spd = abs(dq) / dt
            if spd > peak_speed[j]:
                peak_speed[j] = spd
            ratio = spd / JOINT_MAX_SPEED_DEG_S[j]
            if ratio > peak_speed_ratio:
                peak_speed_ratio = ratio
        if prev_dq is not None:
            for j in range(ARM_DOF):
                acc = abs(curr_dq[j] - prev_dq[j]) / (dt * dt)
                if acc > peak_accel[j]:
                    peak_accel[j] = acc
                a_ratio = acc / JOINT_MAX_ACCEL_DEG_S2[j]
                if a_ratio > peak_accel_ratio:
                    peak_accel_ratio = a_ratio
        prev_dq = curr_dq

    return {
        "peak_joint_speed_deg_s": [round(v, 3) for v in peak_speed],
        "max_speed_deg_s": round(max(peak_speed, default=0.0), 3),
        "peak_speed_ratio": round(peak_speed_ratio, 4),
        "peak_joint_accel_deg_s2": [round(v, 3) for v in peak_accel],
        "max_accel_deg_s2": round(max(peak_accel, default=0.0), 3),
        "peak_accel_ratio": round(peak_accel_ratio, 4),
    }


def analyze_recording(points, *, max_speed_percent=100.0, limits=None):
    """Archive measured acceleration. Only playback commands have a speed multiplier."""
    if not 0 < max_speed_percent <= 100 or not 2 <= len(points) <= MAX_POINTS:
        raise ValueError("invalid capture speed limit or sample count")
    rows = [_extract_joint_row(point, limits=limits) for point in points]
    for a, b in zip(rows, rows[1:]):
        for j, bound in enumerate(JOINT_MAX_SPEED_DEG_S):
            if abs(b[j] - a[j]) * 1000 / SAMPLE_MS > bound * max_speed_percent / 100 + 1e-6:
                raise ValueError(f"trajectory joint{j + 1} velocity exceeds recording limit")
    return analyze_trajectory_dynamics(rows, limits=limits)


def validate_trajectory_dynamics(
    points: list,
    *,
    speed_multiplier: float = 1.0,
    max_speed_percent: float = 100.0,
    max_accel_percent: float = 100.0,
    sample_ms: int = SAMPLE_MS,
    limits=None,
) -> dict:
    """Reject trajectories exceeding per-joint velocity, acceleration, or reversal limits."""
    if not math.isfinite(speed_multiplier) or speed_multiplier <= 0:
        raise ValueError("speed_multiplier must be a positive finite number")
    if not math.isfinite(max_speed_percent) or not 0 < max_speed_percent <= 100.0:
        raise ValueError("max_speed_percent must be within (0, 100]")
    if not math.isfinite(max_accel_percent) or not 0 < max_accel_percent <= 100.0:
        raise ValueError("max_accel_percent must be within (0, 100]")
    if not isinstance(points, list) or not 2 <= len(points) <= MAX_POINTS:
        raise ValueError(f"trajectory requires 2..{MAX_POINTS} points")

    dt = float(sample_ms) / 1000.0
    speed_ratio = float(max_speed_percent) / 100.0
    accel_ratio = float(max_accel_percent) / 100.0
    rows = [_extract_joint_row(point, limits=limits) for point in points]

    prev_dq: list[float] | None = None
    for idx in range(1, len(rows)):
        t_s = idx * dt
        curr_dq = [rows[idx][j] - rows[idx - 1][j] for j in range(ARM_DOF)]
        for j, dq in enumerate(curr_dq):
            allowed_v = JOINT_MAX_SPEED_DEG_S[j] * speed_ratio
            actual_v = (abs(dq) / dt) * speed_multiplier
            if actual_v > allowed_v + 1e-6:
                raw_v = abs(dq) / dt
                max_safe_mult = allowed_v / max(1e-6, raw_v)
                raise ValueError(
                    f"trajectory joint{j + 1} velocity {actual_v:.2f} deg/s at {t_s:.2f} s "
                    f"(step {abs(dq):.2f} deg / {sample_ms} ms at {speed_multiplier:g}x) "
                    f"exceeds limit {allowed_v:.2f} deg/s ({max_speed_percent:g}% of {JOINT_MAX_SPEED_DEG_S[j]:g} deg/s; "
                    f"max safe multiplier <= {max_safe_mult:.2f}x)"
                )
        if prev_dq is not None:
            for j in range(ARM_DOF):
                allowed_a = JOINT_MAX_ACCEL_DEG_S2[j] * accel_ratio
                actual_a = (abs(curr_dq[j] - prev_dq[j]) / (dt * dt)) * (speed_multiplier ** 2)
                if actual_a > allowed_a + 1e-6:
                    reversal = prev_dq[j] * curr_dq[j] < -1e-6
                    kind = "sudden direction reversal / acceleration spike" if reversal else "acceleration"
                    raise ValueError(
                        f"trajectory joint{j + 1} {kind} {actual_a:.1f} deg/s^2 at {t_s:.2f} s "
                        f"({speed_multiplier:g}x) exceeds limit {allowed_a:.1f} deg/s^2 "
                        f"({max_accel_percent:g}% of {JOINT_MAX_ACCEL_DEG_S2[j]:g} deg/s^2)"
                    )
        prev_dq = curr_dq

    return analyze_trajectory_dynamics(rows, sample_ms=sample_ms, limits=limits)


def plan_playback_schedule(
    points: list,
    *,
    speed_multiplier: float = 1.0,
    max_speed_percent: float = 100.0,
    max_accel_percent: float = 100.0,
    max_speed_deg_s: list[float] | tuple[float, ...] | None = None,
    max_accel_deg_s2: list[float] | tuple[float, ...] | None = None,
    sample_ms: int = SAMPLE_MS,
    limits=None,
) -> dict:
    """Compute a path-preserving time-optimal playback rate schedule `segment_rates`.

    Every recorded waypoint is preserved with zero spatial distortion:
    - Corrupted/teleported recordings exceeding raw RM75 capture velocity limits
      still fail closed via `analyze_recording`.
    - Segments within mechanical limits run at full `speed_multiplier` (e.g. 1x, 1.5x, 2x).
    - Any brief corner where `speed_multiplier` would locally exceed the effective
      joint speed or joint acceleration limit is smoothly time-scaled right up to
      100% of the allowed limit via curvature clamping + forward/backward TOPP passes.
    """
    if not math.isfinite(speed_multiplier) or speed_multiplier <= 0:
        raise ValueError("speed_multiplier must be a positive finite number")
    if not math.isfinite(max_speed_percent) or not 0 < max_speed_percent <= 100.0:
        raise ValueError("max_speed_percent must be within (0, 100]")
    if not math.isfinite(max_accel_percent) or not 0 < max_accel_percent <= 100.0:
        raise ValueError("max_accel_percent must be within (0, 100]")
    if not isinstance(points, list) or not 2 <= len(points) <= MAX_POINTS:
        raise ValueError(f"trajectory requires 2..{MAX_POINTS} points")

    base_speed = list(max_speed_deg_s) if max_speed_deg_s is not None else list(JOINT_MAX_SPEED_DEG_S)
    base_accel = list(max_accel_deg_s2) if max_accel_deg_s2 is not None else list(JOINT_MAX_ACCEL_DEG_S2)
    if len(base_speed) != ARM_DOF or len(base_accel) != ARM_DOF:
        raise ValueError(f"{ARM_DOF} joint speed/acceleration bounds are required")

    rows = [_extract_joint_row(point, limits=limits) for point in points]
    # Fail closed on corrupted / unphysical encoder teleport jumps (> 100% raw capture speed).
    analyze_recording(rows, max_speed_percent=100.0, limits=limits)

    dt = float(sample_ms) / 1000.0
    if dt <= 0:
        raise ValueError("sample_ms must be positive")
    speed_ratio = float(max_speed_percent) / 100.0
    accel_ratio = float(max_accel_percent) / 100.0
    allowed_v = [max(1e-3, float(v) * speed_ratio) for v in base_speed]
    allowed_a = [max(1e-3, float(a) * accel_ratio) for a in base_accel]

    n_seg = len(rows) - 1
    dq = [[rows[i + 1][j] - rows[i][j] for j in range(ARM_DOF)] for i in range(n_seg)]
    rates = [float(speed_multiplier)] * n_seg
    min_rate_floor = 0.02

    # 1. Per-segment joint velocity ceiling.
    for i in range(n_seg):
        for j in range(ARM_DOF):
            step = abs(dq[i][j])
            if step > 1e-9:
                v_cap = max(min_rate_floor, (allowed_v[j] * dt) / step)
                if v_cap < rates[i]:
                    rates[i] = v_cap

    # 2. Waypoint curvature / direction-change joint acceleration ceiling.
    for i in range(1, n_seg):
        for j in range(ARM_DOF):
            ddq = abs(dq[i][j] - dq[i - 1][j])
            if ddq > 1e-9:
                r_corner = max(min_rate_floor, math.sqrt((allowed_a[j] * dt * dt) / ddq))
                if r_corner < rates[i - 1]:
                    rates[i - 1] = r_corner
                if r_corner < rates[i]:
                    rates[i] = r_corner

    def _waypoint_accel_ok(wp_idx: int, r_prev: float, r_curr: float) -> bool:
        dt_eff = 0.5 * dt * (1.0 / max(min_rate_floor, r_prev) + 1.0 / max(min_rate_floor, r_curr))
        for j in range(ARM_DOF):
            dv = abs(dq[wp_idx][j] * r_curr - dq[wp_idx - 1][j] * r_prev) / dt
            if dv / dt_eff > allowed_a[j] + 1e-5:
                return False
        return True

    # 3. Forward pass: bound longitudinal rate increases by allowed joint acceleration.
    for i in range(1, n_seg):
        if rates[i] > rates[i - 1] and not _waypoint_accel_ok(i, rates[i - 1], rates[i]):
            lo, hi = rates[i - 1], rates[i]
            for _ in range(18):
                mid = 0.5 * (lo + hi)
                if _waypoint_accel_ok(i, rates[i - 1], mid):
                    lo = mid
                else:
                    hi = mid
            rates[i] = lo

    # 4. Backward pass: bound longitudinal rate decreases approaching tight corners.
    for i in range(n_seg - 2, -1, -1):
        if rates[i] > rates[i + 1] and not _waypoint_accel_ok(i + 1, rates[i], rates[i + 1]):
            lo, hi = rates[i + 1], rates[i]
            for _ in range(18):
                mid = 0.5 * (lo + hi)
                if _waypoint_accel_ok(i + 1, mid, rates[i + 1]):
                    lo = mid
                else:
                    hi = mid
            rates[i] = lo

    peak_v = 0.0
    for i in range(n_seg):
        for j in range(ARM_DOF):
            peak_v = max(peak_v, abs(dq[i][j]) / dt * rates[i])

    peak_a = 0.0
    for i in range(1, n_seg):
        dt_eff = 0.5 * dt * (1.0 / max(min_rate_floor, rates[i - 1]) + 1.0 / max(min_rate_floor, rates[i]))
        for j in range(ARM_DOF):
            acc = (abs(dq[i][j] * rates[i] - dq[i - 1][j] * rates[i - 1]) / dt) / dt_eff
            peak_a = max(peak_a, acc)

    nominal_duration_s = (n_seg * dt) / float(speed_multiplier)
    scheduled_duration_s = sum(dt / max(min_rate_floor, r) for r in rates)
    clamped_count = sum(1 for r in rates if r < float(speed_multiplier) - 1e-4)

    return {
        "segment_rates": rates,
        "requested_speed_multiplier": float(speed_multiplier),
        "min_scheduled_rate": round(min(rates, default=float(speed_multiplier)), 4),
        "max_scheduled_rate": round(max(rates, default=float(speed_multiplier)), 4),
        "rate_clamped": clamped_count > 0,
        "full_speed_ratio": round(1.0 - clamped_count / max(1, n_seg), 4),
        "nominal_duration_s": round(nominal_duration_s, 3),
        "scheduled_duration_s": round(scheduled_duration_s, 3),
        "peak_scheduled_speed_deg_s": round(peak_v, 3),
        "peak_scheduled_accel_deg_s2": round(peak_a, 3),
        "allowed_speed_deg_s": [round(v, 3) for v in allowed_v],
        "allowed_accel_deg_s2": [round(a, 3) for a in allowed_a],
    }


def check_joints(values, limits=None) -> list[float]:
    """Validate 7 finite RM75 joint angles in degrees within travel limits."""
    bounds = limits if limits is not None else JOINT_LIMITS_DEG
    if not isinstance(values, (list, tuple)) or len(values) != ARM_DOF:
        raise ValueError(f"{ARM_DOF} joint angles are required")
    checked: list[float] = []
    for index, (value, (low, high)) in enumerate(zip(values, bounds), 1):
        if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(float(value)):
            raise ValueError(f"joint{index}_deg must be a finite number")
        numeric = float(value)
        if not low <= numeric <= high:
            raise ValueError(f"joint{index}_deg ({numeric:.2f}) outside RM75 travel [{low:g}, {high:g}]")
        checked.append(numeric)
    return checked


def atomic_json(path: Path, value: dict) -> None:
    temporary = path.with_name(f"{path.name}.{threading.get_ident()}.tmp")
    with temporary.open("w", encoding="utf-8") as handle:
        json.dump(value, handle, ensure_ascii=False, allow_nan=False, separators=(",", ":"))
        handle.flush()
        os.fsync(handle.fileno())
    os.replace(temporary, path)


class TrajectoryStore:
    """One directory per trajectory name.

    The directory name is a SHA-256 prefix of the NFC-normalized trajectory name,
    so any printable name is filesystem-safe and `mkdir` is an atomic uniqueness check.
    """

    def __init__(self, directory: str | Path):
        self.root = Path(directory).expanduser().resolve()
        self._lock = threading.RLock()
        self._recovered = False

    @staticmethod
    def normalize(name: str) -> str:
        if not isinstance(name, str):
            raise ValueError("name must contain 1..80 printable characters")
        normalized = unicodedata.normalize("NFC", name).strip()
        if not normalized or len(normalized) > 80 or any(ord(ch) < 32 or ord(ch) == 127 for ch in normalized):
            raise ValueError("name must contain 1..80 printable characters")
        return normalized

    def _directory(self, name: str) -> Path:
        digest = hashlib.sha256(self.normalize(name).encode("utf-8")).hexdigest()[:32]
        path = self.root / digest
        if path.is_symlink():
            raise ValueError("trajectory directory may not be a symlink")
        return path

    def exists(self, name: str) -> bool:
        return self._directory(name).exists()

    def check_new(self, name: str) -> str:
        normalized = self.normalize(name)
        if self.exists(normalized):
            raise ValueError(f"trajectory name already exists: {normalized}")
        return normalized

    def _read(self, path: Path) -> dict:
        if path.is_symlink() or path.stat().st_size > MAX_BYTES:
            raise ValueError("invalid or oversized trajectory file")
        return json.loads(path.read_text(encoding="utf-8"))

    def recover(self) -> None:
        with self._lock:
            if self._recovered:
                return
            self.root.mkdir(parents=True, exist_ok=True)
            for path in self.root.glob("*/manifest.json"):
                if path.parent.is_symlink() or path.is_symlink():
                    continue
                try:
                    record = self._read(path)
                    if record.get("state") == "recording":
                        record.update(state="incomplete", reason="driver restarted during recording")
                        atomic_json(path, record)
                except (ValueError, OSError):
                    continue
            self._recovered = True

    def create(self, name: str, endpoint: str | None = None) -> dict:
        normalized = self.normalize(name)
        self.recover()
        with self._lock:
            directory = self._directory(normalized)
            try:
                directory.mkdir()
            except FileExistsError:
                raise ValueError(f"trajectory name already exists: {normalized}") from None
            now = datetime.now().astimezone()
            record = {
                "name": normalized,
                "version": 1,
                "robot_model": "rm75-6f-v",
                "arm_dof": ARM_DOF,
                "controller_endpoint": endpoint or "",
                "state": "recording",
                "recorded_at": now.isoformat(timespec="seconds"),
                "created_at_ms": int(now.timestamp() * 1000),
                "sample_ms": SAMPLE_MS,
                "point_count": 0,
                "duration_s": 0.0,
            }
            atomic_json(directory / "manifest.json", record)
            return record

    def load(self, name: str) -> dict:
        self.recover()
        directory = self._directory(name)
        manifest = directory / "manifest.json"
        if not manifest.is_file():
            raise FileNotFoundError(f"trajectory not found: {self.normalize(name)}")
        with self._lock:
            return self._read(manifest)

    def save(self, record: dict) -> None:
        with self._lock:
            atomic_json(self._directory(record["name"]) / "manifest.json", record)

    def samples(self, name: str) -> dict:
        record = self.load(name)
        if record.get("state") != "recorded":
            raise RuntimeError(f"trajectory is not complete: {record.get('reason', record.get('state'))}")
        path = self._directory(name) / "samples.json"
        if not path.is_file():
            raise FileNotFoundError(f"trajectory samples missing: {record['name']}")
        data = self._read(path)
        if hashlib.sha256(path.read_bytes()).hexdigest() != record.get("samples_sha256"):
            raise RuntimeError("recorded trajectory checksum mismatch")
        points = data.get("points")
        if not isinstance(points, list) or not 2 <= len(points) <= MAX_POINTS:
            raise ValueError(f"trajectory requires 2..{MAX_POINTS} points")
        for index, point in enumerate(points):
            if point.get("time_ms") != index * SAMPLE_MS:
                raise ValueError("trajectory sampling times are not uniformly spaced")
            check_joints(point.get("joints_deg"))
        analyze_recording(points)
        return data

    def playback(self, name: str, endpoint: str | None = None) -> tuple[dict, dict]:
        record = self.load(name)
        recorded_endpoint = record.get("controller_endpoint") or ""
        current_endpoint = endpoint or ""
        if recorded_endpoint and current_endpoint and recorded_endpoint != current_endpoint:
            raise RuntimeError(
                f"trajectory '{record['name']}' was recorded on {recorded_endpoint}, "
                f"not current controller {current_endpoint}"
            )
        data = self.samples(name)
        return record, data

    def list_trajectories(self) -> list[dict]:
        self.recover()
        records = []
        with self._lock:
            for path in sorted(self.root.glob("*/manifest.json")):
                try:
                    record = self._read(path)
                    if path.parent != self._directory(record["name"]):
                        continue
                    records.append(self.summary(record))
                except (KeyError, ValueError, OSError):
                    continue
        return sorted(records, key=lambda item: (item.get("created_at_ms", 0), item.get("recorded_at", "")), reverse=True)

    @staticmethod
    def summary(record: dict) -> dict:
        keys = (
            "name", "state", "end_reason", "recorded_at",
            "sample_ms", "duration_s", "point_count",
            "max_speed_deg_s", "max_accel_deg_s2",
            "reason", "note",
        )
        return {key: record[key] for key in keys if key in record and record[key] is not None}

    def delete(self, name: str) -> dict:
        record = self.load(name)
        if record.get("state") == "recording":
            raise RuntimeError("stop recording before deleting it")
        self.discard(record["name"])
        return {"name": record["name"], "state": "deleted"}

    def discard(self, name: str) -> None:
        with self._lock:
            directory = self._directory(name)
            if not directory.exists():
                return
            files = ("raw.jsonl", "samples.json", "manifest.json")
            if any((directory / filename).is_symlink() for filename in files):
                raise ValueError("trajectory files may not be symlinks")
            for filename in files:
                (directory / filename).unlink(missing_ok=True)
            directory.rmdir()


class TrajectoryRecorder:
    """Background 7-DOF joint sampler during active RM75 drag teaching.

    Polls joint angles at `poll_interval_s` (default 25 ms), interpolates onto a
    strict `SAMPLE_MS` (50 ms) grid, checks controller health periodically, and
    invokes `on_finished()` to exit drag and confirm rest before sealing the take.
    """

    def __init__(
        self,
        store: TrajectoryStore,
        record: dict,
        sample_joints,
        on_finished,
        *,
        check_health=None,
        limits=None,
        poll_interval_s: float = 0.025,
        health_interval_s: float = 0.5,
        max_gap_ms: float = 500.0,
        max_duration_s: float = 300.0,
        max_record_speed_percent: float = 100.0,
        clock=time.monotonic,
    ):
        self.store = store
        self.record = record
        self._sample_joints = sample_joints
        self._check_health = check_health
        self.on_finished = on_finished
        self._limits = limits
        self.poll_interval_s = max(0.005, float(poll_interval_s))
        self.health_interval_s = max(0.05, float(health_interval_s))
        self.max_gap_ms = max(float(SAMPLE_MS), float(max_gap_ms))
        self.max_duration_s = float(max_duration_s)
        self.max_record_speed_percent = float(max_record_speed_percent)
        self._clock = clock

        self.stop_event = threading.Event()
        self.finished = threading.Event()
        self.first_sample = threading.Event()
        self.thread = threading.Thread(target=self._run, daemon=True, name="rm75-teach-recorder")
        self.reason: str | None = None
        self._reason_lock = threading.Lock()
        self._sealed = False
        self.limit_reached = False
        self._points: list[dict] = []
        self._previous: dict | None = None
        self._origin_ms: float | None = None

    def start(self) -> None:
        self.thread.start()

    def stop(self, reason: str | None = None) -> bool:
        """`reason=None` means normal `stop_trajectory`; non-empty marks incomplete."""
        with self._reason_lock:
            if reason and self.reason is None and not self._sealed:
                self.reason = reason
            accepted = not self._sealed
        self.stop_event.set()
        return accepted

    def _seal(self, reason: str | None) -> str | None:
        with self._reason_lock:
            self._sealed = True
            if self.reason and (reason is None or self.reason not in reason):
                return f"{reason}; {self.reason}" if reason else self.reason
            return reason

    def _consume_sample(self, now_s: float, joints_raw) -> dict:
        joints = check_joints(joints_raw, limits=self._limits)
        now_ms = now_s * 1000.0
        if self._origin_ms is None:
            self._origin_ms = now_ms
            raw = {"time_ms": 0.0, "joints_deg": joints}
            self._points.append({"time_ms": 0, "joints_deg": list(joints)})
            self._previous = raw
            self.first_sample.set()
            return raw

        elapsed_ms = now_ms - self._origin_ms
        prev_ms = self._previous["time_ms"]
        gap_ms = elapsed_ms - prev_ms
        if gap_ms <= 0:
            return {"time_ms": elapsed_ms, "joints_deg": joints, "skipped": True}
        if gap_ms > self.max_gap_ms:
            raise RuntimeError(
                f"joint feedback gap {gap_ms:.0f} ms exceeded max_gap_ms ({self.max_gap_ms:g} ms)"
            )

        prev_joints = self._previous["joints_deg"]
        dt_s = gap_ms / 1000.0
        raw_speed_scale = max(1.0, self.max_record_speed_percent / 100.0) * 1.25
        for j, (a, b, max_spd) in enumerate(zip(prev_joints, joints, JOINT_MAX_SPEED_DEG_S), 1):
            delta = abs(b - a)
            max_jump = max(MIN_RAW_JUMP_GUARD_DEG, max_spd * raw_speed_scale * dt_s)
            if delta > max_jump:
                raise RuntimeError(
                    f"discontinuous joint{j} feedback jump {delta:.2f} deg in {gap_ms:.1f} ms "
                    f"({delta / dt_s:.1f} deg/s exceeds RM75 limit {max_spd:g} deg/s)"
                )

        raw = {"time_ms": round(elapsed_ms, 3), "joints_deg": joints}
        while len(self._points) < MAX_POINTS and len(self._points) * SAMPLE_MS <= elapsed_ms:
            target_ms = len(self._points) * SAMPLE_MS
            alpha = min(1.0, max(0.0, (target_ms - prev_ms) / gap_ms))
            interpolated = [a + alpha * (b - a) for a, b in zip(prev_joints, joints)]
            self._points.append({"time_ms": target_ms, "joints_deg": interpolated})

        self._previous = raw
        if len(self._points) >= MAX_POINTS or elapsed_ms >= self.max_duration_s * 1000.0:
            self.limit_reached = True
        return raw

    def _run(self) -> None:
        reason: str | None = None
        directory = self.store._directory(self.record["name"])
        last_health_check = self._clock()
        next_tick = last_health_check
        try:
            with (directory / "raw.jsonl").open("x", encoding="utf-8") as raw_file:
                while not self.stop_event.is_set():
                    now = self._clock()
                    if self._check_health is not None and (
                        not self.first_sample.is_set() or now - last_health_check >= self.health_interval_s
                    ):
                        self._check_health()
                        last_health_check = now

                    joints = self._sample_joints()
                    sample_time = self._clock()
                    raw = self._consume_sample(sample_time, joints)
                    if not raw.get("skipped"):
                        raw_file.write(json.dumps(raw, allow_nan=False, separators=(",", ":")) + "\n")
                        if raw_file.tell() > MAX_BYTES:
                            raise RuntimeError("recording exceeds storage size limit")

                    if self.limit_reached:
                        break

                    next_tick += self.poll_interval_s
                    wait_s = next_tick - self._clock()
                    if wait_s < 0:
                        next_tick = self._clock()
                    elif self.stop_event.wait(wait_s):
                        break
                raw_file.flush()
                os.fsync(raw_file.fileno())
            reason = self.reason
        except Exception as exc:
            reason = str(exc)
        finally:
            # Capture one final endpoint sample if normal stop arrived just after 50ms boundary
            if reason is None and len(self._points) == 1 and self._previous is not None:
                # Pad a stationary 50ms take only if actual duration >= SAMPLE_MS
                now_ms = self._clock() * 1000.0
                if self._origin_ms is not None and (now_ms - self._origin_ms) >= SAMPLE_MS:
                    try:
                        joints = check_joints(self._sample_joints(), limits=self._limits)
                        self._points.append({"time_ms": SAMPLE_MS, "joints_deg": joints})
                    except Exception as exc:
                        reason = str(exc)

            dynamics_summary: dict = {}
            if not self._points:
                reason = reason or "no joint samples captured during recording"
            elif len(self._points) < 2:
                reason = reason or f"recording too short: need at least {SAMPLE_MS} ms (2 samples)"
            elif reason is None:
                try:
                    dynamics_summary = analyze_recording(
                        self._points, max_speed_percent=self.max_record_speed_percent, limits=self._limits,
                    )
                except ValueError as exc:
                    reason = str(exc)

            try:
                cleanup_error = self.on_finished()
            except Exception as exc:
                cleanup_error = f"could not confirm exit from drag: {exc}"
            if cleanup_error:
                reason = f"{reason}; {cleanup_error}" if reason else cleanup_error

            reason = self._seal(reason)
            end_reason = (
                "interrupted"
                if reason
                else ("limit_reached" if self.limit_reached else "stop_trajectory")
            )
            try:
                payload = {
                    "version": 1,
                    "robot_model": "rm75-6f-v",
                    "arm_dof": ARM_DOF,
                    "sample_ms": SAMPLE_MS,
                    "points": self._points,
                }
                samples_path = directory / "samples.json"
                atomic_json(samples_path, payload)
                self.record.update(
                    state="incomplete" if reason else "recorded",
                    reason=reason,
                    end_reason=end_reason,
                    point_count=len(self._points),
                    duration_s=round((len(self._points) - 1) * SAMPLE_MS / 1000.0, 3) if len(self._points) >= 2 else 0.0,
                    samples_sha256=hashlib.sha256(samples_path.read_bytes()).hexdigest(),
                    **(
                        {
                            "max_speed_deg_s": dynamics_summary["max_speed_deg_s"],
                            "max_accel_deg_s2": dynamics_summary["max_accel_deg_s2"],
                            "peak_joint_speed_deg_s": dynamics_summary["peak_joint_speed_deg_s"],
                            "peak_joint_accel_deg_s2": dynamics_summary["peak_joint_accel_deg_s2"],
                        }
                        if dynamics_summary
                        else {}
                    ),
                )
                self.store.save(self.record)
            except Exception as exc:
                self.record.update(
                    state="incomplete",
                    end_reason="interrupted",
                    reason=f"recording persistence failed: {exc}",
                )
            finally:
                self.finished.set()
