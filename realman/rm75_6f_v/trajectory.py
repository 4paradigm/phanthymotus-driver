"""Persistent timestamped 7-DOF recordings named by the user, played back via CANFD passthrough.

Recordings stay local (uniform 50 ms joint samples in degrees) and are never
uploaded to the controller, so both Gen-3 and Gen-4 RM75 controllers behave
identically.
"""

from __future__ import annotations

from bisect import bisect_right
import json
import math
import os
import sys
import threading
import time

from common.teaching import (
    MAX_BYTES,
    MAX_POINTS,
    SAMPLE_MS,
    BaseTrajectoryRecorder,
    BaseTrajectoryStore,
    atomic_json,
)

try:
    import hardware as _hardware
except ModuleNotFoundError as exc:
    if exc.name != "hardware":
        raise
    from realman.rm75_6f_v import hardware as _hardware
    sys.modules["hardware"] = _hardware

JOINT_LIMITS_DEG = _hardware.JOINT_LIMITS_DEG
JOINT_MAX_SPEED_DEG_S = _hardware.JOINT_MAX_SPEED_DEG_S

ARM_DOF = len(JOINT_LIMITS_DEG)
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

    prev_dq: list[float] | None = None
    for idx in range(1, len(rows)):
        curr_dq = [rows[idx][j] - rows[idx - 1][j] for j in range(ARM_DOF)]
        for j, dq in enumerate(curr_dq):
            spd = abs(dq) / dt
            if spd > peak_speed[j]:
                peak_speed[j] = spd
        if prev_dq is not None:
            for j in range(ARM_DOF):
                acc = abs(curr_dq[j] - prev_dq[j]) / (dt * dt)
                if acc > peak_accel[j]:
                    peak_accel[j] = acc
        prev_dq = curr_dq

    return {
        "peak_joint_speed_deg_s": [round(v, 3) for v in peak_speed],
        "max_speed_deg_s": round(max(peak_speed, default=0.0), 3),
        "peak_joint_accel_deg_s2": [round(v, 3) for v in peak_accel],
        "max_accel_deg_s2": round(max(peak_accel, default=0.0), 3),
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


class PlaybackPath:
    """Recorded samples as a uniform quadratic B-spline over recording time in seconds.

    Joint velocity is continuous and joint acceleration is constant between
    half-sample knots, equal to the second difference of the samples. The path starts
    and ends exactly on the recording; an interior corner is rounded by at most 1/8 of
    its second difference (0.19 deg at 600 deg/s^2). It stays inside the samples'
    convex hull, so joint limits that hold for the samples hold for the path.
    """

    def __init__(self, points: list, *, sample_ms: int = SAMPLE_MS):
        if len(points) < 2:
            raise ValueError("playback requires at least 2 points")
        self.points = points
        self.dt = sample_ms / 1000.0
        self.segments = len(points) - 1
        self.duration_s = self.segments * self.dt
        self._slopes = [
            [(b - a) / self.dt for a, b in zip(points[i], points[i + 1])] for i in range(self.segments)
        ]

    def _locate(self, s: float) -> tuple[int, float]:
        """Nearest sample index and offset from it, in samples (-0.5..0.5)."""
        x = min(max(0.0, s / self.dt), float(self.segments))
        index = min(int(x + 0.5), self.segments)
        return index, x - index

    def position(self, s: float) -> list[float]:
        index, offset = self._locate(s)
        if index in (0, self.segments):
            slope = self._slopes[0 if index == 0 else -1]
            return [q + v * offset * self.dt for q, v in zip(self.points[index], slope)]
        before, after = 0.5 * (0.5 - offset) ** 2, 0.5 * (0.5 + offset) ** 2
        return [
            before * a + (1.0 - before - after) * b + after * c
            for a, b, c in zip(self.points[index - 1], self.points[index], self.points[index + 1])
        ]

    def velocity(self, s: float) -> list[float]:
        index, offset = self._locate(s)
        if index in (0, self.segments):
            return self._slopes[0 if index == 0 else -1]
        return [
            a + (0.5 + offset) * (b - a) for a, b in zip(self._slopes[index - 1], self._slopes[index])
        ]

    def curvature(self, s: float) -> list[float]:
        """Joint acceleration at 1x inside the half-sample cell containing `s`."""
        index, _ = self._locate(s)
        if index in (0, self.segments):
            return [0.0] * ARM_DOF
        return [(b - a) / self.dt for a, b in zip(self._slopes[index - 1], self._slopes[index])]

    def nodes(self, start_s: float) -> list[float]:
        """`start_s` followed by every later half-sample knot."""
        half = self.dt / 2.0
        first = int(start_s / half + 1e-6) + 1
        return [start_s, *(k * half for k in range(first, 2 * self.segments + 1))]


class RateProfile:
    """Playback position over wall time; the playback rate changes linearly in each cell."""

    def __init__(self, nodes: list[float], rates_sq: list[float], *, limited: bool = False, min_rate: float = 0.0):
        self.nodes = nodes
        self.rates = [math.sqrt(max(0.0, w)) for w in rates_sq]
        self.limited = limited
        self.min_rate = min_rate
        self.times = [0.0]
        for i in range(len(nodes) - 1):
            mean = 0.5 * (self.rates[i] + self.rates[i + 1])
            self.times.append(self.times[-1] + (nodes[i + 1] - nodes[i]) / mean)
        self.duration_s = self.times[-1]

    def at(self, elapsed_s: float) -> tuple[float, float]:
        """Return `(position_s, rate)` after `elapsed_s` of playback."""
        if elapsed_s >= self.duration_s:
            return self.nodes[-1], self.rates[-1]
        i = max(0, bisect_right(self.times, elapsed_s) - 1)
        tau = max(0.0, elapsed_s - self.times[i])
        change = (self.rates[i + 1] - self.rates[i]) / (self.times[i + 1] - self.times[i])
        rate = self.rates[i] + change * tau
        return self.nodes[i] + 0.5 * (self.rates[i] + rate) * tau, rate


def _rate_change_bounds(curvature, rate_sq, slopes, max_accel, ramp) -> tuple[float, float]:
    """Allowed playback-rate change per second, given |curvature*rate^2 + slope*change| <= max_accel."""
    low, high = -ramp, ramp
    for slope_row in slopes:
        for bend, slope, bound in zip(curvature, slope_row, max_accel):
            if abs(slope) < 1e-9:
                continue
            offset = bend * rate_sq if slope > 0 else -bend * rate_sq
            low = max(low, (-bound - offset) / abs(slope))
            high = min(high, (bound - offset) / abs(slope))
    # Holding the rate is always allowed below the per-cell cap; absorb rounding only.
    return min(low, 0.0), max(high, 0.0)


def plan_playback(
    path: PlaybackPath,
    *,
    speed: float,
    max_speed_deg_s: list[float],
    max_accel_deg_s2: list[float],
    start_s: float = 0.0,
    ramp_s: float = 0.5,
) -> RateProfile:
    """Fastest rest-to-rest profile up to `speed` within joint speed and acceleration limits.

    Acceleration includes both path curvature and rate changes, so frames sampled from
    this profile at any stream frequency respect the same limits.
    """
    if not math.isfinite(speed) or speed <= 0:
        raise ValueError("speed must be a positive finite number")
    for bounds in (max_speed_deg_s, max_accel_deg_s2):
        if len(bounds) != ARM_DOF or not all(math.isfinite(v) and v > 0 for v in bounds):
            raise ValueError(f"{ARM_DOF} positive joint speed/acceleration bounds are required")
    nodes = path.nodes(start_s)
    ramp = speed / ramp_s
    cells = []
    caps = [speed * speed] * len(nodes)
    for i in range(len(nodes) - 1):
        width = nodes[i + 1] - nodes[i]
        curvature = path.curvature(0.5 * (nodes[i] + nodes[i + 1]))
        v0, v1 = path.velocity(nodes[i]), path.velocity(nodes[i + 1])
        cells.append((width, curvature, v0, v1))
        cap = speed * speed
        for bend, a, b, v_max, a_max in zip(curvature, v0, v1, max_speed_deg_s, max_accel_deg_s2):
            fastest = max(abs(a), abs(b))
            if fastest > 1e-9:
                cap = min(cap, (v_max / fastest) ** 2)
            if abs(bend) > 1e-9:
                cap = min(cap, a_max / abs(bend))
        caps[i], caps[i + 1] = min(caps[i], cap), min(caps[i + 1], cap)
    lowest_cap = min(caps)

    # Backward pass: the fastest rate at each node from which later limits remain reachable.
    # The acceleration inside a cell is linear in position, so checking both ends is exact.
    rates_sq = list(caps)
    rates_sq[-1] = 0.0
    for i in range(len(cells) - 1, -1, -1):
        width, curvature, v0, v1 = cells[i]
        early = [v - 2.0 * bend * width for v, bend in zip(v0, curvature)]
        low, _ = _rate_change_bounds(curvature, rates_sq[i + 1], (early, v1), max_accel_deg_s2, ramp)
        rates_sq[i] = min(rates_sq[i], rates_sq[i + 1] - 2.0 * width * low)
    # Forward pass: accelerate from rest without exceeding the backward result.
    rates_sq[0] = 0.0
    for i, (width, curvature, v0, v1) in enumerate(cells):
        late = [v + 2.0 * bend * width for v, bend in zip(v1, curvature)]
        _, high = _rate_change_bounds(curvature, rates_sq[i], (v0, late), max_accel_deg_s2, ramp)
        rates_sq[i + 1] = min(rates_sq[i + 1], rates_sq[i] + 2.0 * width * high)
    return RateProfile(
        nodes, rates_sq, limited=lowest_cap < speed * speed * (1.0 - 1e-6), min_rate=math.sqrt(lowest_cap)
    )


def plan_pause(
    path: PlaybackPath,
    *,
    start_s: float,
    rate: float,
    speed: float,
    max_accel_deg_s2: list[float],
    ramp_s: float = 0.5,
) -> RateProfile:
    """Slow down along the path from `rate` to rest as fast as the ramp and joint limits allow."""
    nodes, rates_sq = [start_s], [rate * rate]
    for end in path.nodes(start_s)[1:]:
        if rates_sq[-1] <= 1e-12:
            break
        begin, current = nodes[-1], rates_sq[-1]
        width = end - begin
        curvature = path.curvature(0.5 * (begin + end))
        late = [v + 2.0 * bend * width for v, bend in zip(path.velocity(end), curvature)]
        low, _ = _rate_change_bounds(
            curvature, current, (path.velocity(begin), late), max_accel_deg_s2, speed / ramp_s
        )
        following = current + 2.0 * width * low
        if following <= 0.0:
            nodes.append(begin - current / (2.0 * low))
            rates_sq.append(0.0)
            break
        nodes.append(end)
        rates_sq.append(following)
    return RateProfile(nodes, rates_sq)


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


class TrajectoryStore(BaseTrajectoryStore):
    """RM75-6F-V trajectory store backed by `common.teaching.BaseTrajectoryStore`."""

    SUMMARY_KEYS = (
        "name",
        "state",
        "end_reason",
        "recorded_at",
        "sample_ms",
        "duration_s",
        "point_count",
        "max_speed_deg_s",
        "max_accel_deg_s2",
        "reason",
        "note",
    )

    def create(self, name: str, endpoint: str | None = None) -> dict:
        return self._create_record(
            name,
            {
                "version": 1,
                "robot_model": "rm75-6f-v",
                "arm_dof": ARM_DOF,
                "controller_endpoint": endpoint or "",
            },
        )

    def samples(self, name: str, limits=None) -> dict:
        _, data = self._load_verified_samples(name)
        analyze_recording(data["points"], limits=limits)
        return data

    def playback(self, name: str, endpoint: str | None = None, limits=None) -> tuple[dict, dict]:
        record = self.load(name)
        recorded_endpoint = record.get("controller_endpoint") or ""
        current_endpoint = endpoint or ""
        if recorded_endpoint and current_endpoint and recorded_endpoint != current_endpoint:
            raise RuntimeError(
                f"trajectory '{record['name']}' was recorded on {recorded_endpoint}, "
                f"not current controller {current_endpoint}"
            )
        data = self.samples(name, limits=limits)
        return record, data


class TrajectoryRecorder(BaseTrajectoryRecorder):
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
        max_gap_ms: float = 400.0,
        max_duration_s: float = 300.0,
        clock=time.monotonic,
    ):
        super().__init__(
            store,
            record,
            on_finished,
            thread_name="rm75-teach-recorder",
            max_duration_s=max_duration_s,
            clock=clock,
        )
        self._sample_joints = sample_joints
        self._check_health = check_health
        self._limits = limits
        self.poll_interval_s = max(0.005, float(poll_interval_s))
        self.health_interval_s = max(0.05, float(health_interval_s))
        self.max_gap_ms = max(float(SAMPLE_MS), float(max_gap_ms))

        self.first_sample = threading.Event()
        self._previous: dict | None = None
        self._origin_ms: float | None = None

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
        for j, (a, b, max_spd) in enumerate(zip(prev_joints, joints, JOINT_MAX_SPEED_DEG_S), 1):
            delta = abs(b - a)
            max_jump = max(MIN_RAW_JUMP_GUARD_DEG, max_spd * 1.25 * dt_s)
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
                    dynamics_summary = analyze_recording(self._points, limits=self._limits)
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
            payload = {
                "version": 1,
                "robot_model": "rm75-6f-v",
                "arm_dof": ARM_DOF,
                "sample_ms": SAMPLE_MS,
                "points": self._points,
            }
            extra = (
                {
                    "max_speed_deg_s": dynamics_summary["max_speed_deg_s"],
                    "max_accel_deg_s2": dynamics_summary["max_accel_deg_s2"],
                    "peak_joint_speed_deg_s": dynamics_summary["peak_joint_speed_deg_s"],
                    "peak_joint_accel_deg_s2": dynamics_summary["peak_joint_accel_deg_s2"],
                }
                if dynamics_summary
                else None
            )
            self._persist_recording(directory, payload, reason=reason, end_reason=end_reason, extra_record=extra)
