"""Time-stamped 5-axis trajectory validation, trimming, preview, and waypoint blending for T800."""

from __future__ import annotations

import itertools
import math
from bisect import bisect_right
from collections.abc import Sequence

if __package__:
    from .teach_dynamics import ARM_DOF, DEFAULT_TEACH_VELOCITY_LIMIT_DEG_S
else:
    from teach_dynamics import ARM_DOF, DEFAULT_TEACH_VELOCITY_LIMIT_DEG_S


EDGE_DEG = 0.1
PATH_ERROR_DEG = 0.25
MAX_RECORD_S = 300.0
RATES = {
    "0.25x": 0.25,
    "0.5x": 0.5,
    "1x": 1.0,
    "1.5x": 1.5,
    "2x": 2.0,
}


def distance(a: Sequence[float], b: Sequence[float]) -> float:
    return max(abs(float(x) - float(y)) for x, y in zip(a, b))


def preview_points(snapshot: dict, points: list[dict]) -> dict:
    """Inspect waypoint targets against current arm angles and soft limits without moving."""
    measured = [float(v) for v in snapshot["joints_deg"]]
    min_deg = [float(v) for v in snapshot["min_deg"]]
    max_deg = [float(v) for v in snapshot["max_deg"]]
    rows = []
    for item in points:
        target = [float(v) for v in item["joints_deg"]]
        if len(target) != ARM_DOF or not all(math.isfinite(v) for v in target):
            raise ValueError(f"点位 {item.get('name', '')} 关节角无效")
        margin = [min(q - lo, hi - q) for q, lo, hi in zip(target, min_deg, max_deg)]
        rows.append({
            "name": item["name"],
            "joints_deg": target,
            "delta_deg": [round(q - m, 3) for q, m in zip(target, measured)],
            "limit_margin_deg": [round(v, 3) for v in margin],
            "within_limits": min(margin) >= 0.0,
        })
    return {
        "side": snapshot["side"],
        "measured_deg": [round(v, 3) for v in measured],
        "points": rows,
        "within_limits": all(row["within_limits"] for row in rows),
    }


def trim_edges(samples: Sequence[tuple[float, Sequence[float]]]) -> list[tuple[float, list[float]]]:
    """Retain the stationary boundary frames bordering motion and all interior frames."""
    if len(samples) < 2:
        raise ValueError("有效关节样本不足")
    start_pose, end_pose = samples[0][1], samples[-1][1]
    first_move = next(
        (i for i, (_t, q) in enumerate(samples) if distance(q, start_pose) > EDGE_DEG),
        None,
    )
    if first_move is None:
        raise ValueError("录制期间未检测到有效运动")
    last_move = next(
        (i for i in range(len(samples) - 1, -1, -1) if distance(samples[i][1], end_pose) > EDGE_DEG),
        None,
    )
    if last_move is None:
        raise ValueError("录制运动幅度不足")
    start = max(0, first_move - 1)
    stop = min(len(samples) - 1, last_move + 1)
    if stop <= start:
        raise ValueError("录制运动幅度不足")
    t0 = float(samples[start][0])
    return [(float(t) - t0, [float(v) for v in q]) for t, q in samples[start : stop + 1]]


class Trajectory:
    """Validated 5-DOF time-stamped joint trajectory (degrees, seconds)."""

    def __init__(self, samples: Sequence[tuple[float, Sequence[float]]]):
        if len(samples) < 2:
            raise ValueError("轨迹至少需要两帧")
        self.times: list[float] = []
        self.angles: list[list[float]] = []
        for raw_t, raw_q in samples:
            t = float(raw_t)
            if not math.isfinite(t) or (self.times and t <= self.times[-1]):
                raise ValueError("轨迹时间必须严格递增")
            if len(raw_q) != ARM_DOF or not all(
                not isinstance(v, bool) and isinstance(v, (int, float)) and math.isfinite(float(v))
                for v in raw_q
            ):
                raise ValueError("轨迹关节角无效")
            self.times.append(t)
            self.angles.append([float(v) for v in raw_q])
        if self.times[0] != 0.0 or self.times[-1] > MAX_RECORD_S:
            raise ValueError("轨迹时间范围无效")

    @property
    def duration(self) -> float:
        return self.times[-1]

    def at(self, t: float) -> list[float]:
        if t <= 0.0:
            return list(self.angles[0])
        if t >= self.duration:
            return list(self.angles[-1])
        idx = bisect_right(self.times, t)
        dt = self.times[idx] - self.times[idx - 1]
        fraction = (t - self.times[idx - 1]) / dt
        return [
            a + fraction * (b - a)
            for a, b in zip(self.angles[idx - 1], self.angles[idx])
        ]

    def vel_at(self, t: float) -> list[float]:
        if t <= 0.0 or t >= self.duration:
            return [0.0] * ARM_DOF
        idx = bisect_right(self.times, t)
        dt = self.times[idx] - self.times[idx - 1]
        return [(b - a) / dt for a, b in zip(self.angles[idx - 1], self.angles[idx])]

    def tolerance(self, *, max_tol_deg: float = 5.0) -> float:
        excursion = max(distance(self.angles[0], q) for q in self.angles)
        return max(0.2, min(float(max_tol_deg), excursion / 4.0))

    def peak_speed(self) -> list[float]:
        peaks = [0.0] * ARM_DOF
        for i in range(1, len(self.times)):
            dt = self.times[i] - self.times[i - 1]
            for axis, (a, b) in enumerate(zip(self.angles[i - 1], self.angles[i])):
                peaks[axis] = max(peaks[axis], abs(a - b) / dt)
        return peaks

    def allowed_rates(
        self,
        velocity_limits_deg_s: Sequence[float] = DEFAULT_TEACH_VELOCITY_LIMIT_DEG_S,
    ) -> tuple[str, ...]:
        peaks = self.peak_speed()
        return tuple(
            key
            for key, multiplier in RATES.items()
            if all(peak * multiplier <= float(limit) + 1e-6 for peak, limit in zip(peaks, velocity_limits_deg_s))
        )

    def summary(self) -> dict:
        axes = list(zip(*self.angles))
        return {
            "samples": len(self.angles),
            "duration_s": round(self.duration, 3),
            "start_deg": [round(v, 3) for v in self.angles[0]],
            "end_deg": [round(v, 3) for v in self.angles[-1]],
            "min_deg": [round(min(axis), 3) for axis in axes],
            "max_deg": [round(max(axis), 3) for axis in axes],
        }

    def preview(
        self,
        snapshot: dict,
        velocity_limits_deg_s: Sequence[float] = DEFAULT_TEACH_VELOCITY_LIMIT_DEG_S,
    ) -> dict:
        summary = self.summary()
        measured = [float(v) for v in snapshot["joints_deg"]]
        min_lim = [float(v) for v in snapshot["min_deg"]]
        max_lim = [float(v) for v in snapshot["max_deg"]]
        axes = list(zip(*self.angles))
        margin = [
            min(min(axis) - lo, hi - max(axis))
            for axis, lo, hi in zip(axes, min_lim, max_lim)
        ]
        peaks = self.peak_speed()
        return {
            **summary,
            "start_delta_deg": [round(q - m, 3) for q, m in zip(self.angles[0], measured)],
            "peak_speed_deg_s": [round(v, 3) for v in peaks],
            "allowed_rates": list(self.allowed_rates(velocity_limits_deg_s)),
            "limit_margin_deg": [round(v, 3) for v in margin],
            "within_limits": min(margin) >= 0.0,
        }

    def path(self) -> list[list[float]]:
        """Simplify trajectory in joint space, independent of original timing and pauses."""
        last = len(self.angles) - 1
        arc = [0.0]
        for a, b in zip(self.angles, self.angles[1:]):
            arc.append(arc[-1] + distance(a, b))
        tol = min(PATH_ERROR_DEG, max(0.05, self.tolerance() / 4.0))
        keep = {0, last}
        pending = [(0, last)]
        while pending:
            lo, hi = pending.pop()
            a, b = self.angles[lo], self.angles[hi]
            direction = [y - x for x, y in zip(a, b)]
            length = arc[hi] - arc[lo]
            if not length:
                continue
            worst, split = tol, None
            for i in range(lo + 1, hi):
                q = self.angles[i]
                frac = (arc[i] - arc[lo]) / length
                err = max(abs(x - (y + frac * d)) for x, y, d in zip(q, a, direction))
                nearer_middle = split is not None and abs(2 * i - lo - hi) < abs(2 * split - lo - hi)
                if err > worst or (err == worst and nearer_middle):
                    worst, split = err, i
            if split is not None:
                keep.add(split)
                pending.extend([(lo, split), (split, hi)])
        return [list(self.angles[i]) for i in sorted(keep)]


class WaypointTrajectory:
    """C1-continuous 5-axis trajectory across ordered waypoints (quintic or parabolic-blended)."""

    def __init__(
        self,
        *,
        duration_s: float,
        evaluator,
        end_pose_deg: Sequence[float],
    ):
        self.duration = float(duration_s)
        self._eval = evaluator
        self._end = [float(v) for v in end_pose_deg]

    def at(self, t: float) -> list[float]:
        pos, _vel = self._eval(t)
        return pos

    def vel_at(self, t: float) -> list[float]:
        _pos, vel = self._eval(t)
        return vel

    def sample(self, t: float) -> tuple[list[float], list[float]]:
        return self._eval(t)

    @property
    def end_deg(self) -> list[float]:
        return list(self._end)


def _quintic_trajectory(
    points: list[list[float]],
    v_max: list[float],
) -> WaypointTrajectory:
    segments: list[tuple[float, float, list[float], list[float], float]] = []
    t_cursor = 0.0
    for p0, p1 in itertools.pairwise(points):
        delta = [b - a for a, b in zip(p0, p1)]
        seg_dur = max(
            0.1,
            *(1.875 * abs(delta[j]) / v_max[j] for j in range(ARM_DOF)),
        )
        segments.append((t_cursor, t_cursor + seg_dur, p0, delta, seg_dur))
        t_cursor += seg_dur

    total_dur = t_cursor
    end_pose = list(points[-1])

    def evaluate(t: float) -> tuple[list[float], list[float]]:
        if t <= 0.0:
            return list(points[0]), [0.0] * ARM_DOF
        if t >= total_dur:
            return list(end_pose), [0.0] * ARM_DOF
        for t_start, t_end, p0, delta, dur in segments:
            if t <= t_end or t_end == total_dur:
                u = (t - t_start) / dur
                u2 = u * u
                u3 = u2 * u
                s = u3 * (10.0 - 15.0 * u + 6.0 * u2)
                ds = (30.0 * u2 * (1.0 - 2.0 * u + u2)) / dur
                pos = [p0[j] + delta[j] * s for j in range(ARM_DOF)]
                vel = [delta[j] * ds for j in range(ARM_DOF)]
                return pos, vel
        return list(end_pose), [0.0] * ARM_DOF

    return WaypointTrajectory(duration_s=total_dur, evaluator=evaluate, end_pose_deg=end_pose)


def _blended_trajectory(
    points: list[list[float]],
    v_max: list[float],
    blend_deg: float,
) -> WaypointTrajectory:
    m = len(points) - 1
    seg_lengths = [distance(points[k], points[k + 1]) for k in range(m)]
    seg_durs: list[float] = []
    seg_vels: list[list[float]] = []
    for k in range(m):
        delta = [points[k + 1][j] - points[k][j] for j in range(ARM_DOF)]
        dur = max(0.1, *(abs(delta[j]) / v_max[j] for j in range(ARM_DOF)))
        seg_durs.append(dur)
        seg_vels.append([delta[j] / dur for j in range(ARM_DOF)])

    taus = [0.0] * (m + 1)
    taus[0] = min(0.25, 0.35 * seg_durs[0])
    taus[m] = min(0.25, 0.35 * seg_durs[-1])
    for k in range(1, m):
        r_k = min(float(blend_deg), 0.45 * seg_lengths[k - 1], 0.45 * seg_lengths[k])
        tau_in = (r_k / max(seg_lengths[k - 1], 1e-9)) * seg_durs[k - 1]
        tau_out = (r_k / max(seg_lengths[k], 1e-9)) * seg_durs[k]
        taus[k] = min(tau_in, tau_out, 0.45 * seg_durs[k - 1], 0.45 * seg_durs[k])

    corners = [taus[0]]
    for dur in seg_durs:
        corners.append(corners[-1] + dur)
    total_dur = corners[-1] + taus[m]

    # Build piecewise C1 intervals: (t_start, t_end, q_start, v_start, acc)
    intervals: list[tuple[float, float, list[float], list[float], list[float]]] = []
    # Start acceleration blend [0, 2*tau_0]
    v0 = seg_vels[0]
    if taus[0] > 0.0:
        acc0 = [v0[j] / (2.0 * taus[0]) for j in range(ARM_DOF)]
        intervals.append((0.0, 2.0 * taus[0], list(points[0]), [0.0] * ARM_DOF, acc0))

    for k in range(m):
        cruise_start = corners[k] + taus[k]
        cruise_end = corners[k + 1] - taus[k + 1]
        vk = seg_vels[k]
        if cruise_end > cruise_start + 1e-12:
            q_cruise = [points[k][j] + vk[j] * taus[k] for j in range(ARM_DOF)]
            intervals.append((cruise_start, cruise_end, q_cruise, list(vk), [0.0] * ARM_DOF))
        if k + 1 < m:
            blend_start = cruise_end
            blend_end = corners[k + 1] + taus[k + 1]
            dt_blend = blend_end - blend_start
            if dt_blend > 1e-12:
                v_next = seg_vels[k + 1]
                q_blend = [points[k + 1][j] - vk[j] * taus[k + 1] for j in range(ARM_DOF)]
                acc = [(v_next[j] - vk[j]) / dt_blend for j in range(ARM_DOF)]
                intervals.append((blend_start, blend_end, q_blend, list(vk), acc))

    # End deceleration blend [corners[m] - tau_m, total_dur]
    vm = seg_vels[-1]
    if taus[m] > 0.0:
        end_start = corners[m] - taus[m]
        q_end_start = [points[m][j] - vm[j] * taus[m] for j in range(ARM_DOF)]
        acc_m = [-vm[j] / (2.0 * taus[m]) for j in range(ARM_DOF)]
        intervals.append((end_start, total_dur, q_end_start, list(vm), acc_m))

    end_pose = list(points[-1])

    def evaluate(t: float) -> tuple[list[float], list[float]]:
        if t <= 0.0:
            return list(points[0]), [0.0] * ARM_DOF
        if t >= total_dur:
            return list(end_pose), [0.0] * ARM_DOF
        for t_start, t_end, q0, v_init, acc in intervals:
            if t <= t_end or t_end == total_dur:
                dt = t - t_start
                pos = [q0[j] + v_init[j] * dt + 0.5 * acc[j] * dt * dt for j in range(ARM_DOF)]
                vel = [v_init[j] + acc[j] * dt for j in range(ARM_DOF)]
                return pos, vel
        return list(end_pose), [0.0] * ARM_DOF

    return WaypointTrajectory(duration_s=total_dur, evaluator=evaluate, end_pose_deg=end_pose)


def build_waypoint_trajectory(
    start_deg: Sequence[float],
    waypoints_deg: Sequence[Sequence[float]],
    velocity_limits_deg_s: Sequence[float] = DEFAULT_TEACH_VELOCITY_LIMIT_DEG_S,
    speed_pct: float = 10.0,
    blend_deg: float = 0.0,
) -> WaypointTrajectory:
    """Build a C1-continuous 5-axis waypoint trajectory starting from ``start_deg``."""
    if len(start_deg) != ARM_DOF or not all(math.isfinite(float(v)) for v in start_deg):
        raise ValueError("起始关节角无效")
    if len(velocity_limits_deg_s) != ARM_DOF or any(
        not math.isfinite(float(v)) or float(v) <= 0.0 for v in velocity_limits_deg_s
    ):
        raise ValueError("速度上限配置无效")
    if not math.isfinite(float(speed_pct)) or not (1.0 <= float(speed_pct) <= 100.0):
        raise ValueError("speed_pct 必须在 [1, 100] 范围内")
    if not math.isfinite(float(blend_deg)) or float(blend_deg) < 0.0:
        raise ValueError("blend_deg 必须为非负有限数")

    deduped = [[float(v) for v in start_deg]]
    for wp in waypoints_deg:
        if len(wp) != ARM_DOF or not all(math.isfinite(float(v)) for v in wp):
            raise ValueError("目标路点关节角无效")
        pt = [float(v) for v in wp]
        if distance(deduped[-1], pt) > 1e-6:
            deduped.append(pt)

    if len(deduped) == 1:
        pose = list(deduped[0])
        return WaypointTrajectory(
            duration_s=0.0,
            evaluator=lambda _t: (list(pose), [0.0] * ARM_DOF),
            end_pose_deg=pose,
        )

    scale = float(speed_pct) / 100.0
    v_max = [float(limit) * scale for limit in velocity_limits_deg_s]
    if float(blend_deg) <= 0.0 or len(deduped) < 3:
        return _quintic_trajectory(deduped, v_max)
    return _blended_trajectory(deduped, v_max, float(blend_deg))
