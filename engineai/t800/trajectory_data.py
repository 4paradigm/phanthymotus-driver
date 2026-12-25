"""Time-stamped multi-axis trajectory validation, trimming, preview, and waypoint blending for T800."""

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
PATH_ERROR_DEG = 0.5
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
    """Inspect waypoint targets against current joint angles and soft limits without moving."""
    measured = [float(v) for v in snapshot["joints_deg"]]
    dof = len(measured)
    min_deg = [float(v) for v in snapshot["min_deg"]]
    max_deg = [float(v) for v in snapshot["max_deg"]]
    if dof == 0 or len(min_deg) != dof or len(max_deg) != dof:
        raise ValueError("快照关节维度无效")
    rows = []
    for item in points:
        target = [float(v) for v in item["joints_deg"]]
        if len(target) != dof or not all(math.isfinite(v) for v in target):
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


def _pchip_slopes(
    ts: Sequence[float],
    qs: Sequence[Sequence[float]],
    *,
    zero_endpoints: bool = True,
) -> list[list[float]]:
    """Compute monotone C1 Fritsch-Carlson cubic Hermite slopes (deg/unit)."""
    n = len(ts)
    dof = len(qs[0]) if qs else ARM_DOF
    if n < 2:
        return [[0.0] * dof for _ in range(n)]
    hs = [ts[k + 1] - ts[k] for k in range(n - 1)]
    secants = [
        [(qs[k + 1][j] - qs[k][j]) / hs[k] for j in range(dof)]
        for k in range(n - 1)
    ]
    slopes = [[0.0] * dof for _ in range(n)]
    for k in range(1, n - 1):
        w1 = 2.0 * hs[k] + hs[k - 1]
        w2 = hs[k] + 2.0 * hs[k - 1]
        for j in range(dof):
            d0 = secants[k - 1][j]
            d1 = secants[k][j]
            if d0 == 0.0 or d1 == 0.0 or (d0 > 0.0) != (d1 > 0.0):
                slopes[k][j] = 0.0
            else:
                slopes[k][j] = (w1 + w2) / (w1 / d0 + w2 / d1)
    if not zero_endpoints:
        slopes[0] = list(secants[0])
        slopes[-1] = list(secants[-1])
    return slopes


def _eval_pchip(
    ts: Sequence[float],
    qs: Sequence[Sequence[float]],
    slopes: Sequence[Sequence[float]],
    t: float,
) -> tuple[list[float], list[float]]:
    """Evaluate C1 monotone cubic Hermite spline (position, derivative)."""
    dof = len(qs[0])
    if t <= ts[0]:
        return list(qs[0]), [0.0] * dof
    if t >= ts[-1]:
        return list(qs[-1]), [0.0] * dof
    k = bisect_right(ts, t) - 1
    k = max(0, min(k, len(ts) - 2))
    dt = ts[k + 1] - ts[k]
    u = (t - ts[k]) / dt
    u2 = u * u
    h00 = 2.0 * u2 * u - 3.0 * u2 + 1.0
    h10 = u2 * u - 2.0 * u2 + u
    h01 = -2.0 * u2 * u + 3.0 * u2
    h11 = u2 * u - u2
    dh00 = 6.0 * (u2 - u)
    dh10 = 3.0 * u2 - 4.0 * u + 1.0
    dh01 = 6.0 * (u - u2)
    dh11 = 3.0 * u2 - 2.0 * u
    pos = [
        h00 * qs[k][j] + h10 * (slopes[k][j] * dt) + h01 * qs[k + 1][j] + h11 * (slopes[k + 1][j] * dt)
        for j in range(dof)
    ]
    vel = [
        (dh00 * qs[k][j] + dh10 * (slopes[k][j] * dt) + dh01 * qs[k + 1][j] + dh11 * (slopes[k + 1][j] * dt)) / dt
        for j in range(dof)
    ]
    return pos, vel


class Trajectory:
    """Validated multi-DOF time-stamped joint trajectory (degrees, seconds)."""

    def __init__(self, samples: Sequence[tuple[float, Sequence[float]]], *, expected_dof: int | None = None):
        if len(samples) < 2:
            raise ValueError("轨迹至少需要两帧")
        first_q = samples[0][1]
        dof = expected_dof if expected_dof is not None else len(first_q)
        if dof <= 0:
            raise ValueError("轨迹关节维度无效")
        self.dof = int(dof)
        self.times: list[float] = []
        self.angles: list[list[float]] = []
        for raw_t, raw_q in samples:
            t = float(raw_t)
            if not math.isfinite(t) or (self.times and t <= self.times[-1]):
                raise ValueError("轨迹时间必须严格递增")
            if len(raw_q) != self.dof or not all(
                not isinstance(v, bool) and isinstance(v, (int, float)) and math.isfinite(float(v))
                for v in raw_q
            ):
                raise ValueError("轨迹关节角无效")
            self.times.append(t)
            self.angles.append([float(v) for v in raw_q])
        if self.times[0] != 0.0 or self.times[-1] > MAX_RECORD_S:
            raise ValueError("轨迹时间范围无效")
        self._slopes = _pchip_slopes(self.times, self.angles, zero_endpoints=True)

    @property
    def duration(self) -> float:
        return self.times[-1]

    def at(self, t: float) -> list[float]:
        pos, _vel = _eval_pchip(self.times, self.angles, self._slopes, t)
        return pos

    def vel_at(self, t: float) -> list[float]:
        _pos, vel = _eval_pchip(self.times, self.angles, self._slopes, t)
        return vel

    def tolerance(self, *, max_tol_deg: float = 5.0) -> float:
        excursion = max(distance(self.angles[0], q) for q in self.angles)
        return max(0.2, min(float(max_tol_deg), excursion / 4.0))

    def peak_speed(self) -> list[float]:
        peaks = [0.0] * self.dof
        for i in range(1, len(self.times)):
            dt = self.times[i] - self.times[i - 1]
            for axis, (a, b) in enumerate(zip(self.angles[i - 1], self.angles[i])):
                peaks[axis] = max(peaks[axis], abs(a - b) / dt)
        return peaks

    def allowed_rates(
        self,
        velocity_limits_deg_s: Sequence[float] | None = None,
    ) -> tuple[str, ...]:
        limits = DEFAULT_TEACH_VELOCITY_LIMIT_DEG_S if velocity_limits_deg_s is None else velocity_limits_deg_s
        if len(limits) != self.dof:
            raise ValueError(f"速度上限长度必须为 {self.dof}")
        peaks = self.peak_speed()
        return tuple(
            key
            for key, multiplier in RATES.items()
            if all(peak * multiplier <= float(limit) + 1e-6 for peak, limit in zip(peaks, limits))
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
        velocity_limits_deg_s: Sequence[float] | None = None,
        *,
        approach_max_tol_deg: float = 5.0,
    ) -> dict:
        summary = self.summary()
        measured = [float(v) for v in snapshot["joints_deg"]]
        min_lim = [float(v) for v in snapshot["min_deg"]]
        max_lim = [float(v) for v in snapshot["max_deg"]]
        if len(measured) != self.dof or len(min_lim) != self.dof or len(max_lim) != self.dof:
            raise ValueError(f"快照关节维度必须为 {self.dof}")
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
            "approach_tolerance_deg": round(self.tolerance(max_tol_deg=approach_max_tol_deg), 3),
            "resume_tolerance_deg": round(self.tolerance(), 3),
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
    """C1-continuous multi-axis trajectory across ordered waypoints (quintic or blended)."""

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
    dof = len(points[0])
    segments: list[tuple[float, float, list[float], list[float], float]] = []
    t_cursor = 0.0
    for p0, p1 in itertools.pairwise(points):
        delta = [b - a for a, b in zip(p0, p1)]
        seg_dur = max(
            0.1,
            *(1.875 * abs(delta[j]) / v_max[j] for j in range(dof)),
        )
        segments.append((t_cursor, t_cursor + seg_dur, p0, delta, seg_dur))
        t_cursor += seg_dur

    total_dur = t_cursor
    end_pose = list(points[-1])

    def evaluate(t: float) -> tuple[list[float], list[float]]:
        if t <= 0.0:
            return list(points[0]), [0.0] * dof
        if t >= total_dur:
            return list(end_pose), [0.0] * dof
        for t_start, t_end, p0, delta, dur in segments:
            if t <= t_end or t_end == total_dur:
                u = (t - t_start) / dur
                u2 = u * u
                u3 = u2 * u
                s = u3 * (10.0 - 15.0 * u + 6.0 * u2)
                ds = (30.0 * u2 * (1.0 - 2.0 * u + u2)) / dur
                pos = [p0[j] + delta[j] * s for j in range(dof)]
                vel = [delta[j] * ds for j in range(dof)]
                return pos, vel
        return list(end_pose), [0.0] * dof

    return WaypointTrajectory(duration_s=total_dur, evaluator=evaluate, end_pose_deg=end_pose)


def _blended_trajectory(
    points: list[list[float]],
    v_max: list[float],
    blend_deg: float,
) -> WaypointTrajectory:
    dof = len(points[0])
    m = len(points) - 1
    seg_lengths = [distance(points[k], points[k + 1]) for k in range(m)]
    seg_durs: list[float] = []
    seg_vels: list[list[float]] = []
    for k in range(m):
        delta = [points[k + 1][j] - points[k][j] for j in range(dof)]
        dur = max(0.1, *(abs(delta[j]) / v_max[j] for j in range(dof)))
        seg_durs.append(dur)
        seg_vels.append([delta[j] / dur for j in range(dof)])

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
        acc0 = [v0[j] / (2.0 * taus[0]) for j in range(dof)]
        intervals.append((0.0, 2.0 * taus[0], list(points[0]), [0.0] * dof, acc0))

    for k in range(m):
        cruise_start = corners[k] + taus[k]
        cruise_end = corners[k + 1] - taus[k + 1]
        vk = seg_vels[k]
        if cruise_end > cruise_start + 1e-12:
            q_cruise = [points[k][j] + vk[j] * taus[k] for j in range(dof)]
            intervals.append((cruise_start, cruise_end, q_cruise, list(vk), [0.0] * dof))
        if k + 1 < m:
            blend_start = cruise_end
            blend_end = corners[k + 1] + taus[k + 1]
            dt_blend = blend_end - blend_start
            if dt_blend > 1e-12:
                v_next = seg_vels[k + 1]
                q_blend = [points[k + 1][j] - vk[j] * taus[k + 1] for j in range(dof)]
                acc = [(v_next[j] - vk[j]) / dt_blend for j in range(dof)]
                intervals.append((blend_start, blend_end, q_blend, list(vk), acc))

    # End deceleration blend [corners[m] - tau_m, total_dur]
    vm = seg_vels[-1]
    if taus[m] > 0.0:
        end_start = corners[m] - taus[m]
        q_end_start = [points[m][j] - vm[j] * taus[m] for j in range(dof)]
        acc_m = [-vm[j] / (2.0 * taus[m]) for j in range(dof)]
        intervals.append((end_start, total_dur, q_end_start, list(vm), acc_m))

    end_pose = list(points[-1])

    def evaluate(t: float) -> tuple[list[float], list[float]]:
        if t <= 0.0:
            return list(points[0]), [0.0] * dof
        if t >= total_dur:
            return list(end_pose), [0.0] * dof
        for t_start, t_end, q0, v_init, acc in intervals:
            if t <= t_end or t_end == total_dur:
                dt = t - t_start
                pos = [q0[j] + v_init[j] * dt + 0.5 * acc[j] * dt * dt for j in range(dof)]
                vel = [v_init[j] + acc[j] * dt for j in range(dof)]
                return pos, vel
        return list(end_pose), [0.0] * dof

    return WaypointTrajectory(duration_s=total_dur, evaluator=evaluate, end_pose_deg=end_pose)


def build_waypoint_trajectory(
    start_deg: Sequence[float],
    waypoints_deg: Sequence[Sequence[float]],
    velocity_limits_deg_s: Sequence[float] | None = None,
    speed_pct: float = 10.0,
    blend_deg: float = 0.0,
) -> WaypointTrajectory:
    """Build a C1-continuous multi-axis waypoint trajectory starting from ``start_deg``."""
    dof = len(start_deg)
    if dof == 0 or not all(math.isfinite(float(v)) for v in start_deg):
        raise ValueError("起始关节角无效")
    limits = DEFAULT_TEACH_VELOCITY_LIMIT_DEG_S if velocity_limits_deg_s is None else velocity_limits_deg_s
    if len(limits) != dof or any(
        not math.isfinite(float(v)) or float(v) <= 0.0 for v in limits
    ):
        raise ValueError("速度上限配置无效")
    if not math.isfinite(float(speed_pct)) or not (1.0 <= float(speed_pct) <= 100.0):
        raise ValueError("speed_pct 必须在 [1, 100] 范围内")
    if not math.isfinite(float(blend_deg)) or float(blend_deg) < 0.0:
        raise ValueError("blend_deg 必须为非负有限数")

    deduped = [[float(v) for v in start_deg]]
    for wp in waypoints_deg:
        if len(wp) != dof or not all(math.isfinite(float(v)) for v in wp):
            raise ValueError("目标路点关节角无效")
        pt = [float(v) for v in wp]
        if distance(deduped[-1], pt) > 1e-6:
            deduped.append(pt)

    if len(deduped) == 1:
        pose = list(deduped[0])
        return WaypointTrajectory(
            duration_s=0.0,
            evaluator=lambda _t: (list(pose), [0.0] * dof),
            end_pose_deg=pose,
        )

    scale = float(speed_pct) / 100.0
    v_max = [float(limit) * scale for limit in limits]
    if float(blend_deg) <= 0.0 or len(deduped) < 3:
        return _quintic_trajectory(deduped, v_max)
    return _blended_trajectory(deduped, v_max, float(blend_deg))


def build_smooth_path_trajectory(
    start_deg: Sequence[float],
    waypoints_deg: Sequence[Sequence[float]],
    velocity_limits_deg_s: Sequence[float] | None = None,
    speed_pct: float = 10.0,
) -> WaypointTrajectory:
    """Build a C1 continuous multi-waypoint trajectory without intermediate stops."""
    dof = len(start_deg)
    if dof == 0 or not all(math.isfinite(float(v)) for v in start_deg):
        raise ValueError("起始关节角无效")
    limits = DEFAULT_TEACH_VELOCITY_LIMIT_DEG_S if velocity_limits_deg_s is None else velocity_limits_deg_s
    if len(limits) != dof or any(
        not math.isfinite(float(v)) or float(v) <= 0.0 for v in limits
    ):
        raise ValueError("速度上限配置无效")
    if not math.isfinite(float(speed_pct)) or not (1.0 <= float(speed_pct) <= 100.0):
        raise ValueError("speed_pct 必须在 [1, 100] 范围内")

    deduped = [[float(v) for v in start_deg]]
    for wp in waypoints_deg:
        if len(wp) != dof or not all(math.isfinite(float(v)) for v in wp):
            raise ValueError("目标路点关节角无效")
        pt = [float(v) for v in wp]
        if distance(deduped[-1], pt) > 1e-6:
            deduped.append(pt)

    if len(deduped) == 1:
        pose = list(deduped[0])
        return WaypointTrajectory(
            duration_s=0.0,
            evaluator=lambda _t: (list(pose), [0.0] * dof),
            end_pose_deg=pose,
        )

    scale = float(speed_pct) / 100.0
    v_max = [float(limit) * scale for limit in limits]
    s_knots = [0.0]
    for p0, p1 in itertools.pairwise(deduped):
        ds = max(1e-6, *(abs(b - a) / vm for a, b, vm in zip(p0, p1, v_max)))
        s_knots.append(s_knots[-1] + ds)
    total_s = s_knots[-1]

    slopes = _pchip_slopes(s_knots, deduped, zero_endpoints=True)
    peak_ratio = 1.0
    for k in range(len(s_knots) - 1):
        span = s_knots[k + 1] - s_knots[k]
        for j in range(dof):
            dq = deduped[k + 1][j] - deduped[k][j]
            m0 = slopes[k][j] * span
            m1 = slopes[k + 1][j] * span
            peak_ds = max(abs(slopes[k][j]), abs(slopes[k + 1][j]))
            denom = 3.0 * (m0 + m1 - 2.0 * dq)
            if abs(denom) > 1e-12:
                u_crit = (2.0 * m0 + m1 - 3.0 * dq) / denom
                if 0.0 < u_crit < 1.0:
                    _, d_crit = _eval_pchip(s_knots, deduped, slopes, s_knots[k] + u_crit * span)
                    peak_ds = max(peak_ds, abs(d_crit[j]))
            peak_ratio = max(peak_ratio, peak_ds / v_max[j])
    v_s = 1.0 / peak_ratio

    end_pose = list(deduped[-1])
    if total_s / v_s <= 1.0:
        total_dur = max(0.2, 1.875 * total_s / v_s)

        def eval_short(t: float) -> tuple[list[float], list[float]]:
            if t <= 0.0:
                return list(deduped[0]), [0.0] * dof
            if t >= total_dur:
                return list(end_pose), [0.0] * dof
            u = t / total_dur
            u2 = u * u
            s = total_s * u2 * u * (10.0 - 15.0 * u + 6.0 * u2)
            ds_dt = total_s * (30.0 * u2 * (1.0 - 2.0 * u + u2)) / total_dur
            pos, dq_ds = _eval_pchip(s_knots, deduped, slopes, s)
            return pos, [val * ds_dt for val in dq_ds]

        return WaypointTrajectory(duration_s=total_dur, evaluator=eval_short, end_pose_deg=end_pose)

    t_acc = 0.5
    t_flat_end = total_s / v_s
    total_dur = t_flat_end + t_acc
    s_acc = 0.5 * v_s * t_acc

    def eval_smooth(t: float) -> tuple[list[float], list[float]]:
        if t <= 0.0:
            return list(deduped[0]), [0.0] * dof
        if t >= total_dur:
            return list(end_pose), [0.0] * dof
        if t < t_acc:
            u = t / t_acc
            s = s_acc * (u - math.sin(math.pi * u) / math.pi)
            ds_dt = 0.5 * v_s * (1.0 - math.cos(math.pi * u))
        elif t <= t_flat_end:
            s = s_acc + v_s * (t - t_acc)
            ds_dt = v_s
        else:
            u = (t - t_flat_end) / t_acc
            s = (total_s - s_acc) + s_acc * (u + math.sin(math.pi * u) / math.pi)
            ds_dt = 0.5 * v_s * (1.0 + math.cos(math.pi * u))
        pos, dq_ds = _eval_pchip(s_knots, deduped, slopes, s)
        return pos, [val * ds_dt for val in dq_ds]

    return WaypointTrajectory(duration_s=total_dur, evaluator=eval_smooth, end_pose_deg=end_pose)
