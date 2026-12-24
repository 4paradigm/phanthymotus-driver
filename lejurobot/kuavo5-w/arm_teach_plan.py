"""Kuavo arm teaching timelines. Times are seconds, angles radians."""
from bisect import bisect_left
import math


MAX_SPEED = 0.3  # Match the Kuavo dual-arm teleop speed at 100%.
APPROACH_SPEED = 0.045
EDGE = math.radians(0.1)


def _distance(a, b):
    return max(abs(x - y) for x, y in zip(a, b))


def _mix(a, b, u):
    return [x + (y - x) * u for x, y in zip(a, b)]


def _finite(x):
    return type(x) in (int, float) and math.isfinite(x)


def _validate(frames, dof, timed):
    if dof not in (7, 14) or len(frames) < (2 if timed else 1):
        raise ValueError('有效关节样本不足或关节数量有误')
    previous = -1.
    for t, q in frames:
        if len(q) != dof or not all(_finite(v) for v in q):
            raise ValueError('手臂关节角无效')
        if timed and (not _finite(t) or t < 0 or t <= previous):
            raise ValueError('采样时间必须严格递增')
        previous = t


def peak_speed(frames):
    """Maximum absolute joint velocity of the linearly interpolated recording."""
    if not frames or frames[0][0] != 0:
        raise ValueError('轨迹必须从零秒开始')
    _validate(frames, len(frames[0][1]), True)
    peak = max(_distance(a, b) / (tb - ta)
               for (ta, a), (tb, b) in zip(frames, frames[1:]))
    if not math.isfinite(peak):
        raise ValueError('录制轨迹关节速度无效')
    return peak


def live_rates(frames, rates):
    """Preserve the order of advertised rates that fit the arm speed budget."""
    peak = peak_speed(frames)
    if any(not _finite(rate) or rate <= 0 for rate in rates.values()):
        raise ValueError('回放倍率必须是有限正数')
    return [name for name, rate in rates.items() if peak * rate <= MAX_SPEED]


def trim_frames(frames):
    """Keep one boundary frame on each side of motion, including a round trip."""
    if not frames:
        raise ValueError('有效关节样本不足')
    _validate(frames, len(frames[0][1]), True)
    first, last = frames[0][1], frames[-1][1]
    lo, hi = 0, len(frames) - 1
    while lo < hi and _distance(first, frames[lo + 1][1]) <= EDGE:
        lo += 1
    while hi > lo and _distance(last, frames[hi - 1][1]) <= EDGE:
        hi -= 1
    if lo == hi:
        raise ValueError('录制期间未检测到有效运动')
    return [(t - frames[lo][0], list(q)) for t, q in frames[lo:hi + 1]]


def _retime(points, speed):
    plan = [(0., list(points[0]))]
    for q in points[1:]:
        t, previous = plan[-1]
        end = t + _distance(previous, q) / speed
        if end > t:
            plan.append((end, list(q)))
    return plan


def _blend(plan, window):
    # Round each corner with a quadratic Bezier. Equal time on both sides
    # keeps each axis within its incoming/outgoing speed envelope.
    result = [plan[0]]
    for (ta, a), (tb, b), (tc, c) in zip(plan, plan[1:], plan[2:]):
        dt = min(window, 0.45 * (tb - ta), 0.45 * (tc - tb))
        if dt <= 8 * math.ulp(tb):
            result.append((tb, b))
            continue
        start = _mix(b, a, dt / (tb - ta))
        end = _mix(b, c, dt / (tc - tb))
        for i in range(9):
            u = i / 8
            pose = _mix(_mix(start, b, u), _mix(b, end, u), u)
            result.append((tb + (2 * u - 1) * dt, pose))
    result.append(plan[-1])
    return result


def plan_motion(current, frames, kind, *, timing='recorded', speed_pct=10, blend_deg=0):
    """Return separate approach and playback timelines."""
    if kind not in ('point', 'sequence', 'trajectory') or timing not in ('recorded', 'path'):
        raise ValueError('无效的示教类型或回放节奏')
    if not _finite(speed_pct) or not 1 <= speed_pct <= 100:
        raise ValueError('speed_pct 必须在 1 到 100 之间')
    if not _finite(blend_deg) or not 0 <= blend_deg <= 180:
        raise ValueError('blend_deg 必须在 0 到 180 之间')
    _validate([(0., current)], len(current), False)
    _validate(frames, len(current), kind == 'trajectory')
    speed = MAX_SPEED * speed_pct / 100
    points = [q for _, q in frames]
    if kind == 'trajectory':
        if frames[0][0] != 0:
            raise ValueError('轨迹必须从零秒开始')
        approach = _retime([current, points[0]], APPROACH_SPEED)
        if timing == 'recorded':
            return approach, [(t, list(q)) for t, q in frames]
        return approach, _retime(points, speed)
    plan = _retime([current, *points], speed)
    if blend_deg and len(plan) > 2:
        plan = _blend(plan, math.radians(blend_deg) / speed)
    return [(0., list(current))], plan


def sample(plan, t):
    """Interpolate at the caller's playback clock and hold endpoints."""
    if not plan or not _finite(t):
        raise ValueError('预演时间或轨迹无效')
    if t <= 0:
        return list(plan[0][1])
    if t >= plan[-1][0]:
        return list(plan[-1][1])
    i = bisect_left(plan, (t,))
    ta, a = plan[i - 1]
    tb, b = plan[i]
    if t == tb:
        return list(b)
    return _mix(a, b, (t - ta) / (tb - ta))


def next_sample(plan, cursor, dt, *, preserve_nodes=True):
    """Advance a validated plan by at most dt (already scaled for playback).

    Visit each waypoint once. Dense recordings can skip intermediate samples,
    but a reversal along the incoming path must reach its turning point.
    """
    if not plan or not _finite(cursor) or cursor < 0 or not _finite(dt) or dt < 0:
        raise ValueError('回放时间或轨迹无效')
    end = min(cursor + dt, plan[-1][0])
    if end <= cursor:
        return end, sample(plan, end)
    i = bisect_left(plan, (cursor,))
    if plan[i][0] == cursor:
        i += 1
    if preserve_nodes:
        end = min(end, plan[i][0])
    elif plan[i][0] < end:
        origin = sample(plan, cursor)
        while plan[i][0] < end:
            t, q = plan[i]
            following = plan[i + 1][1]
            # Using the displacement since the previous command also catches
            # a reversal after several identical samples at the extremum.
            if sum((b - a) * (c - b) for a, b, c in zip(origin, q, following)) < 0:
                return t, list(q)
            i += 1
    return end, sample(plan, end)
