"""Time-stamped seven-axis trajectories in degrees and seconds."""

from bisect import bisect_right
import math

EDGE_DEG = 0.1
PATH_ERROR_DEG = 0.25
MAX_RECORD_S = 300
RATES = {"1x": 1.0, "0.5x": 0.5, "0.25x": 0.25, "1.5x": 1.5, "2x": 2.0}


def distance(a, b):
    return max(abs(x - y) for x, y in zip(a, b))


def trim_edges(samples):
    """Retain the stationary samples bordering the movement and all interior frames."""
    if len(samples) < 2:
        raise ValueError("有效关节样本不足")
    start_pose, end_pose = samples[0][1], samples[-1][1]
    first_move = next((i for i, (_, q) in enumerate(samples) if distance(q, start_pose) > EDGE_DEG), None)
    if first_move is None:
        raise ValueError("录制期间未检测到有效运动")
    last_move = next((i for i in range(len(samples)-1, -1, -1)
                      if distance(samples[i][1], end_pose) > EDGE_DEG), None)
    if last_move is None:
        raise ValueError("录制运动幅度不足")
    start, stop = first_move - 1, last_move + 1
    if stop <= start:
        raise ValueError("录制运动幅度不足")
    return [(t - samples[start][0], q) for t, q in samples[start:stop+1]]


class Trajectory:
    def __init__(self, samples):
        if len(samples) < 2:
            raise ValueError("轨迹至少需要两帧")
        self.times = []
        self.angles = []
        for t, q in samples:
            if not math.isfinite(t) or (self.times and t <= self.times[-1]):
                raise ValueError("轨迹时间必须严格递增")
            if len(q) != 7 or not all(math.isfinite(v) for v in q):
                raise ValueError("轨迹关节角无效")
            self.times.append(t)
            self.angles.append(q)
        if self.times[0] != 0 or self.times[-1] > MAX_RECORD_S:
            raise ValueError("轨迹时间范围无效")

    @property
    def duration(self):
        return self.times[-1]

    def at(self, t):
        if t <= 0:
            return self.angles[0]
        if t >= self.duration:
            return self.angles[-1]
        i = bisect_right(self.times, t)
        fraction = (t - self.times[i-1]) / (self.times[i] - self.times[i-1])
        return [a + fraction * (b-a) for a, b in zip(self.angles[i-1], self.angles[i])]

    def tolerance(self):
        excursion = max(distance(self.angles[0], q) for q in self.angles)
        return min(0.5, excursion / 4)

    def peak_speed(self):
        peaks = [0.0] * 7
        for i in range(1, len(self.times)):
            dt = self.times[i] - self.times[i - 1]
            for axis, (a, b) in enumerate(zip(self.angles[i - 1], self.angles[i])):
                peaks[axis] = max(peaks[axis], abs(a - b) / dt)
        return peaks

    def summary(self):
        axes = list(zip(*self.angles))
        return {"samples": len(self.angles), "duration_s": self.duration,
                "start_deg": self.angles[0], "end_deg": self.angles[-1],
                "min_deg": [min(axis) for axis in axes], "max_deg": [max(axis) for axis in axes]}

    def preview(self, snapshot):
        summary = self.summary()
        margin = [min(a-lo, hi-b) for a, b, lo, hi in
                  zip(summary["min_deg"], summary["max_deg"], snapshot["min_deg"], snapshot["max_deg"])]
        return {**summary, "start_delta_deg": [q-v for q, v in zip(self.angles[0], snapshot["joints_deg"])],
                "peak_speed_deg_s": self.peak_speed(), "limit_margin_deg": margin, "within_limits": min(margin) >= 0}

    def path(self):
        """Simplify in joint space, independent of the recorded timing and pauses."""
        last = len(self.angles)-1
        arc = [0.0]
        for a, b in zip(self.angles, self.angles[1:]):
            arc.append(arc[-1] + distance(a, b))
        tolerance = min(PATH_ERROR_DEG, self.tolerance())
        keep = {0, last}
        pending = [(0, last)]
        while pending:
            lo, hi = pending.pop()
            a, b = self.angles[lo], self.angles[hi]
            direction = [y-x for x, y in zip(a, b)]
            length = arc[hi] - arc[lo]
            if not length:
                continue
            worst, split = tolerance, None
            for i in range(lo+1, hi):
                q = self.angles[i]
                frac = (arc[i] - arc[lo]) / length
                error = max(abs(x - (y + frac*d)) for x, y, d in zip(q, a, direction))
                nearer_middle = split is not None and abs(2*i - lo - hi) < abs(2*split - lo - hi)
                if error > worst or (error == worst and nearer_middle):
                    worst, split = error, i
            if split is not None:
                keep.add(split)
                pending.extend([(lo, split), (split, hi)])
        return [self.angles[i] for i in sorted(keep)]
