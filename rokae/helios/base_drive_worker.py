"""One open-loop base_drive move, run with the vendor SDK's CPython 3.12 (see chassis_move.py).

argv: host port vx_m_s vy_m_s vyaw_deg_s duration_s linear_decel_m_s2 angular_decel_deg_s2
      linear_delay_s angular_delay_s timeout_s result_fd [stop_only]

The move streams one constant body twist; it is not a position controller. Its nominal endpoint
is where that twist would take the base in duration_s, and the move zeroes the speed once the
measured progress plus the predicted coast reaches it, or when the time limit runs out. Progress
comes from laser localization when it is healthy (wheel odometry under-reads turns in place and
misses heading drift), otherwise from odometry. Localization arrives at 10 Hz and late, so the
current progress and speed come from odometry (40 Hz) added to the last localization pose at the
same source stamp, with odometry scaled to localization (turns).

The coast after zero speed is predicted as response delay x speed + speed^2 / (2 x deceleration).
After each settled move the deceleration is measured from the odometry speed trace and the delay
from the coast actually travelled; both are returned so the card can refine the next move.

Connection, chassis-exception and wake handling, speed-control acquisition, release and the
result pipe are shared with relative_move_worker.serve.
"""

import math
import sys
import time

from rokae.helios import relative_move_worker as shared
from rokae.helios.relative_move_worker import RATE_HZ, WAKE_MAX_S, WAKE_S, Stopped, rotate

shared.LOG_NAME = "base_drive"
log = shared.log

# The duration starts once the base is seen following the command (it first wakes its motors and
# steers its wheels, 2.1-2.7 s on the robot) or after START_GRACE_S at most.
START_M, START_RAD = 0.01, math.radians(1.5)
START_GRACE_S = 5.0
# Which axis decides the endpoint: the one with more tolerance units to cover.
POS_UNIT, YAW_UNIT = 0.03, math.radians(1.5)
# Acceleration of the chassis (relative_move_worker values, measured on the robot): sizes the
# time-limit extension and extrapolates the speed while the base is still accelerating.
LINEAR_ACCEL, ANGULAR_ACCEL = 0.4, math.radians(45)
ACCELERATING = 0.9  # below this fraction of the commanded speed the base counts as accelerating
# Odometry speed and acceleration: quadratic least squares over this window of arrivals (40 Hz on
# the robot), linear over the shorter one while the window is still filling.
ODOM_WINDOW_S, ODOM_LINEAR_WINDOW_S, ODOM_KEEP_S = 0.3, 0.15, 3.0
# Odometry is scaled to localization once the move has covered this much (turns read ~11 % short).
SCALE_MIN = {"linear": 0.1, "angular": math.radians(5)}
SCALE_BOUNDS = (0.8, 1.25)
DELAY_MAX_S = 1.5
JUMP_INTERVALS_S = 0.3  # pose jump limit widened by this much travel at the commanded speed
EXTENSION_BASE_S, EXTENSION_MAX_S = 1.0, 5.0
VELOCITY_WINDOW_S = 0.2   # localization arrives at 10 Hz: at least two intervals
# Settling after zero: still within these bounds for SETTLE_WINDOW_S, at most SETTLE_LIMIT_S.
SETTLE_M, SETTLE_RAD = 0.003, math.radians(0.3)
SETTLE_WINDOW_S, SETTLE_LIMIT_S = 0.4, 6.0  # 3 m/s coasts several seconds
# A coast sample is used for calibration only above these speeds and distances (quantization).
LEARN_MIN_SPEED = {"linear": 0.05, "angular": math.radians(3)}
LEARN_MIN_COAST = {"linear": 0.005, "angular": math.radians(0.3)}
DECEL_BOUNDS = {"linear": (0.1, 3.0), "angular": (math.radians(5), math.radians(360))}


def fresh(feedback, source):
    """The source's current sample (x, y, theta, stamp, arrival) if fresh, else None."""
    with feedback.lock:
        pose = feedback.poses.get(source)
    if pose and feedback.clock() - pose[4] <= shared.FRESH_S:
        return pose
    return None


def coast_distance(speed, delay, decel, accelerating=None):
    """Travel after zero speed: the base keeps its speed (still accelerating if it was, at
    `accelerating` = (accel, commanded speed)) for the response delay, then brakes at decel."""
    if speed <= 0:
        return 0.0
    end = speed
    if accelerating:
        accel, command = accelerating
        end = min(command, speed + accel * delay)
    return delay * (speed + end) / 2 + end * end / (2 * decel)


class OdometryTrack:
    """Odometry progress along the move axis, kept by source stamp and arrival time."""

    def __init__(self, feedback, progress):
        self.feedback, self.progress = feedback, progress
        self.origin = None
        self.samples = []  # (stamp, arrival, progress)
        self.trim = True

    def update(self):
        sample = fresh(self.feedback, "odometry")
        if sample is None:
            return False
        if self.origin is None:
            self.origin = sample[:3]
        if not self.samples or sample[3] > self.samples[-1][0]:
            self.samples.append((sample[3], sample[4], self.progress(relative(self.origin, sample[:3]))))
            while self.trim and self.samples[-1][1] - self.samples[0][1] > ODOM_KEEP_S:
                self.samples.pop(0)
        return True

    def interpolate(self, key, value, out=2):
        """Field `out` where field `key` (0 stamp, 1 arrival) equals value; None outside the track."""
        samples = self.samples
        if not samples or not samples[0][key] <= value <= samples[-1][key]:
            return None
        for i in range(len(samples) - 1, 0, -1):
            a, b = samples[i - 1], samples[i]
            if a[key] <= value <= b[key]:
                f = (value - a[key]) / (b[key] - a[key]) if b[key] != a[key] else 1.0
                return a[out] + f * (b[out] - a[out])
        return samples[0][out]

    def speed(self):
        """(speed, acceleration or None) at the latest sample's arrival, or None."""
        if not self.samples:
            return None
        t_end = self.samples[-1][1]
        recent = [(s[1] - t_end, s[2]) for s in self.samples if s[1] >= t_end - ODOM_WINDOW_S]
        if len(recent) >= 8 and recent[0][0] <= -0.8 * ODOM_WINDOW_S:
            fit = _polyfit(recent, 2)
            if fit:
                return fit[1], 2 * fit[2]
        recent = [r for r in recent if r[0] >= -ODOM_LINEAR_WINDOW_S]
        fit = _polyfit(recent, 1) if len(recent) >= 3 else None
        return (fit[1], None) if fit else None


def _polyfit(points, degree):
    """Least-squares polynomial coefficients (c0, c1[, c2]) of (t, p) points, or None."""
    n = degree + 1
    a = [[sum(t ** (i + j) for t, _ in points) for j in range(n)] for i in range(n)]
    b = [sum(p * t ** i for t, p in points) for i in range(n)]
    for col in range(n):  # Gaussian elimination with partial pivoting
        pivot = max(range(col, n), key=lambda r: abs(a[r][col]))
        if abs(a[pivot][col]) < 1e-15:
            return None
        a[col], a[pivot], b[col], b[pivot] = a[pivot], a[col], b[pivot], b[col]
        for r in range(col + 1, n):
            f = a[r][col] / a[col][col]
            a[r] = [x - f * y for x, y in zip(a[r], a[col])]
            b[r] -= f * b[col]
    c = [0.0] * n
    for r in range(n - 1, -1, -1):
        c[r] = (b[r] - sum(a[r][k] * c[k] for k in range(r + 1, n))) / a[r][r]
    return c


def nominal_endpoint(vx, vy, wz, duration):
    """Where a constant body twist ends after duration, in the starting body frame."""
    phi = wz * duration
    if abs(phi) < 1e-9:
        return vx * duration, vy * duration, phi
    s, c = math.sin(phi), math.cos(phi)
    return (vx * s + vy * (c - 1)) / wz, (vx * (1 - c) + vy * s) / wz, phi


def compose(base, delta):
    x, y = rotate(delta[0], delta[1], base[2])
    return base[0] + x, base[1] + y, base[2] + delta[2]


def relative(origin, pose):
    """pose expressed in origin's body frame (yaw unwrapped, not wrapped)."""
    x, y = rotate(pose[0] - origin[0], pose[1] - origin[1], -origin[2])
    return x, y, pose[2] - origin[2]


class Displacement:
    """Displacement from the start in the starting body frame, from the best fresh source.

    Starts on localization when it is healthy. If the active source drops out it continues on the
    other one from the displacement reached so far, so a localization dropout does not end the
    move; with no fresh source at all it returns None and the move falls back to time only."""

    def __init__(self, feedback):
        self.feedback = feedback
        self.source = None
        self.sources = []
        self.offset = (0.0, 0.0, 0.0)
        self.origin = None
        self.last = None
        self.last_pose = None
        self.stamp = self.arrival = None
        # (other source, its pose, displacement) taken when the active source last delivered a
        # new pose: the hand-over point if the active source drops out. Handing over at the time
        # of the drop-out instead would lose the travel during the freshness window (0.3 s).
        self.anchor = None

    def begin(self):
        for source in ("localization", "odometry"):
            pose = self.feedback.pose(source)
            if pose:
                self._switch(source, pose, (0.0, 0.0, 0.0))
                return True
        return False

    def _switch(self, source, origin, offset):
        self.source, self.origin, self.offset = source, origin, offset
        self.last_pose = self.anchor = None
        if not self.sources or self.sources[-1] != source:
            self.sources.append(source)

    @staticmethod
    def _other(source):
        return "odometry" if source == "localization" else "localization"

    def age(self):
        """Seconds since the active source's current pose arrived (localization comes at 10 Hz)."""
        with self.feedback.lock:
            pose = self.feedback.poses.get(self.source)
        return max(0.0, self.feedback.clock() - pose[4]) if pose else 0.0

    def read(self):
        if self.source is None:
            return None
        full = fresh(self.feedback, self.source)
        if full is None:
            other = self._other(self.source)
            full = fresh(self.feedback, other)
            if full is None:
                return None
            log(f"{self.source} unavailable; continuing on {other}")
            if self.anchor is not None:
                self._switch(other, self.anchor[0], self.anchor[1])
            else:
                self._switch(other, full[:3], self.last or (0.0, 0.0, 0.0))
        pose, self.stamp, self.arrival = full[:3], full[3], full[4]
        self.last = compose(self.offset, relative(self.origin, pose))
        if pose != self.last_pose:
            self.last_pose = pose
            other = self.feedback.pose(self._other(self.source))
            self.anchor = (other, self.last) if other else None
        return self.last


class OpenLoop:

    def __init__(self, feedback, send, blocked, stop, vx, vy, vyaw_deg, duration, linear_decel,
                 angular_decel_deg, linear_delay=0.3, angular_delay=0.3, clock=time.monotonic,
                 sleep=time.sleep):
        self.feedback, self.send, self.blocked, self.stop = feedback, send, blocked, stop
        self.clock, self.sleep, self.period = clock, sleep, 1.0 / RATE_HZ
        self.twist = (float(vx), float(vy), math.radians(float(vyaw_deg)))
        self.duration = float(duration)
        self.target = nominal_endpoint(*self.twist, self.duration)
        distance = math.hypot(self.target[0], self.target[1])
        if abs(self.target[2]) / YAW_UNIT >= distance / POS_UNIT:
            self.axis, self.goal = "angular", abs(self.target[2])
            self.speed = abs(self.twist[2])
            self.decel, self.accel = math.radians(float(angular_decel_deg)), ANGULAR_ACCEL
            self.delay = float(angular_delay)
        else:
            self.axis, self.goal = "linear", distance
            self.direction = (self.target[0] / distance, self.target[1] / distance)
            self.speed = math.hypot(self.twist[0], self.twist[1])
            self.decel, self.accel = float(linear_decel), LINEAR_ACCEL
            self.delay = float(linear_delay)
        self.extension = min(EXTENSION_MAX_S, max(0.25 * self.duration,
                                                  EXTENSION_BASE_S + self.speed / self.accel))
        # Localization comes at 10 Hz: a fast move steps further between samples than the
        # closed-loop card's jump limits (10°, 0.2 m), which would latch it as a jump.
        linear, angular = math.hypot(self.twist[0], self.twist[1]), abs(self.twist[2])
        feedback.jump_m = max(shared.JUMP_M, shared.JUMP_M + JUMP_INTERVALS_S * linear)
        feedback.jump_rad = max(shared.JUMP_RAD, shared.JUMP_RAD + JUMP_INTERVALS_S * angular)
        self.displacement = Displacement(feedback)
        self.odometry = OdometryTrack(feedback, self.progress)
        self.scale = 1.0        # localization / odometry progress, fitted during the move
        self.alignment = set()  # how localization was matched to odometry: stamp or arrival
        self.lags = []          # localization arrival minus odometry arrival at the same stamp
        self.speed_source = None
        self.stats = {"commands_sent": 0, "max_command_gap_s": 0.0}
        self.start_delay = self.start_reason = None
        self.zero = None   # (progress, along speed, time) when the speed was zeroed
        self.peak = {"linear_m_s": 0.0, "yaw_deg_s": 0.0}
        self.settled = False
        self.coast = None
        self.coast_sample = None
        self.extension_used = 0.0

    def progress(self, d):
        if self.axis == "angular":
            return math.copysign(1, self.target[2]) * d[2]
        return d[0] * self.direction[0] + d[1] * self.direction[1]

    def run(self, deadline):
        """Return (status, result); deadline is the worker's clock time to have finished by."""
        status, reason = "completed", None
        try:
            reason = self._stream(deadline)
        except Stopped as why:
            status = "cancelled" if str(why) == "cancelled" else "error"
            reason = str(why)
        if status == "completed":
            self._settle()
        return status, self.result(reason)

    def _stream(self, deadline):
        first = self.clock()
        tracked = self.displacement.begin()
        moved = False
        limit = None
        history = []
        last_sent = None
        along = 0.0
        while True:
            now = self.clock()
            if self.stop.is_set():
                raise Stopped("cancelled")
            elapsed = now - first
            why = self.blocked(elapsed < WAKE_S or (not moved and elapsed < WAKE_MAX_S))
            if why:
                raise Stopped(why)
            if now > deadline:
                raise Stopped("timeout")
            odometry = self.odometry.update()
            d = self.displacement.read() if tracked else None
            if tracked and d is None:
                tracked = False  # no fresh source left: finish on time, without extension
                log("no fresh pose source; finishing on time only")
            if d is not None:
                p = self.progress(d)
                # Fallback speed from distinct pose samples, timed by their arrival.
                arrived = self.displacement.arrival
                if not history or arrived > history[-1][0]:
                    history.append((arrived, p, d))
                while len(history) > 2 and history[-1][0] - history[1][0] >= VELOCITY_WINDOW_S:
                    history.pop(0)
                span = history[-1][0] - history[0][0]
                mid = None
                if span > 0:
                    along = (p - history[0][1]) / span
                    mid = (history[0][0] + history[-1][0]) / 2
                    old = history[0][2]
                    self.peak["linear_m_s"] = max(self.peak["linear_m_s"],
                                                  math.hypot(d[0] - old[0], d[1] - old[1]) / span)
                    self.peak["yaw_deg_s"] = max(self.peak["yaw_deg_s"], abs(math.degrees(d[2] - old[2])) / span)
                if not moved and (math.hypot(d[0], d[1]) >= START_M or abs(d[2]) >= START_RAD):
                    moved, self.start_reason = True, "moving"
                p_now, speed = self._estimate(p, now, odometry)
                accel = self.accel
                if speed is not None:
                    along, measured = speed  # odometry: speed now, measured acceleration
                    if measured is not None:
                        accel = min(3 * self.accel, max(0.0, measured))
                elif mid is not None and 0 < along < ACCELERATING * self.speed:
                    # Pose window average at its midpoint: carry it forward while accelerating.
                    along = min(self.speed, along + self.accel * (now - mid))
                # Short, fast moves stop before reaching the commanded speed: the base keeps
                # accelerating through the response delay.
                accelerating = accel > 0 and 0 < along < ACCELERATING * self.speed
                if p_now is None:
                    p_now = p + max(0.0, along) * (now - arrived)  # the pose is as old as its arrival
                # Opposite motion cannot contribute a positive stopping distance. Look one loop
                # period ahead so the zero is not sent a period late.
                v = max(0.0, along)
                ramp = (accel, self.speed) if accelerating else None
                coast = coast_distance(v, self.delay, self.decel, ramp)
                if p_now + v * self.period + coast >= self.goal:
                    self.zero = (p_now, along, now, ramp)
                    self.odometry.trim = False
                    return "target_reached"
            if limit is None and (moved or elapsed >= START_GRACE_S or not tracked):
                if self.start_reason is None:
                    self.start_reason = "grace" if tracked else "no_feedback"
                self.start_delay = elapsed
                limit = now + self.duration
            if limit is not None:
                end = limit + (self.extension if tracked else 0.0)
                if now >= end:
                    self.extension_used = max(0.0, now - limit)
                    if d is not None:
                        self.zero = (p_now, along, now, None)
                        self.odometry.trim = False
                    return "time_limit" if tracked else "time_only"
            if last_sent is not None:
                self.stats["max_command_gap_s"] = max(self.stats["max_command_gap_s"], now - last_sent)
            last_sent = now
            if not self.send(*self.twist):
                raise Stopped("speed_command_failed")
            self.stats["commands_sent"] += 1
            self.sleep(max(0.0, self.period - (self.clock() - now)))

    def _estimate(self, p, now, odometry):
        """(progress now, (speed, its time)) from odometry joined to the active pose source;
        (None, None) without odometry speed."""
        speed = self.odometry.speed() if odometry else None
        if speed is None:
            self.speed_source = self.speed_source or "pose"
            return None, None
        self.speed_source = "odometry"
        last = self.odometry.samples[-1]
        ahead = max(0.0, now - last[1])
        accel = speed[1] or 0.0
        rate = self.scale * (speed[0] + accel * ahead)
        measured = None if speed[1] is None else self.scale * speed[1]
        if self.displacement.source == "odometry":
            return p + rate * max(0.0, now - self.displacement.arrival), (rate, measured)
        # Odometry progress when the localization pose was taken: matched by source stamp, or by
        # arrival when the stamps do not overlap (different clocks).
        ref = self.odometry.interpolate(0, self.displacement.stamp)
        if ref is not None:
            self.alignment.add("stamp")
            at = self.odometry.interpolate(0, self.displacement.stamp, 1)
            if len(self.lags) < 200:
                self.lags.append(self.displacement.arrival - at)
        else:
            ref = self.odometry.interpolate(1, self.displacement.arrival)
            if ref is None:
                return None, (rate, measured)
            self.alignment.add("arrival")
        if abs(ref) >= SCALE_MIN[self.axis] and p * ref > 0:
            low, high = SCALE_BOUNDS
            self.scale = min(high, max(low, p / ref))
            rate = self.scale * (speed[0] + accel * ahead)
            measured = None if speed[1] is None else self.scale * speed[1]
        travel = self.scale * (last[2] - ref + (speed[0] + accel * ahead / 2) * ahead)
        return p + travel, (rate, measured)

    def _trace_decel(self):
        """Braking deceleration from the odometry speed after zero: the slope between 75 % and
        25 % of the peak speed. None if the trace is too short."""
        at = self.zero[2]
        points = [(s[1], s[2]) for s in self.odometry.samples if s[1] >= at - 0.05]
        speeds = []
        for i in range(len(points) - 4):
            (t0, p0), (t1, p1) = points[i], points[i + 4]
            if t1 > t0:
                speeds.append(((t0 + t1) / 2, self.scale * (p1 - p0) / (t1 - t0)))
        if not speeds:
            return None
        top = max(range(len(speeds)), key=lambda i: speeds[i][1])
        peak = speeds[top][1]
        band = [(t, v) for t, v in speeds[top:] if 0.25 * peak <= v <= 0.75 * peak]
        if peak <= 0 or len(band) < 3:
            return None
        n = len(band)
        mt, mv = sum(t for t, _ in band) / n, sum(v for _, v in band) / n
        var = sum((t - mt) ** 2 for t, _ in band)
        if var <= 0:
            return None
        slope = sum((t - mt) * (v - mv) for t, v in band) / var
        return -slope if slope < 0 else None

    def _learn(self):
        """Decel from the speed trace, then the delay that makes the model match the coast."""
        _, along, _, accel = self.zero
        low, high = DECEL_BOUNDS[self.axis]
        traced = self._trace_decel()
        decel = min(high, max(low, traced)) if traced else self.decel
        if self.coast <= coast_distance(along, 0.0, decel, accel):
            delay, decel = 0.0, min(high, max(low, along * along / (2 * self.coast)))
        else:
            lo, hi = 0.0, DELAY_MAX_S
            for _ in range(40):
                mid = (lo + hi) / 2
                lo, hi = (mid, hi) if coast_distance(along, mid, decel, accel) < self.coast else (lo, mid)
            delay = (lo + hi) / 2
        self.coast_sample = {"axis": self.axis, "delay_s": delay,
                             "decel": decel if self.axis == "linear" else math.degrees(decel),
                             "decel_from": "trace" if traced else "model"}

    def _settle(self):
        """Hold zero speed until the pose is still, then measure the coast for calibration."""
        since = self.clock()
        anchor = anchor_at = None
        while self.clock() - since < SETTLE_LIMIT_S:
            if self.stop.is_set() or not self.send(0.0, 0.0, 0.0):
                return
            self.odometry.update()
            d = self.displacement.read()
            if d is None:
                return
            now = self.clock()
            if anchor is None or math.hypot(d[0] - anchor[0], d[1] - anchor[1]) > SETTLE_M \
                    or abs(d[2] - anchor[2]) > SETTLE_RAD:
                anchor, anchor_at = d, now
            elif now - anchor_at >= SETTLE_WINDOW_S:
                self.settled = True
                break
            self.sleep(self.period)
        if not self.settled or self.zero is None:
            return
        progress, along = self.zero[:2]
        self.coast = self.progress(self.displacement.last) - progress
        if along >= LEARN_MIN_SPEED[self.axis] and self.coast >= LEARN_MIN_COAST[self.axis] \
                and len(self.displacement.sources) == 1:
            self._learn()

    def result(self, reason):
        def frame(v):
            return v and {"forward_m": round(v[0], 4), "left_m": round(v[1], 4),
                          "yaw_deg": round(math.degrees(v[2]), 2)}
        moved = self.displacement.last
        unit = (lambda v: round(v, 4)) if self.axis == "linear" else (lambda v: round(math.degrees(v), 2))
        out = {"stop_reason": reason,
               "pose_source": "+".join(self.displacement.sources) or None,
               "progress_axis": self.axis,
               "target": frame(self.target), "moved": frame(moved),
               "error": moved and {"forward_m": round(moved[0] - self.target[0], 4),
                                   "left_m": round(moved[1] - self.target[1], 4),
                                   "yaw_deg": round(math.degrees(moved[2] - self.target[2]), 2)},
               "start_delay_s": None if self.start_delay is None else round(self.start_delay, 2),
               "start_reason": self.start_reason,
               "extension_s": round(self.extension_used, 2),
               "extension_limit_s": round(self.extension, 2),
               "settled": self.settled,
               "zero_progress": self.zero and unit(self.zero[0]),
               "zero_speed": self.zero and unit(self.zero[1]),
               "coast": None if self.coast is None else unit(self.coast),
               "peak_linear_m_s": round(self.peak["linear_m_s"], 3),
               "peak_yaw_deg_s": round(self.peak["yaw_deg_s"], 2),
               "decel_used": round(self.decel if self.axis == "linear" else math.degrees(self.decel), 3),
               "delay_used_s": round(self.delay, 3),
               "speed_source": self.speed_source,
               "odometry_scale": round(self.scale, 4),
               "alignment": "+".join(sorted(self.alignment)) or None,
               "localization_lag_s": round(sorted(self.lags)[len(self.lags) // 2], 3) if self.lags else None,
               **self.stats}
        out["max_command_gap_s"] = round(out["max_command_gap_s"], 4)
        if self.coast_sample is not None:
            out["coast_sample"] = {**self.coast_sample, "delay_s": round(self.coast_sample["delay_s"], 3),
                                   "decel": round(self.coast_sample["decel"], 3)}
        return out


def main(host, port, vx, vy, vyaw_deg, duration_s, linear_decel, angular_decel_deg, linear_delay,
         angular_delay, timeout_s, result_fd, mode="move"):
    def motion(feedback, exceptions, send, stop, deadline):
        loop = OpenLoop(feedback, send, exceptions.blocked, stop, vx, vy, vyaw_deg, duration_s,
                        float(linear_decel), float(angular_decel_deg), float(linear_delay),
                        float(angular_delay))
        log(f"start vx={vx} vy={vy} vyaw={vyaw_deg} duration={duration_s} axis={loop.axis} "
            f"decel={loop.result(None)['decel_used']} delay={loop.delay:.3f} "
            f"budget={deadline - time.monotonic():.1f}s")
        return loop.run(deadline - shared.RELEASE_RESERVE_S)
    return shared.serve(host, port, timeout_s, result_fd, mode, motion)


if __name__ == "__main__":
    # Same exit as relative_move_worker: skip an interpreter shutdown that can block in the SDK.
    import os
    try:
        code = main(*sys.argv[1:])
    except BaseException:
        import traceback
        traceback.print_exc()
        code = 1
    sys.stdout.flush()
    sys.stderr.flush()
    os._exit(code if isinstance(code, int) else 1)
