"""One open-loop base_drive move, run with the vendor SDK's CPython 3.12 (see chassis_move.py).

argv: host port vx_m_s vy_m_s vyaw_deg_s duration_s linear_decel_m_s2 angular_decel_deg_s2
      timeout_s result_fd [stop_only]

The move streams one constant body twist; it is not a position controller. Its nominal endpoint
is where that twist would take the base in duration_s, and the move zeroes the speed once the
measured progress plus the predicted coast reaches it, or when the time limit runs out. Progress
comes from laser localization when it is healthy (wheel odometry under-reads turns in place and
misses heading drift), otherwise from odometry. After each completed move the coast is measured
and returned as a deceleration sample, so the card can refine the prediction for the next move.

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
EXTENSION_BASE_S, EXTENSION_MAX_S = 1.0, 5.0
VELOCITY_WINDOW_S = 0.2   # localization arrives at 10 Hz: at least two intervals
# Settling after zero: still within these bounds for SETTLE_WINDOW_S, at most SETTLE_LIMIT_S.
SETTLE_M, SETTLE_RAD = 0.003, math.radians(0.3)
SETTLE_WINDOW_S, SETTLE_LIMIT_S = 0.4, 6.0  # 3 m/s coasts several seconds
# A coast sample is used for calibration only above these speeds and distances (quantization).
LEARN_MIN_SPEED = {"linear": 0.05, "angular": math.radians(3)}
LEARN_MIN_COAST = {"linear": 0.005, "angular": math.radians(0.3)}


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
        pose = self.feedback.pose(self.source)
        if pose is None:
            other = self._other(self.source)
            current = self.feedback.pose(other)
            if current is None:
                return None
            log(f"{self.source} unavailable; continuing on {other}")
            if self.anchor is not None:
                self._switch(other, self.anchor[0], self.anchor[1])
            else:
                self._switch(other, current, self.last or (0.0, 0.0, 0.0))
            pose = current
        self.last = compose(self.offset, relative(self.origin, pose))
        if pose != self.last_pose:
            self.last_pose = pose
            other = self.feedback.pose(self._other(self.source))
            self.anchor = (other, self.last) if other else None
        return self.last


class OpenLoop:

    def __init__(self, feedback, send, blocked, stop, vx, vy, vyaw_deg, duration, linear_decel,
                 angular_decel_deg, clock=time.monotonic, sleep=time.sleep):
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
        else:
            self.axis, self.goal = "linear", distance
            self.direction = (self.target[0] / distance, self.target[1] / distance)
            self.speed = math.hypot(self.twist[0], self.twist[1])
            self.decel, self.accel = float(linear_decel), LINEAR_ACCEL
        self.extension = min(EXTENSION_MAX_S, max(0.25 * self.duration,
                                                  EXTENSION_BASE_S + self.speed / self.accel))
        self.displacement = Displacement(feedback)
        self.stats = {"commands_sent": 0, "max_command_gap_s": 0.0}
        self.start_delay = self.start_reason = None
        self.zero = None   # (progress, along speed) when the speed was zeroed
        self.peak = {"linear_m_s": 0.0, "yaw_deg_s": 0.0}
        self.settled = False
        self.coast = None
        self.decel_sample = None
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
            d = self.displacement.read() if tracked else None
            if tracked and d is None:
                tracked = False  # no fresh source left: finish on time, without extension
                log("no fresh pose source; finishing on time only")
            if d is not None:
                p = self.progress(d)
                # Velocity from distinct samples only, timed by their arrival: the loop runs at
                # 50 Hz, localization arrives at 10 Hz.
                arrived = now - self.displacement.age()
                if not history or arrived > history[-1][0]:
                    history.append((arrived, p, d))
                while len(history) > 2 and history[-1][0] - history[1][0] >= VELOCITY_WINDOW_S:
                    history.pop(0)
                span = history[-1][0] - history[0][0]
                if span > 0:
                    along = (p - history[0][1]) / span
                    old = history[0][2]
                    self.peak["linear_m_s"] = max(self.peak["linear_m_s"],
                                                  math.hypot(d[0] - old[0], d[1] - old[1]) / span)
                    self.peak["yaw_deg_s"] = max(self.peak["yaw_deg_s"], abs(math.degrees(d[2] - old[2])) / span)
                if not moved and (math.hypot(d[0], d[1]) >= START_M or abs(d[2]) >= START_RAD):
                    moved, self.start_reason = True, "moving"
                # The window average describes its midpoint. While the base is still accelerating
                # (short, fast moves stop before reaching the commanded speed) carry it forward at
                # the chassis acceleration, up to the commanded speed.
                if span > 0 and 0 < along < ACCELERATING * self.speed:
                    mid = (history[0][0] + history[-1][0]) / 2
                    along = min(self.speed, along + self.accel * (now - mid))
                # Where the base is now: the pose is as old as its arrival.
                p_now = p + max(0.0, along) * (now - arrived)
                # Opposite motion cannot contribute a positive stopping distance.
                coast = max(0.0, along) ** 2 / (2 * self.decel)
                if p_now + coast >= self.goal:
                    self.zero = (p_now, along)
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
                        self.zero = (self.progress(d) + max(0.0, along) * self.displacement.age(), along)
                    return "time_limit" if tracked else "time_only"
            if last_sent is not None:
                self.stats["max_command_gap_s"] = max(self.stats["max_command_gap_s"], now - last_sent)
            last_sent = now
            if not self.send(*self.twist):
                raise Stopped("speed_command_failed")
            self.stats["commands_sent"] += 1
            self.sleep(max(0.0, self.period - (self.clock() - now)))

    def _settle(self):
        """Hold zero speed until the pose is still, then measure the coast for calibration."""
        since = self.clock()
        anchor = anchor_at = None
        while self.clock() - since < SETTLE_LIMIT_S:
            if self.stop.is_set() or not self.send(0.0, 0.0, 0.0):
                return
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
        progress, along = self.zero
        self.coast = self.progress(self.displacement.last) - progress
        if along >= LEARN_MIN_SPEED[self.axis] and self.coast >= LEARN_MIN_COAST[self.axis] \
                and len(self.displacement.sources) == 1:
            sample = along ** 2 / (2 * self.coast)
            self.decel_sample = sample if self.axis == "linear" else math.degrees(sample)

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
               **self.stats}
        out["max_command_gap_s"] = round(out["max_command_gap_s"], 4)
        if self.decel_sample is not None:
            out["decel_sample"] = {"axis": self.axis, "value": round(self.decel_sample, 3)}
        return out


def main(host, port, vx, vy, vyaw_deg, duration_s, linear_decel, angular_decel_deg, timeout_s,
         result_fd, mode="move"):
    def motion(feedback, exceptions, send, stop, deadline):
        loop = OpenLoop(feedback, send, exceptions.blocked, stop, vx, vy, vyaw_deg, duration_s,
                        float(linear_decel), float(angular_decel_deg))
        log(f"start vx={vx} vy={vy} vyaw={vyaw_deg} duration={duration_s} axis={loop.axis} "
            f"decel={loop.result(None)['decel_used']} budget={deadline - time.monotonic():.1f}s")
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
