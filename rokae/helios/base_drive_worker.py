"""One open-loop base_drive move, run with the vendor SDK's CPython 3.12 (see chassis_move.py).

argv: host port vx_m_s vy_m_s vyaw_deg_s duration_s calibration_json timeout_s result_fd [stop_only]

Same approach as the Q1 `loco` card: stream one constant twist for a calibrated time, then zero.
The time is computed before the move from the direction's calibration, so that the move ends where
the twist would take the base in duration_s. Pose feedback never ends or steers the move: it only
shows when the waking base starts to follow the command, which starts the clock, and measures the
result once the base is still.

Connection, chassis-exception and wake handling, speed-control acquisition, release and the
result pipe are shared with relative_move_worker.serve.
"""

import json
import math
import sys
import time
from collections import deque, namedtuple

from rokae.helios import relative_move_worker as shared
from rokae.helios.relative_move_worker import RATE_HZ, WAKE_MAX_S, WAKE_S, Stopped, rotate

log = shared.log

# The base wakes its motors and steers its wheels first (up to 2.7 s on the robot) and discards the
# command meanwhile. The start is read back from the ramp: every step of the odometry (1 cm, about
# 1.7 deg) dates it once by the calibrated ramp, and the median counts. The robot's ramp repeats
# within a few hundredths of a second; a speed threshold dated the start up to 0.4 s late and was
# behind most of the scatter between runs.
# Dated from this much of the ramp: the wheels still steer during the first 10 cm, which dates a
# base that was already awake about 0.1 s early.
START_PROGRESS = {"linear": 0.3, "angular": math.radians(30)}
START_RAMP_S = 1.5  # or from this long at most, for a slow move
START_SHARE = 0.5  # or from this share of the progress expected when the speed is zeroed
START_STEP = {"linear": 0.005, "angular": math.radians(0.5)}  # smaller changes are no step
START_PAUSE_S = 0.4  # standing still this long after a step: that was the wheels steering
START_GRACE_S = 5.0  # no start seen: the clock starts anyway
SPEED_WINDOW_S = 0.15
# The axis with more tolerance units to cover decides the command time of a combined move.
POS_UNIT, YAW_UNIT = 0.03, math.radians(1.5)
JUMP_INTERVALS_S = 0.3  # pose jump limit widened by this much travel at the commanded speed
# Settling after zero: still within these bounds for SETTLE_WINDOW_S, at most SETTLE_LIMIT_S.
SETTLE_M, SETTLE_RAD = 0.003, math.radians(0.3)
SETTLE_WINDOW_S, SETTLE_LIMIT_S = 0.4, 9.0  # measured: 3 s from 1.5 m/s, so about 6 s from 3 m/s
TRACE_PERIOD_S, TRACE_SAMPLES = 0.05, 160  # logged for calibration: first and last 8 s of a move
TRACE_LINE_BYTES = 3500  # split longer traces: common.logsafe cuts a record at about 4 KB

# axis, unit direction (linear) or sign (angular), calibration direction, command time from the
# start, the highest speed the base should reach, the cruise speed and the ramp (SI, radians).
Plan = namedtuple("Plan", "target axis along direction command_s peak speed accel")


def nominal_endpoint(vx, vy, wz, duration):
    """Where a constant body twist ends after duration, in the starting body frame."""
    phi = wz * duration
    if abs(phi) < 1e-9:
        return vx * duration, vy * duration, phi
    s, c = math.sin(phi), math.cos(phi)
    return (vx * s + vy * (c - 1)) / wz, (vx * (1 - c) + vy * s) / wz, phi


def command_time(travel, speed, accel, decel, lag):
    """(command time from the first motion, peak speed) for a base that ramps to speed at accel,
    follows a zero command lag seconds late and then brakes at decel, to cover travel in total."""
    ramp = math.sqrt(2 * travel / (accel * (1 + accel / decel)))  # never reaches the full speed
    if accel * ramp <= speed:
        return max(0.0, ramp - lag), accel * ramp
    return max(0.0, travel / speed + speed / (2 * accel) - speed / (2 * decel) - lag), speed


def ramp_progress(t, speed, accel):
    """Progress t seconds after the start of a ramp to speed at accel."""
    return accel * t * t / 2 if accel * t <= speed else speed * t - speed * speed / (2 * accel)


def ramp_time(progress, speed, accel):
    """Inverse of ramp_progress."""
    if progress <= speed * speed / (2 * accel):
        return math.sqrt(2 * progress / accel)
    return progress / speed + speed / (2 * accel)


def measured_error(points, speed):
    """Overshoot measured at this commanded speed: linear between the [speed, error] points, in
    proportion to the speed below the first one, constant above the last one."""
    previous = (0.0, 0.0)
    for at, error in points:
        if speed <= at:
            return previous[1] + (error - previous[1]) * (speed - previous[0]) / (at - previous[0])
        previous = at, error
    return previous[1]


def plan(vx, vy, vyaw_deg, duration, calibration):
    """Command time for a twist; calibration holds, per direction, the base model (scale, accel,
    decel, lag_s) and the errors measured with it, which are taken off the travel."""
    wz = math.radians(vyaw_deg)
    target = nominal_endpoint(vx, vy, wz, duration)
    path = math.hypot(vx, vy) * duration
    if abs(target[2]) / YAW_UNIT >= path / POS_UNIT:
        axis, along = "angular", math.copysign(1.0, wz)
        direction = "turn_left" if wz > 0 else "turn_right"
        travel, speed, unit = abs(target[2]), abs(wz), math.radians(1)
    else:
        axis, along = "linear", (vx * duration / path, vy * duration / path)
        if abs(vx) >= abs(vy):
            direction = "forward" if vx > 0 else "backward"
        else:
            direction = "left" if vy > 0 else "right"
        travel, speed, unit = path, math.hypot(vx, vy), 1.0
    c = calibration[direction]
    travel -= min(measured_error(c["error"], speed / unit) * unit, travel / 2)
    command_s, peak = command_time(travel, speed * c["scale"], c["accel"] * unit, c["decel"] * unit, c["lag_s"])
    return Plan(target, axis, along, direction, command_s, peak, speed * c["scale"], c["accel"] * unit)


def relative(origin, pose):
    """pose expressed in origin's body frame (yaw unwrapped, not wrapped)."""
    x, y = rotate(pose[0] - origin[0], pose[1] - origin[1], -origin[2])
    return x, y, pose[2] - origin[2]


class OpenLoop:

    def __init__(self, feedback, send, blocked, stop, vx, vy, vyaw_deg, duration, calibration,
                 clock=time.monotonic, sleep=time.sleep, codes=lambda: None):
        self.codes = codes  # chassis exceptions (level, codes), for the log
        self.feedback, self.send, self.blocked, self.stop = feedback, send, blocked, stop
        self.clock, self.sleep, self.period = clock, sleep, 1.0 / RATE_HZ
        self.twist = (float(vx), float(vy), math.radians(float(vyaw_deg)))
        self.duration = float(duration)
        self.plan = plan(float(vx), float(vy), float(vyaw_deg), self.duration, calibration)
        # Localization comes at 10 Hz: a fast move steps further between samples than the
        # closed-loop card's jump limits (10 deg, 0.2 m), which would latch it as a jump.
        feedback.jump_m = shared.JUMP_M + JUMP_INTERVALS_S * math.hypot(self.twist[0], self.twist[1])
        feedback.jump_rad = shared.JUMP_RAD + JUMP_INTERVALS_S * abs(self.twist[2])
        self.origins = {}
        self.track = []  # (arrival, progress along the move) over SPEED_WINDOW_S
        self.steps = []  # (arrival, progress) of the odometry steps since the base last stood still
        self.baseline = self.level = 0.0  # progress before those steps, and at the last one
        self.track_source = None
        self.source = self.moved = None
        self.start_delay = self.start_reason = None
        self.published_s = self.peak = 0.0
        self.zero_progress = None
        self.trace = {}  # source: (first samples, last samples) of (s since the first command, progress)
        self.first = None
        self.seen = []  # (s since the first command, level, codes) at every change
        self.settle_end = None  # why settling ended; only "still" makes moved the final pose
        self.stats = {"commands_sent": 0, "max_command_gap_s": 0.0}

    def run(self, deadline):
        """Return (status, result); deadline is the worker's clock time to have finished by."""
        for source in ("localization", "odometry"):
            pose = self.feedback.pose(source)
            if pose:
                self.origins[source] = pose
        status, reason = "completed", "time_elapsed"
        try:
            self._stream(deadline)
        except Stopped as why:
            reason = str(why)
            status = "cancelled" if reason == "cancelled" else "error"
        self._measure()
        if status == "completed":
            self.zero_progress = self.moved and self._progress(self.moved)
            self._settle()
        return status, self.result(reason)

    def _stream(self, deadline):
        first = last_sent = self.first = self.clock()
        end = None  # time to zero the speed, known once the base has started
        while True:
            now = self.clock()
            if self.stop.is_set():
                raise Stopped("cancelled")
            elapsed = now - first
            why = self.blocked(elapsed < WAKE_S or (end is None and elapsed < WAKE_MAX_S))
            if why:
                raise Stopped(why)
            if now > deadline:
                raise Stopped("timeout")
            self._speed()
            self._record()
            if end is None:
                started = self._started(now, first)
                if started is not None:
                    self.start_delay = started - first
                    end = started + self.plan.command_s
            if end is not None and now >= end - 1e-6:
                self.published_s = now - first
                return
            self.stats["max_command_gap_s"] = max(self.stats["max_command_gap_s"], now - last_sent)
            last_sent = now
            if not self.send(*self.twist):
                raise Stopped("speed_command_failed")
            self.stats["commands_sent"] += 1
            wait = self.period - (self.clock() - now)
            if end is not None:
                wait = min(wait, end - self.clock())  # zero on time, not up to a period late
            self.sleep(max(0.0, wait))

    def _progress(self, moved):
        if self.plan.axis == "angular":
            return self.plan.along * moved[2]
        return moved[0] * self.plan.along[0] + moved[1] * self.plan.along[1]

    def _speed(self):
        """Speed along the move over the window that ends at a new sample; None without one.

        Wheel odometry first: it is quiet at rest and comes at 40 Hz; localization is noisy, late
        and comes at 10 Hz."""
        source = next((s for s in ("odometry", "localization")
                       if s in self.origins and self.feedback.pose(s)), None)
        if source != self.track_source:
            self.track, self.steps, self.track_source = [], [], source
            self.baseline = self.level = None
        if source is None:
            return None
        with self.feedback.lock:
            sample = self.feedback.poses.get(source)
        if sample and (not self.track or sample[4] > self.track[-1][0]):
            progress = self._progress(relative(self.origins[source], sample[:3]))
            self.track.append((sample[4], progress))
            if self.start_reason is None:
                self._step(sample[4], progress)
            while len(self.track) > 2 and self.track[-1][0] - self.track[1][0] >= SPEED_WINDOW_S - 1e-6:
                self.track.pop(0)
            span = self.track[-1][0] - self.track[0][0]
            if span >= SPEED_WINDOW_S - 1e-6:
                speed = (self.track[-1][1] - self.track[0][1]) / span
                self.peak = max(self.peak, speed)
                return speed
        return None

    def _record(self):
        """Keep the progress of every source and the exceptions for the log; never used to end or
        steer the move."""
        state = self.codes()
        if state and (not self.seen or self.seen[-1][1:] != tuple(state)):
            self.seen.append((self.clock() - self.first, *state))
        for source, origin in self.origins.items():
            with self.feedback.lock:
                sample = self.feedback.poses.get(source)
            if sample is None:
                continue
            head, tail = self.trace.setdefault(source, ([], deque(maxlen=TRACE_SAMPLES)))
            kept = tail or head
            at = sample[4] - self.first
            if kept and at < kept[-1][0] + TRACE_PERIOD_S - 1e-6:
                continue
            (head if len(head) < TRACE_SAMPLES else tail).append((at, self._progress(relative(origin, sample[:3]))))

    def trace_lines(self):
        """"time:progress" lines per source, in s since the first command and m or degrees."""
        scale = 1.0 if self.plan.axis == "linear" else math.degrees(1)
        traces = {source: [f"{t:.2f}:{p * scale:.3f}" for t, p in [*head, *tail]]
                  for source, (head, tail) in self.trace.items()}
        if self.seen:
            traces["exceptions"] = [
                f"{t:.2f}:{level}:" + (",".join(f"{m}/{c}" for m, c in sorted(codes)) or "none")
                for t, level, codes in self.seen]
        lines = []
        for source, entries in traces.items():
            line = f"trace {source}"
            for entry in entries:
                if len(line) + 1 + len(entry) > TRACE_LINE_BYTES:  # ASCII only
                    lines.append(line)
                    line = f"trace {source}"
                line += " " + entry
            lines.append(line)
        return lines

    def _step(self, at, progress):
        """Collect the odometry steps along the move; standing still in between starts over."""
        if self.level is None:
            self.baseline = self.level = progress
        if progress <= self.level - START_STEP[self.plan.axis]:  # the wheels steer it backwards
            self.steps, self.baseline, self.level = [], progress, progress
        if progress - self.level < START_STEP[self.plan.axis]:
            return
        if self.steps and at - self.steps[-1][0] > START_PAUSE_S + self._pause():
            self.steps, self.baseline = [], self.level
        self.steps.append((at, progress))
        self.level = progress

    def _pause(self):
        """Time a steady slow move needs from one odometry step to the next (up to 2 cm, 2 deg)."""
        return (0.02 if self.plan.axis == "linear" else math.radians(2)) / self.plan.speed

    def _started(self, now, first):
        """When the base started to follow the command, or None while it has not."""
        p = self.plan
        enough = min(START_PROGRESS[p.axis], ramp_progress(START_RAMP_S, p.speed, p.accel),
                     START_SHARE * ramp_progress(p.command_s, p.speed, p.accel))
        if self.steps and self.steps[-1][1] - self.baseline >= enough:
            self.start_reason = "moving"
            # The first steps are the least certain ones: a small error in progress is a long time.
            dated = sorted(at - ramp_time(progress - self.baseline, p.speed, p.accel)
                           for at, progress in self.steps if progress - self.baseline >= 0.3 * enough)
            middle = len(dated) // 2
            return max(first, (dated[middle] + dated[~middle]) / 2)
        if self.track_source is None or now - first >= START_GRACE_S:
            self.start_reason = "no_feedback" if self.track_source is None else "grace"
            return now
        return None

    def _measure(self):
        """Displacement from the start: localization when it is healthy (wheel odometry reads
        turns in place 7 to 11 % short), otherwise odometry."""
        for source, origin in self.origins.items():
            pose = self.feedback.pose(source)
            if pose:
                self.source, self.moved = source, relative(origin, pose)
                return True
        return False

    def _settle(self):
        """Hold zero speed until the pose is still."""
        since = self.clock()
        anchor = anchor_at = None
        while self.clock() - since < SETTLE_LIMIT_S:
            if self.stop.is_set():
                self.settle_end = "stopped"
                return
            if not self.send(0.0, 0.0, 0.0):
                self.settle_end = "speed_command_failed"
                return
            if not self._measure():
                self.settle_end = "no_pose"
                return
            self._record()
            now, d = self.clock(), self.moved
            if anchor is None or math.hypot(d[0] - anchor[0], d[1] - anchor[1]) > SETTLE_M \
                    or abs(d[2] - anchor[2]) > SETTLE_RAD:
                anchor, anchor_at = d, now
            elif now - anchor_at >= SETTLE_WINDOW_S:
                self.settle_end = "still"
                return
            self.sleep(self.period)
        self.settle_end = "timeout"

    @property
    def settled(self):
        return self.settle_end == "still"

    def result(self, reason):
        def frame(v):
            return v and {"forward_m": round(v[0], 4), "left_m": round(v[1], 4),
                          "yaw_deg": round(math.degrees(v[2]), 2)}
        p = self.plan
        unit = (lambda v: round(v, 4)) if p.axis == "linear" else (lambda v: round(math.degrees(v), 2))
        coast = None
        if self.settled and self.zero_progress is not None:
            coast = unit(self._progress(self.moved) - self.zero_progress)
        return {"stop_reason": reason,
                "requested_duration_s": self.duration,
                "applied_duration_s": round(p.command_s, 3),
                "published_duration_s": round(self.published_s, 3),
                "calibration": p.direction,
                "start_delay_s": None if self.start_delay is None else round(self.start_delay, 2),
                "start_reason": self.start_reason,
                "pose_source": self.source,
                "target": frame(p.target), "moved": frame(self.moved),
                "error": self.moved and frame([m - t for m, t in zip(self.moved, p.target)]),
                "settled": self.settled, "settle_end": self.settle_end,
                # Along the move, in m (/s) or degrees (/s): the data for calibration.
                "expected_peak_speed": unit(p.peak), "peak_speed": unit(self.peak),
                "coast": coast,
                "commands_sent": self.stats["commands_sent"],
                "max_command_gap_s": round(self.stats["max_command_gap_s"], 4)}


def main(host, port, vx, vy, vyaw_deg, duration_s, calibration, timeout_s, result_fd, mode="move"):
    shared.LOG_NAME = "base_drive"
    loops = []

    def motion(feedback, exceptions, send, stop, deadline):
        loop = OpenLoop(feedback, send, exceptions.blocked, stop, vx, vy, vyaw_deg, duration_s,
                        json.loads(calibration), codes=lambda: exceptions.state[:2])
        log(f"start vx={vx} vy={vy} vyaw={vyaw_deg} duration={duration_s} "
            f"applied={loop.plan.command_s:.3f} calibration={loop.plan.direction} "
            f"budget={deadline - time.monotonic():.1f}s")
        loops.append(loop)
        return loop.run(deadline - shared.RELEASE_RESERVE_S)
    code = shared.serve(host, port, timeout_s, result_fd, mode, motion)
    for loop in loops:  # only now: writing the log must not delay the zero speed after a stop
        for line in loop.trace_lines():
            log(line)
    return code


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
