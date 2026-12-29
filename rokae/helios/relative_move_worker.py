"""One relative chassis move, run with the vendor SDK's CPython 3.12 (see relative_move.py).

argv: host port x_m y_m yaw_deg max_linear_m_s max_angular_deg_s timeout_s result_fd [stop_only].
Writes one JSON result line to result_fd (a pipe from relative_move.py) and exits; SIGTERM cancels
the move. stdout and stderr are left as inherited: the vendor SDK's native diagnostics go to the
container log, and Python output is made line-atomic with common.logsafe.
"""

import json
import math
import os
import signal
import sys
import threading
import time

POS_TOL = 0.03
YAW_TOL = math.radians(1.5)
FRESH_S = 0.3              # a pose older than this stops the move
JUMP_M, JUMP_RAD = 0.2, math.radians(10)  # larger steps between samples are rejected
CONFIDENCE_MIN = 0.5
LINEAR_ACCEL, LINEAR_DECEL = 0.4, 0.25      # m/s²; 0.36 m/s measured to coast 0.12 m
ANGULAR_ACCEL, ANGULAR_DECEL = math.radians(45), math.radians(29)
MIN_LINEAR, MIN_ANGULAR = 0.02, math.radians(2)
# Startup includes wheel steering, motor wake-up, acceleration and pose quantization. It is
# NOT a transport delay: integrating commands over that interval invents travelled distance.
# Taper continuously on measured distance instead, retaining one direction until settling.
RESPONSE_S, DELAY_MAX_S = 3.0, 3.0
DEFAULT_DELAY_S = 1.0
MOTION_FRACTION = 6
START_LINEAR, START_ANGULAR = 0.06, math.radians(6)
HEADING_GAIN = 0.5
CROSS_GAIN = 0.5           # 1/s, pulls the base back onto the line from start to target
SETTLE_WINDOW_S, SETTLE_LIMIT_S = 0.3, 3.0
SETTLE_M, SETTLE_RAD = 0.005, math.radians(0.4)
STALL_S = 5.0              # covers motor wake-up and wheel steering before the base moves
CORRECTIONS = 5
RELEASE_ZERO_S = 1.0       # stop sending zeros after this, then release control
RELEASE_RESERVE_S = 5.0    # left of the budget for release (zeros + one 3 s close call)
VELOCITY_WINDOW_S = 0.2   # average pose differences over several quantized odometry samples
STOP_LEAD_S = 0.8         # choose when to zero only AFTER feedback enters the goal tolerance
# Translation aims well inside POS_TOL: on the robot (8ab1500) zeroing anywhere up to 3 cm left
# the base 2-2.5 cm short, at the edge of the tolerance. At the 2 cm/s creep it coasts ~2 mm.
POS_AIM = 0.01
PROGRESS_LOG_S = 0.5
RATE_HZ = 50               # the vendor wants more than 20 Hz
ACQUIRE_ATTEMPTS = 3       # set_third_speed_ctrl times out while idle motors wake
# Keep asking for speed control this long before giving up, so one press still moves when the
# base refuses it for a moment (2026-12-09 on 86abaa0: three refusals within ~1.5 s ended the
# move). Each SDK call may itself take up to 3 s; the card's 40 s overhead covers the wait.
ACQUIRE_WINDOW_S = 8.0
ACQUIRE_RETRY_S = 0.5
# A waking base briefly reports level 1 with these (module, code) pairs: motors resting,
# not enabled, brake; 116/1 is the always-present scheduler heartbeat.
WAKE_CODES = frozenset({(2, 1), (2, 2), (2, 7), (116, 1)})
WAKE_S = 2.0
# Until the base is first seen moving, keep tolerating the wake codes for up to WAKE_MAX_S: on the
# robot (958b99a) the brake code (2, 2) was still set 2 s after the first command and the move
# failed without moving; the base usually starts 2.1-2.7 s after the first command.
WAKE_MAX_S = 4.0
# Right after a previous move stops, the base holds the brake (2, 2) at level 1 for more than 4 s
# (seen on the robot with 73725fb). That is the same state the first command wakes it from, so a
# start is allowed whenever the wake check passes; the card carries the resting notices from the
# previous worker (HELIOS_RESTING_CODES). Only when other level-1 codes are present and no resting
# sample is known does the worker wait up to REST_WAIT_S for level 0; nothing is commanded meanwhile.
REST_WAIT_S = 4.0
RESTING_ENV = "HELIOS_RESTING_CODES"
# When the SDK rejects the zero speed or the release (it does so when this worker never held
# speed control, e.g. set_third_speed_ctrl was refused), the stop is confirmed only by the
# base itself: a fresh pose that stays within these bounds for AT_REST_S.
AT_REST_S = 1.0
AT_REST_M = 0.005
AT_REST_RAD = math.radians(0.5)


LOG_NAME = "loco_relative_move"  # base_drive_worker.py sets its own card name


def log(message):
    """One line per phase to the container log (stdout, line-atomic via common.logsafe)."""
    print(f"[{LOG_NAME} pid={os.getpid()}] {message}", flush=True)


class Stopped(Exception):
    pass


def rotate(x, y, angle):
    c, s = math.cos(angle), math.sin(angle)
    return c * x - s * y, s * x + c * y


class Feedback:
    """Latest fresh pose per source, with yaw unwrapped so a 360° turn stays measurable.

    Each worker runs one move, so a pose jump latches its source as unusable for the rest of
    the move: the next sample must not silently become a new baseline (review of 25e86d1).
    Unhealthy samples drop the current pose but keep the last good one as the reference, so a
    sample after an unhealthy stretch is still checked against it."""

    def __init__(self, clock=time.monotonic):
        self.clock = clock
        self.jump_m, self.jump_rad = JUMP_M, JUMP_RAD  # base_drive widens these for fast moves
        self.lock = threading.Lock()
        self.poses = {}      # source -> current usable pose
        self.last = {}       # source -> last accepted pose, the jump reference
        self.jumped = set()  # sources latched after a jump

    def on_odom(self, sample):
        self.update("odometry", sample, True)

    def on_loc(self, sample):
        self.update("localization", sample,
                    sample.status == 0 and sample.confidence >= CONFIDENCE_MIN)

    def update(self, source, sample, healthy):
        x, y, theta, stamp = sample.x, sample.y, sample.theta, sample.timestamp_ns
        with self.lock:
            if source in self.jumped:
                return
            old = self.last.get(source)
            if old and stamp <= old[3]:
                return
            if not healthy or not all(map(math.isfinite, (x, y, theta))):
                self.poses.pop(source, None)
                return
            if old:
                step = math.remainder(theta - old[2], math.tau)
                if math.hypot(x - old[0], y - old[1]) > self.jump_m or abs(step) > self.jump_rad:
                    self.jumped.add(source)
                    self.poses.pop(source, None)
                    return
                theta = old[2] + step
            self.poses[source] = self.last[source] = (x, y, theta, stamp, self.clock())

    def pose(self, source):
        with self.lock:
            pose = self.poses.get(source)
        if pose and self.clock() - pose[4] <= FRESH_S:
            return pose[:3]
        return None

    def has_jumped(self, source):
        with self.lock:
            return source in self.jumped


class Controller:
    """Translate holding the heading, turn, settle, then correct the residual."""

    def __init__(self, feedback, send, blocked, stop, max_linear, max_angular,
                 clock=time.monotonic, sleep=time.sleep):
        self.feedback, self.send, self.blocked, self.stop = feedback, send, blocked, stop
        self.max_linear, self.max_angular = max_linear, max_angular
        self.clock, self.sleep, self.period = clock, sleep, 1.0 / RATE_HZ
        self.source = self.start = self.target = self.pose = None
        self.corrections = 0
        self.delay_s = None
        self.linear_coast = 0.0   # travel after the last translation zeroed, measured once settled
        self._zeroed = None
        self.last_command_at = None
        self.command_gap_s = self.send_s = self.max_command_gap_s = 0.0

    def run(self, x, y, yaw_deg, timeout_s):
        self.deadline = self.clock() + timeout_s
        self.driving_since = self.clock()
        self.moved = False
        self.source = "localization" if self.feedback.pose("localization") else "odometry"
        try:
            self.start = self._read()
            dx, dy = rotate(x, y, self.start[2])
            self.target = (self.start[0] + dx, self.start[1] + dy,
                           self.start[2] + math.radians(yaw_deg))
            # Reach the position first (translate, settle, correct the position), then turn
            # (rotate, settle, correct the heading). Only if the turn itself moved the base out of
            # the position tolerance is the position corrected again afterwards.
            heading, nominal = self.start[2], 0
            self.corrections = 0
            nominal += self._error()[0] > POS_TOL
            nominal += abs(self._error()[1]) > YAW_TOL
            for phase in range(nominal + CORRECTIONS):
                distance, yaw_error = self._error()
                if distance > POS_TOL:
                    self._translate(heading)
                elif abs(yaw_error) > YAW_TOL:
                    self._rotate()
                    heading = self.target[2]
                else:
                    return "completed", self.result("target_reached")
                self._settle()
                if self._zeroed is not None:
                    tx, ty, ux, uy, left_at_zero = self._zeroed
                    self.linear_coast = max(0.0, left_at_zero - ((tx - self.pose[0]) * ux
                                                                 + (ty - self.pose[1]) * uy))
                    self._zeroed = None
                self.corrections = max(0, phase + 1 - nominal)
            distance, yaw_error = self._error()
            if distance <= POS_TOL and abs(yaw_error) <= YAW_TOL:
                return "completed", self.result("target_reached")
            return "error", self.result("tolerance_not_reached")
        except Stopped as reason:
            return ("cancelled" if str(reason) == "cancelled" else "error"), self.result(str(reason))

    def result(self, reason):
        def record(pose):
            return pose and {"x_m": round(pose[0], 4), "y_m": round(pose[1], 4),
                             "yaw_deg": round(math.degrees(pose[2]), 2)}
        error = None
        if self.pose and self.target:
            forward, left = rotate(self.target[0] - self.pose[0], self.target[1] - self.pose[1],
                                   -self.start[2])
            error = {"forward_m": round(forward, 4), "left_m": round(left, 4),
                     "yaw_deg": round(math.degrees(self._error()[1]), 2)}
        return {"stop_reason": reason, "pose_source": self.source, "corrections": self.corrections,
                # Legacy name retained for callers; this includes wake-up and acceleration.
                "response_delay_s": None if self.delay_s is None else round(self.delay_s, 2),
                "startup_time_s": None if self.delay_s is None else round(self.delay_s, 2),
                "max_command_gap_s": round(self.max_command_gap_s, 4),
                "start_pose": record(self.start), "final_pose": record(self.pose), "error": error}

    def _read(self):
        if self.stop.is_set():
            raise Stopped("cancelled")
        elapsed = self.clock() - self.driving_since
        why = self.blocked(elapsed < WAKE_S or (not self.moved and elapsed < WAKE_MAX_S))
        if why:
            raise Stopped(why)
        if self.clock() > self.deadline:
            raise Stopped("timeout")
        pose = self.feedback.pose(self.source)
        if pose is None:
            raise Stopped("feedback_jump" if self.feedback.has_jumped(self.source)
                          else "feedback_unavailable")
        self.pose = pose
        return pose

    def _error(self):
        return (math.hypot(self.target[0] - self.pose[0], self.target[1] - self.pose[1]),
                self.target[2] - self.pose[2])

    def _command(self, vx, vy, wz):
        began = self.clock()
        if self.last_command_at is not None:
            self.command_gap_s = began - self.last_command_at
            self.max_command_gap_s = max(self.max_command_gap_s, self.command_gap_s)
        self.last_command_at = began
        if not self.send(vx, vy, wz):
            raise Stopped("speed_command_failed")
        self.send_s = self.clock() - began
        # The RPC itself takes time: sleeping a full period afterwards lowers the send rate.
        self.sleep(max(0.0, self.period - self.send_s))

    def _drive(self, remaining, command, tolerance, accel, decel, cap, floor, aim=None):
        """One continuous, fixed-direction approach using actual pose for arrival.

        The first-motion time is diagnostic and a conservative settling window only. Wheel
        wake-up is not repeated for every command, so it must not subtract fictional distance
        from the goal. The distance-only speed envelope and acceleration/deceleration limits
        avoid stop/restart cycles driven by delayed velocity feedback.
        """
        speed, best, progress_at, began = 0.0, math.inf, self.clock(), self.clock()
        first, commanded_at, measured = None, None, False
        samples, next_log = [], began
        kind = "translate" if tolerance == POS_TOL else "rotate"
        self.delay_s = None  # do not inherit translation startup time into a turn/correction
        startup_cap = START_LINEAR if tolerance == POS_TOL else START_ANGULAR
        creep = min(floor, cap)
        progress_step = min(tolerance / 4, cap * STALL_S / 4)
        while True:
            self._read()
            left, now = remaining(), self.clock()
            first = left if first is None else first
            if not measured and commanded_at is not None and first - left > tolerance / MOTION_FRACTION:
                self.delay_s = now - commanded_at
                measured = True
                self.moved = True
            samples.append((now, left))
            while len(samples) > 2 and now - samples[1][0] >= VELOCITY_WINDOW_S:
                samples.pop(0)
            elapsed = now - samples[0][0]
            velocity = max(0.0, (samples[0][1] - left) / elapsed) if elapsed > 0 else 0.0
            # A sustained creep must allow for coast, especially in small turns. Speed may
            # choose the zero point ONLY inside the actual tolerance; never stop far away on
            # a prediction. run() still checks the settled pose before reporting success.
            aim_at = tolerance if aim is None else aim
            stop_distance = max(aim_at / 2, min(aim_at, velocity * STOP_LEAD_S))
            if left <= stop_distance:
                if commanded_at is not None:
                    self._log_phase(first, left, began)
                return left
            if best - left > progress_step:
                best, progress_at = left, now
            elif now - progress_at > STALL_S:
                raise Stopped("no_progress")
            # Do not subtract measured-speed braking distance here: delayed/noisy velocity
            # caused the command to collapse to 5 mm/s, then re-accelerate as feedback slowed.
            # This envelope decreases with distance and stays at the original motion floor.
            desired = min(cap, max(creep, min(math.sqrt(2 * decel * left), left / RESPONSE_S)))
            if not measured:
                desired = min(desired, startup_cap)
            speed = max(speed - decel * self.period, min(desired, speed + accel * self.period))
            if commanded_at is None:
                commanded_at = now
            twist = command(speed)
            self._command(*twist)
            if now >= next_log:
                log(f"drive kind={kind} left={left:.4f} observed={velocity:.4f} "
                    f"vx={twist[0]:.4f} vy={twist[1]:.4f} wz={twist[2]:.4f} "
                    f"send_ms={self.send_s * 1000:.1f} gap_ms={self.command_gap_s * 1000:.1f}")
                next_log = now + PROGRESS_LOG_S

    def _log_phase(self, first, left, began):
        log(f"phase attempt={self.corrections} from={first:.4f} left={left:.4f} "
            f"took={self.clock() - began:.1f}s startup={self.delay_s} "
            f"source={self.source}")

    def _translate(self, heading):
        tx, ty = self.target[0], self.target[1]
        dx, dy = tx - self.pose[0], ty - self.pose[1]
        distance = math.hypot(dx, dy)
        ux, uy = dx / distance, dy / distance  # fixed for this phase

        def remaining():
            return (tx - self.pose[0]) * ux + (ty - self.pose[1]) * uy

        def command(speed):
            cross = (ty - self.pose[1]) * ux - (tx - self.pose[0]) * uy  # left of the line
            lateral = max(-speed, min(speed, CROSS_GAIN * cross))
            scale = speed / math.hypot(speed, lateral)
            vx, vy = rotate(scale * (ux * speed - uy * lateral),
                            scale * (uy * speed + ux * lateral), -self.pose[2])
            hold = HEADING_GAIN * (heading - self.pose[2])
            return vx, vy, max(-self.max_angular, min(self.max_angular, hold))
        # Zero about POS_AIM from the target, or earlier by the coast measured after the last
        # translation: a base that slides further than POS_AIM would otherwise overshoot every
        # correction by the same amount.
        aim = min(POS_TOL, max(POS_AIM, self.linear_coast))
        left = self._drive(remaining, command, POS_TOL, LINEAR_ACCEL, LINEAR_DECEL,
                           self.max_linear, MIN_LINEAR, aim=aim)
        self._zeroed = (tx, ty, ux, uy, left)

    def _rotate(self):
        sign = math.copysign(1, self._error()[1])
        self._drive(lambda: sign * self._error()[1], lambda speed: (0.0, 0.0, sign * speed),
                    YAW_TOL, ANGULAR_ACCEL, ANGULAR_DECEL, self.max_angular, MIN_ANGULAR)

    def _settle(self):
        since = self.clock()
        anchor, anchor_at = self._read(), since
        delay = min(self.delay_s or DEFAULT_DELAY_S, DELAY_MAX_S)
        while self.clock() - since < SETTLE_LIMIT_S + 2 * delay:
            self._command(0.0, 0.0, 0.0)
            pose = self._read()
            if (math.hypot(pose[0] - anchor[0], pose[1] - anchor[1]) > SETTLE_M
                    or abs(pose[2] - anchor[2]) > SETTLE_RAD):
                anchor, anchor_at = pose, self.clock()
            elif self.clock() - anchor_at >= max(SETTLE_WINDOW_S, delay):
                # Require a quiet window as well as time for the base to respond to zero speed.
                return
        raise Stopped("not_settled")


class Exceptions:
    """Chassis exception level; unknown or non-zero blocks motion, except a waking base.

    While waking, level 1 is tolerated only if every code is a wake code or was already
    present in the latest level-0 sample (notices such as an unlocalized base or a lost
    scheduler heartbeat, which the vendor reports at level 0 and which persist)."""

    def __init__(self, resting=None):
        # One immutable (level, codes, resting) snapshot, replaced in a single assignment, so
        # the controller never evaluates a new level with another sample's codes. resting is
        # None until a level-0 sample is seen or one is carried over from the previous worker.
        self.state = (None, frozenset(), None if resting is None else frozenset(resting))
        self.seen = threading.Event()

    def on_state(self, info):
        level = int(getattr(info.robot_exception, "value", info.robot_exception))
        codes = frozenset((e.exception_moudle, e.exception_code) for e in info.exceptions or [])
        resting = codes if level == 0 else self.state[2]
        self.state = (level, codes, resting)  # vendor spelling: exception_moudle
        self.seen.set()

    def resting(self):
        resting = self.state[2]
        return None if resting is None else sorted([m, c] for m, c in resting)

    def blocked(self, waking=False):
        level, codes, resting = self.state
        if level == 0 or (waking and level == 1 and codes <= WAKE_CODES | (resting or frozenset())):
            return None
        return f"chassis_exception level={level} codes={sorted(codes)}"


def wait_for_rest(exceptions, stop, clock=time.monotonic, sleep=time.sleep):
    """Before the first command, wait for a level-1 base the wake check does not yet accept.

    A braking base (only wake codes, plus any known resting notices) starts at once. Otherwise
    wait for level 0, whose sample records the resting notices the wake check then tolerates."""
    until = clock() + REST_WAIT_S
    while (exceptions.blocked(waking=True) and exceptions.state[0] == 1 and clock() < until
           and not stop.is_set()):
        sleep(0.05)


def carried_resting(environ=os.environ):
    """Resting notices the card carried over from the previous worker, or None."""
    try:
        codes = json.loads(environ.get(RESTING_ENV) or "null")
        return None if codes is None else frozenset((int(m), int(c)) for m, c in codes)
    except (ValueError, TypeError):
        return None


def at_rest(feedback, clock=time.monotonic, sleep=time.sleep):
    """True only if a fresh pose (odometry first) stays still for AT_REST_S."""
    def read():
        for source in ("odometry", "localization"):
            pose = feedback.pose(source)
            if pose:
                return source, pose
        return None, None
    until = clock() + 1.0
    source, first = read()
    while first is None and clock() < until:
        sleep(0.05)
        source, first = read()
    if first is None:
        return False
    until = clock() + AT_REST_S
    while clock() < until:
        sleep(0.05)
        pose = feedback.pose(source)
        if pose is None or math.hypot(pose[0] - first[0], pose[1] - first[1]) > AT_REST_M \
                or abs(pose[2] - first[2]) > AT_REST_RAD:
            return False
    return True


def acquire_control(acquire, stop, describe=lambda: "", clock=time.monotonic, sleep=time.sleep):
    """Ask for speed control until granted, stopped, or ACQUIRE_WINDOW_S has passed (at least
    ACQUIRE_ATTEMPTS asks). Returns the number of refused asks, or None when granted."""
    until, refused = clock() + ACQUIRE_WINDOW_S, 0
    while not stop.is_set():
        if acquire():
            if refused:
                log(f"speed control granted after {refused} refusal(s)")
            return None
        refused += 1
        log(f"speed control refused ({refused}){describe()}")
        if refused >= ACQUIRE_ATTEMPTS and clock() >= until:
            return refused
        sleep(ACQUIRE_RETRY_S)
    return None


def wait_for_feedback(feedback, exceptions, stop, prefer_localization,
                      clock=time.monotonic, sleep=time.sleep):
    """Give healthy localization the existing 3 s setup window before falling back to odometry."""
    until = clock() + 3.0
    while clock() < until and not stop.is_set():
        if exceptions.seen.is_set() and (feedback.pose("localization") or
                (not prefer_localization and feedback.pose("odometry"))):
            return
        sleep(0.05)


def main(host, port, x, y, yaw_deg, max_linear, max_angular_deg, timeout_s, result_fd, mode="move"):
    def motion(feedback, exceptions, send, stop, deadline):
        controller = Controller(feedback, send, exceptions.blocked, stop, float(max_linear),
                                math.radians(float(max_angular_deg)))
        log(f"start x={x} y={y} yaw={yaw_deg} budget={deadline - time.monotonic():.1f}s")
        return controller.run(float(x), float(y), float(yaw_deg),
                              max(0.0, deadline - time.monotonic() - RELEASE_RESERVE_S))
    return serve(host, port, timeout_s, result_fd, mode, motion)


def twist(nav, vx, vy, wz):
    command = nav.Twist()
    command.linear, command.angular = nav.Vector3(), nav.Vector3()
    command.linear.x, command.linear.y, command.linear.z = vx, vy, 0.0
    command.angular.x, command.angular.y, command.angular.z = 0.0, 0.0, wz
    return command


def serve(host, port, timeout_s, result_fd, mode, motion, *, release_ack=bool):
    """Connect, wait for feedback and a startable base, acquire speed control, run
    motion(feedback, exceptions, send, stop, deadline) -> (status, result), then zero the speed
    and release control. Writes the one result line; shared with base_drive_worker.py."""
    if mode not in ("move", "stop_only"):
        raise ValueError("invalid worker mode")
    # A separate interpreter does not inherit the driver's stdout wrapper: install it before the
    # vendor SDK loads. Never block motion safety on the log wrapper.
    try:
        from common import logsafe
        logsafe.install()
    except Exception as exc:
        sys.stderr.write(f"logsafe unavailable: {exc}\n")
    # The card waits timeout_s + 10 s for this process. The time budget starts here, not when the
    # controller starts, so connecting and acquiring speed control (up to ~17 s with the SDK's
    # 3 s call timeouts) cannot push the controller past it and get the worker killed unreported.
    deadline = time.monotonic() + float(timeout_s)
    out = os.fdopen(int(result_fd), "w")
    stop = threading.Event()
    exceptions = None  # set once the exception subscription exists; finish() reports its resting codes
    signal.signal(signal.SIGTERM, lambda *_: stop.set())

    def finish(status, result):
        # An ordinary move that exits before acquisition never commanded speed. Recovery must
        # explicitly confirm release: it inherited an unconfirmed stop from an earlier worker.
        result = {"stop_confirmed": mode == "move", **result} if "stop_confirmed" not in result else result
        log(f"finish {status} {json.dumps(result)}")
        reply = {"status": status, "result": result}
        if exceptions is not None and exceptions.resting() is not None:
            reply["resting_codes"] = exceptions.resting()
        out.write(json.dumps(reply) + "\n")
        out.flush()
        return 0

    import exception
    import localization
    import nav
    import odometry
    import py_client_common as rpc

    config = rpc.ClientConfig()
    config.ip, config.port = host, int(port)
    config.connect_timeout_ms = config.call_timeout_ms = 3000
    if not rpc.init_client(config):
        return finish("error", {"stop_reason": f"cannot connect to chassis {host}:{port}"})
    if not nav.has_nav_dev():
        return finish("error", {"stop_reason": "chassis has no navigation device"})

    def release():
        """Zero the speed and release speed control; True only if the SDK accepted both.

        nav.send_third_expected_speed / nav.close_third_speed_ctrl return bool (nav.h). The
        zeros stop after RELEASE_ZERO_S so an unhealthy SDK (3 s per call) still leaves time to
        report before the card's timeout + 10 s kill."""
        zeroed, began = False, time.monotonic()
        for _ in range(5):
            try:
                zeroed = release_ack(nav.send_third_expected_speed(twist(nav, 0.0, 0.0, 0.0))) or zeroed
            except Exception as exc:
                log(f"zero speed failed: {exc}")
            if time.monotonic() - began > RELEASE_ZERO_S:
                break
            time.sleep(1.0 / RATE_HZ)
        try:
            released = release_ack(nav.close_third_speed_ctrl())
        except Exception as exc:
            log(f"close_third_speed_ctrl failed: {exc}")
            released = False
        return zeroed and released

    def unconfirmed(status, result):
        # The move itself may have finished, but the base is not known to be stopped and
        # released: never report that as completed or cancelled.
        return "error", {**result, "stop_reason": "stop_unconfirmed",
                         "motion_stop_reason": result.get("stop_reason"),
                         "motion_status": status, "stop_confirmed": False}

    def still(feedback=None):
        """Fallback stop confirmation from the base's own pose (see AT_REST_S)."""
        if feedback is None:
            try:
                if not odometry.has_odom_dev():
                    return False
                feedback = Feedback()
                odometry.odom_state(feedback.on_odom)
            except Exception as exc:
                log(f"odometry for the rest check failed: {exc}")
                return False
        resting = at_rest(feedback)
        log(f"release rejected; base {'at rest' if resting else 'not confirmed at rest'}")
        return resting

    if mode == "stop_only":
        # A recovery inherits an unconfirmed stop. If this worker never held control the SDK
        # rejects the zero/release, so a still base is the confirmation (2026-12-09: an
        # unacquired move otherwise latched the card until the driver restarted).
        released = release()
        confirmed = released or still()
        return finish("cancelled" if confirmed else "error",
                      {"stop_reason": "stopped" if confirmed else "stop_unconfirmed",
                       "stop_basis": "released" if released else "at_rest" if confirmed else None,
                       "stop_confirmed": confirmed})

    if not exception.has_exception_dev():
        return finish("error", {"stop_reason": "chassis has no exception device"})
    feedback, exceptions = Feedback(), Exceptions(carried_resting())
    exception.exception_state(exceptions.on_state)
    if odometry.has_odom_dev():
        odometry.odom_state(feedback.on_odom)
    prefer_localization = localization.has_location_dev()
    if prefer_localization:
        localization.loc_state(feedback.on_loc)
    wait_for_feedback(feedback, exceptions, stop, prefer_localization)
    wait_for_rest(exceptions, stop)
    if stop.is_set():
        return finish("cancelled", {"stop_reason": "cancelled"})
    # The first command wakes a braking or resting base: apply the same wake check the controller
    # applies during its wake window.
    if exceptions.blocked(waking=True) or not (feedback.pose("localization") or feedback.pose("odometry")):
        reason = exceptions.blocked(waking=True) or "feedback_unavailable"
        return finish("error", {"stop_reason": reason})

    def acquire():
        try:
            return bool(nav.set_third_speed_ctrl())
        except Exception as exc:  # e.g. an RPC timeout while idle motors wake
            log(f"set_third_speed_ctrl failed: {exc}")
            return False

    refused = acquire_control(acquire, stop,
                              lambda: f"; chassis exception {exceptions.state[0]} {sorted(exceptions.state[1])}")
    if refused:
        # A timed-out or raising acquire may still have bound control: zero it and release. A
        # refused acquire leaves nothing to release, so the SDK rejects that too: then only a
        # still base confirms the stop.
        released = release()
        confirmed = released or still(feedback)
        return finish("error", {"stop_reason": "speed control not acquired",
                                "acquire_refusals": refused,
                                "stop_basis": "released" if released else "at_rest" if confirmed else None,
                                "stop_confirmed": confirmed})
    if stop.is_set():  # cancelled while acquiring: never start the controller
        if not (release() or still(feedback)):
            return finish(*unconfirmed("cancelled", {"stop_reason": "cancelled"}))
        return finish("cancelled", {"stop_reason": "cancelled", "stop_confirmed": True})
    status, result = "error", {"stop_reason": "worker_exception"}
    try:
        status, result = motion(feedback, exceptions, lambda *v: nav.send_third_expected_speed(twist(nav, *v)),
                                stop, deadline)
    finally:
        confirmed = release()
    if not confirmed:
        return finish(*unconfirmed(status, result))
    return finish(status, {**result, "stop_confirmed": True})


if __name__ == "__main__":
    # Exit right after the result is written. On the robot (6b2891e) a worker logged
    # "finish completed" yet stayed alive until the card killed it ~50 s later, turning a
    # finished move into worker_timeout and keeping the base busy: interpreter shutdown can
    # block in the vendor SDK (its threads or native teardown). By now speed is zeroed,
    # control released and the result flushed, so skip the shutdown.
    try:
        code = main(*sys.argv[1:])
    except BaseException:
        import traceback
        traceback.print_exc()
        code = 1
    sys.stdout.flush()
    sys.stderr.flush()
    os._exit(code if isinstance(code, int) else 1)
