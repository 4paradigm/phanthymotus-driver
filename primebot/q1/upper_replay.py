"""Retiming measured arm paths on the Q1 MC interface, independent of PlayCustomMotion."""
import math
import time

from joints import JOINT_NAMES, STAMP_MAX_FUTURE
from playback_speed import ReplayTempo, validate_speed_scale

UPPER = JOINT_NAMES[12:]
UPPER_TOPIC = "/upper_body_joint_states"
STAND_TOLERANCE = .05  # rad, shared by clip endpoints and live play admission
# SDK custom-upper example stand pose, radians. Keep the waist at its live position.
STAND = (-.01982, -.000216, .01723, .22511, -.00353, 1.01867, .01716, -.22262, .00420, 1.01853)
VELOCITY = .5  # commissioning limit, rad/s
NS = 1_000_000_000
MAX_SOURCE_FUTURE_NS = int(STAMP_MAX_FUTURE * NS)

# Q1 SDK joint table, radians. The stand-relative window remains an additional gate.
LIMITS = {
    "waist_roll_joint": (-.2618, .2618), "waist_yaw_joint": (-1.5708, 1.5708),
    "left_shoulder_pitch_joint": (-3.1416, 1.5708), "right_shoulder_pitch_joint": (-3.1416, 1.5708),
    "left_shoulder_roll_joint": (-.0873, 2.7925), "right_shoulder_roll_joint": (-2.7925, .0873),
    "left_shoulder_yaw_joint": (-1.5708, 1.5708), "right_shoulder_yaw_joint": (-1.5708, 1.5708),
    "left_elbow_joint": (-.8727, 1.6581), "right_elbow_joint": (-.8727, 1.6581),
}


def check_limits(names, positions):
    for name, position in zip(names, positions, strict=True):
        low, high = LIMITS[name]
        if not low <= position <= high:
            raise ValueError("joint_limit:" + name)


def distance(a, b):
    return max(abs(x - y) for x, y in zip(a, b, strict=True))


class UpperReplay:
    def __init__(self, check, publish, clock=time.monotonic_ns):
        self.output_enabled = True
        self.check, self.publish, self.clock = check, publish, clock
        self.sample = self.tempo = self.capture = None
        self.frames = []
        self.state = "idle"
        self.failure = None
        # Owned here rather than by the ROS callback so a new capture/play can
        # start a fresh ordering epoch after a robot clock step backwards.
        self.last_source = None
        self.reset_stats()

    def reset_stats(self):
        self.gaps = [0] * 5
        self.max_gap_ms = self.max_tracking_rad = self.max_tick_ms = 0.
        self.rejected = self.consecutive_rejects = 0

    @property
    def playing(self):
        return self.tempo is not None

    def observe(self, stamp, pose, *, source_ns=None):
        if (len(pose) != 10 or not all(map(math.isfinite, pose)) or
                (self.sample and stamp <= self.sample[0])):
            if self.capture is not None:
                self.rejected += 1
                self.consecutive_rejects += 1
                # Only a read-only capture may skip one bad frame. Never
                # refresh the watchdog or append a synthetic sample.
                if self.consecutive_rejects == 1:
                    return
            self.sample = None
            if self.playing or self.capture is not None:
                self.abort("invalid_joint_feedback")
            return
        self.consecutive_rejects = 0
        if self.sample and (self.playing or self.capture is not None):
            gap_ms = (stamp - self.sample[0]) / 1_000_000
            self.max_gap_ms = max(self.max_gap_ms, gap_ms)
            self.gaps[sum(gap_ms > edge for edge in (10, 20, 40, 100))] += 1
            if gap_ms > 100:
                self.abort("stale_joint_feedback")
        self.sample = stamp, pose
        if self.capture is None:
            return
        # Keep receipt jitter out of path timing and peak-velocity estimates.
        stamp = stamp if source_ns is None else source_ns
        if self.capture:
            gap = stamp - self.capture[-1][0]
            if gap < 20_000_000:
                return
            if gap > 100_000_000 or stamp - self.capture[0][0] > 30 * NS:
                self.abort("capture_gap_or_timeout")
                return
        self.capture.append((stamp, pose[2:]))

    def abort(self, reason):
        self.tempo = self.capture = None
        self.state, self.failure = "error", reason

    def finish(self):
        frames = self.capture
        if not frames or frames[-1][0] - frames[0][0] < NS:
            raise ValueError("capture_too_short")
        for _, q in frames:
            check_limits(UPPER[2:], q)
        if any(distance(q, STAND[2:]) > .30 for _, q in frames):
            raise ValueError("outside_replay_envelope")
        if any(distance(q, STAND[2:]) > STAND_TOLERANCE for _, q in (frames[0], frames[-1])):
            raise ValueError("start_and_finish_near_stand")
        peak = max(distance(a, b) * NS / (tb - ta)
                   for (ta, a), (tb, b) in zip(frames, frames[1:]))
        if peak > VELOCITY:
            raise ValueError("trajectory_too_fast")
        self.maximum = min(2., VELOCITY / peak) if peak else 2.
        self.frames = [(t - frames[0][0], q) for t, q in frames]
        self.capture, self.state = None, "ready"

    def feedback(self, now):
        if not self.sample or not 0 <= now - self.sample[0] <= 100_000_000:
            raise ValueError("stale_joint_feedback")
        return self.sample[1]

    def info(self):
        result = {"state": self.state, "frames": len(self.frames), "execution_confirmed": False}
        result["output_enabled"] = self.output_enabled
        if not self.output_enabled:
            result["message"] = "硬件输出未启用，仅可采集和校验轨迹。ready 表示轨迹已通过校验，无法回放。"
        result["diagnostics"] = {
            "feedback_gap_bins_ms": list(self.gaps), "max_feedback_gap_ms": self.max_gap_ms,
            "max_tick_ms": self.max_tick_ms, "max_tracking_rad": self.max_tracking_rad,
            "rejected_capture_samples": self.rejected,
        }
        if self.capture is not None:
            result["captured_frames"] = len(self.capture)
            if self.capture:
                result["captured_s"] = (self.capture[-1][0] - self.capture[0][0]) / NS
        if self.failure:
            result["error"] = self.failure
        if self.frames:
            result.update(duration_s=self.frames[-1][0] / NS, max_speed_scale=self.maximum)
        if self.playing:
            now = self.clock()
            result.update(self.tempo.status(now), requested_speed_scale=self.requested,
                          phase="approach" if now < self.start_ns else "trajectory",
                          position_s=min(self.tempo.position(now), self.frames[-1][0]) / NS)
        return result

    def handle(self, action, args):
        try:
            now = self.clock()
            if action == "stop":
                if self.playing or self.capture is not None:
                    self.tempo = self.capture = None
                    self.state = "stopped"
            elif action == "set_speed":
                if not self.playing:
                    raise ValueError("no_adjustable_replay")
                if now < self.start_ns:
                    raise ValueError("approach_in_progress")
                self.requested = validate_speed_scale(args.get("speed_scale"))
                self.tempo.set_speed(self.requested, self.clock)
            elif action == "info":
                return self.info()
            elif action == "speed_info":
                return self.speed_info()
            elif action == "finish" and self.capture is not None:
                self.feedback(now)
                self.finish()
            elif self.playing or self.capture is not None:
                raise ValueError("replay_busy")
            elif action == "capture":
                self.feedback(now)
                self.capture, self.failure, self.state = [], None, "capturing"
                self.reset_stats()
                self.last_source = None
            elif action == "play":
                if args.get("confirm") is not True or not self.frames:
                    raise ValueError("confirmed_recording_required")
                scale = validate_speed_scale(args.get("speed_scale", 1.))
                self.check()
                pose = self.feedback(now)
                if distance(pose, STAND) > STAND_TOLERANCE or distance(pose[2:], self.frames[0][1]) > .015:
                    raise ValueError("start_pose_mismatch")
                check_limits(UPPER, pose)
                self.reset_stats()
                self.action_id = args.get("_action_id")
                self.waist, self.last, self.index = pose[:2], now, 1
                self.requested, self.failure, self.state = scale, None, "playing"
                # Align before the recording clock starts. This phase is never retimed.
                self.initial = pose[2:]
                self.approach_ns = math.ceil(distance(self.initial, self.frames[0][1]) * NS / .15)
                self.start_ns = now + self.approach_ns
                self.tempo = ReplayTempo(self.start_ns, self.maximum, initial_scale=scale)
                self.last_source = None
            else:
                raise ValueError("invalid_replay_action")
            return self.speed_info() if action == "set_speed" else self.info()
        except ValueError as exc:
            return {"error": str(exc), "accepted": False}

    def speed_info(self):
        result = self.info()
        if self.playing:
            result["action_id"] = self.action_id
        return result

    def tick(self):
        try:
            now = self.clock()
            if self.capture is not None:
                self.feedback(now)
            if not self.playing:
                return
            self.check()
            pose = self.feedback(now)
            self.max_tick_ms = max(self.max_tick_ms, (now - self.last) / 1_000_000)
            if not 0 < now - self.last <= 40_000_000:
                raise ValueError("command_timing_fault")
            self.last = now
            pos = min(self.tempo.position(now), self.frames[-1][0])
            if now < self.start_ns:
                a, b = self.initial, self.frames[0][1]
                fraction = 1 - (self.start_ns - now) / self.approach_ns
            else:
                while self.frames[self.index][0] < pos:
                    self.index += 1
                ta, a = self.frames[self.index - 1]
                tb, b = self.frames[self.index]
                fraction = (pos - ta) / (tb - ta)
            target = self.waist + tuple(x + (y - x) * fraction for x, y in zip(a, b))
            check_limits(UPPER, target)
            tracking = distance(target, pose)
            self.max_tracking_rad = max(self.max_tracking_rad, tracking)
            if tracking > .10:
                raise ValueError("tracking_error")
            check_limits(UPPER, pose)
            self.publish(target)
            if pos >= self.frames[-1][0]:
                self.tempo, self.state = None, "commands_sent"
        except Exception as exc:
            self.abort(str(exc))


def attach_replay(node, motion, enabled):
    from sensor_msgs.msg import JointState
    from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data

    publisher = None
    if enabled:
        from aimdk_msgs.msg import JointCommand, McCustomJointCommand
        # Q1 SDK interface table for this topic: Best Effort / Volatile /
        # Depth=10, 100 Hz; its MC consumes this sensor-data QoS.
        publisher = node.create_publisher(McCustomJointCommand, "/aima/mc/custom/joint/command",
                                          QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT))
        command = McCustomJointCommand()
        command.joints = [JointCommand(name=name, stiffness=20., damping=3.) for name in UPPER]

    def check():
        if publisher is None:
            raise ValueError("upper_replay_disabled")
        if motion.standing_mode().action_desc != "BIPED_CUSTOM_UPPER":
            raise ValueError("custom_upper_required")
        if node.count_publishers("/aima/mc/custom/joint/command") != 1:
            raise ValueError("exclusive_publisher_required")
        if publisher.get_subscription_count() == 0:
            raise ValueError("no_mc_subscriber")

    def publish(target):
        stamp = node.get_clock().now().to_msg()
        previous = command.header.stamp
        if (stamp.sec, stamp.nanosec) <= (previous.sec, previous.nanosec):
            raise ValueError("command_clock_fault")
        command.header.stamp = stamp
        command.header.sequence += 1
        for joint, value in zip(command.joints, target, strict=True):
            joint.position = value
        publisher.publish(command)

    replay = UpperReplay(check, publish)
    replay.output_enabled = publisher is not None

    def receive(msg):
        stamp = msg.header.stamp
        source = stamp.sec * NS + stamp.nanosec
        if len(msg.name) != len(msg.position):
            replay.observe(time.monotonic_ns(), ())
            return
        values = dict(zip(msg.name, msg.position, strict=True))
        if len(values) != len(msg.name):
            replay.observe(time.monotonic_ns(), ())
            return
        # A corrupt/stepped-forward header must not move the high-water mark
        # or replace a good sample. Ignore only samples beyond the same bound
        # the joints display uses; ordinary source-clock lead is tolerated.
        if source > node.get_clock().now().nanoseconds + MAX_SOURCE_FUTURE_NS:
            return
        valid = replay.last_source is None or source > replay.last_source
        pose = tuple(values.get(name, math.nan) for name in UPPER) if valid else ()
        if valid and all(map(math.isfinite, pose)):
            replay.last_source = source
        # The ROS header comes from the robot clock. Only use it to order
        # samples and time the path; freshness is measured on local receipt.
        replay.observe(time.monotonic_ns(), pose, source_ns=source)

    node.create_subscription(JointState, UPPER_TOPIC, receive, qos_profile_sensor_data)
    node.create_timer(.01, replay.tick)
    return replay
