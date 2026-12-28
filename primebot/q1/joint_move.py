"""Q1 whole-body joint targets: SDK limits, validation and the cosine profile.

The low-level HAL interface (/aima/hal/joint/command) drives all 22 joints but
requires the operator to switch the robot into 低层运控开发 first, which turns the
high-level motion controller off. Everything here stays free of ROS so both the
card and the motion worker can share it, and so the limits can be unit tested.

Limits and rules come from the Q1 SDK v1.1.8.0 manual (接口说明.md, 关节控制):
a frame must carry every joint, one frame may move a joint by at most 0.2 rad,
and the last frame before the driver lets go must be a soft shutdown
(stiffness 0, damping 5) so the robot settles into damping instead of dropping.
"""
import math

TOOL = "joint_command"
ACTION = "move_joints"
COMMAND_TOPIC = "/aima/hal/joint/command"

# The 22 movable joints in joints.JOINT_NAMES order, with the SDK limit table's
# (min_rad, max_rad) per joint.
LIMITS = {
    "left_hip_pitch_joint": (-3.0543, 1.5708),
    "left_hip_roll_joint": (-0.6981, 1.5708),
    "left_hip_yaw_joint": (-1.5708, 1.5708),
    "left_knee_joint": (0.0, 2.4435),
    "left_ankle_pitch_joint": (-0.7854, 0.4363),
    "left_ankle_roll_joint": (-0.3491, 0.3491),
    "right_hip_pitch_joint": (-3.0543, 1.5708),
    "right_hip_roll_joint": (-1.5708, 0.6981),
    "right_hip_yaw_joint": (-1.5708, 1.5708),
    "right_knee_joint": (0.0, 2.4435),
    "right_ankle_pitch_joint": (-0.7854, 0.4363),
    "right_ankle_roll_joint": (-0.3491, 0.3491),
    "waist_roll_joint": (-0.2618, 0.2618),
    "waist_yaw_joint": (-1.5708, 1.5708),
    "left_shoulder_pitch_joint": (-3.1416, 1.5708),
    "left_shoulder_roll_joint": (-0.0873, 2.7925),
    "left_shoulder_yaw_joint": (-1.5708, 1.5708),
    "left_elbow_joint": (-0.8727, 1.6581),
    "right_shoulder_pitch_joint": (-3.1416, 1.5708),
    "right_shoulder_roll_joint": (-2.7925, 0.0873),
    "right_shoulder_yaw_joint": (-1.5708, 1.5708),
    "right_elbow_joint": (-0.8727, 1.6581),
}
JOINT_NAMES = tuple(LIMITS)
# The HAL rejects any frame that moves a joint by more than this rad. The ramp's
# step floor honours it with STEP_MARGIN headroom.
MAX_STEP_RAD = 0.2
STEP_MARGIN = 0.75
RATE_HZ = 500
# The manual asks for 500–1000 Hz and warns that a stream below 100 Hz can trip the
# hardware watchdog. The worker aborts below this floor. Frame size does not
# depend on the rate (one ramp step per frame), so a slow loop only stretches the
# motion in wall-clock time.
MIN_RATE_HZ = 150.0
# The SDK's upper-body example gains; the HAL example uses the same ballpark.
STIFFNESS, DAMPING = 20.0, 3.0
# The manual's soft-shutdown frame: drop stiffness, keep damping so the robot
# settles into the damping protection state instead of collapsing.
SHUTDOWN_STIFFNESS, SHUTDOWN_DAMPING = 0.0, 5.0
SHUTDOWN_FRAMES = 10
DEFAULT_DURATION_S, MAX_DURATION_S = 2.0, 30.0
DEFAULT_HOLD_S, MAX_HOLD_S = 1.0, 10.0
# A joint sample older than this cannot establish the start pose.
STATE_FRESH_S = 0.3
# How long to wait for the first complete joint state before refusing: the robot
# publishes it at ~19 Hz, but the operator may have just unplugged the MC.
START_TIMEOUT_S = 3.0
# How long to wait for the HAL to subscribe before publishing the first frame.
SUBSCRIBER_WAIT_S = 2.0

MOVE = {"move_joints": (["targets", "unit", "hold_s", "duration_s", "confirm"],
                        "把 22 个关节中的任意几个转到目标角度；未点名的关节保持当前实测角度，"
                        "到位保持 hold_s 秒后发软关机帧进入阻尼保护态")}


def span_of(start, target):
    """Largest single-joint travel, in rad."""
    return max((abs(target[name] - start[name]) for name in target), default=0.0)


def max_frame_step(start, target, steps):
    """Largest per-joint change between two consecutive frames of the ramp."""
    previous = dict(start)
    largest = 0.0
    for pose in frames_since(start, target, steps):
        largest = max(largest, span_of(previous, pose))
        previous = pose
    return largest


def ramp_steps(start, target, duration_s):
    """Frame count for the ramp: long enough for the duration and the step cap."""
    travel = span_of(start, target)
    if travel == 0:
        return 0
    cap = MAX_STEP_RAD * STEP_MARGIN
    # A cosine step peaks near (π/2)·travel/steps at the midpoint, so this many
    # steps keeps every frame under the cap; the duration may add more.
    by_step = int(math.ceil(math.pi / 2 * travel / cap)) if travel else 0
    return max(1, by_step, int(round(duration_s * RATE_HZ)))


def smooth_step(alpha):
    alpha = max(0.0, min(1.0, alpha))
    return 0.5 - 0.5 * math.cos(math.pi * alpha)


def blend(start, target, alpha):
    ratio = smooth_step(alpha)
    return {name: start[name] + (target[name] - start[name]) * ratio for name in start}


def frames_since(start, target, steps):
    """Yield each intermediate pose of the ramp; the last equals *target*."""
    for step in range(1, steps + 1):
        yield blend(start, target, step / steps)


def checked_targets(targets):
    """Raise unless every key in *targets* is a known joint name."""
    unknown = sorted(set(targets) - set(LIMITS))
    if unknown:
        raise ValueError(f"未知关节：{', '.join(unknown)}")
    return dict(targets)


def angle_to_radians(name, value, unit):
    """One requested target in radians, inside the joint's software limit."""
    if type(value) not in (int, float) or not math.isfinite(value):
        raise ValueError(f"{name} 的目标角度必须是有限数字")
    rad = math.radians(value) if unit == "deg" else float(value)
    low, high = LIMITS[name]
    if not low <= rad <= high:
        scale = math.degrees if unit == "deg" else float
        raise ValueError(f"{name} 目标 {value:g} 超出软件限位 "
                         f"{scale(low):.2f} 到 {scale(high):.2f}（{unit}）")
    return rad


def move_parameters(args):
    """Validate *args* into {'targets': {name: rad}, 'hold_s', 'duration_s'}."""
    targets = args.get("targets")
    if not isinstance(targets, dict) or not targets:
        raise ValueError("targets 必须是非空对象：{关节名: 目标角度}")
    unit = args.get("unit", "deg")
    if unit not in ("deg", "rad"):
        raise ValueError("unit 只能是 deg 或 rad")
    unknown = sorted(set(targets) - set(LIMITS))
    if unknown:
        raise ValueError(f"未知关节：{', '.join(unknown)}")
    values = {name: angle_to_radians(name, value, unit) for name, value in targets.items()}
    for key, low, high, default in (("hold_s", 0, MAX_HOLD_S, DEFAULT_HOLD_S),
                                    ("duration_s", 0.5, MAX_DURATION_S, DEFAULT_DURATION_S)):
        value = args.get(key, default)
        if type(value) not in (int, float) or not low <= value <= high:
            raise ValueError(f"{key} 应在 {low} 到 {high} 之间")
    return {"targets": values, "hold_s": float(args.get("hold_s", DEFAULT_HOLD_S)),
            "duration_s": float(args.get("duration_s", DEFAULT_DURATION_S)),
            "unit": unit}


def to_report(values, unit):
    """A pose in radians back to the card's unit, rounded, for the reply."""
    scale = math.degrees if unit == "deg" else float
    return {name: round(scale(value), 2) for name, value in values.items()}


def plan(start, goal, duration_s):
    """Frame count and wall-clock length of the ramp from *start* to *goal*."""
    steps = ramp_steps(start, goal, duration_s)
    return {"steps": steps, "span_s": steps / RATE_HZ}


def frame_values(pose, stiffness, damping):
    """One HAL frame's joints, in canonical order, as plain dicts.

    Every name is present every frame: the HAL drops an unmatched name and would
    leave that motor on its previous command, so the caller never builds a
    partial frame.
    """
    missing = set(JOINT_NAMES) - set(pose)
    if missing:
        raise ValueError(f"帧缺少关节：{', '.join(sorted(missing))}")
    return [{"name": name, "position": pose[name], "velocity": 0.0, "effort": 0.0,
             "stiffness": stiffness, "damping": damping} for name in JOINT_NAMES]


class RateGuard:
    """Achieved frame rate of the HAL stream, watched once it has settled.

    The ramp advances one step per frame, so frame size does not depend on the
    rate; a slow loop only stretches wall-clock time. The manual still warns that
    an under-100 Hz stream can trip the hardware watchdog, so the worker aborts
    (and soft-shuts down) if the stream cannot keep up.
    """

    def __init__(self, minimum=MIN_RATE_HZ, steady_after_s=0.5):
        self.minimum, self.steady_after_s = minimum, steady_after_s
        self.started = None
        self.frames = 0

    def note(self, now):
        if self.started is None:
            self.started = now
        self.frames += 1

    def achieved(self, now):
        elapsed = now - self.started if self.started is not None else 0.0
        return self.frames / elapsed if elapsed > 0 else None

    def problem(self, now):
        if self.started is None or now - self.started < self.steady_after_s:
            return None
        rate = self.achieved(now)
        if rate is not None and rate < self.minimum:
            return f"关节指令流只有约 {rate:.0f} Hz，低于安全下限 {self.minimum:.0f} Hz，已停止并软关机"
        return None
