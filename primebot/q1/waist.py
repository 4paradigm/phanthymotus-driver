"""Q1 waist turn: a bounded excursion through the SDK's custom upper-body mode.

The Q1 SDK drives the two waist joints only through BIPED_CUSTOM_UPPER
(``/aima/mc/custom/joint/command``), which also takes the eight arm joints.
A turn therefore holds the arms where they were, eases the waist to the
target, holds it, eases it back and returns the controller to BIPED_WALK_RUN.
This module has no ROS or runtime imports: the motion worker in the vendor link
process (motion.py) runs the episode, and the card lives in loco.py.
"""
import math

TOOL = "waist"
ACTION = "turn_waist"
CUSTOM_UPPER = ("BIPED_CUSTOM_UPPER", 1014)

# List all ten joints by name in every frame. The SDK treats missing joints as 0 rad.
UPPER_JOINTS = (
    "waist_roll_joint", "waist_yaw_joint",
    "left_shoulder_pitch_joint", "left_shoulder_roll_joint",
    "left_shoulder_yaw_joint", "left_elbow_joint",
    "right_shoulder_pitch_joint", "right_shoulder_roll_joint",
    "right_shoulder_yaw_joint", "right_elbow_joint",
)
# Software limits inside the SDK's ±90° yaw and ±15° roll. Roll overshoots under
# gravity (5° commanded measured 7.5° on the robot), so it stays at ±5° until a
# larger roll has been measured.
# waist_targets and card_angles both multiply by the direction sign in field 5.
# Set the sign for each new joint to avoid reversing its direction.
WAIST = {
    # Positive is the robot's left for both. Observed on the robot: +waist_yaw_joint
    # turns left but +waist_roll_joint leans right, so roll is sent negated.
    "yaw_deg": ("waist_yaw_joint", "转腰目标角度（°，相对正直站立，正值向左、负值向右）", -60, 60, 1),
    "roll_deg": ("waist_roll_joint", "侧倾目标角度（°，相对正直站立，正值向左、负值向右）", -5, 5, -1),
}
# Gains of the SDK's upper_body_control example.
STIFFNESS, DAMPING = 20.0, 3.0
RATE_HZ = 100
# Joints lag commands by 0.3–0.5 s, but the cosine return slows to zero at the end.
# The measured residual was only 0.27–0.5° on the robot, so hold another 0.3 s to settle.
SETTLE_S = 0.3
# Peak speed of the cosine profile. An estimate, not a measured limit: chosen as a
# conservative default, and the ±60° yaw sweep at this speed ran smoothly on the robot.
MAX_SPEED_RAD_S = 0.6
DEFAULT_DURATION_S, MAX_DURATION_S = 1.5, 10.0
DEFAULT_HOLD_S, MAX_HOLD_S = 1.0, 10.0
# Measured on the robot: /aima/hal/joint/state at 18 Hz (largest gap 102 ms) and
# /aima/mc/common/state at 50 Hz (largest gap 25 ms). While frames stream, an MC
# state older than MC_FRESH_S stops them: at most 10 frames, about 3.4° at the
# speed cap. Mode switches keep the walking path's 0.5 s, so one late sample
# cannot leave the robot in BIPED_CUSTOM_UPPER.
JOINT_FRESH_S = 0.3
MC_FRESH_S = 0.1

TURN = {"turn": (["yaw_deg", "roll_deg", "hold_s", "duration_s", "confirm"],
                 "转腰到目标角度，保持 hold_s 秒后自动回到起始角度并恢复走跑模式")}


def smooth_step(alpha):
    alpha = max(0.0, min(1.0, alpha))
    return 0.5 - 0.5 * math.cos(math.pi * alpha)


def transition_time(start, target, requested):
    """Never faster than MAX_SPEED_RAD_S at the cosine profile's peak."""
    largest = max((abs(target[name] - start[name]) for name in target), default=0.0)
    if not largest:
        return 0.0  # already there, e.g. a stop before the first frame: nothing to ease
    return max(requested, math.pi / 2 * largest / MAX_SPEED_RAD_S)


def blend(start, target, alpha):
    ratio = smooth_step(alpha)
    return {name: start[name] + (target.get(name, start[name]) - start[name]) * ratio
            for name in start}


def upper_pose(joints):
    """Positions of the ten custom-upper joints from a JointStateArray, or None."""
    positions = {joint.name: joint.position for joint in joints}
    pose = {}
    for name in UPPER_JOINTS:
        value = positions.get(name)
        if value is None or not math.isfinite(value):
            return None
        pose[name] = float(value)
    return pose


def turn_parameters(args):
    values = {}
    for key, (_, label, low, high, _sign) in WAIST.items():
        value = args.get(key, 0)
        if type(value) not in (int, float) or not low <= value <= high:
            raise ValueError(f"{label}应在 {low} 到 {high} 之间")
        values[key] = float(value)
    if not any(values.values()):
        raise ValueError("至少填写一个非零角度：yaw_deg 或 roll_deg")
    for key, low, high, default in (("hold_s", 0, MAX_HOLD_S, DEFAULT_HOLD_S),
                                    ("duration_s", 0.5, MAX_DURATION_S, DEFAULT_DURATION_S)):
        value = args.get(key, default)
        if type(value) not in (int, float) or not low <= value <= high:
            raise ValueError(f"{key} 应在 {low} 到 {high} 秒之间")
        values[key] = float(value)
    return values


def waist_targets(values):
    return {joint: sign * math.radians(values[key]) for key, (joint, *_rest, sign) in WAIST.items()}


def card_angles(joints):
    """Joint positions in radians as the card's degrees, positive to the robot's left."""
    return {f"measured_{key}": round(sign * math.degrees(joints[joint]), 2)
            for key, (joint, *_rest, sign) in WAIST.items()}
