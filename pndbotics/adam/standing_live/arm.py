"""Pure Adam joint limits and interpolation shared with the Standing companion."""
import math

from .motion import TRACKING_ERROR
from .transition import MAX_AGE, NOMINAL

# Human-facing Adam Pro upper-body controls. Limits come from the vendor's
# product overview, converted from radians to degrees. The card deliberately
# uses stable semantic ids rather than leaking ROS topic/joint names.
ARM_JOINT_CONTROLS = {
    "left_shoulder_pitch": ("左肩前后摆", "shoulderPitch_Left", -207.0, 117.0),
    "right_shoulder_pitch": ("右肩前后摆", "shoulderPitch_Right", -207.0, 117.0),
    "left_shoulder_roll": ("左肩向内/外摆", "shoulderRoll_Left", -36.0, 160.0),
    "right_shoulder_roll": ("右肩向内/外摆", "shoulderRoll_Right", -160.0, 36.0),
    "left_shoulder_yaw": ("左上臂旋转", "shoulderYaw_Left", -148.0, 148.0),
    "right_shoulder_yaw": ("右上臂旋转", "shoulderYaw_Right", -148.0, 148.0),
    "left_elbow": ("左肘弯曲", "elbow_Left", -143.0, 12.0),
    "right_elbow": ("右肘弯曲", "elbow_Right", -143.0, 12.0),
    "left_wrist_yaw": ("左手腕旋转", "wristYaw_Left", -153.0, 153.0),
    "right_wrist_yaw": ("右手腕旋转", "wristYaw_Right", -153.0, 153.0),
    "left_wrist_pitch": ("左手腕俯仰", "wristPitch_Left", -55.0, 55.0),
    "right_wrist_pitch": ("右手腕俯仰", "wristPitch_Right", -55.0, 55.0),
    "left_wrist_roll": ("左手腕侧摆", "wristRoll_Left", -55.0, 55.0),
    "right_wrist_roll": ("右手腕侧摆", "wristRoll_Right", -55.0, 55.0),
}


def ease(progress: float) -> float:
    """Quintic (minimum-jerk) easing: zero velocity/acceleration at both ends.

    Unlike a fixed-step rate limiter, this never introduces a velocity
    corner, so arm motion starts and ends smoothly instead of creeping at
    max speed and then stopping dead.
    """
    u = max(0.0, min(1.0, progress))
    return u * u * u * (10.0 + u * (-15.0 + 6.0 * u))


# Match the arm card's peak speed. The derivative of ease peaks at 1.875.
MAX_SPEED = 0.5
PEAK = 1.875
DEFAULT_SPAN = 2.0
NAMES = {name: key for key, (_, name, _, _) in ARM_JOINT_CONTROLS.items()}


def arm_angles(q, joints):
    return {NAMES[name]: math.degrees(v)
            for name, v in zip(joints, q, strict=True) if name in NAMES}


class ArmMotion:
    """One segment, sampled on the NUC. No per-waypoint convergence waits."""

    def __init__(self, measured):
        self.home = measured.copy()
        self.reference = measured.copy()
        self.goal = measured.copy()
        self.start = measured.copy()
        self.request = 0
        self.span = self.elapsed = 0.
        self.deviation_since = {}
        self._validate(measured)

    @staticmethod
    def _validate(targets):
        for key, value in targets.items():
            _, _, low, high = ARM_JOINT_CONTROLS[key]
            if (type(value) not in (int, float) or not math.isfinite(value)
                    or not low <= value <= high):
                raise ValueError(f"{key}={value} outside [{low}, {high}] deg")

    def accept(self, request):
        number = request["id"]
        if type(number) is not int or number < self.request:
            raise ValueError("arm command sequence regressed")
        if number == self.request:
            return
        action = request["action"]
        if action == "hold":
            self.goal = self.reference.copy()
        elif action == "reset":
            self.goal = self.home.copy()
        elif action == "move" and request["targets"]:
            self._validate(request["targets"])
            self.goal = dict(self.goal, **request["targets"])
        else:
            raise ValueError("empty or unknown arm action")
        duration = request.get("duration_s", DEFAULT_SPAN)
        if type(duration) not in (int, float) or not 0.1 <= duration <= 60:
            raise ValueError("arm duration outside 0.1..60s")
        self.request = number
        self.start = self.reference.copy()
        distance = max(abs(v-self.start[k]) for k, v in self.goal.items())
        self.span = max(duration, PEAK*math.radians(distance)/MAX_SPEED) if distance else 0.
        self.elapsed = 0.

    def step(self, measured, now, dt):
        # Compare encoders with the last published reference, never the distant
        # goal. A single delayed sample must not end an otherwise healthy move.
        for key, value in measured.items():
            error = abs(value-self.reference[key])
            if error <= math.degrees(TRACKING_ERROR):
                self.deviation_since.pop(key, None)
            else:
                elapsed = now-self.deviation_since.setdefault(key, now)
                if elapsed >= MAX_AGE:
                    raise ValueError(f"{key} tracking error {error:.2f}° > "
                                     f"{math.degrees(TRACKING_ERROR):g}° for {elapsed:.3f}s "
                                     f"(limit {MAX_AGE}s)")
        # Never catch up a scheduler stall in one packet.
        self.elapsed = min(self.span, self.elapsed + min(dt, NOMINAL))
        u = ease(self.elapsed/self.span) if self.span else 1.
        self.reference = {k: self.start[k] + u*(v-self.start[k]) for k, v in self.goal.items()}
        return {"dof_pos/"+ARM_JOINT_CONTROLS[k][1]: math.radians(v)
                for k, v in self.reference.items()}

    def report(self, measured, mpc):
        return dict(applied_id=self.request, actual_deg=measured, mpc_deg=mpc,
                    target_deg=self.goal.copy(), reference_deg=self.reference.copy(),
                    segment_complete=self.elapsed >= self.span, span_s=self.span,
                    goal_error_deg={k: round(v-measured[k], 3) for k, v in self.goal.items()},
                    displacement_deg={k: round(v-self.home[k], 3) for k, v in measured.items()})
