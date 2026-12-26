"""Pure planning and feedback checks for the offline Adam Pro jog harness."""

from dataclasses import dataclass

from arm_jog_feedback import DOF, complete_positions, complete_vector, finite_number


ARM_AXES = ("shoulderPitch", "shoulderRoll", "shoulderYaw", "elbow",
            "wristYaw", "wristPitch", "wristRoll")


def arm_indices(joint_order):
    """Check the deployed Pro layout before exposing any arm index."""
    legs = ("hipPitch", "hipRoll", "hipYaw", "kneePitch", "anklePitch", "ankleRoll")
    expected = (
        *(f"{axis}_{side}" for side in ("Left", "Right") for axis in legs),
        "waistRoll", "waistPitch", "waistYaw", "neckYaw", "neckPitch",
        *(f"{axis}_{side}" for side in ("Left", "Right") for axis in ARM_AXES),
    )
    if tuple(joint_order) != expected:
        raise ValueError("unsupported Adam Pro joint layout")
    return {name: index for index, name in enumerate(joint_order) if index >= 17}


@dataclass(frozen=True)
class Plan:
    index: int
    target: float

    def next_frame(self, previous, max_increment):
        sent = previous[self.index]
        delta = self.target - sent
        if abs(delta) <= max_increment:
            return replace_joint(previous, self.index, self.target)
        return replace_joint(previous, self.index, sent + max(-max_increment, min(max_increment, delta)))


def replace_joint(positions, index, value):
    return positions[:index] + (value,) + positions[index + 1:]


def plan_jog(index, delta_rad, measured, lower, upper, max_step):
    if not finite_number(delta_rad) or not 0 < abs(delta_rad) <= max_step:
        raise ValueError("invalid_step")
    current = measured[index]
    target = current + delta_rad
    if not lower <= current <= upper or not lower <= target <= upper:
        raise ValueError("joint_limit")
    if target == current:
        raise ValueError("invalid_step")
    return Plan(index, target)


def valid_feedback(sample):
    def unsigned(value, limit):
        return type(value) is int and 0 <= value < limit

    return (
        all(isinstance(values, tuple) for values in (
            sample.q, sample.dq, sample.ddq, sample.tau_est, sample.motor_modes, sample.motor_states,
        ))
        and complete_positions(sample.q)
        and all(map(complete_vector, (sample.dq, sample.ddq, sample.tau_est)))
        and len(sample.motor_modes) == len(sample.motor_states) == DOF
        and all(unsigned(value, 256) for value in sample.motor_modes)
        and all(unsigned(value, 1 << 32) for value in sample.motor_states)
        and unsigned(sample.mode_pr, 256)
        and unsigned(sample.sequence, 1 << 32)
        and finite_number(sample.received_at)
    )


def non_target_motion(sample, command, target_index, position_limit, speed_limit):
    """Compare every non-target joint with the active full-body hold setpoint."""
    return tuple(i for i, (q, dq, hold) in enumerate(zip(sample.q, sample.dq, command))
                 if i != target_index and (abs(q - hold) > position_limit or abs(dq) > speed_limit))


@dataclass
class Arrival:
    """Count independent post-command samples and their span in receiver time."""

    last_sequence: int
    count: int = 0
    stable_since: float | None = None

    def observe(self, sample, plan, policy):
        if sample.sequence == self.last_sequence:
            return False
        self.last_sequence = sample.sequence
        if (abs(sample.q[plan.index] - plan.target) > policy.arrival_position_rad
                or abs(sample.dq[plan.index]) > policy.arrival_speed_rad_s):
            self.count, self.stable_since = 0, None
            return False
        if self.stable_since is None:
            self.stable_since = sample.received_at
        self.count += 1
        return (self.count >= policy.arrival_samples
                and sample.received_at - self.stable_since >= policy.arrival_time_s)
