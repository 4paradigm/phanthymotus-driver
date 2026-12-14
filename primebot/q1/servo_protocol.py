"""Pure shaping rules shared with the Q1 vendor-domain motion controller."""

import math

MIN_GAIT_SPEED = 0.20
MAX_LINEAR_SPEED = 0.30
MAX_YAW_SPEED = 0.30
MAX_LINEAR_STEP = 0.20
MAX_YAW_STEP = 0.20


def shape_velocity(previous, target):
    """Apply the per-frame slew limit without stepping through invalid gait speeds."""
    vx, vy, wz = (float(value) for value in target)
    if not any((vx, vy, wz)):
        return (0.0, 0.0, 0.0)
    norm = math.hypot(vx, vy)
    if norm > MAX_LINEAR_SPEED:
        vx, vy = vx * MAX_LINEAR_SPEED / norm, vy * MAX_LINEAR_SPEED / norm
    desired = (vx, vy, wz)
    shaped = []
    for index, (old, new) in enumerate(zip(previous, desired)):
        step = MAX_YAW_STEP if index == 2 else MAX_LINEAR_STEP
        # Values below the vendor gait floor cannot be applied. Treat them as
        # a request to stop, then approach zero in valid bounded steps.
        if new and abs(new) < MIN_GAIT_SPEED:
            new = 0.0
        value = old + max(-step, min(step, new - old))
        if value and abs(value) < MIN_GAIT_SPEED:
            if old and new and old * new < 0 and abs(old) > step:
                value = math.copysign(MIN_GAIT_SPEED, old)
            elif old and new == 0 and abs(old) > step:
                value = math.copysign(max(MIN_GAIT_SPEED, abs(old) - step), old)
            else:
                value = 0.0
        shaped.append(value)
    vx, vy, wz = shaped
    norm = math.hypot(vx, vy)
    if norm > MAX_LINEAR_SPEED:
        vx, vy = vx * MAX_LINEAR_SPEED / norm, vy * MAX_LINEAR_SPEED / norm
    return (vx, vy, wz)
