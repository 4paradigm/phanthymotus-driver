"""Pure shaping rules shared with the Q1 vendor-domain motion controller."""

import math
import time

MIN_GAIT_SPEED = 0.20
MAX_LINEAR_SPEED = 0.30
MAX_YAW_SPEED = 0.30
MAX_LINEAR_STEP = 0.20
MAX_YAW_STEP = 0.20
MAX_AGE_MS = 500
MAX_OBSERVATION_AGE_MS = 600
FUTURE_TOLERANCE_MS = 50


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


def validate_frame(frame, *, now_ms=None):
    """Check the local Driver-to-vendor frame before it can touch the base."""
    required = {"seq", "stamp_ms", "obs_stamp_ms", "ttl_ms", "values"}
    if not isinstance(frame, dict) or set(frame) != required:
        return "velocity frame fields do not match the Q1 vendor link contract"
    if type(frame["seq"]) is not int or frame["seq"] < 1:
        return "velocity frame sequence is invalid"
    try:
        valid_times = all(type(frame[field]) in (int, float) and math.isfinite(frame[field])
                          for field in ("stamp_ms", "obs_stamp_ms", "ttl_ms"))
    except OverflowError:
        valid_times = False
    if not valid_times or not 0 < frame["ttl_ms"] <= MAX_AGE_MS:
        return "velocity frame timestamps or TTL are invalid"
    values = frame["values"]
    if not isinstance(values, list) or len(values) != 3:
        return "velocity frame values are invalid"
    if any(type(value) not in (int, float) or not -limit <= value <= limit
           for value, limit in zip(values, (MAX_LINEAR_SPEED, MAX_LINEAR_SPEED, MAX_YAW_SPEED))):
        return "velocity exceeds the Q1 envelope"
    if math.hypot(*values[:2]) > MAX_LINEAR_SPEED + 1e-9:
        return "velocity exceeds the Q1 envelope"
    now_ms = time.time() * 1000 if now_ms is None else now_ms
    if not -FUTURE_TOLERANCE_MS <= now_ms - frame["stamp_ms"] < frame["ttl_ms"]:
        return "velocity frame is expired or from the future"
    if not -FUTURE_TOLERANCE_MS <= now_ms - frame["obs_stamp_ms"] <= MAX_OBSERVATION_AGE_MS:
        return "velocity observation is expired or from the future"
    return None
