"""Vendor-boundary mirror of the Q1 velocity descriptor constants.

ControlSink validates the frame in the Core domain first; these checks run
again across the Driver-to-vendor IPC boundary so delayed, corrupted, stale,
or otherwise invalid data cannot reach the hardware.
"""

import math
import time

MIN_GAIT_SPEED = 0.20
MAX_LINEAR_SPEED = 0.30
MAX_YAW_SPEED = 0.30
MAX_AGE_MS = 300
MAX_OBSERVATION_AGE_MS = MAX_AGE_MS
FUTURE_TOLERANCE_MS = 50


def validate_frame(frame, *, now_ms=None):
    """Recheck a Core-validated frame before it can touch the base."""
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
