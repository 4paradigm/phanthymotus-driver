"""Signed displacement and steering thresholds for chassis startup."""

import math

# Before the base actually drives it may first wake and enable idle motors (it rests after
# a while: exception 2/7) and turn its steerable wheels to the new direction. Allow this grace
# before applying the normal progress watchdog.
START_GRACE_S = 5.0
# Motion is judged by distance actually covered, not by speed: while the wheels turn,
# odometry shows short speed spikes (measured 0.016-0.037 m/s for a 0.05 m/s command)
# with only 2-5 mm of real displacement.
START_DISTANCE_M = 0.01
START_YAW_DEG = 1.5


def motion_start_reason(forward, left, yaw_deg, vx, vy, wz):
    """Recognize displacement along the requested direction, ignoring steering spikes."""
    linear = math.hypot(vx, vy)
    if linear and (forward * vx + left * vy) / linear >= START_DISTANCE_M:
        return "distance"
    if wz and math.copysign(1, wz) * yaw_deg >= START_YAW_DEG:
        return "rotation"
    return None
