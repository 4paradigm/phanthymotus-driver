"""Q1 IMU telemetry shared by posture checks and the read-only sensor."""

import math
import time
from queue import Full

FULL_IMU = "/aima/hal/imu/state"
TORSO_ORIENTATION = "/torso_imu_orientation"
FRESH_SECONDS = .5
PUBLISH_PERIOD_S = .1


def fresh_imu_samples(samples, now):
    for topic in (FULL_IMU, TORSO_ORIENTATION):
        sample = samples.get(topic)
        if sample and 0 <= now - sample[0] <= FRESH_SECONDS:
            yield topic, sample[0], sample[1]


def imu_quaternion(topic, msg):
    """Read a valid, normalized ROS orientation in XYZW order."""
    if topic == FULL_IMU and msg.orientation_covariance[0] == -1:
        return None
    orientation = msg.orientation if topic == FULL_IMU else msg.pose.pose.orientation
    quaternion = (orientation.x, orientation.y, orientation.z, orientation.w)
    norm = math.hypot(*quaternion)
    return [value / norm for value in quaternion] if math.isfinite(norm) and norm >= 1e-8 else None


def roll_pitch_yaw(quaternion):
    """Roll, pitch and yaw in radians from a unit XYZW quaternion."""
    x, y, z, w = quaternion
    return (
        math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)),
        math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x)))),
        math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)),
    )


def vector(value, covariance):
    components = [value.x, value.y, value.z]
    if covariance[0] != -1 and all(math.isfinite(component) for component in components):
        return components
    return None


def imu_reading(topic, msg):
    quaternion = imu_quaternion(topic, msg)
    gyro = accel = None
    if topic == FULL_IMU:
        gyro = vector(msg.angular_velocity, msg.angular_velocity_covariance)
        accel = vector(msg.linear_acceleration, msg.linear_acceleration_covariance)
    if quaternion is None and gyro is None and accel is None:
        return None
    stamp = msg.header.stamp
    stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
    return {
        "quaternion": [quaternion[3], *quaternion[:3]] if quaternion else None,
        "gyroscope": gyro,
        "accelerometer": accel,
        "rpy": list(roll_pitch_yaw(quaternion)) if quaternion else None,
        "source_topic": topic,
        "frame_id": msg.header.frame_id or None,
        "source_stamp_ns": str(stamp_ns) if stamp_ns else None,
    }


def forward_imu(samples, output):
    """Send the best fresh sample without blocking the vendor executor."""
    reading = None
    for topic, received, msg in fresh_imu_samples(samples, time.monotonic()):
        sample = imu_reading(topic, msg)
        if sample is None:
            continue
        if reading is None:
            reading, stamp = sample, received
        else:
            # Only attitude is missing. Keep the IMU vectors and their original header.
            reading["quaternion"] = sample["quaternion"]
            reading["rpy"] = sample["rpy"]
            reading["orientation_source"] = {
                key: sample[key] for key in ("source_topic", "frame_id", "source_stamp_ns")}
            stamp = min(stamp, received)
        if reading["quaternion"] is not None:
            break
    if reading is not None:
        try:
            output.put_nowait((stamp, reading))
        except Full:
            pass
