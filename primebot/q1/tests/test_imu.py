"""Validate ROS IMU field conversion and non-blocking vendor telemetry sampling."""

import sys
from pathlib import Path
from queue import Queue
from types import SimpleNamespace
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parents[3]))

from imu import forward_imu, imu_reading
from preset_robot import FULL_IMU


def full_imu():
    return SimpleNamespace(
        header=SimpleNamespace(frame_id="imu_link", stamp=SimpleNamespace(sec=123, nanosec=45)),
        orientation=SimpleNamespace(w=1.0, x=0.0, y=0.0, z=1.0),
        orientation_covariance=[0.0] * 9,
        angular_velocity=SimpleNamespace(x=0.1, y=0.2, z=0.3),
        angular_velocity_covariance=[0.0] * 9,
        linear_acceleration=SimpleNamespace(x=0.0, y=0.0, z=9.81),
        linear_acceleration_covariance=[0.0] * 9,
    )


def test_unavailable_and_nonfinite_fields_are_null():
    msg = full_imu()
    msg.orientation_covariance[0] = -1.0
    msg.angular_velocity.y = float("nan")
    reading = imu_reading(FULL_IMU, msg)
    assert reading["quaternion"] is None and reading["rpy"] is None
    assert reading["gyroscope"] is None
    assert reading["accelerometer"] == [0.0, 0.0, 9.81]
    assert reading["source_stamp_ns"] == "123000000045"
    msg.linear_acceleration_covariance[0] = -1.0
    assert imu_reading(FULL_IMU, msg) is None


def test_full_queue_drops_frames_without_delaying_the_latest_reading():
    output = Queue(maxsize=1)
    first, latest = full_imu(), full_imu()
    latest.header.stamp.nanosec = 56
    output.put_nowait("backpressure")
    with patch("imu.time.monotonic", return_value=10.2):
        forward_imu({FULL_IMU: (10.0, first)}, output)
        assert output.get_nowait() == "backpressure"
        forward_imu({FULL_IMU: (10.1, latest)}, output)
        received, reading = output.get_nowait()
    assert received == 10.1
    assert reading["source_stamp_ns"] == "123000000056"
