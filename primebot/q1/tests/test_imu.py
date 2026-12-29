"""Validate ROS IMU field conversion and non-blocking vendor telemetry sampling."""

import math
import sys
from pathlib import Path
from queue import Queue
from types import SimpleNamespace
from unittest.mock import patch

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parents[3]))

from imu_source import FULL_IMU, TORSO_ORIENTATION, forward_imu, imu_reading, roll_pitch_yaw
from loco_state import rpy_degrees


@pytest.mark.parametrize("q, expected", [
    ((0, 0, 0, 1), (0, 0, 0)),
    ((0.5, 0, 0, math.sqrt(0.75)), (60, 0, 0)),
    ((0, -0.5, 0, math.sqrt(0.75)), (0, -60, 0)),
    ((0, 0, 0.5, math.sqrt(0.75)), (0, 0, 60)),
])
def test_imu_radians_and_walking_state_degrees(q, expected):
    assert roll_pitch_yaw(q) == pytest.approx(tuple(map(math.radians, expected)))
    assert rpy_degrees(q) == pytest.approx(dict(zip(("roll", "pitch", "yaw"), expected)))


@pytest.mark.parametrize("sign", [-1, 1])
def test_pitch_clamps_roundoff_at_gimbal_lock(sign):
    s = math.sqrt(0.5)  # 2 * s * s rounds just above 1
    assert roll_pitch_yaw((0, sign * s, 0, s))[1] == pytest.approx(sign * math.pi / 2)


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
    with patch("imu_source.time.monotonic", return_value=10.2):
        forward_imu({FULL_IMU: (10.0, first)}, output)
        assert output.get_nowait() == "backpressure"
        forward_imu({FULL_IMU: (10.1, latest)}, output)
        received, reading = output.get_nowait()
    assert received == 10.1
    assert reading["source_stamp_ns"] == "123000000056"


def test_torso_fills_only_missing_attitude_while_both_samples_are_fresh():
    full = full_imu()
    full.orientation_covariance[0] = -1.0
    torso = SimpleNamespace(
        header=SimpleNamespace(frame_id="torso", stamp=SimpleNamespace(sec=12, nanosec=0)),
        pose=SimpleNamespace(pose=SimpleNamespace(
            orientation=SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0))))
    samples = {FULL_IMU: (9.9, full), TORSO_ORIENTATION: (9.6, torso)}
    output = Queue(maxsize=1)
    with patch("imu_source.time.monotonic", return_value=10.0):
        forward_imu(samples, output)
    received, reading = output.get_nowait()
    assert reading["quaternion"] == [1.0, 0.0, 0.0, 0.0]
    assert reading["rpy"] == [0.0, 0.0, 0.0]
    assert reading["gyroscope"] == [0.1, 0.2, 0.3]
    assert reading["accelerometer"] == [0.0, 0.0, 9.81]
    assert reading["source_topic"] == FULL_IMU
    assert reading["orientation_source"] == {
        "source_topic": TORSO_ORIENTATION, "frame_id": "torso", "source_stamp_ns": "12000000000"}
    assert received == 9.6

    with patch("imu_source.time.monotonic", return_value=10.2):
        forward_imu(samples, output)
    assert output.get_nowait() == (9.9, imu_reading(FULL_IMU, full))

    full.orientation_covariance[0] = 0.0
    samples[TORSO_ORIENTATION] = (10.1, torso)
    with patch("imu_source.time.monotonic", return_value=10.2):
        forward_imu(samples, output)
    assert output.get_nowait() == (9.9, imu_reading(FULL_IMU, full))


def test_only_fresh_samples_reach_the_card():
    output = Queue(maxsize=1)
    full = full_imu()
    torso = SimpleNamespace(header=full.header, pose=SimpleNamespace(
        pose=SimpleNamespace(orientation=full.orientation)))
    samples = {FULL_IMU: (9.4, full), TORSO_ORIENTATION: (9.5, torso)}
    with patch("imu_source.time.monotonic", return_value=10.0):
        forward_imu(samples, output)
        received, reading = output.get_nowait()
        assert received == 9.5
        assert reading["source_topic"] == TORSO_ORIENTATION
        assert reading["gyroscope"] is None and reading["accelerometer"] is None
        samples[TORSO_ORIENTATION] = (10.1, torso)
        forward_imu(samples, output)
        assert output.empty()
