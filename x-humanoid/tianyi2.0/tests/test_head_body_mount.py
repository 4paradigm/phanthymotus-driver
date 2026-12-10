"""Unit tests for Tianyi dynamic joint-FK `motus.camera_mount/1`."""
import math
import sys
import types
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

import head_body_mount as hbm


def _motor_msg(stamp_ns: int, pairs: dict[int, float]):
    return types.SimpleNamespace(
        header=types.SimpleNamespace(
            stamp=types.SimpleNamespace(sec=stamp_ns // 1_000_000_000, nanosec=stamp_ns % 1_000_000_000)
        ),
        status=[types.SimpleNamespace(name=k, pos=v) for k, v in pairs.items()],
    )


def _accel_msg(stamp_ns: int, pitch_down_deg: float):
    rad = math.radians(pitch_down_deg)
    return types.SimpleNamespace(
        header=types.SimpleNamespace(
            stamp=types.SimpleNamespace(sec=stamp_ns // 1_000_000_000, nanosec=stamp_ns % 1_000_000_000)
        ),
        linear_acceleration=types.SimpleNamespace(
            x=0.0, y=-9.81 * math.cos(rad), z=-9.81 * math.sin(rad)
        ),
    )


def test_calibrated_fk_matches_all_measured_tianyi_poses():
    # Leg height 50% (h2=0) -> z=1.272 m, pitch_down=29.35 deg
    m50 = hbm.compute_body_from_camera(
        hip_pitch=-0.3054, knee_pitch=-0.0011, waist_yaw=0.0, waist_pitch=0.3054,
        head_roll=0.0, head_pitch=0.0, head_yaw=0.0,
    )
    assert abs(m50[2][3] - 1.272) < 0.005
    assert abs(math.degrees(math.asin(-m50[2][2])) - 29.35) < 0.2

    # Leg height 100% (h2=0) -> z=1.383 m, pitch_down=29.35 deg
    m100 = hbm.compute_body_from_camera(
        hip_pitch=-0.6978, knee_pitch=0.3478, waist_yaw=0.0, waist_pitch=0.6978,
        head_roll=0.0, head_pitch=0.0, head_yaw=0.0,
    )
    assert abs(m100[2][3] - 1.383) < 0.005

    # Baseline head pitched up -24.5 deg -> pitch_down ~ 4.85 deg
    mb = hbm.compute_body_from_camera(
        hip_pitch=-0.6457, knee_pitch=0.2949, waist_yaw=0.0, waist_pitch=0.6457,
        head_roll=0.0, head_pitch=-0.4280, head_yaw=0.0,
    )
    assert abs(math.degrees(math.asin(-mb[2][2])) - 4.83) < 0.2


def test_dynamic_source_interpolates_joints_and_guards_imu_mismatch():
    src = hbm.HeadBodyMountSource(None, None, "/tianyi/camera/head/depth/body_mount")
    t1, t2 = 10_000_000_000, 10_020_000_000
    for t, hp in ((t1, 0.0), (t2, 0.2)):
        src._on_motors(src._leg, _motor_msg(t, {51: -0.6457, 52: 0.2949}), stamp_ns=t)
        src._on_motors(src._waist, _motor_msg(t, {31: 0.0, 32: 0.6457}), stamp_ns=t)
        src._on_motors(src._head, _motor_msg(t, {1: 0.0, 2: hp, 3: 0.0}), stamp_ns=t)

    # Midpoint interpolation -> head_pitch = 0.1 rad (~5.73 deg) -> pitch_down ~ 35.08 deg
    pkt = src.compute_packet(10_010_000_000, "ob_camera_head_color_optical_frame")
    assert pkt["status"] == "available"
    assert pkt["origin"] == "ground_projected"
    assert pkt["mode"] == "dynamic"
    assert abs(math.degrees(math.asin(-pkt["matrix"][2][2])) - (29.35 + math.degrees(0.1))) < 0.2

    # Fresh IMU agreeing within 10 deg keeps available; disagreeing by > 10 deg degrades safely
    src._on_accel(_accel_msg(10_010_000_000, 35.0), stamp_ns=10_010_000_000)
    assert src.compute_packet(10_010_000_000, "ob_camera_head_color_optical_frame")["status"] == "available"

    src._imu_pitch_down = math.radians(5.0)
    bad = src.compute_packet(10_010_000_000, "ob_camera_head_color_optical_frame")
    assert bad["status"] == "unavailable"
    assert "IMU" in bad["reason"]


def test_real_orbbec_accel_vectors_and_inverted_camera_guard():
    # Recorded live Tianyi Orbbec Gemini 330 optical-frame specific force vectors
    src = hbm.HeadBodyMountSource(None, None, "/tianyi/camera/head/depth/body_mount")
    t = 10_000_000_000
    msg_14_7 = types.SimpleNamespace(
        header=types.SimpleNamespace(stamp=types.SimpleNamespace(sec=10, nanosec=0)),
        linear_acceleration=types.SimpleNamespace(x=-0.018, y=-9.503, z=-2.491),
    )
    src._on_accel(msg_14_7, stamp_ns=t)
    assert abs(math.degrees(src._imu_pitch_down) - 14.69) < 0.2

    # Inverted camera (+y specific force) must read ~180 deg, not alias to 0 deg
    src2 = hbm.HeadBodyMountSource(None, None, "/tianyi/camera/head/depth/body_mount")
    msg_inv = types.SimpleNamespace(
        header=types.SimpleNamespace(stamp=types.SimpleNamespace(sec=10, nanosec=0)),
        linear_acceleration=types.SimpleNamespace(x=0.0, y=+9.81, z=0.0),
    )
    src2._on_accel(msg_inv, stamp_ns=t)
    assert abs(math.degrees(src2._imu_pitch_down)) > 170.0


def test_cross_machine_motor_header_clock_offset_uses_host_receipt_time():
    now_ns = 1_796_787_965_000_000_000
    # Body controller header is +105 seconds ahead of Orin host_realtime clock
    remote_stamp_ns = now_ns + 105_000_000_000
    src = hbm.HeadBodyMountSource(
        None, None, "/tianyi/camera/head/depth/body_mount",
        clock_fn=lambda: now_ns,
    )
    src._on_motors(src._leg, _motor_msg(remote_stamp_ns, {51: -0.6457, 52: 0.2949}))
    src._on_motors(src._waist, _motor_msg(remote_stamp_ns, {31: 0.0, 32: 0.6457}))
    src._on_motors(src._head, _motor_msg(remote_stamp_ns, {1: 0.0, 2: 0.0, 3: 0.0}))

    pkt = src.compute_packet(now_ns + 5_000_000, "ob_camera_head_color_optical_frame")
    assert pkt["status"] == "available"


def test_stale_joint_status_reports_unavailable():
    src = hbm.HeadBodyMountSource(None, None, "/tianyi/camera/head/depth/body_mount")
    t1 = 10_000_000_000
    src._on_motors(src._leg, _motor_msg(t1, {51: -0.6457, 52: 0.2949}), stamp_ns=t1)
    src._on_motors(src._waist, _motor_msg(t1, {31: 0.0, 32: 0.6457}), stamp_ns=t1)
    src._on_motors(src._head, _motor_msg(t1, {1: 0.0, 2: 0.0, 3: 0.0}), stamp_ns=t1)
    # 500 ms later -> exceeds 100 ms bounded hold
    pkt = src.compute_packet(10_500_000_000, "ob_camera_head_color_optical_frame")
    assert pkt["status"] == "unavailable"
