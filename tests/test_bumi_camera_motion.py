"""Exercise the SDK callback, clock transitions and optional gyro without hardware."""
import json
from types import SimpleNamespace as NS
from unittest.mock import Mock

import numpy as np

import pytest

from noetix.bumi.camera_motion import CameraMotion


def frame(ms, domain='global_time', exposure=-8000, rate=(1., 2., 3.)):
    return NS(get_timestamp=lambda: ms, get_frame_timestamp_domain=lambda: domain,
              supports_frame_metadata=lambda k: exposure is not None,
              get_frame_metadata=lambda k: exposure if k == 'sensor' else 0,
              is_frameset=lambda: False, is_motion_frame=lambda: True,
              get_profile=lambda: NS(stream_type=lambda: 'gyro'),
              as_motion_frame=lambda: NS(get_motion_data=lambda: NS(x=rate[0], y=rate[1], z=rate[2])))


def body_message(stamp_ns, **values):
    data = dict(stamp_ns=stamp_ns, timestamp_source='read_completion',
                quaternion=[0, 0, 0, 1], angular_vel=[0, 0, .3])
    return NS(data=json.dumps(dict(data, **values)))


def start(fault=None, mount=None, body_offset=0.):
    # Column-major 90 degree rotation about Z, or invalid reflection.
    rotation = [0., 1., 0., -1., 0., 0., 0., 0., -1. if fault == 'mount' else 1.]
    gyro = NS(stream_type=lambda: 'gyro', fps=lambda: 200, format=lambda: 3,
              get_extrinsics_to=lambda target: NS(rotation=rotation))
    sensor, profile = Mock(), Mock()
    rs = NS(stream=NS(color=1, gyro='gyro'), format=NS(motion_xyz32f=3),
            frame_metadata_value=NS(sensor_timestamp='sensor', frame_timestamp='frame'))
    profile.get_device.return_value.query_sensors.return_value = [sensor]
    sensor.get_stream_profiles.return_value = [] if fault == 'missing' else [gyro]
    if fault == 'start':
        sensor.start.side_effect = RuntimeError('no gyro')
    motion = CameraMotion(rs, profile, mount, body_time_offset_s=body_offset)
    motion.set_gyro(True, subscribe_body=sensor.subscribe_body)
    return motion, sensor


def test_gyro_reopens_without_changing_clock():
    motion, sensor = start()
    for enabled in (True, False, True, False):
        motion.set_gyro(enabled)
        assert motion.gyro_enabled is enabled
    sensor.set_option.assert_not_called()
    assert sensor.open.call_count == sensor.stop.call_count == sensor.close.call_count == 2


@pytest.mark.parametrize('fault', ['start', 'mount'])
def test_gyro_failure_preserves_rgbd(fault):
    capture, sensor = start(fault)
    assert sensor.close.call_count == (fault == 'start')
    assert not capture.gyro_enabled
    assert capture.motion_for(frame(1000))[1] == []


def test_concurrent_gyros_use_the_same_rgb_clock_and_release_together():
    capture, sensor = start(mount=np.eye(4))
    assert capture.body_active and capture.gyro_enabled
    sensor.subscribe_body.assert_called_once()
    receive, = sensor.subscribe_body.call_args.args
    receive(body_message(1_002_000_000, angular_vel=[1, 0, 0]))
    send, = sensor.start.call_args.args
    for t in (1000, 1000, 999, 1005, 1010):
        send(frame(t))
    stamp, packets, body, reset = capture.motion_for(frame(1033), 1_033_000_000)
    assert reset and stamp == pytest.approx(1.025) and capture.visual_stamp == 1.033
    assert body[0][0] == pytest.approx(1.002) and body[0][1].tolist() == [1., 0., 0.]
    assert capture.motion_status['d435i_capture'] == capture.motion_status['body_capture'] == 'ready'
    assert [t for t, _ in packets] == [1., 1.005, 1.010]
    assert all(np.array_equal(v, [-2., 1., 3.]) for _, v in packets)
    receive(body_message(1_052_000_000, angular_vel=[2, 0, 0]))
    send(frame(1050, 'hardware_clock'))
    _, camera, body, reset = capture.motion_for(frame(1066, exposure=None), 1_066_000_000)
    assert not reset and not camera and len(body) == 1
    assert capture.motion_status['d435i_capture'] == 'exposure_time_unknown'
    assert capture.motion_status['body_capture'] == 'ready'
    capture.set_gyro(False)
    sensor.close.assert_called_once_with()
    send(frame(1050))
    assert not capture.motion_for(frame(1066))[1]


def test_body_fallback_uses_mapped_exposure_and_rejects_replayed_or_invalid_state():
    # Optical +Z is body +X; positive body yaw is negative optical Y.
    mount = [[0, 0, 1, 0], [-1, 0, 0, 0], [0, -1, 0, .9], [0, 0, 0, 1]]
    capture, sensor = start('missing', mount)
    assert capture.body_active and not capture.gyro_enabled

    def send(t, **values):
        capture.on_body(body_message(t, **values))

    send(10_000_000_000)
    capture.set_gyro(True, subscribe_body=sensor.subscribe_body)  # Re-enabling must not flush pending state.
    t, camera, packets, reset = capture.motion_for(frame(1033, 'hardware_clock'), 10_033_000_000)
    assert reset and not camera and t == pytest.approx(1.025) and packets[0][0] == pytest.approx(1.)
    np.testing.assert_allclose(packets[0][1], [0, -.3, 0])
    assert capture.motion_status['d435i_capture'] == 'gyro_unavailable'
    assert capture.motion_status['body_capture'] == 'ready'
    send(10_050_000_000)  # Cached SDK value with a new completion time.
    assert capture.motion_for(frame(1066, 'hardware_clock'), 10_066_000_000)[2] == []
    assert capture.motion_status['body_capture'] == 'ready'
    assert capture.motion_status['body_duplicate_reads'] == 1
    assert not capture.motion_status['imu_reset']
    send(10_055_000_000, quaternion=[0]*4)
    send(10_060_000_000, angular_vel=[0, float('nan'), 0])
    send(12_000_000_000, angular_vel=[0, 0, .4])
    assert capture.motion_for(frame(1066, 'hardware_clock'), 10_066_000_000)[2] == []
    assert capture.motion_status['body_capture'] == 'body_pending'
    send(10_080_000_000, angular_vel=[0, 0, .4])
    capture.set_gyro(False)
    sensor.subscribe_body.assert_called_once()
    capture.set_gyro(True, subscribe_body=sensor.subscribe_body)
    assert not capture.motion_for(frame(1099), 10_099_000_000)[2]


def test_body_offset_is_calibrated_not_camera_transport_delay():
    capture, _ = start('missing', np.eye(4), body_offset=-.02)
    capture.on_body(body_message(10_020_000_000))
    _, _, packets, _ = capture.motion_for(frame(1033, 'hardware_clock'), 10_033_000_000)
    assert packets[0][0] == pytest.approx(1.0)


@pytest.mark.parametrize('bad', [frame(1033, exposure=None), frame(1033, exposure=1000),
                                 frame(1033, 'hardware_clock'), frame(1033, 'system_time'), frame(float('nan'))])
def test_clock_and_exposure_faults_clear_gyro(bad):
    capture, sensor = start()
    send, = sensor.start.call_args.args
    capture.motion_for(frame(1000))
    send(frame(1005))
    _, samples, _, reset = capture.motion_for(bad)
    assert not samples and capture.motion_status['imu_reset']
    assert capture.motion_status['imu_capture'] != 'ready'
    assert reset == (bad.get_frame_timestamp_domain() != 'global_time' or bad.get_timestamp() != 1033)
    capture.motion_for(frame(1066))
    send(frame(1070))
    assert capture.motion_for(frame(1099))[1][0][0] == 1.070
