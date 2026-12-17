"""Exercise the SDK callback, clock transitions and optional gyro without hardware."""
from types import SimpleNamespace as NS
from unittest.mock import Mock, call

import pytest

from noetix.bumi.camera_motion import RealSenseCapture


def frame(ms, domain='global_time', exposure=-8000, rate=(1., 2., 3.)):
    return NS(get_timestamp=lambda: ms, get_frame_timestamp_domain=lambda: domain,
              supports_frame_metadata=lambda k: exposure is not None,
              get_frame_metadata=lambda k: exposure if k == 'sensor' else 0,
              is_frameset=lambda: False, is_motion_frame=lambda: True,
              get_profile=lambda: NS(stream_type=lambda: 'gyro'),
              as_motion_frame=lambda: NS(get_motion_data=lambda: NS(x=rate[0], y=rate[1], z=rate[2])))


def start(fault=None, *, enabled=True):
    # Column-major 90 degree rotation about Z, or invalid reflection.
    rotation = [0., 1., 0., -1., 0., 0., 0., 0., -1. if fault == 'mount' else 1.]
    gyro = NS(stream_type=lambda: 'gyro', fps=lambda: 200, format=lambda: 3,
              get_extrinsics_to=lambda target: NS(rotation=rotation))
    sensor, rs = Mock(), Mock()
    rs.stream, rs.format = NS(color=1, depth=2, gyro='gyro'), NS(bgr8=1, z16=2, motion_xyz32f=3)
    rs.frame_metadata_value = NS(sensor_timestamp='sensor', frame_timestamp='frame')
    rs.pipeline.return_value.wait_for_frames.return_value = 'raw'
    rs.pipeline.return_value.start.return_value.get_device.return_value.query_sensors.return_value = [sensor]
    sensor.get_stream_profiles.return_value = [gyro]
    if fault == 'start':
        sensor.start.side_effect = RuntimeError('no gyro')
    capture = RealSenseCapture(rs)
    capture.start()
    if enabled:
        capture.set_gyro(True)
    return capture, sensor


def test_default_rgbd_keeps_sdk_delivery_and_clock_across_toggles():
    capture, sensor = start(enabled=False)
    config, pipeline = capture.rs.config.return_value, capture.pipeline
    assert config.enable_stream.call_args_list == [call(1, 640, 480, 1, 30), call(2, 640, 480, 2, 30)]
    pipeline.start.return_value.get_device.assert_not_called()
    capture.rs.frame_queue.assert_not_called()
    assert not capture.gyro_enabled and capture.wait_for_frames() == 'raw'
    for enabled in (True, False, True):
        capture.set_gyro(enabled)
        assert capture.gyro_enabled is enabled and capture.wait_for_frames() == 'raw'
    pipeline.start.assert_called_once_with(config)
    pipeline.stop.assert_not_called()
    sensor.set_option.assert_not_called()
    sensor.stop.assert_called_once()
    sensor.close.assert_called_once()
    capture.set_gyro(False)
    capture.stop_video()
    pipeline.stop.assert_called_once()
    assert sensor.close.call_count == 2


@pytest.mark.parametrize('fault', ['start', 'mount'])
def test_gyro_failure_preserves_rgbd(fault):
    capture, sensor = start(fault)
    capture.pipeline.start.assert_called_once()
    capture.pipeline.stop.assert_not_called()
    assert sensor.close.call_count == (fault == 'start')
    assert not capture.gyro_enabled and capture.wait_for_frames() == 'raw'
    assert capture.motion_for(frame(1000))[1] == []


def test_video_and_optical_gyro_share_a_clock():
    capture, sensor = start()
    send, = sensor.start.call_args.args
    for t in (1000, 1000, 999, 1005, 1010):
        send(frame(t))
    stamp, packets, reset = capture.motion_for(frame(1033))
    assert reset and stamp == pytest.approx(1.025) and capture.visual_stamp == 1.033
    assert [p['stamp_ns'] for p in packets] == [1_000_000_000, 1_005_000_000, 1_010_000_000]
    assert all(p['angular_vel'] == [-2., 1., 3.] for p in packets)
    capture.set_gyro(False)
    send(frame(1050))
    assert not capture.motion_for(frame(1066))[1]


@pytest.mark.parametrize('bad', [frame(1033, exposure=None), frame(1033, exposure=1000),
                                 frame(1033, 'hardware_clock'), frame(1033, 'system_time'), frame(float('nan'))])
def test_clock_and_exposure_faults_clear_gyro(bad):
    capture, sensor = start()
    send, = sensor.start.call_args.args
    capture.motion_for(frame(1000))
    send(frame(1005))
    _, samples, reset = capture.motion_for(bad)
    assert not samples and capture.motion_status['imu_reset']
    assert reset == (bad.get_frame_timestamp_domain() != 'global_time' or bad.get_timestamp() != 1033)
    capture.motion_for(frame(1066))
    send(frame(1070))
    assert capture.motion_for(frame(1099))[1][0]['stamp_ns'] == 1_070_000_000
