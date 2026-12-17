"""Exercise the SDK callback, clock transitions and optional gyro without hardware."""
from collections import deque
from types import SimpleNamespace as NS

import pytest

from noetix.bumi.camera_motion import RealSenseCapture


def frame(ms, domain='global_time', exposure=-8000, rate=(1., 2., 3.)):
    return NS(get_timestamp=lambda: ms, get_frame_timestamp_domain=lambda: domain,
              supports_frame_metadata=lambda k: exposure is not None,
              get_frame_metadata=lambda k: exposure if k == 'sensor' else 0,
              is_frameset=lambda: False, is_motion_frame=lambda: True,
              get_profile=lambda: NS(stream_type=lambda: 'gyro'),
              as_motion_frame=lambda: NS(get_motion_data=lambda: NS(x=rate[0], y=rate[1], z=rate[2])))


def start(fault=None):
    calls, queue = [], deque(maxlen=1)
    # Column-major 90 degree rotation about Z, or invalid reflection.
    rotation = [0., 1., 0., -1., 0., 0., 0., 0., -1. if fault == 'mount' else 1.]
    profile = NS(get_stream=lambda s: NS(get_extrinsics_to=lambda target: NS(rotation=rotation)))

    def launch(config, callback=None):
        calls.append(callback)
        if callback and fault == 'start':
            raise RuntimeError('no gyro')
        return profile

    pipeline = NS(start=launch, stop=lambda: None, wait_for_frames=lambda timeout_ms: 'raw')
    rs = NS(stream=NS(color=1, depth=2, gyro='gyro'), format=NS(bgr8=1, z16=2, motion_xyz32f=3),
            pipeline=lambda: pipeline, config=lambda: NS(enable_stream=lambda *a: None),
            frame_metadata_value=NS(sensor_timestamp='sensor', frame_timestamp='frame'),
            frame_queue=lambda size, keep_frames: NS(enqueue=queue.append, wait_for_frame=lambda ms: queue.pop()))
    capture = RealSenseCapture(rs)
    capture.start()
    return capture, calls


@pytest.mark.parametrize('fault', ['start', 'mount'])
def test_gyro_failure_preserves_rgbd(fault):
    capture, callbacks = start(fault)
    assert len(callbacks) == 2 and callbacks[-1] is None
    assert not capture.gyro_enabled and capture.wait_for_frames() == 'raw'
    assert capture.motion_for(frame(1000))[1] == []


def test_latest_video_and_optical_gyro_share_a_clock():
    capture, (send,) = start()
    for n in range(2):
        send(NS(is_frameset=lambda: True, as_frameset=lambda n=n: n))
    assert capture.wait_for_frames() == 1
    for t in (1000, 1000, 999, 1005, 1010):
        send(frame(t))
    stamp, packets, reset = capture.motion_for(frame(1033))
    assert reset and stamp == pytest.approx(1.025) and capture.visual_stamp == 1.033
    assert [p['stamp_ns'] for p in packets] == [1_000_000_000, 1_005_000_000, 1_010_000_000]
    assert all(p['angular_vel'] == [-2., 1., 3.] for p in packets)
    capture.stop()
    send(frame(1050))
    assert not capture.motion_for(frame(1066))[1]


@pytest.mark.parametrize('bad', [frame(1033, exposure=None), frame(1033, exposure=1000),
                                 frame(1033, 'hardware_clock'), frame(1033, 'system_time'), frame(float('nan'))])
def test_clock_and_exposure_faults_clear_gyro(bad):
    capture, (send,) = start()
    capture.motion_for(frame(1000))
    send(frame(1005))
    _, samples, reset = capture.motion_for(bad)
    assert not samples and capture.motion_status['imu_reset']
    assert reset == (bad.get_frame_timestamp_domain() != 'global_time' or bad.get_timestamp() != 1033)
    capture.motion_for(frame(1066))
    send(frame(1070))
    assert capture.motion_for(frame(1099))[1][0]['stamp_ns'] == 1_070_000_000
