"""Native-rate D435i motion transport without RealSense hardware or ROS."""
from collections import deque
from concurrent.futures import ThreadPoolExecutor
import importlib.util
from pathlib import Path
from types import SimpleNamespace as NS

import pytest


PATH = Path(__file__).resolve().parents[1]/'noetix/bumi/camera_motion.py'
SPEC = importlib.util.spec_from_file_location('bumi_camera_motion_test', PATH)
MODULE = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(MODULE)

# Ninety degrees around Z, in the SDK's column-major representation.
ROTATION = [0., 1., 0., -1., 0., 0., 0., 0., 1.]


class ColorFrame:
    def __init__(self, ms=1000., domain='global_time', metadata=True, exposure_offset_us=0):
        self.ms, self.domain = ms, domain
        self.metadata = ({'frame_timestamp': 1_000_000,
                          'sensor_timestamp': 1_000_000+exposure_offset_us}
                         if metadata else {})

    def get_timestamp(self):
        return self.ms

    def get_frame_timestamp_domain(self):
        return self.domain

    def supports_frame_metadata(self, key):
        return key in self.metadata

    def get_frame_metadata(self, key):
        return self.metadata[key]


class MotionFrame(ColorFrame):
    def __init__(self, ms, values=(1., 2., 3.), domain='global_time', stream='gyro'):
        super().__init__(ms, domain)
        self.values, self.stream = values, stream

    def is_frameset(self):
        return False

    def is_motion_frame(self):
        return True

    def get_profile(self):
        return NS(stream_type=lambda: self.stream)

    def as_motion_frame(self):
        return self

    def get_motion_data(self):
        return NS(x=self.values[0], y=self.values[1], z=self.values[2])


class Frameset:
    def is_frameset(self):
        return True

    def as_frameset(self):
        return self


@pytest.fixture
def sdk():
    state = NS(starts=[], stops=0, queues=[], profile_reads=[],
               fail_gyro=False, fail_extrinsics=False, rotation=ROTATION,
               clock_options=[], clock_supported=True, clock_failure=False)
    color_profile = object()

    def extrinsics(target):
        assert target is color_profile
        state.profile_reads.append(('gyro', 'color'))
        if state.fail_extrinsics:
            raise RuntimeError('extrinsics unavailable')
        return NS(rotation=state.rotation)

    class Sensor:
        def __init__(self, stream):
            self.stream = stream

        def get_stream_profiles(self):
            return [NS(stream_type=lambda: self.stream)]

        def supports(self, option):
            assert option == 'global_time_enabled'
            return state.clock_supported

        def set_option(self, option, value):
            state.clock_options.append((self.stream, option, value))
            if state.clock_failure:
                raise RuntimeError('global clock not supported by this backend')

    profile = NS(get_stream=lambda stream: (NS(get_extrinsics_to=extrinsics)
                                           if stream == 'gyro' else color_profile),
                 get_device=lambda: NS(query_sensors=lambda: [Sensor(name) for name in
                                                               ('color', 'depth', 'gyro')]))

    class Config:
        def __init__(self):
            self.streams = []

        def enable_stream(self, *args):
            self.streams.append(args)

    class Queue:
        def __init__(self, size, keep_frames=False):
            self.frames = deque(maxlen=size)
            state.queues.append((size, keep_frames, self))

        def enqueue(self, frame):
            self.frames.append(frame)

        def wait_for_frame(self, timeout_ms):
            state.queue_timeout = timeout_ms
            return self.frames.popleft()

    class Pipeline:
        def start(self, config, callback=None):
            state.starts.append((config.streams, callback))
            if callback is not None and state.fail_gyro:
                raise RuntimeError('gyro unsupported')
            state.callback = callback
            return profile

        def stop(self):
            state.stops += 1

        def wait_for_frames(self, timeout_ms):
            state.pipeline_timeout = timeout_ms
            return state.raw_frames

    rs = NS(pipeline=Pipeline, config=Config, frame_queue=Queue,
            option=NS(global_time_enabled='global_time_enabled'),
            stream=NS(color='color', depth='depth', gyro='gyro'),
            format=NS(bgr8='bgr8', z16='z16', motion_xyz32f='motion_xyz32f'),
            timestamp_domain=NS(hardware_clock='hardware_clock', global_time='global_time',
                                system_time='system_time'),
            frame_metadata_value=NS(sensor_timestamp='sensor_timestamp',
                                    frame_timestamp='frame_timestamp'))
    return rs, state


def _start(sdk):
    rs, state = sdk
    capture = MODULE.RealSenseCapture(rs)
    capture.start()
    return capture, state


def test_native_gyro_rate_rotation_and_latest_original_rgbd(sdk):
    capture, state = _start(sdk)
    assert state.starts[0][0] == [('color', 640, 480, 'bgr8', 30),
                                  ('depth', 640, 480, 'z16', 30),
                                  ('gyro', 'motion_xyz32f', 200)]
    assert state.profile_reads == [('gyro', 'color')]
    assert state.clock_options == [(stream, 'global_time_enabled', 1.0)
                                   for stream in ('color', 'depth', 'gyro')]
    assert capture.motion_status['imu_clock'] == 'global_time_requested'
    assert state.queues[0][:2] == (1, True)
    assert capture.motion_for(ColorFrame())[2] is True
    for index in range(1, 8):
        state.callback(MotionFrame(1000.+5*index))
    old, newest = Frameset(), Frameset()
    state.callback(old)
    state.callback(newest)
    assert capture.wait_for_frames(timeout_ms=123) is newest
    stamp, samples, reset = capture.motion_for(ColorFrame(1033.))
    assert stamp == 1.033 and reset is False
    assert capture.visual_stamp == 1.033
    assert [sample['stamp_ns'] for sample in samples] == list(range(1_005_000_000, 1_036_000_000, 5_000_000))
    assert all(sample['angular_vel'] == [-2., 1., 3.] for sample in samples)
    assert capture.motion_status['imu_capture'] == 'ready'
    assert len(state.starts) == 1
    capture.stop()
    assert state.stops == 1


@pytest.mark.parametrize('failure', ['start', 'extrinsics', 'reflection', 'nonfinite'])
def test_optional_motion_failure_restarts_only_original_rgbd(sdk, failure):
    rs, state = sdk
    state.fail_gyro = failure == 'start'
    state.fail_extrinsics = failure == 'extrinsics'
    if failure == 'reflection':
        state.rotation = [-1., 0., 0., 0., 1., 0., 0., 0., 1.]
    elif failure == 'nonfinite':
        state.rotation = [float('nan')]*9
    state.raw_frames = Frameset()
    capture, _ = _start(sdk)
    assert capture.gyro_enabled is False
    assert len(state.starts) == 2 and state.starts[1][1] is None
    assert state.starts[1][0] == [('color', 640, 480, 'bgr8', 30),
                                  ('depth', 640, 480, 'z16', 30)]
    assert capture.wait_for_frames(timeout_ms=77) is state.raw_frames
    stamp, samples, reset = capture.motion_for(ColorFrame())
    assert stamp == 1. and samples == [] and reset is True
    assert capture.motion_status['imu_source'] == 'none'
    capture.stop()
    assert state.stops == 2


@pytest.mark.parametrize('domain,ms', [('hardware_clock', 1033.),
                                      ('global_time', 1_700_000_001_033.)])
def test_exposure_metadata_preserves_native_clock_domain(sdk, domain, ms):
    capture, state = _start(sdk)
    state.callback(MotionFrame(ms-8, domain=domain))
    stamp, samples, _ = capture.motion_for(ColorFrame(ms, domain, exposure_offset_us=-8000))
    assert stamp == pytest.approx(ms/1000-.008, abs=1e-7)
    if domain == 'global_time':
        assert len(samples) == 1
        assert samples[0]['stamp_ns'] == round((ms-8)/1000*1e9)
    else:
        assert samples == []
        assert capture.motion_status['imu_capture'] == 'waiting_global_time'
    assert capture.motion_status['imu_domain'] == domain
    assert capture.visual_stamp == ms/1000


@pytest.mark.parametrize('metadata,offset', [(False, 0), (True, 1000), (True, -200_000)])
def test_unknown_exposure_time_keeps_visual_clock_and_rejects_gyro(sdk, metadata, offset):
    capture, state = _start(sdk)
    state.callback(MotionFrame(1000.))
    stamp, samples, reset = capture.motion_for(
        ColorFrame(1033., metadata=metadata, exposure_offset_us=offset))
    assert stamp == 1.033 and samples == [] and reset is True
    assert capture.motion_status['imu_capture'] == 'exposure_time_unknown'
    _, _, reset = capture.motion_for(ColorFrame(1066., metadata=metadata, exposure_offset_us=offset))
    assert reset is False


def test_bad_gyro_packets_do_not_advance_ordering_watermark(sdk):
    capture, state = _start(sdk)
    capture.motion_for(ColorFrame())
    for packet in (MotionFrame(1005.), MotionFrame(1005.), MotionFrame(1001.),
                   MotionFrame(1008., (float('nan'), 0., 0.)),
                   MotionFrame(float('inf')), MotionFrame(2000.),
                   MotionFrame(1009., (31., 0., 0.)),
                   MotionFrame(1010., stream='accel'), MotionFrame(1015.)):
        state.callback(packet)
    _, samples, reset = capture.motion_for(ColorFrame(1033.))
    assert [sample['stamp_ns'] for sample in samples] == [1_005_000_000, 1_015_000_000]
    assert reset is False


def test_gyro_clock_domain_mismatch_is_visible_and_cannot_be_fused(sdk):
    capture, state = _start(sdk)
    capture.motion_for(ColorFrame())
    state.callback(MotionFrame(1005., domain='hardware_clock'))
    stamp, samples, reset = capture.motion_for(ColorFrame(1033.))
    assert stamp == 1.033 and samples == [] and reset is False
    assert capture.motion_status['imu_capture'] == 'gyro_domain_mismatch'
    assert capture.motion_status['imu_reset'] is True
    state.callback(MotionFrame(1040.))
    _, samples, reset = capture.motion_for(ColorFrame(1066.))
    assert [sample['stamp_ns'] for sample in samples] == [1_040_000_000]
    assert reset is False
    assert capture.motion_status['imu_reset'] is True


def test_non_native_color_domain_uses_visual_fallback(sdk):
    capture, state = _start(sdk)
    state.callback(MotionFrame(1000.))
    stamp, samples, reset = capture.motion_for(ColorFrame(1033., domain='system_time'))
    assert stamp == 1.033 and samples == [] and reset is True
    assert capture.motion_status['imu_capture'] == 'unsupported_timestamp_domain'


@pytest.mark.parametrize('clock_failure', [False, True])
def test_clock_option_failure_preserves_video_and_waits_for_common_time(sdk, clock_failure):
    _, state = sdk
    state.clock_failure = clock_failure
    state.clock_supported = clock_failure
    capture, state = _start(sdk)
    assert capture.gyro_enabled
    assert len(state.starts) == 1
    expected = 'global_time_request_failed' if clock_failure else 'global_time_unsupported'
    assert capture.motion_status['imu_clock'] == expected
    state.callback(MotionFrame(1005., domain='hardware_clock'))
    stamp, samples, reset = capture.motion_for(ColorFrame(1033., domain='hardware_clock'))
    assert stamp == 1.033 and samples == [] and reset
    assert capture.motion_status['imu_capture'] == 'waiting_global_time'
    state.callback(Frameset())
    assert isinstance(capture.wait_for_frames(), Frameset)


def test_sdk_common_clock_transition_resets_before_gyro_fusion(sdk):
    capture, state = _start(sdk)
    state.callback(MotionFrame(1005., domain='hardware_clock'))
    assert capture.motion_for(ColorFrame(1033., domain='hardware_clock'))[1] == []
    assert capture.motion_for(ColorFrame(1066., domain='hardware_clock'))[2] is False
    # Gyro may switch before RGB; it must never be mixed with the old epoch.
    state.callback(MotionFrame(1_700_000_001_070.))
    _, samples, reset = capture.motion_for(ColorFrame(1_700_000_001_080.))
    assert samples == [] and reset
    state.callback(MotionFrame(1_700_000_001_085.))
    _, samples, reset = capture.motion_for(ColorFrame(1_700_000_001_100.))
    assert len(samples) == 1 and reset is False


@pytest.mark.parametrize('invalid', [0., -1., float('nan'), float('inf')])
def test_invalid_color_timestamp_clears_motion_before_recovery(sdk, invalid):
    capture, state = _start(sdk)
    capture.motion_for(ColorFrame())
    state.callback(MotionFrame(1005.))
    assert capture.motion_for(ColorFrame(invalid)) == (None, [], True)
    assert capture.motion_status['imu_capture'] == 'invalid_color_timestamp'
    assert capture.motion_status['imu_reset'] is True
    assert capture.visual_stamp is None
    stamp, samples, reset = capture.motion_for(ColorFrame(1033.))
    assert stamp == 1.033 and samples == [] and reset is True
    state.callback(MotionFrame(1040.))
    _, samples, reset = capture.motion_for(ColorFrame(1066.))
    assert [sample['stamp_ns'] for sample in samples] == [1_040_000_000]
    assert reset is False


@pytest.mark.parametrize('next_ms', [200., 1000., 2000.])
def test_color_epoch_change_clears_previous_motion(sdk, next_ms):
    capture, state = _start(sdk)
    capture.motion_for(ColorFrame())
    state.callback(MotionFrame(1005.))
    stamp, samples, reset = capture.motion_for(ColorFrame(next_ms))
    assert stamp == next_ms/1000 and samples == [] and reset is True
    state.callback(MotionFrame(next_ms+5))
    _, samples, reset = capture.motion_for(ColorFrame(next_ms+33))
    assert [sample['stamp_ns'] for sample in samples] == [round((next_ms+5)*1e6)]
    assert reset is False


def test_long_gyro_gap_starts_a_fresh_integration_epoch(sdk):
    capture, state = _start(sdk)
    capture.motion_for(ColorFrame(10_000.))
    state.callback(MotionFrame(10_005.))
    capture.motion_for(ColorFrame(10_100.))
    state.callback(MotionFrame(10_300.))
    _, samples, reset = capture.motion_for(ColorFrame(10_310.))
    assert [sample['stamp_ns'] for sample in samples] == [10_300_000_000]
    assert reset is False
    assert capture.motion_status['imu_reset'] is True


def test_exposure_metadata_dropouts_do_not_reset_the_visual_epoch(sdk):
    capture, state = _start(sdk)
    resets, imu_resets = [], []
    for index in range(12):
        ms = 1000.+33*index
        state.callback(MotionFrame(ms-5))
        _, samples, reset = capture.motion_for(ColorFrame(ms, metadata=index%4 != 3))
        resets.append(reset)
        imu_resets.append(capture.motion_status['imu_reset'])
        assert capture.visual_stamp == ms/1000
        assert bool(samples) == (index%4 != 3)
    assert resets == [True]+[False]*11
    assert imu_resets == [True, False, False, True,
                          True, False, False, True,
                          True, False, False, True]


def test_exposure_correction_rollback_does_not_become_a_visual_clock_reset(sdk):
    capture, state = _start(sdk)
    state.callback(MotionFrame(915.))
    first, _, _ = capture.motion_for(ColorFrame(1000., exposure_offset_us=-80000))
    missing, samples, reset = capture.motion_for(ColorFrame(1033., metadata=False))
    assert missing > first and samples == [] and reset is False
    assert capture.motion_status['imu_reset'] is True
    state.callback(MotionFrame(980.))
    recovered, samples, reset = capture.motion_for(ColorFrame(1066., exposure_offset_us=-80000))
    assert recovered < missing  # Exposure availability changed, RGB time did not.
    assert capture.visual_stamp == 1.066
    assert reset is False and capture.motion_status['imu_reset'] is True
    assert [sample['stamp_ns'] for sample in samples] == [980_000_000]


def test_gyro_pending_and_recovery_clear_only_inertial_history(sdk):
    capture, state = _start(sdk)
    state.callback(MotionFrame(995.))
    capture.motion_for(ColorFrame())
    _, samples, reset = capture.motion_for(ColorFrame(1033.))
    assert samples == [] and reset is False
    assert capture.motion_status['imu_capture'] == 'gyro_pending'
    assert capture.motion_status['imu_reset'] is True
    state.callback(MotionFrame(1040.))
    _, samples, reset = capture.motion_for(ColorFrame(1066.))
    assert samples and reset is False and capture.motion_status['imu_reset'] is True
    state.callback(MotionFrame(1070.))
    _, samples, reset = capture.motion_for(ColorFrame(1099.))
    assert samples and reset is False and capture.motion_status['imu_reset'] is False


def test_sensor_callbacks_preserve_gyro_while_video_arrives_concurrently(sdk):
    capture, state = _start(sdk)
    capture.motion_for(ColorFrame())
    videos = [Frameset() for _ in range(8)]

    def gyro_sensor():
        for index in range(1, 41):
            state.callback(MotionFrame(1000.+5*index))

    def video_sensor():
        for frames in videos:
            state.callback(frames)

    with ThreadPoolExecutor(max_workers=2) as executor:
        gyro = executor.submit(gyro_sensor)
        video = executor.submit(video_sensor)
        gyro.result()
        video.result()
    assert capture.wait_for_frames() is videos[-1]
    _, samples, reset = capture.motion_for(ColorFrame(1200.))
    assert [sample['stamp_ns'] for sample in samples] == list(range(1_005_000_000, 1_201_000_000, 5_000_000))
    assert reset is False


def test_future_packet_before_first_color_cannot_block_recovery(sdk):
    capture, state = _start(sdk)
    state.callback(MotionFrame(100_000.))
    state.callback(MotionFrame(1005.))
    assert capture.motion_for(ColorFrame(1033.))[1] == []
    state.callback(MotionFrame(1040.))
    _, samples, _ = capture.motion_for(ColorFrame(1066.))
    assert [sample['stamp_ns'] for sample in samples] == [1_040_000_000]


def test_callbacks_after_stop_cannot_repopulate_motion_or_video(sdk):
    capture, state = _start(sdk)
    callback = state.callback
    capture.stop()
    callback(MotionFrame(1005.))
    callback(Frameset())
    assert not state.queues[0][2].frames
    _, samples, _ = capture.motion_for(ColorFrame(1033.))
    assert samples == []
    assert capture.gyro_enabled is False
