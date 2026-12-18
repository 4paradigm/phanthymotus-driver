"""The bundle camera subprocess owns the one RealSense pipeline.

The optional raw RGB-D branch for the visual odometry card has to share that
pipeline and must never be able to stop JPEG/Z16 media production. Only the
hardware, codec, ROS and child-process boundaries are replaced here.
"""
from array import array
import importlib.util
import sys
import zlib
from pathlib import Path
from threading import Event, Thread
from types import SimpleNamespace as NS
from unittest.mock import Mock

import pytest

from noetix.bumi import camera_motion

BUMI = Path(__file__).resolve().parents[2]/'noetix/bumi'


def _load_device(monkeypatch):
    spec = importlib.util.spec_from_file_location(
        'bumi_vo_bundle_test_loader', BUMI/'tests/test_loco_destination.py')
    loader = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(loader)
    device, _ = loader._load_device(monkeypatch)
    return device


@pytest.fixture
def capture(monkeypatch):
    device = _load_device(monkeypatch)
    state = NS(iterations=0, frame_limit=1, published={}, stopped=False, raw_seen=[],
               aligned=False, spin_calls=0, sync=False, done=Event(), gyro=[])
    raw = state.raw = NS(color=b'BGR', depth=b'\x01\x00\x02\x00')
    monkeypatch.setattr(device.time, 'time_ns', lambda: 2_000_000_000 + 33_000_000*state.iterations)

    class PreviewWorker(device._CameraPreviewWorker):
        def _report(self, *args):
            super()._report(*args)
            state.done.set()

        def submit(self, *args, **kwargs):
            state.done.clear()
            super().submit(*args, **kwargs)
            if state.sync and self._enabled:
                assert state.done.wait(2)

    monkeypatch.setattr(device, '_CameraPreviewWorker', PreviewWorker)

    def frame(data, stamp):
        assert state.aligned
        return NS(get_data=lambda: data, get_timestamp=lambda: stamp,
                  get_frame_timestamp_domain=lambda: 'hardware_clock')

    def frames():
        ms = 1000.+33*state.iterations
        return NS(get_color_frame=lambda: frame(raw.color, getattr(state, 'color_ms', ms)) if raw.color else None,
                  get_depth_frame=lambda: frame(raw.depth, getattr(state, 'depth_ms', ms)))

    class CameraMotion:
        motion_status = {'d435i_capture': 'ready'}

        def __init__(self, rs, profile, body_from_camera, *, body_time_offset_s=0.):
            assert profile is state.profile
            self.requested_enabled = None

        def set_gyro(self, enabled, *, subscribe_body=None, release_body=None):
            if enabled == self.requested_enabled or (not enabled and self.requested_enabled is None):
                return
            self.requested_enabled = enabled
            state.gyro.append(enabled)
            if enabled:
                subscribe_body(lambda message: None)
            elif release_body is not None:
                release_body()
            state.checkpoint('gyro')

        def motion_for(self, color, host_stamp_ns):
            self.visual_stamp = color.get_timestamp()/1000
            return self.visual_stamp-.008, [state.iterations], [], False

    class Pipeline:
        def start(self, config):
            state.starts.append(config)
            intr = NS(width=640, height=480, fx=600., fy=601., ppx=320., ppy=240.,
                      model='distortion.brown_conrady', coeffs=[0.]*5)
            state.profile = NS(get_stream=lambda stream: NS(as_video_stream_profile=lambda: NS(intrinsics=intr)),
                               get_device=lambda: NS(query_sensors=lambda: []))
            return state.profile

        def wait_for_frames(self, timeout_ms):
            state.iterations += 1
            if getattr(state, 'before_frame', None):
                state.before_frame()
            if state.iterations > state.frame_limit:
                raise RuntimeError('test loop finished')
            state.source = frames()
            return state.source

        def stop(self):
            state.stopped = True

    def align(source):
        state.aligned = True
        state.registered = frames()
        return state.registered

    state.starts, state.streams = [], []
    config = NS(enable_stream=lambda *args: state.streams.append(args))
    monkeypatch.setitem(sys.modules, 'pyrealsense2', NS(pipeline=Pipeline, config=lambda: config,
                        stream=NS(color='color', depth='depth'), format=NS(bgr8='bgr8', z16='z16'),
                        align=lambda target: NS(process=align)))
    monkeypatch.setitem(sys.modules, 'camera_motion', NS(CameraMotion=CameraMotion))
    monkeypatch.setitem(sys.modules, 'numpy', NS(asanyarray=memoryview))
    monkeypatch.setitem(sys.modules, 'turbojpeg', None)
    monkeypatch.setitem(sys.modules, 'cv2', NS(IMWRITE_JPEG_QUALITY=1, imencode=lambda *a: (True, memoryview(b'JPEG'))))

    import common.logsafe
    monkeypatch.setattr(common.logsafe, 'install', lambda **kwargs: None)

    def message():
        return NS(header=NS(stamp=NS(sec=0, nanosec=0)))

    monkeypatch.setattr(device, 'CompressedImage', message)
    sys.modules['std_msgs.msg'].Bool = NS
    qos = sys.modules['rclpy.qos']
    qos.ReliabilityPolicy.RELIABLE = 'reliable'
    qos.DurabilityPolicy.TRANSIENT_LOCAL = 'transient_local'
    device.QoSProfile = lambda **kwargs: NS(**kwargs)

    class Node:
        def __init__(self, name):
            state.node = self
            self.subscriptions = {}

        def create_publisher(self, cls, topic, qos):
            state.published[topic] = []

            def publish(message):
                if topic.endswith('/preview'):
                    state.checkpoint('publish')
                state.published[topic].append(message)
            return NS(publish=publish)

        def destroy_node(self):
            state.destroyed = True

        def create_subscription(self, cls, topic, callback, qos):
            self.threads = getattr(self, 'threads', [])
            self.threads.append(('capture', topic))
            self.subscriptions[topic] = callback
            self.subscription_qos = getattr(self, 'subscription_qos', {})
            self.subscription_qos[topic] = qos
            return topic

        def destroy_subscription(self, topic):
            del self.subscriptions[topic]

    monkeypatch.setattr(device, 'Node', Node)
    rclpy = sys.modules['rclpy']
    rclpy.init = lambda: None
    rclpy.shutdown = lambda: None
    state.checkpoint = lambda stage: None

    def spin_once(node, timeout_sec=0):
        state.spin_calls += 1
        hook = getattr(state, 'on_spin', None) if state.spin_calls % 2 else None
        if hook:
            hook(node)

    rclpy.spin_once = spin_once
    monkeypatch.setenv('BUMI_VISUAL_ODOMETRY', '1')
    monkeypatch.delenv('BUMI_VISUAL_ODOMETRY_MAX_FPS', raising=False)
    state.raw_factory = Mock(return_value=NS(enabled=True, publish=lambda *frames: state.raw_seen.append(frames)))
    monkeypatch.setitem(sys.modules, 'visual_inputs', NS(RawCameraPublisher=state.raw_factory))
    return device, state


def test_media_uses_byte_buffers_without_changing_encoded_payloads(capture, monkeypatch):
    device, state = capture
    monkeypatch.delenv('BUMI_VISUAL_ODOMETRY', raising=False)
    device._camera_subprocess('robot')

    color = state.published['/robot/camera/color'][0]
    depth = state.published['/robot/camera/depth'][0]
    assert isinstance(color.data, array) and color.data.typecode == 'B'
    assert isinstance(depth.data, array) and depth.data.typecode == 'B'
    assert bytes(color.data) == b'JPEG'
    assert color.format == 'jpeg'
    assert zlib.decompress(depth.data) == b'\x01\x00\x02\x00'
    assert depth.format == '16UC1; compressedDepth zlib'


@pytest.fixture
def preview(capture, monkeypatch):
    device, state = capture
    state.seen, state.packets, state.body = [], [], []

    class Stabilizer:
        status = {'mode': 'rgbd_imu', 'imu_frame': 'used'}

        def __init__(self, intrinsics, *, imu_time_offset_s=0.):
            state.config = intrinsics['fx'], imu_time_offset_s

        gyro = state.packets
        body_gyro = state.body

        def reset_camera_gyro(self):
            self.gyro.clear()

        def process(self, color, depth, stamp, *, capture_stamp, imu_stamp):
            state.checkpoint('stabilize')
            state.seen.append((capture_stamp, imu_stamp, depth is not None))
            return type(color)(b'stable')

    def encode(ext, image, opts):
        if image.tobytes() == b'stable':
            state.checkpoint('encode')
        return True, image

    monkeypatch.setitem(sys.modules, 'camera_stabilization', NS(CameraStabilizer=Stabilizer))
    monkeypatch.setattr(sys.modules['cv2'], 'imencode', encode)
    return device, state


def test_default_preview_is_silent(preview, capsys):
    device, state = preview
    state.sync, state.frame_limit = True, 6
    device._camera_subprocess('robot')
    assert len(state.starts) == 1 and state.stopped
    assert state.streams == [('color', 640, 480, 'bgr8', 30), ('depth', 640, 480, 'z16', 30)]
    assert len(state.raw_seen) == 6
    assert all(len(state.published['/robot/camera/'+s]) == 6 for s in ('color', 'depth'))
    assert not state.gyro and not state.seen and not state.published['/robot/camera/preview']
    assert 'STABILIZATION' not in capsys.readouterr().out


def test_missing_rgb_does_not_spam_waiting_status(preview, monkeypatch, capsys):
    device, state = preview
    state.sync, state.frame_limit, state.raw.color = True, 6, None
    monkeypatch.setattr(device.time, 'monotonic', lambda: float(state.iterations))
    device._camera_subprocess('robot', True)
    assert len(state.published['/robot/camera/depth']) == 6
    assert capsys.readouterr().out.count('STABILIZATION') == 1


def test_preview_switch_capture_time_and_raw_geometry(preview):
    device, state = preview
    state.frame_limit = 4
    state.sync = True
    state.on_spin = lambda node: node.subscriptions['/robot/camera/stabilize'](NS(data=state.iterations in (1, 3)))
    state.before_frame = lambda: setattr(state, 'depth_ms', 995.+33*state.iterations)
    device._camera_subprocess('robot', False, imu_time_offset_s=.01)
    color, depth, images = (state.published['/robot/camera/'+s] for s in ('color', 'depth', 'preview'))
    assert len(state.starts) == 1 and state.stopped
    assert [bytes(m.data) for m in images] == [b'stable']*2
    assert [bytes(m.data) for m in color] == [b'BGR']*4
    assert all(zlib.decompress(m.data) == state.raw.depth for m in depth)
    assert len(state.raw_seen) == 4 and state.config == (600., .01) and state.packets == [2, 4]
    assert all(abs(rgb-imu-.008) < 1e-9 for rgb, imu, _ in state.seen)
    assert [p.header.stamp for p in images] == [c.header.stamp for c in color[1::2]]
    for c, d in zip(color, depth):
        assert c.header.stamp.nanosec-d.header.stamp.nanosec == 5_000_000
        assert c.header.frame_id == d.header.frame_id == 'robot_rgb_optical'
    assert images[1].header.frame_id == 'robot_rgb_optical_stabilized'


def test_preview_receives_body_rates_when_motion_module_missing(preview, monkeypatch):
    from camera_specs import build_static_body_mount
    device, state = preview
    monkeypatch.setitem(sys.modules, 'camera_motion', camera_motion)
    state.sync, state.frame_limit = True, 3

    def on_spin(node):
        if state.iterations == 1:
            node.subscriptions['/robot/state/imu'](NS(data=(
                '{"stamp_ns":2050000000,"timestamp_source":"read_completion",'
                '"quaternion":[0,0,0,1],"angular_vel":[0,0,1]}')))

    state.on_spin = on_spin
    mount = build_static_body_mount('robot')['matrix']
    device._camera_subprocess('robot', True, body_from_camera=mount)
    assert not state.packets and len(state.body) == 1
    assert '/robot/state/imu' not in state.node.subscriptions
    assert abs(state.body[0][0]-1.05) < 1e-9
    assert state.body[0][1].tolist() == mount[2][:3]
    assert state.seen[1] == (1.066, 1.066, True)
    assert len(state.raw_seen) == len(state.published['/robot/camera/preview']) == 3


@pytest.mark.parametrize('stage,fail', [
    (stage, fail) for stage in ('stabilize', 'encode', 'publish') for fail in (False, True)])
def test_slow_or_failed_preview_does_not_block_rgb_depth_or_odometry(preview, stage, fail, capsys):
    device, state = preview
    entered, release, captured = Event(), Event(), Event()
    state.frame_limit = 3

    def checkpoint(where):
        if where == stage:
            entered.set()
            if fail:
                raise RuntimeError('preview fault')
            assert release.wait(4)

    def before_frame():
        if state.iterations == 2:
            assert entered.wait(2)
        if state.iterations == 4:
            captured.set()
            assert release.wait(4)

    state.checkpoint, state.before_frame = checkpoint, before_frame
    thread = Thread(target=device._camera_subprocess, args=('robot', True), daemon=True)
    thread.start()
    try:
        assert entered.wait(2) and captured.wait(2)
        assert len(state.raw_seen) == 3
        assert all(len(state.published['/robot/camera/'+s]) == 3 for s in ('color', 'depth'))
    finally:
        release.set()
        thread.join(2)
    assert state.stopped and state.destroyed and not thread.is_alive()
    assert state.node.threads and all(origin == 'capture' for origin, _ in state.node.threads)
    if fail:
        assert not state.published['/robot/camera/preview']
        assert 'preview fault' in capsys.readouterr().out


def test_video_closes_even_if_preview_publication_is_blocked(preview):
    device, state = preview
    entered, release, closed = Event(), Event(), Event()

    def checkpoint(stage):
        if stage == 'publish':
            entered.set()
            release.wait(4)
        elif stage == 'gyro' and not state.gyro[-1]:
            closed.set()

    state.checkpoint = checkpoint
    state.before_frame = lambda: entered.wait(2) if state.iterations == 2 else None
    try:
        device._camera_subprocess('robot', True)
        # Shutdown has already destroyed ROS; the final gyro stop is serviced
        # after the blocked worker unblocks, so it cannot happen here.
        assert entered.is_set() and state.stopped and not closed.is_set()
    finally:
        release.set()
    assert closed.wait(2) and state.gyro == [True, False]


def test_preview_rejects_duplicate_rgb_and_falls_back_on_bad_depth(preview):
    device, state = preview
    state.sync, state.frame_limit = True, 7

    def before_frame():
        i = min(state.iterations-1, 6)
        state.color_ms = [1000., 1000., 1066., 1099., 1132., 1165., 1198.][i]
        # Aligned depth can still lead or lag RGB. Only preview rejects skew > 20 ms.
        state.depth_ms = [995., 1028., float('nan'), 1079., 1111., 1186., 1218.][i]

    state.before_frame = before_frame
    device._camera_subprocess('robot', True)
    assert [d for _, _, d in state.seen] == [True, False, True, False, False, True]
    assert len(state.raw_seen) == 7
    assert all(len(state.published['/robot/camera/'+s]) == 6 for s in ('color', 'depth', 'preview'))


def test_preview_config_and_geometry(capture):
    device, _ = capture
    plugin = device.CameraPlugin({}, 'robot', NS(add_node=lambda node: None))
    tools = {tool['name']: tool for tool in plugin.get_tools()}
    assert plugin.dispatch('config', {'_tool_name': 'camera_preview'})['state'] == 'configured'
    assert plugin.dispatch('config', {'_tool_name': 'camera_preview', 'stabilize': True})['state'] == 'error'
    assert tools['camera']['configSchema']['properties']['stabilize']['default'] is False
    assert 'configSchema' not in tools['camera_preview'] and 'configSchema' not in tools['depth']
    for enabled in (True, False):
        assert plugin.dispatch('config', {'stabilize': enabled})['state'] == 'configured'
        assert plugin._frame_node.published[-1].data is enabled
        for name in ('camera', 'depth', 'camera_preview'):
            info = plugin.dispatch('info', {'_tool_name': name})
            if name != 'depth':
                assert info['stabilization']['mode'] == ('waiting' if enabled else 'off')
            assert info['topic_out'] == tools[name]['topic_out']
            vendor = info['camera_info'][0]['vendor']
            assert ('body_mount' in vendor) == (name != 'camera_preview')
            assert vendor['timestamp_semantics'] == 'source_capture_mapped'
    assert plugin.dispatch('config', {'stabilize': 'false'})['state'] == 'error'


@pytest.mark.parametrize('options', [{'typo': 0}, {'imu_time_offset_s': float('nan')}, [], {'imu_time_offset_s': 2}])
def test_invalid_preview_options_are_reported_at_startup(capture, capsys, options):
    device, _ = capture
    plugin = device.CameraPlugin({'stabilization': options}, 'robot', NS(add_node=lambda node: None))
    assert 'invalid camera.stabilization' in capsys.readouterr().out
    assert plugin._imu_time_offset_s == 0.


@pytest.mark.parametrize('rate', [None, '5', '0', '-5', 'nan', 'inf', 'not-a-number', ''])
def test_raw_rate_and_shared_pipeline(capture, monkeypatch, rate):
    device, state = capture
    if rate is not None:
        monkeypatch.setenv('BUMI_VISUAL_ODOMETRY_MAX_FPS', rate)
    device._camera_subprocess('robot')
    state.raw_factory.assert_called_once()
    args, kwargs = state.raw_factory.call_args
    assert args[1] == 'robot' and kwargs == {'min_interval_s': .2 if rate == '5' else .1}
    assert state.raw_seen == [(state.source, state.registered)]
    assert state.stopped and all(state.published['/robot/camera/'+s] for s in ('color', 'depth'))


@pytest.mark.parametrize('frames', [2, 250])
def test_raw_publish_failures_are_sampled_and_never_stop_media(capture, capsys, frames):
    device, state = capture
    state.frame_limit = frames
    publish = state.raw_factory.return_value.publish = Mock(side_effect=RuntimeError('raw branch exploded'))
    device._camera_subprocess('robot')
    assert state.stopped and publish.call_count == frames
    assert all(len(state.published['/robot/camera/'+s]) == frames for s in ('color', 'depth'))
    output = capsys.readouterr().out
    records = [1] if frames == 2 else [1, 100, 200]
    assert output.count('raw RGB-D publish failed') == len(records)
    assert all(f'failure #{n}): raw branch exploded' in output for n in records)


@pytest.mark.parametrize('case', ['disabled', 'missing', 'construction'])
def test_optional_raw_branch_cannot_stop_media(capture, monkeypatch, capsys, case):
    device, state = capture
    if case == 'disabled':
        monkeypatch.delenv('BUMI_VISUAL_ODOMETRY')
    elif case == 'missing':
        monkeypatch.setitem(sys.modules, 'visual_inputs', None)
    else:
        state.raw_factory.side_effect = RuntimeError('no ROS camera messages')
    device._camera_subprocess('robot')
    assert state.stopped and state.published['/robot/camera/color']
    if case == 'disabled':
        state.raw_factory.assert_not_called()
    else:
        assert 'raw RGB-D branch unavailable' in capsys.readouterr().out


@pytest.mark.parametrize('initial', [True, False])
def test_latched_raw_control_is_independent_of_media(capture, initial):
    device, state = capture
    topic = '/robot/odometry_input/raw_enabled'
    state.raw_factory.return_value.enabled = initial
    state.frame_limit = 3

    def toggle(node):
        if state.iterations == 1:
            node.subscriptions[topic](NS(data=not initial))

    state.on_spin = toggle
    device._camera_subprocess('robot')
    assert state.spin_calls == 7 and len(state.raw_seen) == (1 if initial else 2)
    assert all(len(state.published['/robot/camera/'+s]) == 3 for s in ('color', 'depth'))
    assert state.node.subscription_qos[topic].durability == 'transient_local'
