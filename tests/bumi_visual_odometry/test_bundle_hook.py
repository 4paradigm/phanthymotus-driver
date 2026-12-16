"""The bundle camera subprocess owns the one RealSense pipeline.

The optional raw RGB-D branch for the visual odometry card has to share that
pipeline and must never be able to stop JPEG/Z16 media production. Only the
hardware, codec, ROS and child-process boundaries are replaced here.
"""
from array import array
import json
import importlib.util
import sys
import zlib
from pathlib import Path
from threading import Event, Thread
from types import SimpleNamespace as NS

import pytest

BUMI = Path(__file__).resolve().parents[2]/'noetix/bumi'


class _PreviewStabilizer:
    def add_camera_imu(self, samples):
        pass

    def reset_imu(self):
        pass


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
    state = NS(iterations=0, frame_limit=1, published={}, stopped=False,
               aligned=False, streams=[], alignment=[], spin_calls=0,
               starts=0, stops=0, motion_samples=[], motion_reset=False,
               imu_reset=False, exposure_known=True, exposure_offset_s=0.,
               wait_preview=True, ros_lifecycle=[])
    # Simulate a 30 Hz camera independently of the host running these tests.
    monkeypatch.setattr(device.time, 'time_ns', lambda: getattr(
        state, 'received_ns', 1_000_000_002 + state.iterations*1_000_000_000//30))
    raw = state.raw = NS(color=b'BGR', depth=b'\x01\x00\x02\x00')

    class PreviewWorker(device._CameraPreviewWorker):
        def __init__(self, *args, **kwargs):
            super().__init__(*args, **kwargs)
            state.preview_worker = self

        def submit(self, *args, **kwargs):
            result = super().submit(*args, **kwargs)
            if state.wait_preview:
                # Keep per-frame assertions deterministic while exercising the
                # real worker, including failures that produce no preview.
                with self._condition:
                    assert self._condition.wait_for(
                        lambda: not self._busy and self._pending is None, timeout=2), (
                            'preview worker did not finish the simulated frame')
            return result

    monkeypatch.setattr(device, '_CameraPreviewWorker', PreviewWorker)

    class Pixels:
        def __init__(self, data):
            self._data = data

        def tobytes(self):
            return self._data

    class Frame:
        def __init__(self, data, depth=False):
            self.data = data
            self.depth = depth

        def get_data(self):
            return self.data

        def get_timestamp(self):
            if self.depth and hasattr(state, 'depth_ms'):
                return state.depth_ms
            return getattr(state, 'source_ms', 1000.+state.iterations*1000/30)

        def get_frame_timestamp_domain(self):
            return getattr(state, 'source_domain', 'hardware_clock')

    class Frames:
        def get_color_frame(self):
            assert state.aligned
            return Frame(raw.color) if raw.color is not None else None

        def get_depth_frame(self):
            assert state.aligned
            return Frame(raw.depth, depth=True)

    class Pipeline:
        def start(self, config):
            state.starts += 1

        def get_active_profile(self):
            intr = NS(width=640, height=480, fx=600., fy=601., ppx=320., ppy=240.,
                      model='distortion.brown_conrady', coeffs=[0.]*5)
            return NS(get_stream=lambda stream: NS(
                as_video_stream_profile=lambda: NS(intrinsics=intr)))

        def wait_for_frames(self, timeout_ms):
            state.iterations += 1
            if getattr(state, 'before_frame', None):
                state.before_frame()
            if state.iterations > state.frame_limit:
                raise RuntimeError('test loop finished')
            return Frames()

        def stop(self):
            state.stopped = True
            state.stops += 1

    class RealSenseCapture:
        def __init__(self, rs):
            self.rs = rs
            self.pipeline = rs.pipeline()
            self.gyro_enabled = getattr(state, 'gyro_enabled', True)
            self.motion_status = {'imu_source': 'd435i' if self.gyro_enabled else 'none'}
            self.visual_stamp = None
            state.capture = self

        def start(self):
            config = self.rs.config()
            config.enable_stream(self.rs.stream.color, 640, 480, self.rs.format.bgr8, 30)
            config.enable_stream(self.rs.stream.depth, 640, 480, self.rs.format.z16, 30)
            self.pipeline.start(config)

        def wait_for_frames(self, timeout_ms):
            return self.pipeline.wait_for_frames(timeout_ms)

        def motion_for(self, color_frame):
            assert color_frame is not None
            self.visual_stamp = (color_frame.get_timestamp()/1000
                                 if getattr(state, 'valid_capture_stamp', True) else None)
            stamp = (self.visual_stamp + state.exposure_offset_s
                     if self.visual_stamp is not None and state.exposure_known else self.visual_stamp)
            self.motion_status.update(
                imu_reset=state.imu_reset,
                imu_capture='ready' if state.exposure_known else 'exposure_time_unknown')
            return stamp, list(state.motion_samples), state.motion_reset

        def stop(self):
            self.pipeline.stop()

    def align(target):
        state.alignment.append(target)

        def process(frames):
            state.aligned = True
            return frames
        return NS(process=process)

    monkeypatch.setitem(sys.modules, 'pyrealsense2', NS(
        pipeline=Pipeline,
        config=lambda: NS(enable_stream=lambda *args: state.streams.append(args)),
        stream=NS(color='color', depth='depth'),
        format=NS(bgr8='bgr8', z16='z16'), align=align))
    monkeypatch.setitem(sys.modules, 'camera_motion', NS(RealSenseCapture=RealSenseCapture))
    monkeypatch.setitem(sys.modules, 'numpy', NS(asanyarray=lambda data: Pixels(data)))
    monkeypatch.setitem(sys.modules, 'turbojpeg', None)
    monkeypatch.setitem(sys.modules, 'cv2', NS(
        IMWRITE_JPEG_QUALITY=1,
        imencode=lambda *args: (True, NS(tobytes=lambda: b'JPEG'))))

    import common.logsafe
    monkeypatch.setattr(common.logsafe, 'install', lambda **kwargs: None)

    class Message:
        def __init__(self):
            self.header = NS(stamp=NS(sec=0, nanosec=0))
            self.data = b''
            self.format = ''

    class Bool:
        def __init__(self, data=False):
            self.data = data

    messages = sys.modules['sensor_msgs.msg']
    monkeypatch.setattr(messages, 'CompressedImage', Message)
    monkeypatch.setattr(messages, 'Image', Message)
    sys.modules['std_msgs.msg'].Bool = Bool
    qos = sys.modules['rclpy.qos']
    qos.ReliabilityPolicy.RELIABLE = 'reliable'
    qos.DurabilityPolicy.TRANSIENT_LOCAL = 'transient_local'
    qos.QoSProfile = lambda **kwargs: NS(**kwargs)

    class Node:
        def __init__(self, name):
            state.node = self
            self.subscriptions = {}
            self.destroyed = False

        def create_publisher(self, cls, topic, qos):
            state.published[topic] = []

            def publish(message):
                assert not self.destroyed, 'published after ROS node destruction'
                state.published[topic].append(message)
                if getattr(state, 'on_publish', None):
                    state.on_publish(topic, message)
            return NS(publish=publish)

        def destroy_node(self):
            assert not self.destroyed, 'ROS node destroyed twice'
            self.destroyed = True
            state.ros_lifecycle.append('destroy_node')

        def create_subscription(self, cls, topic, callback, qos):
            self.subscriptions[topic] = callback
            self.subscription_qos = getattr(self, 'subscription_qos', {})
            self.subscription_qos[topic] = qos
            return NS()

    monkeypatch.setattr(sys.modules['rclpy.node'], 'Node', Node)
    rclpy = sys.modules['rclpy']
    rclpy.init = lambda: None
    rclpy.shutdown = lambda: state.ros_lifecycle.append('shutdown')

    def spin_once(node, timeout_sec=0):
        state.spin_calls += 1
        hook = getattr(state, 'on_spin' if state.spin_calls % 2 == 1 else 'after_spin', None)
        if hook:
            hook(node)

    rclpy.spin_once = spin_once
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


def _stamps(state, stream):
    return [msg.header.stamp.sec*10**9 + msg.header.stamp.nanosec
            for msg in state.published['/robot/camera/' + stream]]


def test_depth_preserves_capture_skew_and_preview_inherits_color_stamp(capture, monkeypatch):
    device, state = capture
    monkeypatch.delenv('BUMI_VISUAL_ODOMETRY', raising=False)
    state.source_ms, state.depth_ms = 1000., 995.
    state.received_ns = 5_000_000_002
    # Time spent publishing the RGB frame must not affect the depth stamp.
    def delay(*args):
        state.received_ns += 12_000_000

    state.on_publish = delay
    device._camera_subprocess('robot')
    color = state.published['/robot/camera/color'][0]
    depth = state.published['/robot/camera/depth'][0]
    assert _stamps(state, 'color') == _stamps(state, 'preview') == [5_000_000_002]
    assert _stamps(state, 'depth') == [4_995_000_002]
    assert color.header.frame_id == depth.header.frame_id == 'robot_rgb_optical'


@pytest.mark.parametrize('initial', [False, True])
def test_camera_switch_only_warps_preview_and_keeps_geometry_inputs_raw(capture, monkeypatch, initial):
    device, state = capture
    monkeypatch.setenv('BUMI_VISUAL_ODOMETRY', '1')
    state.frame_limit = 4
    created, processed, raw_seen = [], [], []

    class CameraStabilizer(_PreviewStabilizer):
        def __init__(self, *args, **kwargs):
            created.append(self)
            self.status = {'mode': 'rgbd'}

        def process(self, color, depth, stamp, *, capture_stamp=None, imu_stamp=None):
            processed.append((color.tobytes(), depth.tobytes()))
            return type(color)(b'STABLE_BGR')

    class RawCameraPublisher:
        enabled = True

        def __init__(self, *args, **kwargs):
            pass

        def publish(self, source, aligned):
            raw_seen.append((source.get_color_frame().get_data(), aligned.get_depth_frame().get_data()))

    def on_spin(node):
        if state.iterations in (1, 2, 3):
            node.subscriptions['/robot/camera/stabilize'](NS(data=state.iterations != 2))

    state.on_spin = on_spin
    monkeypatch.setitem(sys.modules, 'camera_stabilization', NS(CameraStabilizer=CameraStabilizer))
    monkeypatch.setitem(sys.modules, 'visual_inputs', NS(RawCameraPublisher=RawCameraPublisher))
    monkeypatch.setattr(sys.modules['cv2'], 'imencode',
                        lambda ext, color, opts: (True, NS(tobytes=color.tobytes)))
    device._camera_subprocess('robot', initial)
    color, depth = state.published['/robot/camera/color'], state.published['/robot/camera/depth']
    preview = state.published['/robot/camera/preview']
    assert len(created) == 2 and len(processed) == 2 + initial
    assert [bytes(msg.data) for msg in color] == [b'BGR'] * 4
    assert [zlib.decompress(msg.data) for msg in depth] == [b'\x01\x00\x02\x00'] * 4
    assert [bytes(msg.data) for msg in preview] == [
        b'STABLE_BGR' if initial else b'BGR', b'STABLE_BGR', b'BGR', b'STABLE_BGR']
    assert raw_seen == [(b'BGR', b'\x01\x00\x02\x00')] * 4
    assert [msg.header.frame_id for msg in color + depth] == ['robot_rgb_optical'] * 8
    assert preview[1].header.frame_id == 'robot_rgb_optical_stabilized'
    assert all(c.header.stamp == d.header.stamp == p.header.stamp
               for c, d, p in zip(color, depth, preview))
    assert state.node.subscription_qos['/robot/camera/stabilize'].durability == 'transient_local'
    assert state.starts == state.stops == 1
    assert '/robot/state/imu' not in state.node.subscriptions


@pytest.mark.parametrize('initial', [False, True])
@pytest.mark.parametrize('runtime_intrinsics', [False, True])
def test_preview_card_keeps_camera_and_depth_geometry_unchanged(capture, initial, runtime_intrinsics):
    device, _ = capture
    plugin = device.CameraPlugin({'stabilize': initial}, 'robot', NS(add_node=lambda node: None))
    if runtime_intrinsics:
        intr = dict(width=640, height=480, fx=600., fy=601., ppx=320., ppy=240.,
                    coeffs=[0.] * 5, model='none')
        plugin._intrinsics = {'color': intr, 'depth': intr}
    from common.camera_info import for_topic, parse
    tools = {tool['name']: tool for tool in plugin.get_tools()}
    assert tools['camera']['configSchema']['properties']['stabilize']['default'] is False
    assert 'configSchema' not in tools['depth'] and 'configSchema' not in tools['camera_preview']
    raw_outputs = {
        'camera': [{'topic': '/robot/camera/color', 'format': 'image/jpeg'}],
        'depth': [{'topic': '/robot/camera/depth', 'format': 'image/depth-zlib'}],
    }
    before = {name: plugin.dispatch('info', {'_tool_name': name}) for name in raw_outputs}
    preview_output = [{'topic': '/robot/camera/preview', 'format': 'image/jpeg'}]
    assert tools['camera_preview']['topic_out'] == preview_output
    preview_before = plugin.dispatch('info', {'_tool_name': 'camera_preview'})['camera_info']
    assert len(preview_before) == 1
    declaration = for_topic(preview_before, preview_output[0]['topic'])
    assert declaration is not None
    assert declaration.id == 'noetix/bumi/camera_color/stabilized'
    assert declaration.id != parse(before['depth']['camera_info'][0]).id
    assert declaration.format == 'image/jpeg'
    assert (declaration.width, declaration.height) == (640, 480)
    assert not declaration.known
    assert declaration.source == declaration.distortion_model == 'unknown'
    assert declaration.K is declaration.D is None
    assert declaration.half_fov_rad is declaration.half_fov_v_rad is None
    assert 'frame_id' not in declaration.vendor and 'body_mount' not in declaration.vendor
    assert declaration.vendor['timestamp_semantics'] == 'source_capture_mapped'
    for info in before.values():
        vendor = info['camera_info'][0]['vendor']
        assert vendor['frame_id'] == vendor['body_mount']['child_frame'] == 'robot_rgb_optical'
        assert vendor['clock_reference'] == declaration.vendor['clock_reference']
    for enabled in (True, False):
        assert plugin.dispatch('config', {'_tool_name': 'camera', 'stabilize': enabled}) == {
            'state': 'configured', 'stabilize': enabled}
        assert plugin._frame_node.published[-1].data is enabled
        for name, outputs in raw_outputs.items():
            info = plugin.dispatch('info', {'_tool_name': name})
            assert info['camera_info'] == before[name]['camera_info']
            assert info['topic_out'] == tools[name]['topic_out'] == outputs
            assert len(info['camera_info']) == 1
            declaration = parse(info['camera_info'][0])
            assert declaration.known and declaration.id == 'noetix/bumi/camera_color'
            assert declaration.topic == outputs[0]['topic']
        preview = plugin.dispatch('info', {'_tool_name': 'camera_preview'})
        assert preview['topic_out'] == preview_output
        assert preview['stabilize'] is enabled
        assert preview['camera_info'] == preview_before
    assert plugin.dispatch('config', {'stabilize': 'false'})['state'] == 'error'
    assert plugin._stabilize is False
    assert plugin.dispatch('config', {'_tool_name': 'depth', 'stabilize': True}) is None


def test_preview_failures_do_not_stop_raw_rgbd_or_odometry(capture, monkeypatch, capsys):
    device, state = capture
    monkeypatch.setenv('BUMI_VISUAL_ODOMETRY', '1')
    state.frame_limit = 3
    seen = []

    class CameraStabilizer(_PreviewStabilizer):
        def __init__(self, *args, **kwargs):
            pass

        def process(self, *args, **kwargs):
            raise RuntimeError('preview failed')

    monkeypatch.setitem(sys.modules, 'camera_stabilization', NS(CameraStabilizer=CameraStabilizer))
    monkeypatch.setitem(sys.modules, 'visual_inputs', NS(RawCameraPublisher=lambda *a, **kw:
                        NS(enabled=True, publish=lambda *frames: seen.append(frames))))
    device._camera_subprocess('robot', True)
    assert len(state.published['/robot/camera/color']) == len(state.published['/robot/camera/depth']) == 3
    assert len(seen) == 3
    assert state.published['/robot/camera/preview'] == []
    assert capsys.readouterr().out.count('preview failed (failure #') == 1


@pytest.mark.parametrize('blocked_stage', ['stabilization', 'jpeg_encode'])
def test_slow_preview_does_not_block_later_rgb_depth_or_odometry_frames(capture, monkeypatch, blocked_stage):
    device, state = capture
    monkeypatch.setenv('BUMI_VISUAL_ODOMETRY', '1')
    state.frame_limit = 3
    state.wait_preview = False
    entered, release, later_frames = Event(), Event(), Event()
    raw_seen, errors = [], []

    def block_preview():
        entered.set()
        if not release.wait(5):
            raise RuntimeError('test did not release preview processing')

    class CameraStabilizer(_PreviewStabilizer):
        def __init__(self, *args, **kwargs):
            self.status = {'mode': 'rgbd'}

        def process(self, color, *args, **kwargs):
            if blocked_stage == 'stabilization':
                block_preview()
                return color
            return type(color)(b'STABLE_BGR')

    def encode(ext, color, opts):
        if color.tobytes() == b'STABLE_BGR':
            block_preview()
        return True, NS(tobytes=lambda: b'JPEG')

    class RawCameraPublisher:
        enabled = True

        def __init__(self, *args, **kwargs):
            pass

        def publish(self, source, aligned):
            raw_seen.append((source, aligned))
            if (len(raw_seen) >= 3
                    and len(state.published['/robot/camera/color']) >= 3
                    and len(state.published['/robot/camera/depth']) >= 3):
                later_frames.set()

    def before_frame():
        if state.iterations == 2:
            # Ensure the first preview is actively blocked before more capture.
            assert entered.wait(1), 'the preview worker never started'

    def run_capture():
        try:
            device._camera_subprocess('robot', True)
        except BaseException as exc:
            errors.append(exc)

    state.before_frame = before_frame
    monkeypatch.setitem(sys.modules, 'camera_stabilization', NS(CameraStabilizer=CameraStabilizer))
    monkeypatch.setitem(sys.modules, 'visual_inputs', NS(RawCameraPublisher=RawCameraPublisher))
    monkeypatch.setattr(sys.modules['cv2'], 'imencode', encode)
    capture_thread = Thread(target=run_capture, daemon=True)
    capture_thread.start()
    try:
        assert entered.wait(1), f'preview {blocked_stage} did not begin'
        assert later_frames.wait(1), 'slow preview blocked subsequent RGB-D/VOP frames'
        assert not release.is_set()
        assert len(raw_seen) == 3
        assert len(state.published['/robot/camera/color']) == 3
        assert len(state.published['/robot/camera/depth']) == 3
    finally:
        release.set()
        capture_thread.join(2)
    assert not capture_thread.is_alive()
    assert errors == []
    assert state.starts == state.stops == 1


def test_completed_preview_publishes_while_next_capture_is_blocked(capture, monkeypatch):
    device, state = capture
    state.wait_preview = False
    processing, release_processing, capture_waiting, release_capture, published = (
        Event() for _ in range(5))
    errors = []

    class CameraStabilizer(_PreviewStabilizer):
        def __init__(self, *args, **kwargs):
            self.status = {'mode': 'rgbd'}

        def process(self, color, *args, **kwargs):
            processing.set()
            assert release_processing.wait(3), 'test did not release processing'
            return color

    def before_frame():
        if state.iterations == 2:
            capture_waiting.set()
            assert release_capture.wait(3), 'test did not release capture'

    def on_publish(topic, message):
        if topic.endswith('/camera/preview'):
            published.set()

    def run_capture():
        try:
            device._camera_subprocess('robot', True)
        except BaseException as exc:
            errors.append(exc)

    state.before_frame, state.on_publish = before_frame, on_publish
    monkeypatch.setitem(sys.modules, 'camera_stabilization', NS(CameraStabilizer=CameraStabilizer))
    thread = Thread(target=run_capture, daemon=True)
    thread.start()
    try:
        assert processing.wait(1) and capture_waiting.wait(1)
        assert state.published['/robot/camera/preview'] == []
        release_processing.set()
        assert published.wait(1), 'completed preview waited for another capture'
        assert not release_capture.is_set()
        assert len(state.published['/robot/camera/color']) == 1
        assert len(state.published['/robot/camera/depth']) == 1
    finally:
        release_processing.set()
        release_capture.set()
        thread.join(2)
    assert not thread.is_alive() and errors == []
    assert state.ros_lifecycle == ['destroy_node', 'shutdown']


@pytest.mark.parametrize('stabilize', [False, True])
def test_slow_preview_publish_does_not_block_raw_rgbd_or_odometry(capture, monkeypatch, stabilize):
    device, state = capture
    monkeypatch.setenv('BUMI_VISUAL_ODOMETRY', '1')
    state.frame_limit, state.wait_preview = 3, False
    entered, release, later_frames = Event(), Event(), Event()
    raw_seen, errors = [], []
    node_class = sys.modules['rclpy.node'].Node
    create_publisher = node_class.create_publisher

    def publisher(self, cls, topic, qos):
        result = create_publisher(self, cls, topic, qos)
        if topic.endswith('/camera/preview'):
            def slow_publish(message):
                entered.set()
                assert release.wait(3), 'test did not release publication'
                result.publish(message)
            return NS(publish=slow_publish)
        return result

    class CameraStabilizer(_PreviewStabilizer):
        def __init__(self, *args, **kwargs):
            self.status = {'mode': 'rgbd'}

        def process(self, color, *args, **kwargs):
            return color

    def raw_publish(*frames):
        raw_seen.append(frames)
        if len(raw_seen) == 3:
            later_frames.set()

    def before_frame():
        if state.iterations == 2:
            assert entered.wait(1), 'preview publish never began'
        if state.iterations == 4:
            assert release.wait(3), 'test did not release capture'

    def run_capture():
        try:
            device._camera_subprocess('robot', stabilize)
        except BaseException as exc:
            errors.append(exc)

    state.before_frame = before_frame
    monkeypatch.setattr(node_class, 'create_publisher', publisher)
    monkeypatch.setitem(sys.modules, 'camera_stabilization', NS(CameraStabilizer=CameraStabilizer))
    monkeypatch.setitem(sys.modules, 'visual_inputs', NS(RawCameraPublisher=lambda *a, **kw:
                        NS(enabled=True, publish=raw_publish)))
    thread = Thread(target=run_capture, daemon=True)
    thread.start()
    try:
        assert entered.wait(1)
        assert later_frames.wait(1), 'preview DDS publish blocked raw RGB-D/VOP'
        assert not release.is_set()
        assert len(state.published['/robot/camera/color']) == 3
        assert len(state.published['/robot/camera/depth']) == 3
        assert not state.node.destroyed
    finally:
        release.set()
        thread.join(2)
    assert not thread.is_alive() and errors == []
    assert state.ros_lifecycle == ['destroy_node', 'shutdown']


@pytest.mark.parametrize('stabilize', [False, True])
def test_preview_publish_failures_do_not_stop_raw_rgbd_or_odometry(capture, monkeypatch, capsys, stabilize):
    device, state = capture
    monkeypatch.setenv('BUMI_VISUAL_ODOMETRY', '1')
    state.frame_limit = 3
    attempts, raw_seen = [], []
    node_class = sys.modules['rclpy.node'].Node
    create_publisher = node_class.create_publisher

    def publisher(self, message_type, topic, qos):
        result = create_publisher(self, message_type, topic, qos)
        if topic.endswith('/camera/preview'):
            def fail(message):
                attempts.append(message)
                raise RuntimeError('preview publisher unavailable')
            return NS(publish=fail)
        return result

    class CameraStabilizer(_PreviewStabilizer):
        def __init__(self, *args, **kwargs):
            self.status = {'mode': 'rgbd'}

        def process(self, color, *args, **kwargs):
            return color

    monkeypatch.setattr(node_class, 'create_publisher', publisher)
    monkeypatch.setitem(sys.modules, 'camera_stabilization', NS(CameraStabilizer=CameraStabilizer))
    monkeypatch.setitem(sys.modules, 'visual_inputs', NS(RawCameraPublisher=lambda *args, **kwargs:
                        NS(enabled=True, publish=lambda *frames: raw_seen.append(frames))))
    device._camera_subprocess('robot', stabilize)
    assert len(attempts) == 3
    assert len(state.published['/robot/camera/color']) == 3
    assert len(state.published['/robot/camera/depth']) == 3
    assert len(raw_seen) == 3
    assert state.published['/robot/camera/preview'] == []
    output = capsys.readouterr().out
    assert output.count('preview failed (failure #') == 1
    assert 'preview publisher unavailable' in output
    assert state.starts == state.stops == 1


def test_missing_color_does_not_suppress_original_depth(capture):
    device, state = capture
    state.raw.color = None
    device._camera_subprocess('robot', True)
    assert len(state.published['/robot/camera/depth']) == 1
    assert state.published['/robot/camera/color'] == state.published['/robot/camera/preview'] == []


def test_camera_start_passes_configured_default_to_the_existing_child(capture, monkeypatch):
    device, _ = capture
    plugin = device.CameraPlugin({'stabilize': True}, 'robot', NS(add_node=lambda node: None))
    commands = []

    def popen(command, **kwargs):
        commands.append(command)
        return NS(stdout=[])

    monkeypatch.setattr(device.subprocess, 'Popen', popen)
    plugin.start()
    assert len(commands) == 1
    assert "_camera_subprocess('robot', stabilize=True," in commands[0][-1]
    assert "stabilization_config=json.loads('{}')" in commands[0][-1]


def test_camera_routes_d435i_optical_gyro_and_real_intrinsics(capture, monkeypatch, capsys):
    device, state = capture
    monkeypatch.delenv('BUMI_VISUAL_ODOMETRY', raising=False)
    created, received, processed, order = [], [], [], []
    state.frame_limit = 2
    calibration = dict(camera_to_body=[0, 0, 0, 1], imu_time_offset_s=0.01, imu_calibrated=True)

    class CameraStabilizer(_PreviewStabilizer):
        status = {'mode': 'rgbd_imu', 'imu_calibrated': True}

        def __init__(self, intr, **kwargs):
            created.append((intr, kwargs))

        def add_camera_imu(self, samples):
            received.append(samples)
            order.append('gyro')

        def add_imu(self, data):
            pytest.fail('the camera must not receive controller IMU samples')

        def process(self, color, depth, stamp, *, capture_stamp, imu_stamp=None):
            processed.append(capture_stamp)
            order.append('image')
            return color

    def before_frame():
        state.motion_samples = [
            dict(stamp_ns=1_000_000_000+state.iterations*10_000_000, angular_vel=[.1, -.2, .3])]

    state.before_frame = before_frame
    monkeypatch.setitem(sys.modules, 'camera_stabilization', NS(CameraStabilizer=CameraStabilizer))
    device._camera_subprocess('robot', True, calibration)
    assert created[0][0]['fx'] == 600. and created[0][0]['width'] == 640
    assert created[0][1] == calibration
    assert received == [[dict(stamp_ns=1_010_000_000, angular_vel=[.1, -.2, .3])],
                        [dict(stamp_ns=1_020_000_000, angular_vel=[.1, -.2, .3])]]
    assert order == ['gyro', 'image', 'gyro', 'image']
    assert '/robot/state/imu' not in state.node.subscriptions
    assert len(processed) == 2 and abs(processed[1]-processed[0]-1/30) < 1e-8
    assert '"mode": "rgbd_imu"' in capsys.readouterr().out


@pytest.mark.parametrize('gyro_enabled,valid_capture_stamp', [(False, False), (False, True), (True, False)])
def test_motion_unavailable_keeps_visual_preview_and_raw_media(
        capture, monkeypatch, capsys, gyro_enabled, valid_capture_stamp):
    device, state = capture
    state.gyro_enabled = gyro_enabled
    state.valid_capture_stamp = valid_capture_stamp
    state.frame_limit = 2
    received, processed = [], []

    class CameraStabilizer(_PreviewStabilizer):
        status = {'mode': 'rgb'}

        def __init__(self, *args, **kwargs):
            pass

        def add_camera_imu(self, samples):
            received.append(samples)

        def process(self, color, depth, stamp, *, capture_stamp, imu_stamp=None):
            processed.append((stamp, capture_stamp))
            return color

    monkeypatch.setitem(sys.modules, 'camera_stabilization', NS(CameraStabilizer=CameraStabilizer))
    device._camera_subprocess('robot', True)
    assert received == ([[], []] if gyro_enabled else [])
    assert len(processed) == 2
    if not valid_capture_stamp:
        assert all(arrived == stamp for arrived, stamp in processed)
    assert len(state.published['/robot/camera/color']) == 2
    assert len(state.published['/robot/camera/depth']) == 2
    assert len(state.published['/robot/camera/preview']) == 2
    source = 'd435i' if gyro_enabled else 'none'
    assert f'"imu_source": "{source}"' in capsys.readouterr().out
    assert state.starts == state.stops == 1


@pytest.mark.parametrize('config', [{'unknown_key': True}, ['bad'], {'imu_time_offset_s': float('nan')}])
def test_bad_stabilization_config_keeps_the_camera_running(capture, monkeypatch, capsys, config):
    device, state = capture
    monkeypatch.delenv('BUMI_VISUAL_ODOMETRY', raising=False)

    class CameraStabilizer(_PreviewStabilizer):
        status = {'mode': 'rgb'}

        def __init__(self, intr, **kwargs):
            if kwargs:
                raise ValueError('bad calibration')

        def process(self, color, depth, stamp, **kwargs):
            return color

    monkeypatch.setitem(sys.modules, 'camera_stabilization', NS(CameraStabilizer=CameraStabilizer))
    device._camera_subprocess('robot', True, config)
    assert len(state.published['/robot/camera/color']) == 1
    assert len(state.published['/robot/camera/depth']) == 1
    assert 'invalid stabilization config' in capsys.readouterr().out


@pytest.mark.parametrize('domain', ['hardware_clock', 'global_time'])
def test_stabilizer_uses_camera_intervals_despite_variable_delivery_delay(capture, monkeypatch, domain):
    device, state = capture
    monkeypatch.delenv('BUMI_VISUAL_ODOMETRY', raising=False)
    state.frame_limit = 4
    state.source_domain = domain
    processed, expected = [], []
    delays = [0., .015, .003, .02]

    class CameraStabilizer(_PreviewStabilizer):
        status = {'mode': 'rgb'}

        def __init__(self, *args, **kwargs):
            pass

        def process(self, color, depth, stamp, *, capture_stamp, imu_stamp=None):
            processed.append(capture_stamp)
            return color

    def before_frame():
        i = min(state.iterations-1, 3)
        state.source_ms = 1000.+i*1000/30
        state.received_ns = round((state.source_ms/1000+delays[i])*1e9)
        if state.iterations <= state.frame_limit:
            expected.append(int(state.source_ms*1e6))

    state.before_frame = before_frame
    monkeypatch.setitem(sys.modules, 'camera_stabilization', NS(CameraStabilizer=CameraStabilizer))
    device._camera_subprocess('robot', True)
    assert len(processed) == 4
    for i in range(1, 4):
        assert abs(processed[i]-processed[i-1]-1/30) < 2e-9
    assert _stamps(state, 'color') == _stamps(state, 'preview') == expected
    assert _stamps(state, 'depth') == expected


def test_camera_clock_reset_resumes_preview_after_reanchoring(capture, monkeypatch, capsys):
    device, state = capture
    monkeypatch.delenv('BUMI_VISUAL_ODOMETRY', raising=False)
    # Two valid captures, ten rejected after rollback, then two in the new epoch.
    state.frame_limit = 14
    created, processed = [], []

    class CameraStabilizer(_PreviewStabilizer):
        status = {'mode': 'rgb'}

        def __init__(self, *args, **kwargs):
            created.append(self)

        def process(self, color, depth, stamp, *, capture_stamp, imu_stamp=None):
            processed.append(capture_stamp)
            return color

    def before_frame():
        i = state.iterations-1
        state.source_ms = 1000.+33*i if i < 2 else 1.+33*(i-2)
        state.received_ns = 1_000_000_000+i*33_000_000
        state.motion_reset = i == 12  # First accepted RGB after rollback.

    state.before_frame = before_frame
    monkeypatch.setitem(sys.modules, 'camera_stabilization', NS(CameraStabilizer=CameraStabilizer))
    device._camera_subprocess('robot', True)
    assert len(created) == 2 and len(processed) == 4
    assert processed == [1., 1.033, .331, .364]
    expected = [1_000_000_000, 1_033_000_000, 1_396_000_000, 1_429_000_000]
    assert _stamps(state, 'color') == _stamps(state, 'preview') == _stamps(state, 'depth') == expected
    logs = capsys.readouterr().out
    assert logs.count('dropped color frame') == logs.count('dropped depth frame') == 1
    assert state.starts == state.stops == 1


@pytest.mark.parametrize('stabilize', [False, True])
def test_bad_color_or_depth_stamp_only_suppresses_dependent_outputs(capture, monkeypatch, stabilize):
    device, state = capture
    monkeypatch.setenv('BUMI_VISUAL_ODOMETRY', '1')
    state.frame_limit = 4
    raw_seen, previews = [], []

    class CameraStabilizer(_PreviewStabilizer):
        status = {'mode': 'rgb'}

        def __init__(self, *args, **kwargs):
            pass

        def process(self, color, depth, stamp, *, capture_stamp, imu_stamp):
            previews.append((capture_stamp, depth is not None))
            return color

    def before_frame():
        i = min(state.iterations-1, 3)
        state.received_ns = 2_000_000_000+i*33_000_000
        state.source_ms = [1000., 1000., 1066., 1099.][i]
        state.depth_ms = [995., 1028., float('nan'), 1094.][i]

    state.before_frame = before_frame
    monkeypatch.setitem(sys.modules, 'camera_stabilization', NS(CameraStabilizer=CameraStabilizer))
    monkeypatch.setitem(sys.modules, 'visual_inputs', NS(RawCameraPublisher=lambda *args, **kwargs:
                        NS(enabled=True, publish=lambda *frames: raw_seen.append(frames))))
    device._camera_subprocess('robot', stabilize)
    assert _stamps(state, 'color') == _stamps(state, 'preview') == [
        2_000_000_000, 2_066_000_000, 2_099_000_000]
    assert _stamps(state, 'depth') == [1_995_000_000, 2_028_000_000, 2_094_000_000]
    assert previews == ([(1., True), (1.066, False), (1.099, True)] if stabilize else [])
    assert len(raw_seen) == 4  # The odometry publisher applies its own clock checks.


def test_exposure_dropouts_reset_only_imu_and_keep_visual_time_and_raw_media(capture, monkeypatch):
    device, state = capture
    monkeypatch.setenv('BUMI_VISUAL_ODOMETRY', '1')
    state.frame_limit = 5
    state.exposure_offset_s = -.08
    created, processed, order, raw_seen = [], [], [], []

    class CameraStabilizer(_PreviewStabilizer):
        status = {'mode': 'rgbd'}

        def __init__(self, *args, **kwargs):
            created.append(self)

        def reset_imu(self):
            order.append((state.iterations, 'reset_imu', self))

        def add_camera_imu(self, samples):
            order.append((state.iterations, 'gyro', self))

        def process(self, color, depth, stamp, *, capture_stamp, imu_stamp):
            order.append((state.iterations, 'image', self))
            processed.append((capture_stamp, imu_stamp))
            return type(color)(b'STABLE_BGR')

    class RawCameraPublisher:
        enabled = True

        def __init__(self, *args, **kwargs):
            pass

        def publish(self, source, aligned):
            raw_seen.append((source.get_color_frame().get_data(), aligned.get_depth_frame().get_data()))

    def before_frame():
        i = min(state.iterations-1, state.frame_limit-1)
        state.source_ms = 1000.+33*i
        state.exposure_known = i != 2
        state.imu_reset = i in (0, 2, 3)
        state.motion_samples = ([dict(stamp_ns=round((state.source_ms/1000-.08)*1e9),
                                      angular_vel=[.1, -.2, .3])]
                                if state.exposure_known else [])

    state.before_frame = before_frame
    monkeypatch.setitem(sys.modules, 'camera_stabilization', NS(CameraStabilizer=CameraStabilizer))
    monkeypatch.setitem(sys.modules, 'visual_inputs', NS(RawCameraPublisher=RawCameraPublisher))
    monkeypatch.setattr(sys.modules['cv2'], 'imencode',
                        lambda ext, color, opts: (True, NS(tobytes=color.tobytes)))
    device._camera_subprocess('robot', True)

    assert len(created) == 1 and len(processed) == 5
    assert all(instance is created[0] for _, _, instance in order)
    assert [(frame, action) for frame, action, _ in order] == [
        (1, 'gyro'), (1, 'image'), (2, 'gyro'), (2, 'image'),
        (3, 'reset_imu'), (3, 'gyro'), (3, 'image'),
        (4, 'reset_imu'), (4, 'gyro'), (4, 'image'),
        (5, 'gyro'), (5, 'image')]
    visual, inertial = zip(*processed)
    assert all(abs(actual-expected) < 1e-9
               for actual, expected in zip(visual, [1., 1.033, 1.066, 1.099, 1.132]))
    assert all(abs(actual-expected) < 1e-9
               for actual, expected in zip(inertial, [.92, .953, 1.066, 1.019, 1.052]))
    assert inertial[3] < inertial[2]  # Exposure timing can recover independently.
    assert raw_seen == [(b'BGR', b'\x01\x00\x02\x00')] * 5
    color = state.published['/robot/camera/color']
    depth = state.published['/robot/camera/depth']
    preview = state.published['/robot/camera/preview']
    assert [bytes(msg.data) for msg in color] == [b'BGR'] * 5
    assert [zlib.decompress(msg.data) for msg in depth] == [b'\x01\x00\x02\x00'] * 5
    assert [bytes(msg.data) for msg in preview] == [b'STABLE_BGR'] * 5
    assert all(c.header.stamp == d.header.stamp == p.header.stamp
               for c, d, p in zip(color, depth, preview))
    assert state.starts == state.stops == 1


def test_camera_info_reports_worker_mode_and_off_switch(capture, monkeypatch):
    device, _ = capture
    plugin = device.CameraPlugin({'stabilize': True}, 'robot', NS(add_node=lambda node: None))
    mode = {'mode': 'rgbd_imu', 'imu_calibrated': False}
    line = ('[camera_subprocess] STABILIZATION '+json.dumps(mode)).encode()
    monkeypatch.setattr(device.subprocess, 'Popen', lambda *args, **kwargs: NS(stdout=[line]))
    monkeypatch.setattr(device.threading, 'Thread', lambda target, **kwargs: NS(start=target))
    plugin.start()
    assert plugin.dispatch('info', {'_tool_name': 'camera'})['stabilization'] == mode
    plugin.dispatch('config', {'stabilize': False})
    assert plugin.dispatch('info', {'_tool_name': 'camera'})['stabilization'] == {'mode': 'off'}


def test_raw_branch_reuses_the_same_frameset_as_the_media_publishers(
        capture, monkeypatch):
    device, state = capture
    monkeypatch.setenv('BUMI_VISUAL_ODOMETRY', '1')
    seen = []

    class RawCameraPublisher:
        def __init__(self, node, namespace, pipeline, qos, **kwargs):
            seen.append(('init', namespace, kwargs.get('min_interval_s')))

        def publish(self, source_frames, aligned_frames):
            assert state.aligned
            seen.append(('publish', source_frames, aligned_frames))

    monkeypatch.setitem(sys.modules, 'visual_inputs',
                        NS(RawCameraPublisher=RawCameraPublisher))
    device._camera_subprocess('robot')
    assert seen[0] == ('init', 'robot', 0.1)
    assert [step[0] for step in seen] == ['init', 'publish']
    assert state.published['/robot/camera/color']
    assert state.published['/robot/camera/depth']
    assert state.stopped


def test_raw_rate_cap_comes_from_the_environment(capture, monkeypatch):
    device, state = capture
    monkeypatch.setenv('BUMI_VISUAL_ODOMETRY', '1')
    monkeypatch.setenv('BUMI_VISUAL_ODOMETRY_MAX_FPS', '5')
    seen = []

    class RawCameraPublisher:
        def __init__(self, *args, **kwargs):
            seen.append(kwargs)

        def publish(self, source_frames, aligned_frames):
            pass

    monkeypatch.setitem(sys.modules, 'visual_inputs',
                        NS(RawCameraPublisher=RawCameraPublisher))
    device._camera_subprocess('robot')
    assert seen == [{'min_interval_s': .2}]


def test_raw_publish_failures_never_stop_media_production(capture, monkeypatch, capsys):
    device, state = capture
    monkeypatch.setenv('BUMI_VISUAL_ODOMETRY', '1')
    state.frame_limit = 2
    failures = []

    class RawCameraPublisher:
        def __init__(self, *args, **kwargs):
            pass

        def publish(self, source_frames, aligned_frames):
            failures.append(source_frames)
            raise RuntimeError('raw branch exploded')

    monkeypatch.setitem(sys.modules, 'visual_inputs',
                        NS(RawCameraPublisher=RawCameraPublisher))
    device._camera_subprocess('robot')
    assert len(failures) == 2
    assert len(state.published['/robot/camera/color']) == 2
    assert len(state.published['/robot/camera/depth']) == 2
    # First failure is reported, the second one is not: the 30 Hz loop must not
    # flood a rotated Docker log with one record per frame.
    output = capsys.readouterr().out
    assert output.count('raw RGB-D publish failed') == 1
    assert 'failure #1): raw branch exploded' in output
    assert state.stopped


def test_persistent_raw_failures_are_log_sampled(capture, monkeypatch, capsys):
    device, state = capture
    monkeypatch.setenv('BUMI_VISUAL_ODOMETRY', '1')
    state.frame_limit = 250
    failures = []

    class RawCameraPublisher:
        def __init__(self, *args, **kwargs):
            pass

        def publish(self, source_frames, aligned_frames):
            failures.append(source_frames)
            raise RuntimeError('raw branch stayed broken')

    monkeypatch.setitem(sys.modules, 'visual_inputs',
                        NS(RawCameraPublisher=RawCameraPublisher))
    device._camera_subprocess('robot')
    assert len(failures) == 250
    assert len(state.published['/robot/camera/color']) == 250
    output = capsys.readouterr().out
    # 1st, 100th and 200th failure only.
    assert output.count('raw RGB-D publish failed') == 3
    assert 'failure #1)' in output and 'failure #100)' in output and 'failure #200)' in output
    assert state.stopped


def test_raw_branch_construction_failure_keeps_media_production(capture, monkeypatch, capsys):
    device, state = capture
    monkeypatch.setenv('BUMI_VISUAL_ODOMETRY', '1')

    class RawCameraPublisher:
        def __init__(self, *args, **kwargs):
            raise RuntimeError('no ROS camera messages')

    monkeypatch.setitem(sys.modules, 'visual_inputs',
                        NS(RawCameraPublisher=RawCameraPublisher))
    device._camera_subprocess('robot')
    assert state.published['/robot/camera/color']
    assert 'raw RGB-D branch unavailable: no ROS camera messages' in capsys.readouterr().out
    assert state.stopped


def test_raw_branch_is_off_when_the_visual_odometry_card_is_disabled(capture, monkeypatch):
    device, state = capture
    monkeypatch.delenv('BUMI_VISUAL_ODOMETRY', raising=False)
    seen = []

    class RawCameraPublisher:
        def __init__(self, *args):
            seen.append(args)

    monkeypatch.setitem(sys.modules, 'visual_inputs',
                        NS(RawCameraPublisher=RawCameraPublisher))
    device._camera_subprocess('robot')
    assert seen == []
    assert state.published['/robot/camera/color']
    assert state.stopped


def test_missing_raw_branch_module_is_optional(capture, monkeypatch, capsys):
    device, state = capture
    monkeypatch.setenv('BUMI_VISUAL_ODOMETRY', '1')
    monkeypatch.setitem(sys.modules, 'visual_inputs', None)
    device._camera_subprocess('robot')
    assert state.published['/robot/camera/color']
    assert 'raw RGB-D branch unavailable' in capsys.readouterr().out


def test_raw_control_stops_publications_but_not_media(capture, monkeypatch):
    device, state = capture
    monkeypatch.setenv('BUMI_VISUAL_ODOMETRY', '1')
    state.frame_limit = 3
    published = []

    class RawCameraPublisher:
        enabled = True

        def __init__(self, *args, **kwargs):
            pass

        def publish(self, source_frames, aligned_frames):
            published.append(source_frames)

    def on_spin(node):
        if state.iterations == 1:
            callback = node.subscriptions['/robot/odometry_input/raw_enabled']
            callback(NS(data=False))

    state.on_spin = on_spin
    monkeypatch.setitem(sys.modules, 'visual_inputs',
                        NS(RawCameraPublisher=RawCameraPublisher))
    device._camera_subprocess('robot')
    # The camera loop serviced its own ROS callbacks (spin_once), so the card
    # stop signal reached it. First frame published raw; the shared branch was
    # disabled before frames two and three, while JPEG/Z16 kept running.
    assert state.spin_calls == 7
    assert len(published) == 1
    assert len(state.published['/robot/camera/color']) == 3
    assert len(state.published['/robot/camera/depth']) == 3


def test_camera_starts_raw_disabled_until_the_latched_enable_arrives(capture, monkeypatch):
    device, state = capture
    monkeypatch.setenv('BUMI_VISUAL_ODOMETRY', '1')
    state.frame_limit = 3
    published = []

    class RawCameraPublisher:
        enabled = False

        def __init__(self, *args, **kwargs):
            pass

        def publish(self, source_frames, aligned_frames):
            published.append(source_frames)

    def on_spin(node):
        if state.iterations == 1:
            callback = node.subscriptions['/robot/odometry_input/raw_enabled']
            callback(NS(data=True))

    state.on_spin = on_spin
    monkeypatch.setitem(sys.modules, 'visual_inputs',
                        NS(RawCameraPublisher=RawCameraPublisher))
    device._camera_subprocess('robot')
    # Frame one: no retained enable yet, so no raw publication. The latched
    # enable arrives on the next tick; frames two and three publish raw.
    assert len(published) == 2
    assert len(state.published['/robot/camera/color']) == 3
    assert state.node.subscription_qos[
        '/robot/odometry_input/raw_enabled'].durability == 'transient_local'


@pytest.mark.parametrize('value', ['0', '-5', 'nan', 'inf', 'not-a-number', ''])
def test_invalid_raw_rate_falls_back_to_the_documented_default(capture, monkeypatch, value):
    device, state = capture
    monkeypatch.setenv('BUMI_VISUAL_ODOMETRY', '1')
    monkeypatch.setenv('BUMI_VISUAL_ODOMETRY_MAX_FPS', value)
    seen = []

    class RawCameraPublisher:
        def __init__(self, *args, **kwargs):
            seen.append(kwargs.get('min_interval_s'))

        def publish(self, source_frames, aligned_frames):
            pass

    monkeypatch.setitem(sys.modules, 'visual_inputs',
                        NS(RawCameraPublisher=RawCameraPublisher))
    device._camera_subprocess('robot')
    assert len(seen) == 1 and abs(seen[0]-0.1) < 1e-9


@pytest.mark.parametrize('reset_kind', ['reset_visual', 'reset_imu'])
def test_preview_worker_keeps_latest_frame_and_accumulates_bounded_gyro_and_reset(capture, reset_kind):
    device, state = capture
    state.wait_preview = False
    entered, release = Event(), Event()
    processed = []

    def process(frame, samples, reset_visual, reset_imu):
        processed.append((frame, samples, reset_visual, reset_imu))
        if frame == 'running':
            entered.set()
            assert release.wait(2), 'test did not release the running preview'
        return frame

    worker = device._CameraPreviewWorker(process)
    try:
        worker.submit('running', [0])
        assert entered.wait(1)
        worker.submit('replaced', list(range(300)), **{reset_kind: True})
        worker.submit('latest', [300, 301])
        with worker._condition:
            assert worker._pending == 'latest'
            assert len(worker._samples) == 256
        release.set()
        with worker._condition:
            assert worker._condition.wait_for(
                lambda: not worker._busy and worker._pending is None, timeout=2)
        assert [item[0] for item in processed] == ['running', 'latest']
        assert processed[1][1] == list(range(46, 302))
        assert processed[1][2:] == (reset_kind == 'reset_visual', True)
        assert worker.take_result() == 'latest'
        assert worker.take_result() is None
    finally:
        release.set()
        worker.close()


def test_preview_worker_disable_reenable_discards_old_inflight_result(capture):
    device, state = capture
    state.wait_preview = False
    old_entered, old_release, new_entered, new_release = Event(), Event(), Event(), Event()
    processed = []

    def process(frame, samples, reset_visual, reset_imu):
        processed.append((frame, samples, reset_visual, reset_imu))
        entered, release = ((old_entered, old_release) if frame == 'old'
                            else (new_entered, new_release))
        entered.set()
        assert release.wait(2), 'test did not release preview processing'
        return frame

    worker = device._CameraPreviewWorker(process)
    try:
        worker.submit('old', [1])
        assert old_entered.wait(1)
        worker.submit('stale_pending', [2])
        worker.set_enabled(False)
        worker.submit('disabled', [3])
        assert worker.take_result() is None
        worker.set_enabled(True)
        worker.submit('new', [4])
        old_release.set()
        assert new_entered.wait(1)
        # Old processing has returned, but its generation cannot publish now.
        assert worker.take_result() is None
        assert [item[0] for item in processed] == ['old', 'new']
        assert processed[1][1:] == ([4], True, True)
        new_release.set()
        with worker._condition:
            assert worker._condition.wait_for(
                lambda: not worker._busy and worker._pending is None, timeout=2)
        assert worker.take_result() == 'new'
    finally:
        old_release.set()
        new_release.set()
        worker.close()


def test_preview_worker_close_is_bounded_and_discards_running_and_pending_results(capture):
    device, state = capture
    state.wait_preview = False
    entered, release, closed = Event(), Event(), Event()
    processed = []

    def process(frame, samples, reset_visual, reset_imu):
        processed.append(frame)
        entered.set()
        assert release.wait(2), 'test did not release preview processing'
        return frame

    worker = device._CameraPreviewWorker(process)
    closer = None
    try:
        worker.submit('running', [1])
        assert entered.wait(1)
        worker.submit('pending', [2])

        def close_worker():
            worker.close(timeout=.01)
            closed.set()

        closer = Thread(target=close_worker, daemon=True)
        closer.start()
        assert closed.wait(1), 'close waited indefinitely for blocked processing'
        assert not release.is_set()
        assert worker._thread.is_alive()
        worker.submit('after_close', [3])
        assert worker.take_result() is None
        release.set()
        worker._thread.join(1)
        assert not worker._thread.is_alive()
        assert processed == ['running']
        assert worker.take_result() is None
    finally:
        release.set()
        if closer is not None:
            closer.join(1)
        worker.close()


def test_preview_worker_publishes_current_generation_after_switch_and_visual_reset(capture):
    device, state = capture
    state.wait_preview = False
    entered, release, published = Event(), Event(), Event()
    seen, diagnostics = [], []

    def process(frame, *args):
        if frame == 'old':
            entered.set()
            assert release.wait(2)
        return frame

    def publish(result, stats):
        seen.append(result)
        diagnostics.append(stats)
        published.set()

    worker = device._CameraPreviewWorker(process, publish=publish)
    try:
        worker.submit('old', [])
        assert entered.wait(1)
        worker.submit('old_pending', [])
        worker.set_enabled(False)
        worker.set_enabled(True)
        worker.submit('replaced', [])
        worker.submit('new', [], reset_visual=True)
        release.set()
        assert published.wait(1)
        with worker._condition:
            assert worker._condition.wait_for(
                lambda: not worker._busy and worker._pending is None, timeout=1)
        assert seen == ['new']
        assert diagnostics[0]['preview_submitted_frames'] == 4
        assert diagnostics[0]['preview_processed_frames'] == 2
        assert diagnostics[0]['preview_dropped_frames'] == 2
        assert diagnostics[0]['preview_stale_results'] == 1
        assert worker.take_result() is None
    finally:
        release.set()
        worker.close()


def test_preview_worker_publish_releases_queue_lock_and_defers_close_cleanup(capture):
    device, state = capture
    state.wait_preview = False
    entered, release, controls_done, closed, cleaned = (Event() for _ in range(5))
    published = []

    def publish(result, stats):
        entered.set()
        assert release.wait(3), 'test did not release publisher'
        assert not cleaned.is_set(), 'ROS cleanup raced an active publish'
        published.append(result)

    worker = device._CameraPreviewWorker(
        lambda frame, *args: frame, publish=publish, on_close=cleaned.set)
    control_thread = close_thread = None
    try:
        worker.submit('active', [])
        assert entered.wait(1)

        def controls():
            worker.submit('pending', [])
            worker.set_enabled(False)
            worker.set_enabled(True)
            worker.submit('latest', [])
            controls_done.set()

        control_thread = Thread(target=controls, daemon=True)
        control_thread.start()
        assert controls_done.wait(1), 'publisher held the queue lock'

        def close_worker():
            worker.close(timeout=.01)
            closed.set()

        close_thread = Thread(target=close_worker, daemon=True)
        close_thread.start()
        assert closed.wait(1), 'close waited for a blocked DDS publish'
        assert not cleaned.is_set()
        release.set()
        worker._thread.join(1)
        assert not worker._thread.is_alive()
        assert cleaned.is_set()
        assert published == ['active']  # Already admitted DDS calls cannot be cancelled.
    finally:
        release.set()
        if control_thread is not None:
            control_thread.join(1)
        if close_thread is not None:
            close_thread.join(1)
        worker.close()


def test_preview_diagnostics_measure_host_age_and_keep_algorithm_status(capture, monkeypatch, capsys):
    device, state = capture
    state.frame_limit, state.source_ms = 2, 10**12
    clock = NS(value=10.)
    monkeypatch.setattr(device.time, 'monotonic', lambda: clock.value)

    class CameraStabilizer(_PreviewStabilizer):
        def __init__(self, *args, **kwargs):
            self.status = {'mode': 'rgbd_imu', 'imu_frame': 'used', 'crop': .06}

        def process(self, color, *args, **kwargs):
            clock.value += .020
            return color

    def before_frame():
        clock.value += 1.
        state.source_ms += 1000
        state.received_ns = round(clock.value*1e9)

    def on_publish(topic, message):
        if topic.endswith('/camera/preview'):
            clock.value += .005

    state.before_frame, state.on_publish = before_frame, on_publish
    monkeypatch.setitem(sys.modules, 'camera_stabilization', NS(CameraStabilizer=CameraStabilizer))
    device._camera_subprocess('robot', True)
    prefix = '[camera_subprocess] STABILIZATION '
    statuses = [json.loads(line[len(prefix):]) for line in capsys.readouterr().out.splitlines()
                if line.startswith(prefix)]
    assert len(statuses) == 2
    first, last = statuses
    assert first['preview_publish_interval_ms'] is None
    assert last['mode'] == 'rgbd_imu' and last['imu_frame'] == 'used' and last['crop'] == .06
    assert last['preview_frame_age_source'] == 'host_receive'
    assert last['preview_process_ms'] == 20.
    assert last['preview_publish_ms'] == 5.
    assert last['preview_frame_age_ms'] == 25.
    assert last['preview_queue_ms'] == 0.
    assert last['preview_publish_interval_ms'] == 1025.
    assert last['preview_submitted_frames'] == last['preview_processed_frames'] == 2
    assert last['preview_published_frames'] == 2
    assert last['preview_dropped_frames'] == last['preview_stale_results'] == 0
    assert last['preview_fps'] > 0
    assert 'preview_received_at' not in last
