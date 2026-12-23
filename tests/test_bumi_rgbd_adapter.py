"""Bumi generic RGB-D source: calibrated pixels and capture time, no hardware."""
import importlib.util
from pathlib import Path
import sys
from types import SimpleNamespace as NS
import zlib

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from noetix.bumi import rgbd_camera as rgbd


def intrinsics(**changes):
    data = dict(width=640, height=480, fx=600., fy=601., ppx=320., ppy=240.,
                model='inverse_brown_conrady', coeffs=[0.] * 5)
    data.update(changes)
    return NS(**data)


def test_fixed_camera_mount_uses_supplied_numbers_without_declaration_gates():
    config = {'camera_to_body': {'translation': [.15, -.03, .4],
                                'quaternion': [-.5, .5, -.5, .5]}}
    expected = [[0., 0., 1., .15], [-1., 0., 0., -.03],
                [0., -1., 0., .4], [0., 0., 0., 1.]]
    assert rgbd.fixed_body_mount(config) == expected
    assert rgbd.fixed_body_mount(dict(config, assumed=True, calibrated=False)) == expected
    assert rgbd.fixed_body_mount(None) is None
    assert rgbd.fixed_body_mount(dict(config, fixed_mount=False)) is None


def frame(ms, pixels, intr=None, domain='hardware_clock'):
    return NS(get_timestamp=lambda: ms, get_frame_number=lambda: int(ms),
              get_frame_timestamp_domain=lambda: 'timestamp_domain.' + domain,
              get_data=lambda: pixels,
              profile=NS(as_video_stream_profile=lambda: NS(intrinsics=intr or intrinsics()),
                         get_extrinsics_to=lambda target:NS(
                             rotation=[1.,0.,0.,0.,1.,0.,0.,0.,1.], translation=[0.,0.,0.])))


def frames(ms=1000., intr=None, domain='hardware_clock'):
    color = frame(ms, np.full((480, 640, 3), 40, np.uint8), intr, domain)
    depth = frame(ms + 10., np.full((480, 640), 500, '<u2'), intr, domain)
    return NS(get_color_frame=lambda: color, get_depth_frame=lambda: depth)


@pytest.fixture
def source(monkeypatch):
    class Message:
        def __init__(self):
            self.header = NS(stamp=NS(sec=0, nanosec=0), frame_id='')
    monkeypatch.setitem(sys.modules, 'sensor_msgs.msg', NS(CompressedImage=Message))
    messages = {}
    node = NS(create_publisher=lambda cls, topic, qos: NS(publish=messages.setdefault(topic, []).append))
    pipeline = NS(get_active_profile=lambda: NS(get_device=lambda: NS(
        first_depth_sensor=lambda: NS(get_depth_scale=lambda: .002))))
    notices = []
    monkeypatch.setitem(sys.modules, 'pyrealsense2', NS(
        stream=NS(depth='depth', color='color'), align=lambda target: NS(process=lambda frames: frames)))
    monkeypatch.setitem(sys.modules, 'noetix.bumi.camera_mount', NS(BodyMountSource=lambda *args, **kwargs: Mount()))
    publisher = rgbd.RgbdCameraPublisher(node, 'robot', pipeline, object(), report=notices.append)
    monkeypatch.setattr(rgbd.time, 'time_ns', lambda: 10_000_000_000)
    return publisher, messages, notices


def stamp(message):
    return message.header.stamp.sec * 10**9 + message.header.stamp.nanosec


def test_source_scales_measured_depth_and_keeps_distinct_capture_headers(source):
    publisher, messages, notices = source
    pair = frames()
    publisher.publish(pair)
    color = messages['/robot/camera/color'][0]
    depth = messages['/robot/camera/depth'][0]
    assert stamp(color) == 10_000_000_000
    assert stamp(depth) == 10_010_000_000
    assert color.header.frame_id == depth.header.frame_id == 'robot_rgb_optical'
    decoded = np.frombuffer(zlib.decompress(depth.data), '<u2').reshape(480, 640)
    assert decoded[240, 320] == 1000
    assert notices[-1]['ready'] is True
    vendor = notices[-1]['camera_info'][0]['vendor']
    assert not {'source_clock', 'clock_mapping', 'mapping_offset_ns', 'clock_mapping_verified'} & vendor.keys()
    assert publisher.clocks[0].offset == 9_000_000_000
    # Subsequent captures advance by source time, not variable processing delay.
    later = frames(ms=1030.)
    publisher.publish(later)
    assert stamp(messages['/robot/camera/color'][1]) == 10_030_000_000


@pytest.mark.parametrize('has_mount', [False, True])
def test_source_declarations_are_accepted_by_generic_perception_contract(source, has_mount):
    publisher, messages, notices = source
    if not has_mount:
        publisher.body_mount.declaration = lambda: None
    pair = frames()
    publisher.publish(pair)
    declarations = notices[-1]['camera_info']
    assert len(declarations) == 2
    # Load the real independent generic consumer rather than duplicating its checks.
    consumer_root = ROOT.parent / 'pr371-current-review'
    if not (consumer_root / 'perception/plugins/rgbd_odometry_contract.py').exists():
        pytest.skip('independent Perception checkout is not present')
    spec = importlib.util.spec_from_file_location('perception.plugins.bumi_generic_contract',
        consumer_root / 'perception/plugins/rgbd_odometry_contract.py')
    module = importlib.util.module_from_spec(spec)
    old_path = list(sys.path)
    sys.path.insert(0, str(consumer_root))
    try:
        spec.loader.exec_module(module)
        accepted = module.validate_inputs({d['topic']: d for d in declarations},
                                          [d['topic'] for d in declarations])
        from perception.plugins.camera_info import inherit
        from perception.plugins.pointcloud_slam_config import infer_geometry
        depth = next(d for d in declarations if d['format'] == 'image/depth-zlib')
        cloud = inherit(depth, topic='/cloud', fmt='pointcloud2', stage='pointcloud')[0]
        capture_ns = stamp(messages['/robot/camera/color'][0])
        pose = dict(frame_id='run1_odom', child_frame_id=accepted['frame_id'],
                    position=[0., 0., 0.], quaternion=[0., 0., 0., 1.], covariance=None)
        sample = module.make_sample('tracking', capture_ns, 'run1', accepted['clock_id'], pose)
        geometry, evidence = infer_geometry(sample, cloud['vendor']['frame_id'],
            stamp(messages['/robot/camera/depth'][0]), camera_info=cloud)
        assert evidence['extrinsic_source'] == 'identical_frame'
        assert geometry['child_from_cloud'] == np.eye(4).tolist()
        assert cloud['vendor'].get('body_mount') == depth['vendor'].get('body_mount')
        assert (cloud['vendor'].get('body_mount') is not None) == has_mount
        assert cloud['vendor'].get('clock_id') == accepted['clock_id']
        assert sample['vendor']['motus_slam']['stamp_ns'] == capture_ns
    finally:
        sys.path[:] = old_path
    assert accepted['frame_id'] == 'robot_rgb_optical'
    assert accepted['K'].tolist() == [[600., 0., 320.], [0., 601., 240.], [0., 0., 1.]]
    assert all('clock_mapping_verified' not in d['vendor'] for d in declarations)


def test_nonzero_brown_is_not_advertised_as_supported_sdk_registration():
    with pytest.raises(ValueError, match='distortion'):
        rgbd.make_geometry(intrinsics(model='brown_conrady', coeffs=[.2, 0., 0., 0., 0.]))


@pytest.mark.parametrize('change,reason', [
    ({'coeffs': [.1, 0., 0., 0., 0.]}, 'distortion'),
    ({'fx': float('nan')}, 'intrinsics'),
    ({'width': 1280}, '640x480'),
    ({'model': 'ftheta'}, 'distortion'),
])
def test_unusable_geometry_never_publishes_a_partial_pair(source, change, reason):
    publisher, messages, _ = source
    pair = frames(intr=intrinsics(**change))
    with pytest.raises(ValueError, match=reason):
        publisher.publish(pair)
    assert not any(messages.values())


def test_repeated_capture_is_rejected_without_receipt_time_substitution(source):
    publisher, messages, _ = source
    pair = frames()
    publisher.publish(pair)
    with pytest.raises(ValueError, match='clock reset'):
        publisher.publish(pair)
    assert len(messages['/robot/camera/color']) == len(messages['/robot/camera/depth']) == 1
    assert not messages['/robot/camera/capture_color']


def test_bad_depth_scale_is_rejected_before_any_pair_is_published(monkeypatch):
    monkeypatch.setitem(sys.modules, 'sensor_msgs.msg', NS(CompressedImage=NS))
    node = NS(create_publisher=lambda *args: NS())
    pipeline = NS(get_active_profile=lambda: NS(get_device=lambda: NS(
        first_depth_sensor=lambda: NS(get_depth_scale=lambda: float('nan')))))
    with pytest.raises(ValueError, match='depth scale'):
        rgbd.RgbdCameraPublisher(node, 'robot', pipeline, object())


_spec = importlib.util.spec_from_file_location('bumi_rgbd_capture_fixture',
    ROOT / 'tests/test_bumi_camera_capture.py')
_capture_fixture = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(_capture_fixture)
capture = _capture_fixture.capture


def test_capture_owner_does_not_publish_native_color_on_calibrated_source_failure(capture, monkeypatch):
    device, state = capture
    calls = []
    class BrokenSource:
        clocks = (NS(offset=None),)

        def __init__(self, node, namespace, pipeline, qos, **kwargs):
            calls.append(('init', namespace, pipeline))
        def set_enabled(self, cards): pass
        def publish(self, source):
            calls.append(('pair', source))
            raise ValueError('test unsupported calibration')
        def unavailable(self, error):
            calls.append(('unavailable', str(error)))
    monkeypatch.setitem(sys.modules, 'rgbd_camera', NS(
        RgbdCameraPublisher=BrokenSource))
    monkeypatch.delenv('BUMI_VISUAL_ODOMETRY', raising=False)
    device._camera_subprocess('robot')
    assert [c[0] for c in calls] == ['init', 'pair', 'unavailable']
    assert not state.published.get('/robot/camera/color')
    assert not state.published.get('/robot/camera/depth')
    assert len(state.streams) == 2  # one existing pipeline, two physical streams
    assert state.stopped


def test_original_depth_card_returns_live_declaration_only(monkeypatch):
    device = _capture_fixture._load_device(monkeypatch)
    plugin = device.CameraPlugin.__new__(device.CameraPlugin)
    plugin._activations = dict(camera=0, depth=0, imu=0)
    plugin._stop_generations = dict(camera=0, depth=0, imu=0)
    plugin._control_condition = __import__('threading').Condition()
    plugin._control_generation = plugin._acked_generation = 0
    import threading
    plugin._namespace = 'robot'
    plugin._color_topic, plugin._depth_topic = '/robot/camera/color', '/robot/camera/depth'
    plugin._intrinsics_lock = threading.Lock()
    plugin._intrinsics = {}
    plugin._cards = {'camera', 'depth'}
    plugin._proc = NS(poll=lambda: None)
    declarations = rgbd.camera_declarations('/robot/camera/rgbd',
        dict(K=[600., 0., 320., 0., 601., 240., 0., 0., 1.]),
        'robot_rgb_optical', 'test_clock', 'global_time', 0)
    plugin._rgbd_status = dict(ready=True, camera_info=declarations, error=None, activations=dict(plugin._activations))
    result = plugin.dispatch('info', {'_tool_name': 'depth'})
    assert result['sourceReady'] is True and 'error' not in result
    assert result['camera_info'] == [declarations[1]]
    assert result['topic_out'] == [{'topic': '/robot/camera/depth', 'format': 'image/depth-zlib'}]
    rgb_info = plugin.dispatch('info', {'_tool_name': 'camera'})['camera_info']
    assert rgb_info == [declarations[0]]
    plugin._proc = NS(poll=lambda: 1)
    assert plugin.dispatch('info', {'_tool_name': 'camera'})['camera_info'] == []
    assert plugin.dispatch('info', {'_tool_name': 'depth'})['camera_info'] == []


def test_rectified_pair_samples_registered_color_and_depth_together(source):
    import cv2
    publisher, messages, _ = source
    pair = frames()
    color_pixels = pair.get_color_frame().get_data()
    color_pixels[:] = 0
    color_pixels[:, 600:] = 200
    depth_pixels = pair.get_depth_frame().get_data()
    depth_pixels[:] = np.arange(640, dtype='<u2')[None, :]
    publisher.publish(pair)
    rectified = cv2.imdecode(np.frombuffer(messages['/robot/camera/color'][0].data, np.uint8), cv2.IMREAD_COLOR)
    depth = np.frombuffer(zlib.decompress(messages['/robot/camera/depth'][0].data), '<u2').reshape(480, 640)
    assert int(rectified[240, 620, 0]) == pytest.approx(200, abs=3)
    assert depth[240, 620] == 1240  # original source column 620, SDK scale 2 mm
    assert depth[240, 639] == 1278  # right edge samples a valid native-color ray


def test_capture_failure_after_recovery_clears_source_readiness(capture, monkeypatch):
    device, state = capture
    state.frame_limit = 4
    calls = []
    class IntermittentSource:
        clocks = (NS(offset=None),)

        def __init__(self, *args, **kwargs):
            self.count = 0
        def set_enabled(self, cards): pass
        def publish(self, *args):
            self.count += 1
            if self.count in (1, 3):
                raise ValueError('invalid capture')
        def unavailable(self, error):
            calls.append(str(error))
    monkeypatch.setitem(sys.modules, 'rgbd_camera', NS(RgbdCameraPublisher=IntermittentSource))
    device._camera_subprocess('robot')
    assert calls == ['invalid capture', 'invalid capture']


def test_native_color_geometry_controls_the_computation_pair(source):
    publisher, messages, notices = source
    pair = frames()
    pair.get_color_frame().profile = NS(as_video_stream_profile=lambda: NS(
        intrinsics=intrinsics(fx=610., fy=611.)))
    publisher.publish(pair)
    assert notices[-1]['camera_info'][0]['K'] == [610., 0., 320., 0., 611., 240., 0., 0., 1.]
    assert messages['/robot/camera/depth'][0].header.frame_id == 'robot_rgb_optical'




class Mount:
    def __init__(self):
        self.calls = []
        self.error = False
    def publish(self, stamp):
        self.calls.append(('publish', stamp))
        if self.error: raise RuntimeError('TF lookup failed')
        return True
    def declaration(self):
        return dict(schema='motus.camera_mount/1', topic='/robot/camera/rgbd/body_mount',
                    parent_frame='base_link', child_frame='robot_rgb_optical', status='available',
                    source='tf', version='capture_tf_v1', epoch='test-epoch', mode='dynamic',
                    length_unit='m', transform_direction='body_from_camera',
                    reason=None, accuracy_validated=False)
    def status(self): return dict(status='available', parent_frame='base_link')
    def close(self): self.calls.append(('close',))


def test_bumi_mount_precedes_both_capture_headers_and_updates_status(source):
    publisher, messages, notices = source
    mount = Mount()
    publisher.body_mount = mount
    original = mount.publish
    def publish(stamp):
        assert not any(messages.values())
        return original(stamp)
    mount.publish = publish
    publisher.publish(frames())
    assert mount.calls == [('publish', 10_000_000_000), ('publish', 10_010_000_000)]
    a, b = notices[-1]['camera_info']
    assert a['vendor']['body_mount'] == b['vendor']['body_mount'] == mount.declaration()
    assert notices[-1]['body_mount_status'] == mount.status()
    publisher.close()
    assert mount.calls[-1] == ('close',)


def test_bumi_mount_failure_preserves_rgbd_and_reports_unavailable(source):
    publisher, messages, notices = source
    publisher.body_mount = Mount()
    publisher.body_mount.error = True
    publisher.publish(frames())
    assert len(messages['/robot/camera/color']) == 1
    assert len(messages['/robot/camera/depth']) == 1
    assert notices[-1]['ready'] is True
    assert notices[-1]['body_mount_status']['status'] == 'unavailable'
    assert 'TF lookup failed' in notices[-1]['body_mount_status']['reason']
    assert notices[-1]['camera_info'][0]['vendor']['body_mount']['status'] == 'unavailable'


@pytest.mark.parametrize('override,expected', [(None, 'base_link'), ('body', 'body')])
def test_bumi_mount_constructor_uses_existing_node_optical_frame_and_mapped_clock(monkeypatch, override, expected):
    if override is None: monkeypatch.delenv('CAMERA_BODY_FRAME', raising=False)
    else: monkeypatch.setenv('CAMERA_BODY_FRAME', override)
    monkeypatch.setitem(sys.modules, 'sensor_msgs.msg', NS(CompressedImage=NS))
    monkeypatch.setitem(sys.modules, 'pyrealsense2', NS(stream=NS(depth='depth', color='color'), align=lambda _: NS()))
    calls = []
    monkeypatch.setitem(sys.modules, 'noetix.bumi.camera_mount', NS(
        BodyMountSource=lambda node, root, **kwargs: calls.append((node, root, kwargs)) or Mount()))
    node = NS(create_publisher=lambda *args: NS())
    pipeline = NS(get_active_profile=lambda: NS(get_device=lambda: NS(
        first_depth_sensor=lambda: NS(get_depth_scale=lambda: .001))))
    publisher = rgbd.RgbdCameraPublisher(node, 'robot', pipeline, object())
    actual_node, root, args = calls[0]
    assert actual_node is node and root == '/robot/camera/rgbd'
    assert args['body_frame'] == expected
    assert args['camera_frame']() == 'robot_rgb_optical'
    publisher.clocks[0].domain = 'hardware_clock'
    assert args['clock_id']() == 'host_realtime'


def actual_mount(monkeypatch, path, parent, child, clock, events, **kwargs):
    """Load the shipped provider, substituting only unavailable ROS transport."""
    import json
    import sys
    spec = importlib.util.spec_from_file_location('tested_camera_mount', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    class Buffer:
        def __init__(self): self.missing = False
        def lookup_transform(self, target, source, capture):
            events.append(('lookup', target, source, capture.nanoseconds))
            if self.missing: raise LookupError(f'{target} <- {source} missing at capture')
            return NS(header=NS(frame_id=target, stamp=NS(
                          sec=capture.nanoseconds // 10**9, nanosec=capture.nanoseconds % 10**9)), child_frame_id=source,
                      transform=NS(translation=NS(x=.2, y=-.1, z=.3),
                                   rotation=NS(x=0., y=0., z=0., w=1.)))
    class Listener:
        def __init__(self, *args): pass
        def unregister(self): events.append(('unregister',))
    monkeypatch.setitem(sys.modules, 'std_msgs.msg', NS(String=lambda **kwargs: NS(**kwargs)))
    monkeypatch.setitem(sys.modules, 'rclpy.qos', NS(qos_profile_sensor_data=object()))
    monkeypatch.setitem(sys.modules, 'rclpy.time', NS(Time=lambda **kwargs: NS(**kwargs)))
    monkeypatch.setitem(sys.modules, 'rclpy.clock', NS(ClockType=NS(ROS_TIME='ros')))
    monkeypatch.setitem(sys.modules, 'tf2_ros', NS(Buffer=Buffer, TransformListener=Listener))
    node = NS(create_publisher=lambda cls, topic, qos: NS(
                  publish=lambda message: events.append(('packet', json.loads(message.data)))),
              destroy_publisher=lambda _: events.append(('destroy_publisher',)))
    return module.BodyMountSource(node, '/robot/camera/rgbd', body_frame=parent,
                                  camera_frame=child, clock_id=clock, **kwargs)


@pytest.mark.parametrize('color_ms,depth_ms,now_ns,color_ns,depth_ns,mount_ns', [
    (1010., 1000., 10_000_000_000, 10_000_000_000, 9_990_000_000, 10_000_000_000),
    (1000., 1010., 10_000_000_000, 10_000_000_000, 10_010_000_000, 10_010_000_000),
    (1000., 1000., 10_000_000_000, 10_000_000_000, 10_000_000_000, 10_000_000_000),
    # Native double-seconds comparison ties despite color being 1 ns later.
    (1000.000002, 1000.000001, 1_794_654_700_000_000_002,
     1_794_654_700_000_000_002, 1_794_654_700_000_000_001, 1_794_654_700_000_000_001),
], ids=['color-later', 'depth-later', 'equal', 'double-seconds-tie'])
def test_bumi_fixed_mount_covers_both_capture_times_without_rewriting_headers(
        source, monkeypatch, color_ms, depth_ms, now_ns, color_ns, depth_ns, mount_ns):
    publisher, messages, _ = source
    events = []
    fixed = [[1., 0., 0., .2], [0., 1., 0., -.1],
             [0., 0., 1., .3], [0., 0., 0., 1.]]
    publisher.body_mount = actual_mount(monkeypatch, ROOT / 'noetix/bumi/camera_mount.py',
        'base_link', publisher.frame_id,
        lambda: publisher.clock_id + '/' + publisher.clocks[0].domain, events,
        fixed_matrix=fixed, numeric_only=True)
    monkeypatch.setattr(rgbd.time, 'time_ns', lambda: now_ns)
    pair = frames()
    pair.get_color_frame().get_timestamp = lambda: color_ms
    pair.get_depth_frame().get_timestamp = lambda: depth_ms
    try:
        publisher.publish(pair)
        assert stamp(messages['/robot/camera/color'][0]) == color_ns
        assert stamp(messages['/robot/camera/depth'][0]) == depth_ns
        packets = [event[1] for event in events if event[0] == 'packet']
        assert [packet['stamp_ns'] for packet in packets] == sorted({color_ns, depth_ns})
        assert mount_ns in {packet['stamp_ns'] for packet in packets}
        assert all(packet['status'] == 'available' and packet['matrix'] == fixed
                   and packet['mode'] == 'static' and 'clock_id' not in packet for packet in packets)
        assert not any(event[0] == 'lookup' for event in events)
    finally:
        publisher.close()


@pytest.mark.parametrize('color_ms,depth_ms,now_ns', [
    (1010., 1000., 10_000_000_000),
    (1000., 1010., 10_000_000_000),
    (1000., 1000., 10_000_000_000),
    (1000.000002, 1000.000001, 1_794_654_700_000_000_002),
], ids=['color-later', 'depth-later', 'equal', 'double-seconds-tie'])
def test_bumi_capture_mount_produces_body_pose_with_real_pr371_consumer(
        source, monkeypatch, color_ms, depth_ms, now_ns):
    consumer_root = ROOT.parent / 'pr371-current-review'
    if not (consumer_root / 'perception/plugins/rgbd_odometry_runtime.py').exists():
        pytest.skip('independent Perception checkout is not present')
    monkeypatch.syspath_prepend(str(consumer_root))
    monkeypatch.syspath_prepend(str(consumer_root / 'perception'))
    from perception.plugins.rgbd_odometry_contract import validate_inputs, make_sample
    from perception.plugins.rgbd_odometry_runtime import native_capture_stamp
    from perception.plugins.rgbd_body_mount import CaptureMounts
    publisher, messages, notices = source
    events = []
    publisher.body_mount = actual_mount(monkeypatch, ROOT / 'noetix/bumi/camera_mount.py',
        'base_link', publisher.frame_id,
        lambda: publisher.clock_id + '/' + publisher.clocks[0].domain, events)
    monkeypatch.setattr(rgbd.time, 'time_ns', lambda: now_ns)
    pair = frames()
    pair.get_color_frame().get_timestamp = lambda: color_ms
    pair.get_depth_frame().get_timestamp = lambda: depth_ms
    try:
        publisher.publish(pair)
        declarations = notices[-1]['camera_info']
        accepted = validate_inputs({d['topic']: d for d in declarations},
                                   [d['topic'] for d in declarations])
        selected = native_capture_stamp(messages['/robot/camera/color'][0],
                                        messages['/robot/camera/depth'][0])
        pose = dict(frame_id='run1_odom', child_frame_id=accepted['frame_id'],
                    position=[0., 0., 0.], quaternion=[0., 0., 0., 1.], covariance=None)
        sample = make_sample('tracking', selected, 'run1', accepted['clock_id'], pose)
        mounts = CaptureMounts(accepted['body_mount'], accepted['frame_id'], accepted['clock_id'])
        for kind, *data in events:
            if kind == 'packet':
                mounts.observe(data[0], selected)
        assert mounts.matrix_at(stamp(messages['/robot/camera/color'][0])) is not None
        assert mounts.matrix_at(stamp(messages['/robot/camera/depth'][0])) is not None
        mounts.attach(sample, selected)
        body = sample['vendor']['body_pose']
        assert body is not None
        assert body['stamp_ns'] == selected
        assert body['child_frame_id'] == 'base_link'
        assert body['position'] == pytest.approx([-.2, .1, -.3])
        assert sample['pose']['child_frame_id'] == 'robot_rgb_optical'
    finally:
        publisher.close()


def test_bumi_real_provider_uses_mapped_capture_times_and_missing_tf_keeps_pairs(source, monkeypatch):
    publisher, messages, notices = source
    events = []
    mount = actual_mount(monkeypatch, ROOT / 'noetix/bumi/camera_mount.py', 'base_link',
                         publisher.frame_id, lambda: publisher.clock_id + '/' + publisher.clocks[0].domain, events)
    publisher.body_mount = mount
    publisher.publish(frames())
    assert [event[3] for event in events if event[0] == 'lookup'] == [10_000_000_000, 10_010_000_000]
    packets = [event[1] for event in events if event[0] == 'packet']
    assert all(packet['status'] == 'available' and packet['matrix'][0][3] == .2
               and packet['clock_id'] == publisher.clock_id + '/hardware_clock' for packet in packets)
    assert notices[-1]['camera_info'][0]['vendor']['body_mount'] == mount.declaration()
    mount.buffer.missing = True
    publisher.publish(frames(ms=1030.))
    assert events[-1][1]['stamp_ns'] == 10_040_000_000
    assert events[-1][1]['status'] == 'unavailable'
    assert len(messages['/robot/camera/depth']) == 2
    assert notices[-1]['ready'] is True
    assert notices[-1]['body_mount_status']['status'] == 'unavailable'
    publisher.close()
    assert events[-2:] == [('unregister',), ('destroy_publisher',)]


def test_bumi_mount_diagnostic_exists_before_first_valid_rgbd_capture(source):
    publisher, _, notices = source
    assert notices[-1]['ready'] is False
    assert notices[-1]['camera_info'] == []
    assert notices[-1]['body_mount_status'] == publisher.body_mount.status()


def test_shared_depth_uses_original_topic_with_no_duplicate_encoder(source):
    publisher, messages, notices = source
    publisher.publish(frames())
    assert '/robot/camera/rgbd/depth' not in messages
    assert len(messages['/robot/camera/depth']) == 1
    declarations = {d['topic']: d for d in notices[-1]['camera_info']}
    assert set(declarations) == {'/robot/camera/color', '/robot/camera/depth'}
    rgb, depth = declarations.values()
    assert rgb['K'] == depth['K']
    assert rgb['id'] == depth['id']
    assert rgb['vendor']['clock_id'] == 'host_realtime'
    assert depth['vendor']['clock_id'] == 'host_realtime'
    assert rgb['vendor']['timestamp_semantics'] == 'source_capture_mapped'
    assert rgb['vendor']['clock_reference'] == {
        'domain_id': 'robot', 'clock_id': 'host_realtime', 'timestamp_basis': 'host_realtime',
    }


def test_stopped_card_suppresses_only_its_images_and_restart_uses_next_capture(source):
    publisher, messages, notices = source
    publisher.set_enabled({'camera', 'depth'})
    publisher.publish(frames())
    publisher.set_enabled({'depth'})
    publisher.publish(frames(ms=1010.))
    assert len(messages['/robot/camera/color']) == 1
    assert len(messages['/robot/camera/depth']) == 2
    publisher.set_enabled({'camera'})
    publisher.publish(frames(ms=1020.))
    assert len(messages['/robot/camera/color']) == 2
    assert len(messages['/robot/camera/depth']) == 2
    publisher.set_enabled({'camera', 'depth'})
    publisher.publish(frames(ms=1030.))
    assert stamp(messages['/robot/camera/depth'][-1]) == 10_040_000_000
    assert publisher.body_mount.calls == [('publish', value) for value in (
        10_000_000_000, 10_010_000_000, 10_020_000_000, 10_020_000_000,
        10_030_000_000, 10_040_000_000)]



def test_original_cards_register_calibrated_ports_and_independent_lifecycle(monkeypatch):
    device = _capture_fixture._load_device(monkeypatch)
    elapsed = [0.]
    monkeypatch.setattr(device.time, 'monotonic', lambda: elapsed[0])
    monkeypatch.setattr(device.time, 'sleep', lambda seconds: elapsed.__setitem__(0, elapsed[0]+seconds))
    import threading
    plugin = device.CameraPlugin.__new__(device.CameraPlugin)
    plugin._activations = dict(camera=0, depth=0, imu=0)
    plugin._stop_generations = dict(camera=0, depth=0, imu=0)
    plugin._control_condition = __import__('threading').Condition()
    plugin._control_generation = plugin._acked_generation = 0
    plugin._namespace = 'robot'
    plugin._color_topic, plugin._depth_topic = '/robot/camera/color', '/robot/camera/depth'
    plugin._intrinsics_lock = threading.Lock()
    plugin._intrinsics = {}
    plugin._cards = set()
    plugin._lifecycle_lock = threading.RLock()
    plugin._proc = None
    plugin._rgbd_status = dict(ready=False, camera_info=[], error='waiting')
    events = []
    plugin._publish_cards = lambda: events.append(set(plugin._cards))
    def launch():
        events.append('spawn')
        plugin._proc = NS(poll=lambda: None, terminate=lambda: events.append('terminate'), wait=lambda **kw: None)
    plugin._start_process = launch
    tools = {t['name']: t for t in plugin.get_tools()}
    assert set(tools) == {'camera', 'depth'}
    assert tools['camera']['topic_out'] == [{'topic': '/robot/camera/color', 'format': 'image/jpeg'}]
    assert tools['camera']['camera_info'] == []
    assert tools['depth']['topic_out'] == [{'topic': '/robot/camera/depth', 'format': 'image/depth-zlib'}]
    plugin.dispatch('start', {'_tool_name': 'depth'})
    plugin.dispatch('start', {'_tool_name': 'depth'})
    plugin.dispatch('start', {'_tool_name': 'camera'})
    plugin.dispatch('stop', {'_tool_name': 'depth'})
    assert plugin.is_running() and plugin._cards == {'camera'}
    assert events.count('spawn') == 1 and 'terminate' not in events
    assert plugin.dispatch('info', {'_tool_name': 'depth'})['camera_info'] == []
    plugin.dispatch('stop', {'_tool_name': 'camera'})
    assert not plugin.is_running() and events.count('terminate') == 1
    plugin.dispatch('start', {'_tool_name': 'depth'})
    assert events.count('spawn') == 2
    assert plugin.dispatch('info', {'_tool_name': 'depth'})['camera_info'] == []
    plugin.stop()
    assert not plugin.is_running()


def test_concurrent_card_starts_share_one_process(monkeypatch):
    device = _capture_fixture._load_device(monkeypatch)
    import threading
    import time
    plugin = device.CameraPlugin.__new__(device.CameraPlugin)
    plugin._activations = dict(camera=0, depth=0, imu=0)
    plugin._stop_generations = dict(camera=0, depth=0, imu=0)
    plugin._control_condition = __import__('threading').Condition()
    plugin._control_generation = plugin._acked_generation = 0
    plugin._cards = set()
    plugin._lifecycle_lock = threading.RLock()
    plugin._proc = None
    plugin._intrinsics_lock = threading.Lock()
    plugin._lifecycle_lock = threading.RLock()
    plugin._publish_cards = lambda: None
    launches = []
    def launch():
        launches.append(1)
        time.sleep(.03)
        plugin._proc = NS(poll=lambda: None)
    plugin._start_process = launch
    threads = [threading.Thread(target=plugin.start_card, args=(name,)) for name in ('camera', 'depth')]
    for thread in threads: thread.start()
    for thread in threads: thread.join()
    assert launches == [1]
    assert plugin._cards == {'camera', 'depth'}


def cold_camera(monkeypatch):
    import threading
    device = _capture_fixture._load_device(monkeypatch)
    plugin = device.CameraPlugin.__new__(device.CameraPlugin)
    plugin._activations = dict(camera=0, depth=0, imu=0)
    plugin._stop_generations = dict(camera=0, depth=0, imu=0)
    plugin._control_condition = __import__('threading').Condition()
    plugin._control_generation = plugin._acked_generation = 0
    plugin._namespace = 'robot'
    plugin._color_topic, plugin._depth_topic = '/robot/camera/color', '/robot/camera/depth'
    plugin._intrinsics_lock = threading.Lock()
    plugin._lifecycle_lock = threading.RLock()
    plugin._intrinsics, plugin._cards, plugin._proc = {}, set(), None
    plugin._rgbd_status = dict(ready=False, camera_info=[], error='awaiting calibrated capture')
    plugin._publish_cards = lambda: None
    plugin._start_process = lambda: setattr(plugin, '_proc', NS(poll=lambda: None))
    return device, plugin


@pytest.mark.parametrize('name,topic', [('camera', '/robot/camera/color'), ('depth', '/robot/camera/depth')])
def test_cold_card_start_waits_for_asynchronous_calibrated_metadata(monkeypatch, name, topic):
    import threading
    device, plugin = cold_camera(monkeypatch)
    declarations = rgbd.camera_declarations('/robot/camera/rgbd',
        dict(K=[600., 0., 320., 0., 601., 240., 0., 0., 1.]),
        'robot_rgb_optical', 'fresh-clock', 'hardware_clock', 9_000_000_000)
    def ready():
        with plugin._intrinsics_lock:
            plugin._rgbd_status = dict(ready=True, camera_info=declarations, error=None, activations=dict(plugin._activations))
    timer = threading.Timer(.03, ready)
    launch = plugin._start_process
    def launch_then_capture():
        launch()
        timer.start()
    plugin._start_process = launch_then_capture
    try:
        response = plugin.dispatch('start', {'_tool_name': name})
    finally:
        timer.join()
    assert response['sourceReady'] is True
    selected = next(d for d in response['camera_info'] if d['topic'] == topic)['vendor']
    assert selected['frame_id'] == 'robot_rgb_optical'
    assert 'clock_id' not in selected


@pytest.mark.parametrize('name', ['camera', 'depth'])
def test_cold_card_start_wait_has_a_ten_second_bound(monkeypatch, name):
    device, plugin = cold_camera(monkeypatch)
    elapsed = [0.]
    monkeypatch.setattr(device.time, 'monotonic', lambda: elapsed[0])
    monkeypatch.setattr(device.time, 'sleep', lambda seconds: elapsed.__setitem__(0, elapsed[0]+seconds))
    response = plugin.dispatch('start', {'_tool_name': name})
    assert 10. <= elapsed[0] < 10.1
    assert response['sourceReady'] is False and response['camera_info'] == []


@pytest.mark.parametrize('name', ['camera', 'depth'])
@pytest.mark.parametrize('dead', [False, True])
def test_cold_card_start_returns_early_for_dead_source_or_terminal_calibration(monkeypatch, dead, name):
    device, plugin = cold_camera(monkeypatch)
    def launch():
        plugin._proc = NS(poll=lambda: 1 if dead else None)
        plugin._rgbd_status = dict(ready=False, camera_info=[], error='invalid SDK depth scale', retryable=False)
    plugin._start_process = launch
    sleeps = []
    monkeypatch.setattr(device.time, 'sleep', sleeps.append)
    response = plugin.dispatch('start', {'_tool_name': name})
    assert not sleeps
    assert response['sourceReady'] is False and response['camera_info'] == []


def test_permanent_failure_after_transient_capture_updates_startup_availability(source):
    publisher, _, notices = source
    publisher.unavailable(ValueError('incomplete source RGB-D frameset'))
    assert notices[-1]['retryable'] is True
    publisher.unavailable(ValueError('unsupported source distortion: ftheta'))
    assert notices[-1]['retryable'] is False
    assert 'ftheta' in notices[-1]['error']


@pytest.mark.parametrize('bad', [0., -1., float('nan'), float('inf')])
def test_invalid_source_timestamp_never_seeds_shared_clock(source, bad):
    publisher, messages, _ = source
    pair = frames()
    pair.get_color_frame().get_timestamp = lambda: bad
    with pytest.raises(ValueError, match='capture'):
        publisher.publish(pair)
    assert all(c.offset is None for c in publisher.clocks)
    assert not any(messages.values())


def test_failed_pair_does_not_partially_commit_clocks(source):
    publisher, messages, _ = source
    pair = frames()
    pair.get_depth_frame().get_timestamp = lambda: 1040.
    with pytest.raises(ValueError, match='skew'):
        publisher.publish(pair)
    assert all(c.offset is None for c in publisher.clocks)
    assert not any(messages.values())
    publisher.publish(frames())
    assert all(c.offset == 9_000_000_000 for c in publisher.clocks)


def test_rejected_second_stream_preserves_both_accepted_clocks(source):
    publisher, _, _ = source
    publisher.publish(frames())
    previous = [c.previous for c in publisher.clocks]
    pair = frames(ms=1020.)
    pair.get_depth_frame().get_timestamp = lambda: 1045.
    with pytest.raises(ValueError, match='skew'):
        publisher.publish(pair)
    assert [c.previous for c in publisher.clocks] == previous
    publisher.publish(frames(ms=1020.))
    assert [c.previous for c in publisher.clocks] == [1_020_000_000, 1_030_000_000]


def test_capture_domain_change_retires_mapping_even_after_card_toggle(source):
    publisher, _, _ = source
    publisher.publish(frames())
    with pytest.raises(ValueError, match='domain changed'):
        publisher.publish(frames(ms=1030., domain='system_time'))
    publisher.set_enabled(set())
    publisher.set_enabled({'camera', 'depth', 'imu'})
    with pytest.raises(ValueError, match='restart'):
        publisher.publish(frames(ms=1030.))


def test_clock_reset_cannot_silently_recover_old_epoch(source):
    publisher, messages, _ = source
    publisher.publish(frames())
    with pytest.raises(ValueError, match='clock reset'):
        publisher.publish(frames(ms=900.))
    with pytest.raises(ValueError, match='restart'):
        publisher.publish(frames(ms=1030.))
    assert len(messages['/robot/camera/color']) == len(messages['/robot/camera/depth']) == 1
    assert not messages['/robot/camera/capture_color']


def test_camera_declarations_omit_source_clock_and_accuracy_claims(source):
    publisher, _, notices = source
    publisher.publish(frames())
    for d in notices[-1]['camera_info']:
        v = d['vendor']
        assert v['frame_id'] == 'robot_rgb_optical'
        assert v['clock_id'] == 'host_realtime'
        assert v['clock_reference'] == {
            'domain_id': 'robot', 'clock_id': 'host_realtime', 'timestamp_basis': 'host_realtime',
        }
        assert not {'pose_reference', 'source_id', 'source_epoch', 'clock_mapping_uncertainty_ns',
                    'clock_mapping_verified'} & v.keys()
