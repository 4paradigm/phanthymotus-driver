"""Capture-time body-camera TF contract, without ROS or hardware."""
from pathlib import Path
import json
import math
import sys
import threading
from types import SimpleNamespace as NS

import numpy as np
import pytest

with pytest.MonkeyPatch.context() as patch:
    patch.syspath_prepend(str(Path(__file__).resolve().parents[1] / "x-humanoid/tianyi2.0"))
    from camera_mount import BodyMountSource


class Node:
    def __init__(self):
        self.messages = []
        self.destroyed = []
        self.fail_publish = False
    def create_publisher(self, kind, topic, qos):
        self.topic = topic
        def publish(message):
            if self.fail_publish:
                raise RuntimeError('transport unavailable')
            self.messages.append(json.loads(message.data))
        return NS(publish=publish)
    def destroy_publisher(self, publisher): self.destroyed.append(publisher)


def transform(parent='base_link', child='optical', offset=.25):
    s = math.sqrt(.5)
    return NS(header=NS(frame_id=parent, stamp=NS(sec=0, nanosec=0)), child_frame_id=child,
              transform=NS(translation=NS(x=offset, y=-.5, z=1.2),
                           rotation=NS(x=0., y=0., z=s, w=s)))


@pytest.fixture
def source(monkeypatch):
    class Buffer:
        def __init__(self): self.calls = []; self.value = transform(); self.failure = None
        def set_transform(self, value, authority):
            self.value, self.failure = value, None
        set_transform_static = set_transform
        def lookup_transform(self, target, child, stamp):
            self.calls.append((target, child, stamp.nanoseconds, stamp.clock_type))
            if self.failure: raise self.failure
            if not getattr(self, 'preserve_stamp', False):
                self.value.header.stamp = NS(sec=stamp.nanoseconds//10**9, nanosec=stamp.nanoseconds%10**9)
            return self.value
    class Listener:
        def __init__(self, buffer, node): self.node = node; self.closed = False
        def unregister(self): self.closed = True
    monkeypatch.setitem(sys.modules, 'rclpy.time', NS(Time=lambda **kw: NS(**kw)))
    monkeypatch.setitem(sys.modules, 'rclpy.clock', NS(ClockType=NS(ROS_TIME='ros')))
    monkeypatch.setitem(sys.modules, 'rclpy.qos', NS(qos_profile_sensor_data=object()))
    monkeypatch.setitem(sys.modules, 'std_msgs.msg', NS(String=lambda **kw: NS(**kw)))
    monkeypatch.setitem(sys.modules, 'tf2_ros', NS(Buffer=Buffer, TransformListener=Listener))
    node = Node()
    producer = BodyMountSource(node, '/camera', body_frame='base_link',
                                      camera_frame=lambda: 'optical', clock_id=lambda: 'capture')
    yield producer, node
    producer.close()


def test_exact_capture_time_nonzero_transform_and_dynamic_change(source):
    mount, node = source
    assert mount.publish(12_345_678_901)
    packet, = node.messages
    assert mount.buffer.calls == [('base_link', 'optical', 12_345_678_901, 'ros')]
    np.testing.assert_allclose(packet['matrix'], [[0,-1,0,.25],[1,0,0,-.5],[0,0,1,1.2],[0,0,0,1]], atol=1e-12)
    assert packet['stamp_ns'] == 12_345_678_901 and packet['clock_id'] == 'capture'
    assert packet['stamp_source'] == 'measurement' and packet['accuracy_validated'] is False
    assert packet['mode'] == 'dynamic' and packet['transform_direction'] == 'body_from_camera'
    assert packet['length_unit'] == 'm' and packet['status'] == 'available'
    mount.buffer.value = transform(offset=.75)
    assert mount.publish(12_345_678_902)
    assert node.messages[-1]['matrix'][0][3] == .75
    assert node.messages[-1]['epoch'] == packet['epoch']
    declaration = mount.declaration()
    assert declaration.pop('topic') == '/camera/body_mount'
    assert {k: node.messages[-1][k] for k in declaration} == declaration


def test_missing_tf_never_uses_latest_or_replays_held_matrix(source):
    mount, node = source
    assert mount.publish(100)
    mount.buffer.failure = LookupError('base_link to optical unavailable at capture time')
    assert mount.publish(200) is False
    assert [call[2] for call in mount.buffer.calls] == [100, 200]
    packet = node.messages[-1]
    assert packet['status'] == 'unavailable' and 'matrix' not in packet
    assert 'base_link' in packet['reason'] and 'optical' in packet['reason']
    assert mount.status()['status'] == 'unavailable'


@pytest.mark.parametrize('change', [
    lambda t: setattr(t.header, 'frame_id', 'odom'),
    lambda t: setattr(t, 'child_frame_id', 'other_optical'),
    lambda t: setattr(t.transform.translation, 'x', float('nan')),
    lambda t: setattr(t.transform.rotation, 'w', 2.),
    lambda t: setattr(t.transform.rotation, 'x', float('inf')),
])
def test_invalid_tf_is_explicitly_unavailable(source, change):
    mount, node = source
    change(mount.buffer.value)
    assert mount.publish(123) is False
    assert node.messages[-1]['status'] == 'unavailable'
    assert 'matrix' not in node.messages[-1]


@pytest.mark.parametrize('stamp', [0, -1, 1.5, True])
def test_invalid_capture_time_never_queries_tf(source, stamp):
    mount, node = source
    assert mount.publish(stamp) is False
    assert mount.buffer.calls == []
    assert mount.status()['reason']


def test_missing_tf_package_still_publishes_unavailable_diagnostic(source, monkeypatch):
    _, node = source
    monkeypatch.setitem(sys.modules, 'tf2_ros', None)
    mount = BodyMountSource(node, '/camera', body_frame='base_link', camera_frame='optical', clock_id='capture')
    assert mount.publish(123) is False
    assert node.messages[-1]['status'] == 'unavailable' and 'tf2' in node.messages[-1]['reason']
    assert mount.declaration()['child_frame'] == 'optical'


def test_reset_epoch_and_close_release_resources_without_reusing_transform(source):
    mount, node = source
    assert mount.publish(123)
    epoch = mount.declaration()['epoch']
    listener, publisher = mount.listener, mount.publisher
    mount.reset()
    assert mount.declaration()['epoch'] != epoch
    assert mount.status()['status'] == 'unavailable'
    mount.close()
    mount.close()
    assert listener.closed and node.destroyed == [publisher]
    assert mount.publish(124) is False
    assert len(node.messages) == 1


def test_publisher_failure_is_contained(source):
    mount, node = source
    node.fail_publish = True
    assert mount.publish(123) is False
    assert mount.status()['status'] == 'unavailable'
    assert 'transport' in mount.status()['reason']


def test_unready_callable_identity_still_has_declaration_and_unavailable_packet(source):
    mount, node = source
    mount.camera_frame = lambda: None
    assert mount.publish(123) is False
    assert mount.declaration()['child_frame'] is None
    assert node.messages[-1]['status'] == 'unavailable'
    assert mount.buffer.calls == []


def test_publisher_constructor_failure_does_not_raise(source):
    _, node = source
    def fail(*args): raise RuntimeError('publisher allocation failed')
    node.create_publisher = fail
    mount = BodyMountSource(node, '/camera', body_frame='base_link', camera_frame='optical', clock_id='capture')
    assert mount.publish(123) is False
    assert mount.declaration()['status'] == 'unavailable'
    assert 'publisher allocation' in mount.status()['reason']


@pytest.mark.parametrize('returned_stamp', [0, 122, 124])
def test_stale_or_latest_tf_response_is_rejected_without_retry(source, returned_stamp):
    mount, node = source
    mount.buffer.preserve_stamp = True
    mount.buffer.value.header.stamp = NS(sec=0, nanosec=returned_stamp)
    assert mount.publish(123) is False
    assert len(mount.buffer.calls) == 1
    assert 'matrix' not in node.messages[-1]
    assert 'timestamp' in node.messages[-1]['reason']


def test_missing_tf_reason_names_selected_frames_even_for_generic_lookup_error(source):
    mount, node = source
    mount.buffer.failure = LookupError('not found')
    assert mount.publish(123) is False
    assert 'base_link' in node.messages[-1]['reason'] and 'optical' in node.messages[-1]['reason']


def test_late_tf_repairs_only_its_original_capture_once(source):
    mount, node = source
    mount.buffer.failure = LookupError('Lookup would require extrapolation into the future.')
    assert not mount.publish(100)
    mount.retry_pending()
    assert len(node.messages) == 1
    mount.buffer.failure = None
    mount.retry_pending()
    mount.retry_pending()
    assert [(p['stamp_ns'], p['status']) for p in node.messages] == [(100, 'unavailable'), (100, 'available')]
    assert node.messages[1]['matrix'][0][3] == .25


@pytest.mark.parametrize('barrier', ['reset', 'expired', 'frame', 'close', 'wrong_stamp'])
def test_delayed_mount_cannot_cross_identity_deadline_or_use_wrong_tf(source, monkeypatch, barrier):
    import time
    now = [1.]
    monkeypatch.setattr(time, 'monotonic', lambda: now[0])
    mount, node = source
    mount.buffer.failure = LookupError('extrapolation into the future')
    assert not mount.publish(100)
    mount.buffer.failure = None
    if barrier == 'reset':
        mount.reset()
    elif barrier == 'expired':
        now[0] += 3
    elif barrier == 'frame':
        mount.camera_frame = 'another_camera'
    elif barrier == 'close':
        mount.close()
    else:
        mount.buffer.preserve_stamp = True
    mount.retry_pending()
    assert [p['status'] for p in node.messages] == ['unavailable']


def test_late_tf_offers_previous_measurement_at_its_own_stamp(source):
    mount, node = source
    assert mount.publish(100)
    mount.buffer.failure = LookupError('extrapolation into the future')
    assert not mount.publish(200)
    current = node.messages[-1]
    assert current['status'] == 'unavailable' and 'matrix' not in current
    assert current['previous_measurement'] == {'stamp_ns': 100, 'matrix': node.messages[0]['matrix']}
    mount.buffer.failure = None
    mount.retry_pending()
    repaired = node.messages[-1]
    assert repaired['stamp_ns'] == 200 and 'previous_measurement' not in repaired
    mount.buffer.failure = LookupError('extrapolation into the future')
    assert not mount.publish(300)
    assert node.messages[-1]['previous_measurement']['stamp_ns'] == 200
    mount.reset()
    assert not mount.publish(400)
    assert 'previous_measurement' not in node.messages[-1]


def test_other_tf_failure_invalidates_previous_measurement(source):
    mount, node = source
    assert mount.publish(100)
    mount.buffer.failure = LookupError('disconnected frames')
    assert not mount.publish(200)
    mount.buffer.failure = LookupError('extrapolation into the future')
    assert not mount.publish(300)
    assert 'previous_measurement' not in node.messages[-1]


def test_frame_change_discards_earlier_tf_even_if_frame_name_returns(source):
    mount, node = source
    assert mount.publish(100)
    mount.buffer.failure = LookupError('extrapolation into the future')
    for stamp, frame in ((200, 'another_camera'), (300, 'optical')):
        mount.camera_frame = frame
        assert not mount.publish(stamp)
        assert 'previous_measurement' not in node.messages[-1]


@pytest.mark.parametrize('notify', ['set_transform', 'set_transform_static'])
def test_native_tf_arrival_repairs_pending_capture_without_another_image(source, notify):
    mount, node = source
    mount.buffer.failure = LookupError('extrapolation into the future')
    assert not mount.publish(100)
    delivered = threading.Event()
    publish = mount.publisher.publish
    def receive(message):
        publish(message)
        delivered.set()
    mount.publisher.publish = receive
    getattr(mount.buffer, notify)(transform(offset=.75), 'native')
    assert delivered.wait(1)
    exact = node.messages[-1]
    assert exact['stamp_ns'] == 100 and exact['epoch'] == mount.epoch
    assert exact['matrix'][0][3] == .75 and exact['status'] == 'available'
    mount.retry_pending()
    assert len(node.messages) == 2


@pytest.mark.parametrize('initially_available', [False, True])
def test_bridge_rejection_retains_exact_mount_until_accepted(source, initially_available):
    mount, node = source
    publish = mount.publisher.publish
    mount.publisher.publish = lambda message: False
    mount.buffer.failure = None if initially_available else LookupError('extrapolation into the future')
    assert not mount.publish(100)
    mount.buffer.failure = None
    mount.retry_pending()
    assert mount.status()['status'] == 'unavailable'
    if initially_available:
        mount.buffer.failure = LookupError('TF cache no longer covers that measured capture')
    mount.publisher.publish = publish  # A normal ROS publisher returns None on success.
    mount.retry_pending()
    mount.retry_pending()
    assert [(p['status'], p['stamp_ns']) for p in node.messages] == [('available', 100)]


def test_idle_tf_updates_leave_retry_worker_asleep(source, monkeypatch):
    mount, _ = source
    wakes = []
    with monkeypatch.context() as patch:
        patch.setattr(mount._tf_updated, 'set', lambda: wakes.append(True))
        mount.buffer.set_transform(transform(), 'native')
        mount.buffer.set_transform_static(transform(), 'native')
    assert wakes == []


def test_native_update_between_failed_lookup_and_registration_is_retried(source, monkeypatch):
    mount, node = source
    lookup = mount.buffer.lookup_transform
    def missed(target, child, stamp):
        mount.buffer.set_transform(transform(offset=.9), 'native')
        monkeypatch.setattr(mount.buffer, 'lookup_transform', lookup)
        raise LookupError('extrapolation into the future')
    monkeypatch.setattr(mount.buffer, 'lookup_transform', missed)
    recovered = threading.Event()
    publish = mount.publisher.publish
    def receive(message):
        publish(message)
        if node.messages[-1]['status'] == 'available':
            recovered.set()
    mount.publisher.publish = receive
    assert not mount.publish(100)
    assert recovered.wait(1)
    assert node.messages[-1]['matrix'][0][3] == .9


def test_close_waits_for_started_mount_write_and_old_tf_cannot_publish_after_close(source):
    mount, node = source
    mount.buffer.failure = LookupError('extrapolation into the future')
    assert not mount.publish(100)
    ingress = mount.buffer
    entered, release, closed = (threading.Event() for _ in range(3))
    publish = mount.publisher.publish
    def slow_send(msg):
        entered.set()
        assert release.wait(2)
        publish(msg)
    mount.publisher.publish = slow_send
    ingress.set_transform(transform(), 'native')
    assert entered.wait(1)
    def close():
        mount.close()
        closed.set()
    stopping = threading.Thread(target=close)
    stopping.start()
    try:
        assert not closed.wait(.03)
        assert node.destroyed == []
    finally:
        release.set()
        stopping.join(2)
    assert closed.is_set()
    assert not mount._retry_thread.is_alive()
    ingress.set_transform(transform(), 'native')
    assert len(node.messages) == 2


def test_pending_future_does_not_block_later_already_measured_transport_retry(source):
    mount, node = source
    mount.buffer.failure = LookupError('extrapolation into the future')
    assert not mount.publish(100)
    publish = mount.publisher.publish
    mount.publisher.publish = lambda message: False
    # The newer exact matrix was measured before a temporary buffer reset.
    mount.buffer.failure = None
    assert not mount.publish(200)
    mount.buffer.failure = LookupError('extrapolation into the future')
    mount.publisher.publish = publish
    mount.retry_pending()
    assert [(p['stamp_ns'], p['status']) for p in node.messages] == [
        (100, 'unavailable'), (200, 'available')]


_FALLBACK_MATRIX = (
    (0.0, 0.0, 1.0, 0.074),
    (-1.0, 0.0, 0.0, 0.008),
    (0.0, -1.0, 0.0, 1.492),
    (0.0, 0.0, 0.0, 1.0),
)


def test_fixed_matrix_prefers_live_tf_and_falls_back_when_base_link_missing(source):
    _, node = source
    fallback_mount = BodyMountSource(
        node, '/tianyi/camera/rgbd', body_frame='base_link',
        camera_frame='optical', clock_id='host_realtime',
        fixed_matrix=_FALLBACK_MATRIX,
    )
    try:
        # 1) Live TF available -> TF wins over fixed_matrix
        assert fallback_mount.publish(100)
        live = node.messages[-1]
        assert live['status'] == 'available'
        assert live['source'] == 'tf'
        assert live['mode'] == 'dynamic'
        assert live['matrix'][0][3] == pytest.approx(.25)

        # 2) base_link TF missing -> clean static fallback with exact fixed_matrix
        fallback_mount.buffer.failure = LookupError('"base_link" passed to lookupTransform argument target_frame does not exist')
        assert fallback_mount.publish(200)
        fb = node.messages[-1]
        assert fb['status'] == 'available'
        assert fb['reason'] is None
        assert fb['source'] == 'static_fallback'
        assert fb['mode'] == 'dynamic'
        assert fb['stamp_ns'] == 200
        assert fb['stamp_source'] == 'measurement'
        assert fb['clock_id'] == 'host_realtime'
        assert fb['matrix'] == [list(r) for r in _FALLBACK_MATRIX]
        assert fallback_mount.status()['status'] == 'available'

        # 3) Transient future extrapolation still queues pending instead of substituting fallback
        fallback_mount.buffer.failure = LookupError('extrapolation into the future')
        assert not fallback_mount.publish(300)
        pending_pkt = node.messages[-1]
        assert pending_pkt['status'] == 'unavailable'
        assert 'matrix' not in pending_pkt
    finally:
        fallback_mount.close()


def test_fixed_matrix_works_when_tf2_ros_is_unavailable(monkeypatch, source):
    _, node = source
    monkeypatch.setitem(sys.modules, 'tf2_ros', None)
    fallback_mount = BodyMountSource(
        node, '/tianyi/camera/rgbd', body_frame='base_link',
        camera_frame='camera_color_optical_frame', clock_id='host_realtime',
        fixed_matrix=_FALLBACK_MATRIX,
    )
    try:
        assert fallback_mount.publish(400)
        fb = node.messages[-1]
        assert fb['status'] == 'available'
        assert fb['source'] == 'static_fallback'
        assert fb['matrix'] == [list(r) for r in _FALLBACK_MATRIX]
    finally:
        fallback_mount.close()


@pytest.mark.parametrize('bad_matrix', [
    [[1.0, 0.0], [0.0, 1.0]],  # wrong shape
    [[2.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]],  # non-orthonormal
    [[-1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]],  # det = -1
    [[1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 2.0]],  # bad bottom row
    [[1.0, 0.0, 0.0, float('nan')], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]],  # NaN
])
def test_invalid_fixed_matrix_is_rejected(source, bad_matrix):
    _, node = source
    with pytest.raises(ValueError):
        BodyMountSource(
            node, '/tianyi/camera/rgbd', body_frame='base_link',
            camera_frame='camera_color_optical_frame', clock_id='host_realtime',
            fixed_matrix=bad_matrix,
        )


def test_tianyi_nominal_fallback_matrix_is_orthonormal_and_accepted_by_navi_capture_mount(source):
    import importlib.util
    import numpy as np
    from pathlib import Path

    rgbd_spec = importlib.util.spec_from_file_location(
        'tianyi_rgbd_nominal_check',
        Path(__file__).resolve().parents[1] / 'x-humanoid' / 'tianyi2.0' / 'rgbd_camera.py',
    )
    rgbd_mod = importlib.util.module_from_spec(rgbd_spec)
    rgbd_spec.loader.exec_module(rgbd_mod)

    mat = np.asarray(rgbd_mod.TIANYI_NOMINAL_BODY_FROM_CAMERA, dtype=float)
    assert mat.shape == (4, 4)
    assert np.allclose(mat[3], [0., 0., 0., 1.], atol=1e-12)
    assert np.allclose(mat[:3, :3].T @ mat[:3, :3], np.eye(3), atol=1e-12)
    assert abs(float(np.linalg.det(mat[:3, :3])) - 1.0) < 1e-12

    _, node = source
    fallback_mount = BodyMountSource(
        node, '/tianyi/camera/rgbd', body_frame='base_link',
        camera_frame='camera_color_optical_frame', clock_id='host_realtime',
        fixed_matrix=rgbd_mod.TIANYI_NOMINAL_BODY_FROM_CAMERA,
    )
    try:
        fallback_mount.buffer.failure = LookupError('base_link missing')
        assert fallback_mount.publish(500)
        declared = fallback_mount.declaration()
        sample = node.messages[-1]
    finally:
        fallback_mount.close()

    # Verify strict motus.camera_mount/1 identity contract with navi's camera.capture_mount
    vendor = {
        'frame_id': 'camera_color_optical_frame',
        'clock_id': 'host_realtime',
        'timestamp_semantics': 'source_capture_mapped',
        'clock_reference': {
            'domain_id': 'tianyi-host',
            'clock_id': 'host_realtime',
            'timestamp_basis': 'host_realtime',
        },
        'body_mount': declared,
    }
    navi_cam_path = Path('/Users/4paradigm/.codex/worktrees/pr448-reactive-v1/unified-odom-platform/actucore/plugins/navi/camera.py')
    if navi_cam_path.exists():
        cam_spec = importlib.util.spec_from_file_location('navi_camera_compat_check', navi_cam_path)
        cam_mod = importlib.util.module_from_spec(cam_spec)
        cam_spec.loader.exec_module(cam_mod)
        assert cam_mod.mount_topic(vendor) == declared['topic']
        parsed = cam_mod.capture_mount(vendor, sample)
        assert parsed is not None
        stamp_ns, parsed_mat, validated = parsed
        assert stamp_ns == 500
        assert np.allclose(parsed_mat, mat, atol=1e-12)
        assert validated is False
    else:
        for key in ('schema', 'mode', 'length_unit', 'transform_direction',
                    'parent_frame', 'child_frame', 'epoch', 'version'):
            assert sample[key] == declared[key]
        assert sample['status'] == 'available'


def test_static_fallback_skips_tf_wait_until_live_tf_arrives(source, monkeypatch):
    mount, node = source
    fixed = [[1., 0., 0., .1], [0., 1., 0., .2], [0., 0., 1., 1.5], [0., 0., 0., 1.]]
    mount.fixed_matrix = fixed
    waits = []
    monkeypatch.setitem(sys.modules, 'rclpy.duration', NS(Duration=lambda **kw: NS(**kw)))
    monkeypatch.setattr(mount.buffer, 'can_transform', lambda *a, **kw: waits.append(kw['timeout'].seconds) or False, raising=False)
    mount.buffer.failure = LookupError('no live tf')

    # First publish falls back to static_fallback and arms the skip flag.
    assert mount.publish(100) is True
    assert node.messages[-1]['source'] == 'static_fallback'
    mount.wait_for_capture(200, timeout_s=.04)
    assert waits == [], 'wait_for_capture must not block 40ms/frame while on static_fallback'

    # Once live TF arrives, CaptureBuffer.set_transform clears the skip flag.
    mount.buffer.set_transform(transform(), 'tf')
    mount.wait_for_capture(300, timeout_s=.04)
    assert waits == [.04]


def test_dynamic_fk_fallback_provider_and_ground_projected_origin(source):
    mount, node = source
    fk_mat = [[0., 0., 1., .07], [-1., 0., 0., .0], [0., -1., 0., 1.37], [0., 0., 0., 1.]]
    mount.origin = 'ground_projected'
    mount.fallback_provider = lambda stamp_ns, child: (fk_mat, 'calibrated_joint_fk')
    mount.buffer.failure = LookupError('no live tf')

    assert mount.declaration()['origin'] == 'ground_projected'
    assert mount.publish(12_345_678_903) is True
    pkt = node.messages[-1]
    assert pkt['origin'] == 'ground_projected'
    assert pkt['source'] == 'calibrated_joint_fk'
    assert pkt['matrix'] == fk_mat



