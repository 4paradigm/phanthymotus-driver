"""Run the capture/session boundary with controlled SDK and ROS dependencies."""
from functools import partial
import importlib
import multiprocessing as mp
from pathlib import Path
import queue
import sys
import threading
import time
from types import ModuleType, SimpleNamespace as NS
import zlib

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT), str(ROOT / 'x-humanoid/tianyi2.0')]
wrist = importlib.import_module('wrist_cameras')


def descriptor(depth=True):
    return {'id': 'realsense:non-numeric', 'serial': 'non-numeric', 'backend': 'realsense' if depth else 'uvc',
            'path': '/dev/webcam', 'name': 'Another Camera', 'capabilities': {'rgb': True, 'depth': depth}}


def profiles(depth=True):
    p = {'rgb': {'width': 640, 'height': 480, 'fps': 15, 'format': 'rgb8'}}
    if depth: p['depth'] = {'width': 640, 'height': 480, 'fps': 15, 'format': 'z16'}
    return p


@pytest.fixture
def capture(monkeypatch, tmp_path):
    from common import logsafe
    monkeypatch.setattr(logsafe, '_installed', False)
    monkeypatch.setattr(sys, 'stdout', sys.stdout)
    monkeypatch.setattr(sys, 'stderr', sys.stderr)
    for key in ('ROS_DOMAIN_ID', 'RMW_IMPLEMENTATION', 'FASTRTPS_DEFAULT_PROFILES_FILE', 'RCUTILS_COLORIZED_OUTPUT'):
        monkeypatch.setenv(key, wrist.os.environ.get(key, ''))
    dds = tmp_path / 'dds.xml'
    dds.write_text('<dds/>')
    monkeypatch.setattr(wrist, 'DDS_PROFILE', str(dds))
    control, child_control = mp.get_context('spawn').Pipe()
    stop, ready = threading.Event(), threading.Event()
    statuses, published, hooks = queue.Queue(), [], {}
    _install_capture_fakes(monkeypatch, stop, published, hooks)
    def update(routes):
        control.send((1, routes))
        assert control.poll(2), 'route change did not acknowledge'
        assert control.recv() == 1
    def run(depth=True):
        wrist._capture_worker('robot', descriptor(depth), profiles(depth), 85,
                              {'card-a': 'left', 'card-b': 'right'}, child_control, stop, statuses, ready)
    yield NS(run=run, hooks=hooks, published=published, stop=stop, update=update,
             statuses=statuses, control=control, child_control=child_control)
    stop.set()
    control.close()
    child_control.close()


def _install_capture_fakes(monkeypatch, stop, published, hooks):
    depth = np.full((480, 640), 1000, np.uint16)
    rgb = np.zeros((480, 640, 3), np.uint8)
    intr = NS(width=640, height=480, fx=600, fy=601, ppx=319, ppy=239, coeffs=[0.] * 5, model='none')
    def frame(channel):
        def data():
            if 'encode' in hooks: hooks['encode'](channel)
            return rgb if channel == 'rgb' else depth
        return NS(get_data=data, get_timestamp=lambda: 123.,
                  profile=NS(as_video_stream_profile=lambda: NS(get_intrinsics=lambda: intr)))
    frames = NS(get_color_frame=lambda: frame('rgb'), get_depth_frame=lambda: frame('depth'))
    dev = NS(first_depth_sensor=lambda: NS(get_depth_scale=lambda: .0001))
    class Pipeline:
        calls = 0
        def start(self, cfg):
            if 'startup' in hooks: hooks['startup']()
            return NS(get_device=lambda: dev)
        def wait_for_frames(self, timeout_ms):
            self.calls += 1
            if self.calls > hooks.get('frame_count', 1):
                stop.set()
                return NS(get_color_frame=lambda: None, get_depth_frame=lambda: None)
            if 'wait' in hooks: hooks['wait']()
            return frames
        def stop(self): pass
    rs = ModuleType('pyrealsense2')
    rs.config = lambda: NS(enable_device=lambda *a: None, enable_stream=lambda *a: None)
    rs.pipeline = Pipeline
    rs.stream = NS(color='color', depth='depth')
    rs.format = NS(rgb8='rgb8', bgr8='bgr8', z16='z16')
    monkeypatch.setitem(sys.modules, 'pyrealsense2', rs)
    class Publisher:
        def __init__(self, topic): self.topic = topic
        def publish(self, msg):
            if 'publish' in hooks: hooks['publish'](self.topic)
            published.append((self.topic, msg))
    node = NS(create_publisher=lambda cls, topic, qos: Publisher(topic), destroy_publisher=lambda p: None,
              get_clock=lambda: NS(now=lambda: NS(to_msg=lambda: NS())), destroy_node=lambda: None)
    ros = ModuleType('rclpy')
    ros.init = lambda **kw: None
    ros.shutdown = lambda: None
    ros.create_node = lambda name: node
    qos = ModuleType('rclpy.qos')
    qos.qos_profile_sensor_data = object()
    msg = ModuleType('sensor_msgs.msg')
    msg.CompressedImage = lambda: NS(header=NS())
    for name, value in [('rclpy', ros), ('rclpy.qos', qos), ('sensor_msgs', ModuleType('sensor_msgs')), ('sensor_msgs.msg', msg)]:
        monkeypatch.setitem(sys.modules, name, value)


def _slow_capture_worker(*args, dds, permit_frames, left, right):
    # Delay the real listener beyond the ACK budget. Leave SDK startup gated
    # separately so listener readiness cannot be mistaken for a first frame.
    stop = args[6]
    with pytest.MonkeyPatch.context() as mp:
        mp.setattr(wrist, 'DDS_PROFILE', dds)
        def startup():
            while not permit_frames.is_set() and not stop.wait(.02):
                pass
        def publish(topic):
            if topic.endswith('card_a/left_rgb'):
                left.set()
            if topic.endswith('card_b/right_rgb'):
                right.set()
        hooks = {'startup': startup,
                 'publish': publish, 'wait': lambda: stop.wait(.05), 'frame_count': 100}
        _install_capture_fakes(mp, stop, [], hooks)
        time.sleep(2.2)
        wrist._capture_worker(*args)


def test_slow_capture_routes_before_first_frame(monkeypatch, tmp_path):
    s = wrist.WristCameraSession('robot', descriptor(), profiles())
    dds = tmp_path / 'dds.xml'
    dds.write_text('<dds/>')
    permit_frames, left, right = (s._ctx.Event() for _ in range(3))
    monkeypatch.setattr(wrist, '_capture_worker', partial(
        _slow_capture_worker, dds=str(dds), permit_frames=permit_frames, left=left, right=right))
    try:
        s.add('card-a', 'left')
        process = s._proc
        s.add('card-b', 'right')
        states = [s.info(card, side) for card, side in s.routes.items()]
        assert [info['state'] for info in states] == ['loading', 'loading'], [i['error'] for i in states]
        assert s._proc is process and process.is_alive()
        permit_frames.set()
        assert left.wait(3) and right.wait(3)
        deadline = time.monotonic() + 3.
        while s.info('card-a', 'left')['state'] == 'loading' and time.monotonic() < deadline:
            time.sleep(.01)
        assert all(s.info(card, side)['state'] == 'running' for card, side in s.routes.items())
        s.remove('card-a')
        assert s._proc is process and process.is_alive()
        s.remove('card-b')
        assert s._proc is None
    finally:
        s.close()


def test_rgbd_worker_fans_out_real_depth_units_without_model_check(capture):
    capture.run()
    assert [t for t, m in capture.published] == ['/robot/wrist_camera/card_a/left_rgb', '/robot/wrist_camera/card_b/right_rgb',
                                               '/robot/wrist_camera/card_a/left_depth', '/robot/wrist_camera/card_b/right_depth']
    for topic, msg in capture.published:
        if topic.endswith('_depth'):
            raw = np.frombuffer(zlib.decompress(msg.data), '<u2')
            assert len(raw) == 640 * 480 and set(raw) == {100}
    status = capture.statuses.get_nowait()
    assert status['intrinsics']['rgb']['K'] == [600., 0., 319., 0., 601., 239., 0., 0., 1.]
    assert status['sdk_timestamp_ms']['depth'] == 123.


@pytest.mark.parametrize('phase', ['wait', 'encode', 'startup'])
def test_route_change_during_capture_prevents_removed_instance_publication(capture, phase):
    if phase == 'encode':
        capture.hooks[phase] = lambda channel: capture.update({'card-b': 'right'}) if channel == 'rgb' else None
    else:
        capture.hooks[phase] = lambda: capture.update({'card-b': 'right'})
    capture.run()
    assert [t for t, m in capture.published] == ['/robot/wrist_camera/card_b/right_rgb', '/robot/wrist_camera/card_b/right_depth']


def test_route_ack_waits_for_inflight_publish(capture):
    entered, release, done = threading.Event(), threading.Event(), threading.Event()
    def publish(topic):
        if topic.endswith('card_a/left_rgb'):
            entered.set()
            assert release.wait(3)
    capture.hooks['publish'] = publish
    worker = threading.Thread(target=capture.run)
    worker.start()
    assert entered.wait(3)
    capture.control.send((1, {'card-b': 'right'}))
    try:
        assert not capture.control.poll(.1), 'stop acknowledged before publication completed'
    finally:
        release.set()
        assert capture.control.poll(3)
        assert capture.control.recv() == 1
        worker.join(3)
    assert not worker.is_alive()


def test_uvc_worker_publishes_jpeg_only_and_releases_device(capture, monkeypatch):
    import cv2
    released = []
    class Camera:
        calls = 0
        def set(self, *a): return True
        def get(self, key): return {cv2.CAP_PROP_FRAME_WIDTH: 640, cv2.CAP_PROP_FRAME_HEIGHT: 480, cv2.CAP_PROP_FPS: 15}[key]
        def isOpened(self): return True
        def read(self):
            self.calls += 1
            if self.calls > 1:
                capture.stop.set()
                return False, None
            return True, np.zeros((480, 640, 3), np.uint8)
        def release(self): released.append(True)
    monkeypatch.setattr(cv2, 'VideoCapture', lambda *a: Camera())
    capture.run(depth=False)
    assert len(capture.published) == 2
    assert all(t.endswith('_rgb') for t, m in capture.published)
    assert released == [True]


def test_depth_encoding_rejects_invalid_layout_and_scale_and_never_wraps():
    data = np.full((480, 640), 1000, np.uint16)
    for scale in [0, -1, float('nan'), float('inf')]:
        with pytest.raises(ValueError): wrist.encode_depth_mm(data, scale)
    with pytest.raises(ValueError): wrist.encode_depth_mm(np.zeros((240, 320), np.uint16), .001)
    assert not np.frombuffer(zlib.decompress(wrist.encode_depth_mm(data, 1)), '<u2').any()


def test_session_reports_missing_channel_even_with_fresh_sibling(monkeypatch):
    s = wrist.WristCameraSession('robot', descriptor(), profiles())
    s._proc = NS(is_alive=lambda: True)
    s.routes = {'card-a': 'left'}
    s._requested_at = {'card-a': 100.}
    s._status = {'last_frame': {'rgb': 112.}, 'frames': {'rgb': 12}, 'intrinsics': {}}
    monkeypatch.setattr(wrist.time, 'monotonic', lambda: 112.)
    info = s.info('card-a', 'left')
    assert info['state'] == 'error'
    assert info['streams']['rgb']['state'] == 'running'
    assert info['streams']['depth']['state'] == 'error'
    assert info['camera_info'][0]['K'] is None


def _routing_worker(namespace, device, selected, quality, routes, control, stop, statuses, route_ready,
                    *, withhold_ack=None, wrong_revision=False):
    route_ready.set()
    while not stop.is_set():
        if control.poll(.05):
            revision, routes = control.recv()
            if withhold_ack is None:
                control.send(revision + 1 if wrong_revision else revision)
            else:
                withhold_ack.value = time.monotonic()


def _wait_for_routing_worker(session):
    if not session._route_ready.wait(wrist.STARTUP_SECONDS):
        proc = session._proc
        pytest.fail(f'listener not ready: alive={proc.is_alive()}, exitcode={proc.exitcode}')
    assert session.healthy()
    assert session.info('card-a', 'left')['state'] == 'loading'


def _no_listener(namespace, device, selected, quality, routes, control, stop, statuses, route_ready,
                 *, entered, exit_now):
    entered.set()
    while not stop.wait(.02) and not exit_now.is_set():
        pass


def test_plugin_stop_cancels_route_listener_startup(monkeypatch, tmp_path):
    plugin = wrist.WristCameraPlugin({'state_file': str(tmp_path / 'wrist.json')}, 'robot')
    device = descriptor()
    device['profiles'] = {k: [v] for k, v in profiles().items()}
    monkeypatch.setattr(wrist, 'discover_devices', lambda: {'devices': [device], 'errors': []})
    ctx = mp.get_context('spawn')
    entered, exit_now = ctx.Event(), ctx.Event()
    monkeypatch.setattr(wrist, '_capture_worker', partial(_no_listener, entered=entered, exit_now=exit_now))
    for key in ('card-a', 'card-b', 'card-c'):
        plugin._configs[key] = dict(device_id=device['id'], side='left', enabled=True,
                                    fps='auto', resolution='auto')
    syncing = threading.Event()
    sync = wrist.WristCameraSession._sync

    def mark_sync(session):
        syncing.set()
        sync(session)

    monkeypatch.setattr(wrist.WristCameraSession, '_sync', mark_sync)
    plugin.start()
    try:
        assert entered.wait(wrist.STARTUP_SECONDS) and syncing.wait(wrist.STARTUP_SECONDS)
        session = plugin._sessions[device['id']]
        pid = session._proc.pid
        assert not session._route_ready.is_set()
    finally:
        started = time.monotonic()
        plugin.stop()
    assert time.monotonic() - started < 3.
    assert not plugin._thread.is_alive() and not plugin._sessions and not plugin._bindings
    assert session._proc is None and pid not in {p.pid for p in mp.active_children()}
    assert set(session.routes) == {'card-a', 'card-b'}  # No retry or third activation on shutdown.


def _exit_before_ack(namespace, device, selected, quality, routes, control, stop, statuses, route_ready,
                     *, error):
    route_ready.set()
    control.recv()
    if error:
        statuses.put({'error': error})
        statuses.close()
        statuses.join_thread()
    control.close()


@pytest.mark.parametrize('error', [None, 'capture setup failed'])
def test_empty_route_eof_preserves_worker_status(monkeypatch, error):
    s = wrist.WristCameraSession('robot', descriptor(), profiles())
    monkeypatch.setattr(wrist, '_capture_worker', partial(_exit_before_ack, error=error))
    try:
        s.add('card-a', 'left')
        s.add('card-b', 'right')
        assert s._proc is None
        expected = error or 'Camera capture worker exited during route update'
        assert s.info('card-a', 'left')['streams']['rgb']['error'] == expected
    finally:
        s.close()


@pytest.mark.parametrize('exit_during_wait', [False, True])
def test_route_listener_startup_uses_remaining_budget_or_fails_on_exit(monkeypatch, exit_during_wait):
    s = wrist.WristCameraSession('robot', descriptor(), profiles())
    entered, exit_now = s._ctx.Event(), s._ctx.Event()
    monkeypatch.setattr(wrist, '_capture_worker', partial(_no_listener, entered=entered, exit_now=exit_now))
    try:
        s.add('card-a', 'left')
        assert entered.wait(wrist.STARTUP_SECONDS)
        if exit_during_wait:
            wait = s._route_ready.wait
            def exit_on_wait(timeout):
                exit_now.set()
                return wait(timeout)
            monkeypatch.setattr(s._route_ready, 'wait', exit_on_wait)
        else:
            # Simulate an already slow launch, leaving half a second to listen.
            offset = s._requested_at['card-a'] + wrist.STARTUP_SECONDS - .5 - time.monotonic()
            monkeypatch.setattr(wrist, 'time', NS(monotonic=lambda: time.monotonic() + offset))
        started = time.monotonic()
        s.add('card-b', 'right')
        elapsed = time.monotonic() - started
        assert s._proc is None and not s.healthy()
        assert elapsed < wrist.ROUTE_TIMEOUT_SECONDS
        error = s.info('card-a', 'left')['streams']['rgb']['error']
        if exit_during_wait:
            assert 'worker exited during startup' in error and 'exitcode' in error
        else:
            assert elapsed >= .45
            assert error == 'Camera route listener startup timed out'
    finally:
        s.close()


def test_wrong_route_revision_is_not_an_ack_or_a_timeout(monkeypatch):
    s = wrist.WristCameraSession('robot', descriptor(), profiles())
    monkeypatch.setattr(wrist, '_capture_worker', partial(_routing_worker, wrong_revision=True))
    try:
        s.add('card-a', 'left')
        s.add('card-b', 'right')
        assert s._proc is None and not s.healthy()
        assert s.info('card-a', 'left')['streams']['rgb']['error'] == 'Camera route revision mismatch'
    finally:
        s.close()


def test_route_timeout_closes_unresponsive_child_and_allows_restart(monkeypatch):
    s = wrist.WristCameraSession('robot', descriptor(), profiles())
    received = s._ctx.Value('d', 0.)
    monkeypatch.setattr(wrist, '_capture_worker', partial(_routing_worker, withhold_ack=received))
    try:
        s.add('card-a', 'left')
        _wait_for_routing_worker(s)
        started = time.monotonic()
        s.add('card-b', 'right')
        elapsed = time.monotonic() - started
        assert wrist.ROUTE_TIMEOUT_SECONDS == 2.
        assert started <= received.value < started + wrist.ROUTE_TIMEOUT_SECONDS
        assert wrist.ROUTE_TIMEOUT_SECONDS - .05 <= elapsed < wrist.ROUTE_TIMEOUT_SECONDS + 2.
        assert s._proc is None
        assert not s.healthy()
        info = s.info('card-a', 'left')
        assert info['state'] == 'error'
        assert info['streams']['rgb']['error'] == 'Camera route update timed out'
        s.remove('card-b')
        s.add('card-a', 'left')
        _wait_for_routing_worker(s)
        assert s._proc.is_alive()
    finally:
        s.close()


def test_real_session_add_remove_routes_keeps_shared_process(monkeypatch):
    monkeypatch.setattr(wrist, '_capture_worker', _routing_worker)
    s = wrist.WristCameraSession('robot', descriptor(), profiles())
    try:
        s.add('card-a', 'left')
        process = s._proc
        s.add('card-b', 'right')
        assert s.healthy() and s.routes == {'card-a': 'left', 'card-b': 'right'}
        s.remove('card-a')
        assert s._revision == 2
        assert s._proc is process and process.is_alive()
        assert s.routes == {'card-b': 'right'}
        s.remove('card-b')
        assert s._proc is None
    finally:
        s.close()


@pytest.mark.parametrize('elapsed,last,expected', [(1., None, 'loading'), (2., 101.5, 'running'), (12., None, 'error')])
def test_session_first_frame_readiness(monkeypatch, elapsed, last, expected):
    s = wrist.WristCameraSession('robot', descriptor(), profiles())
    s.routes, s._requested_at = {'card-a': 'left'}, {'card-a': 100.}
    s._proc = NS(is_alive=lambda: True)
    s._status = {'last_frame': {} if last is None else {'rgb': last, 'depth': last}}
    monkeypatch.setattr(wrist.time, 'monotonic', lambda: 100. + elapsed)
    assert s.info('card-a', 'left')['state'] == expected


def test_missing_dds_profile_never_opens_usb_and_reports_error(capture, monkeypatch):
    monkeypatch.setattr(wrist, 'DDS_PROFILE', '/nonexistent/dds-profile.xml')
    capture.run()
    assert 'Missing loopback-only DDS profile' in capture.statuses.get_nowait()['error']
    assert not capture.published


@pytest.mark.parametrize('last_frames,expected', [({}, False), ({'rgb': 101., 'depth': 101.}, False),
                                                 ({'rgb': 112.}, True)])
def test_health_recovers_a_stalled_pipeline_without_interrupting_a_fresh_sibling(monkeypatch, last_frames, expected):
    s = wrist.WristCameraSession('robot', descriptor(), profiles())
    s.routes, s._requested_at = {'card-a': 'left'}, {'card-a': 100.}
    s._proc = NS(is_alive=lambda: True)
    s._status = {'last_frame': last_frames}
    monkeypatch.setattr(wrist.time, 'monotonic', lambda: 112.)
    assert s.healthy() is expected



def test_side_relabel_replaces_existing_publishers_between_frames(capture):
    capture.hooks['frame_count'] = 2
    calls = []
    def wait():
        calls.append(True)
        if len(calls) == 2:
            capture.update({'card-a': 'right', 'card-b': 'right'})
    capture.hooks['wait'] = wait
    capture.run()
    topics = [topic for topic, msg in capture.published]
    assert topics[:4] == ['/robot/wrist_camera/card_a/left_rgb', '/robot/wrist_camera/card_b/right_rgb',
                          '/robot/wrist_camera/card_a/left_depth', '/robot/wrist_camera/card_b/right_depth']
    assert topics[4:] == ['/robot/wrist_camera/card_a/right_rgb', '/robot/wrist_camera/card_b/right_rgb',
                          '/robot/wrist_camera/card_a/right_depth', '/robot/wrist_camera/card_b/right_depth']


def test_camera_calibration_uses_the_same_side_specific_output_topics():
    s = wrist.WristCameraSession('robot', descriptor(), profiles())
    info = s.info('card-a', 'left')
    assert [v['topic'] for v in info['camera_info']] == [
        '/robot/wrist_camera/card_a/left_rgb', '/robot/wrist_camera/card_a/left_depth']
