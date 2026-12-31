"""Existing three cards share one calibrated depth producer; no hardware."""
import ast
from copy import deepcopy
from pathlib import Path
from types import SimpleNamespace as NS
import pytest

from test_tianyi_body_mount import source, emit, STAMP, m


class Display:
    def __init__(self, name, topic, fmt):
        self.name, self.topic, self.fmt = name, topic, fmt
        self.starts = self.stops = 0
    def get_tool(self):
        return dict(name=self.name, type='sensor', inputSchema={},
                    topic_out=[dict(topic=self.topic, format=self.fmt)])
    def start(self): self.starts += 1
    def stop(self): self.stops += 1
    def dispatch(self, action, args): return dict(angular_velocity=dict(x=1.))


def test_depth_is_published_on_original_topic_with_matching_camera_info(source):
    depth = next(p for p in source._outputs() if p['format'] == 'image/depth-zlib')
    assert depth['topic'] == '/test/camera/head/depth'
    assert source._declarations()[1]['topic'] == depth['topic']
    emit(source)
    assert [t for t, _ in source.events if t.endswith('/depth')] == [depth['topic']]
    assert '/test/camera/rgbd/depth' not in source.pub_node.publishers


def test_changed_depth_optics_stop_the_public_card_before_next_pair(source):
    from test_tianyi_rgbd_camera import info

    source.clients.clear(); source.client_epochs.clear()
    source.sub_node.get_clock = lambda: NS(now=lambda: NS(nanoseconds=STAMP - 1))
    card = m.RgbdInputCard(source, 'depth')
    card.start()
    for kind in ('color', 'depth'):
        source._info(kind, info(frame='head_optical'))
    header = NS(frame_id='head_optical', stamp=NS(sec=STAMP // 10**9, nanosec=STAMP % 10**9))
    color = NS(header=header, width=640, height=480, step=1920, encoding='bgr8',
               data=bytes(1920 * 480))
    depth = NS(header=header, width=640, height=480, step=1280, encoding='16UC1',
               is_bigendian=False, data=bytes(1280 * 480))
    source._image('color', color)
    source._image('depth', depth)
    source._work()
    before = card.dispatch('info', {})
    assert before['state'] == 'running'

    source._info('depth', info(focal=500, frame='head_optical'))
    source._image('depth', depth)
    after = card.dispatch('info', {})
    assert after['state'] == 'unavailable'
    assert 'calibration changed' in after['error']
    assert after['camera_info'] == before['camera_info']
    assert source.pending.empty()
    assert [topic for topic, _ in source.events].count(source.depth_topic) == 1


def test_original_three_cards_distribute_ports_without_new_depth_port(source):
    assert hasattr(m, 'RgbdInputCard')
    rgb = m.RgbdInputCard(source, 'color', Display('camera_head', '/test/camera/head', 'image/jpeg'))
    depth = m.RgbdInputCard(source, 'depth')
    imu = m.RgbdInputCard(source, 'imu', Display('imu', '/test/state/imu', 'data/json'))
    tools = [card.get_tool() for card in (rgb, depth, imu)]
    assert [t['name'] for t in tools] == ['camera_head', 'camera_depth', 'imu']
    assert [p['topic'] for p in tools[1]['topic_out']] == ['/test/camera/head/depth']
    assert tools[0]['topic_out'] == [dict(topic='/test/camera/head', format='image/jpeg',
                                        description='配准相机数据')]
    assert tools[0]['camera_info'][0]['topic'] == '/test/camera/head'
    assert '/test/camera/rgbd/color' not in source.pub_node.publishers
    assert [p['format'] for p in tools[2]['topic_out']] == ['data/json', 'sensor/imu']
    assert tools[0]['camera_info'][0]['K'] == tools[1]['camera_info'][0]['K']
    assert tools[0]['camera_info'][0]['id'] == tools[1]['camera_info'][0]['id']
    assert imu.dispatch('read', {}) == dict(angular_velocity=dict(x=1.))


def test_card_start_stop_keeps_sibling_owner_and_is_idempotent(source):
    assert hasattr(m, 'RgbdInputCard')
    source.clients.clear(); source.client_epochs.clear()
    source.sub_node.get_clock = lambda: NS(now=lambda: NS(nanoseconds=STAMP-1))
    display = Display('camera_head', '/test/camera/head', 'image/jpeg')
    rgb, depth = m.RgbdInputCard(source, 'color', display), m.RgbdInputCard(source, 'depth')
    rgb.start(); rgb.start(); depth.start()
    assert display.starts == 1
    assert source.running
    rgb.stop(); rgb.stop()
    assert display.stops == 1 and source.running
    assert rgb.dispatch('info', {})['state'] == 'idle'
    emit(source)
    assert depth.dispatch('info', {})['state'] == 'running'
    depth.stop()
    assert not source.running


def test_stopped_rgb_does_not_publish_but_shared_depth_keeps_original_header(source):
    assert hasattr(m, 'RgbdInputCard')
    source.clients.clear(); source.client_epochs.clear()
    source.sub_node.get_clock = lambda: NS(now=lambda: NS(nanoseconds=STAMP-1))
    rgb, depth = m.RgbdInputCard(source, 'color'), m.RgbdInputCard(source, 'depth')
    rgb.start(); depth.start(); rgb.stop()
    emit(source)
    images = [(t, msg) for t, msg in source.events if not t.endswith('/body_mount')]
    assert [t for t, _ in images] == ['/test/camera/head/depth']
    assert m._stamp(images[0][1]) == STAMP
    assert images[0][1].header.frame_id == source.geometry['frame_id']


def test_bundle_registers_existing_cards_and_private_source_only():
    root = Path(__file__).resolve().parents[1]
    tree = ast.parse((root/'x-humanoid/tianyi2.0/main.py').read_text())
    bundle = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == 'TianyiDeviceBundle')
    init = ast.unparse(next(n for n in bundle.body if isinstance(n, ast.FunctionDef) and n.name == '__init__'))
    assert 'RgbdInputCard' in init
    assert init.count('shared_source=rgbd_source') == 2
    assert 'self._plugins.append(RgbdCameraPlugin(' not in init
    assert 'name: camera_rgbd' not in (root/'x-humanoid/tianyi2.0/driver.yaml').read_text()


def test_restarting_depth_cannot_publish_a_pre_restart_capture(source):
    assert hasattr(m, 'RgbdInputCard')
    source.clients.clear(); source.client_epochs.clear()
    now = [STAMP-1]
    source.sub_node.get_clock = lambda: NS(now=lambda: NS(nanoseconds=now[0]))
    rgb, depth = m.RgbdInputCard(source, 'color'), m.RgbdInputCard(source, 'depth')
    rgb.start(); depth.start(); depth.stop()
    now[0] = STAMP+1
    depth.start()
    original = source.color_pub.publish
    def color(message):
        original(message)
        source.stop_event.set()
    source.color_pub.publish = color
    emit(source)
    assert not any(t == '/test/camera/head/depth' for t, _ in source.events)
    emit(source, STAMP+2)
    depths = [msg for t, msg in source.events if t == '/test/camera/head/depth']
    assert len(depths) == 1 and m._stamp(depths[0]) == STAMP+2


def imu_display(monkeypatch, publish, shared_source=None):
    import json, threading, time, sys
    tree = ast.parse((Path(__file__).resolve().parents[1]/'x-humanoid/tianyi2.0/device.py').read_text())
    cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == 'ImuPlugin')
    subscriptions = []
    class Node:
        def __init__(self, *a, **kw): pass
        def create_publisher(self, *a): return NS(publish=publish)
        def create_subscription(self, *a):
            subscriptions.append(a)
            return object()
    scope = dict(Node=Node, _LOW_LAT_QOS=object(), String=lambda **kw: NS(**kw),
                 _JsonSensor=type('Sensor', (), {}), threading=threading, time=time, json=json)
    exec(compile(ast.Module(body=[cls], type_ignores=[]), 'ImuPlugin', 'exec'), scope)
    ros = NS(ctx_tianyi=None, ctx_core=None, executor_tianyi=NS(add_node=lambda n: None),
             executor_core=NS(add_node=lambda n: None))
    monkeypatch.setitem(sys.modules, 'sensor_msgs.msg', NS(Imu=object))
    return scope['ImuPlugin']({}, 'test', ros, shared_source=shared_source), subscriptions


def test_original_imu_display_restart_joins_snapshot_and_reuses_subscriptions(monkeypatch):
    import threading
    entered = threading.Event()
    display, subscriptions = imu_display(monkeypatch, lambda msg: entered.set())
    try:
        display.start(); first = display._pub_thread
        assert entered.wait(1)
        display.stop()
        assert not first.is_alive()
        display.start(); display.start()
        assert len(subscriptions) == 2
    finally:
        display.stop()


def test_shared_depth_retains_original_configured_rate(source, monkeypatch):
    from test_tianyi_rgbd_camera import info
    monkeypatch.setattr(m.time, 'time_ns', lambda: 1_250_000_000)
    ros = NS(ctx_tianyi=source._body_context, ctx_core=None, executor_tianyi=NS(add_node=lambda n: None),
             executor_core=NS(add_node=lambda n: None))
    shared = m.RgbdCameraPlugin({'imu_enabled': False, 'hz': 8}, 'rate', ros)
    shared.running = shared.registered = True
    shared.clients = {'color': 0, 'depth': 0}
    shared.client_epochs = {'color': None, 'depth': None}
    shared.infos = {'color': info(), 'depth': info()}
    sampled = []
    try:
        for stamp in (1_000_000_000, 1_100_000_000, 1_125_000_000, 1_250_000_000):
            msg = NS(width=640, height=480, header=NS(frame_id='optical',
                stamp=NS(sec=stamp//10**9, nanosec=stamp%10**9)))
            shared._image('color', msg); shared._image('depth', msg)
            if not shared.pending.empty(): sampled.append(m._stamp(shared.pending.get_nowait()['depth'][0]))
        assert sampled == [1_000_000_000, 1_125_000_000, 1_250_000_000]
    finally:
        shared.stop()
        shared._source_context.try_shutdown()
        shared._source_spin.join(timeout=1)


def test_queued_frame_cannot_cross_depth_restart_even_with_tolerated_clock_skew(source):
    import numpy as np
    from test_tianyi_rgbd_camera import info
    source.clients.clear(); source.client_epochs.clear()
    now = [STAMP]
    source.sub_node.get_clock = lambda: NS(now=lambda: NS(nanoseconds=now[0]))
    rgb, depth = m.RgbdInputCard(source, 'color'), m.RgbdInputCard(source, 'depth')
    rgb.start(); depth.start()
    source.infos = {kind: info(frame='head_optical') for kind in ('color', 'depth')}
    stamp = STAMP+20_000_000
    header = NS(frame_id='head_optical', stamp=NS(sec=stamp//10**9, nanosec=stamp%10**9))
    color = NS(header=deepcopy(header), encoding='bgr8', width=640, height=480, step=1920,
               data=np.zeros((480,640,3), np.uint8).tobytes())
    measured = NS(header=deepcopy(header), encoding='16UC1', is_bigendian=False,
                  width=640, height=480, step=1280, data=np.ones((480,640), '<u2').tobytes())
    source._image('color', color); source._image('depth', measured)
    depth.stop(); now[0] += 1_000_000; depth.start()
    original = source.color_pub.publish
    def publish(message):
        original(message); source.stop_event.set()
    source.color_pub.publish = publish
    source._work()
    assert not any(t == '/test/camera/head/depth' for t, _ in source.events)


@pytest.mark.parametrize('kind', ['color', 'depth'])
def test_image_info_reports_unavailable_until_real_calibration_and_capture(source, kind):
    card = m.RgbdInputCard(source, kind)
    card.running = True
    source.geometry = None
    source.registered = False
    source.count = 0
    status = card.dispatch('info', {})
    assert status['state'] == 'unavailable'
    assert status['camera_info'] == []
    assert status['reason']


def test_start_waits_through_transient_parameter_error_for_real_metadata(source):
    import threading, time
    source.clients.clear(); source.client_epochs.clear()
    source.sub_node.get_clock = lambda: NS(now=lambda: NS(nanoseconds=STAMP-1))
    geometry = source.geometry
    source.geometry = None
    source.registered = False
    source.count = 0
    source.error = 'temporary parameter service failure'
    depth = m.RgbdInputCard(source, 'depth')
    def ready():
        time.sleep(.02)
        with source.lock:
            source.geometry = geometry
            source.registered = True
            source.error = None
        emit(source)
    worker = threading.Thread(target=ready)
    worker.start()
    try:
        status = depth.dispatch('start', {})
        assert status['state'] == 'running'
        assert status['camera_info'][0]['topic'] == '/test/camera/head/depth'
    finally:
        worker.join()


def test_full_source_restart_cannot_use_previous_capture_count_as_ready(source):
    source.clients.clear(); source.client_epochs.clear()
    source.sub_node.get_clock = lambda: NS(now=lambda: NS(nanoseconds=STAMP-1))
    geometry, work = source.geometry, source._work
    source.count = 17
    source.stop()
    source._work = lambda: None
    depth = m.RgbdInputCard(source, 'depth')
    depth.start(); source.worker.join()
    source._work = work
    source.geometry, source.registered = geometry, True
    assert depth.dispatch('info', {})['state'] == 'unavailable'
    emit(source)
    assert depth.dispatch('info', {})['state'] == 'running'


def test_no_image_sidecar_is_emitted_when_only_imu_card_is_active(source, monkeypatch):
    import queue
    source.clients.clear(); source.client_epochs.clear()
    source.sub_node.get_clock = lambda: NS(now=lambda: NS(nanoseconds=STAMP-1))
    source.acquire('imu')
    original = source.pending.get
    def next_pair(**kwargs):
        if source.pending.empty():
            source.stop_event.set()
            raise queue.Empty
        return original(**kwargs)
    monkeypatch.setattr(source.pending, 'get', next_pair)
    emit(source)
    assert source.events == []


def test_imu_display_stop_waits_for_inflight_raw_publish(monkeypatch):
    import threading
    entered, finish, stopped = (threading.Event() for _ in range(3))
    published = []
    def publish(msg):
        entered.set()
        assert finish.wait(2)
        published.append(msg)
    display, _ = imu_display(monkeypatch, publish)
    display._running = True
    msg = NS(header=NS(stamp=NS(sec=1, nanosec=0)), linear_acceleration=NS(x=1., y=2., z=3.))
    callback = threading.Thread(target=display._on_camera_accel, args=(msg,))
    def stop():
        display.stop(); stopped.set()
    closer = threading.Thread(target=stop)
    callback.start()
    try:
        assert entered.wait(1)
        closer.start()
        assert not stopped.wait(.05)
    finally:
        finish.set(); callback.join(1)
        if closer.ident is not None: closer.join(1)
    assert stopped.is_set()
    before = len(published)
    display._on_camera_accel(msg)
    assert len(published) == before


def test_stalled_image_publish_does_not_block_chassis_brake(source):
    import threading
    from test_tianyi_loco_servo import load_bundle

    depth = m.RgbdInputCard(source, 'depth')
    source.clients.clear(); source.client_epochs.clear()
    source.sub_node.get_clock = lambda: NS(now=lambda: NS(nanoseconds=STAMP-1))
    depth.start()
    reached = threading.Event()
    chassis = NS(get_tool=lambda: {'name': 'chassis_raw', 'type': 'actuator'},
                 dispatch=lambda action, args: reached.set())
    bundle = load_bundle()({'plugins': {}}, 'test', None, None)
    bundle._plugins = [depth, chassis]
    bundle.start_all()

    writing, resume = threading.Event(), threading.Event()
    original = source.depth_pub.publish
    def stalled_publish(msg):
        writing.set()
        resume.wait()
        return original(msg)
    source.depth_pub.publish = stalled_publish
    sender = threading.Thread(target=emit, args=(source,))
    stopping = threading.Thread(target=depth.stop)
    brake = threading.Thread(target=bundle.dispatch, args=('chassis_raw', {'action': 'brake'}))
    sender.start()
    try:
        assert writing.wait(2)
        stopping.start()
        brake.start()
        assert reached.wait(1)
    finally:
        resume.set()
        sender.join(2)
        if stopping.ident is not None:
            stopping.join(2)
        if brake.ident is not None:
            brake.join(2)


def test_depth_requires_own_accepted_output_after_each_start(source):
    source.clients.clear(); source.client_epochs.clear()
    source.sub_node.get_clock = lambda: NS(now=lambda: NS(nanoseconds=STAMP-1))
    rgb, depth = m.RgbdInputCard(source, 'color'), m.RgbdInputCard(source, 'depth')
    rgb.start()
    depth.start()
    accepted = source.depth_pub.publish
    emit(source)
    assert depth.dispatch('info', {})['state'] == 'running'
    depth.stop()
    depth.start()
    assert depth.dispatch('info', {})['state'] == 'unavailable'
    def drop(_msg):
        source.stop_event.set()
        return False
    source.depth_pub.publish = drop
    emit(source, STAMP+1)
    assert rgb.dispatch('info', {})['state'] == 'running'
    result = depth.dispatch('info', {})
    assert result['state'] == 'unavailable'
    assert not result['source_status']['first_calibrated_output']
    assert result['source_status']['streams']['last_depth_timing'] is None
    source.depth_pub.publish = accepted
    emit(source, STAMP+2)
    assert depth.dispatch('start', {})['state'] == 'running'


def test_failed_first_depth_publish_keeps_source_waiting(source):
    def drop(_msg):
        source.stop_event.set()
        return False
    source.clients.clear(); source.client_epochs.clear()
    source.sub_node.get_clock = lambda: NS(now=lambda: NS(nanoseconds=STAMP-1))
    depth = m.RgbdInputCard(source, 'depth')
    depth.start()
    source.depth_pub.publish = drop
    emit(source)
    result = depth.dispatch('info', {})
    assert result['state'] == 'unavailable'
    assert source.count == 0
    assert source.last_publish_ns is None


def test_retry_after_capture_mount_setup_failed(source, monkeypatch):
    source.stop()
    source.clients.clear(); source.client_epochs.clear()
    source.sub_node.get_clock = lambda: NS(now=lambda: NS(nanoseconds=STAMP-1))
    depth = m.RgbdInputCard(source, 'depth')
    constructor = m._TianyiBodyMount
    attempts = []
    def attach(*args, **kwargs):
        attempts.append(1)
        if len(attempts) == 1:
            raise RuntimeError('failed to initialize capture TF')
        return constructor(*args, **kwargs)
    monkeypatch.setattr(m, '_TianyiBodyMount', attach)
    with pytest.raises(RuntimeError, match='initialize capture TF'):
        depth.start()
    assert not source.running
    assert 'depth' not in source.clients
    depth.stop()
    depth.start()
    assert source.running and source.worker.is_alive() and len(attempts) == 2


def test_source_retry_preserves_successful_endpoint_registrations(source, monkeypatch):
    from test_tianyi_rgbd_imu import CameraContext
    ros = NS(ctx_tianyi=CameraContext(), ctx_core=None, executor_core=NS(add_node=lambda n: None))
    fresh = m.RgbdCameraPlugin({'imu_enabled': False}, 'retry', ros)
    fresh.sub_node.get_clock = lambda: NS(now=lambda: NS(nanoseconds=STAMP-1))
    card = m.RgbdInputCard(fresh, 'depth')
    original = fresh.sub_node.create_subscription
    subscribed = []
    failed = []
    def subscribe(msg_type, topic, *args):
        if not failed and topic.endswith('/depth/image_raw'):
            failed.append(topic)
            raise RuntimeError('failed to subscribe')
        subscribed.append(topic)
        return original(msg_type, topic, *args)
    monkeypatch.setattr(fresh.sub_node, 'create_subscription', subscribe)
    try:
        with pytest.raises(RuntimeError, match='failed to subscribe'):
            card.start()
        card.start()
        assert len(subscribed) == len(set(subscribed)) == 4
    finally:
        fresh.stop()
        ros.ctx_tianyi.try_shutdown()
        fresh._source_spin.join(2)


def test_partial_mount_executor_setup_releases_its_publisher(source, monkeypatch):
    from test_tianyi_rgbd_imu import CallbackExecutor

    source.stop()
    previous = len(source.pub_node.destroyed)
    def fail(_executor, _node):
        raise RuntimeError('cannot attach mount TF node')
    monkeypatch.setattr(CallbackExecutor, 'add_node', fail)
    with pytest.raises(RuntimeError, match='cannot attach mount TF node'):
        source.start()
    assert len(source.pub_node.destroyed) == previous + 1


def test_cancelled_start_cannot_report_replacement_depth_as_ready(source, monkeypatch):
    import threading

    source.clients.clear(); source.client_epochs.clear()
    source.sub_node.get_clock = lambda: NS(now=lambda: NS(nanoseconds=STAMP-1))
    rgb, depth = m.RgbdInputCard(source, 'color'), m.RgbdInputCard(source, 'depth')
    rgb.start()
    waiting, resume = threading.Event(), threading.Event()
    def wait_for_restart(_delay):
        waiting.set()
        resume.wait(2)
    monkeypatch.setattr(m.time, 'sleep', wait_for_restart)
    result = []
    starter = threading.Thread(target=lambda: result.append(depth.dispatch('start', {})))
    starter.start()
    try:
        assert waiting.wait(2)
        depth.stop()
        depth.start()
        emit(source)
    finally:
        resume.set()
        starter.join(2)
    assert result[0]['state'] == 'idle'
    assert depth.dispatch('info', {})['state'] == 'running'


@pytest.mark.parametrize('kind', ['color', 'depth'])
def test_public_card_keeps_streaming_without_other_hardware_images(source, monkeypatch, kind):
    import queue
    from test_tianyi_rgbd_camera import info

    now = [STAMP]
    monkeypatch.setattr(m.time, 'time_ns', lambda: now[0])
    source.sub_node.get_clock = lambda: NS(now=lambda: NS(nanoseconds=now[0]-1))
    source.clients.clear(); source.client_epochs.clear()
    cards = {name: m.RgbdInputCard(source, name) for name in ('color', 'depth')}
    for name, card in cards.items():
        card.start()
        source._info(name, info(frame='head_optical'))
    take = source.pending.get

    def drain(*args, **kwargs):
        if not args and source.pending.empty():
            source.stop_event.set()
            raise queue.Empty
        return take(*args, **kwargs)
    monkeypatch.setattr(source.pending, 'get', drain)
    other = 'depth' if kind == 'color' else 'color'
    width_bytes = {'color': 1920, 'depth': 1280}
    for index in range(11):
        now[0] = STAMP + 10_000_000 + index * 125_000_000
        stamp = now[0] - 10_000_000
        for name in ((other, kind) if index == 0 else (kind,)):
            image = NS(width=640, height=480, step=width_bytes[name], data=bytes(width_bytes[name]*480),
                       encoding='bgr8' if name == 'color' else '16UC1', is_bigendian=False,
                       header=NS(frame_id='head_optical', stamp=NS(sec=stamp//10**9, nanosec=stamp%10**9)))
            source._image(name, image)
        source.stop_event.clear()
        source._work()
    produced = [m._stamp(msg) for topic, msg in source.events if topic == getattr(source, kind+'_topic')]
    assert produced == [STAMP + index * 125_000_000 for index in range(11)]
    assert cards[kind].dispatch('info', {})['state'] == 'running'
    assert cards[other].dispatch('info', {})['state'] == 'unavailable'


@pytest.mark.parametrize('first,second', [('color', 'depth'), ('depth', 'color')])
def test_staggered_card_start_and_hardware_resume_select_matching_captures(source, monkeypatch, first, second):
    from test_tianyi_rgbd_camera import info

    now = [STAMP]
    monkeypatch.setattr(m.time, 'time_ns', lambda: now[0])
    source.sub_node.get_clock = lambda: NS(now=lambda: NS(nanoseconds=now[0]-1))
    source.clients.clear(); source.client_epochs.clear()
    source.frame_interval_ns = 125_000_000
    source.acquire(first)
    source.infos = {kind: info(frame='head_optical') for kind in (first, second)}
    sampled = {kind: [] for kind in (first, second)}
    for index in range(66):
        now[0] = STAMP + index * 33_333_333
        if index == 2:
            source.acquire(second)
        for kind in (first, second):
            if kind == second and 20 <= index < 42:
                continue
            # The depth header is 1 ms ahead of RGB on this synchronized camera.
            stamp = now[0] + (1_000_000 if kind == 'depth' else 0)
            image = NS(width=640, height=480, header=NS(frame_id='head_optical',
                       stamp=NS(sec=stamp//10**9, nanosec=stamp%10**9)))
            source._image(kind, image)
        if not source.pending.empty():
            for kind, (msg, _) in source.pending.get_nowait().items():
                sampled[kind].append(m._stamp(msg))
    assert len(sampled[first]) == 17
    for begin, end in ((4, 20), (44, 65)):
        stamps = [s for s in sampled[second] if STAMP + begin*33_333_333 <= s < STAMP + end*33_333_333]
        assert len(stamps) >= 3
        assert all(min(abs(s-t) for t in sampled[first]) <= 1_000_000 for s in stamps)


@pytest.mark.parametrize('color_period', [1, 4])
def test_unsynchronized_input_keeps_every_fresh_capture(source, monkeypatch, color_period):
    from test_tianyi_rgbd_camera import info

    now = [STAMP]
    monkeypatch.setattr(m.time, 'time_ns', lambda: now[0])
    source.frame_interval_ns = 125_000_000
    source.infos = {kind: info(frame='head_optical') for kind in ('color', 'depth')}
    sampled = []
    for index in range(12):
        now[0] = STAMP + index * 125_000_000
        for kind in (('depth', 'color') if index % color_period == 0 else ('depth',)):
            capture = now[0] + (40_000_000 if kind == 'color' else 0)
            image = NS(width=640, height=480, header=NS(frame_id='head_optical',
                       stamp=NS(sec=capture//10**9, nanosec=capture%10**9)))
            source._image(kind, image)
        batch = source.pending.get_nowait()
        if 'color' in batch:
            sampled.append(m._stamp(batch['color'][0]))
    assert sampled == [STAMP + 40_000_000 + i*125_000_000 for i in range(0, 12, color_period)]


@pytest.mark.parametrize('active,inactive', [('color', 'depth'), ('depth', 'color')])
def test_inactive_native_image_geometry_cannot_stop_active_card(source, active, inactive):
    from test_tianyi_rgbd_camera import info

    source.clients.clear(); source.client_epochs.clear()
    source.sub_node.get_clock = lambda: NS(now=lambda: NS(nanoseconds=STAMP-1))
    active_card = m.RgbdInputCard(source, active)
    active_card.start()
    for kind in (active, inactive):
        source._info(kind, info(frame='head_optical'))
    header = NS(frame_id='head_optical', stamp=NS(sec=STAMP//10**9, nanosec=STAMP%10**9))
    bad = NS(width=320, height=240, header=deepcopy(header))
    bad.header.frame_id = 'other_lens'
    source._image(inactive, bad)
    assert source.running and source.error is None
    good = NS(width=640, height=480, header=header, encoding='bgr8' if active == 'color' else '16UC1',
              step=1920 if active == 'color' else 1280, is_bigendian=False)
    good.data = bytes(good.step * good.height)
    source._image(active, good)
    pub = getattr(source, active+'_pub')
    publish = pub.publish
    def finish(msg):
        publish(msg)
        source.stop_event.set()
    pub.publish = finish
    source._work()
    assert active_card.dispatch('info', {})['source_status']['state'] == 'available'

    source._info(inactive, info(focal=500, frame='head_optical'))
    source._image(inactive, bad)
    assert not source.running and 'calibration changed' in source.error


@pytest.mark.parametrize('missing', ['color', 'depth'])
def test_single_missing_hardware_capture_does_not_shift_future_rgbd_pairs(source, monkeypatch, missing):
    from test_tianyi_rgbd_camera import info

    now = [STAMP]
    monkeypatch.setattr(m.time, 'time_ns', lambda: now[0])
    source.frame_interval_ns = 125_000_000
    source.infos = {kind: info(frame='head_optical') for kind in ('color', 'depth')}
    sampled = {'color': [], 'depth': []}
    for tick in range(41):
        now[0] = STAMP + tick * 33_333_333
        for kind in ('color', 'depth'):
            if kind == missing and tick == 4:
                continue
            capture = now[0] + (1_000_000 if kind == 'depth' else 0)
            image = NS(width=640, height=480, header=NS(frame_id='head_optical',
                       stamp=NS(sec=capture//10**9, nanosec=capture%10**9)))
            source._image(kind, image)
        if not source.pending.empty():
            for kind, (img, _) in source.pending.get_nowait().items():
                sampled[kind].append(m._stamp(img))

    healthy = 'depth' if missing == 'color' else 'color'
    assert len(sampled[healthy]) == 11
    cutoff = STAMP + 12 * 33_333_333
    healthy_stamps = [s for s in sampled[healthy] if s >= cutoff]
    assert len(healthy_stamps) == 8
    assert all(min(abs(s - t) for t in sampled[missing]) <= 1_000_000 for s in healthy_stamps)
    for stamps in sampled.values():
        assert all(b-a >= source.frame_interval_ns for a, b in zip(stamps, stamps[1:]))
