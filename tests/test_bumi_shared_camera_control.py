"""Exercise private card control across the real parent/child capture boundary."""
import importlib.util
import json
from pathlib import Path
import sys
import threading
from types import SimpleNamespace as NS

import pytest

ROOT = Path(__file__).resolve().parents[1]
_spec = importlib.util.spec_from_file_location('bumi_control_capture_fixture',
    ROOT / 'tests/bumi_visual_odometry/test_bundle_hook.py')
_fixture = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(_fixture)
capture = _fixture.capture


def parent_control(device):
    parent = device.CameraPlugin.__new__(device.CameraPlugin)
    parent._namespace = 'robot'
    parent._body_imu_calibration = None
    parent._color_topic, parent._depth_topic = '/robot/camera/color', '/robot/camera/depth'
    parent._intrinsics = {}
    parent._rgbd_status = dict(ready=False, camera_info=[], error='awaiting calibrated capture')
    parent._cards = {'camera', 'depth'}
    parent._capture_readers = 0
    parent._frame_node = NS(clear=lambda: None)
    parent._proc = NS(poll=lambda: None)
    parent._lifecycle_lock = threading.RLock()
    parent._intrinsics_lock = threading.Lock()
    parent._control_condition = threading.Condition()
    parent._control_generation = 0
    parent._activations = dict(camera=0, depth=0, imu=0, visual_odometry=0, vision_capture=0)
    parent._stop_generations = dict.fromkeys(parent._activations, 0)
    parent._acked_generation = -1
    parent._control_packet = None
    return parent


def test_parent_consumes_all_imu_status_but_logs_transitions_and_sparse_samples(monkeypatch,capsys):
    device = _fixture._load_device(monkeypatch)
    parent = parent_control(device)
    finished,release = threading.Event(),threading.Event()
    workers=[]
    real_thread=threading.Thread
    def lines():
        for i in range(1,104):
            state='unavailable' if i in (101,102) else 'ready'
            packet=dict(state=state,reason=None if state=='ready' else 'stale',
                        source='body_imu',activation=1,last_capture_ns=i)
            yield ('[camera_subprocess] IMU '+json.dumps(packet)+'\n').encode()
        finished.set()
        release.wait(2)
    proc=NS(stdout=lines(),poll=lambda:None)
    monkeypatch.setattr(device.subprocess,'Popen',lambda *a,**kw:proc)
    def thread(*args,**kwargs):
        worker=real_thread(*args,**kwargs);workers.append(worker);return worker
    monkeypatch.setattr(device.threading,'Thread',thread)
    try:
        parent._start_process()
        assert finished.wait(1)
        assert parent._rgbd_status['imu_status']['last_capture_ns']==103
        assert capsys.readouterr().out.count('[camera_subprocess] IMU ')==4
    finally:
        release.set()
        for worker in workers:worker.join(timeout=2)


def test_stop_waits_for_child_ack_after_inflight_depth_publish(capture, monkeypatch):
    device, state = capture
    parent = parent_control(device)
    pending = []
    sent = threading.Event()
    returned = threading.Event()
    timeline = []
    failures = []
    premature = []
    state.frame_limit = 3
    def send(message):
        pending[:] = [message]  # KEEP_LAST=1 transport
        sent.set()
    parent._cards_pub = NS(publish=send)
    def stop():
        try:
            parent.stop_card('depth')
            timeline.append('stop-returned')
            returned.set()
        except BaseException as error:
            failures.append(error)
    worker = threading.Thread(target=stop)
    def published(topic, message):
        if topic == '/robot/camera/depth':
            timeline.append('depth-publish')
            if not worker.ident:
                worker.start()
                assert sent.wait(1.)
                worker.join(.02)
                premature.append(returned.is_set())
        elif topic == '/robot/camera/cards_applied':
            if json.loads(message.data)['generation'] > 0:
                timeline.append('ack')
            parent._cards_applied(message)
    def spin(node):
        if pending:
            node.subscriptions['/robot/camera/cards_enabled'](pending.pop())
    state.on_publish, state.on_spin = published, spin
    try:
        device._camera_subprocess('robot')
    finally:
        if worker.ident:
            worker.join(1.)
    assert not failures
    assert premature == [False], 'stop returned while depth publication was still in flight'
    assert returned.is_set()
    assert timeline.index('depth-publish') < timeline.index('ack') < timeline.index('stop-returned')
    assert len(state.published['/robot/camera/depth']) == 1
    assert len(state.published['/robot/camera/color']) == 3
    assert parent._cards == {'camera'} and parent.is_running()


def test_parent_control_records_restart_even_when_transport_coalesces(monkeypatch):
    device = _fixture._load_device(monkeypatch)
    parent = parent_control(device)
    packets = []
    parent._cards_pub = NS(publish=lambda message: packets.append(json.loads(message.data)))
    parent._publish_cards()
    parent._cards.discard('depth')
    parent._publish_cards()
    # Model a timed-out stop followed by restart before the child drains ROS.
    parent.start_card('depth')
    assert packets[0]['enabled'] == packets[-1]['enabled']
    assert packets[-1]['generation'] > packets[0]['generation']
    assert packets[-1]['activations']['depth'] > packets[0]['activations']['depth']



def test_body_imu_stop_ack_waits_for_publish_and_restart_rejects_queued_reads(capture, monkeypatch):
    from test_bumi_body_imu import MOUNT, reading
    device,state=capture
    monkeypatch.setenv('BUMI_BODY_IMU_MOUNT',json.dumps(MOUNT))
    state.frame_limit=3
    workers=[]
    blocked=[]
    def control(node,generation,enabled,activation):
        node.subscriptions['/robot/camera/cards_enabled'](NS(data=json.dumps(dict(
            generation=generation, enabled=enabled,
            activations=dict(camera=0,depth=0,imu=activation)))))
    def publish(topic,message):
        if topic=='/robot/state/imu_calibrated' and not workers:
            previous=len(state.published['/robot/camera/cards_applied'])
            worker=threading.Thread(target=lambda:control(state.node,1,['camera','depth'],0))
            workers.append(worker)
            worker.start()
            worker.join(.02)
            blocked.append(len(state.published['/robot/camera/cards_applied'])==previous)
    state.on_publish=publish
    def spin(node):
        if state.iterations==1:
            body=state.send_imu
            body(NS(data=json.dumps(reading(10_030_000_000))))
            workers[0].join(1.)
            assert not workers[0].is_alive()
            assert json.loads(state.published['/robot/camera/cards_applied'][-1].data)['generation']==1
            body(NS(data=json.dumps(reading(10_035_000_000))))
            assert len(state.published['/robot/state/imu_calibrated'])==1
            control(node,2,['camera','depth','imu'],1)
            body(NS(data=json.dumps(reading(10_030_000_000))))  # queued before activation
            assert len(state.published['/robot/state/imu_calibrated'])==1
            body(NS(data=json.dumps(reading(10_040_000_000))))
            assert len(state.published['/robot/state/imu_calibrated'])==1  # cached SDK values
            body(NS(data=json.dumps(reading(10_045_000_000,angular_vel=[1.,2.,3.1]))))
            control(node,1,[],0)  # delayed control cannot retire this activation
            assert json.loads(state.published['/robot/camera/cards_applied'][-1].data)['generation']==2
    state.on_spin=spin
    device._camera_subprocess('robot')
    packets=[json.loads(m.data) for m in state.published['/robot/state/imu_calibrated']]
    assert blocked==[True]
    assert len(packets)==2 and packets[0]['stamp_ns']<packets[1]['stamp_ns']
    assert all('epoch' not in packet for packet in packets)
    assert packets[1]['stamp_ns']==10_045_000_000
    assert len(state.published['/robot/camera/color'])==3
    assert len(state.published['/robot/camera/depth'])==3


@pytest.mark.parametrize('dead', [False, True])
def test_unconfirmed_stop_reports_failure_and_keeps_sibling_owner(monkeypatch, dead):
    device = _fixture._load_device(monkeypatch)
    parent = parent_control(device)
    parent._proc = NS(poll=lambda: 1 if dead else None)
    parent._cards_pub = NS(publish=lambda message: None)
    wait = parent._wait_for_cards_applied
    parent._wait_for_cards_applied = lambda generation: wait(generation, timeout_s=.02)
    response = parent.dispatch('stop', {'_tool_name': 'depth'})
    assert response['state'] == 'error'
    assert 'confirmed' in response['error']
    assert parent._cards == {'camera'}
    assert parent._proc is not None  # A missing ACK cannot kill the sibling owner.
    info = parent.dispatch('info', {'_tool_name': 'depth'})
    assert info['state'] == ('idle' if dead else 'stopping')
    assert info['sourceRequestDisabled'] is True
    assert 'depth' not in parent._cards
    parent._cards_applied(NS(data=json.dumps(parent._control_packet)))
    assert parent.dispatch('info', {'_tool_name': 'depth'})['state'] == 'idle'


def test_old_ack_cannot_confirm_newer_stop(monkeypatch):
    device = _fixture._load_device(monkeypatch)
    parent = parent_control(device)
    parent._cards_pub = NS(publish=lambda message: None)
    parent._publish_cards()
    old_packet = parent._control_packet
    parent._cards.remove('depth')
    parent._publish_cards()
    parent._cards_applied(NS(data=json.dumps(old_packet)))
    assert parent._acked_generation < parent._control_generation
    parent._cards_applied(NS(data=json.dumps(parent._control_packet)))
    parent._wait_for_cards_applied(parent._control_generation, timeout_s=.01)


def test_body_imu_stop_waits_for_its_inflight_json_publish(monkeypatch):
    device = _fixture._load_device(monkeypatch)
    node = device._BumiStateNode.__new__(device._BumiStateNode)
    node._imu_enabled = node._running = True
    node._visual_imu_enabled = False
    node.get_logger = lambda: NS(warn=lambda message: None)
    node._imu_lock = threading.RLock()
    node.get_clock = lambda: NS(now=lambda: NS(nanoseconds=10_000_000_000))
    state = device.StatePlugin.__new__(device.StatePlugin)
    state._namespace, state._node, state._camera_plugin = 'robot', node, None
    completed = threading.Event()
    premature = []
    responses = []
    packets = []
    def stop():
        responses.append(state.dispatch('stop', {'_tool_name': 'imu'}))
        completed.set()
    worker = threading.Thread(target=stop)
    def publish(message):
        packets.append(json.loads(message.data))
        worker.start()
        worker.join(.02)
        premature.append(completed.is_set())
    node._imu_pub = NS(publish=publish)
    def stop_polling():
        node._running = False
        raise RuntimeError('offline poll finished')
    node._high_ctrl = NS(get_imu_data=lambda: NS(ori=[0.,0.,0.,1.],
        angular_vel=[0.]*3, linear_acc=[0.]*3), get_joint_state=stop_polling)
    node._poll_loop()
    worker.join(1.)
    assert premature == [False]
    assert packets[0]['stamp_ns'] == 10_000_000_000
    assert packets[0]['timestamp_source'] == 'read_completion'
    assert responses[0]['state'] == 'idle' and node._imu_enabled is False


def test_imu_card_does_not_report_idle_when_camera_stop_is_unconfirmed(monkeypatch):
    device = _fixture._load_device(monkeypatch)
    state = device.StatePlugin.__new__(device.StatePlugin)
    state._namespace = 'robot'
    state._node = NS(_imu_enabled=True)
    state._node.set_imu_enabled = lambda enabled: setattr(state._node, '_imu_enabled', enabled)
    def unconfirmed(name):
        raise TimeoutError('camera card stop was not confirmed')
    state._camera_plugin = NS(stop_card=unconfirmed)
    response = state.dispatch('stop', {'_tool_name': 'imu'})
    assert response['state'] == 'error' and 'not confirmed' in response['error']


def test_coalesced_restart_flushes_sdk_blocking_video_queue(capture, monkeypatch):
    device, state = capture
    pipeline_type = sys.modules['pyrealsense2'].pipeline
    original_wait = pipeline_type.wait_for_frames
    stale = []
    flushed = []
    state.frame_limit = 2
    def wait(pipeline, timeout_ms):
        if stale:
            return stale.pop()
        frames = original_wait(pipeline, timeout_ms)
        if state.iterations == 1:
            stale.append(frames)
        return frames
    def poll(pipeline):
        if stale:
            flushed.append(stale[-1])
            return stale.pop()
        return None
    monkeypatch.setattr(pipeline_type, 'wait_for_frames', wait)
    monkeypatch.setattr(pipeline_type, 'poll_for_frames', poll)
    def spin(node):
        if state.iterations == 1:
            packet = dict(generation=2, enabled=['camera','depth','imu'],
                activations=dict(camera=0,depth=1,imu=0))
            node.subscriptions['/robot/camera/cards_enabled'](NS(data=json.dumps(packet)))
    state.on_spin = spin
    device._camera_subprocess('robot')
    assert len(flushed) == 1
    depth = state.published['/robot/camera/depth']
    assert [m.header.stamp.nanosec for m in depth] == [30_000_000,60_000_000]



def test_confirmed_depth_stop_stays_idle_while_another_card_start_is_unconfirmed(monkeypatch):
    device = _fixture._load_device(monkeypatch)
    parent = parent_control(device)
    parent._cards_pub = NS(publish=parent._cards_applied)
    parent.stop_card('depth')
    assert parent.dispatch('info', {'_tool_name': 'depth'})['state'] == 'idle'
    parent._cards_pub = NS(publish=lambda message: None)
    parent.start_card('imu')
    assert parent._acked_generation < parent._control_generation
    info = parent.dispatch('info', {'_tool_name': 'depth'})
    assert info['state'] == 'idle' and info['sourceRequestDisabled'] is True


def test_imu_info_remains_stopping_until_camera_stop_is_confirmed_or_owner_exits(monkeypatch):
    device = _fixture._load_device(monkeypatch)
    parent = parent_control(device)
    parent._cards.add('imu')
    parent._activations['imu'] = 1
    parent._cards_pub = NS(publish=lambda message: None)
    wait = parent._wait_for_cards_applied
    parent._wait_for_cards_applied = lambda generation: wait(generation, timeout_s=.02)
    state = device.StatePlugin.__new__(device.StatePlugin)
    state._namespace, state._camera_plugin = 'robot', parent
    state._node = NS(_imu_enabled=True)
    state._node.set_imu_enabled = lambda enabled: setattr(state._node, '_imu_enabled', enabled)
    assert state.dispatch('stop', {'_tool_name': 'imu'})['state'] == 'error'
    assert state._node._imu_enabled is False and 'imu' not in parent._cards
    info = state.dispatch('info', {'_tool_name': 'imu'})
    assert info['state'] == 'stopping' and info['sourceRequestDisabled'] is True
    parent._proc = NS(poll=lambda: 1)
    assert state.dispatch('info', {'_tool_name': 'imu'})['state'] == 'idle'
    parent._proc = NS(poll=lambda: None)
    parent._cards_applied(NS(data=json.dumps(parent._control_packet)))
    assert state.dispatch('info', {'_tool_name': 'imu'})['state'] == 'idle'


def test_media_capture_gets_fresh_jpeg_without_enabling_public_camera(capture, monkeypatch):
    device, state = capture
    monkeypatch.setenv('BUMI_CAMERA_CARDS', json.dumps(dict(
        generation=0, enabled=['vision_capture'],
        activations=dict(camera=0, depth=0, imu=0, vision_capture=1))))
    state.frame_limit = 2

    device._camera_subprocess('robot')

    assert not state.published.get('/robot/camera/color')
    assert not state.published.get('/robot/camera/depth')
    assert len(state.published['/robot/camera/capture_color']) == 2
    assert bytes(state.published['/robot/camera/capture_color'][0].data) == b'JPEG'


def test_recording_keeps_its_jpeg_stream_when_public_rgb_stops(capture, monkeypatch):
    device, state = capture
    activations = dict(camera=1, depth=1, imu=0, vision_capture=1)
    monkeypatch.setenv('BUMI_CAMERA_CARDS', json.dumps(dict(
        generation=0, enabled=['camera', 'depth', 'vision_capture'], activations=activations)))
    state.frame_limit = 3

    def stop_rgb(node):
        if state.iterations == 1:
            packet = dict(generation=1, enabled=['depth', 'vision_capture'], activations=activations)
            node.subscriptions['/robot/camera/cards_enabled'](NS(data=json.dumps(packet)))

    state.on_spin = stop_rgb
    device._camera_subprocess('robot')

    public = state.published['/robot/camera/color']
    private = state.published['/robot/camera/capture_color']
    assert len(public) == 1 and len(private) == 3
    assert len(state.published['/robot/camera/depth']) == 3
    assert state.jpeg_encodes == 3

    cache = device._CameraFrameNode('/robot/camera/color', '/robot/camera/capture_color')
    cache._on_frame(private[0])
    cache._on_frame(private[1])
    cache._on_frame(public[0])  # Delayed duplicate from the other subscription.
    frame, sequence = cache.wait_for_frame(timeout_s=0)
    assert sequence == 2
    assert frame['ros_timestamp']['nanosec'] == private[1].header.stamp.nanosec


def test_visual_and_capture_owners_keep_camera_alive_until_last_release(monkeypatch):
    device = _fixture._load_device(monkeypatch)
    parent = parent_control(device)
    events = []
    parent._proc.terminate = lambda: events.append('stop')
    parent._proc.wait = lambda timeout: None
    parent._cards_pub = NS(publish=parent._cards_applied)
    parent._start_process = lambda: (
        events.append('start'), setattr(parent, '_proc', NS(
            poll=lambda: None, terminate=lambda: events.append('stop'), wait=lambda timeout: None)))
    parent.start_card('visual_odometry')
    parent.stop_card('camera')
    parent.stop_card('depth')
    assert parent.is_running()
    with parent.capture_frames(), parent.capture_frames():
        parent.stop_card('visual_odometry')
        assert parent.is_running()
    assert not parent.is_running()
    assert events == ['stop']
    parent.start_card('visual_odometry')
    assert parent.is_running()
    assert events == ['stop', 'start']


def test_capture_lease_rolls_back_on_worker_start_failure(monkeypatch):
    device = _fixture._load_device(monkeypatch)
    parent = parent_control(device)
    parent._cards.clear()
    parent._proc = None
    parent._cards_pub = NS(publish=parent._cards_applied)

    def fail_start():
        raise OSError('offline spawn failure')

    parent._start_process = fail_start
    with pytest.raises(OSError, match='offline spawn failure'), parent.capture_frames():
        pytest.fail('capture entered without a worker')
    assert not parent._cards and not parent._capture_readers


def test_camera_restart_discards_previous_worker_frame_before_spawning(monkeypatch):
    device = _fixture._load_device(monkeypatch)
    parent = parent_control(device)
    cache = NS(frame=b'old JPEG')
    parent._frame_node = NS(clear=lambda: setattr(cache, 'frame', None))

    def fail_start(*args, **kwargs):
        assert cache.frame is None
        raise OSError('offline spawn failure')

    monkeypatch.setattr(device.subprocess, 'Popen', fail_start)
    with pytest.raises(OSError, match='offline spawn failure'):
        parent._start_process()


def test_vision_capture_start_does_not_require_a_first_frame(monkeypatch, tmp_path):
    device = _fixture._load_device(monkeypatch)
    worker = NS(color_is_running=lambda: True, wait_for_color_frame=lambda *args: (None, 0))
    plugin = device.VisionCapturePlugin({'output_dir': tmp_path}, worker)
    assert plugin.dispatch('start', {})['state'] == 'ready'
    assert plugin.dispatch('info', {})['ok'] is False


@pytest.mark.parametrize('with_audio', [True, False])
def test_record_action_acquires_private_camera_and_preserves_audio_option(monkeypatch, tmp_path, with_audio):
    device = _fixture._load_device(monkeypatch)
    camera = parent_control(device)
    camera._cards = {'depth'}
    camera._cards_pub = NS(publish=camera._cards_applied)
    completed = threading.Event()
    recorded = []
    executor = object()
    plugin = device.VisionCapturePlugin({'output_dir': tmp_path}, camera, 'robot', executor)

    def record(**args):
        with args['capture_frames']():
            recorded.append((set(camera._cards), args['video_topic'], args['audio_topic'], args['executor']))
        return {'ok': True, 'include_audio': args['audio_topic'] is not None}

    monkeypatch.setitem(sys.modules, 'bumi_av_recording', NS(record=record))
    monkeypatch.setattr(device.shutil, 'which', lambda _: '/usr/bin/ffmpeg')
    monkeypatch.setattr(device, '_acp_notify', lambda *args: completed.set())
    assert not camera.color_is_running()
    response = plugin.dispatch('record_video', {'duration_s': 1, 'include_audio': with_audio})
    assert response['state'] == 'queued'
    assert completed.wait(2)
    assert recorded == [({'depth', 'vision_capture'}, '/robot/camera/capture_color',
                         '/robot/mic/audio_recording' if with_audio else None, executor)]
    assert camera._cards == {'depth'}
    terminal = plugin.dispatch('info', {})['last_recording']
    assert terminal['status'] == 'completed' and terminal['action_id'] == response['action_id']


def test_visual_imu_reads_once_when_public_card_is_stopped(monkeypatch):
    device = _fixture._load_device(monkeypatch)
    node = device._BumiStateNode.__new__(device._BumiStateNode)
    node._running, node._imu_enabled = True, False
    node._visual_imu_enabled = False
    node._imu_lock = threading.RLock()
    node.get_logger = lambda: NS(warn=lambda message: None)
    node.get_clock = lambda: NS(now=lambda: NS(nanoseconds=10_000_000_000))
    public, private, reads = [], [], []
    node._imu_pub = NS(publish=public.append)
    node._visual_imu_pub = NS(publish=private.append)

    def imu_data():
        reads.append(True)
        return NS(ori=[0., 0., 0., 1.], angular_vel=[0.] * 3, linear_acc=[0.] * 3)

    def stop_polling():
        node._running = False
        raise RuntimeError('offline poll finished')

    node._high_ctrl = NS(get_imu_data=imu_data, get_joint_state=stop_polling)
    node.set_visual_imu_enabled(True)
    node._poll_loop()

    assert len(reads) == len(private) == 1
    assert not public
