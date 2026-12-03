from http.server import ThreadingHTTPServer
import json
import struct
import threading
from types import SimpleNamespace

import pytest

from agilex.piper.start_readiness import (
    ARM_STATUS,
    GRIPPER,
    JOINT_PAIRS,
    Readiness,
    RECORD,
    Settings,
    StartReadiness,
    VERIFY,
    decode_feedback,
)
from agilex.piper.start_readiness_dashboard import render_dashboard
from agilex.piper.start_readiness_gate import NotReady, require_ready
from common.vendor_runtime import DriverBundle, make_handler


@pytest.fixture
def config():
    return {
        'enabled': True,
        'profile': 'aloha-start-v1',
        'left': {'interface': 'can0', 'joints_deg': [0, 5, -10, 0, 0, 0], 'gripper_mm': 30},
        'right': {'interface': 'can1', 'gripper_mm': 20},
    }


def feed(monitor, stamp, side, *, joints=None, width=None, arm_status=(0, 0), grip_fault=0):
    target = monitor.settings.arms[side]
    joints = target.joints_deg if joints is None else joints
    for index, frame in enumerate(JOINT_PAIRS):
        monitor.accept(side, frame, stamp, tuple(joints[index * 2:index * 2 + 2]))
    monitor.accept(side, GRIPPER, stamp, (target.gripper_mm if width is None else width, grip_fault))
    monitor.accept(side, ARM_STATUS, stamp, arm_status)


def feed_both(monitor, stamp, **right):
    feed(monitor, stamp, 'left')
    feed(monitor, stamp, 'right', **right)


def test_requires_explicit_distinct_follower_buses(config):
    config['right']['interface'] = 'can0'
    with pytest.raises(ValueError, match='distinct'):
        Settings.from_config(config)
    plugin = StartReadiness(config, 'test', None)
    assert not plugin.info()['ready']
    with pytest.raises(ValueError, match='distinct'):
        plugin.start()


def test_monitor_can_register_without_opening_any_bus():
    plugin = StartReadiness({}, 'test', None)
    assert plugin.dispatch('start', {}) == {'state': 'idle'}
    assert plugin.dispatch('stop', {}) == {'state': 'idle'}
    assert plugin.get_tool()['type'] == 'sensor'
    assert plugin.info()['blockers'] == [{'code': 'disabled_by_config'}]


@pytest.mark.parametrize('frame,data,expected', [
    (JOINT_PAIRS[0], struct.pack('>ii', -1200, 480), (-1.2, 0.48)),
    (GRIPPER, struct.pack('>ihBB', 27001, 0, 0xC2, 0), (27.001, 2)),
    (GRIPPER, struct.pack('>ihBB', -3100, 0, 0x40, 0), (-3.1, 0)),
    (ARM_STATUS, bytes.fromhex('01 03 01 00 01 00 00 10'), (3, 16)),
])
def test_decodes_external_width_mode_feedback(frame, data, expected):
    msg = SimpleNamespace(arbitration_id=frame, data=data, is_rx=True, is_extended_id=False,
                          is_fd=False, is_error_frame=False, is_remote_frame=False, timestamp=100.0)
    assert decode_feedback(msg, 100.125, 10.0, 0.35) == (frame, 9.875, expected)
    assert decode_feedback(msg, 100.5, 10.0, 0.35) is None
    msg.is_rx = False
    assert decode_feedback(msg, 100.125, 10.0, 0.35) is None
    msg.is_rx = True
    msg.arbitration_id = 0x155
    assert decode_feedback(msg, 100.125, 10.0, 0.35) is None


def test_reports_signed_offsets_partial_feedback_and_recovery(config):
    config['left']['gripper_mm'] = -3.1
    monitor = Readiness(Settings.from_config(config))
    assert monitor.snapshot(10)['readiness'] == 'unavailable'
    feed_both(monitor, 10.05, joints=[0, 0, 1.2, 0, 0, 0], width=13)
    status = monitor.snapshot(10.1)
    assert not status['ready']
    assert status['readiness'] == 'not_ready'
    assert [(item['name'], item['deviation']) for item in status['blockers']] == [('J3', 1.2), ('gripper', -7)]
    assert status['arms']['left']['joints'][2]['actual'] == -10
    assert status['arms']['left']['gripper']['actual'] == -3.1

    feed(monitor, 10.5, 'left')
    status = monitor.snapshot(10.51)
    assert status['readiness'] == 'unavailable'
    assert status['arms']['right']['joints'][2]['actual'] is None
    assert status['arms']['right']['gripper']['deviation'] is None
    assert status['arms']['left']['joints'][2]['actual'] == -10

    feed(monitor, 10.52, 'right')
    assert monitor.snapshot(10.53)['readiness'] == 'settling'
    assert not monitor.snapshot(10.69)['ready']  # The same cached sample cannot complete settling.
    feed_both(monitor, 10.7)
    feed_both(monitor, 10.84)
    assert monitor.snapshot(10.86)['ready']


def test_rejects_unsynchronized_faulted_or_interrupted_samples(config):
    monitor = Readiness(Settings.from_config(config))
    feed(monitor, 10.0, 'left')
    feed(monitor, 10.2, 'right')
    status = monitor.snapshot(10.21)
    assert status['readiness'] == 'unavailable'
    assert {'code': 'feedback_unsynchronized'} in status['blockers']
    feed_both(monitor, 10.22, arm_status=(1, 0))
    assert monitor.snapshot(10.23)['blockers'][0]['code'] == 'controller_status'
    feed_both(monitor, 10.24)
    assert monitor.snapshot(10.25)['readiness'] == 'settling'
    feed_both(monitor, 10.35, grip_fault=1)
    # The out-of-spec frame happened between two snapshots and must reset the timer.
    feed_both(monitor, 10.36)
    feed_both(monitor, 10.55)
    assert monitor.snapshot(10.56)['readiness'] == 'settling'
    feed_both(monitor, 10.86)
    assert monitor.snapshot(10.87)['ready']
    monitor.set_error('right', 'CAN down')
    assert monitor.snapshot(10.88)['readiness'] == 'unavailable'


def test_actual_mcp_check_guards_both_workflow_entry_points(config, monkeypatch):
    clock = [10.0]
    monkeypatch.setattr('agilex.piper.start_readiness.time.monotonic', lambda: clock[0])
    plugin = StartReadiness(config, 'test', None)
    plugin.node = object()  # Inject simulated receiver results into the live RPC bundle.
    bundle = DriverBundle([plugin])
    server = ThreadingHTTPServer(('127.0.0.1', 0), make_handler(lambda: bundle, 'test', 'test'))
    worker = threading.Thread(target=server.serve_forever, daemon=True)
    worker.start()
    calls = []

    def start_workflow(name):
        require_ready(config['profile'], server.server_port)
        calls.append(name)

    try:
        feed_both(plugin.monitor, 10.0, width=13)
        for workflow in ('capture', 'inference'):
            with pytest.raises(NotReady, match='outside_tolerance'):
                start_workflow(workflow)
        assert calls == []
        feed_both(plugin.monitor, 10.1)
        clock[0] = 10.11
        with pytest.raises(NotReady, match='settling'):
            start_workflow('capture')
        feed_both(plugin.monitor, 10.3)
        feed_both(plugin.monitor, 10.41)
        clock[0] = 10.42
        results = plugin.dispatch('info', {})
        assert results['ready'] and results['arms']['right']['gripper']['actual'] == 20
        for workflow in ('capture', 'inference'):
            start_workflow(workflow)
        assert calls == ['capture', 'inference']
        with pytest.raises(NotReady, match='profile_mismatch'):
            require_ready('different-task', server.server_port)
        clock[0] = 11.0
        with pytest.raises(NotReady, match='feedback_unavailable'):
            start_workflow('inference')
    finally:
        server.shutdown()
        server.server_close()
        worker.join()


def test_monitor_jpeg_retains_two_tables_on_partial_feedback(config):
    cv2 = pytest.importorskip('cv2')
    np = pytest.importorskip('numpy')
    monitor = Readiness(Settings.from_config(config))
    feed(monitor, 10, 'left', width=12.0)
    result = monitor.snapshot(10.01)
    jpeg = render_dashboard(result)
    assert cv2.imdecode(np.frombuffer(jpeg, dtype=np.uint8), cv2.IMREAD_COLOR).shape == (575, 760, 3)
    assert json.loads(json.dumps(result, allow_nan=False))['arms']['right']['gripper']['actual'] is None


def test_operator_records_pose_without_reusing_automation_profile(config, tmp_path, monkeypatch):
    config['allow_pose_recording'] = True
    config['ui_language'] = 'zh'
    plugin = StartReadiness(config, 'test', None, tmp_path)
    tool = plugin.get_tool()
    assert tool['title'] == 'PiPER Dual-Arm Start Readiness'
    schema = tool['inputSchema']
    assert schema['x-action-params'][VERIFY]['params'] == []
    assert 'check' not in schema['properties']['action']['enum']
    assert schema['x-action-params']['info']['params'] == ['profile']
    plugin.node = object()
    clock = [10.0]
    movement = [0]
    monkeypatch.setattr('agilex.piper.start_readiness.time.monotonic', lambda: clock[0])

    def sample(seconds):
        clock[0] += seconds
        feed_both(plugin.monitor, clock[0], joints=[3 + movement[0], 0, 0, 0, 0, 0])

    sample(0)
    monkeypatch.setattr('agilex.piper.start_readiness.time.sleep', sample)
    assert not plugin.dispatch(VERIFY, {})['ready']
    recorded = plugin.dispatch(RECORD, {})
    assert recorded['profile'] != config['profile']
    old_profile = {'profile': config['profile']}
    for action in ('info', 'check'):
        assert plugin.dispatch(action, old_profile)['blockers'][-1]['code'] == 'profile_mismatch'
    reloaded = StartReadiness(config, 'test', None, tmp_path)
    assert reloaded.monitor.settings.profile == recorded['profile']
    assert reloaded.monitor.settings.arms['right'].joints_deg[0] == 3
    movement[0] = 1
    with pytest.raises(ValueError, match='静止'):
        plugin.dispatch(RECORD, {})
    assert plugin.monitor.settings.profile == recorded['profile']
    clock[0] += 1
    with pytest.raises(ValueError, match='反馈'):
        plugin.dispatch(RECORD, {})

    widened = StartReadiness({**config, 'joint_tolerance_deg': 2}, 'test', None, tmp_path)
    for instance in (reloaded, widened):
        instance.node = object()
        for stamp in (20.0, 20.2, 20.4):
            feed_both(instance.monitor, stamp, joints=[4, 0, 0, 0, 0, 0])
            instance.monitor.snapshot(stamp + 0.01)
    clock[0] = 20.41
    old_id = {'profile': recorded['profile']}
    assert reloaded.dispatch('check', old_id)['readiness'] == 'not_ready'
    refused = widened.dispatch('check', old_id)
    assert not refused['ready'] and refused['blockers'][-1]['code'] == 'profile_mismatch'
    assert widened.dispatch('check', {'profile': widened.info()['profile']})['ready']


@pytest.mark.parametrize('override', [
    {'joint_tolerance_deg': 1},
    {'gripper_tolerance_mm': 2},
    {'stale_ms': 500},
    {'max_skew_ms': 150},
    {'settle_ms': 400},
])
def test_legacy_recorded_pose_is_bound_to_effective_policy(config, tmp_path, override):
    config['allow_pose_recording'] = True
    path = tmp_path / 'start-readiness-pose.json'
    legacy = {'profile': 'pose-legacy', 'left': {**config['left'], 'gripper_mm': -3.1},
              'right': {**config['right'], 'joints_deg': [0] * 6}}
    path.write_text(json.dumps(legacy))

    original = StartReadiness(config, 'test', None, tmp_path).monitor.settings
    reloaded = StartReadiness(config, 'test', None, tmp_path).monitor.settings
    changed = StartReadiness({**config, **override}, 'test', None, tmp_path).monitor.settings

    assert original.profile == reloaded.profile != legacy['profile']
    assert changed.profile != original.profile
    assert changed.arms == original.arms
    assert original.arms['left'].gripper_mm == -3.1
    assert json.loads(path.read_text()) == legacy
