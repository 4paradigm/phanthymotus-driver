"""Unit tests for Kuavo 5-W ArmServo (motus.control/1 joint_position card)."""

from __future__ import annotations

import json
import math
import sys
import threading
import time
import types
from pathlib import Path

import pytest

KUAVO_DIR = Path(__file__).resolve().parents[1]
REPO_ROOT = KUAVO_DIR.parents[1]
for _p in (str(REPO_ROOT), str(KUAVO_DIR)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from arm_servo import ARM_JOINT_NAMES, ArmServo, DOF, build_descriptor


class _FakeTracker:
    def __init__(self):
        self.lock = threading.RLock()
        self._active = {}
        self.finished = []

    def current(self, channel, aid):
        return self._active.get(channel) == aid

    def finish(self, channel, aid, tool, status, detail=None):
        if self._active.get(channel) == aid:
            del self._active[channel]
        self.finished.append((channel, aid, tool, status, detail))


class _FakeSensors:
    def __init__(self, verified=True, urdf='<robot name="runtime_kuavo"/>'):
        self.verified = verified
        self.positions = [0.0] * 20
        self._urdf = urdf if verified else None

    def joint_bounds(self, card):
        assert card == 'arm'
        if not self.verified:
            raise RuntimeError('runtime arm limits not verified')
        return [(-1.5, 1.5)] * DOF

    def joint_positions(self):
        return (list(self.positions), time.monotonic())

    def runtime_urdf(self, card='arm'):
        assert card == 'arm'
        if not self.verified:
            return None
        return self._urdf if isinstance(self._urdf, str) and self._urdf.strip() else None


class _FakeRos1:
    def __init__(self):
        self.connection = (True, 1)
        self.published = []

    def publish(self, topic, msg_type, payload):
        self.published.append((topic, msg_type, payload))


class _FakeState:
    def __init__(self):
        self.motion_send_uncertain = False
        self.motion_blocked = False
        self.live_motion_error = None

    def require_motion_enabled(self):
        if self.motion_blocked:
            raise RuntimeError('motion is disabled')

    def require_motion(self, allowed_modes):
        if self.motion_blocked:
            raise RuntimeError('motion is disabled')
        if self.live_motion_error:
            raise RuntimeError(self.live_motion_error)


class _FakeBundle:
    def __init__(self, verified_bounds=True):
        self.tracker = _FakeTracker()
        self.sensors = _FakeSensors(verified=verified_bounds)
        self.ros1 = _FakeRos1()
        self.state = _FakeState()
        self._stop_epoch = 0
        self._next_aid = 1
        self.paused_calls = []

    def control_ownership(self):
        return {'active_resources': dict(self.tracker._active)}

    def start_motion(self, channel, tool, allowed_modes, hold_fn, check_fn, request_epoch=None, notify=False):
        check_fn()
        aid = f'{tool}-{self._next_aid}'
        self._next_aid += 1
        self.tracker._active[channel] = aid
        return (aid, channel, self.ros1.connection[1])

    def pause(self, reason, status='paused', expected=None):
        self.paused_calls.append((reason, status, expected))
        if expected and self.tracker.current(*expected):
            self.tracker.finish(expected[0], expected[1], 'pause', status, {'reason': reason})
        return {'state': 'paused'}


class _FakePub:
    def __init__(self):
        self.messages = []

    def publish(self, msg):
        self.messages.append(msg)


class _FakeNode:
    def __init__(self):
        self.subscriptions = []
        self.publishers = []
        self.destroyed = []

    def create_subscription(self, msg_type, topic, cb, qos):
        sub = types.SimpleNamespace(topic=topic, cb=cb, qos=qos)
        self.subscriptions.append(sub)
        return sub

    def create_publisher(self, msg_type, topic, qos):
        pub = _FakePub()
        self.publishers.append((topic, pub, qos))
        return pub

    def destroy_subscription(self, sub):
        self.destroyed.append(sub)


def _install_std_msgs(monkeypatch):
    mod_pkg = types.ModuleType('std_msgs')
    mod_msg = types.ModuleType('std_msgs.msg')
    class _String:
        def __init__(self, data=''):
            self.data = data
    mod_msg.String = _String
    mod_pkg.msg = mod_msg
    monkeypatch.setitem(sys.modules, 'std_msgs', mod_pkg)
    monkeypatch.setitem(sys.modules, 'std_msgs.msg', mod_msg)

    # Also stub rclpy.qos so LatchedUrdfPublisher.ensure_published works offline without ROS 2
    rclpy_pkg = types.ModuleType('rclpy')
    rclpy_qos = types.ModuleType('rclpy.qos')
    rclpy_qos.DurabilityPolicy = types.SimpleNamespace(TRANSIENT_LOCAL='TRANSIENT_LOCAL', VOLATILE='VOLATILE')
    rclpy_qos.HistoryPolicy = types.SimpleNamespace(KEEP_LAST='KEEP_LAST')
    rclpy_qos.ReliabilityPolicy = types.SimpleNamespace(RELIABLE='RELIABLE', BEST_EFFORT='BEST_EFFORT')
    rclpy_qos.QoSProfile = lambda **kw: types.SimpleNamespace(**kw)
    rclpy_pkg.qos = rclpy_qos
    monkeypatch.setitem(sys.modules, 'rclpy', rclpy_pkg)
    monkeypatch.setitem(sys.modules, 'rclpy.qos', rclpy_qos)
    return _String


def _cmd(values, seq=1, now_ms=None):
    t = int(time.time() * 1000) if now_ms is None else now_ms
    return {
        'schema': 'motus.control/1',
        'seq': seq,
        'stamp_ms': t,
        'obs_stamp_ms': t,
        'ttl_ms': 200,
        'source': 'actucore:ik',
        'priority': 50,
        'mode': 'joint_position',
        'dof': DOF,
        'values': list(values),
    }


def test_descriptor_and_tool_contract():
    desc = build_descriptor([(-1.0, 1.0)] * DOF, expected_hz=20.0, max_speed_rad_s=1.0)
    assert desc['control_interface'] == 'motus.control/1'
    assert desc['mode'] == 'joint_position'
    assert desc['dof'] == 14
    assert desc['joint_names'] == list(ARM_JOINT_NAMES)
    assert 'frame' not in desc
    assert 'urdf_ref' not in desc
    assert [g['name'] for g in desc['groups']] == ['arm_l', 'arm_r']

    servo = ArmServo(_FakeBundle(), _FakeNode(), namespace='kuavo')
    tool = servo.tool()
    assert tool['name'] == 'arm_servo'
    assert tool['type'] == 'actuator'
    assert tool['topic_in'][0]['format'] == 'control/joint'
    assert 'topic_out' not in tool
    info = servo.info()
    assert info['urdf_topic'] == '/kuavo/arm_servo/urdf'
    assert 'urdf_published' in info
    assert 'info' in tool['inputSchema']['properties']['action']['enum']
    assert tool['inputSchema']['x-hooks']['on_interrupt_all']['action'] == 'pause'


def test_start_rejects_missing_or_relative_input_topic(monkeypatch):
    _install_std_msgs(monkeypatch)
    servo = ArmServo(_FakeBundle(), _FakeNode())
    assert servo.dispatch('start', {})['state'] == 'error'
    assert servo.dispatch('start', {'input_topic': 'relative/cmd'})['state'] == 'error'


def test_apply_converts_rad_to_deg_and_publishes_kuavo_arm_traj(monkeypatch):
    _String = _install_std_msgs(monkeypatch)
    bundle = _FakeBundle(verified_bounds=True)
    node = _FakeNode()
    servo = ArmServo(bundle, node, config={'expected_hz': 20.0, 'max_speed_rad_s': 2.0})
    try:
        res = servo.dispatch('start', {'input_topic': '/actucore/ik/cmd'})
        assert res['state'] == 'ready'
        assert len(node.subscriptions) == 1

        target_rad = [0.05] * 7 + [-0.05] * 7
        node.subscriptions[0].cb(_String(json.dumps(_cmd(target_rad, seq=1))))
        deadline = time.monotonic() + 1.5
        while time.monotonic() < deadline and not bundle.ros1.published:
            time.sleep(0.02)

        assert bundle.ros1.published, 'expected /kuavo_arm_traj publish'
        topic, msg_type, payload = bundle.ros1.published[0]
        assert topic == '/kuavo_arm_traj'
        assert msg_type == 'sensor_msgs/JointState'
        assert len(payload['position']) == 14
        assert payload['position'][0] == pytest.approx(math.degrees(0.05), abs=1e-3)
        assert payload['position'][7] == pytest.approx(math.degrees(-0.05), abs=1e-3)
        assert bundle.tracker.current('arms', servo._lease[0])

        # Stop/preempt holds current pose and releases the arms lease
        stopped = servo.dispatch('stop', {})
        assert stopped['state'] == 'idle'
        assert 'arms' not in bundle.tracker._active
    finally:
        servo.close()


def test_dry_run_skips_ros1_publish_and_lease(monkeypatch):
    _String = _install_std_msgs(monkeypatch)
    bundle = _FakeBundle(verified_bounds=False)
    node = _FakeNode()
    servo = ArmServo(bundle, node, config={'dry_run': True, 'expected_hz': 20.0})
    try:
        res = servo.dispatch('start', {'input_topic': '/actucore/ik/cmd'})
        assert res['state'] == 'ready'
        node.subscriptions[0].cb(_String(json.dumps(_cmd([0.02] * 14, seq=1))))
        deadline = time.monotonic() + 1.5
        while time.monotonic() < deadline and servo.info()['applied'] == 0:
            time.sleep(0.02)
        assert servo.info()['applied'] >= 1
        assert bundle.ros1.published == []
        assert bundle.tracker._active == {}
    finally:
        servo.close()


def test_unverified_bounds_fail_closed_in_live_mode(monkeypatch):
    _install_std_msgs(monkeypatch)
    bundle = _FakeBundle(verified_bounds=False)
    node = _FakeNode()
    servo = ArmServo(bundle, node, config={'dry_run': False, 'expected_hz': 20.0})
    try:
        res = servo.dispatch('start', {'input_topic': '/actucore/ik/cmd'})
        assert res['state'] == 'error'
        assert 'not verified' in res['error']
        assert bundle.ros1.published == []
    finally:
        servo.close()


def test_info_exposes_urdf_topic_and_publishes_latched_urdf(monkeypatch):
    _install_std_msgs(monkeypatch)
    bundle = _FakeBundle(verified_bounds=True)
    node = _FakeNode()
    servo = ArmServo(bundle, node, namespace='kuavo')
    info = servo.info()
    assert info['urdf_topic'] == '/kuavo/arm_servo/urdf'
    assert info['control_interface']['urdf_topic'] == '/kuavo/arm_servo/urdf'
    urdf_pubs = [pub for topic, pub, _ in node.publishers if topic == '/kuavo/arm_servo/urdf']
    assert len(urdf_pubs) == 1
    assert len(urdf_pubs[0].messages) == 1
    assert '<robot' in urdf_pubs[0].messages[0].data
    assert info['urdf_published'] is True


def test_watchdog_expiry_holds_measured_pose_and_releases_lease(monkeypatch):
    _String = _install_std_msgs(monkeypatch)
    bundle = _FakeBundle(verified_bounds=True)
    # Place distinct measured arm angles at slice [4:18] so hold publish is verifiable
    bundle.sensors.positions = [0.0] * 4 + [0.25] * 7 + [-0.25] * 7 + [0.0] * 2
    node = _FakeNode()
    servo = ArmServo(bundle, node, config={'expected_hz': 20.0, 'max_speed_rad_s': 2.0})
    try:
        assert servo.dispatch('start', {'input_topic': '/actucore/ik/cmd'})['state'] == 'ready'
        node.subscriptions[0].cb(_String(json.dumps(_cmd([0.05] * 14, seq=1))))
        deadline = time.monotonic() + 1.5
        while time.monotonic() < deadline and not bundle.ros1.published:
            time.sleep(0.02)
        assert bundle.ros1.published
        assert 'arms' in bundle.tracker._active

        # Stop sending new commands -> watchdog / command expiry fires _hold()
        deadline = time.monotonic() + 1.5
        while time.monotonic() < deadline and 'arms' in bundle.tracker._active:
            time.sleep(0.02)
        assert 'arms' not in bundle.tracker._active
        assert servo._lease is None
        # Last published frame must hold the measured pose (deg)
        _, _, hold_payload = bundle.ros1.published[-1]
        assert hold_payload['position'][0] == pytest.approx(math.degrees(0.25), abs=1e-3)
        assert hold_payload['position'][7] == pytest.approx(math.degrees(-0.25), abs=1e-3)
        assert any(item[3] == 'cancelled' and item[4] == {'reason': 'servo_hold'} for item in bundle.tracker.finished)
    finally:
        servo.close()


def test_resume_refuses_while_arms_busy(monkeypatch):
    _install_std_msgs(monkeypatch)
    bundle = _FakeBundle(verified_bounds=True)
    node = _FakeNode()
    servo = ArmServo(bundle, node, config={'expected_hz': 20.0})
    try:
        # Another arm action owns the 'arms' channel when arm_servo starts
        bundle.tracker._active['arms'] = 'arm-99'
        started = servo.dispatch('start', {'input_topic': '/actucore/ik/cmd'})
        assert started['state'] == 'ready'
        assert started['stream_state'] == 'paused'

        # resume must refuse while 'arms' is busy
        resumed = servo.dispatch('resume', {})
        assert resumed['state'] == 'error'
        assert 'busy' in resumed['error'].lower()

        # Once 'arms' is free, resume succeeds
        bundle.tracker._active.pop('arms', None)
        resumed_ok = servo.dispatch('resume', {})
        assert resumed_ok['state'] == 'running'
    finally:
        servo.close()


def test_arm_card_preempts_arm_servo_via_bundle_dispatch(monkeypatch):
    """Explicit `arm` commands in KuavoBundle.dispatch must preempt `arm_servo`."""
    import ast
    import __future__

    _install_std_msgs(monkeypatch)
    bundle = _FakeBundle(verified_bounds=True)
    node = _FakeNode()
    servo = ArmServo(bundle, node, config={'expected_hz': 20.0})
    bundle.arm_servo = servo
    bundle.base_servo = types.SimpleNamespace(preempt=lambda: None, dispatch=lambda a, kw: {'state': 'idle'})
    arm_calls = []
    arm_plugin = types.SimpleNamespace(
        PREFIX='arm',
        dispatch=lambda action, args: arm_calls.append((action, args)) or {'ok': True},
    )
    bundle.plugins = [arm_plugin]
    bundle.sensors = types.SimpleNamespace(
        **{
            'joint_bounds': bundle.sensors.joint_bounds,
            'joint_positions': bundle.sensors.joint_positions,
            'dispatch': lambda *a: None,
        }
    )
    bundle.peripherals = types.SimpleNamespace(dispatch=lambda *a: None)
    bundle.speaker = types.SimpleNamespace(PREFIX='speaker')
    bundle.microphones = types.SimpleNamespace(dispatch=lambda *a: None)
    bundle.spatial = types.SimpleNamespace(PREFIX='controlled_spatial')
    bundle.spatial_map = types.SimpleNamespace(PREFIX='spatial_map')
    bundle.ensure_live_discovery = lambda: None
    bundle._enabled = {'arm', 'arm_servo'}
    bundle._closing = False

    # Extract KuavoBundle.dispatch from device.py without ROS imports
    tree = ast.parse((KUAVO_DIR / 'device.py').read_text(encoding='utf-8'))
    cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == 'KuavoBundle')
    dispatch_fn = next(m for m in cls.body if isinstance(m, ast.FunctionDef) and m.name == 'dispatch')
    ns: dict = {'PERIPHERAL_CARDS': (), 'SENSOR_CARDS': (), '_safe_log': lambda x: str(x)}
    code = compile(ast.Module(body=[dispatch_fn], type_ignores=[]), str(KUAVO_DIR / 'device.py'), 'exec',
                   flags=__future__.annotations.compiler_flag)
    exec(code, ns)

    try:
        assert servo.dispatch('start', {'input_topic': '/actucore/ik/cmd'})['state'] == 'ready'
        assert servo.info()['state'] == 'running'

        # Sending an explicit `arm` set command must preempt arm_servo into paused state
        reply = ns['dispatch'](bundle, 'arm', {'action': 'set', 'positions': [0.0] * 14})
        assert reply == {'ok': True}
        assert servo.info()['state'] == 'paused'
        assert arm_calls == [('set', {'positions': [0.0] * 14})]
    finally:
        servo.close()


def test_first_command_is_step_clamped_from_measured_pose(monkeypatch):
    """The very first command after start and resume must be step-clamped from measured arm joints."""
    _String = _install_std_msgs(monkeypatch)
    bundle = _FakeBundle(verified_bounds=True)
    # Measured arm starts at 0.0 rad; expected_hz=20, max_speed=1.0 -> max_delta_per_step = 0.05 rad
    bundle.sensors.positions = [0.0] * 20
    node = _FakeNode()
    servo = ArmServo(bundle, node, config={'expected_hz': 20.0, 'max_speed_rad_s': 1.0})
    try:
        assert servo.dispatch('start', {'input_topic': '/actucore/ik/cmd'})['state'] == 'ready'
        # Send a huge first target (0.80 rad); ControlSink must clamp to <= 0.05 rad from measured 0.0
        node.subscriptions[0].cb(_String(json.dumps(_cmd([0.80] * 14, seq=1))))
        deadline = time.monotonic() + 1.5
        while time.monotonic() < deadline and not bundle.ros1.published:
            time.sleep(0.02)
        assert bundle.ros1.published
        _, _, payload = bundle.ros1.published[0]
        assert payload['position'][0] == pytest.approx(math.degrees(0.05), abs=1e-2)

        # Pause, update measured pose to 0.30 rad, resume, and verify first post-resume frame is clamped to 0.35 rad
        servo.dispatch('pause', {})
        bundle.ros1.published.clear()
        bundle.sensors.positions = [0.0] * 4 + [0.30] * 14 + [0.0] * 2
        assert servo.dispatch('resume', {})['state'] == 'running'
        node.subscriptions[0].cb(_String(json.dumps(_cmd([1.00] * 14, seq=2))))
        deadline = time.monotonic() + 1.5
        while time.monotonic() < deadline and not bundle.ros1.published:
            time.sleep(0.02)
        assert bundle.ros1.published
        _, _, payload2 = bundle.ros1.published[0]
        assert payload2['position'][0] == pytest.approx(math.degrees(0.35), abs=1e-2)
    finally:
        servo.close()


def test_unverified_runtime_urdf_is_not_published(monkeypatch):
    """Before runtime discovery provides verified sensors._urdf, never publish reference URDF."""
    _install_std_msgs(monkeypatch)
    bundle = _FakeBundle(verified_bounds=False)
    node = _FakeNode()
    servo = ArmServo(bundle, node, namespace='kuavo')
    info = servo.info()
    assert info['urdf_published'] is False
    assert [t for t, _, _ in node.publishers if t == '/kuavo/arm_servo/urdf'] == []


def test_apply_refuses_when_require_motion_fails(monkeypatch):
    """If live control_enabled/MPC mode drops mid-stream, _apply must fail closed and pause."""
    _String = _install_std_msgs(monkeypatch)
    bundle = _FakeBundle(verified_bounds=True)
    node = _FakeNode()
    servo = ArmServo(bundle, node, config={'expected_hz': 20.0})
    try:
        assert servo.dispatch('start', {'input_topic': '/actucore/ik/cmd'})['state'] == 'ready'
        # Drop live control state mid-stream
        bundle.state.live_motion_error = 'control_enabled dropped to False'
        node.subscriptions[0].cb(_String(json.dumps(_cmd([0.02] * 14, seq=1))))
        deadline = time.monotonic() + 1.5
        while time.monotonic() < deadline and servo.info()['state'] != 'paused':
            time.sleep(0.02)
        info = servo.info()
        assert info['state'] == 'paused'
        assert 'control_enabled' in (info['error'] or '')
        assert bundle.ros1.published == []
    finally:
        servo.close()


def test_resume_refuses_during_control_transition(monkeypatch):
    _install_std_msgs(monkeypatch)
    bundle = _FakeBundle(verified_bounds=True)
    node = _FakeNode()
    servo = ArmServo(bundle, node, config={'expected_hz': 20.0})
    try:
        assert servo.dispatch('start', {'input_topic': '/actucore/ik/cmd'})['state'] == 'ready'
        servo.dispatch('pause', {})
        bundle._transition = 'preparing_mode_3'
        res = servo.dispatch('resume', {})
        assert res['state'] == 'error'
        assert 'transition' in res['error'].lower()
    finally:
        servo.close()


def test_stale_first_frame_after_slow_start_motion_holds_instead_of_publishing(monkeypatch):
    """If start_motion blocks past the first command's TTL, _apply must hold instead of publishing stale target."""
    _String = _install_std_msgs(monkeypatch)
    bundle = _FakeBundle(verified_bounds=True)
    orig_start_motion = bundle.start_motion

    def _slow_start_motion(*args, **kwargs):
        time.sleep(0.25)
        return orig_start_motion(*args, **kwargs)

    bundle.start_motion = _slow_start_motion
    node = _FakeNode()
    servo = ArmServo(bundle, node, config={'expected_hz': 20.0, 'max_speed_rad_s': 2.0})
    try:
        assert servo.dispatch('start', {'input_topic': '/actucore/ik/cmd'})['state'] == 'ready'
        # Short TTL (120 ms) that expires during the 250 ms start_motion enable wait
        cmd = _cmd([0.05] * 14, seq=1)
        cmd['ttl_ms'] = 120
        node.subscriptions[0].cb(_String(json.dumps(cmd)))
        deadline = time.monotonic() + 1.5
        while time.monotonic() < deadline and not bundle.tracker.finished:
            time.sleep(0.02)
        assert bundle.tracker.finished, 'expected stale post-enable frame to trigger _hold()'
        # Must NOT have published the stale target (0.05 rad -> 2.86 deg); only 0.0 deg hold frames
        for _, _, payload in bundle.ros1.published:
            assert payload['position'][0] == pytest.approx(0.0, abs=1e-3)
    finally:
        servo.close()


def test_fresh_caps_generous_upstream_ttl_and_fails_closed_without_command():
    bundle = _FakeBundle(verified_bounds=True)
    servo = ArmServo(bundle, _FakeNode(), config={'expected_hz': 20.0})
    # Missing active command fails closed
    assert servo._fresh() is False
    # Upstream claims ttl_ms=10_000 ms, but stamp is older than MAX_COMMAND_TTL_MS -> rejected
    from arm_servo import MAX_COMMAND_TTL_MS
    old_ms = int(time.time() * 1000) - (MAX_COMMAND_TTL_MS + 100)
    servo._active_command = {'stamp_ms': old_ms, 'ttl_ms': 10_000, 'obs_stamp_ms': int(time.time() * 1000)}
    assert servo._fresh() is False


def test_hold_failure_during_preempt_propagates_and_marks_uncertain(monkeypatch):
    """If sensors.joint_positions() raises during preempt(), do not swallow it silently."""
    _String = _install_std_msgs(monkeypatch)
    bundle = _FakeBundle(verified_bounds=True)
    node = _FakeNode()
    servo = ArmServo(bundle, node, config={'expected_hz': 20.0})
    try:
        assert servo.dispatch('start', {'input_topic': '/actucore/ik/cmd'})['state'] == 'ready'
        node.subscriptions[0].cb(_String(json.dumps(_cmd([0.02] * 14, seq=1))))
        deadline = time.monotonic() + 1.5
        while time.monotonic() < deadline and not bundle.ros1.published:
            time.sleep(0.02)
        assert bundle.ros1.published

        # Break joint_positions() right before preempt()
        def _stale():
            raise RuntimeError('joint feedback stale')

        bundle.sensors.joint_positions = _stale
        res = servo.dispatch('pause', {})
        assert res['state'] == 'error'
        assert bundle.state.motion_send_uncertain is True
        assert bundle.state.motion_blocked is True
    finally:
        servo.close()


def test_event_driven_dispatch_preserves_50hz_stream(monkeypatch):
    """50 Hz incoming frames wake _run immediately without beat-frequency frame drops."""
    _String = _install_std_msgs(monkeypatch)
    bundle = _FakeBundle(verified_bounds=True)
    node = _FakeNode()
    servo = ArmServo(bundle, node, config={'expected_hz': 50.0, 'dry_run': True})
    try:
        assert servo.dispatch('start', {'input_topic': '/actucore/ik/cmd'})['state'] == 'ready'
        total = 25
        for seq in range(1, total + 1):
            node.subscriptions[0].cb(_String(json.dumps(_cmd([0.005 * seq] * 14, seq=seq))))
            time.sleep(0.02)
        deadline = time.monotonic() + 1.0
        while time.monotonic() < deadline and servo.info()['applied'] < total:
            time.sleep(0.01)
        assert servo.info()['applied'] == total
    finally:
        servo.close()


def test_velocity_feedforward_and_unverified_info_hides_fabricated_limits(monkeypatch):
    """ArmServo computes EMA velocity feedforward on /kuavo_arm_traj and omits fabricated limits before verification."""
    _String = _install_std_msgs(monkeypatch)

    # 1. Before runtime limits are verified (non-dry-run), info() must not expose fabricated [-pi, pi] limits
    unverified_bundle = _FakeBundle(verified_bounds=False)
    unverified_servo = ArmServo(unverified_bundle, _FakeNode())
    unverified_info = unverified_servo.info()
    assert unverified_info['limits_verified'] is False
    assert unverified_info['control_interface'] is None
    unverified_servo.close()

    # 2. Verified ArmServo publishes EMA-smoothed velocity feedforward over rosbridge and uses sink.has_baseline
    bundle = _FakeBundle(verified_bounds=True)
    node = _FakeNode()
    servo = ArmServo(bundle, node, config={'expected_hz': 100.0, 'max_speed_rad_s': 2.0})
    try:
        assert servo.dispatch('start', {'input_topic': '/actucore/ik/cmd'})['state'] == 'ready'
        assert servo._sink.has_baseline is True
        node.subscriptions[0].cb(_String(json.dumps(_cmd([0.01] * 14, seq=1))))
        deadline = time.monotonic() + 1.0
        while time.monotonic() < deadline and servo.info()['applied'] < 1:
            time.sleep(0.005)
        time.sleep(0.015)
        node.subscriptions[0].cb(_String(json.dumps(_cmd([0.02] * 14, seq=2))))
        deadline = time.monotonic() + 1.0
        while time.monotonic() < deadline and servo.info()['applied'] < 2:
            time.sleep(0.005)

        traj_msgs = [msg for topic, _, msg in bundle.ros1.published if topic == '/kuavo_arm_traj']
        assert len(traj_msgs) >= 2  # frame 1 + frame 2
        # Final frame carries non-zero clamped velocity feedforward in deg/s
        assert all(0.0 < v <= math.degrees(2.0) + 1e-6 for v in traj_msgs[-1]['velocity'])
    finally:
        servo.close()


def test_stale_post_enable_hold_rebases_outside_submit_and_watchdog_hold_failure_blocks_motion(monkeypatch):
    """Post-enable stale hold rebases to measured pose outside submit(); watchdog hold failure latches motion_blocked."""
    _String = _install_std_msgs(monkeypatch)

    # 1. Slow start_motion causes post-enable _fresh() to fail: baseline must be rebased to measured (0.0), not stale target
    bundle = _FakeBundle(verified_bounds=True)
    orig_start_motion = bundle.start_motion

    def _slow_start_motion(*args, **kwargs):
        time.sleep(0.08)
        return orig_start_motion(*args, **kwargs)

    bundle.start_motion = _slow_start_motion
    node = _FakeNode()
    servo = ArmServo(bundle, node)
    try:
        assert servo.dispatch('start', {'input_topic': '/actucore/ik/cmd'})['state'] == 'ready'
        # Command expires during slow start_motion (ttl=40ms < 80ms delay)
        stale_cmd = _cmd([0.015] * 14, seq=1)
        stale_cmd['ttl_ms'] = 40
        node.subscriptions[0].cb(_String(json.dumps(stale_cmd)))
        deadline = time.monotonic() + 1.0
        while time.monotonic() < deadline and servo.info()['last'] is None:
            time.sleep(0.01)
        assert servo._sink._last_values == pytest.approx([0.0] * 14)
    finally:
        servo.close()

    # 2. Watchdog hold failure (missing sensor feedback on tick) latches motion_send_uncertain & motion_blocked and pauses
    bundle2 = _FakeBundle(verified_bounds=True)
    node2 = _FakeNode()
    servo2 = ArmServo(bundle2, node2)
    try:
        assert servo2.dispatch('start', {'input_topic': '/actucore/ik/cmd'})['state'] == 'ready'
        node2.subscriptions[0].cb(_String(json.dumps(_cmd([0.01] * 14, seq=1))))
        deadline = time.monotonic() + 1.0
        while time.monotonic() < deadline and servo2.info()['applied'] < 1:
            time.sleep(0.005)
        # Drop sensor feedback so watchdog hold fails on tick()
        bundle2.sensors.joint_positions = lambda: None
        deadline = time.monotonic() + 1.2
        while time.monotonic() < deadline and not bundle2.state.motion_blocked:
            time.sleep(0.02)
        assert bundle2.state.motion_send_uncertain is True
        assert bundle2.state.motion_blocked is True
        assert any(r == 'arm_servo_stop_send_failed' and exp is None for r, _, exp in bundle2.paused_calls)
    finally:
        servo2.close()
