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
    def __init__(self, verified=True):
        self.verified = verified
        self.positions = [0.0] * 20

    def joint_bounds(self, card):
        assert card == 'arm'
        if not self.verified:
            raise RuntimeError('runtime arm limits not verified')
        return [(-1.5, 1.5)] * DOF

    def joint_positions(self):
        return (list(self.positions), time.monotonic())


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

    def require_motion_enabled(self):
        if self.motion_blocked:
            raise RuntimeError('motion is disabled')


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
    assert desc['frame'] == 'waist_yaw_link'
    assert desc['urdf_ref'] == 'model'
    assert [g['name'] for g in desc['groups']] == ['arm_l', 'arm_r']

    servo = ArmServo(_FakeBundle(), _FakeNode(), namespace='kuavo')
    tool = servo.tool()
    assert tool['name'] == 'arm_servo'
    assert tool['type'] == 'actuator'
    assert tool['topic_in'][0]['format'] == 'control/joint'
    assert tool['topic_out'][0]['format'] == 'state/joint'
    assert tool['topic_out'][0]['topic'] == '/kuavo/arm_servo/joint_state'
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
    _String = _install_std_msgs(monkeypatch)
    bundle = _FakeBundle(verified_bounds=False)
    node = _FakeNode()
    servo = ArmServo(bundle, node, config={'dry_run': False, 'expected_hz': 20.0})
    try:
        servo.dispatch('start', {'input_topic': '/actucore/ik/cmd'})
        node.subscriptions[0].cb(_String(json.dumps(_cmd([0.02] * 14, seq=1))))
        deadline = time.monotonic() + 1.5
        while time.monotonic() < deadline and servo.info()['state'] != 'paused':
            time.sleep(0.02)
        info = servo.info()
        assert info['state'] == 'paused'
        assert info['error'] is not None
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
