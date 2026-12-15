"""Exercise the bundle, ROS callback and SDK command boundary offline."""

import json
import math
import sys
import time
from types import SimpleNamespace
from unittest.mock import patch

import pytest

from common.vendor_runtime import DriverBundle
from agilex.piper.device import build_plugins
from test_piper_intent import IntentDriver


class Node:
    def __init__(self, name, **kwargs):
        self.callback = None

    def create_subscription(self, message_type, topic, callback, qos):
        self.callback = callback
        return object()

    def destroy_node(self):
        pass


@pytest.fixture
def servo(tmp_path, monkeypatch):
    nodes = []
    ros = SimpleNamespace(ctx_core=object(), executor_core=SimpleNamespace(
        add_node=lambda node: nodes.append(node) or True, remove_node=nodes.remove))
    modules = {
        'rclpy.node': SimpleNamespace(Node=Node),
        'rclpy.qos': SimpleNamespace(QoSProfile=lambda **kw: kw,
                                    ReliabilityPolicy=SimpleNamespace(BEST_EFFORT=1)),
        'std_msgs.msg': SimpleNamespace(String=object),
    }
    monkeypatch.setenv('PIPER_MOTION_ENABLED', '1')
    plugins = build_plugins({'data_dir': str(tmp_path), 'servo': {'enabled': True}}, 'test', ros)
    runtime = plugins[0]
    runtime.factory = IntentDriver
    sdk = runtime.connected().arm
    bundle = DriverBundle(plugins)

    def call(action, **args):
        return bundle.dispatch('piper_servo', {'action': action, **args})

    def feed(seq=1, *, increment_deg=0, **overrides):
        now = int(time.time() * 1000)
        joints = [math.radians(q / 1000) for q in sdk.raw]
        joints[0] += math.radians(increment_deg)
        message = {'schema': 'motus.control/1', 'mode': 'joint_position', 'dof': 6,
                   'stamp_ms': now, 'obs_stamp_ms': now, 'ttl_ms': 150,
                   'source': 'test', 'seq': seq, 'priority': 1, 'values': joints, **overrides}
        nodes[-1].callback(SimpleNamespace(data=json.dumps(message)))

    with patch.dict(sys.modules, modules):
        call('start', input_topic='/test/control')
        try:
            yield call, feed, sdk, runtime, bundle
        finally:
            call('stop')
            runtime.stop()


def await_status(call, predicate):
    deadline = time.monotonic() + 2.
    while time.monotonic() < deadline:
        result = call('info')
        if predicate(result):
            return result
        time.sleep(.005)
    pytest.fail(f'Unexpected servo status: {result}')


def arm(call):
    call('arm', workspace_clear=True, take_control=True)
    return await_status(call, lambda result: result['state'] == 'armed')


def joint_writes(sdk):
    return [entry[1] for entry in sdk.calls if entry[0] == 'joints']


def test_bind_is_passive_and_explicit_arm_requires_permission(servo):
    call, feed, sdk, runtime, _ = servo
    assert call('info')['control_interface']['joint_names'] == [f'joint{i}' for i in range(1, 7)]
    feed()
    assert sdk.calls == []
    with pytest.raises(ValueError, match='workspace_clear'):
        call('arm', take_control=True)
    runtime.motion_enabled = False
    with pytest.raises(RuntimeError):
        call('arm', workspace_clear=True, take_control=True)
    assert sdk.calls == []


def test_stream_clamps_first_frame_then_holds_and_releases_ownership(servo):
    call, feed, sdk, runtime, _ = servo
    initial = sdk.raw
    arm(call)
    with pytest.raises(RuntimeError, match='不会排队'):
        with runtime.operation('arm_control', 'set_joints'):
            pytest.fail('task acquired an arm already owned by servo')
    feed(increment_deg=2)
    await_status(call, lambda result: result.get('applied_frames') == 1)
    assert joint_writes(sdk)[0] == (initial[0] + 100, *initial[1:])
    status = await_status(call, lambda result: result['state'] == 'disarmed')
    assert status['reason'] == 'command_stream_expired'
    assert status['hold_submitted'] is True
    assert len(joint_writes(sdk)) == 2
    feed(seq=2)
    with runtime.operation('arm_control', 'set_joints'):
        assert len(joint_writes(sdk)) == 2


@pytest.mark.parametrize('invalid', [
    {'stamp_ms': 0}, {'obs_stamp_ms': 0}, {'gripper': .015},
    {'values': [100, 0, 0, 0, 0, 0]}, {'dof': 7},
])
def test_invalid_commands_do_not_reach_can(servo, invalid):
    call, feed, sdk, _, _ = servo
    arm(call)
    feed(**invalid)
    await_status(call, lambda result: result.get('last_rejection'))
    assert call('disarm')['state'] == 'disarmed'
    assert sdk.calls == []


def test_arm_control_stop_disarms_stream(servo):
    call, feed, sdk, _, bundle = servo
    arm(call)
    feed()
    await_status(call, lambda result: result.get('applied_frames') == 1)
    result = bundle.dispatch('arm_control', {'action': 'stop_motion'})
    assert result['state'] == 'disarmed' and result['hold_submitted']
    assert len(joint_writes(sdk)) == 2


def test_lost_feedback_reports_hold_unconfirmed(servo):
    call, feed, sdk, runtime, _ = servo
    arm(call)
    feed()
    await_status(call, lambda result: result.get('applied_frames') == 1)
    with patch.object(runtime.driver, 'get_state', side_effect=RuntimeError('feedback lost')):
        result = await_status(call, lambda result: result['state'] == 'stop_unconfirmed')
    assert result['hold_error'] == 'feedback lost'
    assert len(joint_writes(sdk)) == 1
