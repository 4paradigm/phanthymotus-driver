"""Exercise the bundle, ROS callback and SDK command boundary offline."""

import json
import math
import sys
import threading
import time
from types import SimpleNamespace
from unittest.mock import patch

import pytest

from common.vendor_runtime import DriverBundle
from agilex.piper.device import build_plugins
from agilex.piper.servo import PiperServo
from test_piper_intent import IntentDriver


class Node:
    def __init__(self, name, **kwargs):
        self.name = name
        self.callback = None
        self.timer = None
        self.messages = []

    def create_subscription(self, message_type, topic, callback, qos):
        self.callback = callback
        return object()

    def create_publisher(self, message_type, topic, qos):
        self.publisher = SimpleNamespace(publish=self.messages.append)
        return self.publisher

    def create_timer(self, interval, callback):
        self.timer = callback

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
        'std_msgs.msg': SimpleNamespace(String=SimpleNamespace),
    }
    monkeypatch.setenv('PIPER_MOTION_ENABLED', '1')
    plugins = build_plugins({'data_dir': str(tmp_path), 'servo': {'enabled': True}}, 'test', ros)
    runtime = plugins[0]
    runtime.factory = IntentDriver
    sdk = runtime.connected().arm
    bundle = DriverBundle(plugins)
    servo_plugin = plugins[-1]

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
        servo_plugin.start()
        call('start', input_topic='/test/control')
        try:
            yield call, feed, sdk, runtime, bundle
        finally:
            servo_plugin.stop()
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


def test_cold_info_advertises_configured_bounds_without_opening_can(tmp_path):
    bounds = [(-30, 30)] * 6
    plugins = build_plugins({'data_dir': str(tmp_path), 'servo': {'enabled': True},
                             'joint_limits_deg': bounds}, 'test', None)
    runtime = plugins[0]
    with patch.object(runtime, 'connected', side_effect=AssertionError('Unexpected CAN open')):
        info = plugins[-1].info()
    assert runtime.driver is None
    assert info['topic_out'][0]['topic'] == '/test/piper_servo/state'
    assert PiperServo(runtime, '/test/').info()['topic_out'] == info['topic_out']
    assert info['control_interface']['limits']['lower'] == [math.radians(-30)] * 6
    assert info['control_interface']['limits']['upper'] == [math.radians(30)] * 6


def test_feedback_is_available_without_an_armed_session_and_uses_packet_timestamp(servo):
    call, _, sdk, runtime, bundle = servo
    servo_plugin = bundle.plugins[-1]
    feedback_node = servo_plugin._feedback_node
    servo_tool = next(tool for tool in bundle.get_all_tools() if tool['name'] == 'piper_servo')
    assert servo_tool['topic_out'][0]['format'] == 'state/joint'
    assert servo_tool['topic_out'][0]['topic'] == '/test/piper_servo/state'

    # The canvas can stop its command subscription while state continues.
    call('stop')
    assert 'piper_servo' in runtime.stopped_cards
    sdk.enabled = (False,) * 6
    state = runtime.driver.get_state()
    with patch.object(runtime.driver, 'get_state', return_value=state):
        feedback_node.timer()
    assert json.loads(feedback_node.messages[0].data) == {
        'schema': 'motus.control/1',
        'kind': 'joint_state',
        'dof': 6,
        'joint_names': [f'joint{i}' for i in range(1, 7)],
        'values': [math.radians(value) for value in state.joints_deg],
        'stamp_ms': int(state.feedback_time * 1000),
    }
    sdk.frozen = True
    feedback_node.timer()
    assert len(feedback_node.messages) == 1
    sdk.frozen = False
    servo_plugin.stop()
    feedback_node.timer()
    assert len(feedback_node.messages) == 1
    assert sdk.calls == []


def test_rebinding_reopens_the_servo_runtime_lifecycle(servo):
    call, _, _, runtime, _ = servo
    runtime.manual_motion_permission = True
    assert call('start', input_topic='/test/rebound')['state'] == 'ready'
    assert runtime.motion_enabled
    call('stop')
    assert not runtime.motion_enabled and not runtime.manual_motion_permission
    assert 'piper_servo' in runtime.stopped_cards
    assert call('start', input_topic='/test/control')['state'] == 'ready'
    assert 'piper_servo' not in runtime.stopped_cards


def test_feedback_callback_survives_bad_sdk_packet_and_publish_error(servo):
    _, _, _, runtime, bundle = servo
    node = bundle.plugins[-1]._feedback_node
    with patch.object(runtime.driver, 'get_state', return_value=SimpleNamespace()):
        node.timer()
    with patch.object(node.publisher, 'publish', side_effect=RuntimeError('Publish failed')):
        node.timer()
    with patch.object(runtime, 'closed', True):
        node.timer()
    assert not node.messages
    node.timer()
    assert len(node.messages) == 1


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


def test_stream_does_not_accumulate_target_lead_when_feedback_stays_still(servo):
    call, feed, sdk, _, _ = servo
    initial = sdk.raw
    sdk.follow = False
    arm(call)
    for seq in range(1, 8):
        feed(seq=seq, increment_deg=2)
        await_status(call, lambda result: result.get('applied_frames') == seq)
    assert joint_writes(sdk) == [(initial[0] + 100, *initial[1:])] * 7
    assert call('disarm')['hold_submitted']
    assert joint_writes(sdk)[-1] == initial


def test_stream_stops_if_the_measured_lead_and_step_limits_cannot_both_be_met(servo):
    call, feed, sdk, _, _ = servo
    arm(call)
    feed()
    await_status(call, lambda result: result.get('applied_frames') == 1)
    sdk.raw = (sdk.raw[0] + 201, *sdk.raw[1:])
    feed(seq=2)
    result = await_status(call, lambda result: result['state'] == 'disarmed')
    assert result['reason'] == 'Measured joints diverged from the last servo target.'
    assert result['applied_frames'] == 1
    assert joint_writes(sdk)[1:] == [sdk.raw]


def test_duplicate_frame_is_a_drop_not_a_rejection(servo):
    call, feed, _, _, _ = servo
    arm(call)
    feed()
    await_status(call, lambda result: result.get('applied_frames') == 1)
    feed()
    result = await_status(call, lambda result: result.get('last_drop'))
    assert 'not newer' in result['last_drop']
    assert 'last_rejection' not in result


def test_stop_uses_feedback_sampled_after_mode_submission(servo):
    call, feed, sdk, _, _ = servo
    arm(call)
    feed()
    await_status(call, lambda result: result.get('applied_frames') == 1)
    measured_on_hold = (sdk.raw[0] + 50, *sdk.raw[1:])

    def mode_then_new_feedback(*args):
        sdk.raw = measured_on_hold

    with patch.object(sdk, 'MotionCtrl_2', side_effect=mode_then_new_feedback):
        assert call('disarm')['hold_submitted']
    assert joint_writes(sdk)[-1] == measured_on_hold


def test_stream_rechecks_tracking_after_mode_submission(servo):
    call, feed, sdk, _, _ = servo
    arm(call)
    drifted_pose = (sdk.raw[0] + 900, *sdk.raw[1:])

    def mode_then_drift(*args):
        sdk.raw = drifted_pose

    with patch.object(sdk, 'MotionCtrl_2', side_effect=mode_then_drift):
        feed(increment_deg=2)
        status = await_status(call, lambda result: result['state'] == 'disarmed')
    assert 'tracking envelope' in status['reason']
    assert status['applied_frames'] == 0
    assert joint_writes(sdk) == [drifted_pose]  # Only the measured hold was sent.


@pytest.mark.parametrize(('invalid', 'diagnostic'), [
    ({'stamp_ms': 0}, 'last_rejection'),
    ({'obs_stamp_ms': 0}, 'last_drop'),
    ({'gripper': .015}, 'last_rejection'),
    ({'values': [100, 0, 0, 0, 0, 0]}, 'last_rejection'),
    ({'dof': 7}, 'last_rejection'),
])
def test_invalid_commands_do_not_reach_can(servo, invalid, diagnostic):
    call, feed, sdk, _, _ = servo
    arm(call)
    feed(**invalid)
    await_status(call, lambda result: result.get(diagnostic))
    assert call('disarm')['state'] == 'disarmed'
    assert sdk.calls == []


def test_arm_control_stop_disarms_stream(servo):
    call, feed, sdk, _, bundle = servo
    arm(call)
    feed()
    await_status(call, lambda result: result.get('applied_frames') == 1)
    result = bundle.dispatch('arm_control', {'action': 'stop_motion'})
    assert result['operation_stopping'] is True
    result = await_status(call, lambda status: status['state'] == 'disarmed')
    assert result['state'] == 'disarmed' and result['hold_submitted']
    assert len(joint_writes(sdk)) == 2


@pytest.mark.parametrize('target', ['all', 'arm', 'gripper'])
def test_scoped_halt_cancels_servo_only_for_arm_targets(servo, target):
    call, feed, sdk, runtime, _ = servo
    arm(call)
    feed()
    await_status(call, lambda result: result.get('applied_frames') == 1)
    # The unified bundle publishes Arm control's Stop. The retained
    # piper_stop card dispatches to this same legacy runtime handler.
    result = runtime.halt(target)
    assert result['operation_stopping'] is (target != 'gripper')
    if target == 'gripper':
        assert not runtime.cancel.is_set()
        call('disarm')
    status = await_status(call, lambda result: result['state'] == 'disarmed')
    assert status['hold_submitted'] is True
    assert len(joint_writes(sdk)) == 2


def test_pending_stop_is_visible_while_hold_submission_is_in_flight(servo):
    call, feed, sdk, runtime, bundle = servo
    runtime.manual_motion_permission = True
    arm(call)
    feed()
    await_status(call, lambda result: result.get('applied_frames') == 1)
    hold_started = threading.Event()
    release_hold = threading.Event()
    send = sdk.JointCtrl

    def slow_hold(*target):
        hold_started.set()
        if not release_hold.wait(5):
            raise RuntimeError('Test failed to release the hold')
        send(*target)

    with patch.object(sdk, 'JointCtrl', side_effect=slow_hold):
        try:
            assert call('stop')['state'] == 'disarming'
            assert not runtime.motion_enabled
            assert hold_started.is_set()
            result = call('info')
            assert result['state'] == 'disarming'
            tool = next(tool for tool in bundle.get_all_tools() if tool['name'] == 'piper_servo')
            assert result['state'] in tool['inputSchema']['x-stop']['pending_states']
        finally:
            release_hold.set()
        assert call('disarm')['hold_submitted'] is True


@pytest.mark.parametrize('stop_path', ['block_motion', 'arm_control_stop'])
def test_permission_revocation_cancels_servo_and_still_holds(servo, stop_path):
    call, feed, sdk, runtime, bundle = servo
    runtime.manual_motion_permission = True
    arm(call)
    feed(increment_deg=1.)
    await_status(call, lambda result: result.get('applied_frames') == 1)
    if stop_path == 'block_motion':
        result = runtime.motion_permission('block_motion')
    else:
        result = bundle.dispatch('arm_control', {'action': 'stop'})
    assert result['operation_stopping'] is True
    assert runtime.cancel.is_set() and runtime.driver.cancelled.is_set()
    assert not runtime.motion_enabled
    status = await_status(call, lambda result: result['state'] == 'disarmed')
    assert status['hold_submitted'] is True
    assert joint_writes(sdk) == [sdk.raw, sdk.raw]
    stopped = call('stop')
    assert stopped['state'] == 'idle'
    assert stopped['hold_submitted'] is True


def test_lost_feedback_reports_hold_unconfirmed(servo):
    call, feed, sdk, runtime, bundle = servo
    tool = next(tool for tool in bundle.get_all_tools() if tool['name'] == 'piper_servo')
    assert tool['inputSchema']['x-stop']['failed_states'] == ['stop_unconfirmed']
    arm(call)
    feed()
    await_status(call, lambda result: result.get('applied_frames') == 1)
    with patch.object(runtime.driver, 'get_state', side_effect=RuntimeError('feedback lost')):
        result = await_status(call, lambda result: result['state'] == 'stop_unconfirmed')
    assert result['hold_error'] == 'feedback lost'
    assert len(joint_writes(sdk)) == 1
    assert arm(call)['previous_hold_error'] == 'feedback lost'
    assert call('disarm')['previous_hold_error'] == 'feedback lost'
    call('stop')
    assert call('start', input_topic='/test/rebound')['previous_hold_error'] == 'feedback lost'
    arm(call)
    feed()
    await_status(call, lambda result: result.get('applied_frames') == 1)
    result = call('disarm')
    assert result['hold_submitted'] is True
    assert 'previous_hold_error' not in result


def test_bundle_stop_destroys_both_nodes_if_executor_removal_fails(servo):
    _, _, _, runtime, bundle = servo
    plugin = bundle.plugins[-1]
    command_node, feedback_node = plugin._node, plugin._feedback_node
    remove = runtime.ros2.executor_core.remove_node

    def remove_then_fail(node):
        remove(node)
        if node is command_node:
            raise RuntimeError('executor removal failed')

    with patch.object(runtime.ros2.executor_core, 'remove_node', side_effect=remove_then_fail):
        with patch.object(command_node, 'destroy_node') as destroy_command, \
                patch.object(feedback_node, 'destroy_node') as destroy_feedback:
            with pytest.raises(RuntimeError, match='executor removal failed'):
                plugin.stop()
            destroy_command.assert_called_once()
            destroy_feedback.assert_called_once()
