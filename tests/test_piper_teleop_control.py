"""Dry-run PR #937 Cartesian gamepad contract, guards, and lifecycle tests (no ROS/CAN)."""
import json
from pathlib import Path
import sys
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
import yaml

from agilex.piper import teleop_control as pad
from common.vendor_runtime import DriverBundle


def _make_preview(monkeypatch, extra_teleop=None):
    config = yaml.safe_load((Path(pad.__file__).parent / 'config.yaml').read_text())
    assert config['teleop_control']['enabled'] is False
    if extra_teleop:
        config = {**config, 'teleop_control': {**config['teleop_control'], **extra_teleop}}
    node = Mock()
    for name in ('rclpy', 'rclpy.node', 'rclpy.qos', 'std_msgs', 'std_msgs.msg'):
        monkeypatch.setitem(sys.modules, name, Mock(Node=Mock(return_value=node)))
    ros = SimpleNamespace(ctx_core=object(), executor_core=Mock())
    card = pad.TeleopControl(ros, config)
    bundle = DriverBundle([card])
    bundle.start_all()
    node.create_subscription.assert_not_called()
    assert card.get_tool()['topic_in'] == [{'format': 'data/teleop-gamepad'}]
    with pytest.raises(ValueError):
        bundle.dispatch(pad.NAME, {'action': 'start'})
    args = {'action': 'start', 'input_topic': '/teleop/gamepad'}
    assert bundle.dispatch(pad.NAME, args)['state'] == 'waiting'
    bundle.dispatch(pad.NAME, args)
    node.create_subscription.assert_called_once()
    callback = node.create_subscription.call_args.args[2]
    clock = Mock(return_value=1_000_000_000)
    monkeypatch.setattr(pad, 'monotonic_ns', clock)

    def feed(active=True, axes_override=None, buttons_override=None, **changes):
        clock.return_value += 20_000_000
        t = clock.return_value
        axes = dict.fromkeys((*pad.AXES, 'l2', 'r2'), 0.0)
        if axes_override:
            axes.update(axes_override)
        buttons = dict.fromkeys(pad.BUTTONS, False)
        buttons['l1'] = bool(active)
        if buttons_override:
            buttons.update(buttons_override)
        data = dict(
            schema='motus.teleop.command/1', kind='gamepad', clock_id=card.clock,
            instance_id='pad', device_id='fake', connection_epoch=1, space_epoch=0,
            sequence=t, received_monotonic_ns=t, last_event_monotonic_ns=t,
            connected=True, active=active, deadman_left=buttons['l1'], deadman_right=buttons['r1'],
            boost=False, controls={
                'axes': {k: {'available': True, 'value': [v]} for k, v in axes.items()},
                'buttons': {k: {'available': True, 'pressed': buttons[k]} for k in pad.BUTTONS},
            },
        )
        data.update(changes)
        callback(SimpleNamespace(data=json.dumps(data)))
        return bundle.dispatch(pad.NAME, {'action': 'info'})

    return bundle, feed, clock, node, ros


@pytest.fixture
def preview(monkeypatch):
    bundle, feed, clock, node, ros = _make_preview(monkeypatch)
    yield bundle, feed, clock
    bundle.stop_all()
    node.create_publisher.assert_not_called()
    node.destroy_node.assert_called_once()
    ros.executor_core.remove_node.assert_called_once_with(node)


def test_cartesian_translation_slew_boost_and_gripper(preview):
    bundle, feed, _ = preview
    assert feed()['state'] == 'release_required'
    ready = feed(False)
    assert ready['state'] == 'ready' and ready['mode'] == 'cartesian'
    pose0 = ready['simulated_pose_mm_deg']

    # First active frame enters preview at zero twist; second frame ramps smoothly via slew limiter.
    first = feed(True, {'ly': 1.0, 'r2': 1.0})
    assert first['state'] == 'preview' and first['twist'][0] == 0.0
    second = feed(True, {'ly': 1.0, 'r2': 1.0})
    assert 0.0 < second['twist'][0] < pad.DEFAULT_LIN_SPEED
    for _ in range(18):
        out = feed(True, {'ly': 1.0, 'r2': 1.0})
    assert out['dry_run'] is True
    assert out['simulated_pose_mm_deg'][0] > pose0[0] + 15.0
    assert out['simulated_pose_mm_deg'][2] > pose0[2] + 15.0
    assert abs(out['simulated_pose_mm_deg'][1] - pose0[1]) < 2.0

    # Triangle toggles boost speed; Circle/Square/Cross control gripper edges.
    boosted = feed(True, {'lx': 1.0}, {'triangle': True})
    assert boosted['boost_active'] is True
    for _ in range(15):
        boosted = feed(True, {'lx': 1.0})
    assert boosted['twist'][1] == pytest.approx(-pad.DEFAULT_BOOST_LIN)
    opened = feed(True, buttons_override={'circle': True})
    assert opened['simulated_gripper_mm'] == 70.0 and opened['gripper_closed'] is False
    closed = feed(True, buttons_override={'square': True})
    assert closed['simulated_gripper_mm'] == 0.0 and closed['gripper_closed'] is True
    toggled = feed(True, buttons_override={'cross': True})
    assert toggled['simulated_gripper_mm'] == 70.0 and toggled['gripper_closed'] is False

    # Releasing deadman freezes pose and joints; gripper persists across stop.
    frozen = feed(False)
    assert frozen['simulated_joints_deg'] == toggled['simulated_joints_deg']
    assert frozen['twist'] == [0.0] * 6
    bundle.dispatch(pad.NAME, {'action': 'stop'})
    assert feed()['state'] == 'idle'


def test_clik_vertical_precision_and_position_priority_limit_yield(preview):
    _, feed, _ = preview
    ready = feed(False)
    x0, y0 = ready['simulated_pose_mm_deg'][:2]
    feed(True)
    # Rise past J5=+68 deg soft limit: active-set projection locks J5, yields wrist pitch,
    # and keeps climbing straight along (x0, y0) until the 540 mm reach sphere instead of stalling early.
    saw_j5_yield = False
    for _ in range(180):
        top = feed(True, {'r2': 1.0})
        if 'joint_limit_guard' in top['guards'] and 'J5' in top['limited_joints']:
            saw_j5_yield = True
        if 'reach_guard' in top['guards']:
            break
    assert saw_j5_yield
    assert top['simulated_pose_mm_deg'][2] > 450.0
    assert abs(top['simulated_pose_mm_deg'][0] - x0) < 1.5
    assert abs(top['simulated_pose_mm_deg'][1] - y0) < 1.5

    # Drop straight down >400 mm to the 50 mm floor; J5 releases immediately with zero windup.
    # Allow a brief slew reversal from the reach sphere tangent, then verify <0.5 mm straightness.
    for _ in range(8):
        out = feed(True, {'l2': 1.0})
    x_line, y_line = out['simulated_pose_mm_deg'][:2]
    max_xy = 0.0
    for _ in range(320):
        out = feed(True, {'l2': 1.0})
        xy = ((out['simulated_pose_mm_deg'][0] - x_line) ** 2 + (out['simulated_pose_mm_deg'][1] - y_line) ** 2) ** 0.5
        max_xy = max(max_xy, xy)
        if 'floor_guard' in out['guards']:
            break
    assert 'floor_guard' in out['guards']
    assert out['simulated_pose_mm_deg'][2] >= 48.0
    assert max_xy < 0.5
    assert out['limited_joints'] == []

    # Lifting back up (+Z via R2=1) must work immediately with zero rebound.
    z_floor = out['simulated_pose_mm_deg'][2]
    for _ in range(15):
        lifted = feed(True, {'r2': 1.0})
    assert lifted['simulated_pose_mm_deg'][2] > z_floor + 8.0
    assert 'floor_guard' not in lifted['guards']

    # Push straight outward (+X via LY=1) until hitting reach sphere; retracting must work.
    for _ in range(160):
        out = feed(True, {'ly': 1.0})
    assert 'reach_guard' in out['guards']
    x_wall = out['simulated_pose_mm_deg'][0]
    for _ in range(15):
        pulled = feed(True, {'ly': -1.0})
    assert pulled['simulated_pose_mm_deg'][0] < x_wall - 8.0


def test_deadman_side_left_only(monkeypatch):
    bundle, feed, _, node, ros = _make_preview(monkeypatch, {'deadman_side': 'left'})
    try:
        assert feed(False)['state'] == 'ready'
        r1_only = feed(True, {'ly': 1.0}, {'l1': False, 'r1': True}, deadman_left=False, deadman_right=True)
        assert r1_only['state'] == 'ready' and r1_only['twist'] == [0.0] * 6
        assert feed(True, {'ly': 1.0}, {'l1': True, 'r1': False})['state'] == 'preview'
    finally:
        bundle.stop_all()
        node.destroy_node.assert_called_once()
        ros.executor_core.remove_node.assert_called_once_with(node)


@pytest.mark.parametrize('change, buttons_override, reason', [
    ({'clock_id': 'wrong'}, None, 'invalid_input'),
    ({'controls': {}}, None, 'invalid_input'),
    ({'received_monotonic_ns': 1}, None, 'invalid_input'),
    ({'sequence': 0}, None, 'out_of_order'),
    ({'device_id': 'different'}, None, 'source_changed'),
    ({'connection_epoch': 2}, None, 'source_changed'),
    ({'connected': False}, None, 'disconnected'),
    ({}, {'ps': True}, 'ps_stop'),
])
def test_invalid_input_freezes_preview(preview, change, buttons_override, reason):
    _, feed, _ = preview
    home = feed(False)['simulated_joints_deg']
    feed()
    assert feed(True, buttons_override=buttons_override, **change)['state'] == reason
    assert feed()['state'] == 'release_required'
    assert feed(False)['simulated_joints_deg'] == home


def test_timeout_without_polling_and_with_info(preview):
    bundle, feed, clock = preview
    feed(False)
    feed()
    clock.return_value += pad.MAX_AGE + 1
    assert feed()['state'] == 'release_required'
    feed(False)
    feed()
    clock.return_value += pad.MAX_AGE + 1
    assert bundle.dispatch(pad.NAME, {'action': 'info'})['state'] == 'stale'
    assert feed()['simulated_gripper_mm'] == 0.0
