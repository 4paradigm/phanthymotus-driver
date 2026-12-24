"""Dry-run and guarded-CAN PR #937 Cartesian gamepad contract, guards, and lifecycle tests (no real ROS/CAN)."""
import json
from pathlib import Path
import sys
import tempfile
import threading
import time
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
import yaml

from agilex.piper import teleop_control as pad
from agilex.piper.teleop_kinematics import SINGULARITY_SIGMA_MIN
from agilex.piper.device import build_plugins
from common.vendor_runtime import DriverBundle
from test_piper_intent import IntentDriver


def _make_preview(monkeypatch, extra_teleop=None):
    config = yaml.safe_load((Path(pad.__file__).parent / 'config.yaml').read_text())
    assert config['teleop_control']['enabled'] is True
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
    started = bundle.dispatch(pad.NAME, args)
    assert started['state'] == 'ready' and started['input_state'] == 'waiting'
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


def test_capped_base_preview_is_simulator_only():
    cfg = yaml.safe_load((Path(pad.__file__).parent / 'config.yaml').read_text())
    with pytest.raises(ValueError, match='without a hardware runtime'):
        pad.TeleopControl(None, cfg, runtime=object(), preview_base_top_m=.2)
    info = pad.TeleopControl(None, cfg, preview_base_top_m=.2).dispatch('info', {})
    assert info['workspace']['base_top_mm'] == 200
    assert info['workspace']['r_max_mm'] is None
    assert info['limits']['reach_margin_mm'] is None
    original = pad.TeleopControl(None, cfg, runtime=object()).dispatch('info', {})
    assert original['workspace']['r_max_mm'] == 540
    assert original['workspace']['base_top_mm'] is None
    capped = pad.TeleopControl(
        None,
        {**cfg, 'teleop_control': {'workspace': {'z_min_m': .02, 'base_top_m': .22}}},
        runtime=object(),
    ).dispatch('info', {})
    assert capped['workspace']['z_min_mm'] == 20
    assert capped['workspace']['base_top_mm'] == 220
    assert capped['workspace']['r_max_mm'] == 540
    with pytest.raises(ValueError, match='base_top_m'):
        pad.TeleopControl(
            None,
            {**cfg, 'teleop_control': {'workspace': {'z_min_m': .10, 'base_top_m': .05}}},
            runtime=object(),
        )
    with pytest.raises(ValueError, match='not both'):
        pad.TeleopControl(
            None,
            {**cfg, 'teleop_control': {'workspace': {'base_top_m': .22}}},
            preview_base_top_m=.2,
        )


def test_operator_axis_inversion_applies_to_single_and_dual_teleop(monkeypatch):
    cfg = yaml.safe_load((Path(pad.__file__).parent / 'config.yaml').read_text())
    with pytest.raises(ValueError, match='invert_y'):
        pad.TeleopControl(None, {**cfg, 'teleop_control': {'invert_y': 'yes'}})
    with pytest.raises(ValueError, match='invert_x'):
        pad.TeleopControl(None, {**cfg, 'teleop_control': {'invert_x': 1}})

    bundle, feed, _, node, ros = _make_preview(monkeypatch, extra_teleop={'invert_y': True})
    try:
        feed(False)
        feed(True, {'lx': 1.0})
        out = feed(True, {'lx': 1.0})
        assert out['twist'][1] > 0.0
    finally:
        bundle.stop_all()

    env = _make_hw_env(monkeypatch, {**DUAL, 'invert_x': True, 'invert_y': True})
    try:
        assert env.card.left.invert_x is True and env.card.left.invert_y is True
        assert env.card.right.invert_x is True and env.card.right.invert_y is True
    finally:
        env.cleanup()


def test_body_margin_is_independent_of_site_config(monkeypatch):
    cfg = yaml.safe_load((Path(pad.__file__).parent / 'config.yaml').read_text())
    for settings in ({'joint_margin_deg': 3, 'workspace': {'z_min_m': .09}},
                     {'workspace': {'joint_margin_deg': 3, 'z_min_m': .09}}):
        card = pad.TeleopControl(None, {**cfg, 'teleop_control': settings})
        info = card.dispatch('info', {})
        assert info['joint_margin_deg'] == 3
        assert info['workspace']['configured_fields'] == ['z_min_m']
        assert info['workspace']['z_min_mm'] == 90
        assert info['workspace']['r_min_mm'] == 150
        assert info['constraint_state'] == 'inactive'


def test_preview_reports_soft_and_workspace_margins(preview):
    bundle, _, _ = preview
    card = bundle.plugins[0]
    card.joints = [7.65, 34.48, -55.95, 5.43, 64.4, 8.52]
    card._sync_target()
    limits = bundle.dispatch(pad.NAME, {'action': 'info'})['limits']
    assert limits['source'] == 'preview' and limits['nearest_joint'] == 'J5'
    assert limits['soft_margin_deg'][4] == pytest.approx(3.6)
    assert limits['base_margin_mm'] > 0
    card.joints = [-9.39, 11.92, -42.29, .97, 41.9, -3.23]
    card._sync_target()
    limits = bundle.dispatch(pad.NAME, {'action': 'info'})['limits']
    assert limits['base_margin_mm'] == pytest.approx(-1.3, abs=.1)
    assert limits['sigma_min'] < SINGULARITY_SIGMA_MIN


def test_cartesian_translation_slew_boost_and_gripper(preview):
    bundle, feed, _ = preview
    first_active = feed()
    assert first_active['state'] == 'ready' and first_active['input_state'] == 'release_required'
    ready = feed(False)
    assert ready['state'] == 'ready' and ready['input_state'] == 'ready' and ready['mode'] == 'cartesian'
    pose0 = ready['simulated_pose_mm_deg']

    # First active frame enters preview at zero twist; second frame ramps smoothly via slew limiter.
    first = feed(True, {'ly': 1.0, 'r2': 1.0})
    assert first['input_state'] == 'preview' and first['twist'][0] == 0.0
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
    stopped = bundle.dispatch(pad.NAME, {'action': 'stop'})
    assert stopped['state'] == 'idle' and stopped['input_state'] == 'idle'
    after_stop = feed()
    assert after_stop['state'] == 'idle' and after_stop['input_state'] == 'idle'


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
    assert out['simulated_pose_mm_deg'][2] >= 50.0
    assert out['constraint_state'] == 'blocked'
    assert max_xy < 0.5
    assert out['limited_joints'] == []

    # Lifting back up (+Z via R2=1) must work immediately with zero rebound.
    z_floor = out['simulated_pose_mm_deg'][2]
    for _ in range(15):
        lifted = feed(True, {'r2': 1.0})
    assert lifted['simulated_pose_mm_deg'][2] > z_floor + 8.0
    assert 'floor_guard' not in lifted['guards']
    assert lifted['constraint_state'] != 'blocked'

    # Push straight outward (+X via LY=1) until hitting reach sphere; retracting must work.
    for _ in range(160):
        out = feed(True, {'ly': 1.0})
    assert 'reach_guard' in out['guards']
    x_wall = out['simulated_pose_mm_deg'][0]
    for _ in range(15):
        pulled = feed(True, {'ly': -1.0})
    assert pulled['simulated_pose_mm_deg'][0] < x_wall - 8.0


def test_disconnected_start_does_not_pin_placeholder_epoch(preview):
    bundle, feed, _ = preview
    for _ in range(3):
        assert feed(False, connected=False, connection_epoch=22)['input_state'] == 'disconnected'
    assert feed(False, connection_epoch=23)['input_state'] == 'ready'
    assert feed(True, connection_epoch=23)['input_state'] == 'preview'
    assert feed(False, connected=False, connection_epoch=23)['input_state'] == 'disconnected'
    assert feed(True, connection_epoch=24)['input_state'] != 'preview'
    result = feed(False, connection_epoch=24, sequence=0)
    assert result['input_state'] == 'ready'
    assert feed(True, connection_epoch=24)['input_state'] == 'preview'
    assert feed(False, connection_epoch=23)['input_state'] == 'source_changed'


@pytest.mark.parametrize('side', ['left', 'right'])
def test_two_arm_routing_requires_release_between_sides(monkeypatch, side):
    bundle, feed, _, _, _ = _make_preview(monkeypatch, {'deadman_side': side})
    try:
        def press(left, right):
            return feed(left or right, {'ly': 1.0}, {'l1': left, 'r1': right})

        assert press(False, False)['input_state'] == 'ready'
        assert press(True, False)['input_state'] == ('preview' if side == 'left' else 'release_required')
        assert press(True, True)['input_state'] == 'release_required'
        assert press(False, True)['input_state'] == 'release_required'
        assert press(False, False)['input_state'] == 'ready'
        assert press(False, True)['input_state'] == ('preview' if side == 'right' else 'release_required')
        assert press(True, False)['input_state'] == 'release_required'
        assert feed(False, deadman_right=True)['input_state'] == 'invalid_input'
    finally:
        bundle.stop_all()


def test_teleop_instance_registration(monkeypatch):
    from agilex.piper import main

    launch = Mock()
    monkeypatch.setattr(main, 'run_driver', launch)
    for side in ('left', 'right'):
        config = dict(can_interface='can_' + side, ros_namespace='piper_' + side,
                      name='PiPER', teleop_control={'enabled': True})
        monkeypatch.setattr(main, 'load_config', Mock(return_value=config))
        monkeypatch.setenv('PIPER_TELEOP_SIDE', side)
        main.main()
        assert launch.call_args.args[1] == 'agilex-piper-driver-' + side
        assert launch.call_args.kwargs['config']['teleop_control']['deadman_side'] == side
    monkeypatch.setenv('PIPER_TELEOP_SIDE', 'left')
    with pytest.raises(ValueError, match='conflicting'):
        main.main()


def test_deadman_side_left_only(monkeypatch):
    bundle, feed, _, node, ros = _make_preview(monkeypatch, {'deadman_side': 'left'})
    try:
        assert feed(False)['input_state'] == 'ready'
        r1_only = feed(True, {'ly': 1.0}, {'l1': False, 'r1': True}, deadman_left=False, deadman_right=True)
        assert r1_only['input_state'] == 'release_required' and r1_only['twist'] == [0.0] * 6
        assert feed(False)['input_state'] == 'ready'
        assert feed(True, {'ly': 1.0}, {'l1': True, 'r1': False})['input_state'] == 'preview'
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
    bad = feed(True, buttons_override=buttons_override, **change)
    assert bad['input_state'] == reason
    if reason == 'invalid_input':
        assert bad['input_error']
    assert feed()['input_state'] == 'release_required'
    recovered = feed(False)
    assert recovered['simulated_joints_deg'] == home
    assert recovered['input_error'] is None


def test_timeout_without_polling_and_with_info(preview):
    bundle, feed, clock = preview
    card = next(iter(bundle.plugins))
    feed(False)
    feed()
    clock.return_value += pad.MAX_AGE + 1
    assert feed()['input_state'] == 'release_required'
    feed(False)
    feed()
    clock.return_value += pad.MAX_AGE + 1
    stale_info = bundle.dispatch(pad.NAME, {'action': 'info'})
    assert stale_info['state'] == 'ready' and stale_info['input_state'] == 'stale'
    # Read-only info must not mutate internal state machine.
    assert card.input_state == 'preview'
    assert feed()['simulated_gripper_mm'] == 0.0


def _wait_until(predicate, timeout=5.0, step=0.01, detail=None):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        value = predicate()
        if value:
            return value
        time.sleep(step)
    extra = f': {detail()}' if detail else ''
    raise AssertionError(f'Timed out waiting for hardware teleop state transition{extra}')


def _wait_info(env, predicate, timeout=5.0):
    last = {}

    def check():
        nonlocal last
        info = env.bundle.dispatch(pad.NAME, {'action': 'info'})
        last = info
        return info if predicate(info) else None

    def describe():
        if 'arms' in last:
            return {k: (v.get('hardware_state'), v.get('hardware_reason'), v.get('input_state'))
                    for k, v in last['arms'].items()}
        return (last.get('hardware_state'), last.get('hardware_reason'), last.get('input_state'))

    return _wait_until(check, timeout=timeout, detail=describe)


class _StepGate:
    """Pause a TeleopControl worker cleanly at each tick boundary (no wall-clock races)."""

    def __init__(self, monkeypatch, arm):
        self.arm = arm
        self._at_boundary = threading.Event()
        self._proceed = threading.Event()
        self._orig_set = arm._hw_cancel.set

        def wait(_timeout=None):
            if arm._hw_cancel.is_set():
                return True
            self._at_boundary.set()
            while not self._proceed.wait(0.05):
                if arm._hw_cancel.is_set():
                    return True
            self._proceed.clear()
            return arm._hw_cancel.is_set()

        def wake_on_set():
            self._orig_set()
            self._proceed.set()

        monkeypatch.setattr(arm._hw_cancel, 'wait', wait)
        monkeypatch.setattr(arm._hw_cancel, 'set', wake_on_set)

    def wait_boundary(self, timeout=2.0):
        assert self._at_boundary.wait(timeout), (
            f'Worker did not reach tick boundary '
            f'(state={self.arm._hw_state}, reason={self.arm._hw_reason})'
        )
        self._at_boundary.clear()

    def step(self, count=1):
        for _ in range(count):
            self._proceed.set()
            self.wait_boundary()

    def release(self):
        self._proceed.set()


def _make_hw_env(monkeypatch, extra_teleop=None, motion_enabled=True):
    tmp = tempfile.TemporaryDirectory()
    config = yaml.safe_load((Path(pad.__file__).parent / 'config.yaml').read_text())
    teleop_cfg = {**config['teleop_control'], 'enabled': True, 'hardware_rate_hz': 40}
    if extra_teleop:
        teleop_cfg.update(extra_teleop)
    config = {**config, 'data_dir': tmp.name, 'async_actions': False, 'teleop_control': teleop_cfg}
    node = Mock()
    for name in ('rclpy', 'rclpy.node', 'rclpy.qos', 'std_msgs', 'std_msgs.msg'):
        monkeypatch.setitem(sys.modules, name, Mock(Node=Mock(return_value=node)))
    ros = SimpleNamespace(ctx_core=object(), executor_core=Mock(), publisher=Mock())
    monkeypatch.setenv('PIPER_MOTION_ENABLED', '1' if motion_enabled else '0')
    plugins = build_plugins(config, 'agilex', ros)
    runtime = plugins[0]
    runtime.factory = IntentDriver
    card = plugins[-1]
    if teleop_cfg.get('mode') == 'dual':
        card.right.runtime.factory = IntentDriver
        clock_id = card.left.clock
    else:
        clock_id = card.clock
    bundle = DriverBundle([runtime, card])
    bundle.start_all()
    driver = runtime.connected()
    sdk = driver.arm
    sdk.raw = (0, 65000, -55000, 0, 20000, 0)

    bundle.dispatch(pad.NAME, {'action': 'start', 'input_topic': '/teleop/gamepad'})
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
            schema='motus.teleop.command/1', kind='gamepad', clock_id=clock_id,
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

    def cleanup():
        bundle.stop_all()
        runtime.stop()
        tmp.cleanup()

    return SimpleNamespace(
        bundle=bundle, runtime=runtime, card=card, driver=driver,
        sdk=sdk, feed=feed, clock=clock, cleanup=cleanup,
    )


DUAL = {'mode': 'dual', 'arms': {'left': {'can_interface': 'can0'}, 'right': {'can_interface': 'can1'}}}


def test_dual_rejects_ambiguous_interfaces(monkeypatch):
    from agilex.piper.teleop_dual import DualTeleopControl

    monkeypatch.delenv('PIPER_TELEOP_SIDE', raising=False)
    for right in ('can0', '', None):
        cfg = {'can_interface': 'can0', 'joint_limits_deg': [(-90, 90)] * 6, 'teleop_control': {
            'arms': {'left': {'can_interface': 'can0'}, 'right': {'can_interface': right}}}}
        with pytest.raises(ValueError, match='CAN'):
            DualTeleopControl(None, cfg, None)


def test_dual_one_card_one_subscription_and_separate_teaching_exit(monkeypatch):
    env = _make_hw_env(monkeypatch, DUAL)
    try:
        tools = [t for t in env.bundle.get_all_tools() if t['name'] == pad.NAME]
        assert len(tools) == 1
        assert 'side' in tools[0]['inputSchema']['x-action-params']['arm']['params']
        assert not env.card.right.runtime.driver
        env.feed(False)
        req = dict(action='exit_teaching_and_hold', workspace_clear=True, take_control=True)
        with pytest.raises(ValueError, match='side'):
            env.bundle.dispatch(pad.NAME, req)
        right = env.card.right.runtime.connected().arm
        right.mode, right.teach = 'TEACHING_MODE(0x2)', 'STOP_RECORDING(0x2)'
        result = env.bundle.dispatch(pad.NAME, dict(req, side='right'))
        assert result['side'] == 'right' and result['executed']
        assert not env.sdk.calls
        assert env.feed(False)['dry_run']
    finally:
        env.cleanup()


def test_dual_alternates_after_confirmed_rest_and_cancels_peer_on_fault(monkeypatch):
    wall = [time.time()]
    monkeypatch.setattr(time, 'time', lambda: wall[0])
    env = _make_hw_env(monkeypatch, DUAL)
    try:
        left_gate = _StepGate(monkeypatch, env.card.left)
        right_gate = _StepGate(monkeypatch, env.card.right)
        env.feed(False)
        right = env.card.right.runtime.connected().arm
        right.raw = env.sdk.raw
        for side, gate in (('left', left_gate), ('right', right_gate)):
            env.bundle.dispatch(pad.NAME, dict(action='arm', side=side, workspace_clear=True, take_control=True))
            gate.wait_boundary()
            assert env.card.arms[side].hardware_state() == 'armed'

        # Advance virtual feedback time >= 0.5 s cleanly with both sides resting.
        for _ in range(3):
            wall[0] += 0.2
            left_gate.step()
            right_gate.step()
        assert env.bundle.dispatch(pad.NAME, {'action': 'info'})['ready_to_select'] is True

        env.feed(True, {'ly': .5})
        left_gate.step(2)
        assert env.card.left.snapshot_info()['applied_frames'] >= 2
        assert not right.calls

        # Pressing both inhibits both; pressing R1 before left settles reports waiting_for_peer_settle.
        env.feed(True, {'ly': .5}, {'r1': True})
        env.feed(False)
        left_gate.step()
        assert env.card.left.hardware_state() == 'armed'
        inhibited = env.feed(True, {'ly': .5}, {'l1': False, 'r1': True})
        assert inhibited['arms']['right']['input_state'] == 'release_required'
        assert inhibited['arms']['right']['input_error'] == 'waiting_for_peer_settle'
        assert any(e['event'] == 'input_release_required' and e.get('detail') == 'waiting_for_peer_settle'
                   for e in inhibited['arms']['right']['recent_events'])

        env.feed(False)
        for _ in range(3):
            wall[0] += 0.2
            left_gate.step()
            right_gate.step()
        assert env.bundle.dispatch(pad.NAME, {'action': 'info'})['ready_to_select'] is True
        assert not right.calls

        before = env.sdk.raw
        env.feed(True, {'ly': .5}, {'l1': False, 'r1': True})
        right_gate.step(2)
        assert env.card.right.snapshot_info()['applied_frames'] >= 2
        assert env.sdk.raw == before

        env.sdk.frozen = True
        left_gate.release()
        right_gate.release()
        end = _wait_info(env, lambda s: all(a['hardware_state'] in ('disarmed', 'stop_unconfirmed')
                                            for a in s['arms'].values()))
        assert end['arms']['right']['hold_submitted']
        assert end['arms']['left']['hardware_reason']
    finally:
        env.cleanup()


def test_single_arm_exits_armed_when_input_goes_stale_before_motion(monkeypatch):
    env = _make_hw_env(monkeypatch)
    try:
        env.feed(False)
        env.bundle.dispatch(pad.NAME, {'action': 'arm', 'workspace_clear': True, 'take_control': True})
        _wait_info(env, lambda s: s['hardware_state'] == 'armed')
        env.clock.return_value += pad.MAX_AGE + 1
        ended = _wait_info(env, lambda s: s['hardware_state'] == 'disarmed')
        assert ended['hardware_reason'] == 'stale'
        assert ended['hold_submitted'] is False
        assert [c for c in env.sdk.calls if c[0] == 'joints'] == []
    finally:
        env.cleanup()


def test_dual_single_side_init_failure_cancels_armed_peer_and_stop_cleans_up(monkeypatch):
    env = _make_hw_env(monkeypatch, DUAL)
    try:
        env.feed(False)
        right = env.card.right.runtime.connected().arm
        right.raw = env.sdk.raw
        env.bundle.dispatch(pad.NAME, dict(action='arm', side='left', workspace_clear=True, take_control=True))
        _wait_info(env, lambda s: s['arms']['left']['hardware_state'] == 'armed')

        # Right side fails controller idle check during arming -> must cancel armed left peer.
        right.reached = False
        env.bundle.dispatch(pad.NAME, dict(action='arm', side='right', workspace_clear=True, take_control=True))
        ended = _wait_info(env, lambda s: all(a['hardware_state'] == 'disarmed' for a in s['arms'].values()))
        assert ended['arms']['right']['hardware_reason']
        assert ended['arms']['left']['hardware_state'] == 'disarmed'
        assert [c for c in env.sdk.calls if c[0] == 'joints'] == []

        # Arm both, then verify stop disarms both and disconnects secondary runtime.
        right.reached = True
        env.feed(False)
        for side in ('left', 'right'):
            env.bundle.dispatch(pad.NAME, dict(action='arm', side=side, workspace_clear=True, take_control=True))
            _wait_info(env, lambda s: s['arms'][side]['hardware_state'] == 'armed')
        stopped = env.bundle.dispatch(pad.NAME, {'action': 'stop'})
        assert stopped['state'] == 'idle'
        assert all(a['hardware_state'] == 'disarmed' for a in stopped['arms'].values())
        assert env.card.right.runtime.driver is None
    finally:
        env.cleanup()


def test_dual_rejects_arm_when_permission_missing_or_peer_cancelling(monkeypatch):
    env = _make_hw_env(monkeypatch, DUAL, motion_enabled=False)
    try:
        env.feed(False)
        with pytest.raises(RuntimeError):
            env.bundle.dispatch(pad.NAME, dict(action='arm', side='left', workspace_clear=True, take_control=True))

        env.runtime.motion_enabled = True
        env.card.right.runtime.motion_enabled = True
        env.card.right.runtime.connected().arm.raw = env.sdk.raw
        left_gate = _StepGate(monkeypatch, env.card.left)
        right_gate = _StepGate(monkeypatch, env.card.right)
        env.bundle.dispatch(pad.NAME, dict(action='arm', side='left', workspace_clear=True, take_control=True))
        left_gate.wait_boundary()
        assert env.card.left.hardware_state() == 'armed'

        # If armed peer has a pending cancel, arming the other side must be refused deterministically.
        env.card.left.request_cancel()
        with pytest.raises(RuntimeError, match='Check both arm states'):
            env.bundle.dispatch(pad.NAME, dict(action='arm', side='right', workspace_clear=True, take_control=True))

        # Once the cancelled peer exits, cancel bit clears so both arms can re-arm without tick-1 abort.
        left_gate.release()
        _wait_info(env, lambda s: s['arms']['left']['hardware_state'] == 'disarmed')
        assert env.card.left.is_cancel_requested() is False
        env.feed(False)
        for side, gate in (('left', left_gate), ('right', right_gate)):
            env.bundle.dispatch(pad.NAME, dict(action='arm', side=side, workspace_clear=True, take_control=True))
            gate.wait_boundary()
            assert env.card.arms[side].hardware_state() == 'armed'
        left_gate.step()
        right_gate.step()
        assert env.card.left.hardware_state() == 'armed'
        assert env.card.right.hardware_state() == 'armed'
    finally:
        env.cleanup()


def test_teaching_exit_is_explicit_and_only_on_teleop(monkeypatch):
    env = _make_hw_env(monkeypatch)
    try:
        action = 'exit_teaching_and_hold'
        schemas = {tool['name']: tool['inputSchema'] for tool in env.bundle.get_all_tools()}
        assert action not in schemas['arm_control']['x-action-params']
        assert schemas[pad.NAME]['x-manual-execution']
        assert schemas[pad.NAME]['x-action-params'][action]['params'] == ['workspace_clear', 'take_control']
        args = dict(action=action, workspace_clear=True, take_control=True, input_topic='/teleop/gamepad')
        env.sdk.mode = 'TEACHING_MODE(0x2)'
        env.sdk.teach = 'STOP_RECORDING(0x2)'
        target = env.sdk.raw
        env.feed(False)
        for key in ('workspace_clear', 'take_control'):
            with pytest.raises(ValueError, match=key):
                env.bundle.dispatch(pad.NAME, {**args, key: False})
        env.feed(True)
        with pytest.raises(RuntimeError, match='Release'):
            env.bundle.dispatch(pad.NAME, args)
        env.feed(False)
        env.clock.return_value += pad.MAX_AGE + 1
        with pytest.raises(RuntimeError, match='fresh'):
            env.bundle.dispatch(pad.NAME, args)
        env.feed(False)
        env.runtime.motion_enabled = False
        with pytest.raises(RuntimeError, match='disabled'):
            env.bundle.dispatch(pad.NAME, args)
        env.runtime.motion_enabled = True
        env.sdk.teach = 'START_RECORDING(0x1)'
        with pytest.raises(RuntimeError, match='Teaching'):
            env.bundle.dispatch(pad.NAME, args)
        assert env.sdk.calls == []
        env.sdk.teach = 'STOP_RECORDING(0x2)'
        result = env.bundle.dispatch(pad.NAME, args)
        assert result['executed'] and result['control_mode'].startswith('CAN_CTRL')
        assert result['hardware_state'] == 'disarmed'
        assert {c[0] for c in env.sdk.calls} == {'firmware_query', 'mode', 'joints'}
        assert all(c[1] == target for c in env.sdk.calls if c[0] == 'joints')
        env.sdk.calls.clear()
        assert not env.bundle.dispatch(pad.NAME, args)['executed']
        assert env.sdk.calls == []
    finally:
        env.cleanup()


def test_teaching_exit_cannot_ignore_disarm(monkeypatch):
    env = _make_hw_env(monkeypatch)
    try:
        env.feed(False)
        env.sdk.mode = 'TEACHING_MODE(0x2)'
        env.sdk.teach = 'STOP_RECORDING(0x2)'
        args = dict(action='exit_teaching_and_hold', workspace_clear=True, take_control=True)

        def interrupt(*args):
            env.card.disarm()

        monkeypatch.setattr(env.sdk, 'MotionCtrl_2', interrupt)
        with pytest.raises(RuntimeError, match='cancelled'):
            env.bundle.dispatch(pad.NAME, args)
        assert env.bundle.dispatch(pad.NAME, {'action': 'info'})['hardware_state'] == 'stop_unconfirmed'
        assert not any(c[0] == 'joints' for c in env.sdk.calls)
        with pytest.raises(RuntimeError, match='disarmed'):
            env.bundle.dispatch(pad.NAME, args)
    finally:
        env.cleanup()


@pytest.mark.parametrize('sign', [-1, 1])
def test_xy_step_scaling_preserves_line_after_sdk_rounding(monkeypatch, sign):
    import numpy as np

    env = _make_hw_env(monkeypatch, dict(hardware_rate_hz=20, max_hardware_step_deg=.6,
                                        linear_speed_m_s=.05))
    try:
        gate = _StepGate(monkeypatch, env.card)
        start = env.sdk.raw = (10300, 31400, -74100, -4500, 62800, 10100)
        env.feed(False)
        env.bundle.dispatch(pad.NAME, dict(action='arm', workspace_clear=True, take_control=True))
        gate.wait_boundary()
        assert env.card.hardware_state() == 'armed'
        env.feed(True, {'lx': sign})
        gate.step(12)
        assert env.card.snapshot_info()['applied_frames'] >= 12
        env.feed(False)
        gate.step()
        info = env.card.snapshot_info()
        assert info['hardware_state'] == 'armed', info['hardware_reason']
        targets = [start] + [c[1] for c in env.sdk.calls if c[0] == 'joints']
        assert np.max(np.abs(np.diff(targets, axis=0))) <= 600
        tip = np.array([env.card._kin.fk_and_jacobian(np.radians(np.array(q) / 1000))[0] for q in targets])
        delta = tip - tip[0]
        assert -sign * delta[-1, 1] > .004
        assert np.linalg.norm(delta[:, [0, 2]], axis=1).max() <= .0005
        trace = env.bundle.dispatch(pad.NAME, {'action': 'trace'})['samples']
        assert any(-sign * t['requested_twist'][1] > 0 for t in trace)
    finally:
        env.cleanup()


def test_hardware_arm_requires_confirmations_permission_and_idle_gate(monkeypatch):
    env = _make_hw_env(monkeypatch, motion_enabled=False)
    try:
        tool_def = env.card.get_tool()
        schema = tool_def['inputSchema']
        assert schema['additionalProperties'] is False
        assert schema['x-resource'] == 'arm'
        assert schema['x-is-dangerous'] is True
        assert schema['x-hooks']['on_interrupt_motion'] == {'action': 'disarm'}
        assert schema['x-hooks']['on_interrupt_all'] == {'action': 'disarm'}

        with pytest.raises(ValueError):
            env.bundle.dispatch(pad.NAME, {'action': 'arm', 'workspace_clear': False, 'take_control': True})
        with pytest.raises(ValueError):
            env.bundle.dispatch(pad.NAME, {'action': 'arm', 'workspace_clear': True, 'take_control': False})
        with pytest.raises(RuntimeError):
            env.bundle.dispatch(pad.NAME, {'action': 'arm', 'workspace_clear': True, 'take_control': True})

        env.runtime.motion_enabled = True
        with pytest.raises(RuntimeError, match='Release both deadman buttons'):
            env.bundle.dispatch(pad.NAME, {'action': 'arm', 'workspace_clear': True, 'take_control': True})

        env.feed(False)
        env.sdk.reached = False
        env.bundle.dispatch(pad.NAME, {'action': 'arm', 'workspace_clear': True, 'take_control': True})
        info = _wait_info(env, lambda s: s['hardware_state'] == 'disarmed' and s['hardware_reason'])
        assert 'still reports motion' in info['hardware_reason'].lower()
        assert [c for c in env.sdk.calls if c[0] == 'joints'] == []
    finally:
        env.cleanup()


def test_hardware_streams_bounded_cartesian_joints_and_holds_on_disarm(monkeypatch):
    env = _make_hw_env(monkeypatch)
    try:
        env.feed(False)
        env.bundle.dispatch(pad.NAME, {'action': 'arm', 'workspace_clear': True, 'take_control': True})
        _wait_info(env, lambda s: s['hardware_state'] == 'armed')
        assert [c for c in env.sdk.calls if c[0] == 'joints'] == []

        env.feed(True, {'ly': 1.0})
        info = _wait_info(env, lambda s: s['hardware_state'] == 'streaming' and s['applied_frames'] >= 3)
        assert info['dry_run'] is False
        joint_calls = [c[1] for c in env.sdk.calls if c[0] == 'joints']
        assert len(joint_calls) >= 3
        mode_calls = [c for c in env.sdk.calls if c[0] == 'mode']
        assert mode_calls and all(c[3] == pad.DEFAULT_SPEED_PERCENT for c in mode_calls)
        prev = (0, 65000, -55000, 0, 20000, 0)
        for cmd in joint_calls:
            for a, b in zip(prev, cmd):
                assert abs(b - a) / 1000.0 <= pad.DEFAULT_MAX_HW_STEP_DEG + 0.001
            prev = cmd

        disarmed = env.bundle.dispatch(pad.NAME, {'action': 'disarm'})
        assert disarmed['hardware_state'] == 'disarmed'
        assert disarmed['dry_run'] is True
        assert disarmed['hold_submitted'] is True
        assert disarmed['hold_error'] is None
    finally:
        env.cleanup()


def test_hardware_deadman_release_holds_and_resumes_cleanly(monkeypatch):
    env = _make_hw_env(monkeypatch)
    try:
        gate = _StepGate(monkeypatch, env.card)
        env.feed(False)
        env.bundle.dispatch(pad.NAME, {'action': 'arm', 'workspace_clear': True, 'take_control': True})
        gate.wait_boundary()
        assert env.card.hardware_state() == 'armed'

        env.feed(True, {'ly': 1.0})
        gate.step(2)
        assert env.card.snapshot_info()['applied_frames'] >= 2
        calls_before_release = len([c for c in env.sdk.calls if c[0] == 'joints'])

        env.feed(False)
        gate.step()
        after_release = env.card.snapshot_info()
        assert after_release['hardware_state'] == 'armed', after_release['hardware_reason']
        calls_after_release = [c for c in env.sdk.calls if c[0] == 'joints']
        assert len(calls_after_release) >= calls_before_release + 1
        assert calls_after_release[-1][1] == env.sdk.raw

        frames_before_resume = after_release['applied_frames']
        env.feed(True, {'r2': 1.0})
        gate.step(2)
        resumed = env.card.snapshot_info()
        assert resumed['hardware_state'] == 'streaming', resumed['hardware_reason']
        assert resumed['applied_frames'] >= frames_before_resume + 2
    finally:
        env.cleanup()


@pytest.mark.parametrize('fault', ['ps_stop', 'stale', 'release'])
def test_inflight_motion_rechecks_input_before_joint_submission(monkeypatch, fault):
    env = _make_hw_env(monkeypatch, {'hardware_gripper_enabled': True})
    try:
        env.sdk.gripper_enabled = True
        env.feed(False)
        env.bundle.dispatch(pad.NAME, {'action': 'arm', 'workspace_clear': True, 'take_control': True})
        _wait_info(env, lambda s: s['hardware_state'] == 'armed')
        initial = env.sdk.raw
        mode = env.sdk.MotionCtrl_2

        def interrupt(*args):
            # Inject between mode selection and JointCtrl, only on the first send.
            env.sdk.MotionCtrl_2 = mode
            mode(*args)
            if fault == 'stale':
                env.clock.return_value += pad.MAX_AGE + 1
            elif fault == 'ps_stop':
                env.feed(True, buttons_override={'ps': True})
            env.feed(False)
            if fault != 'release':
                env.feed(True, {'ly': 1.0})

        monkeypatch.setattr(env.sdk, 'MotionCtrl_2', interrupt)
        env.feed(True, {'ly': 1.0}, {'circle': True})
        _wait_until(lambda: any(c[0] == 'joints' for c in env.sdk.calls))
        assert [c[1] for c in env.sdk.calls if c[0] == 'joints'] == [initial]
        assert not any(c[0] == 'gripper' for c in env.sdk.calls)
        if fault != 'release':
            result = _wait_info(env, lambda s: s['hardware_state'] == 'disarmed')
            assert result['hardware_reason'] == fault
    finally:
        env.cleanup()


def test_hardware_stops_and_holds_on_watchdog_and_ps_stop(monkeypatch):
    # Case 1: PS emergency stop button
    env = _make_hw_env(monkeypatch)
    try:
        env.feed(False)
        env.bundle.dispatch(pad.NAME, {'action': 'arm', 'workspace_clear': True, 'take_control': True})
        _wait_info(env, lambda s: s['hardware_state'] == 'armed')
        env.feed(True, {'ly': 1.0})
        _wait_info(env, lambda s: s['applied_frames'] >= 2)

        env.feed(True, buttons_override={'ps': True})
        stopped = _wait_info(env, lambda s: s['hardware_state'] == 'disarmed')
        assert stopped['hardware_reason'] == 'ps_stop'
        assert stopped['hold_submitted'] is True
    finally:
        env.cleanup()

    # Case 2: 150ms watchdog stale timeout
    env2 = _make_hw_env(monkeypatch)
    try:
        env2.feed(False)
        env2.bundle.dispatch(pad.NAME, {'action': 'arm', 'workspace_clear': True, 'take_control': True})
        _wait_info(env2, lambda s: s['hardware_state'] == 'armed')
        env2.feed(True, {'ly': 1.0})
        _wait_info(env2, lambda s: s['applied_frames'] >= 2)

        env2.clock.return_value += pad.MAX_AGE + 1
        stale = _wait_info(env2, lambda s: s['hardware_state'] == 'disarmed')
        assert stale['hardware_reason'] == 'stale'
        assert stale['hold_submitted'] is True
    finally:
        env2.cleanup()


@pytest.mark.parametrize('fault', ['revoke_permission', 'stale_feedback', 'controller_error'])
def test_hardware_stops_on_runtime_faults(monkeypatch, fault):
    env = _make_hw_env(monkeypatch)
    try:
        env.feed(False)
        env.bundle.dispatch(pad.NAME, {'action': 'arm', 'workspace_clear': True, 'take_control': True})
        _wait_info(env, lambda s: s['hardware_state'] == 'armed')
        env.feed(True, {'ly': 1.0})
        _wait_info(env, lambda s: s['applied_frames'] >= 2)

        if fault == 'revoke_permission':
            env.runtime.motion_enabled = False
        elif fault == 'stale_feedback':
            env.sdk.frozen = True
        elif fault == 'controller_error':
            env.sdk.status = 'JOINT_COMM_ERROR(0x1)'

        ended = _wait_info(env, lambda s: s['hardware_state'] in ('disarmed', 'stop_unconfirmed'))
        assert ended['hardware_reason']
        if fault == 'revoke_permission':
            assert ended['hardware_state'] == 'disarmed'
            assert ended['hold_submitted'] is True
        else:
            assert ended['hardware_state'] == 'stop_unconfirmed'
            assert ended['hold_submitted'] is False
            assert ended['hold_error']
    finally:
        env.cleanup()


def test_hardware_aborts_on_tracking_error_divergence(monkeypatch):
    env = _make_hw_env(monkeypatch, extra_teleop={'max_tracking_error_deg': 0.5})
    try:
        env.feed(False)
        env.bundle.dispatch(pad.NAME, {'action': 'arm', 'workspace_clear': True, 'take_control': True})
        _wait_info(env, lambda s: s['hardware_state'] == 'armed')

        env.sdk.follow = False
        env.feed(True, {'ly': 1.0})
        aborted = _wait_info(env, lambda s: s['hardware_state'] == 'disarmed' and s['hardware_reason'])
        assert 'diverged' in aborted['hardware_reason'].lower()
        assert aborted['hold_submitted'] is True
    finally:
        env.cleanup()


def test_hardware_stop_unconfirmed_when_hold_fails(monkeypatch):
    env = _make_hw_env(monkeypatch)
    try:
        gate = _StepGate(monkeypatch, env.card)
        env.feed(False)
        env.bundle.dispatch(pad.NAME, {'action': 'arm', 'workspace_clear': True, 'take_control': True})
        gate.wait_boundary()
        assert env.card.hardware_state() == 'armed'
        env.feed(True, {'ly': 1.0})
        gate.step(2)
        assert env.card.snapshot_info()['applied_frames'] >= 2

        def fail_joint_ctrl(*target):
            raise RuntimeError('CAN bus disconnected during hold')

        monkeypatch.setattr(env.sdk, 'JointCtrl', fail_joint_ctrl)
        disarmed = env.bundle.dispatch(pad.NAME, {'action': 'disarm'})
        assert disarmed['hardware_state'] == 'stop_unconfirmed'
        assert disarmed['hold_submitted'] is False
        assert 'CAN bus disconnected' in disarmed['hold_error']

        with pytest.raises(RuntimeError, match='stop_unconfirmed|unconfirmed'):
            env.bundle.dispatch(pad.NAME, {'action': 'arm', 'workspace_clear': True, 'take_control': True})

        cleared = env.bundle.dispatch(pad.NAME, {'action': 'stop'})
        assert cleared['hardware_state'] == 'disarmed'
    finally:
        env.cleanup()


def test_hardware_gripper_default_off_and_gated_when_enabled(monkeypatch):
    # Default: hardware_gripper_enabled is False -> no gripper CAN commands sent;
    # zero stick deflection also skips redundant JointCtrl writes.
    env = _make_hw_env(monkeypatch)
    try:
        env.sdk.gripper_enabled = True
        env.feed(False)
        env.bundle.dispatch(pad.NAME, {'action': 'arm', 'workspace_clear': True, 'take_control': True})
        _wait_info(env, lambda s: s['hardware_state'] == 'armed')
        env.feed(True, buttons_override={'circle': True})
        _wait_info(env, lambda s: s['hardware_state'] == 'streaming')
        time.sleep(0.06)
        assert [c for c in env.sdk.calls if c[0] == 'gripper'] == []
        assert [c for c in env.sdk.calls if c[0] == 'joints'] == []
    finally:
        env.cleanup()

    # Enabled + gripper ready: sends gripper command via public command_gripper and preserves grasp on disarm.
    env2 = _make_hw_env(monkeypatch, extra_teleop={'hardware_gripper_enabled': True})
    try:
        env2.sdk.gripper_enabled = True
        env2.feed(False)
        env2.bundle.dispatch(pad.NAME, {'action': 'arm', 'workspace_clear': True, 'take_control': True})
        _wait_info(env2, lambda s: s['hardware_state'] == 'armed')
        env2.feed(True, buttons_override={'circle': True})
        _wait_until(lambda: any(c[0] == 'gripper' for c in env2.sdk.calls))
        grip_calls_before = [c for c in env2.sdk.calls if c[0] == 'gripper']
        assert len(grip_calls_before) == 1
        assert grip_calls_before[0][1] == 70000

        env2.bundle.dispatch(pad.NAME, {'action': 'disarm'})
        assert [c for c in env2.sdk.calls if c[0] == 'gripper'] == grip_calls_before
    finally:
        env2.cleanup()

    # Syncs initial physical gripper openness on arm so Cross toggles in the right direction.
    env_sync = _make_hw_env(monkeypatch, extra_teleop={'hardware_gripper_enabled': True})
    try:
        env_sync.sdk.gripper_enabled = True
        env_sync.sdk.width = 65.0
        env_sync.feed(False)
        env_sync.bundle.dispatch(pad.NAME, {'action': 'arm', 'workspace_clear': True, 'take_control': True})
        armed = _wait_info(env_sync, lambda s: s['hardware_state'] == 'armed')
        assert armed['hardware_gripper_enabled'] is True
        assert armed['gripper_closed'] is False
        assert armed['simulated_gripper_mm'] == pytest.approx(65.0)
        env_sync.feed(True, buttons_override={'cross': True})
        _wait_until(lambda: any(c[0] == 'gripper' for c in env_sync.sdk.calls))
        assert [c for c in env_sync.sdk.calls if c[0] == 'gripper'][0][1] == 0
        closed_info = _wait_info(env_sync, lambda s: s['gripper_closed'] is True)
        assert closed_info['simulated_gripper_mm'] == pytest.approx(0.0)
    finally:
        env_sync.cleanup()

    # Enabled + gripper NOT enabled: refuses gripper command, aborts streaming, submits arm hold after motion.
    env3 = _make_hw_env(monkeypatch, extra_teleop={'hardware_gripper_enabled': True})
    try:
        env3.sdk.gripper_enabled = False
        env3.feed(False)
        env3.bundle.dispatch(pad.NAME, {'action': 'arm', 'workspace_clear': True, 'take_control': True})
        _wait_info(env3, lambda s: s['hardware_state'] == 'armed')
        env3.feed(True, {'ly': 0.5}, buttons_override={'circle': True})
        aborted = _wait_info(env3, lambda s: s['hardware_state'] == 'disarmed' and s['hardware_reason'])
        assert 'gripper' in aborted['hardware_reason'].lower()
        assert aborted['hold_submitted'] is True
        assert aborted['gripper_closed'] is True and aborted['simulated_gripper_mm'] == pytest.approx(env3.sdk.width)
        assert [c for c in env3.sdk.calls if c[0] == 'gripper'] == []
    finally:
        env3.cleanup()


def test_tip_offset_zero_selects_joint6_flange(monkeypatch):
    import numpy as np

    kin_tip = pad._PiperKinematics(tip_offset_z_m=pad.TIP_OFFSET_Z_M)
    kin_flange = pad._PiperKinematics(tip_offset_z_m=0.0)
    q_home = np.radians(pad.DEFAULT_WORK_POSE_DEG)
    p_tip, r_tip, _ = kin_tip.fk_and_jacobian(q_home)
    p_flange, r_flange, _ = kin_flange.fk_and_jacobian(q_home)
    assert np.allclose(r_tip, r_flange, atol=1e-9)
    delta = p_tip - p_flange
    assert abs(float(np.linalg.norm(delta)) - pad.TIP_OFFSET_Z_M) < 1e-6
    assert np.allclose(delta, r_flange[:, 2] * pad.TIP_OFFSET_Z_M, atol=1e-6)

    bundle, _, _, _, _ = _make_preview(monkeypatch, {'tip_offset_z_m': 0.0})
    try:
        card = next(iter(bundle.plugins))
        assert card._kin._tip[2, 3] == 0.0
    finally:
        bundle.stop_all()


def test_hardware_stop_during_active_motion_preserves_stop_unconfirmed(monkeypatch):
    env = _make_hw_env(monkeypatch)
    try:
        gate = _StepGate(monkeypatch, env.card)
        env.feed(False)
        env.bundle.dispatch(pad.NAME, {'action': 'arm', 'workspace_clear': True, 'take_control': True})
        gate.wait_boundary()
        assert env.card.hardware_state() == 'armed'
        env.feed(True, {'ly': 1.0})
        gate.step(2)
        assert env.card.snapshot_info()['applied_frames'] >= 2

        def fail_joint_ctrl(*target):
            raise RuntimeError('CAN bus lost during stop')

        monkeypatch.setattr(env.sdk, 'JointCtrl', fail_joint_ctrl)
        stopped = env.bundle.dispatch(pad.NAME, {'action': 'stop'})
        assert stopped['hardware_state'] == 'stop_unconfirmed'
        assert 'CAN bus lost' in stopped['hold_error']

        env.bundle.dispatch(pad.NAME, {'action': 'start', 'input_topic': '/teleop/gamepad'})
        with pytest.raises(RuntimeError, match='stop_unconfirmed|unconfirmed'):
            env.bundle.dispatch(pad.NAME, {'action': 'arm', 'workspace_clear': True, 'take_control': True})

        cleared = env.bundle.dispatch(pad.NAME, {'action': 'stop'})
        assert cleared['hardware_state'] == 'disarmed'
        assert cleared['hold_error'] is None
    finally:
        env.cleanup()


def test_hardware_arm_requires_deadman_release_if_already_held_and_rejects_busy_gate(monkeypatch):
    env = _make_hw_env(monkeypatch)
    try:
        # Busy runtime gate must reject arm synchronously.
        with env.runtime.operation('arm_control', 'move'):
            with pytest.raises(RuntimeError, match='busy'):
                env.bundle.dispatch(pad.NAME, {'action': 'arm', 'workspace_clear': True, 'take_control': True})

        # Active dry-run preview with deadman held must be rejected until released.
        env.feed(False)
        assert env.feed(True, {'ly': 1.0})['input_state'] == 'preview'
        with pytest.raises(RuntimeError, match='Release both deadman buttons'):
            env.bundle.dispatch(pad.NAME, {'action': 'arm', 'workspace_clear': True, 'take_control': True})
        assert [c for c in env.sdk.calls if c[0] == 'joints'] == []

        # Arming with released deadman succeeds; pressing deadman while arming
        # must still require a fresh release after armed is reached.
        assert env.feed(False)['input_state'] == 'ready'
        connected_orig = env.runtime.connected

        def press_during_arming(*args, **kwargs):
            drv = connected_orig(*args, **kwargs)
            env.feed(True, {'ly': 1.0})
            return drv

        monkeypatch.setattr(env.runtime, 'connected', press_during_arming)
        env.bundle.dispatch(pad.NAME, {'action': 'arm', 'workspace_clear': True, 'take_control': True})
        armed = _wait_info(env, lambda s: s['hardware_state'] == 'armed')
        assert armed['state'] == 'ready' and armed['input_state'] == 'release_required'

        # Continuing to hold deadman without releasing must NOT move hardware.
        env.feed(True, {'ly': 1.0})
        time.sleep(0.08)
        assert [c for c in env.sdk.calls if c[0] == 'joints'] == []

        # Releasing once then pressing deadman resumes streaming cleanly.
        assert env.feed(False)['input_state'] == 'ready'
        env.feed(True, {'ly': 1.0})
        streamed = _wait_info(env, lambda s: s['hardware_state'] == 'streaming' and s['applied_frames'] >= 2)
        assert streamed['applied_frames'] >= 2
    finally:
        env.cleanup()


@pytest.mark.parametrize('bad_cfg', [
    {'hardware_gripper_enabled': 'false'},
    {'tip_offset_z_m': -0.05},
    {'tip_offset_z_m': 0.5},
    {'linear_speed_m_s': float('nan')},
    {'linear_speed_m_s': True},
    {'speed_percent': True},
    {'speed_percent': 2.5},
    {'workspace': {'z_min_m': float('inf')}},
    {'workspace': False},
    {'workspace': {'floor_mm': 60}},
    {'workspace': {'joint_margin_deg': 2}, 'joint_margin_deg': 1},
    {'workspace': {'r_min_m': .3, 'r_max_m': .2}},
])
def test_invalid_teleop_config_rejected(bad_cfg):
    config = yaml.safe_load((Path(pad.__file__).parent / 'config.yaml').read_text())
    config = {**config, 'teleop_control': {**config['teleop_control'], **bad_cfg}}
    with pytest.raises(ValueError):
        pad.TeleopControl(SimpleNamespace(ctx_core=object(), executor_core=Mock()), config)


def test_hardware_gripper_rejects_stale_feedback(monkeypatch):
    env = _make_hw_env(monkeypatch, extra_teleop={'hardware_gripper_enabled': True})
    try:
        env.sdk.gripper_enabled = True
        orig_gripper = env.sdk.GetArmGripperMsgs
        stale_msg = orig_gripper()
        stale_msg.time_stamp = 0.0
        monkeypatch.setattr(env.sdk, 'GetArmGripperMsgs', lambda: stale_msg)

        env.feed(False)
        env.bundle.dispatch(pad.NAME, {'action': 'arm', 'workspace_clear': True, 'take_control': True})
        _wait_info(env, lambda s: s['hardware_state'] == 'armed')
        env.feed(True, {'ly': 0.5}, buttons_override={'circle': True})
        aborted = _wait_info(env, lambda s: s['hardware_state'] == 'disarmed' and s['hardware_reason'])
        assert 'stale' in aborted['hardware_reason'].lower() or '0.5' in aborted['hardware_reason']
        assert aborted['hold_submitted'] is True
        assert [c for c in env.sdk.calls if c[0] == 'gripper'] == []
    finally:
        env.cleanup()


def test_receive_blocks_dry_run_while_disarming_and_dispatch_rejects_extra_args(monkeypatch):
    bundle, feed, _, node, ros = _make_preview(monkeypatch)
    try:
        card = next(iter(bundle.plugins))
        with pytest.raises(ValueError, match='Unsupported parameter'):
            bundle.dispatch(pad.NAME, {'action': 'info', 'typo': 1})
        with pytest.raises(ValueError, match='Unsupported parameter'):
            bundle.dispatch(pad.NAME, {'action': 'arm', 'workspace_clear': True, 'take_control': True, 'extra': 1})
        # Canvas injects wired `input_topic` on non-start actions (e.g. info/arm/disarm).
        assert bundle.dispatch(pad.NAME, {'action': 'info', 'input_topic': '/teleop/gamepad'})['state'] == 'ready'

        ready = feed(False)
        joints_before = list(ready['simulated_joints_deg'])
        with card.lock:
            card._hw_state = 'disarming'
        out = feed(True, {'ly': 1.0})
        assert out['simulated_joints_deg'] == joints_before
        assert out['input_state'] != 'preview'
        with card.lock:
            card._hw_state = 'disarmed'
    finally:
        bundle.stop_all()
        node.destroy_node.assert_called_once()
        ros.executor_core.remove_node.assert_called_once_with(node)


def test_hardware_step_clamp_syncs_target_without_windup(monkeypatch):
    import numpy as np

    env = _make_hw_env(monkeypatch, extra_teleop={'max_hardware_step_deg': 0.1})
    try:
        env.feed(False)
        env.bundle.dispatch(pad.NAME, {'action': 'arm', 'workspace_clear': True, 'take_control': True})
        _wait_info(env, lambda s: s['hardware_state'] == 'armed')
        env.feed(True, {'ly': 1.0})
        _wait_info(env, lambda s: s['hardware_state'] == 'streaming' and s['applied_frames'] >= 5)
        with env.card.lock:
            fk_pos, _, _ = env.card._kin.fk_and_jacobian(np.radians(env.card.joints))
            drift = float(np.linalg.norm(env.card._target_pos - fk_pos))
        assert drift < 1e-3
    finally:
        env.cleanup()


def test_public_command_gripper_rejects_non_finite_and_bool(monkeypatch):
    env = _make_hw_env(monkeypatch)
    try:
        env.sdk.gripper_enabled = True
        for bad_width in (float('nan'), float('inf'), True, '20'):
            with pytest.raises(ValueError):
                env.driver.command_gripper(bad_width)
        assert [c for c in env.sdk.calls if c[0] == 'gripper'] == []
    finally:
        env.cleanup()


def test_hardware_bounded_lead_prevents_false_diverge_on_lagging_arm(monkeypatch):
    env = _make_hw_env(monkeypatch, extra_teleop={'max_lead_deg': 1.0, 'max_tracking_error_deg': 3.5})
    try:
        # Simulate realistic firmware lag: each JointCtrl moves 40% toward target.
        def lagging_joint_ctrl(*target):
            env.sdk.calls.append(('joints', target))
            env.sdk.raw = tuple(round(cur + 0.4 * (tgt - cur)) for cur, tgt in zip(env.sdk.raw, target))

        monkeypatch.setattr(env.sdk, 'JointCtrl', lagging_joint_ctrl)
        env.feed(False)
        env.bundle.dispatch(pad.NAME, {'action': 'arm', 'workspace_clear': True, 'take_control': True})
        _wait_info(env, lambda s: s['hardware_state'] == 'armed')

        env.feed(True, {'ly': 1.0})
        info = _wait_info(env, lambda s: s['hardware_state'] == 'streaming' and s['applied_frames'] >= 15)
        assert info['hardware_state'] == 'streaming'
        assert info['max_tracking_error_seen_deg'] <= 1.05
        assert any(e['event'] == 'armed' for e in info['recent_events'])
        assert any(e['event'] == 'streaming_start' for e in info['recent_events'])

        disarmed = env.bundle.dispatch(pad.NAME, {'action': 'disarm'})
        assert disarmed['hardware_state'] == 'disarmed'
        assert disarmed['hold_submitted'] is True
    finally:
        env.cleanup()


def test_lagged_xy_motion_does_not_alternate_between_clipping_and_path_stops(monkeypatch):
    import numpy as np

    env = _make_hw_env(monkeypatch, dict(hardware_rate_hz=20, max_hardware_step_deg=.6,
                                        linear_speed_m_s=.05))
    try:
        start = env.sdk.raw = (18000, 16500, -45800, -52200, 26100, 47700)
        targets = [start]

        def tick(_):
            env.sdk.raw = tuple(round(a + .25 * (b - a)) for a, b in zip(env.sdk.raw, targets[-1]))
            if len(ticks) == 40:
                env.card._hw_cancel.set()
                return
            if not ticks:
                env.feed(True, {'lx': -1})
            else:
                ticks.append(targets[-1])
                env.feed(True, {'lx': -1})
                return
            ticks.append(targets[-1])

        ticks = []
        monkeypatch.setattr(env.sdk, 'JointCtrl', lambda *target: targets.append(target))
        monkeypatch.setattr(env.card._hw_cancel, 'wait', tick)
        env.feed(False)
        env.card._hw_run()
        assert len(ticks) == 40
        tips = np.array([env.card._kin.fk_and_jacobian(np.radians(np.array(q) / 1000))[0] for q in ticks[1:]])
        assert np.all(np.diff(tips[:, 1]) > 0)
        assert np.max(np.linalg.norm((tips - tips[0])[:, [0, 2]], axis=1)) <= .0005
    finally:
        env.cleanup()


def test_feedback_lead_scales_all_joints_together():
    bounds = [(-90, 90)] * 6
    q, scale = pad._coordinated_target([1, -2, 0, 1, 0, 0], [0]*6, [-1.4, 0, 0, 0, 0, 0],
                                       bounds, .6, 1.5)
    assert scale == pytest.approx(.1)
    assert q == (.1, -.2, 0, .1, 0, 0)
    with pytest.raises(RuntimeError, match='lead'):
        pad._coordinated_target([1]*6, [0]*6, [2]*6, bounds, .6, 1.5)


def test_transient_lead_overshoot_pauses_instead_of_disarming(monkeypatch):
    env = _make_hw_env(monkeypatch, extra_teleop={
        'max_hardware_step_deg': 1.5, 'max_lead_deg': 1.5, 'max_tracking_error_deg': 4.5,
    })
    try:
        gate = _StepGate(monkeypatch, env.card)
        env.sdk.follow = False
        sent = []
        monkeypatch.setattr(env.sdk, 'JointCtrl', lambda *target: sent.append(target))

        env.feed(False)
        env.bundle.dispatch(pad.NAME, {'action': 'arm', 'workspace_clear': True, 'take_control': True})
        gate.wait_boundary()
        assert env.card.hardware_state() == 'armed'

        # First active frame enters streaming; second frame submits the first JointCtrl target.
        env.feed(True, {'ly': 1.0})
        gate.step(2)
        assert len(sent) >= 1
        # Simulate transient 2.2 deg overshoot (> max_lead_deg=1.5, < max_tracking_error_deg=4.5).
        target_snapshot = sent[-1]
        env.sdk.raw = (target_snapshot[0], target_snapshot[1] - 2200, *target_snapshot[2:])
        env.feed(True, {'ly': 1.0})
        gate.step()
        waited = env.card.snapshot_info()
        assert 'lead_wait' in waited['guards']
        assert waited['hardware_state'] == 'streaming' and waited['hardware_reason'] is None
        frames_during_wait = len(sent)

        # Once feedback catches up inside max_lead_deg, streaming resumes without disarming.
        env.sdk.raw = target_snapshot
        env.feed(True, {'ly': 1.0})
        gate.step()
        assert len(sent) > frames_during_wait
        resumed = env.card.snapshot_info()
        assert resumed['hardware_state'] == 'streaming' and resumed['hardware_reason'] is None
    finally:
        env.cleanup()


def test_dual_settle_waits_for_controller_idle_before_allowing_switch(monkeypatch):
    wall = [time.time()]
    monkeypatch.setattr(time, 'time', lambda: wall[0])
    env = _make_hw_env(monkeypatch, DUAL)
    try:
        left_gate = _StepGate(monkeypatch, env.card.left)
        right_gate = _StepGate(monkeypatch, env.card.right)
        env.feed(False)
        right = env.card.right.runtime.connected().arm
        right.raw = env.sdk.raw
        for side, gate in (('left', left_gate), ('right', right_gate)):
            env.bundle.dispatch(pad.NAME, dict(action='arm', side=side, workspace_clear=True, take_control=True))
            gate.wait_boundary()
            assert env.card.arms[side].hardware_state() == 'armed'

        for _ in range(3):
            wall[0] += 0.2
            left_gate.step()
            right_gate.step()
        assert env.bundle.dispatch(pad.NAME, {'action': 'info'})['ready_to_select'] is True

        # Move left briefly, then simulate controller taking >0.5s to flip reached=True after hold.
        env.feed(True, {'ly': .5})
        left_gate.step(2)
        assert env.card.left.snapshot_info()['applied_frames'] >= 2
        env.sdk.reached = False
        env.feed(False)
        for _ in range(4):
            wall[0] += 0.2
            left_gate.step()
            right_gate.step()
        still_waiting = env.bundle.dispatch(pad.NAME, {'action': 'info'})
        assert still_waiting['arms']['left']['hardware_state'] == 'armed', still_waiting['arms']['left']['hardware_reason']
        assert still_waiting['arms']['right']['hardware_state'] == 'armed', still_waiting['arms']['right']['hardware_reason']
        assert still_waiting['ready_to_select'] is False

        # Once firmware reports reached=True, ready_to_select opens cleanly without disarming.
        env.sdk.reached = True
        wall[0] += 0.2
        left_gate.step()
        right_gate.step()
        assert env.bundle.dispatch(pad.NAME, {'action': 'info'})['ready_to_select'] is True
    finally:
        env.cleanup()


def test_epoch_change_during_hardware_control_cannot_rebind(monkeypatch):
    env = _make_hw_env(monkeypatch)
    try:
        env.feed(False)
        env.bundle.dispatch(pad.NAME, dict(action='arm', workspace_clear=True, take_control=True))
        _wait_info(env, lambda s: s['hardware_state'] == 'armed')
        env.feed(True, {'ly': 1.0})
        _wait_info(env, lambda s: s['applied_frames'] >= 2)
        env.feed(False, connection_epoch=2)
        end = _wait_info(env, lambda s: s['hardware_state'] == 'disarmed')
        assert end['hardware_reason'] == 'source_changed' and end['hold_submitted']
        assert env.feed(True, connection_epoch=2)['input_state'] == 'source_changed'
    finally:
        env.cleanup()


def test_step_and_lead_must_both_hold_after_sdk_rounding():
    assert pad._bounded_target(10, 0, .0006, -20, 20, .8, .5) == .5
    assert pad._bounded_target(-10, 0, -.0006, -20, 20, .8, .5) == -.5
    with pytest.raises(ValueError, match='step and feedback lead'):
        pad._bounded_target(10, 0, 2.5, -20, 20, .8, 1.5)
    with pytest.raises(ValueError, match='Non-finite'):
        pad._bounded_target(float('nan'), 0, 0, -20, 20, .8, 1.5)


def test_release_during_gripper_feedback_prevents_submission(monkeypatch):
    env = _make_hw_env(monkeypatch, {'hardware_gripper_enabled': True})
    try:
        env.sdk.gripper_enabled = True
        env.feed(False)
        env.bundle.dispatch(pad.NAME, {'action': 'arm', 'workspace_clear': True, 'take_control': True})
        _wait_info(env, lambda s: s['hardware_state'] == 'armed')
        read = env.driver.get_gripper

        def release():
            feedback = read()
            env.feed(False)
            return feedback

        monkeypatch.setattr(env.driver, 'get_gripper', release)
        env.feed(True, buttons_override={'circle': True})
        result = _wait_info(env, lambda s: s['hardware_state'] == 'disarmed')
        assert result['hardware_reason'] == 'deadman_released_during_submission'
        assert not any(c[0] == 'gripper' for c in env.sdk.calls)
    finally:
        env.cleanup()


def test_stall_requires_sustained_error_and_directional_progress():
    watches = [None] * 6
    def check(goal, actual, now):
        return pad._stalled_joint(watches, [goal] * 6, [actual] * 6, now, .5)

    assert check(0, 0, 0) is None
    assert check(1, 0, 5) is None  # idle time does not count
    assert check(1, .2, 5.4) is None  # progress
    assert check(1, .2, 5.6) is None
    assert check(-1, .2, 5.7) is None  # reversal
    assert check(-1, .4, 6.0) is None
    assert check(-1, .4, 6.2) == 0  # movement away is not progress
    assert check(.4, .4, 6.3) is None
    assert check(-1, .4, 8) is None


def test_single_axis_stall_while_other_joints_follow(monkeypatch):
    env = _make_hw_env(monkeypatch, {'hardware_rate_hz': 20})
    try:
        initial = env.sdk.raw
        def frozen_j1(*target):
            env.sdk.raw = (initial[0], *target[1:])

        monkeypatch.setattr(env.sdk, 'JointCtrl', frozen_j1)
        env.feed(False)
        env.bundle.dispatch(pad.NAME, {'action': 'arm', 'workspace_clear': True, 'take_control': True})
        _wait_info(env, lambda s: s['hardware_state'] == 'armed')
        env.feed(True, {'lx': .9, 'ly': .45})
        info = _wait_info(env, lambda s: s['hardware_state'] == 'disarmed' and s['hardware_reason'])
        assert 'stalled J1' in info['hardware_reason']
        assert info['hold_submitted'] and env.sdk.raw[1:] != initial[1:]
        limits = info['limits']
        assert limits['source'] == 'last_feedback' and len(limits['soft_margin_deg']) == 6
        trace = env.bundle.dispatch(pad.NAME, {'action': 'trace'})
        assert trace['hardware_reason'] == info['hardware_reason']
        samples = trace['samples']
        assert 2 <= len(samples) <= 40
        assert samples[-1]['measured_deg'][0] == 0
        assert abs(samples[-1]['previous_target_deg'][0]) >= .5
    finally:
        env.cleanup()


def test_hardware_stall_watchdog_aborts_frozen_arm_under_bounded_lead(monkeypatch):
    env = _make_hw_env(monkeypatch, extra_teleop={'max_lead_deg': 1.5, 'max_tracking_error_deg': 3.5})
    try:
        env.feed(False)
        env.bundle.dispatch(pad.NAME, {'action': 'arm', 'workspace_clear': True, 'take_control': True})
        _wait_info(env, lambda s: s['hardware_state'] == 'armed')

        env.sdk.follow = False
        env.feed(True, {'ly': 1.0})
        aborted = _wait_info(env, lambda s: s['hardware_state'] == 'disarmed' and s['hardware_reason'], timeout=3.0)
        assert 'stalled' in aborted['hardware_reason'].lower()
        assert 'diverged' in aborted['hardware_reason'].lower()
        assert aborted['hold_submitted'] is True
        assert any(e['event'] == 'diverged' for e in aborted['recent_events'])
    finally:
        env.cleanup()


def test_card_toggles_enable_gripper_and_invert_axes_without_yaml(monkeypatch):
    # Card-level toggles allow enabling gripper and inverting viewpoint without editing YAML.
    env = _make_hw_env(monkeypatch)
    try:
        gate = _StepGate(monkeypatch, env.card)
        env.sdk.gripper_enabled = True
        env.sdk.width = 0.0

        # Non-bool values are rejected strictly.
        with pytest.raises(ValueError, match='invert_y'):
            env.bundle.dispatch(pad.NAME, {'action': 'start', 'input_topic': '/teleop/gamepad', 'invert_y': 'yes'})
        started = env.bundle.dispatch(pad.NAME, {'action': 'start', 'input_topic': '/teleop/gamepad', 'invert_y': True})
        assert started['invert_y'] is True and started['invert_x'] is False
        assert started['hardware_gripper_enabled'] is False

        # Dry-run preview honors invert_y=True immediately (+lx -> +Y instead of -Y).
        env.feed(False)
        env.feed(True, {'lx': 1.0})
        out = env.feed(True, {'lx': 1.0})
        assert out['twist'][1] > 0.0
        env.feed(False)

        with pytest.raises(ValueError, match='enable_gripper'):
            env.bundle.dispatch(pad.NAME, {'action': 'arm', 'workspace_clear': True,
                                           'take_control': True, 'enable_gripper': 1})
        env.bundle.dispatch(pad.NAME, {'action': 'arm', 'workspace_clear': True,
                                       'take_control': True, 'enable_gripper': True})
        gate.wait_boundary()
        armed = env.card.snapshot_info()
        assert armed['hardware_state'] == 'armed'
        assert armed['hardware_gripper_enabled'] is True
        assert armed['invert_y'] is True

        # Cannot flip viewpoint via start while armed.
        with pytest.raises(RuntimeError, match='Disarm'):
            env.bundle.dispatch(pad.NAME, {'action': 'start', 'input_topic': '/teleop/gamepad', 'invert_y': False})

        # Circle opens the real gripper because enable_gripper=True was set on arm.
        env.feed(True, buttons_override={'circle': True})
        gate.step()
        grip_calls = [c for c in env.sdk.calls if c[0] == 'gripper']
        assert len(grip_calls) == 1 and grip_calls[0][1] == 70000

        # Disarm restores per-session gripper override to YAML default (False) while keeping start's invert_y;
        # stop resets viewpoint back to YAML defaults.
        disarmed = env.bundle.dispatch(pad.NAME, {'action': 'disarm'})
        assert disarmed['hardware_gripper_enabled'] is False
        assert disarmed['invert_y'] is True
        env.bundle.dispatch(pad.NAME, {'action': 'stop'})
        assert env.bundle.dispatch(pad.NAME, {'action': 'info'})['invert_y'] is False
    finally:
        env.cleanup()


def test_all_actions_return_plain_dicts_and_opt_out_and_public_contract_only(monkeypatch):
    # Verify every teleop_control action returns a plain dict (no {"content": ...} double-encoding).
    env = _make_hw_env(monkeypatch)
    try:
        gate = _StepGate(monkeypatch, env.card)
        env.feed(False)
        env.sdk.mode, env.sdk.teach = 'TEACHING_MODE(0x2)', 'STOP_RECORDING(0x2)'
        exited = env.bundle.dispatch(pad.NAME, {'action': 'exit_teaching_and_hold',
                                                'workspace_clear': True, 'take_control': True})
        assert type(exited) is dict and 'content' not in exited
        env.feed(False)

        env.bundle.dispatch(pad.NAME, {'action': 'arm', 'workspace_clear': True, 'take_control': True})
        gate.wait_boundary()
        for act in ('info', 'trace', 'disarm', 'stop'):
            res = env.bundle.dispatch(pad.NAME, {'action': act})
            assert type(res) is dict and 'content' not in res

        # Explicit enabled=False omits teleop_control; non-bool enabled raises ValueError.
        tmp = tempfile.TemporaryDirectory()
        try:
            disabled = build_plugins({'data_dir': tmp.name, 'teleop_control': {'enabled': False}}, 'agilex', None)
            try:
                names = {t['name'] for p in disabled for t in (p.get_tools() if hasattr(p, 'get_tools') else [p.get_tool()])}
                assert pad.NAME not in names
            finally:
                for p in disabled:
                    p.stop()
            with pytest.raises(ValueError, match='enabled'):
                build_plugins({'data_dir': tmp.name, 'teleop_control': {'enabled': 'true'}}, 'agilex', None)
        finally:
            tmp.cleanup()

        # Fallback validator uses only public common.teleop_contract APIs (no contract._* calls).
        stub = SimpleNamespace(
            COMMAND_SCHEMA=pad.contract.COMMAND_SCHEMA,
            MAX_WIRE_BYTES=pad.contract.MAX_WIRE_BYTES,
            validate_controls=pad.contract.validate_controls,
            host_clock_id=pad.contract.host_clock_id,
        )
        monkeypatch.setattr(pad, 'contract', stub)
        now = 1_000_000_000
        frame = {
            'schema': stub.COMMAND_SCHEMA, 'kind': 'gamepad', 'instance_id': 'dev', 'device_id': 'ds',
            'clock_id': 'clk', 'sequence': 1, 'connection_epoch': 1, 'space_epoch': 1,
            'received_monotonic_ns': now, 'last_event_monotonic_ns': now,
            'active': False, 'connected': True, 'deadman_left': False, 'deadman_right': False, 'boost': False,
            'controls': {
                'axes': {k: {'available': True, 'value': [0.0]} for k in (*pad.AXES, 'l2', 'r2')},
                'buttons': {k: {'available': True, 'pressed': False} for k in pad.BUTTONS},
            },
        }
        assert pad._validate(frame, 'clk', now) is frame
    finally:
        env.cleanup()


def test_step_gate_holds_even_when_tick_overruns_period(monkeypatch):
    env = _make_hw_env(monkeypatch, {'hardware_rate_hz': 40})
    try:
        gate = _StepGate(monkeypatch, env.card)
        env.feed(False)
        env.bundle.dispatch(pad.NAME, {'action': 'arm', 'workspace_clear': True, 'take_control': True})
        gate.wait_boundary()
        orig_raw = env.driver._raw_state

        def slow_raw():
            time.sleep(0.035)  # exceeds 25 ms period at 40 Hz
            return orig_raw()

        monkeypatch.setattr(env.driver, '_raw_state', slow_raw)
        env.feed(True, {'ly': 1.0})
        gate.step(2)
        assert env.card.snapshot_info()['hardware_state'] == 'streaming'
        assert env.card.snapshot_info()['applied_frames'] >= 1
    finally:
        env.cleanup()


def test_dual_stop_during_active_motion_preserves_fresh_stop_unconfirmed(monkeypatch):
    wall = [time.time()]
    monkeypatch.setattr(time, 'time', lambda: wall[0])
    env = _make_hw_env(monkeypatch, DUAL)
    try:
        left_gate = _StepGate(monkeypatch, env.card.left)
        right_gate = _StepGate(monkeypatch, env.card.right)
        env.feed(False)
        right = env.card.right.runtime.connected().arm
        right.raw = env.sdk.raw
        for side, gate in (('left', left_gate), ('right', right_gate)):
            env.bundle.dispatch(pad.NAME, dict(action='arm', side=side, workspace_clear=True, take_control=True))
            gate.wait_boundary()
        for _ in range(3):
            wall[0] += 0.2
            left_gate.step()
            right_gate.step()
        assert env.bundle.dispatch(pad.NAME, {'action': 'info'})['ready_to_select'] is True

        env.feed(True, {'ly': 0.5})
        left_gate.step(2)
        assert env.card.left.snapshot_info()['applied_frames'] >= 2

        def fail_joint_ctrl(*target):
            raise RuntimeError('CAN bus lost on left during dual stop')

        monkeypatch.setattr(env.sdk, 'JointCtrl', fail_joint_ctrl)
        stopped = env.bundle.dispatch(pad.NAME, {'action': 'stop'})
        assert stopped['arms']['left']['hardware_state'] == 'stop_unconfirmed'
        assert 'CAN bus lost on left' in stopped['arms']['left']['hold_error']
        assert stopped['arms']['right']['hardware_state'] == 'disarmed'

        cleared = env.bundle.dispatch(pad.NAME, {'action': 'stop'})
        assert cleared['arms']['left']['hardware_state'] == 'disarmed'
        assert cleared['arms']['left']['hold_error'] is None
    finally:
        env.cleanup()


def test_disarm_raises_when_worker_fails_to_exit_within_timeout(monkeypatch):
    env = _make_hw_env(monkeypatch)
    try:
        monkeypatch.setattr(env.card, '_request_disarm_and_join', lambda timeout=2.0: True)
        with pytest.raises(RuntimeError, match='disarm not confirmed'):
            env.bundle.dispatch(pad.NAME, {'action': 'disarm'})
    finally:
        monkeypatch.undo()
        env.cleanup()


def test_diagnose_accepts_both_enabled_and_disabled_teleop_rollback(monkeypatch):
    from unittest.mock import patch
    from agilex.piper.deploy import diagnose

    for enabled in (True, False):
        tmp = tempfile.TemporaryDirectory()
        try:
            with patch.dict('os.environ', {'PIPER_MOTION_ENABLED': '0'}):
                plugins = build_plugins(
                    {'data_dir': tmp.name, 'async_actions': False, 'teleop_control': {'enabled': enabled}},
                    'agilex', None,
                )
                runtime, background = plugins[:2]
                background.auto_connect = False
                runtime.factory = IntentDriver
                runtime.connected()
                bundle = DriverBundle(plugins)
                try:
                    def transport(endpoint, method, params=None):
                        if method == 'initialize':
                            return {'serverInfo': {'name': 'PiPER'}}
                        if method == 'tools/list':
                            return {'tools': bundle.get_all_tools()}
                        val = bundle.dispatch(params['name'], params['arguments'])
                        return {'content': [{'type': 'text', 'text': json.dumps(val)}]}

                    with patch.object(diagnose, 'rpc', side_effect=transport), \
                         patch.object(diagnose, 'host_check', return_value={'returncode': 0, 'output': ''}):
                        report = diagnose.diagnose('http://fake/mcp')
                    assert report['passed'], report['errors']
                    assert ('teleop_control' in report['cards']) is enabled
                finally:
                    for plugin in plugins:
                        plugin.stop()
        finally:
            tmp.cleanup()

    def unexpected_tool_transport(endpoint, method, params=None):
        if method == 'initialize':
            return {'serverInfo': {'name': 'PiPER'}}
        if method == 'tools/list':
            names = ['arm_control', 'joints', 'model', 'piper_photo',
                     'piper_camera_live', 'piper_camera_depth', 'ext_camera', 'piper_three_view']
            return {'tools': [{'name': n} for n in names]}
        raise AssertionError('unexpected tool call')

    with patch.object(diagnose, 'rpc', side_effect=unexpected_tool_transport), \
         patch.object(diagnose, 'host_check', return_value={'returncode': 0, 'output': ''}):
        bad_report = diagnose.diagnose('http://fake/mcp')
    assert not bad_report['passed']
    assert 'Production tools mismatch' in bad_report['errors']['cards']


def test_dds_callback_never_runs_kinematics_on_executor_thread(monkeypatch):
    bundle, feed, _, _, _ = _make_preview(monkeypatch)
    try:
        card = bundle.plugins[0]
        in_cb = [False]
        orig_step = card._kin.step

        def guarded_step(*args, **kwargs):
            assert not in_cb[0], 'IK/SVD must not run inside the DDS callback'
            return orig_step(*args, **kwargs)

        monkeypatch.setattr(card._kin, 'step', guarded_step)
        orig_receive = card._receive

        def wrapped_receive(node, raw):
            in_cb[0] = True
            try:
                return orig_receive(node, raw)
            finally:
                in_cb[0] = False

        monkeypatch.setattr(card, '_receive', wrapped_receive)
        feed(False)
        pose0 = bundle.dispatch(pad.NAME, {'action': 'info'})['simulated_pose_mm_deg']
        for _ in range(10):
            feed(True, {'ly': 1.0})
        orig_node_cb = card.ros.executor_core.add_node.call_args
        assert orig_node_cb is not None
        out = bundle.dispatch(pad.NAME, {'action': 'info'})
        assert out['simulated_pose_mm_deg'][0] > pose0[0] + 1.0
    finally:
        bundle.stop_all()
