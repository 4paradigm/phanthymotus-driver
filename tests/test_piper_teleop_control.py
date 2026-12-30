"""Input monitoring and guarded-CAN Cartesian gamepad contract, guards, and lifecycle tests (no real ROS/CAN)."""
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


def _mock_input_ros(monkeypatch):
    node = Mock()
    for name in ('rclpy', 'rclpy.node', 'rclpy.qos', 'std_msgs', 'std_msgs.msg'):
        monkeypatch.setitem(sys.modules, name, Mock(Node=Mock(return_value=node)))
    ros = SimpleNamespace(ctx_core=object(), executor_core=Mock(), publisher=Mock())
    ros.status = Mock(input_error=None)
    monkeypatch.setattr(pad, 'RosPublisher', Mock(return_value=ros.status))
    ros.input_executor = Mock()
    ros.input_executor.spin_once.side_effect = lambda timeout_sec: time.sleep(.001)
    monkeypatch.setitem(sys.modules, 'rclpy.executors',
                        SimpleNamespace(SingleThreadedExecutor=lambda context: ros.input_executor))
    return node, ros


def _make_input_env(monkeypatch, extra_teleop=None):
    config = yaml.safe_load((Path(pad.__file__).parent / 'config.yaml').read_text())
    config['teleop_control'].update(enabled=True)
    config['teleop_control'].update(extra_teleop or {})
    node, ros = _mock_input_ros(monkeypatch)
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
    feed, clock = _gamepad_feed(monkeypatch, bundle, node, card.clock)
    return bundle, feed, clock, node, ros


def _gamepad_feed(monkeypatch, bundle, node, clock_id):
    node.create_subscription.assert_called_once()
    callback = node.create_subscription.call_args.args[2]
    clock = Mock(return_value=1_000_000_000)
    monkeypatch.setattr(pad, 'monotonic_ns', clock)

    def feed(active=True, axes_override=None, buttons_override=None, **changes):
        clock.return_value += 20_000_000
        t = clock.return_value
        axes = dict.fromkeys(pad.contract.GAMEPAD_AXES, 0.0)
        if axes_override:
            axes.update(axes_override)
        buttons = dict.fromkeys(pad.contract.GAMEPAD_BUTTONS, False)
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
                'buttons': {k: {'available': True, 'pressed': v} for k, v in buttons.items()},
            },
        )
        data.update(changes)
        callback(SimpleNamespace(data=json.dumps(data)))
        return bundle.dispatch(pad.NAME, {'action': 'info'})

    return feed, clock


@pytest.fixture
def input_env(monkeypatch):
    bundle, feed, clock, node, ros = _make_input_env(monkeypatch)
    yield bundle, feed, clock
    bundle.stop_all()
    node.create_publisher.assert_not_called()
    node.destroy_node.assert_called_once()
    ros.executor_core.add_node.assert_not_called()
    ros.input_executor.remove_node.assert_called_once_with(node)


def test_workspace_base_top_m_configuration_and_validation():
    cfg = yaml.safe_load((Path(pad.__file__).parent / 'config.yaml').read_text())
    original = pad.TeleopControl(None, cfg).dispatch('info', {})
    assert 'settled_for_selection' not in original
    assert original['workspace']['r_max_mm'] == 540
    assert original['workspace']['base_top_mm'] is None
    assert original['limits'] is None
    assert original['joints_deg'] is None
    assert original['pose_mm_deg'] is None
    assert original['gripper_mm'] is None
    assert original['manipulability'] is None
    capped = pad.TeleopControl(
        None,
        {**cfg, 'teleop_control': {'workspace': {'z_min_m': .02, 'base_top_m': .22}}},
    ).dispatch('info', {})
    assert capped['workspace']['z_min_mm'] == 20
    assert capped['workspace']['base_top_mm'] == 220
    assert capped['workspace']['r_max_mm'] == 540
    with pytest.raises(ValueError, match='base_top_m'):
        pad.TeleopControl(
            None,
            {**cfg, 'teleop_control': {'workspace': {'z_min_m': .10, 'base_top_m': .05}}},
        )


def test_operator_axis_inversion_applies_to_single_and_dual_teleop(monkeypatch):
    cfg = yaml.safe_load((Path(pad.__file__).parent / 'config.yaml').read_text())
    with pytest.raises(ValueError, match='invert_y'):
        pad.TeleopControl(None, {**cfg, 'teleop_control': {'invert_y': 'yes'}})
    with pytest.raises(ValueError, match='invert_x'):
        pad.TeleopControl(None, {**cfg, 'teleop_control': {'invert_x': 1}})

    bundle, feed, _, node, ros = _make_input_env(monkeypatch, extra_teleop={'invert_y': True})
    try:
        feed(False)
        out = feed(True, {'lx': 1.0})
        assert out['input_state'] == 'active'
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


def test_limit_info_reports_soft_and_workspace_margins_and_none_when_disarmed(input_env):
    import numpy as np
    from agilex.piper.teleop_kinematics import _soft_bounds_rad

    bundle, _, _ = input_env
    card = bundle.plugins[0]
    assert bundle.dispatch(pad.NAME, {'action': 'info'})['limits'] is None
    lo_rad, hi_rad = _soft_bounds_rad(card.bounds, card.joint_margin_deg)
    lo_deg, hi_deg = np.degrees(lo_rad), np.degrees(hi_rad)
    *_, limits = card._feedback_geometry((7.65, 34.48, -55.95, 5.43, 64.4, 8.52), lo_deg, hi_deg)
    assert limits['source'] == 'last_feedback'
    assert limits['nearest_joint'] == 'J5'
    assert limits['soft_margin_deg'][4] == pytest.approx(3.6)
    assert limits['base_margin_mm'] > 0
    *_, limits = card._feedback_geometry((-9.39, 11.92, -42.29, .97, 41.9, -3.23), lo_deg, hi_deg)
    assert limits['base_margin_mm'] == pytest.approx(-1.3, abs=.1)
    assert limits['sigma_min'] < SINGULARITY_SIGMA_MIN


def test_input_monitoring_twist_boost_and_no_fake_motion(input_env):
    bundle, feed, _ = input_env
    first_active = feed()
    assert first_active['state'] == 'ready' and first_active['input_state'] == 'release_required'
    ready = feed(False)
    assert ready['state'] == 'ready' and ready['input_state'] == 'ready' and ready['mode'] == 'cartesian'
    assert ready['joints_deg'] is None and ready['pose_mm_deg'] is None and ready['gripper_mm'] is None
    assert ready['constraint_state'] == 'inactive'

    # Input-only mode exposes live requested twist immediately without simulating pose or gripper state.
    active = feed(True, {'ly': 1.0, 'r2': 1.0})
    assert active['input_state'] == 'active'
    assert active['twist'][0] == pytest.approx(pad.DEFAULT_LIN_SPEED)
    assert active['twist'][2] == pytest.approx(pad.DEFAULT_LIN_SPEED)
    assert abs(active['twist'][1]) == 0.0
    assert active['joints_deg'] is None and active['pose_mm_deg'] is None
    assert active['gripper_mm'] is None and active['constraint_state'] == 'inactive'

    # Triangle toggles boost speed; Circle/Square/Cross do not fabricate gripper state while disarmed.
    boosted = feed(True, {'lx': 1.0}, {'triangle': True})
    assert boosted['boost_active'] is True
    assert boosted['twist'][1] == pytest.approx(-pad.DEFAULT_BOOST_LIN)
    for btn in ('circle', 'square', 'cross'):
        out = feed(True, buttons_override={btn: True})
        assert out['gripper_mm'] is None

    # Releasing deadman zeroes twist; stop unbinds the topic.
    released = feed(False)
    assert released['input_state'] == 'ready' and released['twist'] == [0.0] * 6
    stopped = bundle.dispatch(pad.NAME, {'action': 'stop'})
    assert stopped['state'] == 'idle' and stopped['input_state'] == 'idle'
    after_stop = feed()
    assert after_stop['state'] == 'idle' and after_stop['input_state'] == 'idle'


def test_disconnected_start_does_not_pin_placeholder_epoch(input_env):
    bundle, feed, _ = input_env
    for _ in range(3):
        assert feed(False, connected=False, connection_epoch=22)['input_state'] == 'disconnected'
    assert feed(False, connection_epoch=23)['input_state'] == 'ready'
    assert feed(True, connection_epoch=23)['input_state'] == 'active'
    assert feed(False, connected=False, connection_epoch=23)['input_state'] == 'disconnected'
    assert feed(True, connection_epoch=24)['input_state'] != 'active'
    result = feed(False, connection_epoch=24, sequence=0)
    assert result['input_state'] == 'ready'
    assert feed(True, connection_epoch=24)['input_state'] == 'active'
    assert feed(False, connection_epoch=23)['input_state'] == 'source_changed'


def test_teleop_is_opt_in():
    config = yaml.safe_load((Path(pad.__file__).parent / 'config.yaml').read_text())
    assert config['teleop_control']['enabled'] is False
    for settings in ({}, {'teleop_control': {}}):
        with tempfile.TemporaryDirectory() as tmp:
            bundle = DriverBundle(build_plugins({**settings, 'data_dir': tmp}, 'agilex', None))
            try:
                assert pad.NAME not in {tool['name'] for tool in bundle.get_all_tools()}
            finally:
                bundle.stop_all()


def test_legacy_side_cannot_silently_enable_both_buttons(monkeypatch, capsys):
    with pytest.raises(ValueError, match='deadman_side'):
        pad.TeleopControl(None, {'teleop_control': {'deadman_side': 'left'}})
    monkeypatch.setenv('PIPER_TELEOP_SIDE', 'right')
    with tempfile.TemporaryDirectory() as tmp:
        bundle = DriverBundle(build_plugins({'data_dir': tmp, 'teleop_control': {'enabled': True}}, 'agilex', None))
        try:
            names = {tool['name'] for tool in bundle.get_all_tools()}
            assert pad.NAME not in names
            assert {'arm_control', 'joints', 'model'} <= names
            assert 'PIPER_TELEOP_SIDE' in capsys.readouterr().out
        finally:
            bundle.stop_all()


def test_single_arm_accepts_either_deadman(input_env):
    _, feed, _ = input_env
    assert feed(False)['input_state'] == 'ready'
    assert feed(True, {'ly': 1}, {'l1': False, 'r1': True})['input_state'] == 'active'
    assert feed(False)['input_state'] == 'ready'
    assert feed(True, {'ly': 1})['input_state'] == 'active'


def test_guards_throttled_without_losing_events(monkeypatch, capsys):
    card = pad.TeleopControl(None, {})
    monkeypatch.setattr(pad.time, 'monotonic', lambda: 10.0)
    for i in range(10):
        card.record_event('guards', str(i))
    assert capsys.readouterr().out.count('[teleop_control] guards') == 1
    assert card.snapshot_info()['recent_events'][-1]['detail'] == '9'
    monkeypatch.setattr(pad.time, 'monotonic', lambda: 11.0)
    card.record_event('guards', 'next')
    assert 'guards next' in capsys.readouterr().out


def test_piper_gamepad_validator_is_authoritative(input_env, monkeypatch):
    _, feed, clock = input_env
    calls = []

    def validate(value, *, clock_id, now_ns, max_age_ns):
        calls.append((clock_id, now_ns, max_age_ns))
        if value['active']:
            raise ValueError('rejected_by_public_validator')
        return value

    monkeypatch.setattr(pad.contract, 'validate_gamepad_input', validate, raising=False)
    assert feed(False)['input_state'] == 'ready'
    assert calls == [(pad.contract.host_clock_id(), clock.return_value, pad.MAX_AGE)]
    assert feed(True)['input_state'] == 'invalid_input'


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
def test_invalid_input_blocks_active_input(input_env, change, buttons_override, reason):
    _, feed, _ = input_env
    feed(False)
    feed(True, {'ly': 1.0})
    bad = feed(True, buttons_override=buttons_override, **change)
    assert bad['input_state'] == reason
    assert bad['twist'] == [0.0] * 6
    if reason == 'invalid_input':
        assert bad['input_error']
    assert feed()['input_state'] == 'release_required'
    recovered = feed(False)
    assert recovered['input_state'] == 'ready'
    assert recovered['input_error'] is None


def test_invalid_active_without_deadman_is_not_a_release(input_env):
    _, feed, _ = input_env
    feed(False)
    feed(True, {'ly': 1})
    assert feed(True, buttons_override={'l1': False})['input_state'] == 'invalid_input'
    assert feed(True)['input_state'] == 'release_required'


def test_timeout_without_polling_and_with_info(input_env):
    bundle, feed, clock = input_env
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
    assert card.input_state == 'active'
    assert feed()['input_state'] == 'release_required'
    assert card.snapshot_info()['gripper_mm'] is None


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


def _make_hw_env(monkeypatch, extra_teleop=None, motion_enabled=True, *, async_actions=False):
    tmp = tempfile.TemporaryDirectory()
    config = yaml.safe_load((Path(pad.__file__).parent / 'config.yaml').read_text())
    teleop_cfg = {**config['teleop_control'], 'enabled': True, 'hardware_rate_hz': 40}
    if extra_teleop:
        teleop_cfg.update(extra_teleop)
    config = {**config, 'data_dir': tmp.name, 'async_actions': async_actions, 'teleop_control': teleop_cfg}
    node, ros = _mock_input_ros(monkeypatch)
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
    feed, clock = _gamepad_feed(monkeypatch, bundle, node, clock_id)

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


def test_single_card_routes_only_after_full_release(monkeypatch):
    env = _make_hw_env(monkeypatch, DUAL)
    try:
        def press(left, right):
            arms = env.feed(left or right, {'ly': 1.0}, {'l1': left, 'r1': right})['arms']
            return [arms[side]['input_state'] for side in ('left', 'right')]

        assert press(False, False) == ['ready', 'ready']
        assert press(True, False) == ['active', 'release_required']
        assert press(True, True) == ['release_required'] * 2
        assert press(False, True) == ['release_required'] * 2
        assert press(False, False) == ['ready', 'ready']
        assert press(False, True) == ['release_required', 'active']
        assert press(True, False) == ['release_required'] * 2
        assert not env.sdk.calls
    finally:
        env.cleanup()


@pytest.mark.parametrize('shutdown', [None, 'disarm', 'stop'])
def test_async_dual_exit_and_priority_shutdown(monkeypatch, shutdown):
    from agilex.piper import intent_teaching

    env = _make_hw_env(monkeypatch, DUAL, async_actions=True)
    entered, resume = threading.Event(), threading.Event()
    env.runtime.acp_complete = Mock(return_value={'state': 'received'})

    def delayed_exit(driver, *, on_switch, require_permission):
        entered.set()
        assert resume.wait(3)
        require_permission()
        return {'executed': True}

    monkeypatch.setattr(intent_teaching, 'exit_teaching_and_hold', delayed_exit)
    try:
        schema = env.card.get_tool()['inputSchema']
        assert set(schema['x-completion']['actions']) == {'exit_teaching_and_hold', 'disarm', 'stop'}
        env.feed(False)
        args = dict(action='exit_teaching_and_hold', side='right', workspace_clear=True, take_control=True)
        result = env.bundle.dispatch(pad.NAME, args)
        assert result['state'] == 'running' and entered.wait(1)
        assert env.card.right.hardware_state() == 'exiting_teaching'
        with pytest.raises(RuntimeError):
            env.bundle.dispatch(pad.NAME, dict(args, action='arm', side='left'))
        if shutdown:
            stopped = env.bundle.dispatch(pad.NAME, {'action': shutdown})
            assert stopped['state'] == 'running'
            assert env.card.right.is_cancel_requested()
        resume.set()
        env.runtime.completions.wait(3)
        calls = {c.args[0]: c.args[1:] for c in env.runtime.acp_complete.call_args_list}
        assert env.runtime.acp_complete.call_count == 1 + bool(shutdown)
        status, outcome, tool = calls[result['action_id']]
        assert tool == pad.NAME and env.card.right.hardware_state() == 'disarmed'
        if shutdown:
            assert status == 'cancelled'
            assert calls[stopped['action_id']][0] == 'completed'
            assert calls[stopped['action_id']][1]['arms']['right']['hardware_state'] == 'disarmed'
        else:
            assert status == 'completed' and outcome['side'] == 'right'
        assert not env.sdk.calls
    finally:
        resume.set()
        env.cleanup()


def test_async_reservation_failure_cannot_prevent_cancel(monkeypatch):
    env = _make_hw_env(monkeypatch, async_actions=True)
    try:
        env.feed(False)
        monkeypatch.setattr(env.runtime.completions, 'reserve', Mock(side_effect=RuntimeError('ACP full')))
        with pytest.raises(RuntimeError, match='ACP full'):
            env.bundle.dispatch(pad.NAME, dict(action='exit_teaching_and_hold',
                                               workspace_clear=True, take_control=True))
        assert env.card.hardware_state() == 'disarmed' and not env.sdk.calls
        env.bundle.dispatch(pad.NAME, dict(action='arm', workspace_clear=True, take_control=True))
        _wait_info(env, lambda s: s['hardware_state'] == 'armed')
        with pytest.raises(RuntimeError, match='ACP full'):
            env.bundle.dispatch(pad.NAME, {'action': 'disarm'})
        _wait_info(env, lambda s: s['hardware_state'] == 'disarmed')
        assert not env.card.shutdown_pending
    finally:
        env.cleanup()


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
        assert all(a['hardware_state'] == 'disarmed' for a in env.feed(False)['arms'].values())
    finally:
        env.cleanup()


def test_dual_disarm_is_idempotent_and_does_not_lock_out_next_session(monkeypatch):
    env = _make_hw_env(monkeypatch, DUAL)
    try:
        env.feed(False)
        for side in ('left', 'right'):
            for _ in range(2):
                env.bundle.dispatch(pad.NAME, {'action': 'disarm'})
            env.bundle.dispatch(pad.NAME, dict(action='arm', side=side, workspace_clear=True, take_control=True))
            _wait_info(env, lambda s: s['arms'][side]['hardware_state'] == 'armed')
    finally:
        env.cleanup()


def test_stop_timeout_preserves_right_runtime_for_pending_hold(monkeypatch):
    env = _make_hw_env(monkeypatch, DUAL)
    try:
        right = env.card.right
        driver = right.runtime.connected()
        with monkeypatch.context() as patch:
            patch.setattr(right, '_request_disarm_and_join', lambda: True)
            with pytest.raises(RuntimeError, match='still stopping'):
                env.bundle.dispatch(pad.NAME, {'action': 'stop'})
            assert right.runtime.driver is driver
            assert env.card.dispatch('info', {})['state'] == 'stopping'
            with pytest.raises(RuntimeError, match='stop'):
                env.card.dispatch('start', {'input_topic': '/teleop/gamepad'})
        env.bundle.dispatch(pad.NAME, {'action': 'stop'})
        assert right.runtime.driver is None
    finally:
        env.cleanup()


def test_dual_rebind_does_not_overwrite_right_session_viewpoint(monkeypatch):
    env = _make_hw_env(monkeypatch, DUAL)
    try:
        env.feed(False)
        env.bundle.dispatch(pad.NAME, dict(action='arm', side='right', workspace_clear=True,
                                           take_control=True, invert_x=True))
        _wait_info(env, lambda s: s['arms']['right']['hardware_state'] == 'armed')
        out = env.bundle.dispatch(pad.NAME, {'action': 'start', 'input_topic': '/teleop/gamepad',
                                             'invert_x': False, 'invert_y': False})
        assert out['arms']['right']['invert_x'] is True
        env.bundle.dispatch(pad.NAME, {'action': 'disarm'})
        assert env.feed(False)['arms']['right']['invert_x'] is False
    finally:
        env.cleanup()


def test_dual_revoked_peer_permission_blocks_inflight_target(monkeypatch):
    wall = [time.time()]
    monkeypatch.setattr(time, 'time', lambda: wall[0])
    env = _make_hw_env(monkeypatch, DUAL)
    try:
        left, _ = _arm_settled_pair(monkeypatch, env, wall)
        original = env.sdk.MotionCtrl_2

        def revoke_peer(*args):
            original(*args)
            env.card.right.runtime.motion_enabled = False

        monkeypatch.setattr(env.sdk, 'MotionCtrl_2', revoke_peer)
        env.feed(True, {'ly': 1})
        before = env.sdk.raw
        left.release()
        _wait_until(lambda: any(c[0] == 'joints' for c in env.sdk.calls))
        assert [c[1] for c in env.sdk.calls if c[0] == 'joints'] == [before]
        _wait_info(env, lambda s: all(a['hardware_state'] == 'disarmed' for a in s['arms'].values()))
        assert env.card.left.snapshot_info()['applied_frames'] == 0
    finally:
        env.cleanup()


def test_dual_rejects_stale_peer_even_if_its_worker_has_not_woken(monkeypatch):
    wall = [time.time()]
    monkeypatch.setattr(time, 'time', lambda: wall[0])
    env = _make_hw_env(monkeypatch, DUAL)
    try:
        left, _ = _arm_settled_pair(monkeypatch, env, wall)
        wall[0] += .51
        left.step()
        assert not env.feed(False)['ready_to_select']
        assert env.feed(True, {'ly': 1})['arms']['left']['input_state'] == 'release_required'
        left.step()
        assert not env.sdk.calls
    finally:
        env.cleanup()


def _arm_settled_pair(monkeypatch, env, wall):
    gates = [_StepGate(monkeypatch, arm) for arm in env.card.arms.values()]
    env.feed(False)
    env.card.right.runtime.connected().arm.raw = env.sdk.raw
    for side, gate in zip(env.card.arms, gates):
        env.bundle.dispatch(pad.NAME, dict(action='arm', side=side, workspace_clear=True, take_control=True))
        gate.wait_boundary()
    for _ in range(3):
        wall[0] += .2
        for gate in gates:
            gate.step()
    info = env.bundle.dispatch(pad.NAME, {'action': 'info'})
    assert info['ready_to_select']
    assert all(arm['settled_for_selection'] for arm in info['arms'].values())
    return gates


def test_dual_alternates_after_confirmed_rest_and_cancels_peer_on_fault(monkeypatch):
    wall = [time.time()]
    monkeypatch.setattr(time, 'time', lambda: wall[0])
    env = _make_hw_env(monkeypatch, DUAL)
    try:
        left_gate, right_gate = _arm_settled_pair(monkeypatch, env, wall)
        right = env.card.right.runtime.driver.arm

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

        # Keep the worker from clearing cancellation before dispatch checks it.
        with env.card.lock:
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
        with pytest.raises(RuntimeError, match='input is stale'):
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
        assert 'teaching_exit' in [e['event'] for e in env.card.snapshot_info()['recent_events']]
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
        with pytest.raises(RuntimeError, match='No connected gamepad frame'):
            env.bundle.dispatch(pad.NAME, {'action': 'arm', 'workspace_clear': True, 'take_control': True})

        env.feed(False)
        env.sdk.reached = False
        env.bundle.dispatch(pad.NAME, {'action': 'arm', 'workspace_clear': True, 'take_control': True})
        info = _wait_info(env, lambda s: s['hardware_state'] == 'disarmed' and s['hardware_reason'])
        assert 'still reports motion' in info['hardware_reason'].lower()
        assert [c for c in env.sdk.calls if c[0] == 'joints'] == []
    finally:
        env.cleanup()


def test_arm_worker_start_failure_does_not_leave_arming_or_break_stop(monkeypatch):
    env = _make_hw_env(monkeypatch)
    try:
        env.feed(False)
        with monkeypatch.context() as patch:
            patch.setattr(threading.Thread, 'start', Mock(side_effect=RuntimeError('thread creation failed')))
            with pytest.raises(RuntimeError, match='thread creation failed'):
                env.bundle.dispatch(pad.NAME, dict(action='arm', workspace_clear=True, take_control=True))
        assert env.card.hardware_state() == 'disarmed'
        assert env.bundle.dispatch(pad.NAME, {'action': 'stop'})['state'] == 'idle'
        assert not env.sdk.calls
    finally:
        env.cleanup()


def test_timeout_before_first_feedback_keeps_info_and_trace_readable(monkeypatch):
    env = _make_hw_env(monkeypatch)
    try:
        env.feed(False)
        read = env.driver.get_state

        def timeout_at_first_poll():
            state = read()
            if env.card.hardware_state() == 'armed':
                env.clock.return_value += pad.MAX_AGE + 1
            return state

        monkeypatch.setattr(env.driver, 'get_state', timeout_at_first_poll)
        env.bundle.dispatch(pad.NAME, dict(action='arm', workspace_clear=True, take_control=True))
        _wait_until(lambda: env.card.hardware_state() == 'disarmed')
        info = env.card.snapshot_info()
        assert info['hardware_reason'] == 'stale' and not env.sdk.calls
        assert info['limits']['sample_age_ms'] >= 0.0
        assert env.card.dispatch('trace', {})['samples'][-1]['input_state'] == 'stale'
    finally:
        env.cleanup()


def test_monitor_boost_does_not_transfer_to_hardware(monkeypatch):
    env = _make_hw_env(monkeypatch)
    try:
        gate = _StepGate(monkeypatch, env.card)
        env.feed(False)
        assert env.feed(True, buttons_override={'triangle': True})['boost_active']
        env.feed(False)
        env.bundle.dispatch(pad.NAME, dict(action='arm', workspace_clear=True, take_control=True))
        gate.wait_boundary()
        assert not env.feed(True, {'ly': 1})['boost_active']
        gate.step()
        env.clock.return_value += pad.MAX_AGE + 1
        assert not env.card.snapshot_info()['boost_active']
    finally:
        env.cleanup()


def test_delayed_deadman_from_during_arming_must_be_released(monkeypatch):
    env = _make_hw_env(monkeypatch)
    try:
        gate = _StepGate(monkeypatch, env.card)
        env.feed(False)
        queued = env.clock.return_value + 1
        env.clock.return_value += 10_000_000
        env.bundle.dispatch(pad.NAME, dict(action='arm', workspace_clear=True, take_control=True))
        gate.wait_boundary()
        frame = env.feed(True, {'ly': 1}, received_monotonic_ns=queued, last_event_monotonic_ns=queued)
        assert frame['input_state'] == 'release_required'
        env.feed(True, {'ly': 1})
        gate.step()
        assert not env.sdk.calls
        env.feed(False)
        env.feed(True, {'ly': 1})
        gate.step()
        assert env.card.snapshot_info()['applied_frames'] == 1
    finally:
        env.cleanup()


def test_target_is_not_reported_as_feedback_when_sdk_lags(monkeypatch):
    env = _make_hw_env(monkeypatch)
    try:
        env.sdk.follow = False
        gate = _StepGate(monkeypatch, env.card)
        env.feed(False)
        env.bundle.dispatch(pad.NAME, dict(action='arm', workspace_clear=True, take_control=True))
        gate.wait_boundary()
        initial = env.card.snapshot_info()
        env.feed(True, {'ly': 1})
        gate.step(2)
        info = env.card.snapshot_info()
        assert info['applied_frames'] > 0
        assert info['joints_deg'] == initial['joints_deg']
        assert info['pose_mm_deg'] == initial['pose_mm_deg']
        assert info['manipulability'] == initial['manipulability']
        assert info['joints_deg'] == list(env.card.dispatch('trace', {})['samples'][-1]['measured_deg'])
        env.card._trace.clear()
        assert env.card.snapshot_info()['limits']['sample_age_ms'] >= 0
        env.card.stop()
        assert env.card.snapshot_info()['limits'] is None
    finally:
        env.cleanup()


def test_gripper_goal_is_not_feedback(monkeypatch):
    env = _make_hw_env(monkeypatch, {'hardware_gripper_enabled': True})
    try:
        env.sdk.gripper_enabled = True
        env.sdk.follow = False
        gate = _StepGate(monkeypatch, env.card)
        env.feed(False)
        env.bundle.dispatch(pad.NAME, dict(action='arm', workspace_clear=True, take_control=True))
        gate.wait_boundary()
        env.feed(True, buttons_override={'circle': True})
        gate.step(2)
        assert any(c[0] == 'gripper' for c in env.sdk.calls)
        assert env.card.snapshot_info()['gripper_mm'] == env.sdk.width
        env.sdk.width = 55
        gate.step()
        assert env.card.snapshot_info()['gripper_mm'] == 55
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
        assert info['joints_deg'] is not None and info['pose_mm_deg'] is not None
        assert info['gripper_mm'] is None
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
    env = _make_hw_env(monkeypatch, extra_teleop={'max_lead_deg': 1.0, 'max_tracking_error_deg': 1.5})
    try:
        gate = _StepGate(monkeypatch, env.card)
        env.feed(False)
        env.bundle.dispatch(pad.NAME, {'action': 'arm', 'workspace_clear': True, 'take_control': True})
        gate.wait_boundary()
        env.feed(True, {'ly': 1.0})
        gate.step(2)
        assert env.card.snapshot_info()['applied_frames'] >= 1

        env.sdk.follow = False
        raw = env.sdk.raw
        env.sdk.raw = (raw[0], raw[1] - 2000, *raw[2:])
        gate.release()
        aborted = _wait_info(env, lambda s: s['hardware_state'] == 'disarmed' and s['hardware_reason'])
        assert 'diverged' in aborted['hardware_reason'].lower()
        assert 'stalled' not in aborted['hardware_reason'].lower()
        assert aborted['hold_submitted'] is True
    finally:
        env.cleanup()


@pytest.mark.parametrize('async_actions', [False, True])
def test_hardware_stop_unconfirmed_when_hold_fails(monkeypatch, async_actions):
    env = _make_hw_env(monkeypatch, async_actions=async_actions)
    env.runtime.acp_complete = Mock(return_value={'state': 'received'})
    try:
        gate = _StepGate(monkeypatch, env.card)
        env.feed(False)
        env.bundle.dispatch(pad.NAME, {'action': 'arm', 'workspace_clear': True, 'take_control': True})
        gate.wait_boundary()
        assert env.card.hardware_state() == 'armed'
        env.feed(True, {'ly': 1.0})
        gate.step(2)
        assert env.card.snapshot_info()['applied_frames'] >= 2

        resume = threading.Event()

        def fail_joint_ctrl(*target):
            if async_actions:
                assert resume.wait(3)
            raise RuntimeError('CAN bus disconnected during hold')

        monkeypatch.setattr(env.sdk, 'JointCtrl', fail_joint_ctrl)
        if async_actions:
            try:
                pending = env.bundle.dispatch(pad.NAME, {'action': 'disarm'})
                assert pending['state'] == 'running'
            finally:
                resume.set()
            env.runtime.completions.wait(3)
            env.runtime.acp_complete.assert_called_once()
            assert env.runtime.acp_complete.call_args.args[:2] == (pending['action_id'], 'error')
            assert env.runtime.completions.snapshot()[-1]['status'] == 'error'
            disarmed = env.card.snapshot_info()
        else:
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


def test_dual_stale_controller_during_settle_does_not_get_idle_grace(monkeypatch):
    wall = [time.time()]
    monkeypatch.setattr(time, 'time', lambda: wall[0])
    env = _make_hw_env(monkeypatch, DUAL)
    try:
        left, _ = _arm_settled_pair(monkeypatch, env, wall)
        env.sdk.status_frozen = True
        left.release()
        _wait_until(lambda: env.card.left.hardware_state() == 'disarmed', timeout=.5)
        assert 'stale' in env.card.left.snapshot_info()['hardware_reason']
        _wait_until(lambda: env.card.right.hardware_state() == 'disarmed')
        assert not env.sdk.calls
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
        assert armed['gripper_mm'] == pytest.approx(65.0)
        env_sync.feed(True, buttons_override={'cross': True})
        _wait_until(lambda: any(c[0] == 'gripper' for c in env_sync.sdk.calls))
        assert [c for c in env_sync.sdk.calls if c[0] == 'gripper'][0][1] == 0
        closed_info = _wait_info(env_sync, lambda s: s['gripper_closed'] is True)
        assert closed_info['gripper_mm'] == pytest.approx(0.0)
    finally:
        env_sync.cleanup()

    # Reject a disabled gripper before starting any arm motion.
    env3 = _make_hw_env(monkeypatch, extra_teleop={'hardware_gripper_enabled': True})
    try:
        env3.sdk.gripper_enabled = False
        env3.feed(False)
        env3.bundle.dispatch(pad.NAME, {'action': 'arm', 'workspace_clear': True, 'take_control': True})
        aborted = _wait_info(env3, lambda s: s['hardware_state'] == 'disarmed' and s['hardware_reason'])
        assert 'gripper' in aborted['hardware_reason'].lower()
        assert not aborted['hold_submitted'] and aborted['gripper_mm'] is None
        assert not env3.sdk.calls
    finally:
        env3.cleanup()


def test_tip_offset_zero_selects_joint6_flange(monkeypatch):
    import numpy as np

    kin_tip = pad._PiperKinematics(tip_offset_z_m=pad.TIP_OFFSET_Z_M)
    kin_flange = pad._PiperKinematics(tip_offset_z_m=0.0)
    q_home = np.radians((0.0, 80.0, -75.0, 0.0, 40.0, 0.0))
    p_tip, r_tip, _ = kin_tip.fk_and_jacobian(q_home)
    p_flange, r_flange, _ = kin_flange.fk_and_jacobian(q_home)
    assert np.allclose(r_tip, r_flange, atol=1e-9)
    delta = p_tip - p_flange
    assert abs(float(np.linalg.norm(delta)) - pad.TIP_OFFSET_Z_M) < 1e-6
    assert np.allclose(delta, r_flange[:, 2] * pad.TIP_OFFSET_Z_M, atol=1e-6)

    bundle, _, _, _, _ = _make_input_env(monkeypatch, {'tip_offset_z_m': 0.0})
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

        # Active input with deadman held must be rejected until released.
        env.feed(False)
        assert env.feed(True, {'ly': 1.0})['input_state'] == 'active'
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
    {'max_tracking_error_deg': 6.01},
    {'max_lead_deg': 4.0, 'max_tracking_error_deg': 2.0},
])
def test_invalid_teleop_config_rejected(bad_cfg):
    config = yaml.safe_load((Path(pad.__file__).parent / 'config.yaml').read_text())
    config = {**config, 'teleop_control': {**config['teleop_control'], **bad_cfg}}
    with pytest.raises(ValueError):
        pad.TeleopControl(SimpleNamespace(ctx_core=object(), executor_core=Mock()), config)


def test_high_base_speed_without_explicit_boost_uses_speed_as_boost_floor():
    base = yaml.safe_load((Path(pad.__file__).parent / 'config.yaml').read_text())
    teleop_cfg = {
        k: v for k, v in base['teleop_control'].items()
        if k not in ('boost_linear_m_s', 'boost_angular_rad_s')
    }
    teleop_cfg.update(linear_speed_m_s=0.20, angular_speed_rad_s=0.70)
    card = pad.TeleopControl(SimpleNamespace(ctx_core=object(), executor_core=Mock()),
                             {**base, 'teleop_control': teleop_cfg})
    assert card.boost_lin == 0.20
    assert card.boost_ang == 0.70
    with pytest.raises(ValueError, match='boost_linear_m_s'):
        pad.TeleopControl(SimpleNamespace(ctx_core=object(), executor_core=Mock()),
                          {**base, 'teleop_control': {**teleop_cfg, 'boost_linear_m_s': 0.16}})


@pytest.mark.parametrize('fault', ['stale', 'disabled', 'error'])
def test_hardware_gripper_fault_during_motion_stops_arm(monkeypatch, fault):
    env = _make_hw_env(monkeypatch, {'hardware_gripper_enabled': True})
    try:
        gate = _StepGate(monkeypatch, env.card)
        env.sdk.gripper_enabled = True
        env.feed(False)
        env.bundle.dispatch(pad.NAME, dict(action='arm', workspace_clear=True, take_control=True))
        gate.wait_boundary()
        env.feed(True, {'ly': 0.5})
        gate.step(2)
        assert env.card.snapshot_info()['applied_frames'] == 2
        if fault == 'stale':
            stale_msg = env.sdk.GetArmGripperMsgs()
            stale_msg.time_stamp = 0.0
            monkeypatch.setattr(env.sdk, 'GetArmGripperMsgs', lambda: stale_msg)
        elif fault == 'disabled':
            env.sdk.gripper_enabled = False
        else:
            env.sdk.gripper_error = 1
        env.feed(True, {'ly': 0.5}, buttons_override={'circle': True})
        gate.release()
        aborted = _wait_info(env, lambda s: s['hardware_state'] == 'disarmed')
        assert aborted['hardware_reason'] and aborted['hold_submitted']
        assert aborted['applied_frames'] == 2
        assert not any(c[0] == 'gripper' for c in env.sdk.calls)
    finally:
        env.cleanup()


def test_receive_ignores_input_while_disarming_and_dispatch_rejects_extra_args(monkeypatch):
    bundle, feed, _, node, ros = _make_input_env(monkeypatch)
    try:
        card = next(iter(bundle.plugins))
        with pytest.raises(ValueError, match='Unsupported parameter'):
            bundle.dispatch(pad.NAME, {'action': 'info', 'typo': 1})
        with pytest.raises(ValueError, match='Unsupported parameter'):
            bundle.dispatch(pad.NAME, {'action': 'arm', 'workspace_clear': True, 'take_control': True, 'extra': 1})
        # Canvas injects wired `input_topic` on non-start actions (e.g. info/arm/disarm).
        assert bundle.dispatch(pad.NAME, {'action': 'info', 'input_topic': '/teleop/gamepad'})['state'] == 'ready'

        feed(False)
        with card.lock:
            card._hw_state = 'disarming'
        out = feed(True, {'ly': 1.0})
        assert out['input_state'] != 'active'
        assert out['twist'] == [0.0] * 6
        assert card._hw_target_twist == (0.0,) * 6
        with card.lock:
            card._hw_state = 'disarmed'
    finally:
        bundle.stop_all()
        node.destroy_node.assert_called_once()
        ros.input_executor.remove_node.assert_called_once_with(node)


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
            pos, _, _ = env.card._kin.fk_and_jacobian(np.radians(np.array(env.sdk.raw) / 1000))
            assert np.linalg.norm(env.card._target_pos - pos) < 1e-3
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
            ticks.append(targets[-1])
            env.feed(True, {'lx': -1})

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


@pytest.mark.parametrize('axis', ['rx', 'ry', 'dpad_x'])
def test_pure_rotation_keeps_tip_at_pivot_after_sdk_rounding(monkeypatch, axis):
    import numpy as np
    from agilex.piper.teleop_kinematics import CROSS_TRACK_M, _log_so3

    env = _make_hw_env(monkeypatch, dict(hardware_rate_hz=20, max_hardware_step_deg=.6,
                                        angular_speed_rad_s=.15))
    try:
        gate = _StepGate(monkeypatch, env.card)
        start = env.sdk.raw = (7650, 34480, -55950, 5430, 64400, 8520)
        env.feed(False)
        env.bundle.dispatch(pad.NAME, dict(action='arm', workspace_clear=True, take_control=True))
        gate.wait_boundary()
        env.feed(True, {axis: 1})
        gate.step(40)
        joints = [start] + [q for kind, q, *_ in env.sdk.calls if kind == 'joints']
        poses = [env.card._kin.fk_and_jacobian(np.radians(np.array(q) / 1000)) for q in joints]
        assert max(np.linalg.norm(p - poses[0][0]) for p, _, _ in poses) <= CROSS_TRACK_M
        component = {'dpad_x': 0, 'ry': 1, 'rx': 2}[axis]
        for (_, before, _), (_, after, _) in zip(poses, poses[1:]):
            delta = _log_so3(after @ before.T)
            assert 0 < delta[component] <= .15 / 20 + 1e-5
            assert np.linalg.norm(np.delete(delta, component)) <= .25 * delta[component]
        assert len(joints) > 1 or 'path_guard' in env.card.snapshot_info()['guards']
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
        left_gate, right_gate = _arm_settled_pair(monkeypatch, env, wall)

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
        command = env.driver.command_gripper
        read = env.driver.get_gripper

        def release():
            feedback = read()
            env.feed(False)
            return feedback

        def release_at_submit(*args, **kwargs):
            # Interrupt the final SDK-side check, not the earlier read-only poll.
            monkeypatch.setattr(env.driver, 'get_gripper', release)
            return command(*args, **kwargs)

        monkeypatch.setattr(env.driver, 'command_gripper', release_at_submit)
        env.feed(True, buttons_override={'circle': True})
        result = _wait_info(env, lambda s: s['hardware_state'] == 'disarmed')
        assert result['hardware_reason'] == 'deadman_released_during_submission'
        assert not any(c[0] == 'gripper' for c in env.sdk.calls)
    finally:
        env.cleanup()


def test_stall_startup_delay_and_slow_progress_at_deadline():
    watches = [None] * 6

    def check(now, actual):
        return pad._stalled_joint(watches, [2] * 6, [actual] * 6, now, 1)

    assert check(0, 0) is None
    assert check(.449, 0) is None
    assert check(.45, .15) is None  # progress at the deadline takes precedence
    assert check(.90, .30) is None
    assert check(1.349, .44) is None
    assert check(1.351, .44) == 0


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
    # Card-level toggles allow enabling gripper and inverting viewpoint per session on arm without editing YAML.
    env = _make_hw_env(monkeypatch)
    try:
        gate = _StepGate(monkeypatch, env.card)
        env.sdk.gripper_enabled = True
        env.sdk.width = 0.0

        schema = env.card.get_tool()['inputSchema']
        assert schema['x-action-params']['start']['params'] == ['input_topic']

        # start ignores forwarded schema defaults/overrides for invert_x/invert_y and keeps YAML defaults.
        started = env.bundle.dispatch(pad.NAME, {'action': 'start', 'input_topic': '/teleop/gamepad', 'invert_y': True})
        assert started['invert_y'] is False and started['invert_x'] is False
        assert started['hardware_gripper_enabled'] is False

        env.feed(False)
        # Non-bool values on arm are rejected strictly.
        with pytest.raises(ValueError, match='invert_y'):
            env.bundle.dispatch(pad.NAME, {'action': 'arm', 'workspace_clear': True,
                                           'take_control': True, 'invert_y': 'yes'})
        with pytest.raises(ValueError, match='enable_gripper'):
            env.bundle.dispatch(pad.NAME, {'action': 'arm', 'workspace_clear': True,
                                           'take_control': True, 'enable_gripper': 1})
        env.bundle.dispatch(pad.NAME, {'action': 'arm', 'workspace_clear': True,
                                       'take_control': True, 'enable_gripper': True, 'invert_y': True})
        gate.wait_boundary()
        armed = env.card.snapshot_info()
        assert armed['hardware_state'] == 'armed'
        assert armed['hardware_gripper_enabled'] is True
        assert armed['invert_y'] is True

        # Active +lx honors invert_y=True (+Y instead of -Y) on the hardware step.
        env.feed(True, {'lx': 1.0})
        gate.step()
        assert env.card.snapshot_info()['twist'][1] > 0.0

        # Calling start with forwarded invert_y=False while armed does not revert viewpoint.
        rebound = env.bundle.dispatch(pad.NAME, {'action': 'start', 'input_topic': '/teleop/gamepad', 'invert_y': False})
        assert rebound['invert_y'] is True

        # Circle opens the real gripper because enable_gripper=True was set on arm.
        env.feed(True, buttons_override={'circle': True})
        gate.step()
        grip_calls = [c for c in env.sdk.calls if c[0] == 'gripper']
        assert len(grip_calls) == 1 and grip_calls[0][1] == 70000

        # Disarm restores per-session gripper and viewpoint overrides to YAML defaults (False).
        disarmed = env.bundle.dispatch(pad.NAME, {'action': 'disarm'})
        assert disarmed['hardware_gripper_enabled'] is False
        assert disarmed['invert_x'] is False
        assert disarmed['invert_y'] is False
    finally:
        env.cleanup()


def test_all_actions_return_plain_dicts_and_opt_in_and_public_contract_only(monkeypatch, capsys):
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
            bad = build_plugins({'data_dir': tmp.name, 'teleop_control': {'enabled': 'true'}}, 'agilex', None)
            try:
                names = {t['name'] for p in bad for t in (p.get_tools() if hasattr(p, 'get_tools') else [p.get_tool()])}
                assert pad.NAME not in names
                assert {'arm_control', 'joints', 'model'} <= names
                assert 'enabled' in capsys.readouterr().out
            finally:
                for p in bad:
                    p.stop()
        finally:
            tmp.cleanup()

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
        left_gate, _ = _arm_settled_pair(monkeypatch, env, wall)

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
                        if enabled:
                            assert report['teleop_states'] == {'single': 'disarmed'}
                            with patch.object(plugins[-1], 'dispatch', return_value={
                                    'mode': 'dual', 'arms': {'left': {'hardware_state': 'disarmed'},
                                                            'right': {'hardware_state': 'stop_unconfirmed'}}}):
                                unsafe = diagnose.diagnose('http://fake/mcp')
                            assert not unsafe['passed']
                            assert 'right: stop_unconfirmed' in unsafe['errors']['teleop_states']
                    assert report['passed'], report['errors']
                    assert ('teleop_control' in report['cards']) is enabled
                    assert report['teleop_control_registered'] is enabled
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
    def guard_kinematics(card):
        # A check on the callback's thread must not flag the separate motion worker.
        local = threading.local()

        def guard(fn):
            def guarded(*args, **kwargs):
                assert not getattr(local, 'inside', False), 'Kinematics must not run inside the DDS callback'
                return fn(*args, **kwargs)
            return guarded

        for name in ('step', 'fk_and_jacobian'):
            monkeypatch.setattr(card._kin, name, guard(getattr(card._kin, name)))
        receive = card._receive

        def wrapped(node, raw):
            local.inside = True
            try:
                return receive(node, raw)
            finally:
                local.inside = False

        monkeypatch.setattr(card, '_receive', wrapped)

    bundle, feed, _, _, _ = _make_input_env(monkeypatch)
    try:
        guard_kinematics(bundle.plugins[0])
        feed(False)
        out = feed(True, {'ly': 1.0})
        assert out['input_state'] == 'active' and out['twist'][0] > 0.0
        assert out['joints_deg'] is None
        assert feed(False)['input_state'] == 'ready'
    finally:
        bundle.stop_all()

    env = _make_hw_env(monkeypatch)
    try:
        gate = _StepGate(monkeypatch, env.card)
        guard_kinematics(env.card)
        env.feed(False)
        env.bundle.dispatch(pad.NAME, {'action': 'arm', 'workspace_clear': True, 'take_control': True})
        gate.wait_boundary()
        env.feed(True, {'ly': 1.0})
        gate.step(2)
        assert env.card.snapshot_info()['applied_frames'] >= 2
        assert env.feed(False, buttons_override={'ps': True})['input_state'] == 'ps_stop'
    finally:
        env.cleanup()


def test_dual_stop_preempts_blocking_teaching_exit_immediately(monkeypatch):
    from agilex.piper import intent_teaching

    env = _make_hw_env(monkeypatch, DUAL)
    entered = threading.Event()
    result = {}

    def blocking_exit(driver, *, on_switch=None, require_permission=None):
        entered.set()
        deadline = time.monotonic() + 4.0
        while time.monotonic() < deadline:
            if require_permission is not None:
                require_permission()
            time.sleep(0.01)
        return {'executed': True}

    monkeypatch.setattr(intent_teaching, 'exit_teaching_and_hold', blocking_exit)
    try:
        env.feed(False)
        req = dict(action='exit_teaching_and_hold', side='right', workspace_clear=True, take_control=True)

        def run_exit():
            try:
                env.bundle.dispatch(pad.NAME, req)
            except BaseException as exc:
                result['error'] = exc

        worker = threading.Thread(target=run_exit, daemon=True)
        worker.start()
        assert entered.wait(timeout=2.0)

        t0 = time.monotonic()
        stopped = env.bundle.dispatch(pad.NAME, {'action': 'stop'})
        elapsed = time.monotonic() - t0
        worker.join(timeout=2.0)
        assert not worker.is_alive()
        assert elapsed < 1.0, f'Dual stop waited {elapsed:.2f}s for blocking teaching exit'
        assert isinstance(result.get('error'), RuntimeError)
        assert 'cancelled' in str(result['error']).lower()
        assert stopped['arms']['right']['hardware_state'] == 'disarmed'
    finally:
        env.cleanup()


def test_disarm_waits_for_active_teaching_exit_and_reports_timeout(monkeypatch):
    from agilex.piper import intent_teaching

    env = _make_hw_env(monkeypatch)
    entered = threading.Event()
    release = threading.Event()
    errors = []

    def stuck_exit(driver, *, on_switch=None, require_permission=None):
        entered.set()
        release.wait(timeout=5.0)
        return {'executed': True}

    monkeypatch.setattr(intent_teaching, 'exit_teaching_and_hold', stuck_exit)
    try:
        env.feed(False)

        def run_exit():
            try:
                env.bundle.dispatch(pad.NAME, {
                    'action': 'exit_teaching_and_hold', 'workspace_clear': True, 'take_control': True,
                })
            except BaseException as exc:
                errors.append(exc)

        worker = threading.Thread(target=run_exit, daemon=True)
        worker.start()
        assert entered.wait(timeout=2.0)

        orig_join = env.card._request_disarm_and_join
        monkeypatch.setattr(env.card, '_request_disarm_and_join', lambda timeout=2.0: orig_join(timeout=0.05))
        with pytest.raises(RuntimeError, match='disarm not confirmed'):
            env.bundle.dispatch(pad.NAME, {'action': 'disarm'})

        release.set()
        worker.join(timeout=2.0)
        assert not worker.is_alive()
        assert env.card._teaching_exit_done.is_set()
        assert env.card.hardware_state() == 'disarmed'
        assert env.bundle.dispatch(pad.NAME, {'action': 'disarm'})['hardware_state'] == 'disarmed'
    finally:
        release.set()
        env.cleanup()


def test_wire_fault_injection_nan_deep_nesting_control_chars_and_log_flood(monkeypatch, capsys):
    bundle, feed, _, node, _ = _make_input_env(monkeypatch)
    try:
        card = bundle.plugins[0]
        callback = node.create_subscription.call_args.args[2]

        # Non-finite JSON constants and deep nesting are rejected without escaping _receive.
        for raw in ('{"x": NaN}', '{"x": Infinity}', '[' * 1500 + ']' * 1500):
            callback(SimpleNamespace(data=raw))
            info = bundle.dispatch(pad.NAME, {'action': 'info'})
            assert info['input_state'] == 'invalid_input'
            if 'NaN' in raw or 'Infinity' in raw:
                assert info['input_error'] == 'invalid_json'

        # Control characters and ANSI escapes are sanitized in input_error, events, and stdout.
        feed(False)
        capsys.readouterr()
        card._last_input_print.clear()
        orig_validate = pad.contract.validate_gamepad_input
        monkeypatch.setattr(
            pad.contract, 'validate_gamepad_input',
            lambda *a, **kw: (_ for _ in ()).throw(ValueError('bad\r\nSPOOF\x1b[31m\x00\tend')),
        )
        callback(SimpleNamespace(data='{}'))
        info = bundle.dispatch(pad.NAME, {'action': 'info'})
        detail = info['recent_events'][-1]['detail']
        captured = capsys.readouterr().out
        for text in (info['input_error'], detail, captured):
            assert '\r' not in text and '\x1b' not in text and '\x00' not in text
        assert '\\x1b' in info['input_error'] and '\\x00' in detail
        assert '\n' not in info['input_error'] and '\n' not in detail

        # Rapid alternating valid/invalid frames flood recent_events but throttle stdout to <=1/s per kind.
        monkeypatch.setattr(pad.contract, 'validate_gamepad_input', orig_validate)
        capsys.readouterr()
        card._last_input_print.clear()
        for _ in range(10):
            feed(False)
            callback(SimpleNamespace(data='{"x": NaN}'))
        out = capsys.readouterr().out
        assert out.count('[teleop_control] input_invalid_input') == 1
    finally:
        bundle.stop_all()


def test_unknown_keys_malformed_bounds_and_dual_init_cleanup(monkeypatch):
    from agilex.piper import teleop_dual

    base_cfg = yaml.safe_load((Path(pad.__file__).parent / 'config.yaml').read_text())
    ros = SimpleNamespace(ctx_core=object(), executor_core=Mock())

    with pytest.raises(ValueError, match='Unknown teleop_control'):
        pad.TeleopControl(ros, {**base_cfg, 'teleop_control': {'bogus_key': 1}})

    for bad_grip in ([70, 0], [-1, 70], [0, 250], [0, float('nan')], [True, 70], [0]):
        with pytest.raises(ValueError, match='gripper_limits_mm'):
            pad.TeleopControl(ros, {**base_cfg, 'gripper_limits_mm': bad_grip})

    for bad_bounds in (
        [],
        [[-10, 10]] * 5,
        [[-10, 10]] * 5 + [[10, -10]],
        [[-10, 10]] * 5 + [[float('inf'), 10]],
        [[-10, 10]] * 5 + [[False, 10]],
    ):
        with pytest.raises(ValueError, match='joint_limits_deg'):
            pad.TeleopControl(ros, {**base_cfg, 'joint_limits_deg': bad_bounds})

    # Right-arm TeleopControl failure must stop the newly created right PiperRuntime.
    monkeypatch.delenv('PIPER_TELEOP_SIDE', raising=False)
    created = []
    orig_runtime = teleop_dual.PiperRuntime

    def spy_runtime(cfg):
        rt = orig_runtime(cfg)
        rt.stop = Mock(wraps=rt.stop)
        created.append(rt)
        return rt

    monkeypatch.setattr(teleop_dual, 'PiperRuntime', spy_runtime)
    tmp = tempfile.TemporaryDirectory()
    try:
        left_rt = orig_runtime({**base_cfg, 'data_dir': tmp.name})
        try:
            bad_dual = {
                **base_cfg,
                'data_dir': tmp.name,
                'teleop_control': {
                    'mode': 'dual',
                    'arms': {
                        'left': {'can_interface': 'can0'},
                        'right': {'can_interface': 'can1', 'tip_offset_z_m': 99.0},
                    },
                },
            }
            with pytest.raises(ValueError, match='tip_offset_z_m'):
                teleop_dual.DualTeleopControl(ros, bad_dual, left_rt)
            assert len(created) == 1
            created[0].stop.assert_called_once()
        finally:
            left_rt.stop()
    finally:
        tmp.cleanup()


def test_arm_viewpoint_requires_released_input_and_ignores_non_arm_defaults(monkeypatch):
    env = _make_hw_env(monkeypatch)
    try:
        gate = _StepGate(monkeypatch, env.card)
        defaults = {'invert_x': False, 'invert_y': False}
        assert env.bundle.dispatch(
            pad.NAME, {'action': 'start', 'input_topic': '/teleop/gamepad', **defaults}
        )['state'] == 'ready'

        env.feed(False)
        active = env.feed(True, {'ly': 1.0})
        assert active['input_state'] == 'active' and active['twist'][0] > 0.0

        with pytest.raises(RuntimeError, match='Release both deadman buttons'):
            env.bundle.dispatch(pad.NAME, {
                'action': 'arm', 'workspace_clear': True, 'take_control': True, 'invert_x': True,
            })

        assert env.feed(False)['input_state'] == 'ready'
        env.bundle.dispatch(pad.NAME, {
            'action': 'arm', 'workspace_clear': True, 'take_control': True, 'invert_x': True,
        })
        gate.wait_boundary()
        env.feed(True, {'ly': 1.0})
        gate.step()
        armed = env.card.snapshot_info()
        assert armed['invert_x'] is True and armed['twist'][0] < 0.0

        assert env.bundle.dispatch(pad.NAME, {'action': 'info', **defaults})['invert_x'] is True
        assert env.bundle.dispatch(
            pad.NAME, {'action': 'start', 'input_topic': '/teleop/gamepad', **defaults}
        )['invert_x'] is True

        assert env.bundle.dispatch(pad.NAME, {'action': 'disarm'})['invert_x'] is False
    finally:
        env.cleanup()


def test_runtime_halt_block_motion_and_read_state_cancel_active_teleop(monkeypatch):
    from agilex.piper.device import PiperPlugin

    def trigger_and_assert(action_name, trigger, *, expected_state='disarmed', expect_hold=True):
        env = _make_hw_env(monkeypatch)
        try:
            gate = _StepGate(monkeypatch, env.card)
            env.sdk.gripper_enabled = True
            env.feed(False)
            env.bundle.dispatch(pad.NAME, {'action': 'arm', 'workspace_clear': True, 'take_control': True,
                                           'enable_gripper': action_name == 'ten_halt_gripper'})
            gate.wait_boundary()
            env.feed(True, {'ly': 1.0})
            gate.step(2)
            assert env.card.snapshot_info()['applied_frames'] >= 2
            env.runtime.read_state()  # prime last_signature before any monitor check

            if action_name == 'ten_halt':
                assert not PiperPlugin.halt(env.runtime, 'gripper')['operation_stopping']
                assert not env.runtime.cancel.is_set() and not env.card.is_cancel_requested()
                gate.step(1)
                assert env.card.snapshot_info()['applied_frames'] >= 3
            if action_name == 'request_stop':
                env.runtime.manual_motion_permission = True
            res = trigger(env)
            if action_name in ('ten_halt', 'ten_halt_gripper'):
                assert res['state'] == 'stopping'
                assert res['operation_stopping'] is True
                assert res['active_card'] == pad.NAME
            elif action_name == 'unified_stop_motion':
                assert res['state'] == 'stopping'
                assert res['operation_stopping'] is True
                assert env.runtime.task['state'] == 'idle'
            elif action_name in ('block_motion', 'request_stop'):
                assert not env.runtime.manual_motion_permission
                assert not env.runtime.motion_enabled
                assert res['operation_stopping'] is True
                assert env.runtime.cancel.is_set()
                assert env.driver.cancelled.is_set()
            elif action_name == 'read_state_sig_change':
                assert env.driver.cancelled.is_set()

            gate.release()
            end = _wait_info(env, lambda s: s['hardware_state'] == expected_state)
            assert end['hold_submitted'] is expect_hold
            if action_name == 'unified_stop_motion':
                assert env.runtime.task['state'] == 'idle'
        finally:
            env.cleanup()

    trigger_and_assert('ten_halt', lambda env: PiperPlugin.halt(env.runtime, 'arm'))
    trigger_and_assert('ten_halt_gripper', lambda env: PiperPlugin.halt(env.runtime, 'gripper'))
    trigger_and_assert('unified_stop_motion',
                       lambda env: env.bundle.dispatch('arm_control', {'action': 'stop_motion'}))
    trigger_and_assert('request_stop', lambda env: env.runtime.request_stop(pad.NAME))
    trigger_and_assert('block_motion', lambda env: env.runtime.motion_permission('block_motion'))

    def fault_signature(env):
        env.sdk.mode = 'STANDBY(0x0)'
        env.runtime.read_state(monitor=True)

    # Leaving CAN_CTRL cancels teleop and blocks hold, yielding stop_unconfirmed.
    trigger_and_assert('read_state_sig_change', fault_signature,
                       expected_state='stop_unconfirmed', expect_hold=False)

    # read_state(monitor=True) must NOT cancel an intentional exit_teaching_and_hold switch.
    env = _make_hw_env(monkeypatch)
    try:
        env.runtime.read_state()
        with env.runtime.operation(pad.NAME, 'exit_teaching_and_hold'):
            env.sdk.mode = 'STANDBY(0x0)'
            env.runtime.read_state(monitor=True)
            assert not env.driver.cancelled.is_set()
        env.runtime.manual_motion_permission = True
        env.runtime.motion_enabled = True
        env.runtime.request_stop(pad.NAME)
        assert env.runtime.motion_enabled is False
        assert env.runtime.manual_motion_permission is False
    finally:
        env.cleanup()


def test_stopping_auxiliary_cards_does_not_revoke_arm_grant(monkeypatch):
    env = _make_hw_env(monkeypatch)
    try:
        for card in ('piper_gripper', 'piper_enable', 'piper_disable', 'piper_mode',
                     'piper_permission', 'arm_control', 'piper_arm', 'piper_joint'):
            env.runtime.motion_enabled = env.runtime.manual_motion_permission = True
            env.runtime.request_stop(card)
            keep = card in ('piper_gripper', 'piper_enable', 'piper_disable', 'piper_mode')
            assert env.runtime.motion_enabled is keep
            assert env.runtime.manual_motion_permission is keep
    finally:
        env.cleanup()


def test_dual_primary_block_motion_guards_right_arm_when_left_disarmed(monkeypatch):
    env = _make_hw_env(monkeypatch, DUAL)
    try:
        right_gate = _StepGate(monkeypatch, env.card.right)
        env.feed(False)
        env.bundle.dispatch(pad.NAME, dict(action='arm', side='right', workspace_clear=True, take_control=True))
        right_gate.wait_boundary()
        assert env.card.left.hardware_state() == 'disarmed'
        assert env.card.right.hardware_state() == 'armed'

        res = env.runtime.motion_permission('block_motion')
        assert res['motion_enabled'] is False
        assert res['operation_stopping'] is True
        assert env.card.right.runtime.cancel.is_set()
        assert env.card.right.runtime.motion_enabled is False
        right_gate.release()
        _wait_info(env, lambda s: s['arms']['right']['hardware_state'] == 'disarmed')

        env.feed(False)
        with pytest.raises(RuntimeError):
            env.bundle.dispatch(pad.NAME, dict(action='arm', side='right', workspace_clear=True, take_control=True))
        with pytest.raises(RuntimeError):
            env.bundle.dispatch(pad.NAME, dict(action='exit_teaching_and_hold', side='right',
                                               workspace_clear=True, take_control=True))
    finally:
        env.cleanup()


def test_dual_primary_stop_paths_cancel_right_arm(monkeypatch, capsys):
    from agilex.piper.device import PiperPlugin

    triggers = (
        ('ten_halt', lambda env: PiperPlugin.halt(env.runtime, 'arm')),
        ('unified_stop_motion', lambda env: env.bundle.dispatch('arm_control', {'action': 'stop_motion'})),
        ('request_stop', lambda env: env.runtime.request_stop()),
    )

    for action_name, trigger in triggers:
        # (a) Right arm streaming while both arms are armed.
        wall = [time.time()]
        monkeypatch.setattr(time, 'time', lambda: wall[0])
        env = _make_hw_env(monkeypatch, DUAL)
        try:
            left_gate, right_gate = _arm_settled_pair(monkeypatch, env, wall)
            env.feed(True, {'ly': 1.0}, {'l1': False, 'r1': True})
            right_gate.step(2)
            assert env.card.right.snapshot_info()['applied_frames'] >= 2

            res = trigger(env)
            assert res['operation_stopping'] is True
            if action_name == 'ten_halt':
                assert res['state'] == 'stopping'
                assert res['active_card'] == pad.NAME
            elif action_name == 'unified_stop_motion':
                assert res['state'] == 'stopping'
                assert env.runtime.task['state'] == 'idle'
                assert 'stop_motion cancel_requested card=teleop_control' in capsys.readouterr().out
            assert env.card.right.runtime.cancel.is_set()

            right_gate.release()
            left_gate.release()
            done = _wait_info(env, lambda s: all(a['hardware_state'] == 'disarmed' for a in s['arms'].values()))
            assert done['arms']['right']['hold_submitted'] is True
        finally:
            env.cleanup()

        # (b) Left arm disarmed while right arm is armed.
        env = _make_hw_env(monkeypatch, DUAL)
        try:
            right_gate = _StepGate(monkeypatch, env.card.right)
            env.feed(False)
            env.bundle.dispatch(pad.NAME, dict(action='arm', side='right', workspace_clear=True, take_control=True))
            right_gate.wait_boundary()
            assert env.card.left.hardware_state() == 'disarmed'
            assert env.card.right.hardware_state() == 'armed'

            assert not PiperPlugin.halt(env.runtime, 'gripper')['operation_stopping']
            photo_stop = env.runtime.request_stop('piper_photo')
            assert photo_stop['operation_stopping'] is False
            assert not env.card.right.runtime.cancel.is_set()

            res = trigger(env)
            assert res['operation_stopping'] is True
            if action_name == 'ten_halt':
                assert res['state'] == 'stopping'
                assert res['active_card'] == pad.NAME
            elif action_name == 'unified_stop_motion':
                assert res['state'] == 'stopping'
                assert env.runtime.task['state'] == 'idle'
            assert env.card.right.runtime.cancel.is_set()

            right_gate.release()
            _wait_info(env, lambda s: s['arms']['right']['hardware_state'] == 'disarmed')
        finally:
            env.cleanup()


def test_canvas_hidden_default_fields_accepted_on_single_and_dual_actions(monkeypatch):
    # Single-arm mode: Agent Core forwards schema defaults/retained fields on every action.
    env = _make_hw_env(monkeypatch)
    try:
        hidden = {'enable_gripper': False, 'invert_x': False, 'invert_y': False,
                  'workspace_clear': False, 'take_control': False, 'input_topic': '/teleop/gamepad'}
        env.feed(False)
        assert env.bundle.dispatch(pad.NAME, {'action': 'start', **hidden})['state'] == 'ready'
        assert env.bundle.dispatch(pad.NAME, {'action': 'info', **hidden})['state'] == 'ready'
        assert 'samples' in env.bundle.dispatch(pad.NAME, {'action': 'trace', **hidden})
        env.sdk.mode, env.sdk.teach = 'TEACHING_MODE(0x2)', 'STOP_RECORDING(0x2)'
        res = env.bundle.dispatch(pad.NAME, {
            'action': 'exit_teaching_and_hold', **hidden, 'workspace_clear': True, 'take_control': True,
        })
        assert res['executed'] is True
        assert env.bundle.dispatch(pad.NAME, {'action': 'disarm', **hidden})['hardware_state'] == 'disarmed'
        assert env.bundle.dispatch(pad.NAME, {'action': 'stop', **hidden})['state'] == 'idle'
        with pytest.raises(ValueError, match='Unsupported parameter'):
            env.bundle.dispatch(pad.NAME, {'action': 'info', **hidden, 'typo': 1})
    finally:
        env.cleanup()

    # Dual-arm mode: retained `side` and hidden defaults must also be accepted without error.
    env = _make_hw_env(monkeypatch, DUAL)
    try:
        hidden = {'enable_gripper': False, 'invert_x': False, 'invert_y': False,
                  'workspace_clear': False, 'take_control': False,
                  'side': 'right', 'input_topic': '/teleop/gamepad'}
        env.feed(False)
        assert env.bundle.dispatch(pad.NAME, {'action': 'start', **hidden})['mode'] == 'dual'
        assert env.bundle.dispatch(pad.NAME, {'action': 'info', **hidden})['mode'] == 'dual'
        assert 'arms' in env.bundle.dispatch(pad.NAME, {'action': 'trace', **hidden})
        right = env.card.right.runtime.connected().arm
        right.mode, right.teach = 'TEACHING_MODE(0x2)', 'STOP_RECORDING(0x2)'
        res = env.bundle.dispatch(pad.NAME, {
            'action': 'exit_teaching_and_hold', **hidden, 'workspace_clear': True, 'take_control': True,
        })
        assert res['side'] == 'right' and res['executed'] is True
        assert env.bundle.dispatch(pad.NAME, {'action': 'disarm', **hidden})['mode'] == 'dual'
        assert env.bundle.dispatch(pad.NAME, {'action': 'stop', **hidden})['state'] == 'idle'
        with pytest.raises(ValueError, match='Unexpected dual teleop parameters'):
            env.bundle.dispatch(pad.NAME, {'action': 'info', **hidden, 'typo': 1})
    finally:
        env.cleanup()


def test_dual_right_arm_mirrors_primary_allow_motion_when_env_disabled(monkeypatch):
    env = _make_hw_env(monkeypatch, DUAL, motion_enabled=False)
    try:
        env.card.right.runtime.connected().arm.raw = env.sdk.raw
        monkeypatch.setattr(env.driver, 'stationary', lambda: True)
        assert env.runtime.motion_enabled is False
        assert env.card.right.runtime.motion_enabled is False

        env.feed(False)
        with pytest.raises(RuntimeError):
            env.bundle.dispatch(pad.NAME, dict(action='arm', side='right', workspace_clear=True, take_control=True))

        res = env.runtime.motion_permission('allow_motion')
        assert res['motion_enabled'] is True
        assert env.runtime.motion_enabled is True
        assert env.card.right.runtime.motion_enabled is True

        left_gate = _StepGate(monkeypatch, env.card.left)
        right_gate = _StepGate(monkeypatch, env.card.right)
        for side, gate in (('left', left_gate), ('right', right_gate)):
            env.bundle.dispatch(pad.NAME, dict(action='arm', side=side, workspace_clear=True, take_control=True))
            gate.wait_boundary()
            assert env.card.arms[side].hardware_state() == 'armed'

        blocked = env.runtime.motion_permission('block_motion')
        assert blocked['motion_enabled'] is False
        assert env.runtime.motion_enabled is False
        assert env.card.right.runtime.motion_enabled is False
        left_gate.release()
        right_gate.release()
        _wait_info(env, lambda s: all(a['hardware_state'] == 'disarmed' for a in s['arms'].values()))

        assert env.runtime.motion_permission('allow_motion')['motion_enabled'] is True
        assert env.card.right.runtime.manual_motion_permission is False
        env.card.right.runtime.disconnect()
        assert env.runtime.motion_enabled is True
        assert env.card.right.runtime.motion_enabled is True
    finally:
        env.cleanup()


def test_gamepad_card_ignores_valid_extensions_only(input_env):
    _, feed, _ = input_env
    assert feed(False)['input_state'] == 'ready'
    assert feed(True, {'touchpad': 0.2}, {'mute': True})['input_state'] == 'active'
    assert feed(True, {'touchpad': 2.0})['input_state'] == 'invalid_input'
    assert feed(False, buttons_override={'mute': 1})['input_state'] == 'invalid_input'


@pytest.mark.parametrize('config', [{}, DUAL])
def test_status_stream_one_per_card_independent_of_input_and_can(monkeypatch, config):
    env = _make_hw_env(monkeypatch, config, motion_enabled=False)
    try:
        primary = env.card.left if config else env.card
        spec = env.card.get_tool()
        expected = [{'topic': '/agilex/piper/teleop_status', 'format': 'data/json'}]
        assert spec['type'] == 'actuator' and spec['topic_out'] == expected
        assert env.bundle.dispatch(pad.NAME, {'action': 'info'})['topic_out'] == expected
        pad.RosPublisher.assert_called_once()
        ros, _, output, period, tick = pad.RosPublisher.call_args.args
        assert output == expected and period == .5 and pad.RosPublisher.call_args.kwargs['input_session']

        def read():
            tick()
            fmt, frame = ros.status.publish.call_args.args
            assert fmt == 'data/json'
            return json.loads(json.dumps(frame, allow_nan=False))

        assert '等待手柄' in read()['提示']
        env.feed(False)
        assert read()['运动许可'] == '关闭'
        primary._input_session.error = 'Input executor stopped: InvalidHandle.'
        assert '重启画布' in read()['提示']
        primary._input_session.error = None
        ros.status.publish.side_effect = RuntimeError('delivery failed')
        tick()
        assert primary.snapshot_info()['status_error'] == 'delivery failed'
        ros.status.publish.side_effect = None
        read()
        assert primary.snapshot_info()['status_error'] is None
        if config:
            env.card.right._hw_reason = 'Joint 5 is outside its effective limits: 70.435 deg'
            env.runtime.motion_enabled = True
            assert '右臂上次 J5' in read()['提示']
            env.card.right._hw_state = 'stop_unconfirmed'
            env.clock.return_value += pad.MAX_AGE + 1
            assert '右臂停止未确认' in read()['提示']
        assert not env.sdk.calls
        env.card.stop()
        ros.status.close.assert_called_once()
        count = ros.status.publish.call_count
        tick()
        assert ros.status.publish.call_count == count
    finally:
        env.cleanup()


def test_status_dual_peer_interlock_and_historical_feedback(monkeypatch):
    wall = [time.time()]
    monkeypatch.setattr(time, 'time', lambda: wall[0])
    env = _make_hw_env(monkeypatch, DUAL)
    try:
        left, right = _arm_settled_pair(monkeypatch, env, wall)
        ros, _, _, _, tick = pad.RosPublisher.call_args.args
        env.feed(True)
        env.feed(True, {'dpad_y': 1})
        left.step()
        tick()
        data = ros.status.publish.call_args.args[1]
        assert data['操作输入'] == '左臂' and '松开' not in data['提示']
        assert data['左臂']['J6 微调请求'] == 1
        assert data['左臂']['反馈'] == '当前' and len(data['左臂']['关节 J1–J6 °']) == 6
        env.card.left.guards = ['joint_limit_guard']
        env.card.left.limited_joints = ['J6']
        tick()
        assert '软限位 J6' in ros.status.publish.call_args.args[1]['提示']
        env.feed(False)
        env.card.dispatch('disarm', {})
        tick()
        after = ros.status.publish.call_args.args[1]
        assert after['左臂']['反馈'] == '历史' and after['左臂']['当前保护'] is None
        assert after['左臂'].keys() == data['左臂'].keys()
    finally:
        env.cleanup()


def test_shutdown_timeout_rejects_rebind_until_cleanup_finishes(monkeypatch):
    bundle, _, _, node, ros = _make_input_env(monkeypatch)
    card = bundle.plugins[0]
    try:
        session = card._input_session
        with monkeypatch.context() as forced:
            forced.setattr(session.thread, 'is_alive', lambda: True)
            with pytest.raises(RuntimeError, match='cleanup not confirmed'):
                card.stop()
            assert card.snapshot_info()['state'] == 'stopping'
            node.destroy_node.assert_not_called()
            ros.input_executor.remove_node.assert_not_called()
            with pytest.raises(RuntimeError, match='cleanup not confirmed'):
                card.dispatch('start', {'input_topic': '/new/piper/gamepad'})
        card.stop()
        assert card.snapshot_info()['state'] == 'idle'
        node.destroy_node.assert_called_once()
    finally:
        bundle.stop_all()


def test_input_session_rebind_rejects_old_callbacks_and_keys(monkeypatch):
    bundle, feed, _, node, ros = _make_input_env(monkeypatch)
    card = bundle.plugins[0]
    try:
        feed(False, {'dpad_y': 1})
        with pytest.raises(RuntimeError, match='Center the D-pad'):
            card.require_released_input()
        for i in range(5):
            old = node.create_subscription.call_args.args[2]
            bundle.dispatch(pad.NAME, {'action': 'stop'})
            node.destroy_node.assert_called_once()
            with pytest.raises(RuntimeError, match='No gamepad topic'):
                card.require_released_input()
            node = Mock()
            sys.modules['rclpy.node'].Node.return_value = node
            bundle.dispatch(pad.NAME, {'action': 'start', 'input_topic': f'/new_{i}/piper/gamepad'})
            old(SimpleNamespace(data='invalid'))
            assert card.input_state == 'waiting'
            feed, _ = _gamepad_feed(monkeypatch, bundle, node, card.clock)
            assert feed(False)['input_state'] == 'ready'
    finally:
        bundle.stop_all()
    assert ros.input_executor.shutdown.call_count == 6
    assert not ros.executor_core.mock_calls


def test_gripper_release_before_and_during_tick_records_drop(monkeypatch):
    env = _make_hw_env(monkeypatch, {'hardware_gripper_enabled': True})
    try:
        env.sdk.gripper_enabled = True
        gate = _StepGate(monkeypatch, env.card)
        env.feed(False)
        env.bundle.dispatch(pad.NAME, dict(action='arm', workspace_clear=True, take_control=True))
        gate.wait_boundary()
        env.feed(True, buttons_override={'square': True})
        env.feed(False)
        gate.step()
        original = env.card._kin.step
        def interrupted(*args, **kwargs):
            env.feed(False)
            return original(*args, **kwargs)
        monkeypatch.setattr(env.card._kin, 'step', interrupted)
        env.feed(True, buttons_override={'circle': True})
        gate.step()
        events = env.card.snapshot_info()['recent_events']
        assert [e['detail'] for e in events if e['event'] == 'gripper_dropped'] == [
            'deadman released', 'activation lost before submission']
        assert not env.sdk.calls
    finally:
        env.cleanup()


def test_dual_start_attaches_right_before_executor_add_node(monkeypatch):
    tmp = tempfile.TemporaryDirectory()
    config = yaml.safe_load((Path(pad.__file__).parent / 'config.yaml').read_text())
    config = {
        **config,
        'data_dir': tmp.name,
        'async_actions': False,
        'teleop_control': {**config['teleop_control'], 'enabled': True, **DUAL},
    }
    node, ros = _mock_input_ros(monkeypatch)
    monkeypatch.setenv('PIPER_MOTION_ENABLED', '0')
    plugins = build_plugins(config, 'agilex', ros)
    runtime, card = plugins[0], plugins[-1]
    bundle = DriverBundle([runtime, card])
    seen = {}
    try:
        def fail_add(added):
            seen['right_node'] = card.right.node
            seen['left_node'] = card.left.node
            seen['right_state'] = card.right.input_state
            raise RuntimeError('add_node boom')

        ros.input_executor.add_node.side_effect = fail_add
        with pytest.raises(RuntimeError, match='add_node boom'):
            bundle.dispatch(pad.NAME, {'action': 'start', 'input_topic': '/teleop/gamepad'})
        assert seen['right_node'] is seen['left_node'] is node
        assert seen['right_state'] == 'waiting'
        assert card.left.node is None and card.right.node is None
        assert card.left.input_state == 'idle' and card.right.input_state == 'idle'

        def ok_add(added):
            seen['ok_right_node'] = card.right.node
            seen['ok_right_state'] = card.right.input_state

        ros.input_executor.add_node.side_effect = ok_add
        bundle.dispatch(pad.NAME, {'action': 'start', 'input_topic': '/teleop/gamepad'})
        assert seen['ok_right_node'] is node and seen['ok_right_state'] == 'waiting'
        assert card.left.node is node and card.right.node is node
    finally:
        bundle.stop_all()
        runtime.stop()
        tmp.cleanup()


def test_bad_teleop_config_skips_only_teleop_without_leaking_hooks(capsys):
    cases = [
        {'teleop_control': 'bad'},
        {'teleop_control': {'enabled': True, 'mode': 'typo'}},
        {'teleop_control': {'enabled': True, 'bogus_key': 1}},
        {
            'can_interface': 'can0',
            'joint_limits_deg': [(-90, 90)] * 6,
            'teleop_control': {
                'enabled': True,
                'mode': 'dual',
                'arms': {
                    'left': {'can_interface': 'can0'},
                    'right': {'can_interface': 'can1', 'workspace': {'z_min_m': 0.1, 'base_top_m': 0.05}},
                },
            },
        },
    ]
    for cfg in cases:
        with tempfile.TemporaryDirectory() as tmp:
            plugins = build_plugins({**cfg, 'data_dir': tmp}, 'agilex', None)
            try:
                names = {t['name'] for p in plugins for t in (p.get_tools() if hasattr(p, 'get_tools') else [p.get_tool()])}
                assert {'arm_control', 'joints', 'model'} <= names
                assert pad.NAME not in names
                assert plugins[0]._cancel_hooks == []
                assert plugins[0]._external_motion_cards == set()
                assert '[teleop_control] WARNING: teleop_control not registered:' in capsys.readouterr().out
            finally:
                for p in plugins:
                    p.stop()


def test_exit_teaching_prereserves_gate_before_returning_running(monkeypatch):
    from agilex.piper import intent_teaching

    dual = _make_hw_env(monkeypatch, DUAL, async_actions=True)
    try:
        assert dual.card.left.completions is dual.card.right.completions is dual.runtime.completions
    finally:
        dual.cleanup()

    env = _make_hw_env(monkeypatch, async_actions=True)
    gate_evt = threading.Event()
    called = []
    try:
        env.feed(False)
        env.sdk.mode, env.sdk.teach = 'TEACHING_MODE(0x2)', 'STOP_RECORDING(0x2)'
        monkeypatch.setattr(
            intent_teaching, 'exit_teaching_and_hold',
            lambda *a, **kw: (called.append(True), {'executed': True})[1],
        )

        # Already-locked gate rejects synchronously and resets state.
        with env.runtime.operation('arm_control', 'move'):
            with pytest.raises(RuntimeError, match='正在执行操作'):
                env.bundle.dispatch(pad.NAME, {
                    'action': 'exit_teaching_and_hold', 'workspace_clear': True, 'take_control': True,
                })
        assert env.card.hardware_state() == 'disarmed'
        assert env.card._teaching_exit_done.is_set()

        # Delay worker entry until after dispatch returns running.
        orig_submit = pad.submit_action

        def delayed_submit(completions, name, action, execute, **kwargs):
            def gated_execute():
                gate_evt.wait(2.0)
                return execute()
            return orig_submit(completions, name, action, gated_execute, **kwargs)

        monkeypatch.setattr(pad, 'submit_action', delayed_submit)
        res = env.bundle.dispatch(pad.NAME, {
            'action': 'exit_teaching_and_hold', 'workspace_clear': True, 'take_control': True,
        })
        assert res['state'] == 'running'
        assert env.runtime.gate.locked() is True
        assert env.runtime.active_card == pad.NAME
        with pytest.raises(RuntimeError, match='正在执行操作'):
            with env.runtime.operation('arm_control', 'move'):
                pass

        # Cancel arriving before worker executes must survive and prevent switching.
        env.runtime.request_stop(pad.NAME)
        assert env.runtime.cancel.is_set() is True
        gate_evt.set()
        env.runtime.completions.wait(3)
        assert env.runtime.cancel.is_set() is True
        assert called == []
        assert env.runtime.completions.snapshot()[-1]['status'] == 'cancelled'
        assert env.runtime.gate.locked() is False
        assert env.card.hardware_state() == 'disarmed'
    finally:
        gate_evt.set()
        env.cleanup()


def test_unexpected_teleop_constructor_error_propagates(monkeypatch):
    def boom(*args, **kwargs):
        raise RuntimeError('unexpected constructor failure')

    monkeypatch.setattr(pad.TeleopControl, '__init__', boom)
    with tempfile.TemporaryDirectory() as tmp:
        with pytest.raises(RuntimeError, match='unexpected constructor failure'):
            build_plugins({'data_dir': tmp, 'teleop_control': {'enabled': True}}, 'agilex', None)


def test_record_event_and_receive_print_outside_lock(monkeypatch):
    import builtins

    card = pad.TeleopControl(None, {})
    card.node = object()
    lock_free = []
    real_print = builtins.print

    def check_print(*args, **kwargs):
        result = []

        def probe():
            acquired = card.lock.acquire(blocking=False)
            if acquired:
                card.lock.release()
            result.append(acquired)

        worker = threading.Thread(target=probe)
        worker.start()
        worker.join(timeout=1.0)
        lock_free.append((args, result))
        return real_print(*args, **kwargs)

    monkeypatch.setattr(builtins, 'print', check_print)
    card.record_event('guards', 'test_outside')
    card._receive(card.node, '{not-json')
    assert len(lock_free) == 2
    assert all(result == [True] for _, result in lock_free)


def test_stale_gap_rejects_held_late_frame_and_recovers_on_release(input_env, monkeypatch):
    _, feed, clock = input_env
    assert feed(False)['input_state'] == 'ready'
    active = feed(True, {'ly': 1.0})
    assert active['input_state'] == 'active' and active['twist'][0] > 0

    clock.return_value += pad.MAX_AGE + 10_000_000
    late = feed(True, {'ly': 1.0})
    assert late['input_state'] == 'release_required'
    assert late['twist'] == [0.0] * 6
    assert any(e['event'] == 'input_stale' for e in late['recent_events'])

    recovered = feed(False)
    assert recovered['input_state'] == 'ready'

    env = _make_hw_env(monkeypatch)
    try:
        env.feed(False)
        env.bundle.dispatch(pad.NAME, {'action': 'arm', 'workspace_clear': True, 'take_control': True})
        _wait_info(env, lambda s: s['hardware_state'] == 'armed')
        env.feed(True, {'ly': 1.0})
        _wait_info(env, lambda s: s['hardware_state'] == 'streaming' and s['applied_frames'] >= 1)
        env.clock.return_value += pad.MAX_AGE + 10_000_000
        env.feed(True, {'ly': 1.0})
        ended = _wait_info(env, lambda s: s['hardware_state'] == 'disarmed')
        assert ended['hardware_reason'] == 'stale'
        assert ended['hold_submitted'] is True
    finally:
        env.cleanup()


def test_exit_teaching_post_switch_check_failure_reports_distinct_reason(monkeypatch):
    from agilex.piper import intent_teaching

    env = _make_hw_env(monkeypatch, async_actions=False)
    try:
        env.feed(False)

        def switch_then_go_stale(driver, *, on_switch, require_permission):
            on_switch()
            env.clock.return_value += pad.MAX_AGE + 10_000_000
            return {'executed': True, 'control_mode': 'CAN_CTRL(0x1)'}

        monkeypatch.setattr(intent_teaching, 'exit_teaching_and_hold', switch_then_go_stale)
        with pytest.raises(RuntimeError, match='Mode switch and hold completed, but post-exit check failed:'):
            env.bundle.dispatch(pad.NAME, {
                'action': 'exit_teaching_and_hold', 'workspace_clear': True, 'take_control': True,
            })
        info = env.bundle.dispatch(pad.NAME, {'action': 'info'})
        assert info['hardware_state'] == 'stop_unconfirmed'
        assert 'Mode switch and hold completed, but post-exit check failed:' in info['hardware_reason']
        assert info['hold_error'] == info['hardware_reason']
    finally:
        env.cleanup()


def test_armed_populates_initial_feedback_before_first_tick_status(monkeypatch):
    from agilex.piper.monitor import teleop_status

    env = _make_hw_env(monkeypatch)
    try:
        gate = _StepGate(monkeypatch, env.card)
        env.feed(False)
        env.bundle.dispatch(pad.NAME, {'action': 'arm', 'workspace_clear': True, 'take_control': True})
        # Wait right at the start of the first tick, after _hw_state becomes 'armed'.
        gate.wait_boundary()
        info = env.card.snapshot_info()
        assert info['hardware_state'] == 'armed'
        assert info['limits'] is not None
        assert info['joints_deg'] is not None
        status = teleop_status({'单臂': info}, True)
        assert '反馈缺失或过期' not in status['提示']
        assert status['单臂']['反馈'] == '当前'
    finally:
        env.cleanup()


def test_start_flushes_status_unavailable_and_uses_namespaced_ros_nodes(monkeypatch, capsys):
    env = _make_hw_env(monkeypatch)
    try:
        env.card.stop()
        pad.RosPublisher.reset_mock()
        sys.modules['rclpy.node'].Node.reset_mock()
        pad.RosPublisher.side_effect = RuntimeError('status bind boom')
        env.bundle.dispatch(pad.NAME, {'action': 'start', 'input_topic': '/agilex/piper/gamepad'})
        assert sys.modules['rclpy.node'].Node.call_args.args[0] == 'piper_gamepad_teleop_agilex'
        assert pad.RosPublisher.call_args.args[1] == 'agilex/teleop_status'
        assert '[teleop_control] status_unavailable status bind boom' in capsys.readouterr().out
        assert env.card.snapshot_info()['status_error'] == 'status bind boom'
        env.card.stop()
        assert env.card.snapshot_info()['status_error'] is None
    finally:
        env.cleanup()


def test_disarming_ignores_wrist_trim_and_clears_direction(input_env):
    bundle, feed, _ = input_env
    card = bundle.plugins[0]
    assert feed(False)['input_state'] == 'ready'
    assert feed(True)['input_state'] == 'active'
    card._hw_state = 'disarming'
    card._wrist_dir = 1
    out = feed(True, {'dpad_y': 1})
    assert out['wrist_direction'] == 0
    assert card._wrist_dir == 0
    assert out['twist'] == [0.0] * 6
