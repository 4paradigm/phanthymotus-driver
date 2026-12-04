"""S10 servo configuration and motion transitions, using a fake native backend."""
import importlib.util
import json
import sys
import time
import threading
from pathlib import Path
from types import SimpleNamespace

import pytest


@pytest.fixture
def servo(monkeypatch):
    root = Path(__file__).resolve().parents[1] / 'deep_robotics/s10_pro'
    monkeypatch.syspath_prepend(str(root))
    spec = importlib.util.spec_from_file_location('s10_servo_settings', root / 'loco_servo.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    from test_s10_pro_control import NavigationFeedback
    class Native(NavigationFeedback):
        def __init__(self):
            self.calls = []
            self.transport_checks = 0
            self.reports = {}
            self.report_navigation(0, 0x1001)
        def snapshot(self):
            return {"reports": self.reports, "report_received_at": {"1048676:15728640": self.report_time}}
        def ensure_plaintext_transport(self):
            self.transport_checks += 1
        def send(self, *args):
            self.calls.append(args)
            self.echo_navigation(args[2])
            return {}
    class Subscriber:
        _process = SimpleNamespace(is_alive=lambda: True)
        def __init__(self, *args): pass
        def latest(self): return None
        def stop(self): pass
    monkeypatch.setattr(module, 'CoreSubscriber', Subscriber)
    monkeypatch.setenv('S10_MOTION_ENABLED', '1')
    native = Native()
    plugin = module.S10LocoServoPlugin(native, ros2=object())
    yield SimpleNamespace(plugin=plugin, native=native, module=module)
    plugin.stop()


@pytest.fixture
def s10_device(servo, monkeypatch):
    from test_s10_pro_control import _load_device
    monkeypatch.setitem(sys.modules, 'loco_servo', servo.module)
    return _load_device(monkeypatch)


def command(plugin, values, seq=1, stamp=None):
    return {'schema': 'motus.control/1', 'mode': 'twist', 'dof': 6,
            'source': 'test-policy', 'seq': seq, 'priority': 1,
            'stamp_ms': getattr(plugin, '_barrier_ms', int(time.time() * 1000)) + 1 if stamp is None else stamp,
            'ttl_ms': 500, 'values': list(values)}


def submit(plugin, payload):
    plugin._on_message(SimpleNamespace(data=json.dumps(payload)))


def test_default_start_and_restart_preserve_dry_run_without_native_calls(servo, monkeypatch):
    monkeypatch.setenv('S10_MOTION_ENABLED', '0')
    for _ in range(2):
        assert servo.plugin.dispatch('start', {'input_topic': '/policy/cmd'})['state'] == 'ready'
        assert servo.plugin.dispatch('info', {})['dry_run'] is True
        servo.plugin.stop()
    assert servo.native.calls == []
    assert servo.native.transport_checks == 0


@pytest.mark.parametrize('confirm', [False, 'true', 1])
@pytest.mark.parametrize('entry', ['start', 'config', 'streaming-config', 'saved-live-start'])
def test_explicit_cancel_or_invalid_confirmation_never_selects_live_control(servo, confirm, entry):
    p = servo.plugin
    if entry == 'saved-live-start':
        p = servo.module.S10LocoServoPlugin(servo.native, ros2=object(), config={'dry_run': False})
    if entry == 'streaming-config':
        assert p.dispatch('start', {'input_topic': '/policy/cmd'})['state'] == 'ready'
    before = p.dispatch('info', {})
    args = {'confirm': confirm}
    try:
        if entry in {'start', 'saved-live-start'}:
            args['input_topic'] = '/policy/cmd'
            if entry == 'start':
                args['dry_run'] = False
            result = p.dispatch('start', args)
        else:
            result = p.dispatch('config', {**args, 'config': {'dry_run': False}})
        assert result.get('code') == 'CONFIRM_REQUIRED'
        after = p.dispatch('info', {})
        assert after['state'] == before['state']
        assert after['dry_run'] == before['dry_run']
        assert servo.native.calls == []
        assert servo.native.transport_checks == 0
    finally:
        p.stop()


def test_speed_presets_change_forward_limit_without_scaling_yaw_or_raising_floor(servo):
    for name, limit in [('slow', .3), ('normal', .6), ('fast', 1.)]:
        assert servo.plugin.dispatch('config', {'speed_preset': name})['ok']
        info = servo.plugin.dispatch('info', {})
        assert info['speed_preset'] == name and info['vx_limit'] == limit
        assert info['control_interface']['limits']['upper'][0] == limit
        assert info['control_interface']['limits']['upper'][5] == 1.0
        assert info['min_vx'] == 0


def test_yaw_floor_is_advertised_to_planners_without_raising_native_commands(servo):
    p = servo.plugin
    assert p.dispatch('info', {})['control_interface']['limits']['min_magnitude'][5] == 0
    assert p.dispatch('config', {'config': {'min_wz': .3, 'wz_limit': .3}})['ok']
    assert not p.dispatch('config', {'wz_limit': .2})['ok']
    started = p.dispatch('start', {'input_topic': '/policy/cmd', 'dry_run': False})
    assert started['state'] == 'ready'
    assert started['control_interface']['limits']['min_magnitude'] == [0, 0, 0, 0, 0, .3]
    assert p.dispatch('info', {})['min_wz'] == .3
    for seq, yaw in enumerate((.05, -.05, 0.), start=1):
        submit(p, command(p, [0, 0, 0, 0, 0, yaw], seq=seq))
        assert servo.native.calls[-1][2]['Yaw'] == pytest.approx(yaw)


def test_servo_disables_lateral_motion_with_saved_settings(servo):
    p = servo.module.S10LocoServoPlugin(servo.native, ros2=object(), config={'min_vy': .12})
    try:
        started = p.dispatch('start', {'input_topic': '/policy/cmd', 'dry_run': False})
        assert started['state'] == 'ready'
        for response in (started, p.dispatch('info', {})):
            limits = response['control_interface']['limits']
            assert [limits[key][1] for key in ('lower', 'upper', 'min_magnitude')] == [0, 0, 0]
        assert p.dispatch('config', {'min_vy': .14})['ok']
        assert p.dispatch('info', {})['min_vy'] == 0

        sent = len(servo.native.calls)
        for seq, vy in enumerate((.02, -.02), start=1):
            submit(p, command(p, [.02, vy, 0, 0, 0, .05], seq=seq))
            last = p.dispatch('info', {})['last_command']
            assert last['verdict'] == 'REJECTED' and 'vy' in last['reason']
            assert len(servo.native.calls) == sent

        submit(p, command(p, [.02, 0, 0, 0, 0, .05], seq=3))
        assert p.dispatch('info', {})['last_command']['verdict'] == 'APPLIED'
        native = servo.native.calls[-1][2]
        assert (native['X'], native['Y'], native['Yaw']) == pytest.approx((.02, 0, .05))
    finally:
        p.stop()


def test_servo_reports_static_standing_footprint_as_an_estimate(servo):
    descriptor = servo.plugin.dispatch('info', {})['control_interface']
    assert descriptor['frame'] == 'base_link'
    assert descriptor['footprint'] == {'half_width': 0.20, 'half_length': 0.23, 'source': 'estimate'}


def test_servo_watchdog_fires_at_1000_ms_without_admitting_stale_commands(servo, monkeypatch):
    p = servo.plugin
    monkeypatch.setattr(p, '_read_loop', lambda: None)
    started = p.dispatch('start', {'input_topic': '/policy/cmd', 'dry_run': False})
    assert started['state'] == 'ready'
    stamp = p._barrier_ms + 1
    elapsed_ms = [0]
    monkeypatch.setattr(p._sink, '_clock', lambda: 1000 + elapsed_ms[0])
    monkeypatch.setattr(p._sink, '_wall_clock', lambda: stamp + elapsed_ms[0])

    values = [.2, 0, 0, 0, 0, 0]
    submit(p, {**command(p, values, stamp=stamp), 'ttl_ms': 600})
    assert servo.native.calls[-1][2]['X'] == pytest.approx(.03)
    commands_sent = len(servo.native.calls)

    elapsed_ms[0] = 301
    submit(p, {**command(p, values, seq=2, stamp=stamp), 'ttl_ms': 300, 'obs_stamp_ms': stamp})
    assert p.dispatch('info', {})['last_command']['reason'] == 'expired: 301 ms old, ttl 300 ms'

    elapsed_ms[0] = 500
    p._tick()
    assert len(servo.native.calls) == commands_sent

    elapsed_ms[0] = 501
    submit(p, {**command(p, values, seq=3, stamp=stamp + 501), 'obs_stamp_ms': stamp - 500})
    assert p.dispatch('info', {})['last_command']['reason'] == 'observation 1001 ms old, limit 1000 ms'

    elapsed_ms[0] = 599
    p._tick()
    assert len(servo.native.calls) == commands_sent

    elapsed_ms[0] = 600
    p._tick()
    assert len(servo.native.calls) == commands_sent + 1
    assert servo.native.calls[-1] == (0x00100001, 0x00110002, dict.fromkeys(
        ('X', 'Y', 'Z', 'Roll', 'Pitch', 'Yaw'), 0.0))
    assert p._sink.stats()['watchdog_strikes'] == 0

    elapsed_ms[0] = 999
    p._tick()
    assert len(servo.native.calls) == commands_sent + 1
    assert p._sink.stats()['watchdog_strikes'] == 0

    elapsed_ms[0] = 1000
    p._tick()
    assert len(servo.native.calls) == commands_sent + 2
    assert servo.native.calls[-1] == servo.native.calls[-2]
    assert p._sink.stats()['watchdog_strikes'] == 1
    rate = started['control_interface']['rate']
    assert 'max_feedback_gap_ms' not in rate
    assert 'navigation' not in started['control_interface']
    assert rate['watchdog_ms'] == 1000
    assert rate['max_command_ttl_ms'] == 1000
    assert rate['max_obs_age_ms'] == 1000
    assert p.dispatch('info', {})['control_interface']['rate'] == rate


@pytest.mark.parametrize(('obs_age_ms', 'verdict'), [
    (800, 'APPLIED'), (999, 'APPLIED'), (1000, 'DROPPED'), (1001, 'DROPPED'),
])
def test_s10_admits_delayed_observations_only_with_time_left(servo, monkeypatch, obs_age_ms, verdict):
    p = servo.plugin
    monkeypatch.setattr(p, '_read_loop', lambda: None)
    assert p.dispatch('start', {'input_topic': '/policy/cmd', 'dry_run': False})['state'] == 'ready'
    stamp = p._barrier_ms + 1
    monkeypatch.setattr(p._sink, '_wall_clock', lambda: stamp)
    sent = len(servo.native.calls)

    submit(p, {**command(p, [.02, 0, 0, 0, 0, 0], stamp=stamp),
               'obs_stamp_ms': stamp - obs_age_ms})

    assert p.dispatch('info', {})['last_command']['verdict'] == verdict
    assert len(servo.native.calls) == sent + (verdict == 'APPLIED')


@pytest.mark.parametrize(('age_ms', 'verdict'), [(999, 'APPLIED'), (1000, 'DROPPED'), (1001, 'DROPPED')])
def test_servo_caps_command_ttl_at_1000_ms(servo, monkeypatch, age_ms, verdict):
    p = servo.plugin
    monkeypatch.setattr(p, '_read_loop', lambda: None)
    assert p.dispatch('start', {'input_topic': '/policy/cmd', 'dry_run': False})['state'] == 'ready'
    stamp = p._barrier_ms + 1
    monkeypatch.setattr(p._sink, '_wall_clock', lambda: stamp + age_ms)

    submit(p, {**command(p, [.02, 0, 0, 0, 0, 0], stamp=stamp), 'ttl_ms': 1500})

    last = p.dispatch('info', {})['last_command']
    assert last['verdict'] == verdict
    if verdict == 'DROPPED':
        assert 'expired' in last['reason']


@pytest.mark.parametrize(('ttl_ms', 'obs_age_ms', 'remaining_ms'), [
    (250, None, 180),  # 70 ms already elapsed in transit
    (300, None, 230),
    (1500, None, 930),  # descriptor caps TTL before subtracting transit
    (1000, 600, 400),  # observation expires before the command
])
def test_s10_sends_zero_at_active_command_expiry_before_watchdog(
        servo, monkeypatch, ttl_ms, obs_age_ms, remaining_ms):
    p = servo.plugin
    monkeypatch.setattr(p, '_read_loop', lambda: None)
    assert p.dispatch('start', {'input_topic': '/policy/cmd', 'dry_run': False})['state'] == 'ready'
    stamp = p._barrier_ms + 1
    elapsed = [0]
    monkeypatch.setattr(p._sink, '_clock', lambda: 1000 + elapsed[0])
    monkeypatch.setattr(p._sink, '_wall_clock', lambda: stamp + 70)
    payload = {**command(p, [.2, 0, 0, 0, 0, 0], stamp=stamp), 'ttl_ms': ttl_ms}
    if obs_age_ms is not None:
        payload['obs_stamp_ms'] = stamp + 70 - obs_age_ms

    submit(p, payload)
    assert servo.native.calls[-1][2]['X'] > 0.
    sent = len(servo.native.calls)
    elapsed[0] = remaining_ms - 1
    p._tick()
    assert len(servo.native.calls) == sent

    elapsed[0] += 1
    p._tick()
    assert len(servo.native.calls) == sent + 1
    assert servo.native.calls[-1][2] == dict.fromkeys(('X', 'Y', 'Z', 'Roll', 'Pitch', 'Yaw'), 0.)
    assert p._sink.stats()['watchdog_strikes'] == 0
    p._tick()
    assert len(servo.native.calls) == sent + 1


@pytest.mark.parametrize('settings', [
    {'speed_preset': 'turbo'}, {'linear_acceleration': 0},
    {'linear_acceleration': float('nan')}, {'angular_acceleration': True},
    {'min_vy': -0.1}, {'min_vy': True}, {'min_vy': float('nan')}, {'min_vy': .41},
    {'min_wz': -0.1}, {'min_wz': True}, {'min_wz': float('nan')},
    {'min_wz': float('inf')}, {'min_wz': .4, 'wz_limit': .3},
    {'wz_limit': 1.01}, {'wz_limit': 0}, {'min_vx': .61},
    {'rotate_only': 'false'}, {'unexpected': 1},
])
def test_bad_settings_are_atomic_and_issue_no_commands(servo, settings):
    before = servo.plugin.dispatch('info', {})
    result = servo.plugin.dispatch('config', settings)
    assert result['ok'] is False
    after = servo.plugin.dispatch('info', {})
    assert after['control_interface'] == before['control_interface']
    assert after['dry_run'] == before['dry_run']
    assert servo.native.calls == []


def test_config_schema_exposes_controls_without_start_defaults(servo):
    tool = servo.plugin.get_tool()
    props = tool['configSchema']['properties']
    for action in ['start', 'config']:
        assert 'confirm' in tool['inputSchema']['x-action-params'][action]['params']
        assert 'min_vy' not in tool['inputSchema']['x-action-params'][action]['params']
        assert 'min_wz' in tool['inputSchema']['x-action-params'][action]['params']
    assert 'min_vy' not in props
    assert props['min_wz']['default'] == 0
    for key in ['speed_preset', 'dry_run', 'rotate_only', 'min_vx', 'min_wz',
                'linear_acceleration', 'angular_acceleration', 'wz_limit']:
        assert key in props
        assert 'default' not in tool['inputSchema']['properties'][key]


def test_resume_has_no_canvas_parameters(servo):
    actions = servo.plugin.get_tool()['inputSchema']['x-action-params']
    assert actions['resume']['params'] == []


def test_canvas_resume_reuses_paused_stream_and_saved_settings(servo):
    p = servo.plugin
    assert p.dispatch('start', {'input_topic': '/policy/cmd', 'dry_run': False,
                                'speed_preset': 'slow'})['state'] == 'ready'
    assert p.dispatch('pause', {})['state'] == 'paused'
    result = p.dispatch('resume', {'input_topic': '/policy/cmd',
                                   'speed_preset': 'fast', 'dry_run': True})
    assert result['state'] == 'running'
    info = p.dispatch('info', {})
    assert info['input'] == '/policy/cmd'
    assert info['speed_preset'] == 'slow'
    assert info['dry_run'] is False


def test_dry_run_counts_valid_commands_without_any_native_setup_or_velocity(servo):
    p = servo.plugin
    p.dispatch('start', {'input_topic': '/policy/cmd'})
    submit(p, command(p, [.2, 0, 0, 0, 0, .8]))
    info = p.dispatch('info', {})
    assert info['dry_run_commands'] == 1
    assert servo.native.calls == []


@pytest.mark.parametrize('confirm', [None, True])
def test_selecting_live_mode_in_a_dry_run_stream_waits_for_explicit_resume(servo, confirm):
    p = servo.plugin
    assert p.dispatch('start', {'input_topic': '/policy/cmd'})['state'] == 'ready'
    args = {'dry_run': False}
    if confirm is not None:
        args['confirm'] = confirm
    assert p.dispatch('config', args)['ok']
    info = p.dispatch('info', {})
    assert info['state'] == 'paused' and info['dry_run'] is False
    submit(p, command(p, [.1, 0, 0, 0, 0, 0]))
    assert servo.native.calls == []
    assert servo.native.transport_checks == 0
    assert p.dispatch('resume', {})['state'] == 'running'
    assert not any(servo.native.calls[0][2].values())
    assert [call[2] for call in servo.native.calls[1:]] == [{'Mode': 1}, {'GaitParam': 0x3002}]
    submit(p, command(p, [.1, 0, 0, 0, 0, 0]))
    assert servo.native.calls[-1][2]['X'] == pytest.approx(.03)
    assert p.dispatch('info', {})['dry_run'] is False


@pytest.mark.parametrize('nested', [False, True])
def test_canvas_saved_no_then_start_uses_live_mode_without_hidden_confirm(servo, nested):
    p = servo.plugin
    # Core restores instance config before start, without a confirm argument.
    saved = {'dry_run': False, 'rotate_only': False, 'speed_preset': 'slow',
             'min_vx': 0, 'linear_acceleration': .3, 'angular_acceleration': 2,
             'wz_limit': 1}
    body = {'config': saved} if nested else saved
    result = p.dispatch('config', {**body, 'instance_id': 'card-test'})
    assert result['ok'] and result['dry_run'] is False
    assert servo.native.calls == []
    assert p.dispatch('info', {})['state'] == 'idle'
    for _ in range(2):
        assert p.dispatch('start', {'input_topic': '/policy/cmd'})['state'] == 'ready'
        assert p.dispatch('info', {})['vx_limit'] == .3
        assert p.dispatch('info', {})['dry_run'] is False
        submit(p, command(p, [.1, 0, 0, 0, 0, 0]))
        assert servo.native.calls[-1][2]['X'] == pytest.approx(.03)
        p.stop()


def test_static_live_default_or_instance_id_alone_does_not_confirm_motion(servo):
    p = servo.module.S10LocoServoPlugin(servo.native, ros2=object(), config={'dry_run': False})
    try:
        result = p.dispatch('start', {'input_topic': '/policy/cmd', 'instance_id': 'card-test'})
        assert result['code'] == 'CONFIRM_REQUIRED'
        assert servo.native.calls == []
    finally:
        p.stop()


def test_explicit_live_start_uses_the_same_selection_as_canvas_no(servo):
    p = servo.plugin
    assert p.dispatch('start', {'input_topic': '/policy/cmd', 'dry_run': False})['state'] == 'ready'
    assert [call[2] for call in servo.native.calls] == [{'Mode': 1}, {'GaitParam': 0x3002}]
    submit(p, command(p, [.1, 0, 0, 0, 0, 0]))
    assert servo.native.calls[-1][2]['X'] == pytest.approx(.03)
    assert p.dispatch('info', {})['dry_run'] is False


@pytest.mark.parametrize('args,permission,code', [
    ({'confirm': False}, '1', 'CONFIRM_REQUIRED'),
    ({}, '0', 'MOTION_DISABLED'), ({}, 'true', 'INVALID_MOTION_PERMISSION'),
])
def test_pending_live_resume_rechecks_selection_and_deployment_permission(
        servo, monkeypatch, args, permission, code):
    p = servo.plugin
    p.dispatch('start', {'input_topic': '/policy/cmd'})
    assert p.dispatch('config', {'dry_run': False})['ok']
    monkeypatch.setenv('S10_MOTION_ENABLED', permission)
    result = p.dispatch('resume', args)
    assert result['code'] == code and result['state'] == 'error'
    assert p.dispatch('info', {})['state'] == 'paused'
    before = len(servo.native.calls)
    submit(p, command(p, [.1, 0, 0, 0, 0, 0]))
    assert len(servo.native.calls) == before
    assert all(call[1] == 0x00110002 and not any(call[2].values())
               for call in servo.native.calls)
    assert servo.native.transport_checks == 0


def test_failed_live_resume_stays_paused_and_does_not_admit_velocity(servo, monkeypatch):
    p = servo.plugin
    p.dispatch('start', {'input_topic': '/policy/cmd'})
    assert p.dispatch('config', {'dry_run': False})['ok']
    send = servo.native.send
    monkeypatch.setattr(servo.native, 'send', lambda *args: {'ErrorCode': 7})
    try:
        assert p.dispatch('resume', {})['state'] == 'error'
        assert p.dispatch('info', {})['state'] == 'paused'
        submit(p, command(p, [.1, 0, 0, 0, 0, 0]))
        assert p.dispatch('info', {})['applied'] == 0
    finally:
        monkeypatch.setattr(servo.native, 'send', send)


def test_resume_requires_acknowledged_zero_before_native_mode_setup(servo, monkeypatch):
    p = servo.plugin
    p.dispatch('start', {'input_topic': '/policy/cmd'})
    assert p.dispatch('config', {'dry_run': False})['ok']
    send, attempts = servo.native.send, []
    def rejected(*args):
        attempts.append(args)
        return {'ErrorCode': 7}
    monkeypatch.setattr(servo.native, 'send', rejected)
    try:
        assert p.dispatch('resume', {})['state'] == 'error'
        info = p.dispatch('info', {})
        assert info['state'] == 'paused' and info['stop_pending']
        assert servo.native.transport_checks == 0
        assert attempts and all(call[1] == 0x00110002 and not any(call[2].values())
                                for call in attempts)
    finally:
        monkeypatch.setattr(servo.native, 'send', send)


@pytest.mark.parametrize('preset,limit', [('slow', .3), ('normal', .6), ('fast', 1.)])
@pytest.mark.parametrize('direction', [-1, 1])
def test_s10_speed_tiers_enforce_limits_without_amplifying_small_commands(servo, preset, limit, direction):
    p = servo.plugin
    assert p.dispatch('start', {'input_topic': '/policy/cmd', 'dry_run': False,
                               'speed_preset': preset, 'linear_acceleration': 20})['state'] == 'ready'
    submit(p, command(p, [direction * .1, 0, 0, 0, 0, 0]))
    assert servo.native.calls[-1][2]['X'] == pytest.approx(direction * .1)
    submit(p, command(p, [direction * limit, 0, 0, 0, 0, 0], seq=2))
    assert servo.native.calls[-1][2]['X'] == pytest.approx(direction * limit)
    before = len(servo.native.calls)
    submit(p, command(p, [direction * (limit + .01), 0, 0, 0, 0, 0], seq=3))
    assert p.dispatch('info', {})['last_command']['verdict'] == 'REJECTED'
    assert len(servo.native.calls) == before


@pytest.mark.parametrize('source,priority,seq,reason', [
    ('lower-priority', 1, 1, 'outranked'),
    ('controller', 50, 9, 'seq'),
    ('controller', 50, 10, 'seq'),
])
def test_live_config_preserves_source_arbitration_and_sequence_history(
        servo, monkeypatch, source, priority, seq, reason):
    monkeypatch.setattr(servo.module.time, 'monotonic', lambda: 100.)
    p = servo.plugin
    assert p.dispatch('start', {'input_topic': '/policy/cmd', 'dry_run': False,
                                'confirm': True})['state'] == 'ready'
    first = {**command(p, [.1, 0, 0, 0, 0, 0], seq=10),
             'source': 'controller', 'priority': 50}
    submit(p, first)
    counters = p._sink.stats()['counters']
    assert p.dispatch('config', {'speed_preset': 'slow', 'confirm': True})['ok']
    configured_counters = p._sink.stats()['counters']
    assert all(value == 0 for value in servo.native.calls[-1][2].values())
    count = len(servo.native.calls)
    submit(p, {**command(p, [.1, 0, 0, 0, 0, 0], seq=seq),
               'source': source, 'priority': priority})
    last = p.dispatch('info', {})['last_command']
    assert last['verdict'] == 'DROPPED' and reason in last['reason']
    assert configured_counters == counters
    assert len(servo.native.calls) == count
    submit(p, {**command(p, [.1, 0, 0, 0, 0, 0], seq=11),
               'source': 'controller', 'priority': 50})
    assert servo.native.calls[-1][2]['X'] == pytest.approx(.03)


def test_acceleration_begins_at_zero_and_zero_velocity_stops_immediately(servo):
    p = servo.plugin
    assert p.dispatch('start', {'input_topic': '/policy/cmd', 'dry_run': False, 'confirm': True})['state'] == 'ready'
    servo.native.calls.clear()
    submit(p, command(p, [.3, 0, 0, 0, 0, .9]))
    values = servo.native.calls[-1][2]
    assert values['X'] == pytest.approx(.03)
    assert values['Y'] == 0.
    assert values['Yaw'] == pytest.approx(.2)
    submit(p, command(p, [0] * 6, seq=2))
    assert all(value == 0 for value in servo.native.calls[-1][2].values())


def test_live_to_dry_run_stops_then_discards_preconfiguration_commands(servo):
    p = servo.plugin
    p.dispatch('start', {'input_topic': '/policy/cmd', 'dry_run': False, 'confirm': True})
    previous = command(p, [.2, 0, 0, 0, 0, .2])
    submit(p, previous)
    result = p.dispatch('config', {'config': {'dry_run': True}})
    assert result['ok'] and result['dry_run']
    assert all(value == 0 for value in servo.native.calls[-1][2].values())
    count = len(servo.native.calls)
    submit(p, command(p, [.2, 0, 0, 0, 0, .2], seq=2, stamp=p._barrier_ms))
    assert p.dispatch('info', {})['last_command']['verdict'] == 'DROPPED'
    submit(p, command(p, [.2, 0, 0, 0, 0, .2], seq=3))
    assert len(servo.native.calls) == count
    assert p.dispatch('info', {})['dry_run_commands'] == 1


@pytest.mark.parametrize('yaw', [-.1, .1])
def test_rotate_only_and_yaw_cap_match_the_advertised_limits(servo, yaw):
    p = servo.plugin
    assert p.dispatch('config', {'rotate_only': True, 'wz_limit': .1})['ok']
    limits = p.dispatch('info', {})['control_interface']['limits']
    assert [limits[key][0] for key in ('lower', 'upper', 'min_magnitude')] == [0, 0, 0]
    assert limits['lower'][5] == -.1
    assert limits['upper'][5] == .1
    p.dispatch('start', {'input_topic': '/policy/cmd', 'dry_run': False, 'confirm': True})
    submit(p, command(p, [.2, 0, 0, 0, 0, yaw]))
    assert servo.native.calls[-1][2] == {'X': 0., 'Y': 0., 'Z': 0.,
                                        'Roll': 0., 'Pitch': 0., 'Yaw': yaw}
    count = len(servo.native.calls)
    submit(p, command(p, [0, 0, 0, 0, 0, 9 * yaw], seq=2))
    assert p.dispatch('info', {})['last_command']['verdict'] == 'REJECTED'
    assert len(servo.native.calls) == count


def test_revoked_motion_permission_stops_and_disarms_an_active_stream(servo, monkeypatch):
    p = servo.plugin
    p.dispatch('start', {'input_topic': '/policy/cmd', 'dry_run': False, 'confirm': True})
    submit(p, command(p, [.2, 0, 0, 0, 0, 0]))
    monkeypatch.setenv('S10_MOTION_ENABLED', '0')
    submit(p, command(p, [.2, 0, 0, 0, 0, 0], seq=2))
    assert all(value == 0 for value in servo.native.calls[-1][2].values())
    assert not p._running and p._paused


def test_enabling_dry_run_does_not_hide_a_failed_native_stop(servo, monkeypatch):
    p = servo.plugin
    p.dispatch('start', {'input_topic': '/policy/cmd', 'dry_run': False, 'confirm': True})
    submit(p, command(p, [.2, 0, 0, 0, 0, 0]))
    send = servo.native.send
    monkeypatch.setattr(servo.native, 'send', lambda *args: {'ErrorCode': 7})
    result = p.dispatch('config', {'dry_run': True})
    try:
        assert result['ok'] is False
        assert p.dispatch('info', {})['dry_run'] is False
        assert p._paused
    finally:
        monkeypatch.setattr(servo.native, 'send', send)


def test_failed_stop_survives_disarm_and_blocks_dry_run_until_zero_is_acknowledged(servo, monkeypatch):
    p = servo.plugin
    p.dispatch('start', {'input_topic': '/policy/cmd', 'dry_run': False, 'confirm': True})
    submit(p, command(p, [.2, 0, 0, 0, 0, 0]))
    send, attempts = servo.native.send, []
    def reject_stop(*args):
        attempts.append(args)
        return {'ErrorCode': 7}
    monkeypatch.setattr(servo.native, 'send', reject_stop)
    monkeypatch.setenv('S10_MOTION_ENABLED', '0')
    submit(p, command(p, [.2, 0, 0, 0, 0, 0], seq=2))
    try:
        assert p._stop_pending and not p._running
        assert not p.dispatch('config', {'dry_run': True})['ok']
        assert p.dispatch('info', {})['dry_run'] is False
        before = len(attempts)
        p._tick()
        assert len(attempts) > before
        assert p._stop_pending
    finally:
        monkeypatch.setattr(servo.native, 'send', send)
    p._tick()
    assert not p._stop_pending
    assert all(value == 0 for value in servo.native.calls[-1][2].values())


def test_reader_keeps_retrying_zero_after_revocation_until_native_ack(servo, monkeypatch):
    p = servo.plugin
    p.dispatch('start', {'input_topic': '/policy/cmd', 'dry_run': False, 'confirm': True})
    submit(p, command(p, [.2, 0, 0, 0, 0, 0]))
    send, attempts = servo.native.send, []
    retried, allow_ack, acknowledged = threading.Event(), threading.Event(), threading.Event()
    def stop_reply(*args):
        attempts.append(args)
        assert all(value == 0 for value in args[2].values())
        if len(attempts) >= 2:
            retried.set()
        if allow_ack.is_set():
            reply = send(*args)
            acknowledged.set()
            return reply
        return {'ErrorCode': 7}
    monkeypatch.setattr(servo.native, 'send', stop_reply)
    monkeypatch.setenv('S10_MOTION_ENABLED', '0')
    try:
        submit(p, command(p, [.2, 0, 0, 0, 0, 0], seq=2))
        assert retried.wait(1), 'reader exited before retrying the failed stop'
        assert p.dispatch('info', {})['stop_pending']
        allow_ack.set()
        assert acknowledged.wait(1)
        assert not p.dispatch('info', {})['stop_pending']
        assert not p._running and p._paused
    finally:
        monkeypatch.setattr(servo.native, 'send', send)


@pytest.mark.parametrize('owner,action', [('loco', 'move'), ('navigation', 'goal'), ('navigation', 'localize')])
def test_explicit_chassis_handoff_waits_for_servo_zero(servo, monkeypatch, s10_device, owner, action):
    p, native = servo.plugin, servo.native
    motion = s10_device.S10MotionPlugin(native)
    navigation = s10_device.S10NavigationPlugin(native)
    p.motion = motion
    p.attach_navigation(navigation)
    target = motion if owner == 'loco' else navigation
    target.attach_servo(p)
    native.config = {}
    native.request = lambda *args: pytest.fail('navigation command dispatched during pending stop')
    monkeypatch.setattr(p, '_read_loop', lambda: None)
    assert p.dispatch('start', {'input_topic': '/test', 'dry_run': False})['state'] == 'ready'
    send = native.send
    monkeypatch.setattr(native, 'send', lambda *args: {'ErrorCode': 1})
    args = {'vx': .2, 'duration': 2} if owner == 'loco' else {'confirm': True, 'x': 1, 'y': 1, 'yaw_degrees': 0}
    for _ in range(2):
        result = target.dispatch(action, args)
        assert result.get('code') == 'STOP_UNCONFIRMED'
        assert p.dispatch('info', {})['stop_pending']
        assert not target.is_moving()
    monkeypatch.setattr(native, 'send', send)
    p._tick()
    assert not p.dispatch('info', {})['stop_pending']
    if owner == 'loco':
        assert target.dispatch(action, args)['state'] == 'streaming'
        assert native.calls[-1][2]['X'] == .2
        p._tick()
        assert native.calls[-1][2]['X'] == .2


def test_denied_resume_preserves_active_loco_command(servo, monkeypatch, s10_device):
    p, native = servo.plugin, servo.native
    motion = s10_device.S10MotionPlugin(native)
    p.motion = motion
    motion.attach_servo(p)
    monkeypatch.setattr(p, '_read_loop', lambda: None)
    p.dispatch('start', {'input_topic': '/test', 'dry_run': False})
    assert motion.dispatch('move', {'vx': .2, 'duration': 2})['state'] == 'streaming'
    before = list(native.calls)
    assert p.dispatch('resume', {})['state'] == 'error'
    assert p.dispatch('info', {})['state'] == 'paused'
    assert native.calls == before


def test_subscription_failure_never_enters_native_mode(servo, monkeypatch):
    def fail(*args):
        raise OSError('subscriber unavailable')
    monkeypatch.setattr(servo.module, 'CoreSubscriber', fail)
    assert servo.plugin.dispatch('start', {'input_topic': '/test', 'dry_run': False})['state'] == 'error'
    assert servo.plugin.dispatch('info', {})['state'] == 'idle'
    assert servo.native.calls == []


def _exit_before_subscription(*_args):
    pass


def test_core_subscriber_rejects_child_exit_before_ros_subscription(servo, monkeypatch):
    import domain_bridge
    monkeypatch.setattr(domain_bridge, '_run_subscriber', _exit_before_subscription)
    with pytest.raises(RuntimeError, match='subscription'):
        domain_bridge.CoreSubscriber('/tmp/profile.xml', '/test')


def test_local_reader_start_failure_closes_subscriber_without_chassis_setup(servo, monkeypatch):
    closed = []
    monkeypatch.setattr(servo.module, 'CoreSubscriber',
                        lambda *_args: SimpleNamespace(_process=SimpleNamespace(is_alive=lambda: True), stop=lambda: closed.append(True)))
    def failed_reader(_self):
        raise RuntimeError('reader thread unavailable')
    monkeypatch.setattr(threading.Thread, 'start', failed_reader)
    result = servo.plugin.dispatch('start', {'input_topic': '/test', 'dry_run': False})
    assert result['state'] == 'error'
    assert closed == [True]
    assert servo.native.calls == []


def test_resume_cannot_enter_while_explicit_move_is_claiming_chassis(servo, monkeypatch, s10_device):
    p, native = servo.plugin, servo.native
    motion = s10_device.S10MotionPlugin(native)
    motion.attach_servo(p)
    p.motion = motion
    monkeypatch.setattr(p, '_read_loop', lambda: None)
    p.dispatch('start', {'input_topic': '/test', 'dry_run': False})
    sending, release, resuming, resumed = [threading.Event() for _ in range(4)]
    send = native.send
    def during_move(*args):
        if args[2].get('X') == .2:
            sending.set()
            assert release.wait(2)
        return send(*args)
    monkeypatch.setattr(native, 'send', during_move)
    results = {}
    def move():
        results['move'] = motion.dispatch('move', {'vx': .2, 'duration': 2})
    def resume():
        resuming.set()
        results['resume'] = p.dispatch('resume', {})
        resumed.set()
    mover, contender = threading.Thread(target=move), threading.Thread(target=resume)
    mover.start()
    try:
        assert sending.wait(1)
        contender.start()
        assert resuming.wait(1)
        assert not resumed.wait(.05)
    finally:
        release.set()
        mover.join(2)
        if contender.ident is not None:
            contender.join(2)
    assert results['move']['state'] == 'streaming' and results['resume']['state'] == 'error'
    assert native.calls[-1][2]['X'] == .2


def test_resume_during_loco_gait_transition_preserves_chassis_owner(servo, monkeypatch, s10_device):
    p, native = servo.plugin, servo.native
    motion = s10_device.S10MotionPlugin(native)
    motion.attach_servo(p)
    p.motion = motion
    monkeypatch.setattr(motion, '_wait_transition', lambda _transition: None)
    monkeypatch.setattr(p, '_read_loop', lambda: None)
    p.dispatch('start', {'input_topic': '/test', 'dry_run': False})
    assert motion.dispatch('gait', {'gait': 'basic_flat', 'confirm': True})['state'] == 'accepted'
    before = list(native.calls)
    assert p.dispatch('resume', {})['state'] == 'error'
    assert native.calls == before


def test_core_subscriber_spawn_failure_preserves_cause(servo, monkeypatch):
    from multiprocessing.process import BaseProcess
    import domain_bridge
    def fail(_self):
        raise OSError('cannot spawn subscriber')
    monkeypatch.setattr(BaseProcess, 'start', fail)
    with pytest.raises(RuntimeError, match='cannot spawn subscriber'):
        domain_bridge.CoreSubscriber('/tmp/profile.xml', '/test')


@pytest.mark.parametrize('blocked_stage, stop_action', [
    ('subscriber', 'stop_move'), ('localize', 'stop_move'), ('transport', 'stop_move'),
    ('subscriber', 'pause'), ('subscriber', 'stop'),
])
def test_explicit_stop_preempts_slow_chassis_preparation(servo, monkeypatch, s10_device, blocked_stage, stop_action):
    p, native = servo.plugin, servo.native
    motion, navigation = s10_device.S10MotionPlugin(native), s10_device.S10NavigationPlugin(native)
    p.motion = motion
    p.attach_navigation(navigation)
    motion.attach_servo(p)
    navigation.attach_servo(p)
    entered, release, stopped = threading.Event(), threading.Event(), threading.Event()
    def block(*args):
        entered.set()
        assert release.wait(2)
        return {}
    closed = []
    if blocked_stage == 'localize':
        native.request = block
        motion.dispatch('move', {'vx': .2, 'duration': 2})
        monkeypatch.setattr(motion, '_acp_callback', lambda *args: None)
        operation = lambda: navigation.dispatch('localize', {'confirm': True, 'x': 1, 'y': 1, 'yaw_degrees': 0})
    elif blocked_stage == 'subscriber':
        def subscribe(*args):
            block()
            return SimpleNamespace(stop=lambda: closed.append(True))
        monkeypatch.setattr(servo.module, 'CoreSubscriber', subscribe)
        operation = lambda: p.dispatch('start', {'input_topic': '/test', 'dry_run': False})
    else:
        monkeypatch.setattr(p, '_read_loop', lambda: None)
        p.dispatch('start', {'input_topic': '/test'})
        p.dispatch('config', {'dry_run': False})
        native.ensure_plaintext_transport = block
        operation = lambda: p.dispatch('resume', {})
    results = {}
    def prepare():
        results['operation'] = operation()
    def stop():
        target = motion if stop_action == 'stop_move' else p
        results['stop'] = target.dispatch(stop_action, {})
        stopped.set()
    prepare_thread, stop_thread = threading.Thread(target=prepare), threading.Thread(target=stop)
    prepare_thread.start()
    try:
        assert entered.wait(1)
        stop_thread.start()
        assert stopped.wait(.3)
        if stop_action == 'stop_move':
            assert results['stop']['state'] == 'stopped'
            assert len(native.calls) >= 2
            assert all(not any(call[2].values()) for call in native.calls[-2:])
        else:
            assert results['stop']['state'] == 'idle'
        assert not motion.is_moving()
    finally:
        release.set()
        prepare_thread.join(2)
        if stop_thread.ident is not None:
            stop_thread.join(2)
    if blocked_stage != 'localize':
        assert results['operation']['state'] == 'error'
        assert all('Mode' not in call[2] and 'GaitParam' not in call[2] for call in native.calls)
        assert p.dispatch('info', {})['state'] in ('paused', 'idle')
    if blocked_stage == 'subscriber':
        assert closed == [True]


@pytest.mark.parametrize('action', ['start', 'resume'])
def test_subscriber_loss_during_transport_setup_cannot_arm(servo, monkeypatch, action):
    p, native = servo.plugin, servo.native
    alive = [True]
    subscriber = SimpleNamespace(_process=SimpleNamespace(is_alive=lambda: alive[0]), stop=lambda: None)
    monkeypatch.setattr(servo.module, 'CoreSubscriber', lambda *args: subscriber)
    monkeypatch.setattr(p, '_read_loop', lambda: None)
    args = {'input_topic': '/test', 'dry_run': False}
    if action == 'resume':
        p.dispatch('start', {'input_topic': '/test'})
        p.dispatch('config', {'dry_run': False})
        args = {}
    def lose_subscriber():
        alive[0] = False
        if action == 'resume':
            p._disarm()
    native.ensure_plaintext_transport = lose_subscriber
    assert p.dispatch(action, args)['state'] == 'error'
    assert not p._running
    assert all('Mode' not in call[2] and 'GaitParam' not in call[2] for call in native.calls)


def test_zero_duration_move_can_still_send_stop_while_servo_stop_is_pending(servo, monkeypatch, s10_device):
    p, native = servo.plugin, servo.native
    motion = s10_device.S10MotionPlugin(native)
    motion.attach_servo(p)
    p.motion = motion
    monkeypatch.setattr(p, '_read_loop', lambda: None)
    p.dispatch('start', {'input_topic': '/test', 'dry_run': False})
    sent = []
    def reject_first_stop(*args):
        sent.append(args)
        return {'ErrorCode': int(len(sent) == 1)}
    native.send = reject_first_stop
    result = motion.dispatch('move', {'duration': 0})
    assert result['state'] == 'stopped'
    assert [call[1] for call in sent] == [0x00110002, 0x00100002, 0x00110002]
    assert all(not any(call[2].values()) for call in sent)


def test_reader_starting_after_disarm_retries_outstanding_zero(servo, monkeypatch):
    p, native = servo.plugin, servo.native
    with p._lock:
        assert p.dispatch('start', {'input_topic': '/test', 'dry_run': False})['state'] == 'ready'
        send = native.send
        monkeypatch.setattr(native, 'send', lambda *_args: {'ErrorCode': 1})
        p._disarm()
        assert not p._running and p._stop_pending
        monkeypatch.setattr(native, 'send', send)
    p._reader.join(1)
    assert not p._stop_pending
    assert native.calls[-1][2]['X'] == 0


@pytest.mark.parametrize("wrong", ["mode", "gait", "stale"])
def test_new_navigation_feedback_required_before_servo_admission(servo, monkeypatch, wrong):
    p, native = servo.plugin, servo.native
    monkeypatch.setattr(p, "PREPARE_TIMEOUT", .06, raising=False)
    if wrong == "stale":
        native.report_navigation(1, 0x3002)
    def refuse_target(items):
        if wrong == "stale":
            return
        mode = 0 if wrong == "mode" else items.get("Mode", 1)
        gait = 0x1001 if wrong == "gait" else items.get("GaitParam", 0x1001)
        native.report_navigation(mode, gait)
    monkeypatch.setattr(native, "echo_navigation", refuse_target)
    assert p.dispatch("start", {"dry_run": False, "input_topic": "/cmd"})["state"] == "error"
    submit(p, command(p, [.1, 0, 0, 0, 0, 0]))
    assert not any(call[2].get("X") for call in native.calls)


def test_partial_gait_failure_restores_known_mode_before_handoff(servo, monkeypatch, s10_device):
    p, native = servo.plugin, servo.native
    motion = s10_device.S10MotionPlugin(native)
    motion.attach_servo(p)
    send = native.send
    def reject_navigation_gait(msg, cmd, items):
        if items.get("GaitParam") == 0x3002:
            return {"ErrorCode": 7}
        return send(msg, cmd, items)
    monkeypatch.setattr(native, "send", reject_navigation_gait)
    assert p.dispatch("start", {"dry_run": False, "input_topic": "/cmd"})["state"] == "error"
    basic = native.reports["1048676:15728640"]["PatrolDevice"]["Items"]["BasicStatus"]
    assert basic["ControlUsageMode"] == 0 and basic["Gait"] == 0x1001
    assert not p.dispatch("info", {})["restore_pending"]
    assert motion.dispatch("manual_control", {"x": .07})["state"] == "streaming"
    assert native.calls[-1][2]["X"] == .07


def test_incomplete_rollback_blocks_takeover_until_reprepared_but_stop_is_immediate(servo, monkeypatch, s10_device):
    p, native = servo.plugin, servo.native
    motion = s10_device.S10MotionPlugin(native)
    motion.attach_servo(p)
    send = native.send
    def reject_gait_and_handback(msg, cmd, items):
        if items.get("Mode") == 0 or items.get("GaitParam") == 0x3002:
            return {"ErrorCode": 7}
        return send(msg, cmd, items)
    monkeypatch.setattr(native, "send", reject_gait_and_handback)
    assert p.dispatch("start", {"dry_run": False, "input_topic": "/cmd"})["state"] == "error"
    assert p.dispatch("info", {})["restore_pending"]
    for action in ("stop", "pause", "resume"):
        assert p.dispatch(action, {})["state"] == "recovery_required"
    assert motion.dispatch("manual_control", {"x": .07})["state"] == "error"
    assert motion.dispatch("stop_move", {})["state"] == "stopped"
    assert all(not any(call[2].values()) for call in native.calls[-2:])
    monkeypatch.setattr(native, "send", send)
    assert p.dispatch("start", {"dry_run": False, "input_topic": "/cmd"})["state"] == "ready"
    assert not p.dispatch("info", {})["restore_pending"]


def test_stop_preempts_feedback_wait_and_prevents_late_admission(servo, monkeypatch):
    p, native = servo.plugin, servo.native
    requested = threading.Event()
    echo = native.echo_navigation
    def hold_gait(items):
        if items.get("GaitParam") == 0x3002:
            requested.set()
        else:
            echo(items)
    monkeypatch.setattr(native, "echo_navigation", hold_gait)
    result = {}
    start = threading.Thread(target=lambda: result.update(p.dispatch("start", {"dry_run": False, "input_topic": "/cmd"})))
    start.start()
    assert requested.wait(1)
    begin = time.monotonic()
    p.dispatch("stop", {})
    assert time.monotonic() - begin < .4
    start.join(1)
    assert result["state"] == "error"
    assert not p._running


def test_dds_only_gait_confirmation_without_tcp_mode_on_start_and_resume(servo, s10_device):
    native = servo.native
    native.snapshot = lambda: {"reports": {}}
    nodes = SimpleNamespace(_motion_lock=threading.Lock(), motion_received_at=time.monotonic(),
                            gait_state=0x1001, motion_state=17)
    motion = s10_device.S10MotionPlugin(native, nodes)
    p = servo.module.S10LocoServoPlugin(native, ros2=object(), motion=motion)
    def deliver_dds_gait(items):
        if "GaitParam" in items:
            with nodes._motion_lock:
                nodes.gait_state = items["GaitParam"]
                nodes.motion_received_at = time.monotonic()
    native.echo_navigation = deliver_dds_gait
    try:
        assert p.dispatch("start", {"dry_run": False, "input_topic": "/cmd"})["state"] == "ready"
        assert p.dispatch("pause", {})["state"] == "paused"
        assert p.dispatch("resume", {})["state"] == "running"
        submit(p, command(p, [.02, 0, 0, 0, 0, 0]))
        assert native.calls[-1][2]["X"] == .02
    finally:
        p.stop()


def test_concurrent_start_and_pause_do_not_orphan_pending_subscription(servo, monkeypatch):
    p, native = servo.plugin, servo.native
    requested = threading.Event()
    closed = []
    stream = SimpleNamespace(_process=SimpleNamespace(is_alive=lambda: True), stop=lambda: closed.append(True))
    monkeypatch.setattr(servo.module, "CoreSubscriber", lambda *args: stream)
    echo = native.echo_navigation
    def hold_gait(items):
        if items.get("GaitParam") == 0x3002:
            requested.set()
        else:
            echo(items)
    monkeypatch.setattr(native, "echo_navigation", hold_gait)
    args = {"dry_run": False, "input_topic": "/cmd"}
    result = {}
    thread = threading.Thread(target=lambda: result.update(p.dispatch("start", args)))
    thread.start()
    assert requested.wait(1)
    assert p.dispatch("start", args)["state"] == "error"
    assert not closed
    p.dispatch("pause", {})
    thread.join(1)
    assert result["state"] == "error"
    assert closed == [True]
    assert p._subscriber is None


def test_mode_report_first_seen_after_write_can_veto_matching_gait(servo, monkeypatch):
    p, native = servo.plugin, servo.native
    native.report_navigation(None, 0x1001)
    native.echo_navigation = lambda items: native.report_navigation(0, items.get("GaitParam", 0x1001))
    monkeypatch.setattr(p, "PREPARE_TIMEOUT", .06)
    assert p.dispatch("start", {"dry_run": False, "input_topic": "/cmd"})["state"] == "error"
    assert p.dispatch("info", {})["restore_pending"] == ["ControlUsageMode"]
    assert not any(call[2].get("X") for call in native.calls)


def test_s10_settings_can_use_basic_status_when_motion_dds_is_silent(servo, s10_device):
    native = servo.native
    nodes = SimpleNamespace(_motion_lock=threading.Lock(), gait_state=None, motion_received_at=None)
    settings = s10_device.S10MotionPlugin(native, nodes).settings
    native.report_navigation(1, "0x3002")
    assert settings.reported("Gait") == (0x3002, native.report_time)


def test_manual_gait_handoff_ignores_older_tcp_report_after_dds_loss(servo, s10_device, monkeypatch):
    native = servo.native
    native.report_navigation(0, 0x1001)
    nodes = SimpleNamespace(_motion_lock=threading.Lock(), motion_received_at=time.monotonic(),
                            gait_state=0x3002)
    motion = s10_device.S10MotionPlugin(native, nodes)
    terminals = []
    motion._acp_callback = lambda _id, status, result: terminals.append(status)
    monkeypatch.setattr(native, "echo_navigation", lambda items: None)
    try:
        assert motion.dispatch("gait", {"gait": "basic_flat", "confirm": True})["state"] == "accepted"
        nodes.motion_received_at = None
        time.sleep(.15)
        assert terminals == []
        native.report_navigation(0, 0x1001)
        deadline = time.monotonic() + 1
        while not terminals and time.monotonic() < deadline:
            time.sleep(.01)
        assert terminals == ["completed"]
    finally:
        motion.stop()


def test_prone_canvas_starts_then_waits_for_new_navi_goal(servo, monkeypatch):
    p, native = servo.plugin, servo.native
    topic = "/actucore/navi/cmd"
    posture, owner = ["未站立"], [False]
    p.motion = SimpleNamespace(standing_problem=lambda: posture[0], is_moving=lambda: owner[0])
    target, calls = [""], []
    def navi(action):
        calls.append(action)
        if action == "stop_navigation":
            target[0] = ""
            return {"state": "running"}
        return {"state": "running", "topic": topic, "target": target[0]}
    monkeypatch.setattr(p, "_call_navi", navi)
    start = p.dispatch("start", {"input_topic": topic, "dry_run": False})
    assert start["state"] == "ready" and start["input"] == topic and "起身" in start["message"]
    def speed(seq):
        submit(p, {**command(p, [.2, 0, 0, 0, 0, 0], seq), "source": "mcp__actucore__navi"})
    target[0] = "person"
    speed(1)
    assert not p.pause_for_explicit_command("stand_up")
    owner[0], posture[0] = True, ""
    p.check_navigation_ready()
    assert not calls and not native.calls
    owner[0] = False
    p.check_navigation_ready()
    assert calls == ["info", "stop_navigation"]
    assert p.dispatch("info", {})["message"] == "已站立，等待新导航"
    speed(2)
    p.check_navigation_ready()
    assert not native.calls and not native.transport_checks
    target[0] = "person"
    p.check_navigation_ready()
    assert native.transport_checks == 1 and p._applied == 0
    stale = command(p, [.2, 0, 0, 0, 0, 0], seq=2, stamp=p._barrier_ms)
    submit(p, {**stale, "source": "mcp__actucore__navi"})
    submit(p, command(p, [.2, 0, 0, 0, 0, 0], seq=3))
    assert p._applied == 0
    speed(3)
    assert p._applied == 1


def test_explicit_pause_survives_stand_and_resume_discards_previous_goal(servo, monkeypatch):
    p, native = servo.plugin, servo.native
    standing = [False]
    p.motion = SimpleNamespace(standing_problem=lambda: "" if standing[0] else "prone",
                               is_moving=lambda: False)
    target, cancelled = ["person"], []
    def navi(action):
        if action == "stop_navigation":
            cancelled.append(target[0])
            target[0] = ""
        return {"topic": p.NAVI_TOPIC, "target": target[0], "state": "running"}
    monkeypatch.setattr(p, "_call_navi", navi)
    p.dispatch("start", {"input_topic": p.NAVI_TOPIC, "dry_run": False})
    p.dispatch("pause", {})
    p.pause_for_explicit_command("stand_up")
    standing[0] = True
    p.check_navigation_ready(baseline_only=True)
    assert p.dispatch("info", {})["state"] == "paused"
    assert not cancelled and not native.calls
    assert p.dispatch("resume", {})["message"] == "已站立，等待新导航"
    assert cancelled == ["person"] and not native.calls
    target[0] = "person"
    p.check_navigation_ready()
    assert [next(iter(call[2])) for call in native.calls] == ["Mode", "GaitParam"]


def test_goal_requires_bound_navi_and_current_posture_through_preparation(servo, monkeypatch):
    p, native = servo.plugin, servo.native
    problem = [""]
    p.motion = SimpleNamespace(standing_problem=lambda: problem[0], is_moving=lambda: False)
    reply, calls = [{}], []
    def navi(action):
        calls.append(action)
        return reply[0]
    monkeypatch.setattr(p, "_call_navi", navi)
    p.dispatch("start", {"input_topic": p.NAVI_TOPIC, "dry_run": False})
    for bad in ({"topic": "/unrelated", "state": "running", "target": "person"},
                {"topic": p.NAVI_TOPIC, "state": "running"}):
        reply[0] = bad
        p.check_navigation_ready()
    assert set(calls) == {"info"} and not native.calls
    reply[0] = {"topic": p.NAVI_TOPIC, "state": "running", "target": ""}
    p.check_navigation_ready()
    reply[0]["target"] = "person"
    # Feedback goes stale during the slow transport check, before any native write.
    monkeypatch.setattr(native, "ensure_plaintext_transport", lambda: problem.__setitem__(0, "stale"))
    p.check_navigation_ready()
    submit(p, {**command(p, [.1, 0, 0, 0, 0, 0]), "source": "mcp__actucore__navi"})
    assert not p._applied and not native.calls


def test_late_goal_status_cannot_arm_stopped_or_restarted_servo(servo, monkeypatch):
    p, native = servo.plugin, servo.native
    posture = [""]
    p.motion = SimpleNamespace(standing_problem=lambda: posture[0], is_moving=lambda: False)
    target = [""]
    reading, release = threading.Event(), threading.Event()
    def navi(action):
        assert action == "info"
        if target[0]:
            reading.set()
            assert release.wait(2)
        return {"topic": p.NAVI_TOPIC, "state": "running", "target": target[0]}
    monkeypatch.setattr(p, "_call_navi", navi)
    args = {"input_topic": p.NAVI_TOPIC, "dry_run": False}
    p.dispatch("start", args)
    target[0] = "person"
    thread = threading.Thread(target=p.check_navigation_ready)
    thread.start()
    try:
        assert reading.wait(1)
        assert p.dispatch("stop", {})["state"] == "idle"
        posture[0] = "prone"
    finally:
        release.set()
        thread.join(2)
    assert not thread.is_alive()
    assert p.dispatch("start", args)["state"] == "ready"
    assert not native.transport_checks and not native.calls


def test_stand_completion_on_custom_navi_topic_clears_old_target_before_new_click(servo, s10_device, monkeypatch):
    p, native = servo.plugin, servo.native
    motion = s10_device.S10MotionPlugin(native)
    motion.attach_servo(p)
    p.motion = motion
    native.reports["1048676:15728640"]["PatrolDevice"]["Items"]["BasicStatus"]["MotionState"] = 4
    topic, target, outcomes = "/custom/person/cmd", ["person"], []
    def navi(action):
        if action == "stop_navigation":
            target[0] = ""
        return {"topic": topic, "target": target[0], "state": "running"}
    monkeypatch.setattr(p, "_call_navi", navi)
    def on_completion(action_id, status, result):
        outcomes.append((status, target[0], list(native.calls)))
        target[0] = "person"
    motion._acp_callback = on_completion
    assert p.dispatch("start", {"input_topic": topic, "dry_run": False})["state"] == "ready"
    assert not native.calls
    assert motion.dispatch("stand_up", {})["state"] == "accepted"
    native.report_navigation(0, 0x1001)  # A new MotionState=17 report.
    deadline = time.monotonic() + 1
    while not outcomes and time.monotonic() < deadline:
        time.sleep(.01)
    assert len(outcomes) == 1
    status, old_target, calls = outcomes[0]
    assert status == "completed" and old_target == ""
    assert [c[2] for c in calls] == [{"MotionParam": 1}]
    p.check_navigation_ready()
    assert [next(iter(c[2])) for c in native.calls] == ["MotionParam", "Mode", "GaitParam"]
