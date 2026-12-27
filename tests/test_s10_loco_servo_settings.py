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
    stamp = plugin._barrier_ms + 1 if stamp is None else stamp
    return {'schema': 'motus.control/1', 'mode': 'twist', 'dof': 6,
            'source': 'test-policy', 'seq': seq, 'priority': 1,
            'stamp_ms': stamp, 'obs_stamp_ms': stamp,
            'ttl_ms': 500, 'values': list(values)}


def submit(plugin, payload):
    received_ns = time.monotonic_ns()
    with plugin._lock:
        plugin._receive(json.dumps(payload), received_ns)


def start_posture_stream(servo, monkeypatch, *, dry_run=False):
    """Drive the real card entry point with a fake transport and deterministic ticks."""
    from common.vendor_runtime import DriverBundle

    p = servo.plugin
    clock = SimpleNamespace(wall=10_000, mono=1000, posture=None)
    monkeypatch.setattr(p, "_read_loop", lambda: None)
    monkeypatch.setattr(p, "_wall_ms", lambda: clock.wall)
    monkeypatch.setattr(p, "_monotonic_ms", lambda: clock.mono)
    bundle = DriverBundle([p])
    assert bundle.dispatch("loco_servo", {"action": "start", "input_topic": "/nav/cmd",
                                          "dry_run": dry_run})["state"] == "ready"
    clock.wall += 1
    p.motion = SimpleNamespace(standing_problem=lambda: clock.posture, is_moving=lambda: False)
    servo.native.calls.clear()
    return clock, lambda: bundle.dispatch("loco_servo", {"action": "info"})


@pytest.mark.parametrize("dry_run", [False, True])
def test_posture_refusal_does_not_activate_watchdog_or_book_a_send(servo, monkeypatch, dry_run):
    clock, info = start_posture_stream(servo, monkeypatch, dry_run=dry_run)
    p = servo.plugin
    clock.posture = "机器人当前 MotionState=4"
    submit(p, command(p, [.6, 0, 0, 0, 0, .6], seq=7))
    result = info()
    assert result["refused"] == 1 and result["applied"] == result["dry_run_commands"] == 0
    assert len(servo.native.calls) == (0 if dry_run else 1)
    assert all(not any(call[2].values()) for call in servo.native.calls)
    assert not p._sink.stats()["active"] and not p._sink.stats()["counters"]
    assert result["last_command"] == {
        "source": "test-policy", "seq": 7, "verdict": "REFUSED", "reason": clock.posture,
        "output": [0.] * 6, "dry_run": dry_run,
    }
    clock.mono += 1000
    p._tick()
    assert not p._sink.stats()["watchdog_strikes"]
    assert len(servo.native.calls) == (0 if dry_run else 1)


def test_posture_refusal_preserves_prior_lease_and_watchdog(servo, monkeypatch):
    clock, info = start_posture_stream(servo, monkeypatch)
    p = servo.plugin
    request = [.6, 0, 0, 0, 0, .6]
    submit(p, {**command(p, request, seq=1), "ttl_ms": 200})
    assert servo.native.calls[-1][2]["X"] == pytest.approx(.03)
    clock.mono += 100
    clock.wall += 100
    clock.posture = "站立状态不可用"
    submit(p, command(p, request, seq=2, stamp=clock.wall))
    assert len(servo.native.calls) == 2 and not any(servo.native.calls[-1][2].values())
    assert info()["last_command"]["verdict"] == "REFUSED"
    # A backwards wall clock must not defer the previous monotonic deadline.
    clock.wall -= 500
    clock.mono = 1199
    p._tick()
    assert len(servo.native.calls) == 2
    clock.mono = 1200
    p._tick()
    assert len(servo.native.calls) == 3 and not any(servo.native.calls[-1][2].values())
    assert p._sink.stats()["holding"] and not p._sink.stats()["watchdog_strikes"]
    clock.mono = 2000
    p._tick()
    assert p._sink.stats()["watchdog_strikes"] == 1
    assert len(servo.native.calls) == 4 and not any(servo.native.calls[-1][2].values())
    assert info()["applied"] == info()["refused"] == 1


def test_posture_recovery_slews_from_confirmed_zero_and_rejects_replay(servo, monkeypatch):
    clock, info = start_posture_stream(servo, monkeypatch)
    p = servo.plugin
    request = [.6, 0, 0, 0, 0, .6]
    for seq in range(1, 21):
        submit(p, command(p, request, seq=seq))
    assert servo.native.calls[-1][2]["X"] == pytest.approx(.6)
    clock.posture = "姿态异常"
    blocked = command(p, request, seq=21)
    submit(p, blocked)
    assert len(servo.native.calls) == 21 and not any(servo.native.calls[-1][2].values())
    clock.posture = None
    submit(p, blocked)
    assert info()["last_command"]["verdict"] == "DROPPED"
    assert len(servo.native.calls) == 21
    submit(p, command(p, request, seq=22))
    packet = servo.native.calls[-1][2]
    assert (packet["X"], packet["Yaw"]) == pytest.approx((.03, .2))
    assert info()["last_command"]["seq"] == 22
    assert info()["applied"] == 21 and info()["refused"] == 1
    counters = p._sink.stats()["counters"]
    assert counters.get("applied", 0) + counters.get("clamped", 0) == 21


def test_posture_failed_stop_stays_pending_until_confirmed_and_resumed(servo, monkeypatch):
    clock, info = start_posture_stream(servo, monkeypatch)
    p = servo.plugin
    request = [.6, 0, 0, 0, 0, .6]
    submit(p, command(p, request))
    counters = p._sink.stats()["counters"]
    clock.posture = "姿态异常"

    def disabled(*args):
        servo.native.calls.append(args)
        return {"state": "disabled"}

    with monkeypatch.context() as mp:
        mp.setattr(servo.native, "send", disabled)
        submit(p, command(p, request, seq=2))
        status = info()
        assert status["state"] == "paused" and status["stop_pending"] and "disabled" in status["stop_error"]
        assert status["last_command"]["verdict"] == "REFUSED" and status["last_command"]["seq"] == 2
        assert status["last_command"]["output"][0] == pytest.approx(.03)
        assert not any(servo.native.calls[-1][2].values())
        clock.posture = None
        submit(p, command(p, request, seq=3))
        assert len(servo.native.calls) == 2
    p._tick()
    assert not info()["stop_pending"] and info()["state"] == "paused"
    assert len(servo.native.calls) == 3 and not any(servo.native.calls[-1][2].values())
    assert p._sink.stats()["counters"] == counters
    assert p.dispatch("resume", {})["state"] == "running"
    clock.wall += 1
    submit(p, command(p, request, seq=4, stamp=clock.wall))
    assert servo.native.calls[-1][2]["X"] == pytest.approx(.03)


def test_unchecked_transport_only_receives_zero_when_velocity_guard_is_missing(servo, monkeypatch):
    clock, info = start_posture_stream(servo, monkeypatch)
    p = servo.plugin
    submit(p, command(p, [.3, 0, 0, 0, 0, .1]))
    assert servo.native.calls[-1][2]["X"] == pytest.approx(.03)
    initial = p._sink.stats()["counters"]
    # A transport with send() but no checked write cannot carry motion.
    monkeypatch.setattr(p, "native", SimpleNamespace(send=servo.native.send))
    clock.wall += 5
    clock.mono += 5
    submit(p, command(p, [.3, 0, 0, 0, 0, .1], seq=2, stamp=clock.wall))
    assert len(servo.native.calls) == 2 and not any(servo.native.calls[-1][2].values())
    last = info()["last_command"]
    assert last["verdict"] == "REFUSED" and "send_checked" in last["reason"]
    assert last["seq"] == 2 and last["source"] == "test-policy"
    assert info()["applied"] == info()["refused"] == 1
    assert p._sink.stats()["counters"] == initial
    submit(p, command(p, [0.] * 6, seq=3, stamp=clock.wall))
    assert info()["last_command"]["verdict"] == "APPLIED"
    assert len(servo.native.calls) == 3 and not any(servo.native.calls[-1][2].values())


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
    assert descriptor['footprint'] == {'half_width': 0.25, 'half_length': 0.31, 'source': 'estimate'}


def test_servo_watchdog_fires_at_1000_ms_without_admitting_stale_commands(servo, monkeypatch):
    p = servo.plugin
    monkeypatch.setattr(p, '_read_loop', lambda: None)
    started = p.dispatch('start', {'input_topic': '/policy/cmd', 'dry_run': False})
    assert started['state'] == 'ready'
    stamp = p._barrier_ms + 1
    elapsed_ms = [0]
    monkeypatch.setattr(p, '_monotonic_ms', lambda: 1000 + elapsed_ms[0])
    monkeypatch.setattr(p, '_wall_ms', lambda: stamp + elapsed_ms[0])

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
    # This test measures age at admission with no time spent applying the
    # command. The socket tests separately advance both clocks before send.
    monkeypatch.setattr(p, '_monotonic_ms', lambda: 1000)
    assert p.dispatch('start', {'input_topic': '/policy/cmd', 'dry_run': False})['state'] == 'ready'
    stamp = p._barrier_ms + 1
    monkeypatch.setattr(p, '_wall_ms', lambda: stamp)
    sent = len(servo.native.calls)

    submit(p, {**command(p, [.02, 0, 0, 0, 0, 0], stamp=stamp),
               'obs_stamp_ms': stamp - obs_age_ms})

    assert p.dispatch('info', {})['last_command']['verdict'] == verdict
    assert len(servo.native.calls) == sent + (verdict == 'APPLIED')


@pytest.mark.parametrize(('age_ms', 'verdict'), [(999, 'APPLIED'), (1000, 'DROPPED'), (1001, 'DROPPED')])
def test_servo_caps_command_ttl_at_1000_ms(servo, monkeypatch, age_ms, verdict):
    p = servo.plugin
    monkeypatch.setattr(p, '_read_loop', lambda: None)
    monkeypatch.setattr(p, '_monotonic_ms', lambda: 1000)
    assert p.dispatch('start', {'input_topic': '/policy/cmd', 'dry_run': False})['state'] == 'ready'
    stamp = p._barrier_ms + 1
    monkeypatch.setattr(p, '_wall_ms', lambda: stamp + age_ms)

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
    monkeypatch.setattr(p, '_monotonic_ms', lambda: 1000 + elapsed[0])
    monkeypatch.setattr(p, '_wall_ms', lambda: stamp + 70)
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
    inputs = tool['inputSchema']['properties']
    assert {'start', 'config'} <= set(inputs['action']['enum'])
    assert inputs['confirm']['type'] == 'boolean'
    assert 'min_vy' not in inputs and 'min_wz' in inputs
    assert tool['inputSchema']['x-action-params'] == {'pause': {'params': []}, 'info': {'params': []}}
    assert 'min_vy' not in props
    assert props['min_wz']['default'] == 0
    for key in ['speed_preset', 'dry_run', 'rotate_only', 'min_vx', 'min_wz',
                'linear_acceleration', 'angular_acceleration', 'wz_limit']:
        assert key in props
        assert 'default' not in tool['inputSchema']['properties'][key]


def test_resume_has_no_canvas_parameters(servo):
    schema = servo.plugin.get_tool()['inputSchema']
    assert 'resume' in schema['properties']['action']['enum']
    assert 'resume' not in schema['x-action-params']
    assert schema['required'] == ['action']
    assert servo.plugin.dispatch('start', {'input_topic': '/nav/cmd'})['state'] == 'ready'
    assert servo.plugin.dispatch('pause', {})['state'] == 'paused'
    assert servo.plugin.dispatch('resume', {})['state'] == 'running'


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
    sink, sent = p._sink, len(servo.native.calls)
    counters = sink.stats()["counters"]
    monkeypatch.setenv('S10_MOTION_ENABLED', '0')
    submit(p, command(p, [.2, 0, 0, 0, 0, 0], seq=2))
    assert all(value == 0 for value in servo.native.calls[-1][2].values())
    assert not p._running and p._paused
    assert len(servo.native.calls) == sent + 1 and sink.stats()["counters"] == counters
    status = p.dispatch("info", {})
    assert status["last_command"]["verdict"] == "REFUSED"
    assert "S10_MOTION_ENABLED" in status["last_command"]["reason"]
    assert status["applied"] == status["refused"] == 1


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
    motion._acp_callback = lambda action_id, status, result: terminals.append((action_id, status, result))
    monkeypatch.setattr(native, "echo_navigation", lambda items: None)
    try:
        accepted = motion.dispatch("gait", {"gait": "basic_flat", "confirm": True})
        assert accepted["state"] == "accepted" and accepted["action_id"].startswith("s10_gait_")
        nodes.motion_received_at = None
        time.sleep(.15)
        assert terminals == []
        native.report_navigation(0, 0x1001)
        deadline = time.monotonic() + 1
        while not terminals and time.monotonic() < deadline:
            time.sleep(.01)
        assert terminals == [(accepted["action_id"], "completed", {
            "state": "completed", "action": "gait", "observed": {"Gait": 0x1001}})]
    finally:
        motion.stop()


def test_live_start_defers_navigation_preparation_until_standing(servo, monkeypatch):
    standing = [False]
    servo.plugin.motion = SimpleNamespace(
        is_moving=lambda: False,
        standing_problem=lambda: None if standing[0] else "机器人当前处于趴下状态",
    )
    servo.plugin._chassis = servo.native_settings if hasattr(servo, "native_settings") else servo.plugin._chassis
    started = servo.plugin.dispatch("start", {
        "input_topic": "/actucore/navi/cmd", "dry_run": False, "confirm": True,
    })
    try:
        assert started["state"] == "ready"
        assert started["message"] == "已连接，等待起身"
        assert servo.native.calls == []
        assert servo.plugin.dispatch("info", {})["message"] == "已连接，等待起身"

        # Velocity packets arriving before stand-up must be ignored.
        submit(servo.plugin, command(servo.plugin, [0.2, 0, 0, 0, 0, 0]))
        assert servo.native.calls == []

        # Explicit loco.stand_up pauses active servo, but must not block deferred stand-up preparation.
        assert servo.plugin.pause_for_explicit_command("stand_up") is None
        assert not servo.plugin._paused

        # Once the robot stands up, navigation mode + gait preparation runs automatically.
        standing[0] = True
        deadline = time.monotonic() + 2.0
        while servo.plugin._awaiting_standup and time.monotonic() < deadline:
            time.sleep(.02)
        assert not servo.plugin._awaiting_standup
        assert any(call[0] == (0x10020001, 0x10020001) for call in servo.native.calls) or any(
            "Gait" in str(call) for call in servo.native.calls
        )
    finally:
        assert servo.plugin.dispatch("stop", {})["state"] == "idle"


@pytest.mark.parametrize("wiring", [
    {"input_topic": "/a", "input_topics": ["/a", "/b"]},
    {"input_topic": "/a", "input_topics": ["/b"]},
    {"input_topic": "/a", "input_topics": "not-a-list"},
    {"input_topic": 42},
])
def test_navi_bad_wiring_never_opens_a_subscriber_or_prepares_hardware(servo, monkeypatch, wiring):
    monkeypatch.setattr(servo.module, "CoreSubscriber", lambda *_: pytest.fail("unexpected subscription"))
    result = servo.plugin.dispatch("start", {**wiring, "dry_run": False})
    assert result["state"] == "error"
    assert not servo.native.calls and not servo.native.transport_checks
    assert servo.plugin.dispatch("info", {})["dry_run"] is True


def test_navi_single_list_reports_binding_and_preserves_axis_zero(servo):
    p = servo.plugin
    assert p.dispatch("start", {"input_topics": ["/nav/cmd"], "dry_run": False})["state"] == "ready"
    assert p.dispatch("info", {})["topic_in"] == [{"topic": "/nav/cmd", "format": "control/velocity"}]
    for seq in range(1, 5):
        submit(p, command(p, [.5, 0, 0, 0, 0, .7], seq=seq))
    submit(p, command(p, [0, 0, 0, 0, 0, .5], seq=5))
    output = servo.native.calls[-1][2]
    assert output["X"] == 0 and output["Yaw"] == pytest.approx(.5)
    submit(p, command(p, [0]*6, seq=6))
    assert not any(servo.native.calls[-1][2].values())


@pytest.mark.parametrize("change", [
    {"values": [.601, 0, 0, 0, 0, 0]},
    {"values": [-.601, 0, 0, 0, 0, 0]},
    {"values": [0, 0, 0, 0, 0, 1.01]},
    {"stamp_ms": 10**14}, {"obs_stamp_ms": 10**14},
    {"source": "mcp__actucore__navi", "obs_stamp_ms": None},
])
def test_navi_rejects_raw_limit_and_future_frames_before_slew(servo, change):
    p = servo.plugin
    assert p.dispatch("start", {"input_topic": "/nav/cmd", "dry_run": False})["state"] == "ready"
    count = len(servo.native.calls)
    submit(p, {**command(p, [.2, 0, 0, 0, 0, 0]), **change})
    assert p.dispatch("info", {})["last_command"]["verdict"] == "REJECTED"
    assert len(servo.native.calls) == count and p._applied == 0


def test_navi_disabled_transport_cannot_confirm_stop(servo, monkeypatch):
    p = servo.plugin
    assert p.dispatch("start", {"input_topic": "/nav/cmd", "dry_run": False})["state"] == "ready"
    submit(p, command(p, [.2, 0, 0, 0, 0, 0]))
    with monkeypatch.context() as mp:
        mp.setattr(servo.native, "send", lambda *_: {"state": "disabled"})
        assert p.dispatch("stop", {})["state"] == "error"
        assert p._stop_pending and p._paused
        assert p.dispatch("resume", {})["state"] == "error"
    assert p.dispatch("stop", {})["state"] == "idle"


def test_navi_reader_failure_must_disarm_and_stop(servo, monkeypatch):
    p = servo.plugin
    ready = threading.Event()
    class Subscriber:
        _process = SimpleNamespace(is_alive=lambda: True)
        def __init__(self, *_): pass
        def latest(self):
            if ready.wait(1):
                raise OSError("Core queue disconnected")
        def stop(self): pass
    monkeypatch.setattr(servo.module, "CoreSubscriber", Subscriber)
    assert p.dispatch("start", {"input_topic": "/nav/cmd", "dry_run": False})["state"] == "ready"
    submit(p, command(p, [.2, 0, 0, 0, 0, 0]))
    assert servo.native.calls[-1][2]["X"] > 0
    ready.set()
    p._reader.join(1)
    assert not p._running and p._paused
    assert not any(servo.native.calls[-1][2].values())
    assert "disconnected" in p._last["reason"]


def test_navi_retired_reader_cannot_submit_to_a_restarted_card(servo, monkeypatch):
    p = servo.plugin
    entered, release = threading.Event(), threading.Event()
    class Subscriber:
        _process = SimpleNamespace(is_alive=lambda: True)
        def __init__(self, _profile, topic):
            self.old = topic == "/old"
        def latest(self):
            if self.old:
                entered.set()
                release.wait(3)
                return json.dumps(command(p, [.2, 0, 0, 0, 0, 0]))
        def stop(self): pass
    monkeypatch.setattr(servo.module, "CoreSubscriber", Subscriber)
    assert p.dispatch("start", {"input_topic": "/old"})["state"] == "ready"
    reader = p._reader
    try:
        assert entered.wait(1)
        # Exercise the same gap as a slow reader when stop joins outside the chassis lock.
        result, detached = p._stop(join=False)
        assert result["state"] == "idle" and detached is reader
        assert p.dispatch("start", {"input_topic": "/new", "dry_run": False})["state"] == "ready"
        sent = len(servo.native.calls)
    finally:
        release.set()
        reader.join(.3)
    assert not reader.is_alive() and len(servo.native.calls) == sent
    assert p._applied == 0


@pytest.mark.parametrize("zero_ok", [True, False])
def test_navi_expired_motion_brakes_before_next_input(servo, monkeypatch, zero_ok):
    p = servo.plugin
    monkeypatch.setattr(p, "_read_loop", lambda: None)
    assert p.dispatch("start", {"input_topic": "/nav/cmd", "dry_run": False})["state"] == "ready"
    elapsed, stamp = [0], p._barrier_ms + 1
    monkeypatch.setattr(p, "_monotonic_ms", lambda: 1000 + elapsed[0])
    monkeypatch.setattr(p, "_wall_ms", lambda: stamp + elapsed[0])
    twist = [.5, 0, 0, 0, 0, .7]
    submit(p, {**command(p, twist, stamp=stamp), "ttl_ms": 200})
    count = len(servo.native.calls)
    elapsed[0] += 201
    send = servo.native.send
    def send_next(*args):
        result = send(*args)
        return {"state": "disabled"} if not zero_ok else result
    with monkeypatch.context() as mp:
        mp.setattr(servo.native, "send", send_next)
        submit(p, command(p, twist, seq=2, stamp=stamp + 201))
    assert not any(servo.native.calls[count][2].values())
    if zero_ok:
        assert servo.native.calls[count + 1][2]["X"] == pytest.approx(.03)
    else:
        assert p._paused and p._stop_pending and len(servo.native.calls) == count+1
        elapsed[0] += 100
        submit(p, command(p, twist, seq=3, stamp=stamp + elapsed[0]))
        assert p._paused and p._stop_pending and len(servo.native.calls) == count+1


@pytest.mark.parametrize("source", ["mcp__actucore__navi", "external-vision", "test-policy"])
@pytest.mark.parametrize("dry_run", [True, False])
def test_s10_missing_observation_cannot_be_hidden_by_renaming_policy(servo, source, dry_run):
    p = servo.plugin
    assert p.dispatch("start", {"input_topic": "/nav/cmd", "dry_run": dry_run})["state"] == "ready"
    count = len(servo.native.calls)
    msg = {**command(p, [.2, 0, 0, 0, 0, .1]), "source": source}
    msg.pop("obs_stamp_ms", None)
    submit(p, msg)
    assert p._last["verdict"] == "REJECTED" and "obs_stamp_ms" in p._last["reason"]
    assert len(servo.native.calls) == count and p._applied == 0
    submit(p, {**msg, "obs_stamp_ms": msg["stamp_ms"]})
    assert p._last["verdict"] == "CLAMPED" and p._applied == 1
    assert len(servo.native.calls) == count + (not dry_run)


@pytest.mark.parametrize("field", ["topic_in", "input_bindings"])
@pytest.mark.parametrize("declaration", [
    {"mode": "relative"}, {"dof": 3}, {"schema": "motus.control/2"},
    {"frame_id": "neck"}, {"units": {"angular": "degrees/s"}},
    {"control_interface": {"format": "control/head_velocity"}},
    {"control_interface": {"frame": "head_link"}},
])
def test_s10_rejects_inconsistent_binding_before_preparation(servo, field, declaration):
    binding = {"topic": "/nav/cmd", "format": "control/velocity", **declaration}
    result = servo.plugin.dispatch("start", {
        "input_topic": "/nav/cmd", field: [binding], "dry_run": False})
    assert result["state"] == "error"
    assert not servo.native.calls and not servo.native.transport_checks


@pytest.mark.parametrize("enabled", [1, "true", "false", None])
def test_s10_malformed_enabled_is_reported_without_registering_servo(
        servo, s10_device, monkeypatch, capsys, enabled):
    from test_s10_pro_control import FakeNative
    monkeypatch.setattr(s10_device, "BasicServerClient", FakeNative)
    plugins = s10_device.build_plugins({"loco_servo": {"enabled": enabled}})
    assert not any(isinstance(plugin, servo.module.S10LocoServoPlugin) for plugin in plugins)
    assert "loco_servo.enabled" in capsys.readouterr().out


@pytest.mark.parametrize("mount", [
    "packaged", "missing", "null", "empty", "legacy", "legacy-live", "off", "null-switch",
])
def test_navi_tool_registration_and_driver_entrypoint(servo, s10_device, monkeypatch, mount):
    import yaml
    from common import logsafe
    from common.vendor_runtime import DriverBundle
    from test_s10_pro_control import FakeNative, DRIVER

    monkeypatch.setitem(sys.modules, "device", s10_device)
    monkeypatch.setattr(logsafe, "install", lambda: None)
    spec = importlib.util.spec_from_file_location("servo_entrypoint", DRIVER / "main.py")
    main = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(main)
    config = yaml.safe_load((DRIVER / "config.yaml").read_text())
    native = FakeNative(config)
    native.close = lambda: None
    monkeypatch.setattr(s10_device, "BasicServerClient", lambda cfg: native)
    if mount == "missing":
        config.pop("loco_servo")
    elif mount in {"null", "empty"}:
        config["loco_servo"] = yaml.safe_load("loco_servo:" if mount == "null" else "loco_servo: {}")["loco_servo"]
    elif mount == "null-switch":
        config["loco_servo"] = {"enabled": None, "dry_run": False}
    elif mount in {"legacy", "legacy-live"}:
        config["loco_servo"].pop("enabled")
        if mount == "legacy-live":
            config["loco_servo"]["dry_run"] = False
    elif mount == "off":
        config["loco_servo"]["enabled"] = False
    plugins = main.build_plugins(config)
    bundle = DriverBundle(main.wrap_config_error_plugins(plugins))
    try:
        tools = bundle.get_all_tools()
        assert {"loco", "controlled_spatial"} <= {t["name"] for t in tools}
        definitions = [t for t in tools if t["name"] == "loco_servo"]
        assert len(definitions) == (0 if mount in {"off", "null-switch"} else 1)
        info = bundle.dispatch("loco_servo", {"action": "info"})
        if mount in {"off", "null-switch"}:
            assert info is None
        else:
            assert info["dry_run"] and info["state"] == "idle" and not info["topic_in"]
            assert set(definitions[0]["inputSchema"]["x-action-params"]) == {"pause", "info"}
        assert not native.calls
    finally:
        bundle.stop_all()


@pytest.mark.parametrize("bad", [
    [], "", False, 1, [["enabled", True]], {"enabled": True, "speed_preset": []},
    {"dry_run": None}, {"linear_acceleration": -1}, {"wz_limit": 2}, {"unknown": 1},
    {None: True, "enabled": True},
])
def test_s10_bad_mount_isolated_to_servo_without_losing_chassis_lock(
        servo, s10_device, monkeypatch, capsys, bad):
    import yaml
    from common.vendor_runtime import DriverBundle
    from test_s10_pro_control import FakeNative, DRIVER

    config = yaml.safe_load((DRIVER / "config.yaml").read_text())
    config["loco_servo"] = bad
    native = FakeNative(config)
    native.close = lambda: None
    monkeypatch.setattr(s10_device, "BasicServerClient", lambda cfg: native)
    plugins = s10_device.build_plugins(config)
    bundle = DriverBundle(plugins)
    try:
        names = {t["name"] for t in bundle.get_all_tools()}
        assert "loco_servo" not in names and {"loco", "controlled_spatial"} <= names
        assert bundle.dispatch("loco_servo", {"action": "start"}) is None
        motion = next(p for p in plugins if isinstance(p, s10_device.S10MotionPlugin))
        spatial = next(p for p in plugins if isinstance(p, s10_device.S10ControlledSpatialPlugin))
        assert motion._servo is spatial.navigation._servo and motion._servo._dry_run
        assert "loco_servo" in capsys.readouterr().out
        assert not native.calls
    finally:
        bundle.stop_all()


@pytest.mark.parametrize("stage", ["posture", "reconnect"])
@pytest.mark.parametrize("mono_delta,wall_delta,obs_age,expired", [
    (201, 201, 0, True),       # Original input: t=1000, 200 ms TTL, send at 1201
    (200, 0, 0, True),         # Wall clock stalls
    (0, 200, 0, True),         # Wall clock jumps forward
    (31, 31, 970, True),       # Observation expires before command
    (0, 0, 999, False),        # Last millisecond still usable at the socket
    (1, 0, 999, True),         # Monotonic time consumes it even if wall time stalls
    (0, 1, 999, True),         # Wall time alone also expires the observation
    (199, 199, 0, False),
])
def test_navi_rechecks_lease_after_posture_and_at_the_socket(
        servo, monkeypatch, stage, mono_delta, wall_delta, obs_age, expired):
    from deep_robotics.s10_pro.basic_server import BasicServerClient, decode_frame
    p = servo.plugin
    monkeypatch.setattr(p, "_read_loop", lambda: None)
    mono, wall = [1000], [999]
    monkeypatch.setattr(p, "_wall_ms", lambda: wall[0])
    assert p.dispatch("start", {"input_topic": "/nav/cmd", "dry_run": False})["state"] == "ready"
    wall[0] = 1000
    monkeypatch.setattr(p, "_monotonic_ms", lambda: mono[0])
    sent, delays = [], []
    def delay():
        if not delays:
            delays.append(stage)
            mono[0] += mono_delta
            wall[0] += wall_delta

    # Exercise the actual framing, lock, reconnect and sendall call. No socket
    # or ROS device is opened, and the only destination records packet bytes.
    native = object.__new__(BasicServerClient)
    native.enabled = True
    native._lock = threading.Lock()
    native._connect = delay if stage == "reconnect" else lambda: None
    native._ensure_reader = lambda: None
    native._next_id = lambda: 1
    native._socket = SimpleNamespace(sendall=lambda b: sent.append(
        (mono[0], decode_frame(b)[1]["PatrolDevice"]["Items"])))
    monkeypatch.setattr(p, "native", native)
    p.motion = SimpleNamespace(standing_problem=delay if stage == "posture" else lambda: None,
                               is_moving=lambda: False)
    msg = {**command(p, [.2, 0, 0, 0, 0, .1], stamp=1000), "ttl_ms": 200,
           "source": "mcp__actucore__navi", "obs_stamp_ms": 1000 - obs_age}
    submit(p, msg)
    assert len(sent) == 1 and delays == [stage]
    assert sent[0][0] == 1000 + mono_delta
    if expired:
        assert not any(sent[0][1].values()), sent
        assert p._last["verdict"] == "DROPPED" and "expired" in p._last["reason"]
        assert not p._applied and not any(p._last_output)
        assert not p._sink.stats()["active"]
    else:
        assert (sent[0][1]["X"], sent[0][1]["Yaw"]) == pytest.approx((.03, .1))
        assert p._applied == 1


@pytest.mark.parametrize("fields", [
    {"source": "  "}, {"source": "test-policy "},
    {"frame": "map"}, {"frame_id": "map"}, {"control_interface": {"frame": "map"}},
    {"source": "mcp__actucore__navi_head"}, {"source": "navi_head"},
])
def test_navi_wrong_frame_or_head_source_never_drives_the_chassis(servo, fields):
    p = servo.plugin
    assert p.dispatch("start", {"input_topic": "/nav/cmd", "dry_run": False})["state"] == "ready"
    sent = len(servo.native.calls)
    submit(p, {**command(p, [0, 0, 0, 0, 0, .1]), **fields})
    assert p._last["verdict"] == "REJECTED" and len(servo.native.calls) == sent


@pytest.mark.parametrize("field", ["topic_in", "input_bindings"])
def test_navi_binding_must_describe_only_the_same_chassis_input(servo, field):
    from common.vendor_runtime import DriverBundle
    p = servo.plugin
    bundle = DriverBundle([p])
    def start(args):
        return bundle.dispatch("loco_servo", {"action": "start", **args})
    binding = {"topic": "/nav/cmd", "format": "control/velocity"}
    assert start({field: [binding], "dry_run": False})["state"] == "error"
    assert not servo.native.calls
    for invalid in ([binding, binding], [dict(binding, topic="/other")],
                    [dict(binding, format="control/head_velocity")]):
        result = start({"input_topic": "/nav/cmd", field: invalid, "dry_run": False})
        assert result["state"] == "error" and not servo.native.calls
    assert start({"input_topic": "/nav/cmd", field: [binding]})["state"] == "ready"
    declared = bundle.dispatch("loco_servo", {"action": "info"})["topic_in"]
    assert declared == [binding]
    assert bundle.dispatch("loco_servo", {"action": "stop"})["state"] == "idle"
    assert start({"input_topic": "/other", field: declared, "dry_run": False})["state"] == "error"
    assert not servo.native.calls


@pytest.mark.parametrize("saved_live", [True, False])
def test_navi_failed_start_does_not_save_live_or_overwrite_explicit_config(
        servo, monkeypatch, saved_live):
    p = servo.plugin
    if saved_live:
        assert p.dispatch("config", {"dry_run": False, "speed_preset": "slow"})["ok"]
    def fail(*_):
        raise OSError("no Core subscriber")
    with monkeypatch.context() as mp:
        mp.setattr(servo.module, "CoreSubscriber", fail)
        result = p.dispatch("start", {"input_topic": "/policy/cmd", "dry_run": False,
                                      "speed_preset": "fast"})
        assert result["state"] == "error" and not servo.native.calls
    before = p.dispatch("info", {})
    assert before["dry_run"] == (not saved_live)
    assert before["speed_preset"] == ("slow" if saved_live else "normal")
    restarted = p.dispatch("start", {"input_topic": "/policy/cmd"})
    assert restarted["state"] == "ready"
    assert bool(servo.native.calls) == saved_live
    assert p._live_selected == saved_live


def test_navi_cancelled_live_start_does_not_leak_into_a_new_config(servo, monkeypatch):
    p = servo.plugin
    entered, release = threading.Event(), threading.Event()
    def blocked(*_):
        entered.set()
        release.wait(2)
        raise OSError("old subscriber")
    responses = []
    with monkeypatch.context() as mp:
        mp.setattr(servo.module, "CoreSubscriber", blocked)
        worker = threading.Thread(target=lambda: responses.append(p.dispatch(
            "start", {"input_topic": "/old", "dry_run": False, "speed_preset": "fast"})))
        worker.start()
        try:
            assert entered.wait(1)
            assert p.dispatch("config", {"speed_preset": "slow"})["ok"]
        finally:
            release.set()
            worker.join(1)
    assert responses[0]["state"] == "error"
    assert p.dispatch("start", {"input_topic": "/new"})["state"] == "ready"
    assert p.dispatch("info", {})["speed_preset"] == "slow"
    assert p._dry_run and not p._live_selected and not servo.native.calls


@pytest.mark.parametrize("fields", [
    {"units": {"linear": "mm/s"}}, {"units": {"angular": "degrees/s"}},
    {"units": ["m/s", "rad/s"]}, {"joint_names": list(reversed(["vx", "vy", "vz", "wx", "wy", "wz"]))},
    {"format": "control/head_velocity"}, {"mode": "joint_position"},
    {"control_interface": {"control_interface": "motus.control/2"}},
    {"control_interface": {"units": {"angular": "deg/s"}}},
    {"control_interface": {"mode": "position"}}, {"control_interface": {"dof": 3}},
    {"control_interface": {"joint_names": ["wz"] * 6}},
    {"source": "mcp__actucore__other_head"}, {"source": "mcp__actucore__other", "obs_stamp_ms": None},
    {"resource": "head"}, {"format": "control/velocity", "resource": "head"},
    {"control_interface": {"resource": "head"}},
    {"control_interface": {"groups": [{"resource": "head"}]}},
    {"groups": [{"format": "control/head_velocity"}]},
    {"resource": None}, {"control_interface": {"groups": ["base"]}},
])
def test_s10_declared_control_fields_must_match_body_twist(servo, fields):
    p = servo.plugin
    assert p.dispatch("start", {"input_topic": "/nav/cmd", "dry_run": False})["state"] == "ready"
    sent = len(servo.native.calls)
    msg = command(p, [0, 0, 0, 0, 0, .1])
    submit(p, {**msg, **fields})
    assert p._last["verdict"] == "REJECTED" and len(servo.native.calls) == sent
    assert p._last["source"] == fields.get("source", msg["source"]) and p._last["seq"] == 1
    descriptor = p.dispatch("info", {})["control_interface"]
    submit(p, {**msg, "units": descriptor["units"], "control_interface": descriptor})
    assert p._last["verdict"] == "APPLIED" and servo.native.calls[-1][2]["Yaw"] == .1
    assert p._last["source"] == msg["source"] and p._last["seq"] == 1


@pytest.mark.parametrize("field", ["topic_in", "input_bindings"])
def test_s10_port_zero_head_declaration_rejected_before_activation(servo, field):
    p = servo.plugin
    binding = {"topic": "/nav/cmd", "format": "control/velocity", "resource": "base"}
    for invalid in ({"resource": "head"}, {"control_interface": {"resource": "head"}},
                    {"groups": [{"format": "control/head_velocity"}]}):
        result = p.dispatch("start", {"input_topic": "/nav/cmd", field: [{**binding, **invalid}],
                                      "dry_run": False})
        assert result["state"] == "error"
        assert not servo.native.calls and not servo.native.transport_checks and p._subscriber is None
    assert p.dispatch("start", {"input_topic": "/nav/cmd", field: [binding]})["state"] == "ready"
    for seq in (1, 2):
        frame = dict(command(p, [0, 0, 0, 0, 0, .1], seq=seq), source="mcp__actucore__navi",
                     resource="head", format="control/head_velocity")
        if seq == 1:
            frame["control_interface"] = {"groups": [{"resource": "head"}]}
        submit(p, frame)
        assert p._last["verdict"] == "REJECTED" and p._last["seq"] == seq
    assert not p._applied and not servo.native.calls
    submit(p, dict(command(p, [0, 0, 0, 0, 0, .1], seq=3), source="mcp__actucore__navi",
                   resource="base", format="control/velocity", groups=[{"resource": "base"}]))
    assert p._last["verdict"] == "APPLIED" and not servo.native.calls


@pytest.mark.parametrize("vx", [2., -.601, True, float("nan")])
def test_s10_rotate_only_preserves_raw_vx_guard_and_shared_yaw_limit(servo, vx):
    p = servo.plugin
    assert p.dispatch("start", {"input_topic": "/nav/cmd", "dry_run": False,
                                "rotate_only": True})["state"] == "ready"
    sent = len(servo.native.calls)
    submit(p, command(p, [vx, 0, 0, 0, 0, .2]))
    assert p._last["verdict"] == "REJECTED" and len(servo.native.calls) == sent
    before = p._sink.stats()["counters"].get("rejected", 0)
    submit(p, command(p, [.5, 0, 0, 0, 0, 1.1]))
    assert p._last["verdict"] == "REJECTED" and len(servo.native.calls) == sent
    assert p._sink.stats()["counters"]["rejected"] == before + 1
    submit(p, command(p, [.5, 0, 0, 0, 0, .2]))
    assert servo.native.calls[-1][2]["X"] == 0 and servo.native.calls[-1][2]["Yaw"] == .2


@pytest.mark.parametrize("empty", [None, "", "  "])
def test_s10_bundle_config_then_start_preserves_wiring_and_settings(servo, monkeypatch, s10_device, empty):
    from common.vendor_runtime import DriverBundle
    from common import logsafe
    from test_s10_pro_control import DRIVER
    monkeypatch.setitem(sys.modules, "device", s10_device)
    monkeypatch.setattr(logsafe, "install", lambda: None)
    spec = importlib.util.spec_from_file_location("s10_config_entrypoint", DRIVER / "main.py")
    main = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(main)
    bundle = DriverBundle(main.wrap_config_error_plugins([servo.plugin]))
    def call(action, **args):
        return bundle.dispatch("loco_servo", {"action": action, "instance_id": "chassis", **args})
    assert call("config", dry_run=True, speed_preset="slow")["ok"]
    assert not servo.native.calls
    for _ in range(2):
        start = call("start", input_topic=empty, input_topics=["/nav/cmd"])
        assert start["state"] == "ready"
        assert start["topic_in"] == call("info")["topic_in"] == [
            {"topic": "/nav/cmd", "format": "control/velocity"}]
        assert start["control_interface"]["limits"]["upper"][0] == .3
        assert call("info")["dry_run"] and not servo.native.calls
        assert call("stop")["state"] == "idle"
    assert call("config", config={"dry_run": False, "rotate_only": True})["ok"]
    assert not servo.native.calls
    assert call("start", input_topic="/nav/cmd")["state"] == "ready"
    assert call("info")["rotate_only"] and not call("info")["dry_run"]
    assert [x[2] for x in servo.native.calls] == [{"Mode": 1}, {"GaitParam": 0x3002}]
    submit(servo.plugin, command(servo.plugin, [.2, 0, 0, 0, 0, .1]))
    assert servo.native.calls[-1][2]["X"] == 0 and servo.native.calls[-1][2]["Yaw"] == .1


def test_s10_queued_before_resume_cannot_drive_with_one_ms_clock_lead(servo, monkeypatch):
    p = servo.plugin
    queued, release, drained = (threading.Event() for _ in range(3))
    monkeypatch.setattr(servo.module.time, "time", lambda: 10.)
    class Subscriber:
        _process = SimpleNamespace(is_alive=lambda: True)
        def __init__(self, *_):
            self.first = True
        def latest(self):
            if not self.first:
                drained.set()
                return None
            self.first = False
            payload = json.dumps(command(p, [.2, 0, 0, 0, 0, .1], stamp=10001))
            queued.set()
            release.wait(2)
            return payload
        def stop(self):
            release.set()
    monkeypatch.setattr(servo.module, "CoreSubscriber", Subscriber)
    assert p.dispatch("start", {"input_topic": "/nav/cmd", "dry_run": False})["state"] == "ready"
    try:
        assert queued.wait(1)
        assert p.dispatch("pause", {})["state"] == "paused"
        assert p.dispatch("resume", {})["state"] == "running"
        sent = len(servo.native.calls)
        release.set()
        assert drained.wait(1)
        assert not p._applied and len(servo.native.calls) == sent
        submit(p, command(p, [.2, 0, 0, 0, 0, .1], stamp=10000))
        assert p._last["verdict"] == "DROPPED" and not p._applied
        submit(p, command(p, [.2, 0, 0, 0, 0, .1], stamp=10001))
        assert p._applied == 1
    finally:
        release.set()


def test_s10_real_queue_rejects_pre_arm_receipt_and_restart_clears_old_status(servo, monkeypatch):
    import queue
    import domain_bridge
    p = servo.plugin
    monkeypatch.setattr(servo.module.time, "time", lambda: 10.)
    subscriber = object.__new__(domain_bridge.CoreSubscriber)
    subscriber._messages = queue.Queue()
    subscriber._process = SimpleNamespace(is_alive=lambda: True)
    subscriber.stop = lambda: None
    monkeypatch.setattr(servo.module, "CoreSubscriber", lambda *_: subscriber)
    assert p.dispatch("start", {"input_topic": "/nav/cmd", "dry_run": False})["state"] == "ready"
    assert p.dispatch("pause", {})["state"] == "paused"
    arrival = time.monotonic_ns()
    assert p.dispatch("resume", {})["state"] == "running"
    msg = command(p, [.2, 0, 0, 0, 0, .1], stamp=10001)
    sent = len(servo.native.calls)
    subscriber._messages.put((arrival, json.dumps(msg)))
    deadline = time.monotonic() + 1
    while p._last is None and time.monotonic() < deadline:
        time.sleep(.01)
    assert p._last["verdict"] == "DROPPED" and len(servo.native.calls) == sent
    subscriber._messages.put((time.monotonic_ns(), json.dumps(msg)))
    deadline = time.monotonic() + 1
    while not p._applied and time.monotonic() < deadline:
        time.sleep(.01)
    assert p._applied == 1 and len(servo.native.calls) == sent + 1
    assert p.dispatch("stop", {})["state"] == "idle"
    assert p.dispatch("start", {"input_topic": "/new", "dry_run": True})["state"] == "ready"
    assert p.dispatch("info", {})["last_command"] is None


def test_s10_wall_clock_rollback_does_not_weaken_config_barrier(servo, monkeypatch):
    p = servo.plugin
    wall = [10000]
    monkeypatch.setattr(p, "_wall_ms", lambda: wall[0])
    assert p.dispatch("start", {"input_topic": "/nav/cmd", "dry_run": False})["state"] == "ready"
    wall[0] -= 100
    assert p.dispatch("config", {"speed_preset": "slow"})["ok"]
    sent = len(servo.native.calls)
    submit(p, command(p, [.2, 0, 0, 0, 0, 0], stamp=9901))
    assert p._last["verdict"] == "DROPPED" and len(servo.native.calls) == sent
    wall[0] = 10001
    submit(p, command(p, [.2, 0, 0, 0, 0, 0], stamp=10001))
    assert p._last["verdict"] == "CLAMPED" and len(servo.native.calls) == sent + 1


def test_s10_new_subscription_keeps_wall_floor_without_inheriting_sequence(servo, monkeypatch):
    p = servo.plugin
    wall = [10000]
    monkeypatch.setattr(p, "_wall_ms", lambda: wall[0])
    args = {"input_topic": "/nav/cmd", "dry_run": False}
    assert p.dispatch("start", args)["state"] == "ready"
    twist = [.2, 0, 0, 0, 0, 0]
    submit(p, command(p, twist, seq=20, stamp=10001))
    assert p._last["verdict"] == "CLAMPED"
    assert p.dispatch("stop", {})["state"] == "idle"
    wall[0] = 9900
    assert p.dispatch("start", args)["state"] == "ready"
    count = len(servo.native.calls)
    submit(p, command(p, twist, seq=1, stamp=9901))
    assert p._last["verdict"] == "DROPPED" and len(servo.native.calls) == count
    assert p._last["reason"] == "command predates start/resume/config"
    assert p.dispatch("info", {})["refused"] == p._sink.stats()["counters"]["rejected"] == 1
    wall[0] = 10001
    submit(p, command(p, twist, seq=1, stamp=10001))
    assert p._last["verdict"] == "CLAMPED" and len(servo.native.calls) == count + 1


@pytest.mark.parametrize("field, invalid, expected", [
    ("ttl_ms", None, "ttl_ms"), ("ttl_ms", 0, "ttl_ms"), ("ttl_ms", False, "ttl_ms"),
    ("source", None, "source"), ("source", 7, "source"), ("mode", "position", "mode"),
    ("dof", 2, "dof"), ("values", [0.] * 5, "values"), ("seq", None, "seq"),
    ("obs_stamp_ms", None, "obs_stamp_ms"),
])
def test_s10_old_frame_preserves_contract_error_and_sequence(servo, monkeypatch, field, invalid, expected):
    clock, info = start_posture_stream(servo, monkeypatch)
    p = servo.plugin
    twist = [.01, 0, 0, 0, 0, .1]
    old = command(p, twist, seq=7, stamp=p._barrier_ms)
    if invalid is None:
        del old[field]
    else:
        old[field] = invalid
    submit(p, old)
    last = info()["last_command"]
    assert last["verdict"] == "REJECTED" and expected in last["reason"]
    assert info()["refused"] == p._sink.stats()["counters"]["rejected"] == 1
    assert not info()["applied"] and not servo.native.calls
    assert p._sink.stats()["holder"] is None and not p._sink.stats()["active"]
    submit(p, command(p, twist, seq=7, stamp=clock.wall))
    assert info()["last_command"]["verdict"] == "APPLIED"
    assert len(servo.native.calls) == 1 and servo.native.calls[0][2]["X"] == pytest.approx(.01)


@pytest.mark.parametrize("axis, value", [(0, .7), (1, .01), (5, -1.1)])
def test_s10_old_frame_reports_raw_limit_before_step_clamping(servo, monkeypatch, axis, value):
    clock, info = start_posture_stream(servo, monkeypatch)
    p = servo.plugin
    values = [0.] * 6
    values[axis] = value
    submit(p, command(p, values, seq=7, stamp=p._barrier_ms - 2000))
    last = info()["last_command"]
    assert last["verdict"] == "REJECTED"
    assert p._descriptor.joint_names[axis] in last["reason"] and "outside" in last["reason"]
    assert "predates start/resume/config" in last["reason"]
    assert info()["refused"] == p._sink.stats()["counters"]["rejected"] == 1
    values[axis] = p._descriptor.upper[axis]
    submit(p, command(p, values, seq=7, stamp=p._barrier_ms - 2000))
    assert info()["last_command"]["verdict"] == "DROPPED"
    assert info()["refused"] == p._sink.stats()["counters"]["rejected"] == 2
    assert p._sink.stats()["holder"] is None and not servo.native.calls
    submit(p, command(p, [.01, 0, 0, 0, 0, 0], seq=7, stamp=clock.wall))
    assert info()["applied"] == 1 and len(servo.native.calls) == 1


def test_s10_pre_arm_diagnostic_is_independent_of_shared_error_wording(servo, monkeypatch):
    from dataclasses import replace
    p = servo.plugin
    assert p.dispatch("start", {"input_topic": "/nav/cmd", "dry_run": False})["state"] == "ready"
    count = len(servo.native.calls)
    check = p._sink.submit
    def rephrased(command):
        return replace(check(command), reason="stale stamp")
    monkeypatch.setattr(p._sink, "submit", rephrased)
    submit(p, command(p, [.2, 0, 0, 0, 0, 0], stamp=p._barrier_ms))
    assert p._last["verdict"] == "DROPPED"
    assert p._last["reason"] == "command predates start/resume/config"
    assert p._refused == 1 and len(servo.native.calls) == count
    submit(p, command(p, [.2, 0, 0, 0, 0, 0], stamp="invalid"))
    assert p._last["verdict"] == "REJECTED"
    assert p._refused == 2 and len(servo.native.calls) == count


def test_s10_expiry_during_apply_with_failed_brake_blocks_following_input(servo, monkeypatch):
    p = servo.plugin
    elapsed = [0]
    monkeypatch.setattr(p, "_read_loop", lambda: None)
    monkeypatch.setattr(p, "_wall_ms", lambda: 10000 + elapsed[0])
    monkeypatch.setattr(p, "_monotonic_ms", lambda: 1000 + elapsed[0])
    assert p.dispatch("start", {"input_topic": "/nav/cmd", "dry_run": False})["state"] == "ready"
    twist = [.2, 0, 0, 0, 0, .1]
    submit(p, command(p, twist))
    assert p._applied == 1
    count = len(servo.native.calls)
    elapsed[0] = 100
    def delay():
        elapsed[0] += 201
    def disabled(*args):
        servo.native.calls.append(args)
        return {"state": "disabled"}
    with monkeypatch.context() as mp:
        mp.setattr(servo.native, "send", disabled)
        mp.setattr(p, "motion", SimpleNamespace(standing_problem=delay, is_moving=lambda: False))
        submit(p, {**command(p, twist, seq=2, stamp=10100), "ttl_ms": 200})
        assert p._last["verdict"] == "REFUSED" and "expired" in p._last["reason"]
        assert not any(servo.native.calls[count][2].values())
        submit(p, command(p, twist, seq=3, stamp=10301))
        assert p._paused and p._stop_pending and p._applied == 1
        assert len(servo.native.calls) == count + 1
