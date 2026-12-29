"""G1-only Navi regressions live with the driver and need no ROS graph or hardware SDK."""
from __future__ import annotations

import ast
import importlib.util
import json
from pathlib import Path
import sys
import threading
import time
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
import yaml

from common import lifecycle

BASE = Path(__file__).resolve().parents[1]
TOPIC = "/actucore/navi/cmd"
SPEC = importlib.util.spec_from_file_location("g1_navi_servo", BASE / "loco_servo.py")
servo = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(servo)


def frame(seq=1, vx=0.6, wz=0., **fields):
    now = int(time.time() * 1000)
    command = dict(schema="motus.control/1", mode="twist", dof=6,
                   values=[vx, 0., 0., 0., 0., wz], seq=seq, source="mcp__actucore__navi",
                   stamp_ms=now, obs_stamp_ms=now, ttl_ms=200, priority=50)
    command.update(fields)
    return SimpleNamespace(data=json.dumps(command))


def open_card(dry=False):
    client = Mock()
    client.SetVelocity.return_value = client.StopMove.return_value = 0
    card = servo.G1LocoServoPlugin({"dry_run": dry}, "g1", Mock(), client,
                                   lambda: {"ts": time.time(), "fsm_id": 500})
    card._open = Mock()
    assert card.dispatch("start", {"input_topic": TOPIC})["state"] == "ready"
    return card, client


def _mock_wall(monkeypatch, now):
    # Keep unrelated ROS, logging and worker threads on the real clock.
    clock = SimpleNamespace(time=now)
    monkeypatch.setattr(sys.modules[__name__], "time", clock)
    monkeypatch.setattr(servo, "time", clock)
    monkeypatch.setattr("common.control.sink._wall_ms", lambda: int(now() * 1000))


@pytest.fixture
def wall(monkeypatch):
    clock = SimpleNamespace(ms=1000000)
    _mock_wall(monkeypatch, lambda: clock.ms / 1000)
    return clock


@pytest.mark.parametrize("args", [
    {}, {"input_topics": [TOPIC, "/second"], "input_topic": TOPIC},
    {"input_topic": TOPIC, "input_topics": "bad"}, {"input_topics": [1]},
    {"input_topic": TOPIC, "require_standing": "false"},
])
def test_invalid_start_does_not_enable_live_stream(args):
    card, client = open_card(True)
    assert card.dispatch("start", dict(args, dry_run=False))["state"] == "error"
    card._on_message(frame())
    assert card._info()["dry_run"]
    client.SetVelocity.assert_not_called()


def test_slew_from_rest_valid_zero_axis_then_stop():
    card, client = open_card()
    for i in range(1, 5):
        card._on_message(frame(i))
    assert client.SetVelocity.call_args_list[0].args[0] == pytest.approx(0.15)
    assert client.SetVelocity.call_args.args[0] == pytest.approx(0.6)
    card._on_message(frame(5, vx=0., wz=0.25))
    assert client.SetVelocity.call_args.args[:3] == (0., 0., 0.25)
    card._on_message(frame(6, vx=0.))
    assert client.SetVelocity.call_count == 5
    client.StopMove.assert_called_once()


@pytest.mark.parametrize("fields, verdict", [
    ({"vx": 4.}, "REJECTED"), ({"vx": True}, "REJECTED"), ({"vx": float("nan")}, "REJECTED"),
    ({"source": "another"}, "REFUSED"), ({"seq": 1}, "DROPPED"), ({"seq": 0}, "DROPPED"),
    ({"seq": -1}, "REFUSED"), ({"ttl_ms": 301}, "REJECTED"), ({"obs_stamp_ms": None}, "REJECTED"),
    ({"obs_stamp_ms": 1}, "DROPPED"), ({"stamp_ms": 10**15}, "REJECTED"),
    ({"gripper": "bad"}, "REFUSED"), ({"values": [0., 0., 1., 0., 0., 0.]}, "REJECTED"),
    ({"priority": float("nan")}, "REJECTED"),
])
def test_rejected_command_cannot_be_slew_clamped_into_motion(fields, verdict):
    card, client = open_card()
    card._on_message(frame())
    card._on_message(frame(**{"seq": 2, **fields}))
    assert client.SetVelocity.call_count == 1
    client.StopMove.assert_called_once()
    info = card.dispatch("info", {})
    assert info["last"]["verdict"] == verdict and info["last"]["reason"]
    assert info["refused"] == int(verdict != "DROPPED")
    assert info["dropped"] == int(verdict == "DROPPED")


def test_expiry_during_submit_keeps_drop_distinct_from_limit_rejection(wall, monkeypatch):
    card, client = open_card()
    card._on_message(frame(1))
    submit = card._sink.submit

    def delayed_submit(command):
        wall.ms += 200
        return submit(command)

    with monkeypatch.context() as patch:
        patch.setattr(card._sink, "submit", delayed_submit)
        card._on_message(frame(2))
    info = card.dispatch("info", {})
    assert info["last"]["verdict"] == "DROPPED" and "expired" in info["last"]["reason"]
    assert (info["dropped"], info["refused"]) == (1, 0)
    client.SetVelocity.assert_called_once()
    client.StopMove.assert_called_once()
    card._on_message(frame(2, vx=4.))
    info = card.dispatch("info", {})
    assert info["last"]["verdict"] == "REJECTED"
    assert (info["dropped"], info["refused"]) == (1, 1)
    client.SetVelocity.assert_called_once()
    card._on_message(frame(2))
    assert client.SetVelocity.call_count == 2
    assert client.SetVelocity.call_args.args[0] == pytest.approx(.15)


@pytest.mark.parametrize("ret", [9, False, None, TimeoutError()])
def test_unconfirmed_brake_needs_explicit_confirmed_stop(ret):
    card, client = open_card()
    card._on_message(frame())
    client.StopMove.side_effect = [ret, ret, 0]
    assert card.dispatch("pause", {})["state"] == "error"
    assert card.dispatch("resume", {})["state"] == "error"
    card._on_message(frame(2))
    assert client.SetVelocity.call_count == 1
    assert card.dispatch("stop", {})["state"] == "error"
    assert card.dispatch("start", {"input_topic": TOPIC})["state"] == "error"
    assert card.dispatch("stop", {})["state"] == "idle"
    assert card.dispatch("start", {"input_topics": [TOPIC]})["state"] == "ready"


@pytest.mark.parametrize("hook, ret", [
    (None, 0), ("on_interrupt_motion", TimeoutError()), ("on_interrupt_all", False),
])
def test_latched_pause_brakes_once_without_unlocking_or_retrying_handoff(monkeypatch, hook, ret):
    card, sdk = open_card()
    card._on_message(frame())
    sdk.StopMove.side_effect = [TimeoutError(), ret, 9, 0]
    assert card.dispatch("pause", {})["code"] == "STOP_UNCONFIRMED"
    check_blocked_handoff(monkeypatch, card, Mock())
    sdk.StopMove.assert_called_once()

    from unitree.g1.loco_relative_move import LocoRelativeMovePlugin
    point = LocoRelativeMovePlugin({}, Mock(), Mock())
    point.set_loco_servo(card)
    action = card.get_tool()["inputSchema"]["x-hooks"][hook]["action"] if hook else "pause"
    result = point.dispatch_base(card, action, {})
    assert sdk.StopMove.call_count == 2
    assert result["code"] == "STOP_UNCONFIRMED" and result["ok"] is False
    assert result["last_stop_ret"] is (None if isinstance(ret, Exception) else ret)
    assert card.dispatch("info", {})["stop_fault"]
    for action, args in (("resume", {}), ("start", {"input_topic": TOPIC}),
                         ("config", {"dry_run": True})):
        assert card.dispatch(action, args)["code"] == "STOP_UNCONFIRMED"
    check_blocked_handoff(monkeypatch, card, Mock())
    card._tick()
    card._on_message(frame(2))
    sdk.SetVelocity.assert_called_once()
    assert sdk.StopMove.call_count == 2
    assert card.dispatch("stop", {})["code"] == "STOP_UNCONFIRMED"
    assert card.dispatch("stop", {})["state"] == "idle"
    assert sdk.StopMove.call_count == 4 and not card.dispatch("info", {})["stop_fault"]


def test_explicit_pause_after_unconfirmed_stop_does_not_restart_or_unlock():
    card, client = open_card()
    card._on_message(frame())
    client.StopMove.side_effect = [9, 0, 0]
    assert card.dispatch("stop", {})["code"] == "STOP_UNCONFIRMED"
    assert card.dispatch("pause", {})["code"] == "STOP_UNCONFIRMED"
    assert client.StopMove.call_count == 2 and card._sink is None
    assert card.dispatch("start", {"input_topic": TOPIC})["code"] == "STOP_UNCONFIRMED"
    assert card.dispatch("stop", {})["state"] == "idle"
    assert client.StopMove.call_count == 3
    client.SetVelocity.assert_called_once()


@pytest.mark.parametrize("ret", [0, 9])
def test_dropped_brake_requests_distinguish_idle_frames_and_unconfirmed_stops(wall, ret):
    card, client = open_card()
    stale = frame(1, obs_stamp_ms=wall.ms - 501)
    card._on_message(stale)
    card._on_message(frame(1))
    client.StopMove.return_value = ret
    card._on_message(stale)
    info = card.dispatch("info", {})
    assert info["dropped"] == 2 and info["dropped_brake_requests"] == 1
    assert info["stop_fault"] is bool(ret)
    client.SetVelocity.assert_called_once()
    client.StopMove.assert_called_once()


def test_sdk_failure_is_not_an_applied_velocity():
    card, client = open_card()
    client.SetVelocity.side_effect = TimeoutError()
    card._on_message(frame())
    client.StopMove.assert_called_once()
    assert card._info()["last"]["verdict"] == "REFUSED"
    assert not card._sink.stats()["active"]


@pytest.mark.parametrize("interrupt", ["pause", "stop", "shutdown"])
@pytest.mark.parametrize("dry", [True, False])
def test_interrupted_apply_cannot_claim_a_frame_or_start_a_lease(wall, monkeypatch, interrupt, dry):
    card, client = open_card(dry)
    sink = card._sink
    apply = sink._apply

    def interrupt_at_apply(*args):
        if interrupt == "shutdown":
            card.stop()
        else:
            card.dispatch(interrupt, {})
        apply(*args)

    monkeypatch.setattr(sink, "_apply", interrupt_at_apply)
    card._on_message(frame(vx=.1))
    info = card.dispatch("info", {})
    assert info["last"]["verdict"] == "REFUSED" and "状态改变" in info["last"]["reason"]
    assert info["applied"] == 0 and info["refused"] == 1 and not info["source"]
    assert not sink.stats()["active"] and sink._command_expires_ms is None
    assert sink._last_apply_ms is None and card._command is None
    client.SetVelocity.assert_not_called()


@pytest.mark.parametrize("future", ["stamp_ms", "obs_stamp_ms"])
def test_wall_rollback_during_apply_cannot_refresh_last_valid_lease(wall, future):
    card, client = open_card()
    sink = card._sink
    sink._clock = lambda: wall.ms
    card._on_message(frame(1))
    applied_ms, expiry_ms = sink._last_apply_ms, sink._command_expires_ms
    wall.ms += 20
    old_lock = card._sdk_lock

    class Rollback:
        def __enter__(self):
            wall.ms -= 1
            card._sdk_lock = old_lock

        def __exit__(self, *_):
            pass

    card._sdk_lock = Rollback()
    stamps = {"stamp_ms": wall.ms - 10, "obs_stamp_ms": wall.ms - 10, future: wall.ms}
    card._on_message(frame(2, **stamps))
    client.SetVelocity.assert_called_once()
    client.StopMove.assert_called_once()
    info = card.dispatch("info", {})
    assert info["last"]["verdict"] == "REFUSED" and info["applied"] == 1
    assert (sink._last_apply_ms, sink._command_expires_ms) == (applied_ms, expiry_ms)
    wall.ms += 2
    card._on_message(frame(3))
    assert client.SetVelocity.call_count == 2
    assert client.SetVelocity.call_args.args[0] == pytest.approx(.15)


@pytest.mark.parametrize("elapsed, wall_change, duration", [
    (80, -10, None), (80, 80, None), (30, -10, .15), (30, 30, .15), (10, 31, None),
])
def test_sdk_wait_uses_shorter_of_sink_deadline_and_wall_age(wall, elapsed, wall_change, duration):
    card, client = open_card()
    mono = SimpleNamespace(ms=4000)
    sink = card._sink
    sink._clock = lambda: mono.ms
    card._on_message(frame(1))
    previous = sink._last_apply_ms, sink._command_expires_ms
    wall.ms += 20
    mono.ms += 20
    old_lock = card._sdk_lock

    class WaitingLock:
        def __enter__(self):
            mono.ms += elapsed
            wall.ms += wall_change
            card._sdk_lock = old_lock

        def __exit__(self, *_):
            pass

    card._sdk_lock = WaitingLock()
    card._on_message(frame(2, stamp_ms=wall.ms - 20, obs_stamp_ms=wall.ms - 20, ttl_ms=200))
    if duration is None:
        client.SetVelocity.assert_called_once()
        client.StopMove.assert_called_once()
        assert card._info()["last"]["verdict"] == "REFUSED"
        assert "150 ms" in card._info()["last"]["reason"]
        assert (sink._last_apply_ms, sink._command_expires_ms) == previous
        # Rejection after arbitration still consumes seq, but never renews the lease.
        card._on_message(frame(2))
        assert card._info()["last"]["verdict"] == "DROPPED"
        client.SetVelocity.assert_called_once()
    else:
        assert client.SetVelocity.call_count == 2
        assert client.SetVelocity.call_args.args[3] == duration
        assert sink._command_expires_ms - mono.ms == duration * 1000
        client.StopMove.assert_not_called()


@pytest.mark.parametrize("cap, accepted", [(120, False), (170, True)])
@pytest.mark.parametrize("dry", [False, True])
def test_descriptor_ttl_limits_admission_before_sequence_and_output(wall, monkeypatch, cap, accepted, dry):
    build = servo.build_descriptor

    def capped_descriptor(*args, **kwargs):
        descriptor = build(*args, **kwargs)
        descriptor["rate"]["max_command_ttl_ms"] = cap
        return descriptor

    monkeypatch.setattr(servo, "build_descriptor", capped_descriptor)
    card, client = open_card(dry)
    sink = card._sink
    sink._clock = lambda: 4000
    wall.ms += 20
    card._on_message(frame(1, stamp_ms=wall.ms - 20, obs_stamp_ms=wall.ms - 20, ttl_ms=200))
    if not accepted:
        client.SetVelocity.assert_not_called()
        assert card._info()["last"]["verdict"] == "REFUSED"
        assert sink.stats()["holder"] is None and not sink.stats()["active"]
        assert not card._info()["source"]
        # A short nonzero frame cannot consume seq or prevent a brake.
        card._on_message(frame(1, vx=0., ttl_ms=5))
        assert card._info()["last"]["seq"] == 1
        assert client.StopMove.call_count == int(not dry)
    else:
        assert card._info()["last"]["seq"] == 1
        assert sink._command_expires_ms == 4150
        assert client.SetVelocity.call_count == int(not dry)
        if not dry:
            assert client.SetVelocity.call_args.args[3] == .15


def test_live_dry_handoff_brakes_and_discards_pre_resume_frames(wall):
    card, client = open_card()
    card._on_message(frame())
    assert card.dispatch("config", {"dry_run": True})["ok"]
    client.StopMove.assert_called_once()
    assert not card.dispatch("config", {"dry_run": 0})["ok"]
    card.dispatch("config", {"dry_run": False})
    card.dispatch("pause", {})
    card.dispatch("resume", {})
    card._on_message(frame(2, stamp_ms=card._since_ms - 1))
    assert client.SetVelocity.call_count == 1
    wall.ms += 1
    card._on_message(frame(3))
    assert client.SetVelocity.call_count == 2
    assert client.SetVelocity.call_args.args[0] == pytest.approx(0.15)


def test_timer_checks_expiry_and_ignores_previous_subscription(wall):
    card, client = open_card()
    old_sink = card._sink
    now = 1000
    old_sink._clock = lambda: now
    card._on_message(frame(ttl_ms=200))
    now += 201
    card._tick()
    client.StopMove.assert_called_once()
    card.dispatch("stop", {})
    card.dispatch("start", {"input_topic": "/updated"})
    wall.ms += 1
    card._on_message(frame(9), old_sink)
    assert client.SetVelocity.call_count == 1
    card._on_message(frame())
    assert client.SetVelocity.call_count == 2


def test_bundle_registration_and_dispatch(monkeypatch, capsys):
    # Load the real bundle without importing ROS and hardware modules.
    src = (BASE / "main.py").read_text(encoding="utf-8")
    tree = ast.parse(src)
    tree.body = [node for node in tree.body if isinstance(node, ast.ClassDef)
                 and node.name == "G1DeviceBundle"]
    env = {"_lifecycle": lifecycle}
    exec(compile(tree, "main.py", "exec"), env)
    bundle = env["G1DeviceBundle"]
    fake = Mock()
    fake.get_tools.return_value = []
    fake.is_base_available.return_value = {"available": True}
    fake.node.get_fsm.return_value = {"ts": time.time(), "fsm_id": 500}
    device = SimpleNamespace(LocoStatePlugin=Mock(return_value=fake),
                             LocoPlugin=Mock(return_value=fake), StatePlugin=Mock())
    monkeypatch.setitem(sys.modules, "device", device)
    monkeypatch.setitem(sys.modules, "loco_servo", servo)
    monkeypatch.setitem(sys.modules, "unitree_sdk2py.g1.loco.g1_loco_client",
                        SimpleNamespace(LocoClient=Mock(return_value=Mock(StopMove=Mock(return_value=0)))))
    monkeypatch.setattr(servo.G1LocoServoPlugin, "_open", Mock())
    actual = yaml.safe_load((BASE / "config.yaml").read_text(encoding="utf-8"))["plugins"]
    for cfg, dry_run in [(actual["loco_servo"], True), (None, True),
                         ({"enabled": True, "dry_run": None}, True),
                         ({"enabled": True, "dry_run": False, "require_standing": 0}, True),
                         ({"dry_run": False}, True), ({"enabled": False}, None),
                         ({"enabled": True, "dry_run": False}, False)]:
        plugins = {"loco": actual["loco"], "smart_motion": {"enabled": False}}
        if cfg is not None:
            plugins["loco_servo"] = cfg
        capsys.readouterr()
        driver = bundle({"plugins": plugins}, "test", Mock(), Mock(), Mock(), Mock(), Mock())
        overridden = "dry_run=false" in capsys.readouterr().out
        assert overridden == (cfg == {"dry_run": False})
        tools = [t for t in driver.get_all_tools() if t["name"] == "loco_servo"]
        if dry_run is None:
            assert tools == []
            continue
        assert len(tools) == 1
        assert set(tools[0]["inputSchema"]["x-action-params"]) == {"pause", "resume"}
        start = driver.dispatch("loco_servo", {"action": "start", "input_topic": TOPIC})
        assert start["dry_run"] is dry_run
        assert start["cmd_duration_s"] == start["cmd_duration_cap_s"] == .3
        assert driver.dispatch("loco_servo", {"action": "config", "dry_run": not dry_run})["ok"]
        assert driver.dispatch("loco_servo", {"action": "info"})["dry_run"] is not dry_run

    for invalid in (None, "false", 1):
        plugins = {"loco": actual["loco"], "smart_motion": {"enabled": False}, "loco_servo": invalid}
        driver = bundle({"plugins": plugins}, "test", Mock(), Mock(), Mock(), Mock(), Mock())
        assert all(t["name"] != "loco_servo" for t in driver.get_all_tools())
    # Invalid parent switches must never authorize motion, including by
    # truthiness in the relative move and waist branches.
    device.LedPlugin = Mock(return_value=fake)
    monkeypatch.setitem(sys.modules, "low_state", SimpleNamespace(LowStateSource=Mock()))
    device.LocoPlugin.reset_mock()
    for invalid in ({"enabled": "false"}, {"enabled": "true"}, {"enabled": 1}, None, []):
        plugins = {"loco": invalid, **{name: {"enabled": True} for name in
                   ("led", "loco_servo", "loco_relative_move", "waist",
                    "smart_motion", "controlled_spatial", "controlled_spatial_map", "slam")}}
        driver = bundle({"plugins": plugins}, "test", Mock(), Mock(), Mock(), Mock(), Mock())
        assert driver._plugins == [fake]
        device.LocoPlugin.assert_not_called()
        assert plugins["loco"] is invalid and plugins["waist"]["enabled"] is True
        assert 'loco.enabled' in capsys.readouterr().out
    assert device.LedPlugin.call_count == 5


def test_unmarked_relay_cannot_claim_base_or_consume_first_seq(wall):
    card, client = open_card()
    for hint in ({}, {"format": "control/velocity"}, {"resource": "base"},
                 {"control_interface": {"resource": "base", "format": "control/velocity"}}):
        card._on_message(frame(9, vx=0., wz=.2, source="custom_relay", **hint))
        assert card._info()["source"] == ""
        client.SetVelocity.assert_not_called()
    card._on_message(frame(9, vx=0., wz=.2, source="custom_relay",
                           format="control/velocity", resource="base"))
    client.SetVelocity.assert_called_once()


@pytest.mark.parametrize("active, ret", [(False, 0), (True, 0), (True, 3104)])
def test_interrupt_fences_velocity_even_when_the_stream_lock_is_busy(wall, monkeypatch, active, ret):
    card, client = open_card()
    if active:
        card._on_message(frame())
        client.SetVelocity.assert_called_once()
    client.StopMove.side_effect = [ret, 3104 if ret == 0 else 0]
    duration = card._lease_duration
    requested = threading.Event()
    lock = card._stream_lock

    class Gate:
        def __enter__(self):
            if threading.current_thread() is pause:
                requested.set()
            lock.acquire()

        def __exit__(self, *args):
            lock.release()

    pause = threading.Thread(target=card.pause_for_interrupt)

    def delay(cap):
        pause.start()
        assert requested.wait(2)
        return duration(cap)

    monkeypatch.setattr(card, "_stream_lock", Gate())
    monkeypatch.setattr(card, "_lease_duration", delay)
    card._on_message(frame(2))
    pause.join(2)
    assert not pause.is_alive()
    assert client.SetVelocity.call_count == int(active)
    client.StopMove.assert_called_once()
    result = card._info()
    assert result["last_stop_ret"] == ret
    if ret:
        assert card.dispatch("resume", {})["code"] == "STOP_UNCONFIRMED"
    else:
        assert result["state"] == "paused"



def test_rejected_config_cannot_persist_disabled_standing_check(wall):
    card, client = open_card()
    card._on_message(frame())
    client.StopMove.return_value = 9
    result = card.dispatch("config", {"require_standing": False, "rotate_only": True})
    assert result["code"] == "STOP_UNCONFIRMED"
    assert card._info()["require_standing"]
    assert not card._info()["rotate_only"]
    client.StopMove.return_value = 0
    card.dispatch("stop", {})
    card.dispatch("start", {"input_topic": TOPIC})
    card._fsm_reader = lambda: {}
    wall.ms += 1
    card._on_message(frame())
    assert client.SetVelocity.call_count == 1


def test_same_topic_start_never_holds_state_lock_during_brake():
    card, client = open_card()
    card._on_message(frame())
    observed = threading.Event()

    def read_state():
        with card._lock:
            observed.set()

    observer = threading.Thread(target=read_state)

    def brake():
        observer.start()
        return 0 if observed.wait(1.) else 9

    client.StopMove.side_effect = brake
    result = card.dispatch("start", {"input_topic": TOPIC, "rotate_only": True})
    observer.join(2.)
    assert result["state"] == "ready" and result["rotate_only"]
    client.StopMove.assert_called_once()
    assert not observer.is_alive()


@pytest.mark.parametrize("stop_code", [0, 9])
def test_arriving_frame_checks_expiry_before_overwriting_lease(stop_code):
    card, client = open_card()
    now = 1000
    card._sink._clock = lambda: now
    card._on_message(frame())
    client.StopMove.return_value = stop_code
    now += 201
    card._on_message(frame(2))
    client.StopMove.assert_called_once()
    assert client.SetVelocity.call_count == (2 if stop_code == 0 else 1)
    vx, vy, wz, duration = client.SetVelocity.call_args.args
    assert vx == pytest.approx(0.15)
    assert 0 < duration <= 0.2


@pytest.mark.parametrize("dry", [True, False])
def test_stale_timer_after_switch_or_resume_cannot_brake_idle_base(dry):
    card, client = open_card(dry)
    now = 1000
    card._sink._clock = lambda: now
    card._on_message(frame())
    if dry:
        assert card.dispatch("config", {"dry_run": False})["ok"]
    else:
        card.dispatch("pause", {})
        card.dispatch("resume", {})
    now += 201
    card._tick()
    assert client.StopMove.call_count == (0 if dry else 1)


@pytest.mark.parametrize("fields", [
    {"source": "mcp__actucore__navi_head"}, {"frame": "map"},
    {"control_interface": {"frame": "map"}}, {"seq": 10 ** 350},
    {"stamp_ms": 10 ** 350}, {"vx": 10 ** 350},
])
def test_invalid_first_frame_never_moves(fields):
    card, client = open_card()
    card._on_message(frame(**fields))
    client.SetVelocity.assert_not_called()
    client.StopMove.assert_not_called()


def test_same_topic_twice_is_still_two_connections():
    card, _ = open_card()
    card.dispatch("stop", {})
    result = card.dispatch("start", {"input_topic": TOPIC, "input_topics": [TOPIC, TOPIC]})
    assert result["state"] == "error"


def test_failed_handoff_blocks_both_owners_but_not_stop_or_emergency(monkeypatch):
    card, client = open_card()
    card._on_message(frame())
    client.StopMove.return_value = 9
    check_blocked_handoff(monkeypatch, card, client)


@pytest.mark.parametrize("reply", [
    {"state": "running"}, {"state": "ready", "ok": True}, {},
    {"state": "paused", "ok": False}, {"state": "idle", "stop_fault": True},
    {"state": "paused", "error": "not confirmed"}, None,
])
def test_unconfirmed_pause_reply_cannot_handoff_to_either_owner(monkeypatch, reply):
    card = Mock()
    card.pause_for_handoff.return_value = reply
    check_blocked_handoff(monkeypatch, card, Mock())
    assert card.pause_for_handoff.call_count >= 3
    assert all(not call.args and not call.kwargs for call in card.pause_for_handoff.call_args_list)
    card.dispatch.assert_not_called()


def attached_loco(monkeypatch, card, client):
    src = (BASE / "device.py").read_text(encoding="utf-8")
    tree = ast.parse(src)
    tree.body = [node for node in tree.body if isinstance(node, ast.ClassDef)
                 and node.name == "LocoPlugin"]
    env = {"_SMS": Mock()}
    monkeypatch.setitem(sys.modules, "loco_servo", servo)
    exec(compile(tree, "device.py", "exec"), env)
    loco = env["LocoPlugin"].__new__(env["LocoPlugin"])
    loco._smart_motion = Mock()
    loco._smart_motion.stop.return_value = {"ret": 0, "state": "idle"}
    loco._fallback_motion = loco._slam_client = None
    loco._client = client
    loco.set_loco_servo(card)
    return loco


def check_blocked_handoff(monkeypatch, card, client):
    loco = attached_loco(monkeypatch, card, client)
    assert "error" in loco.dispatch("move", {"vx": .2})
    loco._smart_motion.move.assert_not_called()
    assert "error" in loco.dispatch("switch_mode_expert", {"fsm_id": 500})
    client.SetFsmId.assert_not_called()
    from unitree.g1.loco_relative_move import LocoRelativeMovePlugin
    backend = Mock()
    check = Mock()
    point = LocoRelativeMovePlugin({}, backend, Mock(), can_start=check)
    point.set_loco_servo(card)
    assert "error" in point.dispatch("move", {"x": .5})
    check.assert_not_called()
    backend.command.assert_not_called()
    assert point.active is None
    loco.dispatch("stop_move", {})
    loco._smart_motion.stop.assert_called_once()
    loco.dispatch("emergency_stop", {})
    client.Damp.assert_called_once()


@pytest.mark.parametrize("backend", ["smart", "fallback", "direct"])
@pytest.mark.parametrize("ack", [(0, "{}"), (9, "{}"), (False, ""), None, TimeoutError("nav timeout")])
def test_stop_move_pauses_injected_slam_once_per_request(monkeypatch, backend, ack):
    loco = attached_loco(monkeypatch, None, Mock())
    slam = loco._slam_client = Mock()
    slam.PauseNav.side_effect = [ack, ack]
    if backend == "direct":
        loco._smart_motion = None
        stop = loco._client.StopMove
        stop.return_value = 0
    else:
        if backend == "fallback":
            loco._smart_motion = None
            loco._fallback_motion = Mock()
        stop = (loco._smart_motion or loco._fallback_motion).stop
        stop.return_value = {"ret": 0, "state": "idle"}
    for count in (1, 2):
        result = loco.dispatch("stop_move", {})
        assert stop.call_count == slam.PauseNav.call_count == count
        assert result["ret"] == 0
        if isinstance(ack, tuple) and type(ack[0]) is int and ack[0] == 0:
            assert result["nav_pause"] == {"ret": 0, "status": "paused"}
        else:
            assert result["nav_pause"]["status"] == "unconfirmed"
            assert "PauseNav" in result["nav_pause"]["error"]
    slam.ResumeNav.assert_not_called()
    if loco._smart_motion:
        loco._smart_motion.pause_nav.assert_not_called()
        loco._smart_motion.resume_nav.assert_not_called()


@pytest.mark.parametrize("with_slam", [True, False])
def test_backend_exception_does_not_lose_servo_or_nav_result(monkeypatch, with_slam):
    card, sdk = open_card()
    sdk.StopMove.return_value = 9
    loco = attached_loco(monkeypatch, card, Mock())
    loco._smart_motion.stop.side_effect = TimeoutError("stop timeout")
    if with_slam:
        loco._slam_client = Mock()
        loco._slam_client.PauseNav.side_effect = TimeoutError("nav timeout")
    reply = loco.dispatch("stop_move", {})
    assert "stop timeout" in reply["error"] and reply["state"] == "stop_failed"
    assert reply["servo_pause_error"]["servo"]["code"] == "STOP_UNCONFIRMED"
    if with_slam:
        loco._slam_client.PauseNav.assert_called_once()
        assert "nav timeout" in reply["nav_pause"]["error"]
    else:
        assert "nav_pause" not in reply
    loco._smart_motion.stop.assert_called_once()
    loco._smart_motion.pause_nav.assert_not_called()
    sdk.StopMove.assert_called_once()
    sdk.SetVelocity.assert_not_called()


def test_smart_stop_only_falls_back_to_main_slam_before_enqueue(monkeypatch):
    monkeypatch.syspath_prepend(str(BASE))
    import safety_harness
    proxy = safety_harness.SmartMotionProxy.__new__(safety_harness.SmartMotionProxy)
    proxy._req_lock, proxy._dispatch_lock = threading.Lock(), threading.Lock()
    proxy._req_counter, proxy._pending = 0, {}
    sent = []
    proxy._cmd_queue = SimpleNamespace(put=sent.append)
    loco = attached_loco(monkeypatch, None, Mock())
    loco._smart_motion = proxy
    def wait_for_result(timeout):
        assert 0 < timeout <= 15.
        if len(sent) == 1:
            raise safety_harness.queue.Empty
        return {"ret": 7, "state": "stop_failed", "error": "StopMove failed",
                "nav_pause": {"ret": 0, "status": "paused"}}

    monkeypatch.setattr(safety_harness, "queue", SimpleNamespace(
        Empty=safety_harness.queue.Empty, Queue=lambda maxsize: SimpleNamespace(get=wait_for_result)))
    loco._slam_client = Mock()
    loco._slam_client.PauseNav.return_value = (0, "")
    for req_id in (1, 2):
        reply = loco.dispatch("stop_move", {})
        assert sent[-1] == {"method": "stop", "_req_id": f"req_{req_id}",
                            "reason": "command", "pause_navigation": True}
        assert not proxy._pending and len(sent) == req_id
        loco._slam_client.PauseNav.assert_not_called()
        if req_id == 1:
            assert "timeout" in reply["error"] and reply["nav_pause"]["status"] == "unconfirmed"
        else:
            assert reply["ret"] == 7 and reply["nav_pause"]["status"] == "paused"
    # Startup/shutdown IPC failure cannot suppress SLAM or queue a retry.
    proxy._cmd_queue = Mock()
    proxy._cmd_queue.put.side_effect = OSError("queue closed")
    reply = loco.dispatch("stop_move", {})
    assert "queue closed" in reply["error"] and reply["nav_pause"]["status"] == "paused"
    assert not proxy._pending
    loco._slam_client.PauseNav.assert_called_once()
    proxy._cmd_queue.put.assert_called_once()


@pytest.mark.parametrize("backend", ["smart", "fallback", "direct"])
@pytest.mark.parametrize("ret", [0, 7])
def test_stop_move_reports_unconfirmed_servo_and_still_stops_backend(monkeypatch, backend, ret):
    card, sdk = open_card()
    card._on_message(frame())
    sdk.StopMove.return_value = 9
    client = Mock()
    loco = attached_loco(monkeypatch, card, client)
    reply = {"ret": ret, "state": "idle" if ret == 0 else "stop_failed"}
    if ret:
        reply["error"] = "backend stop failed"
    if backend == "smart":
        stop = loco._smart_motion.stop
        stop.return_value = dict(reply)
    else:
        loco._smart_motion = None
        if backend == "fallback":
            loco._fallback_motion = Mock()
            stop = loco._fallback_motion.stop
            stop.return_value = dict(reply)
        else:
            stop = client.StopMove
            stop.return_value = ret
    result = loco.dispatch("stop_move", {})
    sdk.StopMove.assert_called_once()
    stop.assert_called_once()
    assert result["ret"] == ret and result["state"] == reply["state"]
    if ret:
        if backend == "direct":
            assert "code=7" in result["error"]
        else:
            assert result["error"] == reply["error"]
    assert result["servo_pause_error"]["servo"]["code"] == "STOP_UNCONFIRMED"
    assert card.dispatch("resume", {})["code"] == "STOP_UNCONFIRMED"
    card._on_message(frame(2))
    sdk.SetVelocity.assert_called_once()


@pytest.mark.parametrize("action", ["emergency_stop", "switch_mode"])
@pytest.mark.parametrize("ret", [0, 7, None, False, TimeoutError("damp timeout")])
def test_emergency_reports_both_unconfirmed_pause_and_damp(monkeypatch, action, ret):
    card, sdk = open_card()
    card._on_message(frame())
    sdk.StopMove.return_value = 9
    client = Mock()
    client.Damp.side_effect = [ret]
    loco = attached_loco(monkeypatch, card, client)
    args = {"mode": "emergency_stop"} if action == "switch_mode" else {}
    result = loco.dispatch(action, args)
    sdk.StopMove.assert_called_once()
    client.Damp.assert_called_once_with()
    assert result["mode"] == "emergency_stop"
    assert result["servo_pause_error"]["servo"]["code"] == "STOP_UNCONFIRMED"
    if isinstance(ret, Exception):
        assert result["ret"] is None and "damp timeout" in result["error"]
    elif type(ret) is int and ret == 0:
        assert result["ret"] == 0 and "warning" in result and "error" not in result
    else:
        assert result["ret"] is ret and "Damp" in result["error"]
    assert card.dispatch("resume", {})["code"] == "STOP_UNCONFIRMED"
    card._on_message(frame(2))
    sdk.SetVelocity.assert_called_once()


@pytest.mark.parametrize("pause", [{"state": "paused"}, TimeoutError("pause timeout")])
def test_emergency_damp_even_if_pause_raises(monkeypatch, pause):
    card, client = Mock(), Mock()
    card.pause_for_handoff.side_effect = [pause]
    client.Damp.return_value = 0
    loco = attached_loco(monkeypatch, card, client)
    result = loco.dispatch("emergency_stop", {})
    card.pause_for_handoff.assert_called_once_with()
    card.dispatch.assert_not_called()
    client.Damp.assert_called_once_with()
    assert result["ret"] == 0 and result["mode"] == "emergency_stop"
    if isinstance(pause, Exception):
        assert "pause timeout" in result["servo_pause_error"]["error"]
    else:
        assert "servo_pause_error" not in result


@pytest.mark.parametrize("ret", [False, None])
def test_direct_stop_requires_integer_zero_after_confirmed_pause(monkeypatch, ret):
    card, _ = open_card()
    client = Mock()
    client.StopMove.return_value = ret
    loco = attached_loco(monkeypatch, card, client)
    loco._smart_motion = None
    result = loco.dispatch("stop_move", {})
    client.StopMove.assert_called_once()
    assert result["state"] == "stop_failed"
    assert result["ret"] is ret and "error" in result
    assert "servo_pause_error" not in result


@pytest.mark.parametrize("dry", [False, True])
@pytest.mark.parametrize("fields", [
    {"ttl_ms": 5}, {"ttl_ms": 100}, {"ttl_ms": 149.9}, {"obs_stamp_ms": 999649},
])
def test_short_lease_refuses_without_claiming_seq_or_extending_motion(monkeypatch, dry, fields):
    _mock_wall(monkeypatch, lambda: 1000.)
    card, client = open_card(dry)
    card._sink._clock = lambda: 4000  # No SDK wait in this exact 150 ms boundary check.
    card._on_message(frame())
    card._on_message(frame(999, **fields))
    assert card._info()["last"]["verdict"] == "REFUSED"
    assert client.SetVelocity.call_count == (0 if dry else 1)
    assert client.StopMove.call_count == (0 if dry else 1)
    card._on_message(frame(2, ttl_ms=150))
    assert card._info()["last_twist"] == [0.15, 0., 0.]
    assert card._info()["last"]["seq"] == 2
    if not dry:
        assert client.SetVelocity.call_args.args[3] == 0.15
    card._on_message(frame(3, vx=0., ttl_ms=5))
    assert card._info()["last"]["seq"] == 3
    assert client.StopMove.call_count == (0 if dry else 2)


def test_fractional_wall_age_cannot_round_up_to_sdk_minimum(wall):
    card, client = open_card()
    card._sink._clock = lambda: 4000
    wall.ms += .25
    card._on_message(frame(1, ttl_ms=150))
    assert card._info()["last"]["verdict"] == "REFUSED"
    client.SetVelocity.assert_not_called()
    card._on_message(frame(1, ttl_ms=150.25))
    client.SetVelocity.assert_called_once()
    assert client.SetVelocity.call_args.args[3] == .15


def test_lease_rechecked_after_sdk_lock_and_brake_failure_latches(monkeypatch):
    now = [1000.]
    _mock_wall(monkeypatch, lambda: now[0])
    card, client = open_card()
    card._on_message(frame())
    client.StopMove.return_value = 9

    class DelayedLock:
        def __enter__(self):
            now[0] += 0.051

        def __exit__(self, *_):
            pass

    card._sdk_lock = DelayedLock()
    card._on_message(frame(2))
    client.StopMove.assert_called_once()
    assert card._info()["stop_fault"]
    assert card._info()["dropped_brake_requests"] == 0
    card._on_message(frame(3))
    client.SetVelocity.assert_called_once()


@pytest.mark.parametrize("fields", [
    {"source": "mcp__actucore__renamed_head"}, {"source": "other_head"},
    {"format": "control/head_velocity"},
    {"control_interface": {"format": "control/head_velocity"}},
    {"control_interface": {"joint_names": ["yaw", "pitch"]}},
    {"control_interface": {"units": {"angular": "deg/s"}}},
])
def test_wrong_port_or_descriptor_cannot_bind_first_sender(fields):
    card, client = open_card()
    card._on_message(frame(999, **fields))
    assert card._info()["source"] == ""
    assert card._info()["last"]["verdict"] == "REFUSED"
    client.SetVelocity.assert_not_called()
    card._on_message(frame(format="control/velocity", control_interface=servo.build_descriptor()))
    client.SetVelocity.assert_called_once()


@pytest.mark.parametrize("args", [
    {"input_topic": "/actucore/renamed/head_cmd"},
    {"input_topics": ["/actucore/navi/head_cmd"]},
    {"input_topic": TOPIC, "input_format": "control/head_velocity"},
])
def test_miswired_start_preserves_dry_subscription(args):
    card, client = open_card(True)
    result = card.dispatch("start", dict(args, dry_run=False))
    assert result["state"] == "error"
    if "input_format" in args:
        assert "input_format" in result["message"] and "control/velocity" in result["message"]
    assert "head_cmd" in result["message"] and "control/head_velocity" in result["message"]
    assert "control/velocity" in result["message"]
    card._open.assert_called_once()
    card._on_message(frame())
    assert card._info()["dry_run"]
    client.SetVelocity.assert_not_called()


def test_fresh_start_cannot_claim_ready_if_toggle_faults():
    card, client = open_card(True)
    card.dispatch("stop", {})
    card._close_node = Mock()

    def fail(_):
        card._stop_fault = True
        return card._fault_reply()

    card._apply_toggles = fail
    reply = card.dispatch("start", {"input_topic": TOPIC, "dry_run": False})
    assert reply["code"] == "STOP_UNCONFIRMED" and reply["state"] == "error"
    assert card._stop_fault and not card._running and card._sink is None
    card._close_node.assert_called_once()
    client.SetVelocity.assert_not_called()


def test_frame_never_queries_slow_arbitration_and_live_config_is_guarded(wall):
    card, client = open_card(True)
    card._on_message(frame(0))
    assert card._info()["last_twist"] == [.15, 0., 0.]
    card._can_start = Mock(return_value={"available": False})
    assert card.dispatch("config", {"dry_run": False})["state"] == "error"
    assert card._info()["dry_run"]
    card._can_start.return_value = {"available": True}
    assert card.dispatch("config", {"dry_run": False})["ok"]
    assert card._info()["last_twist"] is None
    card._can_start.reset_mock()
    wall.ms += 1
    card._on_message(frame())
    card._on_message(frame(2, vx=0.))
    card._can_start.assert_not_called()
    client.SetVelocity.assert_called_once()
    client.StopMove.assert_called_once()


@pytest.mark.parametrize("action, args, state", [
    ("start", {"input_topic": TOPIC}, "ready"), ("resume", {}, "running"),
    ("config", {"dry_run": False}, "running"),
])
def test_idle_watchdog_strike_does_not_cancel_arbitration(wall, action, args, state):
    card, client = open_card(dry=action == "config")
    sink = card._sink
    sink._clock = lambda: wall.ms
    card._on_message(frame())
    wall.ms += 200
    card._tick()  # The command expired, any live motion has already braked.
    calls = list(client.method_calls)
    assert client.StopMove.call_count == (0 if action == "config" else 1)

    def query():
        wall.ms += 100
        card._tick()  # First 300 ms strike, no further motion to stop.
        return {"available": True}

    card._can_start = query
    result = card.dispatch(action, args)
    assert sink.stats()["watchdog_strikes"] == 1 and not sink.stats()["stood_down"]
    assert result["state"] == state and not result["dry_run"]
    assert client.method_calls == calls
    wall.ms += 1
    card._on_message(frame(2))
    assert client.SetVelocity.call_args.args[0] == pytest.approx(.15)


def test_idle_watchdog_escalation_still_invalidates_pending_live_enable(wall):
    card, client = open_card(dry=True)
    sink = card._sink
    sink._clock = lambda: wall.ms
    card._on_message(frame(vx=0.))
    for strike in range(1, 5):
        wall.ms += 300
        card._tick()
        assert sink.stats()["watchdog_strikes"] == strike and not sink.stats()["stood_down"]

    def query():
        wall.ms += 300
        card._tick()
        return {"available": True}

    card._can_start = query
    assert card.dispatch("config", {"dry_run": False})["state"] == "error"
    assert sink.stats()["watchdog_strikes"] == 5 and sink.stats()["stood_down"]
    assert card.dispatch("info", {})["dry_run"] and not client.method_calls


@pytest.mark.parametrize("interrupt", ["pause", "watchdog"])
def test_pending_arbitration_never_delays_braking_or_overrides_it(interrupt):
    card, client = open_card()
    now = 1000
    card._sink._clock = lambda: now
    card._on_message(frame())
    now += 201
    from unitree.g1.loco_relative_move import LocoRelativeMovePlugin
    point = LocoRelativeMovePlugin({}, Mock(), Mock())
    point.set_loco_servo(card)
    entered, release, stopped = threading.Event(), threading.Event(), threading.Event()
    client.StopMove.side_effect = lambda: stopped.set() or 0

    def slow_ipc():
        entered.set()
        assert release.wait(3.)
        return {"available": True}

    card._can_start = slow_ipc
    answers = []
    starting = threading.Thread(target=lambda: answers.append(
        point.dispatch_base(card, "start", {"input_topic": TOPIC, "rotate_only": True})))
    brake = threading.Thread(target=card._tick if interrupt == "watchdog" else
                             lambda: point.dispatch_base(card, "pause", {}))
    starting.start()
    try:
        assert entered.wait(1.)
        brake.start()
        assert stopped.wait(1.), "StopMove blocked behind get_state IPC"
    finally:
        release.set()
        starting.join(2.)
        if brake.ident:
            brake.join(2.)
    assert not starting.is_alive() and not brake.is_alive()
    assert answers[0]["state"] == "error"
    assert not card._info()["rotate_only"]
    client.StopMove.assert_called_once()


def test_rejection_and_pause_preserve_sequence_until_explicit_restart(wall):
    card, client = open_card()
    owner = card._sink
    card._on_message(frame(10))
    holder = owner.stats()["holder"]
    card._on_message(frame(999, vx=4.))
    assert card._info()["last"]["verdict"] == "REJECTED"
    assert owner.stats()["counters"]["rejected"] == 1
    assert holder and owner.stats()["holder"] == holder
    card._on_message(frame(11))
    assert client.SetVelocity.call_count == 2
    assert client.SetVelocity.call_args.args[0] == pytest.approx(.15)
    card.dispatch("pause", {})
    card.dispatch("resume", {})
    wall.ms += 1
    card._on_message(frame(1))
    card._on_message(frame(12, source="another"))
    assert client.SetVelocity.call_count == 2
    card.dispatch("stop", {})
    card.dispatch("start", {"input_topic": TOPIC})
    assert card._info()["last"] is None
    wall.ms += 1
    card._on_message(frame(99), owner)
    assert client.SetVelocity.call_count == 2
    card._on_message(frame(1))
    assert client.SetVelocity.call_count == 3
    assert client.SetVelocity.call_args.args[0] == pytest.approx(.15)


@pytest.mark.parametrize("dry", [False, True])
def test_repeated_pause_preserves_stop_receipt_without_reissuing(dry):
    card, client = open_card(dry=dry)
    card._on_message(frame())
    first = card.dispatch("pause", {})
    again = card.dispatch("pause", {})
    assert first["state"] == again["state"] == "paused"
    assert first.keys() == again.keys()
    assert first["last_stop_ret"] == again["last_stop_ret"] == (None if dry else 0)
    assert client.StopMove.call_count == (0 if dry else 1)


def test_repeated_pause_invalidates_a_pending_resume():
    card, client = open_card()
    card._on_message(frame())
    assert card.dispatch("pause", {})["state"] == "paused"

    def interrupted_query():
        assert card.dispatch("pause", {})["state"] == "paused"
        return {"available": True}

    card._can_start = interrupted_query
    assert card.dispatch("resume", {})["state"] == "error"
    card._on_message(frame(2))
    client.SetVelocity.assert_called_once()
    client.StopMove.assert_called_once()


def test_interrupt_uses_bound_pause_and_never_calls_peer_dispatch(monkeypatch):
    from unitree.g1.loco_relative_move import LocoRelativeMovePlugin
    card, client = open_card()
    card._on_message(frame())
    point = LocoRelativeMovePlugin({}, Mock(), Mock())
    point.set_loco_servo(card)
    monkeypatch.setattr(card, "dispatch", Mock(side_effect=AssertionError("indirect interrupt")))
    assert point.dispatch_base(card, "pause", {})["state"] == "paused"
    client.StopMove.assert_called_once()
    card.dispatch.assert_not_called()


def test_first_start_with_toggle_rearms_once_and_fences_same_ms(wall, monkeypatch):
    client = Mock()
    client.SetVelocity.return_value = 0
    card = servo.G1LocoServoPlugin({"dry_run": True}, "g1", Mock(), client,
                                  lambda: {"ts": time.time(), "fsm_id": 500})
    card._open = Mock()
    rearm = Mock(wraps=card._rearm)
    monkeypatch.setattr(card, "_rearm", rearm)
    assert card.dispatch("start", {"input_topic": TOPIC, "dry_run": False})["state"] == "ready"
    assert card.dispatch("config", {"dry_run": False})["ok"]
    rearm.assert_called_once()
    card._on_message(frame())
    client.SetVelocity.assert_not_called()
    wall.ms += 1
    card._on_message(frame())
    client.SetVelocity.assert_called_once()


@pytest.mark.parametrize("transition", ["enable", "resume", "restart"])
@pytest.mark.parametrize("fraction", [0., .75])
def test_delayed_higher_sequence_in_transition_millisecond_is_rejected(wall, transition, fraction):
    wall.ms += fraction
    card, client = open_card(dry=transition == "enable")
    delayed = frame(2)
    card._on_message(frame(1))
    assert card._info()["last"]["seq"] == 1
    if transition == "enable":
        assert card.dispatch("config", {"dry_run": False})["ok"]
    elif transition == "resume":
        assert card.dispatch("pause", {})["state"] == "paused"
        assert card.dispatch("resume", {})["state"] == "running"
    else:
        assert card.dispatch("stop", {})["state"] == "idle"
        assert card.dispatch("start", {"input_topic": TOPIC})["state"] == "ready"
    calls = list(client.method_calls)
    card._on_message(delayed)
    assert card._info()["last"]["verdict"] == "REJECTED"
    assert client.method_calls == calls
    wall.ms = int(wall.ms) + 1
    card._on_message(frame(2))
    assert card._info()["last"]["seq"] == 2
    assert len(client.method_calls) == len(calls) + 1
    assert client.SetVelocity.call_args.args[0] == pytest.approx(.15)


@pytest.mark.parametrize("echo", [False, True])
@pytest.mark.parametrize("fields", [
    {"frame_id": "map"}, {"units": {"linear": "cm/s"}}, {"units": {"angular": "deg/s"}},
    {"units": {"time": "ms"}}, {"dof": 4}, {"mode": "joint_position"},
    {"resource": "head"}, {"groups": [{"resource": "head"}]},
    {"groups": [{"resource": "base"}, {"resource": "arm"}]},
    {"groups": ["base"]}, {"groups": None},
])
def test_conflicting_wire_declaration_brakes_even_when_twist_is_finite(echo, fields):
    card, client = open_card()
    card._on_message(frame(1))
    card._on_message(frame(2, **({"control_interface": fields} if echo else fields)))
    assert card._info()["last"]["verdict"] == "REFUSED"
    client.SetVelocity.assert_called_once()
    client.StopMove.assert_called_once()
    good = dict(frame_id="base_link", units={"linear": "m/s", "angular": "rad/s", "time": "s"},
                resource="base", groups=[{"resource": "base"}])
    card._on_message(frame(2, **({"control_interface": good} if echo else good)))
    assert client.SetVelocity.call_count == 2
    assert client.SetVelocity.call_args.args[0] == pytest.approx(.15)


@pytest.mark.parametrize("ret", [0, 9])
def test_brake_publishes_one_coherent_result_under_state_lock(ret):
    card, client = open_card()
    card._on_message(frame(1))
    requested, finished = threading.Event(), threading.Event()
    client.StopMove.side_effect = lambda: requested.set() or ret

    def brake():
        with card._sdk_lock:
            card._brake()
        finished.set()

    worker = threading.Thread(target=brake)
    try:
        with card._lock:
            worker.start()
            assert requested.wait(1.), "StopMove must not wait for the status reader"
            assert not finished.wait(.05), "brake result written outside the state lock"
            assert card._active_motion and not card._stop_fault and not card._paused
            assert card._holds == 0 and card._last_stop_ret is None
    finally:
        worker.join(2.)
    assert finished.is_set()
    info = card._info()
    assert info["holds"] == 1 and info["last_stop_ret"] == ret
    assert info["stop_fault"] is bool(ret)
    assert info["state"] == ("paused" if ret else "running")
    assert card._active_motion is bool(ret)
    assert info["last_twist"] == ([.15, 0., 0.] if ret else [0., 0., 0.])


def test_sequence_binary64_magnitude_boundary_and_rejected_huge_values():
    card, client = open_card()
    card._on_message(frame(1 << 1023))
    assert card._info()["last"]["verdict"] == "REFUSED"
    client.SetVelocity.assert_not_called()
    largest = (1 << 1023) - 1
    card._on_message(frame(largest))
    assert card._info()["last"]["seq"] == largest
    client.SetVelocity.assert_called_once()


@pytest.mark.parametrize("field", ["seq", "vx", "stamp_ms", "ttl_ms", "obs_stamp_ms", "priority"])
def test_huge_wire_integer_brakes_without_consuming_next_sequence(field):
    card, client = open_card()
    card._on_message(frame())
    card._on_message(frame(**{"seq": 2, field: 10 ** 350}))
    assert card._info()["last"]["verdict"] == ("REFUSED" if field == "seq" else "REJECTED")
    client.SetVelocity.assert_called_once()
    client.StopMove.assert_called_once()
    card._on_message(frame(2))
    assert card._info()["last"]["seq"] == 2
    assert client.SetVelocity.call_args.args[0] == pytest.approx(.15)


def test_observation_budget_matches_the_parsed_descriptor(wall, monkeypatch):
    build = servo.build_descriptor

    def stricter_descriptor(*args, **kwargs):
        descriptor = build(*args, **kwargs)
        descriptor["rate"]["max_obs_age_ms"] = 400
        return descriptor

    monkeypatch.setattr(servo, "build_descriptor", stricter_descriptor)
    card, client = open_card()
    card._sink._clock = lambda: 4000
    card._on_message(frame(1, obs_stamp_ms=wall.ms - 251))
    client.SetVelocity.assert_not_called()
    assert card.dispatch("info", {})["last"]["verdict"] == "REFUSED"
    card._on_message(frame(1, obs_stamp_ms=wall.ms - 250))
    client.SetVelocity.assert_called_once()
    assert client.SetVelocity.call_args.args[3] == .15


def test_observation_reserves_minimum_duration_and_stale_feedback_brakes(wall):
    card, client = open_card()
    card._sink._clock = lambda: 4000
    card._on_message(frame(1, obs_stamp_ms=wall.ms - 350))
    assert client.SetVelocity.call_args.args[3] == .15
    card._on_message(frame(2, obs_stamp_ms=wall.ms - 351))
    assert card._info()["last"]["verdict"] == "REFUSED"
    for age in (600, 900):
        card._on_message(frame(2, obs_stamp_ms=wall.ms - age))
        assert card._info()["last"]["verdict"] == "DROPPED"
    client.SetVelocity.assert_called_once()
    client.StopMove.assert_called_once()
    card._on_message(frame(2))
    assert client.SetVelocity.call_count == 2
    assert client.SetVelocity.call_args.args[0] == pytest.approx(.15)


@pytest.mark.parametrize("fields,allowed", [
    ({"format": "control/velocity", "resource": "base"}, True),
    ({"format": "control/velocity"}, False),
    ({"resource": "base"}, False),
    ({"format": "control/velocity", "resource": "base", "frame": "head_link"}, False),
    ({"format": "control/velocity", "resource": "base", "control_interface": {"resource": "head"}}, False),
    ({"format": "control/velocity", "resource": "head"}, False),
    ({"format": "control/head_velocity", "resource": "base"}, False),
])
def test_unrelated_head_suffix_requires_both_base_markers_and_no_conflict(fields, allowed):
    card, client = open_card()
    card._on_message(frame(1, source="warehouse_head", **fields))
    assert client.SetVelocity.call_count == int(allowed)
    assert card._info()["source"] == ("warehouse_head" if allowed else "")


def test_known_head_sender_remains_blocked_even_with_an_inconsistent_base_label():
    card, client = open_card()
    for sender in ("mcp__actucore__navi_head", "navi_head"):
        card._on_message(frame(1, source=sender, format="control/velocity", resource="base"))
        assert card._info()["source"] == ""
    client.SetVelocity.assert_not_called()


def test_navi_unmarked_head_port_fallback_and_chassis_names():
    # Pin the wire names produced by Core f8079402 when the payload and start
    # request do not carry port formats. Both ports publish six-axis twist.
    card, client = open_card()
    assert card.dispatch("start", {"input_topic": "/actucore/navi/head_cmd"})["state"] == "error"
    for source in ("mcp__actucore__navi_head", "navi_head"):
        card._on_message(frame(1, vx=0., wz=.25, source=source))
        assert card._info()["last"]["verdict"] == "REFUSED"
        assert card._info()["source"] == ""
    client.SetVelocity.assert_not_called()
    card._on_message(frame(1, vx=0., wz=.25, source="mcp__actucore__navi"))
    client.SetVelocity.assert_called_once()
    assert client.SetVelocity.call_args.args[:3] == (0., 0., .25)


@pytest.mark.parametrize("wrong", [
    {"schema": "motus.control/2"},
    {"control_interface": {"control_interface": "motus.control/2"}},
])
def test_wrong_protocol_neither_binds_source_nor_consumes_sequence(wrong):
    card, client = open_card()
    card._on_message(frame(100, source="other", **wrong))
    assert card._info()["source"] == ""
    assert card._info()["last"]["verdict"] == ("REJECTED" if "schema" in wrong else "REFUSED")
    client.SetVelocity.assert_not_called()
    card._on_message(frame(1))
    card._on_message(frame(2, **wrong))
    client.SetVelocity.assert_called_once()
    client.StopMove.assert_called_once()
    card._on_message(frame(2))
    assert client.SetVelocity.call_count == 2
    assert client.SetVelocity.call_args.args[0] == .15


@pytest.mark.parametrize("shipped", [True, False])
def test_duration_default_matches_the_watchdog(wall, shipped):
    config = {}
    if shipped:
        config = yaml.safe_load((BASE / "config.yaml").read_text(encoding="utf-8"))["plugins"]["loco_servo"]
        assert config["cmd_duration_s"] == .3
    client = Mock()
    client.SetVelocity.return_value = 0
    card = servo.G1LocoServoPlugin(config, "g1", Mock(), client, lambda: {"ts": time.time(), "fsm_id": 500})
    card._open = Mock()
    start = card.dispatch("start", {"input_topic": TOPIC})
    card._sink._clock = lambda: 4000
    for reply in (start, card.dispatch("info", {})):
        assert reply["dry_run"] is True
        assert reply["cmd_duration_s"] == reply["cmd_duration_cap_s"] == .3
    card._on_message(frame(1, ttl_ms=300))
    client.SetVelocity.assert_not_called()
    assert card.dispatch("config", {"dry_run": False})["ok"]
    wall.ms += 1
    card._on_message(frame(2, ttl_ms=300))
    assert client.SetVelocity.call_args.args[3] == .3
    card._on_message(frame(3, ttl_ms=200))
    assert client.SetVelocity.call_args.args[3] == .2


@pytest.mark.parametrize("delay", ["lock", "log"])
def test_recovery_checks_remaining_lease_before_and_after_logging(wall, monkeypatch, delay):
    card, client = open_card()
    card._on_message(frame(1))
    card._on_watchdog()
    client.StopMove.assert_called_once()
    assert card._watchdog_held

    class SlowLock:
        def __enter__(self):
            wall.ms += 51

        def __exit__(self, *_):
            pass

    def slow_log(*args, **kwargs):
        wall.ms += 51

    with monkeypatch.context() as delayed:
        if delay == "lock":
            delayed.setattr(card, "_sdk_lock", SlowLock())
        announce = Mock(side_effect=slow_log if delay == "log" else None)
        delayed.setattr(servo, "print", announce, raising=False)
        card._on_message(frame(2))
        assert announce.call_count == (0 if delay == "lock" else 1)
    assert card._info()["last"]["verdict"] == "REFUSED"
    client.SetVelocity.assert_called_once()
    assert card._watchdog_held
    card._on_message(frame(3))
    assert client.SetVelocity.call_count == 2
    assert not card._watchdog_held


@pytest.mark.parametrize("configured", [.15, .3, .5, 1.])
def test_legacy_duration_stays_visible_alongside_the_actual_cap(wall, configured):
    client = Mock()
    client.SetVelocity.return_value = 0
    card = servo.G1LocoServoPlugin({"dry_run": False, "cmd_duration_s": configured},
                                  "g1", Mock(), client, lambda: {"ts": time.time(), "fsm_id": 500})
    card._open = Mock()
    start = card.dispatch("start", {"input_topic": TOPIC})
    card._sink._clock = lambda: 4000
    for reply in (start, card.dispatch("info", {})):
        assert reply["cmd_duration_s"] == configured
        assert reply["cmd_duration_cap_s"] == min(configured, .3)
    card._on_message(frame(1, ttl_ms=300))
    assert client.SetVelocity.call_args.args[3] == min(configured, .3)
    card._on_message(frame(2, ttl_ms=200))
    assert client.SetVelocity.call_args.args[3] == min(configured, .2)


def test_velocity_and_brake_timeouts_remain_latched_until_confirmed_stop():
    card, client = open_card()
    client.SetVelocity.side_effect = TimeoutError()
    client.StopMove.side_effect = [TimeoutError(), 0]
    card._on_message(frame())
    info = card._info()
    assert info["sdk_errors"] == 2 and info["stop_fault"] and info["state"] == "paused"
    assert info["last"]["verdict"] == "REFUSED" and "StopMove" in info["last"]["reason"]
    assert card.dispatch("resume", {})["code"] == "STOP_UNCONFIRMED"
    card._tick()
    card._on_message(frame(2))
    client.SetVelocity.assert_called_once()
    client.StopMove.assert_called_once()
    assert card.dispatch("stop", {})["state"] == "idle"
    assert not card._info()["stop_fault"]


def test_handoff_cannot_use_generic_dispatch_as_pause_confirmation(monkeypatch):
    # An incompatible peer must not let either owner proceed, even if
    # dispatch would report success. Emergency braking must still run.
    card = SimpleNamespace(dispatch=Mock(return_value={"state": "paused"}))
    check_blocked_handoff(monkeypatch, card, Mock())
    card.dispatch.assert_not_called()


@pytest.mark.parametrize("requested, capped", [(0.15, False), (0.3, False), (0.5, True), (1., True)])
def test_legacy_duration_warning_does_not_change_effective_lease(requested, capped):
    client = Mock()
    card = servo.G1LocoServoPlugin({"dry_run": True, "cmd_duration_s": requested},
                                  "g1", Mock(), client, lambda: {})
    card._open = Mock()
    start = card.dispatch("start", {"input_topic": TOPIC})
    assert start["state"] == "ready"
    for reply in (start, card.dispatch("info", {})):
        assert reply["cmd_duration_s"] == requested
        assert reply["cmd_duration_cap_s"] == min(requested, .3)
        warning = reply.get("cmd_duration_warning")
        if capped:
            assert warning and "cmd_duration_s" in warning and "0.3" in warning
            assert f"{requested:g}" in warning
        else:
            assert not warning
    client.SetVelocity.assert_not_called()


@pytest.mark.parametrize("failure", [
    "nav_unconfirmed", "timeout", "broken_queue", "no_result", "mixed_reply", "resume_timeout",
])
def test_isolated_navigation_blocks_other_base_tools_until_correlated_stop(monkeypatch, failure):
    import queue
    monkeypatch.syspath_prepend(str(BASE))
    from controlled_spatial import ControlledSpatialIsolatedProxy as Proxy

    bundle, proxy, peer = _isolated_bundle(Proxy)
    proxy._result_queue.get.side_effect = [
        {"id": 1, "result": {"error": "unknown tag"}},
        {"id": 2, "result": {"status": "navigating", "action_id": "A"}},
        {"nav_unconfirmed": {"id": 3, "result": {"status": "nav_unconfirmed", "error": "3104"}},
         "timeout": queue.Empty(), "broken_queue": EOFError(),
         "mixed_reply": {"id": 3, "result": {"status": "navigating", "error": "timeout"}},
         "resume_timeout": {"id": 3, "result": {"error": "ResumeNav failed"}},
         "no_result": {"id": 3, "result": None}}[failure],
        {"id": 3, "result": {"status": "stopped"}},
        {"id": 4, "result": {"status": "stopped", "error": "not confirmed"}},
        {"id": 5, "result": {"status": "stopped"}},
    ]

    def run(name, action):
        return bundle.dispatch(name, {"action": action})

    assert "error" in run("controlled_spatial", "navigate_to_tag")
    assert not proxy._nav_blocked.is_set()
    assert run("controlled_spatial", "navigate_to_pose")["action_id"] == "A"
    assert not proxy._nav_blocked.is_set()
    result = run("controlled_spatial", "resume_nav" if failure == "resume_timeout" else "navigate_to_pose")
    assert result["status"] == "nav_unconfirmed" and result["base_available"] is False
    assert proxy._nav_blocked.is_set()
    for name, action in (("loco", "move"), ("loco_relative_move", "move"),
                         ("loco_servo", "start"), ("loco_servo", "resume"),
                         ("waist", "rotate"), ("spatial", "navigate_to_pose"),
                         ("controlled_spatial", "resume_nav")):
        assert "stop_nav" in run(name, action)["error"]
    peer.dispatch.assert_not_called()
    assert proxy._command_queue.put.call_count == 3
    for name, action in (("loco", "stop_move"), ("smart_motion", "interrupt_motion"),
                         ("loco_servo", "pause"), ("loco_servo", "info")):
        assert run(name, action)["state"] == "ok"
    assert "error" in run("controlled_spatial", "stop_nav")
    assert "error" in run("loco", "move")
    assert run("controlled_spatial", "stop_nav")["status"] == "stopped"
    assert not proxy._nav_blocked.is_set()
    assert run("loco", "move")["state"] == "ok"


def _isolated_bundle(Proxy):
    tree = ast.parse((BASE / "main.py").read_text(encoding="utf-8"))
    tree.body = [n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == "G1DeviceBundle"]
    env = {"_lifecycle": lifecycle}
    exec(compile(tree, "main.py", "exec"), env)
    bundle = env["G1DeviceBundle"].__new__(env["G1DeviceBundle"])
    proxy = Proxy.__new__(Proxy)
    proxy._proc, proxy._command_queue, proxy._result_queue = Mock(), Mock(), Mock()
    proxy._proc.is_alive.return_value = True
    proxy._ipc_lock, proxy._request_id = threading.Lock(), 0
    proxy._nav_blocked = threading.Event()

    def tool(name):
        return {"type": "actuator", "name": name, "inputSchema": {"x-resource": "base"}}

    proxy._tools = [tool("controlled_spatial")]
    peer = SimpleNamespace(get_tools=lambda: [tool(n) for n in (
        "loco", "loco_relative_move", "loco_servo", "waist", "spatial", "smart_motion")],
        dispatch=Mock(return_value={"state": "ok"}))
    bundle._plugins = [proxy, peer]
    bundle._isolated_spatial = proxy
    bundle._navigation_handoff = threading.Lock()
    bundle._navigation_pending = False
    bundle._base_dispatches = 0
    return bundle, proxy, peer


@pytest.mark.parametrize("with_point", [True, False])
@pytest.mark.parametrize("action", ["navigate_to_pose", "navigate_to_tag", "resume_nav"])
def test_navigation_handoff_quiesces_running_stream_before_ipc(monkeypatch, action, with_point):
    monkeypatch.syspath_prepend(str(BASE))
    from controlled_spatial import ControlledSpatialIsolatedProxy
    bundle, proxy, _ = _isolated_bundle(ControlledSpatialIsolatedProxy)
    card, sdk = open_card()
    bundle._plugins = [proxy, card]
    bundle._loco_servo_plugin = card
    card._on_message(frame())
    sdk.SetVelocity.assert_called_once()
    sent, finish = threading.Event(), threading.Event()

    def wait_for_reply(timeout):
        sent.set()
        assert finish.wait(3)
        return {"id": 1, "result": {"status": "nav_unconfirmed", "error": "3104"}}

    if with_point:
        def enter_point(plugin, verb, args):
            if plugin is proxy:
                # Navigation already paused the stream, but the IPC request
                # has not yet been enqueued. Re-enter before the proxy flag.
                assert not proxy.navigation_blocked
                assert "error" in bundle.dispatch("loco_servo", {"action": "resume"})
                assert "error" in bundle.dispatch("controlled_spatial", {"action": "pause_nav"})
                proxy._command_queue.put.assert_not_called()
            return plugin.dispatch(verb, args)
        bundle._point_card = SimpleNamespace(dispatch_base=enter_point)
    proxy._result_queue.get.side_effect = wait_for_reply
    results = []
    runner = threading.Thread(target=lambda: results.append(
        bundle.dispatch("controlled_spatial", {"action": action})))
    runner.start()
    try:
        assert sent.wait(3)
        sdk.StopMove.assert_called_once()
        assert "error" in bundle.dispatch("loco_servo", {"action": "resume"})
        card._on_message(frame(2))
        sdk.SetVelocity.assert_called_once()
    finally:
        finish.set()
        runner.join(3)
    assert results[0]["status"] == "nav_unconfirmed"
    card._on_message(frame(3))
    sdk.SetVelocity.assert_called_once()
    assert "error" in bundle.dispatch("loco_servo", {"action": "resume"})


def test_navigation_handoff_refused_if_servo_stop_not_confirmed(monkeypatch):
    monkeypatch.syspath_prepend(str(BASE))
    from controlled_spatial import ControlledSpatialIsolatedProxy
    bundle, proxy, _ = _isolated_bundle(ControlledSpatialIsolatedProxy)
    card, sdk = open_card()
    bundle._loco_servo_plugin = card
    card._on_message(frame())
    proxy._result_queue.get.side_effect = EOFError()
    sdk.StopMove.return_value = 3104
    for _ in range(2):
        reply = bundle.dispatch("controlled_spatial", {"action": "navigate_to_pose"})
        assert "error" in reply
    proxy._command_queue.put.assert_not_called()
    sdk.StopMove.assert_called_once()


def test_navigation_handoff_cannot_overtake_peer_or_suppress_peer_diagnostics(monkeypatch):
    monkeypatch.syspath_prepend(str(BASE))
    from controlled_spatial import ControlledSpatialIsolatedProxy
    bundle, proxy, peer = _isolated_bundle(ControlledSpatialIsolatedProxy)

    def move(action, args):
        if action == "move":
            reply = bundle.dispatch("controlled_spatial", {"action": "navigate_to_pose"})
            assert "底盘正在交接" in reply["error"]
            assert bundle.dispatch("waist", {"action": "turn"}) == {"error": "peer busy"}
            assert bundle.dispatch("loco_servo", {"action": "pause"}) == {"state": "paused"}
            raise RuntimeError("interrupted move")
        return {"state": "paused"} if action == "pause" else {"error": "peer busy"}

    peer.dispatch.side_effect = move
    with pytest.raises(RuntimeError, match="interrupted move"):
        bundle.dispatch("loco", {"action": "move"})
    proxy._command_queue.put.assert_not_called()
    proxy._result_queue.get.return_value = {"id": 1, "result": {"status": "navigating", "action_id": "ok"}}
    reply = bundle.dispatch("controlled_spatial", {"action": "navigate_to_pose"})
    assert reply["action_id"] == "ok" and bundle._base_dispatches == 0


@pytest.mark.parametrize("motion", ["navigate_to_pose", "navigate_to_tag", "resume_nav"])
@pytest.mark.parametrize("outcome", ["ok", "lost_motion", "lost_pause", "bad_pause", "pause_error", "conflict"])
def test_inflight_isolated_pause_preserves_command_order(monkeypatch, motion, outcome):
    lost = outcome == "lost_motion"
    import queue
    monkeypatch.syspath_prepend(str(BASE))
    from controlled_spatial import ControlledSpatialIsolatedProxy
    bundle, proxy, peer = _isolated_bundle(ControlledSpatialIsolatedProxy)
    entered, finish = threading.Event(), threading.Event()
    pausing, paused = threading.Event(), threading.Event()
    pause_sent = threading.Event()
    results = {}
    request = proxy._command_queue.put
    def recv(timeout):
        cmd = request.call_args.args[0]
        if cmd["action"] == motion:
            entered.set()
            assert finish.wait(3)
            if lost:
                raise queue.Empty
            status = "resumed" if motion == "resume_nav" else "navigating"
            value = {"status": status, "action_id": "A"}
        elif cmd["action"] == "stop_nav":
            value = {"status": "stopped"}
        else:
            assert cmd["action"] == "pause_nav"
            pause_sent.set()
            assert paused.wait(3)
            if outcome == "lost_pause":
                raise queue.Empty
            value = {"bad_pause": None, "pause_error": {"error": "PauseNav failed"},
                     "conflict": {"status": "paused", "error": "3104"}}.get(outcome, {"status": "paused"})
        return {"id": cmd["id"], "result": value}
    proxy._result_queue.get.side_effect = recv
    dispatch = proxy.dispatch
    def observed(action, args):
        if action == "pause_nav":
            pausing.set()
        return dispatch(action, args)
    proxy.dispatch = observed
    def invoke(action):
        results[action] = bundle.dispatch("controlled_spatial", {"action": action})
    running = threading.Thread(target=invoke, args=(motion,))
    interrupt = threading.Thread(target=invoke, args=("pause_nav",))
    running.start()
    try:
        assert entered.wait(3)
        interrupt.start()
        assert pausing.wait(1) and request.call_count == 1
        assert "error" in bundle.dispatch("waist", {"action": "turn"})
        finish.set()
        running.join(3)
        assert not running.is_alive()
        if not lost:
            assert pause_sent.wait(3)
            assert "error" in bundle.dispatch("controlled_spatial", {"action": "pause_nav"})
            assert "error" in bundle.dispatch("loco", {"action": "move"})
            assert "error" in bundle.dispatch("controlled_spatial", {"action": "resume_nav"})
        peer.dispatch.assert_not_called()
    finally:
        finish.set()
        paused.set()
        running.join(3)
        if interrupt.ident is not None:
            interrupt.join(3)
    assert not interrupt.is_alive()
    uncertain = outcome != "ok"
    assert results["pause_nav"]["status"] == ("nav_unconfirmed" if uncertain else "paused")
    assert [c.args[0]["action"] for c in request.call_args_list] == ([motion] if lost else [motion, "pause_nav"])
    assert proxy.navigation_blocked is uncertain
    assert not bundle._navigation_pending and bundle._base_dispatches == 0
    if uncertain:
        assert bundle.dispatch("loco", {"action": "move"})["status"] == "nav_unconfirmed"
        peer.dispatch.assert_not_called()
        invoke("stop_nav")
        assert results["stop_nav"]["status"] == "stopped"
        assert not proxy.navigation_blocked
        assert bundle.dispatch("loco", {"action": "move"}) == {"state": "ok"}
