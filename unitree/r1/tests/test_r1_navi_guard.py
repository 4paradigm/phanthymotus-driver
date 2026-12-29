"""Offline Navi stream regressions. No ROS graph or hardware SDK."""
from __future__ import annotations

from functools import partial
import importlib.util
import json
from pathlib import Path
import sys
import time
import threading
from queue import Queue
from types import SimpleNamespace
from unittest.mock import Mock, patch

import pytest
import yaml

import common

BASE = Path(__file__).resolve().parents[1]
TOPIC = "/actucore/navi/cmd"
SPEC = importlib.util.spec_from_file_location("r1_navi_servo", BASE / "loco_servo.py")
servo = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(servo)


@pytest.fixture
def clock(monkeypatch):
    """Drive the producer, sink watchdog and RPC deadline with the same ticks."""
    class Clock:
        ms = 10000

        def time(self):
            return (1798300000000 + self.ms) / 1000

        def monotonic(self):
            return self.ms / 1000

        def monotonic_ns(self):
            return self.ms * 1_000_000

        def advance(self, ms):
            self.ms += ms

        def sleep(self, seconds):
            self.advance(round(seconds * 1000))

    clock = Clock()
    # No process-global time patch: pytest and IPC keep their own real clocks.
    monkeypatch.setitem(globals(), "time", clock)
    monkeypatch.setattr(servo, "ControlSink", partial(
        servo.ControlSink, clock=lambda: int(clock.monotonic() * 1000),
        wall_clock=lambda: int(clock.time() * 1000)))
    monkeypatch.setattr(servo, "time", clock)
    return clock


def frame(seq=1, vx=1.0, wz=0., **fields):
    now = int(time.time() * 1000)
    command = dict(schema="motus.control/1", mode="twist", dof=6,
                   values=[vx, 0., 0., 0., 0., wz], seq=seq, source="mcp__actucore__navi",
                   stamp_ms=now, obs_stamp_ms=now, ttl_ms=200, priority=50)
    command.update(fields)
    return SimpleNamespace(data=json.dumps(command))


def open_card(dry=False, *, advance=True):
    client = Mock()
    client.SetVelocity.return_value = client.StopMove.return_value = 0
    client.GetFsmId.return_value = (0, 811)
    card = servo.LocoServoPlugin({"dry_run": dry}, "r1", Mock(), client)
    card._open = Mock()
    assert card.dispatch("start", {"input_topic": TOPIC})["state"] == "running"
    # A real 10 Hz publisher advances beyond the activation millisecond.
    if advance:
        time.sleep(.002)
    return card, client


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


@pytest.mark.parametrize("args", [None, [], "bad", {"input_topic": TOPIC, "dry_run": None}])
def test_invalid_first_start_has_no_subscription(args):
    client = Mock()
    card = servo.LocoServoPlugin({}, "r1", Mock(), client)
    card._open = Mock()
    assert card.dispatch("start", args)["state"] == "error"
    card._open.assert_not_called()
    assert card._sink is None and card._dry_run
    assert not client.method_calls


@pytest.mark.parametrize("failure", ["reject", "exception", "invalid", "cleanup"])
def test_failed_start_rolls_back_toggles_and_removes_subscription(failure, clock, monkeypatch):
    client, executor, node = Mock(), Mock(), Mock()
    client.GetFsmId.return_value = (0, 811)
    card = servo.LocoServoPlugin({}, "r1", executor, client)
    original_config = card._config
    ticker = object()
    stale = []

    def bind(_topic):
        card._sub_node, card._ticker = node, ticker
        stale.append(card._sink)

    def reject(args):
        original_config(args)
        if failure == "exception":
            raise RuntimeError("config interrupted")
        if failure == "invalid":
            return None
        return {"ok": False, "state": "error", "message": "configuration rejected"}

    monkeypatch.setattr(card, "_open", bind)
    monkeypatch.setattr(card, "_config", reject)
    if failure == "cleanup":
        node.destroy_timer.side_effect = RuntimeError("timer cleanup failed")
    result = card.dispatch("start", {"input_topic": TOPIC, "dry_run": False, "rotate_only": True})
    assert result["state"] == "error" and result["ok"] is False
    if failure == "cleanup":
        assert "timer cleanup failed" in result["message"]
    node.destroy_timer.assert_called_once_with(ticker)
    executor.remove_node.assert_called_once_with(node)
    node.destroy_node.assert_called_once()
    assert card._sink is card._sub_node is card._ticker is None
    assert card._info()["state"] == "idle" and not client.method_calls
    monkeypatch.setattr(card, "_config", original_config)
    retry = card.dispatch("start", {"input_topic": TOPIC})
    assert retry["dry_run"] and not retry["rotate_only"]
    clock.advance(2)
    card._on_message(frame(), stale[0])
    assert not client.method_calls
    card._on_message(frame())
    assert card._info()["applied"] == 1
    client.SetVelocity.assert_not_called()


def test_slew_from_rest_valid_zero_axis_then_stop():
    card, client = open_card()
    for i in range(1, 5):
        card._on_message(frame(i))
    assert client.SetVelocity.call_args_list[0].args[0] == pytest.approx(0.4)
    assert client.SetVelocity.call_args.args[0] == pytest.approx(1.)
    card._on_message(frame(5, vx=0., wz=0.25))
    assert client.SetVelocity.call_args.args[:3] == (0., 0., 0.25)
    card._on_message(frame(6, vx=0.))
    assert client.SetVelocity.call_count == 5
    client.StopMove.assert_called_once()


@pytest.mark.parametrize("fields", [
    {"vx": 4.}, {"vx": True}, {"vx": float("nan")}, {"source": "another"},
    {"seq": 1}, {"seq": -1}, {"ttl_ms": 301}, {"obs_stamp_ms": None},
    {"obs_stamp_ms": 1}, {"stamp_ms": 10**15}, {"gripper": "bad"},
    {"values": [0., 0., 1., 0., 0., 0.]},
])
def test_rejected_command_cannot_be_slew_clamped_into_motion(fields):
    card, client = open_card()
    card._on_message(frame())
    card._on_message(frame(**{"seq": 2, **fields}))
    assert client.SetVelocity.call_count == 1
    client.StopMove.assert_called_once()
    assert card._info()["last"]["verdict"] == "REFUSED"


@pytest.mark.parametrize("ret", [9, False, None, TimeoutError()])
def test_unconfirmed_brake_needs_explicit_confirmed_stop(ret):
    card, client = open_card()
    card._on_message(frame())
    client.StopMove.side_effect = [ret, ret, 0]
    assert card.dispatch("pause", {})["state"] == "error"
    assert card._info()["state"] == "error"
    assert card.dispatch("resume", {})["state"] == "error"
    card._on_message(frame(2))
    assert client.SetVelocity.call_count == 1
    assert card.dispatch("stop", {})["state"] == "error"
    assert card._info()["state"] == "error"
    assert card.dispatch("start", {"input_topic": TOPIC})["state"] == "error"
    assert card.dispatch("stop", {})["state"] == "idle"
    assert card._info()["state"] == "idle"
    assert card.dispatch("start", {"input_topics": [TOPIC]})["state"] == "running"


def test_sdk_failure_is_not_an_applied_velocity():
    card, client = open_card()
    client.SetVelocity.side_effect = TimeoutError()
    card._on_message(frame())
    client.StopMove.assert_called_once()
    assert card._info()["last"]["verdict"] == "REFUSED"


@pytest.mark.parametrize("active", [False, True])
def test_bare_submit_cannot_advance_next_live_velocity(active, clock):
    card, client = open_card()
    if active:
        card._on_message(frame())
    card._sink.submit(json.loads(frame(2).data))
    assert card._info()["last"]["verdict"] == "REFUSED"
    assert client.SetVelocity.call_count == client.StopMove.call_count == int(active)
    clock.advance(2)
    card._on_message(frame(3))
    assert client.SetVelocity.call_count == int(active) + 1
    assert client.SetVelocity.call_args.args[0] == pytest.approx(.4)


def _exercise_idle_history(card, client, history):
    if history == "rejected":
        card._on_message(frame(vx=9.))
    elif history == "zero":
        card._on_message(frame())
        card._on_message(frame(2, vx=0.))
    elif history == "write_timeout":
        client.SetVelocity.side_effect = TimeoutError()
        card._on_message(frame())
    expected = int(history in ("zero", "write_timeout"))
    assert client.SetVelocity.call_count == client.StopMove.call_count == expected
    return expected


@pytest.mark.parametrize("history", ["unused", "rejected", "zero", "write_timeout"])
def test_config_without_an_outstanding_velocity_never_writes(history, clock):
    card, client = open_card()
    expected = _exercise_idle_history(card, client, history)
    client.StopMove.return_value = 9
    queued = frame(3, vx=0., wz=.6)
    assert card.dispatch("config", {"rotate_only": True, "require_standing": False})["ok"]
    card._on_message(queued)
    assert card._info()["last"]["verdict"] == "REFUSED"
    assert not card._info()["stop_fault"]
    assert client.SetVelocity.call_count == client.StopMove.call_count == expected
    # A fresh turn after reconfiguration still needs a confirmed brake.
    clock.advance(2)
    client.SetVelocity.side_effect = None
    card._on_message(frame(4, vx=0., wz=.6))
    assert client.SetVelocity.call_count == expected + 1
    assert card.dispatch("stop", {})["code"] == "STOP_UNCONFIRMED"
    assert client.StopMove.call_count == expected + 1
    assert not card.dispatch("config", {"rotate_only": False})["ok"]


@pytest.mark.parametrize("shutdown", [False, True])
@pytest.mark.parametrize("history", ["unused", "rejected", "zero", "write_timeout"])
def test_stop_without_an_outstanding_velocity_only_detaches(history, shutdown, clock):
    card, client = open_card()
    owner = card._sink
    card._sub_node = node = Mock()
    card._ticker = timer = object()

    class Proxy:
        GetFsmIdForServo = client.GetFsmId
        SetVelocity = client.SetVelocity
        StopMoveForServo = client.StopMove
        StopMove = Mock()

    card._client = Proxy()
    expected = _exercise_idle_history(card, client, history)
    client.StopMove.return_value = None if shutdown else 9
    if shutdown:
        card.stop()
    else:
        assert card.dispatch("stop", {})["state"] == "idle"
    assert card._info()["state"] == "idle" and not card.stop_fault
    assert card._sink is card._sub_node is card._ticker is None
    node.destroy_timer.assert_called_once_with(timer)
    card._executor.remove_node.assert_called_once_with(node)
    node.destroy_node.assert_called_once()
    state = card.dispatch("start", {"input_topic": TOPIC})["state"]
    assert state == ("error" if shutdown else "running")
    clock.advance(2)
    card._on_message(frame(3), owner)
    assert client.SetVelocity.call_count == client.StopMove.call_count == expected
    card._client.StopMove.assert_not_called()


@pytest.mark.parametrize("shutdown", [False, True])
def test_stop_retries_unconfirmed_brake_even_after_unknown_first_write(shutdown, clock):
    card, client = open_card()
    client.SetVelocity.side_effect = TimeoutError()
    client.StopMove.side_effect = [None, 9, 0]
    card._on_message(frame())
    assert card.stop_fault and card._info()["applied"] == 0
    client.StopMove.assert_called_once()
    if shutdown:
        card.stop()
    else:
        assert card.dispatch("stop", {})["code"] == "STOP_UNCONFIRMED"
    assert card.stop_fault and client.StopMove.call_count == 2
    assert card.dispatch("start", {"input_topic": TOPIC})["state"] == "error"
    assert card.dispatch("stop", {})["state"] == "idle"
    assert not card.stop_fault and client.StopMove.call_count == 3
    client.SetVelocity.assert_called_once()


@pytest.mark.parametrize("ret", [0, 3104])
def test_config_waits_for_first_live_write_and_brake_result(ret, clock):
    card, client = open_card()
    waiting = threading.Event()
    replies = []

    def change_config():
        waiting.set()
        replies.append(card.dispatch("config", {"dry_run": True}))

    edit = threading.Thread(target=change_config)

    def write(*args):
        edit.start()
        assert waiting.wait(timeout=2)
        return ret

    client.SetVelocity.side_effect = write
    client.StopMove.return_value = 9
    card._on_message(frame())
    edit.join(timeout=2)
    assert not edit.is_alive()
    assert replies[0]["code"] == "STOP_UNCONFIRMED"
    assert card._info()["last_ret"] == ret
    assert not card._info()["dry_run"]
    client.StopMove.assert_called_once()


def test_live_dry_handoff_brakes_and_discards_pre_resume_frames(clock):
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
    time.sleep(.002)
    card._on_message(frame(3))
    assert client.SetVelocity.call_args.args[0] == pytest.approx(0.4)


def test_timer_checks_expiry_and_ignores_previous_subscription(clock):
    card, client = open_card()
    old_sink = card._sink
    card._on_message(frame(ttl_ms=200))
    clock.advance(201)
    card._tick()
    client.StopMove.assert_called_once()
    card.dispatch("stop", {})
    card.dispatch("start", {"input_topic": "/updated"})
    card._on_message(frame(9), old_sink)
    assert client.SetVelocity.call_count == 1
    time.sleep(.002)
    card._on_message(frame())
    assert client.SetVelocity.call_count == 2


def driver_module(name):
    """Load the complete driver with only its external dependencies stubbed."""
    spec = importlib.util.spec_from_file_location("r1_test_" + name, BASE / (name + ".py"))
    module = importlib.util.module_from_spec(spec)
    ros = SimpleNamespace(executors=Mock())
    with pytest.MonkeyPatch.context() as mp:
        mp.setattr(common, "logsafe", Mock(), raising=False)
        for key, value in {
            spec.name: module,
            "rclpy": ros, "rclpy.executors": ros.executors,
            "rclpy.node": SimpleNamespace(Node=object), "rclpy.qos": Mock(),
            "std_msgs.msg": Mock(), "audio_msgs.msg": Mock(),
            "unitree_sdk2py.core.channel": Mock(),
            "unitree_sdk2py.g1.audio.g1_audio_client": Mock(),
            "unitree_sdk2py.h2.loco.h2_loco_client": Mock(),
            "rpc_proxy": rpc_module(),
        }.items():
            mp.setitem(sys.modules, key, value)
        spec.loader.exec_module(module)
    return module


@pytest.mark.parametrize("port, occupied", [(15702, True), (15702, False), (28124, False)])
def test_port_must_bind_before_plugins_and_registration(port, occupied, capsys):
    main = driver_module("main")
    server = Mock()
    server.__enter__ = Mock(return_value=server)
    server.__exit__ = Mock(return_value=False)
    bind = Mock(return_value=server)
    register, bundle, ros = Mock(), Mock(), Mock()
    main.ThreadingHTTPServer, main.rclpy = bind, ros
    main.threading, main.signal = Mock(), Mock()
    main.R1DeviceBundle, main._start_registration = bundle, register
    args = ({"mcp_port": port}, "offline", port, Mock())
    if occupied:
        bind.side_effect = OSError("address already in use")
        with pytest.raises(OSError, match="already in use"):
            main._run_bundle(*args)
        assert f"0.0.0.0:{port}" in capsys.readouterr().out
        register.assert_not_called()
        bundle.assert_not_called()
        ros.init.assert_not_called()
    else:
        main._run_bundle(*args)
        register.assert_called_once_with(port, "Unitree R1", "driver")
        server.serve_forever.assert_called_once()
        server.__exit__.assert_called_once()
        bundle.return_value.stop_all.assert_called_once()
    assert bind.call_args.args[0] == ("", port)


def test_bundle_registration_and_dispatch(monkeypatch):
    bundle = driver_module("main").R1DeviceBundle
    fake = Mock()
    fake.get_tools.return_value = []
    fake.is_moving.return_value = False
    fake.base_lock = threading.RLock()
    device = SimpleNamespace(LocoStatePlugin=Mock(return_value=fake),
                             LocoPlugin=Mock(return_value=fake), StatePlugin=Mock())
    monkeypatch.setitem(sys.modules, "device", device)
    monkeypatch.setitem(sys.modules, "loco_servo", servo)
    monkeypatch.setattr(servo.LocoServoPlugin, "_open", Mock())
    actual = yaml.safe_load((BASE / "config.yaml").read_text(encoding="utf-8"))["plugins"]
    assert actual["loco_servo"]["velocity_source"] == servo.DEFAULT_VELOCITY_SOURCE
    for cfg, dry_run in [(actual["loco_servo"], True), (None, True),
                         ({"enabled": True}, True),
                         ({"dry_run": False}, True), ({"enabled": False}, None),
                         ({"enabled": True, "dry_run": False}, False)]:
        plugins = {"loco": actual["loco"], "smart_motion": {"enabled": False}}
        if cfg is not None:
            plugins["loco_servo"] = cfg
        sdk = Mock()
        sdk.StopMove.return_value = sdk.SetVelocity.return_value = 0
        sdk.GetFsmId.return_value = (0, 811)
        driver = bundle({"plugins": plugins}, "test", Mock(), Mock(), sdk)
        assert bundle.servo_enabled(plugins) is (dry_run is not None)
        tools = [t for t in driver.get_all_tools() if t["name"] == "loco_servo"]
        if dry_run is None:
            assert tools == []
            continue
        assert len(tools) == 1
        assert tools[0]["configSchema"]["properties"]["dry_run"]["default"] is dry_run
        assert set(tools[0]["inputSchema"]["x-action-params"]) == {"pause", "resume"}
        start = driver.dispatch("loco_servo", {"action": "start", "input_topic": TOPIC})
        assert start["dry_run"] is dry_run
        stream = next(p for p in driver._plugins if isinstance(p, servo.LocoServoPlugin))
        assert stream._info()["velocity_source"] == "mcp__actucore__navi"
        assert stream._info()["velocity_source_defaulted"] == ("velocity_source" not in (cfg or {}))
        time.sleep(.002)
        stream._on_message(frame())
        assert sdk.SetVelocity.call_count == (0 if dry_run else 1)
        sdk.StopMove.assert_not_called()
        assert driver.dispatch("loco_servo", {"action": "config", "dry_run": not dry_run})["ok"]
        assert driver.dispatch("loco_servo", {"action": "info"})["dry_run"] is not dry_run
        time.sleep(.002)
        stream._on_message(frame(2))
        assert sdk.SetVelocity.call_count == 1
        assert sdk.StopMove.call_count == (0 if dry_run else 1)

    plugins = {"loco": {"enabled": False}, "loco_servo": actual["loco_servo"],
               "smart_motion": {"enabled": False}}
    driver = bundle({"plugins": plugins}, "test", Mock(), Mock(), Mock())
    assert not bundle.servo_enabled(plugins)
    assert "loco_servo" not in {tool["name"] for tool in driver.get_all_tools()}


def test_descriptor_uses_existing_r1_dimensions_and_angular_units():
    desc = servo.build_descriptor()
    assert desc["footprint"]["half_length"] == max(servo.FOOTPRINT_FRONT, servo.FOOTPRINT_REAR)
    assert [g["unit"] for g in desc["groups"]] == ["m/s", "rad/s"]
    manifest = yaml.safe_load((BASE / "driver.yaml").read_text(encoding="utf-8"))
    assert {"name": "loco_servo", "type": "actuator"} in manifest["cards"]


def test_late_fsm_read_cannot_revive_command(clock):
    card, client = open_card()

    def stale_read():
        clock.advance(600)
        return 0, 811

    client.GetFsmId.side_effect = stale_read
    card._on_message(frame())
    client.SetVelocity.assert_not_called()
    assert card._info()["last"]["verdict"] == "REFUSED"


def test_active_stream_refreshes_posture_at_exact_cache_expiry(clock):
    card, client = open_card()
    client.GetFsmId.side_effect = [(0, 811), (0, 1)]
    card._on_message(frame())
    clock.advance(100)
    card._on_message(frame(2))
    clock.advance(99)
    card._on_message(frame(3))
    assert client.SetVelocity.call_count == 3
    client.GetFsmId.assert_called_once()
    clock.advance(1)
    card._on_message(frame(4))
    assert client.GetFsmId.call_count == 2
    assert client.SetVelocity.call_count == 3
    assert card._info()["last"]["verdict"] == "REFUSED"
    client.StopMove.assert_called_once()


@pytest.mark.parametrize("delay", [49, 50, 51])
def test_posture_read_consumes_the_frame_budget(delay, clock):
    card, client = open_card()

    def read():
        clock.advance(delay)
        return 0, 811

    client.GetFsmId.side_effect = read
    card._on_message(frame())
    if delay <= 50:
        assert client.SetVelocity.call_args.args[3] == pytest.approx((200 - delay) / 1000)
    else:
        client.SetVelocity.assert_not_called()
        reason = card._info()["last"]["reason"]
        assert "149.0 ms" in reason and "150 ms" in reason and "51.0 ms" in reason


def loco_plugin(client):
    device = driver_module("device")
    device.time = time
    return device.LocoPlugin({}, "test", Mock(), client)


@pytest.mark.parametrize("attached", [False, True])
@pytest.mark.parametrize("ret", [0, 3104])
def test_current_mode_is_an_ordinary_read_without_preemption(attached, ret):
    class Client:
        GetFsmIdForServo = Mock(return_value=(3104, None))
        GetFsmId = Mock(return_value=(ret, 811 if not ret else None))

    client = Client()
    loco = loco_plugin(client)
    stream = Mock()
    if attached:
        loco.attach_servo(stream)
    result = loco.dispatch("switch_mode", {"mode": "get_current_mode"})
    if ret:
        assert "3104" in result["error"] and "fsm_id" not in result
    else:
        assert result["fsm_id"] == 811
    assert "action_id" not in result
    client.GetFsmId.assert_called_once()
    client.GetFsmIdForServo.assert_not_called()
    stream.pause_for_explicit_command.assert_not_called()


def test_timed_move_owns_chassis_until_expiry_or_confirmed_stop():
    client = Mock()
    client.SetVelocity.return_value = 0
    client.StopMove.side_effect = [8, 0]
    loco = loco_plugin(client)
    card = servo.LocoServoPlugin({"dry_run": False}, "test", Mock(), client, loco)
    card._open = Mock()
    card.dispatch("start", {"input_topic": TOPIC})
    assert loco.dispatch("move", {"vx": .4, "duration": 3})["preempted_loco_servo"]
    assert loco.is_moving()
    assert card.dispatch("resume", {})["state"] == "error"
    loco.dispatch("stop_move", {})
    assert card.dispatch("resume", {})["state"] == "error"
    loco.dispatch("stop_move", {})
    assert card.dispatch("resume", {})["state"] == "running"
    with loco._fsm_busy:
        card.dispatch("pause", {})
        assert card.dispatch("resume", {})["state"] == "error"


@pytest.mark.parametrize("action,args", [
    ("move", {"vx": .3, "duration": 3.}),
    ("switch_mode", {"mode": "standup2lie"}),
])
def test_unconfirmed_handoff_refuses_explicit_motion(action, args):
    client = Mock()
    client.GetFsmId.return_value = (0, 811)
    client.SetVelocity.return_value = 0
    client.StopMove.return_value = 9
    loco = loco_plugin(client)
    card = servo.LocoServoPlugin({"dry_run": False}, "test", Mock(), client, loco)
    card._open = Mock()
    card.dispatch("start", {"input_topic": TOPIC})
    time.sleep(.002)
    card._on_message(frame())
    assert "error" in loco.dispatch(action, args)
    assert card.stop_fault
    assert client.SetVelocity.call_count == 1
    client.StopMove.assert_called_once()
    client.RunFsmSequence.assert_not_called()


def test_shutdown_clears_ownership_only_on_confirmed_stop():
    client = Mock()
    client.SetVelocity.return_value = 0
    client.StopMove.side_effect = [9, 0]
    loco = loco_plugin(client)
    loco.dispatch("move", {"vx": .3, "duration": 3.})
    loco.stop()
    assert loco.is_moving()
    loco.stop()
    assert not loco.is_moving()


def rpc_module():
    spec = importlib.util.spec_from_file_location("r1_proxy", BASE / "rpc_proxy.py")
    rpc = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(rpc)
    return rpc


def offline_proxy(rpc, *, isolated=False):
    with patch.object(rpc.multiprocessing, "get_context") as context:
        context.return_value.Queue.side_effect = Queue
        return rpc.RpcProxy("offline", isolate_chassis=isolated)


def test_pending_mode_query_does_not_occupy_the_chassis_or_change_the_servo_timeout():
    rpc = rpc_module()
    reading, release = threading.Event(), threading.Event()
    calls = []

    class Client:
        timeout = 10.

        def SetTimeout(self, value):
            self.timeout = value

        def GetFsmId(self):
            calls.append(("read", self.timeout))
            if self.timeout == 10.:
                reading.set()
                assert release.wait(timeout=3)
            return 0, 811

        def StopMove(self):
            calls.append(("stop", self.timeout))
            return 0

    sdk = Client()
    status = rpc._status_reader(sdk)
    assert not hasattr(status, "StopMove") and not hasattr(status, "SetVelocity")
    proxy = offline_proxy(rpc, isolated=True)
    workers = []
    for channel, clients in ((proxy, {"loco": sdk}), (proxy._aux, {"status": status})):
        assert channel._full_count == channel._timeout_count == channel._stale_count == 0
        workers.append(threading.Thread(target=rpc._serve, daemon=True,
                       args=(channel._cmd_q, channel._result_q, clients)))
    loco = loco_plugin(proxy)
    stream = servo.LocoServoPlugin({"dry_run": False}, "r1", Mock(), proxy, loco)
    stream._open = Mock()
    assert stream.dispatch("start", {"input_topic": TOPIC})["state"] == "running"
    result = []
    query = threading.Thread(target=lambda: result.append(
        loco.dispatch("switch_mode", {"mode": "get_current_mode"})))
    try:
        for worker in workers:
            worker.start()
        query.start()
        assert reading.wait(timeout=1)
        assert proxy.GetFsmIdForServo() == (0, 811)
        assert stream.dispatch("pause", {})["state"] == "paused"
        assert query.is_alive() and not release.is_set()
        assert calls == [("read", 10.), ("read", .05), ("stop", .05)]
    finally:
        release.set()
        query.join(timeout=2)
        for channel in (proxy, proxy._aux):
            channel._cmd_q.put(None)
        for worker in workers:
            worker.join(timeout=2)
    assert result[0]["fsm_id"] == 811 and not any(w.is_alive() for w in workers)


def test_rpc_throttles_stale_replies_and_timeouts_until_clean_recovery(clock, capsys):
    rpc = rpc_module()
    rpc.time = clock
    proxy = offline_proxy(rpc)
    proxy._cmd_q, proxy._result_q = Mock(), Mock()

    def replies(timeout):
        if proxy._seq == 202:
            return {"seq": 202, "result": (0, 811)}
        if replies.previous != proxy._seq:
            replies.previous = proxy._seq
            return {"seq": proxy._seq - 1, "result": (0, 1)}
        clock.advance(101)
        raise TimeoutError

    replies.previous = None
    proxy._result_q.get.side_effect = replies
    for _ in range(201):
        assert proxy.GetFsmIdForServo() == (3104, None)
    records = capsys.readouterr().out.splitlines()
    for kind in ("TIMEOUT", "discarding stale reply"):
        logs = [line for line in records if kind in line]
        assert len(logs) == 3
        for line, count in zip(logs, (1, 100, 200)):
            assert f"occurrence={count})" in line
    assert proxy.GetFsmIdForServo() == (0, 811)
    assert proxy.GetFsmIdForServo() == (3104, None)
    assert capsys.readouterr().out.count("occurrence=1)") == 2


def test_rpc_checks_lease_before_enqueue_and_again_in_worker(monkeypatch, clock):
    rpc = rpc_module()
    monkeypatch.setattr(rpc, "time", clock)
    proxy = offline_proxy(rpc)
    expired = time.monotonic() - 1.
    minimum = servo.MIN_SERVO_LEASE_S
    assert proxy.SetVelocityBefore(.4, 0., 0., 1., deadline=expired, minimum=minimum) != 0
    assert proxy.SetVelocityBefore(.4, 0., 0., 1., deadline=time.monotonic()+.001,
                                   minimum=minimum) != 0
    assert proxy._cmd_q.empty()
    proxy._result_q.put({"seq": 1, "result": 0})
    assert proxy.SetVelocityBefore(.4, 0., 0., 1., deadline=time.monotonic() + 3.,
                                   minimum=minimum) == 0
    command = proxy._cmd_q.get_nowait()
    assert "deadline" in command
    # Feed independent worker scenarios after checking the real enqueue path.
    commands = Queue()
    commands.put({**command, "deadline": expired})
    commands.put({**command, "seq": 3, "deadline": time.monotonic()+.01})
    commands.put({**command, "seq": 4, "admit_by": expired})
    commands.put({**command, "seq": 2, "admit_by": clock.monotonic() + rpc.SERVO_RPC_S})
    commands.put(None)
    class SDK:
        timeout = 1.
        Init = Mock()
        SetVelocity = Mock(return_value=0)

        def SetTimeout(self, seconds):
            self.timeout = seconds

    sdk = SDK()
    for key, mock in [
        ("unitree_sdk2py.core.channel", SimpleNamespace(ChannelFactoryInitialize=Mock())),
        ("unitree_sdk2py.h2.loco.h2_loco_client", SimpleNamespace(LocoClient=lambda: sdk)),
        ("unitree_sdk2py.r1.arm.r1_arm_client", SimpleNamespace(ArmClient=Mock())),
        ("unitree_sdk2py.g1.audio.g1_audio_client", SimpleNamespace(AudioClient=Mock())),
    ]:
        monkeypatch.setitem(sys.modules, key, mock)
    monkeypatch.setattr(common, "logsafe", Mock(), raising=False)
    monkeypatch.setattr(rpc.time, "sleep", Mock())
    rpc._rpc_worker(commands, proxy._result_q, "offline")
    assert "expired" in proxy._result_q.get_nowait()["error"]
    assert "too short" in proxy._result_q.get_nowait()["error"]
    assert "expired" in proxy._result_q.get_nowait()["error"]
    assert proxy._result_q.get_nowait() == {"seq": 2, "result": 0}
    sdk.SetVelocity.assert_called_once_with(.4, 0., 0., 1.)
    assert sdk.timeout == 10.


@pytest.mark.parametrize("ordinary", [1., 3.25, 10.])
def test_servo_timeout_never_changes_ordinary_calls_even_after_failure(ordinary):
    rpc = rpc_module()
    calls = []

    class SDK:
        timeout = ordinary

        def SetTimeout(self, value):
            self.timeout = value

        def GetFsmId(self):
            calls.append(self.timeout)
            return 0, 811

        def StopMove(self):
            calls.append(self.timeout)
            raise TimeoutError("mock stop")

    sdk = SDK()
    commands, results = Queue(), Queue()
    for seq, (method, streaming) in enumerate([
        ("GetFsmId", False), ("GetFsmId", True), ("GetFsmId", False),
        ("StopMove", True), ("GetFsmId", False),
    ]):
        commands.put(dict(seq=seq, client="loco", method=method, servo=streaming))
    commands.put(None)
    rpc._serve(commands, results, {"loco": sdk})
    assert calls == [ordinary, .05, ordinary, .05, ordinary]
    assert sdk.timeout == ordinary
    replies = [results.get_nowait() for _ in calls]
    assert replies[3] == {"seq": 3, "error": "mock stop"}
    assert replies[4] == {"seq": 4, "result": (0, 811)}


def test_auxiliary_rpc_does_not_block_stop_and_only_one_queue_writes_chassis(monkeypatch):
    rpc = rpc_module()
    ctx = Mock()
    class TestQueue(Queue):
        def close(self):
            pass

        cancel_join_thread = close
    ctx.Queue.side_effect = TestQueue
    monkeypatch.setattr(rpc.multiprocessing, "get_context", lambda _: ctx)
    proxy = rpc.RpcProxy("offline", isolate_chassis=True)
    audio = Mock()
    audio_started, unblock = threading.Event(), threading.Event()
    def slow():
        audio_started.set()
        return unblock.wait(2)
    audio.PlayStream.side_effect = slow
    sdk = Mock()
    sdk.StopMove.return_value = 0
    aux = proxy._aux
    workers = [threading.Thread(target=rpc._serve, daemon=True,
                args=(channel._cmd_q, channel._result_q, clients))
               for channel, clients in [(aux, {"audio": audio}), (proxy, {"loco": sdk})]]
    playing = threading.Thread(target=proxy._call, args=("audio", "PlayStream"))
    try:
        for t in workers:
            t.start()
        playing.start()
        assert audio_started.wait(1)
        assert proxy.StopMoveForServo() == 0
        assert playing.is_alive()
        sdk.StopMove.assert_called_once()
        with proxy._lock:
            assert proxy.GetFsmIdForServo() == (3104, None)
        sdk.GetFsmId.assert_not_called()
    finally:
        unblock.set()
        if playing.ident is not None:
            playing.join(timeout=1)
        proxy.stop()
        for t in workers:
            t.join(timeout=1)
    assert not any(t.is_alive() for t in workers)
    assert proxy.StopMoveForServo() != 0
    sdk.StopMove.assert_called_once()


def test_start_failure_closes_both_queue_pairs(monkeypatch):
    rpc = rpc_module()
    ctx = Mock()
    queues = [Mock() for _ in range(4)]
    ctx.Queue.side_effect = list(queues)
    ctx.Process.return_value.start.side_effect = RuntimeError("failed to spawn")
    ctx.Process.return_value.is_alive.return_value = False
    monkeypatch.setattr(rpc.multiprocessing, "get_context", lambda _: ctx)
    with pytest.raises(RuntimeError, match="failed to spawn"):
        rpc.RpcProxy("offline", isolate_chassis=True)
    for q in queues:
        q.close.assert_called_once()
    ctx.Process.return_value.start.assert_called_once()



def test_rejected_config_cannot_persist_disabled_standing_check():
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
    client.GetFsmId.return_value = (1, None)
    time.sleep(.002)
    card._on_message(frame())
    assert client.SetVelocity.call_count == 1
    assert "读不到" in card._info()["posture_problem"]


@pytest.mark.parametrize("stop_code", [0, 9])
def test_arriving_frame_checks_expiry_before_overwriting_lease(stop_code, clock):
    card, client = open_card()
    card._on_message(frame())
    client.StopMove.return_value = stop_code
    clock.advance(201)
    next_frame = frame(2)
    clock.advance(1)
    card._on_message(next_frame)
    client.StopMove.assert_called_once()
    assert client.SetVelocity.call_count == (2 if stop_code == 0 else 1)
    assert card.stop_fault is bool(stop_code)
    vx, vy, wz, duration = client.SetVelocity.call_args.args
    assert vx == pytest.approx(0.4)
    assert servo.MIN_SERVO_LEASE_S <= duration <= 0.2


@pytest.mark.parametrize("generated,delay,braking,expected", [
    (199, 0, 0, "continuing"),       # previous lease is still live
    (199, 5, 0, "refused"),          # queued before the boundary
    (200, 0, 0, "restarted"),        # deadline is inclusive
    (201, 5, 0, "restarted"),
    (201, 1, 49, "restarted"),       # exactly 150 ms left
    (201, 1, 50, "refused"),         # 149 ms left after braking
    (201, 1, 200, "refused"),
])
def test_expiry_checks_when_the_new_frame_was_sent_and_when_it_can_run(
        clock, generated, delay, braking, expected):
    card, client = open_card()
    card._on_message(frame())
    clock.advance(generated)
    successor = frame(2)
    clock.advance(delay)

    def brake():
        clock.advance(braking)
        return 0

    client.StopMove.side_effect = brake
    card._on_message(successor)
    outputs = [c[0] for c in client.method_calls if c[0] in ("SetVelocity", "StopMove")]
    if expected == "refused":
        assert outputs == ["SetVelocity", "StopMove"]
        assert card._info()["last"]["verdict"] == "REFUSED"
        return
    if expected == "continuing":
        assert outputs == ["SetVelocity", "SetVelocity"]
        assert client.SetVelocity.call_args.args[0] == pytest.approx(.8)
    else:
        assert outputs == ["SetVelocity", "StopMove", "SetVelocity"]
        assert client.SetVelocity.call_args.args[0] == pytest.approx(.4)
    assert client.SetVelocity.call_args.args[3] == pytest.approx((200 - delay - braking) / 1000)


def test_observation_expiry_can_precede_command_deadline(clock):
    card, client = open_card()
    card._on_message(frame(obs_stamp_ms=int(clock.time() * 1000) - 340))
    clock.advance(161)
    successor = frame(2)
    clock.advance(4)
    card._tick()
    card._on_message(successor)
    client.StopMove.assert_called_once()
    assert client.SetVelocity.call_count == 2
    assert client.SetVelocity.call_args.args[0] == pytest.approx(.4)


def test_expired_timer_never_weakens_the_explicit_resume_boundary(clock):
    card, client = open_card()
    card._on_message(frame())
    clock.advance(202)
    queued = frame(2)
    card.dispatch("pause", {})
    card.dispatch("resume", {})
    clock.advance(5)
    card._tick()
    card._on_message(queued)
    assert client.SetVelocity.call_count == 1
    card._on_message(frame(3))
    assert client.SetVelocity.call_count == 2


@pytest.mark.parametrize("dry", [True, False])
def test_stale_timer_after_switch_or_resume_cannot_brake_idle_base(dry, clock):
    card, client = open_card(dry)
    card._on_message(frame())
    if dry:
        assert card.dispatch("config", {"dry_run": False})["ok"]
    else:
        card.dispatch("pause", {})
        card.dispatch("resume", {})
    clock.advance(201)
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


@pytest.mark.parametrize("short", [1, 8, 100, 149])
def test_short_lease_never_rounds_up_and_brakes(short, clock):
    card, client = open_card()
    card._on_message(frame())
    card._on_message(frame(2, ttl_ms=short))
    assert client.SetVelocity.call_count == 1
    client.StopMove.assert_called_once()
    assert card._info()["last"]["verdict"] == "REFUSED"


def test_observation_lease_also_has_a_floor(clock):
    card, client = open_card()
    card._on_message(frame(obs_stamp_ms=int(time.time()*1000)-400))
    client.SetVelocity.assert_not_called()
    assert "有效期" in card._info()["last"]["reason"]


@pytest.mark.parametrize("age, allowed", [(349, True), (350, True), (351, False)])
def test_observation_must_cover_the_full_minimum_velocity_lease(age, allowed, clock):
    card, client = open_card()
    assert card._interface()["rate"]["max_obs_age_ms"] == 500
    card._on_message(frame(obs_stamp_ms=int(time.time() * 1000) - age))
    if allowed:
        assert client.SetVelocity.call_args.args[-1] == pytest.approx((500-age) / 1000)
    else:
        client.SetVelocity.assert_not_called()
        assert "149.0 ms" in card._info()["last"]["reason"]


@pytest.mark.parametrize("busy", [True, False])
def test_dry_run_reflects_motion_gates_without_writes(busy):
    card, client = open_card(True)
    card._loco = Mock()
    card._loco.is_moving.return_value = busy
    client.GetFsmId.return_value = (0, 1)
    card._on_message(frame())
    info = card._info()
    assert info["refused"] == 1 and info["applied"] == 0
    if busy:
        assert "占用" in info["last"]["reason"]
    else:
        assert "FSM=1" in info["posture_problem"]
    client.SetVelocity.assert_not_called()
    client.StopMove.assert_not_called()


@pytest.mark.parametrize("stop_code", [0, 9])
def test_navi_restart_needs_explicit_resume_and_new_frames(stop_code, clock):
    card, client = open_card()
    card._on_message(frame(3500))
    clock.advance(10)
    client.StopMove.return_value = stop_code
    reset_frame = frame(1, control_interface=card._interface())
    submit = card._sink.submit = Mock(wraps=card._sink.submit)
    card._on_message(reset_frame)
    submit.assert_not_called()
    assert card._info()["sink"]["counters"]["dropped"] == 1
    assert card._info()["restart_pending"]
    assert card._info()["state"] == ("error" if stop_code else "paused")
    client.StopMove.assert_called_once()
    clock.advance(10)
    backlog = frame(3501)
    card._on_message(backlog)
    assert client.SetVelocity.call_count == 1
    out = card.dispatch("resume", {})
    if stop_code:
        assert out["code"] == "STOP_UNCONFIRMED"
        card._on_message(frame(2))
        assert client.SetVelocity.call_count == 1
        return
    assert out["state"] == "running"
    card._on_message(reset_frame)
    card._on_message(backlog)
    assert client.SetVelocity.call_count == 1
    clock.advance(10)
    card._on_message(frame(2))
    assert client.SetVelocity.call_count == 2
    assert client.SetVelocity.call_args.args[0] == pytest.approx(.4)


def test_replayed_or_malformed_low_seq_cannot_open_a_new_session(clock):
    card, client = open_card()
    early = frame(1)
    clock.advance(10)
    card._on_message(frame(3500))
    clock.advance(10)
    for message in [early, frame(1, vx=100.), frame(1, stamp_ms=10**15),
                    frame(1, source="foreign")]:
        card._on_message(message)
        assert not card._info()["restart_pending"]
    assert client.SetVelocity.call_count == 1
    client.StopMove.assert_called_once()


def test_explicit_producer_and_frame_contract():
    card, client = open_card()
    for fields in [{"source": "renamed_head"}, {"frame_id": "camera"},
                   {"format": "control/head_velocity"},
                   {"control_interface": {"units": {"angular": "deg/s"}}}]:
        card._on_message(frame(**fields))
    client.SetVelocity.assert_not_called()
    other = servo.LocoServoPlugin({"dry_run": False, "velocity_source": "base_policy"},
                                 "r1", Mock(), client)
    other._open = Mock()
    other.dispatch("start", {"input_topic": TOPIC})
    time.sleep(.002)
    other._on_message(frame())
    client.SetVelocity.assert_not_called()
    other._on_message(frame(source="base_policy"))
    assert client.SetVelocity.call_count == 1


@pytest.mark.parametrize("source, wiring", [
    ("mcp__actucore__navi_head", {"input_topic": "/actucore/navi/head_cmd"}),
    ("mcp__actucore__navi_head", {"input_topic": TOPIC}),
    ("mcp__actucore__renamed_HEAD", {"input_topic": "/custom/cmd"}),
    ("mcp__actucore__navi", {"input_topic": "/actucore/navi/head_cmd"}),
    ("base_policy", {"input_topics": ["/custom/HEAD_CMD/stream"]}),
])
def test_legacy_head_wiring_cannot_arm_untagged_yaw(source, wiring, clock):
    client = Mock()
    card = servo.LocoServoPlugin({"dry_run": False, "velocity_source": source},
                                 "r1", Mock(), client)
    card._open = Mock()
    result = card.dispatch("start", wiring)
    assert result["state"] == "error" and "头部" in result["message"]
    card._open.assert_not_called()
    assert card._sink is None and card._info()["state"] == "idle"
    clock.advance(2)
    card._on_message(frame(vx=0., wz=.25, source=source))
    assert not client.method_calls


@pytest.mark.parametrize("source, topic", [
    ("mcp__actucore__navi", TOPIC), ("base_policy", "/custom/cmd"),
])
def test_legacy_chassis_yaw_without_optional_tags_still_works(source, topic, clock):
    client = Mock()
    client.GetFsmId.return_value = (0, 811)
    client.SetVelocity.return_value = 0
    card = servo.LocoServoPlugin({"dry_run": False, "velocity_source": source},
                                 "r1", Mock(), client)
    card._open = Mock()
    assert card.dispatch("start", {"input_topics": [topic]})["state"] == "running"
    clock.advance(2)
    card._on_message(frame(vx=0., wz=.25, source=source))
    client.SetVelocity.assert_called_once_with(0., 0., .25, .2)


@pytest.mark.parametrize("bad", [None, "", "  ", " navi", 42, False])
def test_invalid_explicit_source_cannot_fall_back_to_navi(bad):
    with pytest.raises(ValueError, match="velocity_source"):
        servo.LocoServoPlugin({"velocity_source": bad}, "r1", Mock(), Mock())


def test_refusal_throttle_and_stop_failure_logged(capsys):
    card, client = open_card()
    card._on_message(frame())
    for i in range(100):
        card._on_message(frame(i+2, vx=4.))
    assert capsys.readouterr().out.count("[loco_servo] refused") == 2
    assert card._info()["sink"]["counters"]["rejected"] == 100
    client.StopMove.return_value = 9
    card.dispatch("pause", {})
    assert "StopMove 未确认" in capsys.readouterr().out


@pytest.mark.parametrize("change", ["live", "resume", "restart"])
def test_same_millisecond_packets_cannot_cross_handover(change, clock):
    clock.ms = 1
    card, client = open_card(change == "live", advance=False)
    if change != "live":
        card._on_message(frame())
        client.SetVelocity.assert_not_called()
        clock.advance(10)
    queued = frame(2)
    card._on_message(frame(1))
    before = client.SetVelocity.call_count
    assert before == int(change != "live")
    if change == "live":
        card.dispatch("config", {"dry_run": False})
    elif change == "resume":
        card.dispatch("pause", {})
        card.dispatch("resume", {})
    else:
        card.dispatch("stop", {})
        card.dispatch("start", {"input_topic": TOPIC})
    card._on_message(queued)
    assert client.SetVelocity.call_count == before
    clock.advance(10)
    card._on_message(frame(3))
    assert client.SetVelocity.call_count == before + 1
    assert client.SetVelocity.call_args.args[0] == pytest.approx(.4)


@pytest.mark.parametrize("fields", [
    {"format": "control/head_velocity", "resource": "head"},
    {"format": "control/velocity", "resource": "head"},
    {"resource": "head"},
    {"control_interface": {"resource": "head"}},
    {"control_interface": {"source": "mcp__actucore__navi_head"}},
    {"x-resource": ["head"]},
    {"groups": [{"x-resource": "head"}]},
    {"control_interface": {"groups": [{"resource": "head"}]}},
    {"groups": [{"format": "control/head_velocity"}]},
    {"units": {"linear": "cm/s", "angular": "deg/s"}},
    {"units": {"time": "ms"}},
    {"control_interface": {"mode": "pose", "dof": 3, "units": {"time": "ms"}}},
    {"control_interface": {"mode": "pose"}},
    {"control_interface": {"dof": 3}},
    {"control_interface": {"units": {"time": "ms"}}},
    {"control_interface": {"frame_id": "map"}, "frame": "base_link"},
])
def test_conflicting_wire_metadata_brakes(fields):
    card, client = open_card()
    card._on_message(frame())
    card._on_message(frame(2, **fields))
    assert client.SetVelocity.call_count == 1
    client.StopMove.assert_called_once()


@pytest.mark.parametrize("echo", [True, False])
@pytest.mark.parametrize("group", [
    {"frame": "head"}, {"frame_id": "head"}, {"header": {"frame_id": "head"}},
    {"format": "control/head_velocity"},
])
def test_group_head_target_cannot_be_mistaken_for_base_yaw(echo, group, clock):
    card, client = open_card()
    fields = {"groups": [group]}
    if echo:
        fields = {"control_interface": fields}
    card._on_message(frame(vx=0., wz=.25, **fields))
    assert card._info()["last"]["verdict"] == "REFUSED" and not client.method_calls
    base = {"groups": [{"frame": "base_link", "frame_id": "base_link",
                        "resource": "base", "format": "control/velocity"}]}
    card._on_message(frame(2, vx=0., wz=.25, control_interface=base, **base))
    client.SetVelocity.assert_called_once_with(0., 0., .25, .2)


@pytest.mark.parametrize("reason", ["reject", "expire", "pause", "stop", "shutdown"])
def test_dry_run_clears_a_stale_preview(reason, clock):
    card, client = open_card(True)
    card._on_message(frame())
    assert card._info()["last_twist"][0] == .4
    if reason == "reject":
        card._on_message(frame(2, vx=9.))
    elif reason == "expire":
        clock.advance(201)
        card._tick()
    elif reason == "shutdown":
        card.stop()
    else:
        card.dispatch(reason, {})
    assert card._info()["last_twist"] == [0., 0., 0.]
    client.StopMove.assert_not_called()
    client.SetVelocity.assert_not_called()


@pytest.mark.parametrize("failed", [9, False, None, TimeoutError()])
def test_failed_explicit_stop_keeps_motion_and_posture_locked(failed):
    client = Mock()
    client.SetVelocity.return_value = client.Damp.return_value = 0
    client.GetFsmId.return_value = (0, 811)
    client.StopMove.side_effect = [failed, 0]
    loco = loco_plugin(client)
    card = servo.LocoServoPlugin({"dry_run": False}, "test", Mock(), client, loco)
    card._open = Mock()
    card.dispatch("start", {"input_topic": TOPIC})
    loco.dispatch("move", {"vx": .35, "duration": 3.})
    assert "error" in loco.dispatch("stop_move", {})
    assert card._info()["loco_stop_unconfirmed"]
    assert card._info()["state"] == "error"
    assert "error" in loco.dispatch("move", {"vx": .4, "duration": 3.})
    assert "error" in loco.dispatch("switch_mode", {"mode": "standup2lie"})
    assert card.dispatch("resume", {})["state"] == "error"
    assert loco.dispatch("switch_mode", {"mode": "emergency_stop"})["ret"] == 0
    assert loco.is_moving()
    assert loco.dispatch("stop_move", {})["ret"] == 0
    assert not card._info()["loco_stop_unconfirmed"]
    assert card._info()["state"] == "paused"
    with loco._fsm_busy:
        assert "error" in loco.dispatch("move", {"vx": .4, "duration": 3.})
    assert client.SetVelocity.call_count == 1
    assert not loco.is_moving()
    assert card.dispatch("resume", {})["state"] == "running"


def test_bundled_sdk_discards_only_timed_out_requests(monkeypatch):
    sdk = BASE / "unitree_sdk2py"
    monkeypatch.setitem(sys.modules, "test_r1_sdk.idl.unitree_api.msg.dds_",
                        SimpleNamespace(Response_=object))
    for name in ("utils.future", "rpc.request_future"):
        spec = importlib.util.spec_from_file_location(
            "test_r1_sdk." + name, sdk / (name.replace(".", "/") + ".py"))
        rpc = importlib.util.module_from_spec(spec)
        monkeypatch.setitem(sys.modules, spec.name, rpc)
        spec.loader.exec_module(rpc)
    pending = rpc.RequestFutureQueue()
    live = rpc.RequestFuture()
    pending.Set(201, live)
    for seq in range(200):
        future = rpc.RequestFuture()
        pending.Set(seq, future)
        assert future.GetResult(.0001).code == rpc.FutureResult.FUTUTE_ERR_TIMEOUT
        pending.Remove(seq)
        pending.Remove(seq)
        assert pending.Get(seq) is None
    assert pending.Get(201) is live and live.Ready("ok")
    assert live.GetResult(.01).value == "ok"
    assert pending.Get(201) is None


def test_stalled_worker_cannot_accumulate_commands(monkeypatch, capsys):
    rpc = rpc_module()
    ctx = Mock()
    ctx.Queue.side_effect = Queue
    monkeypatch.setattr(rpc.multiprocessing, "get_context", lambda _: ctx)
    monkeypatch.setattr(rpc, "SERVO_RPC_S", .005)
    proxy = rpc.RpcProxy("offline", isolate_chassis=True)
    for _ in range(30):
        assert proxy.GetFsmIdForServo() == (3104, None)
    assert proxy._cmd_q.qsize() == 2
    assert proxy.StopMoveForServo() == 3104
    assert proxy._cmd_q.qsize() == 2
    assert capsys.readouterr().out.count("queue full: loco.GetFsmId not enqueued") == 1


@pytest.mark.parametrize("recovery_ret", [0, 3104, False, None, TimeoutError()])
def test_only_explicit_recovery_after_failed_streaming_stop_gets_ordinary_budget(recovery_ret):
    class Client:
        def __init__(self):
            self.calls = []

        def StopMoveForServo(self):
            self.calls.append("stream")
            return 3104

        def StopMove(self):
            self.calls.append("recovery")
            if isinstance(recovery_ret, Exception):
                raise recovery_ret
            return recovery_ret

    card, _ = open_card()
    card._client = client = Client()
    assert card.dispatch("pause", {})["code"] == "STOP_UNCONFIRMED"
    assert card.dispatch("resume", {})["code"] == "STOP_UNCONFIRMED"
    assert client.calls == ["stream"]
    result = card.dispatch("stop", {})
    assert client.calls == ["stream", "recovery"]
    if type(recovery_ret) is int and recovery_ret == 0:
        assert result["state"] == "idle"
        assert not card.stop_fault
    else:
        assert result["code"] == "STOP_UNCONFIRMED"
        assert card.stop_fault
        card.stop()
        assert client.calls == ["stream", "recovery", "stream"]
        assert card.stop_fault


@pytest.mark.parametrize("method, duration", [("Move", 0.), ("SetVelocity", 3.)])
@pytest.mark.parametrize("delay_ms", [14999, 15000, 15001])
def test_ordinary_move_cannot_start_after_the_caller_times_out(method, duration, delay_ms, clock):
    rpc = rpc_module()
    rpc.time = clock
    proxy = offline_proxy(rpc, isolated=True)
    loco = loco_plugin(proxy)
    sdk = Mock()
    getattr(sdk, method).return_value = 0
    results = Queue()

    def run_worker():
        proxy._cmd_q.put_nowait(None)
        rpc._serve(proxy._cmd_q, results, {"loco": sdk})

    def wait_for_result(timeout):
        assert timeout == pytest.approx(15.)
        clock.advance(delay_ms)
        if delay_ms >= 15000:
            raise TimeoutError
        run_worker()
        return results.get_nowait()

    proxy._result_q = Mock()
    proxy._result_q.get.side_effect = wait_for_result
    reply = loco.dispatch("move", {"vx": .35, "duration": duration})
    if delay_ms < 15000:
        assert reply["ret"] == 0 and not loco.stop_unconfirmed
        getattr(sdk, method).assert_called_once_with(.35, 0., 0., duration or True)
    else:
        assert reply["ret"] == 3104 and loco.stop_unconfirmed
        run_worker()
        assert "expired" in results.get_nowait()["error"]
        assert not sdk.method_calls
        assert "error" in loco.dispatch("move", {"vx": .35, "duration": duration})
    sdk.SetTimeout.assert_not_called()


def test_ordinary_stop_budget_bounds_lock_wait_and_late_delivery(clock, monkeypatch):
    rpc = rpc_module()
    proxy = offline_proxy(rpc)
    with proxy._lock:
        assert proxy._call("loco", "StopMove", timeout=.005) is None
    assert proxy._cmd_q.empty()
    monkeypatch.setattr(rpc, "time", clock)
    proxy._result_q.put({"seq": 1, "result": 0})
    assert proxy.StopMove() == 0
    cmd = proxy._cmd_q.get_nowait()
    assert cmd["servo"] is False
    assert cmd["admit_by"] == clock.monotonic() + 15.
    clock.advance(15001)
    proxy._cmd_q.put(cmd)
    proxy._cmd_q.put(None)
    sdk = Mock()
    rpc._serve(proxy._cmd_q, proxy._result_q, {"loco": sdk})
    assert "expired" in proxy._result_q.get_nowait()["error"]
    sdk.StopMove.assert_not_called()


@pytest.mark.parametrize("stage", ["destroy_timer", "remove_node", "destroy_node"])
@pytest.mark.parametrize("brake_ret", [0, 9])
def test_teardown_failure_preserves_brake_result_and_detaches_callbacks(stage, brake_ret, clock):
    card, client = open_card()
    old_sink = card._sink
    card._on_message(frame())
    client.StopMove.return_value = brake_ret
    card._sub_node = node = Mock()
    card._ticker = timer = object()
    target = card._executor if stage == "remove_node" else node
    getattr(target, stage).side_effect = RuntimeError(stage)

    reply = card.dispatch("stop", {})
    assert reply["state"] == card._info()["state"] == ("error" if brake_ret else "idle")
    assert stage in reply["cleanup_error"] == card._info()["last_cleanup_error"]
    assert card._sink is card._sub_node is card._ticker is None
    node.destroy_timer.assert_called_once_with(timer)
    card._executor.remove_node.assert_called_once_with(node)
    node.destroy_node.assert_called_once()
    client.StopMove.assert_called_once()
    if brake_ret:
        assert reply["code"] == "STOP_UNCONFIRMED"
        assert card.dispatch("start", {"input_topic": TOPIC})["state"] == "error"
        client.StopMove.return_value = 0
        assert card.dispatch("stop", {})["state"] == "idle"
    assert card.dispatch("start", {"input_topic": TOPIC})["state"] == "running"
    clock.advance(10)
    card._on_message(frame(2), old_sink)
    card._tick(old_sink)
    assert client.SetVelocity.call_count == 1


def test_shutdown_continues_past_servo_cleanup_failure(clock):
    card, client = open_card()
    card._on_message(frame())
    client.SetVelocity.assert_called_once()
    card._sub_node = node = Mock()
    card._ticker = Mock()
    node.destroy_timer.side_effect = RuntimeError("timer teardown")
    plugin = Mock()
    bundle_type = driver_module("main").R1DeviceBundle
    bundle = bundle_type.__new__(bundle_type)
    bundle._plugins = [card, plugin]
    bundle.stop_all()
    plugin.stop.assert_called_once()
    client.StopMove.assert_called_once()
    assert "timer teardown" in card._info()["last_cleanup_error"]
    assert card.dispatch("start", {"input_topic": TOPIC})["state"] == "error"
