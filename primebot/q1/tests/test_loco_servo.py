"""Q1 Navi regression: run without ROS, devices or a vendor SDK."""
import json
import math
import runpy
from copy import deepcopy
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import sys
import threading
import time
from types import SimpleNamespace as N
from unittest.mock import Mock, patch
from contextlib import suppress

import pytest
import yaml

HERE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parents[1]))
from common.vendor_runtime import DriverBundle
import loco
import servo_limits
from loco_servo import INTERFACE, LocoServoCard, TwistGate, ZERO
from preset_robot import RobotTransport
from servo_motion import NativeIO, PRIORITY, SOURCE, ServoMotion
from teleop_vendor_link import TeleopLinkSession, TeleopVendorLink, _teleop_session
from vendor_link import LinkSession, VendorLink

TOPIC = "/actucore/navi/cmd"


def prepare_live(card, instance="one"):
    info = card.dispatch("info", {"instance_id": instance})
    code = info["confirmation_id"]
    assert code and code in info["description"]
    cfg = dict(instance_id=instance, confirm=True, dry_run=False, confirmation_id=code)
    assert card.dispatch("config", cfg)["confirmation_valid"] is True
    return cfg


def start_live(card):
    cfg = prepare_live(card)
    return card.dispatch("start", {"instance_id": cfg["instance_id"], "input_topic": TOPIC})


def wait_status(card, state):
    end = time.perf_counter() + 1
    while True:
        result = card.dispatch("info", {})
        if result["state"] == state:
            return result
        assert time.perf_counter() < end, result
        time.sleep(.002)


def command(seq, vx=.2, vy=0., wz=0., **override):
    now = int(time.time() * 1000)
    return dict({"schema": "motus.control/1", "mode": "twist", "dof": 6,
                 "seq": seq, "source": "mcp__actucore__navi", "priority": 50, "stamp_ms": now,
                 "obs_stamp_ms": now, "ttl_ms": 200, "values": [vx, vy, 0, 0, 0, wz]}, **override)


@pytest.fixture
def clock(monkeypatch):
    now = [100.]
    monkeypatch.setattr(time, "time", lambda: now[0])
    monkeypatch.setattr(time, "monotonic", lambda: now[0])
    return now


def test_manifest():
    assert yaml.safe_load((HERE / "config.yaml").read_text(encoding="utf-8"))["loco_servo"] == {
        "enabled": True, "allow_live": False}
    assert {"name": "loco_servo", "type": "actuator"} in yaml.safe_load(
        (HERE / "driver.yaml").read_text(encoding="utf-8"))["cards"]
    docker = (HERE / "Dockerfile").read_text(encoding="utf-8")
    for expected in ("loco_servo.py", "servo_limits.py", "servo_motion.py", "GetCurrentInputSource", "McLocomotionVelocity"):
        assert expected in docker


def test_vendor_servo_does_not_import_the_canvas_or_control_sink():
    with patch.dict(sys.modules, dict.fromkeys(("loco_servo", "loco", "acp", "waist", "common.control"))):
        sys.modules.pop("servo_limits", None)
        module = runpy.run_path(str(HERE / "servo_motion.py"))
        assert module["check_deadband"].__module__ == "servo_limits"


@pytest.mark.parametrize("args", [
    {}, {"input_topic": "relative"}, {"input_topic": "/camera_rgb//depth"},
    {"input_topic": TOPIC, "input_topics": [TOPIC, "/another"]},
    {"input_topic": TOPIC, "input_topics": ["/another"]},
    {"input_topics": TOPIC}, {"input_topic": TOPIC, "dry_run": 0},
    {"input_topic": TOPIC, "dry_run": False, "confirm": True},
])
def test_bad_binding_or_no_privilege(args):
    link = Mock()
    card = LocoServoCard(Mock(), link, False)
    card._subscribe = Mock()
    assert card.dispatch("start", args)["state"] == "error"
    card._subscribe.assert_not_called()
    link.request.assert_not_called()


def test_canvas_and_rearm(clock):
    card = LocoServoCard(Mock(), Mock(), True)
    card._subscribe = Mock()
    bundle = DriverBundle([card])
    bundle.start_all()
    tool, = bundle.get_all_tools()
    assert tool["topic_in"][0]["format"] == "control/velocity"
    assert set(tool["inputSchema"]["x-action-params"]) == {"info", "pause"}
    call = lambda action, **kwargs: bundle.dispatch("loco_servo", dict(action=action, **kwargs))
    assert call("info")["control_interface"]["footprint"]["half_width"] == .195
    assert call("start", input_topic=TOPIC, dry_run=False)["state"] == "error"
    assert call("start", input_topics=[TOPIC], input_topic=TOPIC)["dry_run"] is True
    first = card.gate
    card._receive(first, json.dumps(command(1)))
    assert first.last["verdict"] == "rejected" and first.values == ZERO
    clock[0] += .002
    frame = json.dumps(command(1, .5, wz=.6, control_interface=INTERFACE))
    card._receive(first, frame)
    assert call("info")["target"] == [.2, 0., 0., 0., 0., .2]
    assert call("pause")["state"] == "paused"
    clock[0] += .1
    assert call("resume")["dry_run"] is True
    card._receive(card.gate, json.dumps(command(2)))
    assert card.gate.last["verdict"] == "rejected" and card.gate.values == ZERO
    card._receive(first, json.dumps(command(2)))
    card._receive(card.gate, frame)
    assert card.gate.last["verdict"] == "rejected"
    assert call("info")["target"] == list(ZERO)
    for bad in ("[]", "{", "x" * 9000):
        card._receive(card.gate, bad)
        assert card.gate.last["verdict"] == "rejected"
    bundle.stop_all()
    assert call("start", input_topic=TOPIC)["state"] == "error"
    card.link.request.assert_not_called()


def test_canvas_instance_config_and_replay(clock):
    card = LocoServoCard(Mock(), Mock(), True)
    card._subscribe = Mock()
    card.link.request.side_effect = lambda kind, packet, timeout: {
        "ok": True, "state": "idle" if packet[1] == "close" else "running"}
    bundle = DriverBundle([card])
    tool, = bundle.get_all_tools()
    assert set(tool["inputSchema"]["properties"]["action"]["enum"]) == {"info", "pause"}
    assert set(tool["inputSchema"]["x-action-params"]) == {"info", "pause"}
    assert set(tool["configSchema"]["properties"]) == {"dry_run", "confirm", "confirmation_id"}
    assert all(field["scope"] == "instance" for field in tool["configSchema"]["properties"].values())
    call = lambda action, **args: bundle.dispatch("loco_servo", dict(instance_id="one", action=action, **args))
    code = call("info")["confirmation_id"]
    cfg = {"dry_run": False, "confirm": True, "confirmation_id": code}
    for _ in range(2):  # Explicit save, then Core auto-config before start.
        result = call("config", **cfg)
        assert result["dry_run"] is False and result["confirm"] and result["confirmation_valid"]
    card.link.request.assert_not_called()
    assert call("start", input_topic=TOPIC)["dry_run"] is False
    assert not call("config", **cfg)["confirmation_valid"]
    assert call("start", input_topic=TOPIC)["state"] == "error"
    assert call("pause")["state"] == "stopping"
    assert wait_status(card, "paused")["dry_run"]
    assert not call("config", **cfg)["confirmation_valid"]
    assert call("resume")["dry_run"] is True
    assert call("stop")["state"] == "idle"
    assert call("info")["confirmation_id"] != code
    assert not call("config", **cfg)["confirmation_valid"]
    assert call("start", input_topic=TOPIC)["state"] == "error"
    assert [c.args[1][1] for c in card.link.request.call_args_list] == ["open", "close"]


def test_reconnect_without_instance_never_sets_or_replaces_live_config(clock):
    card = LocoServoCard(Mock(), Mock(), True)
    card._subscribe = Mock()
    card.link.request.side_effect = lambda kind, packet, timeout: {
        "ok": True, "state": "idle" if packet[1] == "close" else "running"}
    bundle = DriverBundle([card])
    call = lambda action, **args: bundle.dispatch("loco_servo", dict(action=action, **args))
    code = call("info", instance_id="one")["confirmation_id"]
    live = dict(dry_run=False, confirm=True, confirmation_id=code)
    assert call("config", **live)["state"] == "error"
    assert not card.settings and call("start", instance_id="two", input_topic=TOPIC)["dry_run"]
    call("stop")
    card.link.request.assert_not_called()
    live["confirmation_id"] = call("info", instance_id="one")["confirmation_id"]
    assert call("config", instance_id="one", **live)["confirmation_valid"]
    assert call("config", dry_run=True, confirm=False)["state"] == "error"
    assert call("start", input_topic=TOPIC)["state"] == "error"
    assert not call("start", instance_id="one", input_topic=TOPIC)["dry_run"]
    assert call("stop")["state"] == "idle"
    assert [c.args[1][1] for c in card.link.request.call_args_list] == ["open", "close"]


@pytest.mark.parametrize("cause", ["instance", "restart", "timeout", "failed_start", "pause", "stop",
                                    "wrong_type", "no_confirm", "no_permission", "missing_id"])
def test_confirmation_only_for_one_instance_and_start(clock, cause):
    card = LocoServoCard(Mock(), Mock(), True)
    cfg = prepare_live(card)
    if cause == "instance":
        cfg["instance_id"] = "other"
    if cause in ("restart", "no_permission"):
        card = LocoServoCard(Mock(), Mock(), cause == "restart")
    if cause == "timeout":
        clock[0] += 120.
    if cause == "failed_start":
        assert card.dispatch("start", {"instance_id": "one"})["state"] == "error"
    if cause in ("pause", "stop"):
        card.dispatch(cause, {})
    if cause == "wrong_type":
        cfg["confirm"] = "true"
    if cause == "no_confirm":
        cfg["confirm"] = False
    if cause == "missing_id":
        cfg.pop("instance_id")
    card._subscribe = Mock()
    assert not card.dispatch("config", cfg).get("confirmation_valid")
    assert card.dispatch("start", {"instance_id": cfg.get("instance_id", ""), "input_topic": TOPIC})["state"] == "error"
    card._subscribe.assert_not_called()
    card.link.request.assert_not_called()


def test_binding_validates_ros_type_not_camera_card_name():
    card = LocoServoCard(Mock(), Mock(), False)
    card._subscribe = Mock()
    result = card.dispatch("start", {"input_topic": "/camera_rgb/depth"})
    assert result["state"] == "ready" and result["dry_run"]
    card._subscribe.assert_called_once()
    card.link.request.assert_not_called()


def test_core_callbacks_and_tick_do_not_wait_for_blocked_vendor(clock):
    card = LocoServoCard(Mock(), Mock(), True)
    card._subscribe = Mock()
    entered, release, done = threading.Event(), threading.Event(), threading.Event()
    frames = []

    def request(kind, packet, timeout, cancelled=None):
        if packet[1] == "frame":
            frames.append(packet[2])
            if len(frames) == 1:
                entered.set()
                assert release.wait(3)
            else:
                done.set()
        return {"ok": True, "state": "idle" if packet[1] == "close" else "running"}

    card.link.request.side_effect = request
    assert start_live(card)["state"] == "ready"
    gate = card.gate
    clock[0] += .01
    with ThreadPoolExecutor(max_workers=1) as executor:
        def push(seq, vx):
            executor.submit(card._receive, gate, json.dumps(command(seq, vx))).result(timeout=1)
        try:
            push(1, .5)
            assert entered.wait(1)
            info = executor.submit(card.dispatch, "info", {}).result(timeout=.5)
            assert info["state"] == "busy" and info["live_session_reserved"] and info["dry_run"] is False
            assert "vendor" not in info and "未确认" in info["message"]
            assert [c.args[1][1] for c in card.link.request.call_args_list] == ["open", "frame"]
            clock[0] += .201
            assert gate.condition.acquire(timeout=1)
            try:
                gate.tick()
                assert gate.values == ZERO and gate.sink.holding
            finally:
                gate.condition.release()
            push(2, .5)
            push(3, 0.)
            push(4, .5)
            assert gate.pending["seq"] == 3
        finally:
            release.set()
    assert done.wait(1)
    card.stop()
    assert [(f["seq"], f["values"][0]) for f in frames] == [(1, .2), (3, 0.)]


@pytest.mark.parametrize("background_first", [False, True])
@pytest.mark.parametrize("stop_priority", [50, 0])
def test_pending_brake_survives_outranked_source(clock, background_first, stop_priority):
    card = LocoServoCard(Mock(), Mock(), True)
    card._subscribe = Mock()
    entered, release, done = threading.Event(), threading.Event(), threading.Event()
    frames = []

    def request(kind, packet, timeout, cancelled=None):
        if packet[1] == "frame":
            frames.append(packet[2])
            if len(frames) == 1:
                entered.set()
                assert release.wait(3)
            else:
                done.set()
        return {"ok": True, "state": "idle" if packet[1] == "close" else "running"}

    card.link.request.side_effect = request
    assert start_live(card)["state"] == "ready"
    try:
        clock[0] += .01
        turn = .2 if background_first else 0.
        card._receive(card.gate, json.dumps(command(1, .2, wz=turn)))
        assert entered.wait(1)
        clock[0] += .06
        stop = command(2, 0., wz=turn, priority=stop_priority)
        low = command(1, 0., source="background", priority=1)
        for packet in ((low, stop) if background_first else (stop, low)):
            card._receive(card.gate, json.dumps(packet))
        release.set()
        assert done.wait(.5), (frames, card.gate.last, card.gate.values)
        assert [(p["source"], p["seq"], p["values"][0], p["values"][5]) for p in frames] == [
            ("mcp__actucore__navi", 1, .2, turn), ("mcp__actucore__navi", 2, 0., turn)]
        assert card.gate.values == (0., 0., 0., 0., 0., turn)
    finally:
        release.set()
        card.stop()


@pytest.mark.parametrize("priority,elapsed,accepted", [(1, .3, False), (1, .302, True), (50, .06, True), (60, .06, True)])
def test_buffer_source_priority_and_watchdog_match_sink(clock, priority, elapsed, accepted):
    gate = TwistGate()
    assert gate.submit(command(1, .2))
    clock[0] += elapsed
    other = command(1, 0., source="other", priority=priority)
    with gate.condition:
        gate.enqueue(other)
        assert (gate.pending is other) is accepted
        # Enqueuing cannot itself consume a sequence or reserve the source.
        assert (gate.submit(other) is not None) is accepted


def test_expired_pending_brake_does_not_block_fresh_command(clock):
    gate = TwistGate()
    assert gate.submit(command(1))
    with gate.condition:
        gate.enqueue(command(2, 0., ttl_ms=30))
        clock[0] += .06
        gate.enqueue(command(3))
        assert gate.pending["seq"] == 3


@pytest.mark.parametrize("close_fault", [False, True])
def test_forwarder_thread_start_failure_rolls_back(clock, monkeypatch, close_fault):
    card = LocoServoCard(Mock(), Mock(), True)
    node = Mock()
    gates = []

    def subscribe(topic, gate):
        gates.append(gate)
        card.node = node

    def request(kind, packet, timeout):
        if packet[1] == "close":
            if close_fault:
                return {"ok": False, "state": "error", "stop_fault": "未确认停车"}
            return {"ok": True, "state": "idle", "published": None, "standstill_confirmed": None}
        return {"ok": True, "state": "running"}

    card._subscribe = subscribe
    card.link.request.side_effect = request
    monkeypatch.setattr(threading.Thread, "start", Mock(side_effect=RuntimeError("cannot start thread")))
    try:
        result = start_live(card)
    except RuntimeError:
        pytest.fail(f"thread startup leaked {card.dispatch('info', {})} {card.link.request.call_args_list}")
    assert result["state"] == "error" and "cannot start thread" in result["message"]
    assert result["dry_run"] is not close_fault
    assert result["live_session_reserved"] is close_fault
    assert card.gate is card.node is None
    card.ros.executor_core.remove_node.assert_called_once_with(node)
    node.destroy_node.assert_called_once()
    card._receive(gates[0], json.dumps(command(1)))
    assert [c.args[1][1] for c in card.link.request.call_args_list] == ["open", "close"]
    assert len({c.args[1][0] for c in card.link.request.call_args_list}) == 1
    if close_fault:
        assert result["vendor"]["stop_fault"] == "未确认停车"
        assert card.dispatch("start", {"input_topic": TOPIC})["state"] == "error"
    else:
        assert card.dispatch("start", {"input_topic": TOPIC})["dry_run"]
        card.stop()


def test_pause_cancels_waiting_frame_before_ipc_lock(clock):
    card = LocoServoCard(Mock(), Mock(), True)
    card._subscribe = Mock()
    entered, cancelled_before_send = threading.Event(), threading.Event()

    def request(kind, packet, timeout, cancelled=None):
        if packet[1] == "frame":
            entered.set()
            if cancelled.wait(1):
                cancelled_before_send.set()
                return {"state": "cancelled"}
        return {"ok": True, "state": "idle" if packet[1] == "close" else "running"}

    card.link.request.side_effect = request
    assert start_live(card)["state"] == "ready"
    clock[0] += .01
    card._receive(card.gate, json.dumps(command(1)))
    assert entered.wait(1)
    assert card.dispatch("pause", {})["state"] == "stopping"
    assert wait_status(card, "paused")["dry_run"]
    assert cancelled_before_send.is_set()


def test_raw_bounds_and_rate_admission_never_bypass_stop(clock):
    gate = TwistGate()
    assert gate.submit(command(1, .51)) is None and "outside" in gate.last["reason"]
    assert gate.submit(command(1, .5)) and gate.values[0] == .2
    assert gate.submit(command(2, .5)) is None and gate.values[0] == .2
    assert gate.submit(command(3, 0., .3)) and gate.values == ZERO


def test_stop_budget_preserves_lease_and_latches_unknown_release(clock):
    engine, _, _ = run_live()
    def release(add, deadline):
        assert not add and deadline - time.monotonic() == 3.
        engine.io.publish.assert_called_with((0., 0., 0.))
        clock[0] += .18
    engine.io.register.side_effect = release
    closed = send(engine, "close")
    assert closed["state"] == "stopping" and not closed["stop_fault"]
    assert engine.expires == 100.2


@pytest.mark.parametrize("values", [(0.,)*5, (.51, 0, 0, 0, 0, 0), (.01, 0, 0, 0, 0, 0),
                                    (0, 0, .1, 0, 0, 0), (0, 0, 0, 0, 0, True)])
def test_vendor_refuses_corrupt_ipc_before_registration(clock, values):
    engine, _, _ = sample()
    assert send(engine, "open")["ok"]
    assert not send(engine, values=values)["ok"]
    engine.io.publish.assert_not_called()
    engine.io.register.assert_not_called()


def test_stop_partial_stop_reverse_and_expiry(clock):
    gate = TwistGate()
    for i, target in enumerate((.2, .4, .5)):
        assert gate.submit(command(i, .5, .2, .4)) is not None
        assert gate.values[0] == target
        clock[0] += .1
    gate.submit(command(4, -.5, 0., .4))
    assert gate.values == (0., 0., 0., 0., 0., .4)
    clock[0] += .1
    gate.submit(command(5, -.5, 0., .4))
    assert gate.values[0] == -.2
    gate.submit(command(6, 0.))
    assert gate.values == ZERO
    clock[0] += .1
    gate.submit(command(7, .4, ttl_ms=50))
    clock[0] += .06
    gate.tick()
    assert gate.values == ZERO and gate.sink.holding
    assert gate.submit(command(7)) is None
    assert gate.submit(command(8, source="other", priority=40)) is None
    assert gate.submit(command(8, .5)) is not None
    assert gate.values[0] == .2


@pytest.mark.parametrize("bad", [
    {"vx": .51}, {"vx": .01}, {"vy": float("nan")}, {"wz": float("inf")}, {"values": [0, 0, .1, 0, 0, 0]},
    {"ttl_ms": 5000}, {"ttl_ms": 0}, {"obs_stamp_ms": None}, {"stamp_ms": 99999}, {"obs_stamp_ms": 99500},
    {"stamp_ms": 100001}, {"schema": "other"}, {"mode": "joint"}, {"frame": "map"}, {"priority": True},
    {"units": {"angular": "deg/s"}}, {"control_interface": {"dof": 3}}, {"source": " "}, {"gripper": .3},
])
def test_invalid_not_forwarded(clock, bad):
    gate = TwistGate()
    with suppress(ValueError):
        assert gate.submit(command(1, **bad)) is None
    assert gate.values == ZERO


def sample():
    stamp = N(sec=100, nanosec=0)
    header = N(stamp=stamp, frame_id="odom")
    owner = N(name="", priority=0, timeout=0)
    state = N(header=header, form_state=N(current_form=2), is_fallen=False, lift_state=N(is_lifted=False),
              is_moving=False, posture=N(roll=0., pitch=0.), motion_status=N(player_state=N(value=0)),
              held_state=N(hand_held=1, is_held=False), fsm_state=N(current_state=2),
              action_info=N(action_desc="BIPED_WALK_RUN", current_action=N(value=1002), status=N(value=100)),
              input_source=owner)
    odom = N(header=header, child_frame_id="base_link",
             pose=N(pose=N(position=N(x=0., y=0., z=0.), orientation=N(x=0., y=0., z=0., w=1.))),
             twist=N(twist=N(linear=N(x=0., y=0.), angular=N(z=0.))))
    motion = N(sample=(100., state), state={"busy": False})
    io = Mock()
    io.read.return_value = state.action_info, owner
    engine = ServoMotion(motion, io)
    engine.observe_odom(odom)
    engine.observe_battery(N(header=header, status=4, remaining_capacity_percentage=90, power_request=0))
    return engine, state, owner


def send(engine, action="frame", values=(.2, 0., 0., 0., 0., 0.), token="one", seq=1):
    return engine.handle(token, action, dict(values=values, expires=time.monotonic()+.2, source="navi", seq=seq),
                         time.monotonic()+.2)


def run_live():
    engine, state, owner = sample()
    assert send(engine, "open")["ok"]
    assert send(engine)["state"] == "priming"
    engine.io.publish.assert_called_once_with((0., 0., 0.))
    owner.name, owner.priority, owner.timeout = SOURCE, PRIORITY, 300
    assert send(engine, seq=2)["published"] == [.2, 0., 0.]
    return engine, state, owner


@pytest.mark.parametrize("fault", [
    "battery", "battery_low", "charging", "odom", "age", "frame_id", "vy", "wz", "rc", "fall", "held",
    "conflict", "fsm", "tilt", "estop", "unknown", "lift", "player", "moving", "stand", "transition",
])
def test_deny_before_source_or_publish(clock, fault):
    engine, state, owner = sample()
    odom = engine.odom[1]
    if fault == "battery":
        engine.battery = None
    if fault == "battery_low":
        engine.battery[1].remaining_capacity_percentage = 25
    if fault == "charging":
        engine.battery[1].status = 1
    if fault == "odom":
        engine.odom = None
    if fault == "age":
        clock[0] += .51
    if fault == "frame_id":
        odom.child_frame_id = "camera"
    if fault == "vy":
        odom.twist.twist.linear.y = float("nan")
    if fault == "wz":
        odom.twist.twist.angular.z = .1
    if fault == "rc":
        owner.name = "rc"
    if fault == "fall":
        state.is_fallen = True
    if fault == "held":
        state.held_state.hand_held = 0
    if fault == "conflict":
        engine.io.read.return_value = N(action_desc="PASSIVE_DEFAULT", current_action=N(value=1), status=N(value=100)), owner
    if fault == "fsm":
        state.fsm_state.current_state = 4
    if fault == "tilt":
        state.posture.roll = 1.
    if fault == "estop":
        state.action_info.current_action.value = 2
    if fault == "unknown":
        state.action_info.current_action.value = 0
    if fault == "lift":
        state.lift_state.is_lifted = True
    if fault == "player":
        state.motion_status.player_state.value = 2
    if fault == "moving":
        state.is_moving = True
    if fault == "stand":
        state.action_info.action_desc = "BIPED_STAND_DEFAULT"
    if fault == "transition":
        state.action_info.status.value = 200
    assert not send(engine, "open")["ok"]
    assert not send(engine)["ok"]
    engine.io.publish.assert_not_called()
    engine.io.register.assert_not_called()


@pytest.mark.parametrize("reason", ["owner", "battery", "drop", "tilt", "expiry", "expired_ipc", "overflow"])
def test_watchdogs_and_takeover_lock(clock, reason):
    engine, state, owner = run_live()
    if reason == "owner":
        owner.name = "rc"
    if reason == "battery":
        engine.battery = None
    if reason == "drop":
        state.is_fallen = True
    if reason == "tilt":
        state.posture.pitch = 1.
    if reason == "expiry":
        clock[0] += .2
    if reason == "expired_ipc":
        engine.handle("one", "frame", dict(values=(.2, 0, 0, 0, 0, 0), expires=99.), 100.1)
    if reason == "overflow":
        engine.odom[1].twist.twist.linear.y = .51
    engine.tick()
    assert engine.io.publish.call_args.args[0] == (0., 0., 0.)
    assert engine.io.register.call_args.args[0] is False
    assert not send(engine, seq=3)["ok"]
    assert not send(engine, token="stale")["ok"]
    assert len(engine.io.publish.call_args_list) == 3


@pytest.mark.parametrize("fault", ["publish", "register"])
def test_failed_stop_never_rearms(clock, fault):
    engine, state, owner = run_live()
    getattr(engine.io, fault).side_effect = RuntimeError("stop failed")
    result = send(engine, values=ZERO, seq=3) if fault == "publish" else send(engine, "close")
    assert not result["ok"] and result["stop_fault"] and result["execution_confirmed"] is False
    assert not send(engine, "close")["ok"]
    assert not send(engine, "open", token="two")["ok"]
    assert not send(engine, seq=4)["ok"]


def test_body_reservation_and_manual_interrupt(clock):
    engine, _, _ = run_live()
    sent = []
    session = LinkSession(Mock(), sent.append, engine.motion, servo=engine)
    session.handle("reserve_teaching", "r1", "rec", 101.)
    assert not sent[-1][-1]["body_idle"]
    session.handle("motion", "r2", ("wave", "preset"), 101.)
    assert not sent[-1][-1]["accepted"]
    session.handle("locomotion", "r3", ("move", {"_tool_name": "loco"}), 101.)
    assert not sent[-1][-1]["accepted"]
    session.handle("locomotion", "r4", ("stop_move", {"_tool_name": "loco"}), 101.)
    assert not sent[-1][-1]["ok"]
    assert engine.io.publish.call_args.args[0] == (0., 0., 0.)


@pytest.mark.parametrize("cleanup", [False, True])
def test_teleop_refused_servo_open_can_be_closed_after_lost_reply(clock, cleanup):
    engine, _, _ = sample()
    backend = Mock(active=True, cleanup_pending=cleanup)
    replies = []
    session = TeleopLinkSession(Mock(), replies.append, engine.motion, teleop=backend, servo=engine)
    token = ("navi", "attempt")
    session.handle("servo", "attempt", (token, "open", {}), 101.)
    assert replies[-1][2]["ok"] is False and "遥操" in replies[-1][2]["message"]
    # A timeout on the refused open can only be cleared by that exact attempt.
    session.handle("servo", "old", (("navi", "other"), "close", {}), 101.)
    assert replies[-1][2]["ok"] is False
    session.handle("servo", "close", (token, "close", {}), 101.)
    proof = replies[-1][2]
    assert proof["open_refused"] and proof["standstill_confirmed"] is None
    assert not engine.busy and not engine.io.mock_calls and not backend.mock_calls
    backend.active = backend.cleanup_pending = False
    session.handle("servo", "next", (("navi", "next"), "open", {}), 101.)
    assert replies[-1][2]["ok"] is True


def test_teleop_child_refuses_until_servo_stop_feedback(clock):
    engine, state, owner = run_live()
    replies = []
    backend = Mock(active=False, cleanup_pending=False)
    with patch("teleop_robot.UpperBodyTeleopBackend", return_value=backend):
        session = _teleop_session(Mock(), replies.append, engine.motion, None,
                                  acquire_cancel=threading.Event(), servo=engine)

    def check_refused():
        session.handle("teleop", "probe", ("availability", {}), 101.)
        assert replies[-1][2]["available"] is False
        for action in ("acquire", "command"):
            session.handle("teleop", action, (action, {}), 101.)
            assert replies[-1][2]["ok"] is False
        assert not backend.mock_calls

    check_refused()
    clock[0] += .02
    session.tick(allow_publish=False)
    assert engine.io.publish.call_count == 2
    session.handle("locomotion", "interrupt", ("stop_move", {}), 101.)
    assert engine.io.publish.call_args.args[0] == (0., 0., 0.)
    session.handle("servo", "close", ("one", "close", {}), 101.)
    assert replies[-1][2]["state"] == "stopping"
    check_refused()
    owner.name = ""
    for delta in (.1, .3, .5, .72):
        clock[0] = 100. + delta
        state.header.stamp.nanosec = int(delta * 1e9) - 10
        engine.motion.sample = clock[0], state
        engine.observe_odom(engine.odom[1])
        session.tick()
    assert engine.standstill is True
    session.handle("teleop", "probe", ("availability", {}), 101.)
    assert replies[-1][2]["available"] is True
    session.handle("teleop", "acquire", ("acquire", {}), 101.)
    backend.acquire.assert_called_once()


@pytest.mark.parametrize("lost", [False, True])
def test_teleop_parent_checks_servo_reservation_even_on_reconnect(lost):
    link = TeleopVendorLink(93)
    link._ready, link._conn = True, Mock()
    if lost:
        link._conn.send.side_effect = BrokenPipeError("lost")
        assert link.request("servo", ("one", "open", {}), .2)["state"] == "unknown"
        link._lost(Mock(is_alive=Mock(return_value=False)), link._conn)
        link._ready, link._conn = True, Mock()
    else:
        with ThreadPoolExecutor(max_workers=1) as worker:
            link._conn.send.side_effect = lambda p: worker.submit(link._route, ("reply", p[1], {"ok": True}))
            assert link.request("servo", ("one", "open", {}), .2)["ok"]
        link._conn.send.reset_mock(side_effect=True)
    assert link.request("teleop", ("availability", {}), .1)["available"] is False
    for action in ("acquire", "command"):
        assert link.request("teleop", (action, {}), .1)["ok"] is False
    link._conn.send.assert_not_called()
    assert link._servo_session == "one" and not link._pending and not link.busy()


def test_teleop_takeover_does_not_queue_behind_pending_servo_close():
    link = TeleopVendorLink(93)
    link._ready, link._conn = True, Mock()
    link._servo_session, link._servo_closing = "one", True
    with patch.object(link, "_call") as call:
        assert link.request("teleop", ("acquire", {}), .1)["ok"] is False
        call.acquire.assert_not_called()
    link._conn.send.assert_not_called()


def test_only_new_still_samples_confirm_a_stop(clock):
    engine, state, owner = run_live()
    result = send(engine, "close")
    assert result["state"] == "stopping" and not result["standstill_confirmed"]
    owner.name = ""
    assert not send(engine, "open", token="two")["ok"]
    for delta in (.1, .3, .5, .72):
        clock[0] = 100. + delta
        state.header.stamp.nanosec = int(delta * 1e9) - 10
        engine.motion.sample = clock[0], state
        engine.observe_odom(engine.odom[1])
        engine.tick()
    assert send(engine, "info")["standstill_confirmed"] is True
    assert send(engine, "open", token="two")["ok"]
    assert not send(engine, token="one")["ok"]


def test_unconfirmed_stop_latches_after_time_budget(clock):
    engine, _, _ = run_live()
    send(engine, "close")
    clock[0] += 4.1
    status = send(engine, "info")
    assert status["state"] == "error" and "未确认停稳" in status["stop_fault"]
    assert not send(engine, "open", token="two")["ok"]


@pytest.mark.parametrize("stream,name", [("odom", "/odom"), ("motion", "运控状态"), ("battery", "电池")])
@pytest.mark.parametrize("ahead_ns", [1, 1_000_000])
def test_clock_diagnostic_future_feedback_never_arms(clock, stream, name, ahead_ns):
    engine, _, _ = sample()
    obj, attr = (engine.motion, "sample") if stream == "motion" else (engine, stream)
    received, msg = deepcopy(getattr(obj, attr))
    msg.header.stamp.nanosec = ahead_ns
    setattr(obj, attr, (received, msg))
    result = send(engine, "open")
    assert not result["ok"] and name in result["message"] and "超前" in result["message"]
    assert "时钟同步" in result["message"] and "允许超前 0 ms" in result["message"]
    timing = result["feedback"]["timestamps"][name]
    assert timing["source_age_ms"] == -ahead_ns / 1e6 and timing["received_age_ms"] == 0
    engine.io.register.assert_not_called()
    engine.io.publish.assert_not_called()


@pytest.mark.parametrize("received,source", [(99.499, 100.), (100., 99.499), (100., 96.6)])
def test_clock_diagnostic_distinguishes_stale_receipt_and_source(clock, received, source):
    engine, _, _ = sample()
    odom = deepcopy(engine.odom[1])
    stamp = odom.header.stamp
    stamp.sec, stamp.nanosec = divmod(round(source * 1e9), 1_000_000_000)
    engine.odom = received, odom
    rejected = send(engine, "open")
    assert not rejected["ok"] and "过期" in rejected["message"]
    timing = rejected["feedback"]["timestamps"]["/odom"]
    assert timing["received_age_ms"] == pytest.approx((100.-received)*1000)
    assert timing["source_age_ms"] == pytest.approx((100.-source)*1000)
    assert timing["max_age_ms"] == 500 and "500 ms" in rejected["message"]
    engine.io.register.assert_not_called()
    engine.io.publish.assert_not_called()


def test_clock_diagnostic_after_brake_requires_a_new_source_stamp(clock):
    engine, state, owner = run_live()
    send(engine, "close")
    owner.name = ""
    clock[0] += .1
    state.header.stamp.sec, state.header.stamp.nanosec = 99, 990_000_000
    engine.motion.sample = clock[0], state
    engine.observe_odom(engine.odom[1])
    report = send(engine, "info")
    assert report["state"] == "stopping" and not report["standstill_confirmed"]
    assert "运控" in report["brake_error"] and "停车" in report["brake_error"]
    assert "10 ms" in report["brake_error"] and "时钟同步" in report["brake_error"]


def test_clock_diagnostic_in_motion_preserves_immediate_braking(clock):
    engine, _, _ = run_live()
    engine.odom[1].header.stamp.nanosec = 1_000_000
    engine.io.publish.reset_mock()
    engine.tick()
    engine.io.publish.assert_called_once_with((0., 0., 0.))
    assert not engine.registered and "时钟同步" in engine.fault
    assert engine.status()["feedback"]["timestamps"]["/odom"]["source_age_ms"] == -1


def test_failed_registration_is_not_automatically_retried(clock):
    engine, _, _ = sample()
    send(engine, "open")
    engine.io.register.side_effect = TimeoutError("late ack")
    assert not send(engine)["ok"]
    assert not send(engine, seq=2)["ok"]
    assert not send(engine, "close")["ok"]
    engine.io.register.assert_called_once()
    engine.io.publish.assert_not_called()


def test_expired_during_ownership_handshake(clock):
    engine, state, owner = sample()
    assert send(engine, "open")["ok"]
    assert send(engine)["state"] == "priming"
    owner.name, owner.priority, owner.timeout = SOURCE, PRIORITY, 300

    def slow_read(deadline):
        clock[0] = deadline + .001
        return state.action_info, owner

    engine.io.read.side_effect = slow_read
    assert not send(engine, seq=2)["ok"]
    assert all(not any(c.args[0]) for c in engine.io.publish.call_args_list)


def test_driver_to_session_restart_and_old_callbacks(clock):
    old, _, _ = sample()
    session = [old]
    card = LocoServoCard(Mock(), Mock(), True)
    card._subscribe = Mock()
    card.link.request.side_effect = lambda kind, args, timeout, **kw: session[0].handle(*args, time.monotonic() + timeout)
    assert start_live(card)["state"] == "ready"
    clock[0] += .01
    old_gate = card.gate
    session[0], _, _ = sample()
    card._receive(old_gate, json.dumps(command(1)))
    result = card.dispatch("info", {})
    assert result["state"] == "error" and result["dry_run"] is False and result["live_session_reserved"]
    card._receive(old_gate, json.dumps(command(2)))
    session[0].io.publish.assert_not_called()
    session[0].io.register.assert_not_called()


def test_preflight_failure_does_not_lock_out_dry_run(clock):
    engine, state, owner = sample()
    owner.name = "rc"
    card = LocoServoCard(Mock(), Mock(), True)
    card._subscribe = Mock()
    card.link.request.side_effect = lambda kind, args, timeout: engine.handle(*args, time.monotonic() + timeout)
    result = start_live(card)
    assert result["state"] == "error" and "rc" in result["message"]
    assert not engine.busy
    assert card.dispatch("start", {"input_topic": TOPIC})["dry_run"] is True
    engine.io.publish.assert_not_called()


@pytest.mark.parametrize("repeat", ["both", "odom", "motion"])
def test_replayed_feedback_cannot_release_the_base(clock, repeat):
    engine, state, owner = run_live()
    send(engine, "close")
    owner.name = ""
    odom = deepcopy(engine.odom[1])
    for received, source in ((.1, .1), (.3, .24), (.5, .24), (.72, .24)):
        clock[0] = 100. + received
        state.header.stamp.nanosec = int((received if repeat == "odom" else source) * 1e9) - 10
        odom.header.stamp.nanosec = int((received if repeat == "motion" else source) * 1e9) - 10
        engine.motion.sample = clock[0], state
        engine.observe_odom(odom)
        engine.tick()
    status = send(engine, "info")
    assert status["standstill_confirmed"] is False, status
    assert not send(engine, "open", token="two")["ok"]


@pytest.mark.parametrize("invalid", [{"frame": "map"}, {"units": {"linear": "cm/s", "angular": "rad/s", "time": "s"}},
                                    {"frame_id": "map"}, {"control_interface": {"frame_id": "head"}},
                                    {"header": {"frame_id": "camera"}},
                                    {"source": "mcp__actucore__navi_head"}, {"format": "control/head_velocity"},
                                    {"joint_names": ["hx", "hy", "hz", "roll", "pitch", "yaw"]},
                                    {"control_interface": {"frame": "map"}}, {"units": None},
                                    {"control_interface": {"units": {"linear": "m/s", "angular": "deg/s"}}}])
def test_wrong_units_and_frame_are_not_forwarded(clock, invalid):
    card = LocoServoCard(Mock(), Mock(), True)
    card._subscribe = Mock()
    card.link.request.return_value = {"ok": True, "state": "running"}
    assert start_live(card)["state"] == "ready"
    clock[0] += .01
    card._receive(card.gate, json.dumps(command(1, **invalid)))
    assert card.gate.last["verdict"] == "rejected"
    card.link.request.assert_called_once()
    card.stop()


def test_new_frame_after_expiry_before_timer(clock):
    gate = TwistGate()
    gate.submit(command(1, .5))
    clock[0] += .1
    gate.submit(command(2, .5, ttl_ms=50))
    assert gate.values[0] == .4
    clock[0] = 100.15
    gate.submit(command(3, .5))
    assert gate.values[0] == .2
    clock[0] = 100.
    engine, _, _ = run_live()
    clock[0] = engine.expires
    assert not send(engine, seq=3)["ok"]
    assert [c.args[0] for c in engine.io.publish.call_args_list] == [(0., 0., 0.), (.2, 0., 0.), (0., 0., 0.)]


@pytest.mark.parametrize("failure", ["zero", "death", "ipc"])
def test_parent_keeps_interlock_after_child_loss(clock, failure):
    link = VendorLink(93)
    engine, _, owner = sample()
    engine.motion.handle = Mock(return_value={"accepted": True})
    session = LinkSession(Mock(), link._route, engine.motion, servo=engine)
    with ThreadPoolExecutor(max_workers=1) as worker:
        def connect():
            link._conn = Mock(send=Mock(side_effect=lambda packet: worker.submit(session.handle, *packet)))
            link._ready = True

        connect()
        assert link.request("servo", ("one", "open", {}), .3)["ok"]
        payload = dict(values=(.2, 0., 0., 0., 0., 0.), expires=100.2, source="navi", seq=1)
        assert link.request("servo", ("one", "frame", payload), .3)["state"] == "priming"
        owner.name, owner.priority, owner.timeout = SOURCE, PRIORITY, 300
        assert link.request("servo", ("one", "frame", dict(payload, seq=2)), .3)["ok"]
        if failure == "zero":
            engine.io.publish.side_effect = RuntimeError("zero publish failed")
            assert link.request("servo", ("one", "close", {}), .3)["stop_fault"]
        if failure == "ipc":
            link._conn.send.side_effect = BrokenPipeError("lost")
            assert link.request("servo", ("one", "close", {}), .3)["state"] == "unknown"
        link._lost(Mock(is_alive=Mock(return_value=False)), link._conn)
        new, _, _ = sample()
        new.motion.handle = Mock(return_value={"accepted": True})
        session = LinkSession(Mock(), link._route, new.motion, servo=new)
        connect()
        assert not link.reserve_teaching("new_recording")
        assert link.request("locomotion", ("move", {"_tool_name": "loco"}), .3)["accepted"] is False
        assert link.request("motion", ("wave", "preset"), .3)["accepted"] is False
        assert not link.request("servo", ("two", "open", {}), .3)["ok"]
        new.motion.handle.assert_not_called()
        assert not link._conn.send.called


def test_parent_releases_only_after_positive_confirmation(clock):
    link = VendorLink(93)
    engine, state, owner = sample()
    session = LinkSession(Mock(), link._route, engine.motion, servo=engine)
    with ThreadPoolExecutor(max_workers=1) as worker:
        link._conn = Mock(send=lambda packet: worker.submit(session.handle, *packet))
        link._ready = True

        def call(action, **args):
            return link.request("servo", ("one", action, args), .3)

        owner.name = "rc"
        assert not call("open")["ok"]
        assert link.reserve_teaching("refused")
        link.release_teaching("refused")
        owner.name = ""
        assert call("open")["ok"]
        assert call("close")["ok"] and link.reserve_teaching("unused")
        assert not link._cancel.is_set()
        link.release_teaching("unused")
        assert call("open")["ok"]
        payload = dict(values=(.2, 0., 0., 0., 0., 0.), expires=100.2, source="navi")
        assert call("frame", seq=1, **payload)["state"] == "priming"
        owner.name, owner.priority, owner.timeout = SOURCE, PRIORITY, 300
        assert call("frame", seq=2, **payload)["ok"]
        assert call("close")["state"] == "stopping"
        assert not link.reserve_teaching("early")
        owner.name = ""
        for delta in (.1, .3, .5, .72):
            clock[0] = 100. + delta
            state.header.stamp.nanosec = int(delta * 1e9) - 10
            engine.motion.sample = clock[0], state
            engine.observe_odom(engine.odom[1])
            result = call("info")
        assert result["standstill_confirmed"] is True
        assert link.reserve_teaching("after")
        assert not link._cancel.is_set()


@pytest.mark.parametrize("moved,interrupt", [
    (False, None), (True, None), (False, "before"), (True, "before"),
    (False, "during"), (True, "during"), (True, "stopping"),
])
def test_servo_release_preserves_only_unrelated_cancellation(clock, moved, interrupt):
    link = VendorLink(93)
    engine, state, owner = sample()
    engine.cancelled = link._cancel
    # The recording worker is separate. Verify its idle probe and, separately,
    # the cancellation check on the shared vendor transport without creating ROS.
    transport = RobotTransport.__new__(RobotTransport)
    transport.cancelled, transport.deadline = link._cancel, 101.
    session = LinkSession(transport, link._route, engine.motion, servo=engine)
    card = LocoServoCard(Mock(), link, True)
    card._subscribe = Mock()
    with ThreadPoolExecutor(max_workers=1) as worker:
        def deliver(packet):
            if packet[0] == "servo" and packet[2][1] == "close":
                assert link._cancel.is_set()
                if interrupt == "during":
                    # Cancel from another thread while send holds the pipe lock.
                    worker.submit(link.cancel).result(timeout=.5)
            worker.submit(session.handle, *packet)
        link._conn, link._ready = Mock(send=deliver), True
        assert start_live(card)["state"] == "ready"
        if moved:
            payload = dict(values=(.2, 0., 0., 0., 0., 0.), expires=100.2, source="navi")
            def frame(seq):
                return link.request("servo", (card.token, "frame", dict(payload, seq=seq)), .3)
            assert frame(1)["state"] == "priming"
            owner.name, owner.priority, owner.timeout = SOURCE, PRIORITY, 300
            assert frame(2)["ok"]
            engine.io.publish.assert_called_with((.2, 0., 0.))
        if interrupt == "before":
            link.cancel()
        result = card.dispatch("stop", {})
        if moved:
            assert result["state"] == "stopping" and link._cancel.is_set()
            engine.io.publish.assert_called_with((0., 0., 0.))
            assert not link.reserve_teaching("early")
            if interrupt == "stopping":
                link.cancel()
            owner.name = ""
            for dt in (.1, .3, .5, .72):
                clock[0] = 100. + dt
                state.header.stamp.nanosec = int(dt * 1e9) - 10
                engine.motion.sample = clock[0], state
                engine.observe_odom(engine.odom[1])
                result = card.dispatch("info", {})
                if dt < .72:
                    assert link._cancel.is_set() and not link.reserve_teaching("early")
            assert result["vendor"]["standstill_confirmed"] is True
        else:
            engine.io.publish.assert_not_called()
        assert result["state"] == "idle" and not result["live_session_reserved"]
        assert link.reserve_teaching("after")
        if interrupt is None:
            transport.check()
            link.cancel(servo_token="former-session")
            transport.check()
        else:
            with pytest.raises(RuntimeError, match="请求已取消"):
                transport.check()


@pytest.mark.parametrize("source_at_third", [.12, .7, 0.])
def test_backwards_future_and_old_samples_break_confirmation(clock, source_at_third):
    engine, state, owner = run_live()
    send(engine, "close")
    owner.name = ""
    for received, source in ((.1, .1), (.3, .24), (.5, source_at_third), (.72, .72)):
        clock[0] = 100. + received
        state.header.stamp.nanosec = max(0, int(source * 1e9) - 10)
        engine.motion.sample = clock[0], state
        engine.observe_odom(engine.odom[1])
        engine.tick()
    assert send(engine, "info")["standstill_confirmed"] is False
    assert not send(engine, "open", token="two")["ok"]


def test_timeout_and_late_reply_preserve_interlock():
    link = VendorLink(93)
    link._ready, link._conn = True, Mock()
    assert link.request("servo", ("one", "open", {}), .02)["state"] == "unknown"
    rid = link._conn.send.call_args.args[0][1]
    link._route(("reply", rid, {"ok": True, "state": "idle", "standstill_confirmed": True}))
    assert not link.reserve_teaching("no")
    assert not link.request("servo", ("two", "open", {}), .2)["ok"]
    assert not link.request("locomotion", ("move", {}), .2)["accepted"]
    link._conn.send.assert_called_once()


@pytest.mark.parametrize("case", ["refused_open", "accepted_open", "unused_close", "confirmed_info"])
@pytest.mark.parametrize("late", [False, True])
def test_servo_waiter_and_router_agree_at_deadline(clock, case, late):
    link = VendorLink(93)
    engine, state, _ = sample()
    card = LocoServoCard(Mock(), link, True)
    card._subscribe = Mock()
    state.is_fallen = case == "refused_open"
    target = case.split("_")[1]
    started, expired = threading.Event(), threading.Event()
    traces = []

    class CrossDeadline(threading.Event):
        # Force the real reader to hold the link lock across the waiter
        # timeout. No sleeps or dependence on thread scheduling jitter.
        def set(self):
            started.set()
            assert expired.wait(1)
            super().set()

        def wait(self, timeout=None):
            assert started.wait(1)
            clock[0] = deadline + .000001
            expired.set()
            return False

    def route(event):
        if event[1] == crossing:
            clock[0] = deadline if late else deadline - .000001
        link._route(event)
        if event[1] == crossing:
            started.set()  # A truly late reply never sets its slot event.

    session = LinkSession(Mock(), route, engine.motion, servo=engine)
    deadline = crossing = None
    with ThreadPoolExecutor(max_workers=1) as worker:
        def transmit(packet):
            nonlocal deadline, crossing
            _, rid, (identity, action, _), _ = packet
            traces.append((identity, action))
            if action == target and crossing is None:
                crossing = rid
                slot = link._pending[rid]
                deadline = slot["servo"][2]
                slot["done"] = CrossDeadline()
            worker.submit(session.handle, *packet)

        link._conn, link._ready = Mock(send=transmit), True
        result = start_live(card)
        if target == "open":
            assert result["state"] == "error" and result["dry_run"] and card.gate is None
            engine.io.register.assert_not_called()
            engine.io.publish.assert_not_called()
        else:
            assert result["state"] == "ready"
            if target == "info":
                frame = dict(values=(.2, 0., 0., 0., 0., 0.), expires=100.2, source="navi", seq=1)
                assert link.request("servo", (card.token, "frame", frame), .3)["state"] == "priming"
                assert card.dispatch("stop", {})["state"] == "stopping"
                for delta in (.1, .3, .5, .72):
                    clock[0] = 100. + delta
                    state.header.stamp.nanosec = int(delta * 1e9) - 10
                    engine.motion.sample = clock[0], state
                    engine.observe_odom(engine.odom[1])
                    engine.tick()
                assert engine.standstill is True
            result = card.dispatch("info" if target == "info" else "stop", {})
            if late:
                assert result["state"] == "error" and result["live_session_reserved"]
                assert card.token == link._servo_session and link._servo_fault
                assert not link.reserve_teaching("unproven")
                result = card.dispatch("stop", {})
            assert result["state"] == "idle"
        assert started.is_set() and expired.is_set()
        assert card.token is link._servo_session is link._servo_open_id is link._servo_fault is None
        assert not result["live_session_reserved"] and len({identity for identity, _ in traces}) == 1
        assert card.dispatch("start", {"input_topic": TOPIC})["dry_run"]
        card.stop()


@pytest.mark.parametrize("cause", ["expired", "preflight", "busy", "tracker", "missing"])
def test_refused_open_timeout_only_matching_close_proves_no_output(clock, cause):
    link = VendorLink(93)
    engine, state, _ = sample()
    late = []
    def reply(event):
        if not late:
            late.append(event)
        else:
            link._route(event)
    session = LinkSession(Mock(), reply, engine.motion, servo=engine)
    if cause == "preflight":
        state.is_fallen = True
    elif cause == "busy":
        engine.motion.state["busy"] = True
    elif cause == "tracker":
        session.tracker = Mock()
    with ThreadPoolExecutor(max_workers=1) as worker:
        def transmit(packet):
            if packet[2][1] == "open" and cause == "expired":
                packet = (*packet[:3], time.monotonic())
            if packet[2][1] == "open" and cause == "missing":
                late.append(("reply", packet[1], {"ok": False, "message": "伺服会话不匹配或厂家进程已重启"}))
                return
            worker.submit(session.handle, *packet)
        link._ready, link._conn = True, Mock(send=transmit)
        def call(action, token="one"):
            return link.request("servo", (token, action, {}), .03 if action == "open" else .5)
        assert call("open")["state"] == "unknown"
        worker.submit(lambda: None).result(timeout=1)
        assert late[0][2]["ok"] is False and engine.session is None
        link._route(late[0])
        assert link._servo_fault and not call("info")["ok"]
        assert not call("close", "another")["ok"] and not link.reserve_teaching("before")
        assert not call("open", "new")["ok"]
        if cause in ("tracker", "busy"):
            assert not call("close")["ok"] and link._servo_session == "one"
            session.tracker = None
            engine.motion.state["busy"] = False
        result = call("close")
        if cause == "missing":
            assert not result["ok"] and link._servo_fault and not link.reserve_teaching("never")
        else:
            assert result["ok"] and result["state"] == "idle" and result["open_refused"] is True
            assert result["published"] is result["standstill_confirmed"] is None
            assert link._servo_session is link._servo_fault is None and link.reserve_teaching("after")
        engine.io.register.assert_not_called()
        engine.io.publish.assert_not_called()


def test_refused_open_record_is_local_and_cannot_override_motion(clock):
    engine, _, owner = sample()
    assert not engine.handle("old", "open", {}, clock[0])["ok"]
    assert not send(engine, "info", token="old")["ok"]
    assert not send(engine, "close", token="other")["ok"]
    assert not engine.handle("old", "close", {}, clock[0])["ok"]
    for _ in range(2):  # A lost close reply may be checked again explicitly.
        assert send(engine, "close", token="old")["open_refused"]
        assert not send(engine, "info", token="old")["ok"]
    replacement, _, _ = sample()
    assert not send(replacement, "close", token="old")["ok"]
    assert send(engine, "open")["ok"]
    assert send(engine)["state"] == "priming"
    owner.name, owner.priority, owner.timeout = SOURCE, PRIORITY, 300
    assert send(engine, seq=2)["ok"]
    assert not send(engine, "open", token="old")["ok"]
    assert not send(engine, "close", token="old")["ok"]
    assert engine.registered and engine.velocity == (.2, 0., 0.)
    assert send(engine, "close")["state"] == "stopping"
    assert not send(engine, "close", token="old")["ok"]
    assert not send(engine, "open", token="old")["ok"]
    assert not send(engine, "close", token="old")["ok"]


@pytest.mark.parametrize("refused", [True, False])
def test_refused_open_token_reuse_does_not_prove_an_unseen_attempt(clock, refused):
    link = VendorLink(93)
    engine, state, _ = sample()
    session = LinkSession(Mock(), link._route, engine.motion, servo=engine)
    state.is_fallen = refused
    sent = []
    with ThreadPoolExecutor(max_workers=1) as worker:
        def transmit(packet):
            action = packet[2][1]
            sent.append(action)
            if action == "open" and sent.count(action) == 2:
                return  # New open never reaches this child.
            worker.submit(session.handle, *packet)
        link._conn, link._ready = Mock(send=transmit), True
        def call(action, timeout=.3):
            return link.request("servo", ("same", action, {}), timeout)
        assert call("open")["ok"] is not refused
        if not refused:
            assert call("close")["ok"]
        assert call("open", .02)["state"] == "unknown"
        assert not call("close")["ok"] and link._servo_fault
        assert not link.reserve_teaching("blocked")
        engine.io.register.assert_not_called()
        engine.io.publish.assert_not_called()


def test_refused_open_unacknowledged_close_requires_explicit_stop(clock, monkeypatch):
    link = VendorLink(93)
    engine, state, _ = sample()
    state.is_fallen = True
    card = LocoServoCard(Mock(), link, True)
    card._subscribe = Mock()
    card._forward = Mock()
    monkeypatch.setattr("loco_servo.OPEN_TIMEOUT", .03)
    calls = []
    with ThreadPoolExecutor(max_workers=1) as worker:
        session = LinkSession(Mock(), lambda event: link._route(event) if len(calls) > 1 else None,
                              engine.motion, servo=engine)
        def transmit(packet):
            calls.append(packet[2][:2])
            if len(calls) == 2:
                raise BrokenPipeError("close not delivered")
            worker.submit(session.handle, *packet)
        link._conn, link._ready = Mock(send=transmit), True
        result = start_live(card)
        assert result["state"] == "error" and result["live_session_reserved"]
        assert card.dispatch("info", {})["live_session_reserved"] and link._servo_fault
        stopped = card.dispatch("stop", {})
        assert stopped["state"] == "idle" and not stopped["live_session_reserved"]
        assert stopped["vendor"]["open_refused"] is True and not link._servo_fault
        assert [a for _, a in calls] == ["open", "close", "info", "close"]
        assert len({token for token, _ in calls}) == 1
        card._forward.assert_not_called()
        engine.io.register.assert_not_called()
        engine.io.publish.assert_not_called()


def test_static_footprint_keeps_navi_length_and_marks_estimate():
    footprint = INTERFACE["footprint"]
    assert footprint["shape"] == "box" and footprint["source"] == "estimate"
    assert footprint["height"] == .88 and footprint["half_width"] == .195
    assert footprint["front"] == footprint["rear"] == footprint["half_length"] == .09
    assert "turn_radius_m" not in footprint


def test_open_budget_separate_from_close_and_info(clock):
    link = VendorLink(93)
    engine, _, _ = sample()
    session = LinkSession(Mock(), link._route, engine.motion, servo=engine)
    card = LocoServoCard(Mock(), link, True)
    card._subscribe = Mock()
    budgets = {}
    with ThreadPoolExecutor(max_workers=1) as worker:
        def transmit(packet):
            budgets[packet[2][1]] = packet[3] - clock[0]
            worker.submit(session.handle, *packet)
        link._conn, link._ready = Mock(send=transmit), True
        with patch.object(link, "request", wraps=link.request) as request:
            assert start_live(card)["state"] == "ready"
            assert card.dispatch("info", {})["state"] == "ready"
            assert card.dispatch("stop", {})["state"] == "idle"
        opening, info, close = [call.args[2] for call in request.call_args_list]
        assert 0 < opening <= 2 and info == close == 4
        assert budgets == pytest.approx({"open": .9 * opening, "info": 3.6, "close": 3.6})
        engine.io.register.assert_not_called()
        engine.io.publish.assert_not_called()


@pytest.mark.parametrize("outcome", ["running", "stopped", "lost", "pause", "stop"])
def test_slow_info_does_not_lose_the_original_reply_or_unlock_early(clock, outcome):
    link = VendorLink(93)
    card = LocoServoCard(Mock(), link, True)
    card._subscribe = Mock()
    entered, release = threading.Event(), threading.Event()
    wire = []
    held = outcome == "stopped"
    with ThreadPoolExecutor(max_workers=2) as worker:
        def send(packet):
            if packet[0] == "reserve_teaching":
                worker.submit(link._route, ("reply", packet[1], {"body_idle": True}))
                return
            _, rid, (identity, action, _), _ = packet
            wire.append((identity, action, rid))
            reply = dict(ok=True, state="running")
            if action == "close":
                reply.update(state="stopping" if held else "idle", published=[0.]*3 if held else None,
                             standstill_confirmed=False if held else None)
            if action == "info":
                entered.set()
                if held:
                    reply.update(state="idle", standstill_confirmed=True)
                def delayed():
                    assert release.wait(1.5)
                    if outcome == "lost":
                        link._lost(Mock(is_alive=Mock(return_value=False)), link._conn)
                    else:
                        link._route(("reply", rid, reply))
                worker.submit(delayed)
            else:
                if action == "close" and outcome == "running":
                    # A duplicate of the old info reply cannot satisfy this close.
                    worker.submit(link._route, ("reply", wire[-2][2], {"ok": True, "state": "running"}))
                worker.submit(link._route, ("reply", rid, reply))
        link._conn, link._ready = Mock(send=send), True
        assert start_live(card)["state"] == "ready"
        token, gate = card.token, card.gate
        if held:
            assert card.dispatch("stop", {})["state"] == "stopping"
        try:
            future = worker.submit(card.dispatch, "info", {})
            assert entered.wait(.5)
            result = future.result(timeout=.45)
            assert result["state"] == "busy" and result["live_session_reserved"]
            assert "vendor" not in result and "未确认" in result["message"]
            assert card.dispatch(card.PREFIX, {})["state"] == "busy"
            assert card.token == token == link._servo_session and not link.reserve_teaching("early")
            assert not link._servo_fault and gate.cancelled.is_set() is held
            assert [a for _, a, _ in wire].count("info") == 1
            if outcome == "pause":
                assert card.dispatch("pause", {})["state"] == "stopping"
                assert gate.cancelled.is_set() and link._cancel.is_set()
            elif outcome == "stop":
                stopping = worker.submit(card.dispatch, "stop", {})
                assert gate.cancelled.wait(.5) and link._cancel.wait(.5)
                assert not stopping.done() and link._servo_session == token
        finally:
            release.set()
        with card.lock:
            assert link._servo_fault or not link._pending
        if held:
            assert card.token is link._servo_session is None and link.reserve_teaching("after")
            assert card.vendor["standstill_confirmed"] is True and card.state == "idle"
        elif outcome == "lost":
            assert link._servo_fault and card.state == "error" and gate.cancelled.is_set()
            assert card.token == token == link._servo_session and not link.reserve_teaching("blocked")
        elif outcome == "pause":
            assert not wait_status(card, "paused")["live_session_reserved"]
        elif outcome == "stop":
            stopped = stopping.result(timeout=1.)
            assert stopped["state"] == "idle" and not stopped["live_session_reserved"]
            assert [action for _, action, _ in wire] == ["open", "info", "close"]
        else:
            assert card.state == "running" and not gate.cancelled.is_set()
            assert card.dispatch("stop", {})["state"] == "idle"
        assert len({identity for identity, _, _ in wire}) == 1
        assert len({rid for _, _, rid in wire}) == len(wire)


@pytest.mark.parametrize("delayed", [False, True])
def test_info_thread_failure_or_delayed_start_does_not_cross_sessions(clock, delayed):
    card = LocoServoCard(Mock(), Mock(), True)
    card._subscribe = Mock()
    card.link.request.side_effect = lambda kind, packet, timeout: {
        "ok": True, "state": "idle" if packet[1] == "close" else "running"}
    assert start_live(card)["state"] == "ready"
    token = card.token
    threads = []
    def launch(thread):
        if not delayed:
            raise RuntimeError("query thread unavailable")
        threads.append(thread)
    with patch.object(threading.Thread, "start", launch):
        assert card.dispatch("info", {})["state"] == "busy"
    assert card.token == token and card.state == "running" and not card.gate.cancelled.is_set()
    assert card.dispatch("stop", {})["state"] == "idle"
    assert start_live(card)["state"] == "ready" and card.token != token
    if delayed:
        threads[0].run()
    assert card.dispatch("info", {})["state"] == "ready"
    assert card.dispatch("stop", {})["state"] == "idle"
    assert [c.args[1][1] for c in card.link.request.call_args_list] == ["open", "close", "open", "info", "close"]


@pytest.mark.parametrize("late,confirmed", [(0., True), (.005, False)])
def test_open_budget_expired_success_never_arms_card(clock, late, confirmed):
    card = LocoServoCard(Mock(), Mock(), True)
    node, calls = Mock(), []
    card._subscribe = lambda *_: setattr(card, "node", node)
    card._forward = Mock()
    def request(kind, packet, timeout):
        calls.append((packet[0], packet[1], timeout))
        if packet[1] == "open":
            clock[0] += timeout + late
            return {"ok": True, "state": "running"}
        clock[0] += 3.
        return {"ok": confirmed, "state": "idle" if confirmed else "unknown"}
    card.link.request.side_effect = request
    result = start_live(card)
    assert result["state"] == "error" and result["dry_run"] is confirmed and "超时" in result["message"]
    assert result["live_session_reserved"] is not confirmed
    assert "厂家会话可能已打开" in result["message"] and "关闭" in result["message"]
    assert result["vendor"]["state"] == "unknown" and not result["vendor"]["ok"]
    assert result["close_result"] == {"ok": confirmed, "state": "idle" if confirmed else "unknown"}
    if not confirmed:
        assert card.dispatch("start", {"input_topic": TOPIC})["state"] == "error"
        assert card.token == calls[0][0]
    assert [c[1] for c in calls] == ["open", "close"] and calls[0][0] == calls[1][0]
    assert calls[1][2] == 4 and card.gate is card.node is None
    node.destroy_node.assert_called_once()
    card._forward.assert_not_called()


@pytest.mark.parametrize("busy", ["_lock", "_call"])
def test_open_budget_rejects_busy_link_without_queueing(busy):
    link = VendorLink(93)
    link._ready, link._conn = True, Mock()
    lock = getattr(link, busy)
    lock.acquire()
    with ThreadPoolExecutor(max_workers=1) as worker:
        try:
            task = worker.submit(link.request, "servo", ("one", "open", {}), .4)
            assert task.result(timeout=.2)["state"] == "busy"
        finally:
            lock.release()
    assert link._servo_session is None
    link._conn.send.assert_not_called()


def test_open_budget_preserves_teaching_reservation():
    link = VendorLink(93)
    link._ready, link._conn, link._teaching_id = True, Mock(), "record"
    result = link.request("servo", ("one", "open", {}), .1)
    assert result["state"] == "busy" and result["accepted"] is False
    assert link._servo_session is None and link._teaching_id == "record"
    link._conn.send.assert_not_called()


@pytest.mark.parametrize("source", [" navi", "navi ", "\tnavi", "navi\u3000"])
@pytest.mark.parametrize("queued", [False, True])
def test_padded_source_cannot_claim_renew_or_replace_brake(clock, source, queued):
    card = LocoServoCard(Mock(), Mock(), queued)
    card.state = "running"
    card.token = "live" if queued else None
    card.gate = gate = TwistGate()
    assert gate.submit(command(7, source="navi", ttl_ms=90)) is not None
    clock[0] += .06
    if queued:
        with gate.condition:
            gate.enqueue(command(8, 0., source="navi"))
    pending = gate.pending
    # A competing high-priority frame, even a zero, must fail before arbitration.
    bad = command(8, 0. if queued else .5, source=source, priority=99, ttl_ms=300)
    card._receive(gate, json.dumps(bad))
    assert gate.last["verdict"] == "rejected" and "source" in gate.last["reason"]
    assert gate.stats()["counters"]["rejected"] == 1
    assert gate.stats()["q1_rejected"] == 1
    assert gate.sink.stats()["counters"].get("rejected", 0) == 0
    assert gate.sink.stats()["holder"] == "navi" and gate.sink._seq_by_source == {"navi": 7}
    assert gate.pending is pending and gate.values[0] == .2
    card.link.request.assert_not_called()
    clock[0] += .031
    gate.tick()
    assert gate.values == ZERO and gate.sink.holding  # original 90 ms deadline
    assert gate.submit(command(8, source="navi")) is not None


def test_command_steps_require_fresh_frames_and_stop_without_ramp(clock):
    gate = TwistGate()
    assert gate.submit(command(1, .5)) and gate.values[0] == .2
    clock[0] += .049
    assert gate.submit(command(2, .5)) is None and gate.values[0] == .2
    clock[0] += .002
    assert gate.submit(command(2, .5)) and gate.values[0] == .4
    clock[0] += .051
    gate.tick()
    assert gate.values[0] == .4
    assert gate.submit(command(3, .5)) and gate.values[0] == .5
    assert gate.submit(command(4, 0.)) and gate.values == ZERO


def test_info_keeps_driver_rejections_out_of_shared_sink(clock):
    card = LocoServoCard(Mock(), Mock(), False)
    card._subscribe = Mock()
    assert card.dispatch("start", {"input_topic": TOPIC})["dry_run"]
    clock[0] += .01
    gate = card.gate
    for bad in (command(1, .19), command(1, source="navi "), command(1, .51)):
        card._receive(gate, json.dumps(bad))
        assert gate.last["verdict"] == "rejected"
    assert gate.sink.stats()["counters"]["rejected"] == 1
    for _ in range(2):
        reported = card.dispatch("info", {})["sink"]
        assert reported["counters"]["rejected"] == 3 and reported["q1_rejected"] == 2
        assert reported["holder"] is None
        reported["counters"]["rejected"] = 100
    card._receive(gate, json.dumps(command(1)))
    assert gate.values[0] == .2
    assert gate.sink.stats()["counters"]["rejected"] == 1
    assert card.dispatch("info", {})["sink"]["counters"]["rejected"] == 3
    card.link.request.assert_not_called()


def test_deadband_counts_as_rejection_without_reserving_source(clock):
    gate = TwistGate()
    with pytest.raises(ValueError):
        gate.submit(command(1, .19))
    assert gate.stats()["counters"]["rejected"] == 1
    assert gate.stats()["q1_rejected"] == 1
    assert gate.sink.stats()["counters"].get("rejected", 0) == 0
    assert gate.sink.stats()["holder"] is None
    assert gate.submit(command(1, .2))


@pytest.mark.parametrize("idx,axis,key,unit,maximum", [
    (0, "vx", "vx", "m/s", .5), (1, "vy", "vy", "m/s", .5), (5, "wz", "vyaw", "rad/s", 1.)])
def test_axis_software_limits_and_reversal(clock, idx, axis, key, unit, maximum):
    limits = INTERFACE["limits"]
    assert limits["min_magnitude"][idx] == limits["max_delta_per_step"][idx] == .2
    gate = TwistGate()
    for seq, value in enumerate([maximum] * 5 + [-maximum, -maximum, 0.]):
        vector = list(ZERO)
        vector[idx] = value
        assert gate.submit(command(seq, values=vector)) is not None
        expected = min((seq + 1) * .2, maximum) if seq < 5 else (-.2 if seq == 6 else 0.)
        assert gate.values[idx] == pytest.approx(expected)
        clock[0] += .1
    for sign in (-1, 1):
        convert = math.degrees if key == "vyaw" else float
        assert loco.move_parameters({key: convert(sign * .2)})[key] == convert(sign * .2)
        with pytest.raises(ValueError):
            loco.move_parameters({key: convert(sign * .199999)})
        vector[idx] = sign * .199999
        with pytest.raises(ValueError, match=f"{axis}.*0.2 {unit}"):
            gate.submit(command(8, values=vector))
        assert gate.values == ZERO
    assert gate.stats()["counters"]["rejected"] == 2
    assert gate.stats()["q1_rejected"] == 2
    assert gate.sink.stats()["counters"].get("rejected", 0) == 0


def test_axis_software_limits_are_independent(clock, monkeypatch):
    # Perturb only the native yaw floor and verify both unit conventions.
    monkeypatch.setattr(servo_limits, "MIN_YAW_RAD_S", .3)
    timed = runpy.run_path(str(HERE / "loco.py"))
    assert timed["MIN_YAW_DEG_S"] == math.degrees(.3)
    assert timed["move_parameters"]({"vx": .2, "vy": .2, "vyaw": math.degrees(.3)})["vx"] == .2
    with pytest.raises(ValueError):
        timed["move_parameters"]({"vyaw": math.degrees(.2)})
    variant = runpy.run_path(str(HERE / "loco_servo.py"))
    limits = variant["INTERFACE"]["limits"]
    assert limits["min_magnitude"] == [.2, .2, 0, 0, 0, .3]
    assert limits["max_delta_per_step"] == [.2] * 3 + [.3] * 3
    gate = variant["TwistGate"]()
    assert gate.submit(command(1, .5, -.5, 1.))
    assert gate.values == (.2, -.2, 0., 0., 0., .3)
    with pytest.raises(ValueError, match="wz.*0.3 rad/s"):
        gate.submit(command(2, .2, .2, .2))


@pytest.mark.parametrize("end,accepted", [(4., True), (4.001, False)])
def test_standstill_confirmation_budget(clock, end, accepted):
    engine, state, owner = run_live()
    assert send(engine, "close")["state"] == "stopping"
    owner.name = ""
    for elapsed in (3.25, 3.52, 3.8, end):
        clock[0] = 100. + elapsed
        stamp = state.header.stamp
        stamp.sec, stamp.nanosec = divmod(round(clock[0] * 1e9) - 10, 1_000_000_000)
        engine.motion.sample = clock[0], state
        engine.observe_odom(engine.odom[1])
        engine.tick()
    assert engine.status()["standstill_confirmed"] is accepted
    if not accepted:
        assert "停车后 4 秒未确认停稳" in engine.stop_fault
    assert send(engine, "open", token="two")["ok"] is accepted


def test_late_servo_evidence_does_not_mutate_slot_or_tracking(clock):
    link = VendorLink(93)
    slot = {"servo": ("one", "open", clock[0]), "done": threading.Event(), "result": None}
    link._pending["late"] = slot
    link._route(("reply", "late", {"ok": True, "tracking": "stale"}))
    assert slot["result"] is None and not slot["done"].is_set() and not link._tracked


def test_axis_software_limits_in_details():
    card = LocoServoCard(Mock(), Mock(), False)
    info = card.dispatch("info", {})
    assert "0.2 m/s" in info["description"] and "0.2 rad/s" in info["description"]
    assert "实际步态死区未标定" in info["description"]
    assert "软件策略" in info["description"] and "加速度" in info["description"]
    assert "未实测" in info["description"]
    card.link.request.assert_not_called()


@pytest.mark.parametrize("fault", [False, True])
def test_stop_reports_live_until_release_and_rejects_further_frames(clock, fault):
    card = LocoServoCard(Mock(), Mock(), True)
    card._subscribe = Mock()
    stopping = {"ok": True, "state": "stopping", "standstill_confirmed": False}
    final = ({"ok": False, "state": "error", "stop_fault": "未确认停车"} if fault
             else {"ok": True, "state": "idle", "standstill_confirmed": True})
    card.link.request.side_effect = [{"ok": True, "state": "running"}, stopping, stopping, final, final]
    assert start_live(card)["state"] == "ready"
    gate, token = card.gate, card.token
    for action in ("stop", "info"):
        reply = card.dispatch(action, {})
        assert reply["state"] == "stopping" and reply["dry_run"] is False
        assert reply["live_session_reserved"] is True and card.token == token
        assert reply["vendor"]["standstill_confirmed"] is False
        assert gate.cancelled.is_set() and card.gate is None
        assert card.dispatch("start", {"input_topic": TOPIC})["state"] == "error"
        clock[0] += .01
        card._receive(gate, json.dumps(command(1)))
    result = card.dispatch("info", {})
    if fault:
        assert result["vendor"]["stop_fault"] == "未确认停车"
        result = card.dispatch("stop", {})
        assert result["state"] == "error" and result["vendor"]["stop_fault"] == "未确认停车"
        assert card.token == token and card.dispatch("start", {"input_topic": TOPIC})["state"] == "error"
    else:
        assert result["state"] == "idle" and result["vendor"]["standstill_confirmed"] is True
        assert card.token is None
    assert result["live_session_reserved"] is fault and result["dry_run"] is not fault
    expected = ["open", "close", "info", "info"] + (["close"] if fault else [])
    assert [call.args[1][1] for call in card.link.request.call_args_list] == expected


@pytest.mark.parametrize("blocked", ["frame", "close"])
def test_pause_bypasses_slow_vendor_without_pretending_standstill(clock, blocked):
    entered, release, closed = threading.Event(), threading.Event(), threading.Event()
    calls = []
    card = LocoServoCard(Mock(), Mock(), True)
    card._subscribe = Mock()

    def request(kind, packet, timeout, **options):
        action = packet[1]
        calls.append(action)
        if action == blocked:
            entered.set()
            assert release.wait(1.)
        if action == "close":
            closed.set()
            return {"ok": True, "state": "stopping", "standstill_confirmed": False}
        if action == "info" and closed.is_set():
            return {"ok": True, "state": "idle", "standstill_confirmed": True}
        return {"ok": True, "state": "running"}

    card.link.request.side_effect = request
    assert start_live(card)["state"] == "ready"
    gate = card.gate
    clock[0] += .01
    try:
        if blocked == "frame":
            card._receive(gate, json.dumps(command(1)))
            assert entered.wait(1)
        before = time.perf_counter()
        card.dispatch("config", {"instance_id": "one", "dry_run": False, "confirm": True})
        reply = card.dispatch("pause", {})
        elapsed = time.perf_counter() - before
        assert elapsed < .05, elapsed
        assert reply["state"] == "stopping" and reply["dry_run"] is False and reply["live_session_reserved"]
        assert gate.cancelled.is_set()
        for action in ("info", "pause"):
            pending = card.dispatch(action, {})
            assert pending["state"] == "stopping" and pending["dry_run"] is False
            assert pending["live_session_reserved"] is True
        assert card.dispatch("resume", {})["state"] == "error"
        assert card.dispatch("start", {"input_topic": TOPIC})["state"] == "error"
        card._receive(gate, json.dumps(command(2)))
        assert entered.wait(1)
    finally:
        release.set()
    assert closed.wait(1)
    result = wait_status(card, "paused")
    assert result["vendor"]["standstill_confirmed"] and not result["live_session_reserved"]
    assert calls.count("frame") == int(blocked == "frame") and calls.count("close") == 1
    assert card.dispatch("resume", {})["dry_run"]
    card.stop()


@pytest.mark.parametrize("close_error", [False, True])
def test_forwarder_exception_reports_error_and_closes(clock, close_error):
    card = LocoServoCard(Mock(), Mock(), True)
    closed, entered = threading.Event(), threading.Event()
    node = Mock()
    card._subscribe = lambda *_: setattr(card, "node", node)
    def request(kind, packet, timeout, **options):
        if packet[1] == "close":
            closed.set()
            if close_error:
                raise BrokenPipeError("close lost")
            return {"ok": True, "state": "idle", "published": None, "standstill_confirmed": None}
        return {"ok": True, "state": "running"}
    card.link.request.side_effect = request
    assert start_live(card)["state"] == "ready"
    gate = card.gate
    def crash(message):
        entered.set()
        raise RuntimeError("submit crashed")
    gate.submit = crash
    clock[0] += .01
    card._receive(gate, json.dumps(command(1)))
    assert entered.wait(1)
    assert closed.wait(.5), card.dispatch("info", {})
    result = wait_status(card, "error")
    assert "submit crashed" in result["message"] and result["dry_run"] is not close_error
    assert result["live_session_reserved"] is close_error and card.gate is None
    node.destroy_node.assert_called_once()
    assert "frame" not in [c.args[1][1] for c in card.link.request.call_args_list]


@pytest.mark.parametrize("moved", [False, True])
def test_explicit_close_recovers_timeout_only_after_proven_stop(clock, moved):
    link = VendorLink(93)
    engine, state, owner = sample()
    session = LinkSession(Mock(), link._route, engine.motion, servo=engine)
    lost = []
    with ThreadPoolExecutor(max_workers=1) as worker:
        def deliver(packet):
            if packet[2][1] == "info" and not lost:
                lost.append(packet[1])
            else:
                worker.submit(session.handle, *packet)
        link._conn, link._ready = Mock(send=deliver), True
        def call(action, timeout=.2, **payload):
            return link.request("servo", ("one", action, payload), timeout)
        assert call("open")["ok"]
        if moved:
            frame = dict(values=(.2, 0., 0., 0., 0., 0.), expires=100.2, source="navi")
            assert call("frame", seq=1, **frame)["state"] == "priming"
            owner.name, owner.priority, owner.timeout = SOURCE, PRIORITY, 300
            assert call("frame", seq=2, **frame)["ok"]
        assert call("info", .02)["state"] == "unknown"
        link._route(("reply", lost[0], {"ok": True, "state": "idle", "standstill_confirmed": True}))
        assert not link.reserve_teaching("early")
        assert not call("info")["ok"] and not call("frame")["ok"]
        result = call("close")
        if moved:
            assert result["state"] == "stopping" and not result["standstill_confirmed"]
            assert not link.reserve_teaching("early") and not call("frame")["ok"]
            owner.name = ""
            for dt in (.1, .3, .5, .72):
                clock[0] = 100. + dt
                state.header.stamp.nanosec = int(dt * 1e9) - 10
                engine.motion.sample = clock[0], state
                engine.observe_odom(engine.odom[1])
                result = call("info")
                if dt < .72:
                    assert not link.reserve_teaching("early")
            assert result["standstill_confirmed"] is True
        assert result["ok"] and result["state"] == "idle"
        assert link._servo_fault is None and link.reserve_teaching("after")
        assert not link._cancel.is_set()


def test_restarted_child_cannot_prove_old_close_even_with_positive_reply(clock):
    link = VendorLink(93)
    engine, _, _ = sample()
    session = LinkSession(Mock(), link._route, engine.motion, servo=engine)
    with ThreadPoolExecutor(max_workers=1) as worker:
        link._conn = Mock(send=lambda packet: worker.submit(session.handle, *packet))
        link._ready = True
        assert link.request("servo", ("one", "open", {}), .3)["ok"]
        link._lost(Mock(), link._conn)
        link._ready = True
        def fake_closed(packet):
            worker.submit(link._route, ("reply", packet[1], {
                "ok": True, "state": "idle", "standstill_confirmed": True}))
        link._conn = Mock(send=Mock(side_effect=fake_closed))
        assert not link.request("servo", ("one", "close", {}), .3)["ok"]
        assert not link.reserve_teaching("no")
        link._conn.send.assert_not_called()


def test_arbitration_preview_uses_no_device_or_live_sequences(clock):
    class Device:
        def __deepcopy__(self, _):
            raise AssertionError("hardware must not be copied")
    card = LocoServoCard(Device(), Device(), True)
    gate = card.gate = TwistGate()
    card.state, card.token = "running", "one"
    assert gate.submit(command(1, .2))
    clock[0] += .06
    stats = gate.sink.stats()
    for priority, accepted in [(1, False), (60, True)]:
        contender = command(1, 0., source="alternative", priority=priority)
        card._receive(gate, json.dumps(contender))
        assert bool(gate.pending) is accepted
        assert gate.sink.stats() == stats
    assert gate.submit(gate.pending) and gate.sink.stats()["holder"] == "alternative"


@pytest.mark.parametrize("after_claim", [False, True])
def test_unmatched_publisher_before_claim_and_during_stop(clock, after_claim):
    native = NativeIO.__new__(NativeIO)
    native.motion = Mock()
    native.motion.publisher.get_subscription_count.return_value = 0
    if after_claim:
        engine, _, _ = run_live()
        engine.io.publish.side_effect = native.publish
        result = send(engine, "close")
        assert result["stop_fault"] and engine.busy
    else:
        engine, _, _ = sample()
        engine.io.read.side_effect = native.read
        result = send(engine, "open")
        assert not result["stop_fault"] and not engine.busy
        engine.io.register.assert_not_called()
    assert "无订阅者" in result["transport_error"] and not result["ok"]
    native.motion.publish.assert_not_called()


@pytest.mark.parametrize("invalid", ["late", "incomplete", "unused_after_publish", "standstill_false",
                                     "refused_after_frame_timeout"])
def test_unproven_close_keeps_interlock(clock, invalid):
    link = VendorLink(93)
    with ThreadPoolExecutor(max_workers=1) as worker:
        def deliver(packet):
            action = packet[2][1]
            result = {"ok": True, "state": "running"}
            if action == "frame":
                if invalid == "refused_after_frame_timeout":
                    return  # Cannot exclude a publish before this reply was lost.
                result["published"] = [.2, 0., 0.]
            elif action == "close":
                result["state"] = "idle"
                if invalid == "late":
                    clock[0] += .02
                    result["standstill_confirmed"] = True
                if invalid == "unused_after_publish":
                    result.update(standstill_confirmed=None, published=None)
                if invalid == "refused_after_frame_timeout":
                    result.update(open_refused=True, standstill_confirmed=None, published=None)
                if invalid == "standstill_false":
                    result["standstill_confirmed"] = False
            worker.submit(link._route, ("reply", packet[1], result))
        link._conn, link._ready = Mock(send=deliver), True
        assert link.request("servo", ("one", "open", {}), .3)["ok"]
        if invalid == "refused_after_frame_timeout":
            assert link.request("servo", ("one", "frame", {}), .02)["state"] == "unknown"
        else:
            assert link.request("servo", ("one", "frame", {}), .3)["ok"]
        result = link.request("servo", ("one", "close", {}), .02)
        assert not result.get("ok") and not link.reserve_teaching("early")
        assert link._servo_fault and not link.request("servo", ("two", "open", {}), .3)["ok"]


def test_vendor_cadence_preserves_absolute_lease(clock):
    engine, _, _ = run_live()
    original = engine.expires
    output = []
    engine.io.publish.side_effect = lambda v: output.append((clock[0], v))
    for ms in range(1, 200):
        clock[0] = 100 + ms / 1000
        engine.tick()
    assert 9 <= len(output) <= 19
    assert all(v == (.2, 0., 0.) for t, v in output)
    assert all(.010 <= b[0] - a[0] <= .020 for a, b in zip(output, output[1:]))
    assert engine.expires == original
    clock[0] = original
    engine.tick()
    assert output[-1] == (original, (0., 0., 0.))
    assert not engine.registered
    clock[0] += .05
    engine.tick()
    assert output[-1][0] == original


def test_vendor_stall_skips_missed_periods_and_close_preempts_repeat(clock):
    engine, _, _ = run_live()
    engine.io.publish.reset_mock()
    clock[0] += .105
    for _ in range(4):
        engine.tick()
    engine.io.publish.assert_called_once_with((.2, 0., 0.))
    clock[0] += .032
    assert send(engine, "close")["state"] == "stopping"
    assert [c.args[0] for c in engine.io.publish.call_args_list] == [(.2, 0., 0.), (0., 0., 0.)]


def test_publish_timing_reports_blocked_period_and_persists_in_card_info(clock):
    engine, _, _ = run_live()
    card = LocoServoCard(Mock(), Mock(), True)
    card.token, card.state = "one", "running"
    card.link.request.side_effect = lambda kind, args, timeout: engine.handle(*args, time.monotonic() + timeout)
    first = card.dispatch("info", {})["vendor"]["vendor_timing"]
    assert first["stream"] == "first" and first["interval_count"] == 0
    assert first["last_ms"] is first["max_ms"] is first["warning"] is None
    for offset in (.017, .090, .107):
        clock[0] = 100 + offset
        engine.tick()
    info = card.dispatch("info", {})
    timing = info["vendor"]["vendor_timing"]
    assert timing["stream"] == "measured" and timing["interval_count"] == 3
    assert timing["last_ms"] == 17 and timing["max_ms"] == 73 and timing["over_20ms"] == 1
    assert "50 Hz" in timing["warning"] and "73" in timing["warning"]
    assert info["message"] == timing["warning"] and info["state"] == "ready"
    assert timing["warning"] in info["description"]  # Canvas details display only this field.
    assert first["stream"] == "first" and first["interval_count"] == 0
    assert engine.expires == 100.2
    clock[0] = engine.expires
    expired = card.dispatch("info", {})
    assert expired["state"] == "error" and "过期" in expired["message"]
    assert timing["warning"] in expired["description"]
    assert expired["vendor"]["vendor_timing"] == {**timing, "stream": "inactive"}
    assert expired["vendor"]["published"] == [0., 0., 0.]


def test_publish_timing_zero_splits_stream_and_new_session_resets_history(clock):
    engine, state, owner = sample()
    assert send(engine, "open")["ok"]
    assert send(engine)["vendor_timing"]["stream"] == "inactive"
    owner.name, owner.priority, owner.timeout = SOURCE, PRIORITY, 300
    clock[0] += .05
    assert send(engine, seq=2)["vendor_timing"]["stream"] == "first"
    clock[0] += .04
    assert send(engine, values=ZERO, seq=3)["vendor_timing"]["stream"] == "inactive"
    clock[0] += .025
    engine.tick()  # periodic zero
    clock[0] += .025
    result = send(engine, seq=4)["vendor_timing"]
    assert result["stream"] == "first" and result["interval_count"] == result["over_20ms"] == 0
    clock[0] += .020
    engine.tick()
    result = engine.status()["vendor_timing"]
    assert result["last_ms"] == 20 and result["over_20ms"] == 0 and result["warning"] is None
    for _ in range(2):
        clock[0] += .020001
        engine.tick()
    result = send(engine, "close")["vendor_timing"]
    assert result["max_ms"] == 20.001 and result["over_20ms"] == 2 and result["warning"]
    owner.name = ""
    for offset in (.23, .43, .63, .85):
        clock[0] = 100 + offset
        state.header.stamp.nanosec = int(offset * 1e9) - 10
        engine.motion.sample = clock[0], state
        engine.observe_odom(engine.odom[1])
        engine.tick()
    assert send(engine, "info")["standstill_confirmed"] is True
    new = send(engine, "open", token="two")["vendor_timing"]
    assert new["stream"] == "inactive" and new["interval_count"] == new["over_20ms"] == 0
    assert new["last_ms"] is new["max_ms"] is new["warning"] is None


@pytest.mark.parametrize("fault", ["stalled", "expired", "exception", "loss"])
def test_publish_timing_measures_completions_only_during_valid_lease(clock, fault):
    engine, _, owner = run_live()
    def publish(velocity):
        if velocity != (0., 0., 0.):
            clock[0] += .010
            if fault == "expired":
                clock[0] = engine.expires
            if fault == "exception":
                raise RuntimeError("no output")
    engine.io.publish.side_effect = publish
    clock[0] += .017
    if fault == "loss":
        owner.name = "rc"
    engine.tick()
    timing = engine.status()["vendor_timing"]
    if fault == "stalled":
        assert timing["last_ms"] == 27 and timing["over_20ms"] == 1 and timing["warning"]
    else:
        assert timing["stream"] == "inactive" and timing["interval_count"] == timing["over_20ms"] == 0
        assert timing["warning"] is None and engine.fault and not engine.registered


@pytest.mark.parametrize("fault", ["owner", "odom", "battery", "held", "cancel", "lease_during_check"])
def test_vendor_repeat_rechecks_safety_after_wait(clock, fault):
    engine, state, owner = run_live()
    engine.io.publish.reset_mock()
    clock[0] += .025
    if fault == "owner":
        owner.name = "rc"
    if fault == "odom":
        engine.odom = None
    if fault == "battery":
        engine.battery = None
    if fault == "held":
        state.held_state.hand_held = 0
    if fault == "cancel":
        engine.cancelled = threading.Event()
        engine.cancelled.set()
    if fault == "lease_during_check":
        check = engine.check
        def delayed(*args):
            check(*args)
            clock[0] = engine.expires
        engine.check = delayed
    engine.tick()
    engine.io.publish.assert_called_once_with((0., 0., 0.))
    assert not engine.registered and not send(engine, seq=3)["ok"]


def test_vendor_no_reissue_before_claim_or_after_partial_stop(clock):
    engine, _, owner = sample()
    assert send(engine, "open")["ok"]
    assert send(engine)["state"] == "priming"
    clock[0] += .05
    engine.tick()
    assert all(not any(c.args[0]) for c in engine.io.publish.call_args_list)
    owner.name, owner.priority, owner.timeout = SOURCE, PRIORITY, 300
    assert send(engine, seq=2)["ok"]
    clock[0] += .001
    assert send(engine, seq=3, values=(0., 0., 0., 0., 0., .2))["published"] == [0., 0., .2]
    engine.io.publish.reset_mock()
    clock[0] += .025
    engine.tick()
    engine.io.publish.assert_called_once_with((0., 0., .2))


def test_vendor_rechecks_lease_after_blocked_publish(clock):
    engine, _, _ = run_live()
    def blocked(velocity):
        if any(velocity):
            clock[0] = engine.expires
    engine.io.publish = Mock(side_effect=blocked)
    clock[0] += .02
    engine.tick()
    assert [c.args[0] for c in engine.io.publish.call_args_list] == [(.2, 0., 0.), (0., 0., 0.)]
    assert not engine.registered and engine.fault


def test_unknown_add_does_not_delete_or_obscure_input_name(clock):
    engine, _, _ = sample()
    assert send(engine, "open")["ok"]
    engine.io.register.side_effect = ValueError("state=UNKNOWN(0)")
    result = send(engine)
    assert SOURCE in result["stop_fault"] and "UNKNOWN" in result["stop_fault"]
    assert "DELETE" in result["stop_fault"] and "核实" in result["stop_fault"]
    assert not send(engine, "close")["ok"]
    engine.io.register.assert_called_once()
    engine.io.publish.assert_not_called()


def test_wired_topic_schema_and_empty_instance_are_explicit(clock):
    card = LocoServoCard(Mock(), Mock(), True)
    card._subscribe = Mock()
    schema = card.get_tool()["inputSchema"]
    assert schema["properties"]["input_topic"]["type"] == "string"
    assert set(schema["x-action-params"]) == {"info", "pause"}
    for instance in ("", "  ", " one"):
        assert card.dispatch("config", {"instance_id": instance, "dry_run": False})["state"] == "error"
        assert card.dispatch("start", {"instance_id": instance, "input_topic": TOPIC})["state"] == "error"
    prepare_live(card)
    assert card.dispatch("start", {"input_topic": TOPIC})["state"] == "error"
    card._subscribe.assert_not_called()
    card.link.request.assert_not_called()


def test_queued_vendor_target_and_published_sequence_are_separate(clock):
    engine, _, _ = run_live()
    engine.io.publish.reset_mock()
    clock[0] += .001
    result = send(engine, seq=3, values=(.4, 0., 0., 0., 0., 0.))
    assert result["command"]["seq"] == 3 and result["published_command"]["seq"] == 2
    assert result["published"] == [.2, 0., 0.] and 0 < engine.poll_timeout(.02) < .02
    clock[0] += .02
    engine.tick(allow_publish=False)
    engine.io.publish.assert_not_called()
    assert engine.poll_timeout(.02) == 0
    engine.tick()
    engine.io.publish.assert_called_once_with((.4, 0., 0.))
    assert engine.status()["published_command"]["seq"] == 3


def test_link_cancel_stops_vendor_before_next_ipc_and_survives_rejected_open(clock):
    link = VendorLink(93)
    engine, _, owner = sample()
    engine.cancelled = link._cancel
    session = LinkSession(Mock(), link._route, engine.motion, servo=engine)
    with ThreadPoolExecutor(max_workers=1) as worker:
        link._conn = Mock(send=lambda packet: worker.submit(session.handle, *packet))
        link._ready = True
        link.cancel()
        owner.name = "rc"
        assert not link.request("servo", ("one", "open", {}), .3)["ok"]
        assert link._cancel.is_set()
        owner.name = ""
        assert link.request("servo", ("one", "open", {}), .3)["ok"]
        assert not link._cancel.is_set()
        frame = dict(values=(.2, 0., 0., 0., 0., 0.), expires=100.2, source="navi")
        assert link.request("servo", ("one", "frame", dict(frame, seq=1)), .3)["state"] == "priming"
        owner.name, owner.priority, owner.timeout = SOURCE, PRIORITY, 300
        assert link.request("servo", ("one", "frame", dict(frame, seq=2)), .3)["ok"]
        link.cancel()
        clock[0] += .025
        session.tick()
        assert [c.args[0] for c in engine.io.publish.call_args_list] == [(0., 0., 0.), (.2, 0., 0.), (0., 0., 0.)]
        assert not engine.registered and not link.reserve_teaching("not-still")
        assert link.request("servo", ("one", "close", {}), .3)["state"] == "stopping"


def test_close_preempts_due_emit_and_no_reissue_on_stale_feedback(clock):
    engine, _, _ = run_live()
    engine.io.publish.reset_mock()
    clock[0] += .025
    engine.motion.sample = (clock[0] - .501, engine.motion.sample[1])
    engine.tick()
    engine.io.publish.assert_called_once_with((0., 0., 0.))
    assert engine.fault and "过期" in engine.fault


def test_interrupt_while_vendor_open_in_flight_prevents_add(clock):
    link = VendorLink(93)
    engine, _, _ = sample()
    engine.cancelled = link._cancel
    session = LinkSession(Mock(), link._route, engine.motion, servo=engine)
    entered, release = threading.Event(), threading.Event()
    with ThreadPoolExecutor(max_workers=2) as worker:
        def transmit(packet):
            if packet[2][1] == "open":
                entered.set()
                assert release.wait(1)
            worker.submit(session.handle, *packet)
        link._conn, link._ready = Mock(send=transmit), True
        link.cancel()  # Stale interrupt and new interrupt share the same event.
        opening = worker.submit(link.request, "servo", ("one", "open", {}), .5)
        try:
            assert entered.wait(1)
            link.cancel()
        finally:
            release.set()
        reply = opening.result(timeout=1)
        frame = dict(values=(.2, 0., 0., 0., 0., 0.), expires=100.2, source="navi", seq=1)
        result = link.request("servo", ("one", "frame", frame), .3)
        engine.io.register.assert_not_called()
        engine.io.publish.assert_not_called()
        assert reply["ok"] is False and reply["close_required"] and not result.get("ok")
        assert link._cancel.is_set() and not link.reserve_teaching("during-open")
        assert link.request("servo", ("one", "close", {}), .3)["state"] == "idle"


def test_other_body_interrupt_during_open_releases_unused_child(clock):
    link = VendorLink(93)
    engine, _, _ = sample()
    engine.cancelled = link._cancel
    session = LinkSession(Mock(), link._route, engine.motion, servo=engine)
    card = LocoServoCard(Mock(), link, True)
    card._subscribe = Mock()
    calls = []
    with ThreadPoolExecutor(max_workers=1) as worker:
        def transmit(packet):
            calls.append(packet[2][1])
            if packet[2][1] == "open":
                link.cancel()
            worker.submit(session.handle, *packet)
        link._conn, link._ready = Mock(send=transmit), True
        reply = start_live(card)
        assert reply["state"] == "error" and not reply["live_session_reserved"]
        assert calls == ["open", "close"] and link._cancel.is_set()
        assert not engine.busy and link._servo_session is None
        engine.io.register.assert_not_called()
        engine.io.publish.assert_not_called()


@pytest.mark.parametrize("action", ["stop", "shutdown", "pause"])
def test_interrupt_during_card_open_never_activates_subscription(clock, action):
    card = LocoServoCard(Mock(), Mock(), True)
    node = Mock()
    card._subscribe = lambda *_: setattr(card, "node", node)
    entered, release, interrupted = threading.Event(), threading.Event(), threading.Event()
    cancel = card._cancel_frames

    def interrupt():
        cancel()
        interrupted.set()

    def request(kind, packet, timeout, **options):
        if packet[1] == "open":
            entered.set()
            assert release.wait(1)
            return {"ok": True, "state": "running"}
        return {"ok": True, "state": "idle"}

    card._cancel_frames = interrupt
    card.link.request.side_effect = request
    card._forward = Mock()
    with ThreadPoolExecutor(max_workers=2) as worker:
        opening = worker.submit(start_live, card)
        try:
            assert entered.wait(1)
            stopping = worker.submit(card.stop) if action == "shutdown" else worker.submit(card.dispatch, action, {})
            assert interrupted.wait(1)
        finally:
            release.set()
        result = opening.result(timeout=1)
        stopping.result(timeout=1)
    assert result["state"] == "error"
    assert wait_status(card, "idle")["live_session_reserved"] is False
    assert [c.args[1][1] for c in card.link.request.call_args_list] == ["open", "close"]
    card._forward.assert_not_called()
    node.destroy_node.assert_called_once()


def test_cancel_or_expiry_during_add_only_releases_acknowledged_claim(clock):
    engine, _, _ = sample()
    assert send(engine, "open")["ok"]
    def register(add, deadline):
        if add:
            clock[0] = deadline
    engine.io.register.side_effect = register
    assert not send(engine)["ok"]
    assert [c.args[0] for c in engine.io.register.call_args_list] == [True, False]
    engine.io.publish.assert_called_once_with((0., 0., 0.))
