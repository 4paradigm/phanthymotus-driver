"""Offline contract, guard and transport checks. No ROS discovery or hardware."""
import json
import math
import queue
import socket
from pathlib import Path
import sys
import time
from concurrent.futures import Future
from threading import Event, Thread, current_thread
from types import SimpleNamespace as NS
from unittest.mock import Mock

import pytest
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
import base_drive
import control_contract
import loco_servo as servo
import main
import odom
import q5_sdk_client
import servo_guard as guard
import servo_input
import teleop_state
from joint_limits import JOINT_LIMITS


# Synthetic test measurements only.
def calibration():
    return {"half_width_m": .45, "half_length_m": .47, "teleop_idle": "sim_idle",
            "controller_node": "/sim_controller",
            "watchdog_ms": 300, "max_obs_age_ms": 500, "max_feedback_age_ms": 500,
            "step_vx_mps": .03, "step_wz_radps": .05, "still_vx_mps": .01,
            "still_vy_mps": .01, "still_wz_radps": .01,
            "pose_rad": {key: [max(lo, -.1), min(hi, .1)]
                         for key in guard.POSE for lo, hi in [JOINT_LIMITS[key]]}}


def odometry(now):
    return NS(header=NS(frame_id="odom", stamp=NS(sec=now // 1000, nanosec=(now % 1000) * 1000000)),
              pose=NS(pose=NS(position=NS(x=0., y=0., z=0.), orientation=NS(x=0.,y=0.,z=0.,w=1.))),
              child_frame_id="base_link", twist=NS(twist=NS(
                  linear=NS(x=0., y=0., z=0.), angular=NS(x=0., y=0., z=0.))))


def message(now, seq=1, vx=.2, wz=.3, **kw):
    msg = dict(schema="motus.control/1", mode="twist", dof=6, source="mcp__actucore__navi",
               seq=seq, priority=50, stamp_ms=now, obs_stamp_ms=now, ttl_ms=200,
               values=[vx, 0., 0., 0., 0., wz])
    msg.update(kw)
    return msg


@pytest.fixture
def rig(monkeypatch):
    bus = NS(time=1_000_000)
    monkeypatch.setenv("ROS_DOMAIN_ID", "211")
    monkeypatch.setattr(servo, "_ms", lambda: bus.time)
    monkeypatch.setattr(servo, "_wall", lambda: bus.time)
    monkeypatch.setattr(servo, "Input", lambda topic: Mock())
    client = bus.client = Mock()
    client.servo_publishers.return_value = 1
    client.servo_controller.return_value = True
    client.servo_lifecycle_active.return_value = True
    shared = dict(received_at_ms=bus.time, message_timestamp_ms=bus.time, available=True, fresh=True)
    bus.fsm = dict(shared, state=4)
    bus.battery = dict(shared, percentage=80, present=True, power_supply_status=2)
    client.sensor_snapshot.side_effect = {"robot_status": bus.fsm, "battery": bus.battery}.get
    bus.pose = {name: 0. for name in guard.POSE}
    client.snapshot.return_value = dict(shared, position_unit="rad", joints=bus.pose)
    bus.odom = odom.Plugin({}, "test", None, client)
    bus.sample = odometry(bus.time)
    bus.odom._on_msg(bus.sample)
    bus.teleop = teleop_state.Plugin({}, "test", None, client)
    bus.teleop._on_msg(NS(data="sim_idle"))
    base = bus.base = base_drive.Plugin({}, "test", None, client)
    base._driver = Mock()
    base._driver.get_status.return_value = dict(subproc_alive=True, publisher_ready=True)
    bus.writes = []
    def write(vx, wz, deadline):
        bus.writes.append((vx, wz, deadline))
        return True
    base._driver.servo.side_effect = write
    bus.plugin = p = servo.Plugin(dict(enabled=True, allow_live=True, calibration=calibration()),
                                 "test", None, client)
    p.bind(base, bus.odom, bus.teleop)
    original = servo.threading.Thread
    monkeypatch.setattr(servo.threading, "Thread", Mock())
    yield bus
    monkeypatch.setattr(servo.threading, "Thread", original)


def start(rig, **config):
    p = rig.plugin
    assert p.dispatch("config", {"dry_run": False, **config})["ok"]
    opened = p.dispatch("start", {"input_topics": ["/one"]})
    assert opened["state"] == "ready" and opened["stream_state"] == "running"
    assert p.dispatch("info", {})["state"] == "running"
    rig.time += 1
    return p


def test_manifest_mounted_missing_disabled_and_no_boot_action():
    cfg = yaml.safe_load(Path(main.__file__).with_name("config.yaml").read_text(encoding="utf-8"))
    assert cfg["plugins"]["loco_servo"]["enabled"] is True
    assert cfg["plugins"]["loco_servo"]["allow_live"] is False
    for block, expected in [({}, 1), ({"loco_servo": {}}, 1),
                            ({"loco_servo": {"enabled": False}}, 0),
                            ({"loco_servo": {"enabled": "false"}}, 0),
                            ({"loco_servo": cfg["plugins"]["loco_servo"]}, 1)]:
        bundle = main.Q5Bundle({"plugins": block}, "test", None, Mock())
        bundle.start_all()
        assert len(bundle.get_all_tools()) == expected
        if expected:
            info = bundle.dispatch("loco_servo", {"action": "info"})
            assert info["state"] == "idle" and info["dry_run"]
            assert info["expected_source"] == message(0)["source"]
            assert "footprint" not in info["control_interface"]
            assert not bundle.dispatch("loco_servo", {"action": "config", "dry_run": False})["ok"]
            assert "resume" not in bundle.get_all_tools()[0]["inputSchema"]["x-action-params"]


def test_actuator_ready_is_separate_from_stream_and_does_not_reopen_input(rig, monkeypatch):
    p = rig.plugin
    channel = Mock()
    monkeypatch.setattr(servo, "Input", channel)
    assert p.start() == {"state": "ready"}
    assert p.dispatch("info", {})["state"] == "idle"
    channel.assert_not_called()
    for _ in range(2):
        result = p.dispatch("start", {"input_topic": "/one"})
        assert result["state"] == "ready" and result["stream_state"] == "running"
        assert p.dispatch("info", {})["state"] == "running"
        assert result["dry_run"] is True and p.receiver is channel.return_value
    channel.assert_called_once_with("/one")
    channel.return_value.close.assert_not_called()
    assert p.dispatch("pause", {})["state"] == "paused"
    assert p.dispatch("start", {"input_topic": "/one"})["state"] == "error"
    assert p.dispatch("info", {})["state"] == "paused"
    assert p.dispatch("stop", {})["state"] == "idle"
    assert not rig.writes and rig.base.servo_owner is None


def test_bundle_binds_declared_siblings_independently_of_card_name_and_order(monkeypatch):
    class Consumer:
        OPTIONAL_SIBLINGS = ("disabled", "provider")

        def bind(self, *args):
            self.bound = args

    provider, consumer = object(), Consumer()
    imported = []

    def load(name):
        imported.append(name)
        plugin = {"provider": provider, "consumer": consumer}[name]
        return NS(make_plugin=lambda *_: plugin)

    monkeypatch.setattr(main.importlib, "import_module", load)
    plugins = {"consumer": {"enabled": True}, "disabled": {"enabled": False},
               "provider": {"enabled": True}, "loco_servo": {"enabled": False}}
    bundle = main.Q5Bundle({"plugins": plugins}, "test", None, None)
    assert imported == ["consumer", "provider"]
    assert bundle._plugins == [provider, consumer]
    assert consumer.bound == (None, provider)


def test_servo_first_in_config_binds_available_providers_and_reports_unknown_action():
    plugins = {key: {"enabled": True}
               for key in ("loco_servo", "teleop_state", "base_drive", "odom")}
    bundle = main.Q5Bundle({"plugins": plugins}, "test", None, Mock())
    teleop, base, provider, p = bundle._plugins
    assert (p.base, p.odom, p.teleop) == (base, provider, teleop)
    assert p.lock is base.motion_lock
    result = bundle.dispatch("loco_servo", {"action": "unknown"})
    assert result["ok"] is False and "未知" in result["message"]
    assert p.state == "idle" and p.receiver is None and base.servo_owner is None
    assert bundle.dispatch("unknown", {}) is None


@pytest.mark.parametrize("waiting", ["graph", "ack"])
def test_tool_lookup_does_not_wait_for_motion_io(rig, waiting):
    p = start(rig, rotate_only=True)
    bundle = main.Q5Bundle.__new__(main.Q5Bundle)
    probe = NS(get_tool=lambda: {"name": "probe"}, dispatch=lambda *_: "ok")
    bundle._plugins = [p, probe]  # dispatch must traverse the servo first
    entered, release, finished = Event(), Event(), Event()
    result = {}

    def stall(*_):
        entered.set()
        return release.wait(5)

    if waiting == "graph":
        rig.client.servo_controller.side_effect = stall
    else:
        rig.base._driver.servo.side_effect = stall

    def receive():
        with p.lock:  # same locking as the input reader
            p._accept(message(rig.time))

    def lookup():
        result["tool"] = bundle.get_all_tools()[0]
        result["other"] = bundle.dispatch("probe", {})
        finished.set()

    reader, listing = Thread(target=receive), Thread(target=lookup)
    reader.start()
    try:
        assert entered.wait(2)
        listing.start()
        assert finished.wait(2)
        assert not rig.base.motion_lock.acquire(blocking=False)
        assert result["other"] == "ok"
        interface = result["tool"]["control_interface"]
        assert not interface["dry_run"] and interface["rotate_only"]
    finally:
        release.set()
        reader.join(2)
        if listing.ident is not None:
            listing.join(2)
    assert not reader.is_alive() and not listing.is_alive()


def test_tool_defaults_match_interface_during_concurrent_config(rig, monkeypatch):
    p = rig.plugin
    captured, updating = Event(), Event()
    interface, set_modes = p.interface, p._set_modes

    def read():
        snapshot = interface()
        captured.set()
        assert updating.wait(2)
        return snapshot

    def update(dry, rotate=None):
        updating.set()
        set_modes(dry, rotate)

    monkeypatch.setattr(p, "interface", read)
    monkeypatch.setattr(p, "_set_modes", update)
    old = {}
    reader = Thread(target=lambda: old.update(p.get_tool()))
    reader.start()
    assert captured.wait(2)
    assert p.dispatch("config", {"dry_run": False, "rotate_only": True})["ok"]
    reader.join(2)
    assert not reader.is_alive()
    for tool, dry, rotate in ((old, True, False), (p.get_tool(), False, True)):
        for key, value in (("dry_run", dry), ("rotate_only", rotate)):
            assert tool["control_interface"][key] is value
            assert tool["configSchema"]["properties"][key]["default"] is value
        assert tool["control_interface"]["limits"]["upper"][0] == (0. if rotate else .5)
    old["control_interface"]["limits"]["upper"][0] = 999.
    assert p.get_tool()["control_interface"]["limits"]["upper"][0] == 0.
    assert p.stop()["state"] == "idle"
    assert p.get_tool()["configSchema"]["properties"]["dry_run"]["default"] is True
    assert p.dispatch("config", {"rotate_only": False})["ok"]
    assert p.get_tool()["control_interface"]["limits"]["upper"][0] == .5


@pytest.mark.parametrize("source", ["", None, "*", "  ", "navi?", "navi|other", ["navi"], True])
def test_invalid_source_config_never_falls_back_or_subscribes(rig, source):
    p = servo.Plugin(dict(enabled=True, allow_live=True, calibration=calibration(),
                          expected_source=source), "test", None, rig.client)
    p.bind(rig.base, rig.odom, rig.teleop)
    assert "expected_source" in p.dispatch("info", {})["live_blocker"]
    assert not p.dispatch("config", {"dry_run": False})["ok"]
    assert p.dispatch("config", {"dry_run": True})["ok"]
    assert not p.dispatch("start", {"input_topic": "/one"})["ok"]
    assert p.receiver is None and not rig.writes and rig.base.servo_owner is None


def test_exact_deployment_source_cannot_be_overridden_by_action_or_priority(rig):
    source = "mcp__actucore__renamed"
    rig.plugin = p = servo.Plugin(dict(enabled=True, allow_live=True, calibration=calibration(),
                                       expected_source=source), "test", None, rig.client)
    p.bind(rig.base, rig.odom, rig.teleop)
    assert p.dispatch("info", {})["expected_source"] == source
    override = {"expected_source": message(0)["source"]}
    assert not p.dispatch("config", override)["ok"]
    assert p.dispatch("config", {"dry_run": True})["ok"]
    assert not p.dispatch("start", {"input_topic": "/one", **override})["ok"]
    assert p.receiver is None
    start(rig)
    p._accept(message(rig.time, priority=100))
    assert p.sink.stats()["holder"] is None and not rig.writes
    p._accept(message(rig.time, source=source))
    assert p.sink.stats()["holder"] == source and len(rig.writes) == 1
    p._accept(message(rig.time, seq=2, source=source + "_other", priority=999))
    assert p.state == "paused" and rig.writes[-1][:2] == (0., 0.)


@pytest.mark.parametrize("extra,allowed", [({}, False), ({"enabled": True}, True)])
def test_default_visibility_does_not_create_deployment_permission(extra, allowed):
    config = dict(allow_live=True, calibration=calibration(), **extra)
    bundle = main.Q5Bundle({"plugins": {"loco_servo": config}}, "test", None, Mock())
    assert len(bundle.get_all_tools()) == 1
    assert bundle._plugins[0].allow_live is allowed
    assert bundle._plugins[0].dry
    assert bundle.get_all_tools()[0]["control_interface"]["footprint"]["source"] == "estimate"


@pytest.mark.parametrize("args", [{}, {"input_topics": ["/one", "/two"]}, {"input_topic": "relative"},
                                  {"input_topic": "/one", "input_topics": ["/two"]},
                                  {"input_topic": "/a//b"}, {"input_topics": []}])
def test_reject_bad_wiring(rig, args):
    assert rig.plugin.dispatch("start", args)["state"] == "error"
    assert not rig.writes


@pytest.mark.parametrize("source", ["mcp__actucore__navi_head", "mcp__actucore__renamed_head"])
def test_head_source_never_subscribes_even_when_deployment_requests_it(rig, source):
    p = servo.Plugin(dict(enabled=True, allow_live=True, calibration=calibration(),
                          expected_source=source), "test", None, rig.client)
    p.bind(rig.base, rig.odom, rig.teleop)
    assert not p.dispatch("config", {"dry_run": False})["ok"]
    assert "头部" in p.dispatch("start", {"input_topic": "/one"})["message"]
    assert p.receiver is None and rig.base.servo_owner is None and not rig.writes


@pytest.mark.parametrize("args", [{"input_topic": "/actucore/navi/head_cmd"},
                                  {"input_topics": ["/custom/head_cmd"]}])
def test_head_topic_rejected_before_opening_subscription(rig, monkeypatch, args):
    p = rig.plugin
    channel = Mock()
    monkeypatch.setattr(servo, "Input", channel)
    assert p.dispatch("config", {"dry_run": False})["ok"]
    assert "head_cmd" in p.dispatch("start", args)["message"]
    channel.assert_not_called()
    assert p.dry and p.state == "idle" and rig.base.servo_owner is None and not rig.writes


@pytest.mark.parametrize("nested", [False, True])
@pytest.mark.parametrize("conflict", [
    {"resource": "head"}, {"format": "control/head_velocity"}, {"frame_id": "map"},
    {"format": "control/head_velocity", "resource": "head"}, {"x-resource": ["base", "head"]},
    {"header": {"frame_id": "camera"}}, {"source": "mcp__actucore__navi_head"},
    {"units": {"angular": "deg/s"}}, {"units": {"linear": "mm/s"}}, {"units": ["m/s"]},
    {"joint_names": ["wz", "vy", "vz", "wx", "wy", "vx"]},
    {"groups": [{"resource": "base"}, {"resource": "head"}]},
    {"groups": [{"resource": "base", "offset": 3, "count": 3, "unit": "m/s"}]},
    {"groups": [{"frame_id": "head_link"}]}, {"groups": [{"format": "control/head_velocity"}]},
    {"groups": [None]}, {"groups": None}, {"resource": None}, {"frame_id": None},
])
def test_conflicting_declaration_blocks_yaw_before_first_write_and_brakes_in_motion(rig, nested, conflict):
    p = start(rig)
    valid = dict(resource="base", format="control/velocity", frame_id="base_link")
    bad = dict(valid, control_interface=conflict) if nested else dict(valid, **conflict)
    p._accept(message(rig.time, vx=0., **bad))
    assert p.last["verdict"] == "rejected" and p.sink.stats()["holder"] is None
    assert not rig.writes
    # The rejected packet must not consume the sequence. Core periodically
    # echoes the actual Q5 descriptor, including separate linear/angular units.
    p._accept(message(rig.time, vx=0., control_interface=p.interface(), **valid))
    assert [w[:2] for w in rig.writes] == [(0., .05)]
    rig.time += 10  # An early conflicting frame must still stop the base.
    p._accept(message(rig.time, seq=2, vx=0., **bad))
    assert rig.writes[1:] == [(0., 0., None)]
    assert p.state == "paused" and p.last["verdict"] == "rejected"
    assert rig.base.servo_owner is p and p.receiver is None


@pytest.mark.parametrize("invalid", ["motus.control/1", None, []])
def test_invalid_interface_echo_names_the_field_without_claiming_sequence(rig, invalid):
    p = start(rig)
    p._accept(message(rig.time, control_interface=invalid))
    assert p.last["verdict"] == "rejected" and "control_interface" in p.reason
    assert not rig.writes and p.sink.stats()["holder"] is None
    p._accept(message(rig.time, control_interface=p.interface()))
    assert len(rig.writes) == 1


def test_core_minimal_descriptor_and_legacy_frames_remain_compatible(rig):
    p = start(rig)
    echo = {k: p.interface()[k] for k in ("control_interface", "mode", "dof", "joint_names")}
    p._accept(message(rig.time, format="control/velocity", resource="base", control_interface=echo))
    rig.time += 100
    p._accept(message(rig.time, seq=2))
    assert [w[:2] for w in rig.writes] == [(.03, .05), (.06, .1)]


def test_head_stream_failed_brake_retains_lock_and_fault(rig):
    p = start(rig)
    p._accept(message(rig.time))
    rig.base._driver.servo.side_effect = [False]
    rig.time += 100
    p._accept(message(rig.time, seq=2, vx=0., format="control/head_velocity", resource="head"))
    assert rig.base._driver.servo.call_count == 2
    rig.base._driver.servo.assert_called_with(0., 0., None)
    assert p.fault and p.last["verdict"] == "stop_failed" and rig.base.servo_owner is p
    assert not p.dispatch("resume", {})["ok"]


def test_dry_run_expiry_keeps_subscription_without_braking(rig):
    p = start(rig, dry_run=True)
    receiver = p.receiver
    p._accept(message(rig.time))
    assert p.simulated == 1
    rig.time += 200
    p._tick()
    assert p.refused == 1 and "超过有效期" in p.reason
    assert p.dispatch("info", {})["state"] == "running"
    assert p.receiver is receiver and receiver is not None
    assert not rig.writes and rig.base.servo_owner is None
    assert p.dispatch("pause", {})["state"] == "paused"
    assert p.receiver is None and not rig.writes


def test_dry_run_and_disallowed_live_switch(rig):
    p = rig.plugin
    assert p.dispatch("start", {"input_topic": "/one"})["dry_run"]
    rig.time += 1
    p._accept(message(rig.time))
    assert p.simulated == 1
    assert not p.dispatch("config", {"require_fsm_ready": False})["ok"]
    assert not p.dispatch("config", {"dry_run": False})["ok"]
    p.stop()
    assert not rig.writes


def test_step_cancel_each_axis_expiry_and_new_session(rig):
    p = start(rig)
    assert p.interface()["footprint"]["half_length"] == .47
    assert p.interface()["limits"]["upper"][1:5] == [0.] * 4
    old = p.receiver
    for seq, pair in enumerate([(.2, .3), (.2, .3), (0., .3), (.2, 0.), (0., 0.)], 1):
        p._accept(message(rig.time, seq, *pair))
        rig.time += 100
    assert [w[:2] for w in rig.writes] == [(.03, .05), (.06, .1), (0., .05 * 3), (.03, 0.), (0., 0.)]
    assert p.dispatch("pause", {})["state"] == "error"  # only pre-brake feedback
    assert rig.base.servo_owner is p
    rig.client.snapshot.return_value.update(received_at_ms=rig.time, message_timestamp_ms=rig.time)
    rig.odom._on_msg(odometry(rig.time))
    assert "FSM" in p.dispatch("pause", {})["message"]  # first FSM sample is now 501 ms old
    assert rig.base.servo_owner is p
    rig.fsm.update(received_at_ms=rig.time, message_timestamp_ms=rig.time)
    assert p.dispatch("pause", {})["state"] == "paused"
    assert rig.base.servo_owner is None
    assert p.dispatch("resume", {})["state"] == "running"
    old.read.return_value = json.dumps(message(rig.time + 1, seq=99))
    rig.time += 1
    p._read(old)
    p._accept(message(rig.time - 5))
    assert len(rig.writes) == 5
    p._accept(message(rig.time))
    assert len(rig.writes) == 5 and "seq" in p.reason
    p._accept(message(rig.time, seq=6))
    assert rig.writes[-1][:2] == (.03, .05)
    rig.time += 200
    p._tick()
    assert rig.writes[-1][:2] == (0., 0.)
    assert p.state == "paused"


@pytest.mark.parametrize("change", [
    {"source": "rogue"}, {"mode": "joint_position"}, {"schema": "other"}, {"values": [0.]},
    {"vx": .8}, {"wz": 1.}, {"vx": True}, {"vx": math.nan}, {"vx": float("inf")},
    {"values": [.1, .01, 0, 0, 0, 0]}, {"values": [0, 0, 0, .01, 0, .1]},
    {"ttl_ms": 301}, {"stamp_ms": 1_000_002}, {"obs_stamp_ms": 999_501},
    {"obs_stamp_ms": None}, {"seq": True}, {"seq": -1}, {"seq": 2.4}, {"stamp_ms": 999_990}])
def test_invalid_commands_never_reach_transport(rig, change):
    p = start(rig)
    p._accept(message(rig.time, **change))
    assert not rig.writes and p.refused == 1


def test_duplicate_and_owner_protection(rig):
    p = start(rig)
    p._accept(message(rig.time))
    assert rig.base.dispatch("forward", {})["code"] == "BASE_IN_USE"
    rig.time += 100
    p._accept(message(rig.time))
    assert [w[:2] for w in rig.writes] == [(.03, .05), (0., 0.)]
    assert p.state == "paused"
    assert rig.base.dispatch("move", {})["code"] == "BASE_IN_USE"


def test_existing_manual_owner_and_pause_from_base_cancel(rig):
    p = rig.plugin
    rig.base._active_action = {"action_id": "manual"}
    assert p.dispatch("config", {"dry_run": False})["ok"]
    assert not p.dispatch("start", {"input_topic": "/one"})["ok"]
    assert p.dry
    rig.base._active_action = None
    start(rig)
    p._accept(message(rig.time))
    rig.base.dispatch("cancel", {})
    assert p.state == "paused" and rig.writes[-1][:2] == (0., 0.)


@pytest.mark.parametrize("end", ["duration", "cancel", "shutdown"])
def test_manual_timed_move_with_dry_servo_keeps_matching_receipt(rig, monkeypatch, end):
    notify = Mock()
    monkeypatch.setattr(base_drive, "_acp_notify", notify)
    rig.client.get_lifecycle_state.return_value = "active"
    assert rig.plugin.dispatch("start", {"input_topic": "/one"})["dry_run"]
    assert rig.base.servo_owner is None
    driver = rig.base._driver = base_drive._SubprocDriver(10, 3, "", enabled=False)
    driver.start = Mock(return_value=True)
    driver._proc = Mock()
    driver._proc.is_alive.return_value = True
    driver._ready.set()
    driver._cmd_q = queue.Queue()
    scheduler = base_drive._CommandScheduler(10, 3)
    result = rig.base.dispatch("forward", {"speed_mps": .1, "duration_s": .2, "action_id": "timed"})
    assert result["state"] == "queued" and result["action_id"] == "timed"
    scheduler.accept(driver._cmd_q.get_nowait(), 1.)
    assert scheduler.next_output(1.) == (.1, 0.) and rig.base.busy()
    notify.assert_not_called()
    if end == "duration":
        assert scheduler.next_output(1.2) == (0., 0.)
        event = rig.base._active_action["stop_event"]
        event.wait = Mock(return_value=False)
        rig.base._complete_after_duration("timed", .2)
        event.wait.assert_called_once_with(.5)
    else:
        if end == "cancel":
            assert rig.base.dispatch("cancel", {})["action_id"] == "timed"
        else:
            assert rig.base.stop()["state"] == "idle"
        scheduler.accept(driver._cmd_q.get_nowait(), 1.05)
        assert scheduler.next_output(1.05) == (0., 0.)
        rig.base._complete_after_duration("timed", .2)
    assert notify.call_count == 1 and not rig.base.busy()
    assert notify.call_args.args[:2] == ("timed", "completed" if end == "duration" else "cancelled")
    assert driver._cmd_q.empty() and not rig.writes


@pytest.mark.parametrize("end", ["cancel", "stop", "shutdown"])
def test_failed_manual_stop_does_not_report_idle_or_success(rig, monkeypatch, end):
    notify = Mock()
    monkeypatch.setattr(base_drive, "_acp_notify", notify)
    rig.client.get_lifecycle_state.return_value = "active"
    rig.base._driver.stop.return_value = False
    ack = rig.base.dispatch("forward", {"speed_mps": .1, "duration_s": .5, "action_id": "manual1"})
    assert ack["state"] == "queued"
    result = rig.base.stop() if end == "shutdown" else rig.base.dispatch(end, {})
    assert not result["ok"] and result["state"] == "error" and result["action_id"] == "manual1"
    rig.base._complete_after_duration("manual1", .5)
    assert notify.call_count == 1 and notify.call_args.args[:2] == ("manual1", "failed")
    assert notify.call_args.args[2]["reason"] == "stop_not_queued"


def test_dead_publisher_does_not_replay_old_commands_or_acks(monkeypatch):
    monkeypatch.setattr(base_drive, "_HAS_RCLPY", True)
    driver = base_drive._SubprocDriver(10, 3, "")
    driver._ctx = Mock()
    driver._ctx.Queue.side_effect = queue.Queue
    driver._ctx.Process.return_value.start.side_effect = driver._ready.set
    driver._proc = Mock()
    driver._proc.is_alive.return_value = False
    driver._servo_expiry = 100.
    commands = driver._cmd_q = queue.Queue()
    acks = driver._servo_ack = queue.Queue()
    commands.put_nowait({"kind": "move", "linear_x": .1})
    acks.put_nowait((1, True))
    assert driver.start()
    assert driver._ctx.Process.call_args.kwargs["name"] == control_contract.BASE_DRIVE_PUBLISHER_NODE
    assert driver._cmd_q is not commands and driver._cmd_q.empty()
    assert driver._servo_ack is not acks and driver._servo_ack.empty()
    assert driver._servo_expiry is None


def test_base_info_reports_success_without_releasing_servo_or_allowing_moves(rig):
    base = rig.base
    idle = base.dispatch("info", {})
    assert idle["ok"] is True and idle["state"] == "idle"
    owner = start(rig)
    owned = base.dispatch("info", {})
    assert owned["ok"] is True and owned["state"] == "owned_by_loco_servo"
    assert owned["safety"] == idle["safety"]
    for action in ("forward", "start"):
        assert base.dispatch(action, {})["code"] == "BASE_IN_USE"
    assert base.servo_owner is owner and not rig.writes
    base._driver.start.assert_not_called()
    base._driver.move.assert_not_called()
    assert owner.stop()["ok"] and base.dispatch("info", {}) == idle


@pytest.mark.parametrize("action", ["cancel", "stop", "shutdown"])
def test_base_uses_bound_owner_interface_without_sibling_dispatch(rig, action):
    p = start(rig)
    p._accept(message(rig.time))
    p.dispatch = Mock(side_effect=AssertionError("must use the bound owner API"))

    def interrupt():
        return rig.base.stop() if action == "shutdown" else rig.base.dispatch(action, {})

    assert not interrupt()["ok"]
    assert rig.base.servo_owner is p and p.state == "paused"
    assert p.stop_pending == (action != "cancel")
    assert [w[:2] for w in rig.writes] == [(.03, .05), (0., 0.)]
    assert rig.base._driver.stop.call_count == int(action == "shutdown")
    rig.time += 1
    rig.odom._on_msg(odometry(rig.time))
    if action != "cancel":
        assert "停止" in p._start_input("resume", {})["message"]
    assert interrupt()["state"] == ("paused" if action == "cancel" else "idle")
    assert rig.base.servo_owner is None and len(rig.writes) == 2
    assert p.dry == (action != "cancel")
    p.dispatch.assert_not_called()


def test_base_explicit_stop_cannot_turn_into_a_pause_or_restore_live(rig):
    p = start(rig)
    p._accept(message(rig.time))
    assert not rig.base.dispatch("stop", {})["ok"]
    assert p.dispatch("info", {})["stop_pending"]
    assert not p.dispatch("resume", {})["ok"]
    rig.time += 1
    rig.odom._on_msg(odometry(rig.time))
    assert not p.dispatch("resume", {})["ok"]
    assert rig.base.dispatch("stop", {})["state"] == "idle"
    assert p.state == "idle" and p.dry and rig.base.servo_owner is None
    assert p.receiver is None and len(rig.writes) == 2
    assert not p.dispatch("resume", {})["ok"]


@pytest.mark.parametrize("confirmed", [True, False])
def test_bundle_shutdown_schedules_publisher_stop_after_servo_brake(rig, confirmed):
    p = start(rig)
    p._accept(message(rig.time))
    events = []
    driver = rig.base._driver
    driver.servo.side_effect = lambda *args: events.append(args) or confirmed
    driver.stop.side_effect = lambda: events.append("publisher_stop") or True
    bundle = main.Q5Bundle.__new__(main.Q5Bundle)
    bundle._plugins = [rig.base, p]
    bundle.stop_all()
    assert events[:2] == [(0., 0., None), "publisher_stop"]
    assert all(item == (0., 0., None) for item in events[2:])
    driver.stop.assert_called_once_with()
    assert p.state == "paused" and p.stop_pending and rig.base.servo_owner is p
    assert bool(p.fault) is not confirmed
    assert not p.dispatch("resume", {})["ok"]


def test_shutdown_of_idle_owner_still_signals_publisher(rig):
    p = start(rig)
    assert rig.base.stop() == {"state": "idle"}
    rig.base._driver.stop.assert_called_once_with()
    assert p.dry and p.state == "idle" and not rig.writes


def test_publisher_stop_attempted_if_owner_raises(rig):
    p = start(rig)
    p.stop = Mock(side_effect=RuntimeError("owner error"))
    with pytest.raises(RuntimeError, match="owner error"):
        rig.base.stop()
    rig.base._driver.stop.assert_called_once_with()
    assert rig.base.servo_owner is p


def test_shutdown_does_not_report_idle_on_failed_publisher_stop(rig):
    start(rig)
    rig.base._driver.stop.return_value = False
    result = rig.base.stop()
    assert result["state"] == "error" and not result["ok"]


def test_stop_does_not_start_or_replace_a_publisher():
    driver = base_drive._SubprocDriver(10, 3, "", enabled=False)
    driver.start = Mock(side_effect=AssertionError("must not spawn on stop"))
    driver._cmd_q = queue.Queue()
    assert not driver.stop()
    driver._proc = Mock()
    driver._proc.is_alive.return_value = False
    driver._ready.set()
    assert not driver.stop() and driver._cmd_q.empty()
    driver._proc.is_alive.return_value = True
    assert driver.stop()
    assert driver._cmd_q.get_nowait() == {"kind": "stop"}
    driver.start.assert_not_called()


def test_bound_owner_failed_stop_retains_the_fault_and_exclusive_lock(rig):
    p = start(rig)
    p._accept(message(rig.time))
    rig.base._driver.servo.side_effect = [False]
    assert not rig.base.dispatch("cancel", {})["ok"]
    assert p.fault and p.state == "paused" and rig.base.servo_owner is p
    assert rig.base.dispatch("forward", {})["code"] == "BASE_IN_USE"
    assert not p.dispatch("resume", {})["ok"]


def test_rotate_and_replay_never_revive_translation(rig):
    p = start(rig, rotate_only=True)
    assert p.sink.descriptor.upper[0] == p.sink.descriptor.lower[0] == 0.
    assert p.sink.descriptor.upper[5] == p.wz
    original = message(rig.time)
    p._accept(original)
    assert original["values"][0] == .2
    assert rig.writes[-1][:2] == (0., .05)
    assert not p.dispatch("config", {"rotate_only": False})["ok"]
    rig.time += 100
    p._accept(message(rig.time, seq=2, wz=0.))
    assert rig.writes[-1][:2] == (0., 0.)


def test_rotation_only_preview_matches_negotiated_limits_and_restores_translation(rig):
    p = rig.plugin
    config = p.dispatch("config", {"rotate_only": True})
    opened = p.dispatch("start", {"input_topic": "/one"})
    for result in (config, opened, p.get_tool(), p.dispatch("info", {})):
        descriptor = result["control_interface"]
        assert descriptor["rotate_only"] and descriptor["dry_run"]
        limits = descriptor["limits"]
        assert limits["upper"] == [0.] * 5 + [p.wz]
        assert limits["lower"] == [0.] * 5 + [-p.wz]
        assert servo.parse_descriptor(descriptor).max_delta_per_step[5] == .05
    rig.time += 1
    p._accept(message(rig.time))
    assert p.last["vx_mps"] == 0. and p.last["wz_radps"] == .05
    assert p.simulated == 1 and not rig.writes
    assert p.stop()["state"] == "idle"
    limits = p.dispatch("config", {"rotate_only": False})["control_interface"]["limits"]
    assert (limits["lower"][0], limits["upper"][0]) == (-p.vx, p.vx)


@pytest.mark.parametrize("vx", [True, None, "0", math.nan, math.inf, .501, -.501])
def test_rotate_only_does_not_mask_invalid_translation(rig, vx):
    p = start(rig, rotate_only=True)
    p._accept(message(rig.time, vx=vx))
    assert not rig.writes and p.last["verdict"] == "rejected"
    assert p.sink.stats()["holder"] is None
    p._accept(message(rig.time, vx=0.))
    assert rig.writes[-1][:2] == (0., .05)


def test_rotate_only_still_detects_rewritten_sequence(rig):
    p = start(rig, rotate_only=True)
    p._accept(message(rig.time, vx=.1))
    p._accept(message(rig.time, vx=.2))
    assert p.state == "paused" and [w[:2] for w in rig.writes] == [(0., .05), (0., 0.)]


@pytest.mark.parametrize("phase", ["graph", "graph_expired", "graph_moving", "ack", "timeout"])
@pytest.mark.parametrize("action", ["cancel", "stop", "servo_pause", "servo_stop"])
def test_interrupt_announced_before_motion_lock_serializes_brake(rig, phase, action):
    p = start(rig)
    base = rig.base
    if phase == "graph_moving":
        p._accept(message(rig.time))
        rig.time += 100
    entered, release, waiting, finished = Event(), Event(), Event(), Event()
    original = base.motion_lock

    class ObservedLock:
        def __enter__(self):
            if current_thread() is interrupter:
                waiting.set()
            return original.__enter__()

        def __exit__(self, *args):
            return original.__exit__(*args)

    p.lock = base.motion_lock = ObservedLock()

    def stall():
        entered.set()
        return release.wait(5)

    def query(*_):
        return stall() if phase.startswith("graph") and not entered.is_set() else True

    def send(vx, wz, _):
        rig.writes.append((vx, wz))
        if (vx or wz) and phase in ("ack", "timeout"):
            return stall() and phase != "timeout"
        return True

    rig.client.servo_controller.side_effect = query
    base._driver.servo.side_effect = send

    def receive():
        with p.lock:
            p._accept(message(rig.time, seq=2))

    def interrupt():
        if action.startswith("servo_"):
            p.dispatch(action[6:], {})
        else:
            base.dispatch(action, {})
        finished.set()

    reader, interrupter = Thread(target=receive), Thread(target=interrupt)
    reader.start()
    try:
        assert entered.wait(2)
        interrupter.start()
        assert waiting.wait(2) and base.interrupt_pending() and not finished.is_set()
        assert len(rig.writes) == (0 if phase in ("graph", "graph_expired") else 1)
        if phase == "graph_expired":
            rig.time += 200
    finally:
        release.set()
        reader.join(2)
        if interrupter.ident is not None:
            interrupter.join(2)
    assert finished.is_set() and not reader.is_alive() and not interrupter.is_alive()
    assert not base.interrupt_pending()
    if phase in ("graph", "graph_expired"):
        assert not rig.writes and base.servo_owner is None
        assert p.state == ("idle" if action.endswith("stop") else "paused")
    else:
        assert [w[:2] for w in rig.writes] == [(.03, .05), (0., 0.)]
        assert p.state == "paused" and base.servo_owner is p
        assert p.stop_pending == action.endswith("stop")
    assert bool(p.fault) == (phase == "timeout")


def test_outstanding_interrupt_prevents_queries_and_clears_after_last_caller(rig):
    p = start(rig)
    p._accept(message(rig.time))
    rig.client.servo_controller.reset_mock()
    with rig.base.interrupt_motion():
        with rig.base.interrupt_motion():
            p._tick()
        assert rig.base.interrupt_pending()
        rig.time += 1
        p._accept(message(rig.time, seq=2))
        rig.client.servo_controller.assert_not_called()
        assert [w[:2] for w in rig.writes] == [(.03, .05), (0., 0.)]
        assert p.last["verdict"] == "dropped"
        p.request_pause()
    assert not rig.base.interrupt_pending()
    rig.odom._on_msg(odometry(rig.time))
    assert p.dispatch("resume", {})["state"] == "running"
    rig.time += 1
    p._accept(message(rig.time, seq=3))
    assert rig.writes[-1][:2] == (.03, .05)


@pytest.mark.parametrize("bad", ["stop", "move", "raise"])
def test_write_failure_latches_both_cards(rig, bad):
    p = start(rig)
    def fail(vx, wz, deadline):
        rig.writes.append((vx, wz))
        if bad == "raise":
            raise OSError("lost")
        return bool(vx or wz) == (bad == "stop")
    rig.base._driver.servo.side_effect = fail
    p._accept(message(rig.time, seq=1, vx=.1, wz=0.))
    if bad == "stop":
        rig.time += 100
        p._accept(message(rig.time, seq=2, vx=0., wz=0.))
        assert p.last["stop_write"] == "failed" and p.last["sink_verdict"] == "applied"
    else:
        assert p.last["motion_write"] == "failed"
    assert p.last["verdict"] == ("write_failed" if bad == "move" else "stop_failed")
    assert rig.writes == [(.03, 0.), (0., 0.)]
    assert p.fault and p.state == "paused"
    for action in ("resume", "stop", "start"):
        assert not p.dispatch(action, {"input_topic": "/one"})["ok"]
    assert not rig.base.dispatch("move", {})["ok"]
    assert len([w for w in rig.writes if any(w)]) == 1


@pytest.mark.parametrize("next_ack", [True, False])
def test_zero_failure_only_one_request_and_no_false_applied(rig, next_ack):
    p = start(rig)
    p._accept(message(rig.time))
    assert p.last["verdict"] == "published"
    rig.base._driver.servo.reset_mock()
    rig.base._driver.servo.side_effect = [False, next_ack]
    rig.time += 100
    p._accept(message(rig.time, seq=2, vx=0., wz=0.))
    rig.base._driver.servo.assert_called_once_with(0., 0., None)
    last = p.dispatch("info", {})["last"]
    assert last["sink_verdict"] == "applied"
    assert last["verdict"] == "stop_failed" and last["stop_write"] == "failed"
    assert p.fault and p.state == "paused" and rig.base.servo_owner is p


@pytest.mark.parametrize("case,reason", [
    ("absent", "missing"), ("conflict", "conflict"), ("nan", "invalid"),
    ("frame", "invalid"), ("old", "stale"), ("future", "invalid"), ("pose", "位姿"),
    ("vy", "over_limit"), ("vx", "over_limit"), ("wz", "over_limit"),
    ("estop", "FSM"), ("battery", "电池"), ("joint", "姿态"),
    ("lifecycle", "motion_manager"), ("teleop", "遥操作"), ("subscriber", "底盘控制器")])
def test_guard_denies_unknown_and_unsafe(rig, case, reason):
    msg = rig.sample
    if case == "absent":
        rig.plugin.odom = odom.Plugin({}, "test", None, rig.client)
    elif case == "conflict":
        rig.client.servo_publishers.return_value = 2
    elif case == "nan":
        msg.twist.twist.linear.x = math.nan
    elif case == "frame":
        msg.child_frame_id = "map"
    elif case == "pose":
        msg.pose.pose.orientation.w = 0.
    elif case == "old":
        msg.header.stamp.sec -= 1
    elif case == "future":
        msg.header.stamp.sec += 1
    elif case == "vy":
        msg.twist.twist.linear.y = -.02
    elif case == "vx":
        msg.twist.twist.linear.x = .02
    elif case == "wz":
        msg.twist.twist.angular.z = .02
    elif case == "estop":
        rig.fsm["state"] = 7
    elif case == "battery":
        rig.battery["percentage"] = 1.
    elif case == "joint":
        rig.pose["hip_joint"] = 1.
    elif case == "lifecycle":
        rig.client.servo_lifecycle_active.return_value = False
    elif case == "subscriber":
        rig.client.servo_controller.return_value = False
    else:
        rig.teleop._on_msg(NS(data="manual"))
    p = rig.plugin
    assert p.dispatch("config", {"dry_run": False})["ok"]
    result = p.dispatch("start", {"input_topic": "/one"})
    assert not result["ok"] and reason in result["message"]
    assert not rig.writes
    json.dumps(p.dispatch("info", {}), allow_nan=False)


def test_estop_between_velocity_frames_is_checked_on_the_next_poll(rig):
    p = start(rig)
    p._accept(message(rig.time))
    rig.time += 20
    rig.fsm["state"] = 7
    p._tick()
    assert p.state == "paused" and "FSM" in p.reason
    assert [w[:2] for w in rig.writes] == [(.03, .05), (0., 0.)]


def test_loss_while_moving_and_no_bypass(rig):
    p = start(rig)
    p._accept(message(rig.time))
    rig.client.servo_lifecycle_active.return_value = False
    rig.fsm["state"] = 7
    rig.client.snapshot.return_value["fresh"] = False
    assert not p.dispatch("config", {"require_fsm_ready": False})["ok"]
    p._tick()
    assert p.state == "paused" and rig.writes[-1][:2] == (0., 0.)


@pytest.mark.parametrize("key", ["half_length_m", "half_width_m", "teleop_idle", "pose_rad",
                                 "step_vx_mps", "still_vy_mps", "watchdog_ms",
                                 "max_obs_age_ms", "max_feedback_age_ms"])
def test_missing_calibration_blocks_live(rig, key):
    c = calibration()
    del c[key]
    p = servo.Plugin(dict(enabled=True, allow_live=True, calibration=c), "test", None, rig.client)
    p.bind(rig.base, rig.odom, rig.teleop)
    assert not p.dispatch("config", {"dry_run": False})["ok"]


def test_vendor_scheduler_writes_once_and_never_renews_stale_frame():
    scheduler = base_drive._CommandScheduler(10, 3)
    writes = []
    cmd = dict(vx=.1, wz=-.1, deadline=1.2, send_before=1.1)
    def submit(now, exclusive=True):
        return base_drive._servo_write(cmd, scheduler, lambda *pair: writes.append(pair), exclusive, now)
    assert submit(1.)
    assert scheduler.next_output(1.1) is None
    assert scheduler.next_output(1.2) == (0., 0.)
    assert not submit(1.2)
    assert not submit(1., False)
    assert writes == [(.1, -.1), (0., 0.), (0., 0.)]


def test_sdk_stale_service_and_retained_fsm():
    client = q5_sdk_client.Q5SdkClient()
    client._on_robot_status_ros(NS(state=4, msg="active"), {"source_timestamp": 123_000_000})
    assert client.sensor_snapshot("robot_status")["message_timestamp_ms"] == 123
    client._lifecycle_source = "/motion_manager/get_state"
    client._lifecycle_state = "active"
    client._lifecycle_verified = time.monotonic() - 3
    assert not client.servo_lifecycle_active()
    client._lifecycle_verified = time.monotonic()
    assert client.servo_lifecycle_active()


def test_humble_fsm_without_metadata_is_dry_only_even_if_authorized(rig):
    rig.client.robot_status_has_info = False
    p = rig.plugin
    p.bind(rig.base, rig.odom, rig.teleop)
    assert "/xbot_state" in p.dispatch("info", {})["live_blocker"]
    assert not p.dispatch("config", {"dry_run": False})["ok"]
    assert p.dispatch("config", {"dry_run": True})["ok"]
    assert p.dispatch("start", {"input_topic": "/one"})["dry_run"]
    assert not rig.writes and rig.base.servo_owner is None


@pytest.mark.parametrize("clock", ["message_timestamp_ms", "received_at_ms"])
def test_commissioned_fsm_window_at_start_and_during_motion(rig, clock):
    p = rig.plugin
    p.calibration["max_feedback_age_ms"] = 140
    rig.fsm[clock] = rig.time - 140
    assert p.dispatch("config", {"dry_run": False})["ok"]
    error = p.dispatch("start", {"input_topic": "/one"})
    assert "FSM" in error["message"] and "140" in error["message"]
    assert not rig.writes and rig.base.servo_owner is None
    rig.fsm[clock] = rig.time - 138
    start(rig)
    p._accept(message(rig.time))  # 139 ms old
    rig.time += 1
    p._tick()
    assert p.state == "paused" and "FSM" in p.reason
    assert [w[:2] for w in rig.writes] == [(.03, .05), (0., 0.)]


@pytest.mark.parametrize("source_age", [None, 5000, -1, 1])
def test_servo_requires_actual_source_time_even_on_fresh_local_fsm(rig, source_age):
    rig.fsm["message_timestamp_ms"] = None if source_age is None else rig.time - source_age
    p = rig.plugin
    assert p.dispatch("config", {"dry_run": False})["ok"]
    result = p.dispatch("start", {"input_topic": "/one"})
    if source_age != 1:
        assert result["state"] == "error" and "FSM" in result["message"]
        assert rig.base.servo_owner is None and not rig.writes
        return
    assert result["state"] == "ready" and result["stream_state"] == "running"
    assert p.dispatch("info", {})["state"] == "running"
    rig.time += 1
    p._accept(message(rig.time))
    rig.fsm["message_timestamp_ms"] = None
    p._tick()
    assert p.state == "paused" and "源时间" in p.reason
    assert [w[:2] for w in rig.writes] == [(.03, .05), (0., 0.)]


@pytest.mark.parametrize("old_first", [True, False])
def test_retired_lifecycle_reply_cannot_verify_or_retire_next_query(monkeypatch, old_first):
    now = 1.
    monkeypatch.setattr(q5_sdk_client.time, "monotonic", lambda: now)
    client = q5_sdk_client.Q5SdkClient()
    old, new = Future(), Future()
    active = NS(current_state=NS(label="active"))

    def begin(future):
        client._node = Mock()
        client._lifecycle_request_type = object
        client._lifecycle_client = Mock()
        client._lifecycle_client.call_async.return_value = future
        client._refresh_lifecycle_state()

    begin(old)
    client.stop()
    now = 5.
    begin(new)
    now = 5.2
    if old_first:
        old.set_result(active)
        assert not client.servo_lifecycle_active()
        client._refresh_lifecycle_state()
        client._lifecycle_client.call_async.assert_called_once()
    new.set_result(active)
    if not old_first:
        old.set_exception(RuntimeError("old connection failed"))
    assert client.servo_lifecycle_active()
    now = 7.
    assert not client.servo_lifecycle_active()  # aged from 5.0, not 5.2
    client.stop()
    assert client.get_lifecycle_state() == "unknown"


def test_lifecycle_query_error_clears_cached_active_and_allows_next_poll():
    client = q5_sdk_client.Q5SdkClient()
    svc = client._lifecycle_client = Mock()
    client._lifecycle_request_type = object
    done = Future()
    done.set_result(NS(current_state=NS(label="active")))
    svc.call_async.side_effect = [done, RuntimeError("unavailable"), done]
    for expected in (True, False, True):
        client._refresh_lifecycle_state()
        assert client.servo_lifecycle_active() is expected
    svc.service_is_ready.return_value = False
    client._refresh_lifecycle_state()
    assert not client.servo_lifecycle_active()


def test_controller_needs_verified_reader_and_single_writer():
    client = q5_sdk_client.Q5SdkClient()
    node = client._node = Mock()
    writer = NS(node_name="q5_base_drive_subproc")
    node.get_publishers_info_by_topic.return_value = [writer]
    reader = NS(node_name="controller", node_namespace="/sim", topic_type="geometry_msgs/msg/TwistStamped")
    node.get_subscriptions_info_by_topic.return_value = [reader]
    assert client.servo_controller(base_drive.TOPIC, "/sim/controller")
    assert not client.servo_controller(base_drive.TOPIC, "/sim/another")
    node.get_publishers_info_by_topic.return_value = [NS(node_name="unrelated_writer")]
    assert not client.servo_controller(base_drive.TOPIC, "/sim/controller")
    node.get_publishers_info_by_topic.return_value = [writer, writer]
    assert not client.servo_controller(base_drive.TOPIC, "/sim/controller")


def test_old_acknowledgement_does_not_clear_new_error():
    driver = base_drive._SubprocDriver(10, 3, "", enabled=False)
    driver._proc = Mock()
    driver._ready.set()
    driver._cmd_q, driver._servo_ack = Mock(), Mock()
    driver._servo_ack.get.side_effect = [(0, True), (1, False), (2, True)]
    assert not driver.servo(.05, 0., time.monotonic() + .1)
    assert driver.servo(0., 0., None)
    assert [call.args[0]["token"] for call in driver._cmd_q.put_nowait.call_args_list] == [1, 2]


def test_full_ack_queue_brakes_before_deadline_without_discarding_receipts(monkeypatch):
    scheduler = base_drive._CommandScheduler(10, 3)
    acks = queue.Queue(maxsize=4)
    for token in range(4):
        assert base_drive._ack_servo(acks, token, True, scheduler)
    publish = Mock()
    cmd = dict(vx=.1, wz=-.1, deadline=1.3, send_before=1.1)
    assert base_drive._servo_write(cmd, scheduler, publish, True, 1.)
    publish.assert_called_once_with(.1, -.1)
    monkeypatch.setattr(base_drive.time, "monotonic", lambda: 1.)
    assert not base_drive._ack_servo(acks, 4, True, scheduler)
    assert scheduler.next_output(1.) == (0., 0.)
    assert scheduler.next_output(1.11) == (0., 0.)
    assert scheduler.next_output(1.22) == (0., 0.)
    assert [acks.get_nowait() for _ in range(4)] == [(i, True) for i in range(4)]


def test_observation_lease_survives_queue_and_fences_old_session(rig):
    p = start(rig)
    p._accept(message(rig.time, obs_stamp_ms=rig.time - 450))
    assert rig.writes[-1][2] == (rig.time + 50) / 1000.
    rig.time += 50
    p._tick()
    assert rig.writes[-1][:2] == (0., 0.) and p.state == "paused"


def test_live_raw_overspeed_stops_without_a_clamped_motion(rig):
    p = start(rig)
    p._accept(message(rig.time, seq=0, vx=.1, wz=0., ttl_ms=300))
    rig.time += 100
    p._accept(message(rig.time, seq=1, vx=.8, wz=0., ttl_ms=300))
    assert [w[:2] for w in rig.writes] == [(.03, 0.), (0., 0.)]
    assert p.state == "paused"


def test_original_estop_case_cannot_override_gate(rig):
    rig.client.servo_lifecycle_active.return_value = False
    rig.fsm["state"] = 7
    rig.client.snapshot.return_value["fresh"] = False
    p = rig.plugin
    assert p.dispatch("config", {"dry_run": False})["ok"]
    assert p.dispatch("start", {"input_topics": ["/one", "/two"]})["state"] == "error"
    assert not p.dispatch("config", {"require_fsm_ready": False})["ok"]
    assert p.dispatch("start", {"input_topic": "/one"})["state"] == "error"
    assert p.receiver is None and not rig.writes


@pytest.mark.parametrize("extra", [
    {"frame": "map"}, {"frame": None}, {"control_interface": {"frame": "odom"}},
    {"gripper": .5}, {"gripper": None}, {"gripper": 0.},
    {"stamp_ms": 1_000_009, "obs_stamp_ms": 1_000_011},
])
def test_chassis_only_and_observation_precedes_command(rig, extra):
    p = start(rig)
    rig.time += 10
    p._accept(message(rig.time, **extra))
    assert not rig.writes and p.last["verdict"] == "rejected"


def test_angular_units_and_single_binding_lifecycle(rig):
    p = rig.plugin
    assert p.dispatch("info", {})["topic_in"] == []
    port, = p.get_tool()["topic_in"]
    assert port["format"] == "control/velocity"
    assert "topic" not in port and "default_topic" not in port
    assert "/actucore/navi/cmd" in port["desc"]
    groups = p.get_tool()["control_interface"]["groups"]
    assert [(g["offset"], g["count"], g["unit"]) for g in groups] == [
        (0, 3, "m/s"), (3, 3, "rad/s")]
    start(rig)
    assert p.dispatch("info", {})["topic_in"] == [{"format": "control/velocity", "topic": "/one"}]
    p._accept(message(rig.time, frame="base_link", control_interface=p.interface()))
    assert rig.writes[-1][:2] == (.03, .05)
    rig.time += 100
    p._accept(message(rig.time, seq=2, vx=0., wz=0.))
    rig.time += 100
    rig.odom._on_msg(odometry(rig.time))
    assert p.stop()["ok"]
    assert p.dispatch("info", {})["topic_in"] == []


@pytest.mark.parametrize("elapsed,delay", [(200, 0), (201, 0), (195, 6)])
def test_new_command_cannot_hide_the_expiry_before_next_timer(rig, elapsed, delay):
    p = start(rig)
    p._accept(message(rig.time))
    rig.time += elapsed
    original = p._check
    def delayed_check():
        problem = original()
        rig.time += delay
        return problem
    p._check = delayed_check
    p._accept(message(rig.time, seq=2))
    assert [w[:2] for w in rig.writes] == [(.03, .05), (0., 0.)]
    assert p.state == "paused" and p.last["verdict"] == "rejected"


def test_publisher_queue_cannot_renew_an_expired_command(monkeypatch):
    d = base_drive._SubprocDriver(10, 3, "", enabled=False)
    d._proc = Mock()
    d._ready.set()
    d._cmd_q, d._servo_ack = Mock(), Mock()
    d._servo_ack.get.side_effect = [(1, True), (2, False)]
    monkeypatch.setattr(base_drive.time, "monotonic", lambda: 10.)
    assert d.servo(.1, .1, 10.05)
    assert not d.servo(.2, .1, 10.25)
    cmd = d._cmd_q.put_nowait.call_args.args[0]
    assert cmd["send_before"] == 10.05
    publish = Mock()
    assert not base_drive._servo_write(cmd, base_drive._CommandScheduler(10, 3), publish, True, 10.05)
    publish.assert_called_once_with(0., 0.)


def test_paused_source_cannot_replay_seq_even_with_new_time(rig):
    p = start(rig)
    p._accept(message(rig.time, seq=7, vx=0., wz=0.))
    assert p.dispatch("pause", {})["state"] == "paused"
    rig.time += 1
    assert p.dispatch("resume", {})["state"] == "running"
    rig.time += 1
    p._accept(message(rig.time, seq=7))
    assert not rig.writes and p.last["sink_verdict"] == "dropped"
    p._accept(message(rig.time, seq=8))
    assert rig.writes[-1][:2] == (.03, .05)


@pytest.mark.parametrize("trigger", ["pause", "watchdog", "cancel"])
def test_live_resume_retains_ownership_until_fresh_still_sample(rig, trigger):
    p = start(rig)
    old = p.receiver
    p._accept(message(rig.time, seq=7))
    if trigger == "watchdog":
        rig.time += 200
        p._tick()
    elif trigger == "cancel":
        rig.base.dispatch("cancel", {})
    else:
        assert not p.dispatch("pause", {})["ok"]
    assert p.state == "paused" and p.receiver is None and rig.base.servo_owner is p
    assert [w[:2] for w in rig.writes] == [(.03, .05), (0., 0.)]
    assert p.dispatch("info", {})["awaiting_stop_feedback"]
    assert not p.dispatch("info", {})["stop_pending"]
    rig.base.claim_servo = Mock(wraps=rig.base.claim_servo)
    rig.base.release_servo = Mock(wraps=rig.base.release_servo)
    rig.odom._on_msg(odometry(rig.time))
    assert "尚无停车后" in p.dispatch("resume", {})["message"]
    assert rig.base.dispatch("forward", {})["code"] == "BASE_IN_USE"
    rig.time += 1
    rig.odom._on_msg(odometry(rig.time))
    assert p.dispatch("resume", {"_trace_id": "test-resume"})["state"] == "running"
    assert p.receiver is not old and not p.dry and rig.base.servo_owner is p
    assert p.braked_ms is None and len(rig.writes) == 2
    rig.base.claim_servo.assert_not_called()
    rig.base.release_servo.assert_not_called()
    rig.time += 1
    p._accept(message(rig.time, seq=7))
    assert len(rig.writes) == 2 and p.last["sink_verdict"] == "dropped"
    p._accept(message(rig.time, seq=8))
    assert len(rig.writes) == 3 and rig.writes[-1][:2] == (.03, .05)


@pytest.mark.parametrize("case", ["moving", "fsm", "writer", "controller", "source"])
def test_retained_owner_cannot_bypass_live_checks_during_resume(rig, case, monkeypatch):
    p = start(rig)
    p._accept(message(rig.time))
    p.dispatch("pause", {})
    rig.time += 1
    sample = odometry(rig.time)
    if case == "moving":
        sample.twist.twist.linear.x = .02
    elif case == "fsm":
        def estop_during_handshake(topic):
            rig.fsm["state"] = 7
            return Mock()
        monkeypatch.setattr(servo, "Input", estop_during_handshake)
    elif case == "writer":
        rig.base._driver.get_status.return_value["publisher_ready"] = False
    elif case == "controller":
        rig.client.servo_controller.return_value = False
    elif case == "source":
        rig.client.servo_publishers.return_value = 2
    rig.odom._on_msg(sample)
    assert not p.dispatch("resume", {})["ok"]
    assert p.state == "paused" and p.receiver is None and p.braked_ms is not None
    assert rig.base.servo_owner is p and len(rig.writes) == 2


def test_explicit_stop_during_resume_handshake_cancels_old_session(rig, monkeypatch):
    p = start(rig)
    p._accept(message(rig.time))
    p.dispatch("pause", {})
    rig.time += 1
    rig.odom._on_msg(odometry(rig.time))
    retired = Mock()

    def stop_during_handshake(topic):
        assert p.stop()["state"] == "idle"
        return retired

    monkeypatch.setattr(servo, "Input", stop_during_handshake)
    assert not p.dispatch("resume", {})["ok"]
    retired.close.assert_called_once()
    assert p.state == "idle" and p.dry and p.receiver is None
    assert rig.base.servo_owner is None and len(rig.writes) == 2


def test_pending_stop_must_finish_idle_and_cannot_be_converted_to_resume(rig):
    p = start(rig)
    p._accept(message(rig.time))
    assert not p.stop()["ok"] and p.dispatch("info", {})["stop_pending"]
    rig.time += 1
    rig.odom._on_msg(odometry(rig.time))
    assert not p.dispatch("resume", {})["ok"]
    assert not p.dispatch("start", {"input_topic": "/one"})["ok"]
    assert rig.base.servo_owner is p and p.receiver is None
    assert p.stop()["state"] == "idle"
    assert not p.dispatch("info", {})["stop_pending"] and rig.base.servo_owner is None
    assert p.dispatch("start", {"input_topic": "/one"})["dry_run"]
    assert len(rig.writes) == 2


def test_released_owner_cannot_preempt_other_owner_on_resume(rig):
    p = start(rig)
    assert p.dispatch("pause", {})["state"] == "paused"
    other = object()
    assert rig.base.claim_servo(other)
    assert not p.dispatch("resume", {})["ok"]
    assert rig.base.servo_owner is other and p.state == "paused" and not rig.writes


def test_core_trace_metadata_never_grants_live_permission(monkeypatch):
    monkeypatch.delenv("ROS_DOMAIN_ID", raising=False)
    p = servo.Plugin({}, "test", None, Mock())
    trace = {"_trace_id": "test-config"}
    assert not p.dispatch("config", dict(trace, dry_run=False))["ok"]
    blockers = p.dispatch("info", trace)["live_blocker"]
    assert all(text in blockers for text in ("仅允许空跑", "211", "odom", p.calibration_error))
    assert not p.dispatch("config", dict(trace, allow_live=True))["ok"]
    assert p.dispatch("config", dict(trace, dry_run=True))["ok"]
    monkeypatch.setattr(servo, "Input", lambda topic: Mock())
    monkeypatch.setattr(servo.threading, "Thread", Mock())
    assert p.dispatch("start", dict(trace, input_topic="/one"))["dry_run"]
    assert not p.dispatch("start", dict(trace, input_topic="/one", dry_run=False))["ok"]


def test_restart_ignores_earlier_session_and_requires_live_opt_in(rig):
    p = start(rig)
    before = rig.time
    old = p.receiver
    assert p.stop()["ok"] and p.dry
    rig.time += 5
    start(rig)
    old.read.return_value = json.dumps(message(rig.time, seq=99))
    p._read(old)
    p._accept(message(before, seq=1))
    assert not rig.writes and "predates" in p.reason
    p._accept(message(rig.time, seq=1))
    assert rig.writes[-1][:2] == (.03, .05)


@pytest.mark.parametrize("remaining,delay", [(1, 1), (2, 3)])
def test_short_lease_expires_during_feedback_without_output(rig, remaining, delay):
    p = start(rig)
    def delayed():
        rig.time += delay
        return ""
    p._check = delayed
    p._accept(message(rig.time, ttl_ms=remaining))
    assert p.state == "paused" and not rig.writes
    assert p.last["verdict"] == "rejected" and "已过期" in p.reason


@pytest.mark.parametrize("axis,invalid", [(0, .5001), (5, -math.pi / 4 - .0001), (1, 1e-10)])
def test_shared_raw_limits_reject_before_clamping_or_claiming_sequence(rig, axis, invalid):
    p = start(rig)
    raw = message(rig.time)
    raw["values"][axis] = invalid
    p._accept(raw)
    assert p.last["sink_verdict"] == "rejected"
    assert p.sink.stats()["holder"] is None and not rig.writes
    p._accept(message(rig.time))
    assert rig.writes[-1][:2] == (.03, .05)


def test_control_claim_and_release_only_by_owner(rig):
    base, p = rig.base, rig.plugin
    assert not base.claim_servo(None)
    assert not base.write_servo(None, .1, 0., 10.)
    base._active_action = {"action_id": "busy"}
    assert not base.claim_servo(p)
    base._active_action = None
    assert base.claim_servo(p)
    assert not base.claim_servo(object()) and not base.release_servo(object())
    assert not base.write_servo(object(), .1, 0., 10.)
    assert not base.write_servo(p, math.nan, 0., 10.)
    assert base.release_servo(p) and not base.write_servo(p, .1, 0., 10.)
    assert not rig.writes


@pytest.mark.parametrize("field,bad", [("watchdog_ms", 301), ("watchdog_ms", True),
                                       ("max_obs_age_ms", 501), ("max_obs_age_ms", 0),
                                       ("max_feedback_age_ms", 501), ("max_feedback_age_ms", 1.2)])
def test_invalid_commissioned_periods_only_allow_dry_run(rig, field, bad):
    p = rig.plugin
    p.calibration[field] = bad
    p.bind(rig.base, rig.odom, rig.teleop)
    assert field in p.blocker
    assert not p.dispatch("config", {"dry_run": False})["ok"]
    assert not p.dispatch("start", {"input_topic": "/one"})["ok"]
    assert p.dispatch("config", {"dry_run": True})["ok"]
    assert p.dispatch("start", {"input_topic": "/one"})["dry_run"]
    assert not rig.writes


def test_commissioned_periods_bound_observation_and_feedback(rig):
    p = rig.plugin
    p.calibration.update(watchdog_ms=155, max_obs_age_ms=170, max_feedback_age_ms=101)
    p.bind(rig.base, rig.odom, rig.teleop)
    assert p.interface()["rate"] == dict(max_hz=10, expected_hz=10, watchdog_ms=155,
                                         max_command_ttl_ms=155, max_obs_age_ms=170)
    start(rig)
    p._accept(message(rig.time, ttl_ms=156))
    assert not rig.writes and "exceeds" in p.reason
    p._accept(message(rig.time, ttl_ms=155, obs_stamp_ms=rig.time - 60))
    assert rig.writes[-1][2] == (rig.time + 110) / 1000
    rig.time += 100
    p._tick()
    assert p.state == "paused" and rig.writes[-1][:2] == (0., 0.)
    assert p.feedback["axes"]["vx"]["status"] == "stale"


@pytest.mark.parametrize("domain", [None, "42"])
def test_unknown_feedback_domain_forbids_live(rig, monkeypatch, domain):
    if domain is None:
        monkeypatch.delenv("ROS_DOMAIN_ID")
    else:
        monkeypatch.setenv("ROS_DOMAIN_ID", domain)
    rig.plugin.bind(rig.base, rig.odom, rig.teleop)
    assert "211" in rig.plugin.blocker
    assert not rig.plugin.dispatch("config", {"dry_run": False})["ok"]
    assert not rig.writes


def test_core_arguments_and_invalid_config_cannot_reuse_live_mode(rig):
    p = rig.plugin
    schema = p.get_tool()["inputSchema"]
    assert "config" in schema["properties"]["action"]["enum"]
    assert set(schema["x-action-params"]) == {"pause", "info"}
    args = {"instance_id": "test", "input_topic": "/one"}
    assert p.dispatch("config", {"dry_run": False})["ok"]
    assert not p.dispatch("config", {"config": {"dry_run": False}, "allow_live": True})["ok"]
    assert not p.dispatch("start", args)["ok"] and p.dry
    assert p.dispatch("config", {"dry_run": False})["ok"]
    assert not p.dispatch("start", dict(args, dry_run=True))["ok"]
    assert p.dispatch("start", args)["dry_run"]
    assert not rig.writes and rig.base.servo_owner is None


@pytest.mark.parametrize("kind", ["early", "duplicate", "out_of_order", "stale_observation"])
def test_routine_drop_leaves_motion_and_original_lease_intact(rig, kind):
    p = start(rig)
    msg = message(rig.time, seq=2)
    p._accept(msg)
    deadline, step = p.motion_deadline_ms, p.last_step
    rig.time += 25 if kind == "early" else 100
    replay = {"early": message(rig.time, seq=3), "duplicate": dict(msg),
              "out_of_order": message(rig.time, seq=1),
              "stale_observation": message(rig.time, seq=3, obs_stamp_ms=rig.time - 501)}[kind]
    p._accept(replay)
    assert p.state == "running" and p.last["verdict"] == "dropped"
    assert p.motion_deadline_ms == deadline and p.last_step == step
    rig.time = deadline - 1
    p._tick()
    assert len(rig.writes) == 1
    rig.time += 1
    p._tick()
    assert p.state == "paused" and rig.writes[-1][:2] == (0., 0.)


@pytest.mark.parametrize("bad", [{"seq": True}, {"seq": -1}, {"obs_stamp_ms": 1_000_002}])
def test_expired_packet_cannot_mask_invalid_sequence_or_time_order(rig, bad):
    p = start(rig)
    p._accept(message(rig.time))
    malformed = message(rig.time, seq=2, ttl_ms=1)
    malformed.update(bad)
    rig.time += 10
    p._accept(malformed)
    assert p.state == "paused" and p.last["verdict"] == "rejected"
    assert [w[:2] for w in rig.writes] == [(.03, .05), (0., 0.)]


def test_burst_never_accumulates_steps_or_hides_invalid_raw_value(rig):
    p = start(rig)
    p._accept(message(rig.time))
    for seq in range(2, 5):
        rig.time += 20
        p._accept(message(rig.time, seq=seq))
    assert p.dropped == 3 and len(rig.writes) == 1
    rig.time += 40
    p._accept(message(rig.time, seq=5))
    assert rig.writes[-1][:2] == (.06, .1)
    rig.time += 20
    p._accept(message(rig.time, seq=6, vx=.6))
    assert rig.writes[-1][:2] == (0., 0.) and p.state == "paused"


@pytest.mark.parametrize("vx,wz", [(0., 0.), (.1, 0.), (0., -.1)])
def test_early_axis_cancellation_never_renews_motion(rig, vx, wz):
    p = start(rig)
    p._accept(message(rig.time))
    rig.time += 15
    p._accept(message(rig.time, seq=2, vx=vx, wz=wz))
    assert rig.writes[-1][:2] == (0., 0.) and p.motion_deadline_ms is None
    assert p.state == "running" and p.braked_ms == rig.time


def test_input_handshake_and_payload_over_real_socket():
    parent, child = socket.socketpair()
    with parent, child:
        child.sendall(b"ready")
        servo_input._handshake(parent)
        channel = servo_input.Input.__new__(servo_input.Input)
        channel.sock = parent
        assert channel.read() is None
        node = NS(count_publishers=lambda topic: int(topic == "/one"))
        servo_input._forward(child, node, "/one", NS(data='{"seq":1}'))
        assert channel.read() == b'{"seq":1}'
        child.close()
        with pytest.raises(RuntimeError, match="接收中断"):
            channel.read()


@pytest.mark.parametrize("timeouts", [0, 1, 2])
def test_reader_cleanup_waits_for_eof_before_terminating_stalled_process(timeouts):
    worker = servo_input.Input.__new__(servo_input.Input)
    worker.sock, worker.proc = Mock(), Mock()
    worker.proc.poll.return_value = None
    order = []
    worker.sock.close.side_effect = lambda: order.append("close")
    worker.proc.terminate.side_effect = lambda: order.append("terminate")
    worker.proc.kill.side_effect = lambda: order.append("kill")

    def wait(timeout):
        order.append("wait")
        if order.count("wait") <= timeouts:
            raise servo_input.subprocess.TimeoutExpired("q5_worker", timeout)
        return 0

    worker.proc.wait.side_effect = wait
    worker.close()
    assert order == ["close", "wait", "terminate", "wait", "kill", "wait"][:2 + 2 * timeouts]


@pytest.mark.parametrize("reply", [b"READY", b"ready-extra", b""])
def test_bad_child_handshake_never_succeeds(reply):
    parent, child = socket.socketpair()
    with parent, child:
        child.sendall(reply)
        child.close()
        with pytest.raises(RuntimeError, match="未就绪"):
            servo_input._handshake(parent)


def test_single_source_and_utf8_packet_limit():
    channel, node = Mock(), Mock()
    for count in (0, 2):
        node.count_publishers.return_value = count
        with pytest.raises(RuntimeError, match="冲突"):
            servo_input._forward(channel, node, "/one", NS(data="{}"))
    node.count_publishers.return_value = 1
    for data in ("", "x" * 65537, "速" * 21846):
        with pytest.raises(ValueError, match="长度"):
            servo_input._forward(channel, node, "/one", NS(data=data))
    channel.sendall.assert_not_called()
    servo_input._forward(channel, node, "/one", NS(data="x" * 65536))
    channel.sendall.assert_called_once_with(b"x" * 65536)


@pytest.mark.parametrize("cause", ["conflict", "oversized", "invalid_utf8", "ros", "socket"])
def test_callback_closes_once_and_ignores_all_later_messages(cause):
    node, channel = Mock(), Mock()
    node.count_publishers.return_value = 2 if cause == "conflict" else 1
    if cause == "ros":
        node.count_publishers.side_effect = RuntimeError("DDS error")
    if cause == "socket":
        channel.sendall.side_effect = socket.timeout()
    forward = servo_input._Forwarder(channel, node, "/one")
    packet = {"oversized": "x" * 65537, "invalid_utf8": "\ud800"}.get(cause, "{}")
    forward(NS(data=packet))
    for _ in range(10):
        forward(NS(data="{}"))
    assert forward.failed
    node.count_publishers.assert_called_once_with("/one")
    node.get_logger.return_value.error.assert_called_once()
    channel.shutdown.assert_called_once_with(socket.SHUT_WR)
    assert channel.sendall.call_count == int(cause == "socket")


def test_reader_fault_brakes_before_retiring_outside_base_lock(rig):
    p = start(rig)
    p._accept(message(rig.time))
    channel = p.receiver
    entered, release, inspected = Event(), Event(), Event()
    channel.read.return_value = b"{bad JSON"

    def close():
        entered.set()
        release.wait(3)

    def inspect():
        rig.base.dispatch("info", {})
        inspected.set()

    channel.close.side_effect = close
    worker = Thread(target=p._read, args=(channel,))
    worker.start()
    try:
        assert entered.wait(1)
        assert [w[:2] for w in rig.writes] == [(.03, .05), (0., 0.)]
        assert p.state == "paused" and p.receiver is None
        assert rig.base._driver.servo.call_count == 2
        inspector = Thread(target=inspect)
        inspector.start()
        assert inspected.wait(1)
        inspector.join(1)
    finally:
        release.set()
        worker.join(1)
    assert not worker.is_alive() and rig.base.servo_owner is p
    channel.close.assert_called_once()
    rig.odom._on_msg(odometry(rig.time))
    assert not p.stop()["ok"]  # same wall timestamp as the brake
    rig.time += 1
    rig.odom._on_msg(odometry(rig.time))
    assert p.stop()["ok"] and rig.base.servo_owner is None


def test_stop_during_handshake_fences_retired_start(rig, monkeypatch):
    entered, release, stopped = Event(), Event(), Event()
    old, current = Mock(), Mock()
    p = rig.plugin
    assert p.dispatch("config", {"dry_run": False})["ok"]
    results = []

    def delayed(topic):
        entered.set()
        release.wait(3)
        return old

    def replace():
        p.stop()
        stopped.set()

    monkeypatch.setattr(servo, "Input", delayed)
    pending = Thread(target=lambda: results.append(p.dispatch("start", {"input_topic": "/old"})))
    pending.start()
    try:
        assert entered.wait(1)
        stopper = Thread(target=replace)
        stopper.start()
        assert stopped.wait(1)
        stopper.join(1)
        monkeypatch.setattr(servo, "Input", lambda topic: current)
        assert p.dispatch("start", {"input_topic": "/new"})["dry_run"]
    finally:
        release.set()
        pending.join(1)
    assert not pending.is_alive() and not results[0]["ok"]
    old.close.assert_called_once()
    assert p.receiver is current and p.topic == "/new" and not rig.writes
    assert rig.base.servo_owner is None
