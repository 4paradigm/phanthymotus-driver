"""Go1 Navi preview contract. No SDK sockets, ROS graph or motion worker."""
import importlib
import json
import math
import multiprocessing
from pathlib import Path
import sys
import time
from types import SimpleNamespace

import pytest
import yaml


GO1 = Path(__file__).resolve().parents[1]
TOPIC = "/actucore/navi/cmd"


@pytest.fixture
def modules(monkeypatch):
    monkeypatch.syspath_prepend(str(GO1.parents[1]))
    monkeypatch.syspath_prepend(str(GO1))
    return SimpleNamespace(**{
        key: importlib.import_module(name) for key, name in {
            "main": "unitree.go1.main", "sdk": "go1_sdk_client", "proxy": "sdk_proxy",
            "sensors": "sensors", "preview": "common.control.navi_preview",
        }.items()
    })


@pytest.fixture
def client(modules, monkeypatch):
    monkeypatch.setattr(modules.sdk.Go1HighSdkClient, "_init_sdk", lambda self: None)
    return modules.sdk.Go1HighSdkClient()


def test_shipped_and_mounted_registration(modules, tmp_path, monkeypatch):
    monkeypatch.delenv("CONFIG_PATH", raising=False)
    config = modules.main._load_config()
    cards = yaml.safe_load((GO1 / "driver.yaml").read_text())["cards"]
    assert [c for c in cards if c["name"] == "loco_servo"] == [
        {"name": "loco_servo", "type": "actuator"}]
    assert config["plugins"]["loco_servo"]["enabled"] is True
    mounted = tmp_path / "config.yaml"
    monkeypatch.setenv("CONFIG_PATH", str(mounted))
    for entry, enabled in ((None, True), ({}, True), ({"enabled": False}, False),
                           ({"enabled": "false"}, False)):
        plugins = {"loco": {"enabled": False}}
        if entry is not None:
            plugins["loco_servo"] = entry
        mounted.write_text(yaml.safe_dump({"plugins": plugins}))
        bundle = modules.main.Go1Bundle(modules.main._load_config(), "offline", None, None)
        tools = bundle.get_all_tools()
        assert [t["name"] for t in tools] == (["loco_servo"] if enabled else [])
        if enabled:
            assert [p["format"] for p in tools[0]["topic_in"]] == ["control/velocity"]
            info = bundle.dispatch("loco_servo", {"action": "info"})
            assert info["state"] == "idle" and info["feedback"]["vx_m_s"] is None
            assert "footprint" not in info["control_interface"]
            assert info["control_interface"]["limits"]["upper"][1] > 0
    default = modules.main.Go1Bundle(config, "offline", None, None)
    assert [t["name"] for t in default.get_all_tools()].count("loco_servo") == 1


def test_preview_never_touches_motion_or_snapshot_rpc(modules, monkeypatch, client):
    listeners = {}

    def subscribe(topic, receive):
        listeners[topic] = receive
        return lambda: listeners.pop(topic)

    monkeypatch.setattr(modules.preview, "ros_subscription", lambda executor: subscribe)
    # All calls except reading the cache would be an error.
    class ReadOnly:
        velocity_feedback = client.velocity_feedback

        def __getattr__(self, name):
            pytest.fail("unexpected SDK call: " + name)

    bundle = modules.main.Go1Bundle({"plugins": {"loco_servo": {"enabled": True}}},
                                    "offline", None, ReadOnly())
    bundle.start_all()

    def call(action, **options):
        return bundle.dispatch("loco_servo", {"action": action, **options})

    assert call("start", input_topic=TOPIC, dry_run=False)["state"] == "error"
    assert call("start", input_topics=[TOPIC, "/second"])["state"] == "error"
    assert not listeners
    assert call("start", input_topics=[TOPIC])["state"] == "ready"
    stamp = time.time_ns() // 1_000_000
    msg = {"schema": "motus.control/1", "mode": "twist", "dof": 6, "seq": 1,
           "source": "mcp__actucore__navi", "stamp_ms": stamp, "obs_stamp_ms": stamp,
           "ttl_ms": 300, "values": [.05, -.04, 0, 0, 0, .1]}
    listeners[TOPIC](json.dumps(msg))
    client._parse_state({"velocity": [.0123456, -.035, 77.], "yawSpeed": -.092,
                         "mode": 2, "gaitType": 1}, time.monotonic())
    info = call("info")
    assert info["dry_run"] is True and info["physical_output"] is False
    assert info["accepted"] == 1 and info["preview"] == msg["values"]
    data = info["feedback"]
    assert data["status"] == "received" and data["sample_age_ms"] is None
    assert data["vx_m_s"] == .0123456 and data["vy_m_s"] == -.035
    assert data["wz_rad_s"] == -.092 and data["mode"] == 2 and data["gait_type"] == 1
    assert type(data["mode"]) is type(data["gait_type"]) is int
    assert data["estop"] is None and data["control_owner"] is None
    listeners[TOPIC](json.dumps(msg))
    assert call("info")["dropped"] == 1
    assert call("info")["rejected"] == 0
    assert call("info")["preview"] == msg["values"]
    listeners[TOPIC](json.dumps(dict(msg, seq=2, frame_id="map")))
    assert call("info")["rejected"] == 1
    assert call("info")["preview"] == [0.] * 6
    assert call("stop")["state"] == "idle" and not listeners
    bundle.stop_all()


@pytest.mark.parametrize("result,count,flag,valid", [
    (-1, 0, 0xee, False), (-3, 0, 0xee, False), (0, 0, 0xee, False),
    (1087, 0, 0xee, False), (1087, 1, 0xff, False), (1087, 1, 0xee, True),
])
def test_loop_receives_only_new_high_state(modules, client, result, count, flag, valid):
    class UDP:
        udpState = SimpleNamespace(RecvCount=0)
        sent = 0

        def Recv(self):
            self.udpState.RecvCount += count
            return result

        def GetRecv(self, state):
            state.update(levelFlag=flag, mode=2, gaitType=1, velocity=[.12, 0., 0.], yawSpeed=-.1)

        def SetSend(self, cmd):
            assert cmd.mode == 0 and cmd.velocity == [0., 0.] and cmd.yawSpeed == 0.

        def Send(self):
            self.sent += 1
            client._running = False

    client._udp = UDP()
    client._cmd = SimpleNamespace()
    client._state = {}
    client._running = True
    client._loop()
    assert client._udp.sent == 1
    assert client.snapshot()["fresh"] is valid
    assert client.diagnostics()["accessible"] is valid
    assert client.diagnostics()["recv_count"] == int(valid)
    assert client.velocity_feedback()["vx_m_s"] == (.12 if valid else None)


@pytest.mark.parametrize("counter, expected", [(None, 1), (SimpleNamespace(), 1),
                                                (SimpleNamespace(RecvCount=0), 0)])
def test_sdk_startup_reports_missing_receive_counter_once(modules, monkeypatch, capsys, counter, expected):
    # The SDK receives no packets. Its cached HighState must never appear fresh.
    udp = SimpleNamespace(InitCmdData=lambda cmd: None, Recv=lambda: 0,
                          GetRecv=lambda _: pytest.fail("read an unconfirmed cached packet"))
    if counter is not None:
        udp.udpState = counter
    fake = SimpleNamespace(UDP=lambda *args: udp, HighCmd=dict, HighState=dict)
    monkeypatch.setitem(sys.modules, "robot_interface", fake)
    sdk = modules.sdk.Go1HighSdkClient()
    assert sdk.available
    assert capsys.readouterr().out.count("udpState.RecvCount") == expected
    for _ in range(3):
        assert sdk._receive_state() is None
        sdk._read_udp_state()
    assert capsys.readouterr().out == ""
    assert not sdk.snapshot()["fresh"] and sdk.velocity_feedback()["status"] == "no_packet"
    assert sdk.diagnostics()["recv_count"] == 0


@pytest.mark.parametrize("raw, expected", [
    (0, 0), (2.0, 2), (255, 255), (None, None), (False, None), ("2", None),
    (-1, None), (256, None), (2.5, None), (math.nan, None), (math.inf, None),
])
def test_high_state_byte_enums_and_shared_cache(modules, client, raw, expected):
    client._parse_state({"mode": raw, "gaitType": raw}, time.monotonic())
    for data in (modules.sensors._build_loco_state(client.snapshot()), client.velocity_feedback()):
        for name in ("mode", "gait_type"):
            assert data[name] == expected and type(data[name]) is type(expected)
        json.dumps(data, allow_nan=False)


def test_busy_preview_cache_never_blocks_or_renews_the_previous_sample(client):
    client._parse_state({"velocity": [.1, 0., 0.]}, time.monotonic())
    assert client.diagnostics()["preview_write_drops"] == 0
    with client._velocity_cache._lock:
        client._parse_state({"velocity": [.2, 0., 0.]}, time.monotonic())
    assert client.diagnostics()["preview_write_drops"] == 1
    assert client.velocity_feedback()["vx_m_s"] == .1
    client._parse_state({"velocity": [.3, 0., 0.]}, time.monotonic())
    assert client.velocity_feedback()["vx_m_s"] == .3
    assert client.diagnostics()["preview_write_drops"] == 1


def test_incomplete_stale_and_invalid_feedback(modules, client):
    client._parse_state({"mode": 1, "gaitType": 1}, time.monotonic())
    snap = client.snapshot()
    state = modules.sensors._build_loco_state(snap)
    assert state["velocity_body_mps"] == {"forward": None, "lateral": None}
    assert state["yaw_speed_rad_s"] is None
    assert modules.sensors._speed_mag(snap["velocity"]) is None
    assert client.velocity_feedback()["issues"] == {
        "vx_m_s": "missing", "vy_m_s": "missing", "wz_rad_s": "missing"}
    client._parse_state({"velocity": [float("nan"), True, 3.], "yawSpeed": float("inf")},
                        time.monotonic())
    data = client.velocity_feedback()
    assert data["status"] == "incomplete" and set(data["issues"].values()) == {"invalid"}
    assert data["vx_m_s"] is data["vy_m_s"] is data["wz_rad_s"] is None
    json.dumps(data, allow_nan=False)
    client._parse_state({"velocity": [0., -.01], "yawSpeed": .001}, time.monotonic() - 1)
    assert not client.snapshot()["fresh"]
    stale = client.velocity_feedback()
    assert stale["receive_age_ms"] >= 1000 and stale["status"] == "stale"
    assert not stale["received_recently"] and stale["vy_m_s"] == -.01


def test_proxy_reads_shared_cache_without_rpc(modules):
    proxy = modules.proxy.SdkProxy.__new__(modules.proxy.SdkProxy)
    proxy._velocity_cache = modules.sdk.VelocityCache(multiprocessing.get_context("spawn"))
    proxy._proc = SimpleNamespace(is_alive=lambda: True)
    proxy.available = proxy._stopped = False
    assert proxy.velocity_feedback()["status"] == "sdk_unavailable"
    proxy.available = True
    assert proxy.velocity_feedback()["status"] == "no_packet"
    with proxy._velocity_cache._lock:
        assert proxy.velocity_feedback()["status"] == "busy"
        proxy._velocity_cache.update((time.monotonic(), .2, .1, .01, 2, 1))
    assert proxy.velocity_feedback()["vx_m_s"] is None
    proxy._velocity_cache.update((time.monotonic(), .2, .1, .01, 2, 1))
    assert proxy.velocity_feedback()["vx_m_s"] == .2
    assert type(proxy.velocity_feedback()["mode"]) is type(proxy.velocity_feedback()["gait_type"]) is int
    proxy._stopped = True
    assert proxy.velocity_feedback()["status"] == "worker_stopped"
