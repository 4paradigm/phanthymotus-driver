"""Native pose, standard contract and passive WebSocket speed feedback."""

import asyncio
import json
import math
import threading
import time
from contextlib import contextmanager
from types import SimpleNamespace

import pytest
from aiohttp import web

from common.odom import parse_interface
from common.vendor_runtime import DriverBundle
from rokae.helios.battery import HeliosBattery
from rokae.helios.chassis_battery_pb2 import UiDatagram as ChassisFrame
from rokae.helios.chassis_pose_pb2 import UiDatagram
from rokae.helios.feedback import SharedStreamFeedback
from rokae.helios.odometry import HeliosOdometry, SpeedParser, chassis_feedback, parse_speed_frame
from rokae.helios.sdk_odometry import SdkOdometryClient
from rokae.helios.spatial_map import HeliosSpatialMap
from rokae.helios.spatial_state import ChassisMapState
from test_helios_joints import wait_for


CONFIG = {"battery_state_url": "ws://127.0.0.1/ws/AGVInfo"}


def frame(x=0, y=0, yaw=0, stamp=1000, speed=None):
    state = {"pose": {"x": x, "y": y, "theta": yaw}, "timeStamp": stamp}
    if speed is not None:
        state["speed"] = dict(zip(("vx", "vy", "w"), speed))
    return UiDatagram(current_state=state).SerializeToString()


def observe(plugin, x, y, yaw, stamp=1000, speed=None):
    stream = plugin.client.stream
    with stream._lock:
        stream._running = stream._connected = True
        stream._users.add(plugin.client)
        stream._latest["speed_feedback"] = (parse_speed_frame(frame(x, y, yaw, stamp, speed)),
                                            time.monotonic(), 1234567890000)


def test_wire_projection_speed_does_not_depend_on_map_pose():
    assert parse_speed_frame(frame() + b"\x78\x01") == {"source_stamp_ms": 1000, "speed": None}
    assert parse_speed_frame(b"\x42\x00") is None  # battery-only datagram
    assert parse_speed_frame(frame(stamp=0))["source_stamp_ms"] is None
    raw = UiDatagram(current_state={"timeStamp": 2, "speed": {"vx": 0.2}}).SerializeToString()
    assert parse_speed_frame(raw)["speed"] == [0.2, 0, 0]
    with pytest.raises(ValueError):
        parse_speed_frame(b"\xff")


def test_source_timestamp_replay_and_new_connection():
    parse = SpeedParser()
    assert parse(frame(stamp=10))
    assert parse(frame(stamp=10)) is None
    assert parse(frame(stamp=9)) is None
    assert parse(frame(stamp=11))
    parse.reset()
    assert parse(frame(stamp=1))


def native_pose(x=10, y=-4, yaw=0.6):
    pose = {"x": x, "y": y, "yaw": yaw, "stamp_ms": 1234567890005,
            "source_stamp_ns": 1234567890002000000}
    return SimpleNamespace(installed=True, snapshot=lambda: dict(pose),
                           start=lambda: None, stop=lambda: None)


def test_both_ports_preserve_vendor_pose_and_independent_velocity():
    card = HeliosOdometry(CONFIG, native=native_pose())
    display, standard = [], []
    card._publishers = [SimpleNamespace(publish=display.append),
                        SimpleNamespace(publish=standard.append)]
    card._message_type = SimpleNamespace
    observe(card, 50, 60, math.pi / 2, speed=(0.1, -0.02, 0.3))
    card._publish()
    value = json.loads(display[-1].data)
    sample = json.loads(standard[-1].data)
    assert value["position"] == [10, -4, None] and value["rpy"] == [None, None, 0.6]
    assert value["available"]
    assert sample["schema"] == "motus.odom/1" and sample["frame"] == "body"
    assert sample["twist"] == [0.1, -0.02, None, None, None, 0.3]
    assert sample["pose"]["position"] == {"x": 10, "y": -4, "z": 0.0}
    assert sample["pose"]["frame_id"].endswith("/odom")
    assert sample["pose"]["orientation"]["z"] == pytest.approx(math.sin(.3))
    assert sample["stamp_ms"] == 1234567890000
    assert sample["pose"]["stamp_ms"] == 1234567890005
    assert sample["vendor"]["pose_source_stamp_ns"] == 1234567890002000000
    interface = parse_interface(card.dispatch("info", {})["odom_interface"])
    assert interface.provides == ("vx", "vy", "wz") and interface.pose_drift == "unbounded"
    stream = card.client.stream
    with stream._lock:
        value, received, wall = stream._latest["speed_feedback"]
        stream._latest["speed_feedback"] = (value, received - 10, wall)
    expired = card.odom_payload(card.payload())
    assert expired["pose"] == sample["pose"] and expired["twist"] == [None] * 6


def test_missing_sdk_does_not_publish_map_localization_as_odom():
    native = SimpleNamespace(installed=False, snapshot=lambda: None)
    card = HeliosOdometry(CONFIG, native=native)
    observe(card, 100, 200, 0.6, speed=(0, 0, 0))
    value = card.payload()
    assert value["position"] is None and value["pose_state"] == "sdk_unavailable"
    sample = card.odom_payload(value)
    assert sample["pose"] is None and sample["twist"] == [0, 0, None, None, None, 0]
    assert parse_interface(card.dispatch("info", {})["odom_interface"]).pose_drift == "none"


def test_speed_presence_preserves_measured_zero_and_drops_bad_axes():
    assert parse_speed_frame(frame(speed=(0, 0, 0)))["speed"] == [0, 0, 0]
    assert parse_speed_frame(frame(speed=(float("nan"), 0.02, float("inf"))))["speed"] == [
        None, 0.02, None]
    assert parse_speed_frame(frame(stamp=0, speed=(1, 0, 1)))["speed"] is None
    # UiDatagram field 5 is control_speed. Its payload is never feedback.
    assert parse_speed_frame(b"\x2a\x00") is None


def test_sdk_reader_ignores_duplicate_and_malformed_observations():
    client = SdkOdometryClient(CONFIG, 1.0)

    async def read():
        pipe = asyncio.StreamReader()
        pose = {"x": 1.0, "y": -2.0, "yaw": 0.5, "source_stamp_ns": 200}
        for data in (pose, {**pose, "x": 9}, {**pose, "x": float("inf"), "source_stamp_ns": 201}):
            pipe.feed_data(b"MOTUS_ODOM " + json.dumps(data).encode() + b"\n")
        pipe.feed_eof()
        await client._read(SimpleNamespace(stdout=pipe))

    asyncio.run(read())
    assert client.snapshot()["x"] == 1.0
    assert client.snapshot()["source_stamp_ns"] == 200
    client.stop()
    assert client.snapshot() is None


def test_schema_and_independent_bundle_lifecycle():
    plugin = HeliosOdometry(CONFIG, "test_robot", native=native_pose())
    battery = HeliosBattery(CONFIG)
    bundle = DriverBundle([battery, plugin])
    tool = next(t for t in bundle.get_all_tools() if t["name"] == "loco_state")
    assert tool["type"] == "sensor" and not tool["multiInstance"]
    assert "configSchema" not in tool
    assert tool["topic_out"] == [
        {"topic": "/test_robot/loco/state", "format": "data/json"},
        {"topic": "/test_robot/state/odom", "format": "state/odom"},
    ]
    observe(plugin, 1, 2, .3, speed=(0, 0, 0))
    assert bundle.dispatch("loco_state", {})["data"]["available"]
    assert bundle.dispatch("loco_state", {"action": "info"})["topic_out"] == tool["topic_out"]
    assert bundle.dispatch("odometry", {}) is None
    bundle.dispatch("battery", {"action": "stop"})
    assert plugin.payload()["available"]
    with pytest.raises(ValueError):
        plugin.dispatch("move", {})
    for config in [{"odometry_publish_hz": 0}, {"odometry_publish_hz": 31},
                   {"odometry_stale_timeout_s": -1}]:
        with pytest.raises(ValueError):
            HeliosOdometry({**CONFIG, **config})


@contextmanager
def pose_server():
    state = {"mode": "valid", "connections": 0, "requests": [], "stamp": 100}
    ready = threading.Event()
    loop = asyncio.new_event_loop()

    async def handle(request):
        ws = web.WebSocketResponse()
        await ws.prepare(request)
        state["connections"] += 1
        try:
            while not ws.closed:
                await ws.send_bytes(state.get("chassis_frame", b"\x42\x00"))
                if state["mode"] == "valid":
                    state["stamp"] += 1
                    await ws.send_bytes(frame(1, 2, .3, state["stamp"], speed=(0, 0, 0)))
                elif state["mode"] == "close":
                    await ws.close()
                    break
                try:
                    msg = await ws.receive(timeout=.02)
                    if msg.type in (web.WSMsgType.TEXT, web.WSMsgType.BINARY):
                        state["requests"].append(msg.data)
                except asyncio.TimeoutError:
                    pass
        except (ConnectionError, RuntimeError):
            pass
        return ws

    async def setup():
        app = web.Application()
        app.router.add_get('/ws/AGVInfo', handle)
        runner = web.AppRunner(app)
        await runner.setup()
        site = web.TCPSite(runner, "127.0.0.1", 0)
        await site.start()
        state["url"] = f"ws://127.0.0.1:{site._server.sockets[0].getsockname()[1]}/ws/AGVInfo"
        state["runner"] = runner
        ready.set()

    def run():
        asyncio.set_event_loop(loop)
        loop.run_until_complete(setup())
        loop.run_forever()
        loop.close()

    worker = threading.Thread(target=run, daemon=True)
    worker.start()
    assert ready.wait(3)
    try:
        yield state
    finally:
        asyncio.run_coroutine_threadsafe(state["runner"].cleanup(), loop).result(timeout=5)
        loop.call_soon_threadsafe(loop.stop)
        worker.join(timeout=2)


def test_live_socket_is_passive_expires_on_unrelated_data_and_recovers():
    with pose_server() as server:
        client = SharedStreamFeedback(server["url"], {"speed_feedback": SpeedParser()}, binary=True,
                                      stale_timeout_s=.15, reconnect_delay_s=.05).view("speed_feedback", .15)
        plugin = HeliosOdometry(CONFIG, client=client, native=native_pose())
        try:
            plugin.dispatch("start", {})
            wait_for(lambda: plugin.payload()["available"])
            assert plugin.payload()["position"] == [10, -4, None]
            server["mode"] = "unrelated"
            wait_for(lambda: not plugin.payload()["available"])
            assert plugin.payload()["velocity"] == [None, None, None]
            wait_for(lambda: server["connections"] >= 2)
            server["mode"] = "valid"
            wait_for(lambda: plugin.payload()["available"])
            server["mode"] = "close"
            wait_for(lambda: not plugin.payload()["available"])
            server["mode"] = "valid"
            wait_for(lambda: plugin.payload()["available"])
            assert plugin.dispatch("stop", {})["state"] == "idle"
            assert plugin.payload()["available"]
            plugin.dispatch("start", {})
            wait_for(lambda: plugin.payload()["available"])
            assert plugin.payload()["position"] == [10, -4, None]
            assert server["requests"] == []
        finally:
            plugin.stop()


def chassis_frame():
    message = ChassisFrame()
    base = message.robot_base
    base.locate.update_time = 100
    base.locate.locate = 1
    base.locate.current_state.x = 0
    base.data_pool = json.dumps({"mapping": "0", "multi_battery_info": '[{"id":"1","soc":75}]'})
    return message


def test_chassis_localization_validity_and_replay():
    parse = ChassisMapState()
    msg = chassis_frame()
    loc = msg.robot_base.locate
    assert parse(frame()) is None
    assert parse(msg.SerializeToString()) == {"located": True, "mapping": False}
    assert parse(msg.SerializeToString()) is None
    msg.robot_base.data_pool = "{}"
    assert parse(msg.SerializeToString()) == {"located": True, "mapping": None}
    msg.robot_base.data_pool = '{"mapping":1}'
    assert parse(msg.SerializeToString()) == {"located": True, "mapping": True}
    loc.locate = 3
    assert not parse(msg.SerializeToString())["located"]
    loc.locate = 1
    loc.ClearField("current_state")
    loc.update_time += 1
    assert not parse(msg.SerializeToString())["located"]
    loc.current_state.theta = math.nan
    loc.update_time += 1
    assert not parse(msg.SerializeToString())["located"]
    loc.update_time = 0
    assert parse(msg.SerializeToString()) is None
    with pytest.raises(ValueError):
        parse(b"\xff")


@pytest.mark.parametrize("settings, deadline", [({}, 3), ({"location_stale_timeout_s": .5}, .5)])
def test_chassis_replay_expires_without_expiring_other_views(monkeypatch, settings, deadline):
    views = chassis_feedback({**CONFIG, **settings})
    location = views["chassis"]
    stream = location.stream
    stream._running = stream._connected = True
    stream._users.update(views.values())
    raw = chassis_frame().SerializeToString()
    monkeypatch.setattr(time, "monotonic", lambda: 10)
    assert stream._parse(raw) and location.snapshot()["available"]
    monkeypatch.setattr(time, "monotonic", lambda: 10 + deadline + .1)
    assert stream._parse(raw)
    assert location.snapshot()["state"] == "stale"
    assert views["batteries"].snapshot()["batteries"][0]["soc_pct"] == 75
    assert views["charger"].snapshot()["charger"]["soc_pct"] == 75
    stream._on_connect()
    assert not location.snapshot()["available"]
    assert stream._parse(raw) and location.snapshot()["available"]
    malformed = chassis_frame()
    malformed.robot_base.data_pool = "[]"
    assert stream._parse(malformed.SerializeToString() + frame(stamp=7, speed=(0.2, 0, 0)))
    assert views["speed_feedback"].snapshot()["speed_feedback"]["speed"] == [0.2, 0, 0]


def test_spatial_and_chassis_views_share_one_socket():
    with pose_server() as server:
        server["chassis_frame"] = chassis_frame().SerializeToString()
        views = chassis_feedback({"battery_state_url": server["url"]})
        battery, speed = views["batteries"], views["speed_feedback"]
        charger = views["charger"]
        sensor = HeliosSpatialMap({}, client=views["chassis"])
        try:
            battery.start()
            speed.start()
            charger.start()
            sensor.chassis.start()
            wait_for(lambda: all(view.snapshot()["available"] for view in views.values()))
            assert sensor.chassis.snapshot()["chassis"] == {"located": True, "mapping": False}
            assert server["connections"] == 1
            sensor.chassis.stop()
            assert sensor.chassis.snapshot()["state"] == "idle"
            assert charger.snapshot()["charger"]["soc_pct"] == 75
            assert battery.snapshot()["available"] and speed.snapshot()["available"]
        finally:
            sensor.stop()
            charger.stop()
            speed.stop()
            battery.stop()


def test_battery_and_loco_state_share_one_chassis_subscription():
    views = chassis_feedback(CONFIG)
    battery, speed = views["batteries"], views["speed_feedback"]
    stream = battery.stream
    assert speed.stream is stream
    started = []
    stream.start = lambda: started.append("start")
    stream.stop = lambda: started.append("stop")
    battery.start()
    speed.start()
    battery.stop()
    assert started == ["start", "start"]  # loco_state still holds the connection
    speed.stop()
    assert started[-1] == "stop"

    stream.acquire(speed)
    stream._running = stream._connected = True
    assert stream._parse(frame(stamp=5, speed=(0.1, 0, 0)))
    assert speed.snapshot()["speed_feedback"]["speed"] == [0.1, 0, 0]
    assert battery.snapshot()["state"] == "idle" and battery.snapshot()["batteries"] == []
