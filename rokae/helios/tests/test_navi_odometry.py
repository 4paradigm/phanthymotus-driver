"""Driver-scoped Navi preview checks using synthetic Helios telemetry."""

import asyncio
import json
import math
import time
from pathlib import Path
from types import SimpleNamespace

import pytest

from common.vendor_runtime import DriverBundle, load_config
from rokae.helios.chassis_pose_pb2 import UiDatagram
from rokae.helios.odometry import HeliosOdometry, chassis_feedback, odometry_cards, parse_speed_frame
from rokae.helios.sdk_odometry import SdkOdometryClient


CONFIG = {"battery_state_url": "ws://127.0.0.1/ws/AGVInfo"}
DRIVER = Path(__file__).resolve().parents[1]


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


def native_pose(x=10, y=-4, yaw=0.6):
    pose = {"x": x, "y": y, "yaw": yaw, "stamp_ms": 1234567890005,
            "source_stamp_ns": 1234567890002000000}
    return SimpleNamespace(installed=True, snapshot=lambda: dict(pose),
                           start=lambda: None, stop=lambda: None)


def test_sdk_reader_rejects_boolean_and_text_pose_fields():
    client = SdkOdometryClient(CONFIG, 1.0)

    async def read():
        pipe = asyncio.StreamReader()
        pose = {"x": 1.0, "y": -2.0, "yaw": 0.5, "source_stamp_ns": 200}
        for data in (pose, {**pose, "x": 9}, {**pose, "x": float("inf"), "source_stamp_ns": 201},
                     {**pose, "x": True, "yaw": False, "source_stamp_ns": 202},
                     {**pose, "x": "8", "source_stamp_ns": 203}):
            pipe.feed_data(b"MOTUS_ODOM " + json.dumps(data).encode() + b"\n")
        pipe.feed_eof()
        await client._read(SimpleNamespace(stdout=pipe))

    asyncio.run(read())
    assert client.snapshot()["x"] == 1.0
    assert client.snapshot()["source_stamp_ns"] == 200
    client.stop()
    assert client.snapshot() is None


@pytest.mark.parametrize("setting,expected", [
    ("bundled", True), ("legacy", True), ({}, True), ({"enabled": False}, False),
    ({"enabled": "false"}, False), (False, False), (None, False),
])
def test_navi_preview_registration(monkeypatch, setting, expected):
    monkeypatch.delenv("CONFIG_PATH", raising=False)
    config = load_config(str(DRIVER / "main.py"))
    if setting == "legacy":
        config.pop("loco_servo")
    elif setting != "bundled":
        config["loco_servo"] = setting
    bus = SimpleNamespace(executor_core=object(), ctx_core=object())
    client = chassis_feedback(config)["speed_feedback"]
    bundle = DriverBundle(odometry_cards(config, "test_robot", bus, client=client))
    tools = bundle.get_all_tools()
    assert [tool["name"] for tool in tools] == (["loco_state", "loco_servo"] if expected else ["loco_state"])
    if expected:
        assert [port["format"] for port in tools[-1]["topic_in"]] == ["control/velocity"]
        assert "footprint" not in bundle.dispatch("loco_servo", {"action": "info"})["control_interface"]
    else:
        assert bundle.dispatch("loco_servo", {"action": "info"}) is None
    assert not client.stream._users


def test_preview_uses_only_the_core_subscription_and_cached_observations(monkeypatch):
    bus = SimpleNamespace(executor_core=object(), ctx_core=object())
    active = {}

    def ros_subscription(executor, context):
        assert (executor, context) == (bus.executor_core, bus.ctx_core)

        def subscribe(topic, receive):
            active[topic] = receive
            return lambda: active.pop(topic)

        return subscribe

    monkeypatch.setattr("rokae.helios.odometry.ros_subscription", ros_subscription)
    client = chassis_feedback(CONFIG)["speed_feedback"]
    odom, preview = odometry_cards(CONFIG, "test_robot", bus, client=client)
    odom._native = native_pose()
    bundle = DriverBundle([odom, preview])

    def call(action, **args):
        return bundle.dispatch("loco_servo", {"action": action, **args})

    topic = "/actucore/navi/cmd"
    preview.start()
    assert call("info")["feedback"]["state"] == "idle"
    assert call("start", input_topics=[topic, "/other"])["state"] == "error"
    assert call("start", input_topic=topic, dry_run=False)["state"] == "error"
    assert not active
    assert call("start", input_topic=topic)["state"] == "ready"
    assert not client.stream._users
    observe(odom, 90, 80, 0, speed=(.02, -.03, 0))
    now = time.time_ns() // 1_000_000
    active[topic](json.dumps({"schema": "motus.control/1", "source": "mcp__actucore__navi",
                              "mode": "twist", "dof": 6, "seq": 1, "values": [.2, 0, 0, 0, 0, .1],
                              "stamp_ms": now, "obs_stamp_ms": now, "ttl_ms": 200}))
    info = call("info")
    assert info["accepted"] == 1 and info["dry_run"] and info["physical_output"] is False
    assert info["input_topic"] == topic and info["topic_in"] == [{"format": "control/velocity", "topic": topic}]
    assert info["preview"] == [.1, 0, 0, 0, 0, .1]
    assert info["control_interface"]["limits"]["upper"][1] == 0
    feedback = info["feedback"]
    assert feedback["available"] and feedback["state"] == "online"
    assert [feedback[k] for k in ("vx", "vy", "wz")] == [.02, -.03, 0]
    assert feedback["units"] == {"vx": "m/s", "vy": "m/s", "wz": "rad/s"}
    assert feedback["source_stamp_ms"] == 1000 and feedback["received_at_ms"] == 1234567890000
    assert 0 <= feedback["age_ms"] <= feedback["stale_after_ms"] == 1000
    assert feedback["pose"]["x_m"] == 10 and feedback["pose"]["yaw_rad"] == .6
    assert feedback["pose"]["received_at_ms"] == 1234567890005
    assert call("stop")["state"] == "idle"
    assert not active and client.stream._users == {client}


def test_preview_hides_expired_speed_and_preserves_independent_pose():
    card = HeliosOdometry(CONFIG, native=native_pose())
    stream = card.client.stream
    stream._running = stream._connected = True
    stream._users.add(card.client)
    assert stream._parse(frame(stamp=10, speed=(.2, .3, -.1)))
    sample, ts, wall = stream._latest["speed_feedback"]
    stream._latest["speed_feedback"] = (sample, ts - 10, wall)
    assert stream._parse(frame(stamp=10, speed=(0, 0, 0))) is None
    assert stream._parse(b"\x2a\x00") is None  # control_speed cannot refresh measured velocity
    stale = card.preview_feedback()
    assert stale["state"] == "stale" and stale["age_ms"] >= 10000
    assert not stale["available"] and stale["vx"] is stale["vy"] is stale["wz"] is None
    assert stale["pose"]["state"] == "online"
    assert stream._parse(frame(stamp=11, speed=(0, 0, 0)))
    assert card.preview_feedback()["available"]
    stream._connected = False
    assert card.preview_feedback()["state"] == "reconnecting"
    assert card.preview_feedback()["vx"] is None


@pytest.mark.parametrize("second,conflicts", [
    ((.3, 0, 0), ["vx"]), ((0, -.2, .1), ["vy", "wz"]), ((0, 0, float("nan")), ["wz"]),
    (None, ["vx", "vy", "wz"]),
])
def test_same_stamp_conflict_revokes_speed_until_a_newer_sample(second, conflicts):
    client = chassis_feedback(CONFIG)["speed_feedback"]
    stream = client.stream
    stream._running = stream._connected = True
    stream._users.add(client)
    bus = SimpleNamespace(executor_core=object(), ctx_core=object())
    odom, preview = odometry_cards(CONFIG, "test_robot", bus, client=client)
    odom._native = native_pose()
    bundle = DriverBundle([odom, preview])
    original = frame(stamp=1000, speed=(0, 0, 0))
    assert stream._parse(original)
    received = stream._latest[client.key][1:]
    assert stream._parse(original) is None
    assert odom.preview_feedback()["available"] and stream._latest[client.key][1:] == received
    assert stream._parse(frame(stamp=1000, speed=second)) is None
    for duplicate in (original, frame(stamp=1000, speed=second), frame(stamp=999, speed=(0, 0, 0)),
                      frame(stamp=0, speed=(.1, .2, .3))):
        assert stream._parse(duplicate) is None
        feedback = bundle.dispatch("loco_servo", {"action": "info"})["feedback"]
        assert feedback["state"] == "conflict" and not feedback["available"]
        assert not client.snapshot()["available"]
        assert feedback["vx"] is feedback["vy"] is feedback["wz"] is None
        assert feedback["conflict_axes"] == conflicts and feedback["source_stamp_ms"] == 1000
        assert stream._latest[client.key][1:] == received
        standard = odom.odom_payload(odom.payload())
        assert standard["twist"] == [None] * 6 and standard["vendor"]["speed_state"] == "conflict"
        assert standard["pose"]["position"]["x"] == 10
    assert stream._parse(frame(stamp=1001, speed=(.1, 0, 0)))
    fresh = odom.preview_feedback()
    assert fresh["state"] == "online" and fresh["available"] and fresh["vx"] == .1
    assert fresh["conflict_axes"] == []
    assert stream._parse(frame(stamp=1001, speed=(.2, 0, 0))) is None
    assert odom.preview_feedback()["state"] == "conflict"
    stream._on_connect()
    assert not odom.preview_feedback()["available"]
    assert stream._parse(frame(stamp=1, speed=(0, 0, 0)))
    assert odom.preview_feedback()["vx"] == 0


def test_preview_invalid_frame_cannot_leave_the_previous_speed_online():
    card = HeliosOdometry(CONFIG, native=native_pose())
    stream = card.client.stream
    stream._running = stream._connected = True
    stream._users.add(card.client)
    assert stream._parse(frame(stamp=1, speed=(0, 0, 0)))
    with pytest.raises(ValueError):
        stream._parse(b"\x42\x00")  # bad battery JSON, independent of the speed sample
    assert card.preview_feedback()["available"]
    with pytest.raises(ValueError):
        stream._parse(b"\xff")
    feedback = card.preview_feedback()
    assert feedback["state"] == "invalid" and not feedback["available"]
    assert feedback["vx"] is feedback["vy"] is feedback["wz"] is None
    assert stream._parse(frame(stamp=1, speed=(0, 0, 0))) is None
    assert card.preview_feedback()["state"] == "invalid"
    assert stream._parse(frame(stamp=2, speed=(0, 0, 0)))
    assert card.preview_feedback()["available"]


@pytest.mark.parametrize("stamp,speed,state,axes", [
    (10, None, "missing_speed", (None, None, None)),
    (0, (.1, .2, .3), "invalid_timestamp", (None, None, None)),
    (10, (float("inf"), -.2, float("nan")), "invalid_axis", (None, -.2, None)),
    (10, (0, 0, 0), "online", (0, 0, 0)),
])
def test_preview_axis_diagnostics_without_vmr(stamp, speed, state, axes):
    card = HeliosOdometry(CONFIG, native=SimpleNamespace(installed=False, snapshot=lambda: None))
    observe(card, 90, 80, 0, stamp, speed)
    feedback = card.preview_feedback()
    assert feedback["state"] == state and feedback["available"] == (state == "online")
    assert tuple(feedback[k] for k in ("vx", "vy", "wz")) == axes
    assert feedback["invalid_axes"] == (["vx", "wz"] if state == "invalid_axis" else [])
    odom = card._snapshot()
    assert (*odom["velocity"][:2], odom["yaw_speed"]) == axes
    assert odom["speed_state"] == ("online" if state == "online" else "unavailable")
    assert not odom["available"]  # No native pose in this fixture.
    assert feedback["pose"]["state"] == "sdk_unavailable" and feedback["pose"]["x_m"] is None
    json.dumps(feedback, allow_nan=False)
