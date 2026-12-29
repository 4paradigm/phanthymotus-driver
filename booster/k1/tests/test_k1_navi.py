"""Offline K1 registration and SDK callbacks. No ROS installation or robot."""
import importlib.util
import json
from pathlib import Path
import sys
import time
from types import SimpleNamespace
from unittest.mock import MagicMock

import numpy as np
import pytest
import yaml


K1 = Path(__file__).resolve().parents[1]
CMD = "/actucore/navi/cmd"


@pytest.fixture
def k1(monkeypatch):
    monkeypatch.syspath_prepend(str(K1.parents[1]))
    monkeypatch.syspath_prepend(str(K1))
    monkeypatch.delenv("CONFIG_PATH", raising=False)
    from common import logsafe
    monkeypatch.setattr(logsafe, "install", lambda: None)
    pubs, subs, timers = {}, {}, {}

    class Node:
        def __init__(self, *a, **kw):
            pass

        def get_logger(self):
            return MagicMock()

        def create_timer(self, period, callback):
            timers[callback.__name__] = (period, callback)

        def create_publisher(self, kind, topic, qos):
            pubs[topic] = []
            return SimpleNamespace(publish=lambda m: pubs[topic].append(json.loads(m.data)))

        def create_subscription(self, kind, topic, cb, qos):
            subs[topic] = cb

        def destroy_node(self):
            pass

    for name in ("rclpy", "rclpy.executors", "rclpy.node", "rclpy.qos", "std_msgs",
                 "std_msgs.msg", "sensor_msgs", "sensor_msgs.msg"):
        monkeypatch.setitem(sys.modules, name, MagicMock())
    sys.modules["rclpy.node"].Node = Node
    sys.modules["std_msgs.msg"].String = SimpleNamespace

    def load(name):
        spec = importlib.util.spec_from_file_location(name, K1 / (name + ".py"))
        module = importlib.util.module_from_spec(spec)
        monkeypatch.setitem(sys.modules, name, module)
        spec.loader.exec_module(module)
        return module

    feedback = load("k1_feedback")
    load("device")
    main = load("main")
    return SimpleNamespace(main=main, cache=feedback, cfg=main._load_config(),
                           robot=MagicMock(), pubs=pubs, subs=subs, timers=timers)


def bundle(k1):
    k1.nodes = []
    executor = MagicMock(add_node=k1.nodes.append, remove_node=k1.nodes.remove,
                         get_nodes=lambda: list(k1.nodes))
    b = k1.main.K1DeviceBundle(k1.cfg, "kit", executor, k1.robot)
    b.start_all()
    return b


def servo(b, action, **args):
    return b.dispatch("loco_servo", {"action": action, **args})


def sample(**changes):
    defaults = dict(timestamp=time.time(), child_frame_id="base_link", frame_id="odom",
                    linear_velocity=np.array([.1, -.02, 0.]),
                    angular_velocity=np.array([0., 0., .05]))
    return SimpleNamespace(**(defaults | changes))


def test_manifest_and_default_bundle(k1):
    b = bundle(k1)
    manifest = yaml.safe_load((K1 / "driver.yaml").read_text(encoding="utf8"))
    assert {c["name"]: c["type"] for c in manifest["cards"]} == {
        t["name"]: t["type"] for t in b.get_all_tools()}
    assert "COPY k1_feedback.py" in (K1 / "Dockerfile").read_text(encoding="utf8")
    tool, = (x for x in b.get_all_tools() if x["name"] == "loco_servo")
    assert tool["topic_in"][0]["format"] == "control/velocity"
    assert k1.subs == {}
    assert servo(b, "info")["feedback"]["status"] == "missing"


@pytest.mark.parametrize("plugin,config,shown", [
    ("loco_servo", None, True), ("loco_servo", {}, True),
    ("loco_servo", {"enabled": False}, False),
    ("loco_servo", {"enabled": "false"}, False),
    ("loco", None, True), ("loco", {}, True),
    ("loco", {"enabled": False}, False),
    ("loco", {"enabled": "false"}, False), ("loco", {"enabled": 1}, False),
    ("loco", [], False),
])
def test_old_config_and_explicit_disable(k1, plugin, config, shown, capsys):
    if config is None:
        del k1.cfg["plugins"][plugin]
    else:
        k1.cfg["plugins"][plugin] = config
    b = bundle(k1)
    assert [t["name"] for t in b.get_all_tools()].count("loco_servo") == int(shown)
    assert (servo(b, "info") is not None) == shown
    if plugin == "loco":
        assert "loco" not in {t["name"] for t in b.get_all_tools()}
        log = capsys.readouterr().out
        assert ("plugins.loco.enabled" in log and "loco_servo" in log) == (not shown)


def test_no_state_or_robot(k1):
    k1.cfg["plugins"]["state"]["enabled"] = False
    b = bundle(k1)
    assert servo(b, "info")["feedback"]["status"] == "state_disabled"
    k1.robot.subscribe_odom.assert_not_called()
    k1.robot.subscribe_fall_down_state.assert_not_called()
    k1.cfg["plugins"]["state"]["enabled"] = True
    k1.robot = None
    feedback = servo(bundle(k1), "info")["feedback"]
    assert feedback["status"] == "disconnected"
    assert feedback["vx"] is feedback["vy"] is feedback["wz"] is None


def test_stream_preview_never_calls_robot(k1):
    b = bundle(k1)
    k1.robot.reset_mock()
    assert servo(b, "start", input_topics=[CMD, "/other"])["state"] == "error"
    assert servo(b, "start", input_topic=CMD, dry_run=False)["state"] == "error"
    assert not k1.subs
    before = list(k1.nodes)
    assert servo(b, "start", input_topic=CMD)["state"] == "ready"
    assert len(k1.nodes) == len(before) + 1
    now = time.time_ns() // 1_000_000
    command = dict(schema="motus.control/1", mode="twist", dof=6, source="mcp__actucore__navi",
                   seq=1, stamp_ms=now, obs_stamp_ms=now, ttl_ms=300,
                   values=[.2, -.1, 0, 0, 0, .5])
    k1.subs[CMD](SimpleNamespace(data=json.dumps(command)))
    info = servo(b, "info")
    assert info["dry_run"] is True and info["physical_output"] is False
    assert info["preview"] == [.1, -.1, 0, 0, 0, .15]
    assert info["feedback"]["vx"] is None
    assert servo(b, "pause")["state"] == "paused"
    assert servo(b, "resume")["state"] == "ready"
    assert servo(b, "stop")["state"] == "idle"
    assert k1.nodes == before
    assert k1.robot.mock_calls == []


def test_odom_outputs_and_native_axes(k1):
    k1.robot.subscribe_battery.side_effect = RuntimeError("sensor unavailable")
    b = bundle(k1)
    tool = next(x for x in b.get_all_tools() if x["name"] == "odom")
    info = b.dispatch("odom", {"action": "info"})
    assert info["topic_out"] == tool["topic_out"]
    first, second = info["topic_out"]
    assert (first["topic"], first["format"]) == ("/kit/state/odom", "data/json")
    assert (second["topic"], second["format"]) == ("/kit/navi/state/odom", "state/odom")
    assert info["odom_interface"]["provides"] == ["vx", "vy", "wz"]
    k1.robot.subscribe_odom.assert_called_once()
    k1.robot.subscribe_odom.call_args.args[0](sample())
    assert k1.pubs[first["topic"]][-1]["linear_velocity"] == [.1, -.02, 0.]
    period, tick = k1.timers["_publish_navi_odom"]
    assert info["odom_interface"]["rate_hz"] == 1 / period
    assert info["odom_interface"]["timing"] == {"stamp_source": "robot"}
    tick()
    tick()
    assert len(k1.pubs[second["topic"]]) == 1
    odom = k1.pubs[second["topic"]][-1]
    assert odom["schema"] == "motus.odom/1" and odom["frame"] == "body"
    assert odom["vendor"]["stamp_source"] == "robot"
    assert 0 <= odom["vendor"]["stamp_skew_ms"] <= 500
    assert odom["twist"] == [.1, -.02, None, None, None, .05]
    feedback = servo(b, "info")["feedback"]
    assert [feedback[k] for k in ("vx", "vy", "wz")] == [.1, -.02, .05]
    assert feedback["units"] == {"vx": "m/s", "vy": "m/s", "wz": "rad/s"}
    k1.robot.set_velocity.assert_not_called()


def test_no_substitute_time_on_unverifiable_robot_clock(k1, monkeypatch):
    cache = k1.cache.K1Feedback()
    cache.odom(sample())
    monkeypatch.setattr(k1.cache, "resolve_stamp_ms", lambda **kw: (
        kw["received_ms"], {"stamp_source": "received", "stamp_reason": "clock mismatch"}))
    result = cache.take_sample()
    assert result["stamp_ms"] == 0 and result["twist"] == [None] * 6
    assert result["vendor"]["status"] == "invalid_stamp"
    assert result["vendor"]["stamp_reason"] == "clock mismatch"
    assert "stamp_source" not in result["vendor"]
    assert set(result["vendor"]["axis_status"].values()) == {"invalid_stamp"}


def test_clock_skew_does_not_rejuvenate_an_old_velocity(k1):
    cache = k1.cache.K1Feedback()
    cache.odom(sample(timestamp=time.time() - 3))
    result = cache.take_sample()
    assert result["stamp_ms"] == 0 and result["twist"] == [None] * 6
    assert result["vendor"]["status"] == "stale"
    assert result["vendor"].get("stamp_source") != "received"


def test_legacy_lengths_are_independent_of_navi_velocity_shape(k1):
    b = bundle(k1)
    reading = sample(position=[1, 2], orientation=(0, 0, 0, 1, 2),
                     linear_velocity=np.array([.25, -.125]), angular_velocity=[0, 0, .1, .2])
    k1.robot.subscribe_odom.call_args.args[0](reading)
    old, = k1.pubs["/kit/state/odom"]
    assert old["position"] == [1, 2]
    assert old["orientation"] == [0, 0, 0, 1, 2]
    assert old["linear_velocity"] == [.25, -.125]
    assert old["angular_velocity"] == [0, 0, .1, .2]
    assert old["timestamp"] == reading.timestamp
    k1.timers["_publish_navi_odom"][1]()
    new, = k1.pubs["/kit/navi/state/odom"]
    assert new["twist"] == [None] * 6
    assert servo(b, "info")["feedback"]["axis_status"] == dict.fromkeys(("vx", "vy", "wz"), "invalid")
    k1.robot.set_velocity.assert_not_called()


def test_legacy_preserves_integers_and_masks_invalid_elements_in_place(k1):
    cache = k1.cache.K1Feedback()
    exact = 2**53 + 1
    old = cache.odom(sample(position=np.array([exact, 1, 2], dtype=np.int64),
                            orientation=[1, np.nan, None, np.inf, -np.inf],
                            linear_velocity=[None, .5, -np.inf], angular_velocity=[0, 0, .125]))
    wire = json.loads(json.dumps(old, allow_nan=False))
    assert wire["position"] == [exact, 1, 2] and type(wire["position"][0]) is int
    assert wire["orientation"] == [1, None, None, None, None]
    assert wire["linear_velocity"] == [None, .5, None]
    assert cache.take_sample()["twist"] == [None, .5, None, None, None, .125]


def test_legacy_absent_or_null_fields_do_not_fabricate_values(k1):
    cache = k1.cache.K1Feedback()
    old = cache.odom(SimpleNamespace(timestamp=time.time(), frame_id="odom", child_frame_id="base_link",
                                    linear_velocity=None, position=[True, "0", 3]))
    assert old["position"] == [None, None, 3]
    assert old["orientation"] == old["linear_velocity"] == old["angular_velocity"] == []
    assert cache.info()["axis_status"] == dict.fromkeys(("vx", "vy", "wz"), "missing")
    assert cache.take_sample()["twist"] == [None] * 6


@pytest.mark.parametrize("updates,expected,status", [
    ({"linear_velocity": None}, [None, None, .05], ["missing", "missing", "ok"]),
    ({"angular_velocity": None}, [.1, -.02, None], ["ok", "ok", "missing"]),
    ({"linear_velocity": [0, None, 0]}, [0, None, .05], ["ok", "missing", "ok"]),
    ({"linear_velocity": [np.nan, .2, 0]}, [None, .2, .05], ["invalid", "ok", "ok"]),
    ({"angular_velocity": [0, 0, np.inf]}, [.1, -.02, None], ["ok", "ok", "invalid"]),
    ({"linear_velocity": [True, "0", 0]}, [None, None, .05], ["invalid", "invalid", "ok"]),
    ({"linear_velocity": [1, 2]}, [None, None, .05], ["invalid", "invalid", "ok"]),
])
def test_bad_vectors(k1, updates, expected, status):
    cache = k1.cache.K1Feedback()
    legacy = cache.odom(sample(**updates))
    odom = cache.take_sample()
    info = cache.info()
    assert [odom["twist"][i] for i in (0, 1, 5)] == expected
    assert [info["axis_status"][a] for a in ("vx", "vy", "wz")] == status
    json.dumps([legacy, odom, info], allow_nan=False)


@pytest.mark.parametrize("updates,status", [
    ({"timestamp": None}, "invalid_stamp"), ({"timestamp": float("nan")}, "invalid_stamp"),
    ({"timestamp": 2.}, "invalid_stamp"), ({"timestamp": 9e10}, "invalid_stamp"),
    ({"timestamp": 1600000000.}, "stale"), ({"child_frame_id": "map"}, "unverified_frame"),
    ({"child_frame_id": "warmup"}, "unverified_frame"),
])
def test_untrusted_samples(k1, updates, status):
    cache = k1.cache.K1Feedback()
    cache.odom(sample(**updates))
    odom = cache.take_sample()
    assert odom["twist"] == [None] * 6
    assert cache.info()["status"] == status


@pytest.mark.parametrize("parent,child", [
    ("base_link", "base_link"), ("base_footprint", "base_footprint"),
    ("/base_link", "base_link"),
])
def test_frame_conflict_preserves_legacy_only(k1, parent, child):
    b = bundle(k1)
    read = k1.robot.subscribe_odom.call_args.args[0]
    read(SimpleNamespace(timestamp=time.time(), frame_id=parent, child_frame_id=child,
                         linear_velocity=[.2, .1, 0], angular_velocity=[0, 0, .1]))
    report = servo(b, "info")["feedback"]
    assert report["status"] == "frame_conflict"
    assert report["axis_status"] == dict.fromkeys(("vx", "vy", "wz"), "frame_conflict")
    assert report["vx"] is report["vy"] is report["wz"] is None
    old = k1.pubs["/kit/state/odom"][-1]
    assert old["frame_id"] == parent and old["child_frame_id"] == child
    assert old["linear_velocity"] == [.2, .1, 0] and old["angular_velocity"] == [0, 0, .1]
    k1.timers["_publish_navi_odom"][1]()
    new = k1.pubs["/kit/navi/state/odom"][-1]
    assert new["twist"] == [None] * 6 and new["stamp_ms"] == 0
    assert new["vendor"]["status"] == "frame_conflict"
    k1.robot.set_velocity.assert_not_called()


def test_future_frame_never_becomes_valid_while_waiting_for_timer(k1, monkeypatch):
    clock = SimpleNamespace(time=lambda: 1800000000., monotonic=lambda: 1.)
    monkeypatch.setattr(k1.cache, "time", clock)
    cache = k1.cache.K1Feedback()
    cache.odom(sample(timestamp=clock.time() + .125))
    assert cache.info()["status"] == "invalid_stamp"
    clock.time = lambda: 1800000000.25
    clock.monotonic = lambda: 1.25
    assert cache.info()["status"] == "invalid_stamp"
    pending = cache.take_sample()
    assert pending["twist"] == [None] * 6 and pending["stamp_ms"] == 0
    cache.odom(sample(timestamp=clock.time()))
    assert cache.info()["status"] == "ok"
    assert cache.take_sample()["twist"] == [.1, -.02, None, None, None, .05]


def test_replay_and_aging_after_receipt(k1, monkeypatch):
    clock = SimpleNamespace(time=lambda: 1800000000., monotonic=lambda: 1.)
    monkeypatch.setattr(k1.cache, "time", clock)
    cache = k1.cache.K1Feedback()
    reading = sample(timestamp=clock.time() - .125)
    cache.odom(reading)
    cache.fall(SimpleNamespace(state="normal", timestamp=clock.time()))
    assert cache.info()["sample_age_ms"] == 125
    clock.monotonic = lambda: 1.6
    assert cache.info()["status"] == "stale" and cache.info()["wz"] is None
    assert cache.info()["fall_down"]["fallen"] is None
    assert cache.take_sample()["twist"] == [None] * 6
    for old, reason in [(reading, "duplicate"),
                        (sample(timestamp=reading.timestamp, linear_velocity=[0, 0, 0]), "conflict"),
                        (sample(timestamp=reading.timestamp - .01), "out_of_order")]:
        cache.odom(old)
        odom = cache.take_sample()
        assert odom["twist"] == [None] * 6
        assert cache.info()["status"] == reason


@pytest.mark.parametrize("state,fallen", [
    ("normal", False), ("falling", None), ("fallen", True),
    ("getting_up", None), ("unknown", None),
])
def test_fall_state_from_real_field(k1, state, fallen):
    b = bundle(k1)
    k1.robot.subscribe_fall_down_state.call_args.args[0](SimpleNamespace(
        state=state, has_fallen=state == "fallen", timestamp=time.time()))
    report = servo(b, "info")["feedback"]["fall_down"]
    assert report["state"] == state and report["fallen"] is fallen
    assert k1.pubs["/kit/state/fall_down_state"][-1]["fallen"] is fallen
    k1.robot.set_velocity.assert_not_called()
