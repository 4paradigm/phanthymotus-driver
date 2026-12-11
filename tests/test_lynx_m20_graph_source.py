"""Tests of the legacy query and the optional ROS graph-to-Canvas stream."""
import json
import sys
import threading
from pathlib import Path
from types import SimpleNamespace

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT), str(ROOT / "deep_robotics" / "lynx_m20")]
from graph_source import GraphSource


class Message:
    data = ""


class Robot:
    def __init__(self):
        self.topics = [("/IMU", ["sensor_msgs/msg/Imu"])]
        self.nodes = [("driver", "/robot"), ("driver", "/robot")]
        self.reads = 0

    def get_topic_names_and_types(self):
        self.reads += 1
        return self.topics

    def get_node_names_and_namespaces(self):
        return self.nodes


class Core:
    def __init__(self):
        self.timers = []
        self.publishers = []
        self.values = []
        self.fail_create = self.fail_publish = False

    def create_publisher(self, msg_type, topic, qos):
        assert msg_type is Message and topic == "/robot_2/lynx_m20/ros_graph" and qos > 0
        def send(message):
            assert pub in self.publishers
            if self.fail_publish:
                raise RuntimeError("publish failed")
            self.values.append(json.loads(message.data))
        pub = SimpleNamespace(publish=send)
        self.publishers.append(pub)
        return pub

    def create_timer(self, seconds, callback):
        assert seconds > 0
        if self.fail_create:
            raise RuntimeError("timer unavailable")
        self.timers.append(callback)
        return callback

    def destroy_timer(self, timer):
        self.timers.remove(timer)

    def destroy_publisher(self, pub):
        self.publishers.remove(pub)


@pytest.fixture
def fixture():
    core, robot = Core(), Robot()
    return GraphSource(SimpleNamespace(core=core, robot=robot), "/robot_2/", string_type=Message), core, robot


def test_metadata_and_query_preserve_legacy_shape_without_start(fixture):
    graph, core, robot = fixture
    graph.start()
    meta = graph.get_tool()
    assert (meta["name"], meta["type"]) == ("ros_graph", "sensor")
    assert meta["topic_out"] == graph.dispatch("info", {})["topic_out"] == [
        {"topic": "/robot_2/lynx_m20/ros_graph", "format": "data/json"}]
    assert robot.reads == 0 and not core.publishers and not core.timers
    for action in ("ros_graph", "read", None):
        raw = graph.dispatch(action, {})
        assert raw == {"topics": robot.topics, "nodes": robot.nodes}
        assert raw["nodes"] is robot.nodes
    assert not core.values and graph.info()["sample_count"] == 0


def test_stream_idle_and_restart_leave_old_callbacks_harmless(fixture):
    graph, core, robot = fixture
    for _ in range(2):
        assert graph.dispatch("start", {})["data_status"] == "waiting_for_data"
    assert len(core.timers) == len(core.publishers) == 1
    old_tick = core.timers[0]
    old_tick()
    assert core.values == [{"topics": [["/IMU", ["sensor_msgs/msg/Imu"]]],
                            "nodes": [["driver", "/robot"], ["driver", "/robot"]]}]
    assert graph.info()["sample_count"] == 1 and graph.info()["data_status"] == "fresh"
    assert graph.dispatch("stop", {})["data_status"] == "idle"
    graph.dispatch("stop", {})
    assert not core.timers and not core.publishers
    graph.dispatch("start", {})
    old_tick()
    assert robot.reads == 1 and graph.info()["sample_count"] == 0
    core.timers[0]()
    assert len(core.values) == 2
    graph.stop()
    assert not core.timers and not core.publishers
    with pytest.raises(RuntimeError, match="closed"):
        graph.dispatch("start", {})


@pytest.mark.parametrize("topics,nodes", [
    (None, []), (["/x"], []), ([("/x", "std_msgs/msg/String")], []),
    ([("/x", [None])], []), ([("", [])], []), ([], ["node"]),
    ([], [("node", None)]), ([], [(7, "/")]),
])
def test_invalid_graph_is_not_published_and_recovers(fixture, topics, nodes):
    graph, core, robot = fixture
    graph.dispatch("start", {})
    robot.topics, robot.nodes = topics, nodes
    core.timers[0]()
    assert graph.info()["data_status"] == "error" and graph.info()["invalid_sample_count"] == 1
    assert not core.values
    robot.topics, robot.nodes = [], []
    core.timers[0]()
    assert core.values == [{"topics": [], "nodes": []}] and graph.info()["last_error"] is None


def test_ros_discovery_exception_failed_publish_staleness_and_recovery(fixture, monkeypatch):
    graph, core, robot = fixture
    t = [1.0]
    monkeypatch.setattr("graph_source.monotonic", lambda: t[0])
    graph.dispatch("start", {})
    with monkeypatch.context() as ctx:
        def broken():
            raise RuntimeError("ignored private DDS runtime details")
        ctx.setattr(robot, "get_topic_names_and_types", broken)
        core.timers[0]()
        assert graph.info()["last_error"] == "RuntimeError"
        with pytest.raises(RuntimeError):
            graph.dispatch("read", {})
    core.fail_publish = True
    core.timers[0]()
    assert graph.info()["invalid_sample_count"] == 2 and graph.info()["sample_count"] == 0
    core.fail_publish = False
    core.timers[0]()
    t[0] += 5.0
    assert graph.info()["data_status"] == "stale" and graph.info()["age_s"] == 5
    core.timers[0]()
    assert graph.info()["data_status"] == "fresh" and graph.info()["age_s"] == 0


def test_failed_timer_allocation_releases_publisher(fixture):
    graph, core, _ = fixture
    core.fail_create = True
    with pytest.raises(RuntimeError, match="unavailable"):
        graph.dispatch("start", {})
    assert not core.timers and not core.publishers and not graph.info()["active"]
    core.fail_create = False
    assert graph.dispatch("start", {})["active"]
    graph.stop()
    assert not core.timers and not core.publishers


@pytest.mark.parametrize("error", [False, True])
def test_stop_and_restart_during_discovery_never_publish_or_count_old_frame(fixture, monkeypatch, error):
    graph, core, robot = fixture
    entered, release = threading.Event(), threading.Event()
    original = robot.get_topic_names_and_types

    def slow():
        entered.set()
        if not release.wait(3):
            raise TimeoutError("test timed out")
        if error:
            raise RuntimeError("old scanner")
        return original()

    graph.dispatch("start", {})
    old_tick = core.timers[0]
    monkeypatch.setattr(robot, "get_topic_names_and_types", slow)
    thread = threading.Thread(target=old_tick)
    thread.start()
    try:
        assert entered.wait(2)
        graph.dispatch("stop", {})
        graph.dispatch("start", {})
    finally:
        release.set()
        thread.join(2)
    assert not thread.is_alive() and core.values == []
    assert graph.info()["sample_count"] == graph.info()["invalid_sample_count"] == 0
    monkeypatch.setattr(robot, "get_topic_names_and_types", original)
    core.timers[0]()
    assert len(core.values) == graph.info()["sample_count"] == 1
    graph.stop()

