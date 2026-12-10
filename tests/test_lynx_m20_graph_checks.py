"""Canvas contracts and bounded lifecycle tests without a DDS daemon or hardware."""
import json
import sys
import threading
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT), str(ROOT / "deep_robotics/lynx_m20")]
from graph_checks import GraphCheck, NAMES

DEFAULT = "/bench/lynx_m20/ros_graph"
REMAP = "/other/robot/graph"
IMU = "sensor_msgs/msg/Imu"
TEXT = "std_msgs/msg/String"


class String:
    def __init__(self, data=""):
        self.data = data


class Publisher:
    def __init__(self, typ, topic, qos):
        self.typ, self.topic, self.qos = typ, topic, qos
        self.values = []
        self.fail = False

    def publish(self, sample):
        assert isinstance(sample, self.typ)
        if self.fail:
            raise RuntimeError("fixture: publisher unavailable")
        self.values.append(json.loads(sample.data))


class Core:
    def __init__(self):
        self.pub, self.sub, self.freed = [], [], []
        self.graph = []
        self.reject_subscription = False

    def get_topic_names_and_types(self):
        return self.graph

    def create_publisher(self, typ, path, qos):
        p = Publisher(typ, path, qos)
        self.pub.append(p)
        return p

    def create_subscription(self, typ, path, cb, qos):
        if self.reject_subscription:
            raise RuntimeError("fixture: subscription creation unavailable")
        value = (typ, path, cb, qos)
        self.sub.append(value)
        return value

    def destroy_subscription(self, subscription):
        assert subscription in self.sub and subscription not in self.freed
        self.freed.append(subscription)

    def destroy_publisher(self, publisher):
        assert publisher in self.pub and publisher not in self.freed
        self.freed.append(publisher)


def make(name=NAMES[1], topics=None):
    node = Core()
    t = [200.]
    card = GraphCheck(node, "bench", name, {} if topics is None else topics,
                      string_type=String, input_qos="best_effort_fixture", clock=lambda: t[0])
    return card, node, t


def frame(*topics, nodes=None):
    return String(json.dumps({"topics": list(topics), "nodes": [["graph_fan", "/bench"]] if nodes is None else nodes}))


@pytest.mark.parametrize("name", NAMES)
def test_canvas_infers_path_before_start_and_is_read_only(name):
    c, n, _ = make(name)
    c.start()
    tool = c.get_tool()
    assert tool["name"] == name and tool["type"] == "processor" and tool["multiInstance"] is False
    assert tool["topic_in"][0]["format"] == tool["topic_out"][0]["format"] == "data/json"
    for action in ("info", "configure", "read"):
        idle = c.dispatch(action, {"instance_id": "card-1", "input_topic": ""})
        assert idle["source_topic"] == DEFAULT and idle["state"] == "idle"
        for args in ({"input_topic": REMAP}, {"input_topics": [REMAP]},
                     {"input_topic": REMAP, "input_topics": [REMAP]}):
            v = c.dispatch(action, {"instance_id": "card-1", **args})
            assert v["topic_in"] == [{"format": "data/json", "topic": REMAP}]
            assert v["topic_out"] == [{"format": "data/json", "topic": REMAP + "/" + name}]
            assert v["active_input_topic"] is None
    assert not n.pub and not n.sub


@pytest.mark.parametrize("args", [
    {}, {"input_topic": ""}, {"input_topic": None}, {"input_topic": "/"}, {"input_topic": "relative"},
    {"input_topic": "/n/9topic"}, {"input_topic": "/n/foo-bar"}, {"input_topic": "/n//t"},
    {"input_topic": "/n/t/"}, {"input_topic": "~/_"}, {"input_topic": "/n/{ns}"},
    {"input_topics": []}, {"input_topics": "/x"}, {"input_topics": ["/a", "/b"]},
    {"input_topic": "/x", "input_topics": ["/y"]}, {"input_topic": "/x", "input_topics": None},
    {"input_topic": "/graph_sdk_contract"}, {"input_topic": DEFAULT + "/graph_topic_changes"},
    {"input_topic": "/" + "x" * 247},
])
def test_start_requires_one_legal_explicit_wire(args):
    c, n, _ = make()
    with pytest.raises(ValueError):
        c.dispatch("start", args)
    assert not n.pub and not n.sub


def test_incompatible_discovered_types_block_wrong_wire_and_compatible_unseen_wires_work():
    c, n, _ = make()
    for types in (["sensor_msgs/msg/Image"], [TEXT, "sensor_msgs/msg/Imu"]):
        n.graph = [(REMAP, types)]
        with pytest.raises(ValueError, match="std_msgs"):
            c.dispatch("start", {"input_topic": REMAP})
    assert not n.pub and not n.sub
    good = "/graph_topic_changes/compatible_snapshot"
    n.graph = [(good, [TEXT])]
    c.dispatch("start", {"input_topic": good})
    assert n.pub[-1].topic == good + "/" + NAMES[1]
    c.dispatch("stop", {})
    c.dispatch("start", {"input_topic": DEFAULT})
    assert n.sub[-1][1] == DEFAULT


def test_configured_sdk_roles_absent_mismatch_and_graph_scope():
    c, n, _ = make(NAMES[0], {"imu": "/opt/remapped_imu"})
    c.dispatch("start", {"input_topic": DEFAULT})
    n.sub[0][2](frame(("/IMU", [IMU]), ("/opt/remapped_imu", [IMU]),
                      ("/GPS", ["example_msgs/msg/Unknown"]), ("/ODOM", ["nav_msgs/msg/Odometry", TEXT])))
    envelope = n.pub[0].values[-1]
    assert envelope["source_card"] == "ros_graph" and envelope["source_topic"] == DEFAULT
    r = envelope["result"]
    assert r["checks"] == {"/opt/remapped_imu": "match", "/GPS": "type_mismatch",
                           "/JOINTS_DATA": "absent", "/ODOM": "type_mismatch"}
    assert r["expected_types"]["/GPS"] == ["drdds/msg/NavSat"]
    assert r["observed_types"]["/ODOM"] == ["nav_msgs/msg/Odometry", TEXT]
    assert r["observed_types"]["/JOINTS_DATA"] == []
    assert r["role_checks"]["imu"]["topic"] == "/opt/remapped_imu"
    assert r["discovery_only"] and "subscriptions" in r["discovery_scope"]


@pytest.mark.parametrize("types,expected_role", [([IMU], "match"), ([IMU, "drdds/msg/NavSat"], "type_mismatch")])
def test_same_path_for_two_roles_preserves_each_expected_type(types, expected_role):
    c, n, _ = make(NAMES[0], {"imu": "/shared", "gps": "/shared"})
    c.dispatch("start", {"input_topic": REMAP})
    n.sub[0][2](frame(("/shared", types)))
    msg = n.pub[0].values[-1]
    assert msg["source_card"] is None and msg["source_topic"] == REMAP
    r = msg["result"]
    assert r["checks"]["/shared"] == "type_mismatch" and r["config_conflicts"] == ["/shared"]
    assert r["role_checks"]["imu"] == {"topic": "/shared", "expected_type": IMU, "status": expected_role}
    assert r["role_checks"]["gps"]["expected_type"] == "drdds/msg/NavSat"
    assert r["role_checks"]["gps"]["status"] == "type_mismatch"
    assert len(r["role_checks"]) == 4


def test_name_difference_deduplicates_ignores_reordered_types_and_accepts_real_empty_graph():
    c, n, t = make()
    c.dispatch("start", {"input_topic": REMAP})
    cb = n.sub[-1][2]
    cb(frame(("/b", [TEXT]), ("/a", [TEXT]), ("/b", [IMU])))
    cb(frame(("/z", [TEXT]), ("/m", [TEXT]), ("/b", [IMU, TEXT])))
    cb(frame(nodes=[]))
    rows = [v["result"] for v in n.pub[0].values]
    assert rows == [
        {"baseline_only": True, "topic_count": 2, "added": [], "removed": []},
        {"baseline_only": False, "topic_count": 3, "added": ["/m", "/z"], "removed": ["/a"]},
        {"baseline_only": False, "topic_count": 0, "added": [], "removed": ["/b", "/m", "/z"]},
    ]
    assert c.dispatch("info", {})["data_status"] == "fresh"
    t[0] += 6
    assert c.dispatch("info", {})["data_status"] == "stale"


@pytest.mark.parametrize("raw", [
    "not JSON", "[]", '{"topics": [], "nodes": null}', '{"data":{}}',
    '{"topics": [], "topics": [], "nodes": []}', '{"topics": [], "nodes": [], "meta": NaN}',
    '{"topics": [["relative", ["std_msgs/msg/String"]]], "nodes": []}',
    '{"topics": [["/x", []]], "nodes": []}', '{"topics":[["/x",["bad type"]]],"nodes":[]}',
    '{"topics":[],"nodes":[["name","relative"]]}', '{"topics":[],"nodes":[["bad name","/"]]}',
    "x" * 1048577, json.dumps({"topics": [], "nodes": [["node", "/"]] * 4097}),
], ids=["syntax", "array", "null-nodes", "non-graph", "duplicate-key", "nan", "invalid-topic",
        "missing-types", "invalid-type", "relative-namespace", "invalid-node", "oversized", "too-many-nodes"])
def test_bad_snapshot_is_never_silent_empty_or_false_transition(raw):
    c, n, _ = make()
    c.dispatch("start", {"input_topic": DEFAULT})
    cb = n.sub[0][2]
    cb(frame(("/previous", [TEXT])))
    cb(String(raw))
    st = c.dispatch("info", {})
    assert st["data_status"] == "error" and st["invalid_sample_count"] == 1 and len(n.pub[0].values) == 1
    cb(frame(("/next", [TEXT])))
    r = n.pub[0].values[-1]["result"]
    assert r == {"baseline_only": True, "added": [], "removed": [], "topic_count": 1}
    assert c.dispatch("read", {})["data_status"] == "fresh"


def test_failed_creation_rolls_back_and_publish_error_resets_baseline():
    c, n, _ = make()
    n.reject_subscription = True
    with pytest.raises(RuntimeError):
        c.dispatch("start", {"input_topic": REMAP})
    assert n.freed == [n.pub[0]] and c.dispatch("info", {})["active"] is False
    n.reject_subscription = False
    c.dispatch("start", {"input_topic": REMAP})
    pub, cb = n.pub[1], n.sub[0][2]
    cb(frame(("/a", [TEXT])))
    pub.fail = True
    cb(frame(("/b", [TEXT])))
    assert c.dispatch("info", {})["publish_error_count"] == 1
    assert len(pub.values) == 1
    pub.fail = False
    cb(frame(("/c", [TEXT])))
    assert pub.values[-1]["result"]["baseline_only"] is True


def test_idempotence_wrong_wire_restart_and_old_callback_barrier():
    c, n, _ = make()
    c.dispatch("start", {"input_topic": DEFAULT})
    c.dispatch("start", {"input_topics": [DEFAULT]})
    cb = n.sub[0][2]
    cb(frame(("/default", [TEXT])))
    with pytest.raises(ValueError, match="stop"):
        c.dispatch("start", {"input_topic": REMAP})
    assert len(n.sub) == len(n.pub) == 1
    assert c.dispatch("info", {"input_topic": REMAP})["active_input_topic"] == DEFAULT
    c.dispatch("stop", {})
    c.dispatch("stop", {})
    assert n.freed == [n.sub[0], n.pub[0]]
    c.dispatch("start", {"input_topic": REMAP})
    cb(frame(("/unexpected", [TEXT])))
    assert n.pub[1].values == [] and len(n.pub[0].values) == 1
    n.sub[1][2](frame(("/live", [TEXT])))
    assert n.pub[1].values[-1]["result"]["baseline_only"] is True
    c.stop()
    c.stop()
    n.sub[1][2](frame(("/post_stop", [TEXT])))
    assert len(n.pub[1].values) == 1 and len(n.freed) == 4
    with pytest.raises(RuntimeError, match="closed"):
        c.dispatch("start", {"input_topic": DEFAULT})


def test_stop_barrier_serializes_with_concurrent_callback():
    c, n, _ = make()
    c.dispatch("start", {"input_topic": REMAP})
    pub, cb = n.pub[0], n.sub[0][2]
    entered, release, stopped = threading.Event(), threading.Event(), threading.Event()
    original = pub.publish

    def slow(msg):
        entered.set()
        assert release.wait(3)
        original(msg)

    pub.publish = slow
    producer = threading.Thread(target=cb, args=(frame(("/present", [TEXT])),))
    stopper = threading.Thread(target=lambda: (c.dispatch("stop", {}), stopped.set()))
    producer.start()
    assert entered.wait(3)
    stopper.start()
    release.set()
    producer.join(3)
    stopper.join(3)
    assert stopped.is_set() and not producer.is_alive() and not stopper.is_alive()
    cb(frame(("/late", [TEXT])))
    assert len(pub.values) == 1 and len(n.freed) == 2
