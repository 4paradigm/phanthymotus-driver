"""ROS-free unit tests for Tianyi 2.0 standalone `eef_grasp` card."""

from __future__ import annotations

import importlib.util
import sys
import types
from pathlib import Path

import pytest

REPO_ROOT = Path(__file__).resolve().parents[3]
TIANYI_DIR = Path(__file__).resolve().parents[1]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))


def _load_eef_grasp():
    spec = importlib.util.spec_from_file_location("tianyi_eef_grasp_unit", TIANYI_DIR / "eef_grasp.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


eef_mod = _load_eef_grasp()


class _FakeJointState:
    def __init__(self):
        self.name = []
        self.position = []
        self.effort = []


class _FakePub:
    def __init__(self, topic: str):
        self.topic = topic
        self.sent = []

    def publish(self, msg):
        self.sent.append(msg)


class _FakeNode:
    def __init__(self, name, context=None):
        self.name = name
        self.publishers = {}
        self.subscriptions = {}
        self.destroyed = False

    def create_publisher(self, msg_type, topic, qos):
        pub = _FakePub(topic)
        self.publishers[topic] = pub
        return pub

    def create_subscription(self, msg_type, topic, cb, qos):
        self.subscriptions[topic] = cb
        return object()

    def destroy_node(self):
        self.destroyed = True


class _FakePolicy:
    RELIABLE = "reliable"
    BEST_EFFORT = "best_effort"
    KEEP_LAST = "keep_last"


class _FakeQoS:
    def __init__(self, **kwargs):
        self.__dict__.update(kwargs)


@pytest.fixture
def ros_stubs(monkeypatch):
    rclpy = types.ModuleType("rclpy")
    rclpy_node = types.ModuleType("rclpy.node")
    rclpy_node.Node = _FakeNode
    rclpy_qos = types.ModuleType("rclpy.qos")
    rclpy_qos.QoSProfile = _FakeQoS
    rclpy_qos.ReliabilityPolicy = _FakePolicy
    rclpy_qos.HistoryPolicy = _FakePolicy
    rclpy_publisher = types.ModuleType("rclpy.publisher")
    rclpy_publisher.Publisher = object
    rclpy_serialization = types.ModuleType("rclpy.serialization")
    rclpy_serialization.serialize_message = lambda m: b""
    rclpy_serialization.deserialize_message = lambda b, t: t()
    sensor_msgs = types.ModuleType("sensor_msgs")
    sensor_msgs_msg = types.ModuleType("sensor_msgs.msg")
    sensor_msgs_msg.JointState = _FakeJointState
    sensor_msgs.msg = sensor_msgs_msg

    for name, mod in {
        "rclpy": rclpy,
        "rclpy.node": rclpy_node,
        "rclpy.qos": rclpy_qos,
        "rclpy.publisher": rclpy_publisher,
        "rclpy.serialization": rclpy_serialization,
        "sensor_msgs": sensor_msgs,
        "sensor_msgs.msg": sensor_msgs_msg,
    }.items():
        monkeypatch.setitem(sys.modules, name, mod)


def _fake_ros2():
    return types.SimpleNamespace(
        ctx_tianyi=object(),
        executor_tianyi=types.SimpleNamespace(
            add_node=lambda n: None,
            remove_node=lambda n: None,
        ),
    )


def test_normalize_side_and_auto_derivation():
    assert eef_mod.normalize_side("left") == "left"
    assert eef_mod.normalize_side("arm_l") == "left"
    assert eef_mod.normalize_side("左臂") == "left"
    assert eef_mod.normalize_side("right") == "right"
    assert eef_mod.normalize_side("arm_r") == "right"
    assert eef_mod.normalize_side("both") == "both"
    assert eef_mod.normalize_side("auto", handoff={"arm": "arm_l"}) == "left"
    assert eef_mod.normalize_side("auto", handoff={"arm": "arm_r"}) == "right"
    assert eef_mod.normalize_side(None, handoff={"arm": "left_arm"}) == "left"
    assert eef_mod.normalize_side("auto", handoff=None) == "right"
    with pytest.raises(ValueError):
        eef_mod.normalize_side("middle")


def test_evaluate_grasp_feedback_inspire_wire_polarity():
    # Inspire polarity: open_ratio == 1.0 -> 0% closed; open_ratio == 0.0 -> 100% closed.
    cmd = [75, 75, 75, 75, 70, 90]

    # Object blocked fingers around 50% closure (open_ratio ~0.5) -> residual gap 25% -> held!
    held = eef_mod.evaluate_grasp_feedback(cmd, [0.5, 0.5, 0.5, 0.5, 0.5, 0.1])
    assert held["feedback_available"] is True
    assert held["held"] is True
    assert held["object_detected"] is True
    assert held["status"] == "held"
    assert held["closure_pct"]["index"] == 50.0

    # Fingers closed all the way to commanded target with zero effort -> closed_empty!
    empty = eef_mod.evaluate_grasp_feedback(cmd, [0.25, 0.25, 0.25, 0.25, 0.30, 0.10], measured_efforts=[0.0] * 6)
    assert empty["held"] is False
    assert empty["object_detected"] is False
    assert empty["status"] == "closed_empty"

    # Real Tianyi 2.0 idle baseline effort (0.17..0.25) with full closure must NOT false-trigger held!
    idle_eff = [0.25, 0.25, 0.25, 0.17, 0.25, 0.25]
    empty_idle = eef_mod.evaluate_grasp_feedback(
        cmd, [0.25, 0.25, 0.25, 0.25, 0.30, 0.10],
        measured_efforts=idle_eff,
        baseline_efforts=idle_eff,
    )
    assert empty_idle["held"] is False
    assert empty_idle["status"] == "closed_empty"

    # Real effort jump (>= 0.25 above baseline, or >= 0.45 absolute) detects held object even with small gap
    effort_held = eef_mod.evaluate_grasp_feedback(
        cmd, [0.28, 0.28, 0.28, 0.28, 0.32, 0.10],
        measured_efforts=[0.25, 0.25, 0.55, 0.17, 0.25, 0.25],
        baseline_efforts=idle_eff,
    )
    assert effort_held["held"] is True
    assert effort_held["status"] == "held"

    # Missing feedback -> no_feedback
    missing = eef_mod.evaluate_grasp_feedback(cmd, None)
    assert missing["feedback_available"] is False
    assert missing["status"] == "no_feedback"


def test_tool_schema_and_profile_contract():
    plugin = eef_mod.TianyiEefGraspPlugin({}, "tianyi", None)
    tool = plugin.get_tool()
    assert tool["name"] == "eef_grasp"
    assert tool["type"] == "actuator"
    schema = tool["inputSchema"]
    assert schema["x-is-dangerous"] is True
    assert schema["x-resource"] == ["hand_l", "hand_r"]
    assert "info" in schema["properties"]["action"]["enum"]
    assert "info" in schema["x-action-params"]

    info = plugin.dispatch("info", {})
    assert info["state"] == "ready"
    assert info["eef_profile"]["schema"] == "motus.eef_profile/1"
    assert info["held_sides"] == []


def test_prepare_grasp_staged_grasp_two_stage_release_and_error_format(ros_stubs):
    plugin = eef_mod.TianyiEefGraspPlugin(
        {"stage_delay_s": 0.0, "feedback_wait_s": 0.0}, "tianyi", _fake_ros2()
    )
    plugin.start()
    right_pub = plugin._right_pub
    left_pub = plugin._left_pub

    # Invalid side / wait_s return consistent {"state": "error", "error": ...}
    bad_side = plugin.dispatch("prepare_grasp", {"side": "invalid"})
    assert bad_side["state"] == "error" and "error" in bad_side
    bad_wait = plugin.dispatch("grasp", {"side": "right", "wait_s": "not_a_number"})
    assert bad_wait["state"] == "error" and "error" in bad_wait
    bad_action = plugin.dispatch("nonexistent", {})
    assert bad_action["state"] == "error" and "error" in bad_action

    # Prepare grasp from handoff auto-selects left hand and emits open preshape
    handoff = {"arm": "arm_l", "standoff_m": 0.12, "target_extent_m": [0.06, 0.18]}
    prep = plugin.dispatch("prepare_grasp", {"side": "auto", "handoff": handoff})
    assert prep["mode"] == "prepare_grasp"
    assert prep["side"] == "left"
    assert prep["align_and_insert"]["arm"] == "arm_l"
    assert len(left_pub.sent) == 1 and len(right_pub.sent) == 0

    # Grasp with no thumb feedback triggers staged thumb opposition (2 publishes) and sets holding state
    fb_msg = _FakeJointState()
    fb_msg.position = [0.5, 0.5, 0.5, 0.5, 0.5, 0.9]  # thumb open -> needs staged opposition
    plugin._on_hand_feedback("left", fb_msg)
    grasp = plugin.dispatch("grasp", {"side": "auto", "handoff": handoff, "wait_s": 0.0})
    assert grasp["mode"] == "grasp"
    assert grasp["staged_thumb_opposition"] is True
    assert grasp["held"] is True
    assert len(left_pub.sent) == 3  # 1 preshape + 1 thumb stage + 1 close
    assert plugin.is_holding("left") is True
    assert plugin.is_holding("both") is True
    assert plugin.is_holding("right") is False

    # Two-stage release opens fingers first (thumb kept at 60 -> 0.4), then resets thumb to 0 (-> 1.0)
    rel = plugin.dispatch("release", {"side": "auto", "handoff": handoff})
    assert rel["released"] is True
    assert len(left_pub.sent) == 5
    assert left_pub.sent[-2].position == [1.0, 1.0, 1.0, 1.0, 1.0, 0.4]
    assert left_pub.sent[-1].position == [1.0, 1.0, 1.0, 1.0, 1.0, 1.0]
    assert plugin.is_holding("left") is False

    # Stop tears down ROS node cleanly while PRESERVING holding state until `release`
    plugin.dispatch("grasp", {"side": "left", "wait_s": 0.0})
    assert plugin.is_holding("left") is True
    stop_res = plugin.dispatch("stop", {})
    assert stop_res == {"state": "idle"}
    assert plugin._started is False
    assert plugin.is_holding("left") is True  # physical fingers are still closed!


def test_closed_empty_grasp_does_not_latch_holding_state(ros_stubs):
    """When finger feedback proves the hand closed on nothing (`closed_empty`),
    `is_holding` must remain False so hand/arm_gesture are not falsely blocked;
    missing feedback (`no_feedback`) remains conservatively latched."""
    plugin = eef_mod.TianyiEefGraspPlugin(
        {"stage_delay_s": 0.0, "feedback_wait_s": 0.0}, "tianyi", _fake_ros2()
    )
    plugin.start()

    # Right hand closes all the way to commanded target with zero effort -> closed_empty
    fb_empty = _FakeJointState()
    fb_empty.position = [0.25, 0.25, 0.25, 0.25, 0.30, 0.10]
    fb_empty.effort = [0.0] * 6
    plugin._on_hand_feedback("right", fb_empty)

    res_empty = plugin.dispatch("grasp", {"side": "right", "wait_s": 0.0})
    assert res_empty["grasp_status"] == "closed_empty"
    assert res_empty["held"] is False
    assert plugin.is_holding("right") is False
    assert plugin.held_sides() == []

    # Left hand has no feedback -> conservative latch keeps is_holding("left") == True
    res_no_fb = plugin.dispatch("grasp", {"side": "left", "wait_s": 0.0})
    assert res_no_fb["grasp_status"] == "no_feedback"
    assert res_no_fb["held"] is None
    assert plugin.is_holding("left") is True
    assert plugin.held_sides() == ["left"]

    plugin.stop()


def test_control_grasp_ros_bridge_and_state_grasp_ack(ros_stubs, monkeypatch):
    """Verify `eef_grasp` exposes `control/grasp` + `state/grasp` ports, bridges `/eef_grasp/`
    through `bridged_publisher`, executes `motus.grasp/1` commands via `command_executor`,
    and publishes `motus.grasp/1` acks on `state/grasp`."""
    import json

    std_msgs = types.ModuleType("std_msgs")
    std_msgs_msg = types.ModuleType("std_msgs.msg")

    class _FakeString:
        def __init__(self):
            self.data = ""

    std_msgs_msg.String = _FakeString
    std_msgs.msg = std_msgs_msg
    monkeypatch.setitem(sys.modules, "std_msgs", std_msgs)
    monkeypatch.setitem(sys.modules, "std_msgs.msg", std_msgs_msg)

    # Check bridge whitelist includes `/eef_grasp/`
    bp_spec = importlib.util.spec_from_file_location("tianyi_bp_check", TIANYI_DIR / "bridged_publisher.py")
    rclpy_qos = sys.modules["rclpy.qos"]
    rclpy_qos.DurabilityPolicy = types.SimpleNamespace(TRANSIENT_LOCAL="transient_local", VOLATILE="volatile")
    bp_mod = importlib.util.module_from_spec(bp_spec)
    bp_spec.loader.exec_module(bp_mod)
    assert bp_mod.should_use_bridge("/nvidia_desktop/eef_grasp/state") is True

    executed = []
    ros2 = types.SimpleNamespace(
        ctx_tianyi=object(),
        ctx_core=object(),
        executor_tianyi=types.SimpleNamespace(add_node=lambda n: None, remove_node=lambda n: None),
        executor_core=types.SimpleNamespace(add_node=lambda n: None, remove_node=lambda n: None),
    )
    plugin = eef_mod.TianyiEefGraspPlugin(
        {"stage_delay_s": 0.0, "feedback_wait_s": 0.0},
        "nvidia_desktop",
        ros2,
        command_executor=lambda act, a: (executed.append(act), plugin.dispatch(act, a))[1],
    )
    tool = plugin.get_tool()
    assert tool["topic_in"][0]["format"] == "control/grasp"
    assert tool["topic_out"][0]["format"] == "state/grasp"
    assert tool["topic_out"][0]["topic"] == "/nvidia_desktop/eef_grasp/state"

    start_res = plugin.dispatch("start", {"input_topic": "/actucore/armnavi/grasp_cmd"})
    assert start_res["state"] == "ready"
    assert start_res["grasp_input"] == "/actucore/armnavi/grasp_cmd"
    assert plugin._state_pub is not None

    # Handle `prepare_grasp` command and verify ack on `state/grasp`
    handoff = {"arm": "arm_l", "standoff_m": 0.12, "target_extent_m": [0.06, 0.18]}
    ack = plugin._handle_grasp_cmd(
        "g_req1", "prepare_grasp", {"side": "auto", "handoff": handoff}
    )
    assert executed == ["prepare_grasp"]
    assert ack["schema"] == "motus.grasp/1"
    assert ack["req_id"] == "g_req1"
    assert ack["status"] == "done"
    assert ack["side"] == "left"
    assert ack["align_and_insert"]["arm"] == "arm_l"
    assert len(plugin._state_pub.sent) == 1
    wire = json.loads(plugin._state_pub.sent[-1].data)
    assert wire["req_id"] == "g_req1" and wire["status"] == "done"

    # Duplicate `req_id` retry (e.g. if `state/grasp` packet was lost) replays cached ack
    # WITHOUT double-executing hardware!
    with plugin._state_lock:
        plugin._last_req_id = "g_req1"
        plugin._last_ack = dict(ack)
    dup_msg = _FakeString()
    dup_msg.data = json.dumps({"schema": "motus.grasp/1", "req_id": "g_req1", "op": "prepare_grasp", "handoff": handoff})
    plugin._on_grasp_cmd_msg(dup_msg)
    assert executed == ["prepare_grasp"]  # NOT executed a second time!
    assert len(plugin._state_pub.sent) == 2
    assert json.loads(plugin._state_pub.sent[-1].data)["req_id"] == "g_req1"
    plugin.stop()
