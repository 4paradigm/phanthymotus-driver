"""LLM-in-the-loop grasp planning/commit/verify contract tests for Tianyi 2.0."""

from __future__ import annotations

import importlib.util
import json
import sys
import threading
import time
import types
from pathlib import Path
from types import SimpleNamespace

import pytest

REPO_ROOT = Path(__file__).resolve().parents[3]
TIANYI_DIR = Path(__file__).resolve().parents[1]


def _load_eef_grasp():
    spec = importlib.util.spec_from_file_location("tianyi_eef_grasp_loop_test", TIANYI_DIR / "eef_grasp.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


eef = _load_eef_grasp()


class _FakeJointState:
    def __init__(self):
        self.name = []
        self.position = []
        self.effort = []


class _FakePub:
    def __init__(self, topic):
        self.topic = topic
        self.sent = []

    def publish(self, msg):
        self.sent.append(msg)


class _FakeNode:
    def __init__(self, name, context=None):
        self.name = name
        self.publishers = {}
        self.subscriptions = {}

    def create_publisher(self, msg_type, topic, qos):
        pub = _FakePub(topic)
        self.publishers[topic] = pub
        return pub

    def create_subscription(self, *args, **kwargs):
        return object()

    def destroy_node(self):
        pass


class _FakePolicy:
    RELIABLE = "reliable"
    BEST_EFFORT = "best_effort"
    KEEP_LAST = "keep_last"
    VOLATILE = "volatile"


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
    rclpy_qos.DurabilityPolicy = _FakePolicy
    sensor_msgs = types.ModuleType("sensor_msgs")
    sensor_msgs_msg = types.ModuleType("sensor_msgs.msg")
    sensor_msgs_msg.JointState = _FakeJointState
    sensor_msgs.msg = sensor_msgs_msg
    std_msgs = types.ModuleType("std_msgs")
    std_msgs_msg = types.ModuleType("std_msgs.msg")

    class _FakeString:
        def __init__(self):
            self.data = ""

    std_msgs_msg.String = _FakeString
    std_msgs.msg = std_msgs_msg
    for name, mod in {
        "rclpy": rclpy,
        "rclpy.node": rclpy_node,
        "rclpy.qos": rclpy_qos,
        "sensor_msgs": sensor_msgs,
        "sensor_msgs.msg": sensor_msgs_msg,
        "std_msgs": std_msgs,
        "std_msgs.msg": std_msgs_msg,
    }.items():
        monkeypatch.setitem(sys.modules, name, mod)


def _fake_ros2():
    return SimpleNamespace(
        ctx_tianyi=object(),
        executor_tianyi=SimpleNamespace(add_node=lambda n: None, remove_node=lambda n: None),
    )


def _ready_plugin():
    plugin = eef.TianyiEefGraspPlugin(
        {"stage_delay_s": 0.0, "feedback_wait_s": 0.0}, "tianyi", _fake_ros2()
    )
    plugin.start()
    return plugin


def _feedback(plugin, side, positions, efforts=None):
    msg = _FakeJointState()
    msg.position = list(positions)
    msg.effort = list(efforts) if efforts is not None else [0.2] * 6
    plugin._on_hand_feedback(side, msg)


def _handoff(arm="arm_l", width=0.065, standoff=0.16):
    return {
        "arm": arm,
        "target": "bottle",
        "target_extent_m": [width, 0.18],
        "standoff_m": standoff,
        "approach_dir_base": [1.0, 0.0, 0.0],
    }


def test_plan_grasp_is_read_only_and_exposes_llm_selectable_options(ros_stubs):
    plugin = _ready_plugin()
    schema = plugin.get_tool()["inputSchema"]
    assert {"plan_grasp", "prepare_grasp", "grasp", "check_grasp", "release"} <= set(schema["properties"]["action"]["enum"])
    assert schema["x-action-params"]["plan_grasp"]["readOnly"] is True
    assert schema["x-action-params"]["check_grasp"]["readOnly"] is True
    handoff = _handoff(width=0.065)
    res = plugin.dispatch("plan_grasp", {"side": "auto", "handoff": handoff, "force_level": "gentle"})
    assert res["state"] == "ok" and res["mode"] == "plan_grasp"
    assert res["schema"] == "motus.grasp_plan/1"
    assert res["side"] == "left" and res["arm"] == "arm_l"
    assert res["object_width_m"] == pytest.approx(0.065)
    assert res["force_level"] == "gentle"
    assert res["auto_selected"] == "power"
    options = {o["grasp_type"]: o for o in res["options"]}
    assert list(options) == ["power", "pinch", "wide", "support"]
    assert options["power"]["auto_selected"] is True
    assert options["pinch"]["auto_selected"] is False
    for gtype, opt in options.items():
        assert opt["display_name"]
        assert opt["summary"] and opt["best_for"] and opt["cautions"]
        expected = eef.plan_grasp_alignment(
            "left", grasp_type=gtype, handoff=handoff, force_level="gentle"
        )
        assert opt["preshape_angles"] == expected["preshape_angles"]
        assert opt["grasp_angles"] == expected["grasp_angles"]
        assert opt["align_and_insert"] == expected["align_and_insert"]
    # Pure planning: no commands or preshape on either hand.
    assert plugin._left_pub.sent == [] and plugin._right_pub.sent == []

    # Width only marks the automatic fallback; it never constrains the LLM's choice.
    for width, auto in ((0.030, "pinch"), (0.095, "wide")):
        r = plugin.dispatch("plan_grasp", {"side": "right", "object_width_m": width})
        assert r["auto_selected"] == auto


def test_prepare_commits_llm_choice_and_grasp_uses_exactly_that_plan(ros_stubs):
    plugin = _ready_plugin()
    handoff = _handoff(width=0.065)  # auto width would be power, LLM chooses pinch for a thin rim
    rationale = "杯沿较薄且有遮挡，选择两指捏取并用轻柔档"
    prep = plugin.dispatch(
        "prepare_grasp",
        {
            "side": "auto",
            "handoff": handoff,
            "grasp_type": "pinch",
            "force_level": "gentle",
            "rationale": rationale,
        },
    )
    assert prep["state"] == "moving" and prep["mode"] == "prepare_grasp"
    assert prep["grasp_type"] == "pinch" and prep["force_level"] == "gentle"
    assert prep["plan_id"].startswith("plan_")
    left_pub = plugin._left_pub
    right_pub = plugin._right_pub
    assert len(left_pub.sent) == 1 and right_pub.sent == []
    expected_preshape = eef.compute_preshape_angles("pinch", object_width_m=0.065)
    assert [round((1.0 - p) * 100) for p in left_pub.sent[0].position] == expected_preshape

    # Object blocks index/middle/thumb around 50% closure. Effort baseline/current equal: shape wins.
    _feedback(plugin, "left", [0.6] * 6, [0.2] * 6)

    # LLM/armnavi need not repeat grasp_type or force_level: grasp reuses what was physically preshaped.
    grasp = plugin.dispatch("grasp", {"side": "auto", "handoff": handoff, "wait_s": 0.0})
    assert grasp["grasp_type"] == "pinch" and grasp["force_level"] == "gentle"
    assert grasp["plan_id"] == prep["plan_id"] and grasp["prepared"] is True
    assert grasp["held"] is True and grasp["confirmed_held"] is True
    assert grasp["grasp_status"] == "held" and grasp["outcome"] == "held"
    expected_angles = eef.compute_grasp_angles("pinch", object_width_m=0.065, force_level="gentle")
    # Staged closure ends with the committed pinch angles converted to Inspire wire polarity.
    assert grasp["staged_thumb_opposition"] is True
    assert [p.position for p in left_pub.sent[-1:] ][0] == [
        round((100 - a) / 100.0, 10) for a in expected_angles
    ]
    assert len(left_pub.sent) == 3  # 1 preshape + thumb-opposition stage + final closure
    assert plugin.is_holding("left") is True

    # Post-grasp verification is read-only, based on fresh feedback against the committed plan.
    before = len(left_pub.sent)
    check = plugin.dispatch("check_grasp", {"side": "auto", "handoff": handoff})
    assert check["state"] == "ok" and check["held"] is True and check["confirmed_held"] is True
    assert check["plan_id"] == prep["plan_id"] and check["grasp_type"] == "pinch"
    assert len(left_pub.sent) == before

    # Feedback later shows the fingers nearly closed with no resistive effort -> empty/slip, no confirmed hold.
    _feedback(plugin, "left", [0.98, 0.98, 0.98, 0.98, 0.98, 0.98], [0.2] * 6)
    # Above closure is too low for closed_empty threshold; use a fully closed, low-effort sample instead.
    _feedback(plugin, "left", [0.1, 0.1, 0.1, 0.1, 0.1, 0.1], [0.2] * 6)
    slipped = plugin.dispatch("check_grasp", {"side": "left"})
    assert slipped["confirmed_held"] is False
    assert slipped["grasp_status"] == "closed_empty" and slipped["held"] is False
    assert plugin.is_holding("left") is False
    plugin.stop()


def test_grasp_rejects_plan_mismatch_and_prepare_refuses_to_open_a_holding_hand(ros_stubs):
    plugin = _ready_plugin()
    handoff = _handoff(width=0.065)
    prep = plugin.dispatch(
        "prepare_grasp", {"side": "left", "handoff": handoff, "grasp_type": "pinch", "force_level": "gentle"}
    )
    assert prep["state"] == "moving"
    sent_before = len(plugin._left_pub.sent)
    mismatch_type = plugin.dispatch(
        "grasp", {"side": "left", "handoff": handoff, "grasp_type": "power", "wait_s": 0.0}
    )
    assert mismatch_type["state"] == "error" and mismatch_type["code"] == "grasp_plan_mismatch"
    mismatch_force = plugin.dispatch(
        "grasp", {"side": "left", "handoff": handoff, "grasp_type": "pinch", "force_level": "firm", "wait_s": 0.0}
    )
    assert mismatch_force["state"] == "error" and mismatch_force["code"] == "grasp_plan_mismatch"
    assert len(plugin._left_pub.sent) == sent_before

    # Complete a held grasp so prepare_grasp must refuse to open the occupied hand.
    _feedback(plugin, "left", [0.6] * 6)
    held = plugin.dispatch("grasp", {"side": "left", "wait_s": 0.0})
    assert held["confirmed_held"] is True
    sent_before = len(plugin._left_pub.sent)
    blocked = plugin.dispatch("prepare_grasp", {"side": "left", "grasp_type": "power"})
    assert blocked["state"] == "error" and blocked["code"] == "grasp_holding"
    assert len(plugin._left_pub.sent) == sent_before
    assert plugin.is_holding("left") is True

    # Release clears the committed plan and holding latch; check_grasp refuses when nothing was grasped.
    plugin.dispatch("release", {"side": "left"})
    assert plugin.is_holding("left") is False
    no_plan = plugin.dispatch("check_grasp", {"side": "left"})
    assert no_plan["state"] == "error" and no_plan["code"] == "no_grasp_plan"
    plugin.stop()


def test_missing_feedback_is_not_reported_as_confirmed_and_later_check_can_confirm(ros_stubs):
    plugin = _ready_plugin()
    handoff = _handoff(width=0.065)
    prep = plugin.dispatch(
        "prepare_grasp", {"side": "left", "handoff": handoff, "grasp_type": "pinch", "force_level": "gentle"}
    )
    # No feedback at all: unknown must not be presented as a successful grasp.
    res = plugin.dispatch("grasp", {"side": "left", "wait_s": 0.0})
    assert res["plan_id"] == prep["plan_id"]
    assert res["held"] is None and res["confirmed_held"] is False
    assert res["grasp_status"] == "no_feedback" and res["outcome"] == "no_feedback"
    assert plugin.is_holding("left") is True  # conservative physical latch

    # Feedback arrives later during check: now it may be confirmed without reopening/reclosing.
    _feedback(plugin, "left", [0.6] * 6)
    check = plugin.dispatch("check_grasp", {"side": "left"})
    assert check["state"] == "ok" and check["held"] is True and check["confirmed_held"] is True
    assert check["grasp_status"] == "held" and check["outcome"] == "held"
    plugin.stop()


def test_ros_ack_carries_plan_and_fresh_feedback_and_worker_is_fifo_idempotent(ros_stubs):
    calls = []
    started = threading.Event()
    release_first = threading.Event()
    second_done = threading.Event()

    def executor(op, args):
        calls.append((op, dict(args)))
        if op == "grasp":
            started.set()
            assert release_first.wait(2.0)
            return {"state": "moving", "held": True, "confirmed_held": True,
                    "grasp_status": "held", "outcome": "held", "plan_id": "plan_A",
                    "side": "left", "feedback": {"status": "held"}}
        second_done.set()
        return {"state": "moving", "released": True, "side": "left", "held": None}

    plugin = eef.TianyiEefGraspPlugin({}, "tianyi", None, command_executor=executor)
    captures = []
    plugin._state_pub = SimpleNamespace(publish=lambda msg: captures.append(json.loads(msg.data)))

    def msg(req_id, op, **extra):
        payload = {"schema": "motus.grasp/1", "req_id": req_id, "op": op,
                   "stamp_ms": int(time.time() * 1000), **extra}
        return SimpleNamespace(data=json.dumps(payload))

    plugin._on_grasp_cmd_msg(msg("A", "grasp", side="left"))
    assert started.wait(2.0)
    plugin._on_grasp_cmd_msg(msg("B", "release", side="left"))
    plugin._on_grasp_cmd_msg(msg("A", "grasp", side="left"))  # replay while A in-flight
    plugin._on_grasp_cmd_msg(msg("A", "grasp", side="left"))  # duplicate while A in-flight
    time.sleep(0.05)
    assert [c[0] for c in calls] == ["grasp"]  # no duplicate execution

    release_first.set()
    assert second_done.wait(2.0)
    deadline = time.time() + 2.0
    while time.time() < deadline and len(captures) < 2:
        time.sleep(0.01)
    assert [c[0] for c in calls] == ["grasp", "release"]  # FIFO, not lock-arbitrary
    by_id = {}
    for c in captures:
        by_id.setdefault(c["req_id"], []).append(c)
    assert len(by_id["A"]) == 1 and len(by_id["B"]) == 1
    ack_a = by_id["A"][0]
    assert ack_a["status"] == "done" and ack_a["plan_id"] == "plan_A"
    assert ack_a["confirmed_held"] is True and ack_a["outcome"] == "held"
    assert ack_a["feedback"] == {"status": "held"}

    # After completion A's cached ack is replayed without hardware execution.
    plugin._on_grasp_cmd_msg(msg("A", "grasp", side="left"))
    deadline = time.time() + 2.0
    while len(captures) < 3 and time.time() < deadline:
        time.sleep(0.01)
    assert len(captures) == 3
    assert [c[0] for c in calls] == ["grasp", "release"]
    assert len([c for c in captures if c["req_id"] == "A"]) == 2


def test_plan_grasp_validation_and_plan_does_not_leak_between_sides(ros_stubs):
    plugin = _ready_plugin()
    bad = plugin.dispatch("plan_grasp", {"side": "left", "grasp_type": "hook"})
    assert bad["state"] == "error"
    bad_width = plugin.dispatch("prepare_grasp", {"side": "left", "object_width_m": True})
    assert bad_width["state"] == "error"
    bad_level = plugin.dispatch("prepare_grasp", {"side": "left", "force_level": "crush"})
    assert bad_level["state"] == "error"
    assert plugin._left_pub.sent == [] and plugin._right_pub.sent == []

    left = plugin.dispatch(
        "prepare_grasp", {"side": "left", "object_width_m": 0.065, "grasp_type": "power", "force_level": "medium"}
    )
    right = plugin.dispatch(
        "prepare_grasp", {"side": "right", "object_width_m": 0.065, "grasp_type": "pinch", "force_level": "gentle"}
    )
    assert left["plan_id"] != right["plan_id"]
    # Both sides were prepared with different strategies: require explicit single-side execution.
    both = plugin.dispatch("grasp", {"side": "both", "wait_s": 0.0})
    assert both["state"] == "error" and both["code"] == "grasp_plan_mismatch"
    assert len(plugin._left_pub.sent) == 1 and len(plugin._right_pub.sent) == 1
    # A single-side grasp may still use its own committed plan.
    plugin.dispatch("release", {"side": "right"})
    assert len(plugin._right_pub.sent) == 3
    plugin.stop()


def test_committed_plan_is_bound_to_the_approach_handoff(ros_stubs):
    plugin = _ready_plugin()
    handoff = _handoff(width=0.065)
    prep = plugin.dispatch(
        "prepare_grasp", {"side": "left", "handoff": handoff, "grasp_type": "pinch", "force_level": "gentle"}
    )
    assert prep["state"] == "moving"
    sent_before = len(plugin._left_pub.sent)
    other_target = {**handoff, "target": "cup", "target_position_base": [0.4, 0.1, 0.05]}
    mismatched = plugin.dispatch(
        "grasp", {"side": "left", "handoff": other_target, "wait_s": 0.0}
    )
    assert mismatched["state"] == "error" and mismatched["code"] == "grasp_plan_mismatch"
    assert "handoff" in mismatched["error"]
    assert len(plugin._left_pub.sent) == sent_before
    plugin.stop()
