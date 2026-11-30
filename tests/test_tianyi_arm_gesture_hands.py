"""Offline contract tests for coordinated Tianyi arm gestures and open palms.

Extract the real class without importing ROS or connecting to a robot. Hand
messages go through the real _open_hands path to recording ROS publishers.
"""
import ast
import math
from pathlib import Path
import sys
import threading
import types

import pytest


SOURCE = Path(__file__).resolve().parents[1] / "x-humanoid/tianyi2.0/device.py"
ACTIONS = ("salute", "welcome", "raise", "shake_hands", "high_five", "clarify")


class Event:
    def __init__(self, cancelled=False, cancel_after=None):
        self.cancelled = cancelled
        self.cancel_after = cancel_after
        self.delays = []

    def is_set(self):
        return self.cancelled

    def wait(self, seconds):
        self.delays.append(seconds)
        if self.cancel_after is not None and len(self.delays) >= self.cancel_after:
            self.cancelled = True
        return self.cancelled


class Sequence:
    def __init__(self, event):
        self.event = event
        self.cancelled = False
        self.started = False

    def start(self, worker, on_done=None):
        self.started = True
        worker(self.event)
        if on_done:
            on_done(self.event.is_set())

    def cancel(self):
        self.cancelled = True
        self.event.cancelled = True
        return True


class Publisher:
    def __init__(self, side, log):
        self.side = side
        self.log = log
        self.subscribers = 1
        self.error = None

    def get_subscription_count(self):
        return self.subscribers

    def publish(self, msg):
        if self.error:
            raise RuntimeError(self.error)
        self.log.append(("hand", self.side, list(msg.name), list(msg.position)))


@pytest.fixture
def env(monkeypatch):
    sensor = types.ModuleType("sensor_msgs.msg")
    sensor.JointState = type("JointState", (), {})
    body = types.ModuleType("bodyctrl_msgs.msg")
    for name in ("CmdSetMotorPosition", "MotorStatusMsg", "PowerBoardKeyStatus"):
        setattr(body, name, type(name, (), {}))
    monkeypatch.setitem(sys.modules, "sensor_msgs.msg", sensor)
    monkeypatch.setitem(sys.modules, "bodyctrl_msgs.msg", body)
    notifications = []
    class Node:
        def __init__(self, *args, **kwargs):
            self.publishers = {}
        def create_publisher(self, msg_type, topic, qos):
            pub = Publisher(topic, [])
            self.publishers[topic] = pub
            return pub
        def create_subscription(self, *args):
            pass
    ns = {"math": math, "threading": threading, "Node": Node,
          "_RELIABLE_QOS": object(),
          "_acp_notify": lambda *args: notifications.append(args)}
    nodes = [n for n in ast.parse(SOURCE.read_text()).body
             if isinstance(n, (ast.ClassDef, ast.FunctionDef))
             and n.name in ("ArmGesturePlugin", "_ActionSequence", "_clamp", "_deg2rad")]
    exec(compile(ast.Module(body=nodes, type_ignores=[]), str(SOURCE), "exec"), ns)
    return ns, notifications


def make(env, event=None):
    ns, notifications = env
    cls = ns["ArmGesturePlugin"]
    plugin = cls.__new__(cls)
    plugin._publisher = object()
    log = []
    plugin._hand_publishers = {s: Publisher(s, log) for s in ("left", "right")}
    plugin._sequence = Sequence(event or Event())
    plugin._preflight = lambda side: None
    plugin._feedback_snapshot = lambda side: (0, {})
    plugin._wait_for_arm_feedback = lambda *args: {"state": "moving"}
    def arm(side, pose, speed):
        log.append(("arm", side, list(pose), speed))
        return {}
    plugin._publish_pose = arm
    return plugin, log, notifications


@pytest.mark.parametrize("action", ACTIONS)
@pytest.mark.parametrize("side", ("left", "right", "both"))
def test_every_gesture_opens_only_selected_hand_before_arm(env, action, side):
    plugin, log, notifications = make(env)
    result = plugin.dispatch(action, {"side": side, "cycles": 1, "speed": 0.2})
    if side == "both" and action in ("salute", "clarify"):
        assert result["state"] == "error"
        assert log == []
        return
    assert result["state"] == "running"
    assert result["hand_feedback_verified"] is False
    sides = ["left", "right"] if side == "both" else [side]
    assert log[:len(sides)] == [("hand", s, [str(i) for i in range(1, 7)], [1.0]*6) for s in sides]
    assert all(item[0] == "arm" for item in log[len(sides):])
    assert log[-1][2] == [0]*7
    assert notifications[-1][1] == "completed"
    assert notifications[-1][0] == result["action_id"]


@pytest.mark.parametrize("side", ("left", "right", "both"))
def test_reset_opens_hand_without_calibration(env, side):
    plugin, log, _ = make(env)
    assert plugin.dispatch("reset", {"side": side})["state"] == "moving"
    assert plugin._sequence.cancelled
    hands = [x for x in log if x[0] == "hand"]
    assert len(hands) == (2 if side == "both" else 1)
    assert log[-1] == ("arm", side, [0]*7, 0.5)


@pytest.mark.parametrize("action", ("cancel", "stop", "info", "start", "unknown"))
def test_non_motion_actions_do_not_open_fingers(env, action):
    plugin, log, _ = make(env)
    plugin.dispatch(action, {})
    assert log == []


@pytest.mark.parametrize("action, expected_state", (("stop", "idle"), ("cancel", "cancelled")))
def test_stop_and_cancel_report_distinct_states_without_motion(env, action, expected_state):
    plugin, log, _ = make(env)
    result = plugin.dispatch(action, {})
    assert plugin._sequence.cancelled
    assert plugin._sequence.event.is_set()
    assert log == []
    assert result == {"state": expected_state, "cancelled": True}


def test_salute_side_overrides_legacy_side_for_hand_and_arm(env):
    plugin, log, _ = make(env)
    plugin.dispatch("salute", {"salute_side": "left", "side": "right"})
    assert all(entry[1] == "left" for entry in log)


@pytest.mark.parametrize("action", ("clarify", "reset"))
def test_preflight_failure_cannot_move_fingers_or_arm(env, action):
    plugin, log, _ = make(env)
    plugin._preflight = lambda side: {"state": "error", "code": "emergency_stop_active", "error": "estop"}
    assert plugin.dispatch(action, {})["code"] == "emergency_stop_active"
    assert log == []


def test_joint_limit_failure_precedes_hand_command(env):
    plugin, log, _ = make(env)
    plugin._pose_violations = lambda *args: [{"joint": "shoulder_pitch"}]
    assert plugin.dispatch("clarify", {})["code"] == "arm_pose_out_of_range"
    assert log == []


@pytest.mark.parametrize("failure", ("missing", "no_subscriber", "publish_error"))
@pytest.mark.parametrize("action", ("welcome", "reset"))
def test_hand_failures_block_arm_and_report_error(env, failure, action):
    plugin, log, notifications = make(env)
    if failure == "missing":
        del plugin._hand_publishers["left"]
    elif failure == "no_subscriber":
        plugin._hand_publishers["left"].subscribers = 0
    else:
        plugin._hand_publishers["left"].error = "transport failed"
    result = plugin.dispatch(action, {"side": "both"})
    assert result["state"] == "error"
    assert log == []
    if action != "reset":
        assert notifications[-1][1] == "error"
        assert not any(n[1] == "completed" for n in notifications)


def test_both_checks_missing_right_before_publishing_left(env):
    plugin, log, _ = make(env)
    del plugin._hand_publishers["right"]
    assert plugin.dispatch("welcome", {"side": "both"})["code"] == "hand_publisher_unavailable"
    assert log == []


def test_unselected_hand_is_not_required(env):
    plugin, log, _ = make(env)
    del plugin._hand_publishers["left"]
    assert plugin.dispatch("clarify", {"side": "right"})["state"] == "running"
    assert log[0][1] == "right"


def test_cancelled_before_worker_sends_nothing(env):
    plugin, log, notifications = make(env, Event(cancelled=True))
    plugin.dispatch("clarify", {})
    assert log == []
    assert notifications[-1][1] == "cancelled"


def test_cancel_during_sequence_does_not_reopen_or_publish_more_frames(env):
    plugin, log, notifications = make(env, Event(cancel_after=1))
    plugin.dispatch("clarify", {})
    assert [x[0] for x in log] == ["hand", "arm"]
    assert notifications[-1][1] == "cancelled"


def test_arm_publish_failure_is_not_completed(env):
    plugin, log, notifications = make(env)
    plugin._publish_pose = lambda *args: {"state": "error", "code": "arm_failure", "error": "failed"}
    assert plugin.dispatch("raise", {})["code"] == "arm_failure"
    assert notifications[-1][1] == "error"


def test_schema_holds_hand_resources_for_all_semantic_sequences(env):
    plugin, _, _ = make(env)
    schema = plugin.get_tool()["inputSchema"]
    assert set(schema["x-resource"]) == {"arm_l", "arm_r", "hand_l", "hand_r"}
    assert set(schema["x-completion"]["actions"]) == set(ACTIONS)


def test_lifecycle_creates_publishers_without_starting_hand_card(env):
    ns, _ = env
    ros = types.SimpleNamespace(ctx_tianyi=object(), executor_tianyi=types.SimpleNamespace(add_node=lambda node: None))
    plugin = ns["ArmGesturePlugin"]({}, "test", ros)
    plugin.start()
    assert set(plugin._hand_publishers) == {"left", "right"}
    assert "/inspire_hand/ctrl/left_hand" in plugin._pub_node.publishers
    assert "/inspire_hand/ctrl/right_hand" in plugin._pub_node.publishers
