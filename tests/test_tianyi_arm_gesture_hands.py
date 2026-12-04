"""Offline contract tests for coordinated Tianyi arm gestures and open palms.

Extract the driver without connecting to a robot. Record the messages at the
arm and Inspire hand publishers, after the real dispatch and message assembly.
"""
import ast
from concurrent.futures import ThreadPoolExecutor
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

    def set(self):
        self.cancelled = True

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
        if self.cancelled:
            self.event = Event()
        self.started = True
        worker(self.event)
        if on_done:
            on_done(self.event.is_set())
        return self.event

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
    for name in ("CmdSetMotorPosition", "SetMotorPosition", "MotorStatusMsg", "PowerBoardKeyStatus"):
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
          "ThreadPoolExecutor": ThreadPoolExecutor,
          "_RELIABLE_QOS": object(),
          "_acp_notify": lambda *args: notifications.append(args)}
    source = ast.parse(SOURCE.read_text()).body
    nodes = [n for n in source
             if isinstance(n, (ast.ClassDef, ast.FunctionDef))
             and n.name in ("ArmGesturePlugin", "_ActionSequence", "_clamp", "_deg2rad")]
    nodes += [n for n in source if isinstance(n, ast.Assign)
              and any(isinstance(t, ast.Name) and t.id == "_RATED_MOTOR_CURRENT_A"
                      for t in n.targets)]
    exec(compile(ast.Module(body=nodes, type_ignores=[]), str(SOURCE), "exec"), ns)
    return ns, notifications


def make(env, event=None):
    ns, notifications = env
    cls = ns["ArmGesturePlugin"]
    plugin = cls.__new__(cls)
    log = []
    plugin._hand_publishers = {s: Publisher(s, log) for s in ("left", "right")}
    plugin._sequence = Sequence(event or Event())
    plugin._gesture_lock = threading.Lock()
    plugin._preflight = lambda side: None
    plugin._feedback_snapshot = lambda side: (0, {})
    plugin._wait_for_arm_feedback = lambda *args: {"state": "moving"}
    def arm(msg):
        ids = [cmd.name for cmd in msg.cmds]
        side = "both" if len(ids) == 14 else "left" if ids[0] == 11 else "right"
        log.append(("arm", side, [math.degrees(cmd.pos) for cmd in msg.cmds], msg.cmds[0].spd))
    plugin._publisher = types.SimpleNamespace(publish=arm)
    return plugin, log, notifications


@pytest.mark.parametrize("action", ACTIONS)
@pytest.mark.parametrize("side", ("left", "right", "both"))
def test_every_gesture_opens_only_selected_hands_on_first_frame(env, action, side):
    plugin, log, notifications = make(env)
    result = plugin.dispatch(action, {"side": side, "cycles": 1, "speed": 0.2})
    if side == "both" and action in ("salute", "clarify"):
        assert result["state"] == "error"
        assert log == []
        return
    assert result["state"] == "running"
    assert result["hand_feedback_verified"] is False
    sides = ["left", "right"] if side == "both" else [side]
    hands = sorted(x for x in log[:len(sides) + 1] if x[0] == "hand")
    assert hands == [("hand", s, [str(i) for i in range(1, 7)], [1.0]*6) for s in sides]
    assert all(item[:2] == ("arm", side) for item in log[len(sides) + 1:])
    assert log[-1][2] == [0] * (7 * len(sides))
    assert notifications[-1][1] == "completed"
    assert notifications[-1][0] == result["action_id"]


@pytest.mark.parametrize("side", ("left", "right", "both"))
def test_reset_opens_hand_without_calibration(env, side):
    plugin, log, _ = make(env)
    assert plugin.dispatch("reset", {"side": side})["state"] == "moving"
    assert plugin._sequence.cancelled
    hands = [x for x in log if x[0] == "hand"]
    assert len(hands) == (2 if side == "both" else 1)
    assert [x for x in log if x[0] == "arm"] == [("arm", side, [0] * (7 * len(hands)), 0.5)]


@pytest.mark.parametrize("action, side", [(a, "right") for a in ACTIONS]
                         + [("welcome", "both"), ("reset", "left"), ("reset", "both")])
def test_first_arm_and_all_selected_palms_publish_concurrently(env, action, side):
    plugin, _, _ = make(env)
    hands = ("left", "right") if side == "both" else (side,)
    outputs = [plugin._publisher, *(plugin._hand_publishers[s] for s in hands)]
    # No publish() can finish until every selected publisher has entered it.
    # This fails for hand-first, arm-first and serial left/right implementations.
    entered = threading.Barrier(len(outputs), timeout=2)

    def synchronize_first_call(pub):
        original = pub.publish

        def publish(msg):
            pub.publish = original
            entered.wait()
            original(msg)

        pub.publish = publish

    for pub in outputs:
        synchronize_first_call(pub)
    result = plugin.dispatch(action, {"side": side})
    assert result["state"] == ("moving" if action == "reset" else "running"), result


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


@pytest.mark.parametrize("failure", ("missing", "no_subscriber"))
@pytest.mark.parametrize("action", ("welcome", "reset"))
def test_hand_failures_block_arm_and_report_error(env, failure, action):
    plugin, log, notifications = make(env)
    if failure == "missing":
        del plugin._hand_publishers["left"]
    else:
        plugin._hand_publishers["left"].subscribers = 0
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
    assert sorted(x[0] for x in log) == ["arm", "hand"]
    assert notifications[-1][1] == "cancelled"


@pytest.mark.parametrize("action", ("clarify", "welcome", "reset"))
@pytest.mark.parametrize("output", ("arm", "right"))
def test_first_frame_transport_failure_stops_remaining_frames(env, action, output):
    plugin, log, notifications = make(env)
    def fail(msg):
        raise RuntimeError("publish failed")
    pub = plugin._publisher if output == "arm" else plugin._hand_publishers[output]
    pub.publish = fail
    result = plugin.dispatch(action, {"side": "right"})
    assert result["code"] == ("arm_command_failed" if output == "arm" else "hand_command_failed")
    assert result["failed_output"] == output
    assert [x[0] for x in log] == (["hand"] if output == "arm" else ["arm"])
    assert [n[1] for n in notifications] == ([] if action == "reset" else ["error"])


@pytest.mark.parametrize("action", ("clarify", "reset"))
def test_stop_during_preparation_prevents_every_initial_write(env, action):
    plugin, log, notifications = make(env)
    plugin._sequence = env[0]["_ActionSequence"]("test")
    checking = threading.Event()

    def subscribers():
        token = plugin._sequence._cancel_event
        checking.set()
        assert token.wait(2)
        return 1

    plugin._hand_publishers["right"].get_subscription_count = subscribers
    with ThreadPoolExecutor(max_workers=1) as caller:
        result = caller.submit(plugin.dispatch, action, {})
        assert checking.wait(2)
        assert plugin.dispatch("stop", {})["state"] == "idle"
        assert result.result(timeout=2)["state"] == "cancelled"
    assert log == []
    assert [n[1] for n in notifications] == ([] if action == "reset" else ["cancelled"])


def test_publication_timeout_does_not_send_a_late_first_frame(env):
    plugin, log, notifications = make(env)
    plugin._sequence = env[0]["_ActionSequence"]("test")
    plugin._FEEDBACK_TIMEOUT = 0.25
    checking, resume, done = threading.Event(), threading.Event(), threading.Event()

    def subscribers():
        checking.set()
        assert resume.wait(3)
        return 1

    def notify(*args):
        notifications.append(args)
        done.set()

    env[0]["_acp_notify"] = notify
    plugin._hand_publishers["left"].get_subscription_count = subscribers
    with ThreadPoolExecutor(max_workers=1) as caller:
        call = caller.submit(plugin.dispatch, "clarify", {"side": "left"})
        try:
            assert checking.wait(2)
            assert call.result(timeout=2)["code"] == "gesture_start_timeout"
        finally:
            resume.set()
    assert done.wait(2)
    assert log == []
    assert [n[1] for n in notifications] == ["error"]


def test_busy_previous_gesture_blocks_new_start(env):
    plugin, log, notifications = make(env)
    plugin._FEEDBACK_TIMEOUT = 0.01
    with plugin._gesture_lock:
        assert plugin.dispatch("clarify", {})["code"] == "gesture_start_timeout"
    assert log == []
    assert [n[1] for n in notifications] == ["error"]


def test_worker_creation_failure_releases_waiting_publishers(env):
    plugin, log, notifications = make(env)
    class FailingPool(ThreadPoolExecutor):
        def submit(self, fn, pub, msg):
            if pub is plugin._hand_publishers["right"]:
                raise RuntimeError("no worker available")
            return super().submit(fn, pub, msg)

    env[0]["ThreadPoolExecutor"] = FailingPool
    assert "no worker available" in plugin.dispatch("welcome", {"side": "both"})["error"]
    assert log == []
    assert [n[1] for n in notifications] == ["error"]


@pytest.mark.parametrize("side", ("left", "right"))
@pytest.mark.parametrize("cycles, requested_speed, speed", ((1, 0.1, 0.2), (5, 1.0, 0.35)))
def test_clarify_preserves_arm_trajectory_and_speed(env, side, cycles, requested_speed, speed):
    plugin, log, _ = make(env)
    result = plugin.dispatch("clarify", {"side": side, "cycles": cycles, "speed": requested_speed})
    assert result["state"] == "running"
    sign = 1 if side == "left" else -1
    prepare = [-20, sign * 10, 0, -30, 0, 0, 0]
    extend = [-40, sign * 15, 0, -50, 0, 0, 0]
    spread = [-40, sign * 30, 0, -40, 0, 0, 0]
    poses = [prepare, extend] + [spread, extend] * cycles + [prepare, [0] * 7]
    frames = [entry for entry in log if entry[0] == "arm"]
    assert len(frames) == len(poses)
    for (_, selected, pose, frame_speed), expected in zip(frames, poses):
        assert selected == side
        assert pose == pytest.approx(expected)
        assert frame_speed == speed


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
