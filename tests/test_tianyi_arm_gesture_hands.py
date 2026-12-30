"""Tianyi `arm_gesture`: open palms, the clarify gesture, and completion reporting.

Extracts the card from device.py without ROS and records what reaches the arm
and Inspire hand publishers.
"""
import ast
import math
from pathlib import Path
import sys
import threading
import types
from uuid import uuid4

import pytest


SOURCE = Path(__file__).resolve().parents[1] / "x-humanoid/tianyi2.0/device.py"
GESTURES = ("salute", "welcome", "raise", "shake_hands", "high_five", "clarify")
OPEN = [1.0] * 6


class Sequence:
    """Runs the worker inline; `cancel_after` cancels after that many waits."""

    def __init__(self, cancel_after=None):
        self.cancel_after = cancel_after
        self.cancelled = False

    def start(self, worker, on_done=None):
        event, waits = threading.Event(), [0]
        wait = event.wait

        def counted(seconds):
            waits[0] += 1
            if self.cancel_after is not None and waits[0] >= self.cancel_after:
                event.set()
            return event.is_set()

        event.wait = counted
        worker(event)
        if on_done:
            on_done(event.is_set())

    def cancel(self):
        self.cancelled = True
        return True


class HandPublisher:
    def __init__(self, side, log):
        self.side, self.log, self.subscribers = side, log, 1

    def get_subscription_count(self):
        return self.subscribers

    def publish(self, msg):
        self.log.append(("hand", self.side, list(msg.position)))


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
    ns = {"math": math, "threading": threading, "uuid4": uuid4, "Node": object,
          "_RELIABLE_QOS": object(),
          "_acp_notify": lambda *args: notifications.append(args)}
    wanted = ("ArmGesturePlugin", "HandPlugin", "_inspire_hand_command", "_clamp", "_deg2rad")
    source = ast.parse(SOURCE.read_text()).body
    nodes = [n for n in source
             if isinstance(n, (ast.ClassDef, ast.FunctionDef)) and n.name in wanted]
    nodes += [n for n in source if isinstance(n, ast.Assign)
              and any(isinstance(t, ast.Name) and t.id == "_RATED_MOTOR_CURRENT_A"
                      for t in n.targets)]
    exec(compile(ast.Module(body=nodes, type_ignores=[]), str(SOURCE), "exec"), ns)
    return ns, notifications


def make(env, sequence=None):
    ns, notifications = env
    cls = ns["ArmGesturePlugin"]
    plugin = cls.__new__(cls)
    log = []
    plugin._hand_publishers = {s: HandPublisher(s, log) for s in ("left", "right")}
    plugin._hand = None
    plugin._sequence = sequence or Sequence()
    plugin._preflight = lambda side: None
    plugin._feedback_snapshot = lambda side: (0, {})
    plugin._wait_for_arm_feedback = lambda *args: {"state": "moving"}

    def arm(msg):
        ids = [cmd.name for cmd in msg.cmds]
        side = "both" if len(ids) == 14 else "left" if ids[0] == 11 else "right"
        log.append(("arm", side, [math.degrees(cmd.pos) for cmd in msg.cmds], msg.cmds[0].spd))

    plugin._publisher = types.SimpleNamespace(publish=arm)
    return plugin, log, notifications


@pytest.mark.parametrize("action", GESTURES)
@pytest.mark.parametrize("side", ("left", "right", "both"))
def test_gesture_opens_selected_palms_once_then_runs_the_arm(env, action, side):
    plugin, log, notifications = make(env)
    result = plugin.dispatch(action, {"side": side, "salute_side": side, "cycles": 1})
    if side == "both" and action in ("salute", "clarify"):
        assert result["state"] == "error" and log == []
        return
    sides = ["left", "right"] if side == "both" else [side]
    assert result["state"] == "running"
    assert result["palm_opened"] == sides
    assert log[:len(sides)] == [("hand", s, OPEN) for s in sides]
    assert all(entry[:2] == ("arm", side) for entry in log[len(sides):])
    assert log[-1][2] == [0] * (7 * len(sides))
    assert notifications[-1][:2] == (result["action_id"], "completed")


@pytest.mark.parametrize("side", ("left", "right", "both"))
def test_reset_opens_palms_and_returns_to_neutral(env, side):
    plugin, log, _ = make(env)
    result = plugin.dispatch("reset", {"side": side})
    sides = ["left", "right"] if side == "both" else [side]
    assert result["state"] == "moving" and result["palm_opened"] == sides
    assert plugin._sequence.cancelled
    assert [e for e in log if e[0] == "arm"] == [("arm", side, [0] * (7 * len(sides)), 0.5)]


@pytest.mark.parametrize("action", ("welcome", "reset"))
def test_a_missing_hand_controller_does_not_stop_the_arm(env, action):
    plugin, log, _ = make(env)
    plugin._hand_publishers["left"].subscribers = 0
    del plugin._hand_publishers["right"]
    result = plugin.dispatch(action, {"side": "both"})
    assert result["palm_opened"] == [] and result["palm_not_opened"] == ["left", "right"]
    assert log and all(entry[0] == "arm" for entry in log)


def test_open_palm_matches_the_hand_card(env):
    ns, _ = env
    msg = ns["_inspire_hand_command"](ns["HandPlugin"]._GESTURE_PRESETS["open_palm"])
    assert msg.name == ["1", "2", "3", "4", "5", "6"] and msg.position == OPEN


@pytest.mark.parametrize("action", ("clarify", "reset"))
def test_preflight_failure_moves_nothing(env, action):
    plugin, log, _ = make(env)
    plugin._preflight = lambda side: {"state": "error", "code": "emergency_stop_active"}
    assert plugin.dispatch(action, {})["code"] == "emergency_stop_active"
    assert log == []


def test_joint_limit_failure_moves_nothing(env):
    plugin, log, _ = make(env)
    plugin._pose_violations = lambda *args: [{"joint": "shoulder_pitch"}]
    assert plugin.dispatch("clarify", {})["code"] == "arm_pose_out_of_range"
    assert log == []


@pytest.mark.parametrize("action", ("cancel", "stop", "info", "start"))
def test_non_motion_actions_send_nothing(env, action):
    plugin, log, _ = make(env)
    result = plugin.dispatch(action, {})
    assert log == []
    if action in ("cancel", "stop"):
        assert result == {"state": "cancelled" if action == "cancel" else "idle", "cancelled": True}


def test_cancel_mid_sequence_reports_cancelled(env):
    plugin, log, notifications = make(env, Sequence(cancel_after=1))
    plugin.dispatch("clarify", {})
    assert [e[0] for e in log] == ["hand", "arm"]
    assert notifications[-1][1] == "cancelled"


def test_arm_publish_failure_reports_error_not_completed(env):
    plugin, log, notifications = make(env)
    plugin._publish_pose = lambda *args: {"error": "publish failed"}
    plugin.dispatch("welcome", {})
    assert notifications[-1][1] == "error"
    assert notifications[-1][2]["error"] == "publish failed"


@pytest.mark.parametrize("side", ("left", "right"))
@pytest.mark.parametrize("cycles, requested, speed", ((1, 0.1, 0.2), (5, 1.0, 0.35)))
def test_clarify_trajectory_and_speed_cap(env, side, cycles, requested, speed):
    plugin, log, _ = make(env)
    result = plugin.dispatch("clarify", {"side": side, "cycles": cycles, "speed": requested})
    assert result["speed"] == speed
    sign = 1 if side == "left" else -1
    prepare = [-20, sign * 10, 0, -30, 0, 0, 0]
    extend = [-40, sign * 15, 0, -50, 0, 0, 0]
    spread = [-40, sign * 30, 0, -40, 0, 0, 0]
    expected = [prepare, extend] + [spread, extend] * cycles + [prepare, [0] * 7]
    frames = [e for e in log if e[0] == "arm"]
    assert [f[2] for f in frames] == [pytest.approx(p) for p in expected]
    assert all(f[1] == side and f[3] == speed for f in frames)


def test_schema_claims_hands_and_completes_every_gesture(env):
    plugin, _, _ = make(env)
    schema = plugin.get_tool()["inputSchema"]
    assert set(schema["x-resource"]) == {"arm_l", "arm_r", "hand_l", "hand_r"}
    assert set(schema["x-completion"]["actions"]) == set(GESTURES)
