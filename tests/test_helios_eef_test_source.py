import threading
import time
from types import SimpleNamespace
from unittest.mock import AsyncMock, Mock

import pytest

from common.control.sink import ControlSink
from rokae.helios.eef_test_source import EefTestSource
from rokae.helios.servo_eef import HeliosServoEef, descriptor


POSE = (0.25, 0.2, 0.4, 0.0, 0.0, 0.6, 0.8)


@pytest.fixture
def pair(monkeypatch):
    monkeypatch.setenv("HELIOS_SERVO_EEF_ENABLED", "1")
    servo = HeliosServoEef({"state_url": "ws://localhost:8888/ws"}, "helios", None, threading.Lock())
    source = EefTestSource("helios", None, servo, completion=AsyncMock())
    source.publish = lambda data: servo._receive(SimpleNamespace(data=data))
    servo.input_topic = source.get_tool()["topic_out"][0]["topic"]
    servo.thread = Mock()
    servo.thread.is_alive.return_value = False
    servo._report(state="waiting", actual_tcp=POSE, actual_tcp_stamp_ms=int(time.time() * 1000) - 10)
    yield source, servo
    source.stop()


def execute(source, action):
    result = source.dispatch(action, {"confirm": True})
    source.response_sent(result["action_id"])
    return result["action_id"]


def receipt(source):
    source.receipts.submit(lambda: None).result(timeout=2)
    source.completion.assert_awaited_once()
    return source.completion.await_args.args[0]


@pytest.mark.parametrize("mode,action", [("hold", "execute_hold"), ("micro_z", "execute_micro_z")])
def test_motion_requires_explicit_boolean_each_time(pair, mode, action):
    source, servo = pair
    schema = source.get_tool()["inputSchema"]
    assert action in schema["x-completion"]["actions"]
    assert schema["properties"]["confirm"]["default"] is False
    source.dispatch("start", {"mode": mode, "confirm": True})
    if mode == "micro_z":
        source.dispatch("run_test", {})
    else:
        with pytest.raises(ValueError):
            source.dispatch("run_test", {"confirm": True})
    for args in ({}, {"confirm": 1}, {"confirm": "true"}, {"confirm": False}):
        with pytest.raises(ValueError, match="confirm=true"):
            source.dispatch(action, args)
    source._tick()
    assert servo._take() is None
    source.completion.assert_not_awaited()


@pytest.mark.parametrize("blocker,expected", [
    ("disabled", "disabled in this deployment"),
    ("unwired", "no input topic"),
    ("wrong_topic", "connected to /other/target"),
    ("paused", "is paused: TCP command stream expired"),
    ("preparing", "is preparing"),
    ("error", "is error: iNex planner fault"),
    ("stopping", "is stopping"),
    ("no_thread", "no active session"),
])
def test_hold_reports_why_receiver_is_unavailable(pair, blocker, expected):
    source, servo = pair
    source.dispatch("start", {"mode": "hold"})
    if blocker == "disabled":
        servo.enabled = False
    elif blocker == "unwired":
        servo.input_topic = None
    elif blocker == "wrong_topic":
        servo.input_topic = "/other/target"
    elif blocker == "stopping":
        servo.cancelled.set()
    elif blocker == "no_thread":
        servo.thread = None
    else:
        reasons = {"paused": "TCP command stream expired", "error": "iNex planner fault"}
        servo._report(state=blocker, reason=reasons.get(blocker))

    response = source.dispatch("execute_hold", {"confirm": True})
    assert response["state"] == "unavailable"
    assert expected in response["reason"]
    assert response["receiver_state"] == servo.info()["state"]
    assert response["receiver_input_topic"] == servo.input_topic
    assert "action_id" not in response
    source._tick()
    assert servo._take() is None
    source.completion.assert_not_awaited()


@pytest.mark.parametrize("terminal_state", ["paused", "idle"])
def test_canvas_stop_sending_cancels_preview_and_active_stream(pair, terminal_state):
    source, servo = pair
    assert "stop_sending" in source.get_tool()["inputSchema"]["x-action-params"]
    source.dispatch("start", {"mode": "micro_z"})
    source.dispatch("run_test", {})
    assert source.dispatch("stop_sending", {})["state"] == "idle"
    with pytest.raises(ValueError, match="Preview"):
        execute(source, "execute_micro_z")
    source.dispatch("start", {"mode": "hold"})
    execute(source, "execute_hold")
    source._tick()
    assert servo._take() is not None
    servo._report(state=terminal_state, stop_confirmed=True)
    assert source.dispatch("stop_sending", {})["sent"] == 1
    source._tick()
    assert servo._take() is None
    assert receipt(source)["state"] == "cancelled"


def test_validation_bundle_registers_both_cards_with_motion_disabled(monkeypatch):
    import sys
    from common import logsafe
    from common.vendor_runtime import DriverBundle

    monkeypatch.setattr(logsafe, "install", Mock())
    monkeypatch.setitem(sys.modules, "rokae.helios.depth", SimpleNamespace(create_depth_card=Mock()))
    monkeypatch.delenv("HELIOS_SERVO_EEF_ENABLED", raising=False)
    from rokae.helios.validation_main import validation_cards

    servo, source = validation_cards({"state_url": "ws://localhost:8888/ws"}, "helios", None, threading.Lock())
    try:
        registry = DriverBundle([servo, source]).get_all_tools()
        assert {tool["name"] for tool in registry} == {"servo_eef", "eef_test_source"}
        assert source.servo is servo and not servo.enabled
    finally:
        source.stop()


def test_preview_never_publishes(pair):
    source, servo = pair
    assert source.get_tool()["topic_out"][0]["format"] == servo.get_tool()["topic_in"][0]["format"]
    assert source.dispatch("run_test", {})["state"] == "preview"
    source._tick()
    assert servo._take() is None


@pytest.mark.parametrize("mode,expected", [("missing_obs", "obs_stamp_ms"),
                                            ("stale_obs", "limit 500 ms"), ("hold", None)])
def test_wire_admission_and_stop(pair, mode, expected):
    source, servo = pair
    source.dispatch("config", {"mode": mode})
    source.dispatch("start", {})
    source._tick()
    assert servo._take() is None
    if mode == "hold":
        execute(source, "execute_hold")
    else:
        source.dispatch("run_test", {})
    source._tick()
    packet = servo._take()
    assert packet["values"] == list(POSE)
    sink = ControlSink(descriptor("left"), lambda *_: None, require_observation=True)
    sink.rebase(POSE)
    outcome = sink.submit(packet)
    if expected:
        assert not outcome.applied and expected in outcome.reason
    else:
        assert outcome.applied
        assert packet["obs_stamp_ms"] == servo.info()["actual_tcp_stamp_ms"]
    source.dispatch("stop", {})
    source._tick()
    assert servo._take() is None


def test_hold_waits_for_mode_transition_before_timing_the_hold(pair, monkeypatch):
    source, servo = pair
    now = 10.0
    monkeypatch.setattr(time, "monotonic", lambda: now)
    source.dispatch("start", {"mode": "hold"})
    action_id = execute(source, "execute_hold")
    source._tick()
    assert servo._take() is not None

    servo._report(state="preparing", actual_tcp_stamp_ms=0)
    now += 3
    source._tick()
    assert source.dispatch("info", {})["sent"] == 1
    assert servo._take() is None
    source.completion.assert_not_awaited()

    servo._report(state="waiting", actual_tcp_stamp_ms=int(time.time() * 1000))
    source._tick()
    assert servo._take()["values"] == list(POSE)
    assert source.motion_start is None

    servo._report(state="running")
    source._tick()
    assert servo._take()["values"] == list(POSE)
    assert source.deadline == now + 2
    now += 2.01
    servo._report(state="paused", reason="TCP command stream expired", stop_confirmed=True)
    source._tick()
    result = receipt(source)
    assert (result["action_id"], result["state"], result["stop_confirmed"]) == (action_id, "completed", True)
    assert "read_timing" in source.get_tool()["inputSchema"]["x-action-params"]
    source.dispatch("config", {"mode": "preview"})
    source.dispatch("run_test", {})
    servo.timing.clear()
    history = source.dispatch("read_timing", {})
    assert history["pending_action_id"] is None
    assert history["last_action"]["action_id"] == action_id
    assert history["last_action"]["timing"]["received"] == 3
    assert history["last_action"]["stop_confirmed"] is True
    assert servo._take() is None


@pytest.mark.parametrize("event", ["expired", "restart", "cancel", "stale_feedback"])
def test_stream_ends_without_replaying_target(pair, event):
    source, servo = pair
    source.dispatch("start", {"mode": "hold"})
    execute(source, "execute_hold")
    if event == "expired":
        source.deadline = time.monotonic() - 1
    elif event == "restart":
        servo.thread = object()
    elif event == "cancel":
        servo.cancelled.set()
    else:
        servo._report(actual_tcp_stamp_ms=0)
    source._tick()
    assert servo._take() is None
    assert receipt(source)["state"] == "error"


def test_micro_preview_and_one_round_trip(pair, monkeypatch):
    source, servo = pair
    now = 10.0
    monkeypatch.setattr(time, "monotonic", lambda: now)
    source.dispatch("start", {"mode": "micro_z"})
    with pytest.raises(ValueError):
        execute(source, "execute_micro_z")
    preview = source.dispatch("run_test", {})
    assert preview["peak"][2] == pytest.approx(POSE[2] + 0.025)
    source._tick()
    assert servo._take() is None
    action_id = execute(source, "execute_micro_z")
    source._tick()
    assert servo._take()["values"] == list(POSE)
    actual = POSE
    heights = []
    tick_period = 0.05
    for i in range(1010):
        now = 10.1 + i * tick_period
        servo._report(state="running", actual_tcp=actual, actual_tcp_stamp_ms=int(time.time() * 1000))
        source._tick()
        actual = servo._take()["values"]
        assert actual[:2] + actual[3:] == list(POSE[:2] + POSE[3:])
        heights.append(actual[2] - POSE[2])
    assert min(heights) >= 0
    assert max(heights) == pytest.approx(0.025)
    assert heights[500] == pytest.approx(0.025)
    assert heights[1000:] == [0.0] * 10
    assert max(abs(b - a) / tick_period for a, b in zip(heights, heights[1:])) < 0.0016
    now += 0.06
    servo._report(state="paused", reason="TCP command stream expired", stop_confirmed=True)
    source._tick()
    assert servo._take() is None
    result = receipt(source)
    assert result["state"] == "completed" and result["action_id"] == action_id
    assert "last_packet" not in result and len(__import__("json").dumps(result)) < 600
    assert "last_packet" in source.dispatch("info", {})
    assert result["stop_confirmed"] is True


@pytest.mark.parametrize("fault,reason", [
    ("restart", None),
    ("drift", None),
    ("timeout", "exceeded 120 ms"),
    ("lag", "position error 2.000 mm exceeded 1 mm"),
    ("orientation", "orientation error 73.740 deg exceeded 1 deg"),
    ("rejection", "target rejected by servo_eef: Stale observation"),
])
def test_micro_fault_does_not_publish(pair, fault, reason):
    source, servo = pair
    source.dispatch("start", {"mode": "micro_z"})
    source.dispatch("run_test", {})
    if fault in ("restart", "drift"):
        if fault == "restart":
            servo.thread = object()
        else:
            servo._report(actual_tcp=(0.251, *POSE[1:]))
        with pytest.raises(ValueError):
            execute(source, "execute_micro_z")
    else:
        execute(source, "execute_micro_z")
        if fault == "timeout":
            source.last_tick -= 0.2
        elif fault == "lag":
            servo._report(actual_tcp=(0.252, *POSE[1:]))
        elif fault == "orientation":
            servo._report(actual_tcp=(*POSE[:3], 0, 0, 0, 1))
        elif fault == "rejection":
            servo._report(command_rejection="Stale observation")
        servo._report(state="paused", reason="TCP command stream expired", stop_confirmed=True)
        # Keep the running snapshot available to the tick, then confirm stop in the receipt.
        status = servo.info()
        status["state"] = "running"
        servo.info = Mock(side_effect=[status, servo.info()])
    source._tick()
    assert servo._take() is None
    if reason:
        result = receipt(source)
        assert result["state"] == "error"
        assert result["stop_confirmed"] is True
        assert reason in result["reason"]


def test_receipt_waits_for_reply_and_halt_and_is_not_duplicated(pair):
    source, servo = pair
    source.dispatch("start", {"mode": "hold"})
    action = source.dispatch("execute_hold", {"confirm": True})["action_id"]
    joined = threading.Event()
    servo.thread.join.side_effect = lambda timeout: joined.set()
    servo._report(state="error", stop_confirmed=False, reason="halt failed")
    source._tick()
    assert joined.wait(1)
    source.dispatch("stop_sending", {})
    source.completion.assert_not_awaited()
    source.response_sent(action)
    result = receipt(source)
    assert result["action_id"] == action and result["state"] == "error"
    assert "halt failed" in result["reason"]
