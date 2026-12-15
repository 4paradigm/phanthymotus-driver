import threading
import time
from types import SimpleNamespace

import pytest

from common.control.sink import ControlSink
from rokae.helios.eef_test_source import EefTestSource
from rokae.helios.servo_eef import HeliosServoEef, descriptor


POSE = (0.25, 0.2, 0.4, 0.0, 0.0, 0.6, 0.8)


@pytest.fixture
def pair(monkeypatch):
    monkeypatch.setenv("HELIOS_SERVO_EEF_ENABLED", "1")
    servo = HeliosServoEef({"state_url": "ws://localhost:8888/ws"}, "helios", None, threading.Lock())
    source = EefTestSource("helios", None, servo)
    source.publish = lambda data: servo._receive(SimpleNamespace(data=data))
    servo.input_topic = source.get_tool()["topic_out"][0]["topic"]
    servo.thread = object()
    servo._report(state="waiting", actual_tcp=POSE, actual_tcp_stamp_ms=int(time.time() * 1000) - 10)
    return source, servo


def test_canvas_stop_sending_cancels_preview_and_active_stream(pair):
    source, servo = pair
    assert "stop_sending" in source.get_tool()["inputSchema"]["x-action-params"]
    source.dispatch("start", {"mode": "micro_z"})
    source.dispatch("run_test", {})
    assert source.dispatch("stop_sending", {})["state"] == "idle"
    with pytest.raises(ValueError, match="Preview"):
        source.dispatch("execute_micro_z", {})
    source.dispatch("start", {"mode": "hold"})
    source.dispatch("run_test", {})
    source._tick()
    assert servo._take() is not None
    assert source.dispatch("stop_sending", {})["sent"] == 1
    source._tick()
    assert servo._take() is None
    assert servo.info()["state"] == "waiting"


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


@pytest.mark.parametrize("event", ["expired", "restart", "cancel", "stale_feedback"])
def test_stream_ends_without_replaying_target(pair, event):
    source, servo = pair
    source.dispatch("start", {"mode": "hold"})
    source.dispatch("run_test", {})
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
    assert source.dispatch("info", {})["state"] == ("completed" if event == "expired" else "error")


def test_micro_preview_and_one_round_trip(pair, monkeypatch):
    source, servo = pair
    now = 10.0
    monkeypatch.setattr(time, "monotonic", lambda: now)
    source.dispatch("start", {"mode": "micro_z"})
    with pytest.raises(ValueError):
        source.dispatch("execute_micro_z", {})
    preview = source.dispatch("run_test", {})
    assert preview["peak"][2] == pytest.approx(POSE[2] + 0.003)
    source._tick()
    assert servo._take() is None
    source.dispatch("execute_micro_z", {})
    source._tick()
    assert servo._take()["values"] == list(POSE)
    actual = POSE
    heights = []
    for i in range(90):
        now = 10.1 + i / 20
        servo._report(state="running", actual_tcp=actual, actual_tcp_stamp_ms=int(time.time() * 1000))
        source._tick()
        actual = servo._take()["values"]
        assert actual[:2] + actual[3:] == list(POSE[:2] + POSE[3:])
        heights.append(actual[2] - POSE[2])
    assert min(heights) >= 0
    assert max(heights) == pytest.approx(0.003)
    assert heights[40] == pytest.approx(0.003)
    assert heights[-1] == 0
    now += 0.06
    source._tick()
    assert servo._take() is None
    assert source.dispatch("info", {})["state"] == "completed"


@pytest.mark.parametrize("fault", ["restart", "drift", "timeout", "lag", "rejection"])
def test_micro_fault_does_not_publish(pair, fault):
    source, servo = pair
    source.dispatch("start", {"mode": "micro_z"})
    source.dispatch("run_test", {})
    if fault in ("restart", "drift"):
        if fault == "restart":
            servo.thread = object()
        else:
            servo._report(actual_tcp=(0.251, *POSE[1:]))
        with pytest.raises(ValueError):
            source.dispatch("execute_micro_z", {})
    else:
        source.dispatch("execute_micro_z", {})
        if fault == "timeout":
            source.last_tick -= 0.2
        elif fault == "lag":
            servo._report(actual_tcp=(0.252, *POSE[1:]))
        else:
            servo._report(command_rejection="rejected")
    source._tick()
    assert servo._take() is None
