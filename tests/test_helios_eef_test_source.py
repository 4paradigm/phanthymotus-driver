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
