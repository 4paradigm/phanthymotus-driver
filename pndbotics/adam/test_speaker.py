"""Check the canvas speaker contract without ROS or ALSA hardware."""

import importlib.util
import sys
from pathlib import Path
from types import ModuleType, SimpleNamespace
from unittest.mock import Mock

import pytest


@pytest.fixture
def speaker(monkeypatch):
    node = Mock()
    for name, attrs in {
        "audio_msgs.msg": {"AudioChunk": object},
        "rclpy.node": {"Node": lambda *args, **kwargs: node},
        "rclpy.qos": {"QoSProfile": Mock(), "ReliabilityPolicy": SimpleNamespace(BEST_EFFORT=1)},
    }.items():
        module = ModuleType(name)
        module.__dict__.update(attrs)
        monkeypatch.setitem(sys.modules, name, module)

    spec = importlib.util.spec_from_file_location("adam_speaker_contract", Path(__file__).with_name("adam_speaker.py"))
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    plugin = module.SpeakerPlugin({"device": "hw:CARD=L16K6Ch,DEV=0"}, "adam", Mock())
    try:
        yield plugin, node, module
    finally:
        plugin.stop()


def test_canvas_discovers_wired_input_before_start(speaker):
    plugin, node, _ = speaker
    card = plugin.get_tool()
    assert (plugin.PREFIX, card["name"], card["type"]) == ("speaker", "speaker", "actuator")
    endpoint = {"format": "audio/pcm-16k", "message_type": "audio_msgs/msg/AudioChunk"}
    assert plugin.dispatch("info", {})["topic_in"] == card["topic_in"] == [endpoint]
    wired = plugin.dispatch("info", {"input_topic": "/perception/tts"})
    assert wired["state"] == "idle"
    assert wired["topic_in"] == [{**endpoint, "topic": "/perception/tts"}]
    node.create_subscription.assert_not_called()


def test_canvas_start_waits_for_audio_and_stop_unsubscribes(speaker):
    plugin, node, _ = speaker
    assert plugin.dispatch("start", {})["state"] == "error"
    args = {"input_topic": "/perception/tts"}
    result = plugin.dispatch("start", args)
    assert result["state"] == "ready"
    assert result["topic_in"][0]["topic"] == args["input_topic"]
    assert plugin.dispatch("info", {})["topic_in"] == result["topic_in"]
    assert plugin.dispatch("start", args)["state"] == "ready"
    node.create_subscription.assert_called_once()
    assert plugin.dispatch("stop", {}) == {"state": "idle"}
    node.destroy_subscription.assert_called_once_with(node.create_subscription.return_value)
    assert plugin.dispatch("info", {})["input_topic"] is None


def test_audio_filters_invalid_chunks_and_finishes_on_eof(speaker, monkeypatch):
    plugin, node, module = speaker
    process = Mock()
    popen = Mock(return_value=process)
    monkeypatch.setattr(module.subprocess, "Popen", popen)
    complete = module.threading.Event()

    def wait_for_playback(**_):
        complete.set()
        return 0

    process.wait.side_effect = wait_for_playback
    plugin.dispatch("start", {"input_topic": "/perception/tts"})
    receive = node.create_subscription.call_args.args[2]
    pcm = b"\x00\x01" * 32
    receive(SimpleNamespace(format="audio/other", data=pcm))
    receive(SimpleNamespace(format=module.FORMAT, data=b"\x00"))
    receive(SimpleNamespace(format=module.FORMAT, data=pcm))
    receive(SimpleNamespace(format=module.FORMAT, data=module.EOF))
    assert complete.wait(timeout=2)
    plugin.stop()
    popen.assert_called_once()
    process.stdin.write.assert_called_once_with(pcm)
    process.stdin.close.assert_called_once()
    assert plugin.dispatch("info", {})["utterances_played"] == 1


def test_queue_overflow_does_not_block_ros_callback(speaker, monkeypatch):
    plugin, node, module = speaker
    monkeypatch.setattr(plugin, "_play", lambda _queue, stopped: stopped.wait())
    plugin.dispatch("start", {"input_topic": "/perception/tts"})
    receive = node.create_subscription.call_args.args[2]
    chunk = SimpleNamespace(format=module.FORMAT, data=b"\x00\x01")
    for _ in range(129):
        receive(chunk)
    assert "queue full" in plugin.dispatch("info", {})["error"]
