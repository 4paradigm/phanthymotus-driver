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
        yield plugin, node
    finally:
        plugin.stop()


def test_canvas_discovers_wired_input_before_start(speaker):
    plugin, node = speaker
    card = plugin.get_tool()
    assert (plugin.PREFIX, card["name"], card["type"]) == ("speaker", "speaker", "actuator")
    endpoint = {"format": "audio/pcm-16k", "message_type": "audio_msgs/msg/AudioChunk"}
    assert plugin.dispatch("info", {})["topic_in"] == card["topic_in"] == [endpoint]
    wired = plugin.dispatch("info", {"input_topic": "/perception/tts"})
    assert wired["state"] == "idle"
    assert wired["topic_in"] == [{**endpoint, "topic": "/perception/tts"}]
    node.create_subscription.assert_not_called()


def test_canvas_start_waits_for_audio_and_stop_unsubscribes(speaker):
    plugin, node = speaker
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
