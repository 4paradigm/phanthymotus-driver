"""ArmCafe ext_speaker tests: synthetic PCM through pipes, no audio hardware or ROS needed."""

from __future__ import annotations

import os
import queue
import select
import subprocess
import sys
import time
import unittest
from contextlib import ExitStack
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import ANY, Mock, patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from qarmbot.armcafe import ext_speaker

HDMI = "alsa_output.pci-0000_00_1f.3.hdmi-stereo"
USB = "alsa_output.usb-C-Media_Electronics_Inc._USB_Audio_Device-00.analog-stereo"
JACK = "alsa_output.pci-0000_00_1f.3.analog-stereo"
TOPIC = "/qarmbot_armcafe/tts/card_a"
FORMAT = "audio/pcm-16k"
HDMI_BLOCK = f"""Sink #0
	State: SUSPENDED
	Name: {HDMI}
	Description: Built-in Audio Digital Stereo (HDMI)
	Mute: no
	Properties:
		device.class = "sound"
		device.bus = "pci"
"""
USB_BLOCK = f"""Sink #3
	State: RUNNING
	Name: {USB}
	Description: USB Audio Device Analog Stereo
	Mute: no
	Properties:
		device.bus = "usb"
		device.class = "sound"
		device.description = "USB Audio Device Analog Stereo"
"""
JACK_BLOCK = f"""Sink #5
	State: SUSPENDED
	Name: {JACK}
	Description: Built-in Audio Analog Stereo
	Mute: no
"""
SINKS = HDMI_BLOCK + USB_BLOCK
THREE = SINKS + JACK_BLOCK
FRAME = bytes(range(256)) * 4
EOF_MAGIC = b"\x01\x00\xff\xff\x01\x00\xff\xff"


class FakeProcess:
    def __init__(self, command):
        self.command = command
        reader, writer = os.pipe()
        self.reader = os.fdopen(reader, "rb", buffering=0)
        self.stdin = os.fdopen(writer, "wb", buffering=0)
        err_reader, err_writer = os.pipe()
        self.stderr = os.fdopen(err_reader, "rb", buffering=0)
        self.err_writer = err_writer
        self.returncode = None

    def poll(self):
        return self.returncode

    def terminate(self):
        self.returncode = -15

    def kill(self):
        self.returncode = -9

    def wait(self, timeout=None):
        return self.returncode

    def crash(self, code, message=b""):
        os.write(self.err_writer, message)
        os.close(self.err_writer)
        self.returncode = code


class SinkParsingTests(unittest.TestCase):
    def test_only_sound_sinks_are_selectable(self):
        text = SINKS + 'Sink #9\n\tState: RUNNING\n\tName: auto_null\n\tDescription: Dummy Output\n' \
                       '\tMute: no\n\tProperties:\n\t\tdevice.class = "abstract"\n'
        devices = ext_speaker._sinks(text)
        self.assertEqual([HDMI, USB], list(devices))
        self.assertEqual(3, devices[USB]["sink_id"])
        self.assertIs(False, devices[USB]["muted"])
        self.assertEqual({}, ext_speaker._sinks(""))
        self.assertEqual({}, ext_speaker._sinks("Sink #x\n\tName: alsa_output.usb-Bad\n"))
        self.assertIsNone(ext_speaker._sinks('Sink #2\n\tName: alsa_output.usb-Mic\n')["alsa_output.usb-Mic"]["muted"])


class ExtSpeakerTests(unittest.TestCase):
    def setUp(self):
        stack = ExitStack()
        self.addCleanup(stack.close)
        self.processes = []
        self.run = stack.enter_context(patch.object(ext_speaker.subprocess, "run"))
        self.run.return_value = SimpleNamespace(stdout=SINKS)
        self.spawn = stack.enter_context(patch.object(ext_speaker.subprocess, "Popen", side_effect=self._spawn))
        self.node = Mock()
        self.qos = Mock()
        stack.enter_context(patch.dict(sys.modules, {
            "audio_msgs.msg": SimpleNamespace(AudioChunk=object),
            "rclpy.qos": SimpleNamespace(
                QoSProfile=self.qos, HistoryPolicy=SimpleNamespace(KEEP_LAST="keep_last"),
                ReliabilityPolicy=SimpleNamespace(BEST_EFFORT="best_effort"),
                DurabilityPolicy=SimpleNamespace(VOLATILE="volatile"),
            ),
            "rclpy.node": SimpleNamespace(Node=self.node),
        }))
        self.executor = Mock()
        self.ros = SimpleNamespace(ctx_core=None, executor_core=None, ctx_robot=object(),
                                   executor_robot=self.executor)
        self.plugin = ext_speaker.ExtSpeakerPlugin(self.ros)
        stack.callback(self.plugin.stop)
        self.plugin.start()
        self.clock_offset = 0

    def _spawn(self, command, **kwargs):
        process = FakeProcess(command)
        self.processes.append(process)
        return process

    def call(self, action="start", instance_id="card-a", **args):
        return self.plugin.dispatch(action, {"instance_id": instance_id, **args})

    def feed(self, pcm=FRAME, fmt=FORMAT, index=-1):
        callback = self.node.return_value.create_subscription.call_args_list[index].args[2]
        callback(SimpleNamespace(format=fmt, data=pcm))

    def wait_for(self, predicate):
        until = time.monotonic() + 2
        while not predicate():
            if time.monotonic() > until:
                self.fail("timed out waiting for simulated playback")
            time.sleep(0.005)

    def read_pcm(self, process, size, timeout=2):
        data = bytearray()
        deadline = time.monotonic() + timeout
        while len(data) < size:
            remaining = deadline - time.monotonic()
            self.assertGreater(remaining, 0, "timed out waiting for PCM on paplay stdin")
            ready, _, _ = select.select([process.reader], [], [], remaining)
            self.assertTrue(ready, "timed out waiting for PCM on paplay stdin")
            data.extend(os.read(process.reader.fileno(), size - len(data)))
        return bytes(data)

    def refresh_after_ttl(self):
        self.clock_offset += 10
        with patch.object(ext_speaker.time, "monotonic", return_value=time.monotonic() + self.clock_offset):
            self.plugin.refresh_devices()

    def test_tool_definition_and_selector(self):
        tool = self.plugin.get_tool()
        self.assertEqual(("ext_speaker", "actuator", True), (tool["name"], tool["type"], tool["multiInstance"]))
        self.assertEqual([{"format": FORMAT, "message_type": "audio_msgs/msg/AudioChunk"}], tool["topic_in"])
        self.assertNotIn("topic_out", tool)
        schema = tool["inputSchema"]
        self.assertEqual("mouth", schema["x-resource"])
        self.assertEqual(["action"], schema["required"])
        self.assertEqual(["start", "stop", "info", "get_volume", "set_volume"],
                         schema["properties"]["action"]["enum"])
        self.assertEqual(["input_topic"], schema["x-action-params"]["start"]["params"])
        prop = tool["configSchema"]["properties"]["device_index"]
        self.assertEqual("instance", prop["scope"])
        self.assertEqual([HDMI, USB], [option["const"] for option in prop["oneOf"]])
        self.assertIn("USB Audio Device Analog Stereo", prop["oneOf"][1]["title"])
        calls = self.run.call_count
        self.plugin.get_tool()
        self.assertEqual(calls, self.run.call_count)
        self.run.return_value.stdout = ""
        self.refresh_after_ttl()
        self.assertEqual([{"const": "", "title": "未检测到扬声器"}],
                         self.plugin.get_tool()["configSchema"]["properties"]["device_index"]["oneOf"])
        self.spawn.assert_not_called()

    def test_device_listing_is_cached_and_shared_with_info(self):
        self.assertEqual(["pactl", "list", "sinks"], self.run.call_args.args[0])
        self.assertEqual(0.6, self.run.call_args.kwargs["timeout"])
        idle = self.plugin.dispatch("info", {})
        self.assertEqual("idle", idle["state"])
        self.assertEqual([], idle["topic_in"])
        self.assertEqual([], idle["active_instances"])
        self.assertEqual([HDMI, USB], [device["index"] for device in idle["available_devices"]])
        self.assertEqual(1, self.run.call_count)
        self.run.side_effect = subprocess.TimeoutExpired("pactl", 0.6)
        self.refresh_after_ttl()
        self.assertIn("discovery_error", self.call("info"))
        self.assertEqual(2, self.run.call_count)
        self.run.side_effect = None
        self.refresh_after_ttl()
        info = self.call("info")
        self.assertNotIn("discovery_error", info)
        self.assertEqual([HDMI, USB], [device["index"] for device in info["available_devices"]])

    def test_start_streams_pcm_to_the_selected_sink(self):
        self.assertTrue(self.call("config", device_index=USB)["configured"])
        self.spawn.assert_not_called()
        result = self.call(input_topic=TOPIC)
        self.assertEqual("ready", result["state"])
        self.assertEqual(USB, result["device_index"])
        self.assertEqual([{"topic": TOPIC, "format": FORMAT}], result["topic_in"])
        player, = self.processes
        self.assertEqual("paplay", player.command[0])
        for flag in ("--raw", "--channels=1", "--format=s16le", "--rate=16000", f"--device={USB}"):
            self.assertIn(flag, player.command)
        self.node.assert_called_once_with("armcafe_ext_speaker_card_a", context=self.ros.ctx_robot)
        self.executor.add_node.assert_called_once_with(self.node.return_value)
        self.qos.assert_called_once_with(depth=10, history="keep_last", reliability="best_effort",
                                         durability="volatile")
        self.node.return_value.create_subscription.assert_called_once_with(
            ANY, TOPIC, ANY, self.qos.return_value)
        self.feed()
        self.feed(EOF_MAGIC)
        self.feed()
        self.assertEqual(FRAME * 2, self.read_pcm(player, 2 * len(FRAME)))
        self.wait_for(lambda: self.call("info")["chunks_played"] == 2)
        play = self.plugin._playbacks["card-a"]
        play.last_chunk = time.monotonic()
        info = self.call("info")
        self.assertEqual("playing", info["state"])
        self.assertEqual([{"topic": TOPIC, "format": FORMAT}], info["topic_in"])
        self.assertEqual(["card-a"], info["active_instances"])
        play.last_chunk = time.monotonic() - 1
        self.assertEqual("ready", self.call("status")["state"])
        subscription = self.node.return_value.create_subscription.return_value
        self.assertEqual("idle", self.call("stop")["state"])
        self.assertTrue(player.stdin.closed)
        self.assertEqual(b"", os.read(player.reader.fileno(), 16))
        self.node.return_value.destroy_subscription.assert_called_once_with(subscription)
        self.executor.remove_node.assert_called_once_with(self.node.return_value)
        self.node.return_value.destroy_node.assert_called_once()
        self.assertEqual("idle", self.call("stop")["state"])
        self.assertEqual("idle", self.call("info")["state"])

    def test_core_context_is_preferred_when_the_driver_has_two(self):
        self.ros.ctx_core, self.ros.executor_core = object(), Mock()
        self.call("config", device_index=USB)
        self.assertEqual("ready", self.call(input_topic=TOPIC)["state"])
        self.node.assert_called_once_with("armcafe_ext_speaker_card_a", context=self.ros.ctx_core)
        self.ros.executor_core.add_node.assert_called_once_with(self.node.return_value)
        self.executor.add_node.assert_not_called()

    def test_repeated_start_reads_the_device_list_again(self):
        self.call("config", device_index=USB)
        self.call(input_topic="/ns/tts/a")
        self.assertEqual("ready", self.call(input_topic="/ns/tts/a")["state"])
        self.assertEqual(1, len(self.processes))
        self.run.return_value.stdout = HDMI_BLOCK
        removed = self.call(input_topic="/ns/tts/a")
        self.assertEqual("Selected speaker is unavailable", removed["error"])
        self.assertEqual(1, len(self.processes))
        self.assertEqual("ready", self.call("info")["state"])
        self.run.return_value.stdout = SINKS
        self.processes[0].crash(1)
        self.assertEqual("ready", self.call(input_topic="/ns/tts/a")["state"])
        self.assertEqual(2, len(self.processes))
        self.assertTrue(self.processes[0].stdin.closed)
        self.assertEqual("ready", self.call(input_topic="/ns/tts/b")["state"])
        self.assertEqual(3, len(self.processes))
        topics = [call.args[1] for call in self.node.return_value.create_subscription.call_args_list]
        self.assertEqual(["/ns/tts/a", "/ns/tts/a", "/ns/tts/b"], topics)
        self.assertEqual(2, self.node.return_value.destroy_node.call_count)
        self.assertEqual(["/ns/tts/b"], [entry["topic"] for entry in self.call("info")["topic_in"]])

    def test_stop_reports_a_writer_that_does_not_exit(self):
        self.call(input_topic=TOPIC, device_index=USB)
        stuck = Mock()
        stuck.is_alive.return_value = True
        self.plugin._playbacks["card-a"].thread = stuck
        self.assertEqual("Speaker is still stopping", self.call("stop")["error"])
        self.assertTrue(self.processes[0].stdin.closed)

    def test_config_while_running_defers_the_device_change(self):
        self.run.return_value.stdout = THREE
        self.call("config", device_index=USB)
        self.assertEqual("ready", self.call(input_topic=TOPIC)["state"])
        self.assertFalse(self.call("config")["pending_restart"])
        self.assertTrue(self.call("config", device_index=JACK)["pending_restart"])
        info = self.call("info")
        self.assertTrue(info["pending_restart"])
        self.assertEqual(USB, info["device_index"])
        self.assertEqual(1, len(self.processes))
        with self.assertRaisesRegex(ValueError, "Stop this instance"):
            self.call(input_topic=TOPIC, device_index=JACK)
        self.assertEqual("idle", self.call("stop")["state"])
        restarted = self.call(input_topic=TOPIC)
        self.assertEqual(JACK, restarted["device_index"])
        self.assertIn(f"--device={JACK}", self.processes[-1].command)
        self.assertFalse(self.call("info")["pending_restart"])

    def test_pending_device_survives_repeat_start_and_topic_change(self):
        self.run.return_value.stdout = THREE
        self.call(input_topic=TOPIC, device_index=USB)
        self.call("config", device_index=JACK)
        self.assertEqual(USB, self.call(input_topic=TOPIC)["device_index"])
        self.assertEqual(1, len(self.processes))
        self.assertEqual(USB, self.call(input_topic="/ns/tts/new")["device_index"])
        self.assertTrue(self.call("info")["pending_restart"])
        self.call("stop")
        self.assertEqual(JACK, self.call(input_topic=TOPIC)["device_index"])
        self.assertFalse(self.call("info")["pending_restart"])

    def test_selection_rules(self):
        result = self.call(input_topic=TOPIC)
        self.assertEqual("error", result["state"])
        self.assertEqual("Select a speaker", result["error"])
        self.run.return_value.stdout = HDMI_BLOCK
        self.assertEqual(HDMI, self.call(input_topic=TOPIC)["device_index"])
        self.call("stop")
        self.run.return_value.stdout = SINKS
        self.assertEqual(HDMI, self.call(input_topic=TOPIC)["device_index"])
        self.call("stop")
        self.call("config", device_index=JACK)
        result = self.call(input_topic=TOPIC)
        self.assertEqual("Selected speaker is unavailable", result["error"])
        self.run.return_value.stdout = ""
        result = self.call(instance_id="card-b", input_topic=TOPIC)
        self.assertEqual("No speaker detected", result["error"])
        self.run.return_value.stdout = SINKS
        self.assertTrue(self.call("config", instance_id="", device_index=USB)["configured"])
        self.assertEqual(USB, self.call(instance_id="card-b", input_topic=TOPIC)["device_index"])
        self.assertEqual(3, len(self.processes))
        self.spawn.assert_called_with(["paplay", f"--device={USB}", "--raw", "--format=s16le", "--rate=16000",
                                       "--channels=1", f"--latency-msec={ext_speaker._LATENCY_MSEC}"],
                                      env=ANY, stdin=subprocess.PIPE, stdout=subprocess.DEVNULL,
                                      stderr=subprocess.PIPE, bufsize=0)

    def test_muted_speaker_is_refused_without_touching_the_mixer(self):
        self.run.return_value.stdout = USB_BLOCK.replace("Mute: no", "Mute: yes")
        result = self.call(input_topic=TOPIC, device_index=USB)
        self.assertEqual("error", result["state"])
        self.assertIn("muted", result["error"])
        self.spawn.assert_not_called()
        self.assertTrue(self.call("info")["available_devices"][0]["muted"])
        self.assertEqual(1.5, self.run.call_args.kwargs["timeout"])
        self.assertTrue(all(call.args[0] == ["pactl", "list", "sinks"] for call in self.run.call_args_list))

    def test_sink_conflicts_and_instance_isolation(self):
        self.assertEqual("ready", self.call(input_topic=TOPIC, device_index=USB)["state"])
        busy = self.call(instance_id="card-b", input_topic=TOPIC, device_index=USB)
        self.assertEqual("Speaker is in use by another ext_speaker instance", busy["error"])
        other = self.call(instance_id="card-b", input_topic="/ns/tts/b", device_index=HDMI)
        self.assertEqual("ready", other["state"])
        self.assertCountEqual(["card-a", "card-b"], self.call("info")["active_instances"])
        self.node.assert_called_with("armcafe_ext_speaker_card_b", context=self.ros.ctx_robot)
        self.feed(b"\x01\x00", index=0)
        self.feed(b"\x02\x00", index=1)
        self.assertEqual(b"\x01\x00", self.read_pcm(self.processes[0], 2))
        self.assertEqual(b"\x02\x00", self.read_pcm(self.processes[1], 2))
        self.assertEqual("idle", self.call("stop")["state"])
        self.assertEqual(["card-b"], self.call("info")["active_instances"])
        self.assertTrue(self.processes[0].stdin.closed)
        self.assertFalse(self.processes[1].stdin.closed)
        self.plugin.stop()
        self.assertTrue(all(process.stdin.closed for process in self.processes))
        self.assertEqual([], self.call("info")["active_instances"])
        self.assertEqual(2, self.node.return_value.destroy_node.call_count)
        shutting_down = self.call(input_topic=TOPIC, device_index=USB)
        self.assertEqual("ext_speaker is shutting down", shutting_down["error"])
        self.plugin.start()
        self.assertEqual("ready", self.call(input_topic=TOPIC, device_index=USB)["state"])

    def test_malformed_chunk_stops_the_instance_and_frees_the_sink(self):
        for bad, fmt in ((b"\x01", FORMAT), (FRAME, "audio/mp3"), (bytes(32002), FORMAT)):
            self.assertEqual("ready", self.call(input_topic=TOPIC, device_index=USB)["state"])
            player = self.processes[-1]
            self.feed(bad, fmt=fmt)
            self.wait_for(lambda: self.call("info")["active_instances"] == [])
            info = self.call("info")
            self.assertEqual("error", info["state"])
            self.assertEqual("expected mono PCM S16LE/16kHz AudioChunk, maximum one second per chunk",
                             info["error"])
            self.assertTrue(player.stdin.closed)
            self.feed()
            self.assertEqual(0, self.call("info")["chunks_played"])
            self.assertEqual(b"", os.read(player.reader.fileno(), 4096))
            self.assertEqual("idle", self.call("stop")["state"])
            other = self.call(instance_id="card-b", input_topic="/ns/tts/b", device_index=USB)
            self.assertEqual("ready", other["state"])
            self.assertEqual("idle", self.call("stop", instance_id="card-b")["state"])
        self.assertEqual(6, len(self.processes))
        self.assertEqual(6, self.node.return_value.destroy_node.call_count)
        self.assertEqual("ready", self.call(input_topic=TOPIC, device_index=USB)["state"])
        self.feed()
        self.assertEqual(FRAME, self.read_pcm(self.processes[-1], len(FRAME)))

    def test_full_queue_drops_the_oldest_chunk(self):
        play = ext_speaker._Playback(USB, TOPIC)
        play.buffer = queue.Queue(maxsize=1)
        self.assertTrue(ext_speaker.ExtSpeakerPlugin._enqueue(play, b"\x01\x00"))
        self.assertTrue(ext_speaker.ExtSpeakerPlugin._enqueue(play, b"\x02\x00"))
        self.assertEqual(1, play.dropped)
        self.assertEqual(b"\x02\x00", play.buffer.get_nowait())
        self.assertEqual(1, play.buffer.maxsize)

    def test_idle_player_exit_releases_sink_without_another_chunk(self):
        self.call(input_topic=TOPIC, device_index=USB)
        self.processes[0].crash(1, b"sink gone\n")
        self.wait_for(lambda: not self.call("info")["active_instances"])
        info = self.call("info")
        self.assertEqual("error", info["state"])
        self.assertEqual("paplay exited with code 1: sink gone", info["error"])
        self.node.return_value.destroy_node.assert_called_once()
        other = self.call(instance_id="card-b", input_topic=TOPIC, device_index=USB)
        self.assertEqual("ready", other["state"])

    def test_player_exit_is_reported_with_its_stderr(self):
        self.call(input_topic=TOPIC, device_index=USB)
        self.processes[0].crash(1, b"Connection failed: Connection refused\n")
        self.feed()
        self.wait_for(lambda: self.call("info")["state"] == "error")
        self.wait_for(lambda: self.call("info")["active_instances"] == [])
        self.assertEqual("paplay exited with code 1: Connection failed: Connection refused",
                         self.call("info")["error"])
        self.assertTrue(self.processes[0].stdin.closed)
        self.node.return_value.destroy_node.assert_called_once()
        self.assertFalse(self.call("config", device_index=USB)["pending_restart"])
        self.assertEqual("idle", self.call("info")["state"])
        self.assertEqual("ready", self.call(input_topic=TOPIC)["state"])
        self.assertEqual(2, len(self.processes))
        self.assertTrue(self.processes[0].stdin.closed)

    def test_paplay_missing_or_exiting_at_startup(self):
        self.spawn.side_effect = FileNotFoundError("paplay")
        result = self.call(input_topic=TOPIC, device_index=USB)
        self.assertIn("Cannot start paplay", result["error"])
        self.assertEqual([], self.call("info")["active_instances"])

        def crash(command, **kwargs):
            process = FakeProcess(command)
            self.processes.append(process)
            process.crash(1, b"Failed to open audio file.\n")
            return process

        self.spawn.side_effect = crash
        result = self.call(input_topic=TOPIC, device_index=USB)
        self.assertEqual("paplay exited with code 1: Failed to open audio file.", result["error"])
        self.assertTrue(self.processes[0].stdin.closed)
        self.assertEqual([], self.call("info")["active_instances"])

    def test_subscription_failure_releases_the_player(self):
        self.node.return_value.create_subscription.side_effect = RuntimeError("ROS unavailable")
        result = self.call(input_topic=TOPIC, device_index=USB)
        self.assertIn("ROS unavailable", result["error"])
        self.assertTrue(self.processes[0].stdin.closed)
        self.executor.remove_node.assert_called_once_with(self.node.return_value)
        self.node.return_value.destroy_node.assert_called_once()
        self.assertEqual([], self.call("info")["active_instances"])

    def test_pulseaudio_unavailable(self):
        self.run.side_effect = subprocess.CalledProcessError(1, ["pactl"], stderr="Connection failure: Connection refused")
        result = self.call(input_topic=TOPIC, device_index=USB)
        self.assertEqual("PulseAudio discovery failed: CalledProcessError: Connection failure: Connection refused",
                         result["error"])
        self.spawn.assert_not_called()
        plugin = ext_speaker.ExtSpeakerPlugin(self.ros)
        self.addCleanup(plugin.stop)
        plugin.start()
        self.assertIn("discovery_error", plugin.dispatch("info", {}))

    def test_volume_acts_on_the_selected_sink(self):
        commands = []

        def run(command, **kwargs):
            if command == ["pactl", "list", "sinks"]:
                return SimpleNamespace(stdout=SINKS)
            commands.append(command)
            return SimpleNamespace(stdout="Volume: front-left: 39322 /  60% / -13.38 dB,   "
                                         "front-right: 39322 /  60% / -13.38 dB\n        balance 0.00\n")

        self.run.side_effect = run
        unselected = self.call("get_volume")
        self.assertEqual("Select a speaker before reading or changing its volume", unselected["error"])
        self.assertEqual([], commands)
        self.call("config", device_index=USB)
        self.assertEqual({"state": "idle", "device_index": USB, "volume": 60}, self.call("get_volume"))
        self.call(input_topic=TOPIC)
        self.assertEqual({"state": "ready", "device_index": USB, "volume": 60}, self.call("set_volume", volume=60.0))
        self.assertEqual([["pactl", "get-sink-volume", USB], ["pactl", "set-sink-volume", USB, "60%"],
                          ["pactl", "get-sink-volume", USB]], commands)
        for bad in (True, -1, 101, "50", 12.5, None, float("inf"), float("-inf"), float("nan"), 10 ** 400):
            with self.assertRaises(ValueError):
                self.call("set_volume", volume=bad)
        self.assertEqual(3, len(commands))
        self.run.side_effect = subprocess.CalledProcessError(1, ["pactl"], stderr="No such sink")
        failed = self.call("set_volume", volume=50)
        self.assertEqual("error", failed["state"])
        self.assertIn("No such sink", failed["error"])

    def test_requires_an_instance_and_an_absolute_topic(self):
        for action in ("start", "stop", "get_volume", "set_volume"):
            result = self.plugin.dispatch(action, {"action": action})
            self.assertEqual("ext_speaker requires instance_id", result["error"])
        shared = self.plugin.dispatch("config", {"action": "config", "device_index": USB})
        self.assertEqual({"configured": True, "instance_id": "", "pending_restart": False}, shared)
        for invalid in ("", "1abc", "bad;id", 5, None):
            result = self.plugin.dispatch("start", {"action": "start", "instance_id": invalid,
                                                    "input_topic": TOPIC, "device_index": USB})
            self.assertEqual("error", result["state"])
        for topic in ("ns/tts", "", "/a//b", "/a b", None, 5):
            result = self.call(input_topic=topic, device_index=USB)
            self.assertEqual("start requires an absolute AudioChunk input_topic", result["error"])
        with self.assertRaises(ValueError):
            self.call(input_topic=TOPIC, device_index=5)
        with self.assertRaises(ValueError):
            self.call("config", device_index=None)
        self.assertEqual("Unknown ext_speaker action: frobnicate", self.call("frobnicate")["error"])
        self.assertEqual("idle", self.plugin.dispatch("ext_speaker", {})["state"])
        self.spawn.assert_not_called()

    def test_info_echoes_a_wired_input_topic(self):
        self.assertEqual([], self.call("info")["topic_in"])
        wired = self.call("info", input_topic="/ns/tts/wired")
        self.assertEqual([{"topic": "/ns/tts/wired", "format": FORMAT}], wired["topic_in"])
        self.assertEqual([], self.call("info", input_topic="relative/topic")["topic_in"])
        self.assertEqual("idle", wired["state"])

    def test_device_list_change_requests_a_registration_refresh(self):
        changed = Mock()
        plugin = ext_speaker.ExtSpeakerPlugin(self.ros, tools_changed=changed)
        self.addCleanup(plugin.stop)
        plugin.start()
        changed.assert_not_called()
        self.run.return_value.stdout = THREE
        with patch.object(ext_speaker.time, "monotonic", return_value=time.monotonic() + 10):
            plugin.refresh_devices()
            plugin.refresh_devices()
        changed.assert_called_once_with()
        self.assertEqual([HDMI, USB, JACK], [option["const"] for option in
                         plugin.get_tool()["configSchema"]["properties"]["device_index"]["oneOf"]])
        changed.side_effect = RuntimeError("registration refresh failed")
        self.run.return_value.stdout = USB_BLOCK
        with patch.object(ext_speaker.time, "monotonic", return_value=time.monotonic() + 20):
            plugin.refresh_devices()
        self.assertEqual(2, changed.call_count)


def test_main_registers_ext_speaker_only_when_enabled(monkeypatch):
    import yaml

    from common.vendor_runtime import DriverBundle
    from qarmbot.armcafe import main

    monkeypatch.setattr(main, "validate_acp_config", lambda: None)
    built = []

    def run_driver(_file, _driver_id, _server, build_plugins, **kwargs):
        built.append(build_plugins)

    monkeypatch.setattr(main, "run_driver", run_driver)
    main.main()
    build_plugins = built[0]
    coffee = {"coffee_maker", "coffee_ops"}
    ros = SimpleNamespace()
    for config in ({}, {"ext_speaker": {"enabled": False}}, {"ext_speaker": "on"}):
        assert coffee == {tool["name"] for tool in DriverBundle(build_plugins(config, "ns", ros)).get_all_tools()}
    monkeypatch.setenv("ARMCAFE_EXT_SPEAKER_ENABLED", "1")
    switched_on = DriverBundle(build_plugins({}, "ns", ros))
    assert coffee | {"ext_speaker"} == {tool["name"] for tool in switched_on.get_all_tools()}
    monkeypatch.setenv("ARMCAFE_EXT_SPEAKER_ENABLED", "false")
    switched_off = DriverBundle(build_plugins({"ext_speaker": {"enabled": True}}, "ns", ros))
    assert coffee == {tool["name"] for tool in switched_off.get_all_tools()}
    monkeypatch.delenv("ARMCAFE_EXT_SPEAKER_ENABLED")
    shipped = yaml.safe_load((ROOT / "qarmbot/armcafe/config.yaml").read_text(encoding="utf-8"))
    assert shipped["ext_speaker"]["enabled"] is False
    listing = yaml.safe_load((ROOT / "qarmbot/armcafe/driver.yaml").read_text(encoding="utf-8"))
    assert [("coffee_maker", "actuator"), ("coffee_ops", "actuator")] == [
        (card["name"], card["type"]) for card in listing["cards"]]

    bundle = DriverBundle(build_plugins({"ext_speaker": {"enabled": True}}, "qarmbot_armcafe", ros))
    assert coffee | {"ext_speaker"} == {tool["name"] for tool in bundle.get_all_tools()}
    with patch.object(ext_speaker.subprocess, "run", return_value=SimpleNamespace(stdout=SINKS)):
        info = bundle.dispatch("ext_speaker", {"action": "info"})
        assert "idle" == info["state"]
        assert [HDMI, USB] == [device["index"] for device in info["available_devices"]]
        assert "Select a speaker" == bundle.dispatch(
            "ext_speaker", {"action": "start", "instance_id": "card-a", "input_topic": TOPIC})["error"]
    assert "coffee_maker" == bundle.dispatch("coffee_maker", {"action": "info"})["tool"]
    assert bundle.dispatch("ext_speaker", {"action": "stop", "instance_id": "card-a"}) == {"state": "idle"}


if __name__ == "__main__":
    unittest.main()
