"""Contract tests for the microphone card.

Two layers are covered:

* ``adam_mic_alsa`` — device discovery and the ffmpeg command (no ROS needed).
* ``MicPlugin`` — tool declaration and the start/stop/info lifecycle, against
  stubbed rclpy/audio_msgs so it runs without a robot or a sound card.
"""

import io
import subprocess
import sys
import tempfile
import threading
import types
import unittest
from pathlib import Path
from unittest import mock

sys.path.insert(0, str(Path(__file__).parent))

import adam_mic_alsa as alsa

ARECORD_DJI = """\
**** List of CAPTURE Hardware Devices ****
card 0: PCH [HDA Intel PCH], device 0: ALC269VB Analog [ALC269VB Analog]
  Subdevices: 1/1
  Subdevice #0: subdevice #0
card 3: DJI [DJI Mic Mini 2], device 0: USB Audio [USB Audio]
  Subdevices: 1/1
  Subdevice #0: subdevice #0
"""

PROC_CARDS_DJI = """\
 0 [PCH            ]: HDA-Intel - HDA Intel PCH
                      HDA Intel PCH at 0x603d1a8000 irq 207
 3 [DJI            ]: USB-Audio - DJI Mic Mini 2
                      DJI Mic Mini 2 at usb-3610000.xhci-2.1, full speed
"""


def _completed(stdout):
    return subprocess.CompletedProcess(args=["arecord", "-l"], returncode=0,
                                       stdout=stdout, stderr="")


class DetectDeviceTests(unittest.TestCase):
    def setUp(self):
        self.proc = tempfile.NamedTemporaryFile("w", suffix=".cards",
                                                delete=False, encoding="utf-8")
        self.proc.write(PROC_CARDS_DJI)
        self.proc.close()
        self.proc_path = self.proc.name

    def tearDown(self):
        Path(self.proc_path).unlink(missing_ok=True)

    def test_finds_dji_receiver_by_name(self):
        with mock.patch.object(alsa.subprocess, "run",
                               return_value=_completed(ARECORD_DJI)):
            self.assertEqual(alsa.detect_capture_device("dji"),
                             "plughw:CARD=DJI,DEV=0")

    def test_match_is_case_insensitive(self):
        with mock.patch.object(alsa.subprocess, "run",
                               return_value=_completed(ARECORD_DJI)):
            self.assertEqual(alsa.detect_capture_device("DjI"),
                             "plughw:CARD=DJI,DEV=0")

    def test_returns_none_when_no_card_matches(self):
        with mock.patch.object(alsa.subprocess, "run",
                               return_value=_completed(ARECORD_DJI)):
            self.assertIsNone(alsa.detect_capture_device(
                "respeaker", proc_cards=self.proc_path))

    def test_falls_back_to_proc_when_arecord_is_missing(self):
        """The image ships ffmpeg but not alsa-utils, so this is the normal path."""
        with mock.patch.object(alsa.subprocess, "run",
                               side_effect=FileNotFoundError("arecord")):
            self.assertEqual(
                alsa.detect_capture_device("dji", proc_cards=self.proc_path),
                "plughw:CARD=DJI,DEV=0")

    def test_returns_none_when_proc_has_no_match(self):
        with mock.patch.object(alsa.subprocess, "run",
                               side_effect=FileNotFoundError("arecord")):
            self.assertIsNone(alsa.detect_capture_device(
                "respeaker", proc_cards=self.proc_path))

    def test_returns_none_when_proc_cards_is_missing(self):
        with mock.patch.object(alsa.subprocess, "run",
                               side_effect=FileNotFoundError("arecord")):
            self.assertIsNone(alsa.detect_capture_device(
                "dji", proc_cards=str(Path(self.proc_path) / "missing")))

    def test_empty_arecord_output_falls_back_to_proc(self):
        with mock.patch.object(alsa.subprocess, "run",
                               return_value=_completed("")):
            self.assertEqual(
                alsa.detect_capture_device("dji", proc_cards=self.proc_path),
                "plughw:CARD=DJI,DEV=0")

    def test_returns_none_when_no_source_matches(self):
        empty = tempfile.NamedTemporaryFile("w", suffix=".cards", delete=False,
                                            encoding="utf-8")
        empty.write("")
        empty.close()
        try:
            with mock.patch.object(alsa.subprocess, "run",
                                   return_value=_completed("")):
                self.assertIsNone(alsa.detect_capture_device(
                    "dji", proc_cards=empty.name))
        finally:
            Path(empty.name).unlink(missing_ok=True)


class CommandTests(unittest.TestCase):
    def test_stereo_48k_is_converted_to_mono_16k(self):
        command = alsa.build_ffmpeg_command("plughw:CARD=DJI,DEV=0")
        joined = " ".join(command)
        self.assertIn("-ar 48000", joined)
        self.assertIn("-ac 2", joined)
        self.assertIn("aresample=16000", joined)
        self.assertIn("pan=mono|c0=c0", joined)
        self.assertEqual(command[-3:], ["-f", "s16le", "pipe:1"])

    def test_channel_selection_is_configurable(self):
        command = alsa.build_ffmpeg_command(
            "plughw:CARD=DJI,DEV=0", channel=1)
        self.assertIn("pan=mono|c0=c1", " ".join(command))

    def test_mono_input_skips_the_pan_filter(self):
        command = alsa.build_ffmpeg_command(
            "plughw:CARD=DJI,DEV=0", input_channels=1)
        self.assertNotIn("pan=", " ".join(command))
        self.assertIn("aresample=16000", " ".join(command))

    def test_device_is_passed_through_verbatim(self):
        command = alsa.build_ffmpeg_command("hw:CARD=L16K6Ch,DEV=0")
        self.assertIn("hw:CARD=L16K6Ch,DEV=0", command)


# ---------------------------------------------------------------------------
# Plugin lifecycle, against stub rclpy/audio_msgs when the real ones are absent
# ---------------------------------------------------------------------------

def _install_stubs():
    try:
        import rclpy  # noqa: F401
        import audio_msgs.msg  # noqa: F401
        from common.vendor_runtime import action_schema, tool  # noqa: F401
        return
    except Exception:
        pass

    class _Clock:
        def now(self):
            return self

        def to_msg(self):
            return "stamp"

    class _Publisher:
        def __init__(self):
            self.messages = []

        def publish(self, message):
            self.messages.append(message)

    class _Node:
        def __init__(self, *args, **kwargs):
            self.publisher = _Publisher()
            self.destroyed = False

        def get_clock(self):
            return _Clock()

        def create_publisher(self, *args, **kwargs):
            return self.publisher

        def destroy_node(self):
            self.destroyed = True

    class _QoSProfile:
        def __init__(self, **kwargs):
            self.kwargs = kwargs

    class _Reliability:
        BEST_EFFORT = "best_effort"
        RELIABLE = "reliable"

    class _AudioChunk:
        def __init__(self):
            self.header = types.SimpleNamespace(stamp=None)
            self.format = None
            self.data = b""

    rclpy = types.ModuleType("rclpy")
    node = types.ModuleType("rclpy.node")
    node.Node = _Node
    qos = types.ModuleType("rclpy.qos")
    qos.QoSProfile = _QoSProfile
    qos.ReliabilityPolicy = _Reliability
    rclpy.node, rclpy.qos = node, qos
    sys.modules.setdefault("rclpy", rclpy)
    sys.modules["rclpy.node"] = node
    sys.modules["rclpy.qos"] = qos

    audio = types.ModuleType("audio_msgs")
    audio_msg = types.ModuleType("audio_msgs.msg")
    audio_msg.AudioChunk = _AudioChunk
    audio.msg = audio_msg
    sys.modules.setdefault("audio_msgs", audio)
    sys.modules["audio_msgs.msg"] = audio_msg

    def _tool(name, type_, description, schema, topic_out=None):
        result = {"name": name, "type": type_,
                  "description": description, "inputSchema": schema}
        if topic_out:
            result["topic_out"] = topic_out
        return result

    def _action_schema(actions, properties):
        return {"type": "object", "properties": properties,
                "required": ["action"]}

    common = types.ModuleType("common")
    vendor = types.ModuleType("common.vendor_runtime")
    vendor.tool = _tool
    vendor.action_schema = _action_schema
    common.vendor_runtime = vendor
    sys.modules.setdefault("common", common)
    sys.modules["common.vendor_runtime"] = vendor


_install_stubs()
import adam_mic  # noqa: E402


class _FakeExecutor:
    def __init__(self):
        self.nodes = []

    def add_node(self, node):
        self.nodes.append(node)

    def remove_node(self, node):
        self.nodes.remove(node)


class _FakeProcess:
    """Finite capture: yields ``payload`` then EOF, like ffmpeg exiting."""

    def __init__(self, payload):
        self.stdout = io.BytesIO(payload)
        self.returncode = None

    def poll(self):
        return self.returncode

    def terminate(self):
        self.returncode = 0

    def kill(self):
        self.returncode = -9

    def wait(self, timeout=None):
        return self.returncode


class _BlockingProcess:
    """Capture that only returns once terminate() is called (for stop tests)."""

    def __init__(self):
        self.released = threading.Event()
        self.stdout = self
        self.returncode = None

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        return False

    def read(self, size):
        self.released.wait(2.0)
        return b""

    def poll(self):
        return 0 if self.returncode is not None else None

    def terminate(self):
        self.returncode = 0
        self.released.set()

    def kill(self):
        self.terminate()

    def wait(self, timeout=None):
        return self.returncode


def _make_plugin(device="plughw:CARD=DJI,DEV=0", namespace="pnd_humanoid"):
    config = {"device": device, "input_rate": 48000, "input_channels": 2,
              "channel": 0}
    return adam_mic.MicPlugin(config, namespace, _FakeExecutor())


class PluginTests(unittest.TestCase):
    def test_prefix_is_declared(self):
        self.assertEqual(adam_mic.MicPlugin.PREFIX, "mic")

    def test_tool_declares_sensor_and_topic(self):
        tool = _make_plugin().get_tool()
        self.assertEqual(tool["name"], "mic")
        self.assertEqual(tool["type"], "sensor")
        self.assertEqual(tool["topic_out"], [{
            "topic": "/pnd_humanoid/mic/audio",
            "format": "audio/pcm-16k",
            "message_type": "audio_msgs/msg/AudioChunk",
        }])

    def test_start_without_a_device_reports_an_error(self):
        plugin = _make_plugin(device="")
        with mock.patch.object(adam_mic, "detect_capture_device",
                               return_value=None):
            result = plugin.dispatch("start", {})
        self.assertEqual(result["state"], "error")
        self.assertIn("no capture device", result["error"])

    def test_start_publishes_one_frame_and_reports_capture_exit(self):
        plugin = _make_plugin()
        frame = b"\x01" * adam_mic.FRAME_BYTES
        with mock.patch.object(adam_mic.subprocess, "Popen",
                               return_value=_FakeProcess(frame)):
            result = plugin.dispatch("start", {})
        self.assertEqual(result["state"], "running")
        self.assertEqual(result["device"], "plughw:CARD=DJI,DEV=0")

        plugin.mic[2].join(timeout=2)
        self.assertFalse(plugin.mic[2].is_alive())
        self.assertEqual(plugin.frames, 1)
        self.assertIn("ffmpeg capture exited", plugin.error)

        published = plugin.node.publisher.messages
        self.assertEqual(len(published), 1)
        self.assertEqual(published[0].format, "audio/pcm-16k")
        self.assertEqual(len(published[0].data), adam_mic.FRAME_BYTES)

    def test_stop_terminates_the_capture_and_returns_idle(self):
        plugin = _make_plugin()
        with mock.patch.object(adam_mic.subprocess, "Popen",
                               return_value=_BlockingProcess()):
            self.assertEqual(plugin.dispatch("start", {})["state"], "running")
            worker = plugin.mic[2]
            result = plugin.dispatch("stop", {})

        self.assertEqual(result["state"], "idle")
        self.assertIsNone(plugin.mic)
        self.assertFalse(worker.is_alive())
        self.assertIsNone(plugin.error)

    def test_info_reports_idle_state_and_input_configuration(self):
        info = _make_plugin().dispatch("info", {})
        self.assertEqual(info["state"], "idle")
        self.assertEqual(info["frames"], 0)
        self.assertIsNone(info["error"])
        self.assertIsNone(info["device"])
        self.assertEqual(info["input"],
                         {"rate": 48000, "channels": 2, "channel": 0,
                          "output_rate": 16000})
        self.assertEqual(info["topic_out"][0]["format"], "audio/pcm-16k")


if __name__ == "__main__":
    unittest.main()
