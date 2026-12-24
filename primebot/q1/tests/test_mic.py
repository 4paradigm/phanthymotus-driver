"""Q1 microphone card contract and capture lifecycle without ROS or hardware."""
import struct
import subprocess
import sys
import threading
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from common.vendor_runtime import DriverBundle
from mic import CAPTURE_BYTES, CHUNK_SAMPLES, PCM_FORMAT, PULSE_SOURCE, MicCard, mix_onboard_pcm


class MicTest(unittest.TestCase):
    def test_read_one_block_publishes_pcm_and_reference_once(self):
        from io import BytesIO
        from mic import Capture

        # 300 and -400 give RMS sqrt(125000), distinct from the speech mix.
        raw = struct.pack("<8h", 300, -400, 0, 0, 100, 200, 0, 0) * CHUNK_SAMPLES
        capture = Capture(Mock(stdout=BytesIO(raw)))
        self.card.capture = capture
        self.card.publish_reference = Mock()
        self.card._read(capture)
        self.assertEqual(capture.chunks, 1)
        self.publish.assert_called_once_with(struct.pack("<h", 1500) * CHUNK_SAMPLES)
        self.card.publish_reference.assert_called_once_with(125000 ** .5, self.publish.return_value)

    def test_reference_opt_in(self):
        import json
        from types import SimpleNamespace
        node = Mock()
        modules = {"rclpy.node": SimpleNamespace(Node=Mock(return_value=node)),
                   "rclpy.qos": Mock(), "audio_msgs.msg": Mock(),
                   "std_msgs.msg": SimpleNamespace(String=SimpleNamespace)}
        with patch.dict(sys.modules, modules):
            for enabled in (False, True):
                card = MicCard.from_ros("q1", Mock(), {"publish_playback_level": enabled})
                ports = card.get_tool()["topic_out"]
                self.assertEqual(ports[0]["format"], PCM_FORMAT)
                self.assertEqual(len(ports), 1 + enabled)
                if enabled:
                    self.assertEqual(ports[1]["topic"], "/q1/mic/playback_level")
                    self.assertEqual(ports[1]["schema"], "motus.playback_level/1")
                    # schema is the machine-readable contract id; a duplicate
                    # "desc" would shadow the human-readable label convention.
                    self.assertNotIn("desc", ports[1])
                    clock = node.get_clock.return_value.now
                    clock.return_value.to_msg.return_value = SimpleNamespace(sec=123, nanosec=500000000)
                    stamp = card.publish(bytes(1024))
                    self.assertIs(stamp, clock.return_value.to_msg.return_value)
                    pcm = node.create_publisher.return_value.publish.call_args.args[0]
                    self.assertIs(pcm.header.stamp, clock.return_value.to_msg.return_value)
                    card.publish_reference(23, stamp)
                    clock.assert_called_once()
                    msg = node.create_publisher.return_value.publish.call_args.args[0]
                    payload = json.loads(msg.data)
                    self.assertEqual(payload["schema"], "motus.playback_level/1")
                    self.assertEqual(payload["timestamp"], 123.5)
                    self.assertEqual(payload["unit"], "s16")
                    self.assertEqual(payload["rms_s16"], 23)
                    with self.assertRaises(ValueError):
                        card.publish_reference(23, None)

    def test_playback_level_uses_only_loopback_channels(self):
        from mic import playback_rms
        for a, b, expected in [(0, 0, 0), (400, -400, 400), (-32768, -32768, 32768)]:
            raw = struct.pack("<8h", a, b, 0, 0, 1000, 2000, 0, 0) * CHUNK_SAMPLES
            self.assertEqual(playback_rms(raw), expected)
        with self.assertRaises(ValueError):
            playback_rms(raw[:-1])

    def setUp(self):
        self.publish = Mock()
        self.card = MicCard("primebot_q1", self.publish, "tcp:q1.test:4713", PULSE_SOURCE)
        self.bundle = DriverBundle([self.card])
        self.addCleanup(self.bundle.stop_all)

    def call(self, action):
        return self.bundle.dispatch("mic", {"action": action})

    @staticmethod
    def fake_recorder(script):
        return subprocess.Popen([sys.executable, "-u", "-c", script], stdout=subprocess.PIPE, bufsize=0)

    def test_canvas_contract_and_unconfigured_endpoint(self):
        definition, = self.bundle.get_all_tools()
        self.assertEqual((definition["name"], definition["type"]), ("mic", "sensor"))
        self.assertFalse(definition["multiInstance"])
        self.assertEqual(definition["topic_out"], [{"topic": "/primebot_q1/mic/audio", "format": PCM_FORMAT}])
        self.assertNotIn("topic_in", definition)
        self.assertEqual(set(definition["inputSchema"]["properties"]["action"]["enum"]), {"start", "stop", "info"})
        self.card.pulse_server = ""
        with patch("mic.Popen") as spawn:
            self.bundle.start_all()
            self.assertEqual(self.call("info")["state"], "idle")
            start = self.call("start")
            self.assertEqual(start["state"], "error")
            self.assertIn("Q1_MIC_PULSE_SERVER", start["error"])
            self.assertEqual(self.call("stop")["state"], "idle")
            spawn.assert_not_called()

    def test_mix_selects_channels_and_clips_gain(self):
        frames = [(30_000, -10_000, 200, 300, 300, -50, 400, 500),
                  (0, 0, 0, 0, -6000, -7500, 0, 0), (0, 0, 0, 0, 6000, 7500, 0, 0)]
        raw = b"".join(struct.pack("<8h", *frame) for frame in frames).ljust(CAPTURE_BYTES, b"\0")
        samples = struct.unpack(f"<{CHUNK_SAMPLES}h", mix_onboard_pcm(raw))
        self.assertEqual(samples, (1250, -32768, 32767) + (0,) * (CHUNK_SAMPLES - 3))

    def test_split_frame_capture_stop_and_restart(self):
        spawned = []
        frame = struct.pack("<8h", 1000, 2000, 1, 2, 25, 15, 3, 4)
        script = (f"import sys, time; pcm = {frame!r} * {CHUNK_SAMPLES}; "
                  "sys.stdout.buffer.write(pcm[:19]); time.sleep(0.03); "
                  "sys.stdout.buffer.write(pcm[19:]); time.sleep(30)")

        def spawn(args, **kwargs):
            self.assertIn("--channels=8", args)
            self.assertIn("--rate=16000", args)
            self.assertIn(f"--device={PULSE_SOURCE}", args)
            self.assertEqual(kwargs["env"]["PULSE_SERVER"], "tcp:q1.test:4713")
            spawned.append(self.fake_recorder(script))
            return spawned[-1]

        with patch("mic.Popen", side_effect=spawn):
            for attempt in (1, 2):
                self.assertEqual(self.call("start")["state"], "running")
                self.assertEqual(self.call("info")["chunks_published"], 1)
                self.publish.assert_called_with(struct.pack("<h", 200) * CHUNK_SAMPLES)
                self.assertEqual(self.call("start")["state"], "running")
                self.assertEqual(len(spawned), attempt)
                self.assertEqual(self.call("stop")["state"], "idle")
                self.assertIsNotNone(spawned[-1].poll())
            self.assertEqual(self.publish.call_count, 2)

    def test_timeout_cleans_up_capture(self):
        with patch("mic.START_TIMEOUT_S", 0.1), patch("mic.Popen") as spawn:
            process = spawn.return_value = self.fake_recorder("import time; time.sleep(30)")
            result = self.call("start")
        self.assertEqual(result["state"], "error")
        self.assertIn("No audio", result["error"])
        self.assertIsNotNone(process.poll())
        self.publish.assert_not_called()

    def test_stop_cancels_concurrent_start(self):
        launched = threading.Event()
        responses = []
        process = self.fake_recorder("import time; time.sleep(30)")

        def spawn(*args, **kwargs):
            launched.set()
            return process

        with patch("mic.Popen", side_effect=spawn):
            starter = threading.Thread(target=lambda: responses.append(self.call("start")))
            starter.start()
            self.assertTrue(launched.wait(2))
            self.assertEqual(self.call("stop")["state"], "idle")
            starter.join(2)
        self.assertEqual(responses, [{"state": "idle"}])
        self.assertIsNotNone(process.poll())
        self.publish.assert_not_called()

    def test_recorder_exit_reports_failure(self):
        with patch("mic.Popen") as spawn:
            spawn.return_value = self.fake_recorder("raise SystemExit(1)")
            result = self.call("start")
        self.assertEqual(result["state"], "error")
        self.assertIn("capture ended", result["error"])
        self.publish.assert_not_called()


if __name__ == "__main__":
    unittest.main()
