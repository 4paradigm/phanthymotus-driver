"""ROS-free checks for the Q1 vision_capture card."""
import os
import subprocess
import threading
import time
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch

import vision_capture as vision

JPEG = b"\xff\xd8 q1 frame \xff\xd9"


class FakeEncoder:
    """Stands in for FFmpeg: writes *data* to its output after *delay*, unless terminated."""

    def __init__(self, output, data=b"mp4", delay=0.0, returncode=0):
        self.output, self.data, self.returncode = Path(output), data, returncode
        self.stdin = None
        self.terminated = threading.Event()
        self.done = threading.Event()
        threading.Thread(target=self._run, args=(delay,), daemon=True).start()

    def _run(self, delay):
        if not self.terminated.wait(delay):
            self.output.write_bytes(self.data)
        else:
            self.returncode = 255
        self.done.set()

    def poll(self):
        return self.returncode if self.done.is_set() else None

    def wait(self, timeout=None):
        if not self.done.wait(timeout):
            raise subprocess.TimeoutExpired("ffmpeg", timeout)
        return self.returncode

    def terminate(self):
        self.terminated.set()

    kill = terminate


class VisionCaptureTests(unittest.TestCase):
    def setUp(self):
        directory = TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.root = Path(directory.name)
        self.card = vision.VisionCaptureCard({"output_dir": str(self.root)})
        self.notified = []
        self.notify_event = threading.Event()

        def notify(action_id, status, result, tool, **kwargs):
            self.notified.append((action_id, status, result, tool))
            self.notify_event.set()
        patcher = patch.object(vision.sa, "acp_notify", notify)
        patcher.start()
        self.addCleanup(patcher.stop)
        self.addCleanup(self.card.stop)

    def record(self, encoder_factory, **args):
        with patch.object(vision, "start_recording_process", encoder_factory):
            reply = self.card.dispatch("record_video", args)
            self.assertTrue(reply["ok"], reply)
            self.card.response_sent(reply["action_id"])
            self.assertTrue(self.notify_event.wait(3))
        return reply

    def test_rtsp_url_can_be_overridden_for_orin(self):
        override = "rtsp://10.1.1.100:2554/test"
        for value, expected in ((override, override), ("", vision.DEFAULT_RTSP_URL)):
            with self.subTest(value=value), patch.dict(os.environ, {"Q1_VISION_RTSP_URL": value}):
                self.assertEqual(vision.VisionCaptureCard({}).rtsp_url, expected)

    def test_tool_follows_the_vision_capture_contract(self):
        schema = self.card.get_tool()["inputSchema"]
        self.assertEqual(set(schema["x-action-params"]), {"capture_photo", "record_video", "info"})
        self.assertEqual(schema["x-completion"]["actions"], ["record_video"])

    def test_capture_photo_publishes_jpeg_with_channel_path(self):
        done = subprocess.CompletedProcess([], 0, stdout=JPEG, stderr=b"")
        with patch.object(vision.subprocess, "run", return_value=done) as run:
            result = self.card.dispatch("capture_photo", {"image_name": "door"})
        self.assertIn(self.card.rtsp_url, run.call_args.args[0])
        self.assertTrue(result["ok"], result)
        self.assertEqual((self.root / "photos" / "door.jpg").read_bytes(), JPEG)
        self.assertEqual(result["channel_reply_path"], "/work/resource/vision_capture/photos/door.jpg")
        self.assertEqual(self.card.dispatch("info", {})["last_photo"], result)

    def test_camera_failure_leaves_no_file(self):
        failure = subprocess.CalledProcessError(1, "ffmpeg", stderr=b"Connection refused")
        with patch.object(vision.subprocess, "run", side_effect=failure):
            result = self.card.dispatch("capture_photo", {})
        self.assertEqual(result["code"], "CAMERA_UNAVAILABLE")
        self.assertIn("Connection refused", result["message"])
        self.assertFalse((self.root / "photos").exists() and any((self.root / "photos").iterdir()))

    def test_immediate_failure_waits_for_the_dispatch_reply(self):
        def broken(*args, **kwargs):
            raise OSError("ffmpeg not found")
        with patch.object(vision, "start_recording_process", broken):
            reply = self.card.dispatch("record_video", {})
            self.assertTrue(reply["ok"], reply)
            self.assertFalse(self.notify_event.wait(0.3), "completion raced the dispatch reply")
            self.card.response_sent(reply["action_id"])
            self.assertTrue(self.notify_event.wait(3))
        action_id, status, result, tool = self.notified[0]
        self.assertEqual((action_id, status, tool), (reply["action_id"], "error", "vision_capture"))
        self.assertIn("ffmpeg not found", result["message"])
        self.assertEqual(list((self.root / "videos").iterdir()), [])

    def test_timed_recording_publishes_mp4(self):
        calls = []

        def encoder(url, output, duration, **kwargs):
            calls.append((url, duration, kwargs))
            return FakeEncoder(output, b"movie")
        reply = self.record(encoder, video_name="tour", duration=2)
        _, status, result, _ = self.notified[0]
        self.assertEqual(status, "completed", result)
        self.assertEqual(calls, [(self.card.rtsp_url, 2, {"pulse_server": "", "pulse_source": ""})])
        self.assertEqual([p.name for p in (self.root / "videos").iterdir()], ["tour.mp4"])
        self.assertEqual(result["channel_reply_path"], "/work/resource/vision_capture/videos/tour.mp4")
        self.assertFalse(result["include_audio"])
        self.assertEqual(self.card.dispatch("info", {})["last_recording"]["action_id"], reply["action_id"])

    def test_stop_cancels_and_keeps_no_file(self):
        encoders = []

        def encoder(url, output, duration, **kwargs):
            encoders.append(FakeEncoder(output, delay=30))
            return encoders[-1]
        with patch.object(vision, "start_recording_process", encoder):
            reply = self.card.dispatch("record_video", {"duration": 30})
            self.card.response_sent(reply["action_id"])
            deadline = time.monotonic() + 2
            while not encoders and time.monotonic() < deadline:
                time.sleep(0.01)
            self.assertEqual(self.card.dispatch("stop", {})["state"], "idle")
        self.assertTrue(self.notify_event.wait(3))
        self.assertEqual(self.notified[0][1], "cancelled")
        self.assertTrue(encoders[0].terminated.is_set())
        self.assertEqual(list((self.root / "videos").iterdir()), [])

    def test_one_recording_at_a_time(self):
        with patch.object(vision, "start_recording_process",
                          lambda url, output, duration, **kw: FakeEncoder(output, delay=30)):
            first = self.card.dispatch("record_video", {"duration": 30})
            second = self.card.dispatch("record_video", {})
        self.assertTrue(first["ok"])
        self.assertEqual(second["code"], "RECORD_IN_PROGRESS")

    def test_rejects_bad_arguments_without_recording(self):
        for args in ({"duration": 0}, {"duration": 61}, {"duration": True}, {"include_audio": "yes"},
                     {"video_name": "../x"}, {"video_name": "clip.mp4"}):
            with self.subTest(args=args):
                self.assertEqual(self.card.dispatch("record_video", args)["code"], "INVALID_ARGUMENT")
        self.assertIsNone(self.card.recorder.last)

    def test_audio_uses_the_onboard_microphone_when_configured(self):
        card = vision.VisionCaptureCard({"output_dir": str(self.root)},
                                        pulse_server="tcp:robot:4713", pulse_source="onboard")
        with patch.object(vision.subprocess, "Popen") as parec, \
                patch.object(vision, "RecordingProcess") as ffmpeg:
            parec.return_value.stdout.fileno.return_value = 9
            vision.start_recording_process(card.rtsp_url, self.root / "v.tmp", 5,
                                           pulse_server=card.pulse_server, pulse_source=card.pulse_source)
        self.assertIn("--device=onboard", parec.call_args.args[0])
        self.assertEqual(parec.call_args.kwargs["env"]["PULSE_SERVER"], "tcp:robot:4713")
        command = ffmpeg.call_args.args[0]
        for part in ("pipe:9", "0:v:0", "1:a:0", "aac", "-t"):
            self.assertIn(part, command)
        self.assertEqual(ffmpeg.call_args.kwargs["pass_fds"], (9,))
        parec.return_value.stdout.close.assert_called_once()


if __name__ == "__main__":
    unittest.main()
