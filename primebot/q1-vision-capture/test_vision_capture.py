"""ROS-free checks for Q1 vision-capture behavior."""

import json
import os
import ssl
import subprocess
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory
from threading import Event
from unittest.mock import MagicMock, patch

import vision_capture as vision


class VisionCaptureTests(unittest.TestCase):
    def setUp(self):
        directory = TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.card = vision.VisionCaptureCard({"rtsp_url": "rtsp://localhost/test"})
        self.card.output_dir = Path(directory.name)
        self.card.start()
        self.addCleanup(self.card.stop)

    def test_invalid_inputs_do_not_launch_ffmpeg(self):
        with patch.object(vision, "start_video_process") as start:
            for duration in (0, 61, True, "5", float("nan")):
                with self.subTest(duration=duration):
                    self.assertIn("error", self.card.dispatch("record_video", {"duration": duration}))
            self.assertIn("error", self.card.dispatch("record_video", {"video_name": "../test"}))
            self.assertIn("error", self.card.dispatch("capture_image", {"image_name": "../test"}))
            start.assert_not_called()

    def test_timed_recording_posts_one_completion_on_success_or_error(self):
        for returncode, expected in ((0, "completed"), (1, "error")):
            with self.subTest(returncode=returncode):
                completed = Event()
                request = MagicMock()

                def start(_url, path, _duration):
                    path.write_bytes(b"mp4 fixture")
                    process = MagicMock()
                    process.wait.return_value = returncode
                    return process

                def send(outbound, **_kwargs):
                    request(json.loads(outbound.data))
                    completed.set()
                    return MagicMock()

                with patch.object(vision, "start_video_process", side_effect=start), patch.object(
                    vision, "urlopen", side_effect=send
                ):
                    job = self.card.dispatch("record_video", {})
                    self.assertTrue(completed.wait(2))
                    request.assert_called_once()
                    payload = request.call_args.args[0]
                    self.assertEqual((payload["action_id"], payload["status"]), (job["action_id"], expected))
                    if returncode == 0:
                        self.assertTrue(Path(payload["result"]["path"]).is_file())

    def test_timed_recording_can_be_cancelled_by_either_stop_action(self):
        for action, expected_state in (("stop", "idle"), ("stop_recording", "cancelled")):
            with self.subTest(action=action):
                self.card.start()
                stopped = Event()
                process = MagicMock()

                def wait(timeout=None):
                    if not stopped.wait(timeout):
                        raise subprocess.TimeoutExpired("ffmpeg", timeout)
                    return -9

                process.wait.side_effect = wait
                process.kill.side_effect = stopped.set
                with patch.object(vision, "start_video_process", return_value=process), patch.object(
                    vision, "urlopen", return_value=MagicMock()
                ) as send:
                    job = self.card.dispatch("record_video", {})
                    result = self.card.dispatch(action, {})
                    self.assertEqual(result["state"], expected_state)
                    process.kill.assert_called_once()
                    send.assert_called_once()
                    payload = json.loads(send.call_args.args[0].data)
                    self.assertEqual((payload["action_id"], payload["status"]), (job["action_id"], "cancelled"))
                    self.assertIsNone(self.card.timed_recording)
                    self.assertEqual(list(self.card.output_dir.iterdir()), [])

    def test_acp_supports_agent_core_hostname(self):
        with patch.dict(os.environ, {"AGENT_CORE_URL": "https://agent-core:15678"}, clear=True), patch.object(
            vision, "urlopen", return_value=MagicMock()
        ) as send:
            vision.notify_recording_complete("sample", {"state": "cancelled"})
            context = send.call_args.kwargs["context"]
            self.assertFalse(context.check_hostname)
            self.assertEqual(context.verify_mode, ssl.CERT_NONE)


if __name__ == "__main__":
    unittest.main()
