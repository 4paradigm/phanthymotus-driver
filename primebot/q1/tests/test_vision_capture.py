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

    def test_rtsp_url_can_be_overridden_for_orin(self):
        config = {"rtsp_url": "rtsp://127.0.0.1:2554/test"}
        override = "rtsp://10.1.1.100:2554/test"
        for value, expected in ((override, override), ("", config["rtsp_url"])):
            with self.subTest(value=value), patch.dict(os.environ, {"Q1_VISION_RTSP_URL": value}):
                self.assertEqual(vision.VisionCaptureCard(config).rtsp_url, expected)

    def test_recording_uses_onboard_microphone_for_both_modes(self):
        for duration in (None, 5):
            with self.subTest(duration=duration), patch.object(
                vision.subprocess, "Popen"
            ) as parec, patch.object(vision, "RecordingProcess") as ffmpeg:
                parec.return_value.stdout.fileno.return_value = 9
                vision.start_video_process(
                    self.card.rtsp_url, self.card.output_dir / "video.mp4", duration,
                    pulse_server="tcp:robot:4713", pulse_source="onboard",
                )
                self.assertIn("--device=onboard", parec.call_args.args[0])
                self.assertEqual(parec.call_args.kwargs["env"]["PULSE_SERVER"], "tcp:robot:4713")
                command = ffmpeg.call_args.args[0]
                self.assertIn("pipe:9", command)
                self.assertIn("0:v:0", command)
                self.assertIn("1:a:0", command)
                self.assertIn("aac", command)
                self.assertEqual("-t" in command, duration is not None)
                self.assertEqual(ffmpeg.call_args.kwargs["pass_fds"], (9,))
                parec.return_value.stdout.close.assert_called_once()

    def test_capture_image_returns_path_before_publishing_jpeg(self):
        jpeg = b"jpeg fixture"
        release = Event()
        done = Event()
        completions = []

        def capture(url, path):
            self.assertEqual(url, self.card.rtsp_url)
            self.assertNotEqual(path.parent, self.card.output_dir)
            if not release.wait(2):
                raise RuntimeError("test did not release capture")
            path.write_bytes(jpeg)

        def send(request, **_kwargs):
            completions.append(json.loads(request.data))
            done.set()
            return MagicMock()

        with patch.object(vision, "capture_image", side_effect=capture), patch.object(
            vision, "media_timestamp", return_value="20261203_160000_000001"
        ), patch.object(vision, "urlopen", side_effect=send):
            job = self.card.dispatch("capture_image", {"image_name": "arrival"})
            try:
                self.assertEqual(job["state"], "capturing")
                self.assertFalse(job["file_ready"])
                path = Path(job["path"])
                self.assertFalse(path.exists())
                self.assertIn("error", self.card.dispatch("capture_image", {}))
            finally:
                release.set()
            self.assertTrue(done.wait(2))

        filename = "arrival_20261203_160000_000001.jpg"
        self.assertEqual(path, self.card.output_dir / filename)
        self.assertEqual(len(completions), 1)
        payload = completions[0]
        self.assertEqual(payload["action_id"], job["action_id"])
        self.assertEqual(payload["status"], "completed")
        self.assertEqual(payload["result"], {
            "state": "captured",
            "filename": filename,
            "path": str(path),
            "channel_reply_path": str(self.card.channel_dir / filename),
            "mime": "image/jpeg",
            "size": len(jpeg),
            "file_ready": True,
        })
        self.assertEqual(path.read_bytes(), jpeg)
        self.assertEqual(list(self.card.output_dir.iterdir()), [path])

    def test_capture_image_failure_has_no_final_file(self):
        done = Event()
        completions = []

        def send(request, **_kwargs):
            completions.append(json.loads(request.data))
            done.set()
            return MagicMock()

        with patch.object(vision, "capture_image", side_effect=subprocess.TimeoutExpired("ffmpeg", 15)), patch.object(
            vision, "urlopen", side_effect=send
        ):
            job = self.card.dispatch("capture_image", {})
            self.assertTrue(done.wait(2))
        self.assertEqual(len(completions), 1)
        self.assertEqual(completions[0]["action_id"], job["action_id"])
        self.assertEqual(completions[0]["status"], "error")
        self.assertFalse(Path(job["path"]).exists())

    def test_manual_recording_publishes_mp4_only_after_stop(self):
        process = MagicMock()
        mp4 = b"mp4 fixture"
        temporary_paths = []

        def start(url, path, duration, **_audio):
            self.assertEqual(url, self.card.rtsp_url)
            self.assertIsNone(duration)
            temporary_paths.append(path)
            return process

        def finish(active_process):
            self.assertIs(active_process, process)
            temporary_paths[0].write_bytes(mp4)

        with patch.object(vision, "start_video_process", side_effect=start), patch.object(
            vision, "stop_video_process", side_effect=finish
        ), patch.object(vision, "media_timestamp", return_value="20261203_160000_000001"), patch.object(
            vision, "notify_capture_complete"
        ) as notify:
            filename = "arrival_20261203_160000_000001.mp4"
            path = self.card.output_dir / filename
            self.assertEqual(self.card.dispatch("start_recording", {"video_name": "arrival"}), {
                "state": "recording",
                "filename": filename,
            })
            self.assertFalse(path.exists())
            self.assertEqual(self.card.dispatch("stop_recording", {}), {
                "state": "recorded",
                "filename": filename,
                "path": str(path),
                "channel_reply_path": str(self.card.channel_dir / filename),
                "mime": "video/mp4",
                "size": len(mp4),
            })
            notify.assert_not_called()

        self.assertEqual(path.read_bytes(), mp4)
        self.assertEqual(list(self.card.output_dir.iterdir()), [path])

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

                def start(_url, path, _duration, **_audio):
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
                    self.assertFalse(job["file_ready"])
                    self.assertEqual(Path(job["path"]), self.card.output_dir / job["filename"])
                    if returncode == 0:
                        self.assertTrue(payload["result"]["file_ready"])
                        self.assertEqual(payload["result"]["path"], job["path"])
                        self.assertTrue(Path(job["path"]).is_file())
                    else:
                        self.assertFalse(Path(job["path"]).exists())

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
                    self.assertFalse(Path(job["path"]).exists())
                    self.assertEqual(list(self.card.output_dir.iterdir()), [])

    def test_acp_supports_agent_core_hostname(self):
        with patch.dict(os.environ, {"AGENT_CORE_URL": "https://agent-core:15678"}, clear=True), patch.object(
            vision, "urlopen", return_value=MagicMock()
        ) as send:
            vision.notify_capture_complete("sample", {"state": "cancelled"})
            context = send.call_args.kwargs["context"]
            self.assertFalse(context.check_hostname)
            self.assertEqual(context.verify_mode, ssl.CERT_NONE)


if __name__ == "__main__":
    unittest.main()
