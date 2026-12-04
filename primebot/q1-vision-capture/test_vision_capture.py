"""ROS-free checks for Q1 vision-capture behavior."""

from io import BytesIO
import json
import os
import ssl
import subprocess
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory
from threading import Event
from unittest.mock import MagicMock, patch

from media_preview import jpeg_frames
import vision_capture as vision


class VisionCaptureTests(unittest.TestCase):
    def setUp(self):
        directory = TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.card = vision.VisionCaptureCard({"rtsp_url": "rtsp://localhost/test"})
        self.card.output_dir = Path(directory.name)
        self.card.start()
        self.addCleanup(self.card.stop)

    def test_capture_image_publishes_jpeg_and_metadata(self):
        jpeg = b"jpeg fixture"

        def capture(url, path):
            self.assertEqual(url, self.card.rtsp_url)
            self.assertNotEqual(path.parent, self.card.output_dir)
            path.write_bytes(jpeg)

        with patch.object(vision, "capture_image", side_effect=capture), patch.object(
            vision, "media_timestamp", return_value="20261203_160000_000001"
        ):
            result = self.card.dispatch("capture_image", {"image_name": "arrival"})

        filename = "arrival_20261203_160000_000001.jpg"
        path = self.card.output_dir / filename
        self.assertEqual(result, {
            "state": "captured",
            "filename": filename,
            "path": str(path),
            "channel_reply_path": str(self.card.channel_dir / filename),
            "mime": "image/jpeg",
            "size": len(jpeg),
        })
        self.assertEqual(path.read_bytes(), jpeg)
        self.assertEqual(list(self.card.output_dir.iterdir()), [path])

    def test_manual_recording_publishes_mp4_only_after_stop(self):
        process = MagicMock()
        mp4 = b"mp4 fixture"
        temporary_paths = []

        def start(url, path, duration):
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
            vision, "notify_recording_complete"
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

    def test_preview_and_duration_use_the_completed_media(self):
        preview = MagicMock()
        preview.topics = [{"topic": "/q1/photo", "format": "image/jpeg"}]
        preview.play.return_value = {"state": "playing"}
        self.card.preview = preview
        self.assertEqual(self.card.get_tool()["topic_out"], preview.topics)
        self.assertEqual(self.card.dispatch("info", {})["topic_out"], preview.topics)

        def capture(_url, path):
            path.write_bytes(b"photo")

        with patch.object(vision, "capture_image", side_effect=capture):
            photo = self.card.dispatch("capture_image", {})
        preview.publish_photo.assert_called_once_with(Path(photo["path"]))

        def start(_url, path, _duration):
            path.write_bytes(b"video")
            return MagicMock()

        with patch.object(vision, "start_video_process", side_effect=start), patch.object(
            vision, "stop_video_process"
        ), patch.object(vision.subprocess, "run", return_value=MagicMock(stdout="5.019\n")):
            self.card.dispatch("start_recording", {})
            preview.play.assert_not_called()
            video = self.card.dispatch("stop_recording", {})
        self.assertEqual(video["actual_duration_seconds"], 5.019)
        preview.play.assert_called_once_with(Path(video["path"]))
        self.assertEqual(self.card.dispatch("replay_last_video", {})["state"], "playing")
        preview.play.assert_called_with()

    def test_multipart_preview_reads_complete_frames_only(self):
        first = b"first\r\n--not-a-boundary"
        second = b"second"

        def part(frame):
            return (b"--ffmpeg\r\nContent-type: image/jpeg\r\nContent-length: "
                    + str(len(frame)).encode() + b"\r\n\r\n" + frame + b"\r\n")

        truncated = b"--ffmpeg\r\nContent-length: 9\r\n\r\nshort"
        self.assertEqual(list(jpeg_frames(BytesIO(part(first) + part(second) + truncated))), [first, second])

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
