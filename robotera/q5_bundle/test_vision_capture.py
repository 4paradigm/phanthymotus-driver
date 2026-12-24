"""Focused, ROS-free tests for persistent vision capture."""

from __future__ import annotations

import io
import json
import os
from pathlib import Path
import tempfile
import threading
import time
import unittest
from unittest.mock import patch

import vision_capture


class _Worker:
    _running = True

    def __init__(self):
        self.sequence = 0
        self.after_sequences = []

    def wait_for_frame(self, kind, after_sequence=None, timeout_s=5.0):
        self.assert_kind(kind)
        self.after_sequences.append(after_sequence)
        if after_sequence is not None:
            assert after_sequence == self.sequence
        self.sequence += 1
        return {"data": b"\xff\xd8" + f"frame-{self.sequence}".encode() + b"\xff\xd9",
                "timestamp_ms": 0}, self.sequence

    @staticmethod
    def assert_kind(kind):
        assert kind == "rgb"


class _Client:
    def __init__(self, worker):
        self.camera_worker = worker


class _Process:
    def __init__(self, command, written):
        self.command = command
        self.stdin = self
        self.stderr = io.BytesIO()
        self._written = written
        self._closed = False
        self._returncode = None

    @property
    def closed(self):
        return self._closed

    def write(self, data):
        self._written.append(data)

    def close(self):
        self._closed = True

    def poll(self):
        return self._returncode

    def wait(self, timeout=None):
        del timeout
        Path(self.command[-1]).touch()
        self._returncode = 0
        return 0

    def kill(self):
        self._returncode = -9


class VisionCaptureTests(unittest.TestCase):
    def setUp(self):
        self._tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self._tmp.cleanup)
        self.dir = Path(self._tmp.name)
        self.plugin = vision_capture.Plugin(
            {"output_dir": self._tmp.name, "fps": 15}, "", None, _Client(_Worker()))
        # The admission reply is written by main.py in production; release the
        # completion gate here so a test never waits for the 10 s timeout.
        self.plugin._recorder._response_timeout_s = 0.2

    def _session(self, duration_s=1):
        return vision_capture.sa.RecordingSession(
            "vision_capture_record_video_test", lock=self.plugin._recorder.lock,
            duration_s=duration_s, include_audio=False)

    def test_recording_waits_for_new_worker_sequences_and_encodes_distinct_frames(self):
        worker = self.plugin._worker
        written = []
        session = self._session()
        original_popen = vision_capture.subprocess.Popen
        vision_capture.subprocess.Popen = lambda command, **_: _Process(command, written)
        try:
            result = self.plugin._record(session)
        finally:
            vision_capture.subprocess.Popen = original_popen
        self.assertTrue(result["ok"], result)
        self.assertGreater(result["frames"], 2)
        self.assertEqual(len(written), result["frames"])
        self.assertEqual(len(set(written)), len(written))
        self.assertTrue(all(sequence is not None for sequence in worker.after_sequences[1:]))

    def test_stop_cancels_async_recording_and_notifies_acp_once(self):
        started = threading.Event()
        notifications = []

        def fake_record(session):
            started.set()
            self.assertTrue(session.cancel_event.wait(1))
            return self.plugin._cancelled_result()

        self.plugin._record = fake_record
        with patch.object(vision_capture, "_acp_notify",
                          side_effect=lambda *args: notifications.append(args)):
            queued = self.plugin.dispatch("record_video", {"duration_s": 5})
            self.assertTrue(queued["ok"], queued)
            self.plugin.response_sent(queued["action_id"])
            self.assertTrue(started.wait(1))
            stopped = self.plugin.stop()
            for _ in range(100):
                if notifications:
                    break
                time.sleep(0.01)
        self.assertIn(stopped["state"], ("idle", "stopping"))
        self.assertEqual(len(notifications), 1)
        self.assertEqual(notifications[0][0], str(queued["action_id"]))
        self.assertEqual(notifications[0][1], "cancelled")
        self.assertIsNone(self.plugin.dispatch("info", {})["active_recording"])

    def test_info_is_json_serializable_while_recording(self):
        entered = threading.Event()
        release = threading.Event()

        def fake_record(session):
            entered.set()
            self.assertTrue(release.wait(2))
            return self.plugin._cancelled_result()

        notifications = []

        def record_notify(*args):
            notifications.append(args)

        self.plugin._record = fake_record
        with patch.object(vision_capture, "_acp_notify", side_effect=record_notify):
            queued = self.plugin.dispatch("record_video", {"duration_s": 5})
            self.plugin.response_sent(queued["action_id"])
            self.assertTrue(entered.wait(1))
            info = self.plugin.dispatch("info", {})
            release.set()
            # The slot commits `last` before it notifies, so wait for the
            # notification itself; leaving the patch early would let the real
            # _acp_notify POST to Agent Core.
            for _ in range(200):
                if notifications:
                    break
                time.sleep(0.01)
        self.assertTrue(notifications, "terminal event was never delivered")
        # The live encoder process must never reach the JSON-RPC writer.
        json.dumps(info)
        active = info["active_recording"]
        self.assertEqual(active["action_id"], str(queued["action_id"]))
        self.assertIn(active["phase"], ("recording", "notifying"))
        self.assertNotIn("process", active)
        self.assertNotIn("cancel_event", active)

    def test_publish_collision_reports_file_exists(self):
        written = []
        with patch.object(vision_capture.sa, "publish_file",
                          side_effect=FileExistsError("exists")), \
                patch.object(vision_capture.subprocess, "Popen",
                             side_effect=lambda command, **_: _Process(command, written)):
            result = self.plugin._record(self._session(duration_s=0.05))
        self.assertEqual(result["code"], "FILE_EXISTS")
        self.assertEqual(list((self.dir / "videos").iterdir()), [])

    def test_cancelled_take_removes_temporary_and_never_publishes(self):
        written = []
        session = self._session(duration_s=0.05)
        session.cancel_event.set()
        with patch.object(vision_capture.subprocess, "Popen",
                          side_effect=lambda command, **_: _Process(command, written)):
            result = self.plugin._record(session)
        self.assertEqual(result["code"], "RECORD_CANCELLED")
        videos = self.dir / "videos"
        self.assertEqual(list(videos.iterdir()) if videos.exists() else [], [])

    def test_failed_encoder_removes_temporary_and_never_publishes(self):
        written = []

        class FailedProcess(_Process):
            def wait(self, timeout=None):
                super().wait(timeout)
                self._returncode = 1
                return 1

        with patch.object(vision_capture.subprocess, "Popen",
                          side_effect=lambda command, **_: FailedProcess(command, written)):
            result = self.plugin._record(self._session(duration_s=0.05))
        self.assertEqual(result["code"], "RECORD_FAILED")
        self.assertEqual(list((self.dir / "videos").iterdir()), [])

    def test_completed_take_survives_a_later_stop(self):
        written = []
        with patch.object(vision_capture, "_acp_notify", side_effect=lambda *a: None), \
                patch.object(vision_capture.subprocess, "Popen",
                             side_effect=lambda command, **_: _Process(command, written)):
            queued = self.plugin.dispatch("record_video", {"duration_s": 1})
            self.plugin.response_sent(queued["action_id"])
            for _ in range(300):
                if self.plugin._recorder.last is not None:
                    break
                time.sleep(0.01)
            self.assertEqual(self.plugin._recorder.last["status"], "completed")
            stopped = self.plugin.dispatch("stop", {})
        self.assertEqual(stopped["state"], "idle")
        published = list((self.dir / "videos").iterdir())
        self.assertEqual(len(published), 1)
        self.assertTrue(published[0].name.startswith("video_"))


class MediaManagementTests(unittest.TestCase):
    """list/delete delegate to common.snapshot_archive and keep its contract."""

    def setUp(self):
        self._tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self._tmp.cleanup)
        self.dir = Path(self._tmp.name)
        self.plugin = vision_capture.Plugin({"output_dir": self._tmp.name}, "", None,
                                            _Client(_Worker()))
        env = patch.dict(os.environ, {"PHANTHY_CHANNEL_OUTPUT_DIR": "/work/resource/vision_capture"})
        env.start()
        self.addCleanup(env.stop)
        (self.dir / "photos").mkdir()
        (self.dir / "videos").mkdir()

    def _write(self, sub, name, size=10):
        path = self.dir / sub / name
        path.write_bytes(b"x" * size)
        return path

    def test_list_returns_newest_first_with_channel_reply_path(self):
        old = self._write("photos", "IMG_old.jpg", size=10)
        new = self._write("videos", "video_new.mp4", size=20)
        os.utime(old, (1_700_000_000, 1_700_000_000))
        result = self.plugin.dispatch("list", {})
        self.assertTrue(result["ok"])
        self.assertEqual(result["state"], "listed")
        self.assertEqual([f["filename"] for f in result["files"]],
                         ["video_new.mp4", "IMG_old.jpg"])
        first = result["files"][0]
        self.assertEqual(first["size"], 20)
        self.assertEqual(first["mime"], "video/mp4")
        self.assertTrue(first["path"].endswith("videos/video_new.mp4"))
        # Agent Core only opens this form: the data dir is mounted at /work/resource.
        self.assertTrue(first["channel_reply_path"].endswith("videos/video_new.mp4"))
        self.assertIn("/work/resource", first["channel_reply_path"])

    def test_list_skips_hidden_temp_files_and_foreign_suffixes(self):
        self._write("photos", "IMG_ok.jpg")
        self._write("photos", ".IMG_partial.jpg")
        self._write("photos", "notes.txt")
        self._write("videos", "video_ok.mp4")
        result = self.plugin.dispatch("list", {})
        self.assertEqual(sorted(f["filename"] for f in result["files"]),
                         ["IMG_ok.jpg", "video_ok.mp4"])

    def test_list_without_any_capture_returns_empty_list(self):
        empty = Path(self._tmp.name) / "nothing_here"
        plugin = vision_capture.Plugin({"output_dir": str(empty)}, "", None, _Client(_Worker()))
        result = plugin.dispatch("list", {})
        self.assertTrue(result["ok"])
        self.assertEqual(result["files"], [])

    def test_delete_by_name_removes_the_file(self):
        path = self._write("videos", "video_a.mp4", size=20)
        result = self.plugin.dispatch("delete", {"name": "video_a.mp4"})
        self.assertTrue(result["ok"])
        self.assertEqual(result["state"], "deleted")
        self.assertEqual(result["filename"], "video_a.mp4")
        self.assertFalse(path.exists())

    def test_delete_missing_file_reports_not_found(self):
        result = self.plugin.dispatch("delete", {"name": "video_missing.mp4"})
        self.assertFalse(result["ok"])
        self.assertEqual(result["code"], "NOT_FOUND")

    def test_delete_rejects_traversal_and_unknown_suffix(self):
        keep = self._write("photos", "IMG_keep.jpg")
        outside = self.dir / "outside.jpg"
        outside.write_bytes(b"keep me")
        for name in ("../outside.jpg", str(outside), "photos/IMG_keep.jpg", "IMG_keep.exe", ""):
            result = self.plugin.dispatch("delete", {"name": name})
            self.assertFalse(result["ok"], name)
            self.assertEqual(result["code"], "INVALID_ARGUMENT", name)
        self.assertTrue(keep.exists())
        self.assertTrue(outside.exists())

    def test_list_is_capped_to_the_newest_entries(self):
        for index in range(25):
            path = self._write("photos", f"IMG_{index}.jpg")
            os.utime(path, (1_700_000_000 + index, 1_700_000_000 + index))
        self._write("videos", ".video_live.tmp.mp4")
        result = self.plugin.dispatch("list", {})
        self.assertEqual([f["filename"] for f in result["files"]],
                         [f"IMG_{index}.jpg" for index in range(24, 4, -1)])

    def test_list_honours_an_explicit_limit(self):
        for index in range(25):
            path = self._write("photos", f"IMG_{index}.jpg")
            os.utime(path, (1_700_000_000 + index, 1_700_000_000 + index))
        result = self.plugin.dispatch("list", {"limit": 24})
        self.assertEqual([f["filename"] for f in result["files"]],
                         [f"IMG_{index}.jpg" for index in range(24, 0, -1)])

    def test_list_clamps_the_limit_to_the_shared_maximum(self):
        seen = []
        real = vision_capture.sa.list_all

        def capture(output_dir, limit=None):
            seen.append(limit)
            return real(output_dir, limit=limit)

        with patch.object(vision_capture.sa, "list_all", side_effect=capture):
            self.plugin.dispatch("list", {"limit": 10_000})
            self.plugin.dispatch("list", {"limit": -3})
            self.plugin.dispatch("list", {})
        self.assertEqual(seen, [vision_capture._MAX_LIST_LIMIT, 1,
                                vision_capture.sa.DEFAULT_LIST_LIMIT])

    def test_list_rejects_a_non_integer_limit(self):
        result = self.plugin.dispatch("list", {"limit": "many"})
        self.assertFalse(result["ok"])
        self.assertEqual(result["code"], "INVALID_ARGUMENT")

    def test_list_description_quotes_the_shared_constant(self):
        tool = self.plugin.get_tool()
        self.assertIn(str(vision_capture.sa.DEFAULT_LIST_LIMIT),
                      tool["inputSchema"]["x-action-params"]["list"]["description"])
        self.assertEqual(tool["inputSchema"]["properties"]["limit"]["default"],
                         vision_capture.sa.DEFAULT_LIST_LIMIT)

    def test_photo_is_hidden_until_publish_and_returns_channel_path(self):
        publish = vision_capture.sa.publish_file

        def inspect(temporary, destination):
            self.assertTrue(temporary.name.startswith("."))
            self.assertFalse(destination.exists())
            self.assertEqual(self.plugin.dispatch("list", {})["files"], [])
            self.assertEqual(self.plugin.dispatch("delete", {"name": temporary.name})["code"],
                             "INVALID_ARGUMENT")
            publish(temporary, destination)

        with patch.object(vision_capture.sa, "publish_file", side_effect=inspect):
            result = self.plugin.dispatch("capture_photo", {})
        self.assertTrue(result["ok"], result)
        path = Path(result["file_path"])
        self.assertEqual(result["filename"], path.name)
        self.assertEqual(result["channel_reply_path"],
                         f"/work/resource/vision_capture/photos/{path.name}")
        self.assertEqual(result["size"], path.stat().st_size)
        self.assertEqual(list(path.parent.iterdir()), [path])

    def test_photo_without_camera_reports_camera_unavailable(self):
        plugin = vision_capture.Plugin({"output_dir": str(self.dir)}, "", None,
                                       _Client(None))
        result = plugin.dispatch("capture_photo", {})
        self.assertFalse(result["ok"])
        self.assertEqual(result["code"], "CAMERA_UNAVAILABLE")


if __name__ == "__main__":
    unittest.main()
