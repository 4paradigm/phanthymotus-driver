"""Focused, ROS-free tests for persistent vision capture."""

from __future__ import annotations

import io
import os
from pathlib import Path
import tempfile
import threading
import time
import unittest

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
        return {"data": f"frame-{self.sequence}".encode(), "timestamp_ms": 0}, self.sequence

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
    def test_recording_waits_for_new_worker_sequences_and_encodes_distinct_frames(self):
        worker = _Worker()
        written = []
        original_popen = vision_capture.subprocess.Popen
        vision_capture.subprocess.Popen = lambda command, **_: _Process(command, written)
        try:
            with tempfile.TemporaryDirectory() as directory:
                plugin = vision_capture.Plugin({"output_dir": directory, "fps": 15}, "", None, _Client(worker))
                result = plugin._record_video(1, threading.Event())
        finally:
            vision_capture.subprocess.Popen = original_popen
        self.assertTrue(result["ok"])
        self.assertGreater(result["frames"], 2)
        self.assertEqual(len(written), result["frames"])
        self.assertEqual(len(set(written)), len(written))
        self.assertTrue(all(sequence is not None for sequence in worker.after_sequences[1:]))

    def test_stop_cancels_async_recording_and_notifies_acp_once(self):
        worker = _Worker()
        plugin = vision_capture.Plugin({}, "", None, _Client(worker))
        started = threading.Event()
        notifications = []
        original_notify = vision_capture._acp_notify

        def fake_record(requested, cancel_event, active=None):
            del requested, active
            started.set()
            self.assertTrue(cancel_event.wait(1))
            return plugin._cancelled_result()

        plugin._record_video = fake_record
        vision_capture._acp_notify = lambda *args: notifications.append(args)
        try:
            queued = plugin.dispatch("record_video", {"duration_s": 5})
            self.assertTrue(started.wait(1))
            stopped = plugin.stop()
            self.assertEqual(stopped["state"], "idle")
            self.assertEqual(stopped["action_id"], queued["action_id"])
            for _ in range(100):
                if notifications:
                    break
                time.sleep(0.01)
        finally:
            vision_capture._acp_notify = original_notify

        self.assertEqual(len(notifications), 1)
        self.assertEqual(notifications[0][0], queued["action_id"])
        self.assertEqual(notifications[0][1], "cancelled")
        self.assertEqual(plugin.dispatch("info", {})["active_recording"], None)


class MediaManagementTests(unittest.TestCase):
    """list/delete delegate to common.snapshot_archive and keep its contract."""

    def setUp(self):
        self._tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self._tmp.cleanup)
        self.dir = Path(self._tmp.name)
        self.plugin = vision_capture.Plugin({"output_dir": self._tmp.name}, "", None,
                                            _Client(_Worker()))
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
        original = vision_capture._LIST_LIMIT
        vision_capture._LIST_LIMIT = 2
        try:
            for index in range(3):
                self._write("photos", f"IMG_{index}.jpg")
                os.utime(self.dir / "photos" / f"IMG_{index}.jpg",
                         (1_700_000_000 + index, 1_700_000_000 + index))
            result = self.plugin.dispatch("list", {})
        finally:
            vision_capture._LIST_LIMIT = original
        self.assertEqual([f["filename"] for f in result["files"]],
                         ["IMG_2.jpg", "IMG_1.jpg"])

    def test_list_hides_the_in_progress_recording(self):
        self._write("videos", "video_done.mp4")
        live = self._write("videos", "video_live.mp4")
        self.plugin._active_recording = {"path": str(live), "action_id": "x"}
        result = self.plugin.dispatch("list", {})
        self.assertEqual([f["filename"] for f in result["files"]], ["video_done.mp4"])

    def test_delete_skips_the_file_being_recorded(self):
        video = self._write("videos", "video_live.mp4")
        self.plugin._active_recording = {"path": str(video), "action_id": "x"}
        result = self.plugin.dispatch("delete", {"name": "video_live.mp4"})
        self.assertFalse(result["ok"])
        self.assertEqual(result["code"], "RESOURCE_BUSY")
        self.assertTrue(video.exists())


if __name__ == "__main__":
    unittest.main()
