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
    """list/delete keep the persistent capture directory from growing forever."""

    def setUp(self):
        self._tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self._tmp.cleanup)
        self.dir = Path(self._tmp.name)
        self.plugin = vision_capture.Plugin({"output_dir": self._tmp.name}, "", None,
                                            _Client(_Worker()))
        (self.dir / "photos").mkdir()
        (self.dir / "videos").mkdir()

    def _write(self, sub, name, size=10, age_days=0):
        path = self.dir / sub / name
        path.write_bytes(b"x" * size)
        if age_days:
            stamp = time.time() - age_days * 86400
            os.utime(path, (stamp, stamp))
        return path

    def test_list_returns_newest_first_with_usage(self):
        self._write("photos", "IMG_old.jpg", age_days=2)
        self._write("videos", "video_new.mp4")
        result = self.plugin.dispatch("list", {})
        self.assertTrue(result["ok"])
        self.assertEqual(result["total"], 2)
        self.assertEqual([f["name"] for f in result["files"]],
                         ["video_new.mp4", "IMG_old.jpg"])
        self.assertEqual({f["kind"] for f in result["files"]}, {"photo", "video"})
        self.assertIsNotNone(result["usage"])

    def test_list_filters_and_truncates_but_reports_total(self):
        for index in range(3):
            self._write("photos", f"IMG_{index}.jpg", age_days=index)
        result = self.plugin.dispatch("list", {"kind": "photo", "limit": 1})
        self.assertEqual(len(result["files"]), 1)
        self.assertEqual(result["total"], 3)
        self.assertEqual(result["files"][0]["name"], "IMG_0.jpg")
        self.assertEqual(self.plugin.dispatch("list", {"kind": "video"})["total"], 0)

    def test_list_rejects_unknown_kind(self):
        result = self.plugin.dispatch("list", {"kind": "audio"})
        self.assertFalse(result["ok"])
        self.assertEqual(result["code"], "INVALID_KIND")

    def test_delete_rejects_path_traversal_and_unknown_suffix(self):
        keep = self._write("photos", "IMG_keep.jpg")
        outside = self.dir / "outside.jpg"
        outside.write_bytes(b"keep me")
        for name in ("../outside.jpg", str(outside), "photos/IMG_keep.jpg", "IMG_keep.exe"):
            result = self.plugin.dispatch("delete", {"name": name})
            self.assertFalse(result["ok"], name)
            self.assertEqual(result["code"], "INVALID_NAME", name)
        self.assertTrue(keep.exists())
        self.assertTrue(outside.exists())

    def test_delete_by_name_frees_space_and_leaves_other_kind_alone(self):
        photo = self._write("photos", "IMG_a.jpg", size=10)
        video = self._write("videos", "video_a.mp4", size=20)
        result = self.plugin.dispatch("delete", {"name": "video_a.mp4"})
        self.assertTrue(result["ok"])
        self.assertEqual(result["deleted"], ["video_a.mp4"])
        self.assertEqual(result["freed_bytes"], 20)
        self.assertFalse(video.exists())
        self.assertTrue(photo.exists())

    def test_delete_older_than_days_only_removes_old_files(self):
        old = self._write("videos", "video_old.mp4", age_days=30)
        fresh = self._write("photos", "IMG_fresh.jpg")
        result = self.plugin.dispatch("delete", {"older_than_days": 7})
        self.assertTrue(result["ok"])
        self.assertEqual(result["deleted"], ["video_old.mp4"])
        self.assertFalse(old.exists())
        self.assertTrue(fresh.exists())

    def test_delete_without_selector_deletes_nothing(self):
        photo = self._write("photos", "IMG_b.jpg")
        video = self._write("videos", "video_b.mp4")
        for args in ({}, {"older_than_days": 0}):
            result = self.plugin.dispatch("delete", args)
            self.assertFalse(result["ok"])
            self.assertEqual(result["code"], "INVALID_ARGS")
        self.assertTrue(photo.exists())
        self.assertTrue(video.exists())

    def test_delete_skips_the_file_being_recorded(self):
        video = self._write("videos", "video_live.mp4")
        self.plugin._active_recording = {"path": str(video), "action_id": "x"}
        result = self.plugin.dispatch("delete", {"name": "video_live.mp4"})
        self.assertTrue(result["ok"])
        self.assertEqual(result["deleted"], [])
        self.assertEqual(result["skipped"], [{"name": "video_live.mp4",
                                              "reason": "recording_in_progress"}])
        self.assertTrue(video.exists())


if __name__ == "__main__":
    unittest.main()
