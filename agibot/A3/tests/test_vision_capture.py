"""Unit tests for agibot/A3/vision_capture.py — no ROS, no real cameras.

The card follows Q5's ``vision_capture`` contract (photo + video, ACP
completion), so these tests pin the contract as much as the behaviour: action
names, the ``ok``/``file_path``/``code`` return shape, the refusals that stop a
stale frame from being published as a current photo, and the concurrency
guarantees (one recording at a time; every capture gets its own file).
"""

from __future__ import annotations

import io
import sys
import tempfile
import threading
import time
import unittest
from pathlib import Path
from unittest.mock import patch

DEVICE_DIR = Path(__file__).resolve().parent.parent
REPO_ROOT = DEVICE_DIR.parent.parent

for path in (str(REPO_ROOT), str(DEVICE_DIR)):
    if path not in sys.path:
        sys.path.insert(0, path)

import vision_capture  # noqa: E402


JPEG = b"\xff\xd8\xff\xe0fake-jpeg-payload\xff\xd9"


class _Nodes:
    """Stands in for A3Nodes: only the frame-cache surface the card uses."""

    def __init__(self, cameras=("chest_front_d457_rgb", "head_left_fisheye")):
        self._cameras = list(cameras)
        self._frames = {}
        self._seq = 0
        self.unique_payloads = False

    def camera_stream_keys(self):
        return [f"camera_{name}" for name in self._cameras]

    def set_frame(self, camera, jpeg=JPEG, age=0.0):
        self._seq += 1
        self._frames[f"camera_{camera}"] = (jpeg, age, self._seq)

    def latest_frame(self, key):
        entry = self._frames.get(key)
        if entry is None:
            return None, None, None
        jpeg, age, _ = entry
        # A live camera keeps producing new frames; model that so the recorder's
        # "must be a NEW frame" check is exercised rather than trivially passed.
        self._seq += 1
        if self.unique_payloads:
            jpeg = jpeg + str(self._seq).encode()
        self._frames[key] = (jpeg, age, self._seq)
        return jpeg, age, self._seq


class _FakeStdin(io.BytesIO):
    closed = False

    def close(self):
        self.closed = True


class _FakeProc:
    """Stands in for an ffmpeg process: accepts MJPEG on stdin, writes the file."""

    def __init__(self, args, **kwargs):
        self.args = list(args)
        self.path = Path(self.args[-1])
        self.stdin = _FakeStdin()
        self.stderr = io.BytesIO(b"")
        self.returncode = 0
        self.terminated = False

    def poll(self):
        return 0 if self.terminated else None

    def wait(self, timeout=None):
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self.path.write_bytes(b"fake-mp4")
        return 0

    def terminate(self):
        self.terminated = True
        self.stdin.close()

    def kill(self):
        self.terminate()


class VisionCaptureToolTests(unittest.TestCase):
    def test_tool_declaration_matches_the_q5_contract(self):
        plugin = vision_capture.make_vision_capture_plugin(_Nodes())
        tool = plugin.get_tool()
        self.assertEqual(tool["name"], "vision_capture")
        self.assertEqual(tool["type"], "actuator")
        self.assertFalse(tool["multiInstance"])

        schema = tool["inputSchema"]
        self.assertEqual(set(schema["properties"]["action"]["enum"]),
                         {"start", "capture_photo", "record_video", "list_cameras", "info", "stop"})
        self.assertEqual(schema["properties"]["camera"]["enum"],
                         ["chest_front_d457_rgb", "head_left_fisheye"])
        duration = schema["properties"]["duration_s"]
        self.assertEqual(duration["default"], 5)
        self.assertEqual((duration["minimum"], duration["maximum"]), (1, 30))
        self.assertEqual(schema["x-completion"]["actions"], ["record_video"])
        self.assertEqual(schema["x-completion"]["timeout"], 30 + 15)

    def test_no_cameras_configured_leaves_the_enum_out_rather_than_empty(self):
        plugin = vision_capture.make_vision_capture_plugin(_Nodes(cameras=()))
        self.assertNotIn("enum", plugin.get_tool()["inputSchema"]["properties"]["camera"])


class VisionCapturePhotoTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.out = Path(tmp.name)

    def _plugin(self, nodes, **cfg):
        settings = {"output_dir": str(self.out)}
        settings.update(cfg)
        return vision_capture.make_vision_capture_plugin(nodes, settings)

    def test_fresh_frame_is_written_once_and_reported(self):
        nodes = _Nodes()
        nodes.set_frame("chest_front_d457_rgb", age=0.2)
        result = self._plugin(nodes).dispatch("capture_photo", {"camera": "chest_front_d457_rgb"})

        self.assertTrue(result["ok"])
        self.assertEqual(result["media_type"], "photo")
        self.assertEqual(result["bytes"], len(JPEG))
        self.assertAlmostEqual(result["age_s"], 0.2, places=3)
        written = Path(result["file_path"])
        self.assertTrue(written.is_file())
        self.assertEqual(written.read_bytes(), JPEG)
        self.assertEqual(written.parent.name, "photos")
        self.assertEqual(list(self.out.rglob("*.part")), [])

    def test_missing_frame_is_refused_and_writes_nothing(self):
        result = self._plugin(_Nodes()).dispatch("capture_photo",
                                                 {"camera": "chest_front_d457_rgb"})
        self.assertFalse(result["ok"])
        self.assertEqual(result["code"], "NO_FRAME")
        self.assertEqual(list(self.out.rglob("*.jpg")), [])

    def test_stale_frame_is_refused_and_writes_nothing(self):
        nodes = _Nodes()
        nodes.set_frame("chest_front_d457_rgb", age=12.5)
        result = self._plugin(nodes).dispatch("capture_photo",
                                              {"camera": "chest_front_d457_rgb"})
        self.assertFalse(result["ok"])
        self.assertEqual(result["code"], "STALE_FRAME")
        self.assertAlmostEqual(result["age_s"], 12.5, places=3)
        self.assertEqual(list(self.out.rglob("*.jpg")), [])

    def test_camera_prefix_is_accepted_because_the_canvas_uses_both_names(self):
        nodes = _Nodes()
        nodes.set_frame("chest_front_d457_rgb")
        result = self._plugin(nodes).dispatch(
            "capture_photo", {"camera": "camera_chest_front_d457_rgb"})
        self.assertTrue(result["ok"])
        self.assertEqual(result["camera"], "chest_front_d457_rgb")

    def test_unknown_camera_is_an_argument_error(self):
        result = self._plugin(_Nodes()).dispatch("capture_photo", {"camera": "tail_fisheye"})
        self.assertFalse(result["ok"])
        self.assertEqual(result["code"], "INVALID_ARGUMENT")
        self.assertIn("chest_front_d457_rgb", result["message"])

    def test_ambiguous_camera_without_argument_is_an_argument_error(self):
        result = self._plugin(_Nodes()).dispatch("capture_photo", {})
        self.assertEqual(result["code"], "INVALID_ARGUMENT")

    def test_concurrent_captures_never_share_a_file(self):
        nodes = _Nodes()
        nodes.set_frame("chest_front_d457_rgb")
        nodes.unique_payloads = True
        plugin = self._plugin(nodes)

        results, barrier = [], threading.Barrier(8)

        def capture():
            barrier.wait()
            results.append(plugin.dispatch("capture_photo",
                                           {"camera": "chest_front_d457_rgb"}))

        threads = [threading.Thread(target=capture) for _ in range(8)]
        for thread in threads:
            thread.start()
        for thread in threads:
            thread.join(timeout=10)

        self.assertTrue(all(r["ok"] for r in results))
        paths = {r["file_path"] for r in results}
        self.assertEqual(len(paths), 8, "each capture must get its own file")
        for result in results:
            written = Path(result["file_path"])
            self.assertTrue(written.is_file())
            self.assertEqual(written.stat().st_size, result["bytes"])
        self.assertEqual(list(self.out.rglob("*.part")), [])


class VisionCaptureVideoTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.out = Path(tmp.name)

    def _plugin(self, nodes, acp_notify=None, **cfg):
        settings = {"output_dir": str(self.out)}
        settings.update(cfg)
        return vision_capture.make_vision_capture_plugin(nodes, settings, acp_notify=acp_notify)

    def test_missing_encoder_is_reported_rather_than_faked(self):
        nodes = _Nodes()
        nodes.set_frame("chest_front_d457_rgb")
        with patch.object(vision_capture.shutil, "which", return_value=None):
            result = self._plugin(nodes).dispatch(
                "record_video", {"camera": "chest_front_d457_rgb", "duration_s": 1})
        self.assertFalse(result["ok"])
        self.assertEqual(result["code"], "ENCODER_UNAVAILABLE")

    def test_bad_duration_is_rejected_before_touching_the_camera(self):
        for bad in (0, 31, "3", True, 2.5):
            result = self._plugin(_Nodes()).dispatch(
                "record_video", {"camera": "chest_front_d457_rgb", "duration_s": bad})
            self.assertFalse(result["ok"], msg=f"duration={bad!r}")
            self.assertEqual(result["code"], "INVALID_DURATION", msg=f"duration={bad!r}")

    def test_second_recording_is_refused_while_one_is_active(self):
        nodes = _Nodes()
        nodes.set_frame("chest_front_d457_rgb")
        plugin = self._plugin(nodes)
        plugin._active = {"action_id": "busy", "cancel": threading.Event(),
                          "thread": None, "process": None}
        with patch.object(vision_capture.shutil, "which", return_value="/usr/bin/ffmpeg"):
            result = plugin.dispatch("record_video",
                                     {"camera": "chest_front_d457_rgb", "duration_s": 1})
        self.assertFalse(result["ok"])
        self.assertEqual(result["code"], "RECORD_IN_PROGRESS")
        self.assertEqual(result["action_id"], "busy")

    def test_two_concurrent_requests_admit_exactly_one_recording(self):
        """Admission is one critical section: two callers must not both win."""
        nodes = _Nodes()
        nodes.set_frame("chest_front_d457_rgb")
        plugin = self._plugin(nodes)
        results, barrier = [], threading.Barrier(2)

        def record():
            barrier.wait()
            results.append(plugin.dispatch(
                "record_video", {"camera": "chest_front_d457_rgb", "duration_s": 1}))

        with patch.object(vision_capture.shutil, "which", return_value="/usr/bin/ffmpeg"), \
                patch.object(vision_capture.subprocess, "Popen", _FakeProc):
            threads = [threading.Thread(target=record) for _ in range(2)]
            for thread in threads:
                thread.start()
            for thread in threads:
                thread.join(timeout=10)
            time.sleep(2.0)  # let the winner finish so the slot is free again

        accepted = [r for r in results if r["ok"]]
        refused = [r for r in results if not r["ok"]]
        self.assertEqual(len(accepted), 1, f"results={results}")
        self.assertEqual(len(refused), 1, f"results={results}")
        self.assertEqual(refused[0]["code"], "RECORD_IN_PROGRESS")

    def test_recording_is_paced_to_the_requested_fps(self):
        """Frame count IS clip length: 15 fps for 1 s must be ~15 frames."""
        nodes = _Nodes()
        nodes.set_frame("chest_front_d457_rgb")
        notified = []
        plugin = self._plugin(
            nodes,
            acp_notify=lambda action_id, status, result, tool="": notified.append(
                (action_id, status, result)))

        with patch.object(vision_capture.shutil, "which", return_value="/usr/bin/ffmpeg"), \
                patch.object(vision_capture.subprocess, "Popen", _FakeProc):
            started = plugin.dispatch("record_video",
                                      {"camera": "chest_front_d457_rgb", "duration_s": 1})
            self.assertTrue(started["ok"])
            deadline = time.time() + 15
            while time.time() < deadline and not notified:
                time.sleep(0.05)

        self.assertTrue(notified, "ACP completion was never reported")
        action_id, status, result = notified[0]
        self.assertEqual(action_id, started["action_id"])
        self.assertEqual(status, "completed")
        self.assertTrue(result["ok"])
        self.assertTrue(Path(result["file_path"]).is_file())
        self.assertEqual(Path(result["file_path"]).parent, self.out / "videos")
        # Unpaced recording would write as fast as the camera produces frames.
        self.assertGreaterEqual(result["frames"], 12, f"frames={result['frames']}")
        self.assertLessEqual(result["frames"], 18, f"frames={result['frames']}")

    def test_stop_terminates_the_encoder_and_reports_cancelled(self):
        nodes = _Nodes()
        nodes.set_frame("chest_front_d457_rgb")
        notified = []
        plugin = self._plugin(
            nodes,
            acp_notify=lambda action_id, status, result, tool="": notified.append(
                (action_id, status, result)))

        with patch.object(vision_capture.shutil, "which", return_value="/usr/bin/ffmpeg"), \
                patch.object(vision_capture.subprocess, "Popen", _FakeProc):
            started = plugin.dispatch("record_video",
                                      {"camera": "chest_front_d457_rgb", "duration_s": 20})
            self.assertTrue(started["ok"])
            time.sleep(0.3)
            stopped = plugin.dispatch("stop", {})
            self.assertTrue(stopped["ok"])
            self.assertIn(stopped["state"], ("idle", "stopping"))

            deadline = time.time() + 15
            while time.time() < deadline and not notified:
                time.sleep(0.05)

        self.assertTrue(notified, "a cancelled recording must still complete its ACP")
        _action_id, status, result = notified[0]
        self.assertEqual(status, "cancelled")
        self.assertEqual(result["code"], "RECORD_CANCELLED")
        # The slot is released only by the worker, so nothing is left behind.
        self.assertIsNone(plugin._active)


class VisionCaptureStateTests(unittest.TestCase):
    def test_list_cameras_reports_freshness_per_camera(self):
        nodes = _Nodes(cameras=("fresh", "old", "silent"))
        nodes.set_frame("fresh", age=0.5)
        nodes.set_frame("old", age=30.0)
        plugin = vision_capture.make_vision_capture_plugin(nodes, {})
        by_name = {c["camera"]: c for c in plugin.dispatch("list_cameras", {})["cameras"]}
        self.assertTrue(by_name["fresh"]["fresh"])
        self.assertFalse(by_name["old"]["fresh"])
        self.assertFalse(by_name["silent"]["has_frame"])
        self.assertIsNone(by_name["silent"]["age_s"])

    def test_info_reports_configuration(self):
        plugin = vision_capture.make_vision_capture_plugin(
            _Nodes(), {"output_dir": "/tmp/x", "max_frame_age_s": 1.5})
        info = plugin.dispatch("info", {})
        self.assertEqual(Path(info["output_dir"]), Path("/tmp/x"))
        self.assertAlmostEqual(info["max_frame_age_s"], 1.5)
        self.assertEqual((info["fps"], info["max_duration_s"]), (15, 30))

    def test_stop_without_a_recording_is_honest_about_it(self):
        plugin = vision_capture.make_vision_capture_plugin(_Nodes(), {})
        self.assertEqual(plugin.dispatch("stop", {})["state"], "idle")

    def test_config_values_are_clamped_not_trusted(self):
        plugin = vision_capture.make_vision_capture_plugin(
            _Nodes(), {"fps": 99, "max_duration_s": 999, "max_frame_age_s": "soon"})
        self.assertEqual(plugin._fps, 15)
        self.assertEqual(plugin._max_duration_s, 30)
        self.assertAlmostEqual(plugin._max_age, vision_capture.DEFAULT_MAX_FRAME_AGE_S)

    def test_unknown_action_is_not_claimed(self):
        plugin = vision_capture.make_vision_capture_plugin(_Nodes(), {})
        self.assertIsNone(plugin.dispatch("delete", {}))


if __name__ == "__main__":
    unittest.main()
