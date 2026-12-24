"""ROS-free tests for the Adam ``vision_capture`` card."""

from __future__ import annotations

from pathlib import Path
import sys
import tempfile
import threading
import time
import types
import unittest
from unittest.mock import Mock, patch

# The host-side unit-test environment need not carry the Jetson image's NumPy
# dependency. The capture test substitutes its own pixel copy function.
sys.modules.setdefault("numpy", types.ModuleType("numpy"))

from device import VisionCapturePlugin, ZedCameraPlugin, _LatestFrameQueue


class VisionCaptureTests(unittest.TestCase):
    @staticmethod
    def _camera():
        """Make the small cache portion of a camera without ROS/ZED hardware."""
        camera = object.__new__(ZedCameraPlugin)
        camera._lock = threading.Lock()
        camera._photo_condition = threading.Condition(camera._lock)
        camera._photo_waiters = 0
        camera._latest_rgb = {"data": b"old", "timestamp_ms": 0, "sequence": 4}
        camera._rgb_sequence = 4
        camera._running = True
        camera._state = {"state": "running", "available": True, "error": None}
        return camera

    def test_zed_rgb_preserves_latest_frame_stamp_without_using_encode_time(self):
        valid = 1_798_096_426_123_456_789
        for result, expected in ((valid, valid), (0, 0), (None, 0), (AttributeError(), 0), (TypeError(), 0)):
            with self.subTest(result=result), patch("device.Node"):
                camera = ZedCameraPlugin({}, "adam", Mock())
                camera._running = True
                camera._card_enabled.update(camera_depth=False, camera_pointcloud=False)
                camera._frame_queues = {key: _LatestFrameQueue() for key in ("rgb", "depth", "pointcloud")}
                sl = Mock()
                sdk = sl.Camera.return_value
                sdk.open.return_value = sl.ERROR_CODE.SUCCESS
                sdk.retrieve_image.side_effect = [sl.ERROR_CODE.SUCCESS, sl.ERROR_CODE.SUCCESS, sl.ERROR_CODE.FAILURE]
                camera._load_zed_module = lambda: sl
                camera._camera_metadata = Mock(return_value={})
                sl.Mat.return_value.get_data.side_effect = [b"first", b"second"]
                stamp = sdk.get_timestamp.return_value
                stamp.get_nanoseconds.side_effect = [123, result]
                if isinstance(result, TypeError):
                    sdk.get_timestamp.side_effect = [stamp, result]
                camera._set_error = Mock(wraps=camera._set_error)

                def grab(_):
                    if sdk.grab.call_count > 3:
                        camera._stop_event.set()
                    return sl.ERROR_CODE.SUCCESS

                sdk.grab.side_effect = grab
                np = types.SimpleNamespace(array=lambda pixels, copy: pixels)
                camera._advance_deadline = lambda *_: 0.  # Request RGB on each grab.
                with patch.dict(sys.modules, {"numpy": np}):
                    camera._capture_loop_body()
                camera._set_error.assert_called_once()  # Only the final image retrieval failed.
                self.assertIn("retrieve_image failed", camera._state["error"])
                self.assertFalse(camera._frame_queues["rgb"]._queue.empty())
                sdk.get_timestamp.assert_called_with(sl.TIME_REFERENCE.IMAGE)
                self.assertEqual(2, sdk.get_timestamp.call_count)
                camera._stop_event.clear()
                camera._CompressedImage = Mock()
                stamp = types.SimpleNamespace(sec=0, nanosec=0)
                camera._CompressedImage.return_value.header.stamp = stamp
                camera._encode_jpeg = lambda pixels, *_: pixels
                camera._rgb_pub = Mock()
                camera._rgb_pub.publish.side_effect = lambda _: camera._stop_event.set()
                camera._set_error = self.fail
                with patch.dict(sys.modules, {"PIL": Mock()}):
                    camera._rgb_worker()
                self.assertEqual(b"second", camera._rgb_pub.publish.call_args.args[0].data)
                self.assertEqual(divmod(expected, 1_000_000_000), (stamp.sec, stamp.nanosec))

    def test_tool_matches_tianyi_action_contract(self):
        card = VisionCapturePlugin({}, self._camera())
        schema = card.get_tool()["inputSchema"]
        self.assertEqual(schema["properties"]["action"]["enum"][:6], [
            "capture_image", "record_video", "start_recording",
            "stop_recording", "list", "delete",
        ])
        self.assertEqual(schema["x-completion"]["actions"], ["record_video"])

    def test_capture_image_waits_for_a_new_jpeg_then_lists_and_deletes_it(self):
        camera = self._camera()

        def publish_new_frame():
            time.sleep(0.02)
            with camera._photo_condition:
                camera._rgb_sequence += 1
                camera._latest_rgb = {
                    "data": b"new-jpeg", "timestamp_ms": 1, "sequence": camera._rgb_sequence,
                }
                camera._photo_condition.notify_all()

        writer = threading.Thread(target=publish_new_frame)
        writer.start()
        with tempfile.TemporaryDirectory() as directory:
            card = VisionCapturePlugin({"output_dir": directory, "timeout_s": 1}, camera)
            result = card.dispatch("capture_image", {"image_name": "adam-test"})
            self.assertEqual(result["state"], "captured")
            self.assertEqual(result["filename"], "adam-test.jpg")
            self.assertEqual(Path(result["path"]).read_bytes(), b"new-jpeg")
            listed = card.dispatch("list", {})
            self.assertEqual(listed["files"][0]["filename"], "adam-test.jpg")
            self.assertEqual(card.dispatch("delete", {"name": "adam-test.jpg"})["state"], "deleted")
            self.assertFalse(Path(result["path"]).exists())
        writer.join()
        self.assertEqual(camera._photo_waiters, 0)

    def test_capture_image_rejects_unsafe_name(self):
        with tempfile.TemporaryDirectory() as directory:
            card = VisionCapturePlugin({"output_dir": directory}, self._camera())
            result = card.dispatch("capture_image", {"image_name": "../escape"})
            self.assertIn("name must be", result["error"])

    def test_capture_image_reports_camera_timeout(self):
        camera = self._camera()
        card = VisionCapturePlugin({"timeout_s": 1}, camera)
        # Call the camera directly so the test is bounded without waiting for
        # the card's intentionally human-friendly one-second minimum.
        with self.assertRaisesRegex(RuntimeError, "no fresh RGB frame"):
            camera.capture_photo(0.01)

    def test_video_frame_count_tracks_wall_clock_when_camera_lags(self):
        card = VisionCapturePlugin({"video_fps": 15}, self._camera())
        count = 0
        # Simulate an 11.5 FPS camera feeding a 15 FPS encoder for two seconds.
        for frame_index in range(23):
            elapsed = min(2.0, (frame_index + 1) / 11.5)
            count = card._target_frame_count(elapsed, count)
        self.assertEqual(count, 30)


if __name__ == "__main__":
    unittest.main()
