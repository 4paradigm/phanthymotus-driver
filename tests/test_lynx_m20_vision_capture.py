"""Offline capture tests; no ROS, RTSP server or robot required."""
from concurrent.futures import ThreadPoolExecutor
from io import BytesIO
import importlib.util
import os
from pathlib import Path
import sys
import subprocess
import tempfile
import threading
import time
from types import SimpleNamespace
import unittest
import warnings
from unittest.mock import Mock, patch

from PIL import Image

ROOT = Path(__file__).resolve().parents[1]
DRIVER = ROOT / "deep_robotics/lynx_m20"
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(DRIVER))
from vision_capture import VisionCapturePlugin, atomic_photo, validate_jpeg
from camera import M20CameraPlugin

_REAL_RUN = subprocess.run


def jpeg(color="red"):
    output = BytesIO()
    Image.new("RGB", (32, 24), color).save(output, "JPEG")
    return output.getvalue()


class CaptureTests(unittest.TestCase):
    def setUp(self):
        self.real_run = _REAL_RUN
        self.scratch = tempfile.TemporaryDirectory()
        self.addCleanup(self.scratch.cleanup)
        self.root = Path(self.scratch.name) / "capture"
        message = lambda: SimpleNamespace(header=SimpleNamespace())
        self.modules = patch.dict(sys.modules, {"sensor_msgs.msg": SimpleNamespace(CompressedImage=message)})
        self.modules.start()
        self.addCleanup(self.modules.stop)
        self.camera = M20CameraPlugin(Mock(), "host", "camera_front", "rtsp://test")
        self.camera.core.errors.return_value = {}
        self.camera._stop.clear()
        self.camera._process = Mock()
        self.camera._process.poll.return_value = None
        self.plugin = VisionCapturePlugin({"output_dir": str(self.root), "timeout_s": 0.3}, self.camera)
        # Windows offline CI need not ship FFmpeg. Pillow decodes real fixtures;
        # the external strict decoder's success/error/timeout contracts are
        # exercised separately, without starting RTSP or a subprocess per frame.
        self.decoder = patch("vision_capture.subprocess.run", return_value=SimpleNamespace(returncode=0, stderr=b""))
        self.decoder_mock = self.decoder.start()
        self.addCleanup(self.decoder.stop)

    def capture(self, data=None, args=None):
        # Signal entry into the real camera wait, avoiding scheduling sleeps.
        entered = threading.Event()
        original = self.camera.capture_frame
        def wait(*arguments):
            entered.set()
            return original(*arguments)
        result = []
        with patch.object(self.camera, "capture_frame", side_effect=wait):
            worker = threading.Thread(target=lambda: result.append(self.plugin.dispatch("capture_photo", args or {})))
            with self.camera._frames:
                worker.start()
                self.assertTrue(entered.wait(1))
            # Synchronize with Condition.wait releasing the camera lock.
            time.sleep(0.02)
            self.assertTrue(worker.is_alive())
            self.camera._publish(data if data is not None else jpeg())
            worker.join(2)
            self.assertFalse(worker.is_alive())
        return result[0]

    def assert_empty(self):
        self.assertEqual([], [p for p in self.root.rglob("*") if p.is_file()])

    def test_old_cache_is_ignored_and_new_jpeg_decodes(self):
        self.camera._publish(jpeg("blue"))
        result = self.capture(jpeg("red"))
        self.assertTrue(result["ok"], result)
        path = Path(result["file_path"])
        self.assertEqual(jpeg("red"), path.read_bytes())
        with Image.open(path) as image:
            image.load()
            self.assertEqual((32, 24), image.size)
        self.assertEqual([path], list(path.parent.iterdir()))
        self.assertIn("captured_at", result)
        self.assertIn("frame_age_s", result)

    def test_corrupt_and_truncated_jpegs_leave_no_files(self):
        for data in (b"", b"\xff\xd8fake\xff\xd9", jpeg()[:-20], jpeg()[:100] + b"\xff\xd9"):
            result = self.capture(data)
            self.assertEqual("CAPTURE_FAILED", result["code"])
            self.assert_empty()

    def test_strict_decoder_warning_exit_timeout_and_missing_binary(self):
        output = BytesIO()
        Image.effect_noise((480, 320), 100).convert("RGB").save(output, "JPEG")
        damaged = output.getvalue()[:-200] + b"\xff\xd9"
        for outcome in (SimpleNamespace(returncode=0, stderr=b"overread"),
                        SimpleNamespace(returncode=1, stderr=b"decode failed"),
                        subprocess.TimeoutExpired("ffmpeg", 0.1),
                        FileNotFoundError("ffmpeg not installed")):
            if isinstance(outcome, Exception):
                self.decoder_mock.side_effect = outcome
            else:
                self.decoder_mock.side_effect = None
                self.decoder_mock.return_value = outcome
            result = self.capture(damaged)
            self.assertEqual("CAPTURE_FAILED", result["code"])
            self.assert_empty()
        self.assertTrue(self.decoder_mock.called)

    def test_decoder_is_bounded_and_reads_bytes_without_temp_file(self):
        result = self.capture()
        self.assertTrue(result["ok"], result)
        args, kwargs = self.decoder_mock.call_args
        self.assertIn("explode", args[0])
        self.assertIn("-xerror", args[0])
        self.assertEqual(jpeg(), kwargs["input"])
        self.assertGreater(kwargs["timeout"], 0)
        self.assertLessEqual(kwargs["timeout"], self.plugin._timeout_s)
        self.assertEqual([
            "ffmpeg", "-nostdin", "-hide_banner", "-loglevel", "error",
            "-xerror", "-err_detect", "explode", "-threads", "1",
            "-f", "image2pipe", "-vcodec", "mjpeg", "-i", "pipe:0",
            "-an", "-f", "null", "-",
        ], args[0])

    def test_deprecation_warning_is_not_promoted_to_error(self):
        with patch("vision_capture.Image.open", wraps=Image.open) as open_image:
            with patch("vision_capture.subprocess.run", return_value=SimpleNamespace(returncode=0, stderr=b"")):
                with warnings.catch_warnings():
                    warnings.warn("deprecated api", DeprecationWarning)
                    validate_jpeg(jpeg())
        self.assertTrue(open_image.called)

    def test_empty_output_environment_falls_back_to_config(self):
        with patch.dict(os.environ, {"M20_VISION_CAPTURE_OUTPUT_DIR": ""}):
            plugin = VisionCapturePlugin({"output_dir": str(self.root)}, self.camera)
        self.assertEqual(self.root, plugin._output_dir)
        with patch.dict(os.environ, {"M20_VISION_CAPTURE_OUTPUT_DIR": "   "}):
            plugin = VisionCapturePlugin({"output_dir": str(self.root)}, self.camera)
        self.assertEqual(self.root, plugin._output_dir)

    def test_missing_environment_and_config_uses_default_directory(self):
        with patch.dict(os.environ, {}, clear=True):
            plugin = VisionCapturePlugin({}, self.camera)
        self.assertEqual(Path("/opt/phanthy-motus/data/vision_capture"), plugin._output_dir)

    def test_existing_target_survives(self):
        photos = self.root / "photos"
        photos.mkdir(parents=True)
        target = photos / "evidence.jpg"
        target.write_bytes(b"original")
        result = self.capture(args={"photo_name": "evidence"})
        self.assertEqual("CAPTURE_FAILED", result["code"])
        self.assertEqual(b"original", target.read_bytes())
        self.assertEqual([target], list(photos.iterdir()))

    def test_empty_and_null_photo_names_generate_filenames(self):
        for name in ("", None):
            with self.subTest(name=name):
                result = self.capture(args={"photo_name": name})
                self.assertTrue(result["ok"], result)
                path = Path(result["file_path"])
                self.assertRegex(path.name, r"^IMG_\d{8}_\d{6}_\d{6}_[0-9a-f]{32}\.jpg$")
                self.assertTrue(path.is_file())

    def test_decoder_accepts_whitespace_only_stderr(self):
        self.decoder_mock.return_value = SimpleNamespace(returncode=0, stderr=b" \r\n")
        validate_jpeg(jpeg())

    def test_unsafe_names_rejected_before_camera_wait(self):
        for name in ("../escape", "a/b", "a\\b", "C:\\escape", "/tmp/escape", "..", "a..b", "NUL", "x.", "a.JPG", "a.jpg", "   ", 12):
            result = self.plugin.dispatch("capture_photo", {"photo_name": name})
            self.assertEqual("CAPTURE_FAILED", result["code"])
        self.assert_empty()

    def test_symlink_directory_and_target_rejected(self):
        outside = Path(self.scratch.name) / "outside"
        outside.mkdir()
        self.root.mkdir()
        try:
            (self.root / "photos").symlink_to(outside, target_is_directory=True)
        except OSError as exc:
            self.skipTest(f"Host cannot create symlinks: {exc}")
        self.assertFalse(self.capture()["ok"])
        self.assertEqual([], list(outside.iterdir()))
        (self.root / "photos").unlink()
        (self.root / "photos").mkdir()
        target = outside / "original.jpg"
        target.write_bytes(b"original")
        (self.root / "photos" / "e.jpg").symlink_to(target)
        self.assertFalse(self.capture(args={"photo_name": "e"})["ok"])
        self.assertEqual(b"original", target.read_bytes())
        self.assertEqual(["e.jpg"], [p.name for p in (self.root / "photos").iterdir()])

    def test_config_parent_traversal_rejected(self):
        self.plugin._output_dir = self.root / ".." / "escape"
        self.assertFalse(self.capture()["ok"])
        self.assertFalse((Path(self.scratch.name) / "escape").exists())

    def test_existing_directories_are_opened_without_mkdir(self):
        self.root.mkdir(parents=True)
        (self.root / "photos").mkdir()
        with patch("vision_capture.os.mkdir", side_effect=AssertionError("mkdir called for existing directory")):
            from vision_capture import atomic_photo
            path = atomic_photo(self.root, "existing.jpg", jpeg())
        self.assertTrue(path.is_file())

    @unittest.skipUnless(os.name == "posix", "POSIX permission bits")
    def test_output_directories_and_photo_are_world_readable(self):
        result = self.capture()
        path = Path(result["file_path"])
        self.assertEqual(0o755, path.parent.stat().st_mode & 0o777)
        self.assertEqual(0o644, path.stat().st_mode & 0o777)

    def test_camera_startup_waits_for_process_assignment_and_fresh_frame(self):
        self.camera._process = None
        hold = threading.Event()
        thread = threading.Thread(target=hold.wait)
        thread.start()
        self.camera._thread = thread
        self.camera._startup_deadline = time.monotonic() + 1
        result = []
        pending = threading.Thread(target=lambda: result.append(self.plugin.dispatch("capture_photo", {})))
        pending.start()
        time.sleep(0.03)
        self.assertTrue(pending.is_alive())
        self.camera._process = Mock()
        self.camera._process.poll.return_value = None
        self.camera._publish(jpeg())
        pending.join(1)
        hold.set()
        thread.join(1)
        self.assertFalse(pending.is_alive())
        self.assertTrue(result[0]["ok"], result)

    def test_disconnect_invalidates_cache_and_reaps_decoder(self):
        process = self.camera._process
        process.wait.side_effect = [subprocess.TimeoutExpired("ffmpeg", 1), 0]
        self.camera._publish(jpeg())
        with patch("camera.subprocess.Popen", return_value=process), patch.object(
                self.camera, "_read_frames", side_effect=TimeoutError("stalled")), patch.object(
                self.camera._stop, "wait", side_effect=lambda _: self.camera._stop.set()):
            self.camera._run()
        self.assertIsNone(self.camera._latest_jpeg)
        self.assertEqual(1, self.camera._stream_generation)
        self.assertEqual("stalled", self.camera._last_error)
        process.kill.assert_called_once()
        self.assertEqual(2, process.wait.call_count)
        process.stdout.close.assert_called_once()
        process.stderr.close.assert_called_once()

    def test_split_markers_and_backlog_publish_only_latest_complete_frame(self):
        old, new = jpeg("blue"), jpeg()
        self.camera._read_frames([old[:1], old[1:-1], old[-1:] + new])
        self.assertEqual(new, self.camera._latest_jpeg[0])
        self.assertEqual(1, self.camera._sequence)
        self.assertEqual("running", self.camera.stream_status()["stream_state"])

    def test_stop_clears_cached_jpeg_reference(self):
        self.camera._publish(jpeg())
        self.assertIsNotNone(self.camera._latest_jpeg)
        self.camera.stop()
        self.assertIsNone(self.camera._latest_jpeg)

    def test_request_cannot_override_output_directory(self):
        for key in ("output_dir", "directory", "file_path"):
            result = self.plugin.dispatch("capture_photo", {key: str(Path(self.scratch.name) / "outside")})
            self.assertEqual("CAPTURE_FAILED", result["code"])
        self.assert_empty()

    @unittest.skipUnless(os.name == "nt", "Windows reparse-point test")
    def test_windows_junction_in_output_ancestors_is_rejected(self):
        outside = Path(self.scratch.name) / "outside"
        outside.mkdir()
        # Junctions do not require the symlink privilege on Windows.
        for link in (self.root, self.root / "photos"):
            self.root.mkdir(exist_ok=True)
            if link == self.root:
                self.root.rmdir()
            with patch("vision_capture.subprocess.run", wraps=self.real_run) as run:
                created = run(["cmd", "/c", "mklink", "/J", str(link), str(outside)],
                              capture_output=True, timeout=5)
            self.assertEqual(0, created.returncode, created.stderr)
            try:
                self.assertFalse(self.capture()["ok"])
                self.assertEqual([], list(outside.iterdir()))
            finally:
                link.rmdir()

    def test_monotonic_time_and_sequence_both_required(self):
        requested = time.monotonic()
        with self.camera._frames:
            self.camera._latest_jpeg = (jpeg(), requested - 1, self.camera._sequence + 1)
        with self.assertRaises(TimeoutError):
            self.camera.capture_frame(requested, 0.02)
        self.assert_empty()

    def test_real_concurrent_requests_get_unique_files(self):
        admitted = threading.Barrier(3)
        original = self.camera.capture_frame
        def wait(*args):
            admitted.wait(timeout=2)
            return original(*args)
        with patch.object(self.camera, "capture_frame", side_effect=wait):
            with ThreadPoolExecutor(2) as workers:
                pending = [workers.submit(self.plugin.dispatch, "capture_photo", {}) for _ in range(2)]
                admitted.wait(timeout=2)
                time.sleep(0.03)
                self.camera._publish(jpeg())
                results = [future.result(timeout=2) for future in pending]
        self.assertTrue(all(result["ok"] for result in results), results)
        self.assertEqual(2, len({r["file_path"] for r in results}))
        self.assertEqual(2, len(list((self.root / "photos").iterdir())))

    def test_stop_and_decoder_exit_wake_pending_capture(self):
        for stop in (True, False):
            self.camera._stop.clear()
            self.camera._process.poll.return_value = None
            with ThreadPoolExecutor(1) as workers:
                pending = workers.submit(self.plugin.dispatch, "capture_photo", {})
                time.sleep(0.03)
                if stop:
                    self.camera.stop()
                else:
                    self.camera._process.poll.return_value = 1
                result = pending.result(timeout=0.2)
            self.assertEqual("CAPTURE_FAILED", result["code"])
            self.assert_empty()

    def test_two_concurrent_captures_same_name_only_one_wins(self):
        gate = threading.Barrier(2)
        def frame(*_):
            gate.wait(timeout=2)
            return jpeg(), time.monotonic(), 1
        with patch.object(self.camera, "capture_frame", side_effect=frame):
            with ThreadPoolExecutor(2) as workers:
                results = list(workers.map(lambda _: self.plugin.dispatch("capture_photo", {"photo_name": "same"}), range(2)))
        self.assertEqual(1, sum(result["ok"] for result in results))
        self.assertEqual("CAPTURE_FAILED", next(r for r in results if not r["ok"])["code"])
        photos = self.root / "photos"
        self.assertEqual(["same.jpg"], [p.name for p in photos.iterdir()])
        validate_jpeg((photos / "same.jpg").read_bytes())

    def test_fsync_and_commit_failure_cleanup(self):
        for operation in ("fsync", "link"):
            with patch(f"vision_capture.os.{operation}", side_effect=OSError("disk failure")):
                self.assertFalse(self.capture()["ok"])
            self.assert_empty()

    def test_timeout_never_returns_old_frame(self):
        self.camera._publish(jpeg())
        result = self.plugin.dispatch("capture_photo", {})
        self.assertEqual("CAPTURE_FAILED", result["code"])
        self.assertIn("timeout", result["message"])
        self.assert_empty()

    def test_not_started_process_exit_and_disconnect(self):
        self.camera._stop.set()
        self.assertFalse(self.plugin.dispatch("capture_photo", {})["ok"])
        self.camera._stop.clear()
        self.camera._process.poll.return_value = 1
        self.assertFalse(self.plugin.dispatch("capture_photo", {})["ok"])
        self.camera._process.poll.return_value = None
        results = []
        worker = threading.Thread(target=lambda: results.append(self.plugin.dispatch("capture_photo", {})))
        worker.start()
        time.sleep(0.03)
        with self.camera._frames:
            self.camera._stream_generation += 1
            self.camera._frames.notify_all()
        worker.join(1)
        self.assertFalse(worker.is_alive())
        self.assertEqual("CAPTURE_FAILED", results[0]["code"])
        self.assert_empty()

    def test_schema_registration_and_packaging(self):
        tool = self.plugin.get_tool()
        self.assertEqual(("vision_capture", "actuator", False), (tool["name"], tool["type"], tool["multiInstance"]))
        schema = tool["inputSchema"]
        self.assertFalse(schema["additionalProperties"])
        self.assertEqual(["photo_name"], schema["x-action-params"]["capture_photo"]["params"])
        self.assertNotIn("record_video", schema["properties"]["action"]["enum"])
        spec = importlib.util.spec_from_file_location("m20_capture_registration", DRIVER / "device.py")
        device = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(device)
        nodes = Mock(is_pro=False, core_bridge=None)
        with patch.object(device, "M20Nodes", return_value=nodes):
            plugins = device.build_plugins({"battery": {"enabled": False}}, "host", Mock())
        capture = next(p for p in plugins if isinstance(p, VisionCapturePlugin))
        self.assertEqual("camera_front", capture.camera.name)
        cameras = [p for p in plugins if isinstance(p, M20CameraPlugin)]
        self.assertEqual(["camera_front"], [p.name for p in cameras])
        self.assertIs(capture.camera, cameras[0])
        capture.dispatch("start", {})
        capture.dispatch("stop", {})
        self.assertTrue(capture.camera._stop.is_set())
        docker = (DRIVER / "Dockerfile").read_text(encoding="utf-8")
        for path in DRIVER.glob("*.py"):
            self.assertIn(path.name, docker)
        self.assertIn("-r /tmp/lynx-m20-requirements.txt", docker)
        self.assertIn("Pillow", (DRIVER / "requirements.txt").read_text())
        import yaml
        manifest = yaml.safe_load((DRIVER / "driver.yaml").read_text(encoding="utf-8"))
        self.assertIn({"name": "vision_capture", "type": "actuator"}, manifest["cards"])
        service = yaml.safe_load((DRIVER / "deploy/service.yml").read_text(encoding="utf-8"))["deep-robotics-lynx-m20"]
        self.assertIn("/opt/phanthy-motus/data:/opt/phanthy-motus/data", service["volumes"])
        self.assertIn("M20_VISION_CAPTURE_OUTPUT_DIR=/opt/phanthy-motus/data/vision_capture", service["environment"])


if __name__ == "__main__":
    unittest.main()
