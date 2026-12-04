"""Host-side relay preflight tests; no ROS installation or robot required."""

from __future__ import annotations

import contextlib
import io
import sys
import unittest
from types import SimpleNamespace
from unittest.mock import patch

from agibot.A3 import jazzy_relay


class JazzyRelayPreflightTests(unittest.TestCase):
    def test_image_dependencies_are_imported_and_reported(self):
        calls = []
        cv2 = SimpleNamespace(
            __version__="4.test", setNumThreads=lambda count: calls.append(count))
        numpy = SimpleNamespace(__version__="2.test")
        output = io.StringIO()
        with patch.dict(sys.modules, {"cv2": cv2, "numpy": numpy}), \
                contextlib.redirect_stdout(output):
            jazzy_relay._check_image_dependencies()
        self.assertEqual(calls, [1])
        self.assertIn("numpy=2.test opencv=4.test", output.getvalue())

    def test_missing_host_image_dependency_fails_with_actionable_message(self):
        real_import = __import__

        def without_image_packages(name, *args, **kwargs):
            if name in {"cv2", "numpy"}:
                raise ImportError(f"No module named {name}")
            return real_import(name, *args, **kwargs)

        with patch("builtins.__import__", side_effect=without_image_packages):
            with self.assertRaisesRegex(RuntimeError, "container's pip packages"):
                jazzy_relay._check_image_dependencies()

    def test_preview_config_reads_env_and_clamps(self):
        import os
        with patch.dict(os.environ, {
            "A3_RELAY_MAX_DIMENSION": "640",
            "A3_RELAY_JPEG_QUALITY": "150",
            "A3_RELAY_MAX_FPS": "12.5",
        }):
            self.assertEqual(jazzy_relay._preview_config(), {
                "max_dimension": 640, "jpeg_quality": 100, "max_fps": 12.5,
            })

    def test_write_status_writes_heartbeat_and_stream_counters(self):
        import json
        import tempfile
        from pathlib import Path
        with tempfile.TemporaryDirectory() as tmp:
            status_path = Path(tmp) / "status.json"
            ok = jazzy_relay._write_status(
                {"head_left_fisheye"},
                {"head_left_fisheye": 42},
                {"head_left_fisheye": 2},
                preview={"max_dimension": 512, "jpeg_quality": 40, "max_fps": 8.0},
                path=str(status_path),
            )
            self.assertTrue(ok)
            payload = json.loads(status_path.read_text(encoding="utf-8"))
            self.assertEqual(payload["version"], 1)
            self.assertEqual(payload["active_streams"], ["head_left_fisheye"])
            self.assertEqual(payload["preview"]["max_dimension"], 512)
            self.assertEqual(payload["streams"]["head_left_fisheye"], {"emitted": 42, "failures": 2})
            self.assertIsInstance(payload["timestamp"], float)

    def test_record_source_size_updates_on_mode_change_and_skips_unchanged(self):
        import json
        import os
        import tempfile
        from pathlib import Path
        with tempfile.TemporaryDirectory() as tmp:
            sizes_path = Path(tmp) / "source_sizes.json"
            with patch.object(jazzy_relay, "_source_sizes_file", str(sizes_path)), \
                    patch.dict(jazzy_relay._source_sizes, {}, clear=True):
                jazzy_relay._record_source_size("chest_front_d457_rgb", 1280, 800)
                data1 = json.loads(sizes_path.read_text(encoding="utf-8"))
                self.assertEqual(data1["sizes"]["chest_front_d457_rgb"], [1280, 800])
                mtime1 = os.stat(sizes_path).st_mtime_ns

                # Same size -> no redundant file rewrite.
                jazzy_relay._record_source_size("chest_front_d457_rgb", 1280, 800)
                self.assertEqual(os.stat(sizes_path).st_mtime_ns, mtime1)

                # Mode changes to 1280x720 -> immediately persisted.
                jazzy_relay._record_source_size("chest_front_d457_rgb", 1280, 720)
                data2 = json.loads(sizes_path.read_text(encoding="utf-8"))
                self.assertEqual(data2["sizes"]["chest_front_d457_rgb"], [1280, 720])


if __name__ == "__main__":
    unittest.main()
