"""Host-side relay preflight tests; no ROS installation or robot required."""

from __future__ import annotations

import contextlib
import io
import json
import os
import sys
import tempfile
import unittest
import zlib
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

from agibot.A3 import jazzy_relay


class JazzyRelayPreflightTests(unittest.TestCase):
    def test_saturated_worker_serves_the_stream_waiting_longest(self):
        keys = ["a", "b", "c", "d"]
        pending = dict.fromkeys(keys, "frame")
        last_emit = {"a": 3.0, "b": 2.0, "c": 4.0, "d": 1.0}
        pick = lambda active: jazzy_relay._next_due(keys, active, pending, last_emit, 10.0, lambda k: 0.1)
        self.assertEqual(pick(set(keys)), "d")          # last in order, but oldest
        self.assertEqual(pick({"a", "c"}), "a")         # inactive streams are skipped
        pending["a"] = None
        self.assertEqual(pick({"a"}), None)

    def test_spin_step_survives_a_take_on_a_destroyed_subscription(self):
        class InvalidHandle(Exception):
            pass

        def raising(error):
            return SimpleNamespace(spin_once=lambda timeout_sec: (_ for _ in ()).throw(error))

        with contextlib.redirect_stdout(io.StringIO()) as out:
            jazzy_relay._spin_once_tolerant(raising(InvalidHandle("destruction was requested")))
        self.assertIn("destroyed subscription", out.getvalue())
        with self.assertRaises(RuntimeError):
            jazzy_relay._spin_once_tolerant(raising(RuntimeError("other")))

    def test_localization_relay_preserves_vendor_frame_and_timestamp(self):
        msg = SimpleNamespace(
            child_frame_id="base", header=SimpleNamespace(frame_id="map", stamp=SimpleNamespace(sec=17, nanosec=4)),
            pose=SimpleNamespace(pose=SimpleNamespace(
                position=SimpleNamespace(x=2.0, y=3.0, z=0.8),
                orientation=SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0))))
        qos = object()
        calls = {}

        def subscribe(msg_type, topic, callback, profile):
            calls.update(topic=topic, profile=profile)
            callback(msg)

        node = SimpleNamespace(create_subscription=subscribe, destroy_node=lambda: None)
        rclpy = SimpleNamespace(init=lambda: None, create_node=lambda _: node,
                                spin=lambda _: None, try_shutdown=lambda: None)
        with tempfile.TemporaryDirectory() as folder, patch.dict(os.environ), patch.dict(sys.modules, {
                "rclpy": rclpy, "rclpy.qos": SimpleNamespace(qos_profile_sensor_data=qos),
                "nav_msgs.msg": SimpleNamespace(Odometry=object)}):
            path = Path(folder) / "localization.json"
            jazzy_relay._relay_localization("/vendor/dds.xml", "host:11811", path)
            self.assertEqual(calls, {"topic": "/slam/localization/odometry", "profile": qos})
            self.assertEqual(json.loads(path.read_text())[1:], ["map", 17, 4, 2, 3, 0, 0, 0, 1, "base", 0.8])
            self.assertEqual(os.environ["ROS_DOMAIN_ID"], "232")
            self.assertEqual(os.environ["ROS_DISCOVERY_SERVER"], "host:11811")

    def test_depth_relay_outputs_little_endian_and_ignores_row_padding(self):
        try:
            import numpy as np
        except ImportError:
            self.skipTest("numpy not installed")
        msg = SimpleNamespace(
            width=2, height=2, step=6, encoding="16UC1", is_bigendian=True,
            data=bytes.fromhex("00000123 ffff 04560789 ffff"), header=object(),
        )
        with patch.dict(sys.modules, {"sensor_msgs.msg": SimpleNamespace(CompressedImage=SimpleNamespace)}):
            with patch.object(jazzy_relay, "_record_source_size") as record:
                out = jazzy_relay._encode_image(msg, "chest_front_d457_depth")
            record.assert_called_once_with("chest_front_d457_depth", 2, 2)

        depth = np.frombuffer(zlib.decompress(out.data), dtype="<u2").reshape(480, 640)
        np.testing.assert_array_equal(depth[::240, ::320], [[0, 0x123], [0x456, 0x789]])
        self.assertIs(out.header, msg.header)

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


class MapCloudGateTests(unittest.TestCase):
    def test_projection_runs_only_while_spatial_map_is_listed(self):
        with tempfile.TemporaryDirectory() as tmp:
            control = Path(tmp) / "active_streams"
            with patch.object(jazzy_relay, "_control_file", str(control)):
                self.assertFalse(jazzy_relay._map_cloud_active())
                control.write_text("head_color\n", encoding="utf-8")
                self.assertFalse(jazzy_relay._map_cloud_active())
                control.write_text("head_color\nmap_cloud\n", encoding="utf-8")
                self.assertTrue(jazzy_relay._map_cloud_active())


def test_record_profiles_are_clamped_and_expire(tmp_path, monkeypatch):
    path = tmp_path / "hq_request.json"
    monkeypatch.setattr(jazzy_relay, "_hq_file", str(path))
    path.write_text(json.dumps({
        "expires_at": 2000.0,
        "streams": {
            "chest_front_d457_rgb": {"max_dimension": 1280, "quality": 500, "fps": 15},
            "not_a_camera": {"max_dimension": 640},
        },
    }))
    profiles = jazzy_relay._read_profiles(now=1000.0)
    assert profiles == {"chest_front_d457_rgb": {"max_dimension": 1280, "fps": 15.0}}
    assert jazzy_relay._read_profiles(now=3000.0) == {}  # expired


def test_record_profile_defaults_and_bad_files(tmp_path, monkeypatch):
    path = tmp_path / "hq_request.json"
    monkeypatch.setattr(jazzy_relay, "_hq_file", str(path))
    assert jazzy_relay._read_profiles() == {}  # missing file
    path.write_text("{not json")
    assert jazzy_relay._read_profiles() == {}
    path.write_text(json.dumps({"expires_at": None, "streams": {}}))
    assert jazzy_relay._read_profiles() == {}
    assert jazzy_relay._profile_or_default({}, "chest_front_d457_rgb") == {
        "max_dimension": jazzy_relay.DEFAULT_MAX_DIMENSION,
        "quality": jazzy_relay.DEFAULT_QUALITY,
        "fps": jazzy_relay.DEFAULT_FPS,
    }
