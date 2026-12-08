"""Host-side relay preflight tests; no ROS installation or robot required."""

from __future__ import annotations

import contextlib
import io
import json
import os
import sys
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

from agibot.A3 import jazzy_relay
from agibot.A3 import preview_pause


class JazzyRelayPreflightTests(unittest.TestCase):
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

    def test_preview_pause_keeps_map_depth_work(self):
        self.assertEqual(jazzy_relay._camera_work("chest_front_d457_depth", True, True), (False, True))
        self.assertEqual(jazzy_relay._camera_work("chest_front_d457_depth", True, False), (False, False))
        self.assertEqual(jazzy_relay._camera_work("chest_front_d457_rgb", True, True), (False, False))
        self.assertEqual(jazzy_relay._camera_work("chest_front_d457_rgb", False, True), (True, False))

    def test_pause_detaches_preview_inputs_and_preserves_map_depth_reader(self):
        depth = "chest_front_d457_depth"
        rgb = "chest_front_d457_rgb"
        inputs = {depth: f"/camera/{depth}", rgb: f"/camera/{rgb}"}
        subscriptions = {}
        detached = []

        def subscribe(key):
            return key, object()

        def unsubscribe(handle):
            detached.append(handle[0])
            return True

        with patch.object(jazzy_relay, "CAMERAS", inputs):
            sync = jazzy_relay._sync_camera_subscriptions
            sync(subscriptions, jazzy_relay._camera_inputs(False, True), subscribe, unsubscribe)
            original_depth = subscriptions[depth]
            sync(subscriptions, jazzy_relay._camera_inputs(True, True), subscribe, unsubscribe)
            self.assertEqual(subscriptions, {depth: original_depth})
            self.assertEqual(detached, [rgb])
            sync(subscriptions, jazzy_relay._camera_inputs(False, True), subscribe, unsubscribe)
            self.assertEqual(set(subscriptions), {depth, rgb})
            self.assertIs(subscriptions[depth], original_depth)
            sync(subscriptions, jazzy_relay._camera_inputs(True, False), subscribe, unsubscribe)
            self.assertEqual(subscriptions, {})

    def test_preview_pause_waits_for_encodes_then_expires_without_renewal(self):
        with tempfile.TemporaryDirectory() as folder, patch.object(preview_pause.time, "monotonic_ns") as clock:
            control = Path(folder) / "active_streams"
            original = "head_left_fisheye\nmap_cloud\n"
            control.write_text(original, encoding="utf-8")
            pause = preview_pause.RecordingPreviewPause(control, "first")
            relay = preview_pause.PreviewPauseRelay(control)
            clock.return_value = 1_000_000_000
            pause.renew()
            token = relay.active_token()
            self.assertEqual(token, "first")
            relay.acknowledge(token, previews_in_flight=1)
            self.assertFalse(pause.ack.exists())
            relay.acknowledge(token, previews_in_flight=0)
            self.assertEqual(pause.ack.read_text(encoding="utf-8").strip(), "first")
            clock.return_value += preview_pause.RENEW_NS
            pause.renew()
            clock.return_value += preview_pause.LEASE_NS - 1
            self.assertEqual(relay.active_token(), "first")
            clock.return_value += 1
            self.assertIsNone(relay.active_token())
            self.assertEqual(control.read_text(encoding="utf-8"), original)

    def test_releasing_an_older_token_preserves_current_pause(self):
        with tempfile.TemporaryDirectory() as folder:
            control = Path(folder) / "active_streams"
            first = preview_pause.RecordingPreviewPause(control, "first")
            current = preview_pause.RecordingPreviewPause(control, "current")
            relay = preview_pause.PreviewPauseRelay(control)
            first.renew()
            current.renew()
            first.release()
            token = relay.active_token()
            self.assertEqual(token, "current")
            relay.acknowledge(token, previews_in_flight=0)
            self.assertEqual(current.ack.read_text(encoding="utf-8").strip(), "current")
            current.release()
            self.assertIsNone(relay.active_token())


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
