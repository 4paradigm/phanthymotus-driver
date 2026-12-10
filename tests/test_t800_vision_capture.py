"""T800 vision_capture contract tests — simulated ROS, no robot required.

Run from the repository root:
    python3 -m pytest tests/test_t800_vision_capture.py -q
"""

from __future__ import annotations

import ast
import importlib.util
import json
from pathlib import Path
import sys
import tempfile
import threading
import time
import types
import unittest
from unittest import mock


ROOT = Path(__file__).resolve().parents[1]
T800 = ROOT / "engineai" / "t800"


class FakeNode:
    def __init__(self, name, context=None):
        self.name = name
        self.context = context
        self.callbacks = {}

    def create_subscription(self, message_type, topic, callback, qos):
        self.callbacks[topic] = callback
        return object()


def load_module():
    stubs = {name: types.ModuleType(name) for name in (
        "rclpy", "rclpy.node", "rclpy.qos", "sensor_msgs", "sensor_msgs.msg")}
    stubs["rclpy.node"].Node = FakeNode
    stubs["rclpy.qos"].qos_profile_sensor_data = object()
    stubs["sensor_msgs.msg"].CompressedImage = object
    spec = importlib.util.spec_from_file_location("t800_vision_capture_test", T800 / "vision_capture.py")
    module = importlib.util.module_from_spec(spec)
    with mock.patch.dict(sys.modules, stubs):
        spec.loader.exec_module(module)
    return module


capture = load_module()
JPEG_LEFT = b"\xff\xd8left\xff\xd9"
JPEG_RIGHT = b"\xff\xd8right\xff\xd9"


def fake_ros2():
    return types.SimpleNamespace(ctx_core="core-ctx", executor_core=mock.Mock())


class Harness(unittest.TestCase):
    def setUp(self):
        self.directory = tempfile.TemporaryDirectory()
        self.ros2 = fake_ros2()
        self.plugin = capture.VisionCapturePlugin(
            {"plugins": {"vision_capture": {"output_dir": self.directory.name}}}, "ubuntu", self.ros2)
        self.plugin.start()

    def tearDown(self):
        self.directory.cleanup()

    def feed(self, side="left", data=None, fmt="jpeg"):
        topic = f"/ubuntu/vision/camera_{side}"
        data = data if data is not None else (JPEG_LEFT if side == "left" else JPEG_RIGHT)
        self.plugin._node.callbacks[topic](types.SimpleNamespace(format=fmt, data=data))

    def publish(self, side="left", fps=20):
        halt = threading.Event()

        def produce():
            while not halt.is_set():
                self.feed(side)
                halt.wait(1 / fps)

        thread = threading.Thread(target=produce, daemon=True)
        thread.start()
        self.addCleanup(thread.join, 2)
        self.addCleanup(halt.set)
        return halt


class ContractTest(Harness):
    def test_node_lives_on_core_domain_and_subscribes_to_republished_topics(self):
        # Never the robot domain, never the raw /manifold/ODIN2 topics.
        self.assertEqual(self.plugin._node.context, "core-ctx")
        self.ros2.executor_core.add_node.assert_called_once_with(self.plugin._node)
        self.assertEqual(set(self.plugin._node.callbacks),
                         {"/ubuntu/vision/camera_left", "/ubuntu/vision/camera_right"})

    def test_start_and_stop_return_bare_lifecycle_state(self):
        self.assertEqual(self.plugin.dispatch("start", {}), {"state": "ready"})
        self.assertEqual(self.plugin.dispatch("stop", {}), {"state": "idle"})

    def test_unknown_action_is_declined_in_the_lifecycle_shape(self):
        result = self.plugin.dispatch("record_video", {})
        self.assertTrue(result["error"].startswith("unknown action"))
        self.assertNotIn("state", result)

    def test_tool_schema(self):
        tool = self.plugin.get_tool()
        self.assertEqual(tool["name"], "vision_capture")
        self.assertEqual(tool["type"], "actuator")
        schema = tool["inputSchema"]
        self.assertEqual(set(schema["properties"]["action"]["enum"]),
                         {"start", "capture_photo", "list_cameras", "info", "stop"})
        self.assertNotIn("record_video", schema["properties"]["action"]["enum"])
        self.assertEqual(schema["properties"]["camera"]["enum"], ["left", "right"])
        self.assertEqual(set(schema["x-action-params"]), set(schema["properties"]["action"]["enum"]))
        # Photo is synchronous: no ACP pending to declare.
        self.assertNotIn("x-completion", schema)
        self.assertEqual(schema["x-resource"], "camera")
        json.dumps(tool)

    def test_photo_writes_exact_bytes_of_a_fresh_frame(self):
        self.publish("left")
        result = self.plugin.dispatch("capture_photo", {})
        self.assertTrue(result["ok"], result)
        path = Path(result["file_path"])
        self.assertEqual(path.parent.name, "photos")
        self.assertEqual(path.suffix, ".jpg")
        self.assertEqual(path.read_bytes(), JPEG_LEFT)
        self.assertEqual(result["camera"], "left")
        self.assertEqual(result["bytes"], len(JPEG_LEFT))

    def test_per_call_camera_override_does_not_change_default(self):
        self.publish("left")
        self.publish("right")
        right = self.plugin.dispatch("capture_photo", {"camera": "right"})
        self.assertTrue(right["ok"], right)
        self.assertEqual(Path(right["file_path"]).read_bytes(), JPEG_RIGHT)
        self.assertEqual(self.plugin._camera, "left")

    def test_config_switches_default_camera(self):
        self.publish("right")
        self.assertTrue(self.plugin.dispatch("config", {"camera": "right"})["ok"])
        result = self.plugin.dispatch("capture_photo", {})
        self.assertEqual(Path(result["file_path"]).read_bytes(), JPEG_RIGHT)
        self.assertEqual(self.plugin.dispatch("config", {"camera": "rear"})["code"], "INVALID_CAMERA")

    def test_cached_frame_before_request_is_not_reused(self):
        # One frame, then silence: a photo must wait for a *new* frame and fail
        # rather than hand back the image that was cached before the call.
        self.feed("left")
        with mock.patch.object(capture, "_FIRST_FRAME_TIMEOUT_S", 0.2):
            result = self.plugin._capture_photo({})
        self.assertFalse(result["ok"])
        self.assertEqual(result["code"], "CAPTURE_FAILED")

    def test_stale_frame_is_rejected(self):
        self.feed("left")
        topic = "/ubuntu/vision/camera_left"
        data, _, seq = self.plugin._streams[topic]["latest"]
        self.plugin._streams[topic]["latest"] = (data, time.monotonic() - 4, seq)
        with self.assertRaises(RuntimeError):
            self.plugin._frame(topic, timeout_s=0)

    def test_invalid_frames_are_ignored(self):
        for data, fmt in [(b"not-a-jpeg", "jpeg"), (b"\xff\xd8truncated", "jpeg"),
                          (JPEG_LEFT, "png")]:
            self.feed("left", data=data, fmt=fmt)
        self.assertIsNone(self.plugin._streams["/ubuntu/vision/camera_left"]["latest"])

    def test_header_stamp_is_not_required(self):
        # Odin2 frames are stamped by another board's clock; freshness uses
        # local receive time, so a message without a usable stamp still counts.
        self.feed("left")
        self.assertIsNotNone(self.plugin._streams["/ubuntu/vision/camera_left"]["latest"])

    def test_failure_leaves_no_file(self):
        with mock.patch.object(capture, "_FIRST_FRAME_TIMEOUT_S", 0.1):
            result = self.plugin.dispatch("capture_photo", {})
        self.assertFalse(result["ok"])
        self.assertEqual(list(Path(self.directory.name).rglob("*.jpg")), [])

    def test_invalid_camera_argument(self):
        result = self.plugin.dispatch("capture_photo", {"camera": "rear"})
        self.assertEqual(result["code"], "CAPTURE_FAILED")

    def test_info_reports_freshness_per_side(self):
        info = self.plugin.dispatch("info", {})
        self.assertFalse(info["ok"])
        self.assertEqual(info["state"], "waiting_for_camera")
        self.feed("left")
        info = self.plugin.dispatch("info", {})
        self.assertTrue(info["ok"])
        sides = {c["camera"]: c["ready"] for c in info["cameras"]}
        self.assertEqual(sides, {"left": True, "right": False})
        json.dumps(info)

    def test_internal_args_are_ignored(self):
        self.publish("left")
        result = self.plugin.dispatch("capture_photo", {"_tool_name": "vision_capture", "_trace_id": "x"})
        self.assertTrue(result["ok"], result)

    def test_rejects_bad_configured_camera(self):
        with self.assertRaises(ValueError):
            capture.VisionCapturePlugin(
                {"plugins": {"vision_capture": {"camera": "rear"}}}, "ubuntu", fake_ros2())


class RepositoryWiringTest(unittest.TestCase):
    """The card must be enabled, listed and shipped, not only implemented."""

    def test_config_enables_card(self):
        import yaml
        config = yaml.safe_load((T800 / "config.yaml").read_text())
        self.assertTrue(config["plugins"]["vision_capture"]["enabled"])

    def test_driver_yaml_lists_card(self):
        self.assertIn("{ name: vision_capture,", (T800 / "driver.yaml").read_text())

    def test_dockerfile_copies_module(self):
        dockerfile = (T800 / "Dockerfile").read_text()
        copy_lines = [line for line in dockerfile.splitlines() if line.startswith("COPY ") and "main.py" in line]
        self.assertTrue(any("vision_capture.py" in line for line in copy_lines), copy_lines)

    def test_bundle_registers_plugin(self):
        source = (T800 / "main.py").read_text()
        ast.parse(source)  # still valid Python after the edit
        self.assertIn("from vision_capture import VisionCapturePlugin", source)
        self.assertIn('plugins.get("vision_capture", {}).get("enabled", False)', source)
        self.assertIn("VisionCapturePlugin(config, namespace, ros2)", source)


if __name__ == "__main__":
    unittest.main()
