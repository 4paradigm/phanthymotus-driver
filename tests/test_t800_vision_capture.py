"""T800 vision_capture contract tests — simulated ROS, no robot required.

Run from the repository root:
    python3 -m pytest tests/test_t800_vision_capture.py -q
"""

from __future__ import annotations

import ast
import asyncio
import importlib.util
import json
import os
from pathlib import Path
import shutil
import subprocess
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
        self.notifications = []
        self.plugin = capture.VisionCapturePlugin(
            {"plugins": {"vision_capture": {"output_dir": self.directory.name}}}, "ubuntu", self.ros2,
            acp_notify=lambda *args: self.notifications.append(args))
        self.plugin.start()

    def tearDown(self):
        self.plugin.stop()
        self.directory.cleanup()

    def feed(self, side="left", data=None, fmt="jpeg"):
        topic = f"/ubuntu/vision/camera_{side}"
        data = data if data is not None else (JPEG_LEFT if side == "left" else JPEG_RIGHT)
        self.plugin._node.callbacks[topic](types.SimpleNamespace(format=fmt, data=data))

    def publish(self, side="left", fps=20, data=None):
        halt = threading.Event()

        def produce():
            while not halt.is_set():
                self.feed(side, data=data)
                halt.wait(1 / fps)

        thread = threading.Thread(target=produce, daemon=True)
        thread.start()
        self.addCleanup(thread.join, 2)
        self.addCleanup(halt.set)
        return halt

    def wait_last_recording(self, timeout=15):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            record = self.plugin._info().get("last_recording")
            if record and record.get("status") in ("completed", "cancelled", "error"):
                # The ACP notification is posted just after the record is committed.
                while not self.notifications and time.monotonic() < deadline:
                    time.sleep(0.02)
                return record
            time.sleep(0.02)
        self.fail(f"recording did not finish: {self.plugin._info().get('last_recording')!r}")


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
        result = self.plugin.dispatch("teleport", {})
        self.assertTrue(result["error"].startswith("unknown action"))
        self.assertNotIn("state", result)

    def test_tool_schema(self):
        tool = self.plugin.get_tool()
        self.assertEqual(tool["name"], "vision_capture")
        self.assertEqual(tool["type"], "actuator")
        schema = tool["inputSchema"]
        self.assertEqual(set(schema["properties"]["action"]["enum"]),
                         {"start", "capture_photo", "record_video", "stop_recording", "info", "stop"})
        self.assertEqual(schema["x-hooks"]["on_interrupt_recording"]["action"], "stop_recording")
        self.assertEqual(schema["x-action-params"]["stop_recording"]["params"], [])
        self.assertNotIn("configSchema", tool)
        self.assertEqual(schema["properties"]["camera"]["default"], "left")
        self.assertIn("error", self.plugin.dispatch("list_cameras", {}))
        self.assertEqual(schema["properties"]["camera"]["enum"], ["left", "right"])
        self.assertEqual(set(schema["x-action-params"]), set(schema["properties"]["action"]["enum"]))
        # Only the video is asynchronous; the photo returns its file directly.
        self.assertEqual(schema["x-completion"]["actions"], ["record_video"])
        self.assertIs(schema["x-completion"]["background"], True)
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
        self.assertRegex(result["captured_at"], r"\.\d{3}[+-]\d{2}:\d{2}$")

    def test_photo_publish_failure_removes_only_temporary_file(self):
        self.publish()
        with mock.patch.object(capture.os, "replace", side_effect=OSError("rename failed")) as rename:
            result = self.plugin.dispatch("capture_photo", {})
        self.assertEqual(result["code"], "CAPTURE_FAILED")
        tmp, dest = rename.call_args.args
        self.assertEqual(tmp.parent, dest.parent)
        self.assertNotEqual(tmp.suffix, ".jpg")
        self.assertEqual(list(dest.parent.iterdir()), [])

    def test_per_call_camera_override_does_not_change_default(self):
        self.publish("left")
        self.publish("right")
        right = self.plugin.dispatch("capture_photo", {"camera": "right"})
        self.assertTrue(right["ok"], right)
        self.assertEqual(Path(right["file_path"]).read_bytes(), JPEG_RIGHT)
        self.assertEqual(self.plugin.dispatch("info", {})["camera"], "left")

    def test_config_does_not_change_camera(self):
        self.assertIn("error", self.plugin.dispatch("config", {"camera": "right"}))
        self.assertEqual(self.plugin.dispatch("info", {})["camera"], "left")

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

    def test_empty_compressed_image_format_accepts_only_jpeg(self):
        self.feed(data=b"invalid", fmt="")
        self.assertFalse(self.plugin._freshness("left")["ready"])
        self.feed(fmt="")
        self.assertTrue(self.plugin._freshness("left")["ready"])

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
        with mock.patch.object(self.plugin, "_frame") as frame:
            for side in ("rear", "", False, None, 0):
                result = self.plugin.dispatch("capture_photo", {"camera": side})
                self.assertEqual(result["code"], "CAPTURE_FAILED", side)
            frame.assert_not_called()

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

    def test_video_and_photo_both_offer_camera_selection(self):
        actions = self.plugin.get_tool()["inputSchema"]["x-action-params"]
        for action in ("capture_photo", "record_video"):
            self.assertIn("camera", actions[action]["params"])


class VideoContractTest(Harness):
    """Recording logic with the encoder mocked out — no ffmpeg needed."""

    def test_duration_validation_matches_schema(self):
        schema = self.plugin.get_tool()["inputSchema"]["properties"]["duration_s"]
        self.assertEqual((schema["minimum"], schema["maximum"], schema["default"]), (1, 30, 5))
        with mock.patch.object(capture.shutil, "which", return_value="/usr/bin/ffmpeg"):
            for value in (True, 1.5, "2", None, 0, 31):
                self.assertEqual(self.plugin.dispatch("record_video", {"duration_s": value})["code"],
                                 "INVALID_DURATION", value)

    def test_normal_stop_calls_through_agent_core_acp(self):
        # Use a fresh Core module per case so pending tables cannot leak across tests.
        src = os.environ.get("AGENT_CORE_SRC")
        path = (Path(src) if src else ROOT.parent / "phanthymotus/agent-core/src") / "mcp_client.py"
        if not src and not path.is_file():
            self.skipTest("set AGENT_CORE_SRC to a local agent-core/src checkout")

        async def exercise(stop_action, expected):
            spec = importlib.util.spec_from_file_location("t800_test_core", path)
            core = importlib.util.module_from_spec(spec)
            # Only the network and application imports are stubbed, not the ACP scheduler.
            with mock.patch.dict(sys.modules, {k: mock.Mock() for k in
                                              ("aiohttp", "jsonschema", "config", "event_bus")}):
                spec.loader.exec_module(core)
            schema = self.plugin.get_tool()["inputSchema"]
            meta = {"resource": core.parse_resources(schema["x-resource"]),
                    "completion": schema["x-completion"]}

            async def call(action, **params):
                # Same agent, same camera, ordinary calls: no interrupt hook or concurrent flag.
                await asyncio.wait_for(core.await_pending(scoped=True, want=meta["resource"]), 0.5)
                result = self.plugin.dispatch(action, params)
                if result.get("action_id") and core._should_await_completion(meta["completion"], action):
                    core._register_pending(result["action_id"], tool_name="vision_capture", meta=meta,
                                           args={"action": action, **params}, result=result)
                return result

            def encode(active):
                if not active["finish"].wait(3):
                    return {"ok": False, "code": "RECORD_FAILED"}
                if active["cancel"].is_set():
                    return {"ok": False, "code": "RECORD_CANCELLED"}
                return {"ok": True, "stopped_early": True, "file_path": str(active["path"])}

            self.notifications.clear()
            with mock.patch.object(self.plugin, "_encoder_available", return_value=True), \
                    mock.patch.object(self.plugin, "_record_video", side_effect=encode):
                start = await call("record_video", duration_s=30)
                aid = start["action_id"]
                thread = self.plugin._active_recording["thread"]
                self.assertEqual(core.get_pending_actions(), [aid])
                self.assertIsNone(core.pending_result(aid))
                if stop_action == "duplicate":
                    duplicate = await call("record_video", duration_s=30)
                    self.assertEqual(duplicate["code"], "RECORD_IN_PROGRESS")
                    self.assertEqual(core.get_pending_actions(), [aid])
                    stop_action = "stop_recording"
                result = await call(stop_action)
                if stop_action == "stop_recording":
                    self.assertEqual(result["action_id"], aid)
                    self.assertTrue(result["stop_requested"])
                else:
                    self.assertEqual(result, {"state": "idle"})
                thread.join(1)
                self.assertFalse(thread.is_alive())
                self.assertEqual(len(self.notifications), 1)
                completed_id, status, payload, _ = self.notifications[0]
                self.assertEqual((completed_id, status), (aid, expected))
                self.assertTrue(core.mark_action_complete(completed_id, {"status": status, "result": payload}))
                self.assertEqual(core.pending_result(aid)["status"], expected)

        for action, outcome in (("stop_recording", "completed"), ("stop", "cancelled"),
                                ("duplicate", "completed")):
            with self.subTest(action=action):
                try:
                    asyncio.run(exercise(action, outcome))
                finally:
                    self.plugin.stop()

    def test_max_duration_timeout_covers_full_recording_pipeline(self):
        schema = self.plugin.get_tool()["inputSchema"]
        self.assertEqual(schema["properties"]["duration_s"]["maximum"], 30)
        # First frame + recording + write overrun + mux + probe + ACP + slack.
        self.assertEqual(schema["x-completion"]["timeout"], 5 + 30 + 3 + 10 + 5 + 5 + 2)

    def test_completion_budget_rounds_up_longer_finalization(self):
        with mock.patch.object(capture, "_FFMPEG_FINALIZE_TIMEOUT_S", 10.5):
            schema = self.plugin.get_tool()["inputSchema"]
        self.assertEqual(schema["x-completion"]["timeout"], 61)

    def test_slow_writes_cannot_extend_the_recording_deadline(self):
        process = mock.Mock()
        process.poll.return_value = None
        with mock.patch.object(capture.time, "monotonic", side_effect=[32.95, 32.95, 33.0]), \
                mock.patch.object(capture.select, "select", return_value=([], [], [])) as ready:
            with self.assertRaisesRegex(RuntimeError, "ffmpeg input timed out"):
                self.plugin._write_frame(process, JPEG_LEFT, threading.Event(), recording_deadline=33.0)
        self.assertEqual(ready.call_count, 1)
        self.assertAlmostEqual(ready.call_args.args[3], 0.05)

    def test_cap_below_default_clamps_schema_default(self):
        plugin = capture.VisionCapturePlugin(
            {"plugins": {"vision_capture": {"output_dir": self.directory.name, "max_duration_s": 3}}},
            "ubuntu", fake_ros2(), acp_notify=lambda *a: None)
        schema = plugin.get_tool()["inputSchema"]["properties"]["duration_s"]
        self.assertEqual((schema["maximum"], schema["default"]), (3, 3))
        self.assertIn("默认3s", schema["description"])
        self.assertIn("1–3", plugin.get_tool()["description"])
        self.assertIn("默认 3 秒", plugin.get_tool()["inputSchema"]["x-action-params"]["record_video"]["description"])
        self.assertEqual(plugin.get_tool()["inputSchema"]["x-completion"]["timeout"], 33)

    def test_missing_encoder_is_immediate_error_without_action_id(self):
        with mock.patch.object(capture.shutil, "which", return_value=None):
            result = self.plugin.dispatch("record_video", {})
            self.assertFalse(self.plugin.dispatch("info", {})["encoder_available"])
        self.assertEqual(result["code"], "RECORD_FAILED")
        self.assertNotIn("action_id", result)
        self.assertEqual(self.notifications, [])

    def test_invalid_camera_is_rejected_before_starting(self):
        with mock.patch.object(capture.shutil, "which", return_value="/usr/bin/ffmpeg"):
            for side in ("rear", "", False, None, 0):
                result = self.plugin.dispatch("record_video", {"camera": side})
                self.assertEqual(result["code"], "RECORD_FAILED", side)
                self.assertIsNone(self.plugin._active_recording)

    def test_recording_setup_failure_does_not_admit_an_action(self):
        for target, operation, error in ((self.plugin, "_new_path", PermissionError("read-only")),
                                         (threading.Thread, "start", RuntimeError("no threads"))):
            with self.subTest(operation=operation), \
                    mock.patch.object(self.plugin, "_encoder_available", return_value=True), \
                    mock.patch.object(target, operation, side_effect=error):
                result = self.plugin.dispatch("record_video", {})
                self.assertEqual(result["code"], "RECORD_FAILED")
                self.assertNotIn("action_id", result)
                self.assertIsNone(self.plugin._active_recording)
                self.assertEqual(self.notifications, [])

    def test_frame_between_admission_and_worker_survives_encoder_cleanup_timeout(self):
        self.feed()
        with mock.patch.object(self.plugin, "_encoder_available", return_value=True), \
                mock.patch.object(threading.Thread, "start"):
            start = self.plugin.dispatch("record_video", {})
        active = self.plugin._active_recording
        self.addCleanup(setattr, self.plugin, "_active_recording", None)
        self.feed(data=JPEG_RIGHT)
        path = Path(start["file_path"])
        process = mock.Mock()
        process.stdin.closed = False
        process.poll.return_value = None
        process.wait.side_effect = subprocess.TimeoutExpired("ffmpeg", 2)

        def fail_write(*args):
            path.write_bytes(b"partial")
            raise RuntimeError("write failed")

        with mock.patch.object(capture, "_FIRST_FRAME_TIMEOUT_S", 0), \
                mock.patch.object(capture.subprocess, "Popen", return_value=process), \
                mock.patch.object(capture.os, "set_blocking"), \
                mock.patch.object(self.plugin, "_write_frame", side_effect=fail_write) as write, \
                self.assertLogs(capture.log, level="WARNING"):
            self.plugin._record_video_async(active)
        self.assertEqual(write.call_args.args[1], JPEG_RIGHT)
        self.assertEqual(self.notifications[0][2]["message"], "write failed")
        process.stdin.close.assert_called_once()
        self.assertIsNone(active["process"])
        self.assertFalse(path.exists())

    def test_slow_acp_cannot_hold_or_clear_the_next_recording(self):
        entered, resume = threading.Event(), threading.Event()

        def notify(*args):
            self.notifications.append(args)
            entered.set()
            resume.wait(3)

        with mock.patch.object(self.plugin, "_encoder_available", return_value=True), \
                mock.patch.object(self.plugin, "_acp_notify", side_effect=notify):
            first = self.plugin.dispatch("record_video", {})
            worker = self.plugin._active_recording["thread"]
            try:
                self.assertEqual(self.plugin.stop(), {"state": "idle"})
                self.assertTrue(entered.wait(1))
                self.assertTrue(worker.is_alive())
                second = self.plugin.dispatch("record_video", {})
                self.assertTrue(second["ok"], second)
            finally:
                resume.set()
                worker.join(1)
            self.assertFalse(worker.is_alive())
            self.assertEqual(self.notifications[0][:2], (first["action_id"], "cancelled"))
            self.assertEqual(self.plugin._info()["active_recording"]["action_id"], second["action_id"])

    def test_ffmpeg_write_failure_keeps_bounded_stderr(self):
        process = mock.Mock()
        process.poll.return_value = 1

        def spawn(*args, stderr, **kwargs):
            os.write(stderr.fileno(), b"x" * 4096 + b"No space left on device")
            return process

        self.publish()
        with mock.patch.object(self.plugin, "_encoder_available", return_value=True), \
                mock.patch.object(capture.subprocess, "Popen", side_effect=spawn), \
                mock.patch.object(capture.os, "set_blocking"):
            self.plugin.dispatch("record_video", {})
            result = self.wait_last_recording(timeout=2)["result"]
        self.assertEqual(result["code"], "RECORD_FAILED")
        self.assertIn("ffmpeg exited", result["message"])
        self.assertIn("No space left on device", result["message"])
        self.assertLess(len(result["message"]), 2200)

    def test_admission_returns_destination_and_rejects_overlap(self):
        # No frames ever arrive, so the worker waits; the admission response is
        # still immediate and carries the MP4 destination.
        with mock.patch.object(capture.shutil, "which", return_value="/usr/bin/ffmpeg"):
            started = self.plugin.dispatch("record_video", {"duration_s": 2, "camera": "right"})
            self.assertTrue(started["ok"], started)
            self.assertEqual(started["state"], "recording")
            self.assertEqual(started["camera"], "right")
            self.assertEqual(Path(started["file_path"]).parent.name, "videos")
            self.assertEqual(Path(started["file_path"]).suffix, ".mp4")
            self.assertTrue(started["action_id"].startswith("vision_capture_record_video_"))
            json.dumps(self.plugin.dispatch("info", {}))

            duplicate = self.plugin.dispatch("record_video", {})
            self.assertEqual(duplicate["code"], "RECORD_IN_PROGRESS")
            self.assertNotIn("action_id", duplicate)

    def test_stop_recording_when_idle_is_harmless(self):
        end = self.plugin.dispatch("stop_recording", {})
        self.assertTrue(end["ok"])
        self.assertEqual(end["action"], "stop_recording")
        self.assertEqual(end["state"], "idle")
        self.assertFalse(end["stop_requested"])
        self.assertNotIn("action_id", end)
        self.assertEqual(self.notifications, [])

    def test_stop_recording_during_cancellation_is_not_accepted(self):
        cancel = threading.Event()
        cancel.set()
        active = {"cancel": cancel}
        with mock.patch.object(self.plugin, "_active_recording", active):
            end = self.plugin.dispatch("stop_recording", {})
        self.assertFalse(end["ok"])
        self.assertEqual(end["action"], "stop_recording")
        self.assertEqual(end["state"], "stopping")
        self.assertFalse(end["stop_requested"])
        self.assertEqual(end["code"], "RECORD_CANCELLED")
        self.assertEqual(self.notifications, [])

    def test_stop_recording_before_first_frame_is_not_a_successful_video(self):
        with mock.patch.object(self.plugin, "_encoder_available", return_value=True):
            start = self.plugin.dispatch("record_video", {"duration_s": 30})
            end = self.plugin.dispatch("stop_recording", {})
            self.assertEqual(end["action_id"], start["action_id"])
            self.assertEqual(end["state"], "finalizing")
            self.assertEqual(self.wait_last_recording(timeout=2)["status"], "error")
        self.assertFalse(Path(start["file_path"]).exists())
        self.assertEqual(len(self.notifications), 1)

    def test_repeated_finish_keeps_original_action_and_cancel_wins(self):
        def worker(active):
            active["cancel"].wait(2)
            return {"ok": False, "code": "RECORD_CANCELLED"}

        with mock.patch.object(self.plugin, "_encoder_available", return_value=True), \
                mock.patch.object(self.plugin, "_record_video", side_effect=worker):
            start = self.plugin.dispatch("record_video", {"camera": "right", "duration_s": 10})
            for _ in range(2):
                end = self.plugin.dispatch("stop_recording", {})
                self.assertTrue(end["ok"])
                self.assertEqual(end["action"], "stop_recording")
                self.assertEqual(end["state"], "finalizing")
                self.assertTrue(end["stop_requested"])
                self.assertIn("已收到停止录制请求", end["message"])
                self.assertEqual(end["camera"], "right")
                self.assertEqual(end["requested_duration_s"], 10)
                self.assertEqual(end["action_id"], start["action_id"])
                self.assertNotIn("recorded_duration_s", end)
                self.assertNotIn("stopped_early", end)
            self.plugin.stop()
            self.wait_last_recording(timeout=2)
        self.assertEqual(len(self.notifications), 1)
        self.assertEqual(self.notifications[0][:2], (start["action_id"], "cancelled"))

    def test_stop_cancels_waiting_recording_and_posts_one_acp_outcome(self):
        with mock.patch.object(capture.shutil, "which", return_value="/usr/bin/ffmpeg"):
            started = self.plugin.dispatch("record_video", {})
        self.assertEqual(self.plugin.stop()["state"], "idle")
        self.assertIsNone(self.plugin._active_recording)
        record = self.wait_last_recording()
        self.assertEqual(record["status"], "cancelled")
        self.assertEqual(record["result"]["code"], "RECORD_CANCELLED")
        self.assertEqual(len(self.notifications), 1)
        action_id, status, result, tool = self.notifications[0]
        self.assertEqual((action_id, status, tool), (started["action_id"], "cancelled", "vision_capture"))
        self.assertEqual(list(Path(self.directory.name).rglob("*.mp4")), [])

    def test_lifecycle_stop_returns_idle_even_when_worker_is_settling(self):
        active = {"thread": mock.Mock(), "released": mock.Mock(), "cancel": threading.Event(),
                  "finish": threading.Event(), "process": None}
        with mock.patch.object(self.plugin, "_active_recording", active):
            self.assertEqual(self.plugin.dispatch("stop", {}), {"state": "idle"})
            self.assertTrue(active["cancel"].is_set())
            self.assertIs(self.plugin._active_recording, active)

    def test_halt_signals_without_waiting(self):
        with mock.patch.object(capture.shutil, "which", return_value="/usr/bin/ffmpeg"):
            self.plugin.dispatch("record_video", {})
        self.assertEqual(self.plugin.halt()["state"], "stopping")
        self.assertEqual(self.wait_last_recording()["status"], "cancelled")

    def test_no_camera_reports_async_error(self):
        with mock.patch.object(capture.shutil, "which", return_value="/usr/bin/ffmpeg"), \
             mock.patch.object(capture, "_FIRST_FRAME_TIMEOUT_S", 0.2):
            started = self.plugin.dispatch("record_video", {"duration_s": 1})
            self.assertTrue(started["ok"])
            record = self.wait_last_recording(timeout=2)
        self.assertEqual(record["status"], "error")
        self.assertEqual(record["result"]["code"], "RECORD_FAILED")
        self.assertEqual(self.notifications[0][1], "error")

    def test_photo_does_not_post_acp(self):
        self.publish("left")
        self.assertTrue(self.plugin.dispatch("capture_photo", {})["ok"])
        self.assertEqual(self.notifications, [])


def _ffmpeg_dir():
    found = shutil.which("ffmpeg")
    if found and shutil.which("ffprobe"):
        return str(Path(found).parent)
    try:
        import static_ffmpeg.run as static
        ffmpeg, _ = static.get_or_fetch_platform_executables_else_raise()
        return str(Path(ffmpeg).parent)
    except Exception:
        return None


FFMPEG_DIR = _ffmpeg_dir()


@unittest.skipUnless(FFMPEG_DIR, "real encoding needs ffmpeg and ffprobe")
class VideoEncoderTest(Harness):
    """Real ffmpeg/ffprobe encoding of a simulated Odin2 stream."""

    @classmethod
    def setUpClass(cls):
        cls._path = os.environ.get("PATH", "")
        os.environ["PATH"] = FFMPEG_DIR + os.pathsep + cls._path
        cls.jpeg = subprocess.check_output([
            "ffmpeg", "-hide_banner", "-loglevel", "error", "-f", "lavfi",
            "-i", "testsrc=size=320x240:rate=15", "-frames:v", "1",
            "-f", "image2pipe", "-c:v", "mjpeg", "pipe:1"])

    @classmethod
    def tearDownClass(cls):
        os.environ["PATH"] = cls._path

    def probe(self, path, entries):
        return json.loads(subprocess.check_output([
            "ffprobe", "-v", "error", "-count_frames", "-show_entries", entries,
            "-of", "json", path]))

    def test_minimum_fps_and_duration_emit_one_decodable_frame(self):
        self.plugin._fps = 1
        self.publish(data=self.jpeg)
        start = self.plugin.dispatch("record_video", {"duration_s": 1})
        self.assertTrue(start["ok"], start)
        record = self.wait_last_recording()
        self.assertEqual(record["status"], "completed", record)
        probe = self.probe(start["file_path"], "format=duration:stream=nb_read_frames,codec_name")
        self.assertEqual(probe["streams"][0]["codec_name"], "h264")
        self.assertEqual(int(probe["streams"][0]["nb_read_frames"]), 1)
        self.assertAlmostEqual(float(probe["format"]["duration"]), 1.0, delta=0.001)
        self.assertEqual(record["result"]["frames"], 1)

    def test_records_exact_duration_h264_and_posts_completion(self):
        self.publish("left", fps=15, data=self.jpeg)
        started = self.plugin.dispatch("record_video", {"duration_s": 2})
        self.assertTrue(started["ok"], started)
        record = self.wait_last_recording()
        self.assertEqual(record["status"], "completed", record)
        result = record["result"]
        self.assertEqual(result["file_path"], started["file_path"])
        self.assertEqual(result["camera"], "left")
        self.assertEqual(result["recorded_duration_s"], 2)
        probe = self.probe(result["file_path"],
                           "format=duration:stream=codec_name,pix_fmt,nb_read_frames,width,height")
        stream = probe["streams"][0]
        self.assertEqual(stream["codec_name"], "h264")
        self.assertEqual(stream["pix_fmt"], "yuv420p")
        self.assertEqual((stream["width"], stream["height"]), (320, 240))
        self.assertAlmostEqual(float(probe["format"]["duration"]), 2, delta=0.001)
        self.assertEqual(int(stream["nb_read_frames"]), 2 * self.plugin._fps)
        self.assertEqual(len(self.notifications), 1)
        self.assertEqual(self.notifications[0][:2], (started["action_id"], "completed"))
        self.assertEqual(self.notifications[0][2], result)

    def test_early_stop_at_non_divisor_rates(self):
        self.publish(fps=30, data=self.jpeg)
        original = self.plugin._write_frame
        for fps in (3, 7, 11, 13):
            with self.subTest(fps=fps):
                self.plugin._fps = fps
                self.notifications.clear()
                written = 0

                def stop_after_two(*args):
                    nonlocal written
                    original(*args)
                    written += 1
                    if written == 2:
                        self.plugin.dispatch("stop_recording", {})

                with mock.patch.object(self.plugin, "_write_frame", side_effect=stop_after_two):
                    start = self.plugin.dispatch("record_video", {"duration_s": 3})
                    self.assertTrue(start["ok"], start)
                    self.plugin._active_recording["thread"].join(8)
                self.assertEqual(self.notifications[0][:2], (start["action_id"], "completed"))
                result = self.notifications[0][2]
                self.assertTrue(result["stopped_early"])
                self.assertEqual(result["frames"], 2)
                self.assertAlmostEqual(result["recorded_duration_s"], 2 / fps, delta=0.001)
                self.assertRegex(result["captured_at"], r"\.\d{3}[+-]\d{2}:\d{2}$")

    def test_stop_recording_preserves_short_clip_without_padding(self):
        self.publish("right", fps=15, data=self.jpeg)
        start = self.plugin.dispatch("record_video", {"duration_s": 30, "camera": "right"})
        self.assertTrue(start["ok"], start)
        time.sleep(1.4)
        end = self.plugin.dispatch("stop_recording", {})
        self.assertEqual(end["action_id"], start["action_id"])
        record = self.wait_last_recording(timeout=8)
        self.assertEqual(record["status"], "completed", record)
        result = record["result"]
        self.assertTrue(result["stopped_early"])
        self.assertEqual(result["file_path"], start["file_path"])
        probe = self.probe(result["file_path"], "format=duration:stream=nb_read_frames")
        self.assertAlmostEqual(float(probe["format"]["duration"]), 1.4, delta=0.6)
        self.assertEqual(int(probe["streams"][0]["nb_read_frames"]), result["frames"])
        self.assertEqual(len(self.notifications), 1)
        self.assertEqual(self.notifications[0][:2], (start["action_id"], "completed"))

    def test_right_camera_is_recorded(self):
        blue = subprocess.check_output([
            "ffmpeg", "-v", "error", "-f", "lavfi", "-i", "color=c=blue:s=160x120",
            "-frames:v", "1", "-f", "image2pipe", "-c:v", "mjpeg", "pipe:1"])
        self.publish("left", fps=15, data=self.jpeg)
        self.publish("right", fps=15, data=blue)
        self.plugin.dispatch("record_video", {"duration_s": 1, "camera": "right"})
        record = self.wait_last_recording()
        self.assertEqual(record["status"], "completed", record)
        pixels = subprocess.check_output([
            "ffmpeg", "-v", "error", "-i", record["result"]["file_path"], "-vf", "scale=1:1",
            "-pix_fmt", "rgb24", "-f", "rawvideo", "pipe:1"])
        for i in range(0, len(pixels), 3):
            red, green, blue_value = pixels[i:i + 3]
            self.assertLess(red, 30)
            self.assertLess(green, 30)
            self.assertGreater(blue_value, 200)

    def test_slow_source_keeps_requested_duration(self):
        self.publish("left", fps=4, data=self.jpeg)
        self.plugin.dispatch("record_video", {"duration_s": 2})
        record = self.wait_last_recording()
        self.assertEqual(record["status"], "completed", record)
        probe = self.probe(record["result"]["file_path"], "format=duration")
        self.assertAlmostEqual(float(probe["format"]["duration"]), 2, delta=0.001)

    def test_stalled_source_errors_and_leaves_no_file(self):
        halt = self.publish("left", fps=15, data=self.jpeg)
        self.plugin.dispatch("record_video", {"duration_s": 6})
        time.sleep(0.5)
        halt.set()
        record = self.wait_last_recording(timeout=20)
        self.assertEqual(record["status"], "error", record)
        self.assertEqual(list(Path(self.directory.name).rglob("*.mp4")), [])

    def test_cancel_during_encoding_removes_partial_file(self):
        self.publish("left", fps=15, data=self.jpeg)
        self.plugin.dispatch("record_video", {"duration_s": 5})
        deadline = time.monotonic() + 5
        process = None
        while time.monotonic() < deadline and process is None:
            with self.plugin._recording_lock:
                active = self.plugin._active_recording
                process = active.get("process") if active else None
            time.sleep(0.02)
        self.assertIsNotNone(process)
        self.assertEqual(self.plugin.stop()["state"], "idle")
        self.assertEqual(self.wait_last_recording()["status"], "cancelled")
        self.assertIsNotNone(process.poll())
        self.assertEqual(list(Path(self.directory.name).rglob("*.mp4")), [])

    def test_corrupt_frames_fail_and_leave_no_file(self):
        self.publish("left", fps=15, data=b"\xff\xd8corrupt\xff\xd9")
        self.plugin.dispatch("record_video", {"duration_s": 1})
        record = self.wait_last_recording()
        self.assertEqual(record["status"], "error", record)
        self.assertEqual(list(Path(self.directory.name).rglob("*.mp4")), [])


class RepositoryWiringTest(unittest.TestCase):
    """The card must be enabled, listed and shipped, not only implemented."""

    def test_config_enables_card(self):
        import yaml
        config = yaml.safe_load((T800 / "config.yaml").read_text())
        card = config["plugins"]["vision_capture"]
        self.assertTrue(card["enabled"])
        self.assertNotIn("camera", card)
        self.assertTrue(1 <= card["fps"] <= 15)
        self.assertTrue(1 <= card["max_duration_s"] <= 30)

    def test_driver_yaml_lists_card(self):
        self.assertIn("{ name: vision_capture,", (T800 / "driver.yaml").read_text())

    def test_dockerfile_copies_module(self):
        dockerfile = (T800 / "Dockerfile").read_text()
        copy_lines = [line for line in dockerfile.splitlines() if line.startswith("COPY ") and "main.py" in line]
        self.assertTrue(any("vision_capture.py" in line for line in copy_lines), copy_lines)

    def test_dockerfile_installs_and_checks_encoder(self):
        dockerfile = (T800 / "Dockerfile").read_text()
        self.assertIn("install -y --no-install-recommends ffmpeg", dockerfile)
        self.assertIn("-c:v libx264", dockerfile)
        self.assertIn("rm -rf /var/lib/apt/lists/*", dockerfile.split("ffmpeg", 1)[1])

    def test_bundle_registers_plugin(self):
        source = (T800 / "main.py").read_text()
        ast.parse(source)  # still valid Python after the edit
        self.assertIn("from vision_capture import VisionCapturePlugin", source)
        self.assertIn('plugins.get("vision_capture", {}).get("enabled", False)', source)
        self.assertIn("VisionCapturePlugin(config, namespace, ros2)", source)


if __name__ == "__main__":
    unittest.main()
