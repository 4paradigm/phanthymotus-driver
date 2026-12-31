"""Offline unit & contract tests for AgileX PiPER multi-instance ext_camera card."""
from __future__ import annotations

import builtins
import ctypes
import os
from pathlib import Path
import queue
import sys
import tempfile
import threading
import time
import unittest
from unittest.mock import MagicMock, patch

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from common.camera_contract import optical_frame_id, stream_semantics
from agilex.piper import ext_camera as camera
from agilex.piper.ext_camera import (
    DEPTH_ENCODING,
    PiperExtCameraPlugin,
    SharedRealSenseSession,
    _Route,
    _capture_worker,
    _drain_commands,
    _enumerate_in_child,
    _terminate_process,
    encode_depth,
)


class FakeCameraSession:
    def __init__(self, namespace: str, serial_number: str, ros=None):
        self.namespace = namespace
        self.serial_number = serial_number
        self.routes: dict[str, str] = {}
        self.closed = False

    def is_empty(self) -> bool:
        return not self.routes

    def register(self, instance_id: str, channel: str) -> None:
        self.routes[instance_id] = channel

    def unregister(self, instance_id: str):
        self.routes.pop(instance_id, None)
        return None

    def status_for(self, instance_id: str) -> dict:
        active = instance_id in self.routes
        return {
            "state": "running" if active else "idle",
            "fresh": active,
            "frames_published": 10 if active else 0,
            "width": 1280 if self.routes.get(instance_id) == "rgb" else 640,
            "height": 720 if self.routes.get(instance_id) == "rgb" else 480,
            "fps": 15 if active else 0,
            "last_frame_age_s": 0.05 if active else None,
            "metadata": (
                {"K": [600.0, 0, 320.0, 0, 600.0, 240.0, 0, 0, 1], "D": [0.0] * 5, "distortion_model": "pinhole"}
                if active
                else {}
            ),
            "error": None,
        }

    def close(self) -> None:
        self.routes.clear()
        self.closed = True


class EnumerationAndProcessIsolationTests(unittest.TestCase):
    def test_enumerate_handles_missing_sdk_import_error(self):
        q = queue.Queue()
        with patch.dict(sys.modules, {"pyrealsense2": None}):
            _enumerate_in_child(q)
        payload = q.get_nowait()
        self.assertEqual(payload["devices"], [])
        self.assertIn("unavailable", payload["error"])

    def test_enumerate_handles_shared_library_os_error(self):
        real_import = builtins.__import__

        def failing_import(name, *args, **kwargs):
            if name == "pyrealsense2":
                raise OSError("libusb-1.0.so.0: cannot open shared object file")
            return real_import(name, *args, **kwargs)

        q = queue.Queue()
        with patch.dict(sys.modules, {}, clear=False):
            sys.modules.pop("pyrealsense2", None)
            with patch("builtins.__import__", side_effect=failing_import):
                _enumerate_in_child(q)
        payload = q.get_nowait()
        self.assertEqual(payload["devices"], [])
        self.assertIn("libusb", payload["error"])

    def test_enumerate_deduplicates_and_sorts_serials(self):
        def make_dev(serial, name):
            dev = MagicMock()
            dev.supports.return_value = True
            dev.get_info.side_effect = lambda field: serial if field == "serial" else name
            return dev

        fake_rs = MagicMock()
        fake_rs.camera_info.serial_number = "serial"
        fake_rs.camera_info.name = "name"
        fake_rs.context.return_value.query_devices.return_value = [
            make_dev("200", "D435 B"),
            make_dev("100", "D435 A"),
            make_dev("100", "D435 A dup"),
        ]
        q = queue.Queue()
        with patch.dict(sys.modules, {"pyrealsense2": fake_rs}):
            _enumerate_in_child(q)
        payload = q.get_nowait()
        self.assertIsNone(payload["error"])
        self.assertEqual([d["serial_number"] for d in payload["devices"]], ["100", "200"])

    def test_route_timeout_startup_and_stall(self):
        r = _Route("rgb", requested=10.0)
        self.assertIsNone(r.timeout(19.9))
        self.assertIn("startup timed out", r.timeout(20.0))
        r.last_frame = 20.0
        self.assertIsNone(r.timeout(22.9))
        self.assertIn("stalled", r.timeout(23.0))

    def test_drain_commands_adds_switches_and_removes_routes(self):
        routes = {"a": _Route("rgb", requested=1.0, frames=5, last_frame=2.0)}
        cmds = queue.Queue()
        cmds.put({"a": _Route("infrared", 2, 1), "b": _Route("depth", 2, 2)})
        _drain_commands(cmds, routes)
        self.assertEqual(set(routes), {"a", "b"})
        self.assertEqual(routes["a"].channel, "infrared")
        self.assertEqual(routes["a"].frames, 0)
        self.assertIsNone(routes["a"].last_frame)
        self.assertEqual(routes["b"].channel, "depth")
        cmds.put({})
        _drain_commands(cmds, routes)
        self.assertEqual(routes, {})

    def test_parent_deadlines_and_recovery_without_child_timeout(self):
        session = SharedRealSenseSession("piper", "123")
        session._monitor = MagicMock()
        session.register("cam", "rgb")
        route = session._routes["cam"]
        route.requested = time.monotonic() - camera.STARTUP_SECONDS
        self.assertIn("startup timed out", session.status_for("cam")["error"])
        self.assertIn("startup timed out", session._watchdog(time.monotonic(), route.requested))
        child = session._snapshot()
        child["cam"].last_frame = time.monotonic()
        child["cam"].frames = 7
        report = camera._build_worker_status(child, {"profiles": {"rgb": {"fps": 15}}}, None)
        session._observe(report)
        status = session.status_for("cam")
        self.assertTrue(status["fresh"])
        self.assertIsNotNone(status["last_frame_age_s"])
        self.assertNotIn("age_s", status)
        route.last_frame -= camera.STALE_SECONDS
        self.assertIn("stalled", session.status_for("cam")["error"])
        self.assertIn("stalled", session._watchdog(time.monotonic(), route.requested))
        session.register("cam", "depth")
        session.register("cam", "rgb")
        session._observe(report)
        self.assertEqual(session.status_for("cam")["state"], "starting")
        self.assertEqual(session.status_for("cam")["frames_published"], 0)

    def test_parent_recovers_wedged_and_dead_workers_without_info_poll(self):
        for alive in (True, False):
            with self.subTest(alive=alive):
                session = SharedRealSenseSession("piper", "123", domain_id=42)
                session.RESTART_BACKOFF_S = .01
                ctx = session._ctx = MagicMock()
                old, new = MagicMock(), MagicMock()
                old.is_alive.side_effect = [True, True, True, False] if alive else [False] * 4
                restarted = threading.Event()
                new.start.side_effect = restarted.set
                new.is_alive.side_effect = lambda: not session._stop.is_set()
                ctx.Process.side_effect = [old, new]
                statuses = MagicMock()
                statuses.get.side_effect = queue.Empty
                ctx.Queue.side_effect = [MagicMock(), statuses, MagicMock(), queue.Queue()]
                with patch.object(camera, "STARTUP_SECONDS", 0 if alive else 10):
                    try:
                        session.register("cam", "rgb")
                        self.assertTrue(restarted.wait(2))
                    finally:
                        session.close()
                old.close.assert_called_once()
                if alive:
                    old.kill.assert_called_once()
                statuses.close.assert_called_once()
                self.assertEqual(ctx.Process.call_count, 2)
                for call in ctx.Process.call_args_list:
                    args = call.kwargs["args"]
                    self.assertEqual((args[1], args[2]["cam"].channel, args[-1]), ("123", "rgb", 42))

    def test_no_replacement_while_killed_worker_still_owns_usb(self):
        session = SharedRealSenseSession("piper", "123")
        session.RESTART_BACKOFF_S = 0
        ctx = session._ctx = MagicMock()
        proc = ctx.Process.return_value
        session._routes["cam"] = _Route("rgb", time.monotonic())
        proc.is_alive.side_effect = [False, True, True, True]
        with self.assertRaisesRegex(RuntimeError, "still holds USB"):
            session._run_worker()
        self.assertTrue(all(call.kwargs["timeout"] >= 0 for call in proc.join.call_args_list))
        proc.is_alive.side_effect = None
        proc.is_alive.return_value = True
        session.unregister("cam")
        self.assertFalse(session.is_empty())
        with self.assertRaisesRegex(RuntimeError, "still holds USB"):
            session.register("cam", "depth")
        ctx.Process.assert_called_once()
        proc.is_alive.return_value = False
        self.assertTrue(session.is_empty())
        proc.close.assert_called_once()

    def test_enumeration_timeout_skips_extra_grace_period(self):
        ctx = MagicMock()
        ctx.Queue.return_value.get.side_effect = queue.Empty
        proc = ctx.Process.return_value
        proc.is_alive.side_effect = [True, True, False, False]
        with patch.object(camera.mp, "get_context", return_value=ctx):
            self.assertEqual(camera.enumerate_realsense_devices(), [])
        self.assertEqual(proc.join.call_args_list[0].kwargs["timeout"], 0)
        proc.terminate.assert_called_once()
        ctx.Queue.return_value.close.assert_called_once()

    def test_exact_serial_rejects_missing_and_duplicate_devices(self):
        sdk, context = MagicMock(), MagicMock()
        dev = MagicMock()
        dev.get_info.return_value = "selected"
        for devices in ([], [dev, dev]):
            context.query_devices.return_value = devices
            with self.assertRaisesRegex(RuntimeError, "matching device"):
                camera._select_realsense_by_serial(sdk, context, "selected")

    def test_frameset_fans_out_three_channels_on_core_domain(self):
        for usb, width, height, fps in (("2.1", 640, 480, 6), ("3.2", 1280, 720, 15)):
            with self.subTest(usb=usb):
                sdk, ros, msgs = MagicMock(), MagicMock(), MagicMock()
                sdk.camera_info.serial_number = "serial"
                sdk.camera_info.usb_type_descriptor = "usb"
                sdk.camera_info.name = "name"
                dev = MagicMock()
                dev.get_info.side_effect = {"serial": "123", "usb": usb, "name": "D435"}.__getitem__
                sdk.context.return_value.query_devices.return_value = [dev]
                dev.first_depth_sensor.return_value.get_depth_scale.return_value = .001
                pipeline = sdk.pipeline.return_value
                frame = pipeline.wait_for_frames.return_value
                frame.get_color_frame.return_value.get_data.return_value = np.zeros((height, width, 3), np.uint8)
                frame.get_depth_frame.return_value.get_data.return_value = np.ones((480, 640), np.uint16)
                frame.get_infrared_frame.return_value.get_data.return_value = np.zeros((480, 640), np.uint8)
                msgs.CompressedImage.side_effect = MagicMock
                publishers = {}
                node = ros.create_node.return_value
                node.create_publisher.side_effect = lambda _, topic, qos: publishers.setdefault(topic, MagicMock())
                stop = MagicMock()
                stop.is_set.side_effect = [False, True]
                routes = {ch: _Route(ch, time.monotonic()) for ch in camera.CHANNELS}
                modules = {"pyrealsense2": sdk, "rclpy": ros, "rclpy.qos": MagicMock(), "sensor_msgs.msg": msgs}
                with patch.dict(sys.modules, modules), patch.object(camera, "extract_intrinsics", return_value={}):
                    camera._capture_once("piper", "123", routes, queue.Queue(), stop, queue.Queue(), domain_id=71)
                ros.init.assert_called_once_with(domain_id=71)
                sdk.config.return_value.enable_device.assert_called_once_with("123")
                for call in sdk.config.return_value.enable_stream.call_args_list:
                    self.assertEqual(call.args[-1], fps)
                stamps = set()
                for channel, route in routes.items():
                    self.assertEqual(route.frames, 1)
                    publisher = publishers[f"/piper/ext_camera/{channel}/{channel}"]
                    msg = publisher.publish.call_args.args[0]
                    stamps.add((msg.header.stamp.sec, msg.header.stamp.nanosec))
                    self.assertEqual(msg.header.frame_id, optical_frame_id("piper", "123", channel))
                    self.assertEqual(msg.format, DEPTH_ENCODING if channel == "depth" else "jpeg")
                    if channel == "depth":
                        self.assertTrue(msg.data)
                    else:
                        image = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_UNCHANGED)
                        self.assertEqual(image.shape, (height, width, 3) if channel == "rgb" else (480, 640))
                self.assertEqual(len(stamps), 1)
                pipeline.stop.assert_called_once()
                node.destroy_node.assert_called_once()
                ros.shutdown.assert_called_once()

    def test_capture_worker_reconnects_same_serial_and_clears_error(self):
        attempts = []
        cmds = queue.Queue()
        status_q = queue.Queue(maxsize=10)
        quit_ev = MagicMock()
        quit_ev.is_set.side_effect = [False, False, True]
        quit_ev.wait.return_value = False

        def fake_once(ns, serial, routes, commands, qev, sq, *, domain_id=None, last_state=None):
            attempts.append(serial)
            if len(attempts) == 1:
                raise RuntimeError("USB disconnected")
            routes["cam1"].frames = 5
            routes["cam1"].last_frame = time.monotonic()
            sq.put(camera._build_worker_status(routes, {}, None))

        with patch.object(camera, "_capture_once", side_effect=fake_once):
            _capture_worker("piper", "263122075308", {"cam1": _Route("rgb", time.monotonic())}, cmds, quit_ev, status_q, domain_id=42)

        self.assertEqual(attempts, ["263122075308", "263122075308"])
        statuses = []
        while not status_q.empty():
            statuses.append(status_q.get_nowait())
        self.assertEqual(statuses[0]["error"], "USB disconnected")
        self.assertIsNone(statuses[-1]["error"])
        self.assertEqual(statuses[-1]["routes"]["cam1"]["frames"], 5)
        self.assertIsNotNone(statuses[-1]["routes"]["cam1"]["last_frame"])

    def test_get_tools_does_not_block_or_spawn_synchronously_before_start(self):
        called = []
        plugin = PiperExtCameraPlugin(namespace="piper", enumerator=lambda: called.append(1) or [])
        plugin.get_tools()
        self.assertEqual(called, [])
        plugin.stop()

    def test_terminate_process_escalates_on_wedged_worker(self):
        proc = MagicMock()
        proc.is_alive.side_effect = [True, True, False]
        _terminate_process(proc)
        proc.join.assert_any_call(timeout=3.0)
        proc.terminate.assert_called_once()
        proc.kill.assert_called_once()

    def test_scan_backoff_when_no_camera_is_present(self):
        plugin = PiperExtCameraPlugin()
        plugin._started = True
        plugin._last_enum_mono = time.monotonic() - 35
        with patch.object(plugin, "_trigger_async_enum") as scan:
            for _ in range(20):
                plugin.get_tools()
            scan.assert_not_called()
            plugin._last_enum_mono -= 30
            plugin.get_tools()
            scan.assert_called_once()

    def test_final_stop_does_not_block_other_serial_or_allow_two_owners(self):
        plugin = PiperExtCameraPlugin()
        session = SharedRealSenseSession("piper", "123")
        plugin._sessions["123"] = session
        monitor = session._monitor = MagicMock()
        started, release = threading.Event(), threading.Event()

        def join(timeout):
            started.set()
            release.wait(timeout)
            monitor.is_alive.return_value = False

        monitor.join.side_effect = join
        args = {"instance_id": "cam", "device_path": "realsense://123"}
        plugin.dispatch("start", args)
        thread = threading.Thread(target=plugin.dispatch, args=("stop", args))
        thread.start()
        try:
            self.assertTrue(started.wait(2))
            with self.assertRaisesRegex(RuntimeError, "still stopping"):
                plugin.dispatch("start", args)
            self.assertEqual(plugin.dispatch("info", {"instance_id": "other"})["state"], "idle")
        finally:
            release.set()
            thread.join(3)
        self.assertNotIn("123", plugin._sessions)


class DabaiTests(unittest.TestCase):
    def test_match_usb_siblings_not_video_or_bus_order(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            # Build the resolved sysfs hierarchy without requiring symlink privileges.
            rgb = root / "video9"
            for path, pid in [(rgb, "0557"), (root / "usb1", "0657")]:
                path.mkdir()
                (path / "idVendor").write_text("2bc5")
                (path / "idProduct").write_text(pid)
                (path / "busnum").write_text("1")
                (path / "devnum").write_text("15")
            (rgb / "device").mkdir()
            (rgb / "serial").write_text("W123")
            (rgb / "index").write_text("0")
            self.assertEqual(camera.dabai.devices(root), {"W123": ("/dev/video9", b"2bc5/0657@1/15")})
            other = root / "other"
            other.mkdir()
            (other / "idVendor").write_text("2bc5")
            (other / "idProduct").write_text("0657")
            self.assertEqual(camera.dabai.devices(root), {})

    def test_dabai_routes_and_preview_guard(self):
        plugin = PiperExtCameraPlugin(session_factory=FakeCameraSession)
        args = dict(device_path="dabai://W123")
        try:
            topics = []
            for ch in ("rgb", "depth"):
                info = plugin.dispatch("start", dict(args, instance_id=ch, channel=ch))
                topics.append(info["topic_out"][0]["topic"])
                self.assertEqual(info["frame_id"], optical_frame_id("piper", args["device_path"], ch))
            self.assertEqual(len(plugin._sessions), 1)
            self.assertFalse(info["depth_aligned_to_rgb"])
            with self.assertRaisesRegex(ValueError, "EYE_IN_HAND"):
                plugin.resolve_preview_topics(topics)
            with self.assertRaisesRegex(ValueError, "RGB and depth"):
                plugin.dispatch("start", dict(args, instance_id="ir", channel="infrared"))
            plugin.dispatch("start", dict(instance_id="depth", device_path="dabai://W456", channel="depth"))
            with self.assertRaisesRegex(ValueError, "SOURCE_MISMATCH"):
                plugin.resolve_preview_topics(topics)
        finally:
            plugin.stop()

    def test_reject_mismatched_usb_serial_before_stream_start(self):
        sdk = MagicMock()
        sdk.oniInitialize.return_value = sdk.oniDeviceOpen.return_value = sdk.oniDeviceGetProperty.return_value = 0
        with patch.object(ctypes, "CDLL", return_value=sdk):
            with self.assertRaisesRegex(RuntimeError, "serial mismatch"):
                with camera.dabai.depth_stream(b"test", "W123"):
                    self.fail("opened wrong camera")
        sdk.oniDeviceCreateStream.assert_not_called()
        sdk.oniDeviceClose.assert_called_once()
        sdk.oniShutdown.assert_called_once()

    def test_depth_padding_preserves_mm_and_releases_frame_on_bad_layout(self):
        sdk = MagicMock()
        sdk.oniWaitForAnyStream.return_value = 0
        data = np.full((400, 640), 1234, dtype=np.uint16)
        frame = camera.dabai._Frame(size=data.nbytes, data=data.ctypes.data, width=640, height=400, stride=1280)
        frame.mode[0] = 100

        def read(stream, out):
            ctypes.cast(out, ctypes.POINTER(ctypes.POINTER(type(frame))))[0] = ctypes.pointer(frame)
            return 0

        sdk.oniStreamReadFrame.side_effect = read
        stream = ctypes.c_void_p()
        depth = camera.dabai.read_depth(sdk, stream)
        data.fill(0)
        self.assertEqual(depth.shape, (480, 640))
        self.assertFalse(depth[:40].any() or depth[-40:].any())
        self.assertTrue((depth[40:-40] == 1234).all())
        frame.stride = 640
        with self.assertRaisesRegex(RuntimeError, "layout"):
            camera.dabai.read_depth(sdk, stream)
        self.assertEqual(sdk.oniFrameRelease.call_count, 2)


class PiperExtCameraTests(unittest.TestCase):
    def test_multi_instance_shared_session_and_topics(self):
        devices = [{"path": "realsense://263122075308", "serial_number": "263122075308", "name": "Intel RealSense D435"}]
        sessions: list[FakeCameraSession] = []

        def factory(ns, serial, ros):
            sess = FakeCameraSession(ns, serial, ros)
            sessions.append(sess)
            return sess

        plugin = PiperExtCameraPlugin(
            namespace="piper", enumerator=lambda: list(devices), session_factory=factory, enum_cache_ttl_s=0.0
        )
        card = plugin.get_tools()[0]
        self.assertEqual(card["name"], "ext_camera")
        self.assertEqual(card["type"], "sensor")
        self.assertTrue(card["multiInstance"])

        rgb = plugin.dispatch(
            "start",
            {"_tool_name": "ext_camera", "instance_id": "cam_rgb", "device_path": "realsense://263122075308", "channel": "rgb"},
        )
        depth = plugin.dispatch(
            "start",
            {"_tool_name": "ext_camera", "instance_id": "cam_depth", "device_path": "realsense://263122075308", "channel": "depth"},
        )
        ir = plugin.dispatch(
            "start",
            {"_tool_name": "ext_camera", "instance_id": "cam_ir", "device_path": "realsense://263122075308", "channel": "infrared"},
        )
        self.assertEqual(len(sessions), 1)
        self.assertEqual(rgb["topic_out"][0], {"topic": "/piper/ext_camera/cam_rgb/rgb", "format": "image/jpeg"})
        self.assertEqual(depth["topic_out"][0], {"topic": "/piper/ext_camera/cam_depth/depth", "format": "image/depth-zlib"})
        self.assertEqual(ir["topic_out"][0], {"topic": "/piper/ext_camera/cam_ir/infrared", "format": "image/jpeg"})
        for result, expected in ((rgb, ("bgr8", "color", 0)), (depth, ("16UC1", "mm", 0)),
                                 (ir, ("mono8", "intensity", 1))):
            self.assertEqual((result["encoding"], result["unit"], result["stream_index"]), expected)
            self.assertIn("last_frame_age_s", result)
        self.assertEqual(depth["camera_info"][0]["source"], "derived-from-K")
        self.assertEqual(len(depth["camera_info"][0]["K"]), 9)
        for key, value in stream_semantics("piper", "263122075308", "depth").items():
            self.assertEqual(depth[key], value)
        self.assertEqual(optical_frame_id("piper", "263122075308", "rgb"), rgb["frame_id"])

        # Hyphen/underscore topic collision rejected
        with self.assertRaisesRegex(ValueError, "collides"):
            plugin.dispatch(
                "start",
                {"_tool_name": "ext_camera", "instance_id": "cam-rgb", "device_path": "realsense://263122075308", "channel": "rgb"},
            )

        # Offline serial stays selectable without silently swapping
        devices.clear()
        opts = {item["const"] for item in plugin.get_tools()[0]["configSchema"]["properties"]["device_path"]["oneOf"]}
        self.assertIn("realsense://263122075308", opts)

        plugin.stop()
        self.assertTrue(sessions[0].closed)

    def test_active_config_switch_channel_and_device(self):
        sessions: dict[str, FakeCameraSession] = {}

        def factory(ns, serial, ros):
            sess = FakeCameraSession(ns, serial, ros)
            sessions[serial] = sess
            return sess

        plugin = PiperExtCameraPlugin(namespace="piper", enumerator=lambda: [], session_factory=factory)
        plugin.dispatch(
            "start",
            {"_tool_name": "ext_camera", "instance_id": "cam1", "device_path": "realsense://AAA", "channel": "rgb"},
        )
        self.assertEqual(sessions["AAA"].routes, {"cam1": "rgb"})

        # Channel-only change keeps the same shared session
        res = plugin.dispatch(
            "config",
            {"_tool_name": "ext_camera", "instance_id": "cam1", "channel": "infrared"},
        )
        self.assertEqual(list(sessions), ["AAA"])
        self.assertEqual(sessions["AAA"].routes, {"cam1": "infrared"})
        self.assertEqual(res["topic_out"][0]["topic"], "/piper/ext_camera/cam1/infrared")

        # Device change detaches from AAA and attaches to BBB
        res2 = plugin.dispatch(
            "config",
            {"_tool_name": "ext_camera", "instance_id": "cam1", "device_path": "realsense://BBB", "channel": "depth"},
        )
        self.assertEqual(sessions["AAA"].routes, {})
        self.assertEqual(sessions["BBB"].routes, {"cam1": "depth"})
        self.assertEqual(res2["device_path"], "realsense://BBB")
        plugin.stop()

    def test_depth_wire_format_and_encoding_contract(self):
        self.assertEqual(DEPTH_ENCODING, "16UC1; compressedDepth zlib")
        raw = np.full((480, 640), 600, dtype=np.uint16)
        blob = encode_depth(raw, 0.001)
        self.assertIsInstance(blob, bytes)
        self.assertGreater(len(blob), 0)
        with self.assertRaises(ValueError):
            encode_depth(np.zeros((10, 10), dtype=np.uint16), 0.001)

    def test_supervise_throttles_repeated_worker_error_logs(self):
        session = SharedRealSenseSession("piper", "263122075308")
        session._routes["cam1"] = _Route("depth", requested=0.0)
        attempts = [0]

        def fail_worker():
            attempts[0] += 1
            if attempts[0] >= 13:
                session._stop.set()
            raise RuntimeError("depth startup timed out")

        with patch.object(session, "_run_worker", side_effect=fail_worker), \
             patch.object(session._stop, "wait", return_value=False), \
             patch.object(camera.log, "warning") as warn:
            session._supervise()
        # Logged on 1st failure and 12th repeat only (not 13 times).
        self.assertEqual(warn.call_count, 2)

    def test_unknown_tool_returns_none_without_instance_id(self):
        plugin = PiperExtCameraPlugin(namespace="piper", enumerator=lambda: [])
        self.assertIsNone(plugin.dispatch("info", {"_tool_name": "other_tool"}))

    @unittest.skipIf(sys.platform == "win32", "agilex.piper.runtime requires POSIX fcntl")
    def test_build_plugins_registers_ext_camera_by_default(self):
        from agilex.piper.device import build_plugins

        with tempfile.TemporaryDirectory() as tmp:
            with patch.dict(os.environ, {"PIPER_MOTION_ENABLED": "0"}):
                for ros, expected in (({}, 42), ({"robot_domain_id": 0, "core_domain_id": None}, None),
                                      ({"core_domain_id": "71"}, 71)):
                    self.check_camera_domain(build_plugins(
                        {"data_dir": tmp, "async_actions": False, "ros": ros}, "piper", None), expected)

    def check_camera_domain(self, plugins, expected):
        try:
            plugin = next(p for p in plugins if isinstance(p, PiperExtCameraPlugin))
            self.assertIn("ext_camera", {t["name"] for t in plugin.get_tools()})
            self.assertEqual(plugin._domain_id, expected)
        finally:
            for p in plugins:
                p.stop()


if __name__ == "__main__":
    unittest.main()
