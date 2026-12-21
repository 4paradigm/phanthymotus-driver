"""Offline unit & contract tests for AgileX PiPER multi-instance ext_camera card."""
from __future__ import annotations

import builtins
import os
from pathlib import Path
import queue
import sys
import tempfile
import time
import unittest
from unittest.mock import MagicMock, patch

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from agilex.piper import ext_camera as camera
from agilex.piper.ext_camera import (
    DEPTH_ENCODING,
    PiperExtCameraPlugin,
    SharedRealSenseSession,
    _Route,
    _capture_worker,
    _channel_metadata,
    _close_ipc,
    _drain_commands,
    _enumerate_in_child,
    _frame_id,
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
        cmds.put({"a": "infrared", "b": "depth"})
        _drain_commands(cmds, routes)
        self.assertEqual(set(routes), {"a", "b"})
        self.assertEqual(routes["a"].channel, "infrared")
        self.assertEqual(routes["a"].frames, 0)
        self.assertIsNone(routes["a"].last_frame)
        self.assertEqual(routes["b"].channel, "depth")
        cmds.put({})
        _drain_commands(cmds, routes)
        self.assertEqual(routes, {})

    def test_status_reports_exited_worker_and_clears_error_on_recovery(self):
        session = SharedRealSenseSession("piper", "263122075308", domain_id=42)
        session._last_spawn_mono = time.monotonic()  # inside backoff window so no auto-restart yet
        dead_proc = MagicMock()
        dead_proc.is_alive.return_value = False
        session._proc = dead_proc
        session._routes["cam1"] = "rgb"
        session._status_queue = queue.Queue()
        st = session.status_for("cam1")
        self.assertEqual(st["state"], "error")
        self.assertIn("exited", st["error"])

        # Recovery: live worker reports fresh status with error=None
        live_proc = MagicMock()
        live_proc.is_alive.return_value = True
        session._proc = live_proc
        session._status_queue.put(
            {
                "routes": {"cam1": {"channel": "rgb", "frames": 3, "age_s": 0.05, "timeout_error": None}},
                "metadata": {},
                "profiles": {"rgb": {"width": 1280, "height": 720, "fps": 15}},
                "device_name": "Intel RealSense D435",
                "usb_type": "3.2",
                "depth_scale_m": 0.001,
                "error": None,
                "reported_at": time.time(),
            }
        )
        st2 = session.status_for("cam1")
        self.assertEqual(st2["state"], "running")
        self.assertTrue(st2["fresh"])
        self.assertIsNone(st2["error"])
        self.assertEqual(st2["device_name"], "Intel RealSense D435")
        self.assertEqual(st2["usb_type"], "3.2")

    def test_dead_worker_auto_restarts_after_backoff_and_closes_old_ipc(self):
        session = SharedRealSenseSession("piper", "263122075308", domain_id=42)
        dead_proc = MagicMock()
        dead_proc.is_alive.return_value = False
        old_cmds = MagicMock()
        old_sq = MagicMock()
        old_sq.get_nowait.side_effect = queue.Empty
        session._proc = dead_proc
        session._commands = old_cmds
        session._status_queue = old_sq
        session._routes["cam1"] = "rgb"
        session._last_spawn_mono = time.monotonic() - 10.0  # past backoff

        with patch.object(session, "_spawn_locked") as spawn_mock:
            st = session.status_for("cam1")
        spawn_mock.assert_called_once()
        dead_proc.close.assert_called_once()
        old_cmds.cancel_join_thread.assert_called_once()
        old_cmds.close.assert_called_once()
        old_sq.cancel_join_thread.assert_called_once()
        old_sq.close.assert_called_once()
        self.assertEqual(st["state"], "starting")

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
            sq.put({"routes": {"cam1": {"channel": "rgb", "frames": 5, "age_s": 0.05, "timeout_error": None}},
                    "metadata": {}, "profiles": {}, "error": None, "reported_at": time.time()})

        with patch.object(camera, "_capture_once", side_effect=fake_once):
            _capture_worker("piper", "263122075308", {"cam1": "rgb"}, cmds, quit_ev, status_q, domain_id=42)

        self.assertEqual(attempts, ["263122075308", "263122075308"])
        statuses = []
        while not status_q.empty():
            statuses.append(status_q.get_nowait())
        self.assertEqual(statuses[0]["error"], "USB disconnected")
        self.assertIsNone(statuses[-1]["error"])

    def test_get_tools_does_not_block_or_spawn_synchronously_before_start(self):
        called = []
        plugin = PiperExtCameraPlugin(namespace="piper", enumerator=lambda: called.append(1) or [])
        plugin.get_tools()
        self.assertEqual(called, [])
        plugin.stop()

    def test_terminate_process_escalates_on_wedged_worker(self):
        proc = MagicMock()
        proc.is_alive.side_effect = [True, True]
        _terminate_process(proc)
        proc.join.assert_any_call(timeout=3.0)
        proc.terminate.assert_called_once()
        proc.kill.assert_called_once()

    def test_session_ignores_stale_status_after_channel_switch(self):
        session = SharedRealSenseSession("piper", "263122075308")
        fake_proc = MagicMock()
        fake_proc.is_alive.return_value = True
        session._proc = fake_proc
        session._routes["cam1"] = "infrared"
        session._status_queue = queue.Queue()
        session._status_queue.put(
            {
                "routes": {"cam1": {"channel": "rgb", "frames": 50, "age_s": 0.1, "timeout_error": None}},
                "metadata": {},
                "profiles": {"rgb": {"width": 1280, "height": 720, "fps": 15}},
                "error": None,
                "reported_at": time.time(),
            }
        )
        st = session.status_for("cam1")
        self.assertEqual(st["state"], "starting")
        self.assertFalse(st["fresh"])
        self.assertEqual(st["frames_published"], 0)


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
        self.assertEqual(depth["camera_info"][0]["source"], "derived-from-K")
        self.assertEqual(len(depth["camera_info"][0]["K"]), 9)
        for key, value in _channel_metadata("piper", "263122075308", "depth").items():
            self.assertEqual(depth[key], value)
        self.assertEqual(_frame_id("piper", "263122075308", "rgb"), rgb["frame_id"])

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

    def test_unknown_tool_returns_none_without_instance_id(self):
        plugin = PiperExtCameraPlugin(namespace="piper", enumerator=lambda: [])
        self.assertIsNone(plugin.dispatch("info", {"_tool_name": "other_tool"}))

    @unittest.skipIf(sys.platform == "win32", "agilex.piper.runtime requires POSIX fcntl")
    def test_build_plugins_registers_ext_camera_by_default(self):
        from agilex.piper.device import build_plugins

        with tempfile.TemporaryDirectory() as tmp:
            with patch.dict(os.environ, {"PIPER_MOTION_ENABLED": "0"}):
                plugins = build_plugins({"data_dir": tmp, "async_actions": False}, "piper", None)
                try:
                    names = {t["name"] for p in plugins for t in p.get_tools()}
                    self.assertIn("ext_camera", names)
                finally:
                    for p in plugins:
                        p.stop()


if __name__ == "__main__":
    unittest.main()
