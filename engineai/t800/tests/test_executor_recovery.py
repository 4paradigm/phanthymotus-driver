from __future__ import annotations

import math
import sys
import threading
import time
import types
import unittest
from collections import deque
from pathlib import Path
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

import main as t800_main
from tests import test_device_contract as contract


class InvalidHandle(RuntimeError):
    pass


class FakeContext:
    def __init__(self) -> None:
        self._ok = True

    def ok(self) -> bool:
        return self._ok

    def shutdown(self) -> None:
        self._ok = False


class FakeSpinExecutor:
    def __init__(self, handler=None) -> None:
        self.handler = handler
        self.wakes = 0
        self.shutdown_called = False
        self._wake_event = threading.Event()
        self.spins = 0

    def wake(self) -> None:
        self.wakes += 1
        self._wake_event.set()

    def spin_once(self, timeout_sec: float = 0.05) -> None:
        self.spins += 1
        if self.handler is not None:
            self.handler(self, timeout_sec)
        else:
            self._wake_event.wait(timeout=timeout_sec)
            self._wake_event.clear()

    def shutdown(self) -> None:
        self.shutdown_called = True


def _make_dual_domain_ros2(robot_exec: FakeSpinExecutor, core_exec: FakeSpinExecutor):
    ros2 = object.__new__(t800_main.DualDomainROS2)
    ros2.ctx_robot = FakeContext()
    ros2.ctx_core = FakeContext()
    ros2.executor_robot = robot_exec
    ros2.executor_core = core_exec
    ros2._threads = []
    ros2._task_lock = threading.Lock()
    ros2._stopping = threading.Event()
    ros2._pending = {"robot": deque(), "core": deque()}
    ros2._threads_by_label = {}
    ros2._executors_by_label = {"robot": robot_exec, "core": core_exec}
    ros2._contexts_by_label = {"robot": ros2.ctx_robot, "core": ros2.ctx_core}
    ros2._recoveries = {"robot": 0, "core": 0}
    return ros2


def _make_rclpy_module():
    mod = types.ModuleType("rclpy")
    mod.ok = lambda context=None: True if context is None else context.ok()
    mod.shutdown = lambda context=None: context.shutdown() if context is not None else None
    return mod


class DualDomainROS2RecoveryTests(unittest.TestCase):
    def setUp(self):
        binding = types.ModuleType("rclpy._rclpy_pybind11")
        binding.InvalidHandle = InvalidHandle
        modules = patch.dict(sys.modules, {binding.__name__: binding})
        modules.start()
        self.addCleanup(modules.stop)

    def test_invalid_handle_is_recognised_by_type_not_message(self):
        check = t800_main.DualDomainROS2._is_invalid_handle
        self.assertTrue(check(InvalidHandle("message changed")))
        self.assertFalse(check(RuntimeError("unexpected Destroyable error")))

    def test_robot_executor_recovers_from_invalid_handle_and_keeps_spinning(self):
        raised = False
        resumed = threading.Event()

        def handler(executor, timeout_sec):
            nonlocal raised
            if not raised:
                raised = True
                raise InvalidHandle("cannot use Destroyable because destruction was requested")
            resumed.set()
            executor._wake_event.wait(timeout=timeout_sec)
            executor._wake_event.clear()

        ros2 = _make_dual_domain_ros2(FakeSpinExecutor(handler), FakeSpinExecutor())
        ros2.start_spin()
        try:
            self.assertTrue(resumed.wait(timeout=2.0))
            self.assertTrue(ros2._threads_by_label["robot"].is_alive())
            self.assertEqual(ros2._recoveries["robot"], 1)
            self.assertEqual(ros2._recoveries["core"], 0)
        finally:
            with patch.dict(sys.modules, {"rclpy": _make_rclpy_module()}):
                ros2.shutdown()

    def test_invalid_handle_after_context_shutdown_exits_without_recovery(self):
        ros2_holder = {}

        def handler(executor, timeout_sec):
            ros2_holder["ros2"].ctx_robot.shutdown()
            raise InvalidHandle("cannot use Destroyable because destruction was requested")

        ros2 = _make_dual_domain_ros2(FakeSpinExecutor(handler), FakeSpinExecutor())
        ros2_holder["ros2"] = ros2
        ros2.start_spin()
        try:
            ros2._threads_by_label["robot"].join(timeout=2.0)
            self.assertFalse(ros2._threads_by_label["robot"].is_alive())
            self.assertEqual(ros2._recoveries["robot"], 0)
        finally:
            with patch.dict(sys.modules, {"rclpy": _make_rclpy_module()}):
                ros2.shutdown()

    def test_non_invalid_handle_exception_stops_executor(self):
        def handler(executor, timeout_sec):
            raise RuntimeError("unexpected fatal executor error")

        ros2 = _make_dual_domain_ros2(FakeSpinExecutor(handler), FakeSpinExecutor())
        ros2.start_spin()
        try:
            ros2._threads_by_label["robot"].join(timeout=2.0)
            self.assertFalse(ros2._threads_by_label["robot"].is_alive())
            self.assertEqual(ros2._recoveries["robot"], 0)
        finally:
            with patch.dict(sys.modules, {"rclpy": _make_rclpy_module()}):
                ros2.shutdown()

    def test_run_on_executor_runs_on_spin_thread_and_wakes(self):
        robot_exec = FakeSpinExecutor()
        ros2 = _make_dual_domain_ros2(robot_exec, FakeSpinExecutor())
        ros2.start_spin()
        try:
            robot_thread = ros2._threads_by_label["robot"]
            seen = {}

            def work():
                seen["thread"] = threading.current_thread()
                return "ok"

            result = ros2.run_on_executor("robot", work, timeout=2.0)
            self.assertEqual(result, "ok")
            self.assertIs(seen["thread"], robot_thread)
            self.assertGreaterEqual(robot_exec.wakes, 1)
        finally:
            with patch.dict(sys.modules, {"rclpy": _make_rclpy_module()}):
                ros2.shutdown()

    def test_run_on_executor_inline_when_not_started_stopped_or_same_thread(self):
        ros2 = _make_dual_domain_ros2(FakeSpinExecutor(), FakeSpinExecutor())
        self.assertEqual(ros2.run_on_executor("robot", lambda: 42), 42)

        ros2.start_spin()
        try:
            def nested():
                return ros2.run_on_executor("robot", lambda: "same")

            self.assertEqual(ros2.run_on_executor("robot", nested), "same")
        finally:
            with patch.dict(sys.modules, {"rclpy": _make_rclpy_module()}):
                ros2.shutdown()

        self.assertEqual(ros2.run_on_executor("robot", lambda: "after"), "after")

    def test_claimed_executor_task_timeout_is_logged_without_replay(self):
        executor = FakeSpinExecutor()
        ros2 = _make_dual_domain_ros2(executor, FakeSpinExecutor())
        release = threading.Event()
        calls = []

        def slow_task():
            calls.append(threading.current_thread())
            release.wait(timeout=2)

        ros2.start_spin()
        try:
            with patch("builtins.print") as log:
                ros2.run_on_executor("robot", slow_task, timeout=.25)
                self.assertIn("still running", str(log.call_args_list))
            self.assertEqual(calls, [ros2._threads_by_label["robot"]])
        finally:
            release.set()
            with patch.dict(sys.modules, {"rclpy": _make_rclpy_module()}):
                ros2.shutdown()

    def test_run_on_executor_timeout_leaves_fn_to_the_spin_thread(self):
        entered = threading.Event()
        release = threading.Event()

        def slow_handler(executor, timeout_sec):
            entered.set()
            release.wait(timeout=2.0)
            executor._wake_event.clear()

        ros2 = _make_dual_domain_ros2(FakeSpinExecutor(slow_handler), FakeSpinExecutor())
        ros2.start_spin()
        try:
            self.assertTrue(entered.wait(timeout=2.0))
            calls = []
            # Not yet claimed: the caller gives up waiting but must not run
            # the teardown itself. The spin thread runs it exactly once.
            with patch("builtins.print") as log:
                result = ros2.run_on_executor(
                    "robot",
                    lambda: calls.append(threading.current_thread()),
                    timeout=0.05,
                )
            self.assertIsNone(result)
            self.assertIn("left queued", str(log.call_args_list))
            self.assertEqual(calls, [])
            release.set()
            deadline = time.monotonic() + 2.0
            while not calls and time.monotonic() < deadline:
                time.sleep(0.01)
            self.assertEqual(calls, [ros2._threads_by_label["robot"]])
        finally:
            release.set()
            with patch.dict(sys.modules, {"rclpy": _make_rclpy_module()}):
                ros2.shutdown()


class TrackingRos(contract.FakeRos):
    def __init__(self) -> None:
        super().__init__()
        self.routed_labels: list[str] = []

    def run_on_executor(self, label: str, fn, timeout: float = 2.0):
        self.routed_labels.append(label)
        return fn()


class DeviceSubscriptionRoutingTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        contract.install_ros_stubs()
        import importlib

        if "device" in sys.modules:
            cls.device = importlib.reload(sys.modules["device"])
        else:
            import device

            cls.device = device

    def _make_spatial(self, tmpdir: Path):
        ros = TrackingRos()
        cfg = {
            "map_save_dir": str(tmpdir / "maps"),
            "db_path": str(tmpdir / "mapping.db"),
            "voxel_size": 0.05,
            "max_points": 10000,
        }
        plugin = self.device.ControlledSpatialPlugin(cfg, "ubuntu", ros)
        return plugin, ros

    def test_cancel_and_stop_mapping_route_destroy_to_robot_executor(self):
        import tempfile

        with tempfile.TemporaryDirectory() as tmp:
            plugin, ros = self._make_spatial(Path(tmp))
            try:
                is_mapping_during_destroy = []
                real_destroy = plugin._node.destroy_subscription

                def tracking_destroy(sub):
                    is_mapping_during_destroy.append(plugin._is_mapping)
                    return real_destroy(sub)

                plugin._node.destroy_subscription = tracking_destroy

                started = plugin.dispatch("start_mapping", {"map_name": "m1"})
                self.assertEqual(started["state"], "mapping")
                cancelled = plugin.dispatch("cancel_mapping", {})
                self.assertEqual(cancelled["state"], "cancelled")
                self.assertEqual(is_mapping_during_destroy, [False])
                self.assertEqual(ros.routed_labels, ["robot"])

                started2 = plugin.dispatch("start_mapping", {"map_name": "m2"})
                self.assertEqual(started2["state"], "mapping")
                stopped = plugin.dispatch("stop_mapping", {})
                self.assertIn("error", stopped)  # no points collected
                self.assertEqual(is_mapping_during_destroy, [False, False])
                self.assertEqual(ros.routed_labels, ["robot", "robot"])
            finally:
                plugin.stop()

    def test_capture_scans_routes_destroy_to_robot_executor(self):
        import tempfile

        with tempfile.TemporaryDirectory() as tmp:
            plugin, ros = self._make_spatial(Path(tmp))
            try:
                cancel = threading.Event()
                cancel.set()
                with self.assertRaises(ValueError):
                    plugin._capture_scans(cancel, 1.0, time.monotonic() + 1.0)
                self.assertEqual(ros.routed_labels, ["robot"])
            finally:
                plugin.stop()

    def test_speaker_stop_routes_destroy_to_core_executor(self):
        ros = TrackingRos()
        plugin = self.device.SpeakerPlugin(contract.CONFIG, "ubuntu", ros)
        sub = plugin._node.create_subscription(object, "/ubuntu/tts", lambda _m: None, None)
        plugin._subscription = sub
        plugin.stop()
        self.assertIsNone(plugin._subscription)
        self.assertEqual(ros.routed_labels, ["core"])
        self.assertEqual(plugin._node.subscriptions, [])

    def test_state_vision_and_spatial_use_isolated_callback_groups(self):
        import tempfile

        interface_msgs = types.ModuleType("interface_protocol.msg")
        for msg_name in ("GamepadKeys", "ImuInfo", "JointCommand", "JointState", "MotionState", "MotorDebug", "PowerInfo"):
            setattr(interface_msgs, msg_name, type(msg_name, (), {}))
        interface_pkg = types.ModuleType("interface_protocol")
        interface_pkg.msg = interface_msgs
        groups_mod = types.ModuleType("rclpy.callback_groups")
        groups_mod.MutuallyExclusiveCallbackGroup = type("FakeCallbackGroup", (), {})

        sensor_msgs = sys.modules["sensor_msgs.msg"]
        created_sensor_attrs = {}
        for msg_name in ("CompressedImage", "Image", "PointCloud2"):
            if not hasattr(sensor_msgs, msg_name):
                created_sensor_attrs[msg_name] = type(msg_name, (), {})
                setattr(sensor_msgs, msg_name, created_sensor_attrs[msg_name])

        try:
            with patch.dict(
                sys.modules,
                {
                    "interface_protocol": interface_pkg,
                    "interface_protocol.msg": interface_msgs,
                    "rclpy.callback_groups": groups_mod,
                },
            ):
                state_plugin = self.device.StatePlugin(contract.CONFIG, "ubuntu", TrackingRos())
                state_plugin.start()
                state_subs = state_plugin._sub_node.subscriptions
                self.assertEqual(len(state_subs), 9)
                self.assertTrue(all(s.callback_group is not None for s in state_subs))
                self.assertEqual(len({id(s.callback_group) for s in state_subs}), 9)

                vision_plugin = self.device.VisionPlugin(contract.CONFIG, "ubuntu", TrackingRos())
                vision_plugin.start()
                vision_subs = vision_plugin._sub_node.subscriptions
                self.assertEqual(len(vision_subs), 5)
                self.assertTrue(all(s.callback_group is not None for s in vision_subs))
                self.assertEqual(len({id(s.callback_group) for s in vision_subs}), 5)

                with tempfile.TemporaryDirectory() as tmp:
                    spatial, _ros = self._make_spatial(Path(tmp))
                    try:
                        started = spatial.dispatch("start_mapping", {"map_name": "iso_test"})
                        self.assertEqual(started["state"], "mapping")
                        self.assertIsNotNone(spatial._odom_sub.callback_group)
                        self.assertIsNotNone(spatial._cloud_sub.callback_group)
                        self.assertNotEqual(
                            id(spatial._odom_sub.callback_group),
                            id(spatial._cloud_sub.callback_group),
                        )

                        # _capture_scans must also allocate an isolated callback group.
                        captured_subs = []
                        real_create = spatial._node.create_subscription

                        def spy_create(*args, **kwargs):
                            sub = real_create(*args, **kwargs)
                            captured_subs.append(sub)
                            return sub

                        spatial._node.create_subscription = spy_create
                        cancel = threading.Event()
                        cancel.set()
                        with self.assertRaises(ValueError):
                            spatial._capture_scans(cancel, 1.0, time.monotonic() + 1.0)
                        self.assertEqual(len(captured_subs), 1)
                        self.assertIsNotNone(captured_subs[0].callback_group)
                        self.assertNotEqual(
                            id(captured_subs[0].callback_group),
                            id(spatial._odom_sub.callback_group),
                        )
                    finally:
                        spatial.stop()
        finally:
            for msg_name in created_sensor_attrs:
                delattr(sensor_msgs, msg_name)

    def test_speaker_start_uses_isolated_callback_group(self):
        groups_mod = types.ModuleType("rclpy.callback_groups")
        groups_mod.MutuallyExclusiveCallbackGroup = type("FakeCallbackGroup", (), {})
        audio_msgs_pkg = types.ModuleType("audio_msgs")
        audio_msgs = types.ModuleType("audio_msgs.msg")
        audio_msgs.AudioChunk = type("AudioChunk", (), {})
        audio_msgs_pkg.msg = audio_msgs

        class _FakeProc:
            def __init__(self):
                self.stdin = types.SimpleNamespace(write=lambda _b: None, flush=lambda: None, close=lambda: None)
                self.returncode = None

            def poll(self):
                return self.returncode

            def terminate(self):
                self.returncode = 0

            def wait(self, timeout=None):
                return 0

        with patch.dict(
            sys.modules,
            {
                "rclpy.callback_groups": groups_mod,
                "audio_msgs": audio_msgs_pkg,
                "audio_msgs.msg": audio_msgs,
            },
        ):
            ros = TrackingRos()
            plugin = self.device.SpeakerPlugin(contract.CONFIG, "ubuntu", ros)
            plugin._check_pulse = lambda: None
            plugin._run_command = lambda _cmd: ""
            plugin._spawn_player = lambda: _FakeProc()
            plugin._play_full_startup_sound = lambda *_args: None
            plugin._acp_notify = lambda *_args: None
            try:
                started = plugin.dispatch("start", {"input_topic": "/ubuntu/tts"})
                self.assertEqual(started["state"], "starting")
                plugin._startup_thread.join(timeout=2.0)
                self.assertIsNotNone(plugin._subscription)
                self.assertIsNotNone(plugin._subscription.callback_group)
            finally:
                plugin.stop()


class RelocalizationFilterTests(unittest.TestCase):
    def test_split_slab_floor_and_ceiling_are_removed_and_match_is_unique(self):
        import numpy as np
        import relocalization as reloc

        rng = np.random.default_rng(42)
        # Asymmetric walls spanning 12m x 9m, z in [-1.6, 2.2] (span 3.8m -> thresh 12%)
        vertices = [(0, 0), (10, 0), (10, 4), (6, 4), (6, 8), (0, 8), (0, 0), (0, 3), (3, 3)]
        wall_xy = np.concatenate([np.linspace(a, b, 90) for a, b in zip(vertices, vertices[1:])])
        wall_z = rng.uniform(-1.4, 2.0, size=len(wall_xy))
        walls = np.column_stack((wall_xy, wall_z))
        # Floor split across -1.5m and -1.6m bins (~9.5% each, ~19% total)
        floor_n = 400
        floor_xy = rng.uniform([0, 0], [10, 8], size=(floor_n, 2))
        floor_z = np.where(np.arange(floor_n) % 2 == 0, -1.52, -1.58)
        floor = np.column_stack((floor_xy, floor_z))
        # Ceiling split across 1.0m and 1.1m bins (~7.5% each, ~15% total)
        ceil_n = 320
        ceil_xy = rng.uniform([0, 0], [10, 8], size=(ceil_n, 2))
        ceil_z = np.where(np.arange(ceil_n) % 2 == 0, 1.02, 1.08)
        ceil = np.column_stack((ceil_xy, ceil_z))

        target = np.vstack((walls, floor, ceil))
        feat = reloc._features(target)
        # Almost all interior floor/ceiling points should be gone; remaining points stay near walls.
        interior = (feat[:, 0] > 1.0) & (feat[:, 0] < 5.0) & (feat[:, 1] > 4.5) & (feat[:, 1] < 7.5)
        self.assertLess(int(interior.sum()), 10)

        angle = 0.6
        c, s = np.cos(angle), np.sin(angle)
        scan = target.copy()
        scan[:, :2] = (scan[:, :2] - np.array([2.0, -1.0])) @ np.array([[c, -s], [s, c]])
        transform, score, overlap = reloc.register(
            target, scan, scan, threading.Event(), time.monotonic() + 10.0
        )
        np.testing.assert_allclose(transform[:2], [2.0, -1.0], atol=0.1)
        self.assertLess(abs(math.remainder(transform[2] - angle, math.tau)), 0.02)
        self.assertGreaterEqual(score, 0.55)
        self.assertGreaterEqual(overlap, 0.70)

    def test_register_distinguishes_cancelled_and_timeout_errors(self):
        import numpy as np
        import relocalization as reloc

        pts = np.column_stack((np.linspace(0, 5, 100), np.sin(np.linspace(0, 5, 100)), np.linspace(-1, 1, 100)))
        cancelled = threading.Event()
        cancelled.set()
        with self.assertRaisesRegex(ValueError, "cancelled"):
            reloc.register(pts, pts, pts, cancelled, time.monotonic() + 10.0)
        with self.assertRaisesRegex(ValueError, "timed out"):
            reloc.register(pts, pts, pts, threading.Event(), time.monotonic() - 1.0)

    def test_register_isolated_subprocess_success_error_and_guards(self):
        import os
        import numpy as np
        import relocalization as reloc

        vertices = [(0, 0), (8, 0), (8, 3), (6, 3), (6, 6), (0, 6), (0, 0), (0, 3), (2, 3), (2, 4)]
        xy = np.concatenate([np.linspace(a, b, 60) for a, b in zip(vertices, vertices[1:])])
        target = np.column_stack((xy, np.linspace(-1.0, 1.0, len(xy))))
        angle = 0.75
        c, s = np.cos(angle), np.sin(angle)
        scan = target.copy()
        scan[:, :2] = (scan[:, :2] - np.array([1.5, -0.8])) @ np.array([[c, -s], [s, c]])

        existing_pp = os.environ.get("PYTHONPATH", "")
        pythonpath = str(ROOT) if not existing_pp else f"{ROOT}{os.pathsep}{existing_pp}"
        with patch.dict(os.environ, {"PYTHONPATH": pythonpath}):
            transform, score, overlap = reloc.register_isolated(
                target,
                scan,
                scan,
                threading.Event(),
                time.monotonic() + 20.0,
                subprocess_min_points=0,
            )
            np.testing.assert_allclose(transform[:2], [1.5, -0.8], atol=0.1)
            self.assertLess(abs(math.remainder(transform[2] - angle, math.tau)), 0.02)
            self.assertGreaterEqual(score, 0.55)
            self.assertGreaterEqual(overlap, 0.70)

            with self.assertRaisesRegex(ValueError, "insufficient"):
                reloc.register_isolated(
                    target[:10],
                    target[:10],
                    target[:10],
                    threading.Event(),
                    time.monotonic() + 10.0,
                    subprocess_min_points=0,
                )

            cancelled = threading.Event()
            cancelled.set()
            with self.assertRaisesRegex(ValueError, "cancelled"):
                reloc.register_isolated(
                    target, scan, scan, cancelled, time.monotonic() + 10.0, subprocess_min_points=0
                )
            with self.assertRaisesRegex(ValueError, "timed out"):
                reloc.register_isolated(
                    target, scan, scan, threading.Event(), time.monotonic() - 1.0, subprocess_min_points=0
                )


if __name__ == "__main__":
    unittest.main()
