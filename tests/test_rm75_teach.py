"""Unit and integration tests for RealMan RM75-6F-V `teach` card and `TrajectoryStore`."""

from __future__ import annotations

import hashlib
import json
import math
import os
from pathlib import Path
import random
import sys
import tempfile
import threading
import time
import unittest
from unittest import mock

ROOT = Path(__file__).resolve().parents[1]
DRIVER = ROOT / "realman" / "rm75_6f_v"
for _p in (str(DRIVER), str(ROOT), str(ROOT / "tests")):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from common.teaching import atomic_json  # noqa: E402
from common.vendor_runtime import DriverBundle  # noqa: E402
import device  # noqa: E402
from hardware import RM75SDKClient, RealManSDKError, preflight_arm  # noqa: E402
from rm75_teach_simulator import SimulatedRM75Robot  # noqa: E402
from teaching import ServoPlayback, TeachPlugin, _post_acp_completion  # noqa: E402
from trajectory import (  # noqa: E402
    SAMPLE_MS,
    TrajectoryRecorder,
    TrajectoryStore,
    analyze_recording,
    check_joints,
)


def _random_hand_drag(rng: random.Random) -> list[list[float]]:
    """Back-and-forth strokes of varied length and pace on every joint."""
    size = [rng.uniform(5.0, 35.0) for _ in range(7)]
    period = [rng.uniform(0.8, 2.5) for _ in range(7)]
    phase = [rng.uniform(0.0, math.tau) for _ in range(7)]
    return [
        [a * math.sin(math.tau * i * 0.05 / p + f) + rng.gauss(0.0, 0.01) for a, p, f in zip(size, period, phase)]
        for i in range(50)
    ]


class _VirtualStream:
    """Drives the real `TeachPlugin._stream_canfd` on a virtual clock and records every frame."""

    def __init__(self, hz: float, start: list[float]):
        self.now = 0.0
        self.frames = [list(start)]
        self.stops: list[str] = []
        self.pause = threading.Event()
        self.pause_at = math.inf
        client = mock.Mock()
        client.command.side_effect = self._command
        with tempfile.TemporaryDirectory() as tmp:
            self.plugin = TeachPlugin(client, {"teach": {"stream_hz": hz, "data_dir": tmp}}, enabled=True)
        self.plugin._preflight = lambda **_: {}
        self.plugin._read_joints = lambda limits=None: list(self.frames[-1])

    def _command(self, method, *args):
        if method != "rm_movej_canfd":
            self.stops.append(method)
            return
        self.frames.append(list(args[0]))
        if len(self.frames) >= self.pause_at:
            self.pause.set()

    def _wait(self, delay):
        self.now += delay
        return False

    def run(self, playback, pause_after: float = math.inf) -> str:
        self.pause.clear()
        self.pause_at = len(self.frames) + pause_after
        cancel = mock.Mock(is_set=lambda: False, wait=self._wait)
        with mock.patch("teaching.time.monotonic", side_effect=lambda: self.now):
            outcome = self.plugin._stream_canfd({"cancel": cancel, "pause": self.pause}, playback)
        self.frames.append(self.frames[-1])  # at rest
        return outcome


def _peak_frame_ratios(frames, hz, playback) -> tuple[float, float]:
    """Peak frame-to-frame joint speed and acceleration relative to the limits."""
    speed = max(
        abs(b - a) * hz / limit
        for prev, cur in zip(frames, frames[1:])
        for a, b, limit in zip(prev, cur, playback.max_speed_deg_s)
    )
    accel = max(
        abs(c - 2 * b + a) * hz * hz / limit
        for first, mid, last in zip(frames, frames[1:], frames[2:])
        for a, b, c, limit in zip(first, mid, last, playback.max_accel_deg_s2)
    )
    return speed, accel


class RM75TeachManifestContractTests(unittest.TestCase):
    def test_build_plugins_registers_teach_when_enabled(self):
        with tempfile.TemporaryDirectory() as tmp, mock.patch.dict("os.environ", {"RM75_TEACH_ENABLED": "1"}):
            plugins = device.build_plugins(
                {"teach": {"data_dir": tmp}},
                "rm75",
                None,
            )
            bundle = DriverBundle(plugins)
            names = [t["name"] for t in bundle.get_all_tools()]
            self.assertIn("teach", names)
            teach_plugin = next(p for p in plugins if isinstance(p, TeachPlugin))
            self.assertIs(teach_plugin.client._client, plugins[0])
            self.assertFalse(hasattr(teach_plugin.client, "ensure_connected"))

    def test_teach_is_always_registered_and_disabled_unless_deployment_opts_in(self):
        def build_bundle(env, *, existing_dir: bool = True):
            with tempfile.TemporaryDirectory() as tmp:
                data_dir = tmp if existing_dir else str(Path(tmp) / "uncreated")
                with mock.patch.dict("os.environ", {"RM_MOTION_ENABLED": "1", **env}):
                    if not env:
                        os.environ.pop("RM75_TEACH_ENABLED", None)
                    plugins = device.build_plugins({"teach": {"data_dir": data_dir}}, "rm75", None)
                    bundle = DriverBundle(plugins)
                    teach_plugin = next(p for p in plugins if isinstance(p, TeachPlugin))
                    return [t["name"] for t in bundle.get_all_tools()], teach_plugin

        # Default (unset), explicit 0, and invalid value all register the card to match driver.yaml
        # while keeping motion/mutating actions locked with an actionable RM75_TEACH_ENABLED=1 error.
        for env in ({}, {"RM75_TEACH_ENABLED": "0"}, {"RM75_TEACH_ENABLED": "yes"}):
            with self.subTest(env=env):
                names, plugin = build_bundle(env, existing_dir=False)
                self.assertIn("teach", names)
                self.assertIn("joint_control", names)
                self.assertIn("gripper", names)
                self.assertFalse(plugin.enabled)
                self.assertEqual({"state": "idle", "teach_enabled": False}, plugin.dispatch("start", {}))
                info = plugin.dispatch("info", {})
                self.assertEqual("disabled", info["state"])
                self.assertEqual("idle", info["stop_state"])
                self.assertFalse(info["teach_enabled"])
                self.assertFalse(info["motion_enabled"])
                self.assertEqual({"trajectories": []}, plugin.dispatch("list_trajectories", {}))
                for action, args in (
                    ("start_trajectory", {"name": "a", "confirm_motion": True}),
                    ("stop_trajectory", {"confirm_motion": True}),
                    ("play", {"name": "a", "confirm_motion": True}),
                    ("pause", {"confirm_motion": True}),
                    ("resume", {"confirm_motion": True}),
                    ("delete_trajectory", {"name": "a", "confirm_motion": True}),
                ):
                    with self.assertRaisesRegex(PermissionError, "RM75_TEACH_ENABLED=1"):
                        plugin.dispatch(action, args)

                # Interrupt fan-out hook (`stop_motion`) stays a safe non-invasive no-op when disabled.
                done = threading.Event()
                completed = {}

                def record_notify(aid, status, result):
                    completed["status"] = status
                    completed["result"] = result
                    done.set()
                    return "accepted", None

                plugin._notify = record_notify
                resp = plugin.dispatch("stop_motion", {})
                self.assertEqual("running", resp["state"])
                plugin.response_sent(resp["action_id"])
                self.assertTrue(done.wait(3.0))
                self.assertEqual("completed", completed["status"])
                self.assertEqual("teach_disabled", completed["result"]["reason"])
                self.assertTrue(completed["result"]["already_idle"])

        names_on, plugin_on = build_bundle({"RM75_TEACH_ENABLED": "1"})
        self.assertIn("teach", names_on)
        self.assertTrue(plugin_on.enabled)
        self.assertTrue(plugin_on.dispatch("info", {})["teach_enabled"])

        # Stock deployment (RM75_TEACH_ENABLED=0) serves the exact card set declared in driver.yaml.
        import re

        declared = set(
            re.findall(r"-\s*\{\s*name:\s*([a-z0-9_]+)", (DRIVER / "driver.yaml").read_text(encoding="utf-8"))
        )
        ros2 = type("ROS2", (), {"executor_core": object()})()

        class FakeCam:
            def __init__(self, *_a, **_kw):
                pass

            def get_tools(self):
                return [{"name": "ext_camera", "type": "sensor"}]

        class FakeCap:
            def __init__(self, *_a, **_kw):
                pass

            def get_tools(self):
                return [{"name": "vision_capture", "type": "actuator"}]

        with mock.patch.dict("os.environ", {"RM75_TEACH_ENABLED": "0"}), mock.patch.dict(
            "sys.modules",
            {
                "camera": type("M", (), {"ExtCameraPlugin": FakeCam})(),
                "vision_capture": type("M", (), {"VisionCapturePlugin": FakeCap})(),
            },
        ):
            stock_plugins = device.build_plugins(
                {"ext_camera": {"enabled": True}, "vision_capture": {"enabled": True}},
                "rm75",
                ros2,
            )
            served = {t["name"] for t in DriverBundle(stock_plugins).get_all_tools()}
        self.assertEqual(declared, served)

    def test_data_dir_comes_from_config_and_ignores_host_mount_env_var(self):
        with tempfile.TemporaryDirectory() as cfg_dir, tempfile.TemporaryDirectory() as host_dir, mock.patch.dict(
            "os.environ", {"RM75_TEACH_DATA_DIR": host_dir}
        ):
            plugin = TeachPlugin(mock.Mock(), {"teach": {"data_dir": cfg_dir}}, enabled=True)
            self.assertEqual(Path(cfg_dir).resolve(), plugin.store.root)

    def test_teach_plugin_defaults_to_disabled_fail_closed(self):
        with tempfile.TemporaryDirectory() as tmp:
            client = mock.Mock()
            plugin = TeachPlugin(client, {"teach": {"data_dir": tmp}})
            self.assertFalse(plugin.enabled)
            self.assertEqual({"state": "idle", "teach_enabled": False}, plugin.dispatch("start", {}))
            with self.assertRaisesRegex(PermissionError, "RM75_TEACH_ENABLED"):
                plugin.dispatch("start_trajectory", {"name": "blocked", "confirm_motion": True})
            client.command.assert_not_called()

    def test_preflight_arm_fails_closed_on_malformed_err_payload(self):
        base_state = {
            "joint_err_code": [0] * 7,
            "joint_en_flag": [1] * 7,
            "err": {"err": [0]},
        }
        client = mock.Mock()
        client.call.return_value = base_state
        self.assertEqual(base_state, preflight_arm(client))

        for bad_state in (
            None,
            [],
            {**base_state, "err": None},
            {**base_state, "err": 1},
            {**base_state, "err": "controller_fault"},
            {**base_state, "err": [1]},
            {**base_state, "err": {"err": None}},
            {**base_state, "err": {"err": 1}},
        ):
            with self.subTest(bad_state=bad_state):
                client.call.return_value = bad_state
                with self.assertRaises(RuntimeError):
                    preflight_arm(client)

    def test_approach_speed_never_exceeds_the_driver_safety_cap(self):
        def percents(safety, teach):
            with tempfile.TemporaryDirectory() as tmp:
                plugin = TeachPlugin(
                    mock.Mock(),
                    {"safety": {"max_speed_percent": safety}, "teach": {"max_approach_speed_percent": teach, "data_dir": tmp}},
                    enabled=True,
                )
                return [plugin._approach_speed_percent(tier) for tier in ("slow", "normal", "fast")]

        self.assertEqual([5, 8, 10], percents(10, 30))
        self.assertEqual([2, 3, 4], percents(10, 4))

    def test_sdk_client_invalidates_dead_handle_on_minus_one_and_reconnects(self):
        client = RM75SDKClient({"arm_ip": "192.168.1.18", "tcp_port": 8080})
        client.enabled = True
        first_robot = mock.Mock()
        first_robot.rm_get_joint_degree.return_value = (-1, [0.0] * 7)
        client._robot = first_robot
        client._handle = mock.Mock(id=1)

        with self.assertRaisesRegex(RuntimeError, "SDK code -1"):
            client.call("rm_get_joint_degree")
        self.assertFalse(client.connected)
        self.assertEqual("disconnected", client.status()["state"])
        self.assertTrue(client.status()["communication_lost"])
        first_robot.rm_delete_robot_arm.assert_called_once_with()

        second_robot = mock.Mock()
        second_robot.rm_create_robot_arm.return_value = mock.Mock(id=2)
        second_robot.rm_get_joint_degree.return_value = (0, [1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0])
        fake_mod = mock.Mock(
            RoboticArm=mock.Mock(return_value=second_robot),
            rm_event_callback_ptr=lambda fn: fn,
            rm_thread_mode_e=mock.Mock(RM_TRIPLE_MODE_E=2),
        )
        with mock.patch("hardware.SDK_LIBRARY_PATH") as fake_lib, mock.patch.dict(
            "sys.modules", {"Robotic_Arm.rm_robot_interface": fake_mod}
        ):
            fake_lib.is_file.return_value = True
            joints = client.call("rm_get_joint_degree")
        self.assertEqual([1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0], joints)
        self.assertTrue(client.connected)
        self.assertEqual("connected", client.status()["state"])
        self.assertFalse(client.status()["communication_lost"])
        self.assertIsNone(client.status()["last_connection_error"])

    def test_sdk_error_classification_matches_realman_api2(self):
        err_timeout = RealManSDKError("rm_start_drag_teach", -2)
        self.assertTrue(err_timeout.transport_error)
        self.assertTrue(err_timeout.ambiguous)
        self.assertIn("timeout", str(err_timeout))

        err_reject = RealManSDKError("rm_start_drag_teach", 1)
        self.assertFalse(err_reject.transport_error)
        self.assertFalse(err_reject.ambiguous)

        err_device = RealManSDKError("rm_movej", -4)
        self.assertFalse(err_device.ambiguous)
        self.assertIn("arrival device", str(err_device))

        err_gen = RealManSDKError("rm_movel_offset", -7)
        self.assertFalse(err_gen.ambiguous)
        self.assertIn("unsupported", str(err_gen))


class RM75TrajectoryStoreTests(unittest.TestCase):
    def test_fast_drag_is_kept_and_joint_jumps_are_rejected(self):
        # J6 peak from a real RM75 hand drag: above the 600 deg/s^2 limit, slowed down on playback.
        rows = [[0.0] * 5 + [v, 0.0] for v in (0.0, 0.0, 1.919125, 3.83825, 3.83825)]
        self.assertAlmostEqual(analyze_recording(rows)["max_accel_deg_s2"], 767.65)
        self.assertTrue(ServoPlayback("fast", rows, 1.0).rate_clamped)
        self.assertFalse(ServoPlayback("slow", rows, 0.5).rate_clamped)

        # 44.23 deg in 50 ms cannot be a real J1 motion.
        with self.assertRaisesRegex(ValueError, "joint1 velocity"):
            analyze_recording([[0.0] * 7, [44.23] + [0.0] * 6])

    def test_streamed_frames_respect_joint_limits_through_pause_and_resume(self):
        rng = random.Random(75)
        for case in range(24):
            points = _random_hand_drag(rng)
            speed, hz = rng.choice((0.25, 0.5, 1.0, 1.5, 2.0)), rng.choice((10.0, 30.0, 50.0))
            playback = ServoPlayback("take", points, speed)
            ticks = int(playback.profile.duration_s * hz)
            with self.subTest(case=case, speed=speed, hz=hz):
                stream = _VirtualStream(hz, points[0])
                paused = stream.run(playback, pause_after=rng.randrange(1, max(2, ticks - int(hz))))
                self.assertEqual("paused", paused)
                playback.profile = playback.plan_from_here()
                self.assertEqual("finished", stream.run(playback))

                self.assertEqual([], stream.stops)
                for got, want in zip(stream.frames[-1], points[-1]):
                    self.assertAlmostEqual(want, got, places=6)
                speed_ratio, accel_ratio = _peak_frame_ratios(stream.frames, hz, playback)
                self.assertLessEqual(speed_ratio, 1.0 + 1e-6)
                self.assertLessEqual(accel_ratio, 1.0 + 1e-6)

    def _stream_with_reads(self, read_s):
        """Stream a take while each joint read costs `read_s(n)` seconds; return stream and frame index per read."""
        points = _random_hand_drag(random.Random(3))
        playback = ServoPlayback("take", points, 1.0)
        stream = _VirtualStream(30.0, points[0])
        reads, checks = [], []

        def read(limits=None):
            reads.append(len(stream.frames))
            stream.now += read_s(len(reads))
            return list(stream.frames[-1])

        def preflight(**_):
            checks.append(len(stream.frames))
            stream.now += 0.008
            return {}

        stream.plugin._read_joints = read
        stream.plugin._preflight = preflight
        return stream, playback, reads, checks

    def test_feedback_reads_do_not_crowd_the_frame_stream(self):
        stream, playback, reads, checks = self._stream_with_reads(lambda n: 0.008)
        self.assertEqual("finished", stream.run(playback))
        self.assertGreater(len(checks), 2)
        self.assertGreaterEqual(min(b - a for a, b in zip(reads, reads[1:])), 4)
        self.assertLessEqual(max(b - a for a, b in zip(reads, reads[1:])), 7)
        self.assertFalse(set(reads) & set(checks))

    def test_stream_survives_the_measured_read_stall_but_stops_on_a_longer_one(self):
        stream, playback, _, _ = self._stream_with_reads(lambda n: 0.294 if n == 5 else 0.008)
        self.assertEqual("finished", stream.run(playback))
        self.assertEqual([], stream.stops)
        speed_ratio, accel_ratio = _peak_frame_ratios(stream.frames, 30.0, playback)
        self.assertLessEqual(max(speed_ratio, accel_ratio), 1.0 + 1e-6)

        stream, playback, _, _ = self._stream_with_reads(lambda n: 0.5 if n == 5 else 0.008)
        with self.assertRaisesRegex(RuntimeError, "stream stalled"):
            stream.run(playback)
        self.assertEqual(["rm_set_arm_slow_stop"], stream.stops)

    def test_playback_path_stays_close_to_the_recording(self):
        points = _random_hand_drag(random.Random(6))
        path = ServoPlayback("take", points, 1.0).path
        self.assertEqual(points[0], path.position(0.0))
        self.assertEqual(points[-1], path.position(path.duration_s))
        for i in range(1, len(points) - 1):
            for j, value in enumerate(path.position(i * SAMPLE_MS / 1000.0)):
                bend = abs(points[i + 1][j] - 2 * points[i][j] + points[i - 1][j])
                self.assertLessEqual(abs(value - points[i][j]), bend / 8.0 + 1e-9)

    def test_store_lifecycle_uniqueness_recovery_and_checksum(self):
        with tempfile.TemporaryDirectory() as tmp:
            store = TrajectoryStore(tmp)
            self.assertEqual([], store.list_trajectories())

            rec = store.create("  取料动作_A  ", "192.168.1.18:8080")
            self.assertEqual("取料动作_A", rec["name"])
            with self.assertRaisesRegex(ValueError, "already exists"):
                store.create("取料动作_A", "192.168.1.18:8080")

            # Simulate driver crash during active recording -> recovered as incomplete
            reopened = TrajectoryStore(tmp)
            listed = reopened.list_trajectories()
            self.assertEqual(1, len(listed))
            self.assertEqual("incomplete", listed[0]["state"])
            self.assertIn("restarted", listed[0]["reason"])
            with self.assertRaisesRegex(RuntimeError, "not complete"):
                reopened.samples("取料动作_A")

            self.assertEqual({"name": "取料动作_A", "state": "deleted"}, reopened.delete("取料动作_A"))
            self.assertEqual([], reopened.list_trajectories())

    def test_discard_removes_leftover_atomic_tmp_files_and_rejects_tmp_symlinks(self):
        with tempfile.TemporaryDirectory() as tmp:
            store = TrajectoryStore(tmp)
            rec = store.create("crash_take", "192.168.1.18:8080")
            rec.update(state="incomplete", reason="driver restarted during recording")
            store.save(rec)
            directory = store._directory("crash_take")

            # Failed atomic write leaves no leftover .tmp file behind.
            with self.assertRaises(ValueError):
                atomic_json(directory / "samples.json", {"bad": float("nan")})
            self.assertEqual([], list(directory.glob("*.tmp")))

            # Symlinked .tmp sibling is rejected before any file is unlinked.
            outside = Path(tmp) / "outside.txt"
            outside.write_text("keep", encoding="utf-8")
            tmp_link = directory / "manifest.json.99999.tmp"
            tmp_link.symlink_to(outside)
            with self.assertRaisesRegex(ValueError, "symlink"):
                store.delete("crash_take")
            self.assertTrue((directory / "manifest.json").is_file())
            self.assertTrue(outside.is_file())
            tmp_link.unlink()

            # Regular leftover .tmp siblings from a killed write do not block delete().
            (directory / "manifest.json.12345.tmp").write_text("{", encoding="utf-8")
            (directory / "samples.json.67890.tmp").write_text("{", encoding="utf-8")
            self.assertEqual({"name": "crash_take", "state": "deleted"}, store.delete("crash_take"))
            self.assertFalse(directory.exists())

    def test_check_joints_enforces_seven_dof_and_rm75_limits(self):
        self.assertEqual([0.0] * 7, check_joints([0] * 7))
        with self.assertRaisesRegex(ValueError, "7 joint angles"):
            check_joints([0.0] * 6)
        with self.assertRaisesRegex(ValueError, "finite"):
            check_joints([True, 0, 0, 0, 0, 0, 0])
        with self.assertRaisesRegex(ValueError, "outside RM75 travel"):
            check_joints([190.0, 0, 0, 0, 0, 0, 0])

    def test_servo_playback_interpolates_accurately(self):
        pts = [[0.0] * 7, [10.0] * 7, [20.0] * 7]
        pb = ServoPlayback("demo", pts, 1.0)
        self.assertEqual(2 * SAMPLE_MS, pb.duration_ms)
        mid = pb.at(SAMPLE_MS / 2.0)
        self.assertTrue(all(abs(v - 5.0) < 1e-6 for v in mid))
        end = pb.at(pb.duration_ms)
        self.assertTrue(all(abs(v - 20.0) < 1e-6 for v in end))

    def test_simulator_bounds_abrupt_manual_drag_speed(self):
        sim = SimulatedRM75Robot(auto_drag_motion=False)
        sim.rm_start_drag_teach(0)
        # Simulate abrupt UI slider whip to 90 deg; simulator slews smoothly
        sim.set_drag_target([90.0, -40.0, 45.0, -60.0, 30.0, 20.0, -50.0])
        samples = []
        base = time.monotonic()
        for idx in range(8):
            sim._last_clock = base + idx * 0.05 - 0.05
            with mock.patch("time.monotonic", return_value=base + idx * 0.05):
                _, joints = sim.rm_get_joint_degree()
            samples.append({"time_ms": idx * 50, "joints_deg": joints})
        dynamics = analyze_recording(samples, max_speed_percent=20.0)
        self.assertLessEqual(dynamics["max_speed_deg_s"], 36.0)


class RM75TeachPluginIntegrationTests(unittest.TestCase):
    def setUp(self):
        self.tmpdir = tempfile.TemporaryDirectory()
        self.sim = SimulatedRM75Robot(speed_scale=30.0, auto_drag_motion=True)
        self.sdk = self.sim.attach(RM75SDKClient({"arm_ip": "127.0.0.1", "tcp_port": 8080}))
        self.completions: list[tuple[str, str, dict]] = []
        self.cond = threading.Condition()

        def notify(action_id: str, status: str, result: dict):
            with self.cond:
                self.completions.append((action_id, status, result))
                self.cond.notify_all()

        self.config = {
            "safety": {
                "max_speed_percent": 10,
                "default_speed_percent": 5,
                "target_tolerance_deg": 0.5,
                "poll_interval_seconds": 0.01,
                "start_grace_seconds": 0.1,
                "stall_timeout_seconds": 1.0,
            },
            "teach": {
                "data_dir": self.tmpdir.name,
                "max_recording_s": 5.0,
                "drag_start_timeout_s": 1.0,
                "drag_exit_timeout_s": 2.0,
                "stream_hz": 50.0,
                "max_playback_speed_percent": 100.0,
                "max_playback_accel_percent": 100.0,
                "max_auto_approach_deg": 15.0,
            },
        }
        self.arm = device.RM75Plugin(self.sdk.shared_client(), self.config, namespace="rm75")
        self.arm._acp_callback = lambda aid, st, res: notify(aid, st, res)
        self.teach = TeachPlugin(
            self.sdk.exclusive_client(),
            self.config,
            namespace="rm75",
            notify=notify,
            enabled=True,
        )

    def tearDown(self):
        self.teach.shutdown()
        self.tmpdir.cleanup()

    def _wait_action(self, action_id: str, timeout: float = 5.0) -> tuple[str, dict]:
        deadline = time.monotonic() + timeout
        with self.cond:
            while time.monotonic() < deadline:
                for aid, status, result in self.completions:
                    if aid == str(action_id):
                        return status, result
                self.cond.wait(0.02)
        self.fail(f"Timed out waiting for ACP completion of {action_id}; got {self.completions}")

    def _record_sample_take(self, name: str = "pick_demo", duration_s: float = 0.18) -> dict:
        started = self.teach.dispatch("start_trajectory", {"name": name, "confirm_motion": True})
        self.assertEqual("running", started["state"])
        status, res = self._wait_action(started["action_id"])
        self.assertEqual("completed", status, res)
        self.assertEqual("entered", res["drag"])
        self.assertEqual("recording", self.teach.dispatch("info", {})["state"])

        time.sleep(duration_s)
        stopped = self.teach.dispatch("stop_trajectory", {"confirm_motion": True})
        st2, res2 = self._wait_action(stopped["action_id"])
        self.assertEqual("completed", st2, res2)
        self.assertEqual("recorded", res2["state"])
        self.assertGreaterEqual(res2["point_count"], 3)
        return res2

    def test_record_list_play_and_return_to_start(self):
        summary = self._record_sample_take("pour_water", duration_s=0.2)
        listed = self.teach.dispatch("list_trajectories", {})["trajectories"]
        self.assertEqual(1, len(listed))
        self.assertEqual("pour_water", listed[0]["name"])
        self.assertEqual(summary["point_count"], listed[0]["point_count"])

        # Displace arm within auto-approach limit (<= 15 deg) so play executes approach movej first
        start_pose = self.teach.store.samples("pour_water")["points"][0]["joints_deg"]
        displaced = [start_pose[0] + 12.0, *start_pose[1:]]
        self.sim.joints = list(displaced)

        play_resp = self.teach.dispatch(
            "play",
            {
                "name": "pour_water",
                "speed": "1x",
                "approach_speed": "normal",
                "return_to_start": "true",
                "confirm_motion": True,
            },
        )
        status, result = self._wait_action(play_resp["action_id"], timeout=8.0)
        self.assertEqual("completed", status, result)
        self.assertTrue(result["moved_to_start"])
        self.assertTrue(result["returned_to_start"])
        self.assertIn("final_max_error_deg", result)
        self.assertIn("max_tracking_error_deg", result)
        self.assertIn("mean_tracking_error_deg", result)
        self.assertIn("elapsed_s", result)
        self.assertLessEqual(result["final_max_error_deg"], 0.5)
        for a, b in zip(self.sim.joints, start_pose):
            self.assertAlmostEqual(a, b, delta=0.5)

        deleted = self.teach.dispatch("delete_trajectory", {"name": "pour_water", "confirm_motion": True})
        self.assertEqual("deleted", deleted["state"])
        self.assertEqual([], self.teach.dispatch("list_trajectories", {})["trajectories"])

    def test_pause_at_start_reserves_arm_against_joint_control_then_resumes(self):
        self._record_sample_take("station_a", duration_s=0.16)
        start_pose = self.teach.store.samples("station_a")["points"][0]["joints_deg"]
        end_pose = self.teach.store.samples("station_a")["points"][-1]["joints_deg"]
        self.sim.joints = [start_pose[0] + 10.0, *start_pose[1:]]

        play_resp = self.teach.dispatch(
            "play",
            {
                "name": "station_a",
                "speed": "1x",
                "pause_at_start": "true",
                "confirm_motion": True,
            },
        )
        status, result = self._wait_action(play_resp["action_id"])
        self.assertEqual("cancelled", status)
        self.assertEqual("paused_at_start", result["reason"])
        self.assertEqual("paused_at_start", self.teach.dispatch("info", {})["state"])

        # While paused_at_start, arm ownership is held: joint_control must be blocked!
        with self.assertRaisesRegex(RuntimeError, "another motion is active"):
            self.arm.dispatch("set", {"_tool_name": "joint_control", "joint1_deg": 0.0, "confirm_motion": True})

        # Deleting while paused is also blocked
        with self.assertRaisesRegex(RuntimeError, "stop active"):
            self.teach.dispatch("delete_trajectory", {"name": "station_a", "confirm_motion": True})

        resume_resp = self.teach.dispatch("resume", {"confirm_motion": True})
        r_status, r_result = self._wait_action(resume_resp["action_id"])
        self.assertEqual("completed", r_status, r_result)
        for a, b in zip(self.sim.joints, end_pose):
            self.assertAlmostEqual(a, b, delta=0.8)
        self.assertFalse(self.teach.dispatch("info", {})["arm_reserved"])

    def test_stop_after_recording_reached_its_limit_returns_the_saved_take(self):
        with self.assertRaisesRegex(RuntimeError, "no recording has been started"):
            self.teach.dispatch("stop_trajectory", {"confirm_motion": True})
        self.teach.max_recording_s = 0.2
        started = self.teach.dispatch("start_trajectory", {"name": "auto_end", "confirm_motion": True})
        self.assertEqual("completed", self._wait_action(started["action_id"])[0])
        self.assertTrue(self.teach.recorder.finished.wait(3.0))
        self.assertEqual("limit_reached", self.teach.dispatch("info", {})["last_recording"]["end_reason"])
        time.sleep(0.1)
        # Only the action Agent Core issued is completed; no id is invented for the automatic end.
        self.assertEqual([started["action_id"]], [aid for aid, _, _ in self.completions])

        stopped = self.teach.dispatch("stop_trajectory", {"confirm_motion": True})
        status, result = self._wait_action(stopped["action_id"])
        self.assertEqual("completed", status, result)
        self.assertEqual("recorded", result["state"])
        self.assertEqual("limit_reached", result["end_reason"])
        self.assertFalse(self.teach.dispatch("info", {})["arm_reserved"])

    def test_completion_uses_the_shared_ca_pinned_poster(self):
        for accepted, outcome in ((True, "accepted"), (False, "failed")):
            with mock.patch("teaching.acp_notify", return_value=accepted) as post:
                self.assertEqual(outcome, _post_acp_completion("a1", "completed", {})[0])
            post.assert_called_once_with(
                "a1", "completed", {"reason": "target_reached"}, "teach",
                retries=2, verify_ack=True, require_ca_cert=True,
            )

    def test_cancel_before_the_recorder_starts_leaves_drag_cleanly(self):
        cancel = threading.Event()
        original = self.sdk.command

        def command(method, *args, **kwargs):
            result = original(method, *args, **kwargs)
            if method == "rm_start_drag_teach":
                cancel.set()
            return result

        self.teach._acquire_arm()
        with mock.patch.object(self.sdk, "command", side_effect=command):
            with self.assertRaisesRegex(RuntimeError, "teaching interrupted"):
                self.teach._begin_record({"cancel": cancel}, {"name": "cancelled"})
        self.assertFalse(self.sim.in_drag)
        self.assertEqual("none", self.teach._drag_state)
        self.assertEqual([], self.teach.dispatch("list_trajectories", {})["trajectories"])
        self.teach._release_arm()

    def test_info_does_not_retry_failed_limit_reads_on_every_call(self):
        self.teach._cached_kinematic_meta = None
        with mock.patch.object(self.teach, "_effective_kinematic_limits", side_effect=RuntimeError("no reply")) as read:
            for _ in range(5):
                self.teach.dispatch("info", {})
        self.assertEqual(1, read.call_count)

    def test_playback_uses_the_tightest_known_joint_limits(self):
        with mock.patch.object(self.teach, "_query_optional_joint_floats", return_value=None):
            _, accel, _ = self.teach._effective_kinematic_limits()
        self.assertEqual([600.0] * 7, accel)
        reported = {"rm_get_joint_drive_max_acc": [900.0] * 7, "rm_get_joint_max_acc": [300.0] * 7}
        with mock.patch.object(
            self.teach, "_query_optional_joint_floats", side_effect=lambda method, **_: reported.get(method)
        ):
            _, accel, _ = self.teach._effective_kinematic_limits()
        self.assertEqual([300.0] * 7, accel)

    def test_mid_stream_pause_and_resume_and_drift_guard(self):
        self._record_sample_take("long_take", duration_s=0.45)
        play_resp = self.teach.dispatch(
            "play",
            {"name": "long_take", "speed": "0.25x", "confirm_motion": True},
        )
        time.sleep(0.12)
        pause_resp = self.teach.dispatch("pause", {"confirm_motion": True})
        p_status, p_res = self._wait_action(pause_resp["action_id"], timeout=5.0)
        self.assertEqual("completed", p_status, p_res)
        self.assertEqual("paused", p_res["reason"])

        play_st, play_res = self._wait_action(play_resp["action_id"], timeout=5.0)
        self.assertEqual("cancelled", play_st)
        self.assertEqual("paused", play_res["reason"])

        # Resume cleanly to completion
        res_resp = self.teach.dispatch("resume", {"confirm_motion": True})
        r_status, r_res = self._wait_action(res_resp["action_id"], timeout=8.0)
        self.assertEqual("completed", r_status, r_res)
        self.assertEqual("ready", self.teach.dispatch("info", {})["state"])

    def test_stop_motion_aborts_recording_without_confirm_motion(self):
        started = self.teach.dispatch("start_trajectory", {"name": "aborted_take", "confirm_motion": True})
        self._wait_action(started["action_id"])
        time.sleep(0.12)

        # Emergency stop hook calls stop_motion with empty args (no confirm_motion)
        stop_resp = self.teach.dispatch("stop_motion", {})
        st, res = self._wait_action(stop_resp["action_id"])
        self.assertEqual("completed", st, res)
        self.assertFalse(self.sim.in_drag)
        self.assertFalse(self.teach.dispatch("info", {})["arm_reserved"])
        rec = self.teach.store.load("aborted_take")
        self.assertEqual("incomplete", rec["state"])

    def test_safety_gates_and_checksum_tampering(self):
        self._record_sample_take("checked_take", duration_s=0.15)
        with self.assertRaisesRegex(ValueError, "confirm_motion"):
            self.teach.dispatch("play", {"name": "checked_take"})

        self.sdk.motion_enabled = False
        with self.assertRaisesRegex(PermissionError, "RM_MOTION_ENABLED"):
            self.teach.dispatch("play", {"name": "checked_take", "confirm_motion": True})
        self.sdk.motion_enabled = True

        # Tamper with samples.json on disk -> checksum error
        samples_path = self.teach.store._directory("checked_take") / "samples.json"
        payload = json.loads(samples_path.read_text(encoding="utf-8"))
        payload["points"][0]["joints_deg"][0] += 1.0
        samples_path.write_text(json.dumps(payload), encoding="utf-8")

        play_resp = self.teach.dispatch("play", {"name": "checked_take", "confirm_motion": True})
        st, res = self._wait_action(play_resp["action_id"])
        self.assertEqual("error", st)
        self.assertIn("checksum mismatch", res["reason"])

    def test_large_start_pose_deviation_requires_two_stage_confirmation(self):
        self._record_sample_take("safe_station", duration_s=0.18)
        start_pose = self.teach.store.samples("safe_station")["points"][0]["joints_deg"]
        end_pose = self.teach.store.samples("safe_station")["points"][-1]["joints_deg"]
        # Displace J1 by 32 deg (> 15 deg max_auto_approach_deg)
        self.sim.joints = [start_pose[0] + 32.0, *start_pose[1:]]

        # 1. Default one-shot play must reject before sending rm_movej
        cmd_before = len(self.sim.commands)
        p1 = self.teach.dispatch("play", {"name": "safe_station", "confirm_motion": True})
        st1, res1 = self._wait_action(p1["action_id"])
        self.assertEqual("error", st1)
        self.assertIn("deviates 32.00 deg on joint1", res1["reason"])
        movej_calls = [c for c in self.sim.commands[cmd_before:] if c[0] == "rm_movej"]
        self.assertEqual([], movej_calls)

        # 2. allow_large_approach=true without pause_at_start=true is rejected upfront
        with self.assertRaisesRegex(ValueError, "requires pause_at_start=true"):
            self.teach.dispatch(
                "play",
                {
                    "name": "safe_station",
                    "allow_large_approach": "true",
                    "pause_at_start": "false",
                    "confirm_motion": True,
                },
            )

        # 3. Two-stage confirmation: Stage 1 moves to start and pauses; Stage 2 resumes playback
        p2 = self.teach.dispatch(
            "play",
            {
                "name": "safe_station",
                "allow_large_approach": "true",
                "pause_at_start": "true",
                "confirm_motion": True,
            },
        )
        st2, res2 = self._wait_action(p2["action_id"])
        self.assertEqual("cancelled", st2)
        self.assertEqual("paused_at_start", res2["reason"])
        for a, b in zip(self.sim.joints, start_pose):
            self.assertAlmostEqual(a, b, delta=0.5)

        r2 = self.teach.dispatch("resume", {"confirm_motion": True})
        st3, res3 = self._wait_action(r2["action_id"])
        self.assertEqual("completed", st3, res3)
        for a, b in zip(self.sim.joints, end_pose):
            self.assertAlmostEqual(a, b, delta=0.5)

    def test_controller_limits_fail_closed_on_read_error_or_tighter_bound(self):
        self._record_sample_take("limit_take", duration_s=0.18)

        # Controller limit read failure must NOT silently fall back to JOINT_LIMITS_DEG
        self.sim.failure_method = "rm_get_joint_drive_min_pos"
        p_fail = self.teach.dispatch("play", {"name": "limit_take", "confirm_motion": True})
        st, res = self._wait_action(p_fail["action_id"])
        self.assertEqual("error", st)
        self.assertIn("rm_get_joint_drive_min_pos failed", res["reason"])

        r_fail = self.teach.dispatch("start_trajectory", {"name": "blocked_rec", "confirm_motion": True})
        st_r, res_r = self._wait_action(r_fail["action_id"])
        self.assertEqual("error", st_r)
        self.assertIn("rm_get_joint_drive_min_pos failed", res_r["reason"])
        self.sim.failure_method = None

        # Tighter controller max limit on J2 (+5 deg when trajectory starts near +15 deg) fails closed
        self.sim.drive_max_pos[1] = 5.0
        p_tight = self.teach.dispatch("play", {"name": "limit_take", "confirm_motion": True})
        st_t, res_t = self._wait_action(p_tight["action_id"])
        self.assertEqual("error", st_t)
        self.assertIn("outside RM75 travel", res_t["reason"])

    def test_disconnect_invalidates_handle_latches_ownership_and_recovers_after_stop(self):
        self._record_sample_take("net_drop_take", duration_s=0.4)
        start_pose = self.teach.store.samples("net_drop_take")["points"][0]["joints_deg"]
        self.sim.joints = list(start_pose)

        play_resp = self.teach.dispatch(
            "play",
            {"name": "net_drop_take", "speed": "0.25x", "confirm_motion": True},
        )
        time.sleep(0.08)

        # Simulate Ethernet drop returning RealMan SDK code -1
        self.sim.disconnected = True
        self.sim.transport_error_code = -1

        st, res = self._wait_action(play_resp["action_id"], timeout=5.0)
        self.assertEqual("error", st)
        self.assertIn("SDK code -1", res["reason"])
        self.assertEqual("unknown", res.get("stop_state"))
        self.assertFalse(self.sdk.connected)
        self.assertEqual("disconnected", self.sdk.status()["state"])
        self.assertTrue(self.sdk.status()["communication_lost"])

        # Arm ownership MUST remain latched while stop cannot be confirmed!
        info = self.teach.dispatch("info", {})
        self.assertEqual("unknown", info["state"])
        self.assertEqual("unknown", info["stop_state"])
        self.assertTrue(info["arm_reserved"])

        # Colleague's exclusive card (e.g. weigh) and joint_control must stay blocked
        weigh_exclusive = self.sdk.exclusive_client()
        self.assertFalse(weigh_exclusive.acquire(blocking=False))

        # Calling stop_motion while still disconnected must report error/unknown, NOT stopped!
        stop_while_down = self.teach.dispatch("stop_motion", {})
        st_down, res_down = self._wait_action(stop_while_down["action_id"])
        self.assertEqual("error", st_down)
        self.assertEqual("unknown", res_down["stop_state"])
        self.assertTrue(self.teach.dispatch("info", {})["arm_reserved"])

        # Reconnect cable: new play is still blocked until stop_motion confirms rest (no auto-resume!)
        self.sim.disconnected = False
        with self.assertRaisesRegex(RuntimeError, "not yet confirmed"):
            self.teach.dispatch("play", {"name": "net_drop_take", "confirm_motion": True})

        # Explicit stop_motion reconnects SDK handle without container restart, confirms rest, releases lock
        stop_ok = self.teach.dispatch("stop_motion", {})
        st_ok, res_ok = self._wait_action(stop_ok["action_id"])
        self.assertEqual("completed", st_ok, res_ok)
        self.assertEqual("stopped", res_ok["stop_state"])
        self.assertTrue(self.sdk.connected)
        self.assertEqual("ready", self.teach.dispatch("info", {})["state"])
        self.assertFalse(self.teach.dispatch("info", {})["arm_reserved"])

        # Now another exclusive card (weigh / pick_place) can acquire the arm cleanly
        self.assertTrue(weigh_exclusive.acquire(blocking=False))
        with self.assertRaisesRegex(RuntimeError, "another arm operation is active"):
            self.teach.dispatch("start_trajectory", {"name": "blocked_by_weigh", "confirm_motion": True})
        weigh_exclusive.release()

    def test_strict_final_tolerance_rejects_0_75_deg_error_when_tolerance_is_0_5(self):
        self.teach.max_recording_s = 1.0
        # Shorten settle timeout for fast unit verification of 0.75 deg > 0.5 deg tolerance
        with mock.patch("teaching.SERVO_SETTLE_S", 0.35):
            self._record_sample_take("precision_take", duration_s=0.16)
            start_pose = self.teach.store.samples("precision_take")["points"][0]["joints_deg"]
            self.sim.joints = list(start_pose)
            self.sim.servo_gap_deg = 0.75

            p_bad = self.teach.dispatch("play", {"name": "precision_take", "confirm_motion": True})
            st, res = self._wait_action(p_bad["action_id"], timeout=5.0)
            self.assertEqual("error", st)
            self.assertIn("0.75 deg from final target (tolerance 0.5 deg)", res["reason"])

    def test_recorder_bridges_observed_feedback_stalls_but_rejects_longer_gaps(self):
        def recorder(name):
            store = self.teach.store
            return TrajectoryRecorder(store, store.create(name, "test"), lambda: None, lambda: None,
                                      max_gap_ms=self.teach.max_gap_ms)

        bridged = recorder("stall_294")
        bridged._consume_sample(0.0, [0.0] * 7)
        bridged._consume_sample(0.294, [2.94] + [0.0] * 6)
        self.assertEqual([0, 50, 100, 150, 200, 250], [p["time_ms"] for p in bridged._points])
        self.assertAlmostEqual(2.5, bridged._points[-1]["joints_deg"][0])
        rejected = recorder("stall_401")
        rejected._consume_sample(0.0, [0.0] * 7)
        with self.assertRaisesRegex(RuntimeError, "feedback gap 401 ms"):
            rejected._consume_sample(0.401, [0.0] * 7)

    def test_recorder_aborts_on_discontinuous_joint_feedback_jump(self):
        self.sim.auto_drag_motion = False
        started = self.teach.dispatch("start_trajectory", {"name": "glitch_take", "confirm_motion": True})
        self._wait_action(started["action_id"])
        time.sleep(0.06)
        # Inject an unphysical 45 deg encoder teleport during recording
        with self.sim.lock:
            self.sim.joints[0] += 45.0
        self.assertTrue(self.teach.recorder.finished.wait(3.0))
        auto_err = self.teach.dispatch("info", {})["last_recording"]
        self.assertEqual("incomplete", auto_err["state"])
        self.assertIn("discontinuous joint1 feedback jump", auto_err["reason"])
        self.assertFalse(self.sim.in_drag)
        self.assertFalse(self.teach.dispatch("info", {})["arm_reserved"])

    def test_stop_motion_detects_hung_worker_and_keeps_arm_reserved(self):
        self.teach.drag_exit_timeout_s = 0.05
        release_hung = threading.Event()
        hung_thread = threading.Thread(target=lambda: release_hung.wait(3.0), daemon=True)
        hung_thread.start()
        try:
            self.teach._acquire_arm()
            with self.teach._lock:
                self.teach._active = {
                    "action_id": "fake_hung_job",
                    "action": "play",
                    "stage": "playing",
                    "cancel": threading.Event(),
                    "pause": threading.Event(),
                    "thread": hung_thread,
                    "moving": False,
                    "submitted": True,
                }
            # Patch join timeout margin so the test completes in ~0.1s instead of 5s
            orig_join = hung_thread.join
            hung_thread.join = lambda timeout=None: orig_join(0.05)
            stop_resp = self.teach.dispatch("stop_motion", {})
            st, res = self._wait_action(stop_resp["action_id"], timeout=3.0)
            self.assertEqual("error", st)
            self.assertIn("did not terminate within stop deadline", res["reason"])
            self.assertEqual("stop_failed", res["stop_state"])
            self.assertTrue(self.teach.dispatch("info", {})["arm_reserved"])
        finally:
            release_hung.set()
            hung_thread.join(1.0)
            self.teach._stop_unconfirmed = False
            if self.teach._owns_arm:
                self.teach._release_arm()

    def test_ambiguous_start_drag_disconnect_latches_ownership_until_drag_exit_confirmed(self):
        # Simulate controller receiving rm_start_drag_teach (arm enters drag) while TCP reply drops (-2).
        orig_start_drag = self.sim.rm_start_drag_teach

        def drop_after_entering_drag(trajectory_record=0):
            rc = orig_start_drag(trajectory_record)
            self.assertEqual(0, rc)
            self.sim.disconnected = True
            self.sim.transport_error_code = -2
            return -2

        self.sim.rm_start_drag_teach = drop_after_entering_drag
        try:
            started = self.teach.dispatch("start_trajectory", {"name": "drop_on_drag", "confirm_motion": True})
            st, res = self._wait_action(started["action_id"])
        finally:
            self.sim.rm_start_drag_teach = orig_start_drag

        self.assertEqual("error", st)
        self.assertIn("SDK code -2", res["reason"])
        self.assertEqual("unknown", res.get("stop_state"))
        self.assertTrue(self.sim.in_drag)
        self.assertFalse(self.sdk.connected)

        info = self.teach.dispatch("info", {})
        self.assertEqual("unknown", info["state"])
        self.assertEqual("unknown", info["stop_state"])
        self.assertEqual("uncertain", info["drag_state"])
        self.assertTrue(info["drag_cleanup_required"])
        self.assertTrue(info["arm_reserved"])

        # Sibling exclusive card (e.g. colleague's weigh card) MUST remain blocked while drag exit is unconfirmed.
        weigh_exclusive = self.sdk.exclusive_client()
        self.assertFalse(weigh_exclusive.acquire(blocking=False))

        # Reconnect cable: new play/start still blocked until stop_motion/stop_trajectory exits drag & confirms rest.
        self.sim.disconnected = False
        with self.assertRaisesRegex(RuntimeError, "previous drag exit is not yet confirmed"):
            self.teach.dispatch("start_trajectory", {"name": "blocked_new", "confirm_motion": True})

        stop_resp = self.teach.dispatch("stop_motion", {})
        st_rec, res_rec = self._wait_action(stop_resp["action_id"])
        self.assertEqual("completed", st_rec, res_rec)
        self.assertEqual("stopped", res_rec["stop_state"])
        self.assertFalse(self.sim.in_drag)
        self.assertEqual("ready", self.teach.dispatch("info", {})["state"])
        self.assertEqual("none", self.teach.dispatch("info", {})["drag_state"])
        self.assertFalse(self.teach.dispatch("info", {})["arm_reserved"])
        self.assertTrue(weigh_exclusive.acquire(blocking=False))
        weigh_exclusive.release()

    def test_generic_sdk_error_on_stop_drag_keeps_latch_until_stop_drag_succeeds(self):
        # SDK code 1 is generic ("控制器返回false，参数错误或机械臂状态发生错误") and cannot prove
        # drag teach is off. Both `uncertain` and `active` drag latches MUST stay held until a
        # subsequent `rm_stop_drag_teach` returns 0 and rest is confirmed.
        orig_start_drag = self.sim.rm_start_drag_teach
        orig_stop_drag = self.sim.rm_stop_drag_teach
        sibling = self.sdk.exclusive_client()

        def drop_before_drag(trajectory_record=0):
            self.sim.disconnected = True
            self.sim.transport_error_code = -1
            return -1

        try:
            # 1) `uncertain` latch: rm_stop_drag_teach returning code 1 keeps drag & arm latched
            #    even when the arm appears stationary, until rm_stop_drag_teach returns 0.
            self.sim.rm_start_drag_teach = drop_before_drag
            self.sim.rm_stop_drag_teach = lambda: 1
            started = self.teach.dispatch("start_trajectory", {"name": "drop_before_drag", "confirm_motion": True})
            st, _ = self._wait_action(started["action_id"])
            self.assertEqual("error", st)
            self.assertEqual("uncertain", self.teach.dispatch("info", {})["drag_state"])
            self.assertTrue(self.teach.dispatch("info", {})["arm_reserved"])

            self.sim.disconnected = False
            sm_fail = self.teach.dispatch("stop_motion", {})
            st_fail, res_fail = self._wait_action(sm_fail["action_id"])
            self.assertEqual("error", st_fail)
            self.assertEqual("stop_failed", res_fail["stop_state"])
            info_fail = self.teach.dispatch("info", {})
            self.assertEqual("drag_cleanup_required", info_fail["state"])
            self.assertEqual("uncertain", info_fail["drag_state"])
            self.assertTrue(info_fail["drag_cleanup_required"])
            self.assertTrue(info_fail["arm_reserved"])
            self.assertFalse(sibling.acquire(blocking=False))

            # Once rm_stop_drag_teach succeeds (code 0), drag clears and ownership releases.
            self.sim.rm_start_drag_teach = orig_start_drag
            self.sim.rm_stop_drag_teach = orig_stop_drag
            sm_ok = self.teach.dispatch("stop_motion", {})
            st_ok, res_ok = self._wait_action(sm_ok["action_id"])
            self.assertEqual("completed", st_ok, res_ok)
            self.assertEqual("stopped", res_ok["stop_state"])
            info_ok = self.teach.dispatch("info", {})
            self.assertEqual("ready", info_ok["state"])
            self.assertEqual("none", info_ok["drag_state"])
            self.assertFalse(info_ok["arm_reserved"])
            self.assertTrue(sibling.acquire(blocking=False))
            sibling.release()

            # 2) `active` latch: rm_stop_drag_teach returning code 1 on stop_trajectory or stop_motion
            #    must NOT clear `_drag_state` or hand the arm to sibling cards.
            started2 = self.teach.dispatch("start_trajectory", {"name": "active_code1_latch", "confirm_motion": True})
            st_s2, _ = self._wait_action(started2["action_id"])
            self.assertEqual("completed", st_s2)
            self.assertEqual("active", self.teach._drag_state)
            self.sim.joints = [5.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
            time.sleep(0.10)

            self.sim.rm_stop_drag_teach = lambda: 1
            stopped2 = self.teach.dispatch("stop_trajectory", {"confirm_motion": True})
            st_e2, _ = self._wait_action(stopped2["action_id"])
            self.assertEqual("error", st_e2)
            info_latched = self.teach.dispatch("info", {})
            self.assertEqual("drag_cleanup_required", info_latched["state"])
            self.assertEqual("active", info_latched["drag_state"])
            self.assertTrue(info_latched["drag_cleanup_required"])
            self.assertTrue(info_latched["arm_reserved"])
            self.assertTrue(self.sim.in_drag)
            self.assertFalse(sibling.acquire(blocking=False))

            sm_code1 = self.teach.dispatch("stop_motion", {})
            st_m1, _ = self._wait_action(sm_code1["action_id"])
            self.assertEqual("error", st_m1)
            self.assertEqual("active", self.teach.dispatch("info", {})["drag_state"])
            self.assertTrue(self.teach.dispatch("info", {})["arm_reserved"])
            self.assertFalse(sibling.acquire(blocking=False))

            # Recovery succeeds only after rm_stop_drag_teach returns 0.
            self.sim.rm_stop_drag_teach = orig_stop_drag
            sm_rec = self.teach.dispatch("stop_motion", {})
            st_rec, res_rec = self._wait_action(sm_rec["action_id"])
            self.assertEqual("completed", st_rec, res_rec)
            self.assertEqual("stopped", res_rec["stop_state"])
            self.assertFalse(self.sim.in_drag)
            info_done = self.teach.dispatch("info", {})
            self.assertEqual("ready", info_done["state"])
            self.assertEqual("none", info_done["drag_state"])
            self.assertFalse(info_done["drag_cleanup_required"])
            self.assertFalse(info_done["arm_reserved"])
            self.assertTrue(sibling.acquire(blocking=False))
            sibling.release()
        finally:
            self.sim.rm_start_drag_teach = orig_start_drag
            self.sim.rm_stop_drag_teach = orig_stop_drag

    def test_rest_failure_after_confirmed_stop_drag_latches_stop_unconfirmed_without_resending_stop_drag(self):
        # Once rm_stop_drag_teach returns 0 (drag off confirmed), a failure during _confirm_rest
        # must clear `_drag_state` while keeping `_stop_unconfirmed` and arm ownership latched,
        # so the retry via stop_motion confirms rest without re-issuing rm_stop_drag_teach.
        sibling = self.sdk.exclusive_client()
        started = self.teach.dispatch("start_trajectory", {"name": "rest_after_drag_ok", "confirm_motion": True})
        st_s, _ = self._wait_action(started["action_id"])
        self.assertEqual("completed", st_s)
        time.sleep(0.10)

        with mock.patch.object(self.teach, "_confirm_rest", side_effect=TimeoutError("still moving")):
            sm1 = self.teach.dispatch("stop_motion", {})
            st_m1, res_m1 = self._wait_action(sm1["action_id"])
        self.assertEqual("error", st_m1)
        self.assertEqual("stop_failed", res_m1["stop_state"])
        self.assertFalse(self.sim.in_drag)
        info_mid = self.teach.dispatch("info", {})
        self.assertEqual("stop_unconfirmed", info_mid["state"])
        self.assertEqual("none", info_mid["drag_state"])
        self.assertFalse(info_mid["drag_cleanup_required"])
        self.assertTrue(info_mid["stop_unconfirmed"])
        self.assertTrue(info_mid["arm_reserved"])
        self.assertFalse(sibling.acquire(blocking=False))

        # Retry stop_motion confirms rest via slow_stop + _confirm_rest and does NOT re-call rm_stop_drag_teach.
        cmd_before = len(self.sim.commands)
        sm2 = self.teach.dispatch("stop_motion", {})
        st_m2, res_m2 = self._wait_action(sm2["action_id"])
        self.assertEqual("completed", st_m2, res_m2)
        self.assertEqual("stopped", res_m2["stop_state"])
        retry_cmds = [c[0] for c in self.sim.commands[cmd_before:]]
        self.assertNotIn("rm_stop_drag_teach", retry_cmds)
        self.assertIn("rm_set_arm_slow_stop", retry_cmds)
        info_done = self.teach.dispatch("info", {})
        self.assertEqual("ready", info_done["state"])
        self.assertFalse(info_done["stop_unconfirmed"])
        self.assertFalse(info_done["arm_reserved"])
        self.assertTrue(sibling.acquire(blocking=False))
        sibling.release()

    def test_ambiguous_movej_and_first_canfd_disconnect_latch_ownership(self):
        self._record_sample_take("ack_drop_take", duration_s=0.18)
        start_pose = self.teach.store.samples("ack_drop_take")["points"][0]["joints_deg"]

        # Case A: rm_movej starts motion then drops ACK (-2)
        self.sim.joints = [start_pose[0] + 10.0, *start_pose[1:]]
        orig_movej = self.sim.rm_movej

        def drop_movej_ack(joint, v, r=0, connect=0, block=0):
            rc = orig_movej(joint, v, r, connect, block)
            self.assertEqual(0, rc)
            self.sim.disconnected = True
            self.sim.transport_error_code = -2
            return -2

        self.sim.rm_movej = drop_movej_ack
        try:
            p1 = self.teach.dispatch("play", {"name": "ack_drop_take", "confirm_motion": True})
            st1, res1 = self._wait_action(p1["action_id"])
        finally:
            self.sim.rm_movej = orig_movej

        self.assertEqual("error", st1)
        self.assertEqual("unknown", res1.get("stop_state"))
        self.assertTrue(self.teach.dispatch("info", {})["arm_reserved"])
        self.assertFalse(self.sdk.exclusive_client().acquire(blocking=False))

        self.sim.disconnected = False
        s1 = self.teach.dispatch("stop_motion", {})
        st_s1, res_s1 = self._wait_action(s1["action_id"])
        self.assertEqual("completed", st_s1, res_s1)
        self.assertFalse(self.teach.dispatch("info", {})["arm_reserved"])

        # Case B: already at start pose -> very first rm_movej_canfd packet drops ACK (-1)
        self.sim.joints = list(start_pose)
        orig_canfd = self.sim.rm_movej_canfd

        def drop_first_canfd_ack(joint, follow=False, expand=0.0, trajectory_mode=0, radio=0):
            rc = orig_canfd(joint, follow, expand, trajectory_mode, radio)
            self.assertEqual(0, rc)
            self.sim.disconnected = True
            self.sim.transport_error_code = -1
            return -1

        self.sim.rm_movej_canfd = drop_first_canfd_ack
        try:
            p2 = self.teach.dispatch("play", {"name": "ack_drop_take", "confirm_motion": True})
            st2, res2 = self._wait_action(p2["action_id"])
        finally:
            self.sim.rm_movej_canfd = orig_canfd

        self.assertEqual("error", st2)
        self.assertEqual("unknown", res2.get("stop_state"))
        self.assertTrue(self.teach.dispatch("info", {})["arm_reserved"])
        self.assertFalse(self.sdk.exclusive_client().acquire(blocking=False))

        self.sim.disconnected = False
        s2 = self.teach.dispatch("stop_motion", {})
        st_s2, res_s2 = self._wait_action(s2["action_id"])
        self.assertEqual("completed", st_s2, res_s2)
        self.assertFalse(self.teach.dispatch("info", {})["arm_reserved"])

    def test_stop_motion_during_active_playback_preserves_ownership_and_stops_cleanly(self):
        self._record_sample_take("stop_mid_play", duration_s=0.45)
        start_pose = self.teach.store.samples("stop_mid_play")["points"][0]["joints_deg"]
        self.sim.joints = list(start_pose)

        play_resp = self.teach.dispatch(
            "play",
            {"name": "stop_mid_play", "speed": "0.25x", "confirm_motion": True},
        )
        time.sleep(0.1)
        stop_resp = self.teach.dispatch("stop_motion", {})

        st_stop, res_stop = self._wait_action(stop_resp["action_id"], timeout=5.0)
        self.assertEqual("completed", st_stop, res_stop)
        self.assertEqual("stopped", res_stop["stop_state"])

        st_play, res_play = self._wait_action(play_resp["action_id"], timeout=5.0)
        self.assertEqual("cancelled", st_play, res_play)
        self.assertEqual("ready", self.teach.dispatch("info", {})["state"])
        self.assertFalse(self.teach.dispatch("info", {})["arm_reserved"])

    def test_teach_does_not_interfere_with_colleague_weigh_card_during_interrupt_hooks(self):
        # Simulate colleague's WeighPlugin holding exclusive arm ownership.
        weigh_client = self.sdk.exclusive_client()
        self.assertTrue(weigh_client.acquire(blocking=False))
        try:
            info = self.teach.dispatch("info", {})
            self.assertFalse(info["arm_reserved"])
            self.assertTrue(info["arm_reserved_by_other"])

            cmd_before = len(self.sim.commands)
            with self.assertRaisesRegex(RuntimeError, "another arm operation is active"):
                self.teach.dispatch("start_trajectory", {"name": "blocked_by_weigh", "confirm_motion": True})

            # Agent Core fans out on_interrupt_motion / on_interrupt_all to teach.stop_motion while weigh owns the arm.
            stop_resp = self.teach.dispatch("stop_motion", {})
            st, res = self._wait_action(stop_resp["action_id"], timeout=3.0)
            self.assertEqual("completed", st, res)
            self.assertTrue(res["already_idle"])
            self.assertEqual("idle", res["stop_state"])
            self.assertEqual("teach_idle_arm_owned_by_other_card", res["reason"])

            # Verify teach issued ZERO motion/stop SDK commands while weigh owned the arm.
            writes = [
                c[0]
                for c in self.sim.commands[cmd_before:]
                if c[0] in ("rm_set_arm_slow_stop", "rm_stop_drag_teach", "rm_start_drag_teach", "rm_movej", "rm_movej_canfd")
            ]
            self.assertEqual([], writes)
            # Verify weigh still holds exclusive ownership and can execute its own commands cleanly.
            self.assertEqual(0, weigh_client.command("rm_set_arm_slow_stop"))
        finally:
            weigh_client.release()

        self.assertFalse(self.teach.dispatch("info", {})["arm_reserved_by_other"])

    def test_brisk_drag_plays_smoothly_within_verified_speed_tiers_and_rejects_unverified_tiers(self):
        # Construct a brisk drag trajectory matching real-hardware test_real_04 / test_real_03 peaks
        # (J5 speed ~75 deg/s, raw accel ~780 deg/s^2 at 1x).
        points = []
        q5 = 0.0
        v5 = 0.0
        for idx in range(16):
            # Smooth brisk S-flick on J5 peaking above 750 deg/s^2 at 1x
            target_v = 75.0 * (1.0 if 3 <= idx <= 9 else 0.0)
            dv = max(-3.9, min(3.9, (target_v - v5)))
            v5 += dv
            if idx > 0:
                q5 += v5 * 0.05
            points.append({"time_ms": idx * SAMPLE_MS, "joints_deg": [0.0, 15.0, 0.0, -45.0, round(q5, 4), 30.0, 0.0]})

        rec = self.teach.store.create("brisk_real_drag", "127.0.0.1:8080")
        samples_path = self.teach.store._directory("brisk_real_drag") / "samples.json"
        payload = {
            "version": 1,
            "robot_model": "rm75-6f-v",
            "arm_dof": 7,
            "sample_ms": SAMPLE_MS,
            "points": points,
        }
        samples_path.write_text(json.dumps(payload), encoding="utf-8")
        rec.update(
            state="recorded",
            end_reason="stop_trajectory",
            point_count=len(points),
            duration_s=round((len(points) - 1) * SAMPLE_MS / 1000.0, 3),
            samples_sha256=hashlib.sha256(samples_path.read_bytes()).hexdigest(),
        )
        self.teach.store.save(rec)

        # Unverified >1x tiers must be rejected upfront until measured on hardware
        for unsupported in ("1.5x", "2x"):
            with self.assertRaisesRegex(ValueError, "speed must be one of"):
                self.teach.dispatch("play", {"name": "brisk_real_drag", "speed": unsupported, "confirm_motion": True})

        # Also test raw 0.001 RPM/s firmware unit conversion (100000 -> 600 deg/s^2) on drive_max_acc
        self.sim.drive_max_acc = [100000.0, 100000.0, 125000.0, 125000.0, 125000.0, 125000.0, 125000.0]

        for tier in ("0.5x", "1x"):
            self.sim.joints = list(points[0]["joints_deg"])
            resp = self.teach.dispatch(
                "play",
                {"name": "brisk_real_drag", "speed": tier, "confirm_motion": True},
            )
            st, res = self._wait_action(resp["action_id"], timeout=8.0)
            self.assertEqual("completed", st, (tier, res))
            self.assertLessEqual(res["final_max_error_deg"], 0.5)
            for a, b in zip(self.sim.joints, points[-1]["joints_deg"]):
                self.assertAlmostEqual(a, b, delta=0.5)

    def test_resume_refreshes_rate_clamped_and_min_scheduled_rate(self):
        # First half has a fast spike (clamped at 1x); second half is gentle (unclamped at 1x).
        points = []
        q5 = 0.0
        for idx in range(24):
            if 2 <= idx <= 6:
                q5 += 6.0  # 120 deg/s > 30% of 225 deg/s (67.5 deg/s) -> clamped in first half
            elif idx >= 10:
                q5 += 0.3  # 6 deg/s -> completely unclamped in second half
            points.append([0.0, 15.0, 0.0, -45.0, q5, 30.0, 0.0])

        playback = ServoPlayback(
            "split_pace",
            points,
            1.0,
            {"max_speed_deg_s": [54.0, 54.0, 67.5, 67.5, 67.5, 67.5, 67.5], "max_accel_deg_s2": [300.0] * 7},
        )
        self.assertTrue(playback.rate_clamped)
        self.assertLess(playback.min_scheduled_rate, 0.9)

        # Resume from the gentle second half -> clamping metadata must refresh to reflect resumed plan
        playback.position_ms = 12 * SAMPLE_MS
        playback.replan_from_here()
        self.assertFalse(playback.rate_clamped)
        self.assertAlmostEqual(1.0, playback.min_scheduled_rate, places=3)


if __name__ == "__main__":
    unittest.main()
