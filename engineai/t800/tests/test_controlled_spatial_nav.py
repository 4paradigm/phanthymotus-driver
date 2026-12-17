"""T800 controlled_spatial navigation offline tests.

Navigation is an odometry closed-loop on top of the loco velocity stream
(no vendor Nav2 on T800). These tests drive the loop with a simulated
robot that advances along commanded velocities and replays odometry,
so arrival / cancel / stall / error paths run entirely offline.
"""

import importlib.util
import math
import sys
import threading
import time
import unittest
from pathlib import Path


TESTS = Path(__file__).resolve().parent
ROOT = TESTS.parent
sys.path.insert(0, str(TESTS))
sys.path.insert(0, str(ROOT))

from test_device_contract import FakeRos, load_device, odometry_message  # noqa: E402

device = load_device()


class NotifyRecorder:
    """Captures ACP completion callbacks; the real transport stays untouched."""

    def __init__(self):
        self.calls = []
        self.event = threading.Event()

    def __call__(self, tool, action_id, status, result, timeout):
        self.calls.append((tool, action_id, status, dict(result), timeout))
        self.event.set()

    def statuses(self, action_id=None):
        return [c[2] for c in self.calls if action_id is None or c[1] == action_id]


class SimulatedLocomotion:
    """Fake loco card: records move commands and advances the odometry pose."""

    def __init__(self, spatial, advance_pose=True):
        self._spatial = spatial
        self._advance_pose = advance_pose
        self.moves = []
        self.halt_count = 0
        self.reject_error = None
        self.lock = threading.Lock()
        self._stamp = 0.0

    def claim_navigation(self, cancel):
        self.owner = cancel
        return True

    def release_navigation(self, cancel):
        self.owner = None

    def navigation_step(self, args, cancel, expires):
        assert self.owner is cancel
        return self.dispatch("move", args)

    def dispatch(self, action, args):
        if action == "move":
            with self.lock:
                self.moves.append(dict(args))
                error = self.reject_error
                self.reject_error = None
            if error:
                return {"error": error}
            if self._advance_pose:
                self._advance(args)
            return {"state": "completed"}
        if action == "stop_move":
            return {"state": "stopped"}
        return {"error": f"unknown action: {action}"}

    def halt(self):
        self.halt_count += 1
        return {"state": "stopped"}

    def _advance(self, args):
        duration = float(args["duration"])
        vx, vy, vyaw = args["vx"], args["vy"], args["vyaw"]
        pose = self._spatial._fresh_pose() or {"x": 0.0, "y": 0.0, "yaw": 0.0}
        yaw = (pose["yaw"] + vyaw * duration + math.pi) % (2 * math.pi) - math.pi
        x = pose["x"] + vx * math.cos(yaw) * duration - vy * math.sin(yaw) * duration
        y = pose["y"] + vx * math.sin(yaw) * duration + vy * math.cos(yaw) * duration
        self.publish_pose(x, y, yaw)

    def publish_pose(self, x, y, yaw):
        quaternion = (0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2))
        with self.lock:
            self._stamp = max(time.monotonic(), self._stamp + 0.01)
            stamp = self._stamp
        self._spatial._on_odometry(odometry_message(x=x, y=y, quaternion=quaternion, stamp=stamp))


class ControlledSpatialNavigationTests(unittest.TestCase):
    def setUp(self):
        import tempfile

        self._tmp = tempfile.TemporaryDirectory()
        self.notifier = NotifyRecorder()
        self._original_notify = device._notify_acp_completion
        device._notify_acp_completion = self.notifier

    def tearDown(self):
        device._notify_acp_completion = self._original_notify
        spatial = getattr(self, "spatial", None)
        if spatial is not None:
            spatial.stop_nav()
            spatial.stop()
        self._tmp.cleanup()

    def make_spatial(self, locomotion=None, **overrides):
        base = Path(self._tmp.name)
        config = {
            "map_save_dir": str(base / "maps"),
            "db_path": str(base / "mapping.db"),
            "nav_loop_interval_s": 0.01,
            "nav_step_duration_s": 0.2,
        }
        config.update(overrides)
        self.spatial = device.ControlledSpatialPlugin(
            config, "robot", FakeRos(), locomotion=locomotion
        )
        if locomotion is not None:
            locomotion._spatial = self.spatial
        return self.spatial

    def wait_for_navigation_end(self, timeout=15.0):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if not self.spatial.nav_active() and self.notifier.event.is_set():
                return True
            time.sleep(0.02)
        return False

    # ── Tool schema ──────────────────────────────────────────────────

    def test_tool_schema_declares_navigation_surface(self):
        spatial = self.make_spatial()
        schema = spatial.get_tool()["inputSchema"]
        enum = schema["properties"]["action"]["enum"]
        for action in ("navigate_to_tag", "navigate_to_pose", "stop_nav", "get_pose"):
            self.assertIn(action, enum)
        completion = schema["x-completion"]
        self.assertEqual(["navigate_to_tag", "navigate_to_pose"], completion["actions"])
        self.assertEqual(195, completion["timeout"])
        self.assertEqual(
            {"on_interrupt_motion": {"action": "stop_nav"}}, schema["x-hooks"]
        )
        properties = schema["properties"]
        for action in ("navigate_to_tag", "navigate_to_pose"):
            for parameter in schema["x-action-params"][action]["params"]:
                self.assertIn(parameter, properties, f"{action}.{parameter}")

    # ── Guard conditions ─────────────────────────────────────────────

    def test_navigate_requires_active_map(self):
        spatial = self.make_spatial(locomotion=SimulatedLocomotion(None))
        result = spatial.dispatch("navigate_to_pose", {"x": 1.0, "y": 0.0, "yaw": 0.0})
        self.assertIn("error", result)
        self.assertEqual(
            "no active map; call start_mapping or load_map first", result["error"]
        )

    def test_navigate_requires_locomotion_card(self):
        spatial = self.make_spatial(locomotion=None)
        spatial._active_map = "map"
        result = spatial.dispatch("navigate_to_pose", {"x": 1.0, "y": 0.0, "yaw": 0.0})
        self.assertIn("error", result)
        self.assertIn("locomotion card is disabled", result["error"])

    def test_navigate_blocked_while_mapping(self):
        spatial = self.make_spatial(locomotion=SimulatedLocomotion(None))
        spatial._active_map = "map"
        spatial._is_mapping = True
        result = spatial.dispatch("navigate_to_pose", {"x": 1.0, "y": 0.0, "yaw": 0.0})
        self.assertIn("cannot navigate while mapping", result["error"])

    def test_navigate_rejects_unknown_tag(self):
        spatial = self.make_spatial(locomotion=SimulatedLocomotion(None))
        spatial._active_map = "map"
        self.assertEqual(
            {"error": "tag_name is required"},
            spatial.dispatch("navigate_to_tag", {"tag_name": None}),
        )
        result = spatial.dispatch("navigate_to_tag", {"tag_name": "missing"})
        self.assertIn("not found", result["error"])
        self.assertEqual([], result["available"])

    def test_navigate_rejects_second_navigation_while_active(self):
        locomotion = SimulatedLocomotion(None)
        spatial = self.make_spatial(locomotion=locomotion, navigation_timeout_s=30)
        spatial._active_map = "map"
        locomotion.publish_pose(0.0, 0.0, 0.0)
        first = spatial.dispatch("navigate_to_pose", {"x": 6.0, "y": 0.0, "yaw": 0.0})
        self.assertEqual("navigating", first["status"])
        try:
            second = spatial.dispatch("navigate_to_pose", {"x": 1.0, "y": 0.0, "yaw": 0.0})
            self.assertIn("navigation already active", second["error"])
            self.assertEqual(first["action_id"], second["action_id"])
        finally:
            spatial.stop_nav()
            self.assertTrue(self.wait_for_navigation_end())

    # ── Happy paths ──────────────────────────────────────────────────

    def test_navigate_to_pose_completes(self):
        locomotion = SimulatedLocomotion(None)
        spatial = self.make_spatial(locomotion=locomotion)
        spatial._active_map = "map"
        locomotion.publish_pose(0.0, 0.0, 0.0)
        result = spatial.dispatch("navigate_to_pose", {"x": 2.0, "y": 0.0, "yaw": 0.0})
        self.assertEqual("navigating", result["status"])
        self.assertTrue(result["action_id"].startswith("t800_nav_"))
        self.assertTrue(self.wait_for_navigation_end())
        statuses = self.notifier.statuses(result["action_id"])
        self.assertEqual(["completed"], statuses)
        final = spatial._last_navigation
        self.assertEqual("completed", final["status"])
        self.assertLessEqual(final["distance"], 0.30)
        self.assertGreater(locomotion.halt_count, 0)
        # 每一步都是限幅内的身体系速度指令
        for move in locomotion.moves:
            self.assertLessEqual(move["vx"], 0.5)
            self.assertLessEqual(abs(move["vyaw"]), 0.6)

    def test_navigate_to_tag_completes(self):
        locomotion = SimulatedLocomotion(None)
        spatial = self.make_spatial(locomotion=locomotion)
        spatial._active_map = "map"
        locomotion.publish_pose(1.5, 0.4, 0.5)
        tagged = spatial.dispatch("tag_place", {"name": "dock", "description": "charging dock"})
        self.assertEqual("tagged", tagged["status"])
        locomotion.publish_pose(0.0, 0.0, 0.0)
        result = spatial.dispatch("navigate_to_tag", {"tag_name": "dock", "speed": 0.5})
        self.assertEqual("navigating", result["status"])
        self.assertEqual({"x": 1.5, "y": 0.4, "yaw": 0.5}, result["target"])
        self.assertTrue(self.wait_for_navigation_end())
        self.assertEqual(["completed"], self.notifier.statuses(result["action_id"]))

    def test_get_pose_returns_fresh_odometry(self):
        spatial = self.make_spatial()
        missing = spatial.dispatch("get_pose", {})
        self.assertIn("error", missing)
        pose = {"x": 0.4, "y": -0.2, "yaw": 1.1}
        quaternion = (0.0, 0.0, math.sin(pose["yaw"] / 2), math.cos(pose["yaw"] / 2))
        spatial._on_odometry(odometry_message(
            x=pose["x"], y=pose["y"], quaternion=quaternion,
        ))
        result = spatial.dispatch("get_pose", {})
        self.assertEqual(pose["x"], result["pose"]["x"])
        self.assertEqual(pose["y"], result["pose"]["y"])
        self.assertAlmostEqual(pose["yaw"], result["pose"]["yaw"], places=2)

    # ── Cancel / interrupt / failure paths ───────────────────────────

    def test_stop_nav_cancels_navigation(self):
        locomotion = SimulatedLocomotion(None)
        spatial = self.make_spatial(locomotion=locomotion)
        spatial._active_map = "map"
        locomotion.publish_pose(0.0, 0.0, 0.0)
        result = spatial.dispatch("navigate_to_pose", {"x": 10.0, "y": 0.0, "yaw": 0.0})
        self.assertEqual("navigating", result["status"])
        self.assertTrue(spatial.nav_active())
        stopping = spatial.dispatch("stop_nav", {})
        self.assertEqual("canceling", stopping["state"])
        self.assertEqual(result["action_id"], stopping["action_id"])
        self.assertTrue(self.wait_for_navigation_end())
        self.assertEqual(["cancelled"], self.notifier.statuses(result["action_id"]))
        self.assertEqual(locomotion.halt_count, 1)
        self.assertEqual({"state": "idle"}, spatial.dispatch("stop_nav", {}))

    def test_motion_interrupt_group_cancels_navigation(self):
        locomotion = SimulatedLocomotion(None)
        spatial = self.make_spatial(locomotion=locomotion)
        spatial._active_map = "map"
        locomotion.publish_pose(0.0, 0.0, 0.0)
        result = spatial.dispatch("navigate_to_pose", {"x": 10.0, "y": 0.0, "yaw": 0.0})
        group = device.MotionInterruptGroup()
        group.register("controlled_spatial", spatial.stop_nav, spatial.nav_active)
        try:
            self.assertEqual(["controlled_spatial"], group.blocking_outputs())
            group.interrupt()
            self.assertTrue(self.wait_for_navigation_end())
            self.assertEqual(["cancelled"], self.notifier.statuses(result["action_id"]))
        finally:
            spatial.stop_nav()

    def test_loco_rejection_aborts_navigation_with_error(self):
        locomotion = SimulatedLocomotion(None)
        spatial = self.make_spatial(locomotion=locomotion)
        spatial._active_map = "map"
        locomotion.publish_pose(0.0, 0.0, 0.0)
        locomotion.reject_error = "move requires motion state in walk states"
        result = spatial.dispatch("navigate_to_pose", {"x": 2.0, "y": 0.0, "yaw": 0.0})
        self.assertTrue(self.wait_for_navigation_end())
        self.assertEqual(["error"], self.notifier.statuses(result["action_id"]))
        self.assertIn("loco rejected navigation step", spatial._last_navigation["error"])
        self.assertGreater(locomotion.halt_count, 0)

    def test_stalled_navigation_reports_error(self):
        locomotion = SimulatedLocomotion(None, advance_pose=False)
        spatial = self.make_spatial(
            locomotion=locomotion, nav_stall_timeout_s=0.3, nav_pose_fresh_s=10.0
        )
        spatial._active_map = "map"
        locomotion.publish_pose(0.0, 0.0, 0.0)
        result = spatial.dispatch("navigate_to_pose", {"x": 3.0, "y": 0.0, "yaw": 0.0})
        self.assertTrue(self.wait_for_navigation_end())
        self.assertEqual(["error"], self.notifier.statuses(result["action_id"]))
        self.assertIn("stalled", spatial._last_navigation["error"])

    def test_single_or_replayed_odometry_never_completes(self):
        loco = SimulatedLocomotion(None, advance_pose=False)
        spatial = self.make_spatial(locomotion=loco, nav_pose_fresh_s=0.12)
        spatial._active_map = "map"
        spatial._on_odometry(odometry_message(stamp=10))
        result = spatial.dispatch("navigate_to_pose", {"x": 0, "y": 0, "yaw": 0})
        spatial._on_odometry(odometry_message(stamp=10))
        spatial._on_odometry(odometry_message(stamp=9))
        self.assertTrue(self.wait_for_navigation_end())
        self.assertEqual(["error"], self.notifier.statuses(result["action_id"]))
        self.assertIn("stale", spatial._last_navigation["error"])

    def test_stop_error_is_not_arrival(self):
        loco = SimulatedLocomotion(None)
        spatial = self.make_spatial(locomotion=loco)
        spatial._active_map = "map"
        loco.publish_pose(0, 0, 0)
        loco.halt = lambda: {"state": "error", "error": "brake failed"}
        result = spatial.dispatch("navigate_to_pose", {"x": 0, "y": 0, "yaw": 0})
        self.assertTrue(self.wait_for_navigation_end())
        self.assertEqual(["error"], self.notifier.statuses(result["action_id"]))
        self.assertIn("brake failed", spatial._last_navigation["error"])

    def test_invalid_speeds_and_pose_cannot_start_motion(self):
        loco = SimulatedLocomotion(None)
        spatial = self.make_spatial(locomotion=loco)
        spatial._active_map = "map"
        for speed in (False, -1, 0, 1, "0.5", math.nan, math.inf):
            result = spatial.dispatch("navigate_to_pose", dict(x=1, y=0, yaw=0, speed=speed))
            self.assertIn("error", result)
        spatial._on_odometry(odometry_message(stamp=0))
        self.assertIsNone(spatial._fresh_pose())
        spatial._on_odometry(odometry_message(x=math.nan))
        self.assertIsNone(spatial._fresh_pose())
        self.assertEqual([], loco.moves)

    def test_real_loco_stops_synchronously_and_rejects_competing_moves(self):
        from unittest.mock import Mock
        from test_device_contract import CONFIG
        loco = device.LocomotionPlugin(CONFIG, "robot", FakeRos(),
                                       Mock(current_motion=Mock(return_value=("walk", None))))
        loco.start()
        self.addCleanup(loco.stop)
        spatial = self.make_spatial(locomotion=loco, nav_step_duration_s=2)
        spatial._active_map = "map"
        spatial._on_odometry(odometry_message())
        goal = dict(x=2, y=0, yaw=0)
        loco.dispatch("move", {"vx": .1, "duration": -1})
        self.assertIn("error", spatial.dispatch("navigate_to_pose", goal))
        self.assertTrue(loco.motion_active())
        loco.halt()
        result = spatial.dispatch("navigate_to_pose", goal)
        deadline = time.monotonic() + .5
        while not loco.motion_active() and time.monotonic() < deadline:
            time.sleep(.005)
        self.assertTrue(loco.motion_active())
        self.assertIn("error", loco.dispatch("move", {"vx": .2, "duration": -1}))
        # Invalid manual command while navigation owns loco must be rejected without halting navigation.
        self.assertIn("error", loco.dispatch("move", {"vx": 999, "duration": 1}))
        self.assertIn("error", loco.dispatch("unknown_action", {}))
        self.assertTrue(spatial.nav_active())
        self.assertIn("error", spatial.dispatch("start_mapping", {"map_name": "new"}))
        spatial.stop_nav()
        self.assertFalse(loco.motion_active())
        self.assertEqual([0., 0.], loco._publisher.messages[-1].linear_velocity)
        self.assertTrue(self.wait_for_navigation_end())
        self.assertEqual(["cancelled"], self.notifier.statuses(result["action_id"]))
        self.assertFalse(loco.motion_active())

    def test_stop_action_returns_idle_and_clamps_to_loco_limits(self):
        loco = SimulatedLocomotion(None)
        loco._limits = (0.2555, 0.3, 0.2555)
        spatial = self.make_spatial(locomotion=loco, nav_max_turn_rad_s=0.6)
        spatial._active_map = "map"
        loco.publish_pose(0.0, 0.0, 0.0)
        started = spatial.dispatch("navigate_to_pose", {"x": 2.0, "y": 1.0, "yaw": 0.0, "speed": 0.7})
        self.assertEqual("navigating", started["status"])
        self.assertEqual(0.2555, started["speed_cap_m_s"])
        self.assertEqual({"state": "idle"}, spatial.dispatch("stop", {}))
        self.assertTrue(self.wait_for_navigation_end())
        self.assertEqual(["cancelled"], self.notifier.statuses(started["action_id"]))
        for move in loco.moves:
            self.assertLessEqual(move["vx"], 0.2555)
            self.assertLessEqual(abs(move["vyaw"]), 0.2555)

    def test_halt_stops_navigation_without_tearing_down_plugin(self):
        loco = SimulatedLocomotion(None)
        spatial = self.make_spatial(locomotion=loco)
        spatial._active_map = "map"
        loco.publish_pose(0.0, 0.0, 0.0)
        started = spatial.dispatch("navigate_to_pose", {"x": 5.0, "y": 0.0, "yaw": 0.0})
        halted = spatial.halt()
        self.assertEqual("canceling", halted["state"])
        self.assertTrue(self.wait_for_navigation_end())
        self.assertEqual(["cancelled"], self.notifier.statuses(started["action_id"]))
        self.assertEqual({"state": "ready"}, spatial.dispatch("start", {}))

    def test_retry_brake_clears_transient_stop_error(self):
        loco = SimulatedLocomotion(None)
        spatial = self.make_spatial(locomotion=loco)
        spatial._active_map = "map"
        loco.publish_pose(0.0, 0.0, 0.0)
        attempts = iter([{"state": "error", "error": "transient"}, {"state": "stopped"}])
        loco.halt = lambda: next(attempts)
        started = spatial.dispatch("navigate_to_pose", {"x": 5.0, "y": 0.0, "yaw": 0.0})
        first_stop = spatial.dispatch("stop_nav", {})
        self.assertEqual("error", first_stop["state"])
        self.assertTrue(self.wait_for_navigation_end())
        self.assertEqual(["cancelled"], self.notifier.statuses(started["action_id"]))

    def test_navigation_times_out(self):
        locomotion = SimulatedLocomotion(None, advance_pose=False)
        spatial = self.make_spatial(
            locomotion=locomotion, navigation_timeout_s=0.3, nav_pose_fresh_s=10.0,
            nav_stall_timeout_s=30.0,
        )
        spatial._active_map = "map"
        locomotion.publish_pose(0.0, 0.0, 0.0)
        result = spatial.dispatch("navigate_to_pose", {"x": 3.0, "y": 0.0, "yaw": 0.0})
        self.assertTrue(self.wait_for_navigation_end())
        self.assertEqual(["error"], self.notifier.statuses(result["action_id"]))
        self.assertIn("timed out", spatial._last_navigation["error"])


if __name__ == "__main__":
    unittest.main()
