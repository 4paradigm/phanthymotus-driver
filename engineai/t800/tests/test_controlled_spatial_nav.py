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

    def __init__(self, spatial, advance_pose=True, limits=(2.0, 1.0, 2.0)):
        self._spatial = spatial
        self._advance_pose = advance_pose
        self._limits = tuple(limits)
        self.moves = []
        self.halt_count = 0
        self.reject_error = None
        self.lock = threading.Lock()
        self._stamp = 0.0

    def speed_limits(self):
        return self._limits

    def can_tag_pose(self, received_at):
        return received_at > 0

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
            return {"state": "running"}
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
        self.assertEqual(["navigate_to_tag", "navigate_to_pose", "relocalize"], completion["actions"])
        self.assertEqual(195, completion["timeout"])
        self.assertEqual("base", schema["x-resource"])
        self.assertEqual(
            {"on_interrupt_motion": {"action": "stop_nav"}}, schema["x-hooks"]
        )
        properties = schema["properties"]
        for action in ("navigate_to_tag", "navigate_to_pose"):
            for parameter in schema["x-action-params"][action]["params"]:
                self.assertIn(parameter, properties, f"{action}.{parameter}")
        with self.assertRaisesRegex(ValueError, "exceed nav_loop_interval_s"):
            device.ControlledSpatialPlugin(
                {
                    "map_save_dir": str(Path(self._tmp.name) / "bad_maps"),
                    "db_path": str(Path(self._tmp.name) / "bad.db"),
                    "nav_step_duration_s": 0.05,
                    "nav_loop_interval_s": 0.05,
                },
                "robot",
                FakeRos(),
            )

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
        # Return continuously, without simulating an odometry origin jump.
        for i in range(9, -1, -1):
            locomotion.publish_pose(.15*i, .04*i, .05*i)
        result = spatial.dispatch("navigate_to_tag", {"tag_name": "dock", "speed": 0.5})
        self.assertEqual("navigating", result["status"])
        self.assertEqual({"x": 1.5, "y": 0.4, "yaw": 0.5}, result["target"])
        self.assertTrue(self.wait_for_navigation_end())
        self.assertEqual(["completed"], self.notifier.statuses(result["action_id"]))

    def _start_tag(self, loco, x, yaw, *, speed=.2, **config):
        spatial = self.make_spatial(locomotion=loco, **config)
        spatial._active_map = "map"
        spatial._db.add_poi(name="goal", map_name="map", description="",
                            x=x, y=0., z=0., yaw=yaw)
        loco.publish_pose(0., 0., 0.)
        result = spatial.dispatch("navigate_to_tag", {"tag_name": "goal", "speed": speed})
        self.assertEqual("navigating", result["status"])
        return result["action_id"]

    def test_tag_terminal_commands_clear_simulated_dead_zones_without_relaxing_goal(self):
        class DeadZoneLoco(SimulatedLocomotion):
            def _advance(self, args):
                args = dict(args)
                if abs(args["vx"]) < .17:
                    args["vx"] = 0.
                if abs(args["vyaw"]) < .33:
                    args["vyaw"] = 0.
                super()._advance(args)

        loco = DeadZoneLoco(None)
        action = self._start_tag(loco, .331, -2.4, nav_stall_timeout_s=.4)
        self.assertTrue(self.wait_for_navigation_end(2))
        self.assertEqual(["completed"], self.notifier.statuses(action))
        self.assertEqual([.2], [m["vx"] for m in loco.moves if m["vx"]])
        turns = [m for m in loco.moves if m["vyaw"]]
        self.assertTrue(turns)
        self.assertTrue(all(m["vx"] == 0 and -.6 <= m["vyaw"] <= -.35 for m in turns))
        pose = self.spatial._last_navigation["pose"]
        self.assertLessEqual(math.hypot(.331 - pose["x"], pose["y"]), .30)
        self.assertLessEqual(abs(-2.4 - pose["yaw"]), .15)
        self.assertEqual(1, loco.halt_count)

    def test_hall_tag_2_crosses_position_gate_then_turns_to_saved_yaw(self):
        # Start at the measured stall pose. No response at <= 0.20 m/s
        # is a regression scenario, not a calibrated hardware threshold.
        class SlowStride(SimulatedLocomotion):
            def _advance(self, args):
                if args["vx"] <= .20:
                    args = dict(args, vx=0.)
                # Integrate one controller tick, not the whole watchdog lease.
                super()._advance(dict(args, duration=.05))

        loco = SlowStride(None)
        spatial = self.make_spatial(loco, nav_stall_timeout_s=.4, nav_step_duration_s=.5)
        spatial._active_map = "hall"
        goal = dict(x=-9.142829, y=-10.601282, yaw=-.7784)
        spatial._db.add_poi(name="2", map_name="hall", description="", z=0., **goal)
        loco.publish_pose(-8.995002, -10.900914, 1.860684)
        result = spatial.dispatch("navigate_to_tag", {"tag_name": "2"})
        self.assertTrue(self.wait_for_navigation_end(2))
        self.assertEqual(["completed"], self.notifier.statuses(result["action_id"]))
        self.assertGreater(loco.moves[0]["vx"], .20)
        self.assertEqual(0., loco.moves[0]["vyaw"])
        first_turn = next(i for i, cmd in enumerate(loco.moves) if cmd["vyaw"])
        approach_cmds = [cmd for cmd in loco.moves[:first_turn] if cmd["vx"] > 0.]
        brake_cmds = [cmd for cmd in loco.moves[:first_turn] if cmd["vx"] == 0.]
        self.assertTrue(approach_cmds)
        self.assertTrue(brake_cmds)
        self.assertTrue(all(cmd["vx"] <= .30 and cmd["vyaw"] == 0. for cmd in approach_cmds))
        self.assertTrue(all(cmd["vy"] == 0. and cmd["vyaw"] == 0. for cmd in brake_cmds))
        self.assertTrue(all(cmd["vx"] == cmd["vy"] == 0. and -.6 <= cmd["vyaw"] <= 0.
                            for cmd in loco.moves[first_turn:]))
        end = spatial._last_navigation["pose"]
        self.assertLessEqual(math.hypot(goal["x"] - end["x"], goal["y"] - end["y"]), .30)
        self.assertLessEqual(abs(goal["yaw"] - end["yaw"]), .15)
        self.assertEqual(1, loco.halt_count)

    def test_tag_approach_preserves_stride_without_accelerating_on_stall(self):
        loco = SimulatedLocomotion(None)

        def advance(args):
            pose = loco._spatial._fresh_pose()
            loco.publish_pose(min(.33, pose["x"] + .05), 0., 0.)

        loco._advance = advance
        action = self._start_tag(loco, .67, -2.64, speed=.50, nav_stall_timeout_s=.15)
        self.assertTrue(self.wait_for_navigation_end(2))
        self.assertEqual(["error"], self.notifier.statuses(action))
        self.assertIn("stalled", self.spatial._last_navigation["error"])
        speeds = [m["vx"] for m in loco.moves]
        self.assertEqual(sorted(speeds, reverse=True), speeds)
        self.assertAlmostEqual(.30, speeds[-1])
        self.assertTrue(all(m["vyaw"] == m["vy"] == 0. for m in loco.moves))
        self.assertEqual(1, loco.halt_count)

    def test_tag_stride_is_bounded_by_watchdog_lease(self):
        loco = SimulatedLocomotion(None, advance_pose=False)
        action = self._start_tag(loco, .334, -2.64, speed=.5,
                                 nav_step_duration_s=.6, nav_stall_timeout_s=.1)
        self.assertTrue(self.wait_for_navigation_end(2))
        self.assertEqual(["error"], self.notifier.statuses(action))
        self.assertTrue(loco.moves)
        self.assertTrue(all(m["vx"] == .25 and m["vyaw"] == 0. for m in loco.moves))
        self.assertEqual(1, loco.halt_count)

    def test_tag_frozen_yaw_inside_position_gate_is_not_success(self):
        loco = SimulatedLocomotion(None, advance_pose=False)
        action = self._start_tag(loco, .28, -2.64, speed=.5, nav_stall_timeout_s=.1)
        self.assertTrue(self.wait_for_navigation_end(2))
        self.assertEqual(["error"], self.notifier.statuses(action))
        self.assertIn("stalled", self.spatial._last_navigation["error"])
        self.assertTrue(loco.moves)
        self.assertTrue(all(m["vx"] == m["vy"] == 0. and m["vyaw"] == -.6
                            for m in loco.moves))
        self.assertEqual(1, loco.halt_count)

    def _check_turn_with_sway(self, distances, target_yaw):
        # Replay measured radial excursions. Integrate yaw from the actual
        # commands, with the path along +X so facing it would undo the turn.
        loco = SimulatedLocomotion(None)
        samples = iter(distances[1:])
        yaw = 0.

        def advance(args):
            nonlocal yaw
            yaw += .2 * args["vyaw"]
            distance = next(samples, .27)
            loco.publish_pose(distances[0] - distance, 0., yaw)

        loco._advance = advance
        action = self._start_tag(loco, distances[0], target_yaw, speed=.5)
        self.assertTrue(self.wait_for_navigation_end(2))
        self.assertEqual(["completed"], self.notifier.statuses(action))
        self.assertTrue(all(cmd["vx"] == cmd["vy"] == 0. for cmd in loco.moves))
        self.assertTrue(all(-.6 <= cmd["vyaw"] < 0. for cmd in loco.moves[:-1]),
                        [round(cmd["vyaw"], 3) for cmd in loco.moves])
        self.assertLessEqual(abs(target_yaw - yaw), .15)
        self.assertEqual(1, loco.halt_count)

    def test_hall_tag_2_turn_with_sway(self):
        self._check_turn_with_sway(
            [.297, .216, .255, .190, .293, .319, .327, .290, .314, .320, .291,
             .309, .334, .331, .394], -1.871)

    def test_hall_tag_3_turn_with_sway(self):
        self._check_turn_with_sway(
            [.267, .303, .301, .292, .256, .314, .337, .320, .335, .320, .327, .323],
            -2.241)

    def test_tag_alignment_outside_radius_holds_until_two_valid_samples(self):
        loco = SimulatedLocomotion(None)
        distances = iter([.32, .32, .29, .31, .29, .29])
        loco._advance = lambda args: loco.publish_pose(.29 - next(distances), 0., -.18)
        action = self._start_tag(loco, .29, -.20)
        self.assertTrue(self.wait_for_navigation_end(2))
        self.assertEqual(["completed"], self.notifier.statuses(action))
        self.assertEqual(6, len(loco.moves))
        self.assertTrue(all(m["vx"] == m["vy"] == m["vyaw"] == 0. for m in loco.moves[1:]))

    def test_tag_turn_continues_past_old_goal_distance_cutoff(self):
        # Hall tags 2, 5 and 6 all crossed 40 cm while yaw was improving.
        self._check_turn_with_sway(
            [.297, .194, .220, .220, .264, .318, .303, .334, .411, .401, .422,
             .416, .409, .38, .35, .33], -2.970)

    def test_tag_alignment_excess_translation_from_turn_start_aborts(self):
        loco = SimulatedLocomotion(None)
        # Even moving *towards* the goal is unexpected during a pure turn.
        positions = iter([.18, .36, .48])
        loco._advance = lambda args: loco.publish_pose(next(positions), 0., -.1 * len(loco.moves))
        action = self._start_tag(loco, .29, -1., nav_stall_timeout_s=.15)
        self.assertTrue(self.wait_for_navigation_end(2))
        self.assertEqual(["error"], self.notifier.statuses(action))
        self.assertIn("drift", self.spatial._last_navigation["error"])
        self.assertEqual(3, len(loco.moves))
        self.assertTrue(all(m["vx"] == m["vy"] == 0. for m in loco.moves))
        self.assertEqual(1, loco.halt_count)

    def test_tag_alignment_sway_cannot_mask_stalled_yaw(self):
        loco = SimulatedLocomotion(None)
        loco._advance = lambda args: loco.publish_pose(.08 if len(loco.moves) % 2 else 0., 0., 0.)
        action = self._start_tag(loco, .29, -1., nav_stall_timeout_s=.15, navigation_timeout_s=.6)
        self.assertTrue(self.wait_for_navigation_end(2))
        self.assertEqual(["error"], self.notifier.statuses(action))
        self.assertIn("stalled", self.spatial._last_navigation["error"])
        self.assertEqual(1, loco.halt_count)

    def test_tag_alignment_yaw_alone_cannot_complete_outside_radius(self):
        loco = SimulatedLocomotion(None)
        loco._advance = lambda args: loco.publish_pose(-.13, 0., .18)
        action = self._start_tag(loco, .29, .20, nav_stall_timeout_s=.15, navigation_timeout_s=.6)
        self.assertTrue(self.wait_for_navigation_end(2))
        self.assertEqual(["error"], self.notifier.statuses(action))
        self.assertIn("stalled", self.spatial._last_navigation["error"])
        self.assertGreater(loco.moves[0]["vyaw"], 0.)
        self.assertTrue(all(m["vx"] == m["vy"] == m["vyaw"] == 0. for m in loco.moves[1:]))
        self.assertEqual(1, loco.halt_count)

    def _shifted_turn(self, *, enabled=True, respond=True, limits=(2., 1., 2.), freeze=False):
        # Same turn geometry as the failed hall approach in a local frame:
        # 0.190 m before turning, 0.513 m after turning, shift about 0.416 m.
        loco = SimulatedLocomotion(None, limits=limits)
        x, y, yaw = -.142, .391, -2.859
        original = loco._advance
        fraction = 0.
        corrected = False

        def advance(cmd):
            nonlocal fraction, corrected
            if cmd["vyaw"]:
                fraction = min(1., fraction + .05)
            if cmd["vx"] or cmd["vy"]:
                if freeze:
                    return
                corrected = respond
            if corrected:
                original(cmd)
            else:
                loco.publish_pose(x * fraction, y * fraction, yaw * fraction)
        loco._advance = advance
        action = self._start_tag(
            loco, .190, -2.941, speed=.5, nav_arrival_radius_m=.40,
            nav_tag_recenter=enabled, nav_stall_timeout_s=2., navigation_timeout_s=3.)
        return loco, action

    def test_tag_recenter_returns_inside_radius_before_success(self):
        loco, action = self._shifted_turn()
        self.assertTrue(self.wait_for_navigation_end(4))
        self.assertEqual(["completed"], self.notifier.statuses(action))
        corrections = [m for m in loco.moves if m["vx"] or m["vy"]]
        self.assertTrue(corrections)
        for m in corrections:
            self.assertEqual(0., m["vyaw"])
            self.assertLessEqual(math.hypot(m["vx"], m["vy"]), .220001)
            self.assertLess(m["vx"], 0.)
            self.assertGreater(m["vy"], 0.)
        self.assertLessEqual(self.spatial._last_navigation["distance"], .40)
        self.assertEqual(1, loco.halt_count)

    def test_tag_recenter_blocked_is_bounded_and_never_claims_arrival(self):
        loco, action = self._shifted_turn(respond=False, limits=(.15, .10, .5))
        self.assertTrue(self.wait_for_navigation_end(4))
        self.assertEqual(["error"], self.notifier.statuses(action))
        corrections = [i for i, m in enumerate(loco.moves) if m["vx"] or m["vy"]]
        self.assertTrue(corrections)
        self.assertEqual(corrections, list(range(corrections[0], corrections[-1]+1)))
        for m in loco.moves:
            self.assertLessEqual(abs(m["vx"]), .15)
            self.assertLessEqual(abs(m["vy"]), .10)
        self.assertLess(len(corrections), 90)
        self.assertEqual(1, loco.halt_count)

    def test_tag_recenter_disabled_keeps_turn_only_contract(self):
        loco, action = self._shifted_turn(enabled=False)
        self.assertTrue(self.wait_for_navigation_end(4))
        self.assertEqual(["error"], self.notifier.statuses(action))
        self.assertTrue(all(m["vx"] == m["vy"] == 0. for m in loco.moves))

    def test_tag_recenter_lost_odometry_does_not_renew_motion(self):
        loco, action = self._shifted_turn(freeze=True)
        self.assertTrue(self.wait_for_navigation_end(3))
        self.assertEqual(["error"], self.notifier.statuses(action))
        self.assertIn("stale", self.spatial._last_navigation["error"])
        self.assertTrue(any(m["vy"] for m in loco.moves))
        self.assertEqual(1, loco.halt_count)

    def test_stop_nav_during_tag_recenter(self):
        loco, action = self._shifted_turn(respond=False)
        until = time.monotonic() + 2
        while not any(m["vy"] for m in loco.moves) and time.monotonic() < until:
            time.sleep(.005)
        self.assertTrue(any(m["vy"] for m in loco.moves))
        self.spatial.stop_nav()
        self.assertTrue(self.wait_for_navigation_end(2))
        self.assertEqual(["cancelled"], self.notifier.statuses(action))

    def test_tag_single_outliers_and_duplicate_stamps_do_not_trigger_correction(self):
        loco = SimulatedLocomotion(None)
        # Two isolated excursions. Repeated controller ticks without fresh
        # odometry must neither resume motion nor count as arrival.
        samples = iter([(-.02, 0.), None, (0., 0.), (0., .16), None, (0., 0.), (0., 0.)])
        def advance(args):
            sample = next(samples)
            if sample:
                loco.publish_pose(sample[0], 0., sample[1])
        loco._advance = advance
        action = self._start_tag(loco, .29, 0.)
        self.assertTrue(self.wait_for_navigation_end(2))
        self.assertEqual(["completed"], self.notifier.statuses(action))
        self.assertEqual(7, len(loco.moves))
        self.assertTrue(all(m["vx"] == m["vy"] == m["vyaw"] == 0 for m in loco.moves))

    def test_tag_persistent_drift_resumes_correction_with_loco_limits(self):
        loco = SimulatedLocomotion(None, limits=(.16, .1, .22))
        samples = iter([(-.03, 0.), (-.03, 0.), (0., .17), (0., .17), (0., .10), (0., .10)])
        def advance(args):
            x, yaw = next(samples)
            loco.publish_pose(x, 0., yaw)
        loco._advance = advance
        action = self._start_tag(loco, .29, 0.)
        self.assertTrue(self.wait_for_navigation_end(2))
        self.assertEqual(["completed"], self.notifier.statuses(action))
        self.assertEqual([0., 0., .16, 0., 0., 0.], [m["vx"] for m in loco.moves])
        self.assertEqual([0., 0., 0., 0., -.22, 0.], [m["vyaw"] for m in loco.moves])

    def test_tag_no_progress_near_goal_is_not_success(self):
        loco = SimulatedLocomotion(None, advance_pose=False)
        action = self._start_tag(loco, .31, 0., nav_stall_timeout_s=.1)
        self.assertTrue(self.wait_for_navigation_end(2))
        self.assertEqual(["error"], self.notifier.statuses(action))
        self.assertIn("stalled", self.spatial._last_navigation["error"])
        self.assertEqual(1, loco.halt_count)

    def test_pose_approach_keeps_original_proportional_control(self):
        loco = SimulatedLocomotion(None)
        spatial = self.make_spatial(locomotion=loco)
        spatial._active_map = "map"
        loco.publish_pose(0., 0., 0.)
        result = spatial.dispatch("navigate_to_pose", {"x": .32, "y": 0., "yaw": .18})
        self.assertTrue(self.wait_for_navigation_end(2))
        self.assertEqual(["completed"], self.notifier.statuses(result["action_id"]))
        self.assertAlmostEqual(.16, loco.moves[0]["vx"])
        self.assertAlmostEqual(.18, loco.moves[1]["vyaw"])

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

    def test_stop_nav_cancels_queued_navigation_before_dispatch(self):
        from concurrent.futures import ThreadPoolExecutor
        from unittest.mock import Mock
        from test_contracts import load_main_without_ros

        bundle_type = load_main_without_ros().T800DeviceBundle
        bundle = bundle_type.__new__(bundle_type)
        bundle._motion_events = None
        bundle._motion_gate = threading.Lock()
        group = bundle._motion_interrupt_group = device.MotionInterruptGroup()
        queued = threading.Event()
        original_ticket = group.motion_ticket

        def ticket(tool):
            value = original_ticket(tool)
            queued.set()
            return value

        group.motion_ticket = ticket
        spatial = self.make_spatial()
        spatial.dispatch = Mock(side_effect=lambda action, args: {"action": action})
        bundle._active_plugins = [spatial]
        with ThreadPoolExecutor(max_workers=1) as pool:
            with bundle._motion_gate:
                pending = pool.submit(bundle.dispatch, "controlled_spatial", {"action": "navigate_to_pose"})
                self.assertTrue(queued.wait(2))
                stopped = bundle.dispatch("controlled_spatial", {"action": "stop_nav"})
                self.assertEqual(stopped["action"], "stop_nav")
            self.assertEqual(pending.result(timeout=2).get("code"), "motion_cancelled")
        self.assertEqual([call.args[0] for call in spatial.dispatch.call_args_list], ["stop_nav"])
        retry = bundle.dispatch("controlled_spatial", {"action": "navigate_to_tag"})
        self.assertEqual(retry["action"], "navigate_to_tag")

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

    def test_map_save_does_not_block_motion_gate_or_interrupt(self):
        from unittest.mock import patch
        import numpy as np

        spatial = self.make_spatial()
        spatial.dispatch("start_mapping", {"map_name": "large"})
        spatial._point_chunks = [np.array([[1., 2., 3.]], dtype=np.float32)]
        writing = threading.Event()
        release = threading.Event()
        checked = threading.Event()
        saved, responses = [], []
        save = spatial._save_map

        def paused_save(*args):
            writing.set()
            release.wait(5)
            return save(*args)

        def check_gate():
            responses.append(spatial.nav_active())
            responses.append(spatial.dispatch("stop_nav", {}))
            responses.append(spatial.dispatch("start_mapping", {"map_name": "next"}))
            responses.append(spatial.dispatch("relocalize", {}))
            checked.set()

        with patch.object(spatial, "_save_map", side_effect=paused_save):
            writer = threading.Thread(target=lambda: saved.append(spatial.dispatch("stop_mapping", {})))
            probe = threading.Thread(target=check_gate)
            writer.start()
            try:
                self.assertTrue(writing.wait(2))
                probe.start()
                self.assertTrue(checked.wait(1), "motion gate waited for PCD disk I/O")
            finally:
                release.set()
                writer.join(3)
                if probe.ident is not None:
                    probe.join(3)
        self.assertEqual(responses[:2], [False, {"state": "idle"}])
        for result in responses[2:]:
            self.assertIn("mapping", result["error"])
        self.assertEqual(saved[0]["state"], "saved")
        self.assertEqual(spatial.dispatch("start_mapping", {"map_name": "next"})["state"], "mapping")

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

    def test_halt_exception_overrides_cancellation_in_acp(self):
        from unittest.mock import Mock
        loco = SimulatedLocomotion(None, advance_pose=False)
        spatial = self.make_spatial(locomotion=loco)
        spatial._active_map = "map"
        loco.publish_pose(0, 0, 0)
        loco.halt = Mock(side_effect=RuntimeError("zero publish failed"))
        started = spatial.dispatch("navigate_to_pose", {"x": 3., "y": 0., "yaw": 0.})
        stopped = spatial.dispatch("stop_nav", {})
        self.assertEqual(stopped["state"], "error")
        self.assertTrue(self.wait_for_navigation_end())
        self.assertEqual(self.notifier.statuses(started["action_id"]), ["error"])
        self.assertEqual(spatial._nav_stop_error, "zero publish failed")
        self.assertIn(spatial._nav_stop_error, self.notifier.calls[0][3]["error"])
        self.assertIsNone(loco.owner)

    def test_navigation_step_lease_is_clamped_to_remaining_pose_lifetime(self):
        from unittest.mock import Mock, patch
        from test_device_contract import CONFIG
        loco = device.LocomotionPlugin(CONFIG, "robot", FakeRos(),
                                       Mock(current_motion=Mock(return_value=("walk", None))))
        loco.start()
        self.addCleanup(loco.stop)
        cancel = threading.Event()
        self.assertTrue(loco.claim_navigation(cancel))
        self.addCleanup(loco.release_navigation, cancel)
        args = {"vx": .2, "vy": 0., "vyaw": 0., "duration": .5}
        # A 1 s observation lease has only 40 ms left at the point of dispatch.
        with patch.object(device, "time", Mock(monotonic=Mock(return_value=10.96))):
            step = loco.navigation_step(args, cancel, expires=11.)
        self.assertAlmostEqual(step["duration"], .04)
        self.assertAlmostEqual(step["stream"]["deadline"] - step["stream"]["started_at"], .04)
        with patch.object(device, "time", Mock(monotonic=Mock(return_value=11.))):
            rejected = loco.navigation_step(args, cancel, expires=11.)
        self.assertIn("expired", rejected["error"])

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
        competing = loco.dispatch("move", {"vx": .2, "duration": -1})
        self.assertIn("stop_nav", competing["error"])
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

    def test_real_loco_navigation_streams_continuously_without_mid_move_zeros_and_watchdog_stops(self):
        from unittest.mock import Mock
        from test_device_contract import CONFIG
        loco = device.LocomotionPlugin(CONFIG, "robot", FakeRos(),
                                       Mock(current_motion=Mock(return_value=("walk", None))))
        loco.start()
        self.addCleanup(loco.stop)
        spatial = self.make_spatial(locomotion=loco, nav_step_duration_s=0.12, nav_loop_interval_s=0.02)
        spatial._active_map = "map"
        pose = {"x": 0.0, "y": 0.0, "stamp": time.monotonic()}
        spatial._on_odometry(odometry_message(x=0.0, y=0.0, stamp=pose["stamp"]))

        orig_publish = loco._publisher.publish

        def advancing_publish(msg):
            orig_publish(msg)
            vx = float(msg.linear_velocity[0])
            if vx > 0.0:
                pose["x"] += 0.06
            pose["stamp"] = max(time.monotonic(), pose["stamp"] + 0.01)
            spatial._on_odometry(odometry_message(x=pose["x"], y=0.0, stamp=pose["stamp"]))

        loco._publisher.publish = advancing_publish
        result = spatial.dispatch("navigate_to_pose", {"x": 0.9, "y": 0.0, "yaw": 0.0})
        self.assertTrue(self.wait_for_navigation_end())
        self.assertEqual(["completed"], self.notifier.statuses(result["action_id"]))
        velocities = [list(m.linear_velocity) for m in loco._publisher.messages]
        self.assertEqual([0.0, 0.0], velocities[-1])
        first_nonzero = next(i for i, v in enumerate(velocities) if v[0] > 0.0)
        first_stop_after_move = next(
            i for i in range(first_nonzero, len(velocities)) if velocities[i] == [0.0, 0.0]
        )
        # 持续前进阶段内不得穿插零速度停顿包；首次归零后不得再重启前进。
        self.assertGreater(first_stop_after_move - first_nonzero, 5)
        self.assertTrue(all(v[0] == 0.0 for v in velocities[first_stop_after_move:]))

        # 短租约失联场景：不再续期时，看门狗到期后必须自动释放并发送零速度。
        cancel = threading.Event()
        self.assertTrue(loco.claim_navigation(cancel))
        try:
            step = loco.navigation_step(
                {"vx": 0.2, "vy": 0.0, "vyaw": 0.0, "duration": 0.06},
                cancel,
                time.monotonic() + 0.06,
            )
            self.assertEqual("running", step["state"])
            deadline = time.monotonic() + 0.6
            while loco.motion_active() and time.monotonic() < deadline:
                time.sleep(0.01)
            self.assertFalse(loco.motion_active())
            self.assertEqual([0.0, 0.0], list(loco._publisher.messages[-1].linear_velocity))
        finally:
            loco.release_navigation(cancel)

    def test_stop_action_returns_idle_and_clamps_to_loco_limits(self):
        loco = SimulatedLocomotion(None, limits=(0.2555, 0.3, 0.2555))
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

    def test_tag_approach_brakes_before_recording_turn_origin_replay_tag_7(self):
        # Replay real hall tag 7 failure: linear approach crosses 0.30 m, then
        # coasts ~0.25 m while braking before rotating 2.52 rad to the saved yaw.
        loco = SimulatedLocomotion(None)
        x = 0.0
        yaw = 0.0
        coast_steps = iter([0.08, 0.08, 0.06, 0.03, 0.0])

        def advance(args):
            nonlocal x, yaw
            if args["vx"] > 0.0:
                x += 0.03
                loco.publish_pose(x, 0.0, yaw)
            elif args["vyaw"] == 0.0:
                delta = next(coast_steps, 0.0)
                x += delta
                loco.publish_pose(x, 0.0, yaw)
            else:
                yaw += 0.20 * args["vyaw"]
                loco.publish_pose(x, 0.0, yaw)

        loco._advance = advance
        action = self._start_tag(loco, 0.36, 2.52, speed=0.5)
        self.assertTrue(self.wait_for_navigation_end(3))
        self.assertEqual(["completed"], self.notifier.statuses(action))
        first_turn = next(i for i, cmd in enumerate(loco.moves) if cmd["vyaw"] != 0.0)
        braking_slice = [cmd for cmd in loco.moves[:first_turn] if cmd["vx"] == 0.0]
        self.assertGreaterEqual(len(braking_slice), 4)
        self.assertTrue(all(cmd["vy"] == 0.0 and cmd["vyaw"] == 0.0 for cmd in braking_slice))
        self.assertLessEqual(abs(self._wrap(2.52 - yaw)), 0.15)
        self.assertEqual(1, loco.halt_count)

    @staticmethod
    def _wrap(angle):
        return (angle + math.pi) % (2.0 * math.pi) - math.pi

    def test_tag_arrival_radius_040_approaches_within_030_before_turning(self):
        # Match T800 config nav_arrival_radius_m=0.40: with heading still off,
        # approach keeps moving until <= 0.30 m, brakes, turns, then completes
        # cleanly even if hold settles at 0.344 m / 0.103 rad.
        loco = SimulatedLocomotion(None)
        positions = iter([
            (0.08, 0.0),     # dist=0.36 -> inside 0.40 but yaw_error=0.40 -> keep approaching
            (0.16, 0.0),     # dist=0.28 -> triggers brake_for_turn
            (0.16, 0.0),     # settled zero speed -> turn_origin recorded
            (0.16, 0.20),    # turning towards yaw=0.40
            (0.16, 0.32),    # aligned (yaw_error=0.08), dist=0.28 -> arrived (step 1)
            (0.128, 0.308),  # smooth slip back toward 0.344 m
            (0.096, 0.297),  # hold settles at dist=0.344 m, yaw_error=0.103 rad
            (0.096, 0.297),
        ])

        def advance(args):
            px, pyaw = next(positions, (0.096, 0.297))
            loco.publish_pose(px, 0.0, pyaw)

        loco._advance = advance
        action = self._start_tag(loco, 0.44, 0.40, nav_arrival_radius_m=0.40)
        self.assertTrue(self.wait_for_navigation_end(2))
        self.assertEqual(["completed"], self.notifier.statuses(action))
        self.assertGreater(loco.moves[0]["vx"], 0.0)
        self.assertGreater(loco.moves[1]["vx"], 0.0)
        self.assertEqual(0.0, loco.moves[2]["vx"])
        self.assertEqual(0.0, loco.moves[2]["vyaw"])
        self.assertGreater(loco.moves[3]["vyaw"], 0.0)
        self.assertEqual(1, loco.halt_count)


if __name__ == "__main__":
    unittest.main()
