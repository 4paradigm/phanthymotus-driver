import importlib.util
import math
from pathlib import Path
from types import SimpleNamespace
import sys
import threading
import time
import unittest
from unittest import mock as _mock
from unittest.mock import Mock


MODULE_PATH = Path(__file__).resolve().parents[1] / "controlled_spatial.py"
sys.path.insert(0, str(MODULE_PATH.parent))
SPEC = importlib.util.spec_from_file_location(
    "panther_controlled_spatial_rotation_escape", MODULE_PATH)
MODULE = importlib.util.module_from_spec(SPEC)
sys.modules[SPEC.name] = MODULE
SPEC.loader.exec_module(MODULE)


def make_costmap():
    return SimpleNamespace(
        metadata=SimpleNamespace(
            size_x=81,
            size_y=81,
            resolution=0.05,
            origin=SimpleNamespace(
                position=SimpleNamespace(x=-2.0, y=-2.0, z=0.0)),
        ),
        header=SimpleNamespace(frame_id="odom"),
        data=bytearray(81 * 81),
    )


def set_cost(message, x, y, value=254):
    resolution = message.metadata.resolution
    origin = message.metadata.origin.position
    col = int(math.floor((x - origin.x) / resolution))
    row = int(math.floor((y - origin.y) / resolution))
    message.data[row * message.metadata.size_x + col] = value


def make_plugin(message):
    plugin = MODULE.ControlledSpatialPlugin.__new__(
        MODULE.ControlledSpatialPlugin)
    plugin.lock = threading.RLock()
    plugin.config = {}
    plugin.straight_settings = MODULE.straight_nav_settings({})
    plugin.nav2_obstacle_settings = MODULE.nav2_obstacle_settings({})
    plugin.nav2_path_preflight_settings = (
        MODULE.nav2_path_preflight_settings({}))
    plugin.local_costmap_raw = message
    plugin.local_costmap_raw_received = time.monotonic()
    plugin.pose = {"x": 0.0, "y": 0.0, "yaw": 0.0}
    plugin.pose_received = time.monotonic()
    plugin.last_error = ""
    plugin._costmap_age = lambda *_: 0.0
    plugin._transform_pose_in_frame = lambda *_: {
        "x": 0.0, "y": 0.0, "yaw": 0.0}
    plugin._prepare_nav2_escape_control = lambda: None
    plugin._stop_escape_cmd = lambda: True
    return plugin


class RotationEscapeTests(unittest.TestCase):
    def test_settings_include_bounded_rotation_escape_defaults(self):
        settings = MODULE.nav2_obstacle_settings({})
        self.assertEqual(settings["escape_speed_mps"], 0.15)
        self.assertEqual(settings["rotation_escape_shift_m"], 0.60)
        self.assertEqual(settings["rotation_escape_attempt_limit"], 2)
        self.assertEqual(settings["footprint_half_length_m"], 0.225)
        self.assertEqual(settings["footprint_half_width_m"], 0.325)

    def test_nav2_collision_footprint_uses_physical_rectangle(self):
        plugin = make_plugin(make_costmap())
        half_length, half_width = plugin._nav2_collision_footprint()
        self.assertAlmostEqual(half_length, 0.225)
        self.assertAlmostEqual(half_width, 0.325)

    def test_physical_rectangle_avoids_old_square_false_positive(self):
        message = make_costmap()
        set_cost(message, 0.0, -0.42)
        pose = {"x": 0.0, "y": 0.0, "yaw": 0.0}
        rectangle_clear, _ = MODULE.rotation_sweep_clear(
            message, pose, math.pi, 0.225, 0.325, 254, math.pi / 24.0)
        square_clear, _ = MODULE.rotation_sweep_clear(
            message, pose, math.pi, 0.325, 0.325, 254, math.pi / 24.0)
        self.assertTrue(rectangle_clear)
        self.assertFalse(square_clear)

    def test_rotation_can_ignore_unknown_but_translation_cannot(self):
        message = make_costmap()
        set_cost(message, 0.0, -0.36, value=255)
        pose = {"x": 0.0, "y": 0.0, "yaw": 0.0}
        unknown_blocked, _ = MODULE.rotation_sweep_clear(
            message, pose, math.pi, 0.225, 0.325, 254, math.pi / 24.0)
        unknown_allowed, _ = MODULE.rotation_sweep_clear(
            message, pose, math.pi, 0.225, 0.325, 254, math.pi / 24.0,
            allow_unknown=True)
        self.assertFalse(unknown_blocked)
        self.assertTrue(unknown_allowed)
        self.assertFalse(MODULE.rectangular_footprint_clear(
            message,
            {"x": 0.0, "y": 0.0, "yaw": math.pi / 4.0},
            0.225,
            0.325,
            254,
        ))

    def test_unsafe_start_can_translate_to_a_clear_footprint(self):
        message = make_costmap()
        for index in range(-20, 21):
            set_cost(message, index * 0.05, -0.30, value=254)
        pose = {"x": 0.0, "y": 0.0, "yaw": 0.0}
        self.assertGreater(
            MODULE.rectangular_footprint_hazard(
                message, pose, 0.225, 0.325),
            0,
        )
        candidate = MODULE.unsafe_translation_escape_candidate(
            message,
            pose,
            half_length=0.225,
            half_width=0.325,
            threshold=254,
            scan_step_rad=math.radians(15.0),
            max_distance_m=0.60,
            sample_step_m=0.05,
        )
        self.assertIsNotNone(candidate)
        self.assertGreater(candidate["translation_y"], 0.0)
        self.assertGreater(candidate["distance_m"], 0.0)

    def test_chooses_open_left_side_over_near_right_wall(self):
        message = make_costmap()
        for index in range(-20, 21):
            set_cost(message, index * 0.05, -0.65)
        candidate = MODULE.lateral_rotation_escape_candidate(
            message,
            {"x": 0.0, "y": 0.0, "yaw": 0.0},
            half_length=0.325,
            half_width=0.325,
            threshold=254,
            max_shift_m=0.60,
            step_m=0.05,
        )
        self.assertIsNotNone(candidate)
        self.assertEqual(candidate["side"], "left")
        self.assertAlmostEqual(candidate["clearance_m"], 0.60)

    def test_returns_none_when_both_sides_block_current_footprint(self):
        message = make_costmap()
        for index in range(-20, 21):
            set_cost(message, index * 0.05, -0.30)
            set_cost(message, index * 0.05, 0.30)
        candidate = MODULE.lateral_rotation_escape_candidate(
            message,
            {"x": 0.0, "y": 0.0, "yaw": 0.0},
            half_length=0.325,
            half_width=0.325,
            threshold=254,
            max_shift_m=0.60,
            step_m=0.05,
        )
        self.assertIsNone(candidate)

    def test_plugin_enters_rotation_escape_with_clear_side(self):
        message = make_costmap()
        for index in range(-20, 21):
            set_cost(message, index * 0.05, -0.65)
        plugin = make_plugin(message)
        nav = {
            "state": "pre_rotating",
            "rotation_escape_attempts": 0,
        }
        plugin.nav = nav

        started = plugin._begin_nav2_rotation_escape_locked(
            nav, math.pi / 2.0, "test block")

        self.assertTrue(started)
        self.assertEqual(nav["state"], "rotation_escaping")
        self.assertEqual(nav["rotation_escape_side"], "left")
        self.assertEqual(nav["rotation_escape_attempts"], 1)
        self.assertGreater(nav["rotation_escape_limit_m"], 0.0)

    def test_lethal_escape_accepts_already_unsafe_start(self):
        local = make_costmap()
        for index in range(-20, 21):
            set_cost(local, index * 0.05, -0.30, value=254)
        global_map = make_costmap()
        global_map.header.frame_id = "map"
        set_cost(global_map, 0.0, 0.0, value=100)
        plugin = make_plugin(local)
        plugin.global_costmap = global_map
        plugin.global_costmap_received = time.monotonic()
        nav = {
            "state": "planning",
            "target": {"x": 0.0, "y": 2.0, "yaw": 0.0},
            "obstacle_attempts": 0,
        }
        plugin.nav = nav

        started = plugin._begin_nav2_lethal_escape_locked(nav)

        self.assertTrue(started)
        self.assertEqual(nav["state"], "escaping")
        self.assertEqual(nav["escape_stage"], "unsafe_translate")
        self.assertGreater(nav["escape_translation_y"], 0.0)
        self.assertGreater(nav["escape_translation_distance_m"], 0.0)
        plugin._publish_escape_cmd = Mock(return_value=True)
        plugin._nav2_unsafe_translate_tick(
            nav,
            local,
            {"x": 0.0, "y": 0.0, "yaw": 0.0},
            global_map,
            {"x": 0.0, "y": 0.0, "yaw": 0.0},
        )
        command = plugin._publish_escape_cmd.call_args
        self.assertAlmostEqual(
            command.args[0], nav["escape_translation_x"] * 0.15)
        self.assertAlmostEqual(
            command.args[1], nav["escape_translation_y"] * 0.15)
        self.assertTrue(command.kwargs["allow_reverse"])

    def test_unsafe_escape_reselects_after_hazard_increase(self):
        plugin = make_plugin(make_costmap())
        plugin._stop_escape_cmd = Mock()
        plugin._stop_nav2_escape_wait = Mock()
        nav = {
            "state": "escaping",
            "escape_start_x": 0.0,
            "escape_start_y": 0.0,
            "escape_start_yaw": 0.0,
            "escape_translation_yaw": 0.0,
            "escape_translation_x": 1.0,
            "escape_translation_y": 0.0,
            "escape_translation_distance_m": 0.30,
            "escape_hazard_start": 20,
            "escape_reselections": 0,
        }
        plugin.nav = nav
        candidate = {
            "relative_angle": math.pi / 2.0,
            "translation_x": 0.0,
            "translation_y": 1.0,
            "distance_m": 0.25,
            "start_hazard": 30,
        }
        with _mock.patch.object(
                MODULE, "rectangular_footprint_hazard",
                return_value=40), _mock.patch.object(
                    MODULE,
                    "unsafe_translation_escape_candidate",
                    return_value=candidate):
            plugin._nav2_unsafe_translate_tick(
                nav,
                make_costmap(),
                {"x": 0.0, "y": 0.0, "yaw": 0.0},
                make_costmap(),
                {"x": 0.0, "y": 0.0, "yaw": 0.0},
            )

        self.assertEqual(nav["escape_reselections"], 1)
        self.assertEqual(nav["escape_translation_y"], 1.0)
        self.assertEqual(nav["escape_translation_distance_m"], 0.25)
        plugin._stop_escape_cmd.assert_called_once()
        plugin._stop_nav2_escape_wait.assert_not_called()

    def test_tick_moves_toward_the_clear_side(self):
        plugin = make_plugin(make_costmap())
        plugin._nav2_final_rotation_clear = lambda _: (
            False, "rotation still blocked")
        plugin._publish_escape_cmd = Mock(return_value=True)
        nav = {
            "state": "rotation_escaping",
            "rotation_escape_side": "left",
            "rotation_escape_target_yaw": math.pi / 2.0,
            "rotation_escape_initial_yaw": 0.0,
            "rotation_escape_start_x": 0.0,
            "rotation_escape_start_y": 0.0,
            "rotation_escape_limit_m": 0.60,
            "rotation_escape_deadline": time.monotonic() + 10.0,
            "rotation_escape_clear_since": None,
            "rotation_escape_attempts": 1,
        }
        plugin.nav = nav

        plugin._nav2_rotation_escape_tick(nav)

        plugin._publish_escape_cmd.assert_called_once_with(0.0, 0.15, 0.0)

    def test_tick_replans_after_rotation_becomes_clear(self):
        plugin = make_plugin(make_costmap())
        plugin._nav2_final_rotation_clear = lambda _: (
            True, "final rotation footprint is clear")
        plugin._start_nav2_planning_locked = Mock()
        nav = {
            "state": "rotation_escaping",
            "rotation_escape_side": "left",
            "rotation_escape_target_yaw": math.pi / 2.0,
            "rotation_escape_initial_yaw": 0.0,
            "rotation_escape_start_x": 0.0,
            "rotation_escape_start_y": 0.0,
            "rotation_escape_limit_m": 0.60,
            "rotation_escape_deadline": time.monotonic() + 10.0,
            "rotation_escape_clear_since": time.monotonic() - 0.3,
            "rotation_escape_attempts": 1,
        }
        plugin.nav = nav

        plugin._nav2_rotation_escape_tick(nav)

        plugin._start_nav2_planning_locked.assert_called_once_with(nav)


if __name__ == "__main__":
    unittest.main()
