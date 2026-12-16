import importlib.util
import json
import math
from pathlib import Path
import sys
import tempfile
import threading
import time
from types import ModuleType, SimpleNamespace
import unittest
from unittest import mock
from unittest.mock import Mock


MODULE_PATH = Path(__file__).resolve().parents[1] / "controlled_spatial.py"
sys.path.insert(0, str(MODULE_PATH.parent))
SPEC = importlib.util.spec_from_file_location("panther_controlled_spatial", MODULE_PATH)
MODULE = importlib.util.module_from_spec(SPEC)
sys.modules[SPEC.name] = MODULE
SPEC.loader.exec_module(MODULE)


def fake_node(now_s=None):
    now_s = time.time() if now_s is None else now_s
    return SimpleNamespace(
        get_clock=lambda: SimpleNamespace(
            now=lambda: SimpleNamespace(nanoseconds=int(now_s * 1e9))
        )
    )


def stamp(now_s=None):
    now_s = time.time() if now_s is None else now_s
    whole = int(now_s)
    return SimpleNamespace(sec=whole, nanosec=int((now_s - whole) * 1e9))


def wait_for_map_operation(plugin, action_id, timeout=2.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        last = plugin.last_map_operation
        if last is not None and last.get("action_id") == action_id:
            return last
        time.sleep(0.01)
    raise AssertionError(f"map operation {action_id} did not finish")


class StraightPlanTests(unittest.TestCase):
    @staticmethod
    def route_15():
        return MODULE.normalize_route_points([
            {"tag_name": f"p{index}", "is_corner": index in (2, 7, 10)}
            for index in range(16)
        ])

    def test_route_forward_uses_each_intermediate_corner(self):
        route = MODULE.normalize_route_points([
            {"tag_name": "p0"},
            {"tag_name": "p1", "is_corner": True},
            {"tag_name": "p2"},
            {"tag_name": "p3", "is_corner": True},
            {"tag_name": "p4"},
        ])
        self.assertEqual(
            MODULE.plan_route_target_indices(route, "p0", "p4"),
            (1, 3, 4),
        )
        self.assertEqual(
            MODULE.plan_route_target_indices(route, "p1", "p3"),
            (3,),
        )

    def test_route_targets_include_pass_through_points_without_stopping_type(self):
        route = MODULE.normalize_route_points([
            {"tag_name": "p0"},
            {"tag_name": "p1", "pass_through": True},
            {"tag_name": "p2"},
            {"tag_name": "p3", "is_corner": True},
            {"tag_name": "p4"},
        ])
        self.assertEqual(
            MODULE.plan_route_target_indices(route, "p0", "p4"),
            (1, 3, 4),
        )
        payload = MODULE.route_points_payload(route)
        self.assertTrue(payload[1]["pass_through"])
        self.assertFalse(payload[1]["is_corner"])

    def test_route_reverse_uses_corners_in_reverse_order(self):
        route = MODULE.normalize_route_points([
            {"tag_name": "p0"},
            {"tag_name": "p1", "is_corner": True},
            {"tag_name": "p2"},
            {"tag_name": "p3", "is_corner": True},
            {"tag_name": "p4"},
        ])
        self.assertEqual(
            MODULE.plan_route_target_indices(route, "p4", "p2"),
            (3, 2),
        )

    def test_route_skips_ordinary_points_until_a_corner_or_destination(self):
        route = self.route_15()
        self.assertEqual(
            MODULE.plan_route_target_indices(route, "p9", "p1"),
            (7, 2, 1),
        )
        self.assertEqual(
            MODULE.plan_route_target_indices(route, "p6", "p2"),
            (2,),
        )
        self.assertEqual(MODULE.route_direction(route, "p9", "p1"), -1)
        self.assertEqual(MODULE.route_direction(route, "p0", "p4"), 1)

    def test_simple_route_rejects_unknown_and_overlapping_roles(self):
        with self.assertRaisesRegex(ValueError, "not in ordered_tags"):
            MODULE.simple_route_points("p0,p1", "p2", "")
        with self.assertRaisesRegex(ValueError, "both corner and pass-through"):
            MODULE.simple_route_points("p0,p1", "p1", "p1")

    def test_route_rejects_invalid_points_and_unknown_tags(self):
        with self.assertRaises(ValueError):
            MODULE.normalize_route_points([{"tag_name": "p0"}])
        with self.assertRaises(ValueError):
            MODULE.normalize_route_points([
                {"tag_name": "p0"},
                {"tag_name": "p0"},
            ])
        with self.assertRaises(ValueError):
            MODULE.normalize_route_points([
                {"tag_name": "p0"},
                {"tag_name": "p1", "is_corner": "yes"},
            ])
        with self.assertRaises(ValueError):
            MODULE.normalize_route_points([
                {"tag_name": "p0"},
                {
                    "tag_name": "p1",
                    "is_corner": True,
                    "pass_through": True,
                },
            ])
        route = self.route_15()
        with self.assertRaises(ValueError):
            MODULE.plan_route_target_indices(route, "missing", "p1")
        with self.assertRaises(ValueError):
            MODULE.plan_route_target_indices(route, "p1", "p1")

    def test_route_points_accept_json_and_round_trip_payload(self):
        points = MODULE.normalize_route_points(
            '[{"tag_name":"p0"},{"tag_name":"p1","is_corner":true}]'
        )
        self.assertEqual(
            MODULE.route_points_payload(points),
            [
                {"tag_name": "p0", "is_corner": False},
                {"tag_name": "p1", "is_corner": True},
            ],
        )

    def test_route_store_round_trips_and_deletes_with_map(self):
        with tempfile.TemporaryDirectory() as directory:
            store = MODULE.SpatialStore(Path(directory) / "spatial.db")
            try:
                points = [
                    {"tag_name": "p0"},
                    {"tag_name": "p1", "is_corner": True},
                    {"tag_name": "p2"},
                ]
                expected_points = [
                    {"tag_name": "p0", "is_corner": False},
                    {"tag_name": "p1", "is_corner": True},
                    {"tag_name": "p2", "is_corner": False},
                ]
                saved = store.save_route("corridor", "floor3", points)
                self.assertEqual(saved["points"], expected_points)
                self.assertEqual(
                    [route["name"] for route in store.routes("floor3")],
                    ["corridor"],
                )
                self.assertIsNone(store.route("corridor", "other-map"))

                replacement = [
                    {"tag_name": "p0"},
                    {"tag_name": "p2"},
                ]
                updated = store.save_route("corridor", "floor3", replacement)
                self.assertEqual(
                    updated["points"],
                    [
                        {"tag_name": "p0", "is_corner": False},
                        {"tag_name": "p2", "is_corner": False},
                    ],
                )
                self.assertEqual(updated["created_at"], saved["created_at"])
                self.assertGreaterEqual(updated["updated_at"], saved["updated_at"])

                store.save_map("floor3", Path(directory) / "map")
                store.delete("floor3")
                self.assertEqual(store.routes("floor3"), [])
                self.assertEqual(store.delete_route("corridor", "floor3"), 0)
            finally:
                store.close()

    def test_route_corner_yaw_faces_next_selected_target(self):
        route = MODULE.normalize_route_points([
            {"tag_name": "p0"},
            {"tag_name": "p1", "is_corner": True},
            {"tag_name": "p2"},
            {"tag_name": "p3", "is_corner": True},
            {"tag_name": "p4"},
        ])
        tags = {
            "p0": {"name": "p0", "x": -2.0, "y": 0.0, "yaw": 0.0},
            "p1": {"name": "p1", "x": 0.0, "y": 0.0, "yaw": math.pi},
            "p2": {"name": "p2", "x": 2.0, "y": 0.0, "yaw": 0.0},
            "p3": {"name": "p3", "x": 0.0, "y": 5.0, "yaw": math.pi},
            "p4": {"name": "p4", "x": 5.0, "y": 5.0, "yaw": 1.75},
        }
        corner = MODULE.build_route_segment_target(
            route, tags, 1, 4, 1, next_target_index=3)
        final = MODULE.build_route_segment_target(
            route, tags, 4, 4, 1)
        reverse_corner = MODULE.build_route_segment_target(
            route, tags, 3, 2, -1, next_target_index=2)
        self.assertAlmostEqual(corner["yaw"], math.pi / 2)
        self.assertAlmostEqual(final["yaw"], 1.75)
        self.assertAlmostEqual(
            reverse_corner["yaw"], math.atan2(-5.0, 2.0))

    def test_route_executor_runs_corner_sequence_and_finishes_once(self):
        import threading

        plugin = MODULE.ControlledSpatialPlugin.__new__(MODULE.ControlledSpatialPlugin)
        plugin.lock = threading.RLock()
        plugin.node = object()
        plugin.straight_settings = MODULE.straight_nav_settings({})
        plugin.config = {"navigation_timeout_s": 10}
        plugin.last_error = ""
        route = MODULE.normalize_route_points([
            {"tag_name": "p0"},
            {"tag_name": "p1", "is_corner": True},
            {"tag_name": "p2"},
            {"tag_name": "p3", "is_corner": True},
            {"tag_name": "p4"},
        ])
        tags = {
            "p0": {"name": "p0", "x": -2.0, "y": 0.0, "yaw": 0.0},
            "p1": {"name": "p1", "x": 0.0, "y": 0.0, "yaw": math.pi},
            "p2": {"name": "p2", "x": 2.0, "y": 0.0, "yaw": 0.0},
            "p3": {"name": "p3", "x": 0.0, "y": 5.0, "yaw": math.pi},
            "p4": {"name": "p4", "x": 5.0, "y": 5.0, "yaw": 1.75},
        }
        nav = {
            "action_id": "route-test",
            "target": tags["p4"],
            "state": "starting",
            "mode": "route",
            "started": time.monotonic(),
            "cancel_event": threading.Event(),
            "route_name": "corridor",
            "route": route,
            "route_target_indices": (1, 3, 4),
            "route_target_names": ["p1", "p3", "p4"],
            "route_direction": 1,
            "route_final_index": 4,
            "route_start_tag": "p0",
            "route_target_tag": tags["p4"],
            "route_completed": [],
            "route_segment_index": 0,
            "route_tags": tags,
        }
        plugin.nav = nav
        poses = iter([
            ({"x": -2.0, "y": 0.0, "yaw": 0.0}, 0.0),
            ({"x": 0.0, "y": 0.0, "yaw": math.pi / 2}, 0.0),
            ({"x": 0.0, "y": 5.0, "yaw": 0.0}, 0.0),
        ])
        plugin._strict_pose_snapshot = lambda: next(poses)
        plans = []

        def execute(current_nav, plan, pass_through=False):
            plans.append(plan)
            return "completed", "segment complete"

        finished = []
        plugin._execute_straight_segment = execute

        def finish(current_nav, status, message):
            finished.append((status, message, list(current_nav["route_completed"])))
            with plugin.lock:
                plugin.nav = None

        plugin._finish = finish
        plugin._run_straight_route(nav)

        self.assertEqual(
            [(round(plan.target_x, 1), round(plan.target_y, 1)) for plan in plans],
            [(0.0, 0.0), (0.0, 5.0), (5.0, 5.0)],
        )
        self.assertAlmostEqual(plans[0].target_yaw, math.pi / 2)
        self.assertAlmostEqual(plans[1].target_yaw, 0.0)
        self.assertAlmostEqual(plans[2].target_yaw, 1.75)
        self.assertEqual(len(finished), 1)
        self.assertEqual(finished[0][0], "completed")
        self.assertEqual(finished[0][2], ["p1", "p3", "p4"])

    def test_route_executor_marks_pass_through_segment(self):
        import threading

        plugin = MODULE.ControlledSpatialPlugin.__new__(MODULE.ControlledSpatialPlugin)
        plugin.lock = threading.RLock()
        plugin.node = object()
        plugin.straight_settings = MODULE.straight_nav_settings({})
        plugin.config = {"navigation_timeout_s": 10}
        plugin.last_error = ""
        route = MODULE.normalize_route_points([
            {"tag_name": "p0"},
            {"tag_name": "p1", "pass_through": True},
            {"tag_name": "p2"},
        ])
        tags = {
            "p0": {"name": "p0", "x": 0.0, "y": 0.0, "yaw": 0.0},
            "p1": {"name": "p1", "x": 1.0, "y": 0.0, "yaw": 0.0},
            "p2": {"name": "p2", "x": 2.0, "y": 0.5, "yaw": 0.0},
        }
        nav = {
            "action_id": "route-pass-test",
            "target": tags["p2"],
            "state": "starting",
            "mode": "route",
            "started": time.monotonic(),
            "cancel_event": threading.Event(),
            "route_name": "pass",
            "route": route,
            "route_target_indices": (1, 2),
            "route_target_names": ["p1", "p2"],
            "route_direction": 1,
            "route_final_index": 2,
            "route_start_tag": "p0",
            "route_target_tag": tags["p2"],
            "route_completed": [],
            "route_segment_index": 0,
            "route_tags": tags,
        }
        plugin.nav = nav
        poses = iter([
            ({"x": 0.0, "y": 0.0, "yaw": 0.0}, 0.0),
            ({"x": 1.0, "y": 0.0, "yaw": 0.0}, 0.0),
        ])
        plugin._strict_pose_snapshot = lambda: next(poses)
        pass_flags = []

        def execute(current_nav, plan, pass_through=False):
            pass_flags.append(pass_through)
            return "completed", "segment complete"

        plugin._execute_straight_segment = execute

        def finish(current_nav, status, message):
            with plugin.lock:
                plugin.nav = None

        plugin._finish = finish
        plugin._run_straight_route(nav)
        self.assertEqual(pass_flags, [True, False])

    def test_route_executor_cancel_finishes_once_without_motion(self):
        import threading

        plugin = MODULE.ControlledSpatialPlugin.__new__(MODULE.ControlledSpatialPlugin)
        plugin.lock = threading.RLock()
        plugin.node = object()
        plugin.straight_settings = MODULE.straight_nav_settings({})
        plugin.config = {"navigation_timeout_s": 10}
        plugin.last_error = ""
        cancel_event = threading.Event()
        cancel_event.set()
        nav = {
            "action_id": "route-cancel",
            "target": {"x": 1.0, "y": 0.0, "yaw": 0.0},
            "state": "canceling",
            "mode": "route",
            "started": time.monotonic(),
            "cancel_event": cancel_event,
            "route_name": "corridor",
            "route_segment_index": 0,
            "route_target_indices": (1,),
            "route_completed": [],
        }
        plugin.nav = nav
        stops = []
        plugin._publish_straight_stop_hold = lambda duration_s=0.8: stops.append(True)
        finished = []

        def finish(current_nav, status, message):
            finished.append((status, message))
            with plugin.lock:
                plugin.nav = None

        plugin._finish = finish
        plugin._run_straight_route(nav)
        self.assertEqual(stops, [True])
        self.assertEqual(finished, [("cancelled", "Route navigation cancelled")])

    def test_route_tool_schema_declares_route_action_and_point_objects(self):
        plugin = MODULE.ControlledSpatialPlugin.__new__(MODULE.ControlledSpatialPlugin)
        plugin.config = {"navigation_timeout_s": 180}
        plugin.straight_settings = MODULE.straight_nav_settings({})
        schema = plugin.get_tool()["inputSchema"]
        self.assertIn("start_route", schema["x-completion"]["actions"])
        self.assertTrue({
            "start_mapping",
            "stop_mapping",
            "load_map",
            "unload_map",
        }.issubset(schema["x-completion"]["actions"]))
        self.assertEqual(schema["x-action-params"]["save_route"]["params"],
                         ["route_name", "points"])
        self.assertEqual(
            schema["x-action-params"]["save_route_simple"]["params"],
            ["route_name", "ordered_tags", "is_corner", "pass_through"],
        )
        self.assertEqual(schema["properties"]["ordered_tags"]["type"], "string")
        self.assertEqual(schema["properties"]["is_corner"]["type"], "string")
        self.assertEqual(schema["properties"]["pass_through"]["type"], "string")
        self.assertEqual(schema["properties"]["points"]["type"], "array")
        self.assertIn("is_corner",
                      schema["properties"]["points"]["items"]["properties"])
        self.assertIn("pass_through",
                      schema["properties"]["points"]["items"]["properties"])

    def test_route_save_list_and_delete_actions_validate_tags(self):
        import threading

        with tempfile.TemporaryDirectory() as directory:
            store = MODULE.SpatialStore(Path(directory) / "spatial.db")
            try:
                store.tag(
                    "p0", "floor3",
                    {"x": 0.0, "y": 0.0, "yaw": 0.0}, "")
                store.tag(
                    "p1", "floor3",
                    {"x": 1.0, "y": 0.0, "yaw": 0.0}, "")
                plugin = MODULE.ControlledSpatialPlugin.__new__(
                    MODULE.ControlledSpatialPlugin)
                plugin.lock = threading.RLock()
                plugin.store = store
                plugin.mapping = False
                plugin.active_map = "floor3"
                points = [
                    {"tag_name": "p0"},
                    {"tag_name": "p1", "is_corner": True},
                ]
                saved = plugin._dispatch(
                    "save_route",
                    {"route_name": "corridor", "points": points},
                )
                self.assertEqual(saved["state"], "saved")
                self.assertEqual(saved["route"]["points"], [
                    {"tag_name": "p0", "is_corner": False},
                    {"tag_name": "p1", "is_corner": True},
                ])
                simple = plugin._dispatch(
                    "save_route_simple",
                    {
                        "route_name": "simple",
                        "ordered_tags": "p0，p1",
                        "is_corner": "p1",
                        "pass_through": "",
                    },
                )
                self.assertEqual(simple["state"], "saved")
                self.assertEqual(simple["route"]["points"], [
                    {"tag_name": "p0", "is_corner": False},
                    {"tag_name": "p1", "is_corner": True},
                ])
                route_names = {
                    route["name"]
                    for route in plugin._dispatch("list_routes", {})["routes"]
                }
                self.assertEqual(route_names, {"corridor", "simple"})
                with self.assertRaises(ValueError):
                    plugin._dispatch("save_route", {
                        "route_name": "invalid",
                        "points": [
                            {"tag_name": "p0"},
                            {"tag_name": "missing"},
                        ],
                    })
                deleted = plugin._dispatch(
                    "delete_route", {"route_name": "corridor"})
                self.assertEqual(deleted["state"], "deleted")
                self.assertEqual(
                    [route["name"] for route in store.routes("floor3")],
                    ["simple"],
                )
                plugin._dispatch("delete_route", {"route_name": "simple"})
                self.assertEqual(store.routes("floor3"), [])
            finally:
                store.close()

    def test_start_route_checks_start_distance_and_uses_corner_sequence(self):
        import threading

        route_points = [
            {"tag_name": "p0"},
            {"tag_name": "p1", "is_corner": True},
            {"tag_name": "p2"},
            {"tag_name": "p3", "is_corner": True},
            {"tag_name": "p4"},
        ]
        stored_points = [
            {**point, "is_corner": point.get("is_corner", False)}
            for point in route_points
        ]
        tags = [
            {"name": "p0", "x": -2.0, "y": 0.0, "yaw": 0.0},
            {"name": "p1", "x": 0.0, "y": 0.0, "yaw": math.pi},
            {"name": "p2", "x": 0.0, "y": 2.0, "yaw": 0.0},
            {"name": "p3", "x": 0.0, "y": 5.0, "yaw": math.pi},
            {"name": "p4", "x": 5.0, "y": 5.0, "yaw": 1.75},
        ]
        plugin = MODULE.ControlledSpatialPlugin.__new__(
            MODULE.ControlledSpatialPlugin)
        plugin.lock = threading.RLock()
        plugin.mapping = False
        plugin.active_map = "floor3"
        plugin.nav = None
        plugin.base_device = None
        plugin.localization_verified = True
        plugin.straight_settings = MODULE.straight_nav_settings({
            "straight_nav_enabled": True,
            "straight_nav_route_start_tolerance_m": 1.5,
        })
        plugin.store = SimpleNamespace(
            route=lambda name, map_name: {
                "name": name,
                "map_name": map_name,
                "points": stored_points,
            },
            tags=lambda map_name: list(tags),
        )
        plugin.current_pose = lambda: {"x": -1.8, "y": 0.1, "yaw": 0.0}
        plugin._require_scan = lambda: None
        plugin._requires_localization = lambda: True
        captured = {}

        def start_route(*args):
            captured["args"] = args
            return {
                "status": "accepted",
                "mode": "route",
                "route_targets": ["p1", "p3", "p4"],
            }

        plugin._start_route = start_route
        result = plugin._dispatch("start_route", {
            "route_name": "corridor",
            "start_tag": "p0",
            "target_tag": "p4",
        })
        self.assertEqual(captured["args"][2], (1, 3, 4))
        self.assertEqual(captured["args"][3], 1)
        self.assertEqual(result["route_targets"], ["p1", "p3", "p4"])
        self.assertAlmostEqual(result["start_distance_m"], 0.224, places=3)
        self.assertEqual(result["straight_check"]["mode"], "straight")

        plugin.current_pose = lambda: {"x": 1.0, "y": 1.0, "yaw": 0.0}
        with self.assertRaises(RuntimeError):
            plugin._dispatch("start_route", {
                "route_name": "corridor",
                "start_tag": "p0",
                "target_tag": "p4",
            })

    def test_route_info_is_json_serializable_and_hides_internal_handles(self):
        import threading

        plugin = MODULE.ControlledSpatialPlugin.__new__(
            MODULE.ControlledSpatialPlugin)
        plugin.lock = threading.RLock()
        plugin.mapping = False
        plugin.node = None
        plugin.active_map = "floor3"
        plugin.current_pose = lambda: {"x": 0.0, "y": 0.0, "yaw": 0.0}
        plugin._requires_localization = lambda: False
        plugin.pose_source = "test"
        plugin.localization_verified = True
        plugin.mapping_start_pose = None
        plugin.last_navigation = None
        plugin.last_error = ""
        plugin.scan_frames = 0
        plugin.scan_frame = None
        plugin.config = {}
        plugin.relayed_scans = 0
        plugin.filtered_returns = 0
        plugin.scan_filter_error = ""
        plugin.scan_received = time.monotonic()
        plugin.grid = None
        plugin.straight_settings = MODULE.straight_nav_settings({})
        plugin.straight_cmd_pub = None
        plugin.root = Path("maps")
        plugin.vendor_dir = Path("vendor")
        plugin.nav = {
            "action_id": "route-info",
            "target": {"x": 2.0, "y": 0.0, "yaw": 0.0},
            "state": "starting_segment",
            "mode": "route",
            "route": MODULE.normalize_route_points([
                {"tag_name": "p0"},
                {"tag_name": "p1", "is_corner": True},
                {"tag_name": "p2"},
            ]),
            "route_tags": {"p0": {}, "p1": {}, "p2": {}},
            "navigator": object(),
            "plan": object(),
            "thread": object(),
        }
        info = plugin.info()
        payload = json.dumps(info)
        self.assertIn('"route"', payload)
        self.assertNotIn("route_tags", info["navigation"])
        self.assertNotIn("navigator", info["navigation"])
        self.assertEqual(info["navigation"]["route"][1], {
            "tag_name": "p1",
            "is_corner": True,
        })

    def test_eastbound_plan(self):
        plan = MODULE.build_straight_plan(
            {"x": 0.0, "y": 0.0, "yaw": 0.0},
            {"x": 2.0, "y": 0.0, "yaw": 1.0},
        )
        self.assertAlmostEqual(plan.travel_yaw, 0.0)
        self.assertAlmostEqual(plan.distance_m, 2.0)

    def test_progress_reports_cross_track_and_errors(self):
        plan = MODULE.build_straight_plan(
            {"x": 0.0, "y": 0.0, "yaw": 0.0},
            {"x": 2.0, "y": 0.0, "yaw": 0.5},
        )
        progress = MODULE.straight_plan_progress(
            plan, {"x": 1.0, "y": 0.2, "yaw": 0.1}
        )
        self.assertAlmostEqual(progress["remaining_m"], math.hypot(1.0, 0.2))
        self.assertAlmostEqual(progress["cross_track_m"], 0.2)
        self.assertAlmostEqual(progress["travel_yaw_error_rad"], -0.1)
        self.assertAlmostEqual(progress["final_yaw_error_rad"], 0.4)

    def test_angle_wrap_is_shortest_rotation(self):
        self.assertAlmostEqual(
            MODULE.normalize_angle(math.radians(350)),
            math.radians(-10),
        )
        plan = MODULE.build_straight_plan(
            {"x": 0.0, "y": 0.0, "yaw": math.radians(179)},
            {"x": -1.0, "y": 0.0, "yaw": math.radians(-179)},
        )
        progress = MODULE.straight_plan_progress(
            plan, {"x": 0.0, "y": 0.0, "yaw": math.radians(179)}
        )
        self.assertAlmostEqual(progress["final_yaw_error_rad"], math.radians(2))

    def test_non_finite_pose_is_rejected(self):
        plan = MODULE.build_straight_plan(
            {"x": 0.0, "y": 0.0, "yaw": 0.0},
            {"x": 1.0, "y": 0.0, "yaw": 0.0},
        )
        with self.assertRaises(ValueError):
            MODULE.straight_plan_progress(
                plan, {"x": float("nan"), "y": 0.0, "yaw": 0.0}
            )

    def test_straight_nav_defaults(self):
        settings = MODULE.straight_nav_settings({})
        self.assertEqual(settings["cmd_topic"], "/cmd_vel")
        self.assertAlmostEqual(settings["linear_speed_mps"], 0.15)
        self.assertAlmostEqual(settings["angular_speed_radps"], 0.30)

    def test_straight_topic_is_selected_from_confirmed_panther_drive_topics(self):
        class FakePublisher:
            def __init__(self, topic):
                self.topic = topic
                self.destroyed = False

            def get_subscription_count(self):
                return 1

            def destroy(self):
                self.destroyed = True

        class FakeNode:
            def __init__(self):
                self.publishers = []

            def create_publisher(self, message_type, topic, depth):
                publisher = FakePublisher(topic)
                self.publishers.append(publisher)
                return publisher

        plugin = MODULE.ControlledSpatialPlugin.__new__(
            MODULE.ControlledSpatialPlugin
        )
        plugin.lock = threading.RLock()
        plugin.node = FakeNode()
        plugin.twist_type = object()
        plugin.straight_settings = MODULE.straight_nav_settings({})
        plugin.straight_cmd_pub = FakePublisher("/cmd_vel")
        plugin.straight_cmd_topic = "/cmd_vel"
        plugin.base_device = SimpleNamespace(
            _drive_candidates=lambda: ["/cmd_vel", "/cmd_vel_teleop"],
            _select_drive_topic=lambda: (
                "/cmd_vel_teleop",
                {"/cmd_vel": 0, "/cmd_vel_teleop": 1},
            ),
        )

        selected = plugin._prepare_straight_cmd_topic()
        self.assertEqual(selected, "/cmd_vel_teleop")
        self.assertEqual(plugin.straight_cmd_topic, "/cmd_vel_teleop")
        self.assertEqual(plugin.straight_cmd_pub.topic, "/cmd_vel_teleop")

    def test_straight_topic_rejects_unverified_topic(self):
        plugin = MODULE.ControlledSpatialPlugin.__new__(
            MODULE.ControlledSpatialPlugin
        )
        plugin.lock = threading.RLock()
        plugin.node = SimpleNamespace()
        plugin.twist_type = object()
        plugin.straight_settings = MODULE.straight_nav_settings({})
        plugin.straight_cmd_pub = None
        plugin.straight_cmd_topic = "/cmd_vel"
        plugin.base_device = SimpleNamespace(
            _drive_candidates=lambda: ["/cmd_vel", "/cmd_vel_teleop"],
            _select_drive_topic=lambda: (
                "/cmd_vel_nav",
                {"/cmd_vel_nav": 1},
            ),
        )
        with self.assertRaises(RuntimeError):
            plugin._prepare_straight_cmd_topic()

    def test_straight_topic_rejects_unverified_configured_topic(self):
        plugin = MODULE.ControlledSpatialPlugin.__new__(
            MODULE.ControlledSpatialPlugin
        )
        plugin.lock = threading.RLock()
        plugin.node = SimpleNamespace()
        plugin.twist_type = object()
        plugin.straight_settings = MODULE.straight_nav_settings({
            "straight_nav_cmd_topic": "/cmd_vel_nav",
        })
        plugin.straight_cmd_pub = None
        plugin.straight_cmd_topic = "/cmd_vel_nav"
        plugin.base_device = SimpleNamespace(
            _drive_candidates=lambda: ["/cmd_vel", "/cmd_vel_teleop"],
            _select_drive_topic=lambda: (
                "/cmd_vel",
                {"/cmd_vel": 1, "/cmd_vel_teleop": 0},
            ),
        )
        with self.assertRaises(RuntimeError):
            plugin._prepare_straight_cmd_topic()

    def test_unsafe_straight_speed_is_rejected(self):
        with self.assertRaises(ValueError):
            MODULE.straight_nav_settings({"straight_nav_linear_speed_mps": 0.51})

    def test_doubled_straight_speed_is_accepted(self):
        settings = MODULE.straight_nav_settings({
            "straight_nav_linear_speed_mps": 0.45,
            "straight_nav_angular_speed_radps": 0.90,
        })
        self.assertAlmostEqual(settings["linear_speed_mps"], 0.45)
        self.assertAlmostEqual(settings["angular_speed_radps"], 0.90)

    def test_approach_speed_uses_braking_distance(self):
        settings = MODULE.straight_nav_settings({
            "straight_nav_linear_speed_mps": 0.40,
            "straight_nav_position_tolerance_m": 0.10,
            "straight_nav_approach_decel_mps2": 0.12,
            "straight_nav_approach_min_speed_mps": 0.08,
        })
        navigator = MODULE.StraightNavigator(settings, timeout_s=60)
        self.assertAlmostEqual(navigator._approach_speed(1.0), 0.40)
        self.assertAlmostEqual(navigator._approach_speed(0.76), math.sqrt(0.1584))
        self.assertAlmostEqual(navigator._approach_speed(0.50), math.sqrt(0.096))
        self.assertAlmostEqual(navigator._approach_speed(0.12), 0.08)

    def test_approach_minimum_speed_cannot_exceed_cruise_speed(self):
        with self.assertRaises(ValueError):
            MODULE.straight_nav_settings({
                "straight_nav_linear_speed_mps": 0.10,
                "straight_nav_approach_min_speed_mps": 0.12,
            })

    def test_static_map_mode_loads_and_disables_mapping(self):
        with tempfile.TemporaryDirectory() as root:
            root_path = Path(root)
            (root_path / "static_map").mkdir()
            plugin = MODULE.ControlledSpatialPlugin({
                "static_map_mode": True,
                "static_map_name": "static_map",
                "native_slam_pcd_dir": root,
                "native_slam_db_path": str(root_path / "spatial.db"),
            }, namespace="", executor=None)
            try:
                plugin.node = object()
                plugin._localization_mode = lambda action, map_name=None: {
                    "state": "static" if action == "static" else action
                }
                plugin.pose = {"x": 1.0, "y": 2.0, "yaw": 0.1}
                plugin.pose_received = time.monotonic()
                plugin.pose_source = "tf:map->base_link"
                plugin.localized_after = 0.0
                result = plugin._dispatch(
                    "load_map", {"map_name": "static_map"}, map_worker=True)
                self.assertEqual(result["state"], "localizing")
                self.assertEqual(plugin.active_map, "static_map")
            finally:
                plugin.store.close()

    def test_static_map_state_file_overrides_configured_default(self):
        with tempfile.TemporaryDirectory() as root:
            root_path = Path(root)
            control_dir = root_path / "control"
            control_dir.mkdir()
            state_file = control_dir / "state.json"
            state_file.write_text(
                json.dumps({"mode": "static", "map_name": "installed_map"}),
                encoding="utf-8",
            )
            plugin = MODULE.ControlledSpatialPlugin({
                "static_map_mode": True,
                "static_map_name": "configured_default",
                "localization_state_file": str(state_file),
                "native_slam_pcd_dir": str(root_path / "maps"),
                "native_slam_db_path": str(root_path / "spatial.db"),
            }, namespace="", executor=None)
            try:
                self.assertEqual(plugin.static_map_name, "installed_map")
            finally:
                plugin.store.close()

    def test_archive_generates_map_server_yaml_and_pgm(self):
        with tempfile.TemporaryDirectory() as root:
            root_path = Path(root)
            plugin = MODULE.ControlledSpatialPlugin({
                "native_slam_pcd_dir": str(root_path / "maps"),
                "native_slam_db_path": str(root_path / "spatial.db"),
                "vendor_map_dir": str(root_path / "vendor"),
            }, namespace="", executor=None)
            plugin.vendor_dir.mkdir()
            (plugin.vendor_dir / "room.data").write_bytes(b"native")
            plugin.mapping_start_pose = {"x": 0.0, "y": 0.0, "yaw": 0.0}
            plugin.grid = SimpleNamespace(
                info=SimpleNamespace(
                    width=2,
                    height=2,
                    resolution=0.05,
                    origin=SimpleNamespace(
                        position=SimpleNamespace(x=1.0, y=2.0),
                        orientation=SimpleNamespace(
                            x=0.0, y=0.0, z=0.0, w=1.0
                        ),
                    ),
                ),
                data=[0, -1, 100, 0],
            )
            try:
                target = plugin._archive("room")
                self.assertTrue((target / "room.pgm").is_file())
                self.assertTrue((target / "room.yaml").is_file())
                image = (target / "room.pgm").read_bytes()
                self.assertTrue(image.startswith(b"P5\n2 2\n255\n"))
                self.assertEqual(len(image.rsplit(b"\n", 1)[1]), 4)
                manifest = (target / "room.yaml").read_text()
                self.assertIn("image: room.pgm", manifest)
                self.assertIn("resolution: 0.05", manifest)
                self.assertIn("origin: [1, 2, 0]", manifest)
            finally:
                plugin.store.close()

    def test_existing_map_yaml_preserves_unknown_pixels(self):
        with tempfile.TemporaryDirectory() as root:
            target = Path(root) / "room"
            target.mkdir()
            yaml_path = target / "room.yaml"
            yaml_path.write_text(
                "image: room.pgm\nfree_thresh: 0.25\n",
                encoding="utf-8",
            )
            (target / "room.pgm").write_bytes(b"P5\n1 1\n255\n\xcd")
            plugin = MODULE.ControlledSpatialPlugin.__new__(
                MODULE.ControlledSpatialPlugin)

            plugin._ensure_map_server_artifacts(target, "room")

            self.assertIn(
                "free_thresh: 0.196",
                yaml_path.read_text(encoding="utf-8"),
            )
            backup = Path(str(yaml_path) + ".before_unknown_fix")
            self.assertIn(
                "free_thresh: 0.25",
                backup.read_text(encoding="utf-8"),
            )
            self.assertFalse(
                MODULE.ControlledSpatialPlugin._normalize_map_free_threshold(
                    yaml_path))

    def test_load_map_restarts_when_yaml_threshold_is_corrected(self):
        with tempfile.TemporaryDirectory() as root:
            root_path = Path(root)
            target = root_path / "room"
            target.mkdir()
            (target / "room.yaml").write_text(
                "image: room.pgm\nfree_thresh: 0.25\n",
                encoding="utf-8",
            )
            plugin = MODULE.ControlledSpatialPlugin({
                "static_map_mode": True,
                "static_map_name": "room",
                "native_slam_pcd_dir": root,
                "native_slam_db_path": str(root_path / "spatial.db"),
            }, namespace="", executor=None)
            plugin.node = object()
            plugin.active_map = "room"
            plugin.localization_verified = True
            plugin.pose = {"x": 0.0, "y": 0.0, "yaw": 0.0}
            plugin.pose_received = time.monotonic()
            plugin._localization_mode = Mock(return_value={"state": "static"})
            plugin._wait_until = lambda *_: True

            def missing_pose():
                raise RuntimeError("no pose")

            plugin.current_pose = missing_pose
            try:
                result = plugin._dispatch(
                    "load_map", {"map_name": "room"}, map_worker=True)
                self.assertEqual(result["state"], "localizing")
                plugin._localization_mode.assert_called_once_with(
                    "static", "room")
            finally:
                plugin.store.close()

    def test_start_mapping_rejects_stale_scan_before_mode_switch(self):
        with tempfile.TemporaryDirectory() as root:
            root_path = Path(root)
            plugin = MODULE.ControlledSpatialPlugin({
                "static_map_mode": True,
                "static_map_name": "old",
                "native_slam_pcd_dir": str(root_path / "maps"),
                "native_slam_db_path": str(root_path / "spatial.db"),
            }, namespace="", executor=None)
            plugin.scan_received = 0.0
            plugin._localization_mode = Mock()
            plugin._call = Mock()
            plugin.node = object()
            try:
                result = plugin.dispatch("start_mapping", {"map_name": "new"})
                self.assertEqual(result["state"], "error")
                plugin._localization_mode.assert_not_called()
                plugin._call.assert_not_called()
            finally:
                plugin.store.close()

    def test_start_mapping_rolls_back_when_vendor_name_exists(self):
        with tempfile.TemporaryDirectory() as root:
            root_path = Path(root)
            plugin = MODULE.ControlledSpatialPlugin({
                "static_map_mode": True,
                "static_map_name": "old",
                "native_slam_pcd_dir": str(root_path / "maps"),
                "native_slam_db_path": str(root_path / "spatial.db"),
            }, namespace="", executor=None)
            plugin.scan_received = time.monotonic()
            plugin.active_map = "old"
            plugin._localization_mode = Mock()
            plugin._call = Mock(return_value=SimpleNamespace(map_names=["new"]))
            plugin._notify = Mock()
            plugin.node = object()
            try:
                result = plugin.dispatch("start_mapping", {"map_name": "new"})
                self.assertEqual(result["state"], "executing")
                plugin.response_sent(result["action_id"])
                final = wait_for_map_operation(plugin, result["action_id"])
                self.assertEqual(final["status"], "error")
                self.assertEqual(plugin.active_map, "old")
                self.assertFalse(plugin.mapping)
                self.assertEqual(
                    plugin._localization_mode.call_args_list[0].args,
                    ("mapping",),
                )
                self.assertEqual(
                    plugin._localization_mode.call_args_list[1].args,
                    ("static", "old"),
                )
            finally:
                plugin.store.close()

    def test_start_mapping_rolls_back_when_mode_switch_fails(self):
        with tempfile.TemporaryDirectory() as root:
            root_path = Path(root)
            plugin = MODULE.ControlledSpatialPlugin({
                "static_map_mode": True,
                "static_map_name": "old",
                "native_slam_pcd_dir": str(root_path / "maps"),
                "native_slam_db_path": str(root_path / "spatial.db"),
            }, namespace="", executor=None)
            plugin.scan_received = time.monotonic()
            plugin.active_map = "old"
            plugin.static_map_name = "old"
            plugin._localization_mode = Mock(side_effect=[
                RuntimeError("mapping service failed"),
                None,
            ])
            plugin._notify = Mock()
            plugin.node = object()
            try:
                result = plugin.dispatch(
                    "start_mapping", {"map_name": "new"})
                plugin.response_sent(result["action_id"])
                final = wait_for_map_operation(plugin, result["action_id"])
                self.assertEqual(final["status"], "error")
                self.assertIn(
                    "mapping service failed", final["result"]["error"])
                self.assertEqual(
                    plugin._localization_mode.call_args_list[0].args,
                    ("mapping",),
                )
                self.assertEqual(
                    plugin._localization_mode.call_args_list[1].args,
                    ("static", "old"),
                )
                self.assertEqual(plugin.active_map, "old")
                self.assertFalse(plugin.mapping)
                self.assertFalse(plugin.localization_verified)
            finally:
                plugin.store.close()

    def test_start_mapping_uses_static_map_for_rollback_without_active_map(self):
        with tempfile.TemporaryDirectory() as root:
            root_path = Path(root)
            plugin = MODULE.ControlledSpatialPlugin({
                "static_map_mode": True,
                "static_map_name": "old",
                "native_slam_pcd_dir": str(root_path / "maps"),
                "native_slam_db_path": str(root_path / "spatial.db"),
            }, namespace="", executor=None)
            plugin.scan_received = time.monotonic()
            plugin.active_map = None
            plugin.static_map_name = "old"
            plugin._localization_mode = Mock(side_effect=[
                RuntimeError("mapping service failed"),
                None,
            ])
            plugin._notify = Mock()
            plugin.node = object()
            try:
                result = plugin.dispatch(
                    "start_mapping", {"map_name": "new"})
                plugin.response_sent(result["action_id"])
                final = wait_for_map_operation(plugin, result["action_id"])
                self.assertEqual(final["status"], "error")
                self.assertEqual(
                    plugin._localization_mode.call_args_list[1].args,
                    ("static", "old"),
                )
                self.assertEqual(plugin.active_map, "old")
            finally:
                plugin.store.close()

    def test_start_mapping_reports_rollback_failure(self):
        with tempfile.TemporaryDirectory() as root:
            root_path = Path(root)
            plugin = MODULE.ControlledSpatialPlugin({
                "static_map_mode": True,
                "static_map_name": "old",
                "native_slam_pcd_dir": str(root_path / "maps"),
                "native_slam_db_path": str(root_path / "spatial.db"),
            }, namespace="", executor=None)
            plugin.scan_received = time.monotonic()
            plugin.active_map = "old"
            plugin.static_map_name = "old"
            plugin._localization_mode = Mock(side_effect=[
                RuntimeError("mapping service failed"),
                RuntimeError("static restore failed"),
                RuntimeError("idle restore failed"),
            ])
            plugin._notify = Mock()
            plugin.node = object()
            try:
                result = plugin.dispatch(
                    "start_mapping", {"map_name": "new"})
                plugin.response_sent(result["action_id"])
                final = wait_for_map_operation(plugin, result["action_id"])
                self.assertEqual(final["status"], "error")
                self.assertIn(
                    "mapping service failed", final["result"]["error"])
                self.assertIn(
                    "static restore failed", final["result"]["error"])
            finally:
                plugin.store.close()

    def test_stop_mapping_waits_for_static_localization(self):
        with tempfile.TemporaryDirectory() as root:
            root_path = Path(root)
            plugin = MODULE.ControlledSpatialPlugin({
                "static_map_mode": True,
                "static_map_name": "old",
                "native_slam_pcd_dir": str(root_path / "maps"),
                "native_slam_db_path": str(root_path / "spatial.db"),
                "require_origin_localization": True,
            }, namespace="", executor=None)
            mapping_pose = {"x": 1.0, "y": 2.0, "yaw": 0.2}
            plugin.mapping = True
            plugin.active_map = "room"
            plugin.grid = object()
            plugin.mapping_start_pose = {"x": 0.0, "y": 0.0, "yaw": 0.0}
            plugin.current_pose = lambda: dict(mapping_pose)
            plugin._call = Mock()
            plugin._archive = Mock(return_value=root_path / "archive")
            plugin._localization_mode = Mock(
                return_value={"state": "static", "map_name": "room"})

            def wait_until(ready, timeout=8):
                if plugin.grid is None:
                    plugin.grid = object()
                return ready()

            def localize(seed):
                plugin.localization_verified = True
                return dict(seed)

            plugin._wait_until = wait_until
            plugin._localize = Mock(side_effect=localize)
            try:
                result = plugin._dispatch(
                    "stop_mapping", {}, map_worker=True)
                self.assertEqual(result["state"], "saved")
                self.assertTrue(result["localization_verified"])
                self.assertEqual(result["seed_source"], "mapping_end_pose")
                plugin._localize.assert_called_once_with(mapping_pose)
                self.assertFalse(plugin.mapping)
                self.assertTrue(plugin.localization_verified)
            finally:
                plugin.store.close()

    def test_stop_mapping_does_not_complete_when_amcl_seed_fails(self):
        with tempfile.TemporaryDirectory() as root:
            root_path = Path(root)
            plugin = MODULE.ControlledSpatialPlugin({
                "static_map_mode": True,
                "static_map_name": "old",
                "native_slam_pcd_dir": str(root_path / "maps"),
                "native_slam_db_path": str(root_path / "spatial.db"),
                "require_origin_localization": True,
            }, namespace="", executor=None)
            plugin.mapping = True
            plugin.active_map = "room"
            plugin.grid = object()
            plugin.mapping_start_pose = {"x": 0.0, "y": 0.0, "yaw": 0.0}
            plugin.current_pose = lambda: {
                "x": 1.0, "y": 2.0, "yaw": 0.2}
            plugin._call = Mock()
            plugin._archive = Mock(return_value=root_path / "archive")
            plugin._localization_mode = Mock(
                return_value={"state": "static", "map_name": "room"})

            def wait_until(ready, timeout=8):
                if plugin.grid is None:
                    plugin.grid = object()
                return ready()

            plugin._wait_until = wait_until
            plugin._localize = Mock(
                side_effect=RuntimeError("AMCL did not settle"))
            try:
                result = plugin._dispatch(
                    "stop_mapping", {}, map_worker=True)
                self.assertEqual(result["state"], "localizing")
                self.assertTrue(result["map_saved"])
                self.assertEqual(result["error"], "AMCL did not settle")
                self.assertFalse(plugin.mapping)
                self.assertFalse(plugin.localization_verified)
            finally:
                plugin.store.close()

    def test_stop_mapping_localizing_result_is_not_acp_completed(self):
        plugin = MODULE.ControlledSpatialPlugin.__new__(MODULE.ControlledSpatialPlugin)
        plugin.lock = threading.RLock()
        plugin.node = object()
        plugin.nav = None
        plugin.mapping = True
        plugin.active_map = "room"
        plugin.map_operation = None
        plugin.last_map_operation = None
        plugin.last_error = ""
        plugin._dispatch = lambda action, args, map_worker=False: {
            "state": "localizing",
            "map_saved": True,
            "localization_verified": False,
            "error": "AMCL did not settle",
        }
        plugin._notify = Mock()
        result = plugin._begin_map_operation("stop_mapping", {})
        plugin.response_sent(result["action_id"])
        final = wait_for_map_operation(plugin, result["action_id"])
        self.assertEqual(final["status"], "error")
        self.assertEqual(final["result"]["state"], "localizing")
        self.assertTrue(final["result"]["map_saved"])

    def test_load_map_runs_in_background_and_notifies_completion(self):
        plugin = MODULE.ControlledSpatialPlugin.__new__(MODULE.ControlledSpatialPlugin)
        plugin.lock = threading.RLock()
        plugin.node = object()
        plugin.nav = None
        plugin.map_operation = None
        plugin.last_map_operation = None
        plugin.last_error = ""
        plugin.mapping = False
        plugin.active_map = "old"
        plugin.static_map_mode = False
        started = threading.Event()
        release = threading.Event()
        notifications = []

        def run_map(action, args, map_worker=False):
            self.assertTrue(map_worker)
            self.assertEqual(action, "load_map")
            started.set()
            release.wait(1.0)
            return {"state": "localized", "map_name": "room"}

        plugin._dispatch = run_map
        plugin._notify = lambda action_id, status, result: notifications.append(
            (action_id, status, result))
        result = plugin._begin_map_operation(
            "load_map", {"map_name": "room"})
        self.assertEqual(result["state"], "executing")
        self.assertEqual(
            getattr(type(result["action_id"]), "response_mark", None),
            "panther_map_action",
        )
        self.assertTrue(started.wait(1.0))
        release.set()
        final = wait_for_map_operation(plugin, result["action_id"])
        self.assertEqual(final["status"], "completed")
        self.assertEqual(final["result"]["state"], "localized")
        self.assertEqual(notifications, [])
        plugin.response_sent(result["action_id"])
        deadline = time.monotonic() + 1.0
        while not notifications and time.monotonic() < deadline:
            time.sleep(0.01)
        self.assertEqual(notifications[0][0], result["action_id"])
        self.assertEqual(notifications[0][1], "completed")

    def test_map_operation_rejects_concurrent_transition(self):
        plugin = MODULE.ControlledSpatialPlugin.__new__(MODULE.ControlledSpatialPlugin)
        plugin.lock = threading.RLock()
        plugin.map_operation = {
            "action_id": "existing",
            "operation": "load_map",
            "state": "running",
        }
        result = plugin._begin_map_operation(
            "load_map", {"map_name": "room"})
        self.assertEqual(result["state"], "busy")

    def test_host_localization_assets_are_packaged(self):
        deploy_dir = MODULE_PATH.parent / "deploy" / "localization"
        expected = {
            "amcl_formal.yaml",
            "ekf_mh3.yaml",
            "install_host_localization.sh",
            "localization_mode_manager.py",
            "panther-ekf.service",
            "panther-localization-mode-manager.service",
            "panther-mapping-slam.service",
            "panther-slam-launcher.conf",
            "panther-static-localization.service",
            "slam-ekf-order.conf",
            "slam_start.sh",
            "start_static_localization.sh",
        }
        self.assertEqual(
            expected - {path.name for path in deploy_dir.iterdir() if path.is_file()},
            set(),
        )
        installer = (deploy_dir / "install_host_localization.sh").read_text()
        self.assertIn("panther-localization-mode-manager.service", installer)
        self.assertIn("--lidar-mode", installer)
        self.assertIn("panther_lidar_mode", installer)
        self.assertIn("static_map.path", installer)
        self.assertIn("slam:=false", installer)
        launcher = (deploy_dir / "slam_start.sh").read_text()
        self.assertIn('LIDAR_MODE_FILE="/home/unix_ai/config/panther_lidar_mode"',
                      launcher)
        self.assertIn('if [[ "${LIDAR_MODE}" == "dual" ]]', launcher)
        self.assertIn('wait -n "${PIDS[@]}"', launcher)
        self.assertIn("slam:=false", launcher)
        launcher_dropin = (
            deploy_dir / "panther-slam-launcher.conf"
        ).read_text()
        self.assertIn("Type=simple", launcher_dropin)
        self.assertIn("Restart=on-failure", launcher_dropin)
        self.assertIn("KillMode=control-group", launcher_dropin)
        static_unit = (
            deploy_dir / "panther-static-localization.service"
        ).read_text()
        mapping_unit = (
            deploy_dir / "panther-mapping-slam.service"
        ).read_text()
        self.assertIn("Before=slam.service", static_unit)
        self.assertIn(
            "Conflicts=panther-static-localization.service", mapping_unit)
        amcl = (deploy_dir / "amcl_formal.yaml").read_text()
        self.assertIn("set_initial_pose: false", amcl)
        self.assertNotIn("\n    initial_pose:", amcl)

    def test_live_tf_never_sets_localization_verified_directly(self):
        plugin = MODULE.ControlledSpatialPlugin.__new__(
            MODULE.ControlledSpatialPlugin
        )
        plugin.lock = threading.RLock()
        plugin.static_map_mode = True
        plugin.active_map = "room"
        plugin.mapping = False
        plugin.config = {"base_frame": "base_link"}
        plugin.pose_stamp_after = 0.0
        plugin.pose_source = None
        plugin.pose_stamp = 0.0
        plugin.localization_verified = False
        plugin.localization_target = None
        plugin.last_error = ""
        plugin.mapping_start_pose = None
        plugin.grid = object()
        plugin.pose = None
        plugin.pose_received = 0.0
        plugin.node = SimpleNamespace(
            get_clock=lambda: SimpleNamespace(
                now=lambda: SimpleNamespace(nanoseconds=100_100_000_000)
            )
        )

        def transform(x, y, yaw):
            return SimpleNamespace(
                header=SimpleNamespace(
                    stamp=SimpleNamespace(sec=100, nanosec=0),
                ),
                transform=SimpleNamespace(
                    translation=SimpleNamespace(x=x, y=y, z=0.0),
                    rotation=SimpleNamespace(
                        x=0.0,
                        y=0.0,
                        z=math.sin(yaw / 2.0),
                        w=math.cos(yaw / 2.0),
                    ),
                ),
            )

        plugin.tf_buffer = SimpleNamespace(
            lookup_transform=Mock(return_value=transform(1.0, 2.0, 0.1))
        )
        fake_rclpy = ModuleType("rclpy")
        fake_rclpy.__path__ = []
        fake_rclpy_time = ModuleType("rclpy.time")
        fake_rclpy_time.Time = lambda: None
        fake_rclpy.time = fake_rclpy_time
        with mock.patch.dict(
                sys.modules,
                {"rclpy": fake_rclpy, "rclpy.time": fake_rclpy_time}):
            plugin._tf_pose()
            self.assertFalse(plugin.localization_verified)

            plugin.localization_target = {"x": 3.0, "y": 4.0, "yaw": 0.1}
            plugin.pose_source = None
            plugin._tf_pose()
            self.assertFalse(plugin.localization_verified)

            plugin.localization_target = {"x": 1.05, "y": 2.0, "yaw": 0.15}
            plugin.pose_source = None
            plugin._tf_pose()
            self.assertFalse(plugin.localization_verified)
            self.assertEqual(
                plugin.localization_target,
                {"x": 1.05, "y": 2.0, "yaw": 0.15},
            )

    def test_static_localize_waits_for_initialpose_subscriber(self):
        plugin = MODULE.ControlledSpatialPlugin.__new__(
            MODULE.ControlledSpatialPlugin
        )
        plugin.lock = threading.RLock()
        plugin.mapping = False
        plugin.active_map = "room"
        plugin.grid = object()
        plugin.static_map_mode = True
        plugin.nav = None
        plugin.config = {}
        plugin._require_scan = lambda: None
        plugin.initial_pose_pub = SimpleNamespace(
            get_subscription_count=lambda: 0
        )
        plugin._wait_until = Mock(return_value=False)
        with self.assertRaisesRegex(
                RuntimeError, "localization subscriber"):
            plugin._localize({"x": 0.0, "y": 0.0, "yaw": 0.0})
        plugin._wait_until.assert_called_once()

    def test_static_load_reports_mapping_start_without_p0(self):
        with tempfile.TemporaryDirectory() as root:
            root_path = Path(root)
            (root_path / "room").mkdir()
            plugin = MODULE.ControlledSpatialPlugin({
                "static_map_mode": True,
                "static_map_name": "other",
                "native_slam_pcd_dir": root,
                "native_slam_db_path": str(root_path / "spatial.db"),
            }, namespace="", executor=None)
            start = {"x": 0.04, "y": -0.1, "yaw": 0.35}
            plugin.store.save_map("room", root_path / "room", start)
            plugin.node = object()
            plugin.grid = object()
            plugin._localization_mode = lambda action, map_name=None: {
                "state": "static" if action == "static" else action
            }
            plugin._localize = Mock(return_value=start)
            try:
                result = plugin._dispatch(
                    "load_map", {"map_name": "room"}, map_worker=True)
                self.assertEqual(result["state"], "localized")
                self.assertEqual(result["seed_source"], "mapping_start_pose")
                plugin._localize.assert_called_once_with(start)
            finally:
                plugin.store.close()

    def test_static_load_timeout_stays_localizing_until_seed_matches(self):
        with tempfile.TemporaryDirectory() as root:
            root_path = Path(root)
            (root_path / "room").mkdir()
            plugin = MODULE.ControlledSpatialPlugin({
                "static_map_mode": True,
                "static_map_name": "other",
                "native_slam_pcd_dir": root,
                "native_slam_db_path": str(root_path / "spatial.db"),
            }, namespace="", executor=None)
            start = {"x": 0.04, "y": -0.1, "yaw": 0.35}
            plugin.store.save_map("room", root_path / "room", start)
            plugin.node = object()
            plugin.grid = object()
            plugin._localization_mode = lambda action, map_name=None: {
                "state": "static" if action == "static" else action
            }
            plugin._localize = Mock(
                side_effect=RuntimeError("SLAM pose did not settle")
            )
            try:
                result = plugin._dispatch(
                    "load_map", {"map_name": "room"}, map_worker=True)
                self.assertEqual(result["state"], "localizing")
                self.assertEqual(result["error"], "SLAM pose did not settle")
                self.assertFalse(plugin.localization_verified)
            finally:
                plugin.store.close()

    def test_static_delete_removes_archive_without_vendor_service(self):
        with tempfile.TemporaryDirectory() as root:
            root_path = Path(root)
            target = root_path / "maps" / "room"
            target.mkdir(parents=True)
            (target / "occupancy.npz").write_bytes(b"archive")
            vendor = root_path / "native"
            vendor.mkdir()
            (vendor / "room.pgm").write_bytes(b"pgm")
            (vendor / "room2.pgm").write_bytes(b"keep")
            plugin = MODULE.ControlledSpatialPlugin({
                "static_map_mode": True,
                "static_map_name": "other",
                "native_slam_pcd_dir": str(root_path / "maps"),
                "native_slam_db_path": str(root_path / "spatial.db"),
                "vendor_map_dir": str(vendor),
            }, namespace="", executor=None)
            plugin.active_map = "other"
            plugin.store.save_map("room", target)
            plugin._call = Mock()
            try:
                result = plugin._dispatch("delete_map", {"map_name": "room"})
                self.assertEqual(result, {"state": "deleted", "map_name": "room"})
                plugin._call.assert_not_called()
                self.assertFalse(target.exists())
                self.assertFalse((vendor / "room.pgm").exists())
                self.assertTrue((vendor / "room2.pgm").exists())
            finally:
                plugin.store.close()

    def test_cross_track_retry_limit_accepts_five_and_rejects_six(self):
        settings = MODULE.straight_nav_settings({
            "straight_nav_cross_track_retry_limit": 5,
        })
        self.assertEqual(settings["cross_track_retry_limit"], 5)
        with self.assertRaises(ValueError):
            MODULE.straight_nav_settings({
                "straight_nav_cross_track_retry_limit": 6,
            })

    def test_straight_command_publishes_twist(self):
        class FakeTwist:
            def __init__(self):
                self.linear = SimpleNamespace(x=0.0)
                self.angular = SimpleNamespace(z=0.0)

        class FakePublisher:
            def __init__(self):
                self.messages = []

            def publish(self, message):
                self.messages.append(message)

        plugin = MODULE.ControlledSpatialPlugin.__new__(MODULE.ControlledSpatialPlugin)
        plugin.twist_type = FakeTwist
        plugin.straight_cmd_pub = FakePublisher()
        plugin.straight_settings = MODULE.straight_nav_settings({})

        self.assertTrue(plugin._publish_straight_cmd(0.12, -0.2))
        self.assertAlmostEqual(plugin.straight_cmd_pub.messages[-1].linear.x, 0.12)
        self.assertAlmostEqual(plugin.straight_cmd_pub.messages[-1].angular.z, -0.2)
        self.assertTrue(plugin._stop_straight_cmd())
        self.assertAlmostEqual(plugin.straight_cmd_pub.messages[-1].linear.x, 0.0)
        self.assertAlmostEqual(plugin.straight_cmd_pub.messages[-1].angular.z, 0.0)

    def test_invalid_topic_and_reverse_command_are_rejected(self):
        with self.assertRaises(ValueError):
            MODULE.straight_nav_settings({"straight_nav_cmd_topic": "cmd_vel"})

        class FakeTwist:
            def __init__(self):
                self.linear = SimpleNamespace(x=0.0)
                self.angular = SimpleNamespace(z=0.0)

        class FakePublisher:
            def publish(self, message):
                pass

        plugin = MODULE.ControlledSpatialPlugin.__new__(MODULE.ControlledSpatialPlugin)
        plugin.twist_type = FakeTwist
        plugin.straight_cmd_pub = FakePublisher()
        plugin.straight_settings = MODULE.straight_nav_settings({})
        with self.assertRaises(ValueError):
            plugin._publish_straight_cmd(-0.01, 0.0)

    def test_state_machine_turns_drives_and_finishes(self):
        settings = MODULE.straight_nav_settings({
            "straight_nav_yaw_tolerance_rad": math.radians(1.0),
            "straight_nav_position_tolerance_m": 0.05,
        })
        plan = MODULE.build_straight_plan(
            {"x": 0.0, "y": 0.0, "yaw": 0.0},
            {"x": 2.0, "y": 0.0, "yaw": 1.0},
        )
        navigator = MODULE.StraightNavigator(settings, timeout_s=60)
        navigator.start(plan, now=0.0)

        turn = navigator.tick(
            {"x": 0.0, "y": 0.0, "yaw": -0.2},
            pose_age_s=0.0, costmap_age_s=0.0,
            rotation_clear=True, segment_clear=True, now=0.1,
        )
        self.assertEqual(turn.phase, "turn_to_travel")
        self.assertEqual(turn.linear_x, 0.0)
        self.assertGreater(turn.angular_z, 0.0)

        aligned = navigator.tick(
            {"x": 0.0, "y": 0.0, "yaw": 0.0},
            pose_age_s=0.0, costmap_age_s=0.0,
            rotation_clear=True, segment_clear=True, now=0.2,
        )
        self.assertEqual(aligned.phase, "drive")
        self.assertEqual(aligned.linear_x, 0.0)

        drive = navigator.tick(
            {"x": 0.0, "y": 0.0, "yaw": 0.0},
            pose_age_s=0.0, costmap_age_s=0.0,
            rotation_clear=True, segment_clear=True, now=0.3,
        )
        self.assertEqual(drive.phase, "drive")
        self.assertGreater(drive.linear_x, 0.0)

        final_turn = navigator.tick(
            {"x": 2.0, "y": 0.0, "yaw": 0.0},
            pose_age_s=0.0, costmap_age_s=0.0,
            rotation_clear=True, segment_clear=True, now=0.4,
        )
        self.assertEqual(final_turn.phase, "turn_to_final")

        final_aligned = navigator.tick(
            {"x": 2.0, "y": 0.0, "yaw": 1.0},
            pose_age_s=0.0, costmap_age_s=0.0,
            rotation_clear=True, segment_clear=True, now=0.5,
        )
        self.assertEqual(final_aligned.phase, "settle_final")
        self.assertFalse(final_aligned.terminal)
        completed = navigator.tick(
            {"x": 2.0, "y": 0.0, "yaw": 1.0},
            pose_age_s=0.0, costmap_age_s=0.0,
            rotation_clear=True, segment_clear=True, now=1.31,
        )
        self.assertEqual(completed.phase, "completed")
        self.assertTrue(completed.terminal)

    def test_pass_through_waypoint_finishes_without_final_rotation(self):
        settings = MODULE.straight_nav_settings({
            "straight_nav_position_tolerance_m": 0.05,
            "straight_nav_yaw_tolerance_rad": 0.1,
        })
        plan = MODULE.build_straight_plan(
            {"x": 0.0, "y": 0.0, "yaw": 0.0},
            {"x": 1.0, "y": 0.0, "yaw": 1.2},
        )
        navigator = MODULE.StraightNavigator(settings, timeout_s=60)
        navigator.start(plan, now=0.0, pass_through=True)
        self.assertEqual(navigator.phase, "drive")
        reached = navigator.tick(
            {"x": 1.0, "y": 0.0, "yaw": 0.2},
            pose_age_s=0.0, costmap_age_s=0.0,
            rotation_clear=True, segment_clear=True, now=0.1,
        )
        self.assertEqual(reached.phase, "completed")
        self.assertTrue(reached.terminal)
        self.assertEqual(reached.linear_x, 0.0)
        self.assertEqual(reached.angular_z, 0.0)

    def test_blocked_path_stops_and_resumes_after_clear_hold(self):
        settings = MODULE.straight_nav_settings({
            "straight_nav_obstacle_clear_hold_s": 1.0,
        })
        plan = MODULE.build_straight_plan(
            {"x": 0.0, "y": 0.0, "yaw": 0.0},
            {"x": 2.0, "y": 0.0, "yaw": 0.0},
        )
        navigator = MODULE.StraightNavigator(settings, timeout_s=60)
        navigator.start(plan, now=0.0)
        navigator.tick(
            {"x": 0.0, "y": 0.0, "yaw": 0.0},
            pose_age_s=0.0, costmap_age_s=0.0,
            rotation_clear=True, segment_clear=True, now=0.1,
        )
        blocked = navigator.tick(
            {"x": 0.2, "y": 0.0, "yaw": 0.0},
            pose_age_s=0.0, costmap_age_s=0.0,
            rotation_clear=True, segment_clear=False, now=0.2,
        )
        self.assertEqual(blocked.phase, "wait_for_clear")
        self.assertEqual(blocked.linear_x, 0.0)

        confirming = navigator.tick(
            {"x": 0.2, "y": 0.0, "yaw": 0.0},
            pose_age_s=0.0, costmap_age_s=0.0,
            rotation_clear=True, segment_clear=True, now=0.5,
        )
        self.assertEqual(confirming.phase, "wait_for_clear")
        resumed = navigator.tick(
            {"x": 0.2, "y": 0.0, "yaw": 0.0},
            pose_age_s=0.0, costmap_age_s=0.0,
            rotation_clear=True, segment_clear=True, now=1.51,
        )
        self.assertEqual(resumed.phase, "turn_to_travel")
        self.assertEqual(resumed.linear_x, 0.0)
        self.assertAlmostEqual(navigator.plan.start_x, 0.2)

    def test_blocked_path_probes_clear_side_and_rebuilds_plan(self):
        settings = MODULE.straight_nav_settings({
            "straight_nav_obstacle_probe_enabled": True,
            "straight_nav_obstacle_probe_after_s": 1.0,
            "straight_nav_obstacle_probe_angle_deg": 30.0,
            "straight_nav_obstacle_probe_nudge_m": 0.30,
            "straight_nav_obstacle_probe_speed_mps": 0.12,
            "straight_nav_obstacle_clear_hold_s": 0.5,
            "straight_nav_max_cross_track_m": 0.20,
            "straight_nav_position_tolerance_m": 0.05,
        })
        plan = MODULE.build_straight_plan(
            {"x": 0.0, "y": 0.0, "yaw": 0.0},
            {"x": 2.0, "y": 0.0, "yaw": 0.0},
        )
        navigator = MODULE.StraightNavigator(settings, timeout_s=60)
        navigator.start(plan, now=0.0)
        navigator.tick(
            {"x": 0.0, "y": 0.0, "yaw": 0.0},
            pose_age_s=0.0, costmap_age_s=0.0,
            rotation_clear=True, segment_clear=True, now=0.1,
        )
        blocked = navigator.tick(
            {"x": 0.1, "y": 0.0, "yaw": 0.0},
            pose_age_s=0.0, costmap_age_s=0.0,
            rotation_clear=True, segment_clear=False, now=0.2,
        )
        self.assertEqual(blocked.phase, "wait_for_clear")

        probing = navigator.tick(
            {"x": 0.1, "y": 0.0, "yaw": 0.0},
            pose_age_s=0.0, costmap_age_s=0.0,
            rotation_clear=True, segment_clear=False,
            probe_left_clear=True, probe_right_clear=False,
            now=1.3,
        )
        self.assertEqual(probing.phase, "probe_turn")
        self.assertEqual(navigator.probe_side, "left")

        turning = navigator.tick(
            {"x": 0.1, "y": 0.0, "yaw": 0.0},
            pose_age_s=0.0, costmap_age_s=0.0,
            rotation_clear=True, segment_clear=False, now=1.31,
        )
        self.assertEqual(turning.phase, "probe_turn")
        self.assertGreater(turning.angular_z, 0.0)

        aligned = navigator.tick(
            {"x": 0.1, "y": 0.0, "yaw": math.radians(30.0)},
            pose_age_s=0.0, costmap_age_s=0.0,
            rotation_clear=True, segment_clear=False, now=1.4,
        )
        self.assertEqual(aligned.phase, "probe_drive")

        nudging = navigator.tick(
            {"x": 0.1, "y": 0.0, "yaw": math.radians(30.0)},
            pose_age_s=0.0, costmap_age_s=0.0,
            rotation_clear=True, segment_clear=True, now=1.5,
        )
        self.assertEqual(nudging.phase, "probe_drive")
        self.assertAlmostEqual(
            nudging.linear_x, settings["obstacle_probe_speed_mps"])

        nudge = settings["obstacle_probe_nudge_m"] + 0.01
        resumed = navigator.tick(
            {
                "x": 0.1 + math.cos(math.radians(30.0)) * nudge,
                "y": math.sin(math.radians(30.0)) * nudge,
                "yaw": math.radians(30.0),
            },
            pose_age_s=0.0, costmap_age_s=0.0,
            rotation_clear=True, segment_clear=True, now=1.6,
        )
        self.assertEqual(resumed.phase, "probe_hold")
        self.assertAlmostEqual(navigator.plan.target_x, 2.0)
        self.assertAlmostEqual(navigator.plan.target_y, 0.0)
        self.assertEqual(navigator.obstacle_probe_attempts, 1)
        hold = settings["obstacle_probe_hold_m"] + 0.01
        rejoined = navigator.tick(
            {
                "x": 0.1 + math.cos(math.radians(30.0)) * (nudge + hold),
                "y": math.sin(math.radians(30.0)) * (nudge + hold),
                "yaw": math.radians(30.0),
            },
            pose_age_s=0.0, costmap_age_s=0.0,
            rotation_clear=True, segment_clear=True,
            rejoin_clear=True, now=1.7,
        )
        self.assertEqual(rejoined.phase, "turn_to_travel")
        self.assertAlmostEqual(navigator.plan.target_x, 2.0)
        self.assertAlmostEqual(navigator.plan.target_y, 0.0)

    def test_blocked_path_does_not_probe_without_a_clear_side(self):
        settings = MODULE.straight_nav_settings({
            "straight_nav_obstacle_probe_enabled": True,
            "straight_nav_obstacle_probe_after_s": 1.0,
        })
        plan = MODULE.build_straight_plan(
            {"x": 0.0, "y": 0.0, "yaw": 0.0},
            {"x": 2.0, "y": 0.0, "yaw": 0.0},
        )
        navigator = MODULE.StraightNavigator(settings, timeout_s=60)
        navigator.start(plan, now=0.0)
        navigator.tick(
            {"x": 0.0, "y": 0.0, "yaw": 0.0},
            pose_age_s=0.0, costmap_age_s=0.0,
            rotation_clear=True, segment_clear=True, now=0.1,
        )
        blocked = navigator.tick(
            {"x": 0.1, "y": 0.0, "yaw": 0.0},
            pose_age_s=0.0, costmap_age_s=0.0,
            rotation_clear=True, segment_clear=False, now=0.2,
        )
        self.assertEqual(blocked.phase, "wait_for_clear")
        still_blocked = navigator.tick(
            {"x": 0.1, "y": 0.0, "yaw": 0.0},
            pose_age_s=0.0, costmap_age_s=0.0,
            rotation_clear=True, segment_clear=False,
            probe_left_clear=False, probe_right_clear=False,
            now=1.3,
        )
        self.assertEqual(still_blocked.phase, "wait_for_clear")
        self.assertEqual(still_blocked.linear_x, 0.0)
        self.assertEqual(still_blocked.angular_z, 0.0)
        self.assertEqual(navigator.obstacle_probe_attempts, 0)

    def test_obstacle_probe_angle_is_relative_to_current_heading(self):
        settings = MODULE.straight_nav_settings({
            "straight_nav_obstacle_probe_enabled": True,
            "straight_nav_obstacle_probe_angle_deg": 30.0,
        })
        plan = MODULE.build_straight_plan(
            {"x": 0.0, "y": 0.0, "yaw": 0.0},
            {"x": 2.0, "y": 0.0, "yaw": 0.0},
        )
        navigator = MODULE.StraightNavigator(settings, timeout_s=60)
        navigator.start(plan, now=0.0)
        started = navigator._start_obstacle_probe(
            {"x": 0.0, "y": 0.0, "yaw": math.radians(20.0)},
            probe_left_clear=True,
            probe_right_clear=False,
        )
        self.assertTrue(started)
        self.assertAlmostEqual(
            navigator.probe_heading, math.radians(50.0))
        self.assertAlmostEqual(
            MODULE.normalize_angle(
                navigator.probe_heading - math.radians(20.0)),
            math.radians(30.0),
        )

    def test_obstacle_probe_tries_each_side_at_most_once(self):
        settings = MODULE.straight_nav_settings({
            "straight_nav_obstacle_probe_enabled": True,
            "straight_nav_obstacle_probe_attempt_limit": 2,
        })
        plan = MODULE.build_straight_plan(
            {"x": 0.0, "y": 0.0, "yaw": 0.0},
            {"x": 2.0, "y": 0.0, "yaw": 0.0},
        )
        navigator = MODULE.StraightNavigator(settings, timeout_s=60)
        navigator.start(plan, now=0.0)
        pose = {"x": 0.0, "y": 0.0, "yaw": 0.0}

        self.assertTrue(navigator._start_obstacle_probe(
            pose, probe_left_clear=False, probe_right_clear=True))
        self.assertEqual(navigator.probe_side, "right")
        self.assertTrue(navigator._start_obstacle_probe(
            pose, probe_left_clear=True, probe_right_clear=False))
        self.assertEqual(navigator.probe_side, "left")
        self.assertEqual(navigator.obstacle_probe_attempts, 2)
        self.assertFalse(navigator._start_obstacle_probe(
            pose, probe_left_clear=True, probe_right_clear=True))

    def test_obstacle_probe_chooses_the_side_with_more_clearance(self):
        settings = MODULE.straight_nav_settings({
            "straight_nav_obstacle_probe_enabled": True,
        })
        plan = MODULE.build_straight_plan(
            {"x": 0.0, "y": 0.0, "yaw": 0.0},
            {"x": 2.0, "y": 0.0, "yaw": 0.0},
        )
        navigator = MODULE.StraightNavigator(settings, timeout_s=60)
        navigator.start(plan, now=0.0)
        started = navigator._start_obstacle_probe(
            {"x": 0.0, "y": 0.0, "yaw": 0.0},
            probe_left_clear=True,
            probe_right_clear=True,
            probe_left_clearance_m=0.60,
            probe_right_clearance_m=1.00,
        )
        self.assertTrue(started)
        self.assertEqual(navigator.probe_side, "right")

    def test_start_blocked_probe_turns_before_any_forward_motion(self):
        settings = MODULE.straight_nav_settings({
            "straight_nav_obstacle_probe_enabled": True,
        })
        plan = MODULE.build_straight_plan(
            {"x": 0.0, "y": 0.0, "yaw": 0.0},
            {"x": 2.0, "y": 0.0, "yaw": 0.0},
        )
        navigator = MODULE.StraightNavigator(settings, timeout_s=60)
        navigator.start(plan, now=0.0, start_blocked=True)
        probe_started = navigator.tick(
            {"x": 0.0, "y": 0.0, "yaw": 0.0},
            pose_age_s=0.0,
            costmap_age_s=0.0,
            rotation_clear=True,
            segment_clear=False,
            probe_left_clear=True,
            probe_right_clear=True,
            probe_left_clearance_m=0.60,
            probe_right_clearance_m=1.00,
            now=0.0,
        )
        self.assertEqual(probe_started.phase, "probe_turn")
        self.assertEqual(probe_started.linear_x, 0.0)
        self.assertEqual(navigator.probe_side, "right")
        self.assertEqual(navigator.obstacle_probe_attempts, 1)
        turning = navigator.tick(
            {"x": 0.0, "y": 0.0, "yaw": 0.0},
            pose_age_s=0.0,
            costmap_age_s=0.0,
            rotation_clear=True,
            segment_clear=False,
            now=0.1,
        )
        self.assertEqual(turning.phase, "probe_turn")
        self.assertEqual(turning.linear_x, 0.0)
        self.assertNotEqual(turning.angular_z, 0.0)

    def test_probe_hold_does_not_rejoin_when_target_corridor_is_blocked(self):
        settings = MODULE.straight_nav_settings({
            "straight_nav_obstacle_probe_enabled": True,
            "straight_nav_obstacle_probe_hold_m": 0.4,
        })
        plan = MODULE.build_straight_plan(
            {"x": 0.0, "y": 0.0, "yaw": 0.0},
            {"x": 2.0, "y": 0.0, "yaw": 0.0},
        )
        navigator = MODULE.StraightNavigator(settings, timeout_s=60)
        navigator.start(plan, now=0.0)
        navigator.phase = "probe_hold"
        navigator.probe_side = "right"
        navigator.probe_heading = 0.0
        navigator.probe_hold_origin = {"x": 0.0, "y": 0.0}
        navigator.obstacle_probe_attempts = 1
        blocked_rejoin = navigator.tick(
            {"x": 0.41, "y": 0.0, "yaw": 0.0},
            pose_age_s=0.0, costmap_age_s=0.0,
            rotation_clear=True, segment_clear=True,
            rejoin_clear=False, now=0.2,
        )
        self.assertEqual(blocked_rejoin.phase, "probe_hold")
        self.assertEqual(blocked_rejoin.linear_x, 0.0)
        self.assertAlmostEqual(navigator.probe_hold_distance_used, 0.4)
        navigator.tick(
            {"x": 0.82, "y": 0.0, "yaw": 0.0},
            pose_age_s=0.0, costmap_age_s=0.0,
            rotation_clear=True, segment_clear=True,
            rejoin_clear=False, now=0.3,
        )
        navigator.tick(
            {"x": 1.23, "y": 0.0, "yaw": 0.0},
            pose_age_s=0.0, costmap_age_s=0.0,
            rotation_clear=True, segment_clear=True,
            rejoin_clear=False, now=0.4,
        )
        exhausted = navigator.tick(
            {"x": 1.64, "y": 0.0, "yaw": 0.0},
            pose_age_s=0.0, costmap_age_s=0.0,
            rotation_clear=True, segment_clear=True,
            rejoin_clear=False, now=0.5,
        )
        self.assertEqual(exhausted.phase, "wait_for_clear")

    def test_probe_attempts_reset_after_blocked_episode(self):
        settings = MODULE.straight_nav_settings({
            "straight_nav_obstacle_probe_enabled": True,
            "straight_nav_obstacle_clear_hold_s": 0.5,
        })
        plan = MODULE.build_straight_plan(
            {"x": 0.0, "y": 0.0, "yaw": 0.0},
            {"x": 2.0, "y": 0.0, "yaw": 0.0},
        )
        navigator = MODULE.StraightNavigator(settings, timeout_s=60)
        navigator.start(plan, now=0.0)
        navigator.tick(
            {"x": 0.0, "y": 0.0, "yaw": 0.0},
            pose_age_s=0.0, costmap_age_s=0.0,
            rotation_clear=True, segment_clear=True, now=0.1,
        )
        navigator.tick(
            {"x": 0.1, "y": 0.0, "yaw": 0.0},
            pose_age_s=0.0, costmap_age_s=0.0,
            rotation_clear=True, segment_clear=False, now=0.2,
        )
        navigator.obstacle_probe_attempts = 2
        navigator.probe_sides_tried.update(("left", "right"))
        navigator.tick(
            {"x": 0.1, "y": 0.0, "yaw": 0.0},
            pose_age_s=0.0, costmap_age_s=0.0,
            rotation_clear=True, segment_clear=True, now=1.0,
        )
        resumed = navigator.tick(
            {"x": 0.1, "y": 0.0, "yaw": 0.0},
            pose_age_s=0.0, costmap_age_s=0.0,
            rotation_clear=True, segment_clear=True, now=1.6,
        )
        self.assertEqual(resumed.phase, "turn_to_travel")
        self.assertEqual(resumed.linear_x, 0.0)
        self.assertAlmostEqual(navigator.plan.start_x, 0.1)
        self.assertEqual(navigator.obstacle_probe_attempts, 0)
        self.assertEqual(navigator.probe_sides_tried, set())

    def test_large_cross_track_during_obstacle_does_not_terminate(self):
        settings = MODULE.straight_nav_settings({
            "straight_nav_obstacle_probe_enabled": True,
            "straight_nav_obstacle_probe_after_s": 1.0,
            "straight_nav_max_cross_track_m": 0.10,
            "straight_nav_cross_track_retry_limit": 1,
            "straight_nav_stuck_window_s": 5.0,
        })
        plan = MODULE.build_straight_plan(
            {"x": 0.0, "y": 0.0, "yaw": 0.0},
            {"x": 2.0, "y": 0.0, "yaw": 0.0},
        )
        navigator = MODULE.StraightNavigator(settings, timeout_s=60)
        navigator.start(plan, now=0.0)
        navigator.tick(
            {"x": 0.0, "y": 0.0, "yaw": 0.0},
            pose_age_s=0.0, costmap_age_s=0.0,
            rotation_clear=True, segment_clear=True, now=0.1,
        )
        blocked = navigator.tick(
            {"x": 0.5, "y": 0.30, "yaw": 0.0},
            pose_age_s=0.0, costmap_age_s=0.0,
            rotation_clear=True, segment_clear=False,
            now=0.2,
        )
        self.assertEqual(blocked.phase, "wait_for_clear")
        probing = navigator.tick(
            {"x": 0.5, "y": 0.30, "yaw": 0.0},
            pose_age_s=0.0, costmap_age_s=0.0,
            rotation_clear=True, segment_clear=False,
            probe_left_clear=True, probe_right_clear=True,
            now=1.3,
        )
        self.assertEqual(probing.phase, "probe_turn")
        self.assertFalse(probing.terminal)
        self.assertEqual(navigator.cross_track_retries, 0)
        self.assertEqual(navigator.obstacle_probe_attempts, 1)

    def test_probe_stops_when_heading_or_lateral_track_is_lost(self):
        settings = MODULE.straight_nav_settings({
            "straight_nav_obstacle_probe_enabled": True,
            "straight_nav_obstacle_probe_after_s": 1.0,
            "straight_nav_obstacle_probe_angle_deg": 30.0,
            "straight_nav_obstacle_probe_nudge_m": 0.35,
            "straight_nav_obstacle_probe_max_heading_error_deg": 10.0,
            "straight_nav_obstacle_probe_max_cross_track_m": 0.08,
            "straight_nav_max_cross_track_m": 0.20,
        })
        plan = MODULE.build_straight_plan(
            {"x": 0.0, "y": 0.0, "yaw": 0.0},
            {"x": 2.0, "y": 0.0, "yaw": 0.0},
        )
        navigator = MODULE.StraightNavigator(settings, timeout_s=60)
        navigator.start(plan, now=0.0)
        navigator.tick(
            {"x": 0.0, "y": 0.0, "yaw": 0.0},
            pose_age_s=0.0, costmap_age_s=0.0,
            rotation_clear=True, segment_clear=True, now=0.1,
        )
        navigator.tick(
            {"x": 0.1, "y": 0.0, "yaw": 0.0},
            pose_age_s=0.0, costmap_age_s=0.0,
            rotation_clear=True, segment_clear=False, now=0.2,
        )
        navigator.tick(
            {"x": 0.1, "y": 0.0, "yaw": 0.0},
            pose_age_s=0.0, costmap_age_s=0.0,
            rotation_clear=True, segment_clear=False,
            probe_left_clear=True, now=1.3,
        )
        navigator.tick(
            {"x": 0.1, "y": 0.0, "yaw": math.radians(30.0)},
            pose_age_s=0.0, costmap_age_s=0.0,
            rotation_clear=True, segment_clear=False, now=1.4,
        )
        heading_lost = navigator.tick(
            {"x": 0.1, "y": 0.0, "yaw": math.radians(45.0)},
            pose_age_s=0.0, costmap_age_s=0.0,
            rotation_clear=True, segment_clear=True, now=1.5,
        )
        self.assertEqual(heading_lost.phase, "probe_turn")
        self.assertEqual(heading_lost.linear_x, 0.0)

        navigator.phase = "probe_drive"
        navigator.probe_origin = {"x": 0.1, "y": 0.0}
        lateral_lost = navigator.tick(
            {
                "x": 0.1 + math.cos(math.radians(30.0)) * 0.10,
                "y": math.sin(math.radians(30.0)) * 0.10 + 0.10,
                "yaw": math.radians(30.0),
            },
            pose_age_s=0.0, costmap_age_s=0.0,
            rotation_clear=True, segment_clear=True, now=1.6,
        )
        self.assertEqual(lateral_lost.phase, "wait_for_clear")
        self.assertIn("lateral error", lateral_lost.reason)

    def test_stale_pose_and_cancel_stop_motion(self):
        settings = MODULE.straight_nav_settings({})
        plan = MODULE.build_straight_plan(
            {"x": 0.0, "y": 0.0, "yaw": 0.0},
            {"x": 2.0, "y": 0.0, "yaw": 0.0},
        )
        navigator = MODULE.StraightNavigator(settings, timeout_s=60)
        navigator.start(plan, now=0.0)
        stale = navigator.tick(
            {"x": 0.0, "y": 0.0, "yaw": 0.0},
            pose_age_s=1.0, costmap_age_s=0.0,
            rotation_clear=True, segment_clear=True, now=0.1,
        )
        self.assertEqual(stale.phase, "wait_for_pose")
        self.assertEqual(stale.linear_x, 0.0)

        cancelled = navigator.cancel()
        self.assertEqual(cancelled.phase, "cancelled")
        self.assertTrue(cancelled.terminal)
        self.assertEqual(cancelled.linear_x, 0.0)

    def test_stale_costmap_and_blocked_rotation_stop_motion(self):
        settings = MODULE.straight_nav_settings({})
        plan = MODULE.build_straight_plan(
            {"x": 0.0, "y": 0.0, "yaw": 0.0},
            {"x": 2.0, "y": 0.0, "yaw": 0.0},
        )
        navigator = MODULE.StraightNavigator(settings, timeout_s=60)
        navigator.start(plan, now=0.0)

        stale_costmap = navigator.tick(
            {"x": 0.0, "y": 0.0, "yaw": 0.0},
            pose_age_s=0.0, costmap_age_s=2.0,
            rotation_clear=True, segment_clear=True, now=0.1,
        )
        self.assertEqual(stale_costmap.phase, "wait_for_costmap")
        self.assertEqual(stale_costmap.linear_x, 0.0)
        self.assertEqual(stale_costmap.angular_z, 0.0)

        blocked_rotation = navigator.tick(
            {"x": 0.0, "y": 0.0, "yaw": 0.2},
            pose_age_s=0.0, costmap_age_s=0.0,
            rotation_clear=False, segment_clear=True, now=0.2,
        )
        self.assertEqual(blocked_rotation.phase, "wait_for_rotation")
        self.assertEqual(blocked_rotation.linear_x, 0.0)
        self.assertEqual(blocked_rotation.angular_z, 0.0)

    def test_state_machine_timeout_is_terminal_failure(self):
        settings = MODULE.straight_nav_settings({})
        plan = MODULE.build_straight_plan(
            {"x": 0.0, "y": 0.0, "yaw": 0.0},
            {"x": 20.0, "y": 0.0, "yaw": 0.0},
        )
        navigator = MODULE.StraightNavigator(settings, timeout_s=1.0)
        navigator.start(plan, now=10.0)
        expired = navigator.tick(
            {"x": 0.0, "y": 0.0, "yaw": 0.0},
            pose_age_s=0.0, costmap_age_s=0.0,
            rotation_clear=True, segment_clear=True, now=11.1,
        )
        self.assertEqual(expired.phase, "failed")
        self.assertTrue(expired.terminal)
        self.assertEqual(expired.linear_x, 0.0)
        self.assertEqual(expired.angular_z, 0.0)

    def test_cross_track_guard_stops_before_target(self):
        settings = MODULE.straight_nav_settings({
            "straight_nav_yaw_tolerance_rad": 0.1,
            "straight_nav_max_cross_track_m": 0.05,
            "straight_nav_stuck_window_s": 5.0,
        })
        plan = MODULE.build_straight_plan(
            {"x": 0.0, "y": 0.0, "yaw": 0.0},
            {"x": 2.0, "y": 0.0, "yaw": 0.0},
        )
        navigator = MODULE.StraightNavigator(settings, timeout_s=60)
        navigator.start(plan, now=0.0)
        navigator.tick(
            {"x": 0.0, "y": 0.0, "yaw": 0.0},
            pose_age_s=0.0, costmap_age_s=0.0,
            rotation_clear=True, segment_clear=True, now=0.1,
        )
        navigator.tick(
            {"x": 0.0, "y": 0.0, "yaw": 0.0},
            pose_age_s=0.0, costmap_age_s=0.0,
            rotation_clear=True, segment_clear=True, now=0.2,
        )
        drifted = navigator.tick(
            {"x": 0.2, "y": 0.1, "yaw": 0.0},
            pose_age_s=0.0, costmap_age_s=0.0,
            rotation_clear=True, segment_clear=True, now=0.3,
        )
        self.assertEqual(drifted.phase, "failed")
        self.assertTrue(drifted.terminal)
        self.assertIn("cross-track", drifted.reason)

    def test_cross_track_guard_can_rebuild_plan_once(self):
        settings = MODULE.straight_nav_settings({
            "straight_nav_yaw_tolerance_rad": 0.1,
            "straight_nav_max_cross_track_m": 0.10,
            "straight_nav_cross_track_retry_limit": 1,
            "straight_nav_stuck_window_s": 5.0,
        })
        plan = MODULE.build_straight_plan(
            {"x": 0.0, "y": 0.0, "yaw": 0.0},
            {"x": 2.0, "y": 0.0, "yaw": 0.0},
        )
        navigator = MODULE.StraightNavigator(settings, timeout_s=60)
        navigator.start(plan, now=0.0)
        navigator.tick(
            {"x": 0.0, "y": 0.0, "yaw": 0.0},
            pose_age_s=0.0, costmap_age_s=0.0,
            rotation_clear=True, segment_clear=True, now=0.1,
        )
        retried = navigator.tick(
            {"x": 0.5, "y": 0.12, "yaw": 0.0},
            pose_age_s=0.0, costmap_age_s=0.0,
            rotation_clear=True, segment_clear=True, now=0.2,
        )
        self.assertFalse(retried.terminal)
        self.assertEqual(retried.phase, "turn_to_travel")
        self.assertEqual(navigator.cross_track_retries, 1)
        self.assertAlmostEqual(navigator.plan.start_x, 0.5)
        self.assertAlmostEqual(navigator.plan.start_y, 0.12)
        self.assertAlmostEqual(navigator.plan.target_x, 2.0)
        self.assertAlmostEqual(navigator.plan.target_y, 0.0)

    def test_cross_track_retry_does_not_mask_large_error(self):
        settings = MODULE.straight_nav_settings({
            "straight_nav_yaw_tolerance_rad": 0.1,
            "straight_nav_max_cross_track_m": 0.10,
            "straight_nav_cross_track_retry_limit": 1,
            "straight_nav_stuck_window_s": 5.0,
        })
        plan = MODULE.build_straight_plan(
            {"x": 0.0, "y": 0.0, "yaw": 0.0},
            {"x": 2.0, "y": 0.0, "yaw": 0.0},
        )
        navigator = MODULE.StraightNavigator(settings, timeout_s=60)
        navigator.start(plan, now=0.0)
        navigator.tick(
            {"x": 0.0, "y": 0.0, "yaw": 0.0},
            pose_age_s=0.0, costmap_age_s=0.0,
            rotation_clear=True, segment_clear=True, now=0.1,
        )
        failed = navigator.tick(
            {"x": 0.5, "y": 0.25, "yaw": 0.0},
            pose_age_s=0.0, costmap_age_s=0.0,
            rotation_clear=True, segment_clear=True, now=0.2,
        )
        self.assertTrue(failed.terminal)
        self.assertEqual(failed.phase, "failed")
        self.assertIn("cross-track", failed.reason)
        self.assertEqual(navigator.cross_track_retries, 0)

    def test_cross_track_offset_produces_heading_correction(self):
        settings = MODULE.straight_nav_settings({
            "straight_nav_max_cross_track_m": 0.15,
            "straight_nav_yaw_tolerance_rad": 0.01,
        })
        plan = MODULE.build_straight_plan(
            {"x": 0.0, "y": 0.0, "yaw": 0.0},
            {"x": 2.0, "y": 0.0, "yaw": 0.0},
        )
        navigator = MODULE.StraightNavigator(settings, timeout_s=60)
        navigator.start(plan, now=0.0)
        navigator.tick(
            {"x": 0.0, "y": 0.0, "yaw": 0.0},
            pose_age_s=0.0, costmap_age_s=0.0,
            rotation_clear=True, segment_clear=True, now=0.1,
        )
        navigator.tick(
            {"x": 0.0, "y": 0.0, "yaw": 0.0},
            pose_age_s=0.0, costmap_age_s=0.0,
            rotation_clear=True, segment_clear=True, now=0.2,
        )
        drifted = navigator.tick(
            {"x": 0.2, "y": 0.1, "yaw": 0.0},
            pose_age_s=0.0, costmap_age_s=0.0,
            rotation_clear=True, segment_clear=True, now=0.3,
        )
        self.assertEqual(drifted.phase, "drive")
        self.assertLess(drifted.angular_z, 0.0)

    def test_moderate_heading_drift_steers_while_driving(self):
        settings = MODULE.straight_nav_settings({
            "straight_nav_max_cross_track_m": 0.20,
            "straight_nav_angular_speed_radps": 0.45,
        })
        plan = MODULE.build_straight_plan(
            {"x": 0.0, "y": 0.0, "yaw": 0.0},
            {"x": 2.0, "y": 0.0, "yaw": 0.0},
        )
        navigator = MODULE.StraightNavigator(settings, timeout_s=60)
        navigator.start(plan, now=0.0)
        navigator.tick(
            {"x": 0.0, "y": 0.0, "yaw": 0.0},
            pose_age_s=0.0, costmap_age_s=0.0,
            rotation_clear=True, segment_clear=True, now=0.1,
        )
        navigator.tick(
            {"x": 0.0, "y": 0.0, "yaw": 0.0},
            pose_age_s=0.0, costmap_age_s=0.0,
            rotation_clear=True, segment_clear=True, now=0.2,
        )
        turning = navigator.tick(
            {"x": 0.2, "y": 0.0, "yaw": -0.35},
            pose_age_s=0.0, costmap_age_s=0.0,
            rotation_clear=True, segment_clear=True, now=0.3,
        )
        self.assertEqual(turning.phase, "drive")
        self.assertGreater(turning.linear_x, 0.0)
        self.assertGreater(turning.angular_z, 0.0)

    def test_tracking_yaw_damping_reduces_oscillatory_steering(self):
        settings = MODULE.straight_nav_settings({})
        navigator = MODULE.StraightNavigator(settings, timeout_s=60)
        undamped = navigator._tracking_angular(0.20, 0.0)
        damped = navigator._tracking_angular(0.20, 0.40)
        self.assertGreater(undamped, 0.0)
        self.assertGreater(damped, 0.0)
        self.assertLess(abs(damped), abs(undamped))
        self.assertEqual(navigator._tracking_angular(0.02, 1.0), 0.0)

    def test_linear_stuck_guard_stops_motion(self):
        settings = MODULE.straight_nav_settings({
            "straight_nav_yaw_tolerance_rad": 0.1,
            "straight_nav_stuck_window_s": 1.0,
            "straight_nav_min_linear_progress_m": 0.03,
        })
        plan = MODULE.build_straight_plan(
            {"x": 0.0, "y": 0.0, "yaw": 0.0},
            {"x": 2.0, "y": 0.0, "yaw": 0.0},
        )
        navigator = MODULE.StraightNavigator(settings, timeout_s=60)
        navigator.start(plan, now=0.0)
        navigator.tick(
            {"x": 0.0, "y": 0.0, "yaw": 0.0},
            pose_age_s=0.0, costmap_age_s=0.0,
            rotation_clear=True, segment_clear=True, now=0.1,
        )
        navigator.tick(
            {"x": 0.0, "y": 0.0, "yaw": 0.0},
            pose_age_s=0.0, costmap_age_s=0.0,
            rotation_clear=True, segment_clear=True, now=0.2,
        )
        stuck = navigator.tick(
            {"x": 0.0, "y": 0.0, "yaw": 0.0},
            pose_age_s=0.0, costmap_age_s=0.0,
            rotation_clear=True, segment_clear=True, now=1.3,
        )
        self.assertEqual(stuck.phase, "failed")
        self.assertIn("forward motion", stuck.reason)

    def test_sideways_motion_does_not_mask_missing_forward_progress(self):
        settings = MODULE.straight_nav_settings({
            "straight_nav_yaw_tolerance_rad": 0.1,
            "straight_nav_stuck_window_s": 1.0,
            "straight_nav_min_linear_progress_m": 0.03,
            "straight_nav_max_cross_track_m": 0.25,
        })
        plan = MODULE.build_straight_plan(
            {"x": 0.0, "y": 0.0, "yaw": 0.0},
            {"x": 2.0, "y": 0.0, "yaw": 0.0},
        )
        navigator = MODULE.StraightNavigator(settings, timeout_s=60)
        navigator.start(plan, now=0.0)
        navigator.tick(
            {"x": 0.0, "y": 0.0, "yaw": 0.0},
            pose_age_s=0.0, costmap_age_s=0.0,
            rotation_clear=True, segment_clear=True, now=0.1,
        )
        navigator.tick(
            {"x": 0.1, "y": 0.0, "yaw": 0.0},
            pose_age_s=0.0, costmap_age_s=0.0,
            rotation_clear=True, segment_clear=True, now=0.2,
        )
        stuck = navigator.tick(
            {"x": 0.1, "y": 0.05, "yaw": 0.0},
            pose_age_s=0.0, costmap_age_s=0.0,
            rotation_clear=True, segment_clear=True, now=1.3,
        )
        self.assertEqual(stuck.phase, "failed")
        self.assertIn("forward motion", stuck.reason)

    def test_rotation_stuck_guard_stops_motion(self):
        settings = MODULE.straight_nav_settings({
            "straight_nav_yaw_tolerance_rad": 0.05,
            "straight_nav_stuck_window_s": 1.0,
            "straight_nav_min_yaw_progress_rad": 0.05,
        })
        plan = MODULE.build_straight_plan(
            {"x": 0.0, "y": 0.0, "yaw": 0.0},
            {"x": 2.0, "y": 0.0, "yaw": 0.0},
        )
        navigator = MODULE.StraightNavigator(settings, timeout_s=60)
        navigator.start(plan, now=0.0)
        navigator.tick(
            {"x": 0.0, "y": 0.0, "yaw": -0.2},
            pose_age_s=0.0, costmap_age_s=0.0,
            rotation_clear=True, segment_clear=True, now=0.1,
        )
        stuck = navigator.tick(
            {"x": 0.0, "y": 0.0, "yaw": -0.2},
            pose_age_s=0.0, costmap_age_s=0.0,
            rotation_clear=True, segment_clear=True, now=1.2,
        )
        self.assertEqual(stuck.phase, "failed")
        self.assertIn("rotation", stuck.reason)

    def test_costmap_cost_at_uses_floor_for_negative_coordinates(self):
        message = SimpleNamespace(
            info=SimpleNamespace(
                width=4,
                height=3,
                resolution=0.5,
                origin=SimpleNamespace(position=SimpleNamespace(x=-1.0, y=-1.0)),
            ),
            data=[0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11],
        )
        self.assertEqual(MODULE.costmap_cost_at(message, -0.76, -0.76), (0, ""))
        self.assertEqual(MODULE.costmap_cost_at(message, -0.01, 0.24), (9, ""))
        self.assertEqual(
            MODULE.costmap_cost_at(message, -1.01, 0.0),
            (None, "outside_costmap"),
        )
        message.data = message.data[:-1]
        self.assertEqual(
            MODULE.costmap_cost_at(message, 0.0, 0.0),
            (None, "invalid_costmap_dimensions"),
        )

    def test_live_segment_clear_uses_local_costmap(self):
        class FakeMessage:
            def __init__(self):
                self.header = SimpleNamespace(frame_id="odom")
                now = time.time()
                self.header.stamp = stamp(now)
                self.info = SimpleNamespace(
                    width=30,
                    height=30,
                    resolution=0.1,
                    origin=SimpleNamespace(position=SimpleNamespace(x=-1.5, y=-1.5)),
                )
                self.data = [0] * 900

        plugin = MODULE.ControlledSpatialPlugin.__new__(MODULE.ControlledSpatialPlugin)
        plugin.node = fake_node()
        plugin.lock = __import__("threading").RLock()
        plugin.straight_settings = MODULE.straight_nav_settings({})
        plugin.local_costmap = FakeMessage()
        plugin.local_costmap_received = __import__("time").monotonic()
        plugin.pose = {"x": 0.0, "y": 0.0, "yaw": 0.0}
        plugin._transform_pose_in_frame = lambda frame_id: {"x": 0.0, "y": 0.0, "yaw": 0.0}
        plugin._transform_point = lambda frame_id, source_frame, x, y: (x, y)
        plan = MODULE.build_straight_plan(
            {"x": 0.0, "y": 0.0, "yaw": 0.0},
            {"x": 2.0, "y": 0.0, "yaw": 0.0},
        )
        clear, reason = plugin._live_segment_clear(plan)
        self.assertTrue(clear, reason)

        plugin.local_costmap.data[15 * 30 + 19] = 99
        blocked, reason = plugin._live_segment_clear(plan)
        self.assertFalse(blocked)
        self.assertIn("blocked", reason)

        plugin.straight_settings = MODULE.straight_nav_settings({
            "straight_nav_max_local_cost": 80.0,
        })
        plugin.local_costmap.data[15 * 30 + 19] = 59
        relaxed_clear, relaxed_reason = plugin._live_segment_clear(plan)
        self.assertTrue(relaxed_clear, relaxed_reason)

    def test_rotation_clear_rejects_blocked_center(self):
        class FakeMessage:
            def __init__(self):
                self.header = SimpleNamespace(frame_id="odom")
                now = time.time()
                self.header.stamp = stamp(now)
                self.info = SimpleNamespace(
                    width=10,
                    height=10,
                    resolution=0.1,
                    origin=SimpleNamespace(position=SimpleNamespace(x=-0.5, y=-0.5)),
                )
                self.data = [0] * 100

        plugin = MODULE.ControlledSpatialPlugin.__new__(MODULE.ControlledSpatialPlugin)
        plugin.node = SimpleNamespace(
            get_clock=lambda: SimpleNamespace(
                now=lambda: SimpleNamespace(
                    nanoseconds=int(time.time() * 1e9),
                    to_msg=lambda: object(),
                ),
            ),
        )
        plugin.lock = __import__("threading").RLock()
        plugin.straight_settings = MODULE.straight_nav_settings({})
        plugin.local_costmap = FakeMessage()
        plugin.local_costmap_received = __import__("time").monotonic()
        plugin._transform_pose_in_frame = lambda frame_id: {"x": 0.0, "y": 0.0, "yaw": 0.0}
        clear, _ = plugin._rotation_clear()
        self.assertTrue(clear)
        plugin.local_costmap.data[5 * 10 + 5] = 100
        blocked, reason = plugin._rotation_clear()
        self.assertFalse(blocked)
        self.assertIn("blocked", reason)

    def test_costmap_age_uses_source_stamp(self):
        now = time.time()
        plugin = MODULE.ControlledSpatialPlugin.__new__(MODULE.ControlledSpatialPlugin)
        plugin.node = fake_node(now)
        message = SimpleNamespace(
            header=SimpleNamespace(frame_id="odom", stamp=stamp(now - 10.0))
        )
        age = plugin._costmap_age(message, time.monotonic())
        self.assertGreater(age, 9.0)

    def test_straight_clear_rejects_republished_stale_stamp(self):
        now = time.time()
        plugin = MODULE.ControlledSpatialPlugin.__new__(MODULE.ControlledSpatialPlugin)
        plugin.lock = __import__("threading").RLock()
        plugin.node = fake_node(now)
        plugin.straight_settings = MODULE.straight_nav_settings({})
        plugin.global_costmap = SimpleNamespace(
            header=SimpleNamespace(frame_id="map", stamp=stamp(now - 10.0)),
            info=SimpleNamespace(
                width=10,
                height=10,
                resolution=0.1,
                origin=SimpleNamespace(position=SimpleNamespace(x=0.0, y=0.0)),
            ),
            data=[0] * 100,
        )
        plugin.global_costmap_received = time.monotonic()
        with self.assertRaises(RuntimeError):
            plugin._straight_clear(
                {"x": 0.0, "y": 0.0, "yaw": 0.0},
                {"x": 0.5, "y": 0.0, "yaw": 0.0},
            )

    def test_straight_clear_rejects_unknown_even_with_high_cost_limit(self):
        now = time.time()
        plugin = MODULE.ControlledSpatialPlugin.__new__(MODULE.ControlledSpatialPlugin)
        plugin.lock = __import__("threading").RLock()
        plugin.node = fake_node(now)
        plugin.straight_settings = MODULE.straight_nav_settings({
            "straight_nav_max_global_cost": 95,
        })
        plugin.global_costmap = SimpleNamespace(
            header=SimpleNamespace(frame_id="map", stamp=stamp(now)),
            info=SimpleNamespace(
                width=10,
                height=10,
                resolution=0.1,
                origin=SimpleNamespace(position=SimpleNamespace(x=0.0, y=0.0)),
            ),
            data=[-1] * 100,
        )
        plugin.global_costmap_received = time.monotonic()
        result = plugin._straight_clear(
            {"x": 0.0, "y": 0.0, "yaw": 0.0},
            {"x": 0.5, "y": 0.0, "yaw": 0.0},
        )
        self.assertFalse(result["clear"])
        self.assertEqual(result["reason"], "unknown_space")

    def test_short_global_inflation_can_be_overridden_by_clear_local_costmap(self):
        now = time.time()
        plugin = MODULE.ControlledSpatialPlugin.__new__(MODULE.ControlledSpatialPlugin)
        plugin.lock = __import__("threading").RLock()
        plugin.node = fake_node(now)
        plugin.straight_settings = MODULE.straight_nav_settings({
            "straight_nav_obstacle_lookahead_m": 1.0,
        })
        data = [0] * 400
        data[10 * 20 + 10] = 96
        plugin.global_costmap = SimpleNamespace(
            header=SimpleNamespace(frame_id="map", stamp=stamp(now)),
            info=SimpleNamespace(
                width=20,
                height=20,
                resolution=0.1,
                origin=SimpleNamespace(position=SimpleNamespace(x=0.0, y=0.0)),
            ),
            data=data,
        )
        plugin.global_costmap_received = time.monotonic()
        plugin._live_segment_clear = lambda plan, **kwargs: (True, "local clear")
        plugin._rotation_clear = lambda: (True, "rotation clear")
        result = plugin._straight_clear(
            {"x": 1.0, "y": 1.0, "yaw": 0.0},
            {"x": 1.6, "y": 1.0, "yaw": 0.0},
        )
        self.assertTrue(result["clear"])
        self.assertEqual(result["source"], "local_costmap_override")

    def test_global_inflation_is_not_overridden_beyond_local_lookahead(self):
        now = time.time()
        plugin = MODULE.ControlledSpatialPlugin.__new__(MODULE.ControlledSpatialPlugin)
        plugin.lock = __import__("threading").RLock()
        plugin.node = fake_node(now)
        plugin.straight_settings = MODULE.straight_nav_settings({
            "straight_nav_obstacle_lookahead_m": 1.0,
        })
        data = [0] * 400
        data[10 * 20 + 10] = 96
        plugin.global_costmap = SimpleNamespace(
            header=SimpleNamespace(frame_id="map", stamp=stamp(now)),
            info=SimpleNamespace(
                width=20,
                height=20,
                resolution=0.1,
                origin=SimpleNamespace(position=SimpleNamespace(x=0.0, y=0.0)),
            ),
            data=data,
        )
        plugin.global_costmap_received = time.monotonic()
        plugin._live_segment_clear = lambda plan, **kwargs: (True, "local clear")
        plugin._rotation_clear = lambda: (True, "rotation clear")
        result = plugin._straight_clear(
            {"x": 1.0, "y": 1.0, "yaw": 0.0},
            {"x": 2.5, "y": 1.0, "yaw": 0.0},
        )
        self.assertFalse(result["clear"])
        self.assertEqual(result["reason"], "start_blocked")

    def test_straight_executor_completes_three_phases(self):
        import threading
        import time

        settings = MODULE.straight_nav_settings({
            "straight_nav_command_rate_hz": 20.0,
        })
        plan = MODULE.build_straight_plan(
            {"x": 0.0, "y": 0.0, "yaw": 0.0},
            {"x": 0.0, "y": 0.0, "yaw": 0.0},
        )
        plugin = MODULE.ControlledSpatialPlugin.__new__(MODULE.ControlledSpatialPlugin)
        plugin.lock = threading.RLock()
        plugin.node = object()
        plugin.straight_settings = settings
        plugin.last_error = ""
        navigator = MODULE.StraightNavigator(settings, timeout_s=10)
        nav = {
            "action_id": "test",
            "target": {"x": 0.0, "y": 0.0, "yaw": 0.0},
            "state": "starting",
            "cancel_event": threading.Event(),
            "navigator": navigator,
        }
        plugin.nav = nav
        commands = []
        finished = []
        plugin._straight_safety_snapshot = lambda current_plan, **kwargs: {
            "pose": {"x": 0.0, "y": 0.0, "yaw": 0.0},
            "pose_age_s": 0.0,
            "global_costmap_age_s": 0.0,
            "local_costmap_age_s": 0.0,
            "rotation_clear": True,
            "rotation_reason": "clear",
            "segment_clear": True,
            "segment_reason": "clear",
            "rejoin_clear": True,
            "rejoin_reason": "clear",
            "probe_left_clear": False,
            "probe_left_reason": "not required",
            "probe_left_clearance_m": 0.0,
            "probe_right_clear": False,
            "probe_right_reason": "not required",
            "probe_right_clearance_m": 0.0,
        }
        plugin._publish_straight_cmd = lambda linear, angular: commands.append((linear, angular)) or True
        plugin._publish_straight_stop_hold = lambda duration_s=0.8: commands.append((0.0, 0.0))

        def finish(current_nav, status, message):
            finished.append((status, message))
            with plugin.lock:
                plugin.nav = None

        plugin._finish = finish
        plugin._run_straight_nav(nav, plan)
        self.assertEqual(finished[0][0], "completed")
        self.assertEqual(commands[-1], (0.0, 0.0))

    def test_pass_through_executor_does_not_publish_terminal_zero(self):
        import threading

        settings = MODULE.straight_nav_settings({
            "straight_nav_position_tolerance_m": 0.05,
        })
        plan = MODULE.build_straight_plan(
            {"x": 0.0, "y": 0.0, "yaw": 0.0},
            {"x": 1.0, "y": 0.0, "yaw": 0.0},
        )
        plugin = MODULE.ControlledSpatialPlugin.__new__(MODULE.ControlledSpatialPlugin)
        plugin.lock = threading.RLock()
        plugin.node = object()
        plugin.straight_settings = settings
        plugin.last_error = ""
        navigator = MODULE.StraightNavigator(settings, timeout_s=10)
        nav = {
            "action_id": "pass-through-test",
            "target": {"x": 1.0, "y": 0.0, "yaw": 0.0},
            "state": "starting",
            "cancel_event": threading.Event(),
            "navigator": navigator,
        }
        plugin.nav = nav
        plugin._straight_safety_snapshot = lambda current_plan, **kwargs: {
            "pose": {"x": 1.0, "y": 0.0, "yaw": 0.0},
            "pose_age_s": 0.0,
            "global_costmap_age_s": 0.0,
            "local_costmap_age_s": 0.0,
            "rotation_clear": True,
            "rotation_reason": "clear",
            "segment_clear": True,
            "segment_reason": "clear",
            "rejoin_clear": True,
            "rejoin_reason": "clear",
            "probe_left_clear": False,
            "probe_left_reason": "not required",
            "probe_left_clearance_m": 0.0,
            "probe_right_clear": False,
            "probe_right_reason": "not required",
            "probe_right_clearance_m": 0.0,
        }
        commands = []
        stops = []
        plugin._publish_straight_cmd = lambda linear, angular: (
            commands.append((linear, angular)) or True)
        plugin._publish_straight_stop_hold = lambda duration_s=0.8: stops.append(True)
        status, message = plugin._execute_straight_segment(
            nav, plan, pass_through=True)
        self.assertEqual(status, "completed")
        self.assertEqual(commands, [])
        self.assertEqual(stops, [])

    def test_straight_executor_uses_rebuilt_plan_after_probe(self):
        import threading

        settings = MODULE.straight_nav_settings({
            "straight_nav_command_rate_hz": 20.0,
            "straight_nav_obstacle_probe_enabled": True,
            "straight_nav_obstacle_probe_after_s": 1.0,
            "straight_nav_obstacle_probe_angle_deg": 30.0,
            "straight_nav_obstacle_probe_nudge_m": 0.10,
            "straight_nav_obstacle_probe_speed_mps": 0.12,
            "straight_nav_position_tolerance_m": 0.05,
            "straight_nav_max_cross_track_m": 0.20,
        })
        plan = MODULE.build_straight_plan(
            {"x": 0.0, "y": 0.0, "yaw": 0.0},
            {"x": 2.0, "y": 0.0, "yaw": 0.0},
        )
        plugin = MODULE.ControlledSpatialPlugin.__new__(MODULE.ControlledSpatialPlugin)
        plugin.lock = threading.RLock()
        plugin.node = object()
        plugin.straight_settings = settings
        plugin.last_error = ""
        navigator = MODULE.StraightNavigator(settings, timeout_s=10)
        nav = {
            "action_id": "test-probe",
            "target": {"x": 2.0, "y": 0.0, "yaw": 0.0},
            "state": "starting",
            "cancel_event": threading.Event(),
            "navigator": navigator,
        }
        plugin.nav = nav
        seen_plans = []
        calls = {"count": 0}

        def safety(current_plan, **kwargs):
            calls["count"] += 1
            call = calls["count"]
            segment_clear = True
            probe_left_clear = False
            if call == 1:
                pose = {"x": 0.0, "y": 0.0, "yaw": 0.0}
            elif call in (2, 3):
                pose = {"x": 0.1, "y": 0.0, "yaw": 0.0}
                segment_clear = False
                if call == 3:
                    navigator.blocked_since = time.monotonic() - 2.0
                    probe_left_clear = True
            else:
                pose = {
                    "x": 0.1 + math.cos(math.radians(30.0)) * 0.11,
                    "y": math.sin(math.radians(30.0)) * 0.11,
                    "yaw": math.radians(30.0),
                }
            if call == 4:
                pose = {"x": 0.1, "y": 0.0, "yaw": math.radians(30.0)}
            if call == 5:
                pose = {"x": 0.1, "y": 0.0, "yaw": math.radians(30.0)}
            if call == 7:
                pose = {
                    "x": 0.1 + math.cos(math.radians(30.0)) * 0.11,
                    "y": math.sin(math.radians(30.0)) * 0.11,
                    "yaw": math.radians(30.0),
                }
            if call == 8:
                hold_total = (
                    settings["obstacle_probe_nudge_m"]
                    + settings["obstacle_probe_hold_m"]
                    + 0.01
                )
                pose = {
                    "x": 0.1 + math.cos(math.radians(30.0)) * hold_total,
                    "y": math.sin(math.radians(30.0)) * hold_total,
                    "yaw": math.radians(30.0),
                }
            if call >= 9:
                seen_plans.append(current_plan)
                nav["cancel_event"].set()
            return {
                "pose": pose,
                "pose_age_s": 0.0,
                "global_costmap_age_s": 0.0,
                "local_costmap_age_s": 0.0,
                "rotation_clear": True,
                "rotation_reason": "clear",
                "segment_clear": segment_clear,
                "segment_reason": "blocked" if not segment_clear else "clear",
                "rejoin_clear": True,
                "rejoin_reason": "clear",
                "probe_left_clear": probe_left_clear,
                "probe_left_reason": "clear" if probe_left_clear else "blocked",
                "probe_left_clearance_m": 1.0 if probe_left_clear else 0.0,
                "probe_right_clear": False,
                "probe_right_reason": "blocked",
                "probe_right_clearance_m": 0.0,
            }

        plugin._straight_safety_snapshot = safety
        plugin._publish_straight_cmd = lambda linear, angular: True
        plugin._publish_straight_stop_hold = lambda duration_s=0.8: None
        status, _ = plugin._execute_straight_segment(nav, plan)
        self.assertEqual(status, "cancelled")
        self.assertTrue(seen_plans)
        self.assertGreater(seen_plans[0].start_x, plan.start_x)
        self.assertAlmostEqual(seen_plans[0].target_x, 2.0)
        self.assertAlmostEqual(seen_plans[0].target_y, 0.0)
        self.assertTrue(nav["probe_executed"])
        self.assertEqual(nav["obstacle_probe_attempts"], 1)

    def test_straight_executor_cancel_stops_before_motion(self):
        import threading

        settings = MODULE.straight_nav_settings({})
        plan = MODULE.build_straight_plan(
            {"x": 0.0, "y": 0.0, "yaw": 0.0},
            {"x": 2.0, "y": 0.0, "yaw": 0.0},
        )
        plugin = MODULE.ControlledSpatialPlugin.__new__(MODULE.ControlledSpatialPlugin)
        plugin.lock = threading.RLock()
        plugin.node = object()
        plugin.straight_settings = settings
        plugin.last_error = ""
        navigator = MODULE.StraightNavigator(settings, timeout_s=10)
        cancel_event = threading.Event()
        cancel_event.set()
        nav = {
            "action_id": "test",
            "target": {"x": 2.0, "y": 0.0, "yaw": 0.0},
            "state": "canceling",
            "cancel_event": cancel_event,
            "navigator": navigator,
        }
        plugin.nav = nav
        commands = []
        finished = []
        plugin._publish_straight_stop_hold = lambda duration_s=0.8: commands.append((0.0, 0.0))

        def finish(current_nav, status, message):
            finished.append((status, message))
            with plugin.lock:
                plugin.nav = None

        plugin._finish = finish
        plugin._run_straight_nav(nav, plan)
        self.assertEqual(finished[0][0], "cancelled")
        self.assertEqual(commands, [(0.0, 0.0)])

    def test_stop_nav_cancels_straight_executor_and_publishes_zero(self):
        import threading

        plugin = MODULE.ControlledSpatialPlugin.__new__(MODULE.ControlledSpatialPlugin)
        plugin.lock = threading.RLock()
        plugin.stop_generation = 0
        cancel_event = threading.Event()
        zeros = []

        class FakeThread:
            def join(self, timeout=None):
                with plugin.lock:
                    plugin.nav = None

        nav = {
            "action_id": "test",
            "mode": "straight",
            "state": "navigating",
            "cancel_event": cancel_event,
            "thread": FakeThread(),
        }
        plugin.nav = nav
        plugin._stop_straight_cmd = lambda: zeros.append((0.0, 0.0)) or True
        result = plugin.stop_nav()
        self.assertTrue(cancel_event.is_set())
        self.assertEqual(result["state"], "idle")
        self.assertEqual(zeros, [(0.0, 0.0)])

    def test_stop_nav_cancels_route_executor_and_publishes_zero(self):
        import threading

        plugin = MODULE.ControlledSpatialPlugin.__new__(MODULE.ControlledSpatialPlugin)
        plugin.lock = threading.RLock()
        plugin.stop_generation = 0
        cancel_event = threading.Event()
        zeros = []

        class FakeThread:
            def join(self, timeout=None):
                with plugin.lock:
                    plugin.nav = None

        plugin.nav = {
            "action_id": "route-test",
            "mode": "route",
            "state": "navigating",
            "cancel_event": cancel_event,
            "thread": FakeThread(),
        }
        plugin._stop_straight_cmd = lambda: zeros.append((0.0, 0.0)) or True
        result = plugin.stop_nav()
        self.assertTrue(cancel_event.is_set())
        self.assertEqual(result["state"], "idle")
        self.assertEqual(zeros, [(0.0, 0.0)])

    def test_watchdog_cancels_straight_executor(self):
        import threading
        import time

        plugin = MODULE.ControlledSpatialPlugin.__new__(MODULE.ControlledSpatialPlugin)
        plugin.lock = threading.RLock()
        plugin.config = {"navigation_timeout_s": 1}
        plugin.last_error = ""
        cancel_event = threading.Event()
        zeros = []
        plugin.nav = {
            "action_id": "test",
            "mode": "straight",
            "state": "navigating",
            "started": time.monotonic() - 2.0,
            "cancel_event": cancel_event,
        }
        plugin._stop_straight_cmd = lambda: zeros.append((0.0, 0.0)) or True
        plugin._watchdog()
        self.assertTrue(cancel_event.is_set())
        self.assertTrue(plugin.nav["timeout"])
        self.assertEqual(plugin.nav["state"], "canceling")
        self.assertEqual(zeros, [(0.0, 0.0)])

    def test_watchdog_uses_route_timeout_for_route_navigation(self):
        import threading
        import time

        plugin = MODULE.ControlledSpatialPlugin.__new__(MODULE.ControlledSpatialPlugin)
        plugin.lock = threading.RLock()
        plugin.config = {"navigation_timeout_s": 180}
        plugin.straight_settings = MODULE.straight_nav_settings({
            "straight_nav_route_timeout_s": 30.0,
        })
        plugin.last_error = ""
        cancel_event = threading.Event()
        zeros = []
        plugin.nav = {
            "action_id": "route-test",
            "mode": "route",
            "state": "navigating",
            "started": time.monotonic() - 31.0,
            "cancel_event": cancel_event,
        }
        plugin._stop_straight_cmd = lambda: zeros.append((0.0, 0.0)) or True
        plugin._watchdog()
        self.assertTrue(cancel_event.is_set())
        self.assertTrue(plugin.nav["timeout"])
        self.assertEqual(plugin.nav["state"], "canceling")
        self.assertEqual(zeros, [(0.0, 0.0)])

    def test_navigation_uses_nav2_when_straight_mode_is_disabled(self):
        import threading

        plugin = MODULE.ControlledSpatialPlugin.__new__(MODULE.ControlledSpatialPlugin)
        plugin.lock = threading.RLock()
        plugin.nav = None
        plugin.straight_settings = MODULE.straight_nav_settings({})
        plugin._navigate_owned = lambda target: {
            "status": "accepted", "path": "nav2"}
        result = plugin._navigate_auto({"x": 2.0, "y": 0.0, "yaw": 0.0})
        self.assertEqual(result["mode"], "nav2")
        self.assertFalse(result["straight_check"]["enabled"])

    def test_navigate_to_tag_falls_back_to_nav2_when_straight_is_blocked(self):
        import threading

        plugin = MODULE.ControlledSpatialPlugin.__new__(MODULE.ControlledSpatialPlugin)
        plugin.lock = threading.RLock()
        plugin.nav = None
        plugin.straight_settings = MODULE.straight_nav_settings({
            "straight_nav_enabled": True,
            "straight_nav_obstacle_probe_enabled": True,
        })
        plugin._strict_pose_snapshot = lambda: (
            {"x": 0.0, "y": 0.0, "yaw": 0.0}, 0.0)
        plugin._straight_clear = lambda start, target: {
            "clear": False,
            "reason": "blocked_or_unknown",
            "x": 1.0,
            "y": 0.0,
            "cost": 99,
        }
        plugin._rotation_clear = lambda: (True, "rotation clear")
        plugin._start_straight_executor = lambda *args, **kwargs: self.fail(
            "Straight executor must not run after static blockage")
        plugin._navigate_owned = lambda target: {
            "status": "accepted", "path": "nav2"}
        result = plugin._navigate_auto(
            {"x": 2.0, "y": 1.0, "yaw": 0.0},
            nav2_fallback=True,
        )
        self.assertEqual(result["mode"], "nav2")
        self.assertTrue(result["straight_check"]["fallback"])
        self.assertEqual(
            result["straight_check"]["fallback_reason"],
            "blocked_or_unknown",
        )

    def test_navigate_to_tag_forces_nav2_even_when_straight_is_clear(self):
        import threading

        plugin = MODULE.ControlledSpatialPlugin.__new__(MODULE.ControlledSpatialPlugin)
        plugin.lock = threading.RLock()
        plugin.nav = None
        plugin.straight_settings = MODULE.straight_nav_settings({
            "straight_nav_enabled": True,
        })
        plugin._straight_clear = lambda start, target: self.fail(
            "Long-tag navigation must not probe straight-line mode")
        plugin._start_straight_executor = lambda *args, **kwargs: self.fail(
            "Long-tag navigation must use Nav2")
        plugin._navigate_owned = lambda target: {
            "status": "accepted", "path": "nav2",
        }
        result = plugin._navigate_auto(
            {"x": 2.0, "y": 0.0, "yaw": 0.0},
            force_nav2=True,
        )
        self.assertEqual(result["mode"], "nav2")
        self.assertTrue(result["straight_check"]["forced"])

    def test_navigate_to_tag_action_forwards_force_nav2(self):
        plugin = MODULE.ControlledSpatialPlugin.__new__(MODULE.ControlledSpatialPlugin)
        target = {"name": "p1", "x": 1.0, "y": 2.0, "yaw": 0.3}
        plugin.mapping = False
        plugin.active_map = "map"
        plugin.localization_verified = True
        plugin.store = SimpleNamespace(tags=lambda map_name: [target])
        plugin.current_pose = lambda: {"x": 0.0, "y": 0.0, "yaw": 0.0}
        plugin._require_scan = lambda: None
        plugin._requires_localization = lambda: True
        calls = []
        def navigate(target, nav2_fallback=False, force_nav2=False):
            calls.append((target, nav2_fallback, force_nav2))
            return {"status": "accepted"}

        plugin._navigate = navigate
        result = plugin._dispatch(
            "navigate_to_tag", {"tag_name": "p1"})
        self.assertEqual(result["status"], "accepted")
        self.assertEqual(calls, [(target, False, True)])

    def test_navigate_to_pose_action_forwards_force_nav2(self):
        plugin = MODULE.ControlledSpatialPlugin.__new__(MODULE.ControlledSpatialPlugin)
        plugin.mapping = False
        plugin.active_map = "map"
        plugin.localization_verified = True
        plugin.current_pose = lambda: {"x": 0.0, "y": 0.0, "yaw": 0.0}
        plugin._require_scan = lambda: None
        plugin._requires_localization = lambda: True
        calls = []

        def navigate(target, nav2_fallback=False, force_nav2=False):
            calls.append((target, nav2_fallback, force_nav2))
            return {"status": "accepted"}

        plugin._navigate = navigate
        result = plugin._dispatch(
            "navigate_to_pose", {"x": 1.5, "y": -2.0, "yaw": 0.4})
        self.assertEqual(result["status"], "accepted")
        self.assertEqual(
            calls,
            [({"x": 1.5, "y": -2.0, "yaw": 0.4}, False, True)],
        )

    def test_navigation_uses_straight_executor_when_path_is_clear(self):
        import threading

        plugin = MODULE.ControlledSpatialPlugin.__new__(MODULE.ControlledSpatialPlugin)
        plugin.lock = threading.RLock()
        plugin.nav = None
        plugin.straight_settings = MODULE.straight_nav_settings({
            "straight_nav_enabled": True,
        })
        plugin._strict_pose_snapshot = lambda: (
            {"x": 0.0, "y": 0.0, "yaw": 0.0}, 0.0)
        plugin._straight_clear = lambda start, target: {
            "clear": True, "distance_m": 2.0, "samples": 41,
        }
        plugin._start_straight_executor = lambda target, plan: {
            "status": "accepted", "path": "straight",
        }
        result = plugin._navigate_auto({"x": 2.0, "y": 0.0, "yaw": 0.0})
        self.assertEqual(result["mode"], "straight")
        self.assertEqual(result["path"], "straight")
        self.assertAlmostEqual(result["plan"]["distance_m"], 2.0)

    def test_straight_mode_does_not_fall_back_to_nav2(self):
        import threading

        plugin = MODULE.ControlledSpatialPlugin.__new__(MODULE.ControlledSpatialPlugin)
        plugin.lock = threading.RLock()
        plugin.nav = None
        plugin.straight_settings = MODULE.straight_nav_settings({
            "straight_nav_enabled": True,
        })
        plugin._strict_pose_snapshot = lambda: (
            {"x": 0.0, "y": 0.0, "yaw": 0.0}, 0.0)
        plugin._straight_clear = lambda start, target: {
            "clear": False,
            "reason": "blocked_or_unknown",
            "x": 1.0,
            "y": 0.0,
            "cost": 99,
        }
        plugin._navigate_owned = lambda target: self.fail(
            "Straight mode must not fall back to Nav2")
        with self.assertRaises(RuntimeError):
            plugin._navigate_auto({"x": 2.0, "y": 0.0, "yaw": 0.0})

    def test_navigation_can_start_probe_for_midpath_obstacle(self):
        import threading

        plugin = MODULE.ControlledSpatialPlugin.__new__(MODULE.ControlledSpatialPlugin)
        plugin.lock = threading.RLock()
        plugin.nav = None
        plugin.straight_settings = MODULE.straight_nav_settings({
            "straight_nav_enabled": True,
            "straight_nav_obstacle_probe_enabled": True,
        })
        plugin._strict_pose_snapshot = lambda: (
            {"x": 0.0, "y": 0.0, "yaw": 0.0}, 0.0)
        plugin._straight_clear = lambda start, target: {
            "clear": False,
            "reason": "blocked_or_unknown",
            "x": 1.0,
            "y": 0.0,
            "cost": 99,
        }
        plugin._rotation_clear = lambda: (True, "rotation footprint is clear")
        plugin._start_straight_executor = lambda target, plan: {
            "status": "accepted", "path": "straight",
        }
        plugin._navigate_owned = lambda target: self.fail("Nav2 must not run")
        result = plugin._navigate_auto({"x": 2.0, "y": 0.0, "yaw": 0.0})
        self.assertEqual(result["mode"], "straight")
        self.assertTrue(result["recovery_pending"])
        self.assertTrue(result["straight_check"]["probe_start_rotation_clear"])

    def test_navigation_rejects_invalid_straight_check_without_fallback(self):
        import threading

        plugin = MODULE.ControlledSpatialPlugin.__new__(MODULE.ControlledSpatialPlugin)
        plugin.lock = threading.RLock()
        plugin.nav = None
        plugin.straight_settings = MODULE.straight_nav_settings({
            "straight_nav_enabled": True,
        })
        plugin._strict_pose_snapshot = lambda: (
            {"x": 0.0, "y": 0.0, "yaw": 0.0}, 0.0)
        plugin._straight_clear = lambda start, target: {
            "clear": False, "reason": "outside_costmap",
        }
        with self.assertRaises(RuntimeError):
            plugin._navigate_auto({"x": 2.0, "y": 0.0, "yaw": 0.0})

    def test_straight_mode_rejects_start_blocked(self):
        import threading

        plugin = MODULE.ControlledSpatialPlugin.__new__(MODULE.ControlledSpatialPlugin)
        plugin.lock = threading.RLock()
        plugin.nav = None
        plugin.straight_settings = MODULE.straight_nav_settings({
            "straight_nav_enabled": True,
        })
        plugin._strict_pose_snapshot = lambda: (
            {"x": 0.0, "y": 0.0, "yaw": 0.0}, 0.0)
        plugin._straight_clear = lambda start, target: {
            "clear": False, "reason": "start_blocked", "cost": 99,
        }
        plugin._navigate_owned = lambda target: self.fail("Nav2 fallback must not run")
        with self.assertRaises(RuntimeError):
            plugin._navigate_auto({"x": 2.0, "y": 0.0, "yaw": 0.0})

    def test_straight_mode_starts_initial_probe_when_start_is_blocked(self):
        import threading

        plugin = MODULE.ControlledSpatialPlugin.__new__(MODULE.ControlledSpatialPlugin)
        plugin.lock = threading.RLock()
        plugin.nav = None
        plugin.straight_settings = MODULE.straight_nav_settings({
            "straight_nav_enabled": True,
            "straight_nav_obstacle_probe_enabled": True,
        })
        plugin._strict_pose_snapshot = lambda: (
            {"x": 0.0, "y": 0.0, "yaw": 0.0}, 0.0)
        plugin._straight_clear = lambda start, target: {
            "clear": False,
            "reason": "start_blocked",
            "x": 0.0,
            "y": 0.0,
            "cost": 99,
        }
        plugin._rotation_clear = lambda: (True, "rotation footprint is clear")
        starts = []

        def start_straight(target, plan, initial_probe=False):
            starts.append(initial_probe)
            return {"status": "accepted", "path": "straight"}

        plugin._start_straight_executor = start_straight
        plugin._navigate_owned = lambda target: self.fail("Nav2 must not run")
        result = plugin._navigate_auto({"x": 2.0, "y": 0.0, "yaw": 0.0})
        self.assertEqual(starts, [True])
        self.assertTrue(result["recovery_pending"])
        self.assertTrue(result["initial_probe_authorized"])
        self.assertNotIn("recovery_starts_before_motion", result)
        self.assertTrue(result["straight_check"]["probe_start_rotation_clear"])

    def test_straight_mode_start_probe_requires_clear_rotation_sweep(self):
        import threading

        plugin = MODULE.ControlledSpatialPlugin.__new__(MODULE.ControlledSpatialPlugin)
        plugin.lock = threading.RLock()
        plugin.nav = None
        plugin.straight_settings = MODULE.straight_nav_settings({
            "straight_nav_enabled": True,
            "straight_nav_obstacle_probe_enabled": True,
        })
        plugin._strict_pose_snapshot = lambda: (
            {"x": 0.0, "y": 0.0, "yaw": 0.0}, 0.0)
        plugin._straight_clear = lambda start, target: {
            "clear": False,
            "reason": "start_blocked",
            "x": 0.0,
            "y": 0.0,
            "cost": 99,
        }
        plugin._rotation_clear = lambda: (
            False, "rotation footprint is blocked")
        plugin._start_straight_executor = lambda *args, **kwargs: self.fail(
            "An unsafe rotation must not start")
        with self.assertRaises(RuntimeError):
            plugin._navigate_auto({"x": 2.0, "y": 0.0, "yaw": 0.0})

    def test_navigation_rejects_stale_start_pose(self):
        import threading

        plugin = MODULE.ControlledSpatialPlugin.__new__(MODULE.ControlledSpatialPlugin)
        plugin.lock = threading.RLock()
        plugin.nav = None
        plugin.straight_settings = MODULE.straight_nav_settings({
            "straight_nav_enabled": True,
            "straight_nav_pose_timeout_s": 0.5,
        })
        plugin._strict_pose_snapshot = lambda: (
            {"x": 0.0, "y": 0.0, "yaw": 0.0}, 0.8)
        with self.assertRaises(RuntimeError):
            plugin._navigate_auto({"x": 2.0, "y": 0.0, "yaw": 0.0})

    def test_check_straight_path_rejects_stale_pose(self):
        plugin = MODULE.ControlledSpatialPlugin.__new__(MODULE.ControlledSpatialPlugin)
        plugin.mapping = False
        plugin.active_map = "map"
        plugin.localization_verified = True
        plugin.straight_settings = MODULE.straight_nav_settings({
            "straight_nav_pose_timeout_s": 0.5,
        })
        plugin._strict_pose_snapshot = lambda: (
            {"x": 0.0, "y": 0.0, "yaw": 0.0}, 0.8)
        plugin._require_scan = lambda: None
        plugin._requires_localization = lambda: False
        plugin.store = SimpleNamespace(tags=lambda map_name: [
            {"name": "P1", "x": 1.0, "y": 0.0, "yaw": 0.0},
        ])
        with self.assertRaises(RuntimeError):
            plugin._dispatch("check_straight_path", {"tag_name": "P1"})

    def test_straight_executor_start_failure_rolls_back_nav_state(self):
        import threading

        settings = MODULE.straight_nav_settings({
            "straight_nav_enabled": True,
        })
        plan = MODULE.build_straight_plan(
            {"x": 0.0, "y": 0.0, "yaw": 0.0},
            {"x": 2.0, "y": 0.0, "yaw": 0.0},
        )
        plugin = MODULE.ControlledSpatialPlugin.__new__(MODULE.ControlledSpatialPlugin)
        plugin.lock = threading.RLock()
        plugin.node = object()
        plugin.straight_cmd_pub = object()
        plugin.twist_type = object()
        plugin.straight_settings = settings
        plugin.nav = None
        plugin.config = {"navigation_timeout_s": 10}

        class BrokenThread:
            def __init__(self, *args, **kwargs):
                pass

            def start(self):
                raise RuntimeError("thread start failed")

        with mock.patch.object(MODULE.threading, "Thread", BrokenThread):
            with self.assertRaises(RuntimeError):
                plugin._start_straight_executor(
                    {"x": 2.0, "y": 0.0, "yaw": 0.0}, plan)
        self.assertIsNone(plugin.nav)

    def test_route_executor_start_failure_rolls_back_nav_state(self):
        import threading

        plugin = MODULE.ControlledSpatialPlugin.__new__(
            MODULE.ControlledSpatialPlugin)
        plugin.lock = threading.RLock()
        plugin.node = object()
        plugin.straight_cmd_pub = object()
        plugin.twist_type = object()
        plugin.nav = None
        route = MODULE.normalize_route_points([
            {"tag_name": "p0"},
            {"tag_name": "p1"},
        ])
        tags = {
            "p0": {"name": "p0", "x": 0.0, "y": 0.0, "yaw": 0.0},
            "p1": {"name": "p1", "x": 1.0, "y": 0.0, "yaw": 0.0},
        }

        class BrokenThread:
            def __init__(self, *args, **kwargs):
                pass

            def start(self):
                raise RuntimeError("thread start failed")

        with mock.patch.object(MODULE.threading, "Thread", BrokenThread):
            with self.assertRaises(RuntimeError):
                plugin._start_route_executor(
                    "corridor",
                    route,
                    (1,),
                    1,
                    "p0",
                    tags["p1"],
                    tags,
                )
        self.assertIsNone(plugin.nav)


class Nav2ObstacleGateTests(unittest.TestCase):
    @staticmethod
    def costmap(width=120, height=80, resolution=0.05, obstacle=None):
        data = [0] * (width * height)
        if obstacle is not None:
            col, row, cost = obstacle
            data[row * width + col] = cost
        return SimpleNamespace(
            info=SimpleNamespace(
                width=width,
                height=height,
                resolution=resolution,
                origin=SimpleNamespace(
                    position=SimpleNamespace(x=0.0, y=0.0),
                ),
            ),
            data=data,
        )

    @staticmethod
    def nav2_costmap(width=120, height=80, resolution=0.05, obstacle=None):
        data = [0] * (width * height)
        if obstacle is not None:
            col, row, cost = obstacle
            data[row * width + col] = cost
        return SimpleNamespace(
            metadata=SimpleNamespace(
                size_x=width,
                size_y=height,
                resolution=resolution,
                origin=SimpleNamespace(
                    position=SimpleNamespace(x=0.0, y=0.0),
                ),
            ),
            data=data,
        )

    @staticmethod
    def path(*points, frame_id="map"):
        return SimpleNamespace(
            header=SimpleNamespace(frame_id=frame_id),
            poses=[
                SimpleNamespace(
                    pose=SimpleNamespace(
                        position=SimpleNamespace(x=float(x), y=float(y)),
                        orientation=SimpleNamespace(z=0.0, w=1.0),
                    ),
                )
                for x, y in points
            ],
        )

    def test_settings_validate_and_default(self):
        settings = MODULE.nav2_obstacle_settings({
            'nav2_obstacle_gate': {
                'enabled': True,
                'lookahead_m': 1.5,
                'hold_s': 5,
                'max_attempts': 5,
            },
        })
        self.assertTrue(settings['enabled'])
        self.assertEqual(settings['lookahead_m'], 1.5)
        self.assertEqual(settings['max_attempts'], 5)
        with self.assertRaises(ValueError):
            MODULE.nav2_obstacle_settings({
                'nav2_obstacle_gate': {'enabled': 'yes'},
            })

    def test_nav2_path_preflight_settings_validate_and_convert_rotation_step(self):
        settings = MODULE.nav2_path_preflight_settings({
            'nav2_path_preflight': {
                'enabled': True,
                'max_attempts': 5,
                'rotation_step_deg': 5,
            },
        })
        self.assertTrue(settings['enabled'])
        self.assertEqual(settings['max_attempts'], 5)
        self.assertEqual(settings['collision_cost_threshold'], 254)
        self.assertAlmostEqual(settings['clearance_margin_m'], 0.0)
        self.assertAlmostEqual(settings['rotation_step_rad'], math.radians(5))
        with self.assertRaises(ValueError):
            MODULE.nav2_path_preflight_settings({
                'nav2_path_preflight': {'rotation_step_deg': 0},
            })

    def test_compute_path_request_uses_a_neutral_start_yaw(self):
        class Header:
            pass

        class Position:
            def __init__(self):
                self.x = 0.0
                self.y = 0.0

        class Orientation:
            def __init__(self):
                self.z = 0.0
                self.w = 1.0

        class Pose:
            def __init__(self):
                self.position = Position()
                self.orientation = Orientation()

        class PoseStamped:
            def __init__(self):
                self.header = Header()
                self.pose = Pose()

        class Goal:
            def __init__(self):
                self.goal = PoseStamped()
                self.start = PoseStamped()
                self.planner_id = ''
                self.use_start = False

        class Action:
            ComputePathToPose = SimpleNamespace(Goal=Goal)

        class ImmediateFuture:
            def __init__(self, value):
                self.value = value

            def add_done_callback(self, callback):
                callback(self)

            def result(self):
                return self.value

        class Handle:
            accepted = True

            @staticmethod
            def get_result_async():
                return ImmediateFuture(
                    SimpleNamespace(
                        status=4,
                        result=SimpleNamespace(path='planned-path'),
                    )
                )

        plugin = MODULE.ControlledSpatialPlugin.__new__(
            MODULE.ControlledSpatialPlugin)
        plugin.node = SimpleNamespace(
            get_clock=lambda: SimpleNamespace(
                now=lambda: SimpleNamespace(to_msg=lambda: object()),
            ),
        )
        plugin.nav2_path_preflight_settings = (
            MODULE.nav2_path_preflight_settings({
                'nav2_path_preflight': {'enabled': True},
            })
        )
        plugin.path_client = Mock()
        plugin.path_client.send_goal_async.return_value = ImmediateFuture(
            Handle())
        with mock.patch.dict(
                sys.modules, {'nav2_msgs.action': Action}):
            path = plugin._request_nav2_path(
                {'x': 4.0, 'y': 3.0, 'yaw': math.pi},
                {'x': 2.0, 'y': 2.0, 'yaw': math.pi},
            )
        self.assertEqual(path, 'planned-path')
        goal = plugin.path_client.send_goal_async.call_args.args[0]
        self.assertEqual(goal.start.pose.orientation.w, 1.0)
        self.assertEqual(goal.start.pose.orientation.z, 0.0)
        self.assertEqual(goal.planner_id, 'GridBased_SmacPlanner2D_Planner')
        self.assertTrue(goal.use_start)

    def test_rectangular_footprint_rejects_corner_when_center_is_clear(self):
        message = self.nav2_costmap(obstacle=(60, 46, 254))
        message.header = SimpleNamespace(frame_id='map', stamp=stamp())
        pose = {'x': 3.0, 'y': 2.0, 'yaw': 0.0}
        self.assertEqual(MODULE.costmap_cost_at(message, 3.0, 2.0)[0], 0)
        self.assertFalse(MODULE.rectangular_footprint_clear(
            message, pose, 0.225, 0.325, 95))

    def test_nav2_path_margin_expands_physical_footprint_by_five_centimeters(self):
        message = self.nav2_costmap(obstacle=(60, 47, 254))
        message.header = SimpleNamespace(frame_id='map', stamp=stamp())
        pose = {'x': 3.0, 'y': 2.0, 'yaw': 0.0}
        self.assertTrue(MODULE.rectangular_footprint_clear(
            message, pose, 0.225, 0.325, 95))
        self.assertFalse(MODULE.rectangular_footprint_clear(
            message, pose, 0.275, 0.375, 95))

    def test_inflation_cost_253_is_not_a_physical_collision(self):
        message = self.nav2_costmap(obstacle=(60, 46, 253))
        message.header = SimpleNamespace(frame_id='map', stamp=stamp())
        pose = {'x': 3.0, 'y': 2.0, 'yaw': 0.0}
        self.assertTrue(MODULE.rectangular_footprint_clear(
            message, pose, 0.325, 0.325, 254))
        message.data[46 * 120 + 60] = 254
        self.assertFalse(MODULE.rectangular_footprint_clear(
            message, pose, 0.325, 0.325, 254))

    def test_nav2_final_rotation_uses_expanded_local_footprint(self):
        plugin = MODULE.ControlledSpatialPlugin.__new__(
            MODULE.ControlledSpatialPlugin)
        plugin.lock = threading.RLock()
        plugin.node = fake_node()
        plugin.pose = {'x': 3.0, 'y': 2.0, 'yaw': 0.0}
        plugin.local_costmap_raw = self.nav2_costmap(
            obstacle=(60, 46, 254))
        plugin.local_costmap_raw.header = SimpleNamespace(
            frame_id='map', stamp=stamp())
        plugin.local_costmap_raw_received = time.monotonic()
        plugin.nav2_obstacle_settings = MODULE.nav2_obstacle_settings({
            'nav2_obstacle_gate': {
                'enabled': True,
                'front_edge_m': 0.325,
                'half_width_m': 0.325,
            },
        })
        plugin.nav2_path_preflight_settings = (
            MODULE.nav2_path_preflight_settings({
                'nav2_path_preflight': {
                    'enabled': True,
                    'clearance_margin_m': 0.0,
                },
            })
        )
        plugin._transform_pose_in_frame = lambda _: dict(plugin.pose)
        plugin._transform_point = lambda _, __, x, y: (x, y)
        clear, reason = plugin._nav2_final_rotation_clear(0.0)
        self.assertFalse(clear)
        self.assertIn('blocked', reason)

        plugin.local_costmap_raw.data[46 * 120 + 60] = 0
        clear, reason = plugin._nav2_final_rotation_clear(0.0)
        self.assertTrue(clear, reason)

    def test_orient_nav2_path_sets_each_segment_tangent(self):
        oriented = MODULE.orient_nav2_path(
            self.path((0.0, 0.0), (0.0, 1.0), (1.0, 1.0)))
        first = oriented.poses[0].pose.orientation
        last = oriented.poses[-1].pose.orientation
        self.assertAlmostEqual(
            2.0 * math.atan2(first.z, first.w), math.pi / 2)
        self.assertAlmostEqual(
            2.0 * math.atan2(last.z, last.w), 0.0)

    def test_nav2_path_validation_checks_all_segments_and_uses_first_tangent(self):
        message = self.nav2_costmap(obstacle=(46, 54, 254))
        message.header = SimpleNamespace(frame_id='map', stamp=stamp())
        start = {'x': 2.0, 'y': 2.0, 'yaw': math.pi}
        path = self.path((2.0, 2.0), (2.0, 3.0), (4.0, 3.0))
        clear, reason, _ = MODULE.validate_nav2_path(
            path, message, start, math.pi,
            0.225, 0.325, 95, 0.05, math.radians(5))
        self.assertFalse(clear)
        self.assertIn('high-cost', reason)

        clear_path = self.path((2.0, 2.0), (2.0, 3.0), (4.0, 3.0))
        clear_message = self.nav2_costmap()
        clear_message.header = SimpleNamespace(frame_id='map', stamp=stamp())
        clear, reason, summary = MODULE.validate_nav2_path(
            clear_path, clear_message, start, math.pi,
            0.225, 0.325, 95, 0.05, math.radians(5))
        self.assertTrue(clear, reason)
        self.assertAlmostEqual(summary['first_yaw'], math.pi / 2)
        self.assertAlmostEqual(summary['footprint_half_length_m'], 0.225)
        self.assertAlmostEqual(summary['footprint_half_width_m'], 0.325)

    def test_nav2_path_validation_rejects_unknown_and_wrong_frame(self):
        message = self.nav2_costmap(obstacle=(60, 40, 255))
        message.header = SimpleNamespace(frame_id='map', stamp=stamp())
        start = {'x': 2.0, 'y': 2.0, 'yaw': 0.0}
        clear, reason, _ = MODULE.validate_nav2_path(
            self.path((2.0, 2.0), (3.0, 2.0)),
            message, start, 0.0,
            0.225, 0.325, 95, 0.05, math.radians(5))
        self.assertFalse(clear)
        self.assertIn('unknown', reason)

        clear, reason, _ = MODULE.validate_nav2_path(
            self.path((2.0, 2.0), (3.0, 2.0), frame_id='odom'),
            self.nav2_costmap(), start, 0.0,
            0.225, 0.325, 95, 0.05, math.radians(5))
        self.assertFalse(clear)
        self.assertIn('expected map', reason)

    def test_speed_limit_settings_and_cost_sampling(self):
        settings = MODULE.nav2_speed_limit_settings({
            'nav2_speed_limit': {
                'enabled': True,
                'cost_threshold': 95,
                'speed_limit_mps': 0.15,
                'max_speed_mps': 0.40,
                'lookahead_m': 1.5,
            },
        })
        self.assertEqual(settings['percentage'], 38)
        pose = {'x': 0.0, 'y': 0.0, 'yaw': 0.0}
        hot = self.costmap(obstacle=(20, 0, 99))
        cool = self.costmap()
        self.assertTrue(MODULE.cost_at_heading(hot, pose, 95, 1.5))
        self.assertFalse(MODULE.cost_at_heading(cool, pose, 95, 1.5))

    def test_nav2_costmap_metadata_is_sampled_by_obstacle_gate(self):
        settings = MODULE.nav2_obstacle_settings({
            'nav2_obstacle_gate': {
                'enabled': True,
                'front_edge_m': 0.40,
                'lookahead_m': 1.50,
                'half_width_m': 0.40,
                'cost_threshold': 90,
            },
        })
        message = self.nav2_costmap(obstacle=(96, 60, 100))
        pose = {'x': 3.0, 'y': 3.0, 'yaw': 0.0}
        result = MODULE.forward_obstacle_in_costmap(message, pose, settings)
        self.assertTrue(result['detected'])
        self.assertAlmostEqual(result['distance_m'], 1.45, places=2)

    def test_scan_obstacle_gate_uses_actual_travel_width(self):
        settings = MODULE.nav2_obstacle_settings({
            'nav2_obstacle_gate': {
                'enabled': True,
                'front_edge_m': 0.225,
                'lookahead_m': 1.5,
                'half_width_m': 0.325,
            },
        })
        scan = SimpleNamespace(
            angle_min=0.0,
            angle_increment=math.pi / 2.0,
            range_min=0.1,
            range_max=10.0,
            ranges=[0.5, 0.5, 0.5, 0.5],
        )
        base_from_laser = [
            [1.0, 0.0, 0.0, 0.226],
            [0.0, 1.0, 0.0, 0.0],
            [0.0, 0.0, 1.0, 0.0],
            [0.0, 0.0, 0.0, 1.0],
        ]
        result = MODULE.forward_obstacle_in_scan(
            scan, base_from_laser, settings)
        self.assertTrue(result['detected'])
        self.assertEqual(result['source'], 'scan')
        self.assertAlmostEqual(result['distance_m'], 0.501, places=2)
        mapped_wall = MODULE.forward_obstacle_in_scan(
            scan,
            base_from_laser,
            settings,
            ignored_point=lambda _x, _y: True,
        )
        self.assertFalse(mapped_wall['detected'])

    def test_raw_costmap_callback_accepts_nav2_costmap(self):
        plugin = MODULE.ControlledSpatialPlugin.__new__(
            MODULE.ControlledSpatialPlugin)
        plugin.lock = threading.RLock()
        plugin.local_costmap_raw = None
        plugin.local_costmap_raw_received = 0.0
        message = self.nav2_costmap()
        message.header = SimpleNamespace(frame_id='odom', stamp=stamp())
        plugin._local_costmap_raw(message)
        self.assertIs(plugin.local_costmap_raw, message)
        self.assertGreater(plugin.local_costmap_raw_received, 0.0)

    def test_speed_limit_publishes_38_percent_and_releases(self):
        plugin = MODULE.ControlledSpatialPlugin.__new__(
            MODULE.ControlledSpatialPlugin)
        plugin.lock = threading.RLock()
        plugin.node = fake_node()
        plugin.nav = {'mode': 'nav2'}
        plugin.nav2_speed_limit_settings = MODULE.nav2_speed_limit_settings({
            'nav2_speed_limit': {
                'enabled': True,
                'cost_threshold': 95,
                'speed_limit_mps': 0.15,
                'max_speed_mps': 0.40,
                'lookahead_m': 1.5,
            },
        })
        plugin.pose = {'x': 0.0, 'y': 0.0, 'yaw': 0.0}
        plugin.global_costmap = self.costmap(
            width=120, height=80, obstacle=(20, 0, 99))
        plugin.global_costmap.header = SimpleNamespace(
            frame_id='map', stamp=stamp())
        plugin.global_costmap_received = time.monotonic()
        plugin.speed_limit_pub = Mock()
        plugin.last_speed_limit_percentage = None

        class Limit:
            def __init__(self):
                self.percentage = None

        plugin.speed_limit_type = Limit
        plugin._nav2_speed_limit_tick()
        published = plugin.speed_limit_pub.publish.call_args.args[0]
        self.assertEqual(published.percentage, 38)

        plugin.global_costmap = self.costmap(width=120, height=80)
        plugin.global_costmap.header = SimpleNamespace(
            frame_id='map', stamp=stamp())
        plugin.global_costmap_received = time.monotonic()
        plugin._nav2_speed_limit_tick()
        published = plugin.speed_limit_pub.publish.call_args.args[0]
        self.assertEqual(published.percentage, 100)

    def test_lethal_escape_candidate_requires_clear_raw_and_lower_global_cost(self):
        settings = MODULE.nav2_obstacle_settings({
            'nav2_obstacle_gate': {
                'enabled': True,
                'front_edge_m': 0.4,
                'lookahead_m': 0.3,
                'half_width_m': 0.4,
                'escape_step_m': 0.3,
                'escape_cost_threshold': 95,
                'cost_threshold': 90,
            },
        })
        local = self.costmap(width=120, height=80)
        global_map = self.costmap(width=120, height=80)
        global_map.data[0] = 99
        local_pose = {'x': 3.0, 'y': 3.0, 'yaw': 0.0}
        map_pose = {'x': 0.0, 'y': 0.0, 'yaw': 0.0}
        candidate = MODULE.lethal_escape_candidate(
            local, local_pose, global_map, map_pose, settings)
        self.assertIsNotNone(candidate)
        self.assertAlmostEqual(candidate['heading'], 0.0)
        self.assertEqual(candidate['cost'], 0)

        local.data[60 * 120 + 60] = 100
        self.assertIsNone(MODULE.lethal_escape_candidate(
            local, local_pose, global_map, map_pose, settings))

    def test_nav2_error_routes_lethal_start_to_escape(self):
        plugin = MODULE.ControlledSpatialPlugin.__new__(
            MODULE.ControlledSpatialPlugin)
        plugin.lock = threading.RLock()
        plugin.nav = {
            'action_id': 'lethal-route',
            'mode': 'nav2',
            'state': 'navigating',
            'attempt': 0,
            'obstacle_gate_enabled': True,
        }
        plugin._lethal_start_cost = lambda: 99
        plugin._begin_nav2_lethal_escape_locked = Mock(return_value=True)
        plugin._finish = Mock()
        future = SimpleNamespace(result=lambda: SimpleNamespace(status=6))
        plugin._nav2_result(plugin.nav, future, 0)
        plugin._begin_nav2_lethal_escape_locked.assert_called_once()
        plugin._finish.assert_not_called()

    def test_nav2_position_completion_starts_final_yaw_phase(self):
        plugin = MODULE.ControlledSpatialPlugin.__new__(
            MODULE.ControlledSpatialPlugin)
        plugin.lock = threading.RLock()
        plugin.nav = {
            'action_id': 'position-first',
            'mode': 'nav2',
            'state': 'navigating',
            'attempt': 0,
            'target': {'x': 1.0, 'y': 2.0, 'yaw': 1.5},
            'final_yaw': 1.5,
            'obstacle_gate_enabled': False,
        }
        plugin._begin_final_yaw_locked = Mock()
        plugin._finish = Mock()
        future = SimpleNamespace(result=lambda: SimpleNamespace(status=4))
        plugin._nav2_result(plugin.nav, future, 0)
        plugin._begin_final_yaw_locked.assert_called_once()
        plugin._finish.assert_not_called()

    def test_final_yaw_rechecks_position_before_completing(self):
        settings = MODULE.nav2_final_position_settings({
            'nav2_final_position': {
                'tolerance_m': 0.10,
            },
        })
        default_settings = MODULE.nav2_final_position_settings({})
        self.assertEqual(default_settings['tolerance_m'], 0.20)
        self.assertEqual(settings['correction_limit'], 10)
        plugin = MODULE.ControlledSpatialPlugin.__new__(
            MODULE.ControlledSpatialPlugin)
        plugin.lock = threading.RLock()
        plugin.nav2_final_position_settings = settings
        plugin.straight_settings = {
            'pose_timeout_s': 0.5,
            'yaw_tolerance_rad': 0.035,
        }
        nav = {
            'action_id': 'final-position-ok',
            'mode': 'nav2',
            'state': 'rotating_final',
            'attempt': 0,
            'target': {'x': 1.0, 'y': 2.0, 'yaw': 1.5},
            'final_yaw': 1.5,
            'final_position_error_m': None,
            'final_position_corrections': 0,
        }
        plugin.nav = nav
        plugin._strict_pose_snapshot = Mock(return_value=(
            {'x': 1.05, 'y': 2.05, 'yaw': 1.5}, 0.1,
        ))
        plugin._stop_straight_cmd = Mock()
        plugin._finish = Mock()

        plugin._final_yaw_loop(nav, threading.Event())

        plugin._finish.assert_called_once_with(
            nav, 'completed', 'Nav2 position reached; final yaw aligned')
        self.assertAlmostEqual(nav['final_position_error_m'], 0.071, places=3)
        plugin._stop_straight_cmd.assert_called_once()

    def test_final_yaw_replans_when_position_left_tolerance(self):
        plugin = MODULE.ControlledSpatialPlugin.__new__(
            MODULE.ControlledSpatialPlugin)
        plugin.lock = threading.RLock()
        plugin.straight_settings = {
            'pose_timeout_s': 0.5,
            'yaw_tolerance_rad': 0.035,
        }
        plugin.nav2_final_position_settings = (
            MODULE.nav2_final_position_settings({
                'nav2_final_position': {
                    'tolerance_m': 0.10,
                    'correction_limit': 10,
                },
            })
        )
        nav = {
            'action_id': 'final-position-replan',
            'mode': 'nav2',
            'state': 'rotating_final',
            'attempt': 2,
            'target': {'x': 1.0, 'y': 2.0, 'yaw': 1.5},
            'final_yaw': 1.5,
            'final_position_error_m': None,
            'final_position_corrections': 0,
            'final_yaw_thread': object(),
            'final_yaw_cancel_event': threading.Event(),
        }
        plugin.nav = nav
        plugin._strict_pose_snapshot = Mock(return_value=(
            {'x': 1.30, 'y': 2.0, 'yaw': 1.5}, 0.1,
        ))
        plugin._stop_straight_cmd = Mock()
        plugin._start_nav2_planning_locked = Mock()
        plugin._finish = Mock()

        plugin._final_yaw_loop(nav, threading.Event())

        plugin._start_nav2_planning_locked.assert_called_once_with(nav)
        plugin._finish.assert_not_called()
        self.assertEqual(nav['final_position_corrections'], 1)
        self.assertEqual(nav['attempt'], 3)
        self.assertEqual(nav['final_position_error_m'], 0.3)

    def test_final_yaw_stops_after_ten_position_corrections(self):
        plugin = MODULE.ControlledSpatialPlugin.__new__(
            MODULE.ControlledSpatialPlugin)
        plugin.lock = threading.RLock()
        plugin.straight_settings = {
            'pose_timeout_s': 0.5,
            'yaw_tolerance_rad': 0.035,
        }
        plugin.nav2_final_position_settings = (
            MODULE.nav2_final_position_settings({
                'nav2_final_position': {
                    'tolerance_m': 0.10,
                    'correction_limit': 10,
                },
            })
        )
        nav = {
            'action_id': 'final-position-exhausted',
            'mode': 'nav2',
            'state': 'rotating_final',
            'attempt': 12,
            'target': {'x': 1.0, 'y': 2.0, 'yaw': 1.5},
            'final_yaw': 1.5,
            'final_position_error_m': None,
            'final_position_corrections': 10,
        }
        plugin.nav = nav
        plugin._strict_pose_snapshot = Mock(return_value=(
            {'x': 1.30, 'y': 2.0, 'yaw': 1.5}, 0.1,
        ))
        plugin._stop_straight_cmd = Mock()
        plugin._start_nav2_planning_locked = Mock()
        plugin._finish = Mock()

        plugin._final_yaw_loop(nav, threading.Event())

        plugin._start_nav2_planning_locked.assert_not_called()
        plugin._finish.assert_called_once()
        args = plugin._finish.call_args.args
        self.assertEqual(args[:2], (nav, 'error'))
        self.assertIn('after 10 corrections', args[2])

    def test_lethal_escape_tick_moves_laterally_only_after_local_checks(self):
        plugin = MODULE.ControlledSpatialPlugin.__new__(
            MODULE.ControlledSpatialPlugin)
        plugin.lock = threading.RLock()
        plugin.node = fake_node()
        plugin.nav2_obstacle_settings = MODULE.nav2_obstacle_settings({
            'nav2_obstacle_gate': {
                'enabled': True,
                'half_width_m': 0.40,
                'cost_threshold': 90,
                'escape_cost_threshold': 95,
                'escape_step_m': 0.30,
                'escape_speed_mps': 0.05,
                'escape_angular_radps': 0.20,
                'escape_max_s': 5.0,
            },
        })
        plugin.nav2_path_preflight_settings = (
            MODULE.nav2_path_preflight_settings({
                'nav2_path_preflight': {
                    'collision_cost_threshold': 254,
                },
            })
        )
        plugin.nav = {
            'action_id': 'escape-tick',
            'mode': 'nav2',
            'state': 'escaping',
            'attempt': 0,
            'escape_heading': 0.0,
            'escape_stage': 'lateral',
            'escape_side': 'left',
            'escape_path_heading': 0.0,
            'escape_start_x': 0.0,
            'escape_start_y': 0.0,
            'escape_deadline': time.monotonic() + 5.0,
        }
        plugin.pose = {'x': 0.0, 'y': 0.0, 'yaw': 0.0}
        plugin.local_costmap_raw = self.costmap(width=120, height=80)
        plugin.local_costmap_raw.data[57 * 120 + 60] = 254
        plugin.local_costmap_raw.header = SimpleNamespace(
            frame_id='odom', stamp=stamp())
        plugin.local_costmap_raw_received = time.monotonic()
        plugin.global_costmap = self.costmap(width=120, height=80)
        plugin.global_costmap.data[0] = 99
        plugin.global_costmap.header = SimpleNamespace(
            frame_id='map', stamp=stamp())
        plugin.global_costmap_received = time.monotonic()
        plugin._transform_pose_in_frame = lambda frame: {
            'x': 3.0, 'y': 3.0, 'yaw': 0.0,
        }
        plugin._publish_straight_cmd = Mock()
        plugin._publish_escape_cmd = Mock()
        plugin._stop_escape_cmd = Mock()
        plugin._nav2_lethal_escape_tick(plugin.nav)
        plugin._publish_escape_cmd.assert_called_once_with(0.0, 0.05, 0.0)

    def test_lethal_escape_resumes_after_only_253_inflation_remains(self):
        plugin = MODULE.ControlledSpatialPlugin.__new__(
            MODULE.ControlledSpatialPlugin)
        plugin.lock = threading.RLock()
        plugin.node = fake_node()
        plugin.nav2_obstacle_settings = MODULE.nav2_obstacle_settings({
            'nav2_obstacle_gate': {
                'enabled': True,
                'footprint_half_length_m': 0.225,
                'footprint_half_width_m': 0.325,
                'escape_speed_mps': 0.15,
                'escape_max_s': 5.0,
            },
        })
        plugin.nav2_path_preflight_settings = (
            MODULE.nav2_path_preflight_settings({
                'nav2_path_preflight': {
                    'collision_cost_threshold': 254,
                },
            })
        )
        plugin.nav = {
            'action_id': 'inflated-only',
            'mode': 'nav2',
            'state': 'escaping',
            'attempt': 0,
            'escape_heading': 0.0,
            'escape_stage': 'lateral',
            'escape_side': 'left',
            'escape_path_heading': 0.0,
            'escape_start_x': 0.0,
            'escape_start_y': 0.0,
            'escape_deadline': time.monotonic() + 5.0,
        }
        plugin.pose = {'x': 0.0, 'y': 0.0, 'yaw': 0.0}
        plugin.local_costmap_raw = self.costmap(width=120, height=80)
        plugin.local_costmap_raw.data[57 * 120 + 60] = 253
        plugin.local_costmap_raw.header = SimpleNamespace(
            frame_id='odom', stamp=stamp())
        plugin.local_costmap_raw_received = time.monotonic()
        plugin.global_costmap = self.costmap(width=120, height=80)
        plugin.global_costmap.data[60 * 120 + 60] = 99
        plugin.global_costmap.header = SimpleNamespace(
            frame_id='map', stamp=stamp())
        plugin.global_costmap_received = time.monotonic()
        plugin._transform_pose_in_frame = lambda frame: {
            'x': 3.0, 'y': 3.0, 'yaw': 0.0,
        }
        plugin._publish_escape_cmd = Mock()
        plugin._stop_escape_cmd = Mock()
        plugin._fallback_nav2_scan_escape = Mock()
        plugin._resume_nav2_after_escape = Mock()

        plugin._nav2_lethal_escape_tick(plugin.nav)
        self.assertEqual(plugin.nav['escape_stage'], 'rotate')

        plugin._resume_nav2_after_escape.assert_called_once_with(plugin.nav)
        plugin._publish_escape_cmd.assert_not_called()
        plugin._fallback_nav2_scan_escape.assert_not_called()

    def test_forward_obstacle_uses_front_edge_and_actual_width(self):
        settings = MODULE.nav2_obstacle_settings({
            'nav2_obstacle_gate': {
                'enabled': True,
                'front_edge_m': 0.4,
                'lookahead_m': 1.5,
                'half_width_m': 0.4,
                'cost_threshold': 90,
            },
        })
        pose = {'x': 3.0, 'y': 3.0, 'yaw': 0.0}
        # Cell center is 1.9 m ahead of the robot center, exactly at the
        # front edge plus the 1.5 m lookahead.
        obstacle = (96, 60, 100)
        result = MODULE.forward_obstacle_in_costmap(
            self.costmap(obstacle=obstacle), pose, settings)
        self.assertTrue(result['detected'])
        self.assertAlmostEqual(result['distance_m'], 1.45, places=2)

        outside = self.costmap(obstacle=(96, 69, 100))
        self.assertFalse(
            MODULE.forward_obstacle_in_costmap(outside, pose, settings)['detected']
        )

    def test_forward_obstacle_rejects_distance_beyond_lookahead(self):
        settings = MODULE.nav2_obstacle_settings({
            'nav2_obstacle_gate': {
                'enabled': True,
                'front_edge_m': 0.4,
                'lookahead_m': 1.5,
                'half_width_m': 0.4,
                'cost_threshold': 90,
            },
        })
        pose = {'x': 3.0, 'y': 3.0, 'yaw': 0.0}
        obstacle = (110, 60, 100)  # farther than the 1.5 m lookahead
        self.assertFalse(
            MODULE.forward_obstacle_in_costmap(
                self.costmap(obstacle=obstacle), pose, settings)['detected']
        )

    def test_nav2_obstacle_gate_cancels_and_resends_after_hold(self):
        plugin = MODULE.ControlledSpatialPlugin.__new__(
            MODULE.ControlledSpatialPlugin)
        plugin.lock = threading.RLock()
        plugin.nav2_obstacle_settings = MODULE.nav2_obstacle_settings({
            'nav2_obstacle_gate': {
                'enabled': True,
                'hold_s': 5.0,
                'clear_reset_s': 2.0,
                'max_attempts': 5,
            },
        })
        handle = Mock()
        handle.accepted = True
        nav = {
            'action_id': 'gate-test',
            'mode': 'nav2',
            'target': {'x': 1.0, 'y': 0.0, 'yaw': 0.0},
            'state': 'navigating',
            'attempt': 0,
            'handle': handle,
            'obstacle_gate_enabled': True,
            'obstacle_attempts': 0,
            'obstacle_hold_active': False,
            'obstacle_hold_completed': False,
            'obstacle_cancel_done': False,
            'obstacle_clear_since': None,
            'obstacle_retry_after': None,
            'last_obstacle_detected': False,
        }
        plugin.nav = nav
        plugin._begin_nav2_hold(nav)
        self.assertEqual(nav['state'], 'holding')
        self.assertEqual(nav['obstacle_attempts'], 1)
        handle.cancel_goal_async.assert_called_once()

        nav['obstacle_cancel_done'] = True
        nav['obstacle_hold_until'] = 0.0
        sent = []
        plugin._forward_obstacle_snapshot = lambda: {'detected': False}
        plugin._start_nav2_planning_locked = lambda current: sent.append(
            current['attempt'])
        plugin._nav2_obstacle_tick()
        self.assertEqual(sent, [1])
        self.assertTrue(nav['obstacle_hold_completed'])

    def test_nav2_obstacle_gate_does_not_repeat_hold_for_same_episode(self):
        plugin = MODULE.ControlledSpatialPlugin.__new__(
            MODULE.ControlledSpatialPlugin)
        plugin.lock = threading.RLock()
        plugin.nav2_obstacle_settings = MODULE.nav2_obstacle_settings({
            'nav2_obstacle_gate': {
                'enabled': True,
                'hold_s': 5.0,
                'clear_reset_s': 2.0,
                'max_attempts': 5,
            },
        })
        plugin.nav = {
            'action_id': 'gate-repeat',
            'mode': 'nav2',
            'state': 'navigating',
            'obstacle_gate_enabled': True,
            'obstacle_hold_completed': True,
            'obstacle_clear_since': None,
            'last_obstacle_detected': True,
        }
        plugin._forward_obstacle_snapshot = lambda: {'detected': True}
        plugin._begin_nav2_hold = Mock()
        plugin._nav2_obstacle_tick()
        plugin._begin_nav2_hold.assert_not_called()

    def test_nav2_cancel_refusal_does_not_mark_hold_safe(self):
        plugin = MODULE.ControlledSpatialPlugin.__new__(
            MODULE.ControlledSpatialPlugin)
        plugin.lock = threading.RLock()
        plugin.last_error = ''
        nav = {
            'action_id': 'cancel-refused',
            'mode': 'nav2',
            'state': 'holding',
            'attempt': 2,
            'obstacle_cancel_done': False,
        }
        plugin.nav = nav
        future = SimpleNamespace(
            result=lambda: SimpleNamespace(goals_canceling=[]))
        plugin._nav2_cancel_response(nav, future, 2)
        self.assertFalse(nav['obstacle_cancel_done'])
        self.assertIn('did not acknowledge', plugin.last_error)

    def test_stop_nav_finishes_waiting_nav2_hold_without_handle(self):
        plugin = MODULE.ControlledSpatialPlugin.__new__(
            MODULE.ControlledSpatialPlugin)
        plugin.lock = threading.RLock()
        plugin.stop_generation = 0
        nav = {
            'action_id': 'hold-stop',
            'mode': 'nav2',
            'state': 'blocked_waiting',
            'handle': None,
        }
        plugin.nav = nav
        plugin._finish = Mock(side_effect=lambda current, status, message: setattr(
            plugin, 'nav', None))
        result = plugin.stop_nav()
        self.assertEqual(result['state'], 'idle')
        self.assertTrue(result['cancelled_nav'])
        plugin._finish.assert_called_once()
        self.assertIsNone(plugin.nav)

    def test_nav2_obstacle_failure_retries_without_terminal_error(self):
        plugin = MODULE.ControlledSpatialPlugin.__new__(
            MODULE.ControlledSpatialPlugin)
        plugin.lock = threading.RLock()
        plugin.nav2_obstacle_settings = MODULE.nav2_obstacle_settings({
            'nav2_obstacle_gate': {
                'enabled': True,
                'hold_s': 5.0,
                'max_attempts': 5,
            },
        })
        nav = {
            'action_id': 'gate-failure',
            'mode': 'nav2',
            'state': 'navigating',
            'attempt': 3,
            'obstacle_gate_enabled': True,
            'obstacle_attempts': 1,
            'last_obstacle_detected': True,
        }
        plugin.nav = nav
        plugin._finish = Mock()
        future = SimpleNamespace(result=lambda: SimpleNamespace(status=6))
        plugin._nav2_result(nav, future, 3)
        self.assertEqual(nav['state'], 'waiting_retry')
        self.assertEqual(nav['obstacle_attempts'], 2)
        plugin._finish.assert_not_called()

    def test_nav2_obstacle_failure_stops_resending_after_limit(self):
        plugin = MODULE.ControlledSpatialPlugin.__new__(
            MODULE.ControlledSpatialPlugin)
        plugin.lock = threading.RLock()
        plugin.nav2_obstacle_settings = MODULE.nav2_obstacle_settings({
            'nav2_obstacle_gate': {
                'enabled': True,
                'hold_s': 5.0,
                'max_attempts': 5,
            },
        })
        nav = {
            'action_id': 'gate-limit',
            'mode': 'nav2',
            'state': 'navigating',
            'attempt': 3,
            'obstacle_gate_enabled': True,
            'obstacle_attempts': 5,
            'last_obstacle_detected': True,
        }
        plugin.nav = nav
        plugin._finish = Mock()
        future = SimpleNamespace(result=lambda: SimpleNamespace(status=6))
        plugin._nav2_result(nav, future, 3)
        self.assertEqual(nav['state'], 'blocked_waiting')
        self.assertIsNone(nav['obstacle_retry_after'])
        plugin._finish.assert_not_called()

    def test_follow_path_goal_uses_the_validated_oriented_path(self):
        class Goal:
            def __init__(self):
                self.path = None
                self.controller_id = ''
                self.goal_checker_id = ''
                self.progress_checker_id = ''

        class Action:
            FollowPath = SimpleNamespace(Goal=Goal)

        path = MODULE.orient_nav2_path(
            self.path((0.0, 0.0), (0.0, 1.0), (1.0, 1.0)))
        plugin = MODULE.ControlledSpatialPlugin.__new__(
            MODULE.ControlledSpatialPlugin)
        plugin.lock = threading.RLock()
        plugin.pose = {'x': 0.0, 'y': 0.0, 'yaw': math.pi / 2}
        plugin.pose_received = time.monotonic()
        plugin.stop_generation = 0
        plugin.straight_settings = {
            'pose_timeout_s': 0.5,
            'yaw_tolerance_rad': math.radians(2),
            'angular_speed_radps': 0.6,
            'tracking_min_angular_speed_radps': 0.03,
        }
        plugin.config = {
            'follow_path_controller_id': 'FollowPath',
            'follow_path_goal_checker_id': 'GoalChecker',
            'follow_path_progress_checker_id': 'ProgressChecker',
        }
        plugin.nav2_path_preflight_settings = (
            MODULE.nav2_path_preflight_settings({}))
        plugin.nav2_obstacle_settings = MODULE.nav2_obstacle_settings({
            'nav2_obstacle_gate': {'enabled': True},
        })
        plugin._lethal_start_cost = lambda: None
        plugin._compute_validated_nav2_path = Mock(
            return_value=(path, {'enabled': True, 'attempts': 1}))
        plugin.client = Mock()
        future = Mock()
        plugin.client.send_goal_async.return_value = future
        nav = {
            'action_id': 'follow-exact',
            'mode': 'nav2',
            'state': 'planning',
            'attempt': 0,
            'target': {'x': 1.0, 'y': 1.0, 'yaw': math.pi},
        }
        plugin.nav = nav
        with mock.patch.dict(
                sys.modules, {'nav2_msgs.action': Action}):
            plugin._run_nav2_planning(nav, threading.Event())
        sent = plugin.client.send_goal_async.call_args.args[0]
        self.assertIs(sent.path, path)
        self.assertEqual(sent.controller_id, 'FollowPath')
        self.assertEqual(sent.goal_checker_id, 'GoalChecker')
        self.assertEqual(sent.progress_checker_id, 'ProgressChecker')
        self.assertEqual(nav['state'], 'accepting')
        future.add_done_callback.assert_called_once()

    def test_navigate_owned_starts_planning_without_a_motion_goal(self):
        plugin = MODULE.ControlledSpatialPlugin.__new__(
            MODULE.ControlledSpatialPlugin)
        plugin.lock = threading.RLock()
        plugin.nav = None
        plugin.pose = {'x': 0.0, 'y': 0.0, 'yaw': 0.0}
        plugin.stop_generation = 0
        plugin.config = {}
        plugin.nav2_obstacle_settings = MODULE.nav2_obstacle_settings({
            'nav2_obstacle_gate': {'enabled': True},
        })
        plugin.nav2_path_preflight_settings = (
            MODULE.nav2_path_preflight_settings({
                'nav2_path_preflight': {'enabled': True},
            })
        )
        plugin._lethal_start_cost = lambda: None
        plugin.path_client = Mock()
        plugin.path_client.wait_for_server.return_value = True
        plugin.client = Mock()
        plugin.client.wait_for_server.return_value = True
        plugin._start_nav2_planning_locked = Mock()
        result = plugin._navigate_owned(
            {'x': 1.0, 'y': 0.0, 'yaw': 0.0})
        self.assertEqual(result['status'], 'accepted')
        self.assertEqual(plugin.nav['state'], 'starting')
        plugin._start_nav2_planning_locked.assert_called_once_with(plugin.nav)
        plugin.client.send_goal_async.assert_not_called()

    def test_nav2_path_preflight_replans_with_fresh_costmap_inputs(self):
        plugin = MODULE.ControlledSpatialPlugin.__new__(
            MODULE.ControlledSpatialPlugin)
        plugin.lock = threading.RLock()
        plugin.stop_generation = 0
        plugin.last_error = ''
        plugin.node = fake_node()
        plugin.nav2_obstacle_settings = MODULE.nav2_obstacle_settings({
            'nav2_obstacle_gate': {
                'enabled': True,
                'front_edge_m': 0.325,
                'half_width_m': 0.325,
            },
        })
        plugin.nav2_path_preflight_settings = (
            MODULE.nav2_path_preflight_settings({
                'nav2_path_preflight': {
                    'enabled': True,
                    'max_attempts': 3,
                    'retry_hold_s': 0.0,
                },
            })
        )
        plugin.global_costmap_raw = self.nav2_costmap()
        plugin.global_costmap_raw.header = SimpleNamespace(
            frame_id='map', stamp=stamp())
        plugin.global_costmap_raw_received = time.monotonic()
        plugin._request_nav2_path = Mock(side_effect=[
            self.path((0.0, 0.0), (0.0, 2.0)),
            self.path((0.0, 0.0), (0.5, 2.0)),
        ])
        plugin._clear_nav2_costmaps = Mock()
        with mock.patch.object(
                MODULE,
                'validate_nav2_path',
                side_effect=[
                    (False, 'wall corner', None),
                    (True, '', {'first_yaw': math.pi / 2}),
                ]) as validator:
            path, summary = plugin._compute_validated_nav2_path(
                {'x': 0.5, 'y': 2.0, 'yaw': math.pi},
                {'x': 0.0, 'y': 0.0, 'yaw': math.pi},
                0,
            )
        self.assertEqual(len(path.poses), 2)
        expected_yaw = math.atan2(2.0, 0.5)
        self.assertAlmostEqual(
            path.poses[0].pose.orientation.z, math.sin(expected_yaw / 2))
        self.assertEqual(summary['attempts'], 2)
        plugin._clear_nav2_costmaps.assert_called_once()
        validation_args = validator.call_args.args
        self.assertAlmostEqual(validation_args[4], 0.225)
        self.assertAlmostEqual(validation_args[5], 0.325)
        self.assertEqual(validation_args[6], 254)

    def test_nav2_path_planning_failure_waits_without_follow_goal(self):
        plugin = MODULE.ControlledSpatialPlugin.__new__(
            MODULE.ControlledSpatialPlugin)
        plugin.lock = threading.RLock()
        plugin.pose = {'x': 0.0, 'y': 0.0, 'yaw': 0.0}
        plugin.pose_received = time.monotonic()
        plugin.stop_generation = 0
        plugin.last_error = ''
        plugin.straight_settings = {'pose_timeout_s': 0.5}
        plugin.nav2_path_preflight_settings = (
            MODULE.nav2_path_preflight_settings({
                'nav2_path_preflight': {
                    'enabled': True,
                    'max_attempts': 2,
                    'retry_hold_s': 0.0,
                },
            })
        )
        plugin.nav2_obstacle_settings = MODULE.nav2_obstacle_settings({
            'nav2_obstacle_gate': {'enabled': True},
        })
        plugin._lethal_start_cost = lambda: None
        plugin._start_cost_above = lambda _: None
        plugin._compute_validated_nav2_path = Mock(
            side_effect=RuntimeError('No footprint-safe Nav2 path'))
        plugin.client = Mock()
        nav = {
            'action_id': 'planning-wait',
            'mode': 'nav2',
            'state': 'planning',
            'attempt': 0,
            'planning_failures': 0,
            'target': {'x': 2.0, 'y': 0.0, 'yaw': 0.0},
        }
        plugin.nav = nav
        plugin._run_nav2_planning(nav, threading.Event())
        self.assertEqual(nav['state'], 'waiting_retry')
        self.assertTrue(nav['planning_retry'])
        self.assertEqual(nav['planning_failures'], 1)
        plugin.client.send_goal_async.assert_not_called()

    def test_nav2_inscribed_start_failure_retries_without_escape(self):
        plugin = MODULE.ControlledSpatialPlugin.__new__(
            MODULE.ControlledSpatialPlugin)
        plugin.lock = threading.RLock()
        plugin.pose = {'x': 0.0, 'y': 0.0, 'yaw': 0.0}
        plugin.pose_received = time.monotonic()
        plugin.stop_generation = 0
        plugin.last_error = ''
        plugin.straight_settings = {'pose_timeout_s': 0.5}
        plugin.nav2_path_preflight_settings = (
            MODULE.nav2_path_preflight_settings({
                'nav2_path_preflight': {
                    'enabled': True,
                    'max_attempts': 2,
                    'retry_hold_s': 0.0,
                },
            })
        )
        plugin.nav2_obstacle_settings = MODULE.nav2_obstacle_settings({
            'nav2_obstacle_gate': {'enabled': True},
        })
        plugin._lethal_start_cost = lambda: None
        plugin._compute_validated_nav2_path = Mock(
            side_effect=RuntimeError(
                'Nav2 path planner terminal status 6'))

        def begin_escape(nav):
            nav['state'] = 'escaping'
            return True

        plugin._begin_nav2_lethal_escape_locked = Mock(
            side_effect=begin_escape)
        nav = {
            'action_id': 'planning-escape',
            'mode': 'nav2',
            'state': 'planning',
            'attempt': 0,
            'planning_failures': 0,
            'target': {'x': 2.0, 'y': 0.0, 'yaw': 0.0},
        }
        plugin.nav = nav

        plugin._run_nav2_planning(nav, threading.Event())

        self.assertEqual(nav['state'], 'waiting_retry')
        self.assertTrue(nav['planning_retry'])
        self.assertEqual(nav['planning_failures'], 1)
        plugin._begin_nav2_lethal_escape_locked.assert_not_called()

    def test_nav2_physical_start_failure_routes_to_escape(self):
        plugin = MODULE.ControlledSpatialPlugin.__new__(
            MODULE.ControlledSpatialPlugin)
        plugin.lock = threading.RLock()
        plugin.pose = {'x': 0.0, 'y': 0.0, 'yaw': 0.0}
        plugin.pose_received = time.monotonic()
        plugin.stop_generation = 0
        plugin.last_error = ''
        plugin.straight_settings = {'pose_timeout_s': 0.5}
        plugin.nav2_path_preflight_settings = (
            MODULE.nav2_path_preflight_settings({
                'nav2_path_preflight': {
                    'enabled': True,
                    'max_attempts': 2,
                    'retry_hold_s': 0.0,
                },
            })
        )
        plugin.nav2_obstacle_settings = MODULE.nav2_obstacle_settings({
            'nav2_obstacle_gate': {'enabled': True},
        })
        plugin._lethal_start_cost = lambda: 254
        plugin._compute_validated_nav2_path = Mock(
            side_effect=RuntimeError(
                'Nav2 path planner terminal status 6'))

        def begin_escape(nav):
            nav['state'] = 'escaping'
            return True

        plugin._begin_nav2_lethal_escape_locked = Mock(
            side_effect=begin_escape)
        nav = {
            'action_id': 'planning-escape',
            'mode': 'nav2',
            'state': 'planning',
            'attempt': 0,
            'planning_failures': 0,
            'target': {'x': 2.0, 'y': 0.0, 'yaw': 0.0},
        }
        plugin.nav = nav

        plugin._run_nav2_planning(nav, threading.Event())

        self.assertEqual(nav['state'], 'escaping')
        plugin._begin_nav2_lethal_escape_locked.assert_called_once_with(nav)

    def test_nav2_path_preflight_defers_start_blocked_to_lethal_escape(self):
        plugin = MODULE.ControlledSpatialPlugin.__new__(
            MODULE.ControlledSpatialPlugin)
        plugin.lock = threading.RLock()
        plugin.nav = None
        plugin.pose = {'x': 0.0, 'y': 0.0, 'yaw': 0.0}
        plugin.stop_generation = 0
        plugin.config = {}
        plugin.nav2_obstacle_settings = MODULE.nav2_obstacle_settings({
            'nav2_obstacle_gate': {'enabled': True},
        })
        plugin.nav2_path_preflight_settings = (
            MODULE.nav2_path_preflight_settings({
                'nav2_path_preflight': {'enabled': True},
            })
        )
        plugin._lethal_start_cost = lambda: 99
        plugin.path_client = Mock()
        plugin.path_client.wait_for_server.return_value = True
        plugin.client = Mock()
        plugin.client.wait_for_server.return_value = True
        plugin._request_nav2_path = Mock()
        plugin._begin_nav2_lethal_escape_locked = Mock(return_value=True)
        result = plugin._navigate_owned(
            {'x': 1.0, 'y': 0.0, 'yaw': 0.0})
        self.assertEqual(result['status'], 'accepted')
        plugin._request_nav2_path.assert_not_called()
        plugin._begin_nav2_lethal_escape_locked.assert_called_once()
        plugin.client.send_goal_async.assert_not_called()

    def test_nav2_escape_resume_returns_to_path_planning_gate(self):
        plugin = MODULE.ControlledSpatialPlugin.__new__(
            MODULE.ControlledSpatialPlugin)
        plugin.lock = threading.RLock()
        nav = {
            'action_id': 'escape-resume',
            'mode': 'nav2',
            'state': 'escaping',
            'attempt': 1,
        }
        plugin.nav = nav
        plugin._stop_escape_cmd = Mock()
        plugin._start_nav2_planning_locked = Mock()
        plugin._send_nav2_goal_locked = Mock()
        plugin._resume_nav2_after_escape(nav)
        plugin._start_nav2_planning_locked.assert_called_once_with(nav)
        plugin._send_nav2_goal_locked.assert_not_called()

    def test_lethal_start_checks_the_whole_footprint_not_only_center(self):
        message = self.nav2_costmap(width=120, height=80)
        message.data[60 * 120 + 67] = 253
        message.header = SimpleNamespace(frame_id='map', stamp=stamp())
        plugin = MODULE.ControlledSpatialPlugin.__new__(
            MODULE.ControlledSpatialPlugin)
        plugin.lock = threading.RLock()
        plugin.node = fake_node()
        plugin.global_costmap_raw = message
        plugin.global_costmap_raw_received = time.monotonic()
        plugin.global_costmap = None
        plugin.global_costmap_received = 0.0
        plugin.pose = {'x': 3.0, 'y': 3.0, 'yaw': 0.0}
        plugin.config = {'lethal_start_radius': 0.37}
        plugin.nav2_obstacle_settings = MODULE.nav2_obstacle_settings({
            'nav2_obstacle_gate': {
                'enabled': True,
                'escape_cost_threshold': 95,
            },
        })
        plugin.nav2_path_preflight_settings = (
            MODULE.nav2_path_preflight_settings({}))
        self.assertIsNone(plugin._lethal_start_cost())
        self.assertEqual(plugin._start_cost_above(253), 253)
        message.data[60 * 120 + 67] = 254
        self.assertEqual(plugin._lethal_start_cost(), 254)


class EmergencyStopSafetyTests(unittest.TestCase):
    @staticmethod
    def diagnostics(value, level=0):
        return SimpleNamespace(
            status=[SimpleNamespace(
                level=level,
                name='diagnostic_broadcaster: Emergency stop',
                message='急停状态',
                values=[SimpleNamespace(
                    key='stop_button_status',
                    value=value,
                )],
            )],
        )

    def test_estop_state_parser_handles_normal_and_pressed_values(self):
        normal, _ = MODULE.estop_state_from_diagnostics(
            self.diagnostics('正常'))
        pressed, detail = MODULE.estop_state_from_diagnostics(
            self.diagnostics('按下'))
        warning, _ = MODULE.estop_state_from_diagnostics(
            self.diagnostics('正常', level=2))
        self.assertFalse(normal)
        self.assertTrue(pressed)
        self.assertTrue(warning)
        self.assertEqual(detail, '按下')

    def test_estop_latches_cancel_and_does_not_resume_on_release(self):
        plugin = MODULE.ControlledSpatialPlugin.__new__(
            MODULE.ControlledSpatialPlugin)
        plugin.lock = threading.RLock()
        plugin.estop_active = False
        plugin.estop_latched = False
        plugin.estop_detail = ''
        plugin.estop_last_change = 0.0
        plugin.last_error = ''
        plugin.stop_nav = Mock()

        class ImmediateThread:
            def __init__(self, target, **kwargs):
                self.target = target

            def start(self):
                self.target()

        message = self.diagnostics('按下')
        with mock.patch.object(MODULE.threading, 'Thread', ImmediateThread):
            plugin._hardware_states(message)
        self.assertTrue(plugin.estop_active)
        self.assertTrue(plugin.estop_latched)
        plugin.stop_nav.assert_called_once()
        with self.assertRaises(RuntimeError):
            plugin._clear_estop_latch_for_navigation()

        plugin._hardware_states(self.diagnostics('正常'))
        self.assertFalse(plugin.estop_active)
        self.assertTrue(plugin.estop_latched)
        plugin._clear_estop_latch_for_navigation()
        self.assertFalse(plugin.estop_latched)


if __name__ == "__main__":
    unittest.main()
