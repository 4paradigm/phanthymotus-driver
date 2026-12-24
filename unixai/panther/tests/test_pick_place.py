"""vision_pick_and_drop: kinematics, gripper curve, depth scene and the MCP/ACP contract.

No ROS or robot: the arm, gripper and camera are a fake ``PantherDevice`` and a
synthetic registered depth image rendered from a known table and box.
"""
import math
import sys
import threading
import time
import unittest
import zlib
from array import array
from pathlib import Path
from types import SimpleNamespace as NS
from unittest import mock

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT), str(ROOT.parents[1])]

from contracts import RIGHT_ARM_JOINTS, parse_joint_limits  # noqa: E402
from common import vendor_runtime  # noqa: E402
from device import PantherDevice  # noqa: E402
from pick_place import PickPlacePlugin  # noqa: E402
from pick_place.gripper import CLOSED_POSITION, GripperCurve, feedback_position, touching  # noqa: E402
from pick_place.geometry import decode_depth  # noqa: E402
from pick_place.inputs import MIN_DEPTH_FRAMES, ObservationInputs, ObservationTimeout, _forward, fuse_depth, resolve_topics  # noqa: E402
from pick_place.kinematics import (Chain, IKError, rpy_matrix, side_rotation, straight_path, timed,  # noqa: E402
                                   top_down_rotation)
from pick_place.scene import (SceneError, check_place_area, estimate_object, finger_obstacles,  # noqa: E402
                              ghosts_behind, image_directions, in_cylinders, surroundings, swept_obstacles, table_point)
from pick_place.transfer import (ARM_CLEARANCE_M, SIDE_GRASP_SEEDS_DEG,  # noqa: E402
                                 ArmBlocked, BodyStateUnavailable, TransferRejected, arm_cylinders,
                                 check_arm_clear, check_clear_joint_move, check_unchanged, plan, plan_place,
                                 require_body_state)

URDF = (ROOT / "resource" / "panther.urdf").read_text()
LIMITS = parse_joint_limits(URDF)
TOOL = (0.012, 0.0, -0.157)
K = np.array([[522.754, 0, 323.204], [0, 522.828, 242.012], [0, 0, 1.0]])
WIDTH, HEIGHT = 640, 480
# Top-grasp scene: a desk low enough for a vertical hand with the 133 mm tool.
TABLE_Z = -0.568
BOX = {"centre": (0.40, -0.20), "size": (0.070, 0.040, 0.060), "yaw": math.radians(30)}
RGB_TOPIC, DEPTH_TOPIC = "/ns/panther/camera/rgb", "/ns/panther/camera/depth"
LONG_AXIS = np.array([math.cos(BOX["yaw"]), math.sin(BOX["yaw"])])
NARROW_AXIS = np.array([-math.sin(BOX["yaw"]), math.cos(BOX["yaw"])])


def beside(along_mm, across_mm=0.0, size=(0.02, 0.02, 0.05)):
    """A separate box offset from BOX along its narrow (closing) and long axes."""
    centre = np.array(BOX["centre"]) + NARROW_AXIS * along_mm / 1000 + LONG_AXIS * across_mm / 1000
    return {"centre": tuple(centre), "size": size, "yaw": BOX["yaw"]}


def chain():
    return Chain(URDF, "body_link", "right_connector", RIGHT_ARM_JOINTS, TOOL)


def camera_pose(position=(0.10, -0.03, 0.25), pitch_deg=62.0):
    """Optical frame in body_link: looking forward and down, image right = body -Y."""
    c, s = math.cos(math.radians(pitch_deg)), math.sin(math.radians(pitch_deg))
    z_axis = np.array([c, 0.0, -s])
    x_axis = np.array([0.0, -1.0, 0.0])
    y_axis = np.cross(z_axis, x_axis)
    pose = np.eye(4)
    pose[:3, :3] = np.column_stack((x_axis, y_axis, z_axis))
    pose[:3, 3] = position
    return pose


def render(camera, boxes=(BOX,), table_z=TABLE_Z, *, edge_y=None, floor_z=-1.17):
    """Axial depth (mm) of a level table with standing boxes; it ends at ``edge_y`` on the right."""
    u, v = np.meshgrid(np.arange(WIDTH), np.arange(HEIGHT))
    rays = np.stack(((u - K[0, 2]) / K[0, 0], (v - K[1, 2]) / K[1, 1], np.ones_like(u, float)), -1)
    directions = rays @ camera[:3, :3].T
    origin = camera[:3, 3]
    t = (table_z - origin[2]) / directions[..., 2]
    t[t <= 0] = np.inf
    if edge_y is not None:
        beside = origin[1] + t * directions[..., 1] < edge_y
        t = np.where(beside, (floor_z - origin[2]) / directions[..., 2], t)
    for box in boxes:
        cx, cy = box["centre"]
        if "radius" in box:  # an upright cylinder
            offset = origin[:2] - [cx, cy]
            a = (directions[..., :2] ** 2).sum(axis=-1)
            b = directions[..., :2] @ offset
            root = np.sqrt(np.maximum(b ** 2 - a * (offset @ offset - box["radius"] ** 2), 0))
            top = (table_z + box["height"] - origin[2]) / directions[..., 2]
            under = (table_z + box.get("bottom", 0.0) - origin[2]) / directions[..., 2]
            enter, leave = np.maximum((-b - root) / a, top), np.minimum((-b + root) / a, under)
            hit = (root > 0) & (enter < leave) & (enter > 0)
            t = np.where(hit & (enter < t), enter, t)
            continue
        length, width, height = box["size"]
        cos, sin = math.cos(box["yaw"]), math.sin(box["yaw"])
        rotation = np.array([[cos, -sin, 0], [sin, cos, 0], [0, 0, 1]])
        local_origin = rotation.T @ (origin - [cx, cy, table_z])
        local_dir = directions @ rotation
        low = np.array([-length / 2, -width / 2, box.get("bottom", 0.0)])
        high = np.array([length / 2, width / 2, height])
        with np.errstate(divide="ignore", invalid="ignore"):
            t1 = (low - local_origin) / local_dir
            t2 = (high - local_origin) / local_dir
        near = np.nanmax(np.minimum(t1, t2), axis=-1)
        far = np.nanmin(np.maximum(t1, t2), axis=-1)
        hit = (near <= far) & (near > 0)
        t = np.where(hit & (near < t), near, t)
    depth = np.where(np.isfinite(t), t * 1000, 0)  # rays are unit-z, so t is axial depth
    return np.clip(depth, 0, 65535).astype("<u2")


def normalized(camera, point):
    local = camera[:3, :3].T @ (np.asarray(point) - camera[:3, 3])
    x = K[0, 0] * local[0] / local[2] + K[0, 2]
    y = K[1, 1] * local[1] / local[2] + K[1, 2]
    return [x * 2 / WIDTH - 1, y * 2 / HEIGHT - 1]


def observation(camera=None, boxes=(BOX,), table_z=TABLE_Z):
    camera = camera_pose() if camera is None else camera
    depth = render(camera, boxes, table_z)
    return {"result": {"observation_id": "obs-1", "input_identity": {"topics": [], "session_id": "s"}},
            "metadata": {"width": WIDTH, "height": HEIGHT, "intrinsics": {"K": K.ravel().tolist()},
                         "camera_pose": camera.tolist(), "lift_position_m": 0.6,
                         "odom_pose": {"frame_id": "odom", "x": 0.0, "y": 0.0, "yaw": 0.0}},
            "depth_zlib": zlib.compress(depth.tobytes()), "jpeg": b"\xff\xd8"}


CONFIG = {"grasp_mode": "top", "joint_speed_deg_s": 15.0, "linear_speed_mm_s": 40.0, "approach_height_mm": 100.0,
          "grasp_depth_mm": 25.0, "squeeze_mm": 5.0, "open_margin_mm": 15.0,
          "place_release_height_mm": 10.0, "abort_on_missed_grasp": True, "observe_after_transfer": False,
          "ready_joints_deg": "", "observation_joints_deg": ""}


def ready_pose():
    """A raised pose above the workspace, solved once for the tests."""
    target = np.eye(4)
    target[:3, :3] = top_down_rotation([1, 0, 0])
    target[:3, 3] = [0.40, -0.25, -0.40]
    seed = np.radians([33, -92, -2, -140, -100, 68, -11, 39])
    return chain().solve(target, seed, LIMITS)


READY = None


def ready():
    global READY
    if READY is None:
        READY = ready_pose()
    return READY


# Side grasp scene: the measured desk height on the robot (0.37 m below body_link at lift 0.62)
# and a 65 mm square, 150 mm tall bottle-like box ahead of the right arm.
SIDE_TABLE_Z = -0.37
BOTTLE = {"centre": (0.58, -0.22), "size": (0.065, 0.065, 0.150), "yaw": 0.0}
SIDE_PLACE = (0.58, -0.06)
SIDE_READY = None


def side_ready():
    """Fingers level, 20 cm over the desk, back from the bottle."""
    global SIDE_READY
    if SIDE_READY is None:
        target = np.eye(4)
        target[:3, :3] = side_rotation([1, 0, 0], [0, 1, 0])
        target[:3, 3] = [0.45, -0.25, SIDE_TABLE_Z + 0.20]
        SIDE_READY = chain().solve(target, np.radians(SIDE_GRASP_SEEDS_DEG[0]), LIMITS)
    return SIDE_READY


def side_observation(boxes=(BOTTLE,)):
    return observation(boxes=boxes, table_z=SIDE_TABLE_Z)


class KinematicsTests(unittest.TestCase):
    def test_zero_pose_hangs_the_hand_below_the_shoulder(self):
        pose = chain().fk(np.zeros(8))
        np.testing.assert_allclose(pose[:3, :3], np.eye(3), atol=1e-9)
        self.assertLess(pose[2, 3], -0.6)
        self.assertLess(pose[1, 3], -0.2)

    def test_rejects_a_chain_with_other_movable_joints(self):
        with self.assertRaises(ValueError):
            Chain(URDF, "base_link", "right_connector", RIGHT_ARM_JOINTS)

    def test_inverse_round_trip_inside_limits(self):
        arm = chain()
        rng = np.random.default_rng(3)
        lower = np.array([LIMITS[name][0] for name in RIGHT_ARM_JOINTS])
        upper = np.array([LIMITS[name][1] for name in RIGHT_ARM_JOINTS])
        for _ in range(5):
            q = lower + (upper - lower) * rng.uniform(0.2, 0.8, 8)
            target = arm.fk(q)
            seed = np.clip(q + rng.normal(0, 0.15, 8), lower, upper)
            solved = arm.solve(target, seed, LIMITS)
            np.testing.assert_allclose(arm.fk(solved)[:3, 3], target[:3, 3], atol=0.001)
            self.assertTrue(np.all(solved >= lower) and np.all(solved <= upper))

    def test_top_grasp_in_front_is_reachable_and_far_one_is_not(self):
        arm = chain()
        target = np.eye(4)
        target[:3, :3] = top_down_rotation([1, 0, 0])
        target[:3, 3] = [0.40, -0.20, -0.45]
        solved = arm.solve(target, np.radians([48, -92, -1, -157, -126, 47, 8, 39]), LIMITS)
        np.testing.assert_allclose(arm.fk(solved)[:3, 3], target[:3, 3], atol=0.001)
        target[:3, 3] = [1.5, -0.2, -0.45]
        with self.assertRaises(IKError):
            arm.solve(target, solved, LIMITS)

    def test_straight_descent_stays_on_the_line(self):
        arm = chain()
        start = ready()
        top = arm.fk(start)
        bottom = top.copy()
        bottom[2, 3] -= 0.08
        points = straight_path(arm, start, top, bottom, LIMITS)
        self.assertGreaterEqual(len(points), 8)
        for point in points:
            position = arm.fk(point)[:3, 3]
            self.assertLess(np.linalg.norm(position[:2] - top[:2, 3]), 0.0015)

    def test_times_increase_and_respect_joint_speed(self):
        start = np.zeros(8)
        points = [np.full(8, 0.1 * i) for i in range(1, 6)]
        times = timed(points, start, max_joint_speed=math.radians(15))
        self.assertTrue(all(b > a for a, b in zip([0] + times, times)))
        previous_t, previous = 0.0, start
        for moment, point in zip(times, points):
            self.assertLessEqual(np.max(np.abs(point - previous)) / (moment - previous_t), math.radians(15) * 1.001)
            previous_t, previous = moment, point
        self.assertGreaterEqual(timed([start], start, max_joint_speed=1.0)[0], 1.0)


class SideKinematicsTests(unittest.TestCase):
    def test_side_rotation_points_the_fingers_along_the_approach(self):
        approach = np.array([math.cos(0.3), math.sin(0.3), 0.0])
        closing = np.cross([0, 0, 1], approach)
        rotation = side_rotation(approach, closing)
        np.testing.assert_allclose(rotation[:, 2], -approach, atol=1e-9)  # fingertips along tool -Z
        np.testing.assert_allclose(rotation[:, 1], closing, atol=1e-9)
        self.assertAlmostEqual(np.linalg.det(rotation), 1.0)
        with self.assertRaises(ValueError):
            side_rotation([0, 0, 1], [0, 1, 0])

    def test_level_grasp_over_the_desk_is_reachable_with_the_bundled_limits(self):
        arm = chain()
        target = np.eye(4)
        target[:3, :3] = side_rotation([1, 0, 0], [0, 1, 0])
        target[:3, 3] = [0.60, -0.20, SIDE_TABLE_Z + 0.05]
        q = arm.solve(target, np.radians(SIDE_GRASP_SEEDS_DEG[0]), LIMITS)
        np.testing.assert_allclose(arm.fk(q)[:3, 3], target[:3, 3], atol=0.001)


class GripperTests(unittest.TestCase):
    def test_curve_matches_measured_points(self):
        curve = GripperCurve()
        for position, width in ((0.0, 97), (0.316, 73), (0.67, 27), (CLOSED_POSITION, 0)):
            self.assertAlmostEqual(curve.width(position), width, delta=1.5)
        self.assertAlmostEqual(curve.width(0.5), 50, delta=3)
        for width in (90, 60, 30, 5):
            self.assertAlmostEqual(curve.width(curve.position(width)), width, places=6)
        self.assertEqual(curve.position(200), 0.0)
        self.assertEqual(curve.position(-5), CLOSED_POSITION)

    def test_rejects_non_monotonic_curve(self):
        with self.assertRaises(ValueError):
            GripperCurve({"rate_rad": 4.0})

    def test_feedback_ignores_implausible_and_stale_values(self):
        self.assertEqual(feedback_position({"fresh": True, "data": {"position": [0.42]}}), 0.42)
        self.assertIsNone(feedback_position({"fresh": True, "data": {"position": [-32.748]}}))
        self.assertIsNone(feedback_position({"fresh": False, "data": {"position": [0.42]}}))
        self.assertIsNone(feedback_position({"fresh": True, "data": {"position": []}}))


class GripperFeedbackTests(unittest.TestCase):
    def test_position_is_read_from_the_arrays_rclpy_returns(self):
        class JointState:
            def __init__(self, position):
                self.name, self.position = ["joint_rf"], position

            def get_fields_and_field_types(self):
                return {"name": "", "position": ""}

        for position in (array("d", [0.142]), np.array([0.142])):
            device = object.__new__(PantherDevice)
            device._get = lambda name: (JointState(position), time.monotonic())
            state = device.gripper_state()["right"]
            self.assertEqual(state["data"], {"name": ["joint_rf"], "position": [0.142]})
            self.assertEqual(feedback_position(dict(state, fresh=True)), 0.142)


class TouchingTests(unittest.TestCase):
    def test_readings_from_the_robot(self):
        # (command, settled position, effort) on 2026-12-23.
        for empty in ((0.50, 0.4998, 0.052), (0.60, 0.60, 0.017), (0.927, 0.927, 0.386)):
            self.assertIsNone(touching(*empty), empty)
        self.assertIsNone(touching(0.4846, 0.484, 0.06))  # fingers just reaching the bottle
        self.assertEqual(touching(0.5138, 0.512, 0.135), "finger_effort")
        self.assertEqual(touching(0.50, 0.48, None), "finger_stop_position")


class JointZeroTests(unittest.TestCase):
    ZERO = np.radians([5.5, 2.9, 1.4, 1.1, -3.9, -1.0, -0.1, -0.1])

    def test_readings_are_corrected_before_the_urdf_geometry(self):
        corrected = Chain(URDF, "body_link", "right_connector", RIGHT_ARM_JOINTS, TOOL, self.ZERO)
        q = np.asarray(side_ready(), dtype=float)
        np.testing.assert_allclose(corrected.fk(q), chain().fk(q + self.ZERO), atol=1e-12)
        # Solutions are robot readings again, inside the robot's own limits.
        target = corrected.fk(q)
        target[0, 3] += 0.02
        solved = corrected.solve(target, q, LIMITS)
        np.testing.assert_allclose(corrected.fk(solved)[:3, 3], target[:3, 3], atol=0.001)

    def test_mounted_arm_moves_and_solves_as_a_whole(self):
        mount = ([-0.014, -0.007, 0.002], np.radians([0.4, 1.0, 0.0]))
        mounted = Chain(URDF, "body_link", "right_connector", RIGHT_ARM_JOINTS, TOOL, mount=mount)
        q = np.asarray(side_ready(), dtype=float)
        moved = np.eye(4)
        moved[:3, :3], moved[:3, 3] = rpy_matrix(*mount[1]), mount[0]
        np.testing.assert_allclose(mounted.fk(q), moved @ chain().fk(q), atol=1e-12)
        target = mounted.fk(q)
        target[0, 3] += 0.02
        np.testing.assert_allclose(mounted.fk(mounted.solve(target, q, LIMITS))[:3, 3], target[:3, 3], atol=0.001)

    def test_malformed_correction_is_rejected(self):
        with self.assertRaisesRegex(ValueError, "joint_zero"):
            Chain(URDF, "body_link", "right_connector", RIGHT_ARM_JOINTS, TOOL, [0.0] * 7)


class SceneTests(unittest.TestCase):
    def setUp(self):
        self.camera = camera_pose()
        self.depth = render(self.camera)
        point = [*BOX["centre"], TABLE_Z + BOX["size"][2]]
        x, y = normalized(self.camera, point)
        self.assertTrue(-1 < x < 1 and -1 < y < 1)
        self.pixel = [round((x + 1) * WIDTH / 2), round((y + 1) * HEIGHT / 2)]

    def test_measures_box_footprint_height_and_narrow_axis(self):
        scene = estimate_object(self.depth, K, self.camera, self.pixel)
        self.assertAlmostEqual(scene["width_m"], 0.040, delta=0.004)
        self.assertAlmostEqual(scene["length_m"], 0.070, delta=0.006)
        self.assertAlmostEqual(scene["height_m"], 0.060, delta=0.004)
        np.testing.assert_allclose(scene["centre"][:2], BOX["centre"], atol=0.005)
        self.assertAlmostEqual(scene["centre"][2], TABLE_Z, delta=0.003)
        narrow = np.array([-math.sin(BOX["yaw"]), math.cos(BOX["yaw"]), 0])
        self.assertGreater(abs(scene["closing_axis"] @ narrow), math.cos(math.radians(5)))

    def test_flat_point_and_missing_table_are_rejected(self):
        table_pixel = [320, 300]
        with self.assertRaises(SceneError):
            estimate_object(self.depth, K, self.camera, table_pixel)
        with self.assertRaises(SceneError):
            estimate_object(np.zeros_like(self.depth), K, self.camera, self.pixel)

    def test_touching_neighbour_is_rejected(self):
        neighbour = {"centre": (0.40, -0.135), "size": (0.07, 0.09, 0.05), "yaw": BOX["yaw"]}
        depth = render(self.camera, (BOX, neighbour))
        with self.assertRaises(SceneError):
            estimate_object(depth, K, self.camera, self.pixel)

    def test_table_point_directions_and_place_check(self):
        scene = estimate_object(self.depth, K, self.camera, self.pixel)
        normal, table = scene["table_normal"], scene["table_point"]
        target = [0.40, -0.05, TABLE_Z]
        x, y = normalized(self.camera, target)
        hit = table_point(K, self.camera, [(x + 1) * WIDTH / 2, (y + 1) * HEIGHT / 2], table, normal)
        np.testing.assert_allclose(hit, target, atol=0.004)
        right, down = image_directions(self.camera, normal)
        np.testing.assert_allclose(right, [0, -1, 0], atol=0.02)
        np.testing.assert_allclose(down, [-1, 0, 0], atol=0.02)
        check_place_area(scene, self.depth, K, self.camera, np.array(target), 0.05)
        # Moving 30 mm overlaps the box's own footprint; that is allowed.
        check_place_area(scene, self.depth, K, self.camera, scene["centre"] + right * 0.03, 0.05)
        other = {"centre": (0.40, -0.05), "size": (0.05, 0.05, 0.04), "yaw": 0.0}
        depth = render(self.camera, (BOX, other))
        busy = estimate_object(depth, K, self.camera, self.pixel)
        with self.assertRaises(SceneError):
            check_place_area(busy, depth, K, self.camera, np.array(target), 0.05)
        with self.assertRaises(SceneError):
            check_place_area(scene, self.depth, K, self.camera, np.array([2.5, -0.2, TABLE_Z]), 0.05)

    def test_placement_over_the_table_edge_is_rejected(self):
        # The desk ends at y = -0.30; past it the camera sees the floor.
        depth = render(self.camera, edge_y=-0.30)
        scene = estimate_object(depth, K, self.camera, self.pixel)
        def place(y, image=depth):
            check_place_area(scene, image, K, self.camera, np.array([0.55, y, TABLE_Z]), 0.05)
        place(-0.24)
        for y in (-0.27, -0.30, -0.33):  # a corner, half and most of it over the edge
            with self.subTest(y=y), self.assertRaisesRegex(SceneError, "edge of the table"):
                place(y)
        # A floor that returns no depth, or lies past the depth limit, is no table either.
        dark, deep = depth.copy(), depth.copy()
        floor = depth > render(self.camera) + 50
        dark[floor], deep[floor] = 0, 4000
        with self.assertRaisesRegex(SceneError, "Too little visible depth"):
            place(-0.30, dark)
        with self.assertRaisesRegex(SceneError, "edge of the table"):
            place(-0.30, deep)

    def test_finger_paths_find_a_neighbour_beside_the_object(self):
        # 40 mm box, fingers open to 55 mm: each finger sweeps 27.5..42.5 mm from the centre.
        scene = estimate_object(self.depth, K, self.camera, self.pixel)

        def check(scene, opening=0.055, tip=0.035, finger=(0.015, 0.030)):
            return finger_obstacles(scene, scene["centre"], scene["closing_axis"], (opening, opening), tip, finger)

        seen, obstacle = check(scene)
        self.assertGreater(seen, 30)
        self.assertIsNone(obstacle)
        # A 50 mm box 14 mm past the far face: separate from the object, but in a finger's path.
        depth = render(self.camera, (BOX, beside(-44)))
        scene = estimate_object(depth, K, self.camera, self.pixel)
        self.assertAlmostEqual(scene["width_m"], 0.040, delta=0.004)
        self.assertAlmostEqual(check(scene)[1], 0.050, delta=0.005)
        # Fingertips stopping above it, or a narrower opening that misses it, clear it.
        self.assertIsNone(check(scene, tip=0.056)[1])
        self.assertIsNone(check(scene, opening=0.044, finger=(0.006, 0.030))[1])


class SweptObstacleTests(unittest.TestCase):
    def scene(self, boxes):
        camera = camera_pose()
        depth = render(camera, boxes, SIDE_TABLE_Z)
        x, y = normalized(camera, [*BOTTLE["centre"], SIDE_TABLE_Z + 0.15])
        return estimate_object(depth, K, camera, [round((x + 1) * WIDTH / 2), round((y + 1) * HEIGHT / 2)])

    def check(self, scene):
        tip = scene["centre"] + np.array([0.0025, 0, 0.075])
        return swept_obstacles(scene, tip, [1, 0, 0], (-0.14, 0.004), 0.057, 0.06)

    def test_finds_what_stands_in_the_hands_way_only(self):
        seen, obstacle = self.check(self.scene((BOTTLE,)))
        self.assertGreater(seen, 30)
        self.assertIsNone(obstacle)  # the bottle itself is not an obstacle
        cup = {"centre": (0.48, -0.22), "size": (0.04, 0.04, 0.09), "yaw": 0.0}
        self.assertAlmostEqual(self.check(self.scene((BOTTLE, cup)))[1], 0.09, delta=0.006)
        # Lower than the fingers' lower edge, off to the side, or behind the bottle: clear.
        low = dict(cup, size=(0.04, 0.04, 0.04))
        aside = dict(cup, centre=(0.48, -0.32))
        behind = dict(cup, centre=(0.68, -0.22))
        for other in (low, aside, behind):
            self.assertIsNone(self.check(self.scene((BOTTLE, other)))[1], other)

    def test_a_glint_floating_at_a_round_bottle_is_not_an_obstacle(self):
        bottle = {"centre": BOTTLE["centre"], "radius": 0.030, "height": 0.176}
        near = camera_pose()[:2, 3] - bottle["centre"]
        near /= np.linalg.norm(near)

        def patch(gap, size=(0.012, 0.012, 0.128), bottom=0.115):
            centre = tuple(np.array(bottle["centre"]) + near * (bottle["radius"] + gap))
            return {"centre": centre, "size": size, "yaw": math.atan2(near[1], near[0]), "bottom": bottom}

        scene = self.scene((bottle, patch(0.014)))
        self.assertTrue(scene["round"])
        self.assertIsNone(self.check(scene)[1])
        # Farther out, as large as a finger, or standing on the table: still in the way.
        finger = patch(0.030, size=(0.050, 0.015, 0.128))
        for other in (patch(0.050), finger, patch(0.022, bottom=0.0)):
            obstacle = self.check(self.scene((bottle, other)))[1]
            self.assertIsNotNone(obstacle, other)
            self.assertAlmostEqual(obstacle, 0.128, delta=0.008)

    def test_a_glint_at_the_rim_of_a_paper_cup_is_not_an_obstacle(self):
        # Wider at the rim than at the foot; on 2026-12-24 the glint lay in line with the rim only.
        at = BOTTLE["centre"]
        cup = [{"centre": at, "radius": radius, "height": top, "bottom": top - 0.012}
               for radius, top in zip(np.linspace(0.026, 0.036, 8), np.arange(1, 9) * 0.012)]
        near = camera_pose()[:2, 3] - at
        near /= np.linalg.norm(near)
        side = np.array([-near[1], near[0]])

        def patch(aside, bottom=0.092):
            return {"centre": tuple(at + near * 0.045 + side * aside), "size": (0.006, 0.006, 0.108),
                    "yaw": math.atan2(near[1], near[0]), "bottom": bottom}

        def seen(*others):
            camera = camera_pose()
            depth = render(camera, (*cup, *others), SIDE_TABLE_Z)
            x, y = normalized(camera, [*at, SIDE_TABLE_Z + 0.08])
            scene = estimate_object(depth, K, camera, [round((x + 1) * WIDTH / 2), round((y + 1) * HEIGHT / 2)])
            self.assertTrue(scene["round"])
            tall = np.setdiff1d(np.flatnonzero(scene["heights"] > 0.02), scene["object_mask"])
            return tall.size

        self.assertEqual(seen(), 0)
        self.assertEqual(seen(patch(0.031)), 0)
        self.assertGreater(seen(patch(0.031, bottom=0.0)), 0)  # standing on the table
        self.assertGreater(seen(patch(0.060)), 0)  # beside the cup


class SidePlanTests(unittest.TestCase):
    # The robot's own fingers, as in config.yaml.
    HAND = {"fingers_m": (0.028, 0.027), "finger_length_m": 0.098}

    def setUp(self):
        self.camera = camera_pose()
        self.observation = side_observation()
        self.pick = normalized(self.camera, [*BOTTLE["centre"], SIDE_TABLE_Z + 0.15])
        self.place = normalized(self.camera, [*SIDE_PLACE, SIDE_TABLE_Z])

    def make(self, **kwargs):
        args = dict(selected=[self.pick, self.place])
        args.update(kwargs)
        return plan(self.observation, dict(CONFIG, grasp_mode="side"), chain(), LIMITS, np.zeros(8),
                    side_ready(), GripperCurve(), **args)

    def test_level_fingers_at_half_height_pushed_in_from_the_robot_side(self):
        planned = self.make()
        self.assertEqual(planned["grasp_mode"], "side")
        self.assertAlmostEqual(planned["object_width_mm"], 65, delta=5)
        self.assertAlmostEqual(planned["grasp_height_mm"], 75, delta=4)
        approach = np.array(planned["approach_axis"])
        self.assertGreater(approach[0], math.cos(math.radians(45)))  # away from the robot
        arm = chain()
        segments = planned["segments"]
        self.assertEqual(list(segments), ["to_ready", "to_pick", "pick_descend", "pick_lift", "move_to_place",
                                          "place_descend", "place_lift", "return_ready"])
        for segment in segments.values():
            for point in segment["waypoints"]:
                for name, value in zip(RIGHT_ARM_JOINTS, point):
                    low, high = LIMITS[name]
                    self.assertTrue(low <= value <= high, name)
        grasp = arm.fk(segments["pick_descend"]["waypoints"][-1])
        np.testing.assert_allclose(grasp[:3, 3] * 1000, planned["pick_mm"], atol=1.0)
        np.testing.assert_allclose(grasp[:3, 2], -approach, atol=0.01)  # fingers level, pointing forward
        # Tips at (within depth noise) or just past the bottle's centre, never past its far face.
        reach = (grasp[:3, 3] - np.array([*BOTTLE["centre"], SIDE_TABLE_Z])) @ approach
        self.assertTrue(-0.004 <= reach < 0.0325 - 0.004, reach)
        # The push in is level at grasp height; the hand starts it outside the bottle.
        start = arm.fk(segments["pick_descend"]["waypoints"][0])[:3, 3]
        front = (start - np.array([*BOTTLE["centre"], SIDE_TABLE_Z])) @ approach
        self.assertLess(front, -0.0325)
        # After releasing, the hand backs out before rising.
        place_lift = [arm.fk(q)[:3, 3] for q in segments["place_lift"]["waypoints"]]
        released = arm.fk(segments["place_descend"]["waypoints"][-1])[:3, 3]
        self.assertAlmostEqual(place_lift[0][2], released[2], delta=0.003)
        self.assertLess((place_lift[-1] - released) @ approach, -0.05)
        np.testing.assert_allclose(planned["place_mm"][:2] - (np.array(SIDE_PLACE) * 1000),
                                   (approach[:2] * (reach * 1000)), atol=6)

    def place_on(self, size):
        """Plan with the target on the top of a box of ``size`` standing at SIDE_PLACE."""
        box = {"centre": SIDE_PLACE, "size": size, "yaw": 0.0}
        self.observation = side_observation((BOTTLE, box))
        self.place = normalized(self.camera, [*SIDE_PLACE, SIDE_TABLE_Z + size[2]])
        return self.make(**self.HAND)

    def test_target_on_a_level_box_top_places_on_it(self):
        planned = self.place_on((0.10, 0.10, 0.058))
        self.assertAlmostEqual(planned["scene"]["place_height_m"], 0.058, delta=0.004)
        self.assertAlmostEqual(planned["place_mm"][2] - planned["pick_mm"][2],
                               58 + CONFIG["place_release_height_mm"], delta=5)
        released = chain().fk(planned["segments"]["place_descend"]["waypoints"][-1])[:3, 3]
        np.testing.assert_allclose(released * 1000, planned["place_mm"], atol=1.0)

    def test_box_top_too_small_or_too_high_is_rejected(self):
        with self.assertRaisesRegex(TransferRejected, "without a level top large enough"):
            self.place_on((0.045, 0.045, 0.058))
        with self.assertRaisesRegex(TransferRejected, "approach_height_mm less 20 mm"):
            self.place_on((0.10, 0.10, 0.095))

    def test_too_short_object_needs_a_top_grasp(self):
        self.observation = side_observation((dict(BOTTLE, size=(0.065, 0.065, 0.024)),))
        self.pick = normalized(self.camera, [*BOTTLE["centre"], SIDE_TABLE_Z + 0.024])
        with self.assertRaisesRegex(TransferRejected, "side grasp needs at least 28 mm"):
            self.make()

    def test_object_in_front_blocks_the_push_and_one_behind_does_not(self):
        cup = {"centre": (0.48, -0.20), "size": (0.04, 0.04, 0.09), "yaw": 0.0}
        self.observation = side_observation((BOTTLE, cup))
        with self.assertRaisesRegex(TransferRejected, "would hit something 9\\d mm high in front of the object"):
            self.make()
        behind = dict(cup, centre=(0.70, -0.22))
        self.observation = side_observation((BOTTLE, behind))
        self.assertEqual(self.make()["grasp_mode"], "side")

    def scene(self):
        return estimate_object(decode_side_depth(self.observation), K, self.camera,
                               [round((self.pick[0] + 1) * WIDTH / 2), round((self.pick[1] + 1) * HEIGHT / 2)])

    def wrist_clearance(self, planned, box):
        """Smallest gap between the arm at the grasp and a box's top, from the box geometry itself."""
        x, y = np.meshgrid(np.linspace(-.5, .5, 41) * box["size"][0], np.linspace(-.5, .5, 41) * box["size"][1])
        top = np.column_stack((x.ravel() + box["centre"][0], y.ravel() + box["centre"][1],
                               np.full(x.size, SIDE_TABLE_Z + box["size"][2])))
        arm = chain()
        cylinders = arm_cylinders(arm, planned["segments"]["pick_descend"]["waypoints"][-1], self.HAND["finger_length_m"])
        return next(gap / 1000 for gap in range(0, 200) if in_cylinders(top, cylinders, gap / 1000).any())

    def test_box_under_the_wrist_changes_the_approach_and_not_just_the_fingers(self):
        # Low enough to pass under level fingers, where the wrist hangs on the way in.
        before = self.make(**self.HAND)
        arm = chain()
        wrist = arm.frames(before["segments"]["pick_descend"]["waypoints"][-1])[2][6]
        box = {"centre": tuple(wrist[:2]), "size": (0.05, 0.05, 0.055), "yaw": 0.0}
        self.assertLess(self.wrist_clearance(before, box), ARM_CLEARANCE_M)
        self.observation = side_observation((BOTTLE, box))
        planned = self.make(**self.HAND)
        self.assertGreaterEqual(self.wrist_clearance(planned, box), ARM_CLEARANCE_M - 0.003)

    def test_fingers_slant_down_when_no_level_approach_is_clear(self):
        wall = {"centre": (0.44, -0.20), "size": (0.05, 0.50, 0.055), "yaw": 0.0}
        self.observation = side_observation((BOTTLE, wall))
        planned = self.make(**self.HAND)
        self.assertGreater(planned["approach_pitch_deg"], 0)
        approach = np.array(planned["approach_axis"])
        self.assertAlmostEqual(math.degrees(math.asin(-approach[2])), planned["approach_pitch_deg"], delta=1.0)
        grasp = chain().fk(planned["segments"]["pick_descend"]["waypoints"][-1])
        np.testing.assert_allclose(grasp[:3, 2], -approach, atol=0.01)
        np.testing.assert_allclose(grasp[:3, 3] * 1000, planned["pick_mm"], atol=1.0)
        self.assertGreaterEqual(self.wrist_clearance(planned, wall), ARM_CLEARANCE_M - 0.003)

    def test_arm_check_reports_the_obstacle_and_ignores_the_arm_in_the_photograph(self):
        arm = chain()
        q = self.make(**self.HAND)["segments"]["pick_descend"]["waypoints"][-1]
        scene = self.scene()
        around = surroundings(scene, [])
        check_arm_clear(arm, [q], around, self.HAND["finger_length_m"])
        wrist = arm.frames(q)[2][6]
        blob = wrist + np.random.default_rng(0).uniform(-0.02, 0.02, (400, 3))
        seen = dict(scene, points=np.vstack((scene["points"], blob)),
                    heights=np.concatenate((scene["heights"], blob[:, 2] - SIDE_TABLE_Z)),
                    object_mask=np.concatenate((scene["object_mask"], np.zeros(400, dtype=bool)))
                    if scene["object_mask"].dtype == bool else scene["object_mask"])
        with self.assertRaises(ArmBlocked) as raised:
            check_arm_clear(arm, [q], surroundings(seen, []), self.HAND["finger_length_m"])
        self.assertAlmostEqual(raised.exception.height_m, blob[:, 2].max() - SIDE_TABLE_Z, delta=0.01)
        own = arm_cylinders(arm, q, self.HAND["finger_length_m"])
        check_arm_clear(arm, [q], surroundings(seen, own), self.HAND["finger_length_m"])

    def test_held_object_must_clear_what_it_is_carried_over(self):
        arm, scene = chain(), self.scene()
        planned = self.make(**self.HAND)
        across = planned["segments"]["move_to_place"]["waypoints"]
        around = surroundings(scene, [])
        # A bottle hanging 0.16 m below the tool: its foot would sweep through the table.
        check_arm_clear(arm, across, around, self.HAND["finger_length_m"])
        turn = arm.fk(across[0])[:3, :3].T
        with self.assertRaises(ArmBlocked):
            check_arm_clear(arm, across, around, self.HAND["finger_length_m"],
                            held={"bottom": turn @ [0, 0, -0.18], "top": turn @ [0, 0, 0.05], "radius": 0.03})

    def test_bottle_depth_split_into_patches_is_not_its_own_obstacle(self):
        # A clear bottle: no depth between the label and the base.
        self.observation = side_observation((BOTTLE,))
        depth = decode_side_depth(self.observation).copy()
        points = deproject_all(depth, self.camera)
        heights = points[..., 2] - SIDE_TABLE_Z
        depth[(heights > 0.055) & (heights < 0.085)] = 0
        self.observation["depth_zlib"] = zlib.compress(depth.tobytes())
        scene = estimate_object(depth, K, self.camera,
                                [round((self.pick[0] + 1) * WIDTH / 2), round((self.pick[1] + 1) * HEIGHT / 2)])
        self.assertLess(scene["heights"][scene["object_mask"]].min(), 0.05)
        self.assertEqual(self.make()["grasp_mode"], "side")

    def clear_bottle(self, seen_z=None, others=()):
        """Only label and cap return depth; the clear part reads nothing or the plane at ``seen_z``."""
        label = {"centre": BOTTLE["centre"], "size": (0.060, 0.060, 0.080), "yaw": 0.0}
        cap = {"centre": BOTTLE["centre"], "size": (0.028, 0.028, 0.176), "yaw": 0.0}
        self.observation = side_observation((label, cap, *others))
        depth = decode_side_depth(self.observation).copy()
        points = deproject_all(depth, self.camera)
        heights = points[..., 2] - SIDE_TABLE_Z
        on_bottle = np.abs(points[..., :2] - BOTTLE["centre"]).max(axis=-1) < 0.032
        clear = on_bottle & (heights > 0.070) & (heights < 0.165)
        if seen_z is None:
            depth[clear] = 0
        else:
            v, u = np.nonzero(clear)
            rays = np.stack(((u - K[0, 2]) / K[0, 0], (v - K[1, 2]) / K[1, 1], np.ones(len(u))), -1)
            down = (rays @ self.camera[:3, :3].T)[:, 2]
            depth[clear] = np.round((seen_z - self.camera[2, 3]) / down * 1000)
        self.observation["depth_zlib"] = zlib.compress(depth.tobytes())

        def middle(region):
            rows, columns = np.nonzero(region)
            index = np.argmin(np.hypot(rows - rows.mean(), columns - columns.mean()))
            return int(columns[index]), int(rows[index])

        # VOP selects the middle of the whole bottle: just above the label.
        x, y = middle(clear & (heights > 0.085) & (heights < 0.095))
        self.assertTrue(clear[y - 3:y + 4, x - 3:x + 4].all())
        return depth, (x, y), middle(on_bottle & (heights > 0.03) & (heights < 0.05))

    def test_round_object_is_centred_from_its_near_side(self):
        for centre in ((0.58, -0.22), (0.62, 0.02), (0.55, -0.05)):
            with self.subTest(centre=centre):
                can = {"centre": centre, "radius": 0.030, "height": 0.150}
                x, y = normalized(self.camera, [*centre, SIDE_TABLE_Z + 0.15])
                scene = estimate_object(render(self.camera, (can,), SIDE_TABLE_Z), K, self.camera,
                                        [round((x + 1) * WIDTH / 2), round((y + 1) * HEIGHT / 2)])
                self.assertTrue(scene["round"])
                np.testing.assert_allclose(scene["centre"][:2], centre, atol=0.005)

    def test_box_is_never_taken_for_round(self):
        # 30 x 60 mm turned 54 and 108 deg passed for round while a nearer corner was allowed.
        for size in ((0.065, 0.065, 0.150), (0.030, 0.060, 0.120)):
            for yaw in (0, 27, 45, 54, 108):
                with self.subTest(size=size, yaw=yaw):
                    box = {"centre": BOTTLE["centre"], "size": size, "yaw": math.radians(yaw)}
                    x, y = normalized(self.camera, [*BOTTLE["centre"], SIDE_TABLE_Z + size[2]])
                    scene = estimate_object(render(self.camera, (box,), SIDE_TABLE_Z), K, self.camera,
                                            [round((x + 1) * WIDTH / 2), round((y + 1) * HEIGHT / 2)])
                    self.assertFalse(scene["round"])

    def test_quicker_way_up_wins_whichever_is_tried_first(self):
        # The fingers are alike, so either way up grips the same; one of them would turn the wrist half round.
        import pick_place.transfer as transfer
        upright = transfer.side_rotation
        for turn_over in (1, -1):
            with self.subTest(turn_over=turn_over), mock.patch.object(
                    transfer, "side_rotation",
                    side_effect=lambda direction, closing, sign=turn_over: upright(direction, sign * closing)):
                planned = self.make()
                for segment in planned["segments"].values():
                    self.assertLess(abs(segment["waypoints"][-1][5] - side_ready()[5]), math.radians(90))

    def test_cap_floating_over_the_label_belongs_to_the_bottle(self):
        depth, _, label_pixel = self.clear_bottle()
        scene = estimate_object(depth, K, self.camera, label_pixel)
        self.assertAlmostEqual(scene["height_m"], 0.176, delta=0.005)
        self.pick = [(label_pixel[0] - WIDTH / 2) / (WIDTH / 2), (label_pixel[1] - HEIGHT / 2) / (HEIGHT / 2)]
        self.assertEqual(self.make()["grasp_mode"], "side")

    def test_point_on_the_clear_part_selects_the_visible_part(self):
        # No depth at all, and the floor seen through the bottle (118 mm below the table on 2026-12-23).
        for seen_z in (None, SIDE_TABLE_Z - 0.118):
            with self.subTest(seen_z=seen_z):
                depth, clear_pixel, _ = self.clear_bottle(seen_z)
                scene = estimate_object(depth, K, self.camera, clear_pixel)
                self.assertAlmostEqual(scene["height_m"], 0.176, delta=0.005)
                np.testing.assert_allclose(scene["centre"][:2], BOTTLE["centre"], atol=0.012)
        # Reading as the table itself, it may be the table that was selected.
        depth, clear_pixel, _ = self.clear_bottle(SIDE_TABLE_Z)
        with self.assertRaises(SceneError):
            estimate_object(depth, K, self.camera, clear_pixel)

    def test_taller_neighbour_does_not_join_the_bottle(self):
        x, y = BOTTLE["centre"]
        cup = {"centre": (x, y + 0.060), "size": (0.030, 0.030, 0.120), "yaw": 0.0}  # 15 mm beside the label
        depth, _, label_pixel = self.clear_bottle(others=(cup,))
        scene = estimate_object(depth, K, self.camera, label_pixel)
        self.assertLess(scene["points"][scene["object_mask"]][:, 1].max(), y + 0.036)

    def test_long_box_is_gripped_across_its_narrow_side(self):
        # 70 x 40 mm box turned -5 deg, 50 mm fingers: several approaches fit; straight from the shoulder
        # would close across about 50 mm, so the hand turns to approach along its length instead.
        box = {"centre": BOTTLE["centre"], "size": (0.070, 0.040, 0.150), "yaw": math.radians(-5)}
        self.observation = side_observation((box,))
        self.pick = normalized(self.camera, [*BOTTLE["centre"], SIDE_TABLE_Z + 0.15])
        self.place = normalized(self.camera, [0.62, -0.36, SIDE_TABLE_Z])
        planned = self.make(finger_length_m=0.05)
        self.assertAlmostEqual(planned["object_width_mm"], 40, delta=5)
        long_axis = np.array([math.cos(box["yaw"]), math.sin(box["yaw"]), 0])
        self.assertGreater(abs(np.array(planned["approach_axis"]) @ long_axis), math.cos(math.radians(5)))

    def test_joint_move_that_dips_to_the_table_is_rejected(self):
        scene = estimate_object(decode_side_depth(self.observation), K, self.camera,
                                [round((self.pick[0] + 1) * WIDTH / 2), round((self.pick[1] + 1) * HEIGHT / 2)])
        arm = chain()
        low = np.eye(4)
        low[:3, :3] = side_rotation([1, 0, 0], [0, 1, 0])
        low[:3, 3] = [0.55, -0.20, SIDE_TABLE_Z + 0.01]
        dipped = arm.solve(low, side_ready(), LIMITS)
        check_clear_joint_move(arm, side_ready(), side_ready(), scene)
        with self.assertRaisesRegex(IKError, "fingertips"):
            check_clear_joint_move(arm, side_ready(), dipped, scene)


def deproject_all(depth, camera):
    v, u = np.mgrid[0:HEIGHT, 0:WIDTH]
    z = depth / 1000
    local = np.stack(((u - K[0, 2]) / K[0, 0] * z, (v - K[1, 2]) / K[1, 1] * z, z), -1)
    return local @ camera[:3, :3].T + camera[:3, 3]


def decode_side_depth(observation_):
    return np.frombuffer(zlib.decompress(observation_["depth_zlib"]), "<u2").reshape(HEIGHT, WIDTH)


class PlanTests(unittest.TestCase):
    def setUp(self):
        self.observation = observation()
        self.camera = camera_pose()
        self.pick = normalized(self.camera, [*BOX["centre"], TABLE_Z + 0.06])
        self.place = normalized(self.camera, [0.40, -0.05, TABLE_Z])

    def make(self, **kwargs):
        args = dict(selected=[self.pick, self.place])
        args.update(kwargs)
        return plan(self.observation, dict(CONFIG), chain(), LIMITS, np.zeros(8), ready(), GripperCurve(), **args)

    def test_grab_to_plan_widths_heights_and_segments(self):
        planned = self.make()
        self.assertAlmostEqual(planned["object_width_mm"], 40, delta=4)
        self.assertAlmostEqual(planned["open_width_mm"], planned["object_width_mm"] + 15, delta=0.01)
        self.assertAlmostEqual(planned["close_width_mm"], planned["object_width_mm"] - 5, delta=0.01)
        curve = GripperCurve()
        self.assertAlmostEqual(curve.width(planned["close_position"]), planned["close_width_mm"], delta=0.01)
        # Fingertips 25 mm under the 60 mm top: 35 mm above the table.
        self.assertAlmostEqual(planned["pick_mm"][2], (TABLE_Z + 0.035) * 1000, delta=4)
        self.assertAlmostEqual(planned["place_mm"][2], (TABLE_Z + 0.045) * 1000, delta=4)
        np.testing.assert_allclose(planned["place_mm"][:2], [400, -50], atol=5)
        arm = chain()
        segments = planned["segments"]
        self.assertEqual(list(segments), ["to_ready", "to_pick", "pick_descend", "pick_lift", "move_to_place",
                                          "place_descend", "place_lift", "return_ready"])
        for segment in segments.values():
            times = segment["times"]
            self.assertTrue(all(b > a for a, b in zip([0] + times, times)))
            for point in segment["waypoints"]:
                for name, value in zip(RIGHT_ARM_JOINTS, point):
                    low, high = LIMITS[name]
                    self.assertTrue(low <= value <= high, name)
        bottom = arm.fk(segments["pick_descend"]["waypoints"][-1])
        np.testing.assert_allclose(bottom[:3, 3] * 1000, planned["pick_mm"], atol=1.0)
        self.assertGreater(bottom[2, 2], math.cos(math.radians(1)))  # tool Z up = fingers down

    def test_grab_by_moves_along_photo_directions(self):
        planned = self.make(selected=[self.pick], displacement_mm=[0, -60])
        # Photo up = away from the robot (+X in body_link).
        self.assertAlmostEqual(planned["place_mm"][0] - planned["pick_mm"][0], 60, delta=3)
        self.assertAlmostEqual(planned["place_mm"][1] - planned["pick_mm"][1], 0, delta=3)

    def test_rotation_turns_the_place_closing_axis_clockwise(self):
        planned = self.make(rotation_deg=45)
        pick, place = np.array(planned["closing_axis"]), np.array(planned["place_closing_axis"])
        self.assertAlmostEqual(math.degrees(math.atan2(np.cross(pick, place)[2], pick @ place)), -45, delta=0.5)

    def test_unreachable_and_occupied_requests_are_rejected_before_motion(self):
        far = normalized(self.camera, [0.95, -0.2, TABLE_Z])
        with self.assertRaises(TransferRejected):
            self.make(selected=[self.pick, far])
        other = {"centre": (0.40, -0.05), "size": (0.05, 0.05, 0.04), "yaw": 0.0}
        self.observation = observation(boxes=(BOX, other))
        with self.assertRaises(TransferRejected):
            self.make()
        wide = {"centre": BOX["centre"], "size": (0.12, 0.10, 0.05), "yaw": 0.0}
        self.observation = observation(boxes=(wide,))
        with self.assertRaises(TransferRejected):
            self.make()

    def test_neighbour_in_a_finger_path_is_rejected_and_one_off_the_end_is_not(self):
        self.observation = observation(boxes=(BOX, beside(-44)))
        with self.assertRaisesRegex(TransferRejected, "fingers would hit something 5\\d mm high"):
            self.make()
        self.observation = observation(boxes=(BOX, beside(0, -60)))
        self.assertAlmostEqual(self.make()["object_width_mm"], 40, delta=4)

    def test_fingers_opening_at_the_placement_are_checked(self):
        # A 50 x 40 mm box leaves a 40 mm placement radius; the fingers opening to 55 mm reach 46 mm.
        # An 8 mm pole 41..49 mm out along the closing axis is outside the area check but under a finger.
        square = dict(BOX, size=(0.050, 0.040, 0.060))
        pole = {"centre": tuple(np.array([0.40, -0.05]) + NARROW_AXIS * 0.045), "size": (0.008, 0.008, 0.08),
                "yaw": BOX["yaw"]}
        self.observation = observation(boxes=(square, pole))
        self.assertAlmostEqual(self.make(fingers_m=(0.001, 0.001))["object_width_mm"], 40, delta=4)
        with self.assertRaisesRegex(TransferRejected, "fingers would hit something 80 mm high at the placement"):
            self.make()

    def test_base_or_lift_motion_voids_the_photograph(self):
        check_unchanged(self.observation, 0.6005, {"frame_id": "odom", "x": 0.002, "y": 0, "yaw": 0})
        with self.assertRaises(TransferRejected):
            check_unchanged(self.observation, 0.61, {"frame_id": "odom", "x": 0, "y": 0, "yaw": 0})
        with self.assertRaises(TransferRejected):
            check_unchanged(self.observation, 0.6, {"frame_id": "odom", "x": 0.05, "y": 0, "yaw": 0})
        with self.assertRaises(TransferRejected):
            check_unchanged(self.observation, 0.6, None)
        with self.assertRaises(TransferRejected):
            check_unchanged(self.observation, None, {"frame_id": "odom", "x": 0, "y": 0, "yaw": 0})

    def test_a_photograph_without_body_references_is_never_used(self):
        here = {"frame_id": "odom", "x": 0.0, "y": 0.0, "yaw": 0.0}
        for key in ("lift_position_m", "odom_pose"):
            self.observation["metadata"][key], saved = None, self.observation["metadata"][key]
            with self.assertRaisesRegex(TransferRejected, "no lift or base odometry reference"):
                check_unchanged(self.observation, 0.6, here)
            self.observation["metadata"][key] = saved
        require_body_state(0.6, here)
        with self.assertRaisesRegex(BodyStateUnavailable, "lift and base odometry"):
            require_body_state(None, None)


class FakeDevice:
    """The PantherDevice surface used by the card."""

    def __init__(self, stop_width_mm=40.0, holding=(BOX["centre"], TABLE_Z + 0.06)):
        self.topics = {"camera_color": {"topic": RGB_TOPIC}, "camera_depth": {"topic": DEPTH_TOPIC}}
        self.joints = dict(zip(RIGHT_ARM_JOINTS, [-1.12, 0.0, 0.05, 0.0, 0.0, 0.0, 0.0, 0.0]))
        self.joints.update(joint_head0=0.3, joint_head1=0.0)
        self.calls = []
        self.claimed = None
        self.gripper_position = 0.0
        self.stop_position = GripperCurve().position(stop_width_mm) if stop_width_mm else None
        self.soft_position = None  # where a soft object starts to push back without stopping the fingers
        self.trajectory_gate = None
        self.lagging_reads = 0
        self.release_error = None
        self.feedback_lost_after = None  # gripper feedback goes stale after this many gripper commands
        self.lift_fresh = True
        self.lift_position = 0.6
        self.odom = {"frame_id": "odom", "x": 0.0, "y": 0.0, "yaw": 0.0}
        self.holding = holding  # object centre on the table and the height under which the fingers reach it

    def schema_joint_limits_deg(self):
        return {name: (math.degrees(lo), math.degrees(hi)) for name, (lo, hi) in LIMITS.items()}

    def live_robot_description(self):
        return URDF

    def arm_limits(self, side):
        return {name: LIMITS[name] for name in RIGHT_ARM_JOINTS}

    def joint_positions(self, max_age_s=0.5):
        return {**self.joints, "joint_ra0": self.joints["joint_ra0"] + self.joint_lag()}

    def lifting_state(self):
        return {"fresh": self.lift_fresh, "position": [self.lift_position]}

    def odom_pose(self):
        return None if self.odom is None else dict(self.odom)

    def camera_info(self, kind):
        return {"K": K.ravel().tolist(), "width": WIDTH, "height": HEIGHT,
                "vendor": {"registration": "registered_rectified", "frame_id": "camera_color_optical_frame"}}

    def camera_transform(self, parent, frame_id, stamp, wait_s=0.0):
        self.calls.append(("camera_transform", parent, frame_id))
        assert wait_s > 0  # head TF lags the image on the robot
        return camera_pose(), "tf"

    def claim_arm(self, side, owner):
        assert self.claimed is None
        self.claimed = {"side": side, "owner": owner}
        self.calls.append(("claim", side))
        return self.claimed

    def release_arm(self, claim):
        assert claim is self.claimed
        self.claimed = None
        self.calls.append(("release",))
        if self.release_error is not None:
            raise RuntimeError(self.release_error)

    def joint_lag(self):
        """Joint readings trail the finished trajectory for ``lagging_reads`` reads."""
        if self.lagging_reads:
            self.lagging_reads -= 1
            return math.radians(2)
        return 0.0

    def follow_arm_trajectory(self, claim, waypoints, times, cancel):
        assert claim is self.claimed
        if self.trajectory_gate is not None:
            self.trajectory_gate(cancel)
        if cancel.is_set():
            raise RuntimeError("arm motion cancelled")
        self.calls.append(("arm", len(waypoints)))
        self.joints.update(zip(RIGHT_ARM_JOINTS, waypoints[-1]))
        return {"error_code": 0}

    def gripper(self, args):
        assert args["action"] == "set" and args["side"] == "right"
        position = args["position"]
        if self.stop_position is not None and position > self.stop_position and self.holding_zone():
            position = self.stop_position
        self.gripper_position = position
        self.calls.append(("gripper", round(args["position"], 3)))
        return {"state": "commanded"}

    def holding_zone(self):
        tip = chain().fk([self.joints[name] for name in RIGHT_ARM_JOINTS])[:3, 3]
        centre, top = self.holding
        return np.linalg.norm(tip[:2] - centre) < 0.02 and tip[2] < top

    def gripper_state(self):
        sent = sum(1 for call in self.calls if call[0] == "gripper")
        if self.feedback_lost_after is not None and sent > self.feedback_lost_after:
            return {"right": {"fresh": False, "data": {"position": [self.gripper_position]}}}
        effort = 0.03
        if self.soft_position is not None and self.holding_zone():
            effort = max(effort, 4 * (self.gripper_position - self.soft_position))
        return {"right": {"fresh": True, "data": {"position": [self.gripper_position], "effort": [effort]}}}


class FakeInputs:
    def __init__(self, photo):
        self.photo = photo

    def topics(self):
        return [{"format": "image/depth-zlib", "desc": "深度图像"}, {"format": "image/jpeg", "desc": "RGB 图像"},
                {"format": "data/json", "desc": "VOP 物品列表"}]

    def start(self, args=None, cancel=None):
        return self.info()

    def stop(self):
        pass

    def info(self):
        return {"state": "running", "fresh": True, "error": None, "missing": []}

    def identity(self):
        return {"topics": [RGB_TOPIC, DEPTH_TOPIC, RGB_TOPIC + "/objects"], "session_id": "s"}

    def snapshot(self, after, cancel, check, deadline=None, diagnostics=None):
        assert check() is not None
        if self.photo is None:
            raise ObservationTimeout("No stationary RGB-D frame with a matching VOP result arrived in time",
                                     diagnostics)
        return dict(self.photo)


class PluginTests(unittest.TestCase):
    def setUp(self):
        self.device = FakeDevice()
        camera = camera_pose()
        self.pick = normalized(camera, [*BOX["centre"], TABLE_Z + 0.06])
        self.place = normalized(camera, [0.40, -0.05, TABLE_Z])
        depth = render(camera)
        photo = {"jpeg": b"\xff\xd8jpeg", "depth_zlib": zlib.compress(depth.tobytes()),
                 "captured_at": time.time(), "depth_captured_at": time.time(), "rgb_stamp_ns": 1, "rgb_header_stamp_ns": 1,
                 "depth_stamp_ns": 1, "frame_id": "camera_color_optical_frame", "width": WIDTH, "height": HEIGHT,
                 "intrinsics": {"K": K.ravel().tolist(), "model": "pinhole", "D": [0.0] * 5},
                 "depth_scale_m": 0.001, "objects": [{"name": "box", "position": self.pick, "confidence": 0.9}],
                 "objects_timestamp": time.time(), "synchronization": {"mode": "stationary_window"},
                 "input_identity": FakeInputs(None).identity()}
        self.completions = []
        self.done = threading.Event()

        def notify(action_id, status, result, tool):
            self.completions.append((action_id, status, result, tool))
            self.done.set()

        self.plugin = as_runtime(PickPlacePlugin(self.device, {"side": "right"}, notify, inputs=FakeInputs(photo)))
        ready_text = ",".join(f"{math.degrees(v):.3f}" for v in ready())
        # This scene is a low box in reach from above; SidePluginTests covers the default side grasp.
        self.assertTrue(self.plugin.dispatch("config", {"ready_joints_deg": ready_text,
                                                        "grasp_mode": "top"})["ok"])

    def wait(self):
        self.assertTrue(self.done.wait(60), "no ACP completion")
        self.done.clear()
        return self.completions[-1]

    def observe(self):
        reply = self.plugin.dispatch("observe", {"confirm_motion": True})
        self.assertEqual(reply["state"], "running")
        _, status, result, tool = self.wait()
        self.assertEqual((status, tool), ("completed", "vision_pick_and_drop"))
        return result

    def test_schema_matches_the_rm75_contract(self):
        definition = self.plugin.get_tools()[0]
        schema = definition["inputSchema"]
        self.assertEqual(definition["name"], "vision_pick_and_drop")
        self.assertEqual(definition["type"], "actuator")
        self.assertEqual(schema["properties"]["action"]["enum"], ["observe", "grab_to", "grab_by", "pick", "place", "cancel"])
        self.assertEqual(schema["x-completion"], {"actions": ["observe", "grab_to", "grab_by", "pick", "place"]})
        self.assertEqual(schema["x-resource"], ["arm_r", "hand_r"])
        self.assertTrue(schema["x-is-dangerous"])
        self.assertEqual(len(definition["topic_in"]), 3)
        self.assertIn("ready_joints_deg", definition["configSchema"]["properties"])

    def test_completion_waits_for_the_reply_that_carries_the_action_id(self):
        # Bypass as_runtime: nothing has told the card that the reply went out yet.
        reply = PickPlacePlugin.dispatch(self.plugin, "observe", {"confirm_motion": True})
        self.assertEqual(vendor_runtime.marked_strings(reply), [reply["action_id"]])
        self.assertFalse(self.done.wait(0.5), "completion posted before the reply was sent")
        self.plugin.response_sent(reply["action_id"])
        action_id, status, _, _ = self.wait()
        self.assertEqual((action_id, status), (reply["action_id"], "completed"))
        self.assertEqual(self.plugin._responses, {})

    def test_motion_requires_confirmation_observation_and_ready_pose(self):
        self.assertEqual(self.plugin.dispatch("observe", {})["code"], "CONFIRMATION_REQUIRED")
        reply = self.plugin.dispatch("grab_to", {"start_point_x": 0, "start_point_y": 0, "target_point_x": 0,
                                                 "target_point_y": 0, "confirm_motion": True})
        self.assertEqual(reply["code"], "OBSERVATION_REQUIRED")
        self.observe()
        self.plugin.dispatch("config", {"ready_joints_deg": ""})
        self.observe()
        reply = self.plugin.dispatch("grab_by", {"start_point_x": 0, "start_point_y": 0, "delta_x": 10,
                                                 "delta_y": 0, "confirm_motion": True})
        self.assertEqual(reply["code"], "CONFIG_REQUIRED")
        self.assertEqual(self.device.calls.count(("claim", "right")), 0)

    def test_config_validation(self):
        bad = self.plugin.dispatch("config", {"ready_joints_deg": "0,0,0"})
        self.assertEqual(bad["code"], "INVALID_CONFIG")
        bad = self.plugin.dispatch("config", {"ready_joints_deg": "0,0,0,0,0,0,0,170"})
        self.assertEqual(bad["code"], "INVALID_CONFIG")
        self.assertEqual(self.plugin.dispatch("config", {"squeeze_mm": 40})["code"], "INVALID_CONFIG")
        self.assertEqual(self.plugin.dispatch("config", {"squeeze_mm": 0})["code"], "INVALID_CONFIG")
        self.assertEqual(self.plugin.dispatch("config", {"unknown": 1})["code"], "INVALID_CONFIG")
        self.assertEqual(self.plugin.dispatch("config", {"grasp_mode": "front"})["code"], "INVALID_CONFIG")
        fresh = PickPlacePlugin(self.device, {}, lambda *a: None, inputs=FakeInputs(None))
        self.assertEqual(fresh._config["grasp_mode"], "side")
        prop = fresh.get_tools()[0]["configSchema"]["properties"]["grasp_mode"]
        self.assertEqual((prop["enum"], prop["default"]), (["side", "top"], "side"))
        top = PickPlacePlugin(self.device, {"grasp_mode": "top"}, lambda *a: None, inputs=FakeInputs(None))
        self.assertEqual(top._config["grasp_mode"], "top")
        with self.assertRaises(ValueError):
            PickPlacePlugin(self.device, {"finger_length_mm": 0}, lambda *a: None, inputs=FakeInputs(None))
        with self.assertRaises(ValueError):
            PickPlacePlugin(self.device, {"finger_width_mm": 0}, lambda *a: None, inputs=FakeInputs(None))

    def test_shipped_configuration_is_on_listed_and_runs_as_it_did_on_the_robot(self):
        import yaml
        config = yaml.safe_load((ROOT / "config.yaml").read_text())["plugins"]["vision_pick_and_drop"]
        self.assertIs(config["enabled"], True)
        cards = yaml.safe_load((ROOT / "driver.yaml").read_text())["cards"]
        self.assertIn({"name": "vision_pick_and_drop", "type": "actuator"}, cards)
        shipped = PickPlacePlugin(self.device, config, lambda *a: None, inputs=FakeInputs(None))._config
        self.assertEqual((shipped["joint_speed_deg_s"], shipped["linear_speed_mm_s"], shipped["squeeze_mm"],
                          shipped["open_margin_mm"], shipped["grasp_mode"]), (5, 15, 5, 35, "side"))
        # Eight zeros or an empty pose would move the arm away from the measured ready pose.
        self.assertEqual([float(v) for v in shipped["ready_joints_deg"].split(",")],
                         [-27.8, -1.6, -11.7, 15.4, -95.3, -11.7, 0, -1.9])
        self.assertEqual(shipped["observation_joints_deg"], "")

    def test_observe_does_not_move_without_observation_pose(self):
        result = self.observe()
        self.assertTrue(result["ok"])
        self.assertEqual(result["count"], 1)
        self.assertEqual(result["camera_pose_source"], "tf")
        self.assertFalse(result["observation_required"])
        self.assertNotIn(("claim", "right"), self.device.calls)
        self.assertIn(("camera_transform", "body_link", "camera_color_optical_frame"), self.device.calls)

    def test_observe_times_out_with_what_kept_it_waiting(self):
        self.plugin._inputs = FakeInputs(None)
        jitter = iter([0.0, 0.01, 0.0])

        def joints(max_age_s=0.5):
            values = dict(self.device.joints)
            values["joint_head1"] += next(jitter, 0.0)  # 0.57 deg: above the 0.2 deg still limit
            return values

        self.device.joint_positions = joints
        reply = self.plugin.dispatch("observe", {"confirm_motion": True})
        self.assertEqual(reply["state"], "running")
        _, status, result, _ = self.wait()
        self.assertEqual(status, "error")
        self.assertEqual(result["code"], "OBSERVATION_TIMEOUT")
        self.assertTrue(result["observation_required"])
        diagnostics = result["diagnostics"]
        self.assertEqual(diagnostics["window_restarts"]["robot_moved"], 1)
        self.assertEqual(diagnostics["largest_motion"]["joint_head1"], {"change": 0.573, "unit": "deg"})
        self.assertIsNone(self.plugin._observation)

    def test_observe_timeout_is_configurable_within_bounds(self):
        self.assertEqual(self.plugin.dispatch("config", {"observe_timeout_s": 30})["observe_timeout_s"], 30.0)
        self.assertEqual(self.plugin.dispatch("config", {"observe_timeout_s": 2})["code"], "INVALID_CONFIG")

    def test_grab_to_runs_the_full_sequence_with_bounded_squeeze(self):
        self.observe()
        reply = self.plugin.dispatch("grab_to", {"start_point_x": self.pick[0], "start_point_y": self.pick[1],
                                                 "target_point_x": self.place[0], "target_point_y": self.place[1],
                                                 "confirm_motion": True})
        self.assertEqual(reply["state"], "running")
        _, status, result, _ = self.wait()
        self.assertEqual(status, "completed", result)
        self.assertTrue(result["ok"])
        self.assertTrue(result["transfer_completed"] and result["release_completed"])
        self.assertFalse(result["holding_object_possible"])
        self.assertTrue(result["grasp"]["detected"])
        self.assertTrue(result["observation_required"])
        kinds = [call[0] for call in self.device.calls if call[0] in ("claim", "arm", "gripper", "release")]
        # The hand is raised before the gripper opens, and the claim is released.
        self.assertEqual(kinds[:4], ["claim", "arm", "gripper", "arm"])
        self.assertEqual(kinds[-1], "release")
        grips = [call[1] for call in self.device.calls if call[0] == "gripper"]
        curve = GripperCurve()
        self.assertAlmostEqual(curve.width(grips[1]), result["object_width_mm"] - 5, delta=0.1)
        self.assertLess(grips[1], 0.9)  # never the crushing full close while holding
        self.assertEqual(grips[-1], round(CLOSED_POSITION, 3))
        again = self.plugin.dispatch("grab_to", {"start_point_x": self.pick[0], "start_point_y": self.pick[1],
                                                 "target_point_x": self.place[0], "target_point_y": self.place[1],
                                                 "confirm_motion": True})
        self.assertEqual(again["code"], "OBSERVATION_REQUIRED")

    def test_rejected_plan_keeps_the_photograph(self):
        self.observe()
        far = normalized(camera_pose(), [0.95, -0.2, TABLE_Z])
        self.plugin.dispatch("grab_to", {"start_point_x": self.pick[0], "start_point_y": self.pick[1],
                                         "target_point_x": far[0], "target_point_y": far[1], "confirm_motion": True})
        _, status, result, _ = self.wait()
        self.assertEqual((status, result["code"]), ("error", "REJECTED"))
        self.assertFalse(result["observation_required"])
        self.assertNotIn(("claim", "right"), self.device.calls)

    def test_fingers_keep_closing_until_they_touch_an_overestimated_object(self):
        for abort in (True, False):
            with self.subTest(abort=abort):
                width = min(BOX["size"][:2]) * 1000 - 11  # narrower than the first command
                self.device.stop_position = GripperCurve().position(width)
                self.device.calls.clear()
                self.plugin.dispatch("config", {"abort_on_missed_grasp": abort})
                self.observe()
                self.plugin.dispatch("grab_by", {"start_point_x": self.pick[0], "start_point_y": self.pick[1],
                                                 "delta_x": 0, "delta_y": -60, "confirm_motion": True})
                _, status, result, _ = self.wait()
                self.assertEqual(status, "completed", result)
                self.assertEqual(result["grasp"]["detected"], abort)
                if abort:  # stopped at the first step past contact
                    curve = GripperCurve()
                    squeeze = curve.width(result["grasp"]["stopped_position"]) - curve.width(
                        result["grasp"]["commanded_position"])
                    self.assertGreater(squeeze, 1)
                    self.assertLess(squeeze, 4)

    def test_soft_object_that_gives_way_is_felt_by_the_effort(self):
        curve = GripperCurve()
        self.device.stop_position = None
        self.device.soft_position = curve.position(min(BOX["size"][:2]) * 1000 - 8)
        self.observe()
        self.plugin.dispatch("grab_by", {"start_point_x": self.pick[0], "start_point_y": self.pick[1],
                                         "delta_x": 0, "delta_y": -60, "confirm_motion": True})
        _, status, result, _ = self.wait()
        self.assertEqual(status, "completed", result)
        self.assertEqual((result["grasp"]["detected"], result["grasp"]["method"]), (True, "finger_effort"))
        self.assertGreaterEqual(result["grasp"]["effort"], 0.12)

    def test_missed_grasp_returns_empty_and_reports(self):
        self.device.stop_position = None  # nothing between the fingers
        self.observe()
        self.plugin.dispatch("grab_by", {"start_point_x": self.pick[0], "start_point_y": self.pick[1],
                                         "delta_x": 0, "delta_y": -60, "confirm_motion": True})
        _, status, result, _ = self.wait()
        self.assertEqual((status, result["code"]), ("error", "GRASP_NOT_DETECTED"))
        self.assertFalse(result["holding_object_possible"])
        self.assertFalse(result["recovery_required"])
        self.assertFalse(result["transfer_completed"])
        self.assertEqual(self.device.calls[-1], ("release",))
        # The fingers open at the pick point, before the arm lifts.
        kinds = [call[0] for call in self.device.calls if call[0] in ("arm", "gripper")]
        self.assertEqual(kinds[-5:], ["gripper", "gripper", "arm", "arm", "gripper"])

    def test_observe_needs_fresh_lift_and_odometry(self):
        for missing in ("lift", "odom"):
            with self.subTest(missing=missing):
                self.device.lift_fresh, self.device.odom = missing != "lift", (
                    None if missing == "odom" else {"frame_id": "odom", "x": 0.0, "y": 0.0, "yaw": 0.0})
                self.device.calls.clear()
                self.assertEqual(self.plugin.dispatch("observe", {"confirm_motion": True})["state"], "running")
                _, status, result, _ = self.wait()
                self.assertEqual((status, result["code"]), ("error", "BODY_STATE_UNAVAILABLE"))
                self.assertNotIn("arm", [call[0] for call in self.device.calls])
                again = self.plugin.dispatch("grab_to", {"start_point_x": self.pick[0],
                                                         "start_point_y": self.pick[1],
                                                         "target_point_x": self.place[0],
                                                         "target_point_y": self.place[1], "confirm_motion": True})
                self.assertEqual(again["code"], "OBSERVATION_REQUIRED")

    def test_transfer_needs_fresh_lift_and_odometry(self):
        for missing in ("lift", "odom"):
            with self.subTest(missing=missing):
                self.device.lift_fresh, self.device.odom = True, {"frame_id": "odom", "x": 0.0, "y": 0.0, "yaw": 0.0}
                self.observe()
                if missing == "lift":
                    self.device.lift_fresh = False
                else:
                    self.device.odom = None
                self.device.calls.clear()
                self.plugin.dispatch("grab_to", {"start_point_x": self.pick[0], "start_point_y": self.pick[1],
                                                 "target_point_x": self.place[0], "target_point_y": self.place[1],
                                                 "confirm_motion": True})
                _, status, result, _ = self.wait()
                self.assertEqual((status, result["code"]), ("error", "REJECTED"))
                self.assertNotIn(("claim", "right"), self.device.calls)

    def test_body_motion_during_planning_stops_before_the_arm_moves(self):
        import pick_place
        original = pick_place.plan
        for moved in ("lift", "base"):
            with self.subTest(moved=moved):
                self.device.odom = {"frame_id": "odom", "x": 0.0, "y": 0.0, "yaw": 0.0}
                self.device.lift_position = 0.6
                self.observe()

                def plan_while_moving(*args, **kwargs):
                    planned = original(*args, **kwargs)
                    if moved == "lift":
                        self.device.lift_position = 0.62
                    else:
                        self.device.odom = {"frame_id": "odom", "x": 0.05, "y": 0.0, "yaw": 0.0}
                    return planned

                self.device.calls.clear()
                with mock.patch("pick_place.plan", side_effect=plan_while_moving):
                    self.plugin.dispatch("grab_to", {"start_point_x": self.pick[0], "start_point_y": self.pick[1],
                                                     "target_point_x": self.place[0],
                                                     "target_point_y": self.place[1], "confirm_motion": True})
                    _, status, result, _ = self.wait()
                self.assertEqual((status, result["code"]), ("error", "REJECTED"))
                self.assertIn("moved", result["message"])
                self.assertNotIn("arm", [call[0] for call in self.device.calls])
                self.assertNotIn("gripper", [call[0] for call in self.device.calls])
                self.assertEqual(self.device.calls[-1], ("release",))
                self.assertTrue(result["controllers_restored"])

    def test_arm_may_catch_up_after_the_trajectory_but_must_arrive(self):
        for reads, expected in ((5, "completed"), (10 ** 6, "error")):
            with self.subTest(reads=reads):
                self.device.lagging_reads = 0
                self.observe()

                def lag(_cancel, reads=reads):
                    self.device.lagging_reads = reads

                self.device.trajectory_gate = lag
                self.plugin.dispatch("grab_to", {"start_point_x": self.pick[0], "start_point_y": self.pick[1],
                                                 "target_point_x": self.place[0], "target_point_y": self.place[1],
                                                 "confirm_motion": True})
                _, status, result, _ = self.wait()
                self.device.trajectory_gate = None
                self.assertEqual(status, expected, result)
                if expected == "error":
                    self.assertIn("deg from the", result["message"])

    def test_no_gripper_feedback_stops_before_touching_the_object(self):
        self.device.feedback_lost_after = 0
        self.observe()
        self.plugin.dispatch("grab_to", {"start_point_x": self.pick[0], "start_point_y": self.pick[1],
                                         "target_point_x": self.place[0], "target_point_y": self.place[1],
                                         "confirm_motion": True})
        _, status, result, _ = self.wait()
        self.assertEqual((status, result["code"]), ("error", "GRIPPER_FEEDBACK_UNAVAILABLE"))
        self.assertEqual(result["stage"], "pick_open")
        self.assertFalse(result["holding_object_possible"])
        self.assertFalse(result["recovery_required"])
        self.assertFalse(result["transfer_completed"])
        moves = [call for call in self.device.calls if call[0] == "arm"]
        self.assertEqual(len(moves), 1)  # only to the ready pose
        self.assertEqual(self.device.calls[-1], ("release",))

    def test_feedback_lost_while_closing_never_carries_the_object(self):
        self.device.feedback_lost_after = 1  # fresh after opening, stale once the close is sent
        self.observe()
        self.plugin.dispatch("grab_to", {"start_point_x": self.pick[0], "start_point_y": self.pick[1],
                                         "target_point_x": self.place[0], "target_point_y": self.place[1],
                                         "confirm_motion": True})
        _, status, result, _ = self.wait()
        self.assertEqual((status, result["code"]), ("error", "GRIPPER_FEEDBACK_UNAVAILABLE"))
        self.assertIsNone(result["grasp"]["detected"])
        self.assertFalse(result["transfer_completed"])
        self.assertFalse(result["release_completed"])
        self.assertTrue(result["holding_object_possible"])
        self.assertTrue(result["recovery_required"])
        # Close, then reopen at the pick point; no stow close afterwards.
        grips = [call[1] for call in self.device.calls if call[0] == "gripper"]
        self.assertEqual(len(grips), 3)
        self.assertEqual(grips[2], grips[0])
        # to_ready, to_pick, pick_descend, pick_lift, back to ready: never towards the place point.
        moves = [call for call in self.device.calls if call[0] == "arm"]
        self.assertEqual(len(moves), 5)
        tip = chain().fk([self.device.joints[name] for name in RIGHT_ARM_JOINTS])[:3, 3]
        self.assertGreater(np.linalg.norm(tip[:2] - np.array([0.40, -0.05])), 0.05)
        self.assertEqual(self.device.calls[-1], ("release",))

    def test_cancel_mid_transfer_requests_recovery(self):
        self.observe()
        moves = []

        def gate(cancel):
            moves.append(1)
            if len(moves) == 5:  # after the pick descent and close
                self.plugin.dispatch("cancel", {})

        self.device.trajectory_gate = gate
        self.plugin.dispatch("grab_to", {"start_point_x": self.pick[0], "start_point_y": self.pick[1],
                                         "target_point_x": self.place[0], "target_point_y": self.place[1],
                                         "confirm_motion": True})
        _, status, result, _ = self.wait()
        self.assertEqual(status, "cancelled")
        self.assertTrue(result["holding_object_possible"])
        self.assertTrue(result["recovery_required"])
        self.assertIn("recovery_message", result)
        self.assertEqual(self.device.calls[-1], ("release",))

    def test_stop_mid_transfer_reports_cancelled_and_restores_the_arm(self):
        self.observe()
        moves, during, stopped = [], [], []

        def gate(cancel):
            moves.append(1)
            if len(moves) == 5:  # after the pick descent and close
                during.append(self.plugin.start())
                stopper = threading.Thread(target=lambda: stopped.append(self.plugin.stop()))
                stopper.start()
                during.append(stopper)
                cancel.wait(5)

        self.device.trajectory_gate = gate
        self.plugin.dispatch("grab_to", {"start_point_x": self.pick[0], "start_point_y": self.pick[1],
                                         "target_point_x": self.place[0], "target_point_y": self.place[1],
                                         "confirm_motion": True})
        _, status, result, _ = self.wait()
        busy, stopper = during
        stopper.join(5)
        self.assertEqual(busy["state"], "error")
        self.assertEqual(stopped, [{"state": "idle"}])
        self.assertEqual(status, "cancelled")
        self.assertTrue(result["recovery_required"])
        self.assertIsNone(self.device.claimed)
        self.assertEqual(self.device.calls[-1], ("release",))
        self.assertEqual(self.plugin.dispatch("grab_to", {"start_point_x": self.pick[0],
                                                          "start_point_y": self.pick[1],
                                                          "target_point_x": self.place[0],
                                                          "target_point_y": self.place[1],
                                                          "confirm_motion": True})["code"],
                         "OBSERVATION_REQUIRED")


    def grab_to(self):
        return self.plugin.dispatch("grab_to", {"start_point_x": self.pick[0], "start_point_y": self.pick[1],
                                                "target_point_x": self.place[0], "target_point_y": self.place[1],
                                                "confirm_motion": True})

    def test_controller_restore_failure_after_transfer_is_an_error(self):
        self.observe()
        self.device.release_error = "switch_controller timed out"
        self.assertEqual(self.grab_to()["state"], "running")
        _, status, result, _ = self.wait()
        self.assertEqual(status, "error")
        self.assertFalse(result["ok"])
        self.assertEqual(result["code"], "CONTROLLER_RESTORE_FAILED")
        self.assertFalse(result["controllers_restored"])
        self.assertIn("switch_controller timed out", result["restore_error"])
        self.assertTrue(result["transfer_completed"])
        self.assertFalse(result["recovery_required"])
        self.assertTrue(result["observation_required"])
        self.assertIsNone(self.device.claimed)

    def test_controller_restore_failure_keeps_the_grasp_recovery_flag(self):
        self.observe()
        self.device.release_error = "switch_controller timed out"
        moves = []

        def gate(cancel):
            moves.append(1)
            if len(moves) == 5:  # after the pick descent and close
                self.plugin.dispatch("cancel", {})

        self.device.trajectory_gate = gate
        self.grab_to()
        _, status, result, _ = self.wait()
        self.assertEqual(status, "error")
        self.assertNotIn("code", result)
        self.assertFalse(result["controllers_restored"])
        self.assertTrue(result["holding_object_possible"])
        self.assertTrue(result["recovery_required"])

    def test_controller_restore_failure_after_observe_voids_the_photograph(self):
        ready_text = ",".join(f"{math.degrees(v):.3f}" for v in ready())
        self.assertTrue(self.plugin.dispatch("config", {"observation_joints_deg": ready_text})["ok"])
        self.device.release_error = "switch_controller timed out"
        self.assertEqual(self.plugin.dispatch("observe", {"confirm_motion": True})["state"], "running")
        _, status, result, _ = self.wait()
        self.assertEqual(status, "error")
        self.assertEqual(result["code"], "CONTROLLER_RESTORE_FAILED")
        self.assertFalse(result["controllers_restored"])
        self.assertTrue(result["observation_required"])
        self.assertIsNone(self.plugin._observation)
        self.assertEqual(self.grab_to()["code"], "OBSERVATION_REQUIRED")

    def test_latched_arm_fault_rejects_the_transfer_with_its_code(self):
        from device import ArmControllerFault

        self.observe()

        def blocked(side, owner):
            raise ArmControllerFault("arm controllers were not restored; run arm_control recover")

        self.device.claim_arm = blocked
        self.grab_to()
        _, status, result, _ = self.wait()
        self.assertEqual((status, result["code"]), ("error", "ARM_CONTROLLER_FAULT"))
        self.assertFalse(result["recovery_required"])
        self.assertNotIn(("arm", 1), self.device.calls[-3:])

    def test_body_motion_mid_transfer_stops_the_remaining_segments(self):
        from device import BodyMoved

        self.observe()
        moves = []

        def gate(cancel):
            moves.append(1)
            if len(moves) == 2:  # the device saw the base move during the second segment
                raise BodyMoved("the base moved during the arm motion")

        self.device.trajectory_gate = gate
        self.grab_to()
        _, status, result, _ = self.wait()
        self.assertEqual((status, result["code"]), ("error", "BODY_MOVED_DURING_ARM_MOTION"))
        self.assertEqual(len(moves), 2)
        self.assertEqual(sum(1 for call in self.device.calls if call[0] == "arm"), 1)
        self.assertEqual(self.device.calls[-1], ("release",))

    def test_successful_transfer_reports_restored_controllers(self):
        self.observe()
        self.grab_to()
        _, status, result, _ = self.wait()
        self.assertEqual(status, "completed")
        self.assertTrue(result["controllers_restored"])


ROBOT_CLOCK_OFFSET_NS = 3600 * 1_000_000_000


class SidePluginTests(unittest.TestCase):
    def test_default_side_grab_runs_level_and_backs_out_after_release(self):
        # Depth edges make the 65 mm bottle measure a few millimetres wider; the fingers stop on it.
        device = FakeDevice(stop_width_mm=66.0, holding=(BOTTLE["centre"], SIDE_TABLE_Z + 0.15))
        camera = camera_pose()
        pick = normalized(camera, [*BOTTLE["centre"], SIDE_TABLE_Z + 0.15])
        place = normalized(camera, [*SIDE_PLACE, SIDE_TABLE_Z])
        depth = render(camera, (BOTTLE,), SIDE_TABLE_Z)
        photo = {"jpeg": b"\xff\xd8jpeg", "depth_zlib": zlib.compress(depth.tobytes()),
                 "captured_at": time.time(), "depth_captured_at": time.time(), "rgb_stamp_ns": 1,
                 "rgb_header_stamp_ns": 1, "depth_stamp_ns": 1, "frame_id": "camera_color_optical_frame",
                 "width": WIDTH, "height": HEIGHT, "intrinsics": {"K": K.ravel().tolist(), "model": "pinhole",
                                                                  "D": [0.0] * 5},
                 "depth_scale_m": 0.001, "objects": [{"name": "bottle", "position": pick, "confidence": 0.9}],
                 "objects_timestamp": time.time(), "synchronization": {"mode": "stationary_window"},
                 "input_identity": FakeInputs(None).identity()}
        done, completions = threading.Event(), []

        def notify(action_id, status, result, tool):
            completions.append((status, result))
            done.set()

        plugin = as_runtime(PickPlacePlugin(device, {"side": "right"}, notify, inputs=FakeInputs(photo)))
        ready_text = ",".join(f"{math.degrees(v):.3f}" for v in side_ready())
        self.assertTrue(plugin.dispatch("config", {"ready_joints_deg": ready_text})["ok"])
        for action, args in (("observe", {}), ("grab_to", {"start_point_x": pick[0], "start_point_y": pick[1],
                                                           "target_point_x": place[0],
                                                           "target_point_y": place[1]})):
            self.assertEqual(plugin.dispatch(action, dict(args, confirm_motion=True))["state"], "running")
            self.assertTrue(done.wait(60), "no ACP completion")
            done.clear()
            self.assertEqual(completions[-1][0], "completed", completions[-1][1])
        result = completions[-1][1]
        self.assertEqual(result["grasp_mode"], "side")
        self.assertTrue(result["grasp"]["detected"] and result["release_completed"])
        self.assertAlmostEqual(result["object_height_mm"], 150, delta=5)


class CarryPlanTests(unittest.TestCase):
    """pick and place planned apart, as for two tables."""
    HAND = SidePlanTests.HAND

    def pick(self, boxes=(BOTTLE,), **kwargs):
        camera = camera_pose()
        return plan(side_observation(boxes), dict(CONFIG, grasp_mode="side"), chain(), LIMITS, side_ready(),
                    side_ready(), GripperCurve(), carry_q=side_ready(), **self.HAND,
                    selected=[normalized(camera, [*BOTTLE["centre"], SIDE_TABLE_Z + 0.15])], **kwargs)

    def place(self, held, target=SIDE_PLACE, boxes=(), height=0.0, table_z=SIDE_TABLE_Z, config=CONFIG):
        camera = camera_pose()
        return plan_place(observation(boxes=boxes, table_z=table_z), dict(config, grasp_mode="side"), chain(), LIMITS,
                          side_ready(), side_ready(), GripperCurve(), held=held, **self.HAND,
                          selected=[normalized(camera, [*target, table_z + height])])

    def base(self, held, q):
        """Bottom centre and lean (deg) of the held object with the arm at ``q``."""
        pose = chain().fk(q)
        bottom, top = (pose[:3, :3] @ held[end] + pose[:3, 3] for end in ("bottom", "top"))
        axis = (top - bottom) / np.linalg.norm(top - bottom)
        return bottom, math.degrees(math.acos(min(1.0, axis[2])))

    def test_pick_ends_in_the_carry_pose_holding_the_object_upright(self):
        planned = self.pick()
        self.assertEqual(list(planned["segments"]), ["to_ready", "to_pick", "pick_descend", "pick_lift",
                                                     "hold_ready", "carry"])
        self.assertNotIn("place_mm", planned)
        grasp = planned["segments"]["pick_descend"]["waypoints"][-1]
        bottom, lean = self.base(planned["held"], grasp)
        np.testing.assert_allclose(bottom, [*BOTTLE["centre"], SIDE_TABLE_Z], atol=0.006)
        self.assertLess(lean, 1)
        np.testing.assert_allclose(planned["segments"]["carry"]["waypoints"][-1], side_ready())
        self.assertLess(self.base(planned["held"], side_ready())[1], 25)

    def test_place_stands_the_object_on_the_target_of_the_new_photograph(self):
        held = self.pick()["held"]
        for name, target, boxes, height, table_z in (
                ("table", SIDE_PLACE, (), 0.0, SIDE_TABLE_Z),
                ("lower table", SIDE_PLACE, (), 0.0, SIDE_TABLE_Z - 0.03),
                ("box top", SIDE_PLACE, ({"centre": SIDE_PLACE, "size": (0.12, 0.12, 0.058), "yaw": 0.0},), 0.058,
                 SIDE_TABLE_Z)):
            with self.subTest(name):
                planned = self.place(held, target, boxes, height, table_z)
                bottom, lean = self.base(held, planned["segments"]["place_descend"]["waypoints"][-1])
                np.testing.assert_allclose(
                    bottom, [*target, table_z + height + CONFIG["place_release_height_mm"] / 1000], atol=0.004)
                self.assertLess(lean, 1)
                # Out backwards at the same height first, then up.
                points = [chain().fk(q)[:3, 3] for q in planned["segments"]["place_lift"]["waypoints"]]
                self.assertAlmostEqual(points[1][2], points[0][2], delta=0.004)
                self.assertGreater(points[-1][2], points[0][2] + 0.08)

    def test_place_after_a_slanted_grasp_still_stands_upright(self):
        # What a hand slanting 20 deg down holds: the object's axis leans in the tool frame.
        held = self.pick()["held"]
        lean = math.radians(20)
        turn = np.array([[math.cos(lean), 0, -math.sin(lean)], [0, 1, 0], [math.sin(lean), 0, math.cos(lean)]])
        if (turn @ (held["top"] - held["bottom"]))[2] < 0:
            turn = turn.T
        held = dict(held, bottom=turn @ held["bottom"], top=turn @ held["top"])
        planned = self.place(held)
        q = planned["segments"]["place_descend"]["waypoints"][-1]
        bottom, left = self.base(held, q)
        self.assertLess(left, 1)
        self.assertAlmostEqual(math.degrees(math.asin(abs(chain().fk(q)[2, 2]))), 20, delta=1)
        np.testing.assert_allclose(bottom[:2], SIDE_PLACE, atol=0.004)

    def test_depth_read_through_the_held_object_is_no_obstacle(self):
        # On 2026-12-24 a clear bottle in the hand returned a patch 34 to 50 mm away from its side,
        # beyond the margin kept around the arm. The line of sight slopes, so that is farther along it.
        held = self.pick()["held"]
        camera, pose = camera_pose(), chain().fk(side_ready())
        bottom, top = (pose[:3, :3] @ held[end] + pose[:3, 3] for end in ("bottom", "top"))
        near = top + (bottom - top) * 0.2
        away = (near - camera[:3, 3]) / np.linalg.norm(near - camera[:3, 3])

        def photographed(behind):
            seen = observation(boxes=(), table_z=SIDE_TABLE_Z)
            depth = np.frombuffer(zlib.decompress(seen["depth_zlib"]), "<u2").reshape(HEIGHT, WIDTH).copy()
            point = near + away * (held["radius"] + behind)
            u, v = [round((value + 1) * size / 2) for value, size in zip(normalized(camera, point), (WIDTH, HEIGHT))]
            depth[v - 6:v + 7, u - 6:u + 7] = round((camera[:3, :3].T @ (point - camera[:3, 3]))[2] * 1000)
            return dict(seen, depth_zlib=zlib.compress(depth.tobytes())), point

        seen, point = photographed(0.065)
        with mock.patch("pick_place.transfer.check_arm_clear", wraps=check_arm_clear) as checked:
            plan_place(seen, dict(CONFIG, grasp_mode="side"), chain(), LIMITS, side_ready(), side_ready(),
                       GripperCurve(), held=held, **self.HAND,
                       selected=[normalized(camera, [*SIDE_PLACE, SIDE_TABLE_Z])])
        self.assertTrue(checked.called)
        for call in checked.call_args_list:
            avoided, _ = call.args[2]
            self.assertGreater(np.linalg.norm(avoided - point, axis=1).min(), 0.03)
        # Farther back, beside the line of sight, or in front of the object it is a real thing.
        aside = np.cross(away, top - bottom) / np.linalg.norm(np.cross(away, top - bottom))
        others = [near + away * (held["radius"] + 0.150), point + aside * 0.075, near - away * 0.120]
        found = ghosts_behind(np.array([point, *others]), camera[:3, 3], (bottom, top, held["radius"]))
        self.assertEqual(found.tolist(), [True, False, False, False])

    def test_place_is_rejected_where_the_object_does_not_fit(self):
        held = self.pick()["held"]
        cup = {"centre": SIDE_PLACE, "size": (0.04, 0.04, 0.09), "yaw": 0.0}
        with self.assertRaisesRegex(TransferRejected, "without a level top large enough"):
            self.place(held, boxes=(cup,), height=0.09, config=dict(CONFIG, approach_height_mm=120.0))
        with self.assertRaisesRegex(TransferRejected, "occupied"):
            self.place(held, (SIDE_PLACE[0], SIDE_PLACE[1] - 0.045), boxes=(cup,))
        with self.assertRaisesRegex(TransferRejected, "cannot put the held object down"):
            self.place(held, (0.80, 0.10))

    def test_top_grasp_cannot_be_carried(self):
        with self.assertRaisesRegex(TransferRejected, "grasp_mode=side"):
            plan(observation(), CONFIG, chain(), LIMITS, ready(), ready(), GripperCurve(), carry_q=ready(),
                 selected=[normalized(camera_pose(), [*BOX["centre"], TABLE_Z + 0.06])])


class CarryPluginTests(unittest.TestCase):
    """The card between a pick and its place."""

    def setUp(self):
        self.device = FakeDevice(stop_width_mm=66.0, holding=(BOTTLE["centre"], SIDE_TABLE_Z + 0.15))
        self.done, self.completions = threading.Event(), []

        def notify(action_id, status, result, tool):
            self.completions.append((status, result))
            self.done.set()

        self.inputs = FakeInputs(self.photo((BOTTLE,)))
        self.plugin = as_runtime(PickPlacePlugin(self.device, {"side": "right"}, notify, inputs=self.inputs))
        self.ready_text = ",".join(f"{math.degrees(v):.3f}" for v in side_ready())
        self.assertTrue(self.plugin.dispatch("config", {"ready_joints_deg": self.ready_text})["ok"])
        camera = camera_pose()
        self.start = dict(zip(("start_point_x", "start_point_y"),
                              normalized(camera, [*BOTTLE["centre"], SIDE_TABLE_Z + 0.15])))
        self.target = dict(zip(("target_point_x", "target_point_y"), normalized(camera, [*SIDE_PLACE, SIDE_TABLE_Z])))

    def photo(self, boxes):
        depth = render(camera_pose(), boxes, SIDE_TABLE_Z)
        return {"jpeg": b"\xff\xd8jpeg", "depth_zlib": zlib.compress(depth.tobytes()),
                "captured_at": time.time(), "depth_captured_at": time.time(), "rgb_stamp_ns": 1,
                "rgb_header_stamp_ns": 1, "depth_stamp_ns": 1, "frame_id": "camera_color_optical_frame",
                "width": WIDTH, "height": HEIGHT,
                "intrinsics": {"K": K.ravel().tolist(), "model": "pinhole", "D": [0.0] * 5},
                "depth_scale_m": 0.001, "objects": [], "objects_timestamp": time.time(),
                "synchronization": {"mode": "stationary_window"}, "input_identity": FakeInputs(None).identity()}

    def act(self, action, **args):
        reply = self.plugin.dispatch(action, dict(args, confirm_motion=True))
        self.assertEqual(reply["state"], "running", reply)
        self.assertTrue(self.done.wait(60), "no ACP completion")
        self.done.clear()
        return self.completions[-1]

    def picked(self):
        self.act("observe")
        status, result = self.act("pick", **self.start)
        self.assertEqual(status, "completed", result)
        return result

    def test_carry_to_another_table(self):
        result = self.picked()
        self.assertTrue(result["ok"] and result["holding"] and result["holding_object_possible"])
        self.assertFalse(result["release_completed"] or result["recovery_required"])
        self.assertNotIn("transfer_completed", result)
        # The arm is handed back, so the base may move; the fingers keep their grip.
        self.assertIsNone(self.device.claimed)
        self.assertLess(self.device.gripper_position, CLOSED_POSITION - 0.1)
        self.assertTrue(self.plugin.dispatch("info", {})["holding"]["still_held"])
        self.assertEqual(self.plugin.dispatch("place", dict(self.target, confirm_motion=True))["code"],
                         "OBSERVATION_REQUIRED")

        self.device.odom = {"frame_id": "odom", "x": 3.0, "y": 1.0, "yaw": 1.5}
        self.device.lift_position = 0.55
        self.inputs.photo = self.photo(())
        self.device.calls.clear()
        self.plugin.dispatch("config", {"observation_joints_deg": self.ready_text})
        self.act("observe")
        self.assertNotIn("arm", [call[0] for call in self.device.calls], "observe moved the held object")
        status, result = self.act("place", **self.target)
        self.assertEqual(status, "completed", result)
        self.assertTrue(result["place_completed"] and result["release_completed"])
        self.assertFalse(result["holding"] or result["holding_object_possible"] or result["recovery_required"])
        self.assertIsNone(self.plugin.dispatch("info", {})["holding"])
        self.act("observe")
        self.assertEqual(self.plugin.dispatch("place", dict(self.target, confirm_motion=True))["code"], "NOT_HOLDING")

    def test_nothing_else_is_grasped_while_holding(self):
        self.picked()
        self.act("observe")
        grips = [call for call in self.device.calls if call[0] == "gripper"]
        for action, args in (("pick", self.start), ("grab_to", {**self.start, **self.target}),
                             ("grab_by", {**self.start, "delta_x": 10, "delta_y": 0})):
            reply = self.plugin.dispatch(action, dict(args, confirm_motion=True))
            self.assertEqual(reply["code"], "HOLDING_OBJECT", action)
        self.assertEqual(grips, [call for call in self.device.calls if call[0] == "gripper"])
        # Opened by hand or by the gripper card: free to grasp again.
        self.device.gripper_position = 0.0
        self.assertEqual(self.act("pick", **self.start)[0], "completed")

    def test_object_lost_on_the_way_stops_the_place_before_the_arm_moves(self):
        self.picked()
        self.device.gripper_position = self.plugin._held["grasp"]["commanded_position"]
        self.assertFalse(self.plugin.dispatch("info", {})["holding"]["still_held"])
        self.act("observe")
        self.device.calls.clear()
        status, result = self.act("place", **self.target)
        self.assertEqual((status, result["code"]), ("error", "OBJECT_LOST"))
        self.assertFalse(result["holding"])
        self.assertNotIn(("claim", "right"), self.device.calls)

    def test_missing_gripper_feedback_neither_places_nor_forgets_the_object(self):
        self.picked()
        self.act("observe")
        self.device.feedback_lost_after = 0
        status, result = self.act("place", **self.target)
        self.assertEqual((status, result["code"]), ("error", "REJECTED"))
        self.assertTrue(result["holding"])
        self.assertEqual(self.plugin.dispatch("pick", dict(self.start, confirm_motion=True))["code"], "HOLDING_OBJECT")

    def test_rejected_place_keeps_the_object_and_the_photograph(self):
        self.picked()
        self.inputs.photo = self.photo(({"centre": SIDE_PLACE, "size": (0.04, 0.04, 0.09), "yaw": 0.0},))
        self.act("observe")
        status, result = self.act("place", **self.target)
        self.assertEqual((status, result["code"]), ("error", "REJECTED"))
        self.assertTrue(result["holding"])
        self.assertFalse(result["recovery_required"] or result["observation_required"])

    def test_dropped_while_drawing_back_is_reported(self):
        def drop(cancel, moves=[0]):
            moves[0] += 1
            if moves[0] == 5:  # drawing back to the ready pose
                self.device.gripper_position = 0.9

        self.device.trajectory_gate = drop
        self.act("observe")
        status, result = self.act("pick", **self.start)
        self.assertEqual((status, result["code"]), ("error", "OBJECT_LOST"), result)
        self.assertFalse(result["holding"] or result["recovery_required"])

    def test_missed_pick_is_an_error_whatever_abort_on_missed_grasp_says(self):
        self.device.stop_position = None
        self.plugin.dispatch("config", {"abort_on_missed_grasp": False})
        self.act("observe")
        status, result = self.act("pick", **self.start)
        self.assertEqual((status, result["code"]), ("error", "GRASP_NOT_DETECTED"))
        self.assertFalse(result["holding"])

    def test_cancel_while_drawing_back_keeps_the_object_on_record(self):
        def gate(cancel, moves=[0]):
            moves[0] += 1
            if moves[0] == 5:
                self.plugin.dispatch("cancel", {})

        self.device.trajectory_gate = gate
        self.act("observe")
        status, result = self.act("pick", **self.start)
        self.assertEqual(status, "cancelled")
        self.assertTrue(result["holding"] and result["recovery_required"])
        self.assertIsNone(self.device.claimed)


def as_runtime(plugin):
    """Call response_sent after each reply, as common.vendor_runtime.make_handler does."""
    dispatch = plugin.dispatch

    def dispatched(action, args):
        reply = dispatch(action, args)
        for value in vendor_runtime.marked_strings(reply):
            plugin.response_sent(value)
        return reply
    plugin.dispatch = dispatched
    return plugin


class InputTests(unittest.TestCase):
    def test_topics_must_be_this_cameras_and_vop_on_the_same_rgb(self):
        topics = [DEPTH_TOPIC, RGB_TOPIC, RGB_TOPIC + "/objects"]
        self.assertEqual(resolve_topics({"input_topics": topics}, (RGB_TOPIC, DEPTH_TOPIC)),
                         [RGB_TOPIC, DEPTH_TOPIC, RGB_TOPIC + "/objects"])
        with self.assertRaises(ValueError):
            resolve_topics({"input_topics": ["/other/rgb", "/other/depth", "/other/rgb/objects"]},
                           (RGB_TOPIC, DEPTH_TOPIC))
        with self.assertRaises(ValueError):
            resolve_topics({"input_topics": [RGB_TOPIC, DEPTH_TOPIC, "/x/rgb/objects"]})

    def test_snapshot_pairs_settled_rgbd_with_a_later_detection(self):
        import cv2

        inputs = ObservationInputs(lambda: FakeDevice().camera_info("rgb"))
        inputs._topics = [RGB_TOPIC, DEPTH_TOPIC, RGB_TOPIC + "/objects"]
        jpeg = cv2.imencode(".jpg", np.zeros((HEIGHT, WIDTH, 3), np.uint8))[1].tobytes()
        whole = render(camera_pose())
        patchy = whole.copy()
        patchy[HEIGHT // 2:] = 0  # every other frame loses half of the scene, like a clear bottle
        depths = [zlib.compress(frame.tobytes()) for frame in (whole, patchy)]
        stop = threading.Event()

        def feed():
            while not stop.is_set():
                now = time.time()
                stamp = int(now * 1e9)
                depths.reverse()
                depth = depths[0]
                header = stamp - ROBOT_CLOCK_OFFSET_NS  # robot ROS timeline, unrelated to wall time
                inputs.receive("rgb", {"format": "jpeg", "data": jpeg, "frame_id": "camera_color_optical_frame",
                                       "stamp_ns": stamp, "header_stamp_ns": header, "received_at": now})
                inputs.receive("depth", {"format": "16UC1; compressedDepth zlib", "data": depth,
                                         "frame_id": "camera_color_optical_frame", "stamp_ns": stamp + 1000,
                                         "header_stamp_ns": header + 1000, "received_at": now})
                inputs.receive("objects", {"data": '{"timestamp": %f, "latency_ms": 50, "count": 1, "objects": '
                                                   '[{"name": "box", "position": [0.1, 0.2], "confidence": 0.8}]}'
                                                   % time.time(), "received_at": now})
                time.sleep(0.1)

        thread = threading.Thread(target=feed, daemon=True)
        thread.start()
        try:
            # The card's own readiness check: discarding pre-window frames must not read as a stale stream.
            photo = inputs.snapshot(time.time() + 0.15, threading.Event(), lambda: inputs.info()["fresh"],
                                    deadline=time.time() + 5)
        finally:
            stop.set()
            thread.join()
        self.assertEqual(photo["objects"][0]["name"], "box")
        self.assertEqual((photo["width"], photo["height"]), (WIDTH, HEIGHT))
        self.assertLessEqual(photo["synchronization"]["rgb_depth_skew_ms"], 200)
        self.assertGreater(photo["captured_at"], photo["synchronization"]["settled_after"])
        self.assertGreaterEqual(photo["synchronization"]["depth_frames"], MIN_DEPTH_FRAMES)
        np.testing.assert_array_equal(decode_depth(photo["depth_zlib"], WIDTH, HEIGHT), whole)
        # Freshness and pairing used the DDS source clock; the header stamp is kept for TF only.
        self.assertEqual(photo["synchronization"]["timestamp_source"], "dds_source_timestamp")
        self.assertAlmostEqual((photo["rgb_stamp_ns"] - photo["rgb_header_stamp_ns"]) / 1e9, 3600.0)

    def test_fused_depth_takes_the_nearest_surface_seen_often_enough(self):
        def fused(values):
            frames = [zlib.compress(np.full((HEIGHT, WIDTH), value, "<u2").tobytes()) for value in values]
            return set(decode_depth(fuse_depth(frames, WIDTH, HEIGHT), WIDTH, HEIGHT).ravel().tolist())

        self.assertEqual(fused([900] * 9 + [600] * 5 + [0] * 6), {600})  # the bottle, the table behind it, nothing
        self.assertEqual(fused([900] * 9 + [600] * 5 + [500] * 2 + [0] * 4), {600})  # a passing reflection
        self.assertEqual(fused([500] * 2 + [0] * 18), {0})  # nothing but the reflection

    def test_snapshot_times_out_and_says_which_pairing_failed(self):
        import cv2

        inputs = ObservationInputs(lambda: FakeDevice().camera_info("rgb"))
        inputs._topics = [RGB_TOPIC, DEPTH_TOPIC, RGB_TOPIC + "/objects"]
        jpeg = cv2.imencode(".jpg", np.zeros((HEIGHT, WIDTH, 3), np.uint8))[1].tobytes()
        stop = threading.Event()

        def feed():  # RGB and VOP keep coming; depth never does
            while not stop.is_set():
                now = time.time()
                inputs.receive("rgb", {"format": "jpeg", "data": jpeg, "frame_id": "camera_color_optical_frame",
                                       "stamp_ns": int(now * 1e9), "header_stamp_ns": 1, "received_at": now})
                inputs.receive("objects", {"data": '{"timestamp": %f, "latency_ms": 50, "count": 0, "objects": []}'
                                                   % time.time(), "received_at": now})
                time.sleep(0.1)

        thread = threading.Thread(target=feed, daemon=True)
        thread.start()
        try:
            with self.assertRaises(ObservationTimeout) as raised:
                inputs.snapshot(time.time() + 0.15, threading.Event(), lambda: True, deadline=time.time() + 1.5)
        finally:
            stop.set()
            thread.join()
        diagnostics = raised.exception.diagnostics
        self.assertGreater(diagnostics["rgb_frames_checked"], 5)
        self.assertGreater(diagnostics["vop_results_after_settle"], 0)
        self.assertGreater(diagnostics["vop_results_unpaired"]["no_depth_within_0_2_s"], 0)
        self.assertEqual(diagnostics["window_restarts"]["scene_changed"], 0)

    def test_forward_keeps_the_dds_source_and_header_stamps_apart(self):
        import queue as queue_module

        header = NS(sec=12, nanosec=345)
        message = NS(format="jpeg", data=b"\xff\xd8", header=NS(frame_id="camera_color_optical_frame", stamp=header))
        for info in ({"source_timestamp": 1_700_000_000_000_000_000}, NS(source_timestamp=1_700_000_000_000_000_000)):
            outbox = queue_module.Queue(maxsize=4)
            _forward(outbox, "rgb", message, info)
            name, value = outbox.get_nowait()
            self.assertEqual(name, "rgb")
            self.assertEqual(value["stamp_ns"], 1_700_000_000_000_000_000)
            self.assertEqual(value["header_stamp_ns"], 12_000_000_345)

    def test_frames_need_a_fresh_source_stamp_whatever_the_header_says(self):
        import cv2

        inputs = ObservationInputs(lambda: None)
        inputs._topics = [RGB_TOPIC, DEPTH_TOPIC, RGB_TOPIC + "/objects"]
        jpeg = cv2.imencode(".jpg", np.zeros((8, 8, 3), np.uint8))[1].tobytes()
        now = time.time()
        fresh_header = int(now * 1e9)
        inputs.receive("rgb", {"format": "jpeg", "data": jpeg, "stamp_ns": None, "header_stamp_ns": fresh_header})
        self.assertIn("source timestamp", inputs._errors["rgb"])
        inputs.receive("rgb", {"format": "jpeg", "data": jpeg, "stamp_ns": int((now - 5) * 1e9),
                               "header_stamp_ns": fresh_header})
        self.assertIn("source timestamp", inputs._errors["rgb"])
        inputs.receive("rgb", {"format": "jpeg", "data": jpeg, "stamp_ns": int(now * 1e9),
                               "header_stamp_ns": fresh_header - ROBOT_CLOCK_OFFSET_NS})
        self.assertNotIn("rgb", inputs._errors)
        self.assertEqual(len(inputs._buffers["rgb"]), 1)

    def test_receive_rejects_wrong_formats(self):
        inputs = ObservationInputs(lambda: None)
        inputs._topics = [RGB_TOPIC, DEPTH_TOPIC, RGB_TOPIC + "/objects"]
        now = time.time()
        inputs.receive("rgb", {"format": "png", "data": b"\x89PNG", "stamp_ns": int(now * 1e9)})
        inputs.receive("depth", {"format": "16UC1", "data": b"x", "stamp_ns": int(now * 1e9)})
        inputs.receive("objects", {"data": '{"timestamp": 1, "latency_ms": 1, "count": 0, "objects": []}'})
        self.assertEqual(set(inputs._errors), {"rgb", "depth", "objects"})
        self.assertEqual(inputs.info()["state"], "error")


if __name__ == "__main__":
    unittest.main()
