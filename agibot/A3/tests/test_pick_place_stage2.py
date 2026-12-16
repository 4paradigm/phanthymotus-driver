"""Real A3 format/URDF tests with synthetic bytes and joint snapshots, no hardware."""
import base64
from copy import deepcopy
import hashlib
import io
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import patch
import zlib

import numpy as np
from PIL import Image

sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
from agibot.A3.latest_frames import LatestFrameCache
from agibot.A3.cameras import stream_id
from agibot.A3.pick_place.inputs import CachedInputs
from agibot.A3.pick_place.model import A3Model
from agibot.A3.pick_place.collision import ProxyCollision, check_plan
from agibot.A3.pick_place import PickPlacePlugin
from agibot.A3.pick_place.demo import fixture


def neutral(model):
    return {name: float(np.clip(0., lo, hi)) for name, (lo, hi) in model.limits.items()}


def scene(model):
    return {"spheres": [{"id": "palm", "link": model.tip, "center_m": [0, 0, 0], "radius_m": .005}],
            "self_pairs": [], "table_plane": [0, 0, 1, 100], "boxes": [], "margin_m": 0}


class CachedInputTests(unittest.TestCase):
    def setUp(self):
        self.time = 50.
        self.nodes = SimpleNamespace(latest_frames=LatestFrameCache(clock=lambda: self.time))
        self.adapter = CachedInputs(self.nodes, clock=lambda: 100.)
        stream = io.BytesIO()
        Image.new("RGB", (320, 240)).save(stream, "JPEG")
        self.rgb = stream.getvalue()
        self.depth = zlib.compress(np.full((480, 640), 1000, dtype="<u2").tobytes())
        self.nodes.latest_frames.put("camera_chest_front_d457_rgb", self.rgb)
        self.nodes.latest_frames.put("camera_chest_front_d457_depth", self.depth)
        self.vop = {"image_stamp": 100., "objects": [{"name": "fixture", "confidence": .9, "bbox": [100., 80., 160., 120.]}]}
        self.meta = {"clock_domain": "unix", "rgb_capture_s": 100., "depth_capture_s": 100.,
                     "rectified": True, "depth_registered_to": "chest_front_d457_rgb",
                     "vop_camera_id": stream_id("chest_front_d457_rgb"),
                     "rgb_sha256": hashlib.sha256(self.rgb).hexdigest(),
                     "depth_sha256": hashlib.sha256(self.depth).hexdigest(), "calibration_id": "synthetic"}
        self.profile = fixture(100.)["profile"]
        self.profile.update(image_size=[640, 480], K=[500, 0, 320, 0, 500, 240, 0, 0, 1])

    def test_actual_cache_and_vop_contract_rescale_bbox(self):
        result = self.adapter.read(self.vop, self.meta, self.profile)
        self.assertEqual(result["observation"]["objects"][0]["bbox_xyxy"], [200, 160, 320, 240])
        self.assertEqual(result["observation"]["width"], 640)
        self.assertEqual(len(result["camera_info"]), 2)
        self.assertFalse(result["source_capture_metadata_native"])

    def test_stale_arrival_and_missing_frame(self):
        self.time = 51
        with self.assertRaises(ValueError):
            self.adapter.read(self.vop, self.meta, self.profile)

    def test_capture_time_not_guessed_from_cache(self):
        for key, value in [("depth_capture_s", 99.9), ("clock_domain", "monotonic"),
                           ("rectified", False), ("rgb_sha256", "wrong"), ("calibration_id", "old"),
                           ("vop_camera_id", "other-camera")]:
            with self.subTest(key=key):
                meta = deepcopy(self.meta)
                meta[key] = value
                with self.assertRaises(ValueError):
                    self.adapter.read(self.vop, meta, self.profile)

    def test_center_only_vop_is_not_a_bbox(self):
        self.vop["objects"][0].pop("bbox")
        self.vop["objects"][0]["position"] = [0, 0]
        with self.assertRaises(ValueError):
            self.adapter.read(self.vop, self.meta, self.profile)

    def test_cross_camera_pair_rejected(self):
        with self.assertRaises(ValueError):
            CachedInputs(self.nodes, depth="waist_front_d415_depth")

    def test_card_cached_preview_uses_nodes_without_starting_camera(self):
        plugin = PickPlacePlugin(nodes=self.nodes, clock=lambda: 100.)
        result = plugin.dispatch("preview_cached", {"vop": self.vop, "provenance": self.meta,
                                  "profile": self.profile, "target_id": "0", "place_id": "tray"})
        self.assertTrue(result["ok"], result)
        self.assertFalse(result["motion_ready"])
        self.assertEqual(len(result["camera_info"]), 2)
        self.assertEqual(plugin.dispatch("execute", {})["code"], "HARDWARE_EXECUTION_UNAVAILABLE")


class A3KinematicsTests(unittest.TestCase):
    def setUp(self):
        self.model = A3Model()
        self.q = neutral(self.model)

    def test_real_urdf_frames_and_whole_body_validation(self):
        self.assertEqual(self.model.root, "pelvis_link")
        self.assertEqual(len(self.model.arm), 7)
        self.assertEqual(len(self.model.limits), 63)
        self.assertEqual(len(self.model.mimics), 12)
        poses, _ = self.model.forward(self.q)
        self.assertIn("right_hand_palm_Link", poses)
        with self.assertRaises(ValueError):
            self.model.forward({n: self.q[n] for n in self.model.arm})

    def test_fk_ik_roundtrip_with_nonzero_target(self):
        goal = dict(self.q)
        for name in self.model.arm:
            lo, hi = self.model.limits[name]
            goal[name] = float(np.clip(goal[name] + .03, lo, hi))
        target = self.model.forward(goal)[0][self.model.tip]
        result = self.model.solve(target, self.q)
        self.assertTrue(result["converged"], result)
        actual = self.model.forward(result["joint_state"])[0][self.model.tip]
        self.assertLess(np.linalg.norm(actual[:3, 3] - target[:3, 3]), .0011)
        for name in self.q:
            if name not in self.model.arm:
                self.assertEqual(result["joint_state"][name], self.q[name])

    def test_waist_pose_changes_fk_and_is_not_assumed_zero(self):
        first = self.model.forward(self.q)[0][self.model.tip]
        self.q["waist_yaw_joint"] = .2
        second = self.model.forward(self.q)[0][self.model.tip]
        self.assertGreater(np.linalg.norm(first - second), .01)

    def test_unreachable_and_bad_rotation_not_reported_solved(self):
        target = self.model.forward(self.q)[0][self.model.tip].copy()
        target[0, 3] = 100
        self.assertFalse(self.model.solve(target, self.q, max_iterations=20)["converged"])
        target[0, 0] = 20
        with self.assertRaises(ValueError):
            self.model.solve(target, self.q)

    def test_shared_backend_missing_dependency_does_not_fall_back(self):
        target = self.model.forward(self.q)[0][self.model.tip]
        with patch.dict(sys.modules, {"pinocchio": None}):
            with self.assertRaises(RuntimeError):
                self.model.solve(target, self.q, backend="common")

    def test_limits_reject_bad_seed(self):
        self.q[self.model.arm[0]] = 999
        with self.assertRaises(ValueError):
            self.model.forward(self.q)


class CollisionTests(unittest.TestCase):
    def setUp(self):
        self.model = A3Model()
        self.q = neutral(self.model)
        self.scene = scene(self.model)

    def test_clear_proxy_check_reports_coverage_limits(self):
        result = ProxyCollision(self.model, self.scene).path(self.q, self.q)
        self.assertTrue(result["clear"])
        self.assertFalse(result["mesh_checked"])
        self.assertFalse(result["continuous_collision_checked"])

    def test_interpolation_keeps_constant_joint_at_exact_limit(self):
        name = "left_shoulder_roll_joint"
        self.q[name] = self.model.limits[name][0]
        end = dict(self.q)
        end[self.model.arm[0]] += .075
        result = ProxyCollision(self.model, self.scene).path(self.q, end)
        self.assertTrue(result["clear"])
        self.assertEqual(result["samples"], 4)

    def test_table_obstacle_and_self_overlap(self):
        center = self.model.forward(self.q)[0][self.model.tip][:3, 3]
        self.scene["table_plane"] = [0, 0, 1, -float(center[2])]
        self.assertEqual(ProxyCollision(self.model, self.scene).check(self.q)[0]["kind"], "table")
        self.scene["table_plane"] = [0, 0, 1, 100]
        self.scene["boxes"] = [{"id": "test", "min_m": (center - .01).tolist(), "max_m": (center + .01).tolist()}]
        self.assertTrue(ProxyCollision(self.model, self.scene).check(self.q))
        self.scene["boxes"] = []
        self.scene["spheres"].append({**self.scene["spheres"][0], "id": "other"})
        self.scene["self_pairs"] = [["palm", "other"]]
        self.assertEqual(ProxyCollision(self.model, self.scene).check(self.q)[0]["kind"], "self")

    def test_collision_between_clear_endpoints(self):
        end = dict(self.q)
        end[self.model.arm[0]] += .6
        mid = {n: (self.q[n] + end[n]) / 2 for n in self.q}
        point = self.model.forward(mid)[0][self.model.tip][:3, 3]
        self.scene["boxes"] = [{"id": "middle", "min_m": (point - .003).tolist(), "max_m": (point + .003).tolist()}]
        checker = ProxyCollision(self.model, self.scene)
        self.assertFalse(checker.check(self.q))
        self.assertFalse(checker.check(end))
        self.assertFalse(checker.path(self.q, end)["clear"])

    def test_missing_or_invalid_proxy_not_reported_safe(self):
        self.scene["spheres"] = []
        with self.assertRaises(ValueError):
            ProxyCollision(self.model, self.scene)

    def test_six_waypoint_checks_and_unreachable_stage(self):
        pose = self.model.forward(self.q)[0][self.model.tip]
        r = pose[:3, :3]
        k = np.array([[r[0,0]-r[1,1]-r[2,2], r[0,1]+r[1,0], r[0,2]+r[2,0], r[2,1]-r[1,2]],
                      [r[0,1]+r[1,0], r[1,1]-r[0,0]-r[2,2], r[1,2]+r[2,1], r[0,2]-r[2,0]],
                      [r[0,2]+r[2,0], r[1,2]+r[2,1], r[2,2]-r[0,0]-r[1,1], r[1,0]-r[0,1]],
                      [r[2,1]-r[1,2], r[0,2]-r[2,0], r[1,0]-r[0,1], np.trace(r)]]) / 3
        quat = np.linalg.eigh(k)[1][:, -1].tolist()
        plan = {"orientation_xyzw": quat,
                "waypoints_m": {name: pose[:3,3].tolist() for name in
                                ("approach", "grasp", "lift", "transfer", "place", "retreat")}}
        kwargs = dict(side="right", backend="numpy_reference", root_frame=self.model.root, tip_link=self.model.tip)
        result = check_plan(plan, self.q, self.scene, **kwargs)
        self.assertTrue(result["checks_passed"])
        self.assertFalse(result["motion_ready"])
        self.assertEqual(len(result["results"]), 6)
        plan["waypoints_m"]["transfer"] = [100, 0, 0]
        rejected = check_plan(plan, self.q, self.scene, **kwargs)
        self.assertFalse(rejected["checks_passed"])
        self.assertEqual(rejected["phase"], "transfer")

    def test_card_check_motion_rejects_wrong_frame(self):
        plugin = PickPlacePlugin(clock=lambda: 100.)
        plan = plugin.dispatch("preview", fixture(100.))
        result = plugin.dispatch("check_motion", {"plan_id": plan["plan_id"], "joint_state": self.q,
                 "scene": self.scene, "side": "right", "root_frame": "camera", "tip_link": self.model.tip})
        self.assertEqual(result["code"], "INVALID_INPUT")


if __name__ == "__main__":
    unittest.main()
