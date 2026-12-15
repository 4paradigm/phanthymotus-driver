import json
import tempfile
import unittest
import zlib
from pathlib import Path

import numpy as np

from agilex.piper.garment_detection import (back_project, inspect_outline,
                                            upright_angle)
from agilex.piper.garment_depth import Stability, calibration, measure
from agilex.piper.garment_fold import plan_folds
from agilex.piper.garment_fold2d import plan, plan_from_outline, reflect
from agilex.piper.garment_frame import load_extrinsics, parse_matrix, to_base
from agilex.piper.garment_plugin import GarmentPlugin, load_detector

SHIRT = [[60, 20], [140, 20], [180, 40], [180, 70], [140, 70], [140, 180],
         [60, 180], [60, 70], [20, 70], [20, 40]]

POINTS = {"left_sleeve_tip": [20, 55], "right_sleeve_tip": [180, 55],
          "left_hem": [60, 180], "right_hem": [140, 180]}


class TestDetectorGeometry(unittest.TestCase):
    shirt = SHIRT

    def test_flat(self):
        result = inspect_outline(self.shirt, 200, 200)
        self.assertEqual(result["candidates_px"]["right_hem"], [140, 180])
        self.assertEqual(result["candidates_px"]["left_sleeve_tip"][0], 20)

    def test_crop(self):
        result = inspect_outline(self.shirt, 200, 181)
        self.assertEqual(result["edges"], ["bottom"])
        self.assertNotIn("candidates_px", result)

    def test_missing(self):
        self.assertEqual(inspect_outline([], 200, 200)["status"], "invalid_mask")

    def test_rectangle(self):
        self.assertEqual(
            inspect_outline([[20, 20], [180, 20], [180, 180], [20, 180]], 200, 200)["status"],
            "ambiguous_shape")

    def test_shoulder_reference(self):
        result = inspect_outline(self.shirt[::-1], 200, 200)
        self.assertEqual(result["references_px"]["left_shoulder"], [60, 20])
        x, y = result["candidates_px"]["left_sleeve_tip"]
        self.assertEqual(x, 20)
        self.assertAlmostEqual(y, 55, delta=2)

    def test_one_sleeve_hidden(self):
        partial = [[60, 20], [140, 20], [180, 40], [180, 70], [140, 70],
                   [140, 180], [60, 180]]
        self.assertEqual(inspect_outline(partial, 200, 200)["status"], "ambiguous_shape")

    def test_remove_island(self):
        from agilex.piper.garment_detection import main_outline
        outline = self.shirt[:7] + [[60, 120], [20, 120], [20, 145], [40, 145],
                                    [40, 120], [20, 120], [60, 120]] + self.shirt[7:]
        clean = main_outline(outline, 200, 200)
        self.assertFalse(any(x < 50 and y > 100 for x, y in clean))
        self.assertEqual(inspect_outline(clean, 200, 200)["status"], "review_candidates")

    def test_underarms_without_neck(self):
        from agilex.piper.garment_detection import extra_landmarks
        refs = inspect_outline(self.shirt, 200, 200)["references_px"]
        extra, notch = extra_landmarks(self.shirt, refs)
        self.assertEqual(extra, {"left_armpit": [60, 70], "right_armpit": [140, 70]})
        self.assertIsNone(notch)

    def test_missing_seam(self):
        from agilex.piper.garment_detection import collar_center
        self.assertIsNone(collar_center(np.zeros((200, 200, 3), np.uint8), [100, 20], 160))


class TestUpright(unittest.TestCase):
    def test_angle_undoes_tilt(self):
        import cv2
        pts = np.float32(SHIRT)
        m = cv2.getRotationMatrix2D(tuple(pts.mean(axis=0)), 15.0, 1.0)
        tilted = (m @ np.hstack([pts, np.ones((len(pts), 1))]).T).T[:, :2]
        self.assertAlmostEqual(upright_angle(tilted), -15.0, delta=2)

    def test_back_projection(self):
        identity = (np.eye(2, 3), 0, 0)
        self.assertEqual(back_project({"c": [1.2, 2.6]}, identity), {"c": [1, 3]})
        shifted = (np.eye(2, 3), 5, 7)
        self.assertEqual(back_project({"c": [10, 20]}, shifted), {"c": [5, 13]})


class TestFold2D(unittest.TestCase):
    def mask(self):
        import cv2
        mask = np.zeros((240, 260), np.uint8)
        cv2.fillPoly(mask, [np.int32(SHIRT)], 1)
        return mask

    def test_video_sequence(self):
        mask = self.mask()
        for stage, side in (("video_flat", "right"), ("right_in", "left")):
            step = plan(mask, stage, POINTS)
            self.assertEqual(step["moves"][0]["feature"], side+"_sleeve_tip")
            self.assertIsNone(step["robot_command"])

    def test_stages(self):
        mask = self.mask()
        self.assertEqual(plan(mask, "flat", POINTS)["moves"][0]["to_px"], [100, 55])
        self.assertEqual(plan(mask, "left_in", POINTS)["moves"][0]["to_px"], [100, 55])
        moves = plan(mask, "both_in", POINTS)["moves"]
        self.assertEqual([m["to_px"][0] for m in moves], [60, 140])
        self.assertEqual(moves[0]["to_px"][1], moves[1]["to_px"][1])
        self.assertLess(moves[0]["to_px"][1], 100)

    def test_rejects(self):
        mask = self.mask()
        for stage in ("both_in", "unknown", "finished"):
            with self.assertRaises(ValueError):
                plan(mask, stage, POINTS, False)
        with self.assertRaises(ValueError):
            plan(mask, "flat", {})
        with self.assertRaises(ValueError):
            plan(mask, "flat", {"left_sleeve_tip": [5, 5]})

    def test_diagonal(self):
        np.testing.assert_allclose(reflect([2, 5], [[0, 0], [10, 10]]), [5, 2])

    def test_from_outline(self):
        plan_ = plan_from_outline(SHIRT, POINTS, (200, 200), "flat")
        self.assertTrue(plan_["preview_only"])
        self.assertIsNone(plan_["robot_command"])
        self.assertEqual(plan_["moves"][0]["feature"], "left_sleeve_tip")


class StubDetector:
    def __init__(self, data):
        self.data = data

    def detect(self, frame):
        return dict(self.data)


def stub_data():
    return {"status": "review_candidates", "image_size": [200, 200],
            "candidates_px": dict(POINTS),
            "references_px": {"left_shoulder": [60, 20], "right_shoulder": [140, 20]},
            "collar_px": [100, 30], "rotation_deg": 0.0,
            "objects": [{"category": "short_sleeved_shirt", "confidence": .9,
                         "bbox_xyxy": [20, 20, 180, 180]}],
            "outline_px": SHIRT}


def depth_calibration(size=(200, 200), serial="S"):
    k = [200., 0, 100., 0, 200., 100., 0, 0, 1]
    width, height = size
    intrinsics = {"K": k, "D": [0.] * 5, "distortion_model": "pinhole",
                  "width": width, "height": height}
    return {"serial": serial, "depth": dict(intrinsics), "color": dict(intrinsics),
            "depth_to_color": {"rotation": np.eye(3).reshape(9, order="F").tolist(),
                               "translation": [0., 0., 0.]},
            "depth_scale_m": .001}


def depth_payload(size=(200, 200), millimetres=500):
    width, height = size
    depth = np.full((height, width), millimetres, np.uint16)
    return zlib.compress(depth.astype("<u2").tobytes(), 1)


class Runtime:
    topic = "/site/piper/rgb"


class TestDepth(unittest.TestCase):
    def test_measure_reports_optical_millimetres(self):
        points, raw = measure(stub_data(), depth_payload(), depth_calibration())
        self.assertTrue({"left_sleeve_tip", "right_sleeve_tip", "left_hem",
                         "right_hem", "collar"} <= set(raw))
        self.assertTrue(set(points) >= {"left_sleeve_tip", "right_sleeve_tip"})
        x, y, z = raw["left_sleeve_tip"]
        self.assertAlmostEqual(z, 500, delta=1)
        self.assertAlmostEqual(x, -200, delta=8)
        self.assertAlmostEqual(y, -112.5, delta=8)

    def test_calibration_must_match_color_size(self):
        with self.assertRaisesRegex(ValueError, "color frame size"):
            calibration(depth_calibration(), (320, 240))

    def test_bad_depth_payload(self):
        with self.assertRaises(ValueError):
            measure(stub_data(), zlib.compress(b"short"), depth_calibration())

    def test_stability_requires_three_consistent_samples(self):
        stable = Stability()
        for stamp in (1, 2):
            self.assertEqual(stable.update(stamp, {"collar": [0, 0, 500]}), {})
        self.assertEqual(stable.update(3, {"collar": [0, 0, 500]}),
                         {"collar": [0.0, 0.0, 500.0]})


class TestFrame(unittest.TestCase):
    def test_identity_and_rotation(self):
        self.assertEqual(to_base({"a": [1, 2, 3]}, np.eye(4)), {"a": [1.0, 2.0, 3.0]})
        turn = np.eye(4)
        turn[:3, :3] = [[0, -1, 0], [1, 0, 0], [0, 0, 1]]
        self.assertEqual(to_base({"a": [1, 0, 0]}, turn)["a"], [0.0, 1.0, 0.0])

    def test_millimetre_file_and_serial(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp, "cal.json")
            path.write_text(json.dumps(dict(camera_serial="S", T_base_camera=np.eye(4).tolist())))
            self.assertEqual(to_base({"a": [0, 0, 0]}, load_extrinsics(path, "S"))["a"],
                             [0.0, 0.0, 0.0])
            with self.assertRaises(ValueError):
                load_extrinsics(path, "other")

    def test_rejects_bad_matrix(self):
        for matrix in ([0] * 15, np.diag([2, 1, 1, 1]).tolist()):
            with self.assertRaises(ValueError):
                parse_matrix(matrix)


class TestFold(unittest.TestCase):
    def test_millimetre_order(self):
        points = {"left_sleeve_tip": [-100, 0, 0], "right_sleeve_tip": [100, 0, 0],
                  "left_hem": [-80, -200, 0], "right_hem": [80, -200, 0],
                  "collar": [0, 200, 0]}
        plan_ = plan_folds(points)
        self.assertFalse(plan_["executable"])
        self.assertEqual([s["name"] for s in plan_["steps"]],
                         ["fold_left_sleeve", "fold_right_sleeve", "fold_hem"])

    def test_refuses_incomplete(self):
        with self.assertRaises(ValueError):
            plan_folds({"left_sleeve_tip": [-1, 0, 0]})


class TestPlugin(unittest.TestCase):
    def test_topics(self):
        plugin = GarmentPlugin(Runtime(), stage="flat")
        self.assertEqual(plugin.camera_topic, "/site/piper/camera/live")
        self.assertEqual(plugin.depth_topic, "/site/piper/camera/depth")
        self.assertEqual(plugin.output, "/site/piper/garment_detection/result")

        definition = plugin.get_tools()[0]
        self.assertEqual(definition["name"], "garment_detection")
        self.assertEqual(definition["topic_in"][0]["topic"], "/site/piper/camera/live")

    def test_front_camera_topic_can_be_shared(self):
        plugin = GarmentPlugin(Runtime(), input_topic="/piper_front/piper/camera/live")
        self.assertEqual(plugin.camera_topic, "/piper_front/piper/camera/live")
        self.assertEqual(plugin.output, "/site/piper/garment_detection/result")
        self.assertEqual(plugin.get_tools()[0]["topic_in"][0]["topic"],
                         "/piper_front/piper/camera/live")

    def test_camera_rejected_before_model_load(self):
        plugin = GarmentPlugin(Runtime(), weights=None, stage="flat")
        with self.assertRaisesRegex(ValueError, "实时彩色画面"):
            plugin.dispatch("start", {"action": "start",
                                      "input_topic": "/site/other/camera/live"})

    def test_stage_rejected(self):
        plugin = GarmentPlugin(Runtime(), detector=StubDetector(stub_data()))
        with self.assertRaisesRegex(ValueError, "未知"):
            plugin.dispatch("start", {"action": "start", "stage": "finished"})

    def test_analyze(self):
        import cv2
        plugin = GarmentPlugin(Runtime(), detector=StubDetector(stub_data()))
        plugin.topic = plugin.camera_topic
        ok, jpeg = cv2.imencode(".jpg", np.zeros((200, 200, 3), np.uint8))
        self.assertTrue(ok)
        result = plugin.analyze(jpeg.tobytes(), 123)
        self.assertEqual(result["status"], "review_candidates")
        self.assertEqual(result["units"], "px")
        self.assertTrue(result["review_only"])
        self.assertFalse(result["executable"])
        self.assertNotIn("outline_px", result)
        self.assertTrue(result["fold_plan"]["preview_only"])
        self.assertEqual(result["fold_plan"]["moves"][0]["to_px"], [100, 55])

    def test_analyze_with_depth_and_base(self):
        import cv2
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp, "cal.json")
            path.write_text(json.dumps(dict(camera_serial="S",
                                             T_base_camera=np.eye(4).tolist())))
            plugin = GarmentPlugin(Runtime(), detector=StubDetector(stub_data()),
                                   extrinsics=str(path), base_frame="base_link", stage="left_in")
            plugin.topic = plugin.camera_topic
            ok, jpeg = cv2.imencode(".jpg", np.zeros((200, 200, 3), np.uint8))
            self.assertTrue(ok)
            result = plugin.analyze(jpeg.tobytes(), 1000, depth_payload(),
                                    depth_calibration(), Stability())
        self.assertEqual(result["fold_step_px"]["stage_assumed"], "left_in")
        self.assertEqual(result["fold_step_px"]["moves"][0]["feature"], "right_sleeve_tip")
        self.assertIsNone(result["fold_step_px"]["robot_command"])
        self.assertTrue(result["depth_calibrated"])
        self.assertEqual(result["units"], "mm")
        self.assertAlmostEqual(result["raw_mm"]["collar"][2], 500, delta=1)
        self.assertTrue(result["calibrated"])
        self.assertEqual(result["base_frame"], "base_link")
        self.assertEqual(result["fold_plan"]["frame"], "base_link")
        self.assertFalse(result["fold_plan"]["executable"])

    def test_info_stopped(self):
        info = GarmentPlugin(Runtime(), stage="flat").info()
        self.assertEqual(info["state"], "stopped")
        self.assertFalse(info["depth_available"])
        self.assertFalse(info["depth_calibrated"])
        self.assertFalse(info["executable"])
        self.assertEqual(info["base_frame"], "base_link")

    def test_table_calibration_is_the_monocular_fallback(self):
        import cv2
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp, "table.json")
            path.write_text(json.dumps({"T_pixel_to_base": np.eye(3).tolist(),
                                        "table_z_mm": 12}))
            plugin = GarmentPlugin(Runtime(), detector=StubDetector(stub_data()),
                                   table_calibration=str(path), base_frame="base_link")
            plugin.topic = plugin.camera_topic
            ok, jpeg = cv2.imencode(".jpg", np.zeros((200, 200, 3), np.uint8))
            self.assertTrue(ok)
            result = plugin.analyze(jpeg.tobytes(), 1000)
        self.assertTrue(result["calibrated"])
        self.assertEqual(result["calibration_source"], "table_homography")
        self.assertEqual(result["base_xyz"]["left_sleeve_tip"], [20.0, 55.0, 12.0])
        self.assertEqual(result["fold_plan"]["frame"], "base_link")
        self.assertFalse(result["fold_plan"]["executable"])

    def test_depth_wins_over_table(self):
        import cv2
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp, "table.json")
            path.write_text(json.dumps({"T_pixel_to_base": np.eye(3).tolist(),
                                        "table_z_mm": 12}))
            plugin = GarmentPlugin(Runtime(), detector=StubDetector(stub_data()),
                                   table_calibration=str(path))
            plugin.topic = plugin.camera_topic
            ok, jpeg = cv2.imencode(".jpg", np.zeros((200, 200, 3), np.uint8))
            self.assertTrue(ok)
            result = plugin.analyze(jpeg.tobytes(), 1000, depth_payload(),
                                    depth_calibration(), Stability())
        self.assertTrue(result["depth_calibrated"])
        self.assertNotIn("calibration_source", result)
        self.assertAlmostEqual(result["camera_points_mm"]["left_sleeve_tip"][2], 500, delta=1)

    def test_info_reports_depth_calibration(self):
        class Depth:
            def calibration(self):
                return {"color": {"K": [1.] * 9}, "depth_to_color": {"rotation": [0.] * 9}}
        info = GarmentPlugin(Runtime(), depth=Depth()).info()
        self.assertTrue(info["depth_available"])
        self.assertTrue(info["depth_calibrated"])


class TestMountedWeights(unittest.TestCase):
    def test_missing_weights(self):
        with self.assertRaisesRegex(ValueError, "Missing garment"):
            load_detector(None)

    def test_reject_invalid_checkpoint(self):
        with self.assertRaisesRegex(ValueError, "SHA256 mismatch"):
            load_detector(__file__)


if __name__ == "__main__":
    unittest.main()
