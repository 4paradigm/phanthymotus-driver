import unittest
from franka.fr3.garment_detection import inspect_outline


class TestGarment(unittest.TestCase):
    shirt = [[60,20],[140,20],[180,40],[180,70],[140,70],[140,180],
             [60,180],[60,70],[20,70],[20,40]]

    def test_flat(self):
        result = inspect_outline(self.shirt, 200, 200)
        self.assertEqual(result["candidates_px"]["right_hem"], [140,180])
        self.assertEqual(result["candidates_px"]["left_sleeve_tip"][0], 20)

    def test_crop(self):
        result = inspect_outline(self.shirt, 200, 181)
        self.assertEqual(result["edges"], ["bottom"])
        self.assertNotIn("candidates_px", result)

    def test_missing(self):
        self.assertEqual(inspect_outline([], 200, 200)["status"], "invalid_mask")

    def test_rectangle(self):
        self.assertEqual(inspect_outline([[20,20],[180,20],[180,180],[20,180]],200,200)["status"], "ambiguous_shape")

    def test_shoulder_reference(self):
        result = inspect_outline(self.shirt[::-1], 200, 200)
        self.assertEqual(result["references_px"]["left_shoulder"], [60, 20])
        x, y = result["candidates_px"]["left_sleeve_tip"]
        self.assertEqual(x, 20)
        self.assertAlmostEqual(y, 55, delta=2)

    def test_one_sleeve_hidden(self):
        partial = [[60,20],[140,20],[180,40],[180,70],[140,70],[140,180],[60,180]]
        self.assertEqual(inspect_outline(partial, 200, 200)["status"], "ambiguous_shape")


    def test_slanted_cuff(self):
        shirt = [pt[:] for pt in self.shirt]
        shirt[-2] = [38, 70]
        result = inspect_outline(shirt, 200, 200)
        self.assertEqual(result["candidates_px"]["left_sleeve_tip"][1], 55)

    def test_remove_island(self):
        from franka.fr3.garment_detection import main_outline
        outline = self.shirt[:7] + [[60,120],[20,120],[20,145],[40,145],
                                   [40,120],[20,120],[60,120]] + self.shirt[7:]
        clean = main_outline(outline, 200, 200)
        self.assertFalse(any(x < 50 and y > 100 for x, y in clean))
        self.assertEqual(inspect_outline(clean, 200, 200)["status"], "review_candidates")

    def test_underarms_without_neck(self):
        from franka.fr3.garment_detection import extra_landmarks
        refs = inspect_outline(self.shirt, 200, 200)["references_px"]
        extra, notch = extra_landmarks(self.shirt, refs)
        self.assertEqual(extra, {"left_armpit": [60,70], "right_armpit": [140,70]})
        self.assertIsNone(notch)

    def test_missing_seam(self):
        import numpy as np
        from franka.fr3.garment_detection import collar_center
        self.assertIsNone(collar_center(np.zeros((200,200,3), np.uint8), [100,20], 160))


class TestMountedWeights(unittest.TestCase):
    def test_missing_weights(self):
        from franka.fr3.garment_plugin import load_detector
        with self.assertRaisesRegex(ValueError, "Missing garment"):
            load_detector(None)

    def test_reject_invalid_checkpoint(self):
        from franka.fr3.garment_plugin import load_detector
        with self.assertRaisesRegex(ValueError, "SHA256 mismatch"):
            load_detector(__file__)
