"""Host-side solver tests using synthetic projections only."""

import sys
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch

import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
try:
    import cv2
    import numpy as np
except ImportError:
    cv2 = None
else:
    import calibrate_rgb
    from camera_calibration import load_calibration


@unittest.skipIf(cv2 is None, "needs OpenCV and NumPy")
class CheckerboardTest(unittest.TestCase):
    def test_fit_and_reject_bad_held_out_pose(self):
        k = np.array([[460., 0, 320], [0, 465., 232], [0, 0, 1]])
        grid = np.zeros((54, 3), np.float32)
        grid[:, :2] = np.mgrid[:9, :6].T.reshape(-1, 2) * 25.
        views = []
        for x in range(-2, 3):
            for y in range(-2, 3):
                rotation = np.array([0.18 * y, 0.2 * x, 0.05 * (x + y)])
                translation = np.array([-100. + x * 55., -62.5 + y * 42., 435.])
                corners, _ = cv2.projectPoints(grid, rotation, translation, k, None)
                views.append(corners.reshape(-1, 2))
        doc = calibrate_rgb.fit(views, (640, 464), (9, 6), 25.)
        with TemporaryDirectory() as tmp:
            path = Path(tmp) / "calibration.yaml"
            path.write_text(yaml.safe_dump(doc))
            calibrated, status = load_calibration(path)
            self.assertEqual(status, "loaded")
            np.testing.assert_allclose(calibrated["camera_matrix"]["data"], k.ravel(), atol=0.1)
            np.testing.assert_allclose(calibrated["distortion_coefficients"]["data"], 0, atol=0.001)
            self.assertEqual(calibrated["distortion_model"], "plumb_bob")
            self.assertEqual((calibrated["image_width"], calibrated["image_height"]), (640, 464))
        views[0][0] += 20
        with self.assertRaisesRegex(ValueError, "worst_test_rms_px"):
            calibrate_rgb.fit(views, (640, 464), (9, 6), 25.)

    def test_live_capture_ignores_repeats_and_rejects_size_change(self):
        pattern = np.indices((7, 10)).sum(axis=0) % 2
        board = np.pad(np.kron(pattern, np.ones((32, 32), np.uint8)) * 255, 32,
                       constant_values=255).astype(np.uint8)
        jpeg = cv2.imencode(".jpg", board)[1].tobytes()
        other = cv2.imencode(".jpg", board[:-2])[1].tobytes()
        with TemporaryDirectory() as tmp, patch.object(calibrate_rgb, "capture", return_value=[jpeg, jpeg, other]) as source:
            folder = Path(tmp) / "views"
            with self.assertRaisesRegex(ValueError, "Mixed resolutions"):
                calibrate_rgb.collect(folder, (9, 6), True, topic="/other_q1/camera_rgb")
            source.assert_called_once_with("/other_q1/camera_rgb")
            self.assertEqual([p.read_bytes() for p in folder.iterdir()], [jpeg])
