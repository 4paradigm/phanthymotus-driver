"""Pure decision tests for camera/audio speaker tracking."""
import sys
import unittest
from pathlib import Path

REPO = Path(__file__).resolve().parents[3]
Q1 = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO))
sys.path.insert(0, str(Q1))

from speaker_turn import choose_face


class FaceSelectionTests(unittest.TestCase):
    def test_center_face_has_priority(self):
        self.assertEqual(choose_face((0.12, 0.48, 0.88), "left"), 0.48)

    def test_single_face_on_calibrated_side(self):
        self.assertEqual(choose_face((0.2,), "left"), 0.2)
        self.assertEqual(choose_face((0.8,), "right"), 0.8)

    def test_ambiguous_faces_on_side_are_rejected(self):
        self.assertIsNone(choose_face((0.15, 0.28), "left"))
        self.assertIsNone(choose_face((0.72, 0.9), "right"))

    def test_opposite_side_face_is_not_followed(self):
        self.assertIsNone(choose_face((0.8,), "left"))
        self.assertIsNone(choose_face((0.2,), "right"))

    def test_empty_and_unknown_side(self):
        self.assertIsNone(choose_face((), "left"))
        self.assertIsNone(choose_face((0.5,), "unknown"))


if __name__ == "__main__":
    unittest.main()
