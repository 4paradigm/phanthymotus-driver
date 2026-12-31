"""Unit 030 camera geometry, independently replayed from factory records."""
import math
import unittest

from head_calibration import GROUND_OFFSET_M, head_matrix, matches_head_optics


class HeadCalibrationTests(unittest.TestCase):
    def test_native_profile_only(self):
        # K and D rounded as in the original hand-eye calibration files.
        raw = dict(header={'frame_id': 'head_front_rgbd_color_frame'}, width=640, height=360,
                   k=[346.181, 0, 322.866, 0, 346.135, 180.64, 0, 0, 1],
                   d=[.00529156, -.0444696, .000118237, .000207309, .0309481, 0, 0, 0])
        self.assertTrue(matches_head_optics(raw))
        for key in raw:
            self.assertFalse(matches_head_optics({k: v for k, v in raw.items() if k != key}))
        for change in [dict(header={'frame_id': 'wrist_left_rgbd_color_frame'}),
                       dict(height=480), dict(width=640.), dict(header=None),
                       dict(k=[347.] + raw['k'][1:]), dict(k=raw['k'][:-1] + [True]),
                       dict(k=[math.nan] + raw['k'][1:]), dict(d=raw['d'][:-1]),
                       dict(d=[0.] * 8), dict(d=[math.inf] + raw['d'][1:])]:
            with self.subTest(change=change):
                self.assertFalse(matches_head_optics({**raw, **change}))
        self.assertFalse(matches_head_optics(None))

    def test_measured_lift_and_optical_axes(self):
        matrix = head_matrix(.3799990117549896)
        self.assertAlmostEqual(GROUND_OFFSET_M, .0292)
        expected = [
            [.0096867069, -.6714858154, .7409540926, .1833799568],
            [-.9999413575, -.0100930885, .0039257130, .0092681068],
            [.0048424546, -.7409486684, -.6715442066, 1.5865383981],
            [0., 0., 0., 1.],
        ]
        self.assertEqual([len(row) for row in matrix], [4]*4)
        for row, target in zip(matrix, expected):
            for value, reference in zip(row, target):
                self.assertAlmostEqual(value, reference, places=9)
        # Optical forward points down and ahead. Image right is body right.
        self.assertAlmostEqual(math.degrees(math.asin(-matrix[2][2])), 42.18636, places=5)
        self.assertLess(matrix[1][0], -.999)

    def test_lift_changes_height_only(self):
        low = head_matrix(-.35)
        high = head_matrix(.4)
        self.assertAlmostEqual(high[2][3] - low[2][3], .75)
        low[2][3] = high[2][3]
        self.assertEqual(low, high)
        for pos in (-.350001, .400001):
            self.assertTrue(math.isfinite(head_matrix(pos)[2][3]))
        for pos in (None, False, True, math.nan, math.inf, -math.inf, '0.1', -.35002, .40002):
            with self.subTest(pos=pos), self.assertRaisesRegex(ValueError, 'head_lift_invalid'):
                head_matrix(pos)
