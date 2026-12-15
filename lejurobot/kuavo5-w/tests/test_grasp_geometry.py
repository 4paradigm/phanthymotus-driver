"""Offline tests for grasp_geometry (pure math + optional numpy detector)."""
import unittest

import grasp_geometry as g

try:
    import numpy  # noqa: F401
    HAVE_NUMPY = True
except Exception:
    HAVE_NUMPY = False


class TestValidation(unittest.TestCase):
    def test_vec3(self):
        self.assertEqual(g.vec3([1, 2, 3]), [1.0, 2.0, 3.0])
        self.assertEqual(g.vec3("1,2,3"), [1.0, 2.0, 3.0])
        self.assertEqual(g.vec3("[1, 2, 3]"), [1.0, 2.0, 3.0])
        for bad in ([1, 2], [1, 2, 3, 4], [1, 2, float('nan')], "123", "a,b,c"):
            with self.assertRaises(ValueError):
                g.vec3(bad)

    def test_quat_normalises(self):
        q = g.quat_xyzw([0, 0, 0, 2])
        self.assertAlmostEqual(q[3], 1.0)
        self.assertEqual(g.quat_xyzw("0,0,0,1"), [0.0, 0.0, 0.0, 1.0])
        with self.assertRaises(ValueError):
            g.quat_xyzw([0, 0, 0, 0])

    def test_mat4(self):
        m = g.mat4([[1, 0, 0, 5], [0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]])
        self.assertEqual(g.mat4_apply(m, [0, 0, 0]), [5.0, 0.0, 0.0])
        with self.assertRaises(ValueError):
            g.mat4([[1, 0, 0], [0, 1, 0], [0, 0, 1]])

    def test_dist3(self):
        self.assertAlmostEqual(g.dist3([0, 0, 0], [1, 2, 2]), 3.0)

    def test_quat_angle(self):
        self.assertAlmostEqual(g.quat_angle([0, 0, 0, 1], [0, 0, 0, 1]), 0.0)
        self.assertAlmostEqual(g.quat_angle([0, 0, 0, 1], [0, 0, 1, 0]), 3.14159265, places=4)
        self.assertAlmostEqual(g.quat_angle([0, 0, 0, 1], [0, 0, -1, 0]), 3.14159265, places=4)


class TestPlan(unittest.TestCase):
    def test_box_in_base(self):
        out = g.box_in_base([0, 0, 1.0], [[1, 0, 0, 0.2], [0, 1, 0, -0.1], [0, 0, 1, 0.9], [0, 0, 0, 1]])
        self.assertEqual(out['center_base'], [0.2, -0.1, 1.9])

    def test_quat_from_rpy_zero(self):
        self.assertEqual(g.quat_from_rpy(0, 0, 0), [0.0, 0.0, 0.0, 1.0])


class TestBimanualPlan(unittest.TestCase):
    def test_pair_positions(self):
        poses = g.plan_bimanual_grasp([0.5, 0.0, 0.8], [0.2, 0.3, 0.2], [0, 0, 0, 1], [0, 0, 0, 1],
                                      clamp_axis='y', clearance_m=0.02, pre_clearance_m=0.10,
                                      grasp_z_offset_m=0.0, lift_offset_z=0.1)
        half = 0.15
        self.assertAlmostEqual(poses['grasp']['left']['position'][1], half + 0.02)
        self.assertAlmostEqual(poses['grasp']['right']['position'][1], -(half + 0.02))
        self.assertAlmostEqual(poses['grasp']['left']['position'][2], 0.8)
        self.assertAlmostEqual(poses['pre_grasp']['left']['position'][1], half + 0.02 + 0.10)
        self.assertAlmostEqual(poses['lift']['left']['position'][2], 0.9)
        self.assertEqual(poses['grasp']['left']['quaternion'], [0.0, 0.0, 0.0, 1.0])

    def test_requires_size(self):
        with self.assertRaises(ValueError):
            g.plan_bimanual_grasp([0, 0, 0.8], None, [0, 0, 0, 1], [0, 0, 0, 1])

    def test_bad_axis(self):
        with self.assertRaises(ValueError):
            g.plan_bimanual_grasp([0, 0, 0.8], [0.2, 0.2, 0.2], [0, 0, 0, 1], [0, 0, 0, 1], clamp_axis='w')


class TestClampDir(unittest.TestCase):
    def test_clamp_dir_rotates_positions_and_orientation(self):
        poses = g.plan_bimanual_grasp([0, 0, 0.8], [0.2, 0.2, 0.2], [0, 0, 0, 1], [0, 0, 0, 1],
                                      clamp_dir=[1, 0], clamp_extent=0.2,
                                      clearance_m=0.02, pre_clearance_m=0.1)
        self.assertAlmostEqual(poses['grasp']['left']['position'][0], 0.12, places=6)
        self.assertAlmostEqual(poses['grasp']['right']['position'][0], -0.12, places=6)
        q = poses['grasp']['left']['quaternion']
        self.assertAlmostEqual(q[2], -0.70710678, places=5)
        self.assertAlmostEqual(q[3], 0.70710678, places=5)

    def test_clamp_dir_requires_extent(self):
        with self.assertRaises(ValueError):
            g.plan_bimanual_grasp([0, 0, 0.8], [0.2, 0.2, 0.2], [0, 0, 0, 1], [0, 0, 0, 1], clamp_dir=[1, 0])

    def test_quat_mul_identity(self):
        self.assertEqual(g.quat_mul([0, 0, 0, 1], [0, 0, 0, 1]), [0.0, 0.0, 0.0, 1.0])


@unittest.skipUnless(HAVE_NUMPY, "numpy not installed")
class TestObb(unittest.TestCase):
    def test_rotated_rectangle_short_side(self):
        import math
        import numpy as np
        ang = math.radians(30)
        u = np.array([math.cos(ang), math.sin(ang)])
        v = np.array([-math.sin(ang), math.cos(ang)])
        pts = []
        for a in (-0.2, 0.2):
            for b in (-0.1, 0.1):
                p = u * a + v * b
                pts.append([float(p[0]), float(p[1]), 0.8])
        out = g.obb_base(pts, [[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]])
        self.assertAlmostEqual(out['clamp_extent'], 0.2, delta=0.02)
        d = np.array(out['clamp_dir'])
        self.assertAlmostEqual(abs(float(d @ v)), 1.0, delta=0.05)


@unittest.skipUnless(HAVE_NUMPY, "numpy not installed")
class TestDepthStats(unittest.TestCase):
    def test_stats(self):
        import numpy as np
        w, h = 64, 48
        d = np.full((h, w), 1500, dtype=np.uint16)
        d[10:30, 10:30] = 600
        s = g.depth_stats(d, w, h, roi=[0, 0, 32, 24], grid=(3, 4))
        self.assertGreater(s['full']['valid'], 0)
        self.assertAlmostEqual(s['full']['median_m'], 1.5, delta=0.5)
        self.assertEqual(s['roi']['box'], [0, 0, 32, 24])
        self.assertEqual(len(s['grid']['blocks']), 3)
        self.assertEqual(len(s['grid']['blocks'][0]['median_m']), 4)


@unittest.skipUnless(HAVE_NUMPY, "numpy not installed")
class TestDepthDetector(unittest.TestCase):
    def _scene(self):
        import numpy as np
        w, h = 64, 48
        depth = np.full((h, w), 1500, dtype=np.uint16)  # table/background 1.5 m
        depth[15:36, 20:45] = 600                        # box top closer at 0.6 m
        K = [60.0, 0.0, 32.0, 0.0, 60.0, 24.0, 0.0, 0.0, 1.0]
        return depth, w, h, K

    def test_detects_box(self):
        depth, w, h, K = self._scene()
        det = g.detect_box_depth(depth, w, h, K, table_z_m=1.5, above_table_m=(0.05, 1.0))
        self.assertIsNotNone(det)
        self.assertAlmostEqual(det['center_camera'][2], 0.6, places=2)
        self.assertGreater(det['pixels'], 400)
        # box spans 24 px wide at 0.6 m, fx=60 -> ~0.25 m
        self.assertAlmostEqual(det['size'][0], 0.25, delta=0.03)

    def test_no_object(self):
        depth, w, h, K = self._scene()
        det = g.detect_box_depth(depth, w, h, K, table_z_m=1.5, above_table_m=(0.05, 0.2))
        self.assertIsNone(det)


if __name__ == "__main__":
    unittest.main()
