import unittest
from agilex.piper.trajectory import arm
from agilex.piper.trajectory.path import plan


class TestArm(unittest.TestCase):
    def test_tracking(self):
        points=plan()
        keys=arm.trajectory(points)
        self.assertEqual(keys[0],keys[-1])
        for series,(low,high,_) in zip(zip(*keys),arm.LIMITS):
            self.assertGreater(max(series)-min(series),.05)
            self.assertTrue(low<=min(series)<=max(series)<=high)
        errors=[]
        for i in range(0,10001,10):
            pose=arm.sample(keys,i,10000)
            errors.append(arm.dist(pose['fk_xyz_mm'],points[i]))
        self.assertLess(max(errors),.15)
        print('Peak sampled FK error (mm)',max(errors))

    def test_unreachable(self):
        with self.assertRaises(ValueError):
            arm.inverse((3000,0,0),arm.HOME)

    def test_centres(self):
        for w,h in [(40,60),(96,145),(10,10)]:
            keys=arm.trajectory(plan(w,h,20))
            self.assertLess(arm.dist(arm.tip(arm.fk(keys[125])[-1]),arm.CENTER),.01)
