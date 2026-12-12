"""Offline staged geometry and approach regression tests."""
from pathlib import Path
import sys
import unittest

import numpy as np
import pinocchio as pin

DRIVER = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(DRIVER), str(DRIVER.parent.parent)]
from arm_ik import CENTER_FRAMES, fk
from arm_collision import PantherCollision
from arm_staged import ARM_JOINTS, plan_staged
from contracts import parse_joint_limits


class StagedTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.urdf = (DRIVER / "resource/panther.urdf").read_text()
        try:
            PantherCollision(cls.urdf)
        except ValueError as exc:
            if not str(exc).startswith("Panther collision mesh missing:"):
                raise
            raise unittest.SkipTest(str(exc)) from exc
        cls.neutral = dict.fromkeys(ARM_JOINTS["left"] + ARM_JOINTS["right"], 0.)

    def request(self, side, **overrides):
        return dict(dict(urdf=self.urdf, side=side, collision_joints_rad=self.neutral,
                         lifting_m=.8, lifting_limits_m=[0., .8], max_step_deg=15,
                         limits=parse_joint_limits(self.urdf), box_min=[-.2, -.45, 0.],
                         box_max=[.88, .45, 1.2], approach_m=.06,
                         collision={"floor_z_m": 0., "clearance_m": .02}), **overrides)

    def axes(self, side, arm, height):
        model = pin.buildModelFromXML(self.urdf)
        data = model.createData()
        q = pin.neutral(model)
        for name, value in {**dict(zip(ARM_JOINTS[side], arm)), "body_joint": height}.items():
            q[model.joints[model.getJointId(name)].idx_q] = value
        pin.framesForwardKinematics(model, data, q)
        connector, a, b = [data.oMf[model.getFrameId(name)] for name in CENTER_FRAMES[side]]
        closing = a.translation - b.translation
        return closing / np.linalg.norm(closing), -connector.rotation[:, 2]

    def test_home_rises_to_sdk_maximum_and_aligns_fingers(self):
        for side, sign in (("left", 1), ("right", -1)):
            with self.subTest(side=side):
                request = self.request(side, mode="return", lifting_m=.6, target_lifting_m=.8,
                                       target_joints_rad=[0, 0, 0, 0, 0, sign*np.pi/2, 0, 0])
                plan = plan_staged(request)
                self.assertEqual([s["type"] for s in plan["stages"]], ["lift", "arm"])
                self.assertEqual(plan["stages"][0]["lifting_m"], .8)
                arm = plan["stages"][1]["positions_rad"][-1]
                closing, approach = self.axes(side, arm, .8)
                self.assertGreater(abs(closing[0]), .999)
                self.assertLess(approach[2], -.999)

    def test_low_target_selects_a_feasible_lift_height(self):
        for side, sign in (("left", 1), ("right", -1)):
            with self.subTest(side=side):
                request = self.request(side, mode="move", lifting_m=.8,
                                       target_position=[.24, sign*.33, .44])
                plan = plan_staged(request)
                self.assertLess(plan["lifting_m"], .8)
                self.assertEqual(plan["stages"][0]["type"], "lift")

    def test_move_from_downward_pose_follows_vertical_final_approach(self):
        for side, sign in (("left", 1), ("right", -1)):
            with self.subTest(side=side):
                target = [.25, sign*.31, .71]
                request = self.request(side, mode="move", lifting_limits_m=[.8, .8], target_position=target)
                path = plan_staged(request)["stages"][-1]["positions_rad"]
                previous = np.zeros(8)
                for point in path:
                    self.assertLessEqual(np.max(np.abs(point - previous)), np.deg2rad(15) + 1e-8)
                    previous = np.asarray(point)
                zs = []
                for point in path[-4:]:
                    measured = {**self.neutral, **dict(zip(ARM_JOINTS[side], point))}
                    x, y, z = fk(dict(request, measured=measured))["position"]
                    np.testing.assert_allclose([x, y], target[:2], atol=.002)
                    zs.append(z)
                self.assertTrue(all(a > b for a, b in zip(zs, zs[1:])))
                self.assertAlmostEqual(zs[-1], target[2], delta=.002)
                closing, approach = self.axes(side, path[-1], .8)
                self.assertGreater(abs(closing[0]), .999)
                self.assertLess(approach[2], -.999)


if __name__ == "__main__":
    unittest.main()
