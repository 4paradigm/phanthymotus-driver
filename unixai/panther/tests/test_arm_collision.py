"""Offline tests for the provisional collision envelopes (no ROS)."""
from pathlib import Path
import sys
import unittest

DRIVER = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(DRIVER))
sys.path.insert(0, str(DRIVER.parent.parent))
from arm_collision import ARM_JOINTS, PantherCollision
from arm_ik import plan_joints
from contracts import parse_joint_limits


class CollisionTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.urdf = (DRIVER / "resource/panther.urdf").read_text()
        cls.checker = PantherCollision(cls.urdf)
        cls.names = ARM_JOINTS["left"] + ARM_JOINTS["right"]
        cls.neutral = dict.fromkeys(cls.names, 0.0)

    def test_lift_checks_both_arms_against_floor_and_base(self):
        self.checker.check_path(self.neutral, .6, [{"joints_rad": self.neutral, "lifting_m": .8}])
        with self.assertRaisesRegex(ValueError, r"segment 1 sample .* / (base|floor)"):
            self.checker.check_path(self.neutral, .8, [{"joints_rad": self.neutral, "lifting_m": 0.0}])
        with self.assertRaisesRegex(ValueError, r" / floor"):
            self.checker.check_state(self.neutral, 0.0)

    def test_interarm_overlap(self):
        pose = [.274, -.396, 1.34, -.425, -.292, 1.71, .241, -.416,
                -.355, -.842, -.077, 2.109, -2.211, 2.495, .172, .593]
        with self.assertRaisesRegex(ValueError, r"left:0 / right:gripper"):
            self.checker.check_state(dict(zip(self.names, pose)), .8)

    def test_clear_endpoints_can_have_colliding_interpolation(self):
        start = [-.149, .441, .457, -.012, -1.902, -.799, -.522, .041]
        goal = [-.588, .708, .451, -1.954, -1.827, -.846, -.254, .577]
        a = {**self.neutral, **dict(zip(ARM_JOINTS["left"], start))}
        b = {**self.neutral, **dict(zip(ARM_JOINTS["left"], goal))}
        self.checker.check_state(a, .8)
        self.checker.check_state(b, .8)
        with self.assertRaisesRegex(ValueError, r"segment 1 sample .*/.*collision clearance"):
            self.checker.check_path(a, .8, [{"joints_rad": b, "lifting_m": .8}])
        request = dict(urdf=self.urdf, side="left", measured=a, lifting_m=.8,
                       limits=parse_joint_limits(self.urdf), box_min=[-3.] * 3, box_max=[3.] * 3,
                       max_step_deg=15, target_joints_rad=goal,
                       collision={"floor_z_m": 0., "clearance_m": .02}, collision_joints_rad=a)
        with self.assertRaisesRegex(ValueError, "collision clearance"):
            plan_joints(request)

    def test_rejects_missing_feedback_and_unsynchronized_motion(self):
        with self.assertRaisesRegex(ValueError, "joint_ra7"):
            self.checker.check_state(dict.fromkeys(self.names[:-1], 0.0), .8)
        goal = dict(self.neutral, joint_la0=.01)
        with self.assertRaisesRegex(ValueError, "mixes arm and lift motion"):
            self.checker.check_path(self.neutral, .6, [{"joints_rad": goal, "lifting_m": .8}])


if __name__ == "__main__":
    unittest.main()
