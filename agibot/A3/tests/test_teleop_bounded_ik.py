"""使用 A3 URDF 和离线求解进程验证单次握紧期间的目标范围。"""

import importlib.util
import math
import sys
import unittest
from pathlib import Path
from unittest.mock import Mock, patch


DRIVER_DIR = Path(__file__).resolve().parents[1]
for path in (DRIVER_DIR.parents[1], DRIVER_DIR):
    if str(path) not in sys.path:
        sys.path.insert(0, str(path))

from teleop_motion import ArmFollower, Pose
from teleop_solver import ArmIKProcess
from teleop_trajectory import TargetLimit

HAS_NUMPY = importlib.util.find_spec("numpy") is not None
if HAS_NUMPY:
    import numpy as np

    from device import ARM_JOINTS, ARM_JOINT_LIMITS, _joint_limit
    from teleop_kinematics import DualArmKinematics, _rotation_error


def yaw(angle):
    return 0., 0., math.sin(angle / 2), math.cos(angle / 2)


@unittest.skipUnless(HAS_NUMPY, "需要 A3 镜像中的 NumPy")
class BoundedIKTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.path = DRIVER_DIR / "resource" / "a3_ultra.urdf"
        cls.limits = {name: _joint_limit(name, ARM_JOINT_LIMITS)
                      for names in ARM_JOINTS.values() for name in names}
        cls.model = DualArmKinematics(cls.path, ARM_JOINTS, cls.limits)
        cls.origin = {side: (0.1, roll, 0.05, 0.5, 0., -0.1, 0.1)
                      for side, roll in (("left", 0.3), ("right", -0.3))}

    def targets(self, left=0., right=0.):
        return {side: self.model.target(self.model.chains[side].forward(self.origin[side]),
                                         Pose((0., 0., z), yaw(0.)), np.eye(3))
                for side, z in (("left", left), ("right", right))}

    def test_workspace_boundary_roundoff_and_values_beyond_it(self):
        wrist = self.targets()["left"]
        alignment = self.model.alignment(yaw(.007))
        for distance, angle in ((.24, .35), (.240001, .35), (.24, .350001)):
            with self.subTest(distance=distance, angle=angle):
                delta = Pose((distance, 0., 0.), yaw(-.89 + angle)).relative_to(Pose((0., 0., 0.), yaw(-.89)))
                if distance == .24 and angle == .35:
                    self.model.target(wrist, delta, alignment)
                    continue
                with self.assertRaisesRegex(TargetLimit, "^teleop_workspace_exceeded$") as error:
                    self.model.target(wrist, delta, alignment)
                details = error.exception.details
                self.assertAlmostEqual(details["translation_m"], distance / 2)
                self.assertAlmostEqual(details["rotation_rad"], angle)
                self.assertEqual((details["max_translation_m"], details["max_rotation_rad"]), (.12, .35))

    def assert_valid_left_solution(self, target, solution):
        chain = self.model.chains["left"]
        self.assertTrue(np.all(chain.lower <= solution) and np.all(solution <= chain.upper))
        self.assertLessEqual(max(abs(q - q0) for q, q0 in zip(solution, self.origin["left"])), .4 + 1e-12)
        position, rotation = chain.forward(solution)
        self.assertLessEqual(np.linalg.norm(target[0] - position), .004)
        self.assertLessEqual(np.linalg.norm(_rotation_error(target[1], rotation)), .025)

    def test_roundoff_at_elbow_boundary_and_bounded_solution_for_118_mm_controller_motion(self):
        chain = self.model.chains["left"]
        origin = self.origin["left"]
        for height in (.112, .118):
            with self.subTest(height=height):
                target = self.targets(left=height)["left"]
                raw = chain.inverse(target, origin)
                if height == .112:
                    self.assertAlmostEqual(origin[3] - raw[3], .4)
                else:
                    self.assertGreater(origin[3] - raw[3], .41)
                with patch.object(chain, "_forward", wraps=chain._forward) as forward:
                    solution = chain.inverse(target, origin, origin=origin)
                    self.assertLessEqual(forward.call_count, 13)
                self.assert_valid_left_solution(target, solution)

    def test_feedback_is_seed_but_excursion_is_measured_from_the_original_grip(self):
        chain = self.model.chains["left"]
        origin = self.origin["left"]
        seed = [*origin]
        seed[3] += .08
        target = self.targets(left=-.082)["left"]
        unbounded = chain.inverse(target, seed)
        self.assertLess(abs(unbounded[3] - seed[3]), .4)
        with self.assertRaisesRegex(TargetLimit, "^joint_excursion_exceeded$") as error:
            chain.inverse(target, seed, origin=origin)
        self.assertEqual(error.exception.details, {"joint_index": 3, "excursion_rad": abs(unbounded[3] - origin[3]),
                                                   "max_excursion_rad": .4})

    def test_workspace_limit_does_not_mask_feedback_just_outside_the_other_arms_hard_limit(self):
        robot = Mock()
        follower = ArmFollower(self.model, ARM_JOINTS, robot)
        frame = {name: {"position": [0., 0., 0.], "orientation_xyzw": yaw(0.)}
                 for name in ("left", "right", "head_reference")}
        upper = float(self.model.chains["right"].upper[0])
        origin = {**self.origin, "right": (upper - .01, *self.origin["right"][1:])}
        ref = follower._make_reference(frame, origin)
        frame["left"]["orientation_xyzw"] = yaw(.36)
        with self.assertRaisesRegex(TargetLimit, "^teleop_workspace_exceeded$"):
            follower._targets(1, frame, ref, origin)
        feedback = {**origin, "right": (upper + .01, *origin["right"][1:])}
        with self.assertRaisesRegex(ValueError, "^joint_feedback_out_of_limits$"):
            follower._targets(1, frame, ref, feedback)

    def test_bad_feedback_or_origin_is_never_projected_into_range(self):
        chain = self.model.chains["left"]
        origin = self.origin["left"]
        target = self.targets()["left"]
        for bad in ((100.,) * 7, (math.nan,) * 7, (0.,)):
            for seed, reference in ((bad, origin), (origin, bad)):
                with self.assertRaisesRegex(ValueError, "^joint_feedback_out_of_limits$"):
                    chain.inverse(target, seed, origin=reference)

    def test_invalid_controller_pose_is_not_a_recoverable_limit(self):
        wrist = self.targets()["left"]
        for delta in (Pose((math.nan, 0., 0.), yaw(0.)), Pose((.26, 0., 0.), (0., 0., 0., math.nan))):
            with self.assertRaisesRegex(ValueError, "^arm_target_unavailable$"):
                self.model.target(wrist, delta, np.eye(3))

    def test_worker_preserves_side_and_prioritizes_real_failures_over_limits(self):
        worker = ArmIKProcess(self.path, ARM_JOINTS, self.limits)
        self.addCleanup(worker.close)
        worker.start()
        for seq, side in enumerate(("left", "right")):
            with self.assertRaisesRegex(TargetLimit, "^joint_excursion_exceeded$") as error:
                worker.solve(1, seq, self.targets(**{side: -.082}), self.origin, origin=self.origin)
            details = error.exception.details
            self.assertEqual((details["side"], details["joint_index"]), (side, 3))
            self.assertGreater(details["excursion_rad"], details["max_excursion_rad"])
        with self.assertRaisesRegex(RuntimeError, "^joint_feedback_out_of_limits$"):
            worker.solve(1, 2, self.targets(left=-.082), {**self.origin, "right": [100.] * 7}, origin=self.origin)
        with self.assertRaisesRegex(RuntimeError, "^arm_ik_unreachable$"):
            worker.solve(1, 3, self.targets(left=-.082, right=-.16), self.origin, origin=self.origin)
        targets = self.targets(left=.118)
        joints = worker.solve(1, 4, targets, self.origin, origin=self.origin)
        self.assert_valid_left_solution(targets["left"], joints["left"])

    def test_malformed_limit_reply_is_a_channel_failure(self):
        valid = {"side": "left", "joint_index": 3, "excursion_rad": .42, "max_excursion_rad": .4}
        for change in ({"side": "unknown"}, {"joint_index": True}, {"joint_index": 7}, {"excursion_rad": math.nan},
                       {"excursion_rad": .4}, {"excursion_rad": 100.}, {"max_excursion_rad": .8}):
            worker = ArmIKProcess(self.path, ARM_JOINTS, self.limits)
            worker._socket = Mock()
            reply = {"key": [1, 2], "error": "joint_excursion_exceeded", "details": {**valid, **change}}
            with self.subTest(change=change), patch("teleop_solver.receive", return_value=reply):
                with self.assertRaisesRegex(RuntimeError, "^ik_worker_failed$"):
                    worker.solve(1, 2, self.targets(), self.origin, origin=self.origin)
                self.assertIsNone(worker._socket)


if __name__ == "__main__":
    unittest.main()
