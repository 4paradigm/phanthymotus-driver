from pathlib import Path
import unittest

import numpy as np
from scipy.spatial.transform import Rotation

from vision2pose.control import FollowSession
from vision2pose.feedback import G1_MOTORS, JointFeedback
from vision2pose.motion import JOINTS, align, unit
from common.pose_observation import OBSERVATION_SCHEMA, SIDES
from vision2pose.kinematics import G1Kinematics

MODEL = Path(__file__).resolve().parents[1] / "resource/g1_23dof.urdf"


class FollowTest(unittest.TestCase):
    def setUp(self):
        self.robot = G1Kinematics(MODEL)
        self.session = FollowSession(self.robot)
        self.session.bind(True)
        self.reference = self.robot.target.copy()

    def observation(self, captured, target=None, track=1):
        target = self.reference if target is None else target
        yaw = target[0] - self.reference[0]
        torso = Rotation.from_rotvec(np.array([0, 0, yaw]))
        body = np.zeros((33, 3))
        body[23:25] = [[0, 0.15, 0], [0, -0.15, 0]]
        body[11:13] = torso.apply([[0, 0.20, 0.50], [0, -0.20, 0.50]])
        hands = {}
        for index, side in enumerate(SIDES):
            upper, forearm = self.robot.arm_directions(side, target)
            _, base_forearm = self.robot.arm_directions(side, self.reference)
            lateral = np.array([0, 1, 0])
            base_palm = unit(lateral - np.dot(lateral, base_forearm) * base_forearm)
            palm = align(base_forearm, forearm).apply(base_palm)
            roll_idx = self.robot.arm_indices[side][4]
            roll = (target[roll_idx] - self.reference[roll_idx]) * self.robot.wrist_sign[side]
            palm = Rotation.from_rotvec(roll * forearm).apply(palm)
            body[13 + index] = body[11 + index] + 0.28 * torso.apply(upper)
            body[15 + index] = body[13 + index] + 0.25 * torso.apply(forearm)
            hand = np.zeros((21, 3))
            hand[5] = 0.03 * torso.apply(palm)
            hand[17] = -hand[5]
            hands[side] = hand.tolist()
        return {"schema": OBSERVATION_SCHEMA, "capture_time_s": captured, "valid": True,
                "body": body.tolist(), "hands": hands, "track_id": track}

    def begin(self, stamp=10.):
        self.session.observe(self.observation(stamp), stamp)
        self.session.calibrate(stamp)
        self.session.follow(stamp)

    def test_targets_follow_both_arms_and_waist_from_urdf(self):
        self.begin()
        desired = self.reference + np.array([.20, -.15, .1, .08, .25, .22,
                                              -.09, -.10, -.08, .20, -.18])
        for i in range(1, 61):
            stamp = 10 + i * .02
            if i == 1 or not i % 5:
                self.session.observe(self.observation(stamp, desired), stamp)
            self.session.tick(stamp, .02)
        command = self.session.command(stamp)
        self.assertEqual(command["joint_names"], list(JOINTS))
        np.testing.assert_allclose(self.robot.target[[0, 5, 10]], desired[[0, 5, 10]], atol=.04)
        for side in SIDES:
            np.testing.assert_allclose(self.robot.arm_directions(side, self.robot.target),
                                       self.robot.arm_directions(side, desired), atol=.06)

    def test_loss_pauses_then_requires_explicit_resume(self):
        self.begin()
        self.session.observe({"schema": OBSERVATION_SCHEMA, "capture_time_s": 10.1,
                              "valid": False, "reason": "upper_body_occluded"}, 10.1)
        self.assertEqual(self.session.state, "paused")
        self.assertIsNone(self.session.command(10.1))
        self.session.observe(self.observation(10.2), 10.2)
        self.assertIsNone(self.session.command(10.2))
        self.session.follow(10.2)
        self.session.tick(11., 0.02)
        self.assertEqual(self.session.reason, "input_stale")

    def test_follow_accepts_body_when_both_palms_drop_after_calibration(self):
        self.session.observe(self.observation(10.0), 10.0)
        self.session.calibrate(10.0)
        frame = self.observation(10.1)
        frame["hands"].clear()
        self.session.observe(frame, 10.1)
        self.session.follow(10.1)
        self.assertEqual(self.session.status(10.1)["missing_palms"], ["left", "right"])
        self.assertIsNotNone(self.session.command(10.1))

    def test_missing_palm_holds_only_its_wrist_until_recovery(self):
        self.begin()
        desired = self.reference + np.array(
            [0.2, 0, 0, 0, 0.25, 0.34, 0, 0, 0, 0.25, 0.29]
        )
        for step in range(1, 41):
            stamp = 10 + step * 0.02
            frame = self.observation(stamp, desired)
            del frame["hands"]["left"]
            self.session.observe(frame, stamp)
            self.session.tick(stamp, 0.02)
        self.assertEqual(self.session.state, "following")
        self.assertEqual(self.session.status(stamp)["missing_palms"], ["left"])
        self.assertAlmostEqual(self.robot.target[5], self.reference[5])
        self.assertGreater(self.robot.target[10], self.reference[10] + 0.20)
        self.assertGreater(self.robot.target[0], self.reference[0] + 0.15)
        self.assertGreater(self.robot.target[4], self.reference[4] + 0.17)
        self.assertGreater(self.robot.target[9], self.reference[9] + 0.17)

        stamp += 0.02
        self.session.observe(self.observation(stamp, desired), stamp)
        self.session.tick(stamp, 0.02)
        self.assertEqual(self.session.status(stamp)["missing_palms"], [])
        self.assertGreater(self.robot.target[5], self.reference[5])
        self.assertLessEqual(self.robot.target[5] - self.reference[5], 0.02 + 1e-9)

    def test_wrist_is_optional_and_can_be_completed_separately(self):
        frame = self.observation(10.0)
        del frame["hands"]["right"]
        self.session.observe(frame, 10.0)
        self.session.calibrate(10.0)
        self.assertEqual(self.session.status(10.0)["uncalibrated_wrists"], ["right"])
        self.session.follow(10.0)
        self.session.observe(self.observation(10.1), 10.1)
        self.session.tick(10.1, .02)
        with self.assertRaises(ValueError):
            self.session.calibrate_wrists(10.1)
        self.session.pause("operator_pause")
        original = self.session.retarget.baseline
        self.session.calibrate_wrists(10.1)
        self.assertIs(self.session.retarget.baseline, original)
        self.assertEqual(self.session.status(10.1)["uncalibrated_wrists"], [])

    def test_recent_body_for_calibration_only(self):
        self.session.observe(self.observation(10), 10)
        self.session.observe({"schema": OBSERVATION_SCHEMA, "capture_time_s": 10.1,
                              "valid": False, "reason": "upper_body_occluded", "track_id": 1}, 10.1)
        self.session.calibrate(10.1)
        with self.assertRaises(ValueError):
            self.session.follow(10.1)
        with self.assertRaises(ValueError):
            self.session.calibrate(10.6)

    def test_g1_read_only_feedback(self):
        feedback = JointFeedback()
        self.session.feedback = feedback
        self.session.observe(self.observation(10), 10)
        with self.assertRaisesRegex(ValueError, "反馈"):
            self.session.calibrate(10)
        measured = self.reference.copy()
        measured[0] += .12
        feedback.observe({"joints": [{"idx": idx, "q": q, "dq": 0.0}
                                     for idx, q in zip(G1_MOTORS, measured)]}, 10)
        self.session.calibrate(10)
        np.testing.assert_allclose(self.robot.target, measured)
        self.session.follow(10)
        self.session.tick(10.1, .02)
        self.assertIsNone(self.session.command(10.1))
        self.session.follow(10.1, publish_targets=True)
        target = self.session.command(10.1)
        self.assertAlmostEqual(target["position_rad"][0], measured[0])
        self.session.tick(10.4, .02)
        self.assertEqual(self.session.reason, "feedback_stale")

    def test_camera_restart_clears_calibration_even_with_same_number(self):
        self.begin()
        new_camera = dict(self.observation(10.1), session_id="second-run")
        self.session.observe(new_camera, 10.1)
        self.assertEqual(self.session.track, 1)
        self.assertEqual(self.session.state, "preview")
        with self.assertRaises(ValueError):
            self.session.follow(10.1)
        self.session.calibrate(10.1)
        self.session.follow(10.1)

    def test_new_person_requires_new_calibration(self):
        self.begin()
        self.session.observe(self.observation(10.1, track=2), 10.1)
        with self.assertRaises(ValueError):
            self.session.follow(10.1)
        self.session.calibrate(10.1)
        self.session.follow(10.1)
        self.assertEqual(self.session.state, "following")

    def test_calibration_reports_unreliable_joints(self):
        self.session.observe({
            "schema": OBSERVATION_SCHEMA, "capture_time_s": 10.0,
            "valid": False, "reason": "upper_body_occluded",
            "missing_keypoints": ["left_hip", "right_hip"],
        }, 10.0)
        with self.assertRaisesRegex(ValueError, "左髋、右髋"):
            self.session.calibrate(10.0)


if __name__ == "__main__":
    unittest.main()
