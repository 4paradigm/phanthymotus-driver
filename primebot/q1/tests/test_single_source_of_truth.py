"""The freshness policy and the vendor topic names must exist once."""
import re
import unittest
from pathlib import Path

import joints
import joints_dual

Q1 = Path(__file__).resolve().parents[1]


class OnePolicy(unittest.TestCase):
    def test_card_and_reader_share_the_same_thresholds(self):
        self.assertIs(joints.IMU_STALE_AFTER, joints_dual.IMU_STALE_AFTER)
        self.assertIs(joints.stamp_problem, joints_dual.stamp_problem)
        self.assertIs(joints.JOINT_TOPIC, joints_dual.JOINT_TOPIC)
        self.assertIs(joints.IMU_TOPIC, joints_dual.IMU_TOPIC)

    def test_thresholds_are_not_redefined_in_the_card(self):
        source = (Q1 / "joints.py").read_text()
        for name in ("STAMP_STALE_AFTER", "STAMP_MAX_FUTURE", "IMU_STALE_AFTER"):
            self.assertNotRegex(source, rf"(?m)^{name}\s*=")

    def test_attitude_age_limit_comes_from_the_shared_constant(self):
        now = 100.0
        fresh = {"iceoryx": (now - joints_dual.IMU_STALE_AFTER / 2, [1., 0., 0., 0.])}
        stale = {"iceoryx": (now - joints_dual.IMU_STALE_AFTER - .1, [1., 0., 0., 0.])}
        self.assertIsNotNone(joints_dual.newest_attitude(fresh, now))
        self.assertIsNone(joints_dual.newest_attitude(stale, now))

    def test_stamp_problem_names_each_failure_once(self):
        wall = 1000.0
        def sample(sec, valid=True):
            return {"stamp_valid": valid, "stamp": {"sec": sec, "nanosec": 0}}
        self.assertIsNone(joints_dual.stamp_problem(sample(int(wall)), wall)[1])
        self.assertEqual(joints_dual.stamp_problem(sample(0, False), wall)[1],
                         "invalid source stamp")
        self.assertEqual(joints_dual.stamp_problem(sample(int(wall) - 10), wall)[1],
                         "stale source stamp")
        self.assertEqual(joints_dual.stamp_problem(sample(int(wall) + 60), wall)[1],
                         "source stamp is in the future")


class OneTopicName(unittest.TestCase):
    def test_iceoryx_channel_is_the_percent_encoded_ros_topic(self):
        self.assertEqual(joints_dual.iox_topic("/aima/hal/joint/state"),
                         "/%2Faima%2Fhal%2Fjoint%2Fstate")

    def test_reader_is_launched_with_the_deployment_topics(self):
        argv = joints_dual.reader_argv()
        self.assertEqual(argv[0], joints_dual.READER)
        self.assertEqual(argv[1:], [joints_dual.iox_topic(joints_dual.JOINT_TOPIC),
                                    joints_dual.iox_topic(joints_dual.IMU_TOPIC)])

    def test_reader_binary_takes_its_topics_from_argv(self):
        source = (Q1 / "iox_reader.cpp").read_text()
        self.assertIn("int main(int argc, char** argv)", source)
        self.assertIn("topics[0] = argv[1]", source)
        self.assertIn("topics[1] = argv[2]", source)
        self.assertNotIn("pengyu", source)


if __name__ == "__main__":
    unittest.main()
