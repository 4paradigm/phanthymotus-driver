"""The Q1 joints card uses the wired ROS 2 profile and topics only."""
import unittest
from pathlib import Path

import joints

Q1 = Path(__file__).resolve().parents[1]


class ROS2ReaderContract(unittest.TestCase):
    def test_deployment_topics_are_single_source_of_truth(self):
        reader = (Q1 / "joints_reader.py").read_text()
        self.assertIn("joints.JOINT_TOPIC", reader)
        self.assertIn("joints.IMU_TOPIC", reader)
        self.assertEqual(joints.JOINT_TOPIC, "/aima/hal/joint/state")
        self.assertEqual(joints.IMU_TOPIC, "/aima/hal/imu/state")

    def test_reader_uses_direct_wired_vendor_profile(self):
        reader = (Q1 / "joints_reader.py").read_text()
        self.assertIn("from sdk_network import vendor_node", reader)
        self.assertIn("with vendor_node(", reader)
        self.assertIn("node.create_subscription(JointStateArray", reader)
        self.assertIn("node.create_subscription(Imu", reader)
        self.assertNotIn("iox_reader", reader)

    def test_runtime_has_no_iceoryx_transport_selector(self):
        source = (Q1 / "joints.py").read_text() + (Q1 / "joints_reader.py").read_text()
        self.assertNotIn("Q1_JOINT_TRANSPORT", source)
        self.assertNotIn("iceoryx", source)


if __name__ == "__main__":
    unittest.main()
