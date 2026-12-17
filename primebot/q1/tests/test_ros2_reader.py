"""The Q1 joints card uses the wired ROS 2 profile and topics only."""
import unittest
from pathlib import Path
from types import SimpleNamespace

import joints

Q1 = Path(__file__).resolve().parents[1]


class ErrorReporting(unittest.TestCase):
    def reporter(self):
        from joints_reader import error_reporter
        sent = []
        return error_reporter(SimpleNamespace(send=sent.append)), sent

    def test_a_stream_that_fails_every_frame_is_coalesced(self):
        report, sent = self.reporter()
        for frame in range(100):
            report(frame * .02, 'Joint/model mismatch: missing=[], unknown=[x]')
        # 2 s of a 50 Hz stream failing on every frame, not 100 messages.
        self.assertEqual(len(sent), 4, sent)

    def test_the_first_failure_and_each_new_one_report_at_once(self):
        report, sent = self.reporter()
        report(1., 'first')
        report(1.01, 'second')
        report(1.02, 'first')
        self.assertEqual([text for _, _, text in sent], ['first', 'second', 'first'])

    def test_the_same_failure_reports_again_once_the_window_passes(self):
        report, sent = self.reporter()
        report(1., 'same')
        report(1.2, 'same')
        report(1.6, 'same')
        self.assertEqual(len(sent), 2)

    def test_read_ros2_uses_the_shared_reporter(self):
        source = (Q1 / 'joints_reader.py').read_text()
        self.assertIn('report = error_reporter(output)', source)
        self.assertIn('report(now, str(exc))', source)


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
