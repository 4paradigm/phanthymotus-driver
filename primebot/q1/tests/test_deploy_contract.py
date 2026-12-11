"""Deployment fragments must satisfy the ROS 2/model runtime contract."""
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent.parent


class DeployContract(unittest.TestCase):
    def check(self, text):
        for needle in ('network_mode: host', 'Q1_ROBOT_IP:',
                       'HOME: /tmp', 'ROS_LOG_DIR: /tmp/q1-ros-log',
                       '/opt/phanthy-motus/dds-local.xml',
                       '/opt/phanthy-motus/models/q1:/opt/phanthy-motus/models/q1:ro',
                       ):
            self.assertIn(needle, text)

    def test_dashboard_fragment(self):
        self.check((HERE / 'deploy' / 'service.yml').read_text())

    def test_reader_and_deployment_are_ros2_only(self):
        dockerfile = (HERE / 'Dockerfile').read_text()
        service = (HERE / 'deploy' / 'service.yml').read_text()
        self.assertIn('joints_reader.py', dockerfile)
        self.assertNotIn('iox_reader', dockerfile)
        self.assertNotIn('iceoryx', dockerfile)
        self.assertNotIn('ipc: host', service)
        self.assertNotIn('pid: host', service)
        self.assertNotIn('/tmp:/tmp', service)

    def test_dockerfile_keeps_asserting_the_microphone_dependency(self):
        dockerfile = (HERE / 'Dockerfile').read_text()
        self.assertIn('from audio_msgs.msg import AudioChunk', dockerfile)



if __name__ == '__main__':
    unittest.main()
