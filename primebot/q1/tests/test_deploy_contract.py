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

    def test_camera_relay_is_packaged_and_uses_only_the_selected_device(self):
        import yaml
        dockerfile = (HERE / "Dockerfile").read_text()
        self.assertIn("deploy/camera-relay.yml /deploy/", dockerfile)
        for module in ("camera_isp.py", "camera_rgb.py", "camera_relay.py"):
            self.assertIn(module, dockerfile)
        for fragment in ("service.yml", "camera-relay.yml"):
            doc = yaml.safe_load((HERE / "deploy" / fragment).read_text())
            service, = doc.get("services", doc).values()
            self.assertFalse(service["privileged"])
            device, = service["devices"]
            self.assertTrue(device.endswith(":/dev/q1-camera:rw"))

    def test_pulse_override_requires_socket_directory_and_sink(self):
        import yaml

        service = yaml.safe_load((HERE / "deploy/compose.pulse.yaml").read_text())["services"]["primebot-q1"]
        self.assertIn("${Q1_PULSE_DIR:?", service["volumes"][0])
        self.assertIn("${Q1_PULSE_PLAYBACK_SINK:?", service["environment"]["Q1_PULSE_PLAYBACK_SINK"])

    def test_dashboard_fragment(self):
        self.check((HERE / 'deploy' / 'service.yml').read_text())

    def test_speaker_bootstrap_is_packaged_with_read_only_board_identity(self):
        import yaml

        service = yaml.safe_load((HERE / "deploy/service.yml").read_text())["primebot-q1"]
        mount, = [v for v in service["volumes"] if "Q1_SPEAKER_SSH_DIR" in v]
        self.assertIn(":-/opt/phanthy-motus/q1-speaker-ssh}", mount)
        self.assertTrue(mount.endswith(":/run/q1-speaker-ssh:ro"))
        dockerfile = (HERE / "Dockerfile").read_text()
        self.assertIn("openssh-client", dockerfile)
        self.assertIn("tcp_playback.py", dockerfile)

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

    def test_direct_python_sees_the_ros_overlays_without_sourcing(self):
        dockerfile = (HERE / 'Dockerfile').read_text()
        self.assertIn('/usr/local/lib/python3.10/dist-packages/q1_ros_overlays.pth', dockerfile)
        self.assertIn('AMENT_PREFIX_PATH=/q1_ws/install/aimdk_msgs:', dockerfile)
        self.assertIn('/opt/ros/humble/lib/python3.10/site-packages', dockerfile)



if __name__ == '__main__':
    unittest.main()
