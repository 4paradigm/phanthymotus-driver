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
        self.assertIn("deploy/camera-relay.yml deploy/motus-q1-pulse-tcp.service deploy/motus-q1-pulse-tcp.sh /deploy/", dockerfile)
        self.assertIn("COPY camera_isp.c", dockerfile)
        self.assertIn("COPY --from=isp-build /q1-isp /usr/local/bin/q1-isp", dockerfile)
        for module in ("camera_isp.py", "camera_rgb.py", "camera_calibration.py", "camera_relay.py"):
            self.assertIn(module, dockerfile)
        for fragment in ("service.yml", "camera-relay.yml"):
            doc = yaml.safe_load((HERE / "deploy" / fragment).read_text())
            service, = doc.get("services", doc).values()
            self.assertFalse(service["privileged"])
            device, = service["devices"]
            self.assertTrue(device.endswith(":/dev/q1-camera:rw"))

    def test_only_optional_orin_image_packages_rectification(self):
        standard = (HERE / "Dockerfile").read_text()
        for dependency in ("requirements-camera.txt", "camera-python", "opencv", "import cv2", "calibrate_rgb.py"):
            self.assertNotIn(dependency, standard.lower())
        optional = (HERE / "Dockerfile.rectify").read_text()
        self.assertIn("FROM ${Q1_DRIVER_IMAGE}", optional)
        self.assertIn("--require-hashes", optional)
        self.assertIn('pip install -i "${PYPI_MIRROR}"', optional)
        self.assertIn("requirements-camera.txt", optional)
        self.assertIn("import cv2", optional)
        self.assertIn("COPY calibrate_rgb.py /work/primebot/q1/", optional)
        self.assertNotIn("unittest", optional)
        self.assertNotIn("source=tests", optional)

    def test_dashboard_fragment(self):
        self.check((HERE / 'deploy' / 'service.yml').read_text())

    def test_q1_pulse_service_is_packaged(self):
        unit = (HERE / 'deploy/motus-q1-pulse-tcp.service').read_text()
        helper = (HERE / 'deploy/motus-q1-pulse-tcp.sh').read_text()
        self.assertIn('motus-q1-pulse-tcp', unit)
        self.assertIn('Restart=always', unit)
        self.assertIn('module-native-protocol-tcp', helper)
        self.assertIn('listen=${ADDRESS}', helper)
        self.assertNotIn('listen=0.0.0.0', helper)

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
