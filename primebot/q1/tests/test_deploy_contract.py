"""Deployment fragments must satisfy the ROS 2/model runtime contract."""
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent.parent


class DeployContract(unittest.TestCase):
    def test_recording_interfaces_check_sdk_before_copy(self):
        dockerfile = (HERE / "Dockerfile").read_text(encoding="utf-8")
        self.assertEqual(dockerfile.splitlines()[0], "# syntax=docker/dockerfile:1")
        mount = dockerfile.index("RUN --mount=type=bind,source=recording_interfaces,target=/tmp/q1-recording")
        check = dockerfile.index("python3 -B /tmp/q1-recording/check_sdk.py src/aimdk_msgs")
        self.assertLess(mount, check)
        self.assertLess(check, dockerfile.index("COPY recording_interfaces/"))
        with tempfile.TemporaryDirectory() as directory:
            sdk = Path(directory)
            command = [sys.executable, "-B", str(HERE / "recording_interfaces/check_sdk.py"), directory]
            (sdk / "Other.msg").touch()
            subprocess.run(command, check=True)
            for path in (sdk / "msg/TaskState.msg", sdk / "nested/srv/GetTaskInfo.srv"):
                path.parent.mkdir(parents=True)
                path.write_text("original", encoding="utf-8")
            result = subprocess.run(command, capture_output=True, text=True)
            self.assertNotEqual(result.returncode, 0)
            self.assertIn("TaskState.msg", result.stderr)
            self.assertIn("GetTaskInfo.srv", result.stderr)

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
