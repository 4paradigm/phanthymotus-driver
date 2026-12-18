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

    def test_dashboard_fragment(self):
        self.check((HERE / 'deploy' / 'service.yml').read_text())

    def test_velocity_card_runs_in_the_q1_service(self):
        import yaml
        services = yaml.safe_load((HERE / 'deploy' / 'service.yml').read_text(encoding='utf-8'))
        self.assertEqual(list(services), ['primebot-q1'])
        self.assertNotIn('Q1_ENABLE_LIVE_SERVO', services['primebot-q1']['environment'])
        dockerfile = (HERE / 'Dockerfile').read_text(encoding='utf-8')
        self.assertIn('from loco_servo import LocoServoCard', dockerfile)
        self.assertIn('from std_msgs.msg import String', dockerfile)

    def test_reader_and_deployment_are_ros2_only(self):
        dockerfile = (HERE / 'Dockerfile').read_text()
        service = (HERE / 'deploy' / 'service.yml').read_text()
        self.assertIn('COPY *.py primebot/q1/', dockerfile)
        self.assertIn('COPY config.yaml primebot/q1/', dockerfile)
        self.assertNotIn('iox_reader', dockerfile)
        self.assertNotIn('iceoryx', dockerfile)
        self.assertNotIn('ipc: host', service)
        self.assertNotIn('pid: host', service)
        self.assertNotIn('/tmp:/tmp', service)

    def test_dockerfile_keeps_asserting_the_microphone_dependency(self):
        dockerfile = (HERE / 'Dockerfile').read_text()
        self.assertIn('from audio_msgs.msg import AudioChunk', dockerfile)

    def test_image_and_test_command_keep_runtime_and_test_dependencies_separate(self):
        dockerfile = (HERE / 'Dockerfile').read_text()
        requirements = (HERE / 'tests' / 'requirements.txt').read_text(encoding='utf-8')
        self.assertIn('ENTRYPOINT []', dockerfile)
        # Direct review-runner invocations must work without overwriting the
        # base image's ROS/CUDA environment or relying on a sourced setup file.
        # They also keep working when the runner replaces PYTHONPATH.
        self.assertIn('> /usr/local/lib/python3.10/dist-packages/q1_ros_overlays.pth', dockerfile)
        self.assertIn('/ros_ws/install/audio_msgs/local/lib/python3.10/dist-packages', dockerfile)
        self.assertIn('AMENT_PREFIX_PATH=/q1_ws/install/aimdk_msgs:', dockerfile)
        self.assertIn('/ros_ws/install/audio_msgs/lib:', dockerfile)
        self.assertIn(':$LD_LIBRARY_PATH', dockerfile)
        smoke = dockerfile.split("RUN PYTHONPATH=/work:/work/primebot/q1 /usr/bin/python3 - <<'PY'", 1)[1]
        smoke = smoke.split("\nPY\n", 1)[0]
        self.assertIn('from audio_msgs.msg import AudioChunk', smoke)
        self.assertIn('check_for_type_support(message)', smoke)
        self.assertIn('get_package_share_directory("aimdk_msgs")', smoke)
        self.assertIn('config/fastdds_profiles.xml', smoke)
        self.assertIn(
            'export PYTHONPATH=\\\"/work:/work/primebot/q1:${PYTHONPATH:-}\\\"',
            dockerfile,
        )
        self.assertNotIn('ldconfig', dockerfile)
        self.assertNotIn('jsonschema>=4,<5', dockerfile)
        self.assertIn('jsonschema>=4,<5', requirements)
        # Audio messages come from the Core ROS overlay; this smoke check must
        # fail when that overlay is missing instead of being rescued by Q1 SDK
        # packages that are unrelated to audio.
        self.assertIn(
            'source /opt/ros/humble/setup.bash && source /ros_ws/install/setup.bash && /usr/bin/python3 -c "from audio_msgs.msg import AudioChunk"',
            dockerfile,
        )
        self.assertNotIn(
            'source /q1_ws/install/setup.bash && /usr/bin/python3 -c "from audio_msgs.msg import AudioChunk"',
            dockerfile,
        )



if __name__ == '__main__':
    unittest.main()
