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

    def test_both_screen_configs_opt_in_to_the_same_six_effects(self):
        import yaml
        # The DDS test verifies the actual vendor IDs when builtin is enabled.
        repeats = {"on_kws_wakeup": 1, "on_hearing": 1, "on_thinking": 0, "on_speaking": 0, "on_error": 0}
        for fragment in ("config.yaml", "deploy/config.jetson.yaml"):
            config = yaml.safe_load((HERE / fragment).read_text(encoding="utf-8"))
            self.assertNotIn("expression", config)
            screen = config["screen_media"]
            self.assertEqual((screen["idle_e_path"], screen["idle_hold"]), ("", False))
            self.assertEqual(screen["effects"], {
                hook: {"emotion": "", "e_path": "", "repeat": n} for hook, n in repeats.items()
            }, fragment)

    def test_screen_deployment_overrides_and_read_only_identity(self):
        import yaml
        for fragment in ("service.yml", "compose.jetson.yaml"):
            with self.subTest(fragment=fragment):
                doc = yaml.safe_load((HERE / "deploy" / fragment).read_text())
                service = doc.get("services", doc)["primebot-q1"]
                for key in ("MODE", "SFTP_USER", "SFTP_DIR", "IMAGE_ORIGINS", "EFFECTS"):
                    name = "Q1_SCREEN_" + key
                    self.assertEqual(service["environment"][name], "${" + name + ":-}")
                self.assertTrue({"Q1_SCREEN_IMAGE_HOST", "Q1_SCREEN_IMAGE_PORT"}.isdisjoint(service["environment"]))
                mounts = [m for m in service["volumes"] if "/run/q1-screen" in m]
                self.assertEqual(mounts, ["${Q1_SCREEN_AUTH_DIR:-/etc/phanthy-motus/q1-screen}:/run/q1-screen:ro"])
                self.assertNotIn("Q1_SCREEN_AUTH_DIR", service["environment"])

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

    def test_image_installs_the_screen_dependencies_together(self):
        dockerfile = (HERE / "Dockerfile").read_text().replace('\\\n', ' ')
        layer, = [line for line in dockerfile.splitlines() if "openssh-client" in line]
        self.assertEqual(layer.count("apt-get update"), 1)
        packages = layer.partition("apt-get install ")[2].partition("&&")[0].split()
        for name in ("ffmpeg", "openssh-client", "python3-pil", "fonts-wqy-microhei"):
            self.assertIn(name, packages)

    def test_image_checks_screen_runtime_tools(self):
        dockerfile = (HERE / "Dockerfile").read_text()
        self.assertIn("command -v prlimit ", dockerfile)
        self.assertIn("ffmpeg -hide_banner -encoders | grep -qw libx264", dockerfile)

    def test_direct_python_sees_the_ros_overlays_without_sourcing(self):
        dockerfile = (HERE / 'Dockerfile').read_text()
        self.assertIn('/usr/local/lib/python3.10/dist-packages/q1_ros_overlays.pth', dockerfile)
        self.assertIn('AMENT_PREFIX_PATH=/q1_ws/install/aimdk_msgs:', dockerfile)
        self.assertIn('/opt/ros/humble/lib/python3.10/site-packages', dockerfile)



if __name__ == '__main__':
    unittest.main()
