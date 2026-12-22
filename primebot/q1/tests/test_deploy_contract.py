"""Deployment fragments must satisfy the ROS 2/model runtime contract."""
import os
import sys
import unittest
from pathlib import Path
from unittest.mock import patch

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

    def test_conversation_effects_are_opt_in_on_screen_media_only(self):
        import yaml
        repeats = {"on_kws_wakeup": 1, "on_hearing": 1, "on_thinking": 0, "on_speaking": 0, "on_error": 1}
        disabled = {hook: {"emotion": "", "e_path": "", "repeat": count} for hook, count in repeats.items()}
        for fragment in ("config.yaml", "deploy/config.jetson.yaml"):
            with self.subTest(fragment=fragment):
                config = yaml.safe_load((HERE / fragment).read_text(encoding="utf-8"))
                self.assertNotIn("expression", config)
                screen = config["screen_media"]
                self.assertEqual(screen["effects"], disabled)
                self.assertEqual(screen["idle_e_path"], "")
                self.assertIs(screen["idle_hold"], False)

    def test_builtin_preset_works_with_both_deployed_configs(self):
        import yaml
        with patch.object(sys, "path", [str(HERE), *sys.path]):
            from screen_player import effect_requests, playback_spec

        for fragment in ("config.yaml", "deploy/config.jetson.yaml"):
            with self.subTest(fragment=fragment), patch.dict(os.environ, {}, clear=True):
                screen = yaml.safe_load((HERE / fragment).read_text(encoding="utf-8"))["screen_media"]
                self.assertIsNone(effect_requests(screen))
                os.environ["Q1_SCREEN_EFFECTS"] = "builtin"
                effects, idle, _ = effect_requests(screen)
                specs = {key: playback_spec(*value) for key, value in effects.items()}
                specs["on_idle"] = playback_spec(*idle)
                actual = {key: (spec["emotion_ids"], spec["loop_count"]) for key, spec in specs.items()}
                self.assertEqual(actual, {
                    "on_kws_wakeup": ([3020], 1), "on_hearing": ([3026], 1),
                    "on_thinking": ([3025], 0), "on_speaking": ([3027], 0),
                    "on_error": ([3005], 0), "on_idle": ([3001], 1),
                })

    def test_deployments_pass_optional_screen_overrides(self):
        import yaml
        for fragment in ("service.yml", "compose.jetson.yaml"):
            document = yaml.safe_load((HERE / "deploy" / fragment).read_text())
            service = document.get("services", document)["primebot-q1"]
            for name in ("Q1_SCREEN_IMAGE_HOST", "Q1_SCREEN_IMAGE_PORT", "Q1_SCREEN_MODE",
                         "Q1_SCREEN_SFTP_USER", "Q1_SCREEN_SFTP_DIR", "Q1_SCREEN_IMAGE_ORIGINS",
                         "Q1_SCREEN_EFFECTS", "Q1_SPEAKING_EMOTION",
                         "Q1_SPEAKING_E_PATH", "Q1_SPEAKING_REPEAT", "Q1_SPEAKING_IDLE_E_PATH",
                         "Q1_SPEAKING_IDLE_HOLD"):
                self.assertEqual(service["environment"][name], "${" + name + ":-}")

    def test_reader_and_deployment_are_ros2_only(self):
        dockerfile = (HERE / 'Dockerfile').read_text()
        service = (HERE / 'deploy' / 'service.yml').read_text()
        self.assertIn('joints_reader.py', dockerfile)
        self.assertNotIn('iox_reader', dockerfile)
        self.assertNotIn('iceoryx', dockerfile)
        self.assertNotIn('ipc: host', service)
        self.assertNotIn('pid: host', service)
        self.assertNotIn('/tmp:/tmp', service)

    def test_video_overlay_is_opt_in_and_mounts_only_a_read_only_identity_directory(self):
        import yaml
        doc = yaml.safe_load((HERE / "deploy" / "compose.screen-mp4.yaml").read_text())
        service = doc["services"]["primebot-q1"]
        self.assertEqual(set(service), {"volumes"})
        mount, = service["volumes"]
        self.assertTrue(mount["read_only"])
        self.assertFalse(mount["bind"]["create_host_path"])
        self.assertIn("Q1_SCREEN_AUTH_DIR:?", mount["source"])
        self.assertEqual(mount["target"], "/run/q1-screen")
        for fragment in ("service.yml", "compose.jetson.yaml"):
            base = (HERE / "deploy" / fragment).read_text()
            self.assertNotIn("Q1_SCREEN_AUTH_DIR", base)
            self.assertNotIn("/run/q1-screen", base)
        dockerfile = (HERE / "Dockerfile").read_text()
        self.assertIn("COPY deploy/compose.screen-mp4.yaml /deploy/", dockerfile)
        for name in ("openssh-client", "prlimit", "libx264"):
            self.assertIn(name, dockerfile)

    def test_dockerfile_keeps_asserting_the_microphone_dependency(self):
        dockerfile = (HERE / 'Dockerfile').read_text()
        self.assertIn('from audio_msgs.msg import AudioChunk', dockerfile)

    def test_dockerfile_copies_and_imports_screen_and_entry_modules(self):
        dockerfile = (HERE / 'Dockerfile').read_text().replace('\\\n', ' ')
        copy_lines = ' '.join(line for line in dockerfile.splitlines() if line.startswith('COPY '))
        for module in ('main.py', 'deploy/jetson_main.py', 'speech_face.py',
                       'expression.py', 'screen_player.py', 'screen_speech.py', 'screen_media.py', 'screen_media.html',
                       'screen_video.py', 'screen_transfer.py', 'screen_fetch.py', 'tts.py'):
            self.assertIn(module, copy_lines.split())
        import_check = next(line for line in dockerfile.splitlines()
                            if 'import main, jetson_main' in line)
        for setup in ('/opt/ros/humble/setup.bash', '/ros_ws/install/setup.bash',
                      '/q1_ws/install/setup.bash', 'cd /work/primebot/q1'):
            self.assertIn(setup, import_check)
        self.assertIn('/usr/bin/python3 -B -c', import_check)
        self.assertIn('import main, jetson_main, speech_face, expression, screen_player, screen_speech, '
                      'screen_media, tts', import_check)

    def test_direct_python_sees_the_ros_overlays_without_sourcing(self):
        dockerfile = (HERE / 'Dockerfile').read_text()
        self.assertIn('/usr/local/lib/python3.10/dist-packages/q1_ros_overlays.pth', dockerfile)
        self.assertIn('AMENT_PREFIX_PATH=/q1_ws/install/aimdk_msgs:', dockerfile)
        self.assertIn('/opt/ros/humble/lib/python3.10/site-packages', dockerfile)



if __name__ == '__main__':
    unittest.main()
