"""Offline checks for the isolated M20 audio bridge."""
import sys
import tempfile
import unittest
import json
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch, call
import yaml

DRIVER = Path(__file__).resolve().parents[1] / "deep_robotics/lynx_m20"
sys.path.insert(0, str(DRIVER))
import device
from microphone import HikvisionMicrophonePlugin, MicrophonePlugin

class DeploymentTests(unittest.TestCase):

    def test_workbench_audio_manifest_matches_microphone_card(self):
        manifest = json.loads((DRIVER / "deploy/m20-audio.json").read_text(encoding="utf-8"))
        self.assertEqual({"version": 1, "card": "microphone"}, manifest)

    def test_enabled_hikvision_pro_registers_microphone_before_bridge_start(self):
        config = yaml.safe_load((DRIVER / "config.yaml").read_text(encoding="utf-8"))
        config["audio"]["backend"] = "hikvision"
        config["audio"]["hikvision"]["exclusive"] = True
        config["microphone"]["enabled"] = True
        config["battery"]["enabled"] = False
        nodes = SimpleNamespace(streams={}, rtsp_streams={}, state_output=[], is_pro=True, core=Mock(), robot=Mock(), close=Mock())
        chunk = type("AudioChunk", (), {})
        with patch.dict("os.environ", {"M20_MODEL_VARIANT": "pro"}, clear=True), \
             patch.object(device, "M20Nodes", return_value=nodes), \
             patch.dict(sys.modules, {"audio_msgs.msg": SimpleNamespace(AudioChunk=chunk),
                                      "std_msgs.msg": SimpleNamespace(String=str)}):
            plugins = device.build_plugins(config, "lynx_m20", SimpleNamespace(executor_robot=Mock()))
        microphone = next(plugin for plugin in plugins if isinstance(plugin, HikvisionMicrophonePlugin))
        self.assertEqual("microphone", microphone.get_tool()["name"])
        self.assertCountEqual(nodes.core.create_publisher.call_args_list, [
            call(str, "/lynx_m20/lynx_m20/gas_sensor", 10),
            call(chunk, "/lynx_m20/lynx_m20/microphone", 32),
        ])
        nodes.core.start.assert_called_once()
        self.assertEqual("start", nodes.core.method_calls[-1][0])

    def test_enabled_alsa_requires_explicit_device_passthrough(self):
        svc=yaml.safe_load((DRIVER/"deploy/alsa.override.yml").read_text())["services"]["deep-robotics-lynx-m20"]
        self.assertEqual(["/dev/snd:/dev/snd"],svc["devices"])
        self.assertEqual("true",svc["environment"]["M20_ALSA_PASSTHROUGH"])
        with patch.dict("os.environ",{},clear=True),patch.object(device,"M20Nodes", return_value=SimpleNamespace(streams={}, rtsp_streams={}, state_output=[], is_pro=False, core=Mock(), robot=Mock(), close=Mock())) as nodes:
            plugins = device.build_plugins({"microphone":{"enabled":True},"audio":{"backend":"alsa"},"battery":{"enabled":False}},"test",SimpleNamespace(executor_robot=Mock()))
            microphone = next(plugin for plugin in plugins if isinstance(plugin, MicrophonePlugin))
            self.assertEqual("error", microphone.dispatch("info", {} )["state"])
            self.assertIn("ALSA needs", microphone.dispatch("start", {})["error"])
        nodes.assert_called_once()

    def test_disabled_microphone_ignores_unrelated_audio_backend(self):
        config = {"microphone": {"enabled": False}, "audio": {"backend": "invalid"}, "battery": {"enabled": False}}
        nodes = SimpleNamespace(streams={}, rtsp_streams={}, state_output=[], is_pro=False, core=Mock(), robot=Mock(), close=Mock())
        with patch.object(device, "M20Nodes", return_value=nodes):
            plugins = device.build_plugins(config, "test", SimpleNamespace(executor_robot=Mock()))
        self.assertFalse(any(isinstance(plugin, MicrophonePlugin) for plugin in plugins))
    def test_bridge_mode_skips_parent_core_participant(self):
        import main as entry
        import os
        with tempfile.TemporaryDirectory() as directory:
            profile=Path(directory)/"core.xml"
            profile.write_text("<dds/>")
            with patch.dict(os.environ,{"M20_CORE_FASTDDS_PROFILE":str(profile)}), \
                 patch.object(entry,"configure_body_dds"), patch.object(entry,"run_driver") as run:
                entry.main()
            self.assertIsNone(run.call_args.kwargs["config"]["ros"]["core_domain_id"])
    def test_service_contract(self):
        svc = yaml.safe_load((DRIVER/"deploy/service.yml").read_text())["deep-robotics-lynx-m20"]
        env = dict(line.split("=",1) for line in svc["environment"] if "=" in line)
        self.assertIn("/opt/phanthy-motus/.env", svc["env_file"])
        profile = "/opt/phanthy-motus/dds-local.xml"
        self.assertEqual("host",svc["network_mode"])
        self.assertIn(profile+":"+profile+":ro",svc["volumes"])
        self.assertEqual(profile,env["FASTRTPS_DEFAULT_PROFILES_FILE"])
        self.assertEqual(profile,env["M20_CORE_FASTDDS_PROFILE"])
        self.assertEqual("42",env["ROS_DOMAIN_ID"])


if __name__=="__main__":
    unittest.main()
