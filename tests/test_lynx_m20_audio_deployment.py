"""Offline checks for the isolated M20 audio bridge."""
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch, call
import yaml

DRIVER = Path(__file__).resolve().parents[1] / "deep_robotics/lynx_m20"
from deep_robotics.lynx_m20 import device
from deep_robotics.lynx_m20.microphone import HikvisionMicrophonePlugin

class DeploymentTests(unittest.TestCase):
    def test_audio_opt_in_does_not_apply_to_non_pro(self):
        nodes = Mock(is_pro=False, streams={}, rtsp_streams={}, state_output=[])
        config = {key: {"enabled": True} for key in ['microphone']}
        config["battery"] = {"enabled": False}
        with patch.object(device, "M20Nodes", return_value=nodes):
            plugins = device.build_plugins(config, "test", Mock())
        self.assertFalse(any(hasattr(p, "audio") for p in plugins))
        nodes.core.start.assert_called_once()

    def test_opt_in_ignores_disabled_and_reports_bad_config_without_opening(self):
        nodes = Mock(is_pro=True, streams={}, rtsp_streams={}, state_output=[])
        config = {"audio": {"backend": "hikvision", "hikvision": None}, "battery": {"enabled": False}}
        with patch.object(device, "M20Nodes", return_value=nodes), patch.dict("os.environ", {}, clear=True):
            for flag in (None, False, "true", True):
                if flag is not None:
                    config["microphone"] = {"enabled": flag}
                plugins = device.build_plugins(config, "test", Mock())
                cards = [plugin for plugin in plugins if isinstance(plugin, HikvisionMicrophonePlugin)]
                self.assertEqual(int(flag is True), len(cards))
                if cards:
                    self.assertEqual("error", cards[0].dispatch("info", {})["state"])
                    self.assertEqual("error", cards[0].dispatch("start", {})["state"])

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
            call(chunk, "/lynx_m20/lynx_m20/microphone", 32, ordered_audio=True),
        ])
        nodes.core.start.assert_called_once()
        self.assertEqual("start", nodes.core.method_calls[-1][0])

    def test_service_contract(self):
        svc = yaml.safe_load((DRIVER/"deploy/service.yml").read_text())["deep-robotics-lynx-m20"]
        env = dict(line.split("=",1) for line in svc["environment"] if "=" in line)
        self.assertIn("/opt/phanthy-motus/.env", svc["env_file"])
        self.assertNotIn("CONFIG_PATH", svc["environment"])
        profile = "/opt/phanthy-motus/dds-local.xml"
        self.assertEqual("host",svc["network_mode"])
        self.assertIn(profile+":"+profile+":ro",svc["volumes"])
        self.assertEqual(profile,env["FASTRTPS_DEFAULT_PROFILES_FILE"])
        self.assertEqual(profile,env["M20_CORE_FASTDDS_PROFILE"])
        self.assertEqual("42",env["ROS_DOMAIN_ID"])


if __name__=="__main__":
    unittest.main()
