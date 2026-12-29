"""The optional Pro configuration requires an explicit per-service selection."""
import os
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

import yaml

from common.vendor_runtime import load_config
from deep_robotics.lynx_m20 import device

DRIVER = Path(__file__).resolve().parents[1] / "deep_robotics/lynx_m20"
SERVICE = "deep-robotics-lynx-m20"


class AudioConfigurationTests(unittest.TestCase):
    def test_read_only_hikvision_directory(self):
        service = yaml.safe_load((DRIVER / "deploy/service.yml").read_text())[SERVICE]
        mounts = [v for v in service["volumes"] if isinstance(v, dict)
                  and v["target"] == "/run/secrets/hikvision"]
        self.assertEqual(1, len(mounts))
        self.assertIs(mounts[0]["read_only"], True)
        self.assertEqual(f"/opt/phanthy-motus/drivers/{SERVICE}/hikvision", mounts[0]["source"])
        ca = "/opt/phanthy-motus/data/certs/cert.pem"
        self.assertIn(f"AGENT_CORE_CA_CERT={ca}", service["environment"])
        self.assertIn({"type": "bind", "source": ca, "target": ca, "read_only": True,
                       "bind": {"create_host_path": False}}, service["volumes"])

    @patch.dict(os.environ, {}, clear=True)
    def test_service_env_only_overrides_audio_and_fails_closed(self):
        image = load_config(DRIVER / "main.py")
        nodes = Mock(is_pro=True)
        with patch("deep_robotics.lynx_m20.hikvision_audio.HikvisionTransport") as factory:
            def register():
                plugins = []
                device._register_audio(plugins, nodes, "test", image)
                return plugins

            self.assertFalse(register())
            os.environ.update(M20_AUDIO_HOST="192.0.2.8", M20_AUDIO_TLS_SERVER_NAME="device.test",
                              M20_AUDIO_EXCLUSIVE="yes")
            for name in ['microphone']:
                flag = f"M20_{name.upper()}_ENABLED"
                os.environ[flag] = "1"
                self.assertFalse(register())
                os.environ[flag] = " TRUE "
                card, = register()
                self.assertEqual(name, card.get_tool()["name"])
                settings = factory.call_args.args[0]
                self.assertFalse(settings["exclusive"])
                self.assertEqual(("192.0.2.8", "device.test"),
                                 (settings["host"], settings["tls_server_name"]))
                with patch.dict(os.environ, M20_AUDIO_EXCLUSIVE="true"):
                    register()
                    self.assertTrue(factory.call_args.args[0]["exclusive"])
                with patch("deep_robotics.lynx_m20.hikvision_audio.HikvisionTransport",
                           side_effect=ImportError("private")):
                    unavailable, = register()
                    result = unavailable.dispatch("info", {})
                    self.assertEqual("error", result["state"])
                    self.assertNotIn("private", str(result))
                os.environ[flag] = "false"
                self.assertFalse(register())
                self.assertIs(image[name]["enabled"], False)
            factory.return_value.open.assert_not_called()
            self.assertIsNone(image["audio"]["hikvision"]["host"])
            self.assertFalse(image["audio"]["hikvision"]["exclusive"])
