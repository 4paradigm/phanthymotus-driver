"""The optional Pro configuration requires an explicit per-service selection."""
import os
import sys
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
        # Missing Core trust on a non-audio host must not block Compose.
        self.assertNotIn("/data/certs", str(service["volumes"]))
        self.assertFalse(any(item.startswith("AGENT_CORE_CA_CERT=") for item in service["environment"]))

    def test_audio_config_does_not_import_gas_card(self):
        import runpy
        with patch.dict(sys.modules, {"deep_robotics.lynx_m20.gas_sensor": None}), \
             patch.dict(os.environ, {"M20_AUDIO_EXCLUSIVE": " TRUE "}, clear=True):
            module = runpy.run_path(str(DRIVER / "audio_common.py"))
            settings = module["device_config"]({"audio": {"backend": "hikvision", "hikvision": {}}})
            self.assertIs(settings["exclusive"], True)

    def test_temporary_hardware_volume_override_is_validated_before_io(self):
        from deep_robotics.lynx_m20.audio_common import device_config
        from deep_robotics.lynx_m20.hikvision_audio import HikvisionTransport
        cfg = load_config(DRIVER / "main.py")
        for text in (" 0 ", "23", "70", "71", "-1", "1.5", "", "yes"):
            with self.subTest(text=text), patch.dict(os.environ, M20_AUDIO_SPEAKER_VOLUME=text):
                settings = device_config(cfg)
                if text in (" 0 ", "23", "70"):
                    self.assertEqual(int(text), settings["speaker_volume"])
                else:
                    device_audio = HikvisionTransport(dict(settings, host="127.0.0.1", exclusive=True))
                    with patch.object(device_audio, "_session") as connect:
                        with self.assertRaisesRegex(ValueError, "speaker_volume"):
                            device_audio.open()
                        connect.assert_not_called()
        self.assertEqual(50, cfg["audio"]["hikvision"]["speaker_volume"])

    def test_core_preflight_matches_runtime_loopback_and_named_policy(self):
        from deep_robotics.lynx_m20 import audio_common
        for url, allowed in (("https://127.0.0.2", True), ("https://[::1]", True),
                             ("https://core.test", False), ("http://core.test", False)):
            with self.subTest(url=url), patch.dict(os.environ, AGENT_CORE_URL=url, AGENT_CORE_CA_CERT=""), \
                    patch("urllib.request.urlopen") as send:
                self.assertEqual(allowed, audio_common._callback_error() is None)
                delivered = audio_common.acp_notify("test", "completed", {}, "audio", verify_hostname=True)
                self.assertEqual(allowed, delivered)
                self.assertEqual(allowed, send.called)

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
