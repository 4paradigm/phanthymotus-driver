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
    @patch.dict(os.environ, {}, clear=True)
    def test_shutdown_stops_motion_before_audio_and_keeps_nodes_until_release(self):
        from common.vendor_runtime import DriverBundle
        from deep_robotics.lynx_m20.hikvision_audio import AudioSession
        cfg = load_config(DRIVER / "main.py")
        cfg.update(model_variant="pro", battery={"enabled": False}, gas_sensor={"enabled": False})
        cfg["speaker"]["enabled"] = True
        nodes = Mock(is_pro=True, streams={}, rtsp_streams={}, state_output=[])
        events = []
        nodes.stop_velocity.side_effect = lambda: events.append("motion")
        nodes.close.side_effect = lambda: events.append("nodes")
        with patch.object(device, "M20Nodes", return_value=nodes), patch.dict(sys.modules, {"audio_msgs.msg": Mock()}):
            bundle = DriverBundle(device.build_plugins(cfg, "test", Mock()))

        def release(*args):
            events.append("audio")
            return {"state": "idle"}

        with patch.object(AudioSession, "stop", side_effect=release):
            bundle.stop_all()
        self.assertEqual(['motion', 'audio', 'nodes'], events)

    def test_read_only_hikvision_directory(self):
        service = yaml.safe_load((DRIVER / "deploy/service.yml").read_text())[SERVICE]
        self.assertIn("/opt/phanthy-motus/.env", service["env_file"])
        for key in ("M20_AUDIO_EXCLUSIVE", "M20_AUDIO_HOST", "M20_AUDIO_TLS_SERVER_NAME",
                    "M20_AUDIO_BASELINE_SHA256",
                    "M20_SPEAKER_ENABLED", "M20_AUDIO_SPEAKER_VOLUME"):
            self.assertIn(key, service["environment"])
        self.assertFalse(any(item.split("=", 1)[0] == "CONFIG_PATH" for item in service["environment"]))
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
             patch.dict(os.environ, {"M20_AUDIO_EXCLUSIVE": " TRUE ", "M20_AUDIO_BASELINE_SHA256": "f" * 64}, clear=True):
            module = runpy.run_path(str(DRIVER / "audio_common.py"))
            settings = module["device_config"]({"audio": {"backend": "hikvision", "hikvision": {}}})
            self.assertIs(settings["exclusive"], True)
            self.assertEqual("f" * 64, settings["baseline_sha256"])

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
                        with self.assertRaisesRegex(ValueError, "M20_AUDIO_SPEAKER_VOLUME"):
                            device_audio.open()
                        connect.assert_not_called()
        self.assertEqual(50, cfg["audio"]["hikvision"]["speaker_volume"])

    @patch.dict(os.environ, {}, clear=True)
    def test_status_and_stop_during_slow_core_preflight(self):
        import threading
        from concurrent.futures import ThreadPoolExecutor
        from deep_robotics.lynx_m20 import audio_common
        cfg = load_config(DRIVER / "main.py")
        cfg["speaker"]["enabled"] = True
        plugins = []
        with patch.dict(sys.modules, {"audio_msgs.msg": Mock()}):
            device._register_audio(plugins, Mock(is_pro=True), cfg)
        self.assertEqual(1, len(plugins))
        for card in plugins:
            entered, release = threading.Event(), threading.Event()
            def slow():
                entered.set()
                release.wait(3)
            with self.subTest(name=card.PREFIX), ThreadPoolExecutor(2) as pool, \
                    patch.object(audio_common, "_callback_error", side_effect=slow), \
                    patch.object(card, "_start_action") as start:
                result = pool.submit(card.dispatch, "start", {"input_topic": "/pcm"})
                try:
                    self.assertTrue(entered.wait(1))
                    info = pool.submit(card.dispatch, "info", {}).result(.8)
                    self.assertEqual("starting", info["state"])
                    stop = pool.submit(card.dispatch, "stop", {}).result(.8)
                    self.assertEqual("idle", stop["state"])
                finally:
                    release.set()
                self.assertEqual("idle", result.result(1)["state"])
                start.assert_not_called()

    def test_core_preflight_matches_runtime_loopback_and_named_policy(self):
        from deep_robotics.lynx_m20 import audio_common
        from certifi import where
        for url, ca, allowed in (("https://127.0.0.2", "", True), ("https://[::1]", "", True),
                                 ("https://core.test", "", False), ("http://core.test", where(), False),
                                 ("https://core.test", where(), True), ("https://core.test", os.devnull, False)):
            with self.subTest(url=url, ca=ca), patch.dict(os.environ, AGENT_CORE_URL=url, AGENT_CORE_CA_CERT=ca), \
                    patch("urllib.request.urlopen") as send:
                self.assertEqual(allowed, audio_common._callback_error() is None)
                delivered = audio_common.acp_notify("test", "completed", {}, "audio", verify_hostname=True)
                self.assertEqual(allowed, delivered)
                self.assertEqual(allowed, send.called)
                if allowed:
                    self.assertEqual(bool(ca), send.call_args.kwargs["context"].check_hostname)

    @patch.dict(os.environ, {}, clear=True)
    def test_service_env_only_overrides_audio_and_fails_closed(self):
        from deep_robotics.lynx_m20.gas_sensor import env_flag
        image = load_config(DRIVER / "main.py")
        nodes = Mock(is_pro=True)
        with patch("deep_robotics.lynx_m20.hikvision_audio.HikvisionTransport") as factory:
            def register():
                plugins = []
                device._register_audio(plugins, nodes, image)
                return plugins

            self.assertFalse(register())
            os.environ.update(M20_AUDIO_HOST="192.0.2.8", M20_AUDIO_TLS_SERVER_NAME="device.test",
                              M20_AUDIO_EXCLUSIVE="yes")
            for name in ['speaker']:
                flag = f"M20_{name.upper()}_ENABLED"
                # Match the existing driver switch without a runtime import of another card.
                for value in ("1", "", "yes", "false", " TRUE "):
                    with patch.dict(os.environ, {flag: value}):
                        enabled = bool(register())
                        self.assertEqual(value == " TRUE ", enabled)
                        self.assertEqual(env_flag(flag, False), enabled)
                os.environ[flag] = "true"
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
                    self.assertEqual({"state": "idle"}, unavailable.dispatch("stop", {}))
                    result = unavailable.dispatch("info", {})
                    self.assertEqual("error", result["state"])
                    self.assertNotIn("private", str(result))
                    self.assertIn("dependencies", result["error"])
                    self.assertNotIn("audio.hikvision", result["error"])
                with patch.dict(image, audio={}):
                    misconfigured, = register()
                    message = misconfigured.dispatch("info", {})["error"]
                    self.assertIn("audio.hikvision", message)
                    self.assertNotIn("dependencies", message)
                os.environ[flag] = "false"
                self.assertFalse(register())
                self.assertIs(image[name]["enabled"], False)
            factory.return_value.open.assert_not_called()
            self.assertIsNone(image["audio"]["hikvision"]["host"])
            self.assertFalse(image["audio"]["hikvision"]["exclusive"])
