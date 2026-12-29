import os
import pathlib
import sys
import unittest
from types import SimpleNamespace as N
from unittest.mock import Mock, patch

DRIVER = pathlib.Path(__file__).resolve().parents[1] / "deep_robotics" / "lynx_m20"
from deep_robotics.lynx_m20 import device
from deep_robotics.lynx_m20.hikvision_camera import Camera
from deep_robotics.lynx_m20.hikvision_config import camera_config


class CardTest(unittest.TestCase):
    def test_no_boot_capture(self):
        card = Camera(None, "test", Camera.PREFIX, {})
        card.client.credentials = Mock()
        card.start()
        self.assertEqual("error", card.dispatch("start", {})["state"])
        card.client.credentials.assert_not_called()
        self.assertEqual("idle", card.dispatch("stop", {})["state"])

    def test_env_file_switches_overlay_only_the_camera_section(self):
        import yaml

        image = yaml.safe_load((DRIVER / "config.yaml").read_text(encoding="utf-8"))
        defaults = image["inspection_camera"]
        self.assertIs(False, defaults["enabled"])
        self.assertIs(False, defaults["allow_insecure_rtsp"])
        self.assertNotIn("snapshot_channel_id", defaults)
        for env, enabled, rtsp in [
            ({}, False, False),
            (
                {
                    "M20_INSPECTION_CAMERA_ENABLED": "true",
                    "M20_HIKVISION_ALLOW_INSECURE_RTSP": "TRUE",
                },
                True,
                True,
            ),
            (
                {"M20_INSPECTION_CAMERA_ENABLED": "1", "M20_HIKVISION_ALLOW_INSECURE_RTSP": "yes"},
                False,
                False,
            ),
            (
                {
                    "M20_INSPECTION_CAMERA_ENABLED": " TrUe ",
                    "M20_HIKVISION_ALLOW_INSECURE_RTSP": " 1 ",
                },
                True,
                False,
            ),
            ({"M20_HIKVISION_ALLOW_INSECURE_RTSP": "  TrUe  "}, False, True),
            ({"M20_INSPECTION_CAMERA_ENABLED": "false"}, False, False),
        ]:
            with self.subTest(env=env), patch.dict(os.environ, env, clear=True):
                cfg = camera_config(image)
            self.assertIs(enabled, cfg["enabled"])
            self.assertIs(rtsp, cfg["allow_insecure_rtsp"])
            self.assertEqual(
                {k: v for k, v in defaults.items() if k not in ("enabled", "allow_insecure_rtsp")},
                {k: v for k, v in cfg.items() if k not in ("enabled", "allow_insecure_rtsp")},
            )
        with patch.dict(os.environ, {"M20_INSPECTION_CAMERA_ENABLED": "false"}, clear=True):
            self.assertIs(False, camera_config({"inspection_camera": {"enabled": True}})["enabled"])
        with patch.dict(os.environ, {"M20_HIKVISION_ALLOW_INSECURE_RTSP": ""}, clear=True):
            cfg = camera_config({"inspection_camera": {"allow_insecure_rtsp": True}})
            self.assertIs(False, cfg["allow_insecure_rtsp"])
        self.assertEqual({}, camera_config({}))
        self.assertIs(False, image["inspection_camera"]["enabled"])

    def test_bad_optional_camera_keeps_pro_driver_available(self):
        for section, error in (
            (True, None),
            ({"enabled": True}, RuntimeError),
            ({"enabled": True}, AttributeError),
            ({"enabled": True}, KeyError),
        ):
            nodes = Mock(is_pro=True, streams={})
            if error:
                nodes.core.create_publisher.side_effect = error("private detail")
            with (
                self.subTest(section=section, error=error),
                patch.object(device, "M20Nodes", return_value=nodes),
                patch.dict(
                    os.environ,
                    {"M20_MODEL_VARIANT": "pro", "M20_GAS_SENSOR_ENABLED": "false"},
                    clear=True,
                ),
                patch.dict(sys.modules, {"sensor_msgs.msg": N(CompressedImage=Mock())}),
                self.assertLogs(device.__name__, level="WARNING") as logs,
            ):
                plugins = device.build_plugins(
                    {"inspection_camera": section, "battery": {"enabled": False}}, "test", Mock()
                )
                self.assertIn("Skipping inspection_camera", logs.output[0])
                self.assertNotIn("private detail", str(logs.output))
                self.assertFalse(any(isinstance(p, Camera) for p in plugins))
                self.assertTrue(any(isinstance(p, device.M20ProNavigationPlugin) for p in plugins))
                nodes.core.start.assert_called_once()
                nodes.close.assert_not_called()

    def test_standard_flow_registration_matrix(self):
        import yaml

        image = yaml.safe_load((DRIVER / "config.yaml").read_text(encoding="utf-8"))
        for variant, env, registered in [
            ("pro", {}, False),
            ("pro", {"M20_INSPECTION_CAMERA_ENABLED": "true"}, True),
            ("pro", {"M20_INSPECTION_CAMERA_ENABLED": "typo"}, False),
            ("standard", {"M20_INSPECTION_CAMERA_ENABLED": "true"}, False),
        ]:
            core = Mock()
            nodes = N(core=core, streams={}, is_pro=variant == "pro", robot=Mock(), close=Mock())
            with (
                self.subTest(variant=variant, env=env),
                patch.object(device, "M20Nodes", return_value=nodes),
                patch.dict(
                    os.environ,
                    {"M20_MODEL_VARIANT": variant, "M20_GAS_SENSOR_ENABLED": "false", **env},
                    clear=True,
                ),
                patch.dict(
                    sys.modules,
                    {"sensor_msgs.msg": N(CompressedImage=type("CompressedImage", (), {}))},
                ),
            ):
                plugins = device.build_plugins(
                    {**image, "battery": {"enabled": False}},
                    "test",
                    Mock(),
                )
                self.assertEqual(
                    registered,
                    any(getattr(p, "name", None) == "inspection_camera" for p in plugins),
                )
                self.assertEqual(
                    registered,
                    any(
                        c.args[1] == "/test/lynx_m20/inspection_camera"
                        for c in core.create_publisher.call_args_list
                    ),
                )
                core.start.assert_called_once()
