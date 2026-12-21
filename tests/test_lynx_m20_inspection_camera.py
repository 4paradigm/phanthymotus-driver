import importlib.util, os, sys, unittest, pathlib
from unittest.mock import Mock,patch
from types import SimpleNamespace as N
DRIVER=pathlib.Path(__file__).resolve().parents[1]/"deep_robotics"/"lynx_m20"
sys.path.insert(0,str(DRIVER))
from inspection_camera import build, camera_config


def m20_device():
    # Other drivers' tests leave their own top-level `device` in sys.modules.
    spec = importlib.util.spec_from_file_location("lynx_m20_camera_device", DRIVER/"device.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module

class CardTest(unittest.TestCase):
    def test_registration(self):
        self.assertIn('from inspection_camera import build', (DRIVER/"device.py").read_text(encoding="utf-8"))
        self.assertNotIn('name: inspection_camera,', (DRIVER/"driver.yaml").read_text(encoding="utf-8"))
        self.assertIn('inspection_camera.py', (DRIVER/"Dockerfile").read_text(encoding="utf-8"))
        self.assertIn('inspection_camera:', (DRIVER/"config.yaml").read_text(encoding="utf-8"))

    def test_no_boot_capture(self):
        card=build(None,"test",{})
        card.client.request=Mock()
        card.start()
        self.assertEqual("error",card.dispatch("start",{})["state"])
        card.client.request.assert_not_called()
        self.assertEqual("idle",card.dispatch("stop",{})["state"])

    def test_env_file_switches_overlay_only_the_camera_section(self):
        import yaml
        image=yaml.safe_load((DRIVER/"config.yaml").read_text(encoding="utf-8"))
        defaults=image["inspection_camera"]
        self.assertIs(False, defaults["enabled"])
        self.assertIs(False, defaults["allow_insecure_rtsp"])
        self.assertIsNone(defaults["tls_server_name"])
        for env, enabled, rtsp in [
            ({}, False, False),
            ({"M20_INSPECTION_CAMERA_ENABLED": "true", "M20_HIKVISION_ALLOW_INSECURE_RTSP": "TRUE"}, True, True),
            ({"M20_INSPECTION_CAMERA_ENABLED": "1", "M20_HIKVISION_ALLOW_INSECURE_RTSP": "yes"}, False, False),
            ({"M20_INSPECTION_CAMERA_ENABLED": "false"}, False, False),
        ]:
            with self.subTest(env=env), patch.dict(os.environ, env, clear=True):
                cfg=camera_config(image)
            self.assertIs(enabled, cfg["enabled"])
            self.assertIs(rtsp, cfg["allow_insecure_rtsp"])
            self.assertEqual({k: v for k, v in defaults.items() if k not in ("enabled", "allow_insecure_rtsp")},
                             {k: v for k, v in cfg.items() if k not in ("enabled", "allow_insecure_rtsp")})
        with patch.dict(os.environ, {"M20_INSPECTION_CAMERA_ENABLED": "false"}, clear=True):
            self.assertIs(False, camera_config({"inspection_camera": {"enabled": True}})["enabled"])
        with patch.dict(os.environ, {"M20_HIKVISION_TLS_SERVER_NAME": " device-cert-name "}, clear=True):
            self.assertEqual("device-cert-name", camera_config(image)["tls_server_name"])
        self.assertEqual({}, camera_config({}))
        self.assertIs(False, image["inspection_camera"]["enabled"])

    def test_standard_flow_registration_matrix(self):
        import yaml
        device=m20_device()
        image=yaml.safe_load((DRIVER/"config.yaml").read_text(encoding="utf-8"))
        for variant, env, registered in [
            ("pro", {}, False), ("pro", {"M20_INSPECTION_CAMERA_ENABLED": "true"}, True),
            ("pro", {"M20_INSPECTION_CAMERA_ENABLED": "typo"}, False),
            ("standard", {"M20_INSPECTION_CAMERA_ENABLED": "true"}, False),
        ]:
            core=Mock()
            nodes=N(core=core, is_pro=variant == "pro", robot=Mock(), close=Mock())
            with self.subTest(variant=variant, env=env), patch.object(device, "M20Nodes", return_value=nodes), \
                    patch.dict(os.environ, {"M20_MODEL_VARIANT": variant, **env}, clear=True), \
                    patch.dict(sys.modules, {"sensor_msgs.msg": N(CompressedImage=type("CompressedImage", (), {}))}):
                plugins=device.build_plugins({**image, "battery": {"enabled": False}}, "test", Mock())
                self.assertEqual(registered, any(getattr(p, "name", None) == "inspection_camera" for p in plugins))
                self.assertEqual(registered, any(c.args[1] == "/test/lynx_m20/inspection_camera"
                                                 for c in core.create_publisher.call_args_list))
                core.start.assert_called_once()
