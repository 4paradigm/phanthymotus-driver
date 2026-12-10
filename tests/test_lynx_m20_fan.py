import sys, unittest, pathlib
from unittest.mock import Mock,patch
from types import SimpleNamespace as N
DRIVER=pathlib.Path(__file__).resolve().parents[1]/"deep_robotics"/"lynx_m20"
sys.path.insert(0,str(DRIVER))
from fan import build
import tempfile
from pathlib import Path
def test_conversion():
    from fan import snapshot
    with tempfile.TemporaryDirectory() as d:
        p=Path(d);dev=p/"hwmon0";dev.mkdir()
        (dev/"name").write_text("pwmfan");(dev/"fan1_input").write_text("1234");(dev/"pwm1").write_text("80")
        out=snapshot(p)
        assert out["devices"][0]["rpm"]["fan1_input"]==1234
        assert out["devices"][0]["pwm_raw"]["pwm1"]==80 and not out["control_supported"]
        assert not snapshot(p/"missing")["available"]

class CardTest(unittest.TestCase):
    def test_conversion(self):test_conversion()
    def test_registration(self):
        self.assertIn('from fan import build', (DRIVER/"device.py").read_text(encoding="utf-8"))
        self.assertIn('name: fan,', (DRIVER/"driver.yaml").read_text(encoding="utf-8"))
        self.assertIn('fan.py', (DRIVER/"Dockerfile").read_text(encoding="utf-8"))
        self.assertIn('fan:', (DRIVER/"config.yaml").read_text(encoding="utf-8"))

    def test_plugin_contract(self):
        card = build(None, "test", {"enabled": True})
        self.assertEqual("fan", type(card).PREFIX)
        self.assertEqual(card.PREFIX, card.get_tool()["name"])
        self.assertEqual("running", card.dispatch("start", {})["state"])
        with patch.object(card, "query", return_value={"available": False, "devices": [], "control_supported": False}):
            result = card.dispatch("query", {})
            self.assertEqual("ready", result["state"])
            self.assertFalse(result["available"])
            self.assertFalse(result["control_supported"])
        self.assertEqual("idle", card.dispatch("stop", {})["state"])

    def test_invalid_measurements_do_not_imply_availability(self):
        from fan import snapshot
        with tempfile.TemporaryDirectory() as directory:
            dev = Path(directory) / "hwmon0"
            dev.mkdir()
            (dev / "name").write_text("pwmfan")
            (dev / "fan1_input").write_text("not-a-number")
            (dev / "pwm1").write_text("-1")
            result = snapshot(Path(directory))
            self.assertFalse(result["available"])
            self.assertIsNone(result["devices"][0]["rpm"]["fan1_input"])
            self.assertIsNone(result["devices"][0]["pwm_raw"]["pwm1"])
            (dev / "fan1_input").write_text("0")
            self.assertTrue(snapshot(Path(directory))["available"])

    def test_default_registration_and_pro_deployment(self):
        import importlib.util, os
        from common.vendor_runtime import DriverBundle, load_config
        spec = importlib.util.spec_from_file_location("lynx_m20_fan_device", DRIVER / "device.py")
        device = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(device)

        def fake_nodes(config, namespace, ros2):
            pro = config.get("model_variant") == "pro"
            streams = {"odometry": {"robot_topic": "/ODOM", "topic": "/test/odometry",
                                    "format": "data/odometry"}} if pro else {}
            return N(is_pro=pro, streams=streams, rtsp_streams={}, motion_event_topic="/test/motion_events")

        with patch.dict(os.environ, {"CONFIG_PATH": str(DRIVER / "config.yaml")}):
            shipped = load_config(str(DRIVER / "main.py"))
        self.assertIs(shipped["fan"]["enabled"], True)
        for env, yaml_variant, expected in (
            ("pro", "standard", "pro"), ("standard", "pro", "standard"),
            (None, "pro", "pro"), (None, "standard", "standard"),
        ):
            with self.subTest(env=env, yaml=yaml_variant):
                with patch.dict(os.environ, {}, clear=True), patch.object(device, "M20Nodes", side_effect=fake_nodes):
                    if env is not None:
                        os.environ["M20_MODEL_VARIANT"] = env
                    for mode in ("shipped", "missing", "disabled"):
                        config = {**shipped, "model_variant": yaml_variant}
                        if mode == "missing":
                            config.pop("fan", None)
                        elif mode == "disabled":
                            config["fan"] = {"enabled": False}
                        bundle = DriverBundle(device.build_plugins(config, "test", None))
                        names = {tool["name"] for tool in bundle.get_all_tools()}
                        self.assertEqual(expected, config["model_variant"])
                        self.assertEqual(expected == "pro", "odometry" in names)
                        self.assertEqual(expected == "pro", "navigation" in names)
                        self.assertEqual(mode != "disabled", "fan" in names)
        with patch.dict(os.environ, {"M20_MODEL_VARIANT": "invalid"}), patch.object(device, "M20Nodes") as factory:
            with self.assertRaises(ValueError):
                device.build_plugins(shipped, "test", None)
            factory.assert_not_called()

    def test_disabled(self):
        self.assertEqual("error",build(None,"test",{}).dispatch("query",{})["state"])
