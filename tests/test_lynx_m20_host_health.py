import importlib.util
import os
import sys,unittest,tempfile
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch
DRIVER=Path(__file__).resolve().parents[1]/"deep_robotics/lynx_m20"
sys.path.insert(0,str(DRIVER))
from common.vendor_runtime import DriverBundle, load_config
from host_health import HostMetrics, memory
from optional_query import QueryCard


class QueryCardContractTest(unittest.TestCase):
    def test_plugin_prefix_matches_tool_name(self):
        from host_health import build
        card = build(None, "test", {"enabled": True})
        self.assertEqual("host_health", type(card).PREFIX)
        self.assertEqual(card.PREFIX, card.get_tool()["name"])

    def test_sensor_lifecycle_and_query_payload(self):
        payload = {"cpu_usage_pct": 25.0, "available": True}
        card = QueryCard("host_health", "Host health", {"enabled": True}, lambda: payload)
        bundle = DriverBundle([card])
        self.assertEqual({"state": "running"}, bundle.dispatch("host_health", {"action": "start"}))
        result = bundle.dispatch("host_health", {"action": "query"})
        self.assertIsInstance(result, dict)
        self.assertEqual(25.0, result["cpu_usage_pct"])
        self.assertIs(result["available"], True)
        self.assertIn("received_at", result)
        self.assertEqual({"state": "idle"}, bundle.dispatch("host_health", {"action": "stop"}))

    def test_disabled_card_rejects_start_and_query(self):
        card = QueryCard("host_health", "Host health", {"enabled": False}, lambda: {})
        for action in ("start", "query"):
            self.assertEqual({"state": "error", "error": "disabled"}, card.dispatch(action, {}))


class RegistrationTest(unittest.TestCase):
    def setUp(self):
        spec = importlib.util.spec_from_file_location("lynx_m20_host_health_device", DRIVER / "device.py")
        self.device = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(self.device)
        with patch.dict(os.environ, {"CONFIG_PATH": str(DRIVER / "config.yaml")}):
            self.config = load_config(str(DRIVER / "main.py"))

    def bundle(self, config):
        nodes = SimpleNamespace(is_pro=False, streams={}, rtsp_streams={}, motion_event_topic="/test/motion_events")
        with patch.object(self.device, "M20Nodes", return_value=nodes):
            return DriverBundle(self.device.build_plugins(config, "test", None))

    def test_deployed_model_variant_controls_pro_tools(self):
        def make_nodes(config, namespace, ros2):
            pro = config.get("model_variant", "standard") == "pro"
            streams = {"odometry": {"robot_topic": "/ODOM", "topic": "/test/odometry",
                                    "format": "data/odometry"}} if pro else {}
            return SimpleNamespace(is_pro=pro, streams=streams, rtsp_streams={},
                                   motion_event_topic="/test/motion_events")

        for env, yaml_variant, expected in (
            ("pro", "standard", "pro"),
            ("standard", "pro", "standard"),
            (None, "pro", "pro"),
            (None, "standard", "standard"),
        ):
            with self.subTest(env=env, yaml=yaml_variant):
                config = {**self.config, "model_variant": yaml_variant}
                with patch.dict(os.environ, {}, clear=True):
                    if env is not None:
                        os.environ["M20_MODEL_VARIANT"] = env
                    with patch.object(self.device, "M20Nodes", side_effect=make_nodes) as factory:
                        bundle = DriverBundle(self.device.build_plugins(config, "test", None))
                    self.assertEqual(expected, factory.call_args.args[0]["model_variant"])
                    tools = {t["name"] for t in bundle.get_all_tools()}
                    self.assertIn("host_health", tools)
                    self.assertEqual(expected == "pro", "odometry" in tools)
                    self.assertEqual(expected == "pro", "navigation" in tools)
                    self.assertEqual("云深处山猫 M20 Pro" if expected == "pro" else "云深处山猫 M20",
                                     config["name"])

    def test_invalid_model_variant_fails_before_hardware_initialization(self):
        with patch.dict(os.environ, {"M20_MODEL_VARIANT": "typo"}):
            with patch.object(self.device, "M20Nodes") as factory:
                with self.assertRaises(ValueError):
                    self.device.build_plugins(self.config, "test", None)
                factory.assert_not_called()

    def test_shipped_config_registers_host_health(self):
        self.assertIs(self.config["host_health"]["enabled"], True)
        bundle = self.bundle(self.config)
        matches = [t for t in bundle.get_all_tools() if t["name"] == "host_health"]
        self.assertEqual(["sensor"], [t["type"] for t in matches])
        self.assertEqual("ready", bundle.dispatch("host_health", {"action": "query"})["state"])

    def test_legacy_config_defaults_to_enabled(self):
        self.config.pop("host_health", None)
        bundle = self.bundle(self.config)
        self.assertIn("host_health", [t["name"] for t in bundle.get_all_tools()])
        self.assertEqual("ready", bundle.dispatch("host_health", {"action": "query"})["state"])

    def test_explicit_disable_omits_card(self):
        self.config["host_health"]["enabled"] = False
        bundle = self.bundle(self.config)
        self.assertNotIn("host_health", [t["name"] for t in bundle.get_all_tools()])
        self.assertIsNone(bundle.dispatch("host_health", {"action": "query"}))


class HostTest(unittest.TestCase):
    def test_cpu_memory_and_thermal(self):
        with tempfile.TemporaryDirectory() as d:
            p=Path(d);z=p/"thermal_zone0";z.mkdir()
            (z/"type").write_text("soc")
            (z/"temp").write_text("39769")
            (p/"meminfo").write_text("MemTotal: 1000 kB\nMemAvailable: 250 kB\n")
            (p/"stat").write_text("cpu 10 0 10 80 0 0 0 0\n")
            m=HostMetrics(p,p,p)
            a=m.snapshot()
            self.assertIsNone(a["cpu_usage_pct"])
            self.assertEqual(75,a["memory"]["used_pct"])
            self.assertEqual(39.769,a["temperatures"][0]["temperature_c"])
            self.assertIsNone(a["remote_hosts"]["AOS"])
            (p/"stat").write_text("cpu 30 0 10 100 0 0 0 0\n")
            self.assertEqual(50,m.snapshot()["cpu_usage_pct"])
    def test_missing_and_invalid(self):
        with tempfile.TemporaryDirectory() as d:
            p=Path(d)
            (p/"meminfo").write_text("MemTotal: 1 kB\nMemAvailable: 9 kB\n")
            s=HostMetrics(p,p,p).snapshot()
            self.assertFalse(s["available"])
            self.assertIsNone(s["memory"])
            self.assertEqual([],s["temperatures"])
    def test_no_counter_reset_as_valid_usage(self):
        with tempfile.TemporaryDirectory() as d:
            p=Path(d);m=HostMetrics(p,p,p)
            (p/"stat").write_text("cpu 10 0 10 80 0 0 0 0\n")
            m.snapshot()
            (p/"stat").write_text("cpu 1 0 1 8 0 0 0 0\n")
            self.assertIsNone(m.snapshot()["cpu_usage_pct"])
