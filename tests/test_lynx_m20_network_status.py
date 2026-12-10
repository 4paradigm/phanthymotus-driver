import sys, unittest, pathlib
from unittest.mock import Mock,patch
from types import SimpleNamespace as N
DRIVER=pathlib.Path(__file__).resolve().parents[1]/"deep_robotics"/"lynx_m20"
sys.path.insert(0,str(DRIVER))
from network_status import build
import tempfile
from pathlib import Path
def test_conversion():
    from network_status import snapshot
    with tempfile.TemporaryDirectory() as d:
        p=Path(d);dev=p/"eth0";dev.mkdir();(dev/"operstate").write_text("up")
        (dev/"carrier").write_text("1")
        route=p/"route";route.write_text("Iface Destination Gateway Flags RefCnt Use Metric Mask\neth0 00000000 0100000A 0003 0 0 10 00000000\n")
        out=snapshot(p,route)
        assert out["interfaces"]["eth0"]["carrier"]==1
        assert out["default_ipv4_routes"][0]["gateway"]=="10.0.0.1"
        assert out["cellular_registered"] is None

class CardTest(unittest.TestCase):
    def test_conversion(self):test_conversion()
    def test_registration(self):
        self.assertIn('from network_status import build', (DRIVER/"device.py").read_text(encoding="utf-8"))
        self.assertIn('name: network_status,', (DRIVER/"driver.yaml").read_text(encoding="utf-8"))
        self.assertIn('network_status.py', (DRIVER/"Dockerfile").read_text(encoding="utf-8"))
        self.assertIn('network_status:', (DRIVER/"config.yaml").read_text(encoding="utf-8"))

    def test_plugin_contract(self):
        card = build(None, "test", {"enabled": True})
        self.assertEqual("network_status", type(card).PREFIX)
        self.assertEqual(card.PREFIX, card.get_tool()["name"])
        self.assertEqual("running", card.dispatch("start", {})["state"])
        with patch("network_status.snapshot", return_value={"default_ipv4_routes": [{"gateway": "10.0.0.1"}]}), patch("network_status.subprocess.run") as ping:
            self.assertEqual("ready", card.dispatch("query", {})["state"])
            ping.assert_not_called()
        self.assertEqual("idle", card.dispatch("stop", {})["state"])

    def test_probe_does_not_require_new_image_package(self):
        dockerfile = (DRIVER / "Dockerfile").read_text(encoding="utf-8")
        self.assertNotIn("iputils-ping", dockerfile)

    def test_explicit_gateway_probe(self):
        import subprocess
        base = {"default_ipv4_routes": [{"gateway": "10.0.0.1"}],
                "gateway_reachable": None, "gateway_rtt_ms": None}
        card = build(None, "test", {"enabled": True, "probe_default_gateway": True})
        cases = [
            (subprocess.CompletedProcess([], 0, stdout="64 bytes: time=0.42 ms"), True, 0.42),
            (subprocess.CompletedProcess([], 1, stdout="time=9 ms"), None, None),
            (subprocess.TimeoutExpired("ping", 2), None, None),
            (FileNotFoundError("ping"), None, None),
            (OSError("unavailable"), None, None),
        ]
        for outcome, reachable, rtt in cases:
            with self.subTest(outcome=outcome):
                with patch("network_status.snapshot", side_effect=lambda: dict(base)), patch("network_status.subprocess.run") as ping:
                    if isinstance(outcome, Exception):
                        ping.side_effect = outcome
                    else:
                        ping.return_value = outcome
                    result = card.dispatch("query", {})
                    self.assertEqual("ready", result["state"])
                    self.assertIs(result["gateway_reachable"], reachable)
                    self.assertEqual(rtt, result["gateway_rtt_ms"])
                    ping.assert_called_once_with(
                        ["ping", "-n", "-c", "1", "-W", "1", "10.0.0.1"],
                        capture_output=True, text=True, timeout=2)
        with patch("network_status.snapshot", return_value={**base, "default_ipv4_routes": []}), patch("network_status.subprocess.run") as ping:
            self.assertIsNone(card.dispatch("query", {})["gateway_reachable"])
            ping.assert_not_called()

    def test_default_registration_and_pro_deployment(self):
        import importlib.util, os
        from common.vendor_runtime import DriverBundle, load_config
        spec = importlib.util.spec_from_file_location("lynx_m20_network_status_device", DRIVER / "device.py")
        device = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(device)

        def fake_nodes(config, namespace, ros2):
            pro = config.get("model_variant") == "pro"
            streams = {"odometry": {"robot_topic": "/ODOM", "topic": "/test/odometry",
                                    "format": "data/odometry"}} if pro else {}
            return N(is_pro=pro, streams=streams, rtsp_streams={}, motion_event_topic="/test/motion_events")

        with patch.dict(os.environ, {"CONFIG_PATH": str(DRIVER / "config.yaml")}):
            shipped = load_config(str(DRIVER / "main.py"))
        self.assertIs(shipped["network_status"]["enabled"], True)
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
                            config.pop("network_status", None)
                        elif mode == "disabled":
                            config["network_status"] = {"enabled": False}
                        bundle = DriverBundle(device.build_plugins(config, "test", None))
                        names = {tool["name"] for tool in bundle.get_all_tools()}
                        self.assertEqual(expected, config["model_variant"])
                        self.assertEqual(expected == "pro", "odometry" in names)
                        self.assertEqual(expected == "pro", "navigation" in names)
                        self.assertEqual(mode != "disabled", "network_status" in names)
        with patch.dict(os.environ, {"M20_MODEL_VARIANT": "invalid"}), patch.object(device, "M20Nodes") as factory:
            with self.assertRaises(ValueError):
                device.build_plugins(shipped, "test", None)
            factory.assert_not_called()

    def test_query_no_boot_side_effect(self):
        card=build(None,"test",{})
        card.start()
        self.assertEqual("error",card.dispatch("query",{})["state"])
        self.assertEqual("idle",card.dispatch("stop",{})["state"])
