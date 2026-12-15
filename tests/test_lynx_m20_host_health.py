import importlib.util
import json
import types
import os
import sys,unittest,tempfile
import threading
import time
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch
DRIVER=Path(__file__).resolve().parents[1]/"deep_robotics/lynx_m20"
sys.path.insert(0,str(DRIVER))
from common.vendor_runtime import DriverBundle, load_config
from host_health import HostMetrics, memory
from optional_query import QueryCard, json_publisher


class JsonPublisherTest(unittest.TestCase):
    def test_bridge_publisher_registers_a_drainable_lane(self):
        string = type("String", (), {})
        core = Mock()
        with patch.dict(sys.modules, {"std_msgs.msg": SimpleNamespace(String=string)}):
            publish = json_publisher(SimpleNamespace(core=core, core_bridge=core), "/test/host")
        core.create_publisher.assert_called_once_with(string, "/test/host", 10, drainable=True)
        publish.fence()
        core.create_publisher.return_value.fence.assert_called_once()
        core.start.assert_not_called()

    def test_publishes_json_string_on_core_topic(self):
        class FakeString:
            def __init__(self):
                self.data = ""

        std_msgs = types.ModuleType("std_msgs")
        std_msgs_msg = types.ModuleType("std_msgs.msg")
        std_msgs_msg.String = FakeString
        std_msgs.msg = std_msgs_msg
        publisher = Mock()
        core = SimpleNamespace(create_publisher=Mock(return_value=publisher))
        nodes = SimpleNamespace(core=core)
        topic = "/test/lynx_m20/host_health"
        sample = {"state": "ready", "cpu_usage_pct": 24.5}

        with patch.dict(sys.modules, {"std_msgs": std_msgs, "std_msgs.msg": std_msgs_msg}):
            publish = json_publisher(nodes, topic)
            publish(sample)

        core.create_publisher.assert_called_once_with(FakeString, topic, 10)
        message = publisher.publish.call_args.args[0]
        self.assertIsInstance(message, FakeString)
        self.assertEqual(sample, json.loads(message.data))


class QueryCardContractTest(unittest.TestCase):
    def test_stop_waits_for_bridge_lane_and_failed_drain_can_be_retried(self):
        published = threading.Event()
        output = lambda _: published.set()
        output.fence = Mock(side_effect=[TimeoutError("pending"), None])
        card = QueryCard("host_health", "Host health", {"enabled": True},
                         lambda: {"available": True}, namespace="test", publish=output)
        self.addCleanup(card.stop)
        card.dispatch("start", {})
        self.assertTrue(published.wait(2))
        self.assertEqual("error", card.dispatch("stop", {})["state"])
        self.assertEqual("stop_unconfirmed", card.dispatch("info", {})["stream_state"])
        self.assertEqual("error", card.dispatch("start", {})["state"])
        self.assertEqual("idle", card.dispatch("stop", {})["state"])
        self.assertEqual(2, output.fence.call_count)
        self.assertEqual("idle", card.dispatch("stop", {})["state"])
        self.assertEqual(2, output.fence.call_count)

    def test_worker_start_failure_can_stop_and_retry(self):
        published = threading.Event()
        card = QueryCard("host_health", "Host health", {"enabled": True},
                         lambda: {"available": True}, namespace="test",
                         publish=lambda _: published.set())
        self.addCleanup(card.stop)
        with patch("optional_query.threading.Thread.start", side_effect=RuntimeError("no thread")):
            self.assertEqual("error", card.dispatch("start", {})["state"])
        self.assertEqual("idle", card.dispatch("stop", {})["state"])
        self.assertEqual("running", card.dispatch("start", {})["state"])
        self.assertTrue(published.wait(2))

    def test_stop_cancels_an_inflight_sample_before_it_can_publish(self):
        entered, release, stopped = threading.Event(), threading.Event(), threading.Event()
        published = []

        def collect():
            entered.set()
            release.wait(2)
            return {"available": True}

        card = QueryCard("host_health", "Host health", {"enabled": True}, lambda: {},
                         namespace="test", publish=published.append, stream_query=collect)
        self.addCleanup(card.stop)
        self.addCleanup(release.set)
        card.dispatch("start", {})
        self.assertTrue(entered.wait(2))
        result = []

        def stop():
            result.append(card.dispatch("stop", {}))
            stopped.set()

        stopper = threading.Thread(target=stop)
        stopper.start()
        deadline = time.monotonic() + 1
        while card.dispatch("info", {})["running"] and time.monotonic() < deadline:
            time.sleep(0.005)
        self.assertFalse(card.dispatch("info", {})["running"])
        self.assertFalse(stopped.is_set())
        release.set()
        self.assertTrue(stopped.wait(2))
        stopper.join(1)
        self.assertEqual([{"state": "idle"}], result)
        self.assertEqual([], published)

    def test_plugin_prefix_matches_tool_name(self):
        from host_health import build
        with patch("optional_query.json_publisher", return_value=lambda _: None):
            card = build(None, "test", {"enabled": True})
        self.assertEqual("host_health", type(card).PREFIX)
        self.assertEqual(card.PREFIX, card.get_tool()["name"])

    def test_sensor_lifecycle_and_query_payload(self):
        payload = {"cpu_usage_pct": 25.0, "available": True}
        card = QueryCard("host_health", "Host health", {"enabled": True}, lambda: payload,
                         namespace="test", publish=lambda _: None)
        bundle = DriverBundle([card])
        self.assertEqual({"state": "running"}, bundle.dispatch("host_health", {"action": "start"}))
        result = bundle.dispatch("host_health", {"action": "query"})
        self.assertIsInstance(result, dict)
        self.assertEqual(25.0, result["cpu_usage_pct"])
        self.assertIs(result["available"], True)
        self.assertIn("received_at", result)
        self.assertEqual({"state": "idle"}, bundle.dispatch("host_health", {"action": "stop"}))

    def test_disabled_card_rejects_start_and_query(self):
        card = QueryCard("host_health", "Host health", {"enabled": False}, lambda: {},
                         namespace="test", publish=lambda _: None)
        for action in ("start", "query"):
            self.assertEqual({"state": "error", "error": "disabled"}, card.dispatch(action, {}))


    def test_periodic_stream_lifecycle_and_independent_query(self):
        samples = []
        published = threading.Event()
        def publish(sample):
            samples.append(sample)
            published.set()
        card = QueryCard("host_health", "Host health", {"enabled": True, "frequency_hz": 10},
                         lambda: {"cpu_usage_pct": 25}, namespace="test", publish=publish,
                         stream_query=lambda: {"cpu_usage_pct": 50})
        bundle = DriverBundle([card])
        bundle.start_all()
        self.addCleanup(bundle.stop_all)
        self.assertFalse(published.wait(0.15))
        self.assertEqual([{"topic": "/test/lynx_m20/host_health", "format": "data/json"}],
                         card.get_tool()["topic_out"])
        self.assertEqual("running", bundle.dispatch("host_health", {"action": "start"})["state"])
        self.assertTrue(published.wait(2))
        published.clear()
        self.assertEqual("running", bundle.dispatch("host_health", {"action": "start"})["state"])
        self.assertTrue(published.wait(2))
        self.assertEqual(50, samples[-1]["cpu_usage_pct"])
        self.assertEqual(25, bundle.dispatch("host_health", {"action": "query"})["cpu_usage_pct"])
        self.assertTrue(bundle.dispatch("host_health", {"action": "info"})["running"])
        self.assertEqual("idle", bundle.dispatch("host_health", {"action": "stop"})["state"])
        self.assertEqual("idle", bundle.dispatch("host_health", {"action": "stop"})["state"])
        published.clear()
        self.assertFalse(published.wait(0.25))
        self.assertEqual(25, bundle.dispatch("host_health", {"action": "query"})["cpu_usage_pct"])
        self.assertEqual("running", bundle.dispatch("host_health", {"action": "start"})["state"])
        self.assertTrue(published.wait(2))

    def test_failed_periodic_sample_replaces_old_data(self):
        failed = threading.Event()
        samples = []
        def collect():
            if samples:
                raise OSError("unavailable")
            return {"cpu_usage_pct": 25}
        def publish(sample):
            samples.append(sample)
            if sample["state"] == "error":
                failed.set()
        card = QueryCard("host_health", "Host health", {"enabled": True, "frequency_hz": 10},
                         lambda: {}, namespace="test", publish=publish, stream_query=collect)
        self.addCleanup(card.stop)
        card.dispatch("start", {})
        self.assertTrue(failed.wait(2))
        info = card.dispatch("info", {})
        self.assertEqual("error", info["state"])
        self.assertFalse(info["available"])
        self.assertNotIn("cpu_usage_pct", info)


class RegistrationTest(unittest.TestCase):
    def setUp(self):
        spec = importlib.util.spec_from_file_location("lynx_m20_host_health_device", DRIVER / "device.py")
        self.device = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(self.device)
        with patch.dict(os.environ, {"CONFIG_PATH": str(DRIVER / "config.yaml")}):
            self.config = load_config(str(DRIVER / "main.py"))

    def bundle(self, config):
        nodes = SimpleNamespace(is_pro=False, streams={}, rtsp_streams={}, motion_event_topic="/test/motion_events", core_bridge=None)
        with patch.object(self.device, "M20Nodes", return_value=nodes), \
                patch("optional_query.json_publisher", return_value=lambda _: None):
            return DriverBundle(self.device.build_plugins({**config, "battery": {"enabled": False}}, "test", None))

    def test_deployed_model_variant_controls_pro_tools(self):
        def make_nodes(config, namespace, ros2):
            pro = config.get("model_variant", "standard") == "pro"
            streams = {"odometry": {"robot_topic": "/ODOM", "topic": "/test/odometry",
                                    "format": "data/odometry"}} if pro else {}
            return SimpleNamespace(is_pro=pro, streams=streams, rtsp_streams={},
                                   motion_event_topic="/test/motion_events", core_bridge=None)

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
                    with patch.object(self.device, "M20Nodes", side_effect=make_nodes) as factory, \
                            patch("optional_query.json_publisher", return_value=lambda _: None):
                        bundle = DriverBundle(self.device.build_plugins({**config, "battery": {"enabled": False}}, "test", None))
                    self.assertEqual(expected, factory.call_args.args[0]["model_variant"])
                    tools = {t["name"] for t in bundle.get_all_tools()}
                    self.assertIn("host_health", tools)
                    self.assertEqual(expected == "pro", "odometry" in tools)
                    self.assertEqual(expected == "pro", "navigation" in tools)
                    self.assertEqual(yaml_variant, config["model_variant"])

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
    def test_default_pwm_path_uses_container_read_only_sysfs(self):
        from host_health import DEFAULT_PWM_ROOT
        self.assertEqual(Path("/sys/class/hwmon"), DEFAULT_PWM_ROOT)

    def test_fan_pwm_in_host_metrics(self):
        with tempfile.TemporaryDirectory() as d:
            root = Path(d)
            metrics = HostMetrics(root, root, root, hwmon=root)
            self.assertIsNone(metrics.snapshot()["pwm_raw"])
            other = root / "hwmon0"
            other.mkdir()
            (other / "name").write_text("unrelated")
            (other / "pwm1").write_text("99")
            self.assertIsNone(metrics.snapshot()["pwm_raw"])
            fan = root / "hwmon7"
            fan.mkdir()
            (fan / "name").write_text("pwmfan")
            for value, expected in (("255", 255), ("0", 0), ("128", 128),
                                    ("-1", None), ("256", None), ("bad", None)):
                (fan / "pwm1").write_text(value)
                sample = metrics.snapshot()
                self.assertEqual(expected, sample["pwm_raw"])
                if expected is not None:
                    self.assertTrue(sample["available"])
            (fan / "pwm1").write_text("255")
            second = root / "hwmon8"
            second.mkdir()
            (second / "name").write_text("pwmfan")
            (second / "pwm1").write_text("100")
            self.assertIsNone(metrics.snapshot()["pwm_raw"])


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
            self.assertAlmostEqual(a["storage"]["used_bytes"] / a["storage"]["total_bytes"] * 100,
                                   a["storage"]["used_pct"])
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

    def test_partial_cpu_counter_reset_is_not_valid_usage(self):
        with tempfile.TemporaryDirectory() as d:
            p=Path(d);m=HostMetrics(p,p,p)
            (p/"stat").write_text("cpu 10 10 10 80 0 0 0 0\n")
            m.snapshot()
            (p/"stat").write_text("cpu 50 1 10 100 0 0 0 0\n")
            self.assertIsNone(m.snapshot()["cpu_usage_pct"])


import copy
import threading
import unittest
from unittest.mock import patch

from host_health import build, display_sample


class DisplayContractTest(unittest.TestCase):
    def test_compact_display_retains_units_and_zero(self):
        sample = {
            "state": "ready", "received_at": 1797081567.206, "available": True,
            "cpu_usage_pct": 35.961, "pwm_raw": 255,
            "memory": {"total_bytes": 16453758976, "available_bytes": 14516588544,
                       "used_pct": 11.773},
            "storage": {"total_bytes": 19256442880, "used_bytes": 5307916288,
                        "used_pct": 27.564},
            "temperatures": [{"type": "soc-thermal", "temperature_c": 49},
                             {"type": "gpu-thermal", "temperature_c": 47.153},
                             {"type": "npu-thermal", "temperature_c": 48.076}],
            "remote_hosts": {"AOS": None, "NOS": None},
        }
        original = copy.deepcopy(sample)
        out = display_sample(sample)
        self.assertEqual(35.96, out["cpu_usage_pct"])
        self.assertEqual(11.77, out["mem_used_pct"])
        self.assertEqual(15.32, out["mem_total_gib"])
        self.assertEqual(1.8, out["mem_used_gib"])
        self.assertEqual(27.56, out["disk_used_pct"])
        self.assertEqual(49, out["max_temp_c"])
        self.assertEqual(47.15, out["gpu_temp_c"])
        self.assertEqual(255, out["pwm_raw"])
        self.assertEqual("AOS/NOS unknown", out["remote_status"])
        self.assertTrue(all(not isinstance(v, (dict, list)) for v in out.values()))
        self.assertEqual(original, sample)
        self.assertEqual(0, display_sample({**sample, "pwm_raw": 0})["pwm_raw"])
        failed = display_sample({"state": "error", "available": False, "error": "unavailable"})
        self.assertEqual(set(out), set(failed))
        self.assertIsNone(failed["pwm_raw"])
        self.assertIsNone(failed["max_temp_c"])
        self.assertEqual("unavailable", failed["error"])
        self.assertFalse(failed["available"])

    def test_real_card_stream_is_compact_but_mcp_raw(self):
        sample = {"available": True, "cpu_usage_pct": 25, "pwm_raw": 0,
                  "memory": {"used_pct": 20}, "temperatures": []}
        samples = []
        published = threading.Event()
        def publish(frame):
            samples.append(frame)
            published.set()
        with patch("host_health.HostMetrics.snapshot", return_value=sample), patch(
                "optional_query.json_publisher", return_value=publish):
            card = build(None, "test", {"enabled": True, "frequency_hz": 10})
            self.addCleanup(card.stop)
            self.assertEqual("running", card.dispatch("start", {})["state"])
            self.assertTrue(published.wait(2))
            self.assertEqual(20, samples[-1]["mem_used_pct"])
            self.assertNotIn("memory", samples[-1])
            self.assertEqual(sample["memory"], card.info()["memory"])
            self.assertEqual(sample["memory"], card.dispatch("query", {})["memory"])
            self.assertEqual("idle", card.stop()["state"])
