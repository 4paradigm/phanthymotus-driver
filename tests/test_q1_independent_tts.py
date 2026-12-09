"""Independent TTS checks; no ROS, robot, Core or physical action."""
import ast
import importlib.util
import json
import os
from pathlib import Path
import socket
import sys
import tempfile
import threading
import unittest
import urllib.request
from unittest.mock import Mock, patch
import xml.etree.ElementTree as ET

import yaml

ROOT = Path(__file__).resolve().parents[1]
DRIVER = ROOT / "primebot/q1_native_tts"
sys.path[:0] = [str(DRIVER), str(ROOT)]


def load_driver_module(name):
    spec = importlib.util.spec_from_file_location(f"q1_independent_{name}", DRIVER / f"{name}.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


entry = load_driver_module("main")
transport = load_driver_module("tts_transport")
network = load_driver_module("sdk_network")


class IndependentTtsTests(unittest.TestCase):
    def service(self):
        backend = Mock(closed=False)
        service = entry.NativeTtsService(0, entry.NativeTtsCard(0, backend))
        self.addCleanup(service.close)
        return service, backend

    def test_real_offline_mcp_without_sdk_or_registration(self):
        with patch("subprocess.Popen", side_effect=AssertionError("No SDK worker")), \
                patch.object(entry, "start_registration", side_effect=AssertionError("No registration")):
            entry.verify_sources()
            entry.offline_check()

    def test_startup_registers_only_independent_endpoint_and_sends_nothing(self):
        service, backend = self.service()
        self.assertEqual(service.server.server_address[0], "127.0.0.1")
        self.assertEqual([(t["name"], t["type"]) for t in service.bundle.get_all_tools()], [("tts", "actuator")])
        config = {"name": "PrimeBot Q1 Native TTS", "mcp_port": entry.DEFAULT_PORT}
        with patch.object(entry, "load_config", return_value=config), \
                patch.object(entry, "NativeTtsService", return_value=service), \
                patch.object(entry, "start_registration") as register, \
                patch.object(service.server, "serve_forever"), \
                patch("signal.signal"), patch("common.logsafe.install"):
            entry.run()
        register.assert_called_once_with(service.port, config, entry.DRIVER_ID, advertise_host="127.0.0.1")
        backend.resume.assert_called_once()
        backend.call.assert_not_called()
        backend.close.assert_called()

    def test_registration_failure_closes_own_card(self):
        service, backend = self.service()
        with patch.object(entry, "load_config", return_value={"mcp_port": entry.DEFAULT_PORT}), \
                patch.object(entry, "NativeTtsService", return_value=service), \
                patch.object(entry, "start_registration", side_effect=RuntimeError("mock registration")), \
                patch("signal.signal"), patch("common.logsafe.install"):
            with self.assertRaisesRegex(RuntimeError, "mock registration"):
                entry.run()
        backend.call.assert_not_called()
        backend.close.assert_called()

    def test_occupied_port_fails_before_card_start(self):
        with socket.socket() as occupied:
            occupied.bind(("127.0.0.1", 0))
            occupied.listen()
            backend = Mock(closed=False)
            with self.assertRaises(OSError):
                entry.NativeTtsService(occupied.getsockname()[1], entry.NativeTtsCard(0, backend))
            backend.resume.assert_not_called()
            backend.call.assert_not_called()

    def test_metadata_and_service_do_not_replace_existing_q1(self):
        metadata = yaml.safe_load((DRIVER / "driver.yaml").read_text())
        config = yaml.safe_load((DRIVER / "config.yaml").read_text())
        service_doc = yaml.safe_load((DRIVER / "deploy/service.yml").read_text())
        self.assertEqual(list(service_doc), ["primebot-q1-native-tts"])
        service = service_doc["primebot-q1-native-tts"]
        self.assertEqual(service["container_name"], "embodied-primebot-q1-native-tts")
        self.assertNotEqual(service["container_name"], "embodied-primebot-q1")
        self.assertEqual(metadata["id"], entry.DRIVER_ID)
        self.assertEqual(metadata["port"], config["mcp_port"])
        self.assertNotEqual(metadata["port"], 15748)
        self.assertEqual(metadata["cards"], [{"name": "tts", "type": "actuator"}])
        self.assertNotIn("privileged", service)
        self.assertNotIn("devices", service)
        self.assertNotIn("ipc", service)
        self.assertIs(config["enable_notifications"], True)

    def test_canvas_speak_accepts_text_without_voice(self):
        service, backend = self.service()
        backend.call.return_value = {"ret": 0, "accepted": True}
        thread = threading.Thread(target=service.server.serve_forever, daemon=True)
        thread.start()
        try:
            request = urllib.request.Request(
                "http://127.0.0.1:%d/mcp" % service.port,
                data=json.dumps({"jsonrpc": "2.0", "id": 1, "method": "tools/call", "params": {
                    "name": "tts", "arguments": {"action": "speak", "text": "A new sentence."}
                }}).encode(), headers={"Content-Type": "application/json"})
            opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))
            with opener.open(request, timeout=3) as response:
                result = json.load(response)["result"]
            self.assertTrue(json.loads(result["content"][0]["text"])["accepted"])
            backend.call.assert_called_once_with("speak", {"text": "A new sentence."})
        finally:
            service.server.shutdown()
            thread.join(timeout=3)

    def test_notifications_match_g1_by_default_and_allow_explicit_manual_mode(self):
        service = entry.NativeTtsService(0)
        self.addCleanup(service.close)
        schema = service.card.get_tool()["inputSchema"]
        self.assertEqual(schema["x-resource"], "mouth")
        self.assertEqual(schema["properties"]["action"]["enum"], ["speak", "get_volume", "set_volume"])
        self.assertEqual(schema["x-hooks"], {"on_notify": {"action": "speak"}})
        manual = entry.NativeTtsService(0, enable_notifications=False)
        self.addCleanup(manual.close)
        self.assertNotIn("x-hooks", manual.card.get_tool()["inputSchema"])
        self.assertNotIn("x-completion", schema)

    def test_enabled_contract_matches_g1_source_without_importing_hardware(self):
        tree = ast.parse((ROOT / "unitree/g1/device.py").read_text())
        plugin = next(node for node in tree.body if isinstance(node, ast.ClassDef)
                      and node.name == "NativeTtsPlugin")
        method = next(node for node in plugin.body if isinstance(node, ast.FunctionDef)
                      and node.name == "get_tool")
        reference = ast.literal_eval(next(node.value for node in method.body if isinstance(node, ast.Return)))
        service, _ = self.service()
        actual = service.card.get_tool()
        for key in ("name", "type", "multiInstance"):
            self.assertEqual(actual[key], reference[key])
        actual_schema, reference_schema = actual["inputSchema"], reference["inputSchema"]
        for key in ("x-resource", "x-hooks"):
            self.assertEqual(actual_schema[key], reference_schema[key])
        self.assertEqual(actual_schema["properties"]["action"]["enum"],
                         reference_schema["properties"]["action"]["enum"])
        expected_params = {key: value["params"] for key, value in reference_schema["x-action-params"].items()}
        expected_params["speak"] = ["text"]  # Q1 PlayTts uses the manufacturer's default voice.
        self.assertEqual({key: value["params"] for key, value in actual_schema["x-action-params"].items()},
                         expected_params)
        self.assertNotIn("voice", actual_schema["properties"])
        self.assertNotIn("x-completion", reference_schema)
        self.assertNotIn("x-completion", actual_schema)

    def test_legacy_canvas_voice_is_not_forwarded_to_worker(self):
        service, backend = self.service()
        service.card.dispatch("speak", {"text": "test", "voice": "0"})
        backend.call.assert_called_once_with("speak", {"text": "test"})

    def test_invalid_text_and_volume_never_reach_sdk(self):
        service, backend = self.service()
        for text in (None, 1, "", "  "):
            with self.subTest(text=text), self.assertRaises(ValueError):
                service.card.dispatch("speak", {"text": text})
        for volume in (-1, 101, "33", True):
            with self.subTest(volume=volume), self.assertRaises(ValueError):
                service.card.dispatch("set_volume", {"volume": volume})
        backend.call.assert_not_called()

    def test_invalid_notification_config_stops_before_service_creation(self):
        with patch.object(entry, "load_config", return_value={"enable_notifications": "false"}), \
                patch.object(entry, "NativeTtsService") as service, patch("common.logsafe.install"):
            with self.assertRaisesRegex(ValueError, "YAML boolean"):
                entry.run()
        service.assert_not_called()


class WorkerTransportTests(unittest.TestCase):
    def test_worker_logs_and_vendor_result(self):
        proc = Mock(returncode=0)
        proc.poll.return_value = 0
        proc.communicate.return_value = ('starting SDK\nQ1_TTS_RESULT:{"ret":7}\ncleanup log\n', '')
        with patch.object(transport.subprocess, "Popen", return_value=proc) as launch:
            result = transport.TtsTransport(0).call("speak", {"text": "测试"})
        self.assertEqual(result, {"ret": 7})
        launch.assert_called_once()
        (request,), kwargs = proc.communicate.call_args
        self.assertEqual(json.loads(request), {"action": "speak", "arguments": {"text": "测试"}})
        self.assertEqual(kwargs["timeout"], 20)

    def test_missing_invalid_and_unparseable_results_are_never_retried(self):
        for stdout, error in (("SDK failed\n", "worker_failed"),
                              ('Q1_TTS_RESULT:{"ret":true}\n', "worker_failed"),
                              ("Q1_TTS_RESULT:{\n", "transport_error")):
            with self.subTest(stdout=stdout):
                proc = Mock(returncode=1)
                proc.poll.return_value = 1
                proc.communicate.return_value = (stdout, "")
                with patch.object(transport.subprocess, "Popen", return_value=proc) as launch:
                    result = transport.TtsTransport(0).call("set_volume", {"volume": 33})
                self.assertEqual(result["error"], error)
                self.assertTrue(result["execution_uncertain"])
                launch.assert_called_once()

    def test_worker_launch_failure_is_not_execution_uncertain(self):
        with patch.object(transport.subprocess, "Popen", side_effect=OSError("worker missing")) as launch:
            result = transport.TtsTransport(0).call("speak", {"text": "offline test"})
        self.assertEqual(result["error"], "transport_error")
        self.assertFalse(result["execution_uncertain"])
        launch.assert_called_once()


class WiredProfileTests(unittest.TestCase):
    def test_direct_ethernet_route_rewrites_only_temporary_vendor_profile(self):
        ns = network.FASTRTPS_NS
        xml = (f'<profiles xmlns="{ns}"><transport_descriptors><transport_descriptor>'
               '<transport_id>aimdk_udp_transport</transport_id><interfaceWhiteList>'
               '<address>127.0.0.1</address></interfaceWhiteList></transport_descriptor>'
               '</transport_descriptors></profiles>')
        with tempfile.TemporaryDirectory() as tmp:
            source = Path(tmp) / "vendor.xml"
            source.write_text(xml)
            sys_net = Path(tmp) / "net"
            nic = sys_net / "eno1"
            (nic / "device").mkdir(parents=True)
            (nic / "type").write_text("1\n")
            (nic / "carrier").write_text("1\n")
            route = {"dev": "eno1", "prefsrc": "10.1.1.99"}
            with patch.dict(os.environ, {"Q1_ROBOT_IP": "10.1.1.100",
                                        "FASTDDS_DEFAULT_PROFILES_FILE": "/core.xml"}, clear=True), \
                    patch.object(network, "Path", side_effect=lambda p: sys_net if p == "/sys/class/net" else Path(p)), \
                    patch.object(network.subprocess, "check_output", return_value=json.dumps([route])) as route_call:
                with network.vendor_profile(source) as output:
                    self.assertNotEqual(Path(output), source)
                    addresses = ET.parse(output).findall(f".//{{{ns}}}interfaceWhiteList/{{{ns}}}address")
                    self.assertEqual([item.text for item in addresses], ["10.1.1.99"])
                self.assertFalse(Path(output).exists())
                self.assertEqual(os.environ["FASTDDS_DEFAULT_PROFILES_FILE"], "/core.xml")
                route_call.assert_called_once_with(["ip", "-j", "-4", "route", "get", "10.1.1.100"],
                                                   text=True, timeout=5)
                route_call.return_value = json.dumps([{**route, "gateway": "10.1.1.1"}])
                with self.assertRaisesRegex(RuntimeError, "No direct Ethernet route"):
                    network.wired_address("10.1.1.100")
            self.assertEqual(source.read_text(), xml)


if __name__ == "__main__":
    unittest.main()
