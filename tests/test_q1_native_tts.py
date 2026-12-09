"""Local contract/error-path tests: no ROS installation, network or audio device."""
import ast
import json
import os
import sys
import tempfile
import threading
import time
import unittest
import urllib.error
import urllib.request
import xml.etree.ElementTree as ET
from http.server import ThreadingHTTPServer
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import Mock, patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "primebot/q1"))
from sdk_network import FASTRTPS_NS, vendor_profile, wired_address, write_wired_profile
from tts import NativeTtsCard
from tts_transport import TtsTransport
from tts_worker import execute, interpret_response, make_request


def request_message():
    return NS(header=NS(header=NS(stamp=None)), request=NS(header=NS(stamp=None)),
              audio_volume=0, tts_req=NS(priority_level=NS(value=0), trace_id=""))


def common_response(status=1, code=0):
    return NS(status=NS(value=status), header=NS(code=code), message="")


def speech_response(request, success=True):
    return NS(header=common_response(0), tts_resp=NS(
        is_success=success, error_message="" if success else "rejected",
        trace_id=request.tts_req.trace_id, estimated_duration=0))


class CardTests(unittest.TestCase):
    def setUp(self):
        self.backend = Mock(closed=False)
        self.card = NativeTtsCard(0, self.backend)

    def test_g1_actions_resource_and_notify_contract(self):
        tree = ast.parse((ROOT / "unitree/g1/device.py").read_text())
        cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == "NativeTtsPlugin")
        method = next(n for n in cls.body if isinstance(n, ast.FunctionDef) and n.name == "get_tool")
        reference = ast.literal_eval(next(n.value for n in method.body if isinstance(n, ast.Return)))
        ours = self.card.get_tool()
        for key in ("name", "type", "multiInstance"):
            self.assertEqual(ours[key], reference[key])
        a, b = ours["inputSchema"], reference["inputSchema"]
        self.assertEqual(a["properties"]["action"]["enum"], b["properties"]["action"]["enum"])
        self.assertEqual(set(a["properties"]), set(b["properties"]))
        for key in ("x-resource", "x-hooks"):
            self.assertEqual(a[key], b[key])
        for action in b["x-action-params"]:
            self.assertEqual(a["x-action-params"][action]["params"],
                             b["x-action-params"][action]["params"])
        self.assertNotIn("x-completion", a)

    def test_invalid_text_and_voice_never_reach_sdk(self):
        for value in (None, "", "  \n", 4, True):
            with self.subTest(text=value), self.assertRaises(ValueError):
                self.card.dispatch("speak", {"text": value})
        for value in (True, 1, "0", 0.0, None):
            with self.subTest(voice=value), self.assertRaises(ValueError):
                self.card.dispatch("speak", {"text": "hello", "voice": value})
        self.backend.call.assert_not_called()

    def test_invalid_volume_never_reaches_sdk(self):
        for value in (None, True, -1, 101, "33", 33.0):
            with self.subTest(volume=value), self.assertRaises(ValueError):
                self.card.dispatch("set_volume", {"volume": value})
        self.backend.call.assert_not_called()

    def test_text_is_preserved_and_volume_boundaries_work(self):
        self.card.dispatch("speak", {"text": " 你好，测试。 "})
        self.backend.call.assert_called_once_with("speak", {"text": " 你好，测试。 ", "voice": 0})
        for volume in (0, 33, 100):
            self.card.dispatch("set_volume", {"volume": volume})
            self.backend.call.assert_called_with("set_volume", {"volume": volume})

    def test_lifecycle_does_not_make_vendor_calls(self):
        self.assertEqual(self.card.dispatch("start", {}), {"state": "ready"})
        result = self.card.dispatch("stop", {})
        self.assertEqual(result["state"], "idle")
        self.assertFalse(result["playback_cancelled"])
        self.backend.resume.assert_called_once()
        self.backend.close.assert_called_once()
        self.backend.call.assert_not_called()


class VendorTests(unittest.TestCase):
    def setUp(self):
        self.service = NS(Request=request_message)
        self.request = make_request(self.service, "speak", {"text": "hello"}, "stamp")

    def test_request_fields_match_the_installed_sdk(self):
        self.assertEqual(self.request.header.header.stamp, "stamp")
        self.assertEqual(self.request.tts_req.priority_level.value, 6)
        self.assertFalse(self.request.tts_req.is_interrupted)
        self.assertNotEqual(self.request.tts_req.trace_id,
                            make_request(self.service, "speak", {"text": "hello"}, "s").tts_req.trace_id)
        volume = make_request(self.service, "set_volume", {"volume": 33}, "vstamp")
        self.assertEqual(volume.request.header.stamp, "vstamp")
        self.assertEqual(volume.audio_volume, 33)

    def test_observed_unknown_common_header_does_not_override_speech_acceptance(self):
        result = interpret_response("speak", {"text": "hello"}, self.request,
                                    speech_response(self.request), {"raw": True})
        self.assertEqual(result["ret"], 0)
        self.assertTrue(result["accepted"])
        self.assertEqual(result["completion_level"], "vendor_acceptance")
        self.assertNotIn("action_id", result)
        self.assertNotIn("completed", result)

    def test_rejection_and_wrong_trace_are_not_success(self):
        response = speech_response(self.request, False)
        result = interpret_response("speak", {"text": "hello"}, self.request, response, {})
        self.assertEqual(result["error"], "vendor_rejected")
        response = speech_response(self.request)
        response.tts_resp.trace_id = "different-request"
        result = interpret_response("speak", {"text": "hello"}, self.request, response, {})
        self.assertEqual(result["error"], "trace_mismatch")
        self.assertTrue(result["execution_uncertain"])

    def test_explicit_vendor_failure_cannot_hide_behind_success_flag(self):
        response = speech_response(self.request)
        response.header.status.value = 2
        result = interpret_response("speak", {"text": "hello"}, self.request, response, {})
        self.assertEqual(result["error"], "inconsistent_vendor_response")
        self.assertTrue(result["execution_uncertain"])

    def test_volume_failure_or_unknown_cannot_be_reported_as_zero_success(self):
        for status in (0, 2, 4, 100):
            response = NS(response=common_response(status), audio_volume=0)
            result = interpret_response("get_volume", {}, None, response, {})
            self.assertEqual(result["error"], "vendor_error")
        response = NS(response=common_response(), audio_volume=33)
        self.assertEqual(interpret_response("get_volume", {}, None, response, {})["volume"], 33)
        response.audio_volume = 101
        self.assertEqual(interpret_response("get_volume", {}, None, response, {})["ret"], 1)

    def test_set_volume_checks_the_returned_value(self):
        response = NS(response=common_response(), audio_volume=30)
        result = interpret_response("set_volume", {"volume": 33}, None, response, {})
        self.assertEqual(result["error"], "volume_not_applied")

    def make_node(self):
        client = Mock()
        node = Mock()
        node.create_client.return_value = client
        return node, client

    def test_missing_service_sends_nothing(self):
        node, client = self.make_node()
        client.wait_for_service.return_value = False
        result = execute(node, Mock(), self.service, "speak", {"text": "hello"}, Mock())
        self.assertEqual(result["error"], "service_unavailable")
        self.assertFalse(result["execution_uncertain"])
        client.call_async.assert_not_called()

    def test_response_timeout_sends_exactly_once(self):
        node, client = self.make_node()
        future = client.call_async.return_value
        future.done.return_value = False
        result = execute(node, Mock(), self.service, "speak", {"text": "hello"}, Mock())
        self.assertEqual(result["error"], "response_timeout")
        self.assertTrue(result["execution_uncertain"])
        client.call_async.assert_called_once()
        future.result.assert_not_called()


class ProcessTests(unittest.TestCase):
    def worker(self, body, timeout=2):
        # Real local subprocesses exercise termination/IPC without ROS or network.
        runner = TtsTransport(0, timeout=timeout, command=[sys.executable, "-c", body])
        self.addCleanup(runner.close)
        return runner

    def wait_started(self, runner):
        deadline = time.monotonic() + 2
        while runner._process is None and time.monotonic() < deadline:
            time.sleep(0.005)
        self.assertIsNotNone(runner._process)
        return runner._process

    def test_valid_result_and_stopped_admission(self):
        runner = self.worker('import sys; sys.stdin.read(); print(\'Q1_TTS_RESULT:{"ret":0,"volume":33}\')')
        self.assertEqual(runner.call("get_volume", {})["volume"], 33)
        runner.close()
        self.assertEqual(runner.call("speak", {"text": "x"})["error"], "stopped")
        runner.resume()
        self.assertEqual(runner.call("get_volume", {})["ret"], 0)

    def test_outer_timeout_kills_worker_and_does_not_retry(self):
        with tempfile.TemporaryDirectory() as tmp:
            counter = str(Path(tmp) / "calls")
            body = ('import sys,time; from pathlib import Path; sys.stdin.read(); '
                    'p=Path(' + repr(counter) + '); p.write_text(p.read_text()+"x" if p.exists() else "x"); '
                    'time.sleep(10)')
            runner = self.worker(body, timeout=0.4)
            result = runner.call("speak", {"text": "hello"})
            self.assertEqual(result["error"], "worker_timeout")
            self.assertTrue(result["execution_uncertain"])
            self.assertEqual(Path(counter).read_text(), "x")
            self.assertIsNone(runner._process)

    def test_concurrent_request_is_rejected_and_stop_ends_active_worker(self):
        runner = self.worker('import sys,time; sys.stdin.read(); time.sleep(10)')
        results = []
        thread = threading.Thread(target=lambda: results.append(runner.call("speak", {"text": "hello"})))
        thread.start()
        process = self.wait_started(runner)
        self.assertEqual(runner.call("get_volume", {})["error"], "busy")
        runner.close()
        thread.join(timeout=3)
        self.assertFalse(thread.is_alive())
        self.assertIsNotNone(process.poll())
        self.assertEqual(results[0]["error"], "interrupted")
        self.assertTrue(results[0]["execution_uncertain"])

    def test_invalid_worker_output_is_not_a_success(self):
        runner = self.worker('print("not a protocol result")')
        self.assertEqual(runner.call("speak", {"text": "hello"})["error"], "worker_failed")


class NetworkTests(unittest.TestCase):
    XML = (f'<profiles xmlns="{FASTRTPS_NS}"><transport_descriptors><transport_descriptor>'
           '<transport_id>aimdk_udp_transport</transport_id><interfaceWhiteList>'
           '<address>old-address</address></interfaceWhiteList></transport_descriptor>'
           '</transport_descriptors></profiles>')

    def test_generated_profile_is_temporary_and_does_not_modify_source(self):
        with tempfile.TemporaryDirectory() as tmp:
            source = Path(tmp) / "vendor.xml"
            source.write_text(self.XML)
            with patch.dict(os.environ, {"Q1_ROBOT_IP": "10.1.1.100"}, clear=True), \
                    patch("sdk_network.wired_address", return_value="10.1.1.99"):
                before = dict(os.environ)
                with vendor_profile(source) as output:
                    root = ET.parse(output).getroot()
                    addresses = root.findall(f".//{{{FASTRTPS_NS}}}interfaceWhiteList/{{{FASTRTPS_NS}}}address")
                    self.assertEqual([x.text for x in addresses], ["10.1.1.99"])
                    self.assertNotEqual(Path(output), source)
                self.assertFalse(Path(output).exists())
                self.assertEqual(dict(os.environ), before)
            self.assertEqual(source.read_text(), self.XML)

    def test_explicit_profile_and_local_robot_do_not_require_a_wired_route(self):
        with patch.dict(os.environ, {"Q1_FASTDDS_PROFILE": "/explicit.xml"}, clear=True), \
                patch("sdk_network.wired_address") as wired:
            with vendor_profile("unused") as result:
                self.assertEqual(result, "/explicit.xml")
            wired.assert_not_called()
        with patch("sdk_network.subprocess.check_output", return_value='[{"type":"local","dev":"lo"}]'):
            self.assertIsNone(wired_address("10.1.1.100"))

    def test_route_through_gateway_is_rejected(self):
        route = '[{"dev":"lo","gateway":"10.1.1.1","prefsrc":"10.1.1.99"}]'
        with patch("sdk_network.subprocess.check_output", return_value=route):
            with self.assertRaisesRegex(RuntimeError, "No direct Ethernet route"):
                wired_address("10.1.1.100")


class McpTests(unittest.TestCase):
    def test_http_calls_use_plain_results_and_invalid_parameters_never_reach_sdk(self):
        from common.vendor_runtime import DriverBundle, make_handler
        backend = Mock(closed=False)
        backend.call.return_value = {"ret": 0, "volume": 33}
        bundle = DriverBundle([NativeTtsCard(0, backend)])
        server = ThreadingHTTPServer(("127.0.0.1", 0), make_handler(lambda: bundle, "test", "q1-test"))
        thread = threading.Thread(target=server.serve_forever, daemon=True)
        thread.start()

        def call(method, params):
            body = json.dumps({"jsonrpc": "2.0", "id": 1, "method": method, "params": params}).encode()
            url = "http://127.0.0.1:" + str(server.server_address[1]) + "/mcp"
            with urllib.request.urlopen(urllib.request.Request(
                    url, data=body, headers={"Content-Type": "application/json"}), timeout=2) as response:
                return json.load(response)

        try:
            tools = call("tools/list", {})["result"]["tools"]
            self.assertEqual(tools[0]["name"], "tts")
            data = call("tools/call", {"name": "tts", "arguments": {"action": "get_volume"}})
            self.assertEqual(json.loads(data["result"]["content"][0]["text"]), {"ret": 0, "volume": 33})
            backend.call.assert_called_once_with("get_volume", {})
            backend.call.reset_mock()
            data = call("tools/call", {"name": "tts", "arguments": {"action": "set_volume", "volume": True}})
            self.assertEqual(data["error"]["code"], -32602)
            backend.call.assert_not_called()
        finally:
            server.shutdown()
            server.server_close()
            thread.join(timeout=2)


if __name__ == "__main__":
    unittest.main()
