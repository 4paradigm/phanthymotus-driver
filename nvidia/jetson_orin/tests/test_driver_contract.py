"""Contract tests for nvidia/jetson_orin metadata, MCP HTTP server, and repo lint checks."""

from __future__ import annotations

from http.server import ThreadingHTTPServer
import json
from pathlib import Path
import subprocess
import sys
import threading
import unittest
import urllib.request

import yaml

from common.vendor_runtime import DriverBundle, make_handler
from nvidia.jetson_orin.bluetooth_audio import BluetoothAudioManager, BluetoothReadiness
from nvidia.jetson_orin.device import build_plugins
from nvidia.jetson_orin.pulse_audio import AudioCoordinator

ROOT = Path(__file__).resolve().parents[3]
BUNDLE = ROOT / "nvidia" / "jetson_orin"


class JetsonOrinContractTests(unittest.TestCase):
    def test_two_level_layout_and_port_agreement(self):
        driver = yaml.safe_load((BUNDLE / "driver.yaml").read_text(encoding="utf-8"))
        config = yaml.safe_load((BUNDLE / "config.yaml").read_text(encoding="utf-8"))
        dockerfile = (BUNDLE / "Dockerfile").read_text(encoding="utf-8")

        self.assertEqual((BUNDLE / "driver.yaml").relative_to(ROOT).parts[:2], ("nvidia", "jetson_orin"))
        self.assertEqual(driver["hardware_provider"], "nvidia")
        self.assertEqual(driver["hardware_model"], "jetson_orin")
        self.assertEqual(driver["port"], 15754)
        self.assertEqual(config["mcp_port"], 15754)
        self.assertEqual(driver["mcp_url"], "http://localhost:15754/mcp")
        self.assertIn("EXPOSE 15754", dockerfile)
        self.assertEqual(config["ros_namespace"], "jetson_orin")

    def test_service_yml_passes_dds_isolation_check(self):
        result = subprocess.run(
            [sys.executable, str(ROOT / "scripts" / "check_service_yml.py"), "nvidia/jetson_orin"],
            cwd=ROOT,
            capture_output=True,
            text=True,
        )
        self.assertEqual(result.returncode, 0, msg=result.stdout + result.stderr)

    def test_cards_match_driver_yaml_and_mcp_http_roundtrip(self):
        driver = yaml.safe_load((BUNDLE / "driver.yaml").read_text(encoding="utf-8"))
        config = yaml.safe_load((BUNDLE / "config.yaml").read_text(encoding="utf-8"))

        class _StubPulse:
            def has_bluetooth_module(self):
                return True

            def list_sources(self):
                return []

            def list_sinks(self):
                return []

        class _StubBt:
            def check_readiness(self):
                return BluetoothReadiness(available=True, adapter_found=True, adapter_powered=True, bluetoothd_audio_enabled=True)

            def list_devices(self):
                return []

        coord = AudioCoordinator({}, pulse=_StubPulse(), bluetooth=BluetoothAudioManager({}, backend=_StubBt()))
        plugins = build_plugins(
            config,
            config["ros_namespace"],
            None,
            audio_coordinator=coord,
            camera_enumerator=lambda: [],
        )
        bundle = DriverBundle(plugins)

        tools = bundle.get_all_tools()
        self.assertEqual([(t["name"], t["type"]) for t in tools], [(c["name"], c["type"]) for c in driver["cards"]])
        self.assertEqual([t["name"] for t in tools], ["ext_camera", "ext_mic", "ext_speaker"])
        self.assertTrue(all(t.get("multiInstance") is True for t in tools))

        # Spin up real ephemeral MCP HTTP server and verify initialize + tools/list + tools/call.
        server = ThreadingHTTPServer(("127.0.0.1", 0), make_handler(lambda: bundle, "nvidia-jetson-orin", driver["id"]))
        port = server.server_address[1]
        thread = threading.Thread(target=server.serve_forever, daemon=True)
        thread.start()
        try:
            def rpc(method, params=None, req_id=1):
                body = json.dumps({"jsonrpc": "2.0", "id": req_id, "method": method, "params": params or {}}).encode()
                req = urllib.request.Request(
                    f"http://127.0.0.1:{port}/mcp",
                    data=body,
                    headers={"Content-Type": "application/json"},
                    method="POST",
                )
                with urllib.request.urlopen(req, timeout=3) as resp:
                    return json.loads(resp.read().decode())

            init = rpc("initialize")
            self.assertEqual(init["result"]["serverInfo"]["name"], "nvidia-jetson-orin")

            listed = rpc("tools/list", req_id=2)
            self.assertEqual([t["name"] for t in listed["result"]["tools"]], ["ext_camera", "ext_mic", "ext_speaker"])

            called = rpc("tools/call", {"name": "ext_mic", "arguments": {"action": "info", "instance_id": "m1"}}, req_id=3)
            payload = json.loads(called["result"]["content"][0]["text"])
            self.assertEqual(payload["state"], "idle")
            self.assertEqual(payload["topic_out"][0]["topic"], "/jetson_orin/ext_mic/m1/audio")
        finally:
            server.shutdown()
            server.server_close()
            thread.join(timeout=2)


if __name__ == "__main__":
    unittest.main()
