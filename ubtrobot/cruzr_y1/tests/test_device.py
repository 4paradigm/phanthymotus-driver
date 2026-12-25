"""Contract tests for Cruzr Y1 cards; no ROSA SDK or robot is required."""

from __future__ import annotations

import threading
import unittest
import re
import subprocess
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import yaml

from device import WorkerClient, WorkerError, build_plugins
from cards import BaseDrivePlugin, MotionGate
from unittest.mock import patch


class FakeWorker:
    def __init__(self):
        self.calls = []

    def health(self):
        return {"state": "ready"}

    def call(self, method, **params):
        self.calls.append((method, params))
        return {"accepted": True}


class CardContractTests(unittest.TestCase):

    def test_driver_manifest_matches_enabled_cards(self):
        root = Path(__file__).resolve().parents[1]
        config = yaml.safe_load((root / "config.yaml").read_text())
        manifest = yaml.safe_load((root / "driver.yaml").read_text())
        # build.sh parses this list with awk, so valid YAML alone is insufficient.
        build_script = (root.parents[1] / "build.sh").read_text()
        parser = re.search(r"(?ms)^_parse_yaml_list\(\) \{.*?^\}", build_script).group()
        extras = subprocess.check_output(
            ["bash", "-c", parser + '\n_parse_yaml_list "$1" build_context_extras',
             "context-check", str(root / "driver.yaml")], text=True).splitlines()
        self.assertEqual(manifest["build_context_extras"], extras)
        plugins = build_plugins(config, "test", None)
        definitions = [p.get_tool() for p in plugins]
        self.assertEqual([card["name"] for card in manifest["cards"]],
                         [item["name"] for item in definitions])
        self.assertEqual([card["type"] for card in manifest["cards"]],
                         [item["type"] for item in definitions])

    def test_mcp_port_is_consistent_and_not_used_by_another_driver(self):
        root = Path(__file__).resolve().parents[1]
        config = yaml.safe_load((root / 'config.yaml').read_text())
        manifest = yaml.safe_load((root / 'driver.yaml').read_text())
        port = config['mcp_port']
        self.assertTrue(15700 <= port <= 15799)
        self.assertEqual(port, manifest['port'])
        self.assertEqual(f'http://localhost:{port}/mcp', manifest['mcp_url'])
        self.assertRegex((root / 'Dockerfile').read_text(), rf'(?m)^EXPOSE {port}$')
        for path in root.parents[1].glob('*/*/driver.yaml'):
            if path.resolve() == (root / 'driver.yaml').resolve():
                continue
            match = re.search(r'(?m)^port:\s*(\d+)\s*$', path.read_text())
            if match:
                self.assertNotEqual(port, int(match[1]), f'MCP port collision: {path}')

    def test_base_rejects_invalid_limits_and_hidden_legacy_commands(self):
        worker = FakeWorker()
        for config in ({'max_linear_speed_mps': 0}, {'max_angular_speed_rad_s': float('nan')},
                       {'watchdog_ms': 19}, {'watchdog_ms': 1001}):
            with self.subTest(config=config), self.assertRaises(ValueError):
                BaseDrivePlugin(config, worker, MotionGate())
        card = BaseDrivePlugin({}, worker, MotionGate())
        with patch('cards.threading.Thread') as thread:
            for action in ('drive', 'brake', 'park', 'enter_free_drive'):
                self.assertEqual('error', card.dispatch(action, {})['state'])
            self.assertEqual('idle', card.start()['state'])
            self.assertEqual('ready', card.dispatch('start', {})['state'])
            self.assertEqual('idle', card.stop()['state'])
        thread.assert_not_called()
        self.assertEqual([], worker.calls)

    def test_worker_client_rejects_non_loopback_urls(self):
        with self.assertRaises(ValueError):
            WorkerClient("http://192.168.1.4:18748")

    def test_worker_timeout_rebinds_default_http_and_leaves_original_unchanged(self):
        client = WorkerClient("http://127.0.0.1:18748/", timeout_s=50)
        fast = client.with_timeout(1)
        with patch("device.urlopen") as urlopen:
            urlopen.return_value.__enter__.return_value.read.return_value = b'{"state":"ready"}'
            self.assertEqual({"state": "ready"}, fast.health())
            client.health()
        self.assertEqual([1., 50.], [call.kwargs["timeout"] for call in urlopen.call_args_list])
        self.assertEqual(client.base_url, fast.base_url)
        with self.assertRaises(ValueError):
            client.with_timeout(0)

    def test_loco_servo_keeps_injected_transport_with_its_own_timeout(self):
        from loco_servo import LocoServoPlugin

        def transport(path, payload):
            self.assertEqual("/rpc", path)
            return {"id": payload["id"], "result": {"method": payload["method"]}}

        client = WorkerClient("http://127.0.0.1:18748", timeout_s=50, transport=transport)
        card = LocoServoPlugin({}, {}, "test", None, client, MotionGate())
        self.assertEqual((1., 50.), (card.worker.timeout_s, client.timeout_s))
        with patch("device.urlopen", side_effect=AssertionError("unexpected HTTP call")):
            self.assertEqual({"method": "chassis.status"}, card.worker.call("chassis.status"))

    def test_worker_client_checks_response_id_and_errors(self):
        client = WorkerClient("http://127.0.0.1:18748", transport=lambda *_: {
            "id": 1, "result": {"accepted": True}})
        self.assertEqual({"accepted": True}, client.call("chassis.stop"))
        bad = WorkerClient("http://127.0.0.1:18748", transport=lambda *_: {
            "id": 4, "result": {}})
        with self.assertRaises(WorkerError):
            bad.call("chassis.stop")

    def test_worker_client_keeps_request_ids_stable_for_concurrent_calls(self):
        first_waiting = threading.Event()
        release_first = threading.Event()

        def transport(_path, payload):
            if payload["id"] == 1:
                first_waiting.set()
                self.assertTrue(release_first.wait(timeout=1))
            return {"id": payload["id"], "result": {"method": payload["method"]}}

        client = WorkerClient("http://127.0.0.1:18748", transport=transport)
        with ThreadPoolExecutor(max_workers=2) as pool:
            first = pool.submit(client.call, "first")
            self.assertTrue(first_waiting.wait(timeout=1))
            second = pool.submit(client.call, "second")
            self.assertEqual({"method": "second"}, second.result(timeout=1))
            release_first.set()
            self.assertEqual({"method": "first"}, first.result(timeout=1))


if __name__ == "__main__":
    unittest.main()
