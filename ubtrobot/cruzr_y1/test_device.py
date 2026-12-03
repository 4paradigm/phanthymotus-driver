"""Contract tests for Cruzr Y1 cards; no ROSA SDK or robot is required."""

from __future__ import annotations

import threading
import unittest
import re
import subprocess
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import yaml

from device import (ArmPlugin, CameraPlugin, DepthCameraPlugin, EstopSensorPlugin, ImuSensorPlugin,
                    JointsSensorPlugin, LightPlugin, LidarSensorPlugin, LocoPlugin,
                    WorkerClient, WorkerError, build_plugins)


class FakeWorker:
    def __init__(self):
        self.calls = []
        self.arm_started = threading.Event()
        self.arm_release = threading.Event()

    def health(self):
        return {"state": "ready"}

    def call(self, method, **params):
        self.calls.append((method, params))
        if method == "arm.set_positions":
            self.arm_started.set()
            self.arm_release.wait(timeout=2)
        return {"accepted": True}


class CardContractTests(unittest.TestCase):
    def test_manifest_names_and_tool_names_match(self):
        worker = FakeWorker()
        tools = [LocoPlugin({}, worker).get_tool(), ArmPlugin(worker).get_tool(),
                 LightPlugin(worker).get_tool(),
                 CameraPlugin({"name": "camera_head"}, "test", worker, None).get_tool(),
                 DepthCameraPlugin({"name": "camera_head"}, "test", worker, None).get_tool(),
                 CameraPlugin({"name": "camera_left_arm"}, "test", worker, None).get_tool(),
                 DepthCameraPlugin({"name": "camera_left_arm"}, "test", worker, None).get_tool(),
                 CameraPlugin({"name": "camera_right_arm"}, "test", worker, None).get_tool(),
                 DepthCameraPlugin({"name": "camera_right_arm"}, "test", worker, None).get_tool(),
                 JointsSensorPlugin({}, "test", worker, None).get_tool(),
                 ImuSensorPlugin({}, "test", worker, None).get_tool(),
                 LidarSensorPlugin({}, "test", worker, None).get_tool(),
                 EstopSensorPlugin({}, "test", worker, None).get_tool()]
        self.assertEqual(["loco", "arm", "light", "camera_head", "camera_depth",
                          "camera_left_arm", "camera_left_arm_depth", "camera_right_arm",
                          "camera_right_arm_depth", "joints", "imu", "laser_scan", "estop"],
                         [item["name"] for item in tools])
        self.assertEqual(["actuator", "actuator", "actuator", "sensor", "sensor", "sensor",
                          "sensor", "sensor", "sensor", "sensor", "sensor", "sensor", "sensor"],
                         [item["type"] for item in tools])

    def test_driver_manifest_matches_enabled_cards(self):
        root = Path(__file__).parent
        config = yaml.safe_load((root / "config.yaml").read_text())
        config["worker"]["backend"] = "rosa_rpc"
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
        root = Path(__file__).parent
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

    def test_loco_requires_confirmation_and_applies_caps(self):
        worker = FakeWorker()
        card = LocoPlugin({"max_linear_speed_mps": 0.1,
                           "max_angular_speed_rad_s": 0.2,
                           "watchdog_ms": 100}, worker)
        denied = card.dispatch("drive", {"vx": 0.05, "vy": 0.0, "wz": 0.0})
        self.assertEqual("error", denied["state"])
        self.assertEqual([], worker.calls)
        capped = card.dispatch("drive", {"vx": 0.11, "vy": 0.0, "wz": 0.0,
                                          "confirm_motion": True})
        self.assertEqual("error", capped["state"])
        self.assertEqual([], worker.calls)
        accepted = card.dispatch("drive", {"vx": 0.1, "vy": -0.1, "wz": 0.2,
                                            "confirm_motion": True})
        self.assertEqual("accepted", accepted["state"])
        self.assertEqual("chassis.drive", worker.calls[0][0])
        self.assertEqual(100, worker.calls[0][1]["watchdog_ms"])

    def test_loco_brake_is_distinct_from_canvas_stop_lifecycle(self):
        worker = FakeWorker()
        card = LocoPlugin({}, worker)
        self.assertEqual("idle", card.dispatch("stop", {})["state"])
        self.assertEqual("stopped", card.dispatch("brake", {})["state"])
        self.assertEqual("chassis.stop", worker.calls[0][0])

    def test_arm_positions_validate_joint_count_and_limits(self):
        worker = FakeWorker()
        notifications = []
        notification_done = threading.Event()

        def notify(action_id, status, result, tool_name):
            notifications.append((action_id, status, result, tool_name))
            notification_done.set()

        card = ArmPlugin(worker, notify=notify)
        bad = card.dispatch("set_positions", {
            "confirm_motion": True,
            "left_positions_deg": [0, 0, 0, 0, 0, 0],
        })
        self.assertEqual("error", bad["state"])
        good = card.dispatch("set_positions", {
            "confirm_motion": True,
            "left_positions_deg": [0, 0, 0, 0, 0, 0, 0],
        })
        self.assertEqual("moving", good["state"])
        self.assertTrue(worker.arm_started.wait(timeout=1))
        worker.arm_release.set()
        self.assertTrue(notification_done.wait(timeout=1))
        self.assertEqual(good["action_id"], notifications[0][0])
        self.assertEqual("completed", notifications[0][1])
        self.assertEqual("arm", notifications[0][3])
        self.assertEqual("arm.set_positions", worker.calls[-1][0])
        too_far = card.dispatch("set_positions", {
            "confirm_motion": True,
            "right_positions_deg": [169, 0, 0, 0, 0, 0, 0],
        })
        self.assertEqual("error", too_far["state"])

    def test_light_effects_are_limited_to_documented_example(self):
        worker = FakeWorker()
        card = LightPlugin(worker)
        self.assertEqual("completed", card.dispatch("set_effect", {"effect": "cyan_breathe"})["state"])
        invalid = card.dispatch("set_effect", {"effect": "rainbow"})
        self.assertEqual("error", invalid["state"])
        self.assertEqual(1, len(worker.calls))

    def test_camera_card_declares_documented_color_stream(self):
        card = CameraPlugin({"name": "camera_head", "hz": 5}, "test", FakeWorker(), None)
        tool = card.get_tool()
        self.assertEqual("camera_head", tool["name"])
        self.assertEqual("sensor", tool["type"])
        self.assertEqual([{"topic": "/test/camera/head", "format": "image/jpeg"}],
                         tool["topic_out"])
        self.assertEqual("error", card.dispatch("start", {})["state"])

    def test_worker_client_rejects_non_loopback_urls(self):
        with self.assertRaises(ValueError):
            WorkerClient("http://192.168.1.4:18748")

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
