"""山猫 M20 battery 卡三层测试。

① spec 纯函数（无 rclpy）② 插件/节点（fake nodes）③ bundle 装配。
"""
from __future__ import annotations

import importlib.util
import sys
import threading
import unittest
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[1]
DRIVER = ROOT / "deep_robotics/lynx_m20"
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(DRIVER))


def load(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    assert spec.loader
    spec.loader.exec_module(module)
    return module


battery_spec = load("m20_battery_spec", DRIVER / "battery_spec.py")
m20 = load("m20_battery_device", DRIVER / "device.py")


class _FakePublisher:
    def __init__(self): self.messages = []
    def publish(self, message): self.messages.append(message)


class _FakeNodes:
    def __init__(self):
        self.lock = threading.Lock()
        self.values = {}
        self.streams = {
            "motion_info": {"topic": "/host/lynx_m20/motion_info", "format": "data/json"},
            "imu": {"topic": "/host/lynx_m20/imu", "format": "data/json"},
            "lidar": {"topic": "/host/lynx_m20/lidar", "format": "sensor/pointcloud"},
            "lidar_rear": {"topic": "/host/lynx_m20/lidar_rear", "format": "sensor/pointcloud"},
            "hard_estop": {"topic": "/host/lynx_m20/hard_estop", "format": "data/json"},
            "charge_status": {"topic": "/host/lynx_m20/charge_status", "format": "data/json"},
            "gps": {"topic": "/host/lynx_m20/gps", "format": "data/json"},
            "joints": {"topic": "/host/lynx_m20/joints", "format": "data/json"},
        }
        self.rtsp_streams = {
            "camera_front": {"url": "rtsp://10.21.31.103:8554/video1", "format": "video/h265"},
            "camera_rear": {"url": "rtsp://10.21.31.103:8554/video2", "format": "video/h265"},
        }
        self.is_pro = False
        self.motion_event_topic = "/host/lynx_m20/motion_events"
        self.config = {"topics": {"charge": "/CHARGE"}}
        self.battery_topic = "/host/lynx_m20/battery"
        self.battery_pub = _FakePublisher()
        self._battery_running = False
        self._battery_interval = 1.0
        self._battery_generation = 0
        self._battery_stopped = threading.Event()
        self._battery_thread = None
        self.battery_power = battery_spec.BatteryPower()
        self.requests = []
        self.responses = []
        self.native = type("FakeNative", (), {"last_error": None})()

    def native_request(self, message_type, command):
        self.requests.append((message_type, command))
        return self.responses.pop(0) if self.responses else {}

    def start_battery_polling(self): self._battery_running = True
    def stop_battery_polling(self): self._battery_running = False

    def read_battery(self):
        try:
            response = self.native_request(1002, 5)
            records = battery_spec.find_battery_records(battery_spec.extract_items(response))
            if not records:
                raise ValueError("1002/5 响应里未找到电池字段")
            voltage, current, soc = battery_spec.aggregate_inputs(records)
            derived = self.battery_power.update(voltage, current, soc, 1.0)
            return battery_spec.build_battery_payload(records, derived)
        except Exception:
            return battery_spec.build_battery_payload([], self.battery_power.stale())


class BatterySpecTests(unittest.TestCase):
    def _items(self, **overrides):
        items = {
            "Battery1": {"SOC": 80, "voltage": 3000, "current": -2000,
                         "battery_temperature": 31, "cycles": 12},
            "Battery2": {"SOC": 75, "voltage": 2900, "current": -1900,
                         "battery_temperature": 33, "cycles": 15},
        }
        items.update(overrides)
        return items

    def test_native_envelope_and_both_batteries_are_parsed_with_documented_units(self):
        payload = {"PatrolDevice": {"Type": 1002, "Command": 5, "Items": self._items()}}
        records = battery_spec.find_battery_records(battery_spec.extract_items(payload))
        self.assertEqual(2, len(records))
        first = battery_spec.parse_battery(records[0])
        self.assertEqual(80, first["soc"])
        self.assertEqual(30.0, first["voltage_v"])
        self.assertEqual(-20.0, first["current_a"])
        self.assertEqual(31, first["temperature_c"])

    def test_soh_is_derived_from_capacity_but_never_invented(self):
        record = {"SOC": 90, "voltage": 3000, "remaining_capacity": 900, "nominal_capacity": 1000}
        self.assertEqual(90, battery_spec.parse_battery(record)["soh"])
        self.assertIsNone(battery_spec.parse_battery({"voltage": 3000})["soh"])

    def test_discharge_power_ignores_charging_and_keeps_accumulated_energy(self):
        power = battery_spec.BatteryPower()
        discharge = power.update(60.0, -10.0, 80, 100.0)
        self.assertEqual(600.0, discharge["power_w"])
        charging = power.update(60.0, 10.0, 80, 100.1)
        self.assertEqual(0.0, charging["power_w"])
        stale = power.stale()
        self.assertIsNone(stale["power_w"])
        self.assertFalse(stale["fresh"])
        self.assertEqual(discharge["discharged_energy_wh"], stale["discharged_energy_wh"])

    def test_runtime_stays_null_without_capacity_and_when_window_is_too_short(self):
        power = battery_spec.BatteryPower()
        sample = power.update(60.0, -10.0, 80, 100.0)
        self.assertIsNone(sample["remaining_runtime_minutes"])
        configured = battery_spec.BatteryPower(capacity_wh=648.0)
        self.assertIsNone(configured.update(60.0, -10.0, 80, 1.0)["remaining_runtime_minutes"])
        now = 1.0
        for _ in range(2000):
            now += 0.1
            result = configured.update(60.0, -10.0, 80, now)
        self.assertGreaterEqual(result["average_power_duration_s"], 180.0)
        self.assertAlmostEqual(648 * 0.8 / 600 * 60, result["remaining_runtime_minutes"], places=1)

    def test_pack_voltage_rejects_out_of_range_and_disagreeing_cells(self):
        self.assertIsNone(battery_spec.validate_pack_voltage(60.0, [], min_v=18.0, max_v=54.0))
        self.assertIsNone(battery_spec.validate_pack_voltage(50.0, [4000, 4000]))
        self.assertEqual(52.0, battery_spec.validate_pack_voltage(52.0, [26000, 26000]))

    def test_flat_payload_has_no_nested_objects_and_reports_unmapped_fields(self):
        records = battery_spec.find_battery_records(self._items())
        payload = battery_spec.build_battery_payload(records, battery_spec.BatteryPower().stale())
        self.assertTrue(all(not isinstance(value, (dict, list)) for value in payload.values()))
        self.assertTrue(payload["ready"])
        self.assertIn("battery_2_soc", payload)
        unmapped = battery_spec.parse_battery({"Unknown": 1})
        self.assertEqual(6, unmapped["unmapped_fields"])

    def test_poll_interval_validation_raises_instead_of_clamping(self):
        self.assertEqual(0.2, battery_spec.validate_poll_interval(0.2))
        for invalid in (0.1, 6.0, "x", True):
            with self.assertRaises(ValueError):
                battery_spec.validate_poll_interval(invalid)


class PluginAndBundleTests(unittest.TestCase):
    def test_plugin_name_type_format_and_lifecycle(self):
        nodes = _FakeNodes()
        plugin = m20.M20BatteryPlugin(nodes)
        definition = plugin.get_tool()
        self.assertEqual("battery", definition["name"])
        self.assertEqual("sensor", definition["type"])
        self.assertEqual("data/json", definition["topic_out"][0]["format"])
        self.assertEqual({"state": "running"}, plugin.start())
        self.assertTrue(nodes._battery_running)
        self.assertEqual({"state": "idle"}, plugin.stop())
        self.assertFalse(nodes._battery_running)

    def test_failure_sample_keeps_null_fresh_and_no_native_reply(self):
        nodes = _FakeNodes()
        nodes.responses = [{"PatrolDevice": {"Items": {}}}]
        payload = m20.M20BatteryPlugin(nodes).dispatch("battery", {})
        self.assertFalse(payload["ready"])
        self.assertFalse(payload["fresh"])
        self.assertIsNone(payload["pack_voltage_v"])

    def test_manifest_manual_copy_and_config_enable(self):
        manifest = yaml.safe_load((DRIVER / "driver.yaml").read_text(encoding="utf-8"))
        self.assertIn({"name": "battery", "type": "sensor"}, manifest["cards"])
        dockerfile = (DRIVER / "Dockerfile").read_text(encoding="utf-8")
        self.assertIn("COPY battery_spec.py /work/deep_robotics/lynx_m20/battery_spec.py", dockerfile)
        self.assertNotIn("COPY .", dockerfile)
        config = yaml.safe_load((DRIVER / "config.yaml").read_text(encoding="utf-8"))
        self.assertTrue(config["plugins"]["battery"]["enabled"])

    def test_build_plugins_registers_only_battery_and_respects_enabled(self):
        config = yaml.safe_load((DRIVER / "config.yaml").read_text(encoding="utf-8"))
        original = m20.M20Nodes
        try:
            m20.M20Nodes = lambda *a, **k: _FakeNodes()
            names = [d["name"] for p in m20.build_plugins(config, "host", object())
                     for d in (p.get_tools() if hasattr(p, "get_tools") else [p.get_tool()])]
        finally:
            m20.M20Nodes = original
        self.assertEqual(1, names.count("battery"))
        config["plugins"]["battery"]["enabled"] = False
        try:
            m20.M20Nodes = lambda *a, **k: _FakeNodes()
            names = [d["name"] for p in m20.build_plugins(config, "host", object())
                     for d in (p.get_tools() if hasattr(p, "get_tools") else [p.get_tool()])]
        finally:
            m20.M20Nodes = original
        self.assertNotIn("battery", names)


if __name__ == "__main__":
    unittest.main()
