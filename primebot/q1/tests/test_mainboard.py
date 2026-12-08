"""Check Q1 board telemetry against an isolated Linux thermal tree."""
import json
import sys
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
from unittest.mock import Mock, patch


DRIVER = Path(__file__).resolve().parents[1]
with patch.object(sys, "path", [str(DRIVER), str(DRIVER.parents[1]), *sys.path]):
    import mainboard
    from mainboard import read_temperatures


class MainboardTemperaturesTest(unittest.TestCase):
    def setUp(self):
        temp = TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)

    def add_zone(self, index, zone_type, raw_temp):
        zone = self.root / f"thermal_zone{index}"
        zone.mkdir()
        (zone / "type").write_text(zone_type + "\n", encoding="ascii")
        (zone / "temp").write_text(raw_temp + "\n", encoding="ascii")
        return zone

    def make_card(self, chip="rk3576"):
        devices = self.root / "devices"
        controller = devices / "test-tsadc"
        controller.mkdir(parents=True)
        (controller / "modalias").write_text(f"of:NtsadcT(null)Crockchip,{chip}-tsadc", encoding="ascii")
        node = Mock()
        stubs = {"rclpy.node": SimpleNamespace(Node=Mock(return_value=node)),
                 "std_msgs.msg": SimpleNamespace(String=SimpleNamespace)}
        with patch.dict(sys.modules, stubs), patch.object(mainboard, "PLATFORM_DEVICES", devices):
            card = mainboard.MainboardCard("test_q1", Mock())
        self.addCleanup(card.stop)
        self.assertEqual(node.create_publisher.call_args.args[1], "/test_q1/mainboard")
        card.start()
        return card

    def test_resolves_board_zones_by_name_and_converts_units(self):
        self.add_zone(12, "npu-thermal", "72250")
        self.add_zone(7, "ddr-thermal", "68500")
        self.add_zone(4, "soc-thermal", "71000")
        self.add_zone(1, "gpu-thermal", "70250")
        self.add_zone(3, "little-core-thermal", "69500")
        self.add_zone(5, "bigcore-thermal", "73750")
        self.add_zone(0, "battery-thermal", "31000")
        expected = {
            "soc_c": 71.0, "bigcore_c": 73.75, "little_core_c": 69.5,
            "ddr_c": 68.5, "npu_c": 72.25, "gpu_c": 70.25,
        }
        self.assertEqual(read_temperatures(self.root), expected)
        card = self.make_card()
        with patch.object(mainboard, "THERMAL_ROOT", self.root):
            card.tick()
        sample = json.loads(card.publisher.publish.call_args.args[0].data)["mainboard"]
        self.assertGreater(sample.pop("stamp_ms"), 0)
        self.assertEqual(sample, {"state": "live", **expected})

    def test_missing_or_malformed_channels_do_not_hide_good_readings(self):
        gpu = self.add_zone(7, "gpu-thermal", "71000")
        npu = self.add_zone(4, "npu-thermal", "72000")
        soc = self.add_zone(2, "soc-thermal", "74000")
        self.assertEqual(read_temperatures(self.root)["gpu_c"], 71.0)

        (gpu / "temp").unlink()
        (npu / "temp").write_text("unavailable\n", encoding="ascii")
        (soc / "temp").write_text("73500\n", encoding="ascii")
        self.assertEqual(read_temperatures(self.root), {
            "soc_c": 73.5, "bigcore_c": None, "little_core_c": None,
            "ddr_c": None, "npu_c": None, "gpu_c": None,
        })

    def test_monitor_pauses_and_resumes_with_current_sample(self):
        card = self.make_card()
        soc = self.add_zone(3, "soc-thermal", "70500")
        with patch.object(mainboard, "THERMAL_ROOT", self.root):
            card.tick()
            partial = json.loads(card.publisher.publish.call_args.args[0].data)["mainboard"]
            self.assertEqual((partial["state"], partial["soc_c"], partial["gpu_c"]),
                             ("partial", 70.5, None))
            self.assertGreater(partial["stamp_ms"], 0)
            self.assertEqual(card.dispatch("stop", {})["state"], "idle")
            (soc / "temp").unlink()
            card.tick()
            self.assertEqual(card.publisher.publish.call_count, 1)
            self.assertEqual(card.dispatch("start", {})["state"], "running")
            card.tick()
        self.assertEqual(card.publisher.publish.call_count, 2)
        unavailable = json.loads(card.publisher.publish.call_args.args[0].data)["mainboard"]
        self.assertEqual(unavailable["state"], "unavailable")
        self.assertIsNone(unavailable["soc_c"])
        self.assertEqual(card.dispatch("info", {})["data"]["mainboard"], unavailable)

    def test_ignores_foreign_host_with_similarly_named_sensors(self):
        card = self.make_card(chip="rk3588")
        self.add_zone(0, "soc-thermal", "40000")
        with patch.object(mainboard, "THERMAL_ROOT", self.root):
            card.tick()
        sample = json.loads(card.publisher.publish.call_args.args[0].data)["mainboard"]
        self.assertEqual(sample["state"], "unavailable")
        self.assertIsNone(sample["soc_c"])


if __name__ == "__main__":
    unittest.main()
