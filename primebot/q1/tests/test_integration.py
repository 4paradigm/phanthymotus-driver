"""Validate entry composition without starting ROS or robot workers."""
import ast
from functools import partial
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

Q1 = Path(__file__).resolve().parents[1]


class IntegratedEntryContract(unittest.TestCase):
    def build(self, path, function_name):
        tree = ast.parse(path.read_text())
        function = next(n for n in tree.body
                        if isinstance(n, ast.FunctionDef) and n.name == function_name)
        names = ("BatteryCard", "JointsCard", "ExpressionCard", "LedCard", "MicCard",
                 "PresetPosturesCard", "VendorLink", "LocoCard", "LocoStateCard",
                 "VisionCaptureCard", "NativeTtsCard", "DriverHealthCard")
        scope = {name: Mock(name=name, return_value=name) for name in names}
        # Two cards are read for their attributes, so they stand in as objects
        # whose class is named after the card rather than as plain strings.
        scope['MicCard'].from_ros = Mock(
            return_value=type('MicCard', (), {'pulse_server': None, 'source': None})())
        scope['LocoStateCard'] = Mock(
            return_value=type('LocoStateCard', (), {'samples': 'samples'})())
        scope['partial'] = partial
        scope['run_link'] = Mock()
        exec(compile(ast.Module(body=[function], type_ignores=[]), str(path), "exec"), scope)
        ros = object()
        result = scope[function_name]({"ros": {"robot_domain_id": 17}}, "test_q1", ros)
        return result, scope

    def test_dashboard_registers_upstream_cards_and_the_new_pair(self):
        result, constructors = self.build(Q1 / "main.py", "build_plugins")
        self.assertEqual([type(x).__name__ if not isinstance(x, str) else x for x in result],
                         ["LocoStateCard", "BatteryCard", "LedCard", "PresetPosturesCard",
                          "NativeTtsCard", "MicCard", "LocoCard", "JointsCard", "ExpressionCard",
                          "VisionCaptureCard", "DriverHealthCard"])
        constructors["NativeTtsCard"].assert_called_once_with(constructors["VendorLink"].return_value)
        constructors["DriverHealthCard"].assert_called_once_with(
            "VendorLink", result[1], result[7], result[0], result[5])
        constructors["BatteryCard"].assert_called_once()
        constructors["JointsCard"].assert_called_once()
        self.assertIn("driver_health.py", (Q1 / "Dockerfile").read_text())

    def test_jetson_serves_both_new_cards_without_robot_bundle(self):
        result, constructors = self.build(Q1 / "deploy/jetson_main.py", "plugins")
        self.assertEqual(result, ["JointsCard", "ExpressionCard"])
        constructors["BatteryCard"].assert_not_called()
        constructors["ExpressionCard"].assert_called_once_with(17)


if __name__ == "__main__":
    unittest.main()
