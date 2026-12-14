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
        names = ("BatteryCard", "JointsCard", "ExpressionCard", "MicCard",
                 "PresetPosturesCard", "VendorLink", "Q1VelocityBridge", "LocoCard",
                 "LocoStateCard", "VisionCaptureCard")
        scope = {name: Mock(name=name, return_value=name) for name in names}
        scope['MicCard'].from_ros = Mock(return_value=Mock(pulse_server='pulse-server', source='pulse-source'))
        scope['LocoStateCard'] = Mock(return_value=SimpleNamespace(samples='samples'))
        scope['LocoCard'].return_value = Mock(name="loco")
        scope['partial'] = partial
        scope['run_link'] = Mock()
        exec(compile(ast.Module(body=[function], type_ignores=[]), str(path), "exec"), scope)
        ros = object()
        result = scope[function_name]({"ros": {"robot_domain_id": 17}}, "test_q1", ros)
        scope["_ros"] = ros
        return result, scope

    def test_dashboard_registers_q1_bundle_without_standalone_servo(self):
        result, constructors = self.build(Q1 / "main.py", "build_plugins")
        state = constructors["LocoStateCard"].return_value
        mic = constructors["MicCard"].from_ros.return_value
        loco = constructors["LocoCard"].return_value
        bridge = constructors["Q1VelocityBridge"].return_value
        self.assertEqual(result, [state, "BatteryCard", bridge, "PresetPosturesCard", mic, loco,
                                  "JointsCard", "ExpressionCard", "VisionCaptureCard"])
        constructors["Q1VelocityBridge"].assert_called_once_with(
            constructors["_ros"], constructors["VendorLink"].return_value)
        constructors["VisionCaptureCard"].assert_called_once_with(
            {}, pulse_server=mic.pulse_server, pulse_source=mic.source)

    def test_jetson_serves_both_new_cards_without_robot_bundle(self):
        result, constructors = self.build(Q1 / "deploy/jetson_main.py", "plugins")
        self.assertEqual(result, ["JointsCard", "ExpressionCard"])
        constructors["BatteryCard"].assert_not_called()
        constructors["ExpressionCard"].assert_called_once_with(17)


if __name__ == "__main__":
    unittest.main()
