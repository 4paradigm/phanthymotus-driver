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
                 "PresetPosturesCard", "VendorLink", "LocoCard", "LocoStateCard", "LocoServoCard",
                 "VisionCaptureCard")
        scope = {name: Mock(name=name, return_value=name) for name in names}
        scope['MicCard'].from_ros = Mock(return_value=Mock(pulse_server='pulse-server', source='pulse-source'))
        scope['LocoStateCard'] = Mock(return_value=SimpleNamespace(samples='samples'))
        scope['LocoCard'].return_value = Mock(name="loco")
        scope['partial'] = partial
        scope['run_link'] = Mock()
        exec(compile(ast.Module(body=[function], type_ignores=[]), str(path), "exec"), scope)
        ros = object()
        result = scope[function_name]({"ros": {"robot_domain_id": 17}}, "test_q1", ros)
        return result, scope

    def test_dashboard_registers_upstream_cards_and_the_new_pair(self):
        result, constructors = self.build(Q1 / "main.py", "build_plugins")
        state = constructors["LocoStateCard"].return_value
        mic = constructors["MicCard"].from_ros.return_value
        loco = constructors["LocoCard"].return_value
        self.assertEqual(result, [state, "BatteryCard", "PresetPosturesCard", mic, loco,
                                  "LocoServoCard", "JointsCard", "ExpressionCard", "VisionCaptureCard"])
        constructors["VisionCaptureCard"].assert_called_once_with(
            {}, pulse_server=mic.pulse_server, pulse_source=mic.source)
        ros = constructors["LocoStateCard"].call_args.args[1]
        constructors["LocoServoCard"].assert_called_once_with(ros, loco)
        loco.bind_servo.assert_called_once_with(constructors["LocoServoCard"].return_value)

    def test_jetson_serves_both_new_cards_without_robot_bundle(self):
        result, constructors = self.build(Q1 / "deploy/jetson_main.py", "plugins")
        self.assertEqual(result, ["JointsCard", "ExpressionCard"])
        constructors["BatteryCard"].assert_not_called()
        constructors["ExpressionCard"].assert_called_once_with(17)


if __name__ == "__main__":
    unittest.main()
