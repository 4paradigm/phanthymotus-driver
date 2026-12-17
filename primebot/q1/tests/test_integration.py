"""Validate entry composition without starting ROS or robot workers."""
import ast
from functools import partial
import unittest
import yaml
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

Q1 = Path(__file__).resolve().parents[1]


class IntegratedEntryContract(unittest.TestCase):
    def build(self, path, function_name):
        tree = ast.parse(path.read_text(encoding="utf-8"))
        function = next(n for n in tree.body
                        if isinstance(n, ast.FunctionDef) and n.name == function_name)
        names = ("BatteryCard", "JointsCard", "ExpressionCard", "MicCard",
                 "PresetPosturesCard", "VendorLink", "LocoServoCard", "LocoCard",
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

    def test_dashboard_registers_servo_in_q1_bundle_with_shared_vendor_link(self):
        result, constructors = self.build(Q1 / "main.py", "build_plugins")
        state = constructors["LocoStateCard"].return_value
        mic = constructors["MicCard"].from_ros.return_value
        loco = constructors["LocoCard"].return_value
        servo = constructors["LocoServoCard"].return_value
        self.assertEqual(result, [state, "BatteryCard", "PresetPosturesCard", mic, loco, servo,
                                  "JointsCard", "ExpressionCard", "VisionCaptureCard"])
        driver = yaml.safe_load((Q1 / "driver.yaml").read_text(encoding="utf-8"))
        self.assertIn({"name": "loco_servo", "type": "actuator"}, driver["cards"])
        self.assertIn("loco_servo.py", (Q1 / "Dockerfile").read_text())
        constructors["LocoCard"].assert_called_once_with(constructors["VendorLink"].return_value)
        constructors["LocoServoCard"].assert_called_once_with(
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
