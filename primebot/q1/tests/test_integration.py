"""Validate entry composition without starting ROS or robot workers."""
import ast
from functools import partial
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import yaml

Q1 = Path(__file__).resolve().parents[1]


class IntegratedEntryContract(unittest.TestCase):
    def build(self, path, function_name):
        tree = ast.parse(path.read_text(encoding="utf-8"))
        function = next(n for n in tree.body
                        if isinstance(n, ast.FunctionDef) and n.name == function_name)
        names = ("BatteryCard", "JointsCard", "ExpressionCard", "LedCard", "MicCard",
                 "PresetPosturesCard", "VendorLink", "LocoCard", "WaistCard", "LocoStateCard",
                 "LocoServoCard", "ImuCard", "CameraRgbCard", "VisionCaptureCard",
                 "ActionRecordingCard", "NativeTtsCard")
        scope = {name: Mock(name=name, return_value=name) for name in names}
        scope["MicCard"].from_ros = Mock(return_value=SimpleNamespace(pulse_server="pulse-server", source="pulse-source"))
        scope["CameraRgbCard"].PREFIX = "camera_rgb"
        scope["LocoStateCard"].return_value = SimpleNamespace(samples=object())
        scope["ImuCard"].return_value = SimpleNamespace(samples=object())
        scope['partial'] = partial
        scope['run_link'] = Mock()
        exec(compile(ast.Module(body=[function], type_ignores=[]), str(path), "exec"), scope)
        ros = object()
        result = scope[function_name]({"ros": {"robot_domain_id": 17}}, "test_q1", ros)
        scope["_ros"] = ros
        return result, scope

    def test_dashboard_registers_all_q1_cards_with_the_shared_vendor_link(self):
        result, constructors = self.build(Q1 / "main.py", "build_plugins")
        state = constructors["LocoStateCard"].return_value
        imu = constructors["ImuCard"].return_value
        mic = constructors["MicCard"].from_ros.return_value
        link = constructors["VendorLink"].return_value
        self.assertEqual(result, [state, imu, "BatteryCard", "LedCard", "PresetPosturesCard",
                                  "ActionRecordingCard", "NativeTtsCard", mic, "LocoCard",
                                  "WaistCard", "LocoServoCard", "JointsCard",
                                  "ExpressionCard", "CameraRgbCard", "VisionCaptureCard"])
        vendor_target = constructors["VendorLink"].call_args.kwargs["target"]
        self.assertIs(vendor_target.keywords["loco_state_output"], state.samples)
        self.assertIs(vendor_target.keywords["imu_output"], imu.samples)
        self.assertTrue(vendor_target.keywords["locomotion"])
        driver = yaml.safe_load((Q1 / "driver.yaml").read_text(encoding="utf-8"))
        self.assertIn({"name": "loco_servo", "type": "actuator"}, driver["cards"])
        self.assertIn({"name": "waist", "type": "actuator"}, driver["cards"])
        self.assertIn("COPY *.py primebot/q1/", (Q1 / "Dockerfile").read_text(encoding="utf-8"))
        constructors["ActionRecordingCard"].assert_called_once_with(17, motion_link=link)
        constructors["NativeTtsCard"].assert_called_once_with(link)
        constructors["LocoCard"].assert_called_once_with(link)
        constructors["WaistCard"].assert_called_once_with(link)
        constructors["LocoServoCard"].assert_called_once_with(
            constructors["_ros"], link, reserved_input_topics={"/test_q1/camera_rgb"})
        constructors["VisionCaptureCard"].assert_called_once_with(
            {}, pulse_server=mic.pulse_server, pulse_source=mic.source)

    def test_jetson_serves_both_new_cards_without_robot_bundle(self):
        result, constructors = self.build(Q1 / "deploy/jetson_main.py", "plugins")
        self.assertEqual(result, ["JointsCard", "ExpressionCard"])
        constructors["BatteryCard"].assert_not_called()
        constructors["ExpressionCard"].assert_called_once_with(17)


if __name__ == "__main__":
    unittest.main()
