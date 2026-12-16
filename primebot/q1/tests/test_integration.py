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
                 "CameraRgbCard", "VisionCaptureCard", "ActionRecordingCard", "NativeTtsCard")
        scope = {name: Mock(name=name, return_value=name) for name in names}
        scope['MicCard'].from_ros = Mock(return_value=SimpleNamespace(
            pulse_server='server', source='source'))
        scope['LocoStateCard'] = Mock(return_value=SimpleNamespace(samples='samples'))
        scope['ImuCard'] = Mock(return_value=SimpleNamespace(samples=object()))
        scope['partial'] = partial
        scope['run_link'] = Mock()
        exec(compile(ast.Module(body=[function], type_ignores=[]), str(path), "exec"), scope)
        ros = object()
        result = scope[function_name]({"ros": {"robot_domain_id": 17}}, "test_q1", ros)
        return result, scope

    def test_dashboard_registers_bundle_with_action_recording(self):
        result, constructors = self.build(Q1 / "main.py", "build_plugins")
        vendor_target = constructors["VendorLink"].call_args.kwargs["target"]
        imu = constructors["ImuCard"].return_value
        self.assertIs(result[1], imu)
        self.assertIs(vendor_target.keywords["imu_output"], imu.samples)
        self.assertEqual(result, [
            constructors["LocoStateCard"].return_value, imu, "BatteryCard", "LedCard",
            "PresetPosturesCard", "ActionRecordingCard", "NativeTtsCard", constructors["MicCard"].from_ros.return_value,
            "LocoCard", "JointsCard", "ExpressionCard", "CameraRgbCard", "VisionCaptureCard",
        ])
        constructors["LedCard"].assert_called_once_with(constructors["VendorLink"].return_value, {})
        link = constructors["VendorLink"].return_value
        constructors["ActionRecordingCard"].assert_called_once_with(17, motion_link=link)
        constructors["NativeTtsCard"].assert_called_once_with(link)
        constructors["PresetPosturesCard"].assert_called_once_with(link)
        constructors["LocoCard"].assert_called_once_with(link)
        constructors["VisionCaptureCard"].assert_called_once_with(
            {}, pulse_server="server", pulse_source="source")

    def test_jetson_serves_both_new_cards_without_robot_bundle(self):
        result, constructors = self.build(Q1 / "deploy/jetson_main.py", "plugins")
        self.assertEqual(result, ["JointsCard", "ExpressionCard"])
        constructors["BatteryCard"].assert_not_called()
        constructors["ExpressionCard"].assert_called_once_with(17)


if __name__ == "__main__":
    unittest.main()
