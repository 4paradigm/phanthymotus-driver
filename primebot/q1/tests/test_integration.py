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
        names = ("ReplayController", "ArmGestureCard", "BatteryCard", "JointsCard", "ExpressionCard", "LedCard", "MicCard",
                 "PresetPosturesCard", "TeleopVendorLink", "LocoCard", "WaistCard", "LocoStateCard",
                 "CameraRgbCard", "VisionCaptureCard", "ActionRecordingCard", "NativeTtsCard",
                 "Q1TeleopLinkClient", "Q1TeleopControlCard", "make_joints_reader", "make_motion_reader")
        scope = {name: Mock(name=name, return_value=name) for name in names}
        # Cards whose attributes are read need named objects instead of strings.
        scope['MicCard'].from_ros = Mock(
            return_value=type('MicCard', (), {'pulse_server': None, 'source': None})())
        scope['LocoStateCard'] = Mock(
            return_value=type('LocoStateCard', (), {'samples': 'samples'})())
        scope['ImuCard'] = Mock(
            return_value=type('ImuCard', (), {'samples': object()})())
        joints = type('JointsCard', (str,), {'model_path': '/models/q1/q1_v3.urdf'})
        scope['JointsCard'].return_value = joints('JointsCard')
        scope['partial'] = partial
        scope['replay_output_enabled'] = Mock(return_value=False)
        scope['run_teleop_link'] = Mock()
        exec(compile(ast.Module(body=[function], type_ignores=[]), str(path), "exec"), scope)
        ros = object()
        result = scope[function_name]({"ros": {"robot_domain_id": 17}}, "test_q1", ros)
        return result, scope

    def test_dashboard_registers_upstream_cards_and_the_new_pair(self):
        result, constructors = self.build(Q1 / "main.py", "build_plugins")
        vendor_target = constructors["TeleopVendorLink"].call_args.kwargs["target"]
        constructors["replay_output_enabled"].assert_called_once_with({"ros": {"robot_domain_id": 17}})
        self.assertIs(vendor_target.keywords["replay_enabled"], False)
        imu = result.pop(1)
        self.assertIs(imu, constructors["ImuCard"].return_value)
        self.assertIs(vendor_target.keywords["imu_output"], imu.samples)
        self.assertEqual([type(x).__name__ if not isinstance(x, str) else x for x in result],
                         ["LocoStateCard", "BatteryCard", "LedCard", "PresetPosturesCard",
                          "ActionRecordingCard", "NativeTtsCard", "MicCard", "LocoCard", "WaistCard", "ArmGestureCard", "JointsCard", "Q1TeleopControlCard", "ExpressionCard",
                          "CameraRgbCard", "VisionCaptureCard"])
        constructors["ReplayController"].assert_called_once_with(constructors["TeleopVendorLink"].return_value)
        constructors["ArmGestureCard"].assert_called_once_with(
            constructors["ActionRecordingCard"].return_value, constructors["TeleopVendorLink"].return_value)
        constructors["ActionRecordingCard"].assert_called_once_with(
            17,
            motion_link=constructors["TeleopVendorLink"].return_value,
            replay=constructors["ReplayController"].return_value,
        )
        constructors["WaistCard"].assert_called_once_with(constructors["TeleopVendorLink"].return_value)
        self.assertIs(constructors["Q1TeleopLinkClient"].call_args.args[0],
                      constructors["TeleopVendorLink"].return_value)
        constructors["NativeTtsCard"].assert_called_once_with(constructors["TeleopVendorLink"].return_value)

    def test_jetson_serves_both_new_cards_without_robot_bundle(self):
        result, constructors = self.build(Q1 / "deploy/jetson_main.py", "plugins")
        self.assertEqual(result, ["JointsCard", "ExpressionCard"])
        constructors["BatteryCard"].assert_not_called()
        constructors["ExpressionCard"].assert_called_once_with(17)


if __name__ == "__main__":
    unittest.main()
