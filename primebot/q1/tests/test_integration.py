"""Validate entry composition without starting ROS or robot workers."""
import ast
from functools import partial
import unittest
from pathlib import Path
from unittest.mock import Mock

Q1 = Path(__file__).resolve().parents[1]


class IntegratedEntryContract(unittest.TestCase):
    def build(self, path, function_name, **options):
        tree = ast.parse(path.read_text())
        function = next(n for n in tree.body
                        if isinstance(n, ast.FunctionDef) and n.name == function_name)
        names = ("BatteryCard", "JointsCard", "ExpressionCard", "LedCard", "MicCard",
                 "PresetPosturesCard", "VendorLink", "LocoCard", "WaistCard", "LocoStateCard",
                 "CameraRgbCard", "VisionCaptureCard", "ActionRecordingCard", "NativeTtsCard")
        scope = {name: Mock(name=name, return_value=name) for name in names}
        # Cards whose attributes are read need named objects instead of strings.
        scope['MicCard'].from_ros = Mock(
            return_value=type('MicCard', (), {'pulse_server': None, 'source': None})())
        scope['LocoStateCard'] = Mock(
            return_value=type('LocoStateCard', (), {'samples': 'samples'})())
        scope['ImuCard'] = Mock(
            return_value=type('ImuCard', (), {'samples': object()})())
        scope['run_link'] = Mock()
        # main.py builds its VendorLink target with functools.partial itself.
        scope['partial'] = partial
        exec(compile(ast.Module(body=[function], type_ignores=[]), str(path), "exec"), scope)
        ros = object()
        result = scope[function_name]({"ros": {"robot_domain_id": 17}, **options}, "test_q1", ros)
        return result, scope

    def test_dashboard_registers_upstream_cards_and_the_new_pair(self):
        result, constructors = self.build(Q1 / "main.py", "build_plugins")
        vendor_target = constructors["VendorLink"].call_args.kwargs["target"]
        imu = result.pop(1)
        self.assertIs(imu, constructors["ImuCard"].return_value)
        self.assertIs(vendor_target.keywords["imu_output"], imu.samples)
        self.assertEqual([type(x).__name__ if not isinstance(x, str) else x for x in result],
                         ["LocoStateCard", "BatteryCard", "LedCard", "PresetPosturesCard",
                          "ActionRecordingCard", "NativeTtsCard", "MicCard", "LocoCard", "WaistCard", "JointsCard", "ExpressionCard",
                          "CameraRgbCard", "VisionCaptureCard"])
        constructors["ActionRecordingCard"].assert_called_once_with(17, motion_link=constructors["VendorLink"].return_value)
        constructors["NativeTtsCard"].assert_called_once_with(constructors["VendorLink"].return_value)

    def test_jetson_serves_both_new_cards_without_robot_bundle(self):
        result, constructors = self.build(Q1 / "deploy/jetson_main.py", "plugins")
        self.assertEqual(result, ["JointsCard", "ExpressionCard"])
        constructors["BatteryCard"].assert_not_called()
        # ExpressionCard takes the settings dict directly, like the sibling cards.
        constructors["ExpressionCard"].assert_called_once_with(17, {})

    def test_expression_opt_in_on_both_entries(self):
        for path, entry in ((Q1 / "main.py", "build_plugins"),
                            (Q1 / "deploy/jetson_main.py", "plugins")):
            for value in (True, False, "true", 1, None):
                with self.subTest(entry=entry, value=value):
                    _, constructors = self.build(path, entry, expression={"lifecycle_hooks": value})
                    constructors["ExpressionCard"].assert_called_once_with(
                        17, {"lifecycle_hooks": value})


if __name__ == "__main__":
    unittest.main()
