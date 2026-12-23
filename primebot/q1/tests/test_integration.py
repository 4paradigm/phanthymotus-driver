"""Validate entry composition without starting ROS or robot workers."""
import ast
from functools import partial
import unittest
from pathlib import Path
from unittest.mock import Mock

Q1 = Path(__file__).resolve().parents[1]


class IntegratedEntryContract(unittest.TestCase):
    def build(self, path, function_name, **settings):
        tree = ast.parse(path.read_text())
        function = next(n for n in tree.body
                        if isinstance(n, ast.FunctionDef) and n.name == function_name)
        names = ("BatteryCard", "JointsCard", "ExpressionCard", "LedCard", "MicCard",
                 "PresetPosturesCard", "VendorLink", "LocoCard", "WaistCard", "LocoStateCard",
                 "CameraRgbCard", "VisionCaptureCard", "ActionRecordingCard", "NativeTtsCard", "ScreenMediaCard")
        scope = {name: Mock(name=name, return_value=name) for name in names}
        # Cards whose attributes are read need named objects instead of strings.
        scope['MicCard'].from_ros = Mock(
            return_value=type('MicCard', (), {'pulse_server': None, 'source': None})())
        scope['LocoStateCard'] = Mock(
            return_value=type('LocoStateCard', (), {'samples': 'samples'})())
        scope['ImuCard'] = Mock(
            return_value=type('ImuCard', (), {'samples': object()})())
        scope['ScreenMediaCard'].from_config.return_value = type('ScreenMediaCard', (), {'screen': object()})()
        scope['partial'] = partial
        scope['run_link'] = Mock()
        exec(compile(ast.Module(body=[function], type_ignores=[]), str(path), "exec"), scope)
        ros = object()
        result = scope[function_name]({"ros": {"robot_domain_id": 17}, **settings}, "test_q1", ros)
        return result, scope

    def test_dashboard_registers_upstream_cards_and_screen_media(self):
        result, constructors = self.build(Q1 / "main.py", "build_plugins")
        vendor_target = constructors["VendorLink"].call_args.kwargs["target"]
        imu = result.pop(1)
        self.assertIs(imu, constructors["ImuCard"].return_value)
        self.assertIs(vendor_target.keywords["imu_output"], imu.samples)
        self.assertEqual([type(x).__name__ if not isinstance(x, str) else x for x in result],
                         ["LocoStateCard", "BatteryCard", "LedCard", "PresetPosturesCard",
                          "ActionRecordingCard", "NativeTtsCard", "MicCard", "LocoCard", "WaistCard", "JointsCard", "ExpressionCard",
                          "ScreenMediaCard", "CameraRgbCard", "VisionCaptureCard"])
        media = constructors["ScreenMediaCard"].from_config.return_value
        constructors["ScreenMediaCard"].from_config.assert_called_once_with(17, {})
        constructors["ExpressionCard"].assert_called_once_with(media.screen)
        constructors["ActionRecordingCard"].assert_called_once_with(17, motion_link=constructors["VendorLink"].return_value)
        constructors["NativeTtsCard"].assert_called_once_with(constructors["VendorLink"].return_value)

    def test_jetson_serves_both_screen_cards_without_robot_bundle(self):
        result, constructors = self.build(Q1 / "deploy/jetson_main.py", "plugins")
        expression = constructors["ExpressionCard"].return_value
        media = constructors["ScreenMediaCard"].from_config.return_value
        self.assertEqual(result, ["JointsCard", expression, media])
        constructors["BatteryCard"].assert_not_called()
        constructors["ExpressionCard"].assert_called_once_with(media.screen)
        constructors["ScreenMediaCard"].from_config.assert_called_once_with(17, {})

    def test_only_screen_media_receives_the_speaking_settings(self):
        settings = {"effects": {"on_speaking": {"emotion": "speaking"}}}
        for path, name in (("main.py", "build_plugins"), ("deploy/jetson_main.py", "plugins")):
            with self.subTest(path=path):
                result, constructors = self.build(Q1 / path, name, screen_media=settings)
                media = constructors["ScreenMediaCard"].from_config.return_value
                constructors["ExpressionCard"].assert_called_once_with(media.screen)
                expression = constructors["ExpressionCard"].return_value
                self.assertIn(expression, result)
                constructors["ScreenMediaCard"].from_config.assert_called_once_with(17, settings)


if __name__ == "__main__":
    unittest.main()
