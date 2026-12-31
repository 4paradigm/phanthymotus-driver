"""Validate entry composition without starting ROS or robot workers."""
import ast
from functools import partial
import unittest
from pathlib import Path
from unittest.mock import Mock

Q1 = Path(__file__).resolve().parents[1]


class IntegratedEntryContract(unittest.TestCase):
    def build(self, path, function_name):
        tree = ast.parse(path.read_text())
        function = next(n for n in tree.body
                        if isinstance(n, ast.FunctionDef) and n.name == function_name)
        names = ("BatteryCard", "JointsCard", "JointCommandCard", "ExpressionCard", "LedCard", "MicCard", "SpeakerCard",
                 "PresetPosturesCard", "TeleopVendorLink", "LocoCard", "WaistCard", "LocoStateCard",
                 "CameraRgbCard", "VisionCaptureCard", "ActionRecordingCard", "NativeTtsCard", "ScreenMediaCard",
                 "Q1TeleopLinkClient", "Q1TeleopControlCard", "JointServoCard", "Q1IKCard",
                 "make_joints_reader", "make_motion_reader")
        scope = {name: Mock(name=name, return_value=name) for name in names}
        scope["JointServoCard"].return_value = type("JointServoCard", (), {"ik_session": Mock()})()
        # Cards whose attributes are read need named objects instead of strings.
        mic = type("MicCard", (), {})()
        mic.pulse_server = "tcp:test-mic"
        mic.source = None
        mic.topic_out = [{"topic": "/test_q1/mic/audio"}]
        scope["MicCard"].from_ros = Mock(return_value=mic)
        scope['LocoStateCard'] = Mock(
            return_value=type('LocoStateCard', (), {'samples': 'samples'})())
        scope['ImuCard'] = Mock(
            return_value=type('ImuCard', (), {'samples': object()})())
        scope['ScreenMediaCard'].from_config.return_value = type('ScreenMediaCard', (), {'screen': object()})()
        joints = type('JointsCard', (str,), {'model_path': '/models/q1/q1_v3.urdf'})
        scope['JointsCard'].return_value = joints('JointsCard')
        scope["SpeakerCard"].return_value = type("SpeakerCard", (), {"volume": object()})()
        scope['partial'] = partial
        scope['run_teleop_link'] = Mock()
        exec(compile(ast.Module(body=[function], type_ignores=[]), str(path), "exec"), scope)
        ros = object()
        settings = {"effects": {"on_speaking": {"emotion": "speaking"}}}
        result = scope[function_name]({"ros": {"robot_domain_id": 17}, "screen_media": settings}, "test_q1", ros)
        media = scope["ScreenMediaCard"].from_config
        media.assert_called_once_with(17, settings)
        scope["ExpressionCard"].assert_called_once_with(media.return_value.screen)
        return result, scope

    def test_dashboard_registers_upstream_cards_and_screen_media(self):
        result, constructors = self.build(Q1 / "main.py", "build_plugins")
        vendor_target = constructors["TeleopVendorLink"].call_args.kwargs["target"]
        imu = result.pop(1)
        self.assertIs(imu, constructors["ImuCard"].return_value)
        self.assertIs(vendor_target.keywords["imu_output"], imu.samples)
        self.assertEqual([type(x).__name__ if not isinstance(x, str) else x for x in result],
                         ["LocoStateCard", "BatteryCard", "LedCard", "PresetPosturesCard",
                          "ActionRecordingCard", "SpeakerCard", "NativeTtsCard", "MicCard", "LocoCard", "WaistCard",
                          "JointsCard", "JointCommandCard", "Q1IKCard", "JointServoCard", "Q1TeleopControlCard", "ExpressionCard", "ScreenMediaCard",
                          "CameraRgbCard", "VisionCaptureCard"])
        link = constructors["TeleopVendorLink"].return_value
        constructors["ActionRecordingCard"].assert_called_once_with(17, motion_link=link)
        constructors["WaistCard"].assert_called_once_with(link)
        constructors["JointCommandCard"].assert_called_once_with(
            link, constructors["make_joints_reader"].return_value, constructors["JointsCard"].return_value.model_path)
        self.assertTrue(constructors["JointsCard"].call_args.kwargs["publish_angles"])
        constructors["make_joints_reader"].assert_called_once_with(constructors["JointsCard"].return_value)
        self.assertIs(constructors["Q1TeleopLinkClient"].call_args.args[0], link)
        constructors["Q1TeleopLinkClient"].assert_any_call(link, owner="joint_servo")
        self.assertIs(constructors["JointServoCard"].call_args.args[3],
                      constructors["make_joints_reader"].return_value)
        output = constructors["SpeakerCard"].return_value
        constructors["NativeTtsCard"].assert_called_once_with(link, speaker=output, volume=output.volume)
        speaker = constructors["SpeakerCard"].call_args
        self.assertIs(speaker.args[1], link)
        self.assertEqual(speaker.kwargs["mic_topic"], "/test_q1/mic/audio")
        self.assertIs(speaker.kwargs["mic_server"], constructors["MicCard"].from_ros.return_value.pulse_server)

    def test_jetson_serves_both_screen_cards_without_robot_bundle(self):
        result, constructors = self.build(Q1 / "deploy/jetson_main.py", "plugins")
        expression = constructors["ExpressionCard"].return_value
        media = constructors["ScreenMediaCard"].from_config.return_value
        self.assertEqual(result, ["JointsCard", expression, media])
        constructors["BatteryCard"].assert_not_called()

if __name__ == "__main__":
    unittest.main()
