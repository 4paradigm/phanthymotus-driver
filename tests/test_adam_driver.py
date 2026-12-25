import importlib.util
import sys
import types
import unittest
from pathlib import Path
from unittest import mock


ROOT = Path(__file__).resolve().parents[1]
DRIVER = ROOT / "pndbotics" / "adam"


def load_device():
    sys.path.insert(0, str(DRIVER))
    try:
        sys.modules.pop("device", None)
        spec = importlib.util.spec_from_file_location("adam_device", DRIVER / "device.py")
        module = importlib.util.module_from_spec(spec)
        with mock.patch.dict(sys.modules, {"numpy": mock.Mock()}):
            spec.loader.exec_module(module)
        return module
    finally:
        sys.path.remove(str(DRIVER))


class AdamHandStatePluginTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.device = load_device()

    def _plugin(self, payload):
        cache = mock.Mock()
        cache.snapshot.return_value = payload
        cache.status.return_value = {"reader_available": True}
        node = types.SimpleNamespace(_topic="/adam/state/hand", set_active=mock.Mock())
        with mock.patch.object(self.device, "_HandStatePublisherNode", return_value=node):
            plugin = self.device.HandStatePlugin({}, "adam", mock.Mock(), cache)
        return plugin

    def test_info_includes_topic_for_fresh_sample(self):
        plugin = self._plugin({"position": [0] * 12, "fresh": True})

        result = plugin.dispatch("info", {})

        self.assertEqual([{"topic": "/adam/state/hand", "format": "data/json"}], result["topic_out"])
        self.assertEqual([0] * 12, result["position"])

    def test_info_includes_topic_when_waiting_for_sample(self):
        plugin = self._plugin(None)

        result = plugin.dispatch("info", {})

        self.assertEqual("waiting", result["state"])
        self.assertEqual([{"topic": "/adam/state/hand", "format": "data/json"}], result["topic_out"])


def fake_state_node():
    # Bundle construction enumerates all default StatePlugin outputs, including
    # both leg odometry topics, before head_servo can use the shared feedback.
    return types.SimpleNamespace(
        _topic_skeleton="/adam/state/joints",
        _topic_motor_state="/adam/state/motors",
        _topic_robot_state="/adam/state/robot",
        _topic_imu="/adam/state/imu",
        _topic_battery="/adam/state/battery",
        _topic_leg_odom_json="/adam/state/leg_odometry",
        _topic_leg_odom="/adam/state/odom",
        servo_feedback=mock.Mock(return_value=(None, None)),
        set_active=mock.Mock(),
    )


class AdamStatePluginTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.device = load_device()

    def _plugin(self):
        node = fake_state_node()
        with mock.patch.object(self.device, "_StatePublisherNode", return_value=node):
            return self.device.StatePlugin({}, "adam", mock.Mock(), "pro")

    def test_motor_and_robot_state_tool_contracts(self):
        plugin = self._plugin()
        tools = {tool["name"]: tool for tool in plugin.get_tools()}

        self.assertEqual(
            [{"topic": "/adam/state/motors", "format": "data/json"}],
            tools["motor_state"]["topic_out"],
        )
        self.assertEqual(
            [{"topic": "/adam/state/robot", "format": "data/json"}],
            tools["robot_state"]["topic_out"],
        )
        self.assertEqual(
            [{"topic": "/adam/state/motors", "format": "data/json"}],
            plugin.dispatch("info", {"_tool_name": "motor_state"})["topic_out"],
        )
        self.assertEqual(
            [{"topic": "/adam/state/robot", "format": "data/json"}],
            plugin.dispatch("info", {"_tool_name": "robot_state"})["topic_out"],
        )


class AdamHeadServoTests(unittest.TestCase):
    @unittest.skipUnless((DRIVER / "driver.yaml").is_file(), "marketplace manifest is only shipped in source")
    def test_marketplace_matches_default_bundle(self):
        import yaml

        device = load_device()
        config = yaml.safe_load((DRIVER / "config.yaml").read_text())
        manifest = yaml.safe_load((DRIVER / "driver.yaml").read_text())
        mic = mock.Mock(spec=["get_tool"])
        mic.get_tool.return_value = {"name": "mic"}
        with mock.patch.dict(sys.modules, {"adam_mic": types.SimpleNamespace(MicPlugin=lambda *_: mic)}), \
             mock.patch.object(sys, "path", [str(DRIVER), *sys.path]), \
             mock.patch.object(device, "Node"), \
             mock.patch.object(device, "_StatePublisherNode", return_value=fake_state_node()), \
             mock.patch.object(device, "_HandStatePublisherNode"), \
             mock.patch.object(device, "HAS_ROS2", True):
            bundle = device.AdamDeviceBundle(config, "adam", mock.Mock(), None)
        # The manifest lists tools discoverable by default. head_servo is
        # opt-in only. The pointcloud flag controls auto-start, not discovery.
        self.assertCountEqual([card["name"] for card in manifest["cards"]], bundle._tool_map.keys())
        self.assertNotIn("head_servo", bundle._tool_map)
        self.assertIsInstance(bundle._tool_map["loco"], device.RlLocoPlugin)

    def test_opt_in_registration_still_requires_explicit_consent(self):
        import yaml

        device = load_device()
        config = yaml.safe_load((DRIVER / "config.yaml").read_text())
        self.assertIs(config["plugins"]["head_servo"]["enabled"], False)
        config["plugins"]["head_servo"]["enabled"] = True
        node = fake_state_node()
        for name, settings in config["plugins"].items():
            if name not in ("arm", "head_servo", "state", "leg_odometry"):
                settings["enabled"] = False
        with mock.patch.dict(sys.modules, {"device": device}), \
             mock.patch.object(sys, "path", [str(DRIVER), *sys.path]), \
             mock.patch.object(device, "_StatePublisherNode", return_value=node), \
             mock.patch.object(device, "HAS_ROS2", True):
            sys.modules.pop("head_servo", None)
            bundle = device.AdamDeviceBundle(config, "adam", mock.Mock(), None)
        servo = bundle._tool_map["head_servo"]
        self.assertEqual(servo.PREFIX, "head_servo")
        tool = servo.get_tool()
        self.assertCountEqual(tool["inputSchema"]["x-resource"], ["head", "adam_upper_body", "base"])
        self.assertIs(tool["configSchema"]["properties"]["allow_full_body_hold"]["default"], False)
        self.assertEqual(tool["topic_in"][0]["format"], "control/head_velocity")
        result = bundle.dispatch("head_servo", {"action": "start", "input_topic": "/navi/head_cmd"})
        self.assertEqual(result["state"], "error")
        self.assertIn("31 轴", result["error"])
        info = bundle.dispatch("head_servo", {"action": "info"})
        self.assertIs(servo.feedback, bundle._tool_map["motor_state"])
        node.servo_feedback.assert_called_once_with()
        self.assertFalse(info["reserved"])
        self.assertEqual(info["writes"], 0)
        self.assertEqual(info["control_interface"]["rate"]["max_obs_age_ms"], 300)


class AdamBatteryPayloadTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.device = load_device()

    def test_payload_retains_bms_values_and_lowstate_source(self):
        battery = types.SimpleNamespace(
            voltage=48.2,
            current=3.4,
            power=163.9,
            wh_accumulated=120.0,
            status="normal",
        )

        result = self.device._battery_payload(battery, 123)

        self.assertEqual(123, result["timestamp_ms"])
        self.assertEqual("rt/lowstate", result["source_topic"])
        self.assertEqual(48.2, result["voltage"])
        self.assertEqual("normal", result["status"])


if __name__ == "__main__":
    unittest.main()
