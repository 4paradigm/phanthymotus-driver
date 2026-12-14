import sys,unittest,json
from pathlib import Path
from types import SimpleNamespace as N
DRIVER=Path(__file__).resolve().parents[1]/"deep_robotics/lynx_m20"
sys.path.insert(0,str(DRIVER))
from remote_controller import convert,AXES,RemoteControllerCard
from unittest.mock import patch
def msg(**kw):
    return N(data=N(**({k:0. for k in AXES}|kw)))
class RemoteTest(unittest.TestCase):
    def test_card_is_in_default_config_and_manifest(self):
        import yaml

        driver = Path(__file__).resolve().parents[1] / "deep_robotics/lynx_m20"
        config = yaml.safe_load((driver / "config.yaml").read_text(encoding="utf-8"))
        manifest = yaml.safe_load((driver / "driver.yaml").read_text(encoding="utf-8"))
        self.assertTrue(config["remote_controller"]["enabled"])
        self.assertIn(
            {"name": "remote_controller", "type": "sensor"},
            manifest["cards"],
        )

    def test_nonzero_not_takeover(self):
        s,_=convert(msg(x=.7))
        self.assertTrue(s["nonzero_input"])
        self.assertIsNone(s["operator_active"])
        self.assertIsNone(s["takeover"])
        self.assertIsNone(s["connected"])
    def test_neutral_not_proof_of_no_operator(self):
        s,_=convert(msg())
        self.assertFalse(s["nonzero_input"])
        self.assertIsNone(s["operator_active"])
    def test_invalid_axes(self):
        for v in (1.01,float("inf"),float("nan")):
            with self.assertRaises(ValueError):convert(msg(x=v))

    def test_input_stream_status_does_not_imply_authority(self):
        card = RemoteControllerCard(None, "test", "remote_controller", "test",
                                    {"enabled": True}, [("handle_steer", "/HANDLE_STEER", object, convert)])
        def check(status, nonzero):
            info = card.dispatch("info", {})
            self.assertEqual(info["input_stream_status"], status)
            self.assertIs(info["nonzero_input"], nonzero)
            self.assertIsNone(info["connected"])
            self.assertIsNone(info["takeover"])
            self.assertFalse(info["source_identity_verified"])
        check("stopped", None)
        card.running = True
        check("waiting", None)
        with patch("optional_stream.time.monotonic", return_value=100):
            card.samples["handle_steer"] = (99, convert(msg(roll=.89))[0])
            check("receiving", True)
            card.samples["handle_steer"] = (100, convert(msg())[0])
            check("receiving", False)
        with patch("optional_stream.time.monotonic", return_value=104):
            check("stale", None)
        card.error = "ValueError"
        card.samples.clear()
        check("error", None)
        card.stop()
        check("stopped", None)

    def test_core_publisher_is_registered_before_bridge_start_and_reused(self):
        from types import ModuleType
        from unittest.mock import patch

        class String:
            data = ""

        class Publisher:
            def __init__(self):
                self.messages = []

            def publish(self, message):
                self.messages.append(message.data)

        class Core:
            def __init__(self):
                self.publisher = Publisher()
                self.registrations = []

            def create_publisher(self, message_type, topic, depth):
                self.registrations.append((message_type, topic, depth))
                return self.publisher

        class Robot:
            def create_subscription(self, _message_type, topic, callback, _qos):
                self.topic = topic
                self.callback = callback
                return callback

            def destroy_subscription(self, _subscription):
                pass

        core, robot = Core(), Robot()
        nodes = N(core=core, robot=robot)
        drdds, drdds_msg = ModuleType("drdds"), ModuleType("drdds.msg")
        drdds_msg.Steer = object
        std_msgs, std_msgs_msg = ModuleType("std_msgs"), ModuleType("std_msgs.msg")
        std_msgs_msg.String = String
        std_msgs_msg.UInt8MultiArray = type("UInt8MultiArray", (), {})
        rclpy, qos = ModuleType("rclpy"), ModuleType("rclpy.qos")
        qos.qos_profile_sensor_data = object()
        with patch.dict(sys.modules, {
            "drdds": drdds, "drdds.msg": drdds_msg,
            "std_msgs": std_msgs, "std_msgs.msg": std_msgs_msg,
            "rclpy": rclpy, "rclpy.qos": qos,
        }):
            from remote_controller import build
            card = build(nodes, "lynx_m20", {"enabled": True})
            self.assertEqual(core.registrations, [(String, "/lynx_m20/lynx_m20/remote_controller", 4)])
            self.assertEqual(card.dispatch("start", {})["state"], "running")
            robot.callback(msg(x=0.4))
            card.dispatch("stop", {})

        self.assertEqual(len(core.registrations), 1)
        self.assertEqual(len(core.publisher.messages), 1)
        sample = json.loads(core.publisher.messages[0])
        self.assertEqual(sample["axes_normalized"]["x"], 0.4)
        self.assertEqual(sample["axis_x"], 0.4)
