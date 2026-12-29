"""Offline checks for the isolated M20 audio bridge."""
import sys
import unittest
from pathlib import Path
from queue import Empty, Queue
from types import ModuleType, SimpleNamespace
from unittest.mock import Mock, patch, call
import yaml

DRIVER = Path(__file__).resolve().parents[1] / "deep_robotics/lynx_m20"
from deep_robotics.lynx_m20.domain_bridge import CoreBridge, _publish_core
from deep_robotics.lynx_m20.speaker import HikvisionSpeakerPlugin
from deep_robotics.lynx_m20 import device

class AudioChunk:
    __module__ = "audio_msgs.msg"

def modules():
    pkg = ModuleType("audio_msgs")
    msg = ModuleType("audio_msgs.msg")
    msg.AudioChunk = AudioChunk
    pkg.msg = msg
    return {"audio_msgs":pkg,"audio_msgs.msg":msg}

class DeploymentTests(unittest.TestCase):
    def test_audio_opt_in_does_not_apply_to_non_pro(self):
        nodes = Mock(is_pro=False, streams={}, rtsp_streams={}, state_output=[])
        config = {key: {"enabled": True} for key in ['speaker']}
        config["battery"] = {"enabled": False}
        with patch.object(device, "M20Nodes", return_value=nodes):
            plugins = device.build_plugins(config, "test", Mock())
        self.assertFalse(any(hasattr(p, "audio") for p in plugins))
        nodes.core.start.assert_called_once()

    def test_opt_in_ignores_disabled_and_reports_bad_config_without_opening(self):
        nodes = Mock(is_pro=True, streams={}, rtsp_streams={}, state_output=[])
        config = {"audio": {"backend": "hikvision", "hikvision": None}, "battery": {"enabled": False}}
        with patch.object(device, "M20Nodes", return_value=nodes), patch.dict("os.environ", {}, clear=True):
            for flag in (None, False, "true", True):
                if flag is not None:
                    config["speaker"] = {"enabled": flag}
                plugins = device.build_plugins(config, "test", Mock())
                cards = [plugin for plugin in plugins if isinstance(plugin, HikvisionSpeakerPlugin)]
                self.assertEqual(int(flag is True), len(cards))
                if cards:
                    self.assertEqual("error", cards[0].dispatch("info", {})["state"])
                    self.assertEqual("error", cards[0].dispatch("start", {})["state"])

    def test_pro_speaker_opt_in_does_not_open_audio_during_assembly(self):
        config = yaml.safe_load((DRIVER / "config.yaml").read_text(encoding="utf-8"))
        config.update(model_variant="pro", battery={"enabled": False},
                      audio={"backend": "hikvision", "hikvision": {}})
        nodes = Mock(is_pro=True, streams={}, rtsp_streams={}, state_output=[])
        from common.vendor_runtime import DriverBundle
        with patch.dict("os.environ", {}, clear=True), patch.dict(sys.modules, {**modules(), "std_msgs.msg": SimpleNamespace(String=str)}), \
             patch.object(device, "M20Nodes", return_value=nodes), \
             patch("deep_robotics.lynx_m20.hikvision_audio.HikvisionTransport") as transport:
            disabled = DriverBundle(device.build_plugins(config, "test", Mock()))
            baseline = {card["name"] for card in disabled.get_all_tools()}
            self.assertNotIn("speaker", baseline)
            nodes.core.prepare_audio_input.assert_not_called()
            transport.assert_not_called()
            config["speaker"]["enabled"] = True
            enabled = DriverBundle(device.build_plugins(config, "test", Mock()))
            self.assertEqual(baseline | {"speaker"}, {card["name"] for card in enabled.get_all_tools()})
            self.assertEqual(100, enabled.dispatch("speaker", {"action": "get_volume"})["volume"])
            nodes.core.prepare_audio_input.assert_called_once_with()
            transport.assert_called_once()
            transport.return_value.open.assert_not_called()
        self.assertEqual(nodes.core.create_publisher.call_args_list,
                         [call(str, "/test/lynx_m20/gas_sensor", 10)] * 2)

    def test_image_uses_shared_audio_message_package(self):
        manifest = yaml.safe_load((DRIVER / "driver.yaml").read_text(encoding="utf-8"))
        self.assertNotIn("../../noetix/bumi/audio_msgs", manifest["build_context_extras"])
        docker = (DRIVER / "Dockerfile").read_text(encoding="utf-8")
        self.assertNotIn("COPY resource/audio_msgs/", docker)
        self.assertIn("colcon build --packages-select drdds", docker)
        self.assertIn("source /lynx_m20_ws/install/setup.bash", docker)
        self.assertIn("from audio_msgs.msg import AudioChunk; AudioChunk()", docker)
        self.assertIn("/ros_entrypoint.sh", docker)

    def test_service_contract(self):
        svc = yaml.safe_load((DRIVER/"deploy/service.yml").read_text())["deep-robotics-lynx-m20"]
        env = dict(line.split("=",1) for line in svc["environment"] if "=" in line)
        self.assertIn("/opt/phanthy-motus/.env", svc["env_file"])
        self.assertNotIn("CONFIG_PATH", svc["environment"])
        profile = "/opt/phanthy-motus/dds-local.xml"
        self.assertEqual("host",svc["network_mode"])
        self.assertIn(profile+":"+profile+":ro",svc["volumes"])
        self.assertEqual(profile,env["FASTRTPS_DEFAULT_PROFILES_FILE"])
        self.assertEqual(profile,env["M20_CORE_FASTDDS_PROFILE"])
        self.assertEqual("42",env["ROS_DOMAIN_ID"])

    @patch.dict("os.environ", {}, clear=True)
    def test_input_allocation_failure_isolated_to_speaker(self):
        bridge = CoreBridge(__file__)
        plugins = []
        config = {"speaker": {"enabled": True}, "audio": {"backend": "hikvision", "hikvision": {}}}
        with patch.object(bridge._context, "Queue", side_effect=[Queue(), OSError("private")]):
            device._register_audio(plugins, SimpleNamespace(core=bridge, is_pro=True), config)
        result = plugins[0].dispatch("start", {"input_topic": "/tts"})
        self.assertEqual("error", result["state"])
        self.assertNotIn("private", str(result))
        self.assertIsNone(bridge._commands)
        self.assertIsNone(bridge._audio_in)
        bridge.destroy_node()

    def test_core_bridge_latches_late_or_mismatched_subscription_reply(self):
        for op, reply in (("subscribe", Empty), ("subscribe", EOFError),
                          ("subscribe", ("subscribe", 99, True)),
                          ("subscribe", ("subscribe", 1, None)), ("unsubscribe", ("unsubscribe", 1, False))):
            with self.subTest(reply=reply):
                bridge = CoreBridge(__file__)
                bridge._worker = Mock()
                bridge._commands = Queue()
                bridge._replies = Mock()
                bridge._replies.get.side_effect = [reply, ("subscribe", 1, True)]
                with self.assertRaisesRegex(RuntimeError, "restart Driver"):
                    bridge._command(op, 1, "/tts")
                with self.assertRaisesRegex(RuntimeError, "restart Driver"):
                    bridge._command("subscribe", 2, "/new_tts")
                self.assertTrue(bridge.audio_subscription_fault())
                self.assertEqual((op, 1, "/tts", 10), bridge._commands.get_nowait())
                self.assertTrue(bridge._commands.empty())
                bridge._replies.get.assert_called_once()

    def test_core_bridge_audio_subscribe_age_generation_and_unsubscribe(self):
        bridge = CoreBridge(__file__)
        self.assertIsNone(bridge._commands)
        self.assertIsNone(bridge._audio_in)
        with patch.object(bridge._context, "Queue", side_effect=Queue):
            bridge.prepare_audio_input()
        bridge._worker = Mock()
        bridge._replies.put(("subscribe", 1, False))
        bridge._replies.put(("subscribe", 2, True))
        bridge._replies.put(("unsubscribe", 2, True))
        accepted = []
        serialization = SimpleNamespace(serialize_message=lambda msg: b"",
                                        deserialize_message=lambda data, cls: data)
        with patch.dict(sys.modules, {**modules(), "rclpy.serialization": serialization}):
            impostor = type("AudioChunk", (), {"__module__": "audio_msgs.msg"})
            for other in (str, impostor):
                with self.assertRaises(ValueError):
                    bridge.create_subscription(other, "/tts", accepted.append, 10)
            self.assertTrue(bridge._commands.empty())
            with self.assertRaisesRegex(RuntimeError, "rejected"):
                bridge.create_subscription(AudioChunk, "/tts", accepted.append, 10)
            self.assertFalse(bridge.audio_subscription_fault())
            self.assertIsNone(bridge._subscription)
            lane = bridge.create_subscription(AudioChunk, "/tts", accepted.append, 10)
            for token in (1, 2):
                self.assertEqual(("subscribe", token, "/tts", 10), bridge._commands.get_nowait())
            bridge._audio_in.put((0, 10, b"old-topic"))
            bridge._audio_in.put((lane, 9.799, b"expired"))
            bridge._audio_in.put((lane, 9.801, b"current"))
            with patch.object(bridge._stop, "is_set", side_effect=[False]*3 + [True]), \
                    patch("deep_robotics.lynx_m20.domain_bridge.time.monotonic", return_value=10):
                bridge._receive_audio()
            with patch.object(bridge._audio_in, "get", side_effect=EOFError):
                bridge._receive_audio()
        self.assertEqual([b"current"], accepted)
        self.assertEqual(2, bridge.audio_in_dropped())
        self.assertTrue(bridge.destroy_subscription(lane))
        self.assertEqual(("unsubscribe", 2, "", 10), bridge._commands.get_nowait())
        self.assertFalse(bridge.destroy_subscription(lane))
        self.assertIsNone(bridge._subscription)

    def test_child_forwards_audio_from_loopback_domain(self):
        rclpy = ModuleType("rclpy")
        rclpy.init, rclpy.shutdown, rclpy.spin_once = Mock(), Mock(), Mock()
        rclpy.ok = Mock(return_value=True)
        node_module = ModuleType("rclpy.node")
        node_module.Node = Mock()
        node = node_module.Node.return_value
        node.destroy_subscription.return_value = True
        serialization = ModuleType("rclpy.serialization")
        serialization.serialize_message = Mock(return_value=b"pcm")
        serialization.deserialize_message = Mock()
        utilities = ModuleType("rosidl_runtime_py.utilities")
        utilities.get_message = Mock()
        commands, replies, audio_in = Queue(), Queue(), Queue()
        commands.put(("subscribe", 7, "/tts", 10))
        commands.put(("unsubscribe", 7, "", 10))
        stop = Mock()
        stop.is_set.side_effect = [False, False, True]
        packet = AudioChunk()
        packet.data = bytes(640)
        rclpy.spin_once.side_effect = lambda *a, **kw: node.create_subscription.call_args.args[2](packet)
        qos = ModuleType("rclpy.qos")
        qos.QoSProfile = lambda **kwargs: SimpleNamespace(**kwargs)
        qos.ReliabilityPolicy = SimpleNamespace(BEST_EFFORT="best_effort")
        fake = {**modules(), "rclpy.qos":qos, "rclpy":rclpy, "rclpy.node":node_module,
                "rclpy.serialization":serialization, "rosidl_runtime_py.utilities":utilities}
        from common import logsafe
        with patch.dict(sys.modules,fake),patch.dict("os.environ",{},clear=True),patch.object(logsafe,"install"):
            _publish_core("/opt/phanthy-motus/dds-local.xml",42,[],stop,Mock(),commands,replies,audio_in)
        rclpy.init.assert_called_once_with(domain_id=42)
        self.assertEqual(("subscribe",7,True),replies.get_nowait())
        self.assertEqual(("unsubscribe",7,True),replies.get_nowait())
        token, queued_at, encoded = audio_in.get_nowait()
        self.assertEqual((7, b"pcm"), (token, encoded))
        self.assertGreater(queued_at, 0)
        self.assertEqual("best_effort", node.create_subscription.call_args.args[3].reliability)
        node.destroy_subscription.assert_called_once_with(node.create_subscription.return_value)

    def test_stop_releases_audio_on_bridge_error(self):
        audio=Mock()
        audio.info.return_value={"frames":0,"frames_dropped":0,"state":"idle","last_error":None}
        audio.stop.return_value={"state":"idle"}
        nodes=Mock()
        nodes.core.destroy_subscription.side_effect=RuntimeError()
        plugin=HikvisionSpeakerPlugin(nodes,{"enabled":True},audio)
        plugin.subscription=1
        result=plugin.stop()
        self.assertEqual("error",result["state"])
        self.assertEqual("core_subscription_cleanup_unconfirmed",result["last_error"])
        audio.stop.assert_called_once_with()

    def test_speaker_info_exposes_failed_subscription_restart_requirement(self):
        audio = Mock()
        audio.info.return_value = {"frames": 0, "frames_dropped": 0,
                                   "state": "idle", "last_error": None}
        nodes = SimpleNamespace(core=SimpleNamespace(audio_subscription_fault=lambda: True))
        speaker = HikvisionSpeakerPlugin(nodes, {"enabled": True}, audio)
        info = speaker.dispatch("info", {})
        self.assertNotIn("bridge_subscription_fault", info)
        self.assertTrue(info["restart_required"])
        card = HikvisionSpeakerPlugin(object(), {"enabled": True}, audio)
        self.assertEqual(0, card.dispatch("info", {})["bridge_queue_dropped"])

if __name__=="__main__":
    unittest.main()
