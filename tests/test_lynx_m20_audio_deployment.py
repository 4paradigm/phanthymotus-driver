"""Offline checks for the isolated M20 audio bridge."""
import sys
import time
import tempfile
import unittest
import json
from pathlib import Path
from queue import Empty, Queue
from types import ModuleType, SimpleNamespace
from unittest.mock import Mock, patch, call
import yaml

DRIVER = Path(__file__).resolve().parents[1] / "deep_robotics/lynx_m20"
sys.path.insert(0, str(DRIVER))
from domain_bridge import CoreBridge, _publish_core
from speaker import HikvisionSpeakerPlugin, SpeakerPlugin
import device

class AudioChunk:
    __module__ = "audio_msgs.msg"

def modules():
    pkg = ModuleType("audio_msgs")
    msg = ModuleType("audio_msgs.msg")
    msg.AudioChunk = AudioChunk
    pkg.msg = msg
    return {"audio_msgs":pkg,"audio_msgs.msg":msg}

class DeploymentTests(unittest.TestCase):
    def test_workbench_audio_manifest_matches_speaker_card(self):
        manifest = json.loads((DRIVER / "deploy/m20-audio.json").read_text(encoding="utf-8"))
        self.assertEqual({"version": 1, "card": "speaker"}, manifest)

    def test_pro_speaker_opt_in_does_not_open_audio_during_assembly(self):
        config = yaml.safe_load((DRIVER / "config.yaml").read_text(encoding="utf-8"))
        config.update(model_variant="pro", battery={"enabled": False},
                      microphone={"enabled": True}, audio={"backend": "hikvision"})
        nodes = Mock(is_pro=True, streams={}, rtsp_streams={}, state_output=[])
        from common.vendor_runtime import DriverBundle
        with patch.dict("os.environ", {}, clear=True), patch.dict(sys.modules, modules()), \
             patch.object(device, "M20Nodes", return_value=nodes), \
             patch("hikvision_audio.HikvisionTransport") as transport:
            disabled = DriverBundle(device.build_plugins(config, "test", Mock()))
            baseline = {card["name"] for card in disabled.get_all_tools()}
            self.assertNotIn("speaker", baseline)
            transport.assert_not_called()
            config["speaker"]["enabled"] = True
            enabled = DriverBundle(device.build_plugins(config, "test", Mock()))
            self.assertEqual(baseline | {"speaker"}, {card["name"] for card in enabled.get_all_tools()})
            self.assertEqual(100, enabled.dispatch("speaker", {"action": "get_volume"})["volume"])
            transport.assert_called_once()
            transport.return_value.open.assert_not_called()
        nodes.core.create_publisher.assert_not_called()

    def test_enabled_alsa_requires_explicit_device_passthrough(self):
        svc=yaml.safe_load((DRIVER/"deploy/alsa.override.yml").read_text())["services"]["deep-robotics-lynx-m20"]
        self.assertEqual(["/dev/snd:/dev/snd"],svc["devices"])
        self.assertEqual("true",svc["environment"]["M20_ALSA_PASSTHROUGH"])
        with patch.dict("os.environ",{},clear=True),patch.object(device,"M20Nodes", return_value=SimpleNamespace(is_pro=False, core=Mock(), robot=Mock(), close=Mock())) as nodes:
            plugins = device.build_plugins({"speaker":{"enabled":True},"audio":{"backend":"alsa"},"battery":{"enabled":False}},"test",SimpleNamespace(executor_robot=Mock()))
            speaker = next(plugin for plugin in plugins if isinstance(plugin, SpeakerPlugin))
            self.assertEqual("error", speaker.dispatch("info", {})["state"])
            self.assertIn("ALSA needs", speaker.dispatch("start", {"input_topic":"/test/audio"})["error"])
        nodes.assert_called_once()

    def test_cancelled_alsa_start_does_not_launch_playback(self):
        from threading import Event
        cancelled = Event()
        cancelled.set()
        plugin = SpeakerPlugin(Mock(), {"enabled": True})
        with patch("speaker.subprocess.Popen") as launch:
            self.assertEqual("idle", plugin._open("/test/audio", cancelled)["state"])
        launch.assert_not_called()
    def test_bridge_mode_skips_parent_core_participant(self):
        import main as entry
        import os
        with tempfile.TemporaryDirectory() as directory:
            profile=Path(directory)/"core.xml"
            profile.write_text("<dds/>")
            with patch.dict(os.environ,{"M20_CORE_FASTDDS_PROFILE":str(profile)}), \
                 patch.object(entry,"configure_body_dds"), patch.object(entry,"run_driver") as run:
                entry.main()
            self.assertIsNone(run.call_args.kwargs["config"]["ros"]["core_domain_id"])
    def test_image_uses_shared_audio_message_package(self):
        manifest = yaml.safe_load((DRIVER / "driver.yaml").read_text(encoding="utf-8"))
        self.assertNotIn("../../noetix/bumi/audio_msgs", manifest["build_context_extras"])
        docker = (DRIVER / "Dockerfile").read_text(encoding="utf-8")
        self.assertNotIn("COPY resource/audio_msgs/", docker)
        self.assertIn("colcon build --packages-select drdds", docker)
        self.assertIn("source /lynx_m20_ws/install/setup.bash", docker)
        self.assertIn("source /ros_ws/install/setup.bash", docker)

    def test_service_contract(self):
        svc = yaml.safe_load((DRIVER/"deploy/service.yml").read_text())["deep-robotics-lynx-m20"]
        env = dict(line.split("=",1) for line in svc["environment"] if "=" in line)
        self.assertIn("/opt/phanthy-motus/.env", svc["env_file"])
        profile = "/opt/phanthy-motus/dds-local.xml"
        self.assertEqual("host",svc["network_mode"])
        self.assertIn(profile+":"+profile+":ro",svc["volumes"])
        self.assertEqual(profile,env["FASTRTPS_DEFAULT_PROFILES_FILE"])
        self.assertEqual(profile,env["M20_CORE_FASTDDS_PROFILE"])
        self.assertEqual("42",env["ROS_DOMAIN_ID"])

    def test_empty_fragment_config_path_loads_image_defaults(self):
        import os
        import main as entry
        from common.vendor_runtime import load_config
        with patch.dict(os.environ, {"CONFIG_PATH": ""}):
            entry.select_hikvision_config()
            self.assertNotIn("CONFIG_PATH", os.environ)
            config = load_config(str(DRIVER / "main.py"))
        self.assertFalse(config["speaker"]["enabled"])

    def test_late_audio_subscription_reply_requires_restart(self):
        with tempfile.TemporaryDirectory() as directory:
            profile = Path(directory) / "dds.xml"
            profile.touch()
            bridge = CoreBridge(profile)
            bridge._worker = Mock()
            bridge._worker.is_alive.return_value = True
            bridge._commands = Queue()
            bridge._replies = Queue()
            with patch.object(bridge._replies, "get", side_effect=Empty):
                with self.assertRaisesRegex(RuntimeError, "restart Driver"):
                    bridge._command("subscribe", 1, "/tts")
            bridge._replies.put(("subscribe", 1, True))
            with self.assertRaisesRegex(RuntimeError, "restart Driver"):
                bridge._command("subscribe", 2, "/new-tts")
            self.assertEqual(("subscribe", 1, "/tts", 10), bridge._commands.get_nowait())
            self.assertTrue(bridge._commands.empty())
            self.assertTrue(bridge.audio_subscription_fault())

    def test_parent_only_accepts_audio_subscription(self):
        with tempfile.TemporaryDirectory() as directory:
            profile=Path(directory)/"dds.xml"
            profile.write_text("<dds/>")
            bridge=CoreBridge(profile)
            bridge._worker=Mock()
            bridge._worker.is_alive.return_value=True
            bridge._commands=Queue()
            bridge._replies=Queue()
            bridge._replies.put(("subscribe",1,True))
            cb=Mock()
            with self.assertRaises(ValueError):
                bridge.create_subscription(str,"/cmd",cb,10)
            serialization = SimpleNamespace(serialize_message=Mock(return_value=b""),
                                            deserialize_message=Mock())
            with patch.dict(sys.modules, {"rclpy.serialization": serialization}):
                lane=bridge.create_subscription(AudioChunk,"/tts",cb,10)
            self.assertEqual(1,lane)
            self.assertEqual(("subscribe",1,"/tts",10),bridge._commands.get_nowait())
            bridge._replies.put(("unsubscribe",1,True))
            self.assertTrue(bridge.destroy_subscription(lane))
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
        audio.stop.assert_called_once_with("tx")

    def test_speaker_info_exposes_failed_subscription_restart_requirement(self):
        audio = Mock()
        audio.info.return_value = {"frames": 0, "frames_dropped": 0,
                                   "state": "idle", "last_error": None}
        nodes = SimpleNamespace(core=SimpleNamespace(audio_subscription_fault=lambda: True))
        speaker = HikvisionSpeakerPlugin(nodes, {"enabled": True}, audio)
        info = speaker.dispatch("info", {})
        self.assertTrue(info["bridge_subscription_fault"])
        self.assertTrue(info["restart_required"])
        alsa = SpeakerPlugin(nodes, {"enabled": True})
        self.assertTrue(alsa.dispatch("info", {})["restart_required"])

    def test_parent_drops_old_subscription_and_expired_dds_input(self):
        import threading
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "dds.xml"
            path.touch()
            bridge = CoreBridge(path)
            accepted = []
            bridge._audio_in = Queue()
            bridge._subscription = (2, AudioChunk, accepted.append)
            now = time.monotonic()
            bridge._audio_in.put((1, now, b"old-topic"))
            bridge._audio_in.put((2, now - 1, b"expired"))
            bridge._audio_in.put((2, now, b"current"))
            def decode(data, cls):
                bridge._stop.set()
                return data
            with patch.dict(sys.modules, {"rclpy.serialization":
                            SimpleNamespace(deserialize_message=decode)}):
                bridge._receive_audio()
            self.assertEqual([b"current"], accepted)
            self.assertEqual(1, bridge.audio_in_dropped())

if __name__=="__main__":
    unittest.main()

