import sys, unittest
from pathlib import Path
from unittest.mock import patch
DRIVER=Path(__file__).resolve().parents[1]/"deep_robotics"/"lynx_m20"
sys.path.insert(0,str(DRIVER))
from microphone import MicrophonePlugin
from audio_common import FORMAT, MESSAGE_TYPE, command, FRAME_BYTES, CAPTURE_BYTES
class Tests(unittest.TestCase):
    def card(self,cfg):
        return MicrophonePlugin(None,'test',cfg)

    def test_slow_audio_actions_report_once_after_mcp_response(self):
        import threading
        import audio_common
        from unittest.mock import patch
        card = self.card({"enabled": True})
        release = threading.Event()
        notified = threading.Event()
        with patch.object(card, "_open", side_effect=lambda *a, **k: (
                release.wait(2), {"state": "running"})[1]), \
                patch.object(audio_common, "SYNC_WAIT", 0.02), \
                patch.object(audio_common, "acp_notify", side_effect=lambda *a, **k: notified.set()) as notify:
            self.assertIn("start", card.get_tool()["inputSchema"]["x-completion"]["actions"])
            result = card.dispatch("start", {"input_topic": "/pcm"})
            self.assertEqual("starting", result["state"])
            self.assertEqual("starting", card.dispatch("info", {})["state"])
            release.set()
            self.assertFalse(notified.wait(.05))
            card.response_sent(result["action_id"])
            self.assertTrue(notified.wait(1))
            notify.assert_called_once()
            self.assertEqual((result["action_id"], "completed"), notify.call_args.args[:2])


    def test_contract(self):
        card=self.card({})
        definition=card.get_tool()
        self.assertEqual("microphone",definition["name"])
        self.assertEqual(FORMAT,definition["topic_out"][0]["format"])
        self.assertEqual(MESSAGE_TYPE,definition["topic_out"][0]["message_type"])
        self.assertEqual("idle",card.dispatch("info",{})["state"])
    def test_disabled_and_boot_no_process(self):
        card=self.card({})
        with patch("microphone.subprocess.Popen") as spawn:
            card.start()
            self.assertEqual("error",card.dispatch("start",{"input_topic":"/test/pcm"})["state"])
            spawn.assert_not_called()
        self.assertEqual("idle",card.dispatch("stop",{})["state"])
    def test_explicit_device(self):
        self.assertEqual(["arecord","-q","-D","plughw:CARD=USB,DEV=0","-t","raw","-f","S16_LE","-r","16000","-c","1"],command("arecord","plughw:CARD=USB,DEV=0"))
        for value in [None,"","bad; command","/tmp/device"]:
            with self.assertRaises(ValueError): command("arecord",value)
        self.assertEqual(640,FRAME_BYTES)
    def test_missing_device(self):
        card=self.card({"enabled":True})
        with patch("microphone.subprocess.Popen") as spawn:
            self.assertEqual("error",card.dispatch("start",{"input_topic":"/test/pcm"})["state"])
            spawn.assert_not_called()


class IntegrationTests(unittest.TestCase):
    def test_registration_and_image(self):
        self.assertNotIn("name: microphone,", (DRIVER/"driver.yaml").read_text(encoding="utf-8"))
        self.assertIn("microphone.py", (DRIVER/"Dockerfile").read_text(encoding="utf-8"))
        self.assertIn("microphone:", (DRIVER/"config.yaml").read_text(encoding="utf-8"))


import io, threading, time, types
from unittest.mock import Mock
class Chunk:
    def __init__(self):
        self.header=types.SimpleNamespace(stamp=types.SimpleNamespace(sec=0,nanosec=0))
        self.format=FORMAT
        self.data=b""
def modules():
    a=types.ModuleType("audio_msgs");m=types.ModuleType("audio_msgs.msg")
    m.AudioChunk=Chunk;a.msg=m
    return {"audio_msgs":a,"audio_msgs.msg":m}
def wait_for(predicate):
    deadline=time.monotonic()+1
    while not predicate() and time.monotonic()<deadline: time.sleep(.005)
    return predicate()

class AudioFlowTests(unittest.TestCase):
    def test_hikvision_chunks_meet_core_asr_minimum_and_clear_partial_on_restart(self):
        from microphone import HikvisionMicrophonePlugin
        class Audio:
            state = "idle"
            def info(self, direction):
                return {"state": self.state, "last_error": None}
            def start(self, direction, emit=None, **kwargs):
                self.emit = emit
                self.state = "running"
                return self.info(direction)
            def stop(self, direction):
                self.state = "idle"
                return self.info(direction)
        audio = Audio()
        published = []
        core = Mock()
        core.create_publisher.return_value = types.SimpleNamespace(publish=published.append)
        card = HikvisionMicrophonePlugin(types.SimpleNamespace(core=core), "test",
                                        {"enabled": True}, audio)
        with patch.dict(sys.modules, modules()):
            card.dispatch("start", {})
            audio.emit(b"\x01\x00" * 320)
            self.assertEqual([], published)
            card.dispatch("stop", {})
            self.assertEqual(1, card.partial_frames_dropped)
            card.dispatch("start", {})
            with patch("microphone.time.monotonic", side_effect=[1, 2, 2.02]):
                audio.emit(b"\x02\x00" * 320)
                audio.emit(b"\x03\x00" * 320)  # old partial frame expired across reconnect
                audio.emit(b"\x04\x00" * 320)
            self.assertEqual(1, len(published))
            message = published[0]
            self.assertEqual(CAPTURE_BYTES, len(message.data))
            self.assertGreaterEqual(len(message.data), 1024)
            self.assertEqual(b"\x03\x00" * 320 + b"\x04\x00" * 320, message.data)
            self.assertEqual(FORMAT, message.format)
            self.assertEqual(1, card.partial_frames_dropped)
            self.assertEqual(1, card.capture_chunks)
            self.assertGreater(message.header.stamp.sec, 1_000_000_000)
            card.stop()

    def test_ordered_bridge_discards_stopped_generation_and_keeps_new_frames(self):
        import multiprocessing
        import queue
        import tempfile
        import domain_bridge
        from common import logsafe

        class AudioChunk:
            __module__ = "audio_msgs.msg"

        context = multiprocessing.get_context("spawn")
        local = types.SimpleNamespace(Queue=lambda maxsize: queue.Queue(maxsize),
                                      Event=threading.Event, Value=context.Value,
                                      RawValue=context.RawValue)
        serialization = types.SimpleNamespace(serialize_message=lambda msg: msg,
                                              deserialize_message=lambda msg, _: msg)
        node = Mock()
        with tempfile.TemporaryDirectory() as scratch, \
             patch.object(domain_bridge.multiprocessing, "get_context", return_value=local), \
             patch.dict(sys.modules, {"rclpy.serialization": serialization}):
            profile = Path(scratch) / "dds.xml"
            profile.touch()
            bridge = domain_bridge.CoreBridge(profile)
            publisher = bridge.create_publisher(AudioChunk, "/test/audio", 4)
            publisher.set_active(True)
            publisher.publish(b"old")
            publisher.set_active(False)
            publisher.publish(b"while-stopped")
            publisher.set_active(True)
            publisher.publish(b"new-1")
            publisher.publish(b"new-2")
            stop = Mock()
            stop.is_set.side_effect = [False, False, False, True]
            fake = {
                "rclpy": types.SimpleNamespace(init=Mock(), ok=lambda: True, shutdown=Mock()),
                "rclpy.node": types.SimpleNamespace(Node=lambda _: node),
                "rosidl_runtime_py.utilities": types.SimpleNamespace(get_message=lambda _: AudioChunk),
            }
            with patch.dict(sys.modules, fake), patch.object(logsafe, "install"):
                domain_bridge._publish_core(str(profile), 42, bridge._lanes, stop, Mock())
            self.assertEqual([b"new-1", b"new-2"],
                             [call.args[0] for call in node.create_publisher.return_value.publish.call_args_list])
            self.assertEqual(1, publisher.dropped())

    def test_capture_real_pcm_bytes_from_fake_process(self):
        nodes=Mock()
        p=Mock()
        p.stdout=io.BytesIO(b"\x01\x00"*640+b"\x01")
        p.stdin=None;p.poll.return_value=None
        card=MicrophonePlugin(nodes,"test",{"enabled":True,"device":"default"})
        with patch.dict(sys.modules,modules()),patch("microphone.subprocess.Popen",return_value=p) as spawn:
            card.dispatch("start",{})
            self.assertTrue(wait_for(lambda:card.frames==1))
            card.worker.join(1)
            message=card.publisher.publish.call_args.args[0]
            self.assertEqual(FORMAT,message.format)
            self.assertEqual(b"\x01\x00"*640,message.data)
            self.assertEqual(1,card.publisher.publish.call_count)
            self.assertFalse(card.dispatch("info",{})["capture_timestamp_trusted"])
            self.assertEqual("idle",card.dispatch("stop",{})["state"])
            spawn.assert_called_once()
            p.terminate.assert_called()

if __name__=="__main__": unittest.main()
