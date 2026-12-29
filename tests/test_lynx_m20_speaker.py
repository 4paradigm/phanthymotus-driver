import re, sys, unittest
from pathlib import Path
from unittest.mock import patch
DRIVER=Path(__file__).resolve().parents[1]/"deep_robotics"/"lynx_m20"
sys.path.insert(0,str(DRIVER))
from speaker import SpeakerPlugin
from audio_common import FORMAT, MESSAGE_TYPE, command, FRAME_BYTES
class Tests(unittest.TestCase):
    def card(self,cfg):
        return SpeakerPlugin(None,cfg)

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



    def test_stuck_playback_returns_structured_stop_error(self):
        from unittest.mock import Mock
        card = self.card({"enabled": True})
        card.worker = Mock()
        self.assertEqual("worker_stop_timeout", card.dispatch("stop", {})["last_error"])

    def test_contract(self):
        card=self.card({})
        definition=card.get_tool()
        self.assertEqual("speaker",definition["name"])
        self.assertEqual(FORMAT,definition["topic_in"][0]["format"])
        self.assertEqual(MESSAGE_TYPE,definition["topic_in"][0]["message_type"])
        self.assertEqual("idle",card.dispatch("info",{})["state"])

    def test_hikvision_schema_uses_english_labels(self):
        from speaker import HikvisionSpeakerPlugin

        definition = HikvisionSpeakerPlugin(None, {"enabled": True}, None).get_tool()
        schema = definition["inputSchema"]
        self.assertEqual(
            [("start", "Start"), ("stop", "Stop"), ("info", "Status"),
             ("set_volume", "Set Volume"), ("get_volume", "Get Volume")],
            [(item["const"], item["title"])
             for item in schema["properties"]["action"]["oneOf"]],
        )
        self.assertEqual("Volume (%)", schema["properties"]["volume"]["title"])
        self.assertEqual(["volume"], schema["x-action-params"]["set_volume"]["params"])
        self.assertNotRegex(repr(definition), r"[\u4e00-\u9fff]")
    def test_disabled_and_boot_no_process(self):
        card=self.card({})
        with patch("speaker.subprocess.Popen") as spawn:
            card.start()
            self.assertEqual("error",card.dispatch("start",{"input_topic":"/test/pcm"})["state"])
            spawn.assert_not_called()
        self.assertEqual("idle",card.dispatch("stop",{})["state"])
    def test_explicit_device(self):
        self.assertEqual(["aplay","-q","-D","plughw:CARD=USB,DEV=0","-t","raw","-f","S16_LE","-r","16000","-c","1"],command("aplay","plughw:CARD=USB,DEV=0"))
        for value in [None,"","bad; command","/tmp/device"]:
            with self.assertRaises(ValueError): command("aplay",value)
        self.assertEqual(640,FRAME_BYTES)
    def test_missing_device(self):
        card=self.card({"enabled":True})
        with patch("speaker.subprocess.Popen") as spawn:
            self.assertEqual("error",card.dispatch("start",{"input_topic":"/test/pcm"})["state"])
            spawn.assert_not_called()
    def test_invalid_topic(self):
        card=self.card({"enabled":True,"device":"default"})
        with patch("speaker.subprocess.Popen") as spawn:
            for topic in ("not_absolute", "/tts/42", "/tts//pcm", "/tts/"):
                self.assertEqual("error",card.dispatch("start",{"input_topic":topic})["state"])
            spawn.assert_not_called()


class IntegrationTests(unittest.TestCase):
    def test_registration_and_image(self):
        self.assertIn("plugins.append(SpeakerPlugin(", (DRIVER/"device.py").read_text(encoding="utf-8"))
        self.assertNotIn("name: speaker,", (DRIVER/"driver.yaml").read_text(encoding="utf-8"))
        self.assertIn("speaker.py", (DRIVER/"Dockerfile").read_text(encoding="utf-8"))
        self.assertIn("speaker:", (DRIVER/"config.yaml").read_text(encoding="utf-8"))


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
    def test_hikvision_volume_changes_queued_playback_without_reopening(self):
        from queue import Empty, Queue
        from test_lynx_m20_network_audio import FakeTransport
        from hikvision_audio import AudioSession, pcm_to_ulaw
        from speaker import HikvisionSpeakerPlugin

        transport = FakeTransport()
        request, sent = Queue(), Queue()

        def transmit(stop, next_frame):
            while not stop.is_set():
                try:
                    request.get(timeout=.02)
                except Empty:
                    continue
                sent.put(next_frame())

        transport.transmit = transmit
        audio = AudioSession(transport)
        core = Mock()
        card = HikvisionSpeakerPlugin(types.SimpleNamespace(core=core), {"enabled": True}, audio)
        chunk = Chunk()
        chunk.data = (12000).to_bytes(2, "little", signed=True) * 320

        def play():
            request.put(True)
            encoded = sent.get(timeout=2)
            return encoded

        try:
            self.assertEqual({"volume": 100}, card.dispatch("get_volume", {}))
            self.assertEqual({"state": "set", "volume": 20}, card.dispatch("set_volume", {"volume": 20}))
            self.assertEqual(0, transport.opens)
            for invalid in (None, True, "50", -1, 101, 50.5):
                self.assertEqual("error", card.dispatch("set_volume", {"volume": invalid})["state"])
            self.assertEqual(20, card.dispatch("info", {})["volume"])

            with patch.dict(sys.modules, modules()):
                self.assertEqual("ready", card.dispatch("start", {"input_topic": "/audio/test"})["state"])
            callback = core.create_subscription.call_args.args[2]

            callback(chunk)
            card.dispatch("set_volume", {"volume": 100})
            self.assertEqual(pcm_to_ulaw(chunk.data), play())

            chunk.format = "pcm_16k_16bit_mono"
            callback(chunk)
            card.dispatch("set_volume", {"volume": 50})
            half = (6000).to_bytes(2, "little", signed=True) * 320
            self.assertEqual(pcm_to_ulaw(half), play())

            callback(chunk)
            card.dispatch("set_volume", {"volume": 0})
            self.assertEqual(b"\xff" * 160, play())
            self.assertEqual(3, card.dispatch("info", {})["frames_written"])
            self.assertEqual(1, transport.opens)
            self.assertEqual(0, transport.closes)
        finally:
            card.stop()
        self.assertEqual({"volume": 0}, card.dispatch("get_volume", {}))

    def test_first_tts_burst_arriving_inside_subscription_setup_is_preserved(self):
        import threading
        from test_lynx_m20_network_audio import FakeTransport, wait
        from hikvision_audio import AudioSession, pcm_to_ulaw
        from speaker import HikvisionSpeakerPlugin
        transport = FakeTransport()
        consume = threading.Event()
        frames = []
        def transmit(stop, frame):
            consume.wait(1)
            while not stop.wait(.001):
                frames.append(frame())
        transport.transmit = transmit
        audio = AudioSession(transport)
        messages = []
        for amplitude in (1000, 2000, 3000, 4000, 5000):
            chunk = Chunk()
            chunk.data = amplitude.to_bytes(2, "little", signed=True) * 1600
            messages.append(chunk)
        def subscribe(cls, topic, callback, depth):
            for message in messages:
                callback(message)
            consume.set()
            return 1
        core = types.SimpleNamespace(create_subscription=subscribe, destroy_subscription=lambda _: True)
        card = HikvisionSpeakerPlugin(types.SimpleNamespace(core=core), {"enabled": True}, audio)
        try:
            with patch.dict(sys.modules, modules()):
                self.assertEqual("ready", card.dispatch("start", {"input_topic": "/tts/first"})["state"])
            self.assertTrue(wait(lambda: audio.info("tx")["frames"] >= 25))
            self.assertEqual([pcm_to_ulaw(message.data[:640]) for message in messages for _ in range(5)],
                             frames[:25])
            self.assertEqual(0, audio.info("tx")["frames_dropped"])
        finally:
            consume.set()
            card.stop()

    def test_http_playback_topic_switch_drops_late_dds_callbacks(self):
        from test_lynx_m20_audio_http import device_server, until
        from speaker import HikvisionSpeakerPlugin
        from hikvision_audio import pcm_to_ulaw
        callbacks = []
        core = Mock()
        core.create_subscription.side_effect = lambda _, topic, cb, depth: (
            callbacks.append(cb) or len(callbacks))
        core.destroy_subscription.return_value = True
        with device_server() as (state, audio), patch.dict(sys.modules, modules()):
            card = HikvisionSpeakerPlugin(types.SimpleNamespace(core=core),
                                          {"enabled": True}, audio)
            a, b = Chunk(), Chunk()
            a.data, b.data = b"\xe8\x03" * 320, b"\xb8\x0b" * 320
            try:
                self.assertEqual("ready", card.dispatch("start", {"input_topic": "/tts/a"})["state"])
                callbacks[0](a)
                until(lambda: state.tx and pcm_to_ulaw(a.data) in state.tx[0])
                self.assertEqual("ready", card.dispatch("start", {"input_topic": "/tts/b"})["state"])
                until(lambda: len(state.tx) == 2 and len(state.tx[1]) >= 2)
                callbacks[0](a)
                callbacks[1](b)
                until(lambda: pcm_to_ulaw(b.data) in state.tx[1])
                self.assertNotIn(pcm_to_ulaw(a.data), state.tx[1])
                self.assertEqual("idle", card.dispatch("stop", {})["state"])
                callbacks[1](b)
                self.assertFalse(audio.info("tx")["session_open"])
                self.assertEqual(0, audio.info("tx")["buffer_frames"])
            finally:
                card.stop()

    def test_pcm_queue_and_stop(self):
        nodes=Mock()
        p=Mock()
        p.stdin=io.BytesIO();p.stdout=None;p.poll.return_value=None
        card=SpeakerPlugin(nodes,{"enabled":True,"device":"default"})
        with patch.dict(sys.modules,modules()),patch("speaker.subprocess.Popen",return_value=p) as spawn:
            self.assertEqual("ready",card.dispatch("start",{"input_topic":"/test/pcm"})["state"])
            callback=nodes.core.create_subscription.call_args.args[2]
            good=Chunk();good.data=b"\x02\x00"*320
            bad=Chunk();bad.data=b"\x01"
            callback(bad);callback(good)
            self.assertTrue(wait_for(lambda:card.frames==1))
            self.assertEqual(good.data,p.stdin.getvalue())
            self.assertEqual(1,card.dropped)
            self.assertEqual("ready",card.dispatch("start",{"input_topic":"/test/pcm"})["state"])
            self.assertEqual("idle",card.dispatch("stop",{})["state"])
            nodes.core.destroy_subscription.assert_called_once()
            spawn.assert_called_once()
            p.terminate.assert_called()

if __name__=="__main__": unittest.main()
