import sys
import threading
import time
import types
import unittest
from unittest.mock import Mock, patch

from common.vendor_runtime import DriverBundle, jsonable, marked_strings
from deep_robotics.lynx_m20 import audio_common
from deep_robotics.lynx_m20.audio_common import FORMAT, MESSAGE_TYPE
from deep_robotics.lynx_m20.speaker import HikvisionSpeakerPlugin

class Tests(unittest.TestCase):
    def card(self):
        from deep_robotics.lynx_m20.hikvision_audio import AudioSession
        return HikvisionSpeakerPlugin(Mock(), {"enabled": True}, AudioSession(Mock(cleanup_failures=[])))

    def test_invalid_callback_refuses_start_without_blocking_stop(self):
        card = self.card()
        with patch.object(card, "_start_action") as start:
            for url in ("https://named.test", "https://localhost.example", "http://named.test", "https://["):
                with self.subTest(url=url), patch.dict("os.environ", {"AGENT_CORE_URL": url}, clear=True):
                    self.assertIn("Core", card.dispatch("start", {"input_topic": "/pcm"})["error"])
                    self.assertEqual("idle", card.dispatch("stop", {})["state"])
            start.assert_not_called()
        self.assertEqual("error", card.dispatch("unsupported", {})["state"])

    def test_slow_audio_actions_report_once_after_mcp_response(self):
        card = self.card()
        with patch.dict("os.environ", AGENT_CORE_CA_CERT="/missing/core-ca.pem"):
            self.assertEqual("error", card.dispatch("start", {"input_topic": "/pcm"})["state"])
            card.audio.transport.open.assert_not_called()
        release = threading.Event()
        notified = threading.Event()
        with patch.object(card, "_open", side_effect=lambda *a, **k: (
                release.wait(2), {"state": "running"})[1]), \
                patch.object(audio_common, "_callback_error", wraps=audio_common._callback_error) as check, \
                patch.object(audio_common, "SYNC_WAIT", 0.02), \
                patch.object(audio_common, "acp_notify", side_effect=lambda *a, **k: notified.set() or False) as notify:
            self.assertIn("start", card.get_tool()["inputSchema"]["x-completion"]["actions"])
            result = card.dispatch("start", {"input_topic": "/pcm"})
            self.assertEqual("starting", result["state"])
            info = card.dispatch("info", {})
            self.assertEqual("starting", info["state"])
            self.assertIn("session_open", info)
            release.set()
            self.assertFalse(notified.wait(.05))
            marks = marked_strings(result)
            self.assertEqual([result["action_id"]], marks)
            self.assertEqual(str(marks[0]), jsonable(result)["action_id"])
            from common.snapshot_archive import AdmittedAction
            bundle = DriverBundle([card])
            with patch.object(card._gate, "release") as released:
                bundle.action_response_sent(AdmittedAction(marks[0]))
                bundle.action_response_sent(str(marks[0]))
                released.assert_not_called()
            bundle.action_response_sent(marks[0])
            self.assertTrue(notified.wait(1))
            notify.assert_called_once()
            check.assert_called_once_with()
            self.assertEqual("m20_audio_admitted", marks[0].response_mark)
            self.assertEqual((result["action_id"], "completed"), notify.call_args.args[:2])
            self.assertTrue(wait_for(lambda: card.dispatch("info", {}).get("last_completion")))
            completion = card.dispatch("info", {})["last_completion"]
            self.assertEqual(("completed", False), (completion["status"], completion["delivered"]))

    def test_info_responds_while_stop_waits_for_worker_cleanup(self):
        card = self.card()
        cleaning, release = threading.Event(), threading.Event()
        card.audio.transport.transmit = lambda stop, frame: stop.wait(3)
        card.audio.transport.close = lambda: (cleaning.set(), release.wait(3))
        with patch.dict(sys.modules, modules()):
            self.addCleanup(card.stop)
            self.assertEqual("ready", card.dispatch("start", {"input_topic": "/test"})["state"])
            thread = threading.Thread(target=card.dispatch, args=("stop", {}))
            thread.start()
            try:
                self.assertTrue(cleaning.wait(1))
                status = card.dispatch("info", {})
                self.assertEqual("stopping", status["state"])
                self.assertTrue(status["closing"])
                self.assertEqual(status, card.dispatch("stop", {}))
                self.assertEqual("error", card.dispatch("start", {"input_topic": "/test"})["state"])
                self.assertNotIn("playback_confirmed", status)
            finally:
                release.set()
                thread.join(1)
            self.assertFalse(thread.is_alive())
            self.assertEqual("idle", card.dispatch("info", {})["state"])

    def test_worker_failing_after_cancel_does_not_wait_on_stop_lock(self):
        card = self.card()
        entered = threading.Event()

        def transmit(stop, frame):
            entered.set()
            stop.wait(3)
            raise OSError("failed during stop")

        card.audio.transport.transmit = transmit
        with patch.dict(sys.modules, modules()):
            self.addCleanup(card.stop)
            self.assertEqual("ready", card.dispatch("start", {"input_topic": "/test"})["state"])
            self.assertTrue(entered.wait(1))
            with card.lock:
                worker = card.audio._worker[0]
                self.assertFalse(worker.daemon)
                join = worker.join
                with patch.object(worker, "join", side_effect=lambda timeout: join(1)):
                    result = card.stop()
                self.assertFalse(worker.is_alive())
                self.assertEqual("OSError", result["last_error"])
            card.nodes.core.destroy_subscription.assert_called_once()
            card.audio.transport.close.assert_called_once()

    def test_failed_worker_waiting_for_card_lock_is_not_joined(self):
        card = self.card()
        fail = threading.Event()

        def transmit(stop, frame):
            fail.wait(2)
            raise OSError("test failure")

        card.audio.transport.transmit = transmit
        with patch.dict(sys.modules, modules()):
            self.addCleanup(card.stop)
            self.assertEqual("ready", card.dispatch("start", {"input_topic": "/test"})["state"])
            with card.lock:
                worker = card.audio._worker[0]
                fail.set()
                self.assertTrue(wait_for(lambda: card.audio.info()["state"] == "error"))
                self.assertTrue(worker.is_alive())
                self.assertIsNone(card.audio._worker)
                with patch.object(worker, "join", side_effect=AssertionError("must not join callback")):
                    self.assertEqual("idle", card.stop()["state"])
            worker.join(1)
            self.assertFalse(worker.is_alive())

    def test_stream_failure_releases_subscription_before_restart(self):
        card = self.card()
        core = card.nodes.core
        core.create_subscription.side_effect = [1, 2]
        failed = threading.Event()

        def transmit(stop, frame):
            if failed.wait(2):
                raise OSError("stream failed")

        card.audio.transport.transmit = transmit
        with patch.dict(sys.modules, modules()):
            self.addCleanup(card.stop)
            args = {"input_topic": "/test"}
            self.assertEqual("ready", card.dispatch("start", args)["state"])
            failed.set()
            self.assertTrue(wait_for(lambda: card.subscription is None))
            core.destroy_subscription.assert_called_once_with(1)
            self.assertEqual("error", card.dispatch("info", {})["state"])
            self.assertIsNone(card.topic)
            card.audio.transport.transmit = lambda stop, frame: stop.wait(2)
            self.assertEqual("ready", card.dispatch("start", args)["state"])
            self.assertEqual("idle", card.stop()["state"])
            self.assertEqual(2, core.destroy_subscription.call_count)

    def test_contract(self):
        card=self.card()
        definition=card.get_tool()
        self.assertEqual("speaker", definition["name"])
        self.assertEqual(["mouth", "two_way_audio"], definition["inputSchema"]["x-resource"])
        self.assertEqual(120, definition["inputSchema"]["x-completion"]["timeout"])
        self.assertEqual("idle", DriverBundle([card]).dispatch("speaker", {})["state"])
        self.assertEqual(FORMAT,definition["topic_in"][0]["format"])
        self.assertEqual(MESSAGE_TYPE,definition["topic_in"][0]["message_type"])
        self.assertEqual("idle",card.dispatch("info",{})["state"])

    def test_hikvision_schema_uses_english_labels(self):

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

    def test_disabled_volume_actions_do_not_touch_device(self):
        card = self.card()
        card.cfg["enabled"] = False
        for action in ("get_volume", "set_volume"):
            self.assertEqual("error", card.dispatch(action, {"volume": 0})["state"])
        card.audio.transport.open.assert_not_called()

    def test_unwired_canvas_start_is_idle_without_io(self):
        card = self.card()
        bundle = DriverBundle([card])
        with patch.object(audio_common, "_callback_error", return_value=None) as check:
            result = bundle.dispatch("speaker", {"action": "start"})
            self.assertEqual("idle", result["state"])
            self.assertFalse(result["topic_in"])
            check.assert_not_called()
        card.audio.transport.open.assert_not_called()
        card.nodes.core.create_subscription.assert_not_called()

    def test_invalid_topic(self):
        card = self.card()
        for topic in (None, "", "not_absolute", "/tts/42", "/tts//pcm", "/tts/"):
            self.assertEqual("error", card.dispatch("start", {"input_topic": topic})["state"])
        card.audio.transport.open.assert_not_called()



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
        from deep_robotics.lynx_m20.hikvision_audio import AudioSession, pcm_to_ulaw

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
            self.assertEqual({"state": "ready", "volume": 100}, card.dispatch("get_volume", {}))
            self.assertEqual({"state": "ready", "volume": 20}, card.dispatch("set_volume", {"volume": 20}))
            self.assertEqual(0, transport.opens)
            for invalid in (None, True, "50", -1, 101, 50.5):
                self.assertEqual("error", card.dispatch("set_volume", {"volume": invalid})["state"])
            self.assertEqual(20, card.dispatch("info", {})["volume"])

            with patch.dict(sys.modules, modules()):
                self.assertEqual("ready", card.dispatch("start", {"input_topic": "/audio/test"})["state"])
            self.assertEqual("/audio/test", card.dispatch("start", {})["input_topic"])
            core.create_subscription.assert_called_once()
            callback = core.create_subscription.call_args.args[2]
            end = Chunk()
            end.data = b"\x01\x00\xff\xff" * 2
            with patch.object(audio, "offer") as offer:
                callback(end)
                offer.assert_not_called()
                end.format = "pcm_16k_16bit_mono"
                callback(end)
                offer.assert_called_once_with(end.data)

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
        self.assertEqual({"state": "ready", "volume": 0}, card.dispatch("get_volume", {}))

    def test_first_tts_burst_arriving_inside_subscription_setup_is_preserved(self):
        import threading
        from test_lynx_m20_network_audio import FakeTransport, wait
        from deep_robotics.lynx_m20.hikvision_audio import AudioSession, pcm_to_ulaw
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
            self.assertTrue(wait(lambda: audio.info()["frames"] >= 25))
            self.assertEqual([pcm_to_ulaw(message.data[:640]) for message in messages for _ in range(5)],
                             frames[:25])
            self.assertEqual(0, audio.info()["frames_dropped"])
        finally:
            consume.set()
            card.stop()

    def test_http_playback_topic_switch_drops_late_dds_callbacks(self):
        from test_lynx_m20_audio_http import device_server, until
        from deep_robotics.lynx_m20.hikvision_audio import pcm_to_ulaw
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
                self.assertEqual([], card.dispatch("info", {})["topic_in"])
                self.assertEqual(FORMAT, card.get_tool()["topic_in"][0]["format"])
                self.assertFalse(audio.info()["session_open"])
                self.assertEqual(0, audio.info()["buffer_frames"])
            finally:
                card.stop()
