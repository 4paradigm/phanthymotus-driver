import multiprocessing.sharedctypes
import sys
import threading
import time
import types
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

from common.vendor_runtime import DriverBundle, jsonable, marked_strings
from deep_robotics.lynx_m20 import audio_common
from deep_robotics.lynx_m20.audio_common import FORMAT, MESSAGE_TYPE
from deep_robotics.lynx_m20.microphone import HikvisionMicrophonePlugin, CAPTURE_BYTES

def _hold_publication(generation):
    # Simulate a child exiting mid-publish without releasing the semaphore.
    if not generation.publishing.acquire(timeout=1):
        raise RuntimeError("publish lock unavailable")


class Tests(unittest.TestCase):
    def card(self):
        from deep_robotics.lynx_m20.hikvision_audio import AudioSession
        return HikvisionMicrophonePlugin(Mock(), "test", {"enabled": True}, AudioSession(Mock(cleanup_failures=[])))

    def test_invalid_callback_refuses_start_without_blocking_stop(self):
        card = self.card()
        with patch.object(card, "_start_action") as start:
            for url in ("https://named.test", "https://localhost.example", "http://named.test", "https://["):
                with self.subTest(url=url), patch.dict("os.environ", {"AGENT_CORE_URL": url}, clear=True):
                    self.assertIn("Core", card.dispatch("start", {})["error"])
                    self.assertEqual("idle", card.dispatch("stop", {})["state"])
            start.assert_not_called()
        self.assertEqual("error", card.dispatch("unsupported", {})["state"])

    def test_slow_audio_actions_report_once_after_mcp_response(self):
        card = self.card()
        with patch.dict("os.environ", AGENT_CORE_CA_CERT="/missing/core-ca.pem"):
            self.assertEqual("error", card.dispatch("start", {})["state"])
            card.audio.transport.open.assert_not_called()
        release = threading.Event()
        notified = threading.Event()
        with patch.object(card, "_open", side_effect=lambda *a, **k: (
                release.wait(2), {"state": "running"})[1]), \
                patch.object(audio_common, "_callback_error", wraps=audio_common._callback_error) as check, \
                patch.object(audio_common, "SYNC_WAIT", 0.02), \
                patch.object(audio_common, "acp_notify", side_effect=lambda *a, **k: notified.set() or False) as notify:
            self.assertIn("start", card.get_tool()["inputSchema"]["x-completion"]["actions"])
            result = card.dispatch("start", {})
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

    def test_repeat_stop_and_failed_callback_do_not_prevent_restore(self):
        from test_lynx_m20_audio_http import ORIGINAL, device_server
        card = self.card()
        entered, release = threading.Event(), threading.Event()
        with device_server() as (device, card.audio), patch.dict(sys.modules, modules()):
            card.prepare_core()
            close = card.audio.transport.close

            def delayed_close():
                entered.set()
                release.wait(3)
                close()

            try:
                self.assertEqual("running", card.dispatch("start", {})["state"])
                with patch.object(card.audio.transport, "close", delayed_close), \
                     patch.object(audio_common, "SYNC_WAIT", 0.02), \
                     patch.object(audio_common, "acp_notify", return_value=False) as notify:
                    action = card.dispatch("stop", {})["action_id"]
                    card.response_sent(action)
                    self.assertTrue(entered.wait(1))
                    self.assertEqual("error", card.dispatch("start", {})["state"])
                    self.assertEqual(card.dispatch("info", {}), card.dispatch("stop", {}))
                    release.set()
                    self.assertTrue(wait_for(lambda: card.dispatch("info", {}).get("last_completion")))
                    info = card.dispatch("info", {})
                    self.assertEqual(("idle", False), (info["state"], info["session_open"]))
                    self.assertIs(info["last_completion"]["delivered"], False)
                    self.assertEqual((1, ORIGINAL), (device.closes, device.config))
                    notify.assert_called_once()
            finally:
                release.set()
                card.stop()

    def test_start_waits_for_accepted_chunk_or_closes_on_timeout(self):
        card = self.card()
        def receive(stop, emit):
            for _ in range(3):
                emit(bytes(160))
            stop.wait(2)

        card.audio.transport.receive = receive
        with patch.dict(sys.modules, modules()), patch(
                "deep_robotics.lynx_m20.microphone.FIRST_CHUNK_TIMEOUT", 0.08):
            card.prepare_core()
            self.addCleanup(card.stop)
            def dropped(msg):
                self.assertEqual("starting", card.dispatch("info", {})["state"])
                return False
            card.publisher.publish.side_effect = dropped
            result = card.dispatch("start", {})
            self.assertEqual("error", result["state"])
            self.assertIn("first audio chunk", result["last_error"])
            self.assertFalse(result["session_open"])
            self.assertEqual(0, card.capture_chunks)
            card.audio.transport.close.assert_called_once()

    def test_stop_timeout_detaches_partial_buffer_still_owned_by_worker(self):
        card = self.card()
        pending = card._partial
        pending.extend(bytes(640))
        with patch.object(card.audio, "stop", return_value={"state": "error", "last_error": "worker_stop_timeout"}):
            self.assertEqual("error", card.stop()["state"])
        self.assertEqual(640, len(pending))
        self.assertFalse(card._partial)

    def test_stream_failure_invalidates_publisher_and_partial_chunk(self):
        card = self.card()
        failed = threading.Event()

        def receive(stop, emit):
            for _ in range(3):
                emit(bytes(160))
            if failed.wait(2):
                raise OSError("stream failed")

        card.audio.transport.receive = receive
        with patch.dict(sys.modules, modules()):
            card.prepare_core()
            self.addCleanup(card.stop)
            self.assertEqual("running", card.dispatch("start", {})["state"])
            failed.set()
            self.assertTrue(wait_for(lambda: card.partial_frames_dropped == 1))
            self.assertEqual("error", card.dispatch("info", {})["state"])
            card.publisher.set_active.assert_called_with(False)
            card.publisher.publish.assert_called_once()

    def test_failure_callback_waiting_for_card_lock_cannot_block_stop(self):
        card = self.card()
        fail = threading.Event()

        def receive(stop, emit):
            emit(bytes(160))
            emit(bytes(160))
            fail.wait(2)
            raise OSError("test failure")

        card.audio.transport.receive = receive
        with patch.dict(sys.modules, modules()):
            card.prepare_core()
            self.addCleanup(card.stop)
            self.assertEqual("running", card.dispatch("start", {})["state"])
            with card.lock:
                worker = card.audio._worker[0]
                self.assertFalse(worker.daemon)
                fail.set()
                self.assertTrue(wait_for(lambda: card.audio.info()["state"] == "error"))
                self.assertTrue(worker.is_alive())
                with patch.object(worker, "join", side_effect=AssertionError("callback must not be joined")):
                    self.assertEqual("idle", card.stop()["state"])
            worker.join(1)
            self.assertFalse(worker.is_alive())

    def test_info_uses_one_first_chunk_snapshot(self):
        from unittest.mock import PropertyMock
        card = self.card()
        # The first chunk can arrive between status fields.
        with patch.object(type(card), "capture_chunks", create=True, new_callable=PropertyMock, side_effect=(0, 1)), \
                patch.object(card.audio, "info", return_value={"state": "running", "last_error": None}):
            view = card.dispatch("info", {})
        self.assertEqual(("starting", 0), (view["state"], view["capture_chunks"]))

    def test_contract(self):
        card=self.card()
        definition=card.get_tool()
        self.assertEqual("microphone",definition["name"])
        self.assertEqual(90, definition["inputSchema"]["x-completion"]["timeout"])
        self.assertEqual("two_way_audio", definition["inputSchema"]["x-resource"])
        self.assertEqual("idle", DriverBundle([card]).dispatch("microphone", {})["state"])
        self.assertEqual(FORMAT,definition["topic_out"][0]["format"])
        self.assertEqual(MESSAGE_TYPE,definition["topic_out"][0]["message_type"])
        with patch.object(card, "get_tool", side_effect=AssertionError("status rebuilt tool schema")):
            info = card.dispatch("info", {})
        self.assertEqual("idle", info["state"])
        self.assertEqual(0, info["bridge_queue_dropped"])
        self.assertEqual(definition["topic_out"], info["topic_out"])
        info["topic_out"][0].clear()
        self.assertEqual(definition["topic_out"], card.dispatch("info", {})["topic_out"])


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
        class Audio:
            state = "idle"
            def info(self):
                return {"state": self.state, "last_error": None}
            def start(self, emit, **kwargs):
                self.emit = emit
                emit(bytes(640))
                emit(bytes(640))
                self.state = "running"
                return self.info()
            def request_cleanup_retry(self):
                pass
            def stop(self):
                self.state = "idle"
                return self.info()
        audio = Audio()
        published = []
        core = Mock()
        core.create_publisher.return_value = types.SimpleNamespace(
            publish=published.append, set_active=Mock(), dropped=lambda: 2, expired=lambda: 1, max_wait_ms=lambda: 203)
        card = HikvisionMicrophonePlugin(types.SimpleNamespace(core=core), "test",
                                        {"enabled": True}, audio)
        with patch.dict(sys.modules, modules()):
            card.prepare_core()
            self.assertEqual("running", card.dispatch("start", {})["state"])
            published.clear()
            audio.emit(b"\x01\x00" * 320)
            self.assertEqual([], published)
            card.dispatch("stop", {})
            self.assertEqual(1, card.partial_frames_dropped)
            self.assertEqual("running", card.dispatch("start", {})["state"])
            published.clear()
            with patch("deep_robotics.lynx_m20.microphone.time.monotonic", side_effect=[1, 2, 2.02]):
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
            self.assertEqual(2, card.capture_chunks)
            self.assertGreater(message.header.stamp.sec, 1_000_000_000)
            info = card.dispatch("info", {})
            self.assertEqual((2, 1, 203), (info["bridge_queue_dropped"], info["bridge_queue_expired"],
                                            info["bridge_max_queue_wait_ms"]))
            card.stop()

    def test_ordered_bridge_discards_stopped_generation_and_keeps_new_frames(self):
        import queue
        import tempfile
        from deep_robotics.lynx_m20 import domain_bridge
        from common import logsafe

        class AudioChunk:
            __module__ = "audio_msgs.msg"

        context = multiprocessing.get_context("spawn")
        local = types.SimpleNamespace(Queue=lambda maxsize: queue.Queue(maxsize),
                                      Event=threading.Event, Lock=threading.Lock, Value=context.Value,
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
            publisher = bridge.create_publisher(AudioChunk, "/test/audio", 4, ordered_audio=True)
            publisher.set_active(True)
            publisher.publish(b"old")
            publisher.set_active(False)
            self.assertFalse(publisher.publish(b"while-stopped"))
            publisher.set_active(True)
            with patch.object(domain_bridge, "time", types.SimpleNamespace(monotonic=lambda: time.monotonic() - 1)):
                self.assertTrue(publisher.publish(b"expired"))
            self.assertTrue(publisher.publish(b"new-1"))
            publisher.publish(b"new-2")
            queued_while_busy = []

            def publish(data):
                if data == b"new-1":
                    producer = threading.Thread(target=publisher.publish, args=(b"new-3",))
                    producer.start()
                    producer.join(0.5)
                    queued_while_busy.append(not producer.is_alive())

            node.create_publisher.return_value.publish.side_effect = publish
            stop = Mock()
            stop.is_set.side_effect = [False, False, False, False, True]
            fake = {
                "rclpy": types.SimpleNamespace(init=Mock(), ok=lambda: True, shutdown=Mock()),
                "rclpy.node": types.SimpleNamespace(Node=lambda _: node),
                "rosidl_runtime_py.utilities": types.SimpleNamespace(get_message=lambda _: AudioChunk),
            }
            with patch.dict(sys.modules, fake), patch.object(logsafe, "install"):
                domain_bridge._publish_core(str(profile), 42, bridge._lanes, stop, Mock())
            self.assertEqual([b"new-1", b"new-2"],
                             [call.args[0] for call in node.create_publisher.return_value.publish.call_args_list])
            self.assertEqual([True], queued_while_busy)
            # An expired chunk counts as a drop, a previous capture does not.
            self.assertEqual((1, 1), (publisher.dropped(), publisher.expired()))
            self.assertGreaterEqual(publisher.max_wait_ms(), 900)
            for _ in range(4):
                publisher.publish(b"fill")
            self.assertFalse(publisher.publish(b"full"))
            self.assertGreater(publisher.dropped(), 0)
            publisher.set_active(False)
            publisher.set_active(True)
            self.assertEqual((0, 0, 0), (publisher.dropped(), publisher.expired(), publisher.max_wait_ms()))

    def test_dead_publisher_cannot_block_device_cleanup(self):
        from deep_robotics.lynx_m20.domain_bridge import CoreBridge

        class AudioChunk:
            __module__ = "audio_msgs.msg"

        bridge = CoreBridge(__file__)
        self.addCleanup(bridge.destroy_node)
        with patch.dict(sys.modules, {"rclpy.serialization": Mock()}):
            publisher = bridge.create_publisher(AudioChunk, "/test", 4, ordered_audio=True)
        publisher.set_active(True)
        lane = bridge._lanes[0][4]
        child = multiprocessing.get_context("spawn").Process(target=_hold_publication, args=(lane,))
        child.start()
        child.join(5)
        self.assertEqual(0, child.exitcode)
        card = HikvisionMicrophonePlugin(Mock(), "test", {"enabled": True}, Mock())
        card.publisher = publisher
        card.audio.info.return_value = {"state": "idle", "last_error": None}
        card.audio.stop.return_value = {"state": "idle"}
        results = []
        stopper = threading.Thread(target=lambda: results.append(card.stop()), daemon=True)
        try:
            stopper.start()
            stopper.join(2)
            self.assertFalse(stopper.is_alive())
            self.assertEqual("error", results[0]["state"])
            card.audio.stop.assert_called_once_with()
        finally:
            lane.publishing.release()
            stopper.join(1)
