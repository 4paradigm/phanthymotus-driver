"""Local request lifecycle tests; RPC acknowledgements never trigger ACP."""
import queue
import sys
import threading
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from preset_postures import PresetPosturesCard


class LocalChannel:
    def __init__(self):
        self.incoming = queue.Queue()
        self.outgoing = []
        self.sent = threading.Event()
        self.buffer = None

    def send(self, request):
        self.outgoing.append(request)
        self.sent.set()

    def poll(self, timeout=0):
        try:
            self.buffer = self.incoming.get(timeout=timeout)
            return True
        except queue.Empty:
            return False

    def recv(self):
        return self.buffer

    def close(self):
        pass


class PresetRequestTests(unittest.TestCase):
    def setUp(self):
        self.card = PresetPosturesCard("test", None, 93)
        self.channel = LocalChannel()
        self.process = Mock(spec_set=["is_alive", "join", "terminate"])
        self.process.is_alive.return_value = True
        self.cancelled = threading.Event()
        self.card._worker = (self.process, self.channel, self.cancelled)
        self.card._worker_ready = True
        http_patch = patch("urllib.request.urlopen")
        self.http = http_patch.start()
        self.addCleanup(http_patch.stop)
        self.addCleanup(self.http.assert_not_called)

    def tearDown(self):
        worker = self.card._request_thread
        if isinstance(worker, threading.Thread) and worker.is_alive():
            self.channel.incoming.put({"event": "result", "data": {"state": "rejected"}})
            worker.join(timeout=2)
            self.assertFalse(worker.is_alive(), "request worker leaked")

    def finish(self, result):
        self.channel.incoming.put({"event": "result", "data": result})
        self.card._request_thread.join(timeout=2)
        self.assertFalse(self.card._request_thread.is_alive())
        self.assertFalse(self.card._call_lock.locked())
        self.assertIsNone(self.card._active)

    def test_returns_id_before_reply_and_rejects_concurrent_requests_without_queue(self):
        response = self.card.dispatch("wave", {"confirm": True})
        self.assertEqual(response["state"], "request_processing")
        self.assertTrue(response["request_id"].startswith("q1_request_"))
        self.assertFalse(response["request_finished"])
        self.assertNotIn("action_id", response)
        self.assertNotIn("x-completion", self.card.get_tool()["inputSchema"])
        self.assertFalse(response["execution_confirmed"])
        self.assertTrue(self.channel.sent.wait(timeout=1))
        self.http.assert_not_called()
        self.assertEqual(self.card.dispatch("make_heart", {"confirm": True})["state"], "busy")
        self.assertEqual(self.card.dispatch("info", {})["active_request_id"], response["request_id"])
        self.assertEqual(len(self.channel.outgoing), 1)
        self.finish({"state": "accepted", "accepted": True, "task_id": 123,
                     "motion_request_sent": True, "execution_confirmed": False})
        result = self.card.dispatch("info", {})["last_request"]
        self.assertEqual(result["request_id"], response["request_id"])
        self.assertTrue(result["request_finished"])
        self.assertNotIn("action_id", result)
        self.assertEqual(result["state"], "accepted")
        self.assertEqual(result["task_id"], 123)
        self.assertFalse(result["execution_confirmed"])
        self.assertEqual(self.card.dispatch("info", {})["last_request"], result)
        self.assertEqual(len(self.channel.outgoing), 1)

    def test_request_outcomes_are_pollable_and_ids_are_unique(self):
        ids = set()
        for state in ("accepted", "idle", "rejected", "unknown", "error", "cancelled"):
            with self.subTest(state=state):
                response = self.card.dispatch("reset", {"confirm": True})
                self.assertNotIn(response["request_id"], ids)
                ids.add(response["request_id"])
                self.finish({"state": state})
                result = self.card.dispatch("info", {})["last_request"]
                self.assertEqual(result["request_id"], response["request_id"])
                self.assertEqual(result["state"], state)
                self.assertTrue(result["request_finished"])
                self.assertFalse(result["execution_confirmed"])
                self.assertNotIn("action_id", result)
        self.assertEqual(len(self.channel.outgoing), 6)

    def test_initializing_and_stopped_calls_have_no_id_or_later_motion(self):
        self.card._worker_ready = False
        with patch.object(self.card, "_initialization_ready", return_value=False):
            result = self.card.dispatch("wave", {"confirm": True})
        self.assertEqual(result["state"], "initializing")
        self.assertNotIn("request_id", result)
        self.card.stop()
        self.assertEqual(self.card.dispatch("wave", {"confirm": True})["state"], "idle")
        self.assertEqual(self.channel.outgoing, [])
        self.assertIsNone(self.card._request_thread)
        self.http.assert_not_called()
        self.assertFalse(self.card._call_lock.locked())

    def test_stop_before_worker_sends_cancels_without_replaying_on_start(self):
        with patch("preset_postures.threading.Thread") as worker:
            response = self.card.dispatch("stand_up", {"confirm": True})
            self.card.stop()
            self.card.start()  # Must not clear the outstanding request's stop flag.
            worker.call_args.kwargs["target"](*worker.call_args.kwargs["args"])
        self.assertEqual(self.channel.outgoing, [])
        result = self.card.dispatch("info", {})["last_request"]
        self.assertEqual(result["request_id"], response["request_id"])
        self.assertEqual(result["state"], "cancelled")
        self.assertFalse(self.card._call_lock.locked())
        self.card._request_thread = None

    def test_stop_after_sending_does_not_claim_physical_cancellation(self):
        response = self.card.dispatch("wave", {"confirm": True})
        self.assertTrue(self.channel.sent.wait(timeout=1))
        self.card.stop()
        self.finish({"state": "unknown", "mode_request_sent": True,
                     "message": "reply lost after stop"})
        result = self.card.dispatch("info", {})["last_request"]
        self.assertEqual(result["request_id"], response["request_id"])
        self.assertEqual(result["state"], "unknown")
        self.assertFalse(result["execution_confirmed"])
        self.assertEqual(len(self.channel.outgoing), 1)

    def test_request_timeout_stores_unknown_and_never_replays(self):
        with patch("preset_postures.time.monotonic", side_effect=[100, 100, 126]):
            response = self.card.dispatch("wave", {"confirm": True})
            self.card._request_thread.join(timeout=2)
        self.assertFalse(self.card._request_thread.is_alive())
        result = self.card.dispatch("info", {})["last_request"]
        self.assertEqual(result["request_id"], response["request_id"])
        self.assertEqual(result["state"], "unknown")
        self.assertEqual(self.channel.outgoing, [("wave", 122), None])  # None only closes IPC.
        self.assertFalse(self.card._call_lock.locked())
        self.assertIsNone(self.card._worker)

    def test_progress_survives_transport_loss(self):
        with patch.object(self.channel, "poll", side_effect=[True, EOFError("lost")]):
            self.channel.buffer = {"event": "progress", "data": {"mode_request_sent": True}}
            response = self.card.dispatch("wave", {"confirm": True})
            self.card._request_thread.join(timeout=2)
        result = self.card.dispatch("info", {})["last_request"]
        self.assertEqual(result["request_id"], response["request_id"])
        self.assertEqual(result["state"], "unknown")
        self.assertTrue(result["mode_request_sent"])
        self.assertFalse(result["motion_request_sent"])
        self.assertFalse(self.card._call_lock.locked())

    def test_thread_start_failure_does_not_leave_busy_or_send_motion(self):
        with patch("preset_postures.threading.Thread.start", side_effect=RuntimeError("no thread")):
            result = self.card.dispatch("wave", {"confirm": True})
        self.assertEqual(result["state"], "error")
        self.assertNotIn("request_id", result)
        self.assertEqual(self.channel.outgoing, [None])
        self.assertFalse(self.card._call_lock.locked())
        self.assertIsNone(self.card._active)
        self.http.assert_not_called()

    def test_status_remains_readonly_synchronous_without_completion_event(self):
        self.channel.incoming.put({"event": "result", "data": {"state": "ready", "standing": True}})
        result = self.card.dispatch("status", {})
        self.assertEqual(result["state"], "ready")
        self.assertNotIn("request_id", result)
        self.assertEqual(self.channel.outgoing[0][0], "info")
        self.assertTrue(self.card.dispatch("info", {})["status_fresh"])
        self.http.assert_not_called()



if __name__ == "__main__":
    unittest.main()
