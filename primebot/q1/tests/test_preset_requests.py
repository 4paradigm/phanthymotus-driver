"""Local tests for SDK request results reported to Core via ACP."""
import queue
import sys
import threading
import time
import unittest
from contextlib import contextmanager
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
        post_patch = patch.object(PresetPosturesCard, "_post_result", return_value=True)
        self.post_result = post_patch.start()
        self.addCleanup(post_patch.stop)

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
        self.assertEqual(response["action_id"], response["request_id"])
        self.assertFalse(response["execution_confirmed"])
        self.assertTrue(self.channel.sent.wait(timeout=1))
        self.post_result.assert_not_called()
        refused = self.card.dispatch("make_heart", {"confirm": True})
        self.assertEqual(refused["state"], "busy")
        self.assertNotIn("action_id", refused)
        self.assertEqual(self.card.dispatch("info", {})["active_request_id"], response["request_id"])
        self.assertEqual(len(self.channel.outgoing), 1)
        self.finish({"state": "accepted", "accepted": True, "task_id": 123,
                     "motion_request_sent": True, "execution_confirmed": False})
        result = self.card.dispatch("info", {})["last_request"]
        self.assertEqual(result["request_id"], response["request_id"])
        self.assertTrue(result["request_finished"])
        self.assertEqual(result["action_id"], response["action_id"])
        self.assertEqual(result["state"], "accepted")
        self.assertEqual(result["task_id"], 123)
        self.assertFalse(result["execution_confirmed"])
        self.assertEqual(self.card.dispatch("info", {})["last_request"], result)
        self.post_result.assert_called_once_with(response["action_id"], "completed", result)
        self.assertEqual(len(self.channel.outgoing), 1)

    def test_every_request_outcome_is_reported_with_its_original_id_and_remains_pollable(self):
        ids = set()
        outcomes = {"accepted": "completed", "idle": "completed", "rejected": "error",
                    "unknown": "error", "error": "error", "cancelled": "cancelled"}
        for state, status in outcomes.items():
            with self.subTest(state=state):
                response = self.card.dispatch("reset", {"confirm": True})
                self.assertNotIn(response["request_id"], ids)
                ids.add(response["request_id"])
                self.finish({"state": state, "message": "SDK reply", "execution_confirmed": True})
                result = self.card.dispatch("info", {})["last_request"]
                self.assertEqual(result["request_id"], response["request_id"])
                self.assertEqual(result["state"], state)
                self.assertEqual(result["message"], "SDK reply")
                self.assertTrue(result["request_finished"])
                self.assertFalse(result["execution_confirmed"])
                self.assertEqual(response["action_id"], result["request_id"])
                self.post_result.assert_called_once_with(response["action_id"], status, result)
                self.post_result.reset_mock()
        self.assertEqual(len(self.channel.outgoing), 6)

    def test_initializing_and_stopped_calls_have_no_id_or_later_motion(self):
        self.card._worker_ready = False
        with patch.object(self.card, "_initialization_ready", return_value=False):
            result = self.card.dispatch("wave", {"confirm": True})
        self.assertEqual(result["state"], "initializing")
        self.assertNotIn("request_id", result)
        self.assertNotIn("action_id", result)
        self.card.stop()
        stopped = self.card.dispatch("wave", {"confirm": True})
        self.assertEqual(stopped["state"], "idle")
        self.assertNotIn("action_id", stopped)
        self.assertEqual(self.channel.outgoing, [])
        self.assertIsNone(self.card._request_thread)
        self.post_result.assert_not_called()
        self.assertFalse(self.card._call_lock.locked())

    def test_receipt_is_cached_and_worker_slot_is_free_when_core_is_notified(self):
        observed = []

        def receive_notification(action_id, status, result):
            info = self.card.dispatch("info", {})
            observed.append((info["last_request"], info["active_request_id"], self.card._call_lock.locked()))
            return True

        self.post_result.side_effect = receive_notification
        self.card.dispatch("wave", {"confirm": True})
        self.finish({"state": "accepted", "task_id": 42})
        result = self.card.dispatch("info", {})["last_request"]
        self.assertEqual(observed, [(result, None, False)])

    def test_immediate_sdk_rejection_returns_directly_without_registering_an_acp_wait(self):
        self.channel.incoming.put({"event": "result", "data": {
            "state": "rejected", "accepted": False, "response": {"code": 1, "state": 400},
        }})
        reply = self.card.dispatch("wave", {"confirm": True})
        self.assertEqual(reply["state"], "rejected")
        self.assertTrue(reply["request_finished"])
        self.assertFalse(reply["execution_confirmed"])
        self.assertNotIn("action_id", reply)
        self.assertEqual(reply["response"], {"code": 1, "state": 400})
        self.assertEqual(self.card.dispatch("info", {})["last_request"]["request_id"], reply["request_id"])
        self.post_result.assert_not_called()

    def test_unsuccessful_acp_delivery_preserves_the_receipt_without_resending_motion(self):
        self.post_result.return_value = False
        dispatch = self.card.dispatch("wave", {"confirm": True})
        self.finish({"state": "accepted", "task_id": 73})
        receipt = self.card.dispatch("info", {})["last_request"]
        self.assertEqual(receipt["request_id"], dispatch["action_id"])
        self.assertEqual(receipt["state"], "accepted")
        self.assertEqual(receipt["task_id"], 73)
        self.assertFalse(receipt["execution_confirmed"])
        self.assertEqual(receipt["acp_delivery"], "unconfirmed")
        self.assertEqual(len(self.channel.outgoing), 1)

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
        self.post_result.assert_called_once_with(response["action_id"], "cancelled", result)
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
        self.post_result.assert_called_once_with(response["action_id"], "error", result)
        self.assertEqual(len(self.channel.outgoing), 1)

    def test_request_timeout_stores_unknown_and_never_replays(self):
        release = threading.Event()
        clock = [100]

        def wait_for_timeout(_):
            if not release.wait(timeout=2):
                raise AssertionError("initial dispatch did not return")
            clock[0] = 126
            return False

        with patch("preset_postures.time.monotonic", side_effect=lambda: clock[0]), \
                patch.object(self.channel, "poll", side_effect=wait_for_timeout):
            response = self.card.dispatch("wave", {"confirm": True})
            release.set()
            self.card._request_thread.join(timeout=2)
        self.assertFalse(self.card._request_thread.is_alive())
        result = self.card.dispatch("info", {})["last_request"]
        self.assertEqual(result["request_id"], response["request_id"])
        self.assertEqual(result["state"], "unknown")
        self.post_result.assert_called_once_with(response["action_id"], "error", result)
        self.assertEqual(self.channel.outgoing, [("wave", 122), None])  # None only closes IPC.
        self.assertFalse(self.card._call_lock.locked())
        self.assertIsNone(self.card._worker)

    def test_progress_survives_transport_loss(self):
        recv = self.channel.recv

        def receive_until_disconnected():
            event = recv()
            if event is None:
                raise EOFError("lost")
            return event

        with patch.object(self.channel, "recv", side_effect=receive_until_disconnected):
            response = self.card.dispatch("wave", {"confirm": True})
            self.channel.incoming.put({"event": "progress", "data": {"mode_request_sent": True}})
            self.channel.incoming.put(None)
            self.card._request_thread.join(timeout=2)
        result = self.card.dispatch("info", {})["last_request"]
        self.assertEqual(result["request_id"], response["request_id"])
        self.assertEqual(result["state"], "unknown")
        self.assertTrue(result["mode_request_sent"])
        self.assertFalse(result["motion_request_sent"])
        self.post_result.assert_called_once_with(response["action_id"], "error", result)
        self.assertFalse(self.card._call_lock.locked())

    def test_thread_start_failure_does_not_leave_busy_or_send_motion(self):
        with patch("preset_postures.threading.Thread.start", side_effect=RuntimeError("no thread")):
            result = self.card.dispatch("wave", {"confirm": True})
        self.assertEqual(result["state"], "error")
        self.assertNotIn("request_id", result)
        self.assertEqual(self.channel.outgoing, [None])
        self.assertFalse(self.card._call_lock.locked())
        self.assertIsNone(self.card._active)
        self.assertNotIn("action_id", result)
        self.post_result.assert_not_called()

    def test_status_remains_readonly_synchronous_without_completion_event(self):
        self.channel.incoming.put({"event": "result", "data": {"state": "ready", "standing": True}})
        result = self.card.dispatch("status", {})
        self.assertEqual(result["state"], "ready")
        self.assertNotIn("request_id", result)
        self.assertNotIn("action_id", result)
        self.assertEqual(self.channel.outgoing[0][0], "info")
        self.assertLessEqual(self.channel.outgoing[0][1] - time.monotonic(), 3)
        self.assertTrue(self.card.dispatch("info", {})["status_fresh"])
        self.post_result.assert_not_called()

    @contextmanager
    def hold_status_worker(self):
        release = threading.Event()
        try:
            yield release
        finally:
            release.set()
            self.assertTrue(self.card._call_lock.acquire(timeout=2), "status worker did not release IPC")
            self.card._call_lock.release()

    @patch("preset_postures.STATUS_TIMEOUT_S", 0.15)
    def test_status_budget_includes_initializing_the_worker(self):
        finished = threading.Event()

        def slow_connection():
            release.wait(timeout=1)
            finished.set()
            return self.process, self.channel, self.cancelled

        with patch.object(self.card, "_connection", side_effect=slow_connection), \
                patch.object(self.card, "_initialization_ready", return_value=False), \
                self.hold_status_worker() as release:
            reply = self.card.dispatch("status", {})
            self.assertEqual(reply["state"], "unavailable")
            self.assertNotIn("action_id", reply)
            self.assertFalse(finished.is_set(), "status waited for connection startup")
            self.assertEqual(self.card.dispatch("wave", {"confirm": True})["state"], "busy")
        self.assertEqual(self.channel.outgoing, [])
        self.post_result.assert_not_called()

    @patch("preset_postures.STATUS_TIMEOUT_S", 0.15)
    def test_late_status_reply_never_becomes_a_fresh_snapshot_or_motion_receipt(self):
        late_result = {"event": "result", "data": {"state": "ready", "standing": True}}
        self.channel.incoming.put(late_result)

        def delayed_recv():
            release.wait(timeout=1)
            return late_result

        with patch.object(self.channel, "recv", side_effect=delayed_recv), self.hold_status_worker() as release:
            reply = self.card.dispatch("status", {})
            self.assertEqual(reply["state"], "unavailable")
            self.assertNotIn("action_id", reply)
            self.assertEqual(self.card.dispatch("wave", {"confirm": True})["state"], "busy")
        info = self.card.dispatch("info", {})
        self.assertFalse(info["status_fresh"])
        self.assertIsNone(info["last_request"])
        self.assertEqual([request[0] for request in self.channel.outgoing if request], ["info"])
        self.post_result.assert_not_called()

    @patch("preset_postures.STATUS_TIMEOUT_S", 0.15)
    def test_status_returns_before_failed_worker_cleanup_finishes(self):
        self.channel.incoming.put(None)
        with patch.object(self.channel, "recv", side_effect=EOFError("worker disconnected")), \
                patch.object(self.process, "join", side_effect=lambda timeout: release.wait(timeout=1)), \
                self.hold_status_worker() as release:
            reply = self.card.dispatch("status", {})
            self.assertEqual(reply["state"], "unavailable")
            self.assertNotIn("action_id", reply)
            self.assertEqual(self.card.dispatch("status", {})["state"], "busy")
        self.assertIsNone(self.card._worker)
        self.post_result.assert_not_called()


if __name__ == "__main__":
    unittest.main()
