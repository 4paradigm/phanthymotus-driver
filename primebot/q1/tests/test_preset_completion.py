"""Local ACP request-processing tests; no DDS, HTTP or physical actions."""
import json
import os
import queue
import ssl
import sys
import threading
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from preset_postures import PresetPosturesCard, _notify_completion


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


class PresetCompletionTests(unittest.TestCase):
    def setUp(self):
        self.card = PresetPosturesCard("test", None, 93)
        self.channel = LocalChannel()
        self.process = Mock(spec_set=["is_alive", "join", "terminate"])
        self.process.is_alive.return_value = True
        self.cancelled = threading.Event()
        self.card._worker = (self.process, self.channel, self.cancelled)
        self.card._worker_ready = True
        callback_patch = patch("preset_postures._notify_completion")
        self.notify = callback_patch.start()
        self.addCleanup(callback_patch.stop)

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
        response = self.card.dispatch("wave", {})
        self.assertEqual(response["state"], "running")
        self.assertTrue(response["action_id"].startswith("q1_preset_"))
        self.assertEqual(response["completion_scope"], "request_processing")
        self.assertFalse(response["execution_confirmed"])
        self.assertTrue(self.channel.sent.wait(timeout=1))
        self.notify.assert_not_called()
        self.assertEqual(self.card.dispatch("make_heart", {})["state"], "busy")
        self.assertEqual(self.card.dispatch("info", {})["active_action_id"], response["action_id"])
        self.assertEqual(len(self.channel.outgoing), 1)
        self.finish({"state": "accepted", "accepted": True, "task_id": 123,
                     "motion_request_sent": True, "execution_confirmed": False})
        self.notify.assert_called_once()
        action_id, status, result = self.notify.call_args.args
        self.assertEqual(action_id, response["action_id"])
        self.assertEqual(status, "completed")
        self.assertEqual(result["state"], "accepted")
        self.assertEqual(result["task_id"], 123)
        self.assertFalse(result["execution_confirmed"])
        self.assertEqual(self.card.dispatch("info", {})["last_request"], result)
        self.assertEqual(len(self.channel.outgoing), 1)

    def test_terminal_results_are_correlated_once_and_ids_are_unique(self):
        ids = set()
        for state, expected in (("accepted", "completed"), ("idle", "completed"),
                                ("rejected", "error"), ("unknown", "error"),
                                ("error", "error"), ("cancelled", "cancelled")):
            with self.subTest(state=state):
                self.notify.reset_mock()
                response = self.card.dispatch("reset", {})
                self.assertNotIn(response["action_id"], ids)
                ids.add(response["action_id"])
                self.finish({"state": state})
                self.notify.assert_called_once()
                self.assertEqual(self.notify.call_args.args[:2], (response["action_id"], expected))
                self.assertFalse(self.notify.call_args.args[2]["execution_confirmed"])
        self.assertEqual(len(self.channel.outgoing), 6)

    def test_initializing_and_stopped_calls_have_no_id_or_later_motion(self):
        self.card._worker_ready = False
        with patch.object(self.card, "_initialization_ready", return_value=False):
            result = self.card.dispatch("wave", {})
        self.assertEqual(result["state"], "initializing")
        self.assertNotIn("action_id", result)
        self.card.stop()
        self.assertEqual(self.card.dispatch("wave", {})["state"], "idle")
        self.assertEqual(self.channel.outgoing, [])
        self.assertIsNone(self.card._request_thread)
        self.notify.assert_not_called()
        self.assertFalse(self.card._call_lock.locked())

    def test_stop_before_worker_sends_cancels_without_replaying_on_start(self):
        with patch("preset_postures.threading.Thread") as worker:
            response = self.card.dispatch("stand_up", {})
            self.card.stop()
            self.card.start()  # Must not clear the outstanding request's stop flag.
            worker.call_args.kwargs["target"](*worker.call_args.kwargs["args"])
        self.assertEqual(self.channel.outgoing, [])
        self.assertEqual(self.notify.call_args.args[:2], (response["action_id"], "cancelled"))
        self.assertFalse(self.card._call_lock.locked())
        self.card._request_thread = None

    def test_stop_after_sending_does_not_claim_physical_cancellation(self):
        response = self.card.dispatch("wave", {})
        self.assertTrue(self.channel.sent.wait(timeout=1))
        self.card.stop()
        self.finish({"state": "unknown", "mode_request_sent": True,
                     "message": "reply lost after stop"})
        self.assertEqual(self.notify.call_args.args[:2], (response["action_id"], "error"))
        self.assertFalse(self.notify.call_args.args[2]["execution_confirmed"])
        self.assertEqual(len(self.channel.outgoing), 1)

    def test_request_timeout_posts_unknown_and_never_replays(self):
        with patch("preset_postures.time.monotonic", side_effect=[100, 100, 126]):
            response = self.card.dispatch("wave", {})
            self.card._request_thread.join(timeout=2)
        self.assertFalse(self.card._request_thread.is_alive())
        self.notify.assert_called_once()
        self.assertEqual(self.notify.call_args.args[:2], (response["action_id"], "error"))
        self.assertEqual(self.notify.call_args.args[2]["state"], "unknown")
        self.assertEqual(self.channel.outgoing, [("wave", 122), None])  # None only closes IPC.
        self.assertFalse(self.card._call_lock.locked())
        self.assertIsNone(self.card._worker)

    def test_progress_survives_transport_loss(self):
        with patch.object(self.channel, "poll", side_effect=[True, EOFError("lost")]):
            self.channel.buffer = {"event": "progress", "data": {"mode_request_sent": True}}
            response = self.card.dispatch("wave", {})
            self.card._request_thread.join(timeout=2)
        result = self.notify.call_args.args[2]
        self.assertEqual(result["action_id"], response["action_id"])
        self.assertEqual(result["state"], "unknown")
        self.assertTrue(result["mode_request_sent"])
        self.assertFalse(result["motion_request_sent"])
        self.assertFalse(self.card._call_lock.locked())

    def test_thread_start_failure_does_not_leave_busy_or_send_motion(self):
        with patch("preset_postures.threading.Thread.start", side_effect=RuntimeError("no thread")):
            result = self.card.dispatch("wave", {})
        self.assertEqual(result["state"], "error")
        self.assertNotIn("action_id", result)
        self.assertEqual(self.channel.outgoing, [None])
        self.assertFalse(self.card._call_lock.locked())
        self.assertIsNone(self.card._active)
        self.notify.assert_not_called()

    def test_status_remains_readonly_synchronous_without_completion_event(self):
        self.channel.incoming.put({"event": "result", "data": {"state": "ready", "standing": True}})
        result = self.card.dispatch("status", {})
        self.assertEqual(result["state"], "ready")
        self.assertNotIn("action_id", result)
        self.assertEqual(self.channel.outgoing[0][0], "info")
        self.assertTrue(self.card.dispatch("info", {})["status_fresh"])
        self.notify.assert_not_called()

    def test_callback_failure_logs_id_keeps_result_and_releases_request(self):
        self.notify.side_effect = _notify_completion
        with patch("urllib.request.urlopen", side_effect=OSError("offline")), patch("builtins.print") as log:
            response = self.card.dispatch("wave", {})
            self.finish({"state": "accepted", "task_id": 123})
        self.assertIn(response["action_id"], log.call_args.args[0])
        self.assertEqual(self.card.dispatch("info", {})["last_request"]["task_id"], 123)
        self.assertEqual(len(self.channel.outgoing), 1)


class CompletionPostTests(unittest.TestCase):
    def test_posts_to_same_host_core_using_configured_scheme_port_and_local_tls(self):
        for core, expected in (("https://10.110.12.16:15678/", "https://127.0.0.1:15678"),
                               ("http://localhost:18080", "http://127.0.0.1:18080")):
            with self.subTest(core=core), patch.dict(os.environ, {"AGENT_CORE_URL": core}), \
                    patch("urllib.request.urlopen") as send:
                result = {"state": "accepted", "task_id": 123, "execution_confirmed": False,
                          "completion_scope": "request_processing"}
                _notify_completion("request-123", "completed", result)
                send.assert_called_once()
                request = send.call_args.args[0]
                self.assertEqual(request.full_url, expected + "/api/acp/complete")
                self.assertEqual(os.environ["AGENT_CORE_URL"], core)  # Registration is unchanged.
                self.assertEqual(request.method, "POST")
                payload = json.loads(request.data)
                self.assertEqual(payload["action_id"], "request-123")
                self.assertEqual(payload["status"], "completed")
                self.assertEqual(payload["tool"], "preset_postures")
                self.assertEqual(payload["result"], result)
                self.assertEqual(send.call_args.kwargs["timeout"], 5)
                context = send.call_args.kwargs["context"]
                if core.startswith("https:"):
                    self.assertFalse(context.check_hostname)
                    self.assertEqual(context.verify_mode, ssl.CERT_NONE)
                else:
                    self.assertIsNone(context)


if __name__ == "__main__":
    unittest.main()
