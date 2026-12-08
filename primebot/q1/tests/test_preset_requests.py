"""Local Q1 request receipts and physical completion, without hardware or a live Core."""
import json
import queue
import sys
import tempfile
import threading
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from preset_postures import PresetPosturesCard
from preset_pending import PendingMotionStore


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


class PendingMotionStoreTests(unittest.TestCase):
    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.directory = Path(directory.name) / "state"
        self.store = PendingMotionStore(self.directory)
        self.record = {"state": "request_processing", "action": "wave", "request_id": "q1_request_9",
                       "action_id": "q1_request_9", "request_finished": False,
                       "execution_confirmed": False}

    def test_restart_keeps_identity_and_never_replays_an_unfinished_request(self):
        self.assertIsNone(self.store.load())
        self.store.save(self.record)
        recovered = PendingMotionStore(self.directory).load()
        self.assertEqual(recovered["state"], "unknown")
        for key in ("action", "request_id", "action_id"):
            self.assertEqual(recovered[key], self.record[key])
        self.assertTrue(recovered["request_finished"])
        self.assertFalse(recovered["execution_confirmed"])
        accepted = dict(self.record, state="accepted", request_finished=True, task_id=17)
        self.store.save(accepted)
        self.assertEqual(PendingMotionStore(self.directory).load(), accepted)
        self.store.clear()
        self.store.clear()
        self.assertIsNone(PendingMotionStore(self.directory).load())

    def test_failed_update_preserves_previous_request_and_corruption_is_an_error(self):
        self.store.save(self.record)
        with patch("preset_pending.os.replace", side_effect=OSError("disk error")):
            with self.assertRaises(OSError):
                self.store.save(dict(self.record, state="accepted", request_finished=True))
        self.assertEqual(self.store.load()["state"], "unknown")
        for invalid in ("{", json.dumps(dict(self.record, action_id="wrong")), "{}"):
            with self.subTest(invalid=invalid):
                self.store.path.write_text(invalid, encoding="utf-8")
                with self.assertRaisesRegex(ValueError, "pending motion record"):
                    self.store.load()


class PresetRequestTests(unittest.TestCase):
    def setUp(self):
        self.card = PresetPosturesCard("test", None, 93)
        self.channel = LocalChannel()
        self.process = Mock(spec_set=["is_alive", "join", "terminate"])
        self.process.is_alive.return_value = True
        self.cancelled = threading.Event()
        self.card._worker = (self.process, self.channel, self.cancelled)
        self.card._worker_ready = True
        self.terminal = Mock(return_value=True)
        self.card._post_terminal = self.terminal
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

    def observe(self, request_id, observed, confirm=True):
        return self.card.dispatch("report_observation", {
            "request_id": request_id, "observed": observed, "confirm": confirm,
        })

    def test_returns_id_before_reply_and_rejects_concurrent_requests_without_queue(self):
        self.card._publish_receipt = Mock()
        response = self.card.dispatch("wave", {"confirm": True})
        self.assertEqual(response["state"], "request_processing")
        self.assertTrue(response["request_id"].startswith("q1_request_"))
        self.assertFalse(response["request_finished"])
        self.assertEqual(response["action_id"], response["request_id"])
        self.assertFalse(response["execution_confirmed"])
        self.assertTrue(self.channel.sent.wait(timeout=1))
        self.terminal.assert_not_called()
        self.observe(response["request_id"], "completed")
        self.terminal.assert_not_called()
        self.assertEqual(self.card.dispatch("make_heart", {"confirm": True})["state"], "busy")
        self.assertEqual(self.card.dispatch("info", {})["active_request_id"], response["request_id"])
        self.assertEqual(len(self.channel.outgoing), 1)
        self.finish({"state": "accepted", "accepted": True, "task_id": 123,
                     "motion_request_sent": True, "execution_confirmed": False})
        result = self.card.dispatch("info", {})["last_request"]
        self.assertEqual(result["request_id"], response["request_id"])
        self.assertTrue(result["request_finished"])
        self.assertEqual(result["state"], "accepted")
        self.assertEqual(result["task_id"], 123)
        self.assertFalse(result["execution_confirmed"])
        self.assertEqual(self.card.dispatch("info", {})["last_request"], result)
        self.assertEqual(self.card.dispatch("info", {})["pending_physical_id"], response["request_id"])
        self.assertNotIn("action_id", self.card.dispatch("make_heart", {"confirm": True}))
        events = [call.args[0] for call in self.card._publish_receipt.call_args_list]
        self.assertEqual([event["state"] for event in events], ["request_processing", "accepted"])
        self.assertTrue(all(event["request_id"] == response["request_id"] for event in events))
        self.assertTrue(all(event["execution_confirmed"] is False for event in events))
        self.terminal.assert_not_called()
        self.assertEqual(len(self.channel.outgoing), 1)

    def test_unsent_request_outcomes_release_without_confirming_a_physical_motion(self):
        ids = set()
        for state in ("idle", "rejected", "cancelled"):
            with self.subTest(state=state):
                response = self.card.dispatch("reset", {"confirm": True})
                self.assertNotIn(response["request_id"], ids)
                ids.add(response["request_id"])
                self.finish({"state": state, "mode_request_sent": False, "motion_request_sent": False})
                result = self.card.dispatch("info", {})["last_request"]
                self.assertEqual(result["request_id"], response["request_id"])
                self.assertEqual(result["state"], state)
                self.assertTrue(result["request_finished"])
                self.assertFalse(result["execution_confirmed"])
                self.assertIsNone(self.card.dispatch("info", {})["pending_physical_id"])
                self.terminal.assert_called_once()
                callback_id, _, payload = self.terminal.call_args.args
                self.assertEqual(callback_id, response["action_id"])
                self.assertIs(payload["execution_confirmed"], False)
                self.terminal.reset_mock()
        self.assertEqual(len(self.channel.outgoing), 3)

    def test_only_matching_confirmed_observation_completes_an_accepted_action(self):
        response = self.card.dispatch("wave", {"confirm": True})
        request_id = response["request_id"]
        self.finish({"state": "accepted", "accepted": True, "motion_request_sent": True,
                     "task_id": 29})
        for wrong_id, observed, confirm in [
            ("old_request", "completed", True), (request_id, "completed", False),
            (request_id, "completed", 1), (request_id, "running", True),
        ]:
            with self.subTest(request_id=wrong_id, observed=observed, confirm=confirm):
                self.observe(wrong_id, observed, confirm)
                info = self.card.dispatch("info", {})
                self.assertEqual(info["pending_physical_id"], request_id)
                self.assertFalse(info["last_request"]["execution_confirmed"])
        self.terminal.assert_not_called()
        self.observe(request_id, "completed")
        info = self.card.dispatch("info", {})
        self.assertIsNone(info["pending_physical_id"])
        self.assertTrue(info["last_request"]["execution_confirmed"])
        self.terminal.assert_called_once()
        self.assertEqual(self.terminal.call_args.args[:2], (request_id, "completed"))
        self.observe(request_id, "completed")
        self.terminal.assert_called_once()
        self.assertEqual(len(self.channel.outgoing), 1)

    def test_rejection_after_mode_change_retains_gate_until_observed_stopped(self):
        response = self.card.dispatch("wave", {"confirm": True})
        request_id = response["request_id"]
        self.finish({"state": "rejected", "accepted": False, "mode_request_sent": True,
                     "motion_request_sent": True, "response": {"code": 1, "state": 400}})
        info = self.card.dispatch("info", {})
        self.assertEqual(info["pending_physical_id"], request_id)
        self.card.stop()
        self.card.start()
        self.assertNotIn("action_id", self.card.dispatch("reset", {"confirm": True}))
        self.assertEqual(len(self.channel.outgoing), 1)
        self.terminal.assert_not_called()
        self.observe(request_id, "stopped")
        info = self.card.dispatch("info", {})
        self.assertIsNone(info["pending_physical_id"])
        self.assertFalse(info["last_request"]["execution_confirmed"])
        self.terminal.assert_called_once()
        self.assertNotEqual(self.terminal.call_args.args[1], "completed")

    def test_firmware_busy_rejection_without_mode_change_displays_not_started(self):
        request = self.card.dispatch("wave", {"confirm": True})
        self.finish({"state": "rejected", "mode_request_sent": False, "motion_request_sent": True,
                     "response": {"code": 1, "state": 400}})
        info = self.card.dispatch("info", {})
        self.assertEqual(info["action_status"]["动作进度"], "未执行")
        self.assertIsNone(info["pending_physical_id"])
        self.assertEqual(self.terminal.call_args.args[:2], (request["action_id"], "error"))

    def test_core_status_stream_distinguishes_acknowledgement_from_observed_completion(self):
        publisher = self.card._receipt_publisher = Mock()
        with patch.dict(sys.modules, {"std_msgs.msg": SimpleNamespace(String=SimpleNamespace)}):
            response = self.card.dispatch("wave", {"confirm": True})
            self.finish({"state": "accepted", "accepted": True, "motion_request_sent": True,
                         "task_id": 42, "response": {"code": 0, "state": 400, "reason": ""}})
            self.observe(response["request_id"], "completed")

        frames = [json.loads(call.args[0].data)["动作状态"][0]
                  for call in publisher.publish.call_args_list]
        self.assertEqual(len(frames), 3)
        self.assertEqual(frames[0]["请求状态"], "处理中")
        self.assertEqual(frames[1]["请求状态"], "已受理")
        self.assertEqual(frames[1]["动作进度"], "待确认")
        self.assertEqual(frames[1]["task_id"], "42")
        self.assertEqual(frames[2]["动作进度"], "已完成（现场确认）")
        self.assertTrue(all(row["request_id"] == response["request_id"] for row in frames))
        self.assertEqual(frames[2], self.card.dispatch("info", {})["action_status"])
        self.assertEqual(len(self.channel.outgoing), 1)

    def test_receipt_publish_failure_preserves_cached_result_and_motion_gate(self):
        publisher = self.card._receipt_publisher = Mock()
        publisher.publish.side_effect = RuntimeError("DDS unavailable")
        with patch.dict(sys.modules, {"std_msgs.msg": SimpleNamespace(String=SimpleNamespace)}):
            request = self.card.dispatch("make_heart", {"confirm": True})
            self.finish({"state": "accepted", "accepted": True, "motion_request_sent": True})
        info = self.card.dispatch("info", {})
        self.assertEqual(info["last_request"]["state"], "accepted")
        self.assertEqual(info["action_status"]["请求状态"], "已受理")
        self.assertEqual(info["pending_physical_id"], request["request_id"])
        self.assertFalse(info["last_request"]["execution_confirmed"])
        self.terminal.assert_not_called()
        self.assertEqual(len(self.channel.outgoing), 1)

    def test_pending_request_survives_until_correlated_operator_release(self):
        with tempfile.TemporaryDirectory() as directory:
            self.card._store = PendingMotionStore(directory)
            request = self.card.dispatch("wave", {"confirm": True})
            self.assertTrue(self.channel.sent.wait(timeout=1))
            record = PendingMotionStore(directory).load()
            self.assertEqual(record["request_id"], request["request_id"])
            self.assertEqual(record["state"], "unknown")
            self.finish({"state": "accepted", "motion_request_sent": True, "task_id": 44})
            self.assertEqual(PendingMotionStore(directory).load()["task_id"], 44)
            self.observe("old", "completed")
            self.assertIsNotNone(PendingMotionStore(directory).load())
            self.observe(request["request_id"], "stopped")
            self.assertIsNone(PendingMotionStore(directory).load())

    def test_failure_to_store_pending_gate_sends_no_motion(self):
        self.card._store = Mock()
        self.card._store.save.side_effect = OSError("no space")
        result = self.card.dispatch("wave", {"confirm": True})
        self.assertNotIn("action_id", result)
        self.assertEqual(result["state"], "error")
        self.assertFalse(self.card._call_lock.locked())
        self.assertFalse(any(packet is not None for packet in self.channel.outgoing))
        self.terminal.assert_not_called()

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
        self.assertEqual(self.card.dispatch("info", {})["pending_physical_id"], response["request_id"])
        self.terminal.assert_not_called()

    def test_request_timeout_stores_unknown_and_never_replays(self):
        with patch("preset_postures.time.monotonic", side_effect=[100, 100, 126]):
            response = self.card.dispatch("wave", {"confirm": True})
            self.card._request_thread.join(timeout=2)
        self.assertFalse(self.card._request_thread.is_alive())
        result = self.card.dispatch("info", {})["last_request"]
        self.assertEqual(result["request_id"], response["request_id"])
        self.assertEqual(result["state"], "unknown")
        self.assertEqual(self.card.dispatch("info", {})["pending_physical_id"], response["request_id"])
        self.observe(response["request_id"], "completed")
        info = self.card.dispatch("info", {})
        self.assertEqual(info["pending_physical_id"], response["request_id"])
        self.assertFalse(info["last_request"]["execution_confirmed"])
        self.terminal.assert_not_called()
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
