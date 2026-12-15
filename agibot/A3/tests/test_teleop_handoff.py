"""Exercise the process lifecycle with a simulated coordinator and MDU."""
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import tempfile
import threading
import unittest
from unittest.mock import Mock, patch

from agibot.A3.teleop_output import ArmLease
from agibot.A3.teleop_process import TeleopProcessCard


class HandoffTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.path = str(Path(tmp.name) / "arms.lock")
        self.card = TeleopProcessCard({"default_mode": "live", "arm_output_lock": self.path})
        self.player = "active"
        self.operations = []
        self.done = threading.Event()
        self.released = True
        self.feedback_fresh = True
        self.card._spawn = self.spawn
        self.card._rpc = Mock(side_effect=self.rpc)
        self.card._signal_group = Mock()
        for name, method in [
                ("teleop_motion_player._probe", lambda: self.player),
                ("teleop_motion_player._request", self.request),
                ("teleop_process.acp_notify", lambda *args, **kwargs: self.done.set())]:
            mock = patch("agibot.A3." + name, side_effect=method)
            mock.start()
            self.addCleanup(mock.stop)
        self.addCleanup(self.card.stop)

    def spawn(self):
        self.card.process = Mock(pid=11)
        self.card.process.poll.return_value = None
        self.card.epoch = "test_epoch"

    def request(self, action):
        self.operations.append(action)
        self.player = {"start_app": "active", "stop_app": "stopped"}[action]

    def rpc(self, action, args, timeout):
        if action == "stop":
            return {"state": "idle", "released": True} if self.released else {
                "state": "error", "error": "arm_stop_unconfirmed", "released": False}
        if action == "action_status":
            return {"active": False, "reason": "replay_completed", "released": self.released}
        if action == "play":
            self.assertIs(args.get("execute"), True)
            self.assertTrue(args.get("park_after_replay"))
            return {"state": "running"}
        if action == "start_difference":
            if not self.feedback_fresh:
                return {"state": "error", "error": "feedback_stale"}
            return {"ready": False, "can_trial": True, "mode": "move_to_start"}
        if action == "start":
            self.assertEqual(self.player, "stopped")
        return {"state": "ready", "mode": "live"}

    def start(self):
        return self.card.dispatch("start", {"input_topic": "/teleop/command"})

    def play(self):
        self.done.clear()
        result = self.card.teaching("play", "test_epoch", filename="file", execute=True, expected_checksum="bound")
        self.assertEqual(result["state"], "running", result)
        self.card.response_sent(result["action_id"])
        self.assertTrue(self.done.wait(2.))
        return self.card.dispatch("action_status", {"action_id": result["action_id"]})

    def test_only_explicit_live_sessions_own_the_player(self):
        self.card.start()
        self.card.dispatch("start", {})
        self.card.dispatch("info", {})
        self.assertFalse(self.operations)
        self.assertEqual(self.start()["state"], "ready")
        self.start()
        self.card.dispatch("record_stop", {})
        self.card.dispatch("start_difference", {"filename": "file"})
        self.assertEqual(self.operations, ["stop_app"])
        self.assertEqual(self.card.dispatch("stop", {})["state"], "idle")
        self.card.stop()
        self.assertEqual(self.operations, ["stop_app", "start_app"])

    def test_previous_manual_stop_is_respected_across_projects(self):
        self.player = "stopped"
        self.start()
        self.card.stop()
        self.assertFalse(self.operations)
        self.player = "active"
        self.start()
        self.card.stop()
        self.assertEqual(self.operations, ["stop_app", "start_app"])

    def test_unconfirmed_control_play_never_reclaims_the_player(self):
        self.start()
        self.assertEqual(self.play()["status"], "completed")
        self.card._rpc.reset_mock()
        for extra in ({}, {"execute": False}, {"execute": None}, {"execute": 1}, {"execute": "true"}):
            with self.subTest(extra=extra):
                result = self.card.dispatch("play", {"filename": "file", **extra})
                self.assertEqual(result["error"], "use_inspect_before_replay")
        self.card._rpc.assert_not_called()
        self.assertEqual(self.operations, ["stop_app", "start_app"])
        self.assertEqual(self.player, "active")

    def test_completed_replay_hands_back_before_notification_and_can_replay_again(self):
        self.start()
        self.assertEqual(self.play()["status"], "completed")
        self.assertTrue(self.card.info()["parked"])
        self.assertEqual(self.player, "active")
        self.feedback_fresh = False
        result = self.card.dispatch("play", {"filename": "file", "execute": True})
        self.assertEqual(result["error"], "feedback_stale")
        self.assertEqual(self.operations, ["stop_app", "start_app"])
        self.feedback_fresh = True
        self.assertEqual(self.play()["status"], "completed")
        self.assertEqual(self.operations, ["stop_app", "start_app"] * 2)
        self.start()
        self.assertTrue(self.card._rpc.call_args.args[1]["resume_after_handoff"])
        self.assertFalse(self.card.info()["parked"])
        self.card.stop()
        self.assertEqual(self.operations, ["stop_app", "start_app"] * 3)

    def test_failed_start_restores_player_with_no_live_session(self):
        self.card._rpc.side_effect = [{"state": "error", "error": "bridge_failed", "output_active": False}]
        self.assertEqual(self.start()["error"], "bridge_failed")
        self.assertEqual(self.operations, ["stop_app", "start_app"])
        self.assertIsNone(self.card.process)

    def test_confirmed_listener_after_lost_restore_reply_preserves_replay_and_stop(self):
        def lost_reply(action):
            self.request(action)
            if action == "start_app":
                raise OSError("reply lost after the manager started the service")

        with patch("agibot.A3.teleop_motion_player._request", side_effect=lost_reply):
            self.assertEqual(self.start()["state"], "ready")
            self.assertEqual(self.play()["status"], "completed")
            self.assertFalse(self.card.restore_pending)
            self.assertEqual(self.start()["state"], "ready")
            stopped = self.card.dispatch("stop", {})
            self.assertEqual(stopped["state"], "idle")
            self.assertIsNone(stopped["motion_player"]["error"])
            self.assertFalse(self.card.restore_pending)
            self.card.stop()
        self.assertEqual(self.operations, ["stop_app", "start_app"] * 2)

    def test_missing_stop_ack_does_not_start_tracking_even_if_port_closed(self):
        def lost_reply(action):
            self.request(action)
            if action == "stop_app":
                raise OSError("lost stop acknowledgement")

        with patch("agibot.A3.teleop_motion_player._request", side_effect=lost_reply):
            self.assertEqual(self.start()["error"], "motion_player_stop_app_failed")
        self.card._rpc.assert_not_called()
        self.assertEqual(self.operations, ["stop_app", "start_app"])
        self.assertIsNone(self.card.process)

    def test_stop_waits_for_pending_player_handoff_and_cancels_before_live_start(self):
        entered, resume, waiting = threading.Event(), threading.Event(), threading.Event()

        def delayed_request(action):
            if action == "stop_app":
                entered.set()
                self.assertTrue(resume.wait(3.))
            self.request(action)

        switching = self.card.switching.is_set

        def check_handoff():
            active = switching()
            if active:
                waiting.set()
            return active

        with patch("agibot.A3.teleop_motion_player._request", side_effect=delayed_request), \
                patch.object(self.card.switching, "is_set", side_effect=check_handoff), \
                ThreadPoolExecutor(max_workers=2) as pool:
            starting = pool.submit(self.start)
            try:
                self.assertTrue(entered.wait(2.))
                stopping = pool.submit(self.card.dispatch, "stop", {})
                self.assertTrue(waiting.wait(2.))  # The first lock attempt has timed out.
                self.assertFalse(stopping.done())
                self.card._signal_group.assert_not_called()
                self.card._rpc.assert_not_called()
            finally:
                resume.set()
            self.assertEqual(starting.result(2.)["error"], "coordinator_request_cancelled")
            self.assertEqual(stopping.result(2.)["state"], "idle")
        self.assertEqual([c.args[0] for c in self.card._rpc.call_args_list], ["stop"])
        self.assertEqual(self.operations, ["stop_app", "start_app"])
        self.assertFalse(self.card.lock.locked())
        self.assertIsNone(self.card.process)

    def test_cancel_during_initial_start_uses_stop_receipt(self):
        entered = threading.Event()
        def rpc(action, args, timeout):
            if action == "start":
                entered.set()
                self.card.cancel.wait(2.)
            return self.rpc(action, args, timeout)
        self.card._rpc.side_effect = rpc
        thread = threading.Thread(target=self.start)
        thread.start()
        self.assertTrue(entered.wait(2.))
        self.card.stop()
        thread.join(2.)
        self.assertFalse(thread.is_alive())
        self.assertEqual(self.operations, ["stop_app", "start_app"])

    def test_unconfirmed_replay_does_not_restore_even_after_another_failed_request(self):
        self.start()
        self.released = False
        self.assertEqual(self.play()["status"], "error")
        self.assertEqual(self.card.dispatch("play", {"filename": "file", "execute": True})["state"], "error")
        self.assertEqual(self.start()["error"], "arm_stop_unconfirmed")
        self.card.stop()
        self.assertEqual(self.start()["state"], "error")
        self.card.stop()
        self.assertEqual(self.operations, ["stop_app"])

    def test_interrupted_coordinator_cannot_grant_restoration(self):
        self.start()
        self.card.process.poll.return_value = 7
        self.assertEqual(self.card.info()["state"], "error")
        self.card.stop()
        self.assertEqual(self.start()["state"], "error")
        self.assertEqual(self.operations, ["stop_app"])

    def test_failed_restore_can_be_retried_without_duplicate_shutdown(self):
        self.start()
        with patch("agibot.A3.teleop_motion_player._probe", return_value="unknown"):
            result = self.card.dispatch("stop", {})
            self.assertEqual(result["state"], "error")
            self.assertTrue(result["motion_player"]["owned"])
        self.assertEqual(self.card.dispatch("stop", {})["state"], "idle")
        self.assertEqual(self.operations, ["stop_app", "start_app"])

    def test_existing_arm_owner_blocks_service_switch(self):
        other = ArmLease(self.path)
        other.acquire()
        try:
            self.assertEqual(self.start()["error"], "motion_player_arm_output_busy")
            self.assertFalse(self.operations)
        finally:
            other.release()
