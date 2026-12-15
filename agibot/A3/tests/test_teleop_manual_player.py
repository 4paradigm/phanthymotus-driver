"""Control lifecycle with a simulated coordinator and manual MDU service."""
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import tempfile
import threading
import unittest
from unittest.mock import Mock, patch

from agibot.A3.teleop_output import ArmLease
from agibot.A3.teleop_process import TeleopProcessCard


class ManualPlayerTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.path = str(Path(tmp.name) / "arms.lock")
        self.card = TeleopProcessCard({"default_mode": "live", "arm_output_lock": self.path})
        self.player = "active"
        self.operations = []
        self.done = threading.Event()
        self.released = True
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
            return {"state": "running"}
        if action == "start_difference":
            return {"ready": False, "can_trial": True, "mode": "move_to_start"}
        if action == "start":
            self.assertEqual(self.player, "stopped")
        return {"state": "ready", "mode": "live"}

    def start(self):
        return self.card.dispatch("start", {"input_topic": "/teleop/command"})

    def switch(self, action):
        return self.card.dispatch(action, {"execute": True})

    def play(self):
        self.done.clear()
        result = self.card.teaching("play", "test_epoch", filename="file", execute=True, expected_checksum="bound")
        self.assertEqual(result["state"], "running", result)
        self.card.response_sent(result["action_id"])
        self.assertTrue(self.done.wait(2.))
        return self.card.dispatch("action_status", {"action_id": result["action_id"]})

    def test_workbench_is_service_only_and_never_switches_on_open(self):
        self.card.start()
        self.card.dispatch("config", {})
        self.card.dispatch("info", {})
        page = self.card.dispatch("motion_player", {})
        self.assertIn("motion_player", page["html"])
        schema = self.card.get_tool()["inputSchema"]["x-workbench"]
        self.assertEqual(schema["entry"], "motion_player")
        self.assertEqual(set(schema["actions"]), {"info", "stop", "player_status", "player_start", "player_stop"})
        for state in ("active", "stopped", "unknown"):
            self.player = state
            status = self.card.dispatch("player_status", {})
            self.assertEqual(status["state"], state)
            self.assertEqual(status["can_switch"], state != "unknown")
            self.assertEqual(status["reason"], "motion_player_status_unverifiable" if state == "unknown" else None)
        self.assertFalse(self.operations)
        self.card._rpc.assert_not_called()
        self.assertIsNone(self.card.process)

    def test_switch_requires_explicit_boolean_confirmation_and_live_mode(self):
        preview = TeleopProcessCard({"default_mode": "preview", "arm_output_lock": self.path})
        for action in ("player_start", "player_stop"):
            for args in ({}, {"execute": False}, {"execute": None}, {"execute": 1}, {"execute": "true"}):
                with self.subTest(action=action, args=args):
                    result = self.card.dispatch(action, args)
                    self.assertEqual(result["error"], "user_confirmation_required")
            self.assertEqual(preview.dispatch(action, {"execute": True})["error"], "preview_only")
        self.assertFalse(self.operations)

    def test_manual_stop_after_rejected_start_and_manual_restart_after_project(self):
        self.assertEqual(self.start()["error"], "motion_player_port_56444_still_listening")
        self.assertIsNone(self.card.process)
        self.assertFalse(self.operations)
        self.assertTrue(self.card.dispatch("player_status", {})["can_switch"])
        for _ in range(2):
            self.assertEqual(self.switch("player_stop")["state"], "stopped")
        self.assertEqual(self.card.info()["state"], "idle")
        self.assertEqual(self.start()["state"], "ready")
        status = self.card.dispatch("player_status", {})
        self.assertFalse(status["can_switch"])
        self.assertEqual(status["reason"], "teleop_active")
        for action in ("player_start", "player_stop"):
            self.assertEqual(self.switch(action)["error"], "teleop_active")
        self.assertEqual(self.card.dispatch("stop", {})["state"], "idle")
        self.card.stop()
        self.assertEqual(self.operations, ["stop_app"])
        for _ in range(2):
            self.assertEqual(self.switch("player_start")["state"], "active")
        self.assertEqual(self.operations, ["stop_app", "start_app"])

    def test_replay_and_project_lifecycle_leave_a_stopped_player_untouched(self):
        self.player = "stopped"
        self.assertEqual(self.start()["state"], "ready")
        self.start()
        self.card.dispatch("record_stop", {})
        self.card.dispatch("start_difference", {"filename": "file"})
        self.assertEqual(self.play()["status"], "completed")
        self.assertEqual(self.play()["status"], "completed")
        self.card.stop()
        self.assertEqual(self.start()["state"], "ready")
        self.card.stop()
        self.assertFalse(self.operations)

    def test_unconfirmed_control_play_never_reaches_coordinator(self):
        self.player = "stopped"
        self.start()
        self.card._rpc.reset_mock()
        for extra in ({}, {"execute": False}, {"execute": None}, {"execute": 1}, {"execute": "true"}):
            with self.subTest(extra=extra):
                result = self.card.dispatch("play", {"filename": "file", **extra})
                self.assertEqual(result["error"], "use_inspect_before_replay")
        self.card._rpc.assert_not_called()
        self.assertFalse(self.operations)

    def test_failed_start_does_not_enable_a_stopped_service(self):
        self.player = "stopped"
        self.card._rpc.side_effect = [{"state": "error", "error": "bridge_failed", "output_active": False}]
        self.assertEqual(self.start()["error"], "bridge_failed")
        self.assertFalse(self.operations)
        self.assertIsNone(self.card.process)

    def test_failed_manual_switch_does_not_restore_or_start_a_project(self):
        def lost_reply(action):
            self.request(action)
            raise OSError("lost acknowledgement")

        with patch("agibot.A3.teleop_motion_player._request", side_effect=lost_reply):
            self.assertEqual(self.switch("player_stop")["error"], "motion_player_stop_app_failed")
        self.card.stop()
        self.assertEqual(self.operations, ["stop_app"])
        self.card._rpc.assert_not_called()
        self.assertEqual(self.switch("player_start")["state"], "active")
        self.assertEqual(self.operations, ["stop_app", "start_app"])

    def test_concurrent_switch_is_rejected_while_the_arm_lease_is_held(self):
        entered, resume = threading.Event(), threading.Event()

        def delayed_request(action):
            entered.set()
            self.assertTrue(resume.wait(2.))
            self.request(action)

        with patch("agibot.A3.teleop_motion_player._request", side_effect=delayed_request), \
                ThreadPoolExecutor(max_workers=1) as pool:
            pending = pool.submit(self.switch, "player_stop")
            try:
                self.assertTrue(entered.wait(2.))
                other = ArmLease(self.path)
                self.addCleanup(other.release)
                with self.assertRaisesRegex(ValueError, "arm_output_busy"):
                    other.acquire()
                self.assertEqual(self.switch("player_start")["error"], "motion_player_arm_output_busy")
            finally:
                resume.set()
            self.assertEqual(pending.result(2.)["state"], "stopped")
        self.assertEqual(self.operations, ["stop_app"])

    def test_cancel_during_initial_start_uses_stop_receipt_without_switching(self):
        self.player = "stopped"
        entered = threading.Event()

        def rpc(action, args, timeout):
            if action == "start":
                entered.set()
                self.assertTrue(self.card.cancel.wait(2.))
            return self.rpc(action, args, timeout)

        self.card._rpc.side_effect = rpc
        with ThreadPoolExecutor(max_workers=1) as pool:
            starting = pool.submit(self.start)
            self.assertTrue(entered.wait(2.))
            self.card.stop()
            self.assertEqual(starting.result(2.)["error"], "coordinator_request_cancelled")
        self.assertEqual([c.args[0] for c in self.card._rpc.call_args_list], ["start", "stop"])
        self.assertIsNone(self.card.process)
        self.assertFalse(self.operations)

    def test_missing_replay_release_receipt_cannot_report_completion(self):
        self.player = "stopped"
        self.start()
        self.card._rpc.side_effect = [{"state": "running"}, {"active": False, "reason": "replay_completed"}]
        action = self.play()
        self.card._rpc.side_effect = self.rpc
        self.assertEqual(action["status"], "error")
        self.assertEqual(action["result"]["reason"], "arm_stop_unconfirmed")
        self.assertFalse(self.operations)

    def test_unconfirmed_stop_blocks_manual_start_even_after_repeated_stop(self):
        self.player = "stopped"
        self.start()
        self.released = False
        action = self.play()
        self.assertEqual(action["status"], "error")
        self.assertEqual(action["result"]["reason"], "arm_stop_unconfirmed")
        self.card.stop()
        self.card.stop()
        self.assertEqual(self.switch("player_start")["error"], "arm_stop_unconfirmed")
        self.assertFalse(self.operations)

    def test_interrupted_coordinator_cannot_authorize_service_start(self):
        self.player = "stopped"
        self.start()
        self.card.process.poll.return_value = 7
        self.assertEqual(self.card.info()["state"], "error")
        self.card.stop()
        self.assertEqual(self.switch("player_start")["error"], "arm_stop_unconfirmed")
        self.assertFalse(self.operations)

    def test_idle_without_live_release_does_not_enable_service_switch(self):
        self.player = "stopped"
        self.start()
        self.card._rpc.side_effect = None
        self.card._rpc.return_value = {"state": "idle"}
        self.assertEqual(self.card.dispatch("stop", {})["error"], "arm_stop_unconfirmed")
        self.assertEqual(self.switch("player_start")["error"], "arm_stop_unconfirmed")
        self.assertFalse(self.operations)

    def test_existing_arm_owner_blocks_service_switch(self):
        other = ArmLease(self.path)
        other.acquire()
        try:
            self.assertEqual(self.switch("player_stop")["error"], "motion_player_arm_output_busy")
            self.assertFalse(self.operations)
        finally:
            other.release()
        self.assertEqual(self.switch("player_stop")["state"], "stopped")
        self.assertEqual(self.operations, ["stop_app"])
