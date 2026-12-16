"""Control lifecycle with a simulated coordinator and MDU service."""
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import tempfile
import threading
import unittest
from unittest.mock import Mock, patch

from agibot.A3.teleop_output import ArmLease
from agibot.A3.teleop_process import TeleopProcessCard


class PlayerHandoffTests(unittest.TestCase):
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

    def play(self):
        self.done.clear()
        result = self.card.teaching("play", "test_epoch", filename="file", execute=True, expected_checksum="bound")
        self.assertEqual(result["state"], "running", result)
        self.card.response_sent(result["action_id"])
        self.assertTrue(self.done.wait(2.))
        return self.card.dispatch("action_status", {"action_id": result["action_id"]})

    def test_boot_unwired_start_status_and_idle_shutdown_leave_other_projects_alone(self):
        for state in ("active", "unknown", "stopped"):
            self.player = state
            with patch("agibot.A3.teleop_motion_player._probe") as probe:
                self.card.start()
                self.card.get_tool()
                self.card.dispatch("config", {})
                self.card.dispatch("info", {"input_topic": "/teleop/command"})
                for args in ({}, {"input_topic": "wrong"}, {"input_topic": "/teleop/command", "mode": "live"}):
                    self.assertEqual(self.card.dispatch("start", args)["state"], "error")
                self.card.stop_teaching()
                self.card.dispatch("stop", {})
                probe.assert_not_called()
        self.assertFalse(self.operations)
        self.card._rpc.assert_not_called()
        self.assertIsNone(self.card.process)

    def test_preview_session_never_switches_the_player(self):
        self.card.plugin_config["default_mode"] = "preview"
        self.card._rpc.side_effect = [{"state": "ready"}, {"state": "idle"}]
        with patch("agibot.A3.teleop_motion_player._probe") as probe:
            self.assertEqual(self.start()["state"], "ready")
            self.assertEqual(self.card.dispatch("stop", {})["state"], "idle")
            probe.assert_not_called()
        self.assertFalse(self.operations)

    def test_single_handoff_for_multiple_starts_recordings_and_completed_trials(self):
        self.assertEqual(self.start()["motion_player"]["state"], "stopped")
        self.assertEqual(self.start()["state"], "ready")
        self.card.dispatch("record_start", {})
        self.card.dispatch("record_stop", {})
        self.card.dispatch("start_difference", {"filename": "file"})
        self.assertEqual(self.play()["status"], "completed")
        self.assertEqual(self.play()["status"], "completed")
        self.assertEqual(self.operations, ["stop_app"])
        self.assertEqual(self.card.dispatch("stop", {})["motion_player"]["state"], "active")
        self.card.stop()
        self.assertEqual(self.operations, ["stop_app", "start_app"])

    def test_completed_project_always_enables_player_even_if_initially_off(self):
        self.player = "stopped"
        self.assertEqual(self.start()["state"], "ready")
        self.assertFalse(self.operations)
        self.assertEqual(self.card.dispatch("stop", {})["state"], "idle")
        self.assertEqual(self.operations, ["start_app"])
        self.player = "stopped"  # Another operator has since disabled it.
        self.card.stop()
        self.assertEqual(self.operations, ["start_app"])

    def test_stop_motion_stops_arms_but_only_control_stop_enables_player(self):
        self.start()
        self.assertEqual(self.card.stop_teaching()["state"], "idle")
        self.assertEqual([c.args[0] for c in self.card._rpc.call_args_list], ["start", "stop"])
        self.assertIsNone(self.card.process)
        self.assertEqual(self.operations, ["stop_app"])
        self.card.stop_teaching()
        self.card.stop()
        self.card.stop()
        self.assertEqual(self.operations, ["stop_app", "start_app"])

    def test_failed_start_only_rolls_back_a_player_this_attempt_stopped(self):
        for state, operations in (("active", ["stop_app", "start_app"]), ("stopped", [])):
            self.operations.clear()
            self.player = state
            self.card._rpc.side_effect = [{"state": "error", "error": "bridge_failed", "output_active": False}]
            self.assertEqual(self.start()["error"], "bridge_failed")
            self.card.stop()
            self.assertEqual(self.operations, operations)
            self.assertIsNone(self.card.process)

    def test_conflicting_or_unknown_output_cannot_be_treated_as_released(self):
        self.card._rpc.side_effect = [{"state": "error", "error": "bridge_failed", "output_active": True}]
        self.assertEqual(self.start()["error"], "bridge_failed")
        self.card.stop()
        self.assertEqual(self.operations, ["stop_app"])

    def test_unknown_player_state_does_not_start_project_or_issue_commands(self):
        self.player = "unknown"
        self.assertEqual(self.start()["error"], "motion_player_status_unverifiable")
        self.card.stop()
        self.assertFalse(self.operations)
        self.card._rpc.assert_not_called()

    def test_lost_stop_ack_rolls_back_a_closed_port_without_starting_teleop(self):
        def lost_reply(action):
            self.request(action)
            if action == "stop_app":
                raise OSError("lost acknowledgement")

        with patch("agibot.A3.teleop_motion_player._request", side_effect=lost_reply):
            self.assertEqual(self.start()["error"], "motion_player_stop_app_failed")
        self.card.stop()
        self.assertEqual(self.operations, ["stop_app", "start_app"])
        self.card._rpc.assert_not_called()

    def test_failed_restart_retries_on_next_control_stop(self):
        self.start()
        with patch("agibot.A3.teleop_motion_player._request", side_effect=OSError("lost connection")), patch(
                "agibot.A3.teleop_motion_player._TRANSITION_S", 0.):
            self.assertEqual(self.card.dispatch("stop", {})["error"], "motion_player_start_app_failed")
        self.assertEqual(self.card.info()["state"], "error")
        self.card.stop_teaching()
        self.assertEqual(self.operations, ["stop_app"])
        self.assertEqual(self.card.dispatch("stop", {})["state"], "idle")
        self.assertEqual(self.operations, ["stop_app", "start_app"])

    def test_stop_save_error_after_confirmed_release_still_returns_service(self):
        self.start()
        self.card._rpc.side_effect = [{"state": "error", "error": "disk_full", "released": True}]
        self.assertEqual(self.card.dispatch("stop", {})["error"], "disk_full")
        self.assertEqual(self.operations, ["stop_app", "start_app"])

    def test_old_requests_waiting_for_the_lock_cannot_restart_a_stopped_project(self):
        self.start()
        original = self.card.lock

        class DelayedLock:
            def __enter__(self):
                entered.set()
                resume.wait(2.)
                original.acquire()

            def __exit__(self, *args):
                original.release()

        for action in ("play", "start"):
            entered, resume = threading.Event(), threading.Event()
            with ThreadPoolExecutor(max_workers=1) as pool:
                with patch.object(self.card, "lock", DelayedLock()):
                    args = ({"filename": "previous", "execute": True} if action == "play"
                            else {"input_topic": "/teleop/command"})
                    queued = pool.submit(self.card.dispatch, action, args)
                    self.assertTrue(entered.wait(1.))
                self.card.stop()
                resume.set()
                self.assertEqual(queued.result(2.)["error"], "coordinator_request_cancelled")
        self.assertEqual(self.operations, ["stop_app", "start_app"])
        self.assertEqual([c.args[0] for c in self.card._rpc.call_args_list], ["start", "stop"])
        self.assertEqual(self.start()["state"], "ready")

    def test_stop_during_slow_mdu_shutdown_prevents_spawn_and_restores_player(self):
        entered = threading.Event()

        def delayed_request(action):
            if action == "stop_app":
                entered.set()
                self.assertTrue(self.card.cancel.wait(2.))
            self.request(action)

        with patch("agibot.A3.teleop_motion_player._request", side_effect=delayed_request), \
                ThreadPoolExecutor(max_workers=1) as pool:
            pending = pool.submit(self.start)
            self.assertTrue(entered.wait(2.))
            other = ArmLease(self.path)
            self.addCleanup(other.release)
            with self.assertRaisesRegex(ValueError, "arm_output_busy"):
                other.acquire()
            self.card.stop()
            self.assertEqual(pending.result(2.)["error"], "coordinator_start_cancelled")
        self.card._rpc.assert_not_called()
        self.assertEqual(self.operations, ["stop_app", "start_app"])

    def test_concurrent_teaching_stop_does_not_interrupt_control_release(self):
        self.start()
        entered, resume = threading.Event(), threading.Event()

        def delayed_stop(action, args, timeout):
            entered.set()
            self.assertTrue(resume.wait(2.))
            return self.rpc(action, args, timeout)

        self.card._rpc.side_effect = delayed_stop
        with ThreadPoolExecutor(max_workers=2) as pool:
            first = pool.submit(self.card.stop_teaching)
            self.assertTrue(entered.wait(2.))
            last = pool.submit(self.card.stop)
            resume.set()
            first.result(2.)
            last.result(2.)
        self.assertEqual([c.args[0] for c in self.card._rpc.call_args_list], ["start", "stop"])
        self.assertEqual(self.operations, ["stop_app", "start_app"])

    def test_project_stop_can_collect_the_receipt_while_a_released_clip_is_saving(self):
        self.start()
        saving, resume = threading.Event(), threading.Event()
        acquire = ArmLease.acquire

        def delayed_save(action, args, timeout):
            if action == "finish":
                saving.set()
                self.assertTrue(resume.wait(3.))
                return {"complete": True, "filename": "demo.json"}
            return self.rpc(action, args, timeout)

        def on_idle_lease(lease):
            acquire(lease)
            resume.set()

        self.card._rpc.side_effect = delayed_save
        with patch.object(ArmLease, "acquire", on_idle_lease), \
                ThreadPoolExecutor(max_workers=1) as pool:
            task = pool.submit(self.card.teaching, "finish", "test_epoch", filename="demo.json")
            self.assertTrue(saving.wait(2.))
            result = self.card.dispatch("stop", {})
            self.assertEqual(task.result(2.)["error"], "coordinator_request_cancelled")
        self.assertEqual(result["state"], "idle")
        self.assertEqual([c.args[0] for c in self.card._rpc.call_args_list], ["start", "finish", "stop"])
        self.assertEqual(self.operations, ["stop_app", "start_app"])

    def test_cancel_during_initial_start_uses_stop_receipt_before_enabling_player(self):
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
        self.assertEqual(self.operations, ["start_app"])

    def test_stop_while_live_bridge_is_loading_still_obtains_the_release_receipt(self):
        entered = threading.Event()
        interrupted = threading.Event()
        self.card._signal_group.side_effect = lambda *args: interrupted.set()

        def slow_start(action, args, timeout):
            if action == "start":
                entered.set()
                self.assertTrue(self.card.cancel.wait(2.))
                # Model a coordinator still loading its live bridge when the
                # normal 150 ms interrupt would close the RPC socket.
                if interrupted.wait(.3):
                    raise EOFError("startup_channel_closed")
            return self.rpc(action, args, timeout)

        self.card._rpc.side_effect = slow_start
        with ThreadPoolExecutor(max_workers=1) as pool:
            starting = pool.submit(self.start)
            self.assertTrue(entered.wait(2.))
            stopped = self.card.dispatch("stop", {})
            self.assertEqual(starting.result(2.)["error"], "coordinator_request_cancelled")
        self.assertEqual(stopped["state"], "idle")
        self.assertEqual([c.args[0] for c in self.card._rpc.call_args_list], ["start", "stop"])
        self.assertEqual(self.operations, ["stop_app", "start_app"])
        self.card._rpc.side_effect = self.rpc
        self.assertEqual(self.start()["state"], "ready")

    def test_missing_replay_release_receipt_cannot_report_completion(self):
        self.player = "stopped"
        self.start()
        self.card._rpc.side_effect = [{"state": "running"}, {"active": False, "reason": "replay_completed"}]
        action = self.play()
        self.card._rpc.side_effect = self.rpc
        self.assertEqual(action["status"], "error")
        self.assertEqual(action["result"]["reason"], "arm_stop_unconfirmed")
        self.assertFalse(self.operations)

    def test_unconfirmed_stop_blocks_service_restart_even_after_repeated_stop(self):
        self.player = "stopped"
        self.start()
        self.released = False
        action = self.play()
        self.assertEqual(action["status"], "error")
        self.assertEqual(action["result"]["reason"], "arm_stop_unconfirmed")
        self.card.stop()
        self.card.stop()
        self.assertFalse(self.card.output_released)
        self.assertFalse(self.operations)

    def test_interrupted_coordinator_cannot_authorize_service_start(self):
        self.player = "stopped"
        self.start()
        self.card.process.poll.return_value = 7
        self.assertEqual(self.card.info()["state"], "error")
        self.card.stop()
        self.assertFalse(self.card.output_released)
        self.assertFalse(self.operations)

    def test_idle_without_live_release_does_not_enable_service_switch(self):
        self.player = "stopped"
        self.start()
        self.card._rpc.side_effect = None
        self.card._rpc.return_value = {"state": "idle"}
        self.assertEqual(self.card.dispatch("stop", {})["error"], "arm_stop_unconfirmed")
        self.assertFalse(self.card.output_released)
        self.assertFalse(self.operations)

    def test_existing_arm_owner_blocks_service_switch(self):
        other = ArmLease(self.path)
        other.acquire()
        try:
            self.assertEqual(self.start()["error"], "motion_player_arm_output_busy")
            self.assertFalse(self.operations)
        finally:
            other.release()
        self.assertEqual(self.start()["state"], "ready")
        self.assertEqual(self.operations, ["stop_app"])
