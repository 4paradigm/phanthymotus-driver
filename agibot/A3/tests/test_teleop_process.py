"""Real coordinator isolation, lifecycle races and parent-only GIL pressure."""
from contextlib import contextmanager
from pathlib import Path
import os
import signal
import subprocess
import sys
import threading
import time
import unittest
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
from agibot.A3.teleop_process import TeleopProcessCard
from agibot.A3.teleop_speed import PlaybackSpeedCard
from agibot.A3.teleop_worker import python_command

FIXTURE = Path(__file__).with_name("teleop_process_fixture.py")


class ProcessCardTests(unittest.TestCase):
    def group_members(self, pgid):
        output = subprocess.check_output(["ps", "-axo", "pid,pgid,stat"], text=True)
        rows = [line.split() for line in output.splitlines()[1:]]
        return [int(row[0]) for row in rows if len(row) >= 3 and row[1] == str(pgid) and not row[2].startswith("Z")]

    def card(self, mode="normal"):
        value = TeleopProcessCard({"enabled": True}, "test_ns", object(),
                                  command=python_command()+[str(FIXTURE), mode])
        self.addCleanup(value.stop)
        return value

    def test_standard_contract_boot_is_inert(self):
        card = self.card()
        self.assertEqual(card.PREFIX, "teleop_control")
        self.assertEqual(card.namespace, "test_ns")
        boot = card.start()
        self.assertEqual(boot["state"], "idle")
        self.assertEqual(boot["topic_in"], [{"port_id": "command", "format": "data/teleop-cmd"}])
        self.assertIsNone(card.process)
        self.assertEqual(card.dispatch("start", {})["state"], "error")
        for args in ({"mode": "live"}, {"mode": "preview"}, {"motion_player_stopped": True}):
            self.assertEqual(card.dispatch("start", {"input_topic": "/teleop/command", **args})["state"], "error")
        self.assertEqual(card.dispatch("prepare", {})["state"], "error")
        self.assertIsNone(card.process)

    def test_action_validation_does_not_interrupt_active_coordinator(self):
        card = self.card()
        self.assertEqual(card.dispatch("config", {}), card.info())
        self.assertEqual(card.dispatch("start", {"input_topic": "/teleop/command"})["state"], "ready")
        pid = card.process.pid
        self.assertEqual(card.get_tool()["topic_in"][0]["topic"], "/teleop/command")
        for action in ("record_start", "record_stop", "play", "inspect", "start_difference"):
            args = {"filename": "../bad"}
            if action == "play":
                args["execute"] = True
            self.assertEqual(card.dispatch(action, args)["state"], "error")
        self.assertEqual(card.info()["coordinator_pid"], pid)
        self.assertEqual(card.dispatch("action_status", {"action_id": "bad"})["state"], "error")

    def test_restarted_coordinator_keeps_the_stop_time_recording_until_superseded(self):
        card = self.card()
        saved = {"filename": "previous.json", "complete": True}
        current = {"filename": "current.json", "complete": True}
        with patch.object(card, "_interrupt"), patch.object(card, "_reap"), patch.object(
                card, "_rpc", side_effect=[{"state": "idle", "last_recording": saved},
                                           {"last_recording": None}, {"last_recording": current}]):
            card.process = Mock()
            card.process.poll.return_value = None
            try:
                card.stop()
                card.process = Mock()
                card.process.poll.return_value = None
                card.epoch = "replacement"
                self.assertEqual(card.info()["last_recording"], saved)
                self.assertEqual(card.info()["last_recording"], current)
            finally:
                card.process = None

    def test_worker_cannot_resurrect_a_renamed_or_deleted_recording(self):
        card = self.card()
        previous = {"filename": "a3-" + "a" * 32 + ".json", "complete": True}
        renamed = {**previous, "filename": "a3-举手-" + "a" * 32 + ".json"}
        with patch.object(card.store, "directory", Path(__file__).parent):
            card.last_recording = renamed
            self.assertEqual(card._latest_recording(previous), renamed)
            card.last_recording = None
            self.assertIsNone(card._latest_recording(previous))

    def test_replay_notifies_once_after_response_and_reports_completed_status(self):
        card = self.card()
        card._signal_group = Mock()
        card.process, card.epoch = Mock(), "mock"
        done = threading.Event()
        with patch.object(card, "_rpc", side_effect=[
                {"state": "running"}, {"active": True},
                {"active": False, "reason": "replay_completed", "frame": 5}]), \
                patch("agibot.A3.teleop_process.acp_notify", side_effect=lambda *a, **kw: done.set()) as notify:
            try:
                reply = card.dispatch("play", {"filename": "example", "execute": True})
                key = {"action_id": str(reply["action_id"])}
                self.assertEqual(card.dispatch("play", {"filename": "other", "execute": True})["error"], "replay_active")
                deadline = time.monotonic() + 1.
                while time.monotonic() < deadline:
                    final = card.dispatch("action_status", key)
                    if final["status"] != "running":
                        break
                    time.sleep(.01)
                self.assertEqual(final["status"], "completed")
                self.assertEqual(final["result"]["frames"], 5)
                card.response_sent(key["action_id"])
                notify.assert_not_called()
                card.response_sent(reply["action_id"])
                self.assertTrue(done.wait(1.))
                notify.assert_called_once_with(key["action_id"], "completed", final["result"],
                                               "teleop_control", retries=2)
            finally:
                card.process = None

    def test_speed_requests_are_bound_to_the_active_replay_and_never_spawn_or_replace_it(self):
        card = TeleopProcessCard()
        speed = PlaybackSpeedCard(card)
        self.assertEqual(speed.dispatch("start", {}), {"state": "ready"})
        self.assertEqual(speed.dispatch("info", {})["active"], False)
        self.assertEqual(speed.dispatch("preset", {"preset": "2x"})["error"], "no_adjustable_replay")
        self.assertIsNone(card.process)
        card.process, card.epoch = Mock(), "current"
        card.last_action = {"action_id": "clip", "status": "running"}
        with patch.object(card, "_rpc", return_value={"active": True}) as rpc:
            for invalid in (True, None, -1., float("inf"), float("nan"), 2.1):
                result = speed.dispatch("set_speed", {"speed_scale": invalid})
                self.assertEqual(result["error"], "invalid_speed_scale")
            self.assertEqual(speed.dispatch("preset", {"preset": "3x"})["error"], "invalid_speed_preset")
            self.assertEqual(card.teaching("set_speed", "old", action_id="clip", speed_scale=1.)["error"],
                             "teaching_session_changed")
            self.assertFalse(card.teaching("speed_info", "old", action_id="clip")["active"])
            self.assertFalse(card.teaching("speed_info", "current", action_id="replaced")["active"])
            for options in ({}, {"action_id": "replaced"}):
                result = card.teaching("set_speed", "current", speed_scale=.5, **options)
                self.assertEqual(result["error"], "no_adjustable_replay")
            rpc.assert_not_called()
            for scale in (.5, .75, 1, 1.05, 1.1, 1.25, 1.5, 2):
                self.assertEqual(speed.dispatch("preset", {"preset": f"{scale}x"})["action_id"], "clip")
                rpc.assert_called_with("set_speed", {"speed_scale": scale}, 3.)
            self.assertTrue(card.teaching("set_speed", "current", action_id="clip", speed_scale=.8)["active"])
            rpc.assert_called_with("set_speed", {"speed_scale": .8}, 3.)
            self.assertEqual(card.dispatch("speed_info", {"speed_scale": "stale"})["action_id"], "clip")
            rpc.assert_called_with("speed_info", {}, 3.)
            self.assertEqual(speed.dispatch("stop", {})["state"], "idle")
            self.assertEqual(card.last_action, {"action_id": "clip", "status": "running"})

    def test_preset_cannot_bind_to_a_replay_admitted_while_waiting_for_the_lock(self):
        card = TeleopProcessCard()
        card.process = Mock()
        speed = PlaybackSpeedCard(card)

        @contextmanager
        def admit_during_wait():
            card.last_action = {"action_id": "new", "status": "running"}
            yield

        for original in (None, {"action_id": "old", "status": "running"}):
            card.last_action = original
            with patch.object(card, "lock", admit_during_wait()), patch.object(card, "_rpc") as rpc:
                result = speed.dispatch("preset", {"preset": "2x"})
                rpc.assert_not_called()
                self.assertEqual(result["error"], "no_adjustable_replay")

    def test_direct_play_forwards_only_confirmed_valid_speed_and_reports_applied_limit(self):
        card = TeleopProcessCard()
        card.process = Mock()
        args = {"filename": "a", "speed_scale": 2.}
        speed = {"speed_scale": 1.25, "requested_speed_scale": 2.}
        with patch.object(card, "_rpc", return_value={"state": "running", "speed": speed}) as rpc, \
                patch.object(card, "_monitor_replay"):
            self.assertEqual(card.dispatch("play", args)["error"], "use_inspect_before_replay")
            self.assertEqual(card.dispatch("play", dict(args, execute=True, speed_scale=float("nan")))["error"],
                             "invalid_speed_scale")
            rpc.assert_not_called()
            result = card.dispatch("play", dict(args, execute=True, expected_mapping="hidden"))
            rpc.assert_called_once_with("play", dict(args, execute=True), 25.)
            self.assertEqual(result["speed_scale"], 1.25)
            self.assertEqual(result["requested_speed_scale"], 2.)
            self.assertEqual(result["action_id"], card.last_action["action_id"])
            card.response_sent(result["action_id"])

    def test_stop_cancels_pending_replay_and_does_not_poll_a_new_process(self):
        card = self.card()
        done = threading.Event()
        with patch.object(card, "_rpc", return_value={"state": "running"}) as rpc, \
                patch("agibot.A3.teleop_process.acp_notify", side_effect=lambda *a, **kw: done.set()) as notify:
            with card.lock:
                card.epoch = "old"
                result = card._admit_replay("example")
                card.response_sent(result["action_id"])
                card.epoch = "new"
                card._signal_group = Mock()
                card.process = Mock()
            try:
                self.assertTrue(done.wait(1.))
                rpc.assert_not_called()
                self.assertEqual(notify.call_args.args[1], "cancelled")
            finally:
                card.process = None

    def _stop_during_rpc(self, action, *, blocked=False):
        card = self.card()
        card.input_topic = "/teleop/command"
        card.process, card.channel = Mock(), Mock()
        card.process.poll.return_value = None
        card._signal_group = Mock()
        card._admit_replay = Mock(return_value={"state": "running"})
        entered, interrupted = threading.Event(), threading.Event()
        card.channel.shutdown.side_effect = lambda how: interrupted.set()

        def rpc(name, args, timeout):
            if name == "stop":
                return {"state": "error", "error": "arm_stop_unconfirmed"}
            entered.set()
            if blocked:
                interrupted.wait(3.)
                raise EOFError("coordinator_interrupted")
            if not card.cancel.wait(2.):
                raise TimeoutError("stop_not_requested")
            return {"state": "running"} if name == "play" else {"complete": True}

        card._rpc = Mock(side_effect=rpc)
        replies = []
        args = {"filename": "example", "execute": True} if action == "play" else {}
        thread = threading.Thread(target=lambda: replies.append(card.dispatch(action, args)))
        thread.start()
        self.assertTrue(entered.wait(1.))
        stopped = card.dispatch("stop", {})
        thread.join(2.)
        self.assertFalse(thread.is_alive())
        card._admit_replay.assert_not_called()
        self.assertEqual(replies[0]["state"], "error")
        self.assertIsNone(card.process)
        self.assertEqual(stopped["state"], "error", stopped)
        self.assertEqual(card.dispatch("stop", {})["error"], stopped["error"])
        if blocked:
            self.assertTrue(interrupted.is_set())
        return [call.args[0] for call in card._rpc.call_args_list], stopped["error"]

    def test_prompt_rpc_returns_channel_to_stop_for_settled_ack(self):
        for action in ("play", "record_stop"):
            with self.subTest(action=action):
                calls, error = self._stop_during_rpc(action)
                self.assertEqual(calls, [action, "stop"])
                self.assertEqual(error, "arm_stop_unconfirmed")

    def test_forced_interruption_does_not_report_idle_without_a_stop_receipt(self):
        calls, error = self._stop_during_rpc("info", blocked=True)
        self.assertEqual(calls, ["info"])
        self.assertEqual(error, "coordinator_stop_unconfirmed")

    def test_dedicated_runtime_keeps_installing_while_parent_is_busy(self):
        card = self.card()
        result = card.dispatch("start", {"input_topic": "/teleop/command"})
        self.assertEqual(result["state"], "ready", result)
        self.assertNotEqual(card.process.pid, os.getpid())
        deadline = time.monotonic()+5
        while time.monotonic() < deadline:
            before = card.info()
            if (before.get("session") or {}).get("offline_engaged") and before["reference_executor"]["sent_count"] > 5:
                break
            time.sleep(.03)
        self.assertTrue(before["session"]["offline_engaged"], before)
        count = before["reference_executor"]["sent_count"]
        # No MCP polling or parent coordinator work for 1.5 seconds. Burn parent
        # GIL, like the general driver; the isolated runtime must keep updating.
        until = time.monotonic()+1.5
        while time.monotonic() < until:
            sum(n*n for n in range(30000))
        after = card.info()
        self.assertTrue(after["session"]["offline_engaged"], after)
        self.assertGreater(after["reference_executor"]["sent_count"], count+10)
        self.assertTrue(after["last_installed_result"]["installed_in_reference_executor"])
        self.assertFalse(after["output_active"])
        process = card.process
        card.stop()
        self.assertIsNotNone(process.poll())
        self.assertEqual(self.group_members(process.pid), [])
        self.assertEqual(card.info()["state"], "idle")

    def test_child_crash_fails_closed_and_requires_explicit_start(self):
        card = self.card()
        self.assertEqual(card.dispatch("start", {"input_topic": "/teleop/command"})["state"], "ready")
        process = card.process
        os.killpg(process.pid, signal.SIGKILL)
        process.wait(timeout=2)
        value = card.info()
        self.assertEqual(value["state"], "error")
        self.assertFalse(value["output_active"])
        self.assertIsNone(card.process)
        self.assertEqual(card.info()["state"], "error")

    def test_stop_interrupts_start_and_terminates_whole_group(self):
        card = self.card("slow")
        results = []
        thread = threading.Thread(target=lambda: results.append(card.dispatch(
            "start", {"input_topic": "/teleop/command"})))
        thread.start()
        deadline = time.monotonic()+3
        while card.process is None and time.monotonic() < deadline:
            time.sleep(.01)
        process = card.process
        self.assertIsNotNone(process)
        deadline = time.monotonic()+3
        while len(self.group_members(process.pid)) < 2 and time.monotonic() < deadline:
            time.sleep(.02)
        self.assertGreaterEqual(len(self.group_members(process.pid)), 2)
        started = time.monotonic()
        card.stop()
        thread.join(4)
        self.assertFalse(thread.is_alive())
        self.assertLess(time.monotonic()-started, 4.)
        self.assertIsNotNone(process.poll())
        self.assertIsNone(card.process)
        self.assertFalse(card.info()["output_active"])
        self.assertEqual(self.group_members(process.pid), [])

    def test_repeated_start_reuses_runtime_stop_is_idempotent(self):
        card = self.card()
        args = {"input_topic": "/teleop/command"}
        started = card.dispatch("start", args)
        self.assertEqual(started["state"], "ready")
        self.assertEqual(started["topic_in"], [
            {"port_id": "command", "format": "data/teleop-cmd", "topic": "/teleop/command"}])
        self.assertEqual(card.info()["topic_in"], [
            {"port_id": "command", "format": "data/teleop-cmd", "topic": "/teleop/command"}])
        pid = card.process.pid
        self.assertEqual(card.dispatch("start", args)["state"], "ready")
        self.assertEqual(card.process.pid, pid)
        card.stop()
        card.stop()
        self.assertIsNone(card.process)
        self.assertEqual(card.info()["topic_in"], [{"port_id": "command", "format": "data/teleop-cmd"}])


if __name__ == "__main__":
    unittest.main()
