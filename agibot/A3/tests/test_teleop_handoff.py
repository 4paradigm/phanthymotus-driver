"""Control lifecycle with a simulated coordinator and MDU service."""
import os
from pathlib import Path
import socket
import sys
import tempfile
import threading
import unittest
from unittest.mock import Mock, patch

from agibot.A3.teleop_card import TeleopPreviewCard
from agibot.A3.teleop_output import ArmLease, JointRepeatChannel, RobotReferenceBus, ControlObservation
from agibot.A3.teleop_process import TeleopProcessCard, serve_runtime
from agibot.A3.teleop_worker import python_command


def _lease_coordinator():
    """Run the real flock and stop path in a process without ROS or hardware."""
    outcome, channel_fd, lock_fd = sys.argv[1:]
    bus = RobotReferenceBus(
        lock_path=os.environ["A3_OUTPUT_LOCK_PATH"], lock_fd=int(lock_fd),
        clock_id="test", clock=lambda: 1,
        observe=lambda: ControlObservation("test", 1, True, False, True, True, "test"),
        stop_strategy=lambda: {"confirmed": outcome == "confirmed"}, publish=Mock())

    class Runtime:
        def dispatch(self, action, args):
            if action in ("start", "record_start"):
                self.owner = bus.claim()
                bus.transmitted = True  # Stand in for one in-memory publish.
                return {"state": "ready"}
            if action in ("stop", "record_stop"):
                if outcome == "disconnect":
                    os._exit(1)
                try:
                    bus.release(self.owner)
                except RuntimeError as exc:
                    return {"state": "error", "released": False, "error": str(exc)}
                return {"state": "idle", "released": True}
            raise AssertionError(action)

        def stop(self):
            pass

    with socket.socket(fileno=int(channel_fd)) as channel:
        serve_runtime(channel, Runtime)


class CrossProcessHandoffTests(unittest.TestCase):
    def exercise(self, outcome):
        with tempfile.TemporaryDirectory() as tmp, patch.dict(os.environ, A3_TELEOP_MODE="live",
                                                               A3_RECORDING_DIR=tmp):
            path = Path(tmp) / "arms.lock"
            command = python_command() + ["-c", "from agibot.A3.tests.test_teleop_handoff "
                                          "import _lease_coordinator; _lease_coordinator()", outcome]
            card = TeleopProcessCard(command=command, lock_path=path, mdu="192.0.2.23")
            card.player.set_running = Mock()
            channel = JointRepeatChannel(path)
            publish = Mock()
            try:
                args = {"input_topic": "/teleop/command"}
                started = card.dispatch("start", args)
                self.assertEqual(started["state"], "ready", started)
                with self.assertRaisesRegex(ValueError, "arm_output_busy"):
                    channel.send(publish, 0)
                if outcome == "confirmed":
                    # A pause releases the lock, without closing the coordinator.
                    self.assertTrue(card.dispatch("record_stop", {})["released"])
                    channel.send(publish, 0)
                    publish.assert_called_once_with()
                    publish.reset_mock()
                    resumed = card.dispatch("record_start", {})
                    self.assertEqual(resumed["coordinator_pid"], started["coordinator_pid"])
                    with self.assertRaisesRegex(ValueError, "arm_output_busy"):
                        channel.send(publish, 0)
                card.stop()
                card.stop()
                self.assertIsNone(card.process)
                if outcome == "confirmed":
                    self.assertTrue(card.output_released)
                    self.assertIsNone(card._session_file)
                    channel.send(publish, 0)
                    publish.assert_called_once_with()
                else:
                    self.assertFalse(card.output_released)
                    self.assertEqual(card.dispatch("start", args)["error"], "arm_stop_unconfirmed")
                    with self.assertRaisesRegex(ValueError, "arm_output_busy"):
                        channel.send(publish, 0)
                    publish.assert_not_called()
                    card.player.set_running.assert_called_once_with(False)
            finally:
                channel.stop()
                card.stop()
                if card._session_file is not None:
                    card._session_file.close()

    def test_unconfirmed_stop_keeps_other_writers_out_after_reap(self):
        self.exercise("unconfirmed")

    def test_coordinator_disconnect_keeps_other_writers_out_after_reap(self):
        self.exercise("disconnect")

    def test_confirmed_stop_allows_another_writer(self):
        self.exercise("confirmed")


class PlayerHandoffTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.path = str(Path(tmp.name) / "arms.lock")
        self.card = TeleopProcessCard({"default_mode": "live", "arm_output_lock": self.path}, mdu="192.0.2.23")
        self.player = "active"
        self.operations = []
        self.done = threading.Event()
        self.released = True
        self.card._spawn = self.spawn
        self.card._rpc = Mock(side_effect=self.rpc)
        self.card._signal_group = Mock()
        for name, method in [
                ("teleop_motion_player._probe", lambda host: self.player),
                ("teleop_motion_player._request", self.request),
                ("teleop_process.acp_notify", lambda *args, **kwargs: self.done.set())]:
            mock = patch("agibot.A3." + name, side_effect=method)
            mock.start()
            self.addCleanup(mock.stop)
        self.addCleanup(self._close_card)

    def _close_card(self):
        self.card.stop()
        if self.card._session_file is not None:
            self.card._session_file.close()

    def spawn(self):
        self.card.process = Mock(pid=11, poll=Mock(return_value=None))
        self.card.epoch = "test_epoch"

    def request(self, action, host):
        self.assertEqual(host, "192.0.2.23")
        self.operations.append(action)
        self.player = {"start_app": "active", "stop_app": "closed"}[action]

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
            self.assertEqual(self.player, "closed")
        return {"state": "ready", "mode": "live"}

    def start(self, player=None):
        if player is not None:
            self.player = player
        return self.card.dispatch("start", {"input_topic": "/teleop/command"})

    def play(self):
        self.done.clear()
        result = self.card.teaching("play", "test_epoch", filename="file", execute=True, expected_checksum="bound")
        self.assertEqual(result["state"], "running", result)
        self.card.response_sent(result["action_id"])
        self.assertTrue(self.done.wait(2.))
        return self.card.dispatch("action_status", {"action_id": result["action_id"]})

    def test_boot_unwired_start_status_and_idle_shutdown_leave_other_projects_alone(self):
        for state in ("active", "unknown", "closed"):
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

    def test_unconfigured_or_invalid_live_target_fails_before_handoff(self):
        for host in (None, "", 1, "127.0.0.1", "0.0.0.0", "224.0.0.1", "mdu", "1.2.3.4 -oProxyCommand=x"):
            card = TeleopProcessCard({"default_mode": "live"}, lock_path=self.path, mdu=host)
            with patch("agibot.A3.teleop_motion_player._probe") as probe, patch.object(card, "_spawn") as spawn:
                result = card.dispatch("start", {"input_topic": "/teleop/command"})
                self.assertEqual(result["error"], "invalid_rpc_mdu")
                spawn.assert_not_called()
                probe.assert_not_called()
        self.assertFalse(self.operations)

    def test_deployment_mode_is_exact_and_overrides_explicit_yaml(self):
        for yaml_mode, override, expected in (("live", "", "preview"), ("live", "preview", "preview"),
                                               ("live", "LIVE", "preview"), ("preview", "live", "live")):
            with self.subTest(mode=override), patch.dict("os.environ", A3_TELEOP_MODE=override):
                card = TeleopProcessCard({"default_mode": yaml_mode}, mdu="192.0.2.23")
                self.assertEqual(card.info()["mode"], expected)
                with patch("agibot.A3.teleop_process.subprocess.Popen", side_effect=OSError("mock")) as spawn:
                    with self.assertRaisesRegex(OSError, "mock"):
                        card._spawn()
                    self.assertEqual(spawn.call_args.kwargs["env"]["A3_TELEOP_MODE"], expected)
                self.assertEqual(TeleopPreviewCard().default_mode, expected)

    def test_retired_internal_variable_cannot_enable_direct_card(self):
        with patch.dict(os.environ, A3_TELEOP_DEFAULT_MODE="live"):
            os.environ.pop("A3_TELEOP_MODE", None)
            self.assertEqual(TeleopPreviewCard().default_mode, "preview")

    def test_coordinator_target_is_from_config_not_inherited_environment(self):
        for mode, expected in (("live", "192.0.2.23"), ("preview", None)):
            card = TeleopProcessCard({"default_mode": mode}, mdu="192.0.2.23", command=["test"])
            with self.subTest(mode=mode), patch.dict("os.environ", A3_TELEOP_MDU="192.0.2.99"), \
                    patch("agibot.A3.teleop_process.subprocess.Popen", side_effect=OSError("mock")) as spawn:
                with self.assertRaisesRegex(OSError, "mock"):
                    card._spawn()
                self.assertEqual(spawn.call_args.kwargs["env"].get("A3_TELEOP_MDU"), expected)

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

    def test_closed_port_needs_a_fresh_stop_receipt_only_on_first_start(self):
        self.assertEqual(self.start("closed")["state"], "ready")
        args = {"input_topic": "/teleop/command", "_stop_ack_mdu": "192.0.2.23"}
        self.assertEqual(self.card.dispatch("start", args)["state"], "ready")
        first, repeat = self.card._rpc.call_args_list
        self.assertEqual(first.args[1]["_stop_ack_mdu"], self.card.player.host)
        self.assertNotIn("_stop_ack_mdu", repeat.args[1])
        self.assertEqual(self.operations, ["stop_app"])
        self.card.stop()
        self.assertEqual(self.operations, ["stop_app", "start_app"])

    def test_closed_port_with_rejected_stop_cannot_start_or_turn_on_an_idle_player(self):
        with patch("agibot.A3.teleop_motion_player._request", side_effect=RuntimeError("rejected")) as req, \
                patch.object(self.card, "_spawn") as spawn:
            self.assertEqual(self.start("closed")["error"], "motion_player_stop_app_failed")
            self.card.stop()
            req.assert_called_once_with("stop_app", self.card.player.host)
            spawn.assert_not_called()
            self.card._rpc.assert_not_called()
            self.assertFalse(self.card.player.restart_pending)

    def test_unreachable_player_is_neither_stopped_nor_started(self):
        self.assertEqual(self.start("unknown")["error"], "motion_player_status_unverifiable")
        self.card.stop()
        self.assertFalse(self.operations)
        self.card._rpc.assert_not_called()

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

    def _fail_start(self, *, output_active):
        self.card._rpc.side_effect = [{"state": "error", "error": "bridge_failed", "output_active": output_active}]
        self.assertEqual(self.start()["error"], "bridge_failed")
        self.card.stop()

    def test_failed_start_only_rolls_back_a_player_this_attempt_stopped(self):
        for state, operations in (("active", ["stop_app", "start_app"]), ("closed", ["stop_app"])):
            self.operations.clear()
            self.player = state
            self._fail_start(output_active=False)
            self.assertEqual(self.operations, operations)
            self.assertIsNone(self.card.process)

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

    def test_unconfirmed_stop_blocks_service_restart_even_after_repeated_stop(self):
        self.start(player="closed")
        self.released = False
        action = self.play()
        self.assertEqual(action["status"], "error")
        self.assertEqual(action["result"]["reason"], "arm_stop_unconfirmed")
        self.card.stop()
        self.card.stop()
        self.assertFalse(self.card.output_released)
        self.assertEqual(self.operations, ["stop_app"])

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
