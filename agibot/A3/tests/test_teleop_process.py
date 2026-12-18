"""Control and Teaching share replay speed validation and keep session arguments separate."""
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import sys
import tempfile
import threading
import unittest
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
from agibot.A3.teleop_process import TeleopProcessCard


class ProcessCardTests(unittest.TestCase):

    @patch.dict("os.environ", A3_TELEOP_MDU_HOST="10.42.10.90")
    def test_coordinator_inherits_only_driver_mdu_not_environment_or_canvas(self):
        card = TeleopProcessCard(mdu_host="172.16.0.12")
        with patch("agibot.A3.teleop_process.subprocess.Popen", side_effect=OSError("mock_spawn")) as spawn:
            result = card.dispatch("start", {"input_topic": "/teleop/command", "mdu_host": "10.42.10.99"})
        self.assertEqual(result["error"], "mock_spawn")
        self.assertEqual(spawn.call_args.kwargs["env"]["A3_TELEOP_MDU_HOST"], "172.16.0.12")

    def _mock_session(self, epoch=None, reply=None):
        card = TeleopProcessCard()
        card.process, card.epoch = Mock(), epoch
        card._rpc = Mock(return_value=reply)
        if reply:
            card._monitor_replay = Mock()
        return card

    def test_removed_actions_cannot_reach_a_live_session(self):
        card = self._mock_session("current")
        card.last_action = {"action_id": "clip", "status": "running"}
        for action in ("set_speed", "speed_info", "player_status", "motion_player", "player_start", "player_stop"):
            result = card.dispatch(action, {"execute": True, "speed_scale": .5})
            self.assertEqual(result["error"], "unsupported_preview_action")
            with self.assertRaisesRegex(ValueError, "unsupported_teaching_action"):
                card.teaching(action, "current", action_id="clip")
        card._rpc.assert_not_called()
        self.assertEqual(card.last_action, {"action_id": "clip", "status": "running"})

    def test_autosave_metadata_follows_rename_overwrite_and_delete(self):
        first, second = ("a3-" + digit * 32 + ".json" for digit in ("1", "2"))
        saved = {"filename": first, "complete": True, "frames": 5}
        card = self._mock_session("current", {"last_recording": saved})
        card.process.poll.return_value = None
        with tempfile.TemporaryDirectory() as folder:
            card.store.directory = Path(folder)
            for name in (first, second):
                (card.store.directory / name).write_text("fixture")
            self.assertEqual(card.info()["last_recording"], saved)
            with card.recording_operation() as edit:
                target = edit(saved, card.store.identity(first), name="挥手")
            self.assertEqual(card.info()["last_recording"]["filename"], target)
            # Even if the worker still knows the target, its old frame count is stale.
            card._rpc.return_value = {"last_recording": dict(saved, filename=target)}
            with card.recording_operation() as edit:
                edit({"filename": second, "frames": 8, "duration_s": .07}, card.store.identity(second),
                     replace={"target": target, "identity": card.store.identity(target)})
            self.assertEqual(card.info()["last_recording"]["frames"], 8)
            with card.recording_operation() as edit:
                edit({"filename": target}, card.store.identity(target), delete=True)
            self.assertIsNone(card.info()["last_recording"])

    def test_teaching_operation_can_reenter_the_request_gate(self):
        card = self._mock_session("current", {"ready": True})
        with card.recording_operation():
            self.assertTrue(card.teaching("start_difference", "current", filename="clip")["ready"])

    def test_slow_overwrite_allows_status_and_stop_but_cancels_queued_record_and_play(self):
        card = self._mock_session("current", {"state": "idle", "released": True})
        card.process.poll.return_value = None
        card._signal_group = Mock()
        card.last_action = {"action_id": "previous", "status": "completed"}
        card.last_recording = {"filename": "target", "frames": 5}
        clip = {"filename": "source", "frames": 8, "duration_s": .07}
        entered, release, waiting = threading.Event(), threading.Event(), threading.Event()
        lock = card.recording_lock

        def acquire():
            if not lock.acquire(blocking=False):
                waiting.set()
                lock.acquire()

        def overwrite(*args):
            entered.set()
            self.assertTrue(release.wait(8.))
            return "target"

        def edit_file():
            with card.recording_operation() as edit:
                return edit(clip, "source-id", replace={"target": "target", "identity": "target-id"})

        with patch.object(card.store, "overwrite", side_effect=overwrite) as write, \
                patch.object(card, "recording_lock") as gate, ThreadPoolExecutor(max_workers=4) as pool:
            gate.__enter__.side_effect = acquire
            gate.__exit__.side_effect = lambda *args: lock.release()
            editing = pool.submit(edit_file)
            try:
                self.assertTrue(entered.wait(2.))
                queued = []
                for action in ("record_start", "play"):
                    waiting.clear()
                    queued.append(pool.submit(card.dispatch, action, {"filename": "target", "execute": True}))
                    self.assertTrue(waiting.wait(2.))
                info = pool.submit(card.info).result(2.)
                self.assertEqual(info["last_recording"]["frames"], 5)
                previous = pool.submit(card.dispatch, "action_status", {"action_id": "previous"}).result(2.)
                self.assertEqual(previous["status"], "completed")
                self.assertEqual(pool.submit(card.stop_teaching).result(2.)["state"], "idle")
            finally:
                release.set()
            self.assertEqual(editing.result(2.), "target")
            write.assert_called_once_with("source", "target", "source-id", "target-id")
            self.assertEqual(card.last_recording["frames"], 8)
            for request in queued:
                self.assertEqual(request.result(2.)["error"], "coordinator_request_cancelled")
            self.assertEqual([call.args[0] for call in card._rpc.call_args_list], ["info", "stop"])

    def test_control_play_without_explicit_true_never_calls_coordinator(self):
        card = self._mock_session()
        for extra in ({}, {"speed_scale": 2.}, {"execute": False}, {"execute": None}, {"execute": 1}, {"execute": "true"}):
            with self.subTest(extra=extra):
                result = card.dispatch("play", {"filename": "a", **extra})
                self.assertEqual(result["error"], "user_confirmation_required")
        card._rpc.assert_not_called()
        self.assertIsNone(card.last_action)

    def test_control_speed_validation_applies_only_to_play(self):
        card = self._mock_session(reply={"ready": True})
        for speed in (True, None, "1", .49, 2.01, float("nan"), float("inf")):
            with self.subTest(speed=speed):
                result = card.dispatch("play", {"filename": "a", "execute": True, "speed_scale": speed})
                self.assertEqual(result["error"], "invalid_speed_scale")
        card._rpc.assert_not_called()
        card.dispatch("start_difference", {"filename": "a", "speed_scale": "stale"})
        card._rpc.assert_called_once_with("start_difference", {"filename": "a"}, 25.)

    def test_confirmed_control_play_forwards_speed_without_teaching_arguments(self):
        for options, applied in (({}, 1.), ({"speed_scale": .5}, .5), ({"speed_scale": 2.}, 1.25)):
            with self.subTest(options=options):
                args = {"filename": "a", "execute": True, **options}
                speed = {"speed_scale": applied, "requested_speed_scale": options.get("speed_scale", 1.)}
                card = self._mock_session(reply={"state": "running", "speed": speed})
                result = card.dispatch("play", dict(args, expected_mapping="hidden", expected_checksum="old"))
                card._rpc.assert_called_once_with("play", args, 25.)
                self.assertEqual(result["speed_scale"], applied)
                self.assertEqual(result["requested_speed_scale"], speed["requested_speed_scale"])
                self.assertEqual(result["action_id"], card.last_action["action_id"])
                card.response_sent(result["action_id"])

    def test_teaching_play_forwards_only_confirmed_valid_speed_and_reports_applied_limit(self):
        args = {"filename": "a", "speed_scale": 2.}
        speed = {"speed_scale": 1.25, "requested_speed_scale": 2.}
        card = self._mock_session("current", reply={"state": "running", "speed": speed})
        self.assertEqual(card.teaching("play", "current", **args)["error"], "user_confirmation_required")
        self.assertEqual(card.teaching("play", "current", filename="a", execute=True, speed_scale=float("nan"))["error"],
                         "invalid_speed_scale")
        card._rpc.assert_not_called()
        result = card.teaching("play", "current", execute=True, **args)
        card._rpc.assert_called_once_with("play", dict(args, execute=True), 25.)
        self.assertEqual(result["speed_scale"], 1.25)
        self.assertEqual(result["requested_speed_scale"], 2.)
        self.assertEqual(result["action_id"], card.last_action["action_id"])
        card.response_sent(result["action_id"])


if __name__ == "__main__":
    unittest.main()
