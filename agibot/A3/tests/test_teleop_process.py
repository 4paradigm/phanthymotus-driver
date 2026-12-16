"""Control and Teaching share a coordinator but have separate replay arguments."""
from pathlib import Path
import sys
import unittest
from unittest.mock import Mock

sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
from agibot.A3.teleop_process import TeleopProcessCard


class ProcessCardTests(unittest.TestCase):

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

    def test_control_play_without_explicit_true_never_calls_coordinator(self):
        card = self._mock_session()
        for extra in ({}, {"execute": False}, {"execute": None}, {"execute": 1}, {"execute": "true"}):
            with self.subTest(extra=extra):
                result = card.dispatch("play", {"filename": "a", **extra})
                self.assertEqual(result["error"], "user_confirmation_required")
        card._rpc.assert_not_called()
        self.assertIsNone(card.last_action)

    def test_confirmed_control_play_never_forwards_teaching_arguments(self):
        card = self._mock_session(reply={"state": "running"})
        args = {"filename": "a", "execute": True}
        for speed in (.5, 2.):
            self.assertEqual(card.dispatch("play", dict(args, speed_scale=speed))["error"],
                             "use_teaching_for_speed_scale")
        card._rpc.assert_not_called()
        result = card.dispatch("play", dict(args, expected_mapping="hidden", expected_checksum="old"))
        card._rpc.assert_called_once_with("play", args, 25.)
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
