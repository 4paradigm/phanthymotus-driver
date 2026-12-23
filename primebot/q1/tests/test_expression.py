"""No hardware playback in these tests."""
import sys
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

Q1_DIR = Path(__file__).resolve().parents[1]
REPO_ROOT = Path(__file__).resolve().parents[3]
for path in (Q1_DIR, REPO_ROOT):
    if str(path) not in sys.path:
        sys.path.insert(0, str(path))

from screen_player import ScreenPlayer
from expression import (EMOTIONS, ExpressionCard, interpret_response,
                        playback_spec)


class ExpressionContracts(unittest.TestCase):
    def test_catalog_and_single_play_request(self):
        self.assertEqual(len(EMOTIONS), 33)
        for name, number in EMOTIONS.items():
            spec = playback_spec("play", {"emotion": name})
            self.assertEqual(spec["emotion_ids"], [number])
            self.assertEqual(spec["loop_count"], 1)
            self.assertEqual(spec["priority"], 0)
            self.assertEqual(spec["type"], "emotion")
            self.assertEqual(spec["file_paths"], [])

    def test_reset_means_calm_not_device_reset(self):
        self.assertEqual(playback_spec("reset", {})["emotion_ids"], [3001])
        self.assertEqual(playback_spec("reset", {})["emotion"], "calm")

    def test_invalid_selection_rejected_before_transport(self):
        for value in (None, "", "跳舞", "开心", 3001, [], {}):
            with self.assertRaises(ValueError):
                playback_spec("play", {"emotion": value})

    def card(self):
        screen = ScreenPlayer(93)
        self.addCleanup(screen.stop)
        screen._request = Mock(return_value={"state": "accepted"})
        return ExpressionCard(screen)

    def test_prefix_matches_tool_name(self):
        self.assertEqual(ExpressionCard.PREFIX, "expression")

    def test_lifecycle_does_not_call_robot(self):
        card = self.card()
        self.assertEqual(card.dispatch("start", {})["state"], "ready")
        self.assertEqual(card.dispatch("stop", {})["state"], "idle")
        for action in ("start", "stop"):
            self.assertFalse(card.dispatch(action, {})["request_sent"])
        card.screen._request.assert_not_called()

    def test_expression_only_bundle_stops_its_worker_once(self):
        from common.vendor_runtime import DriverBundle

        card = self.card()
        bundle = DriverBundle([card])
        with patch.object(card.screen, "worker", pid=None) as worker:
            worker.start.side_effect = lambda: setattr(worker, "pid", 17)
            worker.is_alive.return_value = False
            bundle.start_all()
            card.dispatch("stop", {})
            worker.join.assert_not_called()
            bundle.stop_all()
            bundle.stop_all()
            worker.start.assert_called_once_with()
            worker.join.assert_called_once_with(timeout=3)
            worker.terminate.assert_not_called()
        self.assertTrue(card.screen.stopping.is_set())
        self.assertTrue(card.screen.channel.closed)
        self.assertTrue(card.screen.child.closed)
        card.screen._request.assert_not_called()

    def test_no_false_async_completion(self):
        card = self.card()
        schema = card.get_tool()["inputSchema"]
        self.assertNotIn("x-completion", schema)
        # Acceptance is reported synchronously and never claims completion.
        result = card.dispatch("play", {"emotion": "happy"})
        self.assertEqual(result["state"], "accepted")
        self.assertIsNone(result.get("playback_completed"))
        card.screen._request.assert_called_once_with("play", {"emotion": "happy"})

    def test_play_and_info_use_separate_operations(self):
        card = self.card()
        card.dispatch("info", {})
        card.screen._request.assert_called_once_with("info", {})
        card.screen._request.reset_mock()
        card.dispatch("reset", {})
        card.screen._request.assert_called_once_with("reset", {})

    def test_busy_and_closed_do_not_send(self):
        card = self.card()
        card.screen.lock.acquire()
        self.assertEqual(card.dispatch("reset", {})["state"], "busy")
        card.screen.lock.release()
        card.stop()
        self.assertEqual(card.dispatch("reset", {})["state"], "error")
        card.screen._request.assert_not_called()

    def test_dead_worker_reports_error_without_sending(self):
        card = self.card()
        screen = card.screen
        del screen._request
        with patch.object(screen.worker, "is_alive", return_value=True), \
                patch.object(screen.channel, "send", side_effect=BrokenPipeError("closed")):
            result = card.dispatch("info", {})
        self.assertEqual(result["state"], "error")
        self.assertFalse(result["request_sent"])
        self.assertEqual(result["emotions"], EMOTIONS)

    def test_info_preserves_catalog_and_cannot_expose_media_actions(self):
        card = self.card()
        card.screen._request.return_value = {"service_ready": False, "state": "warming", "request_sent": False}
        info = card.dispatch("info", {})
        self.assertEqual(info["emotions"], EMOTIONS)
        self.assertNotIn("speech_effect", info)
        self.assertNotIn("last_request", info)
        for action in ("play_video", "play_effect", "effect", "show_image"):
            self.assertIsNone(card.dispatch(action, {}))
        with self.assertRaises(ValueError):
            card.dispatch("play", {"emotion": "invalid"})
        card.screen._request.assert_called_once_with("info", {})

    def test_both_response_codes_required_and_no_false_completion(self):
        spec = playback_spec("play", {"emotion": "happy"})
        self.assertTrue(interpret_response(0, 1, "", spec)["accepted"])
        for code, status in [(1, 1), (0, 2), (0, 0)]:
            result = interpret_response(code, status, "拒绝", spec)
            self.assertFalse(result["accepted"])
            self.assertIsNone(result["playback_completed"])


if __name__ == "__main__":
    unittest.main()
