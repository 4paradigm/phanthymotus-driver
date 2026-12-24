"""No hardware playback in these tests."""
import sys
import threading
import unittest
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import Mock

Q1_DIR = Path(__file__).resolve().parents[1]
REPO_ROOT = Path(__file__).resolve().parents[3]
for path in (Q1_DIR, REPO_ROOT):
    if str(path) not in sys.path:
        sys.path.insert(0, str(path))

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
        card = ExpressionCard.__new__(ExpressionCard)
        card.lifecycle_hooks = False
        card.lock = threading.Lock()
        card.io_lock = threading.Lock()
        card.closed = threading.Event()
        card._request = Mock(return_value={"state": "accepted"})
        card.worker = NS(pid=None, is_alive=lambda: False)
        card.stopping = NS(set=lambda: None)
        card.channel = NS(close=lambda: None, closed=False)
        card.child = NS(close=lambda: None)
        card.counter = 0
        return card

    def test_prefix_matches_tool_name(self):
        self.assertEqual(ExpressionCard.PREFIX, "expression")

    def test_lifecycle_does_not_call_robot(self):
        card = self.card()
        self.assertEqual(card.dispatch("start", {})["state"], "ready")
        self.assertEqual(card.dispatch("stop", {})["state"], "idle")
        for action in ("start", "stop"):
            self.assertFalse(card.dispatch(action, {})["request_sent"])
        card._request.assert_not_called()

    def test_no_false_async_completion(self):
        card = self.card()
        schema = card.get_tool()["inputSchema"]
        self.assertNotIn("x-completion", schema)
        # Acceptance is reported synchronously and never claims completion.
        result = card.dispatch("play", {"emotion": "happy"})
        self.assertEqual(result["state"], "accepted")
        self.assertIsNone(result.get("playback_completed"))
        card._request.assert_called_once_with("play", {"emotion": "happy"})

    def test_play_and_info_use_separate_operations(self):
        card = self.card()
        card.dispatch("info", {})
        card._request.assert_called_once_with("info", {})
        card._request.reset_mock()
        card.dispatch("reset", {})
        card._request.assert_called_once_with("reset", {})

    def test_busy_and_closed_do_not_send(self):
        card = self.card()
        card.lock.acquire()
        self.assertEqual(card.dispatch("reset", {})["state"], "busy")
        card.lock.release()
        card.stop()
        self.assertEqual(card.dispatch("reset", {})["state"], "error")
        card._request.assert_not_called()

    def test_dead_worker_reports_error_without_sending(self):
        card = self.card()
        card.worker = NS(pid=None, is_alive=lambda: True)
        card.channel = NS(close=lambda: None, closed=False)
        card.channel.send = Mock(side_effect=BrokenPipeError("closed"))
        card._request = ExpressionCard._request.__get__(card)
        result = card.dispatch("info", {})
        self.assertEqual(result["state"], "error")
        self.assertFalse(result["request_sent"])

    def test_both_response_codes_required_and_no_false_completion(self):
        spec = playback_spec("play", {"emotion": "happy"})
        self.assertTrue(interpret_response(0, 1, "", spec)["accepted"])
        for code, status in [(1, 1), (0, 2), (0, 0)]:
            result = interpret_response(code, status, "拒绝", spec)
            self.assertFalse(result["accepted"])
            self.assertIsNone(result["playback_completed"])

    def test_lifecycle_hooks_map_to_valid_screen_emotions_only(self):
        card = self.card()
        self.assertNotIn("x-hooks", card.get_tool()["inputSchema"])
        # The description only advertises hooks on the path where x-hooks exists.
        self.assertNotIn("hook", card.get_tool()["description"])
        card.lifecycle_hooks = True
        schema = card.get_tool()["inputSchema"]
        self.assertIn("hook", card.get_tool()["description"])
        hooks = schema["x-hooks"]
        self.assertEqual(hooks, {
            "on_kws_wakeup": {"action": "play", "params": {"emotion": "listening"}},
            "on_hearing": {"action": "play", "params": {"emotion": "listening"}},
            "on_thinking": {"action": "play", "params": {"emotion": "thinking"}},
            "on_speaking": {"action": "play", "params": {"emotion": "speaking"}},
            "on_idle": {"action": "reset", "params": {}},
            "on_error": {"action": "play", "params": {"emotion": "confused"}},
        })
        for binding in hooks.values():
            spec = playback_spec(binding["action"], binding["params"])
            self.assertIn(spec["emotion"], EMOTIONS)

    def test_settings_opt_in_is_strict_boolean(self):
        # The constructor parses the settings dict directly (no from_config);
        # only a literal YAML true may enable the hooks.
        for value, expected in ((True, True), (False, False), ("true", False),
                                (1, False), (None, False), ({}, False)):
            with self.subTest(value=value):
                card = ExpressionCard(17, {"lifecycle_hooks": value})
                self.assertIs(card.lifecycle_hooks, expected)
                card.stop()


if __name__ == "__main__":
    unittest.main()
