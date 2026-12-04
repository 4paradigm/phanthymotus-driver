"""No hardware playback in these tests."""
import sys
import threading
import unittest
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import Mock, patch

from expression import (EMOTIONS, ExpressionCard, completion_payload,
                        interpret_response, playback_spec)

REPO_ROOT = Path(__file__).resolve().parents[3]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))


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

    def test_invalid_selection_rejected_before_transport(self):
        for value in (None, "", "跳舞", 3001, [], {}):
            with self.assertRaises(ValueError):
                playback_spec("play", {"emotion": value})

    def card(self):
        card = ExpressionCard.__new__(ExpressionCard)
        card.lock = threading.Lock()
        card.io_lock = threading.Lock()
        card.closed = threading.Event()
        card._request = Mock(return_value={"state": "accepted"})
        card.worker = NS(pid=None, is_alive=lambda: False)
        card.stopping = NS(set=lambda: None)
        card.channel = NS(close=lambda: None, closed=False)
        card.child = NS(close=lambda: None)
        card.latest = {}
        card.counter = 0
        card.pending = None
        card.thread = None
        return card

    def test_lifecycle_does_not_call_robot(self):
        card = self.card()
        self.assertEqual(card.dispatch("start", {})["state"], "ready")
        self.assertEqual(card.dispatch("stop", {})["state"], "idle")
        for action in ("start", "stop"):
            self.assertFalse(card.dispatch(action, {})["request_sent"])
        card._request.assert_not_called()

    def test_declares_async_completion_with_action_ids(self):
        card = self.card()
        schema = card.get_tool()["inputSchema"]
        self.assertEqual(schema["x-completion"],
                         {"actions": ["play", "reset"], "timeout": 20})
        with patch("expression.notify_completion") as notify:
            result = card.dispatch("play", {"emotion": "开心"})
            self.assertEqual(result["status"], "executing")
            self.assertTrue(result["action_id"])
            card.thread.join(2)
        notify.assert_called_once()
        body = notify.call_args[0][0]
        self.assertEqual(body["action_id"], result["action_id"])
        self.assertEqual(body["tool"], "expression")
        self.assertEqual(body["status"], "completed")

    def test_completion_payload_maps_failures_to_error(self):
        for state in ("rejected", "unknown", "error", "busy"):
            body = completion_payload("abc", {"state": state})
            self.assertEqual(body["status"], "error")
            self.assertEqual(body["action_id"], "abc")
        self.assertEqual(completion_payload("abc", {"state": "accepted"})["status"], "completed")

    def test_info_stays_synchronous(self):
        card = self.card()
        card.dispatch("info", {})
        card._request.assert_called_once_with("info", {})

    def test_play_is_busy_while_pending_and_closed_rejects(self):
        card = self.card()
        card.pending = "running"
        self.assertEqual(card.dispatch("play", {"emotion": "开心"})["state"], "busy")
        self.assertEqual(card.dispatch("info", {})["state"], "busy")
        card.pending = None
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
        spec = playback_spec("play", {"emotion": "开心"})
        self.assertTrue(interpret_response(0, 1, "", spec)["accepted"])
        for code, status in [(1, 1), (0, 2), (0, 0)]:
            result = interpret_response(code, status, "拒绝", spec)
            self.assertFalse(result["accepted"])
            self.assertIsNone(result["playback_completed"])


if __name__ == "__main__":
    unittest.main()
