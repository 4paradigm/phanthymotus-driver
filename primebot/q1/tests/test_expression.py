"""No hardware playback in these tests."""
import os
import subprocess
import sys
import threading
import unittest
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import Mock, patch

from primebot.q1.expression import (EMOTIONS, REPLY_TIMEOUT, STOP_REPLY_TIMEOUT, ExpressionCard,
                                    interpret_response, playback_spec, speaking_requests)


class ExpressionContracts(unittest.TestCase):
    def test_import_from_repo_and_driver_without_path_overrides(self):
        q1 = Path(__file__).resolve().parents[1]
        # Some Windows Python launchers leave a line ending in sys.executable.
        python = sys.executable.rstrip("\r\n")
        # Ignore PYTHONPATH, site packages and other tests' sys.path edits.
        for cwd, prefix in ((q1.parents[1], "from primebot.q1 "), (q1, "")):
            with self.subTest(cwd=cwd):
                code = (
                    "import sys\n"
                    "paths = sys.path.copy()\n"
                    f"{prefix}import expression, speech_face\n"
                    "assert expression.SpeakingArbiter is speech_face.SpeakingArbiter\n"
                    "assert sys.path == paths\n"
                )
                subprocess.run([python, "-ESB", "-c", code], cwd=cwd, check=True, timeout=10)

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

    def test_deployment_can_enable_speaking_without_rebuilding_config(self):
        with patch.dict(os.environ, {"Q1_SPEAKING_EMOTION": "speaking"}, clear=True):
            speaking, idle = speaking_requests({})
        self.assertEqual(playback_spec(*speaking)["emotion_ids"], [3027])
        self.assertEqual(playback_spec(*speaking)["loop_count"], 0)
        self.assertEqual(playback_spec(*idle)["emotion_ids"], [3001])

    def test_deployment_custom_assets_and_strict_value_validation(self):
        config = {"effects": {"on_speaking": {"emotion": "speaking"}}}
        env = {"Q1_SPEAKING_E_PATH": "/opt/face/speaking.mp4", "Q1_SPEAKING_REPEAT": "0",
               "Q1_SPEAKING_IDLE_E_PATH": "/opt/face/idle.mp4", "Q1_SPEAKING_IDLE_HOLD": "true"}
        with patch.dict(os.environ, env, clear=True):
            speaking, idle = speaking_requests(config)
        self.assertEqual(playback_spec(*speaking)["file_paths"], ["/opt/face/speaking.mp4"])
        self.assertEqual(playback_spec(*speaking)["loop_count"], 0)
        self.assertEqual(playback_spec(*idle)["loop_count"], 0)
        for invalid in ({"Q1_SPEAKING_EMOTION": "speaking", "Q1_SPEAKING_REPEAT": "invalid"},
                        {"Q1_SPEAKING_EMOTION": "speaking", "Q1_SPEAKING_REPEAT": "3"},
                        {"Q1_SPEAKING_EMOTION": "speaking", "Q1_SPEAKING_E_PATH": "/opt/a.mp4"},
                        {"Q1_SPEAKING_EMOTION": "speaking", "Q1_SPEAKING_IDLE_HOLD": "1"}):
            with self.subTest(env=invalid), patch.dict(os.environ, invalid, clear=True):
                with self.assertRaises(ValueError):
                    speaking_requests({})

    def card(self):
        card = ExpressionCard.__new__(ExpressionCard)
        card.lock = threading.Lock()
        card.closed = threading.Event()
        card._request = Mock(return_value={"state": "accepted"})
        card.worker = NS(pid=None, is_alive=lambda: False)
        card.stopping = NS(set=lambda: None)
        card.channel = NS(close=lambda: None, closed=False)
        card.child = NS(close=lambda: None)
        card.counter = 0
        card.last_request = None
        card.speech_effect = None
        card.speech_error = None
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

    def test_shutdown_reply_budget_includes_send_and_caps_poll(self):
        for timeout, expected in ((None, .3 + REPLY_TIMEOUT),
                                  (STOP_REPLY_TIMEOUT, STOP_REPLY_TIMEOUT)):
            with self.subTest(reply_timeout=timeout):
                card = self.card()
                card.worker = NS(pid=None, is_alive=lambda: True)
                card.channel = Mock()
                elapsed = [0.0]

                def send(_):
                    elapsed[0] += .3

                def poll(wait):
                    elapsed[0] += wait
                    return False

                card.channel.send.side_effect = send
                card.channel.poll.side_effect = poll
                card._request = ExpressionCard._request.__get__(card)
                with card.lock, patch("primebot.q1.expression.time.monotonic", side_effect=lambda: elapsed[0]):
                    reply = card._request("reset", {}, reply_timeout=timeout)
                self.assertEqual(reply["state"], "unknown")
                self.assertAlmostEqual(elapsed[0], expected)
                card.channel.send.assert_called_once()
                card.channel.recv.assert_not_called()

    def test_shutdown_release_exception_logs_its_type_and_still_closes(self):
        card = self.card()
        card.speech_effect = Mock()
        card.speech_effect.stop_canvas.side_effect = RuntimeError("sensitive error message")
        with patch("builtins.print") as log:
            card.stop()
        log.assert_called_once_with("[expression] speech release during shutdown failed: RuntimeError", flush=True)
        self.assertTrue(card.closed.is_set())

    def test_both_response_codes_required_and_no_false_completion(self):
        spec = playback_spec("play", {"emotion": "happy"})
        self.assertTrue(interpret_response(0, 1, "", spec)["accepted"])
        for code, status in [(1, 1), (0, 2), (0, 0)]:
            result = interpret_response(code, status, "拒绝", spec)
            self.assertFalse(result["accepted"])
            self.assertIsNone(result["playback_completed"])


if __name__ == "__main__":
    unittest.main()
