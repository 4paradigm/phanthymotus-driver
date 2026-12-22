"""Offline checks for screen_media's own PlayEmotion worker and hook settings."""
import os
from pathlib import Path
import subprocess
import sys
import unittest
from unittest.mock import Mock, patch

Q1 = Path(__file__).resolve().parents[1]
if str(Q1) not in sys.path:
    sys.path.insert(0, str(Q1))

from expression import REPLY_TIMEOUT
from screen_player import STOP_REPLY_TIMEOUT, ScreenPlayer, playback_spec, speaking_requests


class ScreenPlayerContracts(unittest.TestCase):
    def test_import_from_repo_and_driver_without_path_overrides(self):
        # Ignore PYTHONPATH, site packages and other tests' sys.path edits.
        for cwd, prefix in ((Q1.parents[1], "from primebot.q1 "), (Q1, "")):
            with self.subTest(cwd=cwd):
                code = (
                    "import sys\n"
                    "paths = sys.path.copy()\n"
                    f"{prefix}import expression, screen_player, speech_face\n"
                    "assert screen_player.SpeakingArbiter is speech_face.SpeakingArbiter\n"
                    "assert screen_player.expression is expression\n"
                    "assert sys.path == paths\n"
                )
                subprocess.run([sys.executable.strip(), "-ESB", "-c", code], cwd=cwd, check=True, timeout=10)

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

    def test_shutdown_reply_budget_includes_send_and_caps_poll(self):
        for timeout, expected in ((None, .3 + REPLY_TIMEOUT),
                                  (STOP_REPLY_TIMEOUT, STOP_REPLY_TIMEOUT)):
            with self.subTest(reply_timeout=timeout):
                player = ScreenPlayer(93)
                self.addCleanup(player.stop)
                elapsed = [0.0]

                def send(_):
                    elapsed[0] += .3

                def poll(wait):
                    elapsed[0] += wait
                    return False

                with player.lock, patch.object(player.worker, "is_alive", return_value=True), \
                        patch.object(player, "channel") as channel, \
                        patch("screen_player.time.monotonic", side_effect=lambda: elapsed[0]):
                    channel.send.side_effect = send
                    channel.poll.side_effect = poll
                    reply = player._request("reset", {}, reply_timeout=timeout)
                self.assertEqual(reply["state"], "unknown")
                self.assertAlmostEqual(elapsed[0], expected)
                channel.send.assert_called_once()
                channel.recv.assert_not_called()

    def test_shutdown_release_exception_logs_its_type_and_still_closes(self):
        player = ScreenPlayer(93)
        player.speech_effect = Mock()
        player.speech_effect.stop_canvas.side_effect = RuntimeError("sensitive error message")
        with patch("builtins.print") as log:
            player.stop()
        log.assert_called_once_with("[screen_media] speech release during shutdown failed: RuntimeError", flush=True)
        self.assertTrue(player.closed.is_set())


if __name__ == "__main__":
    unittest.main()
