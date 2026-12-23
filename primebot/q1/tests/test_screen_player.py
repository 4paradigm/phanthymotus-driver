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
from screen_player import STOP_REPLY_TIMEOUT, ScreenPlayer, playback_spec, effect_requests


class ScreenPlayerContracts(unittest.TestCase):
    def test_bundle_warms_one_client_and_canvas_lifecycle_never_spawns_another(self):
        from expression import ExpressionCard
        from screen_media import ScreenMediaCard

        with patch.dict(os.environ, {}, clear=True):
            media = ScreenMediaCard.from_config(93, {})
        player = media.screen
        expression = ExpressionCard(player)
        self.addCleanup(media.stop)
        process = Mock(pid=None)
        process.start.side_effect = lambda: setattr(process, "pid", 17)
        process.is_alive.return_value = False
        with patch.object(player, "worker", process):
            expression.start()
            media.start()
            for card in (expression, media):
                card.dispatch("start", {})
                card.dispatch("stop", {})
            process.start.assert_called_once_with()
            self.assertFalse(player.closed.is_set())
            process.join.assert_not_called()
            expression.stop()
            media.stop()
            self.assertTrue(player.closed.is_set())
            process.join.assert_called_once_with(timeout=3)
            process.terminate.assert_not_called()

    def test_either_plugin_can_release_a_loop_before_shared_shutdown(self):
        from expression import ExpressionCard
        from screen_media import ScreenMediaCard

        for media_first in (True, False):
            with self.subTest(media_first=media_first), patch.dict(os.environ, {}, clear=True):
                config = {"effects": {"on_thinking": {"emotion": "thinking"}}}
                media = ScreenMediaCard.from_config(93, config)
                self.addCleanup(media.stop)
                player = media.screen
                expression = ExpressionCard(player)
                player._request = Mock(return_value={"state": "accepted", "accepted": True})
                media.dispatch("start", {})
                media.dispatch("effect", {"hook_id": "on_thinking"})
                player._request.reset_mock()
                first, second = (media, expression) if media_first else (expression, media)
                first.stop()
                self.assertTrue(player.closed.is_set())
                second.stop()
                player._request.assert_called_once_with("reset", {}, reply_timeout=STOP_REPLY_TIMEOUT)

    def test_builtin_preset_allows_individual_yaml_overrides(self):
        config = {"effects": {"on_kws_wakeup": {"emotion": "happy"},
                              "on_hearing": {"e_path": "/opt/hear.mp4", "duration_s": 2.5, "repeat": 2},
                              "on_speaking": {"emotion": "cool"},
                              "on_error": {"e_path": "/opt/error.mp4"}}}
        with patch.dict(os.environ, {"Q1_SCREEN_EFFECTS": "builtin"}, clear=True):
            effects, idle, durations = effect_requests(config)
        self.assertEqual(playback_spec(*effects["on_kws_wakeup"])["emotion_ids"], [3003])
        self.assertEqual(playback_spec(*effects["on_hearing"])["file_paths"], ["/opt/hear.mp4"])
        self.assertEqual(playback_spec(*effects["on_thinking"])["emotion_ids"], [3025])
        self.assertEqual(playback_spec(*effects["on_speaking"])["emotion_ids"], [3002])
        self.assertEqual(playback_spec(*effects["on_error"])["loop_count"], 0)
        self.assertEqual(durations, {"on_hearing": 5.0})
        self.assertEqual(playback_spec(*idle)["emotion_ids"], [3001])

    def test_error_loop_is_not_silently_overridden(self):
        with patch.dict(os.environ, {}, clear=True):
            for effect in ({"emotion": "confused"}, {"e_path": "/opt/error.mp4"}):
                with self.subTest(effect=effect):
                    with self.assertRaisesRegex(ValueError, "on_error.*repeat"):
                        effect_requests({"effects": {"on_error": {**effect, "repeat": 1}}})
                    bindings, _, _ = effect_requests({"effects": {"on_error": {**effect, "repeat": 0}}})
                    self.assertEqual(playback_spec(*bindings["on_error"])["loop_count"], 0)

    def test_partial_binding_without_speech_and_invalid_effects(self):
        with patch.dict(os.environ, {}, clear=True):
            config = {"effects": {"on_thinking": {"emotion": "thinking"}}}
            player = ScreenPlayer(93, config)
            self.addCleanup(player.stop)
            self.assertEqual(player.speech_effect.hooks, ("on_thinking", "on_idle"))
            self.assertIsNone(player.events)
            player._request = Mock(return_value={"state": "accepted", "accepted": True})
            player.dispatch("start", {})
            for hook in ("on_speaking", "on_thinking", "on_idle"):
                player.dispatch("effect", {"hook_id": hook})
            self.assertEqual([c.args[0] for c in player._request.call_args_list], ["play_effect", "reset"])
            for bad in ({"on_unknown": {}}, {"on_idle": {}}, {"on_error": "bad"},
                        {"on_hearing": {"emotion": "missing"}},
                        {"on_thinking": {"e_path": "relative.mp4"}},
                        {"on_error": {"emotion": "confused", "repeat": False}},
                        {"on_kws_wakeup": {"emotion": "cool", "duration_s": 3600, "repeat": 2147483647}}):
                with self.subTest(bad=bad), self.assertRaises(ValueError):
                    effect_requests({"effects": bad})
            for value in (0, -1, True, "3", float("nan"), float("inf"), 3601):
                with self.subTest(seconds=value), self.assertRaises(ValueError):
                    effect_requests({"effects": {"on_hearing": {"emotion": "cool", "duration_s": value}}})
            with patch.dict(os.environ, Q1_SCREEN_EFFECTS="unknown"), self.assertRaises(ValueError):
                effect_requests({})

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

    def test_speaking_only_without_builtin_preset(self):
        with patch.dict(os.environ, {}, clear=True):
            effects, idle, _ = effect_requests({"effects": {"on_speaking": {"emotion": "speaking"}}})
        self.assertEqual(set(effects), {"on_speaking"})
        speaking = effects["on_speaking"]
        self.assertEqual(playback_spec(*speaking)["emotion_ids"], [3027])
        self.assertEqual(playback_spec(*speaking)["loop_count"], 0)
        self.assertEqual(playback_spec(*idle)["emotion_ids"], [3001])

    def test_custom_speaking_and_idle_use_typed_yaml_settings(self):
        config = {"effects": {"on_speaking": {"e_path": "/opt/face/speaking.mp4", "repeat": 0}},
                  "idle_e_path": "/opt/face/idle.mp4", "idle_hold": True}
        with patch.dict(os.environ, {}, clear=True):
            effects, idle, _ = effect_requests(config)
            self.assertEqual(effects["on_speaking"],
                             ("play_video", {"path": "/opt/face/speaking.mp4", "loop_count": 0}))
            self.assertEqual(idle, ("play_video", {"path": "/opt/face/idle.mp4", "loop_count": 0}))
            with self.assertRaises(ValueError):
                effect_requests({**config, "idle_hold": "true"})
            with self.assertRaises(ValueError):
                effect_requests({"effects": {"on_speaking": {"emotion": "speaking", "repeat": "0"}}})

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
