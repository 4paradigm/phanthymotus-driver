"""A3-style state events on screen_media, with a fake clock and no robot."""
import os
import unittest
from unittest.mock import patch

if __package__:
    from . import test_speech_face as speech
else:
    import test_speech_face as speech


EFFECTS = {
    "on_kws_wakeup": {"emotion": "open_eyes", "repeat": 1},
    "on_hearing": {"emotion": "listening", "repeat": 1},
    "on_thinking": {"emotion": "thinking", "repeat": 0},
    "on_speaking": {"emotion": "speaking", "repeat": 0},
    "on_error": {"emotion": "confused", "repeat": 0},
}


def hook(f, name, **params):
    return f.media.dispatch("effect", {"hook_id": name, **params})


class ScreenStatesTest(unittest.TestCase):
    assert_emotion = speech.SpeechFaceTest.assert_emotion

    def fixture(self, **overrides):
        return speech.SpeechFaceTest.fixture(self, {"effects": {**EFFECTS, **overrides}})

    def test_builtin_defaults_loop_for_speech_and_error_without_repeat(self):
        config = {"effects": {"on_speaking": {}, "on_error": {}}}
        with patch.dict(os.environ, Q1_SCREEN_EFFECTS="builtin", Q1_SCREEN_MODE=""):
            media = speech.ScreenMediaCard.from_config(93, config)
        self.addCleanup(media.stop)
        self.assertIsNone(media.screen.speech_error)
        self.assertEqual(set(media.get_tool()["inputSchema"]["x-hooks"]), {*EFFECTS, "on_idle"})
        for name in ("on_speaking", "on_error"):
            binding = media.screen.speech_effect.effects[name]
            self.assert_emotion(speech.playback_spec(*binding), EFFECTS[name]["emotion"], 0)

    def test_builtin_preset_never_replaces_invalid_explicit_repeats(self):
        config = {"effects": {"on_speaking": {"repeat": "0"}, "on_error": {"repeat": 1}}}
        with patch.dict(os.environ, Q1_SCREEN_EFFECTS="builtin", Q1_SCREEN_MODE=""), patch("builtins.print") as log:
            media = speech.ScreenMediaCard.from_config(93, config)
        self.addCleanup(media.stop)
        self.assertEqual(set(media.screen.speech_effect.effects), {"on_kws_wakeup", "on_hearing", "on_thinking"})
        for name in ("on_speaking", "on_error"):
            self.assertIn(f"{name}.repeat", media.screen.speech_error)
            self.assertIn(f"{name}.repeat", str(log.call_args_list))

    def test_bad_repeat_reports_at_startup_without_disabling_other_visuals(self):
        for name, repeat in (("on_error", 1), ("on_speaking", 2), ("on_hearing", False)):
            with self.subTest(name=name), patch("builtins.print") as log:
                f = self.fixture(**{name: {"e_path": "/private/face.mp4", "repeat": repeat}})
                warning = f.info()["config_error"]
                self.assertIn(f"screen_media.effects.{name}.repeat", warning)
                self.assertNotIn("/private/", warning)
                self.assertIn(warning, str(log.call_args_list))
                self.assertIn("on_thinking", f.media.get_tool()["inputSchema"]["x-hooks"])
                self.assertFalse(hook(f, name)["request_sent"])
                self.assertTrue(hook(f, "on_thinking")["accepted"])
                self.assert_emotion(f.playbacks[-1], "thinking", 0)
                self.assertTrue(f.media.dispatch("play_video", {"path": "/opt/test.mp4"})["accepted"])

    def test_invalid_hooks_return_errors_without_changing_the_display(self):
        f = self.fixture()
        self.assertTrue(hook(f, "on_thinking")["accepted"])
        for args in ({}, {"hook_id": "invalid"}, {"hook_id": []}):
            with self.subTest(args=args):
                result = f.media.dispatch("effect", args)
                self.assertEqual(result["state"], "error")
                self.assertIs(result["request_sent"], False)
                self.assertIs(result["accepted"], False)
                self.assertIsNone(result["playback_completed"])
        self.assertEqual(len(f.playbacks), 1)
        self.assertEqual(f.info()["showing"], "on_thinking")

    def test_all_six_hook_calls_match_the_raw_schema_only(self):
        schema = self.fixture().media.get_tool()["inputSchema"]
        self.assertNotIn("effect", schema["x-action-params"])
        self.assertNotIn("effect", schema["x-workbench"]["actions"])
        self.assertEqual(schema["if"]["properties"]["action"]["const"], "effect")
        self.assertEqual(schema["then"]["required"], ["hook_id"])
        ids = schema["properties"]["hook_id"]["enum"]
        self.assertCountEqual(ids, [*EFFECTS, "on_idle"])
        for name, binding in schema["x-hooks"].items():
            self.assertIn(binding["action"], schema["properties"]["action"]["enum"])
            self.assertEqual(binding["params"], {"hook_id": name})

        # The production image can run these contracts without test-only packages.
        try:
            from jsonschema import Draft202012Validator
        except ImportError:
            return
        validator = Draft202012Validator(schema)
        for binding in schema["x-hooks"].values():
            validator.validate({"action": binding["action"], **binding["params"]})
        validator.validate({"action": "reset"})
        self.assertFalse(validator.is_valid({"action": "effect"}))
        self.assertFalse(validator.is_valid({"action": "effect", "hook_id": "invalid"}))

    def test_registered_states_and_turn_end(self):
        f = self.fixture()
        schema = f.media.get_tool()["inputSchema"]
        self.assertEqual(set(schema["x-hooks"]), {*EFFECTS, "on_idle"})
        self.assertNotIn("x-hooks", f.expression.get_tool()["inputSchema"])
        for event in ("on_kws_wakeup", "on_hearing", "on_thinking"):
            self.assertTrue(hook(f, event)["accepted"])
            self.assert_emotion(f.playbacks[-1], EFFECTS[event]["emotion"], EFFECTS[event]["repeat"])
        self.assertFalse(f.timers)
        f.idle()
        self.assert_emotion(f.playbacks[-1], "calm", 1)
        self.assertIsNone(f.info()["showing"])
        f.idle()
        self.assertEqual(len(f.playbacks), 4)

    def test_throttle_applies_per_hook_and_only_after_admission(self):
        f = self.fixture()
        f.responses.append(speech.REJECTED)
        self.assertFalse(hook(f, "on_kws_wakeup")["accepted"])
        self.assertIsNone(f.info()["showing"])
        self.assertTrue(hook(f, "on_kws_wakeup")["accepted"])
        f.now += .4
        self.assertEqual(hook(f, "on_kws_wakeup")["state"], "skipped")
        self.assertTrue(hook(f, "on_hearing")["accepted"])
        f.now += .1
        self.assertTrue(hook(f, "on_kws_wakeup")["accepted"])
        self.assertEqual(len(f.playbacks), 4)

    def test_hearing_never_replaces_thinking_speaking_or_error(self):
        for state in ("on_thinking", "on_speaking", "on_error"):
            with self.subTest(state=state):
                f = self.fixture()
                hook(f, state)
                f.now += 1
                self.assertEqual(hook(f, "on_hearing")["state"], "skipped")
                self.assertEqual(f.info()["showing"], state)
                self.assertEqual(len(f.playbacks), 1)

    def test_builtin_manual_face_protects_the_screen_for_ten_seconds(self):
        f = self.fixture()
        self.assertTrue(f.expression.dispatch("play", {"emotion": "happy"})["accepted"])
        f.now += 9.9
        self.assertEqual(hook(f, "on_thinking")["state"], "skipped")
        f.now += .1
        self.assertTrue(hook(f, "on_thinking")["accepted"])
        self.assertEqual(len(f.playbacks), 2)
        self.assert_emotion(f.playbacks[-1], "thinking", 0)

    def test_only_error_can_take_over_manual_hold(self):
        f = self.fixture()
        f.media.dispatch("play_video", {"path": "/opt/demo.mp4", "loop_count": 2})
        f.now += 19
        for event in ("on_kws_wakeup", "on_hearing", "on_thinking", "on_idle"):
            self.assertEqual(hook(f, event)["state"], "skipped")
        self.assertEqual(f.info()["showing"], "manual")
        f.responses.append(speech.REJECTED)
        self.assertFalse(hook(f, "on_error")["accepted"])
        self.assertEqual(f.info()["showing"], "manual")
        self.assertFalse(f.timers)
        f.responses.append(speech.UNKNOWN)
        self.assertEqual(hook(f, "on_error")["state"], "unknown")
        self.assertEqual(f.info()["showing"], "on_error")
        self.assert_emotion(f.playbacks[-1], "confused", 0)
        self.assertEqual([delay for delay, _ in f.timers], [3.0])
        f.now += 3
        f.run_timers()
        self.assert_emotion(f.playbacks[-1], "calm", 1)

    def test_concurrent_turn_end_and_error_keep_the_error_in_both_orders(self):
        for order in (("on_idle", "on_error"), ("on_error", "on_idle")):
            with self.subTest(order=order):
                f = self.fixture()
                hook(f, "on_thinking")
                # Hold the shared screen busy until both Core events are queued.
                with f.player.lock:
                    for event in order:
                        self.assertEqual(hook(f, event)["state"], "scheduled")
                f.wait_deferred()
                self.assertEqual(f.info()["showing"], "on_error")
                self.assert_emotion(f.playbacks[-1], "confused", 0)
                f.now += 3
                f.run_timers()
                self.assert_emotion(f.playbacks[-1], "calm", 1)

    def test_error_face_lasts_three_seconds_then_resumes_ongoing_speech(self):
        for error_in_speech in (True, False):
            with self.subTest(error_in_speech=error_in_speech):
                f = self.fixture()
                expires = f.now + 3
                if error_in_speech:
                    hook(f, "on_speaking", error=True)
                else:
                    hook(f, "on_error")
                    f.now += 1
                    f.start()
                self.assertTrue(f.info()["speaking"])
                self.assertEqual(len(f.playbacks), 1)
                self.assert_emotion(f.playbacks[0], "confused", 0)
                self.assertEqual([delay for delay, _ in f.timers], [3.0])
                f.now = expires
                f.run_timers()
                self.assert_emotion(f.playbacks[-1], "speaking", 0)
                f.idle()
                f.now += .3
                f.run_timers()
                self.assert_emotion(f.playbacks[-1], "calm", 1)

    def test_speech_ending_early_keeps_error_then_returns_directly_to_idle(self):
        f = self.fixture()
        expires = f.now + 3
        hook(f, "on_speaking", error=True)
        f.now += 1
        f.idle()
        self.assertEqual([delay for delay, _ in f.timers], [3.0, .3])
        f.now += .3
        f.timers.pop()[1]()
        self.assertFalse(f.info()["speaking"])
        self.assertEqual(f.info()["showing"], "on_error")
        f.now = expires
        f.run_timers()
        self.assertEqual(len(f.playbacks), 2)
        self.assert_emotion(f.playbacks[-1], "calm", 1)

    def test_error_interrupting_native_tts_waits_for_the_matching_terminal(self):
        f = self.fixture()
        f.start("utterance")
        hook(f, "on_error")
        f.idle()  # Core turn end cannot finish the native utterance.
        f.now += 3
        f.run_timers()
        self.assert_emotion(f.playbacks[-1], "speaking", 0)
        f.idle("utterance", True)
        f.now += .3
        f.run_timers()
        self.assert_emotion(f.playbacks[-1], "calm", 1)

    def test_speech_finished_just_before_error_expiry_does_not_flash_speaking(self):
        f = self.fixture()
        hook(f, "on_speaking", error=True)
        f.now += 2.9
        f.idle()
        f.now += .3
        f.run_timers()
        self.assertEqual([spec["emotion"] for spec in f.playbacks], ["confused", "calm"])

    def test_old_native_end_cannot_clear_a_subsequent_thinking_request(self):
        f = self.fixture()
        f.start("prior")
        hook(f, "on_thinking")
        f.idle("prior", True)
        f.run_timers()
        self.assertEqual(f.info()["showing"], "on_thinking")
        self.assertFalse(f.info()["speaking"])
        f.idle()
        self.assert_emotion(f.playbacks[-1], "calm", 1)

    def test_speech_end_preserves_existing_visual_when_speech_never_took_over(self):
        for cause in ("unbound", "throttled", "rejected"):
            with self.subTest(cause=cause):
                f = self.fixture(on_speaking={}) if cause == "unbound" else self.fixture()
                if cause == "throttled":
                    self.assertTrue(f.start()["accepted"])
                    f.idle()
                    f.now += .3
                    f.run_timers()
                prior = "on_hearing" if cause == "unbound" else "on_thinking"
                self.assertTrue(hook(f, prior)["accepted"])
                if cause == "rejected":
                    f.responses.append(speech.REJECTED)
                result = f.start("utterance")
                self.assertEqual(result["state"], "rejected" if cause == "rejected" else "skipped")
                self.assertTrue(f.info()["speaking"])
                self.assertEqual(f.info()["showing"], prior)
                count = len(f.playbacks)
                f.idle("utterance", True)
                f.now += .3
                f.run_timers()
                self.assertFalse(f.info()["speaking"])
                self.assertFalse(f.info()["native_speech"])
                self.assertEqual(f.info()["showing"], prior)
                self.assertEqual(len(f.playbacks), count)
                f.idle()  # The actual end of the turn can still release the prior visual.
                self.assert_emotion(f.playbacks[-1], "calm", 1)

    def test_error_speech_without_an_error_binding_uses_speaking(self):
        f = self.fixture(on_error={})
        hook(f, "on_speaking", error=True)
        self.assert_emotion(f.playbacks[-1], "speaking", 0)
        self.assertFalse(f.timers)

    def test_rejected_error_handback_does_not_block_the_next_utterance(self):
        f = self.fixture()
        hook(f, "on_error")
        _, late_timer = f.timers.pop()
        f.now += 1
        hook(f, "on_error")
        f.now += 3
        f.responses.append(speech.REJECTED)
        f.run_timers()
        self.assertEqual(f.media.dispatch("info", {})["last_request"]["state"], "rejected")
        self.assertEqual(len(f.playbacks), 3)  # Two errors and one reset, without retry.
        self.assertEqual(f.start()["state"], "accepted")
        late_timer()
        self.assertEqual(len(f.playbacks), 4)
        self.assertEqual(f.info()["showing"], "on_speaking")
        self.assert_emotion(f.playbacks[-1], "speaking", 0)

    def test_new_error_and_manual_takeover_invalidate_old_timers(self):
        f = self.fixture()
        hook(f, "on_error")
        f.now += 1
        hook(f, "on_error")
        f.now += 2
        f.timers.pop(0)[1]()
        self.assertEqual(f.info()["showing"], "on_error")
        f.media.dispatch("show_image", {"path": "/opt/guide.png"})
        f.now += 1
        f.run_timers()
        self.assertEqual(f.info()["showing"], "manual")
        self.assertEqual(len(f.playbacks), 3)

    def test_finite_clip_hands_back_early_but_never_before_halfway(self):
        for duration, repeat, expected in ((.4, 1, .2), (2, 2, 3.7)):
            with self.subTest(duration=duration):
                spec = {"e_path": "/opt/hear.mp4", "duration_s": duration, "repeat": repeat}
                f = self.fixture(on_hearing=spec)
                hook(f, "on_hearing")
                self.assertEqual(f.playbacks[-1]["file_paths"], [spec["e_path"]])
                self.assertEqual(f.playbacks[-1]["loop_count"], repeat)
                self.assertEqual([delay for delay, _ in f.timers], [expected])
                f.now += expected
                f.run_timers()
                self.assert_emotion(f.playbacks[-1], "calm", 1)

    def test_finite_clip_is_not_restarted_and_cannot_clear_a_new_state(self):
        spec = {"e_path": "/opt/wake.mp4", "duration_s": 8, "repeat": 1}
        f = self.fixture(on_kws_wakeup=spec, on_hearing=spec)
        hook(f, "on_kws_wakeup")
        f.now += 1
        self.assertEqual(hook(f, "on_hearing")["state"], "skipped")
        self.assertEqual(len(f.timers), 1)
        hook(f, "on_thinking")
        f.now += 6.7
        f.run_timers()
        self.assertEqual(f.info()["showing"], "on_thinking")
        self.assertEqual(len(f.playbacks), 2)

    def test_stop_invalidates_error_timer_and_suppresses_late_events(self):
        f = self.fixture()
        hook(f, "on_speaking", error=True)
        f.media.dispatch("stop", {})
        self.assert_emotion(f.playbacks[-1], "calm", 1)
        f.now += 3
        f.run_timers()
        for event in EFFECTS:
            self.assertEqual(hook(f, event)["state"], "skipped")
        self.assertEqual(len(f.playbacks), 2)
