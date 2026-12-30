"""Screen priorities and timer boundaries using the same clock as the speech tests."""
from unittest.mock import patch

if __package__:
    from . import test_speech_face as speech
else:
    import test_speech_face as speech


class ScreenStatesTest(speech.ScreenCase):
    def fixture(self, **overrides):
        return super().fixture({"effects": overrides}, preset="builtin")

    def test_invalid_repeats_disable_only_the_affected_visuals(self):
        effects = {"on_error": {"repeat": 1}, "on_speaking": {"repeat": "0"},
                   "on_hearing": {"e_path": "/private/face.mp4", "repeat": False}}
        with patch("builtins.print") as log:
            f = self.fixture(**effects)
        warning = f.info()["config_error"]
        self.assertNotIn("/private/", warning)
        self.assertIn(warning, str(log.call_args_list))
        self.assert_hook_schema(f.media.get_tool()["inputSchema"], ["on_kws_wakeup", "on_thinking", "on_idle"])
        for name in effects:
            self.assertIn(f"screen_media.effects.{name}.repeat", warning)
            self.assertFalse(f.hook(name)["request_sent"])
        self.assertTrue(f.hook("on_thinking")["accepted"])

    def test_error_duration_disables_only_error_visual(self):
        f = self.fixture(on_error={"duration_s": 2})
        self.assertIn("on_error.duration_s", f.info()["config_error"])
        self.assertFalse(f.hook("on_error")["request_sent"])
        self.assertTrue(f.hook("on_thinking")["accepted"])

    def test_hook_contract_and_invalid_events(self):
        f = self.fixture()
        schema = f.media.get_tool()["inputSchema"]
        self.assert_hook_schema(schema, ["on_kws_wakeup", "on_hearing", "on_thinking",
                                         "on_speaking", "on_error", "on_idle"])
        f.hook("on_thinking")
        for args in ({}, {"hook_id": "invalid"}, {"hook_id": []}):
            reply = f.media.dispatch("effect", args)
            self.assertEqual((reply["state"], reply["request_sent"], reply["accepted"],
                              reply["playback_completed"]), ("error", False, False, None))
        self.assert_playbacks(f, ("thinking", 0))
        try:
            from jsonschema import Draft202012Validator
        except ImportError:  # The driver image may only have the raw schema.
            self.assertEqual(schema["if"]["properties"]["action"]["const"], "effect")
            self.assertEqual(schema["then"]["required"], ["hook_id"])
            return
        validator = Draft202012Validator(schema)
        for binding in schema["x-hooks"].values():
            validator.validate({"action": binding["action"], **binding["params"]})
        validator.validate({"action": "reset"})
        self.assertFalse(validator.is_valid({"action": "effect"}))
        self.assertFalse(validator.is_valid({"action": "effect", "hook_id": "invalid"}))

    def test_throttle_is_per_accepted_hook_and_idle_releases_once(self):
        f = self.fixture()
        f.responses.append(speech.REJECTED)
        self.assertFalse(f.hook("on_kws_wakeup")["accepted"])
        self.assertIsNone(f.info()["showing"])
        f.hook("on_kws_wakeup")
        f.now += .4
        self.assertEqual(f.hook("on_kws_wakeup")["state"], "skipped")
        f.hook("on_hearing")
        f.now += .1
        f.hook("on_kws_wakeup")
        f.hook("on_thinking")
        f.now += 1  # Hearing is no longer throttled, but cannot replace thinking.
        for event in ("on_hearing", "on_idle", "on_idle"):
            f.hook(event)
        self.assert_playbacks(f, ("open_eyes", 1), ("open_eyes", 1), ("listening", 1),
                              ("open_eyes", 1), ("thinking", 0), ("calm", 1))
        self.assertFalse(f.timers)
        self.assertIsNone(f.info()["showing"])

    def test_busy_screen_coalesces_repeats_without_crossing_idle(self):
        f = self.fixture()

        def slow_reply(*args, **kwargs):
            f.now += .6  # Each reply takes longer than the per-hook throttle.
            return f.transport(*args, **kwargs)

        f.player._request.side_effect = slow_reply
        with f.player.lock:
            for hook in ["on_hearing"] * 8 + ["on_idle", "on_hearing"]:
                self.assertEqual(f.hook(hook)["state"], "scheduled")
        f.wait_deferred()
        self.assert_playbacks(f, ("listening", 1), speech.CALM, ("listening", 1))

    def test_manual_hold_expires_but_error_can_interrupt_it(self):
        f = self.fixture()
        f.expression.dispatch("play", {"emotion": "happy"})
        f.now += 9.9
        self.assertEqual(f.hook("on_thinking")["state"], "skipped")
        f.now += .1
        self.assertTrue(f.hook("on_thinking")["accepted"])
        f.action("play_video", path="/opt/demo.mp4", loop_count=2)
        f.now += 19
        for event in ("on_kws_wakeup", "on_hearing", "on_thinking", "on_idle"):
            self.assertEqual(f.hook(event)["state"], "skipped", event)
        f.responses.extend([speech.REJECTED, speech.UNKNOWN])
        self.assertFalse(f.hook("on_error")["accepted"])
        self.assertEqual(f.info()["showing"], "manual")
        self.assertFalse(f.timers)
        self.assertEqual(f.hook("on_error")["state"], "unknown")
        self.assertEqual(f.info()["showing"], "on_error")
        f.run_timers(3)
        self.assert_playbacks(f, ("happy", 1), ("thinking", 0), ("/opt/demo.mp4", 2),
                              ("confused", 0), ("confused", 0), ("calm", 1))

    def test_error_outlasts_concurrent_idle_in_either_order(self):
        for order in (("on_idle", "on_error"), ("on_error", "on_idle")):
            f = self.fixture()
            f.hook("on_thinking")
            with f.player.lock:
                for event in order:
                    self.assertEqual(f.hook(event)["state"], "scheduled")
            f.wait_deferred()
            self.assertEqual(f.info()["showing"], "on_error")
            self.assertEqual(f.hook("on_hearing")["state"], "skipped")
            f.run_timers(3)
            self.assert_emotion(f.playbacks[-1], "calm", 1)

    def test_error_holds_for_three_seconds_and_only_resumes_ongoing_speech(self):
        for end in (1, 2.9, None):
            f = self.fixture()
            f.hook("on_speaking", error=True)
            self.assertEqual([delay for delay, _ in f.timers], [3.0])
            if end is None:
                f.run_timers(3)
                f.end_speech()
                self.assert_playbacks(f, ("confused", 0), speech.SPEAK, speech.CALM)
                continue
            f.now += end
            f.idle()
            # At 2.9 s the error expires before the speech grace period ends.
            if end + .3 < 3:
                _, release = f.timers.pop()
                release()
                self.assertEqual(f.info()["showing"], "on_error")
            f.run_timers(3 - end)
            self.assertFalse(f.info()["speaking"])
            self.assert_playbacks(f, ("confused", 0), speech.CALM)

    def test_native_speech_outlasts_error_and_core_idle(self):
        f = self.fixture()
        f.start("line")
        self.assertEqual(f.hook("on_hearing")["state"], "skipped")
        f.hook("on_error")
        f.idle()
        f.run_timers(3)
        f.end_speech("line")
        self.assert_playbacks(f, speech.SPEAK, ("confused", 0), speech.SPEAK, speech.CALM)

    def test_speech_end_leaves_thinking_owned_by_the_current_turn(self):
        partial = {"effects": {"on_thinking": {"emotion": "thinking"}, "on_hearing": {"emotion": "listening"}}}
        for scenario in ("unbound", "throttled", "rejected", "replaced"):
            with self.subTest(scenario=scenario):
                f = super().fixture(partial) if scenario == "unbound" else self.fixture()
                if scenario == "throttled":
                    f.start()
                    f.end_speech()
                if scenario == "replaced":
                    f.start("line")
                f.hook("on_thinking")
                if scenario == "rejected":
                    f.responses.append(speech.REJECTED)
                if scenario != "replaced":
                    self.assertEqual(f.start("line")["state"], "rejected" if scenario == "rejected" else "skipped")
                count = len(f.playbacks)
                f.end_speech("line")
                self.assertEqual((f.info()["showing"], len(f.playbacks)), ("on_thinking", count))
                self.assertTrue(f.idle()["accepted"])

    def test_error_recovery_rejection_does_not_block_new_speech_or_retry(self):
        f = self.fixture()
        f.hook("on_error")
        _, stale = f.timers.pop()
        f.now += 1
        f.hook("on_error")
        f.responses.append(speech.REJECTED)
        f.run_timers(3)
        self.assertEqual(f.action("info")["last_request"]["state"], "rejected")
        self.assertTrue(f.start()["accepted"])
        stale()
        self.assert_playbacks(f, ("confused", 0), ("confused", 0), ("calm", 1), ("speaking", 0))

    def test_manual_or_stop_invalidates_error_timer(self):
        for action, expected in (("play_video", "manual"), ("stop", None)):
            f = self.fixture()
            f.hook("on_error")
            f.action(action, path="/opt/guide.mp4")
            f.run_timers(3)
            self.assertEqual(f.info()["showing"], expected)
            self.assertEqual(len(f.playbacks), 2)

    def test_finite_clip_deduplicates_and_hands_back_no_earlier_than_halfway(self):
        for duration, repeat, delay in ((.4, 1, .2), (2, 2, 3.7)):
            spec = {"e_path": "/opt/hear.mp4", "duration_s": duration, "repeat": repeat}
            f = self.fixture(on_kws_wakeup=spec, on_hearing=spec, on_thinking={"emotion": "cool"})
            f.hook("on_kws_wakeup")
            self.assertEqual(f.hook("on_hearing")["state"], "skipped")
            self.assertEqual([t for t, _ in f.timers], [delay])
            if repeat == 2:
                f.hook("on_thinking")
            f.run_timers(delay)
            self.assert_playbacks(f, (spec["e_path"], repeat), speech.CALM if repeat == 1 else ("cool", 0))
