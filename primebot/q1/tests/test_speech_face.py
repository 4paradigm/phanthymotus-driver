"""Speech state hooks over the shared Q1 screen, with no robot or ROS worker."""
import os
import sys
import threading
import unittest
from collections import deque
from pathlib import Path
from unittest.mock import Mock, patch

Q1_DIR = Path(__file__).resolve().parents[1]
REPO_ROOT = Path(__file__).resolve().parents[3]
for path in (Q1_DIR, REPO_ROOT):
    if str(path) not in sys.path:
        sys.path.insert(0, str(path))

from expression import EMOTIONS, ExpressionCard
from screen_player import STOP_REPLY_TIMEOUT, playback_spec
from screen_media import ScreenMediaCard


BUILTIN = {"effects": {"on_speaking": {"emotion": "speaking", "repeat": 0}}}
ACCEPTED = {"state": "accepted", "accepted": True, "request_sent": True,
            "playback_completed": None}
REJECTED = {"state": "rejected", "accepted": False, "request_sent": True,
            "playback_completed": None}
UNKNOWN = {"state": "unknown", "accepted": None, "request_sent": None,
           "playback_completed": None}


class ScreenFixture:
    def __init__(self, config, *, active):
        with patch.dict(os.environ, Q1_SCREEN_EFFECTS="", Q1_SCREEN_MODE=""):
            self.media = ScreenMediaCard.from_config(93, config)
            self.expression = ExpressionCard(self.media.screen)
        self.player = self.media.screen
        self.playbacks = []
        self.responses = deque()
        self.timers = []
        self.now = 100.0
        self.player._request = Mock(side_effect=self.transport)
        if self.player.speech_effect is not None:
            self.player.speech_effect.clock = lambda: self.now
            self.player.speech_effect.schedule = lambda delay, run: self.timers.append((delay, run))

        if active:
            self.media.dispatch("start", {})

    def close(self):
        self.media.stop()
        self.expression.stop()

    def transport(self, action, args, *, reply_timeout=None):
        if action == "info":
            return {"state": "ready", "request_sent": False}
        self.playbacks.append(playback_spec(action, args))
        return dict(self.responses.popleft() if self.responses else ACCEPTED)

    def start(self, trace=None):
        args = {"hook_id": "on_speaking"}
        if trace is not None:
            args["q1_native_trace"] = trace
        return self.media.dispatch("effect", args)

    def idle(self, trace=None, after_speech=None):
        args = {"hook_id": "on_idle"}
        if trace is not None:
            args["q1_native_trace"] = trace
        if after_speech is not None:
            args["after_speech"] = after_speech
        return self.media.dispatch("effect", args)

    def run_timers(self):
        timers, self.timers = self.timers, []
        for _, run in timers:
            run()

    def wait_deferred(self):
        worker = self.player.speech_effect._deferred_thread
        if worker is not None:
            worker.join(timeout=2)
            assert not worker.is_alive()
        with self.player.lock:
            pass

    def info(self):
        return self.media.dispatch("info", {})["speech_effect"]


class SpeechFaceTest(unittest.TestCase):
    def fixture(self, config=BUILTIN, *, active=True):
        fixture = ScreenFixture(config, active=active)
        self.addCleanup(fixture.close)
        return fixture

    def assert_emotion(self, spec, emotion, repeat):
        self.assertEqual(spec["type"], "emotion")
        self.assertEqual(spec["emotion_ids"], [EMOTIONS[emotion]])
        self.assertEqual(spec["loop_count"], repeat)

    def call_without_waiting(self, callback):
        results = []
        worker = threading.Thread(target=lambda: results.append(callback()), daemon=True)
        worker.start()
        worker.join(timeout=1)
        self.assertFalse(worker.is_alive(), "hook may not wait for a busy screen")
        return results[0]

    def test_hooks_are_internal_and_require_configuration(self):
        enabled = self.fixture()
        schema = enabled.media.get_tool()["inputSchema"]
        self.assertNotIn("x-hooks", enabled.expression.get_tool()["inputSchema"])
        self.assertIsNone(enabled.expression.dispatch("effect", {"hook_id": "on_speaking"}))
        for internal in ("start", "stop", "effect"):
            self.assertIn(internal, schema["properties"]["action"]["enum"])
            self.assertNotIn(internal, schema["x-action-params"])
        self.assertNotIn("effect", schema["x-workbench"]["actions"])
        self.assertEqual(set(schema["properties"]["hook_id"]["enum"]), {"on_speaking", "on_idle"})
        self.assertTrue({"start", "stop", "effect", "info"}.isdisjoint(schema["x-completion"]["actions"]))
        self.assertEqual(schema["x-hooks"], {
            hook: {"action": "effect", "params": {"hook_id": hook}}
            for hook in ("on_speaking", "on_idle")
        })
        self.assertTrue(enabled.info()["enabled"])

        for config in (None, {}, {"effects": {"on_speaking": {"e_path": "", "emotion": ""}}}):
            with self.subTest(config=config):
                disabled = self.fixture(config)
                schema = disabled.media.get_tool()["inputSchema"]
                self.assertNotIn("x-hooks", schema)
                self.assertNotIn("effect", schema["properties"]["action"]["enum"])
                self.assertNotIn("hook_id", schema["properties"])
                self.assertFalse(disabled.info()["enabled"])
                self.assertFalse(disabled.info()["active"])
                self.assertIsNone(disabled.player.events)
                disabled.player._request.reset_mock()
                disabled.start()
                disabled.idle(after_speech=True)
                disabled.media.dispatch("start", {})
                disabled.media.dispatch("stop", {})
                disabled.player._request.assert_not_called()

    def test_only_an_active_screen_media_card_handles_speech(self):
        f = self.fixture(active=False)
        f.expression.dispatch("start", {})
        self.assertTrue(f.info()["enabled"])
        self.assertFalse(f.info()["active"])
        self.assertEqual(f.start()["state"], "skipped")
        self.assertEqual(f.start("before-start")["state"], "skipped")
        self.assertFalse(f.playbacks)

        f.expression.dispatch("stop", {})
        f.media.dispatch("start", {})
        self.assertTrue(f.info()["active"])
        self.assertTrue(f.start("active")["accepted"])
        last = f.media.dispatch("info", {})["last_request"]
        self.assertEqual((last["card"], last["action"]), ("screen_media", "on_speaking"))
        f.idle("active", True)
        f.media.dispatch("stop", {})
        self.assertFalse(f.info()["active"])
        self.assertEqual(f.start()["state"], "skipped")
        self.assertEqual(f.start("after-stop")["state"], "skipped")
        f.run_timers()
        self.assertEqual(len(f.playbacks), 2)
        self.assert_emotion(f.playbacks[0], "speaking", 0)
        self.assert_emotion(f.playbacks[1], "calm", 1)

        f.now += 1.0
        f.media.dispatch("start", {})
        self.assertTrue(f.start()["accepted"])
        self.assertEqual(len(f.playbacks), 3)

    def test_explicit_expression_replaces_speech_without_becoming_a_media_request(self):
        f = self.fixture()
        self.assertTrue(f.start("speaking")["accepted"])
        previous = f.media.dispatch("info", {})["last_request"]
        self.assertTrue(f.expression.dispatch("play", {"emotion": "happy"})["accepted"])
        f.idle("speaking", True)
        f.run_timers()
        self.assertEqual(len(f.playbacks), 2)
        self.assert_emotion(f.playbacks[-1], "happy", 1)
        self.assertEqual(f.media.dispatch("info", {})["last_request"], previous)
        self.assertTrue(f.expression.dispatch("reset", {})["accepted"])
        self.assert_emotion(f.playbacks[-1], "calm", 1)
        # Advance beyond the repeated-speaking throttle, well inside the manual hold.
        f.now += 1.0
        self.assertTrue(f.start("next")["accepted"])

    def test_native_listener_discards_events_queued_before_current_canvas(self):
        f = self.fixture()
        f.media.dispatch("stop", {})
        with patch("speech_face.time.monotonic", return_value=100.0):
            f.media.dispatch("start", {})
        # The worker delivered an old utterance, then a fresh utterance.
        # A stale event must not take the first playback or arm a release.
        with patch.object(f.player.events, "get", side_effect=[
            (98.0, "on_speaking", "old"), (99.0, "on_idle", "old"),
            (101.0, "on_speaking", "new"), (102.0, "on_idle", "new"), EOFError(),
        ]):
            f.player._listen()
        self.assertEqual(f.info()["speech_seq"], 2)  # Canvas stop and the new utterance.
        self.assertEqual(f.player.speech_effect.native_trace, "new")
        self.assertEqual(len(f.timers), 1)
        f.run_timers()
        self.assertEqual(len(f.playbacks), 2)
        self.assert_emotion(f.playbacks[0], "speaking", 0)
        self.assert_emotion(f.playbacks[1], "calm", 1)

    def test_builtin_speaking_deduplicates_and_releases_once_after_grace(self):
        f = self.fixture()
        f.start()
        f.start()
        self.assertEqual(len(f.playbacks), 1)
        self.assert_emotion(f.playbacks[0], "speaking", 0)
        self.assertTrue(f.info()["speaking"])
        self.assertEqual(f.info()["speech_seq"], 2)

        f.idle()
        f.idle()
        self.assertTrue(f.timers)
        for delay, _ in f.timers:
            self.assertEqual(delay, 0.3)
        self.assertEqual(len(f.playbacks), 1)
        f.run_timers()
        self.assertEqual(len(f.playbacks), 2)
        self.assert_emotion(f.playbacks[-1], "calm", 1)
        self.assertFalse(f.info()["speaking"])
        self.assertIsNone(f.info()["showing"])

    def test_stale_idle_timer_cannot_clear_new_speech(self):
        f = self.fixture()
        f.start("first")
        f.idle("first", True)
        f.start("second")
        f.run_timers()
        self.assertEqual(len(f.playbacks), 1)
        self.assertTrue(f.info()["speaking"])

        f.idle("first", True)
        self.assertFalse(f.timers)
        f.idle("second", True)
        f.run_timers()
        self.assertEqual(len(f.playbacks), 2)
        self.assert_emotion(f.playbacks[-1], "calm", 1)

    def test_reordered_native_terminal_prevents_late_speaking_request(self):
        f = self.fixture()
        # The native terminal may be observed before its matching start.
        self.assertEqual(f.idle("old", True)["state"], "skipped")
        self.assertEqual(f.start("old")["state"], "skipped")
        self.assertFalse(f.info()["speaking"])
        self.assertFalse(f.playbacks)

        # A spurious marked-but-nonterminal idle must not suppress real speech.
        self.assertEqual(f.idle("new", False)["state"], "skipped")
        self.assertTrue(f.start("new")["accepted"])
        self.assertEqual(f.start("old")["state"], "skipped")
        self.assertEqual(f.idle("new", True)["state"], "scheduled")
        f.run_timers()
        self.assertEqual(len(f.playbacks), 2)
        self.assert_emotion(f.playbacks[-1], "calm", 1)
        f.now += 1.0
        self.assertEqual(f.start("new")["state"], "skipped")
        self.assertTrue(f.start("next")["accepted"])

    def test_recent_native_terminals_are_bounded_and_deduplicated(self):
        f = self.fixture()
        arbiter = f.player.speech_effect
        for i in range(arbiter.RECENT_TERMINALS + 1):
            trace = f"finished-{i}"
            f.idle(trace, True)
            f.idle(trace, True)
        self.assertEqual(len(arbiter.terminal_traces), arbiter.RECENT_TERMINALS)
        self.assertNotIn("finished-0", arbiter.terminal_traces)
        self.assertEqual(f.start(trace)["state"], "skipped")
        for invalid in ("", "x" * 129, 5):
            result = f.idle(invalid, True)
            self.assertEqual(result["state"], "error")
            self.assertIn("q1_native_trace", result["message"])
            self.assertFalse(result["request_sent"])
            self.assertFalse(result["accepted"])
        self.assertFalse(f.playbacks)

    def test_switching_speech_source_during_the_grace_window_keeps_face(self):
        for first, second in (("native", None), (None, "native")):
            with self.subTest(first=first, second=second):
                f = self.fixture()
                f.start(first)
                f.idle(first, True if first else None)
                f.start(second)
                f.run_timers()
                self.assertEqual(len(f.playbacks), 1)
                self.assertTrue(f.info()["speaking"])
                self.assertEqual(f.info()["native_speech"], second is not None)
                f.idle(second, True if second else None)
                f.run_timers()
                self.assertEqual(len(f.playbacks), 2)
                self.assert_emotion(f.playbacks[-1], "calm", 1)

    def test_native_speech_ignores_unmarked_core_idle_and_requires_true_terminal(self):
        f = self.fixture()
        f.start("native")
        f.start("native")
        f.start()
        self.assertEqual(f.info()["speech_seq"], 1)
        f.idle()
        f.idle(after_speech=True)
        f.idle("native")
        f.idle("native", False)
        f.idle("some-other-trace", True)
        self.assertFalse(f.timers)
        self.assertTrue(f.info()["native_speech"])
        self.assertEqual(len(f.playbacks), 1)

        f.idle("native", True)
        f.run_timers()
        self.assertEqual(len(f.playbacks), 2)
        self.assertFalse(f.info()["native_speech"])
        # Perception speech still understands the upstream unmarked end hook.
        f.now += 1.0
        f.start()
        f.idle()
        f.run_timers()
        self.assertEqual(len(f.playbacks), 4)

    def test_new_manual_drawing_uses_the_same_ownership_as_video(self):
        f = self.fixture()
        f.start()
        f.idle()
        f.media.images.publish = Mock(return_value="http://fixture.invalid/drawing.png")
        result = f.media.dispatch("draw", {"drawing": "[]"})
        self.assertTrue(result["accepted"])
        f.media.images.publish.assert_called_once()
        f.run_timers()
        self.assertEqual(len(f.playbacks), 2)
        self.assertEqual(f.playbacks[-1]["file_paths"], ["http://fixture.invalid/drawing.png"])
        self.assertEqual(f.media.dispatch("info", {})["last_request"]["action"], "draw")
        self.assertEqual(f.info()["showing"], "manual")

    def test_pending_manual_prepare_is_atomic_with_speech_hook(self):
        f = self.fixture()
        preparing, may_finish, hook_started = (threading.Event() for _ in range(3))
        results = {}

        def prepare():
            preparing.set()
            if not may_finish.wait(2):
                raise RuntimeError("test did not release preparation")
            return {"path": "/opt/drawing.png"}

        def manual():
            results["manual"] = f.player.submit("show_image", {}, "screen_media",
                                               requested_action="draw", prepare=prepare)

        def hook():
            hook_started.set()
            results["hook"] = f.start()

        manual_thread = threading.Thread(target=manual, daemon=True)
        hook_thread = threading.Thread(target=hook, daemon=True)
        manual_thread.start()
        try:
            self.assertTrue(preparing.wait(2))
            hook_thread.start()
            self.assertTrue(hook_started.wait(2))
            hook_thread.join(0.5)
            self.assertFalse(hook_thread.is_alive(), "hook may not wait for a busy screen")
        finally:
            may_finish.set()
            manual_thread.join(2)
            if hook_thread.ident is not None:
                hook_thread.join(2)
        self.assertFalse(manual_thread.is_alive())
        self.assertFalse(hook_thread.is_alive())
        f.wait_deferred()
        self.assertTrue(results["manual"]["accepted"])
        self.assertFalse(results["hook"]["request_sent"])
        self.assertEqual(results["hook"]["state"], "scheduled")
        self.assertEqual(len(f.playbacks), 1)
        self.assertEqual(f.playbacks[0]["file_paths"], ["/opt/drawing.png"])
        self.assertEqual(f.info()["showing"], "manual")

    def test_hook_and_delayed_release_use_short_transport_reply_budget(self):
        f = self.fixture()
        self.assertTrue(f.start("first")["accepted"])
        f.player._request.assert_called_with("play_effect", {"emotion": "speaking", "loop_count": 0},
                                           reply_timeout=1.0)
        f.idle("first", True)
        f.run_timers()
        f.player._request.assert_called_with("reset", {}, reply_timeout=1.0)

    def test_terminal_is_deferred_while_screen_lock_is_busy(self):
        for trace in (None, "native"):
            with self.subTest(trace=trace):
                f = self.fixture()
                f.start(trace)
                f.player.lock.acquire()
                try:
                    result = self.call_without_waiting(lambda: f.idle(trace, True if trace else None))
                    self.assertEqual(result, {"state": "scheduled", "request_sent": False})
                    self.assertEqual(len(f.playbacks), 1)
                    self.assertFalse(f.timers)
                finally:
                    f.player.lock.release()
                f.wait_deferred()
                self.assertEqual(len(f.timers), 1)
                self.assertEqual(f.timers[0][0], 0.3)
                f.run_timers()
                self.assertEqual(len(f.playbacks), 2)
                self.assert_emotion(f.playbacks[-1], "calm", 1)
                self.assertFalse(f.info()["speaking"])

    def test_deferred_new_speaking_overtakes_older_release_only_by_sequence(self):
        f = self.fixture()
        f.start("first")
        f.idle("first", True)
        f.player.lock.acquire()
        try:
            self.assertEqual(self.call_without_waiting(lambda: f.start("second"))["state"], "scheduled")
            # The timer fires after the new hook arrived during the same busy interval.
            # Both must drain in arrival order, so the old release becomes stale.
            self.call_without_waiting(f.run_timers)
        finally:
            f.player.lock.release()
        f.wait_deferred()
        self.assertEqual(len(f.playbacks), 1)
        self.assertTrue(f.info()["speaking"])
        f.idle("second", True)
        f.run_timers()
        self.assertEqual(len(f.playbacks), 2)
        self.assert_emotion(f.playbacks[-1], "calm", 1)

    def test_manual_media_takes_priority_over_pending_release_and_new_hooks(self):
        f = self.fixture()
        f.start("native")
        f.idle("native", True)
        f.media.dispatch("play_video", {"path": "/opt/demo.mp4", "loop_count": 3})
        f.run_timers()
        self.assertEqual(len(f.playbacks), 2)
        self.assertEqual(f.playbacks[-1]["file_paths"], ["/opt/demo.mp4"])
        self.assertEqual(f.info()["showing"], "manual")

        f.now += 29.9
        f.start("next")
        f.idle("next", True)
        f.run_timers()
        self.assertEqual(len(f.playbacks), 2)
        f.now += 0.2
        f.start("third")
        self.assertEqual(len(f.playbacks), 3)
        self.assert_emotion(f.playbacks[-1], "speaking", 0)

    def test_manual_hold_expiry_allows_takeover_without_forcing_idle(self):
        idle_clip = "/opt/face/idle.mp4"
        for path, hold in (("", False), (idle_clip, False), (idle_clip, True)):
            with self.subTest(idle=path, loop=hold):
                f = self.fixture({**BUILTIN, "idle_e_path": path, "idle_hold": hold})
                reply = f.media.dispatch("play_video", {"path": "/opt/long.mp4", "loop_count": 2})
                self.assertTrue(reply["accepted"])
                f.now += 19.9
                self.assertEqual(f.idle()["state"], "skipped")
                f.now += .1
                f.run_timers()
                self.assertEqual(f.idle()["state"], "skipped")
                self.assertEqual(f.info()["showing"], "manual")
                self.assertEqual(len(f.playbacks), 1)

                # Only releasing a subsequent automatic effect uses the idle binding.
                self.assertTrue(f.start("next")["accepted"])
                self.assert_emotion(f.playbacks[-1], "speaking", 0)
                f.idle("next", True)
                f.now += .3
                f.run_timers()
                self.assertIsNone(f.info()["showing"])
                self.assertEqual(len(f.playbacks), 3)
                if path:
                    self.assertEqual(f.playbacks[-1]["file_paths"], [path])
                    self.assertEqual(f.playbacks[-1]["loop_count"], 0 if hold else 1)
                else:
                    self.assert_emotion(f.playbacks[-1], "calm", 1)

    def test_infinite_manual_video_blocks_automatic_hooks_until_reset(self):
        f = self.fixture()
        f.start("first")
        f.idle("first", True)
        self.assertTrue(f.media.dispatch("play_video", {"path": "/opt/loop.mp4", "loop_count": 0})["accepted"])
        f.run_timers()
        self.assertEqual(len(f.playbacks), 2)
        self.assertEqual(f.playbacks[-1]["loop_count"], 0)

        # The loop remains protected long after any finite manual hold.
        f.now += 1_000_000.0
        self.assertEqual(f.start("next")["state"], "skipped")
        f.idle("next", True)
        f.run_timers()
        self.assertEqual(f.info()["showing"], "manual")
        self.assertEqual(len(f.playbacks), 2)

        f.media.dispatch("reset", {})
        self.assertTrue(f.start("after-reset")["accepted"])
        self.assertEqual(len(f.playbacks), 4)
        self.assert_emotion(f.playbacks[-1], "speaking", 0)

    def test_finite_manual_video_hold_is_capped_at_120_seconds(self):
        f = self.fixture()
        repeat = 2147483647
        f.media.dispatch("play_video", {"path": "/opt/long.mp4", "loop_count": repeat})
        self.assertEqual(f.playbacks[-1]["loop_count"], repeat)
        f.now += 119.9
        self.assertEqual(f.start("within-hold")["state"], "skipped")
        f.idle("within-hold", True)
        f.run_timers()
        self.assertEqual(len(f.playbacks), 1)

        f.now += .2
        self.assertTrue(f.start("after-hold")["accepted"])
        self.assertEqual(len(f.playbacks), 2)
        self.assert_emotion(f.playbacks[-1], "speaking", 0)

    def test_manual_replacement_replaces_infinite_hold_only_when_not_rejected(self):
        f = self.fixture()
        f.media.dispatch("play_video", {"path": "/opt/loop.mp4", "loop_count": 0})
        f.responses.append(REJECTED)
        self.assertFalse(f.media.dispatch("show_image", {"path": "/opt/rejected.png"})["accepted"])
        f.now += 1_000.0
        self.assertEqual(f.start("still-looping")["state"], "skipped")
        f.idle("still-looping", True)
        f.run_timers()

        f.media.dispatch("play_video", {"path": "/opt/replacement.mp4", "loop_count": 2})
        f.now += 19.9
        self.assertEqual(f.start("within-replacement-hold")["state"], "skipped")
        f.idle("within-replacement-hold", True)
        f.run_timers()
        self.assertEqual(len(f.playbacks), 3)

        f.now += .2
        self.assertTrue(f.start("after-replacement-hold")["accepted"])
        self.assertEqual(len(f.playbacks), 4)
        self.assert_emotion(f.playbacks[-1], "speaking", 0)

    def test_manual_unknown_conservatively_preempts_but_rejected_does_not(self):
        for response in (UNKNOWN, REJECTED):
            with self.subTest(response=response):
                f = self.fixture()
                f.start()
                f.idle()
                f.responses.append(response)
                f.media.dispatch("show_image", {"path": "/opt/demo.png"})
                f.run_timers()
                if response is UNKNOWN:
                    self.assertEqual(len(f.playbacks), 2)
                    self.assertEqual(f.info()["showing"], "manual")
                else:
                    self.assertEqual(len(f.playbacks), 3)
                    self.assert_emotion(f.playbacks[-1], "calm", 1)

    def test_rejected_automatic_request_does_not_claim_screen(self):
        f = self.fixture()
        f.responses.append(REJECTED)
        f.start()
        self.assertIsNone(f.info()["showing"])
        f.idle()
        f.run_timers()
        self.assertEqual(len(f.playbacks), 1)

    def test_unknown_automatic_request_is_released_conservatively(self):
        f = self.fixture()
        f.responses.append(UNKNOWN)
        f.start()
        self.assertEqual(f.info()["showing"], "on_speaking")
        f.idle()
        f.run_timers()
        self.assertEqual(len(f.playbacks), 2)
        self.assert_emotion(f.playbacks[-1], "calm", 1)

    def test_reset_releases_manual_protection_and_stop_only_clears_auto_screen(self):
        f = self.fixture()
        f.media.dispatch("show_image", {"path": "/opt/demo.png"})
        f.media.dispatch("stop", {})
        f.media.dispatch("start", {})
        self.assertEqual(len(f.playbacks), 1)
        f.now += 1.0
        f.start()
        self.assertEqual(len(f.playbacks), 1)
        f.media.dispatch("reset", {})
        f.start()
        self.assertEqual(len(f.playbacks), 3)
        self.assert_emotion(f.playbacks[-1], "speaking", 0)
        f.idle()
        self.assertEqual(f.media.dispatch("stop", {})["state"], "idle")
        f.player._request.assert_called_with("reset", {}, reply_timeout=STOP_REPLY_TIMEOUT)
        f.run_timers()
        self.assertEqual(len(f.playbacks), 4)
        self.assert_emotion(f.playbacks[-1], "calm", 1)

    def test_custom_video_and_idle_hold_use_robot_local_paths(self):
        f = self.fixture({"effects": {"on_speaking": {"e_path": "/opt/face/speaking.mp4", "repeat": 0}},
                          "idle_e_path": "/opt/face/idle.mp4", "idle_hold": True})
        # Configuration alone must not start screen playback.
        f.media.dispatch("start", {})
        self.assertFalse(f.playbacks)
        f.start()
        f.idle()
        f.run_timers()
        self.assertEqual(len(f.playbacks), 2)
        for spec, path in zip(f.playbacks, ("/opt/face/speaking.mp4", "/opt/face/idle.mp4")):
            self.assertEqual(spec["type"], "file")
            self.assertEqual(spec["file_paths"], [path])
            self.assertEqual(spec["loop_count"], 0)

    def test_driver_shutdown_prevents_late_timer_from_using_the_transport(self):
        f = self.fixture()
        f.start()
        f.idle()
        f.media.stop()
        f.player._request.assert_called_with("reset", {}, reply_timeout=STOP_REPLY_TIMEOUT)
        self.assertEqual(len(f.playbacks), 2)
        self.assert_emotion(f.playbacks[-1], "calm", 1)
        f.player._request.reset_mock()
        f.run_timers()
        f.start()
        f.idle()
        f.player._request.assert_not_called()

    def test_busy_shutdown_does_not_wait_for_manual_screen_request(self):
        f = self.fixture()
        f.start()
        f.player.lock.acquire()
        shutdown_thread = threading.Thread(target=f.media.stop, daemon=True)
        try:
            self.assertEqual(self.call_without_waiting(f.idle)["state"], "scheduled")
            shutdown_thread.start()
            shutdown_thread.join(2)
            self.assertFalse(shutdown_thread.is_alive())
            self.assertTrue(f.player.closed.is_set())
        finally:
            f.player.lock.release()
            shutdown_thread.join(2)
        f.wait_deferred()
        self.assertEqual(len(f.playbacks), 1)
        self.assertEqual(f.start()["state"], "skipped")
        self.assertIsNone(f.player.speech_effect._deferred_thread)

    def test_busy_canvas_stop_is_deferred_and_core_info_polls_completion(self):
        f = self.fixture()
        arbiter = f.player.speech_effect
        f.start("native")
        f.idle("native", True)
        sequence = arbiter.speech_seq
        pending = arbiter.pending_release
        result = {}
        stop_thread = threading.Thread(target=lambda: result.update(f.media.dispatch("stop", {})), daemon=True)
        f.player.lock.acquire()
        try:
            stop_thread.start()
            stop_thread.join(2)
            self.assertFalse(stop_thread.is_alive())
            self.assertEqual(result["state"], "stopping")
            self.assertIs(result["speech_stop_pending"], True)
            self.assertIs(result["request_sent"], False)
            self.assertFalse(f.player.closed.is_set())
            self.assertEqual(arbiter.speech_seq, sequence)
            self.assertEqual(arbiter.pending_release, pending)
            self.assertEqual(arbiter.native_trace, "native")
            self.assertEqual(arbiter.showing, "on_speaking")
            self.assertEqual(len(f.playbacks), 1)
            requests = f.player._request.call_count
            with patch.object(f.player, "lock") as screen_lock:
                info = self.call_without_waiting(lambda: f.media.dispatch("info", {}))
                screen_lock.acquire.assert_not_called()
            self.assertEqual(info["state"], "stopping")
            self.assertIs(info["speech_stop_pending"], True)
            self.assertIs(info["busy"], True)
            self.assertIs(info["request_sent"], False)
            self.assertEqual(f.player._request.call_count, requests)
            self.assertEqual(self.call_without_waiting(lambda: f.media.dispatch("stop", {}))["state"], "stopping")
            self.assertEqual(self.call_without_waiting(lambda: f.start("new"))["state"], "skipped")
        finally:
            f.player.lock.release()
            stop_thread.join(2)
        f.wait_deferred()
        f.player._request.assert_called_with("reset", {}, reply_timeout=STOP_REPLY_TIMEOUT)
        info = f.media.dispatch("info", {})
        self.assertEqual(info["state"], "idle")
        self.assertIs(info["speech_stop_pending"], False)
        self.assertIs(info["speech_release"]["accepted"], True)
        f.player._request.assert_called_with("info", {}, reply_timeout=STOP_REPLY_TIMEOUT)
        f.run_timers()
        self.assertEqual(len(f.playbacks), 2)
        self.assert_emotion(f.playbacks[-1], "calm", 1)

    def test_deferred_canvas_stop_preserves_manual_screen(self):
        f = self.fixture()
        f.start()
        self.assertTrue(f.media.dispatch("show_image", {"path": "/opt/demo.png"})["accepted"])
        f.player.lock.acquire()
        try:
            self.assertEqual(self.call_without_waiting(lambda: f.media.dispatch("stop", {}))["state"], "stopping")
        finally:
            f.player.lock.release()
        f.wait_deferred()
        self.assertEqual(len(f.playbacks), 2)
        info = f.media.dispatch("info", {})
        self.assertEqual(info["state"], "idle")
        self.assertEqual(info["speech_effect"]["showing"], "manual")
        self.assertEqual(info["speech_release"]["state"], "skipped")

    def test_canvas_stop_reports_failed_release_and_later_operations_clear_snapshot(self):
        for response, expected in ((UNKNOWN, "unknown"), (REJECTED, "rejected"),
                                   ({"state": "unavailable", "accepted": False}, "error")):
            with self.subTest(response=response):
                f = self.fixture()
                f.start()
                f.responses.append(response)
                f.player.lock.acquire()
                try:
                    stop = self.call_without_waiting(lambda: f.media.dispatch("stop", {}))
                    self.assertEqual(stop["state"], "stopping")
                finally:
                    f.player.lock.release()
                f.wait_deferred()
                info = f.media.dispatch("info", {})
                self.assertEqual(info["state"], expected)
                self.assertIs(info["speech_stop_pending"], False)
                self.assertEqual(info["speech_effect"]["showing"], "on_speaking")
                self.assertEqual(info["speech_release"], response)
                # A confirmed manual reset can recover the screen and clear the old result.
                self.assertTrue(f.media.dispatch("reset", {})["accepted"])
                self.assertEqual(f.media.dispatch("info", {})["state"], "ready")

        f = self.fixture()
        f.start()
        f.responses.append(UNKNOWN)
        self.assertEqual(f.media.dispatch("stop", {})["state"], "unknown")
        # Retrying explicitly still knows the previous automatic loop may be active.
        self.assertEqual(f.media.dispatch("stop", {})["state"], "idle")
        self.assert_emotion(f.playbacks[-1], "calm", 1)
        self.assertEqual(f.media.dispatch("start", {})["state"], "ready")
        self.assertEqual(f.media.dispatch("info", {})["state"], "ready")

    def test_stop_result_survives_live_info_changes_and_timeouts(self):
        f = self.fixture()
        f.start()
        f.responses.append(REJECTED)
        self.assertEqual(f.media.dispatch("stop", {})["state"], "rejected")
        for readiness in (False, True, None):
            query = dict(UNKNOWN) if readiness is None else {
                "state": "ready" if readiness else "warming", "service_ready": readiness,
                "service": "/fixture", "request_sent": False}
            with patch.object(f.player, "_request", return_value=query) as request:
                info = f.media.dispatch("info", {})
                request.assert_called_once_with("info", {}, reply_timeout=STOP_REPLY_TIMEOUT)
            self.assertEqual(info["state"], "rejected")
            self.assertEqual(info["speech_release"], REJECTED)
            self.assertIs(info["service_ready"], readiness)
            self.assertFalse(info["request_sent"])
            self.assertFalse(info["speech_effect"]["active"])

    def test_start_after_driver_shutdown_returns_an_error_envelope(self):
        f = self.fixture()
        f.media.stop()
        result = f.media.dispatch("start", {})
        self.assertEqual(result["state"], "error")
        self.assertIs(result["request_sent"], False)
        self.assertIs(result["accepted"], False)
        self.assertIsNone(result["playback_completed"])

    def test_stop_schema_declares_core_pending_and_failed_states(self):
        f = self.fixture()
        rule = f.media.get_tool()["inputSchema"]["x-stop"]
        self.assertIn("stopping", rule["pending_states"])
        self.assertIs(rule["pending_flags"]["speech_stop_pending"], True)
        self.assertEqual(set(rule["failed_states"]), {"unknown", "rejected"})

    def test_invalid_config_disables_hooks_and_keeps_manual_screen_working(self):
        bad_effects = (
            {"emotion": "not-an-emotion"},
            {"emotion": "speaking", "repeat": -1},
            {"emotion": "speaking", "repeat": 1},
            {"emotion": "speaking", "repeat": True},
            {"emotion": "speaking", "repeat": 2147483648},
            {"e_path": "http://fixture.invalid/speaking.mp4"},
            {"e_path": "relative.mp4"},
            {"e_path": "/opt/speaking.png"},
            {"emotion": "speaking", "e_path": "/opt/speaking.mp4"},
        )
        for spec in bad_effects:
            with self.subTest(spec=spec):
                f = self.fixture({"effects": {"on_speaking": spec}})
                self.assertNotIn("x-hooks", f.media.get_tool()["inputSchema"])
                info = f.info()
                self.assertFalse(info["enabled"])
                self.assertTrue(info["config_error"])
                f.start()
                f.idle()
                self.assertFalse(f.playbacks)
                f.media.dispatch("show_image", {"path": "/opt/demo.png"})
                self.assertEqual(len(f.playbacks), 1)
                self.assertEqual(f.playbacks[0]["file_paths"], ["/opt/demo.png"])

        for idle in ({"idle_hold": True}, {"idle_hold": 1}, {"idle_e_path": "idle.mp4"}):
            with self.subTest(idle=idle):
                f = self.fixture({**BUILTIN, **idle})
                self.assertTrue(f.info()["config_error"])
                self.assertNotIn("x-hooks", f.media.get_tool()["inputSchema"])


if __name__ == "__main__":
    unittest.main()
