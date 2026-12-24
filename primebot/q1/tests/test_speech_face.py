"""Speech hooks, screen ownership and release, with a controllable clock and transport."""
import os
import sys
import threading
import unittest
from collections import deque
from pathlib import Path
from queue import Queue
from types import SimpleNamespace as NS
from unittest.mock import Mock, patch

for path in (Path(__file__).resolve().parents[1], Path(__file__).resolve().parents[3]):
    if str(path) not in sys.path:
        sys.path.insert(0, str(path))

from expression import EMOTIONS, ExpressionCard
from screen_player import STOP_REPLY_TIMEOUT, ScreenPlayer, playback_spec
from screen_media import ScreenMediaCard
from screen_speech import NativeSpeech
from tts import DOMAIN, MAX_PLAYING, PLAYBACK_TIMEOUT_S

BUILTIN = {"effects": {"on_speaking": {"emotion": "speaking"}}}
ACCEPTED = dict(state="accepted", accepted=True, request_sent=True, playback_completed=None)
REJECTED = dict(ACCEPTED, state="rejected", accepted=False)
UNKNOWN = dict(ACCEPTED, state="unknown", accepted=None, request_sent=None)
SPEAK, CALM = ("speaking", 0), ("calm", 1)
VIDEO, GUIDE = "/opt/demo.mp4", "/opt/guide.mp4"
A, B, C = ("q1-tts-" + c * 32 for c in "abc")
BEGIN, END = "on_speaking", "on_idle"


class ScreenFixture:
    def __init__(self, config, *, active, preset):
        with patch.dict(os.environ, Q1_SCREEN_EFFECTS=preset, Q1_SCREEN_MODE=""):
            self.media = ScreenMediaCard.from_config(93, config)
        self.player = self.media.screen
        self.expression = ExpressionCard(self.player)
        self.playbacks, self.responses, self.timers = [], deque(), []
        self.now = 100.0
        self.player._request = Mock(side_effect=self.transport)
        arbiter = self.player.speech_effect
        if arbiter:
            arbiter.clock = lambda: self.now
            arbiter.schedule = lambda delay, run: self.timers.append((delay, run))
        if active:
            self.action("start")

    def close(self):
        self.media.stop()
        self.expression.stop()
        # Break callback cycles holding multiprocessing resources.
        self.player.speech_effect = self.player._request.side_effect = None
        self.timers.clear()

    def transport(self, action, args, *, reply_timeout=None, release=False):
        if action == "info":
            return {"state": "ready", "request_sent": False}
        self.playbacks.append(playback_spec(action, args))
        return dict(self.responses.popleft() if self.responses else ACCEPTED)

    def action(self, name, **args):
        return self.media.dispatch(name, args)

    def hook(self, name, **params):
        return self.action("effect", hook_id=name, **params)

    def start(self, trace=None):
        return self.hook("on_speaking", q1_native_trace=trace)

    def idle(self, trace=None, after_speech=None):
        return self.hook("on_idle", q1_native_trace=trace, after_speech=after_speech)

    def run_timers(self, elapsed=0):
        self.now += elapsed
        timers, self.timers = self.timers, []
        for _, run in timers:
            run()

    def end_speech(self, trace=None):
        self.idle(trace, trace is not None)
        self.run_timers(.3)

    def wait_deferred(self):
        worker = self.player.speech_effect._deferred_thread
        if worker is not None:
            worker.join(timeout=2)
            assert not worker.is_alive()
        with self.player.lock:
            pass

    def info(self):
        return self.action("info")["speech_effect"]


class ScreenCase(unittest.TestCase):
    def fixture(self, config=BUILTIN, *, active=True, preset=""):
        fixture = ScreenFixture(config, active=active, preset=preset)
        self.addCleanup(fixture.close)
        return fixture

    def assert_emotion(self, spec, emotion, repeat):
        self.assertEqual((spec["type"], spec["emotion_ids"], spec["loop_count"]),
                         ("emotion", [EMOTIONS[emotion]], repeat))

    def assert_playbacks(self, f, *expected):
        self.assertEqual(len(f.playbacks), len(expected))
        for spec, (source, repeat) in zip(f.playbacks, expected):
            if source in EMOTIONS:
                self.assert_emotion(spec, source, repeat)
            else:
                self.assertEqual((spec["type"], spec["file_paths"], spec["loop_count"]),
                                 ("file", [source], repeat))

    def assert_hook_schema(self, schema, hooks):
        self.assertCountEqual(schema["properties"]["hook_id"]["enum"], hooks)
        self.assertEqual(schema["x-hooks"], {
            hook: {"action": "effect", "params": {"hook_id": hook}} for hook in hooks
        })
        self.assertIn("effect", schema["properties"]["action"]["enum"])
        self.assertNotIn("effect", schema["x-action-params"])
        self.assertNotIn("effect", schema["x-workbench"]["actions"])


class SpeechFaceTest(ScreenCase):
    def nonblocking(self, callback, *args, timeout=1):
        results = []
        worker = threading.Thread(target=lambda: results.append(callback(*args)), daemon=True)
        worker.start()
        worker.join(timeout)
        self.assertFalse(worker.is_alive(), "hook may not wait for a busy screen")
        return results[0]

    def test_hooks_require_screen_media_on_the_canvas(self):
        f = self.fixture(active=False)
        schema = f.media.get_tool()["inputSchema"]
        self.assert_hook_schema(schema, ("on_speaking", "on_idle"))
        self.assertEqual(schema["x-stop"], {"pending_states": ["stopping"], "failed_states": ["unknown", "rejected"],
                                            "pending_flags": {"speech_stop_pending": True}})
        self.assertTrue({"start", "stop", "effect", "info"}.isdisjoint(schema["x-completion"]["actions"]))
        self.assertNotIn("x-hooks", f.expression.get_tool()["inputSchema"])
        self.assertIsNone(f.expression.dispatch("effect", {"hook_id": BEGIN}))
        f.expression.dispatch("start", {})
        self.assertFalse(f.info()["active"])
        self.assertEqual(f.start()["state"], "skipped")
        f.expression.dispatch("stop", {})
        f.action("start")
        self.assertTrue(f.start("tts")["accepted"])
        f.action("start")  # An idempotent start must preserve the running utterance.
        f.idle("tts", True)
        self.assertEqual(f.action("stop")["state"], "idle")
        self.assertEqual(f.start("late")["state"], "skipped")
        f.run_timers()
        f.action("start")
        self.assertTrue(f.start()["accepted"])
        self.assert_playbacks(f, SPEAK, CALM, SPEAK)

    def test_absent_or_invalid_bindings_only_disable_automatic_actions(self):
        bad = [{"emotion": "unknown"}, {"emotion": "speaking", "e_path": VIDEO},
               *({"emotion": "speaking", "repeat": v} for v in ("0", -1, 1, True, 2147483648)),
               *({"e_path": p} for p in ("http://fixture.invalid/t.mp4", "t.mp4", "/opt/demo.png"))]
        invalid = [{"effects": {"on_speaking": spec}} for spec in bad]
        invalid.extend({**BUILTIN, **idle} for idle in (
            {"idle_hold": True}, {"idle_hold": 1}, {"idle_e_path": "idle.mp4"},
            {"idle_e_path": VIDEO, "idle_hold": "true"}))
        for config in [None, {}, {"effects": {"on_speaking": {"e_path": "", "emotion": ""}}}, *invalid]:
            with self.subTest(config=config):
                f = self.fixture(config)
                schema = f.media.get_tool()["inputSchema"]
                self.assertNotIn("x-hooks", schema)
                self.assertNotIn("effect", schema["properties"]["action"]["enum"])
                self.assertNotIn("hook_id", schema["properties"])
                self.assertIsNone(f.player.events)
                self.assertEqual(f.start()["state"], "skipped")
                self.assertEqual(f.idle(after_speech=True)["state"], "skipped")
                f.action("stop")
                f.player._request.assert_not_called()
                info = f.info()
                self.assertFalse(info["enabled"] or info["active"])
                self.assertEqual(bool(info.get("config_error")), config in invalid)
                self.assertTrue(f.action("play_video", path=GUIDE)["accepted"])
                self.assert_playbacks(f, (GUIDE, 1))

    def test_native_terminal_cache_is_bounded_and_ignores_nonterminals(self):
        f = self.fixture()
        arbiter = f.player.speech_effect
        for i in range(arbiter.RECENT_TERMINALS + 1):
            for _ in range(2):
                self.assertEqual(f.idle(str(i), True)["state"], "skipped")
        self.assertEqual(list(arbiter.terminal_traces), [str(n) for n in range(1, i + 1)])
        for trace in ("", "x" * 129, 5):
            result = f.idle(trace, True)
            self.assertIn("q1_native_trace", result["message"])
            self.assertEqual((result["state"], result["request_sent"], result["accepted"]), ("error", False, False))
        self.assertEqual(f.start(str(i))["state"], "skipped")
        f.idle("new", False)
        self.assertTrue(f.start("new")["accepted"])
        f.start("new")
        f.start()
        self.assertEqual(f.info()["speech_seq"], 1)
        for trace, terminal in ((None, None), (None, True), ("new", None), ("new", False), ("other", True)):
            self.assertEqual(f.idle(trace, terminal)["state"], "skipped")
        self.assertFalse(f.timers)
        f.end_speech("new")
        f.now += 1
        self.assertEqual(f.start("new")["state"], "skipped")
        self.assert_playbacks(f, SPEAK, CALM)

    def test_deferred_release_and_new_speech_during_grace_keep_arrival_order(self):
        for first, second in ((None, None), ("a", "b"), ("a", None), (None, "b")):
            with self.subTest(first=first, second=second):
                f = self.fixture()
                f.start(first)
                f.player._request.assert_called_with("play_effect", {"emotion": "speaking", "loop_count": 0},
                                                     reply_timeout=1.0)
                with f.player.lock:
                    result = self.nonblocking(f.idle, first, first is not None)
                    self.assertEqual(result, {"state": "scheduled", "request_sent": False})
                    self.assertFalse(f.timers)
                f.wait_deferred()
                self.assertEqual(f.idle(first, first is not None)["state"], "skipped")
                self.assertEqual([delay for delay, _ in f.timers], [.3])
                with f.player.lock:
                    self.assertEqual(self.nonblocking(f.start, second)["state"], "scheduled")
                    self.nonblocking(f.run_timers)
                f.wait_deferred()
                self.assertTrue(f.info()["speaking"])
                self.assertEqual(f.info()["native_speech"], second is not None)
                if first:
                    self.assertEqual(f.idle(first, True)["state"], "skipped")
                self.assertFalse(f.timers)
                self.assert_playbacks(f, SPEAK)
                f.end_speech(second)
                f.player._request.assert_called_with("reset", {}, reply_timeout=1.0)
                self.assertFalse(f.info()["speaking"])
                self.assert_playbacks(f, SPEAK, CALM)

    def test_expression_replaces_speech_without_changing_media_history(self):
        f = self.fixture()
        f.start("tts")
        previous = f.action("info")["last_request"]
        self.assertEqual((previous["card"], previous["action"]), ("screen_media", "on_speaking"))
        f.expression.dispatch("play", {"emotion": "happy"})
        f.end_speech("tts")
        self.assertEqual(f.action("info")["last_request"], previous)
        f.expression.dispatch("reset", {})
        f.now += 1
        f.start("next")
        self.assert_playbacks(f, SPEAK, ("happy", 1), CALM, SPEAK)

    def test_preparing_drawing_excludes_new_hook_and_old_release(self):
        f = self.fixture()
        f.start()
        f.idle()

        def publish(*args):
            self.assertEqual(self.nonblocking(f.start, timeout=.5), {"state": "scheduled", "request_sent": False})
            return GUIDE

        with patch("screen_media.encode_mp4", return_value=b"clip"), patch.object(f.media.transfer, "publish", publish):
            self.assertTrue(f.action("draw", drawing="[]")["accepted"])
        f.wait_deferred()
        f.run_timers()
        self.assertEqual(f.action("info")["last_request"]["action"], "draw")
        self.assertEqual(f.info()["showing"], "manual")
        self.assert_playbacks(f, SPEAK, (GUIDE, 1))

    def test_finite_replacement_expires_without_interrupting_the_clip(self):
        for repeat, hold, loop in ((3, 30, False), (2147483647, 120, True)):
            with self.subTest(repeat=repeat):
                idle = "/opt/idle.mp4"
                f = self.fixture({**BUILTIN, "idle_e_path": idle, "idle_hold": loop})
                f.action("play_video", path=VIDEO, loop_count=0)
                f.action("play_video", path=VIDEO, loop_count=repeat)
                f.now += hold - .1
                self.assertEqual(f.start("blocked")["state"], "skipped")
                f.end_speech("blocked")
                self.assertEqual(f.idle()["state"], "skipped")
                self.assertEqual(f.info()["showing"], "manual")
                self.assertTrue(f.start("next")["accepted"])
                f.end_speech("next")
                self.assert_playbacks(f, (VIDEO, 0), (VIDEO, repeat), SPEAK, (idle, 0 if loop else 1))

    def test_infinite_hold_survives_rejection_and_canvas_stop_until_reset(self):
        f = self.fixture()
        f.action("play_video", path=VIDEO, loop_count=0)
        f.responses.append(REJECTED)
        f.action("play_video", path=GUIDE)
        with f.player.lock:
            self.assertEqual(self.nonblocking(f.action, "stop")["state"], "stopping")
        f.wait_deferred()
        self.assertEqual(f.action("info")["speech_release"]["state"], "skipped")
        f.action("start")
        f.now += 1_000_000
        self.assertEqual(f.start()["state"], "skipped")
        f.action("reset")
        f.start()
        self.assert_playbacks(f, (VIDEO, 0), (GUIDE, 1), CALM, SPEAK)

    def test_rejection_preserves_ownership_but_timeout_may_replace_it(self):
        for response, replaced in ((UNKNOWN, True), (REJECTED, False)):
            f = self.fixture()
            f.responses.append(response)
            f.start()
            self.assertEqual(f.info()["showing"], "on_speaking" if replaced else None)
            f.end_speech()
            self.assertEqual(len(f.playbacks), 2 if replaced else 1)
            f.now += 1
            f.start()
            f.idle()
            f.responses.append(response)
            f.action("play_video", path=GUIDE)
            f.run_timers()
            self.assertEqual(f.info()["showing"], "manual" if replaced else None)
            expected = (SPEAK, CALM, SPEAK, (GUIDE, 1)) if replaced else (SPEAK, SPEAK, (GUIDE, 1), CALM)
            self.assert_playbacks(f, *expected)

    def test_busy_stop_preserves_state_until_polled_and_reports_release_failures(self):
        cases = [(ACCEPTED, "idle"), (UNKNOWN, "unknown"), (REJECTED, "rejected"),
                 ({"state": "unavailable", "accepted": False}, "error")]
        for response, expected in cases:
            with self.subTest(expected=expected):
                f = self.fixture()
                f.start("native")
                f.idle("native", True)
                f.responses.append(response)
                with f.player.lock:
                    for action in ("stop", "info", "stop"):
                        result = self.nonblocking(f.action, action, timeout=2)
                        self.assertEqual((result["state"], result["speech_stop_pending"],
                                          result["request_sent"]), ("stopping", True, False))
                        if action == "info":
                            self.assertTrue(result["busy"])
                    self.assertEqual(self.nonblocking(f.start)["state"], "skipped")
                    self.assertEqual(f.player.speech_effect.native_trace, "native")
                    self.assertEqual(f.player._request.call_count, 1)
                f.wait_deferred()
                f.player._request.assert_called_with("reset", {}, reply_timeout=STOP_REPLY_TIMEOUT)
                f.run_timers()
                self.assert_playbacks(f, SPEAK, CALM)
                info = f.action("info")
                f.player._request.assert_called_with("info", {}, reply_timeout=STOP_REPLY_TIMEOUT)
                self.assertEqual(info["state"], expected)
                self.assertFalse(info["speech_stop_pending"])
                self.assertEqual(info["speech_release"], response)
                self.assertEqual(info["speech_effect"]["showing"], None if response["accepted"] else "on_speaking")
                self.assertTrue(f.action("reset")["accepted"])
                self.assertEqual(f.action("info")["state"], "ready")

    def test_failed_stop_survives_live_info_until_explicit_retry(self):
        f = self.fixture()
        f.start()
        f.responses.extend([REJECTED, UNKNOWN])
        self.assertEqual(f.action("stop")["state"], "rejected")
        for ready in (False, True, None):
            query = UNKNOWN if ready is None else {"service_ready": ready, "service": "/fixture"}
            with patch.object(f.player, "_request", return_value=query):
                info = f.action("info")
            self.assertEqual((info["state"], info["speech_release"]), ("rejected", REJECTED))
            self.assertIs(info["service_ready"], ready)
            self.assertFalse(info["request_sent"] or info["speech_effect"]["active"])
        self.assertEqual(f.action("stop")["state"], "unknown")
        self.assertEqual(f.action("stop")["state"], "idle")
        self.assert_playbacks(f, SPEAK, CALM, CALM, CALM)
        self.assertEqual(f.action("start")["state"], "ready")
        self.assertEqual(f.action("info")["state"], "ready")

    def test_driver_shutdown_invalidates_queued_hooks_and_late_timers(self):
        f = self.fixture({"effects": {"on_speaking": {"e_path": VIDEO, "repeat": 0}}})
        self.assertFalse(f.playbacks)
        f.start()
        f.idle()
        with f.player.lock:
            shutdown = threading.Thread(target=f.media.stop, daemon=True)
            shutdown.start()
            self.assertTrue(f.player.closed.wait(1))
        shutdown.join(2)
        self.assertFalse(shutdown.is_alive())
        f.player._request.assert_called_with("reset", {}, reply_timeout=STOP_REPLY_TIMEOUT, release=True)
        f.expression.stop()
        f.run_timers()
        result = f.action("start")
        self.assertEqual((result["state"], result["accepted"], result["request_sent"]), ("error", False, False))
        self.assertIsNone(result["playback_completed"])
        self.assert_playbacks(f, (VIDEO, 0), CALM)

        f = self.fixture()
        f.start()
        with f.player.lock:
            self.assertEqual(self.nonblocking(f.idle)["state"], "scheduled")
            self.nonblocking(f.media.stop, timeout=2)
            self.assertTrue(f.player.closed.is_set())
        f.wait_deferred()
        self.assertEqual(f.start()["state"], "skipped")
        self.assertIsNone(f.player.speech_effect._deferred_thread)
        self.assert_playbacks(f, SPEAK)

    def test_shutdown_during_preparation_releases_only_automatic_content(self):
        for manual in (False, True):
            f = self.fixture({}, preset="builtin")
            f.start()
            if manual:
                f.action("play_video", path=VIDEO, loop_count=0)

            def prepare():
                self.assertEqual(f.expression.dispatch("reset", {})["state"], "busy")
                self.assertEqual(f.hook("on_error")["state"], "scheduled")
                self.nonblocking(f.expression.stop, timeout=2)
                f.wait_deferred()
                self.assert_playbacks(f, SPEAK, (VIDEO, 0) if manual else CALM)
                return {"path": GUIDE}

            result = f.player.submit("play_video", {}, "screen_media", prepare=prepare)
            self.assertFalse(result["request_sent"])
            self.assert_playbacks(f, SPEAK, (VIDEO, 0) if manual else CALM)

    def test_shutdown_before_send_only_allows_the_final_release(self):
        f = self.fixture()
        f.start()
        player = f.player
        shutdown = threading.Thread(target=player.stop, daemon=True)

        def pause(action, args, **kwargs):
            if action == "play_video":
                shutdown.start()
                self.assertTrue(player.closed.wait(1))
            return ScreenPlayer._request(player, action, args, **kwargs)

        player._request.side_effect = pause
        with patch.object(player.worker, "is_alive", return_value=True), patch.object(player, "channel") as wire:
            wire.recv.side_effect = lambda: dict(ACCEPTED, id=player.counter)
            result = f.action("play_video", path=VIDEO, loop_count=0)
            shutdown.join(2)
            self.assertFalse(shutdown.is_alive())
            self.assertFalse(result["request_sent"])
            self.assertEqual([c.args[0]["action"] for c in wire.send.call_args_list], ["reset"])


class NativeSpeechTest(ScreenCase):
    def setUp(self):
        clock = patch("screen_speech.monotonic", return_value=10.0)
        self.clock = clock.start()
        self.addCleanup(clock.stop)
        self.events, self.since = Queue(maxsize=8), NS(value=1.0)
        node, qos = Mock(), object()
        self.listener = self.subscribe(node, qos)
        node.create_subscription.assert_called_once_with(object, "/interaction/tts_status", self.listener.observe, qos)
        node.create_timer.assert_called_once_with(.25, self.listener.tick)

    def subscribe(self, node, qos=None):
        with patch.dict(sys.modules, {"aimdk_msgs.msg": NS(TtsStatus=object),
                                      "rclpy.qos": NS(qos_profile_sensor_data=qos)}):
            return NativeSpeech(node, self.events, self.since)

    def send(self, trace, *statuses, domain=DOMAIN):
        for status in statuses:
            self.listener.observe(NS(trace_id=trace, domain=domain, tts_status=NS(value=status)))

    def drain(self):
        return [self.events.get_nowait() for _ in range(self.events.qsize())]

    def test_timer_failure_removes_the_partial_subscription(self):
        node = Mock()
        node.create_timer.side_effect = RuntimeError("no timer")
        self.assertRaises(RuntimeError, self.subscribe, node)
        node.destroy_subscription.assert_called_once_with(node.create_subscription.return_value)

    def test_inactive_and_previous_canvas_cannot_hold_new_face(self):
        self.since.value = 0
        self.listener.tick()
        self.send(A, 1)
        self.since.value = 2
        self.send(A, 2)
        self.send(B, 1)
        self.since.value = 3
        self.send(B, 2)
        self.send(C, 1, 3)
        self.assertEqual(self.drain(), [(10, BEGIN, B), (10, BEGIN, C), (10, END, C)])

    def test_only_motus_progress_and_normalized_firmware_traces(self):
        for trace, domain in ((A, "other"), (A, ""), (A + "_12", DOMAIN), (A + "_bad!", ""),
                              (A[:-1], DOMAIN), (A.upper(), DOMAIN), ("other", DOMAIN)):
            self.send(trace, 1, domain=domain)
        self.send(A, 0, 6, 8)
        self.assertFalse(self.drain())
        self.send(A + "_145z7tKg8FcZ530DKmvZo2g", 2, domain="")
        self.send(A, 1, 2)
        self.send(A, 4, domain="other")
        self.assertEqual(self.drain(), [(10, BEGIN, A)])
        self.send(A + "_x1", 3, domain="")
        self.assertEqual(self.drain(), [(10, END, A)])

    def test_terminal_before_progress_and_duplicate_status(self):
        for n, terminal in enumerate((3, 4, 5, 7)):
            early, started = (f"q1-tts-{i:032x}" for i in (2 * n, 2 * n + 1))
            self.send(early, terminal, 2)
            self.send(started, 1, terminal, terminal, 2)
            self.assertEqual(self.drain(), [(10, BEGIN, started), (10, END, started)])

    def test_overlap_and_late_progress_release_only_newest_face(self):
        with patch("speech_face.time", NS(monotonic=lambda: 9.0)):
            f = self.fixture()
        for trace, status in ((A, 2), (B, 2), (A, 2), (C, 2), (B, 2), (C, 3), (A, 4), (A, 2), (B, 2)):
            self.send(trace, status)
        events = self.drain()
        self.assertEqual(events, [(10, BEGIN, trace) for trace in (A, B, C)])
        self.send(B, 4)
        last = self.drain()
        self.assertEqual(last, [(10, END, C)])
        # Ignore the previous canvas (before t=9) and survive a bad hook before idle.
        queued = [(7, BEGIN, "old"), (8, END, "old"), *events, (10, "private-hook", C), *last, EOFError()]
        with patch.object(f.player.events, "get", side_effect=queued), patch("builtins.print") as log:
            f.player._listen()
        log.assert_called_once_with("[screen_media] native speech hook failed: ValueError", flush=True)
        self.assertEqual(f.info()["speech_seq"], 3)
        self.assert_playbacks(f, SPEAK)
        f.run_timers(.3)
        self.assert_playbacks(f, SPEAK, CALM)
        self.assertEqual(f.action("info")["last_request"]["action"], END)

    def test_missing_terminal_has_fixed_deadline_per_sentence(self):
        self.send(A, 1)
        self.clock.return_value += 1
        self.send(B, 1)
        self.send(A, 2)
        self.drain()
        self.clock.return_value = 10 + PLAYBACK_TIMEOUT_S
        self.listener.tick()
        self.assertEqual(set(self.listener.active), {B})
        self.assertFalse(self.drain())
        self.clock.return_value += 1
        self.listener.tick()
        self.send(A, 2)
        self.send(B, 3)
        self.assertEqual(self.drain(), [(11 + PLAYBACK_TIMEOUT_S, END, B)])

    def test_full_queue_retains_original_time_but_never_replays_finished_speech(self):
        self.events = self.listener.events = Queue(maxsize=1)
        self.send(A, 1)
        self.send(B, 2)
        self.send(A, 4)
        self.assertEqual(self.drain(), [(10, BEGIN, A)])
        self.clock.return_value = 11
        self.listener.tick()
        self.send(C, 1, 4)
        self.send(B, 3)
        self.assertEqual(self.drain(), [(10, BEGIN, B)])
        self.clock.return_value = 12
        self.listener.tick()
        self.assertEqual(self.drain(), [(11, END, B)])

    def test_closed_queue_discards_pending_event(self):
        for error in (BrokenPipeError, OSError, ValueError):
            with patch.object(self.events, "put_nowait", side_effect=error) as put:
                self.listener.pending = (10, BEGIN, A)
                self.listener._flush()
                self.listener._flush()
                put.assert_called_once()
                self.assertIsNone(self.listener.announced)

    def test_lost_status_does_not_fill_up_tracking_forever(self):
        for i in range(100):
            self.send(f"q1-tts-{i:032x}", 1)
        self.assertEqual(len(self.listener.active), MAX_PLAYING)
        self.assertLessEqual(len(self.listener.finished), 64)
        self.drain()
        self.listener.tick()
        self.assertEqual(self.drain(), [(10, BEGIN, f"q1-tts-{99:032x}")])
