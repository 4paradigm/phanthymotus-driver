"""Offline unit tests for UBTECH U1 Pro `face_play.py` state arbitration.

All timing, stage escalation, delayed `min_preempt_sec` transitions, multi-sentence
speech-end grace, error hold, manual priority, and configuration rules run with a
deterministic fake clock and timer queue — no ROS 2 or real `time.sleep` calls.
"""

from __future__ import annotations

import sys
import unittest
from pathlib import Path

DEVICE_DIR = Path(__file__).resolve().parent
if str(DEVICE_DIR) not in sys.path:
    sys.path.insert(0, str(DEVICE_DIR))

from face_play import (  # noqa: E402
    AUTO_STALE_TIMEOUT_SEC,
    DEFAULT_ERROR_HOLD_SEC,
    DEFAULT_MANUAL_HOLD_SEC,
    DEFAULT_MIN_PREEMPT_SEC,
    DEFAULT_SPEECH_END_GRACE_SEC,
    HOOKS,
    MAX_SPEECH_FALLBACK_RESCHEDULES,
    SPEECH_IDLE_FALLBACK_SEC,
    SPEECH_MAX_NO_IDLE_SEC,
    U1FaceArbiter,
    build_emotion_prompt_guide,
    parse_face_play_config,
    resolve_expression_name,
    resolve_play_steps,
)


CATALOG = {
    "blink": ("A001", "眨眼"),
    "gaze": ("A003", "注视"),
    "open_mouth": ("A006", "张嘴"),
    "smile": ("A007", "笑"),
    "laugh": ("A033", "大笑"),
    "confused": ("A025", "困惑"),
    "thinking": ("A029", "思考"),
    "happy": ("A023", "开心"),
}


class Clock:
    def __init__(self, start: float = 100.0):
        self.now = start

    def __call__(self) -> float:
        return self.now


class TimerQueue:
    def __init__(self, clock: Clock):
        self.clock = clock
        self._items: list[tuple[float, int, object]] = []
        self._seq = 0

    def schedule(self, delay: float, callback) -> None:
        self._seq += 1
        self._items.append((self.clock.now + max(0.0, float(delay)), self._seq, callback))

    def advance(self, seconds: float) -> list[object]:
        target = self.clock.now + seconds
        results = []
        while True:
            due = [item for item in self._items if item[0] <= target + 1e-9]
            if not due:
                break
            due.sort(key=lambda item: (item[0], item[1]))
            when, seq, callback = due[0]
            self._items = [item for item in self._items if item[1] != seq]
            self.clock.now = when
            results.append(callback())
        self.clock.now = target
        return results

    def pending_count(self) -> int:
        return len(self._items)


class FakeBackend:
    """In-memory stand-in for `AudioPlugin`'s `u1_action` queue contract."""

    def __init__(self, clock: Clock):
        self.clock = clock
        self.calls: list[tuple] = []
        self.manual_busy = False
        self.manual_at = float("-inf")
        self.speech_playing = False
        self._auto: dict | None = None
        self.reject_reason: str | None = None
        self.on_play_auto = None
        self._seq = 0

    def is_manual_busy(self) -> bool:
        return self.manual_busy

    def last_manual_at(self) -> float:
        return self.manual_at

    def is_speech_playing(self, _now: float | None = None) -> bool:
        return self.speech_playing

    def active_auto(self, now: float | None = None) -> dict | None:
        current = self.clock() if now is None else now
        if self._auto is None:
            return None
        if current - self._auto["started_at"] > AUTO_STALE_TIMEOUT_SEC:
            self._auto = None
            return None
        return dict(self._auto)

    def play_auto(
        self,
        expression_name: str,
        legacy_action: str,
        hook: str,
        *,
        preempt: bool = False,
        abort_if=None,
    ) -> dict:
        if abort_if is not None and abort_if():
            return {"accepted": False, "reason": "superseded"}
        if callable(self.on_play_auto):
            self.on_play_auto(hook, expression_name)
        now = self.clock()
        if self.reject_reason:
            return {"accepted": False, "reason": self.reject_reason}
        if self.manual_busy:
            return {"accepted": False, "reason": "vendor_action_busy"}
        if self._auto is not None:
            age = now - self._auto["started_at"]
            if not preempt and age < AUTO_STALE_TIMEOUT_SEC:
                return {"accepted": False, "reason": "auto_action_active"}
            self.calls.append(("interrupt_auto", self._auto["expression"]))
        self._seq += 1
        vendor_uuid = f"auto-uuid-{self._seq}"
        self._auto = {
            "expression": expression_name,
            "action_code": legacy_action,
            "hook": hook,
            "started_at": now,
            "vendor_uuid": vendor_uuid,
        }
        self.calls.append(("play_auto", hook, expression_name, legacy_action, preempt))
        return {"accepted": True, "vendor_uuid": vendor_uuid}

    def cancel_auto(self, expected_vendor_uuid: str | None = None) -> dict:
        if self._auto is None:
            return {"state": "idle", "interrupted": False}
        if expected_vendor_uuid is not None and self._auto.get("vendor_uuid") != expected_vendor_uuid:
            return {"state": "idle", "interrupted": False}
        self.calls.append(("cancel_auto", self._auto["expression"]))
        self._auto = None
        return {"state": "idle", "interrupted": True}

    def finish_auto(self, arbiter: U1FaceArbiter, *, success: bool = True) -> None:
        if self._auto is None:
            return
        vendor_uuid = self._auto["vendor_uuid"]
        self._auto = None
        arbiter.on_playback_finished(vendor_uuid, success)


class U1FaceArbiterTests(unittest.TestCase):
    def setUp(self):
        self.clock = Clock()
        self.timers = TimerQueue(self.clock)
        self.backend = FakeBackend(self.clock)
        self.arbiter = U1FaceArbiter(
            self.backend,
            CATALOG,
            {"auto_enabled": True},
            clock=self.clock,
            schedule=self.timers.schedule,
        )
        self.arbiter.set_canvas_active(True, "inst-1")

    def test_inactive_canvas_ignores_all_hooks_and_multi_instance_stop_tracks_refs(self):
        # Default config fails closed (`auto_enabled=False`) even without config.yaml.
        default_arbiter = U1FaceArbiter(self.backend, CATALOG, clock=self.clock, schedule=self.timers.schedule)
        self.assertFalse(default_arbiter.config_snapshot()["auto_enabled"])
        default_arbiter.set_canvas_active(True, "a")
        self.assertEqual(default_arbiter.on_hook("on_thinking"), {"state": "skipped", "reason": "auto_disabled"})

        fresh = U1FaceArbiter(
            self.backend, CATALOG, {"auto_enabled": True}, clock=self.clock, schedule=self.timers.schedule
        )
        for hook in HOOKS:
            self.assertEqual(fresh.on_hook(hook), {"state": "skipped", "reason": "card_not_started"})
        self.assertEqual(self.backend.calls, [])

        self.assertTrue(fresh.set_canvas_active(True, "a"))
        self.assertTrue(fresh.set_canvas_active(True, "b"))
        self.assertTrue(fresh.set_canvas_active(False, "a"))
        self.assertEqual(fresh.on_hook("on_thinking")["state"], "playing")
        self.assertFalse(fresh.set_canvas_active(False, "b"))
        self.assertEqual(fresh.on_hook("on_speaking")["reason"], "card_not_started")

    def test_fast_llm_turn_delays_speaking_preemption_until_min_preempt_sec(self):
        first = self.arbiter.on_hook("on_thinking")
        self.assertEqual(first["state"], "playing")
        self.assertEqual(first["expression"], "thinking")

        # LLM starts speaking 0.3s later (< min_preempt_sec = 1.0s): schedules smooth switch.
        self.timers.advance(0.3)
        scheduled = self.arbiter.on_hook("on_speaking")
        self.assertEqual(scheduled["state"], "scheduled")
        self.assertAlmostEqual(scheduled["delay_s"], DEFAULT_MIN_PREEMPT_SEC - 0.3, places=3)
        self.assertEqual(len(self.backend.calls), 1)

        # Before 1.0s total elapsed, still on `thinking`.
        self.timers.advance(0.5)
        self.assertEqual(self.arbiter.showing, "on_thinking")

        # Reaching 1.0s triggers the delayed preemption into `smile`.
        self.timers.advance(0.25)
        self.assertEqual(self.arbiter.showing, "on_speaking")
        self.assertEqual(self.arbiter.showing_expression, "smile")
        self.assertEqual(
            self.backend.calls[-2:],
            [
                ("interrupt_auto", "thinking"),
                ("play_auto", "on_speaking", "smile", "A007", True),
            ],
        )

    def test_normal_llm_turn_preempts_thinking_immediately_after_min_preempt_sec(self):
        self.assertEqual(self.arbiter.on_hook("on_thinking")["state"], "playing")
        self.timers.advance(1.4)
        second = self.arbiter.on_hook("on_speaking")
        self.assertEqual(second["state"], "playing")
        self.assertTrue(second["preempted"])
        self.assertEqual(second["expression"], "smile")

    def test_multi_sentence_speech_grace_avoids_inter_sentence_blinks(self):
        self.assertEqual(self.arbiter.on_hook("on_speaking")["state"], "playing")

        # Sentence 1 ends at t+1.0s; Sentence 2 starts 0.15s later (< 0.4s grace).
        self.timers.advance(1.0)
        self.assertEqual(self.arbiter.on_hook("on_idle")["state"], "scheduled")
        self.timers.advance(0.15)
        again = self.arbiter.on_hook("on_speaking")
        self.assertEqual(again, {"state": "skipped", "reason": "already_playing"})

        # Sentence 1's grace timer expires at t+1.4s and is ignored because speech continued.
        outcomes = self.timers.advance(0.35)
        self.assertEqual(outcomes[0], {"state": "skipped", "reason": "speech_continued"})
        self.assertTrue(self.arbiter.speaking)
        self.assertEqual(len(self.backend.calls), 1)

        # Short utterance ends while `smile` is still running: let the smile finish naturally.
        self.assertEqual(self.arbiter.on_hook("on_idle")["state"], "scheduled")
        outcomes = self.timers.advance(DEFAULT_SPEECH_END_GRACE_SEC + 0.05)
        self.assertEqual(outcomes[0], {"state": "skipped", "reason": "let_speaking_finish"})
        self.assertFalse(self.arbiter.speaking)

    def test_long_speech_plays_closing_blink_once_speech_ends_after_smile_completed(self):
        self.assertEqual(self.arbiter.on_hook("on_speaking")["state"], "playing")
        # 6.4s `smile` finishes naturally while long TTS explanation continues to 10s.
        self.timers.advance(6.4)
        self.backend.finish_auto(self.arbiter)
        self.assertIsNone(self.arbiter.showing)
        self.assertTrue(self.arbiter.speaking)

        self.timers.advance(3.6)
        self.assertEqual(self.arbiter.on_hook("on_idle")["state"], "scheduled")
        outcomes = self.timers.advance(DEFAULT_SPEECH_END_GRACE_SEC + 0.05)
        self.assertEqual(outcomes[0]["state"], "playing")
        self.assertEqual(outcomes[0]["hook"], "on_idle")
        self.assertEqual(outcomes[-1]["expression"], "happy")

    def test_silent_turn_settlement_handles_short_medium_and_long_thinking_turns(self):
        # 1) A silent turn that never triggered a face produces no unsolicited blink.
        self.assertEqual(self.arbiter.on_hook("on_idle"), {"state": "skipped", "reason": "already_idle"})

        # 2) Ultra-short silent turn (< 1.0s) waits until min_preempt_sec then settles with blink.
        self.assertEqual(self.arbiter.on_hook("on_thinking")["state"], "playing")
        self.timers.advance(0.4)
        settled = self.arbiter.on_hook("on_idle")
        self.assertEqual(settled["state"], "scheduled")
        self.timers.advance(0.7)
        self.assertEqual(self.arbiter.showing, "on_idle")
        self.assertEqual(self.arbiter.showing_expression, "happy")
        self.backend.finish_auto(self.arbiter)

        # 3) Long silent turn (10s): `thinking` finishes at 7.3s, `on_hearing` stays blocked at 8.5s,
        #    and `on_idle` at 10s still plays the closing happy once.
        self.timers.advance(5.0)
        self.arbiter.configure({"on_hearing": "gaze"})
        self.assertEqual(self.arbiter.on_hook("on_thinking")["state"], "playing")
        self.timers.advance(7.3)
        self.backend.finish_auto(self.arbiter)
        self.timers.advance(1.2)
        self.assertEqual(self.arbiter.on_hook("on_hearing"), {"state": "skipped", "reason": "busy_state"})
        self.timers.advance(1.5)
        closing = self.arbiter.on_hook("on_idle")
        self.assertEqual(closing["state"], "playing")
        self.assertEqual(closing["expression"], "happy")
        self.backend.finish_auto(self.arbiter)
        self.assertEqual(self.arbiter.on_hook("on_idle"), {"state": "skipped", "reason": "already_idle"})

    def test_silent_turn_cancels_thinking_when_on_idle_is_disabled(self):
        self.arbiter.configure({"on_idle": "off"})
        self.assertEqual(self.arbiter.on_hook("on_thinking")["state"], "playing")
        self.timers.advance(1.5)
        result = self.arbiter.on_hook("on_idle")
        self.assertEqual(result, {"state": "stopped", "hook": "on_idle"})
        self.assertEqual(self.backend.calls[-1], ("cancel_auto", "thinking"))

    def test_hearing_is_suppressed_while_busy_and_recovers_after_speech(self):
        self.arbiter.configure({"on_hearing": "gaze"})
        self.assertEqual(self.arbiter.on_hook("on_speaking")["state"], "playing")
        self.timers.advance(1.0)
        self.assertEqual(self.arbiter.on_hook("on_hearing"), {"state": "skipped", "reason": "busy_state"})

        # Finish speech and wait past cooldown: `on_hearing` works normally again.
        self.backend.finish_auto(self.arbiter)
        self.arbiter.on_hook("on_idle")
        self.timers.advance(DEFAULT_SPEECH_END_GRACE_SEC + 3.0)
        self.backend.finish_auto(self.arbiter)
        heard = self.arbiter.on_hook("on_hearing")
        self.assertEqual(heard["state"], "playing")
        self.assertEqual(heard["expression"], "gaze")

    def test_error_hold_protects_confused_then_falls_back_to_speaking_or_idle(self):
        self.arbiter.configure({"on_hearing": "gaze"})
        # Agent Core fires `on_error`; perception TTS then speaks an apology (`on_speaking`).
        err = self.arbiter.on_hook("on_error")
        self.assertEqual(err["state"], "playing")
        self.assertEqual(err["hook"], "on_error")
        self.assertEqual(err["expression"], "confused")
        self.assertEqual(self.arbiter.on_hook("on_speaking")["reason"], "error_hold")
        self.assertTrue(self.arbiter.speaking)

        self.timers.advance(1.2)
        self.assertEqual(self.arbiter.on_hook("on_hearing")["reason"], "error_hold")

        # Hold expires at 3.0s while speech is STILL ongoing -> transitions to `smile`.
        outcomes = self.timers.advance(DEFAULT_ERROR_HOLD_SEC - 1.2 + 0.05)
        self.assertEqual(outcomes[0]["state"], "playing")
        self.assertEqual(outcomes[0]["hook"], "on_speaking")
        self.assertEqual(outcomes[0]["expression"], "smile")

        # Now test short error apology that ends BEFORE error_hold_sec expires.
        self.backend.finish_auto(self.arbiter)
        self.timers.advance(5.0)
        self.assertEqual(self.arbiter.on_hook("on_error")["hook"], "on_error")
        self.assertEqual(self.arbiter.on_hook("on_speaking")["reason"], "error_hold")
        self.timers.advance(0.8)
        self.arbiter.on_hook("on_idle")
        self.timers.advance(DEFAULT_SPEECH_END_GRACE_SEC + 0.05)
        self.assertFalse(self.arbiter.speaking)
        outcomes = self.timers.advance(DEFAULT_ERROR_HOLD_SEC)
        self.assertEqual(outcomes[-1], {"state": "idle"})

    def test_manual_hold_sibling_busy_cooldown_and_stale_recovery(self):
        # Active manual call blocks even `on_error`.
        self.backend.manual_busy = True
        self.assertEqual(self.arbiter.on_hook("on_error")["reason"], "vendor_action_busy")
        self.backend.manual_busy = False

        # Manual hold blocks normal hooks for `manual_hold_sec`, while `on_error` can still report failure.
        self.arbiter.note_manual_play("happy", "manual-uuid-1")
        self.timers.advance(2.0)
        self.assertEqual(self.arbiter.on_hook("on_thinking")["reason"], "manual_hold")
        self.timers.advance(DEFAULT_MANUAL_HOLD_SEC)
        self.assertEqual(self.arbiter.on_hook("on_thinking")["state"], "playing")

        # Cooldown blocks immediate duplicate trigger after completion.
        self.timers.advance(0.5)
        self.backend.finish_auto(self.arbiter)
        self.assertEqual(self.arbiter.on_hook("on_thinking")["reason"], "cooldown")

        # Stale auto playback recovers cleanly after AUTO_STALE_TIMEOUT_SEC if callback was lost.
        self.timers.advance(3.0)
        self.assertEqual(self.arbiter.on_hook("on_thinking")["state"], "playing")
        self.timers.advance(AUTO_STALE_TIMEOUT_SEC + 1.0)
        self.assertIsNone(self.arbiter.info()["showing"])
        self.assertEqual(self.arbiter.on_hook("on_thinking")["state"], "playing")

    def test_config_validation_rejects_bad_types_and_unknown_expressions(self):
        cfg = parse_face_play_config(
            {"on_kws_wakeup": "happy", "on_idle": "off", "cooldown_sec": 4},
            CATALOG,
            strict=True,
        )
        self.assertEqual(cfg["effects"]["on_kws_wakeup"], "happy")
        self.assertIsNone(cfg["effects"]["on_idle"])
        self.assertEqual(cfg["cooldown_sec"], 4.0)

        for bad in (
            "not-a-dict",
            {"auto_enabled": "yes"},
            {"cooldown_sec": True},
            {"cooldown_sec": 0.1},
            {"manual_hold_sec": -1},
            {"effects": "bad"},
            {"effects": {"on_dance": "smile"}},
            {"on_thinking": "nonexistent_face"},
            {"on_thinking": 123},
        ):
            with self.assertRaises(ValueError, msg=repr(bad)):
                parse_face_play_config(bad, CATALOG, strict=True)  # type: ignore[arg-type]

    def test_core_turn_end_on_idle_does_not_end_speaking_early(self):
        self.arbiter.configure({"on_hearing": "gaze"})

        # Ordering B: Agent Core fires `on_thinking`, TTS fires `on_speaking`, then Core
        # exits `_one_turn` early and fires `on_idle` while TTS continues speaking for 6s.
        self.assertEqual(self.arbiter.on_hook("on_thinking")["state"], "playing")
        self.timers.advance(1.2)
        self.assertEqual(self.arbiter.on_hook("on_speaking")["state"], "playing")
        self.timers.advance(0.5)
        early_idle = self.arbiter.on_hook("on_idle")
        self.assertEqual(early_idle, {"state": "skipped", "reason": "turn_end_while_speaking"})

        # Even 3.0s later (well past 0.4s grace), `speaking` remains True and `on_hearing` yields.
        self.timers.advance(3.0)
        self.assertTrue(self.arbiter.speaking)
        self.assertEqual(self.arbiter.on_hook("on_hearing")["reason"], "busy_state")

        # Smile motion finishes at 6.4s, then TTS finishes at 7.5s and fires its `on_idle`.
        self.timers.advance(3.5)
        self.backend.finish_auto(self.arbiter)
        self.assertEqual(self.arbiter.on_hook("on_idle")["state"], "scheduled")
        outcomes = self.timers.advance(DEFAULT_SPEECH_END_GRACE_SEC + 0.05)
        self.assertFalse(self.arbiter.speaking)
        self.assertEqual(outcomes[-1]["state"], "playing")
        self.assertEqual(outcomes[-1]["expression"], "happy")
        self.backend.finish_auto(self.arbiter)

        # Ordering A: TTS fires `on_idle` first, followed 10ms later by Core's `on_idle`.
        self.timers.advance(5.0)
        self.assertEqual(self.arbiter.on_hook("on_thinking")["state"], "playing")
        self.timers.advance(1.2)
        self.assertEqual(self.arbiter.on_hook("on_speaking")["state"], "playing")
        self.timers.advance(6.5)
        self.backend.finish_auto(self.arbiter)
        self.assertEqual(self.arbiter.on_hook("on_idle")["reason"], "turn_end_while_speaking")
        self.timers.advance(0.01)
        self.assertEqual(self.arbiter.on_hook("on_idle")["state"], "scheduled")
        outcomes = self.timers.advance(DEFAULT_SPEECH_END_GRACE_SEC + 0.05)
        self.assertFalse(self.arbiter.speaking)
        self.assertEqual(outcomes[-1]["expression"], "happy")
        self.backend.finish_auto(self.arbiter)

        # Crash fallback: if the second `on_idle` is lost, `SPEECH_IDLE_FALLBACK_SEC` heals `speaking`.
        self.timers.advance(5.0)
        self.assertEqual(self.arbiter.on_hook("on_thinking")["state"], "playing")
        self.timers.advance(1.2)
        self.assertEqual(self.arbiter.on_hook("on_speaking")["state"], "playing")
        self.backend.finish_auto(self.arbiter)
        self.assertEqual(self.arbiter.on_hook("on_idle")["reason"], "turn_end_while_speaking")
        self.timers.advance(SPEECH_IDLE_FALLBACK_SEC + 0.1)
        self.assertFalse(self.arbiter.speaking)

    def test_live_backend_speech_stream_prevents_premature_speech_end(self):
        self.backend.speech_playing = True
        self.assertEqual(self.arbiter.on_hook("on_speaking")["state"], "playing")
        self.assertEqual(self.arbiter.on_hook("on_idle")["state"], "scheduled")

        # Advance 0.5s and 2.5s while audio is still streaming: `speaking` stays True!
        self.timers.advance(0.5)
        self.assertTrue(self.arbiter.speaking)
        self.timers.advance(2.5)
        self.assertTrue(self.arbiter.speaking)

        # Once the audio stream stops, the rescheduled grace timer settles `speaking` to False.
        self.backend.finish_auto(self.arbiter)
        self.backend.speech_playing = False
        self.timers.advance(DEFAULT_SPEECH_END_GRACE_SEC + 0.1)
        self.assertFalse(self.arbiter.speaking)
        self.assertEqual(self.arbiter.showing_expression, "happy")

    def test_backend_play_auto_runs_without_holding_arbiter_lock(self):
        lock_was_free = []

        def check_lock(_hook, _expr):
            acquired = self.arbiter._lock.acquire(blocking=False)
            lock_was_free.append(acquired)
            if acquired:
                self.arbiter._lock.release()
            # Concurrent playback completion arriving mid-RPC must not block.
            if self.backend._auto is not None:
                self.arbiter.on_playback_finished(self.backend._auto["vendor_uuid"], True)

        self.backend.on_play_auto = check_lock
        self.assertEqual(self.arbiter.on_hook("on_thinking")["state"], "playing")
        self.timers.advance(1.5)
        self.assertEqual(self.arbiter.on_hook("on_speaking")["state"], "playing")
        self.assertEqual(lock_was_free, [True, True])

    def test_superseded_auto_orphan_cleanup_does_not_cancel_newer_expression(self):
        class PreemptedDuringReturnBackend(FakeBackend):
            def __init__(self, clock, arbiter_ref):
                super().__init__(clock)
                self._arbiter_ref = arbiter_ref

            def play_auto(self, *args, **kwargs):
                result = super().play_auto(*args, **kwargs)
                if args[2] == "on_thinking":
                    self.clock.now += 2.0
                    newer = self._arbiter_ref[0].on_hook("on_speaking")
                    assert newer["state"] == "playing"
                return result

        arbiter_ref = []
        backend = PreemptedDuringReturnBackend(self.clock, arbiter_ref)
        arbiter = U1FaceArbiter(
            backend, CATALOG, {"auto_enabled": True}, clock=self.clock, schedule=self.timers.schedule
        )
        arbiter_ref.append(arbiter)
        arbiter.set_canvas_active(True, "inst-1")

        old_res = arbiter.on_hook("on_thinking")
        self.assertEqual(old_res, {"state": "skipped", "reason": "superseded"})
        self.assertEqual(arbiter.showing, "on_speaking")
        self.assertEqual(arbiter.showing_expression, "smile")
        self.assertIsNotNone(backend.active_auto(self.clock()))
        self.assertEqual(backend.active_auto(self.clock())["expression"], "smile")
        self.assertNotIn(("cancel_auto", "smile"), backend.calls)

    def test_speaking_auto_recovers_when_all_on_idle_hooks_are_lost(self):
        self.arbiter.configure({"on_hearing": "gaze"})
        self.assertEqual(self.arbiter.on_hook("on_speaking")["state"], "playing")
        self.backend.finish_auto(self.arbiter)

        # No `on_idle` ever arrives; after SPEECH_MAX_NO_IDLE_SEC, `speaking` self-heals.
        self.timers.advance(SPEECH_MAX_NO_IDLE_SEC + 1.0)
        self.assertFalse(self.arbiter.speaking)
        self.backend.finish_auto(self.arbiter)
        self.timers.advance(3.0)
        self.assertEqual(self.arbiter.on_hook("on_hearing")["state"], "playing")

        # If audio is genuinely still streaming past 60s, the fallback extends instead of cutting off.
        self.timers.advance(3.0)
        self.backend.speech_playing = True
        self.assertEqual(self.arbiter.on_hook("on_speaking")["state"], "playing")
        self.timers.advance(SPEECH_MAX_NO_IDLE_SEC + 1.0)
        self.assertTrue(self.arbiter.speaking)
        self.backend.speech_playing = False
        self.timers.advance(6.0)
        self.assertFalse(self.arbiter.speaking)


    def test_old_speech_timer_leaves_new_turn_thinking_active(self):
        self.arbiter.configure({"speech_end_grace_sec": 0.8, "min_preempt_sec": 0.3})
        self.arbiter.on_hook("on_speaking")
        self.backend.finish_auto(self.arbiter)
        self.arbiter.on_hook("on_idle")
        self.timers.advance(0.1)
        self.assertEqual(self.arbiter.on_hook("on_thinking")["state"], "playing")

        self.timers.advance(0.75)
        self.assertFalse(self.arbiter.speaking)
        self.assertEqual(self.backend.active_auto()["expression"], "thinking")
        self.assertNotIn(("interrupt_auto", "thinking"), self.backend.calls)
        self.assertEqual(self.arbiter.on_hook("on_idle")["expression"], "happy")

    def test_emotion_resolution_and_prompt_guide_follow_available_catalog(self):
        full_catalog = {
            **CATALOG,
            "sad": ("A021", "伤心/难过"),
            "surprised": ("A022", "惊讶"),
            "laugh": ("A033", "大笑"),
            "shy": ("A018", "害羞"),
            "got_it": ("A030", "想到了"),
        }
        # Canonical names, Chinese catalog labels (including slash-separated), and aliases resolve cleanly.
        self.assertEqual(resolve_expression_name("  HAPPY ", full_catalog), "happy")
        self.assertEqual(resolve_expression_name("开心", full_catalog), "happy")
        self.assertEqual(resolve_expression_name("伤心", full_catalog), "sad")
        self.assertEqual(resolve_expression_name("难过", full_catalog), "sad")
        self.assertEqual(resolve_expression_name("welcome", full_catalog), "happy")
        self.assertEqual(resolve_expression_name("sorry", full_catalog), "sad")
        self.assertEqual(resolve_expression_name("抱歉", full_catalog), "sad")
        self.assertEqual(resolve_expression_name("wow", full_catalog), "surprised")
        self.assertEqual(resolve_expression_name("搞笑", full_catalog), "laugh")
        self.assertEqual(resolve_expression_name("eureka", full_catalog), "got_it")

        # Unknown inputs and firmware-missing targets fail closed (`None`).
        self.assertIsNone(resolve_expression_name("not-an-emotion", full_catalog))
        self.assertIsNone(resolve_expression_name("", full_catalog))
        self.assertIsNone(resolve_expression_name(123, full_catalog))
        self.assertIsNone(resolve_expression_name("sorry", CATALOG))  # `sad` absent from minimal CATALOG

        # Prompt guide derives wording from EXPRESSION_GUIDES and only mentions available presets.
        minimal_guide = build_emotion_prompt_guide(CATALOG)
        self.assertIn("欢迎/赞美/开心回答→happy", minimal_guide)
        self.assertIn("疑惑/没听清/遇到异常→confused", minimal_guide)
        self.assertNotIn("sad", minimal_guide)
        self.assertNotIn("surprised", minimal_guide)
        self.assertEqual(build_emotion_prompt_guide({}), "")

    def test_settled_thinking_timer_respects_manual_hold_sec(self):
        # Thinking starts, silent turn ends within `min_preempt_sec` -> schedules settle timer.
        self.assertEqual(self.arbiter.on_hook("on_thinking")["state"], "playing")
        self.timers.advance(0.3)
        settled = self.arbiter.on_hook("on_idle")
        self.assertEqual(settled["state"], "scheduled")

        # Before the settle timer fires, a manual gesture runs and finishes, arming `manual_hold_sec`.
        self.timers.advance(0.2)
        self.backend.manual_at = self.clock()
        self.backend.manual_busy = False

        # Settle timer fires at t+1.0s: MUST yield to `manual_hold_sec` instead of firing `on_idle`.
        outcomes = self.timers.advance(0.6)
        self.assertEqual(outcomes[0], {"state": "skipped", "reason": "superseded"})
        self.assertNotIn("on_idle", [call[1] for call in self.backend.calls if call[0] == "play_auto"])

    def test_long_speech_keepalive_chains_rhythmic_beats_while_audio_streams(self):
        rich_catalog = {
            **CATALOG,
            "nod": ("A014", "点头"),
            "shake": ("A011", "摇头"),
            "tilt": ("A010", "歪头"),
            "got_it": ("A030", "想到了"),
        }
        arbiter = U1FaceArbiter(
            self.backend,
            rich_catalog,
            {"auto_enabled": True},
            clock=self.clock,
            schedule=self.timers.schedule,
        )
        arbiter.set_canvas_active(True, "inst-1")
        self.backend.speech_playing = True

        # Initial speaking beat plays `smile`.
        first = arbiter.on_hook("on_speaking")
        self.assertEqual(first["state"], "playing")
        self.assertEqual(first["expression"], "smile")

        # Beat 1 finishes while audio continues -> after 0.3s pause, plays `laugh`.
        self.timers.advance(5.0)
        self.backend.finish_auto(arbiter)
        outcomes = self.timers.advance(0.35)
        self.assertEqual(outcomes[0]["state"], "playing")
        self.assertEqual(outcomes[0]["expression"], "laugh")

        # Beat 2 finishes while audio continues -> returns to `smile`.
        self.timers.advance(2.5)
        self.backend.finish_auto(arbiter)
        outcomes = self.timers.advance(0.35)
        self.assertEqual(outcomes[0]["state"], "playing")
        self.assertEqual(outcomes[0]["expression"], "smile")

        self.timers.advance(3.0)
        self.backend.finish_auto(arbiter)
        outcomes = self.timers.advance(0.35)
        self.assertEqual(outcomes[0]["expression"], "smile")

        # Beat 3 finishes, audio stops before next beat -> keepalive does NOT fire.
        self.timers.advance(6.0)
        self.backend.finish_auto(arbiter)
        self.backend.speech_playing = False
        outcomes = self.timers.advance(1.25)
        self.assertEqual(outcomes[0], {"state": "skipped", "reason": "speech_not_active"})

        # Speech ends -> closing `happy` fires cleanly.
        arbiter.on_hook("on_idle")
        outcomes = self.timers.advance(DEFAULT_SPEECH_END_GRACE_SEC + 0.05)
        self.assertEqual(outcomes[0]["state"], "playing")
        self.assertEqual(outcomes[-1]["expression"], "happy")

    def test_keepalive_respects_custom_on_speaking_motion(self):
        extended = {
            **CATALOG,
            "nod": ("A014", "点头"),
        }
        arbiter = U1FaceArbiter(
            self.backend,
            extended,
            {"auto_enabled": True, "on_speaking": "nod"},
            clock=self.clock,
            schedule=self.timers.schedule,
        )
        arbiter.set_canvas_active(True, "inst-1")
        self.backend.speech_playing = True

        first = arbiter.on_hook("on_speaking")
        self.assertEqual(first["state"], "playing")
        self.assertEqual(first["expression"], "nod")

        # Keepalive must repeat the user-configured `nod`, not hardcoded `laugh`/`smile`.
        self.timers.advance(2.5)
        self.backend.finish_auto(arbiter)
        outcomes = self.timers.advance(0.35)
        self.assertEqual(outcomes[0]["state"], "playing")
        self.assertEqual(outcomes[0]["expression"], "nod")

    def test_configure_degrades_out_of_catalog_effect_without_rejecting_other_fields(self):
        # Simulate a Canvas restore on a boot where the firmware catalog is missing
        # a previously saved effect (`smile`): `configure` must still apply
        # `auto_enabled` and valid hooks instead of failing the whole call.
        partial = {"thinking": ("A029", "思考")}
        arbiter = U1FaceArbiter(
            self.backend,
            partial,
            {"auto_enabled": False},
            clock=self.clock,
            schedule=self.timers.schedule,
        )
        applied = arbiter.configure({
            "auto_enabled": True,
            "on_speaking": "smile",
            "on_thinking": "thinking",
            "on_idle": "off",
        })
        self.assertTrue(applied["auto_enabled"])
        self.assertEqual(applied["effects"]["on_speaking"], "off")
        self.assertEqual(applied["effects"]["on_thinking"], "thinking")
        self.assertEqual(applied["effects"]["on_idle"], "off")

        # Once the deferred catalog refresh arrives, `set_available` restores the
        # raw user-requested `on_speaking: "smile"` while keeping explicit `on_idle: "off"`.
        refreshed = arbiter.set_available(CATALOG)
        self.assertTrue(refreshed["auto_enabled"])
        self.assertEqual(refreshed["effects"]["on_speaking"], "smile")
        self.assertEqual(refreshed["effects"]["on_thinking"], "thinking")
        self.assertEqual(refreshed["effects"]["on_idle"], "off")

    def test_cancel_auto_rpc_busy_preserves_showing_state_and_skips(self):
        self.arbiter.configure({"on_idle": "off"})
        started = self.arbiter.on_hook("on_thinking")
        self.assertEqual(started["state"], "playing")
        expected_uuid = started["vendor_uuid"]
        self.timers.advance(1.5)

        original_cancel = self.backend.cancel_auto
        self.backend.cancel_auto = lambda expected_vendor_uuid=None: {
            "state": "busy",
            "interrupted": False,
            "reason": "rpc_busy",
        }
        try:
            result = self.arbiter.on_hook("on_idle")
        finally:
            self.backend.cancel_auto = original_cancel

        self.assertEqual(result, {"state": "skipped", "reason": "rpc_busy"})
        self.assertEqual(self.arbiter.showing, "on_thinking")
        self.assertEqual(self.arbiter.showing_expression, "thinking")
        self.assertEqual(self.arbiter.active_vendor_uuid, expected_uuid)

    def test_speech_idle_fallback_stops_after_max_reschedules(self):
        self.backend.speech_playing = True
        self.assertEqual(self.arbiter.on_hook("on_speaking")["state"], "playing")
        self.backend.finish_auto(self.arbiter)

        # Even if `is_speech_playing()` stays wedged True forever, fallback self-heals after the cap.
        self.timers.advance(SPEECH_MAX_NO_IDLE_SEC + MAX_SPEECH_FALLBACK_RESCHEDULES * 5.0 + 10.0)
        self.assertFalse(self.arbiter.speaking)
        self.assertEqual(self.timers.pending_count(), 0)

    def test_resolve_play_steps_requires_full_combo_or_degrades_truthfully(self):
        # Partial catalog has `happy` (A023) but lacks `nod` (A014): must NOT advertise or
        # return a 2-step `welcome` combo; falls through cleanly to single-step `happy`.
        degraded = resolve_play_steps("welcome", CATALOG)
        self.assertIsNotNone(degraded)
        name, steps, label = degraded
        self.assertEqual(name, "happy")
        self.assertEqual(steps, [("happy", "A023", "开心")])
        self.assertNotIn("点头", label)

        # Partial catalog lacks BOTH steps of `amazed` (`surprised` + `look_up`) -> None.
        self.assertIsNone(resolve_play_steps("amazed", CATALOG))

        # Full catalog resolves `welcome` to both steps with combo label.
        full = {**CATALOG, "nod": ("A014", "点头")}
        combo = resolve_play_steps("welcome", full)
        self.assertIsNotNone(combo)
        self.assertEqual(combo[0], "welcome")
        self.assertEqual([s[0] for s in combo[1]], ["happy", "nod"])


if __name__ == "__main__":
    unittest.main()
