"""Offline retarget entry using the simulated ROS graph and two clocks."""

import json
import unittest
from collections import deque
from types import SimpleNamespace
from unittest.mock import patch

import test_standing_receiver as receiver
from standing_live import nuc, transport
from standing_live.transition import Pair, crossing


class EntryHistoryTests(unittest.TestCase):
    def setup_entry(self, delay, jitter=()):
        fixture = receiver.ReceiverTests()
        fixture.setUp()
        self.addCleanup(fixture.doCleanups)
        session = fixture.session
        session.start_at = 13.712
        session.start_utc_ns = round(session.start_at * 1e9)
        session.status.side_effect = lambda: "start" if fixture.now >= session.start_at + delay else None
        fixture.peers = [receiver.endpoint()]
        fixture.io.graph = lambda: {"writers": [], "subscribers": []}
        if jitter:
            ticks = iter(jitter * 150)
            fixture.interrupt = lambda: setattr(fixture, "now", fixture.now + next(ticks))
        return fixture

    def test_delayed_event_replays_every_sample_and_preserves_hand_window(self):
        for delay, jitter in ((0.175, ()), (0.243297517, (0.0, 0.006, 0.019)), (0.650, (0.023, 0.0))):
            with self.subTest(delay=delay):
                f = self.setup_entry(delay, jitter)
                old_hand = nuc.require_hand_data
                hand_checks = []

                def check_hand(pair, ref=None, *, fixture=f, checks=hand_checks, original=old_hand):
                    original(pair, ref)
                    if fixture.box.status.get("phase") == "waiting_retarget":
                        checks.append((pair, ref))

                with (
                    patch.object(nuc, "require_hand_data", check_hand),
                    patch.object(nuc, "crossing", wraps=crossing) as call,
                ):
                    gate = f.ready()
                    history, start = call.call_args.args
                    observed = list(history)
                expected = [p for p in observed if max(s["received"] for _, s in p.streams()) < start]
                self.assertIs(gate.anchor, expected[-1])
                self.assertIsNotNone(gate.locked)
                self.assertEqual(f.box.status["phase"], "ready")
                self.assertGreater(len(observed), 17)
                for i, (_, ref) in enumerate(hand_checks):
                    self.assertIs(ref, observed[max(0, i + 1 - 17)])
                f.doCleanups()

    def test_recorded_arrivals_before_243ms_notification(self):
        # Last 23 LowState/LowCmd arrival pairs in microseconds relative
        # to journal start. The old 17-slot deque held only post-event data.
        offsets = [
            (-3521, -3310),
            (7381, 7587),
            (18066, 18279),
            (28931, 29131),
            (39618, 39810),
            (50535, 50735),
            (61204, 61406),
            (72089, 72291),
            (82792, 82980),
            (93668, 93871),
            (104350, 104553),
            (115322, 115525),
            (126033, 126249),
            (137028, 137232),
            (147715, 147924),
            (158600, 158807),
            (169269, 169472),
            (180123, 180338),
            (190816, 191011),
            (201714, 201919),
            (212394, 212595),
            (223274, 223476),
            (233958, 234166),
        ]
        start = 5157.385761
        rows = [Pair({"received": start + a / 1e6}, {"received": start + b / 1e6}) for a, b in offsets]
        with self.assertRaisesRegex(ValueError, "缺少接入前"):
            crossing(deque(rows, maxlen=17), start)
        anchor, delayed = crossing(deque(rows, maxlen=nuc.ENTRY_HISTORY), start)
        self.assertIs(anchor, rows[0])
        self.assertEqual(delayed, rows[1:])

    def test_brief_adjustment_delays_settle_but_does_not_abort(self):
        # A transient above STILL (but below the switch-speed cap) is a normal
        # vendor adjustment. It restarts the quiet window and the capture is
        # still reached after the motion stops.
        f = self.setup_entry(0.2433)
        read = f.read

        def transient():
            state, cmd, pac = read()
            if 0.02 < f.now - f.session.start_at < 0.05:
                state["dq"][nuc.IY] = 0.33
            return state, cmd, pac

        f.read = transient
        gate = f.ready()
        self.assertIsNotNone(gate.locked)
        self.assertEqual(f.box.status["phase"], "ready")

    def test_transient_after_grant_returns_to_settling_and_recovers(self):
        # After the capture/grant a brief adjustment loses candidate. Keep the
        # grant, show settling again, and return to ready after a fresh quiet
        # window instead of aborting the session.
        f = self.setup_entry(0.2433)
        base_current = f.box.current
        state = {"ready": 0}

        def current():
            if f.box.status.get("phase") == "ready":
                state["ready"] += 1
                if state["ready"] < 60:
                    return {"op": "wait"}
            return base_current()

        f.box.current = current
        read = f.read

        def transient():
            st, cmd, pac = read()
            if f.box.status.get("phase") == "ready" and state["ready"] == 1:
                st["dq"][nuc.IY] = 0.33
            return st, cmd, pac

        f.read = transient
        gate = f.ready()
        self.assertIsNotNone(gate.locked)
        self.assertEqual(f.box.status["phase"], "ready")
        # It really went through the settling phase again (ready counter stayed
        # below the follow threshold until a new candidate window formed).
        self.assertGreaterEqual(state["ready"], 60)
        self.assertTrue(f.box.status.get("grant"))

    def test_past_anchor_still_checked_at_start(self):
        f = self.setup_entry(0.2433)
        read = f.read

        def old_source():
            state, cmd, pac = read()
            if 0 < f.session.start_at - f.now < 0.01:
                # Fresh at receipt, stale at start, regardless of notification lag.
                cmd["source_ns"] -= 149_500_000
            return state, cmd, pac

        f.read = old_source
        with self.assertRaisesRegex(ValueError, "source age"):
            f.ready()

    def test_no_substitute_for_missing_or_stale_anchor(self):
        def make(a, b):
            return Pair({"received": a}, {"received": b})

        after = make(1.01, 1.01)
        for rows in ([after], [make(0.99, 1.0), after]):
            with self.assertRaisesRegex(ValueError, "缺少接入前"):
                crossing(rows, 1.0)
        with self.assertRaisesRegex(ValueError, "过期"):
            crossing([make(0.8, 0.99), after], 1.0)

    def test_journal_exposes_both_timestamps(self):
        session = transport.Session.__new__(transport.Session)
        session.event = None
        session.armed_at = 5157.2
        session.log = SimpleNamespace(
            stdout=[
                json.dumps(
                    {
                        "MESSAGE": "real time retarget start",
                        "__MONOTONIC_TIMESTAMP": "5157385761",
                        "__REALTIME_TIMESTAMP": "1798427615089109",
                    }
                )
            ]
        )
        session.watch()
        self.assertEqual(session.start_at, 5157.385761)
        self.assertEqual(session.start_utc_ns, 1798427615089109000)
