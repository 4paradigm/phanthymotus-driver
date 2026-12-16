"""Bounded concurrent trace, exact first-fault capture and stage-delay replay."""
import json
from pathlib import Path
import sys
import threading
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
from agibot.A3.teleop_trace import TimingTrace
from agibot.A3.engineering.replay_teleop_timing import ReplayClock, replay


class TraceTests(unittest.TestCase):
    def test_buffers_and_percentiles_are_bounded_and_explicit(self):
        trace = TimingTrace(event_capacity=8, sample_capacity=10)
        for n in range(100):
            trace.event("sample", sequence=n)
            trace.observe("stage", n*1e6)
        state = trace.snapshot()
        self.assertEqual(len(state["events"]), 8)
        self.assertEqual(state["metrics"]["stage"]["count"], 100)
        self.assertEqual(state["metrics"]["stage"]["window_samples"], 10)
        self.assertEqual(state["metrics"]["stage"]["p50_ms"], 94.)
        self.assertEqual(state["metrics"]["stage"]["p95_ms"], 99.)

    def test_first_fault_freezes_history_before_later_events(self):
        clock = ReplayClock()
        trace = TimingTrace(clock=clock, event_capacity=4)
        trace.event("target_installed", sequence=1494, remaining_ms=19.3)
        trace.freeze("executor_target_expired", sequence=1494)
        for n in range(10):
            trace.event("later", sequence=n)
        trace.freeze("operator_not_engaged")
        value = trace.snapshot()
        self.assertEqual(value["first_fault"]["reason"], "executor_target_expired")
        self.assertEqual(value["first_fault"]["events"][0]["sequence"], 1494)
        self.assertEqual(value["freeze_count"], 2)
        value["first_fault"]["events"].clear()
        self.assertEqual(len(trace.snapshot()["first_fault"]["events"]), 1)

    def test_concurrent_writers_and_snapshots_are_safe(self):
        trace = TimingTrace()
        def write():
            for n in range(200):
                trace.event("work", sequence=n)
                trace.observe("work", n)
        threads = [threading.Thread(target=write) for _ in range(4)]
        for thread in threads:
            thread.start()
        for _ in range(20):
            json.dumps(trace.snapshot(), allow_nan=False)
        for thread in threads:
            thread.join(2)
            self.assertFalse(thread.is_alive())
        self.assertEqual(trace.snapshot()["event_count"], 800)
        self.assertLessEqual(len(trace.snapshot()["events"]), 48)

    def test_metric_names_and_payloads_cannot_grow_without_limit(self):
        trace = TimingTrace()
        for n in range(100):
            trace.observe(str(n), 1)
        self.assertEqual(len(trace.snapshot()["metrics"]), 64)
        with self.assertRaises(ValueError):
            trace.event("input", full_packet={"pose": []})


class TimingReplayTests(unittest.TestCase):
    def test_slow_compute_and_slow_poll_are_distinguished(self):
        compute = replay(solve_ms=80)
        poll = replay(solve_ms=5, poll_ms=130)
        self.assertTrue(compute["candidate_accepted"])
        self.assertTrue(poll["candidate_accepted"])
        a, b = compute["timing"]["metrics"], poll["timing"]["metrics"]
        self.assertEqual(a["numerical_call_wall"]["max_ms"], 80.)
        self.assertEqual(a["result_wait_for_poll"]["max_ms"], 0.)
        self.assertEqual(b["numerical_call_wall"]["max_ms"], 5.)
        self.assertEqual(b["result_wait_for_poll"]["max_ms"], 130.)

    def test_solve_and_poll_share_the_original_300_ms_budget(self):
        result = replay(solve_ms=210, poll_ms=60)
        self.assertTrue(result["installed"])
        self.assertEqual(result["executor"]["last_target_install"]["remaining_ms"], 30.)

    def test_expired_result_is_not_installed_under_pressure(self):
        result = replay(solve_ms=5, poll_ms=295)
        self.assertFalse(result["candidate_accepted"])
        self.assertFalse(result["installed"])
        self.assertEqual(result["candidate_reason"], "obsolete_or_expired_result")

    def test_short_margin_target_expires_with_fresh_current_feedback(self):
        value = replay(bridge_ms=25, solve_ms=40, poll_ms=215, stall_after_install_ms=10)
        self.assertTrue(value["installed"])
        self.assertEqual(value["executor"]["first_fault"]["reason"], "executor_target_expired")
        self.assertAlmostEqual(value["executor"]["last_target_install"]["remaining_ms"], 20.)
        self.assertIsNotNone(value["timing"]["first_fault"])
        self.assertLess(value["executor"]["first_fault"]["feedback_age_ms"], 1.)


if __name__ == "__main__":
    unittest.main()
