"""Replay with delayed IK, delayed result collection and independent feedback."""
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
from agibot.A3.tests.teleop_timing_fixture import replay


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
