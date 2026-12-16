"""Offline reference execution with an injected clock and bus."""
from dataclasses import replace
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
from agibot.A3.teleop_executor import ExecutionContext, OfflineBus, OfflineExecutor, OfflineTarget
from agibot.A3.teleop_kinematics import MODEL_SHA256
from agibot.A3.teleop_session import IntentToken
from agibot.A3.teleop_trajectory import Capture


class ExecutorTests(unittest.TestCase):
    def setUp(self):
        self._new_executor()

    def _new_executor(self, **options):
        self.now = 10_000_000_000
        self.bus = OfflineBus()
        self.executor = self.make_executor(self.bus, **options)
        self.token = IntentToken("session", 1, 1, ("pico", "headset", 1, 1), 1, self.now)
        self.context = ExecutionContext(self.token, (0.,)*14, self.now, 1,
                                        "MOTION", False, True, True)

    def make_executor(self, bus, **options):
        executor = OfflineExecutor(bus, clock=lambda: self.now, **options)
        self.addCleanup(executor.close)
        return executor

    def target(self, value=.2, **kwargs):
        positions = [0.]*14
        positions[0] = positions[7] = value
        return replace(OfflineTarget(self.context.token, tuple(positions), self.now+150_000_000,
                                     self.context.feedback_epoch, MODEL_SHA256), **kwargs)

    def arm(self, **kwargs):
        self.executor.arm(replace(self.context, **kwargs))

    def arm_with_target(self, **fields):
        self.arm()
        target = self.target(**fields)
        self.executor.offer(target)
        return target

    def tick(self, delta_ns=10_000_000):
        self.now += delta_ns
        return self.executor.tick()

    def refresh(self):
        self.context = replace(self.context, feedback_ns=self.now,
            token=replace(self.context.token, sequence=self.context.token.sequence+1,
                          received_ns=self.now))
        self.executor.update_context(self.context)

    def test_unknown_modes_and_estop_do_not_claim_bus(self):
        for fields in ({"mode": None}, {"mode": "PASSIVE"}, {"estop": None},
                       {"estop": True}, {"controller_free": None}, {"engaged": False}):
            with self.assertRaises(ValueError):
                self.arm(**fields)
        self.make_executor(self.bus).arm(self.context)

    def test_smooth_reference_and_rate_bound(self):
        self.arm_with_target(value=1.)
        first = self.tick()
        self.assertAlmostEqual(first.positions[0], .005)
        second = self.tick()
        self.assertLessEqual(second.positions[0]-first.positions[0], .005+1e-12)
        self.assertLess(second.positions[0], 1.)

    def _expire_target(self, deadline_ms=20, gap_ms=10, *, refresh=False):
        self.arm_with_target(deadline_ns=self.now + deadline_ms * 1_000_000)
        self.assertIsNotNone(self.tick())
        if refresh:
            self.refresh()
        self.assertIsNone(self.tick(gap_ms * 1_000_000))
        self.assertEqual(self.executor.reason, "executor_target_expired")
        self.assertEqual(len(self.bus.frames), 1)

    def test_expiry_never_emits_old_target_even_after_refresh_or_late_tick(self):
        for policy, deadline, gap, refresh in (("halt", 20, 10, False), ("halt", 20, 10, True),
                                                ("record", 50, 45, False)):
            with self.subTest(policy=policy, deadline_ms=deadline, gap_ms=gap, refresh=refresh):
                self._new_executor(gap_policy=policy)
                self._expire_target(deadline, gap, refresh=refresh)

    def start_capture(self):
        capture = self.executor.capture = Capture()
        self.arm_with_target()
        self.tick()
        return capture

    def test_grip_release_keeps_capture_and_resumes_only_on_new_successful_write(self):
        capture = self.start_capture()
        self.tick()
        self.executor.pause("operator_not_engaged")
        self.executor.pause("operator_not_engaged")
        self.assertTrue(capture.paused)
        self.assertIsNone(self.executor.lease)
        self.assertIsNone(self.executor.target)
        self.assertIsNone(self.tick(65_000_000_000))
        self.assertEqual(len(self.bus.frames), 2)
        self.assertEqual(len(capture.frames), 2)
        self.context = replace(self.context, feedback_ns=self.now,
            joints=(.22,) + (0.,) * 13,
            token=replace(self.token, received_ns=self.now, generation=3, sequence=2))
        self.arm()
        self.assertIsNone(self.tick())
        self.executor.offer(self.target(.5))
        self.assertTrue(capture.paused)
        first = self.tick()
        self.assertAlmostEqual(first.positions[0], .225)  # Live commands still start at feedback.
        self.assertEqual(first.deadline_ns, self.executor.target.deadline_ns)
        self.assertFalse(capture.paused)
        self.assertIsNone(capture.reason)
        self.assertEqual([q for _, q in capture.frames], [f.positions for f in self.bus.frames])
        self.assertEqual(len(self.bus.frames), 3)
        self.assertGreater(capture.status()["transition_frames"], 0)
        self.executor.pause("operator_not_engaged")
        self.executor.stop()
        self.assertEqual(capture.reason, "stopped")
        self.assertFalse(capture.paused)

    def test_schedule_gap_stops_without_catchup(self):
        self.arm_with_target()
        self.assertIsNotNone(self.tick())
        self.assertIsNone(self.tick(30_000_001))
        self.assertEqual(self.executor.reason, "executor_schedule_gap")
        self.assertEqual(len(self.bus.frames), 1)
        self.assertEqual(self.executor.status()["max_gap_ns"], 30_000_001)

    def test_delayed_tick_sends_one_frame_with_capped_step(self):
        self.arm_with_target(value=1.)
        frame = self.tick(30_000_000)
        self.assertAlmostEqual(frame.positions[0], .01)
        self.assertEqual(len(self.bus.frames), 1)
        self.assertEqual(self.executor.status()["missed_periods"], 2)
        self.assertIsNone(self.executor.tick())

    def test_first_target_wait_still_has_a_bounded_timeout(self):
        self.arm()
        self.assertIsNone(self.tick(300_000_000))
        self.assertEqual(self.executor.reason, "executor_first_target_timeout")
        self.assertEqual(len(self.bus.frames), 0)

    def test_stale_feedback_invalidates_output(self):
        self.arm_with_target()
        stale = replace(self.context, feedback_ns=self.now-300_000_001)
        with self.assertRaisesRegex(ValueError, "executor_feedback_stale"):
            self.executor.update_context(stale)
        self.assertIsNone(self.tick())

    def test_stop_then_same_generation_cannot_rearm(self):
        self.arm()
        self.executor.stop()
        with self.assertRaisesRegex(ValueError, "new_operator_generation_required"):
            self.executor.arm(self.context)


if __name__ == "__main__":
    unittest.main()
