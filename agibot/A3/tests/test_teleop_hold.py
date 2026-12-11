"""Bounded software reference hold; no physical stopping assumptions."""
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
from agibot.A3.teleop_executor import OfflineBus, ReferenceExecutor, ExecutionContext, OfflineTarget
from agibot.A3.teleop_session import IntentToken
from agibot.A3.teleop_kinematics import MODEL_SHA256


class HoldTests(unittest.TestCase):
    def setUp(self):
        self.now = 1_000_000_000
        self.executor = ReferenceExecutor(OfflineBus(), clock=lambda: self.now)
        self.addCleanup(self.executor.close)
        self.token = IntentToken("session", 1, 1, ("pico", "fixture", 1, 1), 1, self.now)
        self.context = ExecutionContext(self.token, (0.,)*14, self.now, 1, "MOTION", False, True, True)
        self.target = OfflineTarget(self.token, (.1, 0., 0., 0., 0., 0., 0.)*2,
                                    self.now+50_000_000, 1, MODEL_SHA256)
        self.executor.arm(self.context)

    def emit(self):
        self.executor.offer(self.target)
        self.now += 10_000_000
        return self.executor.tick()

    def test_hold_uses_successful_reference_not_unreached_target(self):
        first = self.emit()
        self.assertLess(first.positions[0], .1)
        self.executor.hold_reference()
        self.now += 10_000_000
        held = self.executor.tick()
        self.assertEqual(held.positions, first.positions)
        self.assertEqual(held.deadline_ns, self.target.deadline_ns)
        self.assertEqual(self.executor.state, "holding_reference")

    def test_hold_cannot_refresh_deadline_or_resume_following(self):
        self.emit()
        self.executor.hold_reference()
        with self.assertRaisesRegex(ValueError, "explicit_rearm"):
            self.executor.offer(self.target)
        for _ in range(4):
            self.now += 10_000_000
            self.executor.tick()
        self.assertEqual(self.executor.reason, "executor_target_expired")
        self.assertIsNone(self.executor.lease)

    def test_no_fake_hold_before_successful_frame(self):
        with self.assertRaisesRegex(ValueError, "successful_reference"):
            self.executor.hold_reference()
        self.assertEqual(len(self.executor.bus.frames), 0)

    def test_stop_while_holding_has_no_subsequent_frames(self):
        self.emit()
        self.executor.hold_reference()
        self.executor.stop()
        count = len(self.executor.bus.frames)
        self.now += 10_000_000
        self.assertIsNone(self.executor.tick())
        self.assertEqual(len(self.executor.bus.frames), count)


if __name__ == "__main__":
    unittest.main()
