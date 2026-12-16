"""Offline reference execution: clocks, arbitration, clipping and stop races."""
from dataclasses import replace
from pathlib import Path
import sys
import threading
import time
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
from agibot.A3.teleop_executor import ExecutionContext, OfflineBus, OfflineExecutor, OfflineTarget
from agibot.A3.teleop_kinematics import JOINT_NAMES, MODEL_SHA256
from agibot.A3.teleop_session import IntentToken
from agibot.A3.teleop_trajectory import Capture


class ExecutorTests(unittest.TestCase):
    def setUp(self):
        self.now = 10_000_000_000
        self.bus = OfflineBus()
        self.executor = OfflineExecutor(self.bus, clock=lambda: self.now)
        self.addCleanup(self.executor.close)
        self.token = IntentToken("session", 1, 1, ("pico", "headset", 1, 1), 1, self.now)
        self.context = ExecutionContext(self.token, (0.,)*14, self.now, 1,
                                        "MOTION", False, True, True)

    def target(self, value=.2, **kwargs):
        positions = [0.]*14
        positions[0] = positions[7] = value
        return replace(OfflineTarget(self.context.token, tuple(positions), self.now+150_000_000,
                                     self.context.feedback_epoch, MODEL_SHA256), **kwargs)

    def arm(self, **kwargs):
        self.executor.arm(replace(self.context, **kwargs))

    def tick(self, delta_ns=10_000_000):
        self.now += delta_ns
        return self.executor.tick()

    def refresh(self):
        self.context = replace(self.context, feedback_ns=self.now,
            token=replace(self.context.token, sequence=self.context.token.sequence+1,
                          received_ns=self.now))
        self.executor.update_context(self.context)

    def test_arm_never_records_or_claims_physical_authority(self):
        self.arm()
        self.assertEqual(len(self.bus.frames), 0)
        self.assertFalse(self.executor.status()["output_active"])
        self.assertFalse(self.executor.status()["physical_confirmed"])
        self.assertIsNone(self.executor.status()["authority_released"])

    def test_offered_target_requires_arm(self):
        with self.assertRaisesRegex(ValueError, "executor_not_armed"):
            self.executor.offer(self.target())

    def test_unknown_modes_and_estop_do_not_claim_bus(self):
        for fields in ({"mode": None}, {"mode": "PASSIVE"}, {"estop": None},
                       {"estop": True}, {"controller_free": None}, {"engaged": False}):
            with self.assertRaises(ValueError):
                self.arm(**fields)
        other = OfflineExecutor(self.bus, clock=lambda: self.now)
        self.addCleanup(other.close)
        other.arm(self.context)

    def test_two_executors_cannot_own_same_bus(self):
        self.arm()
        other = OfflineExecutor(self.bus, clock=lambda: self.now)
        self.addCleanup(other.close)
        with self.assertRaisesRegex(ValueError, "offline_resource_busy"):
            other.arm(self.context)
        self.executor.stop()
        other.arm(self.context)

    def test_full_joint_order_and_zero_velocity_effort(self):
        self.arm()
        self.executor.offer(self.target())
        frame = self.tick()
        self.assertEqual(frame.names, JOINT_NAMES)
        self.assertEqual(len(frame.positions), 14)
        self.assertEqual(frame.velocities, (0.,)*14)
        self.assertEqual(frame.efforts, (0.,)*14)
        self.assertTrue(frame.offline)

    def test_no_frame_before_due_time(self):
        self.arm()
        self.executor.offer(self.target())
        self.assertIsNone(self.tick(9_999_999))
        self.assertIsNotNone(self.tick(1))

    def test_smooth_reference_and_rate_bound(self):
        self.arm()
        self.executor.offer(self.target(1.))
        first = self.tick()
        self.assertAlmostEqual(first.positions[0], .005)
        second = self.tick()
        self.assertLessEqual(second.positions[0]-first.positions[0], .005+1e-12)
        self.assertLess(second.positions[0], 1.)

    def test_same_target_advances_without_new_input_or_deadline_refresh(self):
        self.arm()
        target = self.target()
        self.executor.offer(target)
        a, b = self.tick(), self.tick()
        self.assertGreater(b.positions[0], a.positions[0])
        self.assertEqual(a.source_sequence, b.source_sequence)
        self.assertEqual(a.deadline_ns, b.deadline_ns)

    def test_only_latest_target_is_used(self):
        self.arm()
        self.executor.offer(self.target(.2))
        first = self.tick()
        self.refresh()
        self.executor.offer(self.target(-.05))
        second = self.tick()
        self.assertLess(second.positions[0], first.positions[0])
        self.assertEqual(second.source_sequence, self.context.token.sequence)

    def test_duplicate_target_does_not_extend_deadline(self):
        self.arm()
        original = self.target()
        self.executor.offer(original)
        self.now += 1_000_000
        self.assertFalse(self.executor.offer(replace(original, deadline_ns=self.now+150_000_000)))
        self.assertEqual(self.executor.target.deadline_ns, original.deadline_ns)

    def test_expiry_never_emits_old_target(self):
        self.arm()
        self.executor.offer(self.target(deadline_ns=self.now+20_000_000))
        self.assertIsNotNone(self.tick())
        self.assertIsNone(self.tick())
        self.assertEqual(self.executor.reason, "executor_target_expired")
        self.assertEqual(len(self.bus.frames), 1)

    def test_expiry_fault_retains_target_evidence_after_operator_pause(self):
        self.arm()
        self.executor.offer(self.target(deadline_ns=self.now+20_000_000))
        self.tick()
        self.tick()
        fault = self.executor.status()["first_fault"]
        self.assertEqual(fault["reason"], "executor_target_expired")
        self.assertEqual(fault["target_remaining_ms"], 0.)
        self.assertEqual(fault["last_target_install"]["remaining_ms"], 20.)
        self.executor.pause("operator_not_engaged")
        self.assertEqual(self.executor.status()["first_fault"], fault)

    def test_grip_release_keeps_capture_and_resumes_only_on_new_successful_write(self):
        capture = self.executor.capture = Capture()
        self.arm()
        self.executor.offer(self.target())
        self.tick()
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

    def test_capture_ends_on_fault_even_when_regrip_does_not_emit_a_frame(self):
        capture = self.executor.capture = Capture()
        self.arm()
        self.executor.offer(self.target())
        self.tick()
        self.executor.pause("operator_not_engaged")
        self.context = replace(self.context, token=replace(self.token, generation=3))
        self.arm()
        self.executor.offer(self.target(deadline_ns=self.now + 10_000_000))
        self.assertIsNone(self.tick())
        self.executor.pause("operator_not_engaged")
        self.assertFalse(capture.paused)
        self.assertEqual(capture.reason, "executor_target_expired")
        self.context = replace(self.context, token=replace(self.token, generation=5))
        self.arm()
        self.executor.offer(self.target())
        self.assertIsNotNone(self.tick())
        self.assertEqual(len(capture.frames), 1)

    def test_inferred_operator_loss_is_not_a_confirmed_grip_release(self):
        capture = self.executor.capture = Capture()
        self.arm()
        self.executor.offer(self.target())
        self.tick()
        with self.assertRaisesRegex(ValueError, "operator_not_engaged"):
            self.executor.update_context(replace(self.context, engaged=False))
        self.assertFalse(capture.paused)
        self.assertEqual(capture.reason, "operator_not_engaged")

    def test_unconfirmed_release_ends_capture_and_retry_cannot_reopen_it(self):
        capture = self.executor.capture = Capture()
        self.arm()
        self.executor.offer(self.target())
        self.tick()
        release = self.bus.release
        def failed_release(owner):
            raise RuntimeError("simulated_stop_failure")
        self.bus.release = failed_release
        self.executor.pause("operator_not_engaged")
        self.assertEqual(self.executor.state, "fault")
        self.assertFalse(capture.paused)
        self.assertEqual(capture.reason, "arm_stop_unconfirmed")
        self.bus.release = release
        self.executor.pause("operator_not_engaged")
        self.assertIsNone(self.executor.lease)
        self.assertFalse(capture.status()["active"])
        self.assertFalse(capture.paused)

    def test_fresh_context_does_not_extend_installed_target(self):
        self.arm()
        self.executor.offer(self.target(deadline_ns=self.now+20_000_000))
        self.tick()
        self.refresh()
        self.assertIsNone(self.tick())
        self.assertEqual(self.executor.reason, "executor_target_expired")

    def test_schedule_gap_stops_without_catchup(self):
        self.arm()
        self.executor.offer(self.target())
        self.assertIsNotNone(self.tick())
        self.assertIsNone(self.tick(30_000_001))
        self.assertEqual(self.executor.reason, "executor_schedule_gap")
        self.assertEqual(len(self.bus.frames), 1)
        self.assertEqual(self.executor.status()["max_gap_ns"], 30_000_001)

    def test_record_policy_counts_late_frames_without_pausing_or_catchup(self):
        bus = OfflineBus()
        executor = OfflineExecutor(bus, clock=lambda: self.now, gap_policy="record")
        self.addCleanup(executor.close)
        executor.arm(self.context)
        executor.offer(self.target(1.))
        self.now += 10_000_000
        first = executor.tick()
        self.now += 38_000_000
        late = executor.tick()
        self.assertIsNotNone(late)
        self.assertEqual(executor.state, "simulating")
        # dt capped at 20 ms: a 0.5 rad/s bound allows at most 0.01 rad.
        self.assertLessEqual(late.positions[0]-first.positions[0], .01+1e-12)
        self.assertEqual(executor.status()["gap_counts"],
                         {"over_30ms": 1, "over_50ms": 0, "over_100ms": 0})
        self.assertEqual(len(bus.frames), 2)

    def test_record_policy_still_halts_on_target_expiry(self):
        bus = OfflineBus()
        executor = OfflineExecutor(bus, clock=lambda: self.now, gap_policy="record")
        self.addCleanup(executor.close)
        executor.arm(self.context)
        executor.offer(self.target(deadline_ns=self.now+50_000_000))
        self.now += 10_000_000
        self.assertIsNotNone(executor.tick())
        self.now += 45_000_000
        self.assertIsNone(executor.tick())
        self.assertEqual(executor.reason, "executor_target_expired")

    def test_invalid_gap_policy_rejected(self):
        with self.assertRaisesRegex(ValueError, "invalid_gap_policy"):
            OfflineExecutor(OfflineBus(), gap_policy="ignore")

    def test_delayed_tick_sends_one_frame_with_capped_step(self):
        self.arm()
        self.executor.offer(self.target(1.))
        frame = self.tick(30_000_000)
        self.assertAlmostEqual(frame.positions[0], .01)
        self.assertEqual(len(self.bus.frames), 1)
        self.assertEqual(self.executor.status()["missed_periods"], 2)
        self.assertIsNone(self.executor.tick())

    def test_scheduler_keeps_absolute_phase_after_late_wakeup(self):
        self.arm()
        self.executor.offer(self.target())
        self.assertIsNotNone(self.tick(15_000_000))
        self.assertEqual(self.executor.next_due_ns, 10_020_000_000)
        self.assertIsNotNone(self.tick(5_000_000))
        self.assertEqual(len(self.bus.frames), 2)
        self.assertEqual(self.executor.status()["max_lateness_ns"], 5_000_000)

    def test_no_target_never_sends_a_fabricated_hold(self):
        self.arm()
        for _ in range(4):
            self.tick()
        self.assertEqual(len(self.bus.frames), 0)
        self.assertEqual(self.executor.reason, "waiting_target")
        self.assertTrue(self.executor.status()["waiting_first_target"])

    def test_slow_first_ik_does_not_count_as_output_gap(self):
        self.arm()
        self.assertIsNone(self.tick(250_000_000))
        self.assertEqual(self.executor.state, "armed")
        self.executor.offer(self.target(1., deadline_ns=self.token.received_ns+300_000_000))
        frame = self.tick()
        self.assertIsNotNone(frame)
        self.assertAlmostEqual(frame.positions[0], .005)
        self.assertEqual(self.executor.status()["missed_periods"], 0)

    def test_first_target_wait_still_has_a_bounded_timeout(self):
        self.arm()
        self.assertIsNone(self.tick(300_000_000))
        self.assertEqual(self.executor.reason, "executor_first_target_timeout")
        self.assertEqual(len(self.bus.frames), 0)

    def test_first_result_after_wait_timeout_cannot_revive_executor(self):
        self.arm()
        self.now += 300_000_000
        self.refresh()
        with self.assertRaisesRegex(ValueError, "executor_first_target_timeout"):
            self.executor.offer(self.target())
        self.assertIsNone(self.executor.lease)

    def test_invalid_target_clears_existing_target(self):
        self.arm()
        self.executor.offer(self.target())
        with self.assertRaisesRegex(ValueError, "invalid_reference_joints"):
            self.executor.offer(self.target(joints=(float("nan"),)*14))
        self.assertIsNone(self.tick())
        self.assertFalse(self.executor.status()["local_lease_held"])

    def test_wrong_model_or_generation_cannot_send(self):
        for change in ({"model_sha256": "wrong"},
                       {"token": replace(self.token, generation=2)}):
            bus = OfflineBus()
            executor = OfflineExecutor(bus, clock=lambda: self.now)
            self.addCleanup(executor.close)
            executor.arm(self.context)
            with self.assertRaises(ValueError):
                executor.offer(self.target(**change))
            self.assertEqual(len(bus.frames), 0)

    def test_stale_feedback_invalidates_output(self):
        self.arm()
        self.executor.offer(self.target())
        stale = replace(self.context, feedback_ns=self.now-300_000_001)
        with self.assertRaisesRegex(ValueError, "executor_feedback_stale"):
            self.executor.update_context(stale)
        self.assertIsNone(self.tick())

    def test_context_generation_change_requires_explicit_rearm(self):
        self.arm()
        self.executor.offer(self.target())
        new = replace(self.context, token=replace(self.token, generation=2))
        with self.assertRaisesRegex(ValueError, "execution_generation_changed"):
            self.executor.update_context(new)
        self.assertIsNone(self.tick())
        self.executor.arm(new)
        self.assertEqual(len(self.bus.frames), 0)

    def test_stop_then_same_generation_cannot_rearm(self):
        self.arm()
        self.executor.stop()
        with self.assertRaisesRegex(ValueError, "new_operator_generation_required"):
            self.executor.arm(self.context)

    def test_context_copy_prevents_caller_mutation(self):
        joints = [0.]*14
        self.arm(joints=joints)
        joints[0] = 100.
        self.executor.offer(self.target())
        self.assertIsNotNone(self.tick())

    def test_clock_regression_fails_closed(self):
        self.arm()
        self.executor.offer(self.target())
        self.now -= 1
        self.assertIsNone(self.executor.tick())
        self.assertEqual(self.executor.state, "fault")

    def test_record_failure_does_not_advance_successful_reference(self):
        class FailedBus(OfflineBus):
            def record(self, owner, frame):
                raise RuntimeError("simulated_record_failure")
        executor = OfflineExecutor(FailedBus(), clock=lambda: self.now)
        self.addCleanup(executor.close)
        executor.arm(self.context)
        executor.offer(self.target())
        previous = executor.reference
        self.now += 10_000_000
        self.assertIsNone(executor.tick())
        self.assertEqual(executor.reference, previous)
        self.assertEqual(executor.sent_count, 0)
        self.assertEqual(executor.reason, "simulated_record_failure")

    def test_stop_serializes_with_inflight_record(self):
        entered, release, stopped = threading.Event(), threading.Event(), threading.Event()
        class BlockedBus(OfflineBus):
            def record(self, owner, frame):
                entered.set()
                if not release.wait(2):
                    raise RuntimeError("test_gate_timeout")
                super().record(owner, frame)
        bus = BlockedBus()
        executor = OfflineExecutor(bus, clock=lambda: self.now)
        self.addCleanup(executor.close)
        executor.arm(self.context)
        executor.offer(self.target())
        self.now += 10_000_000
        tick = threading.Thread(target=executor.tick)
        tick.start()
        self.assertTrue(entered.wait(1))
        stop = threading.Thread(target=lambda: (executor.stop(), stopped.set()))
        stop.start()
        self.assertFalse(stopped.wait(.02))
        release.set()
        tick.join(2)
        stop.join(2)
        self.assertTrue(stopped.is_set())
        count = len(bus.frames)
        self.now += 10_000_000
        self.assertIsNone(executor.tick())
        self.assertEqual(len(bus.frames), count)

    def test_closed_executor_cannot_restart(self):
        self.executor.close()
        with self.assertRaisesRegex(ValueError, "executor_closed"):
            self.arm()
        with self.assertRaisesRegex(ValueError, "executor_closed"):
            self.executor.start_scheduler()


class SchedulerTests(unittest.TestCase):
    def test_threaded_scheduler_records_and_stops(self):
        bus = OfflineBus()
        executor = OfflineExecutor(bus)
        self.addCleanup(executor.close)
        now = time.monotonic_ns()
        token = IntentToken("scheduler", 1, 1, ("pico", "headset", 1, 1), 1, now)
        context = ExecutionContext(token, (0.,)*14, now, 1, "MOTION", False, True, True)
        executor.arm(context)
        executor.offer(OfflineTarget(token, (.1, 0., 0., 0., 0., 0., 0.)*2,
                                     now+150_000_000, 1, MODEL_SHA256))
        executor.start_scheduler()
        deadline = time.monotonic()+.15
        while not bus.frames and time.monotonic() < deadline:
            time.sleep(.001)
        self.assertGreater(len(bus.frames), 0, executor.status())
        with self.assertRaisesRegex(ValueError, "scheduler_owns_tick"):
            executor.tick()
        executor.close()
        self.assertFalse(executor._thread.is_alive())
        count = len(bus.frames)
        time.sleep(.02)
        self.assertEqual(len(bus.frames), count)


class ExecutorIntegrationTests(unittest.TestCase):
    def test_pipeline_result_drives_only_simulated_frames(self):
        import test_teleop_pipeline as integration
        integration.PipelineTests.setUpClass()
        flow = integration.PipelineTests()
        flow.setUp()
        self.addCleanup(flow.pipeline.close)
        flow.engage()
        flow.pipeline.submit_latest()
        result = flow.result()
        self.assertTrue(result["accepted"])
        target = OfflineTarget.from_result(result)
        bus = OfflineBus()
        executor = OfflineExecutor(bus, clock=lambda: flow.input.now)
        self.addCleanup(executor.close)
        token, _ = flow.pipeline.session.intent()
        context = ExecutionContext(token, tuple(flow.joints), flow.pipeline.feedback.received_ns,
                                   1, "MOTION", False, True, True)
        executor.arm(context)
        executor.offer(target)
        flow.input.now += 10_000_000
        frame = executor.tick()
        self.assertIsNotNone(frame)
        self.assertEqual(frame.positions, tuple(flow.joints))
        self.assertFalse(executor.status()["output_active"])
        flow.send()
        executor.pause()
        self.assertIsNone(executor.tick())


if __name__ == "__main__":
    unittest.main()
