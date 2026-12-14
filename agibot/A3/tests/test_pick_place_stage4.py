"""Checked virtual execution, cancellation/holding and injected feedback failures."""
from copy import deepcopy
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
from agibot.A3.pick_place import PickPlacePlugin
from agibot.A3.pick_place.collision import ProxyCollision
from agibot.A3.pick_place.executor import VirtualClock, SimulationLease, LoopbackTransport, OfflineExecutor
from agibot.A3.pick_place.pipeline import checked_demo_files, prepare_sample, simulate_prepared, FaultLoopback
from agibot.A3.pick_place.samples import record_sample, synthetic_files
from agibot.A3.pick_place.trajectory import fingerprint, validate_trajectory, compile_trajectory


class CheckedExecutionTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.temp = tempfile.TemporaryDirectory()
        cls.sample = Path(cls.temp.name) / "checked"
        record_sample(cls.sample, checked_demo_files(), origin="synthetic")
        cls.prepared = prepare_sample(cls.sample)

    @classmethod
    def tearDownClass(cls):
        cls.temp.cleanup()

    def setUp(self):
        self.model = self.prepared["model"]
        self.scene = deepcopy(self.prepared["checker"].scene)
        self.checker = ProxyCollision(self.model, self.scene)
        self.plan = deepcopy(self.prepared["trajectory"])
        self.clock = VirtualClock()
        self.transport = LoopbackTransport(self.clock, self.plan["start"])
        self.lease = SimulationLease()
        self.runner = OfflineExecutor(self.model, self.checker, self.transport, self.clock, lease=self.lease)

    def run_until(self, predicate):
        for _ in range(len(self.plan["frames"]) + 5):
            self.clock.advance(self.plan["period_s"])
            status = self.runner.tick()
            if predicate(status):
                return status
        self.fail("virtual run did not reach expected state")

    def test_sample_to_checked_trajectory_to_feedback_completion(self):
        self.runner.start(self.plan)
        status = self.run_until(lambda s: s["result"] != "running")
        self.assertEqual(status["result"], "simulation_completed")
        self.assertEqual(status["holding"], "empty")
        self.assertFalse(status["resource_retained"])
        self.assertIsNone(status["physical_stop_confirmed"])
        self.assertEqual([f["event"] for f in self.transport.history if f["event"]], ["close", "release"])
        self.assertTrue(any(abs(self.transport.q[n] - self.plan["start"][n]) > .001 for n in self.transport.q))

    def test_speed_acceleration_and_uniform_period_are_bounded(self):
        frames = self.plan["frames"]
        previous = self.plan["start"]
        previous_dq = {n: 0. for n in previous}
        time = 0.
        for frame in frames:
            dt = frame["time_s"] - time
            self.assertAlmostEqual(dt, self.plan["period_s"])
            self.assertLessEqual(max(abs(v) for v in frame["dq"].values()), self.plan["speed_rad_s"] + 1e-8)
            self.assertLessEqual(max(abs(frame["dq"][n] - previous_dq[n])/dt for n in previous), self.plan["accel_rad_s2"] + 1e-8)
            previous, previous_dq, time = frame["q"], frame["dq"], frame["time_s"]

    def test_cancel_before_first_send_releases_without_commands(self):
        self.runner.start(self.plan)
        self.runner.cancel()
        status = self.runner.tick()
        self.assertEqual(status["result"], "simulation_cancelled")
        self.assertEqual(self.transport.history, [])
        self.assertIsNone(self.lease.owner)

    def test_cancel_in_lift_keeps_grip_and_periodic_pose_hold(self):
        self.runner.start(self.plan)
        self.run_until(lambda s: s["phase"] == "lift")
        index = self.runner.index
        self.runner.cancel()
        status = self.runner.tick()
        self.assertEqual(status["result"], "simulation_cancelled")
        self.assertEqual(status["holding"], "holding")
        self.assertEqual(status["control_state"], "simulated_holding")
        before = len(self.transport.history)
        for _ in range(5):
            self.clock.advance(.01)
            self.runner.tick()
        self.assertEqual(self.runner.index, index)
        self.assertEqual(len(self.transport.history), before + 5)
        self.assertTrue(all(f["phase"] == "holding" and f["event"] is None for f in self.transport.history[before:]))
        self.assertNotIn("release", [f["event"] for f in self.transport.history])
        with self.assertRaises(ValueError):
            other = OfflineExecutor(self.model, self.checker, LoopbackTransport(self.clock, self.plan["start"]), self.clock, lease=self.lease)
            other.start(self.plan)
        count = len(self.transport.history)
        self.runner.reset_simulation()
        self.assertEqual(len(self.transport.history), count)
        self.assertIsNone(self.lease.owner)

    def test_cancel_each_stage_prevents_future_stage_commands(self):
        for phase in ("approach", "grasp", "lift", "transfer", "place"):
            with self.subTest(phase=phase):
                result = simulate_prepared(self.prepared, cancel_phase=phase, include_trace=True)
                self.assertEqual(result["status"]["result"], "simulation_cancelled")
                self.assertNotEqual(result["status"]["phase"], "completed")
                self.assertEqual(result["status"]["hardware_commands_sent"], 0)

    def test_cancel_from_send_callback_cannot_advance_next_target(self):
        runner = self.runner
        original = self.transport.send
        def cancelling(frame):
            packet = original(frame)
            runner.cancel()
            return packet
        self.transport.send = cancelling
        self.runner.start(self.plan)
        self.clock.advance(.01)
        status = self.runner.tick()
        self.assertEqual(status["result"], "simulation_cancelled")
        self.assertEqual(self.runner.index, 1)
        self.assertEqual(self.transport.history[-1]["phase"], "holding")

    def test_scheduler_late_does_not_burst_send(self):
        self.runner.start(self.plan)
        self.clock.advance(1.)
        status = self.runner.tick()
        self.assertEqual(status["control_state"], "needs_operator")
        self.assertEqual(status["reason"], "scheduler_late_no_catchup")
        self.assertEqual(self.transport.history, [])

    def test_hold_feedback_expiration_does_not_fake_stopped(self):
        self.runner.start(self.plan)
        self.run_until(lambda s: s["phase"] == "lift")
        self.runner.cancel()
        self.runner.tick()
        count = len(self.transport.history)
        self.clock.advance(.1)
        status = self.runner.tick()
        self.assertEqual(status["control_state"], "needs_operator")
        self.assertIsNone(status["physical_stop_confirmed"])
        self.assertEqual(len(self.transport.history), count)

    def test_send_failure_stale_and_tracking_do_not_blindly_hold(self):
        for fault in ("send_error", "stale_feedback", "tracking"):
            with self.subTest(fault=fault):
                result = simulate_prepared(self.prepared, fault=fault, include_trace=True)
                self.assertEqual(result["status"]["result"], "simulation_failed")
                self.assertEqual(result["status"]["control_state"], "needs_operator")
                self.assertTrue(result["status"]["resource_retained"])
                self.assertNotIn("release", result["events"])
                self.assertNotEqual(result["trace"][-1]["phase"], "holding")

    def test_release_not_confirmed_retains_control_and_hold(self):
        result = simulate_prepared(self.prepared, fault="release_stuck", include_trace=True)
        self.assertEqual(result["status"]["result"], "simulation_failed")
        self.assertEqual(result["status"]["holding"], "holding")
        self.assertEqual(result["status"]["control_state"], "simulated_holding")
        self.assertTrue(result["status"]["resource_retained"])
        self.assertEqual(result["trace"][-1]["phase"], "holding")

    def test_changed_plan_and_scene_rejected_before_any_send(self):
        self.plan["frames"][0]["q"][self.model.arm[0]] += .1
        with self.assertRaises(ValueError):
            self.runner.start(self.plan)
        self.assertIsNone(self.lease.owner)
        self.assertEqual(self.transport.history, [])
        self.plan = deepcopy(self.prepared["trajectory"])
        self.checker.scene["margin_m"] = .001
        with self.assertRaises(ValueError):
            self.runner.start(self.plan)

    def test_changed_scene_during_run_prevents_next_send(self):
        self.runner.start(self.plan)
        self.clock.advance(.01)
        self.runner.tick()
        count = len(self.transport.history)
        self.checker.scene["boxes"].append({"id": "new", "min_m": [-1,-1,-1], "max_m": [1,1,1]})
        self.clock.advance(.01)
        status = self.runner.tick()
        self.assertEqual(status["reason"], "scene_changed")
        self.assertEqual(len(self.transport.history), count)

    def test_busy_executor_initial_state_and_hardware_transport_guards(self):
        self.transport.holding = True
        with self.assertRaises(ValueError):
            self.runner.start(self.plan)
        self.transport.holding = False
        self.transport.q[self.model.arm[0]] += .01
        with self.assertRaises(ValueError):
            self.runner.start(self.plan)
        with self.assertRaises(ValueError):
            OfflineExecutor(self.model, self.checker, object(), self.clock)
        self.assertEqual(PickPlacePlugin().dispatch("execute", {})["code"], "HARDWARE_EXECUTION_UNAVAILABLE")

    def test_unchecked_or_incomplete_plan_cannot_compile(self):
        with self.assertRaises(ValueError):
            compile_trajectory({"checks_passed": False}, self.plan["start"], self.model, self.checker)

    def test_duplicate_feedback_sequence_is_a_fault(self):
        original = self.transport.send
        def duplicate(frame):
            packet = original(frame)
            packet["sequence"] = 0
            return packet
        self.transport.send = duplicate
        self.runner.start(self.plan)
        self.clock.advance(.01)
        self.assertEqual(self.runner.tick()["control_state"], "needs_operator")

    def test_trace_is_reproducible_with_virtual_time(self):
        first = simulate_prepared(self.prepared)
        second = simulate_prepared(self.prepared)
        self.assertEqual(first["trace_sha256"], second["trace_sha256"])

    def test_existing_unreachable_sample_is_rejected_before_simulation(self):
        with tempfile.TemporaryDirectory() as folder:
            files = synthetic_files()
            from agibot.A3.pick_place.samples import decode, encode
            profile = decode(files["profile.json"])
            profile.update(root_frame=self.model.root, tip_link=self.model.tip)
            files["profile.json"] = encode(profile)
            files["scene.json"] = encode(self.scene)
            target = Path(folder) / "unreachable"
            record_sample(target, files, origin="synthetic")
            with self.assertRaises(ValueError):
                prepare_sample(target)

    def test_clock_regression_needs_operator_without_new_command(self):
        self.runner.start(self.plan)
        self.clock.advance(.01)
        self.runner.tick()
        count = len(self.transport.history)
        self.clock.value = 0.
        status = self.runner.tick()
        self.assertEqual(status["reason"], "clock_regressed")
        self.assertEqual(status["holding"], "unknown")
        self.assertEqual(len(self.transport.history), count)

    def test_rehashed_invalid_speed_is_still_rejected(self):
        self.plan["frames"][0]["dq"][self.model.arm[0]] = 100.
        self.plan["trajectory_id"] = fingerprint({k:v for k,v in self.plan.items() if k != "trajectory_id"})
        with self.assertRaises(ValueError):
            self.runner.start(self.plan)
        self.assertEqual(self.transport.history, [])

    def test_changed_ik_endpoint_is_recomputed_not_trusted(self):
        checks = deepcopy(self.prepared["replay"]["checks"])
        checks["results"][0]["target_pose"][0][3] += .1
        with self.assertRaises(ValueError):
            compile_trajectory(checks, self.plan["start"], self.model, self.checker)

    def test_reset_during_running_is_refused(self):
        self.runner.start(self.plan)
        with self.assertRaises(ValueError):
            self.runner.reset_simulation()

    def test_feedback_gap_blocks_next_target_even_before_scheduler_limit(self):
        self.runner.start(self.plan)
        self.clock.advance(.01)
        self.runner.tick()
        count = len(self.transport.history)
        self.clock.advance(.04)
        status = self.runner.tick()
        self.assertEqual(status["reason"], "feedback_gap_before_next_target")
        self.assertEqual(status["control_state"], "needs_operator")
        self.assertEqual(len(self.transport.history), count)

    def test_cli_success_cancel_and_fault_exit_codes(self):
        root = Path(__file__).resolve().parents[3]
        command = [sys.executable, "-m", "agibot.A3.pick_place.pipeline", "simulate", str(self.sample)]
        for suffix, expected in (([], 0), (["--cancel-phase", "lift"], 3), (["--fault", "send_error"], 3)):
            result = subprocess.run(command + suffix, cwd=root, capture_output=True, text=True, check=False)
            self.assertEqual(result.returncode, expected, result.stderr)
            self.assertFalse(json.loads(result.stdout)["motion_ready"])


if __name__ == "__main__":
    unittest.main()
