"""Real subprocess tests: native solve, timeout, death, cancellation and recovery."""
from pathlib import Path
import os
import json
import sys
import threading
import time
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
from agibot.A3.teleop_kinematics import A3Kinematics, WAIST_NAMES
from agibot.A3.teleop_worker import A3NumericalWorker, python_command
from agibot.A3.teleop_pipeline import OfflinePipeline
import test_teleop_pipeline as integration

FIXTURE = Path(__file__).with_name("teleop_worker_fixture.py")


class WorkerTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.kin = A3Kinematics()
        cls.seed = [-.25, .3, .15, .5, .1, -.2, .1,
                    -.25, -.3, -.15, .5, -.1, -.2, -.1]
        cls.waist = dict.fromkeys(WAIST_NAMES, 0.)
        cls.targets = cls.kin.forward(cls.seed, waist=cls.waist)

    def worker(self, mode=None):
        command = python_command()+[str(FIXTURE), mode] if mode else None
        worker = A3NumericalWorker(command=command)
        self.addCleanup(worker.close)
        return worker

    def solve(self, worker, **kwargs):
        return worker.solve(self.targets, self.seed, waist=self.waist, **kwargs)

    def test_real_child_solves_and_is_not_parent(self):
        worker = self.worker()
        self.assertNotEqual(worker.pid, os.getpid())
        solved = self.solve(worker, identity={"generation": 1, "source_sequence": 8})
        self.assertTrue(solved.accepted)
        self.assertEqual(len(solved.joints), 14)
        self.assertEqual(solved.diagnostics["seed_q"], self.seed)
        self.assertLess(solved.diagnostics["max_seed_delta_rad"], 1e-6)
        timing = worker.last_timing
        self.assertLessEqual(timing["send_start_ns"], timing["reply_received_ns"])
        self.assertLessEqual(timing["solve_start_ns"], timing["solve_end_ns"])
        self.assertGreaterEqual(timing["solve_cpu_ns"], 0)
        self.assertIsInstance(timing["cross_process_clock_comparable"], bool)

    def test_recorded_field_goal_uses_bounded_reference_in_real_child(self):
        d = json.loads(Path(__file__).with_name("field_ik_sample.json").read_text())
        worker = self.worker()
        result = worker.solve(d["targets"], d["seed"], waist=d["waist"])
        self.assertTrue(result.accepted)
        self.assertFalse(result.diagnostics["reference"]["requested_goal_reached"])
        self.assertLess(result.diagnostics["max_seed_delta_rad"], .1)

    def test_timeout_kills_even_sigterm_ignoring_child(self):
        worker = self.worker("hang")
        process = worker._process
        start = time.monotonic()
        with self.assertRaisesRegex(ValueError, "ik_worker_timeout"):
            self.solve(worker, timeout_ns=30_000_000)
        self.assertLess(time.monotonic()-start, 2.)
        self.assertIsNotNone(process.poll())
        self.assertIsNone(worker.pid)
        with self.assertRaisesRegex(ValueError, "ik_worker_prepare_required"):
            self.solve(worker)

    def test_timeout_rebuild_changes_epoch_and_does_not_replay(self):
        worker = self.worker("hang")
        old_epoch = worker.epoch
        with self.assertRaisesRegex(ValueError, "ik_worker_timeout"):
            self.solve(worker, timeout_ns=30_000_000)
        worker.command = None
        serial = worker.serial
        worker.prepare()
        self.assertNotEqual(worker.epoch, old_epoch)
        self.assertEqual(worker.serial, serial)
        self.assertTrue(self.solve(worker, identity={"source_sequence": 99}).accepted)

    def test_crash_reaped_and_requires_prepare(self):
        worker = self.worker("exit")
        process = worker._process
        with self.assertRaisesRegex(ValueError, "ik_worker_exited"):
            self.solve(worker)
        self.assertEqual(process.poll(), 19)
        self.assertIsNone(worker.pid)

    def test_wrong_identity_invalidates_channel(self):
        worker = self.worker("identity")
        with self.assertRaisesRegex(ValueError, "ik_worker_identity_mismatch"):
            self.solve(worker)
        self.assertIsNone(worker.pid)

    def test_oversized_ipc_is_bounded_and_reaped(self):
        worker = self.worker("oversized")
        with self.assertRaises(ValueError):
            self.solve(worker)
        self.assertIsNone(worker.pid)

    def test_invalid_result_cannot_be_accepted(self):
        worker = self.worker("bad_result")
        with self.assertRaisesRegex(ValueError, "ik_worker_invalid_result"):
            self.solve(worker)
        self.assertIsNone(worker.pid)

    def test_partial_reads_do_not_extend_absolute_deadline(self):
        worker = self.worker("fragment")
        with self.assertRaisesRegex(ValueError, "ik_worker_timeout"):
            self.solve(worker, timeout_ns=40_000_000)
        self.assertIsNone(worker.pid)

    def test_startup_timeout_is_bounded(self):
        start = time.monotonic()
        with self.assertRaises(TimeoutError):
            A3NumericalWorker(startup_timeout=.1,
                command=python_command()+[str(FIXTURE), "startup_hang"])
        self.assertLess(time.monotonic()-start, 2.)

    def test_wrong_model_startup_is_rejected(self):
        with self.assertRaisesRegex(ValueError, "ik_worker_model_mismatch"):
            A3NumericalWorker(command=python_command()+[str(FIXTURE), "wrong_model"])

    def test_child_death_between_requests_does_not_trigger_replay(self):
        worker = self.worker()
        self.assertTrue(self.solve(worker).accepted)
        process = worker._process
        process.kill()
        process.wait(timeout=2)
        serial = worker.serial
        with self.assertRaisesRegex(ValueError, "ik_worker_prepare_required"):
            self.solve(worker)
        self.assertEqual(worker.serial, serial)
        self.assertIsNone(worker.pid)

    def test_interrupt_wakes_ipc_waiter_and_reaps_child(self):
        worker = self.worker("hang")
        started = threading.Event()
        errors = []

        def run():
            started.set()
            try:
                self.solve(worker, timeout_ns=300_000_000)
            except ValueError as exc:
                errors.append(str(exc))

        thread = threading.Thread(target=run)
        thread.start()
        self.assertTrue(started.wait(1))
        worker.interrupt()
        thread.join(2)
        self.assertFalse(thread.is_alive())
        self.assertTrue(errors)
        self.assertIsNone(worker.pid)

    def test_close_is_terminal_and_idempotent(self):
        worker = self.worker()
        process = worker._process
        worker.close()
        worker.close()
        self.assertIsNotNone(process.poll())
        with self.assertRaisesRegex(ValueError, "ik_worker_closed"):
            worker.prepare()
        with self.assertRaisesRegex(ValueError, "ik_worker_closed"):
            self.solve(worker)


class ProcessPipelineTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        integration.PipelineTests.setUpClass()

    def setUp(self):
        # Reuse input/geometry fixtures without inheriting or duplicating tests.
        self.flow = integration.PipelineTests()
        self.flow.setUp()
        self.flow.pipeline.close()
        self.flow.pipeline = OfflinePipeline(clock_id="boot", clock=lambda: self.flow.input.now)
        self.addCleanup(self.flow.pipeline.close)
        self.flow.pipeline.start()
        self.pipeline = self.flow.pipeline

    def test_default_pipeline_uses_real_child(self):
        self.flow.engage()
        self.pipeline.submit_latest()
        result = self.flow.result()
        self.assertTrue(result["accepted"])
        self.assertIn("worker", result["stage_timing"])
        metrics = self.pipeline.trace.snapshot()["metrics"]
        self.assertIn("ik_child_cpu", metrics)
        self.assertIn("ik_child_wall", metrics)
        self.assertIn("result_wait_for_poll", metrics)
        self.assertIsNotNone(self.pipeline.worker.pid)

    def test_fault_pauses_and_recovery_requires_new_grip_and_frame(self):
        self.flow.engage()
        self.pipeline.worker.command = python_command()+[str(FIXTURE), "hang"]
        self.pipeline.prepare_worker()
        self.flow.feedback()
        self.flow.send()
        self.flow.send(grips=(1., 1.))
        self.pipeline.submit_latest()
        self.flow.send(grips=(1., 1.))
        self.pipeline.submit_latest()
        result = self.flow.result()
        self.assertEqual(result["reason"], "ik_worker_timeout")
        self.assertIsNone(result["joints"])
        self.assertIsNone(self.pipeline.pending)
        self.assertFalse(self.pipeline.session.engaged)
        self.pipeline.worker.command = None
        self.pipeline.prepare_worker()
        self.flow.send(grips=(1., 1.))
        self.assertFalse(self.pipeline.submit_latest())
        self.flow.feedback()
        self.flow.send()
        frame = self.flow.send(grips=(1., 1.))
        self.pipeline.submit_latest()
        recovered = self.flow.result()
        self.assertTrue(recovered["accepted"])
        self.assertEqual(recovered["source_sequence"], frame["sequence"])

    def test_stop_reaps_child_and_discards_old_result(self):
        self.flow.engage()
        process = self.pipeline.worker._process
        self.pipeline.submit_latest()
        self.pipeline.stop()
        result = self.flow.result()
        self.assertFalse(result["accepted"])
        self.assertIsNone(result["joints"])
        self.pipeline.close()
        self.assertIsNotNone(process.poll())

    def test_normal_pause_rejects_old_result_but_preserves_numerical_child(self):
        self.flow.engage()
        process = self.pipeline.worker._process
        self.pipeline.submit_latest()
        self.flow.send()
        self.assertFalse(self.flow.result()["accepted"])
        self.assertIsNone(process.poll())
        self.flow.feedback()
        self.flow.send(grips=(1., 1.))
        self.pipeline.submit_latest()
        self.assertTrue(self.flow.result()["accepted"])
        self.assertEqual(self.pipeline.worker.pid, process.pid)


if __name__ == "__main__":
    unittest.main()
