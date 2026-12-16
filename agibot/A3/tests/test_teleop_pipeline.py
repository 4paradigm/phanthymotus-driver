"""Offline PICO-to-A3 integration and bounded asynchronous cancellation tests."""
import copy
import math
from pathlib import Path
import sys
import threading
import time
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
from agibot.A3.teleop_pipeline import OfflinePipeline
from agibot.A3.teleop_mapping import RelativeMapping, rotate
from agibot.A3.teleop_kinematics import A3Kinematics, WAIST_NAMES
import test_teleop_session as fixtures


class PipelineTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.kin = A3Kinematics()

    def setUp(self):
        self.input = fixtures.SessionTests()
        self.input.setUp()
        self.joints = [-.25, .3, .15, .5, .1, -.2, .1,
                       -.25, -.3, -.15, .5, -.1, -.2, -.1]
        self.waist = dict.fromkeys(WAIST_NAMES, 0.)
        self.feedback_sequence = 0
        self.pipeline = OfflinePipeline(clock_id="boot", clock=lambda: self.input.now,
                                        solver=self.kin.solve)
        self.addCleanup(self.pipeline.close)
        self.pipeline.start()

    def feedback(self, epoch=1, waist=None):
        self.feedback_sequence += 1
        self.pipeline.update_feedback(self.joints, waist or self.waist,
            received_ns=self.input.now, sequence=self.feedback_sequence, epoch=epoch, clock_id="boot")

    def send(self, **kwargs):
        frame = self.input.frame(**kwargs)
        self.pipeline.receive(frame)
        return frame

    def engage(self):
        buttons = {"left": ["x"], "right": ["a"]}
        for _ in range(11):
            self.feedback()
            self.send(buttons=buttons)
            self.input.now += 100_000_000
        self.feedback()
        self.send()
        self.send(grips=(1., 1.))
        self.assertTrue(self.pipeline.session.engaged)

    def result(self):
        deadline = time.monotonic()+3
        while time.monotonic() < deadline:
            result = self.pipeline.poll()
            if result is not None:
                return result
            time.sleep(.001)
        self.fail("offline solve did not finish")

    def block_solver(self, fail=False):
        entered, release = threading.Event(), threading.Event()

        def solve(*args, **kwargs):
            entered.set()
            if not release.wait(3):
                raise RuntimeError("test_gate_timeout")
            if fail:
                raise RuntimeError("test_solver_error")
            return self.kin.solve(*args, **kwargs)

        self.pipeline.solve = solve
        self.addCleanup(release.set)
        return entered, release

    def test_baseline_requires_fresh_robot_geometry(self):
        buttons = {"left": ["x"], "right": ["a"]}
        for _ in range(10):
            self.send(buttons=buttons)
            self.input.now += 100_000_000
        with self.assertRaisesRegex(ValueError, "feedback_stale"):
            self.send(buttons=buttons)
        self.assertFalse(self.pipeline.session.mapped)
        self.assertIsNone(self.pipeline.mapping.anchor)

    def test_baseline_is_actual_fk_and_zero_delta_preserves_pose(self):
        self.engage()
        targets = self.pipeline.mapping.targets(self.pipeline.session.latest)
        self.assertEqual(targets, self.pipeline.baseline_feedback.poses)
        self.assertTrue(self.pipeline.submit_latest())
        result = self.result()
        self.assertTrue(result["accepted"], result)
        self.assertEqual(result["geometry_diagnostics"]["base_frame"], "pelvis_link")
        self.assertEqual(result["geometry_diagnostics"]["targets"], targets)
        self.assertEqual(len(result["ik_diagnostics"]["seed_q"]), 14)
        self.assertFalse(result["output_active"])
        self.assertLess(max(abs(a-b) for a, b in zip(self.joints, result["joints"])), 1e-9)

    def test_small_pico_motion_maps_and_solves(self):
        self.engage()
        frame = self.input.frame(grips=(1., 1.))
        frame["left"]["position"][0] += .002
        self.pipeline.receive(frame)
        expected = self.pipeline.baseline_feedback.poses[0][0] + .002
        self.assertAlmostEqual(self.pipeline.mapping.targets(frame)[0][0], expected)
        self.pipeline.submit_latest()
        self.assertTrue(self.result()["accepted"])

    def test_newer_input_does_not_starve_inflight_solve(self):
        self.engage()
        entered, release = self.block_solver()
        self.pipeline.submit_latest()
        self.assertTrue(entered.wait(2))
        for _ in range(8):
            self.send(grips=(1., 1.))
            self.pipeline.submit_latest()
        newest = self.pipeline.pending.token.sequence
        self.assertFalse(self.pipeline.submit_latest())
        release.set()
        first = self.result()
        self.assertTrue(first["accepted"])
        self.assertLess(first["source_sequence"], newest)
        self.assertIsNone(self.pipeline.future)
        self.assertTrue(self.pipeline.submit_latest())
        self.assertEqual(self.result()["source_sequence"], newest)
        self.assertIsNone(self.pipeline.pending)

    def test_pending_snapshot_is_rebuilt_from_fresh_feedback_after_delivery(self):
        self.engage()
        entered, release = self.block_solver()
        self.pipeline.submit_latest()
        self.assertTrue(entered.wait(2))
        self.send(grips=(1., 1.))
        self.pipeline.submit_latest()
        old_sequence = self.pipeline.pending.token.sequence
        self.input.now += 80_000_000
        self.feedback()
        latest = self.send(grips=(1., 1.))
        release.set()
        self.assertTrue(self.result()["accepted"])
        self.assertIsNone(self.pipeline.future)
        self.pipeline.submit_latest()
        self.assertEqual(self.pipeline.inflight.token.sequence, latest["sequence"])
        self.assertGreater(self.pipeline.inflight.token.sequence, old_sequence)
        self.assertEqual(self.pipeline.inflight.feedback.received_ns, self.input.now)

    def test_pause_then_regrip_rejects_inflight_result(self):
        self.engage()
        entered, release = self.block_solver()
        self.pipeline.submit_latest()
        self.assertTrue(entered.wait(2))
        self.send()
        self.send(grips=(1., 1.))
        release.set()
        result = self.result()
        self.assertFalse(result["accepted"])
        self.assertIsNone(result["joints"])

    def test_deadline_is_not_refreshed_by_new_feedback(self):
        self.engage()
        entered, release = self.block_solver()
        self.pipeline.submit_latest()
        self.assertTrue(entered.wait(2))
        self.input.now += 300_000_000
        self.feedback()
        self.send(grips=(1., 1.))
        release.set()
        self.assertEqual(self.result()["reason"], "obsolete_or_expired_result")

    def test_close_rejects_result_without_waiting_for_solver(self):
        self.engage()
        entered, release = self.block_solver()
        self.pipeline.submit_latest()
        self.assertTrue(entered.wait(2))
        self.pipeline.close()
        self.assertFalse(self.pipeline.submit_latest())
        release.set()
        self.assertFalse(self.result()["accepted"])

    def test_feedback_epoch_change_stops_session(self):
        self.engage()
        self.feedback(epoch=2)
        self.assertFalse(self.pipeline.session.running)
        self.assertIsNone(self.pipeline.mapping.anchor)

    def test_waist_change_does_not_silently_reanchor(self):
        self.engage()
        # Small standing-balance waist sway (<0.15 rad) is absorbed by live FK.
        self.feedback(waist=dict(zip(WAIST_NAMES, (.02, 0., 0.))))
        self.assertTrue(self.pipeline.submit_latest())
        self.result()
        # Deliberate large waist rotation (>0.15 rad) pauses and requests recalibration.
        self.feedback(waist=dict(zip(WAIST_NAMES, (.20, 0., 0.))))
        with self.assertRaisesRegex(ValueError, "waist_changed_recalibrate"):
            self.pipeline.submit_latest()
        self.assertFalse(self.pipeline.session.engaged)

    def test_older_feedback_limits_the_new_target_without_extending_its_deadline(self):
        self.engage()
        stamp = self.input.now
        self.input.now += 250_000_000
        self.send(grips=(1., 1.))
        self.assertTrue(self.pipeline.submit_latest())
        result = self.result()
        self.assertTrue(result["accepted"])
        self.assertEqual(result["deadline_ns"], stamp + 300_000_000)
        self.assertEqual(result["validity_diagnostics"]["remaining_ms_at_poll"], 50.)

    def test_feedback_gap_requires_regrip(self):
        self.engage()
        self.input.now += 250_000_000
        self.send(grips=(1., 1.))
        self.input.now += 50_000_001
        self.feedback()
        self.assertEqual(self.pipeline.session.reason, "feedback_gap")
        self.send(grips=(1., 1.))
        self.assertFalse(self.pipeline.submit_latest())

    def test_invalid_feedback_never_replaces_good_snapshot(self):
        self.feedback()
        old = self.pipeline.feedback
        with self.assertRaisesRegex(ValueError, "old_feedback"):
            self.pipeline.update_feedback(self.joints, self.waist, received_ns=self.input.now,
                sequence=0, epoch=1, clock_id="boot")
        self.assertIs(self.pipeline.feedback, old)

    def test_ik_failure_pauses_and_clears_pending(self):
        self.engage()
        entered, release = self.block_solver(fail=True)
        self.pipeline.submit_latest()
        self.assertTrue(entered.wait(2))
        self.send(grips=(1., 1.))
        self.pipeline.submit_latest()
        release.set()
        self.assertEqual(self.result()["reason"], "ik_failed")
        self.assertIsNone(self.pipeline.pending)
        self.assertFalse(self.pipeline.session.engaged)

    def test_robot_motion_invalidates_inflight_seed(self):
        self.engage()
        entered, release = self.block_solver()
        self.pipeline.submit_latest()
        self.assertTrue(entered.wait(2))
        self.joints[0] += .06
        self.feedback()
        release.set()
        result = self.result()
        self.assertFalse(result["accepted"])
        self.assertIsNone(result["joints"])

    def test_space_reset_invalidates_geometric_baseline_and_result(self):
        self.engage()
        entered, release = self.block_solver()
        self.pipeline.submit_latest()
        self.assertTrue(entered.wait(2))
        self.send(grips=(1., 1.), epoch=(1, 2))
        release.set()
        self.assertFalse(self.result()["accepted"])
        self.assertFalse(self.pipeline.session.mapped)
        self.assertFalse(self.pipeline.submit_latest())

    def test_reset_chord_drops_inflight_and_pending(self):
        self.engage()
        entered, release = self.block_solver()
        self.pipeline.submit_latest()
        self.assertTrue(entered.wait(2))
        self.send(grips=(1., 1.))
        self.pipeline.submit_latest()
        buttons = {"left": ["y"], "right": ["b"]}
        for _ in range(11):
            self.feedback()
            self.send(buttons=buttons)
            self.input.now += 100_000_000
        release.set()
        self.assertFalse(self.result()["accepted"])
        self.assertIsNone(self.pipeline.pending)
        self.assertFalse(self.pipeline.session.mapped)

    def test_unreachable_input_pauses_without_usable_joints(self):
        self.engage()
        frame = self.input.frame(grips=(1., 1.))
        frame["left"]["position"][0] = 10.
        self.pipeline.receive(frame)
        self.pipeline.submit_latest()
        result = self.result()
        self.assertFalse(result["accepted"])
        self.assertIsNone(result["joints"])
        self.assertFalse(self.pipeline.session.engaged)

    def test_new_feedback_never_refreshes_old_sample_timestamps(self):
        self.engage()
        old = self.pipeline.feedback
        self.input.now += 250_000_000
        self.send(grips=(1., 1.))
        self.input.now += 50_000_001
        with self.assertRaisesRegex(ValueError, "feedback_stale"):
            self.pipeline.update_feedback(self.joints, self.waist, received_ns=old.received_ns,
                sequence=old.sequence+1, epoch=old.epoch, clock_id="boot")
        self.assertIs(self.pipeline.feedback, old)
        with self.assertRaisesRegex(ValueError, "feedback_stale"):
            self.pipeline.submit_latest()
        self.assertFalse(self.pipeline.session.engaged)

    def test_regrip_does_not_reanchor_controller_delta(self):
        self.engage()
        anchor = self.pipeline.mapping.anchor
        self.send()
        frame = self.input.frame(grips=(1., 1.))
        frame["left"]["position"][0] += .002
        self.pipeline.receive(frame)
        self.assertIs(self.pipeline.mapping.anchor, anchor)
        self.pipeline.submit_latest()
        result = self.result()
        self.assertTrue(result["accepted"])
        self.assertAlmostEqual(self.pipeline.mapping.targets(frame)[0][0],
                               self.pipeline.baseline_feedback.poses[0][0]+.002)


class MappingTests(unittest.TestCase):
    def setUp(self):
        helper = fixtures.SessionTests()
        helper.setUp()
        self.frame = helper.frame()
        self.poses = ((.3, .2, .1, 0., 0., 0., 1.), (.3, -.2, .1, 0., 0., 0., 1.))

    def test_heading_rotation_scale_and_side_separation(self):
        self.frame["head_reference"]["orientation_xyzw"] = [0., 0., math.sqrt(.5), math.sqrt(.5)]
        mapping = RelativeMapping(scale=.5)
        mapping.calibrate(self.frame, self.poses)
        current = copy.deepcopy(self.frame)
        current["left"]["position"][1] += .1
        targets = mapping.targets(current)
        self.assertAlmostEqual(targets[0][0], .35)
        self.assertAlmostEqual(targets[0][1], .2)
        self.assertEqual(targets[1], self.poses[1])

    def test_head_straight_up_has_no_heading(self):
        self.frame["head_reference"]["orientation_xyzw"] = [0., math.sqrt(.5), 0., math.sqrt(.5)]
        with self.assertRaisesRegex(ValueError, "head_heading_unavailable"):
            RelativeMapping().calibrate(self.frame, self.poses)

    def test_orientation_delta_and_equivalent_quaternions(self):
        mapping = RelativeMapping()
        mapping.calibrate(self.frame, self.poses)
        current = copy.deepcopy(self.frame)
        q = [0., 0., math.sin(.05), math.cos(.05)]
        current["left"]["orientation_xyzw"] = q
        target = mapping.targets(current)[0]
        current["left"]["orientation_xyzw"] = [-v for v in q]
        other = mapping.targets(current)[0]
        self.assertAlmostEqual(abs(sum(a*b for a, b in zip(target[3:], other[3:]))), 1.)
        rotated = rotate(target[3:], (1., 0., 0.))
        self.assertAlmostEqual(rotated[0], math.cos(.1))
        self.assertAlmostEqual(rotated[1], math.sin(.1))


if __name__ == "__main__":
    unittest.main()
