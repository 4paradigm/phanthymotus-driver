"""A3 operator and recording scenarios using a simulated bridge."""
import json
from pathlib import Path
import sys
import tempfile
import threading
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
from agibot.A3.teleop_card import TeleopPreviewCard
from agibot.A3.teleop_pipeline import OfflinePipeline
from agibot.A3.teleop_kinematics import A3Kinematics, JOINT_NAMES, WAIST_NAMES
import test_teleop_session as fixtures


class TeleopCleanupTests(unittest.TestCase):
    @patch.dict("os.environ", A3_TELEOP_MDU="192.0.2.23")
    def test_rebuilding_live_bridge_requires_a_fresh_handoff_for_this_mdu(self):
        probe = Mock(return_value=True)
        card = TeleopPreviewCard(default_mode="live", background=False, motion_player_probe=probe)
        for extra in ({}, {"_stop_ack_mdu": "192.0.2.19"}):
            result = card.dispatch("start", {"input_topic": "/teleop/command", **extra})
            self.assertEqual(result["error"], "motion_player_handoff_required")
        probe.assert_not_called()

    def test_fault_cleanup_updates_errors_under_lock_but_closes_outside_it(self):
        writes = []

        class Card(TeleopPreviewCard):
            def __setattr__(self, name, value):
                if name == "error" and value:
                    writes.append((value, self.lock.locked()))
                super().__setattr__(name, value)

        card = Card(background=False)
        card.lock = threading.Lock()
        card.step = Mock(side_effect=RuntimeError("bridge_fault"))
        card._pause_tracking = Mock()

        def close():
            self.assertFalse(card.lock.locked())
            raise RuntimeError("close_failed")

        card.executor = SimpleNamespace(close=close, capture=None,
                                        bus=SimpleNamespace(offline=False, owner="held"))
        card._run()
        self.assertEqual(writes, [("bridge_fault", True), ("arm_stop_unconfirmed", True),
                                  ("arm_stop_unconfirmed; cleanup: preview_cleanup_unconfirmed: close_failed", True)])
        self.assertFalse(card.output_released)


class LiveTeleopCardTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.kin = A3Kinematics()

    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.input = fixtures.SessionTests()
        self.input.setUp()
        self.published = []
        self.sequence = 0
        self.positions = [-.25, .3, .15, .5, .1, -.2, .1,
                          -.25, -.3, -.15, .5, -.1, -.2, -.1]
        self.card = TeleopPreviewCard(
            clock=lambda: self.input.now, background=False, default_mode="live",
            pipeline_factory=lambda **kwargs: OfflinePipeline(**kwargs, solver=self.kin.solve),
            bridge_factory=self.bridge, motion_player_probe=lambda host: True,
            recordings_dir=Path(tmp.name) / "recordings", lock_path=str(Path(tmp.name) / "arm.lock"))
        self.card.clock_id = "boot"
        self.addCleanup(self.card.stop)

    def bridge(self, *, live=False):
        events, feedback = [], []
        def drain():
            batch = events.copy()
            events.clear()
            return batch
        return SimpleNamespace(live=live, events=events, drain=drain, check=lambda: None, close=lambda: None,
            published=feedback, publish=feedback.append,
            send_arm_reference=lambda *args: self.published.append(tuple(map(tuple, args))),
            stop_arm_output=lambda: {"confirmed": True, "max_joint_velocity_rad_s": .0073,
                                     "reason": "measured_joints_settled"})

    def _start_live(self, *, grip=False):
        with patch.dict("os.environ", A3_TELEOP_MDU="192.0.2.23"):
            res = self.card.dispatch("start", {"input_topic": "/teleop/command", "_stop_ack_mdu": "192.0.2.23"})
        self.assertEqual(res["state"], "ready", res)
        self.assertEqual(res["mode"], "live")
        self.assertFalse(res["preview_only"])
        self.assertTrue(self.card.bridge.live)
        if grip:
            self._calibrate_and_grip()

    def frame(self, **kwargs):
        self.card.bridge.events.append({"kind": "input", "data": json.dumps(self.input.frame(**kwargs))})

    def _feedback_event(self):
        self.sequence += 1
        timing = {"received_ns": self.input.now, "source_stamp_ns": self.input.now}
        return {"kind": "feedback", "sequence": self.sequence, "epoch": 1, "groups": {
            "arm": {"name": list(JOINT_NAMES), "position": list(self.positions), **timing},
            "waist": {"name": list(WAIST_NAMES), "position": [0., 0., 0.], **timing}}}

    def _step_input(self, **kwargs):
        self.card.bridge.events.append(self._feedback_event())
        self.frame(**kwargs)
        self.card.step()

    def _mode_event(self):
        return {"kind": "mode", "received_ns": self.input.now,
                "value": {"header": {"code": "0"}, "info": {
                    "current_action": "MotionControlAction_MOTION",
                    "status": "MotionControlActionStatus_RUNNING"}}}

    def _authority_event(self):
        return {"kind": "authority", "received_ns": self.input.now, "motion_player_stopped": True}

    def _estop_event(self):
        return {"kind": "estop", "received_ns": self.input.now,
                "value": {"data": {"wired_emergency_stop": False, "wireless_emergency_stop": False,
                                   "software_emergency_stop": False, "reason": "Reason_UNDEFINED"}}}

    def _calibrate_and_grip(self):
        events = self.card.bridge.events
        for _ in range(11):
            events.extend([self._mode_event(), self._authority_event(), self._estop_event()])
            self._step_input(buttons={"left": ["x"], "right": ["a"]})
            self.input.now += 100_000_000
        events.append(self._estop_event())
        self._step_input()
        self._live_tick(grips=(1., 1.))

    def _live_tick(self, grips=None, *, count=1):
        for _ in range(count):
            self.input.now += 10_000_000
            events = self.card.bridge.events
            events.extend([self._estop_event(), self._authority_event(), self._feedback_event()])
            if grips is not None:
                self.frame(grips=grips)
            self.card.step()

    def test_status_reads_and_fresh_feedback_do_not_renew_authority(self):
        self._start_live()
        self.input.now += 1_100_000_000
        events = self.card.bridge.events
        events.extend([self._mode_event(), self._estop_event(), self._feedback_event()])
        self.card.step()
        self.assertFalse(self.card.info()["control_ready"])
        stamp = self.input.now
        events.append(self._authority_event())
        self.card.step()
        for elapsed in (0, 200_000_000, 499_999_999, 500_000_000):
            self.input.now = stamp + elapsed
            events.extend([self._estop_event(), self._feedback_event()])
            self.card.step()
            self.assertEqual(self.card.info()["control_ready"], elapsed < 500_000_000)
            self.assertEqual(self.card.control_cache.samples["authority"][1], stamp)
        with self.assertRaisesRegex(ValueError, "real_control_conditions_unverified"):
            self.card.executor.bus.claim()
        events.append(self._authority_event())
        self.card.step()
        self.assertTrue(self.card.info()["control_ready"])
        self.input.now += 1
        events.append(dict(self._authority_event(), motion_player_stopped="false"))
        self.card.step()
        self.assertFalse(self.card.info()["control_ready"])

    def test_authority_expiration_cuts_an_active_replay_with_fresh_feedback(self):
        self._start_live()
        self.input.now += 1_100_000_000
        events = self.card.bridge.events
        events.extend([self._mode_event(), self._authority_event(), self._estop_event(), self._feedback_event()])
        self.card.step()
        frames = [(i * 10_000_000, tuple(self.positions)) for i in range(100)]
        self.card.store.read = Mock(return_value=(frames, "sha", {}))
        result = self.card.dispatch("play", {"filename": "clip", "execute": True})
        self.assertEqual(result["state"], "running")
        for _ in range(49):
            self.input.now += 10_000_000
            events.extend([self._estop_event(), self._feedback_event()])
            self.card.step()
        count = len(self.published)
        self.assertGreater(count, 0)
        self.input.now += 10_000_000
        events.extend([self._estop_event(), self._feedback_event()])
        self.card.step()
        self.assertEqual(len(self.published), count)
        self.assertEqual(self.card.info()["replay"]["reason"], "real_control_conditions_unverified")
        self.assertTrue(self.card.info()["last_stop"]["confirmed"])
        self.assertIsNone(self.card.executor.bus.owner)

    def test_mode_expiry_limits_inflight_frames_and_stops_replay_despite_other_fresh_sources(self):
        self._start_live()
        self.input.now += 1_100_000_000
        start = self.input.now
        events = self.card.bridge.events
        events.extend([self._mode_event(), self._authority_event(), self._estop_event(), self._feedback_event()])
        self.card.step()
        frames = [(i * 10_000_000, tuple(self.positions)) for i in range(200)]
        self.card.store.read = Mock(return_value=(frames, "sha", {}))
        self.assertEqual(self.card.dispatch("play", {"filename": "clip", "execute": True})["state"], "running")
        deadlines = []
        bus = self.card.executor.bus
        bus.forward_deadline = True
        bus.publish = lambda *args, deadline_ns, rate_limit_rad_s: deadlines.append(deadline_ns)
        # The next GetAction starts at 500 ms and takes 390 ms. Feedback,
        # estop and authority continue to arrive even when later polls stall.
        self._live_tick(count=50)
        mode = self._mode_event()
        self._live_tick(count=38)
        events.append(mode)
        self._live_tick(count=61)
        self.assertEqual(len(deadlines), 149)
        self.assertEqual(deadlines[-1], start + 1_500_000_000)
        self.assertTrue(self.card.info()["control_ready"])
        self._live_tick()
        self.assertEqual(len(deadlines), 149)
        self.assertFalse(self.card.info()["control_ready"])
        self.assertEqual(self.card.info()["replay"]["reason"], "real_control_conditions_unverified")
        self.assertTrue(self.card.info()["last_stop"]["confirmed"])
        self.assertIsNone(bus.owner)

    def test_mode_without_request_timestamp_cannot_be_retimed_at_drain(self):
        self._start_live()
        event = self._mode_event()
        del event["received_ns"]
        self.card.bridge.events.append(event)
        with self.assertRaisesRegex(ValueError, "invalid_control_state_time"):
            self.card.step()
        self.assertNotIn("mode", self.card.control_cache.samples)

    def test_tracking_does_not_emit_or_record_an_expired_target_at_300_ms(self):
        self._start_live()
        recording = self.card.dispatch("record_start", {})["recording"]
        self.assertTrue(recording["active"])
        self.assertEqual(recording["frames"], 0)
        self._calibrate_and_grip()
        self.card.pipeline.future.result(timeout=2)
        self._live_tick(count=2)  # Install the first target before the next 100 Hz write.
        # A small feedback change must not replace the transmitted reference on disk.
        self.positions[0] += .01
        self._live_tick()
        self.positions[0] -= .01
        self.assertEqual(self.card.info()["recording"]["frames"], 2)
        target = self.card.executor.target
        self._live_tick(count=26)
        self.assertTrue(self.card.info()["recording"]["active"])
        self.assertEqual(self.input.now - target.token.received_ns, 290_000_000)
        count = len(self.published)
        self._live_tick()
        info = self.card.info()
        self.assertEqual(info["recording"]["reason"], "executor_target_expired")
        self.assertEqual(len(self.published), count)
        self.assertEqual(info["recording"]["frames"], count)
        self.assertFalse(info["output_active"])

    def _send_teaching_frames(self):
        self.card.pipeline.future.result(timeout=2)
        self._live_tick(count=3)
        self._live_tick(grips=(0., 0.))
        status = self.card.info()["recording"]
        self.assertTrue(status["active"] and status["paused"], status)
        self.assertIsNone(self.card.executor.bus.owner)
        return status

    def test_rate_fault_stops_recording_and_retains_publish_window(self):
        self._start_live(grip=True)
        mapping = self.card.info()["session"]["mapping_epoch"]
        self.card.dispatch("record_start", {"expected_mapping": mapping})
        self.card.pipeline.future.result(timeout=2)
        self._live_tick(count=3)
        count = len(self.published)
        self.assertGreater(count, 0)
        now = self.input.now
        timing = {"stage": "deadline_conflict", "checked_ns": now, "submitted_ns": now - 8_000_000,
                  "deadline_ns": now + 1_000_000, "earliest_ns": now + 2_000_000,
                  "previous_wait_ns": 9_500_000, "rate_limit_rad_s": .5}
        self.card.bridge.events.append({"kind": "fault", "deadline_timing": dict(timing, positions=[1]),
                                        "reason": "arm_command_write_failed: arm_command_rate_limit"})
        self.card.bridge.stop_arm_output = lambda: {"confirmed": True, "write_error": "arm_command_write_failed"}
        with patch.object(self.card.cancel, "wait", side_effect=[False, True]):
            self.card._run()
        info = self.card.info()
        self.assertFalse(info["output_active"])
        self.assertTrue(info["last_stop"]["confirmed"])
        self.assertEqual(info["last_stop"]["write_error"], "arm_command_write_failed")
        self.assertEqual(info["output_fault"], "arm_command_write_failed")
        self.assertEqual(info["last_recording"]["reason"], "preview_fault")
        self.assertTrue(info["last_recording"]["complete"])
        self.assertEqual(len(self.published), count)
        events = info["timing_trace"]["first_fault"]["events"]
        rejected, = [e for e in events if e["kind"] == "arm_command_rate_limit"]
        self.assertEqual({k: rejected[k] for k in timing}, timing)
        self.assertNotIn("positions", rejected)
        self._start_live()
        self.assertIsNone(self.card.info()["last_stop"])
        self.assertIsNone(self.card.info()["output_fault"])

    def test_earlier_publication_deadline_retains_replay_source_and_actual_lateness(self):
        self.card.replay = Mock()
        self.card.replay.command_timing.return_value = {"source_index": 5, "deadline_source": "gap"}
        self.card._trace_rejected_command({"stage": "before_publish", "submitted_ns": 10_000_000,
                                           "requested_deadline_ns": 40_000_001, "deadline_ns": 31_000_001,
                                           "checked_ns": 32_000_001})
        self.card.replay.command_timing.assert_called_once_with(10_000_000, 40_000_001)
        event = self.card.trace.events[-1]
        self.assertEqual((event["deadline_source"], event["source_index"], event["late_ns"]),
                         ("publish_gap", 5, 1_000_000))

    def test_child_expiry_stops_replay_and_retains_timing_and_cut_receipt(self):
        self._start_live()
        self.input.now += 1_100_000_000
        self.card.bridge.events.extend([self._mode_event(), self._authority_event(), self._estop_event(), self._feedback_event()])
        self.card.step()
        frames = [(i * 10_000_000, tuple(self.positions)) for i in range(8)]
        self.card.store.read = Mock(return_value=(frames, "sha", {}))
        args = {"filename": "clip", "execute": True}
        self.assertEqual(self.card.dispatch("play", args)["state"], "running")
        self._live_tick()
        issued = self.input.now
        self._live_tick(count=2)
        self.input.now += 22_000_000
        fault = "arm_command_write_failed: arm_command_expired"
        self.card.bridge.events.append({"kind": "fault", "reason": fault, "deadline_timing": {
            "stage": "after_decode", "submitted_ns": issued, "deadline_ns": issued + 40_000_001,
            "checked_ns": self.input.now}})
        self.card.bridge.stop_arm_output = lambda: {"confirmed": True, "write_error": "arm_command_expired"}
        with patch.object(self.card.cancel, "wait", side_effect=[False, True]):
            self.card._run()
        info = self.card.info()
        self.assertTrue(info["last_stop"]["confirmed"])
        self.assertEqual(info["replay"]["reason"], "arm_command_expired")
        self.assertFalse(info["output_active"])
        events = info["timing_trace"]["first_fault"]["events"]
        rejected, = [e for e in events if e["kind"] == "arm_command_expired"]
        self.assertEqual(rejected["source_index"], 0)
        self.assertEqual(rejected["deadline_source"], "gap")
        self.assertEqual(rejected["late_ns"], 1_999_999)
        retry = self.card.dispatch("play", args)
        self.assertEqual(retry["error"], "start_teleop_before_recording_or_replay")
        self.assertEqual(retry["last_fault"], fault)
        self.assertEqual(len(self.published), 3)

    def test_teaching_can_regrip_and_recalibrate_without_splitting_a_recording(self):
        self._start_live(grip=True)
        mapping = self.card.info()["session"]["mapping_epoch"]
        result = self.card.dispatch("record_start", {"expected_mapping": mapping})
        args = {"filename": result["recording"]["filename"], "expected_mapping": mapping}
        first = self._send_teaching_frames()
        # Remain idle with fresh input. No held frames should fill the timeline.
        self._live_tick(grips=(0., 0.), count=40)
        self.assertEqual(self.card.info()["recording"], first)
        self._live_tick(grips=(1., 1.))
        second = self._send_teaching_frames()
        self.assertGreater(second["sent_frames"], first["sent_frames"])
        self._calibrate_and_grip()
        third = self._send_teaching_frames()
        self.assertEqual(third["filename"], args["filename"])
        self.assertGreater(third["sent_frames"], second["sent_frames"])
        self.assertLess(third["duration_s"], .4)
        self.assertGreater(self.card.info()["session"]["mapping_epoch"], args["expected_mapping"])
        wrong = dict(args, expected_mapping=args["expected_mapping"] + 1)
        self.assertEqual(self.card.dispatch("finish", wrong)["error"], "teaching_session_changed")
        saved = self.card.dispatch("finish", args)
        self.assertTrue(saved["complete"], saved)
        self.assertEqual(saved["filename"], args["filename"])
        self.assertEqual(saved["frames"], third["frames"])
        self.assertEqual(self.card.store.names(), [args["filename"]])
        self.assertFalse(self.card.info()["session"]["mapped"])

    def _assert_live_halt(self, reason, **event):
        self._start_live(grip=True)
        self.input.now += 10_000_000
        self.card.bridge.events.append(event)
        self.card.step()
        self.assertFalse(self.card.pipeline.session.engaged)
        self.assertEqual(self.card.pipeline.session.reason, reason)
        self.assertIsNone(self.card.executor.lease)

    def test_live_mode_publishes_14_dof_frames_and_supports_release_and_regrip(self):
        self._start_live(grip=True)
        self.card.pipeline.future.result(timeout=2)
        self._live_tick(count=2)
        self.assertGreaterEqual(len(self.published), 1)

        self.assertEqual(self.published[-1][0], JOINT_NAMES)
        self.assertEqual(self.published[-1][2], (0.,)*14)
        self.assertEqual(self.published[-1][3], (0.,)*14)
        info = self.card.info()
        self.assertTrue(info["output_active"])
        self.assertEqual(self.card.bridge.published[-1]["state"], "active")
        self.assertFalse(self.card.bridge.published[-1]["execution"]["synthetic_conditions"])

        # Release grip -> cleanly releases lease via verified CUT stop
        count_before = len(self.published)
        self._live_tick(grips=(0., 0.))
        self.assertIsNone(self.card.executor.lease)
        self.assertEqual(self.card.executor.state, "hold")
        self.assertEqual(len(self.published), count_before)

        # Re-grip -> smoothly re-arms and publishes again
        self._live_tick(grips=(1., 1.))
        self.card.pipeline.future.result(timeout=2)
        self._live_tick(count=2)
        self.assertGreater(len(self.published), count_before)

    def test_live_mode_halts_immediately_on_external_arm_command(self):
        self._assert_live_halt("external_arm_command_detected", kind="external_command",
                               topic="/motion/control/arm_joint_command", frame_id="other")

    def test_live_mode_halts_immediately_on_external_pnc_command(self):
        self._assert_live_halt("external_arm_command_detected", kind="external_command",
                               topic="/motion/control/pnc/arm_joint_command", serialized_bytes=48)


if __name__ == "__main__":
    unittest.main()
