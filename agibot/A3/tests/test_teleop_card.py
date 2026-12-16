"""A3 operator and recording scenarios using a simulated bridge."""
from collections import deque
import json
from pathlib import Path
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
from agibot.A3.teleop_card import TeleopPreviewCard
from agibot.A3.teleop_pipeline import OfflinePipeline
from agibot.A3.teleop_kinematics import A3Kinematics, JOINT_NAMES, WAIST_NAMES
import test_teleop_session as fixtures


class FakeBridge:
    def __init__(self):
        self.events = deque()
        self.published = []
        self.closed = False
        self.fault = None

    def drain(self):
        self.check()
        result = list(self.events)
        self.events.clear()
        return result

    def check(self):
        if self.fault:
            raise ValueError(self.fault)

    def publish(self, value):
        self.published.append(value)

    def close(self):
        self.closed = True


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
            bridge_factory=self.bridge, motion_player_probe=lambda: True,
            recordings_dir=Path(tmp.name) / "recordings", lock_path=str(Path(tmp.name) / "arm.lock"))
        self.card.clock_id = "boot"
        self.addCleanup(self.card.stop)

    def bridge(self, *, live=False):
        bridge = FakeBridge()
        bridge.live = live
        bridge.send_arm_reference = lambda *args: self.published.append(tuple(map(tuple, args)))
        bridge.stop_arm_output = lambda: {"confirmed": True, "max_joint_velocity_rad_s": .0073,
                                          "reason": "measured_joints_settled"}
        return bridge

    def _start_live(self, *, grip=False):
        res = self.card.dispatch("start", {"input_topic": "/teleop/command"})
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

    def _estop_event(self):
        return {"kind": "estop", "received_ns": self.input.now,
                "value": {"data": {"wired_emergency_stop": False, "wireless_emergency_stop": False,
                                   "software_emergency_stop": False, "reason": "Reason_UNDEFINED"}}}

    def _calibrate_and_grip(self):
        events = self.card.bridge.events
        for _ in range(11):
            events.extend([self._mode_event(), self._estop_event()])
            self._step_input(buttons={"left": ["x"], "right": ["a"]})
            self.input.now += 100_000_000
        events.append(self._estop_event())
        self._step_input()
        self._live_tick(grips=(1., 1.))

    def _live_tick(self, grips=None, *, count=1):
        for _ in range(count):
            self.input.now += 10_000_000
            events = self.card.bridge.events
            events.append(self._estop_event())
            events.append(self._feedback_event())
            if grips is not None:
                self.frame(grips=grips)
            self.card.step()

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

    def _start_teaching_capture(self):
        self._start_live(grip=True)
        mapping = self.card.info()["session"]["mapping_epoch"]
        result = self.card.dispatch("record_start", {"expected_mapping": mapping})
        return {"filename": result["recording"]["filename"], "expected_mapping": mapping}

    def _send_teaching_frames(self):
        self.card.pipeline.future.result(timeout=2)
        self._live_tick(count=3)
        self._live_tick(grips=(0., 0.))
        status = self.card.info()["recording"]
        self.assertTrue(status["active"] and status["paused"], status)
        self.assertIsNone(self.card.executor.bus.owner)
        return status

    def _finish_teaching(self, args):
        saved = self.card.dispatch("finish", args)
        self.assertTrue(saved["complete"], saved)
        self.assertEqual(saved["filename"], args["filename"])
        return saved

    def test_teaching_can_regrip_and_recalibrate_without_splitting_a_recording(self):
        args = self._start_teaching_capture()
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
        self.assertEqual(self._finish_teaching(args)["frames"], third["frames"])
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
