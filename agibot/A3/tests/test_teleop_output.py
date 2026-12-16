"""Real-output adapter tests use fake publisher/conditions, never ROS hardware."""
from dataclasses import replace
from pathlib import Path
import sys
import tempfile
import threading
import time
import unittest
import types

sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
from agibot.A3.teleop_output import ArmLease, ControlObservation, RobotReferenceBus, JointRepeatChannel
from agibot.A3.teleop_output import ControlStateCache, RosJointReferenceWriter
from agibot.A3.teleop_executor import ReferenceExecutor, ExecutionContext, OfflineTarget
from agibot.A3.teleop_session import IntentToken
from agibot.A3.teleop_kinematics import MODEL_SHA256


class OutputTests(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.path = str(Path(temp.name)/"arm.lock")
        self.now = 10_000_000_000
        self.observation = ControlObservation("boot", self.now, True, False, True, True, "fixture")
        self.writes, self.stops = [], []
        def stopped():
            self.stops.append(True)
            return {"confirmed": True, "test_only": True}
        self.bus = RobotReferenceBus(publish=lambda *args: self.writes.append(args),
            observe=lambda: self.observation, stop_strategy=stopped, clock_id="boot",
            lock_path=self.path, clock=lambda: self.now)
        self.executor = ReferenceExecutor(self.bus, clock=lambda: self.now)
        self.addCleanup(self.cleanup)
        self.token = IntentToken("session", 1, 1, ("pico", "headset", 1, 1), 1, self.now)
        self.context = ExecutionContext(self.token, (0.,)*14, self.now, 1, "MOTION", False, True, True)

    def cleanup(self):
        self.bus.stop_strategy = lambda: {"confirmed": True}
        self.executor.close()

    def emit(self):
        self.executor.arm(self.context)
        self.executor.offer(OfflineTarget(self.token, (.1, 0., 0., 0., 0., 0., 0.)*2,
                            self.now+100_000_000, 1, MODEL_SHA256))
        self.now += 10_000_000
        return self.executor.tick()

    def test_shared_executor_sends_full_frame_then_confirmed_stop(self):
        frame = self.emit()
        self.assertIsNotNone(frame)
        self.assertFalse(frame.offline)
        self.assertEqual(len(self.writes), 1)
        self.assertEqual(len(self.writes[0][1]), 14)
        self.assertTrue(self.executor.status()["output_active"])
        self.executor.stop()
        self.assertEqual(len(self.stops), 1)
        self.assertFalse(self.executor.status()["output_active"])

    def test_unknown_or_stale_conditions_cannot_claim(self):
        for fields in ({"motion": None}, {"estop": True}, {"external_writer_absent": None},
                       {"motion_player_stopped": None}, {"observed_ns": self.now-200_000_001}):
            self.observation = replace(self.observation, **fields)
            with self.assertRaisesRegex(ValueError, "unverified"):
                self.executor.arm(self.context)
            self.assertEqual(self.writes, [])

    def test_new_estop_prevents_next_write(self):
        self.emit()
        self.observation = replace(self.observation, estop=True)
        self.now += 10_000_000
        self.assertIsNone(self.executor.tick())
        self.assertEqual(len(self.writes), 1)
        self.assertEqual(len(self.stops), 1)

    def test_unconfirmed_stop_retains_lease_and_blocks_other_writer(self):
        self.emit()
        self.bus.stop_strategy = lambda: {"confirmed": False}
        self.executor.stop()
        self.assertEqual(self.executor.reason, "arm_stop_unconfirmed")
        self.assertIsNone(self.executor.tick())
        other = ArmLease(self.path)
        with self.assertRaisesRegex(ValueError, "arm_output_busy"):
            other.acquire()

    def test_real_output_cannot_use_record_only_gap_policy(self):
        with self.assertRaisesRegex(ValueError, "preview_only"):
            ReferenceExecutor(self.bus, gap_policy="record")

    def test_legacy_repeat_and_new_backend_share_cross_process_lock(self):
        channel = JointRepeatChannel(self.path)
        self.addCleanup(channel.stop)
        channel.send(lambda: None, 500)
        with self.assertRaisesRegex(ValueError, "arm_output_busy"):
            self.executor.arm(self.context)
        channel.stop()
        self.executor.arm(self.context)

    def test_legacy_stop_has_no_late_writes_and_replacement_not_interleaved(self):
        channel = JointRepeatChannel(self.path)
        self.addCleanup(channel.stop)
        events = []
        channel.send(lambda: events.append("old"), 300)
        time.sleep(.025)
        channel.send(lambda: events.append("new"), 300)
        time.sleep(.025)
        channel.stop()
        count = len(events)
        time.sleep(.025)
        self.assertEqual(len(events), count)
        first_new = events.index("new")
        self.assertNotIn("old", events[first_new:])


class StateCacheTests(unittest.TestCase):
    def setUp(self):
        self.now = 1_000_000_000
        self.cache = ControlStateCache(clock_id="host", mode_age_ns=200_000_000,
                                       clock=lambda: self.now)
        self.mode = {"header": {"code": "0"}, "info": {
            "current_action": "MotionControlAction_MOTION", "status": "MotionControlActionStatus_RUNNING"}}
        self.estop = {"data": {"wired_emergency_stop": False, "wireless_emergency_stop": False,
            "software_emergency_stop": False, "reason": "Reason_UNDEFINED"}}

    def ready(self):
        self.cache.update_mode(self.mode, received_ns=self.now)
        self.cache.update_estop(self.estop, received_ns=self.now)
        self.cache.update_authority(external_writer_absent=True, motion_player_stopped=True,
                                    evidence_id="fixture", received_ns=self.now)

    def test_unknown_defaults_never_authorize(self):
        state = self.cache.observation()
        self.assertIsNone(state.motion)
        self.assertIsNone(state.estop)
        self.assertIsNone(state.motion_player_stopped)

    def test_valid_real_fields_form_observation(self):
        self.ready()
        state = self.cache.observation()
        self.assertTrue(state.motion)
        self.assertFalse(state.estop)
        self.assertTrue(state.external_writer_absent)
        self.assertEqual(state.observed_ns, self.now)

    def test_new_estop_does_not_refresh_old_mode(self):
        self.ready()
        original = self.now
        self.now += 200_000_001
        self.cache.update_estop(self.estop, received_ns=self.now)
        state = self.cache.observation()
        self.assertIsNone(state.motion)
        self.assertEqual(state.observed_ns, original)
        self.assertFalse(state.estop)

    def test_sparse_json_and_error_mode_are_unknown(self):
        self.cache.update_estop({"data": {"reason": "Reason_UNDEFINED"}}, received_ns=self.now)
        self.assertIsNone(self.cache.observation().estop)
        self.cache.update_mode({"header": {"code": "1"}, "info": self.mode["info"]}, received_ns=self.now)
        self.assertIsNone(self.cache.observation().motion)

    def test_triggered_alarm_or_switch_blocks(self):
        for fields in ({"software_emergency_stop": True}, {"left_sensor_alarm": True}):
            self.now += 1
            self.cache.update_estop({"data": {**self.estop["data"], **fields}}, received_ns=self.now)
            self.assertTrue(self.cache.observation().estop)

    def test_repeated_time_or_future_timestamp_rejected(self):
        self.ready()
        with self.assertRaisesRegex(ValueError, "not_advanced"):
            self.cache.update_mode(self.mode, received_ns=self.now)
        with self.assertRaisesRegex(ValueError, "invalid_control_state_time"):
            self.cache.update_estop(self.estop, received_ns=self.now+1)


class RosWriterTests(unittest.TestCase):
    def test_actual_message_shape_without_a_new_loop_or_thread(self):
        records, topic_names, destroyed = [], [], []
        class Message:
            def __init__(self):
                self.header = types.SimpleNamespace(stamp=None)
        publisher = types.SimpleNamespace(publish=records.append)
        stamp = object()
        node = types.SimpleNamespace(
            create_publisher=lambda kind, topic, depth: (topic_names.append((topic, depth)) or publisher),
            get_clock=lambda: types.SimpleNamespace(now=lambda: types.SimpleNamespace(to_msg=lambda: stamp)),
            destroy_publisher=destroyed.append)
        writer = RosJointReferenceWriter(node, Message)
        from agibot.A3.teleop_kinematics import JOINT_NAMES
        writer(JOINT_NAMES, (0.,)*14, (0.,)*14, (0.,)*14)
        self.assertEqual(topic_names, [("/motion/control/arm_joint_command", 1)])
        self.assertEqual(records[0].name, list(JOINT_NAMES))
        self.assertEqual(records[0].position, [0.]*14)
        self.assertIs(records[0].header.stamp, stamp)
        with self.assertRaises(ValueError):
            writer(JOINT_NAMES[:7], (0.,)*7, (0.,)*7, (0.,)*7)
        self.assertEqual(len(records), 1)
        writer.cut()
        self.assertEqual(destroyed, [publisher])
        with self.assertRaisesRegex(ValueError, "arm_output_cut"):
            writer(JOINT_NAMES, (0.,)*14, (0.,)*14, (0.,)*14)
        self.assertEqual(len(records), 1)
        writer.begin()
        writer(JOINT_NAMES, (0.,)*14, (0.,)*14, (0.,)*14)
        self.assertEqual(len(records), 2)
        writer.close()
        self.assertEqual(destroyed, [publisher, publisher])


if __name__ == "__main__":
    unittest.main()
