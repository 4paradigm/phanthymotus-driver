"""Real-output adapter tests use fake publisher/conditions, never ROS hardware."""
from dataclasses import replace
from pathlib import Path
import sys
import tempfile
import time
import unittest
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
from agibot.A3.teleop_output import ArmLease, ControlObservation, RobotReferenceBus, JointRepeatChannel
from agibot.A3.teleop_output import verify_motion_player_stopped
from agibot.A3.teleop_executor import ReferenceExecutor, ExecutionContext, OfflineTarget
from agibot.A3.teleop_session import IntentToken
from agibot.A3.teleop_kinematics import MODEL_SHA256


class PlayerProbeTests(unittest.TestCase):
    @patch("agibot.A3.teleop_output.socket.socket")
    def test_live_start_requires_the_drivers_mdu_and_explicit_refusal(self, socket):
        with patch.dict("os.environ", clear=True), self.assertRaisesRegex(ValueError, "invalid_mdu_host"):
            verify_motion_player_stopped()
        socket.assert_not_called()
        sock = socket.return_value
        with patch.dict("os.environ", A3_TELEOP_MDU_HOST="10.42.10.91"):
            sock.connect.side_effect = ConnectionRefusedError
            self.assertTrue(verify_motion_player_stopped())
            sock.connect.assert_called_once_with(("10.42.10.91", 56444))
            sock.connect.side_effect = TimeoutError
            with self.assertRaisesRegex(ValueError, "motion_player_status_unverifiable"):
                verify_motion_player_stopped()


class OutputTests(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.path = str(Path(temp.name)/"arm.lock")
        self.now = 10_000_000_000
        self.observation = ControlObservation("boot", self.now, True, False, True, True, "fixture")
        self.writes = []
        self.stopped = Mock(return_value={"confirmed": True, "test_only": True})
        self.bus = RobotReferenceBus(publish=lambda *args: self.writes.append(args),
            observe=lambda: self.observation, stop_strategy=self.stopped, clock_id="boot",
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

    def test_new_estop_prevents_next_write(self):
        self.emit()
        self.observation = replace(self.observation, estop=True)
        self.now += 10_000_000
        self.assertIsNone(self.executor.tick())
        self.assertEqual(len(self.writes), 1)
        self.stopped.assert_called_once_with()

    def test_unconfirmed_stop_retains_lease_and_blocks_other_writer(self):
        self.emit()
        self.bus.stop_strategy = lambda: {"confirmed": False}
        self.executor.stop()
        self.assertEqual(self.executor.reason, "arm_stop_unconfirmed")
        self.assertIsNone(self.executor.tick())
        other = ArmLease(self.path)
        with self.assertRaisesRegex(ValueError, "arm_output_busy"):
            other.acquire()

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

    def test_unleased_channel_takes_no_arm_lock_and_names_its_stop_failure(self):
        with tempfile.TemporaryDirectory() as root:
            lock = Path(root)/"arm.lock"
            for lock_path, kind in ((None, "joint"), (str(lock), "arm")):
                channel = JointRepeatChannel(lock_path, kind)
                channel.send(lambda: None, 0)
                self.assertEqual(lock.exists(), lock_path is not None)
                self.assertEqual(channel.thread_name, f"a3-{kind}-repeat")
                # A writer that outlives the join timeout is reported, not hidden.
                channel.thread = Mock(**{"is_alive.return_value": True})
                with self.assertRaisesRegex(RuntimeError, f"^{kind}_write_thread_stop_unconfirmed$"):
                    channel.stop()
                channel.thread = None
                channel.stop()
                with self.assertRaisesRegex(ValueError, f"^invalid_{kind}_repeat_request$"):
                    channel.send(lambda: None, -1)


if __name__ == "__main__":
    unittest.main()
