"""离线验证遥操和回放共用的原厂服务交接，不访问进程表、网络或机器人。"""

import sys
import tempfile
import unittest
from pathlib import Path
from threading import Event, Thread
from types import SimpleNamespace
from unittest.mock import Mock, patch


DRIVER_DIR = Path(__file__).resolve().parents[1]
for path in (DRIVER_DIR.parents[1], DRIVER_DIR):
    if str(path) not in sys.path:
        sys.path.insert(0, str(path))

from common.teleop_contract import COMMAND_TOPIC
from teleop_control import TeleopControlPlugin
from teleop_trajectory import Capture, TrajectoryStore


class FakePolicy:
    def __init__(self, events):
        self.events = events
        self.running = True
        self.pending = False
        self.error = None
        self.restored = Event()

    def status(self):
        return {"restore_pending": self.pending, "error": self.error}

    def acquire(self, *, cancelled=None):
        if self.running:
            self.events.append("pause")
            self.running, self.pending = False, True

    def release(self):
        if self.pending:
            if self.error:
                raise RuntimeError(self.error)
            self.events.append("restore")
            self.running, self.pending = True, False
            self.restored.set()


class TeleopHandoffTest(unittest.TestCase):
    def setUp(self):
        self.events = []
        self.policy = FakePolicy(self.events)
        self.core = Mock()
        self.live = self.motion("live")
        self.factory = Mock(return_value=self.live)
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.store = TrajectoryStore(directory.name, DRIVER_DIR / "resource" / "a3_ultra.urdf",
                                     {"left": (-1., 1.), "right": (-1., 1.)},
                                     max_gap_ns=30_000_000, max_step=0.0045)
        self.notified = Event()
        self.plugin = TeleopControlPlugin(
            self.core, SimpleNamespace, "a3_test", motion_factory=self.factory,
            trajectory_store=self.store, clock_id="local-boot", policy=self.policy,
            notify=lambda *args, **kwargs: self.notified.set(),
        )
        self.addCleanup(self.plugin.stop)

    def motion(self, name):
        motion = Mock()
        motion.status.return_value = {"active": False, "reason": "waiting_baseline_confirmation"}
        motion.take_recording.return_value = None
        motion.start.side_effect = lambda: self.events.append(name + ".start")
        motion.stop.side_effect = lambda **_: self.events.append(name + ".stop")
        return motion

    def dispatch(self, action, **args):
        return self.plugin.dispatch(action, args)

    def connect(self):
        return self.dispatch("start", input_topic=COMMAND_TOPIC)

    def capture(self):
        capture = Capture()
        capture.append(0, (0., 0.))
        capture.append(10_000_000, (0.001, 0.))
        return capture

    def recording(self):
        capture = self.capture()
        self.store.save(capture)
        return capture.filename

    def test_registration_queries_and_invalid_binding_leave_policy_alone(self):
        self.plugin.start()
        self.plugin.get_tool()
        for action in ("info", "config"):
            self.assertEqual(self.dispatch(action)["state"], "idle")
        self.assertEqual(self.dispatch("start", input_topic="/wrong")["state"], "error")
        self.dispatch("inspect", filename=self.recording())
        self.assertEqual(self.events, [])

    def test_live_stops_motion_before_restore_and_record_stop_keeps_session(self):
        for _ in range(2):
            self.assertEqual(self.connect()["state"], "ready")
        for reason in ("joint_excursion_exceeded", "teleop_workspace_exceeded"):
            self.live.status.return_value = {"active": True, "reason": "holding_last_command",
                                             "limit": {"reason": reason}}
            self.assertTrue(self.dispatch("info")["humanoid_policy"]["restore_pending"])
            self.assertFalse(self.policy.running)
        self.dispatch("record_stop")
        self.assertEqual(self.events, ["pause", "live.start"])
        for _ in range(2):
            self.assertEqual(self.dispatch("stop")["state"], "idle")
        self.assertEqual(self.events, ["pause", "live.start", "live.stop", "restore"])

    def test_previously_stopped_policy_is_left_stopped(self):
        self.policy.running = False
        self.connect()
        self.dispatch("stop")
        self.assertEqual(self.events, ["live.start", "live.stop"])
        self.assertFalse(self.policy.running)

    def test_start_failure_rolls_back_after_motion_cleanup(self):
        self.live.start.side_effect = RuntimeError("solver_unavailable")
        self.assertEqual(self.connect()["code"], "solver_unavailable")
        self.assertEqual(self.events, ["pause", "live.stop", "restore"])
        self.assertEqual(self.dispatch("info")["state"], "idle")

    def test_trial_preview_only_checks_trajectory_and_does_not_take_control(self):
        filename = self.recording()
        frames = self.store.load(filename)
        self.live.check_replay_pose.return_value = (0., 0.)
        self.assertEqual(self.plugin.preview_replay(filename, frames), (0., 0.))
        self.live.check_replay_pose.assert_called_once_with(frames)
        self.live.prepare_replay.assert_not_called()
        self.assertEqual(self.events, [])

    def test_failed_acquire_after_pause_rolls_back_without_starting(self):
        acquire = self.policy.acquire

        def failed_acquire(*, cancelled):
            acquire()
            raise RuntimeError("stop_reply_lost")

        self.policy.acquire = failed_acquire
        self.assertEqual(self.connect()["code"], "stop_reply_lost")
        self.live.start.assert_not_called()
        self.assertEqual(self.events, ["pause", "restore"])

    def test_missing_and_corrupt_recordings_never_pause_policy(self):
        filename = Capture().filename
        self.assertEqual(self.dispatch("play", filename=filename)["state"], "error")
        (self.store.directory / filename).write_text("{}")
        self.assertEqual(self.dispatch("play", filename=filename)["code"], "trajectory_checksum_mismatch")
        self.assertEqual(self.events, [])

    def test_replay_rejection_restores_only_if_no_live_session_remains(self):
        filename = self.recording()
        replay = self.motion("replay")
        replay.prepare_replay.side_effect = ValueError("replay_start_pose_mismatch")
        self.factory.return_value = replay
        self.assertEqual(self.dispatch("play", filename=filename)["code"], "replay_start_pose_mismatch")
        self.assertEqual(self.events, ["pause", "restore"])
        self.factory.return_value = self.live
        self.connect()
        self.factory.return_value = replay
        self.assertEqual(self.dispatch("play", filename=filename)["code"], "replay_start_pose_mismatch")
        self.assertEqual(self.events, ["pause", "restore", "pause", "live.start"])
        replay.start.assert_not_called()

    def run_replay(self, reason, expected):
        replay = self.motion("replay")
        self.factory.return_value = replay
        finished = Event()
        replay.wait_replay.side_effect = finished.wait
        replay.status.return_value = {"active": False, "reason": "replaying", "replay": {"active": True}}

        def finish(reason):
            replay.status.return_value = {"active": False, "reason": reason, "replay": {"active": False, "frame": 2}}
            finished.set()

        def stop(**kwargs):
            self.events.append("replay.stop")
            if not finished.is_set():
                finish(kwargs.get("reason", "stopped"))

        replay.stop.side_effect = stop
        result = self.dispatch("play", filename=self.recording())
        self.assertEqual(result["status"], "running")
        self.plugin.response_sent(result["action_id"])
        self.assertFalse(self.policy.running)
        self.assertNotIn("restore", self.events)
        if reason == "stopped":
            self.dispatch("stop")
        else:
            finish(reason)
        self.assertTrue(self.notified.wait(2))
        self.assertEqual(self.dispatch("action_status", action_id=result["action_id"])["status"], expected)
        self.assertTrue(self.policy.running)
        self.assertEqual(self.events.count("restore"), 1)

    def test_waiting_live_session_transfers_to_replay_without_restoring_between(self):
        self.connect()
        self.run_replay("replay_completed", "completed")
        self.assertEqual(self.events[:4], ["pause", "live.start", "live.stop", "replay.start"])

    def test_standalone_replay_restores_on_completion(self):
        self.run_replay("replay_completed", "completed")

    def test_standalone_replay_restores_on_failure(self):
        self.run_replay("emergency_stop_active", "error")

    def test_standalone_replay_restores_on_cancel(self):
        self.run_replay("stopped", "cancelled")

    def test_replay_waits_for_dds_to_remove_departed_publisher_but_not_other_errors(self):
        self.live.prepare_replay.side_effect = [
            ValueError("arm_command_channel_not_exclusive"), ValueError("emergency_stop_active"),
        ]
        with patch("teleop_control.time.sleep") as sleep:
            result = self.dispatch("play", filename=self.recording())
        self.assertEqual(result["code"], "emergency_stop_active")
        self.assertEqual(self.events, ["pause", "restore"])
        self.live.start.assert_not_called()
        sleep.assert_called_once()

    def test_replay_restore_failure_reports_error_and_can_retry(self):
        self.live.status.return_value = {"active": False, "reason": "replay_completed",
                                         "replay": {"active": False, "frame": 2}}
        self.live.wait_replay.return_value = True
        self.policy.error = "policy_restore_failed"
        try:
            with self.assertLogs("teleop_control", level="ERROR"):
                result = self.dispatch("play", filename=self.recording())
                self.plugin.response_sent(result["action_id"])
                self.assertTrue(self.notified.wait(2))
            terminal = self.dispatch("action_status", action_id=result["action_id"])
            self.assertEqual(terminal["status"], "error")
            self.assertEqual(terminal["result"]["restore_error"], self.policy.error)
        finally:
            self.policy.error = None
        self.assertEqual(self.dispatch("stop")["state"], "idle")
        self.assertTrue(self.policy.running)

    def test_late_cancel_completion_cannot_restore_over_a_new_live_session(self):
        replay = self.motion("replay")
        replay.status.return_value = {"active": False, "reason": "stopped", "replay": {"active": False, "frame": 0}}
        self.factory.side_effect = [replay, self.live]
        resume_completion = Event()
        replay.wait_replay.side_effect = resume_completion.wait
        result = self.dispatch("play", filename=self.recording())
        self.plugin.response_sent(result["action_id"])
        try:
            self.assertEqual(self.dispatch("stop")["state"], "idle")
            self.assertTrue(self.policy.running)
            self.assertEqual(self.connect()["state"], "ready")
        finally:
            resume_completion.set()
        self.assertTrue(self.notified.wait(2))
        self.assertFalse(self.policy.running)
        self.assertEqual(self.events.count("restore"), 1)

    def test_stop_before_pause_request_never_switches_the_service(self):
        from teleop_policy import HumanoidPolicy

        checking, proceed = Event(), Event()

        def probe():
            checking.set()
            if not proceed.wait(3):
                raise RuntimeError("test_probe_timeout")
            return True

        request = Mock()
        self.plugin._policy = HumanoidPolicy(probe=probe, request=request, sleep=Mock())
        result = {}
        opening = Thread(target=lambda: result.update(self.connect()), daemon=True)
        opening.start()
        try:
            self.assertTrue(checking.wait(1))
            self.assertEqual(self.dispatch("stop")["state"], "idle")
        finally:
            proceed.set()
            opening.join(2)
        self.assertFalse(opening.is_alive())
        self.assertEqual(result["code"], "motion_changed_during_load")
        self.assertFalse(self.dispatch("info")["humanoid_policy"]["restore_pending"])
        request.assert_not_called()
        self.live.start.assert_not_called()

    def test_stop_during_acquire_cancels_late_replay_and_restores(self):
        pausing, proceed = Event(), Event()
        acquire = self.policy.acquire

        def slow_acquire(*, cancelled):
            pausing.set()
            if not proceed.wait(3):
                raise RuntimeError("test_acquire_timeout")
            acquire()

        self.policy.acquire = slow_acquire
        filename = self.recording()
        result = {}
        worker = Thread(target=lambda: result.update(self.dispatch("play", filename=filename)), daemon=True)
        worker.start()
        try:
            self.assertTrue(pausing.wait(1))
            self.assertEqual(self.dispatch("stop")["state"], "idle")
        finally:
            proceed.set()
            worker.join(2)
        self.assertFalse(worker.is_alive())
        self.assertEqual(result["state"], "error")
        self.live.start.assert_not_called()
        self.assertEqual(self.events, ["pause", "restore"])

    def test_driver_shutdown_waits_for_inflight_pause_to_be_undone(self):
        pausing, proceed, cancelled = Event(), Event(), Event()
        acquire = self.policy.acquire

        def slow_acquire(*, cancelled):
            pausing.set()
            if not proceed.wait(3):
                raise RuntimeError("test_acquire_timeout")
            acquire()

        self.policy.acquire = slow_acquire
        opening = Thread(target=self.connect, daemon=True)
        opening.start()
        self.assertTrue(pausing.wait(1))
        stopping = Thread(target=self.plugin.stop, daemon=True)
        try:
            with patch.object(self.plugin, "_shutdown_locked", side_effect=cancelled.set):
                stopping.start()
                self.assertTrue(cancelled.wait(1))
                self.assertTrue(stopping.is_alive())
        finally:
            proceed.set()
            opening.join(2)
            stopping.join(2)
        self.assertFalse(stopping.is_alive())
        self.assertFalse(opening.is_alive())
        self.assertEqual(self.events, ["pause", "restore"])

    def test_failed_restore_is_visible_and_stop_retries_without_restarting_motion(self):
        self.connect()
        capture = self.capture()
        self.live.take_recording.return_value = capture
        self.policy.error = "policy_restore_failed"
        try:
            with self.assertLogs("teleop_control", level="ERROR"):
                result = self.dispatch("stop")
            self.assertEqual((result["state"], result["code"]), ("error", "policy_restore_failed"))
            self.assertEqual(self.dispatch("info")["humanoid_policy"],
                             {"restore_pending": True, "error": "policy_restore_failed"})
            self.assertEqual(self.store.load(capture.filename), capture.frames)
        finally:
            self.policy.error = None
        self.assertEqual(self.dispatch("stop")["state"], "idle")
        self.assertEqual(self.dispatch("info")["humanoid_policy"], {"restore_pending": False, "error": None})
        self.assertEqual(self.events, ["pause", "live.start", "live.stop", "restore"])

    def assert_status_failure_restores(self):
        # 直接建立会话，确保第一次读取状态的是状态线程。
        with self.assertLogs("teleop_control", level="ERROR"):
            self.plugin._start_session(COMMAND_TOPIC)
            self.assertTrue(self.policy.restored.wait(2))
        self.assertEqual(self.events, ["pause", "live.start", "live.stop", "restore"])

    def test_status_publish_failure_stops_before_restoring(self):
        self.core.create_publisher.return_value.publish.side_effect = [RuntimeError("dds_error"), None]
        self.assert_status_failure_restores()

    def test_first_status_read_failure_stops_before_restoring(self):
        self.live.status.side_effect = RuntimeError("snapshot_failed")
        self.assert_status_failure_restores()


if __name__ == "__main__":
    unittest.main()
