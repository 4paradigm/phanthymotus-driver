"""Exercise production bundle dispatch, vendor routing and MC callbacks without DDS."""
import sys
import time
import unittest
from copy import deepcopy
from pathlib import Path
from threading import Lock
from types import SimpleNamespace as NS
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
from action_recording import ActionRecordingCard
from common.vendor_runtime import DriverBundle
from replay_controller import ReplayController
from arm_gesture import ArmGestureCard
from upper_replay import JOINT_VELOCITIES, UPPER, attach_replay
from vendor_link import LinkSession
from teleop_vendor_link import TeleopLinkSession, _teleop_session

# SDK custom-upper example stand pose, radians (2 waist + 8 arm joints).
STAND = (-.01982, -.000216, .01723, .22511, -.00353, 1.01867, .01716, -.22262, .00420, 1.01853)


def stamp(t):
    return NS(sec=t // 10**9, nanosec=t % 10**9)


class TeleopReplayIntegrationTest(unittest.TestCase):
    def test_shared_publisher_and_output_guard(self):
        node = Mock()
        node.count_publishers.return_value = 1
        motion = Mock(node=node, state={"busy": False})
        motion.standing_mode.return_value = NS(action_desc="BIPED_CUSTOM_UPPER")
        msgs = NS(JointCommand=NS, McCustomJointCommand=lambda: NS(header=NS(sequence=0, stamp=stamp(0))))
        qos = NS(QoSProfile=NS, ReliabilityPolicy=NS(BEST_EFFORT=1), qos_profile_sensor_data=object())
        with patch.dict(sys.modules, {"aimdk_msgs.msg": msgs, "rclpy.qos": qos,
                                      "sensor_msgs.msg": NS(JointState=NS)}):
            session = _teleop_session(Mock(), Mock(), motion, None, acquire_cancel=Mock())
            writer = node.create_publisher.return_value
            writer.get_subscription_count.return_value = 1
            self.assertIs(session.upper_publisher, writer)
            for enabled in (False, True):
                replay = attach_replay(node, motion, enabled, storage_dir=None,
                                       shared_publisher=session.upper_publisher)
                self.assertEqual(replay.output_enabled, enabled)
                if not enabled:
                    with self.assertRaisesRegex(ValueError, "upper_replay_disabled"):
                        replay.check()
                    continue
                replay.check()
                node.get_clock.return_value.now.return_value.to_msg.return_value = stamp(1)
                replay.publish(STAND)
                writer.publish.assert_called_once()
                node.count_publishers.return_value = 2
                with self.assertRaisesRegex(ValueError, "exclusive_publisher_required"):
                    replay.check()
            node.create_publisher.assert_called_once()

    def test_teleop_and_replay_exclusion_in_both_directions(self):
        replies = []
        backend = Mock(active=False, cleanup_pending=False)
        session = TeleopLinkSession(Mock(), replies.append, teleop=backend)
        session.replay = Mock(playing=True, capture=None)
        def call(kind, action):
            session.handle(kind, "id", (action, {}), time.monotonic() + 1)
            return replies.pop()[2]

        for playing, capture in ((True, None), (False, [])):
            session.replay.playing, session.replay.capture = playing, capture
            self.assertFalse(call("teleop", "availability")["available"])
            self.assertFalse(call("teleop", "acquire")["ok"])
            self.assertFalse(call("teleop", "command")["ok"])
        backend.acquire.assert_not_called()
        backend.command.assert_not_called()
        session.replay.capture = None
        self.assertTrue(call("teleop", "availability")["available"])
        backend.active = True
        for op in ("capture", "play"):
            self.assertFalse(call("replay", op)["accepted"])
        self.assertFalse(call("replay_mode", "custom_upper")["accepted"])
        session.replay.handle.assert_not_called()
        session.replay.handle.return_value = {"state": "idle"}
        self.assertEqual(call("replay", "info")["state"], "idle")
        self.assertEqual(call("replay", "list_clips")["state"], "idle")
        backend.release.assert_not_called()


class ReplayBridgeTest(unittest.TestCase):
    def setUp(self):
        self.now = 10**9
        self.sent = []
        self.node = Mock()
        self.node.count_publishers.return_value = 1
        clock = self.node.get_clock.return_value
        clock.now.side_effect = lambda: NS(nanoseconds=self.now, to_msg=lambda: stamp(self.now))
        self.pub = self.node.create_publisher.return_value
        self.pub.get_subscription_count.return_value = 1
        self.pub.publish.side_effect = lambda msg: self.sent.append(deepcopy(msg))
        self.motion = Mock(state={"busy": False})
        self.motion.standing_mode.return_value = NS(action_desc="BIPED_CUSTOM_UPPER")
        msgs = NS(JointCommand=NS,
                  McCustomJointCommand=lambda: NS(header=NS(sequence=0, stamp=stamp(0))))
        qos = NS(QoSProfile=NS, ReliabilityPolicy=NS(BEST_EFFORT=1), qos_profile_sensor_data=object())
        with patch.dict(sys.modules, {"aimdk_msgs.msg": msgs, "rclpy.qos": qos,
                                      "sensor_msgs.msg": NS(JointState=NS)}):
            replay = attach_replay(self.node, self.motion, True)
        self.assertEqual(self.node.create_subscription.call_args.args[:2], (NS, "/upper_body_joint_states"))
        replay.clock = lambda: self.now
        timer = patch("upper_replay.time", NS(monotonic_ns=replay.clock))
        timer.start()
        self.addCleanup(timer.stop)
        self.receive = self.node.create_subscription.call_args.args[2]
        period, self.tick = self.node.create_timer.call_args.args
        self.assertEqual(period, .01)
        self.assertEqual(self.node.create_publisher.call_args.args[1], "/aima/mc/custom/joint/command")
        replies = []
        link_lock = Lock()
        session = LinkSession(Mock(), replies.append, self.motion)
        session.replay = replay

        def request(kind, payload, timeout):
            with link_lock:
                session.handle(kind, "id", payload, time.monotonic() + timeout)
                return replies.pop()[2]

        link = NS(replay_names=(), request=request, reserve_teaching=Mock(return_value=True), release_teaching=Mock())
        robot = Mock()
        robot.start_recording.return_value = {"accepted": True, "code": 0, "status": 1, "_baseline": frozenset()}
        robot.abort_capture.return_value = {"accepted": True, "code": 0, "status": 1}
        self.teaching = ActionRecordingCard(0, motion_link=link, robot=robot, replay=ReplayController(link))
        self.teaching._capture_poll = 0.05
        self.bundle = DriverBundle([self.teaching, ArmGestureCard(self.teaching, link)])
        self.addCleanup(self.bundle.stop_all)
        self.feed(STAND)
        self.call("capture")
        robot.start_recording.assert_called_once()
        for i in range(101):
            self.now += 20_000_000
            pose = list(STAND)
            pose[3] += min(i, 100 - i) * .004
            self.feed(pose)
        self.assertEqual(self.call("info")["captured_frames"], 101)
        self.assertEqual(self.call("finish")["duration_s"], 2.)
        robot.abort_capture.assert_called_once()
        self.assertEqual(self.call("play", confirm=True)["state"], "playing")

    def call(self, action, **args):
        if action == "capture":
            args.setdefault("confirm", True)
        mapped = {"capture": "start_replay", "finish": "finish_and_save_replay",
                  "play": "play_replay", "stop": "stop_replay"}.get(action, action)
        result = self.bundle.dispatch("action_recording", dict(action=mapped, **args))
        return result["replay"] if action == "info" and "replay" in result else result

    def feed(self, pose, source_ns=None):
        self.receive(NS(header=NS(stamp=stamp(self.now if source_ns is None else source_ns)),
                        name=UPPER[::-1], position=pose[::-1]))

    def test_invalid_upper_arrays_abort_before_output(self):
        for names, positions in ((UPPER, STAND[:-1]), (UPPER[:-1], STAND[:-1]),
                                 (UPPER + [UPPER[0]], STAND + (0.,))):
            with self.subTest(names=names, size=len(positions)):
                self.now += 20_000_000
                self.receive(NS(header=NS(stamp=stamp(self.now)), name=names, position=positions))
                self.tick()
                self.assertEqual(self.call("info")["error"], "invalid_joint_feedback")
                self.assertFalse(self.sent)
                self.now += 20_000_000
                self.feed(STAND)
                self.assertEqual(self.call("play", confirm=True)["state"], "playing")

    def step(self, count):
        for _ in range(count):
            self.now += 10_000_000
            self.feed([j.position for j in self.sent[-1].joints] if self.sent else STAND)
            self.tick()

    def test_canvas_status_reports_failure_without_restarting_playback(self):
        schema = self.bundle.get_all_tools()[0]["inputSchema"]
        self.assertIn("status", schema["properties"]["action"]["enum"])
        self.assertEqual(self.call("status")["state"], "playing")
        self.now += 10_000_000
        self.feed(STAND[:-1] + (0.,))
        self.tick()
        result = self.call("status")
        self.assertEqual(result["error"], "tracking_error")
        self.assertEqual(result["tracking_joint"], UPPER[-1])
        self.assertEqual(result["phase"], "trajectory")
        self.assertFalse(self.sent)

    def test_command_sequence_and_interrupt(self):
        self.assertTrue(self.call("info")["output_enabled"])
        self.step(125)
        self.assertEqual(len(self.sent), 125)
        self.assertEqual([m.header.sequence for m in self.sent], list(range(1, 126)))
        self.assertAlmostEqual(self.sent[-1].joints[3].position, STAND[3] + .15)
        for m in self.sent:
            self.assertEqual([j.name for j in m.joints], UPPER)
            self.assertEqual(tuple(j.position for j in m.joints[:2]), STAND[:2])
        self.assertEqual(self.call("status")["state"], "playing")
        hook = self.bundle.get_all_tools()[0]["inputSchema"]["x-hooks"]["on_interrupt_all"]
        reply = self.bundle.dispatch("action_recording", hook)
        self.assertEqual((reply["state"], reply["replay_state"]), ("idle", "stopped"))
        self.assertFalse(reply["execution_confirmed"])
        self.step(10)
        self.assertEqual(len(self.sent), 125)

    def test_disabled_output_allows_validation_but_never_promises_playback(self):
        node = Mock()
        with patch.dict(sys.modules, {"sensor_msgs.msg": NS(JointState=NS),
                                      "rclpy.qos": NS(QoSProfile=object, ReliabilityPolicy=object,
                                                      qos_profile_sensor_data=object())}):
            replay = attach_replay(node, self.motion, False)
        replay.clock = lambda: self.now
        replay.observe(self.now, STAND)
        self.assertFalse(replay.handle("capture", {})["output_enabled"])
        for _ in range(51):
            self.now += 20_000_000
            replay.observe(self.now, STAND)
        result = replay.handle("finish", {})
        self.assertEqual(result["state"], "ready")
        self.assertFalse(result["output_enabled"])
        self.assertIn("未启用", replay.handle("info", {})["message"])
        self.assertEqual(replay.handle("play", {"confirm": True})["error"], "upper_replay_disabled")
        node.create_publisher.assert_not_called()

    def test_lost_subscriber(self):
        self.step(1)
        self.pub.get_subscription_count.return_value = 0
        self.step(2)
        self.assertEqual(self.call("info")["error"], "no_mc_subscriber")
        self.assertEqual(len(self.sent), 1)

    def test_duplicate_source_stamp(self):
        self.step(1)
        self.feed(STAND)
        self.step(2)
        self.assertEqual(self.call("info")["error"], "invalid_joint_feedback")
        self.assertEqual(len(self.sent), 1)

    def test_other_controller(self):
        self.node.count_publishers.return_value = 2
        self.step(2)
        self.assertFalse(self.sent)
        self.assertEqual(self.call("info")["error"], "exclusive_publisher_required")

    def test_future_sample(self):
        # An unambiguously corrupt/stepped-forward header is ignored without
        # replacing the live sample, advancing the watermark or aborting play.
        self.now += 10_000_000
        self.feed(STAND, source_ns=self.now + 70_000_000_000)
        self.step(2)
        self.assertEqual(len(self.sent), 2)
        self.assertNotIn("error", self.call("info"))
        self.assertEqual(self.call("info")["state"], "playing")

    def test_capture_skips_only_isolated_rejects_without_refreshing_feedback(self):
        self.call("stop")
        self.call("capture")
        self.now += 20_000_000
        self.feed(STAND)
        self.feed(STAND)
        self.now += 20_000_000
        self.feed(STAND)
        info = self.call("info")
        self.assertEqual(info["captured_frames"], 2)
        self.assertEqual(info["diagnostics"]["rejected_capture_samples"], 1)
        self.feed(STAND)
        self.feed(STAND)
        self.assertEqual(self.call("info")["error"], "invalid_joint_feedback")

    def test_capture_rejected_stamp_never_refreshes_watchdog(self):
        self.call("stop")
        self.call("capture")
        self.now += 20_000_000
        self.feed(STAND)
        self.now += 190_000_000
        self.feed(STAND, source_ns=self.now - 190_000_000)
        self.now += 11_000_000
        self.tick()
        self.assertEqual(self.call("info")["error"], "stale_joint_feedback")

    def test_capture_resets_source_order_after_clock_steps_backwards(self):
        self.assertEqual(self.call("stop")["state"], "idle")
        self.now += 10_000_000
        self.assertEqual(self.call("capture")["state"], "capturing")
        earlier = self.now - 30_000_000_000
        self.feed(STAND, source_ns=earlier)
        self.now += 20_000_000
        self.feed(STAND, source_ns=earlier + 20_000_000)
        info = self.call("info")
        self.assertEqual(info["state"], "capturing")
        self.assertEqual(info["captured_frames"], 2)
        self.assertNotIn("error", info)

    def test_play_resets_source_order_after_clock_steps_backwards(self):
        # This sample is within the allowed lead while idle and advances the
        # watermark. The next play must start a new ordering epoch even though
        # the following, rolled-back source stamps are below the old mark.
        self.assertEqual(self.call("stop")["state"], "idle")
        self.now += 10_000_000
        self.feed(STAND, source_ns=self.now + 48_000_000)
        reply = self.call("play", confirm=True)
        self.assertEqual(reply["state"], "playing")
        self.step(1)
        self.assertEqual(len(self.sent), 1)
        self.assertNotIn("error", self.call("info"))

    def test_source_clock_offset_does_not_make_locally_fresh_feedback_stale(self):
        # The robot header is still monotonic for ordering, but is one second
        # ahead of local receipt. Freshness and replay timing must use local time;
        # the old local-minus-source age check rejected this sequence as stale.
        self.now += 10_000_000
        self.feed(STAND, source_ns=self.now + 1_000_000_000)
        self.tick()
        self.assertEqual(len(self.sent), 1)
        self.assertNotIn("error", self.call("info"))

    def test_mode_change(self):
        self.motion.standing_mode.return_value.action_desc = "BIPED_WALK_RUN"
        self.step(2)
        self.assertEqual(self.call("info")["error"], "custom_upper_required")
        self.assertFalse(self.sent)

    def test_published_commands_carry_bounded_velocity_feedforward_and_zero_at_end(self):
        self.step(300)
        self.assertEqual(self.call("info")["state"], "commands_sent")
        self.assertTrue(any(m.joints[3].velocity > 0. for m in self.sent))
        for msg in self.sent:
            for idx, joint in enumerate(msg.joints):
                self.assertLessEqual(abs(joint.velocity), JOINT_VELOCITIES[idx] + 1e-12)
        self.assertTrue(all(j.velocity == 0. for j in self.sent[-1].joints))
