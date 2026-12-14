"""离线覆盖 A3 控制时序与实际 URDF 求解。"""

import importlib.util
import math
import sys
import threading
import time
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch


DRIVER_DIR = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(DRIVER_DIR))
sys.path.insert(0, str(DRIVER_DIR.parents[1]))

from teleop_motion import ArmFollower, MAX_JOINT_RATE  # noqa: E402
from teleop_trajectory import TargetLimit  # noqa: E402


NAMES = {side: tuple(f"{side}_{index}" for index in range(7)) for side in ("left", "right")}
IDENTITY = [0., 0., 0., 1.]


class Robot:
    def __init__(self):
        self.messages = []
        self.failure = None
        self.guard = None
        self.feedback = {side: (0.,) * 7 for side in NAMES}
        self.claimed = False

    def claim_teleop_arms(self):
        if self.claimed:
            raise RuntimeError("already_owned")
        self.claimed = True

    def release_teleop_arms(self):
        self.claimed = False

    def teleop_guard(self, *, diagnostics):
        if self.guard == "arm_command_channel_not_exclusive":
            diagnostics["arm_command_publishers"] = ["/a3_driver", "/aimrt_humanoid_policy_node"]
        return self.guard

    def teleop_joint_feedback(self):
        return self.feedback

    def publish_teleop_arms(self, positions, *, before_publish=None):
        if self.failure:
            raise ValueError(self.failure)
        if before_publish is not None:
            before_publish()
        self.messages.append(positions)


class Chain:
    def __init__(self):
        self.on_inverse = None

    def forward(self, joints):
        return joints

    def checked_angles(self, joints):
        return joints

    def inverse(self, target, seed, origin=None):
        if self.on_inverse is not None:
            self.on_inverse()
        return target


class ArmFollowerTest(unittest.TestCase):
    def setUp(self):
        self.now = 1_000_000_000
        self.sequence = 0
        self.robot = Robot()
        self.chains = {side: Chain() for side in NAMES}
        model = SimpleNamespace(
            chains=self.chains, alignment=lambda orientation: None,
            target=lambda origin, delta, alignment: (origin[0] + delta.position[0], *origin[1:]),
        )
        self.follower = ArmFollower(model, NAMES, self.robot, clock=lambda: self.now)
        self.follower.update_guard()

    def frame(self, left, right, *, offset=0., right_offset=0., epoch=1, tracked=True, confirm=False,
              finish=False, period_ns=10_000_000, solve=True, missing_button=None, delivery_ns=0,
              source_ns=None, tick=True, held_button=None):
        self.now += period_ns
        self.sequence += 1
        frame = {
            "connection_epoch": epoch, "space_epoch": 1, "sequence": self.sequence,
            "received_monotonic_ns": self.now - delivery_ns,
            "source_monotonic_ns": self.now - delivery_ns if source_ns is None else source_ns,
            "head_reference": {"tracked": True, "orientation_xyzw": IDENTITY},
            "left": {"tracked": tracked, "grip": left, "position": [offset, 0., 0.],
                     "orientation_xyzw": IDENTITY},
            "right": {"tracked": True, "grip": right, "position": [right_offset, 0., 0.],
                      "orientation_xyzw": IDENTITY},
        }
        for side, ok, end in (("left", "x", "y"), ("right", "a", "b")):
            frame[side]["controls"] = {"buttons": {
                ok: {"available": True, "pressed": confirm or ok == held_button},
                end: {"available": True, "pressed": finish},
            }}
            if ok == missing_button:
                frame[side]["controls"]["buttons"][ok] = {"available": False}
        self.follower.observe(frame)
        if solve:
            self.follower._solve_latest()
        if tick:
            self.follower.tick()

    def engage(self, *, epoch=1):
        for _ in range(11):
            self.follower.update_guard()
            self.frame(0., 0., epoch=epoch, confirm=True, period_ns=100_000_000)
        self.follower.update_guard()
        self.frame(0., 0., epoch=epoch)
        self.frame(1., 1., epoch=epoch)

    def test_follow_starts_at_measured_joints_and_limits_each_step(self):
        self.frame(1., 1.)
        self.assertEqual(self.robot.messages, [])
        self.assertFalse(self.robot.claimed)
        self.engage()
        self.assertTrue(self.robot.claimed)
        first, = self.robot.messages
        self.assertEqual(list(first), [*NAMES["left"], *NAMES["right"]])
        self.assertTrue(all(value == 0. for value in first.values()))
        self.frame(1., 1., offset=0.1)
        moved = self.robot.messages[-1]
        self.assertLessEqual(moved["left_0"], MAX_JOINT_RATE * 0.01)
        self.assertGreater(moved["left_0"], 0.)
        self.assertEqual(moved["right_0"], 0.)

    def test_release_or_reconnect_requires_both_grips_to_be_released(self):
        self.engage()
        self.frame(0., 1.)
        self.assertFalse(self.robot.claimed)
        self.frame(1., 1.)
        self.frame(1., 1., epoch=2)
        self.assertEqual(len(self.robot.messages), 1)
        self.frame(0., 0., epoch=2)
        self.frame(1., 1., epoch=2)
        self.assertEqual(len(self.robot.messages), 1)
        self.engage(epoch=2)
        self.assertEqual(len(self.robot.messages), 2)
        self.frame(1., 1., epoch=2, tracked=False)
        self.assertEqual(len(self.robot.messages), 2)

    def test_one_arm_limit_freezes_both_arms_and_keeps_recording_until_recovery(self):
        for reason, side in (("teleop_workspace_exceeded", "right"), ("joint_excursion_exceeded", "left")):
            with self.subTest(reason=reason):
                self.setUp()
                self.follower.record_start()
                self.engage()
                self.frame(1., 1., offset=.1, right_offset=-.1)
                held = self.robot.messages[-1]
                self.assertGreater(held["left_0"], 0.)
                self.assertLess(held["right_0"], 0.)
                # 当前反馈、上一条指令和仍在追踪的目标三者均不同。
                origin = self.robot.feedback
                self.robot.feedback = {arm: (.02,) * 7 for arm in NAMES}
                target = self.follower._model.target

                def workspace(start, delta, alignment):
                    if delta.position[0] < -.24:
                        raise TargetLimit("teleop_workspace_exceeded", translation_m=.13, rotation_rad=0.,
                                          max_translation_m=.12, max_rotation_rad=.35)
                    return target(start, delta, alignment)

                def solve(revision, sequence, targets, feedback, origin=None):
                    if targets["left"][0] > .4:
                        raise TargetLimit("joint_excursion_exceeded", side="left", joint_index=0,
                                          excursion_rad=.41, max_excursion_rad=.4)
                    return targets

                self.follower._model.target = workspace
                solver = self.follower._solver = Mock()
                solver.solve.side_effect = solve
                for _ in range(35):
                    self.follower.update_guard()
                    self.frame(1., 1., offset=.41 if side == "left" else .1,
                               right_offset=-.26 if side == "right" else -.1)
                self.assertEqual(self.robot.messages[2:], [held] * 35)
                status = self.follower.status()
                self.assertTrue(self.robot.claimed)
                self.assertEqual(status["reason"], "holding_last_command")
                self.assertTrue(status["recording"]["active"])
                limit = status["limit"]
                self.assertEqual((limit["reason"], limit["side"], limit["sequence"]), (reason, side, self.sequence))
                if side == "left":
                    self.assertEqual(limit["joint"], "left_0")
                    self.assertAlmostEqual(limit["excursion_rad"], .41)
                else:
                    self.assertIsNone(limit.get("joint"))
                    self.assertAlmostEqual(limit["translation_m"], .13)
                    solver.solve.assert_not_called()
                solver.restart.assert_not_called()
                self.frame(1., 1., offset=-.1, right_offset=.1)
                self.assertEqual(solver.solve.call_args.kwargs["origin"], origin)
                status = self.follower.status()
                self.assertEqual(status["reason"], "following")
                self.assertIsNone(status["limit"])
                self.assertEqual(status["last_limit"], limit)
                self.assertLess(self.robot.messages[-1]["left_0"], held["left_0"])
                self.assertGreater(self.robot.messages[-1]["right_0"], held["right_0"])
                frames = self.follower.take_recording().frames
                self.assertEqual([q for _, q in frames], [tuple(m.values()) for m in self.robot.messages])

    def test_post_ik_limit_does_not_mask_faults_or_input_timeout(self):
        for reason in ("arm_feedback_deviation", "arm_command_channel_not_exclusive",
                       "arm_ik_unreachable", "input_timeout"):
            with self.subTest(reason=reason):
                self.setUp()
                self.engage()
                # 模拟逆解返回了超出接通原点的关节角，检查发令前的独立防线。
                self.frame(1., 1., offset=.41)
                self.assertEqual(self.follower.status()["limit"]["joint"], "left_0")
                count = len(self.robot.messages)
                if reason == "arm_feedback_deviation":
                    self.robot.feedback = {**self.robot.feedback, "right": (.2,) * 7}
                elif reason == "arm_command_channel_not_exclusive":
                    self.robot.guard = reason
                elif reason == "arm_ik_unreachable":
                    self.chains["left"].inverse = Mock(side_effect=ValueError(reason))
                    self.frame(1., 1., offset=.1, tick=False)
                else:
                    self.now += 300_000_001
                self.follower.update_guard()
                self.follower.tick()
                self.assertEqual(self.follower.status()["reason"], reason)
                self.assertFalse(self.robot.claimed)
                self.assertEqual(len(self.robot.messages), count)

    def test_limit_hold_expires_from_frame_receipt_even_with_new_unsolved_input(self):
        self.engage()
        # 此帧耗时 10 ms 才判定越界，保持的 300 ms 有效期仍从收包开始。
        def delayed():
            self.now += 10_000_000

        self.chains["left"].on_inverse = delayed
        self.frame(1., 1., offset=.41)
        for _ in range(28):
            self.follower.update_guard()
            self.frame(1., 1., offset=.1, solve=False)
        self.assertEqual(self.follower.status()["reason"], "holding_last_command")
        self.assertEqual(self.robot.messages, [self.robot.messages[0]] * 30)
        self.frame(1., 1., offset=.1, solve=False)
        self.assertEqual(self.follower.status()["reason"], "solved_input_expired")
        self.assertFalse(self.robot.claimed)
        self.assertEqual(len(self.robot.messages), 30)

    def test_short_output_gap_keeps_grip_and_recording_and_waits_for_post_gap_input(self):
        for gap in (30, 37, 39, 41, 48.886, 97, 166, 240):
            with self.subTest(gap_ms=gap):
                self.setUp()
                self.follower.record_start()
                self.engage()
                self.frame(1., 1., offset=.1)
                last = self.robot.messages[-1]
                self.follower.update_guard()
                self.frame(1., 1., offset=-.1, period_ns=round(gap * 1e6))
                self.assertEqual(self.follower.status()["reason"], "holding_last_command")
                self.assertEqual(self.robot.messages[-1], last)
                self.assertEqual(self.follower.status()["last_deadline_miss"]["command_gap_ms"], gap)
                self.follower.update_guard()
                # 持续握紧。迟到的旧目标不可用，保持后新收到的目标才可推进。
                self.frame(1., 1., offset=-.1, delivery_ns=10_000_000)
                self.assertEqual(self.robot.messages[-1], last)
                self.frame(1., 1., offset=.1)
                self.assertTrue(self.robot.claimed)
                self.assertEqual(self.follower.status()["reason"], "following")
                self.assertGreater(self.robot.messages[-1]["left_0"], last["left_0"])
                self.assertLessEqual(self.robot.messages[-1]["left_0"] - last["left_0"], MAX_JOINT_RATE * .01)
                self.assertTrue(self.follower.status()["recording"]["active"])
                self.assertEqual(len(self.follower.take_recording().frames), len(self.robot.messages))

    def test_live_output_gap_only_stops_above_300ms_even_with_fresh_input(self):
        for extra in (0, 1):
            with self.subTest(extra_ns=extra):
                self.setUp()
                self.engage()
                # 输入和求解正常，只有发令线程被调度延迟。
                for _ in range(29):
                    self.follower.update_guard()
                    self.frame(1., 1., offset=.1, tick=False)
                self.now += 10_000_000 + extra
                self.follower.tick()
                self.assertEqual(self.robot.claimed, extra == 0)
                if extra:
                    self.assertEqual(self.follower.status()["reason"], "command_deadline_missed")
                    self.assertEqual(len(self.robot.messages), 1)
                else:
                    self.assertEqual(len(self.robot.messages), 2)
                    self.assertEqual(self.robot.messages[-1], self.robot.messages[0])
                    self.frame(1., 1., offset=.1)
                    self.assertGreater(self.robot.messages[-1]["left_0"], 0.)

    def test_output_gap_drops_in_flight_ik_even_after_new_input(self):
        self.engage()
        def stalled():
            self.now += 25_000_000
            self.follower.tick()
            self.frame(1., 1., offset=-.1, solve=False, tick=False)

        self.chains["left"].on_inverse = stalled
        self.frame(1., 1., offset=.1)
        self.assertTrue(self.robot.claimed)
        self.assertTrue(all(row["left_0"] == 0. for row in self.robot.messages))
        self.chains["left"].on_inverse = None
        self.frame(1., 1., offset=-.1)
        self.assertLess(self.robot.messages[-1]["left_0"], 0.)

    def test_release_and_interlock_during_short_gap_still_stop_immediately(self):
        self.engage()
        self.frame(0., 1., period_ns=37_000_000)
        self.assertFalse(self.robot.claimed)
        self.assertEqual(len(self.robot.messages), 1)
        self.frame(0., 0.)
        self.frame(1., 1.)
        self.robot.failure = "emergency_stop_active"
        self.frame(1., 1., period_ns=37_000_000)
        self.assertFalse(self.robot.claimed)
        self.assertEqual(self.follower.status()["reason"], "emergency_stop_active")
        self.assertEqual(len(self.robot.messages), 2)

    def test_output_loop_does_not_add_a_period_after_a_slow_publish(self):
        self.engage()
        self.now += 10_000_000
        publish_times, waits = [], []
        publish = self.robot.publish_teleop_arms

        def delayed_publish(positions, *, before_publish=None):
            publish_times.append(self.now)
            publish(positions, before_publish=before_publish)
            if len(publish_times) == 1:
                self.now += 12_000_000

        def sleep(delay):
            waits.append(delay)
            self.now += round(delay * 1e9)
            if len(waits) == 2:
                self.follower._stop.set()

        with patch.object(self.robot, "publish_teleop_arms", delayed_publish), \
                patch.object(self.follower._stop, "wait", side_effect=sleep), \
                patch("teleop_motion.time.monotonic", side_effect=lambda: self.now / 1e9):
            self.follower._output_loop()

        self.assertEqual(publish_times[1] - publish_times[0], 12_000_000)
        self.assertEqual(waits, [0., 0.01])

    def test_output_loop_reports_late_start_without_stopping_at_30_ms(self):
        self.engage()
        self.now += 10_000_000
        waits = []

        def sleep(delay):
            waits.append(delay)
            if len(waits) == 1:
                self.now += round(delay * 1e9) + 20_000_000
            else:
                self.follower._stop.set()

        with patch.object(self.follower._stop, "wait", side_effect=sleep):
            self.follower._output_loop()

        self.assertEqual(len(self.robot.messages), 3)
        self.assertTrue(self.robot.claimed)
        status = self.follower.status()
        self.assertEqual(status["reason"], "holding_last_command")
        self.assertEqual(status["last_deadline_miss"]["command_gap_ms"], 30.)
        self.assertEqual(status["last_deadline_miss"]["output_start_lag_ms"], 20.)

    def test_small_wakeup_error_does_not_accumulate_or_increase_speed(self):
        self.engage()
        self.now += 10_000_000
        delays = []

        def sleep(delay):
            delays.append(delay)
            self.now += round(delay * 1e9) + 1_000_000
            if len(delays) == 3:
                self.follower._stop.set()

        with patch.object(self.follower._stop, "wait", side_effect=sleep):
            self.follower._output_loop()
        self.assertEqual(delays, [.01, .009, .009])

    def test_short_period_caps_step_by_actual_elapsed_time(self):
        self.engage()
        self.frame(1., 1., offset=.1, period_ns=8_000_000)
        self.assertAlmostEqual(self.robot.messages[-1]["left_0"], MAX_JOINT_RATE * .008)

    def test_output_reports_lock_wait_separately_from_feedback_read(self):
        self.engage()
        self.now += 10_000_000
        delays = iter((2_000_000, 18_000_000))

        def acquire():
            self.now += next(delays)

        with patch.object(self.follower, "_lock") as lock:
            lock.__enter__.side_effect = acquire
            self.follower.tick()

        self.assertEqual(len(self.robot.messages), 2)
        status = self.follower.status()
        self.assertEqual(status["reason"], "holding_last_command")
        diagnostic = status["last_deadline_miss"]
        self.assertEqual(diagnostic["command_gap_ms"], 30.)
        self.assertEqual(diagnostic["output_first_lock_ms"], 2.)
        self.assertEqual(diagnostic["output_relock_ms"], 18.)
        self.assertEqual(diagnostic["last_output_feedback_ms"], 0.)

    def test_live_command_rechecks_gap_after_message_preparation(self):
        self.engage()
        publish = self.robot.publish_teleop_arms

        def delayed_publish(positions, *, before_publish=None):
            self.now += 20_000_000
            publish(positions, before_publish=before_publish)

        with patch.object(self.robot, "publish_teleop_arms", delayed_publish):
            self.frame(1., 1., offset=0.1)
        self.assertEqual(len(self.robot.messages), 2)
        self.assertEqual(self.robot.messages[0], self.robot.messages[1])
        self.assertTrue(self.robot.claimed)
        status = self.follower.status()
        self.assertEqual(status["reason"], "holding_last_command")
        diagnostic = status["last_deadline_miss"]
        self.assertEqual(diagnostic["command_gap_ms"], 50.)
        self.assertEqual(diagnostic["last_publish_ms"], 20.)
        self.assertEqual(diagnostic["last_dds_publish_ms"], 0.)

    def test_pending_ik_does_not_block_timed_output_or_move_from_the_last_pose(self):
        self.engage()
        first = self.robot.messages[-1]
        self.frame(1., 1., offset=.1, solve=False)
        entered, release = threading.Event(), threading.Event()

        def wait_for_release():
            entered.set()
            release.wait(2)

        self.chains["left"].on_inverse = wait_for_release
        worker = threading.Thread(target=self.follower._solve_latest)
        worker.start()
        try:
            self.assertTrue(entered.wait(1))
            for _ in range(4):
                self.frame(1., 1., offset=.2, solve=False)
            self.assertEqual(self.robot.messages, [first] * 6)
            self.assertTrue(self.follower.status()["active"])
        finally:
            release.set()
            worker.join(1)
        self.assertFalse(worker.is_alive())
        self.frame(1., 1., offset=.2, solve=False)
        self.assertGreater(self.robot.messages[-1]["left_0"], 0.)
        self.assertLessEqual(self.robot.messages[-1]["left_0"], MAX_JOINT_RATE * .01)
        self.frame(0., 1., solve=False)
        self.assertFalse(self.robot.claimed)
        self.assertFalse(self.follower.status()["active"])

    def test_fresh_controller_frames_cannot_keep_an_expired_solution_active(self):
        self.engage()
        for _ in range(31):
            self.follower.update_guard()
            self.frame(1., 1., offset=.1, solve=False)
        self.assertEqual(self.follower.status()["reason"], "solved_input_expired")
        self.assertFalse(self.follower.status()["active"])
        self.assertFalse(self.robot.claimed)

    def test_60ms_solve_is_usable_without_extending_the_original_deadline(self):
        self.engage()
        first = self.robot.messages[-1]
        self.frame(1., 1., offset=.1, solve=False)
        # 模拟求解耗时，期间发令线程仍正常运行。
        def stall():
            for _ in range(6):
                self.now += 10_000_000
                self.follower.tick()

        self.chains["left"].on_inverse = stall
        self.follower._solve_latest()
        self.assertTrue(all(message == first for message in self.robot.messages))
        self.now += 10_000_000
        self.follower.tick()
        status = self.follower.status()
        self.assertTrue(status["active"])
        self.assertEqual(status["reason"], "following")
        self.assertEqual(status["target"]["max_age_ms"], 300)
        self.assertEqual(status["target"]["last_age_ms"], 60.)
        self.assertEqual(status["target"]["late_count"], 0)
        self.assertGreater(self.robot.messages[-1]["left_0"], 0.)
        for _ in range(23):
            self.follower.update_guard()
            self.now += 10_000_000
            self.follower.tick()
        self.assertEqual(self.follower.status()["reason"], "solved_input_expired")
        self.assertFalse(self.robot.claimed)

    def test_single_target_advances_with_g1_smoothing_until_300ms_without_new_ik(self):
        self.engage()
        with patch.object(self.chains["left"], "inverse", wraps=self.chains["left"].inverse) as solve:
            self.frame(1., 1., offset=.04)
            for tick in range(1, 31):
                if tick > 1:
                    self.now += 10_000_000
                    self.follower.update_guard()
                    self.follower._solve_latest()
                    self.follower.tick()
                expected = .04 * (1 - math.exp(-tick * .01 / .12))
                self.assertAlmostEqual(self.robot.messages[-1]["left_0"], expected)
                self.assertEqual(self.follower.status()["reason"], "following")
            solve.assert_called_once()
        count = len(self.robot.messages)
        self.now += 10_000_000
        self.follower.tick()
        self.assertEqual(self.follower.status()["reason"], "solved_input_expired")
        self.assertEqual(len(self.robot.messages), count)
        self.assertFalse(self.robot.claimed)

    def test_first_target_too_old_never_claims_arms(self):
        def stall():
            self.now += 300_000_000
            self.follower.update_guard()

        self.chains["left"].on_inverse = stall
        self.engage()
        self.assertEqual(self.follower.status()["reason"], "solved_input_expired")
        self.assertEqual(self.follower.status()["target"]["late_count"], 1)
        self.assertFalse(self.robot.claimed)
        self.assertFalse(self.robot.messages)

    def test_first_target_rechecks_age_immediately_before_publication(self):
        publish = self.robot.publish_teleop_arms

        def prepare(positions, *, before_publish):
            self.now += 1
            publish(positions, before_publish=before_publish)

        def stall():
            self.now += 299_999_999
            self.follower.update_guard()

        self.chains["left"].on_inverse = stall
        with patch.object(self.robot, "publish_teleop_arms", prepare):
            self.engage()
        self.assertFalse(self.robot.messages)
        self.assertFalse(self.robot.claimed)
        self.assertEqual(self.follower.status()["reason"], "solved_input_expired")

    def slow_frame(self, *, sample_ms=97, gap_ms=97, grip=1., offset=.1, delivery_ms=0):
        """模拟头显独立时钟和 ADU 定时发令，绝不补发手柄帧。"""
        self.source_ns += round(sample_ms * 1e6)
        period = round(gap_ms * 1e6)
        self.follower.update_guard()
        while period > 10_000_000:
            self.now += 10_000_000
            period -= 10_000_000
            self.follower.update_guard()
            self.follower.tick()
        self.frame(grip, 1., offset=offset, source_ns=self.source_ns, period_ns=period,
                   delivery_ns=round(delivery_ms * 1e6))

    def engage_slow(self, delivery_ms=0):
        self.source_ns = 8_100_000_000_000
        for i in range(14):
            self.follower.update_guard()
            self.source_ns += 97_000_000
            grip = 1. if i == 13 else 0.
            self.frame(grip, grip, confirm=i < 12, period_ns=97_000_000, source_ns=self.source_ns,
                       delivery_ns=round(delivery_ms * 1e6))
        self.assertTrue(self.robot.claimed)

    def test_steady_low_rate_tracks_between_samples_without_exceeding_speed(self):
        self.engage_slow()
        # 连续序号的头显采样和 ADU 收包间隔取自现场记录，位姿为模拟值。
        for sample, gap in [(96.641, 92.534), (96.359, 102.890), (98.436, 96.876),
                            (96.245, 101.438), (96.784, 92.945), (98.695, 98.033)]:
            before = len(self.robot.messages)
            self.slow_frame(sample_ms=sample, gap_ms=gap)
            self.assertTrue(self.robot.claimed)
            trajectory = [row["left_0"] for row in self.robot.messages[before - 1:]]
            if trajectory[0] > 0.:
                self.assertGreater(trajectory[1], trajectory[0])
            for previous, current in zip(trajectory, trajectory[1:]):
                self.assertLessEqual(current - previous, MAX_JOINT_RATE * .01 + 1e-12)
                self.assertLessEqual(current, .1)
            self.assertGreater(trajectory[-1], trajectory[0])
        self.slow_frame(grip=0.)
        self.assertFalse(self.robot.claimed)

    def test_97ms_source_with_60ms_delivery_tracks_then_stops_on_release(self):
        for initial in (0, 60):
            with self.subTest(initial_delivery_ms=initial):
                self.setUp()
                self.engage_slow(delivery_ms=initial)
                for _ in range(10):
                    self.slow_frame(delivery_ms=60)
                    self.assertTrue(self.robot.claimed)
                self.assertEqual(self.follower.status()["target"]["last_age_ms"], 60.)
                self.assertEqual(self.follower.status()["reason"], "following")
                self.assertGreater(self.robot.messages[-1]["left_0"], .09)
                self.slow_frame(delivery_ms=60, grip=0.)
                self.assertFalse(self.robot.claimed)
                count = len(self.robot.messages)
                self.follower.tick()
                self.assertEqual(len(self.robot.messages), count)

    def test_steady_source_intervals_up_to_300ms_can_deliver_fresh_targets(self):
        for sample in (130, 166, 200, 300):
            with self.subTest(sample_ms=sample):
                self.setUp()
                self.source_ns = 8_100_000_000_000
                for i in range(11):
                    step = sample * 1_000_000
                    self.source_ns += step
                    self.now += step
                    self.follower.update_guard()
                    grip = 1. if i == 10 else 0.
                    self.frame(grip, grip, period_ns=0, source_ns=self.source_ns, confirm=i < 9)
                self.assertTrue(self.robot.claimed)
                self.slow_frame(sample_ms=sample, gap_ms=sample)
                self.assertGreater(self.robot.messages[-1]["left_0"], 0.)
                self.assertTrue(all(row["left_0"] == 0. for row in self.robot.messages[:-1]))

    def test_slow_link_still_holds_on_jumps_backlog_or_network_jitter(self):
        for changes in ({"gap_ms": 157}, {"sample_ms": 12}, {"sample_ms": 0},
                        {"sample_ms": 130, "gap_ms": 130}, {"delivery_ms": 55}, {"skip": True}):
            with self.subTest(changes=changes):
                self.setUp()
                self.engage_slow()
                held = self.robot.messages[-1]
                if changes.get("skip"):
                    self.sequence += 1
                    self.slow_frame()
                else:
                    self.slow_frame(**changes)
                self.assertEqual(self.follower.status()["reason"], "holding_last_command")
                self.assertEqual(self.robot.messages[-1], held)

    def test_slow_link_recovers_after_isolated_jitter_without_losing_confirmation(self):
        self.engage_slow()
        self.slow_frame(gap_ms=157)
        self.assertEqual(self.follower.status()["reason"], "holding_last_command")
        self.slow_frame(gap_ms=37)
        self.assertGreater(self.robot.messages[-1]["left_0"], 0.)

    def test_recovery_after_backlog_is_not_mistaken_for_a_skipped_sample(self):
        self.engage_slow()
        self.slow_frame(gap_ms=157)
        self.assertEqual(self.robot.messages[-1]["left_0"], 0.)
        # 头显仍以 97 ms 采样，下一帧已追上。不能因上一帧积压被丢弃就把它判为跳号。
        self.slow_frame(gap_ms=50.406)
        self.assertGreater(self.robot.messages[-1]["left_0"], 0.)

    def test_pre_hold_samples_can_be_solved_but_never_advance_after_output_jitter(self):
        self.engage_slow()
        start = self.now
        for index in range(1, 5):
            self.now = start + index * 100_000_000
            self.follower.update_guard()
            self.follower.tick()
            # 输入在保持前 2 ms 到达 ADU，保持后 10 ms 送达卡片。
            self.source_ns += 100_000_000
            self.frame(1., 1., offset=-.1, delivery_ns=12_000_000, source_ns=self.source_ns)
            self.assertTrue(self.robot.claimed)
            self.assertEqual(self.follower.status()["reason"], "holding_last_command")
        self.assertTrue(all(row["left_0"] == 0. for row in self.robot.messages))
        self.frame(1., 1., offset=.1, source_ns=self.source_ns + 22_000_000)
        self.assertGreater(self.robot.messages[-1]["left_0"], 0.)

    def test_buffered_slow_frames_do_not_advance_when_they_arrive_in_a_burst(self):
        self.engage_slow()
        self.slow_frame(gap_ms=240)
        self.slow_frame(gap_ms=10)
        self.assertTrue(self.robot.claimed)
        self.assertTrue(all(row["left_0"] == 0. for row in self.robot.messages))

    def test_backlogged_burst_cannot_replace_the_latency_baseline(self):
        self.engage_slow()
        self.slow_frame(gap_ms=157)
        for _ in range(5):
            self.slow_frame(sample_ms=10, gap_ms=10)
            self.assertEqual(self.robot.messages[-1]["left_0"], 0.)
        self.slow_frame(sample_ms=70, gap_ms=10)
        self.assertGreater(self.robot.messages[-1]["left_0"], 0.)

    def test_late_confirmation_frame_is_skipped_without_claiming_or_requiring_release(self):
        for _ in range(10):
            self.follower.update_guard()
            self.frame(0., 0., confirm=True, period_ns=100_000_000)
        # 现场间隔 108.817 ms、卡片交付 57.565 ms。迟到帧已跨过确认线，不能用它完成确认。
        self.follower.update_guard()
        self.frame(0., 0., confirm=True, period_ns=166_382_000, delivery_ns=57_565_000)
        self.assertEqual(self.follower.status()["reason"], "waiting_baseline_confirmation")
        self.frame(0., 0., confirm=True, period_ns=39_435_000)
        self.assertEqual(self.follower.status()["reason"], "release_confirmation_buttons")
        self.assertFalse(self.robot.messages)

    def test_queued_grip_before_first_output_needs_fresh_release_but_not_new_confirmation(self):
        self.engage_slow()
        for _ in range(9):
            self.now += 10_000_000
            self.follower.tick()
        self.frame(0., 0., period_ns=7_000_000, source_ns=self.source_ns + 97_000_000)
        sent = len(self.robot.messages)
        # 松手后第一帧网络额外滞后 60 ms，后续帧也有积压，直到 37 ms 间隔后赶上。
        for i, (gap, grip) in enumerate(((157, 0.), (97, 1.), (37, 1.)), start=2):
            self.follower.update_guard()
            self.frame(grip, grip, period_ns=gap * 1_000_000, source_ns=self.source_ns + i * 97_000_000)
            self.assertEqual(len(self.robot.messages), sent)
        self.frame(0., 0.)
        self.assertEqual(self.follower.status()["reason"], "grip_to_start")
        self.frame(1., 1.)
        self.assertTrue(self.robot.claimed)

    def test_idle_delays_cannot_extend_confirmation_beyond_the_input_timeout(self):
        self.engage()
        self.frame(0., 0.)
        # 头显仅过去 30 ms，卡片已经过去 300 ms，三帧都有积压。
        start = self.now
        for i in range(1, 4):
            self.follower.update_guard()
            self.frame(0., 0., period_ns=100_000_000, delivery_ns=60_000_000,
                       source_ns=start + i * 10_000_000)
        self.frame(1., 1.)
        self.assertEqual(self.follower.status()["reason"], "release_controls_after_input_loss")
        self.assertFalse(self.robot.claimed)

    def test_dropped_sample_blocks_only_the_first_returning_pose(self):
        self.engage_slow()
        self.sequence += 1
        self.slow_frame(sample_ms=194, gap_ms=194)
        self.assertEqual(self.follower.status()["reason"], "holding_last_command")
        self.slow_frame()
        self.assertGreater(self.robot.messages[-1]["left_0"], 0.)

    def test_held_confirmation_cannot_carry_across_pico_reconnect(self):
        self.engage()
        for _ in range(12):
            self.follower.update_guard()
            self.frame(0., 0., confirm=True, period_ns=100_000_000, epoch=2)
        self.assertEqual(self.follower.status()["reason"], "release_controls_after_input_loss")
        self.frame(0., 0., epoch=2)
        self.frame(1., 1., epoch=2)
        self.assertFalse(self.robot.claimed)

    def test_166ms_pause_holds_without_disarming_and_release_is_immediate(self):
        self.engage()
        for _ in range(16):
            self.now += 10_000_000
            self.follower.tick()
        self.frame(1., 1., offset=.1, period_ns=6_000_000)
        self.assertTrue(self.robot.claimed)
        self.assertEqual(self.follower.status()["reason"], "holding_last_command")
        self.assertTrue(all(row["left_0"] == 0. for row in self.robot.messages))
        self.frame(0., 1.)
        self.assertFalse(self.robot.claimed)

    def test_network_gap_holds_first_returning_pose_then_uses_fresh_input(self):
        self.engage()
        first = self.robot.messages[-1]
        for _ in range(8):
            self.now += 10_000_000
            self.follower.tick()
        self.frame(1., 1., offset=.12)
        self.assertTrue(all(row == first for row in self.robot.messages))
        self.assertEqual(self.follower.status()["reason"], "holding_last_command")
        self.frame(1., 1., offset=-.03)
        self.assertLess(self.robot.messages[-1]["left_0"], 0.)
        self.assertGreaterEqual(self.robot.messages[-1]["left_0"], -MAX_JOINT_RATE * .01)

    def test_network_gap_never_filters_the_first_release_event(self):
        self.engage()
        for _ in range(6):
            self.now += 10_000_000
            self.follower.tick()
        sent = len(self.robot.messages)
        self.frame(0., 1., offset=.12)
        self.frame(1., 1., offset=.12)
        self.assertFalse(self.robot.claimed)
        self.assertEqual(len(self.robot.messages), sent)

    def test_backlogged_grips_cannot_engage_and_late_release_stops_motion(self):
        self.engage()
        for _ in range(6):
            self.now += 10_000_000
            self.follower.tick()
        self.frame(0., 0., delivery_ns=60_000_000)
        self.assertFalse(self.robot.claimed)
        self.assertEqual(self.follower.status()["reason"], "input_delayed")
        self.frame(1., 1., delivery_ns=60_000_000)
        self.frame(1., 1.)
        self.assertFalse(self.robot.claimed)
        self.frame(0., 0.)
        self.assertEqual(self.follower.status()["reason"], "waiting_baseline_confirmation")

    def test_target_crossing_50ms_during_message_preparation_still_advances(self):
        self.engage()
        self.frame(1., 1., offset=.1)
        for _ in range(4):
            self.now += 10_000_000
            self.follower.tick()
        self.now += 10_000_000
        previous = self.robot.messages[-1]["left_0"]
        publish = self.robot.publish_teleop_arms

        def prepare(positions, *, before_publish):
            self.now += 1
            publish(positions, before_publish=before_publish)

        with patch.object(self.robot, "publish_teleop_arms", prepare):
            self.follower.tick()
        self.assertEqual(self.follower.status()["reason"], "following")
        self.assertGreater(self.robot.messages[-1]["left_0"], previous)

    def test_solution_expiry_during_feedback_or_message_build_prevents_output(self):
        for phase in ("feedback", "publish"):
            with self.subTest(phase=phase):
                self.setUp()
                self.engage()
                self.frame(1., 1., offset=.1)
                for _ in range(29):
                    self.now += 10_000_000
                    self.follower.update_guard()
                    self.follower.tick()
                count = len(self.robot.messages)
                self.now += 9_999_999
                publish = self.robot.publish_teleop_arms

                def read():
                    if phase == "feedback":
                        self.now += 1
                    return self.robot.feedback

                def prepare(positions, *, before_publish):
                    if phase == "publish":
                        self.now += 1
                    publish(positions, before_publish=before_publish)

                with patch.object(self.robot, "teleop_joint_feedback", read), \
                        patch.object(self.robot, "publish_teleop_arms", prepare):
                    self.follower.tick()
                self.assertFalse(self.robot.claimed)
                self.assertEqual(len(self.robot.messages), count)
                self.assertEqual(self.follower.status()["reason"], "solved_input_expired")

    def test_substituting_a_hold_still_rechecks_robot_state(self):
        self.engage()
        self.frame(1., 1., offset=.1, tick=False)
        count = len(self.robot.messages)
        publish = self.robot.publish_teleop_arms
        delays = iter((20_000_000, 250_000_000))

        def prepare(positions, *, before_publish):
            self.now += next(delays)
            publish(positions, before_publish=before_publish)

        with patch.object(self.robot, "publish_teleop_arms", prepare):
            self.follower.tick()
        self.assertFalse(self.robot.claimed)
        self.assertEqual(len(self.robot.messages), count)
        self.assertEqual(self.follower.status()["reason"], "robot_state_stale")

    def test_old_target_cannot_restart_while_waiting_for_a_recovery_solution(self):
        self.engage_slow()
        self.slow_frame(offset=.1)
        self.slow_frame(gap_ms=157, offset=-.1)
        held = self.robot.messages[-1]
        self.assertEqual(self.follower.status()["reason"], "holding_last_command")
        self.follower.update_guard()
        for _ in range(3):
            self.now += 10_000_000
            self.follower.tick()
        self.frame(1., 1., offset=-.1, period_ns=7_000_000,
                   source_ns=self.source_ns + 97_000_000, solve=False)
        self.assertEqual(self.robot.messages[-1], held)
        self.follower._solve_latest()
        self.now += 10_000_000
        self.follower.tick()
        self.assertLess(self.robot.messages[-1]["left_0"], held["left_0"])

    def test_replay_of_recorded_stationary_gap_keeps_output_period(self):
        first = (0.,) * 14
        last = (.004, *first[1:])
        self.follower.prepare_replay("a3-test.json", [(0, first), (100_000_000, first), (110_000_000, last)])
        for _ in range(12):
            self.now += 10_000_000
            self.follower.tick()
        self.assertEqual(len(self.robot.messages), 12)
        self.assertTrue(all(row["left_0"] == 0. for row in self.robot.messages[:-1]))
        self.assertEqual(self.robot.messages[-1]["left_0"], .004)

    def test_recovery_requires_new_confirmation_even_with_held_buttons(self):
        self.engage()
        self.now += 300_000_001
        self.follower.update_guard()
        self.follower.tick()
        self.assertEqual(self.follower.status()["reason"], "input_timeout")
        for _ in range(12):
            self.follower.update_guard()
            self.frame(0., 0., confirm=True, period_ns=100_000_000)
        self.assertEqual(self.follower.status()["reason"], "release_controls_after_input_loss")
        self.frame(0., 0.)
        self.assertEqual(self.follower.status()["reason"], "waiting_baseline_confirmation")
        self.frame(1., 1.)
        self.assertFalse(self.robot.claimed)
        self.assertEqual(len(self.robot.messages), 1)
        self.engage()
        self.assertEqual(len(self.robot.messages), 2)

    def test_recovery_between_ticks_does_not_keep_old_confirmation(self):
        self.engage()
        self.follower.update_guard()
        self.now += 200_000_000
        self.follower.update_guard()
        self.frame(0., 0., period_ns=100_000_001)
        self.assertEqual(self.follower.status()["reason"], "waiting_baseline_confirmation")
        self.frame(1., 1.)
        self.assertFalse(self.robot.claimed)
        self.assertEqual(len(self.robot.messages), 1)

    def test_grip_release_cancels_worker_result_even_if_it_arrives_later(self):
        self.engage()
        solver = self.follower._solver = Mock()

        def release(revision, sequence, targets, feedback, origin=None):
            self.frame(0., 0., solve=False)
            return targets

        solver.solve.side_effect = release
        self.frame(1., 1., offset=.1)
        solver.solve.assert_called_once()
        self.assertFalse(self.robot.claimed)
        self.assertEqual(len(self.robot.messages), 1)
        self.assertIsNone(self.follower._solution)

    def test_solver_failure_does_not_fall_back_to_inline_ik(self):
        self.engage()
        solver = self.follower._solver = Mock()
        solver.solve.side_effect = RuntimeError("ik_worker_failed")
        self.frame(1., 1., offset=.1)
        self.assertEqual(self.follower.status()["reason"], "ik_worker_failed")
        self.assertFalse(self.robot.claimed)
        self.assertEqual(len(self.robot.messages), 1)
        solver.restart.assert_called_once_with()
        self.frame(1., 1.)
        solver.solve.assert_called_once()

    def test_worker_restart_is_outside_lock_and_never_retries_after_release(self):
        self.engage()
        solver = self.follower._solver = Mock()

        def failed_solve(*args, origin=None):
            self.frame(0., 0., solve=False)
            raise RuntimeError("ik_worker_failed")

        def failed_restart():
            self.assertFalse(self.follower._lock.locked())
            self.assertFalse(self.robot.claimed)
            raise OSError("restart failed")

        solver.solve.side_effect = failed_solve
        solver.restart.side_effect = failed_restart
        self.frame(1., 1., offset=.1)
        solver.restart.assert_called_once_with()
        solver.solve.assert_called_once()
        self.assertEqual(len(self.robot.messages), 1)

    def test_stopped_session_does_not_restart_failed_solver(self):
        self.engage()
        solver = self.follower._solver = Mock()

        def stop_before_failure(*args, origin=None):
            self.follower.stop()
            raise RuntimeError("ik_worker_failed")

        solver.solve.side_effect = stop_before_failure
        self.frame(1., 1., offset=.1)
        solver.restart.assert_not_called()
        self.assertFalse(self.robot.claimed)

    def test_output_prefers_solution_completed_during_feedback_read(self):
        self.engage()
        self.frame(1., 1., offset=.1, tick=False)
        self.frame(1., 1., offset=-.1, solve=False, tick=False)
        read = self.robot.teleop_joint_feedback

        def finish_newer_solution():
            with patch.object(self.robot, "teleop_joint_feedback", read):
                self.follower._solve_latest()
            return read()

        with patch.object(self.robot, "teleop_joint_feedback", finish_newer_solution):
            self.follower.tick()
        self.assertLess(self.robot.messages[-1]["left_0"], 0.)

    def test_idle_session_stops_without_starting_motion_or_leaking_threads(self):
        solver = self.follower._solver = Mock()
        self.follower.start()
        self.follower.stop()
        solver.start.assert_called_once()
        solver.close.assert_called_once()
        self.assertFalse(any(thread.is_alive() for thread in self.follower._threads))
        self.assertFalse(self.robot.messages)

    def test_replay_never_starts_ik_process(self):
        solver = self.follower._solver = Mock()
        self.follower.prepare_replay("test.json", [(0, (0.,) * 14)])
        self.follower.start()
        self.follower.stop()
        solver.start.assert_not_called()
        solver.solve.assert_not_called()

    def test_motion_rejects_foreign_writer_and_active_estop(self):
        self.robot.guard = "arm_command_channel_not_exclusive"
        self.follower.update_guard()
        self.engage()
        self.assertEqual(self.robot.messages, [])
        self.robot.guard = None
        self.robot.failure = "emergency_stop_active"
        self.follower.update_guard()
        self.frame(0., 0.)
        self.engage()
        self.assertEqual(self.follower.status()["reason"], "emergency_stop_active")
        self.assertEqual(self.robot.messages, [])

    def test_interlock_prevents_confirmation_and_requires_new_press_after_release(self):
        self.robot.guard = "arm_command_channel_not_exclusive"
        self.follower.update_guard()
        self.engage()
        status = self.follower.status()
        self.assertEqual(status["reason"], self.robot.guard)
        self.assertIn("/aimrt_humanoid_policy_node", status["arm_command_publishers"])
        self.assertFalse(self.robot.claimed)
        with self.assertRaisesRegex(ValueError, self.robot.guard):
            self.follower.record_start()
        self.robot.guard = None
        self.follower.update_guard()
        self.assertNotIn("arm_command_publishers", self.follower.status())
        # 一直按住组合键不能在通道恢复后自动建立基准。
        for _ in range(12):
            self.follower.update_guard()
            self.frame(0., 0., confirm=True, period_ns=100_000_000)
        self.assertEqual(self.follower.status()["reason"], "release_controls_after_interlock")
        self.frame(0., 0.)
        self.assertEqual(self.follower.status()["reason"], "waiting_baseline_confirmation")
        self.frame(1., 1.)
        self.assertFalse(self.robot.messages)
        self.engage()
        self.assertEqual(len(self.robot.messages), 1)

    def test_missing_button_or_held_grip_does_not_count_as_release(self):
        self.robot.guard = "arm_command_channel_not_exclusive"
        self.follower.update_guard()
        self.robot.guard = None
        self.follower.update_guard()
        for left, right, missing in ((0., 0., "x"), (0., 0., "a"), (1., 0., None), (0., 1., None)):
            self.frame(left, right, missing_button=missing)
            self.assertEqual(self.follower.status()["reason"], "release_controls_after_interlock")
        self.frame(0., 0.)
        self.assertEqual(self.follower.status()["reason"], "waiting_baseline_confirmation")
        self.assertFalse(self.robot.messages)

    def test_confirmed_session_requires_both_confirmation_buttons_explicitly_released(self):
        for _ in range(11):
            self.follower.update_guard()
            self.frame(0., 0., confirm=True, period_ns=100_000_000)
        for button in ({"held_button": "x"}, {"held_button": "a"},
                       {"missing_button": "x"}, {"missing_button": "a"}):
            self.frame(0., 0., **button)
            self.frame(1., 1.)
            self.assertFalse(self.robot.claimed)
        self.frame(0., 0.)
        self.frame(1., 1.)
        self.assertTrue(self.robot.claimed)

    def test_transient_interlock_cancels_confirmed_baseline_before_first_grip(self):
        for _ in range(11):
            self.follower.update_guard()
            self.frame(0., 0., confirm=True, period_ns=100_000_000)
        self.frame(0., 0.)
        self.assertEqual(self.follower.status()["reason"], "grip_to_start")
        for reason in ("arm_command_channel_not_exclusive", None):
            self.robot.guard = reason
            self.follower.update_guard()
        self.frame(1., 1.)
        self.frame(0., 0.)
        self.frame(1., 1.)
        self.assertFalse(self.robot.messages)
        self.assertFalse(self.robot.claimed)

    def test_interlock_stops_live_output_without_automatic_resume(self):
        self.engage()
        self.robot.guard = "arm_command_channel_not_exclusive"
        self.follower.update_guard()
        self.assertFalse(self.robot.claimed)
        self.assertFalse(self.follower.status()["active"])
        self.robot.guard = None
        self.follower.update_guard()
        self.frame(1., 1.)
        self.frame(0., 0.)
        self.frame(1., 1.)
        self.assertEqual(len(self.robot.messages), 1)

    def test_interlock_blocks_replay_and_stops_an_existing_trial(self):
        frames = [(0, (0.,) * 14), (10_000_000, (0.,) * 14)]
        self.robot.guard = "arm_command_channel_not_exclusive"
        with self.assertRaisesRegex(ValueError, self.robot.guard):
            self.follower.prepare_replay("a3-test.json", frames)
        self.robot.guard = None
        self.follower.prepare_replay("a3-test.json", frames)
        self.follower.tick()
        self.robot.guard = "arm_command_channel_not_exclusive"
        self.follower.update_guard()
        self.assertFalse(self.robot.claimed)
        self.assertFalse(self.follower.status()["replay"]["active"])
        self.assertEqual(len(self.robot.messages), 1)

    def test_lost_input_during_ik_cancels_the_in_flight_target(self):
        self.chains["left"].on_inverse = self.follower.invalidate_input
        self.engage()
        self.assertEqual(self.follower.status()["reason"], "invalid_input")
        self.assertEqual(self.robot.messages, [])

    def test_confirmation_requires_fresh_inputs_and_y_b_ends_session(self):
        self.frame(0., 0., confirm=True)
        self.frame(0., 0., confirm=True, period_ns=1_010_000_000)
        self.follower.update_guard()
        self.frame(0., 0.)
        self.frame(1., 1.)
        self.assertEqual(self.robot.messages, [])
        self.engage()
        self.frame(1., 1., finish=True)
        self.assertEqual(self.follower.status()["reason"], "operator_finished")
        self.frame(0., 0.)
        self.frame(1., 1.)
        self.assertEqual(len(self.robot.messages), 1)

    def test_recording_keeps_only_successful_commands_in_the_same_grip_segment(self):
        self.follower.record_start()
        self.frame(1., 1.)
        self.assertEqual(self.follower.status()["recording"]["frames"], 0)
        self.engage()
        self.frame(1., 1., offset=0.1)
        expected = [tuple(command.values()) for command in self.robot.messages]
        self.frame(1., 0.)
        self.assertFalse(self.follower.status()["recording"]["active"])
        self.engage()
        capture = self.follower.take_recording()
        self.assertEqual(capture.reason, "grip_released")
        self.assertEqual(capture.frames, list(zip((0, 10_000_000), expected)))
        self.assertGreater(len(self.robot.messages), len(capture.frames))

    def test_replay_ramps_to_first_pose_and_preserves_the_saved_frame_order(self):
        self.robot.feedback["left"] = (0.002, 0., 0., 0., 0., 0., 0.)
        first = (0.,) * 14
        last = (0.004, *first[1:])
        self.follower.prepare_replay("a3-test.json", [(0, first), (20_000_000, first), (30_000_000, last)])
        for expected, index in ((0.001, 0), (0., 1), (0., 1), (0., 2), (0.004, 3)):
            self.now += 10_000_000
            self.follower.tick()
            self.assertAlmostEqual(self.robot.messages[-1]["left_0"], expected)
            self.assertEqual(self.follower.status()["replay"]["frame"], index)
        self.assertEqual(self.follower.status()["reason"], "settling")
        self.now += 10_000_000
        self.follower.tick()
        self.assertEqual(self.follower.status()["reason"], "replay_completed")
        self.assertFalse(self.robot.claimed)
        self.assertEqual(len(self.robot.messages), 5)

    def test_replay_uses_absolute_timestamps_for_periods_slightly_over_10_ms(self):
        first = (0.,) * 14
        frames = [(index * 10_250_000, (index * 0.001, *first[1:])) for index in range(5)]
        self.follower.prepare_replay("a3-test.json", frames)
        started_at = self.now
        sent = []
        publish = self.robot.publish_teleop_arms

        def read_feedback():
            self.now += 50_000
            return self.robot.feedback

        def prepare_message(positions, *, before_publish=None):
            self.now += 200_000
            publish(positions, before_publish=before_publish)
            sent.append((self.now, positions["left_0"]))

        def sleep(delay):
            self.now += round(delay * 1e9)
            if self.now - started_at >= 200_000_000:
                self.follower._stop.set()

        with patch.object(self.robot, "teleop_joint_feedback", read_feedback), \
                patch.object(self.robot, "publish_teleop_arms", prepare_message), \
                patch.object(self.follower._stop, "wait", side_effect=sleep):
            self.follower._output_loop()

        advances = [frame for index, frame in enumerate(sent) if index == 0 or frame[1] != sent[index - 1][1]]
        origin = advances[0][0]
        self.assertEqual([joint for _, joint in advances], [joints[0] for _, joints in frames])
        for (sent_at, _), (stamp_ns, _) in zip(advances, frames):
            self.assertGreaterEqual(sent_at - origin, stamp_ns)
            self.assertLess(sent_at - origin - stamp_ns, 11_000_000)
        for (previous, _), (sent_at, _) in zip(sent, sent[1:]):
            self.assertGreaterEqual(sent_at - previous, 10_000_000)
        self.assertEqual(self.follower.status()["reason"], "replay_completed")

    def test_start_difference_reports_signed_offsets_without_preparing_replay(self):
        first = (.125,) + (0.,) * 12 + (.125,)
        frames = [(0, first), (10_000_000, (0.,) * 14)]
        self.robot.feedback["left"] = (.25,) + (0.,) * 6
        self.robot.feedback["right"] = (0.,) * 6 + (-.125,)
        before = self.follower.status()
        with patch.object(self.robot, "teleop_guard") as guard, \
                patch.object(self.robot, "claim_teleop_arms") as claim:
            difference = self.follower.start_difference(frames)
        self.assertEqual(difference, {"ready": False, "target_q": list(first),
                                      "current_q": [.25] + [0.] * 12 + [-.125],
                                      "joint_delta_rad": [.125] + [0.] * 12 + [-.25]})
        guard.assert_not_called()
        claim.assert_not_called()
        self.assertEqual(self.follower.status(), before)
        self.assertFalse(self.robot.messages)

    def test_start_difference_matches_replay_tolerance_including_boundary(self):
        frames = [(0, (0.,) * 14)]
        for offset, ready in ((0., True), (.05, True), (-.05, True), (-.050001, False)):
            with self.subTest(offset=offset):
                self.robot.feedback["right"] = (offset,) + (0.,) * 6
                self.assertIs(self.follower.start_difference(frames)["ready"], ready)
        self.assertFalse(self.robot.claimed)
        self.assertFalse(self.robot.messages)

    def test_replay_rejects_a_distant_start_and_aborts_on_estop(self):
        first = (0.,) * 14
        frames = [(0, first), (10_000_000, first)]
        self.robot.feedback["left"] = (0.1, *first[1:7])
        with self.assertRaisesRegex(ValueError, "replay_start_pose_mismatch"):
            self.follower.prepare_replay("a3-test.json", frames)
        self.assertFalse(self.robot.messages)
        self.robot.feedback["left"] = first[:7]
        self.follower.prepare_replay("a3-test.json", frames)
        self.follower.tick()
        self.robot.failure = "emergency_stop_active"
        self.now += 10_000_000
        self.follower.tick()
        self.assertEqual(self.follower.status()["reason"], "emergency_stop_active")
        self.assertFalse(self.robot.claimed)
        self.assertEqual(len(self.robot.messages), 1)

    def test_replay_rechecks_deadline_after_feedback(self):
        first = (0.,) * 14
        self.follower.prepare_replay("a3-test.json", [(0, first), (10_000_000, first)])
        self.follower.tick()
        self.now += 10_000_000

        def delayed_feedback():
            self.now += 20_000_000
            return self.robot.feedback

        with patch.object(self.robot, "teleop_joint_feedback", delayed_feedback):
            self.follower.tick()

        self.assertEqual(len(self.robot.messages), 1)
        self.assertFalse(self.robot.claimed)
        status = self.follower.status()
        self.assertFalse(status["replay"]["active"])
        self.assertEqual(status["reason"], "command_deadline_missed")
        diagnostic = status["last_deadline_miss"]
        self.assertEqual(diagnostic["command_gap_ms"], 30.)
        self.assertEqual(diagnostic["last_output_feedback_ms"], 20.)

    def test_stop_cancels_replay_during_feedback_read(self):
        first = (0.,) * 14
        self.follower.prepare_replay("a3-test.json", [(0, first), (10_000_000, first)])
        self.follower.tick()
        self.now += 10_000_000
        entered, release, stopped = threading.Event(), threading.Event(), threading.Event()

        def delayed_feedback():
            entered.set()
            release.wait(2)
            return self.robot.feedback

        def stop():
            self.follower.stop()
            stopped.set()

        tick = threading.Thread(target=self.follower.tick)
        stopper = threading.Thread(target=stop)
        with patch.object(self.robot, "teleop_joint_feedback", delayed_feedback):
            tick.start()
            try:
                self.assertTrue(entered.wait(1))
                stopper.start()
                self.assertTrue(stopped.wait(1))
            finally:
                release.set()
                tick.join(1)
                if stopper.ident is not None:
                    stopper.join(1)

        self.assertFalse(tick.is_alive())
        self.assertFalse(stopper.is_alive())
        self.assertEqual(len(self.robot.messages), 1)
        self.assertFalse(self.robot.claimed)
        status = self.follower.status()
        self.assertFalse(status["replay"]["active"])
        self.assertEqual(status["reason"], "stopped")

    def test_replay_checks_excursion_against_current_start_position(self):
        self.robot.feedback["left"] = (-0.02, 0., 0., 0., 0., 0., 0.)
        frames = [(index * 10_000_000, (index * 0.004,) + (0.,) * 13) for index in range(101)]
        with self.assertRaisesRegex(ValueError, "replay_joint_excursion"):
            self.follower.prepare_replay("a3-test.json", frames)
        self.assertFalse(self.robot.messages)


class RobotArmSafetyTest(unittest.TestCase):
    def setUp(self):
        from device import A3Nodes, ARM_JOINTS

        self.nodes = A3Nodes.__new__(A3Nodes)
        self.nodes.rpc = Mock()
        self.nodes.rpc.get_action.return_value = {
            "info": {"current_action": "MotionControlAction_MOTION",
                     "status": "MotionControlActionStatus_RUNNING"},
        }
        self.nodes.robot = Mock()
        self.nodes.robot.get_name.return_value = "a3_driver"
        self.nodes.robot.get_namespace.return_value = "/"
        self.nodes.arm_command_pub = Mock()
        self.nodes.arm_command_pub.get_subscription_count.return_value = 2
        owner = SimpleNamespace(node_name="a3_driver", node_namespace="/")
        motion = SimpleNamespace(node_name="motion_control", node_namespace="/")
        self.nodes.robot.get_publishers_info_by_topic.return_value = [owner]
        self.nodes.robot.get_subscriptions_info_by_topic.return_value = [owner, motion]
        self.nodes.lock = threading.RLock()
        self.nodes._teleop_emergency_lock = threading.Lock()
        self.nodes._teleop_emergency = (time.monotonic_ns(), False)
        self.nodes._JointState = lambda: SimpleNamespace(header=SimpleNamespace())
        self.nodes.clock = Mock()
        self.command = {name: 0. for names in ARM_JOINTS.values() for name in names}

    def test_bad_robot_feedback_does_not_escape_the_control_loop(self):
        for response in (None, {"info": [1]}):
            self.nodes.rpc.get_action.return_value = response
            self.assertEqual(self.nodes.teleop_guard(), "robot_not_in_motion")
        self.nodes._joint_cache_lock = threading.Lock()
        for value in (None, 10**500, []):
            self.nodes._arm_received_at = time.monotonic_ns()
            self.nodes._joint_cache = {"arm_state": {"name": list(self.command),
                                                    "position": [value] * len(self.command)}}
            with self.assertRaisesRegex(ValueError, "invalid_arm_feedback"):
                self.nodes.teleop_joint_feedback()

    def test_own_observer_cannot_satisfy_robot_subscription(self):
        self.assertIsNone(self.nodes.teleop_guard())
        self.nodes.arm_command_pub.get_subscription_count.return_value = 1
        self.assertEqual(self.nodes.teleop_guard(), "arm_command_subscriber_missing")
        self.nodes.robot.get_publishers_info_by_topic.return_value += [
            SimpleNamespace(node_name="motion_player", node_namespace="/"),
        ]
        self.assertEqual(self.nodes.teleop_guard(), "arm_command_channel_not_exclusive")

    def test_guard_reports_duplicate_unknown_and_policy_publishers_without_filtering(self):
        publishers = self.nodes.robot.get_publishers_info_by_topic
        for names in ([], ["a3_driver", "a3_driver"], ["a3_driver", "_NODE_NAME_UNKNOWN_"],
                      ["a3_driver", "aimrt_humanoid_policy_node"], ["motion_player"]):
            with self.subTest(names=names):
                publishers.return_value = [SimpleNamespace(node_name=name, node_namespace="/") for name in names]
                details = {}
                self.assertEqual(self.nodes.teleop_guard(diagnostics=details), "arm_command_channel_not_exclusive")
                self.assertCountEqual(details["arm_command_publishers"], [f"/{name}" for name in names])
                self.assertIn("双臂指令", details["interlock_hint"])
                for name in names:
                    self.assertIn(name, details["interlock_hint"])
        self.nodes.arm_command_pub.publish.assert_not_called()

    def test_publisher_requires_fresh_clear_estop_and_all_arm_joints(self):
        self.nodes._teleop_emergency = None
        with self.assertRaisesRegex(ValueError, "estop_feedback_stale"):
            self.nodes.publish_teleop_arms(self.command)
        self.nodes._teleop_emergency = (time.monotonic_ns(), True)
        with self.assertRaisesRegex(ValueError, "emergency_stop_active"):
            self.nodes.publish_teleop_arms(self.command)
        self.nodes._teleop_emergency = (time.monotonic_ns() - 500_000_000, False)
        self.assertEqual(self.nodes.teleop_estop_status()["state"], "stale")
        with self.assertRaisesRegex(ValueError, "estop_feedback_stale"):
            self.nodes.publish_teleop_arms(self.command)
        self.nodes._teleop_emergency = (time.monotonic_ns(), False)
        with self.assertRaisesRegex(ValueError, "incomplete_arm_command"):
            self.nodes.publish_teleop_arms({})
        self.nodes.arm_command_pub.publish.assert_not_called()
        self.nodes.publish_teleop_arms(self.command)
        self.nodes.arm_command_pub.publish.assert_called_once()

    def test_publish_check_runs_after_joint_message_is_built_and_can_block_dds(self):
        msg = SimpleNamespace(header=SimpleNamespace())
        self.nodes._JointState = Mock(return_value=msg)
        self.nodes._teleop_emergency = (time.monotonic_ns(), False)

        def check():
            self.assertEqual(msg.name, list(self.command))
            self.assertEqual(msg.position, list(self.command.values()))
            self.nodes.arm_command_pub.publish.assert_not_called()
            raise ValueError("command_deadline_missed")

        with self.assertRaisesRegex(ValueError, "command_deadline_missed"):
            self.nodes.publish_teleop_arms(self.command, before_publish=check)
        self.nodes.arm_command_pub.publish.assert_not_called()

    def test_decoded_aimdk_estop_gates_arm_commands(self):
        """用真实急停报文验证从解码到双臂下发的联锁。"""
        try:
            from aimdk.protocol.hal.state.hal_state_channel_pb2 import EmergencyStateChannel
        except ModuleNotFoundError as exc:
            if exc.name != "aimdk":
                raise
            self.skipTest("需要 A3 镜像中的 AimDK SDK 来验证急停报文")

        self.nodes._pb = {"estop": EmergencyStateChannel}
        self.nodes._stream_errors = {}
        clear = EmergencyStateChannel()
        clear.data.SetInParent()
        active = EmergencyStateChannel()
        active.data.active = True

        self.nodes._decode_emergency(SimpleNamespace(data=active.SerializeToString()))
        with self.assertRaisesRegex(ValueError, "emergency_stop_active"):
            self.nodes.publish_teleop_arms(self.command)
        self.nodes.arm_command_pub.publish.assert_not_called()

        self.nodes._decode_emergency(SimpleNamespace(data=clear.SerializeToString()))
        self.nodes.publish_teleop_arms(self.command)
        self.nodes.arm_command_pub.publish.assert_called_once()

        for payload in (EmergencyStateChannel().SerializeToString(), b"\xff"):
            with self.subTest(payload=payload):
                self.nodes._decode_emergency(SimpleNamespace(data=clear.SerializeToString()))
                self.nodes._decode_emergency(SimpleNamespace(data=payload))
                with self.assertRaisesRegex(ValueError, "estop_feedback_stale"):
                    self.nodes.publish_teleop_arms(self.command)
                self.nodes.arm_command_pub.publish.assert_called_once()


@unittest.skipUnless(importlib.util.find_spec("numpy"), "需要 A3 镜像中的 NumPy")
class A3KinematicsTest(unittest.TestCase):
    def test_real_worker_solves_both_arms_and_detects_worker_exit(self):
        from device import ARM_JOINTS, ARM_JOINT_LIMITS, _joint_limit
        from teleop_kinematics import DualArmKinematics
        from teleop_solver import ArmIKProcess

        limits = {name: _joint_limit(name, ARM_JOINT_LIMITS)
                  for names in ARM_JOINTS.values() for name in names}
        path = DRIVER_DIR / "resource" / "a3_ultra.urdf"
        model = DualArmKinematics(path, ARM_JOINTS, limits)
        worker = ArmIKProcess(path, ARM_JOINTS, limits)
        self.addCleanup(worker.close)
        worker.start()
        self.assertEqual(worker._socket.gettimeout(), .3)
        feedback, targets = {}, {}
        for side, chain in model.chains.items():
            roll = 0.3 if side == "left" else -0.3
            feedback[side] = (0.1, roll, 0.05, 0.5, 0., -0.1, 0.1)
            targets[side] = chain.forward((0.155, roll + 0.02, 0.04, 0.53, 0., -0.1, 0.13))
        with self.assertRaisesRegex(RuntimeError, "joint_feedback_out_of_limits"):
            worker.solve(1, 2, targets, {**feedback, "left": [100.] * 7})
        result = worker.solve(2, 3, targets, feedback)
        for side, chain in model.chains.items():
            self.assertEqual(len(result[side]), 7)
            for angle, expected in zip(result[side], chain.inverse(targets[side], feedback[side])):
                self.assertAlmostEqual(angle, expected, places=8)
        worker._process.terminate()
        worker._process.wait(timeout=2)
        with self.assertRaisesRegex(RuntimeError, "ik_worker_failed"):
            worker.solve(2, 4, targets, feedback)
        with self.assertRaisesRegex(RuntimeError, "ik_worker_unavailable"):
            worker.solve(2, 5, targets, feedback)
        worker.restart()
        self.assertEqual(worker.solve(3, 1, targets, feedback), result)

    def test_urdf_solves_position_and_orientation_for_both_arms(self):
        import numpy as np

        from device import ARM_JOINTS, ARM_JOINT_LIMITS, _joint_limit
        from teleop_kinematics import DualArmKinematics, _rotation_error

        limits = {name: _joint_limit(name, ARM_JOINT_LIMITS)
                  for names in ARM_JOINTS.values() for name in names}
        model = DualArmKinematics(DRIVER_DIR / "resource" / "a3_ultra.urdf", ARM_JOINTS, limits)
        for side, chain in model.chains.items():
            with self.subTest(side=side):
                roll = 0.3 if side == "left" else -0.3
                seed = (0.1, roll, 0.05, 0.5, 0., -0.1, 0.1)
                target = chain.forward((0.155, roll + 0.02, 0.04, 0.53, 0., -0.1, 0.13))
                solution = chain.inverse(target, seed)
                position, rotation = chain.forward(solution)
                self.assertLessEqual(np.linalg.norm(target[0] - position), 0.004)
                self.assertLessEqual(np.linalg.norm(_rotation_error(target[1], rotation)), 0.025)
                self.assertTrue(all(lo <= angle <= hi for angle, lo, hi in
                                    zip(solution, chain.lower, chain.upper)))

    def test_forward_alignment_uses_pico_heading(self):
        import numpy as np

        from teleop_kinematics import DualArmKinematics
        from teleop_motion import Pose

        quarter_turn = (0., 0., 2 ** -0.5, 2 ** -0.5)
        aligned = DualArmKinematics.alignment(quarter_turn)
        origin = (np.zeros(3), np.eye(3))
        position, orientation = DualArmKinematics.target(
            origin, Pose((0., 0.1, 0.), tuple(IDENTITY)), aligned,
        )
        np.testing.assert_allclose(position, (0.05, 0., 0.), atol=1e-9)
        np.testing.assert_allclose(orientation, np.eye(3), atol=1e-9)


if __name__ == "__main__":
    unittest.main()
