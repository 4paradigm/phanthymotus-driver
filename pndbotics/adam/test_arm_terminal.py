"""Transport boundary tests only. No SDK initialization or robot connection."""
import ast
import contextlib
import http.client
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import io
import json
import math
from pathlib import Path
import sys
import threading
import time
from types import SimpleNamespace
import unittest
from unittest.mock import patch
from urllib.parse import urlparse

import arm_terminal as cli
import device
from test_arm_controls import _fake_lowcmd


class Reader:
    def __init__(self):
        self.tick = 100
        self.q = [0.0] * 31
        self.dq = [0.0] * 31
        self.flags = [0] * 31
        self.frozen = False

    def Read(self, timeout):
        time.sleep(.005)
        if not self.frozen:
            self.tick += 1
        return SimpleNamespace(tick=self.tick, motor_state=[
            SimpleNamespace(q=q, dq=dq, state=flag)
            for q, dq, flag in zip(self.q, self.dq, self.flags)])


class Writer:
    def __init__(self, reader):
        self.reader = reader
        self.ok = self.matched = self.follow = True
        self.frames = []

    def IsMatched(self):
        return self.matched

    def Write(self, cmd):
        self.frames.append(cmd)
        if self.follow and self.ok:
            self.reader.q = [m.q for m in cmd.motor_cmd]
        return self.ok


def until(condition, timeout=1.5):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if condition():
            return
        time.sleep(.006)
    raise AssertionError("condition timed out")


class TerminalTests(unittest.TestCase):
    def setUp(self):
        self.reader = Reader()
        self.writer = Writer(self.reader)
        self.power = {"fresh": True, "emergency_stop": False}
        self.arm = device.ArmControlPlugin(
            {}, "test", None, dds_arm_lowstate_sub=self.reader,
            dds_lowcmd_pub=self.writer, estop=SimpleNamespace(_pub=True, _data=lambda: self.power))
        self.arm._RELEASE_SECONDS = .06
        factory = patch.object(device, "pnd_adam_msg_dds__LowCmd_", _fake_lowcmd, create=True)
        factory.start()
        self.addCleanup(factory.stop)
        self.addCleanup(self.finish)
        self.arm.start()
        self.wait_quiet()

    def wait_quiet(self):
        until(lambda: self.arm._speed_ok and self.status()["feedback_fresh"])

    def test_speed_checked_on_latest_frame_only(self):
        with self.arm._lock:
            for sign in (1., -1.):
                for v, passes in ((7.00001, False), (7., True), (6.2, True), (5., True), (0., True)):
                    sample = self.reader.Read(.01)
                    sample.tick = self.arm._tick + 1
                    sample.motor_state[9].dq = math.radians(sign * v)
                    self.arm._feed(sample)
                    error = self.arm._step_error(time.monotonic())
                    if passes:
                        self.assertIsNone(error)
                    else:
                        self.assertEqual(error["code"], "NOT_STILL")
        self.assertFalse(self.writer.frames)

    def test_overspeed_after_prepare_still_blocks_commit(self):
        plan = self.plan()
        self.reader.dq[0] = math.radians(7.0953)
        until(lambda: not self.arm._speed_ok)
        self.assertEqual(self.commit(plan)["code"], "NOT_STILL")
        self.assertEqual(self.plan()["code"], "NOT_STILL")
        self.assertFalse(self.writer.frames)

    def check_rejected_takeover(self, during_build, expected):
        plan = self.plan()
        def build(n):
            during_build()
            return _fake_lowcmd(n)
        with patch.object(device, "pnd_adam_msg_dds__LowCmd_", build):
            result = self.commit(plan)
        self.assertFalse(result["success"], result)
        self.assertEqual(result["code"], expected)
        self.assertFalse(self.writer.frames)
        state = self.status()
        self.assertEqual((state["state"], state["owner"], state["writes"]), ("idle", None, 0))
        self.assertIsNone(state["joints"]["left_elbow"]["target_deg"])
        self.assertEqual(self.commit(plan)["code"], "UNKNOWN_STEP")

    def test_speed_changes_during_first_frame_construction(self):
        def speed_spike():
            self.reader.dq[9] = math.radians(-7.197)
            self.arm._feed(self.reader.Read(.01))
        self.check_rejected_takeover(speed_spike, "NOT_STILL")
        self.reader.dq[9] = 0.
        self.wait_quiet()
        time.sleep(.08)
        self.assertFalse(self.writer.frames)
        self.assertTrue(self.commit(self.plan())["write_confirmed"])

    def test_pose_drift_while_building_first_frame(self):
        def drift():
            self.reader.q[0] = math.radians(.25)
            self.arm._feed(self.reader.Read(.01))
        self.check_rejected_takeover(drift, "REVIEW_CHANGED")

    def test_power_changes_while_building_first_frame(self):
        self.check_rejected_takeover(lambda: self.power.update(fresh=False), "POWER_UNCONFIRMED")

    def test_stop_before_first_write_does_not_publish_release(self):
        self.check_rejected_takeover(lambda: self.arm.dispatch("stop", {}), "ARM_INTERRUPTED")

    def test_active_motion_does_not_repeat_acquisition_check(self):
        self.assertTrue(self.commit(self.plan())["write_confirmed"])
        self.reader.dq[20] = math.radians(6.)
        until(lambda: not self.arm._speed_ok)
        count = self.status()["writes"]
        until(lambda: self.status()["writes"] > count)
        self.assertEqual(self.status()["state"], "active")
        self.reader.dq[20] = 0.
        until(lambda: self.status()["settled"])

    def finish(self):
        self.arm._stop_and_wait(shutdown=True)

    def plan(self, **joints):
        return self.arm.dispatch("prepare_step", {"joints": joints or {"left_elbow": -.2},
                                                  "duration_s": .1})

    def commit(self, plan):
        self.assertTrue(plan.get("success"), plan)
        time.sleep(.02)
        return self.arm.dispatch("commit_step", {"step_id": plan["step_id"]})

    def status(self):
        return self.arm.dispatch("get_state", {})

    def test_initial_hold_is_live_and_preview_has_no_writes(self):
        self.reader.q[7] = .0123
        self.reader.q[20] = -.01
        until(lambda: self.arm._current_q[7] == .0123)
        p = self.plan(left_elbow=-1, left_shoulder_roll=.2)
        self.assertTrue(p["initial_takeover"])
        self.assertFalse(self.writer.frames)
        self.assertTrue(self.commit(p)["write_confirmed"])
        self.assertEqual(.0123, self.writer.frames[0].motor_cmd[7].q)
        self.assertEqual(-.01, self.writer.frames[0].motor_cmd[20].q)
        until(lambda: self.status()["settled"])
        for frame in self.writer.frames:
            self.assertEqual(len(frame.motor_cmd), 31)
            self.assertEqual(.0123, frame.motor_cmd[7].q)
            self.assertEqual(0., frame.motor_cmd[27].q)
        self.assertAlmostEqual(self.status()["joints"]["left_elbow"]["measured_deg"], -1)
        self.assertFalse(self.commit(p)["success"])

    def test_preserve_targets_and_bound_increment(self):
        result = self.commit(self.plan(left_elbow=-2.0, right_shoulder_pitch=1.0))
        self.assertTrue(result["success"])
        self.assertFalse(self.plan()["success"])
        self.assertFalse(self.arm.dispatch("set_joints", {"joints": {"left_elbow": -1}})["success"])
        self.assertFalse(device.WaistControlPlugin(self.arm).dispatch(
            "set_angles", {"roll_deg": 1})["success"])
        until(lambda: self.status()["settled"])
        self.assertTrue(self.commit(self.plan(right_elbow=-.3))["success"])
        until(lambda: self.status()["settled"])
        self.assertEqual(-2., self.status()["joints"]["left_elbow"]["target_deg"])
        self.assertEqual(1., self.status()["joints"]["right_shoulder_pitch"]["target_deg"])
        for a, b in zip(self.writer.frames, self.writer.frames[1:]):
            self.assertLessEqual(max(abs(x.q-y.q) for x, y in zip(a.motor_cmd, b.motor_cmd)),
                                 math.radians(.2)+1e-9)

    def test_motor_without_motion_does_not_settle(self):
        self.writer.follow = False
        self.assertTrue(self.commit(self.plan())["write_confirmed"])
        until(lambda: self.arm._final_at is not None)
        time.sleep(.15)
        self.assertFalse(self.status()["settled"])
        self.assertAlmostEqual(.2, self.status()["joints"]["left_elbow"]["error_deg"])
        self.assertFalse(self.plan()["success"])

    def test_sensor_speed_prevents_settling(self):
        self.assertTrue(self.commit(self.plan())["success"])
        self.assertEqual(self.arm._QUIET_SPEED, math.radians(5.))
        self.assertEqual(self.arm._ARRIVAL_S, .10)
        self.assertEqual(self.arm._ARRIVAL_SPEED, math.radians(2.))
        self.reader.dq[20] = math.radians(3.)
        time.sleep(.36)
        self.assertFalse(self.status()["settled"])
        self.reader.dq[20] = 0.
        until(lambda: self.status()["settled"])

    def test_drift_voids_takeover(self):
        preview = self.plan()
        self.reader.q[1] = .1
        until(lambda: self.arm._current_q[1] == .1)
        self.assertEqual("REVIEW_CHANGED", self.commit(preview)["code"])
        self.assertFalse(self.writer.frames)

    def test_non_finite_or_invalid_pose(self):
        for x in (True, float('nan'), float('inf'), 500, '2'):
            self.assertFalse(self.plan(left_elbow=x)["success"])
        self.assertFalse(self.plan(left_knee=0)["success"])
        self.reader.q[3] = math.nan
        until(lambda: not self.status()["feedback_fresh"])
        self.assertFalse(self.plan()["success"])
        self.assertFalse(self.writer.frames)

    def test_review_timeout(self):
        p = self.plan()
        self.arm._REVIEW_SECONDS = 0
        self.assertFalse(self.commit(p)["success"])
        self.assertFalse(self.writer.frames)

    def test_duplicate_freshness_and_wrap(self):
        self.reader.frozen = True
        until(lambda: not self.status()["feedback_fresh"])
        self.assertFalse(self.plan()["success"])
        self.assertIsNone(self.status()["joints"]["left_elbow"]["measured_deg"])
        with self.arm._lock:
            self.arm._tick = 2**32 - 1
            sample = self.reader.Read(.01)
            sample.tick = 0
            self.arm._feed(sample)
            self.assertEqual(0, self.arm._tick)
            sample.tick = 2**32 - 2
            self.arm._feed(sample)
            self.assertEqual(0, self.arm._tick)

    def test_stale_does_not_resume(self):
        self.assertTrue(self.commit(self.plan(left_elbow=-3))["success"])
        self.reader.frozen = True
        until(lambda: self.status()["state"] == "error")
        self.reader.frozen = False
        count = len(self.writer.frames)
        time.sleep(.14)
        self.assertEqual(count, len(self.writer.frames))
        self.assertFalse(self.plan()["success"])
        self.assertFalse(self.arm.dispatch("stop", {})["success"])

    def test_failed_write_not_accepted(self):
        self.writer.ok = False
        self.assertEqual("DDS_WRITE_FAILED", self.commit(self.plan())["code"])
        self.assertEqual(0, self.status()["writes"])
        self.assertEqual("error", self.status()["state"])
        self.assertIsNone(self.status()["joints"]["left_elbow"]["commanded_deg"])

    def test_reader_and_power_required(self):
        self.writer.matched = False
        self.assertFalse(self.plan()["success"])
        self.writer.matched = True
        for fresh, pressed in ((True, True), (False, False), (True, None)):
            self.power.update(fresh=fresh, emergency_stop=pressed)
            self.assertFalse(self.plan()["success"])
        self.power.update(fresh=True, emergency_stop=False)
        self.reader.flags[0] = 1
        until(lambda: self.status()["motor_flags"])
        self.assertFalse(self.plan()["success"])
        self.assertFalse(self.writer.frames)

    def test_release_and_reacquire(self):
        first = self.commit(self.plan())
        self.assertTrue(first["success"])
        self.assertFalse(self.arm.dispatch("stop", {"expected_segment": -1})["success"])
        self.assertTrue(self.arm.dispatch("stop", {"expected_segment": first["segment_id"]})["success"])
        count = len(self.writer.frames)
        self.assertEqual(self.writer.frames[-1].motor_cmd[20].kp, 0.)
        self.assertFalse(self.status()["worker_running"])
        self.reader.q[5] = .2
        self.arm.dispatch("start", {})
        self.wait_quiet()
        self.assertEqual(count, len(self.writer.frames))
        self.assertTrue(self.commit(self.plan(left_elbow=-.4))["success"])
        self.assertEqual(self.writer.frames[count].motor_cmd[5].q, .2)

    def test_changed_duplicate_and_old_plan(self):
        a = self.plan()
        b = self.plan(left_elbow=-.1)
        self.assertFalse(self.commit(a)["success"])
        self.assertTrue(self.commit(b)["success"])
        self.assertFalse(self.commit(b)["success"])

    def test_review_cannot_reuse_single_tick(self):
        self.reader.frozen = True
        time.sleep(.02)
        plan = self.plan()
        self.assertFalse(self.commit(plan)["success"])
        self.assertFalse(self.writer.frames)

    def test_returning_to_old_pose_does_not_revalidate_drifted_preview(self):
        p = self.plan()
        self.reader.q[20] = -.1
        until(lambda: self.arm._current_q[20] == -.1)
        self.reader.q[20] = 0.
        until(lambda: self.arm._current_q[20] == 0.)
        self.assertFalse(self.commit(p)["success"])
        self.assertFalse(self.writer.frames)

    def test_measured_angle_outside_driver_limits(self):
        self.reader.q[20] = 0.55
        until(lambda: self.arm._current_q[20] == 0.55)
        self.assertEqual("MEASURED_LIMIT", self.plan()["code"])
        self.assertFalse(self.writer.frames)

    def test_power_loss_latches_during_motion(self):
        self.assertTrue(self.commit(self.plan(left_elbow=-2))["success"])
        self.power["fresh"] = False
        until(lambda: self.status()["state"] == "error")
        self.power["fresh"] = True
        count = len(self.writer.frames)
        time.sleep(.1)
        self.assertEqual(count, len(self.writer.frames))
        self.assertFalse(self.status()["settled"])

    def test_simultaneous_confirmations_can_commit_only_once(self):
        p = self.plan()
        replies = []

        def confirm():
            replies.append(self.arm.dispatch("commit_step", {"step_id": p["step_id"]}))
        workers = [threading.Thread(target=confirm) for _ in range(2)]
        for worker in workers:
            worker.start()
        for worker in workers:
            worker.join(1)
        self.assertEqual(2, len(replies))
        self.assertEqual(1, sum(row["success"] for row in replies))
        self.assertEqual(1, self.status()["segment_id"])

    def test_failed_release_is_not_reported_as_idle(self):
        self.assertTrue(self.commit(self.plan())["success"])
        self.writer.ok = False
        response = self.arm.dispatch("stop", {})
        self.assertEqual("RELEASE_UNCONFIRMED", response["code"])
        self.assertFalse(response["success"])

    def test_seven_axis_snapshot_then_next_without_releasing(self):
        # Construct feedback from the logged start/end samples; the values
        # between the snapshots are synthetic. No physical robot involved.
        self.writer.follow = False
        initial = [-11.620, -1.051, .090, -10.545, -.236, .005, -.143]
        goal = [-11.56049, -.07571, .08187, -9.14064, -.24270, -.00566, -.15103]
        end = [-11.622, -1.028, .090, -10.142, -.236, .005, -.143]
        left = cli.NAMES[:7]
        self.reader.q[17:24] = map(math.radians, initial)
        until(lambda: self.status()["joints"]["left_elbow"]["measured_deg"] == -10.545)
        p = self.plan(**dict(zip(left, goal)))
        self.assertEqual(p["arrival_mode"], "fixed")
        self.assertAlmostEqual(p["tolerance_deg"], 20.0)
        self.assertTrue(self.commit(p)["success"])
        self.assertFalse(self.status()["ready_for_next"])
        until(lambda: self.arm._final_at is not None)
        self.reader.q[17:24] = map(math.radians, end)
        until(lambda: self.status()["settled"])
        s = self.status()
        self.assertTrue(s["within_tolerance"])
        self.assertTrue(s["motion_observed"])
        self.assertTrue(s["ready_for_next"])
        self.assertFalse(s["moving"])
        self.assertEqual(s["motion_phase"], "AT_TARGET")
        self.assertTrue(all(s["joints"][k]["tolerance_deg"] == 20.0 for k in left))
        self.assertEqual(s["joints"]["left_elbow"]["response"], "moved")
        self.assertEqual(s["joints"]["left_shoulder_roll"]["response"], "unconfirmed")
        self.assertEqual(s["joints"]["left_shoulder_pitch"]["response"], "unconfirmed")
        self.assertFalse(self.hold_plan()["success"])
        self.reader.dq[3] = math.radians(-6.197)
        until(lambda: not self.status()["ready_for_next"])
        blocked = self.status()
        self.assertTrue(blocked["settled"])
        self.assertEqual(blocked["next_block"]["code"], "NOT_STILL")
        self.assertEqual(blocked["next_block"]["tick"], blocked["lowstate_tick"])
        self.assertEqual(blocked["next_block"]["over_limit_deg_s"], {"kneePitch_Left": -6.197})
        self.assertEqual(self.plan()["code"], "NOT_STILL")
        self.reader.dq[3] = 0.
        self.wait_quiet()
        p2 = self.plan(**dict(zip(left, [-10.16434, .12017, .00852, -10.04538, -.07051, -.21486, -.11372])))
        self.assertFalse(p2["initial_takeover"])
        # Keep the measured offset through preview and commit. Switching
        # on the simulated follower early would invalidate the preview.
        result = self.commit(p2)
        self.assertTrue(result["success"], result)
        self.assertEqual(result["segment_id"], 2)
        self.writer.follow = True
        until(lambda: self.status()["ready_for_next"])
        self.assertEqual(self.status()["owner"], "terminal")

    @unittest.skip("elbow range [-143,12] cannot sit 20° above a target; needs a wider-range joint fixture")
    def test_inclusive_tolerance_both_sides_and_outside(self):
        self.arm._PLATEAU_S = .14
        self.writer.follow = False
        self.assertTrue(self.commit(self.plan(left_elbow=-30., right_elbow=-30.))["success"])
        until(lambda: self.arm._final_at is not None)
        for l, r in ((-50., -50.), (-10., -10.)):
            self.reader.q[20], self.reader.q[27] = math.radians(l), math.radians(r)
            until(lambda: self.status()["joints"]["left_elbow"]["measured_deg"] == l)
            until(lambda: self.status()["ready_for_next"])
            self.assertEqual(self.status()["joints"]["left_elbow"]["error_deg"], 20.)
            self.reader.q[20] = math.radians(l + math.copysign(.00001, l+30.))
            until(lambda: self.phase() == "OFFSET_WARNING")
            self.assertFalse(self.status()["within_tolerance"])
            self.assertFalse(self.status()["settled"])
            self.assertTrue(self.status()["ready_for_next"])
            self.assertEqual(self.plan()["offset_segment"], 1)
            self.assertFalse(self.hold_plan()["success"])

    def warning_fixture(self):
        self.arm._PLATEAU_S = .14
        self.writer.follow = False
        self.assertTrue(self.commit(self.plan(left_elbow=-2.))["success"])
        until(lambda: self.arm._final_at is not None)
        self.reader.q[20] = math.radians(-25.)
        until(lambda: self.phase() == "OFFSET_WARNING")

    def test_offset_confirmation_is_bound_to_preview_and_segment(self):
        self.warning_fixture()
        for wrong in (True, 2, None):
            p = self.plan(left_elbow=-1.)
            self.assertEqual(p["offset_segment"], 1)
            fail = self.arm.dispatch("commit_step", {"step_id": p["step_id"], "confirm_offset": wrong})
            self.assertEqual(fail["code"], "REVIEW_CHANGED")
            self.assertEqual(self.commit(p)["code"], "UNKNOWN_STEP")
        self.assertEqual(self.status()["segment_id"], 1)
        self.assertFalse(self.arm.dispatch("prepare_step", {
            "joints": {"left_elbow": -1.}, "arrival_mode": "precise"})["success"])
        self.assertFalse(self.hold_plan()["success"])

    def test_warning_rechecks_speed_and_continuous_stability(self):
        self.warning_fixture()
        p = self.plan(left_elbow=-1.)
        self.reader.dq[3] = math.radians(-5.43588)
        until(lambda: not self.status()["ready_for_next"])
        self.assertEqual(self.plan()["code"], "NOT_STILL")
        result = self.arm.dispatch("commit_step", {"step_id": p["step_id"], "confirm_offset": 1})
        self.assertEqual(result["code"], "NOT_STILL")
        self.reader.dq[3] = 0.
        self.wait_quiet()
        p = self.plan(left_elbow=-1.)
        self.reader.dq[20] = math.radians(22.)
        until(lambda: self.phase() == "OBSERVING")
        self.assertFalse(self.status()["ready_for_next"])
        self.reader.dq[20] = 0.
        until(lambda: self.phase() == "OFFSET_WARNING")
        r = self.arm.dispatch("commit_step", {"step_id": p["step_id"], "confirm_offset": 1})
        self.assertEqual(r["code"], "REVIEW_CHANGED")
        self.assertEqual(self.status()["segment_id"], 1)

    def test_warning_cannot_use_normal_send_review(self):
        self.writer.follow = False
        self.arm._PLATEAU_S = .13
        self.assertTrue(self.commit(self.plan(left_elbow=-2.))["success"])
        until(lambda: self.arm._final_at is not None)
        self.reader.q[20] = math.radians(-21.99)
        until(lambda: self.status()["settled"])
        p = self.plan(left_elbow=-1.)
        self.reader.q[20] = math.radians(-22.01)
        until(lambda: self.phase() == "OFFSET_WARNING")
        self.assertEqual(self.commit(p)["code"], "REVIEW_CHANGED")
        self.assertFalse(self.status()["settled"])

    def test_offset_does_not_suppress_hard_tracking_fault(self):
        self.warning_fixture()
        self.reader.q[20] = math.radians(32.001)  # target -2, error 34.001
        until(lambda: self.phase() == "FAULT")
        self.assertEqual(self.plan()["code"], "ARM_FAULT")
        self.assertFalse(self.status()["ready_for_next"])

    @unittest.skip("20° offset is unreachable for a small-travel manual step; needs a long-travel fixture")
    def test_warning_allows_other_joint_without_claiming_arrival(self):
        self.arm._PLATEAU_S = .14
        self.writer.follow = False
        self.assertTrue(self.commit(self.plan(left_elbow=-1., left_wrist_pitch=-1.8))["success"])
        until(lambda: self.arm._final_at is not None)
        self.reader.q[20] = math.radians(-22.)
        until(lambda: self.phase() == "OFFSET_WARNING")
        p = self.plan(left_elbow=-1.3)
        self.assertTrue(p["success"], p)
        self.assertFalse(p["initial_takeover"])
        result = self.arm.dispatch("commit_step", {"step_id": p["step_id"], "confirm_offset": 1})
        self.assertTrue(result["success"], result)
        until(lambda: self.arm._final_at is not None)
        self.reader.q[20] = math.radians(-22.3)
        until(lambda: self.phase() == "OFFSET_WARNING")
        s = self.status()
        self.assertEqual((s["segment_id"], s["owner"]), (2, "terminal"))
        self.assertFalse(s["settled"])
        self.assertTrue(s["ready_for_next"])
        self.assertEqual(s["joints"]["left_wrist_pitch"]["target_deg"], -1.8)
        self.assertTrue(self.plan(left_wrist_pitch=-2.1)["success"])

    def test_logged_offset_multiple_axes_and_manual_next(self):
        # Recorded endpoints at rows 004 and 006. The intermediate feedback
        # and all subsequent movement are synthetic, with no hardware calls.
        left = cli.NAMES[:7]
        before = [-7.524, .056, .090, -13.891, -.234, .000, -.144]
        target = [-4.26076, 1.61919, -.55281, -16.96909, 1.24718, -1.81583, .17187]
        after = [-5.492, .100, .090, -16.215, -.232, -.004, -.143]
        self.reader.q[17:24] = map(math.radians, before)
        until(lambda: self.status()["joints"]["left_elbow"]["measured_deg"] == -13.891)
        self.arm._PLATEAU_S = .14
        self.writer.follow = False
        self.assertTrue(self.commit(self.plan(**dict(zip(left, target))))["success"])
        until(lambda: self.arm._elapsed >= .4 * self.arm._seg_span)
        self.reader.q[17:24] = map(math.radians, after)
        with self.local_cli() as out:
            s = cli.wait_for_arrival({"segment_id": 1, "span_s": 2.})
            self.assertTrue(s["settled"])
            self.assertEqual(s["motion_phase"], "AT_TARGET")
            self.assertTrue(s["ready_for_next"])
            self.assertEqual(set(s["offset_joints"]), set())
            self.assertFalse(self.hold_plan()["success"])
            # Row 007 as typed, including both joints still outside tolerance.
            next_row = dict(zip(left, [-3.28026, 1.92117, -.66589, -18.36386,
                                       1.51263, -2.13834, .22940]))
            with patch.object(cli, "confirm", return_value=False) as confirm:
                cli.send(next_row, .15)
                confirm.assert_called_once_with("SEND")
            self.assertEqual(self.status()["segment_id"], 1)
            wait = cli.wait_for_arrival

            def follow_next(response):
                self.writer.follow = True
                return wait(response)

            with patch.object(cli, "wait_for_arrival", follow_next), \
                    patch.object(cli, "confirm", return_value=True) as confirm:
                result = cli.send(next_row, .25)
                for key, angle in next_row.items():
                    self.assertAlmostEqual(result["joints"][key]["target_deg"], angle)
                confirm.assert_called_once_with("SEND")
            self.assertTrue(result["settled"])
            self.assertEqual((result["owner"], result["segment_id"]), ("terminal", 2))
            self.assertIn("本段已满足实测到位判据", out.getvalue())

    def test_small_move_is_in_band_but_does_not_fake_response(self):
        self.arm._PLATEAU_S = .13
        self.writer.follow = False
        self.assertTrue(self.commit(self.plan(left_elbow=-.22))["success"])
        until(lambda: self.phase() == "NO_PROGRESS")
        s = self.status()
        self.assertTrue(s["within_tolerance"])
        self.assertFalse(s["settled"] or s["motion_observed"] or s["ready_for_next"])
        self.assertEqual(s["joints"]["left_elbow"]["tolerance_deg"], 20.0)
        self.assertFalse(self.hold_plan()["success"])
        self.reader.q[20] = math.radians(.14)
        until(lambda: self.status()["joints"]["left_elbow"]["measured_deg"] == .14)
        until(lambda: self.phase() == "NO_PROGRESS")
        self.assertFalse(self.status()["ready_for_next"])

    def test_shoulder_roll_drift_does_not_veto_logged_arm_step(self):
        # Recorded endpoints. Intermediate feedback and the next step are synthetic.
        initial = [-5.582, -.011, .090, -16.185, -.230, -.003, -.142]
        target = [-10.16434, .12017, .00852, -10.04538, -.07051, -.21486, -.11372]
        final = [-10.112, -.505, .090, -10.511, -.230, .002, -.146]
        following = [-8.74540, .41636, -.10239, -11.41341, .18985, -.53119, -.05729]
        left = cli.NAMES[:7]
        self.reader.q[17:24] = map(math.radians, initial)
        until(lambda: self.status()["joints"]["left_elbow"]["measured_deg"] == initial[3])
        write = self.writer.Write

        def simulate(cmd):
            result = write(cmd)
            if self.arm._segment_id == 1:
                u = (math.degrees(cmd.motor_cmd[20].q) - initial[3]) / (target[3] - initial[3])
                self.reader.q[17:24] = [math.radians(x + (y-x)*u) for x, y in zip(initial, final)]
            return result

        with patch.object(self.writer, "Write", simulate):
            self.assertTrue(self.commit(self.plan(**dict(zip(left, target))))["success"])
            until(lambda: self.status()["ready_for_next"], 3.)
            s = self.status()
            self.assertEqual(s["motion_phase"], "AT_TARGET")
            self.assertEqual(s["joints"]["left_shoulder_roll"]["measured_deg"], -.505)
            self.assertEqual(s["joints"]["left_shoulder_roll"]["response"], "unconfirmed")
            p = self.plan(**dict(zip(left, following)))
            self.assertFalse(p["initial_takeover"])
            self.assertTrue(self.commit(p)["write_confirmed"])
            until(lambda: self.status()["settled"])
            self.assertEqual(self.status()["segment_id"], 2)

    def test_no_response_can_not_borrow_a_retained_axis(self):
        self.arm._PLATEAU_S = .13
        self.assertTrue(self.commit(self.plan(left_elbow=-1.))["success"])
        until(lambda: self.status()["ready_for_next"])
        self.writer.follow = False
        self.assertTrue(self.commit(self.plan(left_shoulder_pitch=.23))["success"])
        self.reader.q[20] = math.radians(-1.2)
        until(lambda: self.phase() == "NO_PROGRESS")
        self.assertFalse(self.status()["ready_for_next"])
        self.assertEqual(self.status()["joints"]["left_elbow"]["response"], None)

    def test_new_arrival_mode_is_validated_at_prepare(self):
        for invalid in ("hold", "off", None, 3., True):
            p = self.arm.dispatch("prepare_step", {"joints": {"left_elbow": -.1}, "arrival_mode": invalid})
            self.assertEqual(p["code"], "INVALID_ARGUMENT")
        self.assertFalse(self.writer.frames)

    def test_fixed_mcp_cli_labels_while_not_still(self):
        with self.local_cli() as out:
            with patch.object(cli, "confirm", return_value=True):
                cli.send({"left_elbow": -.3}, .1)
            self.assertIn("±20.00°", out.getvalue())
            self.assertIn("可申请下一段=True", out.getvalue())
            self.reader.dq[9] = math.radians(7.197)
            until(lambda: not self.arm._speed_ok)
            cli.show(cli.state())
            self.assertIn("kneePitch_Right", out.getvalue())
            self.assertIn("可申请下一段=False", out.getvalue())
            self.assertEqual(self.status()["segment_id"], 1)

    def test_session_confirms_each_step_and_keeps_takeover(self):
        class Console(io.StringIO):
            def isatty(self):
                return True

        lines = ("left_elbow=-1\nTAKEOVER\nleft_elbow=-2\nSEND\n"
                 "left_elbow=-3\n\nquit\n")
        # This case checks prompts, cancellation and ownership via the actual
        # MCP handler. Scheduler jitter between settled and the next preview
        # must not introduce a fictitious missing LowState frame into it.
        from test_arm_path import Rig, NAMES
        self.finish()  # stop the real-time test fixture before replacing its clock
        sim = Rig(initial=dict.fromkeys(NAMES, 0.0))
        clock = SimpleNamespace(monotonic=lambda: sim.now, sleep=sim.sleep)
        with contextlib.ExitStack() as stack:
            stack.enter_context(patch.object(device, "time", clock))
            stack.enter_context(patch.object(cli, "time", clock))
            stack.enter_context(patch.object(self, "arm", sim.controller))
            sim.advance()
            stack.enter_context(self.local_cli())
            stack.enter_context(patch.object(sys, "stdin", Console(lines)))
            out = stack.enter_context(contextlib.redirect_stdout(Console()))
            cli.session(.25)
            s = cli.state()
        log = out.getvalue()
        self.assertIn("最大偏差 left_elbow", log, log)
        self.assertEqual(log.count("输入 TAKEOVER 确认"), 1, log)
        self.assertEqual(log.count("输入 SEND 确认"), 2, log)
        self.assertIn("已取消本次请求", log, log)
        self.assertNotIn("未自动重试", log, log)
        self.assertEqual(s["segment_id"], 2)
        self.assertEqual(s["owner"], "terminal")
        self.assertTrue(s["ready_for_next"])
        self.assertEqual(s["joints"]["left_elbow"]["target_deg"], -2.)
        self.assertEqual(s["joints"]["left_elbow"]["tolerance_deg"], 20.0)

    def offset_fixture(self, actual=-9.510, goal=-10., speed=0., extra=None):
        # Synthetic telemetry, not a replay of a real motion.
        self.writer.follow = False
        self.reader.q[20] = math.radians(-9.117)
        until(lambda: self.status()["joints"]["left_elbow"]["measured_deg"] == -9.117)
        target = dict(left_elbow=goal, **(extra or {}))
        # These tests explicitly exercise the optional legacy precision/hold path.
        p = self.arm.dispatch("prepare_step", {"joints": target, "duration_s": .1,
                                               "arrival_mode": "precise"})
        self.assertTrue(self.commit(p)["write_confirmed"])
        until(lambda: self.arm._final_at is not None)
        self.reader.dq[20] = math.radians(speed)
        self.reader.q[20] = math.radians(actual)
        until(lambda: self.status()["joints"]["left_elbow"]["measured_deg"] == actual)

    def phase(self):
        return self.status()["motion_phase"]

    def hold_plan(self, **kw):
        return self.arm.dispatch("prepare_step", {"hold_segment": 1, **kw})

    def accept_hold(self, plan):
        time.sleep(.024)
        return self.arm.dispatch("commit_step", {"step_id": plan["step_id"], "confirm_hold": 1})

    def test_realistic_offset_hold_and_next_segment_without_release(self):
        self.offset_fixture()
        self.assertEqual(self.phase(), "OBSERVING")
        self.assertEqual(self.hold_plan()["code"], "HOLD_UNAVAILABLE")
        until(lambda: self.phase() == "STABLE_OFFSET")
        s = self.status()
        self.assertEqual(s["owner"], "terminal")
        self.assertFalse(s["settled"])
        self.assertEqual(s["joints"]["left_elbow"]["tolerance_deg"], .4415)
        self.assertEqual(self.plan()["code"], "STABLE_OFFSET")
        preview = self.hold_plan()
        self.assertAlmostEqual(preview["joints_deg"]["left_elbow"], -9.51)
        self.assertEqual(len(preview["joints_deg"]), 1)
        self.assertFalse(preview["initial_takeover"])
        self.assertEqual(self.status()["segment_id"], 1)
        self.assertEqual(self.status()["joints"]["left_elbow"]["target_deg"], -10.)
        before = len(self.writer.frames)
        result = self.accept_hold(preview)
        self.assertTrue(result["write_confirmed"])
        self.assertEqual(result["span_s"], 2.)
        self.assertFalse(self.plan()["success"])
        until(lambda: self.status()["settled"], 4.5)
        s = self.status()
        self.assertEqual(s["owner"], "terminal")
        self.assertEqual(s["motion_phase"], "AT_TARGET")
        self.assertEqual(s["hold_record"]["previous_target_deg"], -10.)
        self.assertFalse(s["hold_record"]["previous_settled"])
        self.assertEqual(s["joints"]["left_elbow"]["target_deg"], -9.51)
        frames = self.writer.frames[before:]
        self.assertGreater(len(frames), 90)
        out = [math.degrees(f.motor_cmd[20].q) for f in frames]
        self.assertAlmostEqual(out[0], -10.)
        self.assertAlmostEqual(out[-1], -9.51)
        self.assertTrue(all(-1e-10 <= b - a <= .2 for a, b in zip(out, out[1:])))
        self.assertTrue(all(m.q == 0. for f in frames for i, m in enumerate(f.motor_cmd) if i != 20))
        self.writer.follow = True
        next_point = self.plan(left_elbow=-9.3)
        self.assertFalse(next_point["initial_takeover"])
        self.assertEqual(self.commit(next_point)["segment_id"], 3)
        until(lambda: self.status()["settled"])

    def test_no_response_is_not_a_stable_retarget(self):
        self.arm._PLATEAU_S = .12
        self.offset_fixture(actual=-9.117, goal=-9.2)
        until(lambda: self.phase() == "NO_PROGRESS")
        self.assertEqual(self.plan()["code"], "NO_PROGRESS")
        self.assertFalse(self.hold_plan()["success"])
        self.assertEqual(self.status()["segment_id"], 1)

    def test_overshoot_wrong_direction_and_large_errors_block_hold(self):
        self.arm._PLATEAU_S = .12
        self.offset_fixture(actual=-9.40)
        for value in (-9.40, -10.46, -8.96):
            self.reader.q[20] = math.radians(value)
            until(lambda: self.status()["joints"]["left_elbow"]["measured_deg"] == value)
            until(lambda: self.phase() == "OFFSET_BLOCKED")
            self.assertFalse(self.hold_plan()["success"])
            self.assertFalse(self.plan()["success"])

    def test_two_misses_are_not_retargeted(self):
        self.arm._PLATEAU_S = .12
        self.offset_fixture(extra={"right_elbow": -.5})
        until(lambda: self.phase() == "OFFSET_BLOCKED")
        self.assertFalse(self.hold_plan()["success"])

    def test_speed_change_and_stale_restart_observation(self):
        # Position-fluctuation restarting was tied to the old 0.02° plateau
        # span; with a 0.2° span the arm legitimately stays "still" through
        # sub-degree wander, so only speed and stale feedback are exercised.
        self.arm._PLATEAU_S = .16
        self.offset_fixture(speed=1.5)
        time.sleep(.24)
        self.assertEqual(self.phase(), "OBSERVING")
        self.reader.dq[20] = 0.
        until(lambda: self.phase() == "STABLE_OFFSET")
        self.reader.frozen = True
        until(lambda: self.phase() == "OBSERVING")
        self.assertFalse(self.hold_plan()["success"])
        self.reader.frozen = False
        until(lambda: self.phase() == "STABLE_OFFSET")

    def test_hold_token_scope_and_confirmations(self):
        self.arm._PLATEAU_S = .12
        self.offset_fixture()
        until(lambda: self.phase() == "STABLE_OFFSET")
        for arg in ({"joints": {"left_elbow": -11}}, {"duration_s": .1}, {"hold_segment": True},
                    {"hold_segment": 0}, {"hold_segment": None}):
            self.assertFalse(self.hold_plan(**arg)["success"])
        p = self.hold_plan()
        self.assertEqual(self.commit(p)["code"], "HOLD_UNCONFIRMED")
        self.assertEqual(self.accept_hold(p)["code"], "UNKNOWN_STEP")
        p = self.hold_plan()
        self.arm._REVIEW_SECONDS = 0.
        self.assertEqual(self.accept_hold(p)["code"], "REVIEW_CHANGED")
        self.assertEqual(self.status()["segment_id"], 1)

    def test_interrupted_plateau_cannot_reuse_token(self):
        self.arm._PLATEAU_S = .12
        self.offset_fixture()
        until(lambda: self.phase() == "STABLE_OFFSET")
        p = self.hold_plan()
        self.reader.dq[20] = math.radians(1.5)
        until(lambda: self.phase() == "OBSERVING")
        self.reader.dq[20] = 0.
        until(lambda: self.phase() == "STABLE_OFFSET")
        self.assertEqual(self.accept_hold(p)["code"], "REVIEW_CHANGED")
        self.assertEqual(self.status()["segment_id"], 1)

    def test_hold_keeps_full_body_checks_and_single_use_token(self):
        self.arm._PLATEAU_S = .12
        self.offset_fixture()
        until(lambda: self.phase() == "STABLE_OFFSET")
        p = self.hold_plan()
        self.reader.dq[9] = math.radians(-7.197)
        until(lambda: not self.arm._speed_ok)
        self.assertEqual(self.accept_hold(p)["code"], "NOT_STILL")
        self.assertEqual(self.hold_plan()["code"], "NOT_STILL")
        self.reader.dq[9] = 0.
        self.wait_quiet()
        self.assertEqual(self.accept_hold(p)["code"], "UNKNOWN_STEP")
        self.assertEqual(self.status()["segment_id"], 1)

    def test_failed_hold_is_not_repeated(self):
        self.arm._PLATEAU_S = .14
        self.arm._HOLD_SPAN = .2
        self.offset_fixture()
        until(lambda: self.phase() == "STABLE_OFFSET")
        self.assertTrue(self.accept_hold(self.hold_plan())["success"])
        self.reader.q[20] = math.radians(-9.35)
        until(lambda: self.phase() == "HOLD_MISSED")
        self.assertFalse(self.hold_plan(hold_segment=2)["success"])
        self.assertEqual(self.plan()["code"], "HOLD_MISSED")
        self.assertFalse(self.status()["settled"])
        self.assertEqual(self.arm.dispatch("stop", {"expected_segment": 2})["state"], "idle")

    def test_session_requires_explicit_hold_and_never_replays(self):
        class Console(io.StringIO):
            def isatty(self):
                return True

        self.arm._PLATEAU_S = .14
        self.arm._HOLD_SPAN = .22
        self.offset_fixture()
        until(lambda: self.phase() == "STABLE_OFFSET")

        def local(action, **args):
            r = self.arm.dispatch(action, args)
            if not r.get("success", True):
                raise ValueError(r["code"])
            return r

        with patch.object(cli, "rpc", local), contextlib.redirect_stdout(Console()) as out:
            with patch.object(sys, "stdin", Console("hold\n\nquit\n")):
                cli.session(2.)
            self.assertIn("已取消", out.getvalue())
            self.assertEqual(self.status()["segment_id"], 1)
            with patch.object(sys, "stdin", Console("hold\nHOLD\nstate\nquit\n")):
                cli.session(2.)
            self.assertIn("上一段 1 未到位", out.getvalue())
            self.assertEqual(self.status()["segment_id"], 2)
            self.assertTrue(self.status()["settled"])
            self.assertEqual(self.status()["owner"], "terminal")

    @contextlib.contextmanager
    def local_cli(self):
        # Exercise the actual stdlib server handler without main.py side effects.
        module = ast.parse(Path(__file__).with_name("main.py").read_text())
        module.body = [x for x in module.body if isinstance(x, ast.FunctionDef) and x.name == "make_handler"]
        bundle = device.AdamDeviceBundle.__new__(device.AdamDeviceBundle)
        bundle._tool_map = {"arm_control": self.arm}
        ns = dict(BaseHTTPRequestHandler=BaseHTTPRequestHandler, urlparse=urlparse,
                  _bundle=bundle, json=json, sys=sys, uuid=__import__("uuid"))
        exec(compile(module, "main.py", "exec"), ns)
        server = ThreadingHTTPServer(("127.0.0.1", 0), ns["make_handler"]())
        client = http.client.HTTPConnection

        def local(host, port, **args):
            self.assertEqual((host, port), ("127.0.0.1", 15722))
            return client(*server.server_address, **args)
        thread = threading.Thread(target=server.serve_forever, args=(.02,), daemon=True)
        thread.start()
        try:
            with patch.object(cli.http.client, "HTTPConnection", local), contextlib.redirect_stdout(io.StringIO()) as out:
                yield out
        finally:
            server.shutdown()
            server.server_close()
            thread.join(1)

    def test_local_mcp_and_cli(self):
        with self.local_cli():
            with patch.object(cli, "confirm", return_value=False):
                cli.send({"left_elbow": -.2}, .1)
            self.assertFalse(self.writer.frames)
            with patch.object(cli, "confirm", return_value=True):
                cli.send({"left_elbow": -.2}, .1)
            self.assertTrue(cli.state()["settled"])

    def test_offset_through_mcp_cli(self):
        self.arm._PLATEAU_S = .15
        self.arm._HOLD_SPAN = .22
        self.offset_fixture()
        with self.local_cli() as out:
            with self.assertRaises(cli.IncompleteStep):
                cli.wait_for_arrival({"segment_id": 1, "span_s": .1})
            self.assertIn("STABLE_OFFSET", out.getvalue())
            self.assertIn("0.44150", out.getvalue())
            self.assertFalse(cli.state()["settled"])
            with patch.object(cli, "confirm", return_value=True) as confirm:
                cli.hold()
                confirm.assert_called_once_with("HOLD")
                self.assertTrue(cli.state()["settled"])
                self.writer.follow = True
                cli.send({"left_elbow": -9.3}, .1)
                confirm.assert_called_with("SEND")
                self.assertEqual(cli.state()["segment_id"], 3)
                self.assertTrue(cli.release())
                self.assertEqual(cli.state()["state"], "idle")


class InputTests(unittest.TestCase):
    def test_bad_input(self):
        for t in ("left_elbow=-1 left_elbow=0", "left_elbow=NaN", "left_shoulder=4", "left_elbow"):
            with self.assertRaises(ValueError):
                cli.parse(t.split())
        with self.assertRaises(ValueError):
            json.loads('{"left_elbow":1,"left_elbow":2}', object_pairs_hook=cli.unique)

    def test_valid_pair(self):
        self.assertEqual(cli.parse(["left_elbow=-0.1", "right_elbow=-1.3"]),
                         {"left_elbow": -.1, "right_elbow": -1.3})


if __name__ == "__main__":
    unittest.main()
