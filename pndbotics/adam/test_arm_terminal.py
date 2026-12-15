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
                for v, passes in ((5.00001, False), (5., True), (6.2, False), (0., True)):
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
        self.reader.dq[0] = math.radians(5.0953)
        until(lambda: not self.arm._speed_ok)
        self.assertEqual(self.commit(plan)["code"], "NOT_STILL")
        self.assertEqual(self.plan()["code"], "NOT_STILL")
        self.assertFalse(self.writer.frames)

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

    def test_local_mcp_and_cli(self):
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
            with patch.object(cli.http.client, "HTTPConnection", local), contextlib.redirect_stdout(io.StringIO()):
                with patch.object(cli, "confirm", return_value=False):
                    cli.send({"left_elbow": -.2}, .1)
                self.assertFalse(self.writer.frames)
                with patch.object(cli, "confirm", return_value=True):
                    cli.send({"left_elbow": -.2}, .1)
                self.assertTrue(cli.state()["settled"])
        finally:
            server.shutdown()
            server.server_close()
            thread.join(1)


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
