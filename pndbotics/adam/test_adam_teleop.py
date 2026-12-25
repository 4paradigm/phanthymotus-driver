"""Deterministic software tests. No DDS, ROS graph, SSH or physical outputs."""

import json
import math
import os
import sys
import threading
import time
import unittest
from collections import deque
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import Mock, patch

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1]))
sys.path.insert(0, str(HERE))
import numpy as np
import yaml
import device
from common import teleop_contract as wire
from teleop_control import TeleopControl
from adam_teleop_motion import Motion, SIDES, SLICES, rotvec, rotation
from common.control.rotation import rot_to_quat_xyzw


def packet(n):
    return NS(motor_cmd=[NS() for _ in range(n)])


def pose(x, keys, names, grip, trigger):
    return dict(
        position=[x, 0.0, 0.0],
        orientation_xyzw=[0.0, 0.0, 0.0, 1.0],
        tracked=True,
        controls={"buttons": {key: {"available": True, "pressed": key in keys} for key in names}},
        grip=grip,
        trigger=trigger,
    )


@unittest.skipUnless(os.environ.get("ADAM_PRO_MJCF"), "optional vendor MuJoCo model")
class ManufacturerModel(unittest.TestCase):
    def test_torso_frame_kinematics(self):
        import mujoco as mj
        from adam_teleop_motion import ARM_NAMES, Chain

        model = mj.MjModel.from_xml_path(os.environ["ADAM_PRO_MJCF"])
        data = mj.MjData(model)
        torso = model.body("torso").id
        rng = np.random.default_rng(1001)
        for i, side in enumerate(("Left", "Right")):
            chain = Chain((1, -1)[i])
            names = ARM_NAMES[7 * i : 7 * i + 7]
            wrist = model.body("wristRoll" + side).id
            columns = [model.joint(name).dofadr[0] for name in names]
            for _ in range(100):
                q = rng.uniform(chain.lo, chain.hi)
                for name, angle in zip(names, q):
                    data.joint(name).qpos[0] = angle
                mj.mj_kinematics(model, data)
                mj.mj_comPos(model, data)
                jp, jr = np.zeros((2, 3, model.nv))
                mj.mj_jac(model, data, jp, jr, data.xpos[wrist], wrist)
                axes = data.xmat[torso].reshape(3, 3).T
                p, rot, jac = chain.fk(q)
                np.testing.assert_allclose(
                    p, axes @ (data.xpos[wrist] - data.xpos[torso]), atol=1e-10, rtol=0
                )
                np.testing.assert_allclose(rot, axes @ data.xmat[wrist].reshape(3, 3), atol=1e-10, rtol=0)
                expected = np.vstack([axes @ jp, axes @ jr])[:, columns]
                np.testing.assert_allclose(jac, expected, atol=1e-10, rtol=0)


class LivePath(unittest.TestCase):
    def setUp(self):
        self.addCleanup(sys.setswitchinterval, sys.getswitchinterval())
        self.time = 5_000_000_000
        self.seq = 0
        self.q = np.array([0.0] * 17 + [-0.05, 0.0, 0.0, -0.16, 0.0, 0.0, 0.0] * 2)
        self.pub = Mock()
        self.pub.Write.return_value = True
        self.arm = device.ArmControlPlugin({}, "", None, dds_lowcmd_pub=self.pub)
        self.arm._state_ready.set()
        self.arm._hold_q = self.q.tolist()
        timer = patch.object(device, "time", Mock(wraps=time))
        timer.start().monotonic.side_effect = lambda: self.time / 1e9
        self.addCleanup(timer.stop)
        self.arm.start = Mock()
        self.node = Mock()
        self.state = Mock()
        self.state.feedback_history.return_value = None
        self.state.servo_feedback.side_effect = lambda: (self.node.state, self.node.stamp / 1e9)
        factory = patch.object(device, "pnd_adam_msg_dds__LowCmd_", packet, create=True)
        factory.start()
        self.addCleanup(factory.stop)
        self.power = Mock()
        self.power.power_ready.return_value = True
        self.hand = device.HandPlugin({"hand_type": "adam_client"}, "", None, state_cache=Mock())
        self.hand._publisher_available = self.hand._publisher_matched = Mock(return_value=True)
        self.hand._get_state = Mock(return_value={"fresh": True, "position": self.hand._open_positions})
        self.hand._send_hand_cmd = Mock(return_value=True)
        self.link = Mock()
        boot = patch.object(wire, "host_clock_id", return_value="synthetic-host")
        boot.start()
        self.addCleanup(boot.stop)
        self.card = TeleopControl(
            Mock(),
            self.arm,
            self.hand,
            self.state,
            self.power,
            link_factory=self.link,
            clock=lambda: self.time,
        )
        self.sample()

    def sample(self, dq=0.0):
        self.node.stamp = self.time
        self.node.state = NS(
            tick=self.time // 1_000_000, motor_state=[NS(state=0, q=x, dq=dq) for x in self.q]
        )

    def connect(self, cap=0, **cfg):
        c = self.card
        self.assertEqual(
            c.dispatch("config", {"config": {"allow_full_body_hold": True, "max_grip_percent": cap, **cfg}})[
                "state"
            ],
            "configured",
        )
        r = c.dispatch("start", {"input_topic": wire.COMMAND_TOPIC})
        self.assertEqual(r["state"], "running", r)
        self.addCleanup(c.pool.shutdown)

    def frame(self, keys="", grip=0.0, left=0.0, right=0.0, trigger=0.0, **kwargs):
        self.seq += 1
        self.time += 20_000_000
        f = dict(
            schema=wire.COMMAND_SCHEMA,
            kind="input",
            instance_id="pico",
            device_id="hmd",
            sequence=self.seq,
            connection_epoch=5,
            space_epoch=1,
            clock_id=self.card.op.clock_id,
            received_monotonic_ns=self.time,
            source_monotonic_ns=self.time,
            tracking_frame=wire.TRACKING_FRAME,
            head_reference=dict(tracked=True, position=[0, 0, 0], orientation_xyzw=[0, 0, 0, 1]),
            left=pose(left, keys, "xy", grip, 0.0),
            right=pose(right, keys, "ab", grip, trigger),
        )
        f.update(kwargs)
        return f

    def send(self, *a, **kw):
        self.card.receive(self.card.token, json.dumps(self.frame(*a, **kw)))
        self.tick()

    def tick(self):
        # Advance virtual time only after the real worker got its time slice.
        # Race tests call _write_command directly while the worker is blocked.
        if self.card.ik is not None and not self.card.ik.cancelled():
            self.card.ik.result(timeout=1)
        self.sample()
        self.arm._write_command(0.02)
        if self.card.q is not None:
            self.q = self.card.q.copy()

    def chord(self, keys):
        for _ in range(52):
            self.send(keys)

    def engage(self, cap=0, **cfg):
        self.connect(cap, **cfg)
        self.chord("xa")
        self.send()
        self.send(grip=1.0)
        self.assertEqual(self.card.info()["phase"], "active", self.card.info())

    def test_no_boot_or_unauthorized_writes(self):
        self.card.start()
        self.assertIn("error", self.card.dispatch("start", {"input_topic": wire.COMMAND_TOPIC}))
        self.assertIn("error", self.card.dispatch("start", {"input_topic": "/bad"}))
        self.pub.Write.assert_not_called()

    def test_owner(self):
        self.arm._streaming = True
        self.card.dispatch("config", {"allow_full_body_hold": True})
        self.assertIn(
            "RESOURCE_BUSY", self.card.dispatch("start", {"input_topics": [wire.COMMAND_TOPIC]})["error"]
        )

    def test_short_and_held_chord(self):
        self.connect(30)
        for _ in range(49):
            self.send("xa")
        self.send()
        self.send(grip=1.0)
        self.chord("xa")
        self.send(grip=1.0)
        self.pub.Write.assert_not_called()
        self.send()
        self.send(grip=1.0, trigger=0.8)
        self.pub.Write.assert_not_called()

    def test_first_frame_and_limits(self):
        initial = self.q.copy()
        self.engage()
        np.testing.assert_allclose(self.q, initial, atol=1e-12)
        for i in range(70):
            old = self.q.copy()
            self.send(grip=1.0, right=0.08)
            self.assertLessEqual(abs(self.q - old).max(), 0.010001)
            np.testing.assert_allclose(self.q[:24], initial[:24], atol=1e-12)
        chain = self.card.servo.arms[1]
        dx = chain.fk(self.q[24:])[0][0] - chain.fk(initial[24:])[0][0]
        self.assertAlmostEqual(dx, 0.044, delta=0.003)
        self.assertEqual(self.card.writes, 71)
        self.assertEqual(self.pub.Write.call_args.args[0].motor_cmd[0].kp, 400.0)

    def test_jacobian(self):
        self.connect()
        for chain, sl in zip(self.card.servo.arms, SLICES):
            q = self.q[sl]
            p, r, j = chain.fk(q)
            for i in range(7):
                q1 = q.copy()
                q1[i] += 1e-6
                p1, r1, _ = chain.fk(q1)
                np.testing.assert_allclose(j[:3, i], (p1 - p) / 1e-6, atol=1e-6)
                angular = (r1 - r) @ r.T / 1e-6
                np.testing.assert_allclose(j[3:, i], [angular[2, 1], angular[0, 2], angular[1, 0]], atol=1e-6)

    def test_regrip_no_jump(self):
        self.engage()
        self.send(grip=1.0, left=0.04)
        old = self.q.copy()
        f = self.frame(grip=1.0)
        f["left"]["grip"] = 0.0
        self.card.receive(self.card.token, json.dumps(f))
        self.send(grip=1.0, left=0.06)
        self.assertFalse(self.card.op.engaged)
        self.send()
        self.send(grip=1.0, right=0.3)
        np.testing.assert_allclose(self.q, old, atol=1e-12)

    def test_rotation(self):
        self.engage()
        f = self.frame(grip=1.0)
        f["right"]["orientation_xyzw"] = [0.0, 0.0, math.sin(0.1), math.cos(0.1)]
        self.card.receive(self.card.token, json.dumps(f))
        self.tick()
        self.assertGreater(self.q[28], 0.0)

    def test_partial_grip(self):
        self.engage(30)
        self.hand._send_hand_cmd.assert_not_called()
        for _ in range(35):
            self.send(grip=1.0, trigger=1.0)
        cmd = self.hand._send_hand_cmd.call_args.args[0]
        self.assertEqual(cmd[:6], self.hand._open_positions[:6])
        self.assertEqual(
            cmd[6:],
            [
                round(0.7 * a + 0.3 * b)
                for a, b in zip(self.hand._open_positions[6:], self.hand._close_target()[6:])
            ],
        )
        self.send()
        self.send()
        self.assertEqual(cmd, self.hand._send_hand_cmd.call_args.args[0])

    def test_no_trigger_when_disabled(self):
        self.engage()
        self.send(grip=1.0, trigger=1.0)
        self.hand._send_hand_cmd.assert_not_called()

    def test_tracking_loss(self):
        self.engage()
        self.send(head_reference={"tracked": False})
        self.assertFalse(self.card.op.engaged)
        self.assertEqual(self.card.info()["phase"], "releasing")

    def test_duplicate(self):
        self.engage()
        self.send(sequence=self.seq)
        self.assertTrue(self.card.op.engaged)
        self.assertEqual(self.card.op.last["sequence"], self.seq - 1)

    def test_epoch(self):
        self.engage()
        self.send(connection_epoch=6, grip=1.0)
        self.assertIsNone(self.card.op.align)

    def test_wrong_host(self):
        self.engage()
        self.send(clock_id="another-host")
        self.assertIsNone(self.card.op.align)

    def test_interval_stats_watchdog_boundary_and_duplicate(self):
        self.connect()
        self.send()
        self.time += 40_000_000
        self.send()  # exactly 60 ms remains valid
        stats = self.card.info()["input_stats"]
        self.assertEqual((stats["max_ms"], stats["over_limit"], stats["timeouts"]), (60, 0, 0))
        self.send(sequence=self.seq)
        self.assertEqual(self.card.info()["input_stats"], stats)
        self.time += 21_000_000
        self.send()  # 61 ms since the last unique frame
        stats = self.card.info()["input_stats"]
        self.assertEqual((stats["intervals"], stats["p95_ms"], stats["p99_ms"]), (2, 61, 61))
        self.assertEqual((stats["over_limit"], stats["timeouts"]), (1, 1))
        self.pub.Write.assert_not_called()

    def test_trace_fresh_frame_after_reference_expiry(self):
        self.connect()
        self.chord("xa")
        self.send()
        self.time += 5_000_000
        f = self.frame(grip=1.0)
        self.time += 40_000_000
        self.card.receive(self.card.token, json.dumps(f))
        self.tick()
        info = self.card.info()
        stats = info["input_stats"]
        self.assertEqual((stats["over_limit"], stats["timeouts"], stats["late_previous"]), (0, 0, 1))
        self.assertEqual(stats["max_delivery_ms"], 40)
        self.assertEqual(stats["max_ms"], 25)
        self.assertTrue(info["mapped"])
        self.assertEqual(info["phase"], "active")
        self.assertEqual(info["writes"], 1)

    def test_real_gap_while_waiting_keeps_heading_but_requires_open_grips(self):
        self.connect()
        self.chord("xa")
        self.send()
        self.time += 45_000_000
        self.send(grip=1.0)
        info = self.card.info()
        trace = info["input_stats"]["last_timeout"]
        self.assertEqual((trace["site"], trace["age_ms"], trace["gap_ms"]), ("receive", 65, 65))
        self.assertTrue(info["mapped"])
        self.send(grip=1.0)
        self.pub.Write.assert_not_called()
        self.send()
        self.send(grip=1.0)
        self.assertEqual(self.card.info()["phase"], "active")

    def test_writer_timeout_before_takeover_drops_grip_and_chord(self):
        self.connect()
        self.chord("xa")
        self.send()
        self.time += 61_000_000
        self.tick()
        self.send(grip=1.0)
        self.pub.Write.assert_not_called()
        self.assertTrue(self.card.info()["mapped"])
        self.send(connection_epoch=9)
        self.assertFalse(self.card.info()["mapped"])
        for _ in range(35):
            self.send("xa", connection_epoch=9)
        self.time += 61_000_000
        for _ in range(35):
            self.send("xa", connection_epoch=9)
        self.assertFalse(self.card.info()["mapped"])

    def test_expired_frame_before_takeover_never_arms(self):
        self.connect()
        self.chord("xa")
        self.send()
        f = self.frame(grip=1.0)
        self.time += 61_000_000
        self.card.receive(self.card.token, json.dumps(f))
        self.send(grip=1.0)
        self.assertTrue(self.card.info()["mapped"])
        self.pub.Write.assert_not_called()

    def test_sustained_gap_while_holding_must_unload(self):
        self.engage()
        self.send()
        self.time += 40_000_000
        self.tick()
        self.time += 60_000_000
        # The output clock still ticks. Simulate silent input, not a writer stall.
        self.tick()
        self.send(grip=1.0)
        self.assertEqual(self.card.info()["phase"], "releasing")
        self.assertFalse(self.card.info()["mapped"])

    def test_fresh_sample_after_slow_dispatch_remains_active(self):
        self.engage()
        for _ in range(12):
            # Interleave the 50 Hz clock. The last tick sees age 50 ms,
            # then a fresh frame arrives with a 25 ms gap and 45 ms delivery.
            self.time += 25_000_000
            self.tick()
            self.time += 25_000_000
            self.tick()
            f = self.frame(grip=1.0)
            f["received_monotonic_ns"] = self.time - 45_000_000
            self.card.receive(self.card.token, json.dumps(f))
            self.tick()
            self.send(grip=1.0, received_monotonic_ns=self.time + 10_000_000)
            self.send(grip=1.0)
        self.assertEqual(self.card.info()["phase"], "active")
        self.assertEqual(self.card.info()["input_stats"]["timeouts"], 0)

    def test_preempt_ik_with_grip_release_and_regrip(self):
        self.engage(30)
        f = self.frame(grip=1.0, right=0.07, trigger=1.0)
        started, proceed = threading.Event(), threading.Event()
        step = Motion.step

        def blocking(*args):
            started.set()
            if not proceed.wait(2):
                raise RuntimeError("writer or input blocked behind IK")
            return step(*args)

        initial = self.q.copy()
        with patch.object(Motion, "step", blocking):
            self.card.receive(self.card.token, json.dumps(f))
            job = self.card.ik
            try:
                self.assertTrue(started.wait(1))
                for g in (1.0, 0.0, 1.0):
                    self.sample()
                    self.arm._write_command(0.02)
                    self.assertFalse(job.done())
                    self.card.receive(self.card.token, json.dumps(self.frame(grip=g, right=0.08)))
                    self.assertIs(self.card.ik, job)
            finally:
                proceed.set()
                job.result(timeout=1)
        self.tick()
        self.assertEqual(self.card.info()["phase"], "active")
        self.assertEqual(self.card.writes, 5)
        self.assertEqual(self.card.ik_stats["submitted"], 1)
        self.assertEqual(self.card.hand_writes, 0)
        self.send(grip=1.0, right=0.08)
        self.assertEqual(self.card.ik_stats["discarded"], 1)
        np.testing.assert_array_equal(self.card.q, initial)

    def test_only_newest_input_after_busy_worker(self):
        self.engage()
        self.card.receive(self.card.token, json.dumps(self.frame(grip=1.0, right=0.01)))
        job = self.card.ik
        job.result(timeout=1)
        for x in (0.02, 0.03):
            self.card.receive(self.card.token, json.dumps(self.frame(grip=1.0, right=x)))
            self.assertIs(self.card.ik, job)
        self.tick()
        self.assertEqual(self.card.latest_output["sequence"], self.seq - 2)
        self.assertEqual(self.card.ik.result(timeout=1)[0].frame["sequence"], self.seq)
        self.time += 20_000_000
        self.tick()
        self.assertEqual(self.card.latest_output["sequence"], self.seq)
        self.assertIsNone(self.card.ik)
        self.assertEqual(self.card.ik_stats["applied"], 2)

    def test_two_fresh_slow_solves_no_longer_unload_at_60_458_ms(self):
        self.engage()
        step = Motion.step

        def delayed(*args):
            self.time += 30_229_000
            return step(*args)

        with patch.object(Motion, "step", delayed):
            for x in (0.02, 0.04):
                before = self.q.copy()
                self.send(grip=1.0, right=x)
                self.assertGreater(abs(self.q - before).max(), 0)
                self.assertLessEqual(abs(self.q - before).max(), 0.010001)
        info = self.card.info()
        self.assertEqual(info["ik_stats"]["over_budget"], 2)
        self.assertEqual(info["ik_stats"]["applied"], 2)
        self.assertEqual(info["phase"], "active")
        self.assertEqual(info["release_events"], [])

    def test_switch_interval_restored_after_stop(self):
        sys.setswitchinterval(0.005)
        self.connect()
        self.assertAlmostEqual(sys.getswitchinterval(), 0.001)
        self.card.stop()
        self.assertAlmostEqual(sys.getswitchinterval(), 0.005)

    def test_lock_delay_counts_toward_current_frame_age(self):
        self.connect()
        f = self.frame()
        decoded = threading.Event()
        original = wire.validate_input

        def notify(*args, **kwargs):
            result = original(*args, **kwargs)
            decoded.set()
            return result

        with patch.object(wire, "validate_input", side_effect=notify):
            with self.card.lock:
                worker = threading.Thread(target=self.card.receive, args=(self.card.token, json.dumps(f)))
                worker.start()
                self.assertTrue(decoded.wait(1))
                self.time += 61_000_000
            worker.join(1)
        info = self.card.info()
        self.assertEqual(info["input_stats"]["stale_frames"], 1)
        self.assertIsNone(info["source_sequence"])
        self.pub.Write.assert_not_called()

    def test_writer_gap_cancels_pending_ik_and_requires_regrip_not_calibration(self):
        self.engage()
        self.time += 20_000_000
        self.tick()
        self.time += 20_000_000
        self.tick()
        # A delayed pose is admitted but cannot survive the next tick.
        f = self.frame(grip=1.0, right=0.06)
        f["received_monotonic_ns"] -= 59_000_000
        self.card.receive(self.card.token, json.dumps(f))
        before = self.q.copy()
        self.time += 8_187_000
        self.tick()
        self.assertEqual(self.card.info()["input_stats"]["last_timeout"]["age_ms"], 67.187)
        self.assertEqual(self.card.info()["phase"], "hold")
        self.time -= 10_000_000
        self.send(grip=1.0, right=0.08)
        self.send(grip=1.0, right=0.08)
        self.assertEqual(self.card.info()["phase"], "hold")
        self.send()
        self.send(grip=1.0, right=0.08)
        np.testing.assert_array_equal(self.q, before)
        self.send(grip=1.0, right=0.09)
        self.assertGreater(abs(self.q - before).max(), 0)
        self.assertEqual(self.card.info()["mapping_epoch"], 1)
        self.assertEqual(self.card.info()["release_events"], [])

    def test_receive_gap_rejects_held_pose_before_release_deadline(self):
        self.engage()
        before = self.q.copy()
        self.time += 47_187_000
        self.tick()
        self.send(grip=1.0, right=0.05)
        self.assertEqual(self.card.info()["phase"], "hold")
        self.assertTrue(self.card.info()["mapped"])
        self.assertEqual(self.card.info()["input_stats"]["last_timeout"]["site"], "receive")
        np.testing.assert_array_equal(self.q, before)
        self.send(grip=1.0, space_epoch=2)
        self.assertEqual(self.card.info()["last_release_reason"], "input_epoch_changed")

    def test_delayed_callback_cannot_extend_silence_after_writer_timeout(self):
        self.engage()
        f = self.frame(grip=1.0, right=0.04)
        self.tick()
        self.time += 47_187_000
        self.tick()
        self.time += 52_813_000
        f["received_monotonic_ns"] = self.time - 20_000_000
        self.card.receive(self.card.token, json.dumps(f))
        event = self.card.info()["release_events"][-1]
        self.assertEqual(event["reason"], "input_stale")
        self.assertEqual(event["limit"]["age_ms"], 120)
        self.assertFalse(self.card.info()["mapped"])

    def test_real_active_gap_rejects_new_gripped_pose(self):
        self.engage()
        self.time += 40_000_000
        self.tick()
        self.time += 60_000_000
        self.tick()
        self.send(grip=1.0, right=0.04)
        info = self.card.info()
        self.assertEqual(info["phase"], "releasing")
        self.assertEqual(info["last_release_reason"], "input_stale")
        self.assertEqual(info["input_stats"]["last_timeout"]["gap_ms"], 120)
        self.assertEqual(info["release_events"][-1]["limit"], {"age_ms": 120.0, "limit_ms": 120.0})
        self.assertEqual(info["release_events"][-1]["input_age_ms"], 0)
        self.assertFalse(info["mapped"])

    def test_feedback_delay_snapshot_survives_fault_release(self):
        trace = self._inject_writer_delay(3, 149)
        self.assertEqual(trace["feedback_at_start_ms"], 149)
        self.assertIn("ik_ready", trace)
        self.assertTrue(self.card.dispatch("stop", {})["release_uncertain"])
        self.sample()
        with patch.object(device.time, "sleep", side_effect=lambda _: self.tick()):
            info = self.card.dispatch("stop", {})
        self.assertFalse(info["reserved"])
        self.assertEqual(info["last_deadline"], trace)
        self.assertIn("writer_lock", info["cycle_peaks_ms"])
        self.assertIn("dds_write", info["cycle_peaks_ms"])
        self.connect()
        self.assertIsNone(self.card.info()["last_deadline"])
        self.assertFalse(self.card.info()["cycle_peaks_ms"])

    def test_servo_period_subtracts_work_without_catchup(self):
        self.connect()
        delays = []
        cost = iter([(0, 3_000_000), (0, 22_000_000), (40_000_000, 2_000_000)])

        def wait(timeout):
            delays.append(timeout)
            self.time += round(timeout * 1e9)
            return len(delays) == 4

        def work(dt):
            prepare, write = next(cost)
            self.time += prepare
            issued_at = self.time / 1e9
            self.time += write
            return issued_at

        with (
            patch.object(self.arm._stop_event, "wait", side_effect=wait),
            patch.object(self.arm, "_write_command", side_effect=work),
        ):
            self.arm._run()
        np.testing.assert_allclose(delays, [0.02, 0.017, 0.0, 0.018])

    def test_pause_while_solving_does_not_publish_candidate(self):
        self.engage(30)
        q = self.q.copy()
        step = Motion.step

        def pause(*args):
            result = step(*args)
            self.card.dispatch("pause", {})
            return result

        with patch.object(Motion, "step", pause):
            self.send(grip=1.0, right=0.04, trigger=1.0)
        np.testing.assert_array_equal(q, self.q)
        self.assertEqual(self.card.info()["phase"], "releasing")
        self.assertEqual(self.card.hand_writes, 0)

    def test_trace_writer_expiry_before_receive(self):
        self.connect()
        self.send()
        frame = self.frame()
        self.time += 42_000_000
        self.tick()
        self.card.receive(self.card.token, json.dumps(frame))
        stats = self.card.info()["input_stats"]
        self.assertEqual(stats["timeout_sites"], {"writer_start": 1})
        self.assertEqual(stats["last_timeout"]["gap_ms"], 20)
        self.assertEqual(stats["last_timeout"]["delivery_ms"], 42)
        self.pub.Write.assert_not_called()

    def _inject_writer_delay(self, step_ms, feedback_ms):
        self.engage()
        f = self.frame(grip=1.0, right=0.001)
        self.card.receive(self.card.token, json.dumps(f))
        self.sample()
        self.node.stamp -= feedback_ms * 1_000_000
        self.card.ik.result(timeout=1)
        sample = self.card._sample

        def injected(*args):
            result = sample(*args)
            self.time += step_ms * 1_000_000
            return result

        with patch.object(self.card, "_sample", side_effect=injected):
            self.arm._write_command(0.02)
        info = self.card.info()
        if step_ms + feedback_ms > 150:
            self.assertEqual(info["reason"], "stale_lowstate")
        elif step_ms + 20 > 60:
            self.assertEqual(info["reason"], "write_loop_stalled")
            self.assertEqual(info["last_limit"]["gap_ms"], step_ms + 20)
        else:
            self.assertEqual(info["phase"], "active")
        self.assertEqual(info["release_uncertain"], info["phase"] == "fault")
        self.assertTrue(info["reserved"])
        self.assertEqual(self.pub.Write.call_count, 1)
        self.assertEqual(info["last_deadline"]["sequence"], f["sequence"])
        self.assertEqual(info["last_deadline"]["sample_ms"], step_ms)
        self.assertEqual(info["last_deadline"]["feedback_age_ms"], step_ms + feedback_ms)
        self.assertNotIn("last_deadline", self.card.info(include_timing=False))
        return info["last_deadline"]

    def test_deadline_stop_confirms_only_after_terminal_write(self):
        trace = self._inject_writer_delay(41, 1)
        self.time += 20_000_000
        self.q[18] = 0.2
        observed = []
        self.pub.Write.side_effect = lambda _: observed.append(self.card.info()["release_uncertain"])
        with patch.object(device.time, "sleep", side_effect=lambda _: self.tick()):
            result = self.card.dispatch("stop", {})
        self.assertEqual(observed, [True])
        self.assertFalse(result["release_uncertain"])
        self.assertFalse(result["reserved"])
        self.assertEqual(result["first_fault"], "write_loop_stalled")
        self.assertEqual(result["last_deadline"], trace)
        motors = self.pub.Write.call_args.args[0].motor_cmd
        self.assertEqual(motors[18].q, 0.2)
        self.assertTrue(all(m.kp == 0 for m in motors[12:]))
        self.tick()
        self.assertEqual(self.pub.Write.call_count, 2)

    def test_deadline_stop_rejected_write_keeps_fault_and_reservation(self):
        self._inject_writer_delay(41, 1)
        self.pub.Write.return_value = False
        with patch.object(device.time, "sleep", side_effect=lambda _: self.tick()):
            result = self.card.dispatch("stop", {})
            self.assertTrue(result["release_uncertain"])
            self.assertEqual(result["first_fault"], "write_loop_stalled")
            self.assertIn("DDS rejected", result["reason"])
            event = result["release_events"][-1]
            self.assertEqual(event["reason"], "write_loop_stalled")
            self.assertFalse(event["terminal_written"])
            self.assertIn("DDS rejected", event["error"])
            self.assertIs(self.arm.target_provider, self.card)
            self.assertEqual(result["writes"], 1)
            self.pub.Write.return_value = True
            self.time += 20_000_000
            result = self.card.dispatch("stop", {})
        self.assertFalse(result["reserved"])
        self.assertEqual(result["writes"], 2)
        self.assertEqual(len(result["release_events"]), 1)
        self.assertTrue(result["release_events"][-1]["terminal_written"])

    def test_deadline_stop_requires_new_tick_and_stationary_feedback(self):
        self._inject_writer_delay(41, 1)
        with patch.object(device.time, "sleep", side_effect=lambda _: self.arm._write_command(0.02)):
            result = self.card.dispatch("stop", {})
            self.assertEqual(result["reason"], "waiting_new_lowstate")
            self.assertTrue(result["release_uncertain"])
            self.sample(dq=0.3)
            result = self.card.dispatch("stop", {})
        self.assertIn("not_still", result["reason"])
        self.assertTrue(result["release_uncertain"])
        self.assertEqual(self.pub.Write.call_count, 1)

    def test_grip_release_during_packet_construction_vetoes_first_write(self):
        self.connect()
        self.chord("xa")
        self.send()

        def release(n):
            self.card.receive(self.card.token, json.dumps(self.frame()))
            return packet(n)

        with patch.object(device, "pnd_adam_msg_dds__LowCmd_", release):
            self.send(grip=1.0)
        self.tick()
        self.pub.Write.assert_not_called()
        self.assertFalse(self.arm.lowcmd_active)
        self.assertIsNone(self.card.q)

    def test_pause_after_solve_before_write_vetoes_target(self):
        self.engage(30)
        initial = self.q.copy()

        def pause(n):
            self.card.dispatch("pause", {})
            return packet(n)

        with patch.object(device, "pnd_adam_msg_dds__LowCmd_", pause):
            self.send(grip=1.0, right=0.04, trigger=1.0)
        self.assertEqual(self.card.writes, 1)
        self.tick()
        self.assertEqual(self.card.info()["phase"], "releasing")
        self.assertEqual(self.card.hand_writes, 0)
        np.testing.assert_array_equal(self.q, initial)
        np.testing.assert_array_equal([m.q for m in self.pub.Write.call_args.args[0].motor_cmd], initial)

    def test_stale_ik_source_with_newer_live_input(self):
        self.engage(30)
        initial = self.q.copy()
        f = self.frame(grip=1.0, right=0.04, trigger=1.0)
        self.time += 30_000_000
        self.tick()
        self.card.receive(self.card.token, json.dumps(f))
        self.card.ik.result(timeout=1)
        self.card.receive(self.card.token, json.dumps(self.frame(grip=1.0)))
        self.time += 11_000_000
        self.tick()
        self.assertTrue(self.card.op.engaged)
        self.assertEqual(self.card.ik_stats["discarded"], 1)
        self.assertEqual(self.card.hand_writes, 0)
        np.testing.assert_array_equal(self.q, initial)

    def test_stuck_solver_releases_even_with_fresh_input(self):
        self.engage()
        initial = self.q.copy()
        waiting = threading.Event()
        step = Motion.step

        def blocked(*args):
            waiting.wait(2)
            return step(*args)

        with patch.object(Motion, "step", blocked):
            try:
                for i in range(16):
                    self.card.receive(self.card.token, json.dumps(self.frame(grip=1.0, right=0.05)))
                    self.sample()
                    self.arm._write_command(0.02)
                    if i < 15:
                        self.assertTrue(self.card.op.engaged)
                self.assertEqual(self.card.last_release_reason, "ik_worker_timeout")
                event = self.card.info()["release_events"][-1]
                self.assertEqual(event["limit"]["pending_ms"], 300)
                self.assertEqual(event["limit"]["expired_results"], 0)
                self.assertEqual(self.card.ik_stats["submitted"], 1)
            finally:
                waiting.set()
                self.card.ik.result(timeout=1)
        self.tick()
        np.testing.assert_array_equal(self.card.q, initial)

    def test_expired_results_do_not_inherit_new_input_age_or_extend_progress(self):
        self.engage()
        self.send(grip=1.0, right=0.01)
        last_ik = self.card.last_ik_ns
        self.time += 30_000_000
        self.tick()
        # Delivery takes 45 ms. By the next tick the previous solve is
        # 65 ms old, even though fresher packets arrive continuously.
        for i in range(15):
            f = self.frame(grip=1.0, right=0.03)
            f["received_monotonic_ns"] -= 45_000_000
            self.card.receive(self.card.token, json.dumps(f))
            if i:
                self.tick()
                self.assertTrue(self.card.op.engaged)
        before = self.card.last_written_ns
        f = self.frame(grip=1.0)
        f["received_monotonic_ns"] -= 45_000_000
        self.card.receive(self.card.token, json.dumps(f))
        self.tick()
        info = self.card.info()
        self.assertEqual(info["ik_stats"]["applied"], 1)
        self.assertEqual(info["input_stats"]["timeouts"], 0)
        event = info["release_events"][-1]
        self.assertEqual(event["reason"], "ik_no_valid_result")
        self.assertEqual(event["input_age_ms"], 45)
        self.assertEqual(event["feedback_age_ms"], 0)
        self.assertEqual(event["last_ik_ns"], last_ik)
        self.assertEqual(event["last_written_ns"], before)
        self.assertTrue(event["taken_over"])
        self.assertFalse(event["terminal_written"])
        self.assertEqual(event["limit"]["wait_ms"], 300)
        self.assertEqual(event["limit"]["expired_results"], 15)
        for _ in range(77):
            self.send(grip=1.0)
        info = self.card.info()
        self.assertEqual(info["phase"], "ready")
        self.assertFalse(info["mapped"])
        self.assertEqual(len(info["release_events"]), 1)
        self.assertTrue(info["release_events"][0]["terminal_written"])
        self.assertFalse(event["terminal_written"])
        self.assertNotIn("release_events", self.card.info(include_timing=False))

    def test_recent_release_history_is_bounded_across_recalibrations(self):
        self.connect()
        # Compress only the simulated unloading ramp.
        with patch.object(self.arm, "_RELEASE_SECONDS", 0.02):
            for _ in range(33):
                self.chord("xa")
                self.send()
                self.send(grip=1.0)
                self.send(head_reference={"tracked": False})
                self.send(grip=1.0)
                self.assertFalse(self.card.op.engaged)
        events = self.card.info()["release_events"]
        self.assertEqual([e["mapping_epoch"] for e in events], list(range(2, 34)))
        self.assertTrue(all(e["reason"] == "tracking_lost" and e["terminal_written"] for e in events))
        traces = self.card.dispatch("info", {"include_trace": True})["fault_traces"]
        self.assertEqual([t["trace_ns"] for t in traces], [e["trace_ns"] for e in events[-2:]])

    def test_stop_does_not_wait_for_ik_or_reuse_across_sessions(self):
        self.engage()
        initial = self.q.copy()
        waiting = threading.Event()
        started = threading.Event()
        step = Motion.step

        def blocked(*args):
            started.set()
            waiting.wait(2)
            return step(*args)

        def advance(_):
            self.time += 20_000_000
            self.sample()
            self.arm._write_command(0.02)

        with patch.object(Motion, "step", blocked):
            self.card.receive(self.card.token, json.dumps(self.frame(grip=1.0, right=0.05)))
            job = self.card.ik
            try:
                self.assertTrue(started.wait(1))
                with patch.object(device.time, "sleep", side_effect=advance):
                    result = self.card.dispatch("stop", {})
                self.assertFalse(result["reserved"])
                self.assertFalse(job.done())
                self.engage()
            finally:
                waiting.set()
                job.result(timeout=1)
        self.tick()
        np.testing.assert_array_equal(self.card.q, initial)
        self.assertEqual(self.card.ik_stats["applied"], 0)

    def test_isolated_writer_overrun_drops_target_and_recovers_without_regrip(self):
        trace = self._inject_writer_delay(21, 1)
        self.assertTrue(trace["cycle_overrun"])
        self.assertFalse(trace["feedback_expired"])
        self.assertEqual(self.card.ik_stats["applied"], 0)
        self.time -= 10_000_000  # next frame arrives 10 ms after the skipped slot
        self.send(grip=1.0, right=0.02)
        self.assertEqual(self.card.ik_stats["applied"], 1)
        self.assertEqual(self.card.info()["cycle_overruns"], 1)

    def test_worker_failure_is_not_replayed(self):
        self.engage()
        with patch.object(Motion, "step", side_effect=RuntimeError("broken worker")):
            self.send(grip=1.0, right=0.02)
        self.assertEqual(self.card.last_release_reason, "ik_worker_failed")
        self.assertEqual(self.card.info()["first_fault"], "broken worker")
        self.assertEqual(self.card.ik_stats["applied"], 0)

    def test_actual_send_gap_caps_speed_and_preserves_normal_tracking_lag(self):
        self.engage()
        initial = self.q.copy()
        self.q[20] -= 0.03
        self.time -= 10_000_000
        self.send(grip=1.0, right=0.06)
        self.assertAlmostEqual(self.card.info()["tracking_error_rad"], 0.03)
        self.assertGreater(abs(self.q - initial).max(), 0)
        self.assertLessEqual(abs(self.q - initial).max(), 0.005001)

    def test_trace_feedback_aged_during_sample(self):
        trace = self._inject_writer_delay(3, 149)
        self.assertFalse(trace["cycle_overrun"])
        self.assertTrue(trace["feedback_expired"])

    def test_delivery_delay_and_stale_frame_end_engagement(self):
        self.engage()
        f = self.frame(grip=1.0)
        self.time += 12_000_000
        self.card.receive(self.card.token, json.dumps(f))
        self.assertEqual(self.card.info()["input_stats"]["max_delivery_ms"], 12)
        f = self.frame(grip=1.0)
        self.time += 61_000_000
        self.card.receive(self.card.token, json.dumps(f))
        info = self.card.info()
        self.assertEqual(info["input_stats"]["stale_frames"], 1)
        self.assertEqual(info["last_release_reason"], "input_stale")
        self.assertEqual(info["phase"], "releasing")

    def test_interval_window_and_intentional_discontinuities(self):
        self.connect()
        self.send()
        self.time += 50_000_000
        for _ in range(1026):
            self.card.receive(self.card.token, json.dumps(self.frame()))
        stats = self.card.info()["input_stats"]
        self.assertEqual((stats["intervals"], stats["window"], stats["p99_ms"]), (1026, 1024, 20))
        self.assertEqual((stats["max_ms"], stats["over_limit"]), (70, 1))
        self.card.dispatch("pause", {})
        self.time += 2_000_000_000
        self.tick()
        self.card.dispatch("resume", {})
        self.send()
        self.send(connection_epoch=6)
        self.assertEqual(self.card.info()["input_stats"], stats)

    def test_silence_counts_once_without_a_following_frame(self):
        self.engage()
        for _ in range(90):
            self.time += 20_000_000
            self.tick()
        self.assertEqual(self.card.info()["input_stats"]["timeouts"], 1)
        self.send()
        stats = self.card.info()["input_stats"]
        self.assertEqual((stats["timeouts"], stats["max_ms"]), (1, 20))
        self.assertEqual(self.card.info()["phase"], "ready")

    def test_stale_upstream(self):
        self.engage()
        for _ in range(100):
            self.time += 20_000_000
            self.tick()
        self.assertIsNone(self.card.q)
        self.assertFalse(self.arm.lowcmd_active)
        n = self.card.writes
        self.send(grip=1.0)
        self.assertEqual(self.card.writes, n)

    def test_stale_feedback(self):
        self.engage()
        self.node.stamp -= 160_000_000
        self.arm._write_command(0.02)
        self.assertTrue(self.card.fault)
        self.assertEqual(self.card.writes, 1)
        self.assertIn("error", self.card.stop())

    def test_estop(self):
        self.engage()
        self.power.power_ready.return_value = False
        self.send(grip=1.0)
        self.assertEqual(self.card.writes, 1)
        self.assertTrue(self.card.info()["release_uncertain"])

    def test_rejected_dds(self):
        self.engage()
        self.pub.Write.return_value = False
        self.send(grip=1.0)
        self.assertTrue(self.card.fault)
        self.assertEqual(self.card.writes, 1)

    def test_reset_and_stop(self):
        self.engage()
        self.chord("yb")
        self.assertEqual(self.card.info()["last_release_reason"], "operator_finish")
        for i in range(80):
            self.send()
        self.assertIsNone(self.card.q)
        self.assertEqual(self.pub.Write.call_args.args[0].motor_cmd[24].kp, 0.0)
        self.assertEqual(self.card.stop()["state"], "idle")
        self.link.return_value.close.assert_called_once()

    def test_feedback(self):
        self.engage()
        value = self.card.feedback(self.card.token)
        self.assertEqual(
            wire.validate_feedback(
                value, instance_id="pico", clock_id=self.card.op.clock_id, now_ns=self.time
            )["state"],
            "active",
        )

    def test_bundle(self):
        disabled = "hand_state hand_gesture camera model loco motion tracking_motion mic"
        cfg = {"variant": "pro", "plugins": {k: {"enabled": False} for k in disabled.split()}}
        cfg["plugins"]["teleop_control"] = {"enabled": True}
        b = device.AdamDeviceBundle(cfg, "adam", None, None)
        self.assertIn("teleop_control", b._tool_map)
        card = b._tool_map["teleop_control"]
        card.executor = card.state = card.power = Mock()
        card.state.servo_feedback.return_value = (None, None)
        card.link_factory = self.link
        card.arm._state_ready.set()
        card.arm._publisher = self.pub
        card.arm.start = Mock()
        b.dispatch("teleop_control", {"action": "config", "allow_full_body_hold": True})
        result = b.dispatch("teleop_control", {"action": "start", "input_topic": wire.COMMAND_TOPIC})
        self.assertEqual(result["state"], "running", result)
        for name in ("arm_control", "hand", "head_control", "waist_control"):
            self.assertIn("RESOURCE_BUSY", b.dispatch(name, {"action": "move"})["error"])
        self.assertEqual(b.dispatch("teleop_control", {"action": "stop"})["state"], "idle")

    def test_pause_and_resume(self):
        self.engage()
        self.assertTrue(self.card.dispatch("pause", {})["paused"])
        for _ in range(80):
            self.send(grip=1.0)
        self.assertIsNone(self.card.q)
        self.card.dispatch("resume", {})
        self.send(grip=1.0)
        self.assertFalse(self.card.op.engaged)

    def test_invalid_inputs(self):
        self.connect()
        self.card.receive(self.card.token, "invalid")
        self.assertFalse(self.card.op.engaged)
        self.send(received_monotonic_ns=0)
        self.assertIsNone(self.card.op.last)
        f = self.frame()
        del f["left"]["controls"]
        self.card.receive(self.card.token, json.dumps(f))
        self.assertEqual(self.card.op.reason, "buttons_unavailable")

    def test_moving_at_takeover(self):
        self.connect()
        self.chord("xa")
        self.send()
        self.card.receive(self.card.token, json.dumps(self.frame(grip=1.0)))
        self.sample(dq=0.22)
        self.arm._write_command(0.02)
        self.pub.Write.assert_not_called()
        self.assertIn("not_still", self.card.info()["reason"])

    def test_tracking_jump(self):
        self.engage()
        old = self.q.copy()
        self.send(grip=1.0, right=0.3)
        self.assertFalse(self.card.op.engaged)
        np.testing.assert_array_equal(old, self.q)

    def test_active_stop_waits_for_gain_ramp(self):
        self.engage()
        results = []
        thread = threading.Thread(target=lambda: results.append(self.card.stop()))
        thread.start()
        for _ in range(200):
            if self.card.closing:
                break
            time.sleep(0.001)
        self.assertTrue(self.card.closing)
        for _ in range(80):
            self.time += 20_000_000
            self.tick()
        thread.join(1.0)
        self.assertEqual(results[0]["state"], "idle")
        self.assertEqual(self.pub.Write.call_args.args[0].motor_cmd[17].kp, 0.0)

    def test_both_cartesian_targets_and_scaled_rotations(self):
        self.q[17:] = [-0.1, 0.15, 0.12, -0.75, -0.19, 0.16, 0.2, -0.1, -0.15, -0.12, -0.75, 0.19, 0.16, -0.2]
        self.engage()
        origin = self.q.copy()
        directions = ([0.04, 0.02, 0.03], [-0.02, -0.03, 0.015])
        axes = ([1.0, 0.0, 0.0], [0.0, 1.0, 0.0])
        for _ in range(85):
            f = self.frame(grip=1.0)
            for side, pos, axis in zip(SIDES, directions, axes):
                f[side]["position"] = pos
                f[side]["orientation_xyzw"] = rot_to_quat_xyzw(rotation(axis, 0.3))
            self.card.receive(self.card.token, json.dumps(f))
            self.tick()
        for chain, sl, pos, axis in zip(self.card.servo.arms, SLICES, directions, axes):
            p, r, _ = chain.fk(origin[sl])
            end, rot, _ = chain.fk(self.q[sl])
            np.testing.assert_allclose(end - p, np.array(pos) * 0.55, atol=0.002)
            np.testing.assert_allclose(rotvec(rot @ r.T), np.array(axis) * 0.12, atol=0.002)

    def test_straight_arm_lift_and_unreachable_target_settle(self):
        self.q[17:] = 0.0
        self.engage()
        chain = self.card.servo.arms[0]
        p0 = chain.fk(self.q[17:24])[0]
        for _ in range(120):
            f = self.frame(grip=1.0, right=0.08)
            f["left"]["position"][2] = 0.08
            self.card.receive(self.card.token, json.dumps(f))
            old = self.q
            self.tick()
        self.assertAlmostEqual(chain.fk(self.q[17:24])[0][2] - p0[2], 0.044, delta=0.002)
        self.assertLess(self.q[20], 0.0)
        self.assertLess(abs(self.q[26]), 0.1)
        np.testing.assert_allclose(old, self.q, atol=1e-5)

    def test_head_yaw_wrist_lock_and_order(self):
        self.connect()
        self.card.servo = Motion(0.5, 0.0, self.arm.joint_names)
        for _ in range(52):
            f = self.frame("xa")
            f["head_reference"]["orientation_xyzw"] = rot_to_quat_xyzw(rotation((0, 0, 1), math.pi / 2))
            self.card.receive(self.card.token, json.dumps(f))
            self.tick()
        self.send()
        self.send(grip=1.0)
        start = self.q.copy()
        for _ in range(55):
            f = self.frame(grip=1.0)
            f["left"].update(position=[0.0, 0.06, 0.0], orientation_xyzw=[0.1, 0.0, 0.0, math.sqrt(0.99)])
            self.card.receive(self.card.token, json.dumps(f))
            self.tick()
        chain = self.card.servo.arms[0]
        dx = chain.fk(self.q[17:24])[0][0] - chain.fk(start[17:24])[0][0]
        self.assertAlmostEqual(dx, 0.03, delta=0.002)
        np.testing.assert_array_equal(start[21:], self.q[21:])
        with self.assertRaisesRegex(ValueError, "arm_order"):
            Motion(1.0, 0.4, self.arm.joint_names[::-1])

    def test_limits_and_non_arm_hold(self):
        self.q[:17] = 0.1
        self.engage()
        self.send(grip=1.0, left=0.05)
        packet = self.pub.Write.call_args.args[0]
        self.assertEqual(len(packet.motor_cmd), 31)
        self.assertEqual([m.q for m in packet.motor_cmd[:17]], [0.1] * 17)
        self.assertTrue(all(m.mode == 1 and m.tau == 0.0 for m in packet.motor_cmd))
        for chain in self.card.servo.arms:
            q = np.array([-0.2, 0.2 * chain.sign, 0.0, -0.5, 0.0, 0.0, chain.hi[6]])
            p, r, _ = chain.fk(q)
            target, _ = chain.step(q, p, r @ rotation((1, 0, 0), 0.2), 0.01, (p, q))
            self.assertTrue(np.all(target <= chain.hi) and np.all(target >= chain.lo))

    def test_dual_analog_release_and_pause(self):
        self.engage(30)
        for _ in range(30):
            f = self.frame(grip=1.0, trigger=0.525)
            f["left"]["trigger"] = 1.0
            self.card.receive(self.card.token, json.dumps(f))
            self.tick()
        positions = self.hand.grip_shape(30)[:6] + self.hand.grip_shape(15)[6:]
        self.assertEqual(self.hand._send_hand_cmd.call_args.args[0], positions)
        self.send(grip=1.0)
        self.assertGreater(self.card.fingers[0], positions[0])
        self.send()
        n = self.card.hand_writes
        self.send(grip=1.0)
        self.assertEqual(n, self.card.hand_writes)
        self.assertEqual(tuple(self.card.fingers), self.card.info()["last_output"]["hand_positions"])

    def test_stream_loss_does_not_advance_old_commands(self):
        self.engage(30)
        self.send(grip=1.0, right=0.08, trigger=1.0)
        q = self.q.copy()
        for _ in range(6):
            self.time += 20_000_000
            self.tick()
            np.testing.assert_array_equal(self.q, q)
        self.assertEqual(self.card.hand_writes, 1)
        self.assertEqual(self.card.info()["phase"], "releasing")
        self.assertEqual(self.card.info()["last_release_reason"], "input_stale")

    def test_hand_feedback_loss_releases_arms(self):
        self.engage(30)
        self.hand._get_state.return_value = {"fresh": False}
        self.send(grip=1.0, trigger=1.0)
        self.assertEqual(self.card.info()["phase"], "releasing")
        self.assertEqual(self.card.hand_writes, 0)

    def test_feedback_failure_never_records_failed_write(self):
        self.engage()
        ok = self.card.info()["last_output"]
        self.pub.Write.return_value = False
        self.send(grip=1.0, left=0.03)
        self.assertEqual(self.card.info()["last_output"], ok)
        self.assertEqual(self.card.info()["writes"], 1)
        self.assertTrue(self.card.stop()["reserved"])

    def test_invalid_motor_and_old_tick(self):
        self.engage()
        self.node.state.tick -= 1
        self.arm._write_command(0.02)
        self.assertEqual(self.card.fault, "lowstate_tick_regressed")
        self.assertEqual(self.card.writes, 1)

    def test_feedback_fault_during_ramp(self):
        self.engage()
        self.card.dispatch("pause", {})
        self.node.state.motor_state[23].state = 1
        self.arm._write_command(0.02)
        self.assertTrue(self.card.stop()["release_uncertain"])
        self.assertEqual(self.card.writes, 1)

    def test_right_shoulder_fault_trace_survives_terminal_retry(self):
        self.engage()
        for _ in range(151):
            self.send(grip=1.0, right=0.01)
        self.send()
        self.send(grip=1.0)
        self.send(grip=1.0, right=0.03)
        previous = self.q.copy()
        self.q[24] += 0.1945130866465217
        self.q[12] += 0.02
        self.time += 20_000_000
        self.sample()
        self.node.state.mode_pr = 0
        self.node.state.motor_state[24].mode = 1
        self.node.state.motor_state[24].dq = 0.33
        self.arm._write_command(0.02)
        self.assertEqual(self.card.fault, "tracking_error")
        self.assertEqual(self.card.info()["ik_stats"]["lead_holds"], 0)
        self.assertNotIn("fault_traces", self.card.dispatch("info", {}))
        report = self.card.dispatch("info", {"include_trace": True})
        json.dumps(report, allow_nan=False)
        trace = report["fault_traces"][-1]
        self.assertEqual(trace["trace_ns"], report["release_events"][-1]["trace_ns"])
        rows = trace["cycles"]
        self.assertEqual(len(rows), 150)
        self.assertTrue(rows[-4]["paused"])
        self.assertEqual(rows[-4]["grips"], (0, 0))
        self.assertTrue(rows[-1]["engaged"])
        self.assertEqual(rows[-1]["grips"], (1, 1))
        self.assertEqual(rows[-1]["axis"], 24)
        self.assertEqual(rows[-1]["held_axis"], 12)
        self.assertAlmostEqual(rows[-1]["held_error_rad"], 0.02)
        self.assertAlmostEqual(rows[-1]["error_rad"], 0.1945130866465217)
        self.assertEqual(rows[-1]["measured_dq"][7], 0.33)
        self.assertEqual(rows[-1]["arm_modes"][7], 1)
        self.assertEqual(rows[-1]["mode_pr"], 0)
        self.assertLessEqual(rows[-1]["received_ns"], rows[-1]["callback_ns"])
        self.assertLessEqual(rows[-1]["admitted_ns"], rows[-1]["monotonic_ns"])
        self.assertIsNone(rows[-1]["written_q"])
        self.assertEqual(rows[-2]["written_q"], tuple(previous[17:]))
        self.assertEqual(rows[-1]["previous_q"], rows[-2]["written_q"])
        self.assertIsNotNone(rows[-2]["ik_q"])
        self.assertEqual(rows[-2]["interval_ms"], 20)
        self.assertTrue(self.card.dispatch("stop", {})["release_uncertain"])
        self.time += 20_000_000
        with patch.object(device.time, "sleep", side_effect=lambda _: self.tick()):
            result = self.card.dispatch("stop", {})
        self.assertTrue(result["terminal_written"])
        self.assertFalse(result["reserved"])
        self.assertEqual(result["first_fault"], "tracking_error")
        self.assertEqual(self.card.dispatch("info", {"include_trace": True})["fault_traces"][-1], trace)

    def test_reversal_can_reduce_existing_shoulder_lag_above_soft_ceiling(self):
        self.engage()
        before = self.q.copy()
        self.q[24] += 0.13

        def reverse(motion, frame, q, align, max_step):
            out = q.copy()
            out[24] += max_step
            return out

        with patch.object(Motion, "step", reverse):
            self.send(grip=1.0)
        self.assertAlmostEqual(self.q[24] - before[24], 0.01)
        self.assertEqual(self.card.ik_stats["lead_holds"], 0)

    def test_unilateral_grip_loss_with_lag_keeps_last_write_and_drops_old_pose(self):
        self.engage()
        self.send(grip=1.0, right=0.06)
        previous = self.q.copy()
        self.q[24] += 0.10
        f = self.frame(grip=1.0, right=0.08)
        f["right"]["grip"] = 0.1
        self.card.receive(self.card.token, json.dumps(f))
        self.tick()
        row = self.card.history[-1]
        self.assertTrue(row["paused"])
        self.assertEqual(row["grips"], (1, 0.1))
        np.testing.assert_array_equal(self.q, previous)
        self.send(grip=1.0, right=0.09)
        self.assertEqual(self.card.info()["phase"], "hold")
        self.send()
        self.send(grip=1.0, right=0.13)
        np.testing.assert_array_equal(self.q, previous)
        self.assertEqual(self.card.info()["mapping_epoch"], 1)

    def test_shoulder_lead_is_bounded_and_recovers_without_regrip(self):
        self.q[27] = -0.36
        self.engage()
        self.card.servo.wrist_scale = 0
        start = self.q.copy()
        for n in range(1, 23):
            f = self.frame(grip=1.0)
            f["right"]["position"] = (np.array([0.225, 0.026, 0.071]) * min(n / 18, 1)).tolist()
            self.card.receive(self.card.token, json.dumps(f))
            self.q[24] = start[24]
            self.tick()
            self.assertLessEqual(abs(self.q[24] - start[24]), 0.12)
        self.assertGreater(self.card.ik_stats["lead_slows"], 0)
        self.assertGreater(self.card.ik_stats["lead_holds"], 0)
        self.assertTrue(self.card.history[-1]["lead_hold"])
        last = self.q.copy()
        f = self.frame(grip=1.0)
        f["right"]["position"] = [0.225, 0.026, 0.071]
        self.card.receive(self.card.token, json.dumps(f))
        self.tick()
        self.assertGreater(abs(self.q[24] - last[24]), 0)
        self.assertLessEqual(abs(self.q - last).max(), 0.010001)
        self.assertEqual(self.card.info()["phase"], "active")

    def test_frozen_shoulder_eventually_unloads_without_more_outward_travel(self):
        self.q[27] = -0.36
        self.engage()
        self.card.servo.wrist_scale = 0
        start = self.q[24]
        for n in range(1, 52):
            f = self.frame(grip=1.0)
            f["right"]["position"] = (np.array([0.225, 0.026, 0.071]) * min(n / 18, 1)).tolist()
            self.card.receive(self.card.token, json.dumps(f))
            self.q[24] = start
            self.tick()
            if self.card.release_ns:
                break
        event = self.card.info()["release_events"][-1]
        self.assertEqual(event["reason"], "tracking_stalled")
        self.assertEqual(event["limit"]["axis"], 24)
        self.assertGreaterEqual(event["limit"]["wait_ms"], 300)
        self.assertLessEqual(abs(self.q[24] - start), 0.12)

    def test_deviation(self):
        self.engage()
        self.q[20] -= 0.16
        self.send(grip=1.0)
        self.assertEqual(self.card.fault, "tracking_error")
        self.assertEqual(self.card.writes, 1)

    def test_config_and_failed_link_rollback(self):
        for cfg in (
            {"position_scale": float("nan")},
            {"wrist_scale": -1},
            {"max_grip_percent": 31},
            {"allow_full_body_hold": 1},
            {"unknown": 0},
        ):
            self.assertIn("error", self.card.dispatch("config", cfg))
        self.link.side_effect = ValueError("no_ros")
        self.card.dispatch("config", {"allow_full_body_hold": True})
        self.assertIn("no_ros", self.card.dispatch("start", {"input_topic": wire.COMMAND_TOPIC})["error"])
        self.assertFalse(self.card.reserved)
        self.assertIsNone(self.arm.target_provider)
        self.state.set_servo_active.assert_called_with(False)
        self.assertFalse(self.power.servo_active)

    def test_delayed_input_from_old_link(self):
        self.connect()
        token = self.card.token
        self.card.stop()
        self.connect()
        self.card.receive(token, json.dumps(self.frame("xa")))
        self.assertIsNone(self.card.op.last)
        self.assertIn(
            "error", self.card.dispatch("start", {"instance_id": "other", "input_topic": wire.COMMAND_TOPIC})
        )

    def test_pico_runtime_round_trip(self):
        with patch.object(sys, "path", [str(HERE.parents[1] / "pico" / "4ultra"), *sys.path]):
            from ext_vr.runtime import DeviceRuntime
            from ext_vr.feedback import RobotFeedback
        self.connect(30)
        runtime = DeviceRuntime("default", clock_ns=lambda: self.time, clock_id=self.card.op.clock_id)
        runtime.start()
        auth, generation = runtime.bind_capture("pico")
        sink = RobotFeedback(runtime)
        for i in range(180):
            self.time += 13_888_889
            grip = float(i >= 80)
            keys = "xa" if i < 75 else ""

            def controls(names, level):
                return dict(
                    axes=[],
                    buttons=[level, grip],
                    controls={"buttons": {k: {"available": True, "pressed": k in keys} for k in names}},
                )

            def xr_pose(x, z=0.0):
                return dict(position=[x, 1.0, z], orientation=[0.0, 0.0, 0.0, 1.0])

            frame = dict(
                schema_version=1,
                sequence=i,
                client_monotonic_ns=self.time,
                mode=runtime.mode,
                deadman=bool(grip),
                clutch_sequence=0,
                tracking=dict(head=True, left_controller=True, right_controller=True),
                head=xr_pose(0.0),
                left_controller=xr_pose(-0.2, -0.05 if i > 90 else 0.0),
                right_controller=xr_pose(0.2),
                controllers=dict(
                    left=controls("xy", 0.525 if i > 90 else 0.0),
                    right=controls("ab", 1.0 if i > 90 else 0.0),
                ),
            )
            runtime.submit_rtc_frame(frame, authority=auth, rtc_generation=generation)
            self.card.receive(self.card.token, json.dumps(runtime.take_latest()))
            if (i + 1) * 50 // 72 != i * 50 // 72:
                self.tick()
            if i % 7 == 0:
                status = self.card.feedback(self.card.token)
                sink.accept(status)
                self.assertEqual(sink.snapshot()["state"], status["state"])
        self.assertEqual(self.card.info()["phase"], "active")
        self.assertEqual(self.card.op.last["left"]["position"], [0.05, 0.2, 1.0])
        self.assertEqual(
            self.card.fingers.tolist(), self.hand.grip_shape(15)[:6] + self.hand.grip_shape(30)[6:]
        )

    def test_rl_interlock(self):
        cfg = {
            "variant": "pro",
            "plugins": {"teleop_control": {"enabled": True}, "motion": {"enabled": True}},
        }
        rpc = Mock()
        b = device.AdamDeviceBundle(cfg, "adam", None, rpc)
        start = {"action": "start", "input_topic": wire.COMMAND_TOPIC}
        loco = b._tool_map["loco"]
        loco._timed_stop_in_progress = True
        self.assertIn("RESOURCE_BUSY", b.dispatch("teleop_control", start.copy())["error"])
        loco._timed_stop_in_progress = False
        rpc.get_robot_state.return_value = {"success": True, "fsm_state": "MULTI_AGENT"}
        rpc.set_control_mode.return_value = {"success": True}
        rpc.set_motion.return_value = {"success": True}
        b.dispatch("motion", {"action": "play", "motion_file": "wave.txt"})
        self.assertIn("RESOURCE_BUSY", b.dispatch("teleop_control", start.copy())["error"])
        rpc.get_robot_state.return_value = {"success": False}
        self.assertIn("RESOURCE_BUSY", b.dispatch("teleop_control", start.copy())["error"])
        rpc.get_robot_state.return_value = {"success": True, "fsm_state": "STOP"}
        self.assertNotIn("RESOURCE_BUSY", b.dispatch("teleop_control", start)["error"])

    def test_unreachable_rl_does_not_clear_observed_motion(self):
        rpc = Mock()
        cfg = {"variant": "pro", "plugins": {"teleop_control": {"enabled": True}}}
        b = device.AdamDeviceBundle(cfg, "adam", None, rpc)
        start = {"action": "start", "input_topic": wire.COMMAND_TOPIC}
        rpc.get_robot_state.return_value = {"success": True, "fsm_state": "STAND_WALK"}
        self.assertIn("RESOURCE_BUSY", b.dispatch("teleop_control", start.copy())["error"])
        rpc.get_robot_state.return_value = {"success": False}
        self.assertIn("RL stop unconfirmed", b.dispatch("teleop_control", start.copy())["error"])
        rpc.get_robot_state.return_value = {"success": True, "fsm_state": "STOP"}
        self.assertNotIn("RESOURCE_BUSY", b.dispatch("teleop_control", start)["error"])

    def test_single_writer_and_hand_exclusion(self):
        self.hand._active = True
        self.card.dispatch("config", {"allow_full_body_hold": True})
        start = {"input_topic": wire.COMMAND_TOPIC}
        self.assertIn("RESOURCE_BUSY", self.card.dispatch("start", start)["error"])
        self.hand._active = False
        self.engage()
        with self.assertRaises(RuntimeError):
            self.arm.attach_target_provider(Mock())
        self.assertEqual(self.arm._set_targets({"neckYaw": 0.1})["code"], "RESOURCE_BUSY")
        self.assertEqual(self.pub.Write.call_count, 1)

    def test_real_power_cache_rejects_active_fsm_and_expired_polls(self):
        status = dict(actuator_status=True, rcu_power_enabled=True, fsm_state="STOP")
        power = device.EStopPlugin({}, "adam", None, None, status_reader=lambda: dict(status))
        self.assertFalse(power.power_ready())
        power._refresh()
        self.assertTrue(power.power_ready())
        power._sample_started -= 2.0
        self.assertFalse(power.power_ready())
        status["fsm_state"] = "STAND_WALK"
        power._refresh()
        self.assertFalse(power.power_ready())
        status["fsm_state"] = None
        power._refresh()
        self.assertFalse(power.power_ready())
        status["fsm_state"] = "STOP"
        power._refresh()
        self.assertTrue(power.power_ready())

    def test_poll_distinguishes_empty_read_error_and_cache_error(self):
        plugin = object.__new__(device.StatePlugin)
        plugin._reads = deque(maxlen=128)
        stop = threading.Event()
        msg = NS(tick=518618, sample_info=NS(source_timestamp=123, publication_handle=42))

        class Reader:
            ReadChecked = Mock(side_effect=[RuntimeError(), None, msg, msg])

        plugin._lowstate_sub = Reader()
        plugin._node = Mock()
        plugin._node.update_state.side_effect = [ValueError(), 12]
        delays = []

        def wait(delay):
            delays.append(delay)
            return False

        stop.wait = wait
        stop.is_set = lambda: len(plugin._reads) == 4
        with patch.object(device.time, "monotonic_ns", return_value=1000):
            plugin._poll_dds(stop)
        rows = plugin.feedback_history()["attempts"]
        self.assertEqual(
            [r.get("error") for r in rows], ["read:RuntimeError", "empty", "update:ValueError", None]
        )
        self.assertEqual(delays, [0.01] * 3)
        self.assertEqual((rows[-1]["source_ns"], rows[-1]["publisher"], rows[-1]["lock_ns"]), (123, 42, 12))

    def test_repeated_feedback_holds_target_but_recovery_jump_still_faults(self):
        self.q[27] = -0.5565480589866638
        self.engage()
        self.send(grip=1)
        seed = self.q.copy()
        self.node.state.tick = self.card.written_tick
        for _ in range(4):
            self.card.receive(self.card.token, json.dumps(self.frame(grip=1, right=0.05)))
            self.card.ik.result(timeout=1)
            self.arm._write_command(0.02)
            np.testing.assert_array_equal(self.card.q, seed)
        self.assertEqual(self.card.ik_stats["feedback_holds"], 4)
        self.assertGreater(self.card.ik_stats["discarded"], 0)
        self.time = self.node.stamp + 101_704_765
        self.q[27] = -0.9012088775634766
        self.sample()
        self.node.state.tick = self.card.written_tick + 3
        self.arm._write_command(0.02)
        self.assertEqual(self.card.fault, "tracking_error")
        self.assertEqual(self.card.last_release_reason, "tracking_error")
        self.assertEqual(self.card.last_limit["axis"], 27)
        self.assertAlmostEqual(self.card.last_limit["error_rad"], 0.344661, places=6)
        self.assertEqual(self.pub.Write.call_count, 6)
        self.assertIsNone(self.card.fault_traces[-1]["cycles"][-1]["written_q"])

    def test_new_tick_resumes_with_fresh_pose_and_one_bounded_step(self):
        self.engage()
        before = self.q.copy()
        for _ in range(5):
            self.card.receive(self.card.token, json.dumps(self.frame(grip=1, right=0.05)))
            self.card.ik.result(timeout=1)
            self.arm._write_command(0.02)
            np.testing.assert_array_equal(self.card.q, before)
        last = self.seq
        self.send(grip=1, right=0.06)
        self.assertEqual(self.card.latest_output["sequence"], last)
        self.assertGreater(abs(self.q - before).max(), 0)
        self.assertLessEqual(abs(self.q - before).max(), 0.01000001)

    def test_repeat_does_not_hide_stale_feedback(self):
        self.engage()
        for _ in range(8):
            self.card.receive(self.card.token, json.dumps(self.frame(grip=1, right=0.05)))
            self.arm._write_command(0.02)
        self.assertEqual(self.card.fault, "stale_lowstate")
        self.assertEqual(self.card.last_limit["age_ms"], 160)

    def test_retakeover_uses_new_whole_body_seed_and_actual_packet(self):
        self.engage()
        self.send(grip=1, right=0.03)
        self.chord("yb")
        for _ in range(78):
            self.send()
        terminal = self.card.previous_terminal
        self.assertEqual(terminal["kp"][27], 0)
        self.q[27] -= 0.2
        self.q[12] += 0.01
        self.chord("xa")
        self.send()
        seed = self.q.copy()
        self.send(grip=1)
        packet = self.card.takeover_packet
        self.assertEqual((packet["kp"][27], packet["kd"][27]), (100, 2))
        self.assertEqual(packet["mode"], (1,) * 31)
        self.assertEqual(packet["q"], tuple(m.q for m in self.pub.Write.call_args.args[0].motor_cmd))
        np.testing.assert_array_equal(packet["q"], seed)
        self.assertEqual(self.card.history[-1]["packed_error_rad"], 0)
        self.assertIs(self.card.previous_terminal, terminal)

    def test_observed_silence_ages_hold_pending_open_and_regrip(self):
        self.engage()
        for age in (98_205_000, 80_197_000, 81_050_000, 83_314_000):
            before = self.q.copy()
            for dt in (20_000_000,) * 3 + (age - 60_000_000,):
                self.time += dt
                self.tick()
            self.send(grip=1, right=0.05)
            self.assertEqual(self.card.info()["phase"], "hold")
            self.send()
            self.send(grip=1, right=0.04)
            self.assertEqual(self.card.info()["phase"], "active")
            np.testing.assert_array_equal(self.q, before)
        self.assertEqual(self.card.op.epoch, 1)
        self.assertFalse(self.card.release_events)

    def test_late_input_is_diagnostic_only_during_unload(self):
        self.engage()
        for _ in range(6):
            self.time += 20_000_000
            self.tick()
        event = self.card.release_events[-1]
        self.assertEqual(event["limit"]["age_ms"], 120)
        self.send(grip=1, space_epoch=2)
        self.assertNotIn("gap_ms", event["timeout"])
        self.send(grip=1)
        self.assertEqual(event["timeout"]["gap_ms"], 160)
        self.assertEqual(self.card.info()["phase"], "releasing")
        self.assertFalse(self.card.op.engaged)

    def test_repeated_tick_does_not_refresh_state(self):
        node = object.__new__(device._StatePublisherNode)
        node._latest_state = None
        node._active = False
        node._lock = threading.Lock()
        with patch.object(device.time, "monotonic", side_effect=[1, 2, 3]):
            node.update_state(NS(tick=11))
            msg = NS(tick=11)
            node.update_state(msg)
            self.assertEqual(node.servo_feedback()[1], 1)
            msg.tick = 12
            node.update_state(msg)
            self.assertEqual(node.servo_feedback()[1], 3)

    def test_release_write_rejected(self):
        self.engage()
        self.card.dispatch("pause", {})
        for _ in range(74):
            self.time += 20_000_000
            self.tick()
        self.pub.Write.return_value = False
        self.time += 20_000_000
        self.tick()
        self.assertEqual(self.pub.Write.call_args.args[0].motor_cmd[30].kp, 0.0)
        self.assertTrue(self.card.stop()["release_uncertain"])
        self.assertTrue(self.card.reserved)
        self.assertIs(self.arm.target_provider, self.card)

    def test_fault_stop_retry_rejects_invalid_wrist_roll(self):
        self.engage()
        self.power.power_ready.return_value = False
        self.send(grip=1.0)
        self.assertTrue(self.card.dispatch("stop", {})["release_uncertain"])
        self.power.power_ready.return_value = True
        self.q[30] = 1.2
        self.sample()
        with patch.object(device.time, "sleep", side_effect=lambda _: self.tick()):
            result = self.card.dispatch("stop", {})
        self.assertTrue(result["reserved"])
        self.assertTrue(result["release_uncertain"])
        self.assertEqual(result["reason"], "right_start_outside_bounds")
        self.assertEqual(self.pub.Write.call_count, 1)

    def test_explicit_fault_stop_retry_uses_only_fresh_terminal_pose(self):
        self.engage()
        self.power.power_ready.return_value = False
        self.send(grip=1.0)
        self.assertTrue(self.card.dispatch("stop", {})["release_uncertain"])
        self.assertEqual(self.pub.Write.call_count, 1)
        self.power.power_ready.return_value = True
        self.q[18] = 0.2
        self.time += 200_000_000
        self.sample()
        with patch.object(device.time, "sleep", side_effect=lambda _: self.tick()):
            result = self.card.dispatch("stop", {})
        self.assertFalse(result["reserved"])
        self.assertEqual(self.pub.Write.call_count, 2)
        packet = self.pub.Write.call_args.args[0]
        self.assertEqual(packet.motor_cmd[18].q, 0.2)
        self.assertEqual(packet.motor_cmd[18].kp, 0.0)
        self.tick()
        self.assertEqual(self.pub.Write.call_count, 2)

    def test_static_velocity_and_tick_age_measurement_margins(self):
        self.connect()
        self.chord("xa")
        self.send()
        self.card.receive(self.card.token, json.dumps(self.frame(grip=1.0)))
        self.sample(dq=0.11042)
        self.node.stamp -= 54_500_000
        self.arm._write_command(0.02)
        self.assertEqual(self.card.writes, 1)

    def test_canvas_exit_after_61001_us_stall_and_pause(self):
        schema = self.card.get_tool()["inputSchema"]
        action = schema["properties"]["action"]
        self.assertEqual(
            set(action["enum"]) - {"info", "start", "stop", "config"},
            {"status", "pause", "resume", "end_teleop"},
        )
        self.assertEqual(set(action["enum"]), set(schema["x-action-params"]))
        self.assertIn("结束遥操并交权", [entry["title"] for entry in action["oneOf"]])
        self.engage(empty_hands_clear=True)
        t0 = self.time
        self.time = t0 + 22_570_431
        f = self.frame(grip=1, received_monotonic_ns=t0 + 500_530)
        self.card.receive(self.card.token, json.dumps(f))
        self.time = t0 + 49_681_412
        self.sample()
        self.node.stamp = t0 + 44_123_670

        def delay(n):
            self.time = t0 + 61_001_000
            return packet(n)

        with patch.object(device, "pnd_adam_msg_dds__LowCmd_", delay):
            self.arm._write_command(0.049)
        for action in ("pause", "resume", "status"):
            result = self.card.dispatch(action, {})
            self.assertEqual(result["reason"], "write_loop_stalled")
            self.assertTrue(result["reserved"] and result["release_uncertain"])
            self.assertFalse(result["releasing"] or result["lowcmd_active"])
            self.assertIn("结束遥操", result["message"])
            self.assertEqual(result["last_limit"]["gap_ms"], 61.001)
        row = self.card.fault_traces[-1]["cycles"][-1]
        self.assertIn("pack_ns", row)
        self.assertIn("prewrite_lock_ns", row)
        self.assertIsNone(row["write_ns"])
        self.time += 6_000_000_000
        self.tick()
        self.assertEqual(self.pub.Write.call_count, 1)
        with patch.object(device.time, "sleep", side_effect=lambda _: self.tick()):
            result = self.card.dispatch("end_teleop", {})
        self.assertTrue(result["terminal_written"])
        self.assertFalse(result["reserved"] or result["release_uncertain"])
        self.assertEqual(result["first_fault"], "write_loop_stalled")
        self.assertEqual(self.card.dispatch("stop", {})["state"], "idle")
        self.assertEqual(self.pub.Write.call_count, 2)

    def test_hold_timeout_ramp_rearm_and_second_round(self):
        self.engage(empty_hands_clear=True)
        for epoch in (1, 2):
            if epoch == 2:
                self.chord("xa")
                self.send()
                self.send(grip=1)
            self.assertEqual(self.card.op.epoch, epoch)
            f = self.frame(grip=1)
            f["left"]["grip"] = 0
            self.card.receive(self.card.token, json.dumps(f))
            self.tick()
            for _ in range(100):
                self.send(right=0.01)
            status = self.card.dispatch("status", {})
            self.assertTrue(status["grip_hold"])
            self.assertEqual(status["hold_remaining_s"], 3.0)
            self.assertEqual(self.card.feedback(self.card.token)["execution"]["hold_remaining_s"], 3.0)
            for _ in range(149):
                self.send(right=-0.01)
            self.assertEqual(self.card.info()["phase"], "hold")
            self.send(grip=1)
            self.assertEqual(self.card.last_release_reason, "hold_timeout")
            self.assertTrue(self.card.info()["releasing"])
            initial = self.pub.Write.call_args.args[0].motor_cmd
            gains = [initial[27].kp]
            for _ in range(75):
                self.send(grip=1, right=0.07)
                motors = self.pub.Write.call_args.args[0].motor_cmd
                gains.append(motors[27].kp)
                self.assertEqual(motors[27].q, initial[27].q)
                self.assertEqual(motors[27].kd, 2)
                self.assertEqual(motors[0].kp, initial[0].kp)
            self.assertEqual(gains, sorted(gains, reverse=True))
            self.assertEqual((gains[0], gains[-1]), (100, 0))
            self.assertTrue(all(m.kp == 0 for m in motors[12:]))
            self.assertTrue(self.card.terminal_written and self.card.reserved)
            self.assertEqual(len(self.card.release_events[-1]["terminal_measured_q"]), 14)
            self.assertEqual(self.card.release_events[-1]["peak_arm_speed_rad_s"], 0)
            before = self.pub.Write.call_count
            self.send(grip=1)
            self.assertFalse(self.card.op.engaged or self.card.info()["mapped"])
            self.assertEqual(self.pub.Write.call_count, before)
        self.assertEqual(self.card.dispatch("end_teleop", {})["state"], "idle")

    def test_hold_timeout_short_regrip_and_recalibration(self):
        self.engage(empty_hands_clear=True, hold_timeout_s=1.5)
        self.send()
        for _ in range(73):
            self.send()
        before = self.q.copy()
        self.send(grip=1, right=0.04)
        np.testing.assert_array_equal(self.q, before)
        self.assertIsNone(self.card.info()["hold_remaining_s"])
        self.send()
        self.chord("xa")
        self.assertEqual(self.card.op.epoch, 2)
        self.assertGreater(self.card.info()["hold_remaining_s"], 1.4)
        self.chord("yb")
        self.assertEqual(self.card.last_release_reason, "operator_finish")

    def test_input_disconnect_during_grip_hold_wins(self):
        self.engage(empty_hands_clear=True, hold_timeout_s=0.08)
        self.send()
        for _ in range(5):
            self.time += 20_000_000
            self.tick()
        self.assertIsNone(self.card.release_ns)
        self.time += 20_000_000
        self.tick()
        self.assertEqual(self.card.last_release_reason, "input_stale")

    def test_hold_disabled_with_unknown_load(self):
        self.engage(hold_timeout_s=0.04)
        for _ in range(5):
            self.send()
        self.assertTrue(self.card.info()["grip_hold"])
        self.assertIsNone(self.card.info()["hold_remaining_s"])
        self.assertIsNone(self.card.release_ns)

    def test_hold_disabled_with_hand_control(self):
        self.engage(15, empty_hands_clear=True, hold_timeout_s=0.04)
        for _ in range(5):
            self.send()
        self.assertFalse(self.card.info()["auto_release_enabled"])
        self.assertIsNone(self.card.release_ns)

    def test_power_failure_cannot_trigger_timeout_release(self):
        self.engage(empty_hands_clear=True, hold_timeout_s=0.1)
        self.send()
        self.power.power_ready.return_value = False
        self.send()
        writes = self.card.writes
        for _ in range(8):
            self.send()
        self.assertEqual(self.card.writes, writes)
        self.assertEqual(self.card.fault, "power_or_control_unavailable")
        self.assertIsNone(self.card.info()["hold_remaining_s"])

    def test_input_expiry_with_both_grips_held_does_not_start_open_grip_timer(self):
        self.engage(empty_hands_clear=True, hold_timeout_s=0.08)
        for duration in (40_000_000, 30_000_000):
            self.time += duration
            self.tick()
        for _ in range(10):
            self.send(grip=1)
        result = self.card.info()
        self.assertEqual(result["phase"], "hold")
        self.assertFalse(result["grip_hold"])
        self.assertIsNone(result["hold_remaining_s"])

    def test_disabled_timer_and_invalid_timeout(self):
        for value in (-1, True, float("nan"), float("inf")):
            self.assertIn("error", self.card.dispatch("config", {"hold_timeout_s": value}))
        self.engage(empty_hands_clear=True, hold_timeout_s=0)
        self.send()
        self.assertFalse(self.card.info()["auto_release_enabled"])
        self.assertIsNone(self.card.info()["hold_remaining_s"])

    def test_timeout_ramp_stops_on_invalid_feedback(self):
        self.engage(empty_hands_clear=True, hold_timeout_s=0.04)
        for _ in range(3):
            self.send()
        self.assertTrue(self.card.info()["releasing"])
        before = self.pub.Write.call_count
        self.node.stamp -= 151_000_000
        self.arm._write_command(0.02)
        self.assertEqual(self.card.fault, "stale_lowstate")
        self.assertFalse(self.card.dispatch("pause", {})["releasing"])
        self.assertTrue(self.card.dispatch("end_teleop", {})["release_uncertain"])
        self.assertIs(self.arm.target_provider, self.card)
        self.assertEqual(self.pub.Write.call_count, before)

    def test_manifest(self):
        self.assertTrue(
            yaml.safe_load((HERE / "config.yaml").read_text())["plugins"]["teleop_control"]["enabled"]
        )
        self.assertIn(
            "teleop_control", [c["name"] for c in yaml.safe_load((HERE / "driver.yaml").read_text())["cards"]]
        )
        self.assertEqual(self.card.get_tool()["topic_in"][0]["format"], wire.COMMAND_FORMAT)


if __name__ == "__main__":
    unittest.main()
