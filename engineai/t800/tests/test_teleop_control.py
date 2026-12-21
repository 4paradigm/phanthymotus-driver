"""Offline unit and contract tests for EngineAI T800 PICO dual-arm teleoperation."""

from __future__ import annotations

import copy
import math
import sys
import unittest
from pathlib import Path

import numpy as np

T800_DIR = Path(__file__).resolve().parents[1]
REPO_ROOT = T800_DIR.parents[1] if len(T800_DIR.parents) > 1 else T800_DIR
for path in (str(T800_DIR), str(REPO_ROOT)):
    if path not in sys.path:
        sys.path.insert(0, path)

from common.teleop_contract import (  # noqa: E402
    COMMAND_SCHEMA,
    COMMAND_TOPIC,
    TRACKING_FRAME,
    validate_feedback,
)
from control import T800_JOINT_NAMES, T800_JOINT_POSITION_LIMITS  # noqa: E402
from teleop_control import DUAL_ARM_INDICES, TeleopControlPlugin  # noqa: E402
from teleop_kinematics import RelativeMapping, T800ArmKinematics  # noqa: E402


class _FakeClock:
    def __init__(self, start_ns: int = 10_000_000_000):
        self.now_ns = start_ns

    def __call__(self) -> int:
        return self.now_ns

    def advance_ms(self, ms: float) -> int:
        self.now_ns += int(round(ms * 1_000_000))
        return self.now_ns


class _FakeState:
    def __init__(self):
        self.motion = "lower_body_balance"
        self.joints = [0.0] * len(T800_JOINT_NAMES)
        # Slightly bent natural hanging arms
        self.joints[16] = -0.3  # J16_ELBOW_PITCH_L
        self.joints[21] = -0.3  # J21_ELBOW_PITCH_R
        self.joints_stale = False
        self.joint_age = .02
        self.motor_error = [0] * len(T800_JOINT_NAMES)
        self.motor_offline = [False] * len(T800_JOINT_NAMES)
        self.motor_enabled = [True] * len(T800_JOINT_NAMES)

    def current_motion(self):
        return self.motion, ["pd_stand", "lower_body_balance", "rl_basic"]

    def joint_positions(self):
        return list(self.joints)

    def dispatch(self, name: str, args: dict):
        if name == "joints":
            return {"state": "running", "stale": self.joints_stale, "age_sec": self.joint_age,
                    "joints": [{"idx": i, "q": q} for i, q in enumerate(self.joints)]}
        if name == "motion_state":
            return {"current_motion_task": self.motion, "stale": False}
        if name == "motor_health":
            return {
                "state": "running",
                "stale": False,
                "offline": list(self.motor_offline),
                "enabled": list(self.motor_enabled),
                "error_code": list(self.motor_error),
            }
        return {"state": "no_data", "stale": True}


class _FakeInterruptGroup:
    def __init__(self):
        self.active = []

    def blocking_outputs(self, *, exclude=()):
        return [name for name in self.active if name not in exclude]


def _make_pico_frame(
    clock_ns: int,
    *,
    seq: int,
    clock_id: str = "test-boot-clock",
    instance_id: str = "pico_1",
    device_id: str = "pico-headset-A",
    conn_epoch: int = 1,
    space_epoch: int = 1,
    left_pos=(0.25, 0.25, 1.0),
    right_pos=(0.25, -0.25, 1.0),
    grip_l: float = 0.0,
    grip_r: float = 0.0,
    tracked: bool = True,
    x_pressed: bool = False,
    a_pressed: bool = False,
    y_pressed: bool = False,
    b_pressed: bool = False,
):
    head = {"tracked": tracked, "position": [0.0, 0.0, 1.6], "orientation_xyzw": [0.0, 0.0, 0.0, 1.0]}
    if not tracked:
        head["position"] = None
        head["orientation_xyzw"] = None
    left = {
        "tracked": tracked,
        "position": list(left_pos) if tracked else None,
        "orientation_xyzw": [0.0, 0.0, 0.0, 1.0] if tracked else None,
        "grip": float(grip_l),
        "trigger": 0.0,
        "controls": {
            "buttons": {
                "x": {"available": True, "pressed": x_pressed, "value": 1.0 if x_pressed else 0.0},
                "y": {"available": True, "pressed": y_pressed, "value": 1.0 if y_pressed else 0.0},
            }
        },
    }
    right = {
        "tracked": tracked,
        "position": list(right_pos) if tracked else None,
        "orientation_xyzw": [0.0, 0.0, 0.0, 1.0] if tracked else None,
        "grip": float(grip_r),
        "trigger": 0.0,
        "controls": {
            "buttons": {
                "a": {"available": True, "pressed": a_pressed, "value": 1.0 if a_pressed else 0.0},
                "b": {"available": True, "pressed": b_pressed, "value": 1.0 if b_pressed else 0.0},
            }
        },
    }
    return {
        "schema": COMMAND_SCHEMA,
        "kind": "input",
        "instance_id": instance_id,
        "device_id": device_id,
        "connection_epoch": conn_epoch,
        "space_epoch": space_epoch,
        "sequence": seq,
        "source_monotonic_ns": clock_ns,
        "received_monotonic_ns": clock_ns,
        "clock_id": clock_id,
        "tracking_frame": TRACKING_FRAME,
        "head_reference": head,
        "left": left,
        "right": right,
    }


class TestT800TeleopKinematics(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.kin = T800ArmKinematics()

    def test_urdf_chain_includes_fixed_wrist_tip_and_symmetry(self):
        q = [0.0] * len(T800_JOINT_NAMES)
        fk = self.kin.fk_dual_arm(q)
        left_pts = fk["left"]["chain_points"]
        right_pts = fk["right"]["chain_points"]
        # 5 actuated arm joints + 1 fixed wrist end link = 6 points
        self.assertEqual(len(left_pts), 6)
        self.assertEqual(len(right_pts), 6)
        # Fixed wrist link extends ~13 cm below elbow_yaw
        wrist_drop = left_pts[4][2] - left_pts[5][2]
        self.assertGreater(wrist_drop, 0.10)
        # Left (+Y) and right (-Y) symmetry at zero pose
        self.assertAlmostEqual(fk["left"]["position"][0], fk["right"]["position"][0], places=4)
        self.assertAlmostEqual(fk["left"]["position"][1], -fk["right"]["position"][1], places=4)
        self.assertAlmostEqual(fk["left"]["position"][2], fk["right"]["position"][2], places=4)

    def test_5dof_ik_tracks_reachable_delta_within_urdf_limits(self):
        q_seed = [0.0, 0.1, 0.0, -0.4, 0.0]
        base_fk = self.kin.fk_arm("left", q_seed, torso_yaw=0.0)
        target_pos = [
            base_fk["position"][0] + 0.12,
            base_fk["position"][1] + 0.04,
            base_fk["position"][2] + 0.10,
        ]
        res = self.kin.solve_arm_ik("left", target_pos, base_fk["orientation_xyzw"], q_seed)
        self.assertTrue(res.converged, f"IK failed to converge: pos_err={res.position_error_m}")
        self.assertTrue(res.reachable)
        self.assertLess(res.position_error_m, 0.006)
        for local_i, jidx in enumerate([13, 14, 15, 16, 17]):
            low, high = T800_JOINT_POSITION_LIMITS[jidx]
            self.assertGreaterEqual(res.q_arm[local_i], low - 1e-6)
            self.assertLessEqual(res.q_arm[local_i], high + 1e-6)

    def test_unreachable_target_reports_not_reachable_and_stays_clamped(self):
        res = self.kin.solve_arm_ik("right", [2.5, -2.0, 2.0], [0.0, 0.0, 0.0, 1.0], [0.0] * 5)
        self.assertFalse(res.reachable)
        for local_i, jidx in enumerate([18, 19, 20, 21, 22]):
            low, high = T800_JOINT_POSITION_LIMITS[jidx]
            self.assertGreaterEqual(res.q_arm[local_i], low - 1e-6)
            self.assertLessEqual(res.q_arm[local_i], high + 1e-6)


class TestT800TeleopControlPlugin(unittest.TestCase):
    def _make_plugin(self, mode="shadow"):
        clock = _FakeClock()
        state = _FakeState()
        group = _FakeInterruptGroup()
        cfg = {
            "topics": {"joint_override": "/motion/joint_override_command"},
            "plugins": {
                "teleop_control": {
                    "enabled": True,
                    "mode": mode,
                    "position_scale": 1.0,
                    "max_joint_speed_rad_s": 1.5,
                    "entry_blend_sec": 0.2,
                    "release_ramp_sec": 0.15,
                    "feedback_hz": 50.0,
                }
            },
        }
        plugin = TeleopControlPlugin(
            cfg, "t800", ros2=None, state=state, clock=clock, clock_id="test-boot-clock", auto_loop=False
        )
        plugin.set_interrupt_group(group)
        overrides = []
        feedbacks = []
        plugin._override_sink = overrides.append
        plugin._feedback_sink = feedbacks.append
        return plugin, clock, state, group, overrides, feedbacks

    def test_bundle_head_handover_before_live_teleop_admission(self):
        """PICO 准入必须等头控释放完成，释放失败则拒绝启动。"""
        import importlib.util
        import threading
        import types

        spec = importlib.util.spec_from_file_location("t800_handover_main", T800_DIR / "main.py")
        main = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(main)
        for release_failed in (False, True):
            with self.subTest(release_failed=release_failed):
                plugin, _, _, group, _, _ = self._make_plugin("live")
                tickets = {}
                group.motion_ticket = lambda name: tickets.setdefault(name, object())
                group.cancel_pending = lambda name: tickets.pop(name, None)
                group.active = ["head_servo"]
                bundle = object.__new__(main.T800DeviceBundle)
                bundle._motion_events = None
                bundle._motion_gate = threading.Lock()
                bundle._motion_interrupt_group = group
                bundle._active_plugins = [plugin]
                pauses = []

                def pause(reason):
                    self.assertTrue(bundle._motion_gate.locked())
                    pauses.append(reason)
                    if not release_failed:
                        group.active.clear()

                bundle._streaming_servos = {
                    "head_servo": types.SimpleNamespace(pause_for_explicit_command=pause)
                }
                try:
                    result = bundle.dispatch("teleop_control", {
                        "action": "start", "input_topic": COMMAND_TOPIC,
                    })
                    self.assertEqual(pauses, ["teleop_control.start"])
                    if release_failed:
                        self.assertEqual(result["code"], "live_admission_refused")
                        self.assertIn("head_servo", result["error"])
                        self.assertFalse(plugin.output_reserved())
                    else:
                        self.assertEqual(result["state"], "ready")
                        self.assertTrue(plugin.output_reserved())
                finally:
                    plugin.stop()

    def _calibrate(self, plugin, clock, seq_start=1, *, grips=(0., 0.)):
        seq = seq_start
        # Hold X+A for 1.05s across multiple fresh frames
        for _ in range(12):
            frame = _make_pico_frame(clock.now_ns, seq=seq, x_pressed=True, a_pressed=True)
            plugin.receive(frame)
            plugin.step()
            seq += 1
            clock.advance_ms(100)
        # Release X+A
        frame = _make_pico_frame(clock.now_ns, seq=seq, grip_l=grips[0], grip_r=grips[1])
        plugin.receive(frame)
        plugin.step()
        return seq + 1

    def _engage(self):
        p, c, state, group, out, _ = self._make_plugin("live")
        self.addCleanup(p.halt)
        p.dispatch("start", {"input_topic": COMMAND_TOPIC})
        seq = self._calibrate(p, c)
        c.advance_ms(10)
        p.receive(_make_pico_frame(c.now_ns, seq=seq, grip_l=1., grip_r=1.))
        p.step()
        self.assertTrue(p.info()["engaged"], p.info())
        return p, c, state, group, out, seq

    def test_takeover_outside_j16_limit_preserves_mapping_until_safe_regrip(self):
        p, c, state, _, out, _ = self._make_plugin("live")
        self.addCleanup(p.halt)
        p.dispatch("start", {"input_topic": COMMAND_TOPIC})
        seq = self._calibrate(p, c)
        epoch = p.info()["mapping_epoch"]

        def tick(grip):
            nonlocal seq
            c.advance_ms(20)
            p.receive(_make_pico_frame(c.now_ns, seq=seq, grip_l=grip, grip_r=grip))
            seq += 1
            p.step()

        original = state.joints[16]
        state.joints[16] = .274536
        tick(1.)
        self.assertEqual(p.info()["reason"], "motion_envelope_exceeded")
        self.assertTrue(p.info()["calibrated"])
        self.assertFalse(p.info()["live_authority"])
        tick(0.)
        tick(1.)
        state.joints[16] = original
        tick(1.)
        self.assertEqual(out, [])
        tick(0.)
        tick(1.)
        self.assertTrue(p.info()["engaged"])
        self.assertEqual(p.info()["mapping_epoch"], epoch)
        self.assertAlmostEqual(out[-1]["position"][3], original)

    def test_t800_j22_endpoint_clips_before_rate_limit(self):
        p, c, state, _, out, _ = self._engage()
        q = p._commanded_arms.copy()
        high = T800_JOINT_POSITION_LIMITS[22][1]
        q[-1] = high + .2
        for i in range(60):
            c.advance_ms(50)
            p._emit_live_target(q, state.joints, c.now_ns, freshly_engaged=False)
        self.assertAlmostEqual(out[-1]["position"][-1], high)
        self.assertEqual(out[-1]["velocity"][-1], 0.)
        for a,b in zip(out,out[1:]):
            self.assertLessEqual(abs(a["position"][-1]-b["position"][-1]), .07500001)
            self.assertLessEqual(b["position"][-1], high)

    def test_j19_feedback_zero_does_not_reset_published_reference(self):
        p, c, state, _, out, _ = self._engage()
        q = p._commanded_arms.copy()
        q[6] = -.008968
        c.advance_ms(500)
        p._emit_live_target(q, state.joints, c.now_ns, freshly_engaged=False)
        q[6] = -.027771
        c.advance_ms(10)
        p._emit_live_target(q, state.joints, c.now_ns, freshly_engaged=False)
        self.assertAlmostEqual(out[-1]["position"][6], -.008968 - .015)
        self.assertTrue(p.info()["engaged"])

    def test_failed_write_does_not_move_reference_and_releases(self):
        p, c, _, _, out, seq = self._engage()
        before = p._commanded_arms.copy()
        def fail_move(cmd):
            if cmd["weight"]:
                raise OSError("transport failed")
            out.append(cmd)
        p._override_sink = fail_move
        c.advance_ms(40)
        p.receive(_make_pico_frame(c.now_ns, seq=seq+1, grip_l=1., grip_r=1., left_pos=(.31,.25,1.)))
        p.step()
        np.testing.assert_array_equal(p._commanded_arms, before)
        self.assertEqual(p.info()["reason"], "control_error")
        self.assertEqual(out[-1]["weight"], 0.)
        self.assertFalse(p.info()["calibrated"])

    def test_missing_motor_feedback_or_j22_error_releases_even_when_paused(self):
        for reason in ("motor_health_stale", "J22:error_code=8216", "joint_state_incomplete"):
            p,c,state,_,out,seq = self._engage()
            c.advance_ms(10)
            p.receive(_make_pico_frame(c.now_ns,seq=seq+1))
            p.step()
            if reason == "motor_health_stale":
                read = state.dispatch
                state.dispatch = lambda name, args: {"stale": True} if name == "motor_health" else read(name, args)
            elif reason.startswith("J22"):
                state.motor_error[22] = 8216
            else:
                state.joints.pop()
            p.step()
            self.assertIn(reason,p.info()["last_error"])
            self.assertFalse(p.motion_active())
            self.assertEqual(out[-1]["weight"], 0.)
            self.assertFalse(p.info()["calibrated"])
            p.halt()

    def test_short_joint_gap_releases_then_requires_fresh_regrip(self):
        p, c, state, _, out, seq = self._engage()
        epoch = p.info()["mapping_epoch"]

        def tick(age, left=1.):
            nonlocal seq
            state.joint_age = age
            c.advance_ms(10)
            seq += 1
            p.receive(_make_pico_frame(c.now_ns, seq=seq, grip_l=left, grip_r=1.))
            p.step()

        tick(.101)
        tick(.200)
        self.assertTrue(p.info()["engaged"])
        self.assertEqual(p.info()["joint_gap_count"], 0)
        tick(.201)
        self.assertEqual(out[-1]["weight"], 0.)
        count = len(out)
        self.assertFalse(p.motion_active())
        self.assertTrue(p.output_reserved())
        self.assertEqual(p.info()["reason"], "joint_state_stale")
        tick(.211, 0.)  # pre-recovery release does not count
        tick(.012)
        tick(.012)
        self.assertEqual(len(out), count)
        self.assertTrue(p.info()["calibrated"])
        self.assertEqual(p.info()["joint_gap_count"], 1)
        tick(.012, 0.)
        state.joints[16] -= .08
        tick(.012)
        self.assertTrue(p.info()["engaged"])
        self.assertEqual(p.info()["mapping_epoch"], epoch)
        self.assertEqual(out[-1]["position"][3], state.joints[16])

    def test_long_gap_or_motor_fault_clears_baseline_even_after_release(self):
        for fault in ("J22", "expired", "late_recovery", "invalid"):
            with self.subTest(fault=fault):
                p, c, state, _, out, _ = self._engage()
                state.joint_age = .201
                p.step()
                count = len(out)
                if fault == "J22":
                    state.motor_error[22] = 8216
                elif fault == "expired":
                    state.joint_age = .300
                elif fault == "late_recovery":
                    c.advance_ms(99)
                    state.joint_age = .015
                else:
                    state.joints.pop()
                p.step()
                self.assertEqual(p.info()["reason"], "live_admission_lost")
                self.assertFalse(p.info()["calibrated"])
                self.assertFalse(p.motion_active())
                self.assertEqual(len(out), count)
                if fault == "J22":
                    self.assertIn("J22:error_code=8216", p.info()["last_error"])

    def test_gap_does_not_hide_failed_release(self):
        p, _, state, _, _, _ = self._engage()
        def fail(cmd):
            raise OSError("release unavailable")
        p._override_sink = fail
        state.joint_age = .201
        p.step()
        state.joint_age = .012
        p.step()
        self.assertTrue(p.info()["release_failed"])
        self.assertEqual(p.info()["reason"], "override_release_failed")
        self.assertTrue(p.output_reserved())

    def test_switch_to_live_requires_new_anchor(self):
        p,c,_,_,out,_ = self._make_plugin()
        self.addCleanup(p.halt)
        p.dispatch("start", {"input_topic":COMMAND_TOPIC})
        seq = self._calibrate(p,c)
        self.assertTrue(p.info()["calibrated"])
        p.dispatch("config", {"mode":"live"})
        c.advance_ms(10)
        p.receive(_make_pico_frame(c.now_ns,seq=seq,grip_l=1.,grip_r=1.))
        p.step()
        self.assertFalse(p.info()["calibrated"])
        self.assertEqual(out, [])

    def _async_ik(self, p):
        from unittest.mock import Mock
        from teleop_control import _LatestIK, _solve_pair
        worker = p._solver = _LatestIK(p._kinematics, False)
        pipe = worker.conn = Mock()
        self.addCleanup(setattr, worker, "conn", None)
        pipe.recv.side_effect = lambda: _solve_pair(p._kinematics,pipe.send.call_args.args[0])
        return pipe

    def test_deadline_interrupts_ik_iterations_and_is_shared_between_arms(self):
        import time
        from unittest.mock import Mock, patch
        from teleop_control import _solve_pair
        model = T800ArmKinematics()
        with patch.object(model, "_fk_internal", wraps=model._fk_internal) as fk:
            with self.assertRaisesRegex(TimeoutError, "ik_timeout"):
                model.solve_arm_ik("left", [0.]*3, [0.,0.,0.,1.], [0.]*5, deadline_ns=time.monotonic_ns()-1)
            fk.assert_not_called()
        fake = Mock()
        request = ({"left": (), "right": ()}, [0.]*10, 0., .12)
        limit = time.monotonic_ns() + 300_000_000
        _solve_pair(fake, (request, limit))
        self.assertEqual([call.kwargs["deadline_ns"] for call in fake.solve_arm_ik.call_args_list],
                         [limit, limit])

    def test_delayed_pickup_records_source_age_separately_from_solve(self):
        from unittest.mock import patch
        p, c, _, _, out, seq = self._engage()
        pipe = self._async_ik(p)
        def send():
            nonlocal seq
            seq += 1
            p.receive(_make_pico_frame(c.now_ns, seq=seq, grip_l=1., grip_r=1.))
        send()
        c.advance_ms(20)
        with patch("teleop_control.time.monotonic_ns", side_effect=c):
            p.step()
            self.assertEqual(pipe.send.call_args.args[0][1], c.now_ns + 280_000_000)
            pair, _, _ = pipe.recv.side_effect()
            pipe.recv.side_effect = None
            pipe.recv.return_value = (pair, c.now_ns + 2_000_000, c.now_ns + 7_000_000)
            c.advance_ms(150)
            send()  # PICO keeps streaming while the control thread is delayed.
            c.advance_ms(137)
            send()
            pipe.poll.return_value = True
            p.step()
        self.assertEqual(p.info()["reason"], "ik_stale")
        event = p.info()["last_ik_timeout"]
        self.assertEqual((event["age_ms"], event["stage"]), (307, "result"))
        self.assertEqual(event["timing"]["solve_ms"], 5)
        self.assertEqual(event["timing"]["pickup_ms"], 280)
        self.assertEqual(out[-1]["velocity"], [0.]*10)

    def test_cached_solution_expiry_holds_but_does_not_expire_newer_job(self):
        p, c, state, _, out, seq = self._engage()
        pipe = self._async_ik(p)

        def tick(ms, solved):
            nonlocal seq
            c.advance_ms(ms)
            seq += 1
            pipe.poll.return_value = solved
            p.receive(_make_pico_frame(c.now_ns, seq=seq, grip_l=1., grip_r=1.))
            p.step()

        tick(10, False)
        tick(160, True)
        tick(150, False)
        self.assertEqual(p.info()["reason"], "ik_pending")
        self.assertEqual(out[-1]["velocity"], [0.] * 10)
        tick(10, True)
        self.assertTrue(p.info()["engaged"])
        tick(150, False)
        tick(150, False)
        self.assertEqual(p.info()["reason"], "ik_stale")
        self.assertEqual(p.info()["ik_timeout_ms"], 300)
        self.assertEqual(p.info()["last_ik_timeout"]["stage"], "pending")
        tick(5, False)
        self.assertEqual(p.info()["ik_timeout_count"], 1)
        tick(10, True)
        self.assertFalse(p.info()["engaged"])
        self.assertEqual(p.info()["ik_timeout_count"], 1)
        self.assertEqual(p.info()["last_ik_timeout"]["age_ms"], 300)
        self.assertIsNotNone(p.info()["last_ik_timeout"]["timing"])

    def test_async_dual_arm_reach_and_reverse_at_40ms_per_solve(self):
        p, c, state, _, out, seq = self._engage()
        pipe = self._async_ik(p)
        sent = 0
        for i in range(168):
            c.advance_ms(10)
            pipe.poll.return_value = i-sent >= 4
            if i % 2 == 0:
                x = .04*(1-math.cos(i*math.pi/64))
                p.receive(_make_pico_frame(c.now_ns,seq=seq+i+1, grip_l=1.,grip_r=1.,
                          left_pos=(.25+x,.25,1.), right_pos=(.25+x,-.25,1.)))
            n = pipe.send.call_count
            p.step()
            if pipe.send.call_count != n:
                sent = i
            self.assertIn(p.info()["reason"], (None,"ik_pending"))
            delayed = out[max(0, len(out) - 4)]["position"]
            for j, value in zip(DUAL_ARM_INDICES, delayed):
                state.joints[j] = value
        data=np.array([cmd["position"] for cmd in out])
        for arm in (data[:,:5],data[:,5:]):
            d=np.diff(arm,axis=0)
            self.assertLessEqual(np.max(np.abs(d)),.01500001)
            self.assertGreater(np.max(np.ptp(arm,axis=0)),.05)
            self.assertTrue(np.any((d.min(axis=0)<-.001)&(d.max(axis=0)>.001)))
            self.assertGreater(np.count_nonzero(np.max(np.abs(d),axis=1)>.0001),len(d)//3)

    # G1 #330 test_teleop_alignment: poses may coalesce, operator events may not.
    def test_batched_input_preserves_pause_until_regrip(self):
        for event, reason in (("release", "operator_pause"), ("button", "operator_pause"),
                              ("tracking", "tracking_lost"), ("gap", "input_stale")):
            with self.subTest(event=event):
                p, c, _, _, out, seq = self._engage()
                before = out[-1]["position"]
                c.advance_ms(301 if event == "gap" else 10)
                p.receive(_make_pico_frame(c.now_ns, seq=seq+1, grip_l=float(event != "release"),
                          grip_r=1., tracked=event != "tracking", x_pressed=event == "button",
                          a_pressed=event == "button"))
                for i, grip in enumerate((1., 1., 1., 0., 1.), 2):
                    c.advance_ms(10)
                    p.receive(_make_pico_frame(c.now_ns, seq=seq+i, grip_l=grip, grip_r=grip,
                              left_pos=(.30, .25, 1.)))
                    p.step()
                    if i <= 4:
                        self.assertEqual(p.info()["reason"], reason)
                        self.assertFalse(p.info()["engaged"])
                        self.assertEqual(out[-1]["position"], before)
                        self.assertEqual(out[-1]["velocity"], [0.]*10)
                self.assertTrue(p.info()["engaged"])
                self.assertIsNone(p.info()["reason"])

    def test_either_grip_rearms_after_calibration_and_unreachable_target(self):
        for released in ((0., 1.), (1., 0.)):
            with self.subTest(released=released):
                p, c, _, _, out, _ = self._make_plugin("live")
                self.addCleanup(p.halt)
                p.dispatch("start", {"input_topic": COMMAND_TOPIC})
                seq = self._calibrate(p, c, grips=released)
                epoch = p.info()["mapping_epoch"]

                def tick(grips, high=False):
                    nonlocal seq
                    c.advance_ms(30)
                    p.receive(_make_pico_frame(
                        c.now_ns, seq=seq, grip_l=grips[0], grip_r=grips[1],
                        left_pos=(.8, .25, 1.55) if high else (.25, .25, 1.)))
                    seq += 1
                    p.step()

                both = (1., 1.)
                tick(both)
                self.assertTrue(p.info()["engaged"])
                tick(both, high=True)
                self.assertEqual(p.info()["reason"], "ik_target_unreachable")
                tick(both)
                self.assertFalse(p.info()["engaged"])
                for _ in range(2):
                    tick(released)
                    self.assertFalse(p.info()["engaged"])
                    self.assertEqual(out[-1]["velocity"], [0.] * 10)
                    tick(both)
                    self.assertTrue(p.info()["engaged"])
                    self.assertEqual(p.info()["mapping_epoch"], epoch)

    def test_normal_source_coalescing_does_not_pause_following(self):
        p, c, _, _, _, seq = self._engage()
        for offset in (2, 5, 6, 8):
            c.advance_ms(10)
            p.receive(_make_pico_frame(c.now_ns, seq=seq+offset, grip_l=1., grip_r=1.))
            if offset in (5, 8):
                p.step()
                self.assertTrue(p.info()["engaged"])

    # G1 #330 test_teleop_reset: only one continuous, unambiguous press counts.
    def test_conflicting_or_batched_button_release_restarts_long_press(self):
        for action in ("confirm", "reset"):
            for conflict in (True, False):
                with self.subTest(action=action, conflict=conflict):
                    p, c, _, _, out, seq = self._engage()
                    old_epoch = p.info()["mapping_epoch"]
                    for i in range(1, 22):
                        c.advance_ms(100)
                        xa = conflict if i == 9 else action == "confirm"
                        yb = conflict if i == 9 else action == "reset"
                        p.receive(_make_pico_frame(c.now_ns, seq=seq+i, x_pressed=xa,
                                  a_pressed=xa, y_pressed=yb, b_pressed=yb))
                        if i != 9:
                            p.step()
                        if i == 19:
                            self.assertEqual(p.info()["mapping_epoch"], old_epoch)
                            self.assertTrue(p.info()["calibrated"])
                            self.assertTrue(p.motion_active())
                    if action == "confirm":
                        self.assertEqual(p.info()["mapping_epoch"], old_epoch+1)
                        self.assertFalse(p.motion_active())
                        self.assertEqual(out[-1]["weight"], 0.)
                    else:
                        self.assertEqual(p.info()["reason"], "releasing")
                        self.assertFalse(p.info()["calibrated"])

    def test_stale_stream_does_not_reengage_on_fresh_held_grip(self):
        plugin, clock, _, _, outputs, _ = self._make_plugin(mode="live")
        plugin.dispatch("start", {"input_topic": COMMAND_TOPIC})
        seq = self._calibrate(plugin, clock)
        for i in range(4):
            clock.advance_ms(30)
            plugin.receive(_make_pico_frame(clock.now_ns, seq=seq+i,
                            left_pos=(.30, .25, 1.05), grip_l=1., grip_r=1.))
            plugin.step()
            self.assertEqual(plugin.info()["engaged"], i == 0)
            clock.advance_ms(320)
            plugin.step()
        self.assertTrue(all(o["position"] == outputs[0]["position"] for o in outputs))
        plugin.halt()

    def test_spawned_solver_keeps_latest_frame_and_rejects_late_results(self):
        import time
        from teleop_control import _LatestIK
        plugin, clock, _, _, outputs, _ = self._make_plugin(mode="live")
        plugin.dispatch("start", {"input_topic": COMMAND_TOPIC})
        self.addCleanup(plugin.halt)
        seq = self._calibrate(plugin, clock)
        worker = plugin._solver = _LatestIK(plugin._kinematics, True)
        def tick(grip):
            nonlocal seq
            clock.advance_ms(10)
            plugin.receive(_make_pico_frame(clock.now_ns, seq=seq,
                            left_pos=(.30, .25, 1.05), grip_l=grip, grip_r=grip))
            seq += 1
            plugin.step()
        tick(1.)
        self.assertEqual(outputs, [])
        self.assertTrue(worker.conn.poll(10))
        tick(0.)
        self.assertFalse(plugin.info()["engaged"])
        self.assertTrue(worker.conn.poll(5))
        tick(1.)
        self.assertFalse(plugin.info()["engaged"])
        self.assertTrue(worker.conn.poll(5))
        tick(1.)
        self.assertTrue(plugin.info()["engaged"])
        for _ in range(15):
            time.sleep(.01)
            tick(1.)
        self.assertGreater(max(abs(a-b) for a,b in zip(outputs[0]["position"], outputs[-1]["position"])), .0001)
        plugin.halt()
        self.assertFalse(worker.proc.is_alive())

    def test_old_solution_with_new_input_cannot_engage(self):
        from teleop_control import _LatestIK
        plugin, clock, _, _, outputs, _ = self._make_plugin(mode="live")
        self.addCleanup(plugin.halt)
        plugin.dispatch("start", {"input_topic": COMMAND_TOPIC})
        seq = self._calibrate(plugin, clock)
        worker = plugin._solver = _LatestIK(plugin._kinematics, True)
        for i in range(5):
            clock.advance_ms(85)
            plugin.receive(_make_pico_frame(clock.now_ns, seq=seq+i, grip_l=1., grip_r=1.))
            if i == 0:
                plugin.step()
        self.assertTrue(worker.conn.poll(10))
        plugin.step()
        self.assertEqual(plugin.info()["reason"], "ik_stale")
        self.assertEqual(outputs, [])

    def test_restart_closes_child_and_clears_calibration(self):
        plugin, _, _, _, outputs, _ = self._make_plugin()
        plugin._auto_loop = True
        self.addCleanup(plugin.halt)
        for _ in range(2):
            plugin.dispatch("start", {"input_topic": COMMAND_TOPIC})
            child = plugin._solver.proc
            self.assertTrue(child.is_alive())
            self.assertFalse(plugin.info()["calibrated"])
            plugin.halt()
            self.assertFalse(child.is_alive())
            self.assertFalse(plugin._thread.is_alive())
        self.assertEqual(outputs, [])

    def test_solve_once_per_sequence(self):
        from unittest.mock import patch
        plugin, clock, _, _, _, _ = self._make_plugin()
        plugin.dispatch("start", {"input_topic": COMMAND_TOPIC})
        self.addCleanup(plugin.halt)
        seq = self._calibrate(plugin, clock)
        model = plugin._kinematics
        with patch.object(model, "solve_arm_ik", wraps=model.solve_arm_ik) as solve:
            for i in range(10):
                plugin.receive(_make_pico_frame(clock.now_ns, seq=seq+i))
            for _ in range(5):
                plugin.step()
            self.assertEqual(solve.call_count, 2)
            self.assertEqual(plugin._solver.last_key[-1], seq+9)

    def test_lifecycle_requires_input_topic_and_returns_ready(self):
        plugin, _, _, _, _, _ = self._make_plugin()
        err = plugin.dispatch("start", {})
        self.assertEqual(err["state"], "error")
        self.assertEqual(err["code"], "input_topic_required")

        bad = plugin.dispatch("start", {"input_topic": "/wrong/topic"})
        self.assertEqual(bad["state"], "error")

        ok = plugin.dispatch("start", {"input_topic": COMMAND_TOPIC})
        self.assertEqual(ok["state"], "ready")
        self.assertEqual(ok["mode"], "shadow")
        plugin.dispatch("stop", {})
        self.assertEqual(plugin.info()["state"], "idle")

    def test_bridge_never_falls_back_to_core_dds(self):
        import tempfile
        from unittest.mock import patch
        import teleop_control as teleop
        plugin, _, _, _, outputs, _ = self._make_plugin()
        plugin._ros2 = object()
        with tempfile.TemporaryDirectory() as tmp:
            profile = Path(tmp) / "dds.xml"
            with patch.object(teleop, "DEFAULT_FASTDDS_PROFILE", str(profile)):
                for xml in (None, "<bad", "<dds/>"):
                    if xml is not None:
                        profile.write_text(xml)
                    # Must NOT raise in start() so bundle /health stays 200 for the other cards.
                    plugin.start()
                    self.assertIsNone(plugin._robot_node)
                    self.assertFalse(plugin.info()["bridge_available"])
                    self.assertEqual(plugin.info()["last_error"], "teleop_bridge_unavailable")
                    for action, args in (("config", {"mode": "live"}), ("start", {"input_topic": COMMAND_TOPIC})):
                        self.assertEqual(plugin.dispatch(action, args)["code"], "teleop_bridge_unavailable")
            self.assertEqual(outputs, [])
            # Verify multi-transport loopback XML parity with pico/4ultra/identity.py
            multi_loopback = (
                "<dds><profiles>"
                "<transport_descriptors>"
                "<transport_descriptor><transport_id>lo_v4</transport_id><type>UDPv4</type>"
                "<interfaceWhiteList><address>127.0.0.1</address></interfaceWhiteList></transport_descriptor>"
                "<transport_descriptor><transport_id>lo_v6</transport_id><type>UDPv4</type>"
                "<interfaceWhiteList><address>::1</address></interfaceWhiteList></transport_descriptor>"
                "</transport_descriptors>"
                "<participant profile_name='p' is_default_profile='true'><rtps>"
                "<useBuiltinTransports>false</useBuiltinTransports>"
                "<userTransports><transport_id>lo_v4</transport_id><transport_id>lo_v6</transport_id></userTransports>"
                "</rtps></participant>"
                "</profiles></dds>"
            )
            profile.write_text(multi_loopback, encoding="utf8")
            self.assertTrue(teleop._local_dds_profile(profile))
            profile.write_text(multi_loopback.replace("::1", "10.0.0.2"), encoding="utf8")
            self.assertFalse(teleop._local_dds_profile(profile))
            reference = REPO_ROOT / "pico/4ultra/dds-local.xml"
            if reference.is_file():
                self.assertTrue(teleop._local_dds_profile(reference))
                xml = reference.read_text(encoding="utf8")
                for changed in (xml.replace("127.0.0.1", "10.0.0.1"), xml.replace(">false<", ">true<")):
                    profile.write_text(changed, encoding="utf8")
                    self.assertFalse(teleop._local_dds_profile(profile))

    def test_defaults_and_gain_visibility_and_live_lock(self):
        plugin = TeleopControlPlugin(
            {"topics": {"joint_override": "/motion/joint_override_command"}, "plugins": {"teleop_control": {}}},
            "t800",
            ros2=None,
            state=_FakeState(),
            clock=_FakeClock(),
            clock_id="test-boot-clock",
            auto_loop=False,
        )
        info = plugin.info()
        self.assertEqual(info["max_joint_speed_rad_s"], 1.0)
        self.assertEqual(len(info["arm_stiffness"]), 10)
        self.assertEqual(len(info["arm_damping"]), 10)
        schema_props = plugin.get_tool()["configSchema"]["properties"]
        self.assertIn("arm_stiffness", schema_props)
        self.assertIn("arm_damping", schema_props)
        self.assertGreaterEqual(schema_props["arm_stiffness"]["items"]["minimum"], 5.0)
        self.assertGreaterEqual(schema_props["arm_damping"]["items"]["minimum"], 0.1)
        # Zero / below-floor gains must be rejected so live cannot engage with kp=0
        for bad_gains in (
            {"arm_stiffness": [0.0] * 10},
            {"arm_stiffness": [4.9] * 10},
            {"arm_damping": [0.0] * 10},
        ):
            self.assertEqual(plugin.dispatch("config", bad_gains)["state"], "error")
        # Editable while shadow/idle
        updated_kp = [25.0] * 10
        res = plugin.dispatch("config", {"arm_stiffness": updated_kp})
        self.assertEqual(res["arm_stiffness"], updated_kp)
        # Locked while live session is active
        p, _, _, _, _, _ = self._engage()
        orig_kp = list(p.info()["arm_stiffness"])
        blocked = p.dispatch("config", {"arm_stiffness": [10.0] * 10})
        self.assertEqual(blocked["state"], "error")
        self.assertEqual(blocked["code"], "gains_locked_while_live")
        self.assertEqual(p.info()["arm_stiffness"], orig_kp)

    def test_rejected_wire_packet_counted_once(self):
        import json
        p, c, _, _, _, seq = self._engage()
        for count, fields in enumerate(({"device_id": "other"}, {"conn_epoch": 0}), 1):
            p._on_raw_command_str(json.dumps(_make_pico_frame(c.now_ns, seq=seq+count, **fields)))
            self.assertEqual(p.info()["rejected_count"], count)

    def test_config_matches_declared_lower_bounds(self):
        plugin, _, _, _, _, _ = self._make_plugin()
        for name in ("position_scale", "max_joint_speed_rad_s"):
            minimum = plugin.get_tool()["inputSchema"]["properties"][name]["minimum"]
            with self.assertRaises(ValueError):
                plugin._apply_initial_config({name: minimum / 2})
            self.assertEqual(plugin.dispatch("config", {name: minimum / 2})["state"], "error")
            self.assertEqual(plugin.dispatch("config", {name: minimum})[name], minimum)

    def test_speaker_does_not_interrupt_live_arms(self):
        p, c, _, group, _, _ = self._engage()
        group.active = ["speaker"]
        c.advance_ms(10)
        p.step()
        self.assertTrue(p.info()["engaged"])
        group.active.append("joint_override")
        p.step()
        self.assertFalse(p.motion_active())
        self.assertIn("joint_override", p.info()["last_error"])

    def test_invalid_config_rejected(self):
        plugin, _, _, _, _, _ = self._make_plugin()
        for bad in (
            {"max_joint_speed_rad_s": -1.0},
            {"max_joint_speed_rad_s": 0.0},
            {"max_joint_speed_rad_s": float("nan")},
            {"position_scale": 0.0},
            {"position_scale": 1.5},
            {"mode": "turbo"},
        ):
            res = plugin.dispatch("config", bad)
            self.assertEqual(res["state"], "error", f"Expected error for {bad}")

    def test_shadow_mode_never_emits_override_and_publishes_valid_feedback(self):
        plugin, clock, _, _, overrides, feedbacks = self._make_plugin(mode="shadow")
        self.assertEqual(plugin.dispatch("start", {"input_topic": COMMAND_TOPIC})["state"], "ready")
        seq = self._calibrate(plugin, clock)
        self.assertTrue(plugin.info()["calibrated"])

        # Grip both hands and move +10 cm forward/up
        clock.advance_ms(40)
        frame = _make_pico_frame(
            clock.now_ns, seq=seq,
            left_pos=(0.35, 0.25, 1.10), right_pos=(0.35, -0.25, 1.10),
            grip_l=1.0, grip_r=1.0,
        )
        plugin.receive(frame)
        fb = plugin.step()
        self.assertEqual(overrides, [])
        self.assertFalse(plugin.motion_active())
        self.assertEqual(plugin.info()["session_state"], "active")
        self.assertIsNotNone(fb)
        # The wire contract and PICO display schema are distinct checks.
        validated = validate_feedback(
            fb, instance_id="pico_1", clock_id="test-boot-clock", now_ns=clock.now_ns
        )
        self.assertEqual(validated["state"], "active")
        for key in ("measured", "ik"):
            self.assertEqual([len(path) for path in validated["visualization"][key]], [6, 6])
        for packet in feedbacks:
            for key in ("measured", "ik"):
                paths = packet["visualization"][key]
                self.assertIsInstance(paths, list)
                self.assertIn(len(paths), (0, 2))
        pico = REPO_ROOT / "pico/4ultra/ext_vr/feedback.py"
        if pico.is_file():
            import runpy
            validate_display = runpy.run_path(str(pico))["validate_display"]
            for packet in feedbacks:
                validate_display(packet)
        plugin.dispatch("stop", {})

    def test_shadow_high_reach_preserves_requested_targets_without_invalid_ik(self):
        for side in ("left", "right"):
            plugin, clock, _, _, overrides, _ = self._make_plugin(mode="shadow")
            plugin.dispatch("start", {"input_topic": COMMAND_TOPIC})
            seq = self._calibrate(plugin, clock)
            for angle in (0, 45, 90, 110, 130, 0):
                clock.advance_ms(50)
                r = math.radians(angle)
                position = (0.25 + 0.55 * math.sin(r), 0.25 if side == "left" else -0.25,
                            1 + 0.55 * (1 - math.cos(r)))
                plugin.receive(_make_pico_frame(clock.now_ns, seq=seq, grip_l=1., grip_r=1.,
                                                **{side + "_pos": position}))
                seq += 1
                fb = plugin.step()
                vis = fb["visualization"]
                self.assertEqual(len(vis["targets"]), 2)
                if angle >= 90:
                    self.assertEqual(fb["alignment"]["state"], "unreachable")
                    self.assertFalse(fb["alignment"]["ready"])
                    self.assertEqual(vis["ik"], [])
                    self.assertGreater(vis["targets"][int(side == "right")][2], 0.3)
                if angle == 0:
                    self.assertEqual([len(path) for path in vis["ik"]], [6, 6])
            clock.advance_ms(1000)
            stale = plugin.step()["visualization"]
            self.assertEqual(stale["ik"], [])
            self.assertEqual(stale["targets"], [])
            self.assertEqual(overrides, [])
            plugin.dispatch("stop", {})

    def test_source_binding_rejects_second_headset_and_stale_frame_holds(self):
        plugin, clock, _, _, _, _ = self._make_plugin(mode="shadow")
        plugin.dispatch("start", {"input_topic": COMMAND_TOPIC})
        f1 = _make_pico_frame(clock.now_ns, seq=1, instance_id="pico_1", device_id="headset-A")
        self.assertTrue(plugin.receive(f1))

        # Spoofed second headset rejected
        f_other = _make_pico_frame(clock.now_ns, seq=2, instance_id="pico_2", device_id="headset-B")
        with self.assertRaises(ValueError):
            plugin.receive(f_other)

        # Advance 400 ms (> 300 ms limit) without new input -> hold / input_stale
        clock.advance_ms(400)
        plugin.step()
        self.assertEqual(plugin.info()["session_state"], "hold")
        self.assertEqual(plugin.info()["reason"], "input_stale")
        plugin.dispatch("stop", {})

    def test_live_admission_rate_limit_mutual_exclusion_and_yb_release(self):
        plugin, clock, state, group, overrides, _ = self._make_plugin(mode="shadow")
        plugin.dispatch("start", {"input_topic": COMMAND_TOPIC})

        # Dynamic shadow -> live refused when not in lower_body_balance
        state.motion = "pd_stand"
        res = plugin.dispatch("config", {"mode": "live"})
        self.assertEqual(res["state"], "error")
        self.assertEqual(plugin.info()["mode"], "shadow")

        # Refused when another motion card is active
        state.motion = "lower_body_balance"
        group.active = ["gesture"]
        res = plugin.dispatch("config", {"mode": "live"})
        self.assertEqual(res["state"], "error")

        # Refused when an arm motor has an error
        group.active = []
        state.motor_error[15] = 42
        res = plugin.dispatch("config", {"mode": "live"})
        self.assertEqual(res["state"], "error")

        # Admitted once healthy & idle in lower_body_balance
        state.motor_error[15] = 0
        res = plugin.dispatch("config", {"mode": "live"})
        self.assertEqual(res["mode"], "live")
        self.assertTrue(plugin.output_reserved())
        self.assertFalse(plugin.motion_active())

        seq = self._calibrate(plugin, clock)
        # Engage both grips and move arms forward/up over several ticks
        for i in range(1, 15):
            clock.advance_ms(20)
            frame = _make_pico_frame(
                clock.now_ns, seq=seq,
                left_pos=(0.25 + 0.01 * i, 0.25, 1.0 + 0.008 * i),
                right_pos=(0.25 + 0.01 * i, -0.25, 1.0 + 0.008 * i),
                grip_l=1.0, grip_r=1.0,
            )
            plugin.receive(frame)
            plugin.step()
            seq += 1

        self.assertTrue(plugin.motion_active())
        self.assertGreater(len(overrides), 5)
        self.assertEqual(overrides[-1]["joint_indices"], list(DUAL_ARM_INDICES))
        self.assertEqual(overrides[-1]["weight"], 1.0)
        # Verify speed clamp between consecutive live override packets
        max_allowed = 1.5 * 0.02 + 1e-4
        for prev, curr in zip(overrides[:-1], overrides[1:]):
            diff = max(abs(a - b) for a, b in zip(prev["position"], curr["position"]))
            self.assertLessEqual(diff, max_allowed)

        # Release one grip -> hold / operator_pause
        clock.advance_ms(20)
        plugin.receive(_make_pico_frame(clock.now_ns, seq=seq, grip_l=0.0, grip_r=1.0))
        plugin.step()
        seq += 1
        self.assertEqual(plugin.info()["session_state"], "hold")
        self.assertEqual(plugin.info()["reason"], "operator_pause")

        # Hold Y+B for 1.05s with both grips released -> ramps down and publishes weight=0.0 release!
        for _ in range(12):
            clock.advance_ms(100)
            plugin.receive(_make_pico_frame(clock.now_ns, seq=seq, y_pressed=True, b_pressed=True))
            plugin.step()
            seq += 1

        self.assertEqual(plugin.info()["reason"], "releasing")
        self.assertAlmostEqual(overrides[-1]["weight"], 1 / 3)
        clock.advance_ms(50)
        plugin.step()
        self.assertFalse(plugin.motion_active())
        self.assertEqual(overrides[-1]["weight"], 0.0)
        self.assertEqual(plugin.info()["reason"], "authority_released")
        self.assertFalse(plugin.info()["calibrated"])
        plugin.dispatch("stop", {})

    def test_unreachable_live_requires_release_and_does_not_follow_hidden_ik(self):
        plugin, clock, state, _, outputs, _ = self._make_plugin(mode="live")
        plugin.dispatch("start", {"input_topic": COMMAND_TOPIC})
        seq = self._calibrate(plugin, clock)

        def tick(grip, high=False):
            nonlocal seq
            clock.advance_ms(50)
            plugin.receive(_make_pico_frame(
                clock.now_ns, seq=seq, grip_l=grip, grip_r=grip,
                left_pos=(.8, .25, 1.55) if high else (.25, .25, 1.0)))
            seq += 1
            return plugin.step()

        self.assertEqual(tick(1., True)["alignment"]["state"], "unreachable")
        tick(1.)
        self.assertEqual(outputs, [])
        tick(0.)
        tick(1.)
        self.assertTrue(plugin.info()["engaged"])
        before = outputs[-1]["position"]
        tick(1., True)
        self.assertFalse(plugin.info()["engaged"])
        self.assertEqual(outputs[-1]["position"], before)
        tick(1.)
        self.assertFalse(plugin.info()["engaged"])
        self.assertEqual(plugin.info()["reason"], "ik_target_unreachable")
        state.motion = "pd_stand"
        tick(1.)
        self.assertEqual(outputs[-1]["weight"], 0.)
        plugin.dispatch("stop", {})

    def test_leaving_lower_body_balance_mid_session_releases_override_immediately(self):
        plugin, clock, state, _, overrides, _ = self._make_plugin(mode="live")
        self.assertEqual(plugin.dispatch("start", {"input_topic": COMMAND_TOPIC})["state"], "ready")
        seq = self._calibrate(plugin, clock)

        clock.advance_ms(20)
        plugin.receive(_make_pico_frame(clock.now_ns, seq=seq, grip_l=1.0, grip_r=1.0))
        plugin.step()
        seq += 1
        self.assertTrue(plugin.motion_active())

        # Firmware drops out of lower_body_balance -> immediate weight=0 release!
        state.motion = "pd_stand"
        clock.advance_ms(20)
        plugin.receive(_make_pico_frame(clock.now_ns, seq=seq, grip_l=1.0, grip_r=1.0))
        plugin.step()
        self.assertFalse(plugin.motion_active())
        self.assertEqual(overrides[-1]["weight"], 0.0)
        self.assertEqual(plugin.info()["session_state"], "hold")
        plugin.dispatch("stop", {})


if __name__ == "__main__":
    unittest.main(verbosity=2)
