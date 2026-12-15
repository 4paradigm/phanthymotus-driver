"""Offline unit and contract tests for EngineAI T800 PICO dual-arm teleoperation."""

from __future__ import annotations

import copy
import math
import sys
import unittest
from unittest.mock import patch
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
        self.motor_error = [0] * len(T800_JOINT_NAMES)
        self.motor_offline = [False] * len(T800_JOINT_NAMES)
        self.motor_enabled = [True] * len(T800_JOINT_NAMES)

    def teleop_snapshot(self):
        return {key: self._snapshot(key) for key in ("joints", "motion_state", "motor_health", "battery")}

    def teleop_blocker(self):
        return None

    def _snapshot(self, name: str):
        if name == "battery":
            return {"age_sec": .05, "enabled": True, "error_code": 0, "stale": False}
        if name == "motion_state":
            return {"current_motion_task": self.motion, "age_sec": .02, "stale": False}
        if name == "joints":
            return {"joints": [{"idx": i, "q": q} for i, q in enumerate(self.joints)],"state": "running", "stale": self.joints_stale, "age_sec": 0.02}
        if name == "motor_health":
            return {
                "state": "running",
                "stale": False,
                "age_sec": .02, "offline": list(self.motor_offline),
                "enabled": list(self.motor_enabled),
                "error_code": list(self.motor_error),
            }
        return {"state": "no_data", "stale": True}


class _FakeInterruptGroup:
    def __init__(self):
        self.active = []

    def blocking_outputs(self):
        return list(self.active)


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
                    "max_joint_speed_rad_s": 1.0,
                    "entry_blend_sec": 0.2,
                    "release_ramp_sec": 0.15,
                    "feedback_hz": 50.0,
                }
            },
        }
        plugin = TeleopControlPlugin(
            cfg, "t800", ros2=None, state=state, planner=state, clock=clock, clock_id="test-boot-clock", auto_loop=False
        )
        plugin.set_interrupt_group(group)
        overrides = []
        feedbacks = []
        plugin._override_sink = overrides.append
        plugin._feedback_sink = feedbacks.append
        return plugin, clock, state, group, overrides, feedbacks

    def _calibrate(self, plugin, clock, seq_start=1):
        seq = seq_start
        # Hold X+A for 1.05s across multiple fresh frames
        for _ in range(12):
            frame = _make_pico_frame(clock.now_ns, seq=seq, x_pressed=True, a_pressed=True)
            plugin.receive(frame)
            plugin.step()
            seq += 1
            clock.advance_ms(100)
        # Release X+A
        frame = _make_pico_frame(clock.now_ns, seq=seq)
        plugin.receive(frame)
        plugin.step()
        return seq + 1

    def test_combo_overrides_held_grips_and_requires_regrip(self):
        p, c, _, _, out, seq = self._engage()
        for i in range(3):
            c.advance_ms(20)
            p.receive(_make_pico_frame(c.now_ns, seq=seq+i+1, grip_l=1., grip_r=1.,
                                       x_pressed=i==0, a_pressed=i==0))
            p.step()
            self.assertFalse(p.info()["engaged"])
            self.assertEqual(out[-1]["velocity"], [0.]*10)
        for i, grip in enumerate((0., 1.)):
            c.advance_ms(20)
            p.receive(_make_pico_frame(c.now_ns, seq=seq+i+4, grip_l=grip, grip_r=grip))
            p.step()
        self.assertTrue(p.info()["engaged"])

    def test_input_cannot_cross_session_even_during_validation(self):
        import teleop_control
        p, c, *_ = self._make_plugin()
        self.addCleanup(p.halt)
        queued = _make_pico_frame(c.now_ns, seq=1)
        c.advance_ms(1)
        p.dispatch("start", {"input_topic": COMMAND_TOPIC})
        self.assertFalse(p.receive(queued))
        validate = teleop_control.validate_input

        def restart(*args, **kwargs):
            p.halt()
            p.dispatch("start", {"input_topic": COMMAND_TOPIC})
            return validate(*args, **kwargs)

        with patch.object(teleop_control, "validate_input", side_effect=restart):
            self.assertFalse(p.receive(_make_pico_frame(c.now_ns, seq=2)))
        self.assertIsNone(p.info()["bound_device_id"])

    def test_full_model_and_torso_required(self):
        for mutate in (lambda state: state.joints.pop(), lambda state: state.motor_error.__setitem__(12, 42),
                       lambda state: state.joints.__setitem__(12, 10.)):
            p, _, state, _, out, _ = self._make_plugin("live")
            mutate(state)
            self.assertEqual(p.dispatch("start", {"input_topic": COMMAND_TOPIC})["code"],
                             "live_admission_refused")
            self.assertFalse(out)

    def test_stop_during_solve_cannot_publish_late_target(self):
        import threading
        p, c, _, _, out, seq = self._engage()
        c.advance_ms(20)
        p.receive(_make_pico_frame(c.now_ns, seq=seq+1, grip_l=1., grip_r=1.))
        entered, finish = threading.Event(), threading.Event()
        solve = p._solver.update

        def delayed(*args):
            result = solve(*args)
            entered.set()
            finish.wait(3)
            return result

        with patch.object(p._solver, "update", side_effect=delayed):
            worker = threading.Thread(target=p.step)
            worker.start()
            self.assertTrue(entered.wait(2))
            stopper = threading.Thread(target=p.halt)
            stopper.start()
            self.assertTrue(p._closed.wait(2))
            finish.set()
            worker.join(3)
            stopper.join(3)
            self.assertFalse(worker.is_alive() or stopper.is_alive())
        self.assertEqual([v["weight"] for v in out], [1., 0.])
        self.assertFalse(p.output_reserved())

    def test_live_transition_invalidates_preview_anchor(self):
        p, c, _, _, out, _ = self._make_plugin()
        self.addCleanup(p.halt)
        p.dispatch("start", {"input_topic": COMMAND_TOPIC})
        seq = self._calibrate(p, c)
        self.assertTrue(p.info()["calibrated"])
        p.dispatch("config", {"mode": "live"})
        c.advance_ms(20)
        p.receive(_make_pico_frame(c.now_ns, seq=seq, grip_l=1., grip_r=1.))
        p.step()
        self.assertFalse(p.info()["calibrated"])
        self.assertEqual(out, [])

    def test_skeleton_age_and_no_feedback_without_device(self):
        p, c, _, _, _, feedback = self._make_plugin()
        self.addCleanup(p.halt)
        p.dispatch("start", {"input_topic": COMMAND_TOPIC})
        p.step()
        self.assertEqual(feedback, [])
        p.receive(_make_pico_frame(c.now_ns, seq=1))
        p.step()
        self.assertEqual(feedback[-1]["visualization"]["feedback_age_ms"], 20.)

    def test_recheck_feedback_after_solve(self):
        p, c, state, _, out, seq = self._engage()
        solve = p._solver.update

        def finish(*args):
            result = solve(*args)
            state.motor_error[22] = 8216
            return result

        c.advance_ms(20)
        p.receive(_make_pico_frame(c.now_ns, seq=seq+1, grip_l=1., grip_r=1.))
        with patch.object(p._solver, "update", side_effect=finish):
            p.step()
        self.assertEqual([o["weight"] for o in out], [1., 0.])
        self.assertIn("J22", p.info()["first_fault"])

    def test_loopback_profile_validation(self):
        import tempfile
        from teleop_bus import check_profile
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "bus.xml"
            with self.assertRaises(ValueError):
                check_profile(path, 42)
            xml = ('<dds><transport_descriptor><transport_id>lo</transport_id><type>UDPv4</type>'
                   '<interfaceWhiteList><address>127.0.0.1</address></interfaceWhiteList></transport_descriptor>'
                   '<participant is_default_profile="true"><rtps><userTransports><transport_id>lo</transport_id>'
                   '</userTransports><useBuiltinTransports>false</useBuiltinTransports></rtps></participant></dds>')
            path.write_text(xml)
            check_profile(path, 42)
            with self.assertRaises(ValueError):
                check_profile(path, 69)
            path.write_text(xml.replace("127.0.0.1", "0.0.0.0"))
            with self.assertRaises(ValueError):
                check_profile(path, 42)

    def test_bridge_loss_releases_output(self):
        from types import SimpleNamespace
        p, _, _, _, out, _ = self._engage()
        p._fastdds_bridge = SimpleNamespace(running=False)
        p.step()
        self.assertEqual(out[-1]["weight"], 0.)
        self.assertEqual(p.info()["first_fault"], "teleop_bridge_unavailable")

    def test_invalid_feedback_blocks_live_start_and_transition(self):
        for key, change in [
            ("motor_health", {"stale": True}), ("motor_health", {"error_code": [0]*22}),
            ("motor_health", {"enabled": []}), ("motor_health", {"offline": None}),
            ("motion_state", {"stale": True}), ("motion_state", {"age_sec": float("nan")}),
            ("battery", {"age_sec": 1.5}), ("battery", {"enabled": False}),
            ("battery", {"error_code": 8}), ("joints", {"age_sec": .5}), ("joints", {"joints": []}),
        ]:
            with self.subTest(key=key, fields=list(change)):
                p, _, state, _, outputs, _ = self._make_plugin("live")
                snap = state.teleop_snapshot()
                snap[key].update(change)
                state.teleop_snapshot = lambda: snap
                self.assertEqual(p.dispatch("start", {"input_topic": COMMAND_TOPIC})["state"], "error")
                p.dispatch("config", {"mode": "shadow"})
                p.dispatch("start", {"input_topic": COMMAND_TOPIC})
                self.assertEqual(p.dispatch("config", {"mode": "live"})["state"], "error")
                self.assertEqual(outputs, [])
                p.halt()

    def test_no_group_disallows_independent_live(self):
        p, *_ = self._make_plugin("live")
        p.set_interrupt_group(None)
        self.assertEqual(p.dispatch("start", {"input_topic": COMMAND_TOPIC})["state"], "error")

    def _engage(self):
        p, clock, state, group, out, _ = self._make_plugin("live")
        self.addCleanup(p.halt)
        p.dispatch("start", {"input_topic": COMMAND_TOPIC})
        seq = self._calibrate(p, clock)
        clock.advance_ms(20)
        p.receive(_make_pico_frame(clock.now_ns, seq=seq, grip_l=1., grip_r=1.))
        p.step()
        self.assertTrue(p.info()["engaged"])
        return p, clock, state, group, out, seq

    def test_fault_releases_even_in_hold_and_keeps_cause(self):
        p, clock, state, _, out, seq = self._engage()
        state.motor_error[22] = 8216
        clock.advance_ms(10)
        p.receive(_make_pico_frame(clock.now_ns, seq=seq+1))
        p.step()
        self.assertEqual(out[-1]["weight"], 0.)
        self.assertIn("8216", p.info()["first_fault"])
        state.motor_error[22] = 0
        p.step()
        self.assertIn("J22", p.info()["first_fault"])
        self.assertFalse(p.info()["calibrated"])

    def test_failed_release_blocks_restart_until_stop_retry(self):
        p, _, _, _, out, _ = self._engage()
        p._override_sink = None
        p.halt()
        self.assertTrue(p.output_reserved())
        self.assertEqual(p.dispatch("start", {"input_topic": COMMAND_TOPIC})["state"], "error")
        p._override_sink = out.append
        p.halt()
        self.assertFalse(p.output_reserved())
        self.assertEqual(out[-1]["weight"], 0.)
        self.assertEqual(p.dispatch("start", {"input_topic": COMMAND_TOPIC})["state"], "ready")

    def test_button_break_between_ticks_resets_timer(self):
        for buttons in ({"x_pressed": True, "a_pressed": True}, {"y_pressed": True, "b_pressed": True}):
            p, c, *_ = self._make_plugin()
            p.dispatch("start", {"input_topic": COMMAND_TOPIC})
            for i in range(11):
                if i == 5:
                    p.receive(_make_pico_frame(c.now_ns, seq=2*i))
                p.receive(_make_pico_frame(c.now_ns, seq=2*i+1, **buttons))
                p.step()
                c.advance_ms(100)
            self.assertFalse(p.info()["calibrated"])
            self.assertNotEqual(p.info()["reason"], "authority_released")
            p.halt()

    def test_halt_preempts_timed_release(self):
        p, c, _, _, out, _ = self._engage()
        p._relinquish_authority(c.now_ns)
        c.advance_ms(75)
        p.step()
        self.assertAlmostEqual(out[-1]["weight"], .5)
        p.halt()
        self.assertEqual(out[-1]["weight"], 0.)
        size = len(out)
        c.advance_ms(100)
        p.step()
        self.assertEqual(len(out), size)

    def test_exception_during_output_releases_and_requires_new_baseline(self):
        p, c, _, _, out, seq = self._engage()

        def fail_motion(payload):
            if payload["weight"]:
                raise RuntimeError("transport error")
            out.append(payload)

        p._override_sink = fail_motion
        c.advance_ms(20)
        p.receive(_make_pico_frame(c.now_ns, seq=seq+1, grip_l=1., grip_r=1.))
        p.step()
        self.assertEqual(out[-1]["weight"], 0.)
        self.assertIn("transport error", p.info()["first_fault"])
        self.assertFalse(p.info()["calibrated"])

    def test_feedback_loss_during_release_preempts_ramp(self):
        p, c, state, _, out, _ = self._engage()
        p._relinquish_authority(c.now_ns)
        state.joints_stale = True
        c.advance_ms(10)
        p.step()
        self.assertEqual(out[-1]["weight"], 0.)
        self.assertEqual(p.info()["first_fault"], "joint_state_stale")

    def test_repeated_frame_cannot_finish_combo(self):
        p, c, *_ = self._make_plugin()
        p.dispatch("start", {"input_topic": COMMAND_TOPIC})
        self.addCleanup(p.halt)
        for i in range(10):
            p.receive(_make_pico_frame(c.now_ns, seq=i+1, x_pressed=True, a_pressed=True))
            p.step()
            c.advance_ms(100)
        p.step()
        self.assertFalse(p.info()["calibrated"])

    def test_driver_snapshot_and_shared_motion_gate(self):
        from test_device_contract import CONFIG, FakeRos, load_device
        from test_contracts import load_main_without_ros
        from types import SimpleNamespace
        import threading

        device = load_device()
        state = device.StatePlugin(CONFIG, "robot", FakeRos())
        state._on_joints(SimpleNamespace(position=[0.]*25, velocity=[0.]*25, torque=[0.]*25))
        state._on_motion(SimpleNamespace(current_motion_task="lower_body_balance",
                                         available_transition_motions=[]))
        state._on_motor_debug(SimpleNamespace(
            mos_temperature=[], motor_temperature=[], voltage=[], current=[],
            error_code=[0]*25, offline=[False]*25, enable=[True]*25))
        state._on_power(SimpleNamespace(enable=True, percentage=.8, voltage=50.,
                                        current=1., current_limit=3., error_code=0))
        planner = device.JointPlanPlugin(CONFIG, "robot", FakeRos(), state)
        planner.start()
        self.assertEqual(planner.teleop_blocker(), "joint_plan_stale")
        def report(request, status):
            planner._on_state(SimpleNamespace(request_id=request, status=status, progress=0.))
        report(0, 1)
        self.assertIsNone(planner.teleop_blocker())
        planner.dispatch("plan", {"joint_indices": [13], "target_positions": [0.]})
        self.assertEqual(planner.teleop_blocker(), "joint_plan_pending")
        report(1, 1)
        self.assertEqual(planner.teleop_blocker(), "joint_plan_pending")
        report(1, 2)
        self.assertEqual(planner.teleop_blocker(), "joint_plan_not_idle")
        report(1, 1)
        self.assertIsNone(planner.teleop_blocker())
        cls = load_main_without_ros().T800DeviceBundle
        bundle = cls.__new__(cls)
        bundle._motion_gate = threading.Lock()
        bundle._motion_events = None
        group = bundle._motion_interrupt_group = device.MotionInterruptGroup()
        p, *_ = self._make_plugin("live")
        self.addCleanup(p.halt)
        p._state = state
        p._planner = planner
        p.set_interrupt_group(group)
        other = SimpleNamespace(get_tool=lambda: {"name": "gesture", "type": "actuator", "inputSchema": {}},
                                dispatch=lambda *_: {"state": "called"})
        bundle._active_plugins = [p, other]
        busy = [True]
        group.register("gesture", lambda: {}, lambda: busy[0])
        group.register("teleop_control", p.halt, p.output_reserved)
        args = {"action": "start", "input_topic": COMMAND_TOPIC}
        self.assertIn("error", bundle.dispatch("teleop_control", args))
        busy[0] = False
        with bundle._motion_gate:
            self.assertIn("error", bundle.dispatch("teleop_control", args))
        self.assertEqual(bundle.dispatch("teleop_control", args)["state"], "ready")
        self.assertIn("error", bundle.dispatch("gesture", {"action": "sequence"}))
        self.assertEqual(bundle.dispatch("gesture", {"action": "start"})["state"], "called")
        report(2, 2)
        p.step()
        self.assertEqual(p.info()["first_fault"], "joint_plan_not_idle")
        with bundle._motion_gate:
            self.assertEqual(bundle.dispatch("teleop_control", {"action": "stop"})["state"], "idle")
        self.assertEqual(bundle.dispatch("gesture", {"action": "sequence"})["state"], "called")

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

    def test_arm_bounds_match_t800_urdf(self):
        kin = T800ArmKinematics()
        limits = np.vstack([np.array(kin.limits(side)).T for side in ("left", "right")])
        np.testing.assert_allclose(limits, [T800_JOINT_POSITION_LIMITS[i] for i in DUAL_ARM_INDICES])

    def test_envelope_rejects_bad_target_and_changed_measurement(self):
        for value, drift, reason in [(2.619, 0, "joint_limit"), (np.nan, 0, "nonfinite"),
                                     (0, .003, "exceeded")]:
            plugin, _, _, _, out, _ = self._make_plugin("live")
            target, measured = np.zeros(10), [0.] * 25
            target[-1], measured[22] = value, drift
            plugin._emit_live_target(target, measured, 10**9, freshly_engaged=True,
                                     snapshot=(np.zeros(10), np.zeros(10)))
            self.assertEqual(plugin._session_reason, "motion_envelope_" + reason)
            self.assertTrue(plugin._ready_after_release)
            self.assertFalse(out)

    def test_g1_filter_and_per_joint_step_after_gap(self):
        plugin, _, _, _, out, _ = self._make_plugin("live")
        target = np.zeros(10)
        target[:2] = [.1, 1.]
        for t in (1, 2):
            plugin._emit_live_target(target, [0.] * 25, t * 10**9, freshly_engaged=t == 1,
                                     snapshot=(np.zeros(10), np.zeros(10)))
        self.assertEqual(out[0]["position"], [0.] * 10)
        self.assertAlmostEqual(out[1]["position"][0], -.1 * math.expm1(-.05 / .12))
        self.assertAlmostEqual(out[1]["position"][1], .05)
        self.assertLessEqual(max(map(abs, out[1]["velocity"])), 1.)

    def test_publish_failure_does_not_advance_command(self):
        plugin, _, _, _, _, _ = self._make_plugin("live")
        plugin._override_sink = None
        with self.assertRaisesRegex(RuntimeError, "override_publisher_unavailable"):
            plugin._emit_live_target(np.zeros(10), [0.] * 25, 10**9, freshly_engaged=True,
                                     snapshot=(np.zeros(10), np.zeros(10)))
        self.assertIsNone(plugin._output.previous)
        self.assertFalse(plugin._output.active)

    def test_invalid_config_rejected(self):
        plugin, _, _, _, _, _ = self._make_plugin()
        for bad in (
            {"max_joint_speed_rad_s": 1.01},
            {"max_joint_speed_rad_s": -1.0},
            {"max_joint_speed_rad_s": 0.0},
            {"max_joint_speed_rad_s": float("nan")},
            {"position_scale": .09},
            {"max_joint_speed_rad_s": .09},
            {"max_joint_speed_rad_s": 10**400},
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
        max_allowed = 1.0 * 0.02 + 1e-4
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

        self.assertTrue(plugin.motion_active())
        self.assertAlmostEqual(overrides[-1]["weight"], 1/3)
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
