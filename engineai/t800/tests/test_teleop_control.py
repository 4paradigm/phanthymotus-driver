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
        self.motor_error = [0] * len(T800_JOINT_NAMES)
        self.motor_offline = [False] * len(T800_JOINT_NAMES)
        self.motor_enabled = [True] * len(T800_JOINT_NAMES)

    def current_motion(self):
        return self.motion, ["pd_stand", "lower_body_balance", "rl_basic"]

    def joint_positions(self):
        return list(self.joints)

    def _snapshot(self, name: str):
        if name == "joints":
            return {"state": "running", "stale": self.joints_stale, "age_sec": 0.02}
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
