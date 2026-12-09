"""Unit tests for Panther PICO 4 Ultra dual-arm teleoperation (teleop_control)."""

from __future__ import annotations

import math
import sys
import unittest
from pathlib import Path

import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[3]
PANTHER_DIR = Path(__file__).resolve().parents[1]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))
if str(PANTHER_DIR) not in sys.path:
    sys.path.insert(0, str(PANTHER_DIR))

from common.teleop_contract import (
    COMMAND_SCHEMA,
    COMMAND_TOPIC,
    TRACKING_FRAME,
    validate_feedback,
)
from teleop_control import TeleopControlPlugin
from teleop_kinematics import PantherArmKinematics, RelativeMapping


class _FakeClock:
    def __init__(self, start_ns: int = 10_000_000_000):
        self.now_ns = start_ns

    def __call__(self) -> int:
        return self.now_ns

    def advance_ms(self, ms: float) -> int:
        self.now_ns += int(ms * 1_000_000)
        return self.now_ns


class _FakePantherDevice:
    def __init__(self, initial_q16: list[float] | None = None):
        self._joint_limits = {}
        self.q16 = list(initial_q16) if initial_q16 is not None else [
            0.0, -0.3, 0.3, 0.0, -0.8, 0.0, 0.0, 0.0,
            0.0, -0.3, -0.3, 0.0, -0.8, 0.0, 0.0, 0.0,
        ]
        self.prepared_live: list[bool] = []
        self.released = 0
        self.arm_cmds: list[list[float]] = []
        self.gripper_cmds: list[tuple[str, float]] = []

    def arm_joint_positions(self) -> list[float]:
        return list(self.q16)

    def teleop_prepare(self, live: bool = True) -> dict:
        self.prepared_live.append(live)
        return {"controllers": {"dual_arm_forward_position_controller": "active"}}

    def teleop_release(self) -> None:
        self.released += 1

    def teleop_publish_arms(self, positions_16: list[float]) -> None:
        assert len(positions_16) == 16
        self.arm_cmds.append(list(positions_16))
        self.q16 = list(positions_16)

    def teleop_publish_gripper(self, side: str, position: float) -> None:
        self.gripper_cmds.append((side, position))


def _make_frame(
    *,
    seq: int,
    received_ns: int,
    clock_id: str = "test-boot-id",
    left_pos=(0.2, 0.25, 1.0),
    right_pos=(0.2, -0.25, 1.0),
    left_grip: float = 0.0,
    right_grip: float = 0.0,
    left_trigger: float = 0.0,
    right_trigger: float = 0.0,
    x_pressed: bool = False,
    a_pressed: bool = False,
    y_pressed: bool = False,
    b_pressed: bool = False,
    tracked: bool = True,
    head_yaw_rad: float = 0.0,
    space_epoch: int = 1,
) -> dict:
    hq = [0.0, 0.0, math.sin(head_yaw_rad / 2.0), math.cos(head_yaw_rad / 2.0)]
    return {
        "schema": COMMAND_SCHEMA,
        "kind": "input",
        "instance_id": "teleop_device",
        "device_id": "pico-4ultra-01",
        "clock_id": clock_id,
        "sequence": seq,
        "connection_epoch": 1,
        "space_epoch": space_epoch,
        "received_monotonic_ns": received_ns,
        "source_monotonic_ns": received_ns - 5_000_000,
        "tracking_frame": TRACKING_FRAME,
        "head_reference": {
            "tracked": tracked,
            "position": [0.0, 0.0, 1.6] if tracked else None,
            "orientation_xyzw": hq if tracked else None,
        },
        "left": {
            "tracked": tracked,
            "position": list(left_pos) if tracked else None,
            "orientation_xyzw": [0.0, 0.0, 0.0, 1.0] if tracked else None,
            "grip": left_grip,
            "trigger": left_trigger,
            "controls": {
                "buttons": {
                    "x": {"available": True, "pressed": x_pressed},
                    "y": {"available": True, "pressed": y_pressed},
                }
            },
        },
        "right": {
            "tracked": tracked,
            "position": list(right_pos) if tracked else None,
            "orientation_xyzw": [0.0, 0.0, 0.0, 1.0] if tracked else None,
            "grip": right_grip,
            "trigger": right_trigger,
            "controls": {
                "buttons": {
                    "a": {"available": True, "pressed": a_pressed},
                    "b": {"available": True, "pressed": b_pressed},
                }
            },
        },
    }


class TestPantherTeleopKinematics(unittest.TestCase):
    def test_urdf_chains_and_ik_accuracy(self):
        kin = PantherArmKinematics()
        self.assertEqual(len(kin.chains["left"]), 8)
        self.assertEqual(len(kin.chains["right"]), 8)

        for side, q0 in (
            ("left", [0.0, -0.3, 0.3, 0.0, -0.8, 0.0, 0.0, 0.0]),
            ("right", [0.0, -0.3, -0.3, 0.0, -0.8, 0.0, 0.0, 0.0]),
        ):
            pose0 = kin.ee_pose_7(side, q0)
            target = list(pose0)
            target[0] += 0.05  # +5 cm forward
            target[2] += 0.04  # +4 cm up
            q_sol, pos_err, rot_err = kin.solve_ik(side, q0, target, max_iters=20)
            self.assertLess(pos_err, 0.002, f"{side} pos_err={pos_err}")
            self.assertLess(rot_err, 0.05, f"{side} rot_err={rot_err}")
            # Strictly within URDF limits
            for idx, spec in enumerate(kin.chains[side]):
                self.assertGreaterEqual(q_sol[idx], spec.lower - 1e-9)
                self.assertLessEqual(q_sol[idx], spec.upper + 1e-9)

    def test_relative_mapping_head_yaw_alignment(self):
        mapping = RelativeMapping(scale=1.0)
        # Operator facing +90 deg (world +Y)
        f0 = _make_frame(seq=1, received_ns=1_000, head_yaw_rad=math.pi / 2.0, left_pos=(0.0, 0.0, 1.0))
        robot_poses = ([0.3, 0.2, -0.3, 0.0, 0.0, 0.0, 1.0], [0.3, -0.2, -0.3, 0.0, 0.0, 0.0, 1.0])
        mapping.calibrate(f0, robot_poses)
        # Operator moves left hand +0.1 m along world +Y (operator's forward)
        f1 = _make_frame(seq=2, received_ns=2_000, head_yaw_rad=math.pi / 2.0, left_pos=(0.0, 0.1, 1.0))
        left_t, _ = mapping.targets(f1)
        self.assertAlmostEqual(left_t[0], 0.4, places=5)
        self.assertAlmostEqual(left_t[1], 0.2, places=5)


class TestPantherTeleopControl(unittest.TestCase):
    def test_start_requires_input_topic(self):
        clock = _FakeClock()
        dev = _FakePantherDevice()
        plugin = TeleopControlPlugin(dev, {"mode": "live"}, clock=clock, clock_id="test-boot-id", use_bus=False)
        res = plugin.dispatch("start", {})
        self.assertEqual(res["state"], "error")
        self.assertEqual(res["reason"], "input_topic_required")

    def test_full_teleop_lifecycle_calibrate_engage_pause_reset_and_feedback(self):
        clock = _FakeClock()
        dev = _FakePantherDevice()
        plugin = TeleopControlPlugin(
            dev,
            {"mode": "live", "position_scale": 0.7, "max_joint_speed_deg_s": 60.0, "enable_gripper": True},
            clock=clock,
            clock_id="test-boot-id",
            use_bus=False,
        )
        res = plugin.dispatch("start", {"input_topic": COMMAND_TOPIC})
        self.assertEqual(res["state"], "ready")
        self.assertEqual(dev.prepared_live, [True])

        # Hold X+A for 1.1s (steps of 200 ms) -> calibrate
        seq = 1
        for _ in range(7):
            frame = _make_frame(seq=seq, received_ns=clock.now_ns, x_pressed=True, a_pressed=True)
            self.assertTrue(plugin.receive(frame))
            plugin.step()
            seq += 1
            clock.advance_ms(200)
        self.assertEqual(plugin.info()["state"], "ready")
        self.assertTrue(plugin.info()["mapped"])
        self.assertEqual(plugin.info()["reason"], "release_buttons_then_regrip")

        # Release X+A, press both grips and move hands forward + squeeze triggers
        for step_idx in range(5):
            dx = 0.02 * (step_idx + 1)
            frame = _make_frame(
                seq=seq,
                received_ns=clock.now_ns,
                left_pos=(0.2 + dx, 0.25, 1.0),
                right_pos=(0.2 + dx, -0.25, 1.0),
                left_grip=0.9,
                right_grip=0.9,
                left_trigger=0.8,
                right_trigger=0.4,
            )
            self.assertTrue(plugin.receive(frame))
            plugin.step()
            seq += 1
            clock.advance_ms(20)

        self.assertEqual(plugin.info()["state"], "active")
        self.assertEqual(len(dev.arm_cmds), 5)
        self.assertTrue(any(side == "left" and abs(pos - 0.8) < 1e-6 for side, pos in dev.gripper_cmds))
        self.assertTrue(any(side == "right" and abs(pos - 0.4) < 1e-6 for side, pos in dev.gripper_cmds))

        # Validate feedback strictly against common.teleop_contract.validate_feedback
        fb = plugin.feedback()
        validate_feedback(fb, instance_id="teleop_device", clock_id="test-boot-id", now_ns=clock.now_ns)

        # Release one grip -> hold (operator_pause), no new arm command
        prev_cmds = len(dev.arm_cmds)
        frame = _make_frame(seq=seq, received_ns=clock.now_ns, left_grip=0.9, right_grip=0.1)
        self.assertTrue(plugin.receive(frame))
        plugin.step()
        seq += 1
        self.assertEqual(plugin.info()["state"], "hold")
        self.assertEqual(plugin.info()["reason"], "operator_pause")
        self.assertEqual(len(dev.arm_cmds), prev_cmds)

        # Re-engage then let input go stale (>300ms) -> hold (input_stale)
        clock.advance_ms(20)
        frame = _make_frame(seq=seq, received_ns=clock.now_ns, left_grip=0.9, right_grip=0.9)
        self.assertTrue(plugin.receive(frame))
        plugin.step()
        seq += 1
        self.assertEqual(plugin.info()["state"], "active")
        clock.advance_ms(400)
        plugin.step()
        self.assertEqual(plugin.info()["state"], "hold")
        self.assertEqual(plugin.info()["reason"], "input_stale")

        # Y+B long press (1.2s) -> reset anchor
        for _ in range(7):
            frame = _make_frame(seq=seq, received_ns=clock.now_ns, y_pressed=True, b_pressed=True)
            self.assertTrue(plugin.receive(frame))
            plugin.step()
            seq += 1
            clock.advance_ms(200)
        self.assertFalse(plugin.info()["mapped"])
        self.assertEqual(plugin.info()["reason"], "waiting_baseline_confirmation")

        # Stop cleanly releases device
        stop_res = plugin.dispatch("stop", {})
        self.assertEqual(stop_res["state"], "idle")
        self.assertEqual(dev.released, 1)

    def test_shadow_mode_computes_ik_without_publishing(self):
        clock = _FakeClock()
        dev = _FakePantherDevice()
        plugin = TeleopControlPlugin(
            dev,
            {"mode": "shadow", "position_scale": 0.7},
            clock=clock,
            clock_id="test-boot-id",
            use_bus=False,
        )
        plugin.dispatch("start", {"input_topic": COMMAND_TOPIC})
        seq = 1
        for _ in range(7):
            plugin.receive(_make_frame(seq=seq, received_ns=clock.now_ns, x_pressed=True, a_pressed=True))
            plugin.step()
            seq += 1
            clock.advance_ms(200)
        plugin.receive(_make_frame(seq=seq, received_ns=clock.now_ns, left_grip=0.9, right_grip=0.9, left_trigger=0.9))
        plugin.step()
        self.assertEqual(plugin.info()["state"], "active")
        self.assertEqual(plugin.info()["applied_sequence"], 1)
        self.assertEqual(len(dev.arm_cmds), 0)
        self.assertEqual(len(dev.gripper_cmds), 0)


if __name__ == "__main__":
    unittest.main()
