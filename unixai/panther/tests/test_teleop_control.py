"""Unit tests for Panther PICO 4 Ultra dual-arm teleoperation (teleop_control)."""

from __future__ import annotations

import io
import json
import math
import runpy
import xml.etree.ElementTree as ET
import sys
import tempfile
import threading
import time
import unittest
from http.client import HTTPMessage
from pathlib import Path
from types import SimpleNamespace
from unittest import mock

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
from teleop_kinematics import (
    DEFAULT_URDF_PATH,
    LEFT_ARM_JOINTS,
    RIGHT_ARM_JOINTS,
    PantherArmKinematics,
    RelativeMapping,
    load_arm_chains,
)


class _FakeClock:
    def __init__(self, start_ns: int = 10_000_000_000):
        self.now_ns = start_ns

    def __call__(self) -> int:
        return self.now_ns

    def advance_ms(self, ms: float) -> int:
        self.now_ns += int(ms * 1_000_000)
        return self.now_ns


def _default_live_limits() -> dict[str, tuple[float, float]]:
    chains = load_arm_chains()
    return {
        spec.name: (spec.lower, spec.upper)
        for chain in chains.values()
        for spec in chain
    }


class _FakePantherDevice:
    def __init__(
        self,
        initial_q16: list[float] | None = None,
        joint_limits: dict[str, tuple[float, float]] | None = None,
    ):
        self._joint_limits = (
            _default_live_limits() if joint_limits is None else dict(joint_limits)
        )
        self.q16 = list(initial_q16) if initial_q16 is not None else [
            0.0, -0.3, 0.3, 0.0, -0.8, 0.0, 0.0, 0.0,
            0.0, -0.3, -0.3, 0.0, -0.8, 0.0, 0.0, 0.0,
        ]
        self.prepared_live: list[bool] = []
        self.released = 0
        self.teleop_active = False
        self.grippers_owned = False
        self.arm_cmds: list[list[float]] = []
        self.gripper_cmds: list[tuple[str, float]] = []

    def arm_joint_positions(self, *, max_age_s: float = 2.0) -> list[float]:
        return list(self.q16)

    def teleop_replay_positions(self) -> list[float]:
        assert self.teleop_active
        return self.arm_joint_positions()

    def teleop_joint_limits(self):
        return dict(self._joint_limits or {})

    def teleop_prepare(self, live: bool = True, *, enable_gripper: bool = True) -> dict:
        ordered = (*LEFT_ARM_JOINTS, *RIGHT_ARM_JOINTS)
        if not self._joint_limits:
            raise RuntimeError("live /robot_description limits are required for teleop_control")
        missing = [name for name in ordered if name not in self._joint_limits]
        if missing:
            raise RuntimeError(
                f"live /robot_description limits missing arm joints: {', '.join(missing)}"
            )
        self.prepared_live.append(live)
        self.teleop_active = live
        self.grippers_owned = live and enable_gripper
        return {"controllers": {"dual_arm_forward_position_controller": "active"}}

    def teleop_set_gripper_enabled(self, enabled: bool) -> None:
        self.grippers_owned = self.teleop_active and enabled

    def teleop_release(self) -> None:
        self.released += 1
        self.teleop_active = False
        self.grippers_owned = False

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


def _independent_urdf_fk(side: str, q: list[float], include_tool: bool = True) -> tuple[np.ndarray, np.ndarray]:
    """Independent 4x4 homogeneous transform FK directly from panther.urdf."""
    root = ET.parse(str(DEFAULT_URDF_PATH)).getroot()
    joints = {j.attrib["name"]: j for j in root.findall("joint") if "name" in j.attrib}

    def _rpy_mat(r: float, p: float, y: float) -> np.ndarray:
        cr, sr = math.cos(r), math.sin(r)
        cp, sp = math.cos(p), math.sin(p)
        cy, sy = math.cos(y), math.sin(y)
        rz = np.array([[cy, -sy, 0.0], [sy, cy, 0.0], [0.0, 0.0, 1.0]])
        ry = np.array([[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]])
        rx = np.array([[1.0, 0.0, 0.0], [0.0, cr, -sr], [0.0, sr, cr]])
        return rz @ ry @ rx

    def _tf(xyz: tuple[float, ...], rpy: tuple[float, ...]) -> np.ndarray:
        mat = np.eye(4, dtype=np.float64)
        mat[:3, :3] = _rpy_mat(*rpy)
        mat[:3, 3] = xyz
        return mat

    def _axis_angle_tf(axis: tuple[float, ...], angle: float) -> np.ndarray:
        ax = np.asarray(axis, dtype=np.float64)
        ax = ax / np.linalg.norm(ax)
        ux, uy, uz = ax
        c, s = math.cos(angle), math.sin(angle)
        k = np.array([[0.0, -uz, uy], [uz, 0.0, -ux], [-uy, ux, 0.0]])
        mat = np.eye(4, dtype=np.float64)
        mat[:3, :3] = c * np.eye(3) + s * k + (1.0 - c) * np.outer(ax, ax)
        return mat

    actuated = LEFT_ARM_JOINTS if side == "left" else RIGHT_ARM_JOINTS
    fixed_tail = (
        ("left_connector_joint", "joint_lf_motor")
        if side == "left"
        else ("right_connector_joint", "joint_rf_motor")
    )
    t_total = np.eye(4, dtype=np.float64)
    for jname, angle in zip(actuated, q):
        el = joints[jname]
        orig = el.find("origin")
        xyz = tuple(float(v) for v in (orig.attrib.get("xyz", "0 0 0") if orig is not None else "0 0 0").split())
        rpy = tuple(float(v) for v in (orig.attrib.get("rpy", "0 0 0") if orig is not None else "0 0 0").split())
        ax_el = el.find("axis")
        axis = tuple(float(v) for v in (ax_el.attrib.get("xyz", "0 0 1") if ax_el is not None else "0 0 1").split())
        t_total = t_total @ _tf(xyz, rpy) @ _axis_angle_tf(axis, angle)

    if include_tool:
        for jname in fixed_tail:
            el = joints[jname]
            orig = el.find("origin")
            xyz = tuple(float(v) for v in (orig.attrib.get("xyz", "0 0 0") if orig is not None else "0 0 0").split())
            rpy = tuple(float(v) for v in (orig.attrib.get("rpy", "0 0 0") if orig is not None else "0 0 0").split())
            t_total = t_total @ _tf(xyz, rpy)

    return t_total[:3, 3], t_total[:3, :3]


class TestPantherHTTP(unittest.TestCase):
    def setUp(self):
        with mock.patch("common.logsafe.install"):
            panther_handler = runpy.run_path(str(PANTHER_DIR / "main.py"))["panther_handler"]

        self.bundle = mock.Mock()
        self.bundle.dispatch.return_value = {"ok": True}
        handler = panther_handler(self.bundle)
        self.bundle.get_all_tools.assert_not_called()
        self.request = handler.__new__(handler)
        self.request.send_json = mock.Mock()

    def call(self, name, peer, origin=None):
        req = self.request
        req.path = "/mcp"
        req.client_address = (peer, 1234)
        raw = json.dumps({"id": 1, "method": "tools/call", "params": {"name": name}}).encode()
        req.rfile = io.BytesIO(raw)
        req.headers = HTTPMessage()
        req.headers["Content-Length"] = str(len(raw))
        if origin is not None:
            req.headers["origin"] = origin
        req.send_json.reset_mock()
        req.do_POST()
        return req.send_json.call_args.args[1]

    def test_control_requires_loopback_and_no_origin(self):
        for tool in ("teleop_control", "panther_teaching"):
            for peer, origin in (("192.0.2.1", None), ("127.0.0.1", "https://example.org"), ("::1", "")):
                self.bundle.dispatch.reset_mock()
                err = self.call(tool, peer, origin)["error"]
                self.assertEqual(err["code"], -32600)
                self.assertIn(tool, err["message"])
                self.bundle.dispatch.assert_not_called()
            for peer in ("127.0.0.1", "::1"):
                self.assertIn("result", self.call(tool, peer))
        self.assertIn("result", self.call("battery", "192.0.2.1"))

    def test_upload_is_bounded_and_precedes_rpc(self):
        from common.skill_workbench.package import MAX_ARCHIVE

        self.request.path = "/file/upload"
        with mock.patch("common.file_intake.serve_upload", return_value=True) as upload:
            self.request.do_POST()
            upload.assert_called_once_with(self.request, max_bytes=MAX_ARCHIVE)
        self.bundle.dispatch.assert_not_called()


class TestPantherTeleopKinematics(unittest.TestCase):
    def test_rotation_round_trip_including_half_turns(self):
        from common.control import rotation

        for q in (*np.eye(4), [0.1, -0.3, 0.2, 0.7]):
            matrix = rotation.quat_xyzw_to_rot(q)
            unit = rotation.rot_to_quat_xyzw(matrix)
            np.testing.assert_allclose(rotation.quat_xyzw_to_rot(unit), matrix, atol=1e-12)
            np.testing.assert_allclose(rotation.quat_rotate(unit, [1, 0, 0]),
                                       np.asarray(matrix)[:, 0], atol=1e-12)

    def test_cached_jacobian_matches_tool_tip_finite_differences(self):
        kin = PantherArmKinematics()
        for side in ("left", "right"):
            q = np.linspace(-0.3, 0.4, 8)
            _, _, jac = kin.fk_and_jacobian(side, q)
            for j, delta in enumerate(np.eye(8) * 1e-6):
                plus = np.asarray(kin.ee_pose_7(side, q + delta)[:3])
                minus = np.asarray(kin.ee_pose_7(side, q - delta)[:3])
                np.testing.assert_allclose(jac[:3, j], (plus - minus) / 2e-6, atol=1e-8)


    def test_urdf_chains_and_ik_accuracy(self):
        kin = PantherArmKinematics()
        self.assertEqual(len(kin.chains["left"]), 8)
        self.assertEqual(len(kin.chains["right"]), 8)
        self.assertEqual(len(kin.tool_transforms["left"]), 2)
        self.assertEqual(len(kin.tool_transforms["right"]), 2)

        for side, q0 in (
            ("left", [0.0, -0.3, 0.3, 0.0, -0.8, 0.0, 0.0, 0.0]),
            ("right", [0.0, -0.3, -0.3, 0.0, -0.8, 0.0, 0.0, 0.0]),
        ):
            # FK must match independent 4x4 URDF tool-frame transform (link_lf / link_rf),
            # and must differ from the upstream link_la7 / link_ra7 wrist origin by ~8.8 cm.
            pos_fk, rot_fk, _ = kin.fk_and_jacobian(side, q0)
            pos_ref, rot_ref = _independent_urdf_fk(side, q0, include_tool=True)
            pos_wrist, _ = _independent_urdf_fk(side, q0, include_tool=False)
            self.assertLess(float(np.linalg.norm(pos_fk - pos_ref)), 1e-6)
            self.assertLess(float(np.linalg.norm(rot_fk - rot_ref)), 1e-6)
            self.assertGreater(float(np.linalg.norm(pos_fk - pos_wrist)), 0.08)

            # Build a wrist-rotation target at the actual physical tool frame via independent FK:
            # rotating joint_la6/ra6 by +0.35 rad shifts link_lf/rf by the post-wrist lever arm.
            q_goal = list(q0)
            q_goal[6] += 0.35
            q_goal[4] -= 0.15
            pos_goal, rot_goal = _independent_urdf_fk(side, q_goal, include_tool=True)
            from teleop_kinematics import rot_to_quat_xyzw
            target = [float(pos_goal[0]), float(pos_goal[1]), float(pos_goal[2]), *rot_to_quat_xyzw(rot_goal)]

            q_sol, pos_err, rot_err = kin.solve_ik(side, q0, target, max_iters=25)
            self.assertLess(pos_err, 0.002, f"{side} pos_err={pos_err}")
            self.assertLess(rot_err, 0.05, f"{side} rot_err={rot_err}")

            # Verify solved joint angles against the independent 4x4 URDF tool FK
            pos_sol_ref, _ = _independent_urdf_fk(side, list(q_sol), include_tool=True)
            self.assertLess(float(np.linalg.norm(pos_sol_ref - pos_goal)), 0.002)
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


class TestPantherTeleopTrajectory(unittest.TestCase):
    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.directory = Path(directory.name)
        self.clock = _FakeClock()
        self.sequence = 0

    def make_plugin(self, *, mode="live", notify=None, enable_gripper=True):
        device = _FakePantherDevice()
        plugin = TeleopControlPlugin(device, {"mode": mode, "data_dir": self.directory,
                                              "enable_gripper": enable_gripper},
                                     clock=self.clock, clock_id="test-boot-id", use_bus=False, notify=notify)
        self.addCleanup(plugin.stop)
        return plugin, device

    def send(self, plugin, *, advance_ms=20, **kwargs):
        self.sequence += 1
        self.clock.advance_ms(advance_ms)
        self.assertTrue(plugin.receive(_make_frame(seq=self.sequence, received_ns=self.clock.now_ns, **kwargs)))
        plugin.step()

    def calibrate(self, plugin):
        self.assertEqual(plugin.dispatch("start", {"input_topic": COMMAND_TOPIC})["state"], "ready")
        for _ in range(7):
            self.send(plugin, advance_ms=200, x_pressed=True, a_pressed=True)
        self.assertTrue(plugin.info()["mapped"])

    def record(self, plugin):
        self.calibrate(plugin)
        self.send(plugin, left_grip=0.9, right_grip=0.9)
        self.assertTrue(plugin.dispatch("record_start")["recording"])
        for step in range(1, 4):
            self.send(plugin, left_grip=0.9, right_grip=0.9, left_trigger=0.75, right_trigger=0.25,
                      left_pos=(0.2 + 0.01 * step, 0.25, 1.0), right_pos=(0.2 + 0.01 * step, -0.25, 1.0))
        self.send(plugin)
        self.send(plugin, left_grip=0.9, right_grip=0.9, left_trigger=0.75, right_trigger=0.25,
                  left_pos=(0.24, 0.25, 1.0), right_pos=(0.24, -0.25, 1.0))

    def finish(self, plugin):
        result = plugin.dispatch("record_stop")
        self.assertTrue(result["complete"], result)
        return result["filename"]

    def await_replay(self, plugin, action_id):
        deadline = time.monotonic() + 2.0
        while time.monotonic() < deadline:
            status = plugin.dispatch("action_status", {"action_id": action_id})
            if status["status"] != "running":
                return status
            time.sleep(0.01)
        self.fail("replay did not terminate")

    def test_slow_input_moves_continuously_and_stationary_input_is_quiet(self):
        for scale in (0.5, 0.7):
            with self.subTest(scale=scale):
                plugin, device = self.make_plugin(mode="shadow")
                plugin.dispatch("config", {"position_scale": scale})
                self.calibrate(plugin)
                grips = dict(left_grip=0.85, right_grip=0.85)
                initial = plugin._cmd_q["right"].copy()
                for i in range(12):
                    jitter = (-1) ** i * 0.0001
                    self.send(plugin, **grips, right_pos=(0.2 + jitter, -0.25, 1.0))
                    np.testing.assert_array_equal(plugin._cmd_q["right"], initial)
                changes = []
                for i in range(1, 41):
                    before = plugin._cmd_q["right"]
                    self.send(plugin, **grips, right_pos=(0.2 + i * 0.0008, -0.25, 1.0))
                    changes.append(np.max(np.abs(plugin._cmd_q["right"] - before)))
                self.assertGreater(min(changes[5:]), 1e-6)
                self.assertLess(max(changes[5:]), math.radians(0.15))
                self.assertEqual(device.arm_cmds, [])
                self.assertEqual(plugin.info()["timing"]["pause_counts"], {})

    def test_blend_is_bounded_and_never_coasts_on_release_or_reversal(self):
        plugin, device = self.make_plugin()
        self.calibrate(plugin)
        self.send(plugin)
        grips = dict(left_grip=0.85, right_grip=0.85)
        kin = plugin._get_kinematics()
        initial = plugin._cmd_q["right"].copy()
        goal = initial.copy()
        goal[0] += 0.01
        with mock.patch.object(kin, "solve_ik", return_value=(goal, 0.0, 0.0)):
            self.send(plugin, **grips)
            first = device.arm_cmds[-1][8]
            self.assertTrue(initial[0] < first < goal[0])
            goal[0] = initial[0] - 0.5
            self.send(plugin, advance_ms=100, **grips)
            second = device.arm_cmds[-1][8]
            self.assertTrue(0 < first - second <= math.radians(45) / 50 + 1e-10)
            self.send(plugin)
            plugin.step()
            self.assertEqual(len(device.arm_cmds), 2)
            self.assertEqual(plugin.info()["timing"]["pause_counts"], {"operator_pause": 1})

    def test_timing_separates_clock_domains_rejections_and_connection_epochs(self):
        plugin, _ = self.make_plugin(mode="shadow")
        plugin.dispatch("start", {"input_topic": COMMAND_TOPIC})

        def ingest(seq, source_ms, age_ms, epoch=1):
            frame = _make_frame(seq=seq, received_ns=self.clock.now_ns - age_ms * 1_000_000,
                                space_epoch=epoch)
            frame["source_monotonic_ns"] = (source_ms + 9000000) * 1_000_000
            return plugin.receive(frame)

        self.assertTrue(ingest(1, 10, 8))
        plugin.step()
        self.clock.advance_ms(20)
        self.assertFalse(ingest(1, 999, 1))
        self.assertTrue(ingest(3, 26, 4))
        plugin.step()
        self.assertTrue(ingest(1, 500, 0, epoch=2))
        stats = plugin.dispatch("info")["timing"]
        self.assertEqual(stats["source_gap_max_ms"], 16)
        self.assertEqual(stats["receive_gap_p95_ms"], 24)
        self.assertEqual(stats["input_age_max_ms"], 8)
        self.assertEqual(stats["input_rate_hz"], 50)
        self.assertEqual(stats["control_rate_hz"], 50)
        self.assertEqual(stats["skipped_sequences"], 1)
        self.assertIsNone(stats["output_rate_hz"])
        plugin.stop()
        self.assertEqual(plugin.info()["timing"], stats)
        plugin.dispatch("start", {"input_topic": COMMAND_TOPIC})
        self.assertIsNone(plugin.info()["timing"]["source_gap_max_ms"])

    def test_short_gap_and_stale_hold_have_distinct_diagnostics(self):
        plugin, device = self.make_plugin()
        self.calibrate(plugin)
        grips = dict(left_grip=0.85, right_grip=0.85)
        self.send(plugin, **grips)
        self.clock.advance_ms(100)
        plugin.step()
        stats = plugin.info()["timing"]
        self.assertEqual(stats["output_gap_max_ms"], 100)
        self.assertEqual(stats["pause_counts"], {})
        self.assertEqual(stats["active_ticks"], 2)
        self.assertEqual(stats["reused_input_ticks"], 1)
        self.assertEqual(stats["unchanged_target_ticks"], 1)
        self.clock.advance_ms(201)
        plugin.step()
        plugin.step()
        self.assertEqual(len(device.arm_cmds), 2)
        self.send(plugin, **grips)
        self.send(plugin, **grips, tracked=False)
        plugin.step()
        stats = plugin.info()["timing"]
        self.assertEqual(stats["pause_counts"], {"input_stale": 1, "tracking_lost": 1})
        self.assertEqual(stats["output_gap_max_ms"], 100)
        self.assertEqual(len(device.arm_cmds), 3)

    def test_busy_loop_counts_overrun_and_bounds_recent_samples(self):
        plugin, _ = self.make_plugin(mode="shadow")
        plugin.dispatch("start", {"input_topic": COMMAND_TOPIC})
        for _ in range(600):
            self.clock.advance_ms(20)
            plugin.step()
        timing = plugin._timing
        self.assertEqual(len(timing.samples["control_gap"]), timing.WINDOW)
        with mock.patch.object(plugin, "step", side_effect=plugin._stop_event.set), \
                mock.patch("teleop_control.time.monotonic", side_effect=[1.0, 1.025]):
            plugin._run_loop()
        self.assertEqual(plugin.info()["timing"]["control_overrun_count"], 1)

    def test_recovery_from_a_short_gap_does_not_jump_to_the_full_ik_solution(self):
        plugin, device = self.make_plugin()
        self.calibrate(plugin)
        for ms in range(0, 601, 20):
            if 500 < ms < 600:
                self.clock.advance_ms(20)
                plugin.step()
            else:
                self.send(plugin, left_grip=0.85, right_grip=0.85,
                          right_pos=(0.2 + ms * 0.00004, -0.25, 1.0))
        step = np.subtract(device.arm_cmds[-1][8:], device.arm_cmds[-2][8:])
        self.assertGreater(np.max(np.abs(step)), 0.0)
        self.assertLess(np.max(np.abs(step)), math.radians(0.35))
        stats = plugin.info()["timing"]
        self.assertEqual(stats["reused_input_ticks"], 4)
        self.assertEqual(stats["pause_counts"], {})

    def test_first_active_tick_and_resume_do_not_command_grippers(self):
        plugin, device = self.make_plugin()
        self.calibrate(plugin)
        grips = dict(left_grip=1, right_grip=1)
        self.send(plugin, **grips, right_trigger=0.6)
        self.send(plugin, **grips, left_trigger=0.01, right_trigger=0.61)
        self.assertEqual(device.gripper_cmds, [])
        self.send(plugin, **grips, left_trigger=0.4, right_trigger=0.6)
        self.assertEqual(device.gripper_cmds, [("left", 0.4)])
        self.send(plugin)
        self.send(plugin, **grips)
        self.send(plugin, **grips)
        self.assertEqual(device.gripper_cmds, [("left", 0.4)])
        self.send(plugin, **grips, right_trigger=0.7)
        self.assertEqual(device.gripper_cmds[-1], ("right", 0.7))
        self.assertEqual(len(device.gripper_cmds), 2)

    def test_untouched_grippers_are_absent_from_recording(self):
        plugin, device = self.make_plugin()
        self.calibrate(plugin)
        self.assertTrue(plugin.dispatch("record_start")["recording"])
        for _ in range(3):
            self.send(plugin, left_grip=1, right_grip=1)
        clip = plugin.dispatch("inspect", {"filename": self.finish(plugin)})
        self.assertTrue(clip["preview"])
        self.assertTrue(all(frame["grippers"] == {} for frame in clip["preview"]))
        self.assertEqual(device.gripper_cmds, [])

    def test_input_expiring_during_ik_cannot_reach_arms_or_grippers(self):
        plugin, device = self.make_plugin()
        self.calibrate(plugin)
        grips = dict(left_grip=0.85, right_grip=0.85)
        self.send(plugin, **grips)
        kin = plugin._get_kinematics()
        solve = kin.solve_ik

        def slow_solve(*args, **kwargs):
            self.clock.advance_ms(160)
            return solve(*args, **kwargs)

        with mock.patch.object(kin, "solve_ik", side_effect=slow_solve):
            self.send(plugin, **grips, left_trigger=0.9)
        self.assertEqual(len(device.arm_cmds), 1)
        self.assertEqual(device.gripper_cmds, [])
        stats = plugin.info()["timing"]
        self.assertEqual(stats["ik_cost_max_ms"], 320)
        self.assertEqual(stats["pause_counts"], {"input_stale": 1})

    def teaching_clip(self):
        from panther_teaching import PantherTeaching
        control, device = self.make_plugin()
        card = PantherTeaching(control)
        self.calibrate(control)
        self.assertTrue(card.dispatch("check", {})["ready"])
        draft = {"draft_id": card.dispatch("new", {})["id"]}
        self.send(control, left_grip=1, right_grip=1)
        card.dispatch("record", draft)
        for offset in (0.001, 0.002, 0.003):
            self.send(control, left_grip=1, right_grip=1, left_trigger=0.25,
                      left_pos=(0.2 + offset, 0.25, 1.0))
        self.send(control)
        self.assertTrue(card.dispatch("finish", draft)["complete"])
        self.assertFalse(device.teleop_active)
        return card, device, draft

    def test_teaching_bundle_uses_one_owner_and_opens_without_motion(self):
        import plugins
        from common.vendor_runtime import DriverBundle
        device = _FakePantherDevice()
        bundle = DriverBundle(plugins.build_plugins(
            {"plugins": {"teleop_control": {"enabled": True}}}, "test", device))
        self.addCleanup(bundle.stop_all)
        tools = {t["name"]: t for t in bundle.get_all_tools()}
        self.assertEqual(set(tools), {"teleop_control", "panther_teaching"})
        self.assertIs(bundle.plugins[1].control, bundle.plugins[0])
        spec = tools["panther_teaching"]["inputSchema"]["x-workbench"]
        self.assertEqual(spec["kind"], "skill-authoring")
        ui = bundle.dispatch("panther_teaching", {"action": "ui"})
        self.assertEqual(ui["protocol"], spec["protocol"])
        self.assertIn("试运行检查", ui["html"])
        self.assertIn('lang="zh"', ui["html"])
        labels = tools["panther_teaching"]["inputSchema"]["properties"]["action"]["oneOf"]
        titles = {item["const"]: item["title"] for item in labels}
        self.assertEqual([titles[key] for key in ("ui", "preview", "run", "import", "export")],
                         ["录制技能", "预览技能", "运行技能", "导入动作包", "导出动作包"])
        self.assertIn("录制技能", spec["title"])
        status = bundle.dispatch("panther_teaching", {"action": "info"})
        self.assertIn("双臂", status["presentation"]["recording_label"])
        self.assertIn("画布", status["teleop_hint"])
        self.assertFalse(bundle.dispatch("panther_teaching", {"action": "check"})["ready"])
        self.assertEqual(device.prepared_live, [])

    def test_record_rechecks_validated_session_before_start(self):
        from panther_teaching import PantherTeaching
        control, _ = self.make_plugin()
        self.calibrate(control)
        card = PantherTeaching(control)
        draft = card.dispatch("new", {})
        begin = control.begin_teaching_recording

        def switch_session(generation, session_id):
            self.assertEqual(session_id, control.info()["operator_session_id"])
            control._operator_session_id = "different-session"
            return begin(generation, session_id)

        with mock.patch.object(control, "begin_teaching_recording", side_effect=switch_session):
            with self.assertRaisesRegex(ValueError, "teaching_session_changed"):
                card.dispatch("record", {"draft_id": draft["id"]})
        self.assertIsNone(control._recorder)

    def test_teaching_schema_covers_every_action_and_both_replay_completions(self):
        from panther_teaching import PantherTeaching
        control, _ = self.make_plugin()
        schema = PantherTeaching(control).get_tool()["inputSchema"]
        self.assertEqual(set(schema["x-action-params"]), {"start", "info", "preview", "run", "stop", "import", "export"})
        self.assertEqual(schema["properties"]["package"]["uploadTo"], "mcp")
        self.assertFalse(schema["x-skill-package"]["persistent_execution"])
        params = schema["x-workbench"]["action_params"]
        self.assertEqual(set(params), set(schema["properties"]["action"]["enum"]))
        self.assertEqual(set(params), set(schema["x-workbench"]["actions"]))
        confirmation = ["execute", "preview_id", "workspace_clear", "take_control"]
        expected = {
            "start": [], "info": [], "ui": [], "check": [], "stop": [],
            "new": ["filename"], "record": ["draft_id"], "finish": ["draft_id"],
            "inspect": ["draft_id"], "trial": ["draft_id", *confirmation],
            "save": ["draft_id", "name", "conditions", "effect_confirmed", "description", "phrase"],
            "import": ["package"], "export": ["asset_id"], "package_definition": ["asset_id"],
            "draft_open": ["draft_id"], "draft_list": [],
            "preview": ["asset_id"], "run": ["asset_id", *confirmation],
        }
        self.assertEqual(set(params), set(expected))
        for action, fields in expected.items():
            with self.subTest(action=action):
                self.assertEqual(params[action]["params"], fields)
                required = {"new": [], "trial": ["draft_id"], "save": fields[:4]}.get(action, fields)
                self.assertEqual(params[action].get("required", []), required)
        self.assertCountEqual(schema["x-completion"]["actions"], ["trial", "run"])

    def test_teaching_trial_and_saved_skill_after_restart(self):
        from panther_teaching import PantherTeaching
        card, device, draft = self.teaching_clip()
        writes = len(device.arm_cmds)
        inspection = card.dispatch("inspect", draft)
        self.assertEqual(len(inspection["recording"]["preview"][0]["joints"]), 16)
        self.assertEqual(inspection["recording"]["preview"][0]["grippers"]["left"], .25)
        save = dict(draft, name="递水", conditions="水瓶在原位", effect_confirmed=True)
        with self.assertRaisesRegex(ValueError, "successful_trial_required"):
            card.dispatch("save", save)
        preview = card.dispatch("trial", draft)
        self.assertFalse(preview["executed"])
        self.assertNotIn("action_id", preview)
        token = preview["preview_id"]
        args = dict(draft, preview_id=token, execute=True, take_control=True, workspace_clear=True)
        with self.assertRaisesRegex(ValueError, "user_confirmation_required"):
            card.dispatch("trial", dict(args, workspace_clear=1))
        self.assertEqual(len(device.arm_cmds), writes)
        trial = card.dispatch("trial", args)
        self.assertEqual(self.await_replay(card.control, trial["action_id"])["status"], "completed")
        with self.assertRaisesRegex(ValueError, "teaching_preview_expired"):
            card.dispatch("trial", args)
        with self.assertRaisesRegex(ValueError, "user_effect_confirmation_required"):
            card.dispatch("save", dict(save, effect_confirmed=False))
        saved = card.dispatch("save", save)
        self.assertEqual(saved["skill"]["requiredTools"], ["panther_teaching"])
        replay, robot = self.make_plugin()
        restarted = PantherTeaching(replay)
        asset = {"asset_id": saved["asset_id"]}
        preview = restarted.dispatch("preview", {"asset_id": asset["asset_id"] + ".json"})
        self.assertEqual(preview["execution_arguments"]["asset_id"], asset["asset_id"])
        self.assertTrue(preview["confirmation_required"])
        self.assertEqual(robot.arm_cmds, [])
        run = dict(preview["execution_arguments"], workspace_clear=True, take_control=True)
        result = restarted.dispatch("run", run)
        self.assertEqual(self.await_replay(replay, result["action_id"])["status"], "completed")
        self.assertEqual(restarted.dispatch("info", {})["last_run"]["status"], "completed")
        self.assertTrue(robot.arm_cmds)
        self.assertFalse(robot.teleop_active)

    def test_teaching_package_roundtrip_and_local_validation(self):
        from common.skill_workbench.package import pack, read_package
        from panther_teaching import PantherTeaching

        source, device, draft = self.teaching_clip()
        preview = source.dispatch("trial", draft)
        trial = source.dispatch("trial", dict(draft, preview_id=preview["preview_id"], execute=True,
                                              take_control=True, workspace_clear=True))
        self.assertEqual(self.await_replay(source.control, trial["action_id"])["status"], "completed")
        saved = source.dispatch("save", dict(draft, name="递水", conditions="水瓶在原位", effect_confirmed=True))
        asset = {"asset_id": saved["asset_id"]}
        self.assertEqual(saved["skill"]["attachment"]["asset_id"], saved["asset_id"])
        writes = len(device.arm_cmds)
        exported = source.dispatch("export", asset)
        self.assertFalse(exported["executed"])
        self.assertTrue(source.dispatch("import", {"package": exported["path"]})["reused"])
        self.assertEqual(len(device.arm_cmds), writes)

        self.directory = self.directory / "receiver"
        control, robot = self.make_plugin()
        card = PantherTeaching(control)
        manifest, data = read_package(exported["path"])
        compat, schema = manifest["compatibility"], manifest["recording"]["schema"]
        bad = Path(exported["path"]).with_name("invalid.motus-skill")
        for profile, raw, fmt, error in (
            (dict(compat, model="G1"), data, schema, "incompatible_robot"),
            (dict(compat, joint_names=compat["joint_names"][::-1]), data, schema, "incompatible_robot"),
            (compat, data, "unknown", "incompatible_recording_schema"),
            (compat, data.rsplit(b"\n", 2)[0] + b"\n", schema, "recording_incomplete"),
        ):
            bad.write_bytes(pack(manifest["skill"], profile, raw, fmt)[1])
            with self.assertRaisesRegex(ValueError, error):
                card.dispatch("import", {"package": str(bad)})
        self.assertEqual(card.dispatch("info", {})["recordings"], [])
        result = card.dispatch("import", {"package": exported["path"]})
        self.assertTrue(result["requires_local_trial"])
        self.assertFalse(result["executed"])
        draft = {"draft_id": result["draft"]["id"]}
        card = PantherTeaching(control)
        self.assertEqual(card.dispatch("draft_list", {})["drafts"][0]["id"], draft["draft_id"])
        loaded = card.dispatch("draft_open", draft)["draft"]
        self.assertEqual(loaded["recording"]["sha256"], manifest["recording"]["sha256"])
        save = dict(draft, **loaded["imported"]["metadata"], effect_confirmed=True)
        with self.assertRaisesRegex(ValueError, "successful_trial_required"):
            card.dispatch("save", save)
        self.assertEqual(robot.arm_cmds, [])
        preview = card.dispatch("trial", draft)
        trial = card.dispatch("trial", dict(draft, preview_id=preview["preview_id"], execute=True,
                                            take_control=True, workspace_clear=True))
        self.assertEqual(self.await_replay(control, trial["action_id"])["status"], "completed")
        self.assertEqual(card.dispatch("save", save)["skill"]["name"], "递水")
        self.assertEqual(card.dispatch("draft_list", {})["drafts"], [])

    def test_teaching_accepts_core_instance_id_and_trace_id(self):
        from panther_teaching import PantherTeaching
        card, _, _ = self.teaching_clip()
        teaching = PantherTeaching(card.control)
        meta = {"instance_id": "panther_teaching", "_trace_id": "trace-1"}
        self.assertEqual(teaching.dispatch("start", meta)["state"], "ready")
        self.assertIn("busy", teaching.dispatch("info", meta))
        self.assertTrue(teaching.dispatch("stop", meta)["authority_released"])

    def test_shared_workbench_rejects_schemaless_asset(self):
        from panther_teaching import PantherTeaching
        card, device, draft = self.teaching_clip()
        inspected = card.dispatch("inspect", draft)["recording"]
        ident = "10" * 16
        asset = {
            "id": ident, "tool": "panther_teaching",
            "filename": inspected["filename"], "sha256": inspected["sha256"],
            "metadata": {"name": "test_1", "conditions": "Test"},
            "trial": {"status": "completed", "result": {"sha256": inspected["sha256"]}},
        }
        card.directory.mkdir()
        (card.directory / (ident + ".json")).write_text(json.dumps(asset))
        with self.assertRaisesRegex(ValueError, "incompatible_teaching_asset"):
            PantherTeaching(card.control).dispatch("preview", {"asset_id": ident})

    def test_teaching_preview_rejects_stop_expiry_and_clip_substitution(self):
        card, device, draft = self.teaching_clip()
        writes = len(device.arm_cmds)
        args = dict(draft, execute=True, take_control=True, workspace_clear=True)
        args["preview_id"] = card.dispatch("trial", draft)["preview_id"]
        card.dispatch("stop", {})
        with self.assertRaisesRegex(ValueError, "teaching_preview_expired"):
            card.dispatch("trial", args)
        args["preview_id"] = card.dispatch("trial", draft)["preview_id"]
        with mock.patch("panther_teaching.time.monotonic", return_value=time.monotonic()+61):
            with self.assertRaisesRegex(ValueError, "teaching_preview_expired"):
                card.dispatch("trial", args)
        args["preview_id"] = card.dispatch("trial", draft)["preview_id"]
        load = card.control._load_recording
        calls = []
        def swap(name):
            clip, limits = load(name)
            calls.append(name)
            if len(calls) == 2:
                clip["sha256"] = "changed"
            return clip, limits
        with mock.patch.object(card.control, "_load_recording", side_effect=swap):
            with self.assertRaisesRegex(ValueError, "recording_changed_record_again"):
                card.dispatch("trial", args)
        self.assertEqual(len(device.arm_cmds), writes)

    def test_teaching_finish_requires_recalibration_and_preserves_input_bridge(self):
        card, device, draft = self.teaching_clip()
        control = card.control
        before = len(device.arm_cmds)
        self.assertTrue(control.info()["binding"])
        self.assertFalse(control.info()["mapped"])
        self.send(control, left_grip=1, right_grip=1)
        self.assertEqual(len(device.arm_cmds), before)
        token = card.dispatch("trial", draft)["preview_id"]
        control.stop()
        self.assertEqual(control.dispatch("config", {"position_scale": 0.5})["position_scale"], 0.5)
        with self.assertRaisesRegex(ValueError, "teaching_preview_expired"):
            card.dispatch("trial", dict(draft, preview_id=token, execute=True,
                                        workspace_clear=True, take_control=True))
        self.assertEqual(len(device.arm_cmds), before)

    def test_teaching_can_use_existing_recording_without_starting_pico(self):
        from panther_teaching import PantherTeaching
        plugin, _ = self.make_plugin()
        self.record(plugin)
        filename = self.finish(plugin)
        plugin.stop()
        shadow, device = self.make_plugin(mode="shadow")
        card = PantherTeaching(shadow)
        draft = card.dispatch("new", {"filename": filename})
        args = {"draft_id": draft["id"]}
        self.assertFalse(card.dispatch("inspect", args)["start"]["can_trial"])
        with self.assertRaisesRegex(ValueError, "live_mode_required_for_replay"):
            card.dispatch("trial", args)
        self.assertEqual(device.arm_cmds, [])

    def test_canvas_fields_follow_g1_trajectory_actions(self):
        plugin, _ = self.make_plugin(mode="shadow")
        tool = plugin.get_tool()
        schema = tool["inputSchema"]
        self.assertEqual(set(schema["properties"]), {
            "action", "filename", "input_topic", "action_id", "confirm", "source_instance_id", "source_device_id",
        })
        self.assertEqual(schema["properties"]["action"]["enum"],
                         ["info", "config", "start", "stop", "record_start", "record_stop", "recordings",
                          "inspect", "start_difference", "play", "action_status"])
        self.assertEqual(schema["x-action-params"]["record_start"]["params"], [])
        self.assertIs(schema["x-is-dangerous"], True)
        confirm = schema["properties"]["confirm"]
        self.assertEqual(confirm["type"], "boolean")
        self.assertIs(confirm["default"], False)
        self.assertIs(confirm["enum"][0], False)
        for action, params in schema["x-action-params"].items():
            if action == "play":
                self.assertEqual(params["params"], ["filename", "confirm"])
                self.assertEqual(params["required"], ["filename", "confirm"])
            else:
                self.assertNotIn("confirm", params["params"])
        self.assertEqual(schema["x-action-params"]["action_status"]["params"], ["action_id"])
        self.assertEqual(tool["configSchema"]["properties"]["mode"]["default"], "shadow")
        self.assertEqual(tool["configSchema"]["properties"]["mode"]["scope"], "instance")

    def test_replay_requires_explicit_boolean_confirmation_before_any_work(self):
        controller, _ = self.make_plugin()
        self.record(controller)
        filename = self.finish(controller)
        controller.stop()
        replay, robot = self.make_plugin()
        with mock.patch.object(replay, "_load_recording") as load, \
                mock.patch("teleop_control.threading.Thread") as worker:
            for args in ({}, {"confirm": False}, {"confirm": None}, {"confirm": 1},
                         {"confirm": "true"}, {"execute": True}):
                with self.subTest(args=args):
                    result = replay.dispatch("play", {"filename": filename, **args})
                    self.assertEqual(result["state"], "error")
                    self.assertEqual(result["code"], "replay_confirmation_required")
            veto = replay.dispatch("play", {"filename": filename, "confirm": True, "execute": False})
            self.assertEqual(veto["code"], "use_inspect_before_replay")
            load.assert_not_called()
            worker.assert_not_called()
        self.assertIsNone(replay.info()["last_action"])
        self.assertFalse(replay.info()["replay_active"])
        self.assertEqual(robot.prepared_live, [])
        self.assertEqual(robot.arm_cmds, [])
        self.assertEqual(robot.gripper_cmds, [])

    def test_reversal_is_damped_without_coasting_or_surviving_release(self):
        plugin, device = self.make_plugin()
        self.calibrate(plugin)
        grips = dict(left_grip=0.9, right_grip=0.9, advance_ms=140)
        sign = 1

        def solve(side, q, pose, **kwargs):
            out = q.copy()
            out[0] += sign * 0.1
            return out, 0, 0

        with mock.patch.object(plugin._get_kinematics(), "solve_ik", side_effect=solve):
            start = device.q16[0]
            self.send(plugin, **grips)
            forward = device.q16[0]
            sign = -1
            self.send(plugin, **grips)
            reverse = device.q16[0]
            self.assertLess(reverse, forward)
            self.assertGreater(reverse, start)
            self.send(plugin)
            self.assertEqual(len(device.arm_cmds), 2)
            sign = 1
            self.send(plugin, **grips)
            self.assertAlmostEqual(device.q16[0] - reverse, forward - start)
            sign = 0
            stationary = device.q16[0]
            self.send(plugin, **grips)
            self.assertEqual(device.q16[0], stationary)

    def simulate_interval(self, gap_ms, previous="target", kind="target", cancel=False, delta=0.01):
        plugin, device = self.make_plugin()
        device.teleop_prepare()
        now = [0.0]
        event = threading.Event()
        event.wait = lambda delay: now.__setitem__(0, now[0] + delay)
        replay = dict(cancel=event, live_limits=plugin._live_arm_limits(), deadline=5.0, checked_at=0.0)
        origin = np.array(device.q16)
        target = origin.copy()
        target[0] += delta
        before = dict(kind=previous, t_ns=0) if previous else None
        frame = dict(kind=kind, target_q=target.tolist(), t_ns=int(gap_ms * 1e6))
        log = []

        def publish(q):
            device.q16 = list(q)
            log.append((now[0], q[0] - origin[0]))
            if cancel:
                event.set()

        device.teleop_publish_arms = publish
        with mock.patch("teleop_control.time.monotonic", side_effect=lambda: now[0]):
            if cancel:
                with self.assertRaisesRegex(RuntimeError, "replay_cancelled"):
                    plugin._replay_interval(replay, origin, 0.0, 0.0, before, frame)
            else:
                plugin._replay_interval(replay, origin, 0.0, 0.0, before, frame)
        return log

    def test_sparse_replay_distributes_motion_and_hits_exact_deadline(self):
        log = self.simulate_interval(140)
        np.testing.assert_allclose(log, [(i * 0.02, i * 0.01 / 7) for i in range(1, 8)])

    def test_replay_never_blends_across_holds_start_or_stale_gaps(self):
        for prior, gap in ((None, 140), ("hold", 140), ("target", 400)):
            np.testing.assert_allclose(self.simulate_interval(gap, prior), [(gap / 1000, 0.01)])
        self.assertEqual(self.simulate_interval(140, kind="hold"), [])

    def test_replay_cancel_interrupts_interpolated_interval(self):
        self.assertEqual(len(self.simulate_interval(140, cancel=True)), 1)

    def test_interpolated_replay_stretches_for_speed_limit(self):
        log = self.simulate_interval(100, delta=0.2)
        self.assertAlmostEqual(log[-1][1], 0.2)
        self.assertGreater(log[-1][0], 0.1)
        times, steps = np.diff(np.asarray([(0, 0)] + log), axis=0).T
        self.assertTrue(np.all(steps <= math.radians(45) * times + 1e-10))

    def test_records_published_targets_and_pause_then_replays_saved_clip(self):
        controller, device = self.make_plugin()
        self.record(controller)
        filename = self.finish(controller)
        self.assertTrue(controller.info()["mapped"])
        blocked = controller.dispatch("play", {"filename": filename, "confirm": True})
        self.assertEqual(blocked["code"], "release_teleop_before_replay")
        self.assertEqual(controller.dispatch("recordings")["recordings"][0]["filename"], filename)
        preview = controller.dispatch("inspect", {"filename": filename})
        self.assertEqual(len(preview["joint_names"]), 16)
        self.assertEqual([pose["kind"] for pose in preview["preview"]], ["target", "target", "target", "hold", "target"])
        self.assertEqual([pose["target_q"] for pose in preview["preview"] if pose["kind"] == "target"], device.arm_cmds[1:])
        self.assertEqual(preview["preview"][0]["grippers"], {"left": 0.75, "right": 0.25})
        self.assertEqual(controller.dispatch("start_difference", {"filename": filename})["current_q"], device.q16)
        controller.stop()

        notified = threading.Event()
        calls = []

        def notify(*args):
            calls.append(args)
            notified.set()

        replay, robot = self.make_plugin(notify=notify)
        robot.q16 = list(device.q16)
        started = replay.dispatch("play", {"filename": filename, "confirm": True})
        self.assertEqual(started["status"], "running", started)
        action_id = started["action_id"]
        replay.response_sent(action_id)
        self.assertTrue(notified.wait(2.0))
        result = replay.dispatch("action_status", {"action_id": action_id})
        self.assertEqual(result["status"], "completed", result)
        self.assertEqual(len(calls), 1)
        self.assertEqual(calls[0], (action_id, "completed", result["result"], "teleop_control"))
        self.assertFalse(robot.teleop_active)
        self.assertFalse(robot.grippers_owned)
        self.assertEqual(robot.arm_cmds[-1], preview["preview"][-1]["target_q"])
        self.assertEqual(robot.gripper_cmds, [("left", 0.75), ("right", 0.25)])

    def test_yb_finishes_recording_and_releases_control(self):
        plugin, device = self.make_plugin()
        self.record(plugin)
        for _ in range(7):
            self.send(plugin, advance_ms=200, y_pressed=True, b_pressed=True)
        self.assertFalse(device.teleop_active)
        filename = self.finish(plugin)
        self.assertEqual(plugin.dispatch("recordings")["recordings"][0]["filename"], filename)
        self.assertEqual(plugin.info()["reason"], "waiting_baseline_confirmation")

    def test_replay_refuses_shadow_corrupt_or_out_of_limit_track_before_claiming(self):
        plugin, _ = self.make_plugin()
        self.record(plugin)
        filename = self.finish(plugin)
        plugin.stop()

        shadow, robot = self.make_plugin(mode="shadow")
        self.calibrate(shadow)
        self.assertEqual(shadow.dispatch("record_start")["code"], "live_mapped_teleop_required")
        blocked = shadow.dispatch("play", {"filename": filename, "confirm": True})
        self.assertEqual(blocked["code"], "live_mode_required_for_replay")
        self.assertEqual(robot.arm_cmds, [])

        replay, robot = self.make_plugin()
        self.assertEqual(replay.dispatch("play", {"filename": filename, "execute": False})["code"],
                         "use_inspect_before_replay")
        self.assertEqual(replay.dispatch("inspect", {"filename": "../" + filename})["code"], "invalid_recording_filename")
        path = self.directory / "recordings" / filename
        original = path.read_bytes()
        lines = original.splitlines()
        frame = json.loads(lines[1])
        frame["target_q"][0] = 10.0
        lines[1] = json.dumps(frame).encode()
        path.write_bytes(b"\n".join(lines) + b"\n")
        self.assertEqual(replay.dispatch("play", {"filename": filename, "confirm": True})["code"], "trajectory_joint_limit")
        path.write_bytes(original[:-3])
        self.assertEqual(replay.dispatch("play", {"filename": filename, "confirm": True})["state"], "error")
        self.assertEqual(robot.prepared_live, [])
        self.assertEqual(robot.arm_cmds, [])

    def test_live_config_does_not_rescale_or_end_recording(self):
        plugin, robot = self.make_plugin()
        self.record(plugin)
        self.assertTrue(plugin._authority_reserved)
        before = len(robot.arm_cmds)
        scale = plugin.mapping.scale
        for args in ({"position_scale": 1.0}, {"enable_gripper": False}):
            self.assertEqual(plugin.dispatch("config", args)["state"], "error")
        self.assertEqual(plugin.mapping.scale, scale)
        self.assertEqual(len(robot.arm_cmds), before)
        self.assertTrue(robot.grippers_owned)
        self.assertTrue(plugin.info()["recording"]["recording"])
        self.finish(plugin)

    def test_teaching_shutdown_closes_service_and_joins_observer(self):
        from panther_teaching import PantherTeaching
        control, _ = self.make_plugin()
        card = PantherTeaching(control)
        card.observer = mock.Mock()
        card.stop()
        card.observer.join.assert_called_once()
        with self.assertRaisesRegex(RuntimeError, "teaching_service_closed"):
            card.dispatch("new", {})
        card.start()
        self.assertEqual(card.dispatch("start", {})["state"], "ready")

    def test_replay_transient_lag_waits_for_feedback_without_publishing(self):
        plugin, robot = self.make_plugin()
        target = np.asarray(robot.q16)
        lagging = target.copy()
        lagging[0] += 0.06
        robot.teleop_replay_positions = mock.Mock(side_effect=[lagging, target])
        now = time.monotonic()
        replay = dict(cancel=threading.Event(), live_limits=plugin._live_arm_limits(),
                      deadline=now + 2, checked_at=now, commanded=target)
        np.testing.assert_array_equal(plugin._wait_replay(replay, now), target)
        self.assertEqual(robot.arm_cmds, [])

    def test_replay_frozen_feedback_aborts_mid_segment_and_releases(self):
        from teleop_trajectory import TrajectoryRecorder
        plugin, robot = self.make_plugin()
        limits = plugin.recording_limits(plugin.build_kinematics())
        recorder = TrajectoryRecorder(plugin.recording_dir, plugin.recording_binding(), limits, self.clock)
        origin = list(robot.q16)
        target = origin.copy()
        target[0] += 0.2
        recorder.capture(self.clock(), origin, origin, {})
        recorder.capture(self.clock.advance_ms(100), target, origin, {"left": 0.5})
        recorder.finish()
        clip = recorder.wait()
        self.assertTrue(clip["complete"], clip)
        robot.teleop_replay_positions = mock.Mock(return_value=origin)
        action = plugin.dispatch("play", {"filename": clip["filename"], "confirm": True})
        outcome = self.await_replay(plugin, action["action_id"])
        self.assertEqual(outcome["status"], "error")
        self.assertEqual(outcome["result"]["reason"], "replay_tracking_timeout")
        self.assertTrue(outcome["result"]["authority_released"])
        self.assertFalse(robot.teleop_active)
        self.assertFalse(robot.grippers_owned)
        self.assertTrue(robot.arm_cmds)
        self.assertLess(robot.arm_cmds[-1][0], target[0])
        self.assertEqual(robot.gripper_cmds, [])

    def test_replay_stops_and_releases_if_joint_feedback_unavailable(self):
        plugin, _ = self.make_plugin()
        self.record(plugin)
        filename = self.finish(plugin)
        plugin.stop()
        replay, robot = self.make_plugin()
        robot.teleop_replay_positions = mock.Mock(side_effect=RuntimeError("replay_joint_feedback_unavailable"))
        result = replay.dispatch("play", {"filename": filename, "confirm": True})
        finished = self.await_replay(replay, result["action_id"])
        self.assertEqual(finished["status"], "error")
        self.assertEqual(finished["result"]["reason"], "replay_joint_feedback_unavailable")
        self.assertTrue(finished["result"]["authority_released"])
        self.assertFalse(robot.teleop_active)
        self.assertEqual(robot.arm_cmds, [])

    def test_device_replay_requires_fresh_joints_and_active_forward_controller(self):
        from device import PantherDevice

        robot = PantherDevice.__new__(PantherDevice)
        robot._ensure_motion_ready = mock.Mock()
        joints = SimpleNamespace(name=list((*LEFT_ARM_JOINTS, *RIGHT_ARM_JOINTS)), position=[0.0] * 16)
        states = {"dual_arm_forward_position_controller": "inactive"}
        snapshots = {"joints": (joints, time.monotonic()), "controllers": (states, time.monotonic())}
        robot._get = snapshots.__getitem__
        with self.assertRaisesRegex(RuntimeError, "replay_forward_controller_not_active"):
            robot.teleop_replay_positions()
        states["dual_arm_forward_position_controller"] = "active"
        self.assertEqual(robot.teleop_replay_positions(), [0.0] * 16)
        snapshots["joints"] = (joints, time.monotonic() - 1.0)
        with self.assertRaisesRegex(RuntimeError, "replay_joint_feedback_unavailable"):
            robot.teleop_replay_positions()

    def test_stop_cancels_replay_and_prevents_pico_from_taking_arms(self):
        plugin, device = self.make_plugin()
        self.record(plugin)
        filename = self.finish(plugin)
        for _ in range(7):
            self.send(plugin, advance_ms=200, y_pressed=True, b_pressed=True)

        device.q16[0] += 0.08
        initial = device.q16.copy()
        prior_writes = len(device.arm_cmds)
        sent = threading.Event()
        publish = device.teleop_publish_arms

        def signal_publish(q16):
            publish(q16)
            sent.set()

        device.teleop_publish_arms = signal_publish
        started = plugin.dispatch("play", {"filename": filename, "confirm": True})
        self.assertTrue(sent.wait(1.0))
        first = device.arm_cmds[prior_writes]
        self.assertLessEqual(max(abs(a - b) for a, b in zip(first, initial)), 0.005001)
        extra = _make_frame(seq=self.sequence + 1, received_ns=self.clock.now_ns, x_pressed=True, a_pressed=True)
        self.assertFalse(plugin.receive(extra))
        self.assertEqual(plugin.dispatch("start", {"input_topic": COMMAND_TOPIC})["code"], "teleop_already_started")
        self.assertEqual(plugin.stop()["state"], "idle")
        stopped = plugin.dispatch("action_status", {"action_id": started["action_id"]})
        self.assertEqual(stopped["status"], "cancelled", stopped)
        self.assertFalse(device.teleop_active)
        self.assertFalse(device.grippers_owned)

    def test_stop_fences_replay_while_file_is_being_read(self):
        plugin, _ = self.make_plugin()
        self.record(plugin)
        filename = self.finish(plugin)
        plugin.stop()
        replay, robot = self.make_plugin()
        reading, resume = threading.Event(), threading.Event()
        load = replay._load_recording
        responses = []

        def load_when_resumed(path):
            reading.set()
            if not resume.wait(1.0):
                raise RuntimeError("test did not resume file read")
            return load(path)

        with mock.patch.object(replay, "_load_recording", side_effect=load_when_resumed):
            args = {"filename": filename, "confirm": True}
            worker = threading.Thread(target=lambda: responses.append(replay.dispatch("play", args)))
            worker.start()
            try:
                self.assertTrue(reading.wait(1.0))
                self.assertEqual(replay.stop()["state"], "idle")
            finally:
                resume.set()
                worker.join(2.0)
        self.assertEqual(responses[0]["code"], "replay_cancelled")
        self.assertEqual(robot.prepared_live, [])


class TestPantherTeleopControl(unittest.TestCase):
    def test_start_requires_input_topic(self):
        clock = _FakeClock()
        dev = _FakePantherDevice()
        plugin = TeleopControlPlugin(dev, {"mode": "live"}, clock=clock, clock_id="test-boot-id", use_bus=False)
        res = plugin.dispatch("start", {})
        self.assertEqual(res["state"], "error")
        self.assertEqual(res["reason"], "input_topic_required")

    def test_first_verified_frame_binds_without_reserving_hardware(self):
        clock = _FakeClock()
        dev = _FakePantherDevice()
        plugin = TeleopControlPlugin(dev, {"mode": "live"}, clock=clock, clock_id="test-boot-id", use_bus=False)
        plugin.dispatch("start", {"input_topic": COMMAND_TOPIC})
        self.addCleanup(plugin.stop)
        self.assertFalse(plugin.receive({}))
        self.assertIsNone(plugin.info()["binding"]["source_device_id"])
        frame = _make_frame(seq=1, received_ns=clock.now_ns)
        self.assertTrue(plugin.receive(frame))
        self.assertFalse(plugin.receive(dict(frame, sequence=2, device_id="foreign")))
        self.assertEqual(plugin.info()["binding"]["source_device_id"], frame["device_id"])
        self.assertFalse(dev.teleop_active)

    def test_stop_during_switch_does_not_adopt_late_lease(self):
        clock = _FakeClock()
        dev = _FakePantherDevice()
        plugin = TeleopControlPlugin(dev, {"mode": "live"}, clock=clock, clock_id="test-boot-id", use_bus=False)
        plugin.dispatch("start", {"input_topic": COMMAND_TOPIC})
        entered, resume = threading.Event(), threading.Event()
        prepare = dev.teleop_prepare

        def blocked(**kwargs):
            entered.set()
            resume.wait(4)
            return prepare(**kwargs)

        dev.teleop_prepare = blocked
        for seq in range(1, 7):
            plugin.receive(_make_frame(seq=seq, received_ns=clock.now_ns, x_pressed=True, a_pressed=True))
            if seq < 6:
                plugin.step()
                clock.advance_ms(200)
        worker = threading.Thread(target=plugin.step)
        worker.start()
        try:
            self.assertTrue(entered.wait(1))
            self.assertEqual(plugin.stop()["state"], "stopping")
            self.assertFalse(plugin.info()["authority_released"])
            self.assertEqual(plugin.dispatch("start", {"input_topic": COMMAND_TOPIC})["state"], "error")
        finally:
            resume.set()
            worker.join(1)
        self.assertFalse(worker.is_alive())
        self.assertFalse(dev.teleop_active)
        self.assertEqual(dev.arm_cmds, [])
        self.assertEqual(plugin.stop()["state"], "idle")

    def test_foreign_producer_cannot_calibrate_reset_or_command_live_session(self):
        clock = _FakeClock()
        dev = _FakePantherDevice()
        plugin = TeleopControlPlugin(dev, {"mode": "live"}, clock=clock, clock_id="test-boot-id", use_bus=False)
        result = plugin.dispatch("start", {"input_topic": COMMAND_TOPIC, "instance_id": "card-panther",
                                           "source_instance_id": "teleop_device", "source_device_id": "pico-4ultra-01"})
        self.assertEqual(result["state"], "ready")
        self.assertEqual(result["feedback"]["control_instance_id"], "card-panther")
        self.assertEqual(result["feedback"]["instance_id"], "teleop_device")
        self.addCleanup(plugin.stop)

        seq = 0

        def send(*, identity=None, admitted=True, **kwargs):
            nonlocal seq
            seq += 1
            frame = _make_frame(seq=seq, received_ns=clock.now_ns, **kwargs)
            frame.update(identity or {})
            self.assertEqual(plugin.receive(frame), admitted)
            plugin.step()
            clock.advance_ms(200)

        other_instance = {"instance_id": "other_device", "space_epoch": 2}
        other_headset = {"device_id": "another-pico", "space_epoch": 2}
        for _ in range(7):
            send(identity=other_instance, admitted=False, x_pressed=True, a_pressed=True)
        self.assertFalse(plugin.info()["mapped"])
        self.assertEqual(plugin.input_status()["last_error"], "input_binding_mismatch")

        for _ in range(7):
            send(x_pressed=True, a_pressed=True)
        send(left_grip=0.9, right_grip=0.9)
        self.assertEqual(plugin.info()["state"], "active")
        # Let the last good frame expire before exercising foreign button holds.
        clock.advance_ms(200)
        plugin.step()
        before = plugin.info()
        before_arm, before_gripper = len(dev.arm_cmds), len(dev.gripper_cmds)
        for _ in range(7):
            send(identity=other_headset, admitted=False, y_pressed=True, b_pressed=True)
        for _ in range(7):
            send(identity=other_headset, admitted=False, x_pressed=True, a_pressed=True)
        send(identity=other_headset, admitted=False, left_grip=0.9, right_grip=0.9, left_trigger=0.8)
        after = plugin.info()
        self.assertTrue(after["mapped"])
        for key in ("binding", "mapping_epoch", "operator_session_id", "applied_sequence"):
            self.assertEqual(after[key], before[key])
        self.assertEqual(after["feedback"]["source_sequence"], before["feedback"]["source_sequence"])
        self.assertEqual((len(dev.arm_cmds), len(dev.gripper_cmds)), (before_arm, before_gripper))
        self.assertEqual(dev.released, 0)

        send(left_grip=0.9, right_grip=0.9)
        self.assertEqual(plugin.info()["state"], "active")
        for _ in range(7):
            send(y_pressed=True, b_pressed=True)
        self.assertFalse(dev.teleop_active)
        self.assertEqual(plugin.info()["binding"], before["binding"])
        send(identity=other_headset, admitted=False, x_pressed=True, a_pressed=True)

    def test_same_headset_reconnect_requires_fresh_calibration(self):
        clock = _FakeClock()
        dev = _FakePantherDevice()
        plugin = TeleopControlPlugin(dev, {"mode": "live"}, clock=clock, clock_id="test-boot-id", use_bus=False)
        self.assertEqual(plugin.dispatch("start", {"input_topic": COMMAND_TOPIC})["state"], "ready")
        self.addCleanup(plugin.stop)
        for seq in range(1, 8):
            self.assertTrue(plugin.receive(_make_frame(seq=seq, received_ns=clock.now_ns, x_pressed=True, a_pressed=True)))
            plugin.step()
            clock.advance_ms(200)
        self.assertTrue(plugin.info()["mapped"])

        reconnect = dict(_make_frame(seq=1, received_ns=clock.now_ns, left_grip=0.9, right_grip=0.9), connection_epoch=2)
        self.assertTrue(plugin.receive(reconnect))
        plugin.step()
        self.assertEqual(plugin.info()["reason"], "space_changed_recalibrate")
        self.assertFalse(plugin.info()["mapped"])
        self.assertEqual(dev.arm_cmds, [])
        self.assertFalse(plugin.receive(_make_frame(seq=8, received_ns=clock.now_ns)))
        self.assertEqual(plugin.input_status()["last_error"], "stale_input_epoch")

        for seq in range(2, 9):
            clock.advance_ms(200)
            frame = _make_frame(seq=seq, received_ns=clock.now_ns, x_pressed=True, a_pressed=True)
            self.assertTrue(plugin.receive(dict(frame, connection_epoch=2)))
            plugin.step()
        self.assertTrue(plugin.info()["mapped"])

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
        self.assertEqual(dev.prepared_live, [False])
        sequence = plugin.feedback()["sequence"]
        self.assertEqual(plugin.info()["feedback"]["sequence"], sequence)
        self.assertEqual(plugin.feedback()["sequence"], sequence + 1)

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
                left_trigger=0.8 if step_idx else 0.0,
                right_trigger=0.4 if step_idx else 0.0,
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

        # Y+B long press (1.2s) -> reset anchor and relinquish teleop authority
        self.assertTrue(dev.teleop_active)
        for _ in range(7):
            frame = _make_frame(seq=seq, received_ns=clock.now_ns, y_pressed=True, b_pressed=True)
            self.assertTrue(plugin.receive(frame))
            plugin.step()
            seq += 1
            clock.advance_ms(200)
        self.assertFalse(plugin.info()["mapped"])
        self.assertEqual(plugin.info()["reason"], "waiting_baseline_confirmation")
        self.assertFalse(dev.teleop_active)
        self.assertEqual(dev.released, 1)

        # Re-calibrating with X+A re-acquires teleop authority for the next round
        for _ in range(7):
            frame = _make_frame(seq=seq, received_ns=clock.now_ns, x_pressed=True, a_pressed=True)
            self.assertTrue(plugin.receive(frame))
            plugin.step()
            seq += 1
            clock.advance_ms(200)
        self.assertTrue(plugin.info()["mapped"])
        self.assertTrue(dev.teleop_active)
        self.assertEqual(dev.prepared_live, [False, True, True])

        # Stop cleanly releases device
        stop_res = plugin.dispatch("stop", {})
        self.assertEqual(stop_res["state"], "idle")
        self.assertFalse(dev.teleop_active)
        self.assertEqual(dev.released, 2)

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

    def test_repeated_start_keeps_the_first_bus_and_worker(self):
        dev = _FakePantherDevice()
        plugin = TeleopControlPlugin(dev, use_bus=True)
        entered = threading.Event()

        def worker():
            entered.set()
            plugin._stop_event.wait()

        with mock.patch.object(plugin, "_start_bus") as open_bus, mock.patch.object(
            plugin, "_run_loop", side_effect=worker,
        ) as loop:
            try:
                first = plugin.dispatch("start", {"input_topic": COMMAND_TOPIC})
                self.assertEqual(first["state"], "ready")
                self.assertTrue(entered.wait(timeout=1))
                thread = plugin._thread
                duplicate = plugin.dispatch("start", {"input_topic": COMMAND_TOPIC})
                self.assertEqual(duplicate["code"], "teleop_already_started")
                self.assertIs(plugin._thread, thread)
                self.assertEqual(dev.prepared_live, [False])
                open_bus.assert_called_once()
                loop.assert_called_once()
            finally:
                self.assertEqual(plugin.stop()["state"], "idle")

    def test_stop_timeout_keeps_ownership_until_original_worker_exits(self):
        dev = _FakePantherDevice()
        plugin = TeleopControlPlugin(dev, use_bus=False)
        self.assertEqual(plugin.dispatch("start", {"input_topic": COMMAND_TOPIC})["state"], "ready")
        dev.teleop_prepare(live=True)
        plugin._authority_reserved = True
        worker = mock.Mock()
        worker.is_alive.return_value = True
        plugin._thread = worker
        with mock.patch.object(plugin, "_stop_bus") as close_bus:
            result = plugin.stop()
            self.assertEqual(result["code"], "teleop_stop_timeout")
            self.assertTrue(dev.teleop_active)
            self.assertIs(plugin._thread, worker)
            self.assertTrue(plugin._stop_event.is_set())
            duplicate = plugin.dispatch("start", {"input_topic": COMMAND_TOPIC})
            self.assertEqual(duplicate["code"], "teleop_already_started")
            close_bus.assert_not_called()
            worker.is_alive.return_value = False
            self.assertEqual(plugin.stop()["state"], "idle")
            close_bus.assert_called_once()
        self.assertFalse(dev.teleop_active)
        self.assertIsNone(plugin._thread)

    def test_gripper_configuration_updates_live_ownership(self):
        dev = _FakePantherDevice()
        clock = _FakeClock()
        plugin = TeleopControlPlugin(dev, {"mode": "live", "enable_gripper": False},
                                      clock=clock, clock_id="test-boot-id", use_bus=False)
        self.assertEqual(plugin.dispatch("start", {"input_topic": COMMAND_TOPIC})["state"], "ready")
        self.addCleanup(plugin.stop)
        self.assertFalse(dev.grippers_owned)
        plugin.dispatch("config", {"enable_gripper": True})
        self.assertFalse(dev.grippers_owned)
        for seq in range(1, 8):
            plugin.receive(_make_frame(seq=seq, received_ns=clock.now_ns, x_pressed=True, a_pressed=True))
            plugin.step()
            clock.advance_ms(200)
        self.assertTrue(dev.grippers_owned)
        plugin._last_gripper_cmd["left"] = (0.5, 1.0)
        plugin.dispatch("config", {"enable_gripper": False})
        self.assertFalse(dev.grippers_owned)
        self.assertFalse(plugin._last_gripper_cmd)

    def test_device_gripper_commands_respect_the_teleop_lease(self):
        from device import PantherDevice

        dev = PantherDevice.__new__(PantherDevice)
        dev._arm_lock = threading.RLock()
        dev._arm_active = None
        dev._lift_active = None
        dev._gripper_pending = {}
        dev._get = mock.Mock(return_value=(None, None))
        dev._teleop_active = False
        dev._teleop_grippers_owned = False
        dev._joint_limits = _default_live_limits()
        dev._cfg = {"plugins": {"gripper": {}}}
        dev.arm_joint_positions = lambda: [0.0] * 16
        dev._ensure_motion_ready = mock.Mock()
        dev.controller_states = lambda: {
            "dual_arm_forward_position_controller": "active",
            "left_unix_gripper3_controller": "active",
            "right_unix_gripper3_controller": "active",
        }
        dev._publish_gripper_position = mock.Mock()

        dev.teleop_prepare(live=False)
        self.assertFalse(dev._teleop_active)
        self.assertEqual(dev.gripper({"action": "open", "side": "left"})["state"], "commanded")
        dev.teleop_release()
        dev.teleop_prepare(live=True, enable_gripper=False)
        self.assertEqual(dev.gripper({"action": "close", "side": "right"})["state"], "commanded")
        self.assertIn("right", dev._gripper_pending)
        dev.teleop_set_gripper_enabled(True)
        dev._publish_gripper_position.reset_mock()
        for action in ("set", "open", "close"):
            with self.subTest(action=action):
                with self.assertRaisesRegex(RuntimeError, "grippers are reserved by teleop_control"):
                    dev.gripper({"action": action, "side": "both", "position": 0.5})
        dev._publish_gripper_position.assert_not_called()
        dev.teleop_publish_gripper("left", 0.5)
        dev._publish_gripper_position.assert_called_once_with("left", 0.5)

        dev.teleop_release()
        with self.assertRaisesRegex(RuntimeError, "does not own the Panther grippers"):
            dev.teleop_publish_gripper("left", 0.5)
        self.assertEqual(dev.gripper({"action": "open", "side": "left"})["state"], "commanded")


    def test_start_rejected_when_live_joint_limits_unavailable(self):
        clock = _FakeClock()
        dev_empty = _FakePantherDevice(joint_limits={})
        plugin = TeleopControlPlugin(
            dev_empty, {"mode": "live"}, clock=clock, clock_id="test-boot-id", use_bus=False
        )
        res = plugin.dispatch("start", {"input_topic": COMMAND_TOPIC})
        self.assertEqual(res["state"], "error")
        self.assertIn("live /robot_description limits", res["error"])
        self.assertEqual(dev_empty.prepared_live, [])

        # Partial limits (missing one arm joint) must also be rejected
        partial = _default_live_limits()
        partial.pop("joint_ra7")
        dev_partial = _FakePantherDevice(joint_limits=partial)
        plugin_partial = TeleopControlPlugin(
            dev_partial, {"mode": "live"}, clock=clock, clock_id="test-boot-id", use_bus=False
        )
        res_partial = plugin_partial.dispatch("start", {"input_topic": COMMAND_TOPIC})
        self.assertEqual(res_partial["state"], "error")
        self.assertIn("joint_ra7", res_partial["error"])
        self.assertEqual(dev_partial.prepared_live, [])

    def test_real_device_teleop_prepare_requires_live_limits(self):
        from device import PantherDevice

        dev = PantherDevice.__new__(PantherDevice)
        dev._arm_lock = threading.Lock()
        dev._arm_active = None
        dev._teleop_active = False
        dev._joint_limits = {}
        dev.arm_joint_positions = lambda: [0.0] * 16
        dev.controller_states = lambda: {"dual_arm_forward_position_controller": "active"}

        with self.assertRaisesRegex(RuntimeError, "live /robot_description limits"):
            dev.teleop_prepare(live=False)
        self.assertFalse(dev._teleop_active)

    def test_ik_limits_use_live_and_model_intersection(self):
        model_limits = _default_live_limits()
        lo_m, hi_m = model_limits["joint_la0"]
        live_limits = dict(model_limits)
        # Tighter lower bound than URDF, looser upper bound than URDF
        tighter_lo = lo_m + 0.4
        looser_hi = hi_m + 0.8
        live_limits["joint_la0"] = (tighter_lo, looser_hi)

        # Looser lower bound than URDF, tighter upper bound than URDF
        lo_r, hi_r = model_limits["joint_ra1"]
        looser_lo_r = lo_r - 0.8
        tighter_hi_r = hi_r - 0.4
        live_limits["joint_ra1"] = (looser_lo_r, tighter_hi_r)

        kin = PantherArmKinematics(live_limits=live_limits, require_live_limits=True)
        la0 = kin.chains["left"][0]
        ra1 = kin.chains["right"][1]
        self.assertAlmostEqual(la0.lower, tighter_lo, places=6)
        self.assertAlmostEqual(la0.upper, hi_m, places=6)
        self.assertAlmostEqual(ra1.lower, lo_r, places=6)
        self.assertAlmostEqual(ra1.upper, tighter_hi_r, places=6)

        # Clamping respects the intersection
        clamped_l = kin.clamp("left", [lo_m, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
        self.assertAlmostEqual(clamped_l[0], tighter_lo, places=6)
        clamped_r = kin.clamp("right", [0.0, hi_r, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
        self.assertAlmostEqual(clamped_r[1], tighter_hi_r, places=6)

        # Disjoint live/model limits must raise ValueError
        bad_limits = dict(model_limits)
        bad_limits["joint_la0"] = (hi_m + 1.0, hi_m + 2.0)
        with self.assertRaisesRegex(ValueError, "empty joint limit intersection"):
            PantherArmKinematics(live_limits=bad_limits, require_live_limits=True)


    def test_mode_switch_rejected_while_running_and_allowed_when_idle(self):
        clock = _FakeClock()
        dev = _FakePantherDevice()
        plugin = TeleopControlPlugin(
            dev, {"mode": "shadow"}, clock=clock, clock_id="test-boot-id", use_bus=False
        )
        start_res = plugin.dispatch("start", {"input_topic": COMMAND_TOPIC})
        self.assertEqual(start_res["state"], "ready")
        self.assertEqual(dev.prepared_live, [False])

        # Attempting shadow -> live while running must be rejected without flipping mode
        err_res = plugin.dispatch("config", {"mode": "live"})
        self.assertEqual(err_res["state"], "error")
        self.assertIn("stop teleop_control first", err_res["error"])
        self.assertEqual(plugin.info()["mode"], "shadow")

        # Repeat settings are idempotent, changing scale requires idle.
        self.assertEqual(plugin.dispatch("config", {"position_scale": 0.5})["state"], "error")
        ok_res = plugin.dispatch("config", {"mode": "shadow", "position_scale": 0.7})
        self.assertEqual(ok_res["state"], "ready")
        self.assertAlmostEqual(ok_res["position_scale"], 0.7)

        # After stop, switching to live succeeds without acquiring a lease
        plugin.dispatch("stop", {})
        sw_res = plugin.dispatch("config", {"mode": "live"})
        self.assertEqual(sw_res["mode"], "live")
        plugin.dispatch("start", {"input_topic": COMMAND_TOPIC})
        self.assertEqual(dev.prepared_live, [False, False])

        # Attempting live -> shadow while running must also be rejected
        err_back = plugin.dispatch("config", {"mode": "shadow"})
        self.assertEqual(err_back["state"], "error")
        self.assertEqual(plugin.info()["mode"], "live")

    def test_arm_and_teleop_mutual_exclusion_under_concurrent_interleaving(self):
        from types import SimpleNamespace
        from device import PantherDevice

        dev = PantherDevice.__new__(PantherDevice)
        dev._arm_lock = threading.Lock()
        dev._arm_active = None
        dev._lift_active = None
        dev._teleop_active = False
        dev._joint_limits = _default_live_limits()
        dev._model_joint_limits = _default_live_limits()
        dev._cfg = {
            "plugins": {
                "arm_control": {
                    "max_duration_s": 10.0,
                    "min_duration_s": 1.0,
                    "max_speed_deg_s": 60.0,
                    "default_speed_deg_s": 30.0,
                }
            }
        }
        q16 = [0.0] * 16
        joint_names = [*LEFT_ARM_JOINTS, *RIGHT_ARM_JOINTS]
        joint_msg = SimpleNamespace(name=joint_names, position=list(q16))

        # Interleave: arm() passes its early _teleop_active check, then pauses in _get("joints")
        # while a concurrent thread runs teleop_prepare(live=True) and reserves _teleop_active.
        entered_arm = threading.Event()
        teleop_done = threading.Event()

        def _fake_get(key: str):
            if key == "joints":
                if not entered_arm.is_set():
                    entered_arm.set()
                    teleop_done.wait(timeout=2.0)
                return joint_msg, 1e18
            return None, 0.0

        dev._get = _fake_get
        dev._ensure_motion_ready = lambda: None
        dev.arm_joint_positions = lambda: list(q16)
        dev.controller_states = lambda: {"dual_arm_forward_position_controller": "active"}

        arm_exc: list[BaseException] = []

        def _run_arm_call():
            try:
                dev.arm({"action": "move", "side": "left", "j0_deg": 0.0, "duration_s": 2.0})
            except BaseException as exc:
                arm_exc.append(exc)

        t_arm = threading.Thread(target=_run_arm_call)
        t_arm.start()
        self.assertTrue(entered_arm.wait(timeout=2.0))
        # Concurrent teleop_prepare reserves authority before arm() reaches _arm_lock
        dev.teleop_prepare(live=True)
        self.assertTrue(dev._teleop_active)
        teleop_done.set()
        t_arm.join(timeout=2.0)

        self.assertEqual(len(arm_exc), 1)
        self.assertIsInstance(arm_exc[0], RuntimeError)
        self.assertIn("teleop_control is active", str(arm_exc[0]))
        self.assertIsNone(dev._arm_active)

        # Release teleop authority atomically
        dev.teleop_release()
        self.assertFalse(dev._teleop_active)


    def test_init_rejects_invalid_speed_and_rate_config(self):
        clock = _FakeClock()
        dev = _FakePantherDevice()
        for bad_val in (-10.0, 0.0, float("nan"), float("inf"), float("-inf"), True):
            with self.assertRaisesRegex(ValueError, "max_joint_speed_deg_s"):
                TeleopControlPlugin(
                    dev,
                    {"max_joint_speed_deg_s": bad_val},
                    clock=clock,
                    clock_id="test-boot-id",
                    use_bus=False,
                )
            with self.assertRaisesRegex(ValueError, "rate_hz"):
                TeleopControlPlugin(
                    dev,
                    {"rate_hz": bad_val},
                    clock=clock,
                    clock_id="test-boot-id",
                    use_bus=False,
                )


if __name__ == "__main__":
    unittest.main()
