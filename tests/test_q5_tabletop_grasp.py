"""Offline regression tests for Q5 tabletop bottle-grasping cards (q5_kinematics, hand_grasp, arm_move)."""

from __future__ import annotations

import importlib.util
import math
from pathlib import Path
import re
import sys
import threading
import time
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import numpy as np
import yaml


ROOT = Path(__file__).resolve().parents[1]
DRIVER = ROOT / "robotera" / "q5_bundle"


def _load_module(name: str, filename: str):
    spec = importlib.util.spec_from_file_location(name, DRIVER / filename)
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    spec.loader.exec_module(module)
    return module


_control_contract = _load_module("q5_grasp_test_control_contract", "control_contract.py")
_joint_limits = _load_module("q5_grasp_test_joint_limits", "joint_limits.py")
_hand_command = _load_module("q5_grasp_test_hand_command", "hand_command.py")
_q5_kinematics = _load_module("q5_grasp_test_kinematics", "q5_kinematics.py")
_q5_sdk_client = _load_module("q5_grasp_test_sdk_client", "q5_sdk_client.py")


class _AcpRecorder:
    def __init__(self):
        self._lock = threading.Lock()
        self.events: list[tuple[str, str, dict, str]] = []
        self._cond = threading.Condition(self._lock)

    def notify(self, action_id: str | None, status: str, result: dict, tool: str) -> None:
        if not action_id:
            return
        with self._cond:
            self.events.append((action_id, status, result, tool))
            self._cond.notify_all()

    def wait_for(self, action_id: str, timeout: float = 3.0) -> tuple[str, dict, str]:
        deadline = time.monotonic() + timeout
        with self._cond:
            while True:
                for aid, st, res, tool in self.events:
                    if aid == action_id:
                        return st, res, tool
                rem = deadline - time.monotonic()
                if rem <= 0:
                    raise TimeoutError(f"Timed out waiting for ACP completion of {action_id}")
                self._cond.wait(timeout=rem)


_acp_recorder = _AcpRecorder()

with patch.dict(
    sys.modules,
    {
        "body_command": SimpleNamespace(get_router=lambda client, _exec: client.body_router),
        "hand_command": SimpleNamespace(
            HAND_JOINTS=_hand_command.HAND_JOINTS,
            failure=_hand_command.failure,
            finite_number=_hand_command.finite_number,
            get_router=lambda client, _exec: client.hand_router,
        ),
        "control_contract": _control_contract,
        "joint_limits": _joint_limits,
        "q5_kinematics": _q5_kinematics,
        "q5_acp": SimpleNamespace(notify=_acp_recorder.notify),
    },
):
    hand_grasp = _load_module("q5_hand_grasp_under_test", "hand_grasp.py")
    arm_move = _load_module("q5_arm_move_under_test", "arm_move.py")


class _FakeRouter:
    def __init__(self, topic: str, on_publish=None, available: bool = True):
        self._lock = threading.Lock()
        self._owner: str | None = None
        self.topic = topic
        self.available = available
        self.published: list[dict[str, float]] = []
        self._on_publish = on_publish
        self.fail_publish = False

    @property
    def owner(self) -> str | None:
        with self._lock:
            return self._owner

    def status(self) -> dict:
        return {
            "ros_publisher_available": self.available,
            "active_owner": self.owner,
            "topic": self.topic,
        }

    def acquire(self, owner: str) -> bool:
        with self._lock:
            if self._owner not in (None, owner):
                return False
            self._owner = owner
            return True

    def release(self, owner: str) -> None:
        with self._lock:
            if self._owner == owner:
                self._owner = None

    def publish(self, positions: dict[str, float]) -> bool:
        if self.fail_publish:
            return False
        cmd = {k: float(v) for k, v in positions.items()}
        self.published.append(cmd)
        if self._on_publish is not None:
            self._on_publish(cmd)
        return True


def _default_full_joints() -> dict[str, float]:
    joints: dict[str, float] = {
        "ankle_joint": 0.245,
        "knee_joint": -0.455,
        "hip_joint": 0.321,
        "waist_yaw_joint": 0.0,
        "neck_yaw_joint": 0.0,
        "neck_pitch_joint": 0.25,
    }
    for name in _q5_kinematics.LEFT_ARM_JOINTS:
        joints[name] = 0.0
    for name in _q5_kinematics.RIGHT_ARM_JOINTS:
        joints[name] = 0.0
    joints["left_elbow_pitch_joint"] = -1.20
    joints["right_elbow_pitch_joint"] = -1.20
    for name in _hand_command.HAND_JOINTS:
        joints[name] = 0.15 if name.endswith("thumb_rota_joint1") else 0.0
    return joints


class _FakeQ5Client:
    def __init__(self, fsm_state: int = 4):
        self.joints = _default_full_joints()
        self.efforts = {name: 0.0 for name in self.joints}
        self.seq = 1
        self.age_ms = 5
        self.freeze_ros_messages = False
        self.fresh = True
        self.lifecycle = "active"
        self.fsm_state = fsm_state
        self.fsm_fresh = True
        self.on_hand_cmd = self._follow_hand_freely
        self.on_body_cmd = self._follow_body_freely
        self.hand_router = _FakeRouter("/hand_controller/commands", on_publish=self._dispatch_hand_cmd)
        self.body_router = _FakeRouter("/wr1_controller/commands", on_publish=self._dispatch_body_cmd)

    def _dispatch_hand_cmd(self, cmd: dict[str, float]) -> None:
        if self.freeze_ros_messages:
            return
        self.on_hand_cmd(cmd)
        self.seq += 1

    def _dispatch_body_cmd(self, cmd: dict[str, float]) -> None:
        if self.freeze_ros_messages:
            return
        self.on_body_cmd(cmd)
        self.seq += 1

    def _follow_hand_freely(self, cmd: dict[str, float]) -> None:
        self.joints.update(cmd)
        for k in cmd:
            # Emulate positive free-air / baseline effort noise observed on real Q5 left hand (+45..+75).
            self.efforts[k] = 55.0 if k.startswith("left_") else -8.0

    def _follow_body_freely(self, cmd: dict[str, float]) -> None:
        self.joints.update(cmd)

    def get_lifecycle_state(self) -> str:
        return self.lifecycle

    def snapshot(self) -> dict:
        return {
            "available": True,
            "fresh": self.fresh,
            "seq": self.seq,
            "age_ms": self.age_ms,
            "received_at_ms": 1700000000000 + self.seq * 50,
            "joints": dict(self.joints),
            "efforts": dict(self.efforts),
            "joint_names": list(self.joints),
        }

    def sensor_snapshot(self, name: str) -> dict:
        if name == "robot_status":
            return {"available": True, "fresh": self.fsm_fresh, "state": self.fsm_state}
        return {"available": False, "fresh": False}


class _DoneFuture:
    def __init__(self, success: bool = True, message: str = "ok"):
        self._res = SimpleNamespace(success=success, message=message)

    def done(self) -> bool:
        return True

    def result(self):
        return self._res


class TestQ5ManifestAndKinematics(unittest.TestCase):
    def test_manifest_config_and_dockerfile_stay_in_sync(self):
        driver_yaml = yaml.safe_load((DRIVER / "driver.yaml").read_text(encoding="utf-8"))
        config_yaml = yaml.safe_load((DRIVER / "config.yaml").read_text(encoding="utf-8"))
        dockerfile = (DRIVER / "Dockerfile").read_text(encoding="utf-8")

        cards = {c["name"]: c["type"] for c in driver_yaml["cards"]}
        self.assertEqual(cards.get("hand_grasp"), "actuator")
        self.assertEqual(cards.get("arm_move"), "actuator")
        self.assertTrue(config_yaml["plugins"]["hand_grasp"]["enabled"])
        self.assertTrue(config_yaml["plugins"]["arm_move"]["enabled"])

        copied_modules = set(
            re.findall(r"^COPY ([A-Za-z0-9_]+\.py) /work/", dockerfile, flags=re.MULTILINE)
        )
        runtime_modules = {
            p.name for p in DRIVER.glob("*.py") if not p.name.startswith("test_")
        }
        self.assertSetEqual(copied_modules, runtime_modules)

    def test_analytical_jacobian_matches_finite_differences_both_arms(self):
        kin = _q5_kinematics.Q5Kinematics()
        eps = 1e-6
        for side, q_test in (
            ("right", np.array([-0.42, -0.28, -0.15, -1.18, 0.22, -0.18, 0.12])),
            ("left", np.array([-0.38, 0.31, 0.18, -1.25, -0.20, 0.14, -0.10])),
        ):
            p0, R0, J_analytic = kin.arm_fk_jacobian(side, q_test)
            J_num = np.zeros((6, 7), dtype=np.float64)
            for i in range(7):
                dq = np.zeros(7, dtype=np.float64)
                dq[i] = eps
                p_plus, R_plus, _ = kin.arm_fk_jacobian(side, q_test + dq)
                p_minus, R_minus, _ = kin.arm_fk_jacobian(side, q_test - dq)
                J_num[:3, i] = (p_plus - p_minus) / (2.0 * eps)
                J_num[3:, i] = _q5_kinematics.so3_log(R_plus @ R_minus.T) / (2.0 * eps)
            np.testing.assert_allclose(J_analytic, J_num, atol=1e-5, err_msg=f"Jacobian mismatch on {side}")

    def test_side_grasp_stays_level_with_floor_under_leg_crouch_and_ik_converges(self):
        kin = _q5_kinematics.Q5Kinematics()
        joints = _default_full_joints()  # ankle=0.245, knee=-0.455, hip=0.321 -> +0.111 rad torso pitch
        joints["waist_yaw_joint"] = 0.25

        T_bt = kin.base_to_torso(joints)
        for side, y_sign in (("right", -1.0), ("left", 1.0)):
            R_torso_goal = kin.side_grasp_rotation_in_torso(side, joints, approach_yaw_deg=0.0)
            R_base_goal = T_bt[:3, :3] @ R_torso_goal
            # In base_link, thumb direction (+Y_palm for right, -Y_palm for left) must point straight up [0, 0, 1].
            thumb_col_in_base = R_base_goal[:, 1] if side == "right" else -R_base_goal[:, 1]
            np.testing.assert_allclose(thumb_col_in_base, np.array([0.0, 0.0, 1.0]), atol=1e-6)
            # And palm approach (+Z_palm) must be strictly horizontal in base_link (z component == 0).
            self.assertAlmostEqual(float(R_base_goal[2, 2]), 0.0, places=6)

            target_torso = np.array([0.38, y_sign * 0.18, -0.10], dtype=np.float64)
            q_sol = kin.solve_ik(side, target_torso, R_torso_goal)
            p_fk, R_fk, _ = kin.arm_fk_jacobian(side, q_sol)
            self.assertLess(float(np.linalg.norm(p_fk - target_torso)), 0.004)
            self.assertLess(float(np.linalg.norm(_q5_kinematics.so3_log(R_torso_goal @ R_fk.T))), 0.035)
            lo, hi = kin.arm_limits(side, margin_rad=0.015)
            self.assertTrue(np.all(q_sol >= lo - 1e-7) and np.all(q_sol <= hi + 1e-7))

    def test_cartesian_straight_line_waypoints_stay_on_3d_segment_and_reject_unreachable(self):
        kin = _q5_kinematics.Q5Kinematics()
        joints = _default_full_joints()
        R_side = kin.side_grasp_rotation_in_torso("right", joints)
        p_start = np.array([0.30, -0.18, -0.12], dtype=np.float64)
        p_end = np.array([0.40, -0.18, 0.02], dtype=np.float64)
        q_start = kin.solve_ik("right", p_start, R_side)

        waypoints = kin.plan_cartesian_path("right", q_start, p_end, R_side, waypoint_step_m=0.025)
        self.assertGreaterEqual(len(waypoints), 6)
        line_dir = p_end - p_start
        line_len_sq = float(np.dot(line_dir, line_dir))
        for q_wp in waypoints:
            p_wp, R_wp, _ = kin.arm_fk_jacobian("right", q_wp)
            proj = max(0.0, min(1.0, float(np.dot(p_wp - p_start, line_dir)) / line_len_sq))
            closest = p_start + proj * line_dir
            self.assertLess(float(np.linalg.norm(p_wp - closest)), 0.005)
            self.assertLess(float(np.linalg.norm(_q5_kinematics.so3_log(R_side @ R_wp.T))), 0.035)

        with self.assertRaises(_q5_kinematics.KinematicsError) as ctx:
            kin.solve_ik("right", np.array([1.25, -0.18, 0.0]), R_side)
        self.assertEqual(ctx.exception.code, "IK_UNREACHABLE")

    def test_camera_and_base_frame_targets_map_accurately_to_torso(self):
        kin = _q5_kinematics.Q5Kinematics()
        joints = _default_full_joints()
        joints["neck_yaw_joint"] = -0.20
        joints["neck_pitch_joint"] = 0.32
        joints["waist_yaw_joint"] = 0.18

        p_cam = (0.45, -0.10, -0.08)
        p_torso_from_cam = kin.target_to_torso(frame="camera", pos_xyz=p_cam, joint_angles=joints)
        T_bt = kin.base_to_torso(joints)
        p_base = T_bt[:3, :3] @ p_torso_from_cam + T_bt[:3, 3]
        p_torso_from_base = kin.target_to_torso(frame="base", pos_xyz=tuple(p_base), joint_angles=joints)
        np.testing.assert_allclose(p_torso_from_cam, p_torso_from_base, atol=1e-7)

    def test_missing_camera_or_base_chain_joints_fail_closed_without_zero_fallback(self):
        kin = _q5_kinematics.Q5Kinematics()
        # Missing neck_pitch_joint must fail camera transform rather than assuming 0.0 rad head pitch!
        no_neck = _default_full_joints()
        del no_neck["neck_pitch_joint"]
        with self.assertRaises(_q5_kinematics.KinematicsError) as cam_ctx:
            kin.target_to_torso(frame="camera", pos_xyz=(0.45, -0.15, -0.10), joint_angles=no_neck)
        self.assertEqual(cam_ctx.exception.code, "JOINT_UNAVAILABLE")
        self.assertIn("neck_pitch_joint", cam_ctx.exception.details["missing_joints"])
        # describe_live_frames reports camera_in_torso as None instead of fabricating a 0-angle pose.
        live_no_neck = kin.describe_live_frames(no_neck)
        self.assertIsNone(live_no_neck["camera_in_torso"])
        self.assertIsNotNone(live_no_neck["palms"]["right"]["torso"])

        # Missing waist/leg joints must fail base-frame transform rather than assuming 0.0 rad!
        no_leg = _default_full_joints()
        del no_leg["knee_joint"]
        with self.assertRaises(_q5_kinematics.KinematicsError) as base_ctx:
            kin.target_to_torso(frame="base", pos_xyz=(0.40, -0.18, 0.90), joint_angles=no_leg)
        self.assertEqual(base_ctx.exception.code, "JOINT_UNAVAILABLE")
        self.assertIn("knee_joint", base_ctx.exception.details["missing_joints"])

        # arm_move(frame="camera") rejects missing neck joints before acquiring BodyCommandRouter!
        client = _FakeQ5Client()
        del client.joints["neck_pitch_joint"]
        plugin = arm_move.Plugin({"publish_rate_hz": 20.0}, "q5", None, client)
        res = plugin.dispatch(
            "move_eef",
            {"side": "right", "frame": "camera", "x_m": 0.45, "y_m": -0.12, "z_m": -0.10},
        )
        self.assertFalse(res["ok"])
        self.assertEqual(res["code"], "JOINT_UNAVAILABLE")
        self.assertEqual(len(client.body_router.published), 0)
        self.assertIsNone(client.body_router.owner)


class TestQ5HandGraspCard(unittest.TestCase):
    def _make_plugin(self, client: _FakeQ5Client | None = None, **overrides):
        client = client or _FakeQ5Client()
        cfg = {
            "publish_rate_hz": 200.0,  # Fast deterministic ticks for unit tests
            "prep_step_rad": 0.10,
            "close_step_rad": 0.03,
            "hold_repetitions": 2,
            **overrides,
        }
        return hand_grasp.Plugin(cfg, "q5", None, client), client

    def test_prepare_grasp_bottle_contact_and_release_cycle(self):
        plugin, client = self._make_plugin()

        # 1. Prepare right hand -> opens fingers to 0 and rotates thumb into opposition (~0.90 rad).
        res_prep = plugin.dispatch("prepare", {"side": "right", "mode": "cylinder"})
        self.assertTrue(res_prep["ok"])
        st, payload, tool = _acp_recorder.wait_for(res_prep["action_id"])
        self.assertEqual((st, tool), ("completed", "hand_grasp"))
        self.assertAlmostEqual(client.joints["right_hand_thumb_rota_joint1"], 0.90, places=2)
        self.assertAlmostEqual(client.joints["right_hand_thumb_bend_joint"], 0.0, places=3)
        self.assertAlmostEqual(client.joints["right_hand_index_joint1"], 0.0, places=3)

        # 2. Simulate a 500ml water bottle surface at ~0.44 rad (thumb/index/mid hit effort resistance,
        #    ring/pinky physically block on bottle wall via position lag).
        bottle_surface = {
            "right_hand_thumb_bend_joint": 0.40,
            "right_hand_index_joint1": 0.44,
            "right_hand_mid_joint1": 0.45,
            "right_hand_ring_joint1": 0.50,
            "right_hand_pinky_joint1": 0.52,
        }

        def _simulate_bottle(cmd: dict[str, float]) -> None:
            for k, target in cmd.items():
                surf = bottle_surface.get(k)
                if surf is not None and target > surf:
                    client.joints[k] = surf
                    if k in ("right_hand_thumb_bend_joint", "right_hand_index_joint1", "right_hand_mid_joint1"):
                        client.efforts[k] = -260.0  # Closing contact resistance
                    else:
                        client.efforts[k] = -35.0   # Low current, caught by position-lag stall detector
                else:
                    client.joints[k] = target
                    # Positive baseline effort must never false-trigger closing contact.
                    client.efforts[k] = 190.0 if k.endswith("thumb_rota_joint1") else 40.0

        client.on_hand_cmd = _simulate_bottle
        res_grasp = plugin.dispatch("grasp", {"side": "right", "mode": "cylinder", "tightness": "normal"})
        self.assertTrue(res_grasp["ok"])
        st, payload, _ = _acp_recorder.wait_for(res_grasp["action_id"])
        self.assertEqual(st, "completed")
        self.assertTrue(payload["grasped"])
        r_report = payload["hands"]["right"]
        self.assertTrue(r_report["grasped"])
        self.assertEqual(r_report["contact_count"], 5)
        self.assertEqual(r_report["joints"]["right_hand_index_joint1"]["reason"], "effort")
        self.assertEqual(r_report["joints"]["right_hand_ring_joint1"]["reason"], "position_stall")
        # Fingers froze with gentle preload (~0.045 rad) instead of crushing to 0.88 rad.
        self.assertLess(payload["targets_rad"]["right_hand_index_joint1"], 0.55)
        self.assertLess(payload["targets_rad"]["right_hand_ring_joint1"], 0.62)

        # 3. Release -> uncurls fingers to 0.0 and parks thumb_rota at 0.15 rad (clear of 0.06 hard stop).
        client.on_hand_cmd = client._follow_hand_freely
        res_rel = plugin.dispatch("release", {"side": "right"})
        st, payload, _ = _acp_recorder.wait_for(res_rel["action_id"])
        self.assertEqual(st, "completed")
        self.assertTrue(payload["released"])
        self.assertAlmostEqual(client.joints["right_hand_index_joint1"], 0.0, places=3)
        self.assertAlmostEqual(client.joints["right_hand_thumb_rota_joint1"], 0.15, places=3)
        self.assertIsNone(client.hand_router.owner)

    def test_empty_air_grasp_reports_grasped_false_and_caps_thumb_bend(self):
        plugin, client = self._make_plugin()
        res = plugin.dispatch("grasp", {"side": "left", "mode": "cylinder", "tightness": "normal"})
        self.assertTrue(res["ok"])
        st, payload, _ = _acp_recorder.wait_for(res["action_id"])
        self.assertEqual(st, "completed")
        self.assertFalse(payload["grasped"])
        self.assertEqual(payload["hands"]["left"]["reason"], "empty_closure")
        # Left thumb_bend must never exceed 0.68 rad (avoids Q5 #010's 0.77 rad palmar hard stop).
        self.assertLessEqual(client.joints["left_hand_thumb_bend_joint"], 0.68 + 1e-6)

    def test_safety_gates_and_response_gate_ordering(self):
        client = _FakeQ5Client(fsm_state=7)  # E_STOP
        plugin = hand_grasp.Plugin({"publish_rate_hz": 200.0}, "q5", None, client, gate_http_responses=True)
        self.assertEqual(plugin.dispatch("grasp", {"side": "right"})["code"], "Q5_FSM_NOT_READY")

        client.fsm_state = 4
        res = plugin.dispatch("release", {"side": "right"})
        self.assertTrue(res["ok"])
        aid = res["action_id"]
        # Before response_sent(aid), ACP callback must remain gated even though motion finished quickly.
        time.sleep(0.08)
        self.assertFalse(any(e[0] == aid for e in _acp_recorder.events))
        plugin.response_sent(aid)
        st, _, _ = _acp_recorder.wait_for(aid, timeout=1.0)
        self.assertEqual(st, "completed")

    def test_duplicate_ros_snapshot_skips_window_append_and_single_frame_effort_spike(self):
        # Verify Q5SdkClient increments monotonic seq on every _on_joint_state ROS callback.
        sdk = _q5_sdk_client.Q5SdkClient()
        stamp = SimpleNamespace(sec=10, nanosec=0)
        msg = SimpleNamespace(
            name=["right_hand_index_joint1"],
            position=[0.2],
            velocity=[0.0],
            effort=[-10.0],
            header=SimpleNamespace(stamp=stamp, frame_id=""),
        )
        sdk._on_joint_state(msg)
        s1 = sdk.snapshot()["seq"]
        sdk._on_joint_state(msg)
        s2 = sdk.snapshot()["seq"]
        self.assertEqual((s1, s2), (1, 2))

        # Simulate an asynchronous slow/jittery ROS publisher that only delivers a new
        # /joint_states message on every 4th snapshot() poll, AND includes a single-message
        # -260 effort glitch cached across 4 polls. Without message-identity deduplication,
        # 4 repeated polls of the same cached position/effort would falsely trigger both
        # effort_confirm_frames=2 and position_stall!
        client = _FakeQ5Client()
        client.joints["right_hand_thumb_rota_joint1"] = 0.90  # Already in opposition
        pending_cmd: dict[str, float] = {}
        poll_counter = {"n": 0, "spiked_once": False}
        orig_snapshot = client.snapshot

        client.hand_router = _FakeRouter("/hand_controller/commands", on_publish=lambda cmd: pending_cmd.update(cmd))

        def _slow_ros_snapshot() -> dict:
            poll_counter["n"] += 1
            if pending_cmd and poll_counter["n"] % 4 == 0:
                client.joints.update(pending_cmd)
                for k in pending_cmd:
                    if not poll_counter["spiked_once"] and pending_cmd.get("right_hand_index_joint1", 0.0) >= 0.25:
                        client.efforts[k] = -260.0 if k == "right_hand_index_joint1" else -8.0
                        if k == "right_hand_index_joint1":
                            poll_counter["spiked_once"] = True
                    else:
                        client.efforts[k] = -8.0
                client.seq += 1
            return orig_snapshot()

        client.snapshot = _slow_ros_snapshot
        plugin, _ = self._make_plugin(client, feedback_timeout_s=0.5)
        res = plugin.dispatch("grasp", {"side": "right", "mode": "cylinder", "tightness": "normal"})
        self.assertTrue(res["ok"])
        st, payload, _ = _acp_recorder.wait_for(res["action_id"], timeout=4.0)
        self.assertEqual(st, "completed")
        self.assertFalse(payload["grasped"])
        self.assertEqual(payload["hands"]["right"]["reason"], "empty_closure")

    def test_frozen_ros_joint_states_aborts_with_stale_error_instead_of_false_grasp(self):
        client = _FakeQ5Client()
        client.joints["right_hand_thumb_rota_joint1"] = 0.90
        client.freeze_ros_messages = True  # snap["fresh"] stays True (5s SDK cache), but seq never advances
        plugin, _ = self._make_plugin(client, publish_rate_hz=100.0, feedback_timeout_s=0.12)
        res = plugin.dispatch("grasp", {"side": "right"})
        self.assertTrue(res["ok"])
        st, payload, _ = _acp_recorder.wait_for(res["action_id"], timeout=2.0)
        self.assertEqual(st, "error")
        self.assertEqual(payload["error"]["code"], "JOINT_STATE_STALE")
        self.assertFalse(payload["grasped"])
        # Only the 1 initial step before feedback froze was sent; no keepalive or post-error hold spam,
        # and the hand router lease is immediately released.
        self.assertEqual(len(client.hand_router.published), 1)
        self.assertIsNone(client.hand_router.owner)

    def test_mid_grasp_estop_stops_publishing_immediately_and_releases_lease(self):
        client = _FakeQ5Client()
        client.joints["right_hand_thumb_rota_joint1"] = 0.90
        published_when_estopped = {"count": None}

        def _trip_estop_on_second_step(cmd: dict[str, float]) -> None:
            client.joints.update(cmd)
            if len(client.hand_router.published) == 2:
                client.fsm_state = 7  # E_STOP mid-grasp!
                published_when_estopped["count"] = len(client.hand_router.published)

        client.on_hand_cmd = _trip_estop_on_second_step
        plugin, _ = self._make_plugin(client, publish_rate_hz=100.0)
        res = plugin.dispatch("grasp", {"side": "right"})
        self.assertTrue(res["ok"])
        st, payload, _ = _acp_recorder.wait_for(res["action_id"], timeout=2.0)
        self.assertEqual(st, "error")
        self.assertEqual(payload["error"]["code"], "Q5_FSM_NOT_READY")
        # Zero hold/last_cmd packets may be published after E_STOP is observed!
        self.assertEqual(len(client.hand_router.published), published_when_estopped["count"])
        self.assertIsNone(client.hand_router.owner)

    def test_interpolation_stops_at_hand_feedback_timeout(self):
        for action in ("prepare", "release", "grasp"):
            with self.subTest(action=action):
                plugin, client = self._make_plugin(feedback_timeout_s=0.1)
                client.joints["right_hand_index_joint1"] = 0.5
                client.on_hand_cmd = lambda cmd: setattr(client, "age_ms", 101)
                res = plugin.dispatch(action, {})
                st, payload, _ = _acp_recorder.wait_for(res["action_id"])
                self.assertEqual((st, payload["error"]["code"]), ("error", "JOINT_STATE_STALE"))
                self.assertEqual(len(client.hand_router.published), 1)
                self.assertIsNone(client.hand_router.owner)

    def test_contact_preload_and_estop_during_hold(self):
        for estop in (False, True):
            with self.subTest(estop=estop):
                plugin, client = self._make_plugin(close_step_rad=0.02, hold_repetitions=3)
                client.joints["right_hand_thumb_rota_joint1"] = 0.90
                cmds = client.hand_router.published
                finger = "right_hand_index_joint1"

                def contact(cmd):
                    client.joints.update(cmd)
                    client.efforts.update({j: -500.0 for j in cmd})
                    if estop and len(cmds) > 1 and cmd == cmds[-2]:
                        client.fsm_state = 7

                client.on_hand_cmd = contact
                res = plugin.dispatch("grasp", {"tightness": "firm"})
                st, payload, _ = _acp_recorder.wait_for(res["action_id"])
                if estop:
                    self.assertEqual(st, "error")
                    self.assertEqual(payload["error"]["code"], "Q5_FSM_NOT_READY")
                    self.assertFalse(payload["grasped"])
                    self.assertNotEqual(cmds[-3], cmds[-2])
                else:
                    self.assertEqual(st, "completed")
                    self.assertTrue(payload["grasped"])
                    report = payload["hands"]["right"]["joints"][finger]
                    self.assertAlmostEqual(cmds[-1][finger], report["contact_angle_rad"] + 0.07)
                    for prev, cur in zip(cmds, cmds[1:]):
                        self.assertLessEqual(abs(cur[finger] - prev[finger]), 0.020001)
                self.assertIsNone(client.hand_router.owner)

    def test_non_finite_joint_feedback_is_rejected_at_sdk_and_card_boundaries(self):
        # 1. Q5SdkClient drops NaN/Inf at the ROS subscription source.
        sdk = _q5_sdk_client.Q5SdkClient()
        msg = SimpleNamespace(
            name=["right_hand_index_joint1", "right_shoulder_pitch_joint"],
            position=[float("nan"), 0.25],
            velocity=[float("inf"), 0.0],
            effort=[float("-inf"), -5.0],
            header=SimpleNamespace(stamp=SimpleNamespace(sec=1, nanosec=0), frame_id=""),
        )
        sdk._on_joint_state(msg)
        snap = sdk.snapshot()
        self.assertNotIn("right_hand_index_joint1", snap["joints"])
        self.assertEqual(snap["joints"]["right_shoulder_pitch_joint"], 0.25)
        self.assertNotIn("right_hand_index_joint1", snap["velocities"])
        self.assertNotIn("right_hand_index_joint1", snap["efforts"])

        # 2. hand_grasp uniformly rejects NaN/Inf feedback without publishing NaN motor commands.
        client = _FakeQ5Client()
        client.joints["right_hand_index_joint1"] = float("nan")
        h_plugin, _ = self._make_plugin(client)
        h_res = h_plugin.dispatch("grasp", {"side": "right"})
        self.assertFalse(h_res["ok"])
        self.assertEqual(h_res["code"], "JOINT_STATE_INVALID")
        self.assertEqual(len(client.hand_router.published), 0)

        # 3. arm_move uniformly rejects NaN/Inf feedback (including omitted joints in move_joints
        #    and leg/waist/neck FK chain joints) so NaN never reaches /wr1_controller/commands.
        arm_client = _FakeQ5Client()
        arm_client.joints["right_wrist_roll_joint"] = float("nan")  # Omitted in move_joints call below!
        a_plugin = arm_move.Plugin({"publish_rate_hz": 20.0}, "q5", None, arm_client)
        a_res = a_plugin.dispatch("move_joints", {"side": "right", "shoulder_pitch_deg": -20.0})
        self.assertFalse(a_res["ok"])
        self.assertEqual(a_res["code"], "JOINT_STATE_INVALID")
        self.assertEqual(len(arm_client.body_router.published), 0)

        arm_client.joints["right_wrist_roll_joint"] = 0.0
        arm_client.joints["waist_yaw_joint"] = float("inf")
        a_res2 = a_plugin.dispatch("move_eef", {"side": "right", "frame": "base", "x_m": 0.35, "y_m": -0.18, "z_m": 0.90})
        self.assertFalse(a_res2["ok"])
        self.assertEqual(a_res2["code"], "JOINT_STATE_INVALID")
        self.assertEqual(len(arm_client.body_router.published), 0)

    def test_release_verifies_physical_finger_opening_and_fails_if_jammed(self):
        client = _FakeQ5Client()
        client.joints["right_hand_index_joint1"] = 0.52
        client.joints["right_hand_mid_joint1"] = 0.50
        client.joints["right_hand_thumb_bend_joint"] = 0.45
        client.joints["right_hand_thumb_rota_joint1"] = 0.90

        # Simulate index finger mechanically snagged at 0.42 rad even when commanded to 0.0 rad!
        def _jammed_index(cmd: dict[str, float]) -> None:
            for k, v in cmd.items():
                if k == "right_hand_index_joint1":
                    client.joints[k] = max(0.42, v)
                else:
                    client.joints[k] = v

        client.on_hand_cmd = _jammed_index
        plugin, _ = self._make_plugin(client, publish_rate_hz=150.0, settle_timeout_s=0.15, settle_tolerance_rad=0.08)
        res = plugin.dispatch("release", {"side": "right"})
        self.assertTrue(res["ok"])
        st, payload, _ = _acp_recorder.wait_for(res["action_id"], timeout=2.0)
        self.assertEqual(st, "error")
        self.assertEqual(payload["error"]["code"], "SETTLE_TIMEOUT")
        self.assertFalse(payload["released"])
        self.assertIsNone(client.hand_router.owner)

    def test_partial_thumb_opposition_at_072_rad_interpolates_without_step_jump(self):
        # Exact reproduction: thumb_rota starts right at opposition_ready_min (0.72 rad), skipping
        # Phase 1 prep, while default prep_step_rad=0.04 and close_step_rad=0.02.
        client = _FakeQ5Client()
        client.joints["right_hand_thumb_rota_joint1"] = 0.72
        initial_pos = {
            k: v for k, v in client.joints.items() if k.startswith("right_hand_")
        }
        plugin, _ = self._make_plugin(
            client,
            publish_rate_hz=200.0,
            prep_step_rad=0.04,
            close_step_rad=0.02,
        )
        res = plugin.dispatch("grasp", {"side": "right", "mode": "cylinder"})
        self.assertTrue(res["ok"])
        st, payload, _ = _acp_recorder.wait_for(res["action_id"], timeout=3.0)
        self.assertEqual(st, "completed")
        self.assertAlmostEqual(payload["targets_rad"]["right_hand_thumb_rota_joint1"], 0.90, places=4)

        # Verify first command vs initial feedback AND every consecutive command pair obey step bounds!
        cmds = client.hand_router.published
        self.assertGreaterEqual(len(cmds), 5)
        prev = initial_pos
        for idx, cmd in enumerate(cmds):
            rota_delta = abs(cmd["right_hand_thumb_rota_joint1"] - prev["right_hand_thumb_rota_joint1"])
            self.assertLessEqual(
                rota_delta,
                0.04 + 1e-6,
                f"thumb_rota jumped {rota_delta:.4f} rad (> 0.04) at command index {idx}",
            )
            for j in (
                "right_hand_thumb_bend_joint",
                "right_hand_index_joint1",
                "right_hand_mid_joint1",
                "right_hand_ring_joint1",
                "right_hand_pinky_joint1",
            ):
                finger_delta = abs(cmd[j] - prev[j])
                self.assertLessEqual(
                    finger_delta,
                    0.02 + 1e-6,
                    f"{j} jumped {finger_delta:.4f} rad (> 0.02) at command index {idx}",
                )
            prev = cmd


class TestQ5ArmMoveCard(unittest.TestCase):
    def _make_plugin(self, client: _FakeQ5Client | None = None, **overrides):
        client = client or _FakeQ5Client(fsm_state=4)
        cfg = {
            "publish_rate_hz": 20.0,
            "max_step_rad": 0.030,
            "hold_repetitions": 2,
            "limit_margin_rad": 0.015,
            "settle_tolerance_rad": 0.045,
            "settle_timeout_s": 0.5,
            **overrides,
        }
        return arm_move.Plugin(cfg, "q5", None, client), client

    def test_full_tabletop_bottle_reach_approach_and_vertical_lift_sequence(self):
        # Start in READY(3) to verify lightweight /activate_service transition without arm swing.
        client = _FakeQ5Client(fsm_state=3)
        plugin, _ = self._make_plugin(client)

        def _activate_call_async(_req):
            client.fsm_state = 4
            return _DoneFuture(True, "activated")

        plugin._activate_client = SimpleNamespace(
            wait_for_service=lambda timeout_sec=5.0: True,
            call_async=_activate_call_async,
        )

        # Step 1: tabletop_ready
        r1 = plugin.dispatch("tabletop_ready", {"side": "right", "speed": "fast"})
        self.assertTrue(r1["ok"])
        st, p1, _ = _acp_recorder.wait_for(r1["action_id"], timeout=6.0)
        self.assertEqual(st, "completed")
        palm_ready = p1["live_frames"]["palms"]["right"]["torso"]["position_m"]
        self.assertAlmostEqual(palm_ready["x"], 0.32, delta=0.006)
        self.assertAlmostEqual(palm_ready["y"], -0.18, delta=0.006)
        self.assertAlmostEqual(palm_ready["z"], -0.10, delta=0.006)

        # Step 2: move_relative dx_m=+0.08 (straight horizontal approach onto water bottle)
        client.body_router.published.clear()
        r2 = plugin.dispatch("move_relative", {"side": "right", "dx_m": 0.08, "speed": "normal"})
        self.assertTrue(r2["ok"])
        st, p2, _ = _acp_recorder.wait_for(r2["action_id"], timeout=6.0)
        self.assertEqual(st, "completed")
        palm_at_bottle = p2["live_frames"]["palms"]["right"]["torso"]["position_m"]
        self.assertAlmostEqual(palm_at_bottle["x"], 0.40, delta=0.006)
        self.assertAlmostEqual(palm_at_bottle["y"], -0.18, delta=0.006)
        self.assertAlmostEqual(palm_at_bottle["z"], -0.10, delta=0.006)

        # Step 3: move_relative dz_m=+0.12 (straight vertical lift keeping bottle level!)
        kin = _q5_kinematics.Q5Kinematics()
        published_before_lift = len(client.body_router.published)
        r3 = plugin.dispatch("move_relative", {"side": "right", "dz_m": 0.12, "speed": "normal"})
        self.assertTrue(r3["ok"])
        st, p3, _ = _acp_recorder.wait_for(r3["action_id"], timeout=6.0)
        self.assertEqual(st, "completed")
        palm_lifted = p3["live_frames"]["palms"]["right"]["torso"]["position_m"]
        self.assertAlmostEqual(palm_lifted["x"], 0.40, delta=0.006)
        self.assertAlmostEqual(palm_lifted["y"], -0.18, delta=0.006)
        self.assertAlmostEqual(palm_lifted["z"], 0.02, delta=0.006)

        # Verify every published step during lift stayed on the vertical line (x, y drift < 6 mm)
        # and respected max_step_rad.
        lift_cmds = client.body_router.published[published_before_lift:]
        self.assertGreater(len(lift_cmds), 4)
        prev_cmd = None
        for cmd in lift_cmds:
            q_vec = [cmd[j] for j in _q5_kinematics.RIGHT_ARM_JOINTS]
            p_step, _, _ = kin.arm_fk_jacobian("right", q_vec)
            self.assertLess(abs(float(p_step[0]) - 0.40), 0.006)
            self.assertLess(abs(float(p_step[1]) - (-0.18)), 0.006)
            if prev_cmd is not None:
                step_delta = max(abs(cmd[j] - prev_cmd[j]) for j in _q5_kinematics.RIGHT_ARM_JOINTS)
                self.assertLessEqual(step_delta, 0.030 + 1e-4)
            prev_cmd = cmd

    def test_unreachable_eef_rejected_before_router_lease_and_move_joints_preserves_omitted(self):
        plugin, client = self._make_plugin()
        bad = plugin.dispatch("move_eef", {"side": "right", "frame": "torso", "x_m": 0.72, "y_m": -0.18, "z_m": 0.0})
        self.assertFalse(bad["ok"])
        self.assertEqual(bad["code"], "IK_UNREACHABLE")
        self.assertEqual(len(client.body_router.published), 0)
        self.assertIsNone(client.body_router.owner)

        orig_wrist = client.joints["right_wrist_roll_joint"]
        mj = plugin.dispatch("move_joints", {"side": "right", "shoulder_pitch_deg": -20.0, "elbow_pitch_deg": -60.0, "speed": "fast"})
        self.assertTrue(mj["ok"])
        st, _, _ = _acp_recorder.wait_for(mj["action_id"], timeout=6.0)
        self.assertEqual(st, "completed")
        self.assertAlmostEqual(math.degrees(client.joints["right_shoulder_pitch_joint"]), -20.0, places=2)
        self.assertAlmostEqual(math.degrees(client.joints["right_elbow_pitch_joint"]), -60.0, places=2)
        self.assertAlmostEqual(client.joints["right_wrist_roll_joint"], orig_wrist, places=5)

    def test_arm_estop_during_hold_stops_repetitions(self):
        plugin, client = self._make_plugin(hold_repetitions=3)
        cmds = client.body_router.published

        def follow(cmd):
            client.joints.update(cmd)
            if len(cmds) > 1 and cmd == cmds[-2]:
                client.fsm_state = 7

        client.on_body_cmd = follow
        res = plugin.dispatch("move_joints", {"shoulder_pitch_deg": -2.0})
        st, payload, _ = _acp_recorder.wait_for(res["action_id"])
        self.assertEqual(st, "error")
        self.assertEqual(payload["error"]["code"], "Q5_FSM_NOT_READY")
        self.assertNotEqual(cmds[-3], cmds[-2])
        self.assertIsNone(client.body_router.owner)

    def test_info_exposes_live_palm_and_camera_coordinates(self):
        plugin, _ = self._make_plugin()
        info = plugin.dispatch("info", {})
        self.assertTrue(info["ok"])
        self.assertIn("right", info["live_frames"]["palms"])
        self.assertIn("left", info["live_frames"]["palms"])
        self.assertIn("camera_in_torso", info["live_frames"])

    def test_cancel_stops_trajectory_and_releases_router_lease(self):
        plugin, client = self._make_plugin()
        res = plugin.dispatch(
            "move_eef",
            {"side": "left", "frame": "torso", "x_m": 0.36, "y_m": 0.20, "z_m": -0.05, "speed": "slow"},
        )
        self.assertTrue(res["ok"])
        time.sleep(0.12)
        cancel_reply = plugin.dispatch("cancel", {})
        self.assertTrue(cancel_reply["ok"])
        st, _, _ = _acp_recorder.wait_for(res["action_id"], timeout=3.0)
        self.assertEqual(st, "cancelled")
        self.assertIsNone(client.body_router.owner)


if __name__ == "__main__":
    unittest.main()
