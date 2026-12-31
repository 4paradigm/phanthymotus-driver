"""Offline unit and integration contract tests for RobotEra Q5 `loco_relative_move`."""

from __future__ import annotations

import ast
import importlib.util
import json
import math
from pathlib import Path
import sys
import tempfile
import threading
import time
import unittest
from unittest import mock
import yaml

ROOT = Path(__file__).resolve().parents[1]
Q5_DIR = ROOT / "robotera" / "q5_bundle"
for p in (str(Q5_DIR), str(ROOT)):
    if p not in sys.path:
        sys.path.insert(0, p)

import base_command as q5_base_command  # noqa: E402
import base_drive as q5_base_drive  # noqa: E402
from common.motion import relative as common_rel  # noqa: E402
import loco_relative_move as q5_rel  # noqa: E402
import q5_relative_math as qm  # noqa: E402


def yaw_to_quat(yaw: float, roll: float = 0.0, pitch: float = 0.0) -> tuple[float, float, float, float]:
    cy, sy = math.cos(yaw * 0.5), math.sin(yaw * 0.5)
    cp, sp = math.cos(pitch * 0.5), math.sin(pitch * 0.5)
    cr, sr = math.cos(roll * 0.5), math.sin(roll * 0.5)
    qw = cr * cp * cy + sr * sp * sy
    qx = sr * cp * cy - cr * sp * sy
    qy = cr * sp * cy + sr * cp * sy
    qz = cr * cp * sy - sr * sp * cy
    return qx, qy, qz, qw


class FakeQ5Client:
    def __init__(self, *, lifecycle: str = "active", fsm_state: int = 4, joint_fresh: bool = True):
        self.lifecycle = lifecycle
        self.fsm_state = fsm_state
        self.joint_fresh = joint_fresh

    def get_lifecycle_state(self) -> str:
        return self.lifecycle

    def sensor_snapshot(self, name: str) -> dict:
        if name == "robot_status":
            return {"available": True, "fresh": True, "state": self.fsm_state}
        return {}

    def snapshot(self) -> dict:
        return {"fresh": self.joint_fresh}


class SimulatedQ5Driver:
    """Simulates Q5 differential chassis kinematics + updates Q5OdomTracker live."""

    def __init__(self, tracker: qm.Q5OdomTracker, initial_yaw: float = 0.0):
        self.tracker = tracker
        self._lock = threading.Lock()
        self.x = 0.0
        self.y = 0.0
        self.yaw = initial_yaw
        self.vx = 0.0
        self.wz = 0.0
        self.lease_deadline = 0.0
        self.started = True
        self.start_ok = True
        self.move_ok = True
        self.stop_ok = True
        self.commands: list[tuple[str, float, float]] = []
        self._running = True
        self._last_t = time.monotonic()
        self._push_sample()
        self._thread = threading.Thread(target=self._sim_loop, daemon=True, name="q5_sim_plant")
        self._thread.start()

    def _push_sample(self) -> None:
        qx, qy, qz, qw = yaw_to_quat(self.yaw)
        self.tracker.update_raw(self.x, self.y, qx, qy, qz, qw, self.vx, 0.0, self.wz)

    def _sim_loop(self) -> None:
        while self._running:
            time.sleep(0.015)
            with self._lock:
                now = time.monotonic()
                dt = max(0.0, min(0.1, now - self._last_t))
                self._last_t = now
                if self.lease_deadline > 0.0 and now >= self.lease_deadline:
                    self.vx = 0.0
                    self.wz = 0.0
                    self.lease_deadline = 0.0
                mid_yaw = self.yaw + 0.5 * self.wz * dt
                self.yaw += self.wz * dt
                self.x += self.vx * math.cos(mid_yaw) * dt
                self.y += self.vx * math.sin(mid_yaw) * dt
                self._push_sample()

    def close(self) -> None:
        self._running = False
        self._thread.join(timeout=1.0)

    def start(self) -> bool:
        return self.start_ok

    def move(self, linear_x: float, angular_z: float, duration_s: float) -> bool:
        with self._lock:
            self.commands.append(("move", linear_x, angular_z))
            if not self.move_ok:
                return False
            self.vx = float(linear_x)
            self.wz = float(angular_z)
            self.lease_deadline = (
                0.0 if duration_s == -1.0 else time.monotonic() + float(duration_s)
            )
            return True

    def stop(self) -> bool:
        with self._lock:
            self.commands.append(("stop", 0.0, 0.0))
            if not self.stop_ok:
                return False
            self.vx = 0.0
            self.wz = 0.0
            self.lease_deadline = 0.0
            return True

    def get_status(self) -> dict:
        return {"subproc_alive": True, "subproc_pid": 12345, "publisher_ready": self.start_ok}


class TestQ5PackagingAndDockerfileParity(unittest.TestCase):
    def test_driver_yaml_config_yaml_and_schema_contracts(self):
        driver_yaml = yaml.safe_load((Q5_DIR / "driver.yaml").read_text(encoding="utf-8"))
        config_yaml = yaml.safe_load((Q5_DIR / "config.yaml").read_text(encoding="utf-8"))
        rel_cfg = config_yaml["plugins"]["loco_relative_move"]
        self.assertTrue(rel_cfg["enabled"])
        self.assertNotIn("publish_rate_hz", rel_cfg)
        self.assertNotIn("stop_repetitions", rel_cfg)
        self.assertNotIn("frame_id", rel_cfg)
        self.assertIsInstance(rel_cfg.get("safety"), dict)
        self.assertIn("position_jump_slack_m", rel_cfg["safety"])
        self.assertLessEqual(rel_cfg["safety"]["speed_margin_m_s"], 0.1)
        self.assertLessEqual(rel_cfg["safety"]["yaw_margin_rad_s"], 0.2)
        self.assertLessEqual(rel_cfg["safety"]["angle_jump_slack_deg"], 10.0)
        cards = {c["name"]: c["type"] for c in driver_yaml["cards"]}
        self.assertEqual(cards.get("loco_relative_move"), "actuator")

        client = FakeQ5Client()
        plugin = q5_rel.Plugin({}, "q5", None, client)
        tool = plugin.get_tool()
        self.assertEqual(tool["name"], "loco_relative_move")
        self.assertEqual(tool["type"], "actuator")
        schema = tool["inputSchema"]
        self.assertEqual(schema["properties"]["action"]["enum"], ["move", "stop_move", "info"])
        self.assertEqual(schema["x-action-params"]["move"]["params"], ["x", "y", "angle"])
        self.assertEqual(schema["x-action-params"]["stop_move"]["params"], [])
        self.assertEqual(schema["x-action-params"]["info"]["params"], [])
        self.assertEqual(schema["x-resource"], "base")
        self.assertEqual(schema["x-completion"], {"actions": ["move"], "timeout": 300})

        for verb in ("start", "info", "stop"):
            reply = plugin.dispatch(verb, {})
            self.assertIsInstance(reply, dict)
        self.assertIn("safety", plugin.dispatch("info", {})["settings"])

        ast.parse((Q5_DIR / "main.py").read_text(encoding="utf-8"))

    def test_shared_router_keeps_owner_settings_on_mismatch(self):
        router = q5_base_command.create_base_router(
            None, publish_rate=10.0, stop_repetitions=3, frame_id=""
        )
        card = q5_rel.Plugin(
            {"publish_rate_hz": 20.0, "stop_repetitions": 5, "frame_id": "base_link"},
            "q5", None, FakeQ5Client(), router=router,
        )
        self.addCleanup(card.stop)
        self.assertIs(card._router, router)
        self.assertEqual(router.publish_rate, 10.0)
        self.assertEqual(router.stop_repetitions, 3)
        self.assertEqual(router.frame_id, "")

    def test_cards_do_not_import_each_other_and_bundle_injects_router(self):
        for name in ("base_drive.py", "loco_relative_move.py"):
            source = (Q5_DIR / name).read_text(encoding="utf-8")
            self.assertNotIn("from base_drive", source)
            self.assertNotIn("_q5_base_command_router", source)
        import main as q5_main

        self.assertEqual(set(q5_main.BASE_CARDS), {"base_drive", "loco_relative_move", "loco_servo"})

    def test_command_scheduler_honors_publish_rate_on_move_renewals(self):
        sched = q5_base_command._CommandScheduler(publish_rate=10.0, stop_repetitions=3)
        sched.accept({"kind": "move", "linear_x": 0.2, "angular_z": 0.0, "duration_s": 0.35}, 0.0)
        self.assertEqual(sched.next_output(0.0), (0.2, 0.0))
        # A 20 Hz renewal arriving at t=0.05 must NOT bypass the 0.1 s cadence
        sched.accept({"kind": "move", "linear_x": 0.22, "angular_z": 0.0, "duration_s": 0.35}, 0.05)
        self.assertIsNone(sched.next_output(0.05))
        self.assertEqual(sched.next_output(0.10), (0.22, 0.0))
        # Stop command must emit immediately
        sched.accept({"kind": "stop"}, 0.12)
        self.assertEqual(sched.next_output(0.12), (0.0, 0.0))


class TestQ5OdomTrackerAndMath(unittest.TestCase):
    def test_odom_tracker_unwraps_yaw_applies_calibration_and_resets_on_gap(self):
        now = [10.0]
        tracker = qm.Q5OdomTracker(
            clock=lambda: now[0], timeout=0.5, distance_scale=0.90, yaw_scale=1.0
        )
        qx, qy, qz, qw = yaw_to_quat(3.10)
        tracker.update_raw(10.0, 20.0, qx, qy, qz, qw, 0.0, 0.0, 0.3)
        p0 = tracker.snapshot()
        self.assertEqual((p0["x"], p0["y"]), (0.0, 0.0))

        # Cross +pi -> -pi boundary and advance 1.0 m along raw heading 3.10 rad
        now[0] += 0.1
        dx, dy = math.cos(3.10) * 1.0, math.sin(3.10) * 1.0
        qx2, qy2, qz2, qw2 = yaw_to_quat(-3.10)
        tracker.update_raw(10.0 + dx, 20.0 + dy, qx2, qy2, qz2, qw2, 0.2, 0.0, 0.3)
        p1 = tracker.snapshot()
        self.assertGreater(p1["yaw"], math.pi)
        self.assertAlmostEqual(math.hypot(p1["x"], p1["y"]), 0.90, places=3)

        safety = qm.MotionSafety(0.25, math.radians(25.0))
        safety.check(p1, now[0])

        # Stale gap > 0.5 s rebaselines and bumps odom_generation -> trips odom_reset
        now[0] += 1.0
        tracker.update_raw(10.0 + dx, 20.0 + dy, qx2, qy2, qz2, qw2, 0.0, 0.0, 0.0)
        p2 = tracker.snapshot()
        self.assertEqual(p2["odom_generation"], 1)
        with self.assertRaises(qm.SafetyViolation) as err:
            safety.check(p2, now[0])
        self.assertEqual(err.exception.reason, "odom_reset")

    def test_5_percent_relative_tolerance_and_min_distance_floor(self):
        for too_short in (0.05, 0.19):
            with self.assertRaises(ValueError):
                qm.plan_relative_move({"x": too_short, "y": 0.0})

        short_plan = qm.plan_relative_move({"x": 0.20, "y": 0.0})
        init = {
            "x": 0.0,
            "y": 0.0,
            "yaw": 0.0,
            "odom_yaw": 0.0,
            "raw_yaw": 0.0,
            "roll": 0.0,
            "pitch": 0.0,
            "vx": 0.0,
            "vy": 0.0,
            "speed": 0.0,
            "yaw_rate": 0.0,
            "angular_speed": 0.0,
            "odom_stamp": 0.0,
            "odom_generation": 0,
        }
        short_ctrl = qm.Q5RelativeController(init, short_plan, 0.0)
        self.assertAlmostEqual(short_ctrl.position_tolerance, 0.010)

        ctrl = qm.Q5RelativeController(init, qm.plan_relative_move({"x": 0.5, "y": 0.0}), 0.0)
        # 5% of 0.5 m is strictly 0.025 m (2.5 cm) — an 8 cm error (x=0.42 m) MUST keep driving!
        self.assertAlmostEqual(ctrl.position_tolerance, 0.025)
        (vx, wz), done = ctrl.step({**init, "x": 0.42, "odom_stamp": 0.5}, 0.5)
        self.assertFalse(done)
        self.assertGreaterEqual(vx, 0.05)
        self.assertEqual(wz, 0.0)

    def test_motion_safety_latches_tilt_jumps_and_overspeed(self):
        def make_pose(stamp: float, **overrides) -> dict:
            base = {
                "x": 0.0,
                "y": 0.0,
                "yaw": 0.0,
                "odom_yaw": 0.0,
                "raw_yaw": 0.0,
                "roll": 0.0,
                "pitch": 0.0,
                "vx": 0.0,
                "vy": 0.0,
                "speed": 0.0,
                "yaw_rate": 0.0,
                "angular_speed": 0.0,
                "odom_stamp": stamp,
                "odom_generation": 0,
            }
            base.update(overrides)
            return base

        # Both Q5 and G1 share the exact same SafetyViolation / MotionSafety implementation.
        from unitree.g1 import relative_feedback as g1_rf

        self.assertIs(qm.MotionSafety, common_rel.MotionSafety)
        self.assertIs(qm.SafetyViolation, common_rel.SafetyViolation)
        self.assertIs(g1_rf.MotionSafety, common_rel.MotionSafety)
        self.assertIs(g1_rf.SafetyViolation, common_rel.SafetyViolation)
        s_tilt = qm.MotionSafety(0.25, math.radians(25.0))
        s_tilt.check(make_pose(0.0, roll=math.radians(27.0)), 0.0)
        s_tilt.check(make_pose(0.10, roll=math.radians(27.0)), 0.10)
        with self.assertRaises(qm.SafetyViolation) as err:
            s_tilt.check(make_pose(0.16, roll=math.radians(27.0)), 0.16)
        self.assertEqual(err.exception.reason, "tilt")

        # Instantaneous severe tilt (>= tilt_stop_deg=35)
        s_severe = qm.MotionSafety(0.25, math.radians(25.0))
        with self.assertRaises(qm.SafetyViolation) as err:
            s_severe.check(make_pose(0.0, pitch=math.radians(36.0)), 0.0)
        self.assertEqual(err.exception.reason, "tilt")

        # Position jump beyond speed_limit * dt + position_jump_slack_m
        s_pos = qm.MotionSafety(0.25, math.radians(25.0))
        s_pos.check(make_pose(0.0, x=0.0), 0.0)
        with self.assertRaises(qm.SafetyViolation) as err:
            s_pos.check(make_pose(0.05, x=0.25), 0.05)
        self.assertEqual(err.exception.reason, "position_jump")

        # Yaw jump beyond angular_limit * dt + angle_jump_slack_deg emits odom_heading_jump details
        s_yaw = qm.MotionSafety(0.25, math.radians(25.0))
        s_yaw.check(make_pose(0.0, yaw=0.0, raw_yaw=0.0), 0.0)
        with self.assertRaises(qm.SafetyViolation) as err:
            s_yaw.check(make_pose(0.05, yaw=math.radians(25.0), raw_yaw=math.radians(25.0)), 0.05)
        self.assertEqual(err.exception.reason, "attitude_jump")
        self.assertIn("odom_heading_jump", err.exception.details)
        jump_info = err.exception.details["odom_heading_jump"]
        self.assertEqual(jump_info["time_basis"], "local_callback_receive")
        self.assertGreater(jump_info["actual_change_deg"], jump_info["allowed_change_deg"])

        # Roll/pitch jump beyond angular_limit * dt + angle_jump_slack_deg
        s_rp = qm.MotionSafety(0.25, math.radians(25.0))
        s_rp.check(make_pose(0.0, roll=0.0), 0.0)
        with self.assertRaises(qm.SafetyViolation) as err:
            s_rp.check(make_pose(0.05, roll=math.radians(18.0)), 0.05)
        self.assertEqual(err.exception.reason, "attitude_jump")

        # Linear overspeed sustained hold
        s_lin = qm.MotionSafety(0.25, math.radians(25.0))
        s_lin.check(make_pose(0.0, speed=0.80), 0.0)
        s_lin.check(make_pose(0.10, speed=0.80), 0.10)
        with self.assertRaises(qm.SafetyViolation) as err:
            s_lin.check(make_pose(0.21, speed=0.80), 0.21)
        self.assertEqual(err.exception.reason, "linear_overspeed")

        # Angular overspeed sustained hold
        s_ang = qm.MotionSafety(0.25, math.radians(25.0))
        s_ang.check(make_pose(0.0, angular_speed=1.5), 0.0)
        s_ang.check(make_pose(0.10, angular_speed=1.5), 0.10)
        with self.assertRaises(qm.SafetyViolation) as err:
            s_ang.check(make_pose(0.21, angular_speed=1.5), 0.21)
        self.assertEqual(err.exception.reason, "angular_overspeed")

    def test_controller_latches_position_residual_after_max_corrections(self):
        init = {
            "x": 0.0,
            "y": 0.0,
            "yaw": 0.0,
            "odom_yaw": 0.0,
            "raw_yaw": 0.0,
            "roll": 0.0,
            "pitch": 0.0,
            "vx": 0.0,
            "vy": 0.0,
            "speed": 0.0,
            "yaw_rate": 0.0,
            "angular_speed": 0.0,
            "odom_stamp": 0.0,
            "odom_generation": 0,
        }
        ctrl = qm.Q5RelativeController(init, qm.plan_relative_move({"x": 0.5, "y": 0.0}), 0.0)
        ctrl.phase = "rotate"
        ctrl.corrections = qm.Q5RelativeController.MAX_CORRECTIONS
        drifted = {**init, "x": 0.40, "odom_stamp": 0.0}
        ctrl.step(drifted, 0.0)
        with self.assertRaises(qm.SafetyViolation) as err:
            ctrl.step({**drifted, "odom_stamp": 0.6}, 0.6)
        self.assertEqual(err.exception.reason, "position_residual")


class TestQ5EndToEndClosedLoopAndBaseArbitration(unittest.TestCase):
    def test_closed_loop_diagonal_and_turn_lands_within_5_percent(self):
        with tempfile.TemporaryDirectory() as tmp:
            done_evt = threading.Event()
            outcomes = []

            def on_notify(action_id, status, summary, tool):
                outcomes.append((action_id, status, summary, tool))
                done_evt.set()

            client = FakeQ5Client()
            card = q5_rel.Plugin(
                {"diagnostics_dir": tmp, "speed_m_s": 0.35, "yaw_speed_deg_s": 40.0},
                "q5",
                None,
                client,
                notify=on_notify,
            )
            sim = SimulatedQ5Driver(card.tracker)
            card._router.driver = sim
            card._driver = sim
            self.addCleanup(sim.close)
            self.addCleanup(card.stop)

            res = card.dispatch("move", {"x": 0.4, "y": 0.3, "angle": -90})
            self.assertEqual(res["state"], "moving", msg=res)
            self.assertTrue(done_evt.wait(15.0), "Q5 closed-loop move timed out")
            action_id, status, summary, tool = outcomes[0]
            self.assertEqual(action_id, res["action_id"])
            self.assertEqual(tool, "loco_relative_move")
            self.assertEqual(status, "completed", msg=summary)
            self.assertTrue(summary["stop_confirmed_by_feedback"])
            # 0.5 m diagonal -> 5% limit is 0.025 m
            self.assertLessEqual(summary["position_error_ratio"], 0.05)
            self.assertLessEqual(summary["position_error_m"], 0.025)
            self.assertLessEqual(abs(summary["angle_error_deg"]), 5.0)
            self.assertTrue(Path(summary["diagnostics_file"]).is_file())

    def test_shared_router_arbitrates_between_base_drive_and_loco_relative_move(self):
        with tempfile.TemporaryDirectory() as tmp:
            client = FakeQ5Client()
            router = q5_base_command.create_base_router(None)
            base_card = q5_base_drive.Plugin({}, "q5", None, client, router=router)
            rel_card = q5_rel.Plugin(
                {"diagnostics_dir": tmp}, "q5", None, client, notify=lambda *a: None, router=router
            )
            # Both cards share the router the bundle passed in at construction.
            self.assertIs(base_card._router, rel_card._router)

            sim = SimulatedQ5Driver(rel_card.tracker)
            base_card._router.driver = sim
            base_card._driver = sim
            rel_card._driver = sim
            self.addCleanup(sim.close)
            self.addCleanup(rel_card.stop)
            self.addCleanup(base_card.stop)

            # Start a long relative move (2.0 m)
            started = rel_card.dispatch("move", {"x": 2.0, "y": 0.0, "angle": 0})
            self.assertEqual(started["state"], "moving")

            # base_drive refuses conflicting motion while loco_relative_move owns the base
            conflict = base_card.dispatch("forward", {"speed_mps": 0.2, "duration_s": 1.0})
            self.assertFalse(conflict["ok"])
            self.assertEqual(conflict["code"], "BASE_BUSY")

            # Calling cancel on base_drive cancels and stops loco_relative_move!
            cancelled = base_card.dispatch("cancel", {})
            self.assertTrue(cancelled["ok"])
            self.assertEqual(cancelled["cancelled_peer"], "loco_relative_move")
            self.assertFalse(rel_card.busy)
            self.assertIsNone(base_card._router.active_owner())

    def test_aborts_immediately_on_q5_estop_and_gates_http_response_before_acp(self):
        with tempfile.TemporaryDirectory() as tmp:
            events: list[str] = []
            notified = threading.Event()

            def on_notify(action_id, status, summary, tool):
                events.append(f"acp:{status}:{summary.get('safety_reason')}")
                notified.set()

            client = FakeQ5Client(fsm_state=4)
            card = q5_rel.Plugin(
                {"diagnostics_dir": tmp},
                "q5",
                None,
                client,
                notify=on_notify,
                gate_http_responses=True,
            )
            sim = SimulatedQ5Driver(card.tracker)
            card._router.driver = sim
            card._driver = sim
            self.addCleanup(sim.close)
            self.addCleanup(card.stop)

            res = card.dispatch("move", {"x": 1.5, "y": 0.0, "angle": 0})
            action_id = res["action_id"]
            # Trip Q5 E-Stop (state 7) mid-move!
            client.fsm_state = 7
            time.sleep(0.2)
            # ACP callback must wait until HTTP response_sent fires
            self.assertEqual(events, [])
            events.append("http_flushed")
            card.response_sent(action_id)
            self.assertTrue(notified.wait(3.0))
            self.assertEqual(events, ["http_flushed", "acp:error:q5_fsm_not_ready"])
            self.assertTrue(card.faulted)
            # While faulted with stop already confirmed, move must report the safety fault reason.
            blocked = card.dispatch("move", {"x": 0.3, "y": 0.0, "angle": 0})
            self.assertIn("safety fault", blocked["error"].lower())
            self.assertIn("q5_fsm_not_ready", blocked["error"])
            self.assertNotIn("Previous stop was not confirmed", blocked["error"])

            # Clear E-Stop and call stop_move to clear fault latch
            client.fsm_state = 4
            cleared = card.dispatch("stop_move", {})
            self.assertEqual(cleared["state"], "idle")
            self.assertFalse(card.faulted)

    def test_rejects_out_of_range_timing_config_at_boot(self):
        for bad in (
            {"stop_lead_s": 1.5},
            {"stop_lead_s": -0.1},
            {"max_motion_s": 0},
            {"stop_confirm_timeout_s": 0},
            {"handoff_timeout_s": float("nan")},
        ):
            with self.subTest(cfg=bad), self.assertRaises(ValueError):
                q5_rel.Plugin(bad, "q5", None, FakeQ5Client())

    def test_worker_setup_failure_still_finishes_job_and_releases_lease(self):
        with tempfile.TemporaryDirectory() as tmp:
            done = threading.Event()
            outcomes = []

            def on_notify(action_id, status, summary, tool):
                outcomes.append((status, summary))
                done.set()

            class Boom:
                def __init__(self, *args, **kwargs):
                    raise ValueError("controller setup failed")

            client = FakeQ5Client()
            card = q5_rel.Plugin({"diagnostics_dir": tmp}, "q5", None, client, notify=on_notify)
            sim = SimulatedQ5Driver(card.tracker)
            card._router.driver = sim
            card._driver = sim
            self.addCleanup(sim.close)
            self.addCleanup(card.stop)

            with mock.patch.object(q5_rel, "Q5RelativeController", Boom):
                res = card.dispatch("move", {"x": 0.5, "y": 0.0, "angle": 0})
                self.assertEqual(res["state"], "moving", msg=res)
                self.assertTrue(done.wait(5.0), "worker never finished after setup failure")
            status, summary = outcomes[0]
            self.assertEqual(status, "error", msg=summary)
            self.assertIsNone(card.active)
            self.assertIsNone(card._router.active_owner())
            again = card.dispatch("move", {"x": 0.5, "y": 0.0, "angle": 0})
            self.assertNotIn("already running", str(again.get("error")))
            card.dispatch("stop_move", {})

    def test_stop_move_during_safety_fault_reports_confirmed_stop_as_idle(self):
        with tempfile.TemporaryDirectory() as tmp:
            client = FakeQ5Client(fsm_state=4)
            card = q5_rel.Plugin(
                {"diagnostics_dir": tmp}, "q5", None, client, notify=lambda *a: None
            )
            sim = SimulatedQ5Driver(card.tracker)
            card._router.driver = sim
            card._driver = sim
            self.addCleanup(sim.close)
            self.addCleanup(card.stop)

            res = card.dispatch("move", {"x": 1.5, "y": 0.0, "angle": 0})
            self.assertEqual(res["state"], "moving", msg=res)
            job = card.active
            time.sleep(0.3)
            client.fsm_state = 7  # E-stop mid-move: the worker latches q5_fsm_not_ready
            deadline = time.monotonic() + 3.0
            while time.monotonic() < deadline and not any(
                r["event"] == "exception" for r in list(job["trace"].all_records)
            ):
                time.sleep(0.01)
            # The worker is still confirming zero speed, so stop_move races the latch.
            self.assertIs(card.active, job)
            reply = card.dispatch("stop_move", {})
            self.assertEqual(reply["state"], "idle", msg=reply)
            self.assertTrue(reply["stop_confirmed_by_feedback"])
            self.assertEqual(reply.get("fault_reason"), "q5_fsm_not_ready")
            self.assertIsNone(reply["error"])
            self.assertFalse(card.faulted)
            self.assertIsNone(card._router.active_owner())

    def test_shortest_legal_move_0_20_m_completes_within_5_percent(self):
        with tempfile.TemporaryDirectory() as tmp:
            done_evt = threading.Event()
            outcomes = []

            def on_notify(action_id, status, summary, tool):
                outcomes.append((action_id, status, summary, tool))
                done_evt.set()

            client = FakeQ5Client()
            card = q5_rel.Plugin({"diagnostics_dir": tmp}, "q5", None, client, notify=on_notify)
            sim = SimulatedQ5Driver(card.tracker)
            card._router.driver = sim
            card._driver = sim
            self.addCleanup(sim.close)
            self.addCleanup(card.stop)

            res = card.dispatch("move", {"x": 0.20, "y": 0.0, "angle": 0})
            self.assertEqual(res["state"], "moving", msg=res)
            self.assertTrue(done_evt.wait(10.0), "0.20 m short move timed out")
            _, status, summary, _ = outcomes[0]
            self.assertEqual(status, "completed", msg=summary)
            self.assertLessEqual(summary["position_error_m"], 0.010)
            self.assertLessEqual(summary["position_error_ratio"], 0.05)

    def test_stop_move_cancels_active_base_drive_and_releases_lease(self):
        with tempfile.TemporaryDirectory() as tmp:
            client = FakeQ5Client()
            router = q5_base_command.create_base_router(None)
            base_card = q5_base_drive.Plugin({}, "q5", None, client, router=router)
            rel_card = q5_rel.Plugin(
                {"diagnostics_dir": tmp}, "q5", None, client, notify=lambda *a: None, router=router
            )
            sim = SimulatedQ5Driver(rel_card.tracker)
            base_card._router.driver = sim
            base_card._driver = sim
            rel_card._driver = sim
            self.addCleanup(sim.close)
            self.addCleanup(rel_card.stop)
            self.addCleanup(base_card.stop)

            started = base_card.dispatch("forward", {"speed_mps": 0.2, "duration_s": -1})
            self.assertTrue(started["ok"], msg=started)
            self.assertEqual(base_card._router.active_owner(), "base_drive")

            stopped = rel_card.dispatch("stop_move", {})
            self.assertEqual(stopped["state"], "idle", msg=stopped)
            self.assertEqual(stopped["cancelled_peer"], "base_drive")
            self.assertIsNone(base_card._active_action)
            self.assertIsNone(base_card._router.active_owner())
            self.assertEqual(base_card.dispatch("info", {})["state"], "idle")

    def test_move_while_base_drive_owns_lease_does_not_steal_or_release(self):
        with tempfile.TemporaryDirectory() as tmp:
            client = FakeQ5Client()
            router = q5_base_command.create_base_router(None)
            base_card = q5_base_drive.Plugin({}, "q5", None, client, router=router)
            rel_card = q5_rel.Plugin(
                {"diagnostics_dir": tmp}, "q5", None, client, notify=lambda *a: None, router=router
            )
            sim = SimulatedQ5Driver(rel_card.tracker)
            base_card._router.driver = sim
            base_card._driver = sim
            rel_card._driver = sim
            self.addCleanup(sim.close)
            self.addCleanup(rel_card.stop)
            self.addCleanup(base_card.stop)

            started = base_card.dispatch("forward", {"speed_mps": 0.2, "duration_s": -1})
            self.assertTrue(started["ok"], msg=started)
            active_id = base_card._active_action["action_id"]

            rejected = rel_card.dispatch("move", {"x": 0.5, "y": 0.0, "angle": 0})
            self.assertIn("error", rejected)
            self.assertEqual(rejected.get("active_owner"), "base_drive")
            self.assertEqual(base_card._router.active_owner(), "base_drive")
            self.assertIsNotNone(base_card._active_action)
            self.assertEqual(base_card._active_action["action_id"], active_id)

    def test_save_diagnostics_sanitizes_nan_and_never_wedges_worker(self):
        with tempfile.TemporaryDirectory() as tmp:
            client = FakeQ5Client()
            card = q5_rel.Plugin({"diagnostics_dir": tmp}, "q5", None, client, notify=lambda *a: None)
            summary = card._save_diagnostics(
                "nan_direct",
                "error",
                {"error": "boom", "position_error_m": float("nan"), "motion_trace": {"v": float("inf")}},
            )
            self.assertIn("diagnostics_file", summary)
            saved = json.loads(Path(summary["diagnostics_file"]).read_text(encoding="utf-8"))
            self.assertIsNone(saved["result"]["position_error_m"])
            self.assertIsNone(saved["result"]["motion_trace"]["v"])

            # Verify _run's finally completes, releases lease, and notifies ACP even if NaN appears
            done_evt = threading.Event()
            outcomes = []
            card._notify = lambda aid, st, sm, tool: (outcomes.append((aid, st, sm, tool)), done_evt.set())
            sim = SimulatedQ5Driver(card.tracker)
            card._router.driver = sim
            card._driver = sim
            self.addCleanup(sim.close)
            self.addCleanup(card.stop)

            orig_save = card._save_diagnostics
            card._save_diagnostics = lambda aid, st, res: orig_save(aid, st, {**res, "bad": float("nan")})
            res = card.dispatch("move", {"x": 0.25, "y": 0.0, "angle": 0})
            self.assertEqual(res["state"], "moving")
            self.assertTrue(done_evt.wait(10.0))
            self.assertIsNone(card.active)
            self.assertIsNone(card._router.active_owner())
            self.assertIn("diagnostics_file", outcomes[0][2])

    def test_confirm_stop_failure_latches_fault_and_holds_router_lease(self):
        with tempfile.TemporaryDirectory() as tmp:
            done_evt = threading.Event()
            outcomes = []

            def on_notify(action_id, status, summary, tool):
                outcomes.append((action_id, status, summary, tool))
                done_evt.set()

            client = FakeQ5Client()
            card = q5_rel.Plugin(
                {"diagnostics_dir": tmp, "stop_confirm_timeout_s": 0.4, "settle_s": 0.15},
                "q5",
                None,
                client,
                notify=on_notify,
            )
            sim = SimulatedQ5Driver(card.tracker)
            card._router.driver = sim
            card._driver = sim
            self.addCleanup(sim.close)

            # Force _send_zero to fail so stop cannot be confirmed
            sim.stop_ok = False
            stopped = card.dispatch("stop_move", {})
            self.assertEqual(stopped["state"], "stop_failed")
            self.assertFalse(stopped["stop_confirmed_by_feedback"])
            self.assertTrue(card.faulted)

            # Clear stop failure and recover
            sim.stop_ok = True
            recovered = card.dispatch("stop_move", {})
            self.assertEqual(recovered["state"], "idle")
            self.assertFalse(card.faulted)
            self.assertIsNone(card._router.active_owner())

            # Fail stop during an active move -> status error, faulted=True, lease held
            res = card.dispatch("move", {"x": 1.0, "y": 0.0, "angle": 0})
            self.assertEqual(res["state"], "moving")
            sim.stop_ok = False
            cancel_res = card.dispatch("stop_move", {})
            self.assertEqual(cancel_res["state"], "stop_failed")
            self.assertTrue(done_evt.wait(3.0))
            self.assertEqual(outcomes[0][1], "error")
            self.assertTrue(card.faulted)
            self.assertEqual(card._router.active_owner(), "loco_relative_move")

            sim.stop_ok = True
            card.stop()

    def test_plan_coerces_numeric_strings_uniformly(self):
        parsed = qm.plan_relative_move({"x": "0.5", "y": "-0.25", "angle": "90"})
        self.assertAlmostEqual(parsed["x"], 0.5)
        self.assertAlmostEqual(parsed["y"], -0.25)
        self.assertAlmostEqual(parsed["angle_deg"], 90.0)
        for bad in ({"x": True}, {"y": "abc"}, {"angle": "nan"}):
            with self.assertRaises(ValueError):
                qm.plan_relative_move(bad)

    def test_start_reports_ros_unavailable_and_stop_start_reopens(self):
        with tempfile.TemporaryDirectory() as tmp:
            done_evt = threading.Event()
            client = FakeQ5Client()
            card = q5_rel.Plugin(
                {"diagnostics_dir": tmp},
                "q5",
                None,
                client,
                notify=lambda *a: done_evt.set(),
            )
            sim = SimulatedQ5Driver(card.tracker)
            card._router.driver = sim
            card._driver = sim
            self.addCleanup(sim.close)
            self.addCleanup(card.stop)

            sim.start_ok = False
            failed = card.dispatch("start", {})
            self.assertEqual(failed["state"], "error")
            self.assertEqual(failed["safety_reason"], "ros_unavailable")

            sim.start_ok = True
            self.assertEqual(card.stop()["state"], "idle")
            self.assertTrue(card.closed)
            reopened = card.dispatch("start", {})
            self.assertEqual(reopened["state"], "ready")
            self.assertFalse(card.closed)

            res = card.dispatch("move", {"x": 0.25, "y": 0.0, "angle": 0})
            self.assertEqual(res["state"], "moving", msg=res)
            self.assertTrue(done_evt.wait(10.0))

    def test_stop_move_is_not_blocked_behind_slow_driver_move(self):
        with tempfile.TemporaryDirectory() as tmp:
            move_entered = threading.Event()
            release_move = threading.Event()
            stop_called = threading.Event()

            class SlowMoveDriver(SimulatedQ5Driver):
                def move(self, linear_x: float, angular_z: float, duration_s: float) -> bool:
                    move_entered.set()
                    release_move.wait(1.5)
                    return super().move(linear_x, angular_z, duration_s)

                def stop(self) -> bool:
                    stop_called.set()
                    return super().stop()

            client = FakeQ5Client()
            card = q5_rel.Plugin(
                {"diagnostics_dir": tmp, "handoff_timeout_s": 0.5, "settle_s": 0.1},
                "q5",
                None,
                client,
                notify=lambda *a: None,
            )
            sim = SlowMoveDriver(card.tracker)
            card._router.driver = sim
            card._driver = sim
            self.addCleanup(sim.close)
            self.addCleanup(release_move.set)

            res = card.dispatch("move", {"x": 0.5, "y": 0.0, "angle": 0})
            self.assertEqual(res["state"], "moving")
            self.assertTrue(move_entered.wait(1.0))

            t0 = time.monotonic()
            # Trigger stop while worker thread is still blocked inside driver.move().
            stop_thread = threading.Thread(target=lambda: card.dispatch("stop_move", {}))
            stop_thread.start()
            self.assertTrue(stop_called.wait(0.3), "stop_move blocked behind slow driver.move()")
            elapsed = time.monotonic() - t0
            self.assertLess(elapsed, 0.3)
            release_move.set()
            stop_thread.join(timeout=3.0)
            card.stop()

    def test_q5_bundle_delegates_action_response_sent_to_driver_bundle(self):
        import main as q5_main

        called = []

        class StubPlugin:
            def response_sent(self, action_id: str) -> None:
                called.append(action_id)

        bundle = q5_main.Q5Bundle.__new__(q5_main.Q5Bundle)
        bundle._plugins = [StubPlugin()]
        bundle.action_response_sent("act_123")
        self.assertEqual(called, ["act_123"])


if __name__ == "__main__":
    unittest.main()
