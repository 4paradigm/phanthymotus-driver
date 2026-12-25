"""Offline unit and integration contract tests for RobotEra Q5 `loco_relative_move`."""

from __future__ import annotations

import ast
import importlib.util
import json
import math
from pathlib import Path
import re
import sys
import tempfile
import threading
import time
import unittest
import yaml

ROOT = Path(__file__).resolve().parents[1]
Q5_DIR = ROOT / "robotera" / "q5_bundle"
for p in (str(Q5_DIR), str(ROOT)):
    if p not in sys.path:
        sys.path.insert(0, p)

import base_drive as q5_base_drive  # noqa: E402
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
    def test_dockerfile_copies_exact_set_of_runtime_python_modules(self):
        # Mirrors Q5BasicSensorTests.test_dockerfile_copies_every_runtime_python_module
        dockerfile = (Q5_DIR / "Dockerfile").read_text(encoding="utf-8")
        copied_modules = set(
            re.findall(r"^COPY ([A-Za-z0-9_]+\.py) /work/", dockerfile, flags=re.MULTILINE)
        )
        runtime_modules = {
            path.name for path in Q5_DIR.glob("*.py") if not path.name.startswith("test_")
        }
        self.assertSetEqual(copied_modules, runtime_modules)

    def test_driver_yaml_config_yaml_and_schema_contracts(self):
        driver_yaml = yaml.safe_load((Q5_DIR / "driver.yaml").read_text(encoding="utf-8"))
        config_yaml = yaml.safe_load((Q5_DIR / "config.yaml").read_text(encoding="utf-8"))
        self.assertTrue(config_yaml["plugins"]["loco_relative_move"]["enabled"])
        cards = {c["name"]: c["type"] for c in driver_yaml["cards"]}
        self.assertEqual(cards.get("loco_relative_move"), "actuator")

        client = FakeQ5Client()
        plugin = q5_rel.Plugin({}, "q5", None, client)
        tool = plugin.get_tool()
        self.assertEqual(tool["name"], "loco_relative_move")
        self.assertEqual(tool["type"], "actuator")
        schema = tool["inputSchema"]
        self.assertEqual(schema["properties"]["action"]["enum"], ["move", "stop_move"])
        self.assertEqual(schema["x-action-params"]["move"]["params"], ["x", "y", "angle"])
        self.assertEqual(schema["x-action-params"]["stop_move"]["params"], [])
        self.assertEqual(schema["x-resource"], "base")
        self.assertEqual(schema["x-completion"], {"actions": ["move"], "timeout": 300})

        for verb in ("start", "info", "stop"):
            reply = plugin.dispatch(verb, {})
            self.assertIsInstance(reply, dict)

        ast.parse((Q5_DIR / "main.py").read_text(encoding="utf-8"))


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

    def test_5_percent_relative_tolerance_and_legacy_direction_compat(self):
        plan_right = qm.plan_relative_move({"x": 0.5, "y": 0.0, "angle": 90, "direction": "right"})
        self.assertAlmostEqual(plan_right["angle_deg"], -90.0)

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
        # 5% of 0.5 m is strictly 0.025 m (2.5 cm) — an 8 cm error (x=0.42 m) MUST keep driving!
        self.assertAlmostEqual(ctrl.position_tolerance, 0.025)
        (vx, wz), done = ctrl.step({**init, "x": 0.42, "odom_stamp": 0.5}, 0.5)
        self.assertFalse(done)
        self.assertGreaterEqual(vx, 0.05)
        self.assertEqual(wz, 0.0)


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
            base_card = q5_base_drive.Plugin({}, "q5", None, client)
            rel_card = q5_rel.Plugin({"diagnostics_dir": tmp}, "q5", None, client, notify=lambda *a: None)
            # Both cards share the exact same BaseCommandRouter instance on client!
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
            card = q5_rel.Plugin({"diagnostics_dir": tmp}, "q5", None, client, notify=on_notify)
            card.enable_http_response_gate(True)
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

            # Clear E-Stop and call stop_move to clear fault latch
            client.fsm_state = 4
            cleared = card.dispatch("stop_move", {})
            self.assertEqual(cleared["state"], "idle")
            self.assertFalse(card.faulted)


if __name__ == "__main__":
    unittest.main()
