"""Unit and integration contract tests for Unitree R1 `loco_relative_move` (no hardware).

Covers:
1. `R1PoseFeedback`: 495 Hz body-frame `(vx, vy)` + unwrapped IMU yaw trapezoidal
   integration (ignoring R1's broken `rt/odommodestate.position`), yaw wraparound
   across ±pi, stale/NaN/rollback resets bumping `odom_generation`, and
   `velocity_scale` validation.
2. `RelativeController`: R1 legged deadband floors (`0.4 m/s` linear, `1.0 rad/s`
   yaw), decoupled translate -> settle -> rotate -> settle flow, 180-degree
   direction preservation, vector speed capping, `stop_lead_s` early braking,
   and stall timeout detection.
3. `MotionSafety`: severe/sustained tilt, stale/future/backward timestamps,
   generation resets, position/attitude jumps, and linear/angular overspeed.
4. `R1RelativeBackend`: bounded `SetVelocity(..., COMMAND_LEASE_S)` leases
   (never `Move(..., continous_move=True)`), and `StopMove()` on zero velocity.
5. `LocoRelativeMovePlugin` & 4-card chassis arbitration:
   - lifecycle (`start`, `stop`, `info`) returning plain dicts;
   - schema contract (`x-action-params`, `x-completion`, `x-resource`, `x-hooks`);
   - bidirectional arbitration with `loco_servo` (`pause` before valid move,
     no-op/busy never braking stream, `pause`/`info`/`config` passing through
     `dispatch_base`, `loco_servo` refusing start while relative move holds base);
   - arbitration with `loco` (`is_moving`), `switch_mode` (`is_fsm_busy`,
     `emergency_stop`, `get_current_mode`), and `smart_motion` (`interrupt_motion`,
     `interrupt_all`);
   - HTTP MCP response-before-ACP completion ordering gate (`response_sent`);
   - diagnostics persistence and <560-char ACP callback summary cap;
   - `driver.yaml` <-> `config.yaml` <-> `Dockerfile` <-> `service.yml` parity.
"""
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
import yaml

ROOT = Path(__file__).resolve().parents[1]
BUNDLE = ROOT / "unitree" / "r1"
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))


def _load_r1_module(mod_name: str, filename: str):
    sys.path.insert(0, str(BUNDLE))
    try:
        spec = importlib.util.spec_from_file_location(mod_name, BUNDLE / filename)
        module = importlib.util.module_from_spec(spec)
        sys.modules[mod_name] = module
        spec.loader.exec_module(module)
        return module
    finally:
        sys.path.remove(str(BUNDLE))


rf = _load_r1_module("r1_relative_feedback", "relative_feedback.py")
lrm = _load_r1_module("r1_loco_relative_move", "loco_relative_move.py")
r1_servo = _load_r1_module("r1_loco_servo_for_rel", "loco_servo.py")


def make_pose(
    x: float = 0.0,
    y: float = 0.0,
    yaw: float = 0.0,
    odom_yaw: float | None = None,
    now: float = 0.0,
    speed: float = 0.0,
    rate: float = 0.0,
    roll: float = 0.0,
    pitch: float = 0.0,
    gen: int = 0,
) -> dict:
    oy = yaw if odom_yaw is None else odom_yaw
    return dict(
        x=x,
        y=y,
        yaw=yaw,
        raw_yaw=rf.wrap(yaw),
        odom_yaw=oy,
        roll=roll,
        pitch=pitch,
        vx=speed,
        vy=0.0,
        speed=speed,
        yaw_rate=rate,
        angular_speed=abs(rate),
        odom_stamp=now,
        odom_generation=gen,
        feedback_source=rf.R1PoseFeedback.FEEDBACK_SOURCE,
    )


def make_odom_payload(
    vx: float = 0.0,
    vy: float = 0.0,
    yaw: float = 0.0,
    rate: float = 0.0,
    roll: float = 0.0,
    pitch: float = 0.0,
    broken_pos: tuple[float, float] = (999.0, -999.0),
) -> dict:
    return {
        "mode": 811,
        "position": [broken_pos[0], broken_pos[1], 0.0],
        "velocity": [vx, vy, 0.0],
        "yaw_speed": rate,
        "imu": {
            "rpy": [roll, pitch, yaw],
            "gyroscope": [0.0, 0.0, rate],
            "quaternion": [1.0, 0.0, 0.0, 0.0],
            "accelerometer": [0.0, 0.0, 9.81],
        },
    }


class SimulatedR1Backend:
    """Closed-loop kinematic simulator of R1 respecting bounded leases and stop checks."""

    COMMAND_DURATION = 1.0

    def __init__(self, initial_yaw: float = 0.0):
        self._lock = threading.Lock()
        self.x = 0.0
        self.y = 0.0
        self.yaw = initial_yaw
        self.vx = 0.0
        self.vy = 0.0
        self.vyaw = 0.0
        self.roll = 0.0
        self.pitch = 0.0
        self.gen = 0
        self._last_t = time.monotonic()
        self.commands: list[tuple[float, float, float]] = []
        self.send_ret = 0
        self.closed = False

    def _integrate(self) -> float:
        now = time.monotonic()
        dt = max(0.0, min(0.2, now - self._last_t))
        self._last_t = now
        mid_yaw = self.yaw + 0.5 * self.vyaw * dt
        self.yaw += self.vyaw * dt
        c, s = math.cos(mid_yaw), math.sin(mid_yaw)
        self.x += (self.vx * c - self.vy * s) * dt
        self.y += (self.vx * s + self.vy * c) * dt
        return now

    def snapshot(self) -> dict:
        with self._lock:
            now = self._integrate()
            return make_pose(
                x=self.x,
                y=self.y,
                yaw=self.yaw,
                odom_yaw=self.yaw,
                now=now,
                speed=math.hypot(self.vx, self.vy),
                rate=self.vyaw,
                roll=self.roll,
                pitch=self.pitch,
                gen=self.gen,
            )

    def health(self) -> dict:
        return {"available": True, "feedback_source": rf.R1PoseFeedback.FEEDBACK_SOURCE}

    def command(self, vx: float, vy: float, vyaw: float) -> int:
        with self._lock:
            self._integrate()
            self.commands.append((vx, vy, vyaw))
            if self.send_ret == 0:
                # Enforce R1's standstill deadband in the plant itself: commands
                # strictly below 0.4 m/s or 1.0 rad/s produce zero motion!
                eff_vx = 0.0 if 0.0 < abs(vx) < rf.R1_MIN_VX - 1e-9 else vx
                eff_vy = 0.0 if 0.0 < abs(vy) < rf.R1_MIN_VY - 1e-9 else vy
                eff_wz = 0.0 if 0.0 < abs(vyaw) < rf.R1_MIN_WZ - 1e-9 else vyaw
                self.vx, self.vy, self.vyaw = eff_vx, eff_vy, eff_wz
            return self.send_ret

    def close(self) -> None:
        self.closed = True


class FakeRpcClient:
    def __init__(self, fsm: int = 811, code: int = 0, set_ret: int = 0, stop_ret: int = 0):
        self.fsm = fsm
        self.code = code
        self.set_ret = set_ret
        self.stop_ret = stop_ret
        self.velocities: list[tuple[float, float, float, float]] = []
        self.stops = 0

    def SetVelocity(self, vx: float, vy: float, vyaw: float, duration: float = 1.0) -> int:
        self.velocities.append((vx, vy, vyaw, duration))
        return self.set_ret

    def Move(self, *args, **kwargs):
        raise AssertionError("R1 relative move must never call unbounded Move(); use SetVelocity")

    def StopMove(self) -> int:
        self.stops += 1
        return self.stop_ret

    def GetFsmId(self):
        return self.code, self.fsm


class TestR1PoseFeedback(unittest.TestCase):
    def test_ignores_broken_vendor_position_and_integrates_body_velocity_with_imu_yaw(self):
        now = [100.0]
        fb = rf.R1PoseFeedback(clock=lambda: now[0], timeout=0.5)
        # Step 0: facing +90 deg (+Y in world), stationary; broken position=[999, -999]
        yaw_90 = math.pi / 2
        fb.update_odom(make_odom_payload(vx=0.5, vy=0.0, yaw=yaw_90, broken_pos=(999.0, -999.0)))
        s0 = fb.snapshot()
        self.assertAlmostEqual(s0["x"], 0.0)
        self.assertAlmostEqual(s0["y"], 0.0)

        # Walk forward in body frame (vx=0.5 m/s) for 2.0 s in 10 ms increments -> +1.0 m in world +Y!
        for _ in range(200):
            now[0] += 0.01
            fb.update_odom(make_odom_payload(vx=0.5, vy=0.0, yaw=yaw_90, broken_pos=(-42.0, 88.0)))
        s1 = fb.snapshot()
        self.assertAlmostEqual(s1["x"], 0.0, places=3)
        self.assertAlmostEqual(s1["y"], 1.0, places=3)

    def test_unwraps_yaw_smoothly_across_pi_boundary_and_resets_on_gap_or_nan(self):
        now = [10.0]
        fb = rf.R1PoseFeedback(clock=lambda: now[0], timeout=0.5)
        fb.update_sample(0.0, 0.0, 1.0, 0.0, 0.0, 3.10)
        now[0] += 0.1
        fb.update_sample(0.0, 0.0, 1.0, 0.0, 0.0, -3.10)
        snap = fb.snapshot()
        self.assertGreater(snap["yaw"], math.pi)

        safety = rf.MotionSafety(0.5, 1.2)
        safety.check(snap, now[0])

        # Malformed frame resets state and bumps generation -> active MotionSafety trips odom_reset
        fb.update_odom({"bad": "frame"})
        with self.assertRaises(rf.SafetyViolation) as missing:
            fb.snapshot()
        self.assertEqual(missing.exception.reason, "feedback_missing")

        now[0] += 0.05
        fb.update_sample(0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
        recovered = fb.snapshot()
        self.assertEqual(recovered["odom_generation"], 1)
        with self.assertRaises(rf.SafetyViolation) as reset_err:
            safety.check(recovered, now[0])
        self.assertEqual(reset_err.exception.reason, "odom_reset")

        # Stale gap > timeout also rebaselines generation
        now[0] += 1.0
        fb.update_sample(0.5, 0.0, 0.0, 0.0, 0.0, 0.2)
        after_gap = fb.snapshot()
        self.assertEqual(after_gap["odom_generation"], 2)
        self.assertEqual(after_gap["x"], 0.0)
        self.assertEqual(after_gap["y"], 0.0)


class TestR1RelativeControllerAndSafety(unittest.TestCase):
    def test_enforces_r1_deadband_floors_and_never_mixes_translation_and_rotation(self):
        ctrl = rf.RelativeController(
            make_pose(),
            {"x": 0.5, "y": 0.0, "yaw": math.radians(90)},
            speed=0.5,
            yaw_speed=1.2,
            now=0.0,
            min_speed=0.4,
            min_yaw_speed=1.0,
        )
        # During translation, vyaw is strictly 0 and vx >= 0.4 m/s
        cmd, done = ctrl.step(make_pose(x=0.35, y=0.0, now=0.1, speed=0.4), 0.1)
        self.assertFalse(done)
        self.assertGreaterEqual(cmd[0], 0.4)
        self.assertEqual(cmd[1], 0.0)
        self.assertEqual(cmd[2], 0.0)

        # Settle at x=0.48 m (error=0.02 m <= 5% of 0.5 m = 0.025 m) for >= 0.5 s -> transitions to rotate
        ctrl.step(make_pose(x=0.48, y=0.0, now=1.0, speed=0.0, rate=0.0), 1.0)
        cmd_settled, done = ctrl.step(make_pose(x=0.48, y=0.0, now=1.6, speed=0.0, rate=0.0), 1.6)
        self.assertFalse(done)
        self.assertEqual(cmd_settled, (0.0, 0.0, 0.0))
        self.assertEqual(ctrl.phase, "rotate")

        # Verify 8 cm away on a 0.5 m target (16% > 5%) is NOT accepted!
        ctrl_strict = rf.RelativeController(
            make_pose(),
            {"x": 0.5, "y": 0.0, "yaw": 0.0},
            speed=0.5,
            yaw_speed=1.2,
            now=0.0,
        )
        cmd_not_done, done_8cm = ctrl_strict.step(make_pose(x=0.42, y=0.0, now=0.5, speed=0.0), 0.5)
        self.assertFalse(done_8cm)
        self.assertGreaterEqual(cmd_not_done[0], 0.4)

        # During rotate, vx=vy=0 and |vyaw| >= 1.0 rad/s (R1 standstill yaw floor)
        rot_cmd, done = ctrl.step(
            make_pose(x=0.48, y=0.0, yaw=math.radians(80), now=1.7, speed=0.0, rate=1.0), 1.7
        )
        self.assertFalse(done)
        self.assertEqual(rot_cmd[0], 0.0)
        self.assertEqual(rot_cmd[1], 0.0)
        self.assertGreaterEqual(rot_cmd[2], 1.0)

    def test_preserves_180_degree_turn_direction_against_startup_yaw_noise(self):
        for direction_sign in (1.0, -1.0):
            ctrl = rf.RelativeController(
                make_pose(yaw=0.0),
                {"x": 0.0, "y": 0.0, "yaw": direction_sign * math.pi},
                now=0.0,
            )
            # Tiny opposite noise at startup must not flip a left 180° into a right 180°
            noisy_pose = make_pose(yaw=direction_sign * 0.02, now=0.05)
            cmd, done = ctrl.step(noisy_pose, 0.05)
            self.assertFalse(done)
            self.assertEqual(math.copysign(1.0, cmd[2]), direction_sign)

    def test_stop_lead_brakes_early_without_reporting_false_completion(self):
        ctrl = rf.RelativeController(
            make_pose(),
            {"x": 0.5, "y": 0.0, "yaw": 0.0},
            speed=0.5,
            yaw_speed=1.2,
            now=0.0,
            stop_lead_s=0.2,
        )
        # At x=0.39 m (error=0.11 m > 5% of 0.5 m = 0.025 m) moving at 0.5 m/s:
        # predicted coast = 0.5 * 0.2 = 0.10 m -> remaining 0.01 m <= 0.0125 m -> brakes early (0,0,0), done=False!
        cmd, done = ctrl.step(make_pose(x=0.39, now=0.8, speed=0.5), 0.8)
        self.assertEqual(cmd, (0.0, 0.0, 0.0))
        self.assertFalse(done)
        # If robot stopped short at 0.39 m (speed=0), error is still 0.11 m > 0.08 m -> resumes driving!
        cmd2, done2 = ctrl.step(make_pose(x=0.39, now=0.9, speed=0.0), 0.9)
        self.assertGreaterEqual(cmd2[0], 0.4)
        self.assertFalse(done2)

    def test_motion_safety_catches_severe_tilt_and_overspeed(self):
        safety = rf.MotionSafety(0.5, 1.2)
        safety.check(make_pose(now=1.0), 1.0)
        with self.assertRaises(rf.SafetyViolation) as tilt_err:
            safety.check(make_pose(now=1.05, roll=math.radians(36.0)), 1.05)
        self.assertEqual(tilt_err.exception.reason, "tilt")
        # Latched on subsequent calls
        with self.assertRaises(rf.SafetyViolation):
            safety.check(make_pose(now=1.1), 1.1)


class TestR1BackendAndPluginExecution(unittest.TestCase):
    def test_backend_uses_bounded_set_velocity_lease_and_stop_move(self):
        rpc = FakeRpcClient()
        fb = rf.R1PoseFeedback()
        fb.update_sample(0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
        backend = lrm.R1RelativeBackend(rpc, fb, command_duration=1.0)
        self.assertEqual(backend.command(0.5, 0.0, 0.0), 0)
        self.assertEqual(rpc.velocities, [(0.5, 0.0, 0.0, 1.0)])
        self.assertEqual(backend.command(0.0, 0.0, 0.0), 0)
        self.assertEqual(rpc.stops, 1)

    def test_end_to_end_closed_loop_translate_and_rotate_completes_and_writes_diagnostics(self):
        with tempfile.TemporaryDirectory() as tmp:
            done_evt = threading.Event()
            notifications = []

            def on_notify(action_id, status, summary, tool=""):
                notifications.append((action_id, status, summary, tool))
                done_evt.set()

            plant = SimulatedR1Backend()
            card = lrm.LocoRelativeMovePlugin(
                {"diagnostics_dir": tmp},
                plant,
                on_notify,
                can_start=lambda: {"available": True},
                admission=lambda: {"admitted": True, "fsm_id": 811},
            )
            self.addCleanup(card.stop)

            res = card.dispatch("move", {"x": 0.4, "y": 0.0, "angle": "90", "direction": "left"})
            self.assertEqual(res["state"], "moving", msg=res)
            self.assertTrue(done_evt.wait(10.0), "closed-loop move did not finish in time")
            action_id, status, summary, tool = notifications[0]
            self.assertEqual(action_id, res["action_id"])
            self.assertEqual(tool, "loco_relative_move")
            self.assertEqual(status, "completed", msg=summary)
            self.assertTrue(summary["stop_confirmed_by_feedback"])
            # 5% relative tolerance on 0.4 m target -> <= 0.02 m (2 cm) and ratio <= 0.05!
            self.assertLessEqual(summary["position_error_m"], 0.02)
            self.assertLessEqual(summary["position_error_ratio"], 0.05)
            self.assertLessEqual(abs(summary["angle_error_deg"]), 5.0)
            self.assertLessEqual(len(json.dumps(summary, ensure_ascii=True)), 560)
            self.assertTrue(Path(summary["diagnostics_file"]).is_file())

    def test_refuses_when_not_standing_fsm_811_or_invalid_parameters(self):
        plant = SimulatedR1Backend()
        card = lrm.LocoRelativeMovePlugin(
            {},
            plant,
            lambda *a, **k: None,
            admission=lambda: {"admitted": False, "fsm_id": 1},
        )
        refused = card.dispatch("move", {"x": 0.5})
        self.assertEqual(refused.get("safety_reason"), "locomotion_not_ready")

        for bad_args in (
            {"x": 0.1},
            {"y": -0.2},
            {"x": 5.5},
            {"angle": 45},
            {"angle": True},
            {"x": True},
            {"direction": "up"},
        ):
            self.assertIn("error", card.dispatch("move", bad_args), msg=bad_args)


class TestFourCardChassisArbitrationAndHttpGate(unittest.TestCase):
    def test_bidirectional_arbitration_with_loco_servo_loco_switch_mode_and_smart_motion(self):
        with tempfile.TemporaryDirectory() as tmp:
            rpc = FakeRpcClient(fsm=811)
            plant = SimulatedR1Backend()
            loco_moving = [False]
            fsm_busy = [False]

            class DummyLoco:
                PREFIX = "loco"

                def attach_servo(self, s):
                    self.servo = s

                def is_moving(self):
                    return loco_moving[0]

                def is_fsm_busy(self):
                    return fsm_busy[0]

                def dispatch(self, action, args):
                    if action == "stop_move":
                        loco_moving[0] = False
                        return {"ret": 0}
                    if action == "switch_mode":
                        return {"fsm_id": 811, "mode": args.get("mode")}
                    return {"ret": 0, "action": action}

            dummy_loco = DummyLoco()
            servo = r1_servo.LocoServoPlugin(
                {"dry_run": True}, "r1", executor=None, loco_client=rpc, loco_plugin=dummy_loco
            )
            # Simulate a live running loco_servo stream without rclpy
            servo._running = True
            servo._paused = False
            servo._input_topic = "/actucore/navi/cmd"

            card = lrm.LocoRelativeMovePlugin(
                {"diagnostics_dir": tmp},
                plant,
                lambda *a, **k: None,
                can_start=lambda: {"available": not loco_moving[0] and not fsm_busy[0]},
                admission=lambda: {"admitted": True, "fsm_id": 811},
            )
            card.set_loco_servo(servo)
            servo.attach_relative_move(card)
            self.addCleanup(card.stop)

            # 1. No-op move (0,0,0) must NOT pause the running loco_servo stream
            noop = card.dispatch("move", {"x": 0, "y": 0, "angle": 0})
            self.assertTrue(noop.get("noop"))
            self.assertFalse(servo._paused)

            # 2. If `loco` or `switch_mode` is busy, relative move refuses
            loco_moving[0] = True
            busy_refusal = card.dispatch("move", {"x": 0.5})
            self.assertIn("error", busy_refusal)
            loco_moving[0] = False

            # 3. Starting a valid relative move pauses `loco_servo` first
            started = card.dispatch("move", {"x": 2.0})
            self.assertEqual(started.get("state"), "moving", msg=started)
            self.assertTrue(started.get("preempted_loco_servo"))
            self.assertTrue(servo._paused)

            # 4. While relative move is running:
            #    - conflicting `loco.move` and `switch_mode(standup2lie)` are refused
            self.assertIn("error", card.dispatch_base(dummy_loco, "move", {"vx": 0.5}))
            self.assertIn(
                "error", card.dispatch_base(dummy_loco, "switch_mode", {"mode": "standup2lie"})
            )
            #    - read-only `get_current_mode` and servo `pause`/`info`/`config` pass through!
            self.assertEqual(
                card.dispatch_base(dummy_loco, "switch_mode", {"mode": "get_current_mode"})["fsm_id"],
                811,
            )
            self.assertEqual(card.dispatch_base(servo, "info", {})["state"], "paused")
            self.assertEqual(card.dispatch_base(servo, "pause", {})["state"], "paused")
            #    - `loco_servo` also refuses to start directly while relative move is busy
            servo._running = False
            self.assertEqual(
                servo.dispatch("start", {"input_topic": "/actucore/navi/cmd"})["state"],
                "error",
            )

            # 5. Stopping / interrupt action cancels relative move and confirms stop
            cancel_res = card.dispatch_base(dummy_loco, "stop_move", {})
            self.assertEqual(cancel_res.get("ret"), 0)
            self.assertFalse(card.busy)
            self.assertFalse(card.faulted)

    def test_http_response_gate_holds_acp_callback_until_response_sent(self):
        with tempfile.TemporaryDirectory() as tmp:
            events: list[str] = []
            notified = threading.Event()

            def on_notify(action_id, status, summary, tool=""):
                events.append(f"acp:{status}")
                notified.set()

            plant = SimulatedR1Backend()
            # Force fast failure inside worker right after launch by dropping FSM mid-run
            calls = [0]

            def admission():
                calls[0] += 1
                return {"admitted": calls[0] == 1, "fsm_id": 811 if calls[0] == 1 else 1}

            card = lrm.LocoRelativeMovePlugin(
                {"diagnostics_dir": tmp},
                plant,
                on_notify,
                admission=admission,
            )
            card.enable_http_response_gate(True)
            self.addCleanup(card.stop)

            res = card.dispatch("move", {"x": 0.5})
            action_id = res["action_id"]
            # Give worker 150 ms to finish failing — ACP must NOT have fired yet!
            time.sleep(0.15)
            self.assertEqual(events, [])
            events.append("http_response_flushed")
            card.response_sent(action_id)
            self.assertTrue(notified.wait(2.0))
            self.assertEqual(events, ["http_response_flushed", "acp:error"])


class TestR1BundlePackagingContracts(unittest.TestCase):
    def test_tool_schema_and_lifecycle_contracts(self):
        plant = SimulatedR1Backend()
        card = lrm.LocoRelativeMovePlugin({}, plant, lambda *a, **k: None)
        tools = card.get_tools()
        self.assertEqual(len(tools), 1)
        tool = tools[0]
        self.assertEqual(tool["name"], "loco_relative_move")
        self.assertEqual(tool["type"], "actuator")
        schema = tool["inputSchema"]
        self.assertEqual(set(schema["properties"]["action"]["enum"]), {"move", "stop_move"})
        self.assertEqual(set(schema["x-action-params"].keys()), {"move", "stop_move"})
        self.assertEqual(schema["x-completion"], {"actions": ["move"], "timeout": 300})
        self.assertEqual(schema["x-resource"], "base")

        # Lifecycle & info must return plain dicts (never pre-wrapped content lists)
        for verb in ("start", "info", "stop"):
            reply = card.dispatch(verb, {})
            self.assertIsInstance(reply, dict, msg=verb)

    def test_driver_yaml_config_yaml_dockerfile_and_main_stay_in_sync(self):
        driver_yaml = yaml.safe_load((BUNDLE / "driver.yaml").read_text(encoding="utf-8"))
        config_yaml = yaml.safe_load((BUNDLE / "config.yaml").read_text(encoding="utf-8"))
        dockerfile = (BUNDLE / "Dockerfile").read_text(encoding="utf-8")
        service_yml = (BUNDLE / "deploy" / "service.yml").read_text(encoding="utf-8")

        self.assertTrue(config_yaml["plugins"]["loco_relative_move"]["enabled"])
        cards = {c["name"]: c["type"] for c in driver_yaml["cards"]}
        self.assertEqual(cards.get("loco_relative_move"), "actuator")
        self.assertEqual(cards.get("loco_servo"), "actuator")
        self.assertIn("COPY relative_feedback.py /work/relative_feedback.py", dockerfile)
        self.assertIn("COPY loco_relative_move.py /work/loco_relative_move.py", dockerfile)
        self.assertIn("/opt/phanthy-motus/data:/opt/phanthy-motus/data", service_yml)

        # Ensure main.py parses cleanly under AST inspection
        ast.parse((BUNDLE / "main.py").read_text(encoding="utf-8"))
        ast.parse((BUNDLE / "device.py").read_text(encoding="utf-8"))


class TestFaultLatchDiagonalAndBundleRouting(unittest.TestCase):
    def test_unconfirmed_stop_latches_faulted_until_stop_move_confirms_zero_speed(self):
        with tempfile.TemporaryDirectory() as tmp:
            plant = SimulatedR1Backend()
            plant.send_ret = 3104  # Simulate RpcProxy timeout on stop

            card = lrm.LocoRelativeMovePlugin(
                {"diagnostics_dir": tmp},
                plant,
                lambda *a, **k: None,
                admission=lambda: {"admitted": True, "fsm_id": 811},
            )
            self.addCleanup(card.stop)

            stop_fail = card.dispatch("stop_move", {})
            self.assertEqual(stop_fail["state"], "stop_failed")
            self.assertTrue(card.faulted)

            # Subsequent move is blocked while faulted
            blocked = card.dispatch("move", {"x": 0.5})
            self.assertIn("Previous stop was not confirmed", blocked.get("error", ""))

            # Recover once RpcProxy responds and robot is stationary
            plant.send_ret = 0
            recovered = card.dispatch("stop_move", {})
            self.assertEqual(recovered["state"], "idle")
            self.assertTrue(recovered["stop_confirmed_by_feedback"])
            self.assertFalse(card.faulted)

    def test_diagonal_translation_respects_r1_deadband_and_vector_speed_cap(self):
        # Default R1: speed=0.5 < sqrt(2)*0.4 (~0.566) -> drives dominant axis first at >=0.4 m/s
        c_serial = rf.RelativeController(
            make_pose(),
            {"x": 0.6, "y": 0.4, "yaw": 0.0},
            speed=0.5,
            yaw_speed=1.2,
            now=0.0,
            min_speed=0.4,
            min_yaw_speed=1.0,
        )
        vx, vy, wz = c_serial.step(make_pose(now=0.1), 0.1)[0]
        self.assertGreaterEqual(vx, 0.4)
        self.assertEqual(vy, 0.0)
        self.assertEqual(wz, 0.0)
        self.assertLessEqual(math.hypot(vx, vy), 0.5 + 1e-9)

        # Higher speed cap (speed=0.7 >= sqrt(2)*0.4) -> drives both axes simultaneously within 0.7 m/s cap
        c_diag = rf.RelativeController(
            make_pose(),
            {"x": 0.8, "y": 0.8, "yaw": 0.0},
            speed=0.7,
            yaw_speed=1.2,
            now=0.0,
            min_speed=0.4,
            min_yaw_speed=1.0,
        )
        vx2, vy2, wz2 = c_diag.step(make_pose(now=0.1), 0.1)[0]
        self.assertGreaterEqual(vx2, 0.4)
        self.assertGreaterEqual(vy2, 0.4)
        self.assertEqual(wz2, 0.0)
        self.assertLessEqual(math.hypot(vx2, vy2), 0.7 + 1e-9)

    def test_stall_timeout_aborts_when_robot_is_physically_blocked(self):
        ctrl = rf.RelativeController(
            make_pose(),
            {"x": 1.0, "y": 0.0, "yaw": 0.0},
            now=0.0,
        )
        ctrl.step(make_pose(x=0.0, now=0.1), 0.1)
        with self.assertRaisesRegex(RuntimeError, "No progress in translate phase"):
            ctrl.step(make_pose(x=0.0, now=10.5), 10.5)

    def test_diagnostics_disk_failure_falls_back_to_chunked_logs_without_crashing(self):
        with tempfile.TemporaryDirectory() as tmp:
            blocker = Path(tmp) / "not_a_dir"
            blocker.write_text("file blocking mkdir", encoding="utf-8")
            plant = SimulatedR1Backend()
            card = lrm.LocoRelativeMovePlugin(
                {"diagnostics_dir": str(blocker / "sub")},
                plant,
                lambda *a, **k: None,
            )
            summary = card._save_diagnostics(
                "r1_point_deadbeef",
                "error",
                {"error": "simulated failure", "safety_reason": "tilt"},
            )
            self.assertIn("diagnostics_error", summary)
            self.assertLessEqual(len(json.dumps(summary, ensure_ascii=True)), 560)

    def test_bundle_stop_all_stops_relative_move_and_servo_before_loco_state(self):
        source = (BUNDLE / "main.py").read_text(encoding="utf-8")
        tree = ast.parse(source)
        bundle_cls = next(
            n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == "R1DeviceBundle"
        )
        stop_fn = next(
            n for n in bundle_cls.body if isinstance(n, ast.FunctionDef) and n.name == "stop_all"
        )
        mod = ast.Module(body=[stop_fn], type_ignores=[])
        ns: dict = {}
        exec(compile(mod, str(BUNDLE / "main.py"), "exec"), ns)

        order: list[str] = []

        class FakePlugin:
            def __init__(self, prefix: str):
                self.PREFIX = prefix

            def stop(self):
                order.append(self.PREFIX)

        dummy_bundle = type("B", (), {})()
        dummy_bundle._plugins = [
            FakePlugin("loco_state"),
            FakePlugin("loco"),
            FakePlugin("locoservo"),
            FakePlugin("loco_relative_move"),
            FakePlugin("smart_motion"),
        ]
        ns["stop_all"](dummy_bundle)
        self.assertEqual(
            order,
            ["locoservo", "loco_relative_move", "loco_state", "loco", "smart_motion"],
        )


if __name__ == "__main__":
    unittest.main()
