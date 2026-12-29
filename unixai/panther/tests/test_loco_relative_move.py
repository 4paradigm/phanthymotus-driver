"""Offline unit tests for Panther loco_relative_move closed-loop base actuator."""

from __future__ import annotations

import math
import sys
import threading
import time
import unittest
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import Mock, patch

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT), str(ROOT.parents[1])]

from base_servo import BaseServoPlugin, ZERO
from common.snapshot_archive import AdmittedAction
from device import PantherDevice
from loco_relative_move import (
    LocoRelativeMovePlugin,
    MotionAbort,
    OdomTracker,
    build_speed_presets,
    quat_to_yaw,
    validate_relative_move,
)
from plugins import build_plugins


def yaw_to_quat(yaw_rad: float) -> list[float]:
    return [0.0, 0.0, math.sin(yaw_rad / 2.0), math.cos(yaw_rad / 2.0)]


class FakeClock:
    def __init__(self, start: float = 100.0):
        self.now = start
        self._lock = threading.Lock()

    def monotonic(self) -> float:
        with self._lock:
            return self.now

    def advance(self, dt: float) -> None:
        with self._lock:
            self.now += max(0.0, dt)


class SimulatedPantherBase:
    """ROS-free Panther device double with 20 Hz omnidirectional odom kinematics."""

    base_check_non_servo_available = PantherDevice.base_check_non_servo_available
    base_check_available = PantherDevice.base_check_available
    drive = PantherDevice.drive

    def __init__(
        self,
        clock: FakeClock,
        *,
        x0: float = 0.0,
        y0: float = 0.0,
        yaw0: float = 0.0,
        coast_ticks: int = 0,
        slip_scale: float = 1.0,
        stuck: bool = False,
    ):
        self.clock = clock
        self._base_gate = threading.RLock()
        self._lock = threading.RLock()
        self._cfg = {
            "plugins": {
                "base_drive": {
                    "cmd_topics": ["/cmd_vel", "/cmd_vel_teleop"],
                    "max_linear_mps": 0.50,
                    "max_angular_deg_s": 45.0,
                    "max_duration_s": 10.0,
                    "publish_rate_hz": 20.0,
                    "stop_repetitions": 5,
                    "stop_publish_duration_s": 0.5,
                    "stop_match_timeout_s": 3.0,
                }
            }
        }
        self._base_servo = None
        self._loco_relative_move = None
        self._drive_topic = "/cmd_vel"
        self._controlled_spatial = None
        self._drive_action_id = None
        self._drive_stop_request = None
        self._closed = False
        self._ensure_motion_ready = Mock()
        self._drive_impl = Mock(return_value={"state": "queued"})
        self.servo_prepare = Mock()

        self.x = x0
        self.y = y0
        self.yaw = yaw0
        self.vx = 0.0
        self.vy = 0.0
        self.wz = 0.0
        self.segment = "seg-initial"
        self.stamp_ns = 1_000_000_000
        self.last_odom_received = clock.monotonic()
        self.odom_available = True
        self.odom_frozen = False
        self.matched = True
        self.controller_active = True
        self.stuck = stuck
        self.slip_scale = slip_scale
        self.coast_ticks = coast_ticks
        self._coast_remaining = 0
        self._coast_vel = (0.0, 0.0, 0.0)
        self.commands: list[tuple[float, float, float]] = []
        self.servo_output: list[tuple[float, ...]] = []
        self.on_command_hook = None
        self._step_dt = 0.05

    def controller_states(self):
        return {"movebase3_drive_controller": "active" if self.controller_active else "inactive"}

    def _select_drive_topic(self, timeout_s: float = 3.0):
        del timeout_s
        if not self.matched:
            raise RuntimeError("Panther base publisher did not match a subscriber on /cmd_vel")
        return "/cmd_vel", {"/cmd_vel": 1, "/cmd_vel_teleop": 0}

    def relative_move_prepare(self):
        self._ensure_motion_ready()
        if not self.controller_active:
            raise RuntimeError("controller movebase3_drive_controller is 'inactive', expected 'active'")
        return self._select_drive_topic()

    def base_route(self):
        return self._drive_topic

    def relative_move_publish(self, vx: float, vy: float, wz: float) -> bool:
        moving = any((vx, vy, wz))
        if moving:
            self._ensure_motion_ready()
            if not self.controller_active:
                raise RuntimeError("base controller state is stale or inactive")
            if not self.matched or self._closed:
                raise RuntimeError("base command subscriber disappeared or device is closing")
        self.commands.append((vx, vy, wz))
        if self.on_command_hook is not None:
            self.on_command_hook(len(self.commands), (vx, vy, wz))
        if self.matched:
            if moving:
                self._coast_remaining = self.coast_ticks
                self._coast_vel = (vx, vy, wz)
                self._apply_kinematics(vx, vy, wz, self._step_dt)
            elif self._coast_remaining > 0:
                self._coast_remaining -= 1
                cvx, cvy, cwz = self._coast_vel
                decay = 0.4
                self._apply_kinematics(cvx * decay, cvy * decay, cwz * decay, self._step_dt)
            else:
                self.vx = self.vy = self.wz = 0.0
        return self.matched

    def _apply_kinematics(self, vx: float, vy: float, wz: float, dt: float) -> None:
        if self.stuck:
            self.vx = self.vy = self.wz = 0.0
            return
        eff_vx = vx * self.slip_scale
        eff_vy = vy * self.slip_scale
        eff_wz = wz * self.slip_scale
        self.vx, self.vy, self.wz = eff_vx, eff_vy, eff_wz
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        self.x += (c * eff_vx - s * eff_vy) * dt
        self.y += (s * eff_vx + c * eff_vy) * dt
        self.yaw = math.atan2(math.sin(self.yaw + eff_wz * dt), math.cos(self.yaw + eff_wz * dt))

    def step_sleep(self, seconds: float) -> None:
        self.clock.advance(seconds)
        if not self.odom_frozen:
            self.stamp_ns += max(1, int(seconds * 1_000_000_000))
            self.last_odom_received = self.clock.monotonic()

    def odom_snapshot(self):
        if not self.odom_available:
            return None
        return {
            "received": self.last_odom_received,
            "segment": self.segment,
            "stamp_ns": self.stamp_ns,
            "pose": {
                "frame_id": "odom",
                "child_frame_id": "base_link",
                "position": [self.x, self.y, 0.0],
                "quaternion": yaw_to_quat(self.yaw),
            },
            "vx": self.vx,
            "vy": self.vy,
            "wz": self.wz,
        }

    def servo_publish(self, values):
        if any(values) and not self.matched:
            raise RuntimeError("subscriber lost")
        self.servo_output.append(tuple(values))
        return self.matched


def make_plugin(
    device: SimulatedPantherBase,
    config: dict | None = None,
    *,
    auto_release_response: bool = True,
):
    completions: list[tuple[str, str, dict, str]] = []
    done = threading.Event()

    def notify(action_id, status, result, tool):
        completions.append((action_id, status, result, tool))
        done.set()

    cfg = {
        "response_barrier_s": 0.5,
        "stop_publish_duration_s": 0.25,
        "stop_repetitions": 5,
        "stop_match_timeout_s": 1.0,
        **(config or {}),
    }
    plugin = LocoRelativeMovePlugin(
        device,
        cfg,
        notify=notify,
        clock=device.clock.monotonic,
        sleep=device.step_sleep,
    )
    device._loco_relative_move = plugin

    def run_move(args: dict, timeout: float = 5.0):
        done.clear()
        reply = plugin.dispatch("move", args)
        if auto_release_response and isinstance(reply.get("action_id"), AdmittedAction):
            plugin.response_sent(reply["action_id"])
        assert done.wait(timeout), f"move did not complete in {timeout}s"
        return reply, completions[-1]

    return plugin, completions, done, run_move


class SchemaAndPackagingTest(unittest.TestCase):
    def test_tool_schema_and_hooks_match_contract(self):
        clock = FakeClock()
        device = SimulatedPantherBase(clock)
        plugin = LocoRelativeMovePlugin(device, {}, notify=lambda *_: None)
        tool = plugin.get_tool()

        self.assertEqual(tool["name"], "loco_relative_move")
        self.assertEqual(tool["type"], "actuator")
        self.assertFalse(tool["multiInstance"])
        schema = tool["inputSchema"]
        self.assertEqual(schema["x-resource"], "base")
        self.assertEqual(schema["x-completion"]["actions"], ["move"])
        self.assertEqual(schema["x-hooks"]["on_interrupt_motion"], {"action": "stop_move"})
        self.assertEqual(schema["x-hooks"]["on_interrupt_all"], {"action": "stop_move"})
        self.assertFalse(schema["additionalProperties"])
        self.assertEqual(set(schema["properties"]["action"]["enum"]), {"start", "info", "move", "stop_move", "stop"})
        self.assertEqual(schema["properties"]["x"]["maximum"], 5.0)
        self.assertEqual(schema["properties"]["y"]["maximum"], 5.0)
        self.assertEqual(schema["properties"]["yaw_deg"]["maximum"], 180.0)
        self.assertEqual(schema["properties"]["speed"]["enum"], ["slow", "normal", "fast"])

    def test_packaging_files_register_loco_relative_move(self):
        driver_yaml = (ROOT / "driver.yaml").read_text(encoding="utf-8")
        config_yaml = (ROOT / "config.yaml").read_text(encoding="utf-8")
        dockerfile = (ROOT / "Dockerfile").read_text(encoding="utf-8")

        self.assertIn("{name: loco_relative_move, type: actuator}", driver_yaml)
        self.assertIn("loco_relative_move:", config_yaml)
        self.assertIn("loco_relative_move.py", dockerfile)

    def test_build_plugins_wires_loco_relative_move_onto_device(self):
        clock = FakeClock()
        device = SimulatedPantherBase(clock)
        cfg = {
            "plugins": {
                "base_drive": device._cfg["plugins"]["base_drive"],
                "loco_relative_move": {"enabled": True},
            }
        }
        plugins = build_plugins(cfg, "unixai_panther", device)
        names = [p.get_tool()["name"] for p in plugins]
        self.assertIn("loco_relative_move", names)
        self.assertIsInstance(device._loco_relative_move, LocoRelativeMovePlugin)

    def test_speed_presets_cannot_exceed_base_drive_caps(self):
        drive_cfg = {"max_linear_mps": 0.50, "max_angular_deg_s": 45.0}
        with self.assertRaises(ValueError):
            build_speed_presets({"max_linear_mps": 0.60}, drive_cfg)
        with self.assertRaises(ValueError):
            build_speed_presets({"max_angular_deg_s": 60.0}, drive_cfg)
        lin, ang, presets = build_speed_presets({}, drive_cfg)
        self.assertEqual((lin, ang), (0.50, 45.0))
        for tier, (v, w) in presets.items():
            self.assertLessEqual(v, 0.50, tier)
            self.assertLessEqual(w, 45.0, tier)

    def test_bad_mount_does_not_enable_relative_motion_or_break_other_tools(self):
        device = SimulatedPantherBase(FakeClock())
        device.topics = {"battery": "/lab/battery"}
        caps = device._cfg["plugins"]["base_drive"]
        for drive, relative in (
            (None, {"enabled": True}),
            ({}, {"enabled": True}),
            ({"max_linear_mps": .5}, {"enabled": True}),
            (caps, {"enabled": "false"}),
            (caps, {"enabled": True, "max_linear_mps": .6}),
            (caps, {"enabled": False}),
        ):
            with self.subTest(drive=drive, relative=relative):
                device._cfg["plugins"] = {"base_drive": drive, "loco_relative_move": relative,
                                          "battery": {"enabled": True}}
                plugins = build_plugins(device._cfg, "lab", device)
                self.assertEqual([p.get_tool()["name"] for p in plugins], ["battery"])
                self.assertIsNone(device._loco_relative_move)


class ValidationTest(unittest.TestCase):
    def test_rejects_out_of_bounds_and_invalid_arguments(self):
        bad_cases = [
            {"x": 5.01},
            {"y": -5.01},
            {"x": 4.0, "y": 4.0},  # hypot = 5.66 > 5.0
            {"yaw_deg": 180.1},
            {"yaw_deg": -181.0},
            {"x": float("nan")},
            {"y": float("inf")},
            {"yaw_deg": float("-inf")},
            {"x": True},
            {"y": "1.0"},
            {"speed": "turbo"},
        ]
        for args in bad_cases:
            with self.subTest(args=args):
                with self.assertRaises(ValueError):
                    validate_relative_move(args)

    def test_boundary_values_and_noop(self):
        self.assertEqual(validate_relative_move({"x": 3.0, "y": 4.0, "yaw_deg": -180.0}), (3.0, 4.0, -180.0, "normal"))

        clock = FakeClock()
        device = SimulatedPantherBase(clock)
        plugin, completions, _, _ = make_plugin(device)
        reply = plugin.dispatch("move", {"x": 0.0, "y": 0.0, "yaw_deg": 0.0})
        self.assertEqual(reply["state"], "idle")
        self.assertTrue(reply["noop"])
        self.assertTrue(reply["stop_confirmed"])
        self.assertEqual(device.commands, [])
        self.assertEqual(completions, [])

        # Non-zero sub-tolerance request returns an explicit noop instead of
        # pretending motors moved to target.
        sub_tol = plugin.dispatch("move", {"x": 0.02, "y": 0.0, "yaw_deg": 1.0})
        self.assertEqual(sub_tol["state"], "idle")
        self.assertTrue(sub_tol["noop"])
        self.assertTrue(sub_tol["requested_below_tolerance"])
        self.assertEqual(sub_tol["reason"], "requested_below_tolerance")
        self.assertEqual(device.commands, [])
        self.assertEqual(completions, [])

        with self.assertRaises(ValueError):
            plugin.dispatch("fly", {})

        # Non-finite or string numeric arguments fail in dispatch without starting a worker.
        for bad in ({"x": "0.5"}, {"yaw_deg": float("nan")}, {"x": True}):
            with self.subTest(bad=bad):
                with self.assertRaises(ValueError):
                    plugin.dispatch("move", bad)
                self.assertIsNone(plugin._active)
                self.assertEqual(device.commands, [])


class ClosedLoopConvergenceTest(unittest.TestCase):
    def test_forward_backward_and_omnidirectional_lateral_moves(self):
        cases = [
            ("forward", {"x": 1.0, "y": 0.0, "yaw_deg": 0.0, "speed": "normal"}),
            ("backward", {"x": -0.75, "y": 0.0, "yaw_deg": 0.0, "speed": "slow"}),
            ("left_strafe", {"x": 0.0, "y": 0.8, "yaw_deg": 0.0, "speed": "normal"}),
            ("right_strafe", {"x": 0.0, "y": -0.6, "yaw_deg": 0.0, "speed": "fast"}),
            ("diagonal", {"x": 0.6, "y": -0.5, "yaw_deg": 0.0, "speed": "normal"}),
        ]
        for name, args in cases:
            with self.subTest(case=name):
                clock = FakeClock()
                device = SimulatedPantherBase(clock)
                plugin, _, _, run_move = make_plugin(device)
                reply, (action_id, status, result, tool) = run_move(args)
                self.assertEqual(reply["state"], "queued")
                self.assertEqual(tool, "loco_relative_move")
                self.assertEqual(status, "completed")
                self.assertEqual(result["reason"], "target_reached")
                self.assertTrue(result["stop_confirmed"])
                self.assertGreaterEqual(result["zero_commands_sent"], 5)
                self.assertLessEqual(result["error"]["position_m"], 0.03)
                self.assertLessEqual(abs(result["error"]["yaw_deg"]), 2.0)
                self.assertEqual(device.commands[-5:], [(0.0, 0.0, 0.0)] * 5)
                self.assertFalse(plugin.is_active())

    def test_body_frame_translation_from_nonzero_initial_heading(self):
        clock = FakeClock()
        # Robot starts facing +Y (yaw = +90 deg). Body +x should move along world +Y; body +y along world -X.
        device = SimulatedPantherBase(clock, x0=1.0, y0=2.0, yaw0=math.pi / 2.0)
        _, _, _, run_move = make_plugin(device)
        _, (_, status, result, _) = run_move({"x": 0.5, "y": 0.3, "yaw_deg": 0.0})
        self.assertEqual(status, "completed")
        self.assertAlmostEqual(device.x, 1.0 - 0.3, delta=0.03)
        self.assertAlmostEqual(device.y, 2.0 + 0.5, delta=0.03)
        self.assertLessEqual(result["error"]["position_m"], 0.03)

    def test_pure_rotation_including_pi_wraparound_and_combined_move(self):
        # Start near +170 deg and turn +30 deg across the +180/-180 wrap boundary.
        clock = FakeClock()
        device = SimulatedPantherBase(clock, yaw0=math.radians(170.0))
        _, _, _, run_move = make_plugin(device)
        _, (_, status, result, _) = run_move({"x": 0.0, "y": 0.0, "yaw_deg": 30.0, "speed": "normal"})
        self.assertEqual(status, "completed")
        self.assertAlmostEqual(result["actual"]["yaw_deg"], 30.0, delta=2.0)
        self.assertLessEqual(abs(result["error"]["yaw_deg"]), 2.0)

        # Full -180 deg turn + translation.
        clock2 = FakeClock()
        device2 = SimulatedPantherBase(clock2)
        _, _, _, run_move2 = make_plugin(device2)
        _, (_, status2, result2, _) = run_move2({"x": 0.5, "y": 0.4, "yaw_deg": -180.0, "speed": "fast"})
        self.assertEqual(status2, "completed")
        self.assertLessEqual(result2["error"]["position_m"], 0.03)
        self.assertLessEqual(abs(result2["error"]["yaw_deg"]), 2.0)

    def test_speed_caps_are_never_exceeded(self):
        for tier, (lin_cap, ang_cap_deg) in (
            ("slow", (0.15, 15.0)),
            ("normal", (0.30, 30.0)),
            ("fast", (0.50, 45.0)),
        ):
            with self.subTest(tier=tier):
                clock = FakeClock()
                device = SimulatedPantherBase(clock)
                _, _, _, run_move = make_plugin(device)
                _, (_, status, _, _) = run_move({"x": 1.2, "y": 0.4, "yaw_deg": 90.0, "speed": tier})
                self.assertEqual(status, "completed")
                max_lin = max(math.hypot(vx, vy) for vx, vy, _ in device.commands)
                max_ang = max(abs(wz) for _, _, wz in device.commands)
                self.assertLessEqual(max_lin, lin_cap + 1e-6)
                self.assertLessEqual(max_ang, math.radians(ang_cap_deg) + 1e-6)

    def test_coasting_triggers_correction_pass_and_converges(self):
        clock = FakeClock()
        device = SimulatedPantherBase(clock, coast_ticks=6)
        _, _, _, run_move = make_plugin(device)
        _, (_, status, result, _) = run_move({"x": 0.6, "y": 0.0, "yaw_deg": 45.0, "speed": "fast"})
        self.assertEqual(status, "completed")
        self.assertLessEqual(result["error"]["position_m"], 0.03)
        self.assertLessEqual(abs(result["error"]["yaw_deg"]), 2.0)

    def test_shipped_default_stop_publish_duration_holds_for_1s(self):
        clock = FakeClock()
        device = SimulatedPantherBase(clock)
        device._cfg["plugins"]["base_drive"]["stop_publish_duration_s"] = 1.0
        completions = []
        done = threading.Event()
        plugin = LocoRelativeMovePlugin(
            device,
            {"enabled": True, "stop_publish_duration_s": 1.0, "response_barrier_s": 0.5},
            notify=lambda aid, st, res, tool: (completions.append((aid, st, res, tool)), done.set()),
            clock=device.clock.monotonic,
            sleep=device.step_sleep,
        )
        device._loco_relative_move = plugin
        reply = plugin.dispatch("move", {"x": 0.2})
        plugin.response_sent(reply["action_id"])
        self.assertTrue(done.wait(5.0))
        _, status, result, _ = completions[-1]
        self.assertEqual(status, "completed")
        self.assertTrue(result["stop_confirmed"])
        # At 20 Hz over the shipped 1.0 s stop hold, at least 20 matched zeros are published.
        self.assertGreaterEqual(result["zero_commands_sent"], 20)
        self.assertEqual(device.commands[-20:], [(0.0, 0.0, 0.0)] * 20)

    def test_10hz_odom_with_20hz_control_loop_converges_cleanly(self):
        clock = FakeClock()
        device = SimulatedPantherBase(clock)
        real_step_sleep = device.step_sleep
        ticks = {"n": 0}

        def half_rate_odom_sleep(seconds: float) -> None:
            ticks["n"] += 1
            device.odom_frozen = (ticks["n"] % 2 == 1)
            real_step_sleep(seconds)

        device.step_sleep = half_rate_odom_sleep
        _, _, _, run_move = make_plugin(device)
        _, (_, status, result, _) = run_move({"x": 0.5, "y": -0.3, "yaw_deg": 60.0})
        self.assertEqual(status, "completed")
        self.assertLessEqual(result["error"]["position_m"], 0.03)
        self.assertLessEqual(abs(result["error"]["yaw_deg"]), 2.0)


class SafetyAndOdomFaultTest(unittest.TestCase):
    def test_preflight_rejects_missing_or_stale_odom(self):
        clock = FakeClock()
        device = SimulatedPantherBase(clock)
        plugin, _, _, _ = make_plugin(device)

        device.odom_available = False
        with self.assertRaisesRegex(RuntimeError, "no /odom"):
            plugin.dispatch("move", {"x": 0.5})

        device.odom_available = True
        clock.advance(1.0)  # stale (> 0.5s)
        with self.assertRaisesRegex(RuntimeError, "stale"):
            plugin.dispatch("move", {"x": 0.5})

    def test_midrun_odom_dropout_aborts_and_confirms_zero_stop(self):
        clock = FakeClock()
        device = SimulatedPantherBase(clock)

        def freeze_after_5(count, _cmd):
            if count == 5:
                device.odom_frozen = True

        device.on_command_hook = freeze_after_5
        plugin, _, _, run_move = make_plugin(device)
        _, (_, status, result, _) = run_move({"x": 1.0})
        self.assertEqual(status, "error")
        self.assertEqual(result["reason"], "odom_stale")
        self.assertTrue(result["stop_confirmed"])
        self.assertEqual(device.commands[-5:], [(0.0, 0.0, 0.0)] * 5)
        self.assertFalse(plugin.is_active())

    def test_midrun_odom_segment_change_aborts_immediately(self):
        clock = FakeClock()
        device = SimulatedPantherBase(clock)

        def flip_segment(count, _cmd):
            if count == 4:
                device.segment = "seg-restarted"

        device.on_command_hook = flip_segment
        _, _, _, run_move = make_plugin(device)
        _, (_, status, result, _) = run_move({"x": 1.0})
        self.assertEqual(status, "error")
        self.assertEqual(result["reason"], "odom_segment_changed")
        self.assertTrue(result["stop_confirmed"])

    def test_midrun_odom_jump_aborts_immediately(self):
        clock = FakeClock()
        device = SimulatedPantherBase(clock)

        def inject_jump(count, _cmd):
            if count == 4:
                device.x += 0.6  # exceeds dt-scaled jump bound (0.0875 m at 20 Hz / 0.125 m at 10 Hz)

        device.on_command_hook = inject_jump
        _, _, _, run_move = make_plugin(device)
        _, (_, status, result, _) = run_move({"x": 1.0})
        self.assertEqual(status, "error")
        self.assertEqual(result["reason"], "odom_jump")
        self.assertTrue(result["stop_confirmed"])

    def test_stall_watchdog_aborts_when_robot_does_not_move(self):
        clock = FakeClock()
        device = SimulatedPantherBase(clock, stuck=True)
        _, _, _, run_move = make_plugin(device, {"stall_timeout_s": 0.5})
        _, (_, status, result, _) = run_move({"x": 1.0})
        self.assertEqual(status, "error")
        self.assertEqual(result["reason"], "stalled")
        self.assertTrue(result["stop_confirmed"])

    def test_stall_timeout_scales_by_speed_tier_to_bound_blind_push(self):
        clock = FakeClock()
        device = SimulatedPantherBase(clock)
        plugin, _, _, _ = make_plugin(device, {"stall_timeout_s": 2.0, "max_stall_travel_m": 0.40})
        slow_s = plugin._linear_stall_timeout_s(0.15)
        normal_s = plugin._linear_stall_timeout_s(0.30)
        fast_s = plugin._linear_stall_timeout_s(0.50)
        self.assertAlmostEqual(slow_s, 2.0)
        self.assertAlmostEqual(normal_s, 0.40 / 0.30, places=3)
        self.assertAlmostEqual(fast_s, 0.80, places=3)
        # Worst-case commanded travel across every tier stays <= 0.40 m.
        self.assertLessEqual(0.15 * slow_s, 0.40 + 1e-6)
        self.assertLessEqual(0.30 * normal_s, 0.40 + 1e-6)
        self.assertLessEqual(0.50 * fast_s, 0.40 + 1e-6)

    def test_total_timeout_watchdog_aborts(self):
        clock = FakeClock()
        # Move extremely slowly so stall resets occasionally, triggering total timeout instead.
        device = SimulatedPantherBase(clock, slip_scale=0.08)
        _, _, _, run_move = make_plugin(
            device,
            {"stall_timeout_s": 20.0, "max_motion_timeout_s": 2.0},
        )
        _, (_, status, result, _) = run_move({"x": 3.0, "speed": "slow"})
        self.assertEqual(status, "error")
        self.assertEqual(result["reason"], "timeout")
        self.assertTrue(result["stop_confirmed"])

    def test_unconfirmed_stop_latches_ownership_until_retry_succeeds(self):
        clock = FakeClock()
        device = SimulatedPantherBase(clock)

        def drop_subscriber(count, _cmd):
            if count == 4:
                device.matched = False

        device.on_command_hook = drop_subscriber
        plugin, _, _, run_move = make_plugin(device, {"stop_match_timeout_s": 0.3})
        _, (_, status, result, _) = run_move({"x": 1.0})
        self.assertEqual(status, "error")
        self.assertEqual(result["reason"], "stop_unconfirmed")
        self.assertFalse(result["stop_confirmed"])
        self.assertTrue(plugin.is_active())

        # Peer cards and new moves (including zero / sub-tolerance no-op calls) are
        # blocked until zero stop is confirmed.
        with self.assertRaisesRegex(RuntimeError, "loco_relative_move owns the chassis"):
            device.base_check_available("base_drive")
        with self.assertRaisesRegex(RuntimeError, "unconfirmed"):
            plugin.dispatch("move", {"x": 0.2})
        with self.assertRaisesRegex(RuntimeError, "unconfirmed"):
            plugin.dispatch("move", {"x": 0.02})
        with self.assertRaisesRegex(RuntimeError, "unconfirmed"):
            plugin.dispatch("move", {"x": 0.0, "y": 0.0, "yaw_deg": 0.0})

        # Subscriber returns -> calling stop_move confirms zero velocity and releases lock.
        device.matched = True
        stop_reply = plugin.dispatch("stop_move", {})
        self.assertEqual(stop_reply["state"], "idle")
        self.assertTrue(stop_reply["stop_confirmed"])
        self.assertFalse(plugin.is_active())
        device.base_check_available("base_drive")  # now allowed

    def test_finally_exception_still_releases_active_and_latches_stop_unconfirmed(self):
        clock = FakeClock()
        device = SimulatedPantherBase(clock)
        plugin, completions, done, _ = make_plugin(device)
        plugin._confirm_zero_stop = Mock(side_effect=RuntimeError("stop clock boom"))

        reply = plugin.dispatch("move", {"x": 0.2})
        plugin.response_sent(reply["action_id"])
        self.assertTrue(done.wait(2.0))
        _, status, result, _ = completions[-1]
        self.assertEqual(status, "error")
        self.assertEqual(result["reason"], "stop_unconfirmed")
        self.assertIn("stop clock boom", result["error_message"])
        self.assertFalse(result["stop_confirmed"])
        # Worker must release _active and latch _stop_unconfirmed so stop() can recover.
        self.assertIsNone(plugin._active)
        self.assertTrue(plugin._stop_unconfirmed)
        self.assertTrue(plugin.is_active())

    def test_odom_tracker_checks_stamp_regression_and_quaternion_validity(self):
        tracker = OdomTracker(
            max_age_s=0.5,
            max_linear_mps=0.50,
            max_angular_rad_s=math.radians(45.0),
            pos_jump_slack_m=0.05,
            yaw_jump_slack_rad=math.radians(5.0),
            jump_speed_factor=1.5,
        )
        snap = {
            "received": 10.0,
            "segment": "s1",
            "stamp_ns": 500_000_000,
            "pose": {"position": [0.0, 0.0, 0.0], "quaternion": yaw_to_quat(0.0)},
        }
        pose = tracker.read(snap, 10.1)
        self.assertEqual(pose.yaw, 0.0)

        regressed = {**snap, "received": 10.15, "stamp_ns": 400_000_000}
        with self.assertRaises(MotionAbort) as ctx:
            tracker.read(regressed, 10.2)
        self.assertEqual(ctx.exception.reason, "odom_stamp_regressed")

        with self.assertRaises(ValueError):
            quat_to_yaw([0.0, 0.0, 0.0, 0.0])

    def test_odom_jump_guard_scales_with_sample_dt(self):
        # At 0.5 m/s cap (factor 1.5, default slack 0.05 m), a 0.30 m displacement over
        # 0.60 s of loop jitter is physically plausible (limit = 0.50 m), whereas
        # a 0.20 m reset over 0.05 s exceeds the 0.0875 m bound.
        tracker = OdomTracker(
            max_age_s=1.0,
            max_linear_mps=0.50,
            max_angular_rad_s=math.radians(45.0),
            pos_jump_slack_m=0.05,
            yaw_jump_slack_rad=math.radians(5.0),
            jump_speed_factor=1.5,
        )
        snap0 = {
            "received": 10.0,
            "segment": "s1",
            "stamp_ns": 1_000_000_000,
            "pose": {"position": [0.0, 0.0, 0.0], "quaternion": yaw_to_quat(0.0)},
        }
        tracker.read(snap0, 10.0)

        snap_jitter = {
            "received": 10.6,
            "segment": "s1",
            "stamp_ns": 1_600_000_000,
            "pose": {"position": [0.30, 0.0, 0.0], "quaternion": yaw_to_quat(0.0)},
        }
        pose = tracker.read(snap_jitter, 10.6)
        self.assertAlmostEqual(pose.x, 0.30)

        snap_jump = {
            "received": 10.65,
            "segment": "s1",
            "stamp_ns": 1_650_000_000,
            "pose": {"position": [0.50, 0.0, 0.0], "quaternion": yaw_to_quat(0.0)},
        }
        with self.assertRaises(MotionAbort) as ctx:
            tracker.read(snap_jump, 10.65)
        self.assertEqual(ctx.exception.reason, "odom_jump")

        # Slow tier (0.15 m/s) uses a tighter jump bound than fast (0.50 m/s):
        # at 10 Hz (dt=0.1 s), 10 cm exceeds slow's 0.0725 m limit.
        slow_tracker = OdomTracker(
            max_age_s=1.0,
            max_linear_mps=0.15,
            max_angular_rad_s=math.radians(15.0),
            pos_jump_slack_m=0.05,
            yaw_jump_slack_rad=math.radians(5.0),
            jump_speed_factor=1.5,
        )
        slow_tracker.read(snap0, 10.0)
        with self.assertRaises(MotionAbort) as ctx_slow:
            slow_tracker.read(
                {
                    "received": 10.1,
                    "segment": "s1",
                    "stamp_ns": 1_100_000_000,
                    "pose": {"position": [0.10, 0.0, 0.0], "quaternion": yaw_to_quat(0.0)},
                },
                10.1,
            )
        self.assertEqual(ctx_slow.exception.reason, "odom_jump")


class ArbitrationCancelAndAcpTest(unittest.TestCase):
    def test_stop_cancels_move_already_waiting_for_chassis_gate(self):
        device = SimulatedPantherBase(FakeClock())
        plugin, completions, _, run_move = make_plugin(device)
        gate = device._base_gate
        waiting = threading.Event()

        class ObservedGate:
            def __enter__(self):
                waiting.set()
                return gate.__enter__()

            def __exit__(self, *args):
                return gate.__exit__(*args)

        device._base_gate = ObservedGate()
        device.relative_move_prepare = Mock(wraps=device.relative_move_prepare)
        with ThreadPoolExecutor(max_workers=1) as pool:
            # The servo holds the gate for a readiness query. An independent
            # stop must veto a move already waiting for its first gate check.
            with gate:
                queued = pool.submit(run_move, {"x": .25})
                self.assertTrue(waiting.wait(2.0))
                self.assertEqual(plugin.dispatch("stop_move", {})["state"], "idle")
            with self.assertRaisesRegex(RuntimeError, "cancelled"):
                queued.result(timeout=2.0)
        device.relative_move_prepare.assert_not_called()
        self.assertFalse(plugin.is_active())
        self.assertEqual(device.commands, [])
        self.assertEqual(completions, [])
        self.assertEqual(run_move({"x": .25})[1][1], "completed")

    def test_stop_during_relative_preflight_blocks_late_motion(self):
        for stop_card in ("base_drive", "loco_relative_move"):
            with self.subTest(stop_card=stop_card):
                device = SimulatedPantherBase(FakeClock())
                plugin, completions, _, run_move = make_plugin(device)
                prepare = device.relative_move_prepare

                def stop_during_prepare():
                    if stop_card == "base_drive":
                        device.drive({"action": "stop"})
                    else:
                        plugin.dispatch("stop_move", {})
                    return prepare()

                device.relative_move_prepare = stop_during_prepare
                with self.assertRaisesRegex(RuntimeError, "cancelled"):
                    run_move({"x": .25})
                self.assertFalse(plugin.is_active())
                self.assertEqual(device.commands, [])
                self.assertEqual(completions, [])
                device.relative_move_prepare = prepare
                self.assertEqual(run_move({"x": .25})[1][1], "completed")

    def test_relative_preflight_keeps_the_servo_route_until_confirmed_zero(self):
        # Teleop fallback is already moving. A newly visible primary reader
        # must not get the servo's stop burst in place of the original reader.
        dev = object.__new__(PantherDevice)
        dev._base_gate, dev._drive_lock = threading.RLock(), threading.Lock()
        dev._cfg = SimulatedPantherBase(FakeClock())._cfg
        dev._drive_action_id = dev._drive_stop_request = None
        dev._node = Mock()
        dev._node.count_subscribers.return_value = 1
        dev._twist_type = lambda: NS(linear=NS(), angular=NS())
        dev._drive_qos = None
        dev._ensure_motion_ready = dev._require_controller = dev._verify_base_cmd_vel_timeout = Mock()
        dev._drive_topic = "/cmd_vel_teleop"
        original = dev._drive_pub = Mock()
        original.get_subscription_count.return_value = 1
        preferred = dev._node.create_publisher.return_value
        preferred.get_subscription_count.return_value = 1
        servo = dev._base_servo = BaseServoPlugin(dev, {"dry_run": False})
        servo._running = servo._reserved = True
        servo._stop_confirmed = False
        self.assertEqual(dev.relative_move_prepare()[0], "/cmd_vel_teleop")
        self.assertEqual(dev.base_route(), "/cmd_vel_teleop")
        original.get_subscription_count.return_value = 0
        with self.assertRaisesRegex(RuntimeError, "cmd_vel_teleop"):
            dev._select_drive_topic(timeout_s=0)
        self.assertIs(dev._drive_pub, original)
        original.get_subscription_count.return_value = 1
        with dev._base_gate, patch("base_servo.time.sleep"):
            servo.pause_for_explicit_command()
        self.assertEqual(original.publish.call_count, 3)
        for call in original.publish.call_args_list:
            msg = call.args[0]
            self.assertEqual((msg.linear.x, msg.linear.y, msg.angular.z), (0., 0., 0.))
        preferred.publish.assert_not_called()
        self.assertEqual(dev.relative_move_prepare()[0], "/cmd_vel")
        self.assertEqual(dev.base_route(), "/cmd_vel")
        self.assertIs(dev._drive_pub, preferred)

    def test_stop_during_servo_handover_never_queues_the_relative_move(self):
        clock = FakeClock()
        device = SimulatedPantherBase(clock)
        plugin, completions, _, run_move = make_plugin(device)
        servo = device._base_servo = BaseServoPlugin(device, {"dry_run": False})
        servo._running = servo._reserved = True
        servo._stop_confirmed = False

        def stop_during_zero(values):
            if not device.servo_output:
                plugin.dispatch("stop_move", {})
            device.servo_output.append(tuple(values))
            return True

        device.servo_publish = stop_during_zero
        with patch("base_servo.time.sleep", clock.advance), self.assertRaisesRegex(RuntimeError, "cancelled"):
            run_move({"x": .25})
        self.assertEqual(device.servo_output, [ZERO] * 3)
        self.assertTrue(servo._paused)
        self.assertFalse(servo._reserved)
        self.assertEqual(device.commands, [])
        self.assertEqual(completions, [])

    def test_route_changed_during_preflight_is_not_used_for_motion(self):
        device = SimulatedPantherBase(FakeClock())
        plugin, completions, _, run_move = make_plugin(device)
        device._drive_topic = "/cmd_vel_teleop"
        with self.assertRaisesRegex(RuntimeError, "topic changed"):
            run_move({"x": .25})
        self.assertFalse(plugin.is_active())
        self.assertEqual(device.commands, [])
        self.assertEqual(completions, [])

    def test_device_route_recheck_precedes_servo_braking_and_motion(self):
        device = SimulatedPantherBase(FakeClock())
        plugin, completions, _, run_move = make_plugin(device)
        servo = device._base_servo = BaseServoPlugin(device, {"dry_run": False})
        servo._running = servo._reserved = True
        servo._stop_confirmed = False
        # The device may derive its route independently of the cached field.
        device.base_route = Mock(return_value="/cmd_vel_teleop")
        with patch("base_servo.time.sleep"), self.assertRaisesRegex(RuntimeError, "topic changed"):
            run_move({"x": .25})
        device.base_route.assert_called_once_with()
        self.assertTrue(servo.owns_chassis)
        self.assertFalse(servo._paused or plugin.is_active())
        self.assertEqual(device.servo_output, [])
        self.assertEqual(device.commands, [])
        self.assertEqual(completions, [])

    def test_chassis_stop_vetoes_handover_before_waiting_for_gate(self):
        device = SimulatedPantherBase(FakeClock())
        plugin, completions, _, run_move = make_plugin(device)
        veto = threading.Event()
        invalidate = plugin.invalidate_preflight

        def invalidate_and_signal():
            invalidate()
            veto.set()

        plugin.invalidate_preflight = invalidate_and_signal
        stop = threading.Thread(target=device.drive, args=({"action": "stop"},))

        def request_stop():
            if stop.ident is None:
                stop.start()
                self.assertTrue(veto.wait(2.0))

        device._base_servo = NS(owns_chassis=False, pause_for_explicit_command=request_stop)
        try:
            with self.assertRaisesRegex(RuntimeError, "cancelled"):
                run_move({"x": .25})
        finally:
            if stop.ident is not None:
                stop.join(2.0)
        self.assertFalse(stop.is_alive())
        device._drive_impl.assert_called_once_with({"action": "stop"})
        self.assertEqual(device.commands, [])
        self.assertEqual(completions, [])

    def test_bidirectional_arbitration_blocks_peers_while_running_and_handles_cancel(self):
        clock = FakeClock()
        device = SimulatedPantherBase(clock)
        entered = threading.Event()
        release = threading.Event()

        def pause_mid_move(count, _cmd):
            if count == 2:
                entered.set()
                release.wait(2.0)

        device.on_command_hook = pause_mid_move
        plugin, completions, done, _ = make_plugin(device)

        reply = plugin.dispatch("move", {"x": 2.0})
        plugin.response_sent(reply["action_id"])
        self.assertTrue(entered.wait(2.0))

        # Every peer card is blocked via _base_gate / base_check_available.
        info = plugin.dispatch("info", {})
        self.assertEqual(info["active_action_id"], reply["action_id"])
        self.assertFalse(info["stop_confirmed"])
        with self.assertRaisesRegex(RuntimeError, "loco_relative_move"):
            device.base_check_available("base_drive")
        with self.assertRaisesRegex(RuntimeError, "loco_relative_move"):
            device.base_check_available("base_servo")
        with self.assertRaisesRegex(RuntimeError, "loco_relative_move"):
            device.base_check_available("controlled_spatial")
        with self.assertRaisesRegex(RuntimeError, "already running"):
            plugin.dispatch("move", {"x": 0.5})
        with self.assertRaisesRegex(RuntimeError, "already running"):
            plugin.dispatch("move", {"x": 0.02})
        with self.assertRaisesRegex(RuntimeError, "already running"):
            plugin.dispatch("move", {"x": 0.0, "y": 0.0, "yaw_deg": 0.0})

        # Mid-motion stop via base_drive.stop cancels cleanly and attributes reason to base_drive.
        release.set()
        stop_reply = device.drive({"action": "stop"})
        self.assertEqual(stop_reply["state"], "idle")
        self.assertTrue(stop_reply["stop_confirmed"])
        self.assertEqual(stop_reply["reason"], "cancelled_by_base_drive")
        self.assertTrue(done.wait(2.0))
        _, status, result, _ = completions[-1]
        self.assertEqual(status, "cancelled")
        self.assertEqual(result["reason"], "cancelled_by_base_drive")
        self.assertTrue(result["stop_confirmed"])
        self.assertFalse(plugin.is_active())

        # Start and info actions report readiness cleanly.
        start_reply = plugin.dispatch("start", {})
        self.assertEqual(start_reply["state"], "ready")
        self.assertTrue(start_reply["odom_ready"])
        info_reply = plugin.dispatch("info", {})
        self.assertEqual(info_reply["state"], "ready")
        self.assertEqual(info_reply["last_result"]["status"], "cancelled")

    def test_peer_owners_block_or_yield_properly(self):
        clock = FakeClock()
        device = SimulatedPantherBase(clock)
        plugin, _, _, _ = make_plugin(device)

        # Active base_drive blocks loco_relative_move.
        device._drive_action_id = "panther_base_123"
        with self.assertRaisesRegex(RuntimeError, "base_drive"):
            plugin.dispatch("move", {"x": 0.5})
        device._drive_action_id = None

        # Active Nav2 blocks loco_relative_move AND does not pause a running base_servo.
        # Explicitly exercise the matched-output path on the simulated device.
        servo = BaseServoPlugin(device, {"dry_run": False})
        device._base_servo = servo
        servo._running = True
        servo._reserved = True
        servo._paused = False
        servo._stop_confirmed = False
        device._controlled_spatial = NS(nav={"action_id": "nav1"})
        with self.assertRaisesRegex(RuntimeError, "Nav2"):
            plugin.dispatch("move", {"x": 0.5})
        self.assertFalse(servo._paused)
        self.assertTrue(servo._reserved)
        self.assertEqual(device.servo_output, [])
        device._controlled_spatial = None

        # Stale /odom or inactive controller refusal must ALSO leave base_servo unpaused.
        device.controller_active = False
        with self.assertRaisesRegex(RuntimeError, "inactive"):
            plugin.dispatch("move", {"x": 0.5})
        self.assertFalse(servo._paused)
        self.assertTrue(servo._reserved)
        self.assertEqual(device.servo_output, [])
        device.controller_active = True

        clock.advance(1.0)  # make /odom stale
        with self.assertRaisesRegex(RuntimeError, "stale"):
            plugin.dispatch("move", {"x": 0.5})
        self.assertFalse(servo._paused)
        self.assertTrue(servo._reserved)
        self.assertEqual(device.servo_output, [])
        device.last_odom_received = clock.monotonic()

        # Active base_servo is paused with confirmed zeros before loco_relative_move starts.
        with patch("base_servo.time.sleep", clock.advance):
            _, (_, status, _, _) = make_plugin(device)[3]({"x": 0.2})
        self.assertEqual(status, "completed")
        self.assertTrue(servo._paused)
        self.assertFalse(servo._reserved)
        self.assertEqual(device.servo_output[-3:], [ZERO] * 3)

    def test_start_routes_through_relative_move_prepare(self):
        clock = FakeClock()
        device = SimulatedPantherBase(clock)
        plugin, _, _, _ = make_plugin(device)
        device._ensure_motion_ready.side_effect = RuntimeError("motion rejected: fresh joint and hardware state are required")
        with self.assertRaisesRegex(RuntimeError, "motion rejected"):
            plugin.dispatch("start", {})

    def test_acp_completion_waits_for_response_sent_barrier(self):
        clock = FakeClock()
        device = SimulatedPantherBase(clock)
        plugin, completions, done, _ = make_plugin(
            device,
            {"response_barrier_s": 2.0},
            auto_release_response=False,
        )
        reply = plugin.dispatch("move", {"x": 0.2})
        # An unmarked plain str must NOT release the completion barrier.
        plugin.response_sent(str(reply["action_id"]))
        # Even after the fast simulated move finishes, ACP notify waits for AdmittedAction.
        self.assertFalse(done.wait(0.15))
        self.assertEqual(completions, [])
        plugin.response_sent(reply["action_id"])
        self.assertTrue(done.wait(2.0))
        self.assertEqual(completions[-1][1], "completed")

    def test_device_on_odom_updates_snapshot_and_rotates_segment(self):
        dev = object.__new__(PantherDevice)
        dev._lock = threading.RLock()
        dev._cache = {}
        dev._odom_window = []
        dev._odom_vendor_ms = None
        dev._odom_vendor_meta = {}
        dev._odom_latest = None
        dev._odom_segment = "initial-seg"
        dev._odom_last_stamp = 0
        dev._odom_frames = None

        def make_odom_msg(sec: int, x: float, frame_id: str = "odom"):
            return NS(
                header=NS(stamp=NS(sec=sec, nanosec=0), frame_id=frame_id),
                child_frame_id="base_link",
                pose=NS(
                    pose=NS(
                        position=NS(x=x, y=0.0, z=0.0),
                        orientation=NS(x=0.0, y=0.0, z=0.0, w=1.0),
                    ),
                    covariance=[0.0] * 36,
                ),
                twist=NS(twist=NS(linear=NS(x=0.1, y=0.0, z=0.0), angular=NS(x=0.0, y=0.0, z=0.0))),
            )

        dev._on_odom(make_odom_msg(10, 0.5))
        snap1 = dev.odom_snapshot()
        self.assertIsNotNone(snap1)
        self.assertEqual(snap1["pose"]["position"][0], 0.5)
        seg1 = snap1["segment"]

        # Normal monotonic advance keeps segment.
        dev._on_odom(make_odom_msg(11, 0.6))
        snap2 = dev.odom_snapshot()
        self.assertEqual(snap2["segment"], seg1)

        # Timestamp regression rotates _odom_segment.
        dev._on_odom(make_odom_msg(9, 0.6))
        snap3 = dev.odom_snapshot()
        self.assertNotEqual(snap3["segment"], seg1)

    def test_close_cancels_midflight_move_and_blocks_new_moves(self):
        clock = FakeClock()
        device = SimulatedPantherBase(clock)
        entered = threading.Event()
        release = threading.Event()

        def pause_mid_move(count, _cmd):
            if count == 2:
                entered.set()
                release.wait(2.0)

        device.on_command_hook = pause_mid_move
        plugin, completions, done, _ = make_plugin(device)

        reply = plugin.dispatch("move", {"x": 2.0})
        plugin.response_sent(reply["action_id"])
        self.assertTrue(entered.wait(2.0))

        release.set()
        plugin.close()
        self.assertTrue(done.wait(2.0))
        _, status, result, _ = completions[-1]
        self.assertEqual(status, "cancelled")
        self.assertEqual(result["reason"], "driver_shutdown")
        self.assertTrue(result["stop_confirmed"])
        self.assertFalse(plugin.is_active())

        with self.assertRaisesRegex(RuntimeError, "shutting down"):
            plugin.dispatch("move", {"x": 0.5})

    def test_unconfirmed_servo_pause_refuses_move_without_starting_worker(self):
        clock = FakeClock()
        device = SimulatedPantherBase(clock)
        plugin, completions, _, _ = make_plugin(device)
        servo = BaseServoPlugin(device, {})
        device._base_servo = servo
        servo._running = True
        servo._reserved = True
        servo._stop_confirmed = False
        device.matched = True  # prepare passes, then servo zero-publish fails to match
        servo.pause_for_explicit_command = Mock(
            side_effect=RuntimeError("base_servo stop is unconfirmed; explicit motion refused")
        )

        with self.assertRaisesRegex(RuntimeError, "unconfirmed"):
            plugin.dispatch("move", {"x": 0.5})
        self.assertIsNone(plugin._active)
        self.assertFalse(plugin.is_active())
        self.assertEqual(device.commands, [])
        self.assertEqual(completions, [])

    def test_real_panther_device_relative_move_prepare_and_publish(self):
        class FakeTwist:
            def __init__(self):
                self.linear = NS(x=0.0, y=0.0, z=0.0)
                self.angular = NS(x=0.0, y=0.0, z=0.0)

        class FakePublisher:
            def __init__(self):
                self.matched_count = 1
                self.sent = []

            def get_subscription_count(self):
                return self.matched_count

            def publish(self, msg):
                self.sent.append((msg.linear.x, msg.linear.y, msg.angular.z))

        dev = object.__new__(PantherDevice)
        dev._lock = threading.RLock()
        dev._drive_lock = threading.Lock()
        dev._cache = {}
        dev._closed = False
        dev._twist_type = FakeTwist
        pub = FakePublisher()
        dev._drive_pub = pub
        dev._ensure_motion_ready = Mock()
        dev._require_controller = Mock()
        dev._verify_base_cmd_vel_timeout = Mock()
        dev._select_drive_topic = Mock(return_value=("/cmd_vel", {"/cmd_vel": 1}))

        # relative_move_prepare delegates to readiness, controller, cmd_vel_timeout, and topic selection.
        self.assertEqual(dev.relative_move_prepare(), ("/cmd_vel", {"/cmd_vel": 1}))
        dev._ensure_motion_ready.assert_called_once()
        dev._require_controller.assert_called_once_with("movebase3_drive_controller")
        dev._verify_base_cmd_vel_timeout.assert_called_once_with("loco_relative_move")

        # Active fresh controller + matched publisher publishes Twist and returns True
        # through the shared _publish_base_twist path for both relative_move and base_servo.
        dev._put("controllers", {"movebase3_drive_controller": "active"})
        self.assertTrue(dev.relative_move_publish(0.2, -0.1, 0.3))
        self.assertEqual(pub.sent[-1], (0.2, -0.1, 0.3))
        self.assertTrue(dev.servo_publish((0.1, -0.2, 0.0, 0.0, 0.0, 0.4)))
        self.assertEqual(pub.sent[-1], (0.1, -0.2, 0.4))

        # Inactive controller blocks non-zero commands.
        dev._put("controllers", {"movebase3_drive_controller": "inactive"})
        with self.assertRaisesRegex(RuntimeError, "stale or inactive"):
            dev.relative_move_publish(0.1, 0.0, 0.0)
        # Zero velocity still publishes when controller is inactive so stops are never blocked.
        self.assertTrue(dev.relative_move_publish(0.0, 0.0, 0.0))
        self.assertEqual(pub.sent[-1], (0.0, 0.0, 0.0))

        # Lost subscriber blocks non-zero velocity and returns False for zero velocity.
        dev._put("controllers", {"movebase3_drive_controller": "active"})
        pub.matched_count = 0
        with self.assertRaisesRegex(RuntimeError, "disappeared or device is closing"):
            dev.relative_move_publish(0.1, 0.0, 0.0)
        self.assertFalse(dev.relative_move_publish(0.0, 0.0, 0.0))

        # Closing device blocks non-zero velocity while still permitting zero-velocity stop.
        pub.matched_count = 1
        dev._closed = True
        with self.assertRaisesRegex(RuntimeError, "disappeared or device is closing"):
            dev.relative_move_publish(0.1, 0.0, 0.0)
        self.assertTrue(dev.relative_move_publish(0.0, 0.0, 0.0))
        self.assertEqual(pub.sent[-1], (0.0, 0.0, 0.0))


if __name__ == "__main__":
    unittest.main()
