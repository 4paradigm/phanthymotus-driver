"""Offline unit tests for EngineAI T800 `loco_servo` (`control/velocity`)."""
from __future__ import annotations

import sys
import threading
import time
import unittest
from pathlib import Path

T800_DIR = Path(__file__).resolve().parents[1]
REPO_ROOT = T800_DIR.parents[1]
for candidate in (str(T800_DIR), str(REPO_ROOT)):
    if candidate not in sys.path:
        sys.path.insert(0, candidate)

from common.control import parse_descriptor
import loco_servo


class FakeClock:
    def __init__(self, now: float = 100.0):
        self.now = float(now)

    def __call__(self) -> float:
        return self.now

    def advance(self, dt: float) -> None:
        self.now += float(dt)


class StrictInterruptGroup:

    def __init__(self, blockers: list[str] | None = None):
        self.blockers = list(blockers or [])

    def blocking_outputs(self, *, exclude=()) -> list[str]:
        return [name for name in self.blockers if name not in exclude]


def make_cmd(
    values,
    *,
    ts: float,
    obs_ts: float | None = None,
    seq: int = 1,
    source: str = "navi",
    descriptor: dict | None = None,
    ttl_ms: int = 300,
) -> dict:
    stamp_ms = int(ts * 1000)
    obs_stamp_ms = stamp_ms if obs_ts is None else int(obs_ts * 1000)
    cmd = {
        "schema": "motus.control/1",
        "mode": "twist",
        "dof": 6,
        "values": [float(v) for v in values],
        "stamp_ms": stamp_ms,
        "obs_stamp_ms": obs_stamp_ms,
        "seq": seq,
        "source": source,
        "priority": 50,
        "ttl_ms": ttl_ms,
    }
    if descriptor is not None:
        cmd["descriptor"] = descriptor
    return cmd


class TestT800LocoServoDescriptor(unittest.TestCase):
    def test_descriptor_parses_and_derives_step_limits_from_si_accel(self):
        raw = loco_servo.build_descriptor(expected_hz=10.0)
        desc = parse_descriptor(raw)
        self.assertEqual(desc.mode, "twist")
        self.assertEqual(desc.dof, 6)
        self.assertEqual(raw["joint_names"], ["vx", "vy", "vz", "wx", "wy", "wz"])
        self.assertTrue(raw["limits"]["zero_immediate"])
        # Floored at standstill deadband per README_dev.md § limits.min_magnitude;
        # unmeasured lateral vy is pinned to 0.0 (PINNED_ACCEL).
        self.assertAlmostEqual(raw["limits"]["max_delta_per_step"][0], loco_servo.DEFAULT_MIN_VX)
        self.assertAlmostEqual(raw["limits"]["lower"][1], 0.0)
        self.assertAlmostEqual(raw["limits"]["upper"][1], 0.0)
        self.assertAlmostEqual(raw["limits"]["max_delta_per_step"][1], loco_servo.PINNED_ACCEL)
        self.assertAlmostEqual(raw["limits"]["max_delta_per_step"][5], loco_servo.DEFAULT_MIN_WZ)
        self.assertEqual(raw["footprint"]["shape"], "box")
        self.assertEqual(raw["footprint"]["half_width"], loco_servo.FOOTPRINT_HALF_WIDTH_M)

    def test_hard_control_limits_cap_plugin_velocity_bounds(self):
        plugin = loco_servo.T800LocoServoPlugin(
            {
                "control": {"max_vx": 0.5, "max_vy": 0.2, "max_vyaw": 0.8},
                "plugins": {
                    "loco_servo": {
                        "max_vx_forward": 1.2,
                        "max_vx_backward": 1.0,
                        "max_vy": 0.5,
                        "max_wz": 1.5,
                    }
                },
            },
            "t800",
            None,
        )
        limits = plugin.dispatch("info", {})["control_interface"]["limits"]
        self.assertEqual(limits["upper"][0], 0.5)
        self.assertEqual(limits["lower"][0], -0.5)
        self.assertEqual(limits["upper"][1], 0.2)
        self.assertEqual(limits["upper"][5], 0.8)


class TestT800LocoServoPlugin(unittest.TestCase):
    def setUp(self):
        self.clock = FakeClock(1000.0)
        self.motion_state = {"motion": "rl_basic", "age_sec": 0.05, "stale": False}
        self.published: list[tuple[float, float, float]] = []
        self.publish_error: Exception | None = None

    def _publish(self, vx: float, vy: float, wz: float) -> None:
        if self.publish_error is not None:
            raise self.publish_error
        self.published.append((vx, vy, wz))

    def _make_plugin(self, plugin_cfg: dict | None = None, *, blockers: list[str] | None = None):
        cfg = {
            "control": {"velocity_rate_hz": 50.0, "max_vx": 2.0, "max_vy": 1.0, "max_vyaw": 2.0},
            "topics": {"body_velocity": "/motion/body_vel_cmd"},
            "plugins": {"loco_servo": plugin_cfg or {}},
        }
        plugin = loco_servo.T800LocoServoPlugin(
            cfg,
            "t800",
            None,
            motion_reader=lambda: dict(self.motion_state),
            velocity_publisher=self._publish,
            clock=self.clock,
        )
        if blockers is not None:
            plugin.set_interrupt_group(StrictInterruptGroup(blockers))
        self.addCleanup(plugin.stop)
        return plugin

    def test_tool_schema_and_lifecycle_contract(self):
        plugin = self._make_plugin()
        tool = plugin.get_tool()
        self.assertEqual(tool["name"], "loco_servo")
        self.assertEqual(tool["type"], "actuator")
        self.assertEqual(tool["topic_in"][0]["format"], "control/velocity")
        self.assertTrue(tool["inputSchema"]["x-is-dangerous"])
        self.assertEqual(tool["inputSchema"]["x-hooks"]["on_interrupt_motion"]["action"], "pause")
        self.assertIn("configSchema", tool)
        # P1-3: model surface only exposes pause/resume; safety switches stay in configSchema.
        self.assertEqual(set(tool["inputSchema"]["x-action-params"].keys()), {"pause", "resume"})
        self.assertNotIn("config", tool["inputSchema"]["properties"]["action"]["enum"])
        for switch in ("dry_run", "rotate_only", "require_standing"):
            self.assertNotIn(switch, tool["inputSchema"]["properties"])

        # Missing input_topic is rejected
        err = plugin.dispatch("start", {})
        self.assertEqual(err["state"], "error")

        # Valid start returns state="ready" and control_interface
        started = plugin.dispatch("start", {"input_topic": "/actucore/navi/cmd"})
        self.assertEqual(started["state"], "ready")
        self.assertEqual(started["stream_state"], "running")
        self.assertTrue(started["dry_run"])
        self.assertEqual(started["control_interface"]["control_interface"], "motus.control/1")
        self.assertTrue(started["control_interface"].get("dry_run"))

        # Stop returns state="idle"
        stopped = plugin.dispatch("stop", {})
        self.assertEqual(stopped["state"], "idle")

    def test_dry_run_default_never_publishes_to_robot(self):
        plugin = self._make_plugin({"dry_run": True})
        # Dry-run observer must not claim exclusive output or preempt sibling servos.
        self.assertFalse(plugin.needs_exclusive_output("start", {}))
        self.assertFalse(plugin.needs_exclusive_output("resume", {}))
        self.assertTrue(plugin.needs_exclusive_output("start", {"dry_run": False}))
        self.assertTrue(plugin.needs_exclusive_output("config", {"dry_run": False}))
        started = plugin.dispatch("start", {"input_topic": "/actucore/navi/cmd"})
        desc = started["control_interface"]
        plugin.handle_command(make_cmd([0.2, 0.0, 0.0, 0.0, 0.0, 0.0], ts=self.clock(), descriptor=desc))
        info = plugin.dispatch("info", {})
        self.assertEqual(info["applied"], 1)
        self.assertEqual(self.published, [])
        self.assertFalse(plugin.output_reserved())

    def test_live_motion_publishes_and_zero_immediate_brakes(self):
        plugin = self._make_plugin({"dry_run": False, "publish_rate_hz": 50.0})
        started = plugin.dispatch("start", {"input_topic": "/actucore/navi/cmd"})
        desc = started["control_interface"]
        self.assertTrue(plugin.output_reserved())

        # Step up to 0.30 m/s over two commands
        plugin.handle_command(make_cmd([0.15, 0.0, 0.0, 0.0, 0.0, 0.0], ts=self.clock(), seq=1, descriptor=desc))
        self.clock.advance(0.1)
        plugin.handle_command(make_cmd([0.30, 0.0, 0.0, 0.0, 0.0, 0.0], ts=self.clock(), seq=2))
        self.assertTrue(any(abs(vx - 0.30) < 1e-6 for vx, _, _ in self.published))

        # Single zero command must brake immediately (bypassing slew clamp)
        self.clock.advance(0.1)
        plugin.handle_command(make_cmd([0.0, 0.0, 0.0, 0.0, 0.0, 0.0], ts=self.clock(), seq=3))
        self.assertEqual(self.published[-1], (0.0, 0.0, 0.0))
        self.assertFalse(plugin.motion_active())

    def test_rotate_only_pins_linear_axes_in_descriptor(self):
        plugin = self._make_plugin({"dry_run": False, "rotate_only": True})
        started = plugin.dispatch("start", {"input_topic": "/actucore/navi/cmd"})
        desc = started["control_interface"]
        self.assertEqual(desc["limits"]["lower"][0], 0.0)
        self.assertEqual(desc["limits"]["upper"][0], 0.0)
        self.assertEqual(desc["limits"]["lower"][1], 0.0)
        self.assertEqual(desc["limits"]["upper"][1], 0.0)

        # Non-zero translation is rejected by ControlSink rather than silently zeroed.
        plugin.handle_command(make_cmd([0.20, 0.0, 0.0, 0.0, 0.0, 0.50], ts=self.clock(), seq=1, descriptor=desc))
        self.assertEqual(self.published, [])
        self.assertEqual(plugin.dispatch("info", {})["last"]["verdict"], "REJECTED")

        # Pure yaw command passes cleanly.
        self.clock.advance(0.05)
        plugin.handle_command(make_cmd([0.0, 0.0, 0.0, 0.0, 0.0, 0.50], ts=self.clock(), seq=2, descriptor=desc))
        self.assertEqual(self.published[-1], (0.0, 0.0, 0.50))

        # Explicit zero-velocity stop must be recorded in info().last.
        self.clock.advance(0.05)
        plugin.handle_command(make_cmd([0.0, 0.0, 0.0, 0.0, 0.0, 0.0], ts=self.clock(), seq=3, descriptor=desc))
        self.assertEqual(self.published[-1], (0.0, 0.0, 0.0))
        self.assertEqual(plugin.dispatch("info", {})["last"]["verdict"], "APPLIED")

        info = plugin.dispatch("info", {})
        # In rotate_only mode, moving yaw floor lifts to standstill min_wz (0.50),
        # and ControlSink's own descriptor is reconfigured in lockstep.
        self.assertAlmostEqual(info["control_interface"]["limits"]["min_magnitude_moving"][5], 0.50)
        self.assertIs(plugin._sink.descriptor, plugin._descriptor)
        plugin.dispatch("config", {"rotate_only": False})
        self.assertAlmostEqual(
            plugin.dispatch("info", {})["control_interface"]["limits"]["min_magnitude_moving"][5],
            0.0,
        )
        self.assertIs(plugin._sink.descriptor, plugin._descriptor)

    def test_posture_gate_refuses_non_walk_and_brakes_mid_motion(self):
        plugin = self._make_plugin({"dry_run": False, "require_standing": True})
        started = plugin.dispatch("start", {"input_topic": "/actucore/navi/cmd"})
        desc = started["control_interface"]

        # Valid walk state moves
        plugin.handle_command(make_cmd([0.15, 0.0, 0.0, 0.0, 0.0, 0.0], ts=self.clock(), seq=1, descriptor=desc))
        self.assertEqual(self.published[-1], (0.15, 0.0, 0.0))

        # Robot leaves walk state mid-motion -> immediate brake + refusal
        self.motion_state = {"motion": "pd_stand", "age_sec": 0.05, "stale": False}
        self.clock.advance(0.1)
        plugin.handle_command(make_cmd([0.15, 0.0, 0.0, 0.0, 0.0, 0.0], ts=self.clock(), seq=2))
        self.assertEqual(self.published[-1], (0.0, 0.0, 0.0))
        info = plugin.dispatch("info", {})
        self.assertEqual(info["refused"], 1)
        self.assertIn("pd_stand", info["posture_problem"])

    def test_watchdog_hold_brakes_and_allows_clean_resume(self):
        plugin = self._make_plugin({"dry_run": False})
        started = plugin.dispatch("start", {"input_topic": "/actucore/navi/cmd"})
        desc = started["control_interface"]

        plugin.handle_command(make_cmd([0.15, 0.0, 0.0, 0.0, 0.0, 0.0], ts=self.clock(), seq=1, descriptor=desc))
        self.assertEqual(self.published[-1], (0.15, 0.0, 0.0))

        # Advance past 300ms watchdog and tick
        self.clock.advance(0.4)
        plugin._tick()
        self.assertEqual(self.published[-1], (0.0, 0.0, 0.0))
        self.assertFalse(plugin.motion_active())

        # Fresh valid command resumes cleanly
        self.clock.advance(0.05)
        plugin.handle_command(make_cmd([0.15, 0.0, 0.0, 0.0, 0.0, 0.0], ts=self.clock(), seq=2))
        self.assertEqual(self.published[-1], (0.15, 0.0, 0.0))

    def test_switching_live_to_dry_run_brakes_first(self):
        plugin = self._make_plugin({"dry_run": False})
        started = plugin.dispatch("start", {"input_topic": "/actucore/navi/cmd"})
        desc = started["control_interface"]
        plugin.handle_command(make_cmd([0.15, 0.0, 0.0, 0.0, 0.0, 0.0], ts=self.clock(), seq=1, descriptor=desc))
        self.assertEqual(self.published[-1], (0.15, 0.0, 0.0))

        res = plugin.dispatch("config", {"dry_run": True})
        self.assertTrue(res["ok"])
        self.assertTrue(res["dry_run"])
        self.assertEqual(self.published[-1], (0.0, 0.0, 0.0))

        # Non-boolean toggle is rejected
        bad = plugin.dispatch("config", {"dry_run": "no"})
        self.assertFalse(bad["ok"])
        self.assertEqual(bad["code"], "INVALID_ARGUMENT")

    def test_arbitration_blocks_live_start_and_config_when_loco_active(self):
        plugin = self._make_plugin({"dry_run": False}, blockers=["locomotion"])
        blocked = plugin.dispatch("start", {"input_topic": "/actucore/navi/cmd"})
        self.assertEqual(blocked["state"], "error")
        self.assertEqual(blocked["blocking_outputs"], ["locomotion"])

        # Dry-run start is allowed even when another motion output is active,
        # but enabling live mode while blocked is rejected.
        plugin_dry = self._make_plugin({"dry_run": True}, blockers=["locomotion"])
        ok = plugin_dry.dispatch("start", {"input_topic": "/actucore/navi/cmd"})
        self.assertEqual(ok["state"], "ready")
        denied = plugin_dry.dispatch("config", {"dry_run": False})
        self.assertFalse(denied["ok"])
        self.assertEqual(denied["blocking_outputs"], ["locomotion"])

    def test_zero_release_failure_stays_fail_closed_until_retry_succeeds(self):
        plugin = self._make_plugin({"dry_run": False})
        started = plugin.dispatch("start", {"input_topic": "/actucore/navi/cmd"})
        desc = started["control_interface"]
        plugin.handle_command(make_cmd([0.15, 0.0, 0.0, 0.0, 0.0, 0.0], ts=self.clock(), seq=1, descriptor=desc))

        self.publish_error = RuntimeError("dds write failed")
        halted = plugin.halt()
        self.assertEqual(halted["state"], "error")
        self.assertTrue(halted["release_failed"])
        self.assertTrue(plugin.output_reserved())

        # Cannot resume while release_failed
        resumed = plugin.dispatch("resume", {})
        self.assertEqual(resumed["state"], "error")
        self.assertTrue(resumed["release_failed"])

        # Retry stop after publisher recovers clears gate
        self.publish_error = None
        stopped = plugin.dispatch("stop", {})
        self.assertEqual(stopped["state"], "idle")
        self.assertFalse(plugin.output_reserved())
        self.assertEqual(self.published[-1], (0.0, 0.0, 0.0))

    def test_enabling_rotate_only_mid_motion_immediately_brakes_and_clears_repeat_cache(self):
        plugin = self._make_plugin({"dry_run": False, "publish_rate_hz": 50.0})
        started = plugin.dispatch("start", {"input_topic": "/actucore/navi/cmd"})
        desc = started["control_interface"]
        plugin.handle_command(make_cmd([0.15, 0.0, 0.0, 0.0, 0.0, 0.0], ts=self.clock(), seq=1, descriptor=desc))
        self.assertEqual(self.published[-1], (0.15, 0.0, 0.0))

        # Tightening rotate_only must brake immediately and clear _live_twist so the
        # 50Hz repeat thread never republishes the stale translation command.
        res = plugin.dispatch("config", {"rotate_only": True})
        self.assertTrue(res["ok"])
        self.assertEqual(self.published[-1], (0.0, 0.0, 0.0))
        count_after_brake = len(self.published)
        time.sleep(0.06)
        self.assertEqual(self.published[count_after_brake:], [])

    def test_dry_run_global_halt_never_publishes_zero_velocity(self):
        plugin = self._make_plugin({"dry_run": True})
        started = plugin.dispatch("start", {"input_topic": "/actucore/navi/cmd"})
        desc = started["control_interface"]
        plugin.handle_command(make_cmd([0.20, 0.0, 0.0, 0.0, 0.0, 0.0], ts=self.clock(), seq=1, descriptor=desc))
        halted = plugin.halt()
        self.assertEqual(halted["state"], "paused")
        self.assertEqual(self.published, [])

    def test_rewiring_topic_stays_blocked_when_zero_brake_fails(self):
        plugin = self._make_plugin({"dry_run": False})
        started = plugin.dispatch("start", {"input_topic": "/actucore/navi/cmd"})
        desc = started["control_interface"]
        plugin.handle_command(make_cmd([0.15, 0.0, 0.0, 0.0, 0.0, 0.0], ts=self.clock(), seq=1, descriptor=desc))
        # Simulate a publish failure during old-session teardown when switching topics.
        plugin._sub_node = object()
        self.publish_error = RuntimeError("dds brake error")
        rewired = plugin.dispatch("start", {"input_topic": "/actucore/navi/cmd_v2"})
        self.assertEqual(rewired["state"], "error")
        self.assertTrue(rewired["release_failed"])
        self.assertFalse(plugin._running)

    def test_real_bundle_dispatch_arbitration_and_live_to_dry_run_config(self):
        import importlib.util
        import types

        fake_rclpy = types.ModuleType("rclpy")
        fake_executors = types.ModuleType("rclpy.executors")
        fake_context = types.ModuleType("rclpy.context")
        fake_executors.MultiThreadedExecutor = object
        fake_context.Context = object
        fake_rclpy.executors = fake_executors
        fake_yaml = types.ModuleType("yaml")
        fake_yaml.safe_load = lambda _v: {}
        injected = {
            "rclpy": fake_rclpy,
            "rclpy.executors": fake_executors,
            "rclpy.context": fake_context,
            "yaml": fake_yaml,
        }
        previous = {k: sys.modules.get(k) for k in injected}
        try:
            for k, mod in injected.items():
                sys.modules.setdefault(k, mod)
            spec = importlib.util.spec_from_file_location("t800_main_real_bundle_test", T800_DIR / "main.py")
            main_mod = importlib.util.module_from_spec(spec)
            spec.loader.exec_module(main_mod)
        finally:
            for k, orig in previous.items():
                if orig is None:
                    sys.modules.pop(k, None)
                else:
                    sys.modules[k] = orig

        # Build a real T800DeviceBundle shell matching upstream/main's MotionInterruptGroup.
        bundle = main_mod.T800DeviceBundle.__new__(main_mod.T800DeviceBundle)
        bundle._motion_events = None
        bundle._motion_gate = threading.Lock()
        loco_active = {"value": True}

        class RealSigInterruptGroup:
            def __init__(self):
                self._callbacks = {}
                self._tickets = {}

            def register(self, name, cb, is_active):
                self._callbacks[name] = (cb, is_active)

            def motion_ticket(self, tool: str):
                return self._tickets.setdefault(tool, object())

            def cancel_pending(self, tool: str):
                self._tickets.pop(tool, None)

            def blocking_outputs(self, *, exclude=()) -> list[str]:
                return [n for n, (_cb, fn) in self._callbacks.items() if n not in exclude and fn()]

        group = RealSigInterruptGroup()
        group.register("locomotion", lambda: {"state": "stopped"}, lambda: loco_active["value"])

        plugin = self._make_plugin({"dry_run": False})
        plugin.set_interrupt_group(group)
        group.register("loco_servo", plugin.halt, plugin.output_reserved)

        class DummyLoco:
            def get_tool(self):
                return {"name": "loco", "type": "actuator", "inputSchema": {"type": "object"}}

            def dispatch(self, action, args):
                return {"state": "called", "action": action}

        bundle._motion_interrupt_group = group
        bundle._streaming_servos = {"loco_servo": plugin}
        bundle._active_plugins = [plugin, DummyLoco()]

        # 1. While locomotion is active, live loco_servo start is blocked!
        blocked = bundle.dispatch("loco_servo", {"action": "start", "input_topic": "/actucore/navi/cmd"})
        self.assertIn("error", blocked)
        self.assertEqual(blocked["blocking_outputs"], ["locomotion"])

        # 2. Once locomotion stops, live loco_servo starts cleanly.
        loco_active["value"] = False
        started = bundle.dispatch("loco_servo", {"action": "start", "input_topic": "/actucore/navi/cmd"})
        self.assertEqual(started["state"], "ready")
        self.assertTrue(plugin.output_reserved())

        # The actual bundle preempts the stream before admitting a move.
        moved = bundle.dispatch("loco", {"action": "move", "vx": 0.2})
        self.assertEqual(moved["state"], "called")
        self.assertTrue(plugin._paused)
        self.assertEqual(self.published[-1], (0.0, 0.0, 0.0))
        bundle.dispatch("loco_servo", {"action": "resume"})
        self.publish_error = RuntimeError("brake failed")
        blocked = bundle.dispatch("loco", {"action": "move", "vx": 0.2})
        self.assertEqual(blocked["blocking_outputs"], ["loco_servo"])
        self.publish_error = None
        bundle.dispatch("loco_servo", {"action": "stop"})
        started = bundle.dispatch("loco_servo", {"action": "start", "input_topic": "/actucore/navi/cmd"})

        # 4. While loco_servo is live, config(dry_run=True) MUST NOT self-block and MUST brake.
        plugin.handle_command(
            make_cmd([0.15, 0.0, 0.0, 0.0, 0.0, 0.0], ts=self.clock(), seq=1, descriptor=started["control_interface"])
        )
        self.assertEqual(self.published[-1], (0.15, 0.0, 0.0))
        to_dry = bundle.dispatch("loco_servo", {"action": "config", "dry_run": True})
        self.assertTrue(to_dry["ok"])
        self.assertTrue(to_dry["dry_run"])
        self.assertEqual(self.published[-1], (0.0, 0.0, 0.0))

    def test_config_cannot_bypass_release_failed_until_zero_release_succeeds(self):
        plugin = self._make_plugin({"dry_run": False})
        started = plugin.dispatch("start", {"input_topic": "/actucore/navi/cmd"})
        desc = started["control_interface"]
        plugin.handle_command(make_cmd([0.15, 0.0, 0.0, 0.0, 0.0, 0.0], ts=self.clock(), seq=1, descriptor=desc))

        # Fail zero-velocity brake during config(dry_run=True) -> must return ok=False, release_failed=True
        self.publish_error = RuntimeError("dds down")
        failed_cfg = plugin.dispatch("config", {"dry_run": True})
        self.assertFalse(failed_cfg["ok"])
        self.assertEqual(failed_cfg["code"], "RELEASE_FAILED")
        self.assertTrue(failed_cfg["release_failed"])

        # Recover DDS: attempting to re-enable live via config(dry_run=False) must stay blocked
        self.publish_error = None
        blocked_live = plugin.dispatch("config", {"dry_run": False})
        self.assertFalse(blocked_live["ok"])
        self.assertEqual(blocked_live["code"], "RELEASE_FAILED")
        self.assertTrue(blocked_live["release_failed"])

        # Direct _apply while _release_failed=True must never publish non-zero
        count_before = len(self.published)
        plugin._apply((0.15, 0.0, 0.0, 0.0, 0.0, 0.0))
        self.assertEqual(len(self.published), count_before)

        # Explicit stop retries zero release and clears the gate
        stopped = plugin.dispatch("stop", {})
        self.assertEqual(stopped["state"], "idle")
        self.assertEqual(self.published[-1], (0.0, 0.0, 0.0))

    def test_paused_servo_config_and_stop_never_publish_zero_to_robot(self):
        plugin = self._make_plugin({"dry_run": False})
        started = plugin.dispatch("start", {"input_topic": "/actucore/navi/cmd"})
        desc = started["control_interface"]
        plugin.handle_command(make_cmd([0.15, 0.0, 0.0, 0.0, 0.0, 0.0], ts=self.clock(), seq=1, descriptor=desc))

        paused = plugin.dispatch("pause", {})
        self.assertEqual(paused["state"], "paused")
        self.assertFalse(plugin.output_reserved())
        self.assertEqual(self.published[-1], (0.0, 0.0, 0.0))

        # After releasing chassis ownership, config tweaks and stop must not touch /motion/body_vel_cmd
        self.published.clear()
        self.assertTrue(plugin.dispatch("config", {"rotate_only": True})["ok"])
        self.assertTrue(plugin.dispatch("config", {"dry_run": True})["ok"])
        self.assertEqual(plugin.dispatch("stop", {})["state"], "idle")
        self.assertEqual(self.published, [])

    def test_repeat_publish_reads_latest_twist_under_pub_lock_no_stale_writeback(self):
        plugin = self._make_plugin({"dry_run": False, "publish_rate_hz": 10.0})
        started = plugin.dispatch("start", {"input_topic": "/actucore/navi/cmd"})
        desc = started["control_interface"]
        plugin.handle_command(make_cmd([0.15, 0.0, 0.0, 0.0, 0.0, 0.0], ts=self.clock(), seq=1, descriptor=desc))
        epoch_before = plugin._live_epoch
        self.clock.advance(0.1)
        plugin.handle_command(make_cmd([0.30, 0.0, 0.0, 0.0, 0.0, 0.0], ts=self.clock(), seq=2))

        # Even if the repeat loop captured the epoch before the 0.30 update,
        # _publish_live_once reads _live_twist inside _pub_lock and only emits 0.30.
        plugin._publish_live_once(epoch_before)
        self.assertEqual(self.published[-1], (0.30, 0.0, 0.0))

    def test_stale_command_across_pause_resume_cannot_execute(self):
        in_posture = threading.Event()
        release_posture = threading.Event()
        hook_active = {"enabled": False}

        def gated_motion_reader():
            if hook_active["enabled"]:
                hook_active["enabled"] = False
                in_posture.set()
                release_posture.wait(timeout=2.0)
            return dict(self.motion_state)

        cfg = {
            "control": {"velocity_rate_hz": 50.0, "max_vx": 2.0, "max_vy": 1.0, "max_vyaw": 2.0},
            "topics": {"body_velocity": "/motion/body_vel_cmd"},
            "plugins": {"loco_servo": {"dry_run": False}},
        }
        plugin = loco_servo.T800LocoServoPlugin(
            cfg, "t800", None,
            motion_reader=gated_motion_reader,
            velocity_publisher=self._publish,
            clock=self.clock,
        )
        self.addCleanup(plugin.stop)
        started = plugin.dispatch("start", {"input_topic": "/actucore/navi/cmd"})
        desc = started["control_interface"]

        hook_active["enabled"] = True
        cmd = make_cmd([0.40, 0.0, 0.0, 0.0, 0.0, 0.0], ts=self.clock(), seq=1, descriptor=desc)
        t = threading.Thread(target=plugin.handle_command, args=(cmd,))
        t.start()
        self.assertTrue(in_posture.wait(timeout=2.0))

        # Pause and resume while the old command is paused inside _posture_problem()
        plugin.dispatch("pause", {})
        plugin.dispatch("resume", {})
        self.published.clear()
        release_posture.set()
        t.join(timeout=2.0)

        # Stale pre-pause command must NOT publish 0.40 after resume!
        self.assertEqual(self.published, [])

    def test_output_reserved_stays_true_while_zero_brake_is_in_flight(self):
        in_brake = threading.Event()
        release_brake = threading.Event()

        def blocking_pub(vx: float, vy: float, wz: float) -> None:
            if vx == 0.0 and vy == 0.0 and wz == 0.0:
                in_brake.set()
                release_brake.wait(timeout=2.0)
                if self.publish_error is not None:
                    raise self.publish_error
            self.published.append((vx, vy, wz))

        cfg = {
            "control": {"velocity_rate_hz": 50.0, "max_vx": 2.0, "max_vy": 1.0, "max_vyaw": 2.0},
            "topics": {"body_velocity": "/motion/body_vel_cmd"},
            "plugins": {"loco_servo": {"dry_run": False}},
        }
        plugin = loco_servo.T800LocoServoPlugin(
            cfg, "t800", None,
            motion_reader=lambda: dict(self.motion_state),
            velocity_publisher=blocking_pub,
            clock=self.clock,
        )
        self.addCleanup(plugin.stop)
        started = plugin.dispatch("start", {"input_topic": "/actucore/navi/cmd"})
        plugin.handle_command(
            make_cmd([0.40, 0.0, 0.0, 0.0, 0.0, 0.0], ts=self.clock(), seq=1, descriptor=started["control_interface"])
        )

        self.publish_error = RuntimeError("dds brake timeout")
        t = threading.Thread(target=plugin.dispatch, args=("pause", {}))
        t.start()
        self.assertTrue(in_brake.wait(timeout=2.0))
        # Mid-brake (before zero publish completes), chassis ownership MUST stay reserved!
        self.assertTrue(plugin.output_reserved())
        self.assertTrue(plugin.motion_active())
        release_brake.set()
        t.join(timeout=2.0)
        # After brake fails, ownership MUST still stay reserved (fail-closed)
        self.assertTrue(plugin.output_reserved())

        # Retry stop with DDS recovered -> cleanly releases ownership
        self.publish_error = None
        release_brake.set()
        stopped = plugin.dispatch("stop", {})
        self.assertEqual(stopped["state"], "idle")
        self.assertFalse(plugin.output_reserved())

    def test_repeated_pause_is_idempotent_and_does_not_republish_zero(self):
        plugin = self._make_plugin({"dry_run": False})
        started = plugin.dispatch("start", {"input_topic": "/actucore/navi/cmd"})
        plugin.handle_command(
            make_cmd([0.40, 0.0, 0.0, 0.0, 0.0, 0.0], ts=self.clock(), seq=1, descriptor=started["control_interface"])
        )
        first = plugin.dispatch("pause", {})
        self.assertEqual(first["state"], "paused")
        self.assertEqual(self.published[-1], (0.0, 0.0, 0.0))

        self.published.clear()
        second = plugin.dispatch("pause", {})
        self.assertEqual(second["state"], "paused")
        self.assertEqual(self.published, [])

    def test_same_topic_start_propagates_brake_failure_from_toggle(self):
        plugin = self._make_plugin({"dry_run": False})
        started = plugin.dispatch("start", {"input_topic": "/actucore/navi/cmd"})
        plugin.handle_command(
            make_cmd([0.40, 0.0, 0.0, 0.0, 0.0, 0.0], ts=self.clock(), seq=1, descriptor=started["control_interface"])
        )
        self.publish_error = RuntimeError("dds down on toggle brake")
        res = plugin.dispatch("start", {"input_topic": "/actucore/navi/cmd", "rotate_only": True})
        self.assertEqual(res["state"], "error")
        self.assertTrue(res["release_failed"])

    def test_stop_cancels_start_blocked_during_topic_switch_teardown(self):
        plugin = self._make_plugin({"dry_run": False})
        plugin.dispatch("start", {"input_topic": "/actucore/navi/a"})
        # Simulate an active ROS node so topic switch enters _close_node().
        plugin._sub_node = object()

        closing = threading.Event()
        release = threading.Event()

        def blocking_close(node, ticker):
            closing.set()
            assert release.wait(timeout=2.0)

        plugin._close_node = blocking_close
        results: list[dict] = []
        worker = threading.Thread(
            target=lambda: results.append(
                plugin.dispatch("start", {"input_topic": "/actucore/navi/b"})
            )
        )
        worker.start()
        self.assertTrue(closing.wait(timeout=2.0))

        stop_res = plugin.dispatch("stop", {})
        self.assertEqual(stop_res["state"], "idle")

        release.set()
        worker.join(timeout=2.0)
        self.assertFalse(worker.is_alive())
        self.assertEqual(results[0]["state"], "idle")
        self.assertFalse(plugin._running)
        self.assertIsNone(plugin._sink)

    def test_stop_cancels_start_blocked_while_opening(self):
        plugin = self._make_plugin({"dry_run": False})
        opened = threading.Event()
        release = threading.Event()
        closed_nodes: list = []

        class FakeNode:
            pass

        fake_node = FakeNode()

        def blocking_open(topic, session_id=None):
            opened.set()
            assert release.wait(timeout=2.0)
            return fake_node, None

        plugin._open = blocking_open
        plugin._close_node = lambda node, ticker: closed_nodes.append(node)

        results: list[dict] = []
        worker = threading.Thread(
            target=lambda: results.append(
                plugin.dispatch("start", {"input_topic": "/actucore/navi/cmd"})
            )
        )
        worker.start()
        self.assertTrue(opened.wait(timeout=2.0))

        stop_res = plugin.dispatch("stop", {})
        self.assertEqual(stop_res["state"], "idle")

        release.set()
        worker.join(timeout=2.0)
        self.assertFalse(worker.is_alive())
        self.assertEqual(results[0]["state"], "idle")
        self.assertFalse(plugin._running)
        self.assertEqual(closed_nodes, [fake_node])

    def test_dry_run_in_flight_command_cannot_execute_after_enabling_live(self):
        plugin = self._make_plugin({"dry_run": True})
        started = plugin.dispatch("start", {"input_topic": "/actucore/navi/cmd"})
        cmd = make_cmd(
            [0.40, 0.0, 0.0, 0.0, 0.0, 0.0],
            ts=self.clock(),
            seq=1,
            descriptor=started["control_interface"],
        )

        # Hold _submit_lock so the dry_run command is caught in flight between
        # entry (dry_run=True) and sink.submit().
        plugin._submit_lock.acquire()
        worker = threading.Thread(target=lambda: plugin.handle_command(cmd))
        worker.start()
        time.sleep(0.05)

        cfg_res = plugin.dispatch("config", {"dry_run": False})
        self.assertTrue(cfg_res["ok"])
        self.assertFalse(cfg_res["dry_run"])

        plugin._submit_lock.release()
        worker.join(timeout=2.0)
        self.assertFalse(worker.is_alive())
        self.assertEqual(self.published, [])

    def test_old_subscription_message_cannot_execute_across_topic_switch(self):
        plugin = self._make_plugin({"dry_run": False})
        started_a = plugin.dispatch("start", {"input_topic": "/actucore/navi/a"})
        sid_a = plugin._session_id
        cmd_a = make_cmd(
            [0.40, 0.0, 0.0, 0.0, 0.0, 0.0],
            ts=self.clock(),
            seq=1,
            descriptor=started_a["control_interface"],
        )

        plugin.dispatch("start", {"input_topic": "/actucore/navi/b"})
        self.assertNotEqual(plugin._session_id, sid_a)
        self.published.clear()

        # Simulate a late callback from topic /a bound to sid_a arriving after switch to /b.
        import json as _json
        plugin._on_message(_json.dumps(cmd_a), session_id=sid_a)
        self.assertEqual(self.published, [])

    def test_old_posture_check_cannot_brake_after_explicit_takeover(self):
        plugin = self._make_plugin({"dry_run": False})
        plugin._ensure_repeat_thread = lambda: None
        started = plugin.dispatch("start", {"input_topic": "/a"})
        plugin.handle_command(make_cmd([0.4, 0, 0, 0, 0, 0], ts=self.clock(),
                                       descriptor=started["control_interface"]))

        def read_during_takeover():
            plugin._motion_reader = lambda: dict(self.motion_state)
            plugin.pause_for_explicit_command("loco.move")
            self.published.clear()
            return {"motion": "passive", "age_sec": 0.1}

        plugin._motion_reader = read_during_takeover
        plugin._tick(session_id=plugin._session_id)
        self.assertTrue(plugin._paused)
        self.assertEqual(self.published, [])

    def test_interrupt_during_open_cancels_live_start(self):
        for action in ("pause", "halt"):
            with self.subTest(action=action):
                plugin = self._make_plugin({"dry_run": False})
                def interrupt_on_open(topic, session_id):
                    if action == "halt":
                        plugin.halt()
                    else:
                        plugin.dispatch(action, {})
                    return None, None

                plugin._open = interrupt_on_open
                reply = plugin.dispatch("start", {"input_topic": "/a"})
                self.assertEqual(reply["state"], "idle")
                self.assertFalse(plugin.output_reserved())

    def test_same_topic_mode_switch_during_decode_drops_old_command(self):
        import json
        from unittest.mock import patch

        for dry in (True, False):
            with self.subTest(dry=dry):
                plugin = self._make_plugin({"dry_run": dry})
                started = plugin.dispatch("start", {"input_topic": "/a"})
                cmd = make_cmd([0.4, 0, 0, 0, 0, 0], ts=self.clock(), descriptor=started["control_interface"])

                def decode(_data):
                    if dry:
                        plugin.dispatch("config", {"dry_run": False})
                    else:
                        plugin.dispatch("pause", {})
                        plugin.dispatch("resume", {})
                    self.published.clear()
                    return cmd

                with patch.object(json, "loads", decode):
                    plugin._on_message("payload", session_id=plugin._session_id)
                self.assertEqual(self.published, [])
                plugin.dispatch("stop", {})

    def test_offline_rewire_brakes_without_ros_node_and_releases_output(self):
        plugin = self._make_plugin({"dry_run": False})
        plugin.dispatch("start", {"input_topic": "/a"})
        plugin.dispatch("start", {"input_topic": "/b"})
        self.assertEqual(self.published, [(0.0, 0.0, 0.0)])
        plugin.dispatch("stop", {})
        self.assertFalse(plugin.output_reserved())

    def test_stale_motion_state_flag_and_timeout_block_live_motion(self):
        plugin = self._make_plugin({"dry_run": False})
        started = plugin.dispatch("start", {"input_topic": "/actucore/navi/cmd"})
        # Default timeout is 0.5s (independent of ros.source_timeout_sec=1.0s).
        self.motion_state = {"motion": "rl_basic", "age_sec": 0.6, "stale": False}
        plugin.handle_command(
            make_cmd([0.40, 0.0, 0.0, 0.0, 0.0, 0.0], ts=self.clock(), seq=1, descriptor=started["control_interface"])
        )
        self.assertEqual(self.published, [])

        # Even if age_sec <= 0.5s, explicit StatePlugin stale=True must block motion.
        self.motion_state = {"motion": "rl_basic", "age_sec": 0.2, "stale": True}
        plugin.handle_command(
            make_cmd([0.40, 0.0, 0.0, 0.0, 0.0, 0.0], ts=self.clock(), seq=2, descriptor=started["control_interface"])
        )
        self.assertEqual(self.published, [])

    def test_pause_for_explicit_command_preempts_live_servo(self):
        plugin = self._make_plugin({"dry_run": False})
        started = plugin.dispatch("start", {"input_topic": "/actucore/navi/cmd"})
        plugin.handle_command(
            make_cmd([0.40, 0.0, 0.0, 0.0, 0.0, 0.0], ts=self.clock(), seq=1, descriptor=started["control_interface"])
        )
        self.assertTrue(plugin.output_reserved())
        self.assertTrue(plugin.pause_for_explicit_command("loco.move"))
        self.assertEqual(self.published[-1], (0.0, 0.0, 0.0))
        self.assertFalse(plugin.output_reserved())
        self.assertFalse(plugin.pause_for_explicit_command("loco.move"))

    def test_ttl_expiry_publish_failure_session_stamp_and_first_step_clamp(self):
        plugin = self._make_plugin({"dry_run": False})
        started = plugin.dispatch("start", {"input_topic": "/actucore/navi/cmd"})
        desc = started["control_interface"]

        # First command is step-clamped from 0.0 baseline (0.60 -> 0.40).
        plugin.handle_command(
            make_cmd([0.60, 0.0, 0.0, 0.0, 0.0, 0.0], ts=self.clock(), seq=1, ttl_ms=200, descriptor=desc)
        )
        self.assertEqual(self.published[-1], (0.40, 0.0, 0.0))

        # Repeat publish must stop once the 200ms command TTL expires (before 500ms lease).
        epoch = plugin._epoch
        self.clock.advance(0.25)
        before = len(self.published)
        plugin._publish_live_once(epoch)
        self.assertEqual(len(self.published), before)

        # Publish failure must clear cached _live_twist so the old velocity is never re-sent.
        plugin.handle_command(
            make_cmd([0.40, 0.0, 0.0, 0.0, 0.0, 0.0], ts=self.clock(), seq=2, ttl_ms=400, descriptor=desc)
        )
        self.publish_error = RuntimeError("dds drop")
        self.clock.advance(0.05)
        plugin.handle_command(
            make_cmd([0.0, 0.0, 0.0, 0.0, 0.0, 0.50], ts=self.clock(), seq=3, ttl_ms=400, descriptor=desc)
        )
        self.publish_error = None
        self.assertEqual(plugin.dispatch("info", {})["last"]["verdict"], "PUBLISH_FAILED")
        self.assertIsNone(plugin._live_twist)
        before = len(self.published)
        plugin._publish_live_once(plugin._epoch)
        self.assertEqual(len(self.published), before)

        # Commands generated before pause/resume must be rejected by ControlSink.
        stale_ts = self.clock()
        plugin.dispatch("pause", {})
        self.clock.advance(0.1)
        plugin.dispatch("resume", {})
        before = len(self.published)
        plugin.handle_command(
            make_cmd([0.40, 0.0, 0.0, 0.0, 0.0, 0.0], ts=stale_ts, seq=4, ttl_ms=500, descriptor=desc)
        )
        self.assertEqual(len(self.published), before)
        self.assertIn(plugin.dispatch("info", {})["last"]["verdict"], ("DROPPED", "REJECTED"))

    def test_real_system_clock_ttl_does_not_immediately_brake(self):
        # Use real monotonic + wall clocks (clock=None) to prove ControlSink's
        # monotonic expires_at_ms is never compared against wall-clock time.time().
        published = []
        plugin = loco_servo.T800LocoServoPlugin(
            {
                "control": {"velocity_rate_hz": 50.0, "max_vx": 2.0, "max_vy": 1.0, "max_vyaw": 2.0},
                "plugins": {"loco_servo": {"dry_run": False, "require_standing": False}},
            },
            "t800",
            None,
            velocity_publisher=lambda vx, vy, wz: published.append((vx, vy, wz)),
        )
        try:
            started = plugin.dispatch("start", {"input_topic": "/actucore/navi/cmd"})
            desc = started["control_interface"]
            for seq in (1, 2, 3):
                now_wall = time.time()
                plugin.handle_command(
                    make_cmd([0.40, 0.0, 0.0, 0.0, 0.0, 0.0], ts=now_wall, seq=seq, ttl_ms=300, descriptor=desc)
                )
                time.sleep(0.06)
            self.assertGreaterEqual(len(published), 3)
            self.assertTrue(all(vx > 0.35 for vx, _, _ in published))
        finally:
            plugin.stop()

    def test_rotate_only_disable_rebases_linear_axes_and_strict_bool_config(self):
        # Strict boolean config: None falls back to safe default; non-bool raises.
        plugin = self._make_plugin({"dry_run": None, "require_standing": None})
        self.assertTrue(plugin.dispatch("info", {})["dry_run"])
        self.assertTrue(plugin.dispatch("info", {})["require_standing"])
        with self.assertRaises(ValueError):
            self._make_plugin({"dry_run": "false"})

        # Rejected linear commands during rotate_only must not advance ControlSink's
        # linear baseline, so disabling rotate_only and commanding backward moves backward.
        live = self._make_plugin({"dry_run": False, "rotate_only": True, "max_vy": 0.30})
        started = live.dispatch("start", {"input_topic": "/actucore/navi/cmd"})
        desc = started["control_interface"]
        live.handle_command(
            make_cmd([0.40, 0.10, 0.0, 0.0, 0.0, 0.50], ts=self.clock(), seq=1, descriptor=desc)
        )
        self.assertEqual(self.published, [])
        live.dispatch("config", {"rotate_only": False})
        self.clock.advance(0.05)
        live.handle_command(
            make_cmd([-0.40, -0.10, 0.0, 0.0, 0.0, 0.0], ts=self.clock(), seq=2, descriptor=live.dispatch("info", {})["control_interface"])
        )
        vx, vy, _ = self.published[-1]
        self.assertLessEqual(vx, 0.0)
        self.assertLessEqual(vy, 0.0)

    def test_packaging_and_metadata_include_loco_servo(self):
        self.assertIn("loco_servo:", (T800_DIR / "config.yaml").read_text(encoding="utf-8"))
        self.assertIn("name: loco_servo", (T800_DIR / "driver.yaml").read_text(encoding="utf-8"))
        dockerfile = (T800_DIR / "Dockerfile").read_text(encoding="utf-8")
        self.assertIn("loco_servo.py", dockerfile)
        self.assertIn("camera_specs.py", dockerfile)


class TestT800NaviCameraAndOdomContracts(unittest.TestCase):
    def test_camera_specs_unknown_and_calibrated_declarations(self):
        import camera_specs
        from common.camera_info import parse as parse_camera_info, resolve_half_fov

        # Unknown optics must honestly declare source="unknown"
        unknown_cam = camera_specs.declare_camera("/t800/vision/camera_left", "/t800/vision/camera_right")
        self.assertEqual(len(unknown_cam), 2)
        for entry in unknown_cam:
            parsed = parse_camera_info(entry)
            self.assertEqual(parsed.source, "unknown")
            self.assertEqual(resolve_half_fov(parsed), (None, "unknown"))

        # Calibrated intrinsics scale cleanly to 640x480 for depth (without pinhole body_mount)
        intr = camera_specs.Intrinsics(
            width=1280, height=960, fx=700.0, fy=700.0, cx=640.0, cy=480.0,
            distortion_model="pinhole",
        )
        depth_decls = camera_specs.declare_depth(
            "/t800/vision/depth",
            intrinsics=intr,
        )
        self.assertEqual(len(depth_decls), 1)
        depth_info = parse_camera_info(depth_decls[0])
        self.assertEqual(depth_info.width, 640)
        self.assertEqual(depth_info.height, 480)
        self.assertAlmostEqual(depth_info.K[0], 350.0)
        self.assertAlmostEqual(depth_info.K[2], 320.0)
        vendor = depth_decls[0]["vendor"]
        self.assertEqual(vendor["timestamp_source"], "driver_receive")
        self.assertNotIn("body_mount", vendor)

        # Extreme principal point pushed outside 640x480 by center crop must
        # degrade cleanly to source="unknown" rather than raising ValueError.
        offcenter = camera_specs.Intrinsics(
            width=1280, height=720, fx=700.0, fy=700.0, cx=50.0, cy=360.0,
            distortion_model="pinhole",
        )
        degraded_depth = parse_camera_info(camera_specs.declare_depth("/t800/vision/depth", intrinsics=offcenter)[0])
        self.assertEqual(degraded_depth.source, "unknown")
        self.assertIn("degrade_reason", degraded_depth.vendor)

    def test_depth_projection_matches_center_crop_before_resizing(self):
        import camera_specs
        from common.camera_info import parse

        for w, h, cx, cy in [(1280, 720, 670, 330), (720, 720, 390, 330)]:
            with self.subTest(size=(w, h)):
                intr = camera_specs.Intrinsics(w, h, 750, 750, cx, cy)
                depth, = camera_specs.declare_depth("/depth", intrinsics=intr)
                k = parse(depth).K
                scale = max(640 / w, 480 / h)
                self.assertAlmostEqual(k[0], 750 * scale)
                self.assertAlmostEqual(k[4], 750 * scale)
                self.assertAlmostEqual(k[2], 320 + 30 * scale)
                self.assertAlmostEqual(k[5], 240 - 30 * scale)

    def test_odin2_calib_yaml_parser_handles_cam_0_and_resolution_suffix(self):
        import tempfile
        import camera_specs

        try:
            import yaml
        except ImportError:
            self.skipTest("PyYAML not installed")
        if not hasattr(yaml, "compose"):
            self.skipTest("real PyYAML not installed")

        yaml_text = (
            "cam_0_1280_960:\n"
            "  image_width: 1280\n"
            "  image_height: 960\n"
            "  intrinsics: [680.0, 682.0, 640.0, 480.0]\n"
            "  distortion_model: pinhole\n"
            "  distortion_coeffs: [0.0, 0.0, 0.0, 0.0]\n"
        )
        with tempfile.TemporaryDirectory() as tmp:
            calib = Path(tmp) / "calib.yaml"
            calib.write_text(yaml_text, encoding="utf-8")
            left, right = camera_specs.load_odin2_calibration(calib)
        self.assertIsNotNone(left)
        self.assertIsNone(right)
        self.assertEqual(left.width, 1280)
        self.assertAlmostEqual(left.fx, 680.0)

        fishpoly_text = (
            "cam_model: FishPoly\n"
            "cam_0:\n"
            "        cam_model: FishPoly\n"
            "        image_width: 640\n"
            "        image_height: 544\n"
            "        k2: 4.5588e-02\n"
            "        k3: 1.10397e-01\n"
            "        k4: 7.34457e-01\n"
            "        k5: -1.040845\n"
            "        A11: 231.654591\n"
            "        A22: 231.6402425\n"
            "        u0: 311.6715565\n"
            "        v0: 263.5159765\n"
        )
        with tempfile.TemporaryDirectory() as tmp:
            calib = Path(tmp) / "calib.yaml"
            calib.write_text(fishpoly_text, encoding="utf-8")
            fp_left, _ = camera_specs.load_odin2_calibration(calib)
        self.assertIsNotNone(fp_left)
        self.assertEqual(fp_left.distortion_model, "fisheye")
        self.assertEqual(fp_left.width, 640)
        self.assertEqual(fp_left.height, 544)
        self.assertAlmostEqual(fp_left.fx, 231.654591)

        # An invalid unused cam_0 block (fx=0.0) must not crash loading the valid block.
        mixed_text = (
            "cam_width: 640\n"
            "cam_height: 544\n"
            "cam_0:\n"
            "  image_width: 1280\n"
            "  image_height: 1088\n"
            "  fx: 0.0\n"
            "  fy: 463.0\n"
            "  cx: 623.0\n"
            "  cy: 527.0\n"
            + fishpoly_text
        )
        with tempfile.TemporaryDirectory() as tmp:
            calib = Path(tmp) / "calib.yaml"
            calib.write_text(mixed_text, encoding="utf-8")
            valid_left, _ = camera_specs.load_odin2_calibration(calib)
        self.assertIsNotNone(valid_left)
        self.assertEqual(valid_left.width, 640)

        # Multi-line flow sequences and nested mappings must parse cleanly without flattening.
        multiline_text = (
            "%YAML:1.0\n"
            "cam_0:\n"
            "  image_width: 640\n"
            "  image_height: 480\n"
            "  intrinsics: [300.0, 301.0, 320.0, 240.0]\n"
            "  distortion_model: fisheye\n"
            "  distortion_coeffs: [\n"
            "    -0.1,\n"
            "    0.02,\n"
            "    0.0,\n"
            "    0.0\n"
            "  ]\n"
            "  nested_meta:\n"
            "    image_width: 9999\n"
        )
        with tempfile.TemporaryDirectory() as tmp:
            calib = Path(tmp) / "calib.yaml"
            calib.write_text(multiline_text, encoding="utf-8")
            ml_left, _ = camera_specs.load_odin2_calibration(calib)
        self.assertIsNotNone(ml_left)
        self.assertEqual(ml_left.width, 640)
        self.assertEqual(ml_left.coeffs, (-0.1, 0.02, 0.0, 0.0))

        # Observed 1600x1296 Odin2 depth image rescaled from 640x544 cam_0 intrinsics.
        scaled = fp_left.for_depth(source_width=1600, source_height=1296)
        self.assertEqual((scaled.width, scaled.height), (640, 480))
        self.assertAlmostEqual(scaled.fx, fp_left.fx, places=4)
        self.assertAlmostEqual(scaled.fy, fp_left.fy * (1296.0 / 544.0) * (480.0 / 1200.0), places=4)
        decl = camera_specs.declare_depth(
            "/ubuntu/vision/depth",
            intrinsics=fp_left,
            source_dims=(1600, 1296),
        )[0]
        self.assertEqual(decl["source"], "derived-from-K")
        self.assertEqual(decl["vendor"]["depth_source_resolution"], [1600, 1296])

    def test_odom_interface_and_sample_parse_with_common_odom(self):
        from common.odom import build_interface, build_sample, parse_interface

        iface = build_interface(
            provides=("vx", "vy", "wz"),
            rate_hz=5.0,
            pose_drift="none",
            timing={"stamp_source": "received", "max_measurement_delay_ms": 250.0},
        )
        iface["topic"] = "/t800/state/odom"
        parsed = parse_interface(iface)
        self.assertEqual(parsed.frame, "body")
        self.assertTrue(parsed.usable_for_control)
        self.assertFalse(parsed.has("vz"))

        sample = build_sample(
            stamp_ms=1_700_000_000_000,
            twist=[0.2, 0.0, None, None, None, 0.1],
            pose=None,
            vendor={"source": "engineai_t800/odin2_odometry"},
        )
        self.assertEqual(sample["schema"], "motus.odom/1")
        self.assertEqual(sample["twist"][0], 0.2)
        self.assertIsNone(sample["twist"][2])
        self.assertIsNone(sample["pose"])


if __name__ == "__main__":
    unittest.main()
