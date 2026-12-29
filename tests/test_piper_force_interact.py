"""Unit tests for the AgileX PiPER force_interact card."""

from __future__ import annotations

from agilex.piper.unified_control import UnifiedControlPlugin
from pathlib import Path
import threading
import time
import types
import unittest
from unittest.mock import Mock, patch

import yaml

from agilex.piper.arm import ArmState, GripperState, HIGH_SPD_CAN_IDS, PiperDriver
from agilex.piper.force_interact import (
    PiperForceInteractPlugin,
    effort_delta_nm,
)


def _make_foc_status(**overrides):
    defaults = {
        "voltage_too_low": False,
        "motor_overheating": False,
        "driver_overcurrent": False,
        "driver_overheating": False,
        "collision_status": False,
        "driver_error_status": False,
        "stall_status": False,
        "driver_enable_status": True,
    }
    defaults.update(overrides)
    return types.SimpleNamespace(**defaults)


class _FakeArm:
    def __init__(self, *, now=None):
        self.frame_lock = threading.Lock()
        ts = time.time() if now is None else now
        self.frame_times = {cid: ts for cid in HIGH_SPD_CAN_IDS}
        self.efforts_milli = [100, -50, 200, 0, 50, -25]  # mN·m
        self.currents_milli = [200] * 6
        self.speeds_milli = [0] * 6
        self.motor_temps = [32.0] * 6
        self.foc_temps = [35.0] * 6
        self.voltages_deci = [240] * 6  # 24.0 V
        self.foc_statuses = [_make_foc_status() for _ in range(6)]
        self.can_ids = [1] * 6
        self.time_stamp = ts

    def GetArmHighSpdInfoMsgs(self):
        ns = types.SimpleNamespace(time_stamp=self.time_stamp)
        for i in range(6):
            setattr(
                ns,
                f"motor_{i + 1}",
                types.SimpleNamespace(
                    can_id=self.can_ids[i],
                    effort=self.efforts_milli[i],
                    current=self.currents_milli[i],
                    motor_speed=self.speeds_milli[i],
                ),
            )
        return ns

    def GetArmLowSpdInfoMsgs(self):
        ns = types.SimpleNamespace(time_stamp=self.time_stamp)
        for i in range(6):
            setattr(
                ns,
                f"motor_{i + 1}",
                types.SimpleNamespace(
                    can_id=self.can_ids[i],
                    motor_temp=self.motor_temps[i],
                    foc_temp=self.foc_temps[i],
                    vol=self.voltages_deci[i],
                    foc_status=self.foc_statuses[i],
                ),
            )
        return ns


class _FakeDriver:
    get_effort = PiperDriver.get_effort

    def __init__(self, *, now=None):
        self.cancelled = threading.Event()
        self.arm = _FakeArm(now=now)
        self.now = time.time() if now is None else now
        self.gripper_width_mm = 20.0
        self.gripper_effort_nm = 0.05
        self.gripper_enabled = True
        self.gripper_error_code = 0
        self.arm_error_code = 0
        self.motor_faults: tuple[str, ...] = ()
        self.enabled = (True,) * 6
        self.control_mode = "CAN_CTRL"
        self.arm_status = "NORMAL"
        self.teach_status = "DISABLED"
        self.gripper_moves: list[tuple[float, float]] = []

    def firmware(self):
        return None

    def cancel_motion(self):
        self.cancelled.set()

    def refresh_timestamps(self, now=None):
        ts = time.time() if now is None else now
        self.now = ts
        self.arm.time_stamp = ts
        with self.arm.frame_lock:
            for cid in HIGH_SPD_CAN_IDS:
                self.arm.frame_times[cid] = ts

    def get_state(self):
        return ArmState(
            joints_deg=(0.0, 20.0, -30.0, 0.0, 10.0, 0.0),
            enabled=self.enabled,
            control_mode=self.control_mode,
            arm_status=self.arm_status,
            teach_status=self.teach_status,
            error_code=self.arm_error_code,
            feedback_time=self.now,
            motor_faults=self.motor_faults,
        )

    def get_gripper(self):
        return GripperState(
            width_mm=self.gripper_width_mm,
            effort_nm=self.gripper_effort_nm,
            enabled=self.gripper_enabled,
            error_code=self.gripper_error_code,
            feedback_time=self.now,
        )

    def gripper_range(self):
        return 0.0, 70.0

    def move_gripper(self, width_mm, torque_nm=0.5, **kwargs):
        self.gripper_moves.append((float(width_mm), float(torque_nm)))
        self.gripper_width_mm = float(width_mm)
        return self.get_gripper()


class _FakeRuntime(UnifiedControlPlugin):
    def __init__(self, driver=None, *, motion_enabled=True, async_actions=False):
        super().__init__({"async_actions": async_actions, "can_interface": "can0"}, "test", None)
        self.driver = driver
        self.motion_enabled = motion_enabled
        self.receipts = []
        self.config["force_interact"] = {
            action: dict(threshold_nm=.3, confirm_samples=3 if action == "handover_give" else 2,
                         torque_nm=.5, stall_timeout_s=.3, confirm_duration_s=.1,
                         open_width_mm=65., close_width_mm=8.)
            for action in ("handover_give", "handover_receive")
        }

    def connected(self, **kwargs):
        return self.driver

    def acp_complete(self, action_id, status, result, name):
        self.receipts.append((action_id, status, result, name))


class PiperForceInteractTests(unittest.TestCase):
    def test_tool_schema_and_packaging_alignment(self):
        runtime = _FakeRuntime(_FakeDriver())
        plugin = PiperForceInteractPlugin(runtime)
        tools = plugin.get_tools()
        self.assertEqual(len(tools), 1)
        t = tools[0]
        self.assertEqual(t["name"], "force_interact")
        self.assertFalse(t["multiInstance"])
        schema = t["inputSchema"]
        for action in ("start", "stop"):
            self.assertIn(action, schema["properties"]["action"]["enum"])
            self.assertIn(action, schema["x-action-params"])
        self.assertEqual(schema["x-resource"], "arm")
        self.assertTrue(schema["x-is-dangerous"])
        self.assertEqual(schema["x-completion"]["actions"], ["handover_give", "handover_receive"])
        self.assertEqual(schema["x-hooks"]["on_interrupt_motion"], {"action": "stopmotion"})
        self.assertEqual(schema["x-hooks"]["on_interrupt_all"], {"action": "stopmotion"})

        root = Path(__file__).resolve().parents[1]
        driver_yaml = yaml.safe_load((root / "agilex/piper/driver.yaml").read_text(encoding="utf-8"))
        card_names = [c["name"] for c in driver_yaml["cards"]]
        self.assertNotIn("force_interact", card_names)
        dockerfile = (root / "agilex/piper/Dockerfile").read_text(encoding="utf-8")
        self.assertIn("force_interact.py", dockerfile)

    def test_direct_calls_and_aggregate_freshness(self):
        driver = _FakeDriver()
        del driver.arm.frame_times
        card = PiperForceInteractPlugin(_FakeRuntime(driver))
        self.assertEqual(card.dispatch("start", {})["state"], "ready")
        self.assertIsNotNone(card.dispatch("read_effort", {})["effort"])
        with self.assertRaisesRegex(RuntimeError, "per-motor"):
            card.dispatch("handover_give", dict(workspace_clear=True))
        self.assertFalse(driver.gripper_moves)
        driver.arm.time_stamp -= 1
        with self.assertRaisesRegex(RuntimeError, "stale"):
            card.dispatch("read_effort", {})

    def test_missing_motor_fields_are_not_zero_readings(self):
        for field in ("vol", "foc_temp", "motor_temp"):
            with self.subTest(field=field):
                driver = _FakeDriver()
                low = driver.arm.GetArmLowSpdInfoMsgs()
                delattr(low.motor_2, field)
                driver.arm.GetArmLowSpdInfoMsgs = lambda: low
                with self.assertRaisesRegex(RuntimeError, "Missing"):
                    driver.get_effort()

    def test_calibration_cannot_be_bypassed(self):
        runtime = _FakeRuntime(_FakeDriver())
        card = PiperForceInteractPlugin(runtime)
        card.dispatch("start", {})
        for overrides in (dict(threshold_nm=.1), dict(confirm_samples=2), dict(torque_nm=.6)):
            with self.assertRaises(ValueError):
                card.dispatch("handover_give", dict(workspace_clear=True, **overrides))
        del runtime.config["force_interact"]["handover_receive"]["stall_timeout_s"]
        with self.assertRaisesRegex(ValueError, "stall_timeout_s"):
            card.dispatch("handover_receive", dict(workspace_clear=True, stall_timeout_s=.2))
        del runtime.config["force_interact"]
        with self.assertRaisesRegex(ValueError, "calibration"):
            card.dispatch("handover_give", dict(workspace_clear=True, threshold_nm=.5))
        self.assertFalse(runtime.driver.gripper_moves)

    def test_calibrated_travel_and_duration_are_mandatory(self):
        runtime = _FakeRuntime(_FakeDriver())
        card = PiperForceInteractPlugin(runtime)
        card.dispatch("start", {})
        for action, key, excessive in (("handover_receive", "close_width_mm", 5.),
                                       ("handover_give", "open_width_mm", 70.)):
            profile = runtime.config["force_interact"][action]
            with self.assertRaisesRegex(ValueError, key):
                card.dispatch(action, {"workspace_clear": True, key: excessive})
            for field in (key, "confirm_duration_s"):
                value = profile.pop(field)
                with self.assertRaisesRegex(ValueError, field):
                    card.dispatch(action, {"workspace_clear": True, field: value})
                profile[field] = value
        self.assertFalse(runtime.driver.gripper_moves)

    def test_one_cached_tug_cannot_be_counted_as_multiple_samples(self):
        driver = _FakeDriver(now=10.)
        elapsed = [0.]
        def advance(dt):
            elapsed[0] += dt
            driver.refresh_timestamps(10. + elapsed[0] - .2)
            if elapsed[0] >= .1:
                driver.arm.efforts_milli[2] = 950
                # J3 stays frozen while older frames catch up to it.
                driver.arm.frame_times[HIGH_SPD_CAN_IDS[2]] = 10.1
        driver.refresh_timestamps(9.8)
        card = PiperForceInteractPlugin(_FakeRuntime(driver), clock=lambda: elapsed[0], sleeper=advance)
        with patch("time.time", new=lambda: 10. + elapsed[0]):
            card.dispatch("start", {})
            with self.assertRaisesRegex(RuntimeError, "stale"):
                card.dispatch("handover_give", dict(workspace_clear=True, timeout_s=1.))
        self.assertFalse(driver.gripper_moves)

    def test_partial_update_can_break_a_tug(self):
        driver = _FakeDriver()
        ticks = [0]
        def advance(dt):
            ticks[0] += 1
            previous = driver.arm.frame_times[HIGH_SPD_CAN_IDS[0]]
            driver.refresh_timestamps()
            if ticks[0] >= 5:
                # J3 drops below threshold when J1 has no new feedback.
                gap = ticks[0] % 3 == 0
                driver.arm.efforts_milli[2] = 200 if gap else 950
                if gap:
                    driver.arm.frame_times[HIGH_SPD_CAN_IDS[0]] = previous
        card = PiperForceInteractPlugin(_FakeRuntime(driver), clock=lambda: ticks[0] * .02,
                                        sleeper=advance)
        card.dispatch("start", {})
        with self.assertRaises(TimeoutError):
            card.dispatch("handover_give", dict(workspace_clear=True, timeout_s=1.))
        self.assertFalse(driver.gripper_moves)

    def test_short_or_alternating_spikes_do_not_open(self):
        driver = _FakeDriver()
        now = [0.]
        def advance(dt):
            now[0] += dt
            driver.refresh_timestamps()
            if now[0] >= .1:
                axis = int(now[0] * 20) % 2
                driver.arm.efforts_milli[:2] = [950, -50] if axis else [100, 950]
        card = PiperForceInteractPlugin(_FakeRuntime(driver), clock=lambda: now[0], sleeper=advance)
        card.dispatch("start", {})
        with self.assertRaises(TimeoutError):
            card.dispatch("handover_give", dict(workspace_clear=True, timeout_s=1.))
        self.assertFalse(driver.gripper_moves)

    def test_invalid_stall_window_and_empty_calibration(self):
        runtime = _FakeRuntime(_FakeDriver())
        card = PiperForceInteractPlugin(runtime)
        profile = runtime.config["force_interact"]["handover_receive"]
        profile["stall_timeout_s"] = 4.5
        self.assertEqual(card._validate_handover_args("handover_receive", {})["stall_timeout_s"], 4.5)
        for invalid in (4.51, 5.):
            profile["stall_timeout_s"] = invalid
            with self.assertRaisesRegex(ValueError, "stall_timeout_s"):
                card.dispatch("handover_receive", dict(workspace_clear=True))
        runtime.config["force_interact"] = None
        with self.assertRaisesRegex(ValueError, "Missing deployment calibration"):
            card.dispatch("handover_give", dict(workspace_clear=True))

    def test_wrong_direction_rejected_before_wait(self):
        for action, width in (("handover_give", 65.), ("handover_receive", 7.)):
            driver = _FakeDriver()
            driver.gripper_width_mm = width
            card = PiperForceInteractPlugin(_FakeRuntime(driver), sleeper=self.fail)
            card.dispatch("start", {})
            with self.assertRaisesRegex(ValueError, "direction"):
                card.dispatch(action, dict(workspace_clear=True))
            self.assertFalse(driver.gripper_moves)

    def test_fault_during_sustained_pull_aborts_before_command(self):
        for action in ("handover_give", "handover_receive"):
            for flag in ("collision_status", "stall_status"):
                driver = _FakeDriver()
                now = [0.]

                def tug(dt):
                    now[0] += dt
                    driver.refresh_timestamps()
                    if now[0] >= .1:
                        driver.arm.efforts_milli[2] += 500
                    if now[0] >= .18:
                        driver.motor_faults = ("J3:" + flag,)

                card = PiperForceInteractPlugin(_FakeRuntime(driver), clock=lambda: now[0], sleeper=tug)
                card.dispatch("start", {})
                with self.assertRaisesRegex(RuntimeError, flag):
                    card.dispatch(action, dict(workspace_clear=True))
                self.assertFalse(driver.gripper_moves)

    def test_wrong_direction_after_trigger(self):
        driver = _FakeDriver()
        def tug(dt):
            driver.gripper_width_mm = 66.
            driver.refresh_timestamps()
            driver.arm.efforts_milli[2] += 500
        card = PiperForceInteractPlugin(_FakeRuntime(driver), sleeper=tug)
        card.dispatch("start", {})
        with self.assertRaisesRegex(ValueError, "direction"):
            card.dispatch("handover_give", dict(workspace_clear=True))
        self.assertFalse(driver.gripper_moves)

    def test_read_effort_passive_snapshot_and_stale_rejection(self):
        driver = _FakeDriver()
        driver.motor_faults = ("J3:collision_status", "J5:stall_status")
        runtime = _FakeRuntime(driver, motion_enabled=False)
        plugin = PiperForceInteractPlugin(runtime)

        # Works even when motion_enabled=False and card not started (passive read).
        res = plugin.dispatch("read_effort", {"_tool_name": "force_interact"})
        effort = res["effort"]
        self.assertEqual(effort["joint_effort_nm"], [0.1, -0.05, 0.2, 0.0, 0.05, -0.025])
        self.assertEqual(effort["gripper_effort_nm"], 0.05)
        self.assertEqual(effort["collision_joints"], [3])
        self.assertEqual(effort["stall_joints"], [5])
        self.assertEqual(effort["bus_voltage_v"], [24.0] * 6)
        self.assertFalse(res["motor_torque_released"])

        # Stale high-speed frame must fail closed, never fabricate zeros.
        with driver.arm.frame_lock:
            driver.arm.frame_times[HIGH_SPD_CAN_IDS[0]] = time.time() - 2.0
        with self.assertRaisesRegex(RuntimeError, "stale"):
            driver.get_effort()

        # Missing motor can_id == 0 must fail closed.
        driver.refresh_timestamps()
        driver.arm.can_ids[1] = 0
        with self.assertRaisesRegex(RuntimeError, "not been received"):
            driver.get_effort()

    def test_handover_give_opens_gripper_after_sustained_tug(self):
        driver = _FakeDriver()
        runtime = _FakeRuntime(driver, motion_enabled=True, async_actions=False)
        now = [0.0]

        def fake_sleep(dt):
            now[0] += dt
            driver.refresh_timestamps()
            # After baseline (5 samples -> ~0.08s), inject 1 transient spike then 3 sustained samples.
            if 0.09 <= now[0] < 0.11:
                driver.arm.efforts_milli[2] = 900  # transient spike (0.7 N·m delta)
            elif 0.11 <= now[0] < 0.13:
                driver.arm.efforts_milli[2] = 200  # returns to baseline -> counter resets
            elif now[0] >= 0.14:
                driver.arm.efforts_milli[2] = 850  # sustained 0.65 N·m delta

        plugin = PiperForceInteractPlugin(runtime, clock=lambda: now[0], sleeper=fake_sleep)
        plugin.dispatch("start", {"_tool_name": "force_interact"})
        res = plugin.dispatch(
            "handover_give",
            {
                "_tool_name": "force_interact",
                "workspace_clear": True,
                "threshold_nm": 0.4,
                "timeout_s": 5.0,
                "confirm_samples": 3,
                "open_width_mm": 64.0,
                "torque_nm": 0.45,
            },
        )
        self.assertTrue(res["triggered"])
        self.assertTrue(res["gripper_moved"])
        self.assertGreaterEqual(now[0], .24)
        self.assertEqual(res["trigger_source"], "J3")
        self.assertEqual(driver.gripper_moves, [(64.0, 0.45)])
        self.assertFalse(res["motor_torque_released"])
        self.assertFalse(runtime.gate.locked())

    def test_handover_receive_closes_gripper_on_gripper_torque_contact(self):
        driver = _FakeDriver()
        driver.gripper_width_mm = 65.0
        runtime = _FakeRuntime(driver, motion_enabled=True, async_actions=False)
        now = [0.0]

        def fake_sleep(dt):
            now[0] += dt
            driver.refresh_timestamps()
            if now[0] >= 0.10:
                driver.gripper_effort_nm = 0.60  # +0.55 N·m delta on gripper

        plugin = PiperForceInteractPlugin(runtime, clock=lambda: now[0], sleeper=fake_sleep)
        plugin.dispatch("start", {"_tool_name": "force_interact"})
        res = plugin.dispatch(
            "handover_receive",
            {
                "_tool_name": "force_interact",
                "workspace_clear": True,
                "threshold_nm": 0.35,
                "timeout_s": 5.0,
                "confirm_samples": 2,
                "close_width_mm": 8.0,
                "torque_nm": 0.5,
            },
        )
        self.assertTrue(res["triggered"])
        self.assertEqual(res["trigger_source"], "gripper")
        self.assertEqual(driver.gripper_moves, [(8.0, 0.5)])

    def test_handover_timeout_and_motion_permission_gate(self):
        driver = _FakeDriver()
        runtime = _FakeRuntime(driver, motion_enabled=False, async_actions=False)
        plugin = PiperForceInteractPlugin(runtime, clock=lambda: 0.0, sleeper=lambda _dt: None)
        plugin.dispatch("start", {"_tool_name": "force_interact"})
        with self.assertRaisesRegex(ValueError, "workspace_clear"):
            plugin.dispatch("handover_give", {"_tool_name": "force_interact"})
        with self.assertRaises(RuntimeError):
            plugin.dispatch("handover_give", {"_tool_name": "force_interact", "workspace_clear": True})
        self.assertEqual(driver.gripper_moves, [])

        # With permission enabled, no contact -> times out without moving gripper.
        runtime.motion_enabled = True
        now = [0.0]

        def advance(dt):
            now[0] += dt
            driver.refresh_timestamps()

        plugin = PiperForceInteractPlugin(runtime, clock=lambda: now[0], sleeper=advance)
        plugin.dispatch("start", {"_tool_name": "force_interact"})
        with self.assertRaises(TimeoutError):
            plugin.dispatch("handover_give", {"_tool_name": "force_interact", "workspace_clear": True,
                                              "threshold_nm": 0.5, "timeout_s": 1.0})
        self.assertEqual(driver.gripper_moves, [])

    def test_disconnected_read_and_tool_routing(self):
        card = PiperForceInteractPlugin(_FakeRuntime())
        self.assertIsNone(card.dispatch("start", {"_tool_name": "arm_control"}))
        info = card.dispatch("info", {})
        self.assertEqual(info["state"], "idle")
        self.assertIsNone(info["effort"])
        self.assertTrue(info["effort_error"])
        with self.assertRaises(RuntimeError):
            card.dispatch("read_effort", {})

    def test_stop_scopes_during_handover_wait(self):
        for target in ("gripper", "all", "stop", "stop_motion"):
            with self.subTest(target=target):
                driver = _FakeDriver()
                runtime = _FakeRuntime(driver)
                runtime.task["state"] = "completed"

                def interrupt(dt):
                    if target in ("gripper", "all"):
                        self.assertFalse(runtime.halt("arm")["operation_stopping"])
                        result = runtime.halt(target)
                    else:
                        result = runtime.dispatch(target, {"_tool_name": "arm_control"})
                    self.assertTrue(result["operation_stopping"])
                    self.assertTrue(driver.cancelled.is_set())

                card = PiperForceInteractPlugin(runtime, sleeper=interrupt)
                card.dispatch("start", {})
                with self.assertRaises(RuntimeError):
                    card.dispatch("handover_give", dict(workspace_clear=True))
                self.assertEqual(runtime.task["state"], "completed")
                self.assertFalse(driver.gripper_moves)
                self.assertFalse(runtime.gate.locked())

    def test_async_stopmotion_cancels_wait_and_reports_acp_cancelled(self):
        driver = _FakeDriver()
        runtime = _FakeRuntime(driver, motion_enabled=True, async_actions=True)
        entered = threading.Event()

        def slow_sleep(dt):
            entered.set()
            driver.refresh_timestamps()
            time.sleep(0.01)

        plugin = PiperForceInteractPlugin(runtime, sleeper=slow_sleep)
        plugin.dispatch("start", {"_tool_name": "force_interact"})
        started = plugin.dispatch(
            "handover_give",
            {"_tool_name": "force_interact", "workspace_clear": True, "timeout_s": 30.0},
        )
        self.assertEqual(started["state"], "running")
        self.assertTrue(entered.wait(1.0))
        plugin.dispatch("start", {"_tool_name": "force_interact"})
        stopped = plugin.dispatch("stopmotion", {"_tool_name": "force_interact"})
        self.assertTrue(stopped["cancel_requested"])
        runtime.completions.wait()
        self.assertFalse(stopped["motor_torque_released"])
        self.assertEqual(driver.gripper_moves, [])
        self.assertEqual(len(runtime.receipts), 1)
        self.assertEqual(runtime.receipts[0][1], "cancelled")

    def test_hardware_fault_aborts_handover_without_moving_gripper(self):
        driver = _FakeDriver()
        runtime = _FakeRuntime(driver, motion_enabled=True, async_actions=False)
        now = [0.0]

        def inject_fault(dt):
            now[0] += dt
            driver.refresh_timestamps()
            if now[0] >= 0.10:
                driver.motor_faults = ("J2:driver_overcurrent",)

        plugin = PiperForceInteractPlugin(runtime, clock=lambda: now[0], sleeper=inject_fault)
        plugin.dispatch("start", {"_tool_name": "force_interact"})
        with self.assertRaisesRegex(RuntimeError, "driver_overcurrent"):
            plugin.dispatch("handover_give", {"_tool_name": "force_interact", "workspace_clear": True})
        self.assertEqual(driver.gripper_moves, [])

    def test_interrupt_during_gripper_and_permission_revocation(self):
        for interrupt in ("stopmotion", "stop", "block_motion", "stop_motion"):
            with self.subTest(interrupt=interrupt):
                driver = _FakeDriver()
                runtime = _FakeRuntime(driver, async_actions=True)
                entered = threading.Event()
                ticks = 0

                def advance(dt):
                    nonlocal ticks
                    ticks += 1
                    driver.refresh_timestamps()
                    if ticks >= 5:
                        driver.gripper_effort_nm = 1.

                def moving(width, torque, **kwargs):
                    entered.set()
                    driver.cancelled.wait(2)
                    raise RuntimeError("Interrupted")

                driver.move_gripper = moving
                card = PiperForceInteractPlugin(runtime, sleeper=advance)
                args = {"_tool_name": "force_interact", "workspace_clear": True}
                card.dispatch("start", args)
                response = card.dispatch("handover_receive", args)
                self.assertTrue(entered.wait(1))
                if interrupt == "block_motion":
                    runtime.motion_permission(interrupt)
                elif interrupt == "stop_motion":
                    self.assertTrue(runtime.dispatch(interrupt, {})["operation_stopping"])
                else:
                    card.dispatch(interrupt, args)
                self.assertTrue(driver.cancelled.is_set())
                runtime.completions.wait()
                self.assertEqual(runtime.receipts[0][:2], (response["action_id"], "cancelled"))
                self.assertFalse(runtime.gate.locked())

    def test_fast_failure_returns_directly(self):
        driver = _FakeDriver()
        driver.gripper_enabled = False
        runtime = _FakeRuntime(driver, async_actions=True)
        card = PiperForceInteractPlugin(runtime)
        args = {"_tool_name": "force_interact", "workspace_clear": True}
        card.dispatch("start", args)
        with self.assertRaisesRegex(RuntimeError, "Gripper disabled"):
            card.dispatch("handover_receive", args)
        runtime.completions.wait()
        self.assertFalse(runtime.receipts)
        self.assertEqual(runtime.completions.snapshot()[-1]["delivery"], "not_required")

    def test_stopmotion_leaves_other_operation_alone(self):
        driver = _FakeDriver()
        runtime = _FakeRuntime(driver)
        card = PiperForceInteractPlugin(runtime)
        with runtime.operation("arm_control", "move"):
            result = card.dispatch("stopmotion", {"_tool_name": "force_interact"})
            self.assertFalse(result["cancel_requested"])
            self.assertFalse(runtime.cancel.is_set())
            self.assertFalse(driver.cancelled.is_set())

    def test_receive_echoed_torque_cannot_confirm_contact(self):
        driver = _FakeDriver()
        driver.gripper_width_mm = 65.
        driver._send_lock = threading.RLock()
        driver._check_cancelled = PiperDriver._check_cancelled.__get__(driver)
        driver._gripper_command = PiperDriver._gripper_command.__get__(driver)
        driver.move_gripper = PiperDriver.move_gripper.__get__(driver)
        driver.arm.GripperCtrl = Mock()
        runtime = _FakeRuntime(driver)
        card = PiperForceInteractPlugin(runtime)
        args = {"_tool_name": "force_interact", "workspace_clear": True}
        card.dispatch("start", args)
        samples = 0

        def advance(dt):
            nonlocal samples
            samples += 1
            driver.refresh_timestamps(samples * .001)
            if samples >= 5:
                driver.arm.efforts_milli[2] = 900

        card._sleep = advance
        card._clock = lambda: samples * .02
        stamps = iter([.02, .02, .03, .04, .33])

        def blocked(dt):
            driver.gripper_width_mm = 28.
            driver.gripper_effort_nm = .5
            driver.now = next(stamps)

        driver.refresh_timestamps(0.)
        with patch("time.monotonic", new=lambda: driver.now), patch("time.time", new=lambda: driver.now), patch(
                "agilex.piper.arm.time.sleep", side_effect=blocked):
            with self.assertRaisesRegex(RuntimeError, "contact unverified"):
                card.dispatch("handover_receive", args)
        self.assertEqual(driver.now, .33)
        self.assertEqual(driver.arm.GripperCtrl.call_args.args[0], 28000)
        self.assertFalse(hasattr(driver, "require_control_permission"))

    def test_give_requires_calibration_and_holds_on_blocked_opening(self):
        runtime = _FakeRuntime(_FakeDriver())
        card = PiperForceInteractPlugin(runtime)
        del runtime.config["force_interact"]["handover_give"]["stall_timeout_s"]
        with self.assertRaisesRegex(ValueError, "stall_timeout_s"):
            card.dispatch("handover_give", dict(workspace_clear=True))
        driver = PiperDriver()
        driver.arm = Mock()
        driver.get_state = runtime.driver.get_state
        driver.gripper_range = lambda: (0., 70.)
        clock = [0.]
        def advance(dt):
            clock[0] += dt
        driver.get_gripper = lambda: GripperState(min(25., 20. + clock[0]*10), .5, True, 0, clock[0])
        with patch("time.time", new=lambda: clock[0]), patch("time.monotonic", new=lambda: clock[0]), patch(
                "time.sleep", new=advance):
            with self.assertRaisesRegex(RuntimeError, "contact unverified"):
                driver.move_gripper(65., require_permission=lambda: None, stall_timeout_s=.3)
        self.assertTrue(.79 <= clock[0] < 1.)
        self.assertEqual(driver.arm.GripperCtrl.call_args.args[0], 25000)

    def test_slow_closing_progress_ignores_echoed_and_negative_effort(self):
        driver = PiperDriver()
        driver.arm = Mock()
        driver.get_state = _FakeDriver().get_state
        driver.gripper_range = lambda: (0., 70.)
        clock = [0.]
        def advance(dt):
            clock[0] += dt
        def feedback():
            width = max(5., 7. - max(0., clock[0] - .2) * 2)
            effort = .5 if clock[0] < .4 else -.5
            return GripperState(width, effort, True, 0, clock[0])
        driver.get_gripper = feedback
        with patch("time.time", new=lambda: clock[0]), patch("time.monotonic", new=lambda: clock[0]), patch(
                "time.sleep", new=advance):
            grip = driver.move_gripper(5., require_permission=lambda: None, stall_timeout_s=.3)
        self.assertEqual(grip.width_mm, 5.)

    def test_interrupt_holds_only_with_permission(self):
        for revoke in (False, True):
            with self.subTest(revoke=revoke):
                driver = PiperDriver()
                driver.arm = Mock()
                driver.get_state = _FakeDriver().get_state
                driver.get_gripper = lambda: GripperState(28., .1, True, 0, time.time())
                driver.gripper_range = lambda: (0., 70.)
                runtime = _FakeRuntime(driver)
                def interrupt(dt):
                    runtime.motion_enabled = not revoke
                    driver.cancel_motion()
                with patch("time.sleep", new=interrupt), self.assertRaisesRegex(RuntimeError, "cancelled"):
                    driver.move_gripper(5., require_permission=runtime.require_motion_permission)
                targets = [c.args[0] for c in driver.arm.GripperCtrl.call_args_list]
                self.assertEqual(targets, [5000, 5000] if revoke else [5000, 5000, 28000])

    def test_revocation_prevents_followup_and_hold(self):
        driver = PiperDriver()
        driver.arm = Mock()
        driver.get_state = _FakeDriver().get_state
        driver.get_gripper = Mock(return_value=GripperState(28., .1, True, 0, time.time()))
        driver.gripper_range = lambda: (0., 70.)
        permission = Mock(side_effect=[None, RuntimeError("revoked"), RuntimeError("revoked")])
        with self.assertRaisesRegex(RuntimeError, "revoked"):
            driver.move_gripper(5., require_permission=permission)
        self.assertEqual([c.args[0] for c in driver.arm.GripperCtrl.call_args_list], [5000])

    def test_effort_delta_helper(self):
        sample = {"joint_effort_nm": [0.1, 0.2, -0.5, 0.0, 0.0, 0.0], "gripper_effort_nm": 0.1}
        delta, src = effort_delta_nm(sample, [0.1, 0.2, 0.0, 0.0, 0.0, 0.0], 0.1)
        self.assertAlmostEqual(delta, 0.5, places=6)
        self.assertEqual(src, "J3")

    def test_only_full_stop_revokes_manual_permission(self):
        from common.vendor_runtime import DriverBundle
        from agilex.piper.unified_control import UnifiedControlPlugin

        driver = _FakeDriver()
        runtime = UnifiedControlPlugin({"async_actions": False, "can_interface": "can0"}, "piper", None)
        runtime.driver = driver
        runtime.motion_enabled = True
        runtime.manual_motion_permission = True
        card = PiperForceInteractPlugin(runtime)

        bundle = DriverBundle([card])
        bundle.start_all()  # Must not raise AttributeError for missing start().
        self.addCleanup(bundle.stop_all)

        card.dispatch("start", {"_tool_name": "force_interact"})
        card.dispatch("stopmotion", {"_tool_name": "force_interact"})
        self.assertTrue(runtime.motion_enabled)
        self.assertTrue(runtime.manual_motion_permission)
        card.dispatch("stop", {"_tool_name": "force_interact"})
        self.assertFalse(runtime.motion_enabled)
        self.assertFalse(runtime.manual_motion_permission)

    def test_read_effort_with_real_piper_sdk_feedback_messages(self):
        try:
            from piper_sdk.piper_msgs.msg_v2.feedback.arm_feedback_high_spd import ArmMsgFeedbackHighSpd
            from piper_sdk.piper_msgs.msg_v2.feedback.arm_feedback_low_spd import ArmMsgFeedbackLowSpd
        except ImportError:
            self.skipTest("piper_sdk not installed in local test environment")

        driver = _FakeDriver()
        now = time.time()
        hi_msgs = [ArmMsgFeedbackHighSpd(can_id=0x251 + i, motor_speed=100, current=1000, pos=0) for i in range(6)]
        for message in hi_msgs:
            message.cal_effort()
        lo_msgs = [ArmMsgFeedbackLowSpd(can_id=0x261 + i, vol=242, foc_temp=36, motor_temp=31, foc_status=0, bus_current=50) for i in range(6)]
        hi_ns = types.SimpleNamespace(time_stamp=now, **{f"motor_{i + 1}": hi_msgs[i] for i in range(6)})
        lo_ns = types.SimpleNamespace(time_stamp=now, **{f"motor_{i + 1}": lo_msgs[i] for i in range(6)})
        driver.arm.GetArmHighSpdInfoMsgs = lambda: hi_ns
        driver.arm.GetArmLowSpdInfoMsgs = lambda: lo_ns
        driver.refresh_timestamps(now)

        snap = driver.get_effort(now=now)
        self.assertEqual(snap["joint_effort_nm"], [round(1.18125, 4)] * 3 + [round(.95844, 4)] * 3)
        self.assertEqual(snap["motor_current_a"], [1.] * 6)
        self.assertEqual(snap["motor_speed_rad_s"], [0.1] * 6)
        self.assertEqual(snap["bus_voltage_v"], [24.2] * 6)
        self.assertEqual(snap["motor_temp_c"], [31.0] * 6)
        self.assertEqual(snap["foc_temp_c"], [36.0] * 6)
        self.assertEqual(snap["collision_joints"], [])
        self.assertEqual(snap["stall_joints"], [])


if __name__ == "__main__":
    unittest.main()
