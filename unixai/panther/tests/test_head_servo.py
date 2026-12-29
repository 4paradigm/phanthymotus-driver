"""Offline unit tests for Panther's head_servo continuous head velocity card."""

from __future__ import annotations

import io
import json
import math
import queue
import re
import sys
import threading
import time
import unittest
from contextlib import redirect_stdout
from pathlib import Path
from types import ModuleType, SimpleNamespace as NS
from unittest.mock import Mock, patch

import yaml

DRIVER = Path(__file__).resolve().parents[1]
ROOT = DRIVER.parents[1]
for path in (str(ROOT), str(DRIVER)):
    if path not in sys.path:
        sys.path.insert(0, path)

import device as device_module
import head_servo as head_servo_module
import plugins
from common.vendor_runtime import DriverBundle
from head_servo import HeadServoPlugin, INPUT_TOPIC, ZERO, descriptor


def _real_config() -> dict:
    return yaml.safe_load((DRIVER / "config.yaml").read_text(encoding="utf-8"))


class FakeHeadDevice:
    head_check_available = device_module.PantherDevice.head_check_available
    head = device_module.PantherDevice.head

    def __init__(self):
        self._head_arb_lock = threading.RLock()
        self._head_lock = threading.RLock()
        self._head_active = None
        self._head_servo = None
        self._closed = False
        self._cfg = {
            "plugins": {
                "head": {
                    "yaw_min_deg": -90.0,
                    "yaw_max_deg": 90.0,
                    "pitch_min_deg": -86.0,
                    "pitch_max_deg": 20.0,
                    "high_speed_deg_s": 20.0,
                    "low_speed_deg_s": 10.0,
                    "publish_rate_hz": 20.0,
                    "home_pose_deg": {"yaw_deg": 0.0, "pitch_deg": 0.0},
                },
                "head_servo": {
                    "enabled": True,
                    "dry_run": False,
                    "expected_hz": 10.0,
                    "max_wy_rad_s": 0.30,
                    "max_wz_rad_s": 0.30,
                    "angular_acceleration_rad_s2": 1.0,
                    "max_lead_deg": 5.0,
                },
            }
        }
        self.measured = (0.0, 0.0)
        self.limits = (
            (math.radians(-90.0), math.radians(90.0)),
            (math.radians(-86.0), math.radians(20.0)),
        )
        self.matched = True
        self.fail_state = False
        self.published = []  # list of (yaw_rad, pitch_rad, moving)
        self.head_servo_prepare = Mock()
        self._ensure_motion_ready = Mock()
        self._head_impl = Mock(return_value={"state": "queued"})

    def schema_joint_limits_deg(self) -> dict[str, tuple[float, float]]:
        return {}

    def head_servo_state(self, *, dry_run: bool = False, max_age_s: float = 0.5):
        if self.fail_state and not dry_run:
            raise RuntimeError("fresh /joint_states with head joints is required for head_servo")
        return self.measured, self.limits, self.fail_state

    def head_servo_publish(
        self, yaw_rad: float, pitch_rad: float, *, moving: bool = True
    ) -> bool:
        if moving and not self.matched:
            raise RuntimeError("head command subscriber disappeared")
        self.published.append((float(yaw_rad), float(pitch_rad), bool(moving)))
        return self.matched


class Clock:
    def __init__(self):
        self.now = 10.0

    def mono(self):
        return self.now

    def wall(self):
        return self.now + 1000.0

    def advance(self, seconds: float):
        self.now += seconds


def make_cmd(clock: Clock, seq: int = 1, values=None, ttl_ms: int = 300, **overrides) -> dict:
    wall = int(clock.wall() * 1000)
    return dict(
        schema="motus.control/1",
        mode="twist",
        dof=6,
        source="actucore_navi",
        seq=seq,
        values=values if values is not None else [0.0, 0.0, 0.0, 0.0, 0.2, 0.3],
        stamp_ms=wall,
        obs_stamp_ms=wall,
        ttl_ms=ttl_ms,
        **overrides,
    )


class HeadServoSchemaTest(unittest.TestCase):
    def test_config_defaults_to_live_and_manifest_declares_head_servo(self):
        cfg = _real_config()
        self.assertIs(cfg["plugins"]["head_servo"]["enabled"], True)
        self.assertIs(cfg["plugins"]["head_servo"]["dry_run"], False)
        self.assertEqual(cfg["plugins"]["head_servo"]["max_wy_rad_s"], 0.30)
        self.assertEqual(cfg["plugins"]["head_servo"]["max_wz_rad_s"], 0.30)
        driver_yaml = yaml.safe_load((DRIVER / "driver.yaml").read_text(encoding="utf-8"))
        self.assertIn({"name": "head_servo", "type": "actuator"}, driver_yaml["cards"])
        self.assertIn("head servo", driver_yaml["description"].lower())
        dockerfile = (DRIVER / "Dockerfile").read_text(encoding="utf-8")
        self.assertIn("servo_stream.py", dockerfile)
        self.assertIn("head_servo.py", dockerfile)

        device = FakeHeadDevice()
        minimal_cfg = {
            "plugins": {
                "head": cfg["plugins"]["head"],
                "head_servo": cfg["plugins"]["head_servo"],
            }
        }
        built = plugins.build_plugins(minimal_cfg, "test", device)
        bundle = DriverBundle(built)
        tools = {tool["name"]: tool for tool in bundle.get_all_tools()}
        self.assertIn("head_servo", tools)
        tool = tools["head_servo"]

        encoded = json.dumps(tool, allow_nan=False)
        self.assertIsNone(re.search(r"[\u4e00-\u9fff]", encoded))
        self.assertNotIn("confirm_motion", encoded)
        self.assertEqual(tool["type"], "actuator")
        self.assertFalse(tool["multiInstance"])
        self.assertEqual(
            tool["topic_in"],
            [{"format": "control/head_velocity", "default_topic": INPUT_TOPIC}],
        )
        self.assertEqual(tool["inputSchema"]["x-resource"], "head")
        self.assertEqual(
            tool["inputSchema"]["x-hooks"],
            {
                "on_interrupt_motion": {"action": "pause"},
                "on_interrupt_all": {"action": "pause"},
            },
        )
        iface = tool["control_interface"]
        self.assertEqual(iface["control_interface"], "motus.control/1")
        self.assertEqual(iface["frame"], "link_head0")
        self.assertEqual(iface["mode"], "twist")
        self.assertEqual(iface["limits"]["lower"][:4], [0.0, 0.0, 0.0, 0.0])
        self.assertEqual(iface["limits"]["upper"][:4], [0.0, 0.0, 0.0, 0.0])
        self.assertGreater(iface["limits"]["upper"][4], 0.0)
        self.assertGreater(iface["limits"]["upper"][5], 0.0)
        self.assertAlmostEqual(iface["limits"]["max_delta_per_step"][4], 0.10, places=6)
        self.assertAlmostEqual(iface["limits"]["max_delta_per_step"][5], 0.10, places=6)
        self.assertEqual(iface["rate"]["max_hz"], 20.0)
        self.assertEqual(iface["rate"]["expected_hz"], 10.0)
        self.assertEqual(iface["rate"]["max_obs_age_ms"], head_servo_module.MAX_OBS_AGE_MS)
        self.assertEqual(iface["rate"]["max_obs_age_ms"], 500)

    def test_descriptor_rejects_speeds_above_head_limit_and_invalid_lead(self):
        head_cfg = _real_config()["plugins"]["head"]
        with self.assertRaisesRegex(ValueError, "exceeds Panther head limits"):
            descriptor({"max_wz_rad_s": 1.0}, head_cfg)
        with self.assertRaisesRegex(ValueError, "exceeds Panther head limits"):
            descriptor({"expected_hz": 30.0}, head_cfg)
        device = FakeHeadDevice()
        with self.assertRaisesRegex(ValueError, "max_lead_deg"):
            HeadServoPlugin(device, {"max_lead_deg": 25.0})
        with self.assertRaisesRegex(ValueError, "FEEDBACK_MAX_AGE_S"):
            HeadServoPlugin(device, {"max_lead_deg": 1.0})

        device_no_head = FakeHeadDevice()
        device_no_head._cfg = {"plugins": {}}
        tolerated = HeadServoPlugin(device_no_head, {"dry_run": True})
        self.assertIs(tolerated._dry_run, True)

    def test_dry_run_config_toggle_and_validation(self):
        device = FakeHeadDevice()
        servo = HeadServoPlugin(device, {"dry_run": False})
        self.assertIs(servo._dry_run, False)
        toggled = servo.dispatch("config", {"dry_run": True})
        self.assertEqual(toggled["state"], "idle")
        self.assertIs(toggled["dry_run"], True)
        restored = servo.dispatch("config", {"dry_run": False})
        self.assertEqual(restored["state"], "idle")
        self.assertIs(restored["dry_run"], False)
        bad = servo.dispatch("config", {"dry_run": "no"})
        self.assertEqual(bad["state"], "error")
        self.assertIn("boolean", bad["error"])
        self.assertIs(servo._dry_run, False)

    def test_head_servo_skipped_when_head_disabled(self):
        device = FakeHeadDevice()
        buf = io.StringIO()
        with redirect_stdout(buf):
            built = plugins.build_plugins(
                {"plugins": {"head": {"enabled": False}, "head_servo": {"enabled": True}}},
                "test",
                device,
            )
        tool_names = [tool["name"] for tool in DriverBundle(built).get_all_tools()]
        self.assertNotIn("head_servo", tool_names)
        self.assertIsNone(device._head_servo)
        self.assertIn("plugins.head is disabled; skipping head_servo registration", buf.getvalue())


class HeadServoStreamTest(unittest.TestCase):
    def setUp(self):
        self.clock = Clock()
        self.patch_mono = patch("head_servo.time.monotonic", self.clock.mono)
        self.patch_wall = patch("head_servo.time.time", self.clock.wall)
        self.patch_mono.start()
        self.patch_wall.start()
        self.addCleanup(self.patch_mono.stop)
        self.addCleanup(self.patch_wall.stop)
        self.device = FakeHeadDevice()
        self.servo = HeadServoPlugin(
            self.device, self.device._cfg["plugins"]["head_servo"]
        )
        self.device._head_servo = self.servo
        self.servo._running = True
        self.servo._arm()
        self.servo._inbox = queue.Queue()

    def send(self, message):
        self.servo._inbox.put((message, self.clock.mono()))
        self.servo._step()

    def test_integrates_wy_wz_with_lead_and_joint_limit_clamping(self):
        # max_delta_per_step = 1.0 / expected_hz (10 Hz) = 0.10 rad/s.
        self.send(make_cmd(self.clock, seq=1, values=[0, 0, 0, 0, 0.3, 0.3]))
        self.assertEqual(len(self.device.published), 1)
        yaw1, pitch1, moving1 = self.device.published[-1]
        self.assertTrue(moving1)
        # First step applies ramp-limited wy=0.10, wz=0.10 over dt=0.1s -> 0.01 rad each.
        self.assertAlmostEqual(yaw1, 0.01, places=5)
        self.assertAlmostEqual(pitch1, 0.01, places=5)

        # Repeatedly drive yaw while measured feedback stays at 0 -> velocity-proportional
        # directional lead caps at 0.30 * LEAD_HORIZON_S (strictly <= max_lead_rad).
        max_lead = math.radians(5.0)
        expected_lead = min(max_lead, 0.30 * head_servo_module.LEAD_HORIZON_S)
        for seq in range(2, 25):
            self.clock.advance(0.1)
            self.send(make_cmd(self.clock, seq=seq, values=[0, 0, 0, 0, 0.0, 0.30]))
        last_yaw, _, _ = self.device.published[-1]
        self.assertLessEqual(last_yaw, max_lead + 1e-6)
        self.assertAlmostEqual(last_yaw, expected_lead, places=6)

        # Near upper pitch limit (20 deg), target must not exceed configured/live limit.
        self.device.measured = (0.0, math.radians(19.0))
        self.servo._target = None
        self.clock.advance(0.1)
        self.send(make_cmd(self.clock, seq=30, values=[0, 0, 0, 0, 0.30, 0.0]))
        for seq in range(31, 45):
            self.clock.advance(0.1)
            self.send(make_cmd(self.clock, seq=seq, values=[0, 0, 0, 0, 0.30, 0.0]))
        _, last_pitch, _ = self.device.published[-1]
        self.assertLessEqual(last_pitch, math.radians(20.0) + 1e-9)

    def test_lead_clamp_scales_with_commanded_velocity_and_respects_max_lead_cap(self):
        # Low-speed command must keep lead proportional to |w| * LEAD_HORIZON_S,
        # never inflating to the 5 deg hard cap while the joint lags behind.
        low_w = 0.05
        expected_low_lead = low_w * head_servo_module.LEAD_HORIZON_S
        for seq in range(1, 16):
            if seq > 1:
                self.clock.advance(0.1)
            self.send(make_cmd(self.clock, seq=seq, values=[0, 0, 0, 0, 0.0, low_w]))
        low_yaw, _, moving = self.device.published[-1]
        self.assertTrue(moving)
        self.assertAlmostEqual(low_yaw, expected_low_lead, places=6)
        self.assertLess(low_yaw, math.radians(1.0))

        # Tighter configured max_lead_deg still caps high-speed velocity-proportional lead.
        tight_cfg = {**self.device._cfg["plugins"]["head_servo"], "max_lead_deg": 3.0}
        tight_servo = HeadServoPlugin(self.device, tight_cfg)
        tight_servo._running = True
        tight_servo._arm()
        tight_servo._inbox = queue.Queue()
        self.assertGreater(0.30 * head_servo_module.LEAD_HORIZON_S, math.radians(3.0))
        for seq in range(1, 15):
            self.clock.advance(0.1)
            tight_servo._inbox.put(
                (make_cmd(self.clock, seq=seq, values=[0, 0, 0, 0, 0.0, 0.30]), self.clock.mono())
            )
            tight_servo._step()
        tight_yaw, _, _ = self.device.published[-1]
        self.assertAlmostEqual(tight_yaw, math.radians(3.0), places=6)

        # Reversing velocity must drop positive lead immediately instead of holding ahead.
        for seq in range(20, 35):
            self.clock.advance(0.1)
            self.send(make_cmd(self.clock, seq=seq, values=[0, 0, 0, 0, 0.0, 0.30]))
        self.assertGreater(self.device.published[-1][0], 0.0)
        for seq in range(35, 50):
            self.clock.advance(0.1)
            self.send(make_cmd(self.clock, seq=seq, values=[0, 0, 0, 0, 0.0, -0.30]))
        rev_yaw, _, _ = self.device.published[-1]
        self.assertLess(self.servo._values[5], 0.0)
        self.assertLessEqual(rev_yaw, 0.0)
        self.assertAlmostEqual(
            rev_yaw,
            max(-math.radians(5.0), self.servo._values[5] * head_servo_module.LEAD_HORIZON_S),
            places=6,
        )

    def test_single_axis_motion_latches_stationary_axis_without_drift(self):
        # Pure yaw command latches pitch at measured 0.0 and ignores subsequent drift.
        self.device.measured = (0.0, 0.0)
        self.send(make_cmd(self.clock, seq=1, values=[0, 0, 0, 0, 0.0, 0.30]))
        self.assertAlmostEqual(self.device.published[-1][1], 0.0, places=6)
        for seq, pitch_drift in ((2, 0.01), (3, 0.03), (4, 0.05)):
            self.device.measured = (0.0, pitch_drift)
            self.clock.advance(0.1)
            self.send(make_cmd(self.clock, seq=seq, values=[0, 0, 0, 0, 0.0, 0.30]))
            self.assertAlmostEqual(self.device.published[-1][1], 0.0, places=6)

        # Dual-axis -> pure yaw transition drops pitch forward lead and latches at current pose.
        self.device.measured = (0.0, 0.0)
        self.servo._on_hold()
        self.clock.advance(0.1)
        self.send(make_cmd(self.clock, seq=5, values=[0, 0, 0, 0, 0.2, 0.2]))
        self.assertGreater(self.device.published[-1][1], 0.0)
        self.device.measured = (0.01, 0.005)
        self.clock.advance(0.1)
        self.send(make_cmd(self.clock, seq=6, values=[0, 0, 0, 0, 0.0, 0.2]))
        self.assertAlmostEqual(self.device.published[-1][1], 0.005, places=6)
        self.device.measured = (0.02, 0.02)
        self.clock.advance(0.1)
        self.send(make_cmd(self.clock, seq=7, values=[0, 0, 0, 0, 0.0, 0.2]))
        self.assertAlmostEqual(self.device.published[-1][1], 0.005, places=6)

    def test_expected_hz_ramp_and_high_rate_admission_cap(self):
        # Per-step ramp is acceleration / expected_hz (1.0 / 10.0 = 0.10 rad/s/step).
        prev_wy = 0.0
        prev_wz = 0.0
        for seq in range(1, 4):
            if seq > 1:
                self.clock.advance(0.1)
            self.send(make_cmd(self.clock, seq=seq, values=[0, 0, 0, 0, 0.30, 0.30]))
            wy, wz = self.servo._values[4], self.servo._values[5]
            self.assertAlmostEqual(wy - prev_wy, 0.10, places=6)
            self.assertAlmostEqual(wz - prev_wz, 0.10, places=6)
            prev_wy, prev_wz = wy, wz
        self.assertAlmostEqual(self.servo._values[4], 0.3, places=6)
        self.assertAlmostEqual(self.servo._values[5], 0.3, places=6)

        # Reset via explicit zero (which must bypass the admission cap immediately).
        self.clock.advance(0.02)
        self.send(make_cmd(self.clock, seq=7, values=list(ZERO)))
        self.assertEqual(self.servo._values, ZERO)
        self.assertFalse(self.device.published[-1][2])

        # Flooding at 40 Hz (every 25 ms) is throttled to MAX_HZ (20 Hz, 50 ms).
        self.clock.advance(0.1)
        applied_before = self.servo._applied
        for seq in range(8, 11):
            if seq > 8:
                self.clock.advance(0.025)
            self.send(make_cmd(self.clock, seq=seq, values=[0, 0, 0, 0, 0.30, 0.30]))
        self.assertAlmostEqual(self.servo._values[4], 0.20, places=6)
        self.assertAlmostEqual(self.servo._values[5], 0.20, places=6)
        for seq in range(11, 13):
            self.clock.advance(0.025)
            self.send(make_cmd(self.clock, seq=seq, values=[0, 0, 0, 0, 0.30, 0.30]))
        self.assertAlmostEqual(self.servo._values[4], 0.30, places=6)
        self.assertAlmostEqual(self.servo._values[5], 0.30, places=6)
        self.assertEqual(self.servo._applied - applied_before, 3)

    def test_jittered_10hz_navi_stream_produces_zero_command_expiry_holds(self):
        # Exact inter-arrival jitter pattern and obs ages observed from live ActuCore
        # Navi (10 Hz, ttl_ms=200) on t-desktop; 20 Hz admission must never ratchet
        # into false command-expiry holds.
        dts = [
            0.092, 0.106, 0.101, 0.094, 0.114, 0.094, 0.102, 0.091, 0.129,
            0.071, 0.107, 0.093, 0.109, 0.104, 0.097, 0.089, 0.115, 0.093,
        ]
        obs_ages_ms = [
            48, 140, 247, 48, 142, 256, 56, 158, 24,
            153, 224, 105, 199, 100, 204, 66, 155, 312, 77,
        ]
        self.clock.advance(0.4)  # Ensure oldest obs_stamp_ms >= arm min_stamp_ms.
        seq = 1
        first_wall = int(self.clock.wall() * 1000)
        first_cmd = make_cmd(
            self.clock,
            seq=seq,
            values=[0.0, 0.0, 0.0, 0.0, 0.0, -0.30],
            ttl_ms=200,
        )
        first_cmd["obs_stamp_ms"] = first_wall - obs_ages_ms[0]
        self.servo._inbox.put((first_cmd, self.clock.mono()))
        self.servo._step()
        for dt, obs_age in zip(dts, obs_ages_ms[1:]):
            remaining = dt
            while remaining > 0.01:
                self.clock.advance(0.01)
                remaining -= 0.01
                self.servo._step()
            self.clock.advance(remaining)
            seq += 1
            wall = int(self.clock.wall() * 1000)
            cmd = make_cmd(
                self.clock,
                seq=seq,
                values=[0.0, 0.0, 0.0, 0.0, 0.0, -0.30],
                ttl_ms=200,
            )
            cmd["obs_stamp_ms"] = wall - obs_age
            self.servo._inbox.put((cmd, self.clock.mono()))
            self.servo._step()
        self.assertEqual(self.servo._holds, 0)
        self.assertEqual(self.servo._rejected, 0)
        self.assertEqual(self.servo.info()["state"], "running")

    def test_rejects_unsupported_axes_and_invalid_commands(self):
        bad = [
            {"values": [0.1, 0, 0, 0, 0, 0]},
            {"values": [0, 0.1, 0, 0, 0, 0]},
            {"values": [0, 0, 0.1, 0, 0, 0]},
            {"values": [0, 0, 0, 0.1, 0, 0]},
            {"values": [float("nan")] * 6},
            {"stamp_ms": 0},
            {"obs_stamp_ms": 0},
            {"obs_stamp_ms": None},
            {"obs_stamp_ms": int(self.clock.wall() * 1000) - 550},
            {"stamp_ms": int(self.clock.wall() * 1000) + 120},
            {"ttl_ms": 10000},
            {"schema": "other"},
        ]
        for idx, patch_fields in enumerate(bad, start=1):
            msg = make_cmd(self.clock, seq=idx)
            msg.update(patch_fields)
            self.send(msg)
        self.assertEqual(self.servo._applied, 0)
        self.assertTrue(all(not moving for _y, _p, moving in self.device.published))

    def test_explicit_zero_emits_feedback_anchored_hold(self):
        self.device.measured = (0.0, 0.0)
        self.send(make_cmd(self.clock, seq=1, values=[0, 0, 0, 0, 0.2, 0.2]))
        self.assertTrue(self.device.published[-1][2])

        # Entering hold latches the measured pose once.
        self.device.measured = (0.008, 0.006)
        self.send(make_cmd(self.clock, seq=2, values=list(ZERO)))
        yaw, pitch, moving = self.device.published[-1]
        self.assertFalse(moving)
        self.assertAlmostEqual(yaw, 0.008)
        self.assertAlmostEqual(pitch, 0.006)

        # Subsequent hold ticks must keep the latched setpoint fixed even if measured drifts.
        for drift in ((0.02, 0.03), (0.04, 0.05), (0.06, 0.07)):
            self.device.measured = drift
            self.clock.advance(0.06)
            self.servo._step()
            yaw, pitch, moving = self.device.published[-1]
            self.assertFalse(moving)
            self.assertAlmostEqual(yaw, 0.008)
            self.assertAlmostEqual(pitch, 0.006)

    def test_watchdog_after_nonzero_command_publishes_feedback_anchored_hold(self):
        self.device.measured = (0.0, 0.0)
        self.send(make_cmd(self.clock, seq=1, values=[0, 0, 0, 0, 0.2, 0.2], ttl_ms=500))
        self.assertTrue(self.device.published[-1][2])
        self.assertEqual(self.servo.info()["state"], "running")

        # Robot moved slightly while pursuing the prior target; stream now goes silent > 300ms.
        self.device.measured = (0.012, 0.009)
        self.clock.advance(0.35)
        self.servo._step()

        yaw, pitch, moving = self.device.published[-1]
        self.assertFalse(moving)
        self.assertAlmostEqual(yaw, 0.012)
        self.assertAlmostEqual(pitch, 0.009)
        self.assertEqual(self.servo.info()["state"], "ready")
        self.assertGreaterEqual(self.servo._holds, 1)

        # Gravity/backlash drift during idle hold must not shift the latched hold setpoint.
        self.device.measured = (0.05, 0.04)
        self.clock.advance(0.06)
        self.servo._step()
        yaw2, pitch2, moving2 = self.device.published[-1]
        self.assertFalse(moving2)
        self.assertAlmostEqual(yaw2, 0.012)
        self.assertAlmostEqual(pitch2, 0.009)

    def test_pause_and_stop_publish_hold_and_detect_unconfirmed_stop(self):
        self.device.measured = (0.05, -0.02)
        self.send(make_cmd(self.clock, seq=1, values=[0, 0, 0, 0, 0.1, 0.1]))
        self.assertTrue(self.device.published[-1][2])

        # Explicit pause must emit a feedback-anchored hold command.
        self.device.measured = (0.06, -0.01)
        self.servo._process = NS(is_alive=lambda: True)
        # Pump _step so confirmed hold count reaches 3 during _halt wait.
        with patch.object(self.servo._stopped, "wait", side_effect=lambda _t=None: (
            self.clock.advance(0.06), self.servo._step(),
            self.clock.advance(0.06), self.servo._step(),
        )):
            paused = self.servo.dispatch("pause", {})
        self.assertEqual(paused["state"], "paused")
        self.assertTrue(paused["stop_confirmed"])
        self.assertFalse(self.device.published[-1][2])
        self.assertAlmostEqual(self.device.published[-1][0], 0.06)
        self.assertAlmostEqual(self.device.published[-1][1], -0.01)

        # Resume, send motion, then lose subscriber -> pause must surface stop_unconfirmed.
        resumed = self.servo.dispatch("resume", {})
        self.assertEqual(resumed["state"], "ready")
        self.send(make_cmd(self.clock, seq=2, values=[0, 0, 0, 0, 0.1, 0.1]))
        self.device.matched = False
        with patch.object(self.servo._stopped, "wait", return_value=False):
            unconfirmed = self.servo.dispatch("pause", {})
        self.assertEqual(unconfirmed["state"], "stop_unconfirmed")
        self.assertFalse(unconfirmed["stop_confirmed"])
        # Config must be refused while stop is unconfirmed.
        err = self.servo.dispatch("config", {"dry_run": True})
        self.assertEqual(err["state"], "error")

    def test_explicit_head_command_arbitrates_and_refuses_unconfirmed_handover(self):
        self.device.measured = (0.1, 0.0)
        self.send(make_cmd(self.clock, seq=1, values=[0, 0, 0, 0, 0.0, 0.2]))
        result = self.device.head({"action": "look", "yaw_deg": 0.0, "pitch_deg": 0.0})
        self.assertEqual(result["state"], "queued")
        self.assertEqual(self.device._ensure_motion_ready.call_count, 1)
        self.assertFalse(self.servo._reserved)
        self.assertTrue(self.servo._stop_confirmed)
        self.assertFalse(self.device.published[-1][2])

        # A head look arriving when head_servo already holds a confirmed stop proceeds immediately.
        self.device._head_impl.reset_mock()
        res_after_stop = self.device.head({"action": "look", "yaw_deg": 5.0, "pitch_deg": 0.0})
        self.assertEqual(res_after_stop["state"], "queued")
        self.device._head_impl.assert_called_once()

        # Re-arm and break subscriber -> explicit head motion must be refused,
        # while explicit head stop/cancel must still succeed and report servo hold state.
        self.servo._arm()
        self.device.matched = False
        with self.assertRaisesRegex(RuntimeError, "hold is unconfirmed"):
            self.device.head({"action": "look", "yaw_deg": 0.0, "pitch_deg": 0.0})
        self.device._head_impl.return_value = {"state": "idle", "stopped": True}
        stopped = self.device.head({"action": "stop"})
        self.assertEqual(stopped["state"], "idle")
        self.assertTrue(stopped["stopped"])
        self.assertFalse(stopped["head_servo"]["stop_confirmed"])
        self.assertTrue(stopped["head_servo"]["reserved"])

    def test_head_gesture_and_head_servo_arbitrate_shared_head_lock(self):
        from common.snapshot_archive import CompletionGate

        dev = object.__new__(device_module.PantherDevice)
        dev._lock = threading.RLock()
        dev._head_lock = threading.RLock()
        dev._head_arb_lock = threading.RLock()
        dev._head_gesture_gate = CompletionGate()
        dev._head_active = None
        dev._closed = False
        dev._cfg = self.device._cfg
        dev._model_joint_limits = {
            "joint_head0": (math.radians(-19.94), math.radians(85.94)),
            "joint_head1": (math.radians(-90.0), math.radians(90.0)),
        }
        dev._joint_limits = dict(dev._model_joint_limits)
        dev._cache = {}
        dev._head_pub = NS(get_subscription_count=lambda: 1, publish=lambda _msg: None)
        dev.head_servo_state = self.device.head_servo_state
        dev.head_servo_publish = self.device.head_servo_publish
        dev.head_servo_prepare = Mock()

        servo = HeadServoPlugin(dev, dev._cfg["plugins"]["head_servo"])
        dev._head_servo = servo
        servo._running = True
        servo._arm()

        # Starting a gesture worker pauses head_servo when hold confirms.
        ran = threading.Event()
        active = {"action_id": "g1", "stop": threading.Event(), "thread": None}
        dev._start_head_worker(active, lambda: ran.set(), (), "test_head_gesture")
        self.assertTrue(ran.wait(timeout=2.0))
        active["thread"].join(timeout=2.0)
        self.assertFalse(servo.reserved)
        self.assertTrue(servo._stop_confirmed)

        # While an explicit head/head_gesture worker is active, head_servo refuses arming.
        dev._head_active = {"action_id": "g_busy", "stop": threading.Event()}
        with self.assertRaisesRegex(RuntimeError, "explicit head motion is still active"):
            dev.head_check_available("head_servo")
        dev._head_active = None

        # Unconfirmed servo hold blocks _start_head_worker, while head_gesture stop still succeeds.
        servo._arm()
        self.device.matched = False
        blocked = {"action_id": "g2", "stop": threading.Event(), "thread": None}
        with self.assertRaisesRegex(RuntimeError, "hold is unconfirmed"):
            dev._start_head_worker(blocked, lambda: None, (), "test_head_gesture_blocked")
        self.assertIsNone(dev._head_active)
        stopped = dev.head_gesture({"action": "stop"})
        self.assertEqual(stopped["state"], "idle")
        self.assertFalse(stopped["head_servo"]["stop_confirmed"])
        self.assertTrue(stopped["head_servo"]["reserved"])

    def test_ttl_expiry_publishes_hold_and_config_toggle_after_stop(self):
        self.device.measured = (0.02, 0.01)
        self.send(make_cmd(self.clock, seq=1, values=[0, 0, 0, 0, 0.1, 0.1], ttl_ms=80))
        self.clock.advance(0.1)
        self.servo._step()
        self.assertFalse(self.device.published[-1][2])
        self.assertAlmostEqual(self.device.published[-1][0], 0.02)

        with patch.object(self.servo._stopped, "wait", side_effect=lambda _t=None: (
            self.clock.advance(0.06), self.servo._step(),
            self.clock.advance(0.06), self.servo._step(),
        )):
            stopped = self.servo.dispatch("stop", {})
        self.assertEqual(stopped["state"], "idle")
        self.assertTrue(stopped["stop_confirmed"])

        toggled = self.servo.dispatch("config", {"dry_run": True})
        self.assertEqual(toggled["state"], "idle")
        self.assertIs(toggled["dry_run"], True)
        # Bare config call without arguments must return current info(), not an error.
        noop = self.servo.dispatch("config", {})
        self.assertEqual(noop["state"], "idle")
        self.assertIs(noop["dry_run"], True)

    def test_watchdog_and_pause_publish_fallback_hold_when_joint_states_fail(self):
        # Issue a nonzero command so the controller receives a forward lead target,
        # while last_safe_hold records the verified measured pose (0.04, -0.02).
        self.device.measured = (0.04, -0.02)
        self.send(make_cmd(self.clock, seq=1, values=[0, 0, 0, 0, 0.2, 0.2], ttl_ms=500))
        fwd_yaw, fwd_pitch, fwd_moving = self.device.published[-1]
        self.assertTrue(fwd_moving)
        self.assertGreater(fwd_yaw, 0.04)
        self.assertGreater(fwd_pitch, -0.02)

        # Now /joint_states stalls -> watchdog must still publish the last verified
        # safe pose (pulling the controller off the forward lead target) and surface the error.
        self.device.fail_state = True
        before = len(self.device.published)
        self.clock.advance(0.35)
        self.servo._step()
        self.assertGreater(len(self.device.published), before)
        hold_yaw, hold_pitch, hold_moving = self.device.published[-1]
        self.assertFalse(hold_moving)
        self.assertAlmostEqual(hold_yaw, 0.04)
        self.assertAlmostEqual(hold_pitch, -0.02)
        self.assertFalse(self.servo._stop_confirmed)
        self.assertIn("/joint_states", self.servo.info()["error"])

        # Explicit pause with failing feedback must also publish the fallback hold
        # and report stop_unconfirmed rather than silently claiming a confirmed stop.
        before_pause = len(self.device.published)
        with patch.object(self.servo._stopped, "wait", return_value=False):
            paused = self.servo.dispatch("pause", {})
        self.assertGreater(len(self.device.published), before_pause)
        self.assertEqual(paused["state"], "stop_unconfirmed")
        self.assertFalse(paused["stop_confirmed"])
        self.assertFalse(self.device.published[-1][2])
        self.assertAlmostEqual(self.device.published[-1][0], 0.04)
        self.assertAlmostEqual(self.device.published[-1][1], -0.02)

    def test_receiver_exit_emits_hold_pauses_and_blocks_resume(self):
        self.device.measured = (0.03, -0.01)
        self.servo._process = NS(is_alive=lambda: True)
        self.send(make_cmd(self.clock, seq=1, values=[0, 0, 0, 0, 0.2, 0.2], ttl_ms=500))
        self.assertTrue(self.device.published[-1][2])

        # Receiver dies mid-stream -> _step must pause, record error, and emit hold.
        self.servo._process = NS(is_alive=lambda: False)
        before = len(self.device.published)
        self.clock.advance(0.06)
        self.servo._step()
        self.assertTrue(self.servo._paused)
        self.assertIn("receiver exited", self.servo.info()["error"])
        self.assertGreater(len(self.device.published), before)
        self.assertFalse(self.device.published[-1][2])

        # Once hold is confirmed, resume must still be refused until stop+start.
        self.clock.advance(0.06); self.servo._step()
        self.clock.advance(0.06); self.servo._step()
        self.assertTrue(self.servo._stop_confirmed)
        res = self.servo.dispatch("resume", {})
        self.assertEqual(res["state"], "error")
        self.assertIn("receiver exited", res["error"])

    def test_unmatched_stop_keeps_reserved_and_terminates_worker_thread(self):
        self.device.measured = (0.01, 0.01)
        self.send(make_cmd(self.clock, seq=1, values=[0, 0, 0, 0, 0.1, 0.1], ttl_ms=500))
        self.servo._thread_end.clear()
        worker = threading.Thread(target=self.servo._loop, daemon=True)
        self.servo._thread = worker
        worker.start()

        self.device.matched = False
        with patch.object(self.servo._stopped, "wait", return_value=False):
            result = self.servo.dispatch("stop", {})
        self.assertEqual(result["state"], "stop_unconfirmed")
        self.assertTrue(result["reserved"])
        self.assertFalse(result["stop_confirmed"])
        self.assertFalse(worker.is_alive())
        self.assertIsNone(self.servo._thread)

        # Once the subscriber returns, a second stop confirms hold synchronously and releases ownership.
        self.device.matched = True
        with patch("servo_stream.time.sleep", self.clock.advance):
            recovered = self.servo.dispatch("stop", {})
        self.assertEqual(recovered["state"], "idle")
        self.assertFalse(recovered["reserved"])
        self.assertTrue(recovered["stop_confirmed"])

    def test_loop_error_on_republish_pauses_and_emits_hold(self):
        self.device.measured = (0.04, -0.01)
        self.send(make_cmd(self.clock, seq=1, values=[0, 0, 0, 0, 0.2, 0.2], ttl_ms=500))
        self.assertEqual(self.servo.info()["state"], "running")

        # Lose subscriber before the next republish slot: _loop catches RuntimeError from
        # _republish_active -> head_servo_publish, pauses, records error, and emits a hold.
        self.device.matched = False
        self.clock.advance(0.06)
        self.servo._thread_end.clear()
        calls = 0

        def one_iteration(_timeout=None):
            nonlocal calls
            calls += 1
            return calls > 1

        before = len(self.device.published)
        with patch.object(self.servo._thread_end, "wait", side_effect=one_iteration):
            self.servo._loop()
        self.assertTrue(self.servo._paused)
        self.assertIn("subscriber disappeared", self.servo.info()["error"])
        self.assertGreater(len(self.device.published), before)
        self.assertFalse(self.device.published[-1][2])

    def test_dry_run_hold_surfaces_feedback_error_and_stays_unconfirmed(self):
        dry_servo = HeadServoPlugin(self.device, {"dry_run": True})
        dry_servo._running = True
        dry_servo._arm()
        # Stale feedback in dry-run must NOT silently report stop_confirmed=True.
        self.device.fail_state = True
        with patch.object(dry_servo._stopped, "wait", return_value=False):
            paused = dry_servo.dispatch("pause", {})
        self.assertEqual(paused["state"], "stop_unconfirmed")
        self.assertFalse(paused["stop_confirmed"])
        self.assertTrue(paused["measured_stale"])
        self.assertIn("/joint_states", paused["error"])

        # Exception from head_servo_state in dry-run must also surface error and stay unconfirmed.
        with patch.object(self.device, "head_servo_state", side_effect=RuntimeError("state boom")):
            with patch.object(dry_servo._stopped, "wait", return_value=False):
                paused2 = dry_servo.dispatch("pause", {})
        self.assertEqual(paused2["state"], "stop_unconfirmed")
        self.assertFalse(paused2["stop_confirmed"])
        self.assertIn("state boom", paused2["error"])

    def test_restart_clears_last_safe_hold_and_never_republishes_previous_session_pose(self):
        # Session 1 at (0.0, 0.0) records _last_safe_hold = (0.0, 0.0), then hands off to head.
        self.device.measured = (0.0, 0.0)
        self.send(make_cmd(self.clock, seq=1, values=[0, 0, 0, 0, 0.0, 0.1]))
        self.device.head({"action": "look", "yaw_deg": 30.0, "pitch_deg": 0.0})
        self.assertEqual(self.servo._last_safe_hold, (0.0, 0.0))

        # Session 2 arms after head moved away -> _last_safe_hold from session 1 must be cleared.
        self.device.measured = (0.5, 0.0)
        self.servo._arm()
        self.assertIsNone(self.servo._last_safe_hold)

        # If /joint_states stalls before any session 2 feedback is cached, _emit_stop
        # must NOT republish the pre-restart (0.0, 0.0) hold pose.
        self.device.fail_state = True
        before = len(self.device.published)
        with patch.object(self.servo._stopped, "wait", return_value=False):
            paused = self.servo.dispatch("pause", {})
        self.assertEqual(len(self.device.published), before)
        self.assertEqual(paused["state"], "stop_unconfirmed")
        self.assertFalse(paused["stop_confirmed"])
        self.assertIn("/joint_states", paused["error"])

    def test_no_fallback_stop_throttles_reentry_at_max_hz(self):
        self.assertIsNone(self.servo._last_safe_hold)
        self.device.fail_state = True
        with patch.object(self.device, "head_servo_state", wraps=self.device.head_servo_state) as state_mock:
            with patch.object(self.servo._stopped, "wait", return_value=False):
                self.servo.dispatch("pause", {})
            self.assertEqual(state_mock.call_count, 1)
            # Inside 1/MAX_HZ (0.05 s), _step() must NOT re-enter _emit_stop() at 100 Hz loop rate.
            self.clock.advance(0.01)
            self.servo._step()
            self.assertEqual(state_mock.call_count, 1)
            # Once 1/MAX_HZ elapses, one retry occurs.
            self.clock.advance(0.05)
            self.servo._step()
            self.assertEqual(state_mock.call_count, 2)

    def test_dry_run_stale_feedback_does_not_block_explicit_head_handover(self):
        dry_servo = HeadServoPlugin(self.device, {"dry_run": True})
        self.device._head_servo = dry_servo
        dry_servo._running = True
        dry_servo._arm()
        self.device.fail_state = True
        with patch("servo_stream.time.sleep", self.clock.advance):
            res = self.device.head({"action": "look", "yaw_deg": 5.0, "pitch_deg": 0.0})
        self.assertEqual(res["state"], "queued")
        self.assertFalse(dry_servo.reserved)
        info = dry_servo.info()
        self.assertEqual(info["state"], "paused")
        self.assertTrue(info["stop_confirmed"])
        self.assertTrue(info["measured_stale"])
        self.assertIn("/joint_states", info["error"])

        # After feedback recovers, resume must succeed without a full stop+start cycle.
        self.device.fail_state = False
        dry_servo._process = NS(is_alive=lambda: True)
        resumed = dry_servo.dispatch("resume", {})
        self.assertEqual(resumed["state"], "ready")
        self.assertTrue(resumed["reserved"])
        self.assertEqual(resumed["error"], "")

    def test_dry_run_stop_with_stale_feedback_releases_ownership_and_preserves_error(self):
        dry_servo = HeadServoPlugin(self.device, {"dry_run": True})
        self.device._head_servo = dry_servo
        dry_servo._running = True
        dry_servo._arm()
        dry_servo._thread_end.clear()
        worker = threading.Thread(target=dry_servo._loop, daemon=True)
        dry_servo._thread = worker
        worker.start()

        self.device.fail_state = True
        stopped = dry_servo.dispatch("stop", {})
        self.assertEqual(stopped["state"], "idle")
        self.assertFalse(stopped["reserved"])
        self.assertTrue(stopped["stop_confirmed"])
        self.assertTrue(stopped["measured_stale"])
        self.assertIn("/joint_states", stopped["error"])
        self.assertFalse(worker.is_alive())
        self.assertIsNone(dry_servo._thread)

        # Head ownership is released so sibling head cards do not blame head_servo.
        self.device.head_check_available("head")
        toggled = dry_servo.dispatch("config", {"dry_run": False})
        self.assertEqual(toggled["state"], "idle")
        self.assertIs(toggled["dry_run"], False)

        # A dry-run card already stuck in stop_unconfirmed after pause also releases on stop.
        dry_servo._dry_run = True
        dry_servo._running = True
        dry_servo._arm()
        with patch.object(dry_servo._stopped, "wait", return_value=False):
            paused = dry_servo.dispatch("pause", {})
        self.assertEqual(paused["state"], "stop_unconfirmed")
        self.assertTrue(paused["reserved"])
        recovered = dry_servo.dispatch("stop", {})
        self.assertEqual(recovered["state"], "idle")
        self.assertFalse(recovered["reserved"])
        self.assertTrue(recovered["stop_confirmed"])
        self.assertTrue(recovered["measured_stale"])
        self.assertIn("/joint_states", recovered["error"])


class PantherDeviceHeadServoBridgeTest(unittest.TestCase):
    def test_head_servo_state_intersects_limits_and_publish_checks_match(self):
        std_msgs = ModuleType("std_msgs")
        std_msgs_msg = ModuleType("std_msgs.msg")

        class Float64MultiArray:
            def __init__(self):
                self.data = []

        std_msgs_msg.Float64MultiArray = Float64MultiArray
        std_msgs.msg = std_msgs_msg

        dev = object.__new__(device_module.PantherDevice)
        dev._lock = threading.RLock()
        dev._head_lock = threading.RLock()
        dev._head_arb_lock = threading.RLock()
        dev._head_active = None
        dev._head_servo = None
        dev._closed = False
        dev._cfg = _real_config()
        dev._joint_limits = {
            "joint_head0": (math.radians(-60.0), math.radians(60.0)),
            "joint_head1": (math.radians(-40.0), math.radians(15.0)),
        }
        now = time.monotonic()
        dev._cache = {
            "joints": (NS(name=["joint_head0", "joint_head1"], position=[0.1, -0.05]), now),
            "controllers": ({"head_forward_position_controller": "active"}, now),
        }
        dev.robot_state = lambda: {"ready_for_motion": True}
        sent = []
        pub = NS(
            get_subscription_count=lambda: 1,
            publish=lambda msg: sent.append(list(msg.data)),
        )
        dev._head_pub = pub

        measured, (yaw_lim, pitch_lim), stale = dev.head_servo_state(dry_run=False, max_age_s=0.5)
        self.assertFalse(stale)
        self.assertEqual(measured, (0.1, -0.05))
        self.assertAlmostEqual(yaw_lim[0], math.radians(-60.0))
        self.assertAlmostEqual(yaw_lim[1], math.radians(60.0))
        self.assertAlmostEqual(pitch_lim[0], math.radians(-40.0))
        self.assertAlmostEqual(pitch_lim[1], math.radians(15.0))

        # Stale /joint_states (> 0.5 s) must be rejected in live mode and flagged in dry-run.
        dev._cache["joints"] = (
            NS(name=["joint_head0", "joint_head1"], position=[0.1, -0.05]),
            now - 1.0,
        )
        with self.assertRaisesRegex(RuntimeError, "fresh /joint_states"):
            dev.head_servo_state(dry_run=False, max_age_s=0.5)
        dry_measured, _, dry_stale = dev.head_servo_state(dry_run=True, max_age_s=0.5)
        self.assertEqual(dry_measured, (0.0, 0.0))
        self.assertTrue(dry_stale)
        dev._cache["joints"] = (
            NS(name=["joint_head0", "joint_head1"], position=[0.1, -0.05]),
            time.monotonic(),
        )

        with patch.dict(sys.modules, {"std_msgs": std_msgs, "std_msgs.msg": std_msgs_msg}):
            self.assertTrue(dev.head_servo_publish(0.12, -0.04, moving=True))
            self.assertEqual(sent[-1], [0.12, -0.04])

            # _poll_controllers runs every 1.0 s; a ~0.5 s old cache (> FEEDBACK_MAX_AGE_S)
            # must still be accepted for publishing (3.0 s bound, matching servo_publish).
            dev._cache["controllers"] = (
                {"head_forward_position_controller": "active"},
                time.monotonic() - 0.5,
            )
            self.assertTrue(dev.head_servo_publish(0.125, -0.04, moving=True))
            self.assertEqual(sent[-1], [0.125, -0.04])

            dev._cache["controllers"] = (
                {"head_forward_position_controller": "active"},
                time.monotonic() - 4.0,
            )
            with self.assertRaisesRegex(RuntimeError, "stale or inactive"):
                dev.head_servo_publish(0.13, -0.04, moving=True)
            dev._cache["controllers"] = ({"head_forward_position_controller": "active"}, time.monotonic())

            # Hold publish confirms only when BOTH subscriber is matched AND controller is active.
            self.assertTrue(dev.head_servo_publish(0.1, -0.05, moving=False))
            dev._cache["controllers"] = (
                {"head_forward_position_controller": "inactive"},
                time.monotonic(),
            )
            self.assertFalse(dev.head_servo_publish(0.1, -0.05, moving=False))
            dev._cache["controllers"] = (
                {"head_forward_position_controller": "active"},
                time.monotonic() - 4.0,
            )
            self.assertFalse(dev.head_servo_publish(0.1, -0.05, moving=False))
            dev._cache["controllers"] = (
                {"head_forward_position_controller": "active"},
                time.monotonic(),
            )
            dev._head_pub = NS(get_subscription_count=lambda: 0, publish=lambda msg: sent.append(list(msg.data)))
            with self.assertRaisesRegex(RuntimeError, "subscriber disappeared"):
                dev.head_servo_publish(0.15, -0.04, moving=True)
            # Hold publish does not raise on unmatched subscriber; it returns False so stop stays unconfirmed.
            self.assertFalse(dev.head_servo_publish(0.1, -0.05, moving=False))

    def test_device_close_stops_head_servo(self):
        def make_device(stop_result):
            dev = object.__new__(device_module.PantherDevice)
            dev._closed = False
            dev._cfg = {"plugins": {"base_drive": {}}}
            dev._base_servo = None
            dev._head_servo = Mock()
            dev._head_servo.stop.return_value = stop_result
            dev._stereo_camera = None
            dev._vision = Mock()
            dev._camera = Mock()
            dev._bridge = Mock()
            dev._executor = Mock()
            dev._node = Mock()
            dev.cancel_drive = Mock()
            dev._stop_arm = Mock()
            dev._stop_head = Mock()
            dev._wait_for_pending_drive_stop = Mock(return_value=None)
            return dev

        unconfirmed_dev = make_device(
            {"state": "stop_unconfirmed", "stop_confirmed": False, "error": "stale /joint_states"}
        )
        buf = io.StringIO()
        with redirect_stdout(buf):
            unconfirmed_dev.close()
        unconfirmed_dev._head_servo.stop.assert_called_once_with()
        self.assertIn("[head_servo] shutdown hold stop is unconfirmed", buf.getvalue())
        self.assertIn("stale /joint_states", buf.getvalue())

        confirmed_dev = make_device({"state": "idle", "stop_confirmed": True})
        buf_ok = io.StringIO()
        with redirect_stdout(buf_ok):
            confirmed_dev.close()
        confirmed_dev._head_servo.stop.assert_called_once_with()
        self.assertEqual(buf_ok.getvalue(), "")


if __name__ == "__main__":
    unittest.main()
