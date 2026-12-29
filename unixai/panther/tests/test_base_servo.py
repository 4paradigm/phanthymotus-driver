"""Exercise stream expiry, motor ownership and independent watchdog output."""
import queue
import sys
import threading
import time
import unittest
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import Mock, patch

import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT), str(ROOT.parents[1])]
from base_servo import BaseServoPlugin, descriptor, ZERO
from device import PantherDevice
from plugins import build_plugins
from common.vendor_runtime import DriverBundle


def mock_output_thread():
    # Keep threading.Thread intact for other code in this interpreter.
    return patch("base_servo.threading", wraps=threading, Thread=Mock())


class Device:
    base_check_non_servo_available = PantherDevice.base_check_non_servo_available
    base_check_available = PantherDevice.base_check_available
    drive = PantherDevice.drive

    def __init__(self):
        self._base_gate = threading.RLock()
        self._cfg = {'plugins': {'base_drive': {'max_linear_mps': .5, 'max_angular_deg_s': 45.}}}
        self._base_servo = self._loco_relative_move = self._controlled_spatial = None
        self._drive_action_id = self._drive_stop_request = None
        self._closed = False
        self.output = []
        self.matched = True
        self.servo_prepare = Mock()
        self._ensure_motion_ready = Mock()
        self._drive_impl = Mock(return_value={'state': 'queued'})

    def servo_publish(self, values):
        if any(values) and not self.matched:
            raise RuntimeError('subscriber lost')
        self.output.append(tuple(values))
        return self.matched


class Clock:
    def __init__(self):
        self.now = 10.
    def mono(self):
        return self.now
    def wall(self):
        return self.now + 1000.
    def advance(self, seconds):
        self.now += seconds


def command(clock, seq=1, values=None, **overrides):
    wall = int(clock.wall()*1000)
    return dict(schema='motus.control/1', mode='twist', dof=6, source='actucore_navi',
                seq=seq, values=values if values is not None else [.2, 0., 0., 0., 0., .3],
                stamp_ms=wall, obs_stamp_ms=wall, ttl_ms=300, **overrides)


class StreamTest(unittest.TestCase):
    def setUp(self):
        self.clock = Clock()
        self.patch_mono = patch('base_servo.time.monotonic', self.clock.mono)
        self.patch_wall = patch('base_servo.time.time', self.clock.wall)
        self.patch_mono.start(); self.patch_wall.start()
        self.addCleanup(self.patch_mono.stop); self.addCleanup(self.patch_wall.stop)
        self.device = Device()
        self.servo = BaseServoPlugin(self.device, {"dry_run": False})
        self.device._base_servo = self.servo
        self.servo._running = True
        self.servo._arm()
        self.servo._inbox = queue.Queue()
        self.clock.advance(.01)  # Ordinary commands follow the start millisecond.

    def send(self, message):
        self.servo._inbox.put((message, self.clock.mono()))
        self.servo._step()

    def test_command_is_bounded_and_explicit_zero_is_immediate(self):
        self.send(command(self.clock))
        self.assertAlmostEqual(self.device.output[-1][0], .03)
        self.assertAlmostEqual(self.device.output[-1][5], .06)
        self.send(command(self.clock, seq=2, values=list(ZERO)))
        self.assertEqual(self.device.output[-1], ZERO)

    def test_rejects_stale_future_invalid_and_unsupported_axes(self):
        bad = []
        for updates in ({'stamp_ms': 0}, {'obs_stamp_ms': 0}, {'ttl_ms': 10000},
                        {'obs_stamp_ms': None}, {'stamp_ms': self.clock.wall()*1000+100},
                        {'values': [0, 0, .01, 0, 0, 0]}, {'values': [float('nan')]*6},
                        {'values': [0]*5}, {'schema': 'other'}, {'ttl_ms': True}):
            message = command(self.clock); message.update(updates); bad.append(message)
        for i, message in enumerate(bad):
            message['seq'] = i+1
            self.send(message)
        self.assertEqual(self.servo._applied, 0)
        self.assertTrue(all(not any(v) for v in self.device.output))

    def test_sequence_regression_and_source_priority_are_checked(self):
        self.send(command(self.clock))
        self.clock.advance(.06)
        self.send(command(self.clock))
        self.assertEqual(self.servo._applied, 1)
        message = command(self.clock, seq=2); message.update(source='other', priority=-1)
        self.clock.advance(.06)
        self.send(message)
        self.assertEqual(self.servo._applied, 1)

    def test_raw_limits_and_body_frame_checked_before_slew(self):
        for extra in ({"values": [.51, 0, 0, 0, 0, 0]}, {"values": [0, -.51, 0, 0, 0, 0]},
                      {"values": [0, 0, 0, 0, 0, 1]}, {"frame": "map"}):
            self.send(command(self.clock, **extra))
            self.assertEqual(self.servo._last_command["verdict"], "rejected")
            self.assertFalse(any(any(out) for out in self.device.output))
        self.send(command(self.clock, frame="base_link"))
        self.assertEqual(self.servo._applied, 1)
        self.clock.advance(.1)
        self.send(command(self.clock, seq=2, values=[0, 0, 0, 0, 0, .3]))
        self.assertEqual(self.device.output[-1][:5], ZERO[:5])
        self.assertAlmostEqual(self.device.output[-1][-1], .12)

    def test_echo_and_explicit_frame_extensions_cannot_mask_conflicts(self):
        interface = self.servo.get_tool()["control_interface"]
        for extra in (
            {"control_interface": {**interface, "frame": "map"}},
            {"control_interface": {"frame": None}}, {"control_interface": "map"},
            {"frame_id": "map"}, {"frame": "body"}, {"frame": "body", "frame_id": "odom"},
            {"frame": "map", "frame_id": "base_link", "control_interface": interface},
            {"frame": "base_link", "frame_id": "map", "control_interface": interface},
            {"frame": "body", "control_interface": {"frame": "map", "frame_id": "base_link"}},
            {"frame_id": "base_link", "control_interface": {**interface, "frame_id": "odom"}},
            {"frame_id": None}, {"frame": False}, {"control_interface": {"frame_id": []}},
        ):
            with self.subTest(extra=extra):
                self.send(command(self.clock, **extra))
                self.assertEqual(self.servo.info()["last_command"]["verdict"], "rejected")
                self.assertEqual(self.servo.info()["applied"], 0)
                self.assertIsNone(self.servo.info()["sink"]["holder"])
                self.assertFalse(any(any(out) for out in self.device.output))
        # A rejected echo must not consume this source's sequence number.
        self.send(command(self.clock, control_interface=interface))
        self.assertEqual(self.servo._applied, 1)
        self.clock.advance(.1)
        self.send(command(self.clock, seq=2, values=[0, 0, 0, 0, 0, .3]))
        self.assertEqual(self.device.output[-1][:5], ZERO[:5])
        self.assertAlmostEqual(self.device.output[-1][-1], .12)

    def test_optional_frame_extensions_do_not_require_an_echo(self):
        for seq, extra in enumerate(({}, {"frame": "base_link"}, {"frame_id": "base_link"},
                                     {"frame": "base_link", "frame_id": "base_link",
                                      "control_interface": {"frame": "base_link"}}), 1):
            self.clock.advance(.1)
            self.send(command(self.clock, seq=seq, **extra))
            self.assertEqual(self.servo.info()["applied"], seq)
            self.assertTrue(any(self.device.output[-1]))

    def test_adapter_rejections_count_once_with_shared_rejections_and_survive_resume(self):
        self.send(command(self.clock, frame_id="map"))
        self.send(command(self.clock, control_interface={"units": {"time": "ms"}}))
        self.send(command(self.clock, values=[.51, 0, 0, 0, 0, 0]))
        for _ in range(2):
            info = self.servo.info()
            self.assertEqual(info["rejected"], 3)
            self.assertEqual(info["sink"], self.servo._sink.stats())
            self.assertEqual(info["sink"]["counters"]["rejected"], 1)
            self.assertEqual(info["adapter_rejected"], 2)
            self.assertIsNone(info["sink"]["holder"])
        self.assertFalse(any(any(out) for out in self.device.output))
        with patch("base_servo.time.sleep", self.clock.advance):
            self.servo.pause_for_explicit_command()
        self.servo._process = NS(is_alive=lambda: True)
        self.assertEqual(self.servo.dispatch("resume", {"confirm": True})["state"], "ready")
        self.clock.advance(.01)
        self.send(command(self.clock))
        self.clock.advance(.06)
        self.send(command(self.clock))
        counters = self.servo.info()["sink"]["counters"]
        self.assertEqual(counters["rejected"], 1)
        self.assertEqual(self.servo.info()["adapter_rejected"], 2)
        self.assertEqual(counters["dropped"], 1)
        self.assertEqual(self.servo.info()["applied"], 1)

    def test_submit_exception_is_not_an_adapter_rejection_or_a_write(self):
        for count, failure in enumerate((ValueError("bad value"), TypeError("bad type")), start=1):
            with patch.object(self.servo._sink, "submit", side_effect=failure):
                self.servo._accept(command(self.clock), self.clock.mono())
            info = self.servo.info()
            self.assertEqual(info["rejected"], count)
            self.assertEqual(info["adapter_rejected"], 0)
            self.assertEqual(info["sink_submit_errors"], count)
            self.assertEqual(info["sink"], self.servo._sink.stats())
            self.assertEqual(info["last_command"], {"verdict": "rejected", "reason": str(failure)})
            self.assertFalse(self.device.output)
        self.send(command(self.clock))
        self.assertEqual(self.servo.info()["applied"], 1)

    def test_head_yaw_on_custom_topic_and_conflicting_echo_do_not_claim_the_base(self):
        interface = self.servo.get_tool()["control_interface"]
        yaw = [0, 0, 0, 0, 0, .3]
        for extra in (
            {"source": "mcp__actucore__navi_head"},
            {"source": "mcp__actucore__navi_head", "control_interface": interface},
            {"source": "renamed", "resource": "head"},
            {"source": "renamed", "control_interface": {"resource": "head"}},
            {"source": "renamed", "control_interface": {"groups": [{"resource": "head"}]}},
            {"source": "renamed", "groups": [{"resource": "base"}, {"resource": "head"}]},
            {"resource": "base", "control_interface": {"groups": [{"resource": "head"}]}},
            {"groups": None}, {"control_interface": {"groups": [None]}},
            {"control_interface": {"control_interface": "motus.control/2"}},
            {"control_interface": {"mode": "joint_position"}},
            {"control_interface": {"dof": 2}},
            {"control_interface": {"joint_names": ["wz", "vy", "vz", "wx", "wy", "vx"]}},
            {"control_interface": {"units": {"linear": "cm/s"}}},
            {"control_interface": {"units": {"angular": "deg/s"}}, "units": {"angular": "rad/s"}},
            {"control_interface": {"units": {"time": "ms"}}},
            {"control_interface": interface, "units": {"time": "ms"}},
            {"units": "deg/s"}, {"control_interface": {"units": None}},
        ):
            with self.subTest(extra=extra):
                payload = command(self.clock, values=yaw, priority=99)
                payload.update(extra)
                self.send(payload)
                self.assertEqual(self.servo.info()["last_command"]["verdict"], "rejected")
                self.assertEqual(self.servo.info()["applied"], 0)
                self.assertIsNone(self.servo.info()["sink"]["holder"])
                self.assertFalse(any(any(out) for out in self.device.output))
        self.send(command(self.clock, values=yaw, resource="base", control_interface=interface))
        self.assertEqual(self.device.output[-1], (0., 0., 0., 0., 0., .06))

    def test_primary_port_yaw_checks_format_and_each_group_before_arbitration(self):
        yaw = [0, 0, 0, 0, 0, .2]
        base = {"format": "control/velocity", "resource": "base"}
        self.servo._step()  # Account for the idle zero tick before the inputs.
        self.assertEqual(self.device.output, [ZERO])
        for target in (
            {"format": "control/head_velocity"}, {"format": None},
            {"format": "control/head_velocity", "resource": "head"},
            {"format": "control/head_velocity", "control_interface": base},
            {**base, "control_interface": {"format": "control/head_velocity"}},
            {**base, "groups": [{"format": "control/head_velocity"}]},
            {"control_interface": {"groups": [base, {"frame_id": "head_link"}]}},
            {"control_interface": {"groups": [{"frame": "head_link", "resource": "base"}]}},
            {"groups": [{"frame": "base_link", "frame_id": "head_link"}]},
            {**base, "source": "mcp__actucore__navi_head"},
        ):
            with self.subTest(target=target):
                msg = command(self.clock, values=yaw, priority=99)
                msg.update({"source": "mcp__actucore__navi", **target})
                self.send(msg)
                self.assertEqual(self.servo.info()["last_command"]["verdict"], "rejected")
                self.assertIsNone(self.servo.info()["sink"]["holder"])
                self.assertEqual(self.device.output, [ZERO])
        for seq, target in enumerate(({**base, "control_interface": {**base, "groups": [base]}}, {}), 1):
            self.clock.advance(.1)
            msg = command(self.clock, values=yaw, seq=seq, **target)
            msg["source"] = "mcp__actucore__navi"
            self.send(msg)
            self.assertEqual(self.servo.info()["applied"], seq)
            self.assertGreater(self.device.output[-1][-1], 0)

    def test_start_rejects_a_command_from_the_same_millisecond(self):
        self.clock.now = 11.
        before_start = command(self.clock)
        self.servo._running = False  # _start arms before setting running.
        self.servo._arm()
        self.servo._running = True
        self.clock.advance(.01)
        self.send(before_start)
        self.assertEqual(self.servo.info()["last_command"]["verdict"], "rejected")
        self.assertFalse(any(any(out) for out in self.device.output))
        self.send(command(self.clock))
        self.assertEqual(self.servo.info()["applied"], 1)

    def _pause_dry_run_and_resume_with_output(self):
        self.servo._dry_run = True
        self.send(command(self.clock, seq=8))
        self.assertEqual(self.servo.info()["applied"], 1)
        with patch("base_servo.time.sleep", self.clock.advance):
            self.servo.pause_for_explicit_command()
        self.assertTrue(self.servo.info()["stop_confirmed"])
        self.clock.now = 11.
        paused = command(self.clock, seq=9)
        self.assertFalse(self.servo.dispatch("config", {"dry_run": False, "confirm": True})["dry_run"])
        self.servo._process = NS(is_alive=lambda: True)
        self.assertEqual(self.servo.dispatch("resume", {"confirm": True})["state"], "ready")
        self.clock.advance(.01)
        return paused

    def test_resume_rejects_the_same_millisecond_as_the_dry_run_switch(self):
        paused = self._pause_dry_run_and_resume_with_output()
        self.send(paused)
        self.assertIn("predates", self.servo.info()["last_command"]["reason"])
        self.assertFalse(any(any(out) for out in self.device.output))
        self.send(command(self.clock, seq=9))
        self.assertEqual(self.servo.info()["applied"], 2)
        self.assertAlmostEqual(self.device.output[-1][0], .03)

    def test_confirmed_config_cannot_arm_a_later_resume(self):
        self.servo._dry_run = True
        with patch("base_servo.time.sleep", self.clock.advance):
            self.servo.pause_for_explicit_command()
        self.servo._process = NS(is_alive=lambda: True)
        config = self.servo.dispatch("config", {"dry_run": False, "confirm": True})
        self.assertEqual(config["state"], "paused")
        self.assertFalse(config["dry_run"])
        for args in ({}, {"confirm": False}, {"confirm": 1}, {"confirm": "true"}):
            result = self.servo.dispatch("resume", args)
            self.assertEqual(result["state"], "error")
            self.assertIn("confirm", result["error"])
            self.assertEqual(self.servo.info()["state"], "paused")
            self.assertFalse(self.servo.info()["reserved"])
            self.device.servo_prepare.assert_not_called()
            self.assertEqual(self.device.output, [])
        self.assertEqual(self.servo.dispatch("resume", {"confirm": True})["state"], "ready")
        self.device.servo_prepare.assert_called_once_with(False)
        with patch("base_servo.time.sleep", self.clock.advance):
            self.servo.pause_for_explicit_command()
        self.assertEqual(self.servo.dispatch("resume", {})["state"], "error")
        self.device.servo_prepare.assert_called_once_with(False)
        self.assertTrue(self.servo.dispatch("config", {"dry_run": True})["dry_run"])
        self.assertEqual(self.servo.dispatch("resume", {})["state"], "ready")
        self.device.servo_prepare.assert_called_with(True)

    def test_duplicate_start_reports_actual_output_state_without_rearming(self):
        self.servo._input = "/navi/chassis"
        self.send(command(self.clock))
        self.assertEqual(self.servo.info()["state"], "running")
        sink = self.servo._sink
        again = self.servo.dispatch("start", {"input_topic": "/navi/chassis", "confirm": True})
        self.assertEqual(again, self.servo.info())
        for action in ("start", "resume"):
            conflict = self.servo.dispatch(action, {"input_topic": "/navi/chassis", "confirm": True, "dry_run": True})
            self.assertEqual(conflict["state"], "error")
            self.assertEqual(self.servo.info(), again)
        self.assertIs(self.servo._sink, sink)
        self.device.servo_prepare.assert_not_called()
        self.assertEqual(len(self.device.output), 1)

    def test_confirm_does_not_override_conflicting_resume_settings(self):
        with patch("base_servo.time.sleep", self.clock.advance):
            self.servo.pause_for_explicit_command()
        self.servo._process = NS(is_alive=lambda: True)
        for conflict in ({"dry_run": True}, {"rotate_only": True}):
            result = self.servo.dispatch("resume", {"confirm": True, **conflict})
            self.assertEqual(result["state"], "error")
            self.assertIn("conflicts", result["error"])
            self.assertEqual(self.servo.info()["state"], "paused")
            self.device.servo_prepare.assert_not_called()
        self.assertEqual(self.device.output, [ZERO] * 3)
        result = self.servo.dispatch("resume", {"confirm": True, "dry_run": False})
        self.assertEqual(result["state"], "ready")
        self.device.servo_prepare.assert_called_once_with(False)

    def test_non_boolean_run_settings_explain_type_error_without_arming(self):
        with patch("base_servo.time.sleep", self.clock.advance):
            self.servo.pause_for_explicit_command()
        self.servo._process = NS(is_alive=lambda: True)
        for action in ("start", "resume", "config"):
            card = BaseServoPlugin(self.device, {}) if action == "start" else self.servo
            before = card.info()
            for key in ("dry_run", "rotate_only"):
                for value in (0, 1, None, "false"):
                    with self.subTest(action=action, key=key, value=value):
                        with patch.object(card, "_ctx") as ctx, mock_output_thread():
                            result = card.dispatch(action, {key: value, "confirm": True})
                            ctx.Process.assert_not_called()
                        self.assertEqual(result["state"], "error")
                        self.assertIn(f"{key} must be a boolean", result["error"])
                        self.assertEqual(card.info(), before)
        self.device.servo_prepare.assert_not_called()
        self.assertEqual(self.device.output, [ZERO] * 3)

    def test_resume_does_not_rewire_or_prepare_a_different_topic(self):
        self.servo._input = "/navi/chassis"
        with patch("base_servo.time.sleep", self.clock.advance):
            self.servo.pause_for_explicit_command()
        self.servo._process = NS(is_alive=lambda: True)
        paused = self.servo.info()
        for wrong in ({"input_topic": "/different"}, {"input_topics": ["/navi/head_cmd"]},
                      {"input_topic": self.servo._input, "input_topics": ["/different"]},
                      {"input_topics": [self.servo._input, "/different"]}):
            result = self.servo.dispatch("resume", {**wrong, "confirm": True})
            self.assertEqual(result["state"], "error")
            self.assertEqual(self.servo.info(), paused)
            self.device.servo_prepare.assert_not_called()
        result = self.servo.dispatch("resume", {"confirm": True, "input_topics": [self.servo._input]})
        self.assertEqual(result["state"], "ready")
        self.device.servo_prepare.assert_called_once_with(False)

    def test_resume_retains_sequence_and_rejects_queued_input_before_the_barrier(self):
        self._pause_dry_run_and_resume_with_output()
        self.servo._accept(command(self.clock, seq=9), self.servo._arm_time - .01)
        self.assertIn("arrived before", self.servo.info()["last_command"]["reason"])
        for seq in (7, 8):
            self.send(command(self.clock, seq=seq))
            self.assertIn("seq", self.servo.info()["last_command"]["reason"])
            self.assertEqual(self.servo.info()["applied"], 1)
            self.assertFalse(any(any(out) for out in self.device.output))
        self.send(command(self.clock, seq=9))
        self.assertEqual(self.servo.info()["applied"], 2)
        self.assertAlmostEqual(self.device.output[-1][0], .03)

    def test_rotate_only_uses_sink_bounds_before_claiming_source_or_projecting(self):
        self.servo._rotate_only = True
        for invalid in ([.51, 0, 0, 0, 0, .3], [0, 0, 1, 0, 0, .3],
                        [0, 0, 0, 0, 0, True], [0, 0, 0, 0, 0, ".3"]):
            self.send(command(self.clock, values=invalid, priority=100))
            self.assertEqual(self.servo._last_command["verdict"], "rejected")
        self.assertEqual(self.servo.info()["sink"]["counters"]["rejected"], 4)
        self.assertIsNone(self.servo.info()["sink"]["holder"])
        self.assertFalse(any(any(out) for out in self.device.output))
        self.send(command(self.clock, priority=0))
        self.assertEqual(self.device.output[-1], (0., 0., 0., 0., 0., .06))

    def test_nonzero_subscriber_loss_cannot_be_handed_off_or_restarted(self):
        self.device.servo_publish = Mock(return_value=False)
        self.servo._inbox.put((command(self.clock), self.clock.mono()))
        with patch.object(self.servo._thread_end, "wait", side_effect=[False, True]):
            self.servo._loop()
        info = self.servo.info()
        self.assertEqual(info["state"], "stop_unconfirmed")
        self.assertTrue(info["reserved"])
        self.assertFalse(info["stop_confirmed"])
        self.assertEqual(info["applied"], 0)
        self.assertIn("nonzero", info["error"])
        self.assertIsNotNone(info["last_command"])
        self.assertEqual(info["last_command"]["verdict"], "aborted")
        with patch('base_servo.time.sleep', self.clock.advance):
            with self.assertRaisesRegex(RuntimeError, "unconfirmed"):
                self.device.drive({"action": "move"})
        self.device._drive_impl.assert_not_called()
        with patch.object(self.servo._stopped, "wait", return_value=False):
            self.assertEqual(self.servo.dispatch("stop", {})["state"], "stop_unconfirmed")
        self.assertIn("unconfirmed", self.servo.dispatch("start", {})["error"])
        self.assertIn("unconfirmed", self.servo.dispatch("start", {"dry_run": True})["error"])
        self.assertEqual(self.servo.info()["state"], "stop_unconfirmed")
        self.assertFalse(self.servo.info()["dry_run"])
        self.device.servo_prepare.assert_not_called()
        self.device.servo_publish.return_value = True
        for confirmed in (False, False, True):
            self.clock.advance(.06)
            self.servo._step()
            self.assertEqual(self.servo.info()["stop_confirmed"], confirmed)
            self.assertEqual(self.servo._reserved, not confirmed)
        self.assertEqual(self.servo.info()["state"], "idle")
        self.assertFalse(self.servo.info()["fault"])
        self.assertTrue(all(c.args[0] == ZERO for c in self.device.servo_publish.call_args_list[1:]))

    def test_write_error_is_not_an_input_rejection_or_a_successful_zero(self):
        self.send(command(self.clock))
        self.device.servo_publish = Mock(side_effect=ValueError("writer failed"))
        self.send(command(self.clock, seq=2, values=list(ZERO)))
        info = self.servo.info()
        self.assertEqual(info["state"], "stop_unconfirmed")
        self.assertEqual(info["error"], "writer failed")
        self.assertEqual(info["applied"], 1)
        self.assertEqual(info["last_command"]["verdict"], "aborted")
        self.assertTrue(info["reserved"])

    def test_repeat_write_failure_and_unmatched_idle_zeros_remain_interlocked(self):
        self.send(command(self.clock))
        self.device.servo_publish = Mock(return_value=False)
        self.clock.advance(.06)
        self.servo._step()
        self.assertTrue(any(self.device.servo_publish.call_args.args[0]))
        self.assertEqual(self.servo.info()["state"], "stop_unconfirmed")
        self.clock.advance(.049)
        self.servo._step()
        self.assertEqual(self.device.servo_publish.call_count, 1)
        self.clock.advance(.002)
        self.servo._step()
        self.assertEqual(self.device.servo_publish.call_args.args[0], ZERO)
        self.clock.advance(.01)
        self.servo._step()
        self.assertEqual(self.device.servo_publish.call_count, 2)
        self.assertTrue(self.servo._reserved)
        self.assertIn("nonzero", self.servo.info()["error"])

    def test_failed_first_nonzero_write_also_consumes_its_output_slot(self):
        self.device.servo_publish = Mock(side_effect=RuntimeError("writer down"))
        self.send(command(self.clock))
        self.assertEqual(self.servo.info()["state"], "stop_unconfirmed")
        self.assertEqual(self.device.servo_publish.call_count, 1)
        self.clock.advance(.049)
        self.servo._step()
        self.assertEqual(self.device.servo_publish.call_count, 1)
        self.clock.advance(.002)
        self.servo._step()
        self.assertEqual(self.device.servo_publish.call_args.args[0], ZERO)
        self.assertEqual(self.device.servo_publish.call_count, 2)
        self.assertTrue(self.servo.info()["reserved"])
        self.assertFalse(self.servo.info()["stop_confirmed"])

    def test_confirmed_retry_after_stop_cannot_start_a_second_output_thread(self):
        self.device.matched = False
        self.send(command(self.clock))
        with patch.object(self.servo._stopped, "wait", return_value=False):
            self.assertEqual(self.servo.dispatch("stop", {})["state"], "stop_unconfirmed")
        self.device.matched = True
        for _ in range(2):
            self.clock.advance(.06)
            self.servo._step()
            self.assertTrue(self.servo.info()["reserved"])
        reached, release = threading.Event(), threading.Event()
        step = self.servo._step
        def final_retry():
            step()
            # Freeze the old loop after its third zero and before its exit check.
            reached.set()
            release.wait(2)
        self.clock.advance(.06)
        with patch.object(self.servo, "_step", final_retry):
            worker = self.servo._thread = threading.Thread(target=self.servo._loop, daemon=True)
            worker.start()
            try:
                self.assertTrue(reached.wait(1))
                self.assertTrue(self.servo._stopped.is_set())
                self.assertEqual(self.device.output[-3:], [ZERO] * 3)
                self.assertFalse(self.servo.info()["reserved"])
                with patch.object(self.servo, "_ctx") as ctx, mock_output_thread():
                    result = self.servo.dispatch("start", {"confirm": True})
                self.assertEqual(result["state"], "error")
                self.assertIn("thread", result["error"])
                self.assertIs(self.servo._thread, worker)
                self.device.servo_prepare.assert_not_called()
                ctx.Process.assert_not_called()
            finally:
                release.set()
                worker.join(timeout=1)
                if worker.is_alive():
                    self.servo._thread_end.set()
                    worker.join(timeout=1)
        self.assertFalse(worker.is_alive())
        with patch.object(self.servo, "_ctx") as ctx, mock_output_thread() as thread:
            result = self.servo.dispatch("start", {"confirm": True})
            self.assertEqual(result["state"], "ready")
            thread.Thread.return_value.start.assert_called_once()
            ctx.Process.return_value.start.assert_called_once()
        self.assertEqual(self.servo.info()["sink"]["counters"], {})

    def test_ownership_snapshot_does_not_wait_on_chassis_or_lifecycle_lock(self):
        snapshot = []
        finished = threading.Event()

        def check():
            snapshot.append(getattr(self.servo, "owns_chassis", None))
            finished.set()

        with self.device._base_gate, self.servo._lifecycle_lock:
            worker = threading.Thread(target=check)
            worker.start()
            read_while_locked = finished.wait(1)
        worker.join(1)
        self.assertTrue(read_while_locked)
        self.assertEqual(snapshot, [True])
        with patch("base_servo.time.sleep", self.clock.advance):
            self.servo.pause_for_explicit_command()
        self.assertFalse(self.servo.owns_chassis)

    def test_stop_retries_keep_one_hold_per_fault_and_three_confirmed_zeros(self):
        for episode in (1, 2):
            self.device.matched = False
            self.device.output.clear()
            for _ in range(20):
                self.clock.advance(.051)
                self.servo._step()
                self.servo._step()  # no extra write within the same slot
            self.assertEqual(self.device.output, [ZERO] * 20)
            info = self.servo.info()
            self.assertEqual(info["holds"], episode)
            self.assertEqual(info["state"], "stop_unconfirmed")
            self.assertTrue(info["reserved"])
            self.assertFalse(info["stop_confirmed"])
            self.assertIn("matched subscriber", info["error"])
            self.device.matched = True
            for i in range(3):
                self.clock.advance(.051)
                self.servo._step()
                self.assertEqual(self.servo.info()["reserved"], i < 2)
            self.assertEqual(self.device.output, [ZERO] * 23)
            self.assertEqual(self.servo.info()["state"], "paused")
            self.assertEqual(self.servo.info()["holds"], episode)
            self.servo._process = NS(is_alive=lambda: True)
            self.assertEqual(self.servo.dispatch("resume", {"confirm": True})["state"], "ready")

    def test_fault_distinguishes_a_failed_stop_from_a_normal_pause(self):
        self.servo._process = NS(is_alive=lambda: True)
        with patch.object(self.servo._stopped, "wait", return_value=False):
            pending = self.servo.dispatch("pause", {})
        self.assertEqual(pending["state"], "stop_unconfirmed")
        self.assertFalse(pending["fault"])
        for _ in range(3):
            self.servo._zero()
        self.assertEqual(self.servo.info()["state"], "paused")
        self.assertFalse(self.servo.info()["fault"])
        self.assertEqual(self.servo.dispatch("resume", {"confirm": True})["state"], "ready")
        with patch.object(self.device, "servo_publish", side_effect=RuntimeError()):
            self.servo._zero()
        self.assertEqual(self.servo.info()["state"], "stop_unconfirmed")
        self.assertTrue(self.servo.info()["fault"])
        for _ in range(3):
            self.servo._zero()
        paused = self.servo.info()
        self.assertEqual(paused["state"], "paused")
        self.assertTrue(paused["fault"])
        self.assertTrue(paused["error"])
        self.assertEqual(self.servo.dispatch("resume", {})["state"], "error")
        self.assertEqual(self.servo.info(), paused)
        resumed = self.servo.dispatch("resume", {"confirm": True})
        self.assertEqual(resumed["state"], "ready")
        self.assertFalse(resumed["fault"] or resumed["error"])
        self.assertEqual(resumed["last_fault"], paused["error"])

    def test_unmatched_retry_restarts_zero_streak_without_counting_a_second_hold(self):
        for matched in (False, True, True, False, True, True):
            self.device.matched = matched
            self.clock.advance(.051)
            self.servo._step()
            self.assertTrue(self.servo.owns_chassis)
            self.assertFalse(self.servo.info()["stop_confirmed"])
        self.clock.advance(.051)
        self.servo._step()
        self.assertTrue(self.servo.info()["stop_confirmed"])
        self.assertFalse(self.servo.owns_chassis)
        self.assertEqual(self.device.output, [ZERO] * 7)
        self.assertEqual(self.servo.info()["holds"], 1)

    def test_unmatched_zero_requires_confirmation_then_explicit_resume(self):
        self.send(command(self.clock))
        self.device.matched = False
        self.send(command(self.clock, seq=2, values=list(ZERO)))
        self.assertEqual(self.servo.info()["state"], "stop_unconfirmed")
        self.assertTrue(self.servo.info()["fault"])
        self.assertEqual(self.servo.info()["applied"], 1)
        self.assertEqual(self.servo.info()["last_command"]["verdict"], "aborted")
        self.assertEqual(self.servo.dispatch("resume", {})["state"], "error")
        self.assertIn("unconfirmed", self.servo.dispatch("resume", {"confirm": True})["error"])
        self.device.matched = True
        old = command(self.clock, seq=3)
        self.send(old)
        for _ in range(3):
            self.clock.advance(.06)
            self.servo._step()
        self.assertEqual(self.device.output[-3:], [ZERO] * 3)
        self.assertEqual(self.servo.info()["state"], "paused")
        self.assertTrue(self.servo.info()["fault"])
        self.servo._process = NS(is_alive=lambda: True)
        self.assertEqual(self.servo.dispatch("resume", {"confirm": True})["state"], "ready")
        self.servo._step()
        self.assertEqual(self.device.output[-1], ZERO)
        self.clock.advance(.06)
        self.send(command(self.clock, seq=4))
        self.assertTrue(any(self.device.output[-1]))

    def test_resume_does_not_reset_an_active_session_after_zero(self):
        for seq in range(1, 4):
            self.send(command(self.clock, seq=seq, values=list(ZERO)))
        self.assertTrue(self.servo._stop_confirmed)
        self.servo._process = NS(is_alive=lambda: True)
        self.assertEqual(self.servo.dispatch("resume", {})["state"], "error")
        self.clock.advance(.1)
        self.send(command(self.clock, seq=2))
        self.assertFalse(any(any(out) for out in self.device.output))

    def test_expiry_zero_failure_blocks_pending_command_and_keeps_ownership(self):
        self.send(command(self.clock))
        self.clock.advance(.31)
        publish = self.device.servo_publish
        self.device.servo_publish = Mock(side_effect=lambda v: publish(v) if any(v) else False)
        self.send(command(self.clock, seq=2))
        self.assertEqual(self.servo.info()["state"], "stop_unconfirmed")
        self.assertTrue(self.servo._reserved)
        self.assertEqual(self.device.servo_publish.call_args_list[0].args[0], ZERO)
        self.assertEqual(len(self.device.output), 1)

    def test_ttl_stops_before_watchdog_and_never_replays_old_motion(self):
        message = command(self.clock); message['ttl_ms'] = 80
        self.send(message)
        self.clock.advance(.1); self.servo._step()
        self.assertEqual(self.device.output[-1], ZERO)
        count = len(self.device.output)
        for _ in range(8):
            self.clock.advance(.1); self.servo._step()
        self.assertTrue(all(v == ZERO for v in self.device.output[count:]))

    def test_info_does_not_report_ready_before_expiry_zero_is_actually_written(self):
        message = command(self.clock)
        message["ttl_ms"] = 80
        self.send(message)
        self.clock.advance(.081)
        self.assertTrue(any(self.device.output[-1]))
        self.assertNotEqual(self.servo.info()["state"], "ready")
        self.servo._step()
        self.assertEqual(self.device.output[-1], ZERO)
        self.assertEqual(self.servo.info()["state"], "ready")

    def test_observation_expiry_stops_even_before_the_next_publish_slot(self):
        self.clock.advance(.2)
        msg = command(self.clock)
        msg["obs_stamp_ms"] = int(self.clock.wall() * 1000) - 480
        self.send(msg)
        self.assertTrue(any(self.device.output[-1]))

        self.clock.advance(.01)
        self.send({"values": list(ZERO)})  # Rejected input cannot replace the lease.
        self.assertTrue(any(self.device.output[-1]))
        self.clock.advance(.02)
        self.servo._step()
        self.assertEqual(self.device.output[-1], ZERO)
        self.assertEqual(self.servo.info()["state"], "ready")

    def test_resume_logs_only_after_nonzero_output_and_throttles_repeated_holds(self):
        self.assertEqual(self.servo.info()["state"], "ready")
        with patch("builtins.print") as log:
            self.send(command(self.clock))
            self.assertEqual(self.servo.info()["state"], "running")
            log.assert_not_called()

            self.clock.advance(.31)
            self.servo._step()
            self.assertEqual(self.servo.info()["state"], "ready")
            self.send(command(self.clock, seq=2, values=list(ZERO)))
            log.assert_not_called()

            self.clock.advance(.06)
            self.send(command(self.clock, seq=3))
            self.assertIn("watchdog hold", log.call_args.args[0])
            self.clock.advance(.31)
            self.servo._step()
            self.send(command(self.clock, seq=4))
            self.assertEqual(log.call_count, 1)

            self.clock.advance(2)
            self.servo._process = NS(is_alive=lambda: True)
            self.servo._paused = True
            self.servo._stop_confirmed = True
            self.assertEqual(self.servo.dispatch("resume", {"confirm": True})["state"], "ready")
            self.clock.advance(.01)
            self.send(command(self.clock, seq=5))
            self.assertIn("explicit resume", log.call_args.args[0])
            self.assertEqual(log.call_count, 2)

    def test_receiver_exit_pauses_and_confirms_zero_before_releasing(self):
        self.send(command(self.clock))
        self.servo._process = NS(is_alive=lambda: False)
        self.clock.advance(.06); self.servo._step()
        self.assertTrue(self.servo._paused)
        self.assertTrue(self.servo._reserved)
        for _ in range(3):
            self.clock.advance(.06); self.servo._step()
        self.assertFalse(self.servo._reserved)
        self.assertTrue(self.servo._stop_confirmed)

    def test_unmatched_stop_keeps_ownership_and_blocks_manual_motion(self):
        self.send(command(self.clock)); self.device.matched = False
        with patch('base_servo.time.sleep', self.clock.advance):
            with self.assertRaisesRegex(RuntimeError, 'unconfirmed'):
                self.device.drive({'action': 'move'})
        self.assertTrue(self.servo._reserved)
        self.assertFalse(self.servo._stop_confirmed)
        self.device._drive_impl.assert_not_called()

    def test_zero_input_without_reader_cannot_confirm_stop(self):
        self.device.matched = False
        for seq in range(1, 5):
            self.clock.advance(.06)
            self.send(command(self.clock, seq=seq, values=list(ZERO)))
        self.assertFalse(self.servo._stop_confirmed)
        self.assertEqual(self.servo._zero_count, 0)

    def test_manual_motion_pauses_policy_and_precedes_fresh_resume(self):
        self.send(command(self.clock))
        old = command(self.clock, seq=2)
        with patch('base_servo.time.sleep', self.clock.advance):
            self.device.drive({'action': 'move'})
        self.assertTrue(self.servo._paused)
        self.assertFalse(self.servo._reserved)
        self.assertEqual(self.device.output[-3:], [ZERO]*3)
        self.device._drive_impl.assert_called_once()
        self.clock.advance(.2)
        self.servo._arm()
        self.send(old)
        self.assertEqual(self.servo._last_command['verdict'], 'rejected')
        self.assertIn('predates', self.servo._last_command['reason'])

    def test_nav2_and_call_motion_block_stream_acquisition(self):
        self.servo._reserved = False
        self.device._controlled_spatial = NS(nav={'state': 'canceling'})
        with self.assertRaisesRegex(RuntimeError, 'Nav2'):
            self.device.base_check_available('base_servo')
        self.device._controlled_spatial.nav = None
        self.device._drive_stop_request = {'state': 'pending'}
        with self.assertRaisesRegex(RuntimeError, 'still active'):
            self.device.base_check_available('base_servo')

    def test_config_requires_confirmed_pause_and_atomic_boolean_validation(self):
        self.assertEqual(self.servo.dispatch('config', {'dry_run': True})['state'], 'error')
        self.servo._reserved = False
        result = self.servo.dispatch('config', {'dry_run': True, 'rotate_only': 'false'})
        self.assertEqual(result['state'], 'error')
        self.assertFalse(self.servo._dry_run)


class LifecycleTest(unittest.TestCase):
    def test_missing_drive_or_speed_caps_preserves_other_mcp_cards(self):
        caps = {"enabled": True, "max_linear_mps": .5, "max_angular_deg_s": 45., "max_duration_s": 10.}
        for mount in ({}, {"base_drive": None}, {"base_drive": {}},
                      {"base_drive": {"enabled": False, "max_linear_mps": .5}},
                      {"base_drive": {"enabled": True, "max_angular_deg_s": 45.}},
                      {"base_drive": {**caps, "max_linear_mps": float("nan")}},
                      {"base_drive": {**caps, "max_angular_deg_s": True}}):
            with self.subTest(mount=mount):
                device = Device()
                device.topics = {"battery": {"topic": "/test/battery", "format": "data/json"}}
                device.sensor_info = Mock(return_value={"fresh": True})
                device._cfg["plugins"] = {**mount, "battery": {"enabled": True},
                    "base_servo": {"enabled": True, "dry_run": False, "max_linear_mps": .2}}
                with patch("builtins.print") as log:
                    bundle = DriverBundle(build_plugins(device._cfg, "lab", device))
                self.assertIn("Skipping base_servo", str(log.call_args_list))
                self.assertIn("base_drive", str(log.call_args_list))
                self.assertEqual([t["name"] for t in bundle.get_all_tools()], ["battery"])
                self.assertEqual(bundle.dispatch("battery", {"action": "info"})["state"], "running")
                self.assertIsNone(bundle.dispatch("base_servo", {"action": "start", "confirm": True}))
                self.assertIsNone(device._base_servo)
                device.servo_prepare.assert_not_called()

    def test_drive_duration_is_not_a_servo_speed_cap(self):
        device = Device()
        device._cfg["plugins"]["base_drive"]["enabled"] = True
        bundle = DriverBundle(build_plugins(device._cfg, "lab", device))
        self.assertEqual([t["name"] for t in bundle.get_all_tools()], ["base_servo"])
        self.assertTrue(bundle.dispatch("base_servo", {"action": "info"})["dry_run_only"])
        device.servo_prepare.assert_not_called()

    def test_shutdown_when_no_drive_was_registered(self):
        for plugins in ({}, {"base_drive": None}):
            with self.subTest(plugins=plugins):
                device = PantherDevice.__new__(PantherDevice)
                device._cfg = {"plugins": plugins}
                device._closed = False
                device._base_servo = device._drive_stop_request = device._drive_action_id = None
                device._drive_pub = device._drive_topic = device._stereo_camera = None
                device._drive_lock = threading.Lock()
                device._stop_arm, device._stop_head = Mock(), Mock()
                device._vision, device._camera, device._bridge = Mock(), Mock(), Mock()
                device._executor, device._node = Mock(), Mock()
                device.close()
                self.assertTrue(device._closed)
                device._node.destroy_node.assert_called_once()

    def test_project_metadata_allows_only_dry_run_and_never_confirms_repeat_start(self):
        device = Device()
        card = BaseServoPlugin(device, {"dry_run": False})
        bundle = DriverBundle([card])
        wire = {"action": "start", "instance_id": "servo", "input_topic": "/navi/chassis",
                "control_interface": card.get_tool()["control_interface"]}
        with patch.object(card, "_ctx") as ctx, mock_output_thread():
            for extra in ({"dry_run": False}, {"confirm": False}, {"rotate_only": True},
                          {"input_topics": ["/navi/chassis", "/navi/b"]}):
                self.assertEqual(bundle.dispatch("base_servo", {**wire, **extra})["state"], "error")
            device.servo_prepare.assert_not_called()
            result = bundle.dispatch("base_servo", wire)
            self.assertEqual(result["state"], "ready")
            self.assertTrue(result["dry_run"])
            self.assertIn("confirm", result["warning"])
            device.servo_prepare.assert_called_once_with(True)
            ctx.Process.assert_called_once()
            self.assertFalse(device.output)

    def test_bundled_default_input_accepts_navi_chassis_topic(self):
        device = Device()
        cfg = yaml.safe_load((ROOT / "config.yaml").read_text())["plugins"]["base_servo"]
        card = BaseServoPlugin(device, cfg)
        with patch.object(card, "_ctx") as ctx, mock_output_thread():
            result = card.dispatch("start", {})
        self.assertEqual(result["state"], "ready")
        self.assertEqual(result["input_topic"], "/actucore/navi/cmd")
        self.assertEqual(ctx.Process.call_args.kwargs["args"][0], result["input_topic"])
        device.servo_prepare.assert_called_once_with(True)

    def test_null_or_empty_mounted_footprint_leaves_navi_defaults(self):
        drive = yaml.safe_load((ROOT / "config.yaml").read_text())["plugins"]["base_drive"]
        for text in ("footprint:", "footprint: null", "footprint: {}"):
            with self.subTest(text=text):
                section = yaml.safe_load(text)
                device = Device()
                device._cfg["plugins"].update(base_drive=drive, base_servo=section)
                bundle = DriverBundle(build_plugins(device._cfg, "lab", device))
                info = bundle.dispatch("base_servo", {"action": "info"})
                self.assertNotIn("footprint", info["control_interface"])
                self.assertTrue(info["dry_run_only"] and info["dry_run"])
                self.assertEqual(section, yaml.safe_load(text))
                device.servo_prepare.assert_not_called()

    def test_invalid_mount_disables_only_the_servo_without_replacing_limits(self):
        drive = yaml.safe_load((ROOT / "config.yaml").read_text())["plugins"]["base_drive"]
        for section in (None, [], "false", {"enabled": 1}, {"dry_run": "false"},
                        {"footprint": []}, {"footprint": False}, {"footprint": 0},
                        {"footprint": {"radius": .37}},
                        {"footprint": {"half_width": False}},
                        {"footprint": {"half_width": .35, "turn_radius_m": .2}},
                        {"enabled": True, "dry_run": False, "max_linear_mps": .9}):
            with self.subTest(section=section):
                device = Device()
                device._cfg["plugins"].update(base_drive=drive, base_servo=section)
                with patch("builtins.print") as log:
                    bundle = DriverBundle(build_plugins(device._cfg, "lab", device))
                self.assertIn("base_servo", str(log.call_args_list))
                self.assertIsNone(device._base_servo)
                self.assertEqual([t["name"] for t in bundle.get_all_tools()], ["base_drive"])
                self.assertIsNone(bundle.dispatch("base_servo", {"action": "start", "confirm": True}))
                device.servo_prepare.assert_not_called()
                self.assertFalse(device.output)

    def test_project_start_of_live_mount_requires_new_config_to_leave_dry_run(self):
        device = Device()
        drive = yaml.safe_load((ROOT / "config.yaml").read_text())["plugins"]["base_drive"]
        settings = {"enabled": True, "dry_run": False, "rotate_only": True}
        device._cfg["plugins"].update(base_drive=drive, base_servo=settings)
        bundle = DriverBundle(build_plugins(device._cfg, "lab", device))
        card = device._base_servo
        wire = {"action": "start", "instance_id": "servo", "input_topic": "/navi/chassis"}
        with patch.object(card, "_ctx"), mock_output_thread(), patch("builtins.print") as log:
            result = bundle.dispatch("base_servo", wire)
            self.assertEqual(result["state"], "ready")
            self.assertTrue(result["dry_run"] and result["rotate_only"])
            self.assertIn("confirm", result["warning"])
            self.assertIn(result["warning"], str(log.call_args_list))
            self.assertEqual(bundle.dispatch("base_servo", {"action": "info"})["warning"], result["warning"])
            self.assertFalse(settings["dry_run"])
            device.servo_prepare.assert_called_once_with(True)
            card._apply([0., 0., 0., 0., 0., .1])
            self.assertFalse(device.output)
            card.pause_for_explicit_command()
            self.assertEqual(card.dispatch("config", {"dry_run": False})["state"], "error")
            self.assertEqual(card.dispatch("resume", {"dry_run": False})["state"], "error")
            self.assertTrue(card.dispatch("resume", {"confirm": True})["dry_run"])
            card._apply([0., 0., 0., 0., 0., .1])
            self.assertFalse(device.output)
            card.pause_for_explicit_command()
            config = card.dispatch("config", {"dry_run": False, "confirm": True})
            self.assertFalse(config["dry_run"])
            self.assertFalse(config.get("warning"))
            self.assertIn("confirm", card.dispatch("resume", {})["error"])
            self.assertEqual(card.dispatch("resume", {"confirm": True})["state"], "ready")
            device.servo_prepare.assert_called_with(False)

    def test_invalid_instance_never_binds_a_new_session_or_prepares_output(self):
        for instance in (7, 1, "", "  \t", None, False, ["servo"]):
            for live in (False, True):
                for via_bundle in (False, True):
                    device = Device()
                    card = BaseServoPlugin(device, {"dry_run": False})
                    before = card.info()
                    args = {"instance_id": instance}
                    if live:
                        args["confirm"] = True
                    with self.subTest(instance=instance, live=live, via_bundle=via_bundle), \
                            patch.object(card, "_ctx") as ctx, mock_output_thread():
                        result = (DriverBundle([card]).dispatch("base_servo", {"action": "start", **args})
                                  if via_bundle else card.dispatch("start", args))
                        self.assertEqual(result["state"], "error")
                        self.assertIn("instance_id", result["error"])
                        self.assertEqual(card.info(), before)
                        self.assertIsNone(card._instance_id)
                        self.assertIsNone(card._thread)
                        device.servo_prepare.assert_not_called()
                        ctx.Process.assert_not_called()
                        self.assertFalse(device.output)

    def test_plain_start_is_session_only_for_every_caller_even_during_delayed_stop(self):
        for meta in ({}, {"instance_id": "servo"}, {"instance_id": "7"},
                     {"input_topic": "/lab/cmd"}, {"input_topics": ["/lab/cmd"]},
                     {"instance_id": "servo", "input_topic": "/lab/cmd", "rotate_only": False}):
            for via_bundle in (False, True):
                with self.subTest(meta=meta, via_bundle=via_bundle):
                    device = Device()
                    card = BaseServoPlugin(device, {"dry_run": False})
                    bundle = DriverBundle([card])
                    with patch.object(card, "_ctx"), mock_output_thread():
                        result = (bundle.dispatch("base_servo", {"action": "start", **meta})
                                  if via_bundle else card.dispatch("start", meta))
                        self.assertEqual(result["state"], "ready")
                        self.assertTrue(result["dry_run"] and result["warning"])
                        self.assertFalse(result["configured_dry_run"])
                        device.servo_prepare.assert_called_once_with(True)
                        card._apply([0., 0., 0., 0., 0., .1])
                        with patch.object(card._stopped, "wait", return_value=False):
                            pending = card.stop()
                        self.assertEqual(pending["state"], "stop_unconfirmed")
                        self.assertTrue(pending["dry_run"])
                        for _ in range(3):
                            card._zero()
                        stopped = card.info()
                        self.assertEqual(stopped["state"], "idle")
                        self.assertFalse(stopped["dry_run"] or stopped["warning"])
                        self.assertFalse(device.output)
                        card._thread.is_alive.return_value = False
                        self.assertTrue(card.dispatch("start", {})["dry_run"])
                        self.assertFalse(device.output)
                        with patch.object(card._stopped, "wait", side_effect=lambda _: [card._zero() for _ in range(3)]):
                            self.assertEqual(card.stop()["state"], "idle")
                        self.assertFalse(device.output)
                        self.assertFalse(card.dispatch("start", {"confirm": True})["dry_run"])
                        device.servo_prepare.assert_called_with(False)

    def test_configured_dry_project_warns_while_ready_and_running(self):
        device = Device()
        card = BaseServoPlugin(device, {"dry_run": True})
        bundle = DriverBundle([card])
        wire = {"action": "start", "instance_id": "servo", "input_topic": "/navi/chassis"}
        with patch.object(card, "_ctx"), mock_output_thread():
            ready = bundle.dispatch("base_servo", wire)
            self.assertEqual(ready["state"], "ready")
            self.assertIn("空跑", ready["warning"])
            self.assertFalse(ready["session_dry_run_override"])
            card._apply([0., 0., 0., 0., 0., .2])
            info = bundle.dispatch("base_servo", {"action": "info"})
            self.assertEqual(info["state"], "running")
            self.assertIn("不发送", info["warning"])
            self.assertEqual(bundle.dispatch("base_servo", wire)["warning"], info["warning"])
            self.assertFalse(device.output)
            device.servo_prepare.assert_called_once_with(True)

    def test_explicit_dry_start_is_a_session_choice_even_with_live_confirmation(self):
        for extra in ({}, {"confirm": True}, {"confirm": False}):
            device = Device()
            card = BaseServoPlugin(device, {"dry_run": False, "rotate_only": True})
            bundle = DriverBundle([card])
            wire = {"input_topic": "/lab/chassis"}
            with self.subTest(extra=extra), patch.object(card, "_ctx"), mock_output_thread():
                result = bundle.dispatch("base_servo", {"action": "start", **wire, "dry_run": True, **extra})
                self.assertEqual(result["state"], "ready")
                self.assertTrue(result["dry_run"] and result["rotate_only"] and result["reserved"])
                self.assertFalse(result["configured_dry_run"])
                device.servo_prepare.assert_called_once_with(True)
                card._apply([0., 0., 0., 0., 0., .2])
                running = card.info()
                self.assertEqual(running["state"], "running")
                for wrong in ({"dry_run": False, "confirm": True}, {"input_topic": "/other"},
                              {"input_topics": ["/other"]}):
                    self.assertEqual(card.dispatch("start", {**wire, **wrong})["state"], "error")
                    self.assertEqual(card.info(), running)
                self.assertEqual(card.dispatch("start", {**wire, "confirm": True}), running)
                device.servo_prepare.assert_called_once_with(True)
                with patch("base_servo.time.sleep"):
                    card.pause_for_explicit_command()
                self.assertFalse(card.info()["reserved"])
                self.assertEqual(card.dispatch("resume", {"confirm": True, "dry_run": False})["state"], "error")
                self.assertEqual(card.dispatch("resume", {"confirm": True, "input_topic": "/other"})["state"], "error")
                device.servo_prepare.assert_called_once_with(True)
                self.assertTrue(card.dispatch("resume", {**wire, "confirm": True})["dry_run"])
                with patch.object(card._stopped, "wait", side_effect=lambda _: [card._zero() for _ in range(3)]):
                    stopped = card.stop()
                self.assertTrue(stopped["stop_confirmed"])
                self.assertFalse(stopped["reserved"] or stopped["dry_run"] or device.output)
                card._thread.is_alive.return_value = False
                self.assertEqual(card.dispatch("start", {"dry_run": False})["state"], "error")
                self.assertTrue(card.dispatch("start", wire)["dry_run"])
                self.assertTrue(all(c.args == (True,) for c in device.servo_prepare.call_args_list))

    def test_project_fallback_never_masks_explicit_or_invalid_requests(self):
        device = Device()
        card = BaseServoPlugin(device, {"dry_run": False})
        bundle = DriverBundle([card])
        wire = {"action": "start", "instance_id": "servo", "input_topic": "/navi/chassis"}
        with patch.object(card, "_ctx") as ctx, mock_output_thread():
            for args in ({"action": "start", "dry_run": False}, {**wire, "dry_run": False},
                         {**wire, "rotate_only": True},
                         {**wire, "confirm": False}, {**wire, "confirm": "true"},
                         {**wire, "input_topic": "/navi/head_cmd"},
                         {**wire, "input_topics": ["/navi/chassis", "/navi/b"]}):
                self.assertEqual(bundle.dispatch("base_servo", args)["state"], "error", args)
                self.assertFalse(card.info()["dry_run"])
            device.servo_prepare.assert_not_called()
            ctx.Process.assert_not_called()
            self.assertFalse(bundle.dispatch("base_servo", {**wire, "confirm": True})["dry_run"])
            explicit = {**wire, "dry_run": False}
            self.assertEqual(bundle.dispatch("base_servo", explicit)["state"], "error")
            self.assertEqual(bundle.dispatch("base_servo", wire), card.info())
            card._apply([0., 0., 0., 0., 0., .1])
            before = card.info()
            self.assertEqual(before["state"], "running")
            self.assertIn("confirm", bundle.dispatch("base_servo", explicit)["error"])
            self.assertEqual(bundle.dispatch("base_servo", wire), before)
            self.assertEqual(bundle.dispatch("base_servo", {**wire, "confirm": True}), before)
            self.assertEqual(len(device.output), 1)
            self.assertFalse(card.info()["dry_run"])
            device.servo_prepare.assert_called_once_with(False)
            ctx.Process.assert_called_once()

    def test_core_repeat_live_start_only_reads_the_same_healthy_session(self):
        device = Device()
        card = BaseServoPlugin(device, {"dry_run": False})
        bundle = DriverBundle([card])
        core = {"action": "start", "instance_id": "servo"}
        wire = {**core, "input_topic": "/lab/nav"}
        with patch.object(card, "_ctx") as ctx, mock_output_thread():
            live = bundle.dispatch("base_servo", {**wire, "confirm": True})
            self.assertEqual(live["state"], "ready")
            self.assertFalse(live["dry_run"])
            self.assertEqual(bundle.dispatch("base_servo", core), live)
            card._apply([.01, 0., 0., 0., 0., .1])
            card._pending = ({"seq": 5}, card._arm_time)
            card._lease_until = card._arm_time + .2
            before = card.info()
            def internal():
                return (card._sink, card._process, card._thread, card._pending, card._lease_until,
                        card._arm_time, card._values, card._zero_count)
            initial = internal()
            for replay in (core, wire, {**wire, "rotate_only": False},
                           {**wire, "input_topics": ["/lab/nav"]}):
                self.assertEqual(bundle.dispatch("base_servo", replay), before)
            for change in ({"instance_id": "another"}, {"instance_id": None},
                           {"dry_run": False}, {"dry_run": True}, {"rotate_only": True},
                           {"rotate_only": 0}, {"confirm": False}, {"confirm": None},
                           {"input_topic": "/other"}, {"input_topics": ["/lab/nav", "/other"]}):
                self.assertEqual(bundle.dispatch("base_servo", {**wire, **change})["state"], "error")
            for target in (card._process, card._thread):
                with patch.object(target, "is_alive", return_value=False):
                    self.assertEqual(bundle.dispatch("base_servo", wire)["state"], "error")
            self.assertEqual(card.info(), before)
            self.assertEqual(internal(), initial)
            device.servo_prepare.assert_called_once_with(False)
            ctx.Process.assert_called_once()
            self.assertEqual(len(device.output), 1)
            card._stop_failed("test lost subscriber")
            fault = card.info()
            self.assertEqual(fault["state"], "stop_unconfirmed")
            self.assertEqual(bundle.dispatch("base_servo", core)["state"], "error")
            self.assertEqual(card.info(), fault)
            for _ in range(3):
                card._zero()
            paused = card.info()
            self.assertEqual(paused["state"], "paused")
            self.assertEqual(bundle.dispatch("base_servo", wire)["state"], "error")
            self.assertEqual(card.info(), paused)
            self.assertEqual(len(device.output), 4)
            device.servo_prepare.assert_called_once_with(False)

    def test_repeat_start_without_topic_keeps_the_custom_subscription(self):
        for dry_run in (True, False):
            device = Device()
            card = BaseServoPlugin(device, {"dry_run": dry_run})
            bundle = DriverBundle([card])
            request = {"action": "start"} if dry_run else {"action": "start", "confirm": True}
            with self.subTest(dry_run=dry_run), patch.object(card, "_ctx") as ctx, mock_output_thread():
                ready = bundle.dispatch("base_servo", {**request, "input_topic": "/navi/chassis"})
                self.assertEqual(ready["state"], "ready")
                self.assertEqual(bundle.dispatch("base_servo", request), ready)
                card._apply([.01, 0., 0., 0., 0., .1])
                before = card.info()
                self.assertEqual(before["state"], "running")
                self.assertEqual(bundle.dispatch("base_servo", request), before)
                for change in ({"input_topic": "/actucore/navi/cmd"}, {"input_topics": ["/other"]},
                               {"input_topic": ""}, {"input_topics": []}, {"rotate_only": True},
                               {"dry_run": not dry_run}):
                    self.assertEqual(bundle.dispatch("base_servo", {**request, **change})["state"], "error")
                self.assertEqual(card.info(), before)
                self.assertEqual(len(device.output), 0 if dry_run else 1)
                device.servo_prepare.assert_called_once_with(dry_run)
                ctx.Process.assert_called_once()

    def test_repeat_start_cannot_replace_a_bound_instance_even_with_confirmation(self):
        for dry_run in (True, False):
            device = Device()
            card = BaseServoPlugin(device, {"dry_run": dry_run})
            with self.subTest(dry_run=dry_run), patch.object(card, "_ctx") as ctx, mock_output_thread():
                wire = {"input_topic": "/navi/chassis", "instance_id": "original", "confirm": True}
                ready = card.dispatch("start", wire)
                self.assertEqual(ready["state"], "ready")
                for instance in ("another", "", None):
                    self.assertEqual(card.dispatch("start", {**wire, "instance_id": instance})["state"], "error")
                self.assertEqual(card.dispatch("start", {"instance_id": "original", "confirm": True}), ready)
                self.assertEqual(card.info(), ready)
                self.assertFalse(device.output)
                with patch("base_servo.time.sleep"):
                    card.pause_for_explicit_command()
                paused = card.info()
                self.assertEqual(paused["state"], "paused")
                for action in ("start", "resume"):
                    other = {"instance_id": "another", "confirm": True}
                    self.assertEqual(card.dispatch(action, other)["state"], "error")
                    self.assertEqual(card.info(), paused)
                device.servo_prepare.assert_called_once_with(dry_run)
                ctx.Process.assert_called_once()

    def test_last_fault_survives_resume_and_restart_until_a_new_fault(self):
        card = BaseServoPlugin(Device(), {"dry_run": False})
        with patch.object(card, "_ctx"), mock_output_thread():
            ready = card.dispatch("start", {"confirm": True})
            self.assertEqual(ready["last_fault"], "")
            with patch.object(card.device, "servo_publish", side_effect=RuntimeError("writer failed")):
                card._zero()
            card.device.matched = False
            card._zero()  # A failed retry must not obscure what triggered this stop.
            pending = card.info()
            self.assertEqual(pending["state"], "stop_unconfirmed")
            self.assertTrue(pending["fault"])
            self.assertEqual(pending["last_fault"], "writer failed")
            card.device.matched = True
            for _ in range(3):
                card._zero()
            self.assertEqual(card.dispatch("resume", {})["state"], "error")
            self.assertEqual(card.info()["last_fault"], "writer failed")
            resumed = card.dispatch("resume", {"confirm": True})
            self.assertEqual(resumed["state"], "ready")
            self.assertFalse(resumed["fault"] or resumed["error"])
            self.assertEqual(resumed["last_fault"], "writer failed")
            self.assertEqual(card.dispatch("start", {}), resumed)
            with patch.object(card._stopped, "wait", side_effect=lambda _: [card._zero() for _ in range(3)]):
                for action in ("pause", "stop"):
                    status = card.dispatch(action, {})
                    self.assertFalse(status["fault"])
                    self.assertEqual(status["last_fault"], "writer failed")
            card._thread.is_alive.return_value = False
            started = card.dispatch("start", {})
            self.assertEqual(started["state"], "ready")
            self.assertTrue(started["dry_run"])
            self.assertEqual(started["last_fault"], "writer failed")
            card._process.is_alive.return_value = False
            card._step()
            self.assertTrue(card.info()["fault"])
            self.assertEqual(card.info()["last_fault"], "control input receiver exited")
            self.assertEqual(BaseServoPlugin(Device(), {}).info()["last_fault"], "")

    def test_idle_pause_and_stop_do_not_count_as_new_holds(self):
        card = BaseServoPlugin(Device(), {"dry_run": False})
        for action in ("pause", "stop", "stop"):
            self.assertEqual(card.dispatch(action, {})["holds"], 0)
        with patch.object(card, "_ctx"), mock_output_thread():
            status = card.dispatch("start", {})
            self.assertTrue(status["dry_run"] and status["session_dry_run_override"])
            with patch.object(card._stopped, "wait", side_effect=lambda _: [card._zero() for _ in range(3)]):
                for action in ("pause", "pause", "stop"):
                    self.assertEqual(card.dispatch(action, {})["holds"], 1)
            self.assertFalse(card.info()["session_dry_run_override"])

    def test_confirmation_is_not_a_setting_or_model_action_parameter(self):
        tool = BaseServoPlugin(Device(), {"dry_run": False}).get_tool()
        schema = tool["inputSchema"]
        self.assertEqual(schema["properties"]["confirm"]["type"], "boolean")
        self.assertNotIn("default", schema["properties"]["confirm"])
        self.assertNotIn("confirm", tool["configSchema"]["properties"])
        self.assertIn("dry_run", tool["configSchema"]["properties"])
        saved = tool["configSchema"]["properties"]["dry_run"]
        self.assertEqual(saved["enum"], [True])
        self.assertIs(saved["default"], True)
        self.assertIs(saved["const"], True)
        self.assertEqual(schema["properties"]["dry_run"], {"type": "boolean"})
        self.assertIn("rotate_only", tool["configSchema"]["properties"])
        self.assertEqual(schema["x-action-params"]["start"]["params"], ["input_topic", "input_topics"])
        self.assertEqual(schema["properties"]["input_topics"]["maxItems"], 1)
        for action in schema["x-action-params"].values():
            self.assertNotIn("confirm", action["params"])
            self.assertNotIn("dry_run", action["params"])

    def test_packaged_settings_cannot_silently_enable_output(self):
        cfg = yaml.safe_load((ROOT / "config.yaml").read_text())["plugins"]
        device = Device()
        device._cfg["plugins"].update(base_drive=cfg["base_drive"], base_servo=cfg["base_servo"])
        build_plugins(device._cfg, "lab", device)
        card = device._base_servo
        self.assertTrue(card.info()["dry_run"])
        for extra in ({}, {"confirm": False}, {"confirm": 1}, {"confirm": "true"}, {"confirm": None}):
            result = card.dispatch("config", {"dry_run": False, "rotate_only": True, **extra})
            self.assertEqual(result["state"], "error")
            self.assertIn("confirm", result["error"])
            self.assertTrue(card.info()["dry_run"])
            self.assertFalse(card.info()["rotate_only"])
        self.assertFalse(card.dispatch("config", {"dry_run": False, "confirm": True})["dry_run"])
        self.assertTrue(card.dispatch("config", {"dry_run": True})["dry_run"])
        self.assertEqual(card.dispatch("config", {"dry_run": False})["state"], "error")
        device.servo_prepare.assert_not_called()
        self.assertIsNone(card._process)
        self.assertFalse(device.output)

    def test_mount_and_confirmed_config_cannot_preapprove_start_or_restart(self):
        cfg = yaml.safe_load((ROOT / "config.yaml").read_text())["plugins"]
        for settings in ({"enabled": True, "dry_run": False, "confirm": True}, cfg["base_servo"]):
            device = Device()
            device._cfg["plugins"].update(base_drive=cfg["base_drive"], base_servo=settings)
            build_plugins(device._cfg, "lab", device)
            card = device._base_servo
            if card.info()["dry_run"]:
                self.assertFalse(card.dispatch("config", {"dry_run": False, "confirm": True})["dry_run"])
            wire = {"instance_id": "servo", "input_topic": "/navi/chassis"}
            with patch.object(card, "_ctx") as ctx, mock_output_thread():
                for extra in ({"dry_run": False}, {"confirm": False}, {"confirm": "true"},
                              {"confirm": 1}, {"confirm": None}):
                    result = card.dispatch("start", {**wire, **extra})
                    self.assertEqual(result["state"], "error")
                    self.assertIn("confirm", result["error"])
                    self.assertEqual(card.info()["state"], "idle")
                    self.assertFalse(card.info()["reserved"])
                    self.assertFalse(device.output)
                    device.servo_prepare.assert_not_called()
                    ctx.Process.assert_not_called()
                result = card.dispatch("start", {**wire, "confirm": True})
                self.assertEqual(result["state"], "ready")
                device.servo_prepare.assert_called_once_with(False)
                ctx.Process.assert_called_once()
                with patch.object(card._stopped, "wait", side_effect=lambda _: [card._zero() for _ in range(3)]):
                    self.assertEqual(card.dispatch("stop", {})["state"], "idle")
                card._thread.is_alive.return_value = False
                self.assertIn("confirm", card.dispatch("start", {**wire, "dry_run": False})["error"])
                self.assertEqual(device.output, [ZERO] * 3)
                device.servo_prepare.assert_called_once_with(False)
                ctx.Process.assert_called_once()

    def test_core_config_and_start_are_separate_for_dry_run(self):
        device = Device()
        card = BaseServoPlugin(device, {"dry_run": False})
        saved = card.dispatch("config", {"dry_run": True, "rotate_only": True})
        self.assertTrue(saved["dry_run"] and saved["rotate_only"])
        wire = {"instance_id": "servo", "input_topic": "/navi/chassis"}
        with patch.object(card, "_ctx") as ctx, mock_output_thread():
            result = card.dispatch("start", wire)
            self.assertEqual(result["state"], "ready")
            self.assertEqual(ctx.Process.call_args.kwargs["args"][0], wire["input_topic"])
            card._apply([0., 0., 0., 0., 0., .1])
            self.assertEqual(card.dispatch("start", wire)["state"], "running")
            self.assertFalse(device.output)
            device.servo_prepare.assert_called_once_with(True)
            ctx.Process.assert_called_once()

    def test_packaged_and_legacy_registration_preserve_disables_and_dry_run(self):
        cfg = yaml.safe_load((ROOT / "config.yaml").read_text())["plugins"]
        for section, expected in ((cfg["base_servo"], True), (None, True), ({}, True),
                                  ({"dry_run": False}, True),
                                  ({"enabled": False}, False), ({"enabled": "false"}, False)):
            d = Device()
            d._cfg["plugins"]["base_drive"] = cfg["base_drive"]
            if section is not None:
                d._cfg["plugins"]["base_servo"] = section
            cards = build_plugins(d._cfg, "lab", d)
            tools = [c.get_tool() for c in cards if c.get_tool()["name"] == "base_servo"]
            self.assertEqual(len(tools), int(expected))
            if expected:
                card = d._base_servo
                card.start()
                self.assertTrue(card.info()["dry_run"])
                self.assertFalse(card.info()["reserved"])
                self.assertIsNone(card._process)
                if section and "footprint" in section:
                    self.assertEqual(tools[0]["control_interface"]["footprint"]["turn_radius_m"], .37)
                else:
                    self.assertNotIn("footprint", tools[0]["control_interface"])
        d = Device()
        d._cfg["plugins"]["base_drive"]["enabled"] = False
        self.assertFalse(build_plugins(d._cfg, "lab", d))

    def test_single_command_input_or_consistent_aliases_only(self):
        for args in ({"input_topics": ["/navi/a"]},
                     {"input_topic": "/navi/a", "input_topics": ["/navi/a"]}):
            d = Device()
            servo = BaseServoPlugin(d, {"dry_run": True})
            with patch.object(servo, "_ctx") as ctx, mock_output_thread():
                result = servo.dispatch("start", args)
                self.assertEqual(result["state"], "ready")
                self.assertEqual(ctx.Process.call_args.kwargs["args"][0], "/navi/a")
                d.servo_prepare.assert_called_once_with(True)

    def test_legacy_registration_cannot_enable_motion_through_runtime_config(self):
        cfg = yaml.safe_load((ROOT / "config.yaml").read_text())["plugins"]
        for section in (None, {}, {"dry_run": False, "rotate_only": True}):
            with self.subTest(section=section):
                device = Device()
                device._cfg["plugins"]["base_drive"] = cfg["base_drive"]
                if section is not None:
                    device._cfg["plugins"]["base_servo"] = section
                with patch("builtins.print") as log:
                    build_plugins(device._cfg, "lab", device)
                card = device._base_servo
                for action in ("config", "start"):
                    for extra in ({}, {"confirm": True}):
                        bad = card.dispatch(action, {"enabled": True, "dry_run": False, **extra})
                        self.assertEqual(bad["state"], "error")
                        self.assertIn("enabled", bad["error"])
                self.assertTrue(card.info()["dry_run_only"])
                self.assertTrue(card.info()["dry_run"])
                self.assertTrue(card.get_tool()["configSchema"]["properties"]["dry_run"]["const"])
                if section:
                    self.assertFalse(section["dry_run"])
                    self.assertTrue(card.info()["rotate_only"])
                    self.assertIn("dry_run: false", str(log.call_args_list))
                device.servo_prepare.assert_not_called()
                self.assertIsNone(card._process)
        device = Device()
        device._cfg["plugins"].update(base_drive=cfg["base_drive"], base_servo=cfg["base_servo"])
        build_plugins(device._cfg, "lab", device)
        card = device._base_servo
        self.assertFalse(card.info()["dry_run_only"])
        self.assertFalse(card.dispatch("config", {"dry_run": False, "confirm": True})["dry_run"])
        self.assertIsNone(card._process)
        device.servo_prepare.assert_not_called()

    def test_dry_run_only_resume_rejects_live_output_even_with_confirmation(self):
        device = Device()
        device._cfg["plugins"]["base_drive"]["enabled"] = True
        build_plugins(device._cfg, "lab", device)
        card = device._base_servo
        with patch.object(card, "_ctx"), mock_output_thread(), patch("base_servo.time.sleep"):
            self.assertTrue(card.dispatch("start", {})["dry_run_only"])
            card.pause_for_explicit_command()
            paused = card.info()
            for extra in ({}, {"confirm": True}):
                result = card.dispatch("resume", {"dry_run": False, **extra})
                self.assertEqual(result["state"], "error")
                self.assertIn("enabled", result["error"])
                self.assertEqual(card.info(), paused)
            device.servo_prepare.assert_called_once_with(True)
            resumed = card.dispatch("resume", {"confirm": True})
            self.assertEqual(resumed["state"], "ready")
            self.assertTrue(resumed["dry_run"] and resumed["dry_run_only"])
            card._apply((.1, 0., 0., 0., 0., 0.))
            self.assertEqual(device.output, [])

    def test_head_cmd_input_rejected_before_prepare(self):
        for args in ({"input_topic": "/actucore/navi/head_cmd"},
                     {"input_topics": ["/custom/navi/head_cmd"]}):
            d = Device()
            servo = BaseServoPlugin(d, {"dry_run": False})
            with patch.object(servo, "_ctx") as ctx, mock_output_thread():
                result = servo.dispatch("start", args)
            self.assertEqual(result["state"], "error")
            self.assertIn("head_cmd", result["error"])
            d.servo_prepare.assert_not_called()
            ctx.Process.assert_not_called()

    def test_bad_input_or_conflicting_config_rejected_before_prepare(self):
        for args in ({"input_topic": "/navi/a", "input_topics": ["/navi/a", "/navi/b"]},
                     {"input_topic": "/navi/a", "input_topics": ["/navi/b"]},
                     {"input_topics": ["/navi/a", "/navi/a"]}, {"input_topics": "/navi/a"},
                     {"input_topics": []}, {"input_topic": ""}, {"input_topic": None},
                     {"input_topic": "/navi/1bad"}, {"input_topic": "/navi//a"},
                     {"dry_run": True, "rotate_only": True}, {"dry_run": 1},
                     {"dry_run": 0}, {"rotate_only": True}):
            d = Device()
            servo = BaseServoPlugin(d, {"dry_run": False})
            with patch.object(servo, "_ctx") as ctx, mock_output_thread():
                result = servo.dispatch("start", args)
            self.assertEqual(result["state"], "error", args)
            self.assertFalse(servo._reserved)
            d.servo_prepare.assert_not_called()
            ctx.Process.assert_not_called()

    def test_legacy_radius_alias_and_invalid_footprints(self):
        drive = Device()._cfg["plugins"]["base_drive"]
        circle = {"half_width": .33, "shape": "circle", "radius": .37}
        self.assertEqual(descriptor({"footprint": circle}, drive)["footprint"]["turn_radius_m"], .37)
        self.assertNotIn("turn_radius_m", circle)
        for overrides in ({"half_width": True}, {"radius": .31}, {"radius": float("nan")},
                          {"turn_radius_m": .38}, {"turn_radius_m": False}, {"half_length": 0}):
            with self.assertRaises(ValueError):
                descriptor({"footprint": {**circle, **overrides}}, drive)

    def test_yaml_radius_without_shape_and_default_footprint_provenance(self):
        cfg = yaml.safe_load((ROOT / "config.yaml").read_text())["plugins"]
        drive = cfg["base_drive"]
        legacy = yaml.safe_load("footprint: {half_width: 0.33, radius: 0.37}")
        self.assertEqual(descriptor(legacy, drive)["footprint"]["turn_radius_m"], .37)
        self.assertNotIn("turn_radius_m", legacy["footprint"])
        with self.assertRaises(ValueError):
            descriptor({"footprint": {**legacy["footprint"], "turn_radius_m": .36}}, drive)
        current = descriptor(cfg["base_servo"], drive)["footprint"]
        self.assertEqual(current["shape"], "circle")
        self.assertEqual(current["half_width"], .33)
        self.assertEqual(current["radius"], .37)
        self.assertEqual(current["turn_radius_m"], .37)
        self.assertEqual(current["source"], "configured")
        self.assertNotIn("footprint", descriptor({}, drive))
        for invalid in (None, {}, [], {"radius": .37}):
            with self.assertRaises(ValueError):
                descriptor({"footprint": invalid}, drive)

    def test_explicit_mounted_motion_flag_is_preserved_only_with_enabled(self):
        cfg = yaml.safe_load((ROOT / "config.yaml").read_text())["plugins"]
        for section, dry in (({"enabled": True}, True),
                             ({"enabled": True, "dry_run": False}, False),
                             ({"dry_run": False}, True)):
            device = Device()
            device._cfg["plugins"].update(base_drive=cfg["base_drive"], base_servo=section)
            old = dict(section)
            build_plugins(device._cfg, "lab", device)
            self.assertEqual(section, old)
            self.assertIs(device._base_servo.info()["dry_run"], dry)
            device.servo_prepare.assert_not_called()

    def test_failure_while_waiting_for_receiver_never_reports_ready(self):
        device = Device()
        servo = BaseServoPlugin(device, {"dry_run": False})
        device.matched = False
        def failed_idle_write(_timeout):
            servo._zero()
            return True
        with patch.object(servo, "_ctx") as ctx, mock_output_thread():
            ctx.Event.return_value.wait.side_effect = failed_idle_write
            ctx.Process.return_value.is_alive.return_value = True
            result = servo.dispatch("start", {"confirm": True})
        self.assertEqual(result["state"], "error")
        self.assertFalse(result["stop_confirmed"])
        self.assertEqual(servo.info()["state"], "stop_unconfirmed")
        self.assertTrue(servo.info()["reserved"])

    def test_bundle_start_is_inert_and_descriptor_matches_navi(self):
        d = Device(); p = BaseServoPlugin(d, {})
        p.start()
        self.assertIsNone(p._process)
        self.assertFalse(p._reserved)
        d.servo_prepare.assert_not_called()
        tool = p.get_tool()
        self.assertEqual(tool['topic_in'][0]['format'], 'control/velocity')
        self.assertEqual(tool['control_interface']['frame'], 'base_link')
        self.assertTrue(tool['control_interface']['limits']['zero_immediate'])
        self.assertEqual(tool['inputSchema']['x-resource'], 'base')

    def test_explicit_start_arms_and_reports_ready(self):
        device = Device()
        servo = BaseServoPlugin(device, {})
        with patch.object(servo, "_ctx") as ctx, mock_output_thread():
            ctx.Event.return_value.wait.return_value = True
            ctx.Process.return_value.is_alive.return_value = True
            result = servo.dispatch("start", {"confirm": True})
        self.assertEqual(result["state"], "ready")
        self.assertTrue(result["reserved"])
        self.assertTrue(result["dry_run"] and result["configured_dry_run"])
        device.servo_prepare.assert_called_once_with(True)
        self.assertEqual(device.output, [])
        servo._paused = True
        self.assertIn("use resume", servo.dispatch("start", {})["error"])

    def test_watchdog_runs_without_ros_executor_progress(self):
        d = Device(); p = BaseServoPlugin(d, {"dry_run": False}); d._base_servo = p
        p._running = True; p._arm()
        got_zero = threading.Event()
        def record(values):
            d.output.append(tuple(values))
            if not any(values): got_zero.set()
            return True
        d.servo_publish = record
        now = int(time.time()*1000)
        message = dict(schema='motus.control/1', mode='twist', dof=6, source='navi', seq=1,
                       values=[.1, 0, 0, 0, 0, .1], stamp_ms=now+1, obs_stamp_ms=now+1, ttl_ms=80)
        p._accept(message, time.monotonic())
        self.assertTrue(any(d.output[-1]))
        thread = threading.Thread(target=p._loop)
        thread.start()
        try:
            self.assertTrue(got_zero.wait(1))
            self.assertEqual(d.output[-1], ZERO)
        finally:
            p._thread_end.set(); thread.join(timeout=1)

    def test_descriptor_acceleration_steps_follow_expected_rate(self):
        drive = Device()._cfg['plugins']['base_drive']
        for config, hz, linear, angular in (({}, 10., .03, .06),
                                            ({'expected_hz': 15.}, 15., .02, .04)):
            with self.subTest(config=config):
                result = descriptor(config, drive)
                self.assertEqual(result['rate']['expected_hz'], hz)
                self.assertEqual(result['rate']['max_hz'], 20.)
                steps = result['limits']['max_delta_per_step']
                self.assertAlmostEqual(steps[0], linear)
                self.assertAlmostEqual(steps[1], linear)
                self.assertAlmostEqual(steps[5], angular)

    def test_descriptor_cannot_widen_base_limits(self):
        for cfg in ({'max_linear_mps': .6}, {'max_angular_rad_s': 1.}, {'expected_hz': 25},
                    {'max_linear_mps': True}, {'linear_acceleration_mps2': float('nan')}):
            with self.subTest(config=cfg), self.assertRaises(ValueError):
                descriptor(cfg, Device()._cfg['plugins']['base_drive'])


if __name__ == '__main__':
    unittest.main()
