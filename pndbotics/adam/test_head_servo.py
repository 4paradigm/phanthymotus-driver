"""Adam head_servo offline tests. Neither ROS nor the PNDbotics SDK is required."""
import json
import math
import sys
import threading
import time
import unittest
from concurrent.futures import ThreadPoolExecutor
from contextlib import ExitStack
from types import SimpleNamespace
from unittest.mock import Mock, patch

from lowcmd_fixtures import fake_lowcmd, prime_arm_plugin
import device
from head_servo import HeadServoPlugin, LEAD, build_descriptor


TOPIC = "/actucore/navi/head_cmd"
START = {"input_topic": TOPIC, "instance_id": "adam1"}
ALLOW = {"allow_full_body_hold": True, "instance_id": "adam1"}


class HeadTests(unittest.TestCase):
    def setUp(self):
        stack = ExitStack()
        self.addCleanup(stack.close)
        self.now = 1000.
        for name in ("time", "monotonic"):
            stack.enter_context(patch.object(time, name, lambda: self.now))
        stack.enter_context(patch.object(device, "pnd_adam_msg_dds__LowCmd_", fake_lowcmd, create=True))
        self.node = Mock()
        self.ros_modules = {
            "rclpy.node": SimpleNamespace(Node=Mock(return_value=self.node)),
            "std_msgs.msg": SimpleNamespace(String=SimpleNamespace),
        }
        self.pub = Mock()
        self.pub.Write.return_value = True
        self.pub.IsMatched.return_value = True
        self.arm = prime_arm_plugin(self.pub)
        self.arm.start = Mock()
        self.motors = [SimpleNamespace(q=-i/100., dq=0., state=0) for i in range(31)]
        self.sample = SimpleNamespace(motor_state=self.motors, tick=1)
        self.power = {"emergency_stop": False, "poll_age_ms": 0}
        self.stamp = self.now
        self.state = Mock()
        self.state.servo_feedback.side_effect = lambda: (self.sample, self.stamp)
        self.estop = Mock()
        self.estop.poll_rate_hz = 2.0
        self.estop.startup_error = ""
        self.estop.config_warning = ""
        self.estop.stale_after_ms = 5000
        self.estop.cached_status.return_value = self.power
        self.servo = HeadServoPlugin(self.arm, Mock(), self.state, self.estop)
        self.seq = 0

    def start(self):
        self.servo.dispatch("config", ALLOW)
        with patch.dict(sys.modules, self.ros_modules):
            result = self.servo.dispatch("start", START)
        self.assertEqual("ready", result["state"], result)
        return result

    def send(self, pitch=.1, yaw=-.1, **overrides):
        self.seq += 1
        now = int(self.now * 1000)
        frame = dict(schema="motus.control/1", source="navi_head", seq=self.seq,
                     mode="twist", dof=6, stamp_ms=now, obs_stamp_ms=now,
                     ttl_ms=150, values=[0.] * 4 + [pitch, yaw])
        frame.update(overrides)
        self.servo.receive(self.servo.session, json.dumps(frame))

    def tick(self, advance=.02, fresh=True):
        self.now += advance
        if fresh:
            self.stamp = self.now
        count = self.pub.Write.call_count
        self.arm._write_command(advance)
        if self.pub.Write.call_count > count:
            return [m.q for m in self.pub.Write.call_args.args[0].motor_cmd]

    def test_time_basis_is_diagnostic_only_and_descriptor_is_isolated(self):
        with patch("head_servo.build_descriptor", side_effect=AssertionError("descriptor rebuilt")):
            info = self.servo.dispatch("info", {})
        rate = info["control_interface"]["rate"]
        self.assertEqual(rate["max_obs_age_ms"], 300)
        self.assertNotIn("navi_nonzero_obs_stamp_basis", rate)
        self.assertNotIn("capture_time_verified", rate)
        # The caller owns the response. Mutating it must not alter later negotiations.
        rate["max_obs_age_ms"] = 900
        self.assertEqual(self.servo.dispatch("info", {})["control_interface"]["rate"]["max_obs_age_ms"], 300)

    def test_canvas_negotiation_and_lifecycle(self):
        self.servo.start()
        self.assertIsNone(self.arm.target_provider)
        self.assertEqual(self.servo.get_tool()["topic_in"][0]["format"], "control/head_velocity")
        info = self.servo.dispatch("info", {})
        self.assertEqual(info["control_interface"], build_descriptor())
        self.assertEqual("navi_detection_received", info["navi_nonzero_obs_stamp_basis"])
        self.assertFalse(info["capture_time_verified"])
        self.assertAlmostEqual(info["actual_deg"]["pitch"], math.degrees(self.motors[16].q))
        self.assertFalse(info["emergency_stop"])
        self.assertFalse(info["reserved"])
        for args in ({}, {"input_topic": TOPIC}, {"allow_full_body_hold": True},
                     dict(START, input_topic="relative")):
            self.assertEqual("error", self.servo.dispatch("start", args)["state"])
        self.start()
        self.start()
        self.node.create_subscription.assert_called_once()
        self.assertEqual("running", self.servo.dispatch("info", {})["state"])
        self.assertEqual(TOPIC, self.servo.dispatch("info", {})["topic_in"][0]["topic"])
        self.assertEqual("error", self.servo.dispatch("start", dict(START, input_topic="/other"))["state"])
        self.send(0, 0)
        self.tick()
        self.pub.Write.assert_not_called()
        self.assertEqual("idle", self.servo.stop()["state"])
        self.node.destroy_subscription.assert_called_once_with(self.node.create_subscription.return_value)
        self.servo.close()
        self.servo.executor.remove_node.assert_called_once_with(self.node)
        self.node.destroy_node.assert_called_once()

    def test_model_can_pause_but_canvas_owns_start_stop_and_consent(self):
        tool = self.servo.get_tool()
        self.assertIn("300 ms 从 Navi 收到检测结果", tool["description"])
        self.assertIn("未验证相机采集时间", tool["description"])
        self.assertIn("画面中有人或目标移动", tool["description"])
        schema = tool["inputSchema"]
        actions = schema["x-action-params"]
        self.assertEqual(set(actions), {"pause", "resume", "info"})
        self.assertEqual(set(schema["properties"]["action"]["enum"]),
                         {"config", "start", "stop", *actions})
        self.start()
        self.assertEqual("idle", self.servo.dispatch("stop", {})["state"])
        self.assertIsNone(self.arm.target_provider)

    def make_power(self, config, node_factory):
        with patch.multiple("estop", HAS_ROS2=True, Node=node_factory,
                            String=object, QOS=None, create=True):
            self.servo.power = device.EStopPlugin(config, "adam", Mock(), None, status_reader=Mock())
        return self.servo.power

    def assert_power_rejected(self, reason):
        self.servo.dispatch("config", ALLOW)
        self.servo.conflict = Mock(return_value="")
        result = self.servo.dispatch("start", START)
        self.assertEqual("error", result["state"])
        self.assertIn(reason, result["error"])
        self.assertIsNone(self.arm.target_provider)
        self.assertFalse(self.servo.power.servo_active)
        self.servo.conflict.assert_not_called()
        self.pub.Write.assert_not_called()
        self.node.create_subscription.assert_not_called()

    def test_invalid_estop_settings_keep_monitor_but_block_servo(self):
        invalid = (0, -2, float("nan"), float("inf"), -float("inf"), "bad", None, True, 1e308)
        for field in ("poll_rate_hz", "state_timeout_sec", "http_timeout_sec"):
            for value in invalid:
                with self.subTest(field=field, value=value), patch("builtins.print") as log:
                    node = Mock()
                    power = self.make_power({field: value}, Mock(return_value=node))
                    node.create_timer.assert_called_once_with(.5, power._tick)
                    self.assertEqual(5000, power.stale_after_ms)
                    self.assertEqual(2., power._http_timeout)
                    reason = f"estop.{field}={value!r}"
                    self.assertIn(reason, log.call_args.args[0])
                    self.assertFalse(power.startup_error)
                    start = power.start()
                    self.assertEqual("running", start["state"])
                    self.assertIn(reason, start["config_warning"])
                    self.assertIn("重启驱动", start["config_warning"])
                    self.assert_power_rejected(reason)
                    power._status_reader.assert_not_called()
                    power._status_reader.return_value = {"actuator_status": False, "rcu_power_enabled": False}
                    data = power.dispatch("info", {})["data"]
                    self.assertEqual(start["config_warning"], data["config_warning"])
                    self.assertTrue(data["emergency_stop"])
                    self.assertEqual("idle", power.stop()["state"])
                    power.close()

    def test_fallback_publishes_live_status_without_masking_missing_power(self):
        config = {"poll_rate_hz": 0, "state_timeout_sec": -1, "http_timeout_sec": .3}
        with patch("builtins.print"):
            power = self.make_power(config, Mock())
        self.assertEqual(.3, power._http_timeout)
        self.assertIn("state_timeout_sec", power.config_warning)
        self.assertIn("poll_rate_hz", power.config_warning)
        power.start()
        with patch("estop.String", SimpleNamespace, create=True):
            for sample, expected in (
                    ({"actuator_status": True, "rcu_power_enabled": True}, False),
                    ({"actuator_status": False, "rcu_power_enabled": False}, True),
                    ({"actuator_status": True}, None)):
                power._status_reader.return_value = sample
                power._tick()
                payload = json.loads(power._pub.publish.call_args.args[0].data)
                self.assertIs(expected, payload["emergency_stop"])
                self.assertEqual(power.config_warning, payload["config_warning"])
                if expected is not False:
                    self.assertTrue(payload["message"])
        self.assertEqual(3, power._pub.publish.call_count)
        power.close()

    def test_invalid_estop_timeout_keeps_other_cards_available(self):
        plugins = {name: {"enabled": False} for name in ("hand", "hand_state", "arm", "model")}
        for field, value in (("state_timeout_sec", "bad"), ("http_timeout_sec", "bad"),
                             ("state_timeout_sec", 0.0004)):
            with self.subTest(field=field, value=value), patch("builtins.print"), patch.object(
                    device.EStopPlugin, "_read_pac_status", return_value={}):
                plugins["estop"] = {field: value}
                bundle = device.AdamDeviceBundle({"plugins": plugins}, "adam", None, Mock())
                data = bundle.dispatch("estop", {"action": "info"})["data"]
                self.assertIn(field, data["config_warning"])
                self.assertIsNone(data["emergency_stop"])
                self.assertEqual("ready", bundle.dispatch("loco", {"action": "info"})["state"])

    def test_submillisecond_estop_timeout_rejected_before_reservation(self):
        for value in (0.0004, "0.0004"):
            with self.subTest(value=value), patch("builtins.print"):
                power = self.make_power({"state_timeout_sec": value}, Mock())
                self.assertEqual(5000, power.stale_after_ms)
                self.assertIn("1 ms", power.config_warning)
                self.assert_power_rejected(f"estop.state_timeout_sec={value!r}")
                power.close()

    def test_estop_timeout_defaults_and_numeric_strings(self):
        for config, stale_ms, http_s in (
                ({}, 5000, 2.0),
                ({"state_timeout_sec": 0.001}, 1, 2.0),
                ({"state_timeout_sec": "0.001"}, 1, 2.0),
                ({"state_timeout_sec": 1.2349}, 1234, 2.0),
                ({"state_timeout_sec": "1.25", "http_timeout_sec": "0.05"}, 1250, 0.1)):
            with self.subTest(config=config):
                power = self.make_power(config, Mock())
                self.assertEqual("", power.startup_error)
                self.assertEqual(stale_ms, power.stale_after_ms)
                self.assertFalse(power.config_warning)
                self.assertEqual(http_s, power._http_timeout)
                power.close()

    def test_estop_ros_initialization_failure_blocks_reservation(self):
        for step in ("node", "timer"):
            with self.subTest(step=step), patch("builtins.print"):
                factory = Mock()
                if step == "node":
                    factory.side_effect = RuntimeError("node failed")
                else:
                    factory.return_value.create_timer.side_effect = RuntimeError("timer failed")
                power = self.make_power({}, factory)
                if step == "timer":
                    factory.return_value.destroy_node.assert_called_once()
                self.assertIsNone(power._pub)
                self.assertIn("ROS 2", power.dispatch("info", {})["error"])
                self.assertNotIn("poll_rate_hz", power.start()["error"])
                self.assert_power_rejected(f"{step} failed")
                power.close()

    def test_pac_poll_rate_uses_timer_config_and_keeps_age_limit(self):
        for config, hz, accepted in (
                ({}, 2., True), ({"poll_rate_hz": "1.5"}, 1.5, True),
                ({"poll_rate_hz": .5}, .5, False), ({"poll_rate_hz": 1}, 1., False),
                ({"poll_rate_hz": 1.05}, 1.05, False),
                ({"poll_rate_hz": 1000 / 900}, 1000 / 900, False),
                ({"poll_rate_hz": 1.12}, 1.12, True),
                ({"state_timeout_sec": .6}, 2., False), ({"state_timeout_sec": .601}, 2., True)):
            with self.subTest(config=config):
                self.node.create_subscription.reset_mock()
                node = Mock()
                power = self.make_power(config, Mock(return_value=node))
                node.create_timer.assert_called_once_with(1 / hz, power._tick)
                self.assertEqual({"state": "running"}, power.start())
                if accepted:
                    self.assertEqual(1000, self.start()["pac_limit_ms"])
                    self.assertEqual("idle", self.servo.stop()["state"])
                else:
                    self.assert_power_rejected("100 ms")
                power.close()
        self.pub.Write.assert_not_called()

    def test_shared_writer_keeps_all_29_other_joints(self):
        self.start()
        self.send()
        out = self.tick()
        expected = [m.q for m in self.motors]
        expected[device.ADAM_PRO_JOINTS.index("neckPitch")] += .002
        expected[device.ADAM_PRO_JOINTS.index("neckYaw")] -= .002
        self.assertEqual(out, expected)
        self.assertEqual(self.arm._writes, 1)
        self.motors[2].q += .01
        self.motors[17].q -= .02
        self.assertEqual(self.tick()[:15], expected[:15])
        self.assertEqual(self.tick()[17:], expected[17:])

    def test_descriptor_ttl_ceiling_matches_sink_rejection(self):
        self.start()
        self.assertEqual(500, self.servo.interface.max_command_ttl_ms)
        self.send(ttl_ms=500)
        self.assertGreater(self.tick()[16], self.motors[16].q)
        self.send(ttl_ms=501)
        self.assertIn("ttl_ms exceeds 500 ms", self.servo.reason)
        # Rejection cannot renew the first command's 300 ms observation budget.
        self.assertEqual(self.tick(.29), [m.q for m in self.motors])

    def test_invalid_messages_do_not_arm(self):
        self.start()
        for frame in ({"values": [1., 0., 0., 0., .1, 0.]}, {"mode": "joint_position"},
                      {"ttl_ms": 501}, {"obs_stamp_ms": 1}, {"obs_stamp_ms": None},
                      {"stamp_ms": 0}, {"values": [0.]*5 + [math.nan]}, {"seq": True}):
            self.send(**frame)
            self.tick()
        self.servo.receive(self.servo.session, "{")
        self.pub.Write.assert_not_called()

    def test_pinned_axes_rejected_by_sink_without_extending_motion(self):
        self.start()
        self.send(ttl_ms=150)
        self.assertGreater(self.tick()[16], self.motors[16].q)
        self.now += .1
        for i, name in enumerate(("vx", "vy", "vz", "wx")):
            for value in (-1., 1e-9):
                values = [0.] * 4 + [.1, .1]
                values[i] = value
                self.send(values=values, ttl_ms=500)
                self.assertIn(name, self.servo.reason)
        self.assertEqual(self.tick(.04), [m.q for m in self.motors])

    def test_stop_stale_callbacks_and_reconnect(self):
        self.start()
        old_callback = self.node.create_subscription.call_args.args[2]
        self.send()
        self.tick()
        self.arm._RELEASE_SECONDS = .05
        with patch.object(time, "sleep", side_effect=lambda _: self.tick()):
            self.assertEqual("idle", self.servo.stop()["state"])
        self.assertIsNone(self.tick())
        self.assertFalse(self.servo.stop()["reserved"])
        self.assertIsNone(self.arm.target_provider)
        self.assertFalse(self.arm._active)
        self.assertFalse(self.arm._streaming)
        self.assertEqual(0., self.pub.Write.call_args.args[0].motor_cmd[self.servo.indices[0]].kp)
        self.start()
        self.send()
        self.servo.executor.add_node.assert_called_once()
        old_callback(SimpleNamespace(data="{}"))
        self.assertEqual("", self.servo.reason)
        self.tick()
        self.assertTrue(self.arm._active)

    def test_release_ramps_upper_kp_with_legs_and_damping_unchanged(self):
        self.start()
        self.send()
        self.tick()
        with patch.object(time, "sleep", side_effect=lambda _: self.tick()):
            self.assertEqual("idle", self.servo.stop()["state"])
        packets = [call.args[0].motor_cmd for call in self.pub.Write.call_args_list]
        for i in range(len(self.motors)):
            gains = [frame[i].kp for frame in packets]
            if i < device.ADAM_PRO_JOINTS.index("waistRoll"):
                self.assertEqual(gains, [gains[0]] * len(gains))
            else:
                self.assertGreater(gains[0], gains[len(gains) // 2])
                self.assertGreater(gains[len(gains) // 2], 0.)
                self.assertEqual(gains[-1], 0.)
                self.assertEqual(gains, sorted(gains, reverse=True))
            self.assertTrue(all(frame[i].kd == packets[0][i].kd for frame in packets))
            self.assertEqual(packets[-1][i].q, self.motors[i].q)
        self.assertIsNone(self.tick())

    def test_stop_rebases_both_neck_targets_before_ramping(self):
        self.start()
        self.send()
        initial = self.tick()
        pitch, yaw = self.servo.indices
        measured = initial.copy()
        measured[pitch] += math.radians(12.)
        measured[yaw] -= math.radians(13.)

        def release_tick(_):
            if self.pub.Write.call_count == 1:
                # The feedback changes after stop, before the first release write.
                self.motors[pitch].q, self.motors[yaw].q = measured[pitch], measured[yaw]
                self.motors[0].q += .01  # Do not re-seed the other 29 targets.
            self.tick()

        started = self.now
        with patch.object(time, "sleep", side_effect=release_tick):
            result = self.servo.stop()
        self.assertEqual("idle", result["state"], result)
        self.assertFalse(result["reserved"])
        self.assertAlmostEqual(self.now - started, 1.5, delta=.021)
        packets = [call.args[0].motor_cmd for call in self.pub.Write.call_args_list]
        for packet in packets[1:]:
            self.assertEqual(measured, [m.q for m in packet])
        gains = [packet[pitch].kp for packet in packets]
        self.assertGreater(gains[0], gains[len(gains) // 2])
        self.assertGreater(gains[len(gains) // 2], 0.)
        self.assertEqual(sorted(gains, reverse=True), gains)
        self.assertEqual(0., gains[-1])
        self.assertIsNone(self.tick())

    def test_release_still_checks_tracking_and_feedback_after_first_frame(self):
        for reason in ("tracking error", "lowstate age"):
            with self.subTest(reason=reason):
                self.pub.Write.reset_mock()
                self.start()
                self.send()
                self.tick()
                pitch = self.servo.indices[0]

                def release_tick(_):
                    if self.pub.Write.call_count == 1:
                        self.tick()
                    elif reason == "tracking error":
                        self.motors[pitch].q += math.radians(12.)
                        self.tick()
                    else:
                        self.tick(.16, fresh=False)

                with patch.object(time, "sleep", side_effect=release_tick):
                    failed = self.servo.stop()
                self.assertIn(reason, failed["fault"])
                self.assertTrue(failed["reserved"])
                self.assertEqual(2, self.pub.Write.call_count)
                self.assertIsNone(self.tick())
                with patch.object(time, "sleep", side_effect=lambda _: self.tick()):
                    self.assertEqual("idle", self.servo.stop()["state"])
                self.assertEqual(3, self.pub.Write.call_count)
                last = self.pub.Write.call_args.args[0].motor_cmd
                self.assertEqual(self.motors[pitch].q, last[pitch].q)
                self.assertEqual(0., last[pitch].kp)

    def test_stop_retry_after_timeout_does_not_rebase_an_existing_ramp(self):
        self.start()
        self.send()
        self.tick()

        def stall_after_first_write(_):
            self.tick()
            self.now += 2.1

        with patch.object(time, "sleep", side_effect=stall_after_first_write):
            self.assertIn("timeout", self.servo.stop()["error"])
        self.motors[self.servo.indices[0]].q += math.radians(12.)
        with patch.object(time, "sleep", side_effect=lambda _: self.tick()):
            retry = self.servo.stop()
            self.assertIn("tracking error", retry["fault"])
            self.assertTrue(retry["reserved"])
            self.assertEqual(2, self.pub.Write.call_count)
            self.assertEqual("idle", self.servo.stop()["state"])

    def test_busy_both_ways(self):
        self.arm._active = True
        self.servo.dispatch("config", ALLOW)
        self.assertEqual("error", self.servo.dispatch("start", START)["state"])
        self.arm._active = False
        self.start()
        self.assertEqual("RESOURCE_BUSY", self.arm._set_targets({"neckYaw": .2})["code"])
        reply = self.arm.dispatch("stop", {})
        self.assertTrue(reply["success"])
        self.assertEqual("idle", reply["state"])
        self.assertEqual("head_servo", reply["lowcmd_owner"])
        self.assertTrue(reply["lowcmd_reserved"])
        self.assertIs(self.arm.target_provider, self.servo)
        head = device.HeadControlPlugin(self.arm)
        self.assertEqual("RESOURCE_BUSY", head.dispatch("set_angles", {"yaw_deg": 2})["code"])
        self.pub.Write.assert_not_called()

    def test_arm_stop_does_not_release_active_servo_or_resume_it(self):
        self.start()
        self.send()
        self.tick()
        self.assertTrue(self.arm.lowcmd_active)
        self.assertEqual("paused", self.servo.dispatch("pause", {})["state"])
        self.assertEqual("paused", self.servo.dispatch("start", START)["state"])
        reply = self.arm.dispatch("stop", {})
        self.assertEqual("idle", reply["state"])
        self.assertEqual("head_servo", reply["lowcmd_owner"])
        self.assertTrue(self.arm.lowcmd_active)
        state = self.arm.dispatch("get_state", {})
        self.assertEqual("idle", state["state"])
        self.assertEqual("head_servo", state["lowcmd_owner"])
        self.assertTrue(state["lowcmd_reserved"])
        self.assertEqual(0, state["tracking_joint_count"])
        self.assertIsNone(self.arm._release_started_at)
        self.assertFalse(self.arm._stop_event.is_set())
        self.assertEqual("paused", self.servo.dispatch("info", {})["state"])
        self.assertIsNotNone(self.tick())
        self.arm._RELEASE_SECONDS = .05
        with patch.object(time, "sleep", side_effect=lambda _: self.tick()):
            self.assertEqual("idle", self.servo.stop()["state"])
        self.assertIsNone(self.arm.target_provider)
        self.assertEqual({"success": True, "state": "idle"}, self.arm.dispatch("stop", {}))

    def test_busy_while_arm_release_is_pending(self):
        self.servo.dispatch("config", ALLOW)
        self.arm._release_started_at = self.now
        reply = self.servo.dispatch("start", START)
        self.assertIn("RESOURCE_BUSY", reply["error"])
        self.assertIsNone(self.arm.target_provider)
        self.assertEqual(self.now, self.arm._release_started_at)
        self.pub.Write.assert_not_called()
        self.arm._release_started_at = None
        self.start()

    def test_navi_lease_precedes_watchdog_and_silence_does_not_release(self):
        self.start()
        self.assertEqual(500, build_descriptor()["rate"]["watchdog_ms"])
        self.send(ttl_ms=200)
        self.assertGreater(self.tick(.19)[16], self.motors[16].q)
        hold = [m.q for m in self.motors]
        self.assertEqual(hold, self.tick(.011))
        self.assertIn("expired", self.servo.reason)
        self.assertEqual(0, self.servo.sink.stats()["watchdog_strikes"])
        self.assertEqual(hold, self.tick(.30))
        self.assertEqual(1, self.servo.sink.stats()["watchdog_strikes"])
        for _ in range(4):
            self.assertEqual(hold, self.tick(.501))
        self.assertTrue(self.servo.sink.stats()["stood_down"])
        self.assertIs(self.arm.target_provider, self.servo)
        self.assertFalse(self.servo.fault)
        self.send(ttl_ms=200)
        self.assertGreater(self.tick()[16], hold[16])
        self.assertFalse(self.servo.sink.stats()["stood_down"])

    def test_zero_and_expiry_brake_to_feedback(self):
        self.start()
        self.send()
        self.tick()
        self.send(0., 0.)
        self.assertEqual(self.tick(), [m.q for m in self.motors])
        self.send()
        self.tick()
        self.assertEqual(self.tick(.16), [m.q for m in self.motors])
        self.assertTrue(self.servo.sink.holding)
        self.assertEqual(self.tick(.7), [m.q for m in self.motors])

    def test_pause_resume_waits_for_new_command(self):
        self.start()
        self.send()
        self.tick()
        self.servo.dispatch("pause", {})
        self.send()
        self.tick()
        self.servo.dispatch("resume", {})
        self.send(stamp_ms=int(self.now * 1000) - 1)
        self.assertIn("predates", self.servo.reason)
        self.assertIn("clock skew", self.servo.dispatch("info", {})["reason"])
        self.assertEqual(self.tick(), [m.q for m in self.motors])
        self.send()
        self.assertEqual("", self.servo.dispatch("info", {})["reason"])
        self.assertNotEqual(self.tick(), [m.q for m in self.motors])

    def test_spinning_or_incomplete_robot_does_not_activate(self):
        self.start()
        self.motors[0].dq = .151
        self.send()
        self.tick()
        self.assertTrue(self.servo.paused)
        self.assertIn("0.151 > 0.15", self.servo.fault)
        self.motors.pop()
        result = self.servo.dispatch("resume", {})
        self.assertIn(f"expected {len(device.ADAM_PRO_JOINTS)} motors", result["error"])
        self.send()
        self.tick()
        self.pub.Write.assert_not_called()

    def test_takeover_speed_gate_applies_only_to_fresh_seeds(self):
        self.start()
        self.motors[0].dq = -.11042  # observed peak magnitude in three idle captures
        self.send()
        self.assertIsNotNone(self.tick())
        self.motors[16].dq = .3
        self.assertIsNotNone(self.tick())
        self.assertIsNone(self.tick(.16, fresh=False))
        self.stamp = self.now
        self.assertIn("0.300 > 0.15", self.servo.dispatch("resume", {})["error"])
        self.motors[16].dq = 0.
        self.assertEqual("running", self.servo.dispatch("resume", {})["state"])
        self.assertIsNone(self.tick())
        self.send()
        self.assertIsNotNone(self.tick())

    def test_stale_or_duplicate_feedback(self):
        node = SimpleNamespace(_lock=threading.Lock(), _latest_state=None,
                               _active=False, _leg_odom_active=False)
        for _ in range(2):
            device._StatePublisherNode.update_state(node, self.sample)
            self.now += .2
        self.assertEqual(node._progress_at, 1000.)
        self.start()
        self.send()
        self.tick(fresh=False)
        self.assertTrue(self.servo.paused)
        self.pub.Write.assert_not_called()

    def test_discovery_discards_unmatched_commands_without_latching_a_fault(self):
        self.start()
        self.pub.IsMatched.return_value = False
        for _ in range(4):
            self.send(.5, 0.)
            self.assertIsNone(self.tick())
        info = self.servo.dispatch("info", {})
        self.assertEqual("running", info["state"])
        self.assertFalse(info["fault"])
        self.assertFalse(info["lowcmd_active"])
        self.assertIn("waiting", info["reason"])
        self.pub.IsMatched.return_value = True
        self.assertIsNone(self.tick())  # a match cannot replay the last velocity
        self.motors[0].q += .01
        self.send(.5, 0.)
        out = self.tick()
        self.assertEqual(out[0], self.motors[0].q)
        self.assertAlmostEqual(out[16], self.motors[16].q + .002)

    def test_reader_loss_after_takeover_requires_resume_and_fresh_input(self):
        self.start()
        self.send()
        self.tick()
        self.pub.IsMatched.return_value = False
        self.assertIsNone(self.tick())
        self.assertIn("no matched DDS reader", self.servo.fault)
        self.assertEqual("error", self.servo.dispatch("resume", {})["state"])
        self.pub.IsMatched.return_value = True
        self.send()
        self.assertIsNone(self.tick())
        self.assertEqual("running", self.servo.dispatch("resume", {})["state"])
        self.assertIsNone(self.tick())
        self.send()
        self.assertIsNotNone(self.tick())

    def test_power_and_motor_fault(self):
        self.start()
        for power, state in ((True, 0), (None, 0), (False, 1)):
            self.power["emergency_stop"] = power
            self.motors[1].state = state
            self.servo.dispatch("resume", {})
            self.send()
            self.tick()
            self.assertTrue(self.servo.paused)
        self.pub.Write.assert_not_called()

    def test_dds_write_does_not_hold_target_lock(self):
        def write(_command):
            if not self.arm.target_lock.acquire(blocking=False):
                return False
            self.arm.target_lock.release()
            return True

        self.pub.Write.side_effect = write
        self.start()
        self.send()
        self.tick()
        self.assertEqual(self.servo.writes, 1, self.servo.fault)

    def test_write_failure_pauses(self):
        self.start()
        self.pub.Write.return_value = False
        self.send()
        self.tick()
        self.assertTrue(self.servo.paused)
        self.assertEqual(self.arm._writes, 0)

    def test_velocity_lead_with_stationary_feedback(self):
        self.start()
        pitch, yaw = self.servo.indices
        for _ in range(30):
            self.send(.5, -.5)
            out = self.tick()
        self.assertAlmostEqual(out[pitch], self.motors[pitch].q + LEAD)
        self.assertAlmostEqual(out[yaw], self.motors[yaw].q - LEAD)

    def test_low_speed_lag_catchup_and_zero_do_not_generate_a_target_jump(self):
        # Approximate the observed slow yaw, lag and catch-up with fresh
        # 10 Hz inputs and stationary feedback between encoder changes.
        self.start()
        yaw = self.servo.indices[1]
        self.motors[yaw].q = math.radians(13.)
        target = self.motors[yaw].q
        for i in range(65):
            if i % 5 == 0:
                self.send(0., -.046)
            if i == 60:
                self.motors[yaw].q -= math.radians(2.82)
            new = self.tick()[yaw]
            self.assertAlmostEqual(new - target, -.046 * .02)
            target = new
        self.send(0., 0.)
        hold = self.motors[yaw].q
        self.assertEqual(self.tick()[yaw], hold)
        self.motors[yaw].q += math.radians(.01)
        for _ in range(30):
            self.assertEqual(self.tick()[yaw], hold)

    def test_active_limits_in_both_directions(self):
        pitch, yaw = self.servo.indices
        self.arm._RELEASE_SECONDS = .05
        for sign in (1, -1):
            with self.subTest(sign=sign):
                self.motors[pitch].q = math.radians(sign * 44.9)
                self.motors[yaw].q = math.radians(sign * 54.9)
                self.assertEqual(self.start()["limits_deg"], {"pitch": 45., "yaw": 55.})
                self.send(sign * .1, sign * .1)
                for _ in range(3):
                    out = self.tick()
                    self.assertAlmostEqual(math.degrees(out[pitch]), sign * 45.)
                    self.assertAlmostEqual(math.degrees(out[yaw]), sign * 55.)
                with patch.object(time, "sleep", side_effect=lambda _: self.tick()):
                    self.assertEqual("idle", self.servo.stop()["state"])

    def test_missing_arm_writer_only_disables_servo(self):
        plugins = {name: {"enabled": False} for name in
                   ("arm", "state", "estop", "hand", "hand_state", "model")}
        plugins["head_servo"] = {"enabled": True}
        with patch.object(device, "HAS_ROS2", True), patch("builtins.print") as log:
            bundle = device.AdamDeviceBundle({"plugins": plugins, "variant": "pro"}, "adam", Mock(), None)
        log.assert_any_call(f"[adam] WARNING: {device.HEAD_SERVO_ARM_REQUIRED}", flush=True)
        self.assertNotIn("arm_control", bundle._tool_map)
        self.assertIn("head_servo", {tool["name"] for tool in bundle.get_all_tools()})
        for action in ("info", "config", "start"):
            result = bundle.dispatch("head_servo", {"action": action})
            self.assertEqual("error", result["state"])
            self.assertIn("plugins.arm.enabled", result["error"])
        self.assertFalse(bundle.dispatch("head_servo", {"action": "stop"})["reserved"])
        self.assertNotIn("error", bundle.dispatch("loco", {"action": "info"}))
        bundle.close_all()

    def test_missing_ros2_warns_only_for_enabled_servo(self):
        plugins = {name: {"enabled": False} for name in
                   ("state", "estop", "loco", "hand", "hand_state", "model")}
        for enabled in (True, False):
            plugins["head_servo"] = {"enabled": enabled}
            with self.subTest(enabled=enabled), patch.object(device, "HAS_ROS2", False), \
                    patch("builtins.print") as log:
                bundle = device.AdamDeviceBundle({"plugins": plugins, "variant": "pro"}, "adam", None, None)
                self.addCleanup(bundle.close_all)
                self.assertIn("arm_control", bundle._tool_map)
                self.assertNotIn("head_servo", bundle._tool_map)
                warnings = [c.args[0] for c in log.call_args_list if c.args and "head_servo" in c.args[0]]
                self.assertEqual(int(enabled), len(warnings))
                if enabled:
                    self.assertIn("WARNING", warnings[0])
                    self.assertIn("ROS 2", warnings[0])

    def test_topic_registration(self):
        plugins = {name: {"enabled": False} for name in
                   ("state", "estop", "loco", "hand", "hand_state", "model")}
        plugins["head_servo"] = {"enabled": True}
        with patch.object(device, "HAS_ROS2", True):
            bundle = device.AdamDeviceBundle({"plugins": plugins, "variant": "pro"}, "adam", Mock(), None)
        self.assertIn("head_servo", bundle._tool_map)
        self.assertIs(bundle._tool_map["head_servo"].arm, bundle._tool_map["arm_control"])
        bundle.dispatch("head_servo", dict(ALLOW, action="config"))
        self.assertEqual("error", bundle.dispatch("head_servo", dict(START, action="start"))["state"])

    def test_single_instance_consent_checks_id_but_cannot_identify_replay(self):
        tool = self.servo.get_tool()
        self.assertFalse(tool["multiInstance"])
        field = tool["configSchema"]["properties"]["allow_full_body_hold"]
        self.assertEqual("instance", field["scope"])
        self.assertFalse(field["default"])
        self.start()
        other = dict(ALLOW, instance_id="adam2")
        self.assertEqual("error", self.servo.dispatch("config", other)["state"])
        self.assertEqual("idle", self.servo.stop()["state"])
        start = dict(START, instance_id="adam2")
        self.assertEqual("error", self.servo.dispatch("start", start)["state"])
        # An old shared true replayed with adam2's ID looks like a new config.
        self.assertEqual("configured", self.servo.dispatch("config", other)["state"])
        self.assertEqual("error", self.servo.dispatch("start", START)["state"])
        with patch.dict(sys.modules, self.ros_modules):
            self.assertEqual("ready", self.servo.dispatch("start", start)["state"])
        self.assertEqual("idle", self.servo.stop()["state"])
        self.pub.Write.assert_not_called()

    def test_config_scoped_and_revocable(self):
        self.servo.dispatch("config", ALLOW)
        self.assertEqual("error", self.servo.dispatch("start", dict(START, instance_id="other"))["state"])
        self.arm._state_ready.clear()
        self.assertEqual("error", self.servo.dispatch("start", START)["state"])
        self.arm._state_ready.set()
        self.start()
        self.servo.dispatch("config", dict(ALLOW, allow_full_body_hold=False))
        self.assertIsNone(self.arm.target_provider)
        self.assertEqual("error", self.servo.dispatch("start", START)["state"])

    def test_feedback_loss_requires_resume_and_new_frame(self):
        self.start()
        self.send()
        self.tick()
        self.assertIsNone(self.tick(.16, fresh=False))
        info = self.servo.dispatch("info", {})
        self.assertEqual("paused", info["state"])
        repeated = self.servo.dispatch("start", START)
        self.assertEqual("paused", repeated["state"])
        self.assertEqual(info["fault"], repeated["fault"])
        self.assertTrue(info["reserved"])
        self.assertFalse(info["lowcmd_active"])
        self.assertIsNone(info["actual_deg"])
        self.assertGreater(info["feedback_age_ms"], 150)
        self.assertIn("lowstate age", info["fault"])
        self.assertEqual("error", self.servo.dispatch("resume", {})["state"])
        self.send()
        self.assertIsNone(self.tick())
        self.motors[0].q += .02
        self.servo.dispatch("resume", {})
        self.assertIsNone(self.tick())
        self.send()
        self.assertEqual(self.motors[0].q, self.tick()[0])
        self.assertEqual(2, self.pub.Write.call_count)

    def test_fault_stays_silent_until_still_then_stop_uses_one_fresh_frame(self):
        self.start()
        self.send()
        self.tick()
        before = self.pub.Write.call_args.args[0].motor_cmd
        self.assertIsNone(self.tick(.16, fresh=False))
        self.assertIn("lowstate age", self.servo.fault)
        self.motors[0].dq = .16
        self.send()
        self.assertIsNone(self.tick())
        self.assertIn("motor 0", self.servo.dispatch("resume", {})["error"])
        with patch.object(time, "sleep", side_effect=lambda _: self.tick()):
            failed = self.servo.stop()
            self.assertTrue(failed["reserved"])
            self.assertIn("motor 0", failed["fault"])
            self.assertEqual(1, self.pub.Write.call_count)
            self.motors[0].dq = 0.
            for motor in self.motors:
                motor.q += .01
            self.assertIsNone(self.tick())
            self.assertFalse(self.servo.stop()["reserved"])
        self.assertIsNone(self.tick())
        self.assertEqual(2, self.pub.Write.call_count)
        last = self.pub.Write.call_args.args[0].motor_cmd
        self.assertEqual([m.q for m in self.motors], [m.q for m in last])
        self.assertEqual([m.kp for m in before[:12]] + [0.] * 19, [m.kp for m in last])
        self.assertEqual([m.kd for m in before], [m.kd for m in last])
        self.assertIsNone(self.arm.target_provider)

    def test_stop_can_retry_when_dds_rejects_release(self):
        self.start()
        self.send()
        self.tick()
        self.arm._RELEASE_SECONDS = .05
        with patch.object(time, "sleep", side_effect=lambda _: self.tick()):
            self.pub.Write.return_value = False
            self.assertEqual("error", self.servo.stop()["state"])
            self.assertEqual("head_servo", self.arm.dispatch("stop", {})["lowcmd_owner"])
            self.assertIs(self.arm.target_provider, self.servo)
            self.assertEqual("error", self.servo.dispatch("start", START)["state"])
            self.assertEqual("releasing", self.servo.dispatch("info", {})["state"])
            self.pub.Write.return_value = True
            self.pub.IsMatched.return_value = False
            self.assertEqual("error", self.servo.stop()["state"])
            self.pub.IsMatched.return_value = True
            self.motors[0].q += .01
            self.assertEqual("idle", self.servo.stop()["state"])
            last = self.pub.Write.call_args.args[0].motor_cmd
            self.assertEqual(0., last[16].kp)
            self.assertEqual(self.motors[0].q, last[0].q)
            self.assertEqual(3, self.pub.Write.call_count)
            self.assertIsNone(self.arm.target_provider)

    def test_per_axis_stop_and_watchdog_rebase(self):
        self.start()
        for _ in range(5):
            self.send(.5, .5)
            self.tick()
        self.send(0., .5)
        pitch, yaw = self.servo.indices
        out = self.tick()
        self.assertEqual(out[pitch], self.motors[pitch].q)
        self.assertGreater(out[yaw], self.motors[yaw].q)
        self.tick(.2)
        self.send(0., -.5)
        self.assertLess(self.tick()[yaw], self.motors[yaw].q)

    def make_bundle(self):
        bundle = device.AdamDeviceBundle.__new__(device.AdamDeviceBundle)
        bundle._arm = self.arm
        bundle._loco = None
        return bundle

    def test_arbitration_survives_tool_renames(self):
        plugins = {name: {"enabled": False} for name in
                   ("state", "estop", "hand", "hand_state", "model", "waist", "head")}
        bundle = device.AdamDeviceBundle({"plugins": plugins, "variant": "pro"}, "adam", None, Mock())
        self.addCleanup(bundle.close_all)
        arm = bundle._tool_map.pop("arm_control")
        loco = bundle._tool_map.pop("loco")
        bundle._tool_map.update({"arm_alias": arm, "walk_alias": loco})
        with patch.object(loco, "move_pending", return_value=True):
            self.assertIn("loco.move", bundle._motion_conflict(None))
        with patch.object(arm, "_target_provider", self.servo), patch.object(loco, "dispatch") as call:
            self.assertEqual("RESOURCE_BUSY", bundle.dispatch("walk_alias", {"action": "move"})["code"])
            call.assert_not_called()

    def test_conflicting_motion_requests(self):
        self.start()
        bundle = self.make_bundle()
        # Include the optional FSM cards without enabling them on Adam.
        bundle._tool_map = {"arm_control": self.arm}
        for cls in (device.RlLocoPlugin, device.MotionPlugin,
                    device.TrackingMotionPlugin, device.PosturePlugin, device.ControlModePlugin):
            plugin = cls({}, "", None, Mock())
            tool = plugin.get_tool()
            name = "alias_" + tool["name"]
            bundle._tool_map[name] = plugin
            plugin.dispatch = Mock(return_value={"success": True})
            verbs = set(tool["inputSchema"]["properties"]["action"]["enum"])
            allowed = {"get_state", "list_actions", "info", "stop", "start"}
            for action in (verbs | {"new_motion_verb", "stop_move", "stop_and_play"}) - allowed:
                self.assertEqual(bundle.dispatch(name, {"action": action})["code"], "RESOURCE_BUSY")
            plugin.dispatch.assert_not_called()
            for action in verbs & allowed:
                self.assertTrue(bundle.dispatch(name, {"action": action})["success"])

    def test_lowcmd_gate_follows_plugin_declaration(self):
        self.start()
        bundle = self.make_bundle()
        dispatch = Mock(return_value={"success": True})
        plugin = SimpleNamespace(LOWCMD_COMPATIBLE_ACTIONS=("stop",), dispatch=dispatch)
        other = SimpleNamespace(dispatch=Mock(return_value={"success": True}))
        bundle._tool_map = {"arm_control": self.arm, "new_rl": plugin, "camera": other}

        self.assertEqual("RESOURCE_BUSY", bundle.dispatch("new_rl", {"action": "move"}).get("code"))
        dispatch.assert_not_called()
        self.assertTrue(bundle.dispatch("new_rl", {"action": "stop"})["success"])
        dispatch.assert_called_once()
        plugin.LOWCMD_COMPATIBLE_ACTIONS = ()
        self.assertEqual("RESOURCE_BUSY", bundle.dispatch("new_rl", {"action": "stop"}).get("code"))
        dispatch.assert_called_once()
        self.assertTrue(bundle.dispatch("camera", {"action": "capture"})["success"])
        other.dispatch.assert_called_once()

    def test_rl_lifecycle_during_head_reservation(self):
        self.start()
        bundle = self.make_bundle()
        for cls in (device.TrackingMotionPlugin, device.PosturePlugin, device.ControlModePlugin):
            with self.subTest(plugin=cls.__name__):
                grpc = Mock()
                read = grpc.get_control_state if cls is device.ControlModePlugin else grpc.get_robot_state
                read.return_value = {"success": True, "mode": "STOP"}
                plugin = cls({}, "", None, grpc)
                name = plugin.get_tool()["name"]
                bundle._tool_map = {"arm_control": self.arm, name: plugin}
                for action in ("start", "stop"):
                    self.assertEqual(device._lifecycle.reply(action), bundle.dispatch(name, {"action": action}))
                self.assertFalse(grpc.mock_calls)
                self.assertEqual(read.return_value, bundle.dispatch(name, {"action": "info"}))
                read.assert_called_once_with()
                self.assertIs(self.arm.target_provider, self.servo)
        self.pub.Write.assert_not_called()

    def test_rl_stops_do_not_change_lowcmd_ownership(self):
        self.start()
        grpc = Mock()
        bundle = self.make_bundle()
        bundle._tool_map = {"arm_control": self.arm, "loco": device.RlLocoPlugin({}, "", None, grpc),
                            "motion": device.MotionPlugin({}, "", None, grpc)}
        bundle.dispatch("loco", {"action": "stop"})
        bundle.dispatch("motion", {"action": "stop"})
        grpc.set_velocity.assert_called_once_with(0., 0., 0.)
        grpc.set_motion.assert_called_once_with("STOP", "")
        grpc.set_control_mode.assert_not_called()
        grpc.set_mode.assert_not_called()
        self.assertIs(self.arm.target_provider, self.servo)

    def test_unknown_loco_verb_never_enters_walking_mode(self):
        grpc = Mock()
        loco = device.RlLocoPlugin({}, "", None, grpc)
        self.assertIsNone(loco.dispatch("unknown", {}))
        self.assertFalse(grpc.mock_calls)

    def test_consent_and_start_require_named_instances(self):
        for extra in ({}, {"instance_id": ""}, {"instance_id": "  "}, {"instance_id": None}):
            config = dict(extra, allow_full_body_hold=True)
            self.assertEqual("error", self.servo.dispatch("config", config)["state"])
            self.assertEqual("error", self.servo.dispatch("start", dict(extra, input_topic=TOPIC))["state"])
        self.assertIsNone(self.arm.target_provider)
        self.start()
        self.servo.dispatch("config", {"allow_full_body_hold": False})
        self.assertIsNone(self.arm.target_provider)

    def test_first_poll_discards_input_even_if_poll_finishes_before_writer_tick(self):
        reader = Mock(return_value={"actuator_status": True, "rcu_power_enabled": True})
        self.servo.power = power = device.EStopPlugin({}, "adam", None, None, status_reader=reader)
        self.assertTrue(self.start()["pac_pending"])
        self.send(.5, 0.)
        self.assertIsNone(self.tick())
        self.send(.5, 0.)
        info = self.servo.dispatch("info", {})
        self.assertEqual("running", info["state"])
        self.assertIn("waiting", info["reason"])
        self.assertTrue(info["pac_pending"])
        self.assertEqual(0, info["writes"])
        self.assertFalse(info["fault"])
        self.assertFalse(info["lowcmd_active"])
        reader.assert_not_called()
        power._refresh()
        self.assertFalse(self.servo.dispatch("info", {})["pac_pending"])
        self.assertIsNone(self.tick())
        self.send(.5, 0., seq=self.seq)  # replay of the last discarded frame
        self.assertIsNone(self.tick())
        self.pub.Write.assert_not_called()
        self.send(.5, 0.)
        self.assertAlmostEqual(self.tick()[16], self.motors[16].q + .002)
        reader.assert_called_once()

    def test_restart_waits_for_current_poll_and_can_stop_without_writing(self):
        self.servo.power = power = device.EStopPlugin({}, "adam", None, None,
            status_reader=lambda: {"actuator_status": True, "rcu_power_enabled": True})
        self.start()
        power._refresh()
        self.assertEqual(1, self.servo.stop()["pac_stats"]["count"])
        self.now += .01
        info = self.start()
        self.assertTrue(info["pac_pending"])
        self.assertIsNone(info["emergency_stop"])
        self.assertEqual(0, info["pac_stats"]["count"])
        self.send()
        self.assertIsNone(self.tick())
        self.assertFalse(self.servo.stop()["reserved"])
        self.pub.Write.assert_not_called()

    def test_first_completed_unsafe_or_incomplete_poll_is_not_warmup(self):
        for result in ({"actuator_status": False, "rcu_power_enabled": True},
                       {"actuator_status": True}, {"error": "PAC timeout"}):
            with self.subTest(result=result):
                self.servo.power = power = device.EStopPlugin({}, "adam", None, None,
                    status_reader=Mock(return_value=result))
                self.start()
                power._refresh()
                self.send()
                self.assertIsNone(self.tick())
                info = self.servo.dispatch("info", {})
                self.assertFalse(info["pac_pending"])
                self.assertTrue(info["fault"])
                self.assertEqual("paused", info["state"])
                self.assertFalse(self.servo.stop()["reserved"])
        self.pub.Write.assert_not_called()

    def test_pac_percentiles_do_not_hold_writer_or_power_lock(self):
        reader = Mock(return_value={"actuator_status": True, "rcu_power_enabled": True})
        self.servo.power = power = device.EStopPlugin({}, "adam", None, None, status_reader=reader)
        self.start()
        power.dispatch("info", {})
        reader.assert_called_once()

        def check_sort(samples):
            self.assertFalse(self.arm.target_lock.locked())
            self.assertFalse(power._lock.locked())
            return sorted(samples)

        check = Mock(side_effect=check_sort)
        with patch("estop.sorted", check, create=True), patch("head_servo.sorted", check, create=True):
            for action in ("info", "pause", "resume", "stop"):
                stats = self.servo.dispatch(action, {})["pac_stats"]
                self.assertEqual(1, stats["count"])
                self.assertEqual(0., stats["p95_ms"])
                self.assertEqual(0., stats["p99_ms"])
                self.assertNotIn("durations_ms", stats)
        check.assert_called()
        reader.assert_called_once()

    def test_pac_stats_separate_reader_duration_from_age_at_refresh(self):
        def read():
            self.now += .01
            return {"actuator_status": True, "rcu_power_enabled": True}

        self.servo.power = power = device.EStopPlugin({}, "adam", None, None, status_reader=read)
        self.start()
        for _ in range(100):
            power._refresh()
            self.now += .49
        power._status_reader = Mock(side_effect=TimeoutError("offline"))
        power._refresh()
        info = self.servo.dispatch("info", {})
        stats = info["pac_stats"]
        self.assertEqual(101, stats["count"])
        self.assertEqual(1, stats["incomplete"])
        self.assertEqual(10., stats["p95_ms"])
        self.assertEqual(10., stats["p99_ms"])
        self.assertEqual(510., stats["max_refresh_age_ms"])
        self.assertIsNone(info["estop_age_ms"])
        self.assertNotIn("poll_stats", power.cached_status())
        self.assertEqual(stats, self.servo.stop()["pac_stats"])

    def test_pac_age_includes_slow_poll_and_blocks_takeover(self):
        def read():
            self.now += 1.1
            return {"actuator_status": True, "rcu_power_enabled": True}

        self.servo.power = device.EStopPlugin({}, "adam", None, None, status_reader=read)
        self.start()
        self.servo.power._refresh()
        info = self.servo.dispatch("info", {})
        self.assertGreater(info["estop_age_ms"], 1000)
        self.assertEqual(1100., info["pac_stats"]["max_ms"])
        self.assertEqual(1100., info["pac_stats"]["last_ms"])
        self.assertEqual(info["estop_age_ms"], self.servo.power._data()["poll_age_ms"])
        self.send()
        self.assertIsNone(self.tick())
        self.assertIn("PAC age", self.servo.fault)

    def test_active_poll_timeout_still_requires_resume_and_new_input(self):
        self.servo.power = power = device.EStopPlugin({}, "adam", None, None,
            status_reader=lambda: {"actuator_status": True, "rcu_power_enabled": True})
        self.start()
        power._refresh()
        self.send()
        self.assertIsNotNone(self.tick())
        self.now += 1.01
        self.send()
        self.assertIsNone(self.tick())
        self.assertIn("PAC age", self.servo.fault)
        power._refresh()
        self.send()
        self.assertIsNone(self.tick())
        self.assertEqual("running", self.servo.dispatch("resume", {})["state"])
        self.assertIsNone(self.tick())
        self.send()
        self.assertIsNotNone(self.tick())

    def test_late_pac_reply_cannot_replace_newer_stop(self):
        def slow_read():
            self.now += .1
            power._status_reader = lambda: {"actuator_status": False, "rcu_power_enabled": False}
            power._refresh()
            return {"actuator_status": True, "rcu_power_enabled": True}

        power = device.EStopPlugin({}, "adam", None, None, status_reader=slow_read)
        power._refresh()
        self.assertTrue(power.cached_status()["emergency_stop"])

    def bind_rl(self, **plugins):
        bundle = self.make_bundle()
        grpc = Mock()
        power = device.EStopPlugin({}, "adam", None, grpc)
        power._get_json = Mock(return_value={"data": {
            "actuator_status": True, "enable_states": {"power": True}}})
        bundle._loco = plugins.get("loco")
        bundle._tool_map = {"arm_control": self.arm, "estop": power, **plugins}
        self.servo.conflict = bundle._motion_conflict
        self.servo.power = power
        return bundle, grpc.get_robot_state

    def test_missing_estop_rejected_before_reservation(self):
        self.servo.power = None
        self.servo.dispatch("config", ALLOW)
        with patch.object(self.arm, "attach_target_provider") as attach:
            result = self.servo.dispatch("start", START)
        self.assertIn("estop", result["error"])
        attach.assert_not_called()
        self.pub.Write.assert_not_called()

    def test_preflight_and_poll_use_same_fsm_fallback(self):
        # Preflight still checks the FSM when the optional loco card is disabled.
        bundle, read = self.bind_rl()
        power = self.servo.power
        read.return_value = {"fsm_state": None, "mode": "STAND_WALK"}
        self.assertIn("STAND_WALK", bundle._motion_conflict(power))
        read.return_value = {"mode": "STOP"}
        self.assertIn("STAND_WALK", bundle._motion_conflict(power))
        for mode in ("STAND_WALK", "MULTI_AGENT", "MOTION_TRACK", "ZERO", "JOG", "VISION_TERRAIN"):
            for fields in ({}, {"fsm_state": None}, {"fsm_state": ""}, {"fsm_state": "  "},
                           {"fsm_state": "STOP"}):
                with self.subTest(mode=mode, fields=fields):
                    read.return_value = {"success": True, "mode": mode, **fields}
                    self.assertIn(mode, bundle._motion_conflict(power))
                    power._refresh()
                    self.assertEqual(mode, power.cached_status()["fsm_state"])
                    read.return_value = {"success": True, "fsm_state": "STOP"}
                    self.assertEqual("", bundle._motion_conflict(power))
        read.return_value = {"success": True, "fsm_state": "MOTION_TRACK", "mode": "STOP"}
        self.assertIn("MOTION_TRACK", bundle._motion_conflict(power))

    def test_offline_fsm_does_not_imply_power_loss_or_revive_a_blocked_session(self):
        _, read = self.bind_rl()
        power = self.servo.power
        read.return_value = {"success": False, "code": "UNAVAILABLE"}
        self.start()
        power._refresh()
        info = self.servo.dispatch("info", {})
        self.assertIsNone(info["fsm_state"])
        self.assertEqual("UNAVAILABLE", info["fsm_status"])
        self.assertEqual(0, info["pac_stats"]["incomplete"])
        self.send()
        self.assertIsNotNone(self.tick())
        read.return_value = {"success": True, "fsm_state": None, "mode": "STAND_WALK"}
        power._refresh()
        read.side_effect = TimeoutError()
        power._refresh()
        self.assertEqual("TimeoutError", power.cached_status()["fsm_status"])
        self.assertIsNone(self.tick())
        self.assertIn("STAND_WALK", self.servo.fault)
        self.assertEqual("error", self.servo.dispatch("resume", {})["state"])
        self.assertEqual(4, read.call_count)  # No synchronous reads from writer or resume.
        with patch.object(time, "sleep", side_effect=lambda _: self.tick()):
            self.assertEqual("error", self.servo.stop()["state"])
            self.assertIs(self.arm.target_provider, self.servo)
            self.assertEqual(1, self.pub.Write.call_count)
            read.side_effect = None
            read.return_value = {"success": True, "fsm_state": "STOP"}
            power._refresh()
            self.motors[0].q += .02
            self.assertEqual("idle", self.servo.stop()["state"])
        self.assertEqual(2, self.pub.Write.call_count)
        last = self.pub.Write.call_args.args[0].motor_cmd
        self.assertEqual(self.motors[0].q, last[0].q)
        self.assertEqual(0., last[16].kp)
        self.assertIsNone(self.arm.target_provider)

    def test_local_rl_observations_survive_an_offline_preflight(self):
        grpc = Mock()
        grpc.set_control_mode.return_value = grpc.set_height.return_value = {"success": True}
        plugins = {name: {"enabled": False} for name in ("hand", "hand_state", "arm", "model")}
        plugins["motion"] = {"enabled": True}
        bundle = device.AdamDeviceBundle({"plugins": plugins}, "adam", None, grpc)
        for card, action, mode in (("loco", "set_height", "STAND_WALK"),
                                   ("motion", "info", "MULTI_AGENT")):
            with self.subTest(card=card):
                grpc.get_robot_state.return_value = {"success": True, "fsm_state": mode}
                self.assertTrue(bundle.dispatch(card, {"action": action, "height": 0.})["success"])
                grpc.get_robot_state.return_value = {"success": False, "code": "UNAVAILABLE"}
                self.assertIn(mode, bundle._motion_conflict(bundle._tool_map["estop"]))
        self.assertEqual(4, grpc.get_robot_state.call_count)

    def test_late_stop_response_cannot_erase_newer_rl_evidence(self):
        bundle, read = self.bind_rl()
        power = self.servo.power

        def delayed_stop():
            read.return_value = {"success": True, "tracking_playing": True}
            read.side_effect = None
            power._refresh()
            return {"success": True, "fsm_state": "STOP"}

        read.side_effect = delayed_stop
        self.assertIn("playing", bundle._motion_conflict(bundle._tool_map["estop"]))
        self.assertIn("playing", power.cached_status()["rl_conflict"])

    def test_stop_cancels_slow_preflight_without_releasing_next_session(self):
        bundle, read = self.bind_rl(posture=device.PosturePlugin({}, "", None, Mock()))
        entered, finish = threading.Event(), threading.Event()

        def blocked_state():
            entered.set()
            finish.wait(5)
            return {"success": True, "fsm_state": "STAND_WALK"}

        read.side_effect = blocked_state
        self.servo.dispatch("config", ALLOW)
        with ThreadPoolExecutor(max_workers=2) as pool:
            first = pool.submit(self.servo.dispatch, "start", START)
            try:
                self.assertTrue(entered.wait(2))
                self.assertEqual("starting", self.servo.dispatch("info", {})["state"])
                self.assertEqual("RESOURCE_BUSY", bundle.dispatch("posture", {"action": "set_mode"})["code"])
                self.assertEqual("idle", pool.submit(self.servo.stop).result(timeout=2)["state"])
                self.node.create_subscription.assert_not_called()
                read.side_effect = None
                read.return_value = {"success": True, "fsm_state": "STOP"}
                self.start()
            finally:
                finish.set()
            self.assertIn("取消", first.result(timeout=2)["error"])
        self.node.create_subscription.assert_called_once()
        self.assertIs(self.arm.target_provider, self.servo)
        self.assertEqual(2, read.call_count)
        read.return_value = {"success": False}
        self.servo.power._refresh()
        self.send()
        self.assertIsNotNone(self.tick())

    def test_inflight_rl_transition_excludes_servo_without_blocking_stop(self):
        bundle = self.make_bundle()
        entered, finish = threading.Event(), threading.Event()

        def switch(_action, _args):
            entered.set()
            finish.wait(5)
            return {"success": True}

        control = device.ControlModePlugin({}, "", None, Mock())
        control.dispatch = switch
        bundle._tool_map = {"arm_control": self.arm, "control_mode": control}
        self.servo.dispatch("config", ALLOW)
        with ThreadPoolExecutor(max_workers=2) as pool:
            request = pool.submit(bundle.dispatch, "control_mode", {"action": "set_rl"})
            try:
                self.assertTrue(entered.wait(2))
                start = pool.submit(self.servo.dispatch, "start", START).result(timeout=2)
                self.assertIn("RESOURCE_BUSY", start["error"])
                self.assertEqual("idle", pool.submit(self.servo.stop).result(timeout=2)["state"])
            finally:
                finish.set()
            self.assertTrue(request.result(timeout=2)["success"])
        self.start()

    def test_rl_ownership_blocks_takeover_resume_and_tracking(self):
        self.start()
        for active in (False, True):
            if active:
                self.send()
                self.assertIsNotNone(self.tick())
            for mode in ("STAND_WALK", "MULTI_AGENT", "MOTION_TRACK"):
                with self.subTest(active=active, mode=mode):
                    self.power["fsm_state"] = mode
                    self.send()
                    self.assertIsNone(self.tick())
                    self.assertIn(mode, self.servo.fault)
                    self.assertEqual("error", self.servo.dispatch("resume", {})["state"])
                    self.power["fsm_state"] = "STOP"
                    self.assertEqual("running", self.servo.dispatch("resume", {})["state"])
                    self.assertIsNone(self.tick())
                    if active:
                        self.send()
                        self.assertIsNotNone(self.tick())

    def test_failed_subscription_releases_reservation_for_retry(self):
        self.servo.dispatch("config", ALLOW)
        self.node.create_subscription.side_effect = RuntimeError("bad ROS topic")
        with patch.dict(sys.modules, self.ros_modules):
            self.assertIn("bad ROS topic", self.servo.dispatch("start", START)["error"])
        self.assertIsNone(self.arm.target_provider)
        self.node.create_subscription.side_effect = None
        self.start()

    def test_failed_detach_keeps_monitors_until_stop_retry(self):
        self.servo.dispatch("config", ALLOW)
        self.node.create_subscription.side_effect = RuntimeError("bad ROS topic")
        with patch.dict(sys.modules, self.ros_modules), patch.object(
                self.arm, "detach_target_provider", side_effect=RuntimeError("release error")):
            result = self.servo.dispatch("start", START)
        self.assertEqual("error", result["state"])
        self.assertTrue(result["reserved"])
        for reason in ("bad ROS topic", "release error"):
            self.assertIn(reason, result["error"])
        self.assertTrue(self.estop.servo_active)
        self.state.set_servo_active.assert_called_with(True)
        self.assertIsNone(self.tick())
        self.assertFalse(self.servo.stop()["reserved"])
        self.assertFalse(self.estop.servo_active)
        self.state.set_servo_active.assert_called_with(False)
        self.node.create_subscription.side_effect = None
        self.start()

    def test_monitor_cleanup_error_after_successful_detach(self):
        self.servo.dispatch("config", ALLOW)
        self.node.create_subscription.side_effect = RuntimeError("bad ROS topic")
        self.state.set_servo_active.side_effect = [None, RuntimeError("polling error")]
        with patch.dict(sys.modules, self.ros_modules):
            result = self.servo.dispatch("start", START)
        self.assertFalse(result["reserved"])
        self.assertIn("polling error", result["error"])
        self.assertFalse(self.estop.servo_active)

    def test_stop_reports_release_when_poll_thread_does_not_join(self):
        self.start()
        self.send()
        self.tick()
        # Run the real stop path with a reader that outlives the join deadline.
        reader = device.StatePlugin.__new__(device.StatePlugin)
        reader._poll_lifecycle_lock = threading.Lock()
        reader._running = False
        reader._servo_active = True
        reader._poll_stop_event = threading.Event()
        reader._poll_thread = Mock()
        reader._poll_thread.is_alive.return_value = True
        self.state.set_servo_active.side_effect = reader.set_servo_active
        with patch.object(time, "sleep", side_effect=lambda _: self.tick()):
            result = self.servo.stop()
        self.assertEqual("idle", result["state"], result)
        self.assertFalse(result["reserved"])
        self.assertFalse(result["lowcmd_active"])
        self.assertIn("DDS polling thread did not stop", result["cleanup_warning"])
        self.assertIsNone(self.arm.target_provider)
        self.assertFalse(self.estop.servo_active)
        self.assertFalse(reader._servo_active)
        self.assertTrue(reader._poll_stop_event.is_set())
        self.assertEqual(0., self.pub.Write.call_args.args[0].motor_cmd[16].kp)
        self.assertIsNone(self.tick())
        self.assertEqual("idle", self.servo.stop()["state"])
        self.assertEqual(result["writes"], self.pub.Write.call_count)

    def test_cleanup_warnings_preserve_confirmed_release(self):
        self.start()
        self.node.destroy_subscription.return_value = False
        self.state.set_servo_active.side_effect = RuntimeError("polling error")
        result = self.servo.stop()
        self.assertFalse(result["reserved"])
        self.assertEqual("idle", result["state"])
        self.assertNotIn("error", result)
        self.assertIn("subscription", result["cleanup_warning"])
        self.assertIn("polling error", result["cleanup_warning"])
        self.pub.Write.assert_not_called()

    def test_subscription_exception_after_tracking_does_not_hide_release(self):
        self.start()
        self.send()
        self.tick()
        self.node.destroy_subscription.side_effect = RuntimeError("ROS teardown")
        with patch.object(time, "sleep", side_effect=lambda _: self.tick()):
            result = self.servo.stop()
        self.assertEqual("idle", result["state"])
        self.assertFalse(result["reserved"])
        self.assertFalse(result["lowcmd_active"])
        self.assertIn("ROS teardown", result["cleanup_warning"])
        self.assertEqual(0., self.pub.Write.call_args.args[0].motor_cmd[16].kp)

    def test_subscription_warning_does_not_mask_failed_detach(self):
        self.start()
        self.node.destroy_subscription.return_value = False
        with patch.object(self.arm, "detach_target_provider", side_effect=RuntimeError("release error")):
            result = self.servo.stop()
        self.assertEqual("error", result["state"])
        self.assertTrue(result["reserved"])
        self.assertIn("release error", result["error"])
        self.assertIn("subscription", result["cleanup_warning"])
        self.assertTrue(self.estop.servo_active)
        self.assertFalse(self.servo.stop()["reserved"])
        self.node.destroy_subscription.assert_called_once()

    def test_motion_already_running_blocks_start(self):
        loco = device.RlLocoPlugin({}, "", None, Mock())
        _, read = self.bind_rl(loco=loco)
        self.servo.dispatch("config", ALLOW)
        for flag in ("motion_playing", "tracking_playing"):
            read.return_value = {"success": True, flag: True}
            self.assertIn("RESOURCE_BUSY", self.servo.dispatch("start", START)["error"])
        for mode in ("STAND_WALK", "MULTI_AGENT", "MOTION_TRACK"):
            read.return_value = {
                "success": True, "fsm_state": mode, "motion_playing": False, "tracking_playing": False}
            self.assertIn(mode, self.servo.dispatch("start", START)["error"])
        self.assertIsNone(self.arm.target_provider)
        self.pub.Write.assert_not_called()
        read.return_value = {"success": False}
        loco._pending_action_id = "walking"
        self.assertIn("loco.move", self.servo.dispatch("start", START)["error"])
        self.assertIsNone(self.arm.target_provider)
        loco._pending_action_id = None
        for response in ({"success": False, "mode": "STOP"}, {"success": True, "fsm_state": ""},
                         {"success": True, "fsm_state": "UNKNOWN"}):
            read.return_value = response
            self.assertIn("MOTION_TRACK", self.servo.dispatch("start", START)["error"])
            self.assertIsNone(self.arm.target_provider)
        read.return_value = {"success": True, "mode": "STOP"}
        self.start()

    def test_zero_and_resume_between_writer_ticks_cancel_lead(self):
        self.start()
        for _ in range(3):
            self.send(.4, .4)
            self.tick()
        self.send(0., 0.)
        self.send(-.4, -.4)
        out = self.tick()
        for i in self.servo.indices:
            self.assertAlmostEqual(self.motors[i].q - .002, out[i])
        self.servo.dispatch("pause", {})
        old_stamp = int(self.now * 1000)
        self.now += .05
        self.servo.dispatch("resume", {})
        self.send(stamp_ms=old_stamp)
        self.assertIn("predates", self.servo.reason)
        self.assertEqual(self.tick(), [m.q for m in self.motors])

    def test_observation_expiry_and_delayed_tick(self):
        self.start()
        self.assertEqual(build_descriptor()["rate"]["max_obs_age_ms"], 300)
        for age in (301, 300):
            self.send(obs_stamp_ms=int(self.now * 1000) - age)
            self.assertIn("observation", self.servo.reason)
            self.assertIsNone(self.tick())
        self.send(obs_stamp_ms=int(self.now * 1000) - 260, ttl_ms=500)
        self.assertGreater(self.tick()[16], self.motors[16].q)
        self.assertEqual(self.tick(.03), [m.q for m in self.motors])
        self.send(.5, .5, ttl_ms=500)
        out = self.tick(.2)
        for i in self.servo.indices:
            self.assertAlmostEqual(self.motors[i].q + .003, out[i])

    def test_soft_limit_allows_inward_motion_without_step(self):
        self.start()
        pitch, yaw = self.servo.indices
        self.motors[pitch].q = math.radians(48.)
        self.motors[yaw].q = math.radians(-58.)
        self.send()
        self.assertEqual(self.tick(), [m.q for m in self.motors])
        self.send(0., 0.)
        self.send(-.1, .1)
        out = self.tick()
        self.assertAlmostEqual(out[pitch], self.motors[pitch].q - .002)
        self.assertAlmostEqual(out[yaw], self.motors[yaw].q + .002)
        self.motors[yaw].q = math.radians(-61.)
        self.assertIsNone(self.tick())
        self.assertIn("outside", self.servo.fault)

    def test_gross_deviation_inhibits_writes_but_ordinary_lag_does_not(self):
        self.start()
        self.send()
        self.tick()
        pitch = self.servo.indices[0]
        self.motors[pitch].q -= math.radians(3.)
        self.assertIsNotNone(self.tick())
        self.motors[pitch].q -= math.radians(10.)
        self.assertIsNone(self.tick())
        self.assertIn("tracking error", self.servo.fault)

        self.assertTrue(self.servo.dispatch("info", {})["reserved"])
        self.motors[1].q += .01
        self.assertEqual("running", self.servo.dispatch("resume", {})["state"])
        self.assertIsNone(self.tick())
        self.send()
        out = self.tick()
        self.assertEqual(out[1], self.motors[1].q)
        self.assertAlmostEqual(out[pitch], self.motors[pitch].q + .002)

    def test_estop_during_stream_prevents_release_until_power_restored(self):
        self.start()
        self.send()
        self.tick()
        self.power["emergency_stop"] = True
        self.assertIsNone(self.tick())
        with patch.object(time, "sleep", side_effect=lambda _: self.tick()):
            result = self.servo.stop()
            self.assertFalse(result["success"])
            self.assertTrue(result["reserved"])
            self.pub.Write.assert_called_once()
            self.power["emergency_stop"] = False
            self.assertEqual("idle", self.servo.stop()["state"])
            self.assertIsNone(self.tick())


class WorkerTests(unittest.TestCase):
    @patch.object(device, "pnd_adam_msg_dds__LowCmd_", fake_lowcmd, create=True)
    def test_shared_feedback_outlives_concurrent_canvas_sensor_stops(self):
        # Exercise the real polling and 50 Hz writer threads with local I/O.
        publisher = Mock()
        written = threading.Event()
        publisher.Write.side_effect = lambda _: written.set() or True
        arm = prime_arm_plugin(publisher)
        arm._RELEASE_SECONDS = .2
        self.addCleanup(arm.stop)
        reader = Mock()
        motors = [SimpleNamespace(q=0., dq=0., state=0) for _ in range(31)]

        def read(timeout):
            time.sleep(.005)
            return SimpleNamespace(motor_state=motors, tick=time.monotonic_ns())

        reader.Read.side_effect = read
        node = object.__new__(device._StatePublisherNode)
        node._active = False
        node._latest_state = node._progress_at = None
        node._lock = threading.Lock()
        node.set_active = Mock()
        node.destroy_node = Mock()
        with patch.object(device, "_StatePublisherNode", return_value=node):
            state = device.StatePlugin({}, "adam", Mock(), "pro", dds_lowstate_sub=reader)
        state._battery_receiver = Mock()
        self.addCleanup(state.close)
        power = device.EStopPlugin({}, "adam", None, None, status_reader=lambda: {
            "actuator_status": True, "rcu_power_enabled": True})
        power._pub = Mock()
        servo = HeadServoPlugin(arm, Mock(), state, power)
        servo.node = Mock()
        modules = {"rclpy.node": SimpleNamespace(Node=Mock()),
                   "std_msgs.msg": SimpleNamespace(String=SimpleNamespace)}
        servo.dispatch("config", ALLOW)
        with patch.dict(sys.modules, modules):
            self.assertEqual("ready", servo.dispatch("start", START)["state"])
        state.stop()
        power.stop()
        power._tick()
        power._pub.publish.assert_not_called()
        self.assertTrue(state._poll_thread.is_alive())
        now = int(time.time() * 1000)
        servo.receive(servo.session, json.dumps({
            "schema": "motus.control/1", "source": "navi_head", "mode": "twist",
            "seq": 1, "dof": 6, "stamp_ms": now, "obs_stamp_ms": now,
            "ttl_ms": 200, "values": [0., 0., 0., 0., .2, -.2],
        }))
        self.assertTrue(written.wait(1.), servo.dispatch("info", {}))
        # Only the owner may ramp down the writer during canvas teardown.
        with ThreadPoolExecutor(max_workers=2) as pool:
            head_stop = pool.submit(servo.stop)
            arm_stop = pool.submit(arm.dispatch, "stop", {})
            result = head_stop.result(timeout=3)
            self.assertEqual("idle", arm_stop.result(timeout=3)["state"])
        self.assertEqual("idle", result["state"], result)
        self.assertFalse(result["reserved"])
        self.assertEqual(result["writes"], publisher.Write.call_count)
        cmds = [call.args[0].motor_cmd for call in publisher.Write.call_args_list]
        self.assertGreater(cmds[0][16].q, 0.)
        self.assertLess(cmds[0][15].q, 0.)
        self.assertTrue(any(0. < cmd[16].kp < cmds[0][16].kp for cmd in cmds))
        self.assertEqual(0., cmds[-1][16].kp)
        self.assertGreater(cmds[-1][0].kp, 0.)
        self.assertFalse(power.servo_active)
        self.assertIsNone(state._poll_thread)
