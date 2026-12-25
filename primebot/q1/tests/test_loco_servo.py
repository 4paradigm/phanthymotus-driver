"""Velocity admission and dry-run card lifecycle without ROS or hardware."""
import json
import math
import os
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

Q1 = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(Q1))
sys.path.insert(0, str(Q1.parents[1]))
from loco_servo import (DESCRIPTOR, MAX_OBSERVATION_AGE_MS, WATCHDOG_MS, ZERO,
                        LocoServoCard, VelocityStream)
from common.control.sink import Outcome, Verdict
from servo_protocol import MAX_LINEAR_SPEED, validate_frame


def command(seq=1, stamp=20_000, **overrides):
    return {"schema": "motus.control/1", "mode": "twist", "dof": 6,
            "source": "navi", "seq": seq, "priority": 50, "stamp_ms": stamp,
            "obs_stamp_ms": stamp, "ttl_ms": 200, "values": [.20, 0, 0, 0, 0, -.20], **overrides}


class AdmissionTest(unittest.TestCase):
    def setUp(self):
        self.now = 10.
        self.stream = VelocityStream(clock=lambda: self.now, wall_clock=lambda: self.now + 10, dry_run=True)

    def test_limits_and_preserves_controller_owned_deadband(self):
        self.stream.submit(command(values=[.20, 0, 0, 0, 0, 0]))
        self.now += .1
        self.assertEqual(self.stream.submit(command(2, 20100, values=[.30, 0, 0, 0, 0, .15]))["verdict"], "applied")
        vx, vy, wz = self.stream.velocity
        self.assertEqual((vx, vy), (.30, 0.))
        self.assertEqual(wz, .15)
        self.now += .1
        self.assertEqual(self.stream.submit(command(3, 20200, values=[.31, 0, 0, 0, 0, 0]))["verdict"], "rejected")
        self.now += .1
        self.assertEqual(self.stream.submit(command(4, 20_300, values=[0, 0, .1, 0, 0, 0]))["verdict"], "rejected")
        self.now += .1
        self.assertEqual(self.stream.submit(command(5, 20_400, values=[math.nan, 0, 0, 0, 0, 0]))["verdict"], "rejected")

    def test_planar_speed_is_rejected_after_step_clamping_when_still_over_limit(self):
        self.assertEqual(self.stream.submit(command())["verdict"], "applied")
        self.now += .1
        result = self.stream.submit(command(2, 20100, source="high", priority=60,
                                            values=[.30, -.30, 0, 0, 0, 0]))
        self.assertEqual(result["verdict"], "rejected")
        self.assertIn("radial norm", result["reason"])
        self.assertEqual(self.stream.info()["holder"], "navi")
        self.assertAlmostEqual(math.hypot(*self.stream.velocity[:2]), .20)

    def test_planar_speed_is_clamped_before_the_radial_limit(self):
        result = self.stream.submit(command(values=[.30, .30, 0, 0, 0, 0]))
        self.assertEqual(result["verdict"], "clamped")
        self.assertEqual(self.stream.velocity, (.20, .20, 0.))
        self.assertLessEqual(math.hypot(*self.stream.velocity[:2]), MAX_LINEAR_SPEED)

    def test_slew_limits_initial_command_and_reversal_from_simulated_output(self):
        for seq, target, expected_verdict, expected_output in (
            (1, .30, "clamped", .20),
            (2, .30, "applied", .30),
            (3, -.30, "clamped", .10),
            (4, -.30, "clamped", -.10),
        ):
            with self.subTest(seq=seq):
                stamp = round((self.now + 10) * 1000)
                frame = command(seq, stamp, values=[target, 0, 0, 0, 0, target])
                self.assertEqual(self.stream.submit(frame)["verdict"], expected_verdict)
                self.assertAlmostEqual(self.stream.velocity[0], expected_output)
                self.assertEqual(self.stream.velocity[1], 0.)
                self.assertAlmostEqual(self.stream.velocity[2], expected_output)
                self.now += .1

    def test_priority_replay_and_overspeed_cannot_steal_holder(self):
        self.assertEqual(self.stream.submit(command())["verdict"], "applied")
        self.now += .06
        self.assertEqual(self.stream.submit(command(stamp=20060))["verdict"], "dropped")
        self.assertEqual(self.stream.submit(command(stamp=20060, source="other", priority=1))["verdict"], "dropped")
        self.assertEqual(self.stream.submit(command(stamp=20060, source="high", priority=60,
                                                     values=[9, 0, 0, 0, 0, 0]))["verdict"], "rejected")
        self.assertEqual(self.stream.info()["holder"], "navi")
        self.now += .06
        self.assertEqual(self.stream.submit(command(2, 20120, source="high", priority=60,
                                                     values=list(ZERO) * 2))["verdict"], "applied")
        self.assertEqual(self.stream.info()["holder"], "high")
        self.assertEqual(self.stream.velocity, ZERO)

    def test_sink_rejection_does_not_transfer_holder_or_consume_sequence(self):
        self.assertEqual(self.stream.submit(command())["verdict"], "applied")
        self.now += .1
        with patch.object(self.stream.sink, "_check_hard_limits",
                          return_value=Outcome(Verdict.REJECTED, "test hard limit")):
            result = self.stream.submit(command(1, 20_100, source="high", priority=60))
        self.assertEqual(result["verdict"], "rejected")
        self.assertEqual(self.stream.info()["holder"], "navi")
        self.now += .1
        result = self.stream.submit(command(1, 20_200, source="high", priority=60))
        self.assertEqual(result["verdict"], "applied")
        self.assertEqual(self.stream.info()["holder"], "high")

    def test_observation_age_allows_one_navi_detection_interval_but_not_more(self):
        self.assertEqual(
            self.stream.submit(command(obs_stamp_ms=19_600))["verdict"],
            "applied",
        )
        self.assertEqual(
            self.stream.submit(command(2, obs_stamp_ms=19_450))["verdict"],
            "dropped",
        )
        self.assertIn("observation 550.0 ms old, limit 500 ms",
                      self.stream.info()["last_command"]["reason"])

    def test_command_expiry_uses_shared_sink_and_accepts_fresh_command(self):
        self.assertEqual(self.stream.submit(command(obs_stamp_ms=19_750))["verdict"], "applied")
        self.now += .21
        self.stream.tick()
        self.assertEqual(self.stream.velocity, ZERO)
        self.assertTrue(self.stream.info()["holding"])
        self.assertEqual(self.stream.info()["state"], "holding")
        self.assertFalse(self.stream.info()["stood_down"])
        fresh_stamp = round((self.now + 10) * 1000)
        self.assertEqual(self.stream.submit(command(2, fresh_stamp))["verdict"], "applied")
        self.assertEqual(self.stream.velocity, (.20, 0., -.20))

    def test_rejected_frames_do_not_extend_a_lease(self):
        self.stream.submit(command(ttl_ms=100))
        self.now += .06
        self.assertEqual(self.stream.submit(command(2, 20060, obs_stamp_ms=19000))["verdict"], "dropped")
        self.assertEqual(self.stream.submit(command(2, 20150))["verdict"], "rejected")
        self.now += .05
        self.stream.tick()
        self.assertEqual(self.stream.info()["output"], list(ZERO))

    def test_zero_can_brake_immediately(self):
        self.stream.submit(command())
        self.assertEqual(self.stream.submit(command(2))["verdict"], "applied")
        self.assertEqual(self.stream.submit(command(3, values=[0] * 6))["verdict"], "applied")
        self.assertEqual(self.stream.velocity, ZERO)

    def test_stop_returns_idle_when_teardown_steps_fail(self):
        card = LocoServoCard.__new__(LocoServoCard)
        node = Mock()
        node.destroy_node.side_effect = RuntimeError("destroy failed")
        stream = Mock(dry_run=False)
        stream.watchdog.side_effect = RuntimeError("zero failed")
        card.node = node
        card.topic = "/control/velocity"
        card.stream = stream
        card.executor = Mock()
        card.executor.remove_node.side_effect = RuntimeError("remove failed")

        self.assertEqual(card._stop(), {"state": "idle"})
        self.assertIsNone(card.node)
        self.assertIsNone(card.topic)
        self.assertIsNone(card.stream)
        stream.watchdog.assert_called_once_with()
        card.executor.remove_node.assert_called_once_with(node)
        node.destroy_node.assert_called_once_with()

    def test_new_stream_is_live_by_default_and_idle_until_the_first_command(self):
        stream = VelocityStream()
        self.assertFalse(stream.dry_run)
        self.assertEqual(stream.info()["state"], "idle")

    def test_link_rejection_does_not_record_a_submitted_sequence(self):
        output = Mock(return_value=False)
        stream = VelocityStream(clock=lambda: 10., wall_clock=lambda: 20., output=output, dry_run=False)
        stream.submit(command())
        self.assertIsNone(stream.last_submitted_seq)

    def test_watchdog_zero_reuses_last_real_observation_timestamp(self):
        output = Mock(return_value=True)
        stream = VelocityStream(clock=lambda: 10., wall_clock=lambda: 20.,
                                output=output, dry_run=False)
        stream.submit(command(obs_stamp_ms=19_900))
        stream.watchdog()
        first, stop = (call.args[0] for call in output.call_args_list)
        self.assertEqual(first["obs_stamp_ms"], 19_900)
        self.assertEqual(stop["values"], list(ZERO))
        self.assertEqual(stop["obs_stamp_ms"], 19_900)

    def test_initial_watchdog_zero_declares_no_observation(self):
        output = Mock(return_value=True)
        stream = VelocityStream(clock=lambda: 10., wall_clock=lambda: 20.,
                                output=output, dry_run=False)
        stream.watchdog()
        frame = output.call_args.args[0]
        self.assertIsNone(frame["obs_stamp_ms"])


class CardTest(unittest.TestCase):
    def test_schema_and_live_start_require_hardware_enablement(self):
        with patch.dict(os.environ, {"Q1_ENABLE_LIVE_SERVO": "1"}):
            card = LocoServoCard(Mock(), Mock())
        definition = card.get_tools()[0]
        schema = definition["inputSchema"]
        self.assertEqual(LocoServoCard.PREFIX, "loco_servo")
        self.assertEqual(definition["name"], LocoServoCard.PREFIX)
        self.assertEqual(definition["topic_in"][0]["format"], "control/velocity")
        self.assertIn("Q1 base velocity servo", definition["description"])
        self.assertIn("Q1_ENABLE_LIVE_SERVO=0", definition["description"])
        self.assertTrue(card.hardware_enabled)
        self.assertIn("motus.control/1 twist [vx, vy, vz, wx, wy, wz]", definition["topic_in"][0]["desc"])
        self.assertNotIn("dry_run", schema["properties"])
        self.assertNotIn("input_topic", schema["properties"])
        self.assertNotIn("confirm_hardware", schema["properties"])
        self.assertEqual(schema["x-resource"], ["base"])
        self.assertEqual(DESCRIPTOR["groups"],
                         [{"name": "base", "offset": 0, "count": 6, "resource": "base"}])
        self.assertEqual(set(schema["properties"]["action"]["enum"]),
                         {"start", "stop", "pause", "resume", "info"})
        self.assertTrue(schema["x-is-dangerous"])
        self.assertEqual(set(schema["x-action-params"]), {"info"})
        self.assertEqual(schema["x-hooks"]["on_interrupt_motion"], {"action": "pause"})
        self.assertEqual(schema["x-hooks"]["on_interrupt_all"], {"action": "pause"})
        self.assertNotIn("start", schema["x-action-params"])
        self.assertNotIn("stop", schema["x-action-params"])
        status = card.dispatch("info", {})
        self.assertFalse(status["dry_run"])
        self.assertFalse(status["envelope_validated_on_q1"])
        self.assertFalse(status["deadband_validated_on_q1"])
        self.assertEqual(status["control_interface"], DESCRIPTOR)
        card.stream = VelocityStream(dry_run=False)
        card.topic = "/servo"
        card.link.velocity_status.return_value = {
            "last_ack": {"seq": 3, "accepted": False, "reason": "Q1 not ready"},
            "rejected_count": 2,
        }
        status = card.dispatch("info", {})
        self.assertEqual(status["vendor_velocity"], {
            "last_ack": {"seq": 3, "accepted": False, "reason": "Q1 not ready"},
            "rejected_count": 2, "last_submitted_seq": None,
        })
        card.stream = None
        with patch.object(card, "_subscription_node", return_value=Mock()):
            card.hardware_enabled = False
            result = card.dispatch("start", {"input_topic": "/test"})
            self.assertEqual(result["state"], "running")
            self.assertTrue(result["dry_run"])
            card.stop()
            card.hardware_enabled = True
            result = card.dispatch("start", {"input_topic": "/test"})
            self.assertEqual(result["state"], "running")
            self.assertFalse(result["dry_run"])
            card.stop()
        self.assertEqual(card.dispatch("info", {})["state"], "idle")

    def test_requires_core_domain_for_upstream_subscription(self):
        ros = Mock()
        ros.executor_core = None
        ros.ctx_core = None
        card = LocoServoCard(ros, Mock())
        with patch.object(card, "_subscription_node") as subscribe:
            result = card.dispatch("start", {"input_topic": "/test"})
        self.assertEqual(result["state"], "error")
        subscribe.assert_not_called()

    def test_start_failure_destroys_partial_subscription_node(self):
        ros = Mock()
        card = LocoServoCard(ros, Mock())
        node = ros.rclpy.create_node.return_value
        ros.executor_core.add_node.side_effect = RuntimeError("executor unavailable")
        fake_modules = {name: Mock() for name in ("rclpy.clock", "rclpy.qos", "std_msgs.msg")}
        with patch.dict(sys.modules, fake_modules):
            result = card.dispatch("start", {"input_topic": "/test"})
        self.assertEqual(result["state"], "error")
        self.assertIsNone(card.node)
        self.assertIsNone(card.stream)
        node.destroy_node.assert_called_once()

    def test_rejects_camera_topic_before_creating_string_subscription(self):
        ros = Mock()
        card = LocoServoCard(ros, Mock())
        fake_modules = {name: Mock() for name in ("rclpy.clock", "rclpy.qos", "std_msgs.msg")}
        node = ros.rclpy.create_node.return_value
        with patch.dict(sys.modules, fake_modules):
            result = card.dispatch("start", {"input_topic": "/primebot_q1/camera_rgb"})
        self.assertEqual(result["state"], "error")
        self.assertIn("not camera_rgb", result["message"])
        node.create_subscription.assert_not_called()
        node.destroy_node.assert_called_once()

    def test_rejects_camera_derived_topic_before_creating_string_subscription(self):
        ros = Mock()
        card = LocoServoCard(ros, Mock())
        fake_modules = {name: Mock() for name in ("rclpy.clock", "rclpy.qos", "std_msgs.msg")}
        node = ros.rclpy.create_node.return_value
        # VOP publishes String on this path, so a ROS type check alone would
        # not catch the accidental perception-to-servo binding.
        node.get_topic_names_and_types.return_value = [
            ("/primebot_q1/camera_rgb/objects", ["std_msgs/msg/String"]),
        ]
        with patch.dict(sys.modules, fake_modules):
            result = card.dispatch("start", {"input_topic": "/primebot_q1/camera_rgb/objects"})
        self.assertEqual(result["state"], "error")
        self.assertIn("camera-derived topic", result["message"])
        node.create_subscription.assert_not_called()
        node.destroy_node.assert_called_once()

    def test_rejects_existing_non_string_ros_topic(self):
        ros = Mock()
        card = LocoServoCard(ros, Mock())
        fake_modules = {name: Mock() for name in ("rclpy.clock", "rclpy.qos", "std_msgs.msg")}
        node = ros.rclpy.create_node.return_value
        node.get_topic_names_and_types.return_value = [
            ("/control/velocity", ["sensor_msgs/msg/CompressedImage"]),
        ]
        with patch.dict(sys.modules, fake_modules):
            result = card.dispatch("start", {"input_topic": "/control/velocity"})
        self.assertEqual(result["state"], "error")
        self.assertIn("incompatible ROS type", result["message"])
        node.create_subscription.assert_not_called()
        node.destroy_node.assert_called_once()

    def test_watchdog_timer_expires_silent_stream_without_info(self):
        ros = Mock()
        node = ros.rclpy.create_node.return_value
        card = LocoServoCard(ros, Mock())
        now = 10.
        stream = VelocityStream(clock=lambda: now, wall_clock=lambda: now + 10, dry_run=True)
        fake_modules = {name: Mock() for name in ("rclpy.clock", "rclpy.qos", "std_msgs.msg")}
        with patch.dict(sys.modules, fake_modules), patch("loco_servo.VelocityStream", return_value=stream):
            self.assertEqual(card.dispatch("start", {"input_topic": "/test"})["state"], "running")
        self.addCleanup(card.stop)
        node.create_timer.assert_called_once()
        period, tick = node.create_timer.call_args.args
        self.assertGreater(period, 0.)
        self.assertLess(period, WATCHDOG_MS / 1000)
        clock_module = fake_modules["rclpy.clock"]
        clock_module.Clock.assert_called_once_with(clock_type=clock_module.ClockType.STEADY_TIME)
        self.assertIs(node.create_timer.call_args.kwargs["clock"], clock_module.Clock.return_value)

        receive = node.create_subscription.call_args.args[2]
        receive(SimpleNamespace(data=json.dumps(command(ttl_ms=WATCHDOG_MS))))
        self.assertNotEqual(stream.velocity, ZERO)
        now += WATCHDOG_MS / 1000
        tick()
        self.assertEqual(stream.velocity, ZERO)
        status = stream.info()
        self.assertTrue(status["holding"])
        self.assertFalse(status["stood_down"])
        self.assertEqual(status["watchdog_strikes"], 0)
        now += .1
        fresh_stamp = round((now + 10) * 1000)
        receive(SimpleNamespace(data=json.dumps(command(2, fresh_stamp))))
        self.assertNotEqual(stream.velocity, ZERO)
        self.assertFalse(stream.info()["holding"])

    def test_watchdog_resume_emits_one_bounded_log_event(self):
        now = 10.0
        stream = VelocityStream(clock=lambda: now, wall_clock=lambda: now + 10, dry_run=True)
        card = LocoServoCard(Mock(), Mock())
        card.stream = stream

        with patch("builtins.print") as log_event:
            card._receive(stream, json.dumps(command()))
            now += .21
            card._watchdog(stream)
            self.assertTrue(stream.sink.holding)

            now += .1
            fresh_stamp = round((now + 10) * 1000)
            card._receive(stream, json.dumps(command(2, fresh_stamp)))
            self.assertFalse(stream.sink.holding)

            now += .06
            fresh_stamp = round((now + 10) * 1000)
            card._receive(stream, json.dumps(command(3, fresh_stamp)))

        log_event.assert_called_once_with(
            "[loco_servo] velocity stream resumed after watchdog hold", flush=True)

    def test_interrupt_pauses_and_resume_keeps_the_subscription(self):
        ros, node = Mock(), Mock()
        card = LocoServoCard(ros, Mock())
        stream = VelocityStream(clock=lambda: 10., wall_clock=lambda: 20., dry_run=True)
        with patch.object(card, "_subscription_node", return_value=node), \
             patch("loco_servo.VelocityStream", return_value=stream):
            self.assertEqual(card.dispatch("start", {"input_topic": "/test"})["state"], "running")
            card._receive(stream, json.dumps(command()))
            before_pause = stream.velocity
            self.assertEqual(card.dispatch("pause", {}), {"state": "paused", "paused": True, "input_topic": "/test"})
            card._receive(stream, json.dumps(command(2, values=[.30, 0, 0, 0, 0, 0])))
            self.assertEqual(stream.velocity, before_pause)
            self.assertEqual(card.dispatch("info", {})["state"], "paused")
            self.assertEqual(card.dispatch("start", {})["state"], "running")
            card._receive(stream, json.dumps(command(3)))
            self.assertEqual(stream.sink.stats()["active"], True)
            ros.executor_core.remove_node.assert_not_called()
            node.destroy_node.assert_not_called()
        card.stop()

    def test_start_while_paused_with_new_topic_replaces_subscription(self):
        ros, node, next_node = Mock(), Mock(), Mock()
        card = LocoServoCard(ros, Mock())
        card.hardware_enabled = False
        stream = VelocityStream(clock=lambda: 10., wall_clock=lambda: 20., dry_run=True)
        next_stream = VelocityStream(clock=lambda: 10., wall_clock=lambda: 20., dry_run=True)
        with patch("loco_servo.VelocityStream", side_effect=[stream, next_stream]), \
             patch.object(card, "_subscription_node", side_effect=[node, next_node]):
            self.assertEqual(card.dispatch("start", {"input_topic": "/first"})["state"], "running")
            self.assertEqual(card.dispatch("pause", {})["input_topic"], "/first")
            result = card.dispatch("start", {"input_topic": "/second"})
            self.assertEqual(result["state"], "running")
            self.assertEqual(result["input_topic"], "/second")
            self.assertIs(card.stream, next_stream)
            self.assertEqual(card.topic, "/second")
        ros.executor_core.remove_node.assert_called_once_with(node)
        node.destroy_node.assert_called_once()
        card.stop()
        next_node.destroy_node.assert_called_once()

    def test_subscription_lifecycle_and_no_messages_from_previous_start(self):
        ros, node, next_node = Mock(), Mock(), Mock()
        card = LocoServoCard(ros, Mock())
        card.hardware_enabled = False
        stream = VelocityStream(clock=lambda: 10., wall_clock=lambda: 20., dry_run=True)
        next_stream = VelocityStream(clock=lambda: 10., wall_clock=lambda: 20., dry_run=True)
        with patch("loco_servo.VelocityStream", side_effect=[stream, next_stream]), \
             patch.object(card, "_subscription_node", side_effect=[node, next_node]):
            self.assertTrue(card.dispatch("start", {"input_topic": "/test"})["dry_run"])
            for data in ('[0]', '{', '[' * 4097):
                card._receive(stream, data)
            info = card.dispatch("info", {})
            self.assertEqual(info["last_command"], {})
            self.assertEqual(info["dropped_frames"], 3)
            self.assertEqual(info["dropped_frame_reasons"], {
                "message_not_object": 1, "invalid_json": 1, "payload_too_large": 1,
            })
            card._receive(stream, json.dumps(command()))
            self.assertEqual(card.dispatch("info", {})["output"], [.20, 0., -.20])
            self.assertEqual(card.dispatch("stop", {}), {"state": "idle"})
            ros.executor_core.remove_node.assert_called_once_with(node)
            node.destroy_node.assert_called_once()
            self.assertEqual(card.dispatch("start", {"input_topic": "/next"})["state"], "running")
            card._receive(stream, json.dumps(command(2)))
            info = card.dispatch("info", {})
            self.assertEqual(info["dropped_frame_reasons"]["stale_subscription"], 1)
            with patch.object(stream, "tick") as tick:
                card._watchdog(stream)
                tick.assert_not_called()
            self.assertEqual(card.dispatch("info", {})["last_command"], {})
            card._receive(next_stream, json.dumps(command()))
            self.assertEqual(card.dispatch("info", {})["holder"], "navi")
        card.stop()
        next_node.destroy_node.assert_called_once()


class VendorLinkIntegrationTest(unittest.TestCase):
    def test_descriptor_keeps_fast_watchdog_and_allows_navi_observation_jitter(self):
        self.assertEqual(DESCRIPTOR["rate"]["watchdog_ms"], 300)
        self.assertEqual(DESCRIPTOR["rate"]["max_command_ttl_ms"], 300)
        self.assertEqual(MAX_OBSERVATION_AGE_MS, 500)
        self.assertEqual(DESCRIPTOR["rate"]["max_obs_age_ms"], 500)

    def test_live_card_sends_admitted_velocity_and_zero_over_the_vendor_link(self):
        ros, link = Mock(), Mock()
        link.velocity_status.return_value = {
            "last_ack": None, "rejected_count": 0,
            "dropped_count": 0, "dropped_reasons": {},
        }
        card = LocoServoCard(ros, link)
        card.hardware_enabled = True
        fake_modules = {name: Mock() for name in ("rclpy.clock", "rclpy.qos", "std_msgs.msg")}
        now = 20.0
        with patch.dict(sys.modules, fake_modules), patch("loco_servo.time.time", lambda: now):
            card.hardware_enabled = False
            params = {"input_topic": "/test"}
            self.assertEqual(card.dispatch("start", params)["state"], "running")
            self.assertTrue(card.dispatch("info", {})["dry_run"])
            card.stop()
            card.hardware_enabled = True
            self.assertEqual(card.dispatch("start", params)["state"], "running")
            self.assertFalse(card.dispatch("info", {})["dry_run"])
            node = ros.rclpy.create_node.return_value
            node.create_publisher.assert_not_called()
            receive = node.create_subscription.call_args.args[2]
            now += .05
            receive(SimpleNamespace(data=json.dumps(command(stamp=20_000))))
            (frame,) = link.offer_velocity.call_args.args
            self.assertEqual(frame["values"], [.20, 0, -.20])
            self.assertEqual(frame["stamp_ms"], 20_000)
            self.assertIsNone(validate_frame(frame, now_ms=20_050))
            # Freshness is enforced by ControlSink before the vendor boundary;
            # the transport validator only checks serialized shape.
            self.assertIsNone(validate_frame(frame, now_ms=20_200))
            self.assertEqual(card.dispatch("stop", {}), {"state": "idle"})
            (stop_frame,) = link.offer_velocity.call_args.args
            self.assertEqual(stop_frame["values"], list(ZERO))
            self.assertGreater(stop_frame["seq"], frame["seq"])
            self.assertEqual(stop_frame["obs_stamp_ms"], frame["obs_stamp_ms"])
            self.assertIsNone(validate_frame(stop_frame, now_ms=20_050))

    def test_dry_run_never_sends_a_command_or_brake_to_vendor_link(self):
        output = Mock()
        stream = VelocityStream(clock=lambda: 10., wall_clock=lambda: 20., output=output, dry_run=True)
        self.assertEqual(stream.submit(command())["verdict"], "applied")
        stream.watchdog()
        output.assert_not_called()

    def test_vendor_protocol_checks_transport_shape_only(self):
        frame = {"seq": 7, "stamp_ms": 10_000, "obs_stamp_ms": 9_900,
                 "ttl_ms": 200, "values": [.2, 0., -.2]}
        self.assertIsNone(validate_frame(frame, now_ms=9_949))
        self.assertIsNone(validate_frame({**frame, "obs_stamp_ms": 1}, now_ms=10_000))
        self.assertIsNone(validate_frame({**frame, "values": [.31, -.31, 0.]}, now_ms=10_000))
        self.assertIsNone(validate_frame({**frame, "ttl_ms": WATCHDOG_MS + 1}, now_ms=10_000))
        self.assertIsNone(validate_frame({**frame, "obs_stamp_ms": None,
                                          "values": [0., 0., 0.]}, now_ms=10_000))
        for malformed in ({**frame, "seq": True}, {**frame, "values": [True, 0., 0.]},
                          {**frame, "values": [10**4000, 0., 0.]},
                          {**frame, "ttl_ms": 0}):
            self.assertIsNotNone(validate_frame(malformed))
