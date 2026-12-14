"""Velocity admission and dry-run card lifecycle without ROS or hardware."""
import json
import math
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

Q1 = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(Q1))
sys.path.insert(0, str(Q1.parents[1]))
from loco_servo import DESCRIPTOR, WATCHDOG_MS, ZERO, LocoServoCard, VelocityStream
from common.control.bridge import sign_frame, validate_frame
from primebot.q1.servo_protocol import shape_velocity


def command(seq=1, stamp=20_000, **overrides):
    return {"schema": "motus.control/1", "mode": "twist", "dof": 6,
            "source": "navi", "seq": seq, "priority": 50, "stamp_ms": stamp,
            "obs_stamp_ms": stamp, "ttl_ms": 200, "values": [.20, 0, 0, 0, 0, -.20], **overrides}


class AdmissionTest(unittest.TestCase):
    def setUp(self):
        self.now = 10.
        self.stream = VelocityStream(clock=lambda: self.now, wall_clock=lambda: self.now + 10)

    def test_limits_and_sdk_deadband(self):
        self.stream.submit(command(values=[.20, -.20, 0, 0, 0, 0]))
        self.now += .1
        self.assertEqual(self.stream.submit(command(2, 20100, values=[.30, -.30, 0, 0, 0, .15]))["verdict"], "applied")
        vx, vy, wz = self.stream.velocity
        self.assertAlmostEqual(math.hypot(vx, vy), .30)
        self.assertLess(vy, 0)
        self.assertEqual(wz, 0)
        self.now += .1
        for values in ([.31, 0, 0, 0, 0, 0], [0, 0, .1, 0, 0, 0], [math.nan, 0, 0, 0, 0, 0]):
            self.assertEqual(self.stream.submit(command(3, 20200, values=values))["verdict"], "rejected")

    def test_slew_limits_initial_command_and_reversal_from_simulated_output(self):
        for seq, target, expected_verdict, expected_output in (
            (1, .30, "clamped", .20),
            (2, .30, "applied", .30),
            (3, -.30, "clamped", 0.),
            (4, -.30, "clamped", -.20),
        ):
            with self.subTest(seq=seq):
                stamp = round((self.now + 10) * 1000)
                frame = command(seq, stamp, values=[target, 0, 0, 0, 0, target])
                self.assertEqual(self.stream.submit(frame)["verdict"], expected_verdict)
                self.assertEqual(self.stream.velocity, (expected_output, 0., expected_output))
                self.now += .1

    def test_priority_replay_and_overspeed_cannot_steal_holder(self):
        self.assertEqual(self.stream.submit(command())["verdict"], "applied")
        self.now += .06
        self.assertEqual(self.stream.submit(command(stamp=20060))["verdict"], "dropped")
        self.assertEqual(self.stream.submit(command(stamp=20060, source="other", priority=1))["verdict"], "dropped")
        self.assertEqual(self.stream.submit(command(stamp=20060, source="high", priority=60,
                                                     values=[9, 0, 0, 0, 0, 0]))["verdict"], "rejected")
        self.assertEqual(self.stream.info()["holder"], "navi")
        self.assertEqual(self.stream.submit(command(stamp=20060, source="high", priority=60,
                                                     values=list(ZERO) * 2))["verdict"], "applied")
        self.assertEqual(self.stream.info()["holder"], "high")
        self.assertEqual(self.stream.velocity, ZERO)

    def test_command_expiry_uses_shared_sink_and_accepts_fresh_command(self):
        self.assertEqual(self.stream.submit(command(obs_stamp_ms=19_450))["verdict"], "applied")
        self.now += .21
        self.stream.tick()
        self.assertEqual(self.stream.velocity, ZERO)
        self.assertTrue(self.stream.info()["holding"])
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

    def test_zero_can_brake_before_next_rate_slot(self):
        self.stream.submit(command())
        self.assertEqual(self.stream.submit(command(2))["verdict"], "dropped")
        self.assertEqual(self.stream.submit(command(2, values=[0] * 6))["verdict"], "applied")
        self.assertEqual(self.stream.velocity, ZERO)


class CardTest(unittest.TestCase):
    def test_schema_and_live_start_require_hardware_enablement(self):
        card = LocoServoCard(Mock())
        definition = card.get_tools()[0]
        schema = definition["inputSchema"]
        self.assertEqual(LocoServoCard.PREFIX, "loco_servo")
        self.assertEqual(definition["name"], LocoServoCard.PREFIX)
        self.assertEqual(definition["topic_in"][0]["format"], "control/velocity")
        self.assertEqual(schema["properties"]["dry_run"]["default"], True)
        self.assertIn("confirm_hardware", schema["properties"])
        self.assertEqual(schema["x-resource"], ["base"])
        self.assertIn("input_topic", schema["x-action-params"]["start"]["params"])
        self.assertEqual(card.dispatch("info", {})["control_interface"], {**DESCRIPTOR, "dry_run": True})
        with patch.object(card, "_subscription_node") as subscribe:
            card.hardware_enabled = False
            result = card.dispatch("start", {"input_topic": "/test", "dry_run": False,
                                              "confirm_hardware": True})
            self.assertEqual(result["state"], "error")
            for dry_run in (1, "false"):
                result = card.dispatch("start", {"input_topic": "/test", "dry_run": dry_run,
                                                  "confirm_hardware": True})
                self.assertEqual(result["state"], "error")
            subscribe.assert_not_called()
        self.assertEqual(card.dispatch("info", {})["state"], "idle")

    def test_start_uses_robot_executor_when_core_domain_is_disabled(self):
        ros = Mock()
        ros.executor_core = None
        ros.ctx_core = None
        card = LocoServoCard(ros)
        node = Mock()
        with patch.object(card, "_subscription_node", return_value=node):
            self.assertEqual(card.dispatch("start", {"input_topic": "/test"})["state"], "running")
        self.assertIs(card.executor, ros.executor_robot)
        self.assertIs(card.context, ros.ctx_robot)
        card.stop()
        ros.executor_robot.remove_node.assert_called_once_with(node)

    def test_start_failure_destroys_partial_subscription_node(self):
        ros = Mock()
        card = LocoServoCard(ros)
        node = Mock()
        with patch.object(card, "_subscription_node", side_effect=RuntimeError("executor unavailable")):
            result = card.dispatch("start", {"input_topic": "/test"})
        self.assertEqual(result["state"], "error")
        self.assertIsNone(card.node)
        self.assertIsNone(card.stream)

    def test_watchdog_timer_expires_silent_stream_without_info(self):
        ros = Mock()
        node = ros.rclpy.create_node.return_value
        card = LocoServoCard(ros)
        now = 10.
        stream = VelocityStream(clock=lambda: now, wall_clock=lambda: now + 10)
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

    def test_subscription_lifecycle_and_no_messages_from_previous_start(self):
        ros, node, next_node = Mock(), Mock(), Mock()
        card = LocoServoCard(ros)
        stream = VelocityStream(clock=lambda: 10., wall_clock=lambda: 20.)
        next_stream = VelocityStream(clock=lambda: 10., wall_clock=lambda: 20.)
        with patch("loco_servo.VelocityStream", side_effect=[stream, next_stream]), \
             patch.object(card, "_subscription_node", side_effect=[node, next_node]):
            self.assertTrue(card.dispatch("start", {"input_topic": "/test"})["dry_run"])
            for data in ('[0]', '{', '[' * 4097):
                card._receive(stream, data)
            self.assertEqual(card.dispatch("info", {})["last_command"], {})
            card._receive(stream, json.dumps(command()))
            self.assertEqual(card.dispatch("info", {})["output"], [.20, 0., -.20])
            self.assertEqual(card.dispatch("stop", {}), {"state": "idle"})
            ros.executor_core.remove_node.assert_called_once_with(node)
            node.destroy_node.assert_called_once()
            self.assertEqual(card.dispatch("start", {"input_topic": "/next"})["state"], "running")
            card._receive(stream, json.dumps(command(2)))
            with patch.object(stream, "tick") as tick:
                card._watchdog(stream)
                tick.assert_not_called()
            self.assertEqual(card.dispatch("info", {})["last_command"], {})
            card._receive(next_stream, json.dumps(command()))
            self.assertEqual(card.dispatch("info", {})["holder"], "navi")
        card.stop()
        next_node.destroy_node.assert_called_once()


class BridgeProtocolTest(unittest.TestCase):
    TOKEN = "q1-test-bridge-token-that-is-at-least-32-bytes"

    def frame(self, **overrides):
        return {"schema": "phanthy.q1.velocity/1", "source": "primebot-q1-loco-servo",
                "seq": 7, "stamp_ms": 10_000, "obs_stamp_ms": 9_900,
                "ttl_ms": 500, "values": [0.2, 0.0, -0.2], **overrides}

    def test_signed_fresh_frame_is_accepted(self):
        signed = sign_frame(self.frame(), self.TOKEN)
        self.assertIsNone(validate_frame(signed, self.TOKEN, now_ms=10_100))

    def test_tampered_frame_and_wrong_secret_are_rejected(self):
        signed = sign_frame(self.frame(), self.TOKEN)
        signed["values"][0] = 0.25
        self.assertIn("signature mismatch", validate_frame(signed, self.TOKEN, now_ms=10_100))
        self.assertIn("signature mismatch", validate_frame(sign_frame(self.frame(), self.TOKEN),
                                                             "different-token-with-at-least-32-chars",
                                                             now_ms=10_100))

    def test_expired_future_and_over_limit_frames_are_rejected(self):
        self.assertIn("expired", validate_frame(sign_frame(self.frame(), self.TOKEN),
                                                  self.TOKEN, now_ms=10_501))
        future = sign_frame(self.frame(stamp_ms=11_000, obs_stamp_ms=11_000), self.TOKEN)
        self.assertIn("future", validate_frame(future, self.TOKEN, now_ms=10_000))
        overspeed = sign_frame(self.frame(values=[0.31, 0.0, 0.0]), self.TOKEN)
        self.assertIn("envelope", validate_frame(overspeed, self.TOKEN, now_ms=10_100))
        oversized = sign_frame(self.frame(values=[10**4000, 0.0, 0.0]), self.TOKEN)
        self.assertIn("values are invalid", validate_frame(oversized, self.TOKEN, now_ms=10_100))

    def test_live_card_signs_the_frame_before_publishing(self):
        card = LocoServoCard(Mock())
        card.bridge_token = self.TOKEN
        card.publisher = Mock()
        class String:
            def __init__(self):
                self.data = ""
        with patch.dict(sys.modules, {"std_msgs.msg": SimpleNamespace(String=String)}):
            card._publish_velocity(self.frame())
        encoded = card.publisher.publish.call_args.args[0].data
        signed = json.loads(encoded)
        self.assertIsNone(validate_frame(signed, self.TOKEN, now_ms=10_000))


class ServoShapingTest(unittest.TestCase):
    def test_ramp_and_direction_reversal_respect_gait_floor_and_step(self):
        self.assertEqual(shape_velocity(ZERO, (0.3, 0.0, 0.3)), (0.2, 0.0, 0.2))
        self.assertEqual(shape_velocity((0.3, 0.0, 0.3), (-0.3, 0.0, -0.3)),
                         (0.2, 0.0, 0.2))
        self.assertEqual(shape_velocity((0.2, 0.0, 0.2), (-0.3, 0.0, -0.3)), ZERO)
        self.assertEqual(shape_velocity(ZERO, (-0.3, 0.0, -0.3)), (-0.2, 0.0, -0.2))

    def test_explicit_zero_is_an_immediate_stop(self):
        self.assertEqual(shape_velocity((0.3, 0.0, -0.3), ZERO), ZERO)
