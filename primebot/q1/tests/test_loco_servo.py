"""Velocity admission and dry-run card lifecycle without ROS or hardware."""
from concurrent.futures import ThreadPoolExecutor
import json
import math
import sys
import unittest
from pathlib import Path
from threading import Event
from types import SimpleNamespace
from unittest.mock import Mock, patch

Q1 = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(Q1))
sys.path.insert(0, str(Q1.parents[1]))
from loco import LocoCard, RELATIVE_TOOL
from loco_servo import DESCRIPTOR, WATCHDOG_MS, ZERO, LocoServoCard, VelocityStream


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

    def test_expiry_uses_observation_and_rearm(self):
        self.assertEqual(self.stream.submit(command(obs_stamp_ms=19_450))["verdict"], "applied")
        self.now += .06
        self.assertEqual(self.stream.info()["output"], list(ZERO))
        self.assertIn("超时", self.stream.info()["fault"])
        self.assertEqual(self.stream.submit(command(2, 20060))["verdict"], "rejected")

    def test_rejected_frames_do_not_extend_a_lease(self):
        self.stream.submit(command(ttl_ms=100))
        self.now += .06
        self.assertEqual(self.stream.submit(command(2, 20060, obs_stamp_ms=19000))["verdict"], "dropped")
        self.assertEqual(self.stream.submit(command(2, 20150))["verdict"], "rejected")
        self.now += .05
        self.assertEqual(self.stream.info()["output"], list(ZERO))

    def test_zero_can_brake_before_next_rate_slot(self):
        self.stream.submit(command())
        self.assertEqual(self.stream.submit(command(2))["verdict"], "dropped")
        self.assertEqual(self.stream.submit(command(2, values=[0] * 6))["verdict"], "applied")
        self.assertEqual(self.stream.velocity, ZERO)


class CardTest(unittest.TestCase):
    def test_schema_and_live_start_rejected_even_with_legacy_confirmation(self):
        card = LocoServoCard(Mock())
        definition = card.get_tools()[0]
        schema = definition["inputSchema"]
        self.assertEqual(LocoServoCard.PREFIX, "loco_servo")
        self.assertEqual(definition["name"], LocoServoCard.PREFIX)
        self.assertEqual(definition["topic_in"][0]["format"], "control/velocity")
        self.assertEqual(schema["properties"]["dry_run"]["enum"], [True])
        self.assertNotIn("confirm", schema["properties"])
        self.assertEqual(schema["x-resource"], "base")
        self.assertIn("input_topic", schema["x-action-params"]["start"]["params"])
        self.assertEqual(card.dispatch("info", {})["control_interface"], DESCRIPTOR)
        with patch.object(card, "_subscription_node") as subscribe:
            for dry_run in (False, 1, "false"):
                result = card.dispatch("start", {"input_topic": "/test", "dry_run": dry_run, "confirm": True})
                self.assertEqual(result["state"], "error")
            subscribe.assert_not_called()
        self.assertEqual(card.dispatch("info", {})["state"], "idle")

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
        now += WATCHDOG_MS / 1000 - period
        tick()
        self.assertNotEqual(stream.velocity, ZERO)
        now += period + .001
        tick()
        self.assertEqual(stream.velocity, ZERO)
        self.assertIsNone(stream.deadline)
        self.assertIn("超时", stream.fault)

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
            with patch.object(stream, "expire") as expire:
                card._watchdog(stream)
                expire.assert_not_called()
            self.assertEqual(card.dispatch("info", {})["last_command"], {})
            card._receive(next_stream, json.dumps(command()))
            self.assertEqual(card.dispatch("info", {})["holder"], "navi")
        card.stop()
        next_node.destroy_node.assert_called_once()


class HandoffTest(unittest.TestCase):
    def setUp(self):
        self.ros, self.link = Mock(), Mock()
        self.loco = LocoCard(self.link)
        self.servo = LocoServoCard(self.ros, self.loco)
        self.loco.bind_servo(self.servo)
        subscribe_patch = patch.object(self.servo, "_subscription_node", side_effect=lambda *_: Mock())
        self.subscribe = subscribe_patch.start()
        self.addCleanup(subscribe_patch.stop)
        self.addCleanup(self.servo.stop)

    def start_stream(self):
        return self.servo.dispatch("start", {"input_topic": "/test"})

    def test_timed_and_relative_actions_stop_stream_before_ipc(self):
        for tool, action, params in ((LocoCard.PREFIX, "move", {"vx": .2}),
                                     (RELATIVE_TOOL, "move_distance", {"x_m": .4}),
                                     (RELATIVE_TOOL, "rotate", {"angle_deg": 20})):
            with self.subTest(action=action):
                self.link.request.side_effect = None
                self.link.request.return_value = {"state": "completed", "busy": False}
                self.assertEqual(self.start_stream()["state"], "running")
                old_node, old_stream = self.servo.node, self.servo.stream

                def request(kind, payload, timeout):
                    self.assertEqual((kind, payload[0]), ("locomotion", action))
                    old_node.destroy_node.assert_called_once()
                    self.assertIsNone(self.servo.stream)
                    with patch.object(old_stream, "submit") as submit:
                        self.servo._receive(old_stream, json.dumps(command()))
                        submit.assert_not_called()
                    return {"accepted": True, "busy": True, "state": "preparing"}

                self.link.request.side_effect = request
                reply = self.loco.dispatch(action, {"_tool_name": tool, **params})
                self.addCleanup(reply["action_id"].completion[0].close)
                self.assertTrue(reply["accepted"])

    def test_servo_refuses_until_worker_confirms_idle_including_uncertain_admission(self):
        self.link.request.side_effect = [
            {"state": "unknown", "message": "IPC timeout"},
            {"state": "settling", "busy": True},
            {"state": "initializing", "message": "Link reconnecting"},
            {"state": "completed", "busy": False},
        ]
        reply = self.loco.dispatch("move", {"_tool_name": LocoCard.PREFIX, "vx": .2})
        self.assertEqual(reply["state"], "unknown")
        self.assertEqual(self.start_stream()["state"], "busy")
        self.assertEqual(self.start_stream()["state"], "error")
        self.subscribe.assert_not_called()
        self.assertEqual(self.start_stream()["state"], "running")
        self.subscribe.assert_called_once()
        self.link.request.assert_called_with("locomotion", ("info", {"_tool_name": LocoCard.PREFIX}), 2)
        self.link.request.reset_mock()
        self.assertEqual(self.start_stream()["state"], "running")
        self.link.request.assert_not_called()

    def test_motion_ipc_holds_the_shared_handoff_lock(self):
        entered, release = Event(), Event()

        def delayed_request(*_):
            entered.set()
            if not release.wait(3):
                raise RuntimeError("test did not release the IPC")
            return {"state": "busy"}

        self.link.request.side_effect = delayed_request
        with ThreadPoolExecutor(max_workers=1) as executor:
            action = executor.submit(self.loco.dispatch, "move", {"_tool_name": LocoCard.PREFIX, "vx": .2})
            try:
                self.assertTrue(entered.wait(3))
                acquired = self.servo.lock.acquire(blocking=False)
                if acquired:
                    self.servo.lock.release()
                self.assertFalse(acquired)
            finally:
                release.set()
            self.assertEqual(action.result(timeout=3)["state"], "busy")
