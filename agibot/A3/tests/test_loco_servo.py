import json
import math
import unittest
from types import SimpleNamespace
from unittest.mock import Mock

from agibot.A3.loco_servo import LocoServoPlugin, WATCHDOG_MS, ZERO_TWIST
from agibot.A3.simulate_navi import AXES, FORWARD, command_message


class LocoServoReceiveTests(unittest.TestCase):
    def setUp(self):
        self.now = 1000
        self.nodes = Mock()
        self.plugin = LocoServoPlugin(
            self.nodes, acceleration={"forward": 0.5, "angular": 90.0},
            clock=lambda: self.now, wall_clock=lambda: self.now,
        )
        reply = self.plugin.dispatch("start", {"input_topic": "/test/velocity"})
        self.assertEqual(reply["state"], "running")
        self.receive = self.nodes.core.create_subscription.call_args.args[2]
        self.tick = self.nodes.robot.create_timer.call_args.args[1]
        self.addCleanup(self.plugin.stop)

    def command(self, **overrides):
        command = {
            "schema": "motus.control/1", "mode": "twist", "dof": 6,
            "values": [0.04, 0.0, 0.0, 0.0, 0.0, 0.1],
            "source": "test", "seq": 1, "stamp_ms": self.now,
            "obs_stamp_ms": self.now, "ttl_ms": 100,
        }
        command.update(overrides)
        return SimpleNamespace(data=json.dumps(command))

    def info(self):
        return self.plugin.dispatch("info", {})

    def test_valid_command_is_previewed(self):
        self.receive(self.command())
        self.assertEqual(self.info()["preview_velocity"], [0.04, 0, 0, 0, 0, 0.1])
        self.assertEqual(self.info()["last"]["verdict"], "applied")
        self.assertTrue(self.info()["control_interface"]["dry_run"])

    def test_clamps_speed_step_at_start_and_on_abrupt_reversal(self):
        self.receive(self.command(values=[0.2, 0, 0, 0, 0, 0.4]))
        self.assertEqual(self.info()["last"]["verdict"], "clamped")
        forward = self.info()["preview_velocity"]
        self.assertAlmostEqual(forward[0], 0.05)
        self.assertAlmostEqual(forward[5], math.radians(9))

        self.now += 100
        self.receive(self.command(seq=2, values=[-0.2, 0, 0, 0, 0, -0.4]))
        self.assertEqual(self.info()["last"]["verdict"], "clamped")
        self.assertEqual(self.info()["preview_velocity"], list(ZERO_TWIST))

    def test_explicit_zero_stops_preview_without_step_clamp(self):
        self.receive(self.command(values=[0.2, 0, 0, 0, 0, 0.4]))
        self.now += 100
        self.receive(self.command(seq=2, values=[0.2, 0, 0, 0, 0, 0.4]))
        self.assertGreater(self.info()["preview_velocity"][0], 0.05)

        self.now += 100
        self.receive(self.command(seq=3, values=ZERO_TWIST))
        self.assertEqual(self.info()["last"]["verdict"], "applied")
        self.assertEqual(self.info()["preview_velocity"], list(ZERO_TWIST))

    def test_drops_expired_commands(self):
        self.now += 101
        self.receive(self.command(stamp_ms=self.now - 101))
        self.assertEqual(self.info()["preview_velocity"], list(ZERO_TWIST))
        self.assertIn("expired", self.info()["last"]["reason"])

    def test_out_of_range_request_is_rejected_before_step_clamp(self):
        self.receive(self.command(values=[0.5, 0, 0, 0, 0, 0]))
        self.assertEqual(self.info()["last"]["verdict"], "rejected")
        self.assertIn("vx", self.info()["last"]["reason"])
        self.assertEqual(self.info()["preview_velocity"], list(ZERO_TWIST))

    def test_new_subscription_rejects_a_still_fresh_prior_session_command(self):
        prior_command = self.command()
        self.plugin.dispatch("stop", {})
        self.now += 20
        self.plugin.dispatch("start", {"input_topic": "/test/velocity"})
        receive = self.nodes.core.create_subscription.call_args.args[2]

        receive(prior_command)
        self.assertEqual(self.info()["last"]["verdict"], "rejected")
        self.assertIn("predates", self.info()["last"]["reason"])
        self.assertEqual(self.info()["preview_velocity"], list(ZERO_TWIST))

        receive(self.command())
        self.assertEqual(self.info()["last"]["verdict"], "applied")

    def test_motion_backend_fault_is_not_replaced_by_a_successful_verdict(self):
        motion = Mock()
        motion.submit_velocity_stream.side_effect = RuntimeError("motion owner lost")
        plugin = LocoServoPlugin(
            self.nodes, acceleration={"forward": 0.5, "angular": 90.0},
            motion=motion, clock=lambda: self.now, wall_clock=lambda: self.now,
        )
        self.addCleanup(plugin.stop)
        plugin.dispatch("start", {"input_topic": "/test/motion"})
        receive = self.nodes.core.create_subscription.call_args.args[2]

        receive(self.command())
        receive(self.command(seq=2))
        self.nodes.robot.create_timer.call_args.args[1]()
        info = plugin.dispatch("info", {})
        self.assertEqual(info["state"], "error")
        self.assertEqual(info["last"]["reason"], "motion owner lost")
        self.assertEqual(info["preview_velocity"], list(ZERO_TWIST))
        motion.submit_velocity_stream.assert_called_once()
        motion.close_velocity_stream.assert_called_once()

    def test_invalid_json_and_non_object_are_rejected(self):
        for text in ("{broken", "[]"):
            with self.subTest(text=text):
                self.receive(SimpleNamespace(data=text))
                self.assertEqual(self.info()["last"]["verdict"], "rejected")
                self.assertEqual(self.info()["preview_velocity"], list(ZERO_TWIST))

    def test_unsupported_velocity_axis_is_rejected(self):
        self.receive(self.command(values=[0.1, 0.1, 0, 0, 0, 0]))
        self.assertEqual(self.info()["last"]["verdict"], "rejected")
        self.assertEqual(self.info()["preview_velocity"], list(ZERO_TWIST))

    def test_preview_expires_when_a_short_lease_ends(self):
        self.receive(self.command())
        self.now += 100
        self.tick()
        self.assertEqual(self.info()["preview_velocity"], list(ZERO_TWIST))
        self.assertEqual(self.info()["last"]["reason"], "command lease expired")

    def test_future_stamps_cannot_extend_a_local_lease(self):
        for field in ("stamp_ms", "obs_stamp_ms"):
            with self.subTest(field=field):
                self.receive(self.command(**{field: self.now + 1}))
                self.assertEqual(self.info()["last"]["verdict"], "rejected")
                self.assertEqual(self.info()["preview_velocity"], list(ZERO_TWIST))

    def test_preview_read_respects_observation_deadline_before_next_tick(self):
        self.receive(self.command(obs_stamp_ms=self.now - 490))
        self.now += 9
        self.assertGreater(self.info()["preview_velocity"][0], 0)
        self.now += 1
        info = self.info()
        self.assertTrue(info["preview_lease_expired"])
        self.assertEqual(info["preview_velocity"], list(ZERO_TWIST))
        self.assertEqual(info["last"]["verdict"], "applied")
        self.tick()
        self.assertEqual(self.info()["last"]["reason"], "command lease expired")

    def test_watchdog_clears_preview_after_stream_goes_silent(self):
        self.receive(self.command(ttl_ms=WATCHDOG_MS))
        self.now += WATCHDOG_MS - 1
        self.tick()
        self.assertNotEqual(self.info()["preview_velocity"], list(ZERO_TWIST))
        self.now += 1
        self.tick()
        self.assertEqual(self.info()["preview_velocity"], list(ZERO_TWIST))
        self.assertIn("watchdog", self.info()["last"]["reason"])

    def test_stop_detaches_subscription_and_ignores_old_callbacks(self):
        self.plugin.dispatch("stop", {})
        self.nodes.core.destroy_subscription.assert_called_once()
        self.nodes.robot.destroy_timer.assert_called_once()
        self.plugin.dispatch("start", {"input_topics": ["/test/next"]})
        self.receive(self.command())
        self.assertEqual(self.info()["input"], "/test/next")
        self.assertEqual(self.info()["preview_velocity"], list(ZERO_TWIST))

    def test_start_without_a_topic_is_rejected(self):
        self.assertEqual(self.plugin.dispatch("start", {})["state"], "error")


class NaviPayloadTests(unittest.TestCase):
    def test_wire_format_field_values_and_descriptor_interval(self):
        descriptor = {"rate": {"watchdog_ms": 150}, "joint_names": AXES}
        first = command_message(1, FORWARD, 1000, 960, descriptor)
        self.assertEqual(first, {
            "schema": "motus.control/1", "seq": 1, "stamp_ms": 1000,
            "obs_stamp_ms": 960, "ttl_ms": 150, "source": "mcp__actucore__navi",
            "priority": 50, "mode": "twist", "dof": 6,
            "values": [0.1, 0.0, 0.0, 0.0, 0.0, 0.0],
            "control_interface": descriptor,
        })
        self.assertNotIn("control_interface", command_message(2, FORWARD, 1100, 1060))
        echo = command_message(51, FORWARD, 6000, 5960)
        self.assertEqual(echo["ttl_ms"], 200)
        self.assertEqual(echo["control_interface"]["joint_names"], AXES)
