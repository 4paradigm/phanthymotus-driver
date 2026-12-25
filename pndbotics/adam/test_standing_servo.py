"""Standing card, transport lease and live output contract. No hardware required."""
import json
import math
import time
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

from standing_live.link import Inbox, WATCHDOG_NS, ZERO
from standing_live.motion import Neck, SPAN, SPEED
from standing_live.nuc import classify
from standing_live.transport import BODY, LocalRos, aligned
from standing_mpc import standing_profile
from standing_servo import StandingHeadServo


class StandingCardTests(unittest.TestCase):
    def setUp(self):
        power, feedback = Mock(), Mock()
        power.startup_error = power.config_warning = ""
        power.poll_rate_hz = 2
        power.stale_after_ms = 5000
        power.cached_status.return_value = {"emergency_stop": False}
        feedback.servo_feedback.return_value = None, None
        self.card = StandingHeadServo(Mock(), feedback, power, Mock())
        self.args = dict(input_topic="/navi/head_cmd", instance_id="canvas1")
        self.card._subscribe = Mock()
        self.card.node = Mock()
        with patch("standing_servo.threading.Thread"):
            reply = self.card.dispatch("start", self.args)
        self.assertEqual(reply["state"], "ready", reply)
        self.addCleanup(self.card.stop)

    def test_start_requires_no_checkbox_and_does_not_issue_follow(self):
        tool = self.card.get_tool()
        self.assertEqual(set(tool["configSchema"]["properties"]), {"backend"})
        self.assertNotIn("follow", tool["inputSchema"]["x-action-params"])
        self.assertIn("follow", tool["inputSchema"]["properties"]["action"]["enum"])
        self.assertEqual(self.card.dispatch("config", self.args)["state"], "configured")
        self.assertEqual(self.card.dispatch("follow", self.args)["state"], "error")
        self.assertEqual(self.card._packet(self.card.session)["op"], "wait")
        self.assertFalse(self.card.dispatch("tracking_status", {})["lowcmd_active"])

    def test_one_follow_and_fresh_input_only(self):
        c = self.card
        c.remote = dict(phase="ready", grant="one-session")
        self.assertNotIn("grant", c.dispatch("tracking_status", {})["standing"])
        self.assertEqual(c.dispatch("follow", {"instance_id": "other"})["state"], "error")
        c.dispatch("follow", self.args)
        self.assertEqual(c._packet(c.session)["grant"], "one-session")
        self.assertEqual(c.dispatch("follow", self.args)["state"], "error")
        now = int(time.time()*1000)
        frame = json.dumps(dict(schema="motus.control/1", source="navi_head", seq=1,
                                mode="twist", dof=6, stamp_ms=now, obs_stamp_ms=now,
                                ttl_ms=200, values=[0.]*5+[.1]))
        c.receive(c.session, frame)
        self.assertEqual(c._packet(c.session)["rate"], ZERO)
        c.remote = dict(phase="tracking")
        c.receive(c.session, frame)
        packet = c._packet(c.session)
        self.assertGreater(packet["rate"][1], 0)
        self.assertGreater(packet["until_ns"], time.monotonic_ns())
        for action in ("pause", "resume", "end_follow"):
            c.dispatch(action, self.args)
            self.assertEqual(c._packet(c.session)["rate"], ZERO)
        self.assertEqual(c._packet(c.session)["op"], "finish")
        self.assertEqual(c.dispatch("resume", self.args)["state"], "error")

    def test_process_profile_cannot_switch_on_config(self):
        self.assertEqual(self.card.dispatch("config", dict(self.args, backend="developer_lowcmd"))["state"], "error")
        self.assertFalse(standing_profile({}))
        cfg = dict(variant="pro", plugins=dict(head_servo=dict(backend="standing_mpc")))
        self.assertTrue(standing_profile(cfg))
        with self.assertRaises(ValueError):
            standing_profile(dict(cfg, variant="lite"))


class StandingOutputTests(unittest.TestCase):
    def test_sppro_publish_uses_19_measured_positions_in_name_order(self):
        io = LocalRos.__new__(LocalRos)
        io.pub = Mock()
        io.pub.get_subscription_count.return_value = 1
        io.node, io.receiver = Mock(), Mock()
        io.message = lambda: SimpleNamespace(header=SimpleNamespace())
        positions = [i/100 for i in range(31)]
        ref = aligned(positions)
        ref["dof_pos/neckYaw"] += .01
        io.send(ref)
        io.pub.publish.assert_called_once()
        packet = io.pub.publish.call_args.args[0]
        self.assertEqual(packet.name, list(BODY))
        positions[15] += .01
        self.assertEqual(packet.position, positions[12:])
        io.pub.get_subscription_count.return_value = 0
        with self.assertRaises(ValueError):
            io.send(ref)
        self.assertEqual(io.pub.publish.call_count, 1)

    def test_yaw_only_positive_sweep_and_return(self):
        start = (.01, -.1)
        neck = Neck(start)
        for sign in (1, -1):
            for _ in range(200):
                old = neck.target
                pitch, yaw = neck.step(old, (.5, sign*.5), .01)
                self.assertEqual(pitch, start[0])
                self.assertLessEqual(abs(yaw-old[1]), SPEED*.01+1e-12)
            self.assertAlmostEqual(yaw, start[1] + (SPAN if sign == 1 else 0.))
            self.assertEqual(neck.step(start, ZERO, .01), (pitch, yaw))
        with self.assertRaises(ValueError):
            neck.step((0., math.radians(30)), ZERO, .01)

    def test_heartbeat_and_termination(self):
        box = Inbox()
        msg = dict(sent=1, until=1+WATCHDOG_NS, op="wait", rate=ZERO)
        box.accept(msg, 1)
        with self.assertRaises(ValueError):
            box.accept(msg, 2)
        with patch("time.monotonic_ns", return_value=1+WATCHDOG_NS):
            with self.assertRaises(ConnectionError):
                box.current()
        self.assertEqual(classify("receiver_lost", "post handle"), "vendor_exit")
        self.assertEqual(classify("control_fault", "end"), "control_fault")
