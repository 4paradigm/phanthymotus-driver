"""Continuous velocity admission, card lifecycle and SDK worker without hardware."""
import importlib.util
import json
import math
import sys
import time
import unittest
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import Mock, patch

Q1 = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(Q1))
sys.path.insert(0, str(Q1.parents[1]))
from loco_servo import DESCRIPTOR, ZERO, LocoServoCard, VelocityStream
from vendor_link import LinkSession


def command(seq=1, stamp=20_000, **overrides):
    return {"schema": "motus.control/1", "mode": "twist", "dof": 6,
            "source": "navi", "seq": seq, "priority": 50, "stamp_ms": stamp,
            "obs_stamp_ms": stamp, "ttl_ms": 200, "values": [.25, 0, 0, 0, 0, -.25], **overrides}


class AdmissionTest(unittest.TestCase):
    def setUp(self):
        self.now = 10.
        self.stream = VelocityStream("session", True, clock=lambda: self.now,
                                     wall_clock=lambda: self.now + 10)

    def test_limits_and_sdk_deadband(self):
        self.assertEqual(self.stream.submit(command(values=[.30, -.30, 0, 0, 0, .15]))["verdict"], "applied")
        vx, vy, wz = self.stream.velocity
        self.assertAlmostEqual(math.hypot(vx, vy), .30)
        self.assertLess(vy, 0)
        self.assertEqual(wz, 0)
        self.now += .1
        for values in ([.31, 0, 0, 0, 0, 0], [0, 0, .1, 0, 0, 0], [math.nan, 0, 0, 0, 0, 0]):
            self.assertEqual(self.stream.submit(command(2, 20100, values=values))["verdict"], "rejected")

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
    def test_subscription_schema_and_lifecycle(self):
        link, ros, node = Mock(), Mock(), Mock()
        link.request.side_effect = lambda kind, args, timeout: {"state": {
            "arm": "ready", "stop": "idle", "info": "running", "command": "running"}[args[0]]}
        card = LocoServoCard(link, ros)
        tool = card.get_tools()[0]
        self.assertEqual(tool["topic_in"][0]["format"], "control/velocity")
        self.assertEqual(tool["inputSchema"]["x-resource"], "base")
        self.assertIn("input_topic", tool["inputSchema"]["x-action-params"]["start"]["params"])
        self.assertEqual(card.dispatch("info", {})["control_interface"], DESCRIPTOR)
        self.assertEqual(card.dispatch("start", {"input_topic": "/test", "dry_run": False})["state"], "error")
        link.request.assert_not_called()
        with patch.object(card, "_subscription_node", return_value=node):
            self.assertTrue(card.dispatch("start", {"input_topic": "/test"})["dry_run"])
        token = card.token
        link.request.reset_mock()
        for data in ('[0]', '{', '[' * 4097):
            card._receive(token, data)
        card._receive("previous", json.dumps(command()))
        link.request.assert_not_called()
        card._receive(token, json.dumps(command()))
        self.assertEqual(link.request.call_args.args[:2], ("servo", ("command", token, command())))
        self.assertEqual(card.dispatch("stop", {}), {"state": "idle"})
        node.destroy_node.assert_called_once()
        card._receive(token, json.dumps(command()))
        self.assertEqual(link.request.call_args.args[:2], ("servo", ("stop", token, None)))

    def test_vendor_link_rejects_expired_ipc_and_passes_preset_ownership(self):
        motion, transport, send = Mock(), Mock(), Mock()
        session = LinkSession(transport, send, motion)
        payload = ("command", "session", command())
        session.handle("servo", "old", payload, time.monotonic() - 1)
        motion.servo_handle.assert_not_called()
        self.assertEqual(send.call_args.args[0][2]["state"], "error")
        session.tracker = object()
        session.handle("servo", "new", payload, time.monotonic() + 1)
        motion.servo_handle.assert_called_once_with(*payload, preset_busy=True)


class WorkerTest(unittest.TestCase):
    def setUp(self):
        spec = importlib.util.spec_from_file_location("mocked_q1_motion", Q1 / "motion.py")
        self.module = importlib.util.module_from_spec(spec)
        aimdk = NS(McInputAction=NS(INPUTACTION_ADD=1, INPUTACTION_DELETE=2),
                   CommonState=Mock(), McActionStatus=NS(RUNNING=100), McFormState=NS(BIPEDAL=1),
                   McLocomotionVelocity=Mock())
        with patch.dict(sys.modules, {"rclpy": Mock(), "rclpy.executors": Mock(),
                                     "aimdk_msgs.msg": aimdk, "aimdk_msgs.srv": Mock()}):
            spec.loader.exec_module(self.module)
        self.controller = self.module.MotionController()
        self.now = 10.
        self.frames = []
        self.sources = []
        self.source = self.module.SOURCE
        self.controller.prepare_walking = lambda *, check: check()
        self.controller.input_source = lambda action, **_: self.sources.append(action)
        self.controller.servo_feedback = lambda: (self.now + .001, self.source)
        self.controller.publish = self.frames.append
        self.controller.cancel.wait = self.advance_after_publish
        self.controller.publisher.get_subscription_count.return_value = 1
        self.controller.cleanup_source = False
        self.stream = VelocityStream("session", False, clock=lambda: self.now, wall_clock=lambda: self.now + 10)
        self.stream.submit(command())
        self.controller.servo = self.stream
        self.controller.active_tool = "loco_servo"
        self.controller.state = {"state": "preparing", "busy": True}

    def advance_after_publish(self, _):
        self.now += .21

    def test_timeout_stops_and_deletes_source(self):
        with patch.object(self.module.time, "monotonic", side_effect=lambda: self.now):
            self.controller.run_servo(self.stream)
        self.assertEqual(self.frames, [(0.25, 0., -.25), ZERO])
        self.assertEqual(self.sources, [1, 2])
        self.assertIn("超时", self.stream.fault)
        self.assertFalse(self.controller.state["busy"])

    def test_never_drives_before_ownership_and_stops_on_takeover(self):
        self.source = "rc"
        feedback = [(10.001, "rc"), (10.021, self.module.SOURCE), (10.041, "rc")]
        self.controller.servo_feedback = lambda: feedback.pop(0)
        self.controller.cancel.wait = lambda _: setattr(self, "now", self.now + .02)
        with patch.object(self.module.time, "monotonic", side_effect=lambda: self.now):
            self.controller.run_servo(self.stream)
        self.assertEqual(self.frames, [ZERO, (.25, 0., -.25), ZERO])
        self.assertEqual(self.sources, [1, 2])
        self.assertIn("接管", self.stream.fault)

    def test_dry_run_and_busy_preset_do_not_start_worker(self):
        self.controller.servo = None
        self.controller.state = {"state": "idle", "busy": False}
        with patch.object(self.module.time, "monotonic", side_effect=lambda: self.now), \
             patch.object(self.module.time, "time", side_effect=lambda: self.now + 10), \
             patch.object(self.module, "Thread") as worker:
            handle = self.controller.servo_handle
            self.assertEqual(handle("arm", "live", False, preset_busy=True)["state"], "busy")
            self.assertEqual(handle("arm", "dry", True, preset_busy=True)["state"], "ready")
            msg = command(stamp=int(time.time() * 1000))
            self.assertEqual(handle("command", "dry", msg, preset_busy=True)["verdict"], "applied")
            self.assertEqual(handle("stop", "dry", None, preset_busy=True)["state"], "idle")
            worker.assert_not_called()

    def test_live_stream_excludes_other_motion_and_cannot_resume_with_old_token(self):
        self.controller.servo = None
        self.controller.state = {"state": "idle", "busy": False}
        with patch.object(self.module.time, "monotonic", side_effect=lambda: self.now), \
             patch.object(self.module.time, "time", side_effect=lambda: self.now + 10), \
             patch.object(self.module, "Thread") as worker:
            handle = self.controller.servo_handle
            self.assertEqual(handle("arm", "live", False, preset_busy=False)["state"], "ready")
            self.assertEqual(handle("command", "live", command(), preset_busy=False)["verdict"], "applied")
            worker.return_value.start.assert_called_once()
            other = self.controller.handle("move", {"_tool_name": "loco"})
            self.assertTrue(other["busy"])
            self.assertIn("error", other)
            self.assertEqual(handle("stop", "live", None, preset_busy=False)["state"], "idle")
            self.assertTrue(self.controller.cancel.is_set())
            self.assertEqual(handle("command", "live", command(2), preset_busy=False)["state"], "inactive")
            self.assertEqual(handle("arm", "next", False, preset_busy=False)["state"], "busy")
