"""Standing-only card, actual NUC loop with synthetic sensors and ROS publishing."""
import json
import math
import unittest
from unittest.mock import Mock, patch

import device
import test_standing_follow as loop
import test_standing_receiver as receiver
from standing_arm import StandingArm
from standing_live import arm, nuc
from standing_live.transport import BODY, JOINTS


class CardTests(unittest.TestCase):
    def setUp(self):
        self.card = StandingArm(Mock())
        with patch("standing_arm.threading.Thread"):
            self.card.dispatch("start", {"instance_id": "one"})

    def ready(self):
        self.card.remote = dict(phase="ready", grant="fresh", writes=0)

    def test_only_arm_in_standing_bundle(self):
        plugins = {k: {"enabled": False} for k in ("model", "mic", "estop", "camera", "state")}
        plugins.update(arm={"backend": "standing_mpc"}, head_servo={"enabled": True, "backend": "standing_mpc"})
        pub = Mock()
        bundle = device.AdamDeviceBundle(dict(variant="pro", plugins=plugins), "demo", None,
                                         grpc_client=Mock(), dds_lowcmd_pub=pub, ros2_enabled=False)
        self.assertIsNone(bundle._arm)
        self.assertEqual(set(bundle._tool_map), {"arm_control"})
        card = bundle._tool_map["arm_control"]
        self.assertIsInstance(card, StandingArm)
        with patch("standing_arm.Client") as tls:
            bundle.start_all()
            bundle.stop_all()
            tls.assert_not_called()
        pub.Write.assert_not_called()
        schema = card.get_tool()["inputSchema"]
        self.assertIn("get_state", schema["properties"]["action"]["enum"])
        self.assertIn("bend_deg", schema["x-action-params"]["set_elbow"]["params"])
        self.assertEqual(schema["x-resource"], ["adam_upper_body"])

    def test_no_queue_early_or_invalid_then_one_command(self):
        send = self.card.dispatch
        self.assertFalse(send("set_elbow", {"bend_deg": -8})["success"])
        self.assertEqual(self.card._snapshot()["op"], "wait")
        self.ready()
        for args in ({"bend_deg": 20}, {"bend_deg": math.nan}, {"bend_deg": -1, "duration_s": False},
                     {"bend_deg": -2, "instance_id": "two"}):
            self.assertFalse(send("set_elbow", args)["success"])
        self.assertEqual(self.card._snapshot()["op"], "wait")
        self.assertTrue(send("set_elbow", {"bend_deg": -8})["accepted"])
        pkt = self.card._snapshot()
        self.assertEqual(pkt["op"], "follow")
        self.assertEqual(pkt["grant"], "fresh")
        self.assertEqual(pkt["arm"]["targets"], {"right_elbow": -8})
        self.assertNotIn("grant", send("info", {}))
        self.assertEqual(send("info", {})["writes"], 0)
        send("pause", {})
        self.assertEqual(self.card._snapshot()["arm"]["action"], "hold")
        self.assertFalse(send("reset", {})["success"])
        send("resume", {})
        self.assertEqual(self.card._snapshot()["arm"]["action"], "hold")
        send("reset", {})
        self.assertEqual(self.card._snapshot()["arm"]["action"], "reset")
        send("end_control", {})
        self.assertFalse(send("reset", {})["success"])
        self.assertEqual(self.card._snapshot()["op"], "finish")

    def test_groups_and_absolute_limits(self):
        self.ready()
        for side in ("left", "right"):
            for group, fields in self.card._GROUP_JOINTS.items():
                args = {field: -3 for field, _ in fields}
                self.assertTrue(self.card.dispatch(group, dict(args, side=side))["accepted"])
                self.assertEqual(set(self.card._snapshot()["arm"]["targets"]),
                                 {side+"_"+k for _, k in fields})
        self.assertFalse(self.card.dispatch("set_shoulder", {"side": "right", "roll_deg": 45})["success"])
        self.assertFalse(self.card.dispatch("set_joints", {"joints": {"neckYaw": 3}})["success"])
        self.assertTrue(self.card.dispatch("set_joints", {"joints": {"left_elbow": -4, "right_elbow": -5}})["accepted"])

    def test_session_failure_no_old_goal(self):
        self.ready()
        self.card.dispatch("set_elbow", {"bend_deg": -6})
        client = Mock()
        client.exchange.side_effect = ConnectionError("closed")
        self.card._pump(client)
        self.assertEqual(self.card.dispatch("info", {})["phase"], "disconnected")
        self.assertFalse(self.card.dispatch("reset", {})["success"])
        self.card.worker.is_alive.return_value = False
        self.assertFalse(self.card.stop()["success"])
        with patch("standing_arm.threading.Thread"):
            self.card.dispatch("start", {})
        self.assertEqual(self.card._snapshot()["op"], "wait")
        self.assertEqual(self.card.request, 0)


class MotionTests(unittest.TestCase):
    def test_all_axes_and_rate_retarget_reset(self):
        self.assertEqual(JOINTS, tuple(device.ADAM_PRO_JOINTS))
        self.assertEqual(set(arm.NAMES), set(JOINTS[17:]))
        self.assertAlmostEqual(math.degrees(arm.MAX_SPEED), 0.2 * 50)
        self.assertEqual(arm.PEAK, device.ArmControlPlugin._EASE_PEAK_RATE)
        pose = arm.arm_angles([0.]*31, JOINTS)
        motion = arm.ArmMotion(pose)
        for n, goal in enumerate((-65, -15, -42, None), 1):
            msg = dict(id=n, action="move", targets={"left_elbow": goal}, duration_s=.1)
            if goal is None:
                msg["action"] = "reset"
            for i in range(90 if n < 4 else 500):
                motion.accept(msg, motion.reference)
                before = motion.reference
                motion.step(before, i*.01, .085 if i == 10 else .01)
                self.assertLessEqual(abs(before["left_elbow"]-motion.reference["left_elbow"]),
                                     .1+1e-9)
        self.assertAlmostEqual(motion.reference["left_elbow"], 0)
        with self.assertRaises(ValueError):
            motion.accept(dict(id=6, action="move", targets={"left_elbow": 13}), pose)

    def test_error_against_reference_not_final_or_single_outlier(self):
        m = arm.ArmMotion({"left_elbow": 0.})
        m.accept(dict(id=1, action="move", targets={"left_elbow": -80}), m.reference)
        for t in range(190):
            m.step({"left_elbow": m.reference["left_elbow"] + (14 if t == 19 else 4)}, .01*t, .01)
        self.assertLess(m.reference["left_elbow"], -1)
        m.step({"left_elbow": m.reference["left_elbow"] + 13}, 2., .01)
        with self.assertRaisesRegex(ValueError, "left_elbow tracking error"):
            m.step({"left_elbow": m.reference["left_elbow"] + 13}, 2.16, .01)

    def test_terminal_response_is_directional_and_resets_on_retarget(self):
        q = {"left_elbow": -10., "right_elbow": -5.}
        motion = arm.ArmMotion(q)
        motion.accept(dict(id=1, action="move", targets={"left_elbow": -15.}), q)
        for value, result in [(-9., "unconfirmed"), (-10.04, "unconfirmed"), (-10.05, "moved")]:
            obs = dict(q, left_elbow=value, right_elbow=-30.)
            self.assertEqual(motion.report(obs, q)["response"], {"left_elbow": result})
        motion.accept(dict(id=2, action="move", targets={"right_elbow": -8.}), q)
        self.assertEqual(motion.report(q, q)["response"], {"right_elbow": "unconfirmed"})
        motion.accept(dict(id=3, action="hold"), q)
        self.assertEqual(motion.report(q, q)["response"], {})

    def test_actual_discovery_ready(self):
        f = receiver.ReceiverTests()
        f.setUp()
        self.addCleanup(f.doCleanups)
        f.peers = [receiver.endpoint()]
        f.io.graph = lambda: {"writers": [], "subscribers": []}
        nuc.ready_session(f.box, f, f.io, f.session, "arm")
        self.assertEqual(len(f.box.status["actual_deg"]), 14)
        self.assertEqual(f.box.status["writes"], 0)

    def fixture(self):
        f = loop.LoopTests()
        f.setUp()
        self.addCleanup(f.doCleanups)
        f.inbox.status = dict(grant="one")
        f.msg.update(grant="one", arm=dict(id=1, action="move", targets={"right_elbow": -6}, duration_s=.5))
        return f

    def test_real_nuc_loop_holds_18_and_reports_residual(self):
        f = self.fixture()
        def current():
            if len(f.published) >= 135:
                f.msg.update(op="finish")
            return f.msg
        f.inbox.current = current
        with self.assertRaises(nuc.Stopped):
            nuc.track(f.inbox, f, f.ros, f.session, f.gate, "arm")
        self.assertEqual(f.published[0], nuc.aligned(f.q))
        elbow = "dof_pos/elbow_Right"
        for pkt in f.published:
            self.assertEqual(set(pkt), set(BODY))
            for k in BODY:
                if k != elbow:
                    self.assertAlmostEqual(pkt[k], f.published[0][k])
        self.assertAlmostEqual(math.degrees(f.published[-1][elbow]), -6)
        result = f.inbox.status
        self.assertTrue(result["segment_complete"])
        self.assertEqual(result["actual_deg"]["right_elbow"], 0)
        self.assertEqual(result["goal_error_deg"]["right_elbow"], -6)
        self.assertEqual(result["response"], {"right_elbow": "unconfirmed"})
        self.assertLess(len(json.dumps(result)), 7900)

    def test_rejects_wrong_grant_and_power_loss(self):
        f = self.fixture()
        f.msg.update(grant="old")
        with self.assertRaisesRegex(ValueError, "grant"):
            nuc.track(f.inbox, f, f.ros, f.session, f.gate, "arm")
        self.assertFalse(f.published)
        f.inbox.status = dict(grant="one")
        f.msg.update(grant="one")
        read = f.read
        def failure():
            s, c, pac = read()
            pac["emergency_stop"] = len(f.published) >= 10
            return s, c, pac
        f.read = failure
        with self.assertRaisesRegex(ValueError, "PAC"):
            nuc.track(f.inbox, f, f.ros, f.session, f.gate, "arm")
        self.assertEqual(len(f.published), 10)
