"""Offline tests of Adam's traditional control RPCs and Loco lifecycle."""
import math
import threading
import time
import unittest
from concurrent.futures import ThreadPoolExecutor
from unittest.mock import patch

import grpc
from grpc_client import MpcGrpcClient
import adam_control_pb2 as pb
import adam_control_pb2_grpc as rpc
from device import AdamDeviceBundle


class Controller(rpc.RobotControlServicer):
    def __init__(self):
        self.domain = 0
        self.reported_domain = None
        self.mode = "Stand"
        self.allowed = ["Walk"]
        self.calls = []
        self.reject_stop = False
        self.speed_times = []
        self.velocity = (0.0, 0.0, 0.0)
        self.ignore_first_zero = False
        self.reply_delay = 0.0

    def GetControlState(self, request, context):
        self.calls.append("control")
        return pb.GetControlStateResponse(success=True, domain_id=self.domain)

    def GetRobotState(self, request, context):
        self.calls.append("state")
        return pb.GetRobotStateResponse(success=request.get_state_flag,
                                        fsm_name=self.mode, mode_enable_list=self.allowed,
                                        x_vel=self.velocity[0], y_vel=self.velocity[1],
                                        yaw_vel=self.velocity[2],
                                        current_control_mode=(self.domain if self.reported_domain is None
                                                              else self.reported_domain))

    def SetMode(self, request, context):
        self.calls.append(request.mode)
        self.mode = request.mode
        self.allowed = ["Stand"] if request.mode == "Walk" else ["Walk"]
        return pb.SetModeResponse(success=True)

    def SetSpeed(self, request, context):
        self.speed_times.append(time.monotonic())
        if not (self.ignore_first_zero and len(self.speed_times) == 2):
            self.velocity = (request.x_speed, request.y_speed, request.yaw_speed)
        self.calls.append((request.x_speed, request.y_speed, request.yaw_speed,
                           request.continous))
        if request.x_speed and self.reply_delay:
            time.sleep(self.reply_delay)
        return pb.SetSpeedResponse(success=not (self.reject_stop and not request.x_speed))


class MpcFixture(unittest.TestCase):
    opt_in = False

    def setUp(self):
        self.controller = Controller()
        pool = ThreadPoolExecutor(max_workers=2)
        self.addCleanup(pool.shutdown)
        server = grpc.server(pool)
        rpc.add_RobotControlServicer_to_server(self.controller, server)
        port = server.add_insecure_port("127.0.0.1:0")
        server.start()
        self.addCleanup(lambda: server.stop(0).wait())
        client = MpcGrpcClient("127.0.0.1", port)
        client.connect()
        self.addCleanup(client.close)
        cfg = {k: {"enabled": False} for k in ("estop", "arm", "hand", "hand_state", "model")}
        cfg["motion"] = {"enabled": True}
        cfg["loco_mpc"] = {"enabled": True, "allow_domain_1_walk": self.opt_in}
        self.bundle = AdamDeviceBundle({"plugins": cfg}, "adam", None, client)
        self.done = threading.Event()
        cb = patch("device._notify_action_completion", side_effect=lambda *a: self.done.set())
        self.notify = cb.start()
        self.addCleanup(cb.stop)
        self.addCleanup(self.bundle.stop_all)

    def move(self, duration=0.1):
        return self.bundle.dispatch("loco_mpc", dict(action="move", vx=0.1, duration_s=duration))


class MpcTests(MpcFixture):
    def test_mpc_only(self):
        tools = self.bundle.get_all_tools()
        self.assertNotIn("loco", self.bundle._tool_map)
        self.assertEqual(["loco_mpc"], [t["name"] for t in tools])
        schema = tools[0]["inputSchema"]
        self.assertEqual(["move", "stop", "preview_move"], schema["properties"]["action"]["enum"])
        result = self.move()
        self.assertTrue(result["success"], result)
        self.assertTrue(self.done.wait(2))
        self.assertEqual(["control", "state", "Walk", "control", "state",
                          (0.1, 0, 0, False), (0, 0, 0, False), "control", "state",
                          "Stand", "control", "state"], self.controller.calls)
        self.assertEqual("Stand", self.notify.call_args.args[2]["fsm_state"])
        self.assertEqual("loco_mpc", self.notify.call_args.args[3])
        self.assertEqual((result["action_id"], "completed"), self.notify.call_args.args[:2])

    def test_degrees_per_second_and_legacy_radians(self):
        schema = self.bundle.get_all_tools()[0]["inputSchema"]
        self.assertNotIn("vyaw", schema["properties"])
        self.assertEqual(57.29, schema["properties"]["vyaw_deg_s"]["maximum"])
        self.assertEqual(["vx", "vy", "vyaw_deg_s", "duration_s"],
                         schema["x-action-params"]["move"]["params"])
        for key, value, expected in [("vyaw_deg_s", 30, math.pi / 6),
                                     ("vyaw_deg_s", -57.29, math.radians(-57.29)),
                                     ("vyaw", -0.5, -0.5)]:
            with self.subTest(key=key, value=value):
                self.done.clear()
                result = self.bundle.dispatch("loco_mpc", {"action": "move", "duration_s": 0.1,
                                                           "vx": 0.2, "vy": -0.1, key: value})
                self.assertTrue(result["success"], result)
                self.assertTrue(self.done.wait(2))
                speeds = [c for c in self.controller.calls if isinstance(c, tuple)]
                self.assertEqual((0.2, -0.1), speeds[-2][:2])
                self.assertAlmostEqual(expected, speeds[-2][2])
                self.assertEqual((0, 0, 0, False), speeds[-1])

    def test_ambiguous_or_invalid_yaw_rejected_before_rpc(self):
        for args in [{"vyaw_deg_s": 1, "vyaw": 0.1}, {"vyaw": 1.1}] + [
                {"vyaw_deg_s": v} for v in (True, None, "5", float("nan"), 57.30, -58)]:
            result = self.bundle.dispatch("loco_mpc", {"action": "move", "duration_s": 1, **args})
            self.assertEqual("INVALID_ARGUMENT", result["code"])
        self.assertEqual([], self.controller.calls)

    def test_two_second_deadline_independent_of_stand_confirmation(self):
        self.controller.mode = "Walk"
        self.controller.allowed = ["Stand"]
        plugin = self.bundle._tool_map["loco_mpc"]
        def slow_stand():
            time.sleep(0.4)
            self.controller.mode = "Stand"
            return {"success": True}
        with patch.object(plugin._grpc, "enter_stand", side_effect=slow_stand):
            self.assertTrue(self.move(2)["success"])
            self.assertTrue(self.done.wait(4))
        start, zero = self.controller.speed_times
        self.assertAlmostEqual(zero - start, 2, delta=0.15)
        timing = self.notify.call_args.args[2]["timing"]
        self.assertGreaterEqual(timing["finish_ms"] - timing["zero_sent_ms"], 390)
        self.assertEqual("completed", self.notify.call_args.args[1])

    def test_residual_speed_after_ack_reissues_only_zero(self):
        self.controller.ignore_first_zero = True
        self.assertTrue(self.move()["success"])
        self.assertTrue(self.done.wait(2))
        speeds = [c for c in self.controller.calls if isinstance(c, tuple)]
        self.assertEqual([(0.1, 0, 0, False), (0, 0, 0, False), (0, 0, 0, False)], speeds)
        timing = self.notify.call_args.args[2]["timing"]
        self.assertEqual((0.1, 0, 0), timing["first_velocity"])
        self.assertLessEqual(timing["zero_retry_ms"], timing["first_low_speed_ms"])
        self.assertEqual("completed", self.notify.call_args.args[1])

    def test_stand_with_residual_yaw_does_not_complete(self):
        plugin = self.bundle._tool_map["loco_mpc"]
        self.controller.mode = "Stand"
        self.controller.velocity = (0, 0, 0.2)
        plugin._pending_action_id = "test"
        with patch("device.time.monotonic", side_effect=[0, 0, 1, 6]), patch("device.time.sleep"):
            result = plugin._return_to_stand("test", 0, {})
        plugin._pending_action_id = None
        self.assertEqual("VELOCITY_TIMEOUT", result["code"])
        self.assertEqual(["control", "state"], self.controller.calls)

    def test_no_speed_retry_when_domain_changes(self):
        self.controller.ignore_first_zero = True
        self.assertTrue(self.move(0.3)["success"])
        self.controller.domain = 1
        self.assertTrue(self.done.wait(2))
        self.assertEqual(2, len(self.controller.speed_times))
        self.assertEqual("failed", self.notify.call_args.args[1])

    def test_slow_speed_reply_does_not_extend_short_move(self):
        self.controller.mode = "Walk"
        # Delay only the server response, after the nonzero command arrived.
        self.controller.reply_delay = 0.6
        result = self.move(0.1)
        self.assertFalse(result["success"])
        self.assertTrue(result["stop_result"]["success"])
        start, zero = self.controller.speed_times
        self.assertLess(zero - start, 0.45)
        self.notify.assert_not_called()

    def test_stand_rejected(self):
        plugin = self.bundle._tool_map["loco_mpc"]
        with patch.object(plugin._grpc, "enter_stand", return_value={"success": False}):
            self.assertTrue(self.move()["success"])
            self.assertTrue(self.done.wait(2))
        self.assertEqual("failed", self.notify.call_args.args[1])
        self.assertEqual("STAND_REJECTED", self.notify.call_args.args[2]["code"])

    def test_stand_requires_readback(self):
        plugin = self.bundle._tool_map["loco_mpc"]
        self.controller.mode = "Walk"
        self.controller.allowed = ["Stand"]
        with patch.object(plugin._grpc, "enter_stand", return_value={"success": True}) as stand:
            self.assertTrue(self.move()["success"])
            self.assertTrue(self.done.wait(8))
        stand.assert_called_once()
        self.assertEqual("failed", self.notify.call_args.args[1])
        self.assertEqual("STAND_TIMEOUT", self.notify.call_args.args[2]["code"])

    def test_domain_changed_before_stand(self):
        self.assertTrue(self.move(0.3)["success"])
        self.controller.domain = 1
        self.assertTrue(self.done.wait(2))
        self.assertNotIn("Stand", self.controller.calls)
        self.assertEqual("failed", self.notify.call_args.args[1])

    def test_already_standing(self):
        self.assertTrue(self.move(0.3)["success"])
        self.controller.mode = "Stand"
        self.assertTrue(self.done.wait(2))
        self.assertNotIn("Stand", self.controller.calls)
        self.assertEqual("completed", self.notify.call_args.args[1])

    def test_stop_preempts_stand_wait(self):
        plugin = self.bundle._tool_map["loco_mpc"]
        self.controller.mode = "Walk"
        with patch("device.time.sleep", side_effect=lambda _: plugin.dispatch("stop", {})):
            self.assertTrue(self.move()["success"])
            self.assertTrue(self.done.wait(2))
        self.assertNotIn("Stand", self.controller.calls)
        self.notify.assert_called_once()
        self.assertEqual("cancelled", self.notify.call_args.args[1])

    def test_preview_only_reads_state(self):
        self.controller.domain = 1
        for mode, allowed, step in [
            ("Stop", ["Zero"], "WALK_NOT_ALLOWED"),
            ("Zero", ["Stand", "Stop"], "WALK_NOT_ALLOWED"),
            ("Stand", [], "WALK_NOT_ALLOWED"),
            ("Stand", ["Walk"], "SetMode(Walk)"),
            ("Walk", [], "SetSpeed"),
        ]:
            with self.subTest(mode=mode, allowed=allowed):
                self.controller.calls.clear()
                self.controller.mode = mode
                self.controller.allowed = allowed
                result = self.bundle.dispatch("loco_mpc", {"action": "preview_move"})
                self.assertEqual(["state"], self.controller.calls)
                self.assertFalse(result["motion_sent"])
                self.assertEqual(step, result["next_step_without_domain_check"])
                self.assertEqual("MPC_REQUIRED", self.move()["code"])
                self.assertEqual(["state", "control"], self.controller.calls)
                self.notify.assert_not_called()

    def test_invalid_before_rpc(self):
        for value in (None, True, float("nan"), 0, 5.1):
            self.assertFalse(self.move(value)["success"])
        self.assertFalse(self.bundle.dispatch("loco_mpc", {"action": "set_height"})["success"])
        self.assertEqual([], self.controller.calls)

    def test_unknown_or_rl_domain(self):
        for domain in (-1, 1):
            self.controller.domain = domain
            self.assertEqual("MPC_REQUIRED", self.move()["code"])
        self.assertEqual(["control", "control"], self.controller.calls)

    def test_stop_state(self):
        self.controller.mode = "Stop"
        self.assertEqual("WALK_NOT_ALLOWED", self.move()["code"])
        self.assertEqual(["control", "state"], self.controller.calls)

    def test_stop_failure(self):
        self.controller.reject_stop = True
        self.assertTrue(self.move()["success"])
        self.assertTrue(self.done.wait(2))
        self.assertEqual("failed", self.notify.call_args.args[1])

    def test_explicit_stop(self):
        self.controller.mode = "Walk"
        self.assertTrue(self.move(3)["success"])
        self.assertEqual("BUSY", self.move()["code"])
        result = self.bundle.dispatch("loco_mpc", {"action": "stop"})
        self.assertTrue(result["success"])
        self.assertEqual("idle", result["state"])
        self.assertEqual("cancelled", self.notify.call_args.args[1])
        self.assertEqual((0, 0, 0, False), self.controller.calls[-1])

    def test_rejected_stop_does_not_report_idle(self):
        self.controller.reject_stop = True
        result = self.bundle.dispatch("loco_mpc", {"action": "stop"})
        self.assertFalse(result["success"])
        self.assertNotIn("state", result)

    def test_stop_during_transition(self):
        plugin = self.bundle._tool_map["loco_mpc"]
        with patch("device.time.sleep", side_effect=lambda _: plugin.dispatch("stop", {})):
            self.assertEqual("CANCELLED", self.move()["code"])
        self.assertEqual(["control", "state", "Walk", (0, 0, 0, False),
                          "control", "state"], self.controller.calls)

    def test_shutdown_invalidates_old_timer(self):
        result = self.move(3)
        self.bundle.stop_all()
        self.assertEqual((0, 0, 0, False), self.controller.calls[-1])
        self.assertEqual("cancelled", self.notify.call_args.args[1])
        count = len(self.controller.calls)
        self.bundle._tool_map["loco_mpc"]._finish(result["action_id"])
        self.assertEqual(count, len(self.controller.calls))
        self.notify.assert_called_once()


class DomainWalkTests(MpcFixture):
    opt_in = True

    def test_domain_one_walk_only(self):
        self.controller.domain = 1
        self.controller.mode = "Walk"
        self.assertTrue(self.move()["success"])
        self.assertTrue(self.done.wait(2))
        self.assertEqual(["control", "state", (0.1, 0, 0, False),
                          (0, 0, 0, False)], self.controller.calls)

    def test_no_mode_switch_in_domain_one(self):
        self.controller.domain = 1
        for mode in ("Stop", "Zero", "Stand", "Run"):
            self.controller.calls.clear()
            self.controller.mode = mode
            self.assertEqual("WALK_NOT_ALLOWED", self.move()["code"])
            self.assertEqual(["control", "state"], self.controller.calls)

    def test_unknown_or_inconsistent_domain(self):
        self.controller.mode = "Walk"
        for domain, reported, expected in [(-1, 1, "MPC_REQUIRED"), (2, 2, "MPC_REQUIRED"),
                                           (1, 0, "DOMAIN_MISMATCH"), (0, 1, "DOMAIN_MISMATCH")]:
            self.controller.calls.clear()
            self.controller.domain, self.controller.reported_domain = domain, reported
            self.assertEqual(expected, self.move()["code"])
            self.assertTrue(set(self.controller.calls) <= {"control", "state"})

    def test_changed_domain_aborts_transition(self):
        with patch("device.time.sleep", side_effect=lambda _: setattr(self.controller, "domain", 1)):
            self.assertEqual("DOMAIN_CHANGED", self.move()["code"])
        self.assertEqual(["control", "state", "Walk", "control", "state"], self.controller.calls)
