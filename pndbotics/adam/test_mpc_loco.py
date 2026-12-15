"""Offline tests of Adam's traditional control RPCs and Loco lifecycle."""
import threading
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
        self.mode = "Stand"
        self.calls = []
        self.reject_stop = False

    def GetControlState(self, request, context):
        self.calls.append("control")
        return pb.GetControlStateResponse(success=True, domain_id=self.domain)

    def GetRobotState(self, request, context):
        self.calls.append("state")
        return pb.GetRobotStateResponse(success=request.get_state_flag,
                                        fsm_name=self.mode, mode_enable_list=["Walk"])

    def SetMode(self, request, context):
        self.calls.append(request.mode)
        self.mode = request.mode
        return pb.SetModeResponse(success=True)

    def SetSpeed(self, request, context):
        self.calls.append((request.x_speed, request.y_speed, request.yaw_speed,
                           request.continous))
        return pb.SetSpeedResponse(success=not (self.reject_stop and not request.x_speed))


class MpcTests(unittest.TestCase):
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
        self.bundle = AdamDeviceBundle({"plugins": cfg}, "adam", None, client)
        self.done = threading.Event()
        cb = patch("device._notify_action_completion", side_effect=lambda *a: self.done.set())
        self.notify = cb.start()
        self.addCleanup(cb.stop)
        self.addCleanup(self.bundle.stop_all)

    def move(self, duration=0.1):
        return self.bundle.dispatch("loco_mpc", dict(action="move", vx=0.1, duration_s=duration))

    def test_mpc_only(self):
        tools = self.bundle.get_all_tools()
        self.assertNotIn("loco", self.bundle._tool_map)
        self.assertEqual(["loco_mpc"], [t["name"] for t in tools])
        schema = tools[0]["inputSchema"]
        self.assertEqual(["move", "stop"], schema["properties"]["action"]["enum"])
        result = self.move()
        self.assertTrue(result["success"], result)
        self.assertTrue(self.done.wait(2))
        self.assertEqual(["control", "state", "Walk", "control", "state",
                          (0.1, 0, 0, False), (0, 0, 0, False)], self.controller.calls)
        self.assertEqual("loco_mpc", self.notify.call_args.args[3])
        self.assertEqual((result["action_id"], "completed"), self.notify.call_args.args[:2])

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
