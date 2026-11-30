"""Exercise the production card bundle against Q1 SDK services on isolated domains."""
import json
import math
import os
import queue
import sys
import threading
import time
import unittest
from http.server import BaseHTTPRequestHandler, HTTPServer
from pathlib import Path
from unittest.mock import patch

from aimdk_msgs.msg import Bms, CommonState, McActionStatus, McInputAction, McLocomotionVelocity
from aimdk_msgs.srv import GetMcAction, SetMcAction, SetMcInputSource
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from common.vendor_runtime import DriverBundle, DualDomainROS2
from main import build_plugins
from loco import move_parameters


class LocoTest(unittest.TestCase):
    def setUp(self):
        self.callbacks = queue.Queue()
        callbacks = self.callbacks

        class Core(BaseHTTPRequestHandler):
            def do_POST(self):
                data = json.loads(self.rfile.read(int(self.headers["Content-Length"])))
                callbacks.put((self.path, data))
                self.send_response(200)
                self.end_headers()
                self.wfile.write(b'{"ok":true}')

        core = HTTPServer(("127.0.0.1", 0), Core)
        threading.Thread(target=core.serve_forever, daemon=True).start()
        self.addCleanup(core.server_close)
        self.addCleanup(core.shutdown)
        core_env = patch.dict(os.environ, AGENT_CORE_URL=f"http://127.0.0.1:{core.server_port}")
        core_env.start()
        self.addCleanup(core_env.stop)
        ros = DualDomainROS2(87, 88)
        self.robot = Node("simulated_q1", context=ros.ctx_robot)
        ros.executor_robot.add_node(self.robot)
        self.mode = "BIPED_STAND_DEFAULT"
        self.mode_requests = []
        self.ground_transition = None
        self.sources = []
        self.frames = []
        self.refuse = False
        self.add_started = threading.Event()
        self.allow_add = threading.Event()
        self.allow_add.set()

        def get_mode(req, res):
            res.info.status.value = McActionStatus.RUNNING
            if self.mode == "BIPED_GROUND_POSE" and self.ground_transition is not None:
                if time.monotonic() < self.ground_transition:
                    res.info.status.value = 300
                else:
                    self.mode = "BIPED_WALK_RUN"
            res.info.action_desc = self.mode
            return res

        def set_mode(req, res):
            self.mode_requests.append(req.command.action_desc)
            if req.command.action_desc == "STAND_UP" and self.ground_transition is not None:
                res.response.header.code = -1
                return res
            if req.command.action_desc == "BIPED_GROUND_POSE":
                self.ground_transition = time.monotonic() + 1.8
            self.mode = req.command.action_desc
            res.response.state.value = CommonState.SUCCESS
            return res

        def source(req, res):
            self.sources.append((req.action.value, req.input_source.name, req.input_source.priority, req.input_source.timeout))
            if req.action.value == McInputAction.INPUTACTION_ADD:
                self.add_started.set()
                self.allow_add.wait(1.5)
            res.response.state.value = CommonState.FAILURE if self.refuse else CommonState.SUCCESS
            return res

        for service, callback in ((GetMcAction, get_mode), (SetMcAction, set_mode), (SetMcInputSource, source)):
            self.robot.create_service(service, "/aimdk_5Fmsgs/srv/" + service.__name__, callback)
        self.robot.create_subscription(McLocomotionVelocity, "/aima/mc/locomotion/velocity",
                                       lambda msg: self.frames.append((msg.source, msg.forward_velocity,
                                                                       msg.lateral_velocity, msg.angular_velocity)), 10)
        battery = self.robot.create_publisher(Bms, "/aima/hal/bms/state", qos_profile_sensor_data)
        self.robot.create_timer(0.1, lambda: battery.publish(Bms(remaining_capacity_percentage=73)))
        self.bundle = DriverBundle(build_plugins({"ros": {"robot_domain_id": 87}}, "test_q1", ros))
        ros.start_spin()
        self.bundle.start_all()
        self.addCleanup(ros.shutdown)
        self.addCleanup(self.robot.destroy_node)
        self.addCleanup(self.bundle.stop_all)
        self.wait(lambda: self.bundle.dispatch("battery", {"action": "info"})["data"]["battery"]["state"] == "live")

    def wait(self, condition, timeout=8):
        deadline = time.monotonic() + timeout
        while not condition():
            if time.monotonic() >= deadline:
                self.fail("Timed out waiting for simulator or motion worker")
            time.sleep(0.02)

    def call(self, action, **args):
        return self.bundle.dispatch("loco", {"action": action, **args})

    def finish(self, state):
        self.wait(lambda: not self.call("info")["busy"])
        result = self.call("info")
        self.assertEqual(result["state"], state, result)

    def expect_callback(self, reply, status, state):
        path, data = self.callbacks.get(timeout=8)
        self.assertEqual(path, "/api/acp/complete")
        self.assertEqual((data["action_id"], data["tool"], data["status"]),
                         (reply["action_id"], "loco", status))
        self.assertEqual(data["result"]["state"], state)
        self.assertIsInstance(data["ts"], (int, float))
        return data["result"]

    def test_completion_and_lifecycle(self):
        schema = self.bundle.get_all_tools()[1]["inputSchema"]
        self.assertEqual(set(schema["x-completion"]["actions"]), {"enter_walk", "move"})
        self.assertGreater(schema["x-completion"]["timeout"], 30)
        self.assertEqual(self.call("start"), {"state": "ready"})

        failed = self.call("move", vx=.25)
        self.assertIn("message", self.expect_callback(failed, "error", "failed"))
        ready = self.call("enter_walk")
        self.expect_callback(ready, "completed", "ready")
        moved = self.call("move", vx=.25, duration=.15)
        self.expect_callback(moved, "completed", "completed")
        stopping = self.call("move", vx=.25, duration=5)
        self.wait(lambda: self.call("info")["state"] == "publishing")
        self.assertNotIn("action_id", self.call("move", vx=.25))
        self.assertEqual(self.call("stop"), {"state": "idle"})
        self.expect_callback(stopping, "cancelled", "stopped")
        self.assertNotIn("action_id", self.call("move", vx=.25))
        self.assertEqual(self.sources[-1][0], McInputAction.INPUTACTION_DELETE)
        self.assertEqual(self.call("start"), {"state": "ready"})
        self.assertEqual(len({r["action_id"] for r in (failed, ready, moved, stopping)}), 4)
        self.assertTrue(self.callbacks.empty())

    def test_ground_transition_reaches_walk_without_another_stand_request(self):
        self.mode = "STORE_DEFAULT"
        self.call("enter_walk")
        self.finish("ready")
        self.assertEqual(self.mode_requests, ["BIPED_GROUND_POSE"])
        self.assertEqual(self.frames, [])

    def test_canvas_motion(self):
        battery, loco = self.bundle.get_all_tools()
        self.assertEqual((battery["name"], loco["name"], loco["type"]), ("battery", "loco", "actuator"))
        schema = loco["inputSchema"]
        self.assertNotIn("x-workbench", schema)
        actions = schema["properties"]["action"]
        self.assertEqual([a for a in actions["enum"] if a not in ("start", "stop", "info")],
                         ["move", "enter_walk", "stop_move", "status"])
        self.assertNotIn("oneOf", actions)
        self.assertEqual(schema["x-action-params"]["move"]["params"], ["vx", "vy", "vyaw", "duration"])
        for action in ("enter_walk", "stop_move", "status"):
            self.assertEqual(schema["x-action-params"][action]["params"], [])
        self.assertEqual(self.call("status"), self.call("info"))
        self.assertIsNone(self.call("unknown"))
        yaw = schema["properties"]["vyaw"]
        self.assertIn("°/s", yaw["description"])
        self.assertAlmostEqual(yaw["maximum"], 180 / math.pi)
        self.assertEqual(yaw["minimum"], -yaw["maximum"])
        for value in (math.degrees(.2), -math.degrees(.2), yaw["minimum"], yaw["maximum"]):
            self.assertEqual(move_parameters({"vyaw": value})["vyaw"], value)
        for args in ({"vx": .1}, {"vy": .6}, {"vyaw": float("nan")}, {"vyaw": 11},
                     {"vyaw": -58}, {"vx": .25, "duration": 0}, {}):
            with self.assertRaises(ValueError):
                self.call("move", **args)
        self.call("move", vx=.25)
        self.finish("failed")
        self.assertEqual((self.mode_requests, self.sources, self.frames), ([], [], []))
        self.call("enter_walk")
        self.finish("ready")
        self.assertEqual(self.mode_requests, ["BIPED_WALK_RUN"])
        self.assertEqual((self.sources, self.frames), ([], []))

        self.call("move", vx=-.25, vy=.3, vyaw=-30, duration=.3)
        self.finish("completed")
        zero = ("phanthymotus_q1", 0., 0., 0.)
        self.wait(lambda: self.frames and self.frames[-1] == zero)
        self.assertGreaterEqual(len(self.frames), 3)
        self.assertEqual(set(self.frames[:-1]), {("phanthymotus_q1", -.25, .3, -math.pi / 6)})
        self.assertEqual(self.sources[-2:], [(1001, zero[0], 60, 1000), (1003, zero[0], 0, 0)])

        self.frames.clear()
        self.call("move", vyaw=45, duration=.2)
        self.finish("completed")
        self.wait(lambda: self.frames and self.frames[-1] == zero)
        self.assertEqual(set(self.frames[:-1]), {("phanthymotus_q1", 0., 0., math.pi / 4)})

        self.frames.clear()
        self.call("move", vx=.25, duration=5)
        self.wait(lambda: bool(self.frames))
        self.assertIn("error", self.call("enter_walk"))
        self.assertEqual(self.call("stop_move")["state"], "stopping")
        self.finish("stopped")
        self.wait(lambda: self.frames[-1] == zero)
        self.assertEqual(self.sources[-1][0], 1003)

        self.add_started.clear()
        self.allow_add.clear()
        self.frames.clear()
        self.call("move", vx=.25)
        self.assertTrue(self.add_started.wait(2))
        self.assertEqual(self.call("stop")["state"], "idle")
        self.allow_add.set()
        self.finish("stopped")
        self.wait(lambda: self.frames == [zero])
        self.frames.clear()
        self.call("start")
        self.refuse = True
        self.call("move", vx=.25)
        self.finish("failed")
        self.assertFalse(self.frames)
        self.assertEqual(self.bundle.dispatch("battery", {"action": "info"})["data"]["battery"]["percentage"], 73)


if __name__ == "__main__":
    unittest.main()
