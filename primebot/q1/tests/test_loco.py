"""Exercise the production card bundle against Q1 SDK services on isolated domains."""
import itertools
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

from aimdk_msgs.msg import Bms, CommonState, McActionStatus, McCommonState, McFormState, McInputAction, McLocomotionVelocity
from aimdk_msgs.srv import GetMcAction, SetMcAction, SetMcInputSource, SetMcMotion, SetMcPresetMotion
from nav_msgs.msg import Odometry
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from common.vendor_runtime import DriverBundle, DualDomainROS2, make_handler
from main import build_plugins
from loco import move_parameters, timed_publish_duration


class TimingTest(unittest.TestCase):
    def test_single_axis_calibration(self):
        for vx, vy, yaw, duration, expected in (
                (.2, 0, 0, 2, 1.565), (.2, 0, 0, 2.45, 2), (.2, 0, 0, 5, 4.468),
                (-.2, 0, 0, 2, 2.573), (-.2, 0, 0, 4, 4 + 2 / 15), (-.2, 0, 0, 5, 5),
                (0, 0, 45, 1, 1.24), (0, 0, -45, 3, 3.9), (0, 0, -45, 4, 5),
                (0, 0, 45, .5, .62), (0, 0, -45, .5, .65),
                (0, 0, 45, 4.01, 4.9724), (0, 0, -45, 4.01, 5),
                (0, 0, 40, 2, 2), (-.21, 0, 0, 2, 2),
                (.2, 0, 45, 2, 2), (0, .2, 45, 2, 2), (-.2, .2, 0, 2, 2)):
            with self.subTest(vx=vx, vy=vy, yaw=yaw, duration=duration):
                self.assertAlmostEqual(timed_publish_duration(vx, vy, yaw, duration), expected)

    def test_short_straight_moves(self):
        for vx, at_one, at_two in ((.2, .5983333333, 1.565), (-.2, 1.7928333333, 2.573)):
            with self.subTest(vx=vx):
                self.assertEqual(timed_publish_duration(vx, 0, 0, .1), .1)
                self.assertAlmostEqual(timed_publish_duration(vx, 0, 0, .55), (.1 + at_one) / 2)
                self.assertAlmostEqual(timed_publish_duration(vx, 0, 0, 1), at_one)
                self.assertAlmostEqual(timed_publish_duration(vx, 0, 0, 1.5), (at_one + at_two) / 2)

    def test_timing_is_continuous_and_nondecreasing(self):
        for vx, yaw in ((.2, 0), (-.2, 0), (0, 45), (0, -45)):
            for t in (1, 2, 2.45, 4):
                with self.subTest(vx=vx, yaw=yaw, duration=t):
                    before, at, after = (timed_publish_duration(vx, 0, yaw, t + dt)
                                         for dt in (-1e-6, 0, 1e-6))
                    self.assertLessEqual(before, at)
                    self.assertLessEqual(at, after)
                    self.assertAlmostEqual(before, after, places=5)

    def test_deployment_overrides(self):
        with patch.dict(os.environ, Q1_REVERSE_TIMES_S="2.5,4,5", Q1_LEFT_TURN_SCALE="1.1"):
            self.assertEqual(timed_publish_duration(-.2, 0, 0, 3), 3.25)
            self.assertEqual(timed_publish_duration(-.2, 0, 0, 1), 1.75)
            self.assertAlmostEqual(timed_publish_duration(0, 0, 45, 2), 2.2)
        with patch.dict(os.environ, Q1_FORWARD_TIMES_S="1,2,4", Q1_RIGHT_TURN_SCALE="0.5"):
            self.assertEqual(timed_publish_duration(.2, 0, 0, 1), .1)
            self.assertEqual(timed_publish_duration(0, 0, -45, .1), .1)
        with patch.dict(os.environ, Q1_FORWARD_TIMES_S="1,2,6"):
            with self.assertRaises(ValueError):
                move_parameters({"vx": .2, "duration": 2})


class LocoTest(unittest.TestCase):
    # All simulated robots use identical absolute MC topic and service names.
    # Keep successive fixtures off the previous pair, including during teardown.
    _robot_domains = itertools.cycle(range(51, 87, 2))

    def setUp(self):
        self.callbacks = queue.Queue()
        callbacks = self.callbacks

        class Core(BaseHTTPRequestHandler):
            def do_POST(self):
                data = json.loads(self.rfile.read(int(self.headers["Content-Length"])))
                callbacks.put((self.path, data))
                self.send_response(200)
                self.end_headers()
                self.wfile.write(json.dumps({"ok": True, "action_id": data["action_id"]}).encode())

        core = HTTPServer(("127.0.0.1", 0), Core)
        threading.Thread(target=core.serve_forever, daemon=True).start()
        self.addCleanup(core.server_close)
        self.addCleanup(core.shutdown)
        # Keep discovery local in the simulator AND its spawned vendor worker.
        # A configured robot IP would force the SDK to select a physical adapter.
        core_env = patch.dict(os.environ, AGENT_CORE_URL=f"http://127.0.0.1:{core.server_port}",
                              ROS_LOCALHOST_ONLY="1", Q1_ROBOT_IP="")
        core_env.start()
        self.addCleanup(core_env.stop)
        robot_domain = next(self._robot_domains)
        domains = {"robot_domain_id": robot_domain, "core_domain_id": robot_domain + 1}
        ros = DualDomainROS2(robot_domain, robot_domain + 1)
        # All simulated robot callbacks belong to one mutually exclusive group.
        ros.executor_robot.shutdown()
        ros.executor_robot = SingleThreadedExecutor(context=ros.ctx_robot)
        self.robot = Node("simulated_q1", context=ros.ctx_robot)
        ros.executor_robot.add_node(self.robot)
        self.mode = "BIPED_STAND_DEFAULT"
        self.mode_requests = []
        self.allow_switch = True
        self.delay_switch = False
        self.lifted = False
        self.moving = False
        self.publish_native = True
        self.rpc_mode = None
        self.sources = []
        self.frames = []
        self.advance_pose = None
        self.refuse = False
        self.add_started = threading.Event()
        self.allow_add = threading.Event()
        self.allow_add.set()

        def get_mode(req, res):
            res.info.status.value = McActionStatus.RUNNING
            res.info.action_desc = self.rpc_mode or self.mode
            return res

        def set_mode(req, res):
            self.mode_requests.append(req.command.action_desc)
            if not self.delay_switch:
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
        for service in (SetMcMotion, SetMcPresetMotion):
            self.robot.create_service(service, "/aimdk_5Fmsgs/srv/" + service.__name__, lambda req, res: res)

        def record_velocity(msg):
            if self.advance_pose is not None:
                self.advance_pose()
            self.frames.append((msg.source, msg.forward_velocity, msg.lateral_velocity, msg.angular_velocity))

        self.robot.create_subscription(McLocomotionVelocity, "/aima/mc/locomotion/velocity", record_velocity, 10)
        native_pub = self.robot.create_publisher(McCommonState, "/aima/mc/common/state", qos_profile_sensor_data)

        def publish_mode():
            if self.publish_native:
                native = McCommonState()
                native.form_state.current_form = McFormState.BIPEDAL
                native.action_info.action_desc = self.mode
                native.action_info.status.value = McActionStatus.RUNNING
                native.input_source.name = "phanthymotus_q1" if self.sources and self.sources[-1][0] == 1001 else "rc"
                native.action_info.switch_ready = self.allow_switch
                native.lift_state.is_lifted = self.lifted
                native.is_moving = self.moving
                native_pub.publish(native)

        self.robot.create_timer(.04, publish_mode)
        battery = self.robot.create_publisher(Bms, "/aima/hal/bms/state", qos_profile_sensor_data)
        self.robot.create_timer(0.1, lambda: battery.publish(Bms(remaining_capacity_percentage=73)))
        self.bundle = DriverBundle(build_plugins({"ros": domains}, "test_q1", ros))
        ros.start_spin()
        self.bundle.start_all()
        self.addCleanup(ros.shutdown)
        self.addCleanup(self.robot.destroy_node)
        self.addCleanup(self.bundle.stop_all)
        # The spawned ROS reader must import the SDK and discover the simulated publishers.
        self.wait(lambda: self.bundle.dispatch("battery", {"action": "info"})["data"]["battery"]["state"] == "live",
                  timeout=30)

        self.wait(lambda: self.call("info").get("last_mode") == self.mode)

    def wait(self, condition, timeout=8):
        deadline = time.monotonic() + timeout
        while not condition():
            if time.monotonic() >= deadline:
                self.fail("Timed out waiting for simulator or motion worker")
            time.sleep(0.06)

    def call(self, action, **args):
        card = "loco_relative_move" if action in ("rotate", "move_distance") else "loco"
        result = self.bundle.dispatch(card, {"action": action, **args})
        if result is not None:
            self.bundle.action_response_sent(result.get("action_id"))
        return result

    def finish(self, state):
        self.wait(lambda: not self.call("status").get("busy", True))
        result = self.call("status")
        self.assertEqual(result["state"], state, result)

        return result

    def expect_status(self, reply, state):
        self.assertTrue(reply["accepted"], reply)
        self.assertTrue(reply["busy"])
        result = self.finish(state)
        path, body = self.callbacks.get(timeout=4)
        self.assertEqual(path, "/api/acp/complete")
        self.assertEqual((body["action_id"], body["tool"]), (reply["action_id"], result["tool"]))
        self.assertEqual(body["status"], {"completed": "completed", "stopped": "cancelled", "failed": "error"}[state])
        self.assertEqual(body["result"], {k: v for k, v in result.items() if k != "last_mode"})
        return result

    def test_timed_left_turn_calibration(self):
        reply = self.call("move", vyaw=45, duration=2)
        self.assertAlmostEqual(reply["applied_duration_s"], 2.48)
        result = self.expect_status(reply, "completed")
        self.assertEqual(self.mode_requests, ["BIPED_WALK_RUN"])
        self.assertEqual(result["last_mode"], self.mode)
        self.assertEqual(result["requested_turn_deg"], 90)
        self.assertEqual(result["requested_duration_s"], 2)
        self.assertAlmostEqual(result["applied_duration_s"], 2.48)
        self.assertAlmostEqual(result["published_duration_s"], 2.48, delta=.1)
        self.wait(lambda: self.frames[-1][1:] == (0., 0., 0.))
        self.assertTrue(any(math.isclose(frame[3], math.radians(45)) for frame in self.frames))

    def test_timed_turn_rejects_mode_loss_during_settling(self):
        reply = self.call("move", vyaw=45, duration=.5)
        self.wait(lambda: any(frame[3] > 0 for frame in self.frames))
        self.moving = True
        self.wait(lambda: self.call("status")["state"] == "settling")
        self.mode = "BIPED_STAND_DEFAULT"
        result = self.expect_status(reply, "failed")
        self.assertEqual(result["message"], "收步期间姿态或行走模式已改变")
        self.assertEqual(result["last_mode"], self.mode)
        self.assertEqual(self.mode_requests, ["BIPED_WALK_RUN"])
        self.wait(lambda: self.frames[-1][1:] == (0., 0., 0.))
        self.assertEqual(self.sources[-1][0], McInputAction.INPUTACTION_DELETE)

    def test_completion_and_lifecycle(self):
        schema = next(tool["inputSchema"] for tool in self.bundle.get_all_tools() if tool["name"] == "loco")
        self.assertEqual(set(schema["x-completion"]["actions"]), {"move"})
        self.assertEqual(self.call("start"), {"state": "ready"})

        self.refuse = True
        failed = self.call("move", vx=.25)
        self.assertIn("message", self.expect_status(failed, "failed"))
        self.refuse = False
        moved = self.call("move", vx=.25, duration=.15)
        self.expect_status(moved, "completed")
        self.assertNotEqual(moved["action_id"], failed["action_id"])
        stopping = self.call("move", vx=-.2, duration=2)
        self.wait(lambda: self.call("info")["state"] == "publishing")
        self.assertIn("error", self.call("move", vx=.25))
        self.assertEqual(self.call("stop"), {"state": "idle"})
        stopped = self.expect_status(stopping, "stopped")
        self.assertAlmostEqual(stopped["applied_duration_s"], 2.573)
        self.assertLess(stopped["published_duration_s"], stopped["applied_duration_s"])
        self.assertIn("error", self.call("move", vx=.25))
        self.assertEqual(self.sources[-1][0], McInputAction.INPUTACTION_DELETE)
        self.assertEqual(self.call("start"), {"state": "ready"})

    def test_timed_completion_waits_for_robot_to_stop(self):
        reply = self.call("move", vx=.25, duration=.4)
        self.wait(lambda: bool(self.frames))
        self.moving = True
        self.wait(lambda: self.call("status")["state"] == "settling")
        with self.assertRaises(queue.Empty):
            self.callbacks.get(timeout=.7)
        self.moving = False
        self.expect_status(reply, "completed")

    def test_shutdown_during_motion_waits_for_zero_and_release(self):
        reply = self.call("move", vx=.2, duration=5)
        self.wait(lambda: any(f[1] != 0 for f in self.frames))
        battery = next(card for card in self.bundle.plugins if card.PREFIX == "battery")
        reader = battery.link._process
        self.bundle.stop_all()
        self.assertEqual(reader.exitcode, 0)
        self.wait(lambda: self.frames[-1][1:] == (0., 0., 0.))
        self.assertEqual(self.sources[-1][:2], (1003, "phanthymotus_q1"))
        _, terminal = self.callbacks.get(timeout=4)
        self.assertEqual((terminal["action_id"], terminal["status"]), (reply["action_id"], "cancelled"))

    def test_reader_exit_reports_error_for_accepted_move(self):
        self.delay_switch = True
        reply = self.call("move", vx=.25)
        self.assertTrue(reply["accepted"])
        self.wait(lambda: bool(self.mode_requests))
        reader = next(plugin.link._process for plugin in self.bundle.plugins if plugin.PREFIX == "battery")
        reader.kill()
        reader.join(3)
        _, completion = self.callbacks.get(timeout=4)
        self.assertEqual((completion["action_id"], completion["status"]), (reply["action_id"], "error"))

    def test_folded_or_unready_move_is_rejected_inline(self):
        for mode in ("STORE_DEFAULT", "BIPED_GROUND_POSE", "STAND_UP", "LYING_DEFAULT", "DAMPING_DEFAULT"):
            self.mode = mode
            self.wait(lambda: self.call("info")["last_mode"] == mode)
            result = self.call("move", vx=.25)
            self.assertIn("站", result["error"])
            self.assertNotIn("action_id", result)
        self.allow_switch = False
        self.mode = "BIPED_STAND_DEFAULT"
        self.wait(lambda: self.call("info")["last_mode"] == self.mode)
        self.assertIn("就绪", self.call("move", vx=.25)["error"])
        self.lifted = True
        self.mode = "BIPED_WALK_RUN"
        self.wait(lambda: self.call("info")["last_mode"] == self.mode)
        self.assertIn("着地", self.call("move", vx=.25)["error"])
        self.publish_native = False
        time.sleep(.65)
        self.assertIn("新鲜", self.call("move", vx=.25)["error"])
        self.assertEqual((self.mode_requests, self.sources, self.frames), ([], [], []))

    def test_stop_while_switching_never_publishes_velocity(self):
        self.delay_switch = True
        move = self.call("move", vyaw=30)
        self.wait(lambda: self.mode_requests == ["BIPED_WALK_RUN"])
        self.assertEqual(self.call("stop_move")["state"], "stopping")
        self.expect_status(move, "stopped")
        self.assertEqual((self.sources, self.frames), ([], []))

    def test_rpc_mode_conflict_prevents_switch(self):
        self.rpc_mode = "STORE_DEFAULT"
        move = self.call("move", vx=.25)
        self.expect_status(move, "failed")
        self.assertEqual((self.mode_requests, self.sources, self.frames), ([], [], []))

    def simulate_odometry(self):
        odom = self.robot.create_publisher(Odometry, "/odom", qos_profile_sensor_data)
        imu = self.robot.create_publisher(Odometry, "/torso_imu_orientation", qos_profile_sensor_data)
        x, y, yaw = 2.0, -3.0, math.radians(175)
        previous = time.monotonic()
        self.publish_pose = True

        def advance():
            nonlocal x, y, yaw, previous
            now = time.monotonic()
            dt, previous = now - previous, now
            if self.frames:
                _, vx, vy, omega = self.frames[-1]
                x += (vx * math.cos(yaw) - vy * math.sin(yaw)) * dt
                y += (vx * math.sin(yaw) + vy * math.cos(yaw)) * dt
                yaw += omega * dt

        # Integrate the previous velocity up to each command transition, including
        # a braking zero received between two odometry publications.
        self.advance_pose = advance

        def step():
            advance()
            msg = Odometry()
            msg.header.stamp = self.robot.get_clock().now().to_msg()
            msg.header.frame_id, msg.child_frame_id = "odom", "base_link"
            msg.pose.pose.position.x, msg.pose.pose.position.y = x, y
            msg.pose.pose.orientation.z = math.sin(yaw / 2)
            msg.pose.pose.orientation.w = math.cos(yaw / 2)
            if self.publish_pose:
                odom.publish(msg)
            msg.pose.pose.orientation.z = math.sin((yaw + 1.4) / 2)
            msg.pose.pose.orientation.w = math.cos((yaw + 1.4) / 2)
            imu.publish(msg)

        return self.robot.create_timer(.02, step)

    def test_fast_failure_waits_for_acceptance_response(self):
        import urllib.request
        from concurrent.futures import ThreadPoolExecutor

        writing, release = threading.Event(), threading.Event()
        self.refuse = True

        class SlowReply(make_handler(lambda: self.bundle, "test-q1", "test-q1")):
            def send_json(handler, status, payload):
                writing.set()
                release.wait(3)
                super().send_json(status, payload)

        server = HTTPServer(("127.0.0.1", 0), SlowReply)
        threading.Thread(target=server.serve_forever, daemon=True).start()
        self.addCleanup(server.server_close)
        self.addCleanup(server.shutdown)
        request = urllib.request.Request(f"http://127.0.0.1:{server.server_port}/mcp",
            data=json.dumps({"jsonrpc": "2.0", "id": 1, "method": "tools/call",
                             "params": {"name": "loco", "arguments": {"action": "move", "vx": .25}}}).encode())
        with ThreadPoolExecutor(1) as pool:
            response = pool.submit(urllib.request.urlopen, request, timeout=6)
            try:
                self.assertTrue(writing.wait(3))
                self.finish("failed")
                self.assertTrue(self.callbacks.empty())
            finally:
                release.set()
            with response.result() as stream:
                reply = json.loads(json.load(stream)["result"]["content"][0]["text"])
        self.expect_status(reply, "failed")

    def test_relative_motion(self):
        self.simulate_odometry()
        self.wait(lambda: self.bundle.dispatch("loco_state", {"action": "info"})["source_state"] == "live")
        for field, target, action, measured in (
                ("x_m", .4, "move_distance", "odom_forward_m"),
                ("x_m", 1., "move_distance", "odom_forward_m"),
                ("x_m", -.15, "move_distance", "odom_forward_m"),
                ("angle_deg", 15, "rotate", "odom_turn_deg"),
                ("angle_deg", -15, "rotate", "odom_turn_deg")):
            reply = self.call(action, **{field: target})
            result = self.expect_status(reply, "completed")
            self.assertAlmostEqual(result[measured], target, delta=3 if action == "rotate" else .035)
            self.assertAlmostEqual(result["imu_turn_deg"], result["odom_turn_deg"], delta=2)
            self.wait(lambda: self.frames[-1][1:] == (0., 0., 0.))

        reply = self.call("move_distance", x_m=1.)
        self.wait(lambda: self.call("info")["state"] == "publishing")
        self.call("stop_move")
        self.expect_status(reply, "stopped")
        reply = self.call("move_distance", x_m=1.)
        self.wait(lambda: self.call("status").get("odom_forward_m", 0) > 0.04)
        self.publish_pose = False
        self.assertIn("odom", self.expect_status(reply, "failed")["message"])
        self.wait(lambda: self.frames[-1][1:] == (0., 0., 0.))

    def test_lateral_diagonal_and_timed_measurements(self):
        self.simulate_odometry()
        self.wait(lambda: self.bundle.dispatch("loco_state", {"action": "info"})["source_state"] == "live")
        for x, y in ((0, .20), (0, -.20), (.25, .25), (-.30, .12), (.30, -.06)):
            reply = self.call("move_distance", x_m=x, y_m=y)
            result = self.expect_status(reply, "completed")
            self.assertLessEqual(math.hypot(result["odom_forward_m"] - x, result["odom_left_m"] - y), .035)
            self.assertLessEqual(abs(result["odom_turn_deg"]), 3)
            self.assertEqual(result["tool"], "loco_relative_move")
            self.assertGreater(int(result["settled_odom_ns"]), int(result["brake_odom_ns"]))
            along = (x * result["coast_forward_m"] + y * result["coast_left_m"]) / math.hypot(x, y)
            self.assertAlmostEqual(result["coast_along_m"], along)

        reply = self.call("move", vx=.25, duration=.4)
        self.assertIn("error", self.call("move_distance", x_m=.4))
        self.bundle.dispatch("loco_relative_move", {"action": "stop"})
        result = self.expect_status(reply, "completed")
        self.assertAlmostEqual(result["commanded_x_m"], .1)
        self.assertAlmostEqual(result["coast_along_m"], result["odom_forward_m"] - result["brake_forward_m"])
        self.assertGreater(int(result["settled_odom_ns"]), int(result["brake_odom_ns"]))
        self.assertAlmostEqual(result["error_x_m"], result["odom_forward_m"] - .1)
        self.assertIn("error", self.call("move_distance", y_m=.2))

    def test_canvas_motion(self):
        tools = {tool["name"]: tool for tool in self.bundle.get_all_tools()}
        self.assertEqual((tools["battery"]["type"], tools["loco"]["type"]), ("sensor", "actuator"))
        loco = tools["loco"]
        schema = loco["inputSchema"]
        self.assertNotIn("x-workbench", schema)
        actions = schema["properties"]["action"]
        self.assertEqual([a for a in actions["enum"] if a not in ("start", "stop", "info")],
                         ["move", "stop_move", "status"])
        relative = tools["loco_relative_move"]["inputSchema"]
        self.assertEqual(relative["x-action-params"]["move_distance"]["params"], ["x_m", "y_m"])
        self.assertEqual(set(relative["x-completion"]["actions"]), {"move_distance", "rotate"})
        self.assertEqual(relative["x-resource"], schema["x-resource"])
        self.assertIsNone(self.bundle.dispatch("loco", {"action": "rotate", "angle_deg": 10}))
        self.assertIsNone(self.bundle.dispatch("loco_relative_move", {"action": "move", "vx": .25}))
        for x, y in ((0, 0), (.04, .04), (.8, .8), (float("nan"), .2)):
            with self.assertRaises(ValueError):
                self.call("move_distance", x_m=x, y_m=y)
        self.assertNotIn("oneOf", actions)
        self.assertEqual(schema["x-action-params"]["move"]["params"], ["vx", "vy", "vyaw", "duration"])
        for action in ("stop_move", "status"):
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
        self.assertIsNone(self.call("enter_walk"))
        self.call("move", vx=-.25, vy=.3, vyaw=-30, duration=.3)
        self.finish("completed")
        self.assertEqual(self.mode_requests, ["BIPED_WALK_RUN"])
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

        self.assertEqual(self.mode_requests, ["BIPED_WALK_RUN"])
        self.frames.clear()
        self.call("move", vx=.25, duration=5)
        self.wait(lambda: bool(self.frames))
        self.assertIn("error", self.call("move", vx=.25))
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
