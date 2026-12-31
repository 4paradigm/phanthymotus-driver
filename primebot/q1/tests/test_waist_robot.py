"""Run the waist card against a simulated Q1 MC on isolated domains 91/92.

Needs the driver image:
    Q1_RUN_DDS_TESTS=1 python3 /work/primebot/q1/tests/test_waist_robot.py
"""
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

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import waist

RUN = os.environ.get("Q1_RUN_DDS_TESTS") == "1"
if RUN:
    from aimdk_msgs.msg import (Bms, CommonState, JointState, JointStateArray, McActionStatus, McCommonState,
                                McCustomJointCommand, McFormState, McLocomotionVelocity)
    from aimdk_msgs.srv import GetMcAction, SetMcAction, SetMcInputSource, SetMcMotion, SetMcPresetMotion
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
    from sensor_msgs.msg import Imu
    from common.vendor_runtime import DriverBundle, DualDomainROS2
    from main import build_plugins
    from motion import SHUTDOWN_BUDGET_S

WALK, CUSTOM = "BIPED_WALK_RUN", "BIPED_CUSTOM_UPPER"
STAND = dict(zip(waist.UPPER_JOINTS, (-0.0198, -0.0002, 0.0172, 0.2251, -0.0035, 1.0187,
                                      0.0172, -0.2226, 0.0042, 1.0185)))


@unittest.skipUnless(RUN, "requires the Q1 driver image")
class WaistRobotFixture(unittest.TestCase):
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
        core_env = patch.dict(os.environ, AGENT_CORE_URL=f"http://127.0.0.1:{core.server_port}")
        core_env.start()
        self.addCleanup(core_env.stop)
        self.ros = ros = DualDomainROS2(91, 92)
        ros.executor_robot.shutdown()
        ros.executor_robot = SingleThreadedExecutor(context=ros.ctx_robot)
        self.robot = Node("simulated_q1_waist", context=ros.ctx_robot)
        ros.executor_robot.add_node(self.robot)
        self.mode = "BIPED_STAND_DEFAULT"
        self.mode_requests = []
        self.lifted = False
        self.publish_joints = True
        self.publish_mc = True
        self.imu_pitch = 0.0
        self.positions = {**STAND, "left_knee_joint": .3, "right_knee_joint": .3}
        self.commands = []
        self.stamps = []
        self.velocity = []
        self.lock = threading.Lock()

        def get_mode(req, res):
            res.info.status.value = McActionStatus.RUNNING
            res.info.action_desc = self.mode
            return res

        def set_mode(req, res):
            self.mode_requests.append(req.command.action_desc)
            self.mode = req.command.action_desc
            res.response.state.value = CommonState.SUCCESS
            return res

        self.get_mode = get_mode
        self.set_mode = set_mode

        def source(req, res):
            res.response.state.value = CommonState.SUCCESS
            return res

        for service, callback in ((GetMcAction, get_mode), (SetMcAction, set_mode), (SetMcInputSource, source)):
            created = self.robot.create_service(service, "/aimdk_5Fmsgs/srv/" + service.__name__, callback)
            if service is SetMcAction:
                self.set_mode_service = created
            elif service is GetMcAction:
                self.get_mode_service = created
        for service in (SetMcMotion, SetMcPresetMotion):
            self.robot.create_service(service, "/aimdk_5Fmsgs/srv/" + service.__name__, lambda req, res: res)

        def record_command(msg):
            with self.lock:
                frame = {joint.name: joint.position for joint in msg.joints}
                self.commands.append((self.mode, frame, [(j.stiffness, j.damping) for j in msg.joints]))
                self.stamps.append(msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9)
                self.positions.update(frame)  # ideal tracking

        self.command_feed = self.robot.create_subscription(
            McCustomJointCommand, "/aima/mc/custom/joint/command", record_command,
            QoSProfile(depth=100, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.robot.create_subscription(McLocomotionVelocity, "/aima/mc/locomotion/velocity",
                                       lambda msg: self.velocity.append(msg.forward_velocity), 10)
        native_pub = self.robot.create_publisher(McCommonState, "/aima/mc/common/state", qos_profile_sensor_data)
        joint_pub = self.robot.create_publisher(JointStateArray, "/aima/hal/joint/state", qos_profile_sensor_data)

        def publish_state():
            if not self.publish_mc:
                return
            native = McCommonState()
            native.form_state.current_form = McFormState.BIPEDAL
            native.action_info.action_desc = self.mode
            native.action_info.status.value = McActionStatus.RUNNING
            native.action_info.switch_ready = True
            native.lift_state.is_lifted = self.lifted
            native_pub.publish(native)

        def publish_joints():
            if self.publish_joints:
                with self.lock:
                    joints = [JointState(name=name, position=value) for name, value in self.positions.items()]
                sample = JointStateArray(joints=joints)
                sample.header.stamp = self.robot.get_clock().now().to_msg()
                joint_pub.publish(sample)

        self.robot.create_timer(.02, publish_state)  # 50 Hz, as on the robot
        self.robot.create_timer(.05, publish_joints)  # the Q1 publishes about 19 Hz
        battery = self.robot.create_publisher(Bms, "/aima/hal/bms/state", qos_profile_sensor_data)
        self.robot.create_timer(0.1, lambda: battery.publish(Bms(remaining_capacity_percentage=73)))
        self.bundle = DriverBundle(build_plugins({"ros": {"robot_domain_id": 91}}, "test_q1", ros))
        ros.start_spin()
        self.bundle.start_all()
        self.addCleanup(ros.shutdown)
        self.addCleanup(self.robot.destroy_node)
        self.addCleanup(self.bundle.stop_all)
        self.wait(lambda: self.bundle.dispatch("battery", {"action": "info"})["data"]["battery"]["state"] == "live",
                  timeout=30)
        self.wait(lambda: self.call("info").get("last_mode") == self.mode)

    def wait(self, condition, timeout=10):
        deadline = time.monotonic() + timeout
        while not condition():
            if time.monotonic() >= deadline:
                self.fail("Timed out waiting for simulator or motion worker")
            time.sleep(0.05)

    def call(self, action, card="waist", **args):
        result = self.bundle.dispatch(card, {"action": action, **args})
        if result is not None:
            self.bundle.action_response_sent(result.get("action_id"))
        return result

    def expect(self, reply, state, timeout=15, *, card="waist"):
        self.assertTrue(reply["accepted"], reply)
        self.wait(lambda: not self.call("status", card=card).get("busy", True), timeout)
        result = self.call("status", card=card)
        self.assertEqual(result["state"], state, result)
        path, body = self.callbacks.get(timeout=4)
        self.assertEqual(path, "/api/acp/complete")
        self.assertEqual((body["action_id"], body["tool"]), (reply["action_id"], card))
        self.assertEqual(body["status"], {"completed": "completed", "stopped": "cancelled", "failed": "error"}[state])
        return result

    def frames(self):
        with self.lock:
            return list(self.commands)


@unittest.skipUnless(Path(os.environ.get("Q1_MODEL_PATH", "/opt/phanthy-motus/models/q1/q1_v3.urdf")).is_file(),
                     "requires a mounted Q1 URDF")
class RightCircleTest(WaistRobotFixture):
    """The driver image needs its Q1 URDF mounted for these isolated tests."""

    def setUp(self):
        super().setUp()
        from joints import JOINT_NAMES
        with self.lock:
            self.positions = {name: STAND.get(name, 0.0) for name in JOINT_NAMES}
        imu = self.robot.create_publisher(Imu, "/aima/hal/imu/state", qos_profile_sensor_data)

        def publish_imu():
            msg = Imu()
            msg.header.stamp = self.robot.get_clock().now().to_msg()
            msg.orientation.w = math.cos(self.imu_pitch / 2)
            msg.orientation.y = math.sin(self.imu_pitch / 2)
            imu.publish(msg)

        self.robot.create_timer(.02, publish_imu)
        self.mode = WALK
        self.wait(lambda: self.call("info", "joint_command").get("last_mode") == WALK)
        self.wait(lambda: self.call("info", "imu")["data"]["state"] == "live")
        self.wait(lambda: self.call("info", "joints")["data"]["state"] == "live")

    def test_circle_tracks_on_joint_command_and_releases(self):
        card = "joint_command"
        self.assertEqual(self.call("draw_right_circle", card, confirm=True)["state"], "idle")
        preview = self.call("preview_right_circle", card)
        self.assertTrue(preview["ok"], preview)
        self.assertEqual(self.mode_requests, [])
        self.assertEqual(self.frames(), [])
        self.call("start", card)
        result = self.expect(self.call("draw_right_circle", card, confirm=True), "completed", 35, card=card)
        self.assertEqual(self.mode_requests, [CUSTOM, WALK])
        self.assertTrue(result["closure"]["ok"])
        self.assertAlmostEqual(result["closure"]["sweep_deg"], 360, delta=5)
        self.assertLessEqual(result["closure"]["pelvis_error_m"], .002)
        trace = self.call("circle_trace", card)["samples"]
        self.assertEqual(trace[0]["phase"], "settling")
        self.assertEqual(trace[-1]["phase"], "closing")
        self.assertEqual(trace[-1]["sent_count"], result["sent_count"])
        frames = self.frames()
        self.assertGreater(len(frames), preview["steps"])
        self.assertTrue(any(abs(frame["right_elbow_joint"] - STAND["right_elbow_joint"]) > .01
                            for _, frame, _ in frames))
        for _, frame, _ in frames:
            self.assertEqual(tuple(frame), waist.UPPER_JOINTS)
            for name in waist.UPPER_JOINTS[:6]:
                self.assertAlmostEqual(frame[name], STAND[name])
        self.assertFalse(self.velocity)

    def test_backward_tilt_aborts_the_circle(self):
        self.call("start", "joint_command")
        reply = self.call("draw_right_circle", "joint_command", confirm=True)
        self.wait(lambda: len(self.frames()) > 25)
        self.imu_pitch = -.05
        result = self.expect(reply, "failed", card="joint_command")
        self.assertIn("倾斜", result["message"])
        self.assertGreater(result["peak_tilt_deg"], 2)
        self.assertEqual(result["drawing_frames"], 0)
        self.assertEqual(self.mode, WALK)

    def test_oscillating_body_never_starts_reach_even_below_abort_threshold(self):
        def sway():
            if self.mode == CUSTOM:
                self.imu_pitch = -.01 if self.imu_pitch > 0 else .01

        self.robot.create_timer(.10, sway)
        self.call("start", "joint_command")
        reply = self.call("draw_right_circle", "joint_command", confirm=True, radius_mm=50)
        result = self.expect(reply, "failed", 25, card="joint_command")
        self.assertIn("未稳定", result["message"])
        self.assertEqual(result["phase"], "settling")
        self.assertEqual(result["drawing_frames"], 0)
        self.assertEqual(self.mode, WALK)
        for _, frame, _ in self.frames():
            for name in waist.UPPER_JOINTS:
                self.assertAlmostEqual(frame[name], STAND[name])

    def test_100mm_circle_reaches_full_diameter_and_returns(self):
        card = "joint_command"
        preview = self.call("preview_right_circle", card, radius_mm=100)
        self.assertTrue(preview["ok"], preview)
        self.assertEqual(self.mode_requests, [])
        self.call("start", card)
        result = self.expect(self.call("draw_right_circle", card, confirm=True, radius_mm=100),
                             "completed", 200, card=card)
        self.assertEqual(result["radius_mm"], 100)
        self.assertGreater(result["drawing_frames"], 0)
        self.assertEqual(result["phase"], "closing")
        self.assertEqual(self.mode_requests, [CUSTOM, WALK])
        self.assertAlmostEqual(result["closure"]["sweep_deg"], 360, delta=2)
        self.assertLessEqual(result["closure"]["arc_end_error_m"], .002)
        self.assertLessEqual(result["closure"]["pelvis_error_m"], .002)
        samples = self.call("circle_trace", card)["samples"]
        self.assertEqual(result["path_error_m"], samples[-1]["path_error_m"])
        for sample in samples:
            if sample["phase"] == "drawing" and not sample["waiting"]:
                self.assertLessEqual(sample["path_error_m"], .0025)
        xyz = [s["actual_m"] for s in samples if s["phase"] == "drawing"]
        for axis in (0, 1):
            coords = [p[axis] for p in xyz]
            self.assertAlmostEqual(max(coords) - min(coords), .2, delta=.003)
        self.assertFalse(self.velocity)
        for _, frame, _ in self.frames():
            for name in waist.UPPER_JOINTS[:6]:
                self.assertAlmostEqual(frame[name], STAND[name])

    def test_stop_move_cancels_the_circle(self):
        self.call("start", "joint_command")
        reply = self.call("draw_right_circle", "joint_command", confirm=True)
        self.wait(lambda: self.call("status", "joint_command")["state"] == "drawing")
        self.call("stop_move", "joint_command")
        self.expect(reply, "stopped", card="joint_command")
        self.assertEqual(self.mode, WALK)

    def test_missing_joint_feedback_aborts_the_circle(self):
        self.call("start", "joint_command")
        reply = self.call("draw_right_circle", "joint_command", confirm=True)
        self.wait(lambda: len(self.frames()) > 25)
        self.publish_joints = False
        result = self.expect(reply, "failed", card="joint_command")
        self.assertIn("过期", result["message"])
        self.assertEqual(self.mode, WALK)


class WaistStartupTest(WaistRobotFixture):
    def test_single_joint_reaches_absolute_target_then_returns(self):
        card, name = "joint_command", "left_elbow_joint"
        args = {"card": card, "name": name, "angle": 30, "confirm": True, "hold_s": .2}
        self.assertEqual(self.call("move_joint", **args)["error"], "单关节控制卡已停用")
        self.assertEqual(self.call("start", card=card)["state"], "ready")
        result = self.expect(self.call("move_joint", **args), "completed", card=card)
        self.assertEqual(self.mode, WALK)
        self.assertAlmostEqual(result["measured_rad"], math.pi / 6, delta=.01)
        frames = self.frames()
        self.assertAlmostEqual(min(frame[name] for _, frame, _ in frames), math.pi / 6)
        self.assertAlmostEqual(frames[-1][1][name], STAND[name])
        for _, frame, _ in frames:
            for other in set(waist.UPPER_JOINTS) - {name}:
                self.assertAlmostEqual(frame[other], STAND[other])

    def test_waist_card_starts_disabled(self):
        def turn():
            return self.call("turn", confirm=True, yaw_deg=10)

        refused = {"error": "腰部卡已停用", "state": "idle"}
        self.assertEqual(turn(), refused)
        self.assertEqual(self.mode_requests, [])
        self.assertEqual(self.frames(), [])

        self.assertEqual(self.call("start")["state"], "ready")
        self.expect(turn(), "completed")
        self.assertEqual(self.mode_requests, [WALK, CUSTOM, WALK])
        self.assertTrue(self.frames())

        self.assertEqual(self.call("stop")["state"], "idle")
        self.assertEqual(turn(), refused)


class WaistRobotTest(WaistRobotFixture):
    def setUp(self):
        super().setUp()
        self.assertEqual(self.call("start")["state"], "ready")

    def assert_smooth(self, angles):
        steps = [abs(b - a) * waist.RATE_HZ for a, b in zip(angles, angles[1:])]
        self.assertLess(max(steps), waist.MAX_SPEED_RAD_S * 1.3)

    def test_turn_goes_out_holds_and_comes_back_with_arms_still(self):
        reply = self.call("turn", confirm=True, yaw_deg=20, hold_s=.3, duration_s=.5)
        result = self.expect(reply, "completed")
        self.assertEqual(self.mode_requests, [WALK, CUSTOM, WALK])
        self.assertEqual(self.mode, WALK)
        self.assertTrue(result["transition_completed"])
        # Targets are joint angles from upright; the return goes back to the start pose.
        self.assertAlmostEqual(result["measured_yaw_deg"], 20, delta=.5)
        # 20 deg at 0.6 rad/s peak needs more than the 0.5 s asked for.
        self.assertGreater(result["transition_s"], .5)
        frames = self.frames()
        self.assertGreater(len(frames), 100)
        for mode, frame, gains in frames:
            self.assertEqual(set(frame), set(waist.UPPER_JOINTS))
            self.assertEqual(set(gains), {(waist.STIFFNESS, waist.DAMPING)})
            self.assertIn(mode, (CUSTOM, WALK))
            for name in waist.UPPER_JOINTS[2:]:
                self.assertAlmostEqual(frame[name], STAND[name])
        yaw = [frame["waist_yaw_joint"] for _, frame, _ in frames]
        self.assertAlmostEqual(max(yaw), math.radians(20))
        self.assertAlmostEqual(yaw[-1], STAND["waist_yaw_joint"])
        self.assert_smooth(yaw)
        self.assertEqual(self.velocity, [])

    def roll_without_yaw(self, roll_deg):
        # An omitted yaw targets upright, so start at exactly zero yaw.
        with self.lock:
            self.positions["waist_yaw_joint"] = 0.
        reply = self.call("turn", confirm=True, roll_deg=roll_deg, hold_s=.2)
        result = self.expect(reply, "completed")
        self.assertEqual(self.mode_requests, [WALK, CUSTOM, WALK])
        self.assertEqual(self.mode, WALK)
        self.assertTrue(result["transition_completed"])
        self.assertAlmostEqual(result["measured_roll_deg"], roll_deg, delta=.5)
        frames = self.frames()
        roll = [frame["waist_roll_joint"] for _, frame, _ in frames]
        self.assertAlmostEqual(roll[-1], STAND["waist_roll_joint"])
        self.assert_smooth(roll)
        for _, frame, _ in frames:
            self.assertAlmostEqual(frame["waist_yaw_joint"], 0.)
        return roll

    def test_positive_roll_leans_left_and_returns_without_yaw(self):
        # Positive card roll leans left. The SDK's raw joint is positive to the right.
        roll = self.roll_without_yaw(5)
        self.assertAlmostEqual(min(roll), -math.radians(5))
        self.assertAlmostEqual(max(roll), STAND["waist_roll_joint"])

    def test_negative_roll_leans_right_and_returns_without_yaw(self):
        roll = self.roll_without_yaw(-5)
        self.assertAlmostEqual(max(roll), math.radians(5))
        self.assertAlmostEqual(min(roll), STAND["waist_roll_joint"])

    def test_stale_joint_state_at_the_end_of_the_hold_is_reported(self):
        reply = self.call("turn", confirm=True, yaw_deg=15, hold_s=1.5, duration_s=.5)
        self.wait(lambda: self.call("status")["state"] == "holding")
        self.publish_joints = False
        result = self.expect(reply, "completed")
        self.assertTrue(result["transition_completed"])
        self.assertIsNone(result["measured_yaw_deg"])
        self.assertIsNone(result["measured_roll_deg"])
        self.assertIn("未能读到实测角度", result["measurement_note"])
        self.assertEqual(self.mode, WALK)

    def test_stop_while_waiting_for_joints_never_enters_custom_upper(self):
        self.mode = WALK
        self.wait(lambda: self.call("info").get("last_mode") == WALK)
        self.publish_joints = False
        reply = self.call("turn", confirm=True, yaw_deg=10)
        # The command publisher is created just before the worker waits for the start pose.
        self.wait(lambda: self.robot.count_publishers("/aima/mc/custom/joint/command") > 0)
        self.assertEqual(self.call("status")["state"], "preparing")
        self.assertEqual(self.call("stop_move")["state"], "stopping")
        self.publish_joints = True
        self.expect(reply, "stopped")
        self.assertEqual(self.mode_requests, [])
        self.assertEqual(self.frames(), [])
        self.assertEqual(self.mode, WALK)

    def test_stop_during_hold_returns_smoothly_and_reports_cancelled(self):
        reply = self.call("turn", confirm=True, yaw_deg=-30, hold_s=8)
        self.wait(lambda: self.call("status")["state"] == "holding")
        self.assertEqual(self.call("stop_move")["state"], "stopping")
        result = self.expect(reply, "stopped")
        self.assertAlmostEqual(result["measured_yaw_deg"], -30, delta=.5)
        self.assertAlmostEqual(result["measured_roll_deg"], 0, delta=.5)
        self.assertEqual(result["measurement_note"], "停止时的实测角度，随后已回正到起始姿态")
        yaw = [frame["waist_yaw_joint"] for _, frame, _ in self.frames()]
        self.assertAlmostEqual(min(yaw), -math.radians(30))
        self.assertAlmostEqual(yaw[-1], STAND["waist_yaw_joint"])
        self.assert_smooth(yaw)
        self.assertEqual(self.mode, WALK)

    def test_stop_during_hold_with_stale_joints_reports_no_angles(self):
        reply = self.call("turn", confirm=True, yaw_deg=10, duration_s=.5, hold_s=5)
        self.wait(lambda: self.call("status")["state"] == "holding")
        self.publish_joints = False
        time.sleep(waist.JOINT_FRESH_S + .2)
        self.assertEqual(self.call("stop_move")["state"], "stopping")
        result = self.expect(reply, "stopped")
        self.assertIsNone(result["measured_yaw_deg"])
        self.assertIsNone(result["measured_roll_deg"])
        self.assertIn("停止时关节状态", result["measurement_note"])
        self.assertEqual(self.mode, WALK)

    def test_stop_during_transition_halts_and_returns(self):
        reply = self.call("turn", confirm=True, yaw_deg=-40, duration_s=4, hold_s=5)
        self.wait(lambda: self.call("status")["state"] == "turning")
        time.sleep(1)
        self.assertEqual(self.call("stop_move")["state"], "stopping")
        result = self.expect(reply, "stopped")
        self.assertFalse(result["transition_completed"])
        yaw = [frame["waist_yaw_joint"] for _, frame, _ in self.frames()]
        turned = min(yaw)
        self.assertLess(turned, STAND["waist_yaw_joint"] - math.radians(2))
        self.assertGreater(turned, -math.radians(40) + math.radians(5))
        self.assertAlmostEqual(result["measured_yaw_deg"], math.degrees(turned), delta=2)
        self.assertEqual(result["measurement_note"], "停止时的实测角度，随后已回正到起始姿态")
        self.assertAlmostEqual(yaw[-1], STAND["waist_yaw_joint"])
        self.assert_smooth(yaw)
        self.assertEqual(self.mode, WALK)

    def test_lift_stops_commands_immediately(self):
        reply = self.call("turn", confirm=True, yaw_deg=30, hold_s=8)
        self.wait(lambda: self.call("status")["state"] == "holding")
        self.lifted = True
        result = self.expect(reply, "failed")
        self.assertIn("提起", result["message"])
        self.assertIn("遥控器", result["message"])
        count = len(self.frames())
        time.sleep(.4)
        self.assertEqual(len(self.frames()), count)
        self.assertEqual(self.mode_requests, [WALK, CUSTOM])

    def test_stale_mc_state_stops_the_ramp_within_a_tenth_of_a_second(self):
        reply = self.call("turn", confirm=True, yaw_deg=-40, duration_s=4, hold_s=1)
        self.wait(lambda: self.call("status")["state"] == "turning")
        time.sleep(.5)
        self.publish_mc = False
        paused = len(self.frames())
        result = self.expect(reply, "failed")
        self.assertIn("过期", result["message"])
        # After 0.1 s without MC updates, all frames stop, including hold frames.
        # Allow 10 frames at 100 Hz plus 10 for scheduling jitter.
        frames = self.frames()
        count = len(frames)
        self.assertLessEqual(count - paused, 20)
        self.assertGreater(frames[-1][1]["waist_yaw_joint"], -math.radians(40) + math.radians(5))
        time.sleep(.4)
        self.assertEqual(len(self.frames()), count)
        # The last MC sample is still within 0.5 s when cleanup requests WALK.
        self.assertEqual(self.mode_requests[-3:], [WALK, CUSTOM, WALK])

    def test_mode_taken_away_stops_without_fighting(self):
        reply = self.call("turn", confirm=True, yaw_deg=30, hold_s=8)
        self.wait(lambda: self.call("status")["state"] == "holding")
        self.mode = "DAMPING_DEFAULT"
        result = self.expect(reply, "failed")
        self.assertIn("DAMPING_DEFAULT", result["message"])
        count = len(self.frames())
        time.sleep(.4)
        self.assertEqual(len(self.frames()), count)
        self.assertEqual(self.mode_requests, [WALK, CUSTOM])

    def test_missing_joint_state_sends_no_command_and_never_leaves_walk(self):
        self.publish_joints = False
        reply = self.call("turn", confirm=True, yaw_deg=10)
        result = self.expect(reply, "failed")
        self.assertIn("关节状态", result["message"])
        self.assertEqual(self.frames(), [])
        self.assertEqual(self.mode_requests, [WALK])

    def test_no_command_subscriber_fails_without_leaving_walk(self):
        self.robot.destroy_subscription(self.command_feed)
        reply = self.call("turn", confirm=True, yaw_deg=10)
        result = self.expect(reply, "failed")
        self.assertIn("订阅者", result["message"])
        self.assertEqual(self.mode_requests, [WALK])
        self.assertEqual(self.mode, WALK)

    def run_set_mode_separately(self, callback):
        # Slow mode requests must not block MC telemetry or command recording.
        self.robot.destroy_service(self.set_mode_service)
        node = Node("simulated_q1_slow_mode", context=self.ros.ctx_robot)
        self.addCleanup(node.destroy_node)
        executor = SingleThreadedExecutor(context=self.ros.ctx_robot)
        executor.add_node(node)

        node.create_service(SetMcAction, "/aimdk_5Fmsgs/srv/SetMcAction", callback)
        thread = threading.Thread(target=executor.spin, daemon=True)
        thread.start()
        self.addCleanup(thread.join)
        self.addCleanup(executor.shutdown)

    def test_hold_frames_cover_the_switch_into_custom_upper(self):
        # The MC enters CUSTOM_UPPER and answers SetMcAction 0.3 s later: the arms must be
        # commanded throughout, not only once the call returns.
        switched = []

        def slow_set_mode(req, res):
            res = set_mode(req, res)
            if req.command.action_desc == CUSTOM:
                switched.append(time.time())
                time.sleep(.3)
            return res

        set_mode = self.set_mode
        self.run_set_mode_separately(slow_set_mode)
        result = self.expect(self.call("turn", confirm=True, yaw_deg=10, hold_s=.2), "completed")
        self.assertTrue(result["transition_completed"])
        with self.lock:
            sent = list(zip(self.stamps, (frame for _, frame, _ in self.commands)))
        self.assertLess(sent[0][0], switched[0])
        pending = [frame for stamp, frame in sent if switched[0] <= stamp <= switched[0] + .3]
        self.assertGreater(len(pending), 20)
        for frame in pending:
            for name in waist.UPPER_JOINTS:
                self.assertAlmostEqual(frame[name], STAND[name])

    def test_hold_frames_cover_slow_custom_upper_confirmation(self):
        # Keep the MC state publisher and command recorder running during GetMcAction.
        self.robot.destroy_service(self.get_mode_service)
        node = Node("simulated_q1_slow_confirmation", context=self.ros.ctx_robot)
        self.addCleanup(node.destroy_node)
        executor = SingleThreadedExecutor(context=self.ros.ctx_robot)
        executor.add_node(node)
        pending = []
        delayed = False

        def slow_get_mode(req, res):
            nonlocal delayed
            if self.mode == CUSTOM and not delayed:
                delayed = True
                first = len(self.frames())
                time.sleep(.3)
                pending.extend(self.frames()[first:])
            return self.get_mode(req, res)

        node.create_service(GetMcAction, "/aimdk_5Fmsgs/srv/GetMcAction", slow_get_mode)
        thread = threading.Thread(target=executor.spin, daemon=True)
        thread.start()
        self.addCleanup(thread.join)
        self.addCleanup(executor.shutdown)

        self.expect(self.call("turn", confirm=True, yaw_deg=10, hold_s=.2), "completed")
        self.assertGreater(len(pending), 20)
        for _, frame, _ in pending:
            for name in waist.UPPER_JOINTS:
                self.assertAlmostEqual(frame[name], STAND[name])

    def test_entry_not_confirmed_gives_up_after_two_seconds(self):
        self.robot.destroy_service(self.set_mode_service)

        def accept_without_entry(req, res):
            action = req.command.action_desc
            self.mode_requests.append(action)
            if action != CUSTOM:
                self.mode = action
            res.response.state.value = CommonState.SUCCESS
            return res

        self.robot.create_service(SetMcAction, "/aimdk_5Fmsgs/srv/SetMcAction", accept_without_entry)
        began = time.monotonic()
        reply = self.call("turn", confirm=True, yaw_deg=10)
        result = self.expect(reply, "failed")
        elapsed = time.monotonic() - began
        self.assertIn("超时", result["message"])
        self.assertLess(elapsed, 4)
        self.assertGreater(elapsed, 1.5)
        self.assertEqual(self.mode_requests, [WALK, CUSTOM])
        self.assertEqual(self.mode, WALK)
        frames = self.frames()
        self.assertTrue(frames)
        for mode, frame, _ in frames:
            self.assertEqual(mode, WALK)
            for name in waist.UPPER_JOINTS:
                self.assertAlmostEqual(frame[name], STAND[name])

    def test_shutdown_mid_turn_returns_and_leaves_custom_upper_in_time(self):
        self.call("turn", confirm=True, yaw_deg=-40, duration_s=10, hold_s=5)
        self.wait(lambda: self.call("status")["state"] == "turning")
        time.sleep(2)
        began = time.monotonic()
        self.bundle.stop_all()
        elapsed = time.monotonic() - began
        time.sleep(.3)
        _, body = self.callbacks.get(timeout=4)
        # Returned in full and left the mode, under the 7 s before the link terminates the child.
        self.assertEqual(body["result"]["state"], "stopped", body)
        yaw = [frame["waist_yaw_joint"] for _, frame, _ in self.frames()]
        self.assertLess(elapsed, 6)
        self.assertLess(min(yaw), STAND["waist_yaw_joint"] - math.radians(2))
        self.assertAlmostEqual(yaw[-1], STAND["waist_yaw_joint"])
        self.assert_smooth(yaw)
        self.assertEqual(self.mode_requests, [WALK, CUSTOM, WALK])
        self.assertEqual(self.mode, WALK)

    def test_fault_during_a_slow_exit_request_stops_frames_within_a_tenth_of_a_second(self):
        self.mode = WALK
        self.wait(lambda: self.call("info").get("last_mode") == WALK)

        def slow_exit(req, res):
            if req.command.action_desc == WALK:
                self.mode_requests.append(WALK)
                time.sleep(1.5)
                res.response.state.value = CommonState.SUCCESS
                return res
            return self.set_mode(req, res)

        self.run_set_mode_separately(slow_exit)
        reply = self.call("turn", yaw_deg=10, hold_s=.2, duration_s=.5, confirm=True)
        self.wait(lambda: WALK in self.mode_requests)
        self.lifted = True
        lifted = len(self.frames())
        result = self.expect(reply, "failed")
        self.assertIn("提起", result["message"])
        self.assertIn("遥控器", result["message"])
        count = len(self.frames())
        self.assertLessEqual(count - lifted, 20)
        time.sleep(.4)
        self.assertEqual(len(self.frames()), count)

    def test_shutdown_with_a_hanging_mode_service_stays_within_the_budget(self):
        # Start in WALK so only the return request hangs. Keep MC telemetry on its own executor.
        self.mode = WALK
        self.wait(lambda: self.call("info").get("last_mode") == WALK)

        def hanging_set_mode(req, res):
            if req.command.action_desc == WALK:
                self.mode_requests.append(WALK)
                time.sleep(8)
                res.response.state.value = CommonState.SUCCESS
                return res
            return self.set_mode(req, res)

        self.run_set_mode_separately(hanging_set_mode)
        self.call("turn", confirm=True, yaw_deg=-40, duration_s=10, hold_s=5)
        self.wait(lambda: self.call("status")["state"] == "turning")
        time.sleep(2)
        began = time.monotonic()
        self.bundle.stop_all()
        self.assertLess(time.monotonic() - began, 7)
        self.assertEqual(self.mode_requests, [CUSTOM, WALK])
        self.assertAlmostEqual(self.frames()[-1][1]["waist_yaw_joint"], STAND["waist_yaw_joint"])

    def test_waist_and_locomotion_exclude_each_other(self):
        reply = self.call("turn", confirm=True, yaw_deg=15, hold_s=8)
        self.wait(lambda: self.call("status")["state"] == "holding")
        self.assertIn("error", self.call("move", card="loco", vx=.25))
        self.assertIn("error", self.call("turn", confirm=True, yaw_deg=-15))
        self.call("stop_move")
        self.expect(reply, "stopped")
        self.assertEqual(self.velocity, [])

    def test_invalid_requests_send_nothing(self):
        for args in ({}, {"confirm": "yes"}, {"confirm": 1}):
            with self.subTest(args=args):
                self.assertIn("error", self.call("turn", yaw_deg=10, **args))
                self.assertEqual((self.mode_requests, self.frames()), ([], []))
        for args in ({"yaw_deg": 61}, {"roll_deg": 6}, {}, {"yaw_deg": 10, "hold_s": 20}):
            with self.subTest(args=args), self.assertRaises(ValueError):
                self.call("turn", confirm=True, **args)
        self.lifted = True
        self.wait(lambda: self.call("info").get("last_mode") == self.mode)
        time.sleep(.1)
        self.assertIn("error", self.call("turn", confirm=True, yaw_deg=10))
        self.assertEqual((self.mode_requests, self.frames()), ([], []))


class WaistHoldTest(WaistRobotFixture):
    """turn with keep: hold without a time limit, relative turns, center."""

    def setUp(self):
        super().setUp()
        self.assertEqual(self.call("start")["state"], "ready")

    def reported(self, reply, status, timeout=15):
        self.assertTrue(reply.get("accepted"), reply)
        path, body = self.callbacks.get(timeout=timeout)
        self.assertEqual(path, "/api/acp/complete")
        self.assertEqual((body["action_id"], body["tool"], body["status"]), (reply["action_id"], "waist", status))
        return body

    def hold(self, yaw_deg=20):
        reply = self.call("turn", confirm=True, keep=True, yaw_deg=yaw_deg, duration_s=.5)
        self.reported(reply, "completed")
        status = self.call("status")
        self.assertEqual((status["state"], status["busy"], status["held"]), ("held", True, True), status)
        self.assertEqual(status["target_yaw_deg"], yaw_deg)
        self.assertEqual(self.mode, CUSTOM)
        return status

    def yaw(self):
        return [frame["waist_yaw_joint"] for _, frame, _ in self.frames()]

    def test_held_pose_keeps_streaming_turns_relatively_and_centers(self):
        self.hold(20)
        count = len(self.frames())
        self.wait(lambda: len(self.frames()) >= count + 30, timeout=2)  # still 100 Hz while held
        self.assertAlmostEqual(self.yaw()[-1], math.radians(20))

        more = self.call("turn", confirm=True, yaw_deg=10, duration_s=.5)
        self.reported(more, "completed")
        status = self.call("status")
        self.assertEqual((status["state"], status["target_yaw_deg"]), ("held", 30.0))
        self.assertAlmostEqual(status["measured_yaw_deg"], 30, delta=.5)

        back = self.call("turn", confirm=True, yaw_deg=-45, roll_deg=-3, duration_s=.5)
        self.reported(back, "completed")
        status = self.call("status")
        self.assertEqual((status["target_yaw_deg"], status["target_roll_deg"]), (-15.0, -3.0))

        refused = self.call("turn", confirm=True, yaw_deg=-50)
        self.assertIn("累计", refused["error"])
        self.assertNotIn("action_id", refused)
        self.assertEqual(self.call("status")["state"], "held")
        self.assertIn("center 回正", self.call("move", card="loco", vx=.25)["error"])

        center = self.call("center")
        center_body = self.reported(center, "completed")
        self.assertEqual(center_body["result"]["action"], "center")
        self.wait(lambda: not self.call("status")["busy"])
        status = self.call("status")
        self.assertEqual(status["state"], "completed", status)
        self.assertTrue(status["centered"])
        self.assertEqual(self.mode_requests, [WALK, CUSTOM, WALK])
        self.assertEqual(self.mode, WALK)
        yaw = self.yaw()
        self.assertAlmostEqual(yaw[-1], STAND["waist_yaw_joint"])
        self.assert_smooth_all(yaw)
        roll = [frame["waist_roll_joint"] for _, frame, _ in self.frames()]
        self.assertAlmostEqual(roll[-1], STAND["waist_roll_joint"])
        self.assertTrue(self.callbacks.empty())
        self.assertEqual(self.velocity, [])

    def assert_smooth_all(self, angles):
        steps = [abs(b - a) * waist.RATE_HZ for a, b in zip(angles, angles[1:])]
        self.assertLess(max(steps), waist.MAX_SPEED_RAD_S * 1.3)

    def test_center_and_relative_turns_need_a_held_pose(self):
        reply = self.call("center")
        self.assertFalse(reply["accepted"])
        self.assertNotIn("action_id", reply)
        self.assertEqual((self.mode_requests, self.frames()), ([], []))

    def test_stop_move_while_held_returns_and_leaves_custom_upper(self):
        self.hold(-25)
        self.assertEqual(self.call("stop_move")["state"], "stopping")
        self.wait(lambda: not self.call("status")["busy"])
        self.assertEqual(self.call("status")["state"], "stopped")
        self.assertEqual(self.mode, WALK)
        self.assertAlmostEqual(self.yaw()[-1], STAND["waist_yaw_joint"])
        self.assertTrue(self.callbacks.empty())

    def test_keep_arrival_with_stale_joints_reports_no_angles(self):
        reply = self.call("turn", confirm=True, keep=True, yaw_deg=20, duration_s=2)
        self.wait(lambda: self.call("status")["state"] == "turning")
        self.publish_joints = False
        time.sleep(waist.JOINT_FRESH_S + .2)
        result = self.reported(reply, "completed")["result"]
        self.assertTrue(result["held"])
        self.assertIsNone(result["measured_yaw_deg"])
        self.assertIsNone(result["measured_roll_deg"])
        self.assertEqual(result["measurement_note"], f"关节状态超过 {waist.JOINT_FRESH_S} s 未更新，未能读到实测角度")

        self.publish_joints = True
        more = self.call("turn", confirm=True, yaw_deg=10, duration_s=.5)
        result = self.reported(more, "completed")["result"]
        self.assertAlmostEqual(result["measured_yaw_deg"], 30, delta=.5)
        self.assertNotIn("measurement_note", result)
        self.assertNotIn("measurement_note", self.call("status"))
        self.reported(self.call("center"), "completed")

    def test_stop_during_a_relative_turn_with_stale_joints_reports_no_angles(self):
        self.hold(10)
        more = self.call("turn", confirm=True, yaw_deg=40, duration_s=4)
        self.wait(lambda: self.call("status")["state"] == "turning")
        self.publish_joints = False
        time.sleep(waist.JOINT_FRESH_S + .2)
        self.assertEqual(self.call("stop_move")["state"], "stopping")
        result = self.reported(more, "cancelled")["result"]
        self.assertFalse(result["transition_completed"])
        self.assertIsNone(result["measured_yaw_deg"])
        self.assertIsNone(result["measured_roll_deg"])
        self.assertEqual(result["measurement_note"], "停止时关节状态过期或不完整，未能读到实测角度")
        self.wait(lambda: not self.call("status")["busy"])
        self.assertEqual(self.mode, WALK)

    def test_stop_during_a_relative_turn_cancels_it_and_returns(self):
        self.hold(10)
        more = self.call("turn", confirm=True, yaw_deg=40, duration_s=4)
        self.wait(lambda: self.call("status")["state"] == "turning")
        count = len(self.frames())
        self.wait(lambda: len(self.frames()) >= count + 20, timeout=3)
        self.call("stop_move")
        body = self.reported(more, "cancelled")
        self.assertFalse(body["result"]["transition_completed"])
        self.wait(lambda: not self.call("status")["busy"])
        self.assertEqual(self.mode, WALK)
        self.assertAlmostEqual(self.yaw()[-1], STAND["waist_yaw_joint"])

    def test_center_during_a_relative_turn_completes_center_and_cancels_the_turn(self):
        self.hold(10)
        more = self.call("turn", confirm=True, yaw_deg=40, duration_s=4)
        self.wait(lambda: self.call("status")["state"] == "turning")
        count = len(self.frames())
        self.wait(lambda: len(self.frames()) >= count + 20, timeout=3)
        center = self.call("center")
        self.reported(more, "cancelled")
        self.reported(center, "completed")
        self.assertEqual(self.mode, WALK)
        self.assertAlmostEqual(self.yaw()[-1], STAND["waist_yaw_joint"])

    def test_disabling_the_card_while_held_returns(self):
        self.hold(15)
        self.assertEqual(self.call("stop")["state"], "idle")
        self.wait(lambda: not self.call("status")["busy"])
        self.assertEqual(self.mode, WALK)
        self.assertAlmostEqual(self.yaw()[-1], STAND["waist_yaw_joint"])

    def test_mode_taken_away_while_held_stops_without_fighting(self):
        self.hold(30)
        self.mode = "DAMPING_DEFAULT"
        self.wait(lambda: not self.call("status")["busy"])
        status = self.call("status")
        self.assertEqual(status["state"], "failed")
        self.assertNotIn("held", status)
        self.assertNotIn("target_yaw_deg", status)
        self.assertNotIn("target_roll_deg", status)
        self.assertIn("DAMPING_DEFAULT", status["message"])
        count = len(self.frames())
        time.sleep(.4)
        self.assertEqual(len(self.frames()), count)
        self.assertEqual(self.mode_requests, [WALK, CUSTOM])

    def test_shutdown_while_held_returns_within_the_shutdown_budget(self):
        self.hold(40)
        began = time.monotonic()
        self.bundle.stop_all()
        self.assertLess(time.monotonic() - began, SHUTDOWN_BUDGET_S)
        self.assertEqual(self.mode, WALK)
        self.assertAlmostEqual(self.yaw()[-1], STAND["waist_yaw_joint"])


if __name__ == "__main__":
    unittest.main()
