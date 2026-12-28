"""base_move: bounds, vendor Nav2 goals, completion, cancel and chassis sharing."""
import json
import math
import re
import sys
import threading
import time
import unittest
from pathlib import Path
from types import ModuleType, SimpleNamespace
from unittest.mock import patch

import yaml

DRIVER = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(DRIVER))
sys.path.insert(0, str(DRIVER.parents[1]))

import base_move  # noqa: E402
from common import vendor_runtime  # noqa: E402


class Future:
    def __init__(self, value=None, done=False):
        self.value, self.done, self.callbacks = value, done, []

    def add_done_callback(self, cb):
        self.callbacks.append(cb) if not self.done else cb(self)

    def set(self, value):
        self.value, self.done = value, True
        for cb in self.callbacks:
            cb(self)

    def result(self):
        return self.value

    def exception(self):
        return None


class Handle:
    def __init__(self, accepted=True):
        self.accepted = accepted
        self.result_future = Future()
        self.cancels = 0

    def get_result_async(self):
        return self.result_future

    def cancel_goal_async(self):
        self.cancels += 1
        return Future(SimpleNamespace(goals_canceling=[1]), done=True)


class Client:
    def __init__(self, node, msg, name, callback_group=None):
        self.msg, self.name, self.sent, self.ready = msg, name, [], True

    def wait_for_server(self, timeout_sec):
        return self.ready

    def send_goal_async(self, goal, feedback_callback=None):
        future = Future()
        self.sent.append((goal, feedback_callback, future))
        return future

    def destroy(self):
        pass


class Service:
    def __init__(self, response):
        self.response = response

    def wait_for_service(self, timeout_sec):
        return True

    def call_async(self, request):
        return Future(self.response, done=True)


def _goal_type(name):
    class Goal:
        def __init__(self):
            self.target = SimpleNamespace(x=0.0, y=0.0, z=0.0)
            self.speed = 0.0
            self.target_yaw = 0.0
            self.time_allowance = None
    return type(name, (), {"Goal": Goal})


def fake_ros(spin_speed=0.5, active=True):
    nav2 = ModuleType("nav2_msgs.action")
    for name in ("DriveOnHeading", "BackUp", "Spin"):
        setattr(nav2, name, _goal_type(name))
    state = SimpleNamespace(current_state=SimpleNamespace(id=3 if active else 2,
                                                          label="active" if active else "inactive"))
    param = SimpleNamespace(values=[SimpleNamespace(type=3, double_value=spin_speed)])

    class Node:
        def __init__(self, name):
            self.timers = []

        def create_client(self, kind, name, callback_group=None):
            return Service(state if name.endswith("get_state") else param)

        def create_subscription(self, kind, topic, cb, qos, callback_group=None):
            self.subscriptions = {**getattr(self, "subscriptions", {}), topic: cb}

        def create_timer(self, period, cb, callback_group=None):
            self.timers.append(cb)

        def destroy_node(self):
            pass

    modules = {
        "rclpy": ModuleType("rclpy"),
        "rclpy.action": SimpleNamespace(ActionClient=Client),
        "rclpy.node": SimpleNamespace(Node=Node),
        "rclpy.callback_groups": SimpleNamespace(ReentrantCallbackGroup=lambda: None),
        "rclpy.qos": SimpleNamespace(QoSProfile=lambda depth: depth),
        "geometry_msgs": ModuleType("geometry_msgs"),
        "geometry_msgs.msg": SimpleNamespace(PolygonStamped=object),
        "nav2_msgs": ModuleType("nav2_msgs"),
        "nav2_msgs.msg": SimpleNamespace(Costmap=object),
        "nav2_msgs.action": nav2,
        "builtin_interfaces": ModuleType("builtin_interfaces"),
        "builtin_interfaces.msg": SimpleNamespace(Duration=lambda sec, nanosec: (sec, nanosec)),
        "lifecycle_msgs": ModuleType("lifecycle_msgs"),
        "lifecycle_msgs.msg": SimpleNamespace(State=SimpleNamespace(PRIMARY_STATE_ACTIVE=3)),
        "lifecycle_msgs.srv": SimpleNamespace(GetState=SimpleNamespace(Request=lambda: None)),
        "rcl_interfaces": ModuleType("rcl_interfaces"),
        "rcl_interfaces.srv": SimpleNamespace(GetParameters=SimpleNamespace(
            Request=lambda: SimpleNamespace(names=[]))),
    }
    return patch.dict(sys.modules, modules)


def odom(x=0.0, y=0.0, yaw=0.0):
    q = SimpleNamespace(x=0.0, y=0.0, z=math.sin(yaw / 2), w=math.cos(yaw / 2))
    return SimpleNamespace(header=SimpleNamespace(frame_id="odom"), pose=SimpleNamespace(pose=SimpleNamespace(
        position=SimpleNamespace(x=x, y=y), orientation=q)))


def costmap(lethal=(), unknown=(), size=80, res=0.05, frame="odom"):
    """A 4 m x 4 m local costmap centred on the origin; cells given as (x, y) metres."""
    data = [0] * (size * size)
    half = size * res / 2
    for cells, cost in ((lethal, 254), (unknown, 255)):
        for x, y in cells:
            data[math.floor((y + half) / res) * size + math.floor((x + half) / res)] = cost
    return SimpleNamespace(header=SimpleNamespace(frame_id=frame), data=data, metadata=SimpleNamespace(
        resolution=res, size_x=size, size_y=size,
        origin=SimpleNamespace(position=SimpleNamespace(x=-half, y=-half))))


def footprint(x=0.0, y=0.0, yaw=0.0, frame="odom"):
    """The 0.45 m x 0.65 m vendor rectangle at a pose."""
    c, s = math.cos(yaw), math.sin(yaw)
    points = [SimpleNamespace(x=x + a * c - b * s, y=y + a * s + b * c)
              for a, b in ((0.225, 0.325), (0.225, -0.325), (-0.225, -0.325), (-0.225, 0.325))]
    return SimpleNamespace(header=SimpleNamespace(frame_id=frame), polygon=SimpleNamespace(points=points))


class Twist:
    def __init__(self):
        self.linear = SimpleNamespace(x=0.0, y=0.0, z=0.0)
        self.angular = SimpleNamespace(x=0.0, y=0.0, z=0.0)


class Publisher:
    def __init__(self):
        self.sent, self.sideways, self.matched = [], [], True

    def publish(self, msg):
        self.sent.append((msg.linear.x, msg.angular.z))
        self.sideways.append(msg.linear.y)

    def get_subscription_count(self):
        return 1 if self.matched else 0


class FakeDevice:
    def __init__(self):
        self._cfg = {"plugins": {"base_drive": {"max_linear_mps": 0.5, "max_angular_deg_s": 45.0,
                                                "stop_repetitions": 5}}}
        self._drive_pub = Publisher()
        self.servo_ready = True
        self.prepared = 0
        self._base_gate = threading.RLock()
        self._base_servo = None
        self.odom = odom()
        self.odom_time = time.monotonic()
        self.checked = []
        self.ready = True

    def _get(self, key):
        assert key == "odom"
        return self.odom, self.odom_time

    def _wait_future(self, future, timeout_s):
        return future.result()

    def _ensure_motion_ready(self):
        if not self.ready:
            raise RuntimeError("motion rejected: fresh joint and hardware state are required")

    def _require_controller(self, name):
        assert name == "movebase3_drive_controller"

    def base_check_non_servo_available(self, owner):
        pass

    def base_check_available(self, owner):
        self.checked.append(owner)

    def servo_prepare(self, dry_run=False):
        if not self.servo_ready:
            raise RuntimeError("controller movebase3_drive_controller is 'inactive', expected 'active'")
        self.prepared += 1

    def servo_publish(self, values):
        """Like device.servo_publish: nonzero output needs ready state and a subscriber."""
        matched = self._drive_pub.get_subscription_count() > 0
        if any(values):
            self._ensure_motion_ready()
            if not matched:
                raise RuntimeError("base command subscriber disappeared or device is closing")
        msg = Twist()
        msg.linear.x, msg.linear.y, msg.angular.z = values[0], values[1], values[5]
        self._drive_pub.publish(msg)
        return matched


def config():
    return yaml.safe_load((DRIVER / "config.yaml").read_text())["plugins"]["base_move"]


class BaseMoveTest(unittest.TestCase):
    def setUp(self):
        self.device = FakeDevice()
        self.notes = []
        self.executor = SimpleNamespace(add_node=lambda n: None, remove_node=lambda n: None)
        self.card = base_move.BaseMovePlugin(self.device, config(), self.executor,
                                             notify=lambda *a: self.notes.append(a))
        # Settle in the calling thread; each tick delivers a fresh /odom sample.
        self.card._spawn = lambda fn: fn()
        # The MCP runtime calls response_sent for each marked string once the
        # reply went out (test_the_mcp_handler_releases_the_completion runs the real handler).
        dispatch = self.card.dispatch

        def dispatched(action, args):
            reply = dispatch(action, args)
            for value in vendor_runtime.marked_strings(reply):
                self.card.response_sent(value)
            return reply
        self.card.dispatch = dispatched
        self.coast = []
        self.card._sleep = self._tick
        self.plant = None  # set to a lag queue to simulate the base under /cmd_vel
        self.seen = 0

    def _tick(self, _seconds):
        hook = self.coast.pop(0) if self.coast else None
        if callable(hook):
            hook()
        elif hook is not None:
            self.device.odom = hook
        if self.plant is not None:
            self._drive_plant()
        self.device.odom_time += base_move.SETTLE_TICK_S

    def _drive_plant(self):
        """Base follows /cmd_vel 0.35 s late, as measured on Panther, and stops without commands."""
        sent = self.device._drive_pub.sent
        command = sent[-1] if len(sent) > self.seen else (0.0, 0.0)
        self.seen = len(sent)
        self.plant.append(command)
        vx, wz = self.plant.pop(0)
        x, y, yaw = base_move.BaseMovePlugin._pose(self.device.odom)
        dt = base_move.SETTLE_TICK_S
        self.device.odom = odom(x + vx * math.cos(yaw) * dt, y + vx * math.sin(yaw) * dt, yaw + wz * dt)

    def finish_at(self, kind, pose, status=4, **dispatch):
        """Run one goal to Nav2's terminal status with the base left at ``pose``."""
        with fake_ros(spin_speed=1.0):
            action = "rotate" if kind == "spin" else "move_by"
            r = self.card.dispatch(action, dispatch)
            self.assertEqual(r["state"], "accepted", r)
            handle = Handle()
            self.sent(kind)[-1][2].set(handle)
            self.device.odom = pose
            self.plant = [(0.0, 0.0)] * 7
            handle.result_future.set(SimpleNamespace(status=status))
        (_id, status, result, _tool), = self.notes
        return status, result

    def sent(self, kind):
        return self.card.clients[kind].sent

    def test_card_stays_off_and_unlisted_until_validated_on_the_robot(self):
        self.assertFalse(config()["enabled"])
        self.assertNotIn("base_move", (DRIVER / "driver.yaml").read_text())
        self.assertIn("base_move.py", (DRIVER / "Dockerfile").read_text())

    def test_schema_bounds_completion_and_hooks(self):
        schema = self.card.get_tool()["inputSchema"]
        self.assertEqual(schema["properties"]["action"]["enum"],
                         ["start", "info", "move_by", "strafe", "rotate", "cancel", "stop"])
        self.assertEqual(schema["properties"]["distance_m"]["maximum"], 2.0)
        self.assertEqual(schema["properties"]["speed_mps"]["maximum"], 0.3)
        self.assertEqual(schema["x-resource"], "base")
        self.assertEqual(schema["x-completion"]["actions"], ["move_by", "strafe", "rotate"])
        self.assertEqual(schema["x-hooks"]["on_interrupt_motion"], {"action": "cancel"})
        self.assertEqual(schema["x-action-params"]["move_by"]["params"], ["distance_m", "speed_mps"])
        text = json.dumps(self.card.get_tool(), ensure_ascii=False)
        self.assertIsNone(re.search(r"[一-鿿]", text))
        self.assertNotIn("confirm", text)

    def test_speed_never_exceeds_base_drive_caps(self):
        self.device._cfg["plugins"]["base_drive"]["max_linear_mps"] = 0.2
        card = base_move.BaseMovePlugin(self.device, {**config(), "max_speed_mps": 0.4}, self.executor)
        self.assertEqual(card.max_speed, 0.2)
        self.assertEqual(card.default_speed, 0.15)

    def test_forward_uses_drive_on_heading_and_backward_uses_backup(self):
        with fake_ros():
            r = self.card.dispatch("move_by", {"distance_m": 0.5, "speed_mps": 0.25})
            self.assertEqual(r["state"], "accepted", r)
            self.assertEqual(r["vendor_action"], "drive_on_heading")
            goal = self.sent("drive_on_heading")[0][0]
            # Nav2 gets the target less the coast: 0.25 m/s x 0.34 s.
            self.assertEqual((goal.target.y, goal.speed), (0.0, 0.25))
            self.assertAlmostEqual(goal.target.x, 0.5 - 0.085)
            # 0.5 m / 0.25 m/s * 2 + 5 s
            self.assertEqual(goal.time_allowance, (9, 0))
            self.assertEqual(self.device.checked, ["base_move"])
            self.card.cancel()
            self.card.goal = None
            r = self.card.dispatch("move_by", {"distance_m": -0.3})
            self.assertEqual(r["vendor_action"], "backup")
            goal = self.sent("backup")[0][0]
            self.assertEqual(goal.speed, 0.15)
            self.assertAlmostEqual(goal.target.x, -0.3 + 0.051)

    def test_out_of_bounds_and_bad_inputs_are_rejected_before_any_goal(self):
        with fake_ros():
            for args in ({"distance_m": 2.5}, {"distance_m": 0.01}, {"distance_m": 0.5, "speed_mps": 0.4},
                         {"distance_m": True}, {"distance_m": float("nan")}, {}):
                r = self.card.dispatch("move_by", args)
                self.assertEqual(r["state"], "error", args)
            self.assertEqual(self.card.dispatch("rotate", {"angle_deg": 400})["state"], "error")
            self.assertEqual(self.card.dispatch("move_by", {"distance_m": 2.0, "speed_mps": 0.05})["state"],
                             "error")  # would need 85 s > max_time_s
            self.assertEqual(self.card.clients, {})

    def test_stale_odometry_or_unready_robot_refuses_motion(self):
        with fake_ros():
            self.device.odom_time = time.monotonic() - 5
            self.assertIn("/odom", self.card.dispatch("move_by", {"distance_m": 0.5})["error"])
            self.device.odom_time = time.monotonic()
            self.device.ready = False
            self.assertIn("hardware state", self.card.dispatch("move_by", {"distance_m": 0.5})["error"])
            self.assertEqual(self.sent("drive_on_heading"), [])

    def test_inactive_behavior_server_is_reported(self):
        with fake_ros(active=False):
            r = self.card.dispatch("start", {})
        self.assertEqual(r["state"], "error")
        self.assertIn("inactive", r["error"])

    def test_rotate_reads_vendor_spin_speed_and_refuses_above_cap(self):
        with fake_ros(spin_speed=1.2):  # 68.8 deg/s > 60
            r = self.card.dispatch("rotate", {"angle_deg": 90})
        self.assertEqual(r["state"], "error")
        self.assertIn("exceeds", r["error"])
        self.card.stop()
        # Robot value (1.0 rad/s = 57.3 deg/s) is allowed although base_drive caps manual turns at 45.
        with fake_ros(spin_speed=1.0):
            r = self.card.dispatch("rotate", {"angle_deg": -90})
            self.assertEqual(r["state"], "accepted", r)
            goal = self.sent("spin")[0][0]
            # 1.0 rad/s x 0.40 s of coast taken off: Nav2 turns 67.1 deg.
            self.assertAlmostEqual(goal.target_yaw, -math.pi / 2 + 0.4)
            # (pi/2 / 1.0) * 2 + 5 = 8.14 s
            self.assertEqual(goal.time_allowance[0], 8)
            self.assertAlmostEqual(self.card.info()["spin_speed_deg_s"], 57.296)

    def test_spin_cap_can_be_lowered_in_config(self):
        card = base_move.BaseMovePlugin(self.device, dict(config(), max_spin_deg_s=45.0), self.executor,
                                        notify=lambda *a: self.notes.append(a))
        with fake_ros(spin_speed=1.0):
            r = card.dispatch("rotate", {"angle_deg": 90})
        self.assertEqual(r["state"], "error")
        self.assertIn("45 deg/s", r["error"])
        card.stop()

    def test_success_reports_nav2_and_odometry_distance(self):
        with fake_ros():
            r = self.card.dispatch("move_by", {"distance_m": 0.5})
            _goal, feedback, future = self.sent("drive_on_heading")[0]
            handle = Handle()
            future.set(handle)
            self.assertEqual(self.card.info()["state"], "moving")
            feedback(SimpleNamespace(feedback=SimpleNamespace(distance_traveled=0.497)))
            self.device.odom = odom(x=0.49, y=0.02)
            handle.result_future.set(SimpleNamespace(status=4))
        (action_id, status, result, tool), = self.notes
        self.assertEqual((action_id, status, tool), (r["action_id"], "completed", "base_move"))
        self.assertEqual(result["nav2_distance_m"], 0.497)
        self.assertEqual(result["odom_distance_m"], 0.49)
        self.assertEqual(result["odom_lateral_m"], 0.02)
        self.assertIsNone(self.card.goal)
        self.assertEqual(self.card.info()["last_result"]["status"], "completed")

    def test_abort_is_an_error_with_the_measured_distance(self):
        with fake_ros():
            self.card.dispatch("move_by", {"distance_m": 1.0})
            _goal, _fb, future = self.sent("drive_on_heading")[0]
            handle = Handle()
            future.set(handle)
            self.device.odom = odom(x=0.31)
            handle.result_future.set(SimpleNamespace(status=6))
        (_id, status, result, _tool), = self.notes
        self.assertEqual(status, "error")
        self.assertIn("obstacle", result["message"])
        self.assertEqual(result["odom_distance_m"], 0.31)

    def test_result_waits_until_the_base_stops_and_reports_that_pose(self):
        # Measured on Panther: the base coasts about 5 cm after Nav2 succeeds.
        held = []
        self.card.trim_enabled = False
        self.coast = [lambda: held.append((self.card.goal or {}).get("state")),
                      odom(x=0.53), odom(x=0.55)]
        with fake_ros():
            self.card.dispatch("move_by", {"distance_m": 0.5})
            _goal, feedback, future = self.sent("drive_on_heading")[0]
            handle = Handle()
            future.set(handle)
            feedback(SimpleNamespace(feedback=SimpleNamespace(distance_traveled=0.5)))
            self.device.odom = odom(x=0.50)
            handle.result_future.set(SimpleNamespace(status=4))
        self.assertEqual(held, ["settling"])  # chassis still owned while coasting
        (_id, status, result, _tool), = self.notes
        self.assertEqual(status, "completed")
        self.assertEqual(result["nav2_distance_m"], 0.5)
        self.assertEqual(result["odom_distance_m"], 0.55)
        self.assertTrue(result["settled"])
        self.assertIsNone(self.card.goal)

    def test_settling_gives_up_after_settle_timeout(self):
        ticks = math.ceil(self.card.settle_timeout / base_move.SETTLE_TICK_S)
        self.coast = [odom(yaw=math.radians(2 * i)) for i in range(1, ticks + 2)]  # 40 deg/s
        with fake_ros():
            self.card.dispatch("rotate", {"angle_deg": 90})
            handle = Handle()
            self.sent("spin")[0][2].set(handle)
            handle.result_future.set(SimpleNamespace(status=4))
        (_id, status, result, _tool), = self.notes
        self.assertEqual(status, "completed")
        self.assertFalse(result["settled"])

    def test_cancel_while_settling_reports_cancelled_without_a_correction(self):
        for disable_trim, still in ((True, True), (False, False)):
            self.notes.clear()
            self.card.goal = None
            self.card.trim_enabled = not disable_trim
            answers = []
            if still:
                self.coast = [lambda: answers.append(self.card.dispatch("cancel", {}))]
            else:
                # The base never settles within settle_timeout_s; cancel comes meanwhile.
                self.card._wait_still = lambda: (answers.append(self.card.dispatch("cancel", {})), False)[1]
            with fake_ros():
                r = self.card.dispatch("move_by", {"distance_m": 0.5})
                handle = Handle()
                self.sent("drive_on_heading")[-1][2].set(handle)
                handle.result_future.set(SimpleNamespace(status=4))
            self.assertEqual([a["state"] for a in answers], ["settling"])
            self.assertEqual(self.notes[0][1], "cancelled", (disable_trim, still))
            self.assertEqual(self.notes[0][2]["message"], "cancelled while settling")
            self.assertEqual(handle.cancels, 0)
            self.assertNotIn("fine_correction", self.notes[0][2])
            self.assertEqual(self.device._drive_pub.sent, [])
            self.assertEqual(self.notes[0][0], r["action_id"])

    def test_busy_relative_move_rejected_before_pausing_servo(self):
        paused = []
        self.device._base_servo = SimpleNamespace(pause_for_explicit_command=lambda: paused.append(1))

        def check_owner(owner):
            self.assertEqual(owner, "base_move")
            raise RuntimeError("loco_relative_move owns the chassis")

        self.device.base_check_non_servo_available = check_owner
        with fake_ros():
            result = self.card.dispatch("move_by", {"distance_m": 0.5})
        self.assertIn("loco_relative_move owns the chassis", result["error"])
        self.assertEqual(paused, [])
        self.assertEqual(self.sent("drive_on_heading"), [])

    def test_second_move_fails_before_pausing_base_servo(self):
        paused = []
        self.device._base_servo = SimpleNamespace(pause_for_explicit_command=lambda: paused.append(1))
        with fake_ros():
            self.card.dispatch("move_by", {"distance_m": 0.5})
            self.assertEqual(paused, [1])
            r = self.card.dispatch("move_by", {"distance_m": 0.5})
        self.assertIn("already active", r["error"])
        self.assertEqual(paused, [1])

    def test_cancel_while_settling_leaves_nav2_alone(self):
        answers = []
        self.coast = [lambda: answers.append(self.card.dispatch("cancel", {}))]
        with fake_ros():
            r = self.card.dispatch("move_by", {"distance_m": 0.5})
            handle = Handle()
            self.sent("drive_on_heading")[0][2].set(handle)
            handle.result_future.set(SimpleNamespace(status=6))
        self.assertEqual(answers, [{"state": "settling", "action_id": r["action_id"]}])
        self.assertEqual(handle.cancels, 0)
        self.assertEqual(self.notes[0][1], "error")

    def test_fine_correction_turns_back_a_spin_overshoot(self):
        # Measured 2026-12-17: -90 deg asked, the base stopped at -113.6 deg.
        held = []
        self.coast = [None] * 10 + [lambda: held.append(self.card.goal["state"])]
        status, result = self.finish_at("spin", odom(yaw=math.radians(-113.6)), angle_deg=-90)
        self.assertEqual(status, "completed")
        trim = result["fine_correction"]
        self.assertEqual((trim["reason"], trim["passes"]), ("within_tolerance", 1))
        self.assertLessEqual(abs(trim["error_deg"]), 1.5)
        self.assertAlmostEqual(result["odom_turn_deg"], -90, delta=1.5)
        self.assertTrue(result["settled"])
        self.assertEqual(held, ["trimming"])
        sent = self.device._drive_pub.sent
        turning = [wz for _vx, wz in sent if wz]
        self.assertTrue(turning)
        self.assertTrue(all(wz == math.radians(8.0) for wz in turning))  # left, back toward -90
        self.assertEqual(sent[-5:], [(0.0, 0.0)] * 5)
        self.assertTrue(all(vx == 0.0 for vx, _wz in sent))

    def test_fine_correction_backs_out_a_forward_coast(self):
        status, result = self.finish_at("drive_on_heading", odom(x=0.341), distance_m=0.3)
        self.assertEqual(status, "completed")
        self.assertEqual(result["fine_correction"]["reason"], "within_tolerance")
        self.assertIs(result["fine_correction"]["stop_confirmed"], True)
        self.assertAlmostEqual(result["odom_distance_m"], 0.3, delta=0.01)
        moving = [vx for vx, _wz in self.device._drive_pub.sent if vx]
        self.assertTrue(moving and all(vx == -0.03 for vx in moving))

    def test_fine_correction_backup_overshoot_creeps_forward(self):
        status, result = self.finish_at("backup", odom(x=-0.35), distance_m=-0.3)
        self.assertEqual(status, "completed")
        self.assertAlmostEqual(result["odom_distance_m"], -0.3, delta=0.01)
        moving = [vx for vx, _wz in self.device._drive_pub.sent if vx]
        self.assertTrue(moving and all(vx == 0.03 for vx in moving))

    def test_coast_lead_only_for_targets_at_least_twice_the_lead(self):
        with fake_ros(spin_speed=1.0):
            for args, kind, expected in (({"distance_m": 0.08}, "drive_on_heading", 0.08),  # lead 0.051
                                         ({"distance_m": 0.11}, "drive_on_heading", 0.11 - 0.051)):
                self.card.goal = None
                self.card.dispatch("move_by", args)
                self.assertAlmostEqual(self.sent(kind)[-1][0].target.x, expected)
            self.card.goal = None
            self.card.dispatch("rotate", {"angle_deg": 40})  # lead 22.9 deg
            self.assertAlmostEqual(self.sent("spin")[-1][0].target_yaw, math.radians(40))
            self.card.goal = None
            self.card.trim_enabled = False  # nothing would close the gap
            self.card.dispatch("rotate", {"angle_deg": 90})
            self.assertAlmostEqual(self.sent("spin")[-1][0].target_yaw, math.pi / 2)

    def test_fine_correction_closes_a_shortfall_within_the_lead(self):
        # Nav2 drove 0.249 m of a 0.3 m move and the base coasted to 0.27 m.
        status, result = self.finish_at("drive_on_heading", odom(x=0.27), distance_m=0.3)
        self.assertEqual(status, "completed")
        self.assertEqual(result["fine_correction"]["reason"], "within_tolerance")
        self.assertAlmostEqual(result["odom_distance_m"], 0.3, delta=0.01)
        self.assertEqual(result["nav2_lead_m"], 0.051)
        moving = [vx for vx, _wz in self.device._drive_pub.sent if vx]
        self.assertTrue(moving and all(vx == 0.03 for vx in moving))

    def test_fine_correction_turns_on_a_spin_short_of_the_target(self):
        status, result = self.finish_at("spin", odom(yaw=math.radians(-80)), angle_deg=-90)
        self.assertEqual(status, "completed")
        self.assertAlmostEqual(result["odom_turn_deg"], -90, delta=1.5)
        self.assertEqual(result["nav2_lead_deg"], 22.918)
        turning = [wz for _vx, wz in self.device._drive_pub.sent if wz]
        self.assertTrue(turning and all(wz == -math.radians(8.0) for wz in turning))

    def test_fine_correction_never_extends_a_move_past_the_lead(self):
        for pose, reason in ((odom(x=0.23), "short_of_target"), (odom(x=0.305), "within_tolerance"),
                             (odom(x=0.5), "overshoot_too_large")):
            self.notes.clear()
            self.card.goal = None
            self.device.odom = odom()
            status, result = self.finish_at("drive_on_heading", pose, distance_m=0.3)
            self.assertEqual((status, result["fine_correction"]["passes"]), ("completed", 0))
            self.assertEqual(result["fine_correction"]["reason"], reason)
        self.assertEqual(self.device._drive_pub.sent, [])

    def test_no_fine_correction_after_abort_or_when_disabled(self):
        status, result = self.finish_at("drive_on_heading", odom(x=0.4), status=6, distance_m=0.3)
        self.assertEqual(status, "error")
        self.assertNotIn("fine_correction", result)
        self.notes.clear()
        self.card.goal = None
        self.card.trim_enabled = False
        self.device.odom = odom()
        status, result = self.finish_at("drive_on_heading", odom(x=0.34), distance_m=0.3)
        self.assertEqual(status, "completed")
        self.assertNotIn("fine_correction", result)
        self.assertEqual(self.device._drive_pub.sent, [])

    def test_cancel_during_fine_correction_stops_and_reports_cancelled(self):
        answers = []
        self.coast = [None] * 12 + [lambda: answers.append(self.card.dispatch("cancel", {}))]
        status, result = self.finish_at("spin", odom(yaw=math.radians(-113.6)), angle_deg=-90)
        self.assertEqual(answers[0]["state"], "trimming")
        self.assertEqual(status, "cancelled")
        self.assertEqual(result["fine_correction"]["reason"], "cancelled")
        self.assertEqual(self.device._drive_pub.sent[-5:], [(0.0, 0.0)] * 5)
        self.assertIsNone(self.card.goal)

    def test_cancel_while_settling_skips_the_correction(self):
        self.coast = [lambda: self.card.dispatch("cancel", {})]
        status, result = self.finish_at("drive_on_heading", odom(x=0.34), distance_m=0.3)
        self.assertEqual((status, result["fine_correction"]["reason"]), ("cancelled", "cancelled"))
        self.assertEqual(self.device._drive_pub.sent, [])

    def test_lost_base_topic_ends_the_correction_with_zeros(self):
        self.coast = [None] * 12 + [lambda: setattr(self.device._drive_pub, "matched", False)]
        status, result = self.finish_at("spin", odom(yaw=math.radians(-113.6)), angle_deg=-90)
        self.assertEqual(status, "completed")
        trim = result["fine_correction"]
        self.assertEqual(trim["reason"], "base_command_refused")
        self.assertIn("subscriber disappeared", trim["detail"])
        self.assertEqual(self.device._drive_pub.sent[-5:], [(0.0, 0.0)] * 5)

    def test_stale_robot_state_mid_creep_ends_the_correction(self):
        self.coast = [None] * 12 + [lambda: setattr(self.device, "ready", False)]
        status, result = self.finish_at("spin", odom(yaw=math.radians(-113.6)), angle_deg=-90)
        self.assertEqual(result["fine_correction"]["reason"], "base_command_refused")
        self.assertIn("fresh joint and hardware state", result["fine_correction"]["detail"])
        self.assertEqual(self.device._drive_pub.sent[-5:], [(0.0, 0.0)] * 5)

    def test_inactive_controller_skips_the_correction(self):
        self.device.servo_ready = False
        status, result = self.finish_at("drive_on_heading", odom(x=0.341), distance_m=0.3)
        self.assertEqual(status, "completed")
        trim = result["fine_correction"]
        self.assertEqual((trim["reason"], trim["passes"]), ("base_not_ready", 1))
        self.assertIn("inactive", trim["detail"])
        self.assertEqual(self.device._drive_pub.sent, [])

    def test_stale_odom_mid_creep_stops_the_creep(self):
        def stall():
            self.card._sleep = lambda _s: None  # /odom stops arriving
            self.device.odom_time -= 1.0
        self.coast = [None] * 12 + [stall]
        status, result = self.finish_at("spin", odom(yaw=math.radians(-113.6)), angle_deg=-90)
        self.assertEqual(result["fine_correction"]["reason"], "odom_unavailable")
        self.assertFalse(result["settled"])
        self.assertEqual(self.device._drive_pub.sent[-5:], [(0.0, 0.0)] * 5)

    def test_failure_during_correction_still_frees_the_chassis(self):
        def broken(values):
            raise OSError("publisher destroyed")
        self.device.servo_publish = broken
        status, result = self.finish_at("spin", odom(yaw=math.radians(-113.6)), angle_deg=-90)
        self.assertEqual(status, "completed")
        self.assertEqual(result["fine_correction"]["reason"], "base_command_refused")
        self.assertIsNone(self.card.goal)
        self.assertEqual(len(self.notes), 1)

    def test_unexpected_settle_error_ends_the_action(self):
        def boom(record):
            raise ValueError("odom message malformed")
        self.card._trim = boom
        status, result = self.finish_at("spin", odom(yaw=math.radians(-113.6)), angle_deg=-90)
        self.assertEqual(status, "error")
        self.assertIn("fine correction failed", result["message"])
        self.assertFalse(result["settled"])
        self.assertIsNone(self.card.goal)
        self.assertEqual(len(self.notes), 1)

    def test_completion_waits_for_the_mcp_response(self):
        held = []
        self.card._background = held.append
        with fake_ros():
            reply = base_move.BaseMovePlugin.dispatch(self.card, "move_by", {"distance_m": 0.5})
            handle = Handle()
            handle.accepted = False
            self.sent("drive_on_heading")[0][2].set(handle)
        self.assertIsNone(self.card.goal)       # the chassis is free at once
        self.assertEqual(self.notes, [])        # but Core has not seen the action id yet
        self.card.response_sent(reply["action_id"])
        held[0]()
        self.assertEqual([(n[0], n[1]) for n in self.notes], [(reply["action_id"], "error")])
        self.assertEqual(self.card._responses, {})

    def test_the_mcp_handler_releases_the_completion(self):
        import io

        del self.card.dispatch  # the real runtime path, not the setUp shortcut
        held = []
        self.card._background = held.append
        bundle = vendor_runtime.DriverBundle([self.card])
        handler_type = vendor_runtime.make_handler(lambda: bundle, "test", "test-driver")
        handler = handler_type.__new__(handler_type)
        handler.path = "/mcp"
        body = json.dumps({"jsonrpc": "2.0", "id": 1, "method": "tools/call", "params": {
            "name": self.card.get_tool()["name"],
            "arguments": {"action": "move_by", "distance_m": 0.5}}}).encode()
        handler.headers = {"Content-Length": str(len(body))}
        handler.rfile, handler.wfile = io.BytesIO(body), io.BytesIO()
        handler.send_response = handler.send_header = lambda *a, **k: None
        handler.end_headers = lambda: None
        with fake_ros():
            handler.do_POST()
            raw = handler.wfile.getvalue().decode()
            reply = json.loads(json.loads(raw)["result"]["content"][0]["text"])
            self.assertEqual(reply["state"], "accepted")
            self.assertNotIn("response_mark", raw)
            handle = Handle()
            handle.accepted = False
            self.sent("drive_on_heading")[0][2].set(handle)
        # The handler marked the reply as sent, so the completion went out at once.
        self.assertEqual(held, [])
        self.assertEqual([(n[0], n[1]) for n in self.notes], [(reply["action_id"], "error")])

    def test_cancel_before_acceptance_cancels_once_accepted(self):
        with fake_ros():
            self.card.dispatch("move_by", {"distance_m": 0.5})
            self.assertEqual(self.card.dispatch("cancel", {})["state"], "canceling")
            _goal, _fb, future = self.sent("drive_on_heading")[0]
            handle = Handle()
            future.set(handle)
            self.assertEqual(handle.cancels, 1)
            handle.result_future.set(SimpleNamespace(status=5))
        self.assertEqual(self.notes[0][1], "cancelled")
        self.assertEqual(self.card.dispatch("cancel", {}), {"state": "idle"})

    def test_watchdog_cancels_and_reports_timeout(self):
        with fake_ros():
            self.card.dispatch("move_by", {"distance_m": 0.5})
            _goal, _fb, future = self.sent("drive_on_heading")[0]
            handle = Handle()
            future.set(handle)
            self.card.goal["deadline"] = time.monotonic() - 1
            self.card._watchdog()
            self.assertEqual(handle.cancels, 1)
            handle.result_future.set(SimpleNamespace(status=5))
        self.assertEqual(self.notes[0][1], "error")
        self.assertIn("timeout", self.notes[0][2]["message"])

    def test_goal_never_accepted_ends_but_keeps_the_chassis(self):
        with fake_ros():
            self.card.dispatch("move_by", {"distance_m": 0.5})
            _goal, _fb, future = self.sent("drive_on_heading")[0]
            self.card._watchdog()
            self.assertIsNotNone(self.card.goal)  # still within accept_timeout_s
            self.card.goal["accept_deadline"] = time.monotonic() - 1
            self.card._watchdog()
            self.assertIsNone(self.card.goal)
            self.assertEqual(len(self.notes), 1)
            self.assertEqual(self.notes[0][1], "error")
            self.assertIn("did not accept", self.notes[0][2]["message"])
            self.assertIs(self.notes[0][2]["base_stop_confirmed"], False)
            self.assertIs(self.notes[0][2]["chassis_reserved"], True)
            # The action is over but the goal may still reach Nav2: keep the chassis.
            self.assertTrue(self.card.busy)
            self.assertEqual(self.card.info()["state"], "held")
            refused = self.card.dispatch("move_by", {"distance_m": 0.2})
            self.assertEqual(refused["state"], "error")
            self.assertIn("reserved", refused["error"])
            # A late acceptance is cancelled at once; its terminal result frees
            # the chassis and is reported no second time.
            handle = Handle()
            future.set(handle)
            self.assertEqual(handle.cancels, 1)
            self.assertTrue(self.card.busy)
            handle.result_future.set(SimpleNamespace(status=5))
        self.assertFalse(self.card.busy)
        self.assertEqual(len(self.notes), 1)

    def test_a_late_rejection_frees_the_held_chassis(self):
        with fake_ros():
            self.card.dispatch("move_by", {"distance_m": 0.5})
            _goal, _fb, future = self.sent("drive_on_heading")[0]
            self.card.goal["accept_deadline"] = time.monotonic() - 1
            self.card._watchdog()
            self.assertTrue(self.card.busy)
            handle = Handle()
            handle.accepted = False
            future.set(handle)
        self.assertFalse(self.card.busy)
        self.assertEqual(len(self.notes), 1)

    def test_cancel_before_acceptance_still_ends_if_nav2_never_answers(self):
        with fake_ros():
            self.card.dispatch("move_by", {"distance_m": 0.5})
            self.assertEqual(self.card.dispatch("cancel", {})["state"], "canceling")
            self.card.goal["accept_deadline"] = time.monotonic() - 1
            self.card._watchdog()
        self.assertIsNone(self.card.goal)
        self.assertTrue(self.card.busy)
        self.assertEqual(self.notes[0][1], "error")

    def test_no_result_after_timeout_cancel_ends_the_action(self):
        with fake_ros():
            self.card.dispatch("move_by", {"distance_m": 0.5})
            _goal, _fb, future = self.sent("drive_on_heading")[0]
            handle = Handle()
            future.set(handle)
            self.card.goal["deadline"] = time.monotonic() - 1
            self.card._watchdog()
            self.assertEqual(handle.cancels, 1)
            self.assertIsNotNone(self.card.goal)  # waiting for Nav2's result
            self.card.goal["deadline"] = time.monotonic() - self.card.result_grace - 1
            self.card._watchdog()
            self.assertIsNone(self.card.goal)
            self.assertIn("no terminal result", self.notes[0][2]["message"])
            self.assertIs(self.notes[0][2]["base_stop_confirmed"], False)
            # Nav2 may still be driving: the chassis stays reserved, and cancel
            # asks Nav2 again instead of freeing it.
            self.assertTrue(self.card.busy)
            again = self.card.dispatch("cancel", {})
            self.assertEqual(again["state"], "held")
            self.assertEqual(handle.cancels, 2)
            self.assertEqual(self.card.dispatch("stop", {})["state"], "held")
            self.assertIsNotNone(self.card.node)  # the late result still needs the node
            handle.result_future.set(SimpleNamespace(status=5))
        self.assertFalse(self.card.busy)
        self.assertEqual(self.card.info()["state"], "ready")
        self.assertEqual(len(self.notes), 1)

    def test_completion_timeout_covers_the_slowest_terminal_path(self):
        schema_timeout = self.card.get_tool()["inputSchema"]["x-completion"]["timeout"]
        # 60 s allowance + 10 s driver cancel + 10 s result grace + 3 s settle,
        # two fine-correction passes of 8 + 3 + 0.5 s, plus margin.
        self.assertEqual(schema_timeout, 111.0)
        with fake_ros():
            # Longest move the card accepts: allowance exactly max_time_s.
            distance = self.card.max_distance
            speed = distance / ((self.card.max_time - self.card.allowance_margin) / self.card.allowance_factor)
            speed *= 1.0001  # stay just inside max_time_s despite rounding
            r = self.card.dispatch("move_by", {"distance_m": distance, "speed_mps": speed})
            self.assertEqual(r["state"], "accepted", r)
            self.assertAlmostEqual(r["time_allowance_s"], self.card.max_time, places=1)
            record = self.card.goal
            self.sent("drive_on_heading")[0][2].set(Handle())
            # Last moment the watchdog can still be waiting, relative to the start.
            give_up_after = record["deadline"] + self.card.result_grace - record["started"]
        trim = self.card.trim_passes * (self.card.trim_pass_timeout + self.card.settle_timeout + 0.5)
        self.assertLessEqual(give_up_after + self.card.settle_timeout + trim + 0.5, schema_timeout - 1.0)
        # Even when Nav2 never accepts and accept_timeout_s is set very long.
        card = base_move.BaseMovePlugin(self.device, dict(config(), accept_timeout_s=200.0),
                                        self.executor, notify=lambda *a: None)
        self.assertGreater(card.get_tool()["inputSchema"]["x-completion"]["timeout"], 200.0)

    def test_info_checks_nav2_live_once_started(self):
        with fake_ros():
            r = self.card.dispatch("info", {})
            self.assertFalse(r["nav2"]["checked"])
            self.assertIsNone(self.card.node)  # info alone creates no ROS node
            self.card.dispatch("start", {})
            r = self.card.dispatch("info", {})
            self.assertEqual((r["state"], r["nav2"]["ok"]), ("ready", True))
            self.card.clients["spin"].ready = False
            r = self.card.dispatch("info", {})
        self.assertEqual(r["state"], "unavailable")
        self.assertIn("/spin", r["nav2"]["error"])

    def test_stop_cancels_and_releases_the_node(self):
        with fake_ros():
            self.card.dispatch("move_by", {"distance_m": 0.5})
            _goal, _fb, future = self.sent("drive_on_heading")[0]
            handle = Handle()
            future.set(handle)
            timer = threading.Timer(0.1, lambda: handle.result_future.set(SimpleNamespace(status=5)))
            timer.start()
            self.assertEqual(self.card.dispatch("stop", {}), {"state": "idle"})
            # stop returns once the goal is over; the completion is posted on
            # Nav2's result thread right after.
            timer.join(5)
        self.assertIsNone(self.card.node)
        self.assertEqual(self.notes[0][1], "cancelled")


class StrafeTest(unittest.TestCase):
    """Sideways moves: the card's own loop against a simulated base and vendor costmap."""

    def setUp(self):
        BaseMoveTest.setUp(self)
        self.pose = [0.0, 0.0, 0.0]
        self.drift = (0.0, 0.0)      # forward m/s and rad/s the base adds by itself
        self.moving = True
        self.commands = [(0.0, 0.0, 0.0)] * 7  # 0.35 s lag, as measured on Panther
        self.done = 0
        self.at = []                 # (|sideways metres|, hook), run once each
        self.live = True             # keep the vendor topics fresh
        self.map = costmap()

    sent = BaseMoveTest.sent

    def feed(self):
        self.card.guard.on_costmap(self.map)
        self.card.guard.on_footprint(footprint(*self.start))

    def _tick(self, _seconds):
        pub = self.device._drive_pub
        new = len(pub.sent) > self.done
        self.done = len(pub.sent)
        self.commands.append((pub.sent[-1][0], pub.sideways[-1], pub.sent[-1][1]) if new else (0.0,) * 3)
        vx, vy, wz = self.commands.pop(0)
        dt, (x, y, yaw) = base_move.SETTLE_TICK_S, self.pose
        if self.moving and any((vx, vy, wz)):
            vx, wz = vx + self.drift[0], wz + self.drift[1]
            self.pose = [x + (vx * math.cos(yaw) - vy * math.sin(yaw)) * dt,
                         y + (vx * math.sin(yaw) + vy * math.cos(yaw)) * dt, yaw + wz * dt]
        self.device.odom = odom(*self.pose)
        self.device.odom_time += dt
        slid = math.hypot(self.pose[0] - self.start[0], self.pose[1] - self.start[1])
        while self.at and slid >= self.at[0][0]:
            self.at.pop(0)[1]()
        if self.live:
            self.feed()

    def strafe(self, start=(0.0, 0.0, 0.0), **args):
        self.start, self.pose = start, list(start)
        self.device.odom = odom(*start)
        with fake_ros():
            self.card.dispatch("start", {})
            if self.live:
                self.feed()
            # The worker threads run once the reply is out, as on the robot.
            pending = []
            self.card._spawn = pending.append
            reply = self.card.dispatch("strafe", args)
            while pending:
                pending.pop(0)()
            return reply

    def outcome(self):
        (_id, status, result, tool), = self.notes
        self.assertEqual(tool, "base_move")
        self.assertIsNone(self.card.goal)
        self.assertEqual((self.device._drive_pub.sent[-1], self.device._drive_pub.sideways[-1]), ((0.0, 0.0), 0.0))
        return status, result

    def test_strafe_reaches_the_target_on_either_side(self):
        for distance in (0.5, -0.5):
            with self.subTest(distance=distance):
                self.setUp()
                r = self.strafe(distance_m=distance)
                self.assertEqual(r["state"], "accepted", r)
                self.assertNotIn("vendor_action", r)
                status, result = self.outcome()
                self.assertEqual(status, "completed", result)
                self.assertAlmostEqual(result["odom_lateral_m"], distance, delta=0.012)
                self.assertEqual(result["strafe"], {"reason": "done", "stop_confirmed": True})
                self.assertNotIn("nav2_lead_m", result)
                self.assertEqual(max(map(abs, self.device._drive_pub.sideways)), 0.15)
                self.assertFalse(any(self.sent(kind) for kind in self.card.clients))  # no Nav2 goal

    def test_strafe_follows_the_body_axis_at_any_heading(self):
        status, result = self.strafe(start=(0.3, -0.2, 2.0), distance_m=0.4) and self.outcome()
        self.assertEqual(status, "completed", result)
        self.assertAlmostEqual(self.pose[0], 0.3 - 0.4 * math.sin(2.0), delta=0.015)
        self.assertAlmostEqual(self.pose[1], -0.2 + 0.4 * math.cos(2.0), delta=0.015)

    def test_strafe_holds_the_line_and_the_heading(self):
        self.drift = (0.015, math.radians(3.0))
        self.strafe(distance_m=1.0)
        status, result = self.outcome()
        self.assertEqual(status, "completed", result)
        self.assertLess(abs(result["odom_distance_m"]), 0.04)   # 0.10 m uncorrected
        self.assertLess(abs(result["odom_turn_deg"]), 5.0)      # 20 deg uncorrected

    def test_obstacle_beside_the_base_refuses_only_that_side(self):
        self.map = costmap(lethal=[(0.0, 0.425)])
        r = self.strafe(distance_m=0.5)
        self.assertEqual(r["state"], "error")
        self.assertIn("to the left", r["error"])
        self.assertEqual((self.device._drive_pub.sent, self.device.checked, self.notes), ([], [], []))
        self.assertEqual(self.strafe(distance_m=-0.5)["state"], "accepted")
        self.assertEqual(self.outcome()[0], "completed")

    def test_unknown_space_counts_as_an_obstacle(self):
        self.map = costmap(unknown=[(0.1, -0.425)])
        self.assertIn("strafe refused", self.strafe(distance_m=-0.3)["error"])

    def test_an_obstacle_past_the_target_does_not_stop_the_move(self):
        self.map = costmap(lethal=[(0.0, 0.325 + 0.45)])
        self.strafe(distance_m=0.3)
        self.assertEqual(self.outcome()[0], "completed")

    def test_an_obstacle_appearing_on_the_way_stops_the_base_before_it(self):
        def appear():
            self.map = costmap(lethal=[(0.0, 0.825)])  # touched after 0.5 m
        self.at = [(0.3, appear)]
        self.strafe(distance_m=1.0)
        status, result = self.outcome()
        self.assertEqual((status, result["strafe"]["reason"]), ("error", "obstacle"))
        self.assertIn("obstacle", result["message"])
        self.assertLess(result["odom_lateral_m"], 0.45)
        self.assertTrue(result["strafe"]["stop_confirmed"])
        self.assertNotIn("fine_correction", result)

    def test_missing_or_mismatched_costmap_refuses_the_move(self):
        self.live = False
        self.assertIn("no local costmap", self.strafe(distance_m=0.3)["error"])
        self.live, self.map = True, costmap(frame="map")
        self.assertIn("frame 'map'", self.strafe(distance_m=0.3)["error"])
        self.assertEqual(self.device._drive_pub.sent, [])

    def test_a_costmap_that_stops_updating_stops_the_base(self):
        def freeze():
            self.live = False
            self.card.guard._costmap = (self.map, time.monotonic() - 2.0)
        self.at = [(0.1, freeze)]
        self.strafe(distance_m=1.0)
        status, result = self.outcome()
        self.assertEqual((status, result["strafe"]["reason"]), ("error", "costmap_unavailable"))
        self.assertIn("older than", result["strafe"]["detail"])
        self.assertLess(result["odom_lateral_m"], 0.2)

    def test_cancel_stops_the_strafe(self):
        replies = []
        self.at = [(0.1, lambda: replies.append(self.card.dispatch("cancel", {})))]
        self.strafe(distance_m=1.0)
        status, result = self.outcome()
        self.assertEqual(replies[0]["state"], "strafing")
        self.assertEqual((status, result["strafe"]["reason"]), ("cancelled", "cancelled"))
        self.assertLess(result["odom_lateral_m"], 0.2)

    def test_the_watchdog_leaves_a_strafe_alone(self):
        self.at = [(0.1, lambda: self.card._watchdog())]
        self.strafe(distance_m=0.3)
        self.assertEqual(self.outcome()[0], "completed")

    def test_a_blocked_base_is_reported_as_stalled(self):
        self.moving = False
        self.strafe(distance_m=0.5)
        status, result = self.outcome()
        self.assertEqual((status, result["strafe"]["reason"]), ("error", "stalled"))
        self.assertLess(len(self.device._drive_pub.sent) * base_move.SETTLE_TICK_S, 2.5)

    def test_an_unready_controller_ends_the_strafe_without_motion(self):
        self.device.servo_ready = False
        self.assertEqual(self.strafe(distance_m=0.5)["state"], "accepted")
        status, result = self.outcome_without_zeros()
        self.assertEqual((status, result["strafe"]["reason"]), ("error", "base_not_ready"))
        self.assertIn("inactive", result["strafe"]["detail"])

    def outcome_without_zeros(self):
        (_id, status, result, _tool), = self.notes
        self.assertEqual(self.device._drive_pub.sent, [])
        self.assertIsNone(self.card.goal)
        return status, result

    def test_a_refused_command_or_an_unexpected_error_frees_the_chassis(self):
        self.at = [(0.1, lambda: setattr(self.device, "ready", False))]
        self.strafe(distance_m=0.5)
        self.assertEqual(self.outcome()[1]["strafe"]["reason"], "base_command_refused")
        self.setUp()
        def explode(*_a):
            raise RuntimeError("boom")
        self.at = [(0.1, lambda: setattr(self.card.guard, "blocked", explode))]
        self.strafe(distance_m=0.5)
        status, result = self.outcome()
        self.assertEqual((status, result["strafe"]["reason"]), ("error", "failed"))

    def test_strafe_bounds(self):
        for args in ({}, {"distance_m": 0.0}, {"distance_m": 2.1}, {"distance_m": 0.5, "speed_mps": 0.31}):
            self.assertEqual(self.strafe(**args)["state"], "error", args)
        self.assertEqual(self.device._drive_pub.sent, [])


class CostmapGuardTest(unittest.TestCase):
    def test_distance_to_the_collision_and_the_edge_of_the_map(self):
        guard = base_move.CostmapGuard(1.5)
        guard.on_footprint(footprint(0.5, 0.2, 1.0))
        pose = (0.5, 0.2, 1.0)
        outline = guard.outline(pose)
        self.assertAlmostEqual(outline[0][0], 0.225)
        self.assertAlmostEqual(outline[0][1], 0.325)
        guard.on_costmap(costmap())
        self.assertIsNone(guard.blocked(outline, pose, 0.0, 0.5))
        self.assertIsNotNone(guard.blocked(outline, pose, 0.0, 3.0))  # leaves the map
        origin = (0.0, 0.0, 0.0)
        guard.on_costmap(costmap(lethal=[(0.0, -0.325 - 0.225)]))
        self.assertAlmostEqual(guard.blocked(outline, origin, -math.pi / 2, 1.0), 0.2, delta=0.051)
        # A return on the trailing edge does not hold the base there.
        guard.on_costmap(costmap(lethal=[(0.0, 0.33)]))
        self.assertIsNone(guard.blocked(outline, origin, -math.pi / 2, 0.5))


class ChassisSharingTest(unittest.TestCase):
    """device.py: other base cards see base_move as the chassis owner."""

    def setUp(self):
        import importlib.util
        spec = importlib.util.spec_from_file_location("panther_device_for_base_move", DRIVER / "device.py")
        self.module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(self.module)
        device = object.__new__(self.module.PantherDevice)
        device._closed = False
        device._base_servo = device._controlled_spatial = None
        device._drive_stop_request = device._drive_action_id = None
        device._base_gate = threading.RLock()
        device._base_move = SimpleNamespace(busy=True,
                                            cancel=lambda: {"state": "canceling", "action_id": "m"})
        self.device = device

    def test_active_move_blocks_other_base_owners(self):
        for owner in ("loco_relative_move", "base_drive", "base_servo", "controlled_spatial"):
            with self.assertRaisesRegex(RuntimeError, "base_move owns the chassis"):
                self.device.base_check_available(owner)
        self.device.base_check_available("base_move")
        # A goal held for an unconfirmed stop blocks the chassis the same way.
        self.device._base_move.busy = False
        self.device.base_check_available("base_drive")

    def test_relative_move_blocks_base_move_until_release(self):
        self.device._base_move.busy = False
        active = True
        self.device._loco_relative_move = SimpleNamespace(is_active=lambda: active)
        with self.assertRaisesRegex(RuntimeError, "loco_relative_move owns the chassis"):
            self.device.base_check_available("base_move")
        active = False
        self.device.base_check_available("base_move")

    def test_base_drive_stop_routes_to_relative_move_when_base_move_idle(self):
        self.device._base_move.busy = False
        self.device._loco_relative_move = SimpleNamespace(
            is_active=lambda: True, cancel_move=lambda reason: {"reason": reason})
        self.assertEqual(self.device.drive({"action": "stop"}), {"reason": "cancelled_by_base_drive"})

    def test_base_drive_stop_cancels_the_move(self):
        self.assertEqual(self.device.drive({"action": "stop"}),
                         {"state": "canceling", "action_id": "m"})


if __name__ == "__main__":
    unittest.main()
