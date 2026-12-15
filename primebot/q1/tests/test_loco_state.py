"""Exercise Q1 walking state and odometry on isolated DDS domains."""
import json
import sys
import time
import unittest
from pathlib import Path
from queue import Queue
from types import SimpleNamespace
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from common.odom import parse_interface
from common.vendor_runtime import DriverBundle, DualDomainROS2
from loco_state import MAX_AGE_MS, LocoStateCard, LocoStateReader, motion_events


def native_odom():
    from nav_msgs.msg import Odometry

    msg = Odometry()
    msg.header.frame_id = "odom"
    msg.child_frame_id = "base_link"
    msg.header.stamp.sec = 123
    msg.header.stamp.nanosec = 45
    msg.pose.pose.position.x = 1.5
    msg.pose.pose.position.y = -0.4
    msg.pose.pose.position.z = 0.2
    msg.pose.pose.orientation.z = 0.6
    msg.pose.pose.orientation.w = 0.8
    msg.twist.twist.linear.x = 0.25
    msg.twist.twist.linear.y = -0.1
    msg.twist.twist.linear.z = 0.05
    msg.twist.twist.angular.x = -0.2
    msg.twist.twist.angular.y = 0.3
    msg.twist.twist.angular.z = -0.4
    return msg


class MotionEventsTest(unittest.TestCase):
    def test_reports_only_state_transitions_after_initial_sample(self):
        previous = {"stamp_ms": 9_000, "mode": "BIPED_WALK_RUN", "is_moving": False,
                    "is_fallen": False, "is_lifted": False, "task_id": 0}
        current = {"stamp_ms": 10_000, "mode": "BIPED_RUN", "is_moving": True,
                   "is_fallen": True, "is_lifted": True, "task_id": 42}

        self.assertEqual(motion_events(None, current), [])
        events = motion_events(previous, current)
        self.assertEqual([event["type"] for event in events],
                         ["motion_start", "fall_detected", "lift_detected", "mode_change", "task_start"])
        self.assertEqual(events[0]["timestamp"], 10.0)
        self.assertEqual(events[0]["source"], "/aima/mc/common/state")
        self.assertEqual(events[0]["previous"]["is_moving"], False)
        self.assertEqual(events[0]["current"]["is_moving"], True)

    def test_reports_mode_transitions_to_and_from_unknown(self):
        previous = {"stamp_ms": 1000, "mode": "BIPED_WALK_RUN", "is_moving": False,
                    "is_fallen": False, "is_lifted": False, "task_id": 0}
        unknown = {**previous, "stamp_ms": 2000, "mode": None}
        recovered = {**unknown, "stamp_ms": 3000, "mode": "BIPED_RUN"}
        self.assertEqual([event["type"] for event in motion_events(previous, unknown)], ["mode_change"])
        self.assertEqual([event["type"] for event in motion_events(unknown, recovered)], ["mode_change"])

    def test_motion_events_tool_can_pause_and_resume_independently(self):
        from threading import Lock

        card = LocoStateCard.__new__(LocoStateCard)
        card.lock = Lock()
        card.events_active = True
        card.event_output = [{"topic": "/test/safety/motion_events", "format": "data/json"}]
        card.source_states = lambda: ("live", "live")
        stopped = card.dispatch("stop", {"_tool_name": "motion_events"})
        self.assertEqual(stopped["state"], "idle")
        self.assertEqual(card.dispatch("info", {"_tool_name": "motion_events"})["state"], "idle")
        resumed = card.dispatch("start", {"_tool_name": "motion_events"})
        self.assertEqual(resumed["state"], "running")


class LocoStateTest(unittest.TestCase):
    def test_reader_flush_preserves_every_motion_sample_in_order(self):
        reader = LocoStateReader.__new__(LocoStateReader)
        reader.output = Queue(maxsize=4)
        reader.motion_readings = Queue()
        reader.readings = []
        samples = [
            ("BIPED_WALK_RUN", False, False, 0),
            ("BIPED_WALK_RUN", True, False, 11),
            ("", False, True, 12),
        ]

        def native_motion(mode, moving, fallen, task_id):
            return SimpleNamespace(
                action_info=SimpleNamespace(action_desc=mode, switch_ready=True),
                is_moving=moving,
                is_fallen=fallen,
                lift_state=SimpleNamespace(is_lifted=False),
                task_info=SimpleNamespace(task_id=task_id),
            )

        with patch("loco_state.wall_time_ms", side_effect=(1000, 1100, 1200)):
            for sample in samples:
                reader.observe_motion(native_motion(*sample))
            reader.flush()

        odom, motions = reader.output.get_nowait()
        self.assertIsNone(odom)
        self.assertEqual([sample["mode"] for sample in motions],
                         ["BIPED_WALK_RUN", "BIPED_WALK_RUN", None])
        self.assertEqual([sample["is_moving"] for sample in motions], [False, True, False])
        self.assertEqual([sample["task_id"] for sample in motions], [0, 11, 12])
        self.assertEqual([sample["stamp_ms"] for sample in motions], [1000, 1100, 1200])

    def test_window_preserves_latest_pose_and_averages_available_velocities(self):
        from rclpy.context import Context
        from rclpy.node import Node
        import rclpy

        ctx = Context()
        rclpy.init(context=ctx, domain_id=90)
        node = Node("test_odom_reader", context=ctx)
        self.addCleanup(rclpy.shutdown, context=ctx)
        self.addCleanup(node.destroy_node)
        output = Queue(maxsize=1)
        reader = LocoStateReader(node, output)
        msg = native_odom()
        msg.twist.twist.angular.x = float("nan")
        reader.observe(msg)
        msg.pose.pose.position.x = 2.0
        msg.twist.twist.linear.x = 0.75
        msg.twist.twist.angular.y = float("inf")
        with patch("loco_state.wall_time_ms", return_value=42):
            reader.observe(msg)
        msg.child_frame_id = "torso_link"
        reader.observe(msg)
        reader.flush()
        sample, motion = output.get_nowait()
        self.assertIsNone(motion)
        self.assertEqual(sample["stamp_ms"], 42)
        self.assertEqual(sample["vendor"]["source_stamp_ns"], "123000000045")
        self.assertEqual(sample["pose"], {"frame_id": "odom", "child_frame_id": "base_link",
                                          "position": [2.0, -0.4, 0.2],
                                          "quaternion": [0.0, 0.0, 0.6, 0.8]})
        self.assertEqual(sample["twist"], [0.5, -0.1, 0.05, None, 0.3, -0.4])
        reader.flush()
        self.assertTrue(output.empty())

    def test_robot_to_canvas(self):
        from aimdk_msgs.msg import Bms, McCommonState
        from nav_msgs.msg import Odometry
        from rclpy.node import Node
        from rclpy.qos import qos_profile_sensor_data
        from std_msgs.msg import String
        from main import build_plugins

        ros = DualDomainROS2(91, 92)
        vendor = Node("test_q1_native_odom", context=ros.ctx_robot)
        canvas = Node("test_q1_canvas_odom", context=ros.ctx_core)
        ros.executor_robot.add_node(vendor)
        ros.executor_core.add_node(canvas)
        pub = vendor.create_publisher(Odometry, "/odom", qos_profile_sensor_data)
        motion_pub = vendor.create_publisher(McCommonState, "/aima/mc/common/state", qos_profile_sensor_data)
        battery_pub = vendor.create_publisher(Bms, "/aima/hal/bms/state", qos_profile_sensor_data)
        motion = McCommonState()
        motion.action_info.action_desc = "BIPED_WALK_RUN"
        motion.action_info.switch_ready = True
        motion.is_moving = True
        bms = Bms(remaining_capacity_percentage=73)
        plugins = build_plugins({"ros": {"robot_domain_id": 91}}, "test_q1", ros)
        battery = next(card for card in plugins if card.PREFIX == "battery")
        bundle = DriverBundle(plugins)
        tools = {entry["name"]: entry for entry in bundle.get_all_tools()}
        self.assertTrue({"battery", "loco_state", "motion_events", "mic", "preset_postures"} <= tools.keys())
        self.assertEqual(tools["loco_state"]["type"], "sensor")
        self.assertEqual(tools["motion_events"]["type"], "sensor")
        self.assertEqual(tools["motion_events"]["topic_out"],
                         [{"topic": "/test_q1/safety/motion_events", "format": "data/json"}])
        ports = tools["loco_state"]["topic_out"]
        self.assertEqual(ports, [{"topic": "/test_q1/loco/state", "format": "data/json"},
                                 {"topic": "/test_q1/state/odom", "format": "state/odom"}])
        frames = ([], [])
        for port, received in zip(ports, frames):
            canvas.create_subscription(String, port["topic"],
                                       lambda msg, received=received: received.append(json.loads(msg.data)), 5)
        event_frames = []
        canvas.create_subscription(String, "/test_q1/safety/motion_events",
                                   lambda msg: event_frames.append(json.loads(msg.data)), 10)
        battery_frames = []
        canvas.create_subscription(String, "/test_q1/battery",
                                   lambda msg: battery_frames.append(json.loads(msg.data)["battery"]), 5)

        def call(action):
            return bundle.dispatch("loco_state", {"action": action})

        def send_until(predicate, timeout, *, send_odom=True, send_motion=True):
            deadline = time.monotonic() + timeout
            while not predicate():
                if time.monotonic() >= deadline:
                    return False
                if send_odom:
                    pub.publish(native_odom())
                if send_motion:
                    motion_pub.publish(motion)
                battery_pub.publish(bms)
                time.sleep(0.05)
            return True

        def combined():
            return frames[0] and frames[0][-1]["odom_state"] == frames[0][-1]["motion_state"] == "live" and frames[1]

        ros.start_spin()
        try:
            bundle.start_all()
            info = call("info")
            self.assertEqual(info["source_state"], "waiting")
            self.assertEqual(info["motion_source_state"], "waiting")
            self.assertIsNone(info["data"])
            event_info = bundle.dispatch("motion_events", {"action": "info"})
            self.assertEqual(event_info["state"], "running")
            self.assertEqual(event_info["source_state"], "waiting")
            self.assertEqual(event_info["topic_out"], tools["motion_events"]["topic_out"])
            interface = parse_interface(info["odom_interface"])
            self.assertEqual((interface.frame, interface.pose_drift, interface.rate_hz),
                             ("body", "unbounded", 10))
            self.assertIsNone(call("unsupported"))
            self.assertTrue(send_until(lambda: bool(frames[0]), 12, send_odom=False))
            self.assertEqual(frames[0][-1]["odom_state"], "waiting")
            self.assertEqual(frames[0][-1]["motion"]["mode"], "BIPED_WALK_RUN")
            self.assertFalse(frames[1], "Motion telemetry alone must not publish odometry")
            self.assertTrue(send_until(combined, 5), "Both ports must receive native odometry")
            display, odom = frames[0][-1], frames[1][-1]
            self.assertEqual(odom["schema"], "motus.odom/1")
            self.assertEqual(odom["twist"], [0.25, -0.1, 0.05, -0.2, 0.3, -0.4])
            self.assertEqual(odom["pose"]["position"], [1.5, -0.4, 0.2])
            self.assertEqual(display["pose"], odom["pose"])
            self.assertAlmostEqual(display["rpy_deg"]["yaw"], 73.739795, places=5)
            self.assertTrue(display["motion"]["switch_ready"])
            self.assertTrue(display["motion"]["is_moving"])
            self.assertFalse(display["motion"]["is_fallen"])
            self.assertFalse(display["motion"]["is_lifted"])
            motion.is_fallen = True
            motion.is_lifted = True
            motion.is_moving = False
            def motion_transitions_received():
                types = {event["type"] for event in event_frames}
                return {"fall_detected", "lift_detected", "motion_stop"} <= types

            self.assertTrue(send_until(motion_transitions_received, 5))
            self.assertTrue(any(event["type"] == "lift_detected" for event in event_frames))
            self.assertTrue(any(event["type"] == "motion_stop" for event in event_frames))
            fall_event = next(event for event in event_frames if event["type"] == "fall_detected")
            self.assertEqual(fall_event["source"], "/aima/mc/common/state")
            self.assertTrue(fall_event["current"]["is_fallen"])
            self.assertNotIn("motion", odom)
            self.assertNotIn("rpy_deg", odom)

            self.assertTrue(send_until(lambda: frames[0][-1]["motion_state"] == "stale",
                                       3, send_motion=False))
            self.assertEqual(frames[0][-1]["odom_state"], "live")
            self.assertIsNone(frames[0][-1]["motion"])

            self.assertEqual(call("stop")["state"], "idle")
            motion.is_fallen = False
            self.assertTrue(send_until(lambda: any(event["type"] == "fall_cleared" for event in event_frames),
                                       5, send_odom=False))
            time.sleep(0.2)
            counts = tuple(map(len, frames))
            paused_ms = time.time_ns() // 1_000_000
            self.assertTrue(send_until(lambda: (call("info")["data"] or {}).get("stamp_ms", 0) > paused_ms, 4))
            self.assertEqual(tuple(map(len, frames)), counts)
            time.sleep(MAX_AGE_MS / 1000 + 0.2)
            self.assertEqual(call("info")["source_state"], "stale")
            self.assertEqual(call("info")["motion_source_state"], "stale")
            self.assertEqual(call("start")["state"], "running")
            time.sleep(0.25)
            self.assertEqual(tuple(map(len, frames)), counts)
            self.assertTrue(send_until(lambda: all(len(stream) > count for stream, count in zip(frames, counts)), 4))

            with self.subTest("all telemetry resumes after the shared reader exits"):
                previous_reader = battery.link._process
                previous_reader.kill()
                exited_ms = time.time_ns() // 1_000_000
                bms.remaining_capacity_percentage = 74
                motion.is_moving = False

                def recovered():
                    return (battery.link._process is not previous_reader
                            and battery_frames
                            and battery_frames[-1].get("percentage") == 74
                            and battery_frames[-1]["state"] == "live"
                            and combined()
                            and frames[0][-1]["motion"]["is_moving"] is False
                            and frames[0][-1]["stamp_ms"] > exited_ms
                            and frames[1][-1]["stamp_ms"] > exited_ms)

                self.assertTrue(send_until(recovered, 12), "Battery, walking state, and odometry must resume")
        finally:
            bundle.stop_all()
            vendor.destroy_node()
            canvas.destroy_node()
            ros.shutdown()
            for thread in ros._threads:
                thread.join()


if __name__ == "__main__":
    unittest.main()
