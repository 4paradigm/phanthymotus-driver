"""Run inside the Q1 ROS image on two test domains, without a robot."""
import json
import os
import queue
import sys
import time
import unittest
from pathlib import Path
from unittest.mock import patch


class TouchRosTest(unittest.TestCase):
    def test_sdk_input_with_no_release_source(self):
        self.exercise_streams(with_contact=False)

    def test_sdk_clicks_and_contact_levels_to_canvas(self):
        self.exercise_streams(with_contact=True)

    def exercise_streams(self, with_contact):
        from aimdk_msgs.msg import TouchState
        from rclpy.node import Node
        from std_msgs.msg import Bool, String

        driver = Path(__file__).resolve().parents[1]
        driver_path = str(driver)
        sys.path.insert(0, driver_path)
        self.addCleanup(sys.path.remove, driver_path)
        root = str(driver.parents[1])
        sys.path.insert(1, root)
        self.addCleanup(sys.path.remove, root)
        from common.vendor_runtime import DriverBundle, DualDomainROS2
        from main import build_plugins

        local_network = patch.dict(os.environ, {"ROS_LOCALHOST_ONLY": "1"})
        local_network.start()
        self.addCleanup(local_network.stop)
        ros = DualDomainROS2(89, 90)
        self.addCleanup(ros.shutdown)
        vendor = Node("q1_test_touch_vendor", context=ros.ctx_robot)
        self.addCleanup(vendor.destroy_node)
        canvas = Node("q1_test_touch_canvas", context=ros.ctx_core)
        self.addCleanup(canvas.destroy_node)
        ros.executor_robot.add_node(vendor)
        ros.executor_core.add_node(canvas)
        contact_topic = "/test_q1/verified_head_contact"
        source = vendor.create_publisher(Bool, contact_topic, 10) if with_contact else None
        sdk_source = vendor.create_publisher(TouchState, "/aima/hal/touch/state", 10)
        received = queue.Queue()
        raw_received = queue.Queue()
        canvas_topic = "/test_q1/touch"
        raw_topic = canvas_topic + "/raw"
        canvas.create_subscription(
            String, canvas_topic, lambda msg: received.put(json.loads(msg.data)["touch"]), 10
        )
        canvas.create_subscription(
            String, raw_topic, lambda msg: raw_received.put(json.loads(msg.data)["touch_raw"]), 10
        )
        ros.start_spin()
        config = {"ros": {"robot_domain_id": 89}}
        if with_contact:
            config["ros"]["head_contact_topic"] = contact_topic
        bundle = DriverBundle(build_plugins(config, "test_q1", ros))
        self.addCleanup(bundle.stop_all)
        bundle.start_all()
        self.assertEqual({t["name"] for t in bundle.get_all_tools()}, {"battery", "touch"})
        deadline = time.monotonic() + 15
        while not (sdk_source.get_subscription_count()
                   and (source is None or source.get_subscription_count())
                   and canvas.count_publishers(canvas_topic) and canvas.count_publishers(raw_topic)):
            self.assertLess(time.monotonic(), deadline, "DDS discovery timed out")
            time.sleep(0.05)

        for seq in (52, 53):
            click = TouchState(sensor_id=1, event_type=1)
            click.header.sequence = seq
            click.header.stamp.sec = 123
            click.header.stamp.nanosec = 3_000 + seq
            sdk_source.publish(click)
        for seq in (52, 53):
            frame = raw_received.get(timeout=5)
            self.assertEqual((frame["sensor_id"], frame["event_type"], frame["sequence"],
                              frame["stamp_sec"], frame["stamp_nanosec"]), (1, 1, seq, 123, 3_000 + seq))
        state = bundle.dispatch("touch", {"action": "info"})
        self.assertEqual(state["state"], "running")
        self.assertEqual(state["data"]["published_count"], 0)
        self.assertEqual(state["data"]["raw"]["published_count"], 2)
        with self.assertRaises(queue.Empty):
            received.get(timeout=0.7)
        if source is None:
            self.assertEqual(state["data"]["cycle"]["state"], "unavailable")
            self.assertTrue(state["data"]["cycle"]["reason"])
            return

        # Already held at startup, then two new, complete contacts. Send every
        # transition in order, with no timeouts or artificial debounce delays.
        for contact in (True, True, False, False, True, True, False, False, True, False):
            source.publish(Bool(data=contact))
        for expected in (1, 2):
            frame = received.get(timeout=5)
            self.assertEqual((frame["location"], frame["gesture"], frame["contact"], frame["count"]),
                             ("head", "touch_cycle", False, expected))
        with self.assertRaises(queue.Empty):
            received.get(timeout=1.2)
        state = bundle.dispatch("touch", {"action": "info"})
        self.assertEqual((state["data"]["published_count"], state["data"]["raw"]["published_count"]), (2, 2))


if __name__ == "__main__":
    unittest.main()
