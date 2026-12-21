"""M20 Pro grid_map wire format and lifecycle without ROS hardware."""

import math
import struct
import sys
import unittest
from array import array
from types import SimpleNamespace as NS
from unittest.mock import Mock, patch

from common.vendor_runtime import DriverBundle
from deep_robotics.lynx_m20 import grid_map


def pose(x, y, yaw):
    return NS(position=NS(x=x, y=y, z=0.0),
              orientation=NS(x=0.0, y=0.0, z=math.sin(yaw / 2), w=math.cos(yaw / 2)))


def grid():
    return NS(header=NS(frame_id="map", stamp=NS(sec=0, nanosec=0)),
              info=NS(width=3, height=2, resolution=0.5, origin=pose(-1, 2, math.pi / 2)),
              data=array("b", [-1, 0, 100, 50, 49, 0]))


def odom(sec=1):
    return NS(header=NS(frame_id="map", stamp=NS(sec=sec, nanosec=0)),
              pose=NS(pose=pose(-1.25, 2.75, math.pi / 2)))


class GridMapTests(unittest.TestCase):
    def setUp(self):
        qos = NS(QoSProfile=NS, ReliabilityPolicy=NS(RELIABLE=1), DurabilityPolicy=NS(TRANSIENT_LOCAL=2))
        modules = patch.dict(sys.modules, {
            "nav_msgs.msg": NS(OccupancyGrid=object), "rclpy.qos": qos, "std_msgs.msg": NS(UInt8MultiArray=NS),
        })
        modules.start()
        self.addCleanup(modules.stop)
        self.nodes = Mock()
        self.nodes.core.errors.return_value = {}
        self.card = grid_map.M20GridMapPlugin(self.nodes, "dog", "/GRID_MAP")
        self.bundle = DriverBundle([self.card])
        self.card.start()
        self.addCleanup(self.card.stop)
        self.receive = self.nodes.robot.create_subscription.call_args.args[2]
        self.publish = self.nodes.core.create_publisher.return_value.publish

    def call(self, action):
        return self.bundle.dispatch("grid_map", {"action": action})

    def test_latched_grid_and_live_pose_to_canvas(self):
        definition, = self.bundle.get_all_tools()
        output = [{"topic": "/dog/spatial/grid_map", "format": "sensor/mapping"}]
        self.assertEqual(("grid_map", "sensor", False, output), (
            definition["name"], definition["type"], definition["multiInstance"], definition["topic_out"]))
        self.card.start()
        self.nodes.robot.create_subscription.assert_called_once_with(
            object, "/GRID_MAP", self.receive, NS(depth=1, reliability=1, durability=2))
        self.receive(grid())
        self.card.on_odometry(odom(), 1.0)
        self.publish.assert_not_called()
        self.assertEqual({"state": "running", "topic_out": output}, self.call("start"))
        self.assertEqual("waiting_odometry", self.call("info")["data_status"])
        self.card.on_odometry(odom(2), 2.0)
        packet = self.publish.call_args.args[0].data
        x, y, yaw, flags, count, *xyz = struct.unpack("<fffBI6f", packet)
        self.assertEqual((-1.25, 2.75, 3, 2), (x, y, flags, count))
        self.assertAlmostEqual(-math.pi / 2, yaw)
        self.assertEqual([-1.25, 3.25, 0, -1.75, 2.25, 0], xyz)
        self.card.on_odometry(odom(3), 2.1)
        self.card.on_odometry(odom(2), 3.1)
        self.publish.assert_called_once()
        with patch.object(grid_map.time, "monotonic", return_value=5.2):
            self.assertEqual("stale_odometry", self.call("info")["data_status"])
        self.call("stop")
        self.card.on_odometry(odom(4), 6.0)
        self.publish.assert_called_once()
        self.call("start")
        self.card.on_odometry(odom(5), 7.0)
        self.assertEqual(2, self.publish.call_count)
        self.card.stop()
        self.nodes.robot.destroy_subscription.assert_called_once()

    def test_clock_reset_waits_for_advancing_pose_after_timeout(self):
        self.receive(grid())
        self.call("start")
        self.card.on_odometry(odom(100), 1.0)
        self.card.on_odometry(odom(101), 1.5)
        self.card.on_odometry(odom(101), 3.0)
        self.card.on_odometry(odom(1), 4.2)
        self.card.on_odometry(odom(2), 5.0)
        self.publish.assert_called_once()
        self.card.on_odometry(odom(3), 5.1)
        self.assertEqual(2, self.publish.call_count)

    def test_missing_empty_and_invalid_map_do_not_replay_old_geometry(self):
        self.call("start")
        self.assertEqual("waiting_map", self.call("info")["data_status"])
        for data, status in [([], "invalid_map"), ([101] * 6, "invalid_map"), ([-1] * 6, "empty_map")]:
            self.receive(grid())
            msg = grid()
            msg.data = array("b", data)
            self.receive(msg)
            self.card.on_odometry(odom(), 1.0)
            self.assertEqual(status, self.call("info")["data_status"])
            self.assertEqual(0, self.call("info")["output_points"])
        self.publish.assert_not_called()

    def test_invalid_pose_and_publish_failure_recover_without_fake_origin(self):
        self.receive(grid())
        self.call("start")
        wrong_frame, lost, nan, invalid = (odom() for _ in range(4))
        wrong_frame.header.frame_id = "odom"
        lost.pose.pose.position.z = -100000.0
        nan.pose.pose.position.x = math.nan
        invalid.pose.pose.orientation.w = 0.0
        for sample in (wrong_frame, lost, nan, invalid, odom(0)):
            self.card.on_odometry(sample, 1.0)
            self.assertEqual("invalid_odometry", self.call("info")["data_status"])
        self.publish.assert_not_called()
        self.publish.side_effect = [RuntimeError("bridge unavailable"), None]
        self.card.on_odometry(odom(), 1.0)
        self.assertEqual("publish_error", self.call("info")["data_status"])
        self.card.on_odometry(odom(2), 2.0)
        with patch.object(grid_map.time, "monotonic", return_value=2.1):
            self.assertEqual("fresh", self.call("info")["data_status"])

    def test_dense_grid_is_bounded(self):
        msg = grid()
        msg.info.width = grid_map.MAX_POINTS
        msg.data = array("b", [100]) * (msg.info.width * msg.info.height)
        self.assertEqual(12 * grid_map.MAX_POINTS, len(grid_map.grid_points(msg)))
