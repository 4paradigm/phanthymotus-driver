"""#925 planning action: no motion, map consistency and swept footprint."""
from concurrent.futures import Future
import math
from pathlib import Path
import sys
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock, patch

import numpy as np

sys.path.insert(0, str(Path(__file__).parent))
from test_controlled_spatial_nav import device
from nav2_plan import check_path, snapshot


def stamped(x=0., y=0.):
    return NS(header=NS(frame_id="map"), pose=NS(
        position=NS(x=x, y=y), orientation=NS(x=0., y=0., z=0., w=1.)))


def costmap():
    return NS(header=NS(frame_id="map"), data=np.zeros(800, dtype=np.uint8),
              metadata=NS(size_x=40, size_y=20, resolution=.1, origin=stamped(-1., -1.).pose))


def ready(value):
    f = Future()
    f.set_result(value)
    return f


class PlanTests(unittest.TestCase):
    def setUp(self):
        self.spatial = device.ControlledSpatialPlugin.__new__(device.ControlledSpatialPlugin)
        self.node = self.spatial._node = Mock()
        self.spatial._nav2_plan_enabled = True
        self.args = dict(start_x=0., start_y=0., start_yaw=0., x=2., y=0.,
                         yaw=math.pi, footprint_radius_m=.35)
        self.map = costmap()
        self.maps = self.node.create_client.return_value
        self.maps.call_async.return_value = ready(NS(map=self.map))
        self.path = NS(header=NS(frame_id="map"), poses=[stamped(), stamped(2.)])
        self.reply = NS(status=4, result=NS(path=self.path))
        self.handle = Mock(accepted=True, goal_id=NS(uuid=range(16)))
        self.handle.get_result_async.return_value = ready(self.reply)
        self.action = Mock()
        self.action.return_value.send_goal_async.return_value = ready(self.handle)
        self.planner = NS(Goal=lambda: NS(start=stamped(), goal=stamped()))
        modules = {"nav2_msgs.action": NS(ComputePathToPose=self.planner),
                   "nav2_msgs.srv": NS(GetCostmap=NS(Request=NS)),
                   "rclpy.action": NS(ActionClient=self.action)}
        ctx = patch.dict(sys.modules, modules)
        ctx.start()
        self.addCleanup(ctx.stop)

    def test_plan_path_fails_fast_when_external_nav2_is_not_enabled(self):
        self.spatial._nav2_plan_enabled = False
        result = self.spatial.dispatch("plan_path", self.args)
        self.assertEqual("failed", result["state"])
        self.assertIn("disabled", result["error"])
        self.node.create_client.assert_not_called()

    def plan(self, **kwargs):
        result = self.spatial.dispatch("plan_path", {**self.args, **kwargs})
        self.assertFalse(result["navigation_goal_sent"])
        self.node.create_publisher.assert_not_called()
        return result

    def test_plan_only_uses_map_pose_and_exposes_xy_for_downstream(self):
        self.spatial._nav_timeout_s = 180
        schema = self.spatial.get_tool()["inputSchema"]
        self.assertIn("plan_path", schema["properties"]["action"]["enum"])
        self.assertNotIn("plan_path", schema["x-completion"]["actions"])
        output = self.plan()
        self.assertEqual("planned", output["state"])
        self.assertEqual([[0., 0.], [2., 0.]], output["path_xy_m"])
        self.assertAlmostEqual(.65, output["min_clearance_m"])
        self.action.assert_called_once_with(self.node, self.planner, "/compute_path_to_pose")
        request = self.action.return_value.send_goal_async.call_args.args[0]
        self.assertTrue(request.use_start)
        self.assertEqual("map", request.goal.header.frame_id)
        self.assertEqual(1., request.goal.pose.orientation.z)
        self.action.return_value.destroy.assert_called_once()
        self.node.destroy_client.assert_called_once_with(self.maps)

    def test_gait_allowance_rechecks_the_same_path_without_double_counting(self):
        self.map.data[14*40 + 20] = 254
        static = self.plan(footprint_radius_m=.32)
        self.assertEqual("planned", static["state"])
        self.assertAlmostEqual(.32, static["swept_radius_m"])
        moving = self.plan(footprint_radius_m=.32, gait_margin_m=.12)
        self.assertAlmostEqual(.44, moving["swept_radius_m"])
        self.assertAlmostEqual(.32, moving["footprint_radius_m"])
        self.assertIn("footprint", moving["error"])
        self.assertNotIn("path_xy_m", moving)

    def test_gait_margin_must_not_shrink_envelope(self):
        for bad in (-.1, True, "0.1", math.inf, math.nan, None):
            self.assertIn("gait_margin_m", self.plan(gait_margin_m=bad)["error"])
        self.node.create_client.assert_not_called()

    def test_reject_bad_input_before_ros(self):
        for args in (dict(x=True), dict(start_y=math.nan), dict(yaw="1"), dict(footprint_radius_m=0)):
            self.assertIn("error", self.plan(**args))
        self.node.create_client.assert_not_called()

    def test_wrong_revision_or_changed_map(self):
        self.assertIn("mismatch", self.plan(costmap_version="old")["error"])
        self.action.return_value.send_goal_async.assert_not_called()
        other = costmap()
        other.metadata.origin.position.x += .1
        self.maps.call_async.side_effect = [ready(NS(map=m)) for m in (self.map, other)]
        self.assertIn("changed", self.plan()["error"])

    def test_sparse_segments_near_obstacles_unknown_and_edges(self):
        for cost in (254, 255):
            self.map.data[12*40 + 20] = cost
            self.assertIn("footprint", self.plan()["error"])
        with self.assertRaisesRegex(ValueError, "boundary"):
            check_path([[0., -.9]], [0., -.9, 0.], [0., -.9, 0.], .35, snapshot(costmap()))

    def test_no_route_or_wrong_path_fails_closed(self):
        self.reply.status = 6
        self.assertEqual(6, self.plan()["plan_status"])
        self.reply.status = 4
        for poses in ([], [stamped(), stamped(.2)], [stamped(), stamped(math.inf)]):
            self.path.poses = poses
            self.assertIn("error", self.plan())
        self.path.header.frame_id = "odom"
        self.assertIn("frame", self.plan()["error"])

    def test_unavailable_or_rejected(self):
        self.maps.wait_for_service.return_value = False
        self.assertIn("unavailable", self.plan()["error"])
        self.maps.wait_for_service.return_value = True
        self.handle.accepted = False
        self.assertIn("rejected", self.plan()["error"])
        self.handle.get_result_async.assert_not_called()

    def test_timeout_cancels_only_own_plan_and_cleans_up(self):
        self.handle.get_result_async.return_value = Future()
        with patch("nav2_plan.time.monotonic", return_value=0.), patch(
                "nav2_plan.threading.Event", side_effect=[Mock(wait=Mock(return_value=v)) for v in (True, True, False)]):
            self.assertIn("timeout", self.plan()["error"])
        self.handle.cancel_goal_async.assert_called_once()
        self.action.return_value.destroy.assert_called_once()
