"""ROS2 Nav2 transport for the injected T800 guide adapter.

The module is inert until a caller explicitly constructs it with a running ROS
node. It binds one accepted Motus action to one NavigateToPose UUID and routes
only that UUID's Twist stream through the adapter lease.
"""
from __future__ import annotations
import math, threading, time

class RosNav2Transport:
    def __init__(self, node, adapter, action_name='/navigate_to_pose', cmd_topic='/cmd_vel', timeout_s=10.):
        from geometry_msgs.msg import Twist
        from nav2_msgs.action import NavigateToPose
        from rclpy.action import ActionClient
        self.node, self.adapter, self.timeout_s = node, adapter, float(timeout_s)
        self.client = ActionClient(node, NavigateToPose, action_name)
        self.handles = {}
        self.subscription = node.create_subscription(Twist, cmd_topic, self._on_twist, 10)
    def _wait(self, future, timeout):
        event = threading.Event()
        future.add_done_callback(lambda _: event.set())
        if not event.wait(max(0., timeout)):
            raise TimeoutError('Nav2 transport future timed out')
        return future.result()
    def send_goal(self, x, y, yaw):
        from nav2_msgs.action import NavigateToPose
        if not self.client.wait_for_server(timeout_sec=self.timeout_s):
            raise TimeoutError('NavigateToPose server unavailable')
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.node.get_clock().now().to_msg()
        goal.pose.pose.position.x, goal.pose.pose.position.y = float(x), float(y)
        goal.pose.pose.orientation.z = math.sin(float(yaw) / 2.)
        goal.pose.pose.orientation.w = math.cos(float(yaw) / 2.)
        handle = self._wait(self.client.send_goal_async(goal), self.timeout_s)
        if not handle.accepted:
            raise RuntimeError('Nav2 rejected NavigateToPose goal')
        goal_uuid = bytes(handle.goal_id.uuid).hex()
        self.handles[goal_uuid] = handle
        handle.get_result_async().add_done_callback(
            lambda future: self._terminal(goal_uuid, future))
        return {'goal_uuid': goal_uuid}
    def _terminal(self, goal_uuid, future):
        handle = self.handles.get(goal_uuid)
        status = getattr(future.result(), 'status', None)
        state = {4: 'succeeded', 5: 'cancelled'}.get(status, 'aborted')
        if handle is not None and self.adapter.active is not None:
            self.adapter.callback(self.adapter.active.action_id, goal_uuid, state,
                                  nav2_status=status)
        self.handles.pop(goal_uuid, None)
    def cancel_goal(self, goal_uuid):
        handle = self.handles.get(goal_uuid)
        if handle is None:
            return False
        handle.cancel_goal_async()
        return True
    def _on_twist(self, msg):
        active = self.adapter.active
        if active is None:
            return
        self.adapter.receive_velocity(active.goal_uuid,
                                      (msg.linear.x, msg.linear.y, msg.angular.z))
    def close(self):
        self.adapter.stop_nav()
        self.node.destroy_subscription(self.subscription)
        self.client.destroy()
