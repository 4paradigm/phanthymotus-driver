"""PiPER MoveIt2 service adapter. The Driver remains the only CAN writer."""
from contextlib import closing
from copy import deepcopy
import math
import threading
import time

from agilex.piper.joint_trajectory import MAX_RATE_DEG_S, PERIOD_S, parse_trajectory
from agilex.piper.monitor import JOINT_NAMES


def positions_only(message, start_deg):
    """Convert the planner's joint polyline into bounded Driver samples."""
    if (len(message.joint_names) != len(JOINT_NAMES)
            or set(message.joint_names) != set(JOINT_NAMES) or not message.points):
        raise RuntimeError('MoveIt returned an unexpected joint trajectory.')
    order = [message.joint_names.index(name) for name in JOINT_NAMES]
    if any(len(point.positions) != len(order) for point in message.points):
        raise RuntimeError('MoveIt returned an incomplete joint waypoint.')
    points = [tuple(point.positions[i] for i in order) for point in message.points]
    start = tuple(map(math.radians, start_deg))
    if max(abs(a - b) for a, b in zip(start, points[0])) > math.radians(.05):
        raise RuntimeError('MoveIt trajectory start differs from the requested measured state.')
    timed = [{'time_from_start_s': 0., 'positions_rad': points[0]}]
    elapsed = 0.
    for previous, point in zip(points, points[1:]):
        elapsed += max(PERIOD_S, math.degrees(max(abs(a-b) for a, b in zip(previous, point)))
                       / MAX_RATE_DEG_S)
        timed.append({'time_from_start_s': elapsed, 'positions_rad': point})
    if len(timed) == 1:
        timed.append({'time_from_start_s': PERIOD_S, 'positions_rad': points[0]})
    return parse_trajectory({'joint_names': list(JOINT_NAMES), 'points': timed})


def pose_message(values):
    from geometry_msgs.msg import Pose

    x, y, z, roll, pitch, yaw = values
    cr, cp, cy = (math.cos(math.radians(angle) / 2) for angle in (roll, pitch, yaw))
    sr, sp, sy = (math.sin(math.radians(angle) / 2) for angle in (roll, pitch, yaw))
    pose = Pose()
    pose.position.x, pose.position.y, pose.position.z = x / 1000, y / 1000, z / 1000
    pose.orientation.x = sr * cp * cy - cr * sp * sy
    pose.orientation.y = cr * sp * cy + sr * cp * sy
    pose.orientation.z = cr * cp * sy - sr * sp * cy
    pose.orientation.w = cr * cp * cy + sr * sp * sy
    return pose


class MoveItPlanner:
    def __init__(self, runtime, config, check):
        self.runtime, self.config, self.check = runtime, config, check

    def _call(self, service, name, request):
        with closing(self._responses(service, name, [request])) as responses:
            return next(responses)

    def _responses(self, service, name, requests):
        from rclpy.node import Node

        ros2 = self.runtime.ros2
        if ros2 is None:
            raise RuntimeError('MoveIt planning requires the Driver ROS2 context.')
        node = Node(self.runtime.topic.strip('/').replace('/', '_') + '_pick_planner',
                    context=ros2.ctx_core)
        attached = False
        try:
            client = node.create_client(service, name)
            ros2.executor_core.add_node(node)
            attached = True
            if not client.wait_for_service(timeout_sec=1.):
                raise RuntimeError(f'MoveIt planning service unavailable: {name}')
            budget = time.monotonic() + 30.
            for request in requests:
                self.check()
                future = client.call_async(request)
                ready = threading.Event()
                future.add_done_callback(lambda _, event=ready: event.set())
                deadline = min(budget, time.monotonic() + 10.)
                while not ready.wait(.05):
                    self.check()
                    if time.monotonic() >= deadline:
                        raise RuntimeError(f'MoveIt service timed out: {name}')
                self.check()
                if time.monotonic() >= deadline:
                    raise RuntimeError(f'MoveIt service exceeded its timing budget: {name}')
                yield future.result()
        finally:
            if attached:
                ros2.executor_core.remove_node(node)
            node.destroy_node()

    @property
    def prefix(self):
        namespace = self.config.get('namespace', '').strip('/')
        return '/' + namespace if namespace else ''

    def check_scene(self):
        required = self.config.get('required_collision_objects', [])
        if not isinstance(required, list) or not all(isinstance(item, str) and item for item in required):
            raise ValueError('required_collision_objects must be a list of collision object IDs.')
        if not required:
            return

        from moveit_msgs.msg import PlanningSceneComponents
        from moveit_msgs.srv import GetPlanningScene

        request = GetPlanningScene.Request()
        request.components.components = PlanningSceneComponents.WORLD_OBJECT_NAMES
        scene = self._call(GetPlanningScene, self.prefix + '/get_planning_scene', request).scene
        present = {item.id for item in scene.world.collision_objects}
        missing = set(required) - present
        if missing:
            raise RuntimeError('MoveIt planning scene is missing: ' + ', '.join(sorted(missing)))

    def _validate_polyline(self, trajectory, start_state):
        from moveit_msgs.srv import GetStateValidity

        def requests():
            state = deepcopy(start_state)
            # Sample the same positions-only interpolation sent to the Driver.
            for (_, start), (_, goal) in zip(trajectory, trajectory[1:]):
                steps = max(1, math.ceil(max(abs(a - b) for a, b in zip(start, goal)) / .25))
                for step in range(steps):
                    sample = [a + (b - a) * step / steps for a, b in zip(start, goal)]
                    state.joint_state.position = [math.radians(round(v, 3)) for v in sample]
                    yield GetStateValidity.Request(robot_state=state, group_name=self.config['group'])
            state.joint_state.position = [math.radians(round(v, 3)) for v in trajectory[-1][1]]
            yield GetStateValidity.Request(robot_state=state, group_name=self.config['group'])

        with closing(self._responses(GetStateValidity, self.prefix + '/check_state_validity',
                                     requests())) as responses:
            for index, result in enumerate(responses):
                if not result.valid:
                    raise RuntimeError(f'MoveIt rejected an executable trajectory sample ({index}).')

    def plan(self, start_deg, link_pose, *, straight, payload=None):
        from geometry_msgs.msg import Pose
        from moveit_msgs.msg import (
            AttachedCollisionObject, CollisionObject, Constraints, OrientationConstraint,
            PositionConstraint, RobotState,
        )
        from moveit_msgs.srv import GetCartesianPath, GetMotionPlan
        from shape_msgs.msg import SolidPrimitive

        cfg = self.config
        state = RobotState()
        state.is_diff = True
        state.joint_state.name = list(JOINT_NAMES)
        state.joint_state.position = list(map(math.radians, start_deg))
        if payload is not None:
            attachment = AttachedCollisionObject()
            attachment.link_name = cfg['tool_link']
            attachment.touch_links = cfg['touch_links']
            attachment.object.header.frame_id = cfg['tool_link']
            attachment.object.id = 'piper_pick_payload'
            attachment.object.operation = CollisionObject.ADD
            attachment.object.primitives = [SolidPrimitive(
                type=SolidPrimitive.BOX, dimensions=[dim / 1000 for dim in payload['size_mm']])]
            attachment.object.primitive_poses = [pose_message(payload['pose_mm_deg'])]
            state.attached_collision_objects = [attachment]

        pose = pose_message(link_pose)
        frame, group, link = cfg['planning_frame'], cfg['group'], cfg['tool_link']
        prefix = self.prefix
        if straight:
            request = GetCartesianPath.Request()
            request.header.frame_id = frame
            request.start_state = state
            request.group_name, request.link_name = group, link
            request.waypoints = [pose]
            request.max_step = .003
            request.jump_threshold = 1.5
            request.avoid_collisions = True
            result = self._call(GetCartesianPath, prefix + '/compute_cartesian_path', request)
            if result.error_code.val != 1 or result.fraction < .999999:
                raise RuntimeError('MoveIt could not plan the full collision-checked Cartesian segment.')
            message = result.solution.joint_trajectory
        else:
            request = GetMotionPlan.Request()
            motion = request.motion_plan_request
            motion.group_name, motion.start_state = group, state
            motion.allowed_planning_time = 5.
            motion.num_planning_attempts = 2
            position = PositionConstraint()
            position.header.frame_id = frame
            position.link_name, position.weight = link, 1.
            position.constraint_region.primitives = [SolidPrimitive(
                type=SolidPrimitive.SPHERE, dimensions=[.001])]
            position.constraint_region.primitive_poses = [Pose(position=pose.position)]
            position.constraint_region.primitive_poses[0].orientation.w = 1.
            orientation = OrientationConstraint()
            orientation.header.frame_id = frame
            orientation.link_name, orientation.weight = link, 1.
            orientation.orientation = pose.orientation
            orientation.absolute_x_axis_tolerance = .02
            orientation.absolute_y_axis_tolerance = .02
            orientation.absolute_z_axis_tolerance = .02
            motion.goal_constraints = [Constraints(
                position_constraints=[position], orientation_constraints=[orientation])]
            result = self._call(GetMotionPlan, prefix + '/plan_kinematic_path', request).motion_plan_response
            if result.error_code.val != 1:
                raise RuntimeError(f'MoveIt pose planning failed (code {result.error_code.val}).')
            message = result.trajectory.joint_trajectory
        trajectory = positions_only(message, start_deg)
        self._validate_polyline(trajectory, state)
        return trajectory
