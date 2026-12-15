"""Container-local MoveIt, with real PiPER feedback and bounded SDK execution."""

from contextlib import contextmanager
import math
import os
from pathlib import Path
import subprocess
import tempfile
import time
from uuid import uuid4
from xml.etree import ElementTree

import yaml

from agilex.piper.control import ready_to_move
from agilex.piper.motion_planner import JOINT_NAMES, MoveItBackend


RESOURCE = Path(__file__).parent / 'resource'
MOVE_GROUP = '/opt/ros/humble/lib/moveit_ros_move_group/move_group'
STATE_JOINTS = (*JOINT_NAMES, 'joint7', 'joint8')


def move_group_parameters(namespace, resource=RESOURCE):
    robot = ElementTree.parse(resource / 'upstream/piper_description.urdf').getroot()
    # Use base_link as the planning frame; the vendor's dummy root is identity.
    robot.remove(robot.find("link[@name='dummy_link']"))
    robot.remove(robot.find("joint[@name='base_to_dummy']"))
    for mesh in robot.iter('mesh'):
        path = resource / 'moveit/meshes' / Path(mesh.attrib['filename']).name
        if not path.is_file():
            raise RuntimeError(f'MoveIt 缺少 PiPER 碰撞模型文件 {path.name}')
        mesh.set('filename', path.resolve().as_uri())
    return {
        'robot_description': ElementTree.tostring(robot, encoding='unicode'),
        'robot_description_semantic': (resource / 'moveit/piper.srdf').read_text(encoding='utf-8'),
        'robot_description_kinematics': {'arm': {
            'kinematics_solver': 'kdl_kinematics_plugin/KDLKinematicsPlugin',
            'kinematics_solver_timeout': .1,
        }},
        'planning_scene_monitor_options': {'joint_state_topic': f'{namespace}/joint_states'},
        'planning_pipelines': ['ompl'],
        'default_planning_pipeline': 'ompl',
        'ompl': {
            'planning_plugin': 'ompl_interface/OMPLPlanner',
            'request_adapters': 'default_planner_request_adapters/ResolveConstraintFrames',
            'planner_configs': {'RRTConnect': {'type': 'geometric::RRTConnect'}},
            'arm': {'planner_configs': ['RRTConnect'], 'default_planner_config': 'RRTConnect',
                    'longest_valid_segment_fraction': .001},
        },
        'allow_trajectory_execution': False,
    }


def planned_path(trajectory, start_deg, bounds):
    names = list(trajectory.joint_names)
    if len(names) != len(JOINT_NAMES) or set(names) != set(JOINT_NAMES) or not trajectory.points:
        raise RuntimeError('MoveIt 未返回所选机械臂的六轴轨迹')
    order = [names.index(name) for name in JOINT_NAMES]
    path = []
    for point in trajectory.points:
        if len(point.positions) != len(JOINT_NAMES) or not all(map(math.isfinite, point.positions)):
            raise RuntimeError('MoveIt 轨迹包含无效的关节位置')
        degrees = tuple(math.degrees(point.positions[i]) for i in order)
        if not all(low <= value <= high for value, (low, high) in zip(degrees, bounds)):
            raise RuntimeError('MoveIt 轨迹超出部署或 SDK 关节限位')
        if max(abs(value - initial) for value, initial in zip(degrees, start_deg)) > 12:
            raise RuntimeError('内置单臂规划每次各轴最多移动 12°，请选择更近的目标')
        path.append(degrees)
    if max(abs(value - initial) for value, initial in zip(path[0], start_deg)) > .1:
        raise RuntimeError('MoveIt 轨迹的起点与机械臂反馈不一致')
    return path


class BundledMoveItBackend(MoveItBackend):
    plan_only = True
    server_timeout = 12

    def __init__(self, runtime, ros2, settings):
        self.runtime = runtime
        self.namespace = '/piper_moveit_' + uuid4().hex
        self.process = None
        self.driver = None
        self.start_state = None
        self.gripper_width = None
        self.publisher = self.timer = None
        super().__init__(ros2, {**settings, 'action_name': self.namespace + '/move_action'})

    def _launch(self):
        if self.process is not None and self.process.poll() is None:
            return
        params = move_group_parameters(self.namespace)
        # MoveIt reads parameters during startup. Keep the file until this
        # process is stopped or replaced after an error.
        if self.process is not None:
            self.params_dir.cleanup()
        self.params_dir = tempfile.TemporaryDirectory(prefix='piper-moveit-')
        try:
            config = Path(self.params_dir.name) / 'move_group.yaml'
            config.write_text(yaml.safe_dump({'/**': {'ros__parameters': params}}), encoding='utf-8')
            env = {**os.environ, 'ROS_DOMAIN_ID': str(self.runtime.config.get('ros', {}).get('robot_domain_id', 0))}
            self.process = subprocess.Popen(
                [MOVE_GROUP, '--ros-args', '-r', f'__ns:={self.namespace}', '--params-file', str(config)],
                env=env,
            )
        except BaseException:
            self.params_dir.cleanup()
            self.process = None
            raise

    def _sample(self, driver):
        from sensor_msgs.msg import JointState

        state = driver.get_state()
        ready_to_move(state)
        gripper = driver.get_gripper()
        if gripper.error_code or not 0 <= gripper.width_mm <= 70:
            raise RuntimeError('夹爪反馈异常，无法核对碰撞模型')
        sample = JointState()
        sample.header.stamp = self.node.get_clock().now().to_msg()
        sample.name = list(STATE_JOINTS)
        half_width = gripper.width_mm / 2000.
        sample.position = [*map(math.radians, state.joints_deg), half_width, -half_width]
        return sample, state, gripper.width_mm

    def _publish_feedback(self):
        with self.runtime.connection_lock:
            driver = self.driver
            if driver is None:
                return
            try:
                sample, _, _ = self._sample(driver)
            except RuntimeError:
                return
            self.publisher.publish(sample)

    @contextmanager
    def _prepare(self):
        self.runtime.require_motion_permission()
        if self._stopping():
            raise RuntimeError('MoveIt 动作已取消')
        driver = self.runtime.connected(cancel_event=self._runtime_cancel)
        if not driver.stationary():
            raise RuntimeError('机械臂必须静止才能开始规划')
        self.start_state, _, self.gripper_width = self._sample(driver)
        self.driver = driver
        try:
            if self.publisher is None:
                from sensor_msgs.msg import JointState

                self.publisher = self.node.create_publisher(JointState, self.namespace + '/joint_states', 10)
            if self.timer is None:
                self.timer = self.node.create_timer(.05, self._publish_feedback)
            self._launch()
            self.deadline = time.monotonic() + self.settings['execution_timeout'] + self.server_timeout
            yield
        finally:
            with self.runtime.connection_lock:
                self.driver = self.start_state = None

    def run(self, side, pose, speed_percent):
        with self._prepare():
            return super().run(side, pose, speed_percent)

    def reset(self, side, speed_percent):
        with self._prepare():
            return super().reset(side, speed_percent)

    def _goal(self, side, speed_percent):
        goal = super()._goal(side, speed_percent)
        goal.request.start_state.is_diff = False
        goal.request.start_state.joint_state = self.start_state
        self.speed_percent = speed_percent
        return goal

    def _result(self, result, code):
        driver = self.driver
        start = tuple(map(math.degrees, self.start_state.position[:6]))
        path = planned_path(result.planned_trajectory.joint_trajectory, start, driver.joint_bounds_deg())
        def check_continue():
            self.runtime.require_motion_permission()
            if self._stopping():
                raise RuntimeError('PiPER 轨迹执行已取消')
            if time.monotonic() >= self.deadline:
                raise TimeoutError('PiPER 轨迹执行超时')
            gripper = driver.get_gripper()
            if gripper.error_code or not math.isfinite(gripper.width_mm) or abs(gripper.width_mm - self.gripper_width) > 1:
                raise RuntimeError('夹爪状态已变化，PiPER 轨迹已取消')

        check_continue()
        state = driver.get_state()
        ready_to_move(state)
        if max(abs(value - initial) for value, initial in zip(state.joints_deg, start)) > .5:
            raise RuntimeError('规划期间机械臂位置发生变化，请重新执行')
        speed = max(.5, self.speed_percent / 20.)
        sdk_speed = max(1, min(10, math.ceil(self.speed_percent / 10.)))
        previous_permission = getattr(driver, 'require_control_permission', None)
        driver.require_control_permission = self.runtime.require_motion_permission
        traversed = False
        try:
            for point in path[1:]:
                check_continue()
                if any(abs(goal - actual) > .05 for goal, actual in zip(point, state.joints_deg)):
                    state = driver._move_joint_target(point, speed, sdk_speed, check_continue=check_continue)
                    traversed = True
            check_continue()
        finally:
            driver.require_control_permission = previous_permission
        return {**super()._result(result, code), 'joints_deg': list(state.joints_deg),
                'motion_commanded': traversed}

    def close(self):
        try:
            if self.process is not None:
                try:
                    if self.process.poll() is None:
                        self.process.terminate()
                        try:
                            self.process.wait(timeout=3)
                        except subprocess.TimeoutExpired:
                            self.process.kill()
                            self.process.wait()
                finally:
                    self.params_dir.cleanup()
        finally:
            super().close()
