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

from agilex.piper.intent_motion import checked_state
from agilex.piper.user_motion import MOVEMENT_TIMEOUT_SECONDS, execute_target, require_controller_idle
from agilex.piper.motion_planner import JOINT_NAMES, MoveItBackend


RESOURCE = Path(__file__).parent / 'resource'
MOVE_GROUP = '/opt/ros/humble/lib/moveit_ros_move_group/move_group'
STATE_JOINTS = (*JOINT_NAMES, 'joint7', 'joint8')

TEACH_STOPPED = ('DISABLED', 'STOP_RECORDING', 'PAUSE_EXECUTION', 'TERMINATE_EXECUTION')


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
        # Humble creates a controller manager even for plan-only goals. Leave
        # its controller list empty. Only the checked SDK path drives PiPER.
        'moveit_controller_manager': 'moveit_simple_controller_manager/MoveItSimpleControllerManager',
        'moveit_manage_controllers': False,
        'allow_trajectory_execution': False,
    }


def planned_path(trajectory, start_deg, bounds, *, measured=None, max_delta_deg=12):
    names = list(trajectory.joint_names)
    if len(bounds) != 6 or len(names) != len(JOINT_NAMES) or set(names) != set(JOINT_NAMES) or not trajectory.points:
        raise RuntimeError('MoveIt 未返回所选机械臂的六轴轨迹')
    order = [names.index(name) for name in JOINT_NAMES]
    path = []
    for point in trajectory.points:
        if len(point.positions) != len(JOINT_NAMES) or not all(map(math.isfinite, point.positions)):
            raise RuntimeError('MoveIt 轨迹包含无效的关节位置')
        degrees = tuple(math.degrees(point.positions[i]) for i in order)
        if not all(low <= value <= high for value, (low, high) in zip(degrees, bounds)):
            raise RuntimeError('MoveIt 轨迹超出部署或 SDK 关节限位')
        if any(abs(q - ref) > max_delta_deg for ref_pose in (start_deg, measured) if ref_pose is not None
               for q, ref in zip(degrees, ref_pose)):
            raise RuntimeError(f'内置单臂规划每次各轴最多移动 {max_delta_deg:g}°，请选择更近的目标')
        path.append(degrees)
    if max(abs(value - initial) for value, initial in zip(path[0], start_deg)) > .1:
        raise RuntimeError('MoveIt 轨迹的起点与机械臂反馈不一致')
    return path


def segment_times(points, path, speed):
    # Untimed OMPL paths have all-zero stamps. Never shorten a timed segment.
    stamps = [point.time_from_start.sec + point.time_from_start.nanosec * 1e-9 for point in points]
    if stamps[0] != 0 or (any(stamps) and any(b <= a for a, b in zip(stamps, stamps[1:]))):
        raise RuntimeError('MoveIt 轨迹时间必须从零开始并严格递增')
    # The cubic below has a peak slope of 1.5.
    return [max(stamps[i+1] - stamps[i], 1.5 * max(abs(a-b) for a, b in zip(start, end)) / speed)
            for i, (start, end) in enumerate(zip(path, path[1:]))]


# Peak joint speed this backend interpolates at speed_percent=100, deg/s. The
# firmware's 0x473 frame reports max_joint_spd = 300 (0.001 rad/s = 17.2 deg/s)
# for these motors, so 15 deg/s stays under the controller's own ceiling. The
# old mapping topped out at 5 deg/s and a 10% SDK speed rate, which is why a
# card set to 100% moved no faster than a third of what the arm allows.
MAX_INTERP_SPEED_DEG_S = 15.0


def interp_speed(speed_percent):
    """Peak interpolation speed in deg/s for a 0–100 card percentage."""
    return max(.5, MAX_INTERP_SPEED_DEG_S * max(0, min(100, speed_percent)) / 100.)


def controller_speed_rate(speed_percent):
    """Speed rate for MotionCtrl_2: 1–100 %, linear in the card percentage."""
    return max(1, min(100, int(math.ceil(speed_percent))))


def intermediate_joints(driver, path, durations, follow_tolerance=3.0):
    # Never catch up with a jump after a scheduling pause. execute_target
    # submits the last point and waits for fresh, stable feedback once.
    previous = path[0]
    for i, duration in enumerate(durations):
        start, end = path[i:i+2]
        steps = max(1, math.ceil(duration / .05))
        for step in range(1, steps + 1):
            time.sleep(duration / steps)
            if i == 0 and step == 1:
                require_controller_idle(driver)
            actual = checked_state(driver, ready=True).joints_deg
            if any(abs(a-b) > follow_tolerance for a, b in zip(actual, previous)):
                raise RuntimeError(f'关节跟随偏差超过 {follow_tolerance:g}°，已取消旧目标')
            if step == steps and i == len(durations) - 1:
                return
            u = step / steps
            blend = u*u*(3-2*u)
            previous = tuple(a+(b-a)*blend for a, b in zip(start, end))
            yield previous


class BundledMoveItBackend(MoveItBackend):
    plan_only = True
    # move_group cold-starts lazily at first motion; on Jetson (ARM64) the
    # pipeline load alone can take ~15 s, so discovery and goal acceptance
    # need wider windows than the external backend defaults.
    server_timeout = 20
    accept_timeout = 30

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
            # On Humble/ARM64 pluginlib can unload action callbacks before
            # rclcpp destroys its callback groups (SIGSEGV on shutdown).
            # Keep the capabilities library loaded only in the child process.
            capabilities = '/opt/ros/humble/lib/libmoveit_move_group_default_capabilities.so'
            env['LD_PRELOAD'] = (capabilities + ' ' + env.get('LD_PRELOAD', '')).strip()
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

        state = checked_state(driver, ready=True)
        gripper = driver.get_gripper()
        if gripper.error_code or not 0 <= gripper.width_mm <= 70:
            raise RuntimeError('夹爪反馈异常，无法核对碰撞模型')
        sample = JointState()
        sample.header.stamp = self.node.get_clock().now().to_msg()
        sample.name = list(STATE_JOINTS)
        half_width = gripper.width_mm / 2000.
        sample.position = [*map(math.radians, state.joints_deg), half_width, -half_width]
        return sample, gripper.width_mm

    def _publish_feedback(self):
        with self.runtime.connection_lock:
            driver = self.driver
            if driver is None:
                return
            try:
                sample, _ = self._sample(driver)
            except RuntimeError:
                return
            self.publisher.publish(sample)

    def _take_control(self, driver):
        state = driver.get_state()
        if not all(state.enabled):
            for index, (angle, (low, high)) in enumerate(
                    zip(state.joints_deg, driver.joint_bounds_deg()), 1):
                if not math.isfinite(angle) or not low <= angle <= high:
                    raise RuntimeError(
                        f'PiPER {driver.usb_serial} J{index}: measured {angle:.3f}° '
                        f'outside [{low:.3f}°, {high:.3f}°]; enable refused')
        print(f"[take_control] ctrl={state.control_mode} teach={state.teach_status} "
              f"enabled={state.enabled}", flush=True)
        if (not state.teach_status.startswith(TEACH_STOPPED)
                or state.control_mode.startswith('TEACHING_MODE')):
            # Recorded teaching (this includes factory S-V1 firmware): leave
            # teaching holding the measured pose at 1% speed — the same
            # frames the seamless exit sends, stationary re-checked before
            # and after. Motors must already be enabled inside teaching.
            measured = driver.get_state()
            if not all(measured.enabled):
                raise RuntimeError('teaching exit requires all six motors enabled; '
                                   'the card never enables motors inside teaching')
            target = tuple(round(q * 1000) for q in measured.joints_deg)
            time.sleep(.4)
            again = driver.get_state()
            if max(abs(a-b) for a, b in zip(again.joints_deg, measured.joints_deg)) > .2:
                raise RuntimeError('arm is moving; refusing teaching exit')
            with driver._send_lock:
                self.runtime.require_motion_permission()
                driver.arm.MotionCtrl_2(0x01, 0x01, 1, 0x00)
                self.runtime.require_motion_permission()
                driver.arm.JointCtrl(*target)
            deadline = time.monotonic() + 10
            while time.monotonic() < deadline:
                if driver.get_state().control_mode.startswith('CAN_CTRL'):
                    break
                time.sleep(.3)
            else:
                raise RuntimeError('teaching exit did not reach CAN control')
        state = driver.get_state()
        if not all(state.enabled):
            print("[take_control] enabling at measured pose (prepare_control)", flush=True)
            driver.prepare_control(execute=True, workspace_clear=True,
                                   allow_limit_adjustment=False, speed_pct=5)
            print("[take_control] enable complete", flush=True)
        elif state.control_mode.startswith('STANDBY'):
            with driver._send_lock:
                self.runtime.require_motion_permission()
                driver.arm.MotionCtrl_2(0x01, 0x01, 5, 0x00)
        self._settle_enabled(driver)

    def _settle_enabled(self, driver):
        """Stationary hold for an already-enabled arm.

        Bench reality (2026-12-16): an enabled CAN_CTRL arm can rest marginally
        outside its effective soft limits (J2 measured -0.19 deg against a
        reported 0 deg floor) and carry a stuck controller trajectory flag
        (motion_status=1) that blocks planning. One disclosed stationary hold
        at the pose nudged 1500 mdeg inside the limits clears both; the arm
        moves at most the correction itself and is verified arrived and idle.
        """
        state = driver.get_state()
        stuck = int(driver.arm.GetArmStatus().arm_status.motion_status) != 0
        bounds = driver.joint_bounds_deg()
        nudged = tuple(
            max(round(low * 1000) + 1500, min(round(high * 1000) - 1500, round(q * 1000)))
            if (high - low) > 3 else round(q * 1000)
            for q, (low, high) in zip(state.joints_deg, bounds))
        adjustment = max(abs((t - round(b * 1000)) / 1000)
                         for t, b in zip(nudged, state.joints_deg))
        if not stuck and adjustment <= 0.05:
            return
        if adjustment > 3:
            raise RuntimeError('机械臂超出有效限位超过 3°；请先检查实物姿态')
        time.sleep(.4)
        again = driver.get_state()
        if max(abs(a - b) for a, b in zip(again.joints_deg, state.joints_deg)) > .2:
            raise RuntimeError('arm is moving; refusing boundary hold')
        with driver._send_lock:
            self.runtime.require_motion_permission()
            driver.arm.MotionCtrl_2(0x01, 0x01, 1, 0x00)
            self.runtime.require_motion_permission()
            driver.arm.JointCtrl(*nudged)
        deadline = time.monotonic() + 12
        target_deg = tuple(t / 1000 for t in nudged)
        while time.monotonic() < deadline:
            state = driver.get_state()
            arrived = all(abs(a - b) <= .8 for a, b in zip(state.joints_deg, target_deg))
            if arrived and int(driver.arm.GetArmStatus().arm_status.motion_status) == 0:
                print(f"[take_control] boundary hold settled at {list(state.joints_deg)} "
                      f"(max correction {adjustment:.2f} deg)", flush=True)
                return
            time.sleep(.3)
        raise RuntimeError('boundary hold did not settle; refusing to plan')

    @contextmanager
    def _prepare(self, target):
        self.runtime.require_motion_permission()
        if self._stopping():
            raise RuntimeError('MoveIt 动作已取消')
        from agilex.piper.mac_can import linux_adapters

        serial, port, bus, address = target
        # The dropdown probe found this arm moments ago; open it now on demand.
        driver = self.runtime.receiver(serial)
        if driver is None:
            driver = self.runtime.connected(planner_serial=serial, retry=True)
        if driver.usb_serial != serial or linux_adapters().get(serial) != (port, bus, address):
            raise RuntimeError('PiPER USB 设备已变化，请重新检测并选择端口')
        # One canvas action owns the whole take-control workflow so a decision
        # core never needs a second tool call before motion: a teaching arm
        # exits holding its measured pose, a standby arm enters CAN control,
        # and a disabled arm enables exactly where it stands (disclosed
        # boundary corrections only; none of these steps move the arm).
        self._take_control(driver)
        require_controller_idle(driver)
        if not driver.stationary():
            raise RuntimeError('机械臂必须静止才能开始规划')
        self.start_state, self.gripper_width = self._sample(driver)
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

    def run(self, target, pose, speed_percent):
        # The stock fingers share a tip plane at +135.8 mm on link6 Z.
        # Transform the requested jaw midpoint into the flange pose for IK.
        roll, pitch, yaw = map(math.radians, pose[3:])
        cr, sr = math.cos(roll), math.sin(roll)
        cp, sp = math.cos(pitch), math.sin(pitch)
        cy, sy = math.cos(yaw), math.sin(yaw)
        axis = (cy*sp*cr + sy*sr, sy*sp*cr - cy*sr, cp*cr)
        flange = tuple(p - .1358*d for p, d in zip(pose[:3], axis)) + tuple(pose[3:])
        with self._prepare(target):
            return super().run('arm', flange, speed_percent)

    def reset(self, target, speed_percent):
        with self._prepare(target):
            return super().reset('arm', speed_percent)

    def _goal(self, side, speed_percent):
        goal = super()._goal(side, speed_percent)
        from geometry_msgs.msg import Pose
        from moveit_msgs.msg import CollisionObject
        from shape_msgs.msg import SolidPrimitive

        # Bench edge at base X=0. Cover the forward workspace below Z=0;
        # leave the rear workspace open. Applies to pose and joint goals.
        table = CollisionObject()
        table.id = 'piper_front_table'
        table.header.frame_id = self.settings['base_frame']
        table.operation = CollisionObject.ADD
        block = SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[2., 4., 2.])
        center = Pose()
        center.orientation.w = 1.
        center.position.x, center.position.z = 1., -1.
        table.primitives, table.primitive_poses = [block], [center]
        scene = goal.planning_options.planning_scene_diff
        scene.is_diff = scene.robot_state.is_diff = True
        scene.world.collision_objects.append(table)
        goal.request.start_state.is_diff = False
        goal.request.start_state.joint_state = self.start_state
        # OMPL goal sampling can fail sporadically near joint-limit regions;
        # let move_group retry its planner before surfacing an error.
        goal.planning_options.replan = True
        goal.planning_options.replan_attempts = 3
        self.speed_percent = speed_percent
        return goal

    def _result(self, result, code):
        driver = self.driver
        start = tuple(map(math.degrees, self.start_state.position[:6]))
        trajectory = result.planned_trajectory.joint_trajectory

        def check_progress():
            if self._stopping():
                raise RuntimeError('PiPER 轨迹执行已取消')
            if time.monotonic() >= self.deadline:
                raise TimeoutError('PiPER 轨迹执行超时')
            gripper = driver.get_gripper()
            if gripper.error_code or not math.isfinite(gripper.width_mm) or abs(gripper.width_mm - self.gripper_width) > 1:
                raise RuntimeError('夹爪状态已变化，PiPER 轨迹已取消')

        self.runtime.require_motion_permission()
        check_progress()
        actual = checked_state(driver, ready=True).joints_deg
        require_controller_idle(driver)
        if max(abs(value - initial) for value, initial in zip(actual, start)) > .5:
            raise RuntimeError('规划期间机械臂位置发生变化，请重新执行')
        path = planned_path(trajectory, start, driver.joint_bounds_deg(), measured=actual,
                            max_delta_deg=self.settings['max_path_radius_deg'])
        # Start interpolation from measured feedback so small planning drift
        # cannot turn into an instantaneous first step.
        path[0] = actual
        durations = segment_times(trajectory.points, path, interp_speed(self.speed_percent))
        # execute_target owns a hard 60 s movement budget. Refuse here, before
        # any command, what that budget could only abandon mid-air.
        budget = min(self.deadline - time.monotonic(), MOVEMENT_TIMEOUT_SECONDS - 5)
        if sum(durations) + .5 > budget:
            raise RuntimeError('按当前速度执行需 %.0f 秒，超过 %.0f 秒预算；请提高速度百分比或选择更近的目标，未下发运动指令'
                               % (sum(durations) + .5, budget))
        traversed = any(abs(goal - q) > .05 for point in path[1:] for goal, q in zip(point, actual))
        # Streaming targets advance up to interp_speed() deg/s; the controller
        # needs a proportional lag budget or a fast 100% move aborts on the
        # fixed 3° gate. Slow moves keep 3°.
        follow_tolerance = max(3.0, interp_speed(self.speed_percent) * .5)
        if traversed:
            outcome = execute_target(
                driver, path[-1], controller_speed_rate(self.speed_percent), 'joints',
                require_permission=self.runtime.require_motion_permission, check_progress=check_progress,
                intermediate_joints=intermediate_joints(driver, path, durations, follow_tolerance),
                clock=time.monotonic, sleep=time.sleep)
            actual = outcome['actual']
        return {**super()._result(result, code), 'joints_deg': list(actual),
                'motion_commanded': traversed}

    def stop(self):
        result = super().stop()
        driver = self.driver
        if driver is not None:
            # Drain a submission that already passed its last cancellation check.
            with driver._send_lock:
                return result
        return result

    def close(self):
        try:
            if self.process is not None and self.process.poll() is None:
                self.process.terminate()
                try:
                    self.process.wait(timeout=3)
                except subprocess.TimeoutExpired:
                    self.process.kill()
                    self.process.wait()
        finally:
            try:
                if self.process is not None:
                    self.params_dir.cleanup()
            finally:
                super().close()
