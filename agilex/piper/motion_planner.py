"""MoveIt 2 pose planner card for USB-connected PiPER arms."""

import math
import os
import threading
import time

from common.vendor_runtime import action_schema, tool
from agilex.piper.completion import run_async
from agilex.piper.mac_can import linux_adapters

JOINT_NAMES = tuple(f'joint{i}' for i in range(1, 7))


def _finite_number(value, name):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise ValueError(f'{name} 必须是有限数字')
    return float(value)


def rpy_quaternion(roll, pitch, yaw):
    """Return x/y/z/w for Rz(yaw) * Ry(pitch) * Rx(roll), inputs in degrees."""
    roll, pitch, yaw = (math.radians(_finite_number(value, name))
                        for value, name in ((roll, 'roll'), (pitch, 'pitch'), (yaw, 'yaw')))
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return (sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy,
            cr * cp * cy + sr * sp * sy)


def _name(value, field):
    if not isinstance(value, str) or not value.strip():
        raise ValueError(f'motion_planner.{field} 必须是非空字符串')
    return value.strip()


def _side_names(raw, field, default):
    mapping = raw.get(field, default)
    if not isinstance(mapping, dict) or set(mapping) - {'left', 'right'}:
        raise ValueError(f'motion_planner.{field} 只能配置 left 和 right')
    return {side: _name(value, f'{field}.{side}') for side, value in mapping.items()}


def _external_groups(raw, enabled):
    groups = _side_names(raw, 'groups', {'left': 'arm'})
    if enabled and not groups:
        raise ValueError('启用 motion_planner 时至少配置一侧的 MoveIt planning group')
    joint_names = raw.get('joint_names', {})
    if not isinstance(joint_names, dict):
        raise ValueError('motion_planner.joint_names 必须按 left/right 配置')
    clean_joints = {}
    for side, names in joint_names.items():
        if side not in {'left', 'right'} or not isinstance(names, list) or len(names) != 6 \
                or not all(isinstance(name, str) and name.strip() for name in names):
            raise ValueError('每侧 motion_planner.joint_names 必须是六个非空关节名')
        clean_joints[side] = [name.strip() for name in names]
        if len(set(clean_joints[side])) != 6:
            raise ValueError(f'motion_planner.joint_names.{side} 包含重复关节名')
    links = _side_names(raw, 'end_effector_links', {})
    if enabled:
        missing_links = set(groups) - set(links)
        missing_joints = set(groups) - set(clean_joints)
        if missing_links or missing_joints:
            raise ValueError('每个已启用机械臂都必须配置末端 link 和六个回正关节名')
    return groups, links, clean_joints


def planner_settings(config):
    raw = config.get('motion_planner', {})
    if not isinstance(raw, dict):
        raise ValueError('motion_planner 配置必须是对象')
    enabled = raw.get('enabled', False)
    if type(enabled) is not bool:
        raise ValueError('motion_planner.enabled 必须是布尔值')
    backend = raw.get('backend', 'external')
    if backend not in ('bundled', 'external'):
        raise ValueError('motion_planner.backend 必须为 bundled 或 external')
    if backend == 'bundled':
        # Each USB target uses the same stock model in its own base_link.
        groups, links, clean_joints = {'arm': 'arm'}, {'arm': 'link6'}, {'arm': list(JOINT_NAMES)}
        raw = {**raw, 'base_frame': 'base_link'}
    else:
        groups, links, clean_joints = _external_groups(raw, enabled)
    values = dict(enabled=enabled, backend=backend, groups=groups, joint_names=clean_joints,
                  base_frame=_name(raw.get('base_frame', 'base_link'), 'base_frame'),
                  end_effector_links=links,
                  action_name=_name(raw.get('action_name', '/move_action'), 'action_name'),
                  planning_time=_finite_number(raw.get('planning_time', 5), 'planning_time'),
                  execution_timeout=_finite_number(raw.get('execution_timeout', 60), 'execution_timeout'))
    if not 0.1 <= values['planning_time'] <= 30 or not 1 <= values['execution_timeout'] <= 300:
        raise ValueError('planning_time 必须在 [0.1,30] 秒，execution_timeout 必须在 [1,300] 秒')
    return values


class UnconfirmedMotion(RuntimeError):
    """External goal may still be active after the RPC deadline."""


class MoveItBackend:
    """Small action client; the separately launched MoveIt stack owns planning/execution."""

    SUCCESS = 1
    plan_only = False
    server_timeout = 5

    def __init__(self, ros2, settings):
        from rclpy.action import ActionClient
        from rclpy.node import Node
        from moveit_msgs.action import MoveGroup

        self.ros2, self.settings = ros2, settings
        self.node = Node('piper_motion_planner', context=ros2.ctx_robot,
                         start_parameter_services=False)
        self.client = ActionClient(self.node, MoveGroup, settings['action_name'])
        self._lock = threading.RLock()
        self._inflight = False
        self._cancel_requested = False
        self._unsafe = False
        self._closed = False
        ros2.executor_robot.add_node(self.node)

    _runtime_cancel = None

    def _stopping(self):
        return self._cancel_requested or (self._runtime_cancel is not None and self._runtime_cancel.is_set())

    def arm(self, runtime_cancel):
        """Clear an old stop request only when accepting a new serialized action."""
        with self._lock:
            if self._unsafe:
                raise RuntimeError('MoveIt 取消未确认；拒绝新动作，请先确认机械臂已停止并重启卡片')
            self._runtime_cancel = runtime_cancel
            self._cancel_requested = False

    def _cancel_and_wait(self, handle, terminal):
        cancellation_error = None
        try:
            response = self._wait(handle.cancel_goal_async(), 3)
            if not response.goals_canceling and not terminal.done():
                cancellation_error = RuntimeError('MoveIt 未确认取消请求')
        except BaseException as error:
            cancellation_error = error
        self._wait(terminal, 10)
        if cancellation_error is not None:
            raise RuntimeError('MoveIt 取消请求未确认，但目标现已进入终态') from cancellation_error

    @staticmethod
    def _cancel_late_goal(future):
        if not future.cancelled() and future.exception() is None:
            handle = future.result()
            if handle is not None and handle.accepted:
                handle.cancel_goal_async()

    @staticmethod
    def _wait(future, timeout):
        deadline = time.monotonic() + timeout
        while not future.done() and time.monotonic() < deadline:
            time.sleep(.01)
        if not future.done():
            raise TimeoutError('MoveIt 响应超时')
        return future.result()

    def _goal(self, side, speed_percent):
        from moveit_msgs.action import MoveGroup

        goal = MoveGroup.Goal()
        request = goal.request
        request.group_name = self.settings['groups'][side]
        request.allowed_planning_time = self.settings['planning_time']
        request.num_planning_attempts = 1
        scale = max(.01, speed_percent / 100.)
        request.max_velocity_scaling_factor = scale
        request.max_acceleration_scaling_factor = scale
        request.start_state.is_diff = True
        goal.planning_options.plan_only = self.plan_only
        goal.planning_options.replan = False
        goal.planning_options.look_around = False
        goal.planning_options.planning_scene_diff.is_diff = True
        goal.planning_options.planning_scene_diff.robot_state.is_diff = True
        return goal

    @staticmethod
    def _terminal(future):
        from action_msgs.msg import GoalStatus

        return (future is not None and future.done() and not future.cancelled()
                and future.exception() is None and getattr(future.result(), 'status', None) in
                (GoalStatus.STATUS_SUCCEEDED, GoalStatus.STATUS_CANCELED, GoalStatus.STATUS_ABORTED))

    def _execute(self, goal):
        from action_msgs.msg import GoalStatus

        with self._lock:
            if self._closed:
                raise RuntimeError('MoveIt 客户端已停止')
            if self._unsafe:
                raise RuntimeError('MoveIt 取消状态未确认；拒绝新动作')
            self._inflight = True
        submitted = handle = terminal = None
        submission_started = False
        try:
            if not self.client.wait_for_server(timeout_sec=self.server_timeout):
                raise RuntimeError('MoveIt /move_action 不可用；请先启动对应 PiPER MoveIt 2 配置')
            with self._lock:
                if self._stopping() or self._closed:
                    raise RuntimeError('MoveIt 动作已在目标提交前取消')
                submission_started = True
                submitted = self.client.send_goal_async(goal)
            handle = self._wait(submitted, 5)
            if handle is None or not handle.accepted:
                raise RuntimeError('MoveIt 拒绝了轨迹规划目标')
            terminal = handle.get_result_async()
            deadline = time.monotonic() + self.settings['execution_timeout']
            while not terminal.done():
                stopping = self._stopping()
                if stopping or time.monotonic() >= deadline:
                    self._cancel_and_wait(handle, terminal)
                    if stopping:
                        raise RuntimeError('MoveIt 目标已按停止请求取消')
                    raise TimeoutError('MoveIt 执行超时，目标已取消并进入终态')
                time.sleep(.01)
            outcome = terminal.result()
            if not self.plan_only and not self._terminal(terminal):
                raise RuntimeError('MoveIt 返回无效的目标终态')
        except BaseException as error:
            # Releasing the worker must never give a second card permission to
            # move an arm whose external goal may still be running.
            rejected = handle is not None and not handle.accepted
            if self.plan_only or not submission_started or rejected or self._terminal(terminal):
                raise
            with self._lock:
                self._unsafe = True
            try:
                if handle is None and submitted is not None:
                    submitted.add_done_callback(self._cancel_late_goal)
                elif handle is not None and terminal is None:
                    handle.cancel_goal_async()
            except Exception as cancel_error:
                error = cancel_error
            raise UnconfirmedMotion('MoveIt 运动终态未确认，已锁定控制。请现场核实停止后重启驱动') from error
        finally:
            with self._lock:
                self._inflight = False
        result = outcome.result
        code = int(result.error_code.val)
        if outcome.status != GoalStatus.STATUS_SUCCEEDED or code != self.SUCCESS:
            raise RuntimeError(f'MoveIt 规划或执行失败（action_status={outcome.status}, error_code={code}）')
        return self._result(result, code)

    def _result(self, result, code):
        points = result.planned_trajectory.joint_trajectory.points
        return {'state': 'completed', 'moveit_error_code': code,
                'planning_time_s': float(result.planning_time), 'trajectory_points': len(points)}

    def run(self, side, pose, speed_percent):
        from geometry_msgs.msg import PoseStamped
        from moveit_msgs.msg import Constraints, OrientationConstraint, PositionConstraint
        from shape_msgs.msg import SolidPrimitive

        goal = self._goal(side, speed_percent)
        stamped = PoseStamped()
        stamped.header.frame_id = self.settings['base_frame']
        stamped.header.stamp = self.node.get_clock().now().to_msg()
        stamped.pose.position.x, stamped.pose.position.y, stamped.pose.position.z = pose[:3]
        (stamped.pose.orientation.x, stamped.pose.orientation.y,
         stamped.pose.orientation.z, stamped.pose.orientation.w) = rpy_quaternion(*pose[3:])
        position = PositionConstraint()
        position.header = stamped.header
        position.link_name = self.settings['end_effector_links'].get(side, '')
        position.weight = 1.
        position.constraint_region.primitives = [SolidPrimitive(type=SolidPrimitive.SPHERE,
                                                                  dimensions=[.002])]
        position.constraint_region.primitive_poses = [stamped.pose]
        orientation = OrientationConstraint()
        orientation.header = stamped.header
        orientation.link_name = position.link_name
        orientation.orientation = stamped.pose.orientation
        orientation.absolute_x_axis_tolerance = orientation.absolute_y_axis_tolerance = .01
        orientation.absolute_z_axis_tolerance = .01
        orientation.weight = 1.
        goal.request.goal_constraints = [Constraints(position_constraints=[position],
                                                       orientation_constraints=[orientation])]
        return self._execute(goal)

    def reset(self, side, speed_percent):
        from moveit_msgs.msg import Constraints, JointConstraint

        names = self.settings['joint_names'].get(side)
        if names is None:
            raise RuntimeError(f'{side} 未配置六个回正关节名，拒绝发送 reset')
        goal = self._goal(side, speed_percent)
        goal.request.goal_constraints = [Constraints(joint_constraints=[
            JointConstraint(joint_name=name, position=0., tolerance_above=.001,
                            tolerance_below=.001, weight=1.) for name in names])]
        return self._execute(goal)

    def stop(self):
        with self._lock:
            self._cancel_requested = True
            stopping = self._inflight or self._unsafe
        return {'state': 'stopping' if stopping else 'idle', 'operation_stopping': stopping}

    def close(self):
        self._closed = True
        try:
            self.stop()
        finally:
            self.ros2.executor_robot.remove_node(self.node)
            self.node.destroy_node()


class PiperMotionPlanner:
    NAME = 'motion_planner'

    def __init__(self, runtime, ros2=None, backend_factory=MoveItBackend):
        self.runtime, self.ros2 = runtime, ros2
        self.settings = planner_settings(runtime.config)
        self.backend_factory = backend_factory
        self.backend = None
        self._lock = threading.RLock()
        self._pending = False
        self._closing = False
        self._defer_close = False
        self._idle = threading.Condition(self._lock)
        self._stop_requested = threading.Event()
        self._last_result = None
        self.usb = self.settings['backend'] == 'bundled'
        self.target_key = 'usb_port' if self.usb else 'arm_side'
        self.adapters = {}
        self.discovery_errors = {}
        if self.usb and self.settings['enabled']:
            self._discover()

    def _discover(self):
        # Only open individually mapped adapters approved at deployment.
        # connect() waits for fresh PiPER status, six joints and six motors.
        allowed = os.environ.get('PIPER_PLANNER_USB_SERIALS') or self.runtime.config.get('usb_serial') or ''
        available = linux_adapters()
        for serial in dict.fromkeys(filter(None, allowed.split(','))):
            if serial not in available:
                self.discovery_errors[serial] = 'USB-CAN 不可用或序列号重复'
                continue
            try:
                driver = self.runtime.connected(planner_serial=serial)
                driver.get_state()
            except Exception as exc:
                self.discovery_errors[serial] = str(exc)
                continue
            port, bus, address = available[serial]
            # Canvas shows the port but persists the adapter identity.
            self.adapters[f'{port}@{serial}'] = ((serial, port, bus, address), driver)

    def _ports(self, errors=None):
        # Listing tools must never reconnect a receiver (including on Stop).
        current = linux_adapters() if self.adapters else {}
        ports = {}
        for key, ((serial, port, bus, address), driver) in self.adapters.items():
            if current.get(serial) != (port, bus, address):
                if errors is not None:
                    errors[serial] = 'USB 设备已变化，请重新检测并部署'
                continue
            try:
                driver.get_state()
            except Exception as exc:
                if errors is not None:
                    errors[serial] = str(exc)
                continue
            ports[key] = port
        return ports

    def get_tools(self):
        english = getattr(self.runtime, 'interface_language', None) == 'en'
        actions = {'run': ([self.target_key, 'x', 'y', 'z', 'roll', 'pitch', 'yaw', 'speed_percent'],
                           'Plan and execute to the target pose' if english else '规划并执行到目标位姿'),
                   'reset': ([self.target_key, 'speed_percent'],
                             'Plan and execute a return-to-zero trajectory' if english else '规划并执行回正轨迹'),
                   'stop': ([], 'Stop the card and request cancellation' if english else '停止卡片并请求取消轨迹'),
                   'start': ([], 'Start the card without motion' if english else '启动卡片；不移动'),
                   'info': ([], 'Read planner status' if english else '查看状态')}
        if self.usb:
            ports = self._ports()
            target = {'type': 'string', 'enum': list(ports),
                      'title': 'USB port' if english else '机械臂 USB 端口'}
            if ports:
                target['oneOf'] = [{'const': key, 'title': port} for key, port in ports.items()]
        else:
            sides = list(self.settings['groups']) or ['left', 'right']
            target = {'type': 'string', 'enum': sides, 'default': sides[0],
                      'title': 'Arm side' if english else '机械臂'}
        props = {self.target_key: target,
                 'x': {'type': 'number', 'title': 'X (m, base frame)' if english else 'X（m，相对基座）'},
                 'y': {'type': 'number', 'title': 'Y (m, base frame)' if english else 'Y（m，相对基座）'},
                 'z': {'type': 'number', 'title': 'Z (m, base frame)' if english else 'Z（m，相对基座）'},
                 'roll': {'type': 'number', 'minimum': -180, 'maximum': 180, 'title': 'Roll（°）'},
                 'pitch': {'type': 'number', 'minimum': -180, 'maximum': 180, 'title': 'Pitch（°）'},
                 'yaw': {'type': 'number', 'minimum': -180, 'maximum': 180, 'title': 'Yaw（°）'},
                 'speed_percent': {'type': 'integer', 'minimum': 0, 'maximum': 100,
                                   'default': 10, 'title': 'Speed (%)' if english else '速度（%）'}}
        if english:
            for key in ('roll', 'pitch', 'yaw'):
                props[key]['title'] = key.capitalize() + ' (deg)'
        # Canvas hides lifecycle actions and uses descriptions as placeholders
        # and label tooltips. Keep units visible in the selected action too.
        actions['stop_motion'] = ([], 'Cancel the active MoveIt trajectory' if english else '取消当前 MoveIt 轨迹')
        labels = {
            'run': 'Run · XYZ (m) · RPY (°) · Speed (%)' if english else 'run · 目标位置 (m) · 姿态 (°) · 速度 (%)',
            'reset': 'Reset · Speed (%)' if english else 'reset · 回正 · 速度 (%)',
            'stop_motion': 'Stop trajectory' if english else '停止轨迹 (stop)',
        }
        for axis in ('x', 'y', 'z'):
            props[axis]['description'] = (f'{axis.upper()} target (m, base frame)' if english
                                          else f'{axis.upper()} 目标位置（米 m，基座坐标系）')
        for key, name in [('roll', '翻滚角'), ('pitch', '俯仰角'), ('yaw', '偏航角')]:
            props[key]['description'] = f"{key.capitalize() if english else name} (°) −180 … 180"
        props['speed_percent']['description'] = ('Speed 0–100% (0 maps to 1%)' if english
                                                 else '速度 0–100%（0 按 1% 执行）')
        if self.usb and not ports:
            for action in ('run', 'reset'):
                labels[action] += ' · No PiPER USB' if english else ' · 未检测到 PiPER'
        schema = action_schema(actions, props)
        schema['properties']['action']['oneOf'] = [
            {'const': key, 'title': labels.get(key, key)} for key in actions
        ]
        schema['additionalProperties'] = False
        schema['x-manual-execution'] = True
        schema['x-resource'] = 'arm'
        schema['x-is-dangerous'] = True
        schema['x-completion'] = {
            'actions': ['run', 'reset'],
            'timeout': math.ceil(self.settings['execution_timeout'] + self.settings['planning_time']
                                 + (35 if self.settings['backend'] == 'bundled' else 10)),
        }
        schema['x-hooks'] = {hook: {'action': 'stop_motion'}
                             for hook in ('on_interrupt_motion', 'on_interrupt_all')}
        description = ('Collision-aware planning through MoveIt 2; controls only explicitly configured PiPER arms.'
                       if english else '使用 MoveIt 2 进行碰撞感知轨迹规划；只控制配置绑定的 PiPER 机械臂。')
        definition = tool(self.NAME, 'actuator', description, schema)
        definition['title'] = 'PiPER motion planner' if english else 'PiPER 运动轨迹规划器'
        return [definition]

    def _client(self):
        if not self.settings['enabled']:
            raise RuntimeError('motion_planner 未启用；请先配置 MoveIt 规划组并启动 move_group')
        with self._lock:
            if self.backend is None:
                if self.ros2 is None:
                    raise RuntimeError('ROS 2 不可用，无法连接 MoveIt')
                if self.settings['backend'] == 'bundled':
                    from agilex.piper.moveit_bundled import BundledMoveItBackend

                    self.backend = BundledMoveItBackend(self.runtime, self.ros2, self.settings)
                else:
                    self.backend = self.backend_factory(self.ros2, self.settings)
            return self.backend

    def start(self):
        return self.info()

    def stop(self):
        """Bundle shutdown. Canvas stop actions only cancel the current goal."""
        self.close()

    def _request_stop(self):
        with self._lock:
            backend = self.backend
            pending = self._pending
            if pending:
                self._stop_requested.set()
            if backend is not None:
                result = backend.stop()
                if not pending or result.get('operation_stopping'):
                    return result
        return {'state': 'stopping' if pending else 'idle', 'operation_stopping': pending}

    def _blockers(self, ports):
        reasons = []
        if getattr(self.runtime, 'motion_interlock', None):
            reasons.append(self.runtime.motion_interlock)
        try:
            self.runtime.require_motion_permission()
        except RuntimeError as error:
            if getattr(self.runtime, 'motion_enabled', None) is False:
                reasons.append('部署已禁用运动，请由操作员核实 PIPER_MOTION_ENABLED=1 并重新创建驱动容器'
                               if getattr(self.runtime, 'interface_language', None) != 'en' else str(error))
            else:
                reasons.append(str(error))
        if not self.settings['enabled']:
            reasons.append('motion_planner 未启用，请核对 MoveIt 配置及 motion_planner.enabled=true')
        if self.usb and not ports:
            reasons.append('未检测到有效 PiPER 反馈，请核对 USB-CAN 接线并重新部署')
        return reasons

    def info(self):
        errors = dict(self.discovery_errors)
        ports = self._ports(errors) if self.usb else None
        reasons = self._blockers(ports)
        return {'state': 'disabled' if reasons else 'ready',
                'blockers': reasons, 'planner_enabled': self.settings['enabled'],
                'motion_enabled': getattr(self.runtime, 'motion_enabled', None),
                **({'usb_ports': list(ports.values()), 'usb_errors': errors}
                   if self.usb else {'configured_sides': sorted(self.settings['groups'])}),
                'moveit_backend': self.settings['backend'],
                'moveit_action': (self.settings['action_name'] if self.settings['backend'] == 'external'
                                  else None),
                'busy': self._pending,
                'last_result': self._last_result}

    def dispatch(self, action, args):
        # Existing dashboard cards can still send their saved confirmation field.
        allowed = {'motion_confirmation', '_tool_name', 'instance_id', 'arm_side', 'x', 'y', 'z', 'roll', 'pitch', 'yaw', 'speed_percent'}
        if self.usb:
            allowed.add('usb_port')
        if set(args) - allowed:
            raise ValueError('运动轨迹规划器收到未知参数')
        if action == 'start':
            return self.start()
        if action == 'stop':
            # The lifecycle state does not certify that the arm is stationary.
            result = self._request_stop()
            return {'state': 'idle', 'operation_stopping': result['operation_stopping']}
        if action == 'stop_motion':
            return self._request_stop()
        if action == 'info':
            return self.info()
        if action not in {'run', 'reset'}:
            raise ValueError('运动轨迹规划器仅支持 run/reset/stop_motion/stop/start/info')
        ports = self._ports() if self.usb else None
        reasons = self._blockers(ports)
        if reasons:
            raise RuntimeError(' / '.join(reasons))
        args = self._motion_args(action, args, ports)
        with self._lock:
            if self._closing:
                raise RuntimeError('MoveIt 正在关闭')
            if self._pending:
                raise RuntimeError('已有 MoveIt 轨迹正在规划或执行；请等待完成或调用 stop')
            # A previous worker can still be publishing its ACP result.
            cancel_event = self._stop_requested = threading.Event()
            self._pending = True
        try:
            return run_async(self.runtime, self.NAME, action, args,
                             error_text=str, execute=self._dispatch_sync, cancel_event=cancel_event)
        except BaseException:
            self._finish(cancel_event)
            raise

    def _motion_args(self, action, args, ports):
        side = args.get(self.target_key)
        if self.usb:
            if 'arm_side' in args or not isinstance(side, str) or side not in ports:
                raise ValueError('请在新版卡片选择当前可用的 PiPER USB 端口')
        elif side is None and len(self.settings['groups']) == 1:
            side = next(iter(self.settings['groups']))
        if not self.usb and side not in self.settings['groups']:
            raise ValueError(f'{side or "所选机械臂"} 未绑定 MoveIt planning group')
        speed = args.get('speed_percent')
        if type(speed) is not int or not 0 <= speed <= 100:
            raise ValueError('speed_percent 必须是 0–100 的整数')
        pose = None if action == 'reset' else tuple(
            _finite_number(args.get(key), key) for key in ('x', 'y', 'z', 'roll', 'pitch', 'yaw'))
        if pose and any(abs(angle) > 180 for angle in pose[3:]):
            raise ValueError('roll、pitch、yaw 必须在 -180 到 180 度之间')
        return dict(side=side, speed=speed, pose=pose)

    def _dispatch_sync(self, action, args):
        # run_async already owns the shared arm reservation.
        side, speed = args['side'], args['speed']
        try:
            self.runtime.require_motion_permission()
            client = self._client()
            with self._lock:
                if hasattr(client, 'arm'):
                    client.arm(self.runtime.cancel)
            if self._stop_requested.is_set() or self.runtime.cancel.is_set():
                raise RuntimeError('MoveIt 动作已在目标提交前取消')
            if self.usb and side not in self._ports():
                raise RuntimeError('USB 设备已变化，请重新部署并选择端口')
            target = self.adapters[side][0] if self.usb else side
            result = client.reset(target, speed) if action == 'reset' else client.run(target, args['pose'], speed)
            self._last_result = {**result, 'action': action, self.target_key: target[1] if self.usb else side,
                                 'speed_percent': speed}
            return self._last_result
        except UnconfirmedMotion as error:
            self.runtime.motion_interlock = str(error)
            raise
        finally:
            self._finish(self._stop_requested)

    def _finish(self, event):
        with self._idle:
            if self._stop_requested is not event or not self._pending:
                return
            self._pending = False
            self._idle.notify_all()
            if not self._defer_close:
                return
        self.close()

    def close(self):
        with self._idle:
            self._closing = True
            self._request_stop()
            # Keep the node spinning until the worker has observed termination.
            if not self._idle.wait_for(lambda: not self._pending, timeout=25):
                self._defer_close = True
                raise TimeoutError('MoveIt 工作线程尚未停止，将在线程结束后清理')
            backend, self.backend = self.backend, None
        if backend is not None:
            backend.close()
