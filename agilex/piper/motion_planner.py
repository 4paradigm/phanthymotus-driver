"""MoveIt 2 pose planner card for USB-connected PiPER arms."""

import math
import threading
import time

from common.vendor_runtime import action_schema, tool
from agilex.piper.completion import UnconfirmedMotion, run_async
from agilex.piper.mac_can import linux_adapters

POSE_FIELDS = ('x', 'y', 'z', 'roll', 'pitch', 'yaw')
JOINT_NAMES = tuple(f'joint{i}' for i in range(1, 7))
# Joint, motor and status frames a powered PiPER streams on its CAN bus. The
# dropdown probe treats one of these as proof of a connected arm; other CAN
# traffic never lists a port.
PIPER_FEEDBACK_IDS = frozenset((0x2A1, 0x2A5, 0x2A6, 0x2A7, *range(0x261, 0x267)))

# moveit_msgs/MoveItErrorCodes values seen on this bench, translated for the
# operator; unmapped codes keep the raw number.
MOVEIT_ERROR_HINTS = {
    -1: 'MoveIt 规划失败',
    -2: 'MoveIt 认为轨迹无效，已丢弃；请重试',
    -3: '规划期间机械臂状态发生变化，轨迹已失效；请重试',
    -6: '规划或执行超时；请重试或提高速度百分比',
    -12: '目标位置与碰撞模型冲突；请检查机械臂周边空间',
    -10: '起始状态处于碰撞；请检查机械臂周边空间',
    -26: '起始关节状态无效；请确认机械臂反馈正常后重试',
    -27: '目标位姿超出机械臂可达范围（受关节限位/工作空间约束）；请调整坐标或朝向',
    -31: '该位姿无逆运动学解；请调整位置或姿态',
}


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


def _external_groups(raw, enabled):
    def mapping(field, default=None):
        values = raw.get(field, default if default is not None else {})
        if not isinstance(values, dict) or values.keys() - {'left', 'right'}:
            raise ValueError(f'motion_planner.{field} 只能配置 left 和 right')
        return values

    groups = {k: _name(v, f'groups.{k}') for k, v in mapping('groups', {'left': 'arm'}).items()}
    links = {k: _name(v, f'end_effector_links.{k}') for k, v in mapping('end_effector_links').items()}
    joints = {}
    for side, names in mapping('joint_names').items():
        if not isinstance(names, list) or len(names) != 6:
            raise ValueError('每侧 motion_planner.joint_names 必须是六个非空关节名')
        joints[side] = [_name(name, f'joint_names.{side}') for name in names]
        if len(set(joints[side])) != 6:
            raise ValueError(f'motion_planner.joint_names.{side} 包含重复关节名')
    if enabled and not groups:
        raise ValueError('启用 motion_planner 时至少配置一侧的 MoveIt planning group')
    if enabled and not groups.keys() <= links.keys() & joints.keys():
        raise ValueError('每个已启用机械臂都必须配置末端 link 和六个回正关节名')
    return groups, links, joints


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
                  execution_timeout=_finite_number(raw.get('execution_timeout', 60), 'execution_timeout'),
                  max_path_radius_deg=_finite_number(raw.get('max_path_radius_deg', 12), 'max_path_radius_deg'),
                  domain_id=int(config.get('ros', {}).get('robot_domain_id', 0)))
    if not 0.1 <= values['planning_time'] <= 30 or not 1 <= values['execution_timeout'] <= 300:
        raise ValueError('planning_time 必须在 [0.1,30] 秒，execution_timeout 必须在 [1,300] 秒')
    if not 1 <= values['max_path_radius_deg'] <= 180:
        raise ValueError('max_path_radius_deg 必须在 [1,180] 度')
    return values


class MoveItBackend:
    """Small action client; the separately launched MoveIt stack owns planning/execution."""

    SUCCESS = 1
    plan_only = False
    server_timeout = 5
    accept_timeout, cancel_timeout, terminal_timeout = 5, 3, 10

    def __init__(self, ros2, settings):
        import rclpy
        from rclpy.action import ActionClient
        from rclpy.context import Context
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.node import Node
        from moveit_msgs.action import MoveGroup

        self.ros2, self.settings = ros2, settings
        # A dedicated single-context executor. Sharing the driver process's
        # multi-context executor reliably drops move_group's action responses
        # on ARM64: the goal is accepted and the plan computed, but the
        # response never routes back to this client (verified live on the
        # bench 2026-12-16; a minimal same-container service pair passes, so
        # the two same-domain rclpy contexts in one process are the trigger).
        # The context is pinned to the move_group child's domain.
        self.context = Context()
        rclpy.init(context=self.context, domain_id=int(settings.get('domain_id', 0)))
        self.node = Node('piper_motion_planner', context=self.context,
                         start_parameter_services=False)
        self.client = ActionClient(self.node, MoveGroup, settings['action_name'])
        self.executor = SingleThreadedExecutor(context=self.context)
        self.executor.add_node(self.node)
        self._closed = False
        threading.Thread(target=self._spin, daemon=True).start()
        self._lock = threading.RLock()
        self._inflight = self._cancel_requested = self._unsafe = False

    def _spin(self):
        import rclpy
        while not self._closed and rclpy.ok(context=self.context):
            self.executor.spin_once(timeout_sec=.1)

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
            response = self._wait(handle.cancel_goal_async(), self.cancel_timeout)
            if not response.goals_canceling and not terminal.done():
                cancellation_error = RuntimeError('MoveIt 未确认取消请求')
        except BaseException as error:
            cancellation_error = error
        self._wait(terminal, self.terminal_timeout)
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
        request.max_velocity_scaling_factor = request.max_acceleration_scaling_factor = scale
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
            handle = self._wait(submitted, self.accept_timeout)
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
            hint = MOVEIT_ERROR_HINTS.get(code)
            detail = f'：{hint}' if hint else ''
            raise RuntimeError(f'MoveIt 规划或执行失败（action_status={outcome.status}, '
                               f'error_code={code}）{detail}')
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
        link = self.settings['end_effector_links'][side]
        position = PositionConstraint(header=stamped.header, link_name=link, weight=1.)
        position.constraint_region.primitives = [SolidPrimitive(type=SolidPrimitive.SPHERE, dimensions=[.005])]
        position.constraint_region.primitive_poses = [stamped.pose]
        orientation = OrientationConstraint(
            header=stamped.header, link_name=link, orientation=stamped.pose.orientation, weight=1.,
            absolute_x_axis_tolerance=.05, absolute_y_axis_tolerance=.05, absolute_z_axis_tolerance=.05)
        goal.request.goal_constraints = [Constraints(position_constraints=[position],
                                                     orientation_constraints=[orientation])]
        return self._execute(goal)

    def reset(self, side, speed_percent):
        from moveit_msgs.msg import Constraints, JointConstraint

        names = self.settings['joint_names'][side]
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
        import rclpy

        self._closed = True
        try:
            self.stop()
        finally:
            try:
                self.node.destroy_node()
            finally:
                rclpy.shutdown(context=self.context)


class PiperMotionPlanner:
    NAME = 'motion_planner'

    def __init__(self, runtime, ros2=None, backend_factory=MoveItBackend):
        self.runtime, self.ros2 = runtime, ros2
        self.settings = planner_settings(runtime.config)
        self.backend_factory = backend_factory
        self.backend = None
        self._idle = threading.Condition()
        self._pending = self._closing = self._defer_close = False
        self._stop_requested = threading.Event()
        self.usb = self.settings['backend'] == 'bundled'
        self.target_key = 'usb_port' if self.usb else 'arm_side'
        # Dropdown entries are discovered at runtime, not from a deploy-time
        # allowlist. Each candleLight adapter is opened once and its receiver is
        # held: on these adapters an open/close cycle kills CAN receive until
        # the next re-enumeration, and closing removes the bus's only ACK
        # receiver, which can leave the arms stuck in bus-off. Fresh feedback
        # on a held receiver is both the liveness proof and the arm's own
        # connection reused by Run/Reset.
        self.adapters, self.discovery_errors, self.ports = {}, {}, {}
        self._connect_failures, self._last_error = {}, {}
        self._refresh_lock = threading.Lock()

    CONNECT_RETRY_SECONDS = 30.

    def _ports(self):
        # DriverBundle calls get_tools even for Stop. Refresh on status and
        # motion requests: reuse held receivers, open a new one only on first
        # sight (and after a failure backoff), and drop receivers whose adapter
        # vanished or went stale so the next sight reconnects cleanly.
        if not (self.usb and self.settings['enabled']):
            self.adapters, self.ports = {}, {}
            return self.ports
        with self._refresh_lock:
            current = linux_adapters()
            now = time.monotonic()
            ports, adapters, discovery = {}, {}, {}
            with self.runtime.connection_lock:
                for serial, entry in sorted(current.items()):
                    if entry is None:
                        continue  # Duplicate serial: ambiguous wiring, never listed.
                    port, bus, address = entry
                    key = f'{port}@{serial}'
                    driver = self.runtime.receiver(serial)
                    held = True
                    try:
                        if driver is None or driver.usb_serial != serial:
                            held = False
                            if now - self._connect_failures.get(serial, 0.) < self.CONNECT_RETRY_SECONDS:
                                raise RuntimeError(self._last_error.get(serial, 'USB-CAN 尚未连接成功，稍后重试'))
                            driver = self.runtime.connected(planner_serial=serial, retry=True)
                        driver.get_state()  # Fresh held-receiver feedback: a powered, live arm.
                        adapters[key] = (serial, port, bus, address)
                        ports[key] = port
                        self._connect_failures.pop(serial, None)
                    except Exception as exc:
                        discovery[serial] = str(exc)
                        self._connect_failures[serial] = now
                        self._last_error[serial] = str(exc)
                        # A stale held receiver never recovers on its own; close
                        # it so the next refresh reconnects. The main receiver's
                        # lifecycle belongs to the control cards, leave it alone.
                        if held and driver is not None and driver is not self.runtime.driver:
                            self._drop_receiver(serial)
                for serial in list(self.runtime.planner_drivers):
                    if serial not in current:
                        self._drop_receiver(serial)
            self.adapters, self.discovery_errors, self.ports = adapters, discovery, ports
            return ports

    def _drop_receiver(self, serial):
        driver = self.runtime.planner_drivers.get(serial)
        if driver is None:
            return
        try:
            driver.close()
        except Exception:
            pass
        self.runtime.planner_drivers.pop(serial, None)

    def get_tools(self):
        english = getattr(self.runtime, 'interface_language', None) == 'en'
        actions = {'run': ([self.target_key, *POSE_FIELDS, 'speed_percent'],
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
                if len(ports) == 1:
                    target['default'] = next(iter(ports))
        else:
            sides = list(self.settings['groups']) or ['left', 'right']
            target = {'type': 'string', 'enum': sides, 'default': sides[0],
                      'title': 'Arm side' if english else '机械臂'}
        props = {self.target_key: target}
        for axis in 'XYZ':
            title = f'{axis} (m, base frame)' if english else f'{axis}（m，相对基座）'
            props[axis.lower()] = dict(type='number', title=title, description=title)
        # The pose is the gripper tip in the base frame, oriented by
        # Rz(yaw)·Ry(pitch)·Rx(roll). At 0/0/0 the tip points along +Z, i.e.
        # straight up, which puts the flange 135.8 mm *below* the requested
        # point and is unreachable for most targets — the single most common
        # cause of error_code=-27. Spell the convention out per field so an
        # operator or decision core can aim without guessing.
        rotation = {
            'roll': ('Roll', '翻滚角', 'rotation about base X; +90° turns the tip toward −Y',
                     '绕基座 X 轴；+90° 使指尖转向 −Y'),
            'pitch': ('Pitch', '俯仰角', 'rotation about base Y; +90° points the tip forward (+X), '
                                         '−90° points it backward (−X)',
                      '绕基座 Y 轴；+90° 指尖朝前 (+X)，−90° 指尖朝后 (−X)'),
            'yaw': ('Yaw', '偏航角', 'rotation about base Z; applied last, it swings the tip '
                                     'direction toward +Y for positive angles',
                    '绕基座 Z 轴；最后作用，正角把指尖方向摆向 +Y'),
        }
        for key in POSE_FIELDS[3:]:
            label_en, label_zh, hint_en, hint_zh = rotation[key]
            title = f'{label_en} (°)' if english else f'{label_zh}（°）'
            props[key] = dict(type='number', minimum=-180, maximum=180, default=0, title=title,
                              description=(f'{hint_en}. −180° … 180°' if english
                                           else f'{hint_zh}；范围 −180° … 180°'))
        props['speed_percent'] = dict(type='integer', minimum=0, maximum=100, default=10,
            title='Speed (%)' if english else '速度（%）',
            description='Speed 0–100% (0 maps to 1%)' if english else '速度 0–100%（0 按 1% 执行）')
        actions['stop_motion'] = ([], 'Cancel the active MoveIt trajectory' if english else '取消当前 MoveIt 轨迹')
        labels = {
            'run': ('Run · tip XYZ (m) · RPY (°, 0/0/0 = tip up) · Speed (%)' if english
                    else 'run · 指尖位置 (m) · 姿态 (°，0/0/0=指尖朝上) · 速度 (%)'),
            'reset': 'Reset · Speed (%)' if english else 'reset · 回正 · 速度 (%)',
            'stop_motion': 'Stop trajectory' if english else '停止轨迹 (stop)',
        }
        if self.usb and not ports:
            for action in ('run', 'reset'):
                labels[action] += ' · No PiPER USB' if english else ' · 未检测到 PiPER'
        schema = action_schema(actions, props)
        schema['properties']['action']['oneOf'] = [
            {'const': key, 'title': labels.get(key, key)} for key in actions
        ]
        # Include the cancellation handshake and time for ACP delivery.
        overhead = (MoveItBackend.server_timeout + MoveItBackend.accept_timeout +
                    MoveItBackend.cancel_timeout + MoveItBackend.terminal_timeout + 10)
        timeout = self.settings['execution_timeout'] + (35 + self.settings['planning_time'] if self.usb else overhead)
        schema.update({'additionalProperties': False, 'x-manual-execution': True, 'x-resource': 'arm',
                       'x-is-dangerous': True, 'x-completion': {'actions': ['run', 'reset'], 'timeout': math.ceil(timeout)},
                       'x-hooks': {h: {'action': 'stop_motion'} for h in ('on_interrupt_motion', 'on_interrupt_all')}})
        description = (
            'Collision-aware planning through MoveIt 2 for one PiPER selected by USB port. '
            'XYZ is the gripper tip in metres in that arm\'s base frame; RPY are degrees '
            'applied as Rz(yaw)·Ry(pitch)·Rx(roll). At roll=pitch=yaw=0 the tip points '
            'straight up (+Z), which places the flange 135.8 mm below the target and is '
            'often unreachable; pitch=90 aims the tip forward (+X), pitch=-90 backward. '
            'A bench surface at Z=0 in front of the base (X>0) is part of the collision scene.'
            if english else
            '通过 MoveIt 2 对按 USB 端口选定的单台 PiPER 做碰撞感知轨迹规划。XYZ 为夹爪'
            '指尖在该臂基座坐标系中的位置，单位米；RPY 为角度，按 Rz(yaw)·Ry(pitch)·Rx(roll) '
            '作用。roll=pitch=yaw=0 时指尖垂直朝上 (+Z)，此时法兰在目标点下方 135.8 mm，'
            '多数情况下不可达；pitch=90 指尖朝前 (+X)，pitch=-90 朝后 (−X)。'
            '基座前方 (X>0) Z=0 处的桌面已计入碰撞场景。')
        definition = tool(self.NAME, 'actuator', description, schema)
        definition['title'] = 'PiPER motion planner' if english else 'PiPER 运动轨迹规划器'
        return [definition]

    def start(self):
        return {'state': 'ready'}

    def _request_stop(self):
        with self._idle:
            if self._pending:
                self._stop_requested.set()
            stopping = self.backend is not None and self.backend.stop()['operation_stopping']
            stopping = stopping or self._pending
            return {'state': 'stopping' if stopping else 'idle', 'operation_stopping': stopping}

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
            reasons.append('未检测到已上电的 PiPER；请核对机械臂电源与 CAN 线，详见 info 返回的 usb_errors')
        return reasons

    def info(self):
        ports = self._ports() if self.usb else None
        reasons = self._blockers(ports)
        from agilex.piper import usb_keeper

        keeper = usb_keeper.active()
        return {'state': 'disabled' if reasons else 'ready',
                'blockers': reasons, 'planner_enabled': self.settings['enabled'],
                'motion_enabled': getattr(self.runtime, 'motion_enabled', None),
                **({'usb_ports': list(ports.values()), 'usb_errors': dict(self.discovery_errors),
                    'usb_keeper': keeper.health() if keeper is not None else None}
                   if self.usb else {'configured_sides': sorted(self.settings['groups'])}),
                'moveit_backend': self.settings['backend'],
                'moveit_action': (self.settings['action_name'] if self.settings['backend'] == 'external'
                                  else None),
                'busy': self._pending,
                'last_result': self.runtime.last_actions.get(self.NAME, {}).get('result')}

    def dispatch(self, action, args):
        # Existing dashboard cards can still send their saved confirmation field.
        # `_trace_id` is Core's per-turn request identifier: injected before the
        # call leaves agent-core and of no meaning to this card, but its presence
        # must not turn a valid call into "unknown parameter".
        allowed = {'motion_confirmation', '_tool_name', 'instance_id', '_trace_id', 'arm_side', self.target_key,
                   *POSE_FIELDS, 'speed_percent'}
        if set(args) - allowed:
            raise ValueError('运动轨迹规划器收到未知参数')
        if action == 'start':
            return self.start()
        if action == 'info':
            return self.info()
        if action in {'stop', 'stop_motion'}:
            result = self._request_stop()
            if action == 'stop':
                result['state'] = 'idle'  # Lifecycle only, not confirmation of a stop.
            return result
        if action not in {'run', 'reset'}:
            raise ValueError('运动轨迹规划器仅支持 run/reset/stop_motion/stop/start/info')
        ports = self._ports() if self.usb else None
        reasons = self._blockers(ports)
        if reasons:
            raise RuntimeError(' / '.join(reasons))
        args = self._motion_args(action, args, ports)
        with self._idle:
            if self._closing:
                raise RuntimeError('MoveIt 正在关闭')
            if self._pending:
                raise RuntimeError('已有 MoveIt 轨迹正在规划或执行；请等待完成或调用 stop')
            # A previous worker can still be publishing its ACP result.
            cancel_event = self._stop_requested = threading.Event()
            self._pending = True
        try:
            return run_async(self.runtime, self.NAME, action, args,
                             execute=self._dispatch_sync, cancel_event=cancel_event)
        except BaseException:
            self._finish(cancel_event)
            raise

    def _motion_args(self, action, args, ports):
        side = args.get(self.target_key)
        if self.usb:
            if side is None and len(ports) == 1:
                side = next(iter(ports))
            if 'arm_side' in args or not isinstance(side, str) or side not in ports:
                raise ValueError('请在新版卡片选择当前可用的 PiPER USB 端口')
        elif side is None and len(self.settings['groups']) == 1:
            side = next(iter(self.settings['groups']))
        if not self.usb and side not in self.settings['groups']:
            raise ValueError(f'{side or "所选机械臂"} 未绑定 MoveIt planning group')
        speed = args.get('speed_percent', 10)
        if type(speed) is not int or not 0 <= speed <= 100:
            raise ValueError('speed_percent 必须是 0–100 的整数')
        pose = None if action == 'reset' else tuple(
            _finite_number(args.get(key), key) for key in POSE_FIELDS)
        if pose and any(abs(angle) > 180 for angle in pose[3:]):
            raise ValueError('roll、pitch、yaw 必须在 -180 到 180 度之间')
        return dict(side=side, speed=speed, pose=pose)

    def _new_backend(self):
        if self.ros2 is None:
            raise RuntimeError('ROS 2 不可用，无法连接 MoveIt')
        if self.usb:
            from agilex.piper.moveit_bundled import BundledMoveItBackend
            return BundledMoveItBackend(self.runtime, self.ros2, self.settings)
        return self.backend_factory(self.ros2, self.settings)

    def _dispatch_sync(self, action, args):
        # run_async already owns the shared arm reservation.
        side, speed = args['side'], args['speed']
        try:
            self.runtime.require_motion_permission()
            with self._idle:
                if self.backend is None:
                    self.backend = self._new_backend()
                client = self.backend
                if hasattr(client, 'arm'):
                    client.arm(self.runtime.cancel)
                self.runtime.active_stop = client.stop
                if self._stop_requested.is_set() or self.runtime.cancel.is_set():
                    raise RuntimeError('MoveIt 动作已在目标提交前取消')
            target = self.adapters[side] if self.usb else side
            result = client.reset(target, speed) if action == 'reset' else client.run(target, args['pose'], speed)
            return {**result, 'action': action, self.target_key: target[1] if self.usb else side,
                    'speed_percent': speed}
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

    stop = close  # Bundle shutdown. Canvas stop only cancels the current goal.
