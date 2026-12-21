"""Dual-arm joint position control through the motion board's ROSA joint service."""
import json
import math
import threading
import time
from uuid import uuid4
from common.vendor_runtime import tool, action_schema
from device import _finite_number, _acp_notify, _require_confirmation, _motion_schema
from joint_contract import ARM_JOINT_ORDER, ARM_JOINT_IDS, arm_joint_ids
from motion_task import MotionTask

ARM_NAMES = ('肩部俯仰', '肩部横滚', '肩部偏航', '肘部横滚', '肘部偏航', '腕部横滚', '腕部俯仰')
PERIOD = .05


def _angles(value, name):
    if isinstance(value, str):
        try:
            value = json.loads(value)
        except ValueError:
            value = value.replace(',', ' ').split()
    if not isinstance(value, list) or len(value) != len(ARM_JOINT_ORDER):
        raise ValueError(name + '_must_have_7_angles')
    numbers = []
    for item in value:
        if isinstance(item, str):
            try:
                item = float(item)
            except ValueError:
                raise ValueError(name + '_must_have_7_angles') from None
        numbers.append(_finite_number(item, name))
    return numbers


def _require_healthy(statuses):
    unknown = [joint for joint in ARM_JOINT_IDS
               if (statuses.get(joint) or {}).get('estop') is not False
               or (statuses.get(joint) or {}).get('fault') is not False]
    if unknown:
        raise RuntimeError('arm_joint_estop_fault_or_unknown:' + ','.join(unknown[:3]))


class ArmJointPlugin:
    def __init__(self, config, worker, gate):
        self.worker, self.gate = worker, gate
        self.max_step = math.radians(_finite_number(config.get('max_step_deg', 20), 'max_step_deg'))
        self.tolerance = math.radians(_finite_number(config.get('settle_tolerance_deg', 1), 'settle_tolerance_deg'))
        self.timeout = _finite_number(config.get('timeout_s', 30), 'timeout_s')
        self.rate = math.radians(_finite_number(config.get('max_rate_deg_s', 30), 'max_rate_deg_s'))
        if (not 0 < self.max_step <= math.radians(90) or not 0 < self.tolerance <= math.radians(5)
                or not 1 <= self.timeout <= 300 or not math.radians(5) <= self.rate <= math.radians(180)):
            raise ValueError('arm_joint_config_out_of_range')
        self.task = MotionTask(gate, 'cruzr_arm_joint_', 'arm_joint', lambda *args: _acp_notify(*args),
                               read=lambda: self.worker.call('arm_joint.states'),
                               hold=lambda: self.worker.call('arm_joint.hold'),
                               drive=self._drive,
                               settled=lambda measured, goal: all(
                                   joint in measured and abs(measured[joint] - goal[joint]) <= self.tolerance for joint in goal),
                               steady=lambda measured, previous, goal: all(
                                   joint in measured and joint in previous and abs(measured[joint] - previous[joint]) < 1e-4
                                   for joint in goal),
                               summarize=lambda measured: {'positions_rad': measured},
                               goal_of=lambda measured: measured,
                               timeout=self.timeout, not_confirmed='arm_joint_target_not_confirmed',
                               busy_error='arm_joint_action_active', changed_error='arm_joint_action_changed_during_stop')
        self.lock = self.task.lock

    active = property(lambda self: self.task.active, lambda self, value: setattr(self.task, 'active', value))
    cancelled = property(lambda self: self.task.cancelled, lambda self, value: setattr(self.task, 'cancelled', value))
    monitoring = property(lambda self: self.task.monitoring, lambda self, value: setattr(self.task, 'monitoring', value))
    latest = property(lambda self: self.task.latest, lambda self, value: setattr(self.task, 'latest', value))

    def get_tool(self):
        angles = {'type': 'array', 'items': {'type': 'number'}, 'minItems': 7, 'maxItems': 7,
                  'description': '7个关节的目标角度，单位是度，依次是' + '、'.join(ARM_NAMES) + '。'}
        schema = action_schema({
            'start':([], '检查手臂关节服务是否可用；不使能，不运动。'),
            'info':([], '读取双臂14个关节的当前角度，positions_deg为度、positions_rad为弧度，以及使能、急停和故障状态。'),
            'set_positions':(['left','right'], '让双臂运动到给定的关节角度，单位是度。不想移动的手臂填入它当前的角度。目标角度分步下发，平均变化率不超过配置的max_rate_deg_s；每个关节单次变化不超过max_step_deg。任一关节的急停或故障状态不是明确的“否”时拒绝执行。'),
            'enable':([], '使能双臂关节；关节保持当前位置。'),
            'disable':([], '双臂关节去使能；抱闸锁住，手臂停在当前位置。'),
            'stop':([], '停止本卡动作，双臂保持在当前角度。'),
            'cancel':([], '取消本卡动作，双臂保持在当前角度。'),
            'action_status':([], '查询本卡动作的状态和结果。')},
            {'left': {**angles, 'description': '左臂。' + angles['description']},
             'right': {**angles, 'description': '右臂。' + angles['description']}})
        _motion_schema(schema, ('set_positions', 'enable', 'disable'))
        schema.update({'x-resource':['arm_l','arm_r'],'x-is-dangerous':True,
                       'x-completion':{'actions':['set_positions'],'timeout':int(self.timeout)+5},
                       'x-hooks':{'on_interrupt_motion':{'action':'stop'},'on_interrupt_all':{'action':'stop'}}})
        return tool('arm_joint','actuator',
                    '优必选Cruzr Y1双臂关节角度控制：按角度驱动左右手臂各7个关节。运控板处于rosa模式时可用；关节限位由机器人固件检查。',schema)

    def start(self):
        return self.dispatch('start', {})

    def stop(self):
        return self.dispatch('stop', {})

    def dispatch(self, action, args):
        if action in ('stop', 'cancel'):
            return self.task.stop(action)
        if action in ('start', 'info', 'action_status'):
            try:
                states = self.worker.call('arm_joint.states')
                statuses = self.worker.call('arm_joint.statuses')
            except Exception as exc:
                return {'state': 'error', 'error': str(exc)}
            positions = {'positions_rad': states,
                         'positions_deg': {joint: math.degrees(value) for joint, value in states.items()}}
            if action == 'start':
                return {'state': 'ready', **positions, 'statuses': statuses}
            return {'state': 'running' if self.task.active else 'idle', 'active': self.task.active,
                    'max_step_deg': math.degrees(self.max_step), 'max_rate_deg_s': math.degrees(self.rate),
                    **positions, 'statuses': statuses, 'latest': self.task.latest}
        if action not in ('set_positions', 'enable', 'disable'):
            return {'state': 'error', 'error': 'unknown_action'}
        try:
            _require_confirmation(args)
            if self.task.active is not None:
                raise ValueError('arm_joint_action_active')
            if action in ('enable', 'disable'):
                if action == 'enable':
                    _require_healthy(self.worker.call('arm_joint.statuses'))
                ident = 'cruzr_arm_joint_' + uuid4().hex
                self.gate.claim(ident)
                try:
                    self.worker.call('arm_joint.' + action)
                finally:
                    self.gate.release(ident)
                return {'state': 'completed', 'action': action}
            states = self.worker.call('arm_joint.states')
            _require_healthy(self.worker.call('arm_joint.statuses'))
            targets = self._targets(args, states)
            return self.task.begin({target['joint_id']: target['position'] for target in targets})
        except Exception as exc:
            return {'state': 'error', 'error': str(exc)}

    def _targets(self, args, states):
        targets = []
        for side in ('left', 'right'):
            for joint, degrees in zip(arm_joint_ids(side[0]), _angles(args.get(side), side)):
                if not -360 <= degrees <= 360:
                    raise ValueError('angle_out_of_physical_range:' + joint)
                position = math.radians(degrees)
                current = states.get(joint)
                if current is None or not math.isfinite(current):
                    raise RuntimeError('arm_measured_position_missing:' + joint)
                if abs(position - current) > self.max_step:
                    raise ValueError('joint_step_exceeds_max_step_deg:' + joint)
                targets.append({'joint_id': joint, 'position': position})
        return targets

    def _drive(self, desired, cancelled):
        self.worker.call('arm_joint.enable')
        start = self.worker.call('arm_joint.states')
        if any(joint not in start for joint in desired):
            raise RuntimeError('arm_measured_position_missing')
        # The step limit was checked before the joints were enabled. The arm
        # may have moved since, so check it again from the real starting pose.
        for joint, position in desired.items():
            if abs(position - start[joint]) > self.max_step:
                raise ValueError('joint_step_exceeds_max_step_deg:' + joint)
        # The firmware drives a joint to each target at its own default speed.
        # Sending small waypoints every PERIOD seconds bounds how fast the
        # target moves; it does not bound the joint's speed within a step.
        span = max((abs(desired[joint] - start[joint]) for joint in desired), default=0.) / self.rate
        steps = max(1, math.ceil(span / PERIOD))
        for step in range(1, steps + 1):
            if cancelled.is_set():
                break
            ratio = min(1., step * PERIOD / span) if span else 1.
            self.worker.call('arm_joint.set_targets', targets=[
                {'joint_id': joint, 'position': start[joint] + (desired[joint] - start[joint]) * ratio}
                for joint in desired])
            time.sleep(PERIOD)
