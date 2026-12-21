"""Dual-arm joint position control through the motion board's ROSA joint service."""
import json
import math
import threading
import time
from uuid import uuid4
from common.vendor_runtime import tool, action_schema
from device import _finite_number, _acp_notify, _require_confirmation, _motion_schema
from joint_contract import ARM_JOINT_ORDER, arm_joint_ids

ARM_NAMES = ('肩部俯仰', '肩部横滚', '肩部偏航', '肘部横滚', '肘部偏航', '腕部横滚', '腕部俯仰')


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


class ArmJointPlugin:
    def __init__(self, config, worker, gate):
        self.worker, self.gate = worker, gate
        self.max_step = math.radians(_finite_number(config.get('max_step_deg', 20), 'max_step_deg'))
        self.tolerance = math.radians(_finite_number(config.get('settle_tolerance_deg', 1), 'settle_tolerance_deg'))
        self.timeout = _finite_number(config.get('timeout_s', 30), 'timeout_s')
        if (not 0 < self.max_step <= math.radians(90) or not 0 < self.tolerance <= math.radians(5)
                or not 1 <= self.timeout <= 300):
            raise ValueError('arm_joint_config_out_of_range')
        self.lock = threading.RLock()
        self.active = None
        self.cancelled = threading.Event()
        self.latest = None
        self.monitoring = False

    def get_tool(self):
        angles = {'type': 'array', 'items': {'type': 'number'}, 'minItems': 7, 'maxItems': 7,
                  'description': '7个关节的目标角度，单位是度，依次是' + '、'.join(ARM_NAMES) + '。'}
        schema = action_schema({
            'start':([], '检查手臂关节服务是否可用；不使能，不运动。'),
            'info':([], '读取双臂14个关节的当前角度，单位是弧度，以及使能、急停和故障状态。'),
            'set_positions':(['left','right'], '让双臂运动到给定的关节角度，单位是度。不想移动的手臂填入它当前的角度。每个关节单次变化不超过配置的上限。'),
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
            with self.lock:
                ident, cancelled = self.active, self.cancelled
            if not ident:
                return {'state': 'idle'}
            cancelled.set()
            try:
                self.worker.call('arm_joint.hold')
            except Exception as exc:
                return {'state': 'error', 'error': str(exc), 'action_id': ident,
                        'physical_state': 'unknown', 'terminal_confirmed': False}
            return {'state': 'idle' if action == 'stop' else 'cancelling', 'action_id': ident,
                    'physical_state': 'holding_requested', 'terminal_confirmed': False}
        if action in ('start', 'info', 'action_status'):
            try:
                states = self.worker.call('arm_joint.states')
                statuses = self.worker.call('arm_joint.statuses')
            except Exception as exc:
                return {'state': 'error', 'error': str(exc)}
            with self.lock:
                active, latest = self.active, self.latest
            if action == 'start':
                return {'state': 'ready', 'positions_rad': states, 'statuses': statuses}
            return {'state': 'running' if active else 'idle', 'active': active,
                    'max_step_deg': math.degrees(self.max_step), 'positions_rad': states,
                    'statuses': statuses, 'latest': latest}
        with self.lock:
            try:
                _require_confirmation(args)
                if self.active:
                    raise ValueError('arm_joint_action_active')
                if action in ('enable', 'disable'):
                    self.worker.call('arm_joint.' + action)
                    return {'state': 'completed', 'action': action}
                if action != 'set_positions':
                    raise ValueError('unknown_action')
                targets = self._targets(args, self.worker.call('arm_joint.states'))
                ident = 'cruzr_arm_joint_' + uuid4().hex
                self.gate.claim(ident)
                self.active, self.cancelled = ident, threading.Event()
                self.monitoring = True
                threading.Thread(target=self._move, args=(ident, targets, self.cancelled), daemon=True).start()
                return {'state': 'moving', 'action_id': ident}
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

    def _move(self, ident, targets, cancelled):
        status, result = 'error', {}
        desired = {target['joint_id']: target['position'] for target in targets}
        try:
            if not cancelled.is_set():
                self.worker.call('arm_joint.enable')
                self.worker.call('arm_joint.set_targets', targets=targets)
            deadline = time.monotonic() + self.timeout
            goal = None
            stable = 0
            previous = None
            while time.monotonic() < deadline:
                states = self.worker.call('arm_joint.states')
                if cancelled.is_set():
                    if goal is None:
                        self.worker.call('arm_joint.hold')
                        goal = states
                else:
                    goal = desired
                settled = all(joint in states and abs(states[joint] - goal[joint]) <= self.tolerance for joint in desired)
                steady = previous is not None and all(
                    joint in states and joint in previous and abs(states[joint] - previous[joint]) < 1e-4 for joint in desired)
                stable = stable + 1 if settled and steady else 0
                previous = states
                if stable >= 2:
                    status = 'cancelled' if cancelled.is_set() else 'completed'
                    result = {'positions_rad': states}
                    self.gate.release(ident)
                    break
                time.sleep(.1)
            else:
                raise RuntimeError('arm_joint_target_not_confirmed')
        except Exception as exc:
            result = {'error': str(exc), 'physical_outcome': 'unknown'}
            try:
                self.worker.call('arm_joint.hold')
            except Exception:
                pass
        finally:
            with self.lock:
                self.monitoring = False
                self.latest = {'status': status, 'result': result}
                if status != 'error':
                    self.active = None
            _acp_notify(ident, status, result, 'arm_joint')
