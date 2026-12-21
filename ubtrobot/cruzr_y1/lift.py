"""Measured prismatic-joint lift control, using firmware's direct SI joint API."""
import threading
import time
from common.vendor_runtime import tool, action_schema
from joint_contract import lift_limits, lift_identity
from device import _finite_number, _acp_notify, _require_confirmation, _motion_schema
from motion_task import MotionTask


class LiftPlugin:
    def __init__(self, config, worker, gate, urdf=None):
        self.worker, self.gate = worker, gate
        self.low = self.high = None
        self.limit_error = None
        try:
            low, high = lift_limits(urdf)
            configured_low = _finite_number(config.get('direct_min_position_m', low), 'direct_min_position_m')
            configured_high = _finite_number(config.get('direct_max_position_m', high), 'direct_max_position_m')
            low, high = max(low, configured_low), min(high, configured_high)
            if low >= high:
                raise ValueError('lift_config_model_limits_disjoint')
            self.low, self.high = low, high
        except (OSError, ValueError, KeyError, SyntaxError) as exc:
            self.limit_error = str(exc)
        self.home_position = config.get("home_position_m",0.)
        self.task = MotionTask(gate, 'cruzr_lift_', 'lifting', lambda *args: _acp_notify(*args),
                               read=lambda: self.worker.call('lift.status'),
                               hold=lambda: self.worker.call('lift.hold'),
                               drive=lambda target, cancelled: self.worker.call('lift.set_target', target_height=target),
                               settled=lambda measured, goal: abs(measured['position']-goal) <= .005,
                               steady=lambda measured, previous, goal: abs(measured['position']-previous['position']) < .001,
                               summarize=lambda measured: measured,
                               goal_of=lambda measured: measured['position'],
                               timeout=45, not_confirmed='lift_target_not_confirmed',
                               busy_error='lift_action_active', changed_error='lift_action_changed_during_stop')
        self.lock = self.task.lock

    active = property(lambda self: self.task.active, lambda self, value: setattr(self.task, 'active', value))
    cancelled = property(lambda self: self.task.cancelled, lambda self, value: setattr(self.task, 'cancelled', value))
    monitoring = property(lambda self: self.task.monitoring, lambda self, value: setattr(self.task, 'monitoring', value))
    latest = property(lambda self: self.task.latest, lambda self, value: setattr(self.task, 'latest', value))

    def get_tool(self):
        schema=action_schema({
            'start':([], '检查升降反馈和模型限位。'), 'info':([], '读取当前位置与动作。'),
            'set_position':(['position_m'], '设置升降关节绝对位置，米；反馈稳定到位后完成。'),
            'home':([], '回到配置的关节参考位置，不执行硬件归零标定。'),
            'stop':([], '停止本卡升降并核对保持反馈。')},
            {'position_m':{'type':'number',**({'minimum':self.low,'maximum':self.high} if self.low is not None else {}),
                           'description':f'[{self.low}, {self.high}] m；prismatic_joint 原厂绝对关节零点。设置0以下请让双臂抬起。'}})
        _motion_schema(schema, ('set_position', 'home'))
        schema.update({'x-resource':'waist','x-is-dangerous':True,
                       'x-completion':{'actions':['set_position','home'],'timeout':60},
                       'x-hooks':{'on_interrupt_motion':{'action':'stop'},'on_interrupt_all':{'action':'stop'}}})
        return tool('lifting','actuator','Y1升降关节绝对位置控制；接口与Panther lifting一致。设置0以下请让双臂抬起。',schema)

    def start(self):
        return {'state': 'ready'}

    def stop(self):
        return self.dispatch('stop', {})

    def dispatch(self, action, args):
        if action == 'home':
            args={**args,'position_m':self.home_position}
            action='set_position'
        if action in ('stop', 'cancel'):
            result = self.task.stop(action)
            if 'hold_feedback' in result:
                result['hold_position'] = result.pop('hold_feedback')
            return result
        # A vendor status RPC must not hold the lock a stop needs; the worker
        # timeout is tens of seconds, and the canvas polls info while moving.
        if action in ('start', 'info', 'action_status'):
            try:
                if action == 'start' and self.limit_error:
                    raise ValueError(self.limit_error)
                position = self.worker.call('lift.status')
            except Exception as exc:
                return {'state': 'error', 'error': str(exc)}
            with self.lock:
                active, latest = self.task.active, self.task.latest
            if action == 'start':
                return {'state': 'ready', 'position': position}
            return {'state': 'running' if active else 'idle', 'active': active,
                    'limits_m': [self.low, self.high], 'limit_error': self.limit_error,
                    'joint_mapping': lift_identity(), 'position': position, 'latest': latest}
        try:
            if action != 'set_position':
                raise ValueError('unknown_action')
            _require_confirmation(args)
            target = _finite_number(args.get('position_m'), 'position_m')
            if self.low is None or self.high is None or not self.low <= target <= self.high:
                raise ValueError('target_outside_verified_joint_limits')
            return self.task.begin(target)
        except Exception as exc:
            return {'state': 'error', 'error': str(exc)}
