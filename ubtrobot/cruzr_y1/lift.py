"""Measured prismatic-joint lift control, using firmware's direct SI joint API."""
import threading
import time
from uuid import uuid4
from common.vendor_runtime import tool, action_schema
from joint_contract import lift_limits, lift_identity
from device import _finite_number, _acp_notify, _require_confirmation, _motion_schema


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
        self.lock = threading.RLock()
        self.active = None
        self.cancelled = threading.Event()
        self.latest = None
        self.monitoring = False
        self.home_position = config.get("home_position_m",0.)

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
        # Cancellation must never wait behind the initial vendor RPC.
        if action in ('stop', 'cancel'):
            with self.lock:
                ident, cancelled, monitoring = self.active, self.cancelled, self.monitoring
            if not ident:
                return {'state': 'idle'}
            cancelled.set()
            try:
                held = self.worker.call('lift.hold')
            except Exception as exc:
                return {'state': 'error', 'error': str(exc), 'action_id': ident,
                        'physical_state': 'unknown', 'terminal_confirmed': False}
            with self.lock:
                if self.active != ident:
                    return {'state': 'error', 'error': 'lift_action_changed_during_stop'}
                if not monitoring:
                    self.monitoring = True
                    threading.Thread(target=self._move, args=(ident, held['position'], cancelled), daemon=True).start()
            return {'state': 'idle' if action == 'stop' else 'cancelling',
                    'action_id': ident, 'physical_state': 'holding_requested',
                    'terminal_confirmed': False, 'hold_position': held}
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
                active, latest = self.active, self.latest
            if action == 'start':
                return {'state': 'ready', 'position': position}
            return {'state': 'running' if active else 'idle', 'active': active,
                    'limits_m': [self.low, self.high], 'limit_error': self.limit_error,
                    'joint_mapping': lift_identity(), 'position': position, 'latest': latest}
        with self.lock:
            try:
                if action != 'set_position':
                    raise ValueError('unknown_action')
                _require_confirmation(args)
                target = _finite_number(args.get('position_m'), 'position_m')
                if self.low is None or self.high is None or not self.low <= target <= self.high:
                    raise ValueError('target_outside_verified_joint_limits')
                if self.active:
                    raise ValueError('lift_action_active')
                ident = 'cruzr_lift_'+uuid4().hex
                # Conservative whole-body exclusion with native Motion workflows.
                self.gate.claim(ident)
                self.active, self.cancelled = ident, threading.Event()
                self.monitoring = True
                threading.Thread(target=self._move, args=(ident, target, self.cancelled), daemon=True).start()
                return {'state': 'moving', 'action_id': ident}
            except Exception as exc:
                return {'state': 'error', 'error': str(exc)}

    def _move(self, ident, target, cancelled):
        status, result = 'error', {}
        try:
            if not cancelled.is_set():
                self.worker.call('lift.set_target', target_height=target)
            deadline = time.monotonic()+45
            hold_target = None
            stable = 0
            previous = None
            while time.monotonic() < deadline:
                if cancelled.is_set() and hold_target is None:
                    hold_target = self.worker.call('lift.hold')['position']
                feedback = self.worker.call('lift.status')
                desired = hold_target if hold_target is not None else target
                position = feedback['position']
                stable = stable+1 if (abs(position-desired) <= .005 and previous is not None and
                                       abs(position-previous) < .001) else 0
                previous = position
                if stable >= 2:
                    status = 'cancelled' if cancelled.is_set() else 'completed'
                    result = feedback
                    self.gate.release(ident)
                    break
                time.sleep(.1)
            else:
                raise RuntimeError('lift_target_not_confirmed')
        except Exception as exc:
            result = {'error': str(exc), 'physical_outcome': 'unknown'}
            try:
                self.worker.call('lift.hold')
            except Exception:
                pass
        finally:
            with self.lock:
                self.monitoring = False
                self.latest = {'status': status, 'result': result}
                if status != 'error':
                    self.active = None
            _acp_notify(ident, status, result, 'lifting')
