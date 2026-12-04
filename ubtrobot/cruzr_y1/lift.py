"""Measured prismatic-joint lift control, using firmware's direct SI joint API."""
import threading
import time
from uuid import uuid4
from common.vendor_runtime import tool, action_schema
from joint_contract import lift_limits, lift_identity
from device import _finite_number, _require_confirmation, _acp_notify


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
        self.lock, self.active, self.cancelled = threading.RLock(), None, threading.Event()
        self.latest = None
        self.monitoring = False

    def get_tool(self):
        schema = action_schema({'move': (['target_height', 'confirm_motion'], '升降关节绝对位置（米），在设备限位内执行，实测位置到达后 ACP 完成。'),
                                'cancel': ([], '读取当前实测位置并请求保持；反馈失败时不伪报停止。'),
                                'info': ([], '读取当前升降位置与限位。'),
                                'action_status': ([], '读取最近的动作反馈。')},
                               {'target_height': {'type':'number', **({'minimum':self.low,'maximum':self.high} if self.low is not None and self.high is not None else {}),
                                  'description':f'prismatic_joint（原生 joint-torso-lift）绝对位置，米；范围 [{self.low}, {self.high}]，取配置、硬件及原始 URDF 限位交集；模型无效时禁止执行。'},
                                'confirm_motion': {'type':'boolean','description':'true/false；执行必须为 true，确认升降区域安全并准备急停。'}})
        schema.update({'x-resource': 'torso', 'x-is-dangerous': True,
                       'x-completion': {'actions': ['move'], 'timeout': 60}})
        return tool('lift', 'actuator', 'Y1 实测升降关节位置控制；绝对关节零点，不是任意地面高度。', schema)

    def start(self):
        return {'state': 'ready'}

    def stop(self):
        return self.dispatch('stop', {})

    def dispatch(self, action, args):
        with self.lock:
            try:
                if action == 'start':
                    if self.limit_error:raise ValueError(self.limit_error)
                    return {'state': 'ready', 'position': self.worker.call('lift.status')}
                if action in ('info', 'action_status'):
                    return {'state': 'running' if self.active else 'idle', 'active': self.active,
                            'limits_m': [self.low, self.high], 'limit_error':self.limit_error, 'joint_mapping':lift_identity(), 'position': self.worker.call('lift.status'), 'latest': self.latest}
                if action in ('stop', 'cancel'):
                    if not self.active:
                        return {'state': 'idle'}
                    self.cancelled.set()
                    held = self.worker.call('lift.hold')
                    if not self.monitoring:
                        self.monitoring = True
                        threading.Thread(target=self._move, args=(self.active, held['position'], self.cancelled), daemon=True).start()
                    return {'state': 'idle' if action == 'stop' else 'cancelling',
                            'action_id': self.active, 'physical_state': 'holding_requested',
                            'terminal_confirmed': False, 'hold_position': held}
                if action != 'move':
                    raise ValueError('unknown_action')
                _require_confirmation(args)
                target = _finite_number(args.get('target_height'), 'target_height')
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
            with self.lock:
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
            _acp_notify(ident, status, result, 'lift')
