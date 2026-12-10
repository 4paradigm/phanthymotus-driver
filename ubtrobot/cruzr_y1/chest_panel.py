"""Factory chest tray commands, completed by physical limit switches."""
import threading
import time
from uuid import uuid4

from common.vendor_runtime import action_schema, tool
from device import _acp_notify, _require_confirmation, _motion_schema


class ChestPanelPlugin:
    def __init__(self, worker, gate):
        self.worker, self.gate = worker, gate
        self.lock = threading.RLock()
        self.active = None
        self.latest = None

    def get_tool(self):
        schema = action_schema({
            'start': ([], '连接胸前盖板并读取限位；不移动盖板。'),
            'open': ([], '按原厂流程打开胸前盖板；请保持运动区域无手或物品。'),
            'close': ([], '按原厂流程关闭胸前盖板；请保持运动区域无手或物品。'),
            'stop_motion': ([], '停止本卡的盖板任务；不操作其他原厂任务。'),
            'status': ([], '读取开合限位和本卡任务状态。'),
            'info': ([], '读取开合限位和本卡任务状态。'),
            'stop': ([], '关闭卡片，并停止本卡盖板任务。'),
        }, {})
        _motion_schema(schema, ('open', 'close'))
        schema.update({'x-resource': ['base', 'torso', 'arm_l', 'arm_r'], 'x-is-dangerous': True,
                       'x-completion': {'actions': ['open', 'close'], 'timeout': 15},
                       'x-hooks': {'on_interrupt_motion': {'action': 'stop_motion'},
                                   'on_interrupt_all': {'action': 'stop_motion'}}})
        return tool('chest_panel', 'actuator', 'Y1 胸前盖板原厂开合；反馈为限位状态，不等于完全闭合。', schema)

    def start(self):
        return {'state': 'idle'}

    def stop(self):
        return self.dispatch('stop', {})

    def dispatch(self, action, args):
        if action in ('stop', 'stop_motion', 'cancel'):
            with self.lock:
                task = self.active
            if not task:
                return {'state': 'idle'}
            task['cancelled'].set()
            try:
                result = self.worker.call('chest_panel.stop')
            except Exception as exc:
                return {'state': 'error', 'error': str(exc), 'action_id': task['id'],
                        'physical_state': 'unknown', 'terminal_confirmed': False}
            with self.lock:
                if self.active is not task:
                    return {'state': 'error', 'error': 'chest_panel_action_changed_during_stop'}
                task['stop_acknowledged'] = True
                if task.get('finished'):
                    self.active = None
                    self.gate.release(task['id'])
            return {'state': 'idle', 'action_id': task['id'], **result}
        # A vendor status RPC must not hold the lock a stop needs; the worker
        # timeout is tens of seconds, and the canvas polls status while moving.
        if action in ('start', 'info', 'status'):
            try:
                feedback = self.worker.call('chest_panel.status')
            except Exception as exc:
                return {'state': 'error', 'error': str(exc)}
            with self.lock:
                task, latest = self.active, self.latest
            state = ('error' if task.get('finished') else 'moving') if task else 'idle'
            return {'state': 'ready' if action == 'start' else state,
                    'feedback': feedback,
                    'action_id': task['id'] if task else None,
                    'latest': latest}
        with self.lock:
            try:
                if action not in ('open', 'close'):
                    raise ValueError('unknown_action')
                _require_confirmation(args)
                if self.active:
                    raise ValueError('chest_panel_action_active')
                task = {'id': 'cruzr_chest_' + uuid4().hex, 'target': action,
                        'cancelled': threading.Event()}
                self.gate.claim(task['id'])
                self.active = task
                try:
                    threading.Thread(target=self._run, args=(task,), daemon=True,
                                     name='cruzr-chest-panel').start()
                except Exception:
                    self.active = None
                    self.gate.release(task['id'])
                    raise
                return {'state': 'moving', 'action_id': task['id']}
            except Exception as exc:
                return {'state': 'error', 'error': str(exc)}

    def _run(self, task):
        status, result = 'error', {}
        try:
            if not task['cancelled'].is_set():
                self.worker.call('chest_panel.' + task['target'])
            deadline, reached_at = time.monotonic() + 8, None
            while not task['cancelled'].is_set():
                feedback = self.worker.call('chest_panel.status')
                target_state = 'open_limit_reached' if task['target'] == 'open' else 'closed_limit_reached'
                if feedback['panel_state'] == 'fault':
                    raise RuntimeError('chest_panel_conflicting_limits')
                now = time.monotonic()
                if now >= deadline:
                    raise RuntimeError('chest_panel_limit_not_reached')
                if feedback['panel_state'] != target_state:
                    reached_at = None
                elif reached_at is None:
                    reached_at = now
                # Keep ownership while the native sequence settles. This is
                # observation time, not a second drive command or a Stop.
                if reached_at is not None and now - reached_at >= 1:
                    with self.lock:
                        if task['cancelled'].is_set():
                            break
                    self.worker.call('chest_panel.finish', target=task['target'])
                    status, result = 'completed', {**feedback, 'completion_basis': 'factory_limit_stable_1s'}
                    break
                task['cancelled'].wait(.1)
            else:
                status = 'cancelled'
            if task['cancelled'].is_set():
                status, result = 'cancelled', {'physical_stop_confirmed': False}
        except Exception as exc:
            result = {'error': str(exc), 'physical_outcome': 'unknown'}
            try:
                self.worker.call('chest_panel.stop')
            except Exception:
                result['stop_failed'] = True
        finally:
            with self.lock:
                task['finished'] = True
                if status == 'cancelled' and not task.get('stop_acknowledged'):
                    status, result = 'error', {'error': 'chest_panel_stop_not_acknowledged'}
                self.latest = {'status': status, 'result': result}
                # An error retains ownership until an explicit stop succeeds.
                if status != 'error' and self.active is task:
                    self.active = None
                    self.gate.release(task['id'])
            _acp_notify(task['id'], status, result, 'chest_panel')
