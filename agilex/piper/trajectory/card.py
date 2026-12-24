"""Draw one upright eight using the measured PiPER joint posture."""
import math
import threading
import time
from uuid import uuid4

from common.vendor_runtime import action_schema, tool
from agilex.piper.intent_motion import checked_state
from agilex.piper.intent_teaching import exit_teaching_and_hold
from agilex.piper.user_motion import _status, require_controller_idle, send_target
from .continuous import PERIOD, SAMPLES, max_delta, plan, tip_mm

NAME = 'piper_trajectory'
SPEED_PERCENT = 10
MAX_LEAD_DEG = 2.0


def settled(driver, goal, sent, check, timeout):
    """Only the endpoint and a measured hold require a stable half second."""
    deadline = time.monotonic() + timeout
    since = None
    previous = sent
    while time.monotonic() < deadline:
        check()
        state = checked_state(driver, ready=True)
        status = _status(driver)
        stamp = min(state.feedback_time, status.time_stamp)
        q = state.joints_deg
        if (int(status.arm_status.motion_status) != 0 or max_delta(q, goal) > .5
                or math.dist(tip_mm(q), tip_mm(goal)) > 1):
            since = None
        elif stamp > previous:
            if since is None or max_delta(q, baseline) > .1:
                baseline, first_stamp, since = tuple(q), stamp, time.monotonic()
            elif stamp - first_stamp >= .5 and time.monotonic() - since >= .5:
                return True
        previous = max(previous, stamp)
        time.sleep(.05)
    return False


def check_progress(watches, target, measured, now):
    # PR #1004: a moving axis must not hide another axis that has stalled.
    for i, (goal, value) in enumerate(zip(target, measured, strict=True)):
        error = goal - value
        if abs(error) < 1:
            watches[i] = None
            continue
        direction = 1 if error > 0 else -1
        watch = watches[i]
        if not watch or direction != watch[0] or (value - watch[1])*direction >= .15:
            watches[i] = (direction, value, now)
        elif now - watch[2] >= .45:
            raise RuntimeError(f'joint_stalled J{i+1}')


class Card:
    def __init__(self, runtime):
        self.runtime = runtime
        self.lock = threading.Lock()
        self.cancel = threading.Event()
        self.result = dict(state='idle', executed=False)

    def start(self):
        pass

    def stop(self):
        with self.lock:
            self.cancel.set()

    def get_tool(self):
        actions = {
            'draw_eight': (['take_control'], '夹爪画一遍竖直 8 字，100 × 150 mm，约 10 秒。朝向会变化，结束回原姿态'),
            'exit_teaching_and_hold': (['take_control'], '仅退出静止示教并保持当前关节角，不画 8。需现场确认交接'),
            'get_status': ([], '只读查询运动许可、连接、控制模式和最近一次任务，不主动连接'),
            'execution_status': ([], '查询最近一次任务。running 仅表示已受理，completed 表示已完成'),
            'cancel_execution': ([], '请求停止画 8'),
            'start': ([], '启动卡片，不运动'),
            'stop': ([], '停止卡片并取消动作'),
            'info': ([], '查询卡片状态'),
        }
        schema = action_schema(actions, {
            'take_control': dict(type='boolean', default=False, title='确认本次示教交接',
                                 description='仅当现场人员明确确认机械臂静止、已松手并离开运动范围，且允许本次切换到 CAN 时勾选'),
        })
        schema.update({'additionalProperties': False, 'x-manual-execution': True,
                       'x-resource': 'arm', 'x-is-dangerous': True,
                       'x-hooks': {event: {'action': 'cancel_execution'}
                                   for event in ('on_interrupt_motion', 'on_interrupt_all')},
                       'x-completion': {'actions': ['draw_eight', 'exit_teaching_and_hold'], 'timeout': 45}})
        schema['properties']['action']['default'] = 'execution_status'
        return tool(NAME, 'actuator', 'PiPER 左臂画 8 字（CAN-B，基座 XZ 平面）', schema)

    def dispatch(self, action, args):
        if action == 'get_status':
            snapshot = self.runtime.read_monitor_snapshot()
            with self.lock:
                return dict(self.result, **{k: snapshot.get(k) for k in (
                    'motion_enabled', 'connected', 'can_interface', 'fresh', 'control_mode',
                    'enabled', 'faults', 'busy', 'reasons')})
        if set(args) - {'action', 'instance_id', '_tool_name', '_trace_id', 'take_control'}:
            return dict(state='blocked', reason='invalid_parameters', executed=False)
        with self.lock:
            if action in ('stop', 'cancel_execution'):
                self.cancel.set()
                if self.result['state'] == 'running':
                    self.result['state'] = 'stopping'
            elif action in ('draw_eight', 'exit_teaching_and_hold'):
                if self.result['state'] in ('running', 'stopping'):
                    return dict(state='blocked', reason='trajectory_busy', executed=False)
                takeover = args.get('take_control', False)
                if type(takeover) is not bool:
                    return dict(state='blocked', reason='invalid_parameters', executed=False)
                if action == 'exit_teaching_and_hold' and not takeover:
                    return dict(state='blocked', reason='teaching_handoff_required', executed=False)
                self.cancel.clear()
                task_id = f'{NAME}_{uuid4().hex}'
                self.runtime.completions.reserve(task_id, NAME, action)
                self.result = dict(state='running', task_id=task_id, action_id=task_id, action=action,
                                   executed=False, points_sent=0)
                threading.Thread(target=self._run, args=(action, takeover), daemon=True).start()
            elif action == 'start' and self.result['state'] not in ('running', 'stopping'):
                return dict(state='ready', executed=False)
            elif action not in ('start', 'info', 'execution_status'):
                return dict(state='blocked', reason='unknown_action', executed=False)
            return self.result.copy()

    def _check(self):
        if self.cancel.is_set() or self.runtime.cancel.is_set():
            raise RuntimeError('trajectory_cancelled')
        self.runtime.require_motion_permission()

    def _mark_output(self):
        with self.lock:
            self._check()
            self.result['motion_output'] = True

    def _run(self, action, takeover):
        try:
            with self.runtime.operation(NAME, action):
                self._check()
                config = self.runtime.config
                if (config.get('trajectory') or {}).get('execution_enabled', True) is not True:
                    raise RuntimeError('trajectory_execution_disabled')
                if config.get('can_interface') != 'can_b':
                    raise RuntimeError('expected_can_b')
                driver = self.runtime.connected()
                if driver.can_name != 'can_b':
                    raise RuntimeError('expected_can_b')
                state = checked_state(driver, allow_teaching=True)
                if state.control_mode.startswith('TEACHING_MODE'):
                    if not takeover:
                        raise RuntimeError('teaching_handoff_required')
                    with self.lock:
                        self.result['stage'] = 'exiting_teaching'
                    exit_teaching_and_hold(driver, on_switch=self._mark_output, require_permission=self._check)
                self._check()
                ready = checked_state(driver, ready=True)
                require_controller_idle(driver)
                if action == 'draw_eight':
                    with self.lock:
                        self.result['stage'] = 'planning'
                    self._draw(driver, tuple(ready.joints_deg))
                self._check()
            outcome = dict(state='completed', executed=bool(self.result.get('motion_output')),
                           confirmed_mode=ready.control_mode)
        except Exception as exc:
            outcome = dict(state='failed', reason=str(exc), executed=False)
            with self.lock:
                unconfirmed = self.result.get('motion_output') and not self.result.get('hold_confirmed')
            if unconfirmed:
                outcome['state'] = 'stop_unconfirmed'
            elif str(exc) == 'trajectory_cancelled':
                outcome['state'] = 'cancelled'
        with self.lock:
            self.result.pop('stage', None)
            self.result.update(outcome)
            result = self.result.copy()
        task_id = result['task_id']
        status = result['state'] if result['state'] in ('completed', 'cancelled') else 'error'
        completions = self.runtime.completions
        completions.finish(task_id, status, result)
        time.sleep(completions.RESPONSE_GRACE)
        completions.deliver(task_id, status, result, NAME)

    def _draw(self, driver, origin):
        commands = plan(origin, driver.joint_bounds_deg(), self._check)
        state = checked_state(driver, ready=True)
        require_controller_idle(driver)
        if max_delta(state.joints_deg, origin) > .1:
            raise RuntimeError('pose_changed_during_planning')
        with self.lock:
            self.result.update(stage='drawing', points_total=len(commands))
        previous = origin
        stamp = state.feedback_time
        watches = [None] * 6
        index = 0
        started = tick = time.perf_counter()
        attempted = False

        def mark_target():
            nonlocal attempted
            self._mark_output()
            attempted = True

        try:
            while index < len(commands):
                # Use the high-resolution sleep timer. A coarse Event.wait can
                # round 50 ms to 62.5 ms on the Windows simulation host.
                while (remaining := tick + PERIOD - time.perf_counter()) > 0:
                    self._check()
                    time.sleep(min(.01, remaining))
                self._check()
                now = time.perf_counter()
                if now - tick > 3 * PERIOD or now - started > 2 * SAMPLES * PERIOD:
                    raise RuntimeError('trajectory_deadline_missed')
                tick = now
                state = checked_state(driver, ready=True)
                if state.feedback_time <= stamp or not 0 <= time.time() - state.feedback_time < .1:
                    raise RuntimeError('trajectory_feedback_stale')
                stamp = state.feedback_time
                measured = state.joints_deg
                lag = max_delta(previous, measured)
                if lag > MAX_LEAD_DEG:
                    raise RuntimeError('trajectory_tracking_error')
                check_progress(watches, previous, measured, now)
                target = commands[index]
                if max_delta(target, measured) > MAX_LEAD_DEG:
                    continue  # Keep the same knot pending while feedback catches up.
                send_target(driver, target, SPEED_PERCENT, 'joints', self._check,
                            on_target_submission=mark_target)
                tick = time.perf_counter()  # Never catch up a delayed send with a burst.
                previous = target
                index += 1
                with self.lock:
                    self.result.update(points_sent=index, tracking_error_deg=round(lag, 3))
            with self.lock:
                self.result['stage'] = 'settling'
            if not settled(driver, previous, time.time(), self._check, 3.):
                raise RuntimeError('trajectory_settle_timeout')
        except Exception:
            with self.lock:
                self.result.update(last_target_deg=previous, actual_deg=tuple(state.joints_deg))
            if attempted:
                self._hold(driver)
            raise

    def _hold(self, driver):
        submitted = confirmed = False
        try:
            hold = checked_state(driver, ready=True).joints_deg
            send_target(driver, hold, 1, 'joints', self.runtime.require_motion_permission, hold=True)
            submitted = True
            confirmed = settled(driver, hold, time.time(), lambda: None, 1.5)
        except Exception as exc:
            with self.lock:
                self.result['hold_error'] = str(exc)
        with self.lock:
            self.result.update(hold_submitted=submitted, hold_confirmed=confirmed)
