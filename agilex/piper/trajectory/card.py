"""One upright figure eight from the measured CAN-B end pose."""
import math
import threading
import time
from dataclasses import replace
from uuid import uuid4

from common.vendor_runtime import action_schema, tool
from agilex.piper.intent_motion import checked_state, end_pose
from agilex.piper.intent_teaching import exit_teaching_and_hold
from agilex.piper.user_motion import (
    _status, orientation_error, require_controller_idle, send_target,
)

NAME = 'piper_trajectory'
SEGMENTS = 80
DURATION = 10.0
SPEED_PERCENT = 10


def targets(origin):
    x, y, z = origin.position_mm
    for i in range(1, SEGMENTS + 1):
        angle = math.tau * i / SEGMENTS
        point = (x + 50 * math.sin(2 * angle), y, z + 75 * math.sin(angle))
        yield origin if i in (SEGMENTS // 2, SEGMENTS) else replace(origin, position_mm=point)


def hold_confirmed(driver, target, sent):
    """Read only. Require advancing feedback for a full stable half second."""
    deadline = time.monotonic() + 1.5
    baseline = None
    previous = sent
    while time.monotonic() < deadline:
        state = checked_state(driver, ready=True)
        status = _status(driver)
        pose = end_pose(driver)
        stamp = min(state.feedback_time, status.time_stamp, pose.feedback_time)
        if (int(status.arm_status.motion_status) != 0
                or math.dist(pose.position_mm, target.position_mm) > .5
                or orientation_error(pose.orientation_deg, target.orientation_deg) > 1):
            baseline = None
        elif stamp > previous:
            if baseline is None:
                baseline = state.joints_deg
                since = time.monotonic()
                first_stamp = stamp
            elif max(abs(a-b) for a, b in zip(state.joints_deg, baseline)) > .1:
                baseline = None
            elif stamp - first_stamp >= .5 and time.monotonic() - since >= .5:
                return True
        previous = max(previous, stamp)
        time.sleep(.05)
    return False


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
            'draw_eight': (['take_control'], '从当前位置画一遍竖直 8 字，100 × 150 mm，约 10 秒。受理后查询 execution_status'),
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
                self.result = dict(state='running', task_id=uuid4().hex, action=action,
                                   executed=False, points_sent=0)
                threading.Thread(target=self._run, args=(action, takeover), daemon=True).start()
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
                        self.result['stage'] = 'drawing'
                    self._draw(driver, end_pose(driver))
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

    def _draw(self, driver, origin):
        attempted = False

        def mark_target():
            nonlocal attempted
            self._mark_output()
            attempted = True

        try:
            for i, target in enumerate(targets(origin), 1):
                started = time.monotonic()
                send_target(driver, target, SPEED_PERCENT, 'pose', self._check,
                            on_target_submission=mark_target)
                sent = time.time()
                with self.lock:
                    self.result['points_sent'] = i
                last_errors = []
                # A slow move extends the schedule. Never replay missed points in a burst.
                while True:
                    self._check()
                    state = checked_state(driver, ready=True)
                    status = _status(driver)
                    pose = end_pose(driver)
                    elapsed = time.monotonic() - started
                    position_error = math.dist(pose.position_mm, target.position_mm)
                    angle_error = orientation_error(pose.orientation_deg, target.orientation_deg)
                    motion = int(status.arm_status.motion_status)
                    stamps = dict(joint=state.feedback_time, status=status.time_stamp, pose=pose.feedback_time)
                    errors = [key + '_not_updated' for key, stamp in stamps.items() if stamp <= sent]
                    if motion != 0:
                        errors.append('controller_moving')
                    if not position_error <= .5:
                        errors.append('position_error')
                    if not angle_error <= 1:
                        errors.append('orientation_error')
                    if elapsed > 1:
                        with self.lock:
                            self.result['tracking'] = dict(
                                point=i, elapsed_ms=round(elapsed*1000), last_pending=last_errors,
                                pending_at_timeout=errors, motion_status=motion,
                                position_error_mm=round(position_error, 4),
                                orientation_error_deg=round(angle_error, 4),
                                target_mm=target.position_mm, actual_mm=pose.position_mm,
                                target_deg=target.orientation_deg, actual_deg=pose.orientation_deg,
                                joints_deg=state.joints_deg)
                        raise RuntimeError('trajectory_tracking_timeout')
                    if elapsed >= DURATION / SEGMENTS and not errors:
                        break
                    last_errors = errors
                    self.cancel.wait(min(.01, max(.002, DURATION / SEGMENTS - elapsed)))
            self._check()
        except Exception:
            if attempted:
                submitted = False
                confirmed = False
                try:
                    hold = end_pose(driver)
                    send_target(driver, hold, SPEED_PERCENT, 'pose',
                                self.runtime.require_motion_permission, hold=True)
                    submitted = True
                    confirmed = hold_confirmed(driver, hold, time.time())
                except Exception as exc:
                    with self.lock:
                        self.result['hold_error'] = str(exc)
                with self.lock:
                    self.result.update(hold_submitted=submitted, hold_confirmed=confirmed)
            raise
