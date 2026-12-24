"""One upright figure eight from the measured CAN-B end pose."""
import math
import threading
import time
from dataclasses import replace

from common.vendor_runtime import action_schema, tool
from agilex.piper.intent_motion import checked_state, end_pose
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
            'draw_eight': ([], '左臂从当前位置画一遍竖直 8 字，宽 100 mm、高 150 mm，约 10 秒'),
            'execution_status': ([], '查询进度和完成结果'),
            'cancel_execution': ([], '请求停止画 8'),
            'start': ([], '启动卡片，不运动'),
            'stop': ([], '停止卡片并取消动作'),
            'info': ([], '查询卡片状态'),
        }
        schema = action_schema(actions, {})
        schema['properties']['action']['default'] = 'execution_status'
        return tool(NAME, 'actuator', 'PiPER 左臂画 8 字（CAN-B，基座 XZ 平面）', schema)

    def dispatch(self, action, args):
        if set(args) - {'action', 'instance_id', '_tool_name', '_trace_id'}:
            return dict(state='blocked', reason='invalid_parameters', executed=False)
        with self.lock:
            if action in ('stop', 'cancel_execution'):
                self.cancel.set()
                if self.result['state'] == 'running':
                    self.result['state'] = 'stopping'
            elif action == 'draw_eight':
                if self.result['state'] in ('running', 'stopping'):
                    return dict(state='blocked', reason='trajectory_busy', executed=False)
                self.cancel.clear()
                self.result = dict(state='running', executed=False, points_sent=0)
                threading.Thread(target=self._run, daemon=True).start()
            elif action not in ('start', 'info', 'execution_status', 'get_status'):
                return dict(state='blocked', reason='unknown_action', executed=False)
            return self.result.copy()

    def _check(self):
        if self.cancel.is_set() or self.runtime.cancel.is_set():
            raise RuntimeError('trajectory_cancelled')
        self.runtime.require_motion_permission()

    def _run(self):
        try:
            with self.runtime.operation(NAME, 'draw_eight'):
                self._check()
                config = self.runtime.config
                if (config.get('trajectory') or {}).get('execution_enabled', True) is not True:
                    raise RuntimeError('trajectory_execution_disabled')
                if config.get('can_interface') != 'can_b':
                    raise RuntimeError('expected_can_b')
                driver = self.runtime.connected()
                if driver.can_name != 'can_b':
                    raise RuntimeError('expected_can_b')
                checked_state(driver, ready=True)
                require_controller_idle(driver)
                self._draw(driver, end_pose(driver))
            outcome = dict(state='completed', executed=True)
        except Exception as exc:
            outcome = dict(state='failed', reason=str(exc), executed=False)
            if self.result.get('motion_output'):
                outcome['state'] = 'stop_unconfirmed'
            elif str(exc) == 'trajectory_cancelled':
                outcome['state'] = 'cancelled'
        with self.lock:
            self.result.update(outcome)

    def _draw(self, driver, origin):
        def mark_output():
            with self.lock:
                self._check()
                self.result['motion_output'] = True

        try:
            for i, target in enumerate(targets(origin), 1):
                started = time.monotonic()
                send_target(driver, target, SPEED_PERCENT, 'pose', self._check,
                            on_target_submission=mark_output)
                sent = time.time()
                with self.lock:
                    self.result['points_sent'] = i
                # A slow move extends the schedule. Never replay missed points in a burst.
                while True:
                    self._check()
                    state = checked_state(driver, ready=True)
                    status = _status(driver)
                    pose = end_pose(driver)
                    elapsed = time.monotonic() - started
                    if elapsed > 1:
                        raise RuntimeError('trajectory_tracking_timeout')
                    if (elapsed >= DURATION / SEGMENTS
                            and min(state.feedback_time, status.time_stamp, pose.feedback_time) > sent
                            and int(status.arm_status.motion_status) == 0
                            and math.dist(pose.position_mm, target.position_mm) <= .5
                            and orientation_error(pose.orientation_deg, target.orientation_deg) <= 1):
                        break
                    self.cancel.wait(min(.01, max(.002, DURATION / SEGMENTS - elapsed)))
            self._check()
        except Exception:
            if self.result.get('motion_output'):
                try:
                    send_target(driver, end_pose(driver), SPEED_PERCENT, 'pose',
                                self.runtime.require_motion_permission, hold=True)
                    with self.lock:
                        self.result['hold_submitted'] = True
                except Exception:
                    with self.lock:
                        self.result['hold_submitted'] = False
            raise
