"""One text-triggered, feedback-paced stroke on the shared PiPER runtime."""
from dataclasses import replace
import math
import os
import time

from common.vendor_runtime import action_schema, tool
from agilex.piper.intent_motion import (JOG_SPEED_PERCENT, EndPose, cartesian_start_check,
                                        checked_state, end_pose)
from agilex.piper.user_motion import (execute_target, orientation_error,
                                      require_controller_idle, validate_numeric_pose)

NAME = 'piper_write_eight'
COMMAND = '移动一个8字'
SEGMENTS = 32


def definition():
    schema = action_schema({
        'write': (['text'], '仅当用户明确发送“移动一个8字”时调用一次，原样传入文本。'),
        'stop_motion': ([], '停止本卡片的运动'), 'start': ([], '启动卡片'),
        'stop': ([], '停止卡片'), 'info': ([], '查看状态'),
    }, {'text': {'type': 'string', 'title': '文本', 'enum': [COMMAND]}})
    schema.update({'additionalProperties': False, 'x-resource': 'arm', 'x-is-dangerous': True,
                   'x-hooks': {key: {'action': 'stop_motion'} for key in
                               ('on_interrupt_motion', 'on_interrupt_all')},
                   'x-completion': {'actions': ['write'], 'timeout': 150}})
    card = tool(NAME, 'actuator', '从当前末端位置在基座 YZ 平面空划一个宽 20、高 40 mm 的 8 字，保持姿态。', schema)
    card['title'] = '你来写'
    return card


def dispatch(runtime, action, args):
    if action == 'start':
        with runtime.lifecycle:
            if runtime.active_card == NAME:
                return {'state': 'busy', 'executed': False}
            runtime.closed = False
            runtime.stopped_cards.discard(NAME)
        return {'state': 'ready', 'executed': False}
    if action == 'info':
        with runtime.lifecycle:
            stopped = runtime.closed or NAME in runtime.stopped_cards
            return {'state': 'idle' if stopped else 'running' if runtime.active_card == NAME else 'ready',
                    'last_action': runtime.last_actions.get(NAME)}
    if action == 'stop':
        return runtime.request_stop(NAME)
    if action == 'stop_motion':
        return runtime.stop_motion(write_only=True)
    if action != 'write' or args.get('text') != COMMAND or set(args) - {'text', '_tool_name', 'instance_id'}:
        raise ValueError('Expected write with the exact text: ' + COMMAND)
    if runtime.config.get('async_actions', True):
        return runtime.run_async(NAME, action, args)
    return draw(runtime)


def targets(origin):
    x, y, z = origin.position_mm
    for index in range(1, SEGMENTS + 1):
        angle = math.tau * index / SEGMENTS
        position = (x, y + 10 * math.sin(2 * angle), z + 20 * math.sin(angle))
        if index % (SEGMENTS // 2) == 0:
            position = origin.position_mm
        validate_numeric_pose((*position, *origin.orientation_deg))
        yield replace(origin, position_mm=position)


def draw(runtime):
    with runtime.operation(NAME, 'write'):
        runtime.require_motion_permission()
        driver = runtime.connected(cancel_event=runtime.cancel)
        previous = end_pose(driver)
        path = list(targets(previous))
        # Leave time for the last submitted segment's 60 s arrival timeout.
        deadline = time.monotonic() + 80
        for target in path:
            driver._check_cancelled()
            runtime.require_motion_permission()
            cartesian_start_check(driver, checked_state(driver, ready=True))
            require_controller_idle(driver)
            actual = end_pose(driver)
            if (math.dist(actual.position_mm, previous.position_mm) > .5 or
                    orientation_error(actual.orientation_deg, previous.orientation_deg) > 1):
                raise RuntimeError('Arm drifted from the stroke; remaining targets cancelled.')
            if time.monotonic() >= deadline:
                raise RuntimeError('Stroke timed out; remaining targets cancelled.')
            result = execute_target(driver, target, JOG_SPEED_PERCENT, 'pose',
                                    require_permission=runtime.require_motion_permission)
            previous = target
        return {'state': 'completed', 'executed': True, 'segments': len(path),
                'actual': result['actual'], 'reference_frame': 'base_yz'}


class SimulationPlugin:
    """Canvas-only driver; intentionally exposes no PiPER hardware cards."""
    def __init__(self):
        self.stopped = False

    def get_tools(self):
        card = definition()
        card['title'] = '你来写（仿真）'
        card['description'] += ' 仿真模式：返回虚拟轨迹，不连接或控制机械臂。'
        return [card]

    def start(self):
        self.stopped = False
        return {'state': 'ready'}

    def stop(self):
        self.stopped = True

    def dispatch(self, action, args):
        if action == 'start':
            return self.start()
        if action == 'stop':
            self.stop()
            return {'state': 'idle'}
        if action == 'info':
            return {'state': 'idle' if self.stopped else 'ready', 'simulation_only': True}
        if action == 'stop_motion':
            return {'state': 'idle', 'operation_stopping': False, 'simulation_only': True}
        if self.stopped:
            raise RuntimeError('Simulation card is stopped; start it before use.')
        if action != 'write' or args.get('text') != COMMAND or set(args) - {'text', '_tool_name', 'instance_id'}:
            raise ValueError('Expected write with the exact text: ' + COMMAND)
        points = list(targets(EndPose((0., 0., 0.), (0., 0., 0.), 0.)))
        return {'state': 'completed', 'executed': False, 'simulated': True,
                'message': '仿真完成；仅生成虚拟轨迹，未连接或控制机械臂。',
                'segments': len(points), 'reference_frame': 'simulated_base_yz',
                'trajectory_mm_deg': [list((*p.position_mm, *p.orientation_deg)) for p in points]}
