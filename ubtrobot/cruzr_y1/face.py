"""Head expression screen of Cruzr Y1 through the motion board's Expresser service."""
import re
from common.vendor_runtime import tool, action_schema

BUILTIN = ('default', 'task_normal', 'task_paused', 'abnormal')
# Boot, battery and safety screens are switched by the vendor itself; a card
# must never show or hide them.
RESERVED = ('boot', 'charging', 'full_battery', 'low_battery', 'e_stop', 'fault')
NAME = re.compile(r'[a-z0-9_]{1,32}')


class FacePlugin:
    def __init__(self, config, worker):
        self.worker = worker
        custom = config.get('custom', [])
        if not isinstance(custom, list) or any(not isinstance(name, str) or not NAME.fullmatch(name) for name in custom):
            raise ValueError('face_custom_names_invalid')
        if any(name in RESERVED or name in BUILTIN for name in custom) or len(set(custom)) != len(custom):
            raise ValueError('face_custom_names_invalid')
        self.custom = tuple(custom)

    @property
    def allowed(self):
        return BUILTIN + self.custom

    def get_tool(self):
        schema = action_schema({
            'start': ([], '检查表情屏服务是否可用；不改变表情。'),
            'info': ([], '读取表情屏报告的状态，以及允许显示的表情列表。'),
            'show': (['expression'], '在头部表情屏上显示一个表情，直到被替换。只接受允许列表中的名称。'),
            'stop': ([], '关闭卡片；不改变表情。')},
            {'expression': {'type': 'string', 'enum': list(self.allowed),
                            'description': '要显示的表情。内置：default 待机、task_normal 任务进行中、task_paused 任务暂停、abnormal 异常提醒；其余为已添加到表情屏的自定义表情。'}})
        schema.update({'x-resource': 'face', 'x-is-dangerous': False})
        return tool('face', 'actuator', 'Y1 头部表情屏：按名称显示内置或自定义的表情动画。急停或故障期间不更换表情。', schema)

    def start(self):
        return self.dispatch('start', {})

    def stop(self):
        return {'state': 'idle'}

    def dispatch(self, action, args):
        if action == 'stop':
            return {'state': 'idle'}
        if action in ('start', 'info'):
            try:
                status = self.worker.call('face.status')
            except Exception as exc:
                return {'state': 'error', 'error': str(exc)}
            if action == 'start':
                return {'state': 'ready', 'expressing': status.get('expressing')}
            return {'state': 'idle', 'expressing': status.get('expressing'), 'allowed': list(self.allowed),
                    'reserved': list(RESERVED)}
        if action != 'show':
            return {'state': 'error', 'error': 'unknown_action'}
        try:
            expression = args.get('expression')
            if not isinstance(expression, str) or expression not in self.allowed:
                raise ValueError('expression_not_allowed')
            # The vendor shows e-stop, fault and low-battery screens itself;
            # never cover them.
            safety = self.worker.call('estop.latest')
            if safety.get('estop') is True or safety.get('fault') is True:
                raise RuntimeError('face_safety_expression_active')
            self.worker.call('face.express', expression=expression)
            return {'state': 'completed', 'expression': expression}
        except Exception as exc:
            return {'state': 'error', 'error': str(exc)}
