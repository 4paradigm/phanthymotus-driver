"""Head expression screen of Cruzr Y1: show expressions from a dropdown.

Animations are played by the head screen from its own /oem/resource
directory. The screen hangs off the motion board's USB.

This card only shows expressions: start, info, stop, and show(expression).
The expression is chosen from a dropdown that lists every available
expression, vendor built-ins plus the emotion expressions bundled with
the driver.
"""
from common.vendor_runtime import tool, action_schema

# Every animation the vendor ships on the screen, by its English name. All of
# them can be shown. The safety screens are reserved: an emergency-stop
# picture on the head screen has to mean that the robot really is in e-stop.
BUILTIN = ('abnormal', 'black', 'blue', 'boot', 'charging', 'color', 'default', 'e_stop', 'fault',
           'full_battery', 'gray', 'green', 'low_battery', 'red', 'task_normal', 'task_paused', 'white')
MEANING = {'default': 'standby', 'task_normal': 'task in progress', 'task_paused': 'task paused',
           'abnormal': 'attention needed', 'boot': 'starting up', 'charging': 'charging',
           'full_battery': 'battery full', 'low_battery': 'battery low', 'e_stop': 'emergency stop',
           'fault': 'fault', 'black': 'plain black', 'white': 'plain white', 'red': 'plain red',
           'green': 'plain green', 'blue': 'plain blue', 'gray': 'plain gray', 'color': 'colour bars'}
# The vendor's safety screens. They stay reserved, like every vendor
# animation, but the card does not show them: an emergency-stop picture on the
# head screen has to mean that the robot really is in e-stop.
NOT_SHOWABLE = ('e_stop', 'fault')
SHOWABLE = tuple(name for name in BUILTIN if name not in NOT_SHOWABLE)

# Emotion expressions bundled with the driver. They are played from the
# head screen's /oem/resource directory, the same place the vendor
# animations live; the files ship with the driver image.
EMOTION_EXPRESSIONS = ('angry', 'bored', 'calm', 'confused', 'cool', 'excited', 'funny', 'happy',
                       'love', 'proud', 'sad', 'shy', 'sleepy', 'surprised', 'worried')

# All expressions the card can show, sorted so the dropdown order is stable.
ALL_EXPRESSIONS = tuple(sorted(set(SHOWABLE) | set(EMOTION_EXPRESSIONS)))
# Alias used by the tests and external callers that expect the full list.
EXPRESSIONS = ALL_EXPRESSIONS

# Labels for the dropdown, in the order the card offers them.
EXPRESSION_LABELS = {
    'default': '待机 (Standby)',
    'task_normal': '任务进行中 (Task in Progress)',
    'task_paused': '任务暂停 (Task Paused)',
    'abnormal': '异常提醒 (Attention Needed)',
    'boot': '开机 (Starting Up)',
    'charging': '充电中 (Charging)',
    'full_battery': '电量满 (Battery Full)',
    'low_battery': '电量低 (Battery Low)',
    'black': '纯黑 (Plain Black)',
    'white': '纯白 (Plain White)',
    'red': '纯红 (Plain Red)',
    'green': '纯绿 (Plain Green)',
    'blue': '纯蓝 (Plain Blue)',
    'gray': '纯灰 (Plain Gray)',
    'color': '彩条 (Colour Bars)',
    'happy': '开心 (Happy)',
    'excited': '兴奋 (Excited)',
    'calm': '平静 (Calm)',
    'surprised': '惊讶 (Surprised)',
    'sad': '难过 (Sad)',
    'angry': '生气 (Angry)',
    'shy': '害羞 (Shy)',
    'sleepy': '困了 (Sleepy)',
    'worried': '担心 (Worried)',
    'proud': '骄傲 (Proud)',
    'cool': '酷 (Cool)',
    'funny': '搞怪 (Funny)',
    'love': '爱心 (Love)',
    'confused': '困惑 (Confused)',
    'bored': '无聊 (Bored)',
}


class FacePlugin:
    def __init__(self, config, worker):
        self.worker = worker

    def get_tool(self):
        options = [{'const': name, 'title': EXPRESSION_LABELS.get(name, name)} for name in ALL_EXPRESSIONS]
        schema = action_schema({
            'start': ([], '检查表情屏服务是否可用；不改变表情。'),
            'info': ([], '读取表情屏报告的状态，以及可以显示的表情名称。'),
            'show': (['expression'], '从下拉框里选一个表情，在头部表情屏上显示，直到被替换。'),
            'stop': ([], '关闭卡片；不改变表情。')},
            {'expression': {'type': 'string', 'enum': list(ALL_EXPRESSIONS),
                            'oneOf': options,
                            'description': '要显示的表情。原厂表情：' + ', '.join(SHOWABLE)
                            + '。情绪表情：' + ', '.join(EMOTION_EXPRESSIONS) + '。'}})
        schema.update({'x-resource': 'face', 'x-is-dangerous': False})
        definition = tool('face', 'actuator', 'Y1 头部表情屏：从下拉框选择一个表情显示。原厂表情与情绪表情都可直接选择，急停或故障期间不更换表情。', schema)
        return definition

    def start(self):
        return self.dispatch('start', {})

    def stop(self):
        return {'state': 'idle'}

    def _safety_clear(self):
        # The vendor shows e-stop and fault screens itself; never cover them.
        # Every source that can be read must say that there is no e-stop; its
        # fault counts when it tells of one, as the system source does not.
        # A source that cannot be read is stood for only by there being
        # nothing to read for it, as for the arms of this robot. Any other
        # source that cannot be read, as one that went stale, leaves it
        # unknown whether the robot is in e-stop or fault: the screen is left
        # alone.
        safety = self.worker.call('estop.latest')
        safety = safety if isinstance(safety, dict) else {}
        sources = safety.get('sources')
        sources = [source for source in sources.values() if isinstance(source, dict)] if isinstance(sources, dict) else []
        active = any(source.get('estop') is True or source.get('fault') is True for source in sources)
        if active or safety.get('estop') is True or safety.get('fault') is True:
            raise RuntimeError('face_safety_expression_active')
        for source in sources:
            if source.get('available'):
                if source.get('estop') is not False:
                    raise RuntimeError('face_safety_status_unknown')
            elif source.get('reason') != 'no_verified_arm_safety_source':
                raise RuntimeError('face_safety_status_unknown')
        if not any(source.get('available') for source in sources):
            raise RuntimeError('face_safety_status_unknown')

    def _show(self, expression):
        """Switch the screen. Returns (shown, reason); the reason is '' once shown."""
        try:
            self._safety_clear()
            self.worker.call('face.express', expression=expression)
            return True, ''
        except RuntimeError:
            raise
        except Exception as exc:
            return False, str(exc)

    def dispatch(self, action, args):
        if action == 'stop':
            return {'state': 'idle'}
        if action in ('start', 'info'):
            try:
                status = self.worker.call('face.status')
                if not isinstance(status, dict):
                    raise RuntimeError('face_status_invalid')
                expressing = status.get('expressing')
            except Exception as exc:
                return {'state': 'error', 'error': str(exc)}
            if action == 'start':
                return {'state': 'ready', 'expressing': expressing}
            return {'state': 'idle', 'expressing': expressing}
        if action == 'show':
            try:
                expression = args.get('expression')
                if not isinstance(expression, str) or expression not in ALL_EXPRESSIONS:
                    raise ValueError('expression_not_allowed:用下拉框选择要显示的表情')
                if expression in NOT_SHOWABLE:
                    raise ValueError('expression_not_showable:急停和故障画面由原厂自动切换，不能手动显示')
                shown, reason = self._show(expression)
                result = {'state': 'completed', 'expression': expression, 'shown': shown}
                if reason:
                    result['warning'] = 'face_not_shown:' + reason
                return result
            except Exception as exc:
                return {'state': 'error', 'error': str(exc)}
        return {'state': 'error', 'error': 'unknown_action'}
