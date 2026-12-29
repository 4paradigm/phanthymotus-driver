"""Head expression screen of Cruzr Y1: show expressions from a dropdown.

Animations are played by the head screen from its own /oem/resource
directory. The screen hangs off the motion board's USB, so a file reaches it
only from there.

The card itself only shows expressions. At driver startup a background task
fills in any of the fifteen emotion animations that are missing from the
screen, using the copies in the driver image; the card does not upload or
install anything. The file's source in the image is a build concern, not a
card concern.
"""
import hashlib
import os
import threading
import time

from face_board_login import AgentError, BoardError, STEP_TIMEOUT_S, run as run_on_board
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
# animations live. The image carries them; the startup task installs missing
# ones.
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

MAX_BYTES = 2 * 1024 * 1024
# The files bundled in the image; the startup task reads them from here.
EXPRESSION_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'face_expressions')
# Only one startup task should talk to the board for this at a time.
_sync_lock = threading.Lock()


def inspect_mp4(data):
    """Return the size and duration of the single H.264 track, or raise ValueError."""
    if not 0 < len(data) <= MAX_BYTES:
        raise ValueError('face_file_size_invalid')

    def boxes(start, end):
        position = start
        while position + 8 <= end:
            size, kind = int.from_bytes(data[position:position + 4], 'big'), data[position + 4:position + 8]
            header = 8
            if size == 1:
                if position + 16 > end:
                    break
                size, header = int.from_bytes(data[position + 8:position + 16], 'big'), 16
            elif size == 0:
                size = end - position
            if size < header or position + size > end:
                raise ValueError('face_file_not_mp4')
            yield kind, position + header, position + size
            position += size

    top = list(boxes(0, len(data)))
    moov = next(((start, end) for kind, start, end in top if kind == b'moov'), None)
    if not top or top[0][0] != b'ftyp' or moov is None:
        raise ValueError('face_file_not_mp4')
    tracks = []
    for kind, start, end in boxes(*moov):
        if kind == b'trak':
            tracks.append(list(boxes(start, end)))
    visual = []
    for track in tracks:
        media = next(((start, end) for kind, start, end in track if kind == b'mdia'), None)
        if media is None:
            continue
        header = table = None
        for kind, start, end in boxes(*media):
            if kind == b'mdhd':
                header, header_end = start, end
            if kind == b'minf':
                table = next(((s, e) for k, s, e in boxes(start, end) if k == b'stbl'), None)
        if header is None or table is None:
            continue
        if header >= header_end:
            raise ValueError('face_file_not_mp4')
        fields = {0: ((12, 16), (16, 20)), 1: ((20, 24), (24, 32))}.get(data[header])
        if fields is None:
            continue
        if header + fields[1][1] > header_end:
            raise ValueError('face_file_not_mp4')
        scale, length = (int.from_bytes(data[header + a:header + b], 'big') for a, b in fields)
        entries = [entry for kind, start, end in boxes(*table) if kind == b'stsd' for entry in boxes(start + 8, end)]
        for kind, start, end in entries:
            if kind == b'avc1' and start + 28 <= end:
                visual.append((int.from_bytes(data[start + 24:start + 26], 'big'),
                               int.from_bytes(data[start + 26:start + 28], 'big'), length / scale if scale else 0))
    if len(visual) != 1 or len(tracks) > 2:
        raise ValueError('face_file_needs_one_h264_video_track')
    width, height, seconds = visual[0]
    if width != height or not 16 <= width <= 848:
        raise ValueError('face_file_must_be_square')
    if not 0 < seconds <= 10:
        raise ValueError('face_file_duration_invalid')
    return {'width': width, 'height': height, 'duration_s': round(seconds, 3), 'bytes': len(data)}


def board(step, *arguments, deadline, data=None):
    """One step on the motion board: a login, the agent, and it is gone."""
    try:
        return run_on_board(step, *arguments, data=data, deadline=deadline)
    except BoardError as exc:
        raise RuntimeError('face_board_failed:' + exc.reason) from None
    except AgentError as exc:
        raise RuntimeError('face_' + exc.reason) from None


def _image_data(name):
    """The image's copy of one emotion animation, checked before it goes to the screen."""
    path = os.path.join(EXPRESSION_DIR, name + '.mp4')
    try:
        with open(path, 'rb') as handle:
            data = handle.read(MAX_BYTES + 1)
    except OSError:
        raise RuntimeError('face_image_unreadable:' + name) from None
    inspect_mp4(data)
    return data


def sync_builtin_expressions():
    """Put any missing emotion animations on the screen from the image.

    Runs at driver startup in the background. A missing file is installed with
    the same motion-board step and SHA-256 verification the card used to use.
    It never changes the expression on display. Failures are reported in the
    driver log; the card can still show the vendor animations.
    """
    if not _sync_lock.acquire(blocking=False):
        print('[face-sync] already running', flush=True)
        return {'state': 'busy'}
    try:
        try:
            answer = board('files', deadline=time.monotonic() + STEP_TIMEOUT_S)
            on_screen = answer.get('files')
            if not isinstance(on_screen, list):
                raise RuntimeError('face_board_failed:board_answer_invalid')
        except Exception as exc:
            print('[face-sync] screen cannot be read: ' + str(exc), flush=True)
            return {'state': 'error', 'error': str(exc)}
        missing = [name for name in EMOTION_EXPRESSIONS if name not in set(on_screen)]
        if not missing:
            print('[face-sync] emotion animations already on the screen', flush=True)
            return {'state': 'completed', 'missing': [], 'installed': [], 'failed': []}
        installed, failed = [], []
        for name in missing:
            try:
                data = _image_data(name)
                board('upload', name, hashlib.sha256(data).hexdigest(), data=data,
                      deadline=time.monotonic() + STEP_TIMEOUT_S)
                installed.append(name)
                print('[face-sync] installed ' + name, flush=True)
            except Exception as exc:
                failed.append({'name': name, 'error': str(exc)})
                print('[face-sync] ' + name + ' not installed: ' + str(exc), flush=True)
                if str(exc).startswith('face_board_failed:'):
                    break
        return {'state': 'completed' if not failed else 'partial',
                'missing': missing, 'installed': installed, 'failed': failed}
    finally:
        _sync_lock.release()


def _sync_in_background():
    try:
        sync_builtin_expressions()
    except Exception as exc:
        print('[face-sync] failed: ' + type(exc).__name__ + ': ' + str(exc), flush=True)


def start_face_sync():
    """Start the one background task that keeps the screen's emotion files complete."""
    thread = threading.Thread(target=_sync_in_background, name='face-sync', daemon=True)
    thread.start()
    return thread


class FacePlugin:
    def __init__(self, config, worker):
        self.worker = worker

    def get_tool(self):
        options = [{'const': name, 'title': EXPRESSION_LABELS.get(name, name)} for name in ALL_EXPRESSIONS]
        schema = action_schema({
            'start': ([], '检查表情屏服务是否可用；不改变表情。'),
            'info': ([], '读取表情屏报告的状态；可显示的表情在 show 的下拉里。'),
            'show': (['expression'], '从下拉框里选一个表情，在头部表情屏上显示，直到被替换。'),
            'stop': ([], '关闭卡片；不改变表情。')},
            {'expression': {'type': 'string', 'enum': list(ALL_EXPRESSIONS),
                            'oneOf': options,
                            'description': '要显示的表情。原厂表情：' + ', '.join(SHOWABLE)
                            + '。情绪表情：' + ', '.join(EMOTION_EXPRESSIONS) + '。'}})
        schema.update({'x-resource': 'face', 'x-is-dangerous': False})
        definition = tool('face', 'actuator', 'Y1 头部表情屏：从下拉框选择一个表情显示；原厂表情与情绪表情都可直接选择。情绪表情缺失时由驱动启动自动补齐，卡片只负责显示。急停或故障期间不更换表情。', schema)
        return definition

    def start(self):
        return self.dispatch('start', {})

    def stop(self):
        return {'state': 'idle'}

    def _safety_clear(self):
        # The backend works the verdict out: every source that can be read says
        # that there is no e-stop (and, apart from the e-stop service, no
        # fault), and the arms, which this robot can never read, are named as
        # such. Only that verdict lets the screen be changed.
        safety = self.worker.call('estop.latest')
        safety = safety if isinstance(safety, dict) else {}
        if safety.get('screen_clear') is not True:
            if safety.get('estop') is True or safety.get('fault') is True:
                raise RuntimeError('face_safety_expression_active')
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
