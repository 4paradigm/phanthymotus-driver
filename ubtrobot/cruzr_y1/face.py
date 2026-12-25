"""Head expression screen of Cruzr Y1: list, show, upload and delete expressions.

Animations are played by the head screen from its own /oem/resource directory.
The screen hangs off the motion board's USB, so files reach it only from there:
for an upload or a delete the driver logs in on the motion board and runs one
step of the agent next to this file (face_board/agent.py), which is gone when
the step is done.
"""
import hashlib
import json
import os
import re
import tempfile
import threading
from face_board_login import AgentError, BoardError, key_source, run as run_on_board, store_key
# What the backend says of a safety source for which this robot has nothing to read, now or ever: the arms. It is
# the backend's own constant, so that a change of wording there is followed here and does not stop the card.
from native_backend import NEVER_REPORTS
from common import file_intake
from common.vendor_runtime import tool, action_schema

# Every animation the vendor ships on the screen, by its English name. All of
# them can be shown. None of them can be replaced or deleted: the agent on
# the motion board refuses the same names, so keep both lists alike.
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
# Every safety source that cannot be read, other than the arms, leaves it
# unknown whether the robot is in e-stop or fault.
NAME = re.compile(r'[a-z0-9_]{1,32}')
NAME_RULE = '名称只能由小写字母、数字和下划线组成，长度 1 到 32，且不能与已有表情重名'
MAX_BYTES = 2 * 1024 * 1024
# The directory the upload endpoint writes into, taken from the module that owns it.
UPLOAD_DIR = file_intake.DEFAULT_BASE_DIR
# The expressions uploaded through this card, as this host knows them. The
# agent on the motion board keeps its own record of what it installed: that
# one decides what may be deleted there, this one what the card lists.
REGISTRY_FILE = os.environ.get('CRUZR_Y1_FACE_REGISTRY', '/opt/phanthy-motus/data/cruzr_y1/face-custom.json')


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


def inside_upload_dir(path):
    """True when the file, after resolving symlinks and '..', is inside the upload directory."""
    root = os.path.realpath(UPLOAD_DIR)
    try:
        return os.path.commonpath((root, os.path.realpath(path))) == root
    except ValueError:
        return False


def board(step, *arguments, data=None):
    """One step on the motion board: an upload, a delete, or a listing of the screen.

    It is one login on the board, on which the agent runs and is gone. A
    failure is an error of the card that names what failed: face_board_failed:
    with why the board could not be asked, or the agent's own code, as
    face_screen_not_found:no_device_connected or face_file_not_installed.
    """
    try:
        return run_on_board(step, *arguments, data=data)
    except BoardError as exc:
        raise RuntimeError('face_board_failed:' + exc.reason) from None
    except AgentError as exc:
        raise RuntimeError('face_' + exc.reason) from None


class FacePlugin:
    def __init__(self, config, worker):
        self.worker = worker
        self.lock = threading.Lock()
        self.registry_file = config.get('registry_file') or REGISTRY_FILE
        custom = config.get('custom', [])
        if not isinstance(custom, list) or any(not isinstance(name, str) or not NAME.fullmatch(name) for name in custom):
            raise ValueError('face_custom_names_invalid')
        if any(name in BUILTIN for name in custom) or len(set(custom)) != len(custom):
            raise ValueError('face_custom_names_invalid')
        self.configured = tuple(custom)

    def _take_settings(self, args):
        """Take what was saved in the card's settings. It is sent when it is saved, and again at every start."""
        given = args.get('board_key')
        if not isinstance(given, str) or not given.strip():
            return {'state': 'idle', 'login_key': key_source()}
        try:
            store_key(given)
        except BoardError as exc:
            # The reason is a code; nothing of the key is repeated. Agent Core
            # refuses the card's actions while config says so, which is how
            # the one who pasted the key learns that it cannot be used.
            return {'state': 'error', 'error': 'face_board_key_rejected:' + exc.reason, 'adapter_ok': False}
        # Whether the board takes the key is found out by the first upload or delete.
        return {'state': 'completed', 'login_key': key_source()}

    def registered(self):
        try:
            with open(self.registry_file) as handle:
                names = json.load(handle)
        except (OSError, ValueError):
            return []
        if not isinstance(names, list):
            return []
        # A vendor animation is never something this card uploaded.
        return sorted(name for name in names if isinstance(name, str) and NAME.fullmatch(name) and name not in BUILTIN)

    def _write(self, names):
        """Replace the list in one step and force it to disk, so that a power cut
        can never leave the file empty."""
        folder = os.path.dirname(self.registry_file)
        os.makedirs(folder, exist_ok=True)
        fd, temporary = tempfile.mkstemp(dir=folder, prefix='.face-custom-', suffix='.tmp')
        try:
            with os.fdopen(fd, 'w') as handle:
                json.dump(sorted(names), handle)
                handle.flush()
                os.fsync(handle.fileno())
            os.replace(temporary, self.registry_file)
        except BaseException:
            try:
                os.remove(temporary)
            except OSError:
                pass
            raise

    @property
    def allowed(self):
        return SHOWABLE + self.configured + tuple(name for name in self.registered() if name not in self.configured)

    def catalog(self):
        """Every expression with its meaning and where it comes from."""
        uploaded = [name for name in self.registered() if name not in self.configured]
        return ([{'name': name, 'meaning': MEANING[name], 'source': 'vendor'} for name in SHOWABLE]
                + [{'name': name, 'meaning': '', 'source': 'config'} for name in self.configured]
                + [{'name': name, 'meaning': '', 'source': 'uploaded'} for name in uploaded])

    def get_tool(self):
        schema = action_schema({
            'start': ([], '检查表情屏服务是否可用；不改变表情。'),
            'info': ([], '读取表情屏报告的状态、登录运控板的私钥来自哪里（login_key 字段：card_settings 表示卡片设置里填写的，deployment 表示部署提供的，none 表示没有），以及可以显示的表情名称。'),
            'list': ([], '列出全部表情的名称、含义和来源。上传或删除之后重新运行一次即可看到变化。'),
            'show': (['expression'], '输入一个表情名称，在头部表情屏上显示，直到被替换。名称用 list 查询。'),
            'upload': (['file', 'name'], '上传一个自定义表情动画，添加到表情屏并立即显示。文件必须是 H.264 编码的正方形 mp4，不超过 2 MB、10 秒。名称可以留空，留空时按文件名生成；名称只含小写字母、数字和下划线。'),
            'delete': (['target'], '输入一个已上传的自定义表情的名称并删除。原厂表情不能删除。'),
            'stop': ([], '关闭卡片；不改变表情。'),
            'config': (['board_key'], '保存在这张卡片的设置窗口里填写的内容。')},
            {'expression': {'type': 'string', 'pattern': '^[a-z0-9_]{1,32}$',
                            'description': '要显示的表情名称。原厂表情：' + ', '.join(SHOWABLE)
                            + '。其他名称用 list 查询。'},
             'target': {'type': 'string', 'pattern': '^[a-z0-9_]{1,32}$',
                        'description': '要删除的自定义表情名称，只能是本卡上传的表情。名称用 list 查询。'},
             'file': {'type': 'string', 'format': 'file', 'accept': '.mp4', 'uploadTo': 'mcp',
                      'description': '要上传的动画文件，mp4 格式。'},
              'name': {'type': 'string', 'pattern': '^[a-z0-9_]{0,32}$',
                       'description': '上传后的表情名称，只含小写字母、数字和下划线，不能与已有表情重名。留空时按文件名生成。'},
              'board_key': {'type': 'string', 'format': 'password', 'x-sensitive': True,
                            'description': '登录运控板的私钥，在卡片的设置窗口里填写。'}})
        schema.update({'x-resource': 'face', 'x-is-dangerous': False})
        definition = tool('face', 'actuator', 'Y1 头部表情屏：按名称显示或删除表情，上传自定义表情动画，用 list 查询名称。急停或故障期间不更换表情。', schema)
        # The card's settings, behind the button next to it in the canvas's list
        # of cards: one place for them all, as this card is one of a kind on a
        # canvas. The private key is a secret: the field is masked, and never
        # packed into a shared solution.
        definition['configSchema'] = {'type': 'object', 'properties': {
            'board_key': {'type': 'string', 'format': 'password', 'x-sensitive': True, 'scope': 'shared',
                           'description': '登录运控板的私钥。打开私钥文件，复制全部内容粘贴到这里，保存后卡片用它登录运控板，上传和删除表情。'}}}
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
                # The backend lets a source be readable only with its e-stop a
                # fact; were it not one, it would not be known.
                if source.get('estop') is not False:
                    raise RuntimeError('face_safety_status_unknown')
            elif source.get('reason') != NEVER_REPORTS:
                raise RuntimeError('face_safety_status_unknown')
        if not any(source.get('available') for source in sources):
            raise RuntimeError('face_safety_status_unknown')

    def _show(self, expression):
        """Switch the screen. Returns (shown, reason); the reason is '' once shown."""
        try:
            self._safety_clear()
            self.worker.call('face.express', expression=expression)
            return True, ''
        except Exception as exc:
            return False, str(exc)

    def dispatch(self, action, args):
        if action == 'stop':
            return {'state': 'idle'}
        if action == 'list':
            return {'state': 'idle', 'expressions': self.catalog()}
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
            return {'state': 'idle', 'expressing': expressing, 'login_key': key_source(),
                    'expressions': self.catalog()}
        try:
            if action == 'config':
                return self._take_settings(args)
            if action == 'show':
                expression = args.get('expression')
                if isinstance(expression, str) and expression in NOT_SHOWABLE:
                    raise ValueError('expression_not_showable:急停和故障画面由原厂自动切换，不能手动显示')
                if not isinstance(expression, str) or expression not in self.allowed:
                    raise ValueError('expression_not_allowed:用 list 查询可以显示的名称')
                # The vendor shows its e-stop, fault and battery screens itself;
                # this card can see e-stop and fault, never cover those.
                self._safety_clear()
                self.worker.call('face.express', expression=expression)
                return {'state': 'completed', 'expression': expression}
            if action == 'upload':
                name, path = args.get('name') or '', args.get('file')
                if not isinstance(name, str) or (name and not NAME.fullmatch(name)):
                    raise ValueError('face_name_invalid:' + NAME_RULE)
                if not name:
                    if not isinstance(path, str):
                        raise ValueError('face_file_path_invalid')
                    name = re.sub(r'[^a-z0-9]+', '_', os.path.basename(path).rsplit('.', 1)[0].lower()).strip('_')[:32]
                    if not name:
                        raise ValueError('face_name_invalid:' + NAME_RULE)
                if name in BUILTIN or name in self.allowed:
                    raise ValueError('face_name_already_used')
                if not isinstance(path, str) or not inside_upload_dir(path):
                    raise ValueError('face_file_path_invalid')
                try:
                    with open(path, 'rb') as handle:
                        data = handle.read(MAX_BYTES + 1)
                except OSError:
                    raise ValueError('face_file_unreadable') from None
                details = inspect_mp4(data)
                # One upload at a time: the name check, the transfer and the
                # list update must not interleave with another call.
                with self.lock:
                    if name in BUILTIN or name in self.allowed:
                        raise ValueError('face_name_already_used')
                    board('upload', name, hashlib.sha256(data).hexdigest(), data=data)
                    try:
                        self._write(self.registered() + [name])
                    except OSError:
                        # Not listed, the file could never be removed through
                        # the card: take it back off the screen.
                        try:
                            removed = board('delete', name).get('ok') is True
                        except RuntimeError:
                            removed = False
                        raise RuntimeError('face_registry_write_failed:' +
                                           ('file_removed' if removed else 'file_left_on_screen')) from None
                # The file is on the screen now whatever happens next, so the
                # action counts as done; a screen that was not switched is
                # only reported, with the reason.
                shown, reason = self._show(name)
                result = {'state': 'completed', 'expression': name, 'shown': shown, **details}
                if reason:
                    result['warning'] = 'face_not_shown:' + reason
                return result
            if action == 'delete':
                expression = args.get('target')
                with self.lock:
                    if (not isinstance(expression, str) or expression not in self.registered()
                            or expression in self.configured):
                        raise ValueError('face_expression_not_deletable')
                    gone_earlier = False
                    try:
                        board('delete', expression)
                    except RuntimeError as exc:
                        # The agent no longer knows the name. When the file is
                        # not on the screen either, it was removed before, for
                        # example by a delete whose list update then failed:
                        # forget it instead of refusing forever.
                        if str(exc) != 'face_file_not_installed':
                            raise
                        # Only a listing that actually came back can say the
                        # file is absent; anything else keeps the entry.
                        listing = board('files')
                        if not isinstance(listing.get('files'), list):
                            raise RuntimeError('face_screen_unavailable') from None
                        if expression in listing['files']:
                            raise RuntimeError('face_file_on_screen_but_not_installed_by_agent') from None
                        gone_earlier = True
                    try:
                        self._write([name for name in self.registered() if name != expression])
                    except OSError:
                        raise RuntimeError('face_registry_write_failed:file_removed') from None
                # The card cannot tell what the screen is showing, so it always
                # returns it to the standby expression after a delete.
                shown, reason = self._show('default')
                result = {'state': 'completed', 'deleted': expression}
                if gone_earlier:
                    result['note'] = 'file_was_already_off_the_screen'
                if reason:
                    result['warning'] = 'face_default_not_shown:' + reason
                return result
            return {'state': 'error', 'error': 'unknown_action'}
        except Exception as exc:
            return {'state': 'error', 'error': str(exc)}
