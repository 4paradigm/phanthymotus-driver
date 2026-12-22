"""Head expression screen of Cruzr Y1: show, upload and delete expressions.

Animations are played by the head screen from its own /oem/resource directory.
The screen hangs off the motion board's USB, so files reach it through a small
helper service on the motion board (face_helper/), not directly from here.
"""
import json
import os
import re
import threading
import urllib.error
import urllib.request
from common.vendor_runtime import tool, action_schema

BUILTIN = ('default', 'task_normal', 'task_paused', 'abnormal')
LABELS = {'default': '待机', 'task_normal': '任务进行中', 'task_paused': '任务暂停', 'abnormal': '异常提醒'}
# The other 13 animations the vendor ships on the screen: boot, battery and
# safety screens plus plain colours. The vendor switches between them itself,
# so a card must never show, overwrite or delete them. The helper on the
# motion board refuses the same names; keep both lists alike.
RESERVED = ('black', 'blue', 'boot', 'charging', 'color', 'e_stop', 'fault', 'full_battery', 'gray',
            'green', 'low_battery', 'red', 'white')
NAME = re.compile(r'[a-z0-9_]{1,32}')
NAME_RULE = '名称只能由小写字母、数字和下划线组成，长度 1 到 32，且不能使用原厂保留的名称'
MAX_BYTES = 2 * 1024 * 1024
UPLOAD_DIR = os.environ.get('FILE_INTAKE_DIR', '/work/uploads')
REGISTRY_FILE = os.environ.get('CRUZR_Y1_FACE_REGISTRY', '/opt/phanthy-motus/data/cruzr_y1/face-custom.json')
TOKEN_FILE = os.environ.get('CRUZR_Y1_FACE_HELPER_TOKEN_FILE',
                            '/opt/phanthy-motus/data/cruzr_y1/face-helper.token')
HELPER_URL = os.environ.get('CRUZR_Y1_FACE_HELPER_URL', 'http://192.168.1.112:18760')
# Below the 60 s an actuator tool call may take, so a slow transfer is reported
# as a failure instead of completing after Agent Core has given up on the call.
HELPER_TIMEOUT = 30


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


def helper(method, name, body=None):
    if not os.path.isfile(TOKEN_FILE):
        raise RuntimeError('face_helper_token_missing')
    with open(TOKEN_FILE) as handle:
        token = handle.read().strip()
    if not re.fullmatch(r'[0-9a-f]{64}', token):
        raise RuntimeError('face_helper_token_invalid')
    request = urllib.request.Request(HELPER_URL + '/face/files' + ('/' + name if name else ''), data=body,
                                      method=method, headers={'Authorization': 'Bearer ' + token,
                                                              'Content-Type': 'application/octet-stream'})
    try:
        with urllib.request.urlopen(request, timeout=HELPER_TIMEOUT) as response:
            raw = response.read(64 * 1024)
    except urllib.error.HTTPError as exc:
        try:
            code = json.loads(exc.read(64 * 1024) or b'{}').get('error')
        except (ValueError, AttributeError):
            code = None
        raise RuntimeError('face_helper_rejected:' + str(code or 'http_' + str(exc.code))) from None
    except (urllib.error.URLError, OSError) as exc:
        raise RuntimeError('face_helper_unreachable:' + type(exc).__name__) from None
    try:
        reply = json.loads(raw or b'{}')
    except ValueError:
        reply = None
    return reply if isinstance(reply, dict) else {}


class FacePlugin:
    def __init__(self, config, worker):
        self.worker = worker
        self.lock = threading.Lock()
        self.registry_file = config.get('registry_file') or REGISTRY_FILE
        custom = config.get('custom', [])
        if not isinstance(custom, list) or any(not isinstance(name, str) or not NAME.fullmatch(name) for name in custom):
            raise ValueError('face_custom_names_invalid')
        if any(name in RESERVED or name in BUILTIN for name in custom) or len(set(custom)) != len(custom):
            raise ValueError('face_custom_names_invalid')
        self.configured = tuple(custom)

    def registered(self):
        try:
            with open(self.registry_file) as handle:
                names = json.load(handle)
        except (OSError, ValueError):
            return []
        return sorted(name for name in names if isinstance(name, str) and NAME.fullmatch(name)) if isinstance(names, list) else []

    def _write(self, names):
        """Replace the list in one step, so a reader never sees it half written."""
        os.makedirs(os.path.dirname(self.registry_file), exist_ok=True)
        temporary = self.registry_file + '.tmp'
        with open(temporary, 'w') as handle:
            json.dump(sorted(names), handle)
        os.replace(temporary, self.registry_file)

    @property
    def allowed(self):
        return BUILTIN + self.configured + tuple(name for name in self.registered() if name not in self.configured)

    def get_tool(self):
        expressions = list(self.allowed)
        deletable = [name for name in self.registered() if name not in self.configured]
        schema = action_schema({
            'start': ([], '检查表情屏服务是否可用；不改变表情。'),
            'info': ([], '读取表情屏报告的状态，以及允许显示的表情列表。'),
            'show': (['expression'], '从下拉列表中选择一个表情，在头部表情屏上显示，直到被替换。'),
            'upload': (['file', 'name'], '上传一个自定义表情动画，添加到表情屏并立即显示。文件必须是 H.264 编码的正方形 mp4，不超过 2 MB、10 秒。名称可以留空，留空时按文件名生成；名称只含小写字母、数字和下划线。'),
            'delete': (['target'], '从下拉列表中选择一个已上传的自定义表情并删除。内置表情不能删除。删除后刷新画布，下拉列表才会更新。'),
            'stop': ([], '关闭卡片；不改变表情。')},
            {'expression': {'type': 'string', 'enum': expressions,
                            'oneOf': [{'const': name, 'title': LABELS.get(name, name)} for name in expressions],
                            'description': '要显示的表情。'},
             'target': {'type': 'string', 'enum': deletable or ['none'],
                        'oneOf': [{'const': name, 'title': name} for name in deletable] or
                                 [{'const': 'none', 'title': '没有可删除的表情'}],
                        'description': '要删除的自定义表情。'},
             'file': {'type': 'string', 'format': 'file', 'accept': '.mp4', 'uploadTo': 'mcp',
                      'description': '要上传的动画文件，mp4 格式。'},
             'name': {'type': 'string', 'pattern': '^[a-z0-9_]{0,32}$',
                      'description': '上传后的表情名称，只含小写字母、数字和下划线，不能与已有表情重名。留空时按文件名生成。'}})
        schema.update({'x-resource': 'face', 'x-is-dangerous': False})
        return tool('face', 'actuator', 'Y1 头部表情屏：从下拉列表显示或删除表情，上传自定义表情动画。急停或故障期间不更换表情。', schema)

    def start(self):
        return self.dispatch('start', {})

    def stop(self):
        return {'state': 'idle'}

    def _safety_clear(self):
        # The vendor shows e-stop and fault screens itself; never cover them.
        # The arm sources of this robot never report, so the aggregate flags
        # stay None: read every source, and refuse when none of them can be
        # read.
        safety = self.worker.call('estop.latest')
        safety = safety if isinstance(safety, dict) else {}
        sources = safety.get('sources')
        sources = [source for source in sources.values() if isinstance(source, dict)] if isinstance(sources, dict) else []
        active = any(source.get('estop') is True or source.get('fault') is True for source in sources)
        if active or safety.get('estop') is True or safety.get('fault') is True:
            raise RuntimeError('face_safety_expression_active')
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
        if action in ('start', 'info'):
            try:
                expressing = self.worker.call('face.status').get('expressing')
            except Exception as exc:
                return {'state': 'error', 'error': str(exc)}
            if action == 'start':
                return {'state': 'ready', 'expressing': expressing}
            return {'state': 'idle', 'expressing': expressing, 'expressions': list(self.allowed),
                    'reserved': list(RESERVED)}
        try:
            if action == 'show':
                expression = args.get('expression')
                if not isinstance(expression, str) or expression not in self.allowed:
                    raise ValueError('expression_not_allowed')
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
                if name in RESERVED:
                    raise ValueError('face_name_invalid:' + NAME_RULE)
                if name in self.allowed:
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
                    if name in self.allowed:
                        raise ValueError('face_name_already_used')
                    reply = helper('PUT', name, data)
                    if reply.get('ok') is not True:
                        raise RuntimeError('face_helper_rejected:' + str(reply.get('error')))
                    try:
                        self._write(self.registered() + [name])
                    except OSError:
                        # Not listed, the file could never be removed through
                        # the card: take it back off the screen.
                        try:
                            removed = helper('DELETE', name).get('ok') is True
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
                    reply = helper('DELETE', expression)
                    if reply.get('ok') is not True:
                        raise RuntimeError('face_helper_rejected:' + str(reply.get('error')))
                    self._write([name for name in self.registered() if name != expression])
                # Leave no reference to a file that no longer exists.
                shown, reason = self._show('default')
                result = {'state': 'completed', 'deleted': expression}
                if reason:
                    result['warning'] = 'face_default_not_shown:' + reason
                return result
            return {'state': 'error', 'error': 'unknown_action'}
        except Exception as exc:
            return {'state': 'error', 'error': str(exc)}
