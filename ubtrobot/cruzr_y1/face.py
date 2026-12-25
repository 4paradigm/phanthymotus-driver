"""Head expression screen of Cruzr Y1: list, show, upload and delete expressions.

Animations are played by the head screen from its own /oem/resource directory.
The screen hangs off the motion board's USB, so files reach it through a small
helper service on the motion board (face_helper/), not directly from here.
"""
import json
import os
import re
import tempfile
import threading
import time
import urllib.error
import urllib.request
from face_helper_setup import ensure_helper as setup_helper, HelperSetupError, key_source, store_key
from common import file_intake
from common.vendor_runtime import tool, action_schema

# Every animation the vendor ships on the screen, by its English name. All of
# them can be shown. None of them can be replaced or deleted: the helper on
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
# What the backend says of a safety source for which this robot has nothing
# to read, now or ever: the arms. Every other safety source that cannot be
# read leaves it unknown whether the robot is in e-stop or fault.
NEVER_REPORTS = 'no_verified_arm_safety_source'
NAME = re.compile(r'[a-z0-9_]{1,32}')
NAME_RULE = '名称只能由小写字母、数字和下划线组成，长度 1 到 32，且不能与已有表情重名'
MAX_BYTES = 2 * 1024 * 1024
# The directory the upload endpoint writes into, taken from the module that owns it.
UPLOAD_DIR = file_intake.DEFAULT_BASE_DIR
# The expressions uploaded through this card, as this host knows them. The
# helper on the motion board keeps its own record of what it installed: that
# one decides what may be deleted there, this one what the card lists.
REGISTRY_FILE = os.environ.get('CRUZR_Y1_FACE_REGISTRY', '/opt/phanthy-motus/data/cruzr_y1/face-custom.json')
TOKEN_FILE = os.environ.get('CRUZR_Y1_FACE_HELPER_TOKEN_FILE',
                            '/opt/phanthy-motus/data/cruzr_y1/face-helper.token')
HELPER_URL = os.environ.get('CRUZR_Y1_FACE_HELPER_URL', 'http://192.168.1.112:18760')
# Below the 60 s an actuator tool call may take, so a slow transfer is reported
# as a failure instead of completing after Agent Core has given up on the call.
HELPER_TIMEOUT = 30
# The helper's program, as it ships with the driver, to be put on the motion board.
HELPER_PROGRAM = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'face_helper', 'face_file_helper.py')
# The helper as set up from the driver: the token brought back from the motion
# board and kept from then on, and what became of the last set-up, for info to
# tell. A token file on this host is used instead, and then none of this is
# touched.
# One set-up at a time: _setting_up is held by the thread that sets the helper
# up, for as long as that takes, logins on the motion board included, and by
# nothing else. The token and what became of the last set-up are kept under
# _state_lock, which is never held for longer than it takes to note something.
_setting_up = threading.Lock()
_state_lock = threading.Lock()
_token_from_driver = None
_helper_state = 'not_set_up'
# How many times the helper was forgotten. A set-up keeps the token it brings
# back only when the helper was not forgotten while it was going on, as it is
# when another key is saved: that token was had with the key there was before.
_forgotten = 0
# After a set-up failed, the next one is started no sooner than this, so that
# calls made again and again do not set the driver logging in on the board
# again and again.
RETRY_AFTER_S = 10.0
_failed_at = None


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


def driver_token():
    """The token brought back from the motion board, or None when the helper was not set up from the driver.

    It is read without waiting for a set-up that is still going on: start and
    info report the helper as they find it, whatever the motion board is doing.
    """
    return _token_from_driver


def from_driver_token():
    """The helper's token, setting the helper up from the driver once; it is kept from then on.

    Only the thread of a background set-up comes here: setting the helper up
    means logins on the motion board, which can take longer than a call may last.
    """
    with _setting_up:
        global _token_from_driver
        while True:
            with _state_lock:
                token, forgotten = _token_from_driver, _forgotten
            if token is not None:
                return token
            token = setup_helper(HELPER_PROGRAM)
            with _state_lock:
                if forgotten == _forgotten:
                    _token_from_driver = token
                    return token
            # The helper was forgotten while it was being set up, as when
            # another key was saved: what came back is not kept, and the helper
            # is set up again with the key there is now.


def helper_stand():
    """How the helper stands, as far as this driver knows: 'ready', 'setting_up',
    'not_set_up' before any try, or 'not_set_up:' with the reason after one that failed."""
    if os.path.isfile(TOKEN_FILE) or driver_token() is not None:
        return 'ready'
    with _state_lock:
        return _helper_state


def _set_up_helper():
    """Set the helper up from the driver, and keep what became of it for info to tell.

    Whatever goes wrong, the card is left knowing that the helper is not set
    up, so that the next start of the card tries again.
    """
    global _helper_state, _failed_at
    try:
        from_driver_token()
    except HelperSetupError as exc:
        with _state_lock:
            _helper_state = 'not_set_up:' + exc.reason
            _failed_at = time.monotonic()
    except Exception as exc:
        # A failure the driver has no reason of its own for: name what raised.
        with _state_lock:
            _helper_state = 'not_set_up:setup_failed:' + type(exc).__name__
            _failed_at = time.monotonic()
    else:
        with _state_lock:
            _helper_state = 'ready'
            _failed_at = None


def see_to_helper(again, at_once=False):
    """Set the helper up from the driver in the background, unless that is being done already.

    A set-up that failed is tried again only when again is True: when the card
    starts or a call needs the helper, never because info was asked, so that
    info keeps telling why it failed. And it is not tried again at once: for
    RETRY_AFTER_S after a failure no new set-up is started, unless at_once is
    True, as it is when another key was saved. Returns True when a set-up is
    going on.
    """
    global _helper_state
    if os.path.isfile(TOKEN_FILE) or driver_token() is not None:
        return False
    with _state_lock:
        if _helper_state == 'setting_up':
            return True
        if not again and _helper_state.startswith('not_set_up:'):
            return False
        if not at_once and _failed_at is not None and time.monotonic() - _failed_at < RETRY_AFTER_S:
            # The last set-up failed a moment ago: another now would only repeat it.
            return False
        _helper_state = 'setting_up'
    try:
        threading.Thread(target=_set_up_helper, daemon=True).start()
    except RuntimeError:
        # No thread could be started; the next start or info tries again.
        with _state_lock:
            _helper_state = 'not_set_up'
        raise
    return True


def not_set_up():
    """The error a call is refused with when the helper is not set up.

    Setting the helper up means logins on the motion board, which can take
    longer than a call may last: it is left to the background, and the call is
    refused, to be made again. What is told is how the helper stood before a
    set-up was asked for: that one was going on already, or why the last one
    failed. A set-up that is started here may be done by the time this is read.
    """
    stand = helper_stand()
    # 'ready' here only when a set-up ended between the helper being looked
    # for and this: the helper stands ready, and there is no reason to tell.
    reason = stand.partition(':')[2] if stand.startswith('not_set_up:') else 'setting_up'
    see_to_helper(again=True)
    return RuntimeError('face_helper_not_set_up:' + reason)


def helper_token():
    """The helper's token, for an upload or a delete.

    A token file on this host is used as it is. Without one, the token the
    driver brought back from the motion board is used. When the helper was not
    set up yet, nothing waits for that here: a set-up is started in the
    background, and the call is refused to be made again.
    """
    if os.path.isfile(TOKEN_FILE):
        try:
            with open(TOKEN_FILE) as handle:
                token = handle.read().strip()
        except OSError:
            raise RuntimeError('face_helper_token_unreadable') from None
        if not re.fullmatch(r'[0-9a-f]{64}', token):
            raise RuntimeError('face_helper_token_invalid')
        return token
    token = driver_token()
    if token is not None:
        return token
    raise not_set_up() from None


def helper_gone():
    """Forget the helper as it was set up from the driver: it is gone from the
    motion board, or is to be set up again with another key. True when its token was kept.

    What was told of it is forgotten with it: the helper is not set up now,
    whatever became of the set-up before. This never waits for a set-up that
    is going on, which means logins on the motion board: that one finds the
    helper forgotten, and does its work again.
    """
    global _token_from_driver, _helper_state, _forgotten
    with _state_lock:
        known = _token_from_driver is not None
        _token_from_driver = None
        _forgotten += 1
        _helper_state = 'not_set_up'
    return known


def helper(method, name, body=None):
    token = helper_token()
    request = urllib.request.Request(HELPER_URL + '/face/files' + ('/' + name if name else ''), data=body,
                                     method=method, headers={'Authorization': 'Bearer ' + token,
                                                             'Content-Type': 'application/octet-stream'})
    try:
        with urllib.request.urlopen(request, timeout=HELPER_TIMEOUT) as response:
            raw = response.read(64 * 1024)
    except urllib.error.HTTPError as exc:
        if exc.code == 401 and helper_gone():
            # The helper is there, but it no longer goes by the token the driver
            # brought back: its token was made anew, or it is another helper now.
            # It refused before doing anything, so the token is dropped, the
            # set-up is started again in the background, which brings back the
            # token it goes by, and this call is refused, to be made again.
            raise not_set_up() from None
        try:
            code = json.loads(exc.read(64 * 1024) or b'{}').get('error')
        except (ValueError, AttributeError):
            code = None
        raise RuntimeError('face_helper_rejected:' + str(code or 'http_' + str(exc.code))) from None
    except urllib.error.URLError as exc:
        if isinstance(exc.reason, ConnectionRefusedError) and helper_gone():
            # Nothing listens on the helper's port: with a reboot of the
            # motion board the helper is gone, and with it the use of its
            # token. Nothing was sent, so nothing can be repeated: the set-up
            # is started again in the background, and this call is refused,
            # to be made again.
            raise not_set_up() from None
        raise RuntimeError('face_helper_unreachable:' + type(exc).__name__) from None
    except OSError as exc:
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
        if any(name in BUILTIN for name in custom) or len(set(custom)) != len(custom):
            raise ValueError('face_custom_names_invalid')
        self.configured = tuple(custom)

    def _take_settings(self, args):
        """Take what was saved in the card's settings. It is sent when it is saved, and again at every start."""
        given = args.get('board_key')
        if not isinstance(given, str) or not given.strip():
            return {'state': 'idle', 'helper': helper_stand()}
        try:
            changed = store_key(given)
        except HelperSetupError as exc:
            # The reason is a code; nothing of the key is repeated.
            return {'state': 'error', 'error': 'face_board_key_rejected:' + exc.reason}
        if changed:
            # What was set up with the key there was before, if anything, is not kept.
            helper_gone()
        # Whether the board accepts the key is found out now, in the background.
        see_to_helper(again=True, at_once=True)
        return {'state': 'completed', 'helper': helper_stand()}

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
            'info': ([], '读取表情屏报告的状态、传送服务是否就绪（helper 字段：ready 表示可以上传和删除），以及可以显示的表情名称。'),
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
                          'description': '登录运控板的私钥。打开私钥文件，复制全部内容粘贴到这里，保存后卡片用它登录运控板、安装传送服务。'}}}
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
                see_to_helper(action == 'start')
                status = self.worker.call('face.status')
                if not isinstance(status, dict):
                    raise RuntimeError('face_status_invalid')
                expressing = status.get('expressing')
            except Exception as exc:
                return {'state': 'error', 'error': str(exc)}
            if action == 'start':
                return {'state': 'ready', 'expressing': expressing, 'helper': helper_stand()}
            return {'state': 'idle', 'expressing': expressing, 'helper': helper_stand(),
                    'helper_key': key_source(), 'expressions': self.catalog()}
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
                    gone_earlier = False
                    try:
                        reply = helper('DELETE', expression)
                    except RuntimeError as exc:
                        # The helper no longer knows the name. When the file is
                        # not on the screen either, it was removed before, for
                        # example by a delete whose list update then failed:
                        # forget it instead of refusing forever.
                        if str(exc) != 'face_helper_rejected:not_installed_by_helper':
                            raise
                        # Only a listing that actually came back can say the
                        # file is absent; anything else keeps the entry.
                        listing = helper('GET', '')
                        if listing.get('ok') is not True or not isinstance(listing.get('files'), list):
                            raise RuntimeError('face_screen_listing_unavailable') from None
                        if expression in listing['files']:
                            raise RuntimeError('face_file_on_screen_but_not_tracked_by_helper') from None
                        gone_earlier = True
                    else:
                        if reply.get('ok') is not True:
                            raise RuntimeError('face_helper_rejected:' + str(reply.get('error')))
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
