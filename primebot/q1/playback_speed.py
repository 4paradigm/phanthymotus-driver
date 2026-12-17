"""Q1 replay clock and controls, adapted from unitree/g1/playback_speed.py."""
import math
import threading
import time
from uuid import uuid4

from common.snapshot_archive import acp_notify

SPEED_PRESETS = {'0.5x': .5, '0.75x': .75, '1x': 1., '1.05x': 1.05,
                 '1.1x': 1.1, '1.25x': 1.25, '1.5x': 1.5, '2x': 2.}


def validate_speed_scale(value):
    if type(value) not in (int, float) or not ReplayTempo.MIN_SCALE <= value <= ReplayTempo.MAX_SCALE:
        raise ValueError('invalid_speed_scale')
    return value


class ReplayTempo:
    MIN_SCALE = .5
    MAX_SCALE = 2.
    RAMP_RATE = 2.0  # Change in speed multiplier per wall-clock second.

    def __init__(self, now_ns, max_scale, *, min_scale=MIN_SCALE, initial_scale=1.):
        self.min_scale = min_scale
        self.max_scale = min(self.MAX_SCALE, max_scale)
        # The vendor node serializes timer and card callbacks.
        self._anchor_ns = now_ns
        self._position_ns = 0
        self._scale = self._target_scale = max(self.min_scale, min(initial_scale, self.max_scale))

    def _sample(self, now_ns):
        seconds = (max(now_ns, self._anchor_ns) - self._anchor_ns) / 1e9
        delta = self._target_scale - self._scale
        ramp_seconds = min(seconds, abs(delta) / self.RAMP_RATE)
        rate = math.copysign(self.RAMP_RATE, delta)
        scale = self._scale + rate * ramp_seconds
        advance = (self._scale + scale) * .5 * ramp_seconds + self._target_scale * (seconds - ramp_seconds)
        return self._position_ns + advance * 1e9, scale

    def position(self, now_ns):
        return self._sample(now_ns)[0]

    def set_speed(self, requested, clock):
        now_ns = clock()
        self._position_ns, self._scale = self._sample(now_ns)
        self._anchor_ns = now_ns
        self._target_scale = max(self.min_scale, min(requested, self.max_scale))
        return self._status(self._scale)

    def status(self, now_ns):
        return self._status(self._sample(now_ns)[1])

    def _status(self, current):
        return {'speed_scale': self._target_scale, 'current_speed_scale': current,
                'min_speed_scale': self.min_scale, 'max_speed_scale': self.max_scale}


class PlaybackSpeedCard:
    PREFIX = 'motion_speed_control'

    def __init__(self, link):
        self.link = link

    def get_tool(self):
        return {'name': self.PREFIX, 'title': 'Motion Speed Control', 'type': 'actuator', 'multiInstance': False,
                'description': '实时调整 Q1 正在进行的双臂动作速度，在限速范围内支持 0.5 到 2 倍速。',
                'inputSchema': {'type': 'object', 'required': ['action'],
                    # This card changes the owning replay's clock. It does not
                    # acquire arm control; TrajectoryControl checks the active run.
                    'x-resource': 'q1_replay_tempo',
                    'properties': {'action': {'type': 'string', 'enum': ['preset', 'set_speed', 'info']},
                                   'preset': {'type': 'string', 'enum': list(SPEED_PRESETS), 'default': '1x'},
                                   'speed_scale': {'type': 'number', 'minimum': ReplayTempo.MIN_SCALE,
                                                   'maximum': ReplayTempo.MAX_SCALE}},
                    'x-action-params': {'preset': {'params': ['preset'], 'required': ['preset']},
                                        'set_speed': {'params': ['speed_scale'], 'required': ['speed_scale']},
                                        'info': {'params': []}}}}

    def start(self):
        return {'state': 'ready'}

    def stop(self):
        return {'state': 'idle'}

    def dispatch(self, action, args):
        if action == 'start':
            return self.start()
        if action == 'stop':
            return self.stop()
        if action not in ('info', 'preset', 'set_speed'):
            return {'error': 'unknown_action'}
        if action == 'preset':
            key = args.get('preset')
            if not isinstance(key, str) or key not in SPEED_PRESETS:
                return {'error': 'invalid_speed_preset'}
            return self.link.request('replay', ('set_speed', {'speed_scale': SPEED_PRESETS[key]}), 1)
        return self.link.request('replay', ('speed_info' if action == 'info' else action, args), 1)


REPLAY_TIMEOUT_S = 75
REPLAY_POLL_S = .1


class UpperReplayAction(str):
    response_mark = 'q1_upper_replay'


class _ReplayRun:
    def __init__(self, action_id):
        self.action_id = action_id
        self.reply_sent = False
        self.watching = False


class UpperReplayCard:
    PREFIX = 'upper_replay'
    _notify = staticmethod(acp_notify)

    def __init__(self, link):
        self.link = link
        self._lock = threading.Lock()
        self._active = None
        self._timeout = REPLAY_TIMEOUT_S
        self._poll = REPLAY_POLL_S

    def get_tool(self):
        actions = {'capture': [], 'finish': [], 'play': ['confirm', 'speed_scale'], 'info': [], 'stop': []}
        return {'name': self.PREFIX, 'title': 'Q1 上肢轨迹回放', 'type': 'actuator',
                'multiInstance': False, 'description': '采集当前双臂反馈，在自定义上肢模式回放最近一段。停止仅停止发送。',
                'inputSchema': {'type': 'object', 'required': ['action'], 'x-resource': ['arm_l', 'arm_r', 'waist'],
                    'x-is-dangerous': True,
                    'allOf': [{
                        'if': {'properties': {'action': {'const': 'play'}}, 'required': ['action']},
                        'then': {'required': ['confirm'], 'properties': {'confirm': {'const': True}}},
                    }],
                    'x-hooks': {'on_interrupt_motion': {'action': 'stop'}, 'on_interrupt_all': {'action': 'stop'}},
                    'x-completion': {'actions': ['play'], 'timeout': REPLAY_TIMEOUT_S},
                    'properties': {'action': {'type': 'string', 'enum': list(actions)},
                                   'confirm': {'type': 'boolean',
                                               'description': '每次回放前确认机身稳定、活动空间及急停准备，显式传入 true。'},
                                   'speed_scale': {'type': 'number', 'minimum': .5, 'maximum': 2, 'default': 1}},
                    'x-action-params': {
                        k: {'params': v, 'required': ['confirm'] if k == 'play' else []}
                        for k, v in actions.items()}}}

    def start(self):
        return {'state': 'ready'}

    def stop(self):
        return self.link.request('replay', ('stop', {}), 1)

    @staticmethod
    def _pending():
        return {'state': 'busy', 'error': 'replay_action_pending', 'accepted': False,
                'execution_confirmed': False,
                'message': '上一段回放的状态尚待确认；请等待结束通知，或先停止回放。'}

    @staticmethod
    def _unknown(error):
        return {'state': 'unknown', 'error': error, 'execution_confirmed': False,
                'message': '无法确认回放是否结束；请在现场确认机身状态，不要假定已经停止或到位。'}

    def dispatch(self, action, args):
        if action == 'start':
            return self.start()
        if action not in ('capture', 'finish', 'play', 'info', 'stop'):
            return {'error': 'unknown_action'}
        if action == 'play':
            with self._lock:
                if self._active is not None and self._active.reply_sent:
                    return self._pending()
                result = self.link.request('replay', (action, args), 1)
                if result.get('error') or result.get('state') != 'playing':
                    return result
                action_id = f'q1_replay_{uuid4().hex}'
                self._active = _ReplayRun(action_id)
                return {**result, 'action_id': UpperReplayAction(action_id)}
        if action in ('capture', 'finish'):
            with self._lock:
                if self._active is not None and self._active.reply_sent:
                    return self._pending()
                return self.link.request('replay', (action, args), 1)
        return self.link.request('replay', (action, args), 1)

    def response_sent(self, action_id):
        """Start reporting only once Core has received the original action ID."""
        if not isinstance(action_id, UpperReplayAction):
            return
        with self._lock:
            run = self._active
            if run is None or run.action_id != str(action_id) or run.reply_sent:
                return
            run.reply_sent = run.watching = True
        try:
            threading.Thread(target=self._watch_replay, args=(run,),
                             name='q1-upper-replay', daemon=True).start()
        except RuntimeError:
            self._watch_replay(run)

    def _complete_replay(self, run, status, result):
        with self._lock:
            if self._active is not run:
                return
            self._active = None
        self._notify(str(run.action_id), status, result, self.PREFIX, retries=2, verify_ack=True)

    def _watch_replay(self, run):
        # Replay commands finish in the vendor child, so poll its read-only
        # status. Never equate the last published command with physical rest.
        deadline = time.monotonic() + self._timeout
        while True:
            try:
                sample = self.link.request('replay', ('info', {}), 1)
            except Exception as exc:
                self._complete_replay(run, 'error', self._unknown(f'replay_status_unavailable: {exc}'))
                return
            state = sample.get('state') if isinstance(sample, dict) else None
            if state == 'commands_sent':
                self._complete_replay(run, 'completed', {
                    **sample, 'execution_confirmed': False,
                    'message': '回放指令序列已发送完毕；不确认机身已停止或到位。'})
                return
            if state in ('stopped', 'cancelled'):
                self._complete_replay(run, 'cancelled', {
                    **sample, 'state': 'stopped', 'execution_confirmed': False,
                    'message': '回放已停止发送指令；不确认机身已停止或到位。'})
                return
            if state == 'error':
                self._complete_replay(run, 'error', {
                    **sample, 'error': sample.get('error') or 'replay_failed',
                    'execution_confirmed': False,
                    'message': '回放异常终止；不确认机身已停止或到位。'})
                return
            if state in ('initializing', 'unknown'):
                self._complete_replay(run, 'error', self._unknown('replay_status_unknown'))
                return
            if state not in ('playing', 'busy'):
                reason = sample.get('error') if isinstance(sample, dict) else None
                self._complete_replay(run, 'error', self._unknown(reason or 'replay_status_unknown'))
                return
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                break
            time.sleep(min(self._poll, remaining))
        try:
            self.link.request('replay', ('stop', {}), 1)
        except Exception:
            pass
        self._complete_replay(run, 'error', self._unknown('completion_timeout'))
