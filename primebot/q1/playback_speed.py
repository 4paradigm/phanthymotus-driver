"""Q1 replay controls using the tempo clock shared with G1."""
import threading
import time
from uuid import uuid4

from common.snapshot_archive import acp_notify
from replay_tempo import REPLAY_BUDGET_S, ReplayTempo, SPEED_PRESETS, validate_speed_scale


class PlaybackSpeedCard:
    PREFIX = 'motion_speed_control'

    def __init__(self, link):
        self.link = link

    def get_tool(self):
        return {'name': self.PREFIX, 'title': 'Motion Speed Control', 'type': 'actuator', 'multiInstance': False,
                'description': '实时调整 Q1 示教卡新录制上肢回放的速度（不影响原动作库回放），在限速范围内支持 0.5 到 2 倍速。',
                'inputSchema': {'type': 'object', 'required': ['action'],
                    # The vendor child checks for an active replay before retiming.
                    'x-resource': 'q1_replay_tempo',
                    'properties': {'action': {'type': 'string', 'enum': ['preset', 'set_speed', 'info', 'status']},
                                   'preset': {'type': 'string', 'enum': list(SPEED_PRESETS), 'default': '1x'},
                                   'speed_scale': {'type': 'number', 'minimum': ReplayTempo.MIN_SCALE,
                                                   'maximum': ReplayTempo.MAX_SCALE}},
                    'x-action-params': {'preset': {'params': ['preset'], 'required': ['preset']},
                                        'set_speed': {'params': ['speed_scale'], 'required': ['speed_scale']},
                                        'info': {'params': []},
                                        'status': {'params': []}}}}

    def start(self):
        return {'state': 'ready'}

    def stop(self):
        return {'state': 'idle'}

    def dispatch(self, action, args):
        if action == 'start':
            return self.start()
        if action == 'stop':
            return self.stop()
        if action not in ('info', 'status', 'preset', 'set_speed'):
            return {'error': f'unknown action: {action}'}
        try:
            if action == 'preset':
                key = args.get('preset')
                if not isinstance(key, str) or key not in SPEED_PRESETS:
                    raise ValueError('invalid_speed_preset')
                payload = ('set_speed', {'speed_scale': SPEED_PRESETS[key]})
            else:
                payload = ('speed_info' if action in ('info', 'status') else action, args)
            result = self.link.request('replay', payload, 1)
            state = result.get('state')
            if state in ('busy', 'unknown', 'initializing', 'cancelled'):
                code = f'replay_{state}'
                return {**result, 'state': 'error', 'code': code, 'error': code,
                        'request_state': state, 'execution_confirmed': False}
            if result.get('error'):
                return {**result, 'state': 'error', 'code': result['error'], 'active': state == 'playing'}
            return {**result, 'state': 'ready' if action in ('info', 'status') else state,
                    'active': state == 'playing', 'replay_state': state}
        except ValueError as exc:
            # Match G1's machine-readable error contract for this card. Errors
            # raised in the replay child arrive as a normal reply rather than
            # an exception, so normalize both paths here.
            reason = str(exc)
            return {'state': 'error', 'code': reason, 'error': reason}


REPLAY_TIMEOUT_S = REPLAY_BUDGET_S + 15
REPLAY_POLL_S = .1
LINK_LOST_POLLS = 50  # ~5 s of consecutive initializing/unavailable replies before failing early


class UpperReplayAction(str):
    response_mark = 'q1_upper_replay'


class _ReplayRun:
    def __init__(self, action_id):
        self.action_id = action_id
        self.reply_sent = False
        self.stop_reply = None
        self.timed_out = False

    @property
    def pending(self):
        return self.reply_sent or self.timed_out


class ReplayController:
    """Internal replay controller embedded in ActionRecordingCard (no standalone card)."""
    _notify = staticmethod(acp_notify)

    def __init__(self, link, *, notify_prefix='action_recording', notify=None):
        self.link = link
        self.notify_prefix = notify_prefix
        if notify is not None:
            self._notify = notify
        self._lock = threading.Lock()
        self._op_lock = threading.Lock()
        self._active = None
        # Leave room for the final stop RPC and ACP before Core's deadline.
        # Allow two seconds beyond the preflight budget for polling and final ticks.
        # Budget 1 s each for the last poll and stop, 3 x 3 s for ACP,
        # and 0.5 + 1 s retry backoff, rounded up to whole seconds.
        self._timeout = REPLAY_TIMEOUT_S - 13
        self._poll = REPLAY_POLL_S
        self._link_lost_polls = LINK_LOST_POLLS

    def set_notifier(self, notify):
        self._notify = notify

    def is_pending(self):
        with self._lock:
            return self._active is not None and self._active.pending

    def is_unconfirmed(self):
        with self._lock:
            return self._active is not None and self._active.timed_out

    def start(self):
        return {'state': 'ready'}

    def _request_stop(self):
        try:
            result = self.link.request('replay', ('stop', {}), 1)
        except (OSError, EOFError, RuntimeError):
            return self._unknown('stop_unconfirmed')
        if not isinstance(result, dict):
            return self._unknown('stop_unconfirmed')
        state = result.get('state')
        if state not in ('stopped', 'idle', 'ready', 'commands_sent') and not (
                state == 'error' and 'frames' in result):
            return {**result, **self._unknown(result.get('error') or 'stop_unconfirmed')}
        return {**result, 'state': 'idle', 'replay_state': state, 'execution_confirmed': False}

    def stop(self):
        # Never wait for the command lock before sending a stop.
        run = self._active
        result = self._request_stop()
        if run is not None and result['state'] == 'idle':
            with self._lock:
                if self._active is run:
                    run.stop_reply = result
                    if run.timed_out:
                        self._active = None
        return result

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
        if action == 'stop':
            return self.stop()
        if action not in ('capture', 'finish', 'play', 'info', 'list_clips', 'delete_clip'):
            return {'error': 'unknown_action'}
        if action == 'play':
            with self._op_lock:
                with self._lock:
                    if self._active is not None and self._active.pending:
                        return self._pending()
                    action_id = f'q1_replay_{uuid4().hex}'
                result = self.link.request('replay', (action, {**args, '_action_id': action_id}), 1)
                if result.get('state') == 'unknown':
                    # The child may have started despite a lost play reply.
                    # Never replay a write to discover its outcome.
                    stopped = self._request_stop()
                    if stopped['state'] != 'idle':
                        with self._lock:
                            self._active = _ReplayRun(action_id)
                            self._active.timed_out = True
                    return {**self._unknown('play_unconfirmed'), 'stop_state': stopped['state']}
                if result.get('error') or result.get('state') != 'playing':
                    return result
                with self._lock:
                    self._active = _ReplayRun(action_id)
                return {**result, 'action_id': UpperReplayAction(action_id)}
        if action in ('capture', 'finish', 'delete_clip'):
            with self._op_lock:
                with self._lock:
                    if self._active is not None and self._active.pending:
                        return self._pending()
                return self.link.request('replay', (action, args), 1)
        return self.link.request('replay', (action, args), 1)

    def response_sent(self, action_id):
        """Start reporting only once Core has received the original action ID."""
        if not isinstance(action_id, UpperReplayAction):
            return
        with self._lock:
            run = self._active
            if run is None or run.action_id != str(action_id) or run.pending:
                return
            run.reply_sent = True
        try:
            threading.Thread(target=self._watch_replay, args=(run,),
                             name='q1-upper-replay', daemon=True).start()
        except RuntimeError:
            self._watch_replay(run)

    def _complete_replay(self, run, status, result, *, timed_out=False):
        with self._lock:
            if self._active is not run:
                return
            run.timed_out = timed_out
            if not timed_out or run.stop_reply is not None:
                self._active = None
        self._notify(str(run.action_id), status, result, self.notify_prefix, retries=2, verify_ack=True)

    def _watch_replay(self, run):
        # Replay commands finish in the vendor child, so poll its read-only
        # status. Never equate the last published command with physical rest.
        deadline = time.monotonic() + self._timeout
        link_lost = 0
        while time.monotonic() < deadline:
            try:
                sample = self.link.request('replay', ('info', {}), 1)
            except Exception:
                sample = None
            with self._lock:
                stop_reply = run.stop_reply
            if stop_reply is not None:
                sample = {**stop_reply, 'state': stop_reply['replay_state']}
            state = sample.get('state') if isinstance(sample, dict) else None
            if state == 'commands_sent':
                self._complete_replay(run, 'completed', {
                    **sample, 'execution_confirmed': False,
                    'message': '回放指令序列已发送完毕；不确认机身已停止或到位。'})
                return
            if state == 'stopped':
                self._complete_replay(run, 'cancelled', {
                    **sample, 'execution_confirmed': False,
                    'message': '回放已停止发送指令；不确认机身已停止或到位。'})
                return
            if state == 'error':
                message = '回放异常终止；不确认机身已停止或到位。'
                if sample.get('error') == 'tracking_hold_timeout':
                    message = (f"回放未完成。等待关节跟上超时，当前最大偏差关节为 {sample.get('tracking_joint')}。"
                               "已停止发送指令，请现场确认机身状态。")
                elif sample.get('error') == 'tracking_error' and sample.get('tracking_joint'):
                    limit = sample.get('tracking_limit_rad', 0.25)
                    message = (f"回放未完成。{sample['tracking_joint']} 跟踪误差超过 {limit:.2f} rad，"
                               "已停止发送指令，请现场确认机身状态。")
                self._complete_replay(run, 'error', {
                    **sample, 'error': sample.get('error') or 'replay_failed',
                    'execution_confirmed': False,
                    'message': message})
                return
            # A timeout, invalid response or cancelled *query* says nothing
            # about the publisher. Only retry reads, never the motion itself.
            if isinstance(sample, dict) and (state == 'initializing' or sample.get('error') == 'replay_unavailable'):
                link_lost += 1
                if link_lost >= self._link_lost_polls:
                    self.stop()
                    self._complete_replay(run, 'error', self._unknown('replay_link_lost'), timed_out=True)
                    return
            else:
                link_lost = 0
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                break
            time.sleep(min(self._poll, remaining))
        self.stop()
        # If the stop RPC was also lost, keep new runs blocked until an
        # explicit stop gets a reply. Report the timeout exactly once.
        self._complete_replay(run, 'error', self._unknown('completion_timeout'), timed_out=True)
