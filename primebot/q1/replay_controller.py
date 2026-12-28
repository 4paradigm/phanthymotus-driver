"""Shared Q1 local playback ownership and asynchronous completion."""
import threading
import time
from uuid import uuid4

from common.snapshot_archive import acp_notify
from upper_replay import REPLAY_BUDGET_S

REPLAY_TIMEOUT_S = REPLAY_BUDGET_S + 15
REPLAY_POLL_S = .1
LINK_LOST_POLLS = 50  # ~5 s of consecutive initializing/unavailable replies before failing early


class UpperReplayAction(str):
    response_mark = 'q1_upper_replay'


class _ReplayRun:
    def __init__(self, action_id, prefix):
        self.prefix = prefix
        self.cancelled = False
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
        self._active = self._starting = None
        self._stops = 0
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
            return bool(self._starting or self._stops or (self._active and self._active.pending))

    def owns(self, prefix):
        with self._lock:
            run = self._starting or self._active
            return run is not None and run.prefix == prefix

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

    def stop(self, *, prefix=None):
        # Reserve the channel until the last stop reply. A stop racing play
        # also needs a second stop after the child acknowledges the write.
        with self._lock:
            run = self._starting or self._active
            if prefix and (not run or run.prefix != prefix):
                return {"state": "idle", "body_control_reserved": False}
            if self._starting:
                self._starting.cancelled = True
            self._stops += 1
        try:
            result = self._request_stop()
            with self._lock:
                if run and self._starting is run:
                    return {"state": "stopping", "body_control_reserved": True,
                            "execution_confirmed": False}
                if run and self._active is run and result["state"] == "idle":
                    run.stop_reply = result
                    if run.timed_out:
                        self._active = None
            return result
        finally:
            with self._lock:
                self._stops -= 1

    @staticmethod
    def _pending():
        return {'state': 'busy', 'error': 'replay_action_pending', 'accepted': False,
                'execution_confirmed': False,
                'message': '上一段回放的状态尚待确认；请等待结束通知，或先停止回放。'}

    @staticmethod
    def _unknown(error):
        return {'state': 'unknown', 'error': error, 'execution_confirmed': False,
                'message': '无法确认回放是否结束；请在现场确认机身状态，不要假定已经停止或到位。'}

    def dispatch(self, action, args, *, prefix=None):
        if action == 'start':
            return self.start()
        if action == 'stop':
            return self.stop()
        if action not in ('capture', 'finish', 'play', 'info', 'list_clips', 'delete_clip'):
            return {'error': 'unknown_action'}
        if action == 'play':
            with self._op_lock:
                with self._lock:
                    if self._stops or (self._active and self._active.pending):
                        return self._pending()
                    run = _ReplayRun(f'q1_replay_{uuid4().hex}', prefix or self.notify_prefix)
                    self._starting = run
                try:
                    payload = {**args, "_action_id": run.action_id}
                    result = self.link.request("replay", (action, payload), 1)
                    if not isinstance(result, dict):
                        result = {"state": "unknown"}
                except Exception:
                    result = {"state": "unknown"}
                with self._lock:
                    if not run.cancelled and result.get("state") != "unknown":
                        self._starting = None
                        if result.get("error") or result.get("state") != "playing":
                            return result
                        self._active = run
                        return {**result, "action_id": UpperReplayAction(run.action_id)}
                stopped = self._request_stop()
                with self._lock:
                    self._starting = None
                    if stopped["state"] != "idle":
                        self._active = run
                        run.timed_out = True
                if run.cancelled and stopped["state"] == "idle":
                    return {"state": "cancelled", "accepted": False, "execution_confirmed": False}
                return {**self._unknown("play_unconfirmed"), "stop_state": stopped["state"]}
        if action in ('capture', 'finish', 'delete_clip'):
            with self._op_lock:
                with self._lock:
                    if self._stops or (self._active and self._active.pending):
                        return self._pending()
                return self.link.request('replay', (action, args), 1)
        if action in ('info', 'list_clips'):
            try:
                result = self.link.request('replay', (action, args), 1)
            except Exception:
                return {'state': 'busy', 'error': 'replay_status_busy', 'execution_confirmed': False,
                        'message': '回放状态查询暂忙，请稍后重试。'}
            if not isinstance(result, dict):
                return {'state': 'busy', 'error': 'replay_status_busy', 'execution_confirmed': False,
                        'message': '回放状态返回无效，请稍后重试。'}
            return result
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
        self._notify(str(run.action_id), status, result, run.prefix, retries=2, verify_ack=True)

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
