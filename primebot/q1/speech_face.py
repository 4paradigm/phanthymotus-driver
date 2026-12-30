"""Port the six A3 FaceArbiter conversation hooks (PR #716) to Q1.

Manual playback deliberately differs from agibot/A3/face_play.py. A3 adds
transition lead_s and can schedule handback for a clip of known duration.
Q1 PlayEmotion reports neither a transition nor actual playback completion.
The 10 s per repeat (120 s cap) only suppresses ordinary hooks. Expiry
does not schedule an idle request that could interrupt a long video.
An infinite manual loop keeps protection until replaced or reset.
"""
import threading
import time
from collections import deque
from types import SimpleNamespace


def _start_timer(delay, callback):
    timer = threading.Timer(delay, callback)
    timer.daemon = True
    timer.start()
    return timer


class SpeakingArbiter:
    """Arbitrate manual playback and conversation effects on the shared Q1 screen.

    Advance speech_seq before throttling or yielding to a manual display.
    After the end grace period, only the current utterance may release its
    own speaking face. Q1 also correlates native TTS events by trace.
    """

    HOOKS = ("on_kws_wakeup", "on_hearing", "on_thinking", "on_speaking", "on_error", "on_idle")
    BUSY = ("on_thinking", "on_speaking", "on_error")
    ERROR_HOLD_SEC = 3.0
    HANDBACK_EARLY_SEC = 0.3
    SPEECH_END_GRACE_SEC = 0.3
    THROTTLE_SEC = 0.5
    MANUAL_HOLD_SEC = 10.0
    # Without firmware playback completion, finite manual holds have a policy cap.
    MAX_MANUAL_HOLD_SEC = 120.0
    RECENT_TERMINALS = 64
    HOOK_REPLY_TIMEOUT_SEC = 1.0

    def __init__(self, lock, closed, send, effects, idle_request, durations=None, *,
                 clock=time.monotonic, schedule=_start_timer, active_since=None):
        self.lock = lock
        self.closed = closed
        self.send = send
        self.effects = effects
        self.durations = durations or {}
        # Hearing needs to know when the robot is speaking even if no
        # speaking face is configured. Error speech may start with error=True.
        watched = set(effects) | {"on_idle"}
        if "on_hearing" in effects or "on_error" in effects:
            watched.add("on_speaking")
        self.hooks = tuple(hook for hook in self.HOOKS if hook in watched)
        self.idle_request = idle_request
        self.clock = clock
        self.schedule = schedule
        self._deferred = deque()
        self._deferred_lock = threading.Lock()
        self._deferred_thread = None
        self.preparing = False
        self._available = threading.Condition(lock)
        self._stop_result = None
        self._active_since = active_since if active_since is not None else SimpleNamespace(value=0.0)
        self.speech_seq = 0
        self.pending_release = None
        self.speaking = False
        self.native_trace = None
        self.terminal_traces = deque(maxlen=self.RECENT_TERMINALS)
        self.showing = None
        self.manual_until = 0.0
        self._last = {}
        self._display_seq = 0
        self._single = None
        self._expiry = None
        self._error_hold = False

    def start_canvas(self):
        # All cards are loaded at bundle boot. Only a canvas start opts this
        # card in. Use the same lock as stop and event admission.
        with self._deferred_lock:
            if self.closed.is_set():
                return {"state": "error", "request_sent": False, "accepted": False,
                        "playback_completed": None, "message": "屏幕驱动已关闭"}
            if self._stop_result is not None and self._stop_result["speech_stop_pending"]:
                return dict(self._stop_result)
            self._stop_result = None
            if not self._active_since.value:
                self._active_since.value = time.monotonic()
        return {"state": "ready", "request_sent": False}

    def on_hook(self, hook, args, *, received_at=None):
        if hook not in self.HOOKS:
            raise ValueError(f"未知屏幕状态钩子: {hook}")
        trace = args.get("q1_native_trace")
        if trace is not None and (not isinstance(trace, str) or not 1 <= len(trace) <= 128):
            raise ValueError("q1_native_trace 须为 1 至 128 字符的字符串")
        after_speech = args.get("after_speech") is True
        error = args.get("error") is True
        stamp = time.monotonic() if received_at is None else received_at
        # Speech and idle carry trace/sequence transitions even when the face is unchanged.
        visual = None if hook in ("on_speaking", "on_idle") else hook
        return self._run_or_defer(lambda: self._apply_hook(hook, trace, after_speech, error),
                                  event_stamp=stamp, visual=visual)

    def _run_or_defer(self, callback, *, canvas_stop=False, event_stamp=None, visual=None):
        """Run on the free screen lock, or preserve hook order outside Core's HTTP thread."""
        with self._deferred_lock:
            # A queued DDS event from the previous canvas cannot start a new loop.
            if event_stamp is not None and (not self._active_since.value or event_stamp < self._active_since.value):
                return {"state": "skipped", "request_sent": False}
            if self.closed.is_set():
                if canvas_stop:
                    return {"state": "error", "speech_stop_pending": False, "request_sent": False}
                return {"state": "skipped", "request_sent": False}
            if self._stop_result is not None and self._stop_result["speech_stop_pending"]:
                return dict(self._stop_result) if canvas_stop else {"state": "skipped", "request_sent": False}
            if canvas_stop:
                self._active_since.value = 0.0
                self._stop_result = {"state": "stopping", "speech_stop_pending": True,
                                     "request_sent": False, "accepted": None, "playback_completed": None}
                # Stop supersedes queued speech effects. It releases the active
                # automatic loop itself once the shared lock becomes available.
                self._deferred.clear()
            if (self.preparing or self._deferred_thread is not None or self._deferred
                    or not self.lock.acquire(blocking=False)):
                # Coalesce only adjacent identical visuals, never across a timer or a state change.
                if visual is None or not self._deferred or self._deferred[-1][0] != visual:
                    self._deferred.append((visual, callback))
                if self._deferred_thread is None:
                    thread = threading.Thread(target=self._drain_deferred, name="q1-screen-hooks", daemon=True)
                    try:
                        thread.start()
                    except RuntimeError as exc:
                        print(f"[screen_media] hook worker failed to start: {type(exc).__name__}", flush=True)
                        if canvas_stop:
                            self._deferred.pop()
                            self._stop_result = {"state": "error", "speech_stop_pending": False,
                                                 "request_sent": False, "accepted": False}
                            return dict(self._stop_result)
                        return {"state": "error", "request_sent": False}
                    self._deferred_thread = thread
                if canvas_stop:
                    return dict(self._stop_result)
                return {"state": "scheduled", "request_sent": False}
        try:
            return callback()
        finally:
            self.lock.release()

    def prepare_media(self, prepare):
        # Reserve the screen for this submission, but let shutdown release the
        # current effect while encoding or SFTP is still in progress.
        with self._deferred_lock:
            self.preparing = True
        self.lock.release()
        try:
            return prepare()
        finally:
            self.lock.acquire()
            with self._deferred_lock:
                self.preparing = False
            self._available.notify_all()

    def _drain_deferred(self):
        while True:
            with self._available:
                self._available.wait_for(lambda: not self.preparing or self.closed.is_set())
                with self._deferred_lock:
                    if self.closed.is_set() or not self._deferred:
                        self._deferred.clear()
                        self._deferred_thread = None
                        return
                    _, callback = self._deferred.popleft()
                try:
                    callback()
                except Exception as exc:
                    print(f"[screen_media] deferred hook failed: {type(exc).__name__}", flush=True)

    def _apply_hook(self, hook, trace, after_speech, error):
        """Caller owns the screen lock, including for timer callbacks."""
        if self.closed.is_set() or hook not in self.hooks:
            return {"state": "skipped", "request_sent": False}
        if hook == "on_idle":
            return self._idle(trace, after_speech)
        if hook == "on_speaking":
            if trace in self.terminal_traces or (self.native_trace is not None and (
                    trace == self.native_trace or (trace is None and self.pending_release != self.speech_seq))):
                return {"state": "skipped", "request_sent": False}
            self.speech_seq += 1
            self.speaking = True
            self.native_trace = trace
            if error and "on_error" in self.effects:
                hook = "on_error"
        return self._show(hook)

    def _idle(self, trace, after_speech):
        # Only a correlated native terminal ends Q1 TTS. Perception TTS also
        # sends a bare on_idle. Core can send one concurrently with on_error.
        if trace is not None:
            if after_speech and trace not in self.terminal_traces:
                self.terminal_traces.append(trace)
            if trace != self.native_trace or not after_speech:
                return {"state": "skipped", "request_sent": False}
        elif self.native_trace is not None:
            return {"state": "skipped", "request_sent": False}
        if self.speaking or self.showing == "on_speaking":
            seq = self.speech_seq
            if self.pending_release == seq:
                return {"state": "skipped", "request_sent": False}
            self.pending_release = seq
            self.schedule(self.SPEECH_END_GRACE_SEC, lambda: self.release_after_speech(seq))
            return {"state": "scheduled", "request_sent": False}
        if after_speech or self._error_hold:
            return {"state": "skipped", "request_sent": False}
        return self._release(reply_timeout=self.HOOK_REPLY_TIMEOUT_SEC)

    def _cancel_expiry(self):
        self._display_seq += 1
        if self._expiry is not None:
            self._expiry.cancel()
            self._expiry = None
        self._single = None
        self._error_hold = False

    def _shown(self, owner):
        self._cancel_expiry()
        self.showing = owner
        self.manual_until = 0.0

    def _show(self, hook, *, resume=False):
        now = self.clock()
        last = self._last.get(hook)
        if hook not in self.effects or (not resume and (
                (hook == "on_hearing" and (self.speaking or self.showing in self.BUSY))
                or (hook == "on_speaking" and (self.showing == hook or self._error_hold))
                or (hook != "on_error" and now < self.manual_until)
                or (last is not None and now - last < self.THROTTLE_SEC))):
            return {"state": "skipped", "request_sent": False}
        request = self.effects[hook]
        if self._single and request == self._single[0] and now < self._single[1]:
            return {"state": "skipped", "request_sent": False}
        result = self.send(*request, hook=hook, reply_timeout=self.HOOK_REPLY_TIMEOUT_SEC)
        if result.get("accepted") is True or result.get("state") == "unknown":
            self._last[hook] = now
            self._shown(hook)
            # Q1 provides no clip length. Only estimate a finite handback
            # with configured metadata, never by guessing playback success.
            if hook == "on_error":
                self._error_hold = True
                self._expire_after(self.ERROR_HOLD_SEC)
            elif hook in self.durations:
                total = self.durations[hook]
                self._single = (request, now + total)
                self._expire_after(max(total - self.HANDBACK_EARLY_SEC, total / 2))
        return result

    def _expire_after(self, seconds):
        seq = self._display_seq
        self._expiry = self.schedule(seconds, lambda: self._run_or_defer(lambda: self._expire(seq)))

    def _expire(self, seq):
        if self.closed.is_set() or seq != self._display_seq or not self._active_since.value:
            return
        # The protection expires even if the recovery request is rejected.
        self._error_hold = False
        self._expiry = None
        if (self.showing == "on_error" and self.speaking and self.pending_release != self.speech_seq
                and "on_speaking" in self.effects):
            self._show("on_speaking", resume=True)
            if self.showing != "on_error":
                return
        self._release(reply_timeout=self.HOOK_REPLY_TIMEOUT_SEC)

    def release_after_speech(self, seq):
        # A newer speaking hook may be queued while the screen is busy. The
        # timer must observe that hook before trying to release the old face.
        return self._run_or_defer(lambda: self._release_sequence(seq))

    def _release_sequence(self, seq):
        if self.closed.is_set() or seq != self.speech_seq:
            return
        self.pending_release = None
        self.speaking = False
        self.native_trace = None
        # Speech can be tracked even if its visual was skipped or rejected.
        # Only the speaking visual belongs to this terminal event.
        if self.showing == "on_speaking":
            self._release(reply_timeout=self.HOOK_REPLY_TIMEOUT_SEC)

    def _release(self, *, reply_timeout=None, clear_unknown=True):
        if self.showing not in self.effects:
            return {"state": "skipped", "request_sent": False}
        if reply_timeout is None:
            result = self.send(*self.idle_request, hook="on_idle")
        else:
            result = self.send(*self.idle_request, hook="on_idle", reply_timeout=reply_timeout)
        if result.get("accepted") is True or (clear_unknown and result.get("state") == "unknown"):
            self._shown(None)
        return result

    def stop_canvas(self, *, reply_timeout, close=False):
        if not close:
            return self._run_or_defer(lambda: self._finish_canvas_stop(reply_timeout), canvas_stop=True)
        # The player has closed admission. Never wait for the screen lock
        # while holding the queue lock, or the deferred worker could deadlock.
        with self._deferred_lock:
            self._active_since.value = 0.0
            self._deferred.clear()
        if not self.lock.acquire(timeout=reply_timeout):
            print("[screen_media] shutdown release skipped: screen busy", flush=True)
            return
        try:
            self._available.notify_all()
            return self._stop_effect(reply_timeout)
        finally:
            self.lock.release()

    def _stop_effect(self, reply_timeout):
        self._cancel_expiry()
        self._last.clear()
        self.speech_seq += 1
        self.pending_release = None
        self.speaking = False
        self.native_trace = None
        return self._release(reply_timeout=reply_timeout, clear_unknown=False)

    def _finish_canvas_stop(self, reply_timeout):
        try:
            release = self._stop_effect(reply_timeout)
        except Exception as exc:
            print(f"[screen_media] canvas stop failed: {type(exc).__name__}", flush=True)
            release = {"state": "error", "request_sent": None, "accepted": None}
        state = release.get("state")
        if release.get("accepted") is True or state == "skipped":
            state = "idle"
        elif state not in ("unknown", "rejected"):
            state = "error"
        result = {**release, "state": state, "speech_stop_pending": False, "speech_release": release}
        with self._deferred_lock:
            self._stop_result = result
        return dict(result)

    def stop_status(self):
        with self._deferred_lock:
            return None if self._stop_result is None else dict(self._stop_result)

    def clear_completed_stop(self):
        """A new lifecycle operation supersedes a completed, but never a pending, stop."""
        with self._deferred_lock:
            if self._stop_result is not None and self._stop_result["speech_stop_pending"]:
                return dict(self._stop_result)
            self._stop_result = None
        return None

    def note_manual(self, action, loop_count, result):
        """Called with the shared screen lock held, after a manual request."""
        if result.get("accepted") is not True and result.get("state") != "unknown":
            return
        self._shown(None if action == "reset" else "manual")
        if action == "reset":
            self.manual_until = 0.0
            if result.get("accepted") is True:
                self.clear_completed_stop()
        elif action == "play_video" and loop_count == 0:
            self.manual_until = float("inf")
        else:
            hold = min(self.MAX_MANUAL_HOLD_SEC, self.MANUAL_HOLD_SEC * max(loop_count, 1))
            self.manual_until = self.clock() + hold

    def info(self):
        """Caller holds the shared screen lock."""
        return {"enabled": True, "active": bool(self._active_since.value),
                "speaking": self.speaking, "showing": self.showing, "hooks": list(self.hooks),
                "speech_seq": self.speech_seq, "native_speech": self.native_trace is not None}
