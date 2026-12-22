"""The screen_media card's speaking subset of A3 FaceArbiter (PR #716)."""
import threading
import time
from collections import deque
from types import SimpleNamespace


def _start_timer(delay, callback):
    timer = threading.Timer(delay, callback)
    timer.daemon = True
    timer.start()


class SpeakingArbiter:
    """Keep the speech rules in sync with agibot/A3/face_play.py and device.py.

    Advance speech_seq before throttling or yielding to a manual display.
    After the end grace period, only the current utterance may release its
    own speaking face. Q1 also correlates native TTS events by trace.
    """

    HOOKS = ("on_speaking", "on_idle")
    SPEECH_END_GRACE_SEC = 0.3
    THROTTLE_SEC = 0.5
    MANUAL_HOLD_SEC = 10.0
    # Without firmware playback completion, finite manual holds have a policy cap.
    MAX_MANUAL_HOLD_SEC = 120.0
    RECENT_TERMINALS = 64
    HOOK_REPLY_TIMEOUT_SEC = 1.0

    def __init__(self, lock, closed, send, speaking_request, idle_request, *,
                 clock=time.monotonic, schedule=_start_timer, active_since=None):
        self.lock = lock
        self.closed = closed
        self.send = send
        self.speaking_request = speaking_request
        self.idle_request = idle_request
        self.clock = clock
        self.schedule = schedule
        self._deferred = deque()
        self._deferred_lock = threading.Lock()
        self._deferred_thread = None
        self._stop_result = None
        self._active_since = active_since if active_since is not None else SimpleNamespace(value=0.0)
        self.speech_seq = 0
        self.pending_release = None
        self.speaking = False
        self.native_trace = None
        self.terminal_traces = deque(maxlen=self.RECENT_TERMINALS)
        self.showing = None
        self.manual_until = 0.0
        self.last_speaking = None

    def start_canvas(self):
        # All cards are loaded at bundle boot. Only a canvas start opts this
        # card in. Use the same lock as stop and event admission.
        with self._deferred_lock:
            if self.closed.is_set():
                return {"state": "error", "request_sent": False}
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
        stamp = time.monotonic() if received_at is None else received_at
        return self._run_or_defer(lambda: self._apply_hook(hook, trace, after_speech), event_stamp=stamp)

    def _run_or_defer(self, callback, *, canvas_stop=False, event_stamp=None):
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
            if self._deferred_thread is not None or self._deferred or not self.lock.acquire(blocking=False):
                self._deferred.append(callback)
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

    def _drain_deferred(self):
        while True:
            with self.lock:
                with self._deferred_lock:
                    if self.closed.is_set() or not self._deferred:
                        self._deferred.clear()
                        self._deferred_thread = None
                        return
                    callback = self._deferred.popleft()
                try:
                    callback()
                except Exception as exc:
                    print(f"[screen_media] deferred hook failed: {type(exc).__name__}", flush=True)

    def _apply_hook(self, hook, trace, after_speech):
        """Caller owns the shared screen lock."""
        if self.closed.is_set():
            return {"state": "skipped", "request_sent": False}
        if hook == "on_idle":
            # Core tool calls can outlive the hook sender's HTTP timeout.
            # Remember actual native terminals even if they arrive first.
            if trace is not None and after_speech and trace not in self.terminal_traces:
                self.terminal_traces.append(trace)
            # A3 perception TTS emits an unmarked idle event. On Q1's native
            # TTS we have a correlated real terminal and need not interpret
            # a Core turn-end (also on_idle) as the end of actual speech.
            if ((trace is not None and (trace != self.native_trace or not after_speech))
                    or (trace is None and self.native_trace is not None)
                    or not (self.speaking or self.showing == "on_speaking")):
                return {"state": "skipped", "request_sent": False}
            seq = self.speech_seq
            if self.pending_release == seq:
                return {"state": "skipped", "request_sent": False}
            self.pending_release = seq
            self.schedule(self.SPEECH_END_GRACE_SEC, lambda: self.release_after_speech(seq))
            return {"state": "scheduled", "request_sent": False}

        if trace in self.terminal_traces:
            return {"state": "skipped", "request_sent": False}
        if self.native_trace is not None and (trace == self.native_trace or (
                trace is None and self.pending_release != self.speech_seq)):
            return {"state": "skipped", "request_sent": False}
        self.clear_completed_stop()
        self.speech_seq += 1
        self.speaking = True
        self.native_trace = trace
        now = self.clock()
        if (self.showing == "on_speaking" or now < self.manual_until
                or (self.last_speaking is not None and now - self.last_speaking < self.THROTTLE_SEC)):
            return {"state": "skipped", "request_sent": False}
        result = self.send(*self.speaking_request, hook="on_speaking", reply_timeout=self.HOOK_REPLY_TIMEOUT_SEC)
        if result.get("accepted") is True or result.get("state") == "unknown":
            self.showing = "on_speaking"
            self.manual_until = 0.0
            self.last_speaking = now
        return result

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
        self._release(reply_timeout=self.HOOK_REPLY_TIMEOUT_SEC)

    def _release(self, *, reply_timeout=None, clear_unknown=True):
        if self.closed.is_set() or self.showing != "on_speaking":
            return {"state": "skipped", "request_sent": False}
        if reply_timeout is None:
            result = self.send(*self.idle_request, hook="on_idle")
        else:
            result = self.send(*self.idle_request, hook="on_idle", reply_timeout=reply_timeout)
        if result.get("accepted") is True or (clear_unknown and result.get("state") == "unknown"):
            self.showing = None
        return result

    def stop_canvas(self, *, blocking=True, close=False, reply_timeout=None):
        if not close:
            return self._run_or_defer(lambda: self._finish_canvas_stop(reply_timeout), canvas_stop=True)
        if not self.lock.acquire(blocking=blocking):
            if close:
                with self._deferred_lock:
                    self.closed.set()
                    self._deferred.clear()
            return {"state": "busy", "busy": True, "request_sent": False, "accepted": False,
                    "playback_completed": None, "message": "正在处理另一个屏幕请求"}
        try:
            with self._deferred_lock:
                self._deferred.clear()
            return self._stop_effect(reply_timeout)
        finally:
            if close:
                with self._deferred_lock:
                    self.closed.set()
                    self._deferred.clear()
            self.lock.release()

    def _stop_effect(self, reply_timeout):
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
        self.showing = None if action == "reset" else "manual"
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
                "speaking": self.speaking, "showing": self.showing,
                "speech_seq": self.speech_seq, "native_speech": self.native_trace is not None}
