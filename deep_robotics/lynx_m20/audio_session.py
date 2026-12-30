"""One physical audio channel with independently stoppable capture and playback."""

import threading
import time
from concurrent.futures import CancelledError

from requests import exceptions as http_errors

from deep_robotics.lynx_m20.audio_common import AudioDeviceError, public_error
from deep_robotics.lynx_m20.hikvision_audio import AudioStreamEnded

WORKER_JOIN_TIMEOUT = 11


class AudioSession:
    """One channel, independent RX and TX workers; fail closed on cleanup errors."""

    def __init__(self, transport):
        self.transport = transport
        # Serialize ownership changes separately from frame delivery and status.
        self._lifecycle = threading.Lock()
        self._lock = threading.RLock()
        self._workers = {}
        self.driver_stopped = threading.Event()
        self.start_events = {d: threading.Event() for d in transport.profiles}
        self._stats = {d: self._initial() for d in transport.profiles}
        self._open = False
        self._closing = False
        self._cleanup_error = None
        self._cleanup_retried = False

    @staticmethod
    def _initial():
        return {"state": "idle", "frames": 0, "last_frame_at": None,
                "last_error": None, "reconnect_attempts": 0}

    def info(self, direction):
        if direction not in self._stats:
            raise ValueError("invalid audio direction")
        with self._lock:
            return {**self._stats[direction], "backend": "hikvision",
                    "closing": self._closing, "session_open": self._open, "session_error": self._cleanup_error,
                    "cleanup_failures": list(getattr(self.transport, "cleanup_failures", []))}

    def request_cleanup_retry(self):
        # A new MCP stop can retry a failed restore. Queued stop handlers and
        # Driver shutdown share one retry, even when several cards stop.
        with self._lock:
            if self._cleanup_error and not self._closing:
                self._cleanup_retried = False

    def _close_if_idle(self, *, retry=False):
        # The lifecycle lock protects the snapshot until readback succeeds.
        with self._lock:
            if self._workers or not self._open:
                return
            if retry and self._cleanup_retried:
                return
            self._closing = True
        failure = None
        try:
            self.transport.close()
        except Exception as exc:
            failure = public_error(exc)
        with self._lock:
            self._cleanup_retried = retry and failure is not None
            self._cleanup_error = failure
            self._open = failure is not None
            self._closing = False

    def start(self, direction, transfer, *, cancelled=None, on_failure=None):
        if direction not in self._stats:
            raise ValueError("invalid audio direction")
        with self._lock:
            if self._closing:
                raise AudioDeviceError("audio channel closing")
        with self._lifecycle:
            if self.driver_stopped.is_set() or (cancelled is not None and cancelled.is_set()):
                return self.info(direction)
            if direction in self._workers:
                return self.info(direction)
            if self._cleanup_error:
                self._close_if_idle()
                if self._cleanup_error:
                    raise AudioDeviceError("previous audio cleanup unresolved")
            cancel = threading.Event()
            # Keep final close and readback alive if the bounded stop returns
            # early during shutdown. See the service stop grace period.
            thread = threading.Thread(target=self._run,
                                      args=(direction, cancel, transfer, on_failure),
                                      name="m20-audio-"+direction, daemon=False)
            if not self._open:
                try:
                    self.transport.open(cancelled)
                except CancelledError:
                    # open() has already rolled back any temporary profile.
                    return self.info(direction)
                except Exception:
                    if getattr(self.transport, "original", None) is not None or getattr(self.transport, "opened", False):
                        with self._lock:
                            self._open = True
                            self._cleanup_error = "open_rollback_unconfirmed"
                    raise
                with self._lock:
                    self._open = True
            try:
                with self._lock:
                    stopped = self.driver_stopped.is_set() or (cancelled is not None and cancelled.is_set())
                    if not stopped:
                        self._stats[direction] = self._initial()
                        self._stats[direction]["state"] = "starting"
                        self._workers[direction] = (thread, cancel)
                        thread.start()
                if stopped:
                    self._close_if_idle()
            except BaseException:
                with self._lock:
                    self._workers.pop(direction, None)
                    self._stats[direction]["state"] = "error"
                self._close_if_idle()
                raise
            return self.info(direction)

    def _run(self, direction, cancel, transfer, on_failure):
        state = self._stats[direction]

        def progress(has_payload=True):
            with self._lock:
                if cancel.is_set():
                    return
                state["state"] = "running"
                if has_payload:
                    state["frames"] += 1
                    state["last_frame_at"] = time.time()

        failure = None
        try:
            # Estimated short dropout budget: two retries after 0.5 s and 1 s.
            for attempt in range(3):
                if cancel.is_set():
                    break
                try:
                    transfer(self.transport, cancel, progress)
                    if not cancel.is_set():
                        raise AudioStreamEnded("audio worker ended unexpectedly")
                    break
                except (AudioStreamEnded, http_errors.ConnectionError, http_errors.Timeout,
                        http_errors.ChunkedEncodingError) as exc:
                    if isinstance(exc, http_errors.SSLError):
                        raise
                    if cancel.is_set():
                        break
                    if attempt == 2:
                        raise
                    with self._lock:
                        state["state"] = "reconnecting"
                        state["reconnect_attempts"] += 1
                    cancel.wait(0.5 * (attempt + 1))
        except Exception as exc:
            # Only the transport may classify an expected network termination
            # during cancellation. An arbitrary worker error is never success.
            failure = public_error(exc)
        finally:
            with self._lifecycle:
                with self._lock:
                    self._workers.pop(direction)
                    # The same lifecycle lock guards stop's lookup and cancel.
                    # A worker selected for join can never enter the card hook.
                    notify = on_failure if not cancel.is_set() else None
                    state["last_error"] = failure
                    state["state"] = "stopping"
                self._close_if_idle()
                with self._lock:
                    state["state"] = "error" if state["last_error"] or self._cleanup_error else "idle"
            if notify:
                notify()

    def shutdown(self):
        # DriverBundle stops cards one by one. Wake all pending opens and
        # blocked transfers now. MCP stop still cancels only its own direction.
        with self._lock:
            self.driver_stopped.set()
            for event in self.start_events.values():
                event.set()
            for _, cancel in self._workers.values():
                cancel.set()

    def stop(self, direction):
        if direction not in self._stats:
            raise ValueError("invalid audio direction")
        with self._lifecycle:
            with self._lock:
                item = self._workers.get(direction)
                if item:
                    item[1].set()
                    self._stats[direction]["state"] = "stopping"
            if not item:
                if self._cleanup_error:
                    self._close_if_idle(retry=True)
                with self._lock:
                    self._stats[direction]["state"] = "error" if self._cleanup_error else "idle"
                return self.info(direction)
        # Stream exit and three cleanup requests with Digest: 2 * (3 + 3 * 0.75) = 10.5 s.
        # This only estimates socket inactivity, not a wall-clock bound.
        item[0].join(WORKER_JOIN_TIMEOUT)
        with self._lock:
            if item[0].is_alive():
                return {**self.info(direction), "state": "error", "last_error": "worker_stop_timeout"}
            return self.info(direction)
