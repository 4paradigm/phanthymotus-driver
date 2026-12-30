"""One physical channel, with independently stoppable capture and playback."""

import threading
import time
from concurrent.futures import CancelledError

from requests import exceptions as http_errors

from deep_robotics.lynx_m20.audio_common import AudioDeviceError, public_error
from deep_robotics.lynx_m20.hikvision_audio import AudioStreamEnded

# Stream exit plus two cleanup attempts including Digest replay: 6 + 6 + 6 s.
# Socket timeouts estimate inactivity, not a wall-clock bound.
WORKER_JOIN_TIMEOUT = 19


class AudioSession:
    def __init__(self, transport):
        self.transport = transport
        self._lifecycle = threading.Lock()  # Serializes device ownership, never held across join.
        self._lock = threading.RLock()  # Status and cancellation never wait on device I/O.
        self._workers = {}
        self.driver_stopped = threading.Event()
        self.start_events = {d: threading.Event() for d in transport.profiles}
        self._stats = {d: self._initial() for d in transport.profiles}
        self._open = self._closing = self._retry_exhausted = False
        self._cleanup_error = None

    @staticmethod
    def _initial(state="idle"):
        return dict(state=state, frames=0, last_frame_at=None, last_error=None, reconnect_attempts=0)

    def info(self, direction):
        with self._lock:
            return {**self._stats[direction], "backend": "hikvision", "closing": self._closing,
                    "session_open": self._open, "session_error": self._cleanup_error,
                    "cleanup_failures": list(getattr(self.transport, "cleanup_failures", ()))}

    def request_cleanup_retry(self):
        # Only a fresh MCP stop may rearm a failed retry, never a queued Driver shutdown.
        with self._lock:
            if not self._closing:
                self._retry_exhausted = False

    def _close_if_idle(self):
        # The last worker owns the full close and retry, even during stop_all.
        with self._lock:
            if self._workers or not self._open or self._retry_exhausted:
                return
            self._closing = True
        # A failed open already attempted rollback in the transport.
        failure = "audio cleanup interrupted"
        try:
            for _ in range(1 if self._cleanup_error else 2):
                try:
                    self.transport.close()
                    failure = None
                    break
                except Exception as exc:
                    failure = public_error(exc)
        finally:
            with self._lock:
                self._cleanup_error = failure
                self._open = self._retry_exhausted = failure is not None
                self._closing = False

    def start(self, direction, transfer, *, cancelled=None, on_failure=None):
        if direction not in self._stats:
            raise ValueError("invalid audio direction")

        def stopped():
            return self.driver_stopped.is_set() or (cancelled is not None and cancelled.is_set())

        with self._lock:
            if self._closing:
                raise AudioDeviceError("audio channel closing")
        with self._lifecycle:
            if stopped() or direction in self._workers:
                return self.info(direction)
            if self._cleanup_error:
                raise AudioDeviceError("previous audio cleanup unresolved, stop to retry")
            cancel = threading.Event()
            thread = threading.Thread(target=self._run, args=(direction, cancel, transfer, on_failure),
                                      name="m20-audio-" + direction, daemon=False)
            if not self._open:
                try:
                    self.transport.open(cancelled)
                except CancelledError:
                    return self.info(direction)
                except Exception:
                    if self.transport.needs_cleanup:
                        with self._lock:
                            self._open = True
                            self._cleanup_error = "open_rollback_unconfirmed"
                    raise
                with self._lock:
                    self._open = True
            try:
                with self._lock:
                    if not stopped():
                        self._stats[direction] = self._initial("starting")
                        self._workers[direction] = (thread, cancel)
                        thread.start()
                        return self.info(direction)
            except BaseException:
                with self._lock:
                    self._workers.pop(direction, None)
                    self._stats[direction]["state"] = "error"
                self._close_if_idle()
                raise
            self._close_if_idle()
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
            for delay in (0.5, 1, None):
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
                    if delay is None:
                        raise
                    with self._lock:
                        state["state"] = "reconnecting"
                        state["reconnect_attempts"] += 1
                    cancel.wait(delay)
        except Exception as exc:
            failure = public_error(exc)
        finally:
            try:
                self._finish_worker(direction, failure)
            finally:
                # stop() either set cancel before removal or can no longer join us.
                if on_failure and not cancel.is_set():
                    on_failure()

    def _finish_worker(self, direction, failure):
        with self._lifecycle:
            with self._lock:
                self._workers.pop(direction)
                state = self._stats[direction]
                state.update(state="stopping", last_error=failure)
            try:
                self._close_if_idle()
            finally:
                with self._lock:
                    state["state"] = "error" if failure or self._cleanup_error else "idle"

    def shutdown(self):
        # DriverBundle stops cards serially. Cancel both directions before the first join.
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
            item = self._workers.get(direction)
            if not item:
                self._close_if_idle()
                with self._lock:
                    self._stats[direction]["state"] = "error" if self._cleanup_error else "idle"
                    return self.info(direction)
            thread, cancel = item
            with self._lock:
                cancel.set()
                self._stats[direction]["state"] = "stopping"
        thread.join(WORKER_JOIN_TIMEOUT)
        if thread.is_alive():
            return {**self.info(direction), "state": "error", "last_error": "worker_stop_timeout"}
        return self.info(direction)
