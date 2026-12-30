"""One physical audio channel with independently stoppable capture and playback."""

import queue
import threading
import time
from concurrent.futures import CancelledError

from requests import exceptions as http_errors

from deep_robotics.lynx_m20.audio_common import (
    AudioDeviceError, FRAME_BYTES, WIRE_BYTES, pcm_to_ulaw, public_error, ulaw_to_pcm,
)
from deep_robotics.lynx_m20.hikvision_audio import AudioStreamEnded

WORKER_JOIN_TIMEOUT = 20
# Estimated playback budget: five initial 100 ms TTS chunks plus 300 ms
# scheduling margin. Confirm on the target before tuning queue depth or age.
MAX_QUEUE_FRAMES = 40
MAX_QUEUE_AGE = MAX_QUEUE_FRAMES * 0.02  # One queue of 20 ms frames.


class AudioSession:
    """One channel, independent RX and TX workers; fail closed on cleanup errors."""

    def __init__(self, transport):
        self.transport = transport
        # Serialize ownership changes separately from frame delivery and status.
        self._lifecycle = threading.Lock()
        self._lock = threading.RLock()
        self._workers = {}
        directions = {"rx": transport.capture, "tx": transport.playback}
        self._stats = {d: self._initial(d) for d, enabled in directions.items() if enabled}
        self._tx_volume = 100
        self._open = False
        self._closing = False
        self._cleanup_error = None
        self._cleanup_retried = False

    @staticmethod
    def _initial(direction):
        stats = {"state": "idle", "frames": 0, "last_frame_at": None,
                 "last_error": None, "reconnect_attempts": 0}
        if direction == "tx":
            stats.update(frames_dropped=0, transport_end=None, buffer_frames=0,
                         buffer_high_water_frames=0, max_queue_wait_ms=0,
                         frames_expired=0)
        return stats

    def info(self, direction):
        if direction not in self._stats:
            raise ValueError("invalid audio direction")
        with self._lock:
            return {**self._stats[direction], "backend": "hikvision",
                    "closing": self._closing, "session_open": self._open, "session_error": self._cleanup_error,
                    "cleanup_failures": list(getattr(self.transport, "cleanup_failures", []))}

    def get_volume(self):
        with self._lock:
            return self._tx_volume

    def set_volume(self, volume):
        if type(volume) is not int or not 0 <= volume <= 100:
            raise ValueError("volume must be an integer from 0 to 100")
        with self._lock:
            self._tx_volume = volume
            return self._tx_volume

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

    def start(self, direction, emit=None, *, cancelled=None, on_failure=None):
        if direction == "rx" and not callable(emit):
            raise ValueError("capture callback required")
        if direction not in self._stats:
            raise ValueError("invalid audio direction")
        with self._lock:
            if self._closing:
                raise AudioDeviceError("audio channel closing")
        with self._lifecycle:
            if cancelled is not None and cancelled.is_set():
                return self.info(direction)
            if direction in self._workers:
                return self.info(direction)
            if self._cleanup_error:
                self._close_if_idle()
                if self._cleanup_error:
                    raise AudioDeviceError("previous audio cleanup unresolved")
            cancel = threading.Event()
            pending = queue.Queue(maxsize=MAX_QUEUE_FRAMES) if direction == "tx" else emit
            # Keep final close and readback alive if the bounded stop returns
            # early during shutdown. See the service stop grace period.
            thread = threading.Thread(target=self._run,
                                      args=(direction, cancel, pending, on_failure),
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
            if cancelled is not None and cancelled.is_set():
                self._close_if_idle()
                return self.info(direction)
            try:
                with self._lock:
                    self._stats[direction] = self._initial(direction)
                    self._stats[direction]["state"] = "starting"
                    self._workers[direction] = (thread, cancel, pending)
                    thread.start()
            except BaseException:
                with self._lock:
                    self._workers.pop(direction, None)
                    self._stats[direction]["state"] = "error"
                self._close_if_idle()
                raise
            return self.info(direction)

    def _run(self, direction, cancel, pending, on_failure):
        state = self._stats[direction]

        def receive(data):
            if not cancel.is_set():
                pending(ulaw_to_pcm(data))
                with self._lock:
                    if not cancel.is_set():
                        counted()

        def counted():
            state["state"] = "running"
            state["frames"] += 1
            state["last_frame_at"] = time.time()

        def frame():
            with self._lock:
                if not cancel.is_set():
                    state["state"] = "running"
                    while not pending.empty():
                        queued_at, chunk = pending.get_nowait()
                        state["buffer_frames"] = pending.qsize()
                        age = time.monotonic() - queued_at
                        if age > MAX_QUEUE_AGE:
                            state["frames_expired"] += 1
                            state["frames_dropped"] += 1
                            continue
                        state["max_queue_wait_ms"] = max(state["max_queue_wait_ms"], round(age * 1000))
                        counted()
                        return pcm_to_ulaw(chunk, volume=self._tx_volume)
            return b"\xff" * WIRE_BYTES

        failure = None
        try:
            # Estimated short dropout budget: two retries after 0.5 s and 1 s.
            for attempt in range(3):
                if cancel.is_set():
                    break
                try:
                    end = (self.transport.transmit(cancel, frame) if direction == "tx"
                           else self.transport.receive(cancel, receive))
                    if not cancel.is_set():
                        raise AudioStreamEnded("audio worker ended unexpectedly")
                    if direction == "tx":
                        with self._lock:
                            state["transport_end"] = end
                    break
                except (AudioStreamEnded, http_errors.ConnectionError, http_errors.Timeout,
                        http_errors.ChunkedEncodingError) as exc:
                    if isinstance(exc, http_errors.SSLError) and (direction == "rx" or "CERTIFICATE_VERIFY_FAILED" in str(exc)):
                        raise
                    # The device may close an established TX stream without a reply.
                    if cancel.is_set():
                        break
                    if attempt == 2:
                        raise
                    with self._lock:
                        state["state"] = "reconnecting"
                        state["reconnect_attempts"] += 1
                        if direction == "tx":
                            state["frames_dropped"] += pending.qsize()
                            while not pending.empty():
                                pending.get_nowait()
                            state["buffer_frames"] = 0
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
                    if direction == "tx":
                        state["buffer_frames"] = 0
                self._close_if_idle()
                with self._lock:
                    state["state"] = "error" if state["last_error"] or self._cleanup_error else "idle"
            if notify:
                notify()

    def offer(self, pcm):
        """Queue a PCM chunk validated by the speaker subscription."""
        with self._lock:
            item = self._workers.get("tx")
            if not item or item[1].is_set():
                return False
            state = self._stats["tx"]
            frames = (len(pcm) + FRAME_BYTES - 1) // FRAME_BYTES
            if state["state"] == "reconnecting":
                state["frames_dropped"] += frames
                return False
            pending = item[2]
            if pending.qsize() + frames > MAX_QUEUE_FRAMES:
                state["frames_dropped"] += frames
                return False
            now = time.monotonic()
            for offset in range(0, len(pcm), FRAME_BYTES):
                frame = pcm[offset:offset + FRAME_BYTES].ljust(FRAME_BYTES, b"\0")
                pending.put_nowait((now, frame))
            state["buffer_frames"] = pending.qsize()
            state["buffer_high_water_frames"] = max(state["buffer_high_water_frames"], state["buffer_frames"])
            return True

    def cancel_streams(self):
        # Only the whole Driver shuts both streams down in parallel.
        with self._lock:
            for _, cancel, _ in self._workers.values():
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
        # Stream exit, close, restore and readback with Digest: 2 * (3 + 3 * 2) = 18 s.
        # This only estimates socket inactivity, not a wall-clock bound.
        item[0].join(WORKER_JOIN_TIMEOUT)
        with self._lock:
            if item[0].is_alive():
                return {**self.info(direction), "state": "error", "last_error": "worker_stop_timeout"}
            return self.info(direction)
