"""Write live Q1 PCM directly into the negotiated Pulse playback buffer."""

from contextlib import contextmanager
import ctypes as c
from threading import Event
import time


_HANDLE = c.c_void_p
_TEXT = c.c_char_p
_INT = c.c_int
_UINT = c.c_uint32
_WRITE_CALLBACK = c.CFUNCTYPE(None, _HANDLE, c.c_size_t, _HANDLE)
_SUCCESS_CALLBACK = c.CFUNCTYPE(None, _HANDLE, _INT, _HANDLE)
_CONTEXT_READY = 4  # pulse/def.h: PA_CONTEXT_READY
_STREAM_READY = 2  # pulse/def.h: PA_STREAM_READY
_NOAUTOSPAWN = 0x0001  # pulse/def.h: PA_CONTEXT_NOAUTOSPAWN
_DONT_MOVE = 0x0200  # pulse/def.h: PA_STREAM_DONT_MOVE
_ADJUST_LATENCY = 0x2000  # pulse/def.h: PA_STREAM_ADJUST_LATENCY
_S16LE = 3  # pulse/sample.h: PA_SAMPLE_S16LE
_ERROR_SIZE = c.c_size_t(-1).value
_BYTES_PER_MS = 96  # 48 kHz, mono, S16LE
_WRITE_WAIT_S = 0.056
_BYTES_PER_SOURCE_SAMPLE = 6  # One 16 kHz sample becomes three S16LE samples.


class _SampleSpec(c.Structure):
    _fields_ = [("format", _INT), ("rate", _UINT), ("channels", c.c_uint8)]


class _BufferAttr(c.Structure):
    _fields_ = [(name, _UINT) for name in ("maxlength", "tlength", "prebuf", "minreq", "fragsize")]


def _pulse():
    lib = c.CDLL("libpulse.so.0")
    signatures = (
        ("pa_threaded_mainloop_new", _HANDLE),
        ("pa_threaded_mainloop_get_api", _HANDLE, _HANDLE),
        ("pa_threaded_mainloop_start", _INT, _HANDLE),
        ("pa_threaded_mainloop_stop", None, _HANDLE),
        ("pa_threaded_mainloop_lock", None, _HANDLE),
        ("pa_threaded_mainloop_unlock", None, _HANDLE),
        ("pa_threaded_mainloop_free", None, _HANDLE),
        ("pa_context_new", _HANDLE, _HANDLE, _TEXT),
        ("pa_context_connect", _INT, _HANDLE, _TEXT, _INT, _HANDLE),
        ("pa_context_get_state", _INT, _HANDLE),
        ("pa_context_errno", _INT, _HANDLE),
        ("pa_context_disconnect", None, _HANDLE),
        ("pa_context_unref", None, _HANDLE),
        ("pa_strerror", _TEXT, _INT),
        ("pa_stream_new", _HANDLE, _HANDLE, _TEXT, c.POINTER(_SampleSpec), _HANDLE),
        ("pa_stream_connect_playback", _INT, _HANDLE, _TEXT, c.POINTER(_BufferAttr), _INT, _HANDLE, _HANDLE),
        ("pa_stream_get_state", _INT, _HANDLE),
        ("pa_stream_get_device_name", _TEXT, _HANDLE),
        ("pa_stream_get_buffer_attr", c.POINTER(_BufferAttr), _HANDLE),
        ("pa_stream_set_write_callback", None, _HANDLE, _WRITE_CALLBACK, _HANDLE),
        ("pa_stream_writable_size", c.c_size_t, _HANDLE),
        ("pa_stream_write", _INT, _HANDLE, _HANDLE, c.c_size_t, _HANDLE, c.c_int64, _INT),
        ("pa_stream_drain", _HANDLE, _HANDLE, _SUCCESS_CALLBACK, _HANDLE),
        ("pa_operation_cancel", None, _HANDLE),
        ("pa_operation_unref", None, _HANDLE),
        ("pa_stream_disconnect", _INT, _HANDLE),
        ("pa_stream_unref", None, _HANDLE),
    )
    for name, result, *arguments in signatures:
        function = getattr(lib, name)
        function.restype = result
        function.argtypes = arguments
    return lib


class PulsePlayback:
    """Keep one live stream open and write only the space requested by the server."""

    def __init__(self, sink, timeout, *, server, live):
        self._pa = _pulse()
        self._loop = self._context = self._stream = None
        self._loop_started = False
        self._sink = sink.encode()
        self._write_timeout = _WRITE_WAIT_S if live else timeout
        self._writable = Event()
        self._write_callback = _WRITE_CALLBACK(self._on_write_request)
        self.target_buffer_ms = None
        pa = self._pa
        try:
            self._loop = pa.pa_threaded_mainloop_new()
            if not self._loop:
                raise OSError("Cannot allocate PulseAudio main loop")
            if pa.pa_threaded_mainloop_start(self._loop) < 0:
                raise OSError("Cannot start PulseAudio main loop")
            self._loop_started = True
            with self._locked():
                self._context = pa.pa_context_new(pa.pa_threaded_mainloop_get_api(self._loop), b"Motus-Q1")
                if not self._context:
                    raise OSError("Cannot create PulseAudio context")
                if pa.pa_context_connect(self._context, server.encode() if server else None, _NOAUTOSPAWN, None) < 0:
                    raise self._failure("Connect to PulseAudio")
            deadline = time.monotonic() + min(timeout, 1.5)
            self._wait_ready(pa.pa_context_get_state, self._context, _CONTEXT_READY, deadline)

            spec = _SampleSpec(_S16LE, 48000, 1)
            prebuffer_ms = 32 if live else 0
            attrs = _BufferAttr(128 * _BYTES_PER_MS, 80 * _BYTES_PER_MS, prebuffer_ms * _BYTES_PER_MS,
                                8 * _BYTES_PER_MS, _UINT(-1).value)
            with self._locked():
                self._stream = pa.pa_stream_new(self._context, b"Motus-Q1 live microphone", c.byref(spec), None)
                if not self._stream:
                    raise self._failure("Create PulseAudio stream")
                pa.pa_stream_set_write_callback(self._stream, self._write_callback, None)
                if pa.pa_stream_connect_playback(self._stream, self._sink, c.byref(attrs),
                                                 _DONT_MOVE | _ADJUST_LATENCY, None, None) < 0:
                    raise self._failure("Open Q1 audio output")
            self._wait_ready(pa.pa_stream_get_state, self._stream, _STREAM_READY, deadline)
            with self._locked():
                self._verify_sink()
                negotiated = pa.pa_stream_get_buffer_attr(self._stream)
                if negotiated:
                    self.target_buffer_ms = round(negotiated.contents.tlength / _BYTES_PER_MS, 1)
        except BaseException:
            self.close()
            raise

    def _failure(self, action):
        pa = self._pa
        detail = pa.pa_strerror(pa.pa_context_errno(self._context)) if self._context else None
        return OSError(f"{action}: {detail.decode(errors='replace') if detail else 'unavailable'}")

    @contextmanager
    def _locked(self):
        self._pa.pa_threaded_mainloop_lock(self._loop)
        try:
            yield
        finally:
            self._pa.pa_threaded_mainloop_unlock(self._loop)

    def _on_write_request(self, _stream, _size, _userdata):
        self._writable.set()

    def _verify_sink(self):
        if self._pa.pa_stream_get_device_name(self._stream) != self._sink:
            raise OSError(f"Q1 audio stream was not assigned to {self._sink.decode(errors='replace')}")

    def _wait_ready(self, state, handle, ready, deadline):
        while True:
            with self._locked():
                current = state(handle)
                if current == ready:
                    return
                if current > ready:
                    raise self._failure("Start PulseAudio stream")
            if time.monotonic() >= deadline:
                raise TimeoutError("PulseAudio stream setup timed out")
            time.sleep(0.002)

    def sendall(self, data):
        pa = self._pa
        deadline = time.monotonic() + self._write_timeout
        sent = 0
        size = 0
        while sent < len(data):
            with self._locked():
                if pa.pa_stream_get_state(self._stream) != _STREAM_READY:
                    raise self._failure("Write to Q1 audio output")
                self._verify_sink()
                self._writable.clear()
                available = pa.pa_stream_writable_size(self._stream)
                if available == _ERROR_SIZE:
                    raise self._failure("Read PulseAudio writable size")
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    break
                size = min(available, len(data) - sent)
                size -= size % _BYTES_PER_SOURCE_SAMPLE
                if size:
                    chunk = data[sent:sent + size]
                    if pa.pa_stream_write(self._stream, c.c_char_p(chunk), size, None, 0, 0) < 0:
                        raise self._failure("Write to Q1 audio output")
                    sent += size
            if not size:
                self._writable.wait(remaining)
        return sent

    def drain(self):
        """Wait for buffered playback when a file or TTS stream finishes."""
        finished = Event()
        succeeded = False

        @_SUCCESS_CALLBACK
        def on_drained(_stream, success, _userdata):
            nonlocal succeeded
            succeeded = bool(success)
            finished.set()

        pa = self._pa
        with self._locked():
            self._verify_sink()
            operation = pa.pa_stream_drain(self._stream, on_drained, None)
            if not operation:
                raise self._failure("Drain Q1 audio output")
        try:
            if not finished.wait(self._write_timeout):
                raise TimeoutError("Q1 audio drain timed out")
            if not succeeded:
                raise OSError("Q1 audio output could not finish playback")
        finally:
            with self._locked():
                if not finished.is_set():
                    pa.pa_operation_cancel(operation)
                pa.pa_operation_unref(operation)

    def close(self):
        pa = self._pa
        if self._loop:
            if self._loop_started:
                with self._locked():
                    if self._stream:
                        pa.pa_stream_disconnect(self._stream)
                        pa.pa_stream_unref(self._stream)
                        self._stream = None
                    if self._context:
                        pa.pa_context_disconnect(self._context)
                        pa.pa_context_unref(self._context)
                        self._context = None
                pa.pa_threaded_mainloop_stop(self._loop)
                self._loop_started = False
            pa.pa_threaded_mainloop_free(self._loop)
            self._loop = None
