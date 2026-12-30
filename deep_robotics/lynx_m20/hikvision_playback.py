"""HIKMICRO speaker output. Bounded PCM buffering and G.711 mu-law encoding."""

from collections import deque
import os
import struct
import threading
import time

import requests

from deep_robotics.lynx_m20.audio_common import AudioConfigError, AudioDeviceError, FRAME_BYTES, WIRE_BYTES
from deep_robotics.lynx_m20.hikvision_audio import (
    AudioStreamEnded, CHANNEL, CONTROL_TIMEOUT, STREAM_TIMEOUT, mode_fields,
)

# Estimated playback budget: five initial 100 ms TTS chunks plus 300 ms
# scheduling margin. Confirm on the target before tuning queue depth or age.
MAX_QUEUE_FRAMES = 40
MAX_QUEUE_AGE = MAX_QUEUE_FRAMES * 0.02  # One queue of 20 ms frames.


def playback_profile(settings):
    volume = settings.get("speaker_volume", 50)
    value = os.environ.get("M20_AUDIO_SPEAKER_VOLUME", "").strip()
    if value:
        volume = int(value) if value.isascii() and value.isdecimal() and len(value) <= 2 else None
    if type(volume) is not int or not 0 <= volume <= 70:
        raise AudioConfigError("speaker_volume (M20_AUDIO_SPEAKER_VOLUME) must be an integer from 0 to 70")

    def profile(original, capabilities):
        fields = mode_fields(original, capabilities, "audioOutputType", "Speaker")
        if not original.get("speakerVolume"):
            raise AudioConfigError("missing original speaker volume")
        limit = capabilities.get("speakerVolume", {})
        try:
            allowed = int(limit.get("min", 0)) <= volume <= int(limit.get("max", 70))
        except ValueError:
            raise AudioConfigError("invalid speaker volume limits") from None
        if not allowed:
            raise AudioConfigError("speaker volume outside device limits")
        return {**fields, "speakerVolume": str(volume)}

    return profile


def _encode(sample):
    # G.711 mu-law with 16-bit PCM input (bias 132 before segment selection).
    mask = 255 if sample >= 0 else 127
    x = min(32767, abs(sample) + 132)
    segment = min(7, max(0, x.bit_length() - 8))
    return ((segment << 4) | ((x >> (segment + 3)) & 15)) ^ mask


def pcm_to_ulaw(pcm, *, volume=100):
    if len(pcm) != FRAME_BYTES:
        raise ValueError("expected 20 ms Core PCM frame")
    if volume == 0:
        return b"\xff" * WIRE_BYTES
    samples = struct.unpack("<320h", pcm)
    # A two-sample average is a minimal speech downsampler with limited alias rejection.
    mono = ((samples[i] + samples[i+1]) // 2 for i in range(0, 320, 2))
    if volume != 100:
        mono = (int(sample * volume / 100) for sample in mono)
    return bytes(map(_encode, mono))


class Playback:
    """One subscription generation. Drop old frames on reconnect or stop."""

    def __init__(self, get_volume):
        self._volume = get_volume
        self._lock = threading.Lock()
        self._queue = deque()
        self._accepting = True
        self._stats = dict(frames_dropped=0, transport_end=None, buffer_high_water_frames=0,
                           max_queue_wait_ms=0, frames_expired=0)

    def info(self):
        with self._lock:
            return {**self._stats, "buffer_frames": len(self._queue)}

    def offer(self, pcm):
        with self._lock:
            frames = (len(pcm) + FRAME_BYTES - 1) // FRAME_BYTES
            if not self._accepting or len(self._queue) + frames > MAX_QUEUE_FRAMES:
                self._stats["frames_dropped"] += frames
                return
            now = time.monotonic()
            for offset in range(0, len(pcm), FRAME_BYTES):
                frame = pcm[offset:offset + FRAME_BYTES].ljust(FRAME_BYTES, b"\0")
                self._queue.append((now, frame))
            high = self._stats["buffer_high_water_frames"]
            self._stats["buffer_high_water_frames"] = max(high, len(self._queue))

    def _frame(self):
        with self._lock:
            while self._queue:
                queued_at, chunk = self._queue.popleft()
                age = time.monotonic() - queued_at
                if age > MAX_QUEUE_AGE:
                    self._stats["frames_expired"] += 1
                    self._stats["frames_dropped"] += 1
                    continue
                wait = self._stats["max_queue_wait_ms"]
                self._stats["max_queue_wait_ms"] = max(wait, round(age * 1000))
                return pcm_to_ulaw(chunk, volume=self._volume())
        return None

    def run(self, transport, stop, progress):
        with self._lock:
            self._accepting = True

        def frame():
            data = None if stop.is_set() else self._frame()
            progress(data is not None)
            return data if data is not None else b"\xff" * WIRE_BYTES

        try:
            end = transmit(transport, stop, frame)
            with self._lock:
                self._stats["transport_end"] = end
        except requests.exceptions.SSLError as exc:
            if "CERTIFICATE_VERIFY_FAILED" in str(exc):
                raise
            raise AudioStreamEnded("audio output connection ended") from exc
        finally:
            with self._lock:
                self._accepting = False
                if not stop.is_set():
                    self._stats["frames_dropped"] += len(self._queue)
                self._queue.clear()


def transmit(transport, stop, frame):
    with transport.session() as session:
        # Obtain a Digest challenge before streaming the non-replayable body.
        with transport.request(session, "GET", CHANNEL, timeout=CONTROL_TIMEOUT) as response:
            if response.status_code != 200:
                raise AudioDeviceError("audio output authentication rejected")
        if stop.is_set():
            return "cancelled_before_upload"

        prepared = None

        def frames():
            if prepared is None:
                raise AudioDeviceError("audio upload must not buffer during preparation")
            deadline = time.monotonic()
            while not stop.is_set():
                if stop.wait(max(0, deadline - time.monotonic())):
                    break
                yield frame()
                deadline = max(deadline + .02, time.monotonic())
        request = requests.Request("PUT", transport.base + CHANNEL + "/audioData", data=frames(),
                                   headers={"Content-Type": "application/octet-stream",
                                            "Content-Length": "0"})
        prepared = session.prepare_request(request)
        # HM-TD5767T-7/W V5.5.141 build 250821 needs this nonstandard
        # zero-length PUT header on a direct connection. Chunk delimiters
        # become audible. Recheck the wire before upgrading Requests/urllib3.
        if (prepared.headers.pop("Transfer-Encoding", None) != "chunked"
                or prepared.headers.get("Content-Length") != "0" or prepared.body is not request.data):
            raise AudioDeviceError("unsupported streaming upload framing")
        try:
            with session.send(prepared, timeout=STREAM_TIMEOUT, allow_redirects=False, stream=True) as response:
                if response.status_code != 200:
                    raise AudioDeviceError("audio output HTTP " + str(response.status_code))
                if not stop.is_set():
                    raise AudioStreamEnded("audio output ended unexpectedly")
        except (requests.ConnectionError, requests.Timeout):
            if not stop.is_set():
                raise
            # The real device has closed this streaming HTTP request without
            # a final response. This is NOT proof that audio finished playing.
            return "no_final_response_on_requested_stop"
    return "http_200"
