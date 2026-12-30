"""HIKMICRO speaker output. Bounded PCM buffering and G.711 mu-law encoding."""

from collections import deque
import os
import struct
import threading
import time

import requests

from deep_robotics.lynx_m20.audio_common import AudioConfigError, AudioDeviceError, FORMAT, FRAME_BYTES, WIRE_BYTES
from deep_robotics.lynx_m20.hikvision_audio import (
    AudioStreamEnded, CHANNEL, CONTROL_TIMEOUT, STREAM_TIMEOUT, mode_fields,
)

# Both labels carry signed mono PCM. The TTS end marker delimits utterances.
_PCM_FORMATS = (FORMAT, "pcm_16k_16bit_mono")
AUDIO_EOF_MAGIC = b"\x01\x00\xff\xff" * 2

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
    segment = x.bit_length() - 8  # 132..32767 maps to segments 0..7.
    return ((segment << 4) | ((x >> (segment + 3)) & 15)) ^ mask


def pcm_to_ulaw(pcm, *, volume=100):
    if len(pcm) != FRAME_BYTES:
        raise ValueError("expected 20 ms Core PCM frame")
    if volume == 0:
        return b"\xff" * WIRE_BYTES
    # Decimate 16 kHz mono to 8 kHz by averaging adjacent samples (limited alias rejection).
    decimated = ((first + second) // 2 for first, second in struct.iter_unpack("<hh", pcm))
    if volume != 100:
        decimated = (int(sample * volume / 100) for sample in decimated)
    return bytes(map(_encode, decimated))


class Playback:
    """One subscription generation. Drop old frames on reconnect or stop."""

    def __init__(self, volume=100):
        self._lock = threading.Lock()
        self._queue = deque()
        self._accepting = True
        self._stats = dict(volume=volume, chunks_rejected=0, frames_dropped=0, transport_end=None,
                           buffer_high_water_frames=0, max_queue_wait_ms=0, frames_expired=0)

    def info(self):
        with self._lock:
            return {**self._stats, "buffer_frames": len(self._queue)}

    def set_volume(self, value):
        with self._lock:
            self._stats["volume"] = value

    def _expire(self, now):
        while self._queue and now - self._queue[0][0] > MAX_QUEUE_AGE:
            self._queue.popleft()
            self._stats["frames_expired"] += 1
            self._stats["frames_dropped"] += 1

    def offer(self, pcm, fmt=FORMAT):
        # The last queue slot may be partial. It counts toward both limits and
        # keeps the timestamp of its first sample, including across callbacks.
        with self._lock:
            if fmt not in _PCM_FORMATS or not pcm or len(pcm) % 2 or len(pcm) > 6400:
                self._stats["chunks_rejected"] += 1
                return
            now = time.monotonic()
            self._expire(now)
            stamp, last = self._queue[-1] if self._queue else (now, b"")
            room = FRAME_BYTES - len(last) if last else 0
            if pcm == AUDIO_EOF_MAGIC:
                if room:
                    self._queue[-1] = stamp, last.ljust(FRAME_BYTES, b"\0")
                return
            capacity = (MAX_QUEUE_FRAMES - len(self._queue)) * FRAME_BYTES + room
            if not self._accepting or len(pcm) > capacity:
                self._stats["frames_dropped"] += (len(pcm) + FRAME_BYTES - 1) // FRAME_BYTES
                return
            if room:
                self._queue[-1] = stamp, last + pcm[:room]
            for offset in range(room, len(pcm), FRAME_BYTES):
                self._queue.append((now, pcm[offset:offset + FRAME_BYTES]))
            high = self._stats["buffer_high_water_frames"]
            self._stats["buffer_high_water_frames"] = max(high, len(self._queue))

    def _frame(self):
        with self._lock:
            now = time.monotonic()
            self._expire(now)
            if not self._queue or len(self._queue[0][1]) < FRAME_BYTES:
                return None
            queued_at, chunk = self._queue.popleft()
            wait = self._stats["max_queue_wait_ms"]
            self._stats["max_queue_wait_ms"] = max(wait, round((now - queued_at) * 1000))
            volume = self._stats["volume"]
        return pcm_to_ulaw(chunk, volume=volume)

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
            while not stop.wait(max(0, deadline - time.monotonic())):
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
