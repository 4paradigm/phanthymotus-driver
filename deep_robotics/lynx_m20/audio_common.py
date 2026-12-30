"""M20 Pro audio format and Card action completion."""

import ipaddress
import os
import re
import ssl
import struct
import threading
from pathlib import PurePosixPath
from urllib.parse import urlsplit
from uuid import uuid4

from common.snapshot_archive import CompletionGate, acp_notify

FORMAT = "audio/pcm-16k"
MESSAGE_TYPE = "audio_msgs/msg/AudioChunk"
FRAME_BYTES = 640  # 20 ms, mono, signed 16-bit little endian, 16 kHz
WIRE_BYTES = FRAME_BYTES // 4
SYNC_WAIT = 1.5


def _decode(value):
    value = (~value) & 255
    sample = (((value & 15) << 3) + 132) << ((value & 112) >> 4)
    return 132 - sample if value & 128 else sample - 132


def ulaw_to_pcm(data):
    if len(data) != WIRE_BYTES:
        raise ValueError("expected 20 ms G.711 frame")
    samples = [_decode(v) for v in data]
    # Linear interpolation; the final sample is held at the frame boundary.
    output = []
    for i, value in enumerate(samples):
        following = samples[min(i+1, len(samples)-1)]
        output.extend((value, (value + following) // 2))
    return struct.pack("<320h", *output)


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


class AudioConfigError(ValueError):
    """Safe, driver-defined configuration diagnostic."""


class AudioDeviceError(OSError):
    """Safe, driver-defined ISAPI diagnostic."""


def public_error(exc):
    # Network/library errors may contain credentials, paths, URLs or raw XML.
    return str(exc) if isinstance(exc, (AudioConfigError, AudioDeviceError)) else type(exc).__name__


def _audio_options(section, prefix, *keys):
    # Keep opt-in independent of other optional payloads. Only override the
    # allowed fields, never a credential path, TLS policy or volume limit.
    if not isinstance(section, dict):
        return None
    options = dict(section)
    for key in keys:
        value = os.environ.get(f"M20_{prefix.upper()}_{key.upper()}")
        if value is not None:
            value = value.strip()
            if key == "speaker_volume":
                # Reject malformed values at open, never fall back to a louder default.
                options[key] = int(value) if value.isascii() and value.isdecimal() and len(value) <= 2 else None
            else:
                options[key] = value.lower() == "true" if key in ("exclusive", "enabled") else value
    return options


def card_enabled(config, name):
    cfg = _audio_options(config.get(name, {}), name, "enabled")
    return bool(cfg) and cfg.get("enabled") is True


def device_config(config):
    audio = config.get("audio")
    if not isinstance(audio, dict) or audio.get("backend") != "hikvision":
        return None
    return _audio_options(audio.get("hikvision"), "audio", "exclusive", "host",
                          "tls_server_name", "baseline_sha256", "speaker_volume")


def valid_audio_topic(topic):
    return isinstance(topic, str) and re.fullmatch(r"(?:/[A-Za-z_][A-Za-z0-9_]*)+", topic) is not None


def device_host(cfg):
    host = cfg.get("host")
    try:
        return str(ipaddress.IPv4Address(host if isinstance(host, str) else ""))
    except ValueError:
        raise AudioConfigError("M20_AUDIO_HOST must be a valid device IPv4 address") from None


def tls_settings(cfg):
    """Require a per-device TLS name and a mounted trust certificate."""
    device_host(cfg)
    name = cfg.get("tls_server_name")
    if (not isinstance(name, str) or not name or len(name) > 253
            or any(c in name for c in "/\\:@?#\r\n")):
        raise AudioConfigError("invalid TLS server name")
    ca_file = cfg.get("tls_ca_file")
    if not isinstance(ca_file, str) or not ca_file:
        raise AudioConfigError("custom TLS identity requires mounted trust certificate")
    ca = PurePosixPath(ca_file)
    if not ca.is_absolute() or ca.parent != PurePosixPath("/run/secrets/hikvision"):
        raise AudioConfigError("mount TLS trust certificate under /run/secrets/hikvision")
    return name, str(ca_file)


def _callback_error():
    # Core auth.py admits driver completions only from this host. A valid
    # certificate cannot authorize a remote /api/acp/complete request.
    try:
        core = urlsplit(os.environ.get("AGENT_CORE_URL", "https://localhost:15678"))
        if (core.hostname not in ("localhost", "127.0.0.1", "::1") or core.scheme not in ("http", "https")
                or core.port == 0 or core.username is not None or core.path.strip("/") or core.query or core.fragment):
            return "audio completion requires a local Agent Core URL"
        ca = os.environ.get("AGENT_CORE_CA_CERT", "").strip()
        if core.scheme == "https" and ca:
            ssl.create_default_context(cafile=ca)
    except ValueError:
        return "invalid Agent Core URL"
    except OSError:
        return "Core callback CA unavailable"
    return None


class AudioActionId(str):
    """DriverBundle broadcasts marks. An AdmittedAction would also reach RecordingSlot."""
    __slots__ = ()
    response_mark = "m20_audio_admitted"


class AudioActions:
    """Keep fast transitions synchronous. Hand slow device operations to Core ACP."""

    PREFIX = ""

    def __init__(self, audio):
        if not self.PREFIX:
            raise TypeError("audio card requires a tool prefix")
        self.audio = audio
        self.error = None
        self.config_error = None if audio is not None else "audio transport unavailable; check Driver dependencies"
        self.lock = threading.RLock()
        self._start_intent_lock = threading.Lock()
        self._start_cancel = threading.Event()
        self._shutdown_events = (self._start_cancel,)
        self._driver_stopped = threading.Event()
        self._pending = set()
        self._gate = CompletionGate()
        self._last_completion = None

    def share_shutdown(self, peer):
        # stop_all() visits one card at a time. Wake both pending starts before
        # waiting for either card lock. MCP stop only cancels its own direction.
        self._driver_stopped = peer._driver_stopped
        self._shutdown_events = peer._shutdown_events = (self._start_cancel, peer._start_cancel)

    def _shutdown(self):
        with self._start_intent_lock:
            self._driver_stopped.set()
            for event in self._shutdown_events:
                event.set()
        if self.audio is not None and len(self._shutdown_events) > 1:
            self.audio.cancel_streams()

    def start(self):
        # Re-enable admission only. No device operation until explicit start.
        self._driver_stopped.clear()

    def response_sent(self, action_id):
        if isinstance(action_id, AudioActionId):
            self._gate.release(action_id)

    def dispatch(self, action, args):
        if self.config_error:
            # This card cannot have acquired a stream. Keep info diagnostic.
            return {"state": "idle"} if action == "stop" else {"state": "error", "error": self.config_error}
        with self._start_intent_lock:
            if action in ("info", self.PREFIX) or (action == "stop" and "stop" in self._pending):
                result = self._info()
                if self._last_completion:
                    result["last_completion"] = dict(self._last_completion)
                if self._pending:
                    result["state"] = "stopping" if "stop" in self._pending else "starting"
                return result
            if action not in ("start", "stop"):
                return {"state": "error", "error": "unsupported audio action"}
            if "stop" in self._pending or action in self._pending:
                return {"state": "error", "error": "audio transition in progress"}
            if action == "start":
                # The handler may already hold the bundle when stop_all runs.
                self._start_cancel.clear()
                if self._driver_stopped.is_set():
                    return {"state": "error", "error": "Driver is stopping"}
            else:
                self._start_cancel.set()
                if "start" not in self._pending:
                    self.audio.request_cleanup_retry()
            cancel = self._start_cancel
            self._pending.add(action)

        done = threading.Event()
        action_id = AudioActionId(f"{self.PREFIX}_{action}_{uuid4().hex}")
        result = {}
        deferred = False

        def run():
            # Stop never waits for CA parsing. Delivery itself always uses acp_notify.
            check_on_send = action == "stop" or cancel.is_set()
            error = None
            try:
                if not check_on_send:
                    error = _callback_error()
                with self.lock:
                    if action == "stop":
                        result.update(self.stop(cancel_pending=False))
                    elif cancel.is_set():
                        result.update(self._info())
                    elif error:
                        result.update(state="error", error=error)
                    else:
                        result.update(self._start_action(args, cancel))
            except Exception as exc:
                result.update(state="error", error=public_error(exc))
            with self._start_intent_lock:
                cancelled = action == "start" and cancel.is_set()
                self._pending.remove(action)
                send_completion = deferred
                done.set()
            if send_completion:
                self._gate.wait(action_id, 5)
                status = "error" if result.get("state") == "error" else "completed"
                if cancelled and status == "completed":
                    status = "cancelled"
                if check_on_send:
                    error = _callback_error()
                delivered = not error and acp_notify(
                    action_id, status, result, self.PREFIX, retries=2, verify_hostname=True)
                with self._start_intent_lock:
                    self._last_completion = {"action_id": str(action_id), "status": status, "delivered": delivered}

        try:
            threading.Thread(target=run, name=action_id, daemon=True).start()
        except RuntimeError:
            with self._start_intent_lock:
                self._pending.remove(action)
            return {"state": "error", "error": "audio action worker unavailable"}
        done.wait(SYNC_WAIT)
        with self._start_intent_lock:
            if done.is_set():
                return result
            self._gate.open(action_id)
            deferred = True
            return {"state": "starting" if action == "start" else "stopping", "action_id": action_id}
