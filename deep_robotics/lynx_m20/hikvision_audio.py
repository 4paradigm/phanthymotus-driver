"""Opt-in HIKMICRO microphone transport and capture lifecycle.

The Driver owns one instance per configured device/channel. No network access
occurs at construction. PCM is the existing Core mono 16 kHz S16_LE contract.
"""
from __future__ import annotations

import ipaddress
from contextlib import contextmanager
from pathlib import PurePosixPath
import ssl
import struct
import threading
import time
import xml.etree.ElementTree as ET

from requests import exceptions as http_errors
from requests.adapters import HTTPAdapter

from audio_common import FRAME_BYTES
from hikvision_client import credentials_from_config


def tls_settings(cfg):
    """Require a per-device TLS name and a mounted trust certificate."""
    ipaddress.IPv4Address(cfg.get("host"))
    name = cfg.get("tls_server_name")
    if (not isinstance(name, str) or not name or len(name) > 253
            or any(c in name for c in "/\\:@?#\r\n")):
        raise ValueError("invalid TLS server name")
    ca_file = cfg.get("tls_ca_file")
    if not ca_file:
        raise ValueError("custom TLS identity requires mounted trust certificate")
    ca = PurePosixPath(ca_file)
    if not ca.is_absolute() or ca.parent != PurePosixPath("/run/secrets/hikvision"):
        raise ValueError("mount TLS trust certificate under /run/secrets/hikvision")
    return name, str(ca_file)


class DeviceTLSAdapter(HTTPAdapter):
    """Verify the mounted device certificate against its certificate CN."""

    def __init__(self, server_name):
        self.server_name = server_name
        self.device_context = ssl.create_default_context()
        # This verified device uses a CN-only certificate. urllib3 otherwise
        # refuses commonName fallback even when an explicit CN is supplied.
        self.device_context.hostname_checks_common_name = True
        super().__init__()

    def build_connection_pool_key_attributes(self, request, verify, cert=None):
        host, options = super().build_connection_pool_key_attributes(request, verify, cert)
        options["server_hostname"] = self.server_name
        options["assert_hostname"] = self.server_name
        options["ssl_context"] = self.device_context
        return host, options

WIRE_BYTES = FRAME_BYTES // 4
CHANNEL = "/ISAPI/System/TwoWayAudio/channels/1"


class AudioStreamEnded(OSError):
    """An established audio stream ended without an explicit stop."""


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


def _name(node):
    return node.tag.rsplit("}", 1)[-1]


def _fields(root):
    return {_name(n): (n.text or "").strip() for n in root}


class HikvisionTransport:
    """Device-specific ISAPI. Credentials are provided only via mounted secret."""

    def __init__(self, config):
        self.config = dict(config)
        self.original = None
        self.control = None
        self.opened = False
        self.cleanup_failures = []

    def _session(self):
        import requests
        from requests.auth import HTTPDigestAuth
        values = credentials_from_config(self.config)
        session = requests.Session()
        session.trust_env = False
        session.auth = HTTPDigestAuth(*values)
        if self.config.get("scheme", "https") == "https":
            name, ca_file = tls_settings(self.config)
            session.verify = str(ca_file)
            host = str(ipaddress.IPv4Address(self.config.get("host")))
            session.mount(f"https://{host}/", DeviceTLSAdapter(name))
        return session

    def _request(self, session, method, path, **kwargs):
        return session.request(method, self.base + path, timeout=(2, 3),
                               allow_redirects=False, **kwargs)

    def _xml(self, method, path, data=None):
        headers = {"Content-Type": "application/xml"} if data is not None else {}
        with self._request(self.control, method, path, data=data, headers=headers, stream=True) as response:
            if response.status_code != 200:
                raise OSError("ISAPI HTTP " + str(response.status_code))
            raw = response.raw.read(65537, decode_content=True)
        if len(raw) > 65536:
            raise ValueError("oversize ISAPI response")
        if b"<!DOCTYPE" in raw.upper() or b"<!ENTITY" in raw.upper():
            raise ValueError("unsupported ISAPI XML declaration")
        root = ET.fromstring(raw)
        if _fields(root).get("statusCode", "1") not in ("0", "1"):
            raise OSError("ISAPI operation rejected")
        return raw, root

    def open(self):
        if self.config.get("exclusive") is not True:
            raise ValueError("exclusive device audio access must be explicitly configured")
        host = ipaddress.IPv4Address(self.config.get("host"))
        scheme = self.config.get("scheme", "https")
        if scheme not in ("http", "https") or (scheme == "http" and self.config.get("allow_http") is not True):
            raise ValueError("HTTP requires explicit allow_http")
        volume = self.config.get("speaker_volume", 50)
        if type(volume) is not int or not 0 <= volume <= 70:
            raise ValueError("speaker_volume must be an integer from 0 to 70")
        self.base = f"{scheme}://{host}"
        if self.original is not None:
            raise RuntimeError("previous audio configuration restoration unresolved")
        self.control = self._session()
        try:
            _, device = self._xml("GET", "/ISAPI/System/deviceInfo")
            if _fields(device).get("model") != "HM-TD5767T-7/W":
                raise ValueError("unexpected HIKMICRO model")
            raw, root = self._xml("GET", CHANNEL)
            original = _fields(root)
            if (_name(root) != "TwoWayAudioChannel" or original.get("enabled") != "false"
                    or original.get("audioCompressionType") != "G.711ulaw"):
                raise ValueError("unexpected audio configuration or busy channel")
            _, caps = self._xml("GET", CHANNEL + "/capabilities")
            target = {"audioInputType": "MicIn", "audioOutputType": "Speaker", "speakerVolume": str(volume)}
            for key, value in list(target.items())[:2]:
                node = next((n for n in caps.iter() if _name(n) == key), None)
                if node is None or value not in node.attrib.get("opt", "").split(","):
                    raise ValueError("device does not advertise required audio mode")
            self.original = raw
            if root.tag.startswith("{"):
                ET.register_namespace("", root.tag.split("}")[0][1:])
            for node in root:
                if _name(node) in target:
                    node.text = target[_name(node)]
            self._xml("PUT", CHANNEL, ET.tostring(root, encoding="utf-8", xml_declaration=True))
            _, check = self._xml("GET", CHANNEL)
            if any(_fields(check).get(k) != v for k, v in target.items()):
                raise OSError("temporary audio configuration readback mismatch")
            # The device may apply the open even if its response is lost.
            self.opened = True
            self._xml("PUT", CHANNEL + "/open", b"")
        except Exception:
            self.close()
            raise

    def close(self):
        """Do not discard the original configuration unless readback confirms it."""
        if self.control is None:
            return
        failures = []
        if self.opened:
            try:
                self._xml("PUT", CHANNEL + "/close", b"")
                self.opened = False
            except Exception:
                failures.append("close")
        if self.original is not None:
            try:
                self._xml("PUT", CHANNEL, self.original)
                _, current = self._xml("GET", CHANNEL)
                if _fields(current) != _fields(ET.fromstring(self.original)):
                    raise OSError("audio configuration restoration not verified")
                self.original = None
            except Exception:
                failures.append("restore")
        self.cleanup_failures = failures
        # Release sockets even on a failed readback. Retain the snapshot for retry.
        self.control.close()
        if failures:
            raise OSError("audio cleanup unconfirmed: " + ", ".join(failures))
        self.control = None

    def receive(self, stop, emit):
        with self._session() as session:
            with self._request(session, "GET", CHANNEL + "/audioData", stream=True) as response:
                if response.status_code != 200 or not response.headers.get("Content-Type", "").lower().startswith(("audio/", "application/octet-stream")):
                    raise OSError("audio input rejected")
                buffer = bytearray()
                for chunk in response.iter_content(chunk_size=WIRE_BYTES):
                    if stop.is_set():
                        return
                    buffer.extend(chunk)
                    while len(buffer) >= WIRE_BYTES and not stop.is_set():
                        emit(bytes(buffer[:WIRE_BYTES]))
                        del buffer[:WIRE_BYTES]
        if not stop.is_set():
            raise AudioStreamEnded("audio input ended unexpectedly")

class AudioSession:
    """One receive lease; fail closed when device cleanup is unconfirmed."""

    def __init__(self, transport):
        self.transport = transport
        self._api = threading.RLock()
        self._lock = threading.RLock()
        self._workers = {}
        self._stats = {"rx": self._initial()}
        self._open = False
        self._closing = False
        self._cleanup_done = threading.Condition(self._lock)
        self._cleanup_error = None

    @staticmethod
    def _initial():
        return {"state": "idle", "frames": 0, "frames_dropped": 0,
                "last_frame_at": None, "last_error": None, "transport_end": None,
                "reconnect_attempts": 0}

    def info(self, direction):
        if direction != "rx":
            raise ValueError("microphone capture only")
        with self._lock:
            return {**self._stats[direction], "backend": "hikvision",
                    "closing": self._closing, "session_open": self._open, "session_error": self._cleanup_error,
                    "cleanup_failures": list(getattr(self.transport, "cleanup_failures", []))}

    @contextmanager
    def _device_io(self):
        # Each caller owns the state lock once. The API lock serializes commands,
        # while a worker performing last-lease cleanup reserves the channel.
        self._lock.release()
        try:
            yield
        finally:
            self._lock.acquire()

    def _close_if_idle(self):
        if self._workers or not self._open or self._closing:
            return
        self._closing = True
        try:
            with self._device_io():
                self.transport.close()
            self._open = False
            self._cleanup_error = None
        except Exception as exc:
            self._cleanup_error = type(exc).__name__
        finally:
            self._closing = False
            self._cleanup_done.notify_all()

    def start(self, direction, emit=None, *, cancelled=None):
        if direction != "rx" or not callable(emit):
            raise ValueError("microphone capture only")
        with self._api, self._lock:
            if cancelled is not None and cancelled.is_set():
                return self.info(direction)
            if self._closing:
                raise RuntimeError("audio cleanup in progress")
            if direction in self._workers:
                return self.info(direction)
            if self._cleanup_error:
                self._close_if_idle()
                if self._cleanup_error:
                    raise RuntimeError("previous audio cleanup unresolved")
            if not self._open:
                try:
                    with self._device_io():
                        self.transport.open()
                    self._open = True
                except Exception:
                    if getattr(self.transport, "original", None) is not None or getattr(self.transport, "opened", False):
                        self._open = True
                        self._cleanup_error = "open_rollback_unconfirmed"
                    raise
            if cancelled is not None and cancelled.is_set():
                self._close_if_idle()
                return self.info(direction)
            self._stats[direction] = self._initial()
            self._stats[direction]["state"] = "starting"
            cancel = threading.Event()
            thread = threading.Thread(target=self._run, args=(cancel, emit),
                                      name="m20-audio-rx", daemon=True)
            self._workers[direction] = (thread, cancel)
            try:
                thread.start()
            except BaseException:
                self._workers.pop(direction)
                self._stats[direction]["state"] = "error"
                self._close_if_idle()
                raise
            return self.info(direction)

    def _run(self, cancel, emit):
        state = self._stats["rx"]

        def receive(data):
            if not cancel.is_set():
                emit(ulaw_to_pcm(data))
                with self._lock:
                    if not cancel.is_set():
                        state["state"] = "running"
                        state["frames"] += 1
                        state["last_frame_at"] = time.time()

        try:
            for attempt in range(3):
                if cancel.is_set():
                    break
                try:
                    end = self.transport.receive(cancel, receive)
                    if not cancel.is_set():
                        raise AudioStreamEnded("audio worker ended unexpectedly")
                    state["transport_end"] = end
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
            state["last_error"] = type(exc).__name__
        finally:
            with self._lock:
                state["state"] = "error" if state["last_error"] else "idle"
                self._workers.pop("rx", None)
                self._close_if_idle()
                if self._cleanup_error:
                    state["state"] = "error"

    def stop(self, direction):
        if direction != "rx":
            raise ValueError("microphone capture only")
        with self._api:
            with self._lock:
                item = self._workers.get(direction)
                if item:
                    item[1].set()
                    self._stats[direction]["state"] = "stopping"
            if item:
                # Allow a connect/read timeout plus scheduling slack before reporting a stuck stream.
                item[0].join(6)
                if item[0].is_alive():
                    with self._lock:
                        self._stats[direction]["state"] = "error"
                        self._stats[direction]["last_error"] = "worker_stop_timeout"
                    return self.info(direction)
            with self._lock:
                if self._closing and not self._cleanup_done.wait_for(lambda: not self._closing, 6):
                    return {**self.info(direction), "state": "error", "last_error": "cleanup_timeout"}
                if self._cleanup_error and item is None:
                    self._close_if_idle()
                if self._cleanup_error:
                    self._stats[direction]["state"] = "error"
                elif direction not in self._workers:
                    self._stats[direction]["state"] = "idle"
                return self.info(direction)
