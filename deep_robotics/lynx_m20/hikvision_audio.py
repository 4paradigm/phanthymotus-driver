"""Opt-in HIKMICRO microphone transport and capture lifecycle.

The Driver owns one instance per configured device/channel. No network access
occurs at construction. PCM is the existing Core mono 16 kHz S16_LE contract.
"""
from __future__ import annotations

import ipaddress
from concurrent.futures import CancelledError
from pathlib import PurePosixPath
import ssl
import struct
import threading
import time
import xml.etree.ElementTree as ET

from requests import exceptions as http_errors
from requests.adapters import HTTPAdapter

from deep_robotics.lynx_m20.audio_common import AudioConfigError, AudioDeviceError, public_error, FRAME_BYTES
from deep_robotics.lynx_m20.hikvision_client import credentials_from_config


def _device_host(cfg):
    host = cfg.get("host")
    try:
        return str(ipaddress.IPv4Address(host if isinstance(host, str) else ""))
    except ValueError:
        raise AudioConfigError("M20_AUDIO_HOST must be a valid device IPv4 address") from None


def tls_settings(cfg):
    """Require a per-device TLS name and a mounted trust certificate."""
    _device_host(cfg)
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


class DeviceTLSAdapter(HTTPAdapter):
    """Verify the device SAN, allowing CN fallback on the current firmware."""

    def __init__(self, server_name):
        self.server_name = server_name
        # Requests loads the mounted CA into this context, without system roots.
        self.device_context = ssl.SSLContext(ssl.PROTOCOL_TLS_CLIENT)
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


class AudioStreamEnded(AudioDeviceError):
    """An established audio stream ended without an explicit stop."""


def _decode(value):
    value = (~value) & 255
    sample = (((value & 15) << 3) + 132) << ((value & 112) >> 4)
    return 132 - sample if value & 128 else sample - 132


def ulaw_to_pcm(data):
    if len(data) != WIRE_BYTES:
        raise AudioConfigError("expected 20 ms G.711 frame")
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
        if not isinstance(self.config.get("credential_file", ""), str):
            raise AudioConfigError("invalid HIKMICRO credential file path")
        try:
            values = credentials_from_config(self.config)
        except (ValueError, OSError):
            raise AudioConfigError("invalid credential file") from None
        name, ca_file = tls_settings(self.config)
        host = self.config["host"]  # validated by tls_settings above
        session = requests.Session()
        session.trust_env = False
        session.auth = HTTPDigestAuth(*values)
        session.verify = ca_file
        session.mount(f"https://{host}/", DeviceTLSAdapter(name))
        return session

    def _request(self, session, method, path, *, timeout=(2, 3), **kwargs):
        return session.request(method, self.base + path, timeout=timeout,
                               allow_redirects=False, **kwargs)

    def _xml(self, method, path, data=None):
        headers = {"Content-Type": "application/xml"} if data is not None else {}
        # Shorter local control budget leaves time to restore and read back.
        with self._request(self.control, method, path, data=data, headers=headers,
                           timeout=(1, 1.5), stream=True) as response:
            if response.status_code != 200:
                raise AudioDeviceError("ISAPI HTTP " + str(response.status_code))
            raw = response.raw.read(65537, decode_content=True)
        if len(raw) > 65536:
            raise AudioConfigError("oversize ISAPI response")
        if b"<!DOCTYPE" in raw.upper() or b"<!ENTITY" in raw.upper():
            raise AudioConfigError("unsupported ISAPI XML declaration")
        root = ET.fromstring(raw)
        status = _fields(root).get("statusCode")
        if (method == "PUT" or status is not None) and status != "1":
            raise AudioDeviceError("ISAPI operation rejected")
        return raw, root

    def open(self, cancelled=None):
        def check_cancelled():
            if cancelled is not None and cancelled.is_set():
                raise CancelledError

        check_cancelled()
        if self.config.get("exclusive") is not True:
            raise AudioConfigError("exclusive device audio access must be explicitly configured")
        host = _device_host(self.config)
        if self.config.get("scheme", "https") != "https":
            raise AudioConfigError("HIKMICRO audio requires HTTPS")
        volume = self.config.get("speaker_volume", 50)
        if type(volume) is not int or not 0 <= volume <= 70:
            raise AudioConfigError("speaker_volume must be an integer from 0 to 70")
        self.base = f"https://{host}"
        if self.opened or self.original is not None:
            raise AudioDeviceError("previous audio configuration restoration unresolved")
        self.control = self._session()
        try:
            _, device = self._xml("GET", "/ISAPI/System/deviceInfo")
            if _fields(device).get("model") != "HM-TD5767T-7/W":
                raise AudioConfigError("unexpected HIKMICRO model")
            check_cancelled()
            raw, root = self._xml("GET", CHANNEL)
            original = _fields(root)
            if (_name(root) != "TwoWayAudioChannel" or original.get("enabled") != "false"
                    or original.get("audioCompressionType") != "G.711ulaw"):
                raise AudioConfigError("unexpected audio configuration or busy channel")
            # A crash can leave the temporary configuration on an idle device.
            # A matching target is not proof of ownership. Never adopt or reset it.
            if (original.get("audioInputType"), original.get("audioOutputType")) != ("LineIn", "LineOut"):
                raise AudioConfigError("unconfirmed channel baseline; check previous session")
            check_cancelled()
            _, caps = self._xml("GET", CHANNEL + "/capabilities")
            target = {"audioInputType": "MicIn", "audioOutputType": "Speaker", "speakerVolume": str(volume)}
            for key, value in list(target.items())[:2]:
                node = next((n for n in caps.iter() if _name(n) == key), None)
                if node is None or value not in node.attrib.get("opt", "").split(","):
                    raise AudioConfigError("device does not advertise required audio mode")
            check_cancelled()
            self.original = raw
            if root.tag.startswith("{"):
                # Keep the camera's default namespace local to this outgoing XML.
                ns = root.tag.split("}", 1)[0] + "}"
                root.set("xmlns", ns[1:-1])
                for element in root.iter():
                    element.tag = element.tag.removeprefix(ns)
            for node in root:
                if _name(node) in target:
                    node.text = target[_name(node)]
            self._xml("PUT", CHANNEL, ET.tostring(root, encoding="utf-8", xml_declaration=True))
            check_cancelled()
            _, check = self._xml("GET", CHANNEL)
            if any(_fields(check).get(k) != v for k, v in target.items()):
                raise AudioDeviceError("temporary audio configuration readback mismatch")
            check_cancelled()
            # The device may apply the open even if its response is lost.
            self.opened = True
            self._xml("PUT", CHANNEL + "/open", b"")
            print("[m20-audio] channel 1 opened", flush=True)
        except Exception as setup_error:
            try:
                self.close()
            except Exception as cleanup_error:
                raise AudioDeviceError(f"audio setup failed ({public_error(setup_error)}), "
                                       "rollback unconfirmed") from cleanup_error
            raise

    def close(self):
        """Do not discard the original configuration unless readback confirms it."""
        if self.control is None:
            if not self.opened and self.original is None:
                self.cleanup_failures = []
                return
            self.control = self._session()
        failures = []
        changed = self.opened or self.original is not None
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
                restored = _fields(current)
                if _name(current) != "TwoWayAudioChannel" or any(
                        restored.get(k) != v for k, v in _fields(ET.fromstring(self.original)).items()):
                    raise AudioDeviceError("audio configuration restoration not verified")
                self.original = None
            except Exception:
                failures.append("restore")
        self.cleanup_failures = failures
        # Release sockets even on a failed readback. Retain the snapshot for retry.
        control, self.control = self.control, None
        control.close()
        if failures:
            print("[m20-audio] unconfirmed operations: " + ", ".join(failures), flush=True)
            raise AudioDeviceError("audio cleanup unconfirmed: " + ", ".join(failures))
        if changed:
            print("[m20-audio] channel 1 released, original profile verified", flush=True)

    def receive(self, stop, emit):
        with self._session() as session:
            with self._request(session, "GET", CHANNEL + "/audioData", stream=True) as response:
                if response.status_code != 200 or not response.headers.get("Content-Type", "").lower().startswith(("audio/", "application/octet-stream")):
                    raise AudioDeviceError("audio input rejected")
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
        # Serialize ownership changes separately from frame delivery and status.
        self._lifecycle = threading.Lock()
        self._lock = threading.RLock()
        self._worker = None
        self._stats = self._initial()
        self._open = False
        self._closing = False
        self._cleanup_error = None

    @staticmethod
    def _initial():
        return {"state": "idle", "frames": 0,
                "last_frame_at": None, "last_error": None,
                "reconnect_attempts": 0}

    def info(self):
        with self._lock:
            return {**self._stats, "backend": "hikvision",
                    "closing": self._closing, "session_open": self._open, "session_error": self._cleanup_error,
                    "cleanup_failures": list(getattr(self.transport, "cleanup_failures", []))}

    def _close_if_idle(self):
        # The lifecycle lock protects the snapshot until readback succeeds.
        with self._lock:
            if self._worker or not self._open:
                return
            self._closing = True
        failure = None
        try:
            self.transport.close()
        except Exception as exc:
            failure = public_error(exc)
        with self._lock:
            self._cleanup_error = failure
            self._open = failure is not None
            self._closing = False

    def start(self, emit, *, cancelled=None, on_failure=None):
        if not callable(emit):
            raise ValueError("capture callback required")
        with self._lock:
            if self._closing:
                raise AudioDeviceError("audio channel closing")
        with self._lifecycle:
            if cancelled is not None and cancelled.is_set():
                return self.info()
            if self._worker:
                return self.info()
            if self._cleanup_error:
                self._close_if_idle()
                if self._cleanup_error:
                    raise AudioDeviceError("previous audio cleanup unresolved")
            cancel = threading.Event()
            # Keep final close and readback alive if the bounded stop returns
            # early during shutdown. The container still has a 30 s grace period.
            thread = threading.Thread(target=self._run, args=(cancel, emit, on_failure),
                                      name="m20-audio-rx", daemon=False)
            try:
                self.transport.open(cancelled)
            except CancelledError:
                # open() has already rolled back any temporary profile.
                return self.info()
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
                return self.info()
            try:
                with self._lock:
                    self._stats = self._initial()
                    self._stats["state"] = "starting"
                    self._worker = (thread, cancel)
                    thread.start()
            except BaseException:
                with self._lock:
                    self._worker = None
                    self._stats["state"] = "error"
                self._close_if_idle()
                raise
            return self.info()

    def _run(self, cancel, emit, on_failure):
        state = self._stats

        def receive(data):
            if not cancel.is_set():
                emit(ulaw_to_pcm(data))
                with self._lock:
                    if not cancel.is_set():
                        state["state"] = "running"
                        state["frames"] += 1
                        state["last_frame_at"] = time.time()

        try:
            # Estimated short dropout budget: two retries after 0.5 s and 1 s.
            for attempt in range(3):
                if cancel.is_set():
                    break
                try:
                    self.transport.receive(cancel, receive)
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
            state["last_error"] = public_error(exc)
        finally:
            with self._lifecycle:
                with self._lock:
                    self._worker = None
                    # The same lifecycle lock guards stop's lookup and cancel.
                    # A worker selected for join can never enter the card hook.
                    notify = on_failure if not cancel.is_set() else None
                    state["state"] = "stopping"
                self._close_if_idle()
                with self._lock:
                    state["state"] = "error" if state["last_error"] or self._cleanup_error else "idle"
            if notify:
                notify()

    def stop(self):
        with self._lifecycle:
            with self._lock:
                item = self._worker
                if item:
                    item[1].set()
                    self._stats["state"] = "stopping"
            if not item:
                if self._cleanup_error:
                    self._close_if_idle()
                with self._lock:
                    self._stats["state"] = "error" if self._cleanup_error else "idle"
                return self.info()
        # Join includes close, restore and readback inside the worker. Estimate
        # 3 s stream I/O + 3 * 2 (Digest) * (1 + 1.5 s) = 18 s of the 30 s
        # grace period. Socket inactivity timeouts are not wall-clock bounds.
        item[0].join(20)
        with self._lock:
            if item[0].is_alive():
                return {**self.info(), "state": "error", "last_error": "worker_stop_timeout"}
            return self.info()
