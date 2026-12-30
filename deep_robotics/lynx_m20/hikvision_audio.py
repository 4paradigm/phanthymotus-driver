"""One HIKMICRO playback session per channel. Construction does no I/O."""

import queue
from concurrent.futures import CancelledError
import hashlib
import json
import ssl
import threading
import time
import xml.etree.ElementTree as ET

import requests
from requests import exceptions as http_errors
from requests.adapters import HTTPAdapter
from urllib3.util import Timeout

from deep_robotics.lynx_m20.audio_common import (
    AudioConfigError, AudioDeviceError, device_host, public_error, tls_settings,
    FRAME_BYTES, WIRE_BYTES, pcm_to_ulaw,
)
from deep_robotics.lynx_m20.hikvision_client import credentials_from_config


class DeviceTLSAdapter(HTTPAdapter):
    """Verify the device SAN, allowing CN fallback on the current firmware."""

    def __init__(self, server_name):
        self.server_name = server_name
        # Requests loads the mounted CA into this context, without system roots.
        self.device_context = ssl.SSLContext(ssl.PROTOCOL_TLS_CLIENT)
        # Temporary exception for this firmware's CN-only certificate.
        # Remove this fallback once the device certificate has a SAN.
        self.device_context.hostname_checks_common_name = True
        super().__init__()

    def build_connection_pool_key_attributes(self, request, verify, cert=None):
        host, options = super().build_connection_pool_key_attributes(request, verify, cert)
        options["server_hostname"] = self.server_name
        options["assert_hostname"] = self.server_name
        options["ssl_context"] = self.device_context
        return host, options

# Estimated playback budget: five initial 100 ms TTS chunks plus 300 ms
# scheduling margin. Confirm on the target before tuning queue depth or age.
MAX_QUEUE_FRAMES = 40
MAX_QUEUE_AGE = MAX_QUEUE_FRAMES * 0.02  # One queue of 20 ms frames.
CHANNEL = "/ISAPI/System/TwoWayAudio/channels/1"
CONTROL_TIMEOUT = Timeout(total=2, connect=1, read=1.5)
WORKER_JOIN_TIMEOUT = 20
STREAM_TIMEOUT = (1, 2)  # Do not count stream duration against the final response.


class AudioStreamEnded(AudioDeviceError):
    """An established audio stream ended without an explicit stop."""


def _name(node):
    return node.tag.rsplit("}", 1)[-1]


def _fields(root):
    return {_name(n): (n.text or "").strip() for n in root}


def _matches_profile(root, expected):
    return _name(root) == "TwoWayAudioChannel" and expected.items() <= _fields(root).items()


class HikvisionTransport:
    """Device-specific ISAPI. Credentials are provided only via mounted secret."""

    def __init__(self, config):
        self.config = dict(config)
        self.original = None
        self._profile_unchanged = False
        self._restore_written = False
        self.control = None
        self.opened = False
        self.cleanup_failures = []

    def _session(self):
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
        session.auth = requests.auth.HTTPDigestAuth(*values)
        session.verify = ca_file
        session.mount(f"https://{host}/", DeviceTLSAdapter(name))
        return session

    def _request(self, session, method, path, *, timeout=STREAM_TIMEOUT, **kwargs):
        return session.request(method, self.base + path, timeout=timeout,
                               allow_redirects=False, **kwargs)

    def _xml(self, method, path, data=None):
        headers = {"Content-Type": "application/xml"} if data is not None else {}
        with self._request(self.control, method, path, data=data, headers=headers,
                           timeout=CONTROL_TIMEOUT, stream=True) as response:
            if response.status_code != 200:
                raise AudioDeviceError("ISAPI HTTP " + str(response.status_code))
            raw = response.raw.read(65537, decode_content=True)
        if len(raw) > 65536:
            raise AudioConfigError("oversize ISAPI response")
        if b"<!DOCTYPE" in raw.upper() or b"<!ENTITY" in raw.upper():
            raise AudioConfigError("unsupported ISAPI XML declaration")
        root = ET.fromstring(raw)
        fields = _fields(root)
        # This firmware returns a session ID instead of ResponseStatus for /open.
        if method == "PUT" and path == CHANNEL + "/open" and _name(root) == "TwoWayAudioSession":
            if len(root) != 1 or not fields.get("sessionId"):
                raise AudioDeviceError("invalid audio session response")
        elif (method == "PUT" or "statusCode" in fields) and fields.get("statusCode") != "1":
            raise AudioDeviceError("ISAPI operation rejected")
        return raw, root

    def open(self, cancelled=None):
        def check_cancelled():
            if cancelled is not None and cancelled.is_set():
                raise CancelledError

        check_cancelled()
        if self.config.get("exclusive") is not True:
            raise AudioConfigError("exclusive device audio access must be explicitly configured")
        host = device_host(self.config)
        if self.config.get("scheme", "https") != "https":
            raise AudioConfigError("HIKMICRO audio requires HTTPS")
        volume = self.config.get("speaker_volume", 50)
        if type(volume) is not int or not 0 <= volume <= 70:
            raise AudioConfigError("speaker_volume (M20_AUDIO_SPEAKER_VOLUME) must be an integer from 0 to 70")
        self.base = f"https://{host}"
        if self.opened or self.original is not None:
            raise AudioDeviceError("previous audio configuration restoration unresolved")
        self.control = self._session()
        try:
            check_cancelled()
            _, device = self._xml("GET", "/ISAPI/System/deviceInfo")
            if _fields(device).get("model") != "HM-TD5767T-7/W":
                raise AudioConfigError("unexpected HIKMICRO model")
            check_cancelled()
            raw, root = self._xml("GET", CHANNEL)
            original = _fields(root)
            if (_name(root) != "TwoWayAudioChannel" or original.get("enabled") != "false"
                    or original.get("audioCompressionType") != "G.711ulaw"):
                raise AudioConfigError("unexpected audio configuration or busy channel")
            # A crash can leave the temporary profile on an idle channel.
            # Never learn a new baseline from the device at startup.
            modes = original.get("audioInputType"), original.get("audioOutputType")
            if "baseline_sha256" in self.config:
                digest = hashlib.sha256(json.dumps(original, sort_keys=True).encode()).hexdigest()
                if not all(modes) or len(original) != len(root) or digest != self.config["baseline_sha256"]:
                    raise AudioConfigError("approved channel baseline mismatch")
            elif modes != ("LineIn", "LineOut"):
                raise AudioConfigError("unconfirmed channel baseline; check previous session")
            check_cancelled()
            _, caps = self._xml("GET", CHANNEL + "/capabilities")
            target = {"audioOutputType": "Speaker"}
            for key, value in target.items():
                node = next((n for n in caps.iter() if _name(n) == key), None)
                if node is None or value not in node.attrib.get("opt", "").split(","):
                    raise AudioConfigError("device does not advertise required audio mode")
            if not original.get("speakerVolume"):
                raise AudioConfigError("missing original speaker volume")
            limit = next((n for n in caps.iter() if _name(n) == "speakerVolume"), None)
            if limit is not None:
                try:
                    allowed = int(limit.get("min", 0)) <= volume <= int(limit.get("max", 70))
                except ValueError:
                    raise AudioConfigError("invalid speaker volume limits") from None
                if not allowed:
                    raise AudioConfigError("speaker volume outside device limits")
            target["speakerVolume"] = str(volume)
            check_cancelled()
            self.original = raw
            self._profile_unchanged = target.items() <= original.items()
            if not self._profile_unchanged:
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
                if not _matches_profile(check, original | target):
                    raise AudioDeviceError("temporary audio configuration readback mismatch")
            check_cancelled()
            # The device may apply the open even if its response is lost.
            self.opened = True
            self._xml("PUT", CHANNEL + "/open", b"")
            check_cancelled()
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
                # A lost readback must not replay an acknowledged profile write.
                if not self._profile_unchanged and not self._restore_written:
                    self._xml("PUT", CHANNEL, self.original)
                    self._restore_written = True
                _, current = self._xml("GET", CHANNEL)
                self._restore_written = False
                if not _matches_profile(current, _fields(ET.fromstring(self.original))):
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

    def transmit(self, stop, frame):
        with self._session() as session:
            # Obtain a Digest challenge before streaming the non-replayable body.
            with self._request(session, "GET", CHANNEL, timeout=CONTROL_TIMEOUT) as response:
                if response.status_code != 200:
                    raise AudioDeviceError("audio output authentication rejected")
            if stop.is_set():
                return "cancelled_before_upload"

            def frames():
                deadline = time.monotonic()
                while not stop.is_set():
                    if stop.wait(max(0, deadline - time.monotonic())):
                        break
                    yield frame()
                    deadline = max(deadline + .02, time.monotonic())
            request = requests.Request("PUT", self.base + CHANNEL + "/audioData", data=frames(),
                                       headers={"Content-Type": "application/octet-stream",
                                                "Content-Length": "0"})
            prepared = session.prepare_request(request)
            # HM-TD5767T-7/W V5.5.141 build 250821 needs this nonstandard
            # zero-length PUT header on a direct connection. Chunk delimiters
            # become audible. Recheck the wire before upgrading Requests/urllib3.
            prepared.headers.pop("Transfer-Encoding", None)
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


class AudioSession:
    """Single owner of the playback session; fail closed on cleanup errors."""

    def __init__(self, transport):
        self.transport = transport
        # Serialize ownership changes separately from frame delivery and status.
        self._lifecycle = threading.Lock()
        self._lock = threading.RLock()
        self._worker = None
        self._stats = self._initial()
        self._tx_volume = 100
        self._open = False
        self._closing = False
        self._cleanup_error = None
        self._cleanup_retried = False

    @staticmethod
    def _initial():
        return {"state": "idle", "frames": 0, "frames_dropped": 0,
                "last_frame_at": None, "last_error": None, "transport_end": None,
                "buffer_frames": 0, "buffer_high_water_frames": 0,
                "max_queue_wait_ms": 0, "frames_expired": 0,
                "reconnect_attempts": 0}

    def info(self):
        with self._lock:
            return {**self._stats, "backend": "hikvision",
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
            if self._worker or not self._open:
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

    def start(self, *, cancelled=None, on_failure=None):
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
            pending = queue.Queue(maxsize=MAX_QUEUE_FRAMES)
            # Keep final close and readback alive if the bounded stop returns
            # early during shutdown. See the service stop grace period.
            thread = threading.Thread(target=self._run,
                                      args=(cancel, pending, on_failure),
                                      name="m20-audio-tx", daemon=False)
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
                    self._worker = (thread, cancel, pending)
                    thread.start()
            except BaseException:
                with self._lock:
                    self._worker = None
                    self._stats["state"] = "error"
                self._close_if_idle()
                raise
            return self.info()

    def _run(self, cancel, pending, on_failure):
        state = self._stats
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
                    end = self.transport.transmit(cancel, frame)
                    if not cancel.is_set():
                        raise AudioStreamEnded("audio worker ended unexpectedly")
                    with self._lock:
                        state["transport_end"] = end
                    break
                except (AudioStreamEnded, http_errors.ConnectionError, http_errors.Timeout,
                        http_errors.ChunkedEncodingError) as exc:
                    if isinstance(exc, http_errors.SSLError) and "CERTIFICATE_VERIFY_FAILED" in str(exc):
                        raise
                    # The device may close an established TX stream without a reply.
                    if cancel.is_set():
                        break
                    if attempt == 2:
                        raise
                    with self._lock:
                        state["state"] = "reconnecting"
                        state["reconnect_attempts"] += 1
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
                    self._worker = None
                    # The same lifecycle lock guards stop's lookup and cancel.
                    # A worker selected for join can never enter the card hook.
                    notify = on_failure if not cancel.is_set() else None
                    state["last_error"] = failure
                    state["state"] = "stopping"
                    state["buffer_frames"] = 0
                self._close_if_idle()
                with self._lock:
                    state["state"] = "error" if state["last_error"] or self._cleanup_error else "idle"
            if notify:
                notify()

    def offer(self, pcm):
        """Queue a PCM chunk validated by the speaker subscription."""
        with self._lock:
            item = self._worker
            if not item or item[1].is_set():
                return False
            state = self._stats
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

    def stop(self):
        with self._lifecycle:
            with self._lock:
                item = self._worker
                if item:
                    item[1].set()
                    self._stats["state"] = "stopping"
            if not item:
                if self._cleanup_error:
                    self._close_if_idle(retry=True)
                with self._lock:
                    self._stats["state"] = "error" if self._cleanup_error else "idle"
                return self.info()
        # Stream exit, close, restore and readback with Digest: 2 * (3 + 3 * 2) = 18 s.
        # This only estimates socket inactivity, not a wall-clock bound.
        item[0].join(WORKER_JOIN_TIMEOUT)
        with self._lock:
            if item[0].is_alive():
                return {**self.info(), "state": "error", "last_error": "worker_stop_timeout"}
            return self.info()
