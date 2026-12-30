"""HIKMICRO channel 1 transport. Construction does no I/O."""

from concurrent.futures import CancelledError
from contextlib import contextmanager
import hashlib
import json
import os
import ssl
import stat
import xml.etree.ElementTree as ET

import requests
from requests.adapters import HTTPAdapter
from urllib3.util import Timeout

from deep_robotics.lynx_m20.audio_common import (
    AudioConfigError, AudioDeviceError, device_host, public_error, tls_settings,
)
from deep_robotics.lynx_m20.hikvision_client import credentials_from_config


@contextmanager
def _mounted_file(path):
    """Only read the regular file checked in the operator-owned read-only mount."""
    entry = os.lstat(path)
    if not stat.S_ISREG(entry.st_mode):
        raise AudioConfigError("expected a mounted regular file")

    def opener(name, flags):
        # The Linux image also refuses links or a blocking FIFO at open time.
        return os.open(name, flags | getattr(os, "O_NOFOLLOW", 0) | getattr(os, "O_NONBLOCK", 0))

    with open(path, "rb", opener=opener) as stream:
        opened = os.fstat(stream.fileno())
        if not stat.S_ISREG(opened.st_mode) or not os.path.samestat(entry, opened):
            raise AudioConfigError("mounted file changed during open")
        yield stream


class DeviceTLSAdapter(HTTPAdapter):
    """Verify the device SAN, allowing CN fallback on the current firmware."""

    def __init__(self, server_name, ca_file):
        self.server_name = server_name
        self.device_context = ssl.SSLContext(ssl.PROTOCOL_TLS_CLIENT)
        # Load from the verified descriptor. Requests must never reopen the path.
        try:
            with _mounted_file(ca_file) as stream:
                pem = stream.read(1024 * 1024 + 1)
            if len(pem) > 1024 * 1024:
                raise ValueError("oversized PEM")
            self.device_context.load_verify_locations(cadata=pem.decode("ascii"))
        except (ValueError, OSError):
            raise AudioConfigError("invalid mounted device certificate") from None
        # Temporary exception for this firmware's CN-only certificate.
        # Retire on a matching SAN and retest per acceptance/hikvision-audio.md.
        self.device_context.hostname_checks_common_name = True
        super().__init__()

    def cert_verify(self, conn, url, verify, cert):
        # The base method would add the system CA bundle to our private trust store.
        if verify is not True or cert is not None:
            raise AudioConfigError("device TLS policy cannot be overridden")
        conn.cert_reqs = "CERT_REQUIRED"

    def build_connection_pool_key_attributes(self, request, verify, cert=None):
        host, options = super().build_connection_pool_key_attributes(request, verify, cert)
        options["server_hostname"] = self.server_name
        options["assert_hostname"] = self.server_name
        options["ssl_context"] = self.device_context
        return host, options


CHANNEL = "/ISAPI/System/TwoWayAudio/channels/1"
CONTROL_TIMEOUT = Timeout(total=2, connect=1, read=1.5)
# Keep both cleanup attempts inside the normal M20 stop window. The observed
# complete close, restore and readback took under 0.4 s on this local link.
CLEANUP_TIMEOUT = Timeout(total=0.75)
STREAM_TIMEOUT = (1, 2)  # Do not count stream duration against the final response.


class AudioStreamEnded(AudioDeviceError):
    """An established audio stream ended without an explicit stop."""


def _name(node):
    return node.tag.rsplit("}", 1)[-1]


def _fields(root):
    return {_name(n): (n.text or "").strip() for n in root}


def _matches_profile(root, expected):
    return _name(root) == "TwoWayAudioChannel" and len(root) == len(expected) and _fields(root) == expected


def mode_fields(original, capabilities, key, mode):
    if not original.get(key) or mode not in capabilities.get(key, {}).get("opt", "").split(","):
        raise AudioConfigError("device does not advertise required audio mode")
    return {key: mode}


class HikvisionTransport:
    """Device-specific ISAPI. Credentials are provided only via mounted secret."""

    def __init__(self, config, profiles):
        self.config = dict(config)
        self.profiles = dict(profiles)
        self.original = None
        self._temporary = None
        self.control = None
        self.opened = False
        self.cleanup_failures = []

    def session(self):
        if not isinstance(self.config.get("credential_file", ""), str):
            raise AudioConfigError("invalid HIKMICRO credential file path")
        try:
            values = credentials_from_config(self.config, open_secret=_mounted_file)
        except (FileNotFoundError, PermissionError):
            raise AudioConfigError("missing or unreadable HIKMICRO credential mount") from None
        except (ValueError, OSError):
            raise AudioConfigError("invalid credential file") from None
        name, ca_file = tls_settings(self.config)
        host = self.config["host"]  # validated by tls_settings above
        adapter = DeviceTLSAdapter(name, ca_file)
        session = requests.Session()
        session.trust_env = False
        session.auth = requests.auth.HTTPDigestAuth(*values)
        session.mount(f"https://{host}/", adapter)
        return session

    def request(self, session, method, path, *, timeout=STREAM_TIMEOUT, **kwargs):
        return session.request(method, self.base + path, timeout=timeout,
                               allow_redirects=False, **kwargs)

    def _xml(self, method, path, data=None, *, timeout=CONTROL_TIMEOUT):
        headers = {"Content-Type": "application/xml"} if data is not None else {}
        with self.request(self.control, method, path, data=data, headers=headers,
                           timeout=timeout, stream=True) as response:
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
        if not self.profiles:
            raise AudioConfigError("no audio direction enabled")
        if self.config.get("exclusive") is not True:
            raise AudioConfigError("exclusive device audio access must be explicitly configured")
        host = device_host(self.config)
        if self.config.get("scheme", "https") != "https":
            raise AudioConfigError("HIKMICRO audio requires HTTPS")
        self.base = f"https://{host}"
        if self.opened or self.original is not None:
            raise AudioDeviceError("previous audio configuration restoration unresolved")
        self.control = self.session()
        try:
            check_cancelled()
            _, device = self._xml("GET", "/ISAPI/System/deviceInfo")
            if _fields(device).get("model") != "HM-TD5767T-7/W":
                raise AudioConfigError("unexpected HIKMICRO model")
            check_cancelled()
            raw, root = self._xml("GET", CHANNEL)
            original = _fields(root)
            if (not _matches_profile(root, original) or original.get("enabled") != "false"
                    or original.get("audioCompressionType") != "G.711ulaw"):
                raise AudioConfigError("unexpected audio configuration or busy channel")
            # A crash can leave the temporary profile on an idle channel.
            # Never learn a new baseline from the device at startup.
            modes = original.get("audioInputType"), original.get("audioOutputType")
            if "baseline_sha256" in self.config:
                digest = hashlib.sha256(json.dumps(original, sort_keys=True).encode()).hexdigest()
                if not all(modes) or digest != self.config["baseline_sha256"]:
                    raise AudioConfigError("approved channel baseline mismatch")
            elif modes != ("LineIn", "LineOut"):
                raise AudioConfigError("unconfirmed channel baseline; check previous session")
            check_cancelled()
            _, caps = self._xml("GET", CHANNEL + "/capabilities")
            # Prepare only registered directions, once, before either stream.
            capabilities = {_name(n): n.attrib for n in caps.iter()}
            target = {k: v for profile in self.profiles.values() for k, v in profile(original, capabilities).items()}
            check_cancelled()
            self.original = raw
            self._temporary = None if target.items() <= original.items() else original | target
            if self._temporary is not None:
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
                if not _matches_profile(check, self._temporary):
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

    def _restore(self):
        # A PUT may have succeeded despite a lost response. Never overwrite a
        # profile we do not own, including on rollback of a failed open.
        expected = _fields(ET.fromstring(self.original))
        _, current = self._xml("GET", CHANNEL, timeout=CLEANUP_TIMEOUT)
        if _matches_profile(current, expected):
            return
        if self._temporary is None or not _matches_profile(current, self._temporary):
            raise AudioDeviceError("unexpected profile during audio restore")
        self._xml("PUT", CHANNEL, self.original, timeout=CLEANUP_TIMEOUT)
        _, current = self._xml("GET", CHANNEL, timeout=CLEANUP_TIMEOUT)
        if not _matches_profile(current, expected):
            raise AudioDeviceError("audio configuration restoration not verified")

    def close(self):
        """Retain the snapshot until both close and independent readback succeed."""
        if self.control is None:
            if not self.opened and self.original is None:
                return
            self.control = self.session()
        failures = []
        if self.opened:
            try:
                self._xml("PUT", CHANNEL + "/close", b"", timeout=CLEANUP_TIMEOUT)
                self.opened = False
            except Exception:
                failures.append("close")
        if self.original is not None:
            try:
                self._restore()
            except Exception:
                failures.append("restore")
        self.cleanup_failures = failures
        # Release sockets even on a failed readback. Retain the snapshot for retry.
        control, self.control = self.control, None
        control.close()
        if failures:
            print("[m20-audio] unconfirmed operations: " + ", ".join(failures), flush=True)
            raise AudioDeviceError("audio cleanup unconfirmed: " + ", ".join(failures))
        if self.original is not None:
            self.original = self._temporary = None
            print("[m20-audio] channel 1 released, original profile verified", flush=True)
