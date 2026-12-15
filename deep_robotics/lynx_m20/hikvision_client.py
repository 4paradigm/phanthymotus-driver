"""Bounded Hikvision ISAPI requests using explicit host and mounted secrets."""
import http.client
import ipaddress
import json
import math
import socket
import ssl
import urllib.request
from pathlib import Path, PurePosixPath
from xml.etree import ElementTree as ET


def positive_id(v):
    if type(v) is not int or not 1 <= v <= 65535:
        raise ValueError("explicit positive channel/rule ID required")
    return v


def credentials_from_config(cfg):
    """One bounded Secret contract for video, ISAPI and TwoWayAudio."""
    secret = PurePosixPath(cfg.get("credential_file") or "/run/secrets/m20_hikvision.json")
    if not secret.is_absolute() or secret.parent != PurePosixPath("/run/secrets"):
        raise ValueError("mount credential file under /run/secrets")
    with Path(str(secret)).open("rb") as stream:
        raw = stream.read(8193)
    if len(raw) > 8192:
        raise ValueError("invalid credential file")
    try:
        auth = json.loads(raw)
    except (ValueError, UnicodeError):
        raise ValueError("invalid credential file") from None
    if not isinstance(auth, dict) or any(not isinstance(auth.get(key), str) or not auth[key]
                                        for key in ("username", "password")):
        raise ValueError("invalid credential file")
    return auth["username"], auth["password"]


def tls_settings(cfg, *, require_ca=False):
    host = str(ipaddress.IPv4Address(cfg.get("host", "10.21.31.64")))
    name = cfg.get("tls_server_name", host)
    if (not isinstance(name, str) or not name or len(name) > 253
            or any(c in name for c in "/\\:@?#\r\n")):
        raise ValueError("invalid TLS server name")
    ca_file = cfg.get("tls_ca_file")
    if ca_file:
        ca = PurePosixPath(ca_file)
        if not ca.is_absolute() or ca.parent != PurePosixPath("/run/secrets"):
            raise ValueError("mount TLS trust certificate under /run/secrets")
    elif require_ca or name != host:
        raise ValueError("custom TLS identity requires mounted trust certificate")
    return name, str(ca_file) if ca_file else None


class NoRedirect(urllib.request.HTTPRedirectHandler):
    def redirect_request(self, *args, **kwargs):
        return None


class DeviceHTTPSConnection(http.client.HTTPSConnection):
    """Connect to the device IP while verifying its configured TLS identity."""
    def __init__(self, host, *, connect_host, **kwargs):
        self.connect_host = connect_host
        super().__init__(host, **kwargs)

    def connect(self):
        raw = socket.create_connection((self.connect_host, self.port), self.timeout, self.source_address)
        try:
            self.sock = self._context.wrap_socket(raw, server_hostname=self.host)
        except Exception:
            raw.close()
            raise


class DeviceHTTPSHandler(urllib.request.HTTPSHandler):
    def __init__(self, connect_host, context):
        super().__init__(context=context)
        self.connect_host = connect_host

    def https_open(self, req):
        return self.do_open(
            lambda host, **kwargs: DeviceHTTPSConnection(host, connect_host=self.connect_host, **kwargs),
            req, context=self._context,
        )


class Client:
    def __init__(self, cfg):
        self.cfg = cfg

    def credentials(self):
        return credentials_from_config(self.cfg)

    def request_response(self, path, method="GET", data=None, *, max_bytes=1024*1024, timeout=3):
        if type(timeout) not in (int, float) or not math.isfinite(timeout) or not 0 < timeout <= 3:
            raise ValueError("invalid request timeout")
        if not path.startswith("/ISAPI/") or not 1 <= max_bytes <= 16*1024*1024:
            raise ValueError("invalid request")
        host = str(ipaddress.IPv4Address(self.cfg["host"]))
        scheme = self.cfg.get("scheme", "https")
        if scheme not in ("http", "https"):
            raise ValueError("unsupported scheme")
        if scheme == "http" and self.cfg.get("allow_plain_http") is not True:
            raise ValueError("explicit isolated HTTP authorization required")
        port_key, default_port = ("https_port", 443) if scheme == "https" else ("http_port", 80)
        port = self.cfg.get(port_key, default_port)
        if type(port) is not int or not 1 <= port <= 65535:
            raise ValueError("invalid device service port")

        username, password = self.credentials()

        handlers = [urllib.request.ProxyHandler({}), NoRedirect()]
        headers = {}
        request_host = host
        if scheme == "https":
            tls_name, ca_file = tls_settings(self.cfg)
            context = ssl.create_default_context(cafile=ca_file)
            handlers.append(DeviceHTTPSHandler(host, context))
            request_host = tls_name
            if tls_name != host:
                headers["Host"] = host if port == default_port else f"{host}:{port}"
        elif self.cfg.get("tls_ca_file") or self.cfg.get("tls_server_name"):
            raise ValueError("TLS options require HTTPS")

        authority = request_host if port == default_port else f"{request_host}:{port}"
        base = f"{scheme}://{authority}"
        mgr = urllib.request.HTTPPasswordMgrWithDefaultRealm()
        mgr.add_password(None, base, username, password)
        handlers.append(urllib.request.HTTPDigestAuthHandler(mgr))
        opener = urllib.request.build_opener(*handlers)
        if data is not None:
            headers["Content-Type"] = "application/xml"
        req = urllib.request.Request(base+path, data=data, method=method, headers=headers)
        with opener.open(req, timeout=timeout) as response:
            raw = response.read(max_bytes+1)
            if len(raw) > max_bytes:
                raise ValueError("response too large")
            return response.headers.get("Content-Type", ""), raw

    def request(self, path, method="GET", data=None, *, max_bytes=1024*1024, timeout=3):
        return self.request_response(path, method, data, max_bytes=max_bytes, timeout=timeout)[1]


def parse_xml(raw, expected):
    if b"<!DOCTYPE" in raw.upper() or b"<!ENTITY" in raw.upper():
        raise ValueError("DTD not supported")
    try:
        root = ET.fromstring(raw)
    except ET.ParseError as exc:
        raise ValueError("invalid XML") from exc
    if local_name(root.tag) != expected:
        raise ValueError("unexpected XML response")
    return root


def local_name(tag):
    return tag.rsplit("}", 1)[-1]
