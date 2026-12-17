"""Bounded Hikvision ISAPI transport using explicit IPv4 host and mounted secrets."""

from __future__ import annotations

import http.client
import ipaddress
import json
import math
import socket
import ssl
import urllib.request
from pathlib import Path, PurePosixPath
from xml.etree import ElementTree as ET

SECRETS_DIR = PurePosixPath("/run/secrets")
MAX_SECRET_BYTES = 8192


def positive_id(value: object) -> int:
    if type(value) is not int or not 1 <= value <= 65535:
        raise ValueError("explicit positive channel/rule ID required")
    return value


def _secret_path(raw: object, *, default: str | None, label: str) -> PurePosixPath:
    if raw is None or raw == "":
        if default is None:
            raise ValueError(f"mount {label} under /run/secrets")
        candidate = default
    elif isinstance(raw, str):
        candidate = raw
    else:
        raise ValueError(f"mount {label} under /run/secrets")
    path = PurePosixPath(candidate)
    if (
        not path.is_absolute()
        or path.parent != SECRETS_DIR
        or path.name in ("", ".", "..")
        or any(ch in candidate for ch in "\r\n\x00")
    ):
        raise ValueError(f"mount {label} under /run/secrets")
    return path


def credentials_from_config(cfg: dict) -> tuple[str, str]:
    """Load bounded JSON credentials from /run/secrets."""
    secret = _secret_path(
        cfg.get("credential_file"),
        default="/run/secrets/m20_hikvision.json",
        label="credential file",
    )
    with Path(str(secret)).open("rb") as stream:
        raw = stream.read(MAX_SECRET_BYTES + 1)
    if len(raw) > MAX_SECRET_BYTES:
        raise ValueError("invalid credential file")
    try:
        auth = json.loads(raw)
    except (ValueError, UnicodeError):
        raise ValueError("invalid credential file") from None
    if not isinstance(auth, dict) or any(
        not isinstance(auth.get(key), str) or not auth[key]
        for key in ("username", "password")
    ):
        raise ValueError("invalid credential file")
    return auth["username"], auth["password"]


def tls_settings(cfg: dict, *, require_ca: bool = False) -> tuple[str, str | None]:
    host = str(ipaddress.IPv4Address(cfg.get("host", "10.21.31.64")))
    name = cfg.get("tls_server_name", host)
    if (
        not isinstance(name, str)
        or not name
        or len(name) > 253
        or any(ch in name for ch in "/\\:@?#\r\n\x00")
    ):
        raise ValueError("invalid TLS server name")
    ca_file = cfg.get("tls_ca_file")
    if ca_file:
        ca = _secret_path(ca_file, default=None, label="TLS trust certificate")
        return name, str(ca)
    if require_ca or name != host:
        raise ValueError("custom TLS identity requires mounted trust certificate")
    return name, None


class NoRedirect(urllib.request.HTTPRedirectHandler):
    def redirect_request(self, *args, **kwargs):
        return None


class DeviceHTTPSConnection(http.client.HTTPSConnection):
    """Connect to the validated device IP while verifying its configured TLS identity."""

    def __init__(self, host: str, *, connect_host: str, **kwargs):
        self.connect_host = connect_host
        super().__init__(host, **kwargs)

    def connect(self) -> None:
        raw = socket.create_connection(
            (self.connect_host, self.port),
            self.timeout,
            self.source_address,
        )
        try:
            self.sock = self._context.wrap_socket(raw, server_hostname=self.host)
        except Exception:
            raw.close()
            raise


class DeviceHTTPSHandler(urllib.request.HTTPSHandler):
    def __init__(self, connect_host: str, context: ssl.SSLContext):
        super().__init__(context=context)
        self.connect_host = connect_host

    def https_open(self, req: urllib.request.Request):
        return self.do_open(
            lambda host, **kwargs: DeviceHTTPSConnection(
                host,
                connect_host=self.connect_host,
                **kwargs,
            ),
            req,
            context=self._context,
        )


class Client:
    """Bounded Digest-only ISAPI client; blocks redirects, proxies, and unverified HTTP."""

    def __init__(self, cfg: dict):
        self.cfg = cfg

    def credentials(self) -> tuple[str, str]:
        return credentials_from_config(self.cfg)

    def request_response(
        self,
        path: str,
        method: str = "GET",
        data: bytes | None = None,
        *,
        max_bytes: int = 1024 * 1024,
        timeout: float = 3.0,
    ) -> tuple[str, bytes]:
        if type(timeout) not in (int, float) or not math.isfinite(timeout) or not 0 < timeout <= 3:
            raise ValueError("invalid request timeout")
        if not isinstance(path, str) or not path.startswith("/ISAPI/") or not 1 <= max_bytes <= 16 * 1024 * 1024:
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

        handlers: list = [urllib.request.ProxyHandler({}), NoRedirect()]
        headers: dict[str, str] = {}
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
        pwd_mgr = urllib.request.HTTPPasswordMgrWithDefaultRealm()
        pwd_mgr.add_password(None, base, username, password)
        handlers.append(urllib.request.HTTPDigestAuthHandler(pwd_mgr))
        opener = urllib.request.build_opener(*handlers)
        if data is not None:
            headers["Content-Type"] = "application/xml"
        req = urllib.request.Request(base + path, data=data, method=method, headers=headers)
        with opener.open(req, timeout=timeout) as response:
            raw = response.read(max_bytes + 1)
            if len(raw) > max_bytes:
                raise ValueError("response too large")
            return response.headers.get("Content-Type", ""), raw

    def request(
        self,
        path: str,
        method: str = "GET",
        data: bytes | None = None,
        *,
        max_bytes: int = 1024 * 1024,
        timeout: float = 3.0,
    ) -> bytes:
        return self.request_response(path, method, data, max_bytes=max_bytes, timeout=timeout)[1]


def local_name(tag: str) -> str:
    return tag.rsplit("}", 1)[-1]


def parse_xml(raw: bytes, expected: str) -> ET.Element:
    upper = raw.upper()
    if b"<!DOCTYPE" in upper or b"<!ENTITY" in upper:
        raise ValueError("DTD not supported")
    try:
        root = ET.fromstring(raw)
    except ET.ParseError as exc:
        raise ValueError("invalid XML") from exc
    if local_name(root.tag) != expected:
        raise ValueError("unexpected XML response")
    return root
