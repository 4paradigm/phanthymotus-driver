"""Hikvision ISAPI client for Lynx M20 Pro gimbal PTZ status queries."""

from __future__ import annotations

import http.client
import ipaddress
import json
import math
import os
import re
import socket
import ssl
import threading
import urllib.error
import urllib.request
import xml.etree.ElementTree as ET
from dataclasses import dataclass, replace
from pathlib import Path
from typing import Any

MAX_RESPONSE_BYTES = 65536
_HOST_LABEL_RE = re.compile(r"^[A-Za-z0-9](?:[A-Za-z0-9-]{0,61}[A-Za-z0-9])?$")
_UNSAFE_XML_RE = re.compile(rb"<!(?:DOCTYPE|ENTITY)\b", re.IGNORECASE)
_BOOL_TRUTHY = {"1", "true", "on", "yes"}
_BOOL_FALSY = {"0", "false", "off", "no", ""}


def _validate_host(raw: object) -> str:
    if not isinstance(raw, str):
        raise ValueError("host must be a string")
    host = raw.strip()
    if not host or any(ch in host for ch in "/@\\ \t\r\n:?#"):
        raise ValueError("host must be a bare IP address or hostname")
    try:
        ipaddress.ip_address(host)
        return host
    except ValueError:
        pass
    if len(host) > 253 or not all(_HOST_LABEL_RE.match(label) for label in host.split(".")):
        raise ValueError("host must be a valid IP address or hostname")
    return host


def _validate_scheme(raw: object) -> str:
    if not isinstance(raw, str):
        raise ValueError("scheme must be 'https' or 'http'")
    scheme = raw.strip().lower()
    if scheme not in ("https", "http"):
        raise ValueError("scheme must be 'https' or 'http'")
    return scheme


def _validate_int(raw: object, name: str, low: int, high: int) -> int:
    if isinstance(raw, bool):
        raise ValueError(f"{name} must be an integer between {low} and {high}")
    if isinstance(raw, str):
        stripped = raw.strip()
        if not stripped or not stripped.isdigit():
            raise ValueError(f"{name} must be an integer between {low} and {high}")
        value = int(stripped)
    elif isinstance(raw, int):
        value = raw
    else:
        raise ValueError(f"{name} must be an integer between {low} and {high}")
    if not low <= value <= high:
        raise ValueError(f"{name} must be between {low} and {high}")
    return value


def _validate_timeout(raw: object) -> float:
    if isinstance(raw, bool) or not isinstance(raw, (int, float)):
        raise ValueError("timeout_s must be a finite number in [0.2, 15.0]")
    value = float(raw)
    if not math.isfinite(value) or not 0.2 <= value <= 15.0:
        raise ValueError("timeout_s must be a finite number in [0.2, 15.0]")
    return value


def _parse_bool_switch(raw: object, name: str) -> bool:
    if isinstance(raw, bool):
        return raw
    if isinstance(raw, str):
        lowered = raw.strip().lower()
        if lowered in _BOOL_TRUTHY:
            return True
        if lowered in _BOOL_FALSY:
            return False
    raise ValueError(f"{name} must be 'on' or 'off'")


def _clean_optional_str(raw: object, name: str) -> str:
    if raw is None:
        return ""
    if not isinstance(raw, str):
        raise ValueError(f"{name} must be a string")
    value = raw.strip()
    if any(ch in value for ch in "\r\n\x00"):
        raise ValueError(f"{name} contains invalid control characters")
    return value


def _load_credential_file(path: str) -> tuple[str, str]:
    if not path:
        return "", ""
    file_path = Path(path)
    if not file_path.is_file():
        return "", ""
    data = json.loads(file_path.read_text(encoding="utf-8"))
    if not isinstance(data, dict):
        raise ValueError("credential_file must contain a JSON object")
    user = _clean_optional_str(data.get("username", ""), "username")
    pwd = _clean_optional_str(data.get("password", ""), "password")
    return user, pwd


@dataclass(frozen=True)
class PtzConnectionConfig:
    host: str = "10.21.31.64"
    scheme: str = "https"
    port: int = 443
    channel: int = 1
    timeout_s: float = 2.0
    username: str = ""
    password: str = ""
    credential_file: str = ""
    tls_ca_file: str = ""
    tls_server_name: str = ""
    allow_insecure_tls: bool = False

    @classmethod
    def from_config(cls, config: dict[str, Any] | None, env: dict[str, str] | None = None) -> PtzConnectionConfig:
        source = dict(config or {})
        environ = os.environ if env is None else env
        scheme = _validate_scheme(environ.get("M20_PTZ_SCHEME") or source.get("scheme", "https"))
        default_port = 443 if scheme == "https" else 80
        raw_port = environ.get("M20_PTZ_PORT")
        port = _validate_int(
            raw_port if raw_port not in (None, "") else source.get("port", default_port),
            "port",
            1,
            65535,
        )
        raw_channel = environ.get("M20_PTZ_CHANNEL")
        channel = _validate_int(
            raw_channel if raw_channel not in (None, "") else source.get("channel", 1),
            "channel",
            1,
            16,
        )
        host = _validate_host(environ.get("M20_PTZ_HOST") or source.get("host", "10.21.31.64"))
        raw_timeout = environ.get("M20_PTZ_TIMEOUT_S")
        timeout_s = _validate_timeout(
            float(raw_timeout) if raw_timeout not in (None, "") else source.get("timeout_s", 2.0)
        )
        credential_file = _clean_optional_str(
            environ.get("M20_PTZ_CREDENTIAL_FILE") or source.get("credential_file", ""),
            "credential_file",
        )
        file_user, file_pwd = _load_credential_file(credential_file)
        username = _clean_optional_str(
            environ.get("M20_PTZ_USERNAME") or source.get("username") or file_user,
            "username",
        )
        password = _clean_optional_str(
            environ.get("M20_PTZ_PASSWORD") or source.get("password") or file_pwd,
            "password",
        )
        tls_ca_file = _clean_optional_str(
            environ.get("M20_PTZ_TLS_CA_FILE") or source.get("tls_ca_file", ""),
            "tls_ca_file",
        )
        tls_server_name = _clean_optional_str(
            environ.get("M20_PTZ_TLS_SERVER_NAME") or source.get("tls_server_name", ""),
            "tls_server_name",
        )
        raw_insecure = environ.get("M20_PTZ_ALLOW_INSECURE_TLS")
        allow_insecure_tls = _parse_bool_switch(
            raw_insecure if raw_insecure not in (None, "") else source.get("allow_insecure_tls", False),
            "allow_insecure_tls",
        )
        return cls(
            host=host,
            scheme=scheme,
            port=port,
            channel=channel,
            timeout_s=timeout_s,
            username=username,
            password=password,
            credential_file=credential_file,
            tls_ca_file=tls_ca_file,
            tls_server_name=tls_server_name,
            allow_insecure_tls=allow_insecure_tls,
        )

    def with_updates(self, updates: dict[str, Any]) -> PtzConnectionConfig:
        scheme = _validate_scheme(updates["scheme"]) if "scheme" in updates and updates["scheme"] != "" else self.scheme
        if "port" in updates and updates["port"] not in (None, ""):
            port = _validate_int(updates["port"], "port", 1, 65535)
        elif "scheme" in updates and updates["scheme"] != "" and self.port in (80, 443):
            port = 443 if scheme == "https" else 80
        else:
            port = self.port
        host = _validate_host(updates["host"]) if "host" in updates and updates["host"] != "" else self.host
        channel = (
            _validate_int(updates["channel"], "channel", 1, 16)
            if "channel" in updates and updates["channel"] not in (None, "")
            else self.channel
        )
        timeout_s = (
            _validate_timeout(updates["timeout_s"])
            if "timeout_s" in updates and updates["timeout_s"] not in (None, "")
            else self.timeout_s
        )
        credential_file = (
            _clean_optional_str(updates["credential_file"], "credential_file")
            if "credential_file" in updates
            else self.credential_file
        )
        file_user, file_pwd = _load_credential_file(credential_file) if "credential_file" in updates else ("", "")
        username = (
            _clean_optional_str(updates["username"], "username")
            if "username" in updates and updates["username"] != ""
            else (file_user or self.username)
        )
        password = (
            _clean_optional_str(updates["password"], "password")
            if "password" in updates and updates["password"] != ""
            else (file_pwd or self.password)
        )
        tls_ca_file = (
            _clean_optional_str(updates["tls_ca_file"], "tls_ca_file")
            if "tls_ca_file" in updates
            else self.tls_ca_file
        )
        tls_server_name = (
            _clean_optional_str(updates["tls_server_name"], "tls_server_name")
            if "tls_server_name" in updates
            else self.tls_server_name
        )
        allow_insecure_tls = (
            _parse_bool_switch(updates["allow_insecure_tls"], "allow_insecure_tls")
            if "allow_insecure_tls" in updates and updates["allow_insecure_tls"] != ""
            else self.allow_insecure_tls
        )
        return replace(
            self,
            host=host,
            scheme=scheme,
            port=port,
            channel=channel,
            timeout_s=timeout_s,
            username=username,
            password=password,
            credential_file=credential_file,
            tls_ca_file=tls_ca_file,
            tls_server_name=tls_server_name,
            allow_insecure_tls=allow_insecure_tls,
        )

    @property
    def base_url(self) -> str:
        host_part = f"[{self.host}]" if ":" in self.host else self.host
        return f"{self.scheme}://{host_part}:{self.port}"

    @property
    def credentials_configured(self) -> bool:
        return bool(self.username and self.password)

    @property
    def tls_verified(self) -> bool:
        return self.scheme == "https" and not self.allow_insecure_tls

    def summary(self) -> dict[str, Any]:
        return {
            "scheme": self.scheme,
            "port": self.port,
            "channel": self.channel,
            "timeout_s": self.timeout_s,
            "credentials_configured": self.credentials_configured,
            "tls_ca_configured": bool(self.tls_ca_file),
            "tls_server_name_configured": bool(self.tls_server_name),
            "allow_insecure_tls": self.allow_insecure_tls,
            "tls_verified": self.tls_verified,
        }


def ptz_config_schema() -> dict[str, Any]:
    return {
        "type": "object",
        "properties": {
            "host": {
                "type": "string",
                "default": "10.21.31.64",
                "scope": "shared",
                "x-sensitive": True,
                "description": "海康云台设备 IP 或主机名",
            },
            "scheme": {
                "type": "string",
                "enum": ["https", "http"],
                "default": "https",
                "scope": "shared",
                "description": "ISAPI 协议（推荐 https）",
            },
            "port": {
                "type": "integer",
                "minimum": 1,
                "maximum": 65535,
                "default": 443,
                "scope": "shared",
                "description": "ISAPI 端口（https 默认 443，http 默认 80）",
            },
            "channel": {
                "type": "integer",
                "minimum": 1,
                "maximum": 16,
                "default": 1,
                "scope": "shared",
                "description": "云台控制通道号（默认 1）",
            },
            "username": {
                "type": "string",
                "scope": "shared",
                "x-sensitive": True,
                "description": "海康 ISAPI 用户名",
            },
            "password": {
                "type": "string",
                "format": "password",
                "scope": "shared",
                "description": "海康 ISAPI 密码",
            },
            "tls_ca_file": {
                "type": "string",
                "scope": "shared",
                "x-sensitive": True,
                "description": "设备 TLS 证书/CA 文件路径（可选）",
            },
            "tls_server_name": {
                "type": "string",
                "scope": "shared",
                "x-sensitive": True,
                "description": "设备 TLS 证书 CN/SNI（可选）",
            },
            "allow_insecure_tls": {
                "type": "string",
                "enum": ["off", "on"],
                "default": "off",
                "oneOf": [
                    {"const": "off", "title": "校验 TLS 证书（推荐）"},
                    {"const": "on", "title": "跳过自签名证书校验（仅内网调试）"},
                ],
                "scope": "shared",
                "description": "无设备证书时是否跳过 HTTPS 证书校验",
            },
        },
    }


def parse_xml_strict(data: bytes) -> ET.Element:
    if not data or len(data) > MAX_RESPONSE_BYTES:
        raise ValueError("ISAPI XML response is empty or exceeds size limit")
    if _UNSAFE_XML_RE.search(data):
        raise ValueError("ISAPI XML response contains disallowed DTD/ENTITY declaration")
    try:
        return ET.fromstring(data)
    except ET.ParseError as exc:
        raise ValueError(f"Malformed ISAPI XML: {exc}") from exc


def _local_name(tag: str) -> str:
    return tag.rsplit("}", 1)[-1]


def _find_child(parent: ET.Element | None, name: str) -> ET.Element | None:
    if parent is None:
        return None
    for child in parent:
        if _local_name(child.tag) == name:
            return child
    return None


def _child_int(parent: ET.Element | None, name: str) -> int | None:
    child = _find_child(parent, name)
    if child is None or child.text is None:
        return None
    text = child.text.strip()
    if not text:
        return None
    try:
        return int(text)
    except ValueError:
        return None


def _child_text(parent: ET.Element | None, name: str) -> str | None:
    child = _find_child(parent, name)
    if child is None or child.text is None:
        return None
    text = child.text.strip()
    return text or None


def parse_ptz_status_xml(data: bytes, channel: int, *, tls_verified: bool) -> dict[str, Any]:
    root = parse_xml_strict(data)
    if _local_name(root.tag) != "PTZStatus":
        raise ValueError(f"Unexpected ISAPI root element: {_local_name(root.tag)}")
    absolute = _find_child(root, "AbsoluteHigh")
    azimuth_raw = _child_int(absolute, "azimuth")
    elevation_raw = _child_int(absolute, "elevation")
    zoom_raw = _child_int(absolute, "absoluteZoom")
    if azimuth_raw is None or elevation_raw is None:
        raise ValueError("PTZStatus missing AbsoluteHigh azimuth or elevation")
    move_node = _find_child(root, "MoveStatus")
    move_status = None
    if move_node is not None:
        parsed_move = {
            axis: value
            for axis in ("pan", "tilt", "zoom")
            if (value := _child_text(move_node, axis)) is not None
        }
        if parsed_move:
            move_status = parsed_move
    return {
        "state": "ok",
        "source": f"hikvision_isapi:{channel}",
        "channel": channel,
        "azimuth_raw": azimuth_raw,
        "elevation_raw": elevation_raw,
        "zoom_raw": zoom_raw,
        "pan_deg": round(azimuth_raw / 10.0, 2),
        "tilt_deg": round(elevation_raw / 10.0, 2),
        "zoom_x": round(zoom_raw / 10.0, 2) if zoom_raw is not None else None,
        "scale_verified": False,
        "move_status": move_status,
        "tls_verified": tls_verified,
    }


def _build_ssl_context(cfg: PtzConnectionConfig) -> ssl.SSLContext:
    if cfg.allow_insecure_tls:
        ctx = ssl.create_default_context()
        ctx.check_hostname = False
        ctx.verify_mode = ssl.CERT_NONE
        return ctx
    if cfg.tls_ca_file:
        return ssl.create_default_context(cafile=cfg.tls_ca_file)
    return ssl.create_default_context()


class _SniHTTPSHandler(urllib.request.HTTPSHandler):
    """HTTPS handler that supports verifying a pinned device cert CN/SNI over IP."""

    def __init__(self, context: ssl.SSLContext, server_hostname: str):
        super().__init__(context=context)
        self._server_hostname = server_hostname

    def https_open(self, req: urllib.request.Request):
        server_hostname = self._server_hostname

        class _PinnedHTTPSConnection(http.client.HTTPSConnection):
            def connect(self):
                sock = socket.create_connection((self.host, self.port), self.timeout)
                self.sock = self._context.wrap_socket(
                    sock,
                    server_hostname=server_hostname or self.host,
                )

        return self.do_open(_PinnedHTTPSConnection, req, context=self._context)


class HikvisionPtzStatusClient:
    """Thread-safe read-only Hikvision ISAPI PTZ status client."""

    def __init__(self, config: PtzConnectionConfig):
        self._lock = threading.RLock()
        self._config = config

    def get_config(self) -> PtzConnectionConfig:
        with self._lock:
            return self._config

    def config_summary(self) -> dict[str, Any]:
        return self.get_config().summary()

    def update_config(self, updates: dict[str, Any]) -> dict[str, Any]:
        with self._lock:
            self._config = self._config.with_updates(updates)
            return self._config.summary()

    def _open(self, cfg: PtzConnectionConfig, path: str) -> bytes:
        url = f"{cfg.base_url}{path}"
        pwd_mgr = urllib.request.HTTPPasswordMgrWithDefaultRealm()
        pwd_mgr.add_password(None, cfg.base_url, cfg.username, cfg.password)
        handlers: list[Any] = [
            urllib.request.HTTPDigestAuthHandler(pwd_mgr),
            urllib.request.HTTPBasicAuthHandler(pwd_mgr),
        ]
        if cfg.scheme == "https":
            ctx = _build_ssl_context(cfg)
            if cfg.tls_server_name:
                handlers.append(_SniHTTPSHandler(ctx, cfg.tls_server_name))
            else:
                handlers.append(urllib.request.HTTPSHandler(context=ctx))
        opener = urllib.request.build_opener(*handlers)
        req = urllib.request.Request(url, method="GET", headers={"Accept": "application/xml"})
        with opener.open(req, timeout=cfg.timeout_s) as resp:
            body = resp.read(MAX_RESPONSE_BYTES + 1)
            if len(body) > MAX_RESPONSE_BYTES:
                raise ValueError("ISAPI response exceeded size limit")
            return body

    def get_status(self) -> dict[str, Any]:
        cfg = self.get_config()
        base = {
            "source": f"hikvision_isapi:{cfg.channel}",
            "channel": cfg.channel,
            "azimuth_raw": None,
            "elevation_raw": None,
            "zoom_raw": None,
            "pan_deg": None,
            "tilt_deg": None,
            "zoom_x": None,
            "scale_verified": False,
            "move_status": None,
            "tls_verified": cfg.tls_verified,
        }
        if not cfg.credentials_configured:
            return {**base, "state": "unconfigured", "reason": "missing_credentials"}
        path = f"/ISAPI/PTZCtrl/channels/{cfg.channel}/status"
        try:
            body = self._open(cfg, path)
            return parse_ptz_status_xml(body, cfg.channel, tls_verified=cfg.tls_verified)
        except urllib.error.HTTPError as exc:
            code = exc.code
            exc.close()
            if code in (401, 403):
                return {**base, "state": "auth_failed", "http_status": code}
            return {**base, "state": "unavailable", "reason": "http_error", "http_status": code}
        except (TimeoutError, socket.timeout):
            return {**base, "state": "unavailable", "reason": "timeout"}
        except urllib.error.URLError as exc:
            reason = exc.reason
            if isinstance(reason, (TimeoutError, socket.timeout)):
                return {**base, "state": "unavailable", "reason": "timeout"}
            if isinstance(reason, ssl.SSLError):
                return {**base, "state": "unavailable", "reason": "tls_error"}
            return {**base, "state": "unavailable", "reason": "transport_error"}
        except ssl.SSLError:
            return {**base, "state": "unavailable", "reason": "tls_error"}
        except OSError:
            return {**base, "state": "unavailable", "reason": "transport_error"}
        except ValueError:
            return {**base, "state": "invalid", "reason": "invalid_xml"}
