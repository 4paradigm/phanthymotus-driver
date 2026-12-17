"""Mounted HIKMICRO credential and TLS settings for microphone capture."""
import ipaddress
import json
from pathlib import Path, PurePosixPath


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
