"""Validate the RTSP channel and read mounted camera credentials."""

import json
import os
from pathlib import PurePosixPath

SECRET_DIR = PurePosixPath("/run/secrets/hikvision")


def positive_id(v: int) -> int:
    if type(v) is not int or not 1 <= v <= 65535:
        raise ValueError("explicit positive channel ID required")
    return v


def credentials_from_config(cfg: dict) -> tuple[str, str]:
    """Read at most 8 KiB from the mounted camera secret."""
    secret = PurePosixPath(cfg.get("credential_file") or SECRET_DIR / "m20_hikvision.json")
    if secret.parent != SECRET_DIR or secret.name == "..":
        raise ValueError("mount credential file under /run/secrets/hikvision")

    def open_secret(path, flags):
        return os.open(path, flags | getattr(os, "O_NOFOLLOW", 0))

    with open(secret, "rb", opener=open_secret) as stream:
        raw = stream.read(8193)
    if len(raw) > 8192:
        raise ValueError("invalid credential file")
    try:
        auth = json.loads(raw)
    except (ValueError, UnicodeError):
        raise ValueError("invalid credential file") from None
    if not isinstance(auth, dict) or any(
        not isinstance(auth.get(key), str) or not auth[key] for key in ("username", "password")
    ):
        raise ValueError("invalid credential file")
    return auth["username"], auth["password"]


class Client:
    def __init__(self, cfg):
        self.cfg = cfg

    def credentials(self):
        return credentials_from_config(self.cfg)
