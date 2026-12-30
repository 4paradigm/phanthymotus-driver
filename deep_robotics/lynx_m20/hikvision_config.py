"""Deployment-only controls and mounted credentials for the optional camera."""

import json
import os
from pathlib import PurePosixPath

SECRET_DIR = PurePosixPath("/run/secrets/hikvision")
ENV_FLAGS = {
    "enabled": "M20_INSPECTION_CAMERA_ENABLED",
    "allow_insecure_rtsp": "M20_HIKVISION_ALLOW_INSECURE_RTSP",
}


def camera_config(config: dict) -> dict:
    section = config.get("inspection_camera")
    if section is not None and not isinstance(section, dict):
        raise ValueError("invalid inspection_camera section")
    cfg = dict(section or {})
    for key, name in ENV_FLAGS.items():
        if (value := os.environ.get(name)) is not None:
            cfg[key] = value.strip().lower() == "true"
    return cfg


def credentials_from_config(cfg: dict) -> tuple[str, str]:
    secret = PurePosixPath(cfg.get("credential_file") or SECRET_DIR / "m20_hikvision.json")
    if secret.parent != SECRET_DIR or secret.name == "..":
        raise ValueError("mount credential file under /run/secrets/hikvision")

    def open_secret(path, flags):
        return os.open(path, flags | getattr(os, "O_NOFOLLOW", 0))

    with open(secret, "rb", opener=open_secret) as stream:
        raw = stream.read(8193)
    if len(raw) > 8192:
        raise ValueError("invalid credential file")
    auth = json.loads(raw)
    if not isinstance(auth, dict) or any(
        not isinstance(auth.get(key), str) or not auth[key] for key in ("username", "password")
    ):
        raise ValueError("invalid credential file")
    return auth["username"], auth["password"]
