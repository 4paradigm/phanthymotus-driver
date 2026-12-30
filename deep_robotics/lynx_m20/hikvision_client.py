"""Read mounted camera credentials."""

import json
from pathlib import Path, PurePosixPath


def credentials_from_config(cfg: dict, *, open_secret=None) -> tuple[str, str]:
    """Read at most 8 KiB from the mounted camera secret."""
    secret = PurePosixPath(
        cfg.get("credential_file") or "/run/secrets/hikvision/m20_hikvision.json"
    )
    if not secret.is_absolute() or secret.parent != PurePosixPath("/run/secrets/hikvision"):
        raise ValueError("mount credential file under /run/secrets/hikvision")
    # Audio supplies a no-follow opener. Retain the camera's existing file interface.
    path = str(secret)
    with (open_secret(path) if open_secret else Path(path).open("rb")) as stream:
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
