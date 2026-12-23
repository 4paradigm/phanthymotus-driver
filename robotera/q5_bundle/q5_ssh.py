"""Shared hardened SSH command builder for RobotEra Q5 developer-container access."""

from __future__ import annotations

import atexit
import ipaddress
import os
import re
import shutil
import tempfile
import threading

DEFAULT_SSH_PORT = 2222
SSH_KNOWN_HOSTS_ENV = "Q5_SSH_KNOWN_HOSTS"
PERSISTENT_DATA_DIR = "/opt/phanthy-motus/data"
PERSISTENT_KNOWN_HOSTS_NAME = "q5_ssh_known_hosts"
_PASSTHROUGH_ENV_KEYS = ("PATH", "HOME", "USER", "LANG", "LC_ALL", "TERM", "TZ", "TMPDIR")

_SSH_USER_RE = re.compile(r"^[A-Za-z0-9_][A-Za-z0-9._-]*$")

_known_hosts_lock = threading.Lock()
_process_known_hosts_dir: str | None = None


def _cleanup_process_known_hosts_dir() -> None:
    global _process_known_hosts_dir
    with _known_hosts_lock:
        path = _process_known_hosts_dir
        _process_known_hosts_dir = None
    if path:
        shutil.rmtree(path, ignore_errors=True)


atexit.register(_cleanup_process_known_hosts_dir)


def validate_ssh_config(ssh_host, ssh_port, ssh_user, ssh_pass) -> dict:
    """Validate SSH connection parameters; empty ssh_host disables opt-in callers."""
    if not isinstance(ssh_host, str):
        raise ValueError("ssh_host must be a string")
    host = ssh_host.strip()
    if host:
        try:
            addr = ipaddress.ip_address(host)
        except ValueError as exc:
            raise ValueError("ssh_host must be a private, loopback, or link-local IP address") from exc
        if not (addr.is_private or addr.is_loopback or addr.is_link_local):
            raise ValueError("ssh_host must be a private, loopback, or link-local IP address")

    if isinstance(ssh_port, bool):
        raise ValueError("ssh_port must be an integer between 1 and 65535")
    if isinstance(ssh_port, int):
        port = ssh_port
    elif isinstance(ssh_port, str) and ssh_port.strip().isdigit():
        port = int(ssh_port.strip())
    else:
        raise ValueError("ssh_port must be an integer between 1 and 65535")
    if not (1 <= port <= 65535):
        raise ValueError("ssh_port must be between 1 and 65535")

    if not isinstance(ssh_user, str):
        raise ValueError("ssh_user must be a string")
    user = ssh_user.strip()
    if host and not _SSH_USER_RE.fullmatch(user):
        raise ValueError("invalid ssh_user")

    if not isinstance(ssh_pass, str):
        raise ValueError("ssh_pass must be a string")
    if any(ch in ssh_pass for ch in ("\x00", "\r", "\n")):
        raise ValueError("ssh_pass contains invalid control characters")
    if host and not ssh_pass:
        raise ValueError("ssh_pass is required when ssh_host is set")

    return {
        "ssh_host": host,
        "ssh_port": port,
        "ssh_user": user,
        "ssh_pass": ssh_pass,
    }


def redact_secret(text: str, secret: str) -> str:
    value = str(text)
    if secret:
        value = value.replace(secret, "***")
    return value


def escape_log_text(text: str, secret: str = "", limit: int = 300) -> str:
    safe = redact_secret(text, secret)
    return safe.encode("unicode_escape").decode("ascii")[:limit]


def resolve_known_hosts() -> tuple[str, bool]:
    """Return (UserKnownHostsFile, strict_host_key).

    1. When Q5_SSH_KNOWN_HOSTS is set, enforces strict pre-seeded pinning
       (StrictHostKeyChecking=yes on first connect and across restarts).
    2. Otherwise, when /opt/phanthy-motus/data is mounted writable, persists
       known_hosts there with StrictHostKeyChecking=accept-new so the host key
       is verified across container restarts after initial trust. After a NUC
       reflash or if the file is corrupted, delete
       /opt/phanthy-motus/data/q5_ssh_known_hosts (or run
       `ssh-keygen -R '[192.168.8.100]:2222' -f /opt/phanthy-motus/data/q5_ssh_known_hosts`)
       to re-trust the new host key.
    3. Otherwise (e.g. offline tests without the data mount), falls back to a
       per-process ephemeral 0o700 temp directory cleaned up on exit.
    """
    explicit = os.environ.get(SSH_KNOWN_HOSTS_ENV, "").strip()
    if explicit:
        return explicit, True

    if os.path.isdir(PERSISTENT_DATA_DIR) and os.access(PERSISTENT_DATA_DIR, os.W_OK):
        return os.path.join(PERSISTENT_DATA_DIR, PERSISTENT_KNOWN_HOSTS_NAME), False

    global _process_known_hosts_dir
    with _known_hosts_lock:
        if _process_known_hosts_dir is None:
            _process_known_hosts_dir = tempfile.mkdtemp(prefix="q5-ssh-")
        return os.path.join(_process_known_hosts_dir, "known_hosts"), False


def build_ssh_command(
    cfg: dict,
    remote_argv: list[str],
    *,
    extra_ssh_opts: list[str] | None = None,
) -> tuple[list[str], dict[str, str]]:
    """Build an sshpass -e command keeping credentials out of argv."""
    validated = validate_ssh_config(
        cfg.get("ssh_host", ""),
        cfg.get("ssh_port", DEFAULT_SSH_PORT),
        cfg.get("ssh_user", ""),
        cfg.get("ssh_pass", ""),
    )
    if not validated["ssh_host"]:
        raise ValueError("ssh_host is required to build SSH command")

    resolved_kh, use_strict = resolve_known_hosts()
    host_key_mode = "yes" if use_strict else "accept-new"

    cmd = [
        "sshpass", "-e", "ssh", "-T",
        "-p", str(validated["ssh_port"]),
        "-o", "PreferredAuthentications=password",
        "-o", "PubkeyAuthentication=no",
        "-o", "ConnectTimeout=5",
    ]
    if extra_ssh_opts:
        cmd.extend(extra_ssh_opts)
    cmd.extend([
        "-o", f"StrictHostKeyChecking={host_key_mode}",
        "-o", f"UserKnownHostsFile={resolved_kh}",
        "--",
        f"{validated['ssh_user']}@{validated['ssh_host']}",
    ])
    cmd.extend(remote_argv)

    env = {key: os.environ[key] for key in _PASSTHROUGH_ENV_KEYS if key in os.environ}
    env["SSHPASS"] = validated["ssh_pass"]
    return cmd, env
