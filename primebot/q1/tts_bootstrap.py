"""Start the packaged AudioSDK outcome service on an authorized Q1 controller."""
import hashlib
import ipaddress
import os
import subprocess
import threading
import time
from pathlib import Path

INSTALL_TIMEOUT_S = 12
CHECK_TIMEOUT_S = 5
INSTALL_REQUIRED = 42
FILES = ("tts_outcome_bridge.py", "motus-q1-tts-outcomes.service", "install_tts_outcomes.sh")
REMOTE_INSTALL = (
    "set -eu; umask 077; stage=$(mktemp -d); "
    "trap 'rm -rf -- \"$stage\"' EXIT; cd \"$stage\"; "
    "tar -xf -; bash ./install_tts_outcomes.sh"
)


def install_outcomes(peer, user, auth, assets):
    command = [
        "ssh", "-F", "/dev/null", "-T", "-o", "BatchMode=yes",
        "-o", "IdentitiesOnly=yes", "-o", "IdentityAgent=none",
        "-o", "StrictHostKeyChecking=yes", "-o", "GlobalKnownHostsFile=/dev/null",
        "-o", f"UserKnownHostsFile={auth / 'known_hosts'}", "-o", "ConnectTimeout=4",
        "-i", str(auth / "id_ed25519"), "-l", user, peer,
    ]
    bridge, unit, _ = FILES
    bridge_hash = hashlib.sha256((assets / bridge).read_bytes()).hexdigest()
    unit_hash = hashlib.sha256((assets / unit).read_bytes()).hexdigest()
    check = (
        'export XDG_RUNTIME_DIR="/run/user/$(id -u)"; cd "$HOME" || exit 1; '
        'test ! -e "$XDG_RUNTIME_DIR/motus-q1-tts-outcomes.pending" && '
        f"printf '%s\\n' '{bridge_hash}  .local/libexec/motus-q1/{bridge}' "
        f"'{unit_hash}  .config/systemd/user/{unit}' | sha256sum --check --status "
        f"|| exit {INSTALL_REQUIRED}; "
        f"systemctl --user is-active --quiet {unit} || systemctl --user start {unit}"
    )
    status = subprocess.run([*command, check], stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL,
                            stderr=subprocess.DEVNULL, timeout=CHECK_TIMEOUT_S)
    if status.returncode == 0:
        return
    if status.returncode != INSTALL_REQUIRED:
        status.check_returncode()
    payload = subprocess.check_output(["tar", "-cf", "-", "-C", str(assets), *FILES], timeout=2)
    subprocess.run([*command, REMOTE_INSTALL], input=payload, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                   timeout=INSTALL_TIMEOUT_S, check=True)


class OutcomeBootstrap:
    def __init__(self):
        self.auth = Path("/run/motus/q1-tts-ssh")
        self.assets = Path("/deploy/q1-tts")
        self.peer = os.getenv("Q1_ROBOT_IP")
        self.user = os.getenv("Q1_TTS_SSH_USER", "run")
        self.worker = None
        self.verified_at = float("inf")
        self.retry_at = 0.0
        self.enabled = self.peer is not None and all(
            (self.auth / name).is_file() for name in ("id_ed25519", "known_hosts")
        )

    def prepare(self, now, heartbeat, may_repair):
        # An already-running manually provisioned service still works without SSH.
        if not self.enabled or heartbeat >= self.verified_at:
            return True
        if may_repair and now >= self.retry_at and not (self.worker and self.worker.is_alive()):
            self.verified_at = float("inf")
            self.worker = threading.Thread(target=self._install, name="q1_tts_bootstrap", daemon=True)
            self.retry_at = now + CHECK_TIMEOUT_S + INSTALL_TIMEOUT_S + 4
            self.worker.start()
        return False

    def _install(self):
        try:
            peer = str(ipaddress.IPv4Address(self.peer))
            install_outcomes(peer, self.user, self.auth, self.assets)
            self.verified_at = time.monotonic()
        except (OSError, ValueError, subprocess.SubprocessError) as exc:
            print(f"[q1] TTS outcome bootstrap failed ({type(exc).__name__})", flush=True)
