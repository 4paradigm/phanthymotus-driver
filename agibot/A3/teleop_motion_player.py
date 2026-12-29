"""A3 实机遥操会话与 MDU motion_player 之间的交接。"""

import errno
import ipaddress
import json
import os
import socket
import subprocess
import time


DEFAULT_MDU_HOST = "10.42.10.12"
MDU_HOST_ENV = "A3_TELEOP_MDU_HOST"
MOTION_PLAYER_PORT = 56444
_PRIVATE_NETWORKS = tuple(ipaddress.IPv4Network(net) for net in
                          ("10.0.0.0/8", "172.16.0.0/12", "192.168.0.0/16"))
# StopProcess permits 10 s. The a3-016 stop_app receipts took 4.1–5.2 s;
# allow 2 s beyond the manager budget for the HTTP exchange.
_APP_REQUEST_S = 12
_SSH_TIMEOUT_S = _APP_REQUEST_S + 3  # 2 s connect timeout plus process overhead
# Post-request observation budget, not a stop guarantee. A mismatch after
# roughly 15 local 100 ms polling intervals fails the handoff.
_TRANSITION_S = 1.5
_SSH = (
    "/usr/bin/nsenter", "-t", "1", "-r", "--",
    "/usr/sbin/runuser", "-u", "agi", "--",
    "/usr/bin/ssh", "-T", "-F", "/dev/null",
    "-o", "BatchMode=yes", "-o", "StrictHostKeyChecking=yes", "-o", "UpdateHostKeys=no",
    "-o", "ClearAllForwardings=yes", "-o", "ForwardAgent=no",
    "-o", "ConnectTimeout=2", "-o", "ServerAliveInterval=1", "-o", "ServerAliveCountMax=2",
)
# Only these literal remote commands are allowed. Disable curlrc, proxies and
# redirects, and keep the response code separate from the JSON response body.
_POST = (
    'test "$(/usr/bin/hostname -s)" = mdu && exec /usr/bin/curl -q --silent '
    f"--noproxy '*' --max-redirs 0 --max-time {_APP_REQUEST_S} --max-filesize 8192 "
    "--request POST --header 'Content-Type: application/json' "
    """--data '{"app_name":"motion_player"}' --write-out '\\n%{http_code}' """
    "http://127.0.0.1:50080/json/"
)
_COMMANDS = {"stop_app": _POST + "stop_app", "start_app": _POST + "start_app"}


def validate_mdu_host(host: str) -> str:
    """Allow only literal RFC 1918 IPv4 targets for the privileged handoff."""
    if not isinstance(host, str):
        raise ValueError("invalid_mdu_host")
    try:
        address = ipaddress.IPv4Address(host)
    except ipaddress.AddressValueError:
        raise ValueError("invalid_mdu_host") from None
    if str(address) != host or not any(address in net for net in _PRIVATE_NETWORKS):
        raise ValueError("invalid_mdu_host")
    return host


def child_mdu_host():
    # Only the driver selects the target. Never probe a fallback if IPC lost it.
    return validate_mdu_host(os.environ.get(MDU_HOST_ENV))


def _request(action, host):
    if action not in _COMMANDS:
        raise ValueError("invalid_motion_player_action")
    result = subprocess.run(
        [*_SSH, "agi@" + validate_mdu_host(host), _COMMANDS[action]],
        stdin=subprocess.DEVNULL, stdout=subprocess.PIPE,
        stderr=subprocess.DEVNULL, env={"PATH": "/usr/bin:/bin"}, cwd="/", timeout=_SSH_TIMEOUT_S, check=True,
    )
    body, _, code = result.stdout.rstrip().rpartition(b"\n")
    if code != b"200" or len(body) > 8192:
        raise RuntimeError("motion_player_http_error")
    reply = json.loads(body)
    if not isinstance(reply, dict) or reply.get("status") != "success":
        raise RuntimeError("motion_player_request_rejected")


def _probe(host):
    # Only an explicit TCP refusal is evidence that the RPC listener is down.
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as sock:
            sock.settimeout(.2)  # Bound each probe within the transition budget.
            code = sock.connect_ex((host, MOTION_PLAYER_PORT))
    except OSError:
        return "unknown"
    if code == 0:
        return "active"
    return "stopped" if code == errno.ECONNREFUSED else "unknown"


class MotionPlayer:
    """The caller serializes operations. Only set_running can send a request."""

    def __init__(self, host=DEFAULT_MDU_HOST):
        self.host = validate_mdu_host(host)
        self._status = {"state": "unknown", "error": None}
        self.restart_pending = False

    def status(self):
        return self._status.copy()

    def refresh(self):
        state = _probe(self.host)
        error = "motion_player_status_unverifiable" if state == "unknown" else None
        self._status = {"state": state, "error": error}
        return self.status()

    def _fail(self, reason):
        self._status = {**self._status, "error": reason}
        raise RuntimeError(reason)

    def _observe(self):
        status = self.refresh()
        if status["error"]:
            raise RuntimeError(status["error"])
        return status["state"]

    def set_running(self, running: bool):
        if type(running) is not bool:
            raise RuntimeError("invalid_motion_player_running")
        expected = "active" if running else "stopped"
        if self._observe() == expected:
            if running:
                self.restart_pending = False
            return self.status()

        # Roll back only a stop we actually requested if startup fails.
        # A successful live session always hands back to motion_player.
        if not running:
            self.restart_pending = True
        action = "start_app" if running else "stop_app"
        # A lost response does not prove that the manager ignored the request.
        self._status = {"state": "unknown", "error": None}
        failed = False
        try:
            _request(action, self.host)
        except (OSError, subprocess.SubprocessError, ValueError, RuntimeError):
            failed = True
        deadline = time.monotonic() + _TRANSITION_S
        while True:
            state = _probe(self.host)
            remaining = deadline - time.monotonic()
            if state == expected or remaining <= 0:
                break
            time.sleep(min(.1, remaining))
        self._status = {"state": state, "error": None}
        # A live listener confirms startup. Stopping still requires the
        # manager's acknowledgement and a closed port.
        if failed and not (running and state == "active"):
            self._fail(f"motion_player_{action}_failed")
        if state == "unknown":
            self._fail("motion_player_status_unverifiable")
        if state != expected:
            self._fail(f"motion_player_{action}_timeout")
        if running:
            self.restart_pending = False
        return self.status()
