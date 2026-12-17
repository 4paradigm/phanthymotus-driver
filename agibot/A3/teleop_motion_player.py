"""A3 实机遥操会话与 MDU motion_player 之间的交接。"""

import errno
from ipaddress import IPv4Address
import json
import socket
import subprocess
import time


def mdu_address(value):
    """Only a concrete IPv4 literal from the driver's rpc.mdu is a live target."""
    try:
        address = IPv4Address(value) if isinstance(value, str) else None
    except ValueError:
        address = None
    if (address is None or address.is_unspecified or address.is_loopback
            or address.is_multicast or address.is_reserved):
        raise ValueError("invalid_rpc_mdu")
    return str(address)


MDU_ENV = "A3_TELEOP_MDU"
AUTHORITY_AGE_NS = 500_000_000
PROBE_PERIOD_S = .2
PROBE_TIMEOUT_S = .2
EXTERNAL_QUIET_NS = 1_000_000_000

# MDU allows 10 s for StopProcess. The RPC port can close several seconds
# before that request completes, while the manager still rejects start_app.
_APP_REQUEST_S = 12
_SSH_TIMEOUT_S = _APP_REQUEST_S + 3  # 2 s connect timeout plus process overhead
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


def _request(action, host):
    if action not in _COMMANDS:
        raise ValueError("invalid_motion_player_action")
    result = subprocess.run(
        [*_SSH, "agi@" + mdu_address(host), _COMMANDS[action]], stdin=subprocess.DEVNULL, stdout=subprocess.PIPE,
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
    host = mdu_address(host)
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as sock:
            sock.settimeout(PROBE_TIMEOUT_S)
            code = sock.connect_ex((host, 56444))
    except OSError:
        return "unknown"
    if code == 0:
        return "active"
    return "closed" if code == errno.ECONNREFUSED else "unknown"


class PlayerListening(ValueError):
    """The listener has returned. A previous stop acknowledgement is no longer valid."""


def require_closed_listener(host):
    """Veto a live handoff. This probe alone never establishes one."""
    state = _probe(host)
    if state == "active":
        raise PlayerListening("motion_player_port_56444_still_listening")
    if state != "closed":
        raise ValueError("motion_player_status_unverifiable")
    return True


class MotionPlayer:
    """The caller serializes operations. Only set_running can send a request."""

    def __init__(self, host):
        self.host = host
        self._status = {"state": "unknown", "error": None}
        self.restart_pending = False

    def status(self):
        return self._status.copy()

    def _fail(self, reason):
        self._status = {**self._status, "error": reason}
        raise RuntimeError(reason)

    def set_running(self, running: bool):
        if type(running) is not bool:
            raise RuntimeError("invalid_motion_player_running")
        initial = _probe(self.host)
        self._status = {"state": "unknown", "error": None}
        if initial not in ("active", "closed"):
            self._fail("motion_player_status_unverifiable")
        if running and initial == "active":
            self._status["state"] = "active"
            self.restart_pending = False
            return self.status()

        # Even an initially closed listener needs a fresh manager receipt.
        # If startup fails, do not turn on a service we never saw running.
        if not running and initial == "active":
            self.restart_pending = True
        expected = "active" if running else "closed"
        action = "start_app" if running else "stop_app"
        # A lost response does not prove that the manager ignored the request.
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
        if state == "active":
            self._status["state"] = "active"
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
        else:
            self._status["state"] = "stopped"
        return self.status()
