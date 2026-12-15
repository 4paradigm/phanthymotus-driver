"""仅在一次 A3 实机遥操会话中交接 MDU 的 motion_player。"""

import errno
import json
import socket
import subprocess
import time


_MDU = "10.42.10.12"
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
    "agi@" + _MDU,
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


def _request(action):
    if action not in _COMMANDS:
        raise ValueError("invalid_motion_player_action")
    result = subprocess.run(
        [*_SSH, _COMMANDS[action]], stdin=subprocess.DEVNULL, stdout=subprocess.PIPE,
        stderr=subprocess.DEVNULL, env={"PATH": "/usr/bin:/bin"}, cwd="/", timeout=_SSH_TIMEOUT_S, check=True,
    )
    body, _, code = result.stdout.rstrip().rpartition(b"\n")
    if code != b"200" or len(body) > 8192:
        raise RuntimeError("motion_player_http_error")
    reply = json.loads(body)
    if not isinstance(reply, dict) or reply.get("status") != "success":
        raise RuntimeError("motion_player_request_rejected")


def _probe():
    # Only an explicit TCP refusal is evidence that the RPC listener is down.
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as sock:
            sock.settimeout(.2)
            code = sock.connect_ex((_MDU, 56444))
    except OSError:
        return "unknown"
    if code == 0:
        return "active"
    return "stopped" if code == errno.ECONNREFUSED else "unknown"


class MotionPlayerHandoff:
    """The caller serializes acquisition and restoration. Status is local only."""

    def __init__(self, enabled: bool):
        if type(enabled) is not bool:
            raise ValueError("invalid_motion_player_handoff_setting")
        self._status = {"enabled": enabled, "owned": False, "state": "unknown", "error": None}
        self._acquired = False

    @property
    def owned(self):
        return self._status["owned"]

    def status(self):
        return self._status.copy()

    def _fail(self, reason):
        self._status = {**self._status, "error": reason}
        raise RuntimeError(reason)

    def _observe(self):
        state = _probe()
        self._status = {**self._status, "state": state, "error": None}
        if state == "unknown":
            self._fail("motion_player_status_unverifiable")
        return state

    def _change(self, action):
        expected = "stopped" if action == "stop_app" else "active"
        # A lost response does not prove that the manager ignored the request.
        self._status = {**self._status, "owned": True, "state": "unknown", "error": None}
        failed = False
        try:
            _request(action)
        except (OSError, subprocess.SubprocessError, ValueError, RuntimeError):
            failed = True
        deadline = time.monotonic() + _TRANSITION_S
        while True:
            state = _probe()
            remaining = deadline - time.monotonic()
            if state == expected or remaining <= 0:
                break
            time.sleep(min(.1, remaining))
        self._status = {**self._status, "owned": state != "active", "state": state}
        # As in restore(), a live listener already satisfies handback. Taking
        # control still requires both the stop acknowledgement and a closed port.
        if failed and not (action == "start_app" and state == "active"):
            self._fail(f"motion_player_{action}_failed")
        if state == "unknown":
            self._fail("motion_player_status_unverifiable")
        if state != expected:
            self._fail(f"motion_player_{action}_timeout")

    def acquire(self):
        if self._acquired:
            return
        if self.owned:
            self._fail("motion_player_restore_pending")
        if self._observe() == "active":
            if not self._status["enabled"]:
                self._fail("motion_player_port_56444_still_listening")
            self._change("stop_app")
        self._acquired = True

    def restore(self):
        self._acquired = False
        if not self.owned:
            return
        if self._observe() == "stopped":
            self._change("start_app")
        else:
            self._status = {**self._status, "owned": False}
