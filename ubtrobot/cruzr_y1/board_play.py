"""Runs a recorded trajectory on the motion board, through the teach card's board login.

The trajectory is uploaded into the factory motion container once, under a
temporary name. A second SSH session starts ``play_runner.py``, which reads the
file, checks the arm state and writes position targets at the recording's
speed. The card keeps that session alive with the same ping/stop protocol as
hand-guiding; losing the connection or the card ends the session.
"""
import base64
import json
import math
import subprocess
import threading
import uuid

import board_login
from board_follow import (
    CONTAINER_PATTERN,
    MAX_COMMAND_BYTES,
    BoardFollow,
    BoardFollowError,
    _payload,
    _remote_command,
)

BoardPlayError = BoardFollowError
MAX_PLAY_SECONDS = 2400.0


class BoardPlay(BoardFollow):
    """One playback session. start() it, read events, then stop() it."""

    def __init__(self, urdf, *, popen=subprocess.Popen, run=subprocess.run):
        super().__init__(urdf, popen=popen)
        self.run = run

    def start(self, record, share, seconds):
        if not isinstance(share, (int, float)) or isinstance(share, bool) or not math.isfinite(share) \
                or not 0 < share <= 4:
            raise BoardPlayError('invalid_speed_share')
        if not 0 < seconds <= MAX_PLAY_SECONDS:
            raise BoardPlayError('invalid_seconds')
        if not isinstance(record, dict) or not record.get('arms') or not record.get('points'):
            raise BoardPlayError('invalid_trajectory')
        remote_path = '/tmp/y1play-%s.json' % uuid.uuid4().hex
        data = json.dumps(record, separators=(',', ':')).encode('utf-8')
        payload = _payload(self.urdf)
        try:
            command = board_login.ssh_command(_remote_command(
                payload, int(seconds) + 10, 'play_runner.py', '%g %s' % (share, remote_path)))
        except board_login.BoardError as exc:
            raise BoardPlayError(exc.reason) from None
        if len(command[-1].encode()) > MAX_COMMAND_BYTES:
            raise BoardPlayError('payload_too_large')
        try:
            self._upload(remote_path, data)
        except board_login.BoardError as exc:
            raise BoardPlayError(exc.reason) from None
        try:
            self.process = self.popen(command, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                      stderr=subprocess.PIPE, text=True, bufsize=1)
        except OSError as exc:
            raise BoardPlayError('ssh_failed:' + type(exc).__name__) from None
        self.out_thread = threading.Thread(target=self._read_stdout, name='cruzr-play-out', daemon=True)
        self.out_thread.start()
        threading.Thread(target=self._read_stderr, name='cruzr-play-err', daemon=True).start()
        self.heartbeat_thread = threading.Thread(target=self._heartbeat, name='cruzr-play-ping', daemon=True)
        self.heartbeat_thread.start()

    def _upload(self, path, data):
        script = (
            'set -eu\n'
            'D=docker\n'
            '$D ps >/dev/null 2>&1 || D="sudo -n docker"\n'
            'C=$($D ps --format "{{.Names}}" | grep -m1 "%s" || true)\n'
            '[ -n "$C" ] || { echo no_motion_container >&2; exit 2; }\n'
            '$D exec -i "$C" sh -c \'cat > %s\'\n'
        ) % (CONTAINER_PATTERN, path)
        command = board_login.ssh_command(
            'sh -c "$(echo %s | base64 -d)"' % base64.b64encode(script.encode()).decode('ascii'))
        try:
            done = self.run(command, input=data, stdout=subprocess.PIPE, stderr=subprocess.PIPE, timeout=60)
        except (OSError, subprocess.TimeoutExpired) as exc:
            raise BoardPlayError('trajectory_upload_failed:' + type(exc).__name__) from None
        if done.returncode != 0:
            error = done.stderr or b''
            if isinstance(error, bytes):
                error = error.decode('utf-8', 'replace')
            raise BoardPlayError('trajectory_upload_failed:' + str(error)[-160:].strip())
