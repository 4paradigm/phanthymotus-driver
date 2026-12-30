"""Run a home move on the motion board through the teach card's board login.

Home is a direct position-control move, not the factory avatar/avatar_downward
task. After the card has written the command buffers directly, the factory
planner's tracked state can remain at the old pose; asking the factory preset
during that time plans from home to home and moves nothing.
"""

import subprocess
import threading

import board_login
from board_follow import (
    MAX_COMMAND_BYTES,
    BoardFollow,
    BoardFollowError,
    _payload,
    _remote_command,
)

BoardHomeError = BoardFollowError
HOME_TIMEOUT_S = 600.0
BIAS_TIMEOUT_S = 600.0


class BoardHome(BoardFollow):
    """One home session on the motion board. start() it, read events, then stop() it."""

    def __init__(self, urdf, *, popen=subprocess.Popen):
        super().__init__(urdf, popen=popen)

    def start(self):
        payload = _payload(self.urdf)
        try:
            command = board_login.ssh_command(
                _remote_command(payload, int(HOME_TIMEOUT_S), 'home_runner.py', ''))
        except board_login.BoardError as exc:
            raise BoardHomeError(exc.reason) from None
        if len(command[-1].encode()) > MAX_COMMAND_BYTES:
            raise BoardHomeError('payload_too_large')
        try:
            self.process = self.popen(command, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                      stderr=subprocess.PIPE, text=True, bufsize=1)
        except OSError as exc:
            raise BoardHomeError('ssh_failed:' + type(exc).__name__) from None
        self.out_thread = threading.Thread(target=self._read_stdout, name='cruzr-home-out', daemon=True)
        self.out_thread.start()
        threading.Thread(target=self._read_stderr, name='cruzr-home-err', daemon=True).start()
        self.heartbeat_thread = threading.Thread(target=self._heartbeat, name='cruzr-home-ping', daemon=True)
        self.heartbeat_thread.start()


class BoardBiasCalibration(BoardFollow):
    """One pose-bias calibration session on the motion board."""

    def __init__(self, urdf, *, popen=subprocess.Popen):
        super().__init__(urdf, popen=popen)

    def start(self, side):
        if side not in ('left', 'right'):
            raise BoardHomeError('invalid_side')
        payload = _payload(self.urdf)
        try:
            command = board_login.ssh_command(
                _remote_command(payload, int(BIAS_TIMEOUT_S), 'bias_runner.py', side))
        except board_login.BoardError as exc:
            raise BoardHomeError(exc.reason) from None
        if len(command[-1].encode()) > MAX_COMMAND_BYTES:
            raise BoardHomeError('payload_too_large')
        try:
            self.process = self.popen(command, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                      stderr=subprocess.PIPE, text=True, bufsize=1)
        except OSError as exc:
            raise BoardHomeError('ssh_failed:' + type(exc).__name__) from None
        self.out_thread = threading.Thread(target=self._read_stdout, name='cruzr-bias-out', daemon=True)
        self.out_thread.start()
        threading.Thread(target=self._read_stderr, name='cruzr-bias-err', daemon=True).start()
        self.heartbeat_thread = threading.Thread(target=self._heartbeat, name='cruzr-bias-ping', daemon=True)
        self.heartbeat_thread.start()
