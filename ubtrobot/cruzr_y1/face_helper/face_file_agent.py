#!/usr/bin/env python3
"""The driver's hands on the Cruzr Y1 motion board, for the face-file helper.

The helper has to run on the motion board, where the head screen's USB is, and
the driver runs on the external host. So each time the driver wants something
done on the board, it logs in as the maintenance account and runs this program
there: `python3 - <step> <port>`, with this file on its standard input. Nothing
of it stays on the board.

It changes only two things: the helper's program, kept at
~/driver-face-helper/face_file_helper.py, and helper processes that were
started from that program. A helper put on the board by other means is left
alone. The helper's own files, its token and its record of what it installed
under ~/face-helper, are read here and written by the helper itself.

Every step ends by printing one line of JSON with what it found on the board:

  digest  SHA-256 of the program there, or "none" when there is none
  pid     process id of a helper started from that program, or ""
  port    "in_use" when something on the board listens on the helper's port
  token   the helper's token, or "" when the board has none

The steps are: check, which reports; stop, which ends the helpers started from
the program; and start, which starts one when none runs and the port is free,
and waits until it listens.
"""
import hashlib
import json
import os
import signal
import socket
import subprocess
import sys
import time

# Both under the maintenance account's home. The driver writes the program to
# the first path before it asks for the start step.
PROGRAM = 'driver-face-helper/face_file_helper.py'
# Where the helper keeps its token, however the helper was started.
TOKEN = 'face-helper/token'
# How long to wait for a started helper to listen on its port.
LISTEN_WAIT_S = 5.0
# How long a helper that was asked to end may take before it is forced.
STOP_WAIT_S = 3.0


def path(name, home=None):
    return os.path.join(home or os.path.expanduser('~'), *name.split('/'))


def helper_pids(program):
    """The processes that were started as `python3 <program>`."""
    found = []
    for entry in os.listdir('/proc'):
        if not entry.isdigit():
            continue
        try:
            with open('/proc/' + entry + '/cmdline', 'rb') as handle:
                words = handle.read().split(b'\0')
        except OSError:
            continue
        if len(words) > 1 and os.path.basename(words[0]).startswith(b'python') and words[1] == program.encode():
            found.append(int(entry))
    return found


def listening(port):
    """Whether something on the board listens on this port, as the helper binds it."""
    probe = socket.socket()
    # As the helper does, so that a port with only closed connections left on
    # it counts as free.
    probe.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    try:
        probe.bind(('0.0.0.0', port))
    except OSError:
        probe.close()
        return True
    probe.close()
    return False


def digest_of(program):
    try:
        with open(program, 'rb') as handle:
            return hashlib.sha256(handle.read()).hexdigest()
    except OSError:
        return 'none'


def state(port, home=None):
    """What is on the board."""
    program = path(PROGRAM, home)
    running = helper_pids(program)
    try:
        with open(path(TOKEN, home)) as handle:
            token = handle.read().strip()
    except (OSError, UnicodeDecodeError):
        token = ''
    return {'digest': digest_of(program), 'pid': running[0] if running else '',
            'port': 'in_use' if listening(port) else 'free', 'token': token}


def stop(port, home=None):
    """End the helpers started from the program, and wait until they are gone and their port is free."""
    program = path(PROGRAM, home)
    ended = bool(helper_pids(program))
    for ending in (signal.SIGTERM, signal.SIGKILL):
        for pid in helper_pids(program):
            try:
                os.kill(pid, ending)
            except OSError:
                pass
        deadline = time.monotonic() + STOP_WAIT_S
        while helper_pids(program) and time.monotonic() < deadline:
            time.sleep(0.05)
    if ended:
        # The system lets go of the port a moment after the helper is gone.
        deadline = time.monotonic() + LISTEN_WAIT_S
        while listening(port) and time.monotonic() < deadline:
            time.sleep(0.05)
    return state(port, home)


def start(port, home=None, screen=''):
    """Start the helper when none started by the driver runs and its port is free; wait until it listens.

    screen is the head screen's adb serial for a board that has more than one
    adb device; it is empty where the screen is the only one.
    """
    program = path(PROGRAM, home)
    if not helper_pids(program) and not listening(port):
        # In a session of its own and tied to nothing of the login that
        # started it, so that it goes on when the login ends.
        subprocess.Popen([sys.executable, program], stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL,
                         stderr=subprocess.DEVNULL, start_new_session=True, close_fds=True,
                         env=dict(os.environ, FACE_HELPER_SCREEN=screen) if screen else None)
        deadline = time.monotonic() + LISTEN_WAIT_S
        while not listening(port) and time.monotonic() < deadline:
            time.sleep(0.1)
    return state(port, home)


STEPS = {'check': state, 'stop': stop, 'start': start}


def main():
    step, port = sys.argv[1], int(sys.argv[2])
    screen = sys.argv[3] if len(sys.argv) > 3 else ''
    found = start(port, screen=screen) if step == 'start' else STEPS[step](port)
    print(json.dumps(found))
    return 0


if __name__ == '__main__':
    sys.exit(main())
