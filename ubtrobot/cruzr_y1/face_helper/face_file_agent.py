#!/usr/bin/env python3
"""The driver's hands on the Cruzr Y1 motion board, for the face-file helper.

The helper has to run on the motion board, where the head screen's USB is, and
the driver runs on the external host. So each time the driver wants something
done on the board, it logs in as the maintenance account and runs this program
there: `python3 - <step> <port> <address>`, with this file on its standard
input; the address is the board's own, where the helper listens. Nothing
of it stays on the board.

It changes only two things. One is the helper's program, kept at
~/driver-face-helper/face_file_helper.py. The other is the helper it started
itself: when it starts one, it writes the process's number and the moment it
started down in ~/driver-face-helper/started.txt, and a process counts as that
helper only while both are the ones written down. So a process that merely got
the same number later is never touched, and a helper put on the board by other
means is left alone. The helper's own files, its token and its record of what
it installed under ~/face-helper, are read here and written by the helper
itself.

Every step ends by printing one line of JSON with what it found on the board:

  digest  SHA-256 of the program there, or "none" when there is none
  pid     number of the helper the agent started, or "" when it does not run
  port    "in_use" when something listens on the helper's port at that address
  token   the helper's token, or "" when the board has none

The steps are: check, which reports; stop, which ends the helper the agent
started; and start, which starts one when it does not run and the port is
free, and waits until it listens.
"""
import hashlib
import json
import os
import signal
import socket
import subprocess
import sys
import time

# All under the maintenance account's home. The driver writes the program to
# the first path before it asks for the start step.
PROGRAM = 'driver-face-helper/face_file_helper.py'
# Where the agent writes down the helper it started.
NOTE = 'driver-face-helper/started.txt'
# Where the helper keeps its token, however the helper was started.
TOKEN = 'face-helper/token'
# How long to wait for a started helper to listen on its port. Python takes
# some five seconds to come up on the board, so this is well above that.
LISTEN_WAIT_S = 15.0
# How long a helper that was asked to end may take before it is forced.
STOP_WAIT_S = 3.0


def path(name, home=None):
    return os.path.join(home or os.path.expanduser('~'), *name.split('/'))


def identity(pid):
    """When a process started and whether it still runs, as the system tells it.

    None when there is no such process or it cannot be seen. The second value
    is the process's state, which is 'Z' for one that has ended and only waits
    to be collected.
    """
    try:
        with open('/proc/%d/stat' % pid) as handle:
            fields = handle.read().rsplit(') ', 1)[1].split()
    except (OSError, ValueError):
        return None
    if len(fields) < 20:
        return None
    return fields[19], fields[0]


def helper_pids(home=None):
    """The helper the agent started, while it runs: the process it wrote down when it started it."""
    try:
        with open(path(NOTE, home)) as handle:
            number, started = handle.read().split()
    except (OSError, ValueError):
        return []
    pid = int(number)
    found = identity(pid)
    if found is None or found[1] == 'Z' or found[0] != started:
        # Gone, ended but not yet collected, or another process that only has the number.
        return []
    return [pid]


def note_down(pid, home=None):
    """Write down the helper that was just started: its number, and when it started."""
    found = identity(pid)
    with open(path(NOTE, home), 'w') as handle:
        handle.write('%d %s\n' % (pid, found[0] if found else '-'))


def listening(port, address='0.0.0.0'):
    """Whether something on the board listens on this port at this address, as the helper binds it.

    The address is the one the helper was told to listen on: a helper that
    listens on the board's own address does not keep others from binding the
    same port on other addresses.
    """
    probe = socket.socket()
    # As the helper does, so that a port with only closed connections left on
    # it counts as free.
    probe.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    try:
        probe.bind((address, port))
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


def state(port, home=None, address='0.0.0.0'):
    """What is on the board; the port is looked at at the address the helper listens on."""
    running = helper_pids(home)
    try:
        with open(path(TOKEN, home)) as handle:
            token = handle.read().strip()
    except (OSError, UnicodeDecodeError):
        token = ''
    return {'digest': digest_of(path(PROGRAM, home)), 'pid': running[0] if running else '',
            'port': 'in_use' if listening(port, address) else 'free', 'token': token}


def stop(port, home=None, address='0.0.0.0'):
    """End the helper the agent started, and wait until it is gone and its port is free."""
    ending = helper_pids(home)
    for way in (signal.SIGTERM, signal.SIGKILL):
        for pid in helper_pids(home):
            try:
                os.kill(pid, way)
            except OSError:
                pass
        deadline = time.monotonic() + STOP_WAIT_S
        while helper_pids(home) and time.monotonic() < deadline:
            time.sleep(0.05)
    if ending:
        # The system lets go of the port a moment after the helper is gone.
        deadline = time.monotonic() + LISTEN_WAIT_S
        while listening(port, address) and time.monotonic() < deadline:
            time.sleep(0.05)
    return state(port, home, address)


def start(port, home=None, address='0.0.0.0'):
    """Start the helper when the agent's helper does not run and its port is free; wait until it listens.

    address is the board's own address, for the helper to listen on that
    address only; 0.0.0.0 lets it listen on every interface.
    """
    bind = '' if address == '0.0.0.0' else address
    if not helper_pids(home) and not listening(port, address):
        # In a session of its own and tied to nothing of the login that
        # started it, so that it goes on when the login ends.
        process = subprocess.Popen([sys.executable, path(PROGRAM, home)], stdin=subprocess.DEVNULL,
                                   stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                                   start_new_session=True, close_fds=True,
                                   env=dict(os.environ, FACE_HELPER_BIND=bind) if bind else None)
        note_down(process.pid, home)
        deadline = time.monotonic() + LISTEN_WAIT_S
        while not listening(port, address) and time.monotonic() < deadline:
            time.sleep(0.1)
    return state(port, home, address)


STEPS = {'check': state, 'stop': stop, 'start': start}


def main():
    step, port = sys.argv[1], int(sys.argv[2])
    address = sys.argv[3] if len(sys.argv) > 3 else '0.0.0.0'
    found = STEPS[step](port, address=address)
    print(json.dumps(found))
    return 0


if __name__ == '__main__':
    sys.exit(main())
