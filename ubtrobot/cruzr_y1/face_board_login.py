"""The motion board of Cruzr Y1, as the face card needs it.

The head screen hangs off the motion board's USB, so a file reaches the
screen only from there. For an upload or a delete the driver logs in on the
board and runs one step of the agent (face_board/agent.py), which does what is
to be done over adb and is gone when it is done. Nothing is installed on the
board and nothing of the driver stays there, apart from the agent's record of
the files it installed, in the maintenance account's own folder.

The driver logs in with a private key. It comes from one of two places: the
face card's settings, where a user enters it once and the driver keeps it in
the robot's data; or, when no key was entered, what the deployment mounts into
the driver's container. The board's identity, which every login is checked
against, is taken from what the deployment mounts, else from what was kept
after an earlier connection, else from the board itself at the first
connection: the first connection trusts the board, and every later one checks
that it is still that board.
"""
import json
import os
import re
import shlex
import stat
import subprocess
import tempfile
import time

ACCOUNT = '3rbadm'
# The board to log in on: its address on the robot's own network.
BOARD = (os.environ.get('CRUZR_Y1_FACE_BOARD') or '192.168.1.112').strip()
ADDRESS = re.compile(r'[A-Za-z0-9.-]+')
# What the deployment may mount for the driver: its key for the board (ssh_key)
# and the board's identity record (known_hosts), put on the host once per robot.
MOUNTED = '/run/cruzr-driver'
KEY_FILE = os.path.join(MOUNTED, 'ssh_key')
KNOWN_HOSTS = os.path.join(MOUNTED, 'known_hosts')
# What the driver keeps for itself, in the robot's data, which stays when its
# container is replaced: the key entered in the face card's settings (ssh_key),
# and the board's identity record (known_hosts) once the board has been seen.
# Its own folder, so that it is never the file the deployment mounts: the
# deployment's default puts that one in the robot's data too.
STORED = os.environ.get('CRUZR_Y1_FACE_BOARD_LOGIN_DIR', '/opt/phanthy-motus/data/cruzr_y1/face-board-login')
STORED_KEY = os.path.join(STORED, 'ssh_key')
STORED_KNOWN_HOSTS = os.path.join(STORED, 'known_hosts')
# The whole of a step on the board ends within this time, the first
# connection's asking for the board's identity and a second login included.
# A step takes a few seconds at most; this is well below the 60 s an
# actuator tool call may last.
STEP_TIMEOUT_S = 30
# A private key as it is written in a file, or as it is left after pasting
# without its line breaks.
PRIVATE_KEY = re.compile(r'-----BEGIN ([A-Z ]*PRIVATE KEY)-----(.*?)-----END \1-----', re.S)
# What ssh says for each way the login can fail.
SSH_COMPLAINTS = ((b'permission denied', 'driver_key_not_authorized'),
                  (b'host key verification failed', 'board_identity_mismatch'),
                  (b'host identification has changed', 'board_identity_mismatch'),
                  (b'connection timed out', 'board_unreachable'),
                  (b'connection refused', 'board_unreachable'),
                  (b'no route to host', 'board_unreachable'),
                  (b'network is unreachable', 'board_unreachable'))
# The agent, as it ships with the driver. It goes along with every step and is
# never kept on the board.
AGENT = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'face_board', 'agent.py')


class BoardError(Exception):
    """The board could not be asked. The reason is a short code in English naming
    what failed; it never holds a key."""

    def __init__(self, reason):
        super().__init__(reason)
        self.reason = reason


class AgentError(Exception):
    """The step ran on the board and could not be done. The reason is the agent's
    own code for what failed."""

    def __init__(self, reason):
        super().__init__(reason)
        self.reason = reason


def key_source():
    """Where the key to log in with comes from, for the card to tell:
    'card_settings', 'deployment' or 'none'."""
    for path, source in ((STORED_KEY, 'card_settings'), (KEY_FILE, 'deployment')):
        if os.path.isfile(path):
            return source
    return 'none'


def _keep(path, content, mode):
    """Write a file of the driver's own in one step, never briefly readable by others."""
    temporary = None
    try:
        os.makedirs(os.path.dirname(path), mode=0o700, exist_ok=True)
        fd, temporary = tempfile.mkstemp(dir=os.path.dirname(path))
        with os.fdopen(fd, 'wb') as handle:
            handle.write(content)
        os.chmod(temporary, mode)
        os.replace(temporary, path)
    except OSError:
        raise BoardError('driver_store_unwritable') from None
    finally:
        if temporary is not None and os.path.exists(temporary):
            try:
                os.remove(temporary)
            except OSError:
                pass
    return path


def store_key(text):
    """Keep the private key entered in the face card's settings, in a file only the driver can read.

    The text is taken as it comes from pasting: with the line breaks of the
    file it was in, or without them. A key is kept only when ssh finds it
    usable, so that a damaged one, or one protected by a passphrase, is
    refused here instead of failing on every login. Returns True when the key
    kept has changed.
    """
    found = PRIVATE_KEY.search(text) if isinstance(text, str) else None
    letters = re.sub(r'\s+', '', found.group(2)) if found else ''
    if not letters or not re.fullmatch(r'[A-Za-z0-9+/=]+', letters):
        raise BoardError('board_key_not_a_private_key')
    kind = found.group(1)
    key = ('-----BEGIN %s-----\n%s\n-----END %s-----\n'
           % (kind, '\n'.join(letters[i:i + 64] for i in range(0, len(letters), 64)), kind)).encode()
    fd, probe = tempfile.mkstemp()
    try:
        with os.fdopen(fd, 'wb') as handle:
            handle.write(key)
        try:
            # Nothing is read: a key protected by a passphrase is refused here
            # and now, instead of ssh-keygen asking for one.
            checked = subprocess.run(['ssh-keygen', '-y', '-P', '', '-f', probe], stdin=subprocess.DEVNULL,
                                     capture_output=True, timeout=20)
        except (subprocess.TimeoutExpired, OSError):
            raise BoardError('ssh_unavailable') from None
    finally:
        os.remove(probe)
    if checked.returncode != 0:
        raise BoardError('board_key_unusable')
    try:
        with open(STORED_KEY, 'rb') as handle:
            if handle.read() == key:
                return False
    except OSError:
        pass
    _keep(STORED_KEY, key, 0o600)
    return True


def remaining(deadline):
    """Seconds left of a step's budget, so that a slow board cannot take a call past its limit."""
    left = deadline - time.monotonic()
    if left <= 0:
        raise BoardError('board_did_not_answer')
    return left


def _identity_record(deadline=None):
    """The file that says what the board is, for every login to be checked against."""
    for path in (KNOWN_HOSTS, STORED_KNOWN_HOSTS):
        if os.path.isfile(path):
            return path
    try:
        asked = subprocess.run(['ssh-keyscan', '-T', '5', '-t', 'ed25519,ecdsa,rsa', BOARD],
                               capture_output=True, timeout=STEP_TIMEOUT_S if deadline is None else remaining(deadline))
    except (subprocess.TimeoutExpired, OSError):
        raise BoardError('board_unreachable') from None
    said = [line for line in asked.stdout.splitlines() if line.strip() and not line.startswith(b'#')]
    if not said:
        raise BoardError('board_unreachable')
    return _keep(STORED_KNOWN_HOSTS, b'\n'.join(said) + b'\n', 0o644)


def _usable(path):
    """A key file ssh will use: there, and for the driver's eyes only."""
    return os.path.isfile(path) and not stat.S_IMODE(os.stat(path).st_mode) & 0o077


def deployment_login(deadline=None):
    """The key the deployment mounts, with the board's identity record."""
    if not os.path.isfile(KEY_FILE):
        raise BoardError('driver_key_missing')
    if not _usable(KEY_FILE):
        # ssh will not use a key that others can read.
        raise BoardError('driver_key_not_private')
    return KEY_FILE, _identity_record(deadline)


def resolve(deadline=None):
    """The key to log in with, the board's identity record, and where the key comes from.

    The key entered in the face card's settings comes first; without one, the
    key the deployment mounts.
    """
    if not ADDRESS.fullmatch(BOARD):
        # Not an address a login can be sent to.
        raise BoardError('board_address_invalid')
    if os.path.isfile(STORED_KEY):
        if not _usable(STORED_KEY):
            raise BoardError('driver_key_not_private')
        return STORED_KEY, _identity_record(deadline), 'card_settings'
    key, identity = deployment_login(deadline)
    return key, identity, 'deployment'


def _ssh(command, key, identity, stdin=b'', timeout=STEP_TIMEOUT_S):
    """Run one command on the board as the maintenance account, with the driver's key. Returns what it printed."""
    try:
        done = subprocess.run(['ssh', '-T', '-i', key, '-o', 'IdentitiesOnly=yes', '-o', 'BatchMode=yes',
                               '-o', 'StrictHostKeyChecking=yes', '-o', 'UserKnownHostsFile=' + identity,
                               # The board is known by the driver's own record alone, not by whatever the
                               # host may hold for it.
                               '-o', 'GlobalKnownHostsFile=/dev/null',
                               '-o', 'UpdateHostKeys=no', '-o', 'ConnectTimeout=10', '-o', 'LogLevel=ERROR',
                               ACCOUNT + '@' + BOARD, command],
                              input=stdin, capture_output=True, timeout=timeout)
    except subprocess.TimeoutExpired:
        raise BoardError('board_did_not_answer') from None
    except OSError as exc:
        raise BoardError('ssh_failed:' + type(exc).__name__) from None
    if done.returncode != 0:
        said = done.stderr.lower()
        for words, reason in SSH_COMPLAINTS:
            if words in said:
                raise BoardError(reason) from None
        raise BoardError('ssh_failed:%d' % done.returncode) from None
    return done.stdout


def _read(path):
    try:
        with open(path, 'rb') as handle:
            return handle.read()
    except OSError:
        raise BoardError('driver_file_unreadable:' + path) from None


def _ask(command, key, identity, data, deadline):
    """One login on the board that runs the command; what the board answered, checked to be the agent's answer."""
    try:
        said = json.loads(_ssh(command, key, identity, b'' if data is None else data, timeout=remaining(deadline)))
    except ValueError:
        raise BoardError('board_answer_invalid') from None
    if not isinstance(said, dict) or type(said.get('ok')) is not bool:
        raise BoardError('board_answer_invalid')
    return said


def run(step, *arguments, data=None, deadline=None):
    """Run one step of the agent on the board; return what it answered.

    The agent's program goes with the step itself, so that nothing has to be
    on the board beforehand; a file to upload follows on the login's input.
    Raises BoardError when the board could not be asked or did not answer as
    the agent does, and AgentError when the step was run and could not be
    done. The reason names what failed.

    When the key entered in the card's settings is one the board does not
    take, and the deployment mounts a key of its own, that one is tried
    next: a key pasted by mistake must not shut the deployment's key out.
    """
    if deadline is None:
        deadline = time.monotonic() + STEP_TIMEOUT_S
    remaining(deadline)
    key, identity, source = resolve(deadline)
    command = ' '.join(['python3 -c', shlex.quote(_read(AGENT).decode('utf-8')), shlex.quote(step),
                        *(shlex.quote(argument) for argument in arguments)])
    try:
        said = _ask(command, key, identity, data, deadline)
    except BoardError as exc:
        if exc.reason != 'driver_key_not_authorized' or source != 'card_settings' or not os.path.isfile(KEY_FILE):
            raise
        key, identity = deployment_login(deadline)
        said = _ask(command, key, identity, data, deadline)
    if said['ok']:
        return said
    if not isinstance(said.get('error'), str) or not said['error']:
        raise BoardError('board_answer_invalid')
    raise AgentError(said['error'])
