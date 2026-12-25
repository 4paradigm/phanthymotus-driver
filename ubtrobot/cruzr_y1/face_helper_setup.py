"""Put the face-file helper on the motion board from the driver, so that no one has to install it by hand.

The helper is a small service that copies expression files to and from the
head screen. It has to run on the motion board, where the screen's USB is. The
face card sees to it itself each time the driver comes up.

What is done, each step only when the step before found it not done:

1. look at the board: is the helper's program there, and is it this driver's;
   is a helper started by the driver running; is its port in use;
2. when the program there is not this driver's, end the helpers started from
   it and write the program there;
3. when no helper of the driver's runs and the port is free, start one and
   wait until it listens;
4. bring the helper's token back.

A helper that was put on the board by other means, and listens on the port,
is used as it is: the helper keeps one token and one record of what it
installed per account, so it makes no difference which helper runs.

The driver logs in with a private key. It comes from one of two places: the
face card's settings, where a user enters it once and the driver keeps it in
the robot's data; or, when no key was entered, what the deployment mounts into
the driver's container. The board's identity, which every login is checked
against, is taken from what the deployment mounts, else from what was kept
after an earlier connection, else from the board itself at the first
connection: the first connection trusts the board, and every later one checks
that it is still that board.
"""
import hashlib
import json
import os
import re
import shutil
import stat
import subprocess
import tempfile
import urllib.parse

ACCOUNT = '3rbadm'
PORT = 18760
# The board the driver logs in on is the board the helper is asked for: both
# are named by the helper's address, so that they cannot point at two boards.
BOARD = urllib.parse.urlsplit(
    os.environ.get('CRUZR_Y1_FACE_HELPER_URL', 'http://192.168.1.112:%d' % PORT)).hostname or '192.168.1.112'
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
STORED = os.environ.get('CRUZR_Y1_FACE_HELPER_LOGIN_DIR', '/opt/phanthy-motus/data/cruzr_y1/face-helper-login')
STORED_KEY = os.path.join(STORED, 'ssh_key')
STORED_KNOWN_HOSTS = os.path.join(STORED, 'known_hosts')
# A step on the board takes under a second, except the start, which may wait
# five seconds for the helper to listen.
STEP_TIMEOUT_S = 30
TOKEN = re.compile(r'[0-9a-f]{64}\Z')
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


class HelperSetupError(Exception):
    """The helper could not be put on the board. The reason is a short code in
    English naming what failed; it never holds a key or a token."""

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
        raise HelperSetupError('driver_store_unwritable') from None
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
        raise HelperSetupError('board_key_not_a_private_key')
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
            raise HelperSetupError('ssh_unavailable') from None
    finally:
        os.remove(probe)
    if checked.returncode != 0:
        raise HelperSetupError('board_key_unusable')
    try:
        with open(STORED_KEY, 'rb') as handle:
            if handle.read() == key:
                return False
    except OSError:
        pass
    _keep(STORED_KEY, key, 0o600)
    return True


def _identity_record():
    """The file that says what the board is, for every login to be checked against."""
    for path in (KNOWN_HOSTS, STORED_KNOWN_HOSTS):
        if os.path.isfile(path):
            return path
    try:
        asked = subprocess.run(['ssh-keyscan', '-T', '5', '-t', 'ed25519,ecdsa,rsa', BOARD],
                               capture_output=True, timeout=30)
    except (subprocess.TimeoutExpired, OSError):
        raise HelperSetupError('board_unreachable') from None
    said = [line for line in asked.stdout.splitlines() if line.strip() and not line.startswith(b'#')]
    if not said:
        raise HelperSetupError('board_unreachable')
    return _keep(STORED_KNOWN_HOSTS, b'\n'.join(said) + b'\n', 0o644)


def resolve():
    """The key to log in with, the board's identity record, and where the key comes from.

    The key entered in the face card's settings comes first; without one, the
    key the deployment mounts.
    """
    if not re.fullmatch(r'[A-Za-z0-9.-]+', BOARD):
        # Not an address a login can be sent to, as the helper's address names it.
        raise HelperSetupError('board_address_invalid')
    for path, source in ((STORED_KEY, 'card_settings'), (KEY_FILE, 'deployment')):
        if os.path.isfile(path):
            if stat.S_IMODE(os.stat(path).st_mode) & 0o077:
                # ssh will not use a key that others can read.
                raise HelperSetupError('driver_key_not_private')
            return path, _identity_record(), source
    # The reason ends here; the card's README says where a key is entered.
    raise HelperSetupError('driver_key_missing')


def _ssh(command, key, identity, stdin=None):
    """Run one command on the board as the maintenance account, with the driver's key. Returns what it printed."""
    try:
        done = subprocess.run(['ssh', '-T', '-i', key, '-o', 'IdentitiesOnly=yes', '-o', 'BatchMode=yes',
                               '-o', 'StrictHostKeyChecking=yes', '-o', 'UserKnownHostsFile=' + identity,
                               '-o', 'UpdateHostKeys=no', '-o', 'ConnectTimeout=10', '-o', 'LogLevel=ERROR',
                               ACCOUNT + '@' + BOARD, command],
                              input=stdin, capture_output=True, timeout=STEP_TIMEOUT_S)
    except subprocess.TimeoutExpired:
        raise HelperSetupError('board_did_not_answer') from None
    except OSError as exc:
        raise HelperSetupError('ssh_failed:' + type(exc).__name__) from None
    if done.returncode != 0:
        said = done.stderr.lower()
        for words, reason in SSH_COMPLAINTS:
            if words in said:
                raise HelperSetupError(reason) from None
        raise HelperSetupError('ssh_failed:%d' % done.returncode) from None
    return done.stdout


def _read(path):
    try:
        with open(path, 'rb') as handle:
            return handle.read()
    except OSError:
        raise HelperSetupError('driver_file_unreadable:' + path) from None


def _board(step, agent_path, key, identity):
    """Run one step of the agent (face_file_agent.py) on the board; return what it found."""
    try:
        # The board's own address goes along: the helper listens on it, and the
        # port is looked at there.
        command = 'python3 - %s %d %s' % (step, PORT, BOARD)
        found = json.loads(_ssh(command, key, identity, _read(agent_path)))
    except ValueError:
        raise HelperSetupError('board_answer_invalid') from None
    if (not isinstance(found, dict) or not isinstance(found.get('digest'), str)
            or not isinstance(found.get('port'), str) or not isinstance(found.get('token'), str)
            or not (found.get('pid') == '' or type(found.get('pid')) is int)):
        raise HelperSetupError('board_answer_invalid')
    return found


def ensure_helper(program_path):
    """Have the helper listening on the board, and bring its token back.

    program_path is the helper's program as it ships with the driver, next to
    the agent. Returns the token as text. Raises HelperSetupError, with a
    reason naming the step that failed.
    """
    key, identity, _ = resolve()
    program = _read(program_path)
    agent_path = os.path.join(os.path.dirname(program_path), 'face_file_agent.py')
    found = _board('check', agent_path, key, identity)
    started = False
    if found['digest'] != hashlib.sha256(program).hexdigest():
        if found['pid']:
            # It runs the old program. It is ended first: were the driver to
            # stop in between, the next start finds the old program on the
            # board and begins again, instead of leaving the old one running.
            found = _board('stop', agent_path, key, identity)
        _ssh('mkdir -p -m 700 driver-face-helper && cat > driver-face-helper/face_file_helper.py', key, identity, program)
        found = _board('start', agent_path, key, identity)
        started = True
        if found['digest'] != hashlib.sha256(program).hexdigest():
            raise HelperSetupError('helper_program_not_written')
    elif not found['pid'] and found['port'] == 'free':
        found = _board('start', agent_path, key, identity)
        started = True
    if started and found['port'] != 'in_use':
        # A token left by an earlier helper says nothing about this one.
        raise HelperSetupError('helper_did_not_start')
    if TOKEN.fullmatch(found['token']):
        return found['token']
    if found['port'] == 'in_use' and not found['pid']:
        # Something else listens on the port, and no helper of this account
        # has ever made a token: that is not a helper.
        raise HelperSetupError('helper_port_in_use')
    raise HelperSetupError('helper_token_missing')
