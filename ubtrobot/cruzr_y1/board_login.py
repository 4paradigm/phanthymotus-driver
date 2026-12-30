"""Login on the motion board of Cruzr Y1, for the teach card.

The arm's command buffer exists only on the motion board. The key to log in
with is entered once in the teach card's settings and kept in the robot's data,
readable by the driver only; it is never returned, logged or put in the image.
The first connection trusts the board and keeps its identity; every later one
checks that it is still that board. Same rules as the face card's login, from
which the handling of the key is taken.
"""
import os
import re
import stat
import subprocess
import tempfile
import time

ACCOUNT = '3rbadm'
BOARD = '192.168.1.112'
STORED = os.environ.get('CRUZR_Y1_BOARD_LOGIN_DIR', '/opt/phanthy-motus/data/cruzr_y1/board-login')
STORED_KEY = os.path.join(STORED, 'ssh_key')
STORED_KNOWN_HOSTS = os.path.join(STORED, 'known_hosts')
CHECK_TIMEOUT_S = 12
ARM_APP = 'walker-motion.manipulation_robot_app-1'
ARM_APP_READY = b'Components in robot are ready to enter the task loop'
ARM_APP_RESTART_TIMEOUT_S = 45
ARM_SSH_TIMEOUT_S = 20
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


class BoardError(Exception):
    """The board could not be asked. The reason is a short code in English naming
    what failed; it never holds a key."""

    def __init__(self, reason):
        super().__init__(reason)
        self.reason = reason


def key_present():
    return os.path.isfile(STORED_KEY)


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
    """Keep the private key entered in the teach card's settings, in a file only the driver can read.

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


def _identity_record():
    """The file that says what the board is, for every login to be checked against."""
    if os.path.isfile(STORED_KNOWN_HOSTS):
        return STORED_KNOWN_HOSTS
    try:
        asked = subprocess.run(['ssh-keyscan', '-T', '5', '-t', 'ed25519,ecdsa,rsa', BOARD],
                               stdin=subprocess.DEVNULL, capture_output=True, timeout=CHECK_TIMEOUT_S)
    except (subprocess.TimeoutExpired, OSError):
        raise BoardError('board_unreachable') from None
    said = [line for line in asked.stdout.splitlines() if line.strip() and not line.startswith(b'#')]
    if not said:
        raise BoardError('board_unreachable')
    return _keep(STORED_KNOWN_HOSTS, b'\n'.join(said) + b'\n', 0o644)


def kept_key():
    """The key file as it is, to put back should the board refuse a new one."""
    try:
        with open(STORED_KEY, 'rb') as handle:
            return handle.read()
    except OSError:
        return None


def put_back(key):
    if key is not None:
        _keep(STORED_KEY, key, 0o600)
    elif key_present():
        os.remove(STORED_KEY)


def ssh_command(command):
    """The program and arguments that run `command` on the board with the kept key."""
    if not key_present():
        raise BoardError('board_key_missing')
    if stat.S_IMODE(os.stat(STORED_KEY).st_mode) & 0o077:
        raise BoardError('board_key_not_private')
    return ['ssh', '-T', '-i', STORED_KEY, '-o', 'IdentitiesOnly=yes', '-o', 'BatchMode=yes',
            '-o', 'StrictHostKeyChecking=yes', '-o', 'UserKnownHostsFile=' + _identity_record(),
            # The driver's own record alone, not whatever the host may hold.
            '-o', 'GlobalKnownHostsFile=/dev/null', '-o', 'UpdateHostKeys=no',
            '-o', 'ConnectTimeout=8', '-o', 'LogLevel=ERROR', ACCOUNT + '@' + BOARD, command]


def check():
    """Log in once and do nothing. Raises BoardError naming what is wrong."""
    command = ssh_command('true')
    try:
        done = subprocess.run(command, stdin=subprocess.DEVNULL, capture_output=True, timeout=CHECK_TIMEOUT_S)
    except subprocess.TimeoutExpired:
        raise BoardError('board_did_not_answer') from None
    except OSError as exc:
        raise BoardError('ssh_failed:' + type(exc).__name__) from None
    if done.returncode:
        said = done.stderr.lower()
        raise BoardError(next((reason for words, reason in SSH_COMPLAINTS if words in said), 'ssh_failed:%d' % done.returncode))


def _run_board(command, timeout):
    try:
        return subprocess.run(ssh_command(command), stdin=subprocess.DEVNULL,
                              capture_output=True, timeout=timeout)
    except subprocess.TimeoutExpired:
        raise BoardError('board_did_not_answer') from None
    except OSError as exc:
        raise BoardError('ssh_failed:' + type(exc).__name__) from None


def restart_arm_app():
    """Restart the factory arm app so its planner reloads the current joint state.

    The arm's command buffers remain owned by the teach card while this runs.
    The app logs this line after it has re-subscribed to the joint feedback.
    """
    done = _run_board('sudo -n docker restart ' + ARM_APP, ARM_SSH_TIMEOUT_S)
    if done.returncode:
        raise BoardError('arm_app_restart_failed:%d' % done.returncode)
    started = _run_board("sudo -n docker inspect --format '{{.State.StartedAt}}' " + ARM_APP,
                         ARM_SSH_TIMEOUT_S)
    if started.returncode:
        raise BoardError('arm_app_start_time_unknown')
    since = started.stdout.decode().strip()
    if not since:
        raise BoardError('arm_app_start_time_unknown')
    deadline = time.monotonic() + ARM_APP_RESTART_TIMEOUT_S
    while time.monotonic() < deadline:
        logs = _run_board('sudo -n docker logs --since ' + since + ' ' + ARM_APP,
                          ARM_SSH_TIMEOUT_S)
        if logs.returncode == 0 and ARM_APP_READY in logs.stdout:
            return True
        time.sleep(0.5)
    raise BoardError('arm_app_not_ready')
