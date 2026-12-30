"""Runs a hand-guiding session on the motion board, through the teach card's board login.

The arm's command buffer exists only on the motion board, so the session runs
there, inside the factory motion container, through one SSH connection. One
or both arms can be guided in a session. The
card sends ``stop`` on that connection's stdin to end it; closing the
connection or the driver going away ends it the same way. Nothing is written to
the robot until a session has been started, and ending a session leaves the arm
under position control at the targets last written.

Like the factory's freedrive mode, the session is kept alive by a command from
the card: the card writes a ping line on stdin every HEARTBEAT_SEND_S, and the
runner ends the session if that stream stops. Losing the connection has the
same effect.
"""
import base64
import io
import json
import queue
import subprocess
import tarfile
import threading
from pathlib import Path

import board_login
from arm_follow import FOLLOW_JOINTS

HERE = Path(__file__).resolve().parent
RESOURCE = HERE / 'resource'
# Files copied into the motion container's temporary folder for one session.
FILES = ('follow_runner.py', 'play_runner.py', 'home_runner.py', 'bias_runner.py', 'arm_home.py', 'arm_follow.py',
         'arm_model.py', 'arm_collision.py', 'joint_contract.py', 'armlink.py', 'wrist_coupling.py')
CONTAINER_PATTERN = '^walker-motion\\.manipulation_robot_app-'
STOP_TIMEOUT_S = 5.0
HEARTBEAT_SEND_S = 0.2
MAX_SECONDS = 600.0
# One SSH command carries the script and, encoded, the files; keep it well under
# the packet size the SSH server accepts for an exec request.
MAX_COMMAND_BYTES = 60000


class BoardFollowError(Exception):
    """The board session could not be started or its end could not be confirmed."""

    def __init__(self, reason):
        super().__init__(reason)
        self.reason = reason


def _payload(urdf_text, bias_table=None):
    """The files one session needs, as a compressed tar in base64."""
    if not isinstance(urdf_text, str) or '<robot' not in urdf_text:
        raise BoardFollowError('arm_urdf_unavailable')
    buffer = io.BytesIO()
    with tarfile.open(fileobj=buffer, mode='w:gz') as archive:
        def add(name, data):
            info = tarfile.TarInfo(name)
            info.size = len(data)
            info.mode = 0o644
            info.mtime = 0
            archive.addfile(info, io.BytesIO(data))
        for name in FILES:
            folder = RESOURCE if name in (
                'follow_runner.py', 'play_runner.py', 'home_runner.py', 'bias_runner.py') else HERE
            add(name, (folder / name).read_bytes())
        arm_link_so = RESOURCE / 'arm_link.so'
        if arm_link_so.is_file():
            add('arm_link.so', arm_link_so.read_bytes())
        else:
            # The image normally ships the prebuilt arm_link.so. This fallback
            # only works if the factory motion container still has gcc.
            add('arm_link.c', (RESOURCE / 'arm_link.c').read_bytes())
        add('cruzr_y1.urdf', urdf_text.encode())
        if bias_table is not None:
            add('bias_table.json', json.dumps(bias_table, ensure_ascii=False).encode())
    return base64.b64encode(buffer.getvalue()).decode('ascii')


def _remote_command(payload_b64, timeout_s, runner, arguments):
    """The command to hand to ssh: decode the script, run one runner, keep stdin for stop."""
    inner = (
        'set -eu; '
        'T=$(mktemp -d /tmp/y1follow.XXXXXX); '
        'trap "rm -rf $T" EXIT; '
        'cd "$T"; '
        'echo %s | base64 -d | tar xzmf -; '
        'if [ ! -f arm_link.so ]; then gcc -O2 -Wall -Wextra -shared -fPIC -o arm_link.so arm_link.c -lpthread; fi; '
        'PYTHONDONTWRITEBYTECODE=1 timeout --signal=TERM %d python3 -u %s "$T" %s'
    ) % (payload_b64, int(timeout_s), runner, arguments)
    outer = (
        'set -eu\n'
        'D=docker\n'
        '$D ps >/dev/null 2>&1 || D="sudo -n docker"\n'
        'C=$($D ps --format "{{.Names}}" | grep -m1 "%s" || true)\n'
        '[ -n "$C" ] || { echo no_motion_container >&2; exit 2; }\n'
        '$D exec -i "$C" bash -c \'%s\'\n'
    ) % (CONTAINER_PATTERN, inner)
    return 'sh -c "$(echo %s | base64 -d)"' % base64.b64encode(outer.encode()).decode('ascii')


def _remote(payload_b64, seconds, side, joint='all'):
    """The command to hand to ssh: decode the script, run it, keep stdin for stop."""
    arguments = '%g %s' % (seconds, side)
    if joint != 'all':
        arguments += ' ' + joint
    return _remote_command(payload_b64, int(seconds) + 10, 'follow_runner.py', arguments)


class BoardFollow:
    """One session on the motion board. start() it, read events, then stop() it."""

    def __init__(self, urdf, *, popen=subprocess.Popen):
        self.urdf = urdf
        self.popen = popen
        self.process = None
        self.events = queue.Queue()
        self.logs = []
        self.ended = None
        self.lock = threading.Lock()
        self.stdin_lock = threading.Lock()
        self.out_thread = None
        self.heartbeat_stop = threading.Event()
        self.heartbeat_thread = None

    def start(self, seconds=120.0, side='left', joint='all', bias_table=None):
        if not 0 < seconds <= MAX_SECONDS:
            raise BoardFollowError('invalid_seconds')
        if side not in ('left', 'right', 'both'):
            raise BoardFollowError('invalid_side')
        if joint not in ('all',) + FOLLOW_JOINTS:
            raise BoardFollowError('invalid_joint')
        payload = _payload(self.urdf, bias_table)
        try:
            command = board_login.ssh_command(_remote(payload, seconds, side, joint))
        except board_login.BoardError as exc:
            raise BoardFollowError(exc.reason) from None
        if len(command[-1].encode()) > MAX_COMMAND_BYTES:
            raise BoardFollowError('payload_too_large')
        try:
            self.process = self.popen(command, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                      stderr=subprocess.PIPE, text=True, bufsize=1)
        except OSError as exc:
            raise BoardFollowError('ssh_failed:' + type(exc).__name__) from None
        self.out_thread = threading.Thread(target=self._read_stdout, name='cruzr-follow-out', daemon=True)
        self.out_thread.start()
        threading.Thread(target=self._read_stderr, name='cruzr-follow-err', daemon=True).start()
        self.heartbeat_thread = threading.Thread(target=self._heartbeat, name='cruzr-follow-ping', daemon=True)
        self.heartbeat_thread.start()

    def _heartbeat(self):
        """Keep the runner alive; it ends if these pings stop (or stdin closes)."""
        while not self.heartbeat_stop.wait(HEARTBEAT_SEND_S):
            process = self.process
            if process is None or process.poll() is not None:
                return
            try:
                with self.stdin_lock:
                    process.stdin.write('ping\n')
                    process.stdin.flush()
            except (OSError, ValueError):
                return

    def _log(self, line):
        line = line[:200]
        with self.lock:
            self.logs = (self.logs + [line])[-40:]

    def _read_stdout(self):
        try:
            for line in self.process.stdout:
                line = line.strip()
                if not line:
                    continue
                try:
                    event = json.loads(line)
                except ValueError:
                    self._log(line)
                    continue
                if not isinstance(event, dict) or not isinstance(event.get('event'), str):
                    self._log(line)
                    continue
                if event['event'] == 'ended':
                    self.ended = event
                self.events.put(event)
        except (OSError, ValueError):
            pass
        self.events.put({'event': 'eof'})

    def _read_stderr(self):
        try:
            for line in self.process.stderr:
                if line.strip():
                    self._log(line.strip())
        except (OSError, ValueError):
            pass

    def next_event(self, timeout=None):
        """The next event from the session, or None when the timeout passes."""
        try:
            return self.events.get(timeout=timeout)
        except queue.Empty:
            return None

    def reason(self):
        """Why the session is no longer running, in a short code."""
        if self.ended is not None:
            return str(self.ended.get('reason'))
        with self.lock:
            tail = self.logs[-1] if self.logs else ''
        code = self.process.poll() if self.process is not None else None
        return 'ssh_exit:%s:%s' % (code, tail[:120])

    def stop(self, timeout=STOP_TIMEOUT_S):
        """Ask the session to end and wait for it to say that it did. Raises if it did not."""
        self.heartbeat_stop.set()
        if self.heartbeat_thread is not None:
            self.heartbeat_thread.join(timeout=1.0)
        process = self.process
        if process is None:
            # Nothing was started, so there is nothing on the board to stop.
            self.ended = {'event': 'ended', 'reason': 'not_started'}
            return self.ended
        if process.poll() is None:
            try:
                with self.stdin_lock:
                    process.stdin.write('stop\n')
                    process.stdin.flush()
            except (OSError, ValueError):
                pass
            try:
                with self.stdin_lock:
                    process.stdin.close()
            except (OSError, ValueError):
                pass
        try:
            process.wait(timeout=timeout)
        except subprocess.TimeoutExpired:
            process.terminate()
            try:
                process.wait(timeout=2)
            except subprocess.TimeoutExpired:
                # Do not SIGKILL the SSH client: the remote arm_link holds the
                # vendor motor mutex, and a non-robust mutex left locked would
                # stop the 500 Hz motor loop. SIGTERM/EOF already reaches the
                # runner through the session.
                pass
        if self.out_thread is not None:
            self.out_thread.join(timeout=2)
        if self.ended is None:
            raise BoardFollowError('hand_guiding_stop_unconfirmed:' + self.reason())
        return self.ended

    def close(self):
        self.heartbeat_stop.set()
        if self.heartbeat_thread is not None:
            self.heartbeat_thread.join(timeout=1.0)
        process = self.process
        if process is not None and process.poll() is None:
            process.terminate()
            try:
                process.wait(timeout=2)
            except subprocess.TimeoutExpired:
                pass
