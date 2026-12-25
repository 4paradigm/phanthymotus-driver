#!/usr/bin/env python3
"""Copy expression files to and from the Cruzr Y1 head screen over adb.

Runs on the motion board as an unprivileged user. It only touches files it
installed itself under the screen's /oem/resource directory and never the
vendor's built-in animations.
"""
import hashlib
import json
import os
import re
import secrets
import socket
import subprocess
import tempfile
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

# The screen's adb serial. It has to be given on a robot whose head screen is
# not the only adb device on the board: by the driver, from the deployment's
# CRUZR_Y1_FACE_HELPER_SCREEN, where the driver starts this program; or else
# by FACE_HELPER_SCREEN here. When it is not given, and exactly one device is
# connected, that one is used.
SCREEN = os.environ.get('FACE_HELPER_SCREEN', '')
RESOURCE = '/oem/resource'
BUILTIN = {'abnormal', 'black', 'blue', 'boot', 'charging', 'color', 'default', 'e_stop', 'fault',
           'full_battery', 'gray', 'green', 'low_battery', 'red', 'task_normal', 'task_paused', 'white'}
NAME = re.compile(r'[a-z0-9_]{1,32}\Z')
MAX_BYTES = 2 * 1024 * 1024
STATE_DIR = os.path.expanduser('~/face-helper')
TOKEN_FILE = os.path.join(STATE_DIR, 'token')
INSTALLED_FILE = os.path.join(STATE_DIR, 'installed.json')
PORT = 18760
LOCK = threading.Lock()
# One adb call may not hang, and a whole request must finish before the driver
# gives up waiting (its timeout is 30 s).
ADB_TIMEOUT = 10
REQUEST_BUDGET_S = 25
TIMEOUT_RC = 124
# Asking adb which devices are connected is quick, and is not to be done for
# every call: the answer is kept this long.
DEVICES_CACHE_S = 5.0
# What the last asking for the devices found: when, the one device, how many,
# and, when the screen could not be told out, why.
_devices_seen = {'at': None, 'serial': None, 'found': None, 'problem': None}
DEVICES_LOCK = threading.Lock()


def one_device(timeout=ADB_TIMEOUT):
    """The serial of the one adb device on the board; None when there is not exactly one.

    Told apart by the caller: no device, and more than one, both leave no
    serial to send to.
    """
    with DEVICES_LOCK:
        now = time.monotonic()
        if _devices_seen['at'] is not None and now - _devices_seen['at'] < DEVICES_CACHE_S:
            return _devices_seen['serial']
        try:
            result = subprocess.run(['adb', 'devices'], stdin=subprocess.DEVNULL, capture_output=True, timeout=timeout)
        except (subprocess.TimeoutExpired, OSError):
            return None
        serials = []
        for line in result.stdout.decode('utf-8', 'replace').splitlines()[1:]:
            words = line.split()
            if len(words) >= 2 and words[1] == 'device':
                serials.append(words[0])
        serial = serials[0] if len(serials) == 1 else None
        _devices_seen.update(at=now, serial=serial, found=len(serials))
        return serial


def screen_serial():
    """Which adb device the screen is, or None with the reason it is not known.

    The reason says what is missing. With several devices it also names the
    setting that tells which one is the screen.
    """
    if SCREEN:
        return SCREEN, None
    if one_device() is not None:
        _devices_seen['problem'] = None
        return _devices_seen['serial'], None
    found = _devices_seen['found']
    if not found:
        reason = 'screen_not_found:' + ('no_device_connected' if found == 0 else 'adb_did_not_answer')
    else:
        reason = 'screen_not_found:several_devices:set_CRUZR_Y1_FACE_HELPER_SCREEN'
    _devices_seen['problem'] = reason
    return None, reason


def screen_error(fallback):
    """The error to answer a request by: why the screen is not known, when that is what failed."""
    return _devices_seen['problem'] or fallback


def adb(*args, timeout=ADB_TIMEOUT):
    """Run adb, answering a failure instead of raising when adb hangs or dies."""
    serial, error = screen_serial()
    if serial is None:
        return subprocess.CompletedProcess((), 125, b'', error.encode())
    try:
        return subprocess.run(['adb', '-s', serial, *args], stdin=subprocess.DEVNULL, capture_output=True,
                              timeout=timeout)
    except subprocess.TimeoutExpired:
        return subprocess.CompletedProcess((), TIMEOUT_RC, b'', b'adb timeout')
    except OSError as exc:
        return subprocess.CompletedProcess((), 125, b'', str(exc).encode('utf-8', 'replace')[:200])


def screen_path(name):
    return RESOURCE + '/' + name + '.mp4'


def screen_sha256(name, timeout=ADB_TIMEOUT):
    result = adb('shell', 'sha256sum ' + screen_path(name), timeout=timeout)
    if result.returncode != 0:
        return None
    text = result.stdout.decode('utf-8', 'replace').strip().split()
    return text[0] if text and re.fullmatch(r'[0-9a-f]{64}', text[0]) else None


def screen_files(timeout=ADB_TIMEOUT):
    """Names of the mp4 files on the screen, or None when the screen cannot be read.

    Only a listing that came back can say a file is absent; a failed adb call
    must never pass for "not there"."""
    result = adb('shell', 'ls ' + RESOURCE, timeout=timeout)
    files = result.stdout.decode('utf-8', 'replace').split() if result.returncode == 0 else []
    # The screen always holds the vendor's 17 animations, so an empty answer
    # means the screen was not read.
    names = sorted(f[:-4] for f in files if f.endswith('.mp4'))
    return names or None


def installed():
    try:
        with open(INSTALLED_FILE) as handle:
            names = json.load(handle)
    except (OSError, ValueError):
        return []
    return [name for name in names if isinstance(name, str)] if isinstance(names, list) else []


def save_installed(names):
    """Write the list in one step: a power cut must not leave it empty or partial."""
    fd, temporary = tempfile.mkstemp(dir=STATE_DIR, prefix='.installed-', suffix='.json')
    try:
        with os.fdopen(fd, 'w') as handle:
            json.dump(sorted(names), handle)
            handle.flush()
            os.fsync(handle.fileno())
        os.replace(temporary, INSTALLED_FILE)
    except BaseException:
        try:
            os.remove(temporary)
        except OSError:
            pass
        raise


def update_installed(add=None, remove=None):
    """Record what this service installed; concurrent requests must not lose a name."""
    with LOCK:
        names = [name for name in installed() if name != remove]
        if add and add not in names:
            names.append(add)
        save_installed(names)
        return names


class Handler(BaseHTTPRequestHandler):
    server_version = 'face-file-helper/1.0'
    # A stalled client must not hold a server thread.
    timeout = 30

    def log_message(self, fmt, *args):
        # The request line comes from the client: keep it ASCII-safe and short.
        safe = (fmt % args).encode('unicode_escape').decode('ascii')[:200]
        print('%s %s' % (self.address_string(), safe), flush=True)

    def reply(self, status, payload):
        body = json.dumps(payload).encode()
        self.send_response(status)
        self.send_header('Content-Type', 'application/json')
        self.send_header('Content-Length', str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    @staticmethod
    def remaining(deadline):
        """Seconds left of a request's budget, so a hung screen cannot stall the driver."""
        return max(1.0, deadline - time.monotonic())

    def failure(self, result, error):
        if result.returncode == TIMEOUT_RC:
            return self.reply(504, {'ok': False, 'error': 'screen_timeout'})
        return self.reply(502, {'ok': False, 'error': screen_error(error)})

    def authorized(self):
        try:
            with open(TOKEN_FILE) as handle:
                token = handle.read().strip()
        except OSError:
            return False
        return bool(token) and secrets.compare_digest(self.headers.get('Authorization', ''), 'Bearer ' + token)

    def do_GET(self):
        if not self.authorized():
            return self.reply(401, {'ok': False, 'error': 'unauthorized'})
        if self.path != '/face/files':
            return self.reply(404, {'ok': False, 'error': 'not_found'})
        files = screen_files(timeout=REQUEST_BUDGET_S)
        if files is None:
            return self.reply(503, {'ok': False, 'error': screen_error('screen_unavailable')})
        return self.reply(200, {'ok': True, 'files': files, 'installed': installed()})

    def do_PUT(self):
        name = self.path.removeprefix('/face/files/')
        if not self.authorized():
            return self.reply(401, {'ok': False, 'error': 'unauthorized'})
        if not self.path.startswith('/face/files/') or not NAME.fullmatch(name):
            return self.reply(400, {'ok': False, 'error': 'invalid_name'})
        if name in BUILTIN:
            return self.reply(409, {'ok': False, 'error': 'reserved_name'})
        try:
            length = int(self.headers.get('Content-Length', '0'))
        except ValueError:
            length = -1
        if length <= 0 or length > MAX_BYTES:
            return self.reply(413, {'ok': False, 'error': 'invalid_size'})
        try:
            data = self.rfile.read(length)
        except (TimeoutError, socket.timeout):
            data = b''
        if len(data) != length:
            return self.reply(400, {'ok': False, 'error': 'truncated_body'})
        digest = hashlib.sha256(data).hexdigest()
        os.makedirs(STATE_DIR, exist_ok=True)
        # One file per request: two uploads at once must not overwrite each other.
        deadline = time.monotonic() + REQUEST_BUDGET_S
        with tempfile.NamedTemporaryFile(dir=STATE_DIR, prefix='.incoming-', suffix='.mp4') as handle:
            handle.write(data)
            handle.flush()
            pushed = adb('push', handle.name, screen_path(name), timeout=self.remaining(deadline))
        if pushed.returncode != 0:
            return self.failure(pushed, 'screen_push_failed')
        if screen_sha256(name, timeout=self.remaining(deadline)) != digest:
            # Take the file back off, then say whether the screen could be read.
            adb('shell', 'rm -f ' + screen_path(name), timeout=self.remaining(deadline))
            error = 'screen_verify_failed' if screen_files(timeout=self.remaining(deadline)) is not None else screen_error('screen_unavailable')
            return self.reply(502, {'ok': False, 'error': error})
        update_installed(add=name)
        return self.reply(200, {'ok': True, 'name': name, 'sha256': digest, 'bytes': length})

    def do_DELETE(self):
        name = self.path.removeprefix('/face/files/')
        if not self.authorized():
            return self.reply(401, {'ok': False, 'error': 'unauthorized'})
        if not self.path.startswith('/face/files/') or not NAME.fullmatch(name):
            return self.reply(400, {'ok': False, 'error': 'invalid_name'})
        if name in BUILTIN or name not in installed():
            return self.reply(409, {'ok': False, 'error': 'not_installed_by_helper'})
        deadline = time.monotonic() + REQUEST_BUDGET_S
        removed = adb('shell', 'rm -f ' + screen_path(name), timeout=self.remaining(deadline))
        if removed.returncode == TIMEOUT_RC:
            return self.reply(504, {'ok': False, 'error': 'screen_timeout'})
        files = screen_files(timeout=self.remaining(deadline))
        if files is None:
            # Whether the file is gone is not known: keep the name so that the
            # request can be repeated.
            return self.reply(502, {'ok': False, 'error': screen_error('screen_unavailable')})
        if name in files:
            return self.reply(502, {'ok': False, 'error': 'screen_remove_failed'})
        update_installed(remove=name)
        return self.reply(200, {'ok': True, 'name': name})


def ensure_token():
    if not os.path.exists(TOKEN_FILE) or os.path.getsize(TOKEN_FILE) == 0:
        # Created with its final mode, so it is never briefly readable by others.
        fd = os.open(TOKEN_FILE, os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o600)
        with os.fdopen(fd, 'w') as handle:
            handle.write(secrets.token_hex(32))
    os.chmod(TOKEN_FILE, 0o600)


def main():
    os.makedirs(STATE_DIR, exist_ok=True)
    ensure_token()
    # Every interface unless the board narrows it with FACE_HELPER_BIND.
    ThreadingHTTPServer((os.environ.get('FACE_HELPER_BIND', '0.0.0.0'), PORT), Handler).serve_forever()


if __name__ == '__main__':
    main()
