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
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

SCREEN = 'f353c153b92a4e98'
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


def adb(*args, timeout=30):
    return subprocess.run(['adb', '-s', SCREEN, *args], stdin=subprocess.DEVNULL, capture_output=True,
                          timeout=timeout)


def screen_path(name):
    return RESOURCE + '/' + name + '.mp4'


def screen_sha256(name):
    result = adb('shell', 'sha256sum ' + screen_path(name))
    if result.returncode != 0:
        return None
    text = result.stdout.decode('utf-8', 'replace').strip().split()
    return text[0] if text and re.fullmatch(r'[0-9a-f]{64}', text[0]) else None


def screen_files():
    """Names of the mp4 files on the screen, or None when the screen cannot be read.

    Only a listing that came back can say a file is absent; a failed adb call
    must never pass for "not there"."""
    result = adb('shell', 'ls ' + RESOURCE)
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
        files = screen_files()
        if files is None:
            return self.reply(503, {'ok': False, 'error': 'screen_unavailable'})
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
        with tempfile.NamedTemporaryFile(dir=STATE_DIR, prefix='.incoming-', suffix='.mp4') as handle:
            handle.write(data)
            handle.flush()
            pushed = adb('push', handle.name, screen_path(name))
        if pushed.returncode != 0:
            return self.reply(502, {'ok': False, 'error': 'screen_push_failed'})
        if screen_sha256(name) != digest:
            # Take the file back off, then say whether the screen could be read.
            adb('shell', 'rm -f ' + screen_path(name))
            error = 'screen_verify_failed' if screen_files() is not None else 'screen_unavailable'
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
        adb('shell', 'rm -f ' + screen_path(name))
        files = screen_files()
        if files is None:
            # Whether the file is gone is not known: keep the name so that the
            # request can be repeated.
            return self.reply(502, {'ok': False, 'error': 'screen_unavailable'})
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
