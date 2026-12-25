#!/usr/bin/env python3
"""Copy expression files to and from the Cruzr Y1 head screen over adb.

Runs on the motion board as an unprivileged user, once for each step: the
driver logs in, starts it with the step and its arguments, and it is gone when
the step is done. Nothing stays on the board but the record of the files it
installed, in the account's own folder. It only touches files it installed
itself under the screen's /oem/resource directory and never the vendor's
built-in animations.

Each step answers with one line of JSON: {"ok": true, ...}, or {"ok": false,
"error": "<code>"} when it could not be done.
"""
import hashlib
import json
import os
import re
import subprocess
import sys
import tempfile
import time

# How the head screen is told from the other adb devices on the board, with
# nothing to be set on each robot. The screen's adb serial differs from one
# robot to the next; the USB device it is does not. Every screen of this model
# is of USB type 2207:0011 (a Rockchip device), and on this model of robot it
# hangs off USB port 1-4 of the motion board. So the screen is the adb device
# of that USB type, else the one on that port, else the only adb device there
# is when there is exactly one.
SCREEN_USB_TYPE = '2207:0011'
SCREEN_USB_PORT = '1-4'
USB_DEVICES = '/sys/bus/usb/devices'
RESOURCE = '/oem/resource'
BUILTIN = {'abnormal', 'black', 'blue', 'boot', 'charging', 'color', 'default', 'e_stop', 'fault',
           'full_battery', 'gray', 'green', 'low_battery', 'red', 'task_normal', 'task_paused', 'white'}
NAME = re.compile(r'[a-z0-9_]{1,32}\Z')
MAX_BYTES = 2 * 1024 * 1024
STATE_DIR = os.path.expanduser('~/face-board')
INSTALLED_FILE = os.path.join(STATE_DIR, 'installed.json')
# One adb call may not hang, and a whole step must finish before the driver
# gives up waiting (its timeout is 30 s).
ADB_TIMEOUT = 10
STEP_BUDGET_S = 25
TIMEOUT_RC = 124
# What the last telling out of the screen found: why it could not be told out,
# and how it was told out when it was. One process at a time runs this, so
# nothing guards it.
_notes = {'problem': None, 'screen': None}


def connected_devices(timeout=ADB_TIMEOUT):
    """The adb devices connected to the board, each as (serial, USB port); None when adb did not answer.

    Only devices that are in the state adb calls "device" count: one that is
    offline or not authorised cannot be spoken to.
    """
    try:
        result = subprocess.run(['adb', 'devices', '-l'], stdin=subprocess.DEVNULL, capture_output=True, timeout=timeout)
    except (subprocess.TimeoutExpired, OSError):
        return None
    found = []
    for line in result.stdout.decode('utf-8', 'replace').splitlines()[1:]:
        words = line.split()
        if len(words) >= 2 and words[1] == 'device':
            port = next((word[4:] for word in words[2:] if word.startswith('usb:')), '')
            found.append((words[0], port))
    return found


def usb_type(port):
    """The USB type of what hangs off a USB port of the board, as vendor:product; '' when it cannot be read."""
    if not re.fullmatch(r'\d+-[\d.]+', port):
        return ''
    try:
        with open(os.path.join(USB_DEVICES, port, 'idVendor')) as vendor:
            maker = vendor.read().strip()
        with open(os.path.join(USB_DEVICES, port, 'idProduct')) as product:
            kind = product.read().strip()
    except OSError:
        return ''
    return maker + ':' + kind


def screen_serial():
    """The adb serial of the head screen, or None with the reason it is not known.

    The screen is told out by its USB type, else by the USB port it is on,
    else by being the only adb device. The reason says which of these was
    missing.
    """
    devices = connected_devices()
    if devices is None:
        return _no_screen('screen_not_found:adb_did_not_answer')
    if not devices:
        return _no_screen('screen_not_found:no_device_connected')
    several = False
    for rule, matching in (('usb_type', [pair for pair in devices if usb_type(pair[1]) == SCREEN_USB_TYPE]),
                           ('usb_port', [pair for pair in devices if pair[1] == SCREEN_USB_PORT])):
        if len(matching) == 1:
            _notes.update(problem=None, screen={'by': rule, 'usb_port': matching[0][1]})
            return matching[0][0], None
        several = several or len(matching) > 1
    if len(devices) == 1 and not several:
        # Nothing told the screen out, and nothing else is connected that could be mistaken for it.
        _notes.update(problem=None, screen={'by': 'only_device', 'usb_port': devices[0][1]})
        return devices[0][0], None
    return _no_screen('screen_not_found:' + ('several_devices_look_like_the_screen' if several
                                              else 'none_of_the_devices_is_the_screen'))


def _no_screen(reason):
    _notes.update(problem=reason, screen=None)
    return None, reason


def screen_error(fallback):
    """The error to answer a step by: why the screen is not known, when that is what failed."""
    return _notes['problem'] or fallback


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
    must never pass for "not there".
    """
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
    # Only a name by the rule is a file this agent could have installed; anything else in the record is not used.
    return [name for name in names if isinstance(name, str) and NAME.fullmatch(name)] if isinstance(names, list) else []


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
    """Record what the agent installed, or that a file is gone: nothing installed is ever left out of the record."""
    names = [name for name in installed() if name != remove]
    if add and add not in names:
        names.append(add)
    save_installed(names)
    return names


def remaining(deadline):
    """Seconds left of the step's budget, so a hung screen cannot stall the driver."""
    return max(1.0, deadline - time.monotonic())


def refused(error):
    return {'ok': False, 'error': error}


def failure(result, error):
    """The reply for an adb call that did not do what was asked of it."""
    if result.returncode == TIMEOUT_RC:
        return refused('screen_timeout')
    return refused(screen_error(error))


def upload(name, digest, stream):
    """Put the file that comes in on the stream on the screen under this name, once it is seen to have arrived whole."""
    data = stream.read(MAX_BYTES + 1)
    if not 0 < len(data) <= MAX_BYTES:
        return refused('file_invalid_size')
    if hashlib.sha256(data).hexdigest() != digest:
        return refused('file_did_not_arrive_intact')
    if not NAME.fullmatch(name):
        return refused('file_invalid_name')
    if name in BUILTIN:
        return refused('file_reserved_name')
    os.makedirs(STATE_DIR, exist_ok=True)
    deadline = time.monotonic() + STEP_BUDGET_S
    try:
        with tempfile.NamedTemporaryFile(dir=STATE_DIR, prefix='.incoming-', suffix='.mp4') as handle:
            handle.write(data)
            handle.flush()
            pushed = adb('push', handle.name, screen_path(name), timeout=remaining(deadline))
    except OSError as exc:
        # No room for the file on the board, or the board's disk cannot be written.
        return refused('board_file_write_failed:' + type(exc).__name__)
    if pushed.returncode != 0:
        return failure(pushed, 'screen_push_failed')
    if screen_sha256(name, timeout=remaining(deadline)) != digest:
        # Take the file back off, then say whether the screen could be read.
        adb('shell', 'rm -f ' + screen_path(name), timeout=remaining(deadline))
        error = 'screen_verify_failed' if screen_files(timeout=remaining(deadline)) is not None else screen_error('screen_unavailable')
        return refused(error)
    update_installed(add=name)
    return {'ok': True, 'name': name, 'sha256': digest, 'bytes': len(data)}


def delete(name):
    """Remove a file this agent installed from the screen, once the screen is seen not to hold it any more."""
    if not NAME.fullmatch(name):
        # The name goes into a command for the screen: it is taken for what it is only by the rule.
        return refused('file_invalid_name')
    if name in BUILTIN or name not in installed():
        return refused('file_not_installed')
    deadline = time.monotonic() + STEP_BUDGET_S
    removed = adb('shell', 'rm -f ' + screen_path(name), timeout=remaining(deadline))
    if removed.returncode == TIMEOUT_RC:
        return refused('screen_timeout')
    files = screen_files(timeout=remaining(deadline))
    if files is None:
        # Whether the file is gone is not known: keep the name so that the
        # step can be repeated.
        return refused(screen_error('screen_unavailable'))
    if name in files:
        return refused('screen_remove_failed')
    update_installed(remove=name)
    return {'ok': True, 'name': name}


def files():
    """The files on the screen and the names this agent installed; for the driver to see what is there."""
    listing = screen_files(timeout=STEP_BUDGET_S)
    if listing is None:
        return refused(screen_error('screen_unavailable'))
    return {'ok': True, 'files': listing, 'installed': installed(), 'screen': _notes['screen']}


STEPS = {'upload': lambda argument, stream: upload(argument[0], argument[1], stream),
         'delete': lambda argument, stream: delete(argument[0]),
         'files': lambda argument, stream: files()}


def main(argv, stream=None):
    """Run the step named in argv[1] with argv[2:] as its arguments; answer as the driver expects.

    An upload reads its file from the stream. Whatever goes wrong inside a
    step is answered as a code: the driver reads one line of JSON, never a
    traceback.
    """
    try:
        return STEPS[argv[1]](argv[2:], sys.stdin.buffer if stream is None else stream)
    except Exception as exc:
        return refused('agent_failed:' + type(exc).__name__)


if __name__ == '__main__':
    sys.stdout.write(json.dumps(main(sys.argv)) + '\n')
