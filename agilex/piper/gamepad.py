"""Opt-in wired DualSense sensor for the Linux hid-generic layout on PiPER #018."""
import math
import os
from pathlib import Path
import re
import stat
import struct
import threading
from time import monotonic_ns

from agilex.piper import gamepad_contract as wire
from agilex.piper.monitor import RosPublisher
from common.vendor_runtime import action_schema, tool

NAME = 'piper_gamepad'
# Device-side wired DualSense USB report liveness timeout, tuned independently
# from agilex.piper.gamepad_contract.MAX_GAMEPAD_AGE_NS (consumer message-age budget).
USB_REPORT_TIMEOUT_NS = 150_000_000
# Linux hid-generic sequential BTN_GAMEPAD mapping (NOT joydev indices or hid-playstation):
# 0x130 BTN_SOUTH=square, 0x131 BTN_EAST=cross, 0x132 BTN_C=circle, 0x133 BTN_NORTH=triangle,
# 0x134 BTN_WEST=l1, 0x135 BTN_Z=r1 (0x136 BTN_TL / 0x137 BTN_TR are digital L2/R2 on hid-generic),
# 0x138 BTN_TL2=create, 0x139 BTN_TR2=options, 0x13a BTN_SELECT=l3, 0x13b BTN_START=r3,
# 0x13c BTN_MODE=ps. Confirmed on PiPER #018; requiring BTN_C/BTN_Z in _open() rejects hid-playstation.
AXES = {0: 'lx', 1: 'ly', 2: 'rx', 5: 'ry', 3: 'l2', 4: 'r2', 16: 'dpad_x', 17: 'dpad_y'}
KEYS = {0x130: 'square', 0x131: 'cross', 0x132: 'circle', 0x133: 'triangle',
        0x134: 'l1', 0x135: 'r1', 0x138: 'create', 0x139: 'options',
        0x13a: 'l3', 0x13b: 'r3', 0x13c: 'ps'}
EVENT = struct.Struct('@llHHi')


def _read_ioctl(fd, nr, size):
    from fcntl import ioctl
    # Linux _IOR('E', nr, ...), ARM64/x86_64. No input-device writes.
    buf = bytearray(size)
    ioctl(fd, 0x80004500 | (size << 16) | nr, buf)
    return bytes(buf)


def _keys(fd, nr):
    bits = _read_ioctl(fd, nr, 96)
    return {name: bool(bits[code // 8] & (1 << (code % 8))) for code, name in KEYS.items()}


def _open(path):
    fd = os.open(path, os.O_RDONLY | os.O_NONBLOCK | os.O_NOFOLLOW)
    try:
        if not stat.S_ISCHR(os.fstat(fd).st_mode):
            raise ValueError('Expected an evdev character device.')
        bus, vendor, product, _ = struct.unpack('=4H', _read_ioctl(fd, 0x02, 8))
        if (bus, vendor, product) != (3, 0x054c, 0x0ce6) or not all(_keys(fd, 0x21).values()):
            raise ValueError('Expected USB DualSense 054c:0ce6 with hid-generic button layout.')
        return fd
    except BaseException:
        os.close(fd)
        raise


def _open_reports(event_fd):
    # Resolve the sibling from the actual open device, not a guessed hidraw index.
    dev = os.fstat(event_fd).st_rdev
    parent = Path(f'/sys/dev/char/{os.major(dev)}:{os.minor(dev)}/device/device/hidraw')
    nodes = list(parent.glob('hidraw[0-9]*'))
    if len(nodes) != 1:
        raise RuntimeError(f'Expected one hidraw interface under {parent} for this DualSense.')
    node = nodes[0]
    expected = node.joinpath('dev').read_text().strip()
    fd = os.open('/dev/' + node.name, os.O_RDONLY | os.O_NONBLOCK | os.O_NOFOLLOW)
    try:
        info = os.fstat(fd)
        actual = f'{os.major(info.st_rdev)}:{os.minor(info.st_rdev)}'
        if not stat.S_ISCHR(info.st_mode) or actual != expected:
            raise RuntimeError('DualSense hidraw device mismatch.')
        return fd
    except BaseException:
        os.close(fd)
        raise


def _report_sequence(fd, previous):
    # Wired DualSense report 0x01: byte 7 advances even for a steady stick.
    # Drain queued reports, never replay them as individual control frames.
    sequence = previous
    for _ in range(64):
        try:
            report = os.read(fd, 65)
        except BlockingIOError:
            return sequence
        if len(report) != 64 or report[0] != 1:
            raise RuntimeError('Lost or invalid DualSense USB report.')
        sequence = report[7]
    raise RuntimeError('DualSense report backlog; stop and restart.')


def _axis(fd, code):
    value, low, high, *_ = struct.unpack('=6i', _read_ioctl(fd, 0x40 + code, 24))
    hat = code in (16, 17)
    if (low, high) != ((-1, 1) if hat else (0, 255)) or not low <= value <= high:
        raise ValueError(f'Unsupported DualSense axis {code} or range.')
    if hat:
        return -value if code == 17 else value
    trigger = code in (3, 4)
    x = value / 255 if trigger else (value - 127.5) / 127.5
    scaled = max(0.0, (abs(x) - 0.08) / 0.92)
    if trigger:
        return scaled
    return math.copysign(scaled ** 3, -x if code in (1, 5) else x)


def _sample(fd):
    # Poll current kernel state, not a replay of queued motion. Preserve short
    # PS presses and flag deadman transitions hidden between polls.
    try:
        events = os.read(fd, 256 * EVENT.size)
    except BlockingIOError:
        events = b''
    else:
        if not events or len(events) == 256 * EVENT.size:
            raise RuntimeError('Gamepad disconnected or input backlog.')
        if len(events) % EVENT.size:
            raise RuntimeError(f'Short evdev read ({len(events)} bytes); stop and restart.')
    axes = {name: _axis(fd, code) for code, name in AXES.items()}
    buttons = _keys(fd, 0x18)
    repressed = False
    for _, _, kind, code, value in EVENT.iter_unpack(events):
        if kind == 0 and code == 3:  # SYN_DROPPED
            raise RuntimeError('Gamepad event loss; restart with controls released.')
        if kind == 1 and code == 0x13c and value:
            buttons['ps'] = True
        if kind == 1 and code in (0x134, 0x135) and not value and (buttons['l1'] or buttons['r1']):
            repressed = True
    return axes, buttons, bool(events), repressed


class PiperGamepad:
    def __init__(self, ros, device, namespace):
        if not isinstance(device, str) or not re.fullmatch(r'/dev/input/event[0-9]+', device):
            raise ValueError('Set piper_gamepad.device to one /dev/input/eventN node.')
        if not isinstance(namespace, str):
            raise ValueError('piper_gamepad requires a valid ROS namespace.')
        namespace = namespace.strip('/')
        if not namespace or not all(re.fullmatch(r'[A-Za-z_][A-Za-z0-9_]*', part) for part in namespace.split('/')):
            raise ValueError('piper_gamepad requires a valid ROS namespace.')
        self.ros, self.device, self.namespace = ros, device, namespace
        self.output = [{'port_id': 'gamepad', 'topic': f'/{namespace}/piper/gamepad',
                        'format': wire.GAMEPAD_FORMAT, 'schema': wire.COMMAND_SCHEMA}]
        self.lock = threading.RLock()
        self.lifecycle = threading.Lock()
        self.publisher = self.fd = self.report_fd = self.error = None
        self.clock = wire.host_clock_id()
        self.epoch = self.sequence = 0
        self.release_required = False

    def get_tool(self):
        return tool(NAME, 'sensor', 'Wired DualSense (hid-generic); input only, no CAN.',
                    action_schema({'start': ([], 'Start with controls released'),
                                   'stop': ([], 'Release device'), 'info': ([], 'Input status')}, {}),
                    topic_out=self.output)

    def start(self):
        # Bundle startup must not open hardware.
        pass

    def _publish(self, now, axes, buttons, connected):
        self.sequence += 1
        left, right = buttons['l1'], buttons['r1']
        # boost=False is kept for the shared contract's momentary-boost producers;
        # this sensor relies on teleop_control's Triangle toggle.
        frame = wire.build_gamepad_input(
            instance_id=NAME, device_id='usb-054c-0ce6', clock_id=self.clock,
            sequence=self.sequence, connection_epoch=self.epoch, received_monotonic_ns=now,
            last_event_monotonic_ns=self.last_event, connected=connected,
            active=connected and (left != right) and not buttons['ps'] and not self.release_required,
            deadman_left=left, deadman_right=right, boost=False, axes=axes, buttons=buttons)
        self.publisher.publish(wire.GAMEPAD_FORMAT, frame)

    def _disconnect(self, logs=None):
        fd, self.fd = self.fd, None
        report_fd, self.report_fd = self.report_fd, None
        if fd is not None:
            try:
                os.close(fd)
            finally:
                if report_fd is not None:
                    os.close(report_fd)
            if self.publisher is not None:
                try:
                    self._publish(monotonic_ns(), dict.fromkeys(AXES.values(), 0.0),
                                  dict.fromkeys(KEYS.values(), False), False)
                except Exception as error:
                    if logs is None:
                        raise
                    logs.append(f'[{NAME}] disconnect notification failed: {error}')

    def _info(self):
        error = self.error or (self.publisher.input_error if self.publisher is not None else None)
        return {'state': 'error' if error else 'running' if self.fd is not None else 'idle',
                'error': error, 'device': self.device, 'sequence': self.sequence,
                'release_required': self.fd is not None and self.release_required,
                'topic_out': self.output}

    def _tick(self, epoch):
        logs = []
        with self.lock:
            if self.fd is None or epoch != self.epoch:
                return
            try:
                now = monotonic_ns()
                if now - self.last_report > USB_REPORT_TIMEOUT_NS:
                    raise RuntimeError('Gamepad USB report timeout; stop and restart.')
                sequence = _report_sequence(self.report_fd, self.report_seq)
                if sequence == self.report_seq:
                    return  # No new report: never refresh a cached motion command.
                self.report_seq = sequence
                axes, buttons, changed, repressed = _sample(self.fd)
                # Publish held buttons truthfully, but suppress activation until
                # both are physically released. Never synthesize a neutral frame.
                if not (buttons['l1'] or buttons['r1']):
                    self.release_required = False
                elif repressed:
                    self.release_required = True
                if monotonic_ns() - now > USB_REPORT_TIMEOUT_NS:
                    raise RuntimeError('Gamepad read timed out; stop and restart.')
                self.last_report = now
                if changed:
                    self.last_event = now
                self._publish(now, axes, buttons, True)
            except Exception as exc:
                self.error = str(exc)
                logs.append(f'[{NAME}] input stopped: {exc}')
                try:
                    self._disconnect()
                except Exception as error:
                    logs.append(f'[{NAME}] disconnect notification failed: {error}')
        for line in logs:
            print(line, flush=True)

    def stop(self):
        logs = []
        with self.lifecycle:
            try:
                with self.lock:
                    self._disconnect(logs)
            finally:
                for line in logs:
                    print(line, flush=True)
                # Never join a timer callback while holding its sampling lock.
                with self.lock:
                    publisher = self.publisher
                if publisher is not None:
                    try:
                        publisher.close()
                    except Exception:
                        with self.lock:
                            self.error = 'Gamepad cleanup not confirmed. Retry stop.'
                        raise
                with self.lock:
                    self.publisher = self.error = None
            with self.lock:
                return self._info()

    def dispatch(self, action, args):
        if action == 'stop':
            return self.stop()
        if action == 'info':
            with self.lock:
                return self._info()
        with self.lifecycle, self.lock:
            if action == 'start':
                if self.error or (self.publisher is not None and self.publisher.input_error):
                    raise RuntimeError('Stop before restarting the gamepad.')
                if self.publisher is None:
                    self.fd = _open(self.device)
                    try:
                        axes, buttons, _, _ = _sample(self.fd)
                        if any(buttons.values()) or any(axes.values()):
                            raise RuntimeError('Release buttons and center the controls before start.')
                        self.report_fd = _open_reports(self.fd)
                        self.report_seq = None
                        self.release_required = False
                        now = monotonic_ns()
                        epoch = self.epoch = max(self.epoch + 1, now)
                        self.last_event = self.last_report = now
                        self.sequence = 0
                        self.publisher = RosPublisher(self.ros, f'{self.namespace}/{NAME}', self.output, 0.02,
                                                      lambda: self._tick(epoch), input_session=True)
                    except BaseException:
                        self._disconnect()
                        raise
            else:
                raise ValueError('Unsupported gamepad action.')
            return self._info()
