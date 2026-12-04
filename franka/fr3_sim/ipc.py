"""One engine, one blocking client. Put the socket in an owner-only directory."""

import json
import mmap
import os
import socket
import struct
import tempfile
import threading
from contextlib import ExitStack
from pathlib import Path


CAMERAS = ('top', 'wrist', 'wrist_depth')
HEADER = struct.Struct('<IQI')  # sequence @0, observation timestamp ns @4, payload bytes @12
OPS = frozenset(('reset', 'set_clock_mode', 'apply_action', 'step', 'read_obs', 'close',
                 'capture_observation', 'plan_pick_place'))
SLOTS = 4
CAPACITY = 1024 * 1024
STRIDE = HEADER.size + CAPACITY
MAX_LINE = 1024 * 1024


def validate_reset(*, randomize=False, seed=None, ball_pos=None):
    if type(randomize) is not bool:
        raise ValueError('randomize must be a boolean')
    if seed is not None and type(seed) is not int:
        raise ValueError('seed must be an integer')
    if ball_pos is not None:
        if (not isinstance(ball_pos, (list, tuple)) or len(ball_pos) != 2
                or any(type(value) not in (int, float) for value in ball_pos)):
            raise ValueError('ball_pos must contain two finite numbers')
        x, y = ball_pos
        if not (.180 <= x <= .360 and .300 <= y <= .490
                and (abs(x - .325) >= .075 or abs(y - .215) >= .095)):
            raise ValueError('ball_pos is outside the safe workcell range')


def _reject_constant(value):
    raise ValueError(f'invalid IPC number: {value}')


def _receive(reader):
    line = reader.readline(MAX_LINE + 1)
    if not line:
        raise EOFError('IPC peer disconnected')
    if len(line) > MAX_LINE or not line.endswith(b'\n'):
        raise ValueError('invalid IPC line')
    obj = json.loads(line, parse_constant=_reject_constant)
    if not isinstance(obj, dict):
        raise ValueError('expected JSON object')
    return obj


def _send(sock, obj):
    line = json.dumps(obj, separators=(',', ':'), allow_nan=False).encode() + b'\n'
    if len(line) > MAX_LINE:
        raise ValueError('IPC message too large')
    sock.sendall(line)


def _private_path(socket_path):
    path = Path(socket_path)
    st = path.parent.stat()
    if st.st_uid != os.geteuid() or st.st_mode & 0o077:
        raise PermissionError('IPC requires an owner-only socket directory')
    return path


def _publish(rings, result, seq):
    images = result.pop('images')
    stamp = result['stamp_ns']
    offset = (seq % SLOTS) * STRIDE
    for name in CAMERAS:
        data = images[name]
        if not isinstance(data, bytes) or not 0 < len(data) <= CAPACITY:
            raise ValueError(f'invalid {name} JPEG size/type')
        ring = rings[name]
        start = offset + HEADER.size
        ring[start:start + len(data)] = data
        HEADER.pack_into(ring, offset, seq, stamp, len(data))
    return {'seq': seq, 'stamp_ns': stamp}


def serve(socket_path, engine):
    """Dispatch on this thread (including close), then release all server resources."""
    closed = False
    try:
        path = _private_path(socket_path)
        with ExitStack() as stack:
            listener = stack.enter_context(socket.socket(socket.AF_UNIX))
            rings, paths = {}, {}
            for name in CAMERAS:
                f = stack.enter_context(tempfile.NamedTemporaryFile(dir=path.parent))
                f.truncate(STRIDE * SLOTS)
                rings[name] = stack.enter_context(mmap.mmap(f.fileno(), STRIDE * SLOTS))
                paths[name] = Path(f.name).name
            # Publish only once listen() succeeds. link() never replaces a stale socket.
            staging = Path(stack.enter_context(tempfile.TemporaryDirectory(dir=path.parent))) / 's'
            listener.bind(str(staging))
            staging.chmod(0o600)
            listener.listen(1)
            os.link(staging, path)
            stack.callback(path.unlink, missing_ok=True)
            conn = stack.enter_context(listener.accept()[0])
            listener.close()
            reader = stack.enter_context(conn.makefile('rb'))
            seq = 0
            _send(conn, {'rings': paths})
            while not closed:
                req = _receive(reader)
                op, args = req['op'], req['args']
                if not isinstance(op, str) or not isinstance(args, dict):
                    raise ValueError('invalid request')
                closed = op == 'close' and not args
                try:
                    if op not in OPS:
                        raise ValueError('unknown IPC operation')
                    result = engine.handle(op, **args)
                    if not isinstance(result, dict):
                        raise TypeError('engine response is not a dict')
                    reply = {'result': dict(result)}
                    if op == 'read_obs':
                        seq = (seq + 1) & 0xffffffff
                        reply['frame'] = _publish(rings, reply['result'], seq)
                except Exception as exc:
                    reply = {'error': str(exc)}
                _send(conn, reply)
    except (EOFError, BrokenPipeError, ConnectionResetError):
        pass
    finally:
        if not closed:
            engine.handle('close')


class Client:
    def __init__(self, socket_path, timeout=10.0):
        path = _private_path(socket_path)
        self._lock = threading.Lock()
        self._resources = ExitStack()
        try:
            self._sock = self._resources.enter_context(socket.socket(socket.AF_UNIX))
            self._sock.settimeout(timeout)
            self._sock.connect(str(path))
            self._reader = self._resources.enter_context(self._sock.makefile('rb'))
            names = _receive(self._reader)['rings']
            self._rings = {}
            for camera in CAMERAS:
                name = names[camera]
                if Path(name).name != name:
                    raise ValueError('invalid ring name')
                with (path.parent / name).open('rb') as f:
                    self._rings[camera] = self._resources.enter_context(
                        mmap.mmap(f.fileno(), STRIDE * SLOTS, access=mmap.ACCESS_READ))
        except BaseException:
            self.close()
            raise

    def _copy(self, frame):
        seq, stamp = frame['seq'], frame['stamp_ns']
        offset = (seq % SLOTS) * STRIDE
        result = {}
        for name, ring in self._rings.items():
            actual_seq, actual_stamp, length = HEADER.unpack_from(ring, offset)
            if not 0 < length <= CAPACITY or (actual_seq, actual_stamp) != (seq, stamp):
                raise ValueError('invalid observation ring header')
            start = offset + HEADER.size
            result[name] = ring[start:start + length]
        return result

    def request(self, op, **args) -> dict:
        # No next request may reach the engine until BOTH slots have been copied.
        if op not in OPS:
            raise ValueError('unknown IPC operation')
        with self._lock:
            if self._sock.fileno() < 0:
                raise ConnectionError('IPC client closed')
            try:
                _send(self._sock, {'op': op, 'args': args})
                reply = _receive(self._reader)
                if 'error' not in reply:
                    result = reply['result']
                    if op == 'read_obs':
                        frame = reply['frame']
                        if result['stamp_ns'] != frame['stamp_ns']:
                            raise ValueError('observation metadata stamp differs from ring stamp')
                        result['images'] = self._copy(frame)
                    return result
            except BaseException:
                self._resources.close()  # outcome unknown; never reconnect or replay
                raise
            finally:
                if op == 'close':
                    self._resources.close()
            raise RuntimeError(reply['error'])

    def close(self):
        with self._lock:
            self._resources.close()
