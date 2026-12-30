"""Record the joint commands a live teleop session actually sends, then replay them.

Recording stores the dual-arm commands in radians plus measured head metadata
for the existing file schema. Playback only sends the arms; it takes the same
channel leases, refuses to start while teleop is streaming, moves to the first
frame at a bounded rate, and validates arm targets on every frame.
"""
from __future__ import annotations

import errno
import io
import json
import math
import os
import stat
import threading
import time
from pathlib import Path
from uuid import uuid4

SCHEMA = 'kuavo5w.teleop.recording/1'
ARM_TOPIC = '/kuavo_arm_traj'
CHANNELS = ('arms', 'lower_body', 'base')
MODES = (3,)
MAX_FRAMES = 20000
MAX_STEP_RAD = .005      # per frame at speed 1, i.e. 0.3 rad/s at 60 Hz
# Measured-vs-commanded arm error that aborts playback, matching the live
# executor's `max_tracking_error_rad` default. 0.35 rad was observed inside a
# normal controller ramp and faulted a healthy session, so this sits above that
# ramp; it is not a measured safety ceiling. What bounds the motion itself is
# MAX_STEP_RAD, re-checked against fresh feedback before every frame.
MAX_TRACKING_RAD = 1.0
MAX_BYTES = 64 * 1024 * 1024
RECORDING_ROUNDING_TOLERANCE_RAD = 1e-6
COMPLETION_TIMEOUT = 1500  # Includes slower replay, approach and completion delivery.
PLAYBACK_BUDGET_SECONDS = COMPLETION_TIMEOUT - 200


def validate_speed_scale(value):
    if type(value) not in (int, float) or not .5 <= value <= 2.:
        raise ValueError('invalid_speed_scale: expected a number between 0.5 and 2')
    return float(value)


def speed_scale_field():
    return {'type': 'number', 'title': '回放倍速', 'minimum': .5, 'maximum': 2., 'default': 1.,
            'description': '回放倍速，0.5～2，默认 1；实际速度受双臂限速约束，预览与执行须一致'}


def playback_active(bundle):
    """Ask every card through its public `playing()`; never read its player."""
    return any(getattr(plugin, 'playing', lambda: False)() for plugin in getattr(bundle, 'plugins', []))


def shared_recorder(bundle, directory=None):
    """The bundle's single teleop recorder, created by whichever card asks first."""
    if bundle is None:
        return Recorder(directory or None)
    if getattr(bundle, 'teleop_recorder', None) is None:
        bundle.teleop_recorder = Recorder(directory or None)
    return bundle.teleop_recorder


def check_playback_duration(frames, speed):
    # Account for both retimed waits and the existing per-command slew limit.
    # A slow clip must be rejected before motion rather than outlive Core's ACP.
    elapsed = 0.
    for previous, frame in zip(frames, frames[1:]):
        delta = max(abs(a-b) for a,b in zip(previous['arms'], frame['arms']))
        steps = math.ceil(max(0., delta - 1e-6) / MAX_STEP_RAD)
        elapsed = max(elapsed, frame['t_ns'] / 1e9 / speed) + steps / 60
    if elapsed > PLAYBACK_BUDGET_SECONDS:
        raise ValueError('playback_duration_exceeds_completion_budget: choose a faster speed or shorter recording')


class AcceptedActionId(str):
    response_mark = 'kuavo_playback_accepted'


def default_directory():
    base = os.environ.get('KUAVO_DATA_DIR') or '/config'
    return Path(base) / 'kuavo5w' / 'teleop_recordings'


def recording_path(directory, filename, *, allow_stem=False):
    if (not isinstance(filename, str) or not filename or '\x00' in filename
            or Path(filename).name != filename or filename in ('.', '..')):
        raise ValueError('invalid_recording_name')
    if not filename.endswith('.jsonl'):
        if not allow_stem:
            raise ValueError('invalid_recording_name')
        filename += '.jsonl'
    path = Path(directory) / filename
    info = path.lstat()
    if not stat.S_ISREG(info.st_mode):
        raise ValueError('invalid_recording_file')
    if info.st_size > MAX_BYTES:
        raise ValueError('recording_too_large')
    return path


def _open_recording(path):
    # Validate the opened inode too: a link swapped in after lstat must not be
    # followed, and a FIFO must never block a card's read/stop handling.
    try:
        fd = os.open(path, os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK)
    except OSError as exc:
        if exc.errno == errno.ELOOP:
            raise ValueError('invalid_recording_file') from exc
        raise
    try:
        info = os.fstat(fd)
        if not stat.S_ISREG(info.st_mode):
            raise ValueError('invalid_recording_file')
        if info.st_size > MAX_BYTES:
            raise ValueError('recording_too_large')
        return os.fdopen(fd, 'r', encoding='utf-8')
    except Exception:
        os.close(fd)
        raise


def read_recording_bytes(path):
    with _open_recording(path) as stream:
        data = stream.buffer.read(MAX_BYTES + 1)
    if len(data) > MAX_BYTES:
        raise ValueError('recording_too_large')
    return data


def _numbers(value, size, name):
    if (not isinstance(value, (list, tuple)) or len(value) != size
            or any(type(v) not in (int, float) or not math.isfinite(v) for v in value)):
        raise ValueError(f'{name}_must_be_{size}_finite_numbers')
    return [float(v) for v in value]


class Recorder:
    """Append-only JSONL recorder; one file per session, atomic on completion."""

    def __init__(self, directory=None, *, clock=time.monotonic_ns):
        self.directory = Path(directory or default_directory())
        self.clock = clock
        self._lock = threading.RLock()
        self._stream = None
        self._partial = None
        self._final = None
        self._origin = None
        self._last_t = 0
        self._frames = 0
        self._bytes = 0
        self._error = None

    def start(self, meta=None):
        with self._lock:
            if self._stream is not None:
                raise RuntimeError('recording_already_active')
            self.directory.mkdir(parents=True, exist_ok=True, mode=0o700)
            name = 'kuavo5w-' + uuid4().hex + '.jsonl'
            self._final = self.directory / name
            self._partial = self.directory / (name + '.partial')
            stream = os.fdopen(os.open(self._partial, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600), 'w')
            header = {'type': 'header', 'schema': SCHEMA, 'units': {'arms': 'rad', 'head': 'rad'},
                      'created_unix': time.time(), **(meta or {})}
            raw = json.dumps(header, separators=(',', ':')) + '\n'
            stream.write(raw)
            stream.flush()
            self._stream, self._origin, self._frames, self._bytes = stream, self.clock(), 0, len(raw)
            self._last_t, self._error = 0, None
            return {'recording': True, 'file': name}

    def append(self, arms, head):
        with self._lock:
            if self._stream is None or self._error:
                return
            try:
                arms = _numbers(arms, 14, 'arms')
                head = _numbers(head, 2, 'head')
            except ValueError as exc:
                self._error = str(exc)
                return
            t = self.clock() - self._origin
            if t < self._last_t:
                self._error = 'recording_time_regressed'
                return
            raw = json.dumps({'type': 'frame', 't_ns': t,
                              'arms': [round(v, 6) for v in arms],
                              'head': [round(v, 6) for v in head]},
                             separators=(',', ':')) + '\n'
            if self._frames >= MAX_FRAMES or self._bytes + len(raw) > MAX_BYTES:
                self._error = 'recording_limit_reached'
                return
            self._stream.write(raw)
            self._last_t, self._frames = t, self._frames + 1
            self._bytes += len(raw)
            if self._frames % 20 == 0:
                self._stream.flush()

    def status(self):
        with self._lock:
            return {'recording': self._stream is not None, 'frames': self._frames,
                    'seconds': round(self._last_t / 1e9, 3) if self._origin else 0.,
                    'file': self._final.name if self._final else None, 'error': self._error}

    def stop(self):
        with self._lock:
            if self._stream is None:
                return {'recording': False, 'frames': 0}
            if not self._error and self._frames < 2:
                self._error = 'recording_too_short'
            summary = {'type': 'complete', 'frames': self._frames,
                       'duration_ns': self._last_t, 'error': self._error}
            try:
                self._stream.write(json.dumps(summary, separators=(',', ':')) + '\n')
                self._stream.flush()
                os.fsync(self._stream.fileno())
                self._stream.close()
                if self._error:
                    self._partial.unlink(missing_ok=True)
                else:
                    self._partial.rename(self._final)
            except OSError as exc:
                self._error = str(exc)
            self._stream = None
            result = {'recording': False, 'frames': self._frames,
                      'seconds': round(self._last_t / 1e9, 3),
                      'file': self._final.name if not self._error else None,
                      'error': self._error}
            self._partial = self._final = None
            self._origin = None
            self._frames = self._last_t = self._bytes = 0
            return result


def list_recordings(directory=None):
    folder = Path(directory or default_directory())
    if not folder.is_dir():
        return []
    items = []
    for path in sorted(folder.glob('kuavo5w-*.jsonl')):
        try:
            with _open_recording(path) as stream:
                size = os.fstat(stream.fileno()).st_size
                header = json.loads(stream.readline())
                last = None
                for line in stream:
                    if line.strip():
                        last = json.loads(line)
        except (OSError, ValueError):
            continue
        if not isinstance(header, dict) or header.get('schema') != SCHEMA or not isinstance(last, dict):
            continue
        items.append({'file': path.name, 'created_unix': header.get('created_unix'),
                      'frames': (last or {}).get('frames'),
                      'complete': (last or {}).get('type') == 'complete',
                      'bytes': size})
    return items


def latest_recording(directory=None):
    """Newest complete recording, or None. Used when play gets no file."""
    complete = [r for r in list_recordings(directory) if r.get('complete')]
    if not complete:
        return None
    complete.sort(key=lambda r: r.get('created_unix') or 0)
    return complete[-1]['file']


def read_recording(path):
    return parse_recording(read_recording_bytes(path))


def parse_recording(data):
    if not isinstance(data, bytes) or len(data) > MAX_BYTES:
        raise ValueError('invalid_recording_data')
    frames, header = [], None
    summary = None
    with io.StringIO(data.decode('utf-8')) as stream:
        first = True
        for line in stream:
            if not line.strip():
                continue
            value = json.loads(line)
            if first:
                if not isinstance(value, dict) or value.get('schema') != SCHEMA:
                    raise ValueError('recording_schema_mismatch')
                header, first = value, False
                continue
            if summary is not None:
                raise ValueError('recording_data_after_complete')
            if not isinstance(value, dict):
                raise ValueError('invalid_recording_frame')
            if value.get('type') == 'complete':
                summary = value
                continue
            if value.get('type') != 'frame' or len(frames) >= MAX_FRAMES:
                raise ValueError('invalid_recording_frame')
            if type(value.get('t_ns')) is not int or value['t_ns'] < 0:
                raise ValueError('invalid_recording_time')
            frames.append({'t_ns': int(value['t_ns']),
                           'arms': _numbers(value['arms'], 14, 'arms'),
                           'head': _numbers(value['head'], 2, 'head')})
    if header is None:
        raise ValueError('recording_empty')
    if len(frames) < 2:
        raise ValueError('recording_too_short')
    if (not summary or summary.get('error') or summary.get('frames') != len(frames)
            or summary.get('duration_ns') != frames[-1]['t_ns']):
        raise ValueError('recording_incomplete')
    for previous, current in zip(frames, frames[1:]):
        if current['t_ns'] < previous['t_ns']:
            raise ValueError('recording_time_regressed')
    return header, frames


def checked_playback_frames(sensors, frames):
    """Check the whole clip before motion; repair only JSON rounding at limits.

    Recorder writes six decimal places. A command exactly at a verified limit
    can round a fraction of a microradian beyond it when read back.
    """
    bounds = sensors.joint_bounds('arm')
    if len(bounds) != 14:
        raise RuntimeError('runtime_arm_limit_count_mismatch')
    checked, adjusted = [], 0
    for frame_number, frame in enumerate(frames, 1):
        arms = []
        for joint, (value, (low, high)) in enumerate(zip(frame['arms'], bounds)):
            excess = max(low-value, value-high, 0.)
            if excess > RECORDING_ROUNDING_TOLERANCE_RAD:
                raise ValueError(
                    f'recording_arm_outside_runtime_limits:frame={frame_number},'
                    f'joint={joint},excess_rad={excess:.6g}; record_again')
            bounded = max(low, min(high, value))
            adjusted += bounded != value
            arms.append(bounded)
        checked.append(dict(frame, arms=arms))
    return checked, adjusted


class _PlaybackCancelled(InterruptedError):
    """The command stream lost authority or was explicitly cancelled."""


class Player:
    """Replays a recording on the robot topics under the teleop leases."""

    def __init__(self, bundle, directory=None, *, tool_name='teleop_control', await_response=False):
        self.bundle = bundle
        self.tool_name = tool_name
        self.await_response = await_response
        self._response_sent = threading.Event()
        self.directory = Path(directory or default_directory())
        self._lock = threading.RLock()
        self._thread = None
        self._stop = threading.Event()
        self._leases = {}
        self._state = 'idle'
        self._error = None
        self._published = 0
        self._file = None
        self._tracking = 0.
        self._action_id = None
        self._outcome = 'idle'
        self._speed = 1.

    def status(self):
        with self._lock:
            return {'state': self._state, 'file': self._file, 'published': self._published,
                    'error': self._error, 'playing': self._state == 'playing',
                    'action_id': str(self._action_id) if self._action_id else None,
                    'status': self._outcome,
                    'speed_scale': self._speed,
                    'result': {'error': self._error, 'reason': self._error,
                               'physical_stop_confirmed': False,
                               'published': self._published},
                    'tracking_error_rad': round(self._tracking, 3)}

    def play(self, name, *, speed=1., recording_data=None, prepare=None):
        with self._lock:
            speed = validate_speed_scale(speed)
            if self._state == 'playing':
                raise RuntimeError('playback_already_running')
            # Do not clear a stop received during validation or BaseArm preparation.
            self._stop.clear()
            self._response_sent.clear()
            path = recording_path(self.directory, name)
            header, frames = parse_recording(read_recording_bytes(path) if recording_data is None else recording_data)
            binding = header.get('binding')
            if binding is not None and (not isinstance(binding, dict) or
                    binding.get('model_sha256') != self.bundle.sensors.teleop_snapshot()['model_sha256']):
                raise ValueError('recording_model_changed')
            frames, rounding_adjustments = checked_playback_frames(self.bundle.sensors, frames)
            check_playback_duration(frames, speed)
            if self.bundle.state.motion_send_uncertain or self.bundle.state.motion_blocked:
                raise RuntimeError('robot_control_reconciliation_required')
            if self._stop.is_set():
                raise RuntimeError('playback_cancelled_before_start')
            # BaseArm preparation can publish a hold. Validate the entire clip first.
            if prepare is not None:
                prepare()
            if self._stop.is_set():
                raise RuntimeError('playback_cancelled_before_start')
            self.bundle.state.require_motion(MODES)
            with self.bundle.tracker.lock:
                self._acquire(frames[0])
                self._published, self._error, self._file = 0, None, name
                self._speed = speed
                self._state = 'playing'
                self._outcome = 'running'
                thread = threading.Thread(target=self._run, args=(frames, speed),
                                          name='kuavo-teleop-playback', daemon=True)
                try:
                    thread.start()
                    self._thread = thread
                    if self.await_response:
                        self.bundle.tracker.admit('arms', self._action_id)
                except Exception:
                    self._stop.set()
                    self._response_sent.set()
                    self._thread = None
                    self._state = self._outcome = 'error'
                    for channel, aid in self._leases.items():
                        self.bundle.tracker.finish(channel, aid, self.tool_name, 'error',
                                                   {'reason': 'playback_worker_start_failed'})
                    self._leases.clear()
                    raise
            return {'state': 'playing', 'file': name, 'frames': len(frames), 'speed': speed,
                    'speed_scale': speed,
                    'rounding_adjustments': rounding_adjustments,
                    'action_id': AcceptedActionId(self._action_id) if self.await_response
                                 else self._action_id, 'status': 'running',
                    'stop_basis': 'command_stream_stopped_not_physical_stop_confirmation'}

    def stop(self):
        self._stop.set()
        self._response_sent.set()
        thread = self._thread
        if thread is not None and thread is not threading.current_thread():
            thread.join(3)
            if thread.is_alive():
                raise RuntimeError('playback_stop_timeout_authority_unresolved')
        return self.status()

    def response_sent(self, action_id):
        if str(action_id) == str(self._action_id):
            if self.await_response:
                self.bundle.tracker.responses.release(action_id)
            self._response_sent.set()

    # -- internals -------------------------------------------------------
    def _acquire(self, first):
        self.bundle.sensors.validate_joint_target('arm', first['arms'])
        try:
            for channel in CHANNELS:
                aid, _ = self.bundle.tracker.begin(channel, self.tool_name,
                                                  notify=channel == 'arms' and not self.await_response)
                self._leases[channel] = aid
            self._action_id = self._leases['arms']
        except Exception:
            for channel, aid in list(self._leases.items()):
                self.bundle.tracker.finish(channel, aid, self.tool_name, 'cancelled',
                                           {'reason': 'playback_acquire_failed'})
            self._leases.clear()
            raise

    def _publish(self, frame):
        self.bundle.sensors.validate_joint_target('arm', frame['arms'])
        try:
            self.bundle.ros1.publish(ARM_TOPIC, 'sensor_msgs/JointState', {
                'header': {'seq': 0, 'stamp': {'secs': 0, 'nsecs': 0}, 'frame_id': ''},
                'name': [f'joint{i}' for i in range(1, 15)],
                'position': [math.degrees(v) for v in frame['arms']], 'velocity': [], 'effort': []})
        except Exception:
            self.bundle.state.motion_blocked = True
            self.bundle.state.motion_send_uncertain = True
            raise

    def _send_checked(self, arms):
        with self.bundle.tracker.lock:
            if self._stop.is_set() or not all(self.bundle.tracker.current(c, aid)
                                              for c, aid in self._leases.items()):
                raise _PlaybackCancelled('playback_lease_cancelled')
            self.bundle.state.require_motion(MODES)
            if self.bundle.state.motion_send_uncertain or self.bundle.state.motion_blocked:
                raise RuntimeError('robot_control_reconciliation_required')
            q = self.bundle.sensors.joint_positions()[0]
            self._tracking = max(abs(a-b) for a,b in zip(q[4:18], arms))
            if self._tracking > MAX_TRACKING_RAD:
                raise RuntimeError(f'playback_tracking_error:err={self._tracking:.2f}rad')
            self._publish({'arms': arms})
            self._published += 1

    def _approach(self, first):
        q = self.bundle.sensors.joint_positions()[0]
        arms = list(q[4:18])
        while max(abs(a-b) for a,b in zip(arms, first['arms'])) > 1e-6:
            if self._stop.wait(1/60):
                break
            arms = [a+max(-MAX_STEP_RAD, min(MAX_STEP_RAD, b-a)) for a,b in zip(arms, first['arms'])]
            self._send_checked(arms)
        return arms

    def _run(self, frames, speed):
        try:
            previous = self._approach(frames[0])
            origin = time.monotonic()
            # The approach already reaches frame zero. Replaying it again is
            # harmless but loses one period and can make short clips jitter.
            for frame in frames[1:]:
                if self._stop.is_set():
                    break
                for channel, aid in self._leases.items():
                    if not self.bundle.tracker.current(channel, aid):
                        self._stop.set()
                        break
                due = origin + (frame['t_ns'] / 1e9) / speed
                while not self._stop.is_set():
                    remaining = due - time.monotonic()
                    if remaining <= 0:
                        break
                    if not all(self.bundle.tracker.current(c, aid) for c, aid in self._leases.items()):
                        self._stop.set()
                        break
                    time.sleep(min(remaining, .05))
                if self._stop.is_set():
                    break
                # Even a malformed recording gap cannot turn into one large
                # joint command. Interpolate at a bounded motor command rate.
                while max(abs(a-b) for a,b in zip(previous, frame['arms'])) > 1e-6:
                    if self._stop.wait(1/60):
                        break
                    arms = [a+max(-MAX_STEP_RAD, min(MAX_STEP_RAD, b-a))
                            for a,b in zip(previous, frame['arms'])]
                    self._send_checked(arms)
                    previous = arms
            outcome = 'cancelled' if self._stop.is_set() else 'completed'
        except _PlaybackCancelled:
            self._stop.set()
            outcome = 'cancelled'
        except Exception as exc:
            with self._lock:
                self._error = f'{type(exc).__name__}: {exc}'
                outcome = 'error'
        finally:
            if self.await_response and not self._response_sent.wait(5):
                outcome = 'error'
                if self._error is None:
                    self._error = 'playback_response_not_confirmed'
            if outcome == 'completed' and self._stop.is_set():
                outcome = 'cancelled'
            with self._lock, self.bundle.tracker.lock:
                for channel, aid in reversed(list(self._leases.items())):
                    if self.bundle.tracker.current(channel, aid):
                        self.bundle.tracker.finish(channel, aid, self.tool_name, outcome,
                                                   {'reason': self._error or 'playback_finished',
                                                    'physical_stop_confirmed': False})
                self._leases.clear()
                self._outcome = outcome
                self._state = 'error' if outcome == 'error' else 'idle'
