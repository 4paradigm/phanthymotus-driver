"""Record the joint commands a live teleop session actually sends, then replay them.

Recording captures what the card published (degrees on the ROS1 topics), not what
the robot measured, so a replay reproduces the operator's command path. Playback
is a different authority from a live session: it takes the same channel leases,
refuses to start while teleop is streaming, clamps the first frame to the
measured pose, and honours the controller's joint limits on every frame.
"""
from __future__ import annotations

import json
import math
import os
import threading
import time
from pathlib import Path
from uuid import uuid4

SCHEMA = 'kuavo5w.teleop.recording/1'
ARM_TOPIC = '/kuavo_arm_traj'
HEAD_TOPIC = '/robot_head_motion_data'
CHANNELS = ('arms', 'head', 'lower_body', 'base')
MODES = (3,)
MAX_FRAMES = 20000
MAX_STEP_RAD = .005      # per frame at speed 1, i.e. 0.3 rad/s at 60 Hz
MAX_TRACKING_RAD = 1.0   # measured vs commanded before playback aborts
MAX_BYTES = 64 * 1024 * 1024
HEAD_LIMITS_DEG = (30., 25.)


def default_directory():
    base = os.environ.get('KUAVO_DATA_DIR') or '/config'
    return Path(base) / 'kuavo5w' / 'teleop_recordings'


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
            with path.open() as stream:
                header = json.loads(stream.readline())
                last = None
                for line in stream:
                    if line.strip():
                        last = json.loads(line)
        except (OSError, ValueError):
            continue
        if not isinstance(header, dict) or header.get('schema') != SCHEMA:
            continue
        items.append({'file': path.name, 'created_unix': header.get('created_unix'),
                      'frames': (last or {}).get('frames'),
                      'complete': (last or {}).get('type') == 'complete',
                      'bytes': path.stat().st_size})
    return items


def latest_recording(directory=None):
    """Newest complete recording, or None. Used when play gets no file."""
    complete = [r for r in list_recordings(directory) if r.get('complete')]
    if not complete:
        return None
    complete.sort(key=lambda r: r.get('created_unix') or 0)
    return complete[-1]['file']


def read_recording(path):
    frames, header = [], None
    with Path(path).open() as stream:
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
            if value.get('type') != 'frame':
                continue
            frames.append({'t_ns': int(value['t_ns']),
                           'arms': _numbers(value['arms'], 14, 'arms'),
                           'head': _numbers(value['head'], 2, 'head')})
    if header is None:
        raise ValueError('recording_empty')
    if len(frames) < 2:
        raise ValueError('recording_too_short')
    for previous, current in zip(frames, frames[1:]):
        if current['t_ns'] < previous['t_ns']:
            raise ValueError('recording_time_regressed')
    return header, frames


class Player:
    """Replays a recording on the robot topics under the teleop leases."""

    def __init__(self, bundle, directory=None):
        self.bundle = bundle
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

    def status(self):
        with self._lock:
            return {'state': self._state, 'file': self._file, 'published': self._published,
                    'error': self._error, 'playing': self._state == 'playing',
                    'tracking_error_rad': round(self._tracking, 3)}

    def play(self, name, *, speed=1., start='measured'):
        with self._lock:
            if self._state == 'playing':
                raise RuntimeError('playback_already_running')
            if str(name).startswith('/') or '..' in str(name) or not str(name).endswith('.jsonl'):
                raise ValueError('invalid_recording_name')
            path = self.directory / name
            _, frames = read_recording(path)
            speed = float(speed)
            if not math.isfinite(speed) or not .1 <= speed <= 2.:
                raise ValueError('playback_speed_must_be_between_0.1_and_2')
            self.bundle.state.require_motion(MODES)
            self._stop.clear()
            self._published, self._error, self._file = 0, None, name
            self._state = 'playing'
            self._thread = threading.Thread(target=self._run, args=(frames, speed, start),
                                            name='kuavo-teleop-playback', daemon=True)
            self._thread.start()
            return {'state': 'playing', 'file': name, 'frames': len(frames), 'speed': speed,
                    'stop_basis': 'command_stream_stopped_not_physical_stop_confirmation'}

    def stop(self):
        self._stop.set()
        thread = self._thread
        if thread is not None and thread is not threading.current_thread():
            thread.join(3)
        return self.status()

    # -- internals -------------------------------------------------------
    def _acquire(self, first):
        measured = self.bundle.sensors.joint_positions()[0][4:18]
        for values, now, limit in ((first['arms'], measured, .25),):
            for i, want in enumerate(values):
                values[i] = max(now[i] - limit, min(now[i] + limit, want))
        for channel in CHANNELS:
            aid, _ = self.bundle.tracker.begin(channel, 'teleop_control', notify=False)
            self._leases[channel] = aid

    def _publish(self, frame):
        self.bundle.sensors.validate_joint_target('arm', frame['arms'])
        head = [max(-math.radians(limit), min(math.radians(limit), v))
                for v, limit in zip(frame['head'], HEAD_LIMITS_DEG)]
        self.bundle.ros1.publish(ARM_TOPIC, 'sensor_msgs/JointState', {
            'header': {'seq': 0, 'stamp': {'secs': 0, 'nsecs': 0}, 'frame_id': ''},
            'name': [f'joint{i}' for i in range(1, 15)],
            'position': [math.degrees(v) for v in frame['arms']], 'velocity': [], 'effort': []})
        self.bundle.ros1.publish(HEAD_TOPIC, 'kuavo_msgs/robotHeadMotionData',
                                 {'joint_data': [math.degrees(v) for v in head]})

    def _run(self, frames, speed, start):
        try:
            self.bundle.zero_head()
            self._acquire(frames[0])
            previous, previous_t = frames[0], 0.
            origin = time.monotonic()
            for frame in frames:
                if self._stop.is_set():
                    break
                for channel, aid in self._leases.items():
                    if not self.bundle.tracker.current(channel, aid):
                        raise RuntimeError('playback_lease_cancelled')
                due = origin + (frame['t_ns'] / 1e9) / speed
                while not self._stop.is_set():
                    remaining = due - time.monotonic()
                    if remaining <= 0:
                        break
                    time.sleep(min(remaining, .05))
                if self._stop.is_set():
                    break
                # A recording can contain a step (an edit, a dropped frame). Slew
                # it instead of replaying a jump the motors will complain about.
                dt = max(frame['t_ns'] - previous_t, 0) / 1e9
                limit = max(MAX_STEP_RAD, .3 * dt) * speed
                commanded = [
                    max(prev - limit, min(prev + limit, want))
                    for prev, want in zip(previous['arms'], frame['arms'])
                ]
                measured = list(self.bundle.sensors.joint_positions()[0][4:18])
                # Compare against what we are about to command: if the robot is
                # already far from it, the replay is out of sync with reality.
                self._tracking = max(abs(a - b) for a, b in zip(measured, commanded))
                if self._tracking > MAX_TRACKING_RAD:
                    raise RuntimeError(f'playback_tracking_error:err={self._tracking:.2f}rad')
                self._publish({'arms': commanded, 'head': frame['head']})
                previous, previous_t = {'arms': commanded, 'head': frame['head']}, frame['t_ns']
                self._published += 1
            with self._lock:
                self._state = 'idle'
        except Exception as exc:
            with self._lock:
                self._error = f'{type(exc).__name__}: {exc}'
                self._state = 'error'
        finally:
            with self._lock:
                for channel, aid in list(self._leases.items()):
                    if self.bundle.tracker.current(channel, aid):
                        self.bundle.tracker.finish(channel, aid, 'teleop_control', 'completed',
                                                   {'reason': 'playback_finished'})
                self._leases.clear()
                if self._state == 'playing':
                    self._state = 'idle'
