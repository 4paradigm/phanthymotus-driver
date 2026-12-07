"""Single-arm teaching recordings and guarded joint waypoint playback."""

from copy import deepcopy
from dataclasses import dataclass, field
from datetime import datetime, timezone
import json
import os
import re
import tempfile
import threading
import time

from common.vendor_runtime import action_schema, tool
from agilex.piper.control import healthy, mode_name
from agilex.piper.intent_motion import checked_state, fresh
from agilex.piper.path_capability import adapter_serial
from agilex.piper.user_motion import (
    JOINT_ARRIVAL_TOLERANCE_DEG,
    MOVEMENT_TIMEOUT_SECONDS,
    execute_target,
    require_controller_idle,
    vector,
)


TEACH = 'piper_teach'
SAMPLE_SECONDS = .2
MAX_SAMPLE_GAP_SECONDS = .5
RECORD_SECONDS = 30
MAX_POINTS = int(RECORD_SECONDS / SAMPLE_SECONDS) + 1
PLAY_SECONDS = 240
PLAY_SPEED_PERCENT = 1
TRAJECTORY_NAME = re.compile(r'[a-z0-9][a-z0-9_-]{0,63}')
ACTIONS = {
    'start_trajectory': ('Start recording', ['trajectory'], 'Record after entering drag teaching on the arm.'),
    'stop_trajectory': ('Save recording', [], 'Save the recording. Exit drag teaching on the arm.'),
    'list_trajectories': ('List trajectories', [], 'List saved trajectories for this arm.'),
    'delete_trajectory': ('Delete trajectory', ['trajectory'], 'Delete a saved trajectory.'),
    'preview_playback': ('Check playback start', ['trajectory'], 'Compare the current arm with the saved start pose.'),
    'play': ('Play', ['trajectory', 'workspace_clear'], 'Replay at low speed. Use Check playback start first.'),
    'pause': ('Pause', [], 'Pause at the next confirmed waypoint. Use Stop to interrupt a move.'),
    'resume': ('Resume', [], 'Continue from a confirmed pause.'),
    'stop_motion': ('Stop', [], 'Cancel playback or discard the unfinished recording.'),
    'status': ('Get status', [], 'Read recording and playback status.'),
    'start': ('Start', [], 'Make the card ready.'),
    'stop': ('Stop card', [], 'Stop the card.'),
    'info': ('Info', [], 'Read card status.'),
}


@dataclass
class Recording:
    name: str
    source: dict
    started_at: float = field(default_factory=time.monotonic)
    point_count: int = 1
    finish: threading.Event = field(default_factory=threading.Event)
    done: threading.Event = field(default_factory=threading.Event)
    result: dict = field(default_factory=dict)


def _joint_point(angles, bounds):
    point = vector(angles, 6, 'Joint angles')
    if len(bounds) != len(point) or any(not low <= q <= high for q, (low, high) in zip(point, bounds)):
        raise ValueError('A waypoint exceeds the effective joint limits.')
    return point


def _joint_error(angles, target):
    return max(abs(q - t) for q, t in zip(angles, target))


def _near(angles, target):
    return _joint_error(angles, target) <= JOINT_ARRIVAL_TOLERANCE_DEG


def confirm_workspace(value):
    if value is not True:
        raise ValueError('Confirm that the playback workspace is clear.')


class TeachCard:
    def __init__(self, runtime):
        self.runtime = runtime
        self.source = runtime.config.get('can_interface', 'can0')
        self.directory = runtime.data_dir / 'teach'
        self.lock = threading.Lock()
        self.recording = None
        self.last_recording = None
        self.playback = {'state': 'idle'}

    @staticmethod
    def get_tool():
        schema = action_schema({name: (params, description) for name, (_, params, description) in ACTIONS.items()}, {
            'trajectory': {'type': 'string', 'title': 'Trajectory name', 'maxLength': 64,
                           'description': 'Use lowercase letters, digits, hyphens or underscores.'},
            'workspace_clear': {'type': 'boolean', 'title': 'Confirm workspace is clear',
                                'enum': [False, True], 'default': False},
        })
        labels = [{'const': name, 'title': title} for name, (title, _, _) in ACTIONS.items()]
        schema['properties']['action'].update(default='status', oneOf=labels)
        schema.update({
            'additionalProperties': False, 'x-manual-execution': True, 'x-resource': 'arm',
            'x-is-dangerous': True,
            'x-hooks': {hook: {'action': 'stop_motion'} for hook in ('on_interrupt_motion', 'on_interrupt_all')},
            'x-completion': {'actions': ['play'], 'timeout': PLAY_SECONDS + MOVEMENT_TIMEOUT_SECONDS + 30},
        })
        return {**tool(TEACH, 'actuator', 'Record and replay measured PiPER joint waypoints.', schema), 'title': 'Teach'}

    def dispatch(self, action, args):
        if action not in ACTIONS:
            raise ValueError('Unknown Teach action.')
        unknown = set(args) - {'action', '_tool_name', 'instance_id', 'trajectory', 'workspace_clear'}
        if action == 'info' and args.get('input_topic') == '':
            unknown.discard('input_topic')
        if unknown:
            raise ValueError('Unexpected parameters: ' + ', '.join(sorted(unknown)))
        if 'trajectory' in ACTIONS[action][1]:
            name = args.get('trajectory')
            self._path(name)
        if action == 'preview_playback':
            return self._preview_playback(name)
        if action == 'play':
            confirm_workspace(args.get('workspace_clear'))
            if self.runtime.config.get('async_actions', True):
                return self.runtime.run_async(TEACH, 'play', {
                    '_tool_name': TEACH, 'trajectory': name, 'workspace_clear': True,
                })
            return self.play(name, workspace_clear=True)
        if action == 'start':
            with self.runtime.lifecycle:
                if self.runtime.active_card == TEACH:
                    return {'state': 'stopping' if self.runtime.cancel.is_set() else 'ready'}
            self.runtime.start(TEACH)
            return {'state': 'ready'}
        if action == 'stop':
            return self.runtime.request_stop(TEACH)
        if action == 'stop_motion':
            stopped = self.runtime.request_stop(TEACH, close_card=False)
            return {**stopped, 'state': 'stopping' if stopped['operation_stopping'] else 'idle'}
        if action == 'start_trajectory':
            return self._start_recording(name)
        if action == 'stop_trajectory':
            return self._finish_recording()
        if action in {'pause', 'resume'}:
            return self._pause(action)
        if action == 'list_trajectories':
            return {'trajectories': self._list()}
        if action == 'delete_trajectory':
            with self.runtime.operation(TEACH, action):
                self._path(name).unlink()
            return {'state': 'deleted', 'trajectory': name}
        with self.lock:
            return deepcopy({'state': 'idle' if self.runtime.closed or TEACH in self.runtime.stopped_cards else 'ready',
                    'recording': self._recording_status(),
                    'playback': dict(self.playback),
                    'last_action': self.runtime.last_actions.get(TEACH)})

    def _recording_status(self):
        job = self.recording
        if job is None:
            return self.last_recording
        return {'state': 'saving' if job.finish.is_set() else 'recording', 'trajectory': job.name,
                'points': job.point_count, 'elapsed_seconds': round(time.monotonic() - job.started_at, 1),
                'max_seconds': RECORD_SECONDS}

    def _path(self, name):
        if not isinstance(name, str) or not TRAJECTORY_NAME.fullmatch(name):
            raise ValueError('Use 1–64 lowercase letters, digits, hyphens or underscores, starting with a letter or digit.')
        return self.directory / f'{name}.json'

    def _source(self):
        return {'can_interface': self.source, 'adapter_serial': adapter_serial(self.source)}

    @staticmethod
    def _summary(name, record):
        return {'trajectory': name, 'recorded_at': record['recorded_at'], 'points': len(record['points']),
                'duration_seconds': round(record['points'][-1][0], 2)}

    def _load(self, path):
        if path.is_symlink() or path.stat().st_size > 128 * 1024:
            raise ValueError('Invalid trajectory file.')
        record = json.loads(path.read_text(encoding='utf-8'))
        if not isinstance(record, dict) or record.get('version') != 1 or record.get('source') != self._source():
            raise ValueError('The trajectory does not belong to this PiPER CAN adapter and interface.')
        points = record.get('points')
        if (not isinstance(record.get('recorded_at'), str) or not isinstance(points, list)
                or not 2 <= len(points) <= MAX_POINTS):
            raise ValueError('Invalid trajectory metadata.')
        previous = None
        for point in points:
            elapsed, *_ = vector(point, 7, 'Timestamp and joint angles')
            valid_gap = elapsed == 0 if previous is None else 0 < elapsed - previous <= MAX_SAMPLE_GAP_SECONDS
            if not valid_gap or elapsed > RECORD_SECONDS:
                raise ValueError('Invalid trajectory sample times or a gap over 0.5 seconds.')
            previous = elapsed
        return record

    def _list(self):
        records = []
        for path in sorted(self.directory.glob('*.json')):
            if TRAJECTORY_NAME.fullmatch(path.stem):
                try:
                    records.append(self._summary(path.stem, self._load(path)))
                except (OSError, ValueError) as exc:
                    records.append({'trajectory': path.stem, 'state': 'unavailable', 'reason': str(exc)})
        return records

    def _publish(self, name, record):
        self.directory.mkdir(parents=True, exist_ok=True)
        temporary = None
        try:
            with tempfile.NamedTemporaryFile(mode='w', encoding='utf-8', dir=self.directory, delete=False) as stream:
                temporary = stream.name
                json.dump(record, stream, allow_nan=False, separators=(',', ':'))
                stream.flush()
                os.fsync(stream.fileno())
            with self.runtime.lifecycle:
                if self.runtime.cancel.is_set():
                    raise RuntimeError('Recording cancelled.')
                os.link(temporary, self._path(name))
        finally:
            if temporary is not None:
                os.unlink(temporary)

    @staticmethod
    def _record_state(driver):
        state = driver.get_state()
        if not fresh(state.feedback_time):
            raise RuntimeError('Joint feedback is stale; recording was stopped.')
        healthy(state, teaching=mode_name(state) == 'teaching')
        return state

    @staticmethod
    def _teaching(state):
        return mode_name(state) == 'teaching' and state.teach_status.startswith('START_RECORD')

    def _start_recording(self, name):
        reservation = self.runtime.operation(TEACH, 'start_trajectory')
        reservation.__enter__()
        started = False
        try:
            if os.path.lexists(self._path(name)):
                raise ValueError('This trajectory name already exists.')
            driver = self.runtime.connected(cancel_event=self.runtime.cancel)
            state = self._record_state(driver)
            if not self._teaching(state):
                raise RuntimeError('Enter drag teaching on the PiPER first, then start recording.')
            bounds = driver.joint_bounds_deg()
            initial = _joint_point(state.joints_deg, bounds)
            job = Recording(name, self._source())
            worker = threading.Thread(target=self._record, daemon=True, name=f'{TEACH}-record',
                                      args=(job, reservation, driver, bounds, state.feedback_time, initial))
            with self.runtime.lifecycle, self.lock:
                if self.runtime.cancel.is_set():
                    raise RuntimeError('Recording cancelled before it started.')
                self.recording = job
                try:
                    worker.start()
                    started = True
                finally:
                    if not started:
                        self.recording = None
            return {'state': 'recording', 'trajectory': name}
        finally:
            if not started:
                reservation.__exit__(None, None, None)

    def _record(self, job, reservation, driver, bounds, stamp, initial):
        result = {'state': 'failed', 'trajectory': job.name, 'reason': 'Recording did not finish.'}
        points = [[0, *initial]]
        recorded_at = datetime.now(timezone.utc).isoformat(timespec='seconds')
        end_reason = 'saved'
        try:
            while not self.runtime.cancel.is_set() and not job.finish.wait(SAMPLE_SECONDS):
                elapsed = time.monotonic() - job.started_at
                if elapsed > RECORD_SECONDS or len(points) >= MAX_POINTS:
                    end_reason = 'duration_limit'
                    break
                state = self._record_state(driver)
                if not self._teaching(state):
                    if state.teach_status.startswith(('DISABLED', 'STOP_RECORDING')) and mode_name(state) != 'other':
                        end_reason = 'teaching_ended'
                        break
                    raise RuntimeError('The controller left recording in an unexpected state.')
                if (state.feedback_time < stamp or state.feedback_time - stamp > MAX_SAMPLE_GAP_SECONDS
                        or elapsed - points[-1][0] > MAX_SAMPLE_GAP_SECONDS):
                    raise RuntimeError('Joint feedback was interrupted. The recording was discarded.')
                if state.feedback_time > stamp:
                    points.append([elapsed, *_joint_point(state.joints_deg, bounds)])
                    stamp = state.feedback_time
                    with self.lock:
                        job.point_count = len(points)
            if self.runtime.cancel.is_set():
                raise RuntimeError('Recording cancelled.')
            if len(points) < 2:
                raise RuntimeError('Record at least two fresh joint samples before saving.')
            if self._source() != job.source:
                raise RuntimeError('The CAN adapter changed during recording.')
            record = {'version': 1, 'source': job.source, 'recorded_at': recorded_at, 'points': points}
            self._publish(job.name, record)
            result = {'state': 'recorded', 'end_reason': end_reason, **self._summary(job.name, record)}
        except (RuntimeError, ValueError, OSError) as exc:
            result = {'state': 'cancelled' if self.runtime.cancel.is_set() else 'failed',
                      'trajectory': job.name, 'reason': str(exc)}
        finally:
            with self.lock:
                job.result = self.last_recording = result
                self.recording = None
            reservation.__exit__(None, None, None)
            job.done.set()

    def _finish_recording(self):
        with self.lock:
            job = self.recording
            if job is None:
                return dict(self.last_recording or {'state': 'idle'})
            job.finish.set()
        if job.done.wait(timeout=2):
            return dict(job.result)
        return {'state': 'saving', 'trajectory': job.name}

    def _pause(self, action):
        requested, requested_state = ('playing', 'pausing') if action == 'pause' else ('paused', 'playing')
        with self.lock:
            if self.playback['state'] != requested:
                raise RuntimeError('Pause requires active playback. Resume requires a confirmed pause.')
            self.playback['state'] = requested_state
            return dict(self.playback)

    @staticmethod
    def _waypoints(driver, record):
        bounds = driver.joint_bounds_deg()
        return [_joint_point(point[1:], bounds) for point in record['points']]

    def _preview_playback(self, name):
        result = {'trajectory': name, 'motion_enabled': self.runtime.motion_enabled,
                  'tolerance_deg': JOINT_ARRIVAL_TOLERANCE_DEG}
        blockers = []
        try:
            record = self._load(self._path(name))
            with self.runtime.connection_lock:
                driver = self.runtime.driver
                if self.runtime.closed or driver is None:
                    raise RuntimeError('Waiting for live arm feedback.')
                waypoints = self._waypoints(driver, record)
                state = checked_state(driver, ready=True)
                try:
                    require_controller_idle(driver)
                except RuntimeError as exc:
                    blockers.append(str(exc))
        except (OSError, ValueError, RuntimeError) as exc:
            return {**result, 'state': 'unavailable', 'reason': str(exc)}
        current, start = state.joints_deg, waypoints[0]
        difference = _joint_error(current, start)
        if not result['motion_enabled']:
            blockers.append('Motion is disabled for this driver.')
        if self.runtime.gate.locked():
            blockers.append('The PiPER driver is busy.')
        if difference > JOINT_ARRIVAL_TOLERANCE_DEG:
            blockers.append('The arm is outside the recorded start tolerance.')
        return {**result, 'state': 'blocked' if blockers else 'ready', 'blockers': blockers,
                'at_start': difference <= JOINT_ARRIVAL_TOLERANCE_DEG,
                'max_difference_deg': round(difference, 3), 'current_joints_deg': current,
                'start_joints_deg': start, 'points': len(waypoints)}

    def _waypoint_ready(self, driver, expected, deadline):
        while time.monotonic() < deadline:
            if self.runtime.cancel.is_set():
                raise RuntimeError('Playback cancelled.')
            self.runtime.require_motion_permission()
            driver._check_cancelled()
            state = checked_state(driver, ready=True)
            require_controller_idle(driver)
            difference = _joint_error(state.joints_deg, expected)
            if difference > JOINT_ARRIVAL_TOLERANCE_DEG:
                raise RuntimeError(f'The arm differs from the expected waypoint by {difference:.3f}°. '
                                   f'Allowed difference: {JOINT_ARRIVAL_TOLERANCE_DEG:g}°.')
            with self.lock:
                if self.playback['state'] == 'playing':
                    return
                self.playback['state'] = 'paused'
            self.runtime.cancel.wait(.1)
        raise RuntimeError('Playback exceeded its time limit.')

    def play(self, name, *, workspace_clear=False):
        confirm_workspace(workspace_clear)
        with self.runtime.operation(TEACH, 'play'):
            with self.lock:
                self.playback = {'state': 'playing', 'trajectory': name, 'waypoint': 0}
            try:
                self.runtime.require_motion_permission()
                record = self._load(self._path(name))
                driver = self.runtime.connected(cancel_event=self.runtime.cancel)
                waypoints = self._waypoints(driver, record)
                with self.lock:
                    self.playback['points'] = len(waypoints)
                deadline = time.monotonic() + PLAY_SECONDS
                expected = waypoints[0]
                moved = False
                for index, point in enumerate(waypoints[1:], 1):
                    self._waypoint_ready(driver, expected, deadline)
                    if not _near(expected, point):
                        execute_target(driver, point, PLAY_SPEED_PERCENT, 'joints',
                                       require_permission=self.runtime.require_motion_permission)
                        expected = point
                        moved = True
                    with self.lock:
                        self.playback['waypoint'] = index
                with self.runtime.lifecycle:
                    if self.runtime.cancel.is_set():
                        raise RuntimeError('Playback cancelled.')
                    self.runtime.require_motion_permission()
                    with self.lock:
                        self.playback['state'] = 'completed'
                return {'state': 'completed', 'trajectory': name, 'executed': moved, 'points': len(waypoints)}
            except (RuntimeError, ValueError, OSError) as exc:
                with self.lock:
                    self.playback['reason'] = str(exc)
                raise
            finally:
                with self.lock:
                    if self.playback['state'] != 'completed':
                        self.playback['state'] = 'cancelled' if self.runtime.cancel.is_set() else 'failed'
