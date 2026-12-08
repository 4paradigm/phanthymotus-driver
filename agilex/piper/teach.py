"""Teaching recordings and guarded waypoint playback for one PiPER or a pair."""

from concurrent.futures import ThreadPoolExecutor
from contextlib import contextmanager, nullcontext
from copy import deepcopy
from dataclasses import dataclass, field
from datetime import datetime, timezone
import json
import os
from pathlib import Path
import re
import tempfile
import threading
import time

from common.vendor_runtime import action_schema, tool
from agilex.piper.control import healthy, mode_name
from agilex.piper.intent_motion import checked_state, fresh, joint_limit_violations
from agilex.piper.intent_teaching import exit_teaching_and_hold
from agilex.piper.path_capability import adapter_serial
from agilex.piper.runtime import PiperRuntime
from agilex.piper.user_motion import (
    JOINT_ARRIVAL_TOLERANCE_DEG,
    MOVEMENT_TIMEOUT_SECONDS,
    OFFICIAL_ZERO_JOINTS,
    execute_target,
    require_controller_idle,
    vector,
)


TEACH = 'piper_teach'
TEACH_MOTION_ACTIONS = ('play', 'return_zero')
SIDES = ('left', 'right')
SAMPLE_SECONDS = .2
MAX_SAMPLE_GAP_SECONDS = .5
RECORD_SECONDS = 30
MAX_POINTS = int(RECORD_SECONDS / SAMPLE_SECONDS) + 1
PLAY_SECONDS = 240
PLAY_SPEED_PERCENT = 1
TRAJECTORY_NAME = re.compile(r'[a-z0-9][a-z0-9_-]{0,63}')
ACTIONS = {
    'start_trajectory': ('Start recording', ['trajectory'], 'Record the selected arms in drag teaching.'),
    'stop_trajectory': ('Save recording', [], 'Save the recording. Exit drag teaching on the selected arms.'),
    'list_trajectories': ('List trajectories', [], 'List saved recordings and their arms.'),
    'delete_trajectory': ('Delete trajectory', ['trajectory'], 'Delete a saved trajectory.'),
    'preview_playback': ('Check playback start', ['trajectory'], 'Compare each recorded arm with its saved start pose.'),
    'play': ('Play', ['trajectory', 'workspace_clear'], 'Replay at low speed. Use Check playback start first.'),
    'check_zero': ('Check zero', [], 'Read joint angles, zero deviation and limit violations.'),
    'return_zero': ('Return to zero', ['workspace_clear'],
                    'Hold and exit stopped teaching when supported, then return one arm to zero at low speed.'),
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
    sources: dict
    started_at: float = field(default_factory=time.monotonic)
    point_count: int = 1
    finish: threading.Event = field(default_factory=threading.Event)
    done: threading.Event = field(default_factory=threading.Event)
    result: dict = field(default_factory=dict)


def _joint_point(angles, bounds, side):
    point = vector(angles, 6, 'Joint angles')
    violations = joint_limit_violations(point, bounds)
    if violations:
        first = violations[0]
        low, high = first['limits_deg']
        raise ValueError(f'The {side} arm J{first["joint"]} exceeds the effective joint limits. '
                         f'Angle {first["actual_deg"]:g}°, allowed [{low:g}, {high:g}]°.')
    return point


def _joint_error(angles, target):
    return max(abs(q - t) for q, t in zip(angles, target))


def _near(angles, target):
    return _joint_error(angles, target) <= JOINT_ARRIVAL_TOLERANCE_DEG


def confirm_workspace(value):
    if value is not True:
        raise ValueError('Confirm that the workspace is clear.')


class TeachCard:
    def __init__(self, runtime):
        self.runtime = runtime
        self.primary_side, self.arms = self._configure_arms(runtime)
        self.directory = runtime.data_dir / 'teach'
        self.lock = threading.Lock()
        self.recording = None
        self.last_recording = None
        self.playback = {'state': 'idle'}

    @staticmethod
    def _configure_arms(runtime):
        settings = runtime.config.get('teach', {})
        if not isinstance(settings, dict) or set(settings) - {'primary_side', 'secondary'}:
            raise ValueError('teach accepts primary_side and secondary.')
        primary = settings.get('primary_side', 'left')
        if primary not in SIDES:
            raise ValueError('teach.primary_side must be left or right.')
        arms = {primary: runtime}
        secondary = settings.get('secondary')
        if secondary is None:
            return primary, arms
        if runtime.config.get('can_transport', 'socketcan') != 'socketcan':
            raise ValueError('Dual-arm Teach requires SocketCAN.')
        if not isinstance(secondary, dict) or set(secondary) - {'can_interface', 'data_dir', 'joint_limits_deg'}:
            raise ValueError('teach.secondary accepts can_interface, data_dir and joint_limits_deg.')
        interface, data_dir = secondary.get('can_interface'), secondary.get('data_dir')
        if (not isinstance(interface, str) or not re.fullmatch(r'[\w.-]{1,15}', interface, re.ASCII)
                or interface == runtime.config.get('can_interface', 'can0')):
            raise ValueError('teach.secondary requires a distinct CAN interface.')
        if not isinstance(data_dir, str) or not data_dir.strip() or Path(data_dir).resolve() == runtime.data_dir.resolve():
            raise ValueError('teach.secondary requires a distinct arm data directory.')
        peer = {**runtime.config, **secondary}
        other = next(side for side in SIDES if side != primary)
        arms[other] = PiperRuntime(peer, driver_factory=runtime.factory)
        return primary, arms

    def cancel_secondary_motion(self):
        for side, arm in self.arms.items():
            driver = arm.driver
            if side != self.primary_side and driver is not None:
                driver.cancel_motion()

    def close(self):
        if len(self.arms) == 2 and self.runtime.gate.acquire(timeout=2):
            try:
                for side, arm in self.arms.items():
                    if side != self.primary_side:
                        arm.stop()
            finally:
                self.runtime.gate.release()

    def get_tool(self):
        actions = {name: (params, description) for name, (_, params, description) in ACTIONS.items()}
        schema = action_schema(actions, {
            'trajectory': {'type': 'string', 'title': 'Trajectory name', 'maxLength': 64,
                           'description': 'Use lowercase letters, digits, hyphens or underscores.'},
            'workspace_clear': {'type': 'boolean', 'title': 'Confirm workspace is clear',
                                'enum': [False, True], 'default': False},
        })
        if len(self.arms) == 2:
            schema['properties']['arm'] = {'type': 'string', 'title': 'Arms to record', 'default': 'both',
                                           'enum': ['both', *SIDES],
                                           'oneOf': [{'const': name, 'title': name.capitalize()}
                                                     for name in ('both', *SIDES)]}
            schema['x-action-params']['start_trajectory']['params'] = ['trajectory', 'arm']
            schema['properties']['zero_arm'] = {'type': 'string', 'title': 'Arm to return', 'enum': list(SIDES),
                                               'oneOf': [{'const': side, 'title': side.capitalize()} for side in SIDES]}
            schema['x-action-params']['return_zero']['params'] = ['zero_arm', 'workspace_clear']
        labels = [{'const': name, 'title': title} for name, (title, _, _) in ACTIONS.items()]
        schema['properties']['action'].update(default='status', oneOf=labels)
        schema.update({
            'additionalProperties': False, 'x-manual-execution': True, 'x-resource': 'arm',
            'x-is-dangerous': True,
            'x-hooks': {hook: {'action': 'stop_motion'} for hook in ('on_interrupt_motion', 'on_interrupt_all')},
            'x-completion': {'actions': list(TEACH_MOTION_ACTIONS), 'timeout': PLAY_SECONDS + MOVEMENT_TIMEOUT_SECONDS + 30},
        })
        return {**tool(TEACH, 'actuator', 'Record and replay measured PiPER joint waypoints.', schema), 'title': 'Teach'}

    def dispatch(self, action, args):
        if action not in ACTIONS:
            raise ValueError('Unknown Teach action.')
        unknown = set(args) - {'action', '_tool_name', 'instance_id', 'trajectory', 'workspace_clear', 'arm', 'zero_arm'}
        if action == 'info' and args.get('input_topic') == '':
            unknown.discard('input_topic')
        if unknown:
            raise ValueError('Unexpected parameters: ' + ', '.join(sorted(unknown)))
        if 'trajectory' in ACTIONS[action][1]:
            name = args.get('trajectory')
            self._path(name)
        if action == 'preview_playback':
            return self._preview_playback(name)
        if action == 'check_zero':
            return self.check_zero()
        if action in TEACH_MOTION_ACTIONS:
            confirm_workspace(args.get('workspace_clear'))
            if action == 'return_zero':
                self._zero_side(args.get('zero_arm'))
            if self.runtime.config.get('async_actions', True):
                return self.runtime.run_async(TEACH, action, {**args, '_tool_name': TEACH})
            return self.dispatch_motion(action, args)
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
            return self._start_recording(name, self._selection(args.get('arm')))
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
                    'arms': {side: self._interface(side) for side in self.arms},
                    'recording': self._recording_status(),
                    'playback': dict(self.playback),
                    'last_action': self.runtime.last_actions.get(TEACH)})

    def dispatch_motion(self, action, args):
        if action == 'return_zero':
            return self.return_zero(args.get('zero_arm'), workspace_clear=args.get('workspace_clear'))
        return self.play(args['trajectory'], workspace_clear=args.get('workspace_clear'))

    def _zero_side(self, side):
        if len(self.arms) == 1 and side in (None, ''):
            return self.primary_side
        if not isinstance(side, str) or side not in self.arms:
            raise ValueError('Select one arm to return to zero.')
        return side

    def _recording_status(self):
        job = self.recording
        if job is None:
            return self.last_recording
        return {'state': 'saving' if job.finish.is_set() else 'recording', 'trajectory': job.name,
                'arms': list(job.sources), 'points': job.point_count,
                'elapsed_seconds': round(time.monotonic() - job.started_at, 1), 'max_seconds': RECORD_SECONDS}

    def _selection(self, selection):
        if selection in (None, ''):
            return tuple(sorted(self.arms))
        if selection == 'both' and len(self.arms) == 2:
            return SIDES
        if isinstance(selection, str) and selection in self.arms:
            return (selection,)
        raise ValueError('Select an arm configured for Teach.')

    def _interface(self, side):
        return self.arms[side].config.get('can_interface', 'can0')

    def _connect(self, side):
        driver = self.arms[side].connected(cancel_event=self.runtime.cancel)
        if side != self.primary_side:
            with self.runtime.lifecycle:
                if self.runtime.cancel.is_set():
                    raise RuntimeError('Teach operation cancelled.')
                driver.cancelled.clear()
        return driver

    def _path(self, name):
        if not isinstance(name, str) or not TRAJECTORY_NAME.fullmatch(name):
            raise ValueError('Use 1–64 lowercase letters, digits, hyphens or underscores, starting with a letter or digit.')
        return self.directory / f'{name}.json'

    def _source(self, side=None):
        interface = self._interface(side or self.primary_side)
        return {'can_interface': interface, 'adapter_serial': adapter_serial(interface)}

    @staticmethod
    def _summary(name, record):
        return {'trajectory': name, 'recorded_at': record['recorded_at'], 'arms': list(record['sources']),
                'points': len(record['points']),
                'duration_seconds': round(record['points'][-1][0], 2)}

    def _load(self, path):
        if path.is_symlink() or path.stat().st_size > 128 * 1024:
            raise ValueError('Invalid trajectory file.')
        record = json.loads(path.read_text(encoding='utf-8'))
        if not isinstance(record, dict) or record.get('version') not in (1, 2):
            raise ValueError('Invalid trajectory version.')
        sources = {self.primary_side: record.get('source')} if record['version'] == 1 else record.get('sources')
        if (not isinstance(sources, dict) or not sources
                or any(side not in self.arms or source != self._source(side) for side, source in sources.items())):
            raise ValueError('The trajectory does not match the configured PiPER CAN adapter and interface for each arm.')
        record['sources'] = {side: sources[side] for side in sorted(sources)}
        points = record.get('points')
        if (not isinstance(record.get('recorded_at'), str) or not isinstance(points, list)
                or not 2 <= len(points) <= MAX_POINTS):
            raise ValueError('Invalid trajectory metadata.')
        previous = None
        width = 1 + 6 * len(sources)
        for point in points:
            elapsed, *_ = vector(point, width, 'Timestamp and joint angles')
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

    def _start_recording(self, name, sides):
        reservation = self.runtime.operation(TEACH, 'start_trajectory')
        reservation.__enter__()
        started = False
        try:
            if os.path.lexists(self._path(name)):
                raise ValueError('This trajectory name already exists.')
            drivers = {side: self._connect(side) for side in sides}
            states = {side: self._record_state(driver) for side, driver in drivers.items()}
            missing = [side for side, state in states.items() if not self._teaching(state)]
            if missing:
                raise RuntimeError(f'Enter drag teaching on the PiPER first. Waiting for: {", ".join(missing)}.')
            bounds = {side: driver.joint_bounds_deg() for side, driver in drivers.items()}
            initial = self._sample(0, states, bounds)
            job = Recording(name, {side: self._source(side) for side in sides})
            worker = threading.Thread(target=self._record, daemon=True, name=f'{TEACH}-record',
                                      args=(job, reservation, drivers, bounds, states, initial))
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
            return {'state': 'recording', 'trajectory': name, 'arms': list(sides)}
        finally:
            if not started:
                reservation.__exit__(None, None, None)

    @staticmethod
    def _sample(elapsed, states, bounds):
        return [elapsed, *(q for side, state in states.items()
                           for q in _joint_point(state.joints_deg, bounds[side], side))]

    def _record(self, job, reservation, drivers, bounds, states, initial):
        result = {'state': 'failed', 'trajectory': job.name, 'reason': 'Recording did not finish.'}
        points = [initial]
        stamps = {side: state.feedback_time for side, state in states.items()}
        recorded_at = datetime.now(timezone.utc).isoformat(timespec='seconds')
        end_reason = 'saved'
        try:
            while not self.runtime.cancel.is_set() and not job.finish.wait(SAMPLE_SECONDS):
                elapsed = time.monotonic() - job.started_at
                if elapsed > RECORD_SECONDS or len(points) >= MAX_POINTS:
                    end_reason = 'duration_limit'
                    break
                states = {side: self._record_state(driver) for side, driver in drivers.items()}
                exited = [side for side, state in states.items() if not self._teaching(state)]
                gaps = {side: state.feedback_time - stamps[side] for side, state in states.items()}
                if (any(gap < 0 or gap > MAX_SAMPLE_GAP_SECONDS for gap in gaps.values())
                        or elapsed - points[-1][0] > MAX_SAMPLE_GAP_SECONDS):
                    raise RuntimeError('Joint feedback was interrupted. The recording was discarded.')
                if exited:
                    for side in exited:
                        state = states[side]
                        if not state.teach_status.startswith(('DISABLED', 'STOP_RECORDING')) or mode_name(state) == 'other':
                            raise RuntimeError(f'The {side} arm left recording in an unexpected state.')
                    end_reason = 'teaching_ended'
                    break
                if all(gap > 0 for gap in gaps.values()):
                    points.append(self._sample(elapsed, states, bounds))
                    stamps = {side: state.feedback_time for side, state in states.items()}
                    with self.lock:
                        job.point_count = len(points)
            if self.runtime.cancel.is_set():
                raise RuntimeError('Recording cancelled.')
            if len(points) < 2:
                raise RuntimeError('Record at least two fresh joint samples before saving.')
            if any(self._source(side) != source for side, source in job.sources.items()):
                raise RuntimeError('A CAN adapter changed during recording.')
            record = {'version': 2, 'sources': job.sources, 'recorded_at': recorded_at, 'points': points}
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
    def _waypoints(driver, record, side):
        bounds = driver.joint_bounds_deg()
        start = 1 + 6 * list(record['sources']).index(side)
        return [_joint_point(point[start:start + 6], bounds, side) for point in record['points']]

    @contextmanager
    def _read_arm(self, side):
        arm = self.arms[side]
        with arm.connection_lock:
            driver = arm.driver
            if driver is None and side != self.primary_side and not self.runtime.closed and not self.runtime.gate.locked():
                driver = arm.connected()
            if self.runtime.closed or driver is None:
                raise RuntimeError('Waiting for live arm feedback.')
            yield driver

    def check_zero(self):
        arms = {}
        for side in self.arms:
            try:
                with self._read_arm(side) as driver:
                    feedback = driver.factory_zero_status(JOINT_ARRIVAL_TOLERANCE_DEG)
                    outside = joint_limit_violations(feedback['joints_deg'], driver.joint_bounds_deg())
                arms[side] = {**feedback, 'outside_limits': outside,
                              'at_zero': feedback['feedback_near_zero'] and not outside}
            except (OSError, ValueError, RuntimeError) as exc:
                arms[side] = {'state': 'unavailable', 'reason': str(exc)}
        return {'arms': arms, 'target_deg': OFFICIAL_ZERO_JOINTS, 'motion_enabled': self.runtime.motion_enabled}

    def return_zero(self, side, *, workspace_clear=False):
        confirm_workspace(workspace_clear)
        side = self._zero_side(side)
        with self.runtime.operation(TEACH, 'return_zero'):
            self.runtime.require_motion_permission()
            driver = self._connect(side)
            state = checked_state(driver, allow_teaching=True)
            target = _joint_point(OFFICIAL_ZERO_JOINTS, driver.joint_bounds_deg(), side)
            if state.control_mode.startswith('TEACHING_MODE'):
                exit_teaching_and_hold(driver, require_permission=self.runtime.require_motion_permission)
            state = checked_state(driver, ready=True)
            require_controller_idle(driver)
            moved = state.joints_deg != target
            if moved:
                execute_target(driver, target, PLAY_SPEED_PERCENT, 'joints',
                               require_permission=self.runtime.require_motion_permission,
                               boundary_settling=True,
                               check_cancelled=lambda: self._check_motion_cancelled(driver))
            with self.runtime.lifecycle:
                self._confirm_waypoint({side: driver}, {side: target})
            return {'state': 'completed', 'arm': side, 'target_deg': target, 'executed': moved}

    def _preview_arm(self, record, side):
        result = {'motion_enabled': self.runtime.motion_enabled, 'tolerance_deg': JOINT_ARRIVAL_TOLERANCE_DEG}
        blockers = []
        try:
            with self._read_arm(side) as driver:
                waypoints = self._waypoints(driver, record, side)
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

    def _preview_playback(self, name):
        try:
            record = self._load(self._path(name))
        except (OSError, ValueError) as exc:
            return {'trajectory': name, 'state': 'unavailable', 'reason': str(exc)}
        arms = {side: self._preview_arm(record, side) for side in record['sources']}
        if len(arms) == 1:
            return {'trajectory': name, 'arm': next(iter(arms)), **next(iter(arms.values()))}
        statuses = {arm['state'] for arm in arms.values()}
        state = 'unavailable' if 'unavailable' in statuses else 'blocked' if 'blocked' in statuses else 'ready'
        return {'trajectory': name, 'state': state, 'arms': arms,
                'at_start': all(arm.get('at_start', False) for arm in arms.values())}

    def _check_motion_cancelled(self, driver):
        if self.runtime.cancel.is_set():
            raise RuntimeError('Teach motion was cancelled.')
        driver._check_cancelled()

    def _confirm_waypoint(self, drivers, targets):
        if self.runtime.cancel.is_set():
            raise RuntimeError('Playback cancelled.')
        self.runtime.require_motion_permission()
        for side, driver in drivers.items():
            driver._check_cancelled()
            state = checked_state(driver, ready=True)
            require_controller_idle(driver)
            difference = _joint_error(state.joints_deg, targets[side])
            if difference > JOINT_ARRIVAL_TOLERANCE_DEG:
                raise RuntimeError(f'The {side} arm differs from the expected waypoint by {difference:.3f}°. '
                                   f'Allowed difference: {JOINT_ARRIVAL_TOLERANCE_DEG:g}°.')

    def _waypoint_ready(self, drivers, expected, deadline):
        while time.monotonic() < deadline:
            self._confirm_waypoint(drivers, expected)
            with self.lock:
                if self.playback['state'] == 'playing':
                    return
                self.playback['state'] = 'paused'
            self.runtime.cancel.wait(.1)
        raise RuntimeError('Playback exceeded its time limit.')

    def _move_round(self, drivers, expected, targets, executor):
        changed = [side for side, target in targets.items() if not _near(expected[side], target)]
        failed = threading.Event()

        def move(side):
            driver = drivers[side]

            def check_cancelled():
                self._check_motion_cancelled(driver)
                if failed.is_set():
                    raise RuntimeError('Teach playback was stopped.')
                for peer, other in drivers.items():
                    if peer != side:
                        state = checked_state(other, ready=True)
                        if peer not in changed:
                            require_controller_idle(other)
                            if not _near(state.joints_deg, expected[peer]):
                                raise RuntimeError(f'The stationary {peer} arm moved away from its waypoint.')

            try:
                execute_target(driver, targets[side], PLAY_SPEED_PERCENT, 'joints',
                               require_permission=self.runtime.require_motion_permission,
                               check_cancelled=check_cancelled)
            except BaseException:
                failed.set()
                raise

        if len(changed) <= 1:
            for side in changed:
                move(side)
        else:
            futures = {side: executor.submit(move, side) for side in changed}
            errors = [f'{side}: {error}' for side, future in futures.items() if (error := future.exception())]
            if errors:
                raise RuntimeError(' | '.join(errors))
        return changed

    def play(self, name, *, workspace_clear=False):
        confirm_workspace(workspace_clear)
        with self.runtime.operation(TEACH, 'play'):
            with self.lock:
                self.playback = {'state': 'playing', 'trajectory': name, 'waypoint': 0}
            try:
                self.runtime.require_motion_permission()
                record = self._load(self._path(name))
                drivers = {side: self._connect(side) for side in record['sources']}
                plans = {side: self._waypoints(driver, record, side) for side, driver in drivers.items()}
                points = len(record['points'])
                with self.lock:
                    self.playback.update(arms=list(drivers), points=points)
                deadline = time.monotonic() + PLAY_SECONDS
                expected = {side: plan[0] for side, plan in plans.items()}
                moved = False
                pool = ThreadPoolExecutor(max_workers=2) if len(plans) == 2 else nullcontext()
                with pool as executor:
                    for index in range(1, points):
                        self._waypoint_ready(drivers, expected, deadline)
                        targets = {side: plan[index] for side, plan in plans.items()}
                        changed = self._move_round(drivers, expected, targets, executor)
                        expected.update({side: targets[side] for side in changed})
                        moved = moved or bool(changed)
                        with self.lock:
                            self.playback['waypoint'] = index
                with self.runtime.lifecycle:
                    self._confirm_waypoint(drivers, {side: plan[-1] for side, plan in plans.items()})
                    with self.lock:
                        self.playback['state'] = 'completed'
                return {'state': 'completed', 'trajectory': name, 'executed': moved,
                        'points': points, 'arms': list(drivers)}
            except (RuntimeError, ValueError, OSError) as exc:
                with self.lock:
                    self.playback['reason'] = str(exc)
                raise
            finally:
                with self.lock:
                    if self.playback['state'] != 'completed':
                        self.playback['state'] = 'cancelled' if self.runtime.cancel.is_set() else 'failed'
