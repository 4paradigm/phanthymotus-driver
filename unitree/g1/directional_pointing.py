"""One-shot, body-relative indications with the G1_23 fixed right hand."""
import json
import inspect
import logging
import math
import threading
import time
import uuid
from collections import OrderedDict

from directional_commissioning import CommissioningTrial
from directional_receipts import save_terminal


class DirectionalPointing:
    PREFIX = 'g1_directional_pointing'
    MAX_HOLD_S = 5.0
    HISTORY_SIZE = 32

    def __init__(self, backend, notify=None, *, base_available=None):
        self.model = backend.kinematics
        self.tolerance = self.model.angular_tolerance_deg
        self.backend = backend
        self.trial = CommissioningTrial.from_backend(backend)
        self.bounded_ik = getattr(self.model, 'solver_mode', None) == 'bounded_ik'
        if self.bounded_ik and self.trial:
            raise ValueError('directional_conflicting_solver_modes')
        # Public task sector is deliberately narrower than the model's
        # full-sphere geometry, which remains useful for paths and correction.
        self.yaw_limits_deg = (-180., 90.)
        self.pitch_limits_deg = (-90., 90.)
        if self.bounded_ik:
            self.yaw_limits_deg = (max(-180., self.model.yaw_limits_deg[0]),
                                   min(90., self.model.yaw_limits_deg[1]))
            self.pitch_limits_deg = tuple(self.model.pitch_limits_deg)
            if self.yaw_limits_deg[0] >= self.yaw_limits_deg[1]:
                raise ValueError('directional_empty_yaw_sector')
        self.receipt_directory = getattr(backend, 'config', {}).get('receipt_directory')
        self.notify = notify
        self.base_available = base_available
        self._lock = threading.RLock()
        self._active = None
        self._project_stop = None
        self._history = OrderedDict()
        self._enabled = True
        self._closed = False
        self._handback_pending = False

    def get_tool(self):
        tool = {
            'name': self.PREFIX, 'type': 'actuator', 'multiInstance': False,
            'description': '静止 G1_23 的固定右手方向示意。使用已验证姿态。'
                           '方向位于 torso_link，X 向前、Y 向左、Z 向上。'
                           'point 验证角度后执行，终态由 ACP 回报；stop 按 ID 停止任务。',
            'inputSchema': {
                'type': 'object', 'required': ['action'],
                'properties': {
                    'action': {'type': 'string', 'enum': ['point', 'stop']},
                    'yaw_deg': {'type': 'number', 'minimum': -180, 'maximum': 90,
                                'description': '偏向角（度）：正前为 0，向左为正。'},
                    'pitch_deg': {'type': 'number', 'minimum': -90, 'maximum': 90,
                                  'description': '俯仰角（度）：水平为 0，向上为正。'},
                    'hold_s': {'type': 'number', 'minimum': 0.1, 'maximum': self.MAX_HOLD_S,
                               'default': 1.0, 'description': 'Time to hold the measured pose (s).'},
                    'action_id': {'type': 'string', 'description': 'ID returned by point.'},
                },
                'x-action-params': {
                    'point': {'params': ['yaw_deg', 'pitch_deg', 'hold_s'],
                              'required': ['yaw_deg', 'pitch_deg'],
                              'description': '校验并执行右手指向，受理后返回 action_id。'},
                    'stop': {'params': ['action_id'], 'required': ['action_id'],
                             'description': '停止指定任务，返回停止结果。'},
                },
                'x-hooks': {hook: {'action': 'stop', 'params': {'_interrupt_active': True}}
                            for hook in ('on_interrupt_motion', 'on_interrupt_all')},
                'x-resource': ['arm_r', 'base'],
                'x-completion': {'actions': ['point'], 'timeout': 120},
            },
        }
        if self.bounded_ik:
            yaw_min, yaw_max = self.yaw_limits_deg
            pitch_min, pitch_max = self.pitch_limits_deg
            props = tool['inputSchema']['properties']
            props['yaw_deg'].update(minimum=yaw_min, maximum=yaw_max,
                                    description=f'偏航角 {yaw_min:g} 到 {yaw_max:g} 度，正前为 0，向左为正。')
            props['pitch_deg'].update(minimum=pitch_min, maximum=pitch_max,
                                      description=f'俯仰角 {pitch_min:g} 到 {pitch_max:g} 度，水平为 0，向上为正。')
            props['hold_s']['description'] = '达到指向姿态后保持的秒数，默认 1 秒。'
            tool['description'] = ('G1_23 在常规运控模式下保持底盘静止，用固定右手按输入角度指向，'
                                   '左臂保持调用起始时的实测姿态。每次从当前姿态规划，'
                                   '方向相对 torso_link。任务占用底盘与双臂，'
                                   f'反馈指向误差不超过 {self.model.angular_tolerance_deg:g} 度'
                                   '并连续保持 hold_s 后完成，'
                                   '通过 ACP 回报指向误差、左臂保持偏差和执行结果。')
            tool['inputSchema']['x-resource'] = ['arm_l', 'arm_r', 'base']
        elif self.trial:
            tool['description'] = ('G1_23 现场单次试跑。指定右手方向，保持 1 秒；'
                                   '指向精度待外测。需要现场操作员提供一次性试跑码。')
            schema = tool['inputSchema']
            schema['properties']['operator_code'] = {
                'type': 'string', 'writeOnly': True, 'format': 'password', 'x-sensitive': True,
                'description': '仅用于本次调用的现场试跑码，请勿保存到画布配置。'}
            point = schema['x-action-params']['point']
            point['params'].append('operator_code')
            point['required'] += ['hold_s', 'operator_code']
        return tool

    def start(self):
        pass  # Bundle startup does not claim the arm.

    def stop(self):
        self._stop_active(shutdown=True)

    def _base_reserved(self):
        # A terminal ACP error can precede the executor confirming handback.
        if self._handback_pending:
            try:
                state = self.backend.arm.status()
                release = state.get('release') or {}
                if (state.get('ownership_held') is False and state.get('output_active') is False
                        and release.get('state') == 'completed' and release.get('handback_confirmed') is True):
                    self._handback_pending = False
            except Exception:
                pass
        return self._active is not None or self._handback_pending

    def dispatch_base(self, dispatch, action, args):
        # Queries, lifecycle calls and physical stops must be available even
        # while IK planning holds the point admission lock.
        if (action in ('start', 'stop', 'info', 'status', 'check', 'list', 'stop_move',
                       'emergency_stop', 'interrupt_motion', 'stop_nav', 'pause_nav')
                or action.startswith(('get_', 'list_'))
                or (action == 'switch_mode' and args.get('mode') in ('emergency_stop', 'get_current_mode'))):
            return dispatch(action, args)
        with self._lock:
            if self._base_reserved():
                return {'error': 'directional_base_reserved'}
            return dispatch(action, args)

    def _project_state(self):
        job = self._project_stop
        if job is not None:
            if not job['done'].is_set():
                return {'state': 'stopping'}
            if job['result']['state'] == 'error':
                return {'state': 'error', 'error': job['result']['reason']}
        return {'state': 'running' if self._enabled else 'idle'}

    def _stop_active(self, shutdown=False):
        with self._lock:
            self._enabled = False
            self._closed |= shutdown
            job = self._active
            if job is not None:
                self._project_stop = job
                job.setdefault('stop_reason', 'driver_shutdown' if shutdown else 'project_stopped')
                job['stop'].set()
            if not shutdown:
                return self._project_state()
        if job is not None:  # Driver shutdown must precede teardown of shared hardware.
            job['worker'].join()

    def _stop_task(self, args):
        with self._lock:
            job = self._active
            if 'action_id' in args:
                ident = args['action_id']
                if not isinstance(ident, str) or ident not in self._history:
                    return {'error': 'unknown action_id'}
                if job is None or job['id'] != ident:
                    return dict(self._history[ident])
                reason = 'stop_requested'
            else:
                if job is None:
                    return {'state': 'idle'}
                reason = 'motion_interrupted'
            job.setdefault('stop_reason', reason)
            job['stop'].set()
            if 'action_id' not in args:
                return {'state': 'stopping', 'action_id': job['id']}
        # Let the worker finish handback without holding the dispatch lock.
        # Completion of the HTTP callback is independent of physical handback.
        if not job['done'].wait(15):
            return {'action_id': job['id'], 'state': 'stopping', 'error': 'stop_not_yet_confirmed'}
        return dict(job['result'])

    def _plan(self, args, hold):
        if args.get('frame', 'torso_link') != 'torso_link' or args.get('side', 'right') != 'right':
            raise ValueError('only the right arm and torso_link frame are supported')
        if 'direction' in args:
            raise ValueError('point accepts yaw_deg and pitch_deg')
        yaw = args.get('yaw_deg')
        pitch = args.get('pitch_deg')
        yaw_min, yaw_max = self.yaw_limits_deg
        pitch_min, pitch_max = self.pitch_limits_deg
        if type(yaw) not in (int, float) or not yaw_min <= yaw <= yaw_max:
            raise ValueError(f'yaw_deg must be a number between {yaw_min:g} and {yaw_max:g}')
        if type(pitch) not in (int, float) or not pitch_min <= pitch <= pitch_max:
            raise ValueError(f'pitch_deg must be a number between {pitch_min:g} and {pitch_max:g}')
        azimuth, elevation = math.radians(yaw), math.radians(pitch)
        horizontal = math.cos(elevation)
        target = [horizontal * math.cos(azimuth), horizontal * math.sin(azimuth), math.sin(elevation)]
        if self.trial:
            joints = self.trial.target(args)
            self.trial.authorize(args.get('operator_code'))
        else:
            if 'operator_code' in args:
                raise ValueError('directional_commissioning_inactive')
            if self.bounded_ik and callable(getattr(self.backend, 'plan', None)):
                return {'frame': 'torso_link', 'target_direction': target,
                        **self.backend.plan(target, hold)}
            joints = self.model.solve(target)
        return {'frame': 'torso_link', 'target_direction': target, 'target_q_rad': joints,
                'planned_direction': self.model.direction(joints)}

    def dispatch(self, action, args):
        if action == 'stop':
            if 'action_id' in args or args.get('_interrupt_active') is True:
                return self._stop_task(args)
            return self._stop_active()
        with self._lock:
            if action == 'start':
                if self._closed:
                    return {'error': 'card is shut down'}
                if self._project_stop is not None and not self._project_stop['done'].is_set():
                    return {'state': 'stopping', 'error': 'handback pending'}
                self._project_stop = None
                self._enabled = True
                return {'state': 'ready'}
            if action == 'info':
                return self._project_state()
            if action != 'point':
                return {'error': 'unknown action: ' + str(action)}
            if not self._enabled or self._closed:
                return {'error': 'card is stopped'}
            if self._active:
                return {'error': 'pointing already active'}
            if self._base_reserved():
                return {'error': 'directional_handback_pending'}
            try:
                hold = args.get('hold_s', 1.0)
                if type(hold) not in (float, int) or not 0.1 <= hold <= self.MAX_HOLD_S:
                    raise ValueError('hold_s must be a number between 0.1 and 5')
                if self.base_available is not None and self.base_available() is not True:
                    raise ValueError('directional_base_owned_or_unconfirmed')
                plan = self._plan(args, hold)
                if 'start_q_rad' not in plan:
                    self.backend.check_ready(plan['target_q_rad'], hold)
                ident = uuid.uuid4().hex
                if self.trial:
                    self.trial.authorize(args.get('operator_code'), consume_for=ident)
            except (TypeError, ValueError, RuntimeError, OverflowError) as exc:
                # No actuator task or action ID exists until planning succeeds.
                rejected = {'error': str(exc), 'failure_phase': 'planning',
                            'pointing_completed': False}
                evidence = getattr(exc, 'search_diagnostics', None)
                if isinstance(evidence, dict):
                    rejected['planning_diagnostics'] = evidence
                return rejected
            result = {'action_id': ident, 'state': 'accepted', **plan, 'actual_direction': None,
                      'angular_error_deg': None, 'sample_phase': None, 'reason': None}
            mode_fields = {}
            if self.trial:
                mode_fields = {'execution_mode': 'commissioning_trial', 'external_accuracy': 'pending',
                               'trial_id': self.trial.record['trial_id']}
            elif self.bounded_ik:
                mode_fields = {'execution_mode': 'bounded_ik', 'external_accuracy': 'pending'}
            result.update(mode_fields)
            job = {'id': ident, 'stop': threading.Event(), 'done': threading.Event(), 'result': result}
            worker = threading.Thread(target=self._run, args=(job, hold), name='g1-point', daemon=True)
            job['worker'] = worker
            self._active = job
            self._history[ident] = result
            if len(self._history) > self.HISTORY_SIZE:
                self._history.popitem(last=False)
            try:
                worker.start()
            except RuntimeError as exc:
                self._active = None
                del self._history[ident]
                return {'error': str(exc)}
            return {'ret': 0, 'state': 'accepted', 'action_id': ident, **mode_fields}

    def _run(self, job, hold):
        result = job['result']
        measured_hold = False
        envelope_failure = None
        left_hold = None
        arrival_diagnostics = None
        diagnostics = {key: result[key] for key in ('planning_diagnostics',)
                       if key in result}
        lifecycle_evidence = {}
        failure_phase = None
        last_motion_phase = 'approach'

        def observe(phase, q5):
            nonlocal measured_hold, last_motion_phase
            with self._lock:
                result['state'] = phase
                if phase in ('holding', 'returning', 'releasing'):
                    last_motion_phase = phase
                elif phase in ('moving', 'taking_over', 'preparing'):
                    last_motion_phase = 'approach'
                if q5 is None:
                    return
                measured = self.model.evaluate(q5, result['target_direction'])
                error = measured['angular_error_deg']
                result.update(actual_direction=measured['direction'], angular_error_deg=error,
                              sample_phase=phase, sample_time_s=time.time())
                if phase == 'holding':
                    if error > self.model.angular_tolerance_deg:
                        raise RuntimeError('measured direction outside tolerance')
                    measured_hold = True

        try:
            observe('preparing', None)
            execution_args = {}
            if 'start_q_rad' in result:
                execution_args['planned_start_q5'] = result['start_q_rad']
            if self.bounded_ik:
                # New backends consume the original requested direction. Older
                # fake/legacy backends retain their existing call contract.
                try:
                    parameters = inspect.signature(self.backend.execute).parameters.values()
                    accepts_direction = any(
                        p.kind == inspect.Parameter.VAR_KEYWORD or
                        (p.name == 'target_direction' and p.kind in
                         (inspect.Parameter.POSITIONAL_OR_KEYWORD, inspect.Parameter.KEYWORD_ONLY))
                        for p in parameters)
                except (TypeError, ValueError):
                    parameters = ()
                    accepts_direction = False
                if accepts_direction:
                    execution_args['target_direction'] = list(result['target_direction'])
                if 'waypoints_q_rad' in result and any(
                        p.kind == inspect.Parameter.VAR_KEYWORD or
                        (p.name == 'planned_waypoints_q5' and p.kind in
                         (inspect.Parameter.POSITIONAL_OR_KEYWORD, inspect.Parameter.KEYWORD_ONLY))
                        for p in parameters):
                    execution_args['planned_waypoints_q5'] = [
                        list(q) for q in result['waypoints_q_rad']]
            execution = self.backend.execute(result['target_q_rad'], hold, job['stop'], observe, **execution_args)
            if isinstance(execution, dict):
                left_hold = execution.get('left_hold')
                arrival_diagnostics = execution.get('arrival_diagnostics')
                for key in ('tracking_diagnostics', 'planning_diagnostics', 'command_diagnostics',
                            'correction_diagnostics', 'motion_outcome'):
                    if execution.get(key) is not None:
                        diagnostics[key] = execution[key]
                if not job['stop'].is_set() and isinstance(arrival_diagnostics, dict) and not (
                        arrival_diagnostics.get('hold_completed') is True and
                        type(arrival_diagnostics.get('hold_elapsed_s')) in (int, float) and
                        arrival_diagnostics['hold_elapsed_s'] >= hold):
                    raise RuntimeError('directional_hold_not_completed')
            if not measured_hold and not job['stop'].is_set():
                raise RuntimeError('no verified pointing feedback')
            error = None
        except Exception as exc:
            error = str(exc) or type(exc).__name__
            failure_phase = getattr(exc, 'failure_phase', None)
            envelope_failure = getattr(exc, 'envelope_failure', None)
            left_hold = getattr(exc, 'left_hold', left_hold)
            arrival_diagnostics = getattr(exc, 'arrival_diagnostics', arrival_diagnostics)
            for key in ('tracking_diagnostics', 'planning_diagnostics', 'command_diagnostics',
                        'correction_diagnostics', 'motion_outcome'):
                evidence = getattr(exc, key, None)
                if evidence is not None:
                    diagnostics[key] = evidence
            for key in ('startup_failure', 'release_failure', 'stationary_failure'):
                evidence = getattr(exc, key, None)
                if isinstance(evidence, dict):
                    lifecycle_evidence[key] = evidence

        with self._lock:
            if job['stop'].is_set() and error in (None, 'cancelled'):
                result.update(state='cancelled', reason=job['stop_reason'])
            elif error is not None:
                result.update(state='error', error=error, reason=error)
                if not isinstance(failure_phase, str) or not failure_phase:
                    startup = lifecycle_evidence.get('startup_failure') or {}
                    if startup.get('phase'):
                        failure_phase = startup['phase']  # Legacy backend detail.
                    elif error.startswith('directional_release_unconfirmed'):
                        failure_phase = 'releasing'
                    elif error.startswith('directional_return_not_reached'):
                        failure_phase = 'returning'
                    elif error.startswith('directional_hold_not_completed'):
                        failure_phase = 'holding'
                    else:
                        failure_phase = last_motion_phase
                result['failure_phase'] = failure_phase
            else:
                result['state'] = 'completed'
            outcome = diagnostics.get('motion_outcome')
            completed = outcome.get('pointing_completed') if isinstance(outcome, dict) else None
            if type(completed) is not bool:
                completed = bool(isinstance(arrival_diagnostics, dict)
                                 and arrival_diagnostics.get('hold_completed') is True)
            result['pointing_completed'] = completed
            summary = {k: result[k] for k in ('state', 'frame', 'actual_direction',
                                               'angular_error_deg', 'sample_phase', 'reason',
                                               'pointing_completed')}
            if result['state'] == 'error':
                summary['failure_phase'] = failure_phase
            if result['state'] == 'error' and envelope_failure is not None:
                result['envelope_failure'] = summary['envelope_failure'] = envelope_failure
            if left_hold is not None:
                result['left_hold'] = summary['left_hold'] = left_hold
            if isinstance(arrival_diagnostics, dict):
                result['arrival_diagnostics'] = summary['arrival_diagnostics'] = arrival_diagnostics
            result.update(lifecycle_evidence)
            summary.update(lifecycle_evidence)
            result.update(diagnostics)
            summary.update(diagnostics)
            if self.trial:
                for key in ('execution_mode', 'external_accuracy', 'trial_id'):
                    summary[key] = result[key]
            elif self.bounded_ik:
                summary.update(execution_mode='bounded_ik', external_accuracy='pending')
                if result['actual_direction'] is not None:
                    x, y, z = result['actual_direction']
                    summary.update(actual_yaw_deg=math.degrees(math.atan2(y, x)),
                                   actual_pitch_deg=math.degrees(math.atan2(z, math.hypot(x, y))))
        if self.trial:
            try:
                self.trial.record_terminal(job['id'], summary)
            except Exception as exc:
                logging.getLogger(__name__).error('Trial terminal persistence failed for %s (%s)',
                                                  job['id'], type(exc).__name__)
        elif self.bounded_ik and self.receipt_directory:
            try:
                save_terminal(self.receipt_directory, job['id'], summary)
            except (OSError, ValueError, TypeError) as exc:
                logging.getLogger(__name__).error('Point terminal persistence failed for %s (%s)',
                                                  job['id'], type(exc).__name__)
        with self._lock:
            if lifecycle_evidence.get('release_failure') and not (
                    isinstance(outcome, dict) and outcome.get('handback_completed') is True):
                self._handback_pending = True
            self._active = None
            job['done'].set()
        if self.notify:
            output = self._acp_summary(summary) if self.bounded_ik else summary
            self.notify(job['id'], result['state'], output, tool=self.PREFIX)

    @staticmethod
    def _acp_summary(summary):
        """Keep the canvas terminal small; the saved receipt contains full evidence."""
        compact = dict(summary)
        # Full telemetry stays in the persisted driver receipt; it must not
        # hide the failure code behind the canvas's 600-byte truncation.
        for key in ('tracking_diagnostics', 'planning_diagnostics', 'correction_diagnostics', 'command_diagnostics'):
            compact.pop(key, None)
        outcome = compact.pop('motion_outcome', None)
        arrival = compact.pop('arrival_diagnostics', None)
        completed = compact.get('pointing_completed')
        if type(completed) is not bool and isinstance(outcome, dict):
            completed = outcome.get('pointing_completed')
        if type(completed) is not bool:
            completed = bool(isinstance(arrival, dict) and arrival.get('hold_completed') is True)
        compact['pointing_completed'] = completed
        if isinstance(arrival, dict):
            fields = {'limit_deg': 'tolerance_deg', 'required_s': 'required_hold_s',
                      'held_s': 'hold_elapsed_s', 'best_s': 'longest_hold_s',
                      'completed': 'hold_completed', 'joint_error_rad': 'max_abs_joint_error_rad'}
            compact['arrival'] = {small: round(arrival[key], 4) if type(arrival.get(key)) in (float,int)
                                  else arrival[key] for small,key in fields.items() if key in arrival}
            if type(arrival.get('feedback_age_ns')) is int:
                compact['arrival']['feedback_age_ms'] = round(arrival['feedback_age_ns']/1e6, 2)
        startup = compact.pop('startup_failure', None)
        compact.pop('stationary_failure', None)  # Preserve the full decision in the saved receipt.
        release = compact.pop('release_failure', None)
        if startup and startup.get('phase') and not compact.get('failure_phase'):
            compact['failure_phase'] = startup['phase']
        if release:
            compact['release_phase'] = release.get('timed_out_state') or release.get('state')
        left = compact.pop('left_hold', None)
        if left is not None:
            compact['left_max_error_rad'] = round(left['max_error_rad'], 6)
        failure = compact.get('envelope_failure')
        if failure is not None:
            compact['envelope_failure'] = {
                key: round(value, 6) if type(value) is float else value
                for key, value in failure.items()
                if key in ('predicate', 'motor_id', 'failing_value_rad', 'lower_rad', 'upper_rad',
                           'clearance_m', 'min_clearance_m', 'right_link_index', 'obstacle_kind')}
        if compact.get('actual_direction') is not None:
            compact['actual_direction'] = [round(value, 6) for value in compact['actual_direction']]
        for key in ('angular_error_deg', 'actual_yaw_deg', 'actual_pitch_deg'):
            if type(compact.get(key)) in (float, int):
                compact[key] = round(compact[key], 4)
        if compact.get('reason'):
            compact['reason'] = compact['reason'][:120]
        # Direction vector/angles are redundant in the small canvas terminal.
        # Keep failure identity and phase visible; full values remain in receipt.
        for key in ('actual_direction', 'actual_yaw_deg', 'actual_pitch_deg'):
            if len(json.dumps(compact, ensure_ascii=True)) > 600:
                compact.pop(key, None)
        # Full evidence lives in the receipt. Keep the direction threshold and
        # hold completion visible even when another failure adds bulky details.
        for key in ('feedback_age_ms', 'joint_error_rad', 'best_s'):
            if len(json.dumps(compact, ensure_ascii=True)) > 600:
                compact.get('arrival', {}).pop(key, None)
        if len(json.dumps(compact, ensure_ascii=True)) > 600:
            compact.pop('frame', None)
        if len(json.dumps(compact, ensure_ascii=True)) > 600:
            compact.pop('left_max_error_rad', None)
        if len(json.dumps(compact, ensure_ascii=True)) > 600:
            for key in ('failing_value_rad', 'lower_rad', 'upper_rad'):
                compact.get('envelope_failure', {}).pop(key, None)
        if len(json.dumps(compact, ensure_ascii=True)) > 600 and compact.get('failure_phase'):
            compact.pop('sample_phase', None)
        if compact.get('reason') and len(json.dumps(compact, ensure_ascii=True)) > 600:
            # Escaped JSON length is not Unicode character count. Find the
            # longest fitting prefix so a Chinese exception cannot erase the
            # leading machine-readable failure code.
            reason = compact['reason']
            low, high = 0, len(reason)
            while low < high:
                middle = (low+high+1)//2
                compact['reason'] = reason[:middle]
                if len(json.dumps(compact, ensure_ascii=True)) <= 600:
                    low = middle
                else:
                    high = middle-1
            compact['reason'] = reason[:low]
        return compact
