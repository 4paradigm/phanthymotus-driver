"""ActuCore motus.control/1 twist sink for the wheeled base (DDS domain 42).

The ROS2 callback only retains the latest frame. A dedicated worker owns all
control transitions and rechecks freshness after potentially slow preparation.
"""
import copy
import json
import hashlib
import math
import threading
import time
import xml.etree.ElementTree as ET

from common.control import ControlSink
from base_limits import LINEAR_LIMIT, ANGULAR_LIMIT, SPEED_FRACTIONS

DEFAULT_SPEED_PRESET = 'low'
CONFIG_KEYS = ('speed_preset', 'dry_run')


def _validated_speed_preset(value):
    if not isinstance(value, str) or value not in SPEED_FRACTIONS:
        choices = ', '.join(SPEED_FRACTIONS)
        raise ValueError(f'base_servo.speed_preset must be one of: {choices}')
    fraction = SPEED_FRACTIONS[value]
    return value, round(LINEAR_LIMIT * fraction, 6), round(ANGULAR_LIMIT * fraction, 6)


def _validated_dry_run(value):
    if not isinstance(value, bool):
        raise ValueError('base_servo.dry_run must be a boolean')
    return value


def footprint_from_model(urdf):
    """Nominal chassis envelope from the live vendor model, never display URDF.

    Support the commissioned model's upright cylinder only. Other geometry
    needs explicit support; never guess mesh dimensions or use wheel centres.
    """
    if (not isinstance(urdf, str) or len(urdf) > 5_000_000
            or '<!DOCTYPE' in urdf.upper() or '<!ENTITY' in urdf.upper()):
        raise ValueError('missing or unsafe runtime chassis model')
    roots = ET.fromstring(urdf).findall("link[@name='base_link']")
    if len(roots) != 1 or len(roots[0].findall('collision')) != 1:
        raise ValueError('one base_link collision required')
    collision = roots[0].find('collision')
    origin = collision.find('origin')
    xyz = [float(x) for x in (origin.get('xyz', '0 0 0') if origin is not None else '0 0 0').split()]
    rpy = [float(x) for x in (origin.get('rpy', '0 0 0') if origin is not None else '0 0 0').split()]
    cylinder = collision.find('geometry/cylinder')
    if (len(xyz) != 3 or len(rpy) != 3 or cylinder is None
            or any(not math.isfinite(x) for x in xyz + rpy)
            or abs(rpy[0]) > 1e-6 or abs(rpy[1]) > 1e-6):
        raise ValueError('upright chassis collision cylinder required')
    radius, length = float(cylinder.get('radius', 'nan')), float(cylinder.get('length', 'nan'))
    if (not math.isfinite(radius) or not math.isfinite(length)
            or not .1 <= radius <= 2 or not 0 < length <= 3
            or abs(xyz[0]) >= radius or abs(xyz[1]) >= radius):
        raise ValueError('invalid chassis collision dimensions')
    return {'shape': 'box', 'half_width': radius + abs(xyz[1]),
            'front': radius + xyz[0], 'rear': radius - xyz[0], 'height': None,
            'source': 'vendor-spec', 'arms': 'at-rest', 'scope': 'chassis',
            'runtime_urdf_sha256': hashlib.sha256(urdf.encode('utf-8')).hexdigest(),
            'provenance': '/humanoid_description base_link collision cylinder; '
                          'nominal chassis model, not measured full-body clearance; no planner padding'}


def footprint_from_polygon(points, padding=0.):
    """Bound the live factory costmap polygon, explicitly as an estimate."""
    if isinstance(points, str):
        if len(points) > 8192:
            raise ValueError('oversized footprint')
        points = json.loads(points)
    if (not isinstance(points, list) or not 3 <= len(points) <= 64
            or isinstance(padding, bool) or not isinstance(padding, (int, float))
            or not math.isfinite(padding) or not 0 <= padding <= .5):
        raise ValueError('invalid footprint')
    if any(not isinstance(p, (list, tuple)) or len(p) != 2
           or any(isinstance(x, bool) or not isinstance(x, (int, float))
                  or not math.isfinite(x) or abs(x) > 3 for x in p) for p in points):
        raise ValueError('invalid footprint vertices')
    xs, ys = zip(*points)
    if not min(xs) < 0 < max(xs) or not min(ys) < 0 < max(ys):
        raise ValueError('footprint must contain the base origin')
    return {'shape': 'box', 'half_width': max(abs(min(ys)), abs(max(ys))) + padding,
            'front': max(xs) + padding, 'rear': -min(xs) + padding, 'height': None,
            'source': 'estimate', 'arms': 'at-rest',
            'provenance': '/lqr_path_track/local_costmap/footprint + footprint_padding; '
                          'factory planner envelope, not measured full-body clearance'}


def build_descriptor(footprint=None, *, linear_limit=LINEAR_LIMIT, angular_limit=ANGULAR_LIMIT, dry_run=False):
    descriptor = {'control_interface': 'motus.control/1', 'mode': 'twist', 'dof': 6,
            'joint_names': ['vx', 'vy', 'vz', 'wx', 'wy', 'wz'],
            'units': {'linear': 'm/s', 'angular': 'rad/s', 'time': 's'},
            'frame': 'base_link',
            'limits': {'lower': [-linear_limit, -linear_limit, 0., 0., 0., -angular_limit],
                       'upper': [linear_limit, linear_limit, 0., 0., 0., angular_limit],
                       'max_delta_per_step': [.05, .05, 1e-6, 1e-6, 1e-6, .1],
                       'zero_immediate': True},
            'groups': [{'name': 'base', 'offset': 0, 'count': 6, 'unit': 'm/s', 'resource': 'base'}],
            'rate': {'expected_hz': 10., 'max_hz': 20., 'watchdog_ms': 300, 'max_obs_age_ms': 500},
            'force_torque': None}
    if dry_run:
        descriptor['dry_run'] = True
    if footprint:
        descriptor['footprint'] = footprint
    return descriptor


class BaseServo:
    PREFIX = 'base_servo'

    def __init__(self, bundle, node, config=None):
        cfg = dict(config or {})
        self.bundle, self.node = bundle, node
        self._lock = bundle.tracker.lock
        self._speed_preset, self._linear_limit, self._angular_limit = _validated_speed_preset(
            cfg.get('speed_preset', DEFAULT_SPEED_PRESET))
        self._dry_run = _validated_dry_run(cfg.get('dry_run', False))
        self._subscription = None
        self._subscription_generation = 0
        self._thread = None
        self._closed = threading.Event()
        self._latest = None
        self._paused = True
        self._topic = ''
        self._sink = None
        self._lease = None
        self._error = None
        self._last = None
        self._applied = 0
        self._dry_run_applied = 0
        self._last_dry_run = None
        self._epoch = None
        self._session = 0

    def tool(self):
        preset_desc = '、'.join(
            f'{name}={LINEAR_LIMIT * frac:g} m/s / {ANGULAR_LIMIT * frac:g} rad/s'
            for name, frac in SPEED_FRACTIONS.items()
        )
        tool = {'name': self.PREFIX, 'type': 'actuator', 'multiInstance': False,
                'description': (f'≤{LINEAR_LIMIT:g} m/s、{ANGULAR_LIMIT:g} rad/s；断流300ms发零速。'
                                'ActuCore navi速度流经上位机MPC执行，保持BaseArm；支持速度档位与dry_run空跑，与其他底盘动作互斥。'),
                'topic_in': [{'format': 'control/velocity', 'desc': '6维机身速度[vx,vy,vz,wx,wy,wz]；m/s、rad/s'}],
                'inputSchema': {'type': 'object', 'required': ['action'],
                    'properties': {'action': {'type': 'string', 'enum': ['start', 'stop', 'pause', 'resume', 'config', 'enable_remote', 'info']},
                                   'input_topic': {'type': 'string'}},
                    'x-resource': 'base', 'x-is-dangerous': True,
                    'x-action-params': {'pause': {'params': [], 'description': '暂停速度流并发零速'},
                                        'resume': {'params': [], 'description': '恢复接收新的速度指令'},
                                        'config': {'params': list(CONFIG_KEYS),
                                                   'description': '更新速度档位与空跑模式；切换前先停车'},
                                        'enable_remote': {'params': [],
                                                          'description': '显式使能下位机并建立底盘速度桥，将控制权交回 H12 遥控器；不发非零速度'}},
                    'x-hooks': {'on_interrupt_motion': {'action': 'pause'},
                                'on_interrupt_all': {'action': 'pause'}}},
                'configSchema': {'type': 'object', 'properties': {
                    'speed_preset': {'type': 'string', 'default': self._speed_preset,
                                     'enum': list(SPEED_FRACTIONS),
                                     'description': f'底盘速度档位：{preset_desc}；切档先停车，随后重启 navi 读取新上限。'},
                    'dry_run': {'type': 'boolean', 'default': self._dry_run,
                                'description': '空跑：照常校验、限幅与计数，但不向底盘下发 /cmd_vel 或接管运动。'}}}}
        action_settings = copy.deepcopy(tool['configSchema']['properties'])
        for field in action_settings.values():
            field.pop('default', None)
        tool['inputSchema']['properties'].update(action_settings)
        return tool

    def _new_sink(self):
        return ControlSink(self._descriptor(), self._apply, on_watchdog=self._hold, on_abort=self._hold)

    def _descriptor(self):
        return build_descriptor(
            self.bundle.peripherals.footprint(),
            linear_limit=self._linear_limit,
            angular_limit=self._angular_limit,
            dry_run=self._dry_run,
        )

    def _apply_config_locked(self, args):
        """Validate and apply config under self._lock; returns aid needing zero outside lock."""
        if not isinstance(args, dict):
            return None
        new_preset = self._speed_preset
        new_linear = self._linear_limit
        new_angular = self._angular_limit
        new_dry_run = self._dry_run
        changed = False
        if 'speed_preset' in args and args['speed_preset'] is not None:
            new_preset, new_linear, new_angular = _validated_speed_preset(args['speed_preset'])
            changed = changed or new_preset != self._speed_preset
        if 'dry_run' in args and args['dry_run'] is not None:
            new_dry_run = _validated_dry_run(args['dry_run'])
            changed = changed or new_dry_run != self._dry_run
        stop_aid = None
        if changed:
            if self._lease is not None:
                aid = self._lease[0]
                if self.bundle.tracker.current('base', aid):
                    stop_aid = aid
                self._lease = None
            self._speed_preset, self._linear_limit, self._angular_limit = new_preset, new_linear, new_angular
            self._dry_run = new_dry_run
            if self._sink is not None:
                self._sink.reconfigure(self._descriptor())
        return stop_aid

    def _finish_stopped_lease(self, aid):
        if aid is None:
            return
        self.bundle.twist('/cmd_vel')
        with self._lock:
            if self.bundle.tracker.current('base', aid):
                self.bundle.tracker.finish('base', aid, self.PREFIX, 'cancelled', {'reason': 'servo_hold'})

    def info(self):
        with self._lock:
            startup = self.bundle.spatial.startup_status()
            state = ('idle' if self._subscription is None else 'paused' if self._paused
                     else 'loading' if (not self._dry_run and startup['state'] == 'loading') else 'running')
            return {'state': state,
                    'input': self._topic,
                    'speed_preset': self._speed_preset,
                    'dry_run': self._dry_run,
                    'control_interface': self._descriptor(),
                    'applied': self._applied,
                    'dry_run_applied': self._dry_run_applied,
                    'last_dry_run': list(self._last_dry_run) if self._last_dry_run is not None else None,
                    'last': self._last, 'error': self._error,
                    'startup': startup, 'control_ownership': self.bundle.control_ownership()}

    def _lifecycle_reply(self):
        status = self.info()
        # A previous stream fault is diagnostic, not a failure of the current
        # successful lifecycle action. info() retains the original error.
        previous_error = status.pop('error', None)
        if previous_error:
            status['last_stream_error'] = previous_error
        return status

    def _start_reply(self):
        status = self._lifecycle_reply()
        return {**status, 'state': 'ready', 'stream_state': status['state']}

    def dispatch(self, action, args):
        try:
            if action == 'info':
                return self.info()
            if action == 'enable_remote':
                return self.bundle.enable_remote()
            if action == 'config':
                with self._lock:
                    stop_aid = self._apply_config_locked(args)
                self._finish_stopped_lease(stop_aid)
                return self.info()
            if action == 'start':
                topic = args.get('input_topic') or (args.get('input_topics') or [''])[0]
                if not isinstance(topic, str) or not topic.strip():
                    raise ValueError('Connect a control/velocity source: input_topic is required')
                stop_aid = None
                with self._lock:
                    if self._closed.is_set():
                        raise RuntimeError('driver is shutting down')
                    if self._subscription is not None:
                        if topic != self._topic:
                            raise RuntimeError('stop before changing input_topic')
                        stop_aid = self._apply_config_locked(args)
                    else:
                        stop_aid = self._apply_config_locked(args)
                if stop_aid is not None:
                    self._finish_stopped_lease(stop_aid)
                with self._lock:
                    if self._closed.is_set():
                        raise RuntimeError('driver is shutting down')
                    if self._subscription is not None:
                        if topic != self._topic:
                            raise RuntimeError('stop before changing input_topic')
                        return self._start_reply()
                    dry_run = self._dry_run
                    joining_start = self.bundle.spatial.chassis_start_in_progress()
                    boot_pending = self.bundle.spatial.boot_remote_pending()
                    if not dry_run and self.bundle._transition is not None and not (joining_start or boot_pending):
                        raise RuntimeError('base is busy; stop the current action first')
                    defer_control = (False if dry_run else
                                     ('base' in self.bundle.tracker._active
                                      or self.bundle.spatial.mapping_active()
                                      or boot_pending
                                      or (self.bundle.spatial.unresolved() and not joining_start
                                          and not self.bundle.spatial.preparation_recoverable())))
                    if not dry_run:
                        self.bundle.state.require_motion_enabled()
                    self._sink = self._new_sink()
                    from std_msgs.msg import String
                    self._subscription_generation += 1
                    generation = self._subscription_generation
                    self._subscription = self.node.create_subscription(
                        String, topic, lambda msg: self._receive(msg, generation), 1)
                    self._topic, self._paused = topic, defer_control
                    self._epoch = self.bundle._stop_epoch
                    if self._thread is None:
                        self._thread = threading.Thread(target=self._run, daemon=True, name='base-servo')
                        self._thread.start()
                if dry_run:
                    return self._start_reply()
                if defer_control:
                    return {**self._start_reply(), 'message': 'Input connected and paused; resume after the current base operation finishes.'}
                preparation = self.bundle.spatial.start_chassis()
                if preparation.get('state') == 'error':
                    with self._lock:
                        self.mark_paused()
                        self._error = preparation.get('error')
                    return preparation
                return self._start_reply()
            if action in ('pause', 'stop'):
                self.preempt()
                if action == 'stop':
                    with self._lock:
                        if self._subscription is not None:
                            self.node.destroy_subscription(self._subscription)
                            self._subscription = None
                        self._topic = ''
                    # Runtime diagnostics may retain a previous stream error.
                    # Returning info() here makes MCP mark this successful stop
                    # as isError; keep those diagnostics on the info action.
                    return {'state': 'idle'}
                return self._lifecycle_reply()
            if action == 'resume':
                with self._lock:
                    if self._subscription is None:
                        raise RuntimeError('start with input_topic first')
                    joining_start = self.bundle.spatial.chassis_start_in_progress()
                    if ((self.bundle._transition is not None and not joining_start)
                            or 'base' in self.bundle.tracker._active
                            or self.bundle.spatial.mapping_active()
                            or (self.bundle.spatial.unresolved() and not joining_start
                                and not self.bundle.spatial.preparation_recoverable())):
                        raise RuntimeError('base is busy; stop the current action first')
                    self._sink = self._new_sink()
                    self._lease = None
                    self._latest = None
                    self._paused, self._error = False, None
                    self._epoch = self.bundle._stop_epoch
                preparation = self.bundle.spatial.start_chassis()
                if preparation.get('state') == 'error':
                    with self._lock:
                        self.mark_paused()
                        self._error = preparation.get('error')
                    return preparation
                return self.info()
            raise ValueError('unknown action')
        except Exception as exc:
            return {'state': 'error', 'error': str(exc).encode('unicode_escape').decode('ascii')[:400]}

    def _receive(self, message, generation=None):
        try:
            if len(message.data) > 16384:
                return
            command = json.loads(message.data)
            if not isinstance(command, dict):
                return
        except (ValueError, TypeError):
            return
        with self._lock:
            if (not self._paused and self._subscription is not None
                    and (generation is None or generation == self._subscription_generation)):
                self._latest = command

    def _run(self):
        while not self._closed.wait(.05):
            with self._lock:
                if self._paused or self._subscription is None:
                    continue
                if self._epoch != self.bundle._stop_epoch:
                    self.preempt()
                    continue
                startup = self.bundle.spatial.startup_status()
                dry_run = self._dry_run
                if (not dry_run and self._lease is None and startup['state'] != 'running'
                        and not self.bundle.spatial.preserve_upper_route()):
                    if startup['state'] == 'error':
                        self._error = startup.get('error')
                        self._paused = True
                    continue
                command, self._latest = self._latest, None
                sink = self._sink
                session = self._session
                need_prewarm = (
                    not dry_run and command is None and self._lease is None
                    and (startup['state'] == 'running' or self.bundle.spatial.preserve_upper_route())
                    and time.monotonic() >= getattr(self.bundle, '_prewarm_retry_at', 0.0)
                    and (self.bundle._upper_route_key != (self.bundle._stop_epoch, self.bundle.ros1.connection)
                         or self.bundle.upper_bridge.info().get('state') != 'ready')
                )
            try:
                if need_prewarm:
                    self.bundle.prewarm_upper_route(request_epoch=self._epoch)
                    continue
                if command is not None:
                    # submit may need ROS1 enable/mode services, so no callback
                    # or driver lock is held across this operation.
                    self._command = command
                    self._command_session = session
                    outcome = sink.submit(command)
                    with self._lock:
                        self._last = {'verdict': outcome.verdict.value, 'reason': outcome.reason}
                with self._lock:
                    if self._sink is sink and not self._paused:
                        sink.tick()
                        if self._lease is not None:
                            self.bundle.require_base_control(self.PREFIX)
                            if self.bundle.ros1.connection != (True, self._lease[2]):
                                raise ConnectionError('connection changed during base servo')
            except Exception as exc:
                with self._lock:
                    if self._session == session:
                        self._error = str(exc).encode('unicode_escape').decode('ascii')[:400]
                        self.mark_paused()
                # Includes uncertain initial sends; never discard the tracked
                # action before the bundle's normal cancellation/pause path.
                aid = getattr(exc, 'action_id', None) or (self._lease[0] if self._lease else None)
                if aid is not None:
                    self.bundle.pause('base_servo_failure', status='error', expected=('base', aid))
                with self._lock:
                    self._lease = None

    def _current(self):
        if (self._paused or self._closed.is_set() or self._epoch != self.bundle._stop_epoch
                or self._command_session != self._session):
            raise InterruptedError('base servo superseded by stop')

    def _fresh(self):
        self._current()
        command = self._command
        now = time.time()*1000
        if (now-command['stamp_ms'] > min(command['ttl_ms'], 300)
                or now-command.get('obs_stamp_ms', command['stamp_ms']) > 500):
            return False
        return True

    def _apply(self, values, _gripper=None):
        if self._dry_run:
            with self._lock:
                if not self._fresh():
                    self._hold()
                    return
                scale = min(1., self._linear_limit / max(math.hypot(values[0], values[1]), 1e-12))
                self._last_dry_run = [values[0] * scale, values[1] * scale, values[5]]
                self._dry_run_applied += 1
                self._applied += 1
            return
        # Zero/lease acquisition uses the same guarded path as base_drive.
        if self._lease is None:
            lease = self.bundle.start_motion('base', self.PREFIX, (3,),
                lambda: self.bundle.twist('/cmd_vel'), self._current,
                request_epoch=self._epoch, notify=False)
            with self._lock:
                self._lease = lease
        with self._lock:
            if not self._fresh():
                self._hold()
                return
            aid, _, generation, *_ = self._lease
            if not self.bundle.tracker.current('base', aid):
                raise InterruptedError('base servo ownership was cancelled')
            self.bundle.require_base_control(self.PREFIX)
            if self.bundle.ros1.connection != (True, generation):
                raise ConnectionError('connection changed during base servo')
            scale = min(1., self._linear_limit / max(math.hypot(values[0], values[1]), 1e-12))
            self.bundle.twist('/cmd_vel', x=values[0]*scale, y=values[1]*scale, yaw=values[5])
            self._applied += 1

    def _hold(self):
        # Watchdog hold is resumable on a new fresh frame. Explicit pause is
        # latched separately. Do not publish zeros over another base owner's task.
        if self._lease is not None:
            aid = self._lease[0]
            if self.bundle.tracker.current('base', aid):
                self.bundle.twist('/cmd_vel')
                self.bundle.tracker.finish('base', aid, self.PREFIX, 'cancelled', {'reason': 'servo_hold'})
            self._lease = None

    def mark_paused(self):
        # Called by bundle.pause while holding tracker.lock; no IO here.
        self._paused = True
        self._latest = None
        self._session += 1

    def preempt(self):
        with self._lock:
            self.mark_paused()
            aid = self._lease[0] if self._lease else None
            token = self.bundle._transition
            pending = token if token is not None and token.get('tool') == self.PREFIX else None
            try:
                self._hold()
                failed = False
            except Exception:
                self.bundle.state.motion_send_uncertain = True
                self.bundle.state.motion_blocked = True
                failed = True
        if pending is not None:
            # A zero/target lease does not exist yet while enable is pending.
            # Cancel the transition through the bundle's remote-resume ordering,
            # rather than reporting paused before an older enable is resolved.
            result = self.bundle.pause('base_servo_preparation_stopped', expected_transition=pending)
            if result.get('error'):
                raise RuntimeError(result['error'])
        if failed:
            self.bundle.pause('base_servo_stop_send_failed', status='error', expected=('base', aid))
            raise RuntimeError('base servo zero velocity send failed; inspect stop confirmation')

    def close(self):
        self._closed.set()
        self.preempt()
        if self._subscription is not None:
            self.node.destroy_subscription(self._subscription)
            self._subscription = None
        if self._thread is not None:
            self._thread.join(timeout=1)
