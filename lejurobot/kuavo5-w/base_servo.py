"""ActuCore motus.control/1 twist sink for the wheeled base (DDS domain 42).

The ROS2 callback coalesces commands, giving stops priority. A worker may take an
already verified route but never enables, prepares or switches controllers.
"""
import copy
import json
import hashlib
import math
import threading
import time
import xml.etree.ElementTree as ET

from common.control import ControlSink, Verdict
from base_limits import LINEAR_LIMIT, ANGULAR_LIMIT, SPEED_FRACTIONS

DEFAULT_SPEED_PRESET = 'low'
# Orbbec Gemini 335L software D2C registration introduces ~500 ms capture-to-publish
# latency before VOP/navi; keep max_obs_age_ms above the measured ~700-800 ms pipeline.
MAX_OBS_AGE_MS = 1000
WATCHDOG_MS = 300
INPUT_DEPTH = 8  # 20 Hz for the full 300 ms command lifetime plus two frames
RECONNECT = 'reconnect base_servo and restart Navi with its current control_interface'


def _future_error(command, now_ms):
    for key in ('stamp_ms', 'obs_stamp_ms'):
        value = command.get(key)
        if type(value) in (int, float) and value > now_ms:
            return (f'{key} is in the future by {value - now_ms} ms; '
                    'check publisher and driver clock sync')
    return None


def _control_topic(args):
    """Core also supplies the first element as input_topic for multi-wire cards."""
    topic = args.get('input_topic')
    if 'input_topics' in args:
        topics = args['input_topics']
        if (not isinstance(topics, list) or len(topics) != 1
                or ('input_topic' in args and topic != topics[0])):
            raise ValueError('Connect exactly one control/velocity source')
        topic = topics[0]
    if not isinstance(topic, str) or not topic.strip() or topic != topic.strip():
        raise ValueError('Connect a control/velocity source: input_topic is required')
    # Agent Core supplies topic names. A direct caller may also supply
    # input_format. Neither replaces validation of each incoming frame.
    if (topic.rsplit('/', 1)[-1].casefold() == 'head_cmd'
            or args.get('input_format', 'control/velocity') != 'control/velocity'):
        raise ValueError('Connect the base control/velocity output, not a head command')
    return topic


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
            'half_length': radius,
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
            'half_length': (max(xs) - min(xs)) / 2 + padding,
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
            'groups': [{'name': 'base', 'offset': 0, 'count': 6, 'resource': 'base'}],
            'rate': {'expected_hz': 10., 'max_hz': 20., 'watchdog_ms': WATCHDOG_MS,
                     'max_command_ttl_ms': WATCHDOG_MS, 'max_obs_age_ms': MAX_OBS_AGE_MS},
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
        self._dry_run = _validated_dry_run(cfg.get('dry_run', True))
        # Only an explicit false in the startup configuration permits live output.
        # Canvas and Agent requests both arrive as ordinary MCP arguments.
        self._deployment_allows_live = not self._dry_run
        self._subscription = None
        self._subscription_generation = 0
        self._thread = None
        self._closed = threading.Event()
        self._latest = None
        self._pending_zeros = []
        self._paused = True
        self._topic = ''
        self._sink = None
        self._rearm = None
        self._lease = None
        self._error = None
        self._last = None
        self._counters = {verdict.value: 0 for verdict in Verdict}
        self._applied = 0
        self._dry_run_applied = 0
        self._last_dry_run = None
        self._epoch = None
        self._session = 0
        self._confirmed_source = None
        self._confirmed_with_target = False
        self._contract_generation = 0

    def tool(self):
        permission = '部署允许实控' if self._deployment_allows_live else '当前部署仅允许空跑'
        preset_desc = '、'.join(
            f'{name}={LINEAR_LIMIT * frac:g} m/s / {ANGULAR_LIMIT * frac:g} rad/s'
            for name, frac in SPEED_FRACTIONS.items()
        )
        tool = {'name': self.PREFIX, 'type': 'actuator', 'multiInstance': False,
                'description': (f'≤{LINEAR_LIMIT:g} m/s、{ANGULAR_LIMIT:g} rad/s；断流300ms发零速。'
                                f'ActuCore Navi 底盘速度流，{permission}，与其他底盘动作互斥。'
                                '实控要求 BaseArm 和上位机速度桥已就绪。通道失效须先由现场确认恢复，本卡不使能或解除急停。'),
                'topic_in': [{'format': 'control/velocity', 'desc': '6维机身速度[vx,vy,vz,wx,wy,wz]；m/s、rad/s'}],
                'inputSchema': {'type': 'object', 'required': ['action'],
                    'properties': {'action': {'type': 'string', 'enum': ['start', 'stop', 'pause', 'resume', 'config', 'info']},
                                   'input_topic': {'type': 'string'}},
                    'x-resource': 'base', 'x-is-dangerous': True,
                    'x-action-params': {'pause': {'params': [], 'description': '暂停速度流并发零速'},
                                        'resume': {'params': [], 'description': '恢复接收新的速度指令'},
                                        'config': {'params': ['speed_preset'],
                                                   'description': '更新速度档位，切换后暂停并等待恢复'}},
                    'x-hooks': {'on_interrupt_motion': {'action': 'pause'},
                                'on_interrupt_all': {'action': 'pause'}}},
                'configSchema': {'type': 'object', 'properties': {
                    'speed_preset': {'type': 'string', 'default': self._speed_preset,
                                     'enum': list(SPEED_FRACTIONS),
                                     'description': f'底盘速度档位：{preset_desc}；切档先停车，随后重启 navi 读取新上限。'},
                    'dry_run': {'type': 'boolean', 'default': self._dry_run,
                                'description': ('空跑时仅校验、限幅与计数。切换后伺服暂停，恢复须重新确认控制权并发送新帧。'
                                                if self._deployment_allows_live else
                                                '当前部署仅允许空跑。画布配置与启动参数均不能开启实控。')}}}}
        if not self._deployment_allows_live:
            tool['configSchema']['properties']['dry_run']['enum'] = [True]
        action_settings = copy.deepcopy(tool['configSchema']['properties'])
        for field in action_settings.values():
            field.pop('default', None)
        tool['inputSchema']['properties'].update(action_settings)
        return tool

    def _new_sink(self):
        def watchdog():
            self._watchdog(sink)

        sink = ControlSink(self._descriptor(), self._apply,
                           reject_raw_bounds=True,
                           hold_on_command_expiry=True, require_live_lease=True, require_observation=True,
                           future_tolerance_ms=0, min_stamp_ms=int(time.time() * 1000),
                           on_watchdog=watchdog, on_abort=watchdog)
        sink.rebase([0.] * 6)
        return sink

    def _watchdog(self, sink):
        """Hold and rebase after either a timeout or a rejected command."""
        with self._lock:
            if self._sink is not sink or self._paused:
                return
            self._hold()
            sink.rebase([0.] * 6)

    def _descriptor(self):
        return build_descriptor(
            self.bundle.peripherals.footprint(),
            linear_limit=self._linear_limit,
            angular_limit=self._angular_limit,
            dry_run=self._dry_run,
        )

    def _configure(self, args, topic=None, expected_subscription=None):
        """A live change must fence queued/in-flight frames and confirm the hold."""
        with self._lock:
            if self._closed.is_set():
                raise RuntimeError('driver is shutting down')
            subscription = self._subscription
            if expected_subscription is not None and subscription is not expected_subscription:
                raise RuntimeError('base servo changed while configuring; check info')
            if subscription is not None and topic is not None and topic != self._topic:
                raise RuntimeError('stop before changing input_topic')
            preset, linear, angular = _validated_speed_preset(
                self._speed_preset if args.get('speed_preset') is None else args['speed_preset'])
            dry_run = _validated_dry_run(
                self._dry_run if args.get('dry_run') is None else args['dry_run'])
            if not dry_run and not self._deployment_allows_live:
                raise ValueError('base servo live output blocked: plugins.base_servo.dry_run '
                                 'was not explicitly false at driver startup')
            if (preset, dry_run) == (self._speed_preset, self._dry_run):
                return
        if subscription is not None:
            # Failed zero sends may invoke the bundle's blocking safety stop.
            self.preempt(expected_subscription=subscription)
        with self._lock:
            if self._subscription is not subscription or not self._paused:
                raise RuntimeError('base servo changed while configuring; check info')
            self._speed_preset, self._linear_limit, self._angular_limit = preset, linear, angular
            self._dry_run = dry_run
            self._confirmed_source = None

    def info(self):
        with self._lock:
            startup = self.bundle.spatial.startup_status()
            state = ('idle' if self._subscription is None else 'paused' if self._paused
                     else 'loading' if (not self._dry_run and startup['state'] == 'loading') else 'running')
            return {'state': state,
                    'input': self._topic,
                    'speed_preset': self._speed_preset,
                    'dry_run': self._dry_run,
                    'deployment_allows_live': self._deployment_allows_live,
                    'confirmed_source': self._confirmed_source,
                    'control_interface': self._descriptor(),
                    'applied': self._applied,
                    'dry_run_applied': self._dry_run_applied,
                    'counters': dict(self._counters),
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

    def _start(self, args, topic):
        with self._lock:
            subscription = self._subscription
            if subscription is None:
                return self._open_locked(args, topic)
            if self._thread is None or not self._thread.is_alive():
                raise RuntimeError('base servo worker stopped; stop before restarting')
        # Do not hold tracker.lock while preempting an existing stream.
        self._configure(args, topic, expected_subscription=subscription)
        with self._lock:
            if self._subscription is not subscription:
                raise RuntimeError('base servo changed while starting; check info')
            return self._start_reply()

    def _open_locked(self, args, topic):
        # A rejected start is not a config action. Do not persist an attempted
        # dry_run=False, even when setup fails after validating the settings.
        previous = self._speed_preset, self._linear_limit, self._angular_limit, self._dry_run
        created = None
        try:
            self._configure(args, topic)
            b = self.bundle
            defer = False
            if not self._dry_run:
                joining = b.spatial.chassis_start_in_progress()
                boot_pending = b.spatial.boot_remote_pending()
                if b._transition is not None and not (joining or boot_pending):
                    raise RuntimeError('base is busy; stop the current action first')
                defer = ('base' in b.tracker._active or b.spatial.mapping_active() or boot_pending
                         or (b.spatial.unresolved() and not joining))
                b.state.require_motion_enabled()
                if b.state.motion_send_uncertain:
                    raise RuntimeError('base servo stop unconfirmed; inspect the controller')
                if not defer and not joining and b.spatial.startup_status()['state'] != 'loading':
                    self._require_ready()
            from std_msgs.msg import String
            sink = self._new_sink()
            if self._thread is None or not self._thread.is_alive():
                worker = threading.Thread(target=self._run, daemon=True, name='base-servo')
                worker.start()
                self._thread = worker
            self._subscription_generation += 1
            generation = self._subscription_generation
            created = self.node.create_subscription(
                String, topic, lambda msg: self._receive(msg, generation), INPUT_DEPTH)
            if created is None:
                raise RuntimeError('base servo subscription creation failed')
            self._subscription = created
            self._topic, self._paused, self._sink = topic, defer, sink
            self._confirmed_source = None
            self._rearm = None
            self._epoch = b._stop_epoch
            reply = self._start_reply()
            if defer:
                reply['message'] = 'Input connected and paused; resume after the current base operation finishes.'
            # Integer wire stamps cannot distinguish the two sides of a start
            # within one millisecond. Never accept a queued pre-start target.
            sink.rearm(min_stamp_ms=int(time.time() * 1000) + 1)
            return reply
        except Exception:
            self._speed_preset, self._linear_limit, self._angular_limit, self._dry_run = previous
            self.mark_paused()
            if created is not None and self._subscription is created:
                self.node.destroy_subscription(created)
                self._subscription = None
            self._topic = ''
            raise

    def dispatch(self, action, args):
        try:
            if action == 'info':
                return self.info()
            if action == 'config':
                self._configure(args)
                return self.info()
            if action == 'start':
                return self._start(args, _control_topic(args))
            if action in ('pause', 'stop'):
                self.preempt()
                if action == 'stop':
                    with self._lock:
                        if self._subscription is not None:
                            self.node.destroy_subscription(self._subscription)
                            self._subscription = None
                        self._confirmed_source = None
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
                    if self._thread is None or not self._thread.is_alive():
                        raise RuntimeError('base servo worker stopped; stop before restarting')
                    if not self._paused:
                        return self._lifecycle_reply()
                    if not self._dry_run:
                        self.bundle.state.require_motion_enabled()
                        if self.bundle.state.motion_send_uncertain:
                            raise RuntimeError('base servo stop unconfirmed; inspect the controller')
                    joining_start = self.bundle.spatial.chassis_start_in_progress()
                    if ((self.bundle._transition is not None and not joining_start)
                            or 'base' in self.bundle.tracker._active
                            or self.bundle.spatial.mapping_active()
                            or self.bundle.spatial.boot_remote_pending()
                            or (self.bundle.spatial.unresolved() and not joining_start)):
                        raise RuntimeError('base is busy; stop the current action first')
                    if not self._dry_run and not joining_start:
                        self._require_ready()
                    # Keep source, priority and sequence across a pause or live
                    # config. Only stop + start opens a new sequence space.
                    # The worker applies this after any old submit has returned.
                    descriptor = self._descriptor()
                    self._rearm = (int(time.time() * 1000) + 1, descriptor)
                    self._lease = None
                    self._latest = None
                    self._pending_zeros.clear()
                    self._paused, self._error = False, None
                    self._epoch = self.bundle._stop_epoch
                    return self.info()
            raise ValueError('unknown action')
        except Exception as exc:
            return {'state': 'error', 'error': str(exc).encode('unicode_escape').decode('ascii')[:400]}

    def _receive(self, message, generation=None):
        # Advisory snapshot before parsing. Only the locked recheck of session,
        # pause state and subscription generation can admit a frame.
        session = self._session
        if self._paused:
            return
        received_ms = int(time.time()*1000)
        try:
            if len(message.data) > 16384:
                return
            command = json.loads(message.data)
            if not isinstance(command, dict):
                return
        except (ValueError, TypeError, RecursionError):
            return
        with self._lock:
            if (not self._paused and self._subscription is not None and session == self._session
                    and (generation is None or generation == self._subscription_generation)):
                # A stale or misrouted zero must not mask a later valid stop.
                # On saturation keep the last zero as the latest frame: either
                # it stops the base or its rejection triggers the same hold.
                # A conflicting target or echo can be overwritten before the
                # worker runs. Revoke immediately, but only confirm after submit.
                if (not self._dry_run and any(key in command for key in
                        ('control_interface', 'groups', 'units', 'unit', 'format', 'resource'))
                        and self._contract_error(command, self._sink.descriptor)):
                    self._confirmed_source = None
                    self._contract_generation += 1
                if len(self._pending_zeros) >= INPUT_DEPTH:
                    return
                self._latest = command, received_ms, self._contract_generation
                if command.get('values') == [0.] * 6:
                    self._pending_zeros.append(self._latest)

    def _contract_error(self, command, descriptor):
        # Core #562 marks both outputs per frame. Keep the suffix and topic
        # guards for legacy head streams without format, resource or echo.
        source = command.get('source')
        if isinstance(source, str) and source.strip().casefold().endswith('_head'):
            return 'Navi head commands cannot control the base'
        echo = command.get('control_interface', {})
        if not isinstance(echo, dict) or echo.get('control_interface', 'motus.control/1') != 'motus.control/1':
            return 'expected motus.control/1 control_interface'
        for spec in (command, echo):
            if spec.get('format', 'control/velocity') != 'control/velocity':
                return 'expected control/velocity, not a head command'
            if spec.get('resource', 'base') != 'base':
                return 'expected resource=base, not a head command'
            if any(spec.get(key, descriptor.frame) != descriptor.frame for key in ('frame', 'frame_id')):
                return 'expected base_link frame'
            if spec.get('mode', descriptor.mode) != descriptor.mode:
                return 'expected twist mode'
            dof = spec.get('dof', descriptor.dof)
            if type(dof) is not int or dof != descriptor.dof:
                return 'expected dof=6'
            if 'joint_names' in spec and spec['joint_names'] != list(descriptor.joint_names):
                return 'unexpected twist axis order'
            units = spec.get('units', {})
            if 'unit' in spec or not isinstance(units, dict) or any(
                    key not in descriptor.units or value != descriptor.units[key]
                    for key, value in units.items()):
                return 'expected linear m/s, angular rad/s, time s; ' + RECONNECT
            if 'groups' in spec:
                groups = spec['groups']
                if (not isinstance(groups, list) or len(groups) != 1 or not isinstance(groups[0], dict)
                        or groups[0].get('name') != 'base' or groups[0].get('resource', 'base') != 'base'
                        or type(groups[0].get('offset')) is not int or groups[0]['offset'] != 0
                        or type(groups[0].get('count')) is not int or groups[0]['count'] != descriptor.dof
                        or groups[0].get('mode', 'twist') != 'twist'
                        or 'unit' in groups[0] or 'units' in groups[0]):
                    return 'expected one mixed-unit base twist group without a group unit; ' + RECONNECT
        if not self._dry_run and 'control_interface' in command:
            # Navi echoes the negotiated descriptor on its first and periodic
            # frames. Its unconnected, axes-only echo does not declare units.
            required = ('control_interface', 'mode', 'dof', 'joint_names', 'frame', 'groups')
            if not all(key in echo for key in required) or echo.get('units') != descriptor.units:
                return 'incomplete base twist declaration or units; ' + RECONNECT
            if echo.get('dry_run', False) is not False:
                return 'dry-run declaration cannot authorize live output; ' + RECONNECT
            if 'limits' in echo:
                limits = echo['limits']
                if (not isinstance(limits, dict)
                        or limits.get('lower') != list(descriptor.lower)
                        or limits.get('upper') != list(descriptor.upper)):
                    return 'base speed limits changed; ' + RECONNECT
        return None

    def _raw_error(self, command, received_ms, descriptor):
        return self._contract_error(command, descriptor) or _future_error(command, received_ms)

    def _record_frame(self, verdict, reason):
        # Under _lock. Count the final decision for each selected frame,
        # independently of sink prechecks, timeouts and provisional outcomes.
        self._last = {'verdict': verdict, 'reason': reason}
        self._counters[verdict] += 1

    def _submit(self, pending, sink, session):
        command, received_ms, generation = pending
        with self._lock:
            if self._session != session or self._sink is not sink or self._paused:
                return
            error = self._raw_error(command, received_ms, sink.descriptor)
            verdict = 'rejected'
            if not error and not self._dry_run and command.get('values') != [0.] * 6:
                no_echo = 'control_interface' not in command
                if (generation != self._contract_generation or
                        (no_echo and command.get('source') != self._confirmed_source)):
                    error = 'unconfirmed base twist units; ' + RECONNECT
                elif (no_echo and self._confirmed_with_target
                      and 'format' not in command and 'resource' not in command):
                    # A primary port may carry head yaw under the same source.
                    error = 'missing base target format or resource; ' + RECONNECT
                if error:
                    # Preserve protocol diagnostics without consuming sequence or priority.
                    rejected = sink.validate(command, record_rejection=True)
                    if rejected:
                        verdict = rejected.verdict.value
                        error = rejected.reason
            if error:
                self._record_frame(verdict, error)
                self._watchdog(sink)
                return
            self._command = command
            self._command_session = session
            self._command_generation = generation
            self._executed = None
            self._output_error = None
        outcome = sink.submit(command)
        with self._lock:
            if self._session != session or self._sink is not sink or self._paused:
                return
            verdict, reason = outcome.verdict.value, outcome.reason
            if not outcome.applied:
                if 'future' in reason:
                    reason += '; check publisher and driver clock sync'
                self._record_frame(verdict, reason)
                self._watchdog(sink)
                return
            if self._executed is None:
                verdict, reason = 'dropped', self._output_error or 'expired before output'
            elif not self._dry_run and generation == self._contract_generation:
                if 'control_interface' in command:
                    self._confirmed_source = command['source']
                    self._confirmed_with_target = 'format' in command or 'resource' in command
                elif command['source'] != self._confirmed_source:
                    # A bare stop is always safe, but never transfers a contract.
                    self._confirmed_source = None
            self._record_frame(verdict, reason)
            sink.rebase(self._executed or [0.] * 6)

    def _run(self):
        while not self._closed.wait(.05):
            try:
                with self._lock:
                    if self._paused or self._subscription is None:
                        continue
                    session = self._session
                    if self._epoch != self.bundle._stop_epoch:
                        raise InterruptedError('base servo superseded by stop')
                    pending, self._latest = self._latest, None
                    stops, self._pending_zeros = self._pending_zeros, []
                    if not self._dry_run and self._lease is None:
                        startup = self.bundle.spatial.startup_status()
                        if startup['state'] == 'loading':
                            if pending is not None:
                                self._record_frame('dropped', 'chassis startup in progress')
                            continue
                        if startup['state'] == 'error':
                            raise RuntimeError(startup.get('error') or 'chassis startup failed')
                    sink = self._sink
                    if self._rearm is not None:
                        min_stamp_ms, descriptor = self._rearm
                        sink.reconfigure(descriptor)
                        sink.rearm(min_stamp_ms=min_stamp_ms)
                        sink.rebase([0.] * 6)
                        self._rearm = None
                    sink.tick()
                    # An older stop wins over a newer command only if its
                    # contract and lifetime still hold. validate() consumes
                    # neither sequence nor priority. submit() arbitrates once.
                    for stop in stops:
                        if stop is pending:
                            break  # submit checks the latest frame itself
                        command, received, _ = stop
                        if (self._raw_error(command, received, sink.descriptor) is None
                                and sink.validate(command) is None):
                            pending = stop
                            break
                if pending:
                    self._submit(pending, sink, session)
                with self._lock:
                    if self._session == session and self._sink is sink and not self._paused:
                        sink.tick()
                        if self._lease is not None:
                            self._require_ready()
            except Exception as exc:
                with self._lock:
                    if self._session != session:
                        continue
                    self._error = str(exc).encode('unicode_escape').decode('ascii')[:400]
                    self.mark_paused()
                    aid = getattr(exc, 'action_id', None) or (self._lease[0] if self._lease else None)
                    self._lease = None
                # Keep the tracked action until the bundle's guarded stop.
                if aid is not None:
                    self.bundle.pause('base_servo_failure', status='error', expected=('base', aid))

    def _require_ready(self):
        """Under tracker.lock: no native command, enable, mode switch or route handoff."""
        b = self.bundle
        b.require_base_servo_ready(stationary=self._lease is None, linear_limit=self._linear_limit,
                                    angular_limit=self._angular_limit)
        if self._lease is not None:
            if not b.tracker.current('base', self._lease[0]):
                raise InterruptedError('base servo ownership was cancelled')
            if b.ros1.connection != (True, self._lease[2]):
                raise ConnectionError('connection changed during base servo')

    def _current(self):
        if (self._paused or self._closed.is_set() or self._epoch != self.bundle._stop_epoch
                or self._command_session != self._session):
            raise InterruptedError('base servo superseded by stop')

    def _fresh(self):
        self._current()
        command = self._command
        observation = command.get('obs_stamp_ms')
        if type(observation) not in (int, float):
            return False
        now = time.time()*1000
        if (not self._dry_run and any(command['values'])
                and self._command_generation != self._contract_generation):
            self._output_error = 'base twist declaration changed before output; ' + RECONNECT
            return False
        self._output_error = _future_error(command, now)
        if self._output_error:
            return False
        return (0 <= now-command['stamp_ms'] < min(command['ttl_ms'], WATCHDOG_MS)
                and 0 <= now-observation < MAX_OBS_AGE_MS)

    def _apply(self, values, _gripper=None):
        with self._lock:
            if not self._fresh():
                self._hold()
                return
            scale = min(1., self._linear_limit / max(math.hypot(values[0], values[1]), 1e-12))
            x, y, yaw = values[0]*scale, values[1]*scale, values[5]
            if self._dry_run:
                self._last_dry_run = [x, y, yaw]
                self._dry_run_applied += 1
            elif self._lease is None and not any(values):
                self._executed = [0.] * 6
                return  # a stop must not acquire control
            else:
                if self._lease is None:
                    self._lease = self.bundle.acquire_base_lease(
                        request_epoch=self._epoch, validate=self._current,
                        linear_limit=self._linear_limit, angular_limit=self._angular_limit)
                self._require_ready()
                # Lease acquisition and feedback checks can outlast a valid frame.
                if not self._fresh():
                    self._hold()
                    return
                try:
                    self.bundle.twist('/cmd_vel', x=x, y=y, yaw=yaw)
                except Exception:
                    self.bundle.state.motion_send_uncertain = True
                    self.bundle.state.motion_blocked = True
                    raise
            self._executed = [x, y, 0., 0., 0., yaw]
            self._applied += 1

    def _hold(self):
        # Watchdog hold is resumable on a new fresh frame. Explicit pause is
        # latched separately. Do not publish zeros over another base owner's task.
        if self._lease is not None:
            aid = self._lease[0]
            if self.bundle.tracker.current('base', aid):
                try:
                    self.bundle.twist('/cmd_vel')
                except Exception:
                    self.bundle.state.motion_send_uncertain = True
                    self.bundle.state.motion_blocked = True
                    raise
                self.bundle.tracker.finish('base', aid, self.PREFIX, 'cancelled', {'reason': 'servo_hold'})
            self._lease = None

    def mark_paused(self):
        # Called by bundle.pause while holding tracker.lock; no IO here.
        self._paused = True
        self._latest = None
        self._pending_zeros.clear()
        self._session += 1

    def preempt(self, *, expected_subscription=None):
        with self._lock:
            if expected_subscription is not None and self._subscription is not expected_subscription:
                raise RuntimeError('base servo changed before stop; check info')
            self.mark_paused()
            aid = self._lease[0] if self._lease else None
            try:
                self._hold()
                failed = False
            except Exception:
                failed = True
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
