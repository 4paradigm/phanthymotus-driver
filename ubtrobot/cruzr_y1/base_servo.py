"""Navi motus.control/1 -> Y1 chassis, with an independent expiry watchdog."""
import copy
import json
import math
import re
import threading
import time
from common.control import ControlSink, Outcome, Verdict, parse_descriptor
from common.vendor_runtime import action_schema, tool
from device import WorkerClient, finite_number
from telemetry import ReaderSessionLost

ZERO = (0.,)*6
DEFAULT_TOPIC = '/actucore/navi/cmd'
NAVI_SOURCE = 'mcp__actucore__navi'


class _BrakeFailed(RuntimeError):
    """A stop has already been attempted. Retain ownership for explicit retry."""


def _matches_stationary_sample(result,servo_id,write_seq):
    measured = result.get('measured')
    return (type(result.get('servo_id')) is int and type(result.get('write_seq')) is int
            and result['servo_id'] == servo_id and result['write_seq'] == write_seq
            and isinstance(measured,dict) and measured.get('source') == '/odom'
            and all(type(measured.get(k)) in (int,float) and measured[k] == 0 for k in ('vx','vy','wz')))


def matches_servo_status(result,servo_id,write_seq):
    """A bare moving=false reply cannot corroborate a different reader's brake."""
    return result.get('moving') is False and _matches_stationary_sample(result,servo_id,write_seq)


def matches_servo_stop(result, servo_id, write_seq, *, wrote):
    """Verify the reader's ordered stop receipt for either chassis card."""
    basis = result.get('stop_basis')
    # Only the reader can prove a pre-send cancellation under its write
    # lock. A bare not_driver_owned flag is never a stop receipt.
    consistent = (basis == 'no_write' and not wrote and result.get('not_driver_owned') is True
                  or basis == 'confirmed_stop' and result.get('not_driver_owned') is False)
    return result.get('accepted') is True and consistent and _matches_stationary_sample(result,servo_id,write_seq)


def _input_topic(args, default):
    topics = args.get('input_topics', [])
    if not isinstance(topics, list) or len(topics) > 1:
        raise ValueError('one_navi_velocity_topic_required')
    topic = args.get('input_topic')
    if topic is None:
        topic = topics[0] if topics else default
    if (not isinstance(topic, str) or not re.fullmatch(r'(?:/[A-Za-z_][A-Za-z0-9_]*)+', topic)
            or (topics and topics[0] != topic)):
        raise ValueError('one_absolute_input_topic_required')
    if topic.endswith('/head_cmd'):
        raise ValueError('navi_head_cmd_is_not_base_velocity')
    return topic


class FootprintError(ValueError):
    """A body declaration that cannot be used for this servo mode."""


def descriptor(config, drive):
    hz = finite_number(config.get('expected_hz',10), 'expected_hz')
    vx = finite_number(drive.get('max_linear_speed_mps',.1), 'max_linear_speed_mps')
    wz = finite_number(drive.get('max_angular_speed_rad_s',.2), 'max_angular_speed_rad_s')
    if not all(math.isfinite(v) and v>0 for v in (hz,vx,wz)) or hz>20:
        raise ValueError('invalid_base_servo_rate_or_limits')
    result = {'control_interface':'motus.control/1','mode':'twist','dof':6,
              'joint_names':['vx','vy','vz','wx','wy','wz'], 'frame':'base_link',
              'units':{'linear':'m/s','angular':'rad/s','time':'s'}, 'force_torque':None,
              'limits':{'lower':[-vx,-vx,0,0,0,-wz], 'upper':[vx,vx,0,0,0,wz],
                        'max_delta_per_step':[.3/hz,.3/hz,1e-6,1e-6,1e-6,.6/hz], 'zero_immediate':True},
              'groups':[{'name':'base','offset':0,'count':6,'resource':'base'}],
              'rate':{'max_hz':20.,'expected_hz':hz,'watchdog_ms':300,'max_obs_age_ms':500,
                      'max_command_ttl_ms':300},
              'description':f'前后与横移合速度不得超过 {vx:g} m/s，转向上限 {wz:g} rad/s，超限整帧拒绝。'}
    footprint = config.get('footprint')
    if footprint is not None:
        if not isinstance(footprint, dict) or footprint.get('source') not in ('vendor-spec','measured','estimate'):
            raise FootprintError('base_servo_footprint_source_required')
        try:
            dimensions = {k: finite_number(footprint.get(k), k)
                          for k in ('half_width', 'half_length', 'turn_radius_m')}
        except (ValueError, OverflowError) as error:
            raise FootprintError(f'invalid_base_servo_footprint: {error}') from error
        if min(dimensions.values()) <= 0 or dimensions['turn_radius_m'] < max(
                dimensions['half_width'], dimensions['half_length']):
            raise FootprintError('invalid_base_servo_footprint')
        result['footprint'] = dict(dimensions, source=footprint['source'])
    parse_descriptor(result)
    return result


class BaseServoPlugin:
    # Already boots idle and guards resume. A stop must reach the servo
    # while admission is pending, before start has returned "ready".
    owns_canvas_lifecycle = True

    def __init__(self, config, drive_config, namespace, ros2, worker, gate, *, live_enabled=True):
        self.worker,self.gate,self.ros2,self.namespace=worker,gate,ros2,namespace
        # Control paths must not inherit the general 50-second camera/skill
        # timeout. Custom transports in offline tests retain their fake worker.
        self.cancel_worker = None
        self.inflight = None
        self.zero_during_drive = False
        if isinstance(worker, WorkerClient):
            self.worker = worker.clone(timeout_s=1.)
            self.cancel_worker = worker.clone(timeout_s=.05)
        self.io_lock = threading.Lock()
        self.hold_pending = False
        self.brake_error = None
        self._reader_error = None
        self._admitting = False
        self.transferring = False
        self.stop_receipt = None
        self._session_wrote = False
        self.raw=descriptor(config,drive_config)
        watchdog = drive_config.get('watchdog_ms', 100)
        if type(watchdog) is not int or not 20 <= watchdog <= 1000:
            raise ValueError('watchdog_ms_out_of_range')
        self.watchdog_ms = min(100, watchdog)
        self.inbox_lock = threading.Lock()
        self.inbox = self.source = self.servo_id = self.measured = None
        self.write_seq = self.accepted = self.generation = self.stopping = 0
        self.last_drive = self.last_seq = None
        self.wall_deadline = self.drive_deadline = 0
        self.lock,self.lifecycle=threading.RLock(),threading.RLock()
        self.node=self.subscription=self.thread=self.sink=None
        self.event=threading.Event()
        self.running=self.paused=False
        self.owner=None
        self.topic=''
        self.live_enabled = live_enabled is True
        self.dry_run=self._dry_setting(config.get('dry_run',True))
        self.output=ZERO
        self.deadline=0
        self.last_apply=0
        self.error=None
        self.last=None
        self.applied=self.received=self.rejected=self.dropped=0
        self.stop_confirmed=True
        self.hardware_active=False

    def get_tool(self):
        # x-action-params is also used to construct model-callable tools.
        # Keep confirm_motion a direct operator-only parameter.
        schema=action_schema({'start':(['input_topic'],'订阅 Navi 速度流，实控需本次人工确认和原厂检查。'),
                              'stop':([],'停车并释放订阅和底盘资源。'), 'pause':([],'停车并暂停。'),
                              'resume':([],'实控恢复需重新确认并检查原厂状态，仅接收恢复后生成的新指令。'), 'info':([],'读取动作空间和执行状态。'),
                              'config':([],'查看当前设置，空跑开关由操作员在停止后修改。')},
                             {'confirm_motion':{'type':'boolean','description':'true/false；dry_run=false的start/resume必须明确填true，确认区域无障碍、操作者准备好急停；空跑无需确认。'},'input_topic':{'type':'string','description':'绝对 ROS topic，以 / 开头，仅含字母、数字、下划线和单斜杠；默认 /actucore/navi/cmd，输入 motus.control/1。'},'dry_run':{'type':'boolean','description':'true/false；true 仅校验不驱动，false 实际控制底盘；默认 true。'}})
        schema['properties']['input_topics'] = {
            'type':'array', 'items':{'type':'string'}, 'maxItems':1,
            'description':'兼容画布的单路绝对话题，若同时有 input_topic 则必须一致。'}
        schema.update({'x-resource':['base'],'x-is-dangerous':True,
                       'x-hooks':{'on_interrupt_motion':{'action':'pause'},'on_interrupt_all':{'action':'pause'}}})
        out=tool('base_servo','actuator','Y1 底盘伺服（loco_servo），接 Navi 底盘速度，默认空跑。',schema,
                 topic_in=[{'format':'control/velocity','default_topic':DEFAULT_TOPIC,'topic':DEFAULT_TOPIC,
                            'desc':'接 Navi cmd，车体前后、横移 m/s 和转向 rad/s。'}])
        out.update(control_interface=copy.deepcopy(self.raw),configSchema={'type':'object','properties':{
            'dry_run':{'type':'boolean','default':self.dry_run,'scope':'shared','description':'true/false；true 空跑，false 实际控制底盘，仅停止后可修改。'}}})
        return out

    def start(self):
        return {'state':'idle'}
    def stop(self):
        # DriverBundle.stop_all must finish teardown before it stops the
        # cameras and the shared reader. A canvas stop can report pending.
        return self.dispatch('stop', {}, wait_for_admission=True)

    def _new_sink(self, resume=False):
        self.output=ZERO
        self.deadline=self.wall_deadline=self.drive_deadline=0
        if not resume:
            self.source = self.last_seq = None
        self.last_submit=0
        with self.inbox_lock:
            self.inbox=None
        # The sink's lower bound is inclusive. A command stamped in the
        # activation millisecond could predate start/resume. Fail closed.
        self.barrier=max(getattr(self,'barrier',0), int(time.time()*1000)+1)
        self.sink = ControlSink(self.raw, lambda values,gripper:None,
                           on_watchdog=self._hold, on_abort=self._hold,
                           reject_raw_bounds=True,
                           max_ttl_ms=500, future_tolerance_ms=50, require_observation=True,
                           min_stamp_ms=self.barrier, require_live_lease=True, hold_on_command_expiry=True,
                           clock=lambda: time.monotonic()*1000, wall_clock=lambda: time.time()*1000)
        self.sink.rebase(ZERO)

    def _hold(self):
        # ControlSink invokes this under the control lock. Only mutate local
        # state here: no callback can block pause/stop behind a vendor RPC.
        self.output=ZERO
        self.deadline=self.wall_deadline=self.drive_deadline=0
        self.hold_pending = bool(self.owner and not self.dry_run and self.hardware_active)
        if self.sink:
            self.sink.rebase(ZERO)

    def _write(self, method, **params):
        # Caller owns io_lock. A timed-out request can still reach the reader.
        if not self.owner or self.gate.owner != self.owner:
            raise RuntimeError('base_servo_ownership_lost')
        self.write_seq += 1
        return self.worker.call(method, servo_id=self.servo_id, write_seq=self.write_seq, **params)

    def _flush_hold(self):
        # One I/O lane prevents a late host drive call overtaking our brake.
        # Bound lifecycle contention as in base_drive: one 100 ms software
        # budget plus one 20 Hz period, not a measured physical stop time.
        if not self.io_lock.acquire(timeout=.15):
            raise RuntimeError('base_servo_io_busy; stop_outcome_unconfirmed')
        try:
            self._brake_while_owned()
        finally:
            self.io_lock.release()

    def _lost_reader(self, exc):
        # Called under the control lock for an already owned session only.
        # There is no brake receipt the replacement process can recover.
        self._reader_error = self.brake_error = self.error = str(exc)
        self.stop_confirmed = False
        self.stop_receipt = self.measured = None

    def _brake_while_owned(self):
        """Caller owns io_lock. A waiter must not retry a failed first brake."""
        with self.lock:
            if self.brake_error is not None:
                raise _BrakeFailed(self.brake_error)
            if not (self.hold_pending or (self.owner and self.hardware_active and not self.dry_run)):
                return
            self.stop_confirmed = False
        try:
            # io_lock covers both the sequence increment and receipt check.
            result=self._write('chassis.stop',if_driver_owned=True)
            if not matches_servo_stop(result,self.servo_id,self.write_seq,wrote=self._session_wrote):
                raise RuntimeError('base_servo_stop_receipt_mismatch')
            status=self.worker.call('chassis.status',servo_id=self.servo_id,write_seq=self.write_seq)
            confirmed=matches_servo_status(status,self.servo_id,self.write_seq)
            with self.lock:
                self.stop_confirmed=confirmed
                if confirmed:
                    self.measured=result.get('measured')
                    self.stop_receipt = result
                    self._session_wrote = result['stop_basis'] == 'confirmed_stop'
                    self.hardware_active=False
                    self.hold_pending=False
            if not confirmed:
                raise RuntimeError('base_servo_physical_stop_unconfirmed')
        except Exception as exc:
            with self.lock:
                self.brake_error = str(exc)
                if isinstance(exc,ReaderSessionLost):
                    self._lost_reader(exc)
            raise _BrakeFailed(str(exc)) from exc

    def _admit(self,args):
        if args.get('confirm_motion') is not True:
            raise ValueError('confirm_motion=true required for real base_servo start/resume')
        ident = time.monotonic_ns()
        upper = self.raw['limits']['upper']
        result=self.worker.call('chassis.servo_admit',confirm_motion=True,servo_id=ident,
                                linear_limit=upper[0], angular_limit=upper[5])
        if result.get('admitted') is not True or result.get('servo_id') != ident:
            raise RuntimeError('base_servo_vendor_admission_denied')
        self.servo_id, self.write_seq = ident, 0
        self.stop_receipt = None
        self._session_wrote = False
        self.measured = result.get('measured')

    def _record_input(self, raw, outcome):
        # Never inherit an earlier frame's identity when parsing fails.
        self.last = {'verdict':outcome.verdict.value,'reason':outcome.reason}
        if (isinstance(raw,dict) and raw.get('source') == NAVI_SOURCE
                and type(raw.get('seq')) is int and raw['seq'] >= 0):
            self.last.update(seq=raw['seq'],source=raw['source'])
        if outcome.verdict == Verdict.DROPPED:
            self.dropped += 1
        elif not outcome.applied:
            self.rejected += 1

    def _drive_failure(self, reason):
        # A reader refusal belongs to a write, not a second input verdict.
        self.last_drive['reason'] = reason
        if self.last and self.last.get('seq') == self.last_drive['seq'] and self.last['verdict'] in ('applied','clamped'):
            self.last['reason'] = reason

    def _check_input(self, raw):
        if not isinstance(raw, dict):
            raise ValueError('navi_message_object_required')
        source = raw.get('source')
        # Priority arbitration alone would admit head_cmd on a rewired topic.
        if source != NAVI_SOURCE:
            raise ValueError('unexpected_navi_source')
        if type(raw.get('seq')) is not int or raw['seq'] < 0:
            raise ValueError('invalid_navi_seq')
        finite_number(raw.get('priority',0),'priority')
        echo = raw.get('control_interface', {})
        if not isinstance(echo, dict) or echo.get('control_interface','motus.control/1') != 'motus.control/1':
            raise ValueError('invalid_navi_interface')
        for metadata in (raw, echo):
            if metadata.get('format', 'control/velocity') != 'control/velocity':
                raise ValueError('control_velocity_required')
            if metadata.get('frame_id', self.raw['frame']) != self.raw['frame']:
                raise ValueError('navi_frame_id_mismatch')
            header = metadata.get('header', {})
            if not isinstance(header, dict) or header.get('frame_id',self.raw['frame']) != self.raw['frame']:
                raise ValueError('navi_header_frame_id_mismatch')
            for key in ('frame', 'mode', 'dof', 'joint_names'):
                if key in metadata and metadata[key] != self.raw[key]:
                    raise ValueError(f'navi_{key}_mismatch')
            units = metadata.get('units', self.raw['units'])
            if (not isinstance(units, dict) or units.get('linear') != 'm/s'
                    or units.get('angular') != 'rad/s' or units.get('time', 's') != 's'):
                raise ValueError('navi_units_mismatch')
        values = raw.get('values')
        if not isinstance(values, list) or len(values) != 6 or raw.get('gripper') is not None:
            raise ValueError('six_twist_axes_required')
        # Screen pending candidates without advancing sequence, slew or lease.
        # submit() rechecks the command at consumption time.
        outcome = self.sink.validate(raw)
        if outcome is not None and outcome.verdict != Verdict.DROPPED:
            return outcome
        # A replay or expired frame can reach the sink's freshness rejection
        # before its bounds check. Report bad wiring and limits first.
        limits = self.raw['limits']
        if outcome is not None and any(not lo <= v <= hi for v,lo,hi in
                                       zip(values, limits['lower'], limits['upper'])):
            raise ValueError('navi_axis_outside_limits')
        if math.hypot(*values[:2]) > limits['upper'][0]:
            raise ValueError('linear_speed_outside_limits')
        if self.last_seq is not None and raw['seq'] <= self.last_seq:
            return None
        if outcome is not None:
            return outcome
        return values

    def _screen(self, raw):
        # _check_input is read-only. Record each discarded frame here once,
        # then let the caller return without submitting it to the sink.
        try:
            values = self._check_input(raw)
        except (ValueError, OverflowError, TypeError) as exc:
            self._record_input(raw,Outcome(Verdict.REJECTED,str(exc)))
            return None
        if values is None:
            self._record_input(raw,Outcome(Verdict.DROPPED,'non_increasing_seq'))
            self.last['hint'] = '若 Navi 已重启，请先 stop 再 start 重新建立序号。'
            return None
        if isinstance(values,Outcome):
            self._record_input(raw,values)
            return None
        return values

    def _due(self):
        return time.monotonic()*1000 - self.last_submit >= 1000/self.raw['rate']['expected_hz']

    def _submit(self, raw, receipt, receipt_wall=None):
        # Buffered input can have aged or been overtaken since receipt.
        if self._screen(raw) is not None:
            self._commit(raw,receipt,receipt_wall)

    def _commit(self, raw, receipt, receipt_wall, early_cancel=False):
        # Even an immediate cancellation must pass the sink's live lease
        # and arbitration checks. No second read-only preview is necessary.
        try:
            out = self.sink.submit(raw)
        except (ValueError, OverflowError, TypeError) as exc:
            self._record_input(raw,Outcome(Verdict.REJECTED,str(exc)))
            return
        if not out.applied:
            self._record_input(raw,out)
            return
        self.source = raw['source']
        self.last_seq = raw['seq']
        self.last_submit = time.monotonic()*1000
        # The sink consumed this sequence even if the intermediate step
        # exceeds the chassis envelope. An early cancellation only holds.
        if not early_cancel and math.hypot(*out.values[:2]) > self.raw['limits']['upper'][0]:
            self._record_input(raw,Outcome(Verdict.REJECTED,'intermediate_linear_speed_outside_limits'))
            self._hold()
            return
        self._record_input(raw,out)
        self.applied += 1
        self.output = out.values
        # Zero must never wait behind the input decimator. Early axis
        # cancellation stops the chassis instead of granting an extra step.
        if early_cancel or not any(out.values):
            self._hold()
            return
        received = time.time()*1000 if receipt_wall is None else receipt_wall
        budget = min(raw['ttl_ms'], self.raw['rate']['watchdog_ms'],
                     raw['stamp_ms'] + raw['ttl_ms'] - received,
                     raw['obs_stamp_ms'] + self.raw['rate']['max_obs_age_ms'] - received)
        self.deadline = min(out.expires_at_ms, receipt*1000 + budget)
        self.wall_deadline = min(raw['stamp_ms'] + raw['ttl_ms'],
                                 raw['obs_stamp_ms'] + self.raw['rate']['max_obs_age_ms'],
                                 time.time()*1000 + self.deadline - self.last_submit)

    def _receive(self, message, sink):
        receipt, receipt_wall = time.monotonic(), time.time()*1000
        pending = None
        try:
            raw = json.loads(message.data) if isinstance(message.data, str) and len(message.data) <= 65536 else None
        except (ValueError, RecursionError):
            raw = None
        # The subscription captures a specific sink. Even a callback that
        # started parsing before pause cannot enqueue into a later session.
        with self.lock:
            if sink is not self.sink or not self.running or self.paused:
                return
            self.received += 1
            values = self._screen(raw)
            if values is None:
                return
            with self.inbox_lock:
                cancel = not any(values) or any(old and not new for old,new in zip(self.output, values))
                if cancel:
                    # Only committed sequence numbers can bar a cancellation.
                    # An unprocessed high seq must never mask a subsequent stop.
                    previous_seq = self.last_seq
                    self._commit(raw, receipt, receipt_wall, early_cancel=not self._due())
                    if self.last_seq != previous_seq:
                        self.inbox = None
                        if self.hold_pending and self.inflight and not self.zero_during_drive:
                            self.zero_during_drive = True
                            pending = self.inflight
                else:
                    if self.inbox:
                        previous = self.inbox[0]
                        if raw['source'] == previous.get('source') and raw['seq'] <= previous['seq']:
                            self._record_input(raw,Outcome(Verdict.DROPPED,'out_of_order_pending_seq'))
                            return
                    self.inbox = (raw, receipt, receipt_wall)
        if pending:
            # Sole callback I/O: on braking, cancel a pending write via the
            # local reader (50 ms timeout) outside both locks. No firmware RPC.
            self.cancel_write(*pending)

    def _tick(self):
        command = None
        with self.lock:
            if not self.running or self.paused:
                return
            self.sink.tick()
            now = time.monotonic()*1000
            if (self.deadline and now >= self.deadline or
                    self.drive_deadline and now >= self.drive_deadline or
                    self.wall_deadline and time.time()*1000 >= self.wall_deadline):
                self._hold()
            if not self.hold_pending and self._due():
                with self.inbox_lock:
                    item, self.inbox = self.inbox, None
                if item:
                    self._submit(*item)
            # Submitting a buffered frame can replace the deadline, and time
            # can advance even under this lock. Recheck before selecting output.
            now = time.monotonic()*1000
            if self.deadline and now >= self.deadline:
                self._hold()
            if self.deadline and now-self.last_apply >= 1000/self.raw['rate']['max_hz']:
                if not self.dry_run:
                    command = self.output, self.deadline, self.sink
                self.last_apply = now
            pending = self.hold_pending
        if pending:
            try:
                self._flush_hold()
            except Exception as exc:
                raise _BrakeFailed(str(exc)) from exc
        elif command and self.io_lock.acquire(blocking=False):
            drive_error = None
            try:
                with self.lock:
                    values, deadline, sink = command
                    if (not self.running or self.paused or self.event.is_set() or sink is not self.sink
                            or deadline != self.deadline or values != self.output or self.hold_pending):
                        return
                    now, wall = time.monotonic()*1000, time.time()*1000
                    expiry = min(self.wall_deadline, wall + deadline-now)
                    if expiry-wall < 20:
                        self.last_drive = {'seq':self.last_seq,'source':self.source,'values':values,
                                           'expires_wall_ms':expiry,'accepted':False,'expired':True,
                                           'timing':{'stage':'driver','remaining_ms':round(expiry-wall,3)}}
                        self._hold()
                        return
                    self.hardware_active = True
                    self.stop_confirmed = False
                    self.stop_receipt = None
                    self.drive_deadline = now + min(self.watchdog_ms, expiry-wall)
                    # The configured hardware watchdog starts on delivery.
                    # Reserving just 20 ms for all checks and transport would
                    # make a legal 20 ms watchdog impossible to use.
                    drive_expiry = min(deadline,now+100)
                    self.inflight = (self.servo_id,self.write_seq+1)
                    self.last_drive = {'seq':self.last_seq, 'source':self.source, 'values':values,
                                       'expires_wall_ms':expiry, 'accepted':None,
                                       'write_seq':self.inflight[1]}
                try:
                    reply = self._write('chassis.drive', vx=values[0], vy=values[1], wz=values[5],
                                        watchdog_ms=self.watchdog_ms, expires_wall_ms=expiry,
                                        expires_mono_ms=drive_expiry)
                except Exception as exc:
                    with self.lock:
                        self.last_drive['timing'] = getattr(exc,'drive_timing',None)
                    raise
                with self.lock:
                    self.last_drive['timing'] = reply.get('drive_timing')
                    self.last_drive['accepted'] = reply.get('accepted') is True
                    if reply.get('accepted') is not True:
                        self._hold()
                        if reply.get('expired') is True:
                            self.last_drive['expired'] = True
                        if reply.get('cancelled') and self.zero_during_drive:
                            # Keep the accepted zero frame in info.last. The
                            # earlier drive's cancellation belongs to last_drive.
                            self.last_drive['cancelled'] = True
                            return
                        if reply.get('cancelled') and self.event.is_set():
                            self._drive_failure('drive_cancelled')
                            return
                        self._drive_failure('drive_expired' if reply.get('expired') else 'drive_not_accepted')
                        raise RuntimeError(self.last_drive['reason'])
                    self.accepted += 1
                    self._session_wrote = True
                    self.measured = reply.get('measured')
            except Exception as exc:
                drive_error = exc
                if isinstance(exc, ReaderSessionLost):
                    # Latch the lost session before a waiting stop gets the I/O lane.
                    with self.lock:
                        self._lost_reader(exc)
                raise
            finally:
                try:
                    with self.lock:
                        brake = (self.zero_during_drive or self.event.is_set()) and not self._reader_error
                        self.zero_during_drive = False
                        self.inflight = None
                    # Zero can arrive while a drive is already in the firmware.
                    # Finish the first brake here, before releasing the lane.
                    if brake:
                        try:
                            self._brake_while_owned()
                        except _BrakeFailed as exc:
                            if drive_error is not None:
                                raise _BrakeFailed(f'{drive_error}; brake: {exc}') from exc
                            raise
                finally:
                    self.io_lock.release()

    def _run(self):
        try:
            while not self.event.wait(.02):
                self._tick()
        except Exception as exc:
            with self.lock:
                self.error=str(exc)
                self.paused=True
                self._hold()
                if isinstance(exc,ReaderSessionLost):
                    self._lost_reader(exc)
                    return
            if isinstance(exc, _BrakeFailed):
                return
            try:self._flush_hold()
            except Exception as stop_error:
                with self.lock:
                    self.error+='; '+str(stop_error)

    def _halt(self, stop, *, retain_owner=False, clear_error=True):
        with self.lock:
            self.paused = True
            if stop:
                self.running = False
            self.event.set()
            self._hold()
        # Stop before attempting ROS teardown. If the brake or join fails,
        # leave the owner and reader session in place for explicit retry.
        self._flush_hold()
        if self.thread:
            self.thread.join(timeout=.2)
            if self.thread.is_alive():
                raise RuntimeError('base_servo_thread_stop_unconfirmed')
            self.thread = None
        if self.subscription is not None:
            self.node.destroy_subscription(self.subscription)
            self.subscription = None
        with self.lock:
            if self.owner and not retain_owner:
                self.gate.release(self.owner)
                self.owner = self.servo_id = None
            if clear_error:
                self.error = None
        return {'state':'idle' if stop else 'paused','terminal_confirmed':self.stop_confirmed}

    def _handoff_session(self, args):
        if not self.stop_confirmed or self.hardware_active or self.brake_error is not None:
            raise RuntimeError('base_servo_stop_not_confirmed')
        previous, last = self.servo_id, self.write_seq
        if last and not matches_servo_stop(self.stop_receipt or {},previous,last,wrote=self._session_wrote):
            with self.lock:
                self.stop_confirmed = False
                self.hardware_active = self.hold_pending = True
                self.brake_error = 'base_servo_stop_receipt_mismatch'
            raise _BrakeFailed(self.brake_error)
        ident = time.monotonic_ns()
        upper = self.raw['limits']['upper']
        beginning = time.time_ns()
        reply = self.worker.call('chassis.servo_admit',confirm_motion=args['confirm_motion'],
                                 takeover_servo=args['takeover_servo'],handoff_from=previous,handoff_seq=last,
                                 servo_id=ident,linear_limit=upper[0],angular_limit=upper[5])
        measured = reply.get('measured')
        if (reply.get('admitted') is not True or reply.get('servo_id') != ident
                or reply.get('handoff_from') != previous or reply.get('handoff_seq') != last
                or reply.get('stop_basis') != (self.stop_receipt['stop_basis'] if last else 'no_write')
                or not isinstance(measured,dict) or measured.get('source') != '/odom'
                or measured.get('frame') not in ('base_link','base_footprint')
                or any(type(measured.get(k)) not in (int,float) or measured[k] != 0 for k in ('vx','vy','wz'))):
            raise RuntimeError('base_servo_handoff_unverified')
        stamp, bound = measured.get('stamp_ns'), measured.get('clock_error_bound_ms')
        limit = measured.get('max_age_ms')
        if (type(limit) not in (int,float) or not 0 < limit <= 500 or type(stamp) is not int
                or type(bound) not in (int,float) or not 0 <= bound < limit
                or stamp-beginning <= bound*1e6 or not bound <= (time.time_ns()-stamp)/1e6 < limit-bound):
            raise RuntimeError('base_servo_handoff_odometry_not_fresh')
        self.measured = measured
        return ident

    def claim_for_move(self, ident, cancelled, args):
        """Keep the old gate occupied throughout pause, brake and readmission."""
        if not self.lifecycle.acquire(blocking=False):
            raise RuntimeError('base_servo_lifecycle_busy')
        try:
            with self.lock:
                if self._reader_error:
                    raise ReaderSessionLost(self._reader_error)
                if self.stopping or cancelled.is_set():
                    raise RuntimeError('base_move_cancelled')
                if not self.running or self.paused:
                    if args.get('takeover_servo') is True:
                        if self.owner and self.gate.owner == self.owner:
                            raise RuntimeError('base_servo_paused_with_owner; verify stop via base_servo.stop')
                        raise RuntimeError('no_active_servo_to_take_over')
                    self.gate.claim(ident)
                    return None
                live = not self.dry_run
                if live and (args.get('confirm_motion') is not True or args.get('takeover_servo') is not True):
                    raise ValueError('base_busy:cruzr_servo; takeover_servo=true required')
                if live and (not self.owner or self.gate.owner != self.owner or not self.servo_id):
                    raise RuntimeError('base_servo_ownership_lost')
                self.transferring = True
                self.paused = True
                self.event.set()
                self.generation += 1
                generation, pending = self.generation, self.inflight
            try:
                if pending:
                    self.cancel_write(*pending)
                self._halt(False,retain_owner=True)
                if cancelled.is_set() or self.generation != generation:
                    raise RuntimeError('base_move_cancelled')
                session = self._handoff_session(args) if live else None
                with self.lock:
                    if cancelled.is_set() or self.generation != generation:
                        raise RuntimeError('base_move_cancelled')
                    if live:
                        self.gate.transfer(self.owner,ident)
                        self.owner = self.servo_id = None
                    else:
                        self.gate.claim(ident)
                return session
            except Exception as exc:
                with self.lock:
                    self.error = str(exc)
                    if isinstance(exc,ReaderSessionLost):
                        self._lost_reader(exc)
                raise
        finally:
            with self.lock:
                self.transferring = False
            self.lifecycle.release()

    def _dry_setting(self, dry):
        if type(dry) is not bool:
            raise ValueError('dry_run_must_be_boolean')
        if not dry and not self.live_enabled:
            raise ValueError('base_servo_explicit_enabled_true_required')
        if not dry and self.raw.get('footprint', {}).get('source') == 'estimate':
            raise FootprintError('base_servo_estimated_footprint_requires_dry_run')
        return dry

    def _activate(self, action, args, generation):
        resume = action == 'resume'
        if self.owner or self.hardware_active or self.thread or self.subscription is not None:
            raise RuntimeError('pause_or_stop_base_servo_first')
        topic, dry = self.topic, self.dry_run
        if resume:
            if not self.running or not self.paused:
                raise RuntimeError('pause_active_servo_before_resume')
            self._dry_setting(dry)
            if _input_topic(args, self.topic) != self.topic or 'dry_run' in args:
                raise ValueError('resume_requires_unchanged_topic_and_settings')
        else:
            if self.running:
                raise RuntimeError('stop_before_servo_restart')
            topic = _input_topic(args, DEFAULT_TOPIC)
            dry = self._dry_setting(args.get('dry_run', self.dry_run))
        self.measured = None
        if not dry:
            with self.lock:
                if self.stopping or generation != self.generation:
                    raise RuntimeError('base_servo_activation_cancelled')
                self.gate.claim('cruzr_servo')
                self.owner = 'cruzr_servo'
                self._admitting = True
        try:
            if self.owner:
                self._admit(args)
                with self.lock:
                    if self.stopping or generation != self.generation:
                        raise RuntimeError('base_servo_activation_cancelled')
                    self._admitting = False
            from rclpy.node import Node
            from rclpy.qos import qos_profile_sensor_data
            from std_msgs.msg import String
            if self.node is None:
                node = Node('cruzr_base_servo', namespace=self.namespace, context=self.ros2.ctx_core)
                self.ros2.executor_core.add_node(node)
                self.node = node
            with self.lock:
                if self.stopping or generation != self.generation:
                    raise RuntimeError('base_servo_activation_cancelled')
                self._new_sink(resume=resume)
                sink = self.sink
                self.subscription = self.node.create_subscription(
                    String, topic, lambda message: self._receive(message, sink), qos_profile_sensor_data)
                self.topic, self.dry_run = topic, dry
                self.event = threading.Event()
                self.paused, self.running, self.error = False, True, None
                thread = threading.Thread(target=self._run, daemon=True)
                thread.start()
                self.thread = thread
        except Exception:
            self._halt(not resume, clear_error=False)
            raise
        return {'state':'ready','input_topic':self.topic,'dry_run':self.dry_run,
                'control_interface':copy.deepcopy(self.raw)}

    def _info(self):
        with self.lock:
            return copy.deepcopy({
                'state':'error' if self.error else 'idle' if not self.running else 'paused' if self.paused else 'ready',
                'error':self.error,'dry_run':self.dry_run,'input_topic':self.topic,
                'running':self.running, 'paused':self.running and self.paused,
                'received':self.received,'applied':self.applied,'rejected':self.rejected,'dropped':self.dropped,
                'accepted_drive_calls':self.accepted,'last_measured':self.measured,
                'last_drive':self.last_drive,
                'output':self.output,'owner':self.gate.owner,'hardware_active':self.hardware_active,
                'last':self.last,'control_interface':self.raw,'stop_confirmed':self.stop_confirmed and not self._admitting,
                'stop_basis':None if self._admitting else (self.stop_receipt or {}).get('stop_basis')})

    def cancel_write(self, servo_id, write_seq):
        """Invalidate a pending servo or explicit-move write. Still verify the brake separately."""
        # Never hold the subscription or control locks during the local RPC.
        if not self.cancel_worker:
            return
        try:
            reply = self.cancel_worker.call('chassis.cancel_pending',servo_id=servo_id,write_seq=write_seq)
            through = reply.get('cancelled_through')
            if type(through) is not int or through < write_seq:
                raise RuntimeError('pending_sequence_not_confirmed')
        except Exception as exc:
            # Cancellation never replaces the actual brake. Don't overwrite
            # a later session's telemetry with an old notification failure.
            with self.lock:
                if self.inflight == (servo_id,write_seq) and self.last_drive is not None:
                    self.last_drive['cancel_error'] = 'cancel_unconfirmed: '+str(exc)

    def dispatch(self, action, args, *, wait_for_admission=False):
        if action in ('info', 'read'):
            return self._info()
        halt = action in ('stop','pause')
        with self.lock:
            if self._reader_error:
                return {'state':'error','error':self._reader_error,'terminal_confirmed':False,
                        'physical_state':'unknown'}
            if self.transferring:
                if halt:
                    # The transfer is already braking. Invalidate its pending
                    # grant immediately without waiting on the lifecycle lock.
                    self.generation += 1
                return {'state':'error','error':'base_servo_handoff_pending',
                        'terminal_confirmed':False}
            if self._admitting and action in ('start', 'resume'):
                return {'state':'error','error':'base_servo_admission_pending',
                        'terminal_confirmed':False}
            if halt:
                # Neither a teardown waiting for admission nor a repeated
                # pause should erase the original activation's final error.
                clear_error = not self._admitting and (action == 'stop' or not self.paused)
                if action == 'stop':
                    # Only an explicit stop after a failed attempt permits retry.
                    self.brake_error = None
                self.paused = True
                self.event.set()
                self.generation += 1
                if self._admitting:
                    # No Drive or subscription exists yet. The activation
                    # still owns the gate until its outstanding RPC unwinds.
                    # Pause preserves a paused session on resume, but must
                    # never reopen one already invalidated by a stop.
                    if action == 'stop':
                        self.running = False
                    self.error = 'base_servo_admission_cancelling'
                    if not wait_for_admission:
                        return {'state':'error','error':self.error,'terminal_confirmed':False}
                self.stopping += 1
            generation = self.generation
            pending = self.inflight if halt else None
        if pending:
            self.cancel_write(*pending)
        with self.lifecycle:
            try:
                if halt:
                    return self._halt(action == 'stop', clear_error=clear_error)
                if action == 'config':
                    if 'confirm_motion' in args:
                        raise ValueError('confirm_motion_only_on_start_or_resume')
                    if 'dry_run' not in args:
                        return self._info()
                    self._dry_setting(args['dry_run'])
                    if self.running or self.owner or self.hardware_active:
                        if self.running and args['dry_run'] == self.dry_run:
                            # Core replays shared config before operator calls.
                            # Leave any failure in info until activation succeeds.
                            return {'state':'paused' if self.paused else 'ready','dry_run':self.dry_run}
                        raise ValueError('stop_before_servo_config')
                    self.dry_run = args['dry_run']
                    return {'state':'idle','dry_run':self.dry_run}
                if action not in ('start','resume'):
                    raise ValueError('unknown_base_servo_action')
                if self.stopping or generation != self.generation:
                    raise RuntimeError('base_servo_activation_cancelled')
                return self._activate(action, args, generation)
            except Exception as exc:
                with self.lock:
                    if action in ('start', 'resume'):
                        # Publish the final reason and end admission atomically.
                        self._admitting = False
                    if self._reader_error:
                        return {'state':'error','error':self._reader_error,'terminal_confirmed':False,
                                'physical_state':'unknown'}
                    # Keep the original brake fault until an explicit stop succeeds.
                    if halt or not (self.error and self.hardware_active and self.paused):
                        self.error = str(exc)
                return {'state':'error','error':str(exc),'terminal_confirmed':False}
            finally:
                if halt:
                    with self.lock:
                        self.stopping -= 1
                        self.generation += 1
