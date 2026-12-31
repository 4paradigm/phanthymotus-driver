"""优必选 Y1 的 Navi 连续速度卡。按已保存的画布策略申请底盘控制权。"""
from __future__ import annotations

import copy
import json
import re
import threading
import uuid

from common import odom
from device import WorkerClient
from telemetry import MS, ODOM_AGE_MS
from loco_receiver import ReceiverError, ServoReceiver
from loco_settings import GEAR_KEYS, configure, defaults, definition, descriptor
from loco_stream import NaviContract, VelocityStream, finite, latency_stats, monotonic_ms, wall_ms

OWNER = 'cruzr_servo'


def _log_stop(event):
    # One bounded record per actual Stop request, after the hardware call.
    # A broken log pipe must never turn a stop confirmation into a failure.
    try:
        print('[base_servo.stop]', json.dumps(event, separators=(',', ':'), allow_nan=False), flush=True)
    except (OSError, ValueError, TypeError):
        pass


def _json(message):
    try:
        if isinstance(message.data, str) and len(message.data) <= 65536:
            return json.loads(message.data)
    except (ValueError, RecursionError):
        pass
    return None


class BaseServoPlugin:
    # stop/pause must reach the generation fence even before start returns.
    MANAGES_CANVAS_LIFECYCLE = True

    def __init__(self, config, drive_config, namespace, ros2, worker, gate):
        self.worker = worker.with_timeout(1.) if isinstance(worker, WorkerClient) else worker
        self.gate = gate
        self.ros2, self.namespace = ros2, namespace
        self.drive, self.hz = drive_config, config.get('expected_hz', 10)
        self.settings = defaults(config, self.drive)
        self.raw = descriptor(self.settings, self.drive, self.hz)
        self.watchdog = self.drive.get('watchdog_ms', 100)
        if type(self.watchdog) is not int or not 20 <= self.watchdog <= 1000:
            raise ValueError('watchdog_ms_out_of_range')
        self.topic = ''
        self.canvas_instance = None
        self.odom_topic = f'/{namespace}/state/odom'
        self.lock = threading.RLock()
        self.lifecycle, self.io = threading.Lock(), threading.Lock()
        self.wake, self.cancel = threading.Event(), threading.Event()
        self.running = self.paused = self.active = False
        self.generation = self.stopping = 0
        self.error = self.config_error = None
        self.receiver = self.thread = self.stream = self.feedback = None
        self.feedback_deadline = 0.
        self.session = None
        self.seq = 0
        self.stop_confirmed = None
        self.mode_transition = None
        self.mode_recheck = None
        self.unpark_unconfirmed = False
        self.tuning = False
        self.navi = NaviContract(self.raw)
        self.gate.bind_servo(OWNER, self.pause_for_explicit_command)

    def pause_for_explicit_command(self, reason):
        """The gate reserves the next owner until this stop has been confirmed."""
        if self.unpark_unconfirmed:
            return False
        result = self.dispatch('pause', {'_handover_reason': reason})
        return result['state'] == 'paused' and result.get('terminal_confirmed') is True

    def get_tool(self):
        with self.lock:
            return definition(self.settings, self.drive, self.raw)

    def start(self):
        return {'state': 'idle'}

    def stop(self):
        return self.dispatch('stop', {})

    def _awaiting_confirmation(self):
        return (self.running and not self.paused and not self.active
                and not self.unpark_unconfirmed and not self.settings['dry_run'])

    def _info(self):
        with self.lock:
            stream = self.stream
            receiver = self.receiver
            waiting = self._awaiting_confirmation()
            armed = self.active and self.session is not None
            mode = ('故障，须检查停车结果' if self.error else '未启动' if not self.running
                    else '已暂停' if self.paused else '待确认，确认现场安全后执行 resume 申请实控'
                    if waiting else '实控' if armed else '空跑')
            feedback = self.feedback
            if feedback and (monotonic_ms() > self.feedback_deadline
                             or not odom.is_fresh(feedback, wall_ms(), ODOM_AGE_MS)):
                feedback = None
            limits = self.raw['limits']['upper']
            last = stream.last if stream else None
            summary = f"Y1 底盘连续速度控制 · {mode}。"
            if waiting and not self.settings['auto_arm_on_start']:
                summary += ('当前自动切换已关闭。stop 会清除本次自动切换许可，'
                            '再次自动切换需由 Core 在 start 前重新下发已保存的齿轮配置。')
            if self.unpark_unconfirmed:
                summary += '驻车切换尚未确认，保留控制权且不接收速度。核实现场安全后用 pause 或 stop 只读复核。'
            elif armed and self.mode_transition == 'parked_to_autonomous':
                summary += '已从驻车切换到自主模式。'
            if stream and not self.active:
                summary += '计数、最近指令、回执和延迟统计为上次会话记录。'
            if stream and self.active:
                counts = stream.counts
                x, y, *_, yaw = stream.output
                summary += (f"接收 {counts['received']} 帧，校验通过 {counts['validated']} 帧，"
                            f"底盘接受 {counts['applied']} 帧。"
                            f"输出 vx {x:.3f}、vy {y:.3f} m/s，wz {yaw:.3f} rad/s。")
                if stream.stop_reason:
                    summary += f"最近停车原因 {stream.stop_reason}。"
            if self.navi.restart_required:
                state = self.navi.status['state']
                if state == 'outside_limits':
                    violation = self.navi.last_violation
                    summary += (f"上游的 {violation['axis']} 请求 {violation['requested']:g}，"
                                f"超过本卡上限 ±{violation['limit']:g}，请按序号核对指令处理结果和底盘回执。")
                else:
                    fields = '、'.join(self.navi.status['fields'])
                    reason = '上游回传与本卡不一致' if state == 'mismatch' else '本卡控制接口已变化'
                    summary += f'{reason}（{fields}）。'
                summary += '请核对上游设置，已运行的 Navi 需重启以重新读取本卡配置。'
            if self.paused and stream and (stream.stop_reason or '').startswith('handover:'):
                summary += f'已为 {stream.stop_reason.split(":", 1)[1]} 暂停。'
            port = {'format': 'control/velocity'}
            if self.topic:
                port['topic'] = self.topic
            samples = {k: tuple(v) for k, v in stream.latencies.items()} if stream else {}
            result = copy.deepcopy({
                'navi_restart_required': self.navi.restart_required,
                'navi_contract': self.navi.status,
                'last_navi_limit_violation': self.navi.last_violation,
                'tuning': self.tuning,
                'state': ('error' if self.error else 'idle' if not self.running
                          else 'paused' if self.paused else 'ready'),
                'description': summary, 'input': self.topic, **self.settings,
                'vx_limit': limits[0], 'vy_limit': limits[1],
                'hardware_watchdog_ms': self.watchdog,
                'chassis_reserved': self.session is not None,
                'stream_scope': 'none' if stream is None else 'current' if self.active else 'history',
                'last': last,
                'lease_remaining_ms': max(0., stream.remaining()) if self.active and stream and stream.deadline else 0.,
                'input_queue': {
                    'pending': int(bool(stream and stream.pending)),
                    'coalesced': stream.counts['coalesced'] if stream else 0,
                    'last_wait_ms': last.get('wait_ms') if last else None,
                },
                'error': self.error, 'config_error': self.config_error,
                'armed': armed, 'awaiting_confirmation': waiting,
                'mode_transition': self.mode_transition,
                'mode_recheck': self.mode_recheck,
                'mode_check_required': self.unpark_unconfirmed,
                'control_interface': self.raw, 'input_topic': self.topic,
                'topic_in': [port],
                'owner': self.gate.owner, 'stop_confirmed': self.stop_confirmed,
                'stop_reason': stream.stop_reason if stream else None,
                'counts': dict(stream.counts) if stream else {},
                'stop_stats': stream.stop_stats() if stream else None,
                'receiver': receiver.status() if receiver else {'state': 'idle'},
                'last_command': stream.last if stream else None,
                'last_drive': stream.last_drive if stream else None,
                'output': stream.output if stream and self.active else None,
                'odom_topic': self.odom_topic, 'measured': feedback,
            })
        # 尺寸来源只保留在 Navi 读取的 footprint 协议中。
        result.pop('footprint_source', None)
        result['latency_stats'] = latency_stats(samples)
        return result

    def _receive(self, message, stream):
        when, stamp = monotonic_ms(), wall_ms()
        command = _json(message)
        with self.lock:
            if self.active and not self.tuning and not self.cancel.is_set() and stream is self.stream:
                stream.put(command, when, stamp)
                self.wake.set()

    def _odom(self, message, stream):
        sample = _json(message)
        received, now = wall_ms(), monotonic_ms()
        if (not isinstance(sample, dict) or sample.get('schema') != odom.SCHEMA or
                sample.get('frame') != odom.BODY_FRAME or
                not isinstance(sample.get('twist'), list) or len(sample['twist']) != 6 or
                not finite(sample.get('stamp_ms')) or not odom.is_fresh(sample, received, ODOM_AGE_MS)):
            return
        units = sample.get('units')
        if not isinstance(units, dict) or units.get('linear') != 'm/s' or units.get('angular') != 'rad/s':
            return
        values = {key: odom.axis(sample, key) for key in ('vx', 'vy', 'wz')}
        if not any(map(finite, values.values())):
            return
        vendor = sample.get('vendor') or {}
        if not isinstance(vendor, dict) or not isinstance(vendor.get('timing', {}), dict):
            return
        timing = vendor.get('timing', {})
        mapping = timing.get('clock_mapping')
        # Preserve the unused portion of the 500 ms window across clock steps.
        # receipt_monotonic_s is only comparable within the same Jetson boot and time namespace.
        deadline = now + ODOM_AGE_MS - (received - sample['stamp_ms'])
        first = timing.get('receipt_monotonic_s')
        if first is not None:
            receipt = timing.get('receipt_stamp_ns')
            if receipt is not None and (type(receipt) is not int or receipt <= 0):
                return
            spent = max(0, receipt // MS - sample['stamp_ms']) if receipt else 0
            if not finite(first) or not 0 <= now - first * 1000 <= ODOM_AGE_MS - spent:
                return
            deadline = min(deadline, first * 1000 + ODOM_AGE_MS - spent)
        with self.lock:
            # A backwards wall-clock correction must not block subsequent
            # reader samples. Legacy publishers only have the wall stamp.
            previous = self.feedback or {}
            previous_first = previous.get('reader_monotonic_s')
            newer = (first > previous_first if first is not None and previous_first is not None
                     else not previous or sample['stamp_ms'] > previous['stamp_ms'])
            if self.active and stream is self.stream and newer:
                self.feedback_deadline = deadline
                self.feedback = {
                    'stamp_ms': sample['stamp_ms'], 'received_ms': received,
                    'stamp_source': vendor.get('stamp_source', 'unknown'),
                    'source_stamp_ns': timing.get('source_stamp_ns'),
                    'reader_receipt_ns': timing.get('receipt_stamp_ns'),
                    'reader_monotonic_s': first,
                    'clock_verified': isinstance(mapping, dict) and mapping.get('verified') is True,
                    'units': {'linear': 'm/s', 'angular': 'rad/s'},
                    **{k: v if finite(v) else None for k, v in values.items()},
                }

    def _subscribe(self, stream):
        self.receiver = ServoReceiver(self.wake)
        self.receiver.start(self.ros2.ctx_core, self.namespace, (
            (self.topic, lambda msg: self._receive(msg, stream)),
            (self.odom_topic, lambda msg: self._odom(msg, stream)),
        ))
        self.receiver.check()

    def _check_resume(self, args):
        if self.settings.keys() & args.keys():
            raise ValueError('resume 不接受配置参数，请使用左侧 base_servo 齿轮')
        if 'input_topic' in args and args['input_topic'] != self.topic:
            raise ValueError('base_servo_resume_topic_mismatch')
        if self.settings['dry_run']:
            return
        if 'instance_id' in args and self.canvas_instance and args['instance_id'] != self.canvas_instance:
            raise ValueError('base_servo_resume_instance_mismatch')
        # 单实例画布在 start 传卡片 ID，点击执行时只自动带入连线话题。
        # 旧客户端明确拒绝时不可回退到画布路径。
        wired_resume = self.canvas_instance is not None and args.get('input_topic') == self.topic
        if args.get('confirm_motion', wired_resume) is not True:
            raise ValueError('wired canvas resume or confirm_motion=true required')

    def _admit(self):
        session = self.session
        result = self.worker.call('chassis.servo_admit', confirm_motion=True,
                                  servo_session=session, prepare_parked=True)
        if result.get('servo_session') != session:
            raise RuntimeError('base_servo_admission_or_session_not_confirmed')
        parked = result.get('parked') is True and result.get('admitted') is False
        if parked:
            with self.lock:
                if self.cancel.is_set() or self.gate.owner != OWNER:
                    raise RuntimeError('base_servo_start_cancelled')
                self.unpark_unconfirmed = True
                self.mode_transition = 'pending'
                # A previous pause cannot confirm the outcome of this new request.
                self.stop_confirmed = None
            result = self.worker.call('chassis.servo_unpark', confirm_motion=True,
                                      servo_session=session, watchdog_ms=min(self.watchdog, 100))
        if (result.get('admitted') is not True or result.get('servo_session') != session
                or (parked and result.get('mode_switched') is not True)):
            raise RuntimeError('base_servo_admission_or_session_not_confirmed')
        with self.lock:
            self.unpark_unconfirmed = False
            self.mode_transition = 'parked_to_autonomous' if parked else 'already_autonomous'
            if self.cancel.is_set():
                raise RuntimeError('base_servo_start_cancelled')

    def _activate(self, *, resume_args=None, canvas_start=False):
        if resume_args is not None:
            self._check_resume(resume_args)
        if not self.settings['dry_run']:
            if resume_args is None and not (canvas_start and self.canvas_instance
                                            and self.settings['auto_arm_on_start']):
                raise ValueError('base_servo_explicit_resume_required')
            self.gate.claim(OWNER)
            self.session, self.seq = uuid.uuid4().hex, 0
        try:
            self.mode_transition = None
            self.mode_recheck = None
            if self.session:
                self._admit()
            stream = VelocityStream(self.raw, self.settings, self.navi)
            self._subscribe(stream)
            with self.lock:
                if self.cancel.is_set():
                    raise RuntimeError('base_servo_start_cancelled')
                self.stream, self.feedback, self.error = stream, None, None
                self.navi.new_stream()
                self.stop_confirmed = None
                self.active, self.paused = True, False
                self.generation += 1
                self.thread = threading.Thread(target=self._run, name='y1-loco-servo', daemon=True)
                self.thread.start()
        except Exception as exc:
            self.active = False
            self.thread = None
            if self.unpark_unconfirmed:
                # A missing worker reply doesn't cancel a hardware write.
                # Retain the gate until an explicit pause/stop checks status.
                self.mode_transition = 'unconfirmed'
                self.error = f'{exc}；模式未确认，核实底盘状态后执行 pause 或 stop'
                raise RuntimeError(self.error) from exc
            self._release()
            if self.mode_transition == 'parked_to_autonomous':
                raise RuntimeError(f'{exc}。底盘已切换自主模式，速度流未启动，请核实现场状态') from exc
            raise

    def _release(self):
        if self.receiver:
            self.receiver.close()
            self.receiver = None
        if self.session:
            self.gate.release(OWNER)
            self.session = None

    def _write(self, method, **params):
        # Stop 和 Drive 共享序号。超时的旧请求在 worker 中也不能跨越后续停车。
        if not self.session or self.gate.owner != OWNER:
            raise RuntimeError('base_servo_ownership_changed')
        self.seq += 1
        return self.worker.call(method, servo_session=self.session, servo_seq=self.seq, **params)

    def _brake(self):
        # 调用者持有 io。准备阶段只发过全零请求，失败时只读核对，不自动驻车或重发。
        if self.unpark_unconfirmed:
            result = self.worker.call('chassis.servo_reconcile', servo_session=self.session)
            if result.get('stationary') is not True or result.get('servo_session') != self.session:
                raise RuntimeError('base_servo_mode_recheck_failed')
            with self.lock:
                self.mode_recheck = {'mode': result['chassis']['mode'], 'attempts': result.get('attempts', 1)}
                self.unpark_unconfirmed = False
                self.mode_transition = 'stationary_rechecked'
                self.stop_confirmed = True
        with self.lock:
            if self.stop_confirmed is not False:
                if self.stream:
                    self.stream.brake = False
                return
            event = self.stream.record_stop_request()
        try:
            result = self._write('chassis.stop', if_driver_owned=True)
            if result.get('accepted') is not True or self.worker.call('chassis.status').get('moving') is not False:
                raise RuntimeError('base_servo_physical_stop_unconfirmed')
            with self.lock:
                self.stop_confirmed = True
                self.stream.record_stop_confirmation(result.get('not_driver_owned') is True)
                self.stream.brake = False
        finally:
            _log_stop(event)

    def _drive_once(self, stream, values, expiry, fresh):
        with self.lock:
            sent, stamp = monotonic_ms(), wall_ms()
            if not self.active or self.tuning or stream.brake or self.cancel.is_set():
                return
            if self.receiver:
                self.receiver.check()
            if min(expiry - stamp, stream.remaining()) < 20:
                stream.counts['expired'] += 1
                stream.hold('insufficient_watchdog_budget')
                return
            self.stop_confirmed = False
            stream.counts['drive_calls'] += 1
            if stream.last_drive_at is not None:
                stream.latencies['drive_interval_ms'].append(sent - stream.last_drive_at)
            stream.last_drive_at = sent
            if fresh:
                stream.last_fresh_send = sent
            stream.next_send = sent + 1000 / stream.rate['max_hz']
            stream.hardware_deadline = sent + self.watchdog
            stream.refresh_at = sent + self.watchdog / 2 if stream.remaining() > self.watchdog else stream.deadline
            record = {'values': list(values), 'stamp_ms': stamp, 'refresh': not fresh,
                      'seq': stream.command_seq, 'expires_wall_ms': expiry, 'accepted': None}
            stream.last_drive = record
        try:
            result = self._write('chassis.drive', vx=values[0], vy=values[1], wz=values[5],
                                 watchdog_ms=self.watchdog, expires_wall_ms=expiry)
        except Exception as exc:
            with self.lock:
                record['reason'] = str(exc)
                stream.counts['rpc_errors'] += 1
            raise
        finally:
            with self.lock:
                record.update(rpc_ms=round(monotonic_ms() - sent, 3), returned_ms=wall_ms())
                stream.latencies['rpc_ms'].append(record['rpc_ms'])
        with self.lock:
            record['accepted'] = result.get('accepted') is True
            if record['accepted']:
                record['watchdog_ms'] = result.get('watchdog_ms')
                stream.counts['accepted'] += 1
                stream.counts['applied'] += int(fresh)
                stream.expire()
            elif result.get('expired') is True:
                stream.counts['expired'] += 1
                record['reason'] = 'backend_expired'
                stream.hold('backend_expired')
            else:
                stream.counts['refused'] += 1
                record['reason'] = result.get('reason') or 'backend_refused'
                raise RuntimeError(record['reason'])

    def _tick(self):
        with self.io:
            with self.lock:
                if not self.active or self.tuning or self.cancel.is_set():
                    return
                if self.receiver:
                    self.receiver.check()
                stream = self.stream
                command = stream.advance()
            if command:
                self._drive_once(stream, *command)
            if stream.brake:
                self._brake()

    def _run(self):
        try:
            while not self.cancel.is_set():
                self.wake.wait(.01)
                self.wake.clear()
                self._tick()
        except Exception as exc:
            with self.lock:
                self.active, self.paused = False, True
                self.error = str(exc)
                self.stream.pending = None
                self.stream.hold('receiver_error' if isinstance(exc, ReceiverError) else 'rpc_error')
            try:
                with self.io:
                    self._brake()
            except Exception as stop_error:
                with self.lock:
                    self.error += '; ' + str(stop_error)

    def _halt(self, stop, handover=None):
        with self.lock:
            self.active, self.paused = False, not stop and self.running
            if stop:
                self.running = False
                self.canvas_instance = None
                self.topic = ''
                # Core replays the saved gear before each new start. Do not
                # let a project missing this setting inherit the last opt-in.
                self.settings = {**self.settings, 'auto_arm_on_start': False}
            if self.stream:
                self.stream.pending = None
                self.stream.hold('stop' if stop else f'handover:{handover}' if handover else 'pause')
            self.cancel.set()
            self.wake.set()
        if not self.io.acquire(timeout=.15):
            raise RuntimeError('base_servo_io_busy_stop_unconfirmed')
        try:
            self._brake()
        finally:
            self.io.release()
        if self.thread:
            self.thread.join(timeout=.2)
            if self.thread.is_alive():
                raise RuntimeError('base_servo_thread_stop_unconfirmed')
            self.thread = None
        self._release()
        self.error = None
        return {'state': 'paused' if self.paused else 'idle', 'terminal_confirmed': True}

    def _requires_pause(self, candidate, raw):
        if candidate['dry_run'] != self.settings['dry_run']:
            return True
        if not self.session:
            return False
        # 实控下提速或增大加速度均须重新确认，包括 fast 换到 normal。
        old, new = self.raw['limits'], raw['limits']
        return (self.settings['rotate_only'] and not candidate['rotate_only']
                or any(b > a for key in ('upper', 'max_delta_per_step')
                       for a, b in zip(old[key], new[key]))
                or self.raw.get('footprint') != raw.get('footprint')
                or any(old.get(k) != new.get(k) for k in ('min_magnitude', 'min_magnitude_moving')))

    def _tune_active(self, candidate, raw):
        # lifecycle 串行化动作。阻断旧帧与刷新后再等在途 Drive，等待时不持有状态锁。
        with self.lock:
            if not self.active or self.cancel.is_set():
                raise RuntimeError('base_servo_config_cancelled')
            self.tuning = True
            self.stream.pending = None
            self.stream.hold('config_changed')
        try:
            if not self.io.acquire(timeout=.15):
                raise RuntimeError('base_servo_io_busy_stop_unconfirmed')
            try:
                self._brake()
                with self.lock:
                    if not self.active or self.cancel.is_set():
                        raise RuntimeError('base_servo_config_cancelled')
                    self.stream.reconfigure(raw, candidate)
                    self.settings, self.raw = candidate, raw
            finally:
                self.io.release()
        except Exception:
            # 恢复接收之前锁住所有写入路径，不能在停车失败和外层清理之间漏发。
            self.cancel.set()
            raise
        finally:
            with self.lock:
                self.tuning = False

    def _configure(self, args):
        try:
            candidate = configure(self.settings, args, self.drive)
            raw = descriptor(candidate, self.drive, self.hz)
        except ValueError as exc:
            self.config_error = str(exc)
            raise
        # Core 会在 pause/resume 等动作前重放共享配置。相同配置不停车、不重置序号。
        changed = candidate != self.settings
        if changed:
            with self.lock:
                active = self.active
                if not active and (self.session or self.thread or self.receiver):
                    raise RuntimeError('pause_or_stop_base_servo_first')
                # 只允许待确认且尚未申请底盘的实例直接开始空跑。
                start_dry = (candidate['dry_run'] and self._awaiting_confirmation()
                             and not self.error and not self.stopping and not self.cancel.is_set())
            try:
                if active and not self._requires_pause(candidate, raw):
                    self._tune_active(candidate, raw)
                else:
                    if active:
                        self._halt(False)
                    with self.lock:
                        self.settings, self.raw = candidate, raw
                        self.navi.update(raw)
                    if start_dry:
                        self._activate()
            except Exception as exc:
                # 停车失败保留旧配置和底盘所有权。明确重试 pause/stop 才能交权。
                with self.lock:
                    self.active, self.paused = False, True
                    self.cancel.set()
                    self.wake.set()
                    self.error = str(exc)
                raise
        self.config_error = None
        state = self._info()
        return {'ok': True, 'state': state['state'], 'changed': changed,
                'armed': state['armed'], 'navi_restart_required': state['navi_restart_required'],
                'navi_contract': state['navi_contract'],
                'control_interface': state['control_interface'],
                **{key: state[key] for key in GEAR_KEYS}}

    def _start_canvas(self, args):
        if self.running:
            raise RuntimeError('base_servo_already_started')
        topics = args.get('input_topics', [])
        if not isinstance(topics, list) or len(topics) > 1:
            raise ValueError('one_absolute_input_topic_required')
        topic = args.get('input_topic', topics[0] if topics else None)
        if topic is None or (isinstance(topic, str) and not topic.strip()):
            raise ValueError('input_topic is required; connect a control/velocity source')
        if (not isinstance(topic, str) or not re.fullmatch(r'(/[A-Za-z_]\w*)+', topic, re.ASCII)
                or (topics and topic != topics[0])):
            raise ValueError('one_absolute_input_topic_required')
        # Never ignore an inline dry_run=True and then arm using the saved real-control profile.
        if self.settings.keys() & args.keys():
            raise ValueError('start 不接受配置参数，请先在左侧 base_servo 齿轮保存或单独调用 config')
        instance = args.get('instance_id')
        self.canvas_instance = instance if isinstance(instance, str) and instance.strip() else None
        self.topic, self.running, self.paused = topic, True, False
        self.mode_transition = self.mode_recheck = None
        self.stream = self.feedback = self.stop_confirmed = None
        # Saved opt-in also applies to Core project restores. Canvas metadata cannot attest a click.
        auto = (self.settings['auto_arm_on_start'] and self.canvas_instance is not None
                and args.get('confirm_motion', True) is True)
        if self.settings['dry_run'] or auto:
            try:
                self._activate(canvas_start=True)
            except Exception:
                # Keep an uncertain mode change reachable by pause/stop. A clean
                # denial must allow a subsequent deliberate project start.
                if not self.session and not self.receiver:
                    self.running = False
                    self.canvas_instance = None
                    self.topic = ''
                raise

    def _end_idle_session(self, args, generation):
        # Navi.stop_navigation cancels a target, without a separate pause on
        # the velocity topic. Never infer that action from a zero or a timeout.
        self._check_resume(args)
        with self.lock:
            if self.stopping or generation != self.generation:
                raise RuntimeError('base_servo_start_cancelled')
            stream = self.stream
            if (not self.active or self.cancel.is_set() or self.error or not self.canvas_instance
                    or args.get('input_topic') != self.topic or stream.pending or stream.deadline
                    or stream.brake or any(stream.output) or self.stop_confirmed is False):
                raise RuntimeError('pause_or_stop_base_servo_first')
            if not stream.can_restart():
                raise RuntimeError('base_servo_wait_for_navigation_stop')
            self.receiver.check()
            # Prevent a callback or Drive between the idle check and teardown.
            self.cancel.set()
        try:
            self._halt(False)
        except Exception as exc:
            self.error = str(exc)
            raise

    def dispatch(self, action, args):
        if action in ('info', 'read'):
            return self._info()
        halting = action in ('pause', 'stop')
        with self.lock:
            # 取消在途准入和已排队的恢复请求，避免旧确认跨过 pause/stop。
            if halting:
                self.stopping += 1
                self.generation += 1
                self.cancel.set()
                self.wake.set()
            generation = self.generation
        with self.lifecycle:
            try:
                if halting:
                    return self._halt(action == 'stop', args.get('_handover_reason'))
                if action == 'config':
                    if args.get('auto_arm_on_start') is True and (self.stopping or generation != self.generation):
                        raise RuntimeError('base_servo_config_cancelled')
                    result = self._configure(args)
                    if result['changed']:
                        # 排队中的旧 resume 不能替操作者确认刚变更的运动范围。
                        with self.lock:
                            self.generation += 1
                    return result
                if self.config_error:
                    raise ValueError(self.config_error)
                if action == 'resume' and self.active:
                    self._end_idle_session(args, generation)
                if self.session or self.thread or self.receiver:
                    raise RuntimeError('pause_or_stop_base_servo_first')
                with self.lock:
                    if self.stopping or generation != self.generation:
                        raise RuntimeError('base_servo_start_cancelled')
                    self.cancel.clear()
                if action == 'start':
                    self._start_canvas(args)
                elif action == 'resume':
                    if not self.running:
                        raise RuntimeError('start_base_servo_before_resume')
                    self._activate(resume_args=args)
                else:
                    raise ValueError('unknown_base_servo_action')
                return self._info()
            except Exception as exc:
                if halting:
                    self.error = str(exc)
                return {'state': 'error', 'error': str(exc), 'terminal_confirmed': False}
            finally:
                if halting:
                    with self.lock:
                        self.stopping -= 1
                        self.generation += 1
