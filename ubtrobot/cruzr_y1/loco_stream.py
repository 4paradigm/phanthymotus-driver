"""Y1 速度流校验与整形。由卡片持锁调用，所有方法均不访问硬件。"""
from __future__ import annotations

import math
import time
from collections import Counter, deque
from dataclasses import replace

from common.control import ControlSink
from loco_settings import step_limits

ZERO = (0.,) * 6
LATENCY_WINDOW = 512


def latency_stats(samples):
    """只对 info 拷出的样本排序。分位数采用最近秩，保留观测超时等长尾。"""
    stats = {'window_size': LATENCY_WINDOW}
    for name, values in samples.items():
        ordered = sorted(values)
        n = len(ordered)
        stats[name] = {'count': n, 'max': round(ordered[-1], 3) if n else None}
        for p in (50, 95, 99):
            stats[name][f'p{p}'] = round(ordered[math.ceil(n * p / 100) - 1], 3) if n else None
    return stats


def monotonic_ms():
    return time.monotonic() * 1000


def wall_ms():
    return time.time() * 1000


def finite(value):
    try:
        return type(value) in (int, float) and math.isfinite(value)
    except OverflowError:
        return False


def _event_seq(seq):
    # 诊断窗口只保留常规序号，避免异常长整数放大每一次 info 响应。
    return seq if type(seq) is int and seq.bit_length() <= 64 else None


def _scale(x, y, limit):
    norm = math.hypot(x, y)
    if norm > limit:
        return x * (limit / norm), y * (limit / norm)
    return x, y


def _fit_translation(values, previous, limit):
    """不同轴的标定步长可能让换向中间点越过合速边界，只收回增长的那一轴。"""
    x, y = values[:2]
    if math.hypot(x, y) <= limit:
        return values
    if abs(x) <= abs(previous[0]):
        y = math.copysign(math.sqrt(max(0., limit ** 2 - x ** 2)), y)
    elif abs(y) <= abs(previous[1]):
        x = math.copysign(math.sqrt(max(0., limit ** 2 - y ** 2)), x)
    else:
        # 两轴都增长时，目标已按方向缩放，仅可能有浮点舍入误差。
        x, y = _scale(x, y, limit)
    return (x, y) + values[2:]


class NaviContract:
    """比对上游周期回传的下游声明。保留 Navi 诊断字段名，不依赖发布者名称。"""

    def __init__(self, raw):
        self.raw = raw
        self.status = {'state': 'unknown'}
        self.last_violation = None
        self.violation_at = -math.inf

    @property
    def restart_required(self):
        return self.status['state'] in ('changed', 'mismatch', 'outside_limits')

    def _diff(self, other):
        # 比较原始声明，不能拿每次限步时动态重配的 sink 做基准。
        fields = ('control_interface', 'mode', 'dof', 'frame', 'units', 'joint_names',
                  'dry_run', 'rotate_only', 'limits', 'rate', 'footprint')
        return [k for k in fields if self.raw.get(k) != other.get(k)
                or (k in ('dry_run', 'rotate_only') and type(other.get(k)) is not bool)]

    def update(self, raw):
        diff = self._diff(raw)
        if diff:
            self.status = {'state': 'changed', 'fields': diff}
        self.raw = raw

    def new_stream(self):
        # 恢复订阅不代表上游已经重读了配置。
        if not self.restart_required:
            self.status = {'state': 'unknown'}

    def observe(self, command, received, stamp, *, requested=None):
        # 原始请求在合速缩放和排队前采样，此时还未经过 sink 校验。
        source = command.get('source')
        if (not isinstance(source, str) or not source
                or command.get('schema') != self.raw['control_interface']
                or command.get('mode') != self.raw['mode'] or command.get('dof') != self.raw['dof']):
            return
        seq = command.get('seq')
        info = {'seq': seq if type(seq) is int else None, 'received_ms': stamp}
        echo = command.get('control_interface')
        if requested is not None:
            # 只记录请求与本车声明的偏差。是否执行由 ControlSink.submit 决定。
            for axis, value, limit in zip(self.raw['joint_names'], requested, self.raw['limits']['upper']):
                if abs(value) > limit:
                    self.violation_at = received
                    self.last_violation = {**info, 'axis': axis, 'requested': value, 'limit': limit}
                    self.status = {'state': 'outside_limits', 'source': source, **info}
                    if isinstance(echo, dict):
                        self.status['fields'] = self._diff(echo)
                    break
        elif isinstance(echo, dict) and received > self.violation_at:
            # 只允许已校验、未过期的新帧消除告警，不能被越界前已入队的帧清除。
            diff = self._diff(echo)
            if not diff and self.restart_required and self.status.get('source', source) != source:
                return  # 其他发布者的匹配回显不能证明原发布者已重读配置。
            self.status = {'state': 'mismatch' if diff else 'echo_matched',
                           'source': source, 'fields': diff, **info}


class VelocityStream:
    """每次启动或恢复都创建新实例，不让上次会话的回调污染新队列。"""

    def __init__(self, raw, settings, navi=None):
        self.navi = navi if navi is not None else NaviContract(raw)
        self.settings = settings
        self.limits = raw['limits']['upper']
        self.rate = raw['rate']
        self.period = 1000 / self.rate['expected_hz']
        self.counts = Counter(received=0, validated=0, rejected=0, coalesced=0,
                              dry_run_frames=0, drive_calls=0, accepted=0, applied=0,
                              expired=0, refused=0, rpc_errors=0, stop_calls=0)
        self.pending = self.last = self.last_drive = None
        self.latencies = {name: deque(maxlen=LATENCY_WINDOW) for name in (
            'receive_age_ms', 'wait_ms', 'observation_age_ms', 'validated_interval_ms',
            'drive_interval_ms', 'rpc_ms')}
        self.last_validated_at = self.last_drive_at = None
        self.last_fresh_send = -math.inf
        self._zero_stamps = deque(maxlen=2)
        self._zero_owner = None
        self._restart_probe = None
        self.settings_barrier = None
        self._expired_stop_at = -math.inf
        self._expired_stop_seq = {}
        self.stop_reason = None
        self._stop_category = 'unknown'
        self._hold_counts, self._stop_requests, self._stop_confirmations = Counter(), Counter(), Counter()
        self._recent_stops = deque(maxlen=8)
        self._stop_frame = None
        self.brake = False
        self.output = ZERO
        self.deadline = self.expires_wall = self.refresh_at = self.hardware_deadline = 0
        self.command_seq = None
        self.last_step = self.next_send = -math.inf
        self.sink = ControlSink(
            raw, lambda values, gripper: None, hold_on_command_expiry=True,
            clock=monotonic_ms, wall_clock=wall_ms, max_ttl_ms=self.rate['max_command_ttl_ms'],
            require_observation=True, future_tolerance_ms=50,
            require_live_lease=True, min_stamp_ms=wall_ms(),
        )
        self.sink.rebase(ZERO)

    def reconfigure(self, raw, settings):
        """停车后更新限幅。保留同一会话的来源仲裁和各来源最后序号。"""
        self.sink.reconfigure(raw)
        self.settings, self.limits = settings, raw['limits']['upper']
        self.navi.update(raw)
        self.settings_barrier = (monotonic_ms(), wall_ms())
        self.pending = None
        self.last = None

    def hold(self, reason, *, category=None):
        self.stop_reason = reason
        # 交接方可能由调用者提供，只按固定的动作分类做统计。
        self._stop_category = category or reason.partition(':')[0]
        self._hold_counts[self._stop_category] += 1
        self.brake = True
        self._restart_probe = None
        self.last_fresh_send = -math.inf
        self.last_step = -math.inf
        self.last_drive_at = None
        self.deadline = self.expires_wall = self.hardware_deadline = 0
        self.output = ZERO
        self.sink.rebase(ZERO)

    def record_stop_request(self):
        """在 chassis.stop 前记录本次请求。保持零速的重复帧只增加 hold 计数。"""
        self.counts['stop_calls'] += 1
        reason = self._stop_category
        self._stop_requests[reason] += 1
        frame, drive = self._stop_frame or {}, self.last_drive or {}
        now = wall_ms()
        self._recent_stops.append({
            'stamp_ms': round(now, 3), 'reason': reason, 'confirmed': False,
            'seq': _event_seq(frame.get('seq')), 'ttl_ms': frame.get('ttl_ms'), 'wait_ms': frame.get('wait_ms'),
            'command_age_ms': round(now - frame['stamp_ms'], 3) if 'stamp_ms' in frame else None,
            'observation_age_ms': round(now - frame['obs_stamp_ms'], 3) if 'obs_stamp_ms' in frame else None,
            'drive_seq': _event_seq(drive.get('seq')), 'drive_rpc_ms': drive.get('rpc_ms'),
        })
        return self._recent_stops[-1]

    def record_stop_confirmation(self, already_idle):
        # Stop 由卡片的 io 锁串行化。等待 RPC 时 stop_reason 可能已被下一帧覆盖。
        request = self._recent_stops[-1]
        request.update(confirmed=True, already_idle=already_idle)
        self._stop_confirmations[request['reason']] += 1

    def stop_stats(self):
        return {'holds_by_reason': dict(self._hold_counts),
                'requests_by_reason': dict(self._stop_requests),
                'confirmed_by_reason': dict(self._stop_confirmations),
                'recent': list(self._recent_stops)}

    def reject(self, reason):
        self._restart_probe = None
        self.counts['rejected'] += 1
        self.last = {'verdict': 'rejected', 'reason': reason}

    def put(self, command, received, stamp):
        self.counts['received'] += 1
        if not isinstance(command, dict):
            return self.reject('invalid_json_object')
        values = command.get('values')
        if not isinstance(values, list) or len(values) != 6 or not all(map(finite, values)):
            return self.reject('six_finite_values_required')
        if any(values[2:5]) or command.get('gripper') is not None:
            return self.reject('unsupported_axis')
        interface = command.get('control_interface', {})
        if (command.get('frame', 'base_link') != 'base_link' or not isinstance(interface, dict)
                or interface.get('frame', 'base_link') != 'base_link'):
            return self.reject('base_link_required')
        if any(values):
            source, seq = command.get('source'), command.get('seq')
            if (received < self._expired_stop_at or
                    (isinstance(source, str) and type(seq) is int
                     and seq <= self._expired_stop_seq.get(source, -math.inf))):
                return self.reject('before_expired_zero')
        if self.settings_barrier and any(values):
            changed_at, changed_wall = self.settings_barrier
            sent = command.get('stamp_ms')
            if received < changed_at or not finite(sent) or sent <= changed_wall:
                return self.reject('before_base_servo_config')
        x, y, _, _, _, yaw = values
        if self.settings['rotate_only']:
            x = y = 0.
        elif not self.limits[1]:
            y = 0.
        self.navi.observe(command, received, stamp, requested=(x, y, 0., 0., 0., yaw))
        x, y = _scale(x, y, self.limits[0])
        entry = (command, received, stamp, [x, y, 0., 0., 0., yaw])
        # 有效零速不排队。过期的显式停车只触发本地保护，不赋予过期指令控制权。
        if not (x or y or yaw):
            if self._submit(*entry):
                self.pending = None
            return
        if self.pending is not None:
            previous = self.pending[0]
            if (previous.get('source') == command.get('source')
                    and type(previous.get('seq')) is int and type(command.get('seq')) is int
                    and command['seq'] <= previous['seq']):
                return self.reject('out_of_order_pending_seq')
            self.counts['coalesced'] += 1
        self.pending = entry

    def _step_budget(self, target, dt, now):
        # ControlSink 按每帧、每轴限步。Y1 按实际间隔把合加速度分配给两个平移轴。
        dx = target[0] - self.output[0] if target[0] else 0.
        dy = target[1] - self.output[1] if target[1] else 0.
        steps = step_limits(self.settings, 1000 / dt, dx, dy)
        elapsed = now - self.last_fresh_send
        if elapsed >= dt:
            return steps
        # 上一帧可能在队列里等过。只收紧加速，不能让减速更慢。
        # 换向仍可按原预算降到零，跨过零点的增量受发送间隔约束。
        fast = step_limits(self.settings, 1000 / elapsed, dx, dy)
        return tuple(min(full, max(abs(old), short)) if old * want < 0 else
                     short if abs(want) > abs(old) else full
                     for old, want, full, short in zip(self.output, target, steps, fast))

    def _wait_for_restart(self, command, received, now, wall):
        # 持续停车后，孤立的一帧非零会造成短促起步。只留校验信息，不缓存速度。
        if len(self._zero_stamps) < 2:
            return False
        after_stop = min(command['stamp_ms'], command['obs_stamp_ms']) > max(self._zero_stamps)
        previous, self._restart_probe = self._restart_probe, None
        # 已通过 sink 仲裁。仅在原来源仍持有通道时保留更高优先级的换源接管。
        # 同源提权、过期换源或旧观测都不能跳过双帧保护。优先级不证明人工授权。
        if self._zero_owner is not None and command['source'] != self._zero_owner[0]:
            _, priority, stopped_at = self._zero_owner
            self._zero_owner = None
            if (after_stop and now - stopped_at <= self.rate['watchdog_ms']
                    and int(command.get('priority', 0)) > priority):
                return False
        if after_stop and previous is not None:
            source, seq, sent, observed, receipt, deadline, expires = previous
            if (source == command['source'] and command['seq'] == seq + 1
                    and command['stamp_ms'] > sent and received > receipt
                    and command['obs_stamp_ms'] > observed
                    and now < deadline and wall < expires):
                return False
        if after_stop:
            self._restart_probe = (command['source'], command['seq'], command['stamp_ms'],
                                   command['obs_stamp_ms'], received, self.deadline, self.expires_wall)
        self.deadline = self.expires_wall = 0
        self.output = ZERO
        self.sink.rebase(ZERO)
        self.counts['restart_wait_frames'] += 1
        self.last.update(reason='awaiting_navi_restart', limited=list(ZERO), remaining_ms=0)
        return True

    def _submit(self, command, received, stamp, target):
        now, wall = monotonic_ms(), wall_ms()
        # 只调整 sink 的步长预算，不在卡内另做爬坡。显式零轴不占用另一轴的增量。
        if any(target):
            dt = min(self.period, received - self.last_step)
            if dt <= 0:
                return self.reject('non_increasing_receive_time')
            if now <= self.last_fresh_send:
                return self.reject('non_increasing_send_time')
            steps = self._step_budget(target, dt, now)
            current = self.sink.descriptor
            if steps != current.max_delta_per_step:
                self.sink.reconfigure(replace(current, max_delta_per_step=steps))
        try:
            result = self.sink.submit(dict(command, values=target))
        except (ValueError, OverflowError, TypeError):
            return self.reject('invalid_control_fields')
        self.last = {'verdict': result.verdict.value, 'reason': result.reason,
                     'requested': command['values'], 'received_ms': stamp,
                     'wait_ms': round(now - received, 3), 'processed_ms': wall}
        if isinstance(command.get('source'), str):
            self.last['source'] = command['source']
        for name in ('stamp_ms', 'obs_stamp_ms', 'ttl_ms', 'seq'):
            if finite(command.get(name)):
                self.last[name] = command[name]
        if finite(command.get('stamp_ms')):
            self.last['receive_age_ms'] = stamp - command['stamp_ms']
        if finite(command.get('obs_stamp_ms')):
            self.last['observation_age_ms'] = wall - command['obs_stamp_ms']
        # 包含被 sink 拒绝的过期帧。仅凭通过校验的帧会低估上游延迟。
        for name in ('receive_age_ms', 'wait_ms', 'observation_age_ms'):
            value = self.last.get(name)
            if finite(value):
                self.latencies[name].append(value)
        if not result.applied:
            self._restart_probe = None
            self.counts['rejected'] += 1
            if result.verdict.value == 'dropped' and result.reason.startswith(('expired:', 'observation ')):
                self.counts['expired'] += 1
                if not any(command['values']):
                    self._hold_on_expired_zero(command, received)
            return False
        self.counts['validated'] += 1
        self.command_seq = command['seq']
        # 后续被拒绝的帧可以改写 last，但不能成为当前租约到期的归因依据。
        self._stop_frame = self.last
        if self.last_validated_at is not None:
            self.latencies['validated_interval_ms'].append(now - self.last_validated_at)
        self.last_validated_at = now
        self.output = _fit_translation(result.values, self.output, self.limits[0])
        if self.output != result.values:
            # 换向时逐轴限步仍可能超过平移合速。下一拍必须从修正后的输出限步。
            self.sink.rebase(self.output)
        self.last['step_clamped'] = result.verdict.value == 'clamped'
        self.last['vector_scaled'] = self.output != result.values or (
            not self.settings['rotate_only'] and self.limits[1] > 0
            and target[:2] != command['values'][:2])
        self.last['limited'] = list(self.output)
        self.last['verdict'] = 'validated'
        if self.settings['dry_run']:
            self.counts['dry_run_frames'] += 1
        if not any(self.output):
            # 旧零帧仍可立即停车，但不能据此确认上游读到了变更后的控制接口。
            if not self.settings_barrier or (received >= self.settings_barrier[0]
                                             and command['stamp_ms'] > self.settings_barrier[1]):
                self.navi.observe(command, received, stamp)
            self._zero_stamps.append(command['stamp_ms'])
            self._zero_owner = (command['source'], int(command.get('priority', 0)), now)
            # 保持 stop_reason=zero 兼容原接口。限步过零与禁用轴归零要区分于上游主动停车。
            category = 'limited_zero' if any(target) else 'masked_zero' if any(command['values']) else 'zero'
            self.hold('zero', category=category)
            return True

        # 排队、RPC 与重发都消耗同一有效期。墙钟跳变不能延长原指令的寿命。
        budgets = {
            'ttl': min(command['ttl_ms'], command['stamp_ms'] + command['ttl_ms'] - stamp),
            'observation': command['obs_stamp_ms'] + self.rate['max_obs_age_ms'] - stamp,
            'watchdog': self.rate['watchdog_ms'],
        }
        self.expiry_reason = min(budgets, key=budgets.get)
        budget = budgets[self.expiry_reason]
        self.deadline = min(result.expires_at_ms, received + budget)
        self.expires_wall = min(stamp + budget, wall + self.deadline - now)
        remaining = self.remaining()
        self.last.update(remaining_ms=remaining, expiry_basis=self.expiry_reason)
        if remaining < 20:
            self.counts['expired'] += 1
            self.last.update(verdict='expired', reason='insufficient_watchdog_budget')
            self.hold('insufficient_watchdog_budget')
        else:
            self.navi.observe(command, received, stamp)
            if self._wait_for_restart(command, received, now, wall):
                return True
            self._zero_stamps.clear()
            self._zero_owner = None
            self._restart_probe = None
            self.last_step = received
        return True

    def _hold_on_expired_zero(self, command, received):
        # ControlSink 在检查序号与来源仲裁之前就会丢弃过期帧。
        # 只允许当前运动来源的新零帧撤销旧运动，不接纳该帧或续租。
        source, seq = command['source'], command.get('seq')
        if type(seq) is not int or not finite(command.get('priority', 0)):
            return
        if seq <= self._expired_stop_seq.get(source, -math.inf):
            return
        same_pending = self.pending is not None and self.pending[0].get('source') == source
        if self.deadline:
            # 排队中的其他来源尚未通过仲裁，无权打断当前来源。
            if source != self.sink.stats()['holder'] or seq <= self.command_seq:
                return
        elif not same_pending:
            # 等待起步时没有执行租约，也须拦住比过期停车更早的迟到运动。
            if (len(self._zero_stamps) < 2 or source != self.sink.stats()['holder']
                    or seq <= self.command_seq):
                return
        if same_pending:
            pending_seq = self.pending[0].get('seq')
            if type(pending_seq) is int and seq <= pending_seq:
                return
        self.pending = None
        # 回调可能乱序取得锁。全局接收时间只能前进，序号只在各自来源内比较。
        self._expired_stop_at = max(self._expired_stop_at, received)
        self._expired_stop_seq[source] = seq
        self._stop_frame = self.last
        self.hold('expired_zero')

    def remaining(self):
        return min(self.deadline - monotonic_ms(), self.expires_wall - wall_ms())

    def can_restart(self):
        # Don't clear a live two-frame restart guard by clicking resume during
        # an obstacle hold. A cancelled task goes quiet on the velocity topic.
        return (len(self._zero_stamps) < 2 or
                monotonic_ms() - self.last_validated_at >= self.rate['max_command_ttl_ms'])

    def expire(self):
        self.sink.tick()
        # 长时间阻塞可能同时跨过两个期限，仍须丢弃硬件停车前积压的运动。
        missed = self.hardware_deadline and monotonic_ms() >= self.hardware_deadline
        if missed and self.pending and self.pending[1] < self.hardware_deadline:
            self.pending = None
        if self.deadline and self.remaining() <= 0:
            self.hold(self.expiry_reason + '_expired')
        elif missed:
            self.hold('hardware_watchdog_expired')

    def advance(self):
        """返回 (速度, 原始截止时间, 是否为新帧)，刷新硬件看门狗不重复爬升。"""
        self.expire()
        now = monotonic_ms()
        if self.brake or now < self.next_send:
            return None
        fresh = False
        if self.pending is not None:
            entry, self.pending = self.pending, None
            fresh = self._submit(*entry)
        if self.brake or not self.deadline:
            return None
        interval = 1000 / self.rate['max_hz']
        if self.settings['dry_run']:
            if fresh:
                self.last_fresh_send = now
                self.next_send = now + interval
            return None
        remaining = self.remaining()
        if not fresh and (now < self.refresh_at or remaining < 20):
            return None
        if remaining < 20:
            self.hold('insufficient_watchdog_budget')
            return None
        return self.output, min(self.expires_wall, wall_ms() + remaining), fresh
