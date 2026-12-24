"""Y1 速度流校验与整形。由卡片持锁调用，所有方法均不访问硬件。"""
from __future__ import annotations

import math
import time
from collections import Counter

from base_servo import ZERO
from common.control import ControlSink


def monotonic_ms():
    return time.monotonic() * 1000


def wall_ms():
    return time.time() * 1000


def finite(value):
    try:
        return type(value) in (int, float) and math.isfinite(value)
    except OverflowError:
        return False


def _scale(x, y, limit):
    norm = math.hypot(x, y)
    if norm > limit:
        return x * (limit / norm), y * (limit / norm)
    return x, y


class VelocityStream:
    """每次启动或恢复都创建新实例，不让上次会话的回调污染新队列。"""

    def __init__(self, raw, settings):
        self.settings = settings
        self.limits = raw['limits']['upper']
        self.rate = raw['rate']
        self.period = 1000 / self.rate['expected_hz']
        self.counts = Counter(received=0, validated=0, rejected=0, coalesced=0,
                              dry_run_frames=0, drive_calls=0, accepted=0, applied=0,
                              expired=0, refused=0, rpc_errors=0, stop_calls=0)
        self.pending = self.last = self.last_drive = None
        self.settings_barrier = None
        self.stop_reason = None
        self.brake = False
        self.output = ZERO
        self.deadline = self.expires_wall = self.refresh_at = self.hardware_deadline = 0
        self.command_seq = None
        self.last_step = self.next_send = -math.inf
        self.sink = ControlSink(
            raw, lambda values, gripper: None, hold_on_command_expiry=True,
            clock=monotonic_ms, wall_clock=wall_ms, max_ttl_ms=500,
            require_observation=True, future_tolerance_ms=50,
            require_live_lease=True, min_stamp_ms=wall_ms(),
        )
        self.sink.rebase(ZERO)

    def reconfigure(self, raw, settings):
        """停车后更新限幅。保留同一会话的来源仲裁和各来源最后序号。"""
        self.sink.reconfigure(raw)
        self.settings, self.limits = settings, raw['limits']['upper']
        self.settings_barrier = (monotonic_ms(), wall_ms())
        self.pending = None
        self.last = None

    def hold(self, reason):
        self.stop_reason = reason
        self.brake = True
        self.last_step = -math.inf
        self.deadline = self.expires_wall = self.hardware_deadline = 0
        self.output = ZERO
        self.sink.rebase(ZERO)

    def reject(self, reason):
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
        if self.settings_barrier and any(values):
            changed_at, changed_wall = self.settings_barrier
            sent = command.get('stamp_ms')
            if received < changed_at or not finite(sent) or sent <= changed_wall:
                return self.reject('before_loco_servo_config')
        entry = (command, received, stamp)
        # 零速在接收时即校验并锁存刹车。无效零帧不能清空已经通过的指令。
        translate = not self.settings['rotate_only'] and (values[0] or (values[1] and self.limits[1]))
        if not translate and not values[5]:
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

    def _shape(self, values, received):
        x, y, _, _, _, yaw = values
        linear, lateral, _, _, _, angular = self.limits
        if not lateral:
            y = 0.
        x, y = _scale(x, y, linear)
        if abs(y) > lateral:
            x, y = x * (lateral / abs(y)), math.copysign(lateral, y)
        if self.settings['rotate_only']:
            x = y = 0.
        yaw = max(-angular, min(angular, yaw))
        # 按两帧的单调接收间隔限制速度增量，刷新和排队不改变采样周期。
        dt = min(self.period, max(0., received - self.last_step)) / 1000
        px = self.output[0] if x else 0.
        py = self.output[1] if y else 0.
        dx, dy = _scale(x - px, y - py, self.settings['linear_acceleration'] * dt)
        if yaw:
            step = self.settings['angular_acceleration'] * dt
            yaw = max(self.output[5] - step, min(self.output[5] + step, yaw))
        return [px + dx, py + dy, 0., 0., 0., yaw]

    def _submit(self, command, received, stamp):
        now, wall = monotonic_ms(), wall_ms()
        target = self._shape(command['values'], received)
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
        if not result.applied:
            self.counts['rejected'] += 1
            if result.verdict.value == 'dropped' and ('expired' in result.reason or
                                                      'observation' in result.reason):
                self.counts['expired'] += 1
            return False
        self.counts['validated'] += 1
        self.output = result.values
        self.last['limited'] = list(self.output)
        self.last['verdict'] = 'validated'
        if self.settings['dry_run']:
            self.counts['dry_run_frames'] += 1
        if not any(self.output):
            self.hold('zero')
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
            self.last_step = received
            self.command_seq = command['seq']
            self.sink.rebase(self.output)
        return True

    def remaining(self):
        return min(self.deadline - monotonic_ms(), self.expires_wall - wall_ms())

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
                self.next_send = now + interval
            return None
        remaining = self.remaining()
        if not fresh and (now < self.refresh_at or remaining < 20):
            return None
        if remaining < 20:
            self.hold('insufficient_watchdog_budget')
            return None
        return self.output, min(self.expires_wall, wall_ms() + remaining), fresh
