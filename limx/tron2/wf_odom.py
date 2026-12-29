"""WF-only readback via the existing socket (TRON 2 SDK §3.8.10)."""
import asyncio
import math
import time
import uuid

import aiohttp


# From SDK §3.8.3, English edition. For comparison on the panel only.
# Zero lateral command capability does not mean zero measured lateral speed.
ENVELOPE = {'vx': (3., 'm/s'), 'vy': (0., 'm/s'), 'wz': (1.5, 'rad/s')}
MAX_AGE_MS = 500


def now_ms():
    return int(time.time() * 1000)


def vector(data, name, size):
    raw = data.get(name)
    if not isinstance(raw, list) or len(raw) != size:
        raise ValueError(name)
    for i, value in enumerate(raw):
        if type(value) not in (int, float) or not math.isfinite(value):
            raise ValueError(f'{name}[{i}]')
    return raw


class WFOdometry:
    """One read-only subscription per validation session, no motion API."""

    def __init__(self, reader):
        self.reader = reader
        self.ws = self.serial = self.guid = None
        self.state = 'idle'
        self.field = self.stamp = self.received = self.measurement = None

    def current(self):
        return (self.ws is not None and self.reader.ws is self.ws and not self.ws.closed
                and self.reader.connected and self.serial == self.reader.serial)

    def needs_close(self):
        """A submitted enable is still owned until a matching disable ACK."""
        return self.current() and self.state not in ('idle', 'rejected', 'disable_confirmed')

    def expire(self):
        if self.state in ('pending', 'disable_requested') and (
                time.monotonic() - self.started >= self.reader.settings['response_timeout_seconds']):
            self.invalidate('ack_timeout' if self.state == 'pending' else 'disable_unconfirmed')

    def prepare_switch(self, enable):
        """Bind the request to this session under the preview's state lock."""
        if enable:
            self.ws, self.serial = self.reader.ws, self.reader.serial
            self.start_ms = now_ms()
        if not self.current():
            self.invalidate('disconnected')
            return
        self.guid = str(uuid.uuid4())
        self.started = time.monotonic()
        # Install both transitions before yielding. A short round-trip may
        # deliver a correlated ACK before send_json has returned.
        self.invalidate('pending' if enable else 'disable_requested')
        return {
            'title': 'request_enable_odom', 'accid': self.serial, 'guid': self.guid,
            'timestamp': now_ms(), 'data': {'enable': enable},
        }

    async def send_switch(self, request, state_lock):
        if request is None:
            return
        try:
            await asyncio.wait_for(self.ws.send_json(request), timeout=.5)
        except (OSError, RuntimeError, asyncio.TimeoutError, aiohttp.ClientError) as exc:
            with state_lock:
                self.invalidate('send_unconfirmed' if request['data']['enable'] else 'disable_unconfirmed')
            raise ValueError('里程计订阅请求结果未确认') from exc

    def invalidate(self, state, field=None):
        self.state, self.field, self.measurement = state, field, None

    def receive(self, ws, body):
        if ws is not self.ws or not self.current() or body.get('accid') != self.serial:
            return
        title = body.get('title')
        data = body.get('data')
        self.expire()
        if self.state in ('pending', 'disable_requested', 'disable_unconfirmed'):
            if (title in ('response_enable_odom', 'notify_invalid_request')
                    and body.get('guid') == self.guid):
                result = data.get('result') if isinstance(data, dict) else None
                ok = title == 'response_enable_odom' and result == 'success'
                if self.state == 'pending':
                    if ok:
                        self.state = 'missing'
                    elif title == 'notify_invalid_request' or (
                            isinstance(result, str) and result.startswith('fail')):
                        self.state = 'rejected'
                    # A malformed ACK cannot prove the request was rejected.
                    # Keep ownership until a valid ACK or the deadline.
                else:
                    self.state = 'disable_confirmed' if ok else 'disable_unconfirmed'
            return
        if title != 'notify_odom' or self.state not in ('missing','received','invalid','conflict'):
            return
        stamp = body.get('timestamp')
        if type(stamp) is not int or stamp < self.start_ms or stamp > now_ms():
            self.invalidate('invalid', 'timestamp')
            return
        if self.stamp is not None and stamp <= self.stamp:
            self.invalidate('conflict', 'timestamp')
            return
        self.stamp, self.received = stamp, time.monotonic()
        if not isinstance(data, dict):
            self.invalidate('invalid', 'data')
            return
        try:
            linear = vector(data, 'twist_linear', 3)
            angular = vector(data, 'twist_angular', 3)
            position = vector(data, 'pose_position', 3)
            orientation = vector(data, 'pose_orientation', 4)
            if not math.isclose(math.hypot(*orientation), 1., abs_tol=1e-3):
                raise ValueError('pose_orientation')
        except (ValueError, OverflowError) as exc:
            self.invalidate('invalid', str(exc))
            return
        self.state, self.field = 'received', None
        self.measurement = {'vx': linear[0], 'vy': linear[1], 'wz': angular[2],
                            'position_m': position, 'orientation_xyzw': orientation}

    def info(self):
        self.expire()
        state, data = self.state, self.measurement or {}
        age = None
        if self.stamp is not None:
            age = max(now_ms() - self.stamp, round((time.monotonic() - self.received)*1000))
        if data:
            if not self.current():
                state, data = 'disconnected', {}
            elif now_ms() < self.stamp or age >= MAX_AGE_MS:
                state = 'stale'
            else:
                state = 'fresh'
        axes = {}
        for axis, (limit, unit) in ENVELOPE.items():
            value = data.get(axis)
            axes[axis] = {'value': value, 'unit': unit, 'command_limit': limit,
                          'outside_command_range': None if value is None else abs(value) > limit}
        return {'state':state, 'field':self.field, 'source':'notify_odom',
                'axes':axes, 'message_stamp_ms':self.stamp, 'message_age_ms':age,
                'max_age_ms':MAX_AGE_MS, 'measurement_time_verified':False,
                'position_m':data.get('position_m'), 'orientation_xyzw':data.get('orientation_xyzw')}
