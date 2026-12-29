"""TRON2 WF Navi diagnostics. No path to Walk, ServoJ or a mode change."""
import asyncio
from contextlib import ExitStack
import re
import threading

from common.control.navi_preview import NaviPreview
from wf_odom import WFOdometry


def odom_firmware(version):
    # SDK §3.8.10 was added for controller V2.8.7. Match actual firmware
    # identifiers, not an arbitrary sequence of digits in a build date.
    if not isinstance(version, str):
        return False
    match = re.fullmatch(r'(?:robot-tron2-r-|[vV])?(\d{1,3})\.(\d{1,3})\.(\d{1,3})(?:\.\d+)?', version)
    return bool(match and tuple(map(int, match.groups())) >= (2, 8, 7))


class WheelPreview:
    def __init__(self, adapter, subscribe_odom):
        self.adapter = adapter
        self.reader = adapter.reader
        self.publisher = None
        self.subscribe_odom = subscribe_odom is True
        self.odom = WFOdometry(self.reader)
        # HTTP status reads can overlap the reader loop. Never hold this lock
        # across a socket await or a call back into NaviPreview.
        self._state_lock = threading.Lock()
        self.polling = None
        self.lock = asyncio.Lock()
        self.bound_ws = None
        self.preview = NaviPreview(
            'TRON2 WF 轮足', subscribe=self._subscribe, feedback=self.feedback,
            lateral=False,
            # TRON 2 user manual, WF overall width 478 mm, upright height
            # 1015 mm. No longitudinal dimension inferred from display URDF.
            footprint={'shape':'box', 'half_width':.239, 'height':1.015, 'source':'vendor-spec'})

    def visible(self):
        r = self.reader
        return (r.connected and r.ws is not None and not r.ws.closed
                and r.configuration.get('state') == 'identified'
                and r.configuration.get('mode') == 'wheel_foot'
                and r.configuration.get('accid') == r.serial
                and bool(re.fullmatch(r'WF_TRON2A_[A-Za-z0-9_-]+', r.serial or '')))

    def _subscribe(self, topic, receive):
        if self.publisher is None:
            raise ValueError('Core ROS 2 订阅尚未初始化')
        subscription = self.publisher.subscribe_json(topic, receive)
        return lambda: self.publisher.unsubscribe(subscription)

    def _available(self):
        if not self.visible():
            raise ValueError('仅支持已连接并识别的 WF_TRON2A 轮足构型')
        data = self.adapter.wf_preview_status()
        if data.get('status') not in ('WALK', 'STAND', 'SIT', 'DAMPING'):
            raise ValueError('轮足姿态未知或异常，拒绝启动预览')
        return data

    def feedback(self):
        status = self.reader.sample('robot_status')
        battery = self.reader.sample('battery_state')
        data = status.get('data') or {}
        with self._state_lock:
            snapshot = self.odom.info()
            self._release_failed_poll()
        return {**snapshot, 'subscription_configured':self.subscribe_odom,
                'status':data.get('status'), 'working_mode':data.get('working_mode'),
                'status_age_s':status.get('reception_age_seconds'),
                'battery_percent':(battery.get('data') or {}).get('percentage'),
                'estop':None, 'physical_stop_verified':False,
                'note':'仅校验速度流。里程计为消息时间，急停与物理停稳未确认。'}

    def interrupt(self, *, session=None):
        # A manual command always wins. Ignore a delayed status failure from a
        # previous subscription, even when the socket was reused on restart.
        with self._state_lock:
            if self.bound_ws is None or (session is not None and session is not self.odom):
                return
        self.preview.dispatch('pause', {'action':'pause'})

    def _close_poll_locked(self):
        if self.polling is None:
            return
        # Detach exactly this lease. A delayed close must not touch the next
        # session. pose_feedback wakes an asyncio.Event on the reader loop.
        loop, stack = self.polling
        self.polling = None
        try:
            current = asyncio.get_running_loop()
        except RuntimeError:
            current = None
        if current is loop:
            stack.close()
        else:
            loop.call_soon_threadsafe(stack.close)

    def _release_failed_poll(self):
        if self.odom.state in ('ack_timeout', 'rejected'):
            self._close_poll_locked()

    def _ack_deadline(self, odom):
        with self._state_lock:
            if self.odom is odom and odom.state == 'pending':
                odom.invalidate('ack_timeout')
                self._release_failed_poll()

    def receive(self, ws, body):
        with self._state_lock:
            self.odom.receive(ws, body)
            self._release_failed_poll()
            session = self.odom if ws is not None and self.bound_ws is ws else None
        if session is not None and body.get('title') == 'notify_robot_info':
            try:
                # Recheck the maintenance marker on every status, outside the lock.
                self._available()
            except ValueError:
                self.interrupt(session=session)

    def disconnect(self):
        with self._state_lock:
            bound = self.bound_ws is not None
            self.bound_ws = None
            self._close_poll_locked()
            self.odom = WFOdometry(self.reader)
            self.odom.invalidate('disconnected')
        if bound:
            self.preview.dispatch('stop', {})

    async def _stop(self):
        with self._state_lock:
            self.bound_ws = None
            self._close_poll_locked()
            odom = self.odom
            odom.expire()
            close = odom.needs_close() and odom.state != 'disable_requested'
            request = odom.prepare_switch(False) if close else None
        result = self.preview.dispatch('stop', {'action':'stop'})
        await odom.send_switch(request, self._state_lock)
        if result.get('state') == 'error':
            raise ValueError(result.get('message') or 'Navi 预览停止失败')
        return {**result, 'feedback':self.feedback(), 'motion_sent':False,
                'physical_stop_verified':False}

    async def _start_feedback(self, status):
        odom = WFOdometry(self.reader)
        try:
            with self._state_lock:
                self.bound_ws = self.reader.ws
                self.odom = odom
                if not self.subscribe_odom:
                    odom.invalidate('disabled')
                    return
                if not odom_firmware(status.get('sw_version')):
                    odom.invalidate('firmware_unverified')
                    return
                loop = asyncio.get_running_loop()
                stack = ExitStack()
                self.polling = loop, stack
                stack.enter_context(self.reader.pose_feedback())
                deadline = loop.call_later(
                    self.reader.settings['response_timeout_seconds'], self._ack_deadline, odom)
                stack.callback(deadline.cancel)
                request = odom.prepare_switch(True)
            await odom.send_switch(request, self._state_lock)
            with self._state_lock:
                if self.odom is not odom or not odom.current() or self.bound_ws is not self.reader.ws:
                    raise ValueError('连接已变化，请重新检查构型')
            self._available()
        except (Exception, asyncio.CancelledError):
            with self._state_lock:
                if self.odom is not odom:
                    raise  # disconnect already released this session
                self.bound_ws = None
                self._close_poll_locked()
                # A failed send remains visible until an explicit stop.
                close = odom.needs_close() and odom.state != 'send_unconfirmed'
                request = odom.prepare_switch(False) if close else None
            self.preview.dispatch('stop', {})
            await odom.send_switch(request, self._state_lock)
            raise

    async def call(self, args):
        action = args.get('action', 'info')
        async with self.lock:
            if action == 'stop':
                return await self._stop()
            if not self.visible():
                raise ValueError('仅支持已连接并识别的 WF_TRON2A 轮足构型')
            if action in ('start','resume'):
                status = self._available()
            with self._state_lock:
                start = action == 'start' and self.bound_ws is None
                if start and self.odom.needs_close():
                    raise ValueError('上次里程计订阅关闭未确认，请查 info 并使用 stop 清理')
            result = self.preview.dispatch(action, args)
            if result['state'] == 'error':
                raise ValueError(result.get('message') or result.get('reason') or 'Navi 预览请求被拒绝')
            if start:
                await self._start_feedback(status)
                result = self.preview.dispatch('info', {})
            return {**result, 'motion_sent':False, 'physical_stop_verified':False}
