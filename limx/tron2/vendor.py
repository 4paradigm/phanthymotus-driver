"""Vendor WebSocket reader with explicit, correlated MoveJ calls."""
import asyncio
import json
import math
import re
import time
import uuid
from contextlib import contextmanager
from urllib.parse import urlparse

import aiohttp
from state import joint_state, select_fields, STATUS_FIELDS, battery_state

HEAD_API_PORT = 8888  # Read-only vendor UI endpoint, on the same robot host.
POSE_JOINT_POLL_SECONDS = .1


def reject_constant(value):
    raise ValueError('Non-finite JSON number')


# LimX SDK guide 3.6.1: left arm 7 then right arm 7 (radians), no head.
ARM_LOWER = (-3.1416, -.2618, -3.6652, -2.6180, -1.7453, -.7854, -1.5708,
             -3.1416, -3.1940, -1.4835, -2.6180, -1.3963, -.7854, -1.5708)
ARM_UPPER = (2.6005, 3.1940, 1.4835, .2618, 1.3963, .7854, 1.5708,
             2.6005, .2618, 3.6652, .2618, 1.7453, .7854, 1.5708)


# LimX SDK guide §3.6.3, native dual-arm MoveP XYZ command bounds (metres).
MOVE_P_BOUNDS = {'left': ((.250, .732), (-.213, .900), (-.673, .500)),
                 'right': ((.250, .732), (-.900, .213), (-.673, .500))}


# Operator requests the DACH manual/URDF limits for both axes. Pitch motion
# was reported working on 0.7.3; yaw endpoints are not yet field-verified.
# Preserve native vendor signs and exact degree-to-radian conversion.
HEAD_RAD_LIMITS = ((math.radians(-45), math.radians(60)), (-math.pi/2, math.pi/2))
HEAD_DEG_LIMITS = ((-45, 60), (-90, 90))
# Temporary command margin after +90deg stopped at +88.94deg in field feedback.
# This is not a measured mechanical limit; negative endpoint remains unverified.
HEAD_YAW_COMMAND_LIMIT_DEG = 88


def _moveh_uses_yaw_first(sw_version):
    """TRON2 firmware >= 2.7.16 expects request_moveh.data.joint in [yaw, pitch] order."""
    if not isinstance(sw_version, str):
        return False
    match = re.search(r'(\d+)\.(\d+)\.(\d+)', sw_version)
    if not match:
        return False
    return tuple(int(part) for part in match.groups()) >= (2, 7, 16)


def validate_moveh(joint, duration):
    # Protocol order is pitch,yaw (NOT URDF traversal order). Never clamp.
    limits = HEAD_RAD_LIMITS
    if not isinstance(joint, list) or len(joint) != 2:
        raise ValueError('MoveH requires exactly pitch,yaw in radians')
    for value, (low, high) in zip(joint, limits):
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            raise ValueError('Head angles must be finite numbers')
        try:
            valid = math.isfinite(value) and low <= value <= high
        except OverflowError:
            valid = False
        if not valid:
            raise ValueError('Head angle exceeds the configured head joint limit')
    if abs(joint[1]) > math.radians(HEAD_YAW_COMMAND_LIMIT_DEG):
        raise MoveError('左右目标超出当前调试范围：-88至88°；未发送转动指令',False,'head_yaw_out_of_range')
    # Reuse strict duration validation, without forwarding any arm target.
    validate_movej([0]*14, duration)
    return list(joint), duration


def validate_movej(joint, duration):
    if not isinstance(joint, list) or len(joint) != 14:
        raise ValueError('MoveJ requires 14 arm angles in rad, excluding the 2 head joints')
    for index, value in enumerate(joint):
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            raise ValueError('Joint angles must be finite numbers')
        try:
            valid = math.isfinite(value) and ARM_LOWER[index] <= value <= ARM_UPPER[index]
        except OverflowError:
            valid = False
        if not valid:
            raise ValueError('Joint angle outside vendor limit at index ' + str(index))
    if isinstance(duration, bool) or not isinstance(duration, (int, float)):
        raise ValueError('time must be a finite number from 0.1 to 60 seconds')
    try:
        valid = math.isfinite(duration) and .1 <= duration <= 60
    except OverflowError:
        valid = False
    if not valid:
        raise ValueError('time must be a finite number from 0.1 to 60 seconds')
    return list(joint), duration


class MoveError(ValueError):
    def __init__(self, message, motion_sent, code='unknown'):
        super().__init__(message)
        self.motion_sent = motion_sent
        self.code = code


def motion_readiness(data):
    """Admit the documented upper-level WebSocket developer mode for MoveJ.

    LimX SDK guide section 3.1 specifies upper-level developer mode on port 5000.
    *_valid fields are vendor capability/validity flags, not independent safety
    certification. Require explicit booleans; never infer readiness from missing
    status. Compliance/drag mode must be off for a commanded position move.
    """
    if data.get('working_mode') != 'developer_mode':
        return {'ready': False, 'reason': 'MoveJ requires upper-level developer_mode'}
    for key in ('working_mode_valid','collision_enable_valid','compliant_enable_valid'):
        if data.get(key) is not True:
            return {'ready': False, 'reason': key + ' must be explicitly true'}
    if data.get('collision_enable') is not True:
        return {'ready': False, 'reason': 'Collision protection must be explicitly enabled'}
    if data.get('compliant_enable') is not False:
        return {'ready': False, 'reason': 'Compliance/drag mode must be explicitly disabled for MoveJ'}
    return {'ready': True, 'reason': None}


class RobotReader:
    def __init__(self, settings):
        self.settings = settings
        self._startup_calibration = None
        self._skeleton_display_frame = None
        self.configuration = {'state': 'pending', 'mode': 'unknown',
                              'fixed_for_process': True, 'enforces_card_restrictions': False}
        self.connected = False
        self.serial = settings['serial'] or None
        self.imu = None
        self.imu_at = None
        self.imu_subscription = None
        self.info = self.joints = None
        self.info_at = self.joints_at = None
        self.info_received = self.joints_received = None
        self.last_error = None
        self.last_round_trip = None
        self.ws = None
        self.walk = None
        self.sit_down = None
        self.stand = None
        self.move_pending = None
        self.head_pending = None
        self.gripper_pending = {}
        self.eef_pending = {}
        self._pose_servo = None
        self._pose_feedback_leases = set()
        self._joint_poll_wake = None  # Create on the reader's running loop.

    @contextmanager
    def pose_feedback(self):
        """Temporarily sample faster, using the existing single WS reader only.

        Keep the same arrival tolerances, sample count and stable-time window.
        A lease changes read-only query cadence, never a motor command or mode.
        """
        lease = object()
        self._pose_feedback_leases.add(lease)
        if self._joint_poll_wake is not None:
            self._joint_poll_wake.set()
        try:
            yield
        finally:
            self._pose_feedback_leases.discard(lease)
            if self._joint_poll_wake is not None:
                self._joint_poll_wake.set()

    def joint_poll_interval(self):
        normal = self.settings['poll_interval_seconds']
        return min(normal, POSE_JOINT_POLL_SECONDS) if self._pose_feedback_leases else normal

    async def _wait_for_joint_poll(self, started):
        if self._joint_poll_wake is None:
            self._joint_poll_wake = asyncio.Event()
        self._joint_poll_wake.clear()
        delay = max(0, self.joint_poll_interval() - (time.monotonic() - started))
        if delay:
            try:
                await asyncio.wait_for(self._joint_poll_wake.wait(), delay)
            except asyncio.TimeoutError:
                pass

    def disconnect(self, reason):
        self._startup_calibration = None
        self._skeleton_display_frame = None
        if self.walk is not None:self.walk.disconnect()
        if self.sit_down is not None:
            self.sit_down.disconnect()
        if self.stand is not None:
            self.stand.disconnect()
        if self._pose_servo is not None:
            self._pose_servo['error'] = 'Robot disconnected during ServoJ'
        self.connected = False
        self.ws = None
        for _, future in self.gripper_pending.values():
            if not future.done():
                future.set_exception(MoveError('夹爪连接中断，结果未确认；不会自动重发', None))
        for expected, future in self.eef_pending.values():
            if not future.done():
                future.set_exception(MoveError('EEF connection lost; request outcome unknown',
                                               False if expected == 'response_get_move_pose' else None))
        if self.move_pending:
            future = self.move_pending[1]
            if not future.done():
                future.set_exception(MoveError('Disconnected after send; result unknown, do not automatically retry', None))
        if self.head_pending:
            future = self.head_pending[1]
            if not future.done():
                future.set_exception(MoveError('Head connection lost; result unknown, do not retry', None))
        self.imu = None
        self.imu_at = None
        self.imu_subscription = None
        self.info = self.joints = None
        self.info_at = self.joints_at = None
        self.info_received = self.joints_received = None
        self.last_round_trip = None
        self.last_error = reason
        if not self.settings['serial']:
            # Auto-discovered identity belongs to this connection, not Docker's
            # lifetime. A robot reboot may change DACH to WF while Driver stays up.
            self.serial = None
            self.configuration = {'state': 'pending', 'mode': 'unknown',
                                  'fixed_for_process': False, 'enforces_card_restrictions': False}

    def accept_info(self, body):
        data = body.get('data')
        if not isinstance(data, dict):
            raise ValueError('Expected robot information object')
        serial = body.get('accid') or data.get('accid')
        if not isinstance(serial, str) or not re.fullmatch(r'[A-Za-z0-9_-]{1,80}', serial) \
                or ('accid' in data and data['accid'] != serial) \
                or (self.serial is not None and serial != self.serial):
            raise ValueError('Robot information serial mismatch')
        # Validate only published fields; do not expose unrelated vendor payloads.
        select_fields(data, STATUS_FIELDS)
        self.serial = serial
        if self.configuration.get('state') == 'pending':
            from state import configuration
            self.configuration = configuration(serial)
            self.configuration['fixed_for_process'] = False
            self.configuration['fixed_for_connection'] = True
        self.info, self.info_at, self.info_received = data, time.monotonic(), time.time()
        self.connected, self.last_error = True, None

    def accept_imu(self, body):
        """Official notify_imu: native base orientation, quaternion w,x,y,z."""
        if body.get('accid') != self.serial:
            return
        data = body.get('data')
        q = data.get('quat') if isinstance(data, dict) else None
        if not isinstance(q, list) or len(q) != 4 or any(
                isinstance(v, bool) or not isinstance(v, (int, float)) or
                not math.isfinite(v) for v in q):
            self.imu = self.imu_at = None
            return
        norm = math.hypot(*q)
        if not .5 <= norm <= 1.5:
            self.imu = self.imu_at = None
            return
        self.imu = [v/norm for v in q]
        self.imu_at = time.monotonic()

    async def enable_imu(self, ws):
        # Sensor subscription only, no locomotion/mode commands. Once per WS.
        if self.configuration.get('mode') not in ('wheel_foot', 'sole_foot'):
            return
        guid = str(uuid.uuid4())
        self.imu_subscription = {'guid': guid, 'state': 'requested'}
        await ws.send_json({'title': 'request_enable_imu', 'accid': self.serial,
                           'guid': guid, 'timestamp': int(time.time()*1000),
                           'data': {'enable': True}})

    async def receive(self, ws, deadline):
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            raise asyncio.TimeoutError('Robot read timeout')
        msg = await asyncio.wait_for(ws.receive(), remaining)
        if msg.type in (aiohttp.WSMsgType.CLOSE, aiohttp.WSMsgType.CLOSED,
                        aiohttp.WSMsgType.CLOSING, aiohttp.WSMsgType.ERROR):
            raise ConnectionError('Robot WebSocket disconnected')
        if msg.type != aiohttp.WSMsgType.TEXT:
            return {}
        body = json.loads(msg.data, parse_constant=reject_constant)
        if not isinstance(body, dict):
            raise ValueError('Expected robot JSON object')
        guid = body.get('guid')
        if (self._pose_servo is not None and self._pose_servo['job'].get('motion_tool') != 'eef'
                and guid not in self.eef_pending and body.get('accid') == self.serial and body.get('title') in (
                'notify_servoJ','notify_servoj','notify_invalid_request')):
            # ServoJ has no success response. Treat any vendor failure during
            # this owned output session as a fault, never silently ignore it.
            self._pose_servo['error'] = 'Vendor ServoJ failure notification'
        pending = self.gripper_pending.get(guid) or self.eef_pending.get(guid)
        if pending and body.get('accid') == self.serial:
            expected, future = pending
            if not future.done() and body.get('title') == expected:
                future.set_result(body.get('data'))
            elif not future.done() and body.get('title') == 'notify_invalid_request':
                future.set_result({'result': 'fail_invalid_cmd'})
        if self.move_pending and body.get('guid') == self.move_pending[0] \
                and body.get('accid') == self.serial:
            future = self.move_pending[1]
            if not future.done() and body.get('title') == 'response_movej':
                future.set_result(body.get('data'))
            elif not future.done() and body.get('title') == 'notify_invalid_request':
                future.set_result({'result': 'fail_invalid_cmd'})
        if self.head_pending and body.get('guid') == self.head_pending[0] and body.get('accid') == self.serial:
            future = self.head_pending[1]
            if not future.done() and body.get('title') == 'response_moveh':
                future.set_result(body.get('data'))
            elif not future.done() and body.get('title') == 'notify_invalid_request':
                future.set_result({'result': 'fail_invalid_cmd'})
        if self.walk is not None:self.walk.receive(body)
        if self.sit_down is not None:
            self.sit_down.receive(body)
        if self.stand is not None:
            self.stand.receive(body)
        if body.get('title') == 'notify_imu':
            self.accept_imu(body)
        if body.get('title') == 'response_enable_imu' and self.imu_subscription and \
                body.get('guid') == self.imu_subscription['guid'] and body.get('accid') == self.serial:
            self.imu_subscription['state'] = 'enabled' if (body.get('data') or {}).get('result') == 'success' else 'rejected'
        if body.get('title') == 'notify_robot_info':
            self.accept_info(body)
        return body

    async def read_joints(self, ws):
        guid = str(uuid.uuid4())
        started = time.monotonic()
        # Deliberately no generic command API or caller-supplied command/payload.
        await ws.send_json({'title': 'request_get_joint_state',
                           'accid': self.serial, 'guid': guid,
                           'timestamp': int(time.time() * 1000), 'data': {}})
        deadline = started + self.settings['response_timeout_seconds']
        while True:
            body = await self.receive(ws, deadline)
            if body.get('guid') != guid:
                continue
            if body.get('title') == 'notify_invalid_request':
                raise ValueError('Robot rejected read-only query')
            if body.get('title') != 'response_get_joint_state':
                continue
            if body.get('accid') != self.serial:
                raise ValueError('Joint response serial mismatch')
            data = joint_state(body.get('data'))
            self.joints = data
            self.joints_at, self.joints_received = time.monotonic(), time.time()
            self.last_round_trip = self.joints_at - started
            self.last_error = None
            return

    async def send_movej(self, q, move_time):
        """Send once and await correlated acknowledgement; never claim arrival."""
        q, move_time = validate_movej(q, move_time)
        if not self.connected or self.ws is None or self.ws.closed or not self.serial:
            raise MoveError('Robot is disconnected; no motion command sent', False)
        status=self.sample('robot_status')
        if not status['available']:
            raise MoveError('Robot status is stale; no motion command sent', False)
        readiness=motion_readiness(status['data'])
        if not readiness['ready']:
            raise MoveError(readiness['reason'] + '; no motion command sent', False, 'vendor_not_ready')
        if self.move_pending or self.head_pending or self._pose_servo is not None:
            raise MoveError('A MoveJ reply is pending; no additional command sent', False)
        guid = str(uuid.uuid4())
        future = asyncio.get_running_loop().create_future()
        self.move_pending = (guid, future)
        try:
            try:
                await asyncio.wait_for(self.ws.send_json({'title': 'request_movej',
                    'accid': self.serial, 'guid': guid, 'timestamp': int(time.time()*1000),
                    'data': {'joint': q, 'time': move_time}}), 5)
            except (OSError, aiohttp.ClientError, asyncio.TimeoutError) as exc:
                raise MoveError('Send result unknown; do not automatically retry', None) from exc
            try:
                reply = await asyncio.wait_for(future, self.settings['response_timeout_seconds'])
            except asyncio.TimeoutError as exc:
                raise MoveError('MoveJ acknowledgement timed out; result unknown, do not automatically retry', True) from exc
            if not isinstance(reply, dict) or reply.get('result') != 'success':
                raise MoveError('Vendor rejected MoveJ; no arrival confirmed', True, 'vendor_rejected')
            return {'action': 'move', 'joint_count': 14, 'time': move_time,
                    'status': 'accepted', 'motion_sent': True, 'arrival_verified': False}
        finally:
            self.move_pending = None
            if not future.done():
                future.cancel()
            elif not future.cancelled():
                future.exception()  # retrieve a disconnect exception even if send failed

    async def head_control_status(self):
        """Do not compete with VR tracking; never toggle a robot setting here."""
        host = urlparse(self.settings['url']).hostname
        if not host:
            raise MoveError('无法核对厂家头部控制状态，未发送转动指令',False,'head_control_status_unavailable')
        host = '['+host+']' if ':' in host else host
        url = 'http://'+host+':'+str(HEAD_API_PORT)+'/get_robot_info'
        try:
            async with aiohttp.ClientSession(trust_env=False,timeout=aiohttp.ClientTimeout(total=3)) as session:
                async with session.get(url,allow_redirects=False) as response:
                    if response.status != 200:
                        raise ValueError('Unexpected vendor status HTTP response')
                    raw = bytearray()
                    async for chunk in response.content.iter_chunked(16384):
                        raw.extend(chunk)
                        if len(raw)>128*1024:
                            raise ValueError('Vendor status response too large')
                    body = json.loads(raw,parse_constant=reject_constant)
            data = body.get('data',body)
            if not isinstance(data,dict) or data.get('enable_vr_follow_head_valid') is not True or \
                    type(data.get('enable_vr_follow_head')) is not bool:
                raise ValueError('Head follow-state validity missing')
        except (ValueError,TypeError,AttributeError,OSError,aiohttp.ClientError,asyncio.TimeoutError) as exc:
            raise MoveError('无法获得有效的厂家头部跟随状态，未发送转动指令',False,'head_control_status_unavailable') from exc
        if data['enable_vr_follow_head']:
            raise MoveError('机器人VR头部跟随已开启；请明确关闭厂家头部跟随后再使用手动转动卡片。驱动不会自动切换，未发送转动指令',False,'head_vr_follow_enabled')
        if data.get('working_mode') != 'developer_mode' or data.get('working_mode_valid') is not True:
            raise MoveError('厂家当前不是有效的上层开发模式，未发送头部转动指令',False,'vendor_not_ready')
        return {'vr_head_follow':False,'source':'fresh_vendor_get_robot_info'}

    async def send_moveh(self, q, move_time, *, guard=None):
        """Only a two-axis MoveH; one send and exact identity/GUID/title ACK."""
        q, move_time = validate_moveh(q, move_time)
        if not self.connected or self.ws is None or self.ws.closed or not self.serial:
            raise MoveError('Robot disconnected; no head motion sent', False)
        status = self.sample('robot_status')
        if not status['available'] or not motion_readiness(status['data'])['ready']:
            raise MoveError('Fresh developer mode, collision protection and compliance-off required; no head motion sent', False)
        if self.head_pending or self.move_pending or self._pose_servo is not None:
            raise MoveError('Another arm/head acknowledgement is pending; no head motion sent', False)
        ws, serial = self.ws, self.serial
        control = await self.head_control_status()
        if self.ws is not ws or self.serial != serial or not self.connected or ws.closed:
            raise MoveError('核对头部模式期间机器人连接改变，未发送转动指令',False)
        status = self.sample('robot_status')
        if not status['available'] or not motion_readiness(status['data'])['ready'] or self.head_pending or self.move_pending:
            raise MoveError('核对头部模式期间运动状态改变，未发送转动指令',False)
        if guard is not None:
            guard()  # Recheck follow ownership, deadline and feedback AFTER the awaited mode probe.
        wire_q = [q[1], q[0]] if _moveh_uses_yaw_first(status['data'].get('sw_version')) else q
        guid = str(uuid.uuid4()); future = asyncio.get_running_loop().create_future()
        self.head_pending = (guid, future)
        sent = False
        try:
            try:
                await asyncio.wait_for(ws.send_json({'title':'request_moveh','accid':serial,
                    'guid':guid,'timestamp':int(time.time()*1000),
                    'data':{'joint':wire_q,'time':move_time}}), 5)
                sent = True
                if self._joint_poll_wake is not None:
                    self._joint_poll_wake.set()
                reply = await asyncio.wait_for(future, self.settings['response_timeout_seconds'])
            except (OSError, aiohttp.ClientError, asyncio.TimeoutError) as exc:
                raise MoveError('Head send/ACK unconfirmed; no automatic retry', True if sent else None) from exc
            if self.ws is not ws or self.serial != serial or not self.connected:
                raise MoveError('Head connection changed; result unknown', True)
            # TRON2 firmware 2.7.16+ acknowledges request_moveh with result='accepted'
            # (followed asynchronously by notify_moveh_result); older firmware/mocks return 'success'.
            result = reply.get('result') if isinstance(reply, dict) else None
            if result not in ('success', 'accepted'):
                detail = f' ({result})' if isinstance(result, str) and result else ''
                raise MoveError(f'Vendor rejected MoveH{detail}; no arrival confirmed', True, 'vendor_rejected')
            return {'status':'accepted','motion_sent':True,'arrival_verified':False,'head_control':control}
        finally:
            self.head_pending = None
            if not future.done():
                future.cancel()
            elif not future.cancelled():
                future.exception()

    @contextmanager
    def pose_servo(self, job):
        """Private exclusive writer for an already admitted parent pose job."""
        if self._pose_servo is not None or self.move_pending or self.head_pending:
            raise MoveError('Another motion transport is active',False)
        token = {'job':job,'ws':self.ws,'serial':self.serial,'error':None}
        self._pose_servo = token
        try:
            yield token
        finally:
            if self._pose_servo is token:
                self._pose_servo = None

    async def send_pose_servoj(self, q, token):
        if token is not self._pose_servo or token.get('error'):
            raise MoveError((token or {}).get('error') or 'Pose ServoJ owner changed',False,'trajectory_vendor_fault')
        if not isinstance(q,list) or len(q)!=16 or q[14:]!=[0.,0.]:
            raise MoveError('Pose ServoJ requires 14 arm joints and centered head',False)
        validate_movej(q[:14],.1)
        if not self.connected or self.ws is not token['ws'] or self.serial!=token['serial'] or self.ws.closed:
            raise MoveError('Pose ServoJ connection changed',False)
        status = self.sample('robot_status')
        if not status['available'] or not motion_readiness(status['data'])['ready'] or status['data'].get('motor')!='OK':
            raise MoveError('Pose ServoJ robot status not ready',False)
        try:
            await asyncio.wait_for(self.ws.send_json({'title':'request_servoj','accid':self.serial,
                'guid':str(uuid.uuid4()),'timestamp':int(time.time()*1000),
                'data':{'q':q,'filter_ratio':1.0}}),.02)
        except (OSError,aiohttp.ClientError,asyncio.TimeoutError) as exc:
            raise MoveError('ServoJ socket submission uncertain; no retry',None,'trajectory_send_unknown') from exc

    async def read_move_pose(self):
        """Query both native end poses on the existing WebSocket receive pump."""
        return await self._move_pose_request()

    async def send_move_p(self, left, right, duration, token):
        """Submit one paired MoveP. The public pose order is xyz + xyzw."""
        if token is None or token is not self._pose_servo or token.get('error') or (
                token['ws'] is not self.ws or token['serial'] != self.serial):
            raise MoveError('MoveP owner or connection changed', False)
        if any(expected == 'response_movep' for expected, _ in self.eef_pending.values()):
            raise MoveError('A MoveP acknowledgement is pending', False)
        status = self.sample('robot_status')
        if (self.configuration.get('mode') != 'upper_limb' or not status['available']
                or status['data'].get('motor') != 'OK' or not motion_readiness(status['data'])['ready']):
            raise MoveError('MoveP requires ready DACH upper-limb developer mode', False)
        if type(duration) not in (int, float) or not .1 <= duration <= 60:
            raise MoveError('MoveP time must be between 0.1 and 60 seconds', False)
        pos = []
        for side, pose in (('left', left), ('right', right)):
            if (not isinstance(pose, (list, tuple)) or len(pose) != 7
                    or any(type(v) not in (int, float) or not -1. <= v <= 1. for v in pose[3:])
                    or abs(math.hypot(*pose[3:]) - 1.) > .001
                    or any(type(v) not in (int, float) or not low <= v <= high
                           for v, (low, high) in zip(pose[:3], MOVE_P_BOUNDS[side]))):
                raise MoveError(f'Invalid {side} MoveP pose or position outside vendor limits', False)
            pos.extend([*pose[:3], pose[6], *pose[3:6]])
        await self._move_pose_request({'time': duration, 'pos': pos})
        if token is not self._pose_servo or token.get('error'):
            raise MoveError('MoveP acknowledged after ownership changed', True, 'outcome_unknown')
        return {'status': 'accepted', 'motion_sent': True, 'arrival_verified': False}

    async def _move_pose_request(self, move=None):
        if not self.connected or self.ws is None or self.ws.closed or not self.serial:
            raise MoveError('EEF WebSocket unavailable', False)
        ws, serial = self.ws, self.serial
        title = 'request_get_move_pose' if move is None else 'request_movep'
        guid = str(uuid.uuid4())
        future = asyncio.get_running_loop().create_future()
        self.eef_pending[guid] = (title.replace('request_', 'response_', 1), future)
        sent = False
        try:
            await asyncio.wait_for(ws.send_json({'title': title, 'accid': serial, 'guid': guid,
                'timestamp': int(time.time()*1000), 'data': {} if move is None else move}), 5)
            sent = True
            if self._joint_poll_wake is not None:
                self._joint_poll_wake.set()
            reply = await asyncio.wait_for(future, self.settings['response_timeout_seconds'])
            if ws is not self.ws or serial != self.serial:
                raise MoveError('EEF connection changed before confirmation', None if move else False, 'outcome_unknown')
            if not isinstance(reply, dict) or not isinstance(reply.get('result'), str):
                raise MoveError('Malformed EEF acknowledgement; outcome unknown', None if move else False, 'outcome_unknown')
            if reply['result'] != 'success':
                if not reply['result'].startswith('fail'):
                    raise MoveError('Unknown EEF response result', None if move else False, 'outcome_unknown')
                code = 'movep_remote_rejected' if move is not None and reply['result'] == 'fail_remote' else 'vendor_rejected'
                raise MoveError('Vendor rejected EEF request: ' + reply['result'][:90],
                                bool(move), code)
            return reply
        except (OSError, aiohttp.ClientError, asyncio.TimeoutError) as exc:
            raise MoveError('EEF request outcome unconfirmed; no automatic retry',
                            (True if sent else None) if move else False, 'outcome_unknown') from exc
        finally:
            self.eef_pending.pop(guid, None)
            if not future.done():
                future.cancel()
            elif not future.cancelled():
                future.exception()

    async def send_arm_servoj(self, q, token):
        """General 16-axis stream writer; pose retains its separate zero-head rule."""
        if token is not self._pose_servo or token.get('error'):
            raise MoveError((token or {}).get('error') or 'ServoJ owner changed', False)
        if not isinstance(q, list) or len(q) != 16:
            raise MoveError('ServoJ requires 16 native joint radians', False)
        validate_movej(q[:14], .1)
        for value, (low, high) in zip(q[14:], HEAD_RAD_LIMITS):
            if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or not low <= value <= high:
                raise MoveError('ServoJ head target outside vendor limit', False)
        if self.configuration.get('mode') != 'upper_limb' or not self.connected or self.ws is not token['ws'] or self.serial != token['serial'] or self.ws.closed:
            raise MoveError('ServoJ configuration or connection changed', False)
        status = self.sample('robot_status')
        if not status['available'] or not motion_readiness(status['data'])['ready'] or status['data'].get('motor') != 'OK':
            raise MoveError('ServoJ robot status not ready', False)
        try:
            await asyncio.wait_for(self.ws.send_json({'title': 'request_servoj', 'accid': self.serial,
                'guid': str(uuid.uuid4()), 'timestamp': int(time.time() * 1000),
                'data': {'q': q, 'filter_ratio': 1.0}}), .02)
        except (OSError, aiohttp.ClientError, asyncio.TimeoutError) as exc:
            raise MoveError('ServoJ submission uncertain; no retry', None) from exc

    async def send_arm_grippers(self, openings, token):
        """Official paired normalized openings, owned by loco_servo_arm.

        ServoJ remains 16D. Match tron2_env's opening*100, speed=100,
        force=50 defaults; the legacy single-side card retains its own limits.
        """
        if token is not self._pose_servo or token.get('error'):
            raise MoveError('Gripper stream owner changed', False)
        if self.configuration.get('mode') != 'upper_limb' or not self.connected or self.ws is not token['ws'] or self.serial != token['serial'] or self.ws.closed:
            raise MoveError('Gripper stream configuration or connection changed', False)
        if not isinstance(openings, (tuple, list)) or len(openings) != 2 or any(
                isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) or not 0 <= v <= 1 for v in openings):
            raise MoveError('Paired grippers require two normalized openings in [0, 1]', False)
        status = self.sample('robot_status')
        if not status['available'] or not motion_readiness(status['data'])['ready'] or status['data'].get('motor') != 'OK':
            raise MoveError('Gripper stream robot status not ready', False)
        data = {}
        for side, opening in zip(('left', 'right'), openings):
            data.update({side + '_opening': int(opening * 100), side + '_speed': 100, side + '_force': 50})
        return await self._gripper_request('request_set_limx_2fclaw_cmd', data, True)

    async def _gripper_request(self, title, data, motion):
        if (motion is True and title != 'request_set_limx_2fclaw_cmd') or \
                (motion is False and (title != 'request_get_limx_2fclaw_state' or data != {})) or type(motion) is not bool:
            raise MoveError('不支持的夹爪协议请求', False)
        if not self.connected or self.ws is None or self.ws.closed or not self.serial:
            raise MoveError('机器人未连接，未发送夹爪指令', False)
        ws, serial = self.ws, self.serial
        guid = str(uuid.uuid4())
        future = asyncio.get_running_loop().create_future()
        self.gripper_pending[guid] = (title.replace('request_', 'response_', 1), future)
        sent = False
        try:
            try:
                await asyncio.wait_for(ws.send_json({'title': title, 'accid': serial, 'guid': guid,
                    'timestamp': int(time.time() * 1000), 'data': data}), 5)
                sent = True
                if self._joint_poll_wake is not None:
                    self._joint_poll_wake.set()
                reply = await asyncio.wait_for(future, self.settings['response_timeout_seconds'])
            except (OSError, aiohttp.ClientError, asyncio.TimeoutError) as exc:
                raise MoveError('夹爪请求结果未确认；不会自动重发', (True if sent else None) if motion else False) from exc
            if self.ws is not ws or self.serial != serial or not self.connected:
                raise MoveError('机器人连接已改变，夹爪结果未确认', True if motion else False)
            if not isinstance(reply, dict) or reply.get('result') != 'success':
                raise MoveError('厂家拒绝夹爪请求或报告电机故障', True if motion else False, 'vendor_rejected')
            return reply
        finally:
            self.gripper_pending.pop(guid, None)
            if not future.done():
                future.cancel()
            elif not future.cancelled():
                future.exception()

    async def read_gripper(self):
        return await self._gripper_request('request_get_limx_2fclaw_state', {}, False)

    async def send_gripper(self, data):
        # This private transport accepts exactly one validated side, never a generic vendor command.
        from gripper import percentage, opening_target
        keys = set(data) if isinstance(data, dict) else set()
        sides = [side for side in ('left', 'right') if keys == {side + '_' + key for key in ('opening', 'speed', 'force')}]
        if len(sides) != 1:
            raise MoveError('夹爪参数必须只包含所选侧', False)
        for key, value in data.items():
            percentage(value, key)
        opening_target(data[sides[0] + '_opening'])
        if data[sides[0] + '_speed'] == 0:
            raise MoveError('开合速度须大于0', False)
        status = self.sample('robot_status')
        if not status['available'] or status['data'].get('working_mode') != 'developer_mode' or status['data'].get('working_mode_valid') is not True:
            raise MoveError('需要机器人处于上层开发模式且状态反馈有效，未发送夹爪指令', False)
        return await self._gripper_request('request_set_limx_2fclaw_cmd', data, True)

    def sample(self, name):
        if name not in ('joint_state', 'robot_status', 'battery_state'):
            raise ValueError('Unknown sensor')
        info_card = name != 'joint_state'
        at = self.info_at if info_card else self.joints_at
        received = self.info_received if info_card else self.joints_received
        age = None if at is None else max(0, time.monotonic() - at)
        available = self.connected and age is not None \
            and age <= self.settings['stale_after_seconds']
        status = ('offline' if not self.connected else
                  'unavailable' if age is None else 'recently_received' if available else 'stale')
        data = None
        if available:
            if name == 'joint_state':
                data = dict(self.joints)
                if self.imu is not None and self.imu_at is not None and \
                        time.monotonic()-self.imu_at <= min(1., self.settings['stale_after_seconds']):
                    data['imu_quat'] = list(self.imu)
            elif name == 'robot_status':
                data = select_fields(self.info, STATUS_FIELDS)
            elif name == 'battery_state':
                try:
                    data = battery_state(self.info)
                except ValueError:
                    available = False
                    status = 'invalid_battery'
        return {'schema_version': 1, 'accid': self.serial, 'read_only': True, 'connected': self.connected,
                'available': available, 'sample_status': status,
                'received_at': received, 'reception_age_seconds': age,
                'measurement_time_verified': False, 'data': data}

    async def run(self, session):
        while True:
            try:
                self.disconnect(None)
                async with session.ws_connect(self.settings['url'], autoping=True,
                        max_msg_size=256 * 1024) as ws:
                    self.ws = ws
                    deadline = time.monotonic() + self.settings['response_timeout_seconds']
                    while not self.connected:
                        await self.receive(ws, deadline)
                    await self.enable_imu(ws)
                    while True:
                        started = time.monotonic()
                        await self.read_joints(ws)
                        await self._wait_for_joint_poll(started)
            except (OSError, ValueError, TypeError, aiohttp.ClientError,
                    asyncio.TimeoutError) as exc:
                self.disconnect(type(exc).__name__)
                # Do not include endpoint/serial or vendor payloads in logs.
                await asyncio.sleep(2)
            finally:
                self.disconnect(self.last_error)
