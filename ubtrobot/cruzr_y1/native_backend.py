"""Bridge the installed factory runtime without stopping vendor containers."""
from __future__ import annotations
import asyncio
import base64
from itertools import count
import math
import os
import threading
import time
from factory_ros import CAMERAS, FactorySensors
from firmware_rpc import FirmwareError, FirmwareRpc
from native_skills import NativeSkills
from joint_contract import LIFT_NATIVE_ID, lift_limits, lift_identity
from spatial_backend import AUTO, PARKED, SpatialBackend, MapTags
from telemetry import source_timing

CHASSIS = 'rosa.hardware.grpc.Chassis'
CAMERA = 'rosa.hardware.grpc.CameraService'
_CHASSIS_WRITES = ('chassis.servo_admit', 'chassis.servo_unpark', 'chassis.servo_reconcile',
                   'chassis.drive', 'chassis.stop')


def _stationary(status, modes):
    if (status.get('mode') not in modes or status.get('moving') is not False
            or status.get('estop') is not False or status.get('fault') is not False):
        raise RuntimeError('base_servo_requires_stationary_healthy_autonomous_chassis')


def _mode_stamp(status):
    # ChassisStatus is a state snapshot. Its timestamp may be unchanged for
    # hours at rest. Zero also accompanies an empty proto3 status message.
    value = status.get('timestamp')
    if type(value) is str and value.isascii() and value.isdecimal():
        value = int(value)
    if type(value) is not int or value <= 0:
        raise RuntimeError('chassis_mode_timestamp_missing')
    return value


class NativeBackend:
    def __init__(self, snapshots, rpc=None, factory=None):
        self.snapshots = snapshots
        self.rpc = rpc or FirmwareRpc()
        self.factory = factory or FactorySensors()
        self.skills = NativeSkills(self.rpc)
        self.spatial = SpatialBackend(self.rpc,self.skills,MapTags(os.environ.get('CRUZR_Y1_TAGS_PATH','/opt/phanthy-motus/data/cruzr_y1/tags.json')))
        self.camera_lock = threading.RLock()
        self.camera_locks = {}
        self.camera_streams = {}
        self.camera_calibrations = {}
        self.opened_here = set()
        self.requested_streams = {}
        self._chassis_lock = threading.Lock()
        self._chassis_arrivals = count(1)
        self._last_chassis_write = 0
        self._servo_session = None
        self._servo_seq = 0
        self._park_request = None
        self._unpark_pending = None
        self._drive_checked_at = float("-inf")
        self._drive_active=False
        self._chest_lock = threading.RLock()
        self._chest_owned = False

    def health(self):
        return {**self.snapshots.health(), 'backend': 'external_ros_factory',
                'control_available': True,
                'capabilities': ['battery', 'joints', 'chassis', 'estop', 'factory_rgbd', 'navigation_cameras'],
                'motion_hardware_validated': False}

    async def dispatch(self, method, params):
        if method in self.snapshots.METHODS or method in ('lidar.start', 'lidar.stop'):
            return await self.snapshots.dispatch(method, params)
        if method == 'joints.latest':
            # This is a local cached snapshot, not a blocking vendor call. Keep
            # joint telemetry out of the pool occupied by camera/network I/O.
            return self.factory.read()
        if method in _CHASSIS_WRITES:
            # 线程池排队不保证执行顺序，在入队前记录准入和旧卡请求的先后。
            return await asyncio.to_thread(self._chassis_write, method, params, next(self._chassis_arrivals))
        # Do not block the ROS reader or serialize camera frames behind status RPCs.
        return await asyncio.to_thread(self.call, method, params)

    def call(self, method, params):
        if method.startswith('chest_panel.'):
            return self._chest_panel(method, params)
        if method.startswith('spatial.'):
            return self.spatial.call(method,params)
        if method in ('lift.status', 'lift.hold', 'lift.set_target'):
            service = 'rosa.hardware.grpc.JointControlService'
            ids = self.rpc.call('discovered', service, 'GetJointIds')['ok']['value']
            if LIFT_NATIVE_ID not in ids:
                raise RuntimeError('lift_joint_missing')
            low, high = lift_limits()
            if method == 'lift.set_target':
                target = params.get('target_height')
                if isinstance(target, bool) or not isinstance(target, (int,float)) or not math.isfinite(target) or not low <= target <= high:
                    raise ValueError('lift_target_outside_installed_limits')
                self.skills.assert_factory_idle()
                self.rpc.call('discovered', service, 'SetTargets', {'targets': [{'joint_id': LIFT_NATIVE_ID, 'position': target}]})
                return {'accepted': True}
            raw = self.rpc.call('discovered', service, 'ObserveStates', {'joint_ids': [LIFT_NATIVE_ID]})
            if 'current' not in raw:
                raise RuntimeError('lift_state_stale')
            states = raw['current'].get('states', [])
            joint = next((s for s in states if s.get('joint_id') == LIFT_NATIVE_ID), None)
            if joint is None or 'position' not in joint:
                raise RuntimeError('lift_measured_position_missing')
            position = float(joint['position'])
            if not math.isfinite(position):
                raise RuntimeError('lift_measured_position_invalid')
            if method == 'lift.hold':
                if not low <= position <= high:
                    raise ValueError('lift_hold_outside_model_hardware_limits')
                self.rpc.call('discovered', service, 'SetTargets', {'targets': [{'joint_id': LIFT_NATIVE_ID, 'position': position}]})
            return {**lift_identity(), 'position':position, 'source':LIFT_NATIVE_ID,
                    'limits_m':[low,high], 'within_limits':low <= position <= high}
        if method.startswith('skills.'):
            return self.skills.call(method, params)
        if method == 'battery.latest':
            raw = self.rpc.call('navigation', 'rosanext.system.grpc.PowerManager', 'GetBatteryStatus')['value']
            return {'available': True, 'soc_percent': raw.get('level'), 'charging': raw.get('charging'),
                    'raw': raw, 'units': {'soc_percent': '%', 'voltage': 'vendor_raw_unverified',
                                         'current': 'vendor_raw_unverified', 'temperature': 'vendor_raw_unverified'},
                    'source': 'navigation.PowerManager'}
        if method == 'estop.latest':
            return self._estop_status()
        if method == 'chassis.info':
            return self.rpc.call('navigation', CHASSIS, 'GetDeviceInfo')['ok']
        if method == 'chassis.status':
            reply = self.rpc.call('navigation', CHASSIS, 'ObserveStatus')
            if 'current' not in reply:
                raise RuntimeError('chassis_status_stale')
            return reply['current']
        if method in _CHASSIS_WRITES:
            return self._chassis_write(method, params, next(self._chassis_arrivals))
        if method == 'joints.start':
            return self.factory.start()
        if method == 'joints.stop':
            return self.factory.stop()
        if method == 'joints.latest':
            return self.factory.read()
        if method.startswith('camera.'):
            return self._camera(method, params)
        raise RuntimeError('native_method_not_yet_available: '+method)

    def _servo_interlocks(self):
        if (self.spatial.mapping_owned or self.spatial.mapping_restore_pending
                or self.spatial.invoke('Mapper', 'GetStatus').get('value', {}).get('state') != 'MAPPING_STATE_IDLE'):
            raise RuntimeError('base_servo_mapper_busy_or_unknown')
        for service, method, field in [('EStopControl', 'GetStatus', 'is_active'),
                                       ('PowerManager', 'GetBatteryStatus', 'charging')]:
            result = self.rpc.call('navigation', 'rosanext.system.grpc.' + service, method, timeout=.15)
            if result.get('value', {}).get(field) is not False:
                raise RuntimeError('base_servo_admission_blocked_' + field)

    def _unpark(self, session, params, arrival):
        # A single-use request is issued only by the read-only admission check.
        # The caller checks for pause/stop before committing it. No queued
        # request may outlive its original idle/health checks or a newer owner.
        request = self._park_request
        if (not session or not request or session != request[0] or self._drive_active
                or request[1] != self._last_chassis_write or arrival <= request[1]
                or params.get('confirm_motion') is not True):
            raise RuntimeError('base_servo_stale_unpark_request')
        self._park_request = None
        self._last_chassis_write = arrival
        _, _, previous, checked_at = request
        watchdog = params.get('watchdog_ms')
        if type(watchdog) is not int or not 20 <= watchdog <= 100:
            raise ValueError('invalid_unpark_watchdog')
        with self.spatial.lock:
            # Full checks just ran before the client cancellation checkpoint.
            # Keep the final write window narrow and re-read the parked state.
            if self.spatial.mapping_owned or self.spatial.mapping_restore_pending:
                raise RuntimeError('base_servo_mapper_busy_or_unknown')
            status = self.rpc.call('navigation', CHASSIS, 'ObserveStatus', timeout=.1).get('current', {})
            _stationary(status, (PARKED,))
            if _mode_stamp(status) != previous or not 0 <= time.monotonic() - checked_at <= .3:
                raise RuntimeError('base_servo_stale_unpark_request')
            # Parked -> Autonomous requires Drive, not Stop. Never accept
            # caller-supplied velocity, retry the write or reset an E-stop.
            self._servo_session = None
            self._unpark_pending = (session, previous)
            try:
                self.rpc.call('navigation', CHASSIS, 'Drive', {
                    'velocity': {'linear_x': 0., 'linear_y': 0., 'angular_z': 0.},
                    'watchdog_timeout': watchdog * 1_000_000}, timeout=.2)
            except FirmwareError:
                # A definitive firmware refusal differs from a lost reply.
                self._unpark_pending = None
                raise
            for attempt in range(8):
                if attempt:
                    time.sleep(.04)
                status = self.rpc.call('navigation', CHASSIS, 'ObserveStatus', timeout=.1).get('current', {})
                _stationary(status, (PARKED, AUTO))
                if status['mode'] == AUTO and _mode_stamp(status) > previous:
                    break
            else:
                raise RuntimeError('base_servo_autonomous_mode_unconfirmed')
            self.spatial.idle()
            self._servo_interlocks()
            status = self.call('chassis.status', {})
            _stationary(status, (AUTO,))
            if _mode_stamp(status) <= previous:
                raise RuntimeError('base_servo_autonomous_mode_unconfirmed')
            self._unpark_pending = None
            self._servo_session, self._servo_seq = session, 0
            self._drive_checked_at = checked_at
            return {'admitted': True, 'servo_session': session, 'chassis': status,
                    'factory_navigation_idle': True, 'mode_switched': True}

    def _reconcile_unpark(self, session, arrival):
        # Read-only recovery after a lost reply. The same write lock also
        # fences a timed-out unpark waiting in the executor. Never re-park
        # blindly or overwrite another operator's mode.
        pending = self._unpark_pending
        if not session or (pending and pending[0] != session) or self._drive_active:
            raise RuntimeError('base_servo_unpark_owner_mismatch')
        if self._park_request and self._park_request[0] == session:
            self._park_request = None
        self._last_chassis_write = max(arrival, self._last_chassis_write)
        # A delayed status update may follow a lost Drive reply. Poll only
        # unchanged, healthy snapshots, within the servo client's 1 s timeout.
        # Elapsed time and repeated reads alone cannot confirm that write.
        for attempt in range(1, 4):
            if attempt > 1:
                time.sleep(.04)
            reply = self.rpc.call('navigation', CHASSIS, 'ObserveStatus', timeout=.15)
            status = reply.get('current')
            if not isinstance(status, dict):
                raise RuntimeError('chassis_status_stale')
            _stationary(status, (PARKED, AUTO))
            stamp = _mode_stamp(status)
            if not pending or stamp > pending[1]:
                break
            if stamp < pending[1]:
                raise RuntimeError('base_servo_autonomous_mode_unconfirmed: chassis_timestamp_regressed')
        else:
            raise RuntimeError('base_servo_autonomous_mode_unconfirmed: chassis_timestamp_unchanged'
                               ' (3 次只读核验，底盘状态未更新，保留控制权)')
        if self._servo_session == session:
            self._servo_session = None
        self._unpark_pending = None
        return {'stationary': True, 'servo_session': session, 'chassis': status,
                'attempts': attempt}

    def _chassis_write(self, method, params, arrival):
        # HTTP 超时不取消后台 RPC。只串行化底盘写操作，读数和相机不等这个锁。
        session = params.get('servo_session')
        if 'servo_session' in params or 'servo_seq' in params:
            if not isinstance(session, str) or not session:
                raise ValueError('invalid_servo_session')
        with self._chassis_lock:
            if method == 'chassis.servo_reconcile':
                return self._reconcile_unpark(session, arrival)
            if self._unpark_pending:
                raise RuntimeError('base_servo_unpark_unconfirmed')
            if method == 'chassis.servo_unpark':
                return self._unpark(session, params, arrival)
            if session is None or method == 'chassis.servo_admit':
                if arrival < self._last_chassis_write:
                    return {'accepted': False, 'reason': 'stale_chassis_request'}
            if method == 'chassis.servo_admit':
                if params.get('confirm_motion') is not True:
                    raise ValueError('confirm_motion=true required for base_servo admission')
                if self._drive_active or (session and session == self._servo_session):
                    raise RuntimeError('chassis_servo_busy')
                checked_at = time.monotonic()
                self.spatial.idle()
                loco = session is not None and params.get('prepare_parked') is True
                if loco:
                    self._servo_interlocks()
                status = self.call('chassis.status', {})
                if loco:
                    stamp = _mode_stamp(status)
                if loco and status.get('mode') == PARKED:
                    _stationary(status, (PARKED,))
                    # The previous owner must not wake the parked chassis with
                    # a delayed, otherwise valid velocity during this handoff.
                    self._servo_session = None
                    self._park_request = (session, arrival, stamp, checked_at)
                    self._last_chassis_write = arrival
                    return {'admitted': False, 'servo_session': session, 'parked': True}
                _stationary(status, (AUTO,))
                self._park_request = None
                self._servo_session, self._servo_seq = session, 0
                self._last_chassis_write = arrival
                result = {'admitted': True, 'chassis': status, 'factory_navigation_idle': True}
                if session:
                    # 从检查开始计时，慢准入不会延长原有的 300 ms 复查间隔。
                    self._drive_checked_at = checked_at
                    result['servo_session'] = session
                return result

            # base_drive 不带伺服会话。MotionGate.claim_explicit 先暂停伺服并确认交权。
            # 此处只检查是否仍在驱动，不能靠 _drive_active 判断空闲会话是否已交权。
            legacy_takeover = session is None and method == 'chassis.drive' and not self._drive_active
            if session != self._servo_session and not legacy_takeover:
                if method == 'chassis.stop' and not self._drive_active:
                    return {'accepted': True, 'not_driver_owned': True}
                return {'accepted': False, 'reason': 'stale_servo_session'}
            if session:
                seq = params.get('servo_seq')
                if type(seq) is not int or seq <= self._servo_seq:
                    return {'accepted': False, 'reason': 'stale_servo_seq'}
                # 先登记再调用，超时也不能让更早的 Drive 越过本次 Stop。
                self._servo_seq = seq
            self._last_chassis_write = max(arrival, self._last_chassis_write)
            if method == 'chassis.stop':
                if (session or params.get('if_driver_owned')) and not self._drive_active:
                    return {'accepted': True, 'not_driver_owned': True}
                return self._stop_chassis()
            return self._drive_chassis(params, session)

    def _stop_chassis(self):
        self._drive_checked_at = float('-inf')
        self.rpc.call('navigation', CHASSIS, 'Stop')
        self._drive_active = False
        return {'accepted': True}

    def _drive_chassis(self, params, session):
        values = [params[k] for k in ('vx', 'vy', 'wz')]
        if any(isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) for v in values):
            raise ValueError('finite_velocity_required')
        watchdog = params['watchdog_ms']
        if type(watchdog) is not int or not 20 <= watchdog <= 1000:
            raise ValueError('watchdog_ms_out_of_range')
        expiry = params.get('expires_wall_ms')
        if session or expiry is not None:
            if isinstance(expiry, bool) or not isinstance(expiry, (int, float)) or not math.isfinite(expiry):
                raise ValueError('invalid_command_expiry')
        if session != self._servo_session or time.monotonic() - self._drive_checked_at > .3:
            self.spatial.idle()
            self._drive_checked_at = time.monotonic()
        options = {}
        if expiry is not None:
            remaining = int(expiry - time.time() * 1000)
            if remaining < 20:
                if self._drive_active:
                    self._stop_chassis()
                return {'accepted': False, 'expired': True}
            watchdog = min(watchdog, remaining)
            if session:
                # 限制厂商调用本身的等待时长，不能因重发而延长指令有效期。
                options['timeout'] = min(remaining, 3000) / 1000
        self._servo_session = session
        self._drive_active = True  # 超时也可能已经下发，须等 Stop 成功后再交权。
        self.rpc.call('navigation', CHASSIS, 'Drive', {'velocity': dict(zip(
            ('linear_x', 'linear_y', 'angular_z'), values)), 'watchdog_timeout': watchdog * 1_000_000}, **options)
        if session:
            return {'accepted': True, 'watchdog_ms': watchdog}
        return {'accepted': True}

    def _chest_panel(self, method, params=None):
        servo = 'rosanext.hardware.grpc.Servo'
        device = {'device_id': 'servo_chest_plate'}
        if method == 'chest_panel.status':
            limits = {}
            for side in ('lower', 'upper'):
                reply = self.rpc.call('motion', 'rosanext.hardware.grpc.BinarySensor',
                                      'GetTriggered', {'device_id': 'sensor_binary_chest_plate_' + side + '_limit'}, timeout=1)
                if type(reply.get('value')) is not bool:
                    raise RuntimeError('chest_panel_limit_feedback_missing')
                limits[side] = reply['value']
            raw = self.rpc.call('motion', servo, 'GetStatus', device, timeout=1)
            if 'value' not in raw:
                raise RuntimeError('chest_panel_servo_feedback_missing')
            # Upper can trigger before the factory closing sequence finishes.
            # Neither a switch nor the echoed servo position proves closure.
            state = ('fault' if all(limits.values()) else 'open_limit_reached' if limits['lower']
                     else 'closed_limit_reached' if limits['upper'] else 'unknown')
            return {'panel_state': state, 'open_limit': limits['lower'], 'closed_limit': limits['upper'],
                    'servo_reported': raw['value'], 'physical_stop_confirmed': False,
                    'fully_closed_confirmed': False}
        with self._chest_lock:
            if method == 'chest_panel.finish':
                target = (params or {}).get('target')
                if target not in ('open', 'close'):
                    raise ValueError('invalid_chest_panel_target')
                expected = 'open_limit_reached' if target == 'open' else 'closed_limit_reached'
                if self._chest_panel('chest_panel.status')['panel_state'] != expected:
                    raise RuntimeError('chest_panel_target_limit_lost')
                # A normal factory sequence ends itself. Sending Stop at the
                # first limit edge interrupted physical closing on this robot.
                self._chest_owned = False
                return {'accepted': True}
            if method == 'chest_panel.stop':
                if self._chest_owned:
                    self.rpc.call('motion', servo, 'Stop', device, timeout=1)
                    self._chest_owned = False
                return {'stop_acknowledged': True, 'physical_stop_confirmed': False}
            if method not in ('chest_panel.open', 'chest_panel.close'):
                raise ValueError('unknown_chest_panel_method')
            self.skills.assert_factory_idle()
            feedback = self._chest_panel('chest_panel.status')
            if feedback['panel_state'] == 'fault':
                raise RuntimeError('chest_panel_conflicting_limits')
            target = method.rsplit('.', 1)[1]
            if feedback['panel_state'] == ('open_limit_reached' if target == 'open' else 'closed_limit_reached'):
                return {'accepted': True, 'already_at_limit': True}
            # Exact factory settings-app MoveTo values; not a measured angle.
            # Mark ownership before RPC: a timeout can still deliver a command.
            self._chest_owned = True
            self.rpc.call('motion', servo, 'MoveTo', {**device, 'position': .01 if target == 'open' else -.01}, timeout=1)
            return {'accepted': True}

    def _estop_status(self):
        sources = {}
        def observe(name, read, active_key='estop'):
            try:
                value = read()
                if type(value.get(active_key)) is not bool:
                    raise ValueError('missing_safety_flag')
                sources[name] = {'available':True,'estop':value[active_key],
                                 'fault':value.get('fault') if type(value.get('fault')) is bool else None}
                return value
            except Exception:
                sources[name] = {'available':False,'estop':None,'fault':None,
                                 'reason':'feedback_unavailable_or_stale'}
                return None
        system = observe('system',lambda:self.rpc.call('navigation',
            'rosanext.system.grpc.EStopControl','GetStatus')['value'],'is_active')
        observe('chassis',lambda:self.rpc.call('navigation',CHASSIS,'ObserveStatus')['current'])
        service = 'rosa.hardware.grpc.JointControlService'
        try:
            ids = self.rpc.call('discovered',service,'GetJointIds')['ok']['value']
            if not ids or len(ids) != len(set(ids)):
                raise ValueError('invalid_joint_coverage')
            reply = self.rpc.call('discovered',service,'ObserveStatuses',{'joint_ids':ids})['current']
            statuses = reply['statuses']
            by_id = {s['joint_id']:s for s in statuses}
            if len(by_id) != len(statuses):
                raise ValueError('duplicate_joint_status')
            for joint_id in ids:
                observe('joint:'+joint_id,lambda ident=joint_id:by_id[ident])
        except Exception:
            sources['joints'] = {'available':False,'estop':None,'fault':None,
                                 'reason':'feedback_unavailable_or_stale'}
        # The installed native API exposes lift only. ROS joint positions do
        # not establish arm emergency-stop status; never infer safety from them.
        for side in ('left_arm','right_arm'):
            sources[side] = {'available':False,'estop':None,'fault':None,
                             'reason':'no_verified_arm_safety_source'}
        complete = all(s['available'] for s in sources.values())
        active = any(s['estop'] is True for s in sources.values())
        faults = [s['fault'] for s in sources.values()]
        return {'estop':True if active else False if complete else None,
                'fault':True if True in faults else False if all(v is False for v in faults) else None,
                'available':complete,'any_source_available':any(s['available'] for s in sources.values()),
                'coverage_complete':complete,'sources':sources,
                'trigger_sources':system.get('trigger_sources',[]) if system else [],
                'unknown_sources':[name for name,s in sources.items() if not s['available']],
                'timestamp_basis':'host_read_completion; sources_not_synchronized'}

    def _camera_lock(self, camera):
        # Both eyes share one device's firmware lifecycle, but a slow front
        # camera must not hold rear/ToF capture or lifecycle operations.
        with self.camera_lock:
            return self.camera_locks.setdefault(camera, threading.RLock())

    def _camera(self, method, params):
        camera = params.get('camera_id', 'camera-head-rgbd')
        stream = params.get('stream_id') or (params.get('streams') or [params.get('stream_type', 'color')])[0]
        if camera in CAMERAS:
            if method == 'camera.start':
                return self.factory.start(camera, params.get('stream_type', 'color'))
            if method == 'camera.capture_frame':
                if params.get('head_sync') is True:
                    frame = self.factory.read(camera, stream, head_sync=True)
                else:
                    frame = self.factory.read(camera, stream)
                stamp = frame.get('timing',{}).get('source_stamp_ns')
                if stamp is not None and stamp == params.get('after_stamp_ns'):
                    return {'frame_unchanged':True}
                return frame
            if method == 'camera.stop_streams':
                for stream in params.get('streams') or []:
                    self.factory.stop(camera, stream)
                return {'accepted': True}
            if method == 'camera.info':
                return {'camera_id': camera, 'source': 'existing_factory_rosbridge',
                        'streams': ['color', 'depth']}
            raise ValueError('unsupported_camera_operation')
        # Navigation-board cameras already exist as native gRPC services.
        if method == 'camera.info':
            return {'device': self.rpc.call('navigation', CAMERA, 'GetDeviceInfo', {'camera_id': camera})['ok'],
                    'profiles': self.rpc.call('navigation', CAMERA, 'ListSupportedStreamProfiles', {'camera_id': camera})['ok']['value']}
        if method == 'camera.start':
            with self._camera_lock(camera):
                profiles = self.rpc.call('navigation', CAMERA, 'ListSupportedStreamProfiles', {'camera_id': camera})['ok']['value']
                kind = params.get('stream_type', 'color').upper()
                viewpoint = params.get('viewpoint')
                candidates = [p['stream_id'] for p in profiles
                              if p['type'] == 'STREAM_TYPE_'+kind and
                              (not viewpoint or p['viewpoint'] == 'VIEWPOINT_'+viewpoint.upper())]
                requested = params.get('streams') or sorted(set(candidates))
                if not requested or len(requested) != 1:
                    raise ValueError('camera_stream_missing_or_ambiguous')
                status = self.rpc.call('navigation', CAMERA, 'ObserveStatus', {'camera_id': camera})
                current = status.get('current')
                if current is None:
                    raise RuntimeError('camera_status_stale')
                # Never close or stop streams which were already owned by vendor.
                opened = current['state'] in ('CAMERA_STATE_OPEN', 'CAMERA_STATE_STREAMING') if current.get('state') else None
                if opened is None:
                    raise RuntimeError('camera_open_state_unknown')
                if not opened:
                    self.opened_here.add(camera)
                    self.requested_streams.setdefault(camera, set())
                    self.rpc.call('navigation', CAMERA, 'Open', {'camera_id': camera})
                inherited = set(current.get('active_streams') or [])
                # SC1346 firmware produces the right eye only while both eyes
                # are enabled. Start the physical pair, publish only requested
                # eyes, and retain inherited vendor streams on final release.
                physical = set(requested)
                if camera in ('camera-chassis-front-stereo','camera-chassis-rear-stereo'):
                    physical.update(p['stream_id'] for p in profiles
                                    if p['type'] == 'STREAM_TYPE_COLOR' and
                                    p.get('viewpoint') in ('VIEWPOINT_LEFT','VIEWPOINT_RIGHT'))
                new_streams = physical-inherited
                # Retain ownership before RPC: a timeout may have started streams.
                # Explicit stop/close can then reconcile them without touching
                # streams inherited from the factory application.
                self.camera_streams.setdefault(camera, set()).update(new_streams)
                self.requested_streams.setdefault(camera, set()).update(requested)
                if new_streams:
                    self.rpc.call('navigation', CAMERA, 'StartStreams', {'camera_id': camera, 'stream_ids': sorted(new_streams)})
                calibration = self.rpc.call('navigation', CAMERA, 'ListCalibrations', {'camera_id': camera})['ok']['value']
                self.camera_calibrations[camera] = {c.get('stream_id'):c for c in calibration}
                return {'streams': requested}
        if method == 'camera.capture_frame':
            with self._camera_lock(camera):
                if stream not in self.requested_streams.get(camera, set()):
                    raise RuntimeError('camera_not_started')
            frame = self.rpc.call('navigation', CAMERA, 'CaptureFrame', {'camera_id': camera, 'stream_id': stream})['ok']
            data = frame.pop('data')
            frame['data_bytes'] = data if isinstance(data,bytes) else base64.b64decode(data,validate=True)
            frame['transport'] = {'source':'native_grpc','wire_encoding':'binary','raw_bytes':len(frame['data_bytes'])}
            # Firmware source defines nanoseconds (same SDK Timestamp contract),
            # retain raw timestamp too; mapping to Jetson wall time is unverified.
            frame['source_stamp_ns'] = int(frame['timestamp'])
            frame['timing'] = source_timing(frame)
            frame['camera_info_raw'] = self.camera_calibrations.get(camera,{}).get(stream)
            return frame
        if method == 'camera.stop_streams':
            with self._camera_lock(camera):
                remaining = self.requested_streams.get(camera, set()) - set(params.get('streams') or [])
                # Installed stereo firmware disrupts its other eye when one
                # stream is stopped. Retain owned hardware streams until the
                # last requested eye leaves; card publication still stops now.
                if remaining:
                    self.requested_streams[camera] = remaining
                    return {'accepted':True,'hardware_stop_deferred':True}
                owned = self.camera_streams.get(camera, set())
                if owned:
                    self.rpc.call('navigation', CAMERA, 'StopStreams', {'camera_id': camera, 'stream_ids': sorted(owned)})
                    self.camera_streams[camera].clear()
                self.requested_streams[camera] = set()
                if camera in self.opened_here:
                    self.rpc.call('navigation', CAMERA, 'Close', {'camera_id': camera})
                    self.opened_here.remove(camera)
                return {'accepted': True}
        raise ValueError('unsupported_camera_operation')

    def close(self):
        try:
            self._chest_panel('chest_panel.stop')
        except Exception as exc:
            print('[native-chest] cleanup failed: ' + type(exc).__name__, flush=True)
        self.factory.close()
        try:
            for camera, streams in list(self.requested_streams.items()):
                try:
                    self._camera('camera.stop_streams', {'camera_id': camera, 'streams': list(streams)})
                except Exception as exc:
                    print('[native-camera] cleanup failed: '+type(exc).__name__, flush=True)
        finally:
            self.rpc.close()
