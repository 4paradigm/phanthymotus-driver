"""Bridge the installed factory runtime without stopping vendor containers."""
from __future__ import annotations
import asyncio
import base64
import math
import os
import threading
import time
from factory_ros import CAMERAS, FactorySensors
from firmware_rpc import FirmwareRpc
from native_skills import NativeSkills
from joint_contract import ARM_JOINT_IDS, LIFT_NATIVE_ID, lift_limits, lift_identity
from spatial_backend import SpatialBackend,MapTags
from telemetry import source_timing

CHASSIS = 'rosa.hardware.grpc.Chassis'
CAMERA = 'rosa.hardware.grpc.CameraService'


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
        # Do not block the ROS reader or serialize camera frames behind status RPCs.
        return await asyncio.to_thread(self.call, method, params)

    def call(self, method, params):
        if method.startswith('chest_panel.'):
            return self._chest_panel(method, params)
        if method.startswith('spatial.'):
            return self.spatial.call(method,params)
        if method in ('lift.status', 'lift.hold', 'lift.set_target'):
            service = 'rosa.hardware.grpc.JointControlService'
            board = self.rpc.discover(service, LIFT_NATIVE_ID)
            ids = self.rpc.call(board, service, 'GetJointIds')['ok']['value']
            if LIFT_NATIVE_ID not in ids:
                raise RuntimeError('lift_joint_missing')
            low, high = lift_limits()
            if method == 'lift.set_target':
                target = params.get('target_height')
                if isinstance(target, bool) or not isinstance(target, (int,float)) or not math.isfinite(target) or not low <= target <= high:
                    raise ValueError('lift_target_outside_installed_limits')
                self.skills.assert_factory_idle()
                self.rpc.call(board, service, 'SetTargets', {'targets': [{'joint_id': LIFT_NATIVE_ID, 'position': target}]})
                return {'accepted': True}
            raw = self.rpc.call(board, service, 'ObserveStates', {'joint_ids': [LIFT_NATIVE_ID]})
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
                self.rpc.call(board, service, 'SetTargets', {'targets': [{'joint_id': LIFT_NATIVE_ID, 'position': position}]})
            return {**lift_identity(), 'position':position, 'source':LIFT_NATIVE_ID,
                    'limits_m':[low,high], 'within_limits':low <= position <= high}
        if method.startswith('arm_joint.'):
            return self._arm_joint(method, params)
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
        if method == 'chassis.servo_admit':
            if params.get('confirm_motion') is not True:
                raise ValueError('confirm_motion=true required for base_servo admission')
            self.spatial.idle()
            status=self.call('chassis.status',{})
            if (status.get('mode')!='CHASSIS_MODE_AUTONOMOUS' or status.get('moving') is not False
                    or status.get('estop') is not False or status.get('fault') is not False):
                raise RuntimeError('base_servo_requires_stationary_healthy_autonomous_chassis')
            return {'admitted':True,'chassis':status,'factory_navigation_idle':True}
        if method == 'chassis.drive':
            values = [params[k] for k in ('vx', 'vy', 'wz')]
            if any(isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) for v in values):
                raise ValueError('finite_velocity_required')
            watchdog = params['watchdog_ms']
            if type(watchdog) is not int or not 20 <= watchdog <= 1000:
                raise ValueError('watchdog_ms_out_of_range')
            if time.monotonic()-self._drive_checked_at > .3:
                self.spatial.idle()
                self._drive_checked_at = time.monotonic()
            expiry=params.get('expires_wall_ms')
            if expiry is not None:
                if isinstance(expiry,bool) or not isinstance(expiry,(int,float)) or not math.isfinite(expiry):
                    raise ValueError('invalid_command_expiry')
                remaining=int(expiry-time.time()*1000)
                if remaining<20:
                    if self._drive_active:
                        self.call('chassis.stop',{'if_driver_owned':True})
                    return {'accepted':False,'expired':True}
                watchdog=min(watchdog,remaining)
            self._drive_active=True  # a timeout may still have delivered the command
            self.rpc.call('navigation', CHASSIS, 'Drive', {'velocity': dict(zip(
                ('linear_x', 'linear_y', 'angular_z'), values)), 'watchdog_timeout': watchdog*1_000_000})
            return {'accepted': True}
        if method == 'chassis.stop':
            if params.get('if_driver_owned') and not self._drive_active:
                return {'accepted':True,'not_driver_owned':True}
            self._drive_checked_at = float('-inf')
            self.rpc.call('navigation', CHASSIS, 'Stop')
            self._drive_active=False
            return {'accepted': True}
        if method == 'joints.start':
            return self.factory.start()
        if method == 'joints.stop':
            return self.factory.stop()
        if method == 'joints.latest':
            return self.factory.read()
        if method.startswith('camera.'):
            return self._camera(method, params)
        raise RuntimeError('native_method_not_yet_available: '+method)

    def _arm_board(self):
        board = getattr(self, '_arm_joint_board', None)
        if board is None:
            service = 'rosa.hardware.grpc.JointControlService'
            try:
                board = self.rpc.discover(service, ARM_JOINT_IDS[0])
            except RuntimeError as exc:
                raise RuntimeError('arm_joint_unavailable: '+str(exc)) from exc
            ids = self.rpc.call(board, service, 'GetJointIds')['ok']['value']
            missing = [joint for joint in ARM_JOINT_IDS if joint not in ids]
            if missing:
                raise RuntimeError('arm_joints_missing: '+','.join(missing))
            self._arm_joint_board = board
        return board

    def _arm_joint(self, method, params):
        service = 'rosa.hardware.grpc.JointControlService'
        board = self._arm_board()
        try:
            if method in ('arm_joint.states', 'arm_joint.statuses'):
                kind = 'States' if method.endswith('states') else 'Statuses'
                raw = self.rpc.call(board, service, 'Observe'+kind, {'joint_ids': ARM_JOINT_IDS})
                if 'current' not in raw:
                    raise RuntimeError('arm_'+kind.lower()+'_stale')
                group = raw['current'].get('states' if kind == 'States' else 'statuses', [])
                if kind == 'States':
                    return {state['joint_id']: state['position'] for state in group if 'position' in state}
                return {state['joint_id']: {key: state.get(key) for key in ('enabled', 'estop', 'fault', 'moving')}
                        for state in group}
            if method in ('arm_joint.enable', 'arm_joint.disable', 'arm_joint.set_targets'):
                self.skills.assert_factory_idle()
            if method in ('arm_joint.enable', 'arm_joint.disable'):
                self.rpc.call(board, service, 'Enable' if method.endswith('enable') else 'Disable',
                              {'joint_ids': ARM_JOINT_IDS})
                return {'accepted': True}
            if method == 'arm_joint.hold':
                measured = self._arm_joint('arm_joint.states', {})
                if len(measured) != len(ARM_JOINT_IDS) or any(not math.isfinite(value) for value in measured.values()):
                    raise RuntimeError('arm_measured_position_invalid')
                params = {'targets': [{'joint_id': joint, 'position': measured[joint]} for joint in ARM_JOINT_IDS]}
            if method in ('arm_joint.set_targets', 'arm_joint.hold'):
                targets = params.get('targets')
                if (not isinstance(targets, list) or not targets or
                        any(not isinstance(target, dict) or target.get('joint_id') not in ARM_JOINT_IDS or
                            isinstance(target.get('position'), bool) or not isinstance(target.get('position'), (int, float)) or
                            not math.isfinite(target['position']) for target in targets)):
                    raise ValueError('arm_targets_invalid')
                self.rpc.call(board, service, 'SetTargets', {'targets': targets})
                return {'accepted': True}
            raise RuntimeError('native_method_not_yet_available: '+method)
        except Exception:
            # The provider may have restarted on another port; resolve it again next time.
            self._arm_joint_board = None
            raise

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
        def observe_group(owner, failure_key):
            try:
                board = self.rpc.discover(service,owner)
                ids = self.rpc.call(board,service,'GetJointIds')['ok']['value']
                if owner not in ids or len(ids) != len(set(ids)):
                    raise ValueError('invalid_joint_coverage')
                reply = self.rpc.call(board,service,'ObserveStatuses',{'joint_ids':ids})['current']
                statuses = reply['statuses']
                by_id = {s['joint_id']:s for s in statuses}
                if set(by_id) != set(ids):
                    raise ValueError('duplicate_joint_status')
                for joint_id in ids:
                    observe('joint:'+joint_id,lambda ident=joint_id:by_id[ident])
                return ids
            except Exception:
                if failure_key:
                    sources[failure_key] = {'available':False,'estop':None,'fault':None,
                                            'reason':'feedback_unavailable_or_stale'}
                return []
        observe_group(LIFT_NATIVE_ID,'joints')
        arm_ids = observe_group(ARM_JOINT_IDS[0],None)
        # Arm emergency-stop status comes only from the native joint status
        # flags; ROS joint positions never establish it.
        for side,prefix in (('left_arm','joint-l-'),('right_arm','joint-r-')):
            members = [sources.get('joint:'+joint) for joint in arm_ids if joint.startswith(prefix)]
            if len(members) == 7 and all(member and member['available'] for member in members):
                sources[side] = {'available':True,'estop':any(member['estop'] for member in members),
                                 'fault':any(member['fault'] for member in members)}
            else:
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
