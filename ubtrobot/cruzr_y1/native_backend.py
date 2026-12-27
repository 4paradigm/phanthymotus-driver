"""Bridge the installed factory runtime without stopping vendor containers."""
from __future__ import annotations
import asyncio
import base64
import math
import os
import threading
import time
from factory_ros import CAMERAS, FactorySensors
from firmware_rpc import FirmwareRpc, rpc_options
from native_skills import NativeSkills
from joint_contract import LIFT_NATIVE_ID, lift_limits, lift_identity
from spatial_backend import SpatialBackend,MapTags
from telemetry import ReaderSessionLost, header_stamp_ns, odom_motion, source_timing

CHASSIS = 'rosa.hardware.grpc.Chassis'
CAMERA = 'rosa.hardware.grpc.CameraService'


class _DriveAborted(RuntimeError):
    """A servo frame lost its lease or was cancelled before transmission."""


class _DriveTimeout(TimeoutError):
    """asyncio copies bare TimeoutError across thread hops, losing its diagnostics."""


class _DriveTiming:
    """Per-write diagnostics only. Never read by admission or budget checks."""

    def __init__(self):
        self.deadline = None
        self.stages = {}

    def start(self, expiry, deadline):
        self.expiry, self.deadline = expiry, deadline
        self.started = self.since = time.monotonic()
        self.initial_ms = min(expiry-time.time()*1000, deadline-self.started*1000)
        self.current = 'entry'

    def enter(self, name):
        now = time.monotonic()
        self.stages[self.current] = round((now-self.since)*1000,3)
        self.current, self.since = name, now

    def report(self):
        now = time.monotonic()
        self.stages[self.current] = round((now-self.since)*1000,3)
        remaining = min(self.expiry-time.time()*1000, self.deadline-now*1000)
        return dict(stage=self.current,stages_ms=self.stages,elapsed_ms=round((now-self.started)*1000,3),
                    initial_ms=round(self.initial_ms,3),remaining_ms=round(remaining,3))


class NativeBackend:
    def __init__(self, snapshots, rpc=None, factory=None, *, odom_clock_error_bound_ms=None):
        self.snapshots = snapshots
        self.odom_clock_error_bound_ms = odom_clock_error_bound_ms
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
        self._chassis_lock = threading.RLock()
        self._cancel_lock = threading.Lock()
        self._cancel_through = 0
        # The supervisor and its loopback reader share the same monotonic
        # clock. The parent issues each servo_id from that clock in ns.
        self._reader_started_ns = time.monotonic_ns()
        self._servo_id = self._servo_seq = 0
        self._servo_stop_seq = self._servo_stop_basis = None
        self._servo_limits = self._braked_at = None
        self._feedback_wait = None
        self._chest_lock = threading.RLock()
        self._chest_owned = False

    def health(self):
        return {**self.snapshots.health(), 'backend': 'external_ros_factory',
                'control_available': True,
                'capabilities': ['battery', 'joints', 'chassis', 'estop', 'factory_rgbd', 'navigation_cameras'],
                'motion_hardware_validated': False}

    async def dispatch(self, method, params):
        if method == 'chassis.cancel_pending':
            # This only invalidates a pending frame. Never queue it behind
            # the blocking vendor calls occupying the executor.
            return self.call(method,params)
        if method in self.snapshots.METHODS or method in ('lidar.start', 'lidar.stop'):
            return await self.snapshots.dispatch(method, params)
        if method == 'joints.latest':
            # This is a local cached snapshot, not a blocking vendor call. Keep
            # joint telemetry out of the pool occupied by camera/network I/O.
            return self.factory.read()
        # Do not block the ROS reader or serialize camera frames behind status RPCs.
        return await asyncio.to_thread(self.call, method, params)

    def call(self, method, params, *, budget=None):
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
            raw = self.rpc.call('navigation', 'rosanext.system.grpc.PowerManager', 'GetBatteryStatus',
                                **rpc_options(budget))['value']
            return {'available': True, 'soc_percent': raw.get('level'), 'charging': raw.get('charging'),
                    'raw': raw, 'units': {'soc_percent': '%', 'voltage': 'vendor_raw_unverified',
                                         'current': 'vendor_raw_unverified', 'temperature': 'vendor_raw_unverified'},
                    'source': 'navigation.PowerManager'}
        if method == 'estop.latest':
            return self._estop_status()
        if method == 'chassis.info':
            return self.rpc.call('navigation', CHASSIS, 'GetDeviceInfo')['ok']
        if method in ('chassis.servo_admit','chassis.drive','chassis.stop',
                      'chassis.cancel_pending','chassis.status'):
            # Check before cancellation, admission or consulting firmware.
            # A fresh handoff ID cannot legitimize a previous reader's owner.
            for ident in (params.get('servo_id'),params.get('handoff_from')):
                if type(ident) is int and 0 < ident <= self._reader_started_ns:
                    raise ReaderSessionLost(
                        f'base_servo_reader_session_lost servo_id={ident} reader_started_ns={self._reader_started_ns} '
                        '原会话早于当前 reader，停车状态未知。请立即按现场安全流程停车并核实，'
                        '禁止续动。旧会话无法重试，须经授权人工恢复。')
            if (method == 'chassis.servo_admit' and type(params.get('servo_id')) is int
                    and params['servo_id'] > time.monotonic_ns()):
                raise ValueError('base_servo_invalid_session')
        if method == 'chassis.status' and 'servo_id' in params:
            # Checking a completed brake never issues a second Stop. Recheck
            # both live status and odometry for this exact session and write.
            with self._chassis_lock:
                ident, seq = params.get('servo_id'),params.get('write_seq')
                if (type(ident) is not int or ident != self._servo_id or type(seq) is not int
                        or seq != self._servo_stop_seq or seq != self._servo_seq or not self._servo_limits
                        or self._drive_active or self._braked_at is not None):
                    raise RuntimeError('base_servo_stop_not_current')
                status = self.call('chassis.status',{})
                if status.get('moving') is not False:
                    raise RuntimeError('base_servo_stop_status_unconfirmed')
                return dict(status,servo_id=ident,write_seq=seq,
                            measured=self._servo_speed(self._servo_limits,True))
        if method == 'chassis.status':
            reply = self.rpc.call('navigation', CHASSIS, 'ObserveStatus', **rpc_options(budget))
            if 'current' not in reply:
                raise RuntimeError('chassis_status_stale')
            return reply['current']
        if method == 'chassis.cancel_pending' or (method == 'chassis.stop' and 'servo_id' in params):
            # Invalidate older writes before waiting for the chassis lane.
            # The actual brake remains ordered by _chassis_lock and write_seq.
            ident, seq = params.get('servo_id'), params.get('write_seq')
            with self._cancel_lock:
                if (type(ident) is not int or ident <= 0 or ident != self._servo_id
                        or type(seq) is not int or seq <= 0):
                    raise RuntimeError('base_servo_stale_or_unadmitted_write')
                cutoff = seq if method == 'chassis.cancel_pending' else seq-1
                self._cancel_through = max(self._cancel_through,cutoff)
                if method == 'chassis.cancel_pending':
                    return {'cancelled_through':self._cancel_through}
        if method in ('chassis.servo_admit','chassis.drive','chassis.stop'):
            with self._chassis_lock:
                timing = _DriveTiming() if method=='chassis.drive' and 'servo_id' in params else None
                try:
                    result = self._chassis_write(method, params, timing)
                except _DriveAborted as exc:
                    result = {'accepted':False, str(exc):True}
                except Exception as exc:
                    if timing and timing.deadline is not None:
                        if type(exc) is TimeoutError:
                            timeout = _DriveTimeout(*exc.args)
                            timeout.drive_timing = timing.report()
                            raise timeout from exc
                        exc.drive_timing = timing.report()
                    raise
                if timing:
                    result['drive_timing'] = timing.report()
                return result
        if method == 'joints.start':
            return self.factory.start()
        if method == 'joints.stop':
            return self.factory.stop()
        if method == 'joints.latest':
            return self.factory.read()
        if method.startswith('camera.'):
            return self._camera(method, params)
        raise RuntimeError('native_method_not_yet_available: '+method)

    def _wait_for_feedback(self, after):
        # Called under the chassis lock, after any actual Stop has returned.
        # A newer stop can supersede this wait. Never let the old waiter
        # finalize a brake or handoff against a different write or session.
        ticket = object()
        self._feedback_wait = ticket
        self._chassis_lock.release()
        try:
            self.snapshots.servo_snapshot(after[0])
        finally:
            self._chassis_lock.acquire()
            current = self._feedback_wait is ticket
            if current:
                self._feedback_wait = None
        if not current:
            raise RuntimeError('base_servo_feedback_superseded')

    def _servo_speed(self, limits, stationary, after=None):
        # /odom is nav_msgs/Odometry. Its twist is SI in child_frame_id, not
        # the pose frame in header.frame_id. Require both receipt and source.
        # Re-read after reacquiring the lock. A sample seen while waiting may
        # have expired, conflicted or been replaced before we can commit.
        sample, receipt_age, max_age = self.snapshots.servo_snapshot(after[0] if after else None,wait=False)
        motion = odom_motion(sample)
        if motion['frame'] not in ('base_link', 'base_footprint'):
            raise RuntimeError('base_servo_unknown_odometry_body_frame')
        stamp = header_stamp_ns(sample.get('header'))
        if stamp is None:
            raise RuntimeError('base_servo_invalid_odometry_stamp age_ms=unknown')
        # A source timestamp alone does not establish a common time base.
        # Only a deployment with verified synchronized clocks may declare a
        # residual error bound. Never infer an offset from packet arrivals.
        now = time.time_ns()
        bound = self.odom_clock_error_bound_ms
        if type(bound) not in (float,int) or not 0 <= bound < max_age:
            raise RuntimeError('base_servo_odom_clock_unverified age_ms=unknown '
                               f'receive_age_ms={receipt_age:.2f} stamp_ns={stamp} reader_unix_ns={now} '
                               f'require external_ros.odom_clock_error_bound_ms in [0,{max_age})')
        if after and stamp - after[1] <= bound*1e6:
            raise RuntimeError(f'base_servo_pre_stop_odometry stamp_ns={stamp} '
                               f'brake_ns={after[1]} clock_error_bound_ms={bound}')
        age = (now - stamp) / 1e6
        vx, vy, wz = motion['vx'], motion['vy'], motion['wz']
        speed, angular = (0.,0.) if stationary else limits
        detail = (f'vx={vx} vy={vy} m/s wz={wz} rad/s age_ms={age:.2f} receive_age_ms={receipt_age:.2f} '
                  f'stamp_ns={stamp} reader_unix_ns={now} clock_error_bound_ms={bound} '
                  f'linear_limit={speed} angular_limit={angular}')
        if any(v is None for v in (vx,vy,wz)):
            raise RuntimeError('base_servo_missing_speed ' + detail)
        if any(type(v) not in (float,int) or not math.isfinite(v) for v in (vx,vy,wz)):
            raise RuntimeError('base_servo_invalid_speed ' + detail)
        if age < bound:
            raise RuntimeError('base_servo_odom_clock_conflict possible_future_sample ' + detail)
        if not (0 <= receipt_age < max_age and age + bound < max_age):
            raise RuntimeError(f'base_servo_stale_speed max_age_ms={max_age} ' + detail)
        if math.hypot(vx,vy) > speed or abs(wz) > angular:
            reason = 'stationary_feedback_conflict' if stationary else 'measured_speed_exceeded'
            raise RuntimeError('base_servo_' + reason + ' ' + detail)
        return {'vx':vx, 'vy':vy, 'wz':wz, 'stamp_ns':stamp, 'age_ms':age, 'receive_age_ms':receipt_age,
                'units':{'linear':'m/s','angular':'rad/s'}, 'source':'/odom',
                'clock_error_bound_ms':bound, 'max_sample_age_ms':age + bound,'max_age_ms':max_age,
                'clock_mapping':'deployment_declared', 'frame':sample['child_frame_id']}

    def _servo_conditions(self, status, limits, budget=None, *, after=None, timing=None):
        if (status.get('mode') != 'CHASSIS_MODE_AUTONOMOUS' or status.get('estop') is not False
                or status.get('fault') is not False or type(status.get('moving')) is not bool):
            raise RuntimeError('base_servo_chassis_health_or_mode_changed')
        if not self._drive_active and status['moving']:
            raise RuntimeError('base_servo_chassis_already_moving')
        if timing:
            timing.enter('estop')
        emergency = self.rpc.call('navigation','rosanext.system.grpc.EStopControl','GetStatus',
                                  **rpc_options(budget))['value']
        if emergency.get('is_active') is not False:
            raise RuntimeError('base_servo_system_estop_active_or_unknown')
        if timing:
            timing.enter('battery')
        battery = self.call('battery.latest', {}, budget=budget)
        level = battery['soc_percent']
        if type(level) is not int or not 0 < level <= 100 or battery['charging'] is not False:
            raise RuntimeError('base_servo_battery_unknown_empty_or_charging')
        if timing:
            timing.enter('odometry')
        if after:
            self._wait_for_feedback(after)
        measured = self._servo_speed(limits, not status['moving'], after)
        return dict(measured, soc_percent=level)

    def _chassis_write(self, method, params, timing):
        ident = params.get('servo_id')
        servo = 'servo_id' in params
        if servo and (type(ident) is not int or ident <= 0):
            raise ValueError('base_servo_invalid_session')
        if self._feedback_wait is not None and method != 'chassis.stop':
            raise RuntimeError('base_servo_feedback_pending')
        if method == 'chassis.servo_admit':
            if params.get('confirm_motion') is not True:
                raise ValueError('confirm_motion=true required for base_servo admission')
            if self._drive_active or self._braked_at is not None or (servo and ident <= self._servo_id):
                raise RuntimeError('base_servo_session_conflict')
            after = None
            if 'handoff_from' in params:
                previous, last = params['handoff_from'], params.get('handoff_seq')
                if (not servo or params.get('takeover_servo') is not True or not self._servo_limits
                        or type(previous) is not int or previous != self._servo_id
                        or type(last) is not int or last != self._servo_seq
                        or (last and last != self._servo_stop_seq) or not self._servo_stop_basis):
                    raise RuntimeError('base_servo_unconfirmed_handoff')
                # The previous session is idle under _chassis_lock. Require a
                # separate, newer body-speed observation before issuing a token.
                after = (time.monotonic(),time.time_ns())
            self.spatial.idle()
            status=self.call('chassis.status',{})
            if (status.get('mode')!='CHASSIS_MODE_AUTONOMOUS' or status.get('moving') is not False
                    or status.get('estop') is not False or status.get('fault') is not False):
                raise RuntimeError('base_servo_requires_stationary_healthy_autonomous_chassis')
            result = {'admitted':True,'chassis':status,'factory_navigation_idle':True}
            if servo:
                limits = params.get('linear_limit'), params.get('angular_limit')
                if not all(type(v) in (float,int) and math.isfinite(v) and v > 0 for v in limits):
                    raise ValueError('base_servo_bad_limits')
                if after and limits != self._servo_limits:
                    raise ValueError('base_servo_handoff_limits_changed')
                result.update(servo_id=ident, measured=self._servo_conditions(status, limits,after=after))
                if after:
                    result.update(handoff_from=previous,handoff_seq=last,
                                  stop_basis=self._servo_stop_basis)
                with self._cancel_lock:
                    self._servo_id, self._servo_seq, self._cancel_through = ident, 0, 0
                self._servo_stop_seq = None
                self._servo_stop_basis = 'no_write'
                self._servo_limits, self._braked_at = limits, None
            return result

        # The I/O lock in the parent process cannot cancel worker jobs on an
        # HTTP timeout. Order writes again where the actual firmware RPC runs.
        if servo:
            seq = params.get('write_seq')
            if (ident != self._servo_id or not self._servo_limits
                    or type(seq) is not int or seq <= self._servo_seq):
                raise RuntimeError('base_servo_stale_or_unadmitted_write')
            self._servo_seq = seq
        elif self._servo_limits:
            if self._drive_active or self._braked_at is not None:
                raise RuntimeError('base_servo_chassis_in_use')
            self._servo_limits = None  # base_drive taking over a stopped chassis

        if method == 'chassis.stop':
            # Only a stop that passed the ownership and sequence checks may
            # supersede the earlier wait. Keep its physical brake receipt.
            self._feedback_wait = None
            result = {'accepted': True}
            if self._drive_active or not (servo or params.get('if_driver_owned')):
                self._drive_checked_at = float('-inf')
                self.rpc.call('navigation', CHASSIS, 'Stop')
                self._drive_active = False
                if servo:
                    self._braked_at = time.monotonic(), time.time_ns()
            elif not servo:
                result['not_driver_owned'] = True
            if servo:
                if self._braked_at is not None:
                    self._wait_for_feedback(self._braked_at)
                if self.call('chassis.status',{}).get('moving') is not False:
                    raise RuntimeError('base_servo_stop_status_unconfirmed')
                result['measured'] = self._servo_speed(self._servo_limits, True, self._braked_at)
                # A cancelled preflight advances the ordering fence but never
                # reaches firmware. A previously sent brake, including one
                # awaiting feedback on explicit retry, must keep its own basis.
                if self._braked_at is not None:
                    self._servo_stop_basis = 'confirmed_stop'
                if self._servo_stop_basis is None:
                    raise RuntimeError('base_servo_stop_unconfirmed')
                self._braked_at = None
                self._servo_stop_seq = seq
                result.update(servo_id=ident,write_seq=seq,stop_basis=self._servo_stop_basis,
                              not_driver_owned=self._servo_stop_basis == 'no_write')
            return result

        if self._braked_at is not None:
            raise RuntimeError('base_servo_stop_feedback_unconfirmed')
        values = [params[k] for k in ('vx','vy','wz')]
        if any(type(v) not in (int,float) or not math.isfinite(v) for v in values):
            raise ValueError('finite_velocity_required')
        watchdog = params['watchdog_ms']
        if type(watchdog) is not int or not 20 <= watchdog <= 1000:
            raise ValueError('watchdog_ms_out_of_range')
        expiry = params.get('expires_wall_ms')
        result, options = {'accepted':True}, {}
        if expiry is not None and (type(expiry) not in (int,float) or not math.isfinite(expiry)):
            raise ValueError('invalid_command_expiry')
        if servo:
            mono = params.get('expires_mono_ms')
            if expiry is None or type(mono) not in (float,int) or not math.isfinite(mono):
                raise ValueError('base_servo_missing_deadline')
            if math.hypot(*values[:2]) > self._servo_limits[0] or abs(values[2]) > self._servo_limits[1]:
                raise ValueError('base_servo_speed_exceeded')
            deadline = min(mono,time.monotonic()*1000+300)
            timing.start(expiry,deadline)

            def budget():
                with self._cancel_lock:
                    if seq <= self._cancel_through:
                        raise _DriveAborted('cancelled')
                left = min(expiry-time.time()*1000, deadline-time.monotonic()*1000)
                if left < 20:
                    raise _DriveAborted('expired')
                return left/1000

            budget()
            # A workflow or navigation task can start between servo writes,
            # including after handoff. Only legacy drives reuse an idle check.
            timing.enter('workflow')
            self.spatial.idle(budget=budget,timing=timing)
        elif time.monotonic()-self._drive_checked_at > .3:
            self.spatial.idle()
            self._drive_checked_at = time.monotonic()
        if servo:
            timing.enter('chassis')
            status = self.call('chassis.status',{},budget=budget)
            result['measured'] = self._servo_conditions(status,self._servo_limits,budget,timing=timing)
        if expiry is not None:
            remaining = int(expiry-time.time()*1000)
            if servo:
                timing.enter('drive')
                options = rpc_options(budget)
                remaining = int(options['timeout']*1000)
            if remaining < 20:
                if self._drive_active and not servo:
                    self.call('chassis.stop',{'if_driver_owned':True})
                return {'accepted':False,'expired':True}
            watchdog = min(watchdog,remaining)
        active_before = self._drive_active
        basis_before = self._servo_stop_basis
        if servo:
            self._servo_stop_basis = None
        self._drive_active = True  # a timeout may still have delivered the command
        try:
            self.rpc.call('navigation', CHASSIS, 'Drive', {'velocity': dict(zip(
                ('linear_x', 'linear_y', 'angular_z'), values)), 'watchdog_timeout': watchdog*1_000_000}, **options)
        except _DriveAborted:
            # Only the pre-send deadline check can prove nothing was sent.
            self._drive_active = active_before
            self._servo_stop_basis = basis_before
            raise
        return result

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
