"""G1_23 arm execution: no IK or collision path search in the actuator loop.

An optional point lease callback validates its measured pose before output.

The reduced gravity model follows the frozen Unitree G1_23 implementation;
see motion/README.md#来源与迁移边界 for Apache-2.0 source provenance. SDK and Pinocchio
imports are lazy. Construction and offline tests do not connect to a robot.
"""
from collections import OrderedDict
from contextlib import contextmanager
import copy
import hashlib
import hmac
import json
import logging
import math
from pathlib import Path
import re
import secrets
import threading
import time
import xml.etree.ElementTree as ET

from common.motion.envelope import MotionEnvelope
from common.motion.protocol import validate, validate_descriptor, vector

JOINT_NAMES = tuple(f'{s}_{j}_joint' for s in ('left', 'right') for j in
                   ('shoulder_pitch', 'shoulder_roll', 'shoulder_yaw', 'elbow', 'wrist_roll'))
MOTOR_IDS = (15, 16, 17, 18, 19, 22, 23, 24, 25, 26)
LOCKED_MOTOR_IDS = tuple(range(13))
LOCKED_NAMES = tuple(f'{s}_{j}_joint' for s in ('left', 'right') for j in
                    ('hip_pitch', 'hip_roll', 'hip_yaw', 'knee', 'ankle_pitch', 'ankle_roll')) + ('waist_yaw_joint',)
PROFILE = 'unitree_g1_23_dual_arm_relative_v1'


def require_directional_standing(guard):
    """Check the point owner's mode/feedback result without changing modes."""
    state = guard()
    if isinstance(state, dict) and state.get('stationary') is True:
        return
    reason = str(state.get('reason', 'unavailable')) if isinstance(state, dict) else 'invalid'
    raise ValueError('directional_not_stationary:' + reason)


class GravityCompensation:
    """Private Pinocchio Data; RNEA(q_final, 0, 0), without CasADi/IK."""
    def __init__(self, profile, model_path):
        import numpy as np
        import pinocchio as pin
        model = pin.buildModelFromUrdf(str(model_path))
        locked = profile['locked_joints']
        if set(locked) != set(LOCKED_NAMES):
            raise ValueError('g1_locked_joint_mapping')
        q = pin.neutral(model)
        for name, value in locked.items():
            if not model.existJointName(name): raise ValueError('g1_locked_joint_missing')
            i = model.joints[model.getJointId(name)].idx_q
            if (type(value) not in (int, float) or not math.isfinite(value)
                    or not model.lowerPositionLimit[i] <= value <= model.upperPositionLimit[i]):
                raise ValueError('g1_locked_joint_limit')
            q[i] = value
        self.model = pin.buildReducedModel(model, [model.getJointId(n) for n in LOCKED_NAMES], q)
        if self.model.nq != 10 or self.model.nv != 10 or tuple(self.model.names)[1:] != JOINT_NAMES:
            raise ValueError('g1_gravity_model_mismatch')
        self.data, self.pin, self.np = self.model.createData(), pin, np
        self.zero = np.zeros(10)

    def __call__(self, q):
        return self.pin.rnea(self.model, self.data, self.np.asarray(q), self.zero, self.zero).tolist()


class ArmStreamExecutor:
    def __init__(self, cfg, namespace, arm_client, *, legacy_busy=lambda: False,
                 snapshot=None, channel=None, gravity=None, clock=time.monotonic_ns, low_state=None):
        if not re.fullmatch(r'[A-Za-z][A-Za-z0-9_]{0,63}', namespace):
            raise ValueError('invalid_robot_namespace')
        if snapshot is not None and low_state is not None:
            raise ValueError('shared_lowstate_requires_live_safety_checks')
        self.cfg, self.ns, self.arm_client = cfg, namespace, arm_client
        self.gate, self.clock = self, clock
        self.lock = threading.RLock()
        self._feedback_lock = threading.Lock()
        self._management_lock = threading.RLock()
        self._cancelled_management = {}
        self._management_receipt = None
        self._legacy_lock = threading.Lock()
        self._legacy_busy, self._legacy_pending = legacy_busy, False
        self._snapshot_provider, self._channel = snapshot, channel
        self._low_state = low_state
        self._gravity_override, self._gravity = gravity, gravity
        self._feedback = {'q': [], 'dq': [], 'arm_ns': 0, 'fault': True}
        self._source_tick = None
        self._source_time_ns = None
        # Bumped on feedback gaps and mode changes; teaching previews bind it.
        self._feedback_epoch = 0
        self._subscriber = None
        self._fsm_subscriber = self._arm_observer = None
        self._fsm = {'arm_ns': 0}
        self._observer_started_ns = None
        self._closed = threading.Event()
        self._thread = None
        self._rpc_thread = None
        self._publisher = None
        self.motion_control = None
        self.profile = None
        self.profile_sha256 = None
        self.profile_error = 'calibration_missing'
        self._model_path = None
        self.limits, self.torque_limits, self.velocity = [], [], 1.
        self.boot_id = secrets.token_hex(16)
        self.session_id = self.secret = None
        self.seq = self.applied_seq = self._epoch = -1
        self.state, self.reason = 'idle', None
        self.latest, self.last_q = None, None
        self.record_sink = None
        self.replay_deadline_ns = None
        self.last_emit = self.clock()
        self._proofs = OrderedDict()
        self._proof = None
        self._prepared = False
        self._opening = False
        self._channel_open = channel is not None
        self._generation = 0
        self._takeover_ns = None
        self._weight = 0.
        self._recoverable = False
        self._hold_ns = self._hold_confirmed_ns = None
        self._hold_confirmed = False
        self._hold_q = None
        self.release_requested = False
        self._operation = None
        self._operations = OrderedDict()
        self._settle = None
        self._last_management = None
        self.first_fault = None
        # Optional point-only policy, cleared before a subsequent ordinary lease.
        self._directional_guard = None
        self._directional_fault = None
        self._directional_envelope_failure = None
        self._lease_velocity = None
        if cfg.get('calibration_path'):
            self.configure_profile(cfg['calibration_path'], cfg.get('joint_velocity_rad_s', 1.))

    def configure_profile(self, path, velocity=1., *, expected_sha256=None):
        with self.lock:
            if self.session_id or self._opening or self._legacy_pending or self._operation and self._operation['state']!='completed':
                raise ValueError('calibration_requires_idle')
        raw = Path(path).read_bytes()
        digest = hashlib.sha256(raw).hexdigest()
        if expected_sha256 is not None and digest != expected_sha256:
            raise ValueError('executor_calibration_mismatch')
        p = json.loads(raw)
        if p.get('schema') != 'motus.g1-calibration.v1' or p.get('profile_id') != PROFILE:
            raise ValueError('g1_calibration_schema')
        if p.get('arm_joint_names') != list(JOINT_NAMES): raise ValueError('g1_joint_order')
        safety = p.get('safety', {})
        modes = safety.get('allowed_fsm_ids', [safety.get('fsm_id')])
        if not isinstance(modes, list) or not modes or any(type(v) is not int or v not in (500, 801) for v in modes):
            raise ValueError('invalid_allowed_fsm_ids')
        model_path = Path(p['urdf_path'])
        if not model_path.is_absolute(): model_path = Path(path).parent/model_path
        data = model_path.read_bytes()
        if hashlib.sha256(data).hexdigest() != p['urdf_sha256']: raise ValueError('calibration_model_changed')
        joints = {j.attrib['name']: j for j in ET.fromstring(data).findall('joint')}
        limits = [(float(joints[n].find('limit').attrib['lower']), float(joints[n].find('limit').attrib['upper'])) for n in JOINT_NAMES]
        vmax = min(float(joints[n].find('limit').attrib['velocity']) for n in JOINT_NAMES)
        effort = [float(joints[n].find('limit').attrib['effort']) for n in JOINT_NAMES]
        if type(velocity) not in (int,float) or not math.isfinite(velocity) or not 0 < velocity <= vmax:
            raise ValueError('joint_velocity_limit')
        ff = p.get('feedforward_limit_nm')
        if type(ff) in (int,float): ff = [ff]*10
        torque = vector(ff, 10, 'feedforward_limit') if ff is not None else effort
        if any(t <= 0 or t > e for t,e in zip(torque,effort)): raise ValueError('feedforward_limit')
        gravity = None if self.cfg.get('servo_position') else self._gravity_override or GravityCompensation(p, model_path)
        with self.lock:
            if self.session_id or self._opening or self._legacy_pending or self._operation and self._operation['state']!='completed':
                raise ValueError('calibration_requires_idle')
            self.profile, self.profile_sha256 = p, digest
            self._model_path, self._gravity = model_path, gravity
            self.limits, self.torque_limits, self.velocity = limits, torque, float(velocity)
            self.profile_error = None

    @property
    def versions(self):
        if self.profile is None: raise ValueError('calibration_missing')
        return {'model_version': self.profile['urdf_sha256'],
                'calibration_version': self.profile_sha256, 'frame': self.profile['torso_frame']}

    @property
    def opening(self):
        with self.lock:
            return self._opening

    def cancel_preparation(self):
        """Cancel cold acquisition without waiting for IK or invoking action 99."""
        with self.lock:
            self._generation += 1
            self._prepared = False

    @staticmethod
    def _state_feedback(msg):
        motors = msg.motor_state
        q = vector([float(motors[i].q) for i in MOTOR_IDS],10,'feedback_q')
        dq = vector([float(motors[i].dq) for i in MOTOR_IDS],10,'feedback_dq')
        # Raw SDK telemetry is observable, not a custom hardware interlock.
        telemetry = [{'id':i, 'mode':int(motors[i].mode),
                      'motorstate':int(motors[i].motorstate),
                      'voltage':float(motors[i].vol),
                      'temperature':list(motors[i].temperature)} for i in MOTOR_IDS]
        locked = dict(zip(LOCKED_NAMES,
            vector([float(motors[i].q) for i in LOCKED_MOTOR_IDS], 13, 'body_q')))
        return {'q':q, 'dq':dq, 'motor_telemetry':telemetry, 'locked_joints':locked}

    def _on_state(self, msg):
        received_ns = self.clock()
        try:
            tick = int(msg.tick)
            feedback = self._state_feedback(msg)
            with self._feedback_lock:
                delta = None if self._source_tick is None else (tick-self._source_tick) & 0xffffffff
                if delta is not None and not 0 < delta < 0x80000000: return
                # G1 tick advances in milliseconds; late delivery cannot renew source age.
                sampled_ns = received_ns if delta is None else min(received_ns, self._source_time_ns+delta*1_000_000)
                if self._feedback['arm_ns'] and received_ns-self._feedback['arm_ns'] > 100_000_000:
                    self._feedback_epoch += 1
                self._source_tick = tick
                self._source_time_ns = sampled_ns
                self._feedback = {**feedback, 'arm_ns':sampled_ns,'received_ns':received_ns,
                    'source_tick':tick}
        except Exception as exc:
            with self._feedback_lock:
                if not self._feedback.get('error'): self._feedback_epoch += 1
                self._feedback = {**self._feedback,'error':type(exc).__name__}

    def _on_fsm(self, msg):
        received_ns = self.clock()
        current = (int(msg.fsm_id), int(msg.fsm_mode))
        with self._feedback_lock:
            previous = (self._fsm.get('fsm_id'), self._fsm.get('fsm_mode'))
            # Unitree supports arm actions in both 801 substates 0 and 3.
            # Normal arm takeover crosses between them without changing the
            # operator's motion mode. Other transitions still revoke grants.
            arm_substates = {(801, 0), (801, 3)}
            mode_changed = previous != current and not (
                previous in arm_substates and current in arm_substates)
            if self._fsm['arm_ns'] and (received_ns-self._fsm['arm_ns'] > 100_000_000 or mode_changed):
                self._feedback_epoch += 1
            self._fsm = {'arm_ns':received_ns,'fsm_id':current[0],'fsm_mode':current[1]}

    @property
    def feedback_epoch(self):
        gaps = self._low_state.gaps if self._low_state is not None else 0
        with self._feedback_lock: return self._feedback_epoch+gaps

    def _snapshot(self):
        if self._snapshot_provider: return copy.deepcopy(self._snapshot_provider())
        if self._low_state is not None:
            sample = self._low_state.snapshot()
            if sample is None:
                return {'q': [], 'dq': [], 'arm_ns': 0, 'fault': True}
            try:
                return {**self._state_feedback(sample.message), 'arm_ns':sample.sampled_ns,
                        'received_ns':sample.received_ns, 'source_tick':sample.source_tick}
            except Exception as exc:
                return {'q': [], 'dq': [], 'arm_ns':sample.sampled_ns, 'error':type(exc).__name__}
        with self._feedback_lock: return copy.deepcopy(self._feedback)

    def _fresh(self):
        s = self._snapshot()
        q, dq = vector(s.get('q'),10,'feedback_q'), vector(s.get('dq'),10,'feedback_dq')
        if type(s.get('arm_ns')) is not int or not 0 <= self.clock()-s['arm_ns'] <= 200_000_000:
            raise ValueError('arm_feedback_stale')
        if s.get('error'): raise ValueError('arm_feedback_invalid')
        if s.get('external_control') is True: raise ValueError('external_control_owned')
        if self._snapshot_provider is None:
            if not 0 <= self.clock()-self._fsm['arm_ns'] <= 200_000_000:
                raise ValueError('motion_feedback_stale')
            safety = (self.profile or {}).get('safety', {})
            if self._fsm.get('fsm_id') not in safety.get('allowed_fsm_ids', [safety.get('fsm_id')]):
                raise ValueError('motion_mode_unavailable')
        return s,q,dq

    def start(self):
        with self.lock:
            if self._thread and self._thread.is_alive(): return
            if self.session_id: raise ValueError('executor_restart_requires_confirmed_release')
            if self._snapshot_provider is None and self._fsm_subscriber is None:
                from sdk_adapter import FeedbackSubscriber
                from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowState_
                from sport_mode_state import SportModeState_
                from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowCmd_
                try:
                    if self._low_state is None:
                        self._subscriber = FeedbackSubscriber('rt/lowstate', LowState_)
                        self._subscriber.Init(self._on_state)
                    self._fsm_subscriber = FeedbackSubscriber('rt/sportmodestate', SportModeState_)
                    self._fsm_subscriber.Init(self._on_fsm)
                    self._arm_observer = FeedbackSubscriber('rt/arm_sdk', LowCmd_)
                    self._arm_observer.Init(lambda msg:None)
                except Exception:
                    for name in ('_subscriber','_fsm_subscriber','_arm_observer'):
                        sub = getattr(self, name)
                        setattr(self, name, None)
                        if sub is not None:
                            try: sub.Close()
                            except Exception: logging.getLogger(__name__).exception('Failed to close partial %s', name)
                    raise
                self._observer_started_ns = self.clock()
            self._closed.clear()
            self._thread = threading.Thread(target=self._run,name='g1-arm-stream',daemon=True)
            self._thread.start()

    def _run(self):
        while not self._closed.is_set():
            begin = time.monotonic()
            self.tick()
            self._closed.wait(max(0., .004-(time.monotonic()-begin)))

    def set_joint_publisher(self, callback):
        self._publisher = callback

    def publish_joint_command(self, packet):
        if self._publisher is None: raise ValueError('local_dds_unavailable')
        return self._publisher(packet)

    def install_motion_envelope(self, record):
        proof = MotionEnvelope.from_record(record,dof=10)
        with self.lock:
            if record['session_id'] != self.session_id or record['boot_id'] != self.boot_id:
                raise ValueError('motion_envelope_session')
            if not proof.matches(record,now_ns=self.clock()): raise ValueError('motion_envelope_expired')
            self._proofs[record['seq']] = proof
            while len(self._proofs)>8: self._proofs.popitem(last=False)

    def accept_control(self, packet, *, replay=False):
        with self.lock:
            if replay and self._directional_guard is not None:
                raise ValueError('directional_replay_not_supported')
            if not self.session_id or self.state not in ('ready','active','hold') or self.release_requested:
                raise ValueError('motion_not_armed')
            lease = dict(boot_id=self.boot_id,session_id=self.session_id,secret=self.secret)
            body = validate(packet,lease,mode='joint_position',dof=10,now=self.clock(),
                previous_seq=self.seq,previous_epoch=self._epoch,**self.versions)
            if self.state == 'hold':
                if not self._recoverable: raise ValueError('hold_not_resumable')
                ready_after = self._continuation_after()
                if ready_after is None or body['generated_ns'] < ready_after: return False
            if any(not lo <= q <= hi for q,(lo,hi) in zip(body['values'],self.limits)):
                self.hold('joint_limit'); raise ValueError('joint_limit')
            proof = self._proofs.get(body['seq'])
            if not replay and (proof is None or not proof.matches(body,now_ns=self.clock())):
                self.hold('motion_envelope_unavailable',recoverable=True)
                raise ValueError('motion_envelope_unavailable')
            self._fresh()
            self.latest, self._proof = body, proof
            self.seq, self._epoch = body['seq'],body['mapping_epoch']
            self.state,self.reason = 'ready',None
            self._recoverable = self._hold_confirmed = False
            self._hold_ns = self._hold_q = None
            return True

    def hold(self, reason='operator_pause', release=False, *, recoverable=False):
        with self.lock:
            if recoverable and (self.state=='fault' or self.release_requested
                    or self.state=='hold' and not self._recoverable): raise ValueError('hold_not_resumable')
            self._generation += 1
            if self.record_sink is not None:self.record_sink.pause()
            self.latest = self._proof = None
            self.release_requested |= release
            if self.session_id or self._channel_open:
                if self.state not in ('hold','fault'):
                    self._hold_ns = self._hold_q = None
                    self._hold_confirmed = False
                if self.state != 'fault': self.state,self.reason = 'hold',reason
            self._recoverable = bool(recoverable and not self.release_requested and self.state!='fault')
            return self.status()

    @contextmanager
    def legacy(self):
        if not self._legacy_lock.acquire(False): raise ValueError('legacy_motion_pending')
        try:
            with self.lock:
                if self.session_id or self._opening or self._operation and self._operation['state']!='completed':
                    raise ValueError('motion_owned_by_teleop')
                self._legacy_pending = True
            yield
        finally: self._legacy_lock.release()

    def _authorized(self, args):
        return (self.session_id and args.get('session_id')==self.session_id
                and isinstance(args.get('secret'),str) and hmac.compare_digest(args['secret'],self.secret))

    def _claim(self, *, guard=None, velocity=None):
        if guard is not None:
            if (not callable(guard) or self.cfg.get('servo_position') is not True
                    or type(velocity) not in (int, float) or not math.isfinite(velocity)
                    or not 0 < velocity <= 1.):
                raise ValueError('invalid_directional_lease')
        elif velocity is not None:
            raise ValueError('invalid_directional_lease')
        with self.lock:
            if self.session_id or self._opening: raise ValueError('motion_owned')
            if self._operation and self._operation['state']!='completed': raise ValueError('release_pending')
            if self._legacy_pending or self._legacy_busy(): raise ValueError('legacy_motion_pending')
            if not self._prepared or self.cfg.get('live_enabled') is not True: raise ValueError('live_not_prepared')
            if self.profile is None or (not self.cfg.get('servo_position') and self._gravity is None): raise ValueError('calibration_missing')
            s,q,dq = self._fresh()
            if guard is not None:
                require_directional_standing(guard)
            if not self.cfg.get('servo_position') and max(map(abs,dq))>.02: raise ValueError('robot_not_stopped')
            generation = self._generation
            self._opening = True
        try:
            if not self._channel_open:
                from arm_sdk import ArmSdkChannel
                self._channel = self._channel or ArmSdkChannel(grippers=False,waist=False,driven_arm_ids=MOTOR_IDS,
                                                              low_state=self._low_state)
                self._channel.open()
            with self.lock:
                self._channel_open = True
                if generation != self._generation: raise ValueError('claim_cancelled')
                _,q,dq = self._fresh()
                if guard is not None:
                    require_directional_standing(guard)
                if not self.cfg.get('servo_position') and max(map(abs,dq))>.02: raise ValueError('robot_not_stopped')
                self.session_id,self.secret = secrets.token_hex(16),secrets.token_hex(32)
                self.seq,self.applied_seq,self._epoch = -1,-1,-1
                self._proofs.clear(); self.latest=self._proof=None
                self.state,self.reason = 'ready',None
                self.last_q,self.last_emit = q,self.clock()
                self._weight=0.; self._takeover_ns=self.clock()
                self._hold_confirmed=False;self.release_requested=False
                self._operation=None
                self._directional_guard = guard
                self._directional_fault = self._directional_envelope_failure = None
                self._lease_velocity = velocity
                return {'state':'ready','boot_id':self.boot_id,'session_id':self.session_id,'secret':self.secret}
        except Exception:
            if self._channel and not self.session_id:
                self._channel.close();self._channel_open=False
            raise
        finally:
            with self.lock:self._opening=False

    def confirm_operator_reset(self):
        with self.lock:
            op = self._operation
            if not op or op['state'] == 'completed':
                if not self.session_id and not self._channel_open:return False
                self._release({'retry':True}, action99=False, operator_reset=True)
                op = self._operation
            op['operator_reset'] = True
            # A local confirmation cannot cancel a DDS write already in progress.
            if self._rpc_thread and self._rpc_thread.is_alive():
                return True
            op['cancel_requested'] = True
            op['action_id'] = None
            if op.get('handback_confirmed'):
                self._complete_release(op, physical_confirmed=False)
            elif op['state'] in ('failed', 'unknown'):
                op.update(state='holding', started_ns=self.clock())
            return True

    def _release(self, args, *, action99=True, cancel_pending=False, operator_reset=False):
        ident = args.get('operation_id') or args.get('request_id')
        if ident is not None and (not isinstance(ident,str) or not 1<=len(ident)<=128):
            raise ValueError('invalid_operation_id')
        with self.lock:
            if (cancel_pending and not action99 and not self.session_id
                    and not self._opening and not self._channel_open and not self._legacy_pending
                    and not (self._rpc_thread and self._rpc_thread.is_alive())
                    and (self._operation is None or self._operation['state']=='completed')):
                # Canvas can stop both arm and teleop_control. If no SDK control
                # was acquired, there is nothing to hand back or physically confirm.
                # Do not create an operation that would itself manufacture ownership.
                return {'state':'completed','authority_released':True,'return_required':False,
                        'return_completed':False,'physical_confirmed':False,'no_op':True}
            if cancel_pending and self._operation and self._operation['state'] not in ('completed','failed','unknown'):
                op=self._operation
                op['cancel_requested']=True
                if (op['state'] in ('holding','handback','confirming_handback')
                        or op['state']=='awaiting_feedback' and op['action_id'] is None):
                    # Continue the safe SDK handback, but do not start a vendor
                    # gesture after an explicit stop cancelled its pending work.
                    op['action_id']=None
                elif op.get('operator_reset'):
                    # Reset has only a no-reply transport acknowledgement.
                    # An explicit stop must still wait for the operator's
                    # baseline confirmation, not treat a DDS write as release.
                    op.update(state='unknown',reason='release_action_stop_unconfirmed')
                else:
                    # 99 already owns the handback. Stop cannot cancel that
                    # RPC, but must not discard its eventual receipt either.
                    # Keep waiting on this same operation and fresh rest;
                    # neither another RPC nor an early success is warranted.
                    op['stop_pending_vendor_action'] = True
                return copy.deepcopy(op)
            if ident in self._operations: return copy.deepcopy(self._operations[ident])
            if self._operation and self._operation['state'] not in ('completed','failed','unknown'):
                return copy.deepcopy(self._operation)
            if self._rpc_thread and self._rpc_thread.is_alive(): raise ValueError('release_result_unknown')
            if self._operation and self._operation['state']=='unknown':
                # An unknown SDK outcome is not permission to issue action 99
                # again. An operator must explicitly retry after fresh rest.
                if args.get('retry') is not True: raise ValueError('release_result_unknown')
                _,_,dq=self._fresh()
                if not operator_reset and max(map(abs,dq))>.02: raise ValueError('robot_not_stopped')
            if self._legacy_busy(): raise ValueError('external_control_owned')
            _,q,_ = self._fresh()
            self.hold('release_requested',release=True)
            # Handback now owns the actuator. The finished replay must not
            # overwrite a release failure with its expired 100 ms watchdog.
            self.replay_deadline_ns = None
            self._prepared=False
            ident = ident or secrets.token_hex(16)
            self._operation = {'operation_id':ident,'state':'holding','started_ns':self.clock(),
                'action_id':99 if action99 else None,'sdk_return':None,'sdk_returned_ns':None,
                'operator_reset':operator_reset, 'request_sent':False,
                'zero_writes':0,'handback_confirmed':False,'physical_confirmed':False,
                'return_completed':False,'authority_released':False}
            if self._directional_guard is not None:
                # Point must distinguish its completed handback from a new
                # owner's lease when a guard finishes releasing between polls.
                self._operation['session_id'] = self.session_id
            self._operations[ident]=self._operation
            while len(self._operations)>32:self._operations.popitem(last=False)
            self._settle=None
            return copy.deepcopy(self._operation)

    def dispatch(self, action, args):
        if action in ('stop', 'end_operator_session'):
            # Claim may wait for a low-state sample in SDK open(). Stop fences
            # that acquisition immediately, without waiting for its RPC lock.
            self.cancel_preparation()
            return self._dispatch(action, args)
        # Management retries/cancellation follow the same bounded nonce contract
        # as Tianyi. A lost claim/resume reply must never create a second lease.
        with self._management_lock:
            try:
                ident=args.get('request_id')
                receipt=self._management_receipt
                now=self.clock()
                self._cancelled_management={k:v for k,v in self._cancelled_management.items() if v>now}
                if ident is not None and action in ('claim','resume','release'):
                    if not isinstance(ident,str) or not re.fullmatch('[0-9a-f]{32}',ident):
                        raise ValueError('invalid_management_request')
                    until=args.get('request_valid_until_ns')
                    if type(until) is not int: raise ValueError('invalid_management_deadline')
                    if action!='release' and ident in self._cancelled_management: raise ValueError('management_cancelled')
                    if receipt and ident==receipt['id']:
                        original=receipt['args']
                        if (until!=original['request_valid_until_ns'] or args.get('session_id')!=original.get('session_id')
                                or not hmac.compare_digest(str(args.get('secret','')),str(original.get('secret','')))):
                            raise ValueError('invalid_management_request')
                        if action=='release':
                            if self.session_id not in (None,receipt['result']['session_id']): raise ValueError('management_owner_changed')
                            receipt['cancelled']=True
                            credentials={k:receipt['result'][k] for k in ('session_id','secret')} if self.session_id else {}
                            return self._dispatch('release',{**args,**credentials})
                        if receipt['cancelled']: raise ValueError('management_cancelled')
                        if action!=receipt['action']: raise ValueError('invalid_management_request')
                        if now>=until: raise ValueError('management_request_expired')
                        if self.session_id!=receipt['result']['session_id']: raise ValueError('management_lease_released')
                        return dict(receipt['result'])
                    if action=='release':
                        if len(self._cancelled_management)>=64: raise ValueError('management_cancel_queue_full')
                        self._cancelled_management[ident]=now+300_000_000
                        if not self.session_id and not self._legacy_pending and not self._channel_open:
                            return {**self.status(),'cancelled_request_id':ident,'cancelled_without_output':True}
                    elif not 0<until-now<=300_000_000:
                        raise ValueError('management_request_expired' if until<=now else 'invalid_management_deadline')
                result=self._dispatch(action,args)
                if not result.get('error') and ident is not None and action in ('claim','resume'):
                    if receipt:self._cancelled_management[receipt['id']]=receipt['args']['request_valid_until_ns']
                    self._management_receipt={'id':ident,'action':action,'args':dict(args),'result':dict(result),'cancelled':False}
                elif not result.get('error') and receipt and action in ('pause','release','stop','finish','end_operator_session','operator_reset'):
                    receipt['cancelled']=True
                return result
            except (ValueError,RuntimeError,OSError) as exc:
                return {'state':'error','code':str(exc),'error':str(exc)}

    def _dispatch(self, action, args):
        try:
            if action=='info':return self.info()
            if action=='start':
                if args.get('input_topic') not in (None,f'/{self.ns}/motion/arm/command'):
                    raise ValueError('arm_input_topic_mismatch')
                interfaces=args.get('control_interfaces',{})
                if not isinstance(interfaces,dict):raise ValueError('invalid_control_descriptor')
                for source,key in ((args,'control_interface'),(interfaces,'joints')):
                    if key in source:
                        if self.motion_control is None:raise ValueError('control_descriptor_unavailable')
                        validate_descriptor(source[key],self.motion_control.control_interface('joint_position'))
                self.start();return {'state':'ready'}
            if action=='prepare_operator_session':
                if self.cfg.get('live_enabled') is not True:raise ValueError('live_disabled')
                # Admission uses live robot state, not manually signed acceptance records.
                self._fresh();self._prepared=True;return {'state':'ready','prepared':True}
            if action=='claim':return self._claim()
            if action=='resume':
                if not self._authorized(args):raise ValueError('invalid_lease')
                with self.lock:
                    if self.state!='hold' or self.release_requested or not (self._hold_confirmed or self.cfg.get('servo_position') and self._hold_ns is not None):raise ValueError('hold_not_resumable')
                    self._fresh();self.state,self.reason='ready',None
                    self.session_id,self.secret=secrets.token_hex(16),secrets.token_hex(32)
                    self.seq=self.applied_seq=self._epoch=-1
                    self._proofs.clear()
                    self.latest=self._proof=None;self._hold_confirmed=False
                    self.last_emit=self.clock()
                    return {'state':'ready','boot_id':self.boot_id,'session_id':self.session_id,'secret':self.secret}
            if action in ('pause','recoverable_hold'):
                if not self._authorized(args):raise ValueError('invalid_lease')
                return self.hold('ik_recoverable' if action=='recoverable_hold' else 'operator_pause',recoverable=action=='recoverable_hold')
            if action=='operator_reset':return self._release({'retry':True}, action99=False, cancel_pending=True)
            if action=='finish_status':
                with self.lock:
                    ident=args.get('operation_id')
                    op=self._operations.get(ident) if ident else self._operation
                    if op is None:raise ValueError('unknown_finish_operation')
                    return copy.deepcopy(op)
            alias = action=='execute' and (args.get('action_id')==99 or str(args.get('gesture','')).strip().lower()=='release arm')
            if action in ('release','finish','stop','end_operator_session') or alias:
                # Direct arm/Canvas release intentionally survives a dead input
                # client. Another active source is still fenced by the bundle.
                ident=args.get('operation_id') or args.get('request_id')
                if action not in ('stop','end_operator_session') and isinstance(ident,str) and ident in self._operations:
                    return copy.deepcopy(self._operations[ident])
                if args.get('session_id') or args.get('secret'):
                    if not self._authorized(args):raise ValueError('invalid_lease')
                return self._release(args,action99=self._legacy_pending or action not in ('stop','end_operator_session'),
                                     cancel_pending=action in ('stop','end_operator_session'))
            raise ValueError('unknown_action')
        except (ValueError,RuntimeError,OSError) as exc:
            return {'state':'error','code':str(exc),'error':str(exc)}

    def _write(self, q, tau, weight):
        if not self._channel_open: raise ValueError('arm_stream_not_open')
        if self.cfg.get('servo_position'):
            if self._directional_guard is not None:
                written = self._channel.publish_point_position(q, weight=weight)
            else:
                written = self._channel.publish_servo_position(q, weight=weight)
        else:
            written = self._channel.publish_stream(q,tau,weight=weight)
        if written is not True:
            raise ValueError('arm_sdk_write_failed')
        self.last_q,self.last_emit,self._weight = list(q),self.clock(),weight

    def _record(self, kind, sample, command):
        sink = self.record_sink
        if sink is not None:
            sink.append({'kind': kind, 't_ns': self.clock(), 'target_q': list(self.last_q),
                'feedback_q': list(sample['q']), 'feedback_dq': list(sample['dq']),
                'feedback_ns': sample['arm_ns'], 'source_sequence': command['source_seq'],
                'mapping_epoch': command['mapping_epoch'], 'sdk_sequence': command['seq'],
                'session_id': self.session_id})

    def write_replay(self, command):
        """Internal trajectory path: exact references, with the same execution gate."""
        with self.lock:
            if self.replay_deadline_ns is None or self.clock() >= self.replay_deadline_ns:
                raise ValueError('replay_watchdog')
            if self.state not in ('ready', 'active') or self.release_requested:
                raise ValueError('replay_not_armed')
            self.accept_control(command, replay=True)
            self.tick()
            if self.applied_seq != command['seq']:
                raise ValueError(self.reason or 'replay_not_applied')
            self.latest = self._proof = None

    def _stationary(self, s, q, dq, after):
        if s['arm_ns']<=after or max(map(abs,dq))>.02:
            self._settle=None;return False
        if self._settle is None or max(abs(a-b) for a,b in zip(q,self._settle[1]))>.002:
            self._settle=(s['arm_ns'],q);return False
        return s['arm_ns']-self._settle[0]>=100_000_000

    def _invoke99(self, op):
        try:
            from sdk_adapter import request_reset
            ret=(request_reset(self.arm_client) if op.get('operator_reset')
                 else self.arm_client.ExecuteAction(99))
            with self.lock:
                op['sdk_return'],op['sdk_returned_ns']=ret,self.clock()
                success=type(ret) is int and ret==0
                if op.get('operator_reset'): op['request_sent'] = success
                # A late receipt belongs only to this operation. A local
                # deadline while the RPC was pending is recoverable on an
                # actual success; a feedback fault/operator reset is not.
                late = (op['state']=='unknown' and op.get('reason')=='release_timeout'
                        and op.get('timed_out_state')=='sdk_pending')
                if op is not self._operation or (op['state']!='sdk_pending' and not late):return
                if success and op.get('operator_reset'):
                    self._complete_release(op, physical_confirmed=False)
                    return
                if success:
                    op['state']='awaiting_feedback'
                    op.pop('reason',None)
                else:
                    # 3104 is an unknown RPC outcome, never a stopped robot.
                    op.update(state='unknown' if ret==3104 else 'failed',
                              reason='release_sdk_timeout' if ret==3104 else 'release_sdk_error')
                self._settle=None
        except Exception as exc:
            with self.lock:op.update(state='failed' if op.get('operator_reset') else 'unknown',
                                     reason=type(exc).__name__)

    def _release_tick(self,s,q,dq):
        op=self._operation
        if op is None or op['state'] in ('completed','failed','unknown'):return
        now=self.clock()
        if op.get('operator_reset') and op['state']=='sdk_pending':return
        # The receipt and physical settling are separate phases. A late
        # successful RPC must still get fresh feedback, not inherit an already
        # expired RPC deadline and immediately become unknown again.
        phase_start = op['sdk_returned_ns'] if op['state']=='awaiting_feedback' else op['started_ns']
        if now-phase_start>10_000_000_000:
            op.update(timed_out_state=op['state'],state='unknown',reason='release_timeout')
            self._settle=None
            return
        if op['state']=='holding':
            if self._channel_open:
                self._write(q,None,self._weight)
            else:
                # No SDK stream was acquired (e.g. an existing vendor gesture).
                # There are no zero-weight writes to claim. Action 99 itself
                # cancels that gesture; only subsequent measured rest completes.
                op['handback_confirmed']=True
                op['sdk_stream_present']=False
                if op['action_id']==99:
                    op['state']='sdk_pending'
                    self._rpc_thread=threading.Thread(target=self._invoke99,args=(op,),name='g1-arm-release',daemon=True)
                    self._rpc_thread.start()
                else:
                    op['state']='awaiting_feedback';op['sdk_returned_ns']=now;self._settle=None
                return
            op.update(state='handback',handback_started_ns=now,initial_weight=self._weight)
            return
        if op['state']=='handback':
            weight=max(0.,op['initial_weight']*(1-(now-op['handback_started_ns'])/2e9))
            if self._channel_open:self._write(q,None,weight)
            if weight==0:
                op['zero_writes']+=1
                if op['zero_writes']>=5:
                    op.update(state='confirming_handback',zero_confirmed_ns=now)
                    self._settle=None
            return
        if op['state']=='confirming_handback':
            if not op.get('operator_reset') and not self._stationary(s,q,dq,op['zero_confirmed_ns']):return
            op['handback_confirmed']=True
            if op['action_id']==99:
                op['state']='sdk_pending'
                self._rpc_thread=threading.Thread(target=self._invoke99,args=(op,),name='g1-arm-release',daemon=True)
                self._rpc_thread.start()
            else:
                # No vendor action follows a plain stop. The fresh stationary
                # sample above already confirms the zero-weight handback.
                self._complete_release(op, physical_confirmed=not op.get('operator_reset'))
            return
        if op['state']=='awaiting_feedback':
            if op.get('operator_reset'):
                self._complete_release(op, physical_confirmed=False)
            elif self._stationary(s,q,dq,op['sdk_returned_ns']):
                self._complete_release(op, physical_confirmed=True)

    def _complete_release(self, op, *, physical_confirmed):
        op.update(state='completed', physical_confirmed=physical_confirmed,
                  return_completed=physical_confirmed, authority_released=True,
                  completed_ns=self.clock())
        self.session_id=self.secret=None
        self._legacy_pending=False;self._prepared=False
        if op.get('operator_reset'):
            self.release_requested=False
            self.latest=self._proof=None
            self._proofs.clear()
        self.state,self.reason='idle','release_confirmed' if physical_confirmed else 'reset_requested'
        self._hold_confirmed=physical_confirmed
        if self._channel_open:self._channel.close();self._channel_open=False
        self._directional_guard = self._lease_velocity = None

    def _late_rest_candidate(self, op):
        # A zero-weight stop that timed out with no vendor action in flight
        # may still receive late physical confirmation. Lock held by caller.
        return bool(op and op['state']=='unknown' and op.get('reason')=='release_timeout'
                    and op.get('action_id') is None and not op.get('request_sent')
                    and op.get('zero_writes',0)>=5 and self._weight==0
                    and not (self._rpc_thread and self._rpc_thread.is_alive()))

    def awaiting_late_rest(self, operation_id):
        """True while this same stop can still settle; raises on stale feedback.

        Lets a caller keep waiting past the release deadline without
        reissuing stop or 99, and without reading executor internals.
        """
        with self.lock:
            op=self._operation
            if not (self._late_rest_candidate(op) and op.get('operation_id')==operation_id
                    and op.get('timed_out_state')=='confirming_handback'
                    and not op.get('operator_reset') and self.state not in ('fault','active')):
                return False
        self._fresh()
        return True

    def _capture_directional_envelope_failure(self, sample, measured, previous, next_position, now):
        """Keep this point lease's first envelope rejection for its ACP receipt."""
        if self._directional_envelope_failure is not None:
            return
        evidence = dict(session_id=self.session_id, predicate='unavailable', sequence=self.seq,
                        applied_sequence=self.applied_seq, feedback_ns=sample['arm_ns'],
                        monotonic_ns=now)
        proof = self._proof
        if proof is None:
            evidence['predicate'] = 'proof_missing'
        else:
            evidence['proof_measured_ns'] = proof.measured_ns
            evidence['proof_expires_ns'] = proof.identity[-1]
            if not proof.measured_ns <= now < proof.identity[-1]:
                evidence['predicate'] = 'proof_time'
            elif not proof.matches(self.latest, now_ns=now):
                from common.motion.envelope import IDENTITY
                evidence['predicate'] = 'proof_identity'
                evidence['mismatched_fields'] = [key for key, expected in zip(IDENTITY, proof.identity)
                                                 if self.latest.get(key) != expected]
            else:
                checks = (('measured_outside_envelope', measured), ('previous_outside_envelope', previous),
                          ('next_outside_envelope', next_position))
                failed = next(((kind, i, values[i], proof.lower[i], proof.upper[i])
                               for kind, values in checks for i in range(10)
                               if not proof.lower[i] <= values[i] <= proof.upper[i]), None)
                if failed is None:
                    failed = next((('next_outside_joint_limit', i, q, lo, hi)
                                   for i, (q, (lo, hi)) in enumerate(zip(next_position, self.limits))
                                   if not lo <= q <= hi), None)
                if failed is not None:
                    kind, i, value, lo, hi = failed
                    evidence.update(predicate=kind, motor_id=MOTOR_IDS[i], failing_value_rad=value,
                                    lower_rad=lo, upper_rad=hi, measured_rad=measured[i],
                                    previous_rad=previous[i], next_rad=next_position[i])
        for key, value in evidence.items():
            if isinstance(value, float) and not math.isfinite(value):
                evidence[key] = None
        self._directional_envelope_failure = evidence

    def tick(self):
        with self.lock:
            if not self.session_id and not (self._operation and self._operation['state'] not in ('completed','failed','unknown')):return
            try:
                s,q,dq=self._fresh()
                op=self._operation
                if (self._late_rest_candidate(op)
                        and (op.get('handback_confirmed') or op.get('timed_out_state')=='confirming_handback')):
                    # A completed zero-weight stop can receive late physical
                    # confirmation. Never retry an SDK call or replay targets.
                    if self._stationary(s,q,dq,op['zero_confirmed_ns']):
                        op['handback_confirmed']=True
                        self._complete_release(op,physical_confirmed=True)
                    return
                if self._operation and self._operation['state'] not in ('completed','failed','unknown'):
                    self._release_tick(s,q,dq);return
                if self.state=='fault':return
                if self._directional_guard is not None:
                    try:
                        require_directional_standing(self._directional_guard)
                    except Exception as exc:
                        self._directional_fault = 'directional_guard:' + str(exc)
                        self._release({}, action99=False, cancel_pending=True)
                        return
                now=self.clock()
                if self.replay_deadline_ns is not None:
                    if now >= self.replay_deadline_ns:
                        self.hold('replay_watchdog')
                        self.replay_deadline_ns = None
                if self.latest and now>=self.latest['valid_until_ns']:
                    self.hold('command_timeout',recoverable=True)
                if self.state=='hold':
                    if self._hold_ns is None:
                        if self.cfg.get('servo_position'):
                            self._channel.forget_target()
                            self._hold_q,self._hold_ns=q,self.clock()
                            return
                        self._write(q,None,self._weight)
                        self._hold_q,self._hold_ns=q,self.clock();return
                    if not self._hold_confirmed and s['arm_ns']>self._hold_ns and max(map(abs,dq))<=.02 and max(abs(a-b) for a,b in zip(q,self._hold_q))<=.02:
                        self._hold_confirmed=True;self._hold_confirmed_ns=now
                    return
                if self.latest is None:return
                servo = self.cfg.get('servo_position')
                # Live targets advance each tick; replay emits each recorded target once.
                if servo and self.replay_deadline_ns is not None and self.applied_seq == self.latest['seq']:return
                dt=max(0.,min((now-self.last_emit)/1e9,.02))
                limit=self.velocity*dt
                if servo and self.replay_deadline_ns is not None:
                    next_q = list(self.latest['values'])
                elif servo:
                    # Continuity/reference handoff follows jsmy-CTH's PR #322:
                    # https://github.com/4paradigm/phanthymotus-driver/pull/322
                    # Use the last successful output, not measured-position noise.
                    # The 120ms exponential filter is an addition in this PR.
                    # Cap dt after input gaps so
                    # a regrip cannot skip smoothing by accumulating idle time.
                    smooth_dt=max(0.,min((now-self.last_emit)/1e9,.05))
                    alpha=-math.expm1(-smooth_dt/.12)
                    # 1 rad/s reference slew limit, independent for each joint.
                    max_step=(self._lease_velocity or 1.0)*smooth_dt
                    if self._directional_guard is not None:
                        # One scale keeps the point command on its certified
                        # joint-linear path; ordinary servo is unchanged below.
                        distance=max(abs(t-p) for p,t in zip(self.last_q,self.latest['values']))
                        scale=min(alpha,max_step/distance) if distance else 0.
                        next_q=[p+scale*(t-p) for p,t in zip(self.last_q,self.latest['values'])]
                        # End a certified point segment exactly before a turn.
                        # The exponential filter otherwise approaches its endpoint
                        # forever. This tiny final step retains the same slew cap
                        # and still passes the ordinary proof/limit checks below.
                        if distance <= min(1e-5, max_step):
                            next_q=list(self.latest['values'])
                    else:
                        next_q=[p+max(-max_step,min(max_step,alpha*(t-p)))
                                for p,t in zip(self.last_q,self.latest['values'])]
                else:
                    next_q=[p+max(-limit,min(limit,t-p)) for p,t in zip(self.last_q,self.latest['values'])]
                if ((self.replay_deadline_ns is None and
                        (not self._proof or not self._proof.allows(self.latest,q,self.last_q,next_q,now_ns=now)))
                        or any(not lo<=x<=hi for x,(lo,hi) in zip(next_q,self.limits))):
                    if self._directional_guard is not None:
                        try:
                            self._capture_directional_envelope_failure(s, q, self.last_q, next_q, now)
                        except Exception:
                            self._directional_envelope_failure = None
                    self.hold('motion_envelope_exceeded',recoverable=True);return
                tau = None if servo else vector(self._gravity(next_q),10,'gravity_tau')
                if tau is not None and any(abs(t)>lim for t,lim in zip(tau,self.torque_limits)):raise ValueError('gravity_torque_limit')
                if self.clock()>=self.latest['valid_until_ns']:
                    self.hold('command_timeout',recoverable=True);return
                weight=min(1.,max(0.,(now-self._takeover_ns)/1e9))**2
                self._write(next_q,tau,weight)
                self._record('target', s, self.latest)
                self.applied_seq=self.latest['seq'];self.state,self.reason='active',None
            except Exception as exc:
                if self.record_sink is not None: self.record_sink.pause()
                if (self._operation and self._operation.get('operator_reset')
                        and self._operation['state'] in ('holding','handback','confirming_handback')):
                    self._operation.update(state='failed',reason=str(exc))
                    self.state,self.reason='fault',str(exc)
                    self.latest=self._proof=None
                    return
                snapshot=self._snapshot()
                age=self.clock()-(self._fsm.get('arm_ns',0) if str(exc)=='motion_feedback_stale' else snapshot.get('arm_ns',0))
                if str(exc) in ('arm_feedback_stale','motion_feedback_stale') and 0 <= age <= 300_000_000 and self.state!='fault':
                    try:self.hold(str(exc),recoverable=self.state in ('ready','active') or self._recoverable)
                    except ValueError:pass
                    self._hold_confirmed=False
                    return
                self.latest=self._proof=None
                self.state,self.reason='fault',str(exc)
                if self.first_fault is None:self.first_fault={'reason':str(exc),'monotonic_ns':self.clock()}
                if self._operation and self._operation['state'] not in ('completed','failed','unknown'):
                    self._operation.update(state='failed',reason=str(exc))

    def _continuation_after(self):
        if self.state != 'hold' or not self._recoverable or self.release_requested:
            return None
        # Resuming servo input is not a claim that the robot is physically
        # stopped. A transient IK gap only discards pending work; a fresh
        # target may follow the existing motion without a stop/restart cycle.
        if self.cfg.get('servo_position') and self._hold_ns is not None:
            return self._hold_ns
        return self._hold_confirmed_ns if self._hold_confirmed else None

    def status(self):
        with self.lock:
            release_reason = (self._operation.get('reason') if self._operation
                              and self._operation['state'] in ('unknown','failed') else None)
            state = {'state':self.state,'reason':release_reason or self.reason,
                'boot_id':self.boot_id,'session_id':self.session_id,
                'sequence':self.seq,'applied_sequence':self.applied_seq,'feedback':self._snapshot(),
                'commanded_q':copy.deepcopy(self.last_q),'ownership_held':bool(self.session_id or self._opening or self._legacy_pending
                    or self._operation and self._operation['state']!='completed'),
                'output_active':self.state=='active','stop_confirmed':self._hold_confirmed,
                'hold_confirmed':self._hold_confirmed,'hold_confirmed_ns':self._hold_confirmed_ns,
                'continuation_ready':self._continuation_after() is not None,
                'continuation_after_ns':self._continuation_after(),
                'resume_ready':self.state=='hold' and not self.release_requested and bool(self._hold_confirmed or self.cfg.get('servo_position') and self._hold_ns is not None),
                'release_requested':self.release_requested,'weight':self._weight,'monotonic_ns':self.clock(),
                'timing_policy':{'target_max_ms':300,'feedback_hold_ms':100,'feedback_fault_timeout_ms':300,
                                 'recoverable_hold':True,'management_retry_ms':300},
                'first_fault':copy.deepcopy(self.first_fault),'release':copy.deepcopy(self._operation)}
            if self._directional_guard is not None or self._directional_fault is not None:
                state['directional_fault'] = self._directional_fault
            return state

    def info(self):
        fields=self.motion_control.feedback_fields() if self.motion_control else {}
        return {**self.status(),**fields,'calibration_sha256':self.profile_sha256,'calibration_error':self.profile_error}

    def stop(self):
        with self.lock:
            complete=self._operation and self._operation.get('authority_released') and not self.session_id
            idle=not self.session_id and not self._legacy_pending and not self._channel_open and not self._opening and self._operation is None
            result=copy.deepcopy(self._operation) if complete else {'state':'idle','authority_released':True} if idle else None
        if result is None:result=self.dispatch('stop',{})
        # Keep the loop alive until handback has physical evidence. Closing a
        # publisher or clearing a session is never a stop receipt.
        if result.get('error') or not result.get('authority_released'):return result
        self._closed.set()
        if self._thread and self._thread is not threading.current_thread():self._thread.join(.5)
        for name in ('_subscriber','_fsm_subscriber','_arm_observer'):
            sub=getattr(self,name)
            if sub:sub.Close();setattr(self,name,None)
        return result
