"""ROS1 dual-arm streaming from a measured runtime-URDF baseline.

Canvas start prepares BaseArm. Pausing stops new commands; finishing a software
lease is not proof of a physical stop.
"""
from __future__ import annotations

import json
import math
import threading
import time

from common.teleop_contract import MAX_INPUT_AGE_NS
from .model import ARM_NAMES, BODY_NAMES, HEAD_NAMES, PreviewModel, SIDES
from .teach import Recorder

ARM_TOPIC = '/kuavo_arm_traj'
CHANNELS = ('arms', 'lower_body', 'base')
MODES = (3,)
TARGET_GRACE_NS = 750_000_000
FEEDBACK_GRACE_MAX_S = 3.0
MAX_PARTIAL_POSITION_ERROR_M = .08
MAX_PARTIAL_ORIENTATION_ERROR_RAD = .5


def _numbers(value, size, name):
    # Older hand-edited configs sometimes contain a JSON list as a YAML string.
    if isinstance(value, str):
        try:
            value = json.loads(value)
        except (ValueError, TypeError):
            pass
    if (not isinstance(value, (list, tuple)) or len(value) != size
            or any(type(v) not in (int, float) or not math.isfinite(v) for v in value)):
        raise ValueError(f'plugins.teleop_control.live.{name}: expected YAML list of {size} finite numbers')
    return [float(v) for v in value]


class LiveExecutor:
    def __init__(self, bundle, config):
        cfg = config or {}
        self.bundle = bundle
        # Sensors expose raw URDF q; the human-facing arm card has a different
        # sign convention. Do not apply its display signs to these raw samples.
        signs = _numbers(cfg.get('joint_signs', [1.] * 14), 14, 'joint_signs')
        offsets = _numbers(cfg.get('joint_offsets_rad', [0.] * 14), 14, 'joint_offsets_rad')
        if signs != [1.] * 14 or offsets != [0.] * 14:
            raise ValueError('raw_runtime_urdf_mapping_required: remove joint_signs and joint_offsets_rad; calibration uses measured raw q')
        self.rate_hz = float(cfg.get('rate_hz', 30.))
        self.max_speed = float(cfg.get('max_joint_speed_rad_s', .3))
        self.max_jump = float(cfg.get('max_engage_jump_rad', .25))
        self.max_tracking = float(cfg.get('max_tracking_error_rad', 1.))
        # Feedback older than this is never used for a command: an old measured
        # pose cannot validate limits. Faults latch output off until the operator
        # releases both grips and deliberately grips again with healthy input.
        self.feedback_grace = float(cfg.get('max_feedback_age_s', 1.))
        for name, value, ceiling in (('rate_hz', self.rate_hz, 30.),
                                     ('max_joint_speed_rad_s', self.max_speed, .6),
                                     ('max_engage_jump_rad', self.max_jump, .5),
                                     ('max_tracking_error_rad', self.max_tracking, 2.),
                                     ('max_feedback_age_s', self.feedback_grace, FEEDBACK_GRACE_MAX_S)):
            if not math.isfinite(value) or not 0 < value <= ceiling:
                raise ValueError(f'{name}_must_be_in_(0,{ceiling}]')
        self._lock = threading.RLock()
        self._leases = {}
        self._baseline = None
        self._last = None
        self._last_mono = None
        self._published = self._refused = 0
        self._error = None
        self._measured = []
        self._measurement_ns = None
        self._measurement_model = None
        self._measurement_sha = None
        self._measured_poses = {}
        self._measurement_error = None
        self._output_active = False
        self._faulted = False
        self._fault_release_seen = False
        self._tracking = {'arm': 0.}
        self._last_measured_arm = None
        self._last_commanded_arm = None
        self._limited_joints = 0
        self.recorder = Recorder(cfg.get('recording_dir') or None)
        # The teaching card drives this same recorder; one owner per bundle.
        try:
            self.bundle.teleop_recorder = self.recorder
        except AttributeError:
            pass

    def _snapshot(self):
        snapshot = self.bundle.sensors.teleop_snapshot()
        q = _numbers(snapshot['q'], 20, 'measured_q')
        if not 0 <= time.monotonic() - snapshot['captured_at'] <= self.feedback_grace:
            raise RuntimeError('measured_joint_feedback_stale')
        expected = list(BODY_NAMES) + list(ARM_NAMES['left']) + list(ARM_NAMES['right']) + list(HEAD_NAMES)
        if snapshot['joint_names'] != expected:
            raise RuntimeError('runtime_joint_order_does_not_match_kuavo5w')
        return snapshot, q

    def baseline(self):
        """Read-only capture. A live baseline always comes from fresh raw q."""
        with self._lock, self.bundle.tracker.lock:
            self.stop_publishing('baseline_capture')
            snapshot, q = self._snapshot()
            connection = self.bundle.ros1.connection
            if not connection[0]:
                raise RuntimeError('robot_disconnected')
            model = PreviewModel(urdf=snapshot['urdf'])
            model.solve_budget_s = .004
            model.background_q = dict(zip(BODY_NAMES, q[:4]))
            arms = {s: q[4+i*7:11+i*7] for i, s in enumerate(SIDES)}
            for side in SIDES:
                for name, value in zip(ARM_NAMES[side], arms[side]):
                    if not model.limits[name][0] <= value <= model.limits[name][1]:
                        raise RuntimeError('measured_joint_outside_runtime_urdf:' + name)
            self._baseline = {'model_sha256': snapshot['model_sha256'],
                              'connection': connection, 'body': q[:4], 'model': model}
            self._last = None
            self._last_mono = None
            # A read-only (possibly automatic) re-anchor is not a fault resume.
            if not self._faulted:
                self._error = None
            return {'model': model, 'arms': arms, 'head': q[18:20]}

    def _measure(self):
        """Read the actual pose independently of mapping and motion readiness."""
        snapshot, q = self._snapshot()
        model = self._measurement_model
        if model is None or self._measurement_sha != snapshot['model_sha256']:
            model = self._measurement_model = PreviewModel(urdf=snapshot['urdf'])
            self._measurement_sha = snapshot['model_sha256']
        model.background_q = dict(zip(BODY_NAMES, q[:4]))
        forward = {s: model.forward(s, q[4+i*7:11+i*7]) for i, s in enumerate(SIDES)}
        self._measured = [forward[s][1] for s in SIDES]
        self._measured_poses = {s: forward[s][0] for s in SIDES}
        # capture_ns is vendor sensor_time (wall/cycle clock), not monotonic.
        self._measurement_ns = int(snapshot['captured_at'] * 1e9)
        self._measurement_error = None
        self._last_measured_arm = list(q[4:18])
        return snapshot, q

    def prepare(self, *, keep_baseline=False):
        """Resume and verify BaseArm control with a measured-pose hold.

        Called on Canvas start. The measured-pose hold cannot move an arm; it
        performs the controller's required resume/mode preparation.
        """
        with self._lock, self.bundle.tracker.lock:
            self.stop_publishing('prepare')
            snapshot, q = self._snapshot()
            hold = q[4:18]
            self.bundle.sensors.validate_joint_target('arm', hold)
            lease = self.bundle.start_motion(
                'arms', 'teleop_control', MODES,
                lambda: self.bundle.ros1.publish(ARM_TOPIC, 'sensor_msgs/JointState', {
                    'header': {'seq': 0, 'stamp': {'secs': 0, 'nsecs': 0}, 'frame_id': ''},
                    'name': [f'joint{i}' for i in range(1, 15)],
                    'position': [math.degrees(v) for v in hold], 'velocity': [], 'effort': []}),
                lambda: self.bundle.sensors.validate_joint_target('arm', hold),
                notify=False)
            aid, _, _, _, preparation = lease
            if self.bundle.tracker.current('arms', aid):
                self.bundle.tracker.finish('arms', aid, 'teleop_control', 'completed',
                                           {'reason': 'prepare_hold'})
            if not keep_baseline:
                self._baseline = None
            self._faulted = False
            self._fault_release_seen = False
            self._error = None
            self._measure()
            return {'state': 'ready', 'prepared': True, 'preparation': preparation,
                    'model_sha256': snapshot['model_sha256'],
                    'note': 'held the measured pose; recalibrate before streaming'}

    def status(self):
        with self._lock:
            return {'enabled': True, 'calibrated': self._baseline is not None,
                    'rate_hz': self.rate_hz, 'max_joint_speed_rad_s': self.max_speed,
                    'published': self._published, 'refused': self._refused,
                    'leased': bool(self._leases), 'streaming': self._output_active,
                    'faulted': self._faulted, 'error': self._error,
                    'resume_required': self._faulted,
                    'resume_ready': self._faulted and self._fault_release_seen,
                    'resume_hint': ('请松开双手握把，再重新双握继续；故障须先恢复。' if self._faulted else None),
                    'max_tracking_error_rad': self.max_tracking,
                    'max_feedback_age_s': self.feedback_grace,
                    'tracking_error_rad': dict(self._tracking),
                    'limited_joints': self._limited_joints,
                    'last_measured_arm_rad': self._last_measured_arm,
                    'last_commanded_arm_rad': self._last_commanded_arm,
                    'measured': self._measured, 'measured_monotonic_ns': self._measurement_ns,
                    'measured_poses': self._measured_poses,
                    'measurement_error': self._measurement_error,
                    'stop_basis': 'command_stream_stopped_not_physical_stop_confirmation'}

    def command(self, preview):
        return _numbers(list(preview['arms']['left']['joints']) +
                        list(preview['arms']['right']['joints']), 14, 'arm_target')

    def slew(self, target, dt, *, previous=None, speed=None):
        previous = self._last if previous is None else previous
        if previous is None:
            raise RuntimeError('measured_seed_required_before_slew')
        limit = (self.max_speed if speed is None else speed) * max(0., min(dt, 1. / self.rate_hz))
        return [now + max(-limit, min(limit, want-now)) for now, want in zip(previous, target)]

    def _require_control(self):
        b = self.bundle
        if b._closing or b._transition is not None:
            raise RuntimeError('robot_control_transition_or_shutdown')
        if b.state.motion_send_uncertain or b._resume_unresolved() or b._mode_unresolved():
            raise RuntimeError('robot_control_reconciliation_required')
        if b.spatial.unresolved():
            raise RuntimeError('spatial_control_busy')
        # Read-only readiness checks. Operator must prepare BaseArm control
        # separately; a grip can never enable a robot or wait for services.
        try:
            b.state.require_motion(MODES)
        except RuntimeError as exc:
            if 'control-enable verification' not in str(exc):
                raise
            # Refresh the read-only latch verification. Preparing here would
            # deadlock/reject our own active leases, and can re-enable motors.
            b.state.verify_enable()
            b.state.require_motion(MODES)
        if b.ros1.connection != self._baseline['connection']:
            raise RuntimeError('robot_connection_changed_recalibrate')

    def _acquire(self, q, target):
        if self._leases:
            if not all(self.bundle.tracker.current(c, aid) for c, aid in self._leases.items()):
                raise RuntimeError('teleop_lease_cancelled_recalibrate')
            return
        # Never demand more than max_jump away from the measured pose. Clamp
        # instead of refusing: the slew limit then walks the arm from where it
        # actually is towards the operator's target, and connecting cannot jump.
        for i, (want, now) in enumerate(zip(list(target), q[4:18])):
            target[i] = max(now - self.max_jump, min(now + self.max_jump, want))
        # Freeze lower-body/base resources while using a base-relative baseline.
        # Reserve all channels atomically under the same lock as global pause.
        try:
            for channel in CHANNELS:
                aid, _ = self.bundle.tracker.begin(channel, 'teleop_control', notify=False)
                self._leases[channel] = aid
        except Exception:
            self.stop_publishing('resource_busy')
            raise
        self._last = q[4:18]
        self._last_mono = None

    def _fresh_target(self, preview):
        stamp = preview.get('received_monotonic_ns')
        # The headset slows down when the operator stands still. Hold the last
        # target through a short gap instead of faulting and stopping output.
        if type(stamp) is not int or not 0 <= time.monotonic_ns()-stamp <= TARGET_GRACE_NS:
            raise RuntimeError('teleop_target_stale')

    def _latch_fault(self, reason):
        self._refused += 1
        self._error = reason
        self._faulted = True
        self._fault_release_seen = False
        self.stop_publishing('fault_latched')

    def tick(self, preview, engaged, now_mono=None, *, operator_grips=None):
        with self._lock, self.bundle.tracker.lock:
            valid_grips = (isinstance(operator_grips, (list, tuple)) and len(operator_grips) == 2
                           and all(type(g) in (int, float) and math.isfinite(g) and 0 <= g <= 1
                                   for g in operator_grips))
            paused = valid_grips and any(g < .5 for g in operator_grips)
            released = valid_grips and all(g < .5 for g in operator_grips)
            if self._faulted and released:
                self._fault_release_seen = True
            try:
                snapshot, q = self._measure()
            except Exception as exc:
                self._measurement_error = str(exc)
                self._measured, self._measurement_ns = [], None
                self._output_active = False
                if engaged or self._leases:
                    self._latch_fault('measured_joint_feedback_unavailable:' + str(exc))
                else:
                    self.stop_publishing('disengaged')
                return
            if paused or not engaged or preview is None:
                if self._leases and not paused:
                    self._latch_fault('teleop_input_unavailable')
                else:
                    self.stop_publishing('disengaged')
                return
            if self._faulted and (not self._fault_release_seen or not valid_grips):
                return
            try:
                if self._baseline is None:
                    raise RuntimeError('live_baseline_required_recalibrate')
                # Re-grip acknowledges a fault, but never bypasses readiness,
                # reconciliation, fresh feedback, limits or the slew from q.
                self._fresh_target(preview)
                self._require_control()
                if snapshot['model_sha256'] != self._baseline['model_sha256']:
                    raise RuntimeError('robot_model_changed_recalibrate')
                if max(abs(a-b) for a, b in zip(q[:4], self._baseline['body'])) > .025:
                    raise RuntimeError('lower_body_moved_recalibrate')
                target = self.command(preview)
                for side in SIDES:
                    result = preview['arms'][side]
                    if result.get('target_limited') is True:
                        for key, limit in (('requested_position_error_m', MAX_PARTIAL_POSITION_ERROR_M),
                                           ('requested_orientation_error_rad', MAX_PARTIAL_ORIENTATION_ERROR_RAD)):
                            error = result.get(key)
                            if type(error) not in (int, float) or not math.isfinite(error) or not 0 <= error <= limit:
                                raise RuntimeError('ik_partial_target_error_too_large:' + side + ':' + key)
                    elif result.get('converged') is not True:
                        raise RuntimeError('ik_not_converged')
                # The runtime controller may impose narrower limits than its
                # URDF. Project IK output into those verified limits instead of
                # losing the whole frame when the hand reaches an edge.
                bounds = self.bundle.sensors.joint_bounds('arm')
                if len(bounds) != len(target):
                    raise RuntimeError('runtime_arm_limit_count_mismatch')
                limited = [max(low, min(high, value))
                           for value, (low, high) in zip(target, bounds)]
                self._limited_joints = sum(abs(a-b) > 1e-9 for a, b in zip(target, limited))
                target = limited
                self.bundle.sensors.validate_joint_target('arm', target)
                self._acquire(q, target)
                now = time.monotonic() if now_mono is None else now_mono
                # The transport ticks at 30 Hz; a strict 1/rate gate would then
                # publish every second tick, halving the real output rate.
                if (self._last_mono is not None
                        and now-self._last_mono < (1./self.rate_hz) - 2e-3):
                    return
                dt = 1./self.rate_hz if self._last_mono is None else now-self._last_mono
                if self._last_mono is not None and dt > 1.0:
                    raise RuntimeError('teleop_output_loop_gap_recalibrate')
                arm_error = max(abs(a-b) for a, b in zip(q[4:18], self._last))
                self._tracking = {'arm': round(arm_error, 3)}
                if arm_error > self.max_tracking:
                    raise RuntimeError(f'arm_tracking_error_recalibrate:err={arm_error:.2f}rad'
                                       f',limit={self.max_tracking:.2f}')
                arms = self.slew(target, dt)
                self.bundle.sensors.validate_joint_target('arm', arms)
                # Recheck expiry after validation/acquisition, before any write.
                self._fresh_target(preview)
                try:
                    self.bundle.ros1.publish(ARM_TOPIC, 'sensor_msgs/JointState', {
                        'header': {'seq': 0, 'stamp': {'secs': 0, 'nsecs': 0}, 'frame_id': ''},
                        'name': [f'joint{i}' for i in range(1, 15)],
                        'position': [math.degrees(v) for v in arms], 'velocity': [], 'effort': []})
                except Exception:
                    self.bundle.state.motion_blocked = True
                    self.bundle.state.motion_send_uncertain = True
                    raise
                if self.recorder.status()['recording']:
                    # Preserve the recording schema; head is measured metadata,
                    # never a command from this dual-arm card.
                    self.recorder.append(arms, q[18:20])
                self._last, self._last_mono = arms, now
                self._last_commanded_arm = list(arms)
                self._published += 1
                self._output_active = True
                self._error = None
                self._faulted = False
                self._fault_release_seen = False
            except Exception as exc:
                self._latch_fault(f'{type(exc).__name__}: {exc}')
                return

    def stop_publishing(self, reason='idle'):
        with self._lock, self.bundle.tracker.lock:
            for channel, aid in list(self._leases.items()):
                self.bundle.tracker.finish(channel, aid, 'teleop_control', 'cancelled',
                                           {'reason': reason, 'physical_stop_confirmed': False})
            self._leases.clear()
            self._last = None
            self._last_mono = None
            self._output_active = False

    def close(self):
        with self._lock:
            self.stop_publishing('shutdown')
            self._baseline = None
            self._measured = []
            self._measurement_ns = None
