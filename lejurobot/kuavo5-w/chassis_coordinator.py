"""Single-source-of-truth chassis control coordinator for Kuavo 5-W.

Consolidates mode derivation, upper-velocity handoff, idle prewarm, explicit
operator remote enable, and H12 remote return decisions that were previously
scattered across device.py, controlled_spatial.py, upper_velocity_bridge.py,
boot_remote.py, and base_servo.py.
"""
from enum import Enum
import time


class ChassisMode(str, Enum):
    PAUSED = 'paused'
    REMOTE = 'remote'
    CARD_VELOCITY = 'card_velocity'
    NATIVE_NAV = 'native_nav'
    MAPPING = 'mapping'
    FAULT = 'fault'


KNOWN_HANDOFF_STAGES = frozenset({
    'read_fault_state', 'idle_handoff', 'hold_software_stop', 'cancel_old_task',
    'pause_old_tracker', 'confirm_cancel_stationary', 'release_software_stop',
    'confirm_release_state', 'confirm_release_stationary', 'validate_runtime',
})


class ChassisCoordinator:
    """Single owner of Kuavo 5-W base mode, handoff, prewarm, and remote policy."""

    def __init__(self, bundle):
        self.bundle = bundle
        self._prewarm_error = None
        self._prewarm_retry_at = 0.0

    def route_key(self):
        return (self.bundle._stop_epoch, self.bundle.ros1.connection)

    def upper_route_ready(self, key=None):
        b = self.bundle
        expected = self.route_key() if key is None else key
        return b._upper_route_key == expected and b.upper_bridge.info().get('state') == 'ready'

    def mode_and_reason_locked(self, enabled, velocity, bridge, owners, transition):
        """Caller holds tracker.lock: derive (ChassisMode, remote_block_reason)."""
        b = self.bundle
        if b.spatial.mapping_active():
            return ChassisMode.MAPPING, 'mapping_active'
        if b.spatial.unresolved():
            if b.spatial.preparation_recoverable():
                return ChassisMode.PAUSED, 'recoverable_chassis_preparation'
            return ChassisMode.FAULT, 'unresolved_chassis_operation_call_stop_nav'
        if b.spatial.boot_remote_pending():
            return ChassisMode.PAUSED, 'boot_remote_pending'
        if 'base' in owners:
            tool = owners['base']
            mode = (ChassisMode.NATIVE_NAV if tool == 'controlled_spatial'
                    else ChassisMode.CARD_VELOCITY)
            return mode, f'base_action_active:{tool}'
        if transition is not None:
            return ChassisMode.PAUSED, f"transition_in_progress:{transition['action']}"
        if enabled is not True:
            return ChassisMode.PAUSED, 'control_disabled_call_enable_remote'
        if b.state.motion_blocked:
            return ChassisMode.PAUSED, 'motion_blocked_call_enable_remote'
        if velocity is not True:
            return ChassisMode.PAUSED, 'upper_velocity_disabled'
        if b._upper_route_key != self.route_key():
            return ChassisMode.PAUSED, 'upper_route_not_established'
        if bridge.get('state') != 'ready':
            return ChassisMode.PAUSED, f"bridge_not_ready:{bridge.get('state', 'unknown')}"
        if bridge.get('remote_state') != 'ready':
            return ChassisMode.PAUSED, f"remote_state:{bridge.get('remote_state', 'unavailable')}"
        return ChassisMode.REMOTE, None

    def bridge_owner_locked(self):
        """Caller holds tracker.lock: compute chassis bridge owner ('card'|'remote'|'hold')."""
        b = self.bundle
        active = b.tracker._active.get('base')
        transition = b._transition
        boot_final = (transition is not None and transition.get('tool') == 'boot_remote_ready'
                      and not b.state.motion_blocked
                      and b._upper_route_key == self.route_key())
        if transition is not None and not boot_final:
            if (transition.get('tool') == 'boot_remote_ready'
                    and transition.get('boot_zero_input') is True):
                return 'card'
            return 'card' if transition.get('tool') in ('base_drive', 'base_servo', 'remote_control') else 'hold'
        if active:
            return 'card' if active[1] in ('base_drive', 'base_servo') else 'hold'
        try:
            enabled = b.state.confirmed_enable()
        except RuntimeError:
            enabled = False
        if (not b._closing and not b.state.motion_blocked and not b.spatial.unresolved()
                and not b.spatial.mapping_active() and enabled is True
                and b.state.read('upper_velocity_enabled')[0] is True
                and b._upper_route_key == self.route_key()):
            return 'remote'
        return 'hold'

    def need_idle_prewarm_locked(self, *, dry_run, has_command, has_lease, startup):
        """Caller holds tracker.lock: true when base_servo should pre-warm upper route."""
        return (
            not dry_run and not has_command and not has_lease
            and (startup['state'] == 'running' or self.bundle.spatial.preserve_upper_route())
            and time.monotonic() >= self._prewarm_retry_at
            and not self.upper_route_ready()
        )

    def execute_upper_handoff(self, token, upper_route_key, *, persist_preparation=True):
        """Shared guarded chassis upper_handoff used by start_motion and prewarm."""
        b = self.bundle
        with b.spatial._native_lock:
            if persist_preparation:
                with b.tracker.lock:
                    b._check_transition(token)
                    b.spatial._preparation = {'delivery_uncertain': False, 'stage': 'observe_chassis_auto'}
                    b.spatial._persist()
            b.spatial.ensure_auto_for_motion(token)
            if persist_preparation:
                with b.tracker.lock:
                    b._check_transition(token)
                    b.spatial._preparation = {'delivery_uncertain': True,
                        'operation': 'upper_handoff', 'stage': 'native_upper_handoff'}
                    b.spatial._persist()
            handoff = b.spatial.client.native('upper_handoff')
            with b.tracker.lock:
                b._check_transition(token)
                if persist_preparation and handoff.get('delivery_uncertain') is False:
                    b.spatial._preparation = {'delivery_uncertain': False,
                        'operation': 'upper_handoff', 'stage': handoff.get('stage'),
                        'error_code': handoff.get('error_code')}
                    b.spatial._persist()
                if (handoff.get('success') is not True or handoff.get('stationary') is not True
                        or handoff.get('software_estop') is not False
                        or handoff.get('velocity_source') != 'nav_mpc_move_base'):
                    stage = handoff.get('stage')
                    detail = '_at_' + stage if stage in KNOWN_HANDOFF_STAGES else ''
                    raise RuntimeError('upper_chassis_velocity_handoff_unconfirmed' + detail)
                if persist_preparation:
                    b.spatial._preparation = None
                    b.spatial._persist()
                b._upper_route_key = upper_route_key
                return handoff

    def prewarm_upper_route(self, request_epoch=None):
        """Pre-warm upper velocity bridge & chassis mux while base_servo is idle."""
        b = self.bundle
        with b.tracker.lock:
            if (b._closing or b._transition is not None
                    or b.state.motion_blocked
                    or 'base' in b.tracker._active
                    or b.spatial.mapping_active()
                    or b.spatial.unresolved()
                    or b.spatial.boot_remote_pending()):
                return
            if request_epoch is not None and request_epoch != b._stop_epoch:
                return
            if time.monotonic() < self._prewarm_retry_at:
                return
            key = self.route_key()
            if self.upper_route_ready(key):
                return
            token = b._new_transition('prewarm_upper_route')
            token['tool'] = 'base_servo_prewarm'
        try:
            b.upper_bridge.ensure()
            with b.tracker.lock:
                b._check_transition(token)
                need_handoff = b._upper_route_key != key
            if need_handoff:
                self.execute_upper_handoff(token, key, persist_preparation=False)
            with b.tracker.lock:
                ready = self.upper_route_ready(key)
            if ready:
                self._prewarm_error = None
                self._prewarm_retry_at = 0.0
            else:
                self._prewarm_error = 'upper_handoff_unconfirmed'
                self._prewarm_retry_at = time.monotonic() + 5.0
        except Exception as exc:
            self._prewarm_error = f'{type(exc).__name__}: {exc}'[:200]
            self._prewarm_retry_at = time.monotonic() + 5.0
            print(f'[base_servo] prewarm skipped: {self._prewarm_error}', flush=True)
        finally:
            b._end_control(token)

    def enable_remote(self):
        """Explicit operator action: enable BaseArm, arm velocity bridge, hand back to H12."""
        b = self.bundle
        with b.tracker.lock:
            b.state.require_motion_enabled()
            b.sensors.require_profile()
            if b.spatial.mapping_active():
                raise RuntimeError('manual_mapping_owns_chassis_finish_mapping_first')
            if b.spatial.unresolved() and not b.spatial.preparation_recoverable():
                raise RuntimeError(b.spatial.motion_block_reason())
            need_prepare = b.spatial.preparation_recoverable()
            epoch = b._stop_epoch
            b.boot_remote.cancel('operator_enable_remote')
        if need_prepare:
            b.spatial.prepare_chassis(request_epoch=epoch)
        b.upper_bridge.ensure()
        lease = b.start_motion('base', 'remote_control', (3,), lambda: None,
                               request_epoch=epoch, notify=False)
        with b.tracker.lock:
            if b.tracker.current('base', lease[0]):
                b.tracker.finish('base', lease[0], 'remote_control', 'cancelled',
                                 {'reason': 'operator_enable_remote'})
        return {'state': 'ready', 'control_ownership': b.control_ownership()}
