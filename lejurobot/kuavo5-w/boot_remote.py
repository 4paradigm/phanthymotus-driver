"""One-shot, persistent first-boot handoff to H12 remote; never a recovery loop.

Claims a durable per-host-boot and per-controller-boot permit before delegating
the actual BaseArm enable and chassis velocity handoff to ChassisCoordinator.
"""
from pathlib import Path
import threading
import time
from uuid import UUID

from spatial_client import NavigationStateUnavailable


class BootRemote:
    WINDOW_S = 180.

    def __init__(self, bundle, enabled=False):
        if type(enabled) is not bool:
            raise ValueError('host_runtime.remote_ready_on_first_boot must be a YAML boolean')
        self.bundle, self.enabled = bundle, enabled
        self.closed = threading.Event()
        self.cancelled = False
        self.thread = None
        self.status = {'state': 'waiting' if enabled else 'disabled'}
        self.connection = None
        self.deadline = None
        self.enrolled = not enabled
        if enabled:
            try:
                host_boot = str(UUID(Path('/proc/sys/kernel/random/boot_id').read_text().strip()))
                self.enrolled = bundle.spatial.store.claim_boot_remote('driver-host:' + host_boot)
                if not self.enrolled:
                    self.status = {'state': 'skipped', 'reason': 'driver_already_started_this_host_boot'}
            except Exception:
                self.status = {'state': 'skipped', 'reason': 'persistent_host_boot_permit_unavailable'}

    def info(self):
        with self.bundle.tracker.lock:
            return dict(self.status)

    def cancel(self, reason):
        self.cancelled = True
        if self.enabled and self.status['state'] not in ('ready', 'error', 'skipped'):
            self.status = {'state': 'skipped', 'reason': reason}

    @staticmethod
    def permit(boot):
        if not boot or boot.get('state') != 'complete':
            return None
        try:
            identity = str(UUID(boot['boot_id']))
        except (KeyError, ValueError, TypeError, AttributeError):
            return None
        if (boot.get('launch_ownership') != 'service' or not boot.get('initialization_requested')
                or not boot.get('initialization_accepted') or not boot.get('boot_pause_confirmed')
                or boot.get('initial_control_mode') != 3):
            return None
        return identity

    def _readiness(self, boot):
        if boot['age_s'] > 1.:
            return 'waiting_for_fresh_boot_feedback'
        try:
            self.bundle.state.confirmed_enable()
        except RuntimeError:
            return 'waiting_for_enable_verification'
        try:
            self.bundle.sensors.require_profile()
        except RuntimeError:
            return 'waiting_for_robot_identity'
        if boot.get('g12_source_configured') is False:
            return 'waiting_for_g12_source_unconfigured'
        if (not isinstance(boot.get('g12_owner'), str) or not boot['g12_owner'].startswith('/')
                or type(boot.get('g12_age_s')) not in (int, float)
                or not 0 <= boot['g12_age_s'] <= .3 or boot.get('g12_neutral') is not True):
            return 'waiting_for_verified_neutral_g12'
        return None

    def _eval_locked(self, b):
        connection = b.ros1.connection
        if self.connection is None and connection[0]:
            self.connection = connection
        elif self.connection is not None and connection != self.connection:
            self.status = {'state': 'skipped', 'reason': 'control_connection_changed_no_automatic_retry'}
            return None, None, False, False, True
        boot = b.state.snapshot()['controller_boot']
        identity = self.permit(boot)
        if identity is None:
            if boot and boot.get('state') in ('complete', 'failed'):
                self.status = {'state': 'skipped', 'reason': 'fresh_boot_permit_unavailable'}
                return None, None, False, False, True
            return None, None, False, False, False
        age = boot.get('ready_age_s')
        now = time.monotonic()
        within_window = type(age) in (int, float) and 0 <= age <= self.WINDOW_S
        if within_window:
            proposed = now + self.WINDOW_S - age
            self.deadline = proposed if self.deadline is None else min(self.deadline, proposed)
            within_window = now <= self.deadline
        spatial_blocked = (
            b.spatial.mapping_active()
            or (b.spatial.boot_handoff_blocked()
                and not getattr(b.spatial, 'preparation_recoverable', lambda: False)())
        )
        blocked = ('base' in b.tracker._active or spatial_blocked)
        return boot, identity, within_window, blocked, None

    def attempt(self):
        b = self.bundle
        client = None
        with b.tracker.lock:
            if not self.enabled or not self.enrolled:
                return True
            boot, identity, within_window, blocked, done = self._eval_locked(b)
            if done is not None:
                return done
            if within_window and not (blocked or self.cancelled or self.closed.is_set()):
                if b._transition is not None:
                    self.status = {'state': 'waiting', 'stage': 'waiting_for_transition',
                                   'motion_target_sent': False}
                    return False
                stage = self._readiness(boot)
                if stage:
                    self.status = {'state': 'waiting', 'stage': stage, 'motion_target_sent': False}
                    return False
                client = getattr(b.spatial, 'client', None)
        if client is not None:
            try:
                client.observe(required=('agvState', 'state'))
            except NavigationStateUnavailable:
                with b.tracker.lock:
                    if not (self.cancelled or self.closed.is_set()):
                        self.status = {'state': 'waiting', 'stage': 'waiting_for_chassis_feedback',
                                       'motion_target_sent': False}
                return False
        with b.tracker.lock:
            if client is not None:
                boot, identity, within_window, blocked, done = self._eval_locked(b)
                if done is not None:
                    return done
                if within_window and not (blocked or self.cancelled or self.closed.is_set()) and b._transition is not None:
                    self.status = {'state': 'waiting', 'stage': 'waiting_for_transition',
                                   'motion_target_sent': False}
                    return False
            if (self.cancelled or self.closed.is_set() or not within_window or boot['age_s'] > 1.
                    or blocked or b._transition is not None):
                self.status = {'state': 'skipped', 'reason': 'boot_window_expired_or_control_already_used'}
                return True
            if b.state.confirmed_enable() is not False:
                self.status = {'state': 'skipped', 'reason': 'boot_remote_requires_confirmed_initial_pause'}
                return True
            if not b.spatial.store.claim_boot_remote(identity):
                self.status = {'state': 'skipped', 'reason': 'boot_permit_already_consumed'}
                return True
            self.status = {'state': 'preparing', 'message': 'Preparing G12 remote control; no motion target is sent.'}
        try:
            b.chassis.enable_remote_for_boot()
            with b.tracker.lock:
                self.status = {'state': 'ready', 'controller': 'g12_upper_mpc', 'motion_target_sent': False}
        except Exception as exc:
            with b.tracker.lock:
                self.status = {'state': 'error', 'error': str(exc)[:200], 'automatic_retry': False}
        return True

    def start(self):
        if not self.enabled or not self.enrolled or self.thread is not None:
            return
        def run():
            while not self.closed.is_set():
                try:
                    if self.attempt():
                        return
                except Exception as exc:
                    with self.bundle.tracker.lock:
                        self.status = {'state': 'error', 'error': str(exc)[:200], 'automatic_retry': False}
                    return
                self.closed.wait(.2)
        self.thread = threading.Thread(target=run, daemon=True, name='boot-remote-ready')
        self.thread.start()

    def close(self):
        self.cancel('driver_shutdown')
        self.closed.set()
        if self.thread and self.thread is not threading.current_thread():
            self.thread.join(timeout=2)
