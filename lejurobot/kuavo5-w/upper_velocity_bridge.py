"""Driver-leased upper-to-chassis velocity bridge for Kuavo 5-W."""
import json
import os
from pathlib import Path
import select
import threading
import time

from bootstrap import load_secrets, logsafe_source


def stream_source(navigation_source):
    root = Path(__file__).parent / 'host'
    source = 'NAVIGATION_SOURCE = ' + repr(navigation_source) + '\n'
    source += 'LOGSAFE_SOURCE = ' + repr(logsafe_source()) + '\n'
    source += (root / 'upper_input_gate.py').read_text() + '\n'
    source += (root / 'upper_velocity_bridge.py').read_text()
    return source


class BridgeStream:
    def __init__(self, client):
        self.stop_lock = threading.Lock()
        self._read_buffer = bytearray()
        manager = client.provisioner
        target = manager._target('chassis')
        source = stream_source(client._source)
        self.process = manager.transport.open_stream(
            'chassis', target,
            {'master': target.get('master', 'http://127.0.0.1:11311'),
             'ros_ip': target['ros_ip'],
             'upper_master': manager.settings.get('master', 'http://192.168.26.1:11311')},
            source,
            load_secrets(os.environ.get('KUAVO_SSH_SECRETS', str(manager.state_dir / 'ssh-secrets.json'))))
        os.set_blocking(self.process.stdin.fileno(), False)

    def read(self, timeout):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            newline = self._read_buffer.find(b'\n')
            if newline >= 0:
                if newline > 1024:
                    raise ValueError('oversized_bridge_reply')
                data = bytes(self._read_buffer[:newline])
                del self._read_buffer[:newline + 1]
                value = json.loads(data)
                if not isinstance(value, dict):
                    raise ValueError('invalid_bridge_reply')
                return value
            if len(self._read_buffer) > 1024:
                raise ValueError('oversized_bridge_reply')
            if not select.select([self.process.stdout], [], [], min(.05, max(0., end - time.monotonic())))[0]:
                continue
            part = os.read(self.process.stdout.fileno(), 4096)
            if not part:
                raise ConnectionError('upper_bridge_stream_disconnected')
            self._read_buffer.extend(part)
        raise TimeoutError('upper_bridge_guard_timeout')

    def send(self, value):
        payload = (json.dumps(value) + '\n').encode()
        if len(payload) > 1024 or os.write(self.process.stdin.fileno(), payload) != len(payload):
            raise RuntimeError('upper_bridge_stream_write_failed')

    def stop(self):
        with self.stop_lock:
            if not self.process.stdin.closed:
                self.process.stdin.close()  # EOF also stops the chassis-local guard.

    def close(self):
        self.stop()
        try:
            self.process.wait(timeout=1)
        except Exception:
            self.process.kill()
            self.process.wait(timeout=1)
        self.process.stdout.close()


class UpperVelocityBridge:
    """Driver heartbeat grants the chassis bridge only the current base lease."""
    def __init__(self, bundle):
        self.bundle = bundle
        self.lock = threading.Lock()
        self.thread = None
        self.stop_event = threading.Event()
        self.ready = threading.Event()
        self.error = None
        self.forwarded = 0
        self.remote_state = 'unavailable'
        self.input_owner = None
        self.input_ack_count = 0
        self.return_requested = False
        self.return_thread = None
        self.monitor_thread = None
        self.closed = threading.Event()
        self.remote_error = None
        self.last_control = None
        self.last_epoch = getattr(bundle, '_stop_epoch', 0)
        self.external_resume = False
        self.return_after = 0.
        self.observed_connection = None
        self.remote_retry_at = 0.
        self.remote_stage = 'idle'

    def request_return(self, tool, result=None):
        if tool in ('base_drive', 'base_servo', 'controlled_spatial'):
            self.return_requested = True
            self.external_resume = False
            navigation = str((result or {}).get('completion_basis', '')).startswith('native_task_id')
            self.return_after = time.monotonic() + (10. if navigation else 0.)

    def defer_return(self):
        with self.bundle.tracker.lock:
            self.return_after = time.monotonic() + 10.

    def start_monitor(self):
        if self.monitor_thread is not None:
            return
        def monitor():
            while not self.closed.wait(.1):
                try:
                    self.consider_return()
                except Exception:
                    self.remote_error = 'remote_return_state_unavailable'
        self.monitor_thread = threading.Thread(target=monitor, daemon=True, name='remote-control-return')
        self.monitor_thread.start()

    def consider_return(self):
        b = self.bundle
        with b.tracker.lock:
            boot_pending = getattr(b.spatial, 'boot_remote_pending', lambda: False)
            if boot_pending():
                return
            try:
                enabled = b.state.confirmed_enable()
            except RuntimeError:
                return
            if self.last_epoch != b._stop_epoch:
                self.last_epoch = b._stop_epoch
                self.return_requested = self.external_resume = False
                self.last_control = enabled
                return
            if (self.last_control is False and enabled is True
                    and 'base' not in b.tracker._active and b._transition is None):
                # An operator's explicit controller re-enable is a new action;
                # this monitor never issues enable_control itself.
                self.return_requested = self.external_resume = True
            connection = b.ros1.connection
            if connection != self.observed_connection:
                # Rebuild only an already enabled, unblocked session. Never
                # enable after boot, operator pause or a failed control write.
                if (enabled is True and not b.state.motion_blocked and connection[0]
                        and not b.spatial.unresolved() and not b.spatial.mapping_active()
                        and not self.return_requested):
                    if 'base' not in b.tracker._active and b._transition is None:
                        self.observed_connection = connection
                        self.return_requested = True
                        self.return_after = time.monotonic()
                    elif 'base' in b.tracker._active:
                        # A base action owns the chassis; its completion calls request_return().
                        self.observed_connection = connection
                    # Otherwise only a transient non-base transition is in flight;
                    # defer consuming observed_connection until it finishes.
                else:
                    self.observed_connection = connection
            self.last_control = enabled
            if (not self.return_requested or enabled is not True or b._closing
                    or b._transition is not None or 'base' in b.tracker._active
                    or b.spatial.unresolved() or b.spatial.mapping_active()
                    or (b.state.motion_blocked and not self.external_resume)
                    or (self.return_thread and self.return_thread.is_alive())):
                return
            if time.monotonic() < self.remote_retry_at:
                return
            if not self.external_resume and time.monotonic() < self.return_after:
                return
            if (b._upper_route_key == (b._stop_epoch, b.ros1.connection)
                    and b.state.read('upper_velocity_enabled')[0] is True):
                self.return_requested = self.external_resume = False
                return  # The existing upper route can hand back after neutral.
            epoch = b._stop_epoch
            self.return_requested = self.external_resume = False
        def restore():
            def validate():
                if b.state.confirmed_enable() is not True:
                    raise RuntimeError('remote_return_requires_existing_enable')
            try:
                self.remote_stage = 'readiness'
                # No control write before image identity, publishers and the
                # SSH bridge are ready. Startup ordering is asynchronous.
                if not b.ros1.motion_ready:
                    raise RuntimeError('remote_return_waiting_for_publishers')
                b.sensors.require_profile()
                self.remote_stage = 'bridge_start'
                self.ensure()
                self.remote_stage = 'control_handoff'
                lease = b.start_motion('base', 'remote_control', (3,), lambda: None, validate,
                                       request_epoch=epoch, notify=False)
                b.tracker.finish('base', lease[0], 'remote_control', 'cancelled', {'reason': 'remote_handoff_ready'})
                self.remote_error = None
                self.remote_stage = 'ready'
            except Exception as exc:
                self.remote_error = 'remote_return_' + self.remote_stage + ': ' + type(exc).__name__
                # Retry only pre-write readiness. Mutating failures must use
                # confirmed-stop recovery, never replay an uncertain release.
                if self.remote_stage in ('readiness', 'bridge_start'):
                    with b.tracker.lock:
                        if epoch == b._stop_epoch and not b.state.motion_blocked:
                            self.return_requested = True
                            self.remote_retry_at = time.monotonic() + 2.
        self.return_thread = threading.Thread(target=restore, daemon=True, name='remote-control-handoff')
        self.return_thread.start()

    def ensure(self):
        with self.lock:
            self.ready.clear()
            if self.thread is None or not self.thread.is_alive():
                self.stop_event = threading.Event()
                self.ready = threading.Event()
                self.error, self.forwarded = None, 0
                self.thread = threading.Thread(target=self._run, daemon=True, name='upper-velocity-bridge')
                self.thread.start()
        if not self.ready.wait(15) or self.error:
            raise RuntimeError('upper_velocity_bridge_not_ready')

    def wait_remote_ready(self, check, timeout=5.):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            check()
            if self.error or self.thread is None or not self.thread.is_alive():
                raise RuntimeError('upper_velocity_bridge_failed_during_remote_handoff')
            if self.remote_state == 'ready':
                return
            self.closed.wait(.05)
        raise RuntimeError('upper_bridge_remote_ready_unconfirmed')

    def wait_input_owner(self, expected, check, timeout=5.):
        initial = self.input_ack_count
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            check()
            if self.error or self.thread is None or not self.thread.is_alive():
                raise RuntimeError('upper_velocity_bridge_failed_during_input_handoff')
            if self.input_ack_count > initial and self.input_owner == expected:
                return
            self.closed.wait(.05)
        raise RuntimeError('upper_bridge_input_owner_unconfirmed')

    def allowed(self):
        with self.bundle.tracker.lock:
            active = self.bundle.tracker._active.get('base')
            return bool(
                active and active[1] in ('base_drive', 'base_servo')
                and not self.bundle._closing and self.bundle._transition is None
                and not self.bundle.state.motion_blocked
                and self.bundle._upper_route_key == (self.bundle._stop_epoch, self.bundle.ros1.connection)
                and self.bundle.state.read('upper_velocity_enabled')[0] is True
                and not self.bundle.spatial.mapping_active())

    def owner(self):
        with self.bundle.tracker.lock:
            b = self.bundle
            active = b.tracker._active.get('base')
            transition = b._transition
            boot_final = (transition is not None and transition.get('tool') == 'boot_remote_ready'
                          and not b.state.motion_blocked
                          and b._upper_route_key == (b._stop_epoch, b.ros1.connection))
            if transition is not None and not boot_final:
                if (transition.get('tool') == 'boot_remote_ready'
                        and transition.get('boot_zero_input') is True):
                    return 'card'  # Input only; allowed() still blocks output.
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
                    and b._upper_route_key == (b._stop_epoch, b.ros1.connection)):
                return 'remote'
            return 'hold'

    def _run(self):
        stream, stop_confirmed = None, False
        try:
            stream = BridgeStream(self.bundle.spatial.client)
            reply = stream.read(12)
            if reply.get('state') != 'held':
                raise RuntimeError('upper_bridge_handshake_failed')
            seq = 0
            while not self.stop_event.is_set():
                owner = self.owner()
                stream.send({'nonce': reply['nonce'], 'seq': seq,
                             'allow': self.allowed() or owner == 'remote', 'owner': owner})
                reply = stream.read(1.)
                if (reply.get('state') == 'stopped' and reply.get('stationary') is True
                        and reply.get('bridge_zero_sent') is True):
                    stop_confirmed = True
                    raise RuntimeError('upper_bridge_remote_stopped')
                if reply.get('state') != 'ready' or reply.get('seq') != seq:
                    raise RuntimeError('upper_bridge_lease_failed')
                if reply.get('forwarded_nonzero'):
                    self.forwarded += 1
                self.remote_state = reply.get('remote_state', 'unavailable')
                self.input_owner = reply.get('input_owner')
                self.input_ack_count += 1
                if reply.get('input_owner') == owner:
                    self.ready.set()
                seq += 1
                self.stop_event.wait(.04)
        except Exception as exc:
            self.error = str(exc) if str(exc).startswith(('upper_bridge_',)) else type(exc).__name__
            self.ready.set()
            # The chassis helper zeros independently. Prevent further driver
            # publication once an established stream fails.
            with self.bundle.tracker.lock:
                self.bundle._upper_route_key = None
        finally:
            if stream is not None:
                try:
                    stream.stop()
                    if not stop_confirmed:
                        reply = stream.read(8.)
                        stop_confirmed = (reply.get('state') == 'stopped' and reply.get('stationary') is True
                                          and reply.get('bridge_zero_sent') is True)
                    if not stop_confirmed:
                        self.error = 'upper_bridge_stop_unconfirmed'
                except Exception:
                    self.error = self.error or 'upper_bridge_stop_unconfirmed'
                finally:
                    if not stop_confirmed:
                        with self.bundle.tracker.lock:
                            self.bundle.state.motion_blocked = True
                            self.bundle.spatial.record_preparation_unresolved('upper_bridge_stop_unconfirmed')
                    stream.close()

    def info(self):
        return {'state': 'error' if self.error else 'ready' if self.ready.is_set() else 'idle',
                'error': self.error, 'forwarded_nonzero_frames': self.forwarded,
                'remote_state': self.remote_state,
                'remote_return_error': self.remote_error,
                'remote_return_stage': self.remote_stage,
                'watchdog_ms': 300}

    def close(self):
        self.closed.set()
        self.stop_event.set()
        if self.thread and self.thread is not threading.current_thread():
            self.thread.join(timeout=10)
        if self.monitor_thread:
            self.monitor_thread.join(timeout=1)
        if self.return_thread:
            self.return_thread.join(timeout=1)
