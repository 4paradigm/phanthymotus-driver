"""One gamepad subscription, two guarded PiPER sessions, alternating motion only."""
import os
import threading

from agilex.piper.runtime import PiperRuntime
from agilex.piper.teleop_control import TeleopControl


class _DualPeerLink:
    """Declared public peer interface between alternating dual-arm sessions."""

    def __init__(self, arms, peer_side):
        self._arms = arms
        self._peer_side = peer_side

    def _peer(self):
        return self._arms[self._peer_side]

    def hardware_state(self):
        return self._peer().hardware_state()

    def is_cancel_requested(self):
        return self._peer().is_cancel_requested()

    def is_settled(self):
        return self._peer().is_settled()

    def has_input_fault(self):
        return self._peer().has_input_fault()

    def is_ready_for_peer_stream(self):
        peer = self._peer()
        return (peer.hardware_state() == 'armed' and peer.is_settled()
                and not peer.is_cancel_requested() and not peer.has_input_fault())

    def request_cancel(self):
        self._peer().request_cancel()

    def deliver_frame(self, frame, now):
        self._peer().ingest_validated_frame(frame, now)

    def deliver_input_error(self, exc):
        self._peer().report_invalid_input(exc)


class DualTeleopControl:
    def __init__(self, ros, config, runtime):
        cfg = config['teleop_control']
        arms = cfg.get('arms')
        if (not isinstance(arms, dict) or set(arms) != {'left', 'right'}
                or config.get('can_transport', 'socketcan') != 'socketcan'
                or 'PIPER_TELEOP_SIDE' in os.environ or 'deadman_side' in cfg):
            raise ValueError('Dual teleop requires left/right SocketCAN arms and no single-side override.')
        if not config.get('can_interface') or not config.get('joint_limits_deg'):
            raise ValueError('Dual teleop requires a primary CAN interface and joint limits.')
        self.arms = {}
        self.lock = threading.RLock()
        self.lifecycle = threading.RLock()
        for side in ('left', 'right'):
            params = arms[side]
            if not isinstance(params, dict) or set(params) - {'can_interface', 'workspace', 'tip_offset_z_m'}:
                raise ValueError('Invalid dual arm configuration')
            interface = params.get('can_interface')
            if not isinstance(interface, str) or not interface or interface.strip() != interface:
                raise ValueError('Each arm needs an explicit CAN interface.')
            if (interface == config['can_interface']) != (side == 'left'):
                raise ValueError('Left must use the primary CAN interface; right must use a different one.')
            settings = {**cfg, 'deadman_side': side}
            for key in ('workspace', 'tip_offset_z_m'):
                if key in params:
                    settings[key] = params[key]
            local = {**config, 'teleop_control': settings, 'can_interface': interface}
            owner = runtime
            if side == 'right':
                local['data_dir'] = str(runtime.data_dir / 'teleop-right')
                owner = PiperRuntime(local)
            peer_side = 'right' if side == 'left' else 'left'
            arm = TeleopControl(ros, local, runtime=owner, lock=self.lock,
                                peer=_DualPeerLink(self.arms, peer_side))
            self.arms[side] = arm
        self.left, self.right = self.arms['left'], self.arms['right']

    def get_tool(self):
        tool = self.left.get_tool()
        tool['title'] = 'Teleop Control (dual)'
        tool['description'] = 'One gamepad, alternating arms. Arm each side explicitly; release both before switching.'
        schema = tool['inputSchema']
        schema['properties']['side'] = {'type': 'string', 'enum': ['left', 'right'], 'title': 'Arm side'}
        for action in ('arm', 'exit_teaching_and_hold'):
            schema['x-action-params'][action]['params'].insert(0, 'side')
        for action in ('stop', 'disarm'):
            schema['x-action-params'][action]['description'] = 'Both arms: ' + schema['x-action-params'][action]['description']
        return tool

    def get_tools(self):
        return [self.get_tool()]

    def start(self):
        # Canvas start binds the topic; bundle startup must not open CAN.
        pass

    def _info(self):
        for arm in self.arms.values():
            arm.drain_preview()
        with self.lock:
            states = {side: arm.snapshot_info(drain=False) for side, arm in self.arms.items()}
            return {'state': states['left']['state'], 'mode': 'dual', 'arms': states,
                    'dry_run': all(s['dry_run'] for s in states.values()),
                    'ready_to_select': all(s['settled_for_selection'] and s['input_state'] == 'ready'
                                           for s in states.values())}

    def _cancel(self):
        # Signal both before waiting for either worker's measured hold.
        for arm in self.arms.values():
            arm.request_cancel()

    def stop(self):
        with self.lifecycle:
            with self.lock:
                prior = {side: arm.is_prior_unconfirmed() for side, arm in self.arms.items()}
            self._cancel()
            errors = []
            try:
                self.left.stop(clear_unconfirmed=prior['left'])
            except Exception as exc:
                errors.append(exc)
            try:
                self.right.stop(clear_unconfirmed=prior['right'])
            except Exception as exc:
                errors.append(exc)
            finally:
                try:
                    self.right.runtime.disconnect()
                except Exception as exc:
                    errors.append(exc)
            if errors:
                raise errors[0]

    def dispatch(self, action, args):
        if action in ('info', 'trace', 'stop', 'disarm'):
            extra = set(args) - {'_tool_name', 'action', 'instance_id', 'input_topic'}
            if extra:
                raise ValueError(f'Unexpected dual teleop parameters: {sorted(extra)}')
        if action == 'info':
            return self._info()
        if action == 'trace':
            with self.lock:
                return {'arms': {side: arm.dispatch(action, args) for side, arm in self.arms.items()}}
        if action == 'stop':
            self.stop()
            return self._info()
        if action == 'disarm':
            self._cancel()
            with self.lifecycle:
                self._cancel()
                errors = []
                for arm in self.arms.values():
                    try:
                        arm.disarm()
                    except Exception as exc:
                        errors.append(exc)
                if errors:
                    raise errors[0]
                return self._info()
        with self.lifecycle:
            if action == 'start':
                self.left.dispatch(action, args)
                with self.lock:
                    self.right.attach_shared_input(self.left)
                    self.right.apply_viewpoint(self.left.invert_x, self.left.invert_y)
                return self._info()
            if action not in ('arm', 'exit_teaching_and_hold'):
                raise ValueError('Unsupported dual teleop action')
            side = args.get('side')
            if side not in ('left', 'right'):
                raise ValueError('Explicit side required: left or right')
            arm = self.arms[side]
            with self.lock:
                allowed = ('disarmed', 'armed') if action == 'arm' else ('disarmed',)
                if (arm.peer.hardware_state() not in allowed
                        or arm.hardware_state() != 'disarmed'
                        or arm.peer.is_cancel_requested()):
                    raise RuntimeError('Check both arm states before takeover.')
                for session in self.arms.values():
                    session.require_released_input()
            result = arm.dispatch(action, {k: v for k, v in args.items() if k != 'side'})
            return {**result, 'side': side}
