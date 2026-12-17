"""Single-owner, one-observation TRON2 pick and place on the adapter loop."""
import asyncio
import copy
import logging
import re
import time
from uuid import uuid4

from .geometry import (OPERATIONAL_LIMITS, align_depth, configured_arm, load_config, plan_transfer,
                       validate_args, validate_config_overrides)
from .inputs import ObservationInputs, TOPIC_IN, topic_in
from .motion import Motion

NAME = 'vision_pick_and_drop'
MOTIONS = ('observe', 'grab_to', 'grab_by')
TTL = 30
ACP_TIMEOUT = 1200
POINT = ['start_point_x', 'start_point_y']
TARGET = ['target_point_x', 'target_point_y']
DELTA = ['delta_x', 'delta_y']
OPTIONAL = ['rotation_deg', 'observation_id']
PARAMS = {'observe': ['confirm_motion'], 'cancel': [], 'recover': ['confirm_recovery'],
          'grab_to': POINT + TARGET + OPTIONAL + ['confirm_motion'],
          'grab_by': POINT + DELTA + OPTIONAL + ['confirm_motion']}

COMMON_CONFIG = {
    'observation_q': dict(type='string', title='Observation joints (rad)',
                          description='14 comma-separated angles, left 7 then right 7. Blank restores the host pose.'),
    'table_z_m': dict(title='Table Z (m)', description='Table surface height in the robot base frame.'),
    'table_z_min_m': dict(title='Minimum TCP Z (m)', description='At least 5 mm above the table in the base frame.'),
    'speed': dict(title='Gripper speed', description='Active jaw speed setting (1–100).', advanced=True),
    'force': dict(title='Gripper force', description='Active jaw force setting (1–100), not newtons.', advanced=True),
}


def reject(code, message):
    return dict(state='error', ok=False, code=code, message=message, motion_sent=False)


class PickPlacePlugin:
    name = NAME
    motions = MOTIONS
    params = PARAMS
    optional = OPTIONAL
    topics = TOPIC_IN
    require_objects = True
    config_fields = {
        **COMMON_CONFIG,
        'grasp_offset_m': dict(title='Grasp offset (m)', description='Signed Z offset from object top to TCP.'),
        'approach_m': dict(title='Approach (m)', description='Height above the grasp pose.', advanced=True),
        'lift_m': dict(title='Lift (m)', description='Height above the grasp pose during transfer.', advanced=True),
        'open_mm': dict(title='Open gap (mm)', description='More than 3 mm wider than the closed gap.', advanced=True),
        'close_mm': dict(title='Closed gap (mm)', description='Target jaw gap when grasping.', advanced=True),
    }
    input_error = 'Wire RGB, depth and VOP from the same calibrated left or right wrist'
    argument_error = 'Invalid coordinates, displacement or rotation'
    verification = {'grasp_checked': False, 'grasp_verified': False}

    def __init__(self, adapter):
        self.adapter = adapter
        self.overrides = {}
        self.inputs = self.observation = self.last = None
        self.active = self.task = None
        self.closed = self.blocked = False

    def tool(self):
        descriptions = {
            'observe': 'Confirm both hands are empty and the path is clear. Move to observation, open the unloaded active jaw and capture settled RGB-D/VOP.',
            'grab_to': 'Use start and target coordinates from the same observation. Pick, lift, optionally rotate, place, release and return.',
            'grab_by': 'As grab_to, but move by signed table millimetres along the image axes (+X right, +Y down).'}
        properties = {
            'rotation_deg': {'type': 'number', 'minimum': -180, 'maximum': 180, 'default': 0,
                             'description': 'Extra rotation after lifting, positive clockwise viewed from above.'},
            **{k: {'type': 'number', 'minimum': -1, 'maximum': 1} for k in POINT + TARGET},
            **{k: {'type': 'number', 'minimum': -1500, 'maximum': 1500,
                   'description': 'Table displacement (mm)'} for k in DELTA}}
        return self._tool(descriptions, properties, (
            'TRON2 DACH calibrated left or right wrist. Call observe first. Use result.objects position X right/Y down '
            'in [-1,1] around image centre. Do not guess missing targets. One transfer per observation '
            'within 30 s. Each motion needs confirm_motion=true. Wait for ACP; do not retry automatically. '
            'Completion does not prove grasp success. Operator recovery required if blocked.'))

    def _tool(self, descriptions, properties, description):
        descriptions.update({
            'recover': 'After on-site checks only: verify stationary feedback and clear a latched fault. No motion, release or ACP.',
            'cancel': 'Cancel this card only. Suppresses further commands, never releases the jaw. Not a physical emergency stop.'})
        props = {
            'action': {'type': 'string', 'enum': [*self.motions, 'cancel', 'recover']},
            'confirm_recovery': {'type': 'boolean', 'const': True,
                                 'description': 'Operator has verified the robot is stopped, both jaws are empty and the scene is safe.'},
            'confirm_motion': {'type': 'boolean', 'const': True,
                               'description': 'Explicit confirmation of motion, empty hands, clear surroundings and safe path.'},
            'observation_id': {'type': 'string', 'maxLength': 128,
                               'description': 'If supplied, must match the latest unconsumed observation.'},
            **properties,
            **{k: {'type': 'string', 'maxLength': 128} for k in ('instance_id', '_trace_id')}}
        schema = {
            'type': 'object', 'required': ['action'], 'additionalProperties': False, 'properties': props,
            'allOf': [{'if': {'properties': {'action': {'const': a}}},
                       'then': {'required': [k for k in self.params[a] if k not in self.optional]}}
                      for a in (*self.motions, 'recover')],
            'x-action-params': {a: dict(params=list(self.params[a]), description=d) for a, d in descriptions.items()},
            'x-completion': {'actions': list(self.motions), 'timeout': ACP_TIMEOUT},
            'x-hooks': {k: {'action': 'cancel'} for k in ('on_interrupt_motion', 'on_interrupt_all')},
            'x-is-dangerous': True, 'x-resource': ['arm_l', 'arm_r', 'head', 'gripper_l', 'gripper_r']}
        config = {k: {'scope': 'instance', 'type': 'number', **field} for k, field in self.config_fields.items()}
        for k in config.keys() & OPERATIONAL_LIMITS.keys():
            config[k]['minimum'], config[k]['maximum'] = OPERATIONAL_LIMITS[k]
        return dict(name=self.name, type='actuator', multiInstance=False, inputSchema=schema,
                    configSchema=dict(type='object', additionalProperties=False, properties=config),
                    topic_in=self._ports(), topic_out=[], description=description)

    def _ports(self, cfg=None):
        side = getattr(self.inputs, 'side', None)
        if side not in ('left', 'right'):
            side = cfg.get('arm') if cfg else None
        if side not in ('left', 'right'):
            side = configured_arm()  # Discovery only; motion always requires full validation.
        return topic_in(side, self.require_objects)

    def _busy_reason(self):
        return self.adapter.pick_busy_reason()

    def _validate(self, action, args):
        validate_args(action, args)

    def _observation_moves(self, motion):
        return motion.observe, motion.verify_observation

    async def _execute(self, job, motion, args, obs):
        steps = plan_transfer(job['action'], args, obs, job['binding'][0])
        job['state'] = 'transferring'
        await motion.transfer(obs, steps)  # verifies drift before sending
        return dict(transfer_completed=True, return_completed=True)

    def invalidate_observation(self):
        self.observation = None

    def _config(self, meta=None):
        def resolve(arm):
            return self.adapter.depth_cameras[f'camera_{arm}_depth'].camera_meta()
        return load_config(self.adapter.reader, resolve if meta is None else meta, overrides=self.overrides)

    def _binding(self, cfg):
        a = self.adapter
        reader = a.reader
        side = cfg['arm']
        rgb, depth = a.cameras[f'camera_{side}'], a.depth_cameras[f'camera_{side}_depth']
        meta = depth.camera_meta()
        if (not reader.connected or reader.ws is None or reader.ws.closed
                or reader.configuration.get('mode') != 'upper_limb'
                or not rgb.info()['available'] or not depth.info()['available']
                or meta is None):
            raise ValueError('Live DACH and calibrated wrist RGB-D required')
        self.inputs.require_ready(cfg)
        return (cfg, meta, self.inputs.identity(), rgb.epoch, rgb.generation, depth.epoch, depth.generation)

    def _valid(self, obs, binding):
        return (obs['ws'] is self.adapter.reader.ws and obs['binding'] == binding
                and time.monotonic() < obs['expires'])

    def _safety(self):
        motion = self.active and self.active.get('motion')
        holding = motion is not None and motion.holding_object_possible
        interrupted = motion is not None and self.active['cancel'].is_set()
        recovery = self.blocked or (interrupted and (holding or motion.motion_blocked))
        return dict(holding_object_possible=holding, grasp_verified=False,
                    motion_blocked=recovery, recovery_required=recovery)

    def _info(self):
        cfg = None
        error = None
        try:
            cfg = self._config()
        except ValueError as exc:
            error = str(exc)  # load_config reports only public validation reasons.
        except Exception:
            error = 'Configuration unavailable'
        if self.observation:
            try:
                if error or not self._valid(self.observation, self._binding(cfg)):
                    self.observation = None
            except Exception:
                self.observation = None
        state = 'error' if self.blocked else 'running' if self.active else 'ready' if self.inputs else 'idle'
        info = dict(state=state, motion_sent=False, topic_in=self._ports(cfg), topic_out=[],
                    inputs=self.inputs.info() if self.inputs else None, configured=error is None,
                    config_error=error, config_overrides=dict(self.overrides), **self._safety(),
                    stage=self.active and self.active['state'], action_id=self.active and self.active['action_id'],
                    observation_required=self.observation is None,
                    observation=copy.deepcopy(self.observation['result']) if self.observation else None,
                    last_result=copy.deepcopy(self.last))
        if cfg is not None:
            info['config'] = {k: cfg[k] for k in self.config_fields if k in cfg}
        return info

    def _cancel(self, stop=False):
        self.observation = None
        if self.active:
            self.active['cancel'].set()
        if stop and self.inputs:
            self.inputs.stop()
            self.inputs = None
        state = 'error' if self.blocked else 'stopping' if self.active else 'idle'
        return dict(state=state, motion_sent=False, observation_required=True, **self._safety())

    async def close(self):
        self.closed = True
        self._cancel(stop=True)
        if self.task:
            await asyncio.shield(self.task)

    async def _recover(self, args):
        if args.get('confirm_recovery') is not True:
            return reject('CONFIRMATION_REQUIRED', 'Confirm on site: robot stopped, both jaws empty and scene safe')
        job = self.active
        if (self.closed or not self.blocked or not job or job['state'] != 'blocked_requires_operator_check'
                or (self.task and not self.task.done())):
            return reject('RECOVERY_UNAVAILABLE', 'Recovery requires a terminal blocked action')
        # Keep the old owner and validated profile. Cancel/stop/close interrupt this check too.
        job['state'] = 'recovering'
        job['cancel'] = asyncio.Event()
        try:
            verifier = Motion(self.adapter.reader, job['binding'][0], job['cancel'])
            await verifier.verify_stopped()
            if self.closed or job['cancel'].is_set():
                raise asyncio.CancelledError
        except (Exception, asyncio.CancelledError):
            job['state'] = 'blocked_requires_operator_check'
            return dict(reject('RECOVERY_FAILED', 'Stationary feedback not confirmed or recovery interrupted'),
                        **self._safety())
        self.active = self.observation = None
        self.blocked = False
        return dict(ok=True, state='ready' if self.inputs else 'idle', motion_sent=False,
                    observation_required=True, **self._safety())

    async def dispatch(self, args):
        if not isinstance(args, dict) or not isinstance(args.get('action', 'info'), str):
            return reject('INVALID_ARGUMENTS', 'Expected an action')
        action = args.get('action', 'info')
        if action not in (*self.params, 'info', 'start', 'stop', 'config'):
            return reject('INVALID_ACTION', 'Unknown action')
        fields = set(self.params[action]) if action in self.params else {'input_topic', 'input_topics', 'camera_info'}
        keys = args.keys() - {'action', 'instance_id', '_trace_id'}
        if action != 'config' and keys - fields:
            return reject('INVALID_ARGUMENTS', 'Unexpected action arguments')
        if action == 'info':
            return self._info()
        if action in ('cancel', 'stop'):
            return self._cancel(stop=action == 'stop')
        if action == 'recover':
            return await self._recover(args)
        if self.closed or self.blocked:
            return dict(reject('MOTION_BLOCKED', 'Closed or requires operator inspection'),
                        motion_blocked=True, recovery_required=self.blocked)
        if self.active is not None:
            return reject('ACTION_IN_PROGRESS', 'Wait for ACP completion')
        if action == 'config':
            try:
                candidate = validate_config_overrides(self.config_fields, self.overrides, {k: args[k] for k in keys})
            except ValueError as exc:
                return reject('INVALID_CONFIG', str(exc))
            if candidate != self.overrides:
                self.overrides = candidate
                self.invalidate_observation()
            return dict(ok=True, state='ready' if self.inputs else 'idle', motion_sent=False,
                        config=dict(self.overrides))
        if action == 'start':
            self._cancel(stop=True)
            try:
                self.inputs = ObservationInputs(self.adapter.publisher, require_objects=self.require_objects)
                self.inputs.start({k: v for k, v in args.items() if k != 'camera_info'})
            except Exception:
                self._cancel(stop=True)
                return reject('INPUTS_REQUIRED', self.input_error)
            return self._info()
        if args.get('confirm_motion') is not True:
            return reject('CONFIRMATION_REQUIRED', 'confirm_motion must be true for every motion')
        if not self.inputs:
            count = 'three' if self.require_objects else 'two'
            return reject('INPUTS_REQUIRED', f'Start the {count} inputs before motion')
        if action != 'observe':
            oid = args.get('observation_id', '')
            if not isinstance(oid, str) or len(oid) > 128:
                return reject('INVALID_ARGUMENTS', 'Invalid observation_id')
            try:
                self._validate(action, args)
            except (TypeError, ValueError, OverflowError):
                return reject('INVALID_ARGUMENTS', self.argument_error)
        try:
            cfg = self._config()
            binding = self._binding(cfg)
            cancel = asyncio.Event()
            motion = Motion(self.adapter.reader, cfg, cancel)
        except Exception:
            self.observation = None
            return reject('NOT_READY', 'Check calibration, robot readiness and fresh matching wrist inputs via info')
        obs = self.observation
        if action != 'observe':
            if not obs or not self._valid(obs, binding):
                self.observation = None
                return dict(reject('OBSERVATION_REQUIRED', 'Run observe again'), observation_required=True)
            if args.get('observation_id', obs['id']) != obs['id']:
                return reject('OBSERVATION_MISMATCH', 'Not the current observation')
        reason = self._busy_reason()
        if reason:
            return reject('NOT_READY', reason)
        # No await between checking peers, consuming the observation and acquiring ownership.
        self.observation = None
        # Another card may change the scene and return to the same pose.
        for peer in getattr(self.adapter, 'vision_motions', {}).values():
            if peer is not self:
                peer.invalidate_observation()
        action_id = f'tron2_{action}_{uuid4().hex}'
        job = dict(action_id=action_id, action=action, state='admitted', cancel=cancel,
                   binding=binding, ws=self.adapter.reader.ws, motion=motion,
                   inputs=self.inputs, input_epoch=self.inputs.epoch)
        self.active = job
        self.task = asyncio.create_task(self._run(job, motion, dict(args), obs if action != 'observe' else None))
        return dict(state='running', action_id=action_id, completion_protocol='acp', motion_sent=False)

    def _check(self, job, obs=None):
        if job['cancel'].is_set():
            raise asyncio.CancelledError
        reader = self.adapter.reader
        binding = job['binding']
        if obs is None or job['action'] == 'observe':
            valid = self._binding(self._config()) == binding
        else:
            # Revalidate the robot and profile against the admitted calibration, not a new frame.
            cfg, meta = binding[:2]
            inputs = self.inputs
            valid = (inputs is job['inputs'] and inputs.handles and inputs.epoch == job['input_epoch']
                     and inputs.side == cfg['arm'] and self._config(meta) == cfg)
        if (not valid or not reader.connected or job['ws'] is not reader.ws or reader.ws.closed
                or self._busy_reason() or (obs is not None and not self._valid(obs, binding))):
            raise ValueError('Admission or observation changed')

    async def _observe(self, job, motion):
        job['state'] = 'observing'
        move, verify = self._observation_moves(motion)
        pose = await move()
        self._check(job)
        job['state'] = 'capturing'
        expires = time.monotonic() + TTL
        after = time.time()
        frame = await self.inputs.snapshot(after, job['cancel'])
        self._check(job)
        cfg = job['binding'][0]
        size = frame['rgb_size']
        aligned = await asyncio.to_thread(align_depth, frame['depth'], size, cfg)
        self._check(job)
        await verify(pose)
        sync = frame['synchronization']
        oid = uuid4().hex
        public = dict(observation_id=oid, captured_at=sync['rgb_timestamp'], width=size[0], height=size[1],
                      synchronization=sync)
        if self.require_objects:
            public.update(objects=frame['objects'], count=len(frame['objects']))
        obs = dict(**pose, id=oid, ws=job['ws'], binding=job['binding'], expires=expires,
                   rgb_size=size, aligned_depth=aligned, result=public)
        self._check(job, obs)
        return obs

    async def _run(self, job, motion, args, obs):
        cancel = job['cancel']
        # Cooperative deadline only: never abandon an in-flight physical command.
        def expire():
            job['timed_out'] = True
            cancel.set()

        deadline = asyncio.get_running_loop().call_later(ACP_TIMEOUT - 60, expire)
        result = dict(action=job['action'], completion_protocol='acp', **self.verification)
        if obs:
            result['observation_id'] = obs['id']
        try:
            self._check(job, obs)
            # Motion can await fresh feedback before its first actual command.
            def before_send():
                if self.closed or cancel.is_set():
                    raise asyncio.CancelledError
                if self.active is not job:
                    raise ValueError('Pick owner changed')
                if not motion.motion_sent:
                    self._check(job, obs)
                elif self._busy_reason():
                    raise ValueError('Motion resource unavailable')

            motion.before_send = before_send
            if obs:
                job['state'] = 'planning'
                result.update(await self._execute(job, motion, args, obs))
            else:
                self.observation = await self._observe(job, motion)
                result.update(copy.deepcopy(self.observation['result']))
            if cancel.is_set() or motion.motion_blocked or motion.holding_object_possible:
                raise RuntimeError('Recovery required')
            status = 'completed'
        except (Exception, asyncio.CancelledError) as exc:
            status = 'cancelled' if cancel.is_set() and not job.get('timed_out') else 'error'
            reason = re.sub(r'[\x00-\x1f\x7f-\x9f\u2028\u2029]+', ' ', str(exc))[:240]
            logger = logging.getLogger('tron2')
            log = logger.info if status == 'cancelled' else logger.warning
            log('%s action_id=%s stage=%s %s: %s: %s',
                self.name, job['action_id'], job['state'], status, type(exc).__name__, reason)
            self.observation = None
            result.update(message='Action interrupted or checks failed; do not retry automatically')
        finally:
            deadline.cancel()
            motion.before_send = None
        if status == 'cancelled' and motion.motion_blocked:
            try:
                await motion.settle_cancel()
            except (Exception, asyncio.CancelledError):
                motion.motion_blocked = True
        self.blocked = motion.motion_blocked or motion.holding_object_possible
        result.update(ok=status == 'completed', stage=job['state'], motion_sent=motion.motion_sent,
                      observation_required=self.observation is None, holding_object_possible=motion.holding_object_possible,
                      recovery_required=self.blocked, motion_blocked=self.blocked)
        job['state'] = 'reporting'
        try:
            delivered = await self.adapter._report_completion(self.name, job['action_id'], status, result)
        except (Exception, asyncio.CancelledError):
            delivered = False
        if delivered is not True:
            self.blocked = True
            self.observation = None
        self.last = dict(action_id=job['action_id'], status=status, result=result, callback_delivered=delivered is True)
        if self.blocked:
            job['state'] = 'blocked_requires_operator_check'
        else:
            self.active = None
