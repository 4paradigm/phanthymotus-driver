"""FR3 wrist observation and RealMan-compatible pick-and-place actions."""
import copy
import json
import logging
from contextlib import contextmanager
import math
from pathlib import Path
import threading
import time
from itertools import chain, tee
from uuid import uuid4

import numpy as np
from common.vendor_runtime import action_schema, tool
from hardware import JOINT_LOWER, JOINT_UPPER, JOINT_MARGIN, TERMINAL_STATUSES
from .execution import OBSERVATION_TOLERANCE_DEG, SPEED_CONFIG, PickExecution
from .inputs import ObservationInputs, resolve_topics
from franka.fr3.arm_ips import mapping

log = logging.getLogger(__name__)


def joint_target(value):
    if not isinstance(value, str):
        raise ValueError('observation_joints_deg must be seven comma-separated angles')
    values = [float(x.strip()) for x in value.split(',')]
    if len(values) != 7 or any(not math.isfinite(v) or not lo+JOINT_MARGIN <= math.radians(v) <= hi-JOINT_MARGIN
                             for v, lo, hi in zip(values, JOINT_LOWER, JOINT_UPPER)):
        raise ValueError('Observation angles exceed FR3 joint limits')
    return values


def pose_vector(matrix):
    t = np.asarray(matrix, dtype=float).reshape(4, 4, order='F')
    if not np.isfinite(t).all() or not np.allclose(t[3], [0, 0, 0, 1], atol=1e-6):
        raise RuntimeError('Invalid SDK end-effector transform')
    r = t[:3, :3]
    if not np.allclose(r.T @ r, np.eye(3), atol=1e-4) or np.linalg.det(r) < .999:
        raise RuntimeError('Invalid SDK end-effector rotation')
    cy = math.hypot(r[0, 0], r[1, 0])
    ry = math.atan2(-r[2, 0], cy)
    rx, rz = ((math.atan2(r[2, 1], r[2, 2]), math.atan2(r[1, 0], r[0, 0]))
              if cy > 1e-9 else (0., math.atan2(-r[0, 1], r[1, 1])))
    return [*t[:3, 3].tolist(), rx, ry, rz]


def depth_supported_objects(objects, depth):
    """Require sparse local RGB-aligned depth support, even for open containers."""
    height, width = depth.shape
    supported = []
    for obj in objects:
        x, y = [min(round((v + 1) * size / 2), size - 1)
                for v, size in zip(obj['position'], (width, height))]
        patch = depth[max(0, y - 10):y + 11, max(0, x - 10):x + 11]
        # Match the obstacle map range. A few returns suffice, and may
        # come from a container bottom instead of its incomplete rim.
        if np.count_nonzero((patch > 100) & (patch < 2000)) >= 5:
            supported.append(obj)
    return supported


def container_target_observed(observation, position):
    """Allow the normalized coordinates rounded to 3 decimals in observe."""
    return any(
        all(abs(a - b) <= .00051 for a, b in zip(position, obj['position']))
        for obj in (observation or {}).get('result', {}).get('objects', ())
    )


CONTAINER_TARGET_NOT_OBSERVED = (
    'Container target is absent from the latest observation. '
    'Choose a container position returned by observe; do not reuse a removed target.'
)


class PickPlacePlugin:
    PREFIX = 'vision_pick_and_drop'
    RECOVERY_HANDOFF = Path('/run/fr3-pick-recovery-handoff.json')

    def __init__(self, config, manager, camera, ros2, callback=None, inputs=None, gripper_manager=None,
                 controller_configuration=None, acquire_gripper=None):
        profile = config.get('vision_pick_and_drop', {})
        self.addresses = dict(config.get('motion_arm_ips', {}))
        self.arm = profile.get('default_arm', 'right')
        self.profiles = copy.deepcopy({self.arm: profile, **profile.get('arm_profiles', {})})
        self.arm_labels = {arm: arm
                           for arm, name in (('left', '左手'), ('right', '右手'))
                           if arm in self.profiles and self.addresses.get(arm)}
        self.address = self.addresses.get(self.arm)
        self.serial = profile.get('camera_serial', '')
        self.gripper_manager = gripper_manager
        self.acquire_gripper = acquire_gripper
        self.manager = manager
        self.planning_profile = profile.get('planning')
        self.inputs = inputs or ObservationInputs(ros2, camera, self.serial)
        self.config = dict(arm=self.arm_labels.get(self.arm, 'right'),
                           observation_joints_deg=profile.get('observation_joints_deg', ''),
                           x_compensation_mm=0, y_compensation_mm=0, z_compensation_mm=0,
                           observe_after_transfer=profile.get('observe_after_transfer', False),
                           force_n=profile.get('force_n'),
                           **{key: spec[2] for key, spec in SPEED_CONFIG.items()})
        self.arm_configs = {self.arm: dict(self.config)}
        if callback is None:
            from device import JointControlPlugin
            callback = lambda aid, status, result: JointControlPlugin._post_completion(self, aid, status, result)
        self.callback = callback
        self.lock = threading.RLock()
        self.active = self.last_result = self.observation = None
        self.recovery_by_address = {}
        self.container_space = None
        self.container_retry = None
        self.placement_mode = 'table'
        self.enabled = False
        self.hand_initialized = False
        self.controller_configuration = controller_configuration
        self.recovery_handoff_address = None
        self.load_recovery_handoff()
        from .controller_session import PlanningCache
        self.planners = PlanningCache()

    def load_recovery_handoff(self):
        """Carry a previous container's unresolved fault into a replacement."""
        try:
            data = json.loads(self.RECOVERY_HANDOFF.read_text())
        except FileNotFoundError:
            return
        address = data['robot_ip']
        terminal = data['last_result']
        result = terminal['result']
        if (address not in self.addresses.values() or not terminal['action_id']
                or not (result.get('recovery_required') or result.get('holding_object_possible'))):
            raise ValueError('Invalid FR3 recovery handoff')
        self.last_result = terminal
        self.recovery_handoff_address = address
        self.recovery_by_address[address] = dict(action_id=terminal['action_id'],
                                                 holding_object_possible=bool(result.get('holding_object_possible')))

    def apply_arm_mapping(self, addresses):
        addresses = mapping(addresses)
        if addresses == self.addresses:
            return
        if not self.lock.acquire(blocking=False):
            raise RuntimeError('Vision card is busy; retry the arm IP update')
        try:
            if addresses == self.addresses:
                return
            if self.active:
                raise RuntimeError('An observation or transfer is active; arm IP update rejected')
            if self.recovery_by_address:
                raise RuntimeError('Resolve the possibly held object before changing arm IPs')
            manager = self.gripper_manager
            if manager is not None and hasattr(manager, '_sessions'):
                with manager._lock:
                    sessions = [entry[0] for ip, entry in manager._sessions.items() if ip in self.addresses.values()]
                if any(session.snapshot().get('is_grasped') for session in sessions):
                    raise RuntimeError('The gripper is holding an object; arm IP update rejected')
            self.addresses = dict(addresses)
            self.hand_initialized = False
            self.container_space = None
            self.container_retry = None
            self.arm_labels = {side: side
                               for side, name in (('left', '左手'), ('right', '右手')) if side in self.profiles}
            for side, profile in self.profiles.items():
                handeye = (profile.get('planning') or {}).get('handeye')
                if handeye:
                    handeye['robot_ip'] = addresses[side]
                if side in self.arm_configs:
                    self.arm_configs[side]['arm'] = self.arm_labels[side]
            self.address = addresses[self.arm]
            self.config['arm'] = self.arm_labels[self.arm]
            self.planning_profile = copy.deepcopy(self.profiles[self.arm].get('planning'))
            self.observation = None
        finally:
            self.lock.release()

    def get_tools(self):
        schema = action_schema({
            'observe': (['confirm_motion', 'placement_mode'], 'Move to the configured observation pose, settle and synchronously return one RGB-D/VOP observation. Uses the configured arm speed and opens the unloaded hand.'),
            'grab_to': (['start_point_x','start_point_y','target_point_x','target_point_y','rotation_deg','confirm_motion'], 'Pick and place using coordinates from the same image (X right, Y down). Observes automatically if needed, returns an action ID, then releases and returns to the observation pose. Inherits placement_mode from observe; select cabinet there for baskets/boxes. The target point identifies the box; Driver selects an above-rim drop point from fresh RGB-D: the held outline must fit through the opening, but may overlap existing contents in top view. Prefer lower piles near the center; recent releases are soft preferences, never floor reservations. Release above the rim AND observed contents. Wait for each result before the next object. On CONTAINER_NO_SPACE, CONTAINER_FULL or insufficient geometry/depth, report the error and stop; CONTAINER_NO_SPACE means no opening-fit drop point, not that the floor is full; NEVER retry a box task with table mode or stale coordinates.'),
            'grab_by': (['start_point_x','start_point_y','delta_x','delta_y','rotation_deg','confirm_motion'], 'Pick and translate in millimetres along the image axes (X right, Y down). Inherits placement_mode from observe. In cabinet mode the offset must point inside one observed opening. The driver chooses a checked drop point above the rim and contents. Do not retry a failed container transfer in table mode.'),
            'cancel': ([], 'Cancel observation and stop only this card\'s active motion. Never opens the gripper.'),
        }, {'placement_mode': {'type': 'string', 'enum': ['table', 'cabinet'], 'default': 'table',
                'description': 'Selected only by observe and inherited by subsequent transfers. table: tabletop placement (default). cabinet: find an open container and release above its opening.'},
            'confirm_motion': {'type': 'boolean', 'const': True},
            'start_point_x': {'type': 'number', 'minimum': -1, 'maximum': 1},
            'start_point_y': {'type': 'number', 'minimum': -1, 'maximum': 1},
            'target_point_x': {'type':'number','minimum':-1,'maximum':1},
            'target_point_y': {'type':'number','minimum':-1,'maximum':1},
            'delta_x': {'type':'number','description':'Actual table displacement in mm; positive toward observation image right.'},
            'delta_y': {'type':'number','description':'Actual table displacement in mm; positive toward observation image down.'},
            'rotation_deg': {'type':'number','minimum':-180,'maximum':180,'default':0,
                'description':'Extra rotation after lifting, about the gripper downward axis; positive clockwise viewed from above. Default 0.'},
        })
        schema['allOf'] = [{'if': {'properties': {'action': {'enum': ['observe', 'grab_to', 'grab_by']}}},
                            'then': {'required': ['confirm_motion']}}]
        schema.update({'x-completion': {'actions': ['grab_to', 'grab_by'], 'timeout': 1200}, 'x-resource': 'arm',
                       'x-is-dangerous': True,
                       'x-hooks': {'on_interrupt_motion': {'action': 'cancel'},
                                   'on_interrupt_all': {'action': 'cancel'}}})
        definition = tool(self.PREFIX, 'actuator',
            'Pick and place with the FR3 wrist camera. Connect RGB, depth and object detections. '
            'The hand homes before each requested or automatic pre-grasp observation. Remove any held object before starting.',
            schema, topic_in=[dict(format=fmt, desc=desc, **({'topic': self.inputs.topics[i]} if self.inputs.topics else {}))
                              for i, fmt, desc in ((1, 'image/depth-zlib', 'Depth image'),
                                  (0, 'image/jpeg', 'RGB image'), (2, 'data/json', 'VOP objects'))])
        definition['configSchema'] = {'type': 'object', 'additionalProperties': False, 'required': ['force_n'], 'properties': {
            'arm': {'type': 'string', 'title': 'Arm', 'scope': 'instance', 'enum': list(self.arm_labels.values()),
                'enumNames': ['Left hand' if side == 'left' else 'Right hand' for side in self.arm_labels],
                'default': self.config['arm'],
                'description': 'Select the left or right arm.'},
            **{name: {'type': 'number', 'minimum': low,
                      **({'maximum': high} if math.isfinite(high) else {}),
                      'default': default, 'title': title, 'scope': 'instance'}
               for name, (low, high, default, title) in SPEED_CONFIG.items()},
            'force_n': {'type': 'number', 'minimum': 10, 'maximum': 70, 'scope': 'instance',
                'description': 'Set the grasp force in newtons before running a transfer.'},
            'observe_after_transfer': {'type': 'boolean', 'default': False, 'scope': 'instance',
                'description': 'Capture a fresh observation after returning to the observation pose.'}}}
        return [definition]

    def start(self):
        pass  # Inputs start only after the canvas supplies the three topics.

    def info(self):
        with self.lock:
            return dict(state='running' if self.active else 'ready' if self.enabled else 'idle',
                        arm=self.arm, camera_serial=self.serial, config=dict(self.config),
                        topic_in=self.get_tools()[0]['topic_in'],
                        stage=self.active.get('stage') if self.active else None,
                        action_id=self.active.get('action_id') if self.active else None,
                        observation_id=(self.observation or {}).get('result', {}).get('observation_id'),
                        observation_required=self.observation is None,
                        observation=copy.deepcopy((self.observation or {}).get('result')),
                        topic_out=[], inputs=self.inputs.info(),
                        last_result=copy.deepcopy(self.last_result))

    def stop(self):
        self.cancel()
        with self.lock:
            self.enabled = False
            self.observation = None
            self.hand_initialized = False
            self.container_space = None
            self.container_retry = None
        self.planners.close()
        self.inputs.stop()

    def cancel(self):
        with self.lock:
            active = self.active
            if not active: return dict(state='idle', observation_required=self.observation is None)
            active['cancel'].set()
            if active.get('session') and active.get('command_id'):
                active['session'].stop_motion(owner=active['owner'], command_id=active['command_id'])
            return dict(state='stopping', action_id=active['action_id'])

    def dispatch(self, action, args):
        if action == 'info': return self.info()
        if action == 'cancel': return self.cancel()
        if action == 'stop': self.stop(); return self.info()
        with self.lock:
            if self.active: return dict(state='error', code='ACTION_IN_PROGRESS', message='Wait for the current action')
            if action == 'config':
                updates = {k: v for k, v in args.items()
                           if k not in ('_tool_name', 'instance_id', 'username', 'password')}
                # Ignore the removed persistent hand-speed field from older saved canvases.
                updates.pop('speed_percent', None)
                for key in ('depth_compensation_mm', 'observation_joints_deg',
                            'left_observation_joints_deg', 'right_observation_joints_deg',
                            *(f'{axis}_compensation_mm' for axis in 'xyz')):
                    updates.pop(key, None)
                if updates.keys()-self.config.keys():
                    return dict(ok=False,code='INVALID_CONFIG',message='Unknown vision_pick_and_drop configuration field')
                try:
                    label = updates.get('arm', self.config['arm'])
                    arm = next((a for a, value in self.arm_labels.items() if value == label), None)
                    # Migrate old saved labels by physical side, never by their stale IP.
                    if arm is None and isinstance(label, str):
                        arm = next((side for side, suffix in (('left', '（左手）'), ('right', '（右手）'))
                                    if label.endswith(suffix) and side in self.arm_labels), None)
                    if arm is None:
                        raise ValueError('Select left or right arm')
                    updates['arm'] = label = self.arm_labels[arm]
                    profile = self.profiles[arm]
                    defaults = dict(arm=label, observation_joints_deg=profile.get('observation_joints_deg', ''),
                                    x_compensation_mm=0, y_compensation_mm=0, z_compensation_mm=0,
                                    observe_after_transfer=profile.get('observe_after_transfer', False),
                                    force_n=profile.get('force_n', self.config['force_n']),
                                    **{key: self.config[key] for key in SPEED_CONFIG})
                    saved = self.arm_configs.get(arm, defaults)
                    cfg = {**saved, **updates}
                    joint_target(cfg['observation_joints_deg'])
                    handeye = (profile.get('planning') or {}).get('handeye')
                    if handeye and (handeye.get('robot_ip') != self.addresses[arm] or
                                    handeye.get('camera_serial') != profile.get('camera_serial')):
                        raise ValueError('Selected arm hand-eye identity does not match its robot and camera')
                    if type(cfg['observe_after_transfer']) is not bool:
                        raise ValueError('observe_after_transfer must be a boolean')
                    for name, low, high in (('force_n', 10, 70), *((name, spec[0], spec[1]) for name, spec in SPEED_CONFIG.items()), *((f'{axis}_compensation_mm', -50, 50) for axis in 'xyz')):
                        value = cfg[name]
                        if name == 'force_n' and value is None: continue
                        if type(value) not in (int, float) or not math.isfinite(value) or not low <= value <= high:
                            raise ValueError(f'{name} must be configured in [{low}, {high}]')
                except (ValueError, OverflowError) as exc:
                    return dict(ok=False,code='INVALID_CONFIG',message=str(exc))
                if cfg != self.config:
                    arm_changed = arm != self.arm
                    self.arm_configs[self.arm] = dict(self.config)
                    if arm_changed:
                        self.inputs.select_serial(profile.get('camera_serial', ''))
                        self.hand_initialized = False
                        self.container_space = None
                        self.container_retry = None
                    self.arm, self.address = arm, self.addresses[arm]
                    self.serial = profile.get('camera_serial', '')
                    self.planning_profile = copy.deepcopy(profile.get('planning'))
                    self.config = cfg
                    self.arm_configs[arm] = dict(cfg)
                    self.observation = None
                    if arm_changed:
                        self.warm_planner()
                return dict(ok=True, **cfg)
            if action == 'start':
                previous_topics=tuple(self.inputs.topics)
                was_enabled=self.enabled
                # Old canvases may still send the retired IP topic with camera inputs.
                topics = args.get('input_topics') or []
                if isinstance(topics, list):
                    topics = [topic for topic in topics if not (
                        isinstance(topic, str) and topic.endswith('/arm_ip_sync'))]
                camera_topics = resolve_topics(dict(input_topics=topics))
                config_fields = ('arm', *SPEED_CONFIG, 'force_n', 'observe_after_transfer')
                updates = {key: args[key] for key in config_fields if key in args}
                if updates:
                    configured = self.dispatch('config', updates)
                    if not configured['ok']:
                        return dict(configured, state='error')
                try:
                    self.inputs.start(dict(args, input_topics=camera_topics))
                except Exception:
                    self.enabled = False
                    self.observation = None
                    raise
                if not was_enabled or previous_topics != tuple(self.inputs.topics):
                    self.observation = None
                    self.hand_initialized = False
                if self.observation:
                    try:
                        same_source=self.inputs.binding()==self.observation['metadata']['calibration']
                    except (RuntimeError,KeyError):
                        same_source=False
                    if not same_source:self.observation=None
                self.enabled = bool(camera_topics)
                self.warm_planner()
                return self.info()
            if action in ('observe', 'grab_to', 'grab_by'):
                if args.get('confirm_motion') is not True:
                    return dict(state='error', code='CONFIRMATION_REQUIRED', message='confirm_motion=true is required')
                connection = None
                if self.controller_configuration is not None:
                    try:
                        host, addresses, username, password = self.controller_configuration.snapshot()
                        self.apply_arm_mapping(addresses)
                        connection = host, username, password
                    except RuntimeError as error:
                        return dict(state='error', code='CONTROLLER_CONFIGURATION_NOT_READY', message=str(error))
            if action in ('grab_to','grab_by'):
                from .execution import parameters
                from .transfer import parameters as transfer_parameters
                try:
                    options = parameters(self.config)
                    # Ignore retired per-transfer mode arguments from saved callers.
                    transfer = transfer_parameters(action, dict(args, placement_mode=self.placement_mode))
                except (ValueError, OverflowError) as exc:
                    return dict(state='error',message=str(exc))
                relative = action == 'grab_by'
                target = transfer['displacement_mm' if relative else 'target_position']
                pending = self.container_retry
                if (transfer['placement_mode'] == 'table' and pending and pending['arm'] == self.arm
                        and pending['action'] == action
                        and np.linalg.norm(np.subtract(transfer['position'], pending['source'])) < .05
                        and np.linalg.norm(np.subtract(target, pending['target'])) < (5 if relative else .05)):
                    return dict(state='error', code='CONTAINER_MODE_REQUIRED', message=
                        'This request was a container transfer. Use cabinet and resolve the reported error.')
                if transfer['placement_mode'] == 'container':
                    if not relative and not container_target_observed(self.observation, target):
                        return dict(state='error', code='CONTAINER_TARGET_NOT_OBSERVED',
                                    message=CONTAINER_TARGET_NOT_OBSERVED,
                                    observation_required=self.observation is None)
                    self.container_retry = dict(arm=self.arm, action=action, source=transfer['position'], target=target)
                if not self.planning_profile:
                    return dict(state='error',code='PLANNING_NOT_CONFIGURED',message='Driver hand-eye planning profile is missing')
                if self.planning_profile.get('handeye', {}).get('accepted') is not True:
                    return dict(state='error', code='CALIBRATION_NOT_ACCEPTED',
                                message='The selected arm calibration must be accepted before grasping')
                if not self.observation and not self.enabled:
                    return dict(state='error', message='Start the three observation inputs first')
                if self.gripper_manager is None:
                    return dict(state='error',code='GRIPPER_NOT_CONFIGURED',message='Driver gripper manager is missing')
                active = dict(action_id='vision_pick_and_drop_'+action+'_'+uuid4().hex,
                    action=action,transfer=transfer,config=dict(self.config), controller_connection=connection,
                    owner='vision_pick_and_drop_'+uuid4().hex, cancel=threading.Event(),
                    stage='planning', target=joint_target(self.config['observation_joints_deg']),
                    session=None, command_id=None, hand_command_id=None,
                    observation=None if self.address in self.recovery_by_address else self.observation,
                    position=[args.get('start_point_x'),args.get('start_point_y')],
                    profile={**copy.deepcopy(self.planning_profile),
                             **{f'{axis}_compensation_mm': self.config[f'{axis}_compensation_mm'] for axis in 'xyz'}}, options=options)
                self.active = active
                self.observation = None
                threading.Thread(target=self.run_transfer, args=(active,), daemon=True, name='fr3-transfer').start()
                return dict(state='running', action_id=active['action_id'])
            if action != 'observe': return None
            if not self.enabled: return dict(state='error', message='Start the three observation inputs first')
            if not self.address or not self.serial: raise ValueError('Configure the selected arm and wrist camera before observation')
            from .transfer import normalized_placement_mode
            try:
                mode = normalized_placement_mode(args)
            except ValueError as exc:
                return dict(state='error', message=str(exc))
            target = joint_target(self.config['observation_joints_deg'])
            try:
                self.inputs.prepare()
                self.inputs.binding()
            except (RuntimeError, ValueError, TimeoutError) as exc:
                return dict(state='error', code='CAMERA_NOT_READY', message=str(exc))
            active = dict(action_id='vision_pick_and_drop_observe_'+uuid4().hex, cancel=threading.Event(),
                          owner='vision_pick_and_drop_'+uuid4().hex, target=target, config=dict(self.config),
                          stage='checking', session=None, command_id=None, controller_connection=connection)
            self.placement_mode = mode
            self.observation = None; self.active = active
        status, result = self.run_observation(active)
        if status == 'completed':
            result = {'objects': [
                {'name': obj['name'], 'position': [round(value, 3) for value in obj['position']],
                 'confidence': obj['confidence'],
                 **({'bbox_area_px2': obj['bbox_area_px2']} if 'bbox_area_px2' in obj else {})}
                for obj in result['objects']
            ]}
        if status == 'completed' and mode == 'container':
            from .container_observation import summarize
            profile = self.planning_profile or {}
            try:
                summary = summarize(self.observation, result['objects'], profile['handeye'])
            except (KeyError, ValueError, RuntimeError) as exc:
                summary = dict(container_status='geometry_unavailable', container=None, pick_candidates=[])
                print(f'[fr3 observe] container summary unavailable: {exc}', flush=True)
            result.update(summary)
        with self.lock:
            self.remember_recovery(active, result)
            terminal = dict(state=status, action_id=active['action_id'], result=result,
                            observation_required=self.observation is None, action='observe')
            self.last_result = terminal
            self.active = None
        return terminal

    def state(self, active, *, settling=False, sample=None):
        if active['cancel'].is_set(): raise RuntimeError('Observation cancelled')
        s = active['session'].snapshot() if sample is None else sample
        if s.get('has_current_errors') is True:
            raise RuntimeError('Arm controller reports a fault; complete recovery on the robot controller')
        if (not s.get('connected') or (s.get('data_age_ms') or 0) > 200 or
                s.get('robot_mode') not in (1, 2) or not s.get('control_ready') or not s.get('O_T_EE')):
            if settling and not s.get('error') and s.get('robot_mode') in (1, 2):
                return None
            raise RuntimeError(s.get('error') or f"Fresh control-ready robot state required (mode={s.get('robot_mode')}, age_ms={s.get('data_age_ms')})")
        if max(map(abs, s['dq'])) > .01:
            if settling:
                return None
            raise RuntimeError('Arm is not stationary')
        pose_vector(s['O_T_EE'])
        from .hand_collision import frame
        frame(self.planning_profile or {}, s.get('F_T_EE'))
        return s

    def warm_planner(self):
        if not self.enabled or self.controller_configuration is None:
            return
        try:
            host, addresses, username, password = self.controller_configuration.snapshot()
        except RuntimeError:
            return
        if self.arm in addresses:
            self.planners.warm((host, username, password), addresses[self.arm])

    @contextmanager
    def controller(self, active):
        if active.get('controller_connection') is None:
            raise RuntimeError('PNP controller configuration is not ready')
        ready = self.planners.warm(active['controller_connection'], self.address)
        warm = ready.done()
        started = time.monotonic()
        owner = active['owner']
        local = self.manager.acquire(self.address, owner, exclusive=True)
        try:
            deadline = time.monotonic() + 8
            while True:
                sample = local.snapshot()
                if sample.get('has_current_errors') is True:
                    raise RuntimeError('Arm controller reports a fault; complete recovery on the robot controller')
                if sample.get('control_ready'):
                    break
                if active['cancel'].wait(.025):
                    raise RuntimeError('Pick cancelled')
                if time.monotonic() >= deadline:
                    raise RuntimeError('Orin native Franka control connection is not ready')
            local_ready = time.monotonic()
            with self.planners.use(ready, active['cancel'], local) as controller:
                print(f'[fr3 planner session] action={active["action_id"]} warm={warm} '
                      f'native_s={local_ready-started:.3f} planner_wait_s={time.monotonic()-local_ready:.3f}',
                      flush=True)
                yield controller
        finally:
            self.manager.release(self.address, owner)

    def observe_on_controller(self, active, arm, hand):
        from .remote_execution import RemoteExecution
        active['session'] = arm
        before = self.state(active)
        target = [math.radians(v) for v in active['target']]
        if max(abs(a-b) for a,b in zip(before['q'], target)) > math.radians(OBSERVATION_TOLERANCE_DEG):
            options = dict(active['config'])
            executor = RemoteExecution(active, arm, hand, options, before, self.planning_profile or {})
            if executor.fresh(hand)['is_grasped']:
                raise RuntimeError('Hand reports a held object; release it before moving to the observation pose')
            step = executor.prepare('move_to_observation', target, joint=True)
            try:
                executor.open_hand('observe_open')
                executor.move_remote(step)
            except Exception:
                try:
                    executor.stop_pending()
                except Exception:
                    active['recovery_required'] = True
                    raise
                raise
        return self.capture(active)

    def remember_recovery(self, active, result):
        if result.get('holding_object_possible') or result.get('recovery_required'):
            pending = self.recovery_by_address.setdefault(self.address, dict(action_id=active['action_id']))
            pending['holding_object_possible'] = (pending.get('holding_object_possible', False)
                                                  or bool(result.get('holding_object_possible')))
            self.observation = None
            self.hand_initialized = False

    def mark_pending_recovery(self, active):
        pending = self.recovery_by_address.get(self.address)
        if pending is not None:
            active.update(stage_before_recovery=active['stage'], stage='recovery_check', recovery_required=True,
                          holding_object_possible=pending['holding_object_possible'])
        return pending

    def verify_recovery(self, active, arm, hand):
        executor = PickExecution(active, arm, hand, active['config'])
        requested_at = time.monotonic_ns()
        deadline = time.monotonic() + .7
        while True:
            state = executor.fresh(arm)
            gripper = executor.fresh(hand)
            captured = state.get('captured_ns', 0)
            sampled = gripper.get('sdk_received_ns', 0)
            if captured > requested_at and sampled > requested_at:
                break
            if time.monotonic() >= deadline:
                raise RuntimeError('Arm and gripper must provide fresh SDK samples before recovery')
            active['cancel'].wait(.025)
        if state.get('has_current_errors') is not False:
            raise RuntimeError('Arm fault still active or unavailable; complete recovery on the robot controller')
        velocities = state.get('dq', ())
        if (state.get('robot_mode') != 1 or len(velocities) != 7
                or not all(math.isfinite(v) and abs(v) <= .01 for v in velocities)):
            raise RuntimeError('Arm must report idle and stationary before recovery')
        for sample in (state, gripper):
            status = (sample.get('motion') or {}).get('status')
            if status != 'idle' and status not in TERMINAL_STATUSES:
                raise RuntimeError('Previous arm or gripper command has not ended')
        if gripper.get('is_grasped') is not False:
            raise RuntimeError('Empty gripper required before recovery')
        if active.get('holding_object_possible'):
            width, maximum = gripper.get('width'), gripper.get('max_width')
            if (not all(type(v) in (int, float) and math.isfinite(v) for v in (width, maximum))
                    or not 0 < maximum or not max(.005, maximum-.003) <= width <= maximum+.003):
                raise RuntimeError('Previous action may have held an object; confirm an empty, open hand at the device')
        executor.check()

    def acquire_hand(self, active, arm):
        if self.gripper_manager is None:
            raise RuntimeError('Driver gripper manager is missing')
        owner = active['owner']
        hand = (self.acquire_gripper(self.address, owner) if self.acquire_gripper is not None
                else self.gripper_manager.acquire(self.address, owner, exclusive=True))
        try:
            deadline = time.monotonic() + 5
            while not hand.snapshot().get('connected'):
                if active['cancel'].wait(.025):
                    raise RuntimeError('Visual action cancelled')
                if time.monotonic() >= deadline:
                    raise TimeoutError('Hand connection timed out')
            before_observation = active.get('observation') is None
            pending = self.recovery_by_address.get(self.address)
            if pending:
                self.verify_recovery(active, arm, hand)
            if before_observation or not self.hand_initialized or pending:
                self.initialize_hand(active, hand, force=before_observation or bool(pending))
                if pending:
                    self.verify_recovery(active, arm, hand)
                with self.lock:
                    if active['cancel'].is_set():
                        raise RuntimeError('Visual action cancelled')
                    if pending:
                        if self.recovery_handoff_address == self.address:
                            self.RECOVERY_HANDOFF.unlink()
                            self.recovery_handoff_address = None
                        del self.recovery_by_address[self.address]
                        active.update(stage=active.pop('stage_before_recovery'),
                                      recovery_required=False, holding_object_possible=False)
                        print(f'[fr3 recovery verified] previous_action={pending["action_id"]} '
                              f'current_action={active["action_id"]}', flush=True)
                    self.hand_initialized = True
            return hand
        except Exception:
            self.gripper_manager.release(self.address, active['owner'])
            raise

    def initialize_hand(self, active, hand, *, force=False):
        executor = PickExecution(active, None, hand, active['config'])
        sample = executor.fresh(hand)
        if not force and not sample['is_grasped'] and sample['max_width'] > 0:
            return
        stage = active['stage']
        active['stage'] = 'hand_homing'
        if sample['is_grasped']:
            raise RuntimeError('Empty gripper required before homing')
        requested_at = time.monotonic_ns()
        command = hand.command(active['owner'], 'homing', timeout_s=30)
        try:
            executor.wait(hand, command, 32, 'hand_command_id')
        except Exception:
            if active.get('hand_command_id'):
                try:
                    executor.stop_pending()
                except Exception:
                    active['recovery_required'] = True
                    raise
            raise

        deadline = time.monotonic() + 1
        while True:
            executor.check()
            sample = hand.snapshot()
            if (sample.get('connected') and sample.get('control_ready')
                    and sample.get('sdk_received_ns', 0) > requested_at
                    and 0 <= sample['data_age_ms'] <= 220
                    and not sample['is_grasped'] and sample['max_width'] > 0):
                active['stage'] = stage
                return
            if time.monotonic() >= deadline:
                raise RuntimeError('Hand homing did not confirm a calibrated, released hand')
            active['cancel'].wait(.02)

    def run_observation(self, active):
        hand = None
        try:
            try:
                self.mark_pending_recovery(active)
                with self.controller(active) as arm:
                    hand = self.acquire_hand(active, arm)
                    return 'completed', self.observe_on_controller(active, arm, hand)
            finally:
                active.update(session=None, command_id=None)
                if hand is not None:
                    try:
                        self.gripper_manager.release(self.address, active['owner'])
                    except Exception:
                        active['recovery_required'] = True
                        raise
        except Exception as exc:
            result = dict(ok=False, message=str(exc), stage=active['stage'])
            for key in ('holding_object_possible', 'recovery_required'):
                if active.get(key):
                    result[key] = True
            return 'cancelled' if active['cancel'].is_set() else 'error', result

    def capture(self, active):
        target = [math.radians(v) for v in active['target']]
        active['stage'] = 'settling'
        deadline = time.monotonic() + 5
        while True:
            sample = active['session'].snapshot()
            anchor = self.state(active, settling=True, sample=sample)
            errors = [abs(math.degrees(a - b)) for a, b in zip(sample['q'], target)]
            worst = max(range(len(errors)), key=errors.__getitem__)
            if anchor is not None and errors[worst] <= OBSERVATION_TOLERANCE_DEG:
                break
            if time.monotonic() >= deadline:
                velocity = math.degrees(max(map(abs, sample['dq'])))
                raise RuntimeError(
                    f'Observation did not settle: joint {worst + 1} error={errors[worst]:.3f} deg '
                    f'(target={math.degrees(target[worst]):.3f}, actual={math.degrees(sample["q"][worst]):.3f}, '
                    f'limit={OBSERVATION_TOLERANCE_DEG:.3f}); max speed={velocity:.3f} deg/s (limit=0.573); '
                    f'mode={sample.get("robot_mode")}, age_ms={sample.get("data_age_ms")}'
                )
            if active['cancel'].wait(.025):
                raise RuntimeError('Observation cancelled')
        after = time.time()
        def check():
            current = self.state(active)
            if max(abs(a-b) for a,b in zip(current['q'], target)) > math.radians(OBSERVATION_TOLERANCE_DEG):
                raise RuntimeError('Arm left the observation joint target')
            if max(abs(a-b) for a,b in zip(current['q'], anchor['q'])) > math.radians(.05):
                raise RuntimeError('Arm moved during observation')
            if np.linalg.norm(np.array(current['O_T_EE'])[12:15]-np.array(anchor['O_T_EE'])[12:15]) > .0003:
                raise RuntimeError('End effector moved during observation')
        check(); active['stage'] = 'observing'
        photo = self.inputs.snapshot(after, active['cancel'], check); check()
        from .alignment import decode_depth
        depth = decode_depth(photo['depth_zlib'], photo['width'], photo['height'])
        objects = depth_supported_objects(photo['objects'], depth)
        if len(objects) != len(photo['objects']):
            print(f'[fr3 observe] depth support retained {len(objects)}/{len(photo["objects"])} detections',
                  flush=True)
        oid = 'vision_pick_and_drop_observe_'+uuid4().hex
        result = dict(ok=True, media_type='photo', observation_id=oid,
            captured_at=photo['captured_at'], width=photo['width'], height=photo['height'],
            pose=pose_vector(anchor['O_T_EE']), objects=objects, count=len(objects),
            objects_timestamp=photo['objects_timestamp'], input_identity=photo['input_identity'],
            synchronization=photo['synchronization'])
        private = ('jpeg', 'depth_zlib', 'comparison_depth_zlib', 'object_boxes')
        metadata = {k:v for k,v in photo.items() if k not in (*private, 'objects')}
        metadata.update(F_T_EE=anchor.get('F_T_EE'), O_T_EE=anchor['O_T_EE'], joint_degree=[math.degrees(v) for v in anchor['q']],
                        arm_endpoint=self.address, config=active['config'], observation_id=oid,
                        depth_encoding='zlib/uint16-le', depth_aligned_to='color',
                        pose_units=dict(position='m', angle='rad'))
        with self.lock:
            check()
            self.observation = dict(result=copy.deepcopy(result), metadata=metadata,
                                    **{key: photo[key] for key in private if key in photo})
        return result

    def complete(self, active, status, result):
        with self.lock:
            self.remember_recovery(active, result)
            terminal = dict(state=status, action_id=active['action_id'], result=result,
                            observation_required=self.observation is None, callback='pending')
            self.last_result = terminal
        for attempt in range(3):
            try:
                self.callback(active['action_id'], status, {**result, 'observation_required':terminal['observation_required']})
                terminal['callback'] = 'accepted'; break
            except Exception as exc:
                terminal.update(callback='failed', callback_error=str(exc))
                if attempt < 2: time.sleep(.5)
        if terminal['callback'] == 'failed':
            log.warning('ACP completion delivery failed action_id=%s: %s',active['action_id'],terminal['callback_error'])
        with self.lock:
            terminal['action']=active.get('action','observe')
            self.active = None

    def run_transfer(self, active):
        from .alignment import decode_depth
        from .remote_execution import GraspMiss, RemoteExecution
        from .hand_collision import TableClearanceError
        from .planning import grasp_targets
        from .scene import estimate
        from .transfer import destination, moveit_targets, basket_mode
        status, result, executor, hand = 'error', {}, None, None
        transfer = active['transfer']
        container = basket_mode(transfer)
        try:
            started = time.monotonic()
            self.mark_pending_recovery(active)
            with self.controller(active) as arm:
                controller_ready = time.monotonic()
                hand = self.acquire_hand(active, arm)
                hand_ready = time.monotonic()
                active['session'] = arm
                if not active['observation']:
                    active['stage'] = 'auto_observe'
                    self.inputs.prepare()
                    self.inputs.binding()
                    self.observe_on_controller(active, arm, hand)
                    with self.lock:
                        active['observation'], self.observation = self.observation, None
                active['stage'] = 'planning'
                photo, profile = active['observation'], active['profile']
                if container and 'target_position' in transfer:
                    if not container_target_observed(photo, transfer['target_position']):
                        raise ValueError('CONTAINER_TARGET_NOT_OBSERVED: ' + CONTAINER_TARGET_NOT_OBSERVED)
                scene_started = time.monotonic()
                metadata = photo['metadata']
                depth = decode_depth(photo['depth_zlib'], metadata['width'], metadata['height'])
                decoded = time.monotonic()
                scene = estimate(photo, active['position'], profile['handeye'], depth=depth)
                scene_ready = time.monotonic()
                if container:
                    if 'displacement_mm' in transfer:
                        from .container_observation import relative_opening
                        measured = relative_opening(photo, scene, profile['handeye'], transfer['displacement_mm'], depth)
                    else:
                        from .container_geometry import measure
                        measured = measure(photo, scene, profile['handeye'], transfer['target_position'], depth=depth)
                    transfer['container_geometry'] = measured
                    print(f'[fr3 container geometry] action={active["action_id"]} {measured}', flush=True)
                targets_ready = time.monotonic()
                live = self.state(active)
                live_pose = np.asarray(live['O_T_EE']).reshape(4,4,order='F')
                saved_pose = np.asarray(photo['metadata']['O_T_EE']).reshape(4,4,order='F')
                relative = live_pose[:3,:3].T @ saved_pose[:3,:3]
                angle = math.acos(np.clip((np.trace(relative)-1)/2,-1,1))
                if np.linalg.norm(live_pose[:3,3]-saved_pose[:3,3]) > .002 or angle > math.radians(1):
                    raise RuntimeError('End-effector pose changed since observation')
                state_ready = time.monotonic()
                from .grasp_obstacles import add_container_walls, build as build_obstacles
                from .hand_collision import frame,solid_boxes
                active['obstacle_field'] = build_obstacles(photo,scene,profile['handeye'],depth,
                    solid_boxes(frame(profile,live['F_T_EE'])))
                if container:
                    add_container_walls(active['obstacle_field'], active['transfer']['container_geometry'])
                active['obstacle_diagnostics'] = active['obstacle_field']['diagnostics']
                print(f'[fr3 grasp obstacles v3.2] action={active["action_id"]} {active["obstacle_diagnostics"]}',flush=True)
                executor = RemoteExecution(active, arm, hand, active['options'], live, profile, scene)
                candidates = grasp_targets(photo, scene, profile, clearance_at=executor.grasp_table_clearance)
                if container:
                    from .container_space import select
                    geometry,state = select(photo,scene,profile['handeye'],active['transfer']['container_geometry'],
                        depth=depth,rotation_deg=active['transfer']['rotation_deg'],previous=self.container_space)
                    active['transfer']['container_geometry']=geometry
                    active['container_space_state']=state
                    print(f'[fr3 container space v3] action={active["action_id"]} {geometry}',flush=True)
                validation_ready = time.monotonic()
                if executor.fresh(hand)['is_grasped']:
                    raise RuntimeError('Hand already reports a held object')
                opening = min(executor.fresh(hand)['max_width'], .08)
                errors = []
                deadline = time.monotonic() + 120
                print(f'[fr3 planning start] action={active["action_id"]} '
                      f'hand_s={hand_ready-controller_ready:.3f} controller_s={controller_ready-started:.3f} '
                      f'observation_and_target_s={time.monotonic()-hand_ready:.3f}', flush=True)
                executor.planning_deadline = deadline
                placement_started = time.monotonic()
                delta = destination(photo, scene, profile['handeye'], active['transfer'], depth=depth)
                print(f'[fr3 observation processing] action={active["action_id"]} '
                      f'auto_observe_s={scene_started-hand_ready:.3f} depth_s={decoded-scene_started:.3f} '
                      f'scene_s={scene_ready-decoded:.3f} targets_s={targets_ready-scene_ready:.3f} '
                      f'state_s={state_ready-targets_ready:.3f} init_s={validation_ready-state_ready:.3f} '
                      f'placement_s={time.monotonic()-placement_started:.3f}', flush=True)
                def descent_options(pick, targets):
                    # Keep the lowest usable grasp, but search past 5 mm if needed.
                    for retreat_mm in range(11):
                        executor.check()
                        try:
                            candidate, goals = pick, targets
                            if retreat_mm:
                                candidate = grasp_targets(photo, scene, profile, extra_retreat_mm=retreat_mm,
                                                          only_yaw=pick['yaw_deg'], clearance_at=executor.grasp_table_clearance)[0]
                                goals = moveit_targets(photo, candidate, scene, profile['handeye'], active['transfer'], delta=delta,
                                                     hand_points=executor.hand_points if container else None)
                            width = candidate['grasp_width_mm'] / 1000
                            if not 0 < width < opening:
                                raise ValueError('Target does not fit the calibrated opening')
                            executor.check_descent_target(goals['descent'], 'descend')
                        except (RuntimeError, ValueError) as exc:
                            errors.append(f'{pick["yaw_deg"]:.1f} deg (+{retreat_mm} mm): {exc}')
                            continue
                        yield retreat_mm, candidate, goals, width

                ranked = []
                for pick in candidates:
                    executor.check()
                    if time.monotonic() >= deadline:
                        break
                    executor.q = list(live['q'])
                    try:
                        entry_mm = pick.get('required_opening_mm', pick['grasp_width_mm'])
                        if entry_mm > opening * 1000 - 1:
                            raise ValueError(f'Entry needs {entry_mm:.1f} mm at this yaw, '
                                             f'calibrated opening {opening * 1000:.1f} mm (1 mm tolerance)')
                        if not 0 < pick['grasp_width_mm'] / 1000 < opening:
                            raise ValueError('Target does not fit the calibrated opening')
                        targets = moveit_targets(photo, pick, scene, profile['handeye'], active['transfer'], delta=delta,
                                                 hand_points=executor.hand_points if container else None)
                        executor.basket_constraint = targets.get('placement')
                        options = descent_options(pick, targets)
                        first = next(options, None)
                        if first is not None:
                            requested = time.monotonic()
                            approaches = executor.approach_candidates(targets['approach'])
                            print(f'[fr3 approach planning] action={active["action_id"]} '
                                  f'yaw_deg={pick["yaw_deg"]:.1f} rpc_s={time.monotonic()-requested:.3f}',
                                  flush=True)
                            # Each trajectory can retry the same verified depth alternatives.
                            # tee retains computed alternatives without evaluating unused ones.
                            choices = tee(chain((first,), options), len(approaches))
                            ranked.extend((travel, pick, targets, plan, depths)
                                          for (travel, plan), depths in zip(approaches, choices))
                    except (RuntimeError, ValueError, TimeoutError) as exc:
                        executor.check()
                        errors.append(f'{pick["yaw_deg"]:.1f} deg approach: {exc}')

                for _, pick, targets, plan, descents in sorted(
                        ranked, key=lambda item: (item[1].get('short_side_rank', 0),
                                                  round(item[1].get('short_side_deviation_deg', 0), 3), item[0])):
                    executor.check()
                    executor.basket_constraint = targets.get('placement')
                    executor.q = list(live['q'])
                    try:
                        approach = executor.prepare_trajectory('approach', targets['approach'], plan,
                                                               False, False)
                    except (RuntimeError, ValueError) as exc:
                        errors.append(f'{pick["yaw_deg"]:.1f} deg approach check: {exc}')
                        continue
                    approach_end = list(executor.q)
                    descent = None
                    for retreat_mm, candidate, goals, width in descents:
                        executor.check()
                        executor.q = list(approach_end)
                        try:
                            descent = executor.prepare('descend', [goals['descent']], cartesian=True)
                        except (RuntimeError, ValueError) as exc:
                            errors.append(f'{pick["yaw_deg"]:.1f} deg (+{retreat_mm} mm): {exc}')
                            if not retreat_mm and not isinstance(exc, TableClearanceError):
                                break
                        else:
                            break
                    if descent is None:
                        continue
                    try:
                        executor.basket_constraint = goals.get('placement')
                        lift = executor.prepare('lift', [goals['lift']], cartesian=True)
                        carry = executor.prepare('move_to_place', goals['carry'][:-1], cartesian=True)
                        land = goals['carry'][-1]
                        normal = np.asarray(scene['table_normal_base'])
                        carry_end = list(executor.q)
                        for place_retreat_mm in range(6):
                            executor.q = list(carry_end)
                            landing = land.copy()
                            landing[:3, 3] += normal * (place_retreat_mm / 1000)
                            try:
                                executor.check_descent_target(landing, 'place_descend')
                                place_descent = executor.prepare('place_descend', [landing], cartesian=True)
                                break
                            except TableClearanceError:
                                if place_retreat_mm == 5:
                                    raise
                        release_lift = goals['place_lift'].copy()
                        release_lift[:3, 3] += normal * (place_retreat_mm / 1000)
                        place_lift = executor.prepare('place_lift', [release_lift], cartesian=True)
                        home = executor.prepare('return_to_observation',
                                                list(map(math.radians, active['target'])), joint=True)
                    except (RuntimeError, ValueError) as exc:
                        errors.append(f'{pick["yaw_deg"]:.1f} deg after descend: {exc}')
                        continue
                    executor.goals['approach'] = (targets['approach'], {'use_ik': True})
                    pick, targets = candidate, goals
                    break
                else:
                    reason = 'MoveIt candidate planning deadline' if time.monotonic() >= deadline else 'No complete MoveIt plan'
                    details = '; '.join(errors)
                    for code in ('GRASP_OBSTACLE','GRASP_SCENE_DEPTH','GRASP_CLEARANCE_UNVERIFIED'):
                        if code+':' in details:
                            raise ValueError(code+': '+reason+': '+details)
                    raise RuntimeError(reason + ': ' + details)
                if time.monotonic() >= deadline:
                    raise RuntimeError('MoveIt candidate planning deadline: ' + '; '.join(errors))
                if retreat_mm:
                    print(f"[fr3 descent retreat] action={active['action_id']} retreat_mm={retreat_mm} "
                          f"minimum_clearance_bound_mm={descent[1]['descent_gap_bound_mm']:.3f}", flush=True)
                executor.planning_deadline = None
                if place_retreat_mm:
                    print(f'[fr3 place retreat] action={active["action_id"]} retreat_mm={place_retreat_mm}',
                          flush=True)
                active['grasp_retreat_mm'] = retreat_mm
                if targets.get('placement'):
                    active['placement'] = copy.deepcopy(targets['placement'])
                    print(f'[fr3 container release v3] action={active["action_id"]} {active["placement"]}', flush=True)
                active['selected_grasp'] = dict(yaw_deg=pick['yaw_deg'],
                    required_opening_mm=pick.get('required_opening_mm', pick['grasp_width_mm']),
                    contact_width_mm=width * 1000, calibrated_opening_mm=opening * 1000)
                print(f'[fr3 planning complete] action={active["action_id"]} '
                      f'geometry_and_path_s={time.monotonic()-scene_started:.3f} '
                      f'selected_yaw_deg={pick["yaw_deg"]:.1f} retreat_mm={retreat_mm}', flush=True)
                executor.open_hand('pick_open')
                executor.move_remote(approach)
                executor.move_remote(descent)
                try:
                    executor.grasp(width)
                except GraspMiss as miss:
                    active['stage'] = 'miss_recovery_planning'
                    executor.q = list(executor.idle()['q'])
                    retreat = executor.prepare('miss_retreat', [targets['approach']], cartesian=True)
                    home = executor.prepare('return_to_observation',
                                            list(map(math.radians, active['target'])), joint=True)
                    if executor.fresh(hand)['is_grasped']:
                        raise RuntimeError('Hand reports a held object; recovery withheld')
                    executor.open_hand('miss_open')
                    active['holding_object_possible'] = False
                    active['recovery_required'] = True
                    executor.move_remote(retreat)
                    executor.move_remote(home)
                    active.update(return_completed=True, recovery_required=False)
                    try:
                        result['observation'] = self.capture(active)
                    except Exception as exc:
                        result['observation'] = dict(ok=False, message=str(exc))
                        raise
                    active['stage'] = 'pick_close'
                    raise RuntimeError('Grasp missed; hand opened and a new observation is available') from miss
                executor.move_remote(lift)
                if not executor.fresh(hand)['is_grasped']:
                    raise RuntimeError('Grasp feedback lost during lift')
                executor.move_remote(carry)
                executor.move_remote(place_descent)
                executor.open_hand('place_open')
                active.update(holding_object_possible=False, release_completed=True, transfer_completed=True)
                if active.get('container_space_state'):
                    from .container_space import reserve
                    with self.lock:
                        self.container_space=reserve(active['container_space_state'],active['transfer']['container_geometry'])
                        self.container_retry=None
                executor.move_remote(place_lift)
                executor.move_remote(home)
                active['return_completed'] = True
                rotation = active['transfer']['rotation_deg']
                result = dict(ok=True, stage='completed', transfer_completed=True, return_completed=True,
                              release_completed=True, holding_object_possible=False, recovery_required=False,
                              grasp_retreat_mm=retreat_mm,
                              observation_id=pick['observation_id'], rotation_deg=rotation,
                              rotation_completed=bool(rotation), grasp_checked=True,
                              last_completed_stage='return_to_observation', arm_path_commands=executor.arm_commands,
                              feedback_recoveries=active.get('feedback_recoveries', 0),
                              observe_after_transfer=active['config']['observe_after_transfer'],
                              observation=dict(skipped=True, reason='disabled'),
                              final_pose=pose_vector(self.state(active)['O_T_EE']))
                if active.get('placement'):
                    result['placement'] = active['placement']
                if active['config']['observe_after_transfer']:
                    result['observation'] = self.capture(active)
                status = 'completed'
        except Exception as exc:
            status = 'cancelled' if active['cancel'].is_set() else 'error'
            # A rejected target before session acquisition has not changed the scene.
            # Keep the photograph so the user can correct coordinates without recapturing.
            if status=='error' and active['session'] is None:
                with self.lock:self.observation=active['observation']
            result = dict(result, ok=False, message=str(exc), stage=active['stage'],
                          transfer_completed=active.get('transfer_completed',False),
                          return_completed=active.get('return_completed',False),
                          observe_after_transfer=active['config']['observe_after_transfer'],
                          observation_id=(active['observation'] or {}).get('result',{}).get('observation_id'),
                          last_completed_stage=active.get('last_completed_stage'),
                          feedback_recoveries=active.get('feedback_recoveries', 0),
                          holding_object_possible=active.get('holding_object_possible',False),
                          recovery_required=(active.get('holding_object_possible', False)
                                             or active.get('recovery_required', False)),
                          release_completed=active.get('release_completed',False),
                          rotation_deg=(active.get('transfer') or {}).get('rotation_deg',0),
                          rotation_completed=active.get('rotation_completed',False))
            if active.get('transfer_completed') and active['config']['observe_after_transfer']:
                result['observation'] = dict(ok=False, message=str(exc))
            else:
                result.setdefault('observation', dict(skipped=True,
                    reason='transfer_incomplete' if active['config']['observe_after_transfer'] else 'disabled'))
            result.pop('final_pose', None)
            if str(exc).startswith('GRASP_'):
                result['code']=str(exc).split(':',1)[0]
                result['obstacle_diagnostics']=active.get('obstacle_diagnostics',{})
                result['retry_policy']='Do not bypass the obstacle/depth guard; separate objects or obtain a new unobstructed observation.'
            if container:
                result['placement_mode']='container'
                result['retry_policy']='Do not switch to table mode. Resolve container depth/space or recovery state first.'
                if hasattr(exc,'diagnostics'):
                    result['space_diagnostics']=copy.deepcopy(exc.diagnostics)
                    print(f'[fr3 container space v3.1 rejected] action={active["action_id"]} {exc.diagnostics}',flush=True)
                if str(exc).startswith('CONTAINER_'):
                    result['code']=str(exc).split(':',1)[0]
            if active.get('placement'):
                result['placement'] = active['placement']
            if executor:
                try:
                    executor.stop_pending()
                except Exception as stop_exc:
                    status = 'error'
                    result.update(stop_error=str(stop_exc), recovery_required=True)
        finally:
            if hand is not None:
                try:
                    self.gripper_manager.release(self.address, active['owner'])
                except Exception as exc:
                    status = 'error'
                    result.update(ok=False, release_error=str(exc), recovery_required=True)
                    with self.lock:
                        self.observation = None
        if 'selected_grasp' in active:
            result['selected_grasp'] = active['selected_grasp']
        self.complete(active, status, result)
