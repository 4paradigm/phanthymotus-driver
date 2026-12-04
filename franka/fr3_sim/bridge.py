"""DDS-facing FR3 simulation only. The engine is reached solely via its Unix socket."""

import argparse
import base64
import json
import logging
import math
import os
import re
import signal
import ssl
import threading
import time
from http.server import ThreadingHTTPServer
from urllib.parse import urlsplit
from urllib.request import HTTPRedirectHandler, HTTPSHandler, ProxyHandler, Request, build_opener
from uuid import uuid4

from common.camera_info import build as camera_info
from common.control import ControlSink, Outcome, Verdict
from common.control.descriptor import SYNC_SCHEMA
from common.control.sync_chunk import identity
from common.vendor_runtime import DriverBundle, action_schema, make_handler, start_registration, tool

from .ipc import CAPACITY, validate_reset


PREFIX = "/fr3_sim"
INPUT = PREFIX + "/control/joint"
STATE = PREFIX + "/servo/state/joint"
READY = PREFIX + "/servo/sync/ready"
RECEIPT = PREFIX + "/servo/sync/receipt"
VPD_ACTION = PREFIX + "/vision_pick_and_drop/control/joint"
CAMERAS = {name: PREFIX + f"/camera/{name}/rgb" for name in ("top", "wrist")}
WRIST_DEPTH = PREFIX + '/camera/wrist/depth'
VPD_INPUTS = (('depth', 'image/depth-zlib', 'Depth image'), ('rgb', 'image/jpeg', 'RGB image'),
              ('objects', 'data/json', 'VOP objects'))
CAMERA_OUTPUTS = (*((topic, 'image/jpeg') for topic in CAMERAS.values()), (WRIST_DEPTH, 'image/depth-zlib'))
DRIVER_ID = "franka-fr3-sim-driver"
TOPIC = re.compile(r"(?:/[A-Za-z_][A-Za-z0-9_]*)+")

# Mirrored from fr3/{servo,device,hardware}.py at 4e869935. Importing those
# modules would pull native/device dependencies into the isolated ROS image.
JOINT_NAMES = [*(f"fr3_joint{i}" for i in range(1, 8)), "fr3_gripper"]
LOWER = tuple(q + .01 for q in (-2.9007, -1.8361, -2.9007, -3.077, -2.8763, .4398, -3.0508))
UPPER = tuple(q - .01 for q in (2.9007, 1.8361, 2.9007, -.1169, 2.8763, 4.6216, 3.0508))
HZ, WATCHDOG_MS, ARM_SPEED = 14., 500, .5
ARM_TOLERANCE, HAND_TOLERANCE = math.radians(.1), .001
GRASP_ON, GRASP_OFF, HAND_OPEN = .35, .15, .08
OBS_Q = (.8335, -.1098, -.6333, -2.6542, -1.8377, 2.2846, .0972)
VPD_MAX_SPEED = .45


def build_descriptor():
    return {
        "control_interface": "motus.control/1", "mode": "joint_position", "dof": 8,
        "joint_names": list(JOINT_NAMES),
        "units": {"angle": "rad", "gripper": "normalized", "time": "s"},
        "groups": [{"name": name, "offset": offset, "count": count,
                    "mode": "joint_position", "resource": name,
                    "unit": "rad" if name == "arm" else "normalized"}
                   for name, offset, count in (("arm", 0, 7), ("gripper", 7, 1))],
        "limits": {"lower": [*LOWER, 0.], "upper": [*UPPER, 1.],
                   "max_velocity": [ARM_SPEED] * 7 + [20.],
                   "max_delta_per_step": [.9 * ARM_SPEED / HZ] * 7 + [1.]},
        "rate": {"max_hz": HZ, "expected_hz": HZ, "watchdog_ms": WATCHDOG_MS, "max_obs_age_ms": 500},
        "force_torque": None, "urdf_ref": "model",
        "sync_chunk": {"schema": SYNC_SCHEMA, "ready_topic": READY, "receipt_topic": RECEIPT,
                       "max_infer_wait_ms": 5000, "max_state_drift": [.03] * 7 + [.05],
                       "max_exec_steps": 20, "chunk_deadline_ms": 15000},
    }


def describe():
    cameras = [camera_info(topic=topic, id=f"fr3_sim/{name}/rgb", format="image/jpeg",
                           pipeline=("franka/fr3_sim/bridge",)) for name, topic in CAMERAS.items()]
    return {
        "simulation_only": True,
        "control_interface": build_descriptor(),
        "topic_in": [{"format": "control/joint", "topic": INPUT}],
        "topic_out": [{"format": fmt, "topic": topic} for fmt, topic in (
            ("state/joint", STATE), ("sync/ready", READY), ("sync/receipt", RECEIPT), ("control/joint", VPD_ACTION),
            *((fmt, topic) for topic, fmt in CAMERA_OUTPUTS))],
        "camera_info": cameras,
        "camera_map": [{"camera_id": entry["id"], "role": role, "cam_key": key}
                       for entry, role, key in zip(cameras, ("top", "wrist"), ("cam0", "cam1"))],
    }


def _numeric(value):
    return type(value) in (int, float) and math.isfinite(value)


class _NoRedirect(HTTPRedirectHandler):
    def redirect_request(self, *args, **kwargs):
        return None  # Do not forward the callback or its TLS exception to another host.


def _post_completion(action_id, status, result):
    url = os.environ.get('AGENT_CORE_URL', '').strip().rstrip('/')
    if not url:
        return
    parsed = urlsplit(url)
    if parsed.scheme not in ('http', 'https') or not parsed.hostname:
        raise ValueError('Invalid Agent Core HTTP(S) URL')
    handlers = [ProxyHandler({}), _NoRedirect()]
    if parsed.scheme == 'https' and parsed.hostname in ('localhost', '127.0.0.1', '::1'):
        context = ssl.create_default_context()
        context.check_hostname = False
        context.verify_mode = ssl.CERT_NONE
        handlers.append(HTTPSHandler(context=context))
    body = dict(action_id=action_id, status='error' if status == 'failed' else status,
                result=result, tool='vision_pick_and_drop', ts=time.time())
    req = Request(url + '/api/acp/complete', data=json.dumps(body, allow_nan=False).encode(),
                  headers={'Content-Type': 'application/json'}, method='POST')
    with build_opener(*handlers).open(req, timeout=3) as response:
        ack = json.load(response)
    if not isinstance(ack, dict) or ack.get('ok') is not True or ack.get('action_id') != action_id:
        raise RuntimeError('Agent Core did not acknowledge this action_id')


class ServoState:
    RESET_WAIT_TIMEOUT_S = 2.0

    def __init__(self):
        self.lock = threading.Lock()
        self._reset_cond = threading.Condition(self.lock)
        self.reset_seq = self.reset_done_seq = 0
        self.loop_active = False
        self.paused = self.stopped = self.pause_pending = self.reset_pending = False
        self.reset_args = {}
        self.input_topic = INPUT
        self.scene_objects = {}
        self.sync_active = False
        self.pick_job = self.pick_result = self.pick_observation = None
        self.pick_enabled = False
        self.vpd_input_topics = {}
        self.vpd_inputs = {}
        self.pick_observation_depth = None
        self.holding_object_possible = False

    def finish_reset(self, seq):
        self.reset_done_seq = max(self.reset_done_seq, seq)
        self._reset_cond.notify_all()

    def get_tools(self):
        schema = action_schema({
            "pause": ([], "Pause FR3 simulation servo and hold position."),
            "resume": ([], "Resume accepting sync_chunk commands."),
            "reset": (["randomize", "seed", "ball_pos"], "Reset home with optional ball placement."),
        }, {"input_topic": {"type": "string"}, "input_topics": {
            "type": "array", "items": {"type": "string"}, "minItems": 1},
            "randomize": {"type": "boolean", "default": False}, "seed": {"type": "integer"},
            "ball_pos": {"type": "array", "items": {"type": "number"}, "minItems": 2, "maxItems": 2}})
        schema.update({"x-resource": ["arm", "gripper"], "x-hooks": {
            hook: {"action": "pause"} for hook in ("on_interrupt_motion", "on_interrupt_all")}})
        return [tool("servo", "actuator", "FR3 simulation joint servo", schema,
                     topic_in=[{"format": "control/joint"}], topic_out=[{"format": "state/joint"}])]

    def dispatch(self, action, args):
        if action not in ("info", "start", "stop", "pause", "resume", "reset", "config"):
            return {"state": "error", "message": "Unsupported servo action"}
        with self.lock:
            if action == "start":
                topic = args.get("input_topic", self.input_topic)
                if "input_topics" in args:
                    topics = args["input_topics"]
                    if not isinstance(topics, list) or not topics or not all(map(_valid_input, topics)):
                        return {"state": "error", "message": "Invalid input_topics"}
                    if "input_topic" in args and topic != topics[0]:
                        return {"state": "error", "message": "input_topic must match input_topics[0]"}
                    topic = topics[0]
                if not _valid_input(topic):
                    return {"state": "error", "message": "Invalid input_topic"}
                if topic != self.input_topic:
                    self.pause_pending = True
                self.input_topic = topic
            if action in ("pause", "stop"):
                self.pause_pending |= not self.paused
                self.paused = True
                self.stopped = action == "stop"
            elif action in ("resume", "start"):
                self.paused = self.stopped = False
            elif action == "reset":
                options = {key: args[key] for key in ("randomize", "seed", "ball_pos") if key in args}
                try:
                    if any(value is None for value in options.values()):
                        raise ValueError('Reset options must not be null')
                    validate_reset(**options)
                except ValueError as exc:
                    return {"state": "error", "message": str(exc)}
                self.reset_args = options
                self.reset_pending = self.pause_pending = True
                self.reset_seq += 1
                target_seq = self.reset_seq
                if self.loop_active:
                    self._reset_cond.wait_for(lambda: self.reset_done_seq >= target_seq or not self.loop_active,
                                               timeout=self.RESET_WAIT_TIMEOUT_S)
                    if self.loop_active and self.reset_done_seq < target_seq:
                        return {"state": "error", "message": "FR3 simulation reset timed out"}
            lifecycle = "idle" if self.stopped else "paused" if self.paused else "ready"
            topic, objects = self.input_topic, self.scene_objects
        descriptor = build_descriptor()
        return {"state": lifecycle, "simulation_only": True, "input": topic,
                "topic_in": [{"topic": topic, "format": "control/joint"}],
                "topic_out": [{"topic": STATE, "format": "state/joint"}],
                "control_interface": descriptor, "control_descriptor": descriptor, "scene_objects": objects}


def _valid_input(topic):
    return (isinstance(topic, str) and TOPIC.fullmatch(topic) is not None
            and topic not in (STATE, READY, RECEIPT, VPD_ACTION, WRIST_DEPTH, *CAMERAS.values()))


class CameraCard:
    def get_tool(self):
        outputs = [{"topic": topic, "format": fmt} for topic, fmt in CAMERA_OUTPUTS]
        return {**tool("cameras", "sensor", "FR3 simulation top and wrist JPEG streams",
                       topic_out=outputs), "topic_in": []}

    def dispatch(self, action, _args):
        if action not in ("info", "start", "stop", "config"):
            return {"state": "error", "message": "Unsupported cameras action"}
        metadata = describe()
        return {"state": "idle" if action == "stop" else "running", "simulation_only": True, "topic_in": [],
                "topic_out": self.get_tool()["topic_out"],
                "camera_info": metadata["camera_info"], "camera_map": metadata["camera_map"]}


def build_bundle(state=None):
    state = state if state is not None else ServoState()
    return DriverBundle([state, CameraCard(), PickPlaceCard(state)])


class PickPlaceCard:
    def __init__(self, state):
        self.state = state

    @staticmethod
    def _ports(topics=None):
        return dict(topic_in=[{'format': fmt, 'desc': desc, **({'topic': topics[key]} if topics else {})}
                              for key, fmt, desc in VPD_INPUTS],
                    topic_out=[{'topic': VPD_ACTION, 'format': 'control/joint'}])

    def get_tool(self):
        start = ['start_point_x', 'start_point_y']
        target = ['target_point_x', 'target_point_y']
        delta = ['delta_x', 'delta_y']
        def limits(bound):
            return dict(type='number', minimum=-bound, maximum=bound)
        schema = action_schema({
            'observe': (['confirm_motion'], 'Move to the observation pose and capture wrist depth.'),
            'grab_to': (start + target + ['rotation_deg', 'confirm_motion'], 'Pick and place in image coordinates.'),
            'grab_by': (start + delta + ['rotation_deg', 'confirm_motion'], 'Pick and translate in millimetres.'),
            'cancel': ([], 'Hold the arm without opening the gripper.'),
        }, {'confirm_motion': {'type': 'boolean', 'const': True},
            **{key: limits(1) for key in start + target},
            **{key: limits(500) for key in delta}, 'rotation_deg': {**limits(180), 'default': 0},
            'observation_id': {'type': 'string'}})
        schema.update({'x-resource': ['arm', 'gripper'],
                       'x-completion': {'actions': ['grab_to', 'grab_by'], 'timeout': 120},
                       'x-hooks': {hook: {'action': 'cancel'} for hook in ('on_interrupt_motion', 'on_interrupt_all')},
                       'allOf': [{'if': {'properties': {'action': {'enum': ['observe', 'grab_to', 'grab_by']}}},
                                  'then': {'required': ['confirm_motion']}}]})
        return {**tool('vision_pick_and_drop', 'actuator', 'MuJoCo wrist depth pick and place', schema),
                **self._ports()}

    def dispatch(self, action, args):
        state = self.state
        with state.lock:
            active = state.pick_job
            if action in ('info', 'start', 'stop', 'config', 'cancel'):
                if action == 'start':
                    topics = state.vpd_input_topics
                    if 'input_topics' in args:
                        supplied = args['input_topics']
                        topics = {key: topic for key, _, _ in VPD_INPUTS
                                  for topic in supplied if isinstance(topic, str) and TOPIC.fullmatch(topic)
                                  and topic.endswith('/' + key)} if isinstance(supplied, list) and len(supplied) == 3 else {}
                    if len(topics) != 3 or topics['objects'] != topics['rgb'] + '/objects':
                        return dict(state='error', message='Connect RGB, depth and VOP objects inputs')
                    if topics != state.vpd_input_topics:
                        if active:
                            return dict(state='error', message='Cannot rebind inputs during pick-and-place')
                        state.vpd_input_topics = topics
                        state.vpd_inputs.clear()
                        state.pick_observation = state.pick_observation_depth = None
                    state.pick_enabled = True
                elif action == 'stop':
                    state.pick_enabled = False
                    state.vpd_inputs.clear()
                    state.pick_observation = state.pick_observation_depth = None
                if active and action in ('cancel', 'stop'):
                    active['cancel'] = True
                return dict(state='running' if active else 'ready' if state.pick_enabled else 'idle',
                            simulation_only=True, scene_objects=state.scene_objects, **self._ports(state.vpd_input_topics),
                            phase=active['phase'] if active else None,
                            observation_id=(state.pick_observation or {}).get('observation_id'),
                            observation_required=state.pick_observation is None,
                            last_result=state.pick_result, holding_object_possible=state.holding_object_possible)
            if action not in ('observe', 'grab_to', 'grab_by') or args.get('confirm_motion') is not True:
                return dict(state='error', message='A supported action and confirm_motion=true are required')
            if not state.pick_enabled:
                return dict(state='error', message='Start the pick-and-place card first')
            if active or state.sync_active or state.paused or state.pause_pending:
                return dict(state='error', message='Simulation servo is busy or paused')
            if state.holding_object_possible:
                return dict(state='error', message='Gripper may be holding an object; reset the simulation first')
            params = dict(mode=action, rotation_deg=args.get('rotation_deg', 0.))
            try:
                if action != 'observe':
                    groups = [('start_xy', 'start_point_x', 'start_point_y', 1)]
                    groups += [('target_xy', 'target_point_x', 'target_point_y', 1)] if action == 'grab_to' else [
                        ('delta_xy_mm', 'delta_x', 'delta_y', 500)]
                    for key, x, y, limit in groups:
                        params[key] = [args.get(x), args.get(y)]
                        if not all(_numeric(v) and abs(v) <= limit for v in params[key]):
                            raise ValueError(f'Invalid {key}')
                    rotation = params['rotation_deg']
                    if not _numeric(rotation) or abs(rotation) > 180:
                        raise ValueError('Invalid rotation_deg')
                    if 'observation_id' in args and args['observation_id'] != (state.pick_observation or {}).get('observation_id'):
                        raise ValueError('Observation ID does not match')
            except (ValueError, OverflowError) as exc:
                return dict(state='error', message=str(exc))
            timeout = 15 if action == 'observe' else 120
            job = dict(id=uuid4().hex, action=action, params=params, event=threading.Event(),
                       phase='observe' if action == 'observe' or not state.pick_observation else 'plan',
                       deadline=time.monotonic()+timeout, ticks=0, target=None, width=None,
                       cancel=False, closed=False)
            state.pick_job = job
            if action == 'observe':
                state.pick_observation = state.pick_observation_depth = None
            ports = self._ports(state.vpd_input_topics)
        if action != 'observe':
            return dict(state='running', action_id=job['id'], **ports)
        if job['event'].wait(timeout):
            return job['response']
        with state.lock:
            job['cancel'] = True
        return dict(state='error', action='observe', action_id=job['id'], observation_id=None,
                    observation_required=True, result={'status': 'timeout'})


class SimBridge:
    """Single executor thread: serialize all sink and IPC calls, no background queue."""

    def __init__(self, client, publish, *, state=None, clock_mode="realtime", steps_per_tick=20,
                 clock=lambda: time.monotonic_ns() // 1_000_000,
                 wall_clock=lambda: time.time_ns() // 1_000_000, completion_callback=None):
        self.client, self.publish = client, publish
        self.state = state if state is not None else ServoState()
        self.wall_clock = wall_clock
        self.completion_callback = completion_callback
        if completion_callback is None and os.environ.get('AGENT_CORE_URL', '').strip():
            self.completion_callback = _post_completion
        self.steps_per_tick = steps_per_tick if clock_mode == "stepped" else 0
        self.descriptor = build_descriptor()
        self.points = []
        self.active = self.observed = self.token = self.hand_goal = None
        self.hand_wait = False
        self.index, self.stamp, self.seq = 0, 0, 0
        self.hold_pending = False
        self.previous_width = None
        self.sink = ControlSink(self.descriptor, lambda values, _: self.points.append(values),
                                on_abort=self._schedule_hold, clock=clock, wall_clock=wall_clock,
                                require_live_lease=True, require_observation=True)
        client.request("set_clock_mode", mode=clock_mode)

    def _schedule_hold(self):
        self.hand_wait = False
        self.hold_pending = True

    def receive_vpd_input(self, kind, payload, mono_ts=None, *, topic=None, stamp_ns=None):
        if kind in ('rgb', 'depth'):
            if not isinstance(payload, bytes) or not 0 < len(payload) <= CAPACITY:
                return
        elif kind == 'objects':
            objects = payload.get('objects') if isinstance(payload, dict) else None
            if not isinstance(objects, list) or len(objects) > 1000 or not all(
                    isinstance(obj, dict) and isinstance(obj.get('name'), str) and obj['name']
                    and isinstance(obj.get('position'), list) and len(obj['position']) == 2
                    and all(type(v) in (int, float) and -1 <= v <= 1 for v in obj['position'])
                    and type(obj.get('confidence')) in (int, float) and 0 <= obj['confidence'] <= 1
                    for obj in objects):
                return
        else:
            return
        with self.state.lock:
            state = self.state
            if state.pick_enabled and kind in state.vpd_input_topics and (
                    topic is None or topic == state.vpd_input_topics[kind]):
                ts = time.monotonic() if mono_ts is None else mono_ts
                state.vpd_inputs[kind] = (ts, payload, stamp_ns)

    def submit(self, payload, *, topic=None):
        with self.state.lock:
            if self.state.pick_job is not None:
                return Outcome(Verdict.REJECTED, "Simulation pick-and-place owns the servo")
            if self.state.paused or self.state.pause_pending or self.state.holding_object_possible:
                return Outcome(Verdict.REJECTED, "FR3 simulation servo is paused")
            if topic is not None and topic != self.state.input_topic:
                return Outcome(Verdict.REJECTED, "FR3 simulation command input changed")
            return self._submit(payload)

    def _submit(self, payload):
        if not isinstance(payload, dict) or payload.get("execution_mode") != "sync_chunk":
            return Outcome(Verdict.REJECTED, "FR3 simulation requires execution_mode=sync_chunk")
        outcome = self.sink.submit(payload)
        if outcome.applied and self.active is None:
            self.active = identity(payload)
            self.observed = tuple(payload["obs_state"])
            self.state.sync_active = True
            self.state.pick_observation = self.state.pick_observation_depth = None
        if outcome.sync_token is not None:
            self.token = outcome.sync_token
        return outcome

    def _setpoint(self, action):
        if self.client.request("apply_action", action=action).get("applied") is not True:
            raise RuntimeError("Simulation engine did not confirm the setpoint")
        self.previous_width = None

    def _hold(self):
        self._setpoint(None)
        self.hold_pending = False

    def _finish_pick(self, job, status, **result):
        with self.state.lock:
            state = self.state
            if status == 'completed' and (job['cancel'] or state.pause_pending or state.paused):
                return  # The next tick holds and records the cancellation.
            observation = result.get('observation') if status == 'completed' else None
            state.pick_observation = observation
            if observation is None:
                state.pick_observation_depth = None
            holding = job['closed']
            state.holding_object_possible = holding
            state.pick_result = dict(action_id=job['id'], action=job['action'], status=status,
                                     holding_object_possible=holding, **result)
            job['response'] = dict(state='ready' if status == 'completed' else 'error', action=job['action'],
                                   action_id=job['id'], observation_required=observation is None,
                                   observation_id=(observation or {}).get('observation_id'),
                                   result=state.pick_result, **PickPlaceCard._ports(state.vpd_input_topics))
            state.pick_job = None
            job['event'].set()
            terminal_result = state.pick_result
        callback = self.completion_callback
        if callback is not None and job['action'] in ('grab_to', 'grab_by'):
            def notify():
                try:
                    callback(job['id'], 'error' if status == 'failed' else status, terminal_result)
                except Exception as exc:
                    logging.getLogger(__name__).warning('ACP completion failed for %s: %s',
                                                        job['id'], type(exc).__name__)

            threading.Thread(target=notify, name='fr3-sim-acp', daemon=True).start()

    def _pick_tick(self, job, q, hand, stationary, objects, stamp, stamp_ns):
        width = hand['width']
        phase = job['phase']
        values = job.get('command', [*q, float(job['closed'])])

        def advance(phase):
            with self.state.lock:
                job.update(phase=phase, target=None, ticks=0, width=None)

        def apply(q_target, closure):
            nonlocal values
            with self.state.lock:
                if job['cancel'] or self.state.pause_pending or self.state.paused or time.monotonic() >= job['deadline']:
                    return False
                values = [*q_target, closure]
                self._setpoint(values)
                job['command'] = values
                return True

        try:
            if not job['ticks'] and phase in ('observe', 'plan') and hand.get('grasped_object'):
                job['closed'] = True
                raise ValueError('Gripper is already holding an object')
            if phase == 'plan':
                with self.state.lock:
                    observation = self.state.pick_observation
                    depth = self.state.pick_observation_depth
                if not observation or not depth:
                    raise ValueError('A fresh RGB-D and VOP observation is required')
                plan = self.client.request('plan_pick_place', **job['params'], observation_id=observation['observation_id'],
                                           depth_zlib_b64=base64.b64encode(depth).decode('ascii'))
                job['plan'] = plan
                advance('pre_grasp')
                return
            if phase in ('close_gripper', 'open_gripper'):
                closing = phase == 'close_gripper'
                if not job['ticks']:
                    waypoint = 'grasp' if closing else 'place'
                    if apply(job['plan']['waypoints'][waypoint], float(closing)):
                        job['closed'] = True
                        job['ticks'] = 1
                    return
                job['ticks'] += 1
                settled = job['width'] is not None and abs(width - job['width']) <= HAND_TOLERANCE
                job['width'] = width
                if closing and (job['ticks'] >= 18 or job['ticks'] >= 6 and settled):
                    job['grasped_width_m'] = width
                    job['grasped_object'] = hand.get('grasped_object')
                    if 'pingpong_ball' in objects and not job['grasped_object']:
                        raise ValueError('No bilateral finger contact with the ping-pong ball')
                    advance('lift')
                elif not closing and job['ticks'] >= 6 and abs(width - HAND_OPEN) <= HAND_TOLERANCE:
                    job['closed'] = False
                    advance('retreat')
                elif not closing and job['ticks'] >= 14:
                    job['closed'] = True
                    raise ValueError('Gripper did not open')
                return
            goal = OBS_Q if phase in ('observe', 'return_observe') else job['plan']['waypoints'][phase]
            if job['target'] is None:
                job['target'] = q
            target = job['target']
            if list(goal) != target or not job['ticks']:
                limit = VPD_MAX_SPEED / HZ
                deltas = [g - t for g, t in zip(goal, target)]
                span = max(abs(d) for d in deltas)
                target = list(goal) if span <= limit else [t + d * (limit / span) for t, d in zip(target, deltas)]
                if apply(target, float(job['closed'])):
                    job['target'], job['ticks'] = target, 1
                return
            if not stationary or any(abs(a-b) > ARM_TOLERANCE for a, b in zip(q, goal)):
                job.pop('settled_at', None)
                return
            if phase == 'observe':
                if abs(width - HAND_OPEN) > HAND_TOLERANCE:
                    raise ValueError('Gripper is not open at the observation pose')
                settled = job.setdefault('settled_at', time.monotonic())
                with self.state.lock:
                    fresh = {kind: frame for kind, frame in self.state.vpd_inputs.items() if frame[0] >= settled}
                missing = [label for kind, label in (('rgb', 'RGB'), ('depth', 'depth-zlib'), ('objects', 'VOP objects'))
                           if kind not in fresh]
                if not missing and fresh['rgb'][2] != fresh['depth'][2]:
                    missing = ['matching RGB/depth timestamps']
                if missing:
                    if time.monotonic() - settled >= 4.:
                        raise ValueError('Timed out waiting for fresh ' + ', '.join(missing))
                    return
                observation = self.client.request('capture_observation', cache_depth=False)
                observation['objects'] = fresh['objects'][1]['objects']
                with self.state.lock:
                    self.state.pick_observation_depth = fresh['depth'][1]
                if job['action'] == 'observe':
                    self._finish_pick(job, 'completed', observation=observation)
                else:
                    with self.state.lock:
                        self.state.pick_observation = observation
                    advance('plan')
            elif phase == 'return_observe':
                result = {k: v for k, v in job['plan'].items() if k != 'waypoints'}
                self._finish_pick(job, 'completed', **result, grasped_width_m=job['grasped_width_m'],
                                  grasped_object=job['grasped_object'], scene_objects=objects)
            else:
                advance({'pre_grasp': 'grasp', 'grasp': 'close_gripper', 'lift': 'pre_place',
                         'pre_place': 'place', 'place': 'open_gripper', 'retreat': 'return_observe'}[phase])
        except (ValueError, RuntimeError) as exc:
            self._hold()
            result = {k: job[k] for k in ('grasped_width_m', 'grasped_object') if k in job}
            self._finish_pick(job, 'failed', message=str(exc), **result)
        finally:
            self.publish(VPD_ACTION, dict(schema='motus.control/1', kind='joint_command', mode='joint_position',
                         source='vision_pick_and_drop', dof=8, joint_names=JOINT_NAMES,
                         stamp_ms=stamp, stamp_ns=stamp_ns, phase=phase, values=values))

    def tick(self):
        with self.state.lock:
            paused, stop, reset = self.state.paused, self.state.pause_pending, self.state.reset_pending
            reset_args = self.state.reset_args
            reset_seq = self.state.reset_seq if reset else None
            self.state.pause_pending = self.state.reset_pending = False
            if reset:
                self.state.pick_observation = self.state.pick_observation_depth = None
            job = self.state.pick_job
            cancelled = job and (paused or stop or job['cancel'] or time.monotonic() >= job['deadline'])
        try:
            if cancelled:
                self._hold()
                self._finish_pick(job, 'cancelled')
                # A reset that interrupts a pick must not open the hand on the same tick.
                reset = stop = False
            if stop:
                if self.active is not None:
                    self.sink.invalidate_sync(*self.active[:3], reason=("FR3 simulation reset" if reset
                                                                        else "FR3 simulation servo held"))
                self.hold_pending = True
            # Age is steady/wall time, not model time; jumping a stepped world ahead
            # does not jump the watchdog, but a stalled bridge still expires.
            self.sink.tick()
            if reset:
                self.client.request("reset", **reset_args)
                self.hand_wait = False
                with self.state.lock:
                    self.state.holding_object_possible = False
                self.previous_width = None
                self.hold_pending = False
            if self.hold_pending:
                self._hold()
            if self.steps_per_tick:
                self.client.request("step", steps=self.steps_per_tick)
            obs = self.client.request("read_obs")
            try:
                stamp_ns = obs["stamp_ns"]
                if type(stamp_ns) is not int or type(obs["sim_time_ns"]) is not int:
                    return
                stamp = stamp_ns // 1_000_000
                q, dq, hand = obs["q"], obs["dq"], obs["hand"]
                width, closure, grasped = hand["width"], hand["closure"], hand["is_grasped"]
                images = obs["images"]
                if (len(q) != 7 or len(dq) != 7 or not all(map(_numeric, (*q, *dq, width, closure)))
                        or width < 0 or not 0 <= closure <= 1 or type(grasped) is not bool
                         or any(not isinstance(images[name], bytes) or not images[name]
                                for name in (*CAMERAS, 'wrist_depth'))):
                    return
            except (KeyError, TypeError, OverflowError):
                return
            if stamp <= self.stamp or not 0 <= self.wall_clock() - stamp < WATCHDOG_MS:
                return
            with self.state.lock:
                self.state.scene_objects = obs.get("objects", {})
                if reset and reset_seq is not None:
                    self.state.finish_reset(reset_seq)
                    reset_seq = None
                if job is None and self.state.pick_job is not None:
                    job = self.state.pick_job
        finally:
            if reset_seq is not None:
                with self.state.lock:
                    self.state.finish_reset(reset_seq)

        arm_still = max(map(abs, dq)) <= .02
        hand_still = self.previous_width is not None and abs(width - self.previous_width) <= HAND_TOLERANCE
        self.previous_width = width
        stationary = arm_still and hand_still
        values = [*q, closure]
        flags, dispatch = {}, False
        # A first setpoint is admitted only after a second check against the
        # fresh frame taken just before dispatch, not against an earlier ready.
        if self.token is not None and self.index == 0 and self.sink.sync_abort_token is None:
            drift = self.descriptor["sync_chunk"]["max_state_drift"]
            if not stationary or any(abs(a - b) > limit for a, b, limit in zip(values, self.observed, drift)):
                self.sink.invalidate_sync(*self.active[:3], reason="Measured state drifted before simulated execution")

        abort = self.sink.sync_abort_token
        if abort is not None:
            if stationary and not self.hold_pending:
                flags = {"token": abort, "aborted": True}
        elif self.token is not None:
            hand_ready = grasped == self.hand_goal and (grasped or abs(width - HAND_OPEN) <= HAND_TOLERANCE)
            if self.index == len(self.points):
                at_goal = stationary and hand_ready and all(
                    abs(a - b) <= ARM_TOLERANCE for a, b in zip(q, self.points[-1]))
                flags = {"token": self.token, "completed" if at_goal else "progress": True}
            else:
                flags = {"token": self.token, "progress": True}
                dispatch = self.index == 0 or not self.hand_wait or (hand_ready and hand_still and arm_still)
        observed_still = stationary and not flags.get("progress")
        with self.state.lock:
            pick_busy = self.state.pick_job is not None or self.state.holding_object_possible
        ready = not paused and not pick_busy and observed_still and (
            self.active is None or flags.get("completed") or flags.get("aborted"))
        feedback = self.sink.sync_feedback(
            dict(schema=SYNC_SCHEMA, kind="state", stamp_ms=stamp, values=values,
                 ready=bool(ready), stationary=observed_still, holder=None), **flags)
        if feedback is None:
            return

        self.stamp, self.seq = stamp, self.seq + 1
        state = dict(schema="motus.control/1", kind="joint_state", dof=8, joint_names=JOINT_NAMES,
                     stamp_ms=stamp, stamp_ns=stamp_ns, sim_time_ns=obs["sim_time_ns"], values=values)
        self.publish(STATE, state)
        self.publish(READY, {**feedback, "seq": self.seq})
        for name, topic in CAMERAS.items():
            self.publish(topic, (stamp_ns, images[name]))
        self.publish(WRIST_DEPTH, (stamp_ns, images['wrist_depth']))
        receipts = self.sink.drain_receipts()
        if receipts:
            self.points.clear()
            self.active = self.token = self.observed = self.hand_goal = None
            self.hand_wait = False
            self.index = 0
            with self.state.lock:
                self.state.sync_active = False
            for receipt in receipts:
                self.publish(RECEIPT, receipt)
        elif dispatch and self.sink.sync_abort_token is None:
            with self.state.lock:
                if not self.state.paused and not self.state.pause_pending:
                    point = self.points[self.index]
                    prior_hand = grasped if self.index == 0 else self.hand_goal
                    self.hand_goal = point[7] > GRASP_OFF if prior_hand else point[7] >= GRASP_ON
                    self.hand_wait = self.hand_goal != grasped or (
                        not self.hand_goal and abs(width - HAND_OPEN) > HAND_TOLERANCE)
                    self._setpoint(list(point))
                    self.index += 1
        if job is not None and not cancelled:
            self._pick_tick(job, q, hand, stationary, obs.get('objects', {}), stamp, stamp_ns)


def main():
    from common import logsafe
    logsafe.install()

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--socket", help="Private FR3 simulation engine Unix socket")
    parser.add_argument("--clock-mode", choices=("realtime", "stepped"), default="realtime")
    parser.add_argument("--steps-per-tick", type=int, default=20)
    parser.add_argument("--describe", action="store_true", help="Print static DDS bindings and exit")
    parser.add_argument("--mcp-port", type=int, default=15712, help="MCP HTTP port; 0 disables HTTP")
    args = parser.parse_args()
    if not 0 <= args.mcp_port <= 65535:
        parser.error("--mcp-port must be in [0, 65535]")
    if args.describe:
        print(json.dumps(describe(), indent=2, allow_nan=False))
        return
    if not args.socket or not 1 <= args.steps_per_tick <= 100:
        parser.error("--socket required; --steps-per-tick must be in [1, 100]")

    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import CompressedImage
    from std_msgs.msg import String

    from .ipc import Client

    rclpy.init(args=[])
    node = client = server = http_thread = state = None
    try:
        signal.signal(signal.SIGTERM, lambda *_: rclpy.try_shutdown())
        node = Node("fr3_sim_bridge", use_global_arguments=False)
        best_effort = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        receipt_qos = QoSProfile(depth=20, reliability=ReliabilityPolicy.RELIABLE,
                                 durability=DurabilityPolicy.TRANSIENT_LOCAL)
        writers = {topic: node.create_publisher(String, topic, receipt_qos if topic == RECEIPT else best_effort)
                   for topic in (STATE, READY, RECEIPT, VPD_ACTION)}
        writers.update({topic: node.create_publisher(CompressedImage, topic, best_effort)
                        for topic, _ in CAMERA_OUTPUTS})
        frames = {topic: f"fr3_sim_{name}_rgb_optical" for name, topic in CAMERAS.items()}
        frames[WRIST_DEPTH] = 'fr3_sim_wrist_depth_optical'

        def publish(topic, payload):
            if topic in frames:
                stamp, data = payload
                message = CompressedImage()
                message.header.stamp.sec, message.header.stamp.nanosec = divmod(stamp, 1_000_000_000)
                message.header.frame_id = frames[topic]
                message.format = 'depth-zlib' if topic == WRIST_DEPTH else 'jpeg'
                message.data = data
            else:
                message = String(data=json.dumps(payload, allow_nan=False, separators=(",", ":")))
            writers[topic].publish(message)

        client = Client(args.socket, timeout=1.5)
        state = ServoState()
        bundle = build_bundle(state)
        bridge = SimBridge(client, publish, state=state, clock_mode=args.clock_mode,
                           steps_per_tick=args.steps_per_tick)

        def receive(message, topic):
            try:
                payload = json.loads(message.data)
            except (TypeError, ValueError, RecursionError):
                return
            bridge.submit(payload, topic=topic)

        def subscribe(topic):
            return node.create_subscription(String, topic, lambda msg: receive(msg, topic), best_effort)

        active_topic = INPUT
        subscription = subscribe(active_topic)
        vpd_subscriptions = []
        vpd_topics = {}

        def receive_vpd(message, kind, topic):
            if kind == 'objects':
                try:
                    if len(message.data) > CAPACITY:
                        return
                    payload = json.loads(message.data)
                except (ValueError, RecursionError):
                    return
                stamp = None
            else:
                if kind == 'depth' and message.format != 'depth-zlib':
                    return
                payload = bytes(message.data)
                stamp = message.header.stamp.sec * 1_000_000_000 + message.header.stamp.nanosec
            bridge.receive_vpd_input(kind, payload, topic=topic, stamp_ns=stamp)

        def subscribe_vpd(kind, topic):
            return node.create_subscription(String if kind == 'objects' else CompressedImage,
                                            topic, lambda msg: receive_vpd(msg, kind, topic), best_effort)

        def tick():
            nonlocal active_topic, subscription, vpd_topics, vpd_subscriptions
            with state.lock:
                topic = state.input_topic
                selected = state.vpd_input_topics if state.pick_enabled else {}
            if topic != active_topic:
                new_subscription = subscribe(topic)
                node.destroy_subscription(subscription)
                active_topic, subscription = topic, new_subscription
            if selected != vpd_topics:
                for sub in vpd_subscriptions:
                    node.destroy_subscription(sub)
                vpd_subscriptions = [subscribe_vpd(kind, topic) for kind, topic in selected.items()]
                vpd_topics = selected
            bridge.tick()

        with state.lock:
            state.loop_active = True
        node.create_timer(1 / HZ, tick)
        if args.mcp_port:
            server = ThreadingHTTPServer(("0.0.0.0", args.mcp_port),
                                         make_handler(lambda: bundle, "franka-fr3-sim", DRIVER_ID))
            http_thread = threading.Thread(target=server.serve_forever, daemon=True, name="fr3-sim-mcp")
            http_thread.start()
            if os.environ.get("AGENT_CORE_URL", "").strip():
                start_registration(args.mcp_port, {"name": "Franka FR3 Simulation Driver"}, DRIVER_ID)
        try:
            rclpy.spin(node)
        except ExternalShutdownException:
            pass
    finally:
        if state is not None:
            with state.lock:
                state.loop_active = False
                state._reset_cond.notify_all()
        try:
            if server is not None:
                if http_thread is not None and http_thread.is_alive():
                    server.shutdown()
                    http_thread.join()
                server.server_close()
        finally:
            try:
                if client is not None:
                    client.close()
            finally:
                if node is not None:
                    node.destroy_node()
                rclpy.try_shutdown()


if __name__ == "__main__":
    main()
