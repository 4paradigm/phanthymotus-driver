"""Offline DDS payloads and real ControlSink with a deterministic IPC stand-in."""

import ast
from io import BytesIO
from http.server import ThreadingHTTPServer
import json
import multiprocessing
from pathlib import Path
import tempfile
import sys
import threading
import time
from types import SimpleNamespace
from unittest.mock import Mock
from urllib.request import Request, urlopen

import pytest

from common.camera_info import parse
from common import logsafe
from common.control import Verdict
from common.control.descriptor import SYNC_SCHEMA
from franka.fr3_sim import bridge as sim
from test_fr3_sim_engine import FixtureRenderer, _engine_server, scene  # noqa: F401 (pytest fixture)


@pytest.mark.parametrize('url, loopback', [('', False), ('https://localhost:15678/', True),
    ('https://127.0.0.1:15678', True), ('https://[::1]:15678', True), ('https://core.example', False)])
def test_post_completion_wire_contract(monkeypatch, url, loopback):
    monkeypatch.setenv('AGENT_CORE_URL', f' {url} ')
    response = Mock()
    response.open.return_value.__enter__ = Mock(return_value=BytesIO(b'{"ok":true,"action_id":"job"}'))
    response.open.return_value.__exit__ = Mock(return_value=False)
    opener = Mock(return_value=response)
    monkeypatch.setattr(sim, 'build_opener', opener)
    sim._post_completion('job', 'failed', {'why': 'test'})
    if not url:
        opener.assert_not_called()
        return
    handlers = opener.call_args.args
    assert handlers[0].proxies == {}
    assert handlers[1].redirect_request(None) is None
    tls = [handler for handler in handlers if isinstance(handler, sim.HTTPSHandler)]
    assert bool(tls) == loopback
    if loopback:
        assert tls[0]._context.verify_mode == sim.ssl.CERT_NONE
    request, = response.open.call_args.args
    assert request.full_url == url.rstrip('/') + '/api/acp/complete'
    assert request.method == 'POST' and response.open.call_args.kwargs == {'timeout': 3}
    body = json.loads(request.data)
    assert body.pop('ts') > 0
    assert body == dict(action_id='job', status='error', result={'why': 'test'}, tool='vision_pick_and_drop')


def test_bridge_main_installs_logsafe_before_describe(monkeypatch, capsys):
    def assert_no_output():
        assert capsys.readouterr() == ('', '')

    install = Mock(side_effect=assert_no_output)
    monkeypatch.setattr(logsafe, 'install', install)
    monkeypatch.setattr(sys, 'argv', ['bridge', '--describe'])
    sim.main()
    install.assert_called_once_with()
    assert json.loads(capsys.readouterr().out) == sim.describe()


def test_mcp_cards_and_topic_validation_without_ros():
    bundle = sim.build_bundle()
    handler = sim.make_handler(lambda: bundle, 'franka-fr3-sim', sim.DRIVER_ID)
    with ThreadingHTTPServer(('127.0.0.1', 0), handler) as server:
        thread = threading.Thread(target=server.serve_forever, daemon=True)
        thread.start()
        base = f'http://127.0.0.1:{server.server_port}'

        def rpc(method, **params):
            req = Request(base + '/mcp', data=json.dumps(dict(jsonrpc='2.0', id=1,
                          method=method, params=params)).encode())
            with urlopen(req, timeout=3) as resp:
                return json.load(resp)['result']

        def call(action, name='servo', **args):
            result = rpc('tools/call', name=name, arguments=dict(action=action, **args))
            return json.loads(result['content'][0]['text'])

        try:
            with urlopen(base + '/health', timeout=3) as resp:
                assert json.load(resp) == {'state': 'running', 'driver': sim.DRIVER_ID}
            assert rpc('initialize')['serverInfo']['name'] == 'franka-fr3-sim'
            servo, cameras, pick = rpc('tools/list')['tools']
            assert pick['name'] == 'vision_pick_and_drop' and pick['type'] == 'actuator'
            port = [{'topic': sim.VPD_ACTION, 'format': 'control/joint'}]
            assert pick['topic_out'] == port
            topics = [sim.WRIST_DEPTH, sim.CAMERAS['wrist'], sim.CAMERAS['wrist'] + '/objects']
            assert call('start', pick['name'])['state'] == 'error'
            assert call('start', pick['name'], input_topics=[*topics[:2], '/other/rgb/objects'])['state'] == 'error'
            started = call('start', pick['name'], input_topics=topics[::-1])
            assert started['state'] == 'ready'
            assert [port['topic'] for port in started['topic_in']] == topics
            assert call('stop', pick['name'])['state'] == 'idle'
            assert call('info', pick['name'])['topic_out'] == port
            assert call('observe', pick['name'], confirm_motion=True)['state'] == 'error'
            assert call('start', pick['name'])['topic_out'] == port
            assert pick['inputSchema']['x-completion'] == {'actions': ['grab_to', 'grab_by'], 'timeout': 120}
            assert call('observe', pick['name'])['state'] == 'error'
            assert servo['name'] == 'servo' and servo['topic_in'] == [{'format': 'control/joint'}]
            assert servo['inputSchema']['x-resource'] == ['arm', 'gripper']
            assert set(servo['inputSchema']['x-hooks']) == {'on_interrupt_motion', 'on_interrupt_all'}
            assert cameras['name'] == 'cameras' and cameras['topic_in'] == []
            info = call('info')
            assert info['input'] == sim.INPUT and info['state'] == 'ready'
            assert info['control_interface'] == info['control_descriptor'] == sim.build_descriptor()
            assert call('pause')['state'] == 'paused'
            for args in (dict(input_topic='relative'), dict(input_topic=sim.STATE),
                         dict(input_topic='/bad/2segment'), dict(input_topics=[]), dict(input_topic=sim.VPD_ACTION),
                         dict(input_topics=['/valid', sim.READY]),
                         dict(input_topic='/one', input_topics=['/two'])):
                assert call('start', **args)['state'] == 'error'
                assert call('info')['input'] == sim.INPUT and call('info')['state'] == 'paused'
            assert call('resume')['state'] == 'ready'
            for args in (dict(input_topic='/policy/direct'), dict(input_topics=['/policy/array']),
                         dict(input_topic='/policy/both', input_topics=['/policy/both'])):
                active = call('start', **args)
                assert active['topic_in'] == [{'topic': active['input'], 'format': 'control/joint'}]
                assert active['input'] == (args['input_topic'] if 'input_topic' in args else args['input_topics'][0])
            assert call('stop')['state'] == call('info')['state'] == 'idle'
            assert call('start')['input'] == '/policy/both'
            info = call('info', 'cameras')
            assert call('stop', 'cameras')['state'] == 'idle'
            assert call('start', 'cameras')['state'] == info['state'] == 'running'
            assert info['topic_out'] == cameras['topic_out']
            for key in ('camera_info', 'camera_map'):
                assert info[key] == sim.describe()[key]
        finally:
            server.shutdown()
            thread.join(3)


class Engine:
    def __init__(self):
        self.wall, self.mono, self.sim_ns = 1_700_000_000_000, 10_000, 0
        self.commands, self.messages = [], []
        self.q, self.dq = [0., 0., 0., -1., 0., 1., 0.], [0.] * 7
        self.grasped = False
        self.ball = [.4, .379, .020]
        self.resets = 0
        self.stamp_ns = None

    def request(self, op, **args):
        if op == "set_clock_mode":
            return {"mode": args["mode"]}
        if op == "step":
            self.sim_ns += 1_000_000_000  # deliberately > watchdog, independent of wall/steady time
            return {}
        if op == "apply_action":
            self.commands.append(args["action"])
            return {"applied": True}
        if op == "reset":
            self.reset_args = args
            self.ball = [*args.get('ball_pos', [.249, .405]), .020]
            self.resets += 1
            return {}
        assert op == "read_obs"
        return dict(stamp_ns=self.capture_stamp, sim_time_ns=self.sim_ns, q=self.q[:], dq=self.dq[:],
                    images={"top": b"top JPEG fixture", "wrist": b"wrist JPEG fixture", "wrist_depth": b"depth fixture"},
                    objects={'pingpong_ball': self.ball},
                    hand=dict(width=0. if self.grasped else .08, is_grasped=self.grasped,
                              closure=float(self.grasped)))

    @property
    def capture_stamp(self):
        return self.stamp_ns or self.wall * 1_000_000 + 123

    def advance(self, ms):
        self.wall += ms
        self.mono += ms

    def publish(self, topic, payload):
        self.messages.append((topic, payload))

    def history(self, topic):
        return [payload for channel, payload in self.messages if channel == topic]

    def goal_reached(self):
        action = self.commands[-1]
        self.q, self.grasped = action[:7], action[7] >= .35


@pytest.fixture
def rig():
    engine = Engine()
    bridge = sim.SimBridge(engine, engine.publish, clock_mode="stepped",
                           clock=lambda: engine.mono, wall_clock=lambda: engine.wall)

    def tick(ms=72):
        engine.advance(ms)
        bridge.tick()
        return engine.history(sim.READY)[-1]

    return engine, bridge, tick


def test_pick_multiaxis_waypoint_steps_in_sync(rig):
    engine, bridge, tick = rig
    start = engine.q[:]
    limit = sim.VPD_MAX_SPEED / sim.HZ
    deltas = [limit * scale for scale in (2.5, -.5, 1.5, -2., .25, -1., .75)]
    goal = [q + d for q, d in zip(start, deltas)]
    bridge.state.pick_job = dict(phase='pre_grasp', plan={'waypoints': {'pre_grasp': goal}},
                                 cancel=False, closed=False, target=None, ticks=0, deadline=time.monotonic()+5)
    previous = start
    for i, ratio in enumerate((.4, .8, 1.), 1):
        tick()
        assert len(engine.commands) == i
        point = engine.commands[-1][:7]
        assert point == pytest.approx([q + ratio*d for q, d in zip(start, deltas)])
        assert max(abs(a-b) for a, b in zip(point, previous)) <= limit + 1e-12
        assert all((a == b) == (i == 3) for a, b in zip(point, goal))
        previous = point


@pytest.mark.parametrize('terminal', ['completed', 'cancelled', 'failed'])
@pytest.mark.parametrize('action', ['grab_to', 'grab_by'])
def test_pick_observe_grab_and_ownership(rig, monkeypatch, terminal, action):
    engine, bridge, tick = rig
    completions = []
    notified = threading.Event()

    def complete(action_id, status, result):
        completions.append((action_id, status, result, threading.current_thread().daemon))
        notified.set()

    bridge.completion_callback = complete
    bundle = sim.build_bundle(bridge.state)
    name = 'vision_pick_and_drop'
    assert bundle.dispatch(name, dict(action='start', input_topics=[
        sim.WRIST_DEPTH, sim.CAMERAS['wrist'], sim.CAMERAS['wrist'] + '/objects']))['state'] == 'ready'
    request = engine.request
    captured = {'observation_id': 'frame', 'objects': []}
    plan = dict(pick_xyz=[.35, .38, .02], place_xyz=[.19, .36, .075], max_ik_err_mm=.3,
                waypoints={phase: [sim.OBS_Q[0] + .08, *sim.OBS_Q[1:]] for phase in
                           ('pre_grasp', 'grasp', 'lift', 'pre_place', 'place', 'retreat')})

    def execute(op, **args):
        if op == 'capture_observation':
            return captured
        if op == 'plan_pick_place':
            assert args['observation_id'] == 'frame'
            assert sim.base64.b64decode(args['depth_zlib_b64']) == b'ros-depth'
            return plan
        result = request(op, **args)
        if op == 'apply_action' and args['action'] is not None:
            engine.goal_reached()
        if op == 'read_obs' and engine.grasped:
            result['hand'].update(width=.04, closure=.5,
                                  grasped_object=None if terminal == 'failed' else 'pingpong_ball')
        return result

    monkeypatch.setattr(engine, 'request', execute)
    monkeypatch.setattr(engine, 'q', list(sim.OBS_Q))
    ready = tick(); ready = tick()
    active = command(engine, ready)
    assert bridge.submit(active).applied
    assert bundle.dispatch(name, {'action': 'observe', 'confirm_motion': True})['state'] == 'error'
    bundle.dispatch('servo', {'action': 'reset'})
    tick(); tick()
    # A synchronous MCP observe caller waits while only the executor drives the engine.
    responses = []
    with bridge.state.lock:
        worker = threading.Thread(target=lambda: responses.append(bundle.dispatch(
            name, {'action': 'observe', 'confirm_motion': True})), daemon=True)
        worker.start()
    for _ in range(80):
        bridge.receive_vpd_input('rgb', b'ros-rgb')
        bridge.receive_vpd_input('depth', b'ros-depth')
        bridge.receive_vpd_input('objects', {'objects': [{'name': 'vop-ball', 'position': [.1, .2], 'confidence': .9}]})
        observing = bundle.dispatch(name, {'action': 'info'})['state'] == 'running'
        before = len(engine.history(sim.VPD_ACTION))
        tick()
        if observing:
            assert len(engine.history(sim.VPD_ACTION)) == before + 1
        worker.join(.002)
        if responses:
            break
    assert responses[0]['observation_id'] == 'frame'
    assert responses[0]['result']['observation']['objects'][0]['name'] == 'vop-ball'
    assert any(action['phase'] == 'observe' for action in engine.history(sim.VPD_ACTION))
    assert not completions
    call = dict(action=action, confirm_motion=True, observation_id='frame', start_point_x=0., start_point_y=0.)
    call.update(dict(target_point_x=.2, target_point_y=.3) if action == 'grab_to' else dict(delta_x=20, delta_y=30))
    started = bundle.dispatch(name, call)
    assert started['state'] == 'running'
    assert not bridge.submit(active).applied
    for _ in range(100):
        info = bundle.dispatch(name, {'action': 'info'})
        if terminal == 'cancelled' and engine.grasped:
            bundle.dispatch(name, {'action': 'cancel'})
            assert not tick()['ready']
            assert engine.commands[-1] is None and engine.grasped
            break
        if info['state'] == 'ready':
            break
        before = len(engine.history(sim.VPD_ACTION))
        assert not tick()['ready']
        assert len(engine.history(sim.VPD_ACTION)) == before + 1
        action = engine.history(sim.VPD_ACTION)[-1]
        frame = engine.history(sim.STATE)[-1]
        assert action['stamp_ns'] == frame['stamp_ns'] == engine.capture_stamp
        assert all(engine.history(topic)[-1][0] == action['stamp_ns'] for topic in sim.CAMERAS.values())
        assert action['stamp_ms'] == frame['stamp_ms'] and action['phase'] == info['phase']
        assert (action['schema'], action['kind'], action['mode'], action['source'], action['dof'], action['joint_names']) == (
            'motus.control/1', 'joint_command', 'joint_position', name, 8, sim.JOINT_NAMES)
        assert len(action['values']) == 8
        if info['phase'] in ('close_gripper', 'lift', 'open_gripper'):
            assert action['values'][-1] == (0. if info['phase'] == 'open_gripper' else 1.)
    info = bundle.dispatch(name, {'action': 'info'})
    assert info['observation_required'] and info['last_result']['action_id'] == started['action_id']
    assert info['last_result']['status'] == terminal
    assert notified.wait(2)
    assert completions == [(started['action_id'], 'error' if terminal == 'failed' else terminal,
                            info['last_result'], True)]
    if terminal != 'completed':
        assert info['holding_object_possible'] and engine.grasped and engine.commands[-1] is None
    else:
        assert info['last_result']['status'] == 'completed'
        assert info['last_result']['grasped_object'] == 'pingpong_ball'
        assert info['last_result']['grasped_width_m'] == .04 and engine.q == list(sim.OBS_Q)
        assert {a['phase'] for a in engine.history(sim.VPD_ACTION)} >= {'close_gripper', 'lift', 'open_gripper'}


@pytest.mark.parametrize('missing', ['VOP objects', 'matching RGB/depth timestamps'])
def test_observe_requires_fresh_synchronized_inputs(rig, monkeypatch, missing):
    engine, bridge, tick = rig
    now = 10.
    monkeypatch.setattr(sim.time, 'monotonic', lambda: now)
    bundle = sim.build_bundle(bridge.state)
    name = 'vision_pick_and_drop'
    assert bundle.dispatch(name, dict(action='start', input_topics=[
        sim.WRIST_DEPTH, sim.CAMERAS['wrist'], sim.CAMERAS['wrist'] + '/objects']))['state'] == 'ready'
    engine.q = list(sim.OBS_Q)
    assert bundle.dispatch(name, dict(action='grab_to', confirm_motion=True,
        start_point_x=0, start_point_y=0, target_point_x=0, target_point_y=0))['state'] == 'running'
    bridge.receive_vpd_input('objects', {'objects': []}, mono_ts=now - 1)
    tick()
    tick()
    tick()
    assert bundle.dispatch(name, {'action': 'info'})['phase'] == 'observe'
    now += 4.1
    bridge.receive_vpd_input('rgb', b'rgb', stamp_ns=2)
    bridge.receive_vpd_input('depth', b'depth', stamp_ns=2 if missing == 'VOP objects' else 3)
    if missing != 'VOP objects':
        bridge.receive_vpd_input('objects', {'objects': []})
    tick()
    result = bundle.dispatch(name, {'action': 'info'})['last_result']
    assert result['status'] == 'failed' and result['message'] == 'Timed out waiting for fresh ' + missing


def test_reset_passes_valid_options_only(rig):
    engine, bridge, tick = rig
    bundle = sim.build_bundle(bridge.state)
    for args in ({'ball_pos': [.361, .35]}, {'ball_pos': [.325, .305]},
                 {'ball_pos': [.33, float('nan')]}, {'seed': True},
                 {'randomize': 1}, {'ball_pos': None}):
        assert bundle.dispatch('servo', {'action': 'reset', **args})['state'] == 'error'
    tick()
    assert engine.resets == 0
    options = {'randomize': True, 'seed': 42, 'ball_pos': [.195, .335]}
    assert bundle.dispatch('servo', {'action': 'reset', **options})['state'] == 'ready'
    assert engine.resets == 0
    tick()
    assert engine.reset_args == options and engine.ball == [.195, .335, .020]
    bundle.dispatch('servo', {'action': 'reset'})
    tick()
    assert engine.reset_args == {} and engine.ball == [.249, .405, .020]


def command(engine, observation, *, chunk=1, size=1, budget=3_000):
    return dict(schema="motus.control/1", execution_mode="sync_chunk", mode="joint_position",
                dof=8, source="policy", priority=50, session_id="run1", generation=1,
                chunk_id=chunk, seq=1, stamp_ms=engine.wall, ttl_ms=200,
                obs_stamp_ms=observation["stamp_ms"], obs_state=observation["values"],
                chunk=dict(index=0, size=size), chunk_deadline_ms=engine.wall + budget,
                values=[engine.q[0] + .01, *engine.q[1:], 0.])


@pytest.mark.parametrize('resume_before_tick', [False, True])
def test_pause_holds_and_cancels_active_generation(rig, resume_before_tick):
    engine, bridge, tick = rig
    bundle = sim.build_bundle(bridge.state)
    tick()
    cmd = command(engine, tick())
    assert bridge.submit(cmd).applied
    tick()
    assert engine.commands == [cmd['values']]
    bundle.dispatch('servo', {'action': 'pause'})
    assert bridge.submit(cmd).reason == 'FR3 simulation servo is paused'
    if resume_before_tick:
        bundle.dispatch('servo', {'action': 'resume'})
    assert not tick()['ready']
    assert engine.commands == [cmd['values'], None]
    ready = tick()
    receipt, = engine.history(sim.RECEIPT)
    assert receipt['status'] == 'aborted' and ready['holder'] is None
    if not resume_before_tick:
        assert not ready['ready']
        bundle.dispatch('servo', {'action': 'resume'})
    ready = tick()
    assert ready['ready'] and engine.commands == [cmd['values'], None]
    new_cmd = command(engine, ready, chunk=2)
    assert not bridge.submit(new_cmd).applied
    bundle.dispatch('servo', {'action': 'start', 'input_topic': '/policy/new'})
    tick()
    ready = tick()
    fresh = command(engine, ready, chunk=2) | {'generation': 2}
    assert bridge.submit(fresh, topic=sim.INPUT).reason == 'FR3 simulation command input changed'
    assert bridge.submit(fresh, topic='/policy/new').applied


def test_reset_on_tick_cancels_chunk_and_refreshes_scene_objects(rig):
    engine, bridge, tick = rig
    bundle = sim.build_bundle(bridge.state)
    tick()
    cmd = command(engine, tick())
    assert bridge.submit(cmd).applied
    tick()
    result = bundle.dispatch('servo', {'action': 'reset'})
    assert result['scene_objects']['pingpong_ball'] == [.4, .379, .020]
    assert engine.resets == 0 and not bridge.submit(cmd).applied
    assert not tick()['ready']
    assert engine.resets == 1 and engine.commands == [cmd['values']]
    assert not engine.history(sim.RECEIPT)
    assert tick()['ready']
    receipt, = engine.history(sim.RECEIPT)
    assert receipt['status'] == 'aborted'
    assert bundle.dispatch('servo', {'action': 'info'})['scene_objects']['pingpong_ball'] == [.249, .405, .020]
    assert not bridge.submit(command(engine, tick(), chunk=2)).applied


@pytest.mark.parametrize('outcome', ['reset', 'cancel_pick', 'invalid_frame', 'ipc_error'])
def test_live_reset_wakes_after_executor_tick(rig, monkeypatch, outcome):
    engine, bridge, tick = rig
    state = bridge.state
    state.loop_active = True
    tick()
    request = engine.request

    def read_or_reset(op, **args):
        if op == 'reset' and outcome == 'ipc_error':
            raise RuntimeError('reset IPC failed')
        result = request(op, **args)
        if op == 'read_obs' and outcome == 'invalid_frame':
            result['stamp_ns'] = None
        return result

    monkeypatch.setattr(engine, 'request', read_or_reset)
    if outcome == 'cancel_pick':
        state.pick_job = dict(id='pick', action='grab_to', closed=True, cancel=False,
                              deadline=time.monotonic() + 10, event=threading.Event())
    waiting = threading.Event()
    wait_for = state._reset_cond.wait_for

    def signal_waiting(*args, **kwargs):
        waiting.set()
        return wait_for(*args, **kwargs)

    monkeypatch.setattr(state._reset_cond, 'wait_for', signal_waiting)

    def execute_tick():
        assert waiting.wait(1)
        if outcome == 'ipc_error':
            with pytest.raises(RuntimeError, match='reset IPC failed'):
                tick()
        else:
            tick()

    worker = threading.Thread(target=execute_tick, daemon=True)
    worker.start()
    result = state.dispatch('reset', {'seed': 42, 'ball_pos': [.33, .35]})
    worker.join(1)
    assert not worker.is_alive()
    assert result['state'] == 'ready' and state.reset_done_seq == state.reset_seq == 1
    if outcome == 'reset':
        assert engine.reset_args['seed'] == 42
        assert result['scene_objects']['pingpong_ball'] == [.33, .35, .020]
    elif outcome == 'cancel_pick':
        assert engine.resets == 0 and engine.commands == [None]
        assert state.pick_result['status'] == 'cancelled'
        assert result['scene_objects']['pingpong_ball'] == [.4, .379, .020]


def test_live_reset_times_out_without_tick(monkeypatch):
    state = sim.ServoState()
    state.loop_active = True
    monkeypatch.setattr(state, 'RESET_WAIT_TIMEOUT_S', .05)
    assert state.dispatch('reset', {}) == {'state': 'error', 'message': 'FR3 simulation reset timed out'}


def test_full_descriptor_matches_servo_source_without_loading_hardware():
    root = Path(sim.__file__).resolve().parents[1] / "fr3"
    namespace = {"SYNC_SCHEMA": SYNC_SCHEMA, "math": __import__("math")}
    for filename, names in (("hardware.py", {"JOINT_LOWER", "JOINT_UPPER", "JOINT_MARGIN"}),
                            ("device.py", {"JOINT_NAMES"}),
                            ("servo.py", {"JOINT_NAMES", "LOWER", "UPPER", "HZ", "ARM_SPEED"})):
        tree = ast.parse((root / filename).read_text())
        statements = [node for node in tree.body if isinstance(node, ast.Assign) and
                      any(isinstance(child, ast.Name) and child.id in names
                          for target in node.targets for child in ast.walk(target))]
        if filename == "device.py":
            exec(compile(ast.Module(statements, type_ignores=[]), filename, "exec"), namespace)
            namespace["ARM_NAMES"] = namespace["JOINT_NAMES"]
        else:
            if filename == "servo.py":
                statements += [node for node in tree.body if isinstance(node, ast.FunctionDef)
                               and node.name == "build_descriptor"]
            exec(compile(ast.Module(statements, type_ignores=[]), filename, "exec"), namespace)
    assert sim.build_descriptor() == namespace["build_descriptor"]("fr3_sim", "servo")


def test_ready_and_both_cameras_share_capture_epoch_without_replay(rig):
    engine, bridge, tick = rig
    assert tick()["stationary"] is False
    ready = tick()
    assert ready["ready"] is True and ready["stationary"] is True and ready["holder"] is None
    state = engine.history(sim.STATE)[-1]
    assert ready["stamp_ms"] == state["stamp_ms"] == engine.wall
    assert state["sim_time_ns"] == 2_000_000_000
    for topic in sim.CAMERAS.values():
        assert engine.history(topic)[-1][0] == state["stamp_ns"] == engine.capture_stamp
    engine.stamp_ns = engine.capture_stamp
    assert tick() == ready
    engine.stamp_ns = None
    assert tick()["seq"] == ready["seq"] + 1
    metadata = sim.describe()
    assert [parse(info).id for info in metadata["camera_info"]] == [
        entry["camera_id"] for entry in metadata["camera_map"]]


def test_complete_two_step_chunk_releases_holder_without_sim_time_watchdog(rig):
    engine, bridge, tick = rig
    tick()
    first = command(engine, tick(), size=2)
    assert bridge.submit(first).applied
    held = tick()
    assert held["holder"] == "policy" and not held["ready"] and engine.commands == []
    assert bridge.submit(first).verdict is Verdict.DROPPED
    second = dict(first, seq=2, stamp_ms=engine.wall, chunk=dict(index=1, size=2),
                  values=[.02, *first["values"][1:]])
    assert bridge.submit(second).applied
    assert not tick()["stationary"]
    assert engine.commands == [first["values"]]
    engine.dq[0] = .1
    assert not tick()["stationary"]
    assert engine.commands == [first["values"], second["values"]]
    tick()
    assert not engine.history(sim.RECEIPT)
    engine.dq[0] = 0.
    assert not tick()["ready"]  # stationary, but still outside the final joint tolerance
    engine.goal_reached()
    done = tick()
    assert done["ready"] and done["stationary"] and done["holder"] is None
    assert engine.history(sim.RECEIPT)[-1]["status"] == "completed"
    assert bridge.submit(second).verdict is Verdict.DROPPED


@pytest.mark.parametrize('closing', [True, False])
def test_chunk_waits_for_gripper_transition_before_advancing(rig, monkeypatch, closing):
    engine, bridge, tick = rig
    engine.grasped = not closing
    width = 0. if engine.grasped else .08
    request = engine.request

    def measure(op, **args):
        result = request(op, **args)
        if op == 'read_obs':
            result['hand']['width'] = width
        return result

    monkeypatch.setattr(engine, 'request', measure)
    tick()
    first = command(engine, tick(), size=2)
    first['values'][-1] = float(closing)
    assert bridge.submit(first).applied
    tick()
    second = dict(first, seq=2, stamp_ms=engine.wall, chunk=dict(index=1, size=2),
                  values=[.02, *first['values'][1:]])
    assert bridge.submit(second).applied
    tick()
    tick()
    assert bridge.hand_wait and engine.commands == [first['values']]
    engine.grasped = closing
    width = .04 if closing else .08
    engine.q[:] = first['values'][:7]
    tick()  # the width changed during this sample
    engine.dq[0] = .1
    tick()  # the width is steady but the arm is still moving
    assert engine.commands == [first['values']]
    engine.dq[0] = 0.
    tick()
    assert engine.commands == [first['values'], second['values']]
    assert not bridge.hand_wait and not engine.history(sim.RECEIPT)


@pytest.mark.parametrize("failure", ["deadline", "watchdog", "bounds", "dispatch_drift"])
def test_fault_holds_then_releases_lease_only_after_fresh_stationary_proof(rig, failure):
    engine, bridge, tick = rig
    tick()
    first = command(engine, tick(), size=1 if failure == "dispatch_drift" else 2,
                    budget=90 if failure == "deadline" else 3_000)
    assert bridge.submit(first).applied
    if failure == "deadline":
        tick(90)
    elif failure == "watchdog":
        engine.advance(499)
        duplicate = dict(first, stamp_ms=engine.wall)
        assert bridge.submit(duplicate).verdict is Verdict.DROPPED
        tick(1)
    elif failure == "bounds":
        engine.advance(72)
        step = dict(first, seq=2, stamp_ms=engine.wall, chunk=dict(index=1, size=2),
                    values=[3., *first["values"][1:]])
        assert bridge.submit(step).verdict is Verdict.REJECTED
        tick()
    else:
        engine.q[0] += .04
        tick()
        tick()
    assert engine.commands == [None]
    assert not engine.history(sim.RECEIPT)
    ready = tick()
    receipt, = engine.history(sim.RECEIPT)
    assert receipt["status"] == "aborted" and receipt["stationary"] and receipt["reason"]
    assert ready["holder"] is None and ready["ready"]
    next_chunk = command(engine, ready, chunk=2) | {"seq": 3}
    if failure == "dispatch_drift":
        assert bridge.submit(next_chunk).verdict is Verdict.DROPPED  # explicit epoch invalidation
    assert bridge.submit(next_chunk | {"generation": 2}).applied


def test_first_step_drift_and_non_sync_never_create_receipt_or_apply(rig):
    engine, bridge, tick = rig
    stale = tick()
    ready = tick()
    assert bridge.submit(command(engine, ready) | {"execution_mode": "continuous"}).verdict is Verdict.REJECTED
    engine.q[0] += .04
    tick()
    assert bridge.submit(command(engine, stale)).verdict is Verdict.DROPPED
    assert engine.commands == [] and engine.history(sim.RECEIPT) == []


def test_cross_process_bridge_completes_with_measured_joints_and_both_jpegs(scene):
    from franka.fr3_sim.ipc import Client

    image = pytest.importorskip("PIL.Image")
    # Horizontal hinge axes give gravity a lever arm; dry friction is on the arm joints.
    scene.write_text(scene.read_text().replace('gravity="0 0 0"', 'gravity="0 0 -9.81"')
                     .replace('<joint name="fr3_joint', '<joint axis="0 1 0" frictionloss=".01" name="fr3_joint')
                     .replace('</worldbody>', '<body name="prop" pos="3 0 2"><freejoint/>'
                              '<geom size=".02" mass=".1"/></body></worldbody>')
                     .replace('-.78 0 0"', '-.78 0 0 3 0 2 1 0 0 0"'))
    from franka.fr3_sim.engine import _load_model
    import mujoco

    model = _load_model(mujoco, scene, 'top', 'wrist', 32, 24)
    assert model.body_gravcomp[model.body('hand_hand').id] == 1
    assert model.body_gravcomp[model.body('prop').id] == 0
    frames = {}
    receipts = []

    def publish(topic, payload):
        frames[topic] = payload
        if topic == sim.RECEIPT:
            receipts.append(payload)

    with tempfile.TemporaryDirectory(prefix="fr3-bridge-", dir="/tmp") as root:
        path = Path(root) / "engine.sock"
        proc = multiprocessing.get_context("spawn").Process(target=_engine_server, args=(path, scene))
        proc.start()
        client = None
        try:
            startup = time.monotonic() + 5
            while True:
                try:
                    client = Client(path, timeout=2)
                    break
                except (FileNotFoundError, ConnectionRefusedError):
                    if not proc.is_alive() or time.monotonic() >= startup:
                        raise
                    time.sleep(.01)  # startup only; requests are never retried

            steady = 10_000
            bridge = sim.SimBridge(client, publish, clock_mode="stepped", steps_per_tick=100,
                                   clock=lambda: steady)
            for _ in range(20):
                bridge.tick()
                if frames.get(sim.READY, {}).get("ready"):
                    break
                time.sleep(.002)  # capture timestamp must advance at millisecond precision
            ready = frames[sim.READY]
            assert ready["ready"] and ready["stationary"]
            initial = ready["values"]
            sample = SimpleNamespace(q=initial[:7], wall=bridge.wall_clock())
            first = command(sample, ready, size=2)
            assert bridge.submit(first).applied
            steady += 72  # nominal command interval, independent of model time
            goal = [initial[0] + .02, *initial[1:]]
            second = first | {"seq": 2, "stamp_ms": bridge.wall_clock(),
                              "chunk": {"index": 1, "size": 2}, "values": goal}
            assert bridge.submit(second).applied
            for _ in range(60):
                steady += 72
                time.sleep(.002)
                bridge.tick()
                if receipts:
                    break
            receipt, = receipts
            assert receipt["status"] == "completed" and receipt["stationary"]
            final = frames[sim.STATE]
            assert final["values"] == pytest.approx(goal, abs=.002)
            assert final["values"][0] - initial[0] > .015  # observed physics, not setpoint echo
            assert receipt["stamp_ms"] == final["stamp_ms"]
            assert final["sim_time_ns"] > 500_000_000 and frames[sim.READY]["holder"] is None
            for camera, value in (("top", 35), ("wrist", 215)):
                stamp, jpeg = frames[sim.CAMERAS[camera]]
                assert stamp == final["stamp_ns"]
                decoded = image.open(BytesIO(jpeg))
                assert decoded.format == "JPEG" and decoded.size == (32, 24)
                assert decoded.getpixel((0, 0)) == (value,) * 3
            client.request("close")
            proc.join(5)
            assert proc.exitcode == 0
        finally:
            if client is not None:
                client.close()
            if proc.is_alive():
                proc.terminate()
                proc.join(5)


def test_deadband_command_completes_after_holding_a_partial_grasp(scene):
    from franka.fr3_sim.engine import Engine

    pytest.importorskip('PIL.Image')
    wall = 1_700_000_000_000
    engine = Engine(scene, width=32, height=24, renderer_factory=FixtureRenderer,
                    now_epoch_ns=lambda: wall * 1_000_000)
    frames = {}

    def tick():
        nonlocal wall
        wall += 72
        bridge.tick()

    try:
        bridge = sim.SimBridge(SimpleNamespace(request=engine.handle), frames.__setitem__,
                               clock_mode='stepped', steps_per_tick=100,
                               clock=lambda: wall, wall_clock=lambda: wall)
        q = engine.read_obs()['q']
        engine.apply_action([*q, 1.])
        # Interrupt at a measured 60 mm opening, before the grasp-on threshold.
        engine.data.qpos[engine.finger_qpos] = .03
        engine.apply_action(None)
        for _ in range(3):
            tick()
        ready = frames[sim.READY]
        assert ready['ready'] and ready['values'][7] == pytest.approx(.25)
        move = command(SimpleNamespace(q=q, wall=wall), ready) | {'values': [*q, .25]}
        assert bridge.submit(move).applied
        for _ in range(40):
            tick()
            if sim.RECEIPT in frames:
                break
        assert frames[sim.RECEIPT]['status'] == 'completed'
        assert frames[sim.STATE]['values'][7] == pytest.approx(0., abs=.0125)
    finally:
        engine.close()
