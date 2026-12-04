"""Local IPC and actual MuJoCo physics; no GPU or robot required."""
import base64
from io import BytesIO
from ctypes import c_void_p
import multiprocessing
from pathlib import Path
import socket
import sys
import tempfile
import threading
import time
import zlib
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from common import logsafe
from franka.fr3_sim.engine import ARM, LOWER, UPPER, Engine, _nvidia_renderer, main
from franka.fr3_sim.ipc import Client, SLOTS, STRIDE, serve


@pytest.fixture
def scene(tmp_path):
    pytest.importorskip('mujoco')
    path = tmp_path / 'scene.xml'
    arms = ''.join(
        f'<body pos="0 0 .1"><joint name="{j}" range="{lo} {hi}"/>'
        '<geom size=".02" mass=".2"/>' for j, lo, hi in zip(ARM, LOWER, UPPER))
    fingers = ''.join(
        f'<body pos="0 {offset} 0"><joint name="hand_finger_joint{i}" '
        f'type="slide" axis="0 {axis} 0" range="0 .04"/><geom size=".01" mass=".02"/></body>'
        for i, offset, axis in ((1, '.02', '1'), (2, '-.02', '-1')))
    motors = ''.join(f'<position joint="{j}" kp="100" kv="10"/>' for j in ARM)
    path.write_text(f'''<mujoco>
      <compiler angle="radian"/>
      <option gravity="0 0 0" integrator="implicitfast" timestep=".002"/>
      <default><joint damping="1" armature=".01"/></default>
      <worldbody><camera name="top" pos="0 0 2"/>
        {arms}<body name="hand_hand">{fingers}</body>{'</body>' * 7}
      </worldbody>
      <tendon><fixed name="fingers"><joint joint="hand_finger_joint1" coef=".5"/>
        <joint joint="hand_finger_joint2" coef=".5"/></fixed></tendon>
      <equality><joint joint1="hand_finger_joint1" joint2="hand_finger_joint2"/></equality>
      <actuator>{motors}<general name="hand_actuator8" tendon="fingers" ctrlrange="0 255"
        gainprm=".01568627450980392" biasprm="0 -100 -2" biastype="affine"/></actuator>
      <keyframe><key name="home" qpos="0 0 0 -1.57 0 1.57 -.78 0 0"/></keyframe>
    </mujoco>''')
    return path


class FixtureRenderer:
    def __init__(self, mj, model, width, height):
        self.shape = (height, width, 3)
        self.depth = False

    def enable_depth_rendering(self):
        self.depth = True

    def disable_depth_rendering(self):
        self.depth = False

    def update_scene(self, data, camera):
        self.color = 35 if camera == 'top' else 215

    def render(self):
        import numpy as np
        if self.depth:
            return np.full(self.shape[:2], .4, dtype=np.float32)
        return np.full(self.shape, self.color, dtype=np.uint8)

    def close(self):
        pass


def _engine_server(path, scene):
    serve(path, Engine(scene, width=32, height=24, renderer_factory=FixtureRenderer))


def test_no_egl_rejects_before_engine_or_socket(monkeypatch):
    monkeypatch.delenv('MUJOCO_GL', raising=False)
    with pytest.raises(RuntimeError, match='requires MUJOCO_GL=egl and NVIDIA EGL'):
        Engine('does-not-exist.xml')


def test_wrist_capture_and_plan_coordinates(scene, monkeypatch):
    import numpy as np

    engine = Engine(scene, width=32, height=24, renderer_factory=FixtureRenderer)
    engine.set_clock_mode('stepped')
    obs = engine.capture_observation()
    assert len(obs['observation_id']) == 32 and (obs['width'], obs['height']) == (32, 24)
    assert not engine.renderer.depth and 'depth' not in obs and 'objects' not in obs
    assert obs['fovy'] == 43.42
    engine._observation.update(cam_pos=np.array([0., 0., .4]), cam_mat=np.eye(3))
    calls = []

    def solve(data, point, rotation):
        assert data is not engine.data
        calls.append((point.copy(), rotation.copy()))
        return .0003, .001

    monkeypatch.setattr(engine, '_solve_pinch', solve)
    args = dict(start_xy=[0., 0.], observation_id=obs['observation_id'])
    plan = engine.plan_pick_place(mode='grab_to', target_xy=[.25, 0.], **args)
    assert plan['pick_xyz'][2] == .020 and plan['place_xyz'][2] == .075
    assert list(plan['waypoints']) == ['pre_grasp', 'grasp', 'lift', 'pre_place', 'place', 'retreat']
    assert plan['max_ik_err_mm'] == .3 and len(calls) == 6
    plan = engine.plan_pick_place(mode='grab_by', delta_xy_mm=[50, -20], **args)
    assert np.subtract(plan['place_xyz'][:2], plan['pick_xyz'][:2]) == pytest.approx([.05, .02])
    for invalid in ({'start_xy': [True, 0]}, {'observation_id': 'stale'}, {'rotation_deg': 181},
                    {'delta_xy_mm': [501, 0]}):
        with pytest.raises(ValueError):
            engine.plan_pick_place(**(dict(mode='grab_by', delta_xy_mm=[0, 0], **args) | invalid))
    engine._observation['depth'][:] = np.nan
    transmitted = engine.read_obs()['images']['wrist_depth']
    assert np.all(np.frombuffer(zlib.decompress(transmitted), dtype='<u2') == 400)
    assert engine.plan_pick_place(mode='grab_to', target_xy=[0, 0], **args,
                                  depth_zlib_b64=base64.b64encode(transmitted).decode())['pick_xyz'][2] == .020
    for invalid in ('not/base64!', base64.b64encode(zlib.compress(b'\0' * 3000)).decode()):
        with pytest.raises(ValueError, match='depth'):
            engine.plan_pick_place(mode='grab_to', target_xy=[0, 0], **args, depth_zlib_b64=invalid)
    with pytest.raises(ValueError, match='Insufficient'):
        engine.plan_pick_place(mode='grab_to', target_xy=[0, 0], **args)
    engine.reset()
    with pytest.raises(ValueError, match='observation'):
        engine.plan_pick_place(mode='grab_to', target_xy=[0, 0], **args)
    engine.close()


def test_engine_main_installs_logsafe_before_argparse(monkeypatch, capsys):
    install = Mock(side_effect=lambda **_: assert_no_output())

    def assert_no_output():
        assert capsys.readouterr() == ('', '')

    monkeypatch.setattr(logsafe, 'install', install)
    monkeypatch.setattr(sys, 'argv', ['engine', '--help'])
    with pytest.raises(SystemExit) as exit_info:
        main()
    assert exit_info.value.code == 0
    install.assert_called_once_with(check_fd=False)


@pytest.mark.parametrize('current, name, error', [
    (12, b'NVIDIA Tegra', 'context is not current'),
    (11, None, 'hardware GL renderer'),
    *((11, f'NVIDIA {software}'.encode(), 'hardware GL renderer') for software in (
        'llvmpipe', 'softpipe', 'swrast', 'SwiftShader', 'software', 'lavapipe')),
    (11, b'NVIDIA Tegra', None),
])
def test_renderer_rejects_wrong_context_and_software(monkeypatch, current, name, error):
    context = Mock(_context=c_void_p(11))
    renderer = Mock(_gl_context=context)
    monkeypatch.setitem(sys.modules, 'mujoco.egl', SimpleNamespace(GLContext=type(context)))
    monkeypatch.setitem(sys.modules, 'OpenGL', SimpleNamespace(
        EGL=SimpleNamespace(EGL_VENDOR=1, eglGetCurrentContext=lambda: c_void_p(current),
                            eglGetCurrentDisplay=lambda: None, eglQueryString=lambda *_: b'NVIDIA'),
        GL=SimpleNamespace(GL_VENDOR=1, GL_RENDERER=2,
                           glGetString=lambda field: b'NVIDIA' if field == 1 else name),
    ))
    mj = SimpleNamespace(Renderer=lambda *args, **kwargs: renderer)
    if error:
        with pytest.raises(RuntimeError, match=error):
            _nvidia_renderer(mj, None, 32, 24)
        renderer.close.assert_called_once_with()
    else:
        assert _nvidia_renderer(mj, None, 32, 24) is renderer
        renderer.close.assert_not_called()


def test_actual_hand_hysteresis_arm_bounds_and_dual_jpeg(scene):
    Image = pytest.importorskip('PIL.Image')
    e = Engine(scene, width=32, height=24, renderer_factory=FixtureRenderer,
               now_epoch_ns=lambda: 1_800_000_000_000_000_000)
    try:
        e.set_clock_mode('stepped')
        start = e.read_obs()
        assert e.model.camera('top').pos.tolist() == [0, 0, 2]  # preserve authored camera
        assert e.model.camera('wrist').bodyid[0] == e.model.body('hand_hand').id
        assert e.model.camera('wrist').pos == pytest.approx((.06264, -.00702, .03804))
        assert 'objects' not in start
        assert start['hand']['width'] == .08
        for label, pixel in (('top', 35), ('wrist', 215)):
            image = Image.open(BytesIO(start['images'][label]))
            assert image.format == 'JPEG' and image.size == (32, 24)
            assert image.getpixel((0, 0)) == (pixel,) * 3
        q = start['q']
        target = [q[0] + .15, *q[1:]]
        with pytest.raises(ValueError, match='within limits'):
            e.apply_action([UPPER[0] + .01, *q[1:], 0.])
        for closure, expected in ((.34, False), (.35, True), (.16, True), (.15, False)):
            previous = e.read_obs()
            e.apply_action([*target, closure])
            assert e.read_obs()['q'] == previous['q']  # setpoints must not teleport positions
            e.step(500)
            obs = e.read_obs()
            assert obs['q'][0] == pytest.approx(target[0], abs=.015)
            assert obs['hand']['is_grasped'] is expected
            assert obs['hand']['width'] == pytest.approx(0. if expected else .08, abs=.001)
            assert obs['hand']['closure'] == pytest.approx(1. - obs['hand']['width'] / .08)
            assert obs['sim_time_ns'] - previous['sim_time_ns'] == 1_000_000_000
        e.reset()
        reset = e.read_obs()
        assert reset['sim_time_ns'] == 0 < obs['sim_time_ns']
        assert reset['stamp_ns'] > obs['stamp_ns'] > start['stamp_ns']
    finally:
        e.close()


def test_scene_objects_report_world_positions_and_reset(scene):
    pytest.importorskip('PIL.Image')
    text = scene.read_text().replace('</worldbody>', '''
      <body name="pingpong_ball" pos=".249 .405 .020"><freejoint name="pingpong_ball_joint"/>
        <geom size=".020" mass=".005"/></body>
      <body name="cardboard_box" pos=".325 .215 0"><geom size=".02"/></body>
      </worldbody>''').replace('-.78 0 0"', '-.78 0 0 .249 .405 .020 1 0 0 0"')
    scene.write_text(text)
    engine = Engine(scene, width=32, height=24, renderer_factory=FixtureRenderer)
    try:
        engine.set_clock_mode('stepped')
        start = engine.read_obs()['objects']
        assert start['pingpong_ball'] == pytest.approx((.249, .405, .020))
        assert start['cardboard_box'] == pytest.approx((.325, .215, 0))
        engine.data.qpos[9] += .1
        assert engine.read_obs()['objects']['pingpong_ball'][0] == pytest.approx(.349)
        sample = engine.reset(randomize=True, seed=42)['objects']['pingpong_ball']
        assert sample == engine.reset(randomize=True, seed=42)['objects']['pingpong_ball']
        assert sample != engine.reset(randomize=True, seed=43)['objects']['pingpong_ball']
        assert .195 <= sample[0] <= .305 and .320 <= sample[1] <= .460 and sample[2] == .020
        assert engine.reset(ball_pos=[.33, .35])['objects']['pingpong_ball'] == [.33, .35, .020]
        assert engine.reset()['objects'] == start
        assert engine.read_obs()['objects'] == start
    finally:
        engine.close()


def test_cross_process_round_trip_and_ring_wrap(scene):
    pytest.importorskip('PIL.Image')
    with tempfile.TemporaryDirectory(prefix='fr3-ipc-', dir='/tmp') as root:
        path = Path(root) / 'engine.sock'
        proc = multiprocessing.get_context('spawn').Process(target=_engine_server, args=(path, scene))
        proc.start()
        try:
            deadline = time.monotonic() + 5
            while True:
                try:
                    client = Client(path, timeout=2)
                    break
                except (FileNotFoundError, ConnectionRefusedError):
                    # Wait for startup only; no in-flight operation can be replayed.
                    if not proc.is_alive() or time.monotonic() >= deadline:
                        raise
                    time.sleep(.01)
            try:
                assert client.request('reset')['sim_time_ns'] == 0
                assert client.request('set_clock_mode', mode='stepped')['timestep_ns'] == 2_000_000
                start = client.request('read_obs')
                observations = [start]
                for index in range(1, SLOTS + 4):
                    q_target = [start['q'][0] + (.12 if index % 2 else -.12), *start['q'][1:]]
                    assert client.request('apply_action', action=[*q_target, 0.])['applied'] is True
                    assert client.request('step', steps=500)['sim_time_ns'] == index * 1_000_000_000
                    obs = client.request('read_obs')
                    assert obs['q'] == pytest.approx(q_target, abs=.015)
                    observations.append(obs)
                    assert set(obs['images']) == {'top', 'wrist', 'wrist_depth'}
                    for name, ring in client._rings.items():
                        offset = ((index + 1) % SLOTS) * STRIDE
                        header = ring[offset:offset + 16]
                        assert int.from_bytes(header[0:4], 'little') == index + 1
                        assert int.from_bytes(header[4:12], 'little') == obs['stamp_ns']
                        assert int.from_bytes(header[12:16], 'little') == len(obs['images'][name])
                assert all(a['stamp_ns'] < b['stamp_ns'] for a, b in zip(observations, observations[1:]))
                assert observations[0]['images'] == observations[-1]['images']
                client.request('close')
            finally:
                client.close()
            proc.join(5)
            assert proc.exitcode == 0
            assert not list(path.parent.iterdir())
        finally:
            if proc.is_alive():
                proc.terminate()
                proc.join(5)


def test_timeout_closes_socket_without_replaying_request():
    entered, resume = threading.Event(), threading.Event()
    ops = []

    class BlockedEngine:
        def handle(self, op, **args):
            ops.append(op)
            if op == 'apply_action':
                entered.set()
                assert resume.wait(2)
            return {}

    with tempfile.TemporaryDirectory(prefix='fr3-ipc-', dir='/tmp') as root:
        path = Path(root) / 'engine.sock'
        worker = threading.Thread(target=serve, args=(path, BlockedEngine()), daemon=True)
        worker.start()
        deadline = time.monotonic() + 2
        try:
            while True:
                try:
                    client = Client(path, timeout=.2)
                    break
                except (FileNotFoundError, ConnectionRefusedError):
                    if time.monotonic() >= deadline:
                        raise
                    time.sleep(.01)
            with pytest.raises(socket.timeout):
                client.request('apply_action', action=None)
            assert entered.is_set()
            with pytest.raises(ConnectionError, match='closed'):
                client.request('apply_action', action=None)
        finally:
            resume.set()
            worker.join(3)
        assert not worker.is_alive()
        assert ops == ['apply_action', 'close']
        assert not list(path.parent.iterdir())
