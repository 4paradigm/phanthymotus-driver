import math
from pathlib import Path
from contextlib import contextmanager
import sys
import threading
import types
from types import SimpleNamespace

import pytest

from agilex.piper.completion import ActionCompletions
from agilex.piper.motion_planner import MoveItBackend, PiperMotionPlanner, planner_settings, rpy_quaternion


ROOT = Path(__file__).parents[1]


def config(**overrides):
    planner = {
        'enabled': True,
        'groups': {'left': 'arm_left', 'right': 'arm_right'},
        'joint_names': {
            'left': [f'left_joint{i}' for i in range(1, 7)],
            'right': [f'right_joint{i}' for i in range(1, 7)],
        },
        'end_effector_links': {'left': 'left_link6', 'right': 'right_link6'},
    }
    planner.update(overrides)
    return {'motion_planner': planner}


class FakeBackend:
    instances = []

    def __init__(self, ros2, settings):
        self.ros2, self.settings = ros2, settings
        self.calls = []
        self.closed = False
        self.__class__.instances.append(self)

    def run(self, side, pose, speed):
        self.calls.append(('run', side, pose, speed))
        return {'state': 'completed', 'trajectory_points': 4}

    def reset(self, side, speed):
        self.calls.append(('reset', side, speed))
        return {'state': 'completed', 'trajectory_points': 3}

    def stop(self):
        self.calls.append(('stop',))
        return {'state': 'stopping', 'operation_stopping': True}

    def close(self):
        self.closed = True


class FakeRuntime:
    def __init__(self, settings, motion_allowed=True):
        self.config = settings
        self.motion_allowed = motion_allowed
        self.gate = threading.Lock()
        self.cancel = threading.Event()
        self.worker_context = threading.local()
        self.last_actions = {}
        self.completions = ActionCompletions(self)

    @contextmanager
    def operation(self, name, action):
        if not self.gate.acquire(blocking=False):
            raise RuntimeError('机械臂正在执行操作')
        try:
            yield
        finally:
            self.gate.release()

    def require_motion_permission(self):
        if not self.motion_allowed:
            raise RuntimeError('运动权限未开启')

    def acp_complete(self, action_id, status, result, name):
        return {'ok': True, 'action_id': action_id, 'state': 'received'}


def plugin(settings=None, *, motion_allowed=True, backend_factory=FakeBackend):
    FakeBackend.instances.clear()
    runtime = FakeRuntime(settings or config(), motion_allowed=motion_allowed)
    return PiperMotionPlanner(runtime, ros2=object(), backend_factory=backend_factory)


def test_rpy_quaternion_is_normalized_and_uses_degrees():
    quaternion = rpy_quaternion(0, 0, 90)
    assert quaternion == pytest.approx((0, 0, math.sqrt(.5), math.sqrt(.5)))
    assert sum(value * value for value in quaternion) == pytest.approx(1)


def test_settings_require_literal_enable_and_six_reset_joints():
    with pytest.raises(ValueError, match='布尔值'):
        planner_settings(config(enabled='false'))
    with pytest.raises(ValueError, match='六个'):
        planner_settings(config(joint_names={'left': ['joint1']}))
    with pytest.raises(ValueError, match='末端 link'):
        planner_settings(config(end_effector_links={'left': 'left_link6'}))
    with pytest.raises(ValueError, match='重复'):
        planner_settings(config(groups={'left': 'arm'}, joint_names={'left': ['joint1', ' joint1 ', 'j3', 'j4', 'j5', 'j6']}))
    assert planner_settings(config())['groups'] == {'left': 'arm_left', 'right': 'arm_right'}


@pytest.mark.parametrize('key, value', [('base_frame', None), ('action_name', False)])
def test_invalid_ros_names_are_not_coerced_to_strings(key, value):
    with pytest.raises(ValueError, match=key):
        planner_settings(config(**{key: value}))


def test_schema_exposes_requested_inputs_and_motion_safety_metadata():
    definition = plugin().get_tools()[0]
    schema = definition['inputSchema']
    assert definition['name'] == 'motion_planner'
    assert schema['properties']['action']['enum'] == ['run', 'reset', 'stop', 'start', 'info', 'stop_motion']
    assert schema['properties']['arm_side']['enum'] == ['left', 'right']
    assert schema['properties']['speed_percent']['minimum'] == 0
    assert schema['properties']['speed_percent']['maximum'] == 100
    assert schema['x-resource'] == 'arm'
    assert schema['x-manual-execution'] is True
    assert schema['x-completion']['actions'] == ['run', 'reset']
    assert schema['x-completion']['timeout'] == 75
    for hook in ('on_interrupt_motion', 'on_interrupt_all'):
        assert schema['x-hooks'][hook] == {'action': 'stop_motion'}


def test_run_passes_base_pose_and_speed_to_moveit_backend():
    planner = plugin()
    result = planner.dispatch('run', {
        '_tool_name': 'motion_planner', 'motion_confirmation': 'confirm_run', 'arm_side': 'right',
        'x': .3, 'y': -.1, 'z': .4, 'roll': 10, 'pitch': 20, 'yaw': 30,
        'speed_percent': 0,
    })
    backend = FakeBackend.instances[0]
    assert backend.calls == [('run', 'right', (.3, -.1, .4, 10., 20., 30.), 0)]
    assert result == {'state': 'completed', 'trajectory_points': 4, 'action': 'run',
                      'arm_side': 'right', 'speed_percent': 0}


def test_reset_ignores_pose_fields_and_stop_cancels_moveit_goal():
    planner = plugin()
    reset = planner.dispatch('reset', {'motion_confirmation': 'confirm_reset', 'arm_side': 'left', 'speed_percent': 25,
                                       'x': 999, 'roll': 999})
    assert reset['action'] == 'reset'
    assert FakeBackend.instances[0].calls == [('reset', 'left', 25)]
    assert planner.dispatch('stop', {})['operation_stopping'] is True
    assert FakeBackend.instances[0].calls[-1] == ('stop',)


def test_unconfigured_side_and_invalid_values_fail_before_backend_creation():
    planner = plugin(config(groups={'left': 'arm'}, joint_names={'left': [f'joint{i}' for i in range(6)]}))
    with pytest.raises(ValueError, match='未绑定'):
        planner.dispatch('run', {'arm_side': 'right', 'x': 0, 'y': 0, 'z': 0,
                                 'roll': 0, 'pitch': 0, 'yaw': 0, 'speed_percent': 10})
    with pytest.raises(ValueError, match='0–100'):
        planner.dispatch('reset', {'motion_confirmation': 'confirm_reset', 'arm_side': 'left', 'speed_percent': 10.0})
    with pytest.raises(ValueError, match='有限数字'):
        planner.dispatch('run', {'arm_side': 'left', 'x': float('nan'), 'y': 0, 'z': 0,
                                 'roll': 0, 'pitch': 0, 'yaw': 0, 'speed_percent': 10})
    with pytest.raises(ValueError, match='180'):
        planner.dispatch('run', dict(arm_side='left', x=0, y=0, z=0, roll=181, pitch=0, yaw=0, speed_percent=5))
    assert FakeBackend.instances == []


def test_disabled_card_is_visible_but_never_connects_or_moves():
    planner = plugin({'motion_planner': {'enabled': False}})
    assert planner.info()['state'] == 'disabled'
    with pytest.raises(RuntimeError, match='未启用'):
        planner.dispatch('reset', {'motion_confirmation': 'confirm_reset', 'arm_side': 'left', 'speed_percent': 10})
    assert FakeBackend.instances == []


def test_motion_gate_is_checked_before_backend_creation():
    planner = plugin(motion_allowed=False)
    with pytest.raises(RuntimeError, match='运动权限未开启'):
        planner.dispatch('reset', {'motion_confirmation': 'confirm_reset', 'arm_side': 'left', 'speed_percent': 10})
    assert FakeBackend.instances == []


def test_shared_runtime_operation_rejects_concurrent_controller():
    planner = plugin()
    assert planner.runtime.gate.acquire(blocking=False)
    try:
        with pytest.raises(RuntimeError, match='机械臂正在执行操作'):
            planner.dispatch('reset', {'motion_confirmation': 'confirm_reset', 'arm_side': 'left', 'speed_percent': 10})
    finally:
        planner.runtime.gate.release()
    assert FakeBackend.instances == []


def test_long_move_returns_action_id_and_publishes_completion():
    entered, release = threading.Event(), threading.Event()

    class BlockingBackend(FakeBackend):
        def reset(self, side, speed):
            entered.set()
            assert release.wait(2)
            return super().reset(side, speed)

    planner = plugin(backend_factory=BlockingBackend)
    accepted = planner.dispatch('reset', {'motion_confirmation': 'confirm_reset', 'arm_side': 'left', 'speed_percent': 10})
    assert accepted['state'] == 'running'
    assert accepted['action_id'].startswith('motion_planner_')
    assert entered.wait(1)
    assert planner.runtime.gate.locked()
    assert planner.info()['busy']
    with pytest.raises(RuntimeError, match='正在规划或执行'):
        planner.dispatch('reset', {'arm_side': 'left', 'speed_percent': 10})
    release.set()
    planner.runtime.completions.wait()
    completed = planner.runtime.last_actions['motion_planner']
    assert completed['action_id'] == accepted['action_id']
    assert completed['status'] == 'completed'
    assert completed['result']['action'] == 'reset'


class Future:
    def cancelled(self):
        return False

    def exception(self):
        return None

    def __init__(self, result=None, ready=True):
        self.value = result
        self.ready = threading.Event()
        if ready:
            self.ready.set()

    def done(self):
        return self.ready.is_set()

    def result(self):
        return self.value


def bare_backend(client):
    backend = MoveItBackend.__new__(MoveItBackend)
    backend.settings = {'execution_timeout': .05}
    backend.client = client
    backend._lock = threading.RLock()
    backend._inflight = False
    backend._cancel_requested = False
    backend._unsafe = False
    backend._closed = False
    return backend


def fake_action_msgs(monkeypatch):
    package = types.ModuleType('action_msgs')
    message = types.ModuleType('action_msgs.msg')
    message.GoalStatus = SimpleNamespace(STATUS_SUCCEEDED=4, STATUS_CANCELED=5, STATUS_ABORTED=6)
    package.msg = message
    monkeypatch.setitem(sys.modules, 'action_msgs', package)
    monkeypatch.setitem(sys.modules, 'action_msgs.msg', message)


def test_stop_before_goal_acceptance_is_remembered_and_cancels_goal(monkeypatch):
    fake_action_msgs(monkeypatch)
    terminal = Future(SimpleNamespace(status=5, result=None), ready=False)

    class Handle:
        accepted = True
        cancelled = False

        def get_result_async(self):
            return terminal

        def cancel_goal_async(self):
            self.cancelled = True
            terminal.value = SimpleNamespace(status=5, result=None)
            terminal.ready.set()
            return Future(SimpleNamespace(goals_canceling=[self]))

    handle = Handle()
    sent = Future(handle, ready=False)

    submitted = threading.Event()

    class Client:
        def wait_for_server(self, timeout_sec):
            return True

        def send_goal_async(self, goal):
            submitted.set()
            return sent

    backend = bare_backend(Client())
    errors = []
    worker = threading.Thread(target=lambda: _capture_error(errors, backend._execute, object()))
    worker.start()
    assert submitted.wait(1)
    assert backend.stop() == {'state': 'stopping', 'operation_stopping': True}
    sent.ready.set()
    worker.join(1)
    assert handle.cancelled is True
    assert errors and '停止请求取消' in str(errors[0])


def _capture_error(errors, call, *args):
    try:
        call(*args)
    except BaseException as error:
        errors.append(error)


def test_timeout_keeps_operation_inflight_until_cancel_reaches_terminal(monkeypatch):
    fake_action_msgs(monkeypatch)
    terminal = Future(ready=False)

    class Handle:
        accepted = True

        def get_result_async(self):
            return terminal

        def cancel_goal_async(self):
            return Future(SimpleNamespace(goals_canceling=[self]))

    handle = Handle()

    class Client:
        def wait_for_server(self, timeout_sec):
            return True

        def send_goal_async(self, goal):
            return Future(handle)

    backend = bare_backend(Client())
    backend.settings['execution_timeout'] = .01
    errors = []
    worker = threading.Thread(target=lambda: _capture_error(errors, backend._execute, object()))
    worker.start()
    threading.Event().wait(.05)
    assert worker.is_alive()
    assert backend._inflight is True
    terminal.value = SimpleNamespace(status=5, result=None)
    terminal.ready.set()
    worker.join(1)
    assert not worker.is_alive()
    assert errors and isinstance(errors[0], TimeoutError)
    assert backend._inflight is False


@pytest.mark.parametrize('stage', ['accept', 'cancel'])
def test_lost_external_response_blocks_other_controllers_without_hanging(monkeypatch, stage):
    from concurrent.futures import Future as Pending
    from agilex.piper.unified_control import UnifiedControlPlugin

    fake_action_msgs(monkeypatch)
    runtime = UnifiedControlPlugin(config())
    runtime.motion_enabled = True
    cancelled = threading.Event()
    terminal, accepted = Pending(), Pending()
    handle = SimpleNamespace(accepted=True, get_result_async=lambda: terminal,
                             cancel_goal_async=lambda: cancelled.set() or Future(SimpleNamespace(goals_canceling=[1])))
    if stage == 'cancel':
        accepted.set_result(handle)
    backend = bare_backend(SimpleNamespace(wait_for_server=lambda **kw: True, send_goal_async=lambda goal: accepted))
    backend.settings['execution_timeout'] = 0
    backend.reset = lambda *args: backend._execute(object())
    def wait(future, timeout):
        if not future.done():
            raise TimeoutError
        return future.result()
    backend._wait = wait
    backend.close = lambda: None
    planner = PiperMotionPlanner(runtime, object(), lambda *_: backend)
    try:
        with pytest.raises(RuntimeError, match='未确认'):
            planner.dispatch('reset', {'arm_side': 'left', 'speed_percent': 10})
        assert not runtime.gate.locked()
        assert planner.info()['state'] == 'disabled'
        with pytest.raises(RuntimeError, match='未确认'):
            with runtime.operation('arm_control', 'move'):
                pytest.fail('unconfirmed external trajectory must exclude local motion')
    finally:
        if stage == 'accept':
            accepted.set_result(handle)
        terminal.set_result(SimpleNamespace(status=5, result=None))
        planner.close()
    assert cancelled.is_set()


def test_confirmed_external_rejection_does_not_block_other_cards(monkeypatch):
    fake_action_msgs(monkeypatch)
    backend = bare_backend(SimpleNamespace(wait_for_server=lambda **kw: True,
                                          send_goal_async=lambda goal: Future(SimpleNamespace(accepted=False))))
    with pytest.raises(RuntimeError, match='拒绝'):
        backend._execute(object())
    assert not backend._unsafe


def test_bundle_metadata_and_image_package_the_card():
    driver = (ROOT / 'agilex/piper/driver.yaml').read_text(encoding='utf-8')
    dockerfile = (ROOT / 'agilex/piper/Dockerfile').read_text(encoding='utf-8')
    device = (ROOT / 'agilex/piper/device.py').read_text(encoding='utf-8')
    assert 'name: motion_planner' in driver
    installer = (ROOT / 'agilex/piper/install_moveit.sh').read_text()
    assert 'ros2-apt-source_1.3.0.jammy_all.deb' in dockerfile
    assert '110b9a462d55252decb8b7c816f61c2ba0d9890ce5fb93ac504e97cae5860d76' in dockerfile
    assert 'sha256sum -c -' in dockerfile
    assert 'bash /tmp/install_moveit.sh' in dockerfile
    for name in ('moveit-msgs', 'moveit-ros-move-group', 'moveit-planners-ompl', 'moveit-kinematics',
                 'moveit-simple-controller-manager', 'ompl'):
        assert f'ros-humble-{name}=' in installer
    assert 'dpkg-deb --fsys-tarfile' in installer and 'tar --keep-directory-symlink' in installer
    assert 'libmoveit_ompl_planner_plugin.so' in dockerfile
    assert 'libmoveit_kdl_kinematics_plugin.so' in dockerfile
    assert 'libmoveit_simple_controller_manager.so' in dockerfile
    assert 'from shape_msgs.msg import SolidPrimitive' in dockerfile
    overlay = (ROOT / 'agilex/piper/Dockerfile.arm64-dev').read_text(encoding='utf-8')
    for module in ('motion_planner.py', 'moveit_bundled.py'):
        assert module in dockerfile and module in overlay
    assert 'PiperMotionPlanner(runtime, ros2)' in device


def test_bundled_move_group_has_controller_manager_without_execution(tmp_path):
    from agilex.piper.moveit_bundled import move_group_parameters
    from xml.etree import ElementTree

    resource = ROOT / 'agilex/piper/resource'
    (tmp_path / 'upstream').mkdir()
    urdf = (resource / 'upstream/piper_description.urdf').read_bytes()
    (tmp_path / 'upstream/piper_description.urdf').write_bytes(urdf)
    meshes = tmp_path / 'moveit/meshes'
    meshes.mkdir(parents=True)
    for mesh in ElementTree.fromstring(urdf).iter('mesh'):
        (meshes / Path(mesh.get('filename')).name).touch()
    (tmp_path / 'moveit/piper.srdf').write_text('<robot name="piper"/>')
    params = move_group_parameters('/test', tmp_path)
    assert params['moveit_controller_manager'] == 'moveit_simple_controller_manager/MoveItSimpleControllerManager'
    assert params['moveit_manage_controllers'] is False
    assert params['allow_trajectory_execution'] is False


def test_model_manifest_covers_all_planning_meshes():
    from xml.etree import ElementTree

    resource = ROOT / 'agilex/piper/resource'
    urdf = ElementTree.parse(resource / 'upstream/piper_description.urdf')
    meshes = {'meshes/' + Path(mesh.get('filename')).name for mesh in urdf.iter('mesh')}
    entries = (resource / 'moveit.sha256').read_text().splitlines()
    assert sorted(line.split()[1] for line in entries) == sorted(meshes | {'piper.srdf'})


@pytest.mark.skipif(sys.platform != 'linux', reason='Ubuntu APT build step')
def test_moveit_download_plan_keeps_runtime_versions(tmp_path):
    import os
    import subprocess

    installer = (ROOT / 'agilex/piper/install_moveit.sh').read_text()
    # Simulate APT only. Exercise the actual filter without installing anything.
    (tmp_path / 'apt-get').write_text("""#!/bin/sh
if [ "$1" = -s ]; then
    echo 'Inst libomp5-14 (14.0 ubuntu [arm64])'
    echo 'Inst libllvm14 (14.0 ubuntu [arm64])'
    echo 'Inst liblzma5 [5.2] (5.3 ubuntu [arm64])'
    echo 'Inst g++-11 (11.0 ubuntu [arm64])'
    echo 'Inst libboost-all-dev (1.74 ubuntu [arm64])'
    echo 'Inst ros-humble-ompl (1.7.0-4jammy.1 ROS [arm64])'
else
    echo "$@" > "$PLAN"
fi
""")
    (tmp_path / 'apt-get').chmod(0o755)
    env = dict(os.environ, PATH=f"{tmp_path}:{os.environ['PATH']}", PLAN=str(tmp_path / "downloaded"))
    subprocess.run(['bash', '-c', installer], cwd=tmp_path, check=True, env=env)
    downloaded = (tmp_path / 'downloaded').read_text().split('download ')[1].split()
    assert downloaded == ['libomp5-14=14.0', 'liblzma5=5.3', 'ros-humble-ompl=1.7.0-4jammy.1']


def test_release_moveit_model_fetch(tmp_path, monkeypatch):
    import io
    import tarfile
    from hashlib import sha256
    from agilex.piper import fetch_moveit_model as fetch

    driver = ROOT / 'agilex/piper'
    dockerfile = (driver / 'Dockerfile').read_text()
    assert 'ARG PIPER_MODEL_URL' in dockerfile and 'sha256sum -c ../moveit.sha256' in dockerfile
    assert not (driver / 'third_party/piper-moveit.tar.xz').exists()
    files = {'meshes/link1.STL': b'mesh', 'piper.srdf': b'srdf'}
    (tmp_path / 'moveit.sha256').write_text(''.join(
        f'{sha256(data).hexdigest()}  {name}\n' for name, data in files.items()))

    def archive(prefix):
        stream = io.BytesIO()
        with tarfile.open(fileobj=stream, mode='w:gz') as tar:
            for name, data in files.items():
                item = tarfile.TarInfo(prefix + name)
                item.size = len(data)
                tar.addfile(item, io.BytesIO(data))
        return stream.getvalue()

    def check(url):
        fetch.install(tmp_path, url)
        for name, data in files.items():
            path = tmp_path / 'moveit' / name
            assert path.read_bytes() == data
            path.unlink()

    monkeypatch.setattr(fetch, 'registry_layer', lambda: archive('work/agilex/piper/resource/moveit/'))
    check('')
    bundle = archive('')
    monkeypatch.setattr(fetch, 'ARCHIVE', sha256(bundle).hexdigest())
    monkeypatch.setattr(fetch, 'urlopen', lambda url, timeout: io.BytesIO(bundle))
    check('https://example.org/model')
    monkeypatch.setattr(fetch, 'urlopen', lambda url, timeout: io.BytesIO(b'corrupt'))
    with pytest.raises(ValueError, match='SHA-256'):
        fetch.install(tmp_path, 'https://example.org/model')

    def unavailable():
        raise OSError('model layer expired')

    monkeypatch.setattr(fetch, 'registry_layer', unavailable)
    resources = {fetch.UPSTREAM + fetch.MODEL + 'meshes/link1.STL': b'mesh',
                 fetch.UPSTREAM + fetch.SRDF: b'srdf'}
    monkeypatch.setattr(fetch, 'urlopen', lambda url, timeout: io.BytesIO(resources[url]))
    check('')


def test_reset_reports_both_deployment_blockers_without_reserving_arm():
    planner = plugin(config(enabled=False), motion_allowed=False)
    planner.runtime.motion_enabled = False
    status = planner.dispatch('info', {})
    assert status['state'] == 'disabled'
    assert status['motion_enabled'] is status['planner_enabled'] is False
    args = {'arm_side': 'left', 'speed_percent': 10}
    with pytest.raises(RuntimeError, match='PIPER_MOTION_ENABLED=1.*motion_planner.enabled=true'):
        planner.dispatch('reset', args)
    assert not planner.runtime.gate.locked()
    assert not planner.info()['busy']
    assert not FakeBackend.instances


def test_stop_during_server_wait_prevents_submission(monkeypatch):
    fake_action_msgs(monkeypatch)

    class Client:
        def wait_for_server(self, timeout_sec):
            assert backend.stop()['operation_stopping']
            return True

        def send_goal_async(self, goal):
            pytest.fail('must not submit after stop')

    backend = bare_backend(Client())
    with pytest.raises(RuntimeError, match='提交前取消'):
        backend._execute(object())


def test_duplicate_reset_cannot_clear_pending_stop():
    planner = plugin()
    planner._pending = True
    planner.backend = FakeBackend(None, planner.settings)
    planner.backend.stop = lambda: {'state': 'idle', 'operation_stopping': False}
    assert planner.dispatch('stop', {})['operation_stopping']
    with pytest.raises(RuntimeError, match='正在规划或执行'):
        planner.dispatch('reset', {'motion_confirmation': 'confirm_reset', 'arm_side': 'left', 'speed_percent': 10})
    assert planner._stop_requested.is_set()


@pytest.mark.skipif(sys.platform == 'win32', reason='PiPER runtime requires Linux fcntl')
@pytest.mark.parametrize('action', ['run', 'reset'])
@pytest.mark.parametrize('interrupt', ['block_motion', 'halt', 'unified', 'stop_motion', 'stop', 'shutdown'])
def test_interrupt_cancels_accepted_moveit_goal(monkeypatch, action, interrupt):
    from agilex.piper.arm_control import ArmControlPlugin
    from agilex.piper.unified_control import UnifiedControlPlugin
    from agilex.piper.runtime import PiperRuntime

    fake_action_msgs(monkeypatch)
    runtime = UnifiedControlPlugin(config()) if interrupt == 'unified' else PiperRuntime(config())
    runtime.motion_enabled = True
    runtime.completions = ActionCompletions(runtime)
    deliveries = []

    def record(action_id, status, result, name):
        deliveries.append((status, result['state'], name))
        return {'ok': True, 'action_id': action_id, 'state': 'received'}

    runtime.acp_complete = record
    accepted, cancelled = threading.Event(), threading.Event()
    terminal = Future(ready=False)

    class Handle:
        accepted = True

        def get_result_async(self):
            accepted.set()
            return terminal

        def cancel_goal_async(self):
            cancelled.set()
            return Future(SimpleNamespace(goals_canceling=[self]))

    client = SimpleNamespace(wait_for_server=lambda timeout_sec: True,
                             send_goal_async=lambda goal: Future(Handle()))
    backend = bare_backend(client)
    backend.settings['execution_timeout'] = 30
    backend.run = backend.reset = lambda *args: backend._execute(object())
    planner = PiperMotionPlanner(runtime, object(), lambda *_: backend)
    closed = threading.Event()
    backend.close = closed.set
    shutdown = threading.Thread(target=planner.stop, daemon=True)
    args = dict(motion_confirmation='confirm_' + action, arm_side='left', speed_percent=10, x=.2, y=0, z=.3, roll=0, pitch=0, yaw=0)
    try:
        assert planner.dispatch(action, args)['state'] == 'running'
        assert accepted.wait(1)
        if interrupt == 'block_motion':
            assert runtime.motion_permission('block_motion')['operation_stopping']
        elif interrupt == 'halt':
            assert not ArmControlPlugin.halt(runtime, 'gripper')['operation_stopping']
            assert ArmControlPlugin.halt(runtime, 'all')['operation_stopping']
        elif interrupt == 'unified':
            assert runtime.stop_motion()['operation_stopping']
        elif interrupt == 'shutdown':
            shutdown.start()
        else:
            response = planner.dispatch(interrupt, {})
            expected = 'idle' if interrupt == 'stop' else 'stopping'
            assert response == {'state': expected, 'operation_stopping': True}
            assert not runtime.cancel.is_set()
        assert cancelled.wait(1)
        assert not closed.is_set()
        assert runtime.gate.locked()
    finally:
        terminal.value = SimpleNamespace(status=5, result=None)
        terminal.ready.set()
        runtime.completions.wait()
    assert not runtime.gate.locked()
    assert runtime.last_actions['motion_planner']['status'] == 'cancelled'
    assert deliveries == [('cancelled', 'cancelled', 'motion_planner')]
    if interrupt == 'block_motion':
        with pytest.raises(RuntimeError, match='PIPER_MOTION_ENABLED'):
            planner.dispatch(action, args)
    elif interrupt == 'shutdown':
        shutdown.join(1)
        assert closed.is_set() and not shutdown.is_alive()


@pytest.mark.parametrize('language', ['zh', 'en'])
def test_canvas_exposes_stop_and_units_even_with_filled_fields(language):
    planner = plugin()
    planner.runtime.interface_language = language
    schema = planner.get_tools()[0]['inputSchema']
    props = schema['properties']
    titles = {item['const']: item['title'] for item in props['action']['oneOf']}
    assert set(titles) == set(props['action']['enum'])
    assert set(titles) - {'start', 'stop', 'info', 'config'} == {'run', 'reset', 'stop_motion'}
    assert 'stop' in titles['stop_motion'].lower()
    assert schema['x-action-params']['stop_motion']['params'] == []
    for key, unit in zip(('x', 'y', 'z', 'roll', 'pitch', 'yaw', 'speed_percent'), 'mmm°°°%'):
        assert unit in props[key]['description']
        assert unit in titles['run']
    assert '%' in titles['reset']


def test_canvas_stop_works_with_motion_blocked_and_stale_fields():
    planner = plugin(motion_allowed=False)
    planner.backend = FakeBackend(None, planner.settings)
    planner._pending = True
    result = planner.dispatch('stop_motion', {'arm_side': 'left', 'x': 999, 'instance_id': 'canvas'})
    assert result['operation_stopping'] and planner._stop_requested.is_set()
    assert planner.backend.calls == [('stop',)]


@pytest.mark.parametrize('action', ['run', 'reset'])
def test_motion_uses_execute_without_an_extra_confirmation(action):
    planner = plugin()
    schema = planner.get_tools()[0]['inputSchema']
    assert 'x-confirmation' not in schema
    assert 'motion_confirmation' not in schema['properties']
    assert 'motion_confirmation' not in schema['x-action-params'][action]['params']
    args = dict(arm_side='left', speed_percent=10, x=.2, y=0, z=.3, roll=0, pitch=0, yaw=0)
    assert planner.dispatch(action, args)['state'] == 'completed'


def test_bundled_planner_filters_and_routes_by_usb_port(monkeypatch):
    import yaml

    config = yaml.safe_load((ROOT / 'agilex/piper/config.yaml').read_text(encoding='utf-8'))
    monkeypatch.delenv('PIPER_PLANNER_USB_SERIALS', raising=False)
    planner = plugin(config)
    assert planner.info()['state'] == 'disabled'
    with pytest.raises(RuntimeError, match='PiPER'):
        planner.dispatch('reset', {'speed_percent': 2})

    adapters = {s: (f'1-2.2.{i}', 1, i) for i, s in enumerate('ABCDE', 1)}
    monkeypatch.setattr('agilex.piper.motion_planner.linux_adapters', lambda: adapters)
    monkeypatch.setenv('PIPER_PLANNER_USB_SERIALS', 'A,B,C,D,MISSING')
    def connected(self, planner_serial):
        if planner_serial == 'B':
            raise RuntimeError('no frames')
        return SimpleNamespace(get_state=lambda: object(), usb_serial=planner_serial)
    monkeypatch.setattr(FakeRuntime, 'connected', connected, raising=False)
    planner = plugin(config)
    schema = planner.get_tools()[0]['inputSchema']
    assert 'arm_side' not in schema['properties']
    port = schema['properties']['usb_port']
    assert [item['title'] for item in port['oneOf']] == ['1-2.2.1', '1-2.2.3', '1-2.2.4']
    assert planner.info()['usb_ports'] == ['1-2.2.1', '1-2.2.3', '1-2.2.4']
    for action in ('reset', 'run'):
        assert schema['x-action-params'][action]['params'][0] == 'usb_port'
    planner.backend = FakeBackend(None, planner.settings)
    for bad in ({}, {'arm_side': 'left'}, {'usb_port': '1-2.2.3'}, {'usb_port': '1-2.2.3@A'}):
        with pytest.raises(ValueError, match='USB'):
            planner.dispatch('reset', dict(bad, speed_percent=2))
    args = dict(usb_port=port['enum'][1], speed_percent=2)
    assert planner.dispatch('reset', args)['usb_port'] == '1-2.2.3'
    assert planner.backend.calls[-1] == ('reset', ('C', '1-2.2.3', 1, 3), 2)
    planner.dispatch('run', dict(args, usb_port=port['enum'][0], x=.2, y=0, z=.1, roll=0, pitch=0, yaw=0))
    assert planner.backend.calls[-1][1] == ('A', '1-2.2.1', 1, 1)
    adapters['C'] = ('1-2.2.3', 1, 22)
    assert 'C' in planner.info()['usb_errors']
    with pytest.raises(ValueError, match='USB'):
        planner.dispatch('reset', args)
    assert len(planner.backend.calls) == 2


def test_planner_reuses_receivers_and_leaves_monitor_bound(tmp_path):
    from agilex.piper.runtime import PiperRuntime
    from unittest.mock import Mock

    factory = Mock(side_effect=lambda name: Mock())
    runtime = PiperRuntime({'usb_serial': 'A', 'can_interface': 'usb:A', 'can_transport': 'gs_usb',
                            'data_dir': str(tmp_path)}, driver_factory=factory)
    first = runtime.connected()
    other = runtime.connected(planner_serial='B')
    assert runtime.connected(planner_serial='A') is first
    assert runtime.connected(planner_serial='B') is other
    assert first is not other and runtime.driver is first
    assert other.can_transport == 'gs_usb' and other.usb_serial == 'B'
    assert factory.call_count == 2
    runtime.disconnect()
    first.close.assert_called_once()
    other.close.assert_called_once()
    assert not runtime.planner_drivers and not runtime.owner_file


def test_failed_usb_probe_is_not_retried_by_the_monitor(tmp_path):
    from agilex.piper.runtime import PiperRuntime
    from unittest.mock import Mock

    factory = Mock()
    factory.return_value.connect.side_effect = RuntimeError('No feedback')
    runtime = PiperRuntime({'usb_serial': 'A', 'can_interface': 'usb:A', 'can_transport': 'gs_usb',
                            'data_dir': str(tmp_path)}, driver_factory=factory)
    with pytest.raises(RuntimeError, match='No feedback'):
        runtime.connected(planner_serial='A')
    with pytest.raises(RuntimeError, match='No feedback'):
        runtime.connected()
    assert factory.call_count == 1 and runtime.owner_file is None


def test_bundled_moveit_checks_the_entire_path_before_commanding():
    from agilex.piper.motion_planner import JOINT_NAMES
    from agilex.piper.moveit_bundled import planned_path

    start = (0.,) * 6
    trajectory = SimpleNamespace(joint_names=list(reversed(JOINT_NAMES)), points=[
        SimpleNamespace(positions=start),
        SimpleNamespace(positions=(0., 0., 0., 0., 0., math.radians(2))),
    ])
    bounds = [(-15., 15.)] * 6
    assert planned_path(trajectory, start, bounds) == [start, (2., 0., 0., 0., 0., 0.)]
    trajectory.points.insert(1, SimpleNamespace(positions=(math.radians(13), *start[1:])))
    with pytest.raises(RuntimeError, match='12°'):
        planned_path(trajectory, start, bounds)
    trajectory.points[1].positions = (0., 0., 0., 0., 0., math.nan)
    with pytest.raises(RuntimeError, match='无效'):
        planned_path(trajectory, start, bounds)


@pytest.fixture
def bundled(monkeypatch):
    from test_piper_intent import FastClock, IntentDriver
    from agilex.piper.motion_planner import JOINT_NAMES
    from agilex.piper.moveit_bundled import BundledMoveItBackend

    clock = FastClock()
    monkeypatch.setattr('agilex.piper.moveit_bundled.time', SimpleNamespace(monotonic=clock.now, sleep=clock.sleep))
    backend = BundledMoveItBackend.__new__(BundledMoveItBackend)
    backend.deadline = 10
    backend._cancel_requested = False
    backend.runtime = SimpleNamespace(require_motion_permission=lambda: None)
    driver = backend.driver = IntentDriver()
    start = driver.get_state().joints_deg
    backend.start_state = SimpleNamespace(position=tuple(map(math.radians, start)))
    backend.gripper_width = driver.arm.width
    backend.speed_percent = 100
    points = [SimpleNamespace(positions=(math.radians(start[0] + offset), *backend.start_state.position[1:]),
                              time_from_start=SimpleNamespace(sec=0, nanosec=offset * 400_000_000))
              for offset in (0, 1, 2)]
    trajectory = SimpleNamespace(joint_names=JOINT_NAMES, points=points)
    result = SimpleNamespace(planned_trajectory=SimpleNamespace(joint_trajectory=trajectory), planning_time=.1)
    return backend, result, driver.arm, clock


def test_bundled_rejects_busy_controller_even_if_angles_are_stationary(bundled):
    backend, result, sdk, _ = bundled
    sdk.reached = False
    with pytest.raises(RuntimeError, match='still reports motion'):
        backend._result(result, 1)
    assert not sdk.calls


def test_bundled_rechecks_idle_just_before_first_command(bundled, monkeypatch):
    backend, result, sdk, clock = bundled
    sleep = clock.sleep
    def busy_on_first_sample(delay):
        sleep(delay)
        sdk.reached = False
    monkeypatch.setattr('agilex.piper.moveit_bundled.time.sleep', busy_on_first_sample)
    with pytest.raises(RuntimeError, match='still reports motion'):
        backend._result(result, 1)
    assert not sdk.calls


def test_bundled_waits_for_idle_after_final_submission(bundled):
    backend, result, sdk, clock = bundled
    submit = sdk.JointCtrl
    def busy(*args):
        submit(*args)
        sdk.reached = False
    sdk.JointCtrl = busy
    backend.deadline = 2
    with pytest.raises(TimeoutError):
        backend._result(result, 1)
    assert sdk.calls and clock.now() >= 2


def test_bundled_follows_segment_times_and_settles_only_at_end(bundled):
    backend, result, sdk, clock = bundled
    response = backend._result(result, 1)
    assert response['motion_commanded'] and response['joints_deg'][0] == 3
    assert 1.3 <= clock.now() < 1.6
    sent = [args[0] for name, args, *_ in sdk.calls if name == 'joints']
    assert 2000 in sent and sent[-1] == 3000
    assert all(0 <= b - a <= 250 for a, b in zip([1000] + sent, sent))


def test_untimed_path_obeys_speed_limit_and_rejects_short_deadline(bundled):
    backend, result, sdk, clock = bundled
    for point in result.planned_trajectory.joint_trajectory.points:
        point.time_from_start.nanosec = 0
    backend.speed_percent = 10
    backend.deadline = 5
    with pytest.raises(TimeoutError):
        backend._result(result, 1)
    assert not sdk.calls
    backend.deadline = 10
    backend._result(result, 1)
    assert 6.5 <= clock.now() < 6.7


def test_bundled_controller_rejection_never_sends_a_followup_hold(bundled):
    backend, result, sdk, _ = bundled
    submit = sdk.JointCtrl
    def reject(*args):
        submit(*args)
        sdk.status = 'TARGET_POS_EXCEEDS_LIMIT(0x1)'
    sdk.JointCtrl = reject
    with pytest.raises(RuntimeError, match='outside its limits'):
        backend._result(result, 1)
    assert [call[0] for call in sdk.calls] == ['mode', 'joints']


def test_bundled_rejects_bad_timing_before_submission(bundled):
    backend, result, sdk, _ = bundled
    result.planned_trajectory.joint_trajectory.points[-1].time_from_start.nanosec = 1
    with pytest.raises(RuntimeError, match='时间'):
        backend._result(result, 1)
    assert not sdk.calls


def test_bundled_path_execution_observes_stop_and_checks_feedback(bundled):
    backend, result, sdk, _ = bundled
    sdk.width += 5
    with pytest.raises(RuntimeError, match='夹爪状态已变化'):
        backend._result(result, 1)
    assert not sdk.calls
    sdk.width -= 5
    submit = sdk.JointCtrl
    def cancel(*args):
        submit(*args)
        backend._cancel_requested = True
    sdk.JointCtrl = cancel
    with pytest.raises(RuntimeError, match='已取消'):
        backend._result(result, 1)
    targets = [args[0] for name, args, *_ in sdk.calls if name == 'joints']
    assert targets and len(set(targets)) == 1 and targets[0] < 2000


def test_linux_usb_binding_rejects_ambiguous_serials(tmp_path):
    from agilex.piper.mac_can import linux_address

    for address, serial in (('3', 'left'), ('7', 'right')):
        adapter = tmp_path / address
        adapter.mkdir()
        for name, value in {'idVendor': '1d50', 'idProduct': '606f', 'serial': serial,
                            'busnum': '1', 'devnum': address}.items():
            (adapter / name).write_text(value)
    assert linux_address('right', tmp_path) == (1, 7)
    with pytest.raises(RuntimeError, match='唯一'):
        linux_address('unknown', tmp_path)
    (tmp_path / '3' / 'serial').write_text('right')
    with pytest.raises(RuntimeError, match='唯一'):
        linux_address('right', tmp_path)


@pytest.mark.parametrize('field', ['groups', 'end_effector_links'])
@pytest.mark.parametrize('side', ['left', 'right'])
@pytest.mark.parametrize('bad', [42, False, None, '', '  ', [], {}])
def test_invalid_declared_side_is_rejected_at_startup(field, side, bad):
    settings = config()
    settings['motion_planner'][field][side] = bad
    with pytest.raises(ValueError) as error:
        plugin(settings)
    assert f'motion_planner.{field}.{side}' in str(error.value)


@pytest.mark.parametrize('bad', [None, [], False, '', {}])
def test_explicit_invalid_groups_never_fall_back_to_left_arm(bad):
    with pytest.raises(ValueError):
        planner_settings(config(groups=bad))


def test_side_names_are_trimmed_without_mutating_the_configuration():
    settings = config(groups={'right': ' arm_r '}, end_effector_links={'right': ' tip '})
    parsed = planner_settings(settings)
    assert parsed['groups'] == {'right': 'arm_r'}
    assert parsed['end_effector_links'] == {'right': 'tip'}
    assert settings['motion_planner']['groups']['right'] == ' arm_r '


def test_lifecycle_stop_without_active_goal_does_not_create_a_client():
    planner = plugin()
    assert planner.dispatch('stop', {}) == {'state': 'idle', 'operation_stopping': False}
    assert planner.backend is None
