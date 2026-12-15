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
    assert planner_settings(config())['groups'] == {'left': 'arm_left', 'right': 'arm_right'}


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
    assert FakeBackend.instances == []


def test_disabled_card_is_visible_but_never_connects_or_moves():
    planner = plugin({'motion_planner': {'enabled': False}})
    assert planner.info()['state'] == 'disabled'
    with pytest.raises(RuntimeError, match='未启用'):
        planner.dispatch('reset', {'motion_confirmation': 'confirm_reset', 'arm_side': 'left', 'speed_percent': 10})
    assert FakeBackend.instances == []


def test_second_motion_is_rejected_while_planning_or_executing():
    planner = plugin()
    assert planner._operation_lock.acquire(blocking=False)
    try:
        assert planner.info()['busy'] is True
        with pytest.raises(RuntimeError, match='正在规划或执行'):
            planner.dispatch('reset', {'motion_confirmation': 'confirm_reset', 'arm_side': 'left', 'speed_percent': 10})
    finally:
        planner._operation_lock.release()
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
    release.set()
    planner.runtime.completions.wait()
    completed = planner.runtime.last_actions['motion_planner']
    assert completed['action_id'] == accepted['action_id']
    assert completed['status'] == 'completed'
    assert completed['result']['action'] == 'reset'


class Future:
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
    backend._handle = None
    backend._inflight = False
    backend._cancel_requested = False
    backend._unsafe = False
    backend._closed = False
    return backend


def fake_action_msgs(monkeypatch):
    package = types.ModuleType('action_msgs')
    message = types.ModuleType('action_msgs.msg')
    message.GoalStatus = SimpleNamespace(STATUS_SUCCEEDED=4)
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


def test_bundle_metadata_and_image_package_the_card():
    driver = (ROOT / 'agilex/piper/driver.yaml').read_text(encoding='utf-8')
    dockerfile = (ROOT / 'agilex/piper/Dockerfile').read_text(encoding='utf-8')
    device = (ROOT / 'agilex/piper/device.py').read_text(encoding='utf-8')
    assert 'name: motion_planner' in driver
    assert 'ros-humble-moveit-msgs' in dockerfile
    assert 'ros2-apt-source_1.3.0.jammy_all.deb' in dockerfile
    assert '110b9a462d55252decb8b7c816f61c2ba0d9890ce5fb93ac504e97cae5860d76' in dockerfile
    assert 'sha256sum -c -' in dockerfile
    assert 'ros-humble-moveit-msgs=2.2.3-1jammy.20261106.144937' in dockerfile
    assert 'apt-get install -y --download-only --no-install-recommends' in dockerfile
    assert 'dpkg-deb -x "$package" /' not in dockerfile
    assert 'dpkg-deb --fsys-tarfile "$package"' in dockerfile
    assert 'tar --keep-directory-symlink' in dockerfile
    assert 'bash -eo pipefail' in dockerfile
    assert 'from shape_msgs.msg import SolidPrimitive' in dockerfile
    assert 'COPY motion_planner.py' in dockerfile
    assert 'PiperMotionPlanner(runtime, ros2)' in device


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


def test_default_image_requires_an_explicit_arm_device_binding(monkeypatch):
    import yaml

    config = yaml.safe_load((ROOT / 'agilex/piper/config.yaml').read_text(encoding='utf-8'))
    monkeypatch.delenv('PIPER_PLANNER_ARM_SIDE', raising=False)
    planner = plugin(config)
    assert planner.info()['moveit_backend'] == 'bundled'
    assert planner.info()['state'] == 'disabled'
    with pytest.raises(RuntimeError, match='PIPER_PLANNER_ARM_SIDE.*PIPER_CAN_INTERFACE'):
        planner.dispatch('reset', {'speed_percent': 2})
    assert planner.backend is None

    monkeypatch.setenv('PIPER_PLANNER_ARM_SIDE', 'right')
    planner = plugin({**config, 'can_transport': 'gs_usb', 'usb_serial': 'right-adapter'})
    assert planner.info()['state'] == 'ready'
    assert planner.get_tools()[0]['inputSchema']['properties']['arm_side']['enum'] == ['right']
    with pytest.raises(ValueError, match='未绑定'):
        planner.dispatch('reset', {'arm_side': 'left', 'speed_percent': 2})
    assert planner.backend is None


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


def test_bundled_path_execution_observes_stop_and_checks_feedback(monkeypatch):
    from agilex.piper.motion_planner import JOINT_NAMES
    from agilex.piper.moveit_bundled import BundledMoveItBackend

    backend = BundledMoveItBackend.__new__(BundledMoveItBackend)
    backend.deadline = math.inf
    backend.settings = {'execution_timeout': 60}
    state = SimpleNamespace(joints_deg=(0.,) * 6)
    width = SimpleNamespace(width_mm=30., error_code=0)
    calls = []

    def move(point, speed, sdk_speed, *, check_continue):
        check_continue()
        calls.append((point, speed, sdk_speed))
        backend._cancel_requested = True
        return SimpleNamespace(joints_deg=point)

    backend._cancel_requested = False
    backend.runtime = SimpleNamespace(require_motion_permission=lambda: None)
    backend.driver = SimpleNamespace(get_state=lambda: state, get_gripper=lambda: width,
                                     joint_bounds_deg=lambda: [(-15., 15.)] * 6, _move_joint_target=move)
    monkeypatch.setattr('agilex.piper.moveit_bundled.ready_to_move', lambda state: None)
    backend.start_state = SimpleNamespace(position=(0.,) * 8)
    backend.gripper_width = 30.
    backend.speed_percent = 100
    trajectory = SimpleNamespace(joint_names=JOINT_NAMES, points=[
        SimpleNamespace(positions=(math.radians(value), 0., 0., 0., 0., 0.))
        for value in (0., 1., 2.)
    ])
    result = SimpleNamespace(planned_trajectory=SimpleNamespace(joint_trajectory=trajectory), planning_time=.1)
    width.width_mm = 35.
    with pytest.raises(RuntimeError, match='夹爪状态已变化'):
        backend._result(result, 1)
    assert not calls
    width.width_mm = 30.
    with pytest.raises(RuntimeError, match='已取消'):
        backend._result(result, 1)
    assert calls == [((1., 0., 0., 0., 0., 0.), 5., 10)]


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
