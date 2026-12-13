import math
from pathlib import Path
from types import SimpleNamespace

import pytest

from agilex.piper.motion_planner import PiperMotionPlanner, planner_settings, rpy_quaternion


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


def plugin(settings=None):
    FakeBackend.instances.clear()
    runtime = SimpleNamespace(config=settings or config())
    return PiperMotionPlanner(runtime, ros2=object(), backend_factory=FakeBackend)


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
    assert schema['properties']['action']['enum'] == ['run', 'reset', 'stop', 'start', 'info']
    assert schema['properties']['arm_side']['enum'] == ['left', 'right']
    assert schema['properties']['speed_percent']['minimum'] == 0
    assert schema['properties']['speed_percent']['maximum'] == 100
    assert schema['x-resource'] == 'arm'
    assert schema['x-hooks']['on_interrupt_motion'] == {'action': 'stop'}


def test_run_passes_base_pose_and_speed_to_moveit_backend():
    planner = plugin()
    result = planner.dispatch('run', {
        '_tool_name': 'motion_planner', 'arm_side': 'right',
        'x': .3, 'y': -.1, 'z': .4, 'roll': 10, 'pitch': 20, 'yaw': 30,
        'speed_percent': 0,
    })
    backend = FakeBackend.instances[0]
    assert backend.calls == [('run', 'right', (.3, -.1, .4, 10., 20., 30.), 0)]
    assert result == {'state': 'completed', 'trajectory_points': 4, 'action': 'run',
                      'arm_side': 'right', 'speed_percent': 0}


def test_reset_ignores_pose_fields_and_stop_cancels_moveit_goal():
    planner = plugin()
    reset = planner.dispatch('reset', {'arm_side': 'left', 'speed_percent': 25,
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
        planner.dispatch('reset', {'arm_side': 'left', 'speed_percent': 10.0})
    with pytest.raises(ValueError, match='有限数字'):
        planner.dispatch('run', {'arm_side': 'left', 'x': float('nan'), 'y': 0, 'z': 0,
                                 'roll': 0, 'pitch': 0, 'yaw': 0, 'speed_percent': 10})
    assert FakeBackend.instances == []


def test_disabled_card_is_visible_but_never_connects_or_moves():
    planner = plugin({'motion_planner': {'enabled': False}})
    assert planner.info()['state'] == 'disabled'
    with pytest.raises(RuntimeError, match='未启用'):
        planner.dispatch('reset', {'arm_side': 'left', 'speed_percent': 10})
    assert FakeBackend.instances == []


def test_second_motion_is_rejected_while_planning_or_executing():
    planner = plugin()
    assert planner._operation_lock.acquire(blocking=False)
    try:
        assert planner.info()['busy'] is True
        with pytest.raises(RuntimeError, match='正在规划或执行'):
            planner.dispatch('reset', {'arm_side': 'left', 'speed_percent': 10})
    finally:
        planner._operation_lock.release()
    assert FakeBackend.instances == []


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
    assert 'dpkg-deb -x "$package" /' in dockerfile
    assert 'COPY motion_planner.py' in dockerfile
    assert 'PiperMotionPlanner(runtime, ros2)' in device
