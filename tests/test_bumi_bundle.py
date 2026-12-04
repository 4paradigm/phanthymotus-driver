"""Bumi bundle plugin wiring, without ROS, SDK modules, or robot hardware."""

from __future__ import annotations

import sys
import types
from pathlib import Path

import pytest


ROOT = Path(__file__).resolve().parents[1]
BUMI = ROOT / "noetix" / "bumi"


class FakeHighCtrl:
    def publish_cmd(self, *_args):  # pragma: no cover - a safety tripwire
        raise AssertionError("bundle registration must not send motion commands")


class FakeLocoPlugin:
    def __init__(self, plugin_config, namespace, executor, high_ctrl):
        self.plugin_config = plugin_config
        self.namespace = namespace
        self.executor = executor
        self.high_ctrl = high_ctrl
        self.servo = None
        self.started = False
        self.stopped = False

    def attach_servo(self, servo):
        self.servo = servo

    def is_moving(self):
        return False

    def get_tools(self):
        return [{"name": "loco", "type": "actuator"}]

    def start(self):
        self.started = True

    def stop(self):
        self.stopped = True

    def dispatch(self, action, _args):
        return {"state": action}


class FakeSpeakerPlugin:
    def __init__(self, plugin_config, namespace, executor, media_ctrl):
        self.media_ctrl = media_ctrl

    def get_tool(self):
        return {"name": "speaker", "type": "actuator"}

    def start(self):
        pass

    def stop(self):
        pass


@pytest.fixture
def bundle_module(monkeypatch):
    """Load the real bundle and servo card with hardware imports replaced."""
    fake_rclpy = types.ModuleType("rclpy")
    fake_executors = types.ModuleType("rclpy.executors")
    fake_rclpy.executors = fake_executors
    monkeypatch.setitem(sys.modules, "rclpy", fake_rclpy)
    monkeypatch.setitem(sys.modules, "rclpy.executors", fake_executors)

    fake_device = types.ModuleType("device")
    fake_device.LocoPlugin = FakeLocoPlugin
    fake_device.SpeakerPlugin = FakeSpeakerPlugin
    monkeypatch.setitem(sys.modules, "device", fake_device)
    monkeypatch.syspath_prepend(str(BUMI))
    previous_loco_servo = sys.modules.pop("loco_servo", None)

    # The host test runner is Python 3.9 while the Bumi image is Python 3.10+.
    # Postponing annotations lets this test execute the unchanged bundle source
    # without weakening the production runtime requirement.
    source = (BUMI / "main.py").read_text()
    if "from __future__ import annotations" not in source:
        source = "from __future__ import annotations\n" + source
    module = types.ModuleType("bumi_main_for_test")
    module.__file__ = str(BUMI / "main.py")
    exec(compile(source, module.__file__, "exec"), module.__dict__)
    yield module
    sys.modules.pop("loco_servo", None)
    if previous_loco_servo is not None:
        sys.modules["loco_servo"] = previous_loco_servo


def _config(*, loco=True, loco_servo=True, servo_config=None):
    return {
        "plugins": {
            "loco": {"enabled": loco},
            "loco_servo": {
                "enabled": loco_servo,
                **(servo_config or {}),
            },
        }
    }


def test_enabled_loco_servo_registers_and_reuses_loco(bundle_module):
    high_ctrl = FakeHighCtrl()
    executor = object()
    config = _config(servo_config={"dry_run": True, "expected_hz": 10})

    bundle = bundle_module.BumiDeviceBundle(
        config, "bumi_test", executor, high_ctrl, media_ctrl=None)

    loco, servo = bundle._plugins
    assert isinstance(loco, FakeLocoPlugin)
    assert servo.PREFIX == "locoservo"
    assert servo._loco is loco
    assert loco.servo is servo
    assert servo._ns == "bumi_test"
    assert servo._executor is executor
    assert servo._high_ctrl is high_ctrl
    assert servo._dry_run is True
    assert [tool["name"] for tool in bundle.get_all_tools()] == [
        "loco", "loco_servo"]


def test_loco_servo_enablement_is_not_coupled_to_loco_card(bundle_module):
    bundle = bundle_module.BumiDeviceBundle(
        _config(loco=False), "bumi_test", object(), FakeHighCtrl(), None)

    assert [tool["name"] for tool in bundle.get_all_tools()] == ["loco_servo"]
    assert bundle._plugins[0]._loco is None


@pytest.mark.parametrize(
    ("enabled", "high_ctrl"),
    [(False, FakeHighCtrl()), (True, None)],
)
def test_loco_servo_is_skipped_when_disabled_or_controller_missing(
        bundle_module, enabled, high_ctrl):
    bundle = bundle_module.BumiDeviceBundle(
        _config(loco=False, loco_servo=enabled),
        "bumi_test", object(), high_ctrl, None)

    assert bundle.get_all_tools() == []


def test_bundle_lifecycle_and_dispatch_include_loco_servo(bundle_module):
    bundle = bundle_module.BumiDeviceBundle(
        _config(), "bumi_test", object(), FakeHighCtrl(), None)
    loco, servo = bundle._plugins

    bundle.start_all()
    assert loco.started is True
    assert bundle.dispatch("loco_servo", {"action": "info"})["dry_run"] is True

    bundle.stop_all()
    assert loco.stopped is True
    assert servo._running is False


def test_bundle_stops_camera_after_visual_odom_release_times_out(bundle_module, capsys):
    bundle = bundle_module.BumiDeviceBundle({}, "bumi_test", object(), None, None)
    stopped = []

    def stop_visual_odometry():
        stopped.append("visual_odometry")
        raise TimeoutError("camera card stop was not confirmed")

    bundle._plugins = [
        types.SimpleNamespace(stop=lambda: stopped.append("camera")),
        types.SimpleNamespace(stop=stop_visual_odometry),
        types.SimpleNamespace(stop=lambda: stopped.append("vision_capture")),
    ]

    bundle.stop_all()

    assert stopped == ["vision_capture", "visual_odometry", "camera"]
    assert "camera card stop was not confirmed" in capsys.readouterr().out


def test_existing_bumi_plugin_loading_is_unchanged(bundle_module):
    config = _config()
    config["plugins"]["speaker"] = {"enabled": True}

    bundle = bundle_module.BumiDeviceBundle(
        config, "bumi_test", object(), FakeHighCtrl(), media_ctrl=object())

    assert [tool["name"] for tool in bundle.get_all_tools()] == [
        "loco", "loco_servo", "speaker"]


def test_shipped_config_publishes_body_mount_without_driver_visual_odometry(
    bundle_module, monkeypatch
):
    """Shipped Bumi config has no driver visual_odometry and still publishes body_mount."""
    import json
    import numpy as np
    import yaml
    from noetix.bumi.camera_mount import BodyMountSource
    from noetix.bumi.rgbd_camera import fixed_body_mount

    shipped = yaml.safe_load((BUMI / "config.yaml").read_text())
    assert "visual_odometry" not in shipped["plugins"]
    assert shipped["plugins"]["camera"]["calibration"]["camera_to_body"]["quaternion"] == [
        -0.54167522, 0.54167522, -0.454519478, 0.454519478,
    ]

    cfg = {"plugins": {"camera": shipped["plugins"]["camera"]}}
    captured = {}

    class FakeCameraPlugin:
        def __init__(self, plugin_config, namespace, executor):
            captured["camera_config"] = plugin_config
            captured["namespace"] = namespace

    monkeypatch.setattr(sys.modules["device"], "CameraPlugin", FakeCameraPlugin, raising=False)
    bundle = bundle_module.BumiDeviceBundle(cfg, "ubuntu", object(), None, None)

    assert len(bundle._plugins) == 1
    assert isinstance(bundle._plugins[0], FakeCameraPlugin)

    mount_cfg = captured["camera_config"]["body_imu_calibration"]
    assert mount_cfg == shipped["plugins"]["camera"]["calibration"]
    fixed_matrix = fixed_body_mount(mount_cfg)
    assert fixed_matrix is not None

    # Wire into BodyMountSource to prove /ubuntu/camera/rgbd/body_mount publishes.
    published = {}

    class FakeString:
        def __init__(self, data=""):
            self.data = data

    class FakePublisher:
        def __init__(self, topic):
            self.topic = topic

        def publish(self, msg):
            published.setdefault(self.topic, []).append(msg)

    class FakeNode:
        def create_publisher(self, _msg_type, topic, _qos):
            return FakePublisher(topic)

    fake_std = types.ModuleType("std_msgs")
    fake_std_msg = types.ModuleType("std_msgs.msg")
    fake_std_msg.String = FakeString
    fake_qos = types.ModuleType("rclpy.qos")
    fake_qos.qos_profile_sensor_data = object()
    monkeypatch.setitem(sys.modules, "std_msgs", fake_std)
    monkeypatch.setitem(sys.modules, "std_msgs.msg", fake_std_msg)
    monkeypatch.setitem(sys.modules, "rclpy.qos", fake_qos)

    mount_source = BodyMountSource(
        FakeNode(), "/ubuntu/camera/rgbd",
        body_frame="base_link",
        camera_frame="ubuntu_rgb_optical",
        clock_id="realsense_capture/test",
        fixed_matrix=fixed_matrix,
        numeric_only=True,
    )
    mount_source.publish(123_456_789)
    assert mount_source.status()["status"] == "available"

    msgs = published["/ubuntu/camera/rgbd/body_mount"]
    assert len(msgs) == 1
    packet = json.loads(msgs[0].data)
    assert packet["parent_frame"] == "base_link"
    assert packet["child_frame"] == "ubuntu_rgb_optical"
    assert packet["mode"] == "static"
    assert packet["stamp_ns"] == 123_456_789
    c10 = float(np.cos(np.deg2rad(10.0)))
    s10 = float(np.sin(np.deg2rad(10.0)))
    np.testing.assert_allclose(packet["matrix"], [
        [0., -s10, c10, 0.],
        [-1., 0., 0., 0.],
        [0., -c10, -s10, 0.],
        [0., 0., 0., 1.],
    ], atol=1e-6)


