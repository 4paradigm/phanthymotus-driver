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
        [0., -c10, -s10, 0.9],
        [0., 0., 0., 1.],
    ], atol=1e-6)


def test_rgbd_publisher_skips_identity_remap_and_unsubscribed_streams(monkeypatch):
    import types
    import zlib
    import numpy as np
    from noetix.bumi import rgbd_camera

    calls = {"remap": 0, "imencode": 0, "align": 0}

    def fake_init_map(_k, _d, _r, _p, size, _dtype):
        w, h = size
        gx, gy = np.meshgrid(np.arange(w, dtype=np.float32), np.arange(h, dtype=np.float32))
        return gx, gy

    def fake_remap(*_args, **_kwargs):
        calls["remap"] += 1
        raise AssertionError("identity remap should be bypassed")

    def fake_imencode(_ext, _img, _params):
        calls["imencode"] += 1
        return True, np.frombuffer(b"fake-jpg", dtype=np.uint8)

    fake_cv2 = types.SimpleNamespace(
        CV_32FC1=5, INTER_LINEAR=1, INTER_NEAREST=0, IMWRITE_JPEG_QUALITY=1,
        initUndistortRectifyMap=fake_init_map, remap=fake_remap, imencode=fake_imencode,
    )
    monkeypatch.setitem(sys.modules, "cv2", fake_cv2)

    class FakeAlign:
        def __init__(self, _stream):
            pass

        def process(self, frames):
            calls["align"] += 1
            return frames

    fake_rs = types.SimpleNamespace(align=FakeAlign, stream=types.SimpleNamespace(color=1))
    monkeypatch.setitem(sys.modules, "pyrealsense2", fake_rs)

    class FakeCompressedImage:
        def __init__(self):
            self.header = types.SimpleNamespace(stamp=types.SimpleNamespace(sec=0, nanosec=0), frame_id="")
            self.format = ""
            self.data = None

    fake_sensor = types.ModuleType("sensor_msgs")
    fake_sensor_msg = types.ModuleType("sensor_msgs.msg")
    fake_sensor_msg.CompressedImage = FakeCompressedImage
    fake_std = types.ModuleType("std_msgs")
    fake_std_msg = types.ModuleType("std_msgs.msg")
    fake_std_msg.String = lambda data="": types.SimpleNamespace(data=data)
    fake_qos = types.ModuleType("rclpy.qos")
    fake_qos.qos_profile_sensor_data = object()
    monkeypatch.setitem(sys.modules, "sensor_msgs", fake_sensor)
    monkeypatch.setitem(sys.modules, "sensor_msgs.msg", fake_sensor_msg)
    monkeypatch.setitem(sys.modules, "std_msgs", fake_std)
    monkeypatch.setitem(sys.modules, "std_msgs.msg", fake_std_msg)
    monkeypatch.setitem(sys.modules, "rclpy.qos", fake_qos)

    pubs = {}

    class FakePub:
        def __init__(self, topic):
            self.topic = topic
            self.subs = 1
            self.messages = []

        def get_subscription_count(self):
            return self.subs

        def publish(self, msg):
            self.messages.append(msg)

    class FakeNode:
        def create_publisher(self, _cls, topic, _qos):
            pubs[topic] = FakePub(topic)
            return pubs[topic]

    pipeline = types.SimpleNamespace(
        get_active_profile=lambda: types.SimpleNamespace(
            get_device=lambda: types.SimpleNamespace(
                first_depth_sensor=lambda: types.SimpleNamespace(get_depth_scale=lambda: 0.001)
            )
        )
    )
    pub = rgbd_camera.RgbdCameraPublisher(FakeNode(), "bumi", pipeline, object())

    intr = types.SimpleNamespace(width=640, height=480, fx=600., fy=600., ppx=320., ppy=240.,
                                 model="distortion.none", coeffs=[0.] * 5)
    extr = types.SimpleNamespace(rotation=[1., 0., 0., 0., 1., 0., 0., 0., 1.], translation=[0., 0., 0.])
    profile = types.SimpleNamespace(
        as_video_stream_profile=lambda: types.SimpleNamespace(intrinsics=intr),
        get_extrinsics_to=lambda _other: extr,
    )
    rgb = np.zeros((480, 640, 3), dtype=np.uint8)
    z16 = np.zeros((480, 640), dtype=np.uint16)
    z16[0, 0], z16[0, 1] = 1200, 2500

    def make_frames(ts_ms):
        color = types.SimpleNamespace(
            profile=profile, get_data=lambda: rgb,
            get_timestamp=lambda: ts_ms, get_frame_timestamp_domain=lambda: "timestamp_domain.hardware_clock",
        )
        depth = types.SimpleNamespace(
            profile=profile, get_data=lambda: z16,
            get_timestamp=lambda: ts_ms, get_frame_timestamp_domain=lambda: "timestamp_domain.hardware_clock",
        )
        return types.SimpleNamespace(get_color_frame=lambda: color, get_depth_frame=lambda: depth)

    # Frame 1: initializes ready=True, bypasses cv2.remap, uses 1mm identity depth fast path.
    pub.publish(make_frames(1000.0))
    assert pub.ready is True
    assert calls["remap"] == 0
    assert calls["imencode"] == 1
    assert calls["align"] == 1
    depth_msg = pubs["/bumi/camera/depth"].messages[-1]
    raw_u16 = np.frombuffer(zlib.decompress(bytes(depth_msg.data)), dtype="<u2").reshape(480, 640)
    assert raw_u16[0, 0] == 1200 and raw_u16[0, 1] == 2500

    # Frame 2: 0 subscribers on both color & depth -> skips align, remap, and encoding.
    pubs["/bumi/camera/color"].subs = 0
    pubs["/bumi/camera/depth"].subs = 0
    pub.publish(make_frames(1005.0))
    assert calls["align"] == 1
    assert calls["imencode"] == 1
    assert len(pubs["/bumi/camera/color"].messages) == 1
    assert len(pubs["/bumi/camera/depth"].messages) == 1

    # Frame 3: only color subscriber -> skips align_to_color and depth compression.
    pubs["/bumi/camera/color"].subs = 1
    pub.publish(make_frames(1010.0))
    assert calls["align"] == 1
    assert calls["imencode"] == 2
    assert len(pubs["/bumi/camera/color"].messages) == 2
    assert len(pubs["/bumi/camera/depth"].messages) == 1



