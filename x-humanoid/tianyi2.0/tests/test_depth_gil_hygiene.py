"""Regression tests for Tianyi driver GIL/CPU hygiene protecting head depth freshness."""

import importlib.util
from pathlib import Path
import sys
import threading
import time
from types import SimpleNamespace
from unittest.mock import Mock, patch

import numpy as np


ROOT = Path(__file__).resolve().parents[1]


def _load(name: str, filename: str):
    spec = importlib.util.spec_from_file_location(name, ROOT / filename)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def test_spatial_map_head_pointcloud_subscription_is_on_demand_and_early_returns():
    mod = _load("tianyi_spatial_map_hygiene", "controlled_spatial_map.py")

    created_subs = []
    destroyed_subs = []

    class FakeNode:
        def __init__(self, name, context=None):
            self.name = name

        def create_publisher(self, *args, **kwargs):
            return Mock()

        def create_subscription(self, msg_type, topic, cb, qos):
            sub = SimpleNamespace(topic=topic, cb=cb)
            created_subs.append(sub)
            return sub

        def destroy_subscription(self, sub):
            destroyed_subs.append(sub)

        def destroy_node(self):
            pass

    fake_modules = {
        "rclpy.node": SimpleNamespace(Node=FakeNode),
        "rclpy.qos": SimpleNamespace(qos_profile_sensor_data="sensor_qos"),
        "sensor_msgs.msg": SimpleNamespace(PointCloud2=object),
        "std_msgs.msg": SimpleNamespace(UInt8MultiArray=SimpleNamespace),
    }
    ros2 = SimpleNamespace(
        ctx_tianyi="ctx0",
        ctx_core="ctx42",
        executor_tianyi=Mock(),
        executor_core=Mock(),
    )

    import tempfile
    with tempfile.TemporaryDirectory() as tmpdir, patch.dict(sys.modules, fake_modules):
        plugin = mod.ControlledSpatialMapPlugin(
            {
                "native_slam_db_path": str(Path(tmpdir) / "spatial.db"),
                "cache_dir": tmpdir,
                "head_pointcloud_enabled": True,
                "head_recording_enabled": False,
            },
            "nvidia_desktop",
            ros2,
            Mock(),
        )

        # 1. Idle plugin must NOT subscribe to /ob_camera_head/depth/points.
        assert created_subs == []
        assert plugin._head_sub is None

        # 2. _on_head_cloud must return before touching msg.fields/msg.data when disabled.
        class ExplodingMsg:
            @property
            def fields(self):
                raise AssertionError("fields must not be read while recording is disabled")

            @property
            def data(self):
                raise AssertionError("data must not be read while recording is disabled")

        plugin._on_head_cloud(ExplodingMsg())

        # 3. Starting with recording=False still does not subscribe.
        plugin._running = True
        plugin._sync_head_pointcloud_subscription()
        assert created_subs == []

        # 4. Enabling 3D recording subscribes; disabling destroys the subscription.
        plugin._current_map = "map1"
        res_on = plugin.dispatch("set_3d_recording", {"enabled": True})
        assert res_on["head_recording_enabled"] is True
        assert len(created_subs) == 1
        assert created_subs[0].topic == "/ob_camera_head/depth/points"

        res_off = plugin.dispatch("set_3d_recording", {"enabled": False})
        assert res_off["head_recording_enabled"] is False
        assert len(destroyed_subs) == 1
        assert plugin._head_sub is None

        # 5. Re-enabling and stopping destroys the subscription cleanly.
        plugin.dispatch("set_3d_recording", {"enabled": True})
        assert len(created_subs) == 2
        plugin.stop()
        assert len(destroyed_subs) == 2
        assert plugin._head_sub is None


def test_tianyi_body_mount_attaches_fk_fallback_lazily():
    if str(ROOT) not in sys.path:
        sys.path.insert(0, str(ROOT))
    repo_root = ROOT.parents[1]
    if str(repo_root) not in sys.path:
        sys.path.insert(0, str(repo_root))

    mod = _load("tianyi_rgbd_hygiene", "rgbd_camera.py")

    fk_init_calls = []

    class FakeHeadBodyMountSource:
        def __init__(self, sub_node, pub_node, topic, *, body_frame="base_link"):
            fk_init_calls.append((sub_node, pub_node, topic, body_frame))

        def compute_packet(self, stamp_ns, child_frame):
            return {
                "status": "available",
                "matrix": [
                    [1.0, 0.0, 0.0, 0.0],
                    [0.0, 1.0, 0.0, 0.0],
                    [0.0, 0.0, 1.0, 1.4],
                    [0.0, 0.0, 0.0, 1.0],
                ],
            }

    class FakeNode:
        def __init__(self, name, context=None):
            self.name = name

        def destroy_node(self):
            pass

    class FakeExecutor:
        def __init__(self):
            self.wakes = 0

        def wake(self):
            self.wakes += 1

    class FakeRunner:
        def __init__(self, context, node, name, **kwargs):
            self.executor = FakeExecutor()

        def stop(self, timeout=5):
            pass

    captured_kwargs = {}

    def fake_body_mount_init(self, node, root, **kwargs):
        captured_kwargs.update(kwargs)
        self.node = node
        self.root = root

    fake_modules = {
        "rclpy.node": SimpleNamespace(Node=FakeNode),
        "head_body_mount": SimpleNamespace(HeadBodyMountSource=FakeHeadBodyMountSource),
    }
    output_node = SimpleNamespace(
        create_publisher=lambda *a, **kw: Mock(),
        destroy_publisher=lambda *a, **kw: True,
    )

    with patch.dict(sys.modules, fake_modules), \
         patch.object(mod, "_ExecutorRunner", FakeRunner), \
         patch.object(mod.BodyMountSource, "__init__", fake_body_mount_init), \
         patch.object(mod.BodyMountSource, "close", lambda self: None):
        mount = mod._TianyiBodyMount("ctx", output_node, "/ns/camera/rgbd", body_frame="base_link")
        try:
            # Must NOT eagerly construct HeadBodyMountSource when live TF is working.
            assert fk_init_calls == []
            assert mount._fk_source is None

            # Only when fallback is actually invoked should HeadBodyMountSource attach once.
            fb = captured_kwargs["fallback_provider"]
            mat, src = fb(123456789, "ob_camera_head_color_optical_frame")
            assert src == "calibrated_joint_fk"
            assert mat[2][3] == 1.4
            assert len(fk_init_calls) == 1
            assert mount._runner.executor.wakes == 1

            # Second fallback call reuses the same instance.
            fb(123456790, "ob_camera_head_color_optical_frame")
            assert len(fk_init_calls) == 1
        finally:
            mount.close()


def test_imu_plugin_coalesces_high_rate_shared_samples():
    if str(ROOT) not in sys.path:
        sys.path.insert(0, str(ROOT))
    repo_root = ROOT.parents[1]
    if str(repo_root) not in sys.path:
        sys.path.insert(0, str(repo_root))

    class FakeString:
        def __init__(self, data=""):
            self.data = data

    fake_ros = {
        "rclpy": SimpleNamespace(),
        "rclpy.node": SimpleNamespace(Node=object),
        "rclpy.qos": SimpleNamespace(
            QoSProfile=lambda **kw: SimpleNamespace(**kw),
            ReliabilityPolicy=SimpleNamespace(RELIABLE=1, BEST_EFFORT=2),
            HistoryPolicy=SimpleNamespace(KEEP_LAST=1),
            DurabilityPolicy=SimpleNamespace(VOLATILE=1),
        ),
        "std_msgs": SimpleNamespace(msg=SimpleNamespace(String=FakeString, Bool=object, UInt32MultiArray=object)),
        "std_msgs.msg": SimpleNamespace(String=FakeString, Bool=object, UInt32MultiArray=object),
    }
    with patch.dict(sys.modules, fake_ros):
        mod = _load("tianyi_device_hygiene", "device.py")

    published = []

    plugin = mod.ImuPlugin.__new__(mod.ImuPlugin)
    plugin._running = True
    plugin._publish_lock = threading.Lock()
    plugin._sample_ready = threading.Condition()
    plugin._pending_samples = {}
    plugin._last_pub = 0.0
    plugin._latest = {"available": False}
    plugin._camera_acceleration = None
    plugin._camera_angular_velocity = None
    plugin._camera_acceleration_timestamp_ms = None
    plugin._camera_angular_velocity_timestamp_ms = None
    plugin._pub = SimpleNamespace(publish=lambda msg: published.append(msg.data))

    def make_imu(val, ns):
        return SimpleNamespace(
            header=SimpleNamespace(stamp=SimpleNamespace(sec=ns // 10**9, nanosec=ns % 10**9)),
            linear_acceleration=SimpleNamespace(x=val, y=0.0, z=9.8),
            angular_velocity=SimpleNamespace(x=0.0, y=0.0, z=val),
        )

    wake_calls = []
    orig_on_gyro = plugin._on_camera_gyro

    def counting_gyro(msg):
        wake_calls.append(msg)
        return orig_on_gyro(msg)

    plugin._on_camera_gyro = counting_gyro

    with patch.object(mod, "String", FakeString, create=True):
        t = threading.Thread(target=plugin._publish_snapshot_loop, daemon=True)
        t.start()
        try:
            # Blast 100 samples over ~50 ms (simulating 2000 Hz burst).
            for i in range(100):
                plugin._receive_shared_imu("gyro", make_imu(float(i), 1_000_000_000 + i * 500_000))
                time.sleep(0.0005)
            time.sleep(0.05)
        finally:
            plugin._running = False
            with plugin._sample_ready:
                plugin._sample_ready.notify()
            t.join(timeout=2.0)

    assert not t.is_alive()
    # Must have coalesced drastically instead of waking 100 times.
    assert 1 <= len(wake_calls) <= 10
    assert len(published) >= 1
