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


def test_thread_pool_env_pinned_before_imports_and_in_container_specs():
    import ast
    import subprocess
    import yaml

    required = {
        "OPENBLAS_NUM_THREADS",
        "OMP_NUM_THREADS",
        "MKL_NUM_THREADS",
        "NUMEXPR_NUM_THREADS",
        "OPENCV_FOR_THREADS_NUM",
    }

    # 1. main.py must pin thread env vars before any third-party/plugin import.
    main_src = (ROOT / "main.py").read_text(encoding="utf-8")
    tree = ast.parse(main_src)
    first_heavy_import_line = min(
        node.lineno
        for node in ast.walk(tree)
        if (isinstance(node, ast.Import) and any(a.name in ("yaml", "rclpy", "numpy", "cv2") for a in node.names))
        or (isinstance(node, ast.ImportFrom) and node.module in ("yaml", "rclpy", "numpy", "cv2", "ext_devices"))
    )
    setdefault_lines = [
        node.lineno
        for node in ast.walk(tree)
        if isinstance(node, ast.Call)
        and isinstance(node.func, ast.Attribute)
        and node.func.attr == "setdefault"
    ]
    assert setdefault_lines and min(setdefault_lines) < first_heavy_import_line
    for var in required:
        assert var in main_src

    # Verify runtime setdefault behavior in isolated subprocesses: sets "1" when unset,
    # preserves explicit overrides without mutating the pytest process environment.
    snippet = main_src.split("# Make every log line")[0]
    probe = (
        snippet
        + "\nimport json\nprint(json.dumps({k: os.environ.get(k) for k in "
        + repr(sorted(required))
        + "}))\n"
    )
    res_default = subprocess.run(
        [sys.executable, "-c", probe],
        env={"PATH": ""},
        capture_output=True, text=True, check=True,
    )
    import json
    assert json.loads(res_default.stdout) == {k: "1" for k in required}

    res_override = subprocess.run(
        [sys.executable, "-c", probe],
        env={"PATH": "", "OPENBLAS_NUM_THREADS": "2"},
        capture_output=True, text=True, check=True,
    )
    got_override = json.loads(res_override.stdout)
    assert got_override["OPENBLAS_NUM_THREADS"] == "2"
    assert got_override["OMP_NUM_THREADS"] == "1"
    assert got_override["OPENCV_FOR_THREADS_NUM"] == "1"

    # 2. Dockerfile and deploy/service.yml also pin them for every child process.
    dockerfile = (ROOT / "Dockerfile").read_text(encoding="utf-8")
    for var in required:
        assert f"ENV {var}=1" in dockerfile

    service_txt = (ROOT / "deploy" / "service.yml").read_text(encoding="utf-8")
    service = yaml.safe_load(service_txt)
    if isinstance(service, dict) and "tianyi2" in service:
        svc_env = set(service["tianyi2"]["environment"])
    else:
        # Another test module (e.g. test_tianyi_bridge) may have stubbed sys.modules['yaml'].
        svc_env = {
            line.strip().lstrip("- ").strip()
            for line in service_txt.splitlines()
            if line.strip().startswith("- ")
        }
    for var in required:
        assert f"{var}=1" in svc_env


def test_head_body_mount_reuses_state_plugin_and_shared_accel_with_zero_duplicate_subs():
    import ast
    import math

    if str(ROOT) not in sys.path:
        sys.path.insert(0, str(ROOT))
    repo_root = ROOT.parents[1]
    if str(repo_root) not in sys.path:
        sys.path.insert(0, str(repo_root))

    # Confirm main.py wires StatePlugin into rgbd_source.joint_source.
    main_tree = ast.parse((ROOT / "main.py").read_text(encoding="utf-8"))
    bundle_cls = next(n for n in main_tree.body if isinstance(n, ast.ClassDef) and n.name == "TianyiDeviceBundle")
    bundle_init_src = ast.unparse(
        next(n for n in bundle_cls.body if isinstance(n, ast.FunctionDef) and n.name == "__init__")
    )
    assert "rgbd_source.joint_source = state_plugin" in bundle_init_src

    class FakeString:
        def __init__(self, data=""):
            self.data = data

    class FakeNode:
        def __init__(self, name, context=None):
            self.name = name
            self.subs = []

        def create_publisher(self, *args, **kwargs):
            return Mock()

        def create_subscription(self, msg_type, topic, cb, qos, **kwargs):
            self.subs.append((topic, cb, qos, kwargs))
            return SimpleNamespace(topic=topic)

        def destroy_node(self):
            pass

    fake_ros = {
        "rclpy": SimpleNamespace(),
        "rclpy.node": SimpleNamespace(Node=FakeNode),
        "rclpy.qos": SimpleNamespace(
            QoSProfile=lambda **kw: SimpleNamespace(**kw),
            ReliabilityPolicy=SimpleNamespace(RELIABLE="reliable", BEST_EFFORT="best_effort"),
            HistoryPolicy=SimpleNamespace(KEEP_LAST="keep_last"),
            DurabilityPolicy=SimpleNamespace(VOLATILE="volatile"),
            qos_profile_sensor_data="sensor_qos",
        ),
        "std_msgs": SimpleNamespace(msg=SimpleNamespace(String=FakeString, Bool=object, UInt32MultiArray=object)),
        "std_msgs.msg": SimpleNamespace(String=FakeString, Bool=object, UInt32MultiArray=object),
    }
    with patch.dict(sys.modules, fake_ros):
        dev_mod = _load("tianyi_device_shared_fk", "device.py")
        hbm_mod = _load("tianyi_hbm_shared_fk", "head_body_mount.py")

    ros2 = SimpleNamespace(
        ctx_tianyi="ctx0",
        ctx_core="ctx42",
        executor_tianyi=Mock(),
        executor_core=Mock(),
    )
    state = dev_mod.StatePlugin({"publish_joints": False}, "nvidia_desktop", ros2)

    t1, t2 = 10_000_000_000, 10_020_000_000
    def _m(pairs):
        return SimpleNamespace(
            status=[
                SimpleNamespace(name=k, pos=v, speed=0.0, current=0.0, temperature=30.0, error=0)
                for k, v in pairs.items()
            ]
        )

    for stamp, hp in ((t1, 0.0), (t2, 0.2)):
        state._on_motor_status(_m({51: -0.6457, 52: 0.2949}), group="leg", stamp_ns=stamp)
        state._on_motor_status(_m({31: 0.0, 32: 0.6457}), group="waist", stamp_ns=stamp)
        state._on_motor_status(_m({1: 0.0, 2: hp, 3: 0.0}), group="head", stamp_ns=stamp)

    # Even when a sub_node is passed, providing joint_source + accel_source must create ZERO subscriptions.
    fk_sub_node = FakeNode("tianyi_body_mount_tf")
    accel_state = [math.radians(35.0), 10_010_000_000]
    src = hbm_mod.HeadBodyMountSource(
        fk_sub_node, None, "/nvidia_desktop/camera/rgbd/body_mount",
        joint_source=state,
        accel_source=lambda: (accel_state[0], accel_state[1]),
    )
    assert fk_sub_node.subs == []
    assert src._subs == []

    pkt = src.compute_packet(10_010_000_000, "ob_camera_head_color_optical_frame")
    assert pkt["status"] == "available"
    assert abs(math.degrees(math.asin(-pkt["matrix"][2][2])) - (29.35 + math.degrees(0.1))) < 0.2

    # Advisory IMU disagreement still degrades safely via accel_source.
    accel_state[0] = math.radians(5.0)
    bad = src.compute_packet(10_010_000_000, "ob_camera_head_color_optical_frame")
    assert bad["status"] == "unavailable"
    assert "IMU" in bad["reason"]

    # Stale timestamp (>100 ms past last motor sample) reports unavailable.
    stale = src.compute_packet(10_500_000_000, "ob_camera_head_color_optical_frame")
    assert stale["status"] == "unavailable"

    # _TianyiBodyMount wired with both joint_source and accel_source must pass sub_node=None
    # to HeadBodyMountSource so tianyi_body_mount_tf adds ZERO duplicate ROS2 subscriptions.
    rgbd_mod = _load("tianyi_rgbd_shared_mount", "rgbd_camera.py")
    fk_calls = []

    class RecordingHBM:
        def __init__(self, sub_node, pub_node, topic, **kwargs):
            fk_calls.append((sub_node, pub_node, topic, kwargs))

        def compute_packet(self, stamp_ns, child_frame):
            return {"status": "available", "matrix": [[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 1.4], [0, 0, 0, 1]]}

    class FakeRunner:
        def __init__(self, context, node, name, **kwargs):
            self.executor = SimpleNamespace(wakes=0, wake=lambda: setattr(self.executor, "wakes", self.executor.wakes + 1))

        def stop(self, timeout=5):
            pass

    captured = {}

    def fake_bm_init(self, node, root, **kwargs):
        captured.update(kwargs)
        self.node = node
        self.root = root

    with patch.dict(sys.modules, {"rclpy.node": SimpleNamespace(Node=FakeNode),
                                  "head_body_mount": SimpleNamespace(HeadBodyMountSource=RecordingHBM)}), \
         patch.object(rgbd_mod, "_ExecutorRunner", FakeRunner), \
         patch.object(rgbd_mod.BodyMountSource, "__init__", fake_bm_init), \
         patch.object(rgbd_mod.BodyMountSource, "close", lambda self: None):
        mount = rgbd_mod._TianyiBodyMount(
            "ctx",
            SimpleNamespace(create_publisher=lambda *a, **kw: Mock(), destroy_publisher=lambda *a, **kw: True),
            "/nvidia_desktop/camera/rgbd",
            body_frame="base_link",
            joint_source=state,
            accel_source=lambda: (None, 0),
        )
        try:
            mat, source_name = captured["fallback_provider"](10_010_000_000, "ob_camera_head_color_optical_frame")
            assert source_name == "calibrated_joint_fk"
            assert mat[2][3] == 1.4
            assert len(fk_calls) == 1
            sub_node_arg, pub_node_arg, _, fk_kw = fk_calls[0]
            assert sub_node_arg is None
            assert pub_node_arg is None
            assert fk_kw["joint_source"] is state
            assert callable(fk_kw["accel_source"])
            assert mount._runner.executor.wakes == 0
        finally:
            mount.close()


def test_state_plugin_throttles_high_rate_bodyctrl_before_cdr_deserialization():
    if str(ROOT) not in sys.path:
        sys.path.insert(0, str(ROOT))
    repo_root = ROOT.parents[1]
    if str(repo_root) not in sys.path:
        sys.path.insert(0, str(repo_root))

    class FakeString:
        def __init__(self, data=""):
            self.data = data

    subs = {}

    class FakeNode:
        def __init__(self, name, context=None):
            self.name = name

        def create_publisher(self, *args, **kwargs):
            return Mock()

        def create_subscription(self, msg_type, topic, cb, qos, *, raw=False):
            subs[topic] = (msg_type, cb, qos, raw)
            return SimpleNamespace(topic=topic)

    deserialize_calls = []

    def fake_deserialize(raw_bytes, msg_type):
        deserialize_calls.append((raw_bytes, msg_type))
        if msg_type is FakeMotorStatusMsg:
            return SimpleNamespace(
                status=[
                    SimpleNamespace(name=51, pos=-0.5, speed=0.0, current=0.0, temperature=30.0, error=0),
                    SimpleNamespace(name=52, pos=0.2, speed=0.0, current=0.0, temperature=30.0, error=0),
                ]
            )
        return SimpleNamespace(
            wrench=SimpleNamespace(
                force=SimpleNamespace(x=1.0, y=2.0, z=3.0),
                torque=SimpleNamespace(x=0.1, y=0.2, z=0.3),
            )
        )

    class FakeMotorStatusMsg:
        pass

    class FakeWrenchStamped:
        pass

    fake_modules = {
        "rclpy": SimpleNamespace(),
        "rclpy.node": SimpleNamespace(Node=FakeNode),
        "rclpy.qos": SimpleNamespace(
            QoSProfile=lambda **kw: SimpleNamespace(**kw),
            ReliabilityPolicy=SimpleNamespace(RELIABLE="reliable", BEST_EFFORT="best_effort"),
            HistoryPolicy=SimpleNamespace(KEEP_LAST="keep_last"),
            DurabilityPolicy=SimpleNamespace(VOLATILE="volatile"),
        ),
        "rclpy.serialization": SimpleNamespace(deserialize_message=fake_deserialize),
        "std_msgs": SimpleNamespace(msg=SimpleNamespace(String=FakeString, Bool=object, UInt32MultiArray=object)),
        "std_msgs.msg": SimpleNamespace(String=FakeString, Bool=object, UInt32MultiArray=object),
        "bodyctrl_msgs": SimpleNamespace(msg=SimpleNamespace(
            MotorStatusMsg=FakeMotorStatusMsg,
            PowerBatteryStatus=object,
            PowerBoardKeyStatus=object,
        )),
        "bodyctrl_msgs.msg": SimpleNamespace(
            MotorStatusMsg=FakeMotorStatusMsg,
            PowerBatteryStatus=object,
            PowerBoardKeyStatus=object,
        ),
        "geometry_msgs": SimpleNamespace(msg=SimpleNamespace(WrenchStamped=FakeWrenchStamped)),
        "geometry_msgs.msg": SimpleNamespace(WrenchStamped=FakeWrenchStamped),
        "sensor_msgs": SimpleNamespace(msg=SimpleNamespace(JointState=object)),
        "sensor_msgs.msg": SimpleNamespace(JointState=object),
    }

    mono = [100.0]
    with patch.dict(sys.modules, fake_modules):
        dev_mod = _load("tianyi_device_raw_throttle", "device.py")
        ros2 = SimpleNamespace(
            ctx_tianyi="ctx0",
            ctx_core="ctx42",
            executor_tianyi=Mock(),
            executor_core=Mock(),
        )
        state = dev_mod.StatePlugin({"publish_joints": False}, "nvidia_desktop", ros2)
        with patch.object(dev_mod.time, "monotonic", lambda: mono[0]):
            state.start()
            try:
                # All high-rate bodyctrl topics must use raw=True and depth=1.
                for topic in ("/head/status", "/waist/status", "/leg/status", "/arm/status",
                              "/arm_6dof_left", "/arm_6dof_right"):
                    _, _, qos, raw_flag = subs[topic]
                    assert raw_flag is True, f"{topic} must subscribe with raw=True"
                    assert qos.depth == 1, f"{topic} must keep newest-only depth=1"

                # Simulate 500 Hz /leg/status for 100 ms (50 raw packets) -> ~5 decodes (50 Hz).
                _, leg_cb, _, _ = subs["/leg/status"]
                for i in range(50):
                    mono[0] = 100.0 + i * 0.002
                    leg_cb(b"\x00\x01\x00\x00raw-leg")
                leg_decodes = len(deserialize_calls)
                assert 5 <= leg_decodes <= 6

                # Simulate 100 Hz /arm_6dof_left for 1.0 s (100 raw packets) -> ~5 decodes (5 Hz).
                deserialize_calls.clear()
                _, force_cb, _, _ = subs["/arm_6dof_left"]
                for i in range(100):
                    mono[0] = 200.0 + i * 0.01
                    force_cb(b"\x00\x01\x00\x00raw-wrench")
                assert 5 <= len(deserialize_calls) <= 6
                assert state._force_left["fx"] == 1.0
            finally:
                state.stop()


def test_rgbd_imu_extrinsics_cache_and_invalidation():
    import math

    if str(ROOT) not in sys.path:
        sys.path.insert(0, str(ROOT))
    repo_root = ROOT.parents[1]
    if str(repo_root) not in sys.path:
        sys.path.insert(0, str(repo_root))

    mod = _load("tianyi_rgbd_imu_cache", "rgbd_camera.py")

    s = math.sqrt(0.5)
    lookups = []

    class FakeBuffer:
        def __init__(self):
            self.qx = 0.0
            self.tz = 0.01

        def set_transform_static(self, transform, authority):
            pass

        def lookup_transform(self, target, source, stamp):
            lookups.append((target, source, stamp.nanoseconds))
            rot = SimpleNamespace(x=0.0, y=0.0, z=s, w=s) if self.qx == 0.0 else SimpleNamespace(x=s, y=0.0, z=0.0, w=s)
            return SimpleNamespace(
                header=SimpleNamespace(
                    frame_id=target,
                    stamp=SimpleNamespace(sec=stamp.nanoseconds // 10**9, nanosec=stamp.nanoseconds % 10**9),
                ),
                child_frame_id=source,
                transform=SimpleNamespace(
                    rotation=rot,
                    translation=SimpleNamespace(x=0.01, y=0.02, z=self.tz),
                ),
            )

    plugin = mod.RgbdCameraPlugin.__new__(mod.RgbdCameraPlugin)
    plugin.geometry = {"frame_id": "color_optical"}
    plugin._imu_extrinsics_cache = {}
    plugin._imu_tf_generation = 0
    plugin.imu_buffer = FakeBuffer()
    plugin._rclpy_time_cls = SimpleNamespace(
        from_msg=lambda st: SimpleNamespace(nanoseconds=st.sec * 10**9 + st.nanosec)
    )

    def _imu_msg(stamp_ns, frame):
        return SimpleNamespace(
            header=SimpleNamespace(
                frame_id=frame,
                stamp=SimpleNamespace(sec=stamp_ns // 10**9, nanosec=stamp_ns % 10**9),
            )
        )

    mono = [10.0]
    with patch.object(mod.time, "monotonic", lambda: mono[0]):
        # 20 samples at 100 Hz -> only 1 lookup per sensor frame (cache hit for the other 19).
        for i in range(20):
            mono[0] = 10.0 + i * 0.01
            rot_g, tr_g = plugin._imu_extrinsics(_imu_msg(10_000_000_000 + i * 10_000_000, "gyro_optical"))
            rot_a, tr_a = plugin._imu_extrinsics(_imu_msg(10_000_000_000 + i * 10_000_000, "accel_optical"))
        assert len(lookups) == 2
        assert tr_g == [0.01, 0.02, 0.01]

        # Frame change misses cache immediately.
        plugin._imu_extrinsics(_imu_msg(10_300_000_000, "gyro_optical_v2"))
        assert len(lookups) == 3

        # Static TF generation bump invalidates cache immediately.
        plugin.imu_buffer.tz = 0.05
        plugin._imu_tf_generation += 1
        _, tr_updated = plugin._imu_extrinsics(_imu_msg(10_310_000_000, "gyro_optical"))
        assert len(lookups) == 4
        assert tr_updated == [0.01, 0.02, 0.05]

        # TTL expiry refreshes cleanly.
        mono[0] += mod._IMU_EXTRINSICS_CACHE_TTL_S + 0.1
        plugin.imu_buffer.tz = 0.09
        _, tr_refreshed = plugin._imu_extrinsics(_imu_msg(20_500_000_000, "gyro_optical"))
        assert len(lookups) == 5
        assert tr_refreshed == [0.01, 0.02, 0.09]


def test_rgbd_image_raw_prefilters_cdr_before_deserializing_pixels():
    import queue
    import struct

    if str(ROOT) not in sys.path:
        sys.path.insert(0, str(ROOT))
    repo_root = ROOT.parents[1]
    if str(repo_root) not in sys.path:
        sys.path.insert(0, str(repo_root))

    mod = _load("tianyi_rgbd_raw_cdr", "rgbd_camera.py")

    def pack_cdr(stamp_ns: int, *, le: bool = True) -> bytes:
        sec, nsec = stamp_ns // 1_000_000_000, stamp_ns % 1_000_000_000
        if le:
            return b"\x00\x01\x00\x00" + struct.pack("<iI", sec, nsec) + b"\x00" * 16
        return b"\x00\x00\x00\x00" + struct.pack(">iI", sec, nsec) + b"\x00" * 16

    assert mod._cdr_header_stamp_ns(pack_cdr(12_345_678_901, le=True)) == 12_345_678_901
    assert mod._cdr_header_stamp_ns(pack_cdr(12_345_678_901, le=False)) == 12_345_678_901
    assert mod._cdr_header_stamp_ns(b"\x00\x02\x00\x00" + b"\x00" * 16) is None

    def make_info():
        return SimpleNamespace(
            width=640, height=480,
            k=[400.0, 0.0, 320.0, 0.0, 400.0, 240.0, 0.0, 0.0, 1.0],
            d=[0.0] * 5, distortion_model="plumb_bob",
            header=SimpleNamespace(frame_id="optical"),
        )

    plugin = mod.RgbdCameraPlugin.__new__(mod.RgbdCameraPlugin)
    plugin.lock = threading.RLock()
    plugin.imu_lock = threading.RLock()
    plugin.stop_event = threading.Event()
    plugin.running = False
    plugin.registered = True
    plugin.clients = {"color": 0, "depth": 0}
    plugin.client_epochs = {"color": "c", "depth": "d"}
    plugin.infos = {"color": make_info(), "depth": make_info()}
    plugin.geometry = mod.make_geometry(plugin.infos["color"], plugin.infos["depth"], registered=True)
    plugin.signature = tuple(
        (tuple(plugin.infos[k].k), tuple(plugin.infos[k].d), plugin.infos[k].width,
         plugin.infos[k].height, plugin.infos[k].header.frame_id)
        for k in ("color", "depth")
    )
    plugin.pending = queue.Queue(maxsize=1)
    plugin.frame_interval_ns = 125_000_000  # 8 Hz
    plugin.image_streams = {
        k: dict(received=0, last_capture_ns=None, last_arrival_ns=None)
        for k in ("color", "depth")
    }
    monitor_calls = []
    plugin.color_monitor = lambda msg: monitor_calls.append(msg)

    deserialized = []

    def fake_deserialize(raw_bytes, msg_type):
        stamp_ns = mod._cdr_header_stamp_ns(raw_bytes) or 10_000_000_000
        deserialized.append(stamp_ns)
        return SimpleNamespace(
            width=640, height=480,
            header=SimpleNamespace(
                frame_id="optical",
                stamp=SimpleNamespace(sec=stamp_ns // 10**9, nanosec=stamp_ns % 10**9),
            ),
        )

    # 1. Stopped plugin must NEVER deserialize raw images.
    base_ns = 10_000_000_000
    for i in range(10):
        plugin._image_raw("color", pack_cdr(base_ns + i * 33_333_333), object, fake_deserialize)
    assert deserialized == []
    assert len(monitor_calls) == 10

    # 2. Running at 8 Hz with 30 Hz input (30 frames over ~1 s) -> only ~8 deserializations.
    plugin.running = True
    monitor_calls.clear()
    now_ns = [base_ns]
    with patch.object(mod.time, "time_ns", lambda: now_ns[0]):
        for i in range(30):
            capture_ns = base_ns + i * 33_333_333
            now_ns[0] = capture_ns + 5_000_000
            plugin._image_raw("color", pack_cdr(capture_ns), object, fake_deserialize)
            if not plugin.pending.empty():
                plugin.pending.get_nowait()

    assert plugin.image_streams["color"]["received"] == 30
    assert len(monitor_calls) == 30
    assert 7 <= len(deserialized) <= 9


def test_rgbd_worker_does_not_drop_validated_depth_behind_slow_color_publish():
    import queue

    if str(ROOT) not in sys.path:
        sys.path.insert(0, str(ROOT))
    repo_root = ROOT.parents[1]
    if str(repo_root) not in sys.path:
        sys.path.insert(0, str(repo_root))

    mod = _load("tianyi_rgbd_depth_not_dropped", "rgbd_camera.py")

    stamp = 12_345_678_901
    # Frame arrives fresh (470 ms old, within 500 ms cutoff) before publish.
    now_ns = [stamp + 470_000_000]
    published_topics = []

    class FakeCompressedImage:
        def __init__(self):
            self.header = None
            self.format = ""
            self.data = None

    plugin = mod.RgbdCameraPlugin.__new__(mod.RgbdCameraPlugin)
    plugin.lock = threading.RLock()
    plugin.imu_lock = threading.RLock()
    plugin.image_publish_lock = threading.Lock()
    plugin.stop_event = threading.Event()
    plugin.running = True
    plugin.registered = True
    plugin.count = 1
    plugin.capture_tf_wait_s = 0.0
    plugin.clients = {"color": 0, "depth": 0}
    plugin.client_epochs = {"color": "epc", "depth": "epd"}
    plugin.image_streams = {k: dict(received=1, forwarded=0) for k in ("color", "depth")}
    plugin.last_publish_ns = None
    plugin.last_depth_timing = None
    plugin.error = None
    plugin.pending = queue.Queue(maxsize=1)

    k = [400.0, 0.0, 320.0, 0.0, 400.0, 240.0, 0.0, 0.0, 1.0]
    cal = SimpleNamespace(
        width=640, height=480, k=k, d=[0.0] * 5,
        distortion_model="plumb_bob", header=SimpleNamespace(frame_id="head_optical"),
    )
    plugin.geometry = mod.make_geometry(cal, cal, registered=True)
    plugin.body_mount = SimpleNamespace(
        retry_pending=lambda: None,
        wait_for_capture=lambda *a, **kw: None,
        publish=lambda s: published_topics.append(("body_mount", s)),
    )

    def slow_color_publish(msg):
        published_topics.append(("color", mod._stamp(msg)))
        # Simulate slow color bridge write pushing wall clock past 500 ms (530 ms).
        now_ns[0] = stamp + 530_000_000
        return True

    def depth_publish(msg):
        published_topics.append(("depth", mod._stamp(msg)))
        plugin.stop_event.set()
        return True

    plugin.color_pub = SimpleNamespace(publish=slow_color_publish)
    plugin.depth_pub = SimpleNamespace(publish=depth_publish)

    header = SimpleNamespace(
        frame_id="head_optical",
        stamp=SimpleNamespace(sec=stamp // 10**9, nanosec=stamp % 10**9),
    )
    color = SimpleNamespace(
        header=header, encoding="bgr8", width=640, height=480, step=1920,
        data=np.zeros((480, 640, 3), np.uint8).tobytes(),
    )
    depth = SimpleNamespace(
        header=header, encoding="16UC1", is_bigendian=False, width=640, height=480, step=1280,
        data=np.ones((480, 640), "<u2").tobytes(),
    )
    plugin.pending.put({"color": (color, "epc"), "depth": (depth, "epd")})

    with patch.dict(sys.modules, {"sensor_msgs.msg": SimpleNamespace(CompressedImage=FakeCompressedImage)}), \
         patch.object(mod.time, "time_ns", lambda: now_ns[0]):
        plugin._work()

    assert plugin.error is None
    assert published_topics == [("body_mount", stamp), ("color", stamp), ("depth", stamp)]
    assert plugin.image_streams["depth"]["forwarded"] == 1
    assert plugin.last_depth_timing["capture_ns"] == stamp


def test_rgbd_camera_process_pipe_joint_source_and_wiring():
    mod = _load("tianyi_rgbd_proc", "rgbd_camera_process.py")
    src = mod._PipeJointSource()
    assert src.sample_motor_positions("head", 1_000_000_000) == (None, None)

    src.update(1_000_000_000, {"head": {"1": 0.1, "2": -0.2}, "waist": {"31": 0.0}})
    src.update(1_050_000_000, {"head": {"1": 0.3, "2": -0.4}})
    pos, ts = src.sample_motor_positions("head", 1_045_000_000)
    assert ts == 1_050_000_000
    assert pos == {1: 0.3, 2: -0.4}
    # Stale query (> 500 ms away) returns (None, None).
    assert src.sample_motor_positions("head", 2_000_000_000) == (None, None)

    dockerfile = (ROOT / "Dockerfile").read_text(encoding="utf-8")
    assert "rgbd_camera_process.py" in dockerfile
    main_src = (ROOT / "main.py").read_text(encoding="utf-8")
    assert "RgbdCameraProcessProxy" in main_src

    # Verify RgbdCameraProcessProxy exposes every attribute RgbdInputCard.dispatch reads.
    proxy = mod.RgbdCameraProcessProxy.__new__(mod.RgbdCameraProcessProxy)
    proxy.lock = threading.RLock()
    proxy._snapshot = {"running": False, "error": None, "client_epochs": {}}
    assert proxy.running is False
    assert proxy.error is None
    assert proxy.client_epochs == {}
