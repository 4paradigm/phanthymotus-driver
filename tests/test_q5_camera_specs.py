"""Offline tests for RobotEra Q5 D455 `motus.camera/1` declarations."""

from __future__ import annotations

import importlib.util
import math
import queue
import re
import sys
import types
from pathlib import Path
from unittest.mock import patch

import pytest

ROOT = Path(__file__).resolve().parents[1]
BUNDLE = ROOT / "robotera" / "q5_bundle"
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from common.camera_info import parse, resolve_half_fov  # noqa: E402


def _load_q5_module(mod_name: str, filename: str, extra_stubs: dict | None = None):
    sys.path.insert(0, str(BUNDLE))
    try:
        stubs = dict(extra_stubs or {})
        with patch.dict(sys.modules, stubs):
            spec = importlib.util.spec_from_file_location(mod_name, BUNDLE / filename)
            mod = importlib.util.module_from_spec(spec)
            sys.modules[mod_name] = mod
            spec.loader.exec_module(mod)
            return mod
    finally:
        if str(BUNDLE) in sys.path:
            sys.path.remove(str(BUNDLE))


camera_specs = _load_q5_module("q5_camera_specs_test", "camera_specs.py")
worker_mod = _load_q5_module(
    "q5_camera_worker_test",
    "q5_camera_worker.py",
    extra_stubs={"camera_specs": camera_specs},
)

RGB_TOPIC = "/q5/camera/rgb"
DEPTH_TOPIC = "/q5/camera/depth_preview"


def _d455_ros_msg(**overrides):
    data = {
        "width": 848,
        "height": 480,
        "distortion_model": "plumb_bob",
        "k": [
            427.7096252441406, 0.0, 426.15582275390625,
            0.0, 427.1001892089844, 245.31698608398438,
            0.0, 0.0, 1.0,
        ],
        "d": [-0.05558, 0.06428, -0.00023, 0.00008, -0.02096],
    }
    data.update(overrides)
    return types.SimpleNamespace(**data)


def test_fallback_declarations_parse_and_share_optical_identity():
    rgb_decl = camera_specs.declare("camera_rgb", RGB_TOPIC, "image/jpeg")[0]
    depth_decl = camera_specs.declare("camera_depth", DEPTH_TOPIC, "image/jpeg")[0]

    rgb = parse(rgb_decl)
    depth = parse(depth_decl)

    assert (rgb.width, rgb.height) == (848, 480)
    assert (depth.width, depth.height) == (848, 480)
    assert rgb.source == "manual"
    assert depth.source == "manual"
    assert rgb.id == "robotera/q5/camera_rgb"
    assert depth.id == rgb.id
    assert "realsense/align-to-color" in depth.pipeline
    assert depth.vendor["depth_aligned_to"] == "color"
    assert rgb.half_fov_rad == pytest.approx(math.radians(90.0) / 2.0)


def test_unsupported_or_pointcloud_tools_declare_nothing():
    assert camera_specs.declare("camera_pointcloud", "/q5/camera/pointcloud", "sensor/pointcloud") == []
    assert camera_specs.declare("lidar", "/q5/lidar", "sensor/lidar") == []


def test_custom_color_profile_updates_size_and_crops_fov():
    rgb = parse(
        camera_specs.declare("camera_rgb", RGB_TOPIC, "image/jpeg", color_profile="640x480x30")[0]
    )
    assert (rgb.width, rgb.height) == (640, 480)
    assert rgb.half_fov_v_rad == pytest.approx(math.radians(65.0) / 2.0)
    assert rgb.half_fov_rad < math.radians(90.0) / 2.0


def test_runtime_ros_camera_info_replaces_fallback_and_matches_live_q5_fov():
    msg = _d455_ros_msg()
    parsed = camera_specs.intrinsics_from_ros_camera_info(msg)
    assert parsed is not None

    fallback = parse(camera_specs.declare("camera_rgb", RGB_TOPIC, "image/jpeg")[0])
    runtime = parse(camera_specs.declare("camera_rgb", RGB_TOPIC, "image/jpeg", intrinsics=parsed)[0])

    assert runtime.source == "derived-from-K"
    assert (runtime.width, runtime.height) == (848, 480)
    assert runtime.K[0] == pytest.approx(427.7096252441406)
    assert runtime.distortion_model == "unknown"
    assert runtime.vendor["ros_distortion_model"] == "plumb_bob"
    assert len(runtime.D) == 5
    assert runtime.half_fov_rad is None

    derived_h, source = resolve_half_fov(runtime)
    assert source == "derived-from-K"
    assert derived_h == pytest.approx(math.atan(424.0 / 427.7096252441406))
    assert derived_h == pytest.approx(fallback.half_fov_rad, rel=0.05)


def test_rectified_ros_camera_info_marks_pinhole():
    parsed = camera_specs.intrinsics_from_ros_camera_info(
        _d455_ros_msg(d=[0.0, 0.0, 0.0, 0.0, 0.0])
    )
    info = parse(camera_specs.declare("camera_rgb", RGB_TOPIC, "image/jpeg", intrinsics=parsed)[0])
    assert info.distortion_model == "pinhole"


def test_invalid_ros_camera_info_falls_back_conservatively():
    assert camera_specs.intrinsics_from_ros_camera_info(_d455_ros_msg(k=[0.0] * 9)) is None
    assert camera_specs.intrinsics_from_ros_camera_info(_d455_ros_msg(width=0)) is None
    info = parse(
        camera_specs.declare(
            "camera_rgb",
            RGB_TOPIC,
            "image/jpeg",
            intrinsics={"width": 848, "height": 480, "fx": 0.0, "fy": 427.0, "ppx": 424.0, "ppy": 240.0},
        )[0]
    )
    assert info.source == "manual"


def test_camera_worker_and_proxy_surface_camera_info_without_forwarding_media():
    configs = {
        "namespace": "q5",
        "plugins": {
            "camera_rgb": {
                "topic": RGB_TOPIC,
                "remote_start": {"color_profile": "848x480x30"},
            },
            "camera_depth": {"topic": DEPTH_TOPIC},
            "camera_pointcloud": {"topic": "/q5/camera/pointcloud"},
        },
    }
    fake_ctx = types.SimpleNamespace(
        Queue=lambda maxsize=0: queue.Queue(maxsize=maxsize),
    )
    with patch.object(worker_mod.mp, "get_context", return_value=fake_ctx):
        worker = worker_mod.CameraWorker(configs)

    rgb_proxy = worker_mod.CameraProxy({"topic": RGB_TOPIC}, worker, "rgb")
    depth_proxy = worker_mod.CameraProxy({"topic": DEPTH_TOPIC}, worker, "depth")
    pc_proxy = worker_mod.CameraProxy({"topic": "/q5/camera/pointcloud"}, worker, "pointcloud")

    # Pre-stream fallback before CameraInfo arrives
    pre_rgb = parse(rgb_proxy.dispatch("info", {})["camera_info"][0])
    assert pre_rgb.source == "manual"
    assert (pre_rgb.width, pre_rgb.height) == (848, 480)
    assert "camera_info" not in pc_proxy.dispatch("info", {})

    # Worker drains runtime CameraInfo without forwarding it as a media frame
    intrinsics = camera_specs.intrinsics_from_ros_camera_info(_d455_ros_msg())
    worker._media.put({"kind": "camera_info", "intrinsics": intrinsics})
    worker._media.put({"kind": "rgb", "data": b"jpeg"})
    forwarded = []
    worker.drain(forwarded.append)
    assert [f["kind"] for f in forwarded] == ["rgb"]

    post_rgb = parse(rgb_proxy.dispatch("info", {})["camera_info"][0])
    post_depth = parse(depth_proxy.dispatch("info", {})["camera_info"][0])
    assert post_rgb.source == "derived-from-K"
    assert post_depth.source == "derived-from-K"
    assert post_rgb.id == post_depth.id == "robotera/q5/camera_rgb"


def test_dockerfile_copies_camera_specs():
    dockerfile = (BUNDLE / "Dockerfile").read_text(encoding="utf-8")
    copied = set(re.findall(r"^COPY ([A-Za-z0-9_]+\.py) /work/", dockerfile, flags=re.MULTILINE))
    runtime = {p.name for p in BUNDLE.glob("*.py") if not p.name.startswith("test_")}
    assert "camera_specs.py" in copied
    assert copied == runtime


def test_in_process_media_plugins_emit_and_update_camera_info():
    fake_rclpy = types.ModuleType("rclpy")
    fake_rclpy_action = types.ModuleType("rclpy.action")
    fake_rclpy_action.ActionClient = object
    fake_rclpy_node = types.ModuleType("rclpy.node")
    fake_rclpy_node.Node = lambda name: types.SimpleNamespace(name=name)
    fake_rclpy_qos = types.ModuleType("rclpy.qos")
    for cls in ("DurabilityPolicy", "HistoryPolicy", "ReliabilityPolicy"):
        setattr(fake_rclpy_qos, cls, type(cls, (), {"RELIABLE": 1, "BEST_EFFORT": 2, "KEEP_LAST": 1, "VOLATILE": 1}))
    fake_rclpy_qos.QoSProfile = type("QoSProfile", (), {"__init__": lambda self, *a, **kw: None})
    fake_std_srvs = types.ModuleType("std_srvs")
    fake_std_srvs_srv = types.ModuleType("std_srvs.srv")
    fake_std_srvs_srv.Trigger = object
    fake_xbot = types.ModuleType("xbot_common_interfaces")
    fake_xbot_action = types.ModuleType("xbot_common_interfaces.action")
    fake_xbot_action.AudioPlay = object
    fake_xbot_srv = types.ModuleType("xbot_common_interfaces.srv")
    fake_xbot_srv.SetVolume = object
    fake_direct = types.ModuleType("legacy_direct_control")
    fake_direct.ArmControlPlugin = object

    stubs = {
        "audioop": sys.modules.get("audioop") or types.ModuleType("audioop"),
        "rclpy": fake_rclpy,
        "rclpy.action": fake_rclpy_action,
        "rclpy.node": fake_rclpy_node,
        "rclpy.qos": fake_rclpy_qos,
        "std_srvs": fake_std_srvs,
        "std_srvs.srv": fake_std_srvs_srv,
        "xbot_common_interfaces": fake_xbot,
        "xbot_common_interfaces.action": fake_xbot_action,
        "xbot_common_interfaces.srv": fake_xbot_srv,
        "legacy_direct_control": fake_direct,
        "camera_specs": camera_specs,
    }
    ld = _load_q5_module("q5_legacy_device_cam_test", "legacy_device.py", extra_stubs=stubs)
    sent = []
    client = types.SimpleNamespace(publish_media=sent.append)
    executor = types.SimpleNamespace(add_node=lambda _n: None)

    rgb = ld.CameraRgbPlugin({"remote_start": {"color_profile": "848x480x30"}}, "q5", executor, client)
    depth = ld.CameraDepthPlugin({}, "q5", executor, client)
    pc = ld.CameraPointCloudPlugin({}, "q5", executor, client)

    assert parse(rgb.dispatch("info", {})["camera_info"][0]).source == "manual"
    assert parse(depth.dispatch("info", {})["camera_info"][0]).source == "manual"
    assert "camera_info" not in pc.dispatch("info", {})

    msg = _d455_ros_msg()
    rgb._on_camera_info(msg)
    rgb._on_camera_info(msg)  # duplicate message is ignored (no spam)
    assert len(sent) == 1
    assert sent[0]["kind"] == "camera_info"
    assert parse(rgb.dispatch("info", {})["camera_info"][0]).source == "derived-from-K"

