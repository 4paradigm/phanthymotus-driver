"""Offline tests for RobotEra Q5 D455 `motus.camera/1` declarations."""

from __future__ import annotations

import importlib.util
import math
import queue
import re
import sys
import types
import zlib
from pathlib import Path
from unittest.mock import patch

import numpy as np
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
DEPTH_TOPIC = "/q5/camera/depth"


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
    depth_decl = camera_specs.declare("camera_depth", DEPTH_TOPIC, "image/depth-zlib")[0]

    rgb = parse(rgb_decl)
    depth = parse(depth_decl)

    assert (rgb.width, rgb.height) == (848, 480)
    assert (depth.width, depth.height) == (640, 480)
    assert depth.format == "image/depth-zlib"
    assert rgb.source == "vendor-spec"
    assert depth.source == "vendor-spec"
    assert rgb.id == "robotera/q5/camera_rgb"
    assert depth.id == rgb.id
    assert "realsense/align-to-color" in depth.pipeline
    assert "robotera/q5/depth_to_640x480" in depth.pipeline
    assert depth.vendor["depth_aligned_to"] == "color"
    assert depth.vendor["registration_to_color"] == "registered"
    assert depth.vendor["depth_unit"] == "mm"
    assert depth.vendor["source_size"] == [848, 480]
    assert rgb.half_fov_rad == pytest.approx(math.radians(90.0) / 2.0)
    # Resampling 848x480 -> 640x480 preserves optical FOV (stretches pixels, does not crop).
    assert depth.half_fov_rad == pytest.approx(rgb.half_fov_rad)
    assert depth.half_fov_v_rad == pytest.approx(rgb.half_fov_v_rad)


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

    # Depth scales K horizontally to 640x480 while preserving the exact same FOV.
    depth_runtime = parse(
        camera_specs.declare("camera_depth", DEPTH_TOPIC, "image/depth-zlib", intrinsics=parsed)[0]
    )
    assert depth_runtime.source == "derived-from-K"
    assert depth_runtime.vendor["registration_to_color"] == "registered"
    assert (depth_runtime.width, depth_runtime.height) == (640, 480)
    assert depth_runtime.K[0] == pytest.approx(427.7096252441406 * (640.0 / 848.0))
    assert depth_runtime.K[2] == pytest.approx(426.15582275390625 * (640.0 / 848.0))
    assert depth_runtime.K[4] == pytest.approx(427.1001892089844)
    depth_fov, depth_src = resolve_half_fov(depth_runtime)
    assert depth_src == "derived-from-K"
    assert depth_fov == pytest.approx(derived_h)


def test_encode_depth_zlib_resamples_848x480_to_640x480_nearest_and_preserves_mm():
    src = np.zeros((480, 848), dtype="<u2")
    src[:, :424] = 1500  # 1.5 m on left half
    src[:, 424:] = 3200  # 3.2 m on right half
    src[100, 0] = 0      # invalid zero preserved without interpolation

    # Test padded row stride (step > width * 2) and little-endian encoding.
    padded = np.zeros((480, 848 * 2 + 16), dtype=np.uint8)
    padded[:, : 848 * 2] = src.view(np.uint8)
    compressed = camera_specs.encode_depth_zlib(
        padded.tobytes(), width=848, height=480, step=848 * 2 + 16, is_bigendian=0
    )
    decompressed = zlib.decompress(compressed)
    assert len(decompressed) == 640 * 480 * 2
    out = np.frombuffer(decompressed, dtype="<u2").reshape(480, 640)
    assert out[100, 0] == 0
    assert out[200, 100] == 1500
    assert out[200, 500] == 3200
    # Nearest-neighbor must never invent intermediate values between 1500 and 3200.
    assert set(np.unique(out).tolist()) <= {0, 1500, 3200}

    # Big-endian input is converted to little-endian <u2 on the wire.
    be_src = np.full((480, 640), 2345, dtype=">u2")
    be_zlib = camera_specs.encode_depth_zlib(
        be_src.tobytes(), width=640, height=480, step=640 * 2, is_bigendian=1
    )
    be_out = np.frombuffer(zlib.decompress(be_zlib), dtype="<u2").reshape(480, 640)
    assert int(be_out[0, 0]) == 2345


def test_rectified_ros_camera_info_marks_pinhole_and_nonzero_empty_model_stays_unknown():
    rectified = camera_specs.intrinsics_from_ros_camera_info(
        _d455_ros_msg(d=[0.0, 0.0, 0.0, 0.0, 0.0])
    )
    assert parse(camera_specs.declare("camera_rgb", RGB_TOPIC, "image/jpeg", intrinsics=rectified)[0]).distortion_model == "pinhole"

    # Non-zero distortion coeffs with empty distortion_model must NOT claim pinhole
    unlabeled_distorted = camera_specs.intrinsics_from_ros_camera_info(
        _d455_ros_msg(distortion_model="", d=[-0.05, 0.02, 0.0, 0.0, 0.0])
    )
    assert parse(camera_specs.declare("camera_rgb", RGB_TOPIC, "image/jpeg", intrinsics=unlabeled_distorted)[0]).distortion_model == "unknown"


def test_uppercase_and_non_finite_or_wrong_length_camera_info_handling():
    # Uppercase K/D works
    upper_msg = types.SimpleNamespace(
        width=848, height=480, distortion_model="none",
        K=[427.0, 0.0, 424.0, 0.0, 427.0, 240.0, 0.0, 0.0, 1.0],
        D=[],
    )
    parsed = camera_specs.intrinsics_from_ros_camera_info(upper_msg)
    assert parsed is not None and parsed["fx"] == 427.0

    # Non-finite D drops coeffs safely without throwing away valid K
    nan_d = camera_specs.intrinsics_from_ros_camera_info(_d455_ros_msg(d=[0.0, float("nan"), 0.0]))
    assert nan_d is not None and nan_d["coeffs"] == []

    # Reject wrong-length K
    assert camera_specs.intrinsics_from_ros_camera_info(_d455_ros_msg(k=[427.0] * 10)) is None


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
    assert info.source == "vendor-spec"


def test_camera_worker_and_proxy_preserve_camera_info_despite_media_flooding():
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
    client = worker_mod._WorkerClient(worker._media, worker._camera_info_queue)

    rgb_proxy = worker_mod.CameraProxy({"topic": RGB_TOPIC}, worker, "rgb")
    depth_proxy = worker_mod.CameraProxy({"topic": DEPTH_TOPIC}, worker, "depth")
    pc_proxy = worker_mod.CameraProxy({"topic": "/q5/camera/pointcloud"}, worker, "pointcloud")

    # Pre-stream fallback covers info/start/stop
    for action in ("info", "start", "stop"):
        pre_rgb = parse(rgb_proxy.dispatch(action, {})["camera_info"][0])
        assert pre_rgb.source == "vendor-spec"
        assert (pre_rgb.width, pre_rgb.height) == (848, 480)
    assert "camera_info" not in pc_proxy.dispatch("info", {})

    # Flood _media past maxsize (12) AFTER publishing camera_info: media eviction must NOT lose camera_info
    intrinsics = camera_specs.intrinsics_from_ros_camera_info(_d455_ros_msg())
    client.publish_media({"kind": "camera_info", "intrinsics": intrinsics})
    for idx in range(25):
        client.publish_media({"kind": "rgb", "data": f"frame-{idx}".encode()})

    forwarded = []
    worker.drain(forwarded.append)
    assert [f["kind"] for f in forwarded] == ["rgb"]

    post_rgb = parse(rgb_proxy.dispatch("info", {})["camera_info"][0])
    post_depth = parse(depth_proxy.dispatch("info", {})["camera_info"][0])
    assert post_rgb.source == "derived-from-K"
    assert post_depth.source == "derived-from-K"
    assert (post_depth.width, post_depth.height) == (640, 480)
    assert post_depth.format == "image/depth-zlib"
    assert post_rgb.id == post_depth.id == "robotera/q5/camera_rgb"


def test_camera_worker_handles_null_remote_start_and_missing_topic_safely():
    fake_ctx = types.SimpleNamespace(Queue=lambda maxsize=0: queue.Queue(maxsize=maxsize))
    with patch.object(worker_mod.mp, "get_context", return_value=fake_ctx):
        worker = worker_mod.CameraWorker({"plugins": {"camera_rgb": {"remote_start": None}}})
    assert worker.color_profile() == ""

    # Missing topic must degrade cleanly instead of crashing dispatch
    broken_proxy = worker_mod.CameraProxy({"topic": ""}, worker, "rgb")
    res = broken_proxy.dispatch("info", {})
    assert "camera_info" not in res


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

    assert parse(rgb.dispatch("info", {})["camera_info"][0]).source == "vendor-spec"
    assert parse(depth.dispatch("info", {})["camera_info"][0]).source == "vendor-spec"
    assert "camera_info" not in pc.dispatch("info", {})

    msg = _d455_ros_msg()
    rgb._on_camera_info(msg)
    rgb._on_camera_info(msg)  # duplicate message is ignored (no spam)
    depth._on_camera_info(msg)
    assert len(sent) == 2
    assert all(item["kind"] == "camera_info" for item in sent)
    assert parse(rgb.dispatch("info", {})["camera_info"][0]).source == "derived-from-K"
    assert parse(depth.dispatch("info", {})["camera_info"][0]).source == "derived-from-K"

    # Encode one raw 848x480 16UC1 frame and confirm depth_zlib payload on the wire.
    raw_frame = np.full((480, 848), 1850, dtype="<u2")
    depth._encode_depth(types.SimpleNamespace(
        encoding="16UC1", width=848, height=480, step=848 * 2, is_bigendian=0, data=raw_frame.tobytes()
    ))
    assert sent[-1]["kind"] == "depth_zlib"
    assert (sent[-1]["width"], sent[-1]["height"]) == (640, 480)
    decoded = np.frombuffer(zlib.decompress(sent[-1]["data"]), dtype="<u2").reshape(480, 640)
    assert int(decoded[240, 320]) == 1850

    # Non-default RGB profile propagates to in-process CameraDepthPlugin pre-stream fallback
    # regardless of plugin instantiation order.
    prev_profile = ld._Q5_RGB_COLOR_PROFILE
    try:
        ld._Q5_RGB_COLOR_PROFILE = ""
        depth_first = ld.CameraDepthPlugin({}, "q5", executor, client)
        rgb_640 = ld.CameraRgbPlugin({"remote_start": {"color_profile": "640x480x30"}}, "q5", executor, client)
        rgb_info = parse(rgb_640.dispatch("info", {})["camera_info"][0])
        depth_info = parse(depth_first.dispatch("info", {})["camera_info"][0])
        assert (rgb_info.width, rgb_info.height) == (640, 480)
        assert (depth_info.width, depth_info.height) == (640, 480)
        assert depth_info.format == "image/depth-zlib"
        assert depth_info.half_fov_rad == pytest.approx(rgb_info.half_fov_rad)
    finally:
        ld._Q5_RGB_COLOR_PROFILE = prev_profile
