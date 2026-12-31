"""Offline tests for RobotEra Q5 dynamic `motus.camera_mount/1` (head_body_mount)."""

from __future__ import annotations

import importlib.util
import math
import queue
import sys
import types
from pathlib import Path
from unittest.mock import patch

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
BUNDLE = ROOT / "robotera" / "q5_bundle"
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from common.camera_info import parse  # noqa: E402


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


hbm = _load_q5_module("q5_head_body_mount_test", "head_body_mount.py")
camera_specs = _load_q5_module(
    "q5_camera_specs_mount_test",
    "camera_specs.py",
    extra_stubs={"head_body_mount": hbm},
)
worker_mod = _load_q5_module(
    "q5_camera_worker_mount_test",
    "q5_camera_worker.py",
    extra_stubs={"head_body_mount": hbm, "camera_specs": camera_specs},
)


def _zero_joints(**overrides) -> dict[str, float]:
    out = {name: 0.0 for name in hbm.CHAIN_JOINTS}
    out.update(overrides)
    return out


def _joint_msg(values: dict[str, float]):
    names = list(values.keys())
    positions = [values[k] for k in names]
    return types.SimpleNamespace(name=names, position=positions)


def _navi_mount_topic(vendor: dict) -> str | None:
    """Exact mirror of `actucore/plugins/navi/camera.py:mount_topic()`."""
    mount = vendor.get("body_mount")
    clock = vendor.get("clock_reference")
    if (
        not isinstance(clock, dict)
        or not clock.get("domain_id")
        or clock.get("clock_id") != "host_realtime"
        or clock.get("timestamp_basis") != "host_realtime"
        or vendor.get("timestamp_semantics") != "source_capture_mapped"
        or not isinstance(mount, dict)
        or mount.get("schema") != "motus.camera_mount/1"
        or mount.get("mode") not in ("dynamic", "static")
        or mount.get("length_unit") != "m"
        or mount.get("parent_frame") not in ("base_footprint", "base_link", "body")
        or (mount.get("parent_frame") in ("base_link", "body") and mount.get("origin") != "ground_projected")
        or mount.get("transform_direction") != "body_from_camera"
        or mount.get("child_frame") != vendor.get("frame_id")
        or not all(
            isinstance(v, str) and v
            for v in (
                mount.get("topic"),
                mount.get("epoch"),
                mount.get("version"),
                vendor.get("frame_id"),
                vendor.get("clock_id"),
            )
        )
    ):
        return None
    return mount["topic"]


def _navi_capture_mount(vendor: dict, sample: dict):
    """Exact mirror of `actucore/plugins/navi/camera.py:capture_mount()`."""
    if not _navi_mount_topic(vendor):
        return None
    declared = vendor["body_mount"]
    identity = (
        "schema", "mode", "length_unit", "transform_direction",
        "parent_frame", "child_frame", "epoch", "version",
    )
    if any(sample.get(key) != declared[key] for key in identity):
        return None
    stamp_ns = sample.get("stamp_ns")
    if (
        type(stamp_ns) is not int
        or stamp_ns <= 0
        or sample.get("stamp_source") != "measurement"
        or sample.get("clock_id") != vendor["clock_id"]
    ):
        return None
    if sample.get("status") != "available":
        return None
    mat = np.asarray(sample.get("matrix"), dtype=float)
    if (
        mat.shape != (4, 4)
        or not np.isfinite(mat).all()
        or not np.allclose(mat[3], (0, 0, 0, 1), atol=1e-6)
        or not np.allclose(mat[:3, :3].T @ mat[:3, :3], np.eye(3), atol=1e-5)
        or not math.isclose(float(np.linalg.det(mat[:3, :3])), 1.0, abs_tol=1e-5)
    ):
        return None
    return stamp_ns, mat, (declared.get("accuracy_validated") is True and sample.get("accuracy_validated") is True)


def test_urdf_chain_matches_expected_six_joints_and_zero_pose_geometry():
    chain = hbm.load_urdf_chain()
    revolute = tuple(jname for jname, _, _ in chain if jname is not None)
    assert revolute == hbm.CHAIN_JOINTS

    mat = np.asarray(hbm.compute_body_from_camera(_zero_joints()), dtype=float)
    assert mat.shape == (4, 4)
    assert np.allclose(mat[3], [0, 0, 0, 1], atol=1e-12)
    assert np.allclose(mat[:3, :3].T @ mat[:3, :3], np.eye(3), atol=1e-9)
    assert math.isclose(float(np.linalg.det(mat[:3, :3])), 1.0, abs_tol=1e-9)

    # Zero pose: base_ground_z_m (0.05) + URDF z sum (1.494796) = 1.544796 m.
    assert mat[2, 3] == pytest.approx(hbm.DEFAULT_BASE_GROUND_Z_M + 1.494796, abs=1e-4)
    yaw, pitch_down = hbm.extract_camera_yaw_pitch(mat)
    assert yaw == pytest.approx(0.0, abs=1e-6)
    # URDF head_rs_joint pitch (0.14655 rad) + calibrated bracket offset (0.225 rad).
    expected_zero_pitch = 0.14655 + hbm.DEFAULT_CAMERA_PITCH_OFFSET_RAD
    assert pitch_down == pytest.approx(expected_zero_pitch, abs=1e-5)

    # Zero-offset mode reproduces raw URDF pitch exactly.
    raw_mat = hbm.compute_body_from_camera(_zero_joints(), camera_pitch_offset_rad=0.0)
    _, raw_pitch = hbm.extract_camera_yaw_pitch(raw_mat)
    assert raw_pitch == pytest.approx(0.14655, abs=1e-5)

    # Pitch offset stays in local head sagittal plane under yaw (no phantom roll).
    yawed = np.asarray(
        hbm.compute_body_from_camera(_zero_joints(neck_yaw_joint=0.6)),
        dtype=float,
    )
    yaw_y, pitch_y = hbm.extract_camera_yaw_pitch(yawed)
    assert yaw_y == pytest.approx(0.6, abs=1e-5)
    assert pitch_y == pytest.approx(expected_zero_pitch, abs=1e-5)
    # Optical +X (image right) must remain horizontal (z == 0) under pure yaw+pitch.
    assert abs(yawed[2, 0]) < 1e-6

    with pytest.raises(ValueError, match="camera_pitch_offset_rad"):
        hbm.compute_body_from_camera(_zero_joints(), camera_pitch_offset_rad=2.0)


def test_fk_signs_match_navi_conventions_and_leg_crouch_lowers_camera_height():
    expected_zero_pitch = 0.14655 + hbm.DEFAULT_CAMERA_PITCH_OFFSET_RAD
    # +neck_yaw turns camera LEFT (+yaw in base_link); +neck_pitch pitches DOWN (+pitch_down).
    mat_left_down = hbm.compute_body_from_camera(
        _zero_joints(neck_yaw_joint=0.35, neck_pitch_joint=0.25)
    )
    yaw, pitch_down = hbm.extract_camera_yaw_pitch(mat_left_down)
    assert yaw == pytest.approx(0.35, abs=1e-5)
    assert pitch_down == pytest.approx(expected_zero_pitch + 0.25, abs=1e-5)

    # waist_yaw and neck_yaw add directly along +Z.
    mat_sum = hbm.compute_body_from_camera(
        _zero_joints(waist_yaw_joint=-0.20, neck_yaw_joint=0.50)
    )
    yaw_sum, _ = hbm.extract_camera_yaw_pitch(mat_sum)
    assert yaw_sum == pytest.approx(0.30, abs=1e-5)

    # Squatting with ankle +0.4, knee -0.8, hip +0.4 keeps torso vertical while lowering camera z.
    mat_stand = hbm.compute_body_from_camera(_zero_joints())
    mat_squat = hbm.compute_body_from_camera(
        _zero_joints(ankle_joint=0.40, knee_joint=-0.80, hip_joint=0.40)
    )
    assert mat_squat[2][3] < mat_stand[2][3] - 0.05
    _, pitch_squat = hbm.extract_camera_yaw_pitch(mat_squat)
    assert pitch_squat == pytest.approx(expected_zero_pitch, abs=1e-5)

    # Optical ray [0, 0, z_d] at zero yaw/pitch points forward (+X) and slightly down (-Z).
    p_body = np.asarray(mat_stand)[:3, :3] @ np.array([0.0, 0.0, 2.0]) + np.asarray(mat_stand)[:3, 3]
    assert p_body[0] > 1.8
    assert abs(p_body[1]) < 1e-6
    assert p_body[2] < mat_stand[2][3]


def test_joint_buffer_interpolates_holds_and_degrades_on_stale_or_missing():
    src = hbm.Q5HeadBodyMount(None, "/nvidia_desktop/camera/depth/body_mount", epoch="ep123")
    t1, t2 = 1_798_530_000_000_000_000, 1_798_530_000_020_000_000
    src._on_joint_states(_joint_msg(_zero_joints(neck_yaw_joint=0.0, neck_pitch_joint=0.0)), stamp_ns=t1)
    src._on_joint_states(_joint_msg(_zero_joints(neck_yaw_joint=0.4, neck_pitch_joint=0.2)), stamp_ns=t2)

    # Exact midpoint interpolation -> neck_yaw=0.2, neck_pitch=0.1.
    mid = src.compute_packet(t1 + 10_000_000)
    assert mid["status"] == "available"
    yaw, pitch = hbm.extract_camera_yaw_pitch(mid["matrix"])
    assert yaw == pytest.approx(0.2, abs=1e-5)
    assert pitch == pytest.approx(0.14655 + hbm.DEFAULT_CAMERA_PITCH_OFFSET_RAD + 0.1, abs=1e-5)
    assert src.status()["camera_pitch_offset_rad"] == pytest.approx(hbm.DEFAULT_CAMERA_PITCH_OFFSET_RAD)

    # Within 150 ms bounded head hold -> still available using latest sample.
    hold = src.compute_packet(t2 + 50_000_000)
    assert hold["status"] == "available"
    yaw_h, _ = hbm.extract_camera_yaw_pitch(hold["matrix"])
    assert yaw_h == pytest.approx(0.4, abs=1e-5)

    # Beyond 150 ms hold -> fails closed to unavailable and increments unavailable_packets.
    stale = src.compute_packet(t2 + 300_000_000)
    assert stale["status"] == "unavailable"
    assert "matrix" not in stale
    assert "stale" in stale["reason"]
    assert src.status()["unavailable_packets"] == 1
    assert _navi_capture_mount(
        {
            "frame_id": hbm.DEFAULT_CHILD_FRAME,
            "clock_id": hbm.DEFAULT_CLOCK_ID,
            "timestamp_semantics": "source_capture_mapped",
            "clock_reference": {
                "domain_id": "nvidia_desktop",
                "clock_id": hbm.DEFAULT_CLOCK_ID,
                "timestamp_basis": hbm.DEFAULT_CLOCK_ID,
            },
            "body_mount": src.declaration(),
        },
        stale,
    ) is None

    # Degree-unit mode converts degrees to radians.
    deg_src = hbm.Q5HeadBodyMount(
        None,
        "/q5/camera/depth/body_mount",
        epoch="ep_deg",
        joint_state_position_unit="degrees",
    )
    deg_src._on_joint_states(_joint_msg(_zero_joints(neck_yaw_joint=30.0)), stamp_ns=t1)
    deg_pkt = deg_src.compute_packet(t1)
    assert deg_pkt["status"] == "available"
    yaw_d, _ = hbm.extract_camera_yaw_pitch(deg_pkt["matrix"])
    assert yaw_d == pytest.approx(math.radians(30.0), abs=1e-5)


def test_module_import_does_not_eagerly_parse_urdf():
    fresh = _load_q5_module("q5_head_body_mount_lazy_test", "head_body_mount.py")
    assert fresh._DEFAULT_CHAIN is None
    chain = fresh.default_urdf_chain()
    assert len(chain) == 7
    assert fresh._DEFAULT_CHAIN is chain


def test_camera_specs_and_worker_proxy_satisfy_navi_mount_contract_end_to_end():
    configs = {
        "namespace": "nvidia_desktop",
        "plugins": {
            "camera_rgb": {"topic": "/nvidia_desktop/camera/rgb"},
            "camera_depth": {
                "topic": "/nvidia_desktop/camera/depth",
                "frame_id": "camera_color_optical_frame",
            },
        },
    }
    fake_ctx = types.SimpleNamespace(Queue=lambda maxsize=0: queue.Queue(maxsize=maxsize))
    with patch.object(worker_mod.mp, "get_context", return_value=fake_ctx):
        worker = worker_mod.CameraWorker(configs)

    # Parent proxy and child worker share the exact same generated mount epoch.
    assert worker.mount_epoch() == worker._configs["mount_epoch"]
    assert worker.body_mount_topic() == "/nvidia_desktop/camera/depth/body_mount"

    proxy = worker_mod.CameraProxy({"topic": "/nvidia_desktop/camera/depth"}, worker, "depth")
    # Inject live CameraInfo intrinsics to verify runtime intrinsics do NOT clobber body_mount.
    client = worker_mod._WorkerClient(worker._media, worker._camera_info_queue)
    client.publish_media({
        "kind": "camera_info",
        "intrinsics": {
            "width": 848, "height": 480,
            "fx": 428.29, "fy": 427.68, "ppx": 426.16, "ppy": 245.32,
            "model": "plumb_bob", "coeffs": [-0.055, 0.064, 0.0, 0.0, -0.02],
        },
    })
    worker.drain(lambda _f: None)

    info = proxy.dispatch("info", {})
    decl = info["camera_info"][0]
    parsed = parse(decl)
    assert parsed.source == "derived-from-K"
    vendor = decl["vendor"]
    assert vendor["body_mount_required"] is True
    assert _navi_mount_topic(vendor) == "/nvidia_desktop/camera/depth/body_mount"

    # Child Q5HeadBodyMount built with the shared epoch produces a packet navi accepts.
    now_ns = 1_798_531_000_000_000_000
    child_mount = hbm.Q5HeadBodyMount(
        None,
        worker.body_mount_topic(),
        epoch=worker._configs["mount_epoch"],
        clock_fn=lambda: now_ns,
    )
    child_mount._on_joint_states(_joint_msg(_zero_joints(neck_yaw_joint=-0.25, neck_pitch_joint=0.15)))
    packet = child_mount.compute_packet(now_ns + 5_000_000)
    captured = _navi_capture_mount(vendor, packet)
    assert captured is not None
    cap_ns, cap_mat, validated = captured
    assert cap_ns == now_ns + 5_000_000
    assert validated is False
    yaw, pitch = hbm.extract_camera_yaw_pitch(cap_mat)
    assert yaw == pytest.approx(-0.25, abs=1e-5)
    assert pitch == pytest.approx(0.14655 + hbm.DEFAULT_CAMERA_PITCH_OFFSET_RAD + 0.15, abs=1e-5)

    # Forwarding a depth_zlib frame caches live body_mount_status on parent CameraWorker.
    client.publish_media({
        "kind": "depth_zlib",
        "data": b"compressed",
        "stamp_ns": now_ns + 5_000_000,
        "frame_id": "camera_color_optical_frame",
        "body_mount": packet,
        "body_mount_status": child_mount.status(),
    })
    forwarded = []
    worker.drain(forwarded.append)
    assert len(forwarded) == 1
    assert forwarded[0]["body_mount"]["status"] == "available"
    post_info = proxy.dispatch("info", {})
    assert post_info["body_mount_status"]["status"] == "available"
    assert post_info["body_mount_status"]["last_cam_yaw_deg"] == pytest.approx(-14.32, abs=0.1)
