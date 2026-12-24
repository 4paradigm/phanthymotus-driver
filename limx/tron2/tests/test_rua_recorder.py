"""Comprehensive offline tests for the decoupled RUA recorder module, exporter, and audit scripts."""

from __future__ import annotations

import ast
import asyncio
import hashlib
import io
import json
import math
from pathlib import Path
import shutil
import sqlite3
import threading
import time
from types import SimpleNamespace
from unittest.mock import AsyncMock, Mock
import zipfile
import zlib

from fastapi.testclient import TestClient
import numpy as np
from PIL import Image
import pytest

from limx.tron2.rua.core import MotionTrace, active_trace, conversation, create_shell
from limx.tron2.rua.core import events as core_events
from limx.tron2.rua.modules.recorder import (
    DEFAULT_TASK,
    Recorder,
    RecorderError,
    RecorderService,
    export_episode,
    module as recorder_module,
    service as recorder_service,
)
from limx.tron2.rua.modules.recorder.bag_writer import EpisodeBagWriter
from limx.tron2.rua.modules.recorder.cdr import (
    decode_cdr_compressed_image,
    decode_cdr_string,
    encode_cdr_compressed_image,
    encode_cdr_string,
)
from limx.tron2.rua.modules.recorder.contract import (
    CAMERA_FRAME_IDS,
    CAMERA_TOPIC_MAP,
    DEPTH_HEIGHT,
    DEPTH_MSG_FORMAT,
    DEPTH_WIDTH,
    EXPECTED_18D,
    RECORD_TOPICS,
    RGB_MSG_FORMAT,
    TOPIC_ACTION_EEF,
    TOPIC_ACTION_JOINTS,
    TOPIC_HEAD_DEPTH,
    TOPIC_HEAD_RGB,
    TOPIC_STATE_EEF,
    TOPIC_STATE_JOINTS,
    assemble_18d,
    build_action_eef_doc,
    build_action_joints_doc,
    build_camera_info_entry,
    build_state_eef_doc,
    build_state_joints_doc,
    normalize_pose_xyzw,
    raw_gripper_to_norm,
    reorder_ros_joints_to_16,
)
from limx.tron2.rua.modules.recorder.scripts import audit_water, collect_water
from limx.tron2.rua.modules.recorder.service import JOINT_STALE_NS, _telemetry_report, render_depth_preview_png
from limx.tron2.rua.modules.recorder.validator import validate_record_zip


API = "/api/recorder"
FRAME_NS = 66_666_667
RECORDER_DIR = Path(recorder_module.__file__).resolve().parent


# ── Helpers & Offline Fakes ───────────────────────────────────────────────────


def _make_valid_jpeg(w: int = 640, h: int = 480) -> bytes:
    img = Image.new("RGB", (w, h), color=(42, 128, 210))
    buf = io.BytesIO()
    img.save(buf, format="JPEG", quality=75)
    return buf.getvalue()


def _make_valid_depth_zlib(mm_val: int = 650) -> bytes:
    arr = np.full((DEPTH_HEIGHT, DEPTH_WIDTH), mm_val, dtype="<u2")
    arr[0, 0] = 0  # include an invalid pixel while keeping frame valid
    return zlib.compress(arr.tobytes(), level=1)


class Clock:
    epoch = 1_798_000_000_123_456_789
    elapsed = 0
    jump = 0

    def time_ns(self) -> int:
        return self.epoch + self.elapsed + self.jump

    def time(self) -> float:
        return self.time_ns() / 1e9

    def monotonic_ns(self) -> int:
        return self.elapsed

    def monotonic(self) -> float:
        return self.elapsed / 1e9


class FakeController:
    def __init__(self, *, with_transport: bool = False) -> None:
        if with_transport:
            self.transport = SimpleNamespace(
                joints={"q": [0.15] * 16, "dq": [0.01] * 16, "tau": [0.02] * 16},
                grippers={"left": {"opening_raw": 40.0}, "right": {"opening_raw": 80.0}},
                poses={"left": [0.45, 0.2, 0.1, 0.0, 0.0, 0.0, 1.0], "right": [0.45, -0.2, 0.1, 0.0, 0.0, 0.0, 1.0]},
            )

    def get_action_state_snapshot(self):
        return {
            "phase": "moving",
            "motion_active": True,
            "action_source": "tron2_rua_movep_ik",
            "active_action": "move_eef_pose",
            "commanded_gripper_norm": {"left": 0.0, "right": 0.9},
            "commanded_eef_poses": {"left": [0.465, 0.2, 0.1, 0.0, 0.0, 0.0, 1.0], "right": None},
        }


class FakeBridge:
    """In-memory stand-in for the RGBD + telemetry bridge with zero sockets."""

    def __init__(self) -> None:
        self.enabled = True
        self._recording_lease = False
        self._monitor_touched = 0
        self._pair_callback = None
        self._latest_depth: dict[str, bytes] = {}
        self._meta = {
            "cameras": {
                "head": {
                    "serial_number": "SIM-HEAD",
                    "rgb_intrinsics": {"width": 640, "height": 480, "K": [600.0, 0, 320, 0, 600.0, 240, 0, 0, 1]},
                    "depth_intrinsics": {"width": 640, "height": 480, "K": [600.0, 0, 320, 0, 600.0, 240, 0, 0, 1]},
                    "depth_to_color": {"R": [1, 0, 0, 0, 1, 0, 0, 0, 1], "t": [0, 0, 0]},
                }
            }
        }

    def set_recording_lease(self, active: bool) -> None:
        self._recording_lease = bool(active)

    def touch_monitor_lease(self, ttl_s: float = 15.0) -> None:
        self._monitor_touched += 1

    def set_pair_callback(self, cb) -> None:
        self._pair_callback = cb

    def wait_stream_ready(self, timeout_s: float = 0.0) -> bool:
        return True

    def get_metadata(self):
        return dict(self._meta)

    def get_latest_depth_zlib(self, cam_name: str, *, max_age_s: float = 5.0):
        return self._latest_depth.get(cam_name)

    def status(self):
        return {
            "enabled": self.enabled,
            "connected": True,
            "mode": "stream" if self._recording_lease else "telemetry",
            "telemetry_hz": 30.0,
            "cameras": {
                c: {"streaming": True, "hz": 15.0} for c in ("head", "left_wrist", "right_wrist")
            },
            "last_error": None,
        }

    def get_latest_telemetry(self, *, max_age_s: float = 2.0):
        return dict(
            joint_states={"position": [0.1] * 16, "velocity": [0.2] * 16, "effort": [0.3] * 16},
            joint_command={"position": [0.6] * 16},
            gripper_state={"position": [50.0, 90.0]},
            left_ee_pose={"pose": [0.45, 0.2, 0.1, 0.0, 0.0, 0.0, 1.0]},
            right_ee_pose={"pose": [0.45, -0.2, 0.1, 0.0, 0.0, 0.0, 1.0]},
        )

    def emit(self, recv_ns: int) -> None:
        for camera in ("head", "left_wrist", "right_wrist"):
            width = 640 if camera == "head" else 848
            depth = _make_valid_depth_zlib()
            self._latest_depth[camera] = depth
            if self._pair_callback is not None:
                self._pair_callback(
                    camera,
                    recv_ns - 3_000_000,
                    recv_ns - 2_000_000,
                    width,
                    480,
                    _make_valid_jpeg(width),
                    depth,
                    recv_ns,
                )


class TimestampedBridge(FakeBridge):
    def get_latest_telemetry(self, *, max_age_s: float = 2.0):
        samples = super().get_latest_telemetry(max_age_s=max_age_s)
        now = recorder_service.time.time_ns()
        for stream, data in samples.items():
            if stream in ("joint_command", "joint_states"):
                data["name"] = [name for name in EXPECTED_18D if "gripper" not in name]
            data.update(recv_ns=now - 2_000_000, stamp_ns=now - 3_000_000)
        return dict(samples, bridge_ts_ns=now)


class ProvenanceBridge(FakeBridge):
    """Bridge snapshots with a body clock deliberately unrelated to host wall clock."""

    def __init__(self) -> None:
        super().__init__()
        self.max_age_s: float | None = None
        self.packet = super().get_latest_telemetry(max_age_s=1.0)
        self.packet["bridge_ts_ns"] = 90_000_000_000
        self.packet["left_ee_pose_cmd"] = {"pose": [0.46, 0.2, 0.1, 0.0, 0.0, 0.0, 1.0]}
        for msg in self.packet.values():
            if isinstance(msg, dict):
                msg.update(recv_ns=89_997_000_000, stamp_ns=12_345_000_000)
        for key in ("joint_states", "joint_command"):
            self.packet[key]["name"] = [n for n in EXPECTED_18D if not n.endswith("_gripper")]

    def get_latest_telemetry(self, *, max_age_s: float = 2.0):
        self.max_age_s = max_age_s
        return self.packet


def _verified_receipt():
    return dict(
        status="completed",
        data=dict(
            arm="left",
            released=True,
            grasp="empty",
            phase="verify",
            verification=dict(status="verified"),
            after=[{"level": "upper", "top_mm": [665.0, 120.0, -50.0]}],
            plan=dict(pick_tcp_mm=[450.0, 120.0, -300.0], landing_mm=[665.0, 120.0, -200.0]),
        ),
    )


# ── 1. Decoupling & Public-Repo Hygiene ───────────────────────────────────────


def test_decoupled_imports_and_public_repo_hygiene() -> None:
    forbidden_tokens = ("X-RUA-Control", "10.110.11.198", "DACH_TRON2A_379", "zhangyiqun")
    for path in sorted(RECORDER_DIR.rglob("*")):
        if not path.is_file() or "__pycache__" in path.parts:
            continue
        text = path.read_text(encoding="utf-8")
        for token in forbidden_tokens:
            assert token not in text, f"Forbidden token {token!r} found in {path}"
        if path.suffix != ".py":
            continue
        tree = ast.parse(text, filename=str(path))
        for node in ast.walk(tree):
            if isinstance(node, ast.Import):
                for alias in node.names:
                    assert "modules.robot" not in alias.name
                    assert "modules.agent" not in alias.name
                    assert "modules.tools" not in alias.name
            elif isinstance(node, ast.ImportFrom):
                mod = node.module or ""
                assert "modules.robot" not in mod, f"Sibling import in {path}: {mod}"
                assert "modules.agent" not in mod, f"Sibling import in {path}: {mod}"
                assert "modules.tools" not in mod, f"Sibling import in {path}: {mod}"
                assert "modules.models" not in mod, f"Sibling import in {path}: {mod}"
                assert "modules.harness" not in mod, f"Sibling import in {path}: {mod}"
                if node.level >= 2 and mod and not mod.startswith("core"):
                    # Only ..module / ..export_episode (within recorder/) or ...core allowed
                    assert path.parent.name == "scripts" and mod in ("module", "export_episode"), (
                        f"Unexpected relative import level={node.level} mod={mod!r} in {path}"
                    )

    assert collect_water.DEFAULT_BASE_URL == "http://127.0.0.1:15795"
    assert collect_water.choose_point(1, None, set()) == (438, 85)
    collect_water.check_path(collect_water.SIDE, collect_water.HOME, [438.0, 85.0, -195.0])


# ── 2. CDR Encoding & Contract Helpers ────────────────────────────────────────


def test_cdr_roundtrip_alignment_joint_mapping_and_gripper_polarity() -> None:
    s_in = json.dumps({"hello": "tron2", "中文": True, "values": [0.1, 0.2]}, ensure_ascii=False)
    assert decode_cdr_string(encode_cdr_string(s_in)) == s_in

    jpeg = _make_valid_jpeg(64, 48)
    # Test all 4 modulo-4 frame_id/format lengths to verify CDR 4-byte padding.
    for fid in ("a", "ab", "abc", "abcd", "tron2_head_camera"):
        for fmt in ("j", "jp", "jpe", RGB_MSG_FORMAT):
            c_cdr = encode_cdr_compressed_image(
                sec=1796907222,
                nanosec=123456789,
                frame_id=fid,
                fmt=fmt,
                data=jpeg,
            )
            assert decode_cdr_compressed_image(c_cdr) == (1796907222, 123456789, fid, fmt, jpeg)

    # Shuffled legacy Tron2_ros2.py joint names map cleanly into canonical 16-axis -> 18D order.
    legacy = [
        ("head_yaw_Joint", 0.16),
        ("abad_L_Joint", 0.01),
        ("hip_L_Joint", 0.02),
        ("yaw_L_Joint", 0.03),
        ("knee_L_Joint", 0.04),
        ("wrist_yaw_L_Joint", 0.05),
        ("wrist_pitch_L_Joint", 0.06),
        ("wrist_roll_L_Joint", 0.07),
        ("abad_R_Joint", 0.08),
        ("hip_R_Joint", 0.09),
        ("yaw_R_Joint", 0.10),
        ("knee_R_Joint", 0.11),
        ("wrist_yaw_R_Joint", 0.12),
        ("wrist_pitch_R_Joint", 0.13),
        ("wrist_roll_R_Joint", 0.14),
        ("head_pitch_Joint", 0.15),
    ]
    q16 = reorder_ros_joints_to_16([k for k, _ in legacy], [v for _, v in legacy])
    assert q16 == [round(i * 0.01, 2) for i in range(1, 17)]

    # Gripper polarity: opening_0_closed_1_open
    assert raw_gripper_to_norm(0.0) == 0.0
    assert raw_gripper_to_norm(50.0) == pytest.approx(0.5)
    assert raw_gripper_to_norm(100.0) == 1.0
    v18 = assemble_18d(q16, raw_gripper_to_norm(35.0), raw_gripper_to_norm(80.0))
    assert len(v18) == 18
    assert v18[7] == pytest.approx(0.35)
    assert v18[15] == pytest.approx(0.80)
    assert v18[16] == pytest.approx(0.15)
    assert v18[17] == pytest.approx(0.16)

    # Quaternion normalization and bool rejection
    normed = normalize_pose_xyzw([0.4, 0.1, -0.2, 0.0, 0.0, 0.0, 2.0])
    assert normed == [0.4, 0.1, -0.2, 0.0, 0.0, 0.0, 1.0]
    assert normalize_pose_xyzw([0.4, 0.1, -0.2, 0.0, 0.0, 0.0, 0.0])[3:] == [0.0, 0.0, 0.0, 1.0]
    with pytest.raises(ValueError):
        normalize_pose_xyzw([True, 0.1, -0.2, 0.0, 0.0, 0.0, 1.0])

    # Camera info builder
    head_rgb = build_camera_info_entry(RECORD_TOPICS[0], None)
    assert head_rgb["schema"] == "motus.camera/1" and head_rgb["source"] == "unknown"
    head_dep = build_camera_info_entry(RECORD_TOPICS[3], {"depth_intrinsics": {"K": [1] * 9}})
    assert head_dep["depth_unit"] == "mm" and head_dep["source"] == "tron2_realsense_10.192.1.4"


# ── 3. 10-Stream ROS 2 Bag Writing, Trimming & Validation ─────────────────────


def test_validator_rejects_bad_depth_and_skew(tmp_path: Path) -> None:
    writer = EpisodeBagWriter(work_dir=tmp_path / "work", output_dir=tmp_path / "out", task="验证非法深度帧拦截")
    now_ns = time.time_ns()
    bad_zero_depth = zlib.compress(np.zeros((DEPTH_HEIGHT, DEPTH_WIDTH), dtype="<u2").tobytes(), level=1)
    writer.write(
        TOPIC_HEAD_RGB,
        now_ns,
        encode_cdr_compressed_image(sec=1, nanosec=0, frame_id="tron2_head_camera", fmt=RGB_MSG_FORMAT, data=_make_valid_jpeg()),
    )
    writer.write(
        TOPIC_HEAD_DEPTH,
        now_ns + 100_000_000,
        encode_cdr_compressed_image(sec=1, nanosec=100_000_000, frame_id="top_depth_optical_frame", fmt=DEPTH_MSG_FORMAT, data=bad_zero_depth),
    )
    zip_path, _ = writer.save()
    report = validate_record_zip(zip_path)
    assert report["passed"] is False
    joined = "\n".join(report["errors"])
    assert "all_invalid=1" in joined
    assert "sync /limx_tron2/camera<->/limx_tron2/camera_depth" in joined


@pytest.fixture
def service(tmp_path: Path):
    rec = RecorderService(tmp_path / "recorder", FakeController(), FakeBridge())
    rec.start()
    try:
        yield rec
    finally:
        rec.stop()


@pytest.mark.parametrize("trim", [False, True])
def test_reception_window_keeps_only_movement_and_original_timestamps(service: RecorderService, tmp_path: Path, trim: bool) -> None:
    recording = service.start_recording(task="从低台送水", conversation_id="conv_test")
    assert recording["state"] == "recording" and service.bridge._recording_lease
    start = time.time_ns() + 1
    service.bridge.emit(start - 1)
    service.bridge.emit(start)
    time.sleep(0.17)
    end = time.time_ns()
    service.bridge.emit(end)
    service.bridge.emit(end + 1)
    motion = dict(direction="upper", verification="verified", first_command_ns=start, settled_ns=end)
    result = service.save_recording(start_ns=start, end_ns=end, motion=motion) if trim else service.save_recording()
    assert result["validation"]["passed"], result["validation"]
    assert not service.bridge._recording_lease
    assert service.bridge._pair_callback is None
    assert not list(service.tmp_dir.iterdir())
    assert service.status()["state"] == "idle"
    assert service.list_records() == [result["record"]]
    filename = result["record"]["filename"]
    path = service.get_record_path(filename)
    assert validate_record_zip(path) == result["validation"]

    with zipfile.ZipFile(path) as archive:
        assert archive.testzip() is None
        assert sorted(archive.namelist()) == ["bag_0.db3", "manifest.json", "metadata.yaml"]
        manifest = json.loads(archive.read("manifest.json"))
        metadata = archive.read("metadata.yaml").decode()
        db = tmp_path / "copy.db3"
        db.write_bytes(archive.read("bag_0.db3"))

    assert manifest["trimmed"] == trim
    assert manifest["task"] == "从低台送水" and manifest["conversation_id"] == "conv_test"
    assert len(manifest["topics"]) == len(RECORD_TOPICS) == 10
    if trim:
        assert (manifest["started_at_ns"], manifest["ended_at_ns"]) == (start, end)
        assert manifest["motion"] == motion
        assert manifest["duration_ns"] == end - start
        assert f"nanoseconds_since_epoch: {start}" in metadata
        assert f"nanoseconds: {end - start}" in metadata

    con = sqlite3.connect(db)
    try:
        assert con.execute("PRAGMA integrity_check").fetchone() == ("ok",)
        assert con.execute("PRAGMA freelist_count").fetchone() == (0,)
        assert con.execute("SELECT COUNT(*) FROM messages").fetchone()[0] == manifest["total_written"]
        for tid, name in con.execute("SELECT id, name FROM topics"):
            rows = con.execute("SELECT timestamp, data FROM messages WHERE topic_id=? ORDER BY timestamp", (tid,)).fetchall()
            assert rows
            if trim:
                assert all(start <= t <= end for t, _ in rows)
            if "camera" in name:
                assert [t for t, _ in rows] == ([start, end] if trim else [start - 1, start, end, end + 1])
                for t, raw in rows:
                    sec, nsec, *_ = decode_cdr_compressed_image(raw)
                    assert sec * 10**9 + nsec == t - (2_000_000 if name.endswith("_depth") else 3_000_000)
            if name == TOPIC_ACTION_JOINTS:
                assert manifest["phase_counts"] == dict(moving=len(rows), settling=0, idle=0)
                for t, raw in rows:
                    cmd = json.loads(decode_cdr_string(raw))
                    assert cmd["stamp_ms"] == t // 1_000_000
                    assert cmd["values"] == [0.6] * 7 + [0.0] + [0.6] * 7 + [0.9, 0.6, 0.6]
    finally:
        con.close()


def test_bridge_failure_discard_and_depth_preview(service: RecorderService) -> None:
    service.bridge.wait_stream_ready = lambda timeout_s: False
    with pytest.raises(RecorderError, match="桥接"):
        service.start_recording(task="水")
    assert not service.bridge._recording_lease and not service.is_recording()

    service.start_recording(task="水", require_bridge_ready=False)
    with pytest.raises(RecorderError, match="已有录制"):
        service.start_recording(task="其他")
    for a, b in ((None, 10), (1, None), (1, 1), (1, False), (3.0, 4)):
        with pytest.raises(RecorderError, match="起止时间"):
            service.save_recording(start_ns=a, end_ns=b)
        assert service.is_recording()

    assert service.discard_recording()["state"] == "discarded"
    assert not service.is_recording() and not service.bridge._recording_lease
    assert not list(service.tmp_dir.iterdir()) and not list(service.data_dir.glob("*.zip"))

    # Missing camera archive fails validation without fabricating frames; path traversal rejected.
    service.start_recording(task="水", require_bridge_ready=False)
    result = service.save_recording()
    assert not result["validation"]["passed"] and result["validation"]["errors"]
    assert service.get_record_path(result["record"]["filename"]).is_file()
    with pytest.raises(RecorderError):
        service.get_record_path("../other.zip")

    # Depth preview PNG rendering
    png = render_depth_preview_png(_make_valid_depth_zlib(720))
    assert png.startswith(b"\x89PNG\r\n\x1a\n")
    with Image.open(io.BytesIO(png)) as img:
        assert img.size == (320, 240)


# ── 4. Telemetry Source Selection & Provenance Reporting ──────────────────────


@pytest.fixture
def prov_service(tmp_path: Path):
    svc = RecorderService(tmp_path / "recorder", FakeController(with_transport=True), ProvenanceBridge())
    svc.start()
    try:
        yield svc
    finally:
        svc.stop()


@pytest.mark.parametrize("key", ["joint_states", "joint_command"])
@pytest.mark.parametrize("fault", ["missing", "stale", "nonfinite"])
def test_check_before_start_fails_without_fresh_firmware_targets(prov_service: RecorderService, key: str, fault: str) -> None:
    packet = prov_service.bridge.packet
    if fault == "missing":
        del packet[key]
    elif fault == "stale":
        packet[key]["recv_ns"] = packet["bridge_ts_ns"] - JOINT_STALE_NS - 1
    else:
        packet[key]["position"][2] = float("nan")
    with pytest.raises(RecorderError, match=key):
        prov_service.start_recording(task="送水", automatic=True)
    assert not prov_service.is_recording() and not prov_service.bridge._recording_lease
    assert prov_service.bridge.max_age_s == JOINT_STALE_NS / 1e9
    assert not list(prov_service.tmp_dir.iterdir())


def test_manual_ws_and_legacy_fallback_vs_automatic_strict(prov_service: RecorderService) -> None:
    del prov_service.bridge.packet["joint_command"]
    sample = prov_service._read_robot_kinematics_and_action()
    assert prov_service.bridge.max_age_s == 2.0
    assert sample["values_action_18"][:7] == sample["values_state_18"][:7]
    with pytest.raises(RecorderError, match="joint_command"):
        prov_service._read_robot_kinematics_and_action(automatic=True)

    # Full WS fallback when bridge returns None in manual mode.
    prov_service.bridge.packet = None
    ws_sample = prov_service._read_robot_kinematics_and_action(automatic=False)
    assert ws_sample is not None and ws_sample["telemetry_source"] == "tron2_ws_fallback"
    assert ws_sample["values_state_18"][7] == pytest.approx(0.4)


def test_sources_clock_domains_and_trimmed_failures(prov_service: RecorderService) -> None:
    sample = prov_service._read_robot_kinematics_and_action(automatic=True)
    assert sample["values_action_18"][:8] == [0.6] * 7 + [0.0]
    assert sample["values_state_18"][:8] == [0.1] * 7 + [0.5]
    assert sample["left_eef_cmd"][0] == 0.465
    frame = sample["evidence"]
    assert frame["sources"]["action_joints"] == "/joint_command"
    assert frame["sources"]["left_eef"] == "request_movep"
    assert frame["sources"]["right_eef"] == "measured_hold"
    assert frame["sources"]["left_gripper"] == "controller"

    t = time.time_ns()
    events = [(t - 1, {"error": "missing_joint_command"}), (t, frame), (t + 1, {"error": "sampling_error"})]
    report = _telemetry_report(events, t, t, "left")
    assert report["passed"] and report["frames"] == report["moving_frames"] == 1
    assert report["max_bridge_age_ns"]["joint_command"] == 3_000_000
    assert report["max_moving_tracking_error_rad"] == 0.5
    assert not report["flags"]

    report_wide = _telemetry_report(events, t - 1, t + 1, "left")
    assert not report_wide["passed"]
    assert report_wide["errors"] == {"missing_joint_command": 1, "sampling_error": 1}


def test_slow_gripper_flagged_and_stalled_joints_rejected(prov_service: RecorderService) -> None:
    packet = prov_service.bridge.packet
    frames = []
    for i in range(7):
        packet["bridge_ts_ns"] += FRAME_NS
        for key, msg in packet.items():
            if isinstance(msg, dict) and key != "gripper_state":
                msg["recv_ns"] += FRAME_NS
        snap = prov_service._read_robot_kinematics_and_action(automatic=True)
        frames.append((i * FRAME_NS, snap["evidence"]))
    report = _telemetry_report(frames, 0, 500_000_000, "left")
    assert report["passed"] and not report["errors"]
    assert report["flags"]["gripper_state.stale"] > 0
    assert report["flags"]["joint_command.header_not_advancing"] == 6
    assert report["max_unchanged_receive_ns"]["joint_command"] == 0

    repeated = [(t, frames[0][1]) for t, _ in frames]
    report_rep = _telemetry_report(repeated, 0, 500_000_000, "left")
    assert not report_rep["passed"]
    assert report_rep["errors"]["joint_command.stale"] > 0
    assert report_rep["errors"]["joint_states.stale"] > 0


def test_gripper_and_movep_target_attribution(prov_service: RecorderService) -> None:
    action = prov_service.controller.get_action_state_snapshot()
    action["action_source"] = "tron2_rua_gripper"
    prov_service.controller.get_action_state_snapshot = lambda: action
    sample = prov_service._read_robot_kinematics_and_action(automatic=True)
    assert sample["left_eef_cmd"][0] == 0.46
    assert sample["evidence"]["sources"]["left_eef"] == "/left_arm/ee_pose_cmd"
    action["commanded_gripper_norm"]["left"] = None
    frame = prov_service._read_robot_kinematics_and_action(automatic=True)["evidence"]
    report = _telemetry_report([(1, frame)], 1, 2, "left")
    assert not report["passed"] and report["errors"]["missing_gripper_target"] == 1

    action2 = FakeController().get_action_state_snapshot()
    action2["commanded_eef_poses"]["left"] = None
    prov_service.controller.get_action_state_snapshot = lambda: action2
    del prov_service.bridge.packet["left_ee_pose_cmd"]
    frame2 = prov_service._read_robot_kinematics_and_action(automatic=True)["evidence"]
    report2 = _telemetry_report([(1, frame2)], 1, 2, "left")
    assert not report2["passed"] and report2["errors"]["missing_movep_target"] == 1


@pytest.mark.parametrize("stale", [False, True])
def test_automatic_zip_contains_per_frame_evidence_and_window_report(prov_service: RecorderService, tmp_path: Path, stale: bool) -> None:
    prov_service.start_recording(task="送水", automatic=True)
    if stale:
        prov_service.bridge.packet["joint_command"]["recv_ns"] -= JOINT_STALE_NS
    start = time.time_ns()
    prov_service.bridge.emit(start)
    time.sleep(0.16)
    end = time.time_ns()
    prov_service.bridge.emit(end)
    result = prov_service.save_recording(
        start_ns=start,
        end_ns=end,
        motion=dict(direction="upper", verification="verified", arm="left", first_command_ns=start, settled_ns=end),
    )
    assert result["record"]["validation_passed"] is not stale, result["validation"]
    assert prov_service.validate_record(result["record"]["filename"])["passed"] is not stale
    with zipfile.ZipFile(prov_service.get_record_path(result["record"]["filename"])) as archive:
        manifest = json.loads(archive.read("manifest.json"))
        db = tmp_path / "copy.db3"
        db.write_bytes(archive.read("bag_0.db3"))
    report = manifest["motion"]["telemetry"]
    assert report["passed"] is not stale
    assert report["moving_frames"] == manifest["phase_counts"]["moving"]
    if stale:
        assert report["errors"]["joint_command.stale"] == report["frames"]
    con = sqlite3.connect(db)
    try:
        rows = con.execute(
            "SELECT data FROM messages JOIN topics ON messages.topic_id=topics.id WHERE topics.name=?",
            (TOPIC_ACTION_JOINTS,),
        ).fetchall()
        assert len(rows) == report["frames"] > 0
        for (raw,) in rows:
            payload = json.loads(decode_cdr_string(raw))
            assert payload["telemetry"]["streams"]["joint_command"]["recv_ns"] == prov_service.bridge.packet["joint_command"]["recv_ns"]
            assert payload["telemetry"]["sources"]["action_joints"] == "/joint_command"
    finally:
        con.close()


# ── 5. MotionTrace, Recorder.upper() Hook & FastAPI Routes ────────────────────


@pytest.fixture
def rig(tmp_path: Path, monkeypatch):
    monkeypatch.setattr(
        recorder_module,
        "shutil",
        SimpleNamespace(disk_usage=lambda path: SimpleNamespace(free=8 * 1024**3)),
    )
    bridge = TimestampedBridge()
    controller = FakeController()
    recorder = Recorder(tmp_path / "recorder", controller, bridge)
    with TestClient(create_shell([recorder.module()])) as client:
        yield recorder, client
    assert not bridge._recording_lease and bridge._pair_callback is None


def _arm(client: TestClient) -> None:
    response = client.post(API + "/auto", json={"enabled": True, "task": " 送水 "})
    assert response.status_code == 200 and response.json()["task"] == "送水"


def _check_idle(recorder: Recorder) -> None:
    svc = recorder.service
    assert not recorder.lock.locked() and not svc.is_recording()
    assert not svc.bridge._recording_lease and svc.bridge._pair_callback is None
    assert not list(svc.tmp_dir.iterdir())


def test_verified_upper_crops_to_commands_and_stillness(rig, monkeypatch) -> None:
    recorder, client = rig
    _arm(client)
    svc = recorder.service
    ticks, motion_clock = Clock(), Clock()
    finished = threading.Event()
    ticks.elapsed = -FRAME_NS
    monkeypatch.setattr(recorder_service, "time", ticks)
    monkeypatch.setattr(core_events, "time", motion_clock)
    start, end = ticks.epoch, ticks.epoch + 14 * FRAME_NS

    def advance(_timeout):
        ticks.elapsed += FRAME_NS
        if ticks.time_ns() > end + FRAME_NS:
            ticks.elapsed += 560_000_000
            svc._ticker_stop.set()
            finished.set()

    monkeypatch.setattr(svc._ticker_stop, "wait", advance)

    async def execute():
        assert svc.is_recording() and recorder.state == "recording"
        assert await asyncio.to_thread(finished.wait, 2)
        assert client.post(API + "/auto", json={"enabled": False}).status_code == 409
        trace = active_trace.get()
        assert trace is not None
        motion_clock.elapsed = FRAME_NS
        trace.sent()
        motion_clock.elapsed = 7 * FRAME_NS
        trace.sent()
        motion_clock.elapsed = 13 * FRAME_NS
        still = motion_clock.monotonic()
        motion_clock.elapsed += 560_000_000
        trace.settled(still)
        for ts in [start - 1, *range(start, end + 1, FRAME_NS), end + 1]:
            svc.bridge.emit(ts)
        return _verified_receipt()

    token = conversation.set("conversation-1")
    try:
        result = asyncio.run(recorder.upper(execute))
    finally:
        conversation.reset(token)

    record = result["data"]["recording"]
    assert record["state"] == "saved" and record["validation_passed"]
    _check_idle(recorder)
    assert recorder.state == "armed"

    (entry,) = client.get(API + "/records").json()["records"]
    assert entry["episode_id"] == record["episode_id"]
    path = API + "/records/" + record["filename"]
    with zipfile.ZipFile(io.BytesIO(client.get(path).content)) as z:
        manifest = json.loads(z.read("manifest.json"))
    assert manifest["trimmed"] and manifest["task"] == "送水"
    assert manifest["conversation_id"] == "conversation-1"
    assert (manifest["started_at_ns"], manifest["ended_at_ns"]) == (start, end)
    motion = manifest["motion"]
    assert (motion["direction"], motion["verification"], motion["arm"]) == ("upper", "verified", "left")
    assert motion["first_command_ns"] == start + FRAME_NS and motion["last_command_ns"] == start + 7 * FRAME_NS
    assert motion["settled_ns"] + FRAME_NS == end < motion["confirmed_ns"]
    assert motion["segments"] == 2 and motion["after"] == result["data"]["after"]
    assert motion["telemetry"]["passed"] and motion["telemetry"]["frames"] == 15
    for topic in manifest["topics"]:
        assert start <= topic["first_recv_ns"] <= topic["last_recv_ns"] <= end
        assert topic["written"] == 15

    audit = export_episode.inspect_archive(svc.get_record_path(record["filename"]))
    assert audit["total_written"] == 150 and audit["max_end_gap_ns"] == audit["max_start_gap_ns"] == 0
    assert client.post(path + "/validate").json()["passed"]


def test_disabled_auto_never_starts_and_routes_require_no_control_header(rig) -> None:
    recorder, client = rig
    # Static frontend assets are served by shell
    assert client.get("/tabs/recorder/index.js").status_code == 200
    assert client.get("/tabs/recorder/style.css").status_code == 200

    # Status always returns can_control=True with no special header
    st = client.get(API + "/status?monitor=1")
    assert st.status_code == 200
    assert st.json()["can_control"] is True
    assert recorder.service.bridge._monitor_touched >= 1

    # Camera info & depth preview routes
    info = client.get(API + "/camera-info")
    assert info.status_code == 200 and "bridge" in info.json() and "metadata" in info.json()
    assert client.get(API + "/preview/head/depth.png").status_code == 503
    assert client.get(API + "/preview/unknown/depth.png").status_code == 400
    recorder.service.bridge.emit(time.time_ns())
    dep = client.get(API + "/preview/top/depth.png")
    assert dep.status_code == 200 and dep.headers["content-type"] == "image/png"
    assert dep.content.startswith(b"\x89PNG")

    # Disabled auto hook passes directly to execute without starting recorder
    start_spy = Mock(side_effect=AssertionError("unwanted recording"))
    orig_start = recorder.service.start_recording
    recorder.service.start_recording = start_spy
    try:
        res = asyncio.run(recorder.upper(AsyncMock(return_value=_verified_receipt())))
        assert res == _verified_receipt()
        start_spy.assert_not_called()
    finally:
        recorder.service.start_recording = orig_start

    # Auto validation & manual lifecycle routes (start -> save -> validate -> delete, start -> discard)
    assert client.get(API + "/auto").json() == {"enabled": False, "task": DEFAULT_TASK}
    assert client.post(API + "/auto", json={"enabled": True, "task": " "}).status_code == 422

    start_resp = client.post(API + "/start", json={"task": "manual-test", "conversation_id": "c1"})
    assert start_resp.status_code == 200
    assert client.post(API + "/auto", json={"enabled": True}).status_code == 409
    recorder.service.bridge.emit(time.time_ns())
    time.sleep(0.12)
    recorder.service.bridge.emit(time.time_ns())
    save_resp = client.post(API + "/save")
    assert save_resp.status_code == 200
    fname = save_resp.json()["record"]["filename"]
    assert save_resp.json()["validation"]["passed"] is True
    assert client.get(f"{API}/records/{fname}").status_code == 200
    assert client.post(f"{API}/records/{fname}/validate").json()["passed"] is True
    assert client.delete(f"{API}/records/{fname}").json() == {"deleted": True, "filename": fname}
    assert client.get(API + "/records").json()["records"] == []

    # Manual discard + mutual exclusion with armed auto mode
    assert client.post(API + "/start", json={"task": "discard-me"}).status_code == 200
    assert client.post(API + "/discard").json()["state"] == "discarded"
    _arm(client)
    for endpoint in ("/start", "/save", "/discard"):
        assert client.post(API + endpoint, json={"task": "manual"}).status_code == 409
    _check_idle(recorder)


@pytest.mark.parametrize(
    "changes",
    [
        {"released": False},
        {"grasp": "holding"},
        {"phase": "retreat"},
        {"verification": {"status": "unknown"}},
        {"status": "interrupted"},
    ],
)
def test_unverified_transfer_discarded(rig, changes: dict) -> None:
    recorder, client = rig
    _arm(client)
    outcome = _verified_receipt()
    (outcome if "status" in changes else outcome["data"]).update(changes)
    result = asyncio.run(recorder.upper(AsyncMock(return_value=outcome)))
    assert result["data"]["recording"]["state"] == "discarded"
    assert not recorder.service.list_records() and recorder.state == "armed"
    _check_idle(recorder)


@pytest.mark.parametrize("fault", ["disk", "bridge", "missing_target", "stale_feedback"])
def test_start_failure_never_executes_transfer(rig, monkeypatch, fault: str) -> None:
    recorder, client = rig
    _arm(client)
    execute = AsyncMock()
    if fault == "disk":
        monkeypatch.setattr(recorder_module.shutil, "disk_usage", lambda path: SimpleNamespace(free=4 * 1024**3 - 1))
    elif fault == "bridge":
        monkeypatch.setattr(recorder.service.bridge, "wait_stream_ready", lambda timeout_s: False)
    else:
        bridge = recorder.service.bridge
        sample = bridge.get_latest_telemetry(max_age_s=0.25)
        if fault == "missing_target":
            del sample["joint_command"]
        else:
            sample["joint_states"]["recv_ns"] = sample["bridge_ts_ns"] - 250_000_001
        monkeypatch.setattr(bridge, "get_latest_telemetry", lambda max_age_s: sample)
    with pytest.raises(ValueError, match="未执行搬运"):
        asyncio.run(recorder.upper(execute))
    execute.assert_not_awaited()
    assert recorder.state == "error" and recorder.error
    _check_idle(recorder)


@pytest.mark.parametrize("error", [RuntimeError, asyncio.CancelledError])
def test_interruption_restores_outer_trace_and_releases_writer(rig, error) -> None:
    recorder, client = rig
    _arm(client)

    async def exercise():
        outer = MotionTrace()
        token = active_trace.set(outer)
        try:
            async def fail():
                assert active_trace.get() is not None and active_trace.get() is not outer
                raise error()

            with pytest.raises(error):
                await recorder.upper(fail)
            assert active_trace.get() is outer
        finally:
            active_trace.reset(token)

    asyncio.run(exercise())
    assert not recorder.service.list_records() and recorder.state == "armed"
    _check_idle(recorder)


def test_cancel_during_bridge_warmup_never_leaks_writer(rig, monkeypatch) -> None:
    recorder, client = rig
    _arm(client)
    warming, release = threading.Event(), threading.Event()
    execute = AsyncMock()

    def ready(timeout_s):
        warming.set()
        return release.wait(timeout_s)

    monkeypatch.setattr(recorder.service.bridge, "wait_stream_ready", ready)

    async def exercise():
        task = asyncio.create_task(recorder.upper(execute))
        try:
            assert await asyncio.to_thread(warming.wait, 2)
            task.cancel()
        finally:
            release.set()
        with pytest.raises(asyncio.CancelledError):
            await task

    asyncio.run(exercise())
    execute.assert_not_awaited()
    _check_idle(recorder)
    assert recorder.state == "armed"


@pytest.mark.parametrize(
    "fault,state",
    [("no_trace", "error"), ("write", "error"), ("validation", "invalid"), ("dropped", "invalid")],
)
def test_recording_failure_preserves_verified_physical_result(rig, monkeypatch, fault: str, state: str) -> None:
    recorder, client = rig
    _arm(client)
    save = Mock(
        return_value=dict(
            validation={"passed": fault != "validation"},
            record=dict(total_dropped=int(fault == "dropped"), episode_id="id", filename="record-id.zip", duration_s=1),
        )
    )
    if fault == "write":
        save.side_effect = OSError("disk full")
    monkeypatch.setattr(recorder.service, "save_recording", save)
    delete = Mock()
    monkeypatch.setattr(recorder.service, "delete_record", delete)

    clock = Clock()
    monkeypatch.setattr(core_events, "time", clock)

    async def run():
        if fault != "no_trace":
            trace = active_trace.get()
            trace.sent()
            clock.elapsed += 500_000_000
            trace.settled(clock.monotonic())
        return _verified_receipt()

    execute = AsyncMock(side_effect=run)
    result = asyncio.run(recorder.upper(execute))
    execute.assert_awaited_once()
    assert save.call_count == int(fault != "no_trace")
    assert result["data"].pop("recording")["state"] == state and result == _verified_receipt()
    if state == "invalid":
        delete.assert_called_once_with("record-id.zip")
    else:
        delete.assert_not_called()
    assert recorder.state == "error" and recorder.error
    _check_idle(recorder)


@pytest.mark.parametrize("jump", [-20_000_001, 20_000_001])
def test_motion_trace_bounds_and_clock_jump_guard(monkeypatch, jump: int) -> None:
    clock = Clock()
    monkeypatch.setattr(core_events, "time", clock)
    trace = MotionTrace()
    with pytest.raises(ValueError):
        trace.bounds()
    trace.sent()
    clock.elapsed += 1_000_000_000
    trace.settled(0.2)
    trace.sent()
    with pytest.raises(ValueError):
        trace.bounds()  # Stable evidence from the previous segment is obsolete.
    clock.elapsed += 1_000_000_000
    trace.settled(1.5)
    clock.jump = 20_000_000
    assert trace.bounds() == (clock.epoch - FRAME_NS, clock.epoch + 1_500_000_000 + FRAME_NS)
    clock.jump = jump
    with pytest.raises(ValueError, match="时钟"):
        trace.bounds()


# ── 6. export_episode Local/Docker Export & Audit ─────────────────────────────


EXPORT_START = 1_798_000_000_123_456_789


def _make_export_zip(root: Path, episode_id: str = "test1", start: int = EXPORT_START) -> Path:
    writer = EpisodeBagWriter(
        work_dir=root / f"work-{episode_id}",
        output_dir=root / "source",
        task="递水",
        conversation_id=f"conv_{episode_id}",
        episode_id=episode_id,
    )
    frame = encode_cdr_string('{"phase":"moving"}')
    for index in range(-1, 16):
        for spec in RECORD_TOPICS:
            assert writer.write(spec["topic"], start + 10_000_000 + index * FRAME_NS, frame)
    end = start + 1_000_000_000
    motion = dict(
        first_command_ns=start + FRAME_NS,
        settled_ns=end - FRAME_NS,
        direction="upper",
        verification="verified",
        arm="left",
    )
    path, _ = writer.save(start_ns=start, end_ns=end, motion=motion)
    return path


def _edit_zip(path: Path, edit) -> None:
    with zipfile.ZipFile(path) as zf:
        files = {name: zf.read(name) for name in zf.namelist()}
    manifest = json.loads(files["manifest.json"])
    edit(manifest, files)
    files["manifest.json"] = json.dumps(manifest)
    with zipfile.ZipFile(path, "w") as zf:
        for name, data in files.items():
            zf.writestr(name, data)


def test_export_episode_local_and_docker_audit(tmp_path: Path, monkeypatch, capsys) -> None:
    first = _make_export_zip(tmp_path, "test1", EXPORT_START)
    dest = tmp_path / "host"
    source_dir = tmp_path / "source"

    # Local copy export (default when container="")
    export_episode.main([first.name, "--source-dir", str(source_dir), "--output-dir", str(dest)])
    receipt = json.loads(capsys.readouterr().out)
    assert receipt["exported"] and receipt["sha256"] == hashlib.sha256(first.read_bytes()).hexdigest()
    assert receipt["started_at_ns"] == EXPORT_START and receipt["ended_at_ns"] == EXPORT_START + 1_000_000_000
    assert sorted(receipt["counts"].values()) == [15] * 10
    assert (dest / first.name).read_bytes() == first.read_bytes()
    # Idempotent retry
    assert not export_episode.process(first.name, source_dir=source_dir, output_dir=dest, container="")["exported"]

    # Docker container export path
    second = _make_export_zip(tmp_path, "test2", EXPORT_START + 2_000_000_000)

    def fake_docker_cp(cmd, **kwargs):
        assert cmd[:2] == ["docker", "cp"]
        src_name = Path(cmd[2].split(":", 1)[1]).name
        shutil.copyfile(source_dir / src_name, cmd[3])

    monkeypatch.setattr(export_episode.subprocess, "run", fake_docker_cp)
    assert export_episode.process(second.name, source_dir="/app/data/recorder", output_dir=dest, container="rua-test")["count"] == 2

    export_episode.main(["--audit", "--expected", "2", "--output-dir", str(dest)])
    result = json.loads(capsys.readouterr().out)
    index = json.loads((dest / "index.json").read_text())
    assert result == dict(count=2, verified=True, total_bytes=first.stat().st_size + second.stat().st_size)
    assert index["episodes"][0]["sha256"] == receipt["sha256"]

    with pytest.raises(ValueError, match="预期"):
        export_episode.process(output_dir=dest, expected=50)
    index["episodes"][1]["sha256"] = "0" * 64
    (dest / "index.json").write_text(json.dumps(index))
    with pytest.raises(ValueError, match="索引不一致"):
        export_episode.process(output_dir=dest)


@pytest.mark.parametrize(
    "edit",
    [
        lambda m, files: m["motion"].update(direction="lower"),
        lambda m, files: m["motion"].update(verification="unknown"),
        lambda m, files: m.update(trimmed=False),
        lambda m, files: m["motion"].update(settled_ns=m["ended_at_ns"] + 1),
        lambda m, files: m["motion"].update(first_command_ns=EXPORT_START + 150_000_001),
        lambda m, files: m.update(total_dropped=1),
        lambda m, files: m.update(total_written=123),
        lambda m, files: m["topics"].pop(),
        lambda m, files: m["topics"][0].update(first_recv_ns=EXPORT_START - 1),
        lambda m, files: m["topics"][0].update(first_recv_ns=EXPORT_START + 500_000_000),
        lambda m, files: m["topics"][0].update(written=14, received=14),
        lambda m, files: files.update(extra=b""),
        lambda m, files: files.update({"metadata.yaml": b"invalid"}),
        lambda m, files: files.update({"bag_0.db3": b"invalid"}),
    ],
)
def test_export_episode_invalid_archive_never_published(tmp_path: Path, edit) -> None:
    archive = _make_export_zip(tmp_path, "bad", EXPORT_START)
    dest = tmp_path / "host"
    _edit_zip(archive, edit)
    with pytest.raises(ValueError):
        export_episode.process(archive.name, source_dir=tmp_path / "source", output_dir=dest, container="")
    assert not list(dest.iterdir()) and archive.is_file()


def test_export_episode_no_clobber_and_path_guard(tmp_path: Path, monkeypatch) -> None:
    archive = _make_export_zip(tmp_path, "retry1", EXPORT_START)
    dest = tmp_path / "host"
    source_dir = tmp_path / "source"
    with monkeypatch.context() as fault:
        def no_space(*args):
            raise OSError("No space")

        fault.setattr(export_episode.os, "replace", no_space)
        with pytest.raises(OSError, match="No space"):
            export_episode.process(archive.name, source_dir=source_dir, output_dir=dest, container="")
    assert (dest / archive.name).is_file() and not (dest / "index.json").exists()
    assert export_episode.process(archive.name, source_dir=source_dir, output_dir=dest, container="")["count"] == 1

    before = (dest / archive.name).read_bytes()
    _edit_zip(archive, lambda m, _: m.update(task="不同任务"))
    with pytest.raises(ValueError, match="同名"):
        export_episode.process(archive.name, source_dir=source_dir, output_dir=dest, container="")
    assert (dest / archive.name).read_bytes() == before

    overlap = _make_export_zip(tmp_path, "overlap", EXPORT_START + 1)
    with pytest.raises(ValueError, match="时间重叠"):
        export_episode.process(overlap.name, source_dir=source_dir, output_dir=dest, container="")
    assert export_episode.process(output_dir=dest, expected=1)["verified"]

    with pytest.raises(ValueError):
        export_episode.process("../record-test.zip", source_dir=source_dir, output_dir=tmp_path / "other", container="")
    assert not (tmp_path / "other").exists()


# ── 7. audit_water End-to-End Audit ───────────────────────────────────────────


def _build_realistic_water_episode(
    root: Path,
    *,
    episode_id: str,
    conv_id: str,
    start_ns: int,
    pick_tcp_mm: list[float],
    retreat_pos_m: list[float] | None = None,
    hold_width_norm: float = 0.55,
    first_frame_home_offset_deg: float = 0.0,
) -> Path:
    """Build a valid 15 Hz water-delivery episode satisfying both validator and audit_water."""
    n_frames = 15
    step_ns = FRAME_NS
    end_ns = start_ns + 1_000_000_000
    first_cmd_ns = start_ns + FRAME_NS
    settled_ns = end_ns - FRAME_NS

    writer = EpisodeBagWriter(
        work_dir=root / f"work-{episode_id}",
        output_dir=root / "source",
        task=DEFAULT_TASK,
        conversation_id=conv_id,
        episode_id=episode_id,
    )
    jpeg = _make_valid_jpeg(64, 48)
    depth = _make_valid_depth_zlib(680)
    home_rad = [math.radians(d) for d in audit_water.DEFAULT_DEG]
    retreat = retreat_pos_m or [0.47, 0.28, -0.175]

    moving_count = 0
    for i in range(n_frames):
        t = start_ns + 10_000_000 + i * step_ns
        obs_ms = t // 1_000_000
        # Phase & motion profile: frame 0 idle at home; frames 1..13 moving; frame 14 settling at retreat.
        if i == 0:
            phase, active = "idle", False
        elif i < n_frames - 1:
            phase, active = "moving", True
            moving_count += 1
        else:
            phase, active = "settling", False

        # Gripper trajectory: open at i=1..3, close & hold at i=4..10, release & stay open at i=11..14
        if i == 0:
            cmd_g, meas_g = 0.0, 0.0
        elif i <= 3:
            cmd_g, meas_g = 0.95, 0.95
        elif i <= 10:
            cmd_g, meas_g = 0.0, hold_width_norm
        else:
            cmd_g, meas_g = 0.95, 0.95

        # Left EEF Z trajectory: low pick (<-0.24) at closing (i=4), lift (-0.23 < z < -0.06) at i=5..9,
        # high release (>-0.04) at i=11, empty retreat to [0.47, 0.28, -0.175] at i=14.
        if i <= 4:
            left_xyz = [0.43, 0.09, -0.28]
        elif i <= 9:
            left_xyz = [0.50, 0.10, -0.15]
        elif i <= 12:
            left_xyz = [0.66, 0.12, -0.02]
        else:
            left_xyz = list(retreat)
        left_pose = left_xyz + [0.0, 0.0, 0.0, 1.0]
        right_pose = [0.40, -0.25, -0.20, 0.0, 0.0, 0.0, 1.0]

        q_state = list(home_rad)
        if i == 0 and first_frame_home_offset_deg:
            q_state[0] += math.radians(first_frame_home_offset_deg)
        elif active:
            q_state[0] += 0.05 * i
        q_action = list(q_state)
        if active:
            q_action[0] += 0.03  # distinct commanded target while moving

        v_state = assemble_18d(q_state, meas_g, 0.0)
        v_action = assemble_18d(q_action, cmd_g, 0.0)

        sj = build_state_joints_doc(
            stamp_ms=obs_ms,
            values_18=v_state,
            velocities_18=[0.0] * 18,
            efforts_18=[0.0] * 18,
            telemetry_source="tron2_ros2_sdk",
            motion_active=active,
            phase=phase,
        )
        aj = build_action_joints_doc(
            seq=i + 1,
            stamp_ms=obs_ms,
            obs_stamp_ms=obs_ms,
            values_18=v_action,
            action_source="tron2_rua_movep_ik",
            telemetry_source="tron2_ros2_sdk",
            motion_active=active,
            phase=phase,
        )
        se = build_state_eef_doc(
            stamp_ms=obs_ms,
            left_pose=left_pose,
            left_gripper=meas_g,
            right_pose=right_pose,
            right_gripper=0.0,
            telemetry_source="tron2_ros2_sdk",
            motion_active=active,
            phase=phase,
        )
        ae = build_action_eef_doc(
            seq=i + 1,
            stamp_ms=obs_ms,
            obs_stamp_ms=obs_ms,
            left_pose=left_pose,
            left_gripper=cmd_g,
            right_pose=right_pose,
            right_gripper=0.0,
            action_source="tron2_rua_eef",
            telemetry_source="tron2_ros2_sdk",
            motion_active=active,
            phase=phase,
        )
        writer.write(TOPIC_STATE_JOINTS, t, encode_cdr_string(json.dumps(sj, separators=(",", ":"))))
        writer.write(TOPIC_ACTION_JOINTS, t, encode_cdr_string(json.dumps(aj, separators=(",", ":"))))
        writer.write(TOPIC_STATE_EEF, t, encode_cdr_string(json.dumps(se, separators=(",", ":"))))
        writer.write(TOPIC_ACTION_EEF, t, encode_cdr_string(json.dumps(ae, separators=(",", ":"))))

        r_sec, r_nsec = divmod(t - 2_000_000, 1_000_000_000)
        d_sec, d_nsec = divmod(t - 1_000_000, 1_000_000_000)
        for cam, (rgb_topic, dep_topic) in CAMERA_TOPIC_MAP.items():
            rgb_fid, dep_fid = CAMERA_FRAME_IDS[cam]
            writer.write(
                rgb_topic,
                t,
                encode_cdr_compressed_image(sec=r_sec, nanosec=r_nsec, frame_id=rgb_fid, fmt=RGB_MSG_FORMAT, data=jpeg),
            )
            writer.write(
                dep_topic,
                t,
                encode_cdr_compressed_image(sec=d_sec, nanosec=d_nsec, frame_id=dep_fid, fmt=DEPTH_MSG_FORMAT, data=depth),
            )

    motion = dict(
        direction="upper",
        verification="verified",
        arm="left",
        first_command_ns=first_cmd_ns,
        last_command_ns=first_cmd_ns + 400_000_000,
        settled_ns=settled_ns,
        confirmed_ns=end_ns,
        segments=4,
        pick_tcp_mm=pick_tcp_mm,
        landing_mm=[665.0, 120.0, -200.0],
        after=[{"level": "upper", "top_mm": [665.0, 120.0, -50.0]}],
        telemetry=dict(
            passed=True,
            frames=n_frames,
            moving_frames=moving_count,
            sources={"action_joints:/joint_command": n_frames},
            errors={},
            flags={},
        ),
    )
    zip_path, _ = writer.save(start_ns=start_ns, end_ns=end_ns, motion=motion)
    assert validate_record_zip(zip_path)["passed"] is True
    return zip_path


def test_audit_water_passes_valid_batch_and_catches_faults(tmp_path: Path, capsys) -> None:
    source_dir = tmp_path / "source"
    export_dir = tmp_path / "exports"

    ep1 = _build_realistic_water_episode(
        tmp_path,
        episode_id="water1",
        conv_id="conv-w1",
        start_ns=EXPORT_START,
        pick_tcp_mm=[419.0, 94.0, -300.0],
    )
    ep2 = _build_realistic_water_episode(
        tmp_path,
        episode_id="water2",
        conv_id="conv-w2",
        start_ns=EXPORT_START + 3_000_000_000,
        pick_tcp_mm=[400.0, 110.0, -300.0],  # > 20 mm away from ep1
    )
    assert export_episode.process(ep1.name, source_dir=source_dir, output_dir=export_dir, container="")["count"] == 1
    assert export_episode.process(ep2.name, source_dir=source_dir, output_dir=export_dir, container="")["count"] == 2

    audit_water.main(["--root", str(export_dir), "--expected", "2"])
    lines = [json.loads(line) for line in capsys.readouterr().out.strip().splitlines()]
    assert len(lines) == 2
    assert lines[0]["number"] == 1 and lines[0]["telemetry"] is True and lines[0]["retreat_error_mm"] == 0.0
    assert lines[1]["number"] == 2 and lines[1]["step_mm"] >= 15.0

    # Wrong expected count rejected
    with pytest.raises(ValueError, match="条数不符"):
        audit_water.audit_directory(export_dir, expected=3)

    # Fault 1: Insufficient distance between adjacent episodes (< 15 mm)
    ep_close = _build_realistic_water_episode(
        tmp_path,
        episode_id="water3",
        conv_id="conv-w3",
        start_ns=EXPORT_START + 6_000_000_000,
        pick_tcp_mm=[402.0, 111.0, -300.0],
    )
    export_episode.process(ep_close.name, source_dir=source_dir, output_dir=export_dir, container="")
    with pytest.raises(ValueError, match="15 mm"):
        audit_water.audit_directory(export_dir)

    # Fault 2: Empty retreat did not reach park target
    bad_dir = tmp_path / "bad_retreat"
    ep_bad_retreat = _build_realistic_water_episode(
        tmp_path / "br",
        episode_id="badretreat",
        conv_id="conv-br",
        start_ns=EXPORT_START,
        pick_tcp_mm=[419.0, 94.0, -300.0],
        retreat_pos_m=[0.55, 0.28, -0.175],
    )
    export_episode.process(ep_bad_retreat.name, source_dir=tmp_path / "br/source", output_dir=bad_dir, container="")
    with pytest.raises(ValueError, match="空爪撤离未到位"):
        audit_water.audit_directory(bad_dir)

    # Fault 3: Missing grasp hold evidence during lift (gripper closed completely -> 0 mm)
    bad_hold_dir = tmp_path / "bad_hold"
    ep_bad_hold = _build_realistic_water_episode(
        tmp_path / "bh",
        episode_id="badhold",
        conv_id="conv-bh",
        start_ns=EXPORT_START,
        pick_tcp_mm=[419.0, 94.0, -300.0],
        hold_width_norm=0.0,
    )
    export_episode.process(ep_bad_hold.name, source_dir=tmp_path / "bh/source", output_dir=bad_hold_dir, container="")
    with pytest.raises(ValueError, match="连续夹持证据"):
        audit_water.audit_directory(bad_hold_dir)

    # Fault 4: First frame not at default home posture
    bad_home_dir = tmp_path / "bad_home"
    ep_bad_home = _build_realistic_water_episode(
        tmp_path / "bhome",
        episode_id="badhome",
        conv_id="conv-bhome",
        start_ns=EXPORT_START,
        pick_tcp_mm=[419.0, 94.0, -300.0],
        first_frame_home_offset_deg=5.0,
    )
    export_episode.process(ep_bad_home.name, source_dir=tmp_path / "bhome/source", output_dir=bad_home_dir, container="")
    with pytest.raises(ValueError, match="未回默认"):
        audit_water.audit_directory(bad_home_dir)


def test_collect_multi_bottle_helpers_and_dual_arm_home_path() -> None:
    """Verify varied_lower_targets separation and dual-arm FK collision guards."""
    import random

    rng = random.Random(7)
    for round_idx in range(4):
        for n_left, n_right in ((4, 3), (3, 4), (4, 4)):
            left_pts = collect_water.varied_lower_targets("left", n_left, round_idx, rng)
            right_pts = collect_water.varied_lower_targets(
                "right", n_right, round_idx, rng, existing_xy=left_pts
            )
            assert len(left_pts) == n_left and len(right_pts) == n_right
            all_pts = left_pts + right_pts
            for i in range(len(all_pts)):
                for j in range(i + 1, len(all_pts)):
                    assert math.dist(all_pts[i], all_pts[j]) >= 72.0

    # Both left and right side-park -> default home paths must pass FK checks against overhang bottles
    obstacles = [[645.0, 265.0], [650.0, 185.0], [650.0, -145.0]]
    collect_water.check_arm_home_path(
        "left",
        [-17.31, 47.97, -42.03, -105.61, 42.05, -9.25, 38.44],
        collect_water.DEFAULT_LEFT_ARM_DEG,
        obstacles,
    )
    collect_water.check_arm_home_path(
        "right",
        [-22.08, -58.83, 42.55, -96.45, -58.62, -11.25, -0.25],
        collect_water.DEFAULT_RIGHT_ARM_DEG,
        obstacles,
    )
