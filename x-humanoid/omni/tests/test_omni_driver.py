"""Comprehensive unit & contract tests for the X-humanoid Omni driver.

Run:
    PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest x-humanoid/omni/tests -q
"""
from __future__ import annotations

import json
import math
import pathlib
import sys
import threading
import time
import urllib.request
import xml.etree.ElementTree as ET
from http.server import ThreadingHTTPServer

import pytest
import yaml

OMNI_DIR = pathlib.Path(__file__).resolve().parents[1]
REPO_ROOT = OMNI_DIR.parents[1]
for p in (str(OMNI_DIR), str(REPO_ROOT)):
    if p not in sys.path:
        sys.path.insert(0, p)

from common import camera_info as common_camera_info
from common.control import parse_descriptor
from common.odom import axis as odom_axis, parse_interface
from camera import CameraPlugin, DEPTH_TARGET_H, DEPTH_TARGET_W, VisionCapturePlugin, encode_depth_to_zlib_640x480
import ext_devices
from joints_spec import OMNI_JOINTS, SetModeRequest, WalkMode
from light import LightPlugin
from loco import LocoPlugin, SmartMotionPlugin
from loco_servo import OmniLocoServoPlugin, build_descriptor
import main as omni_main
from omni_state import LocoStatePlugin, OmniTelemetryHub, StatePlugin, classify_posture


# ── Helpers & Fakes ──────────────────────────────────────────────────────────

class FakeMotionBackend:
    def __init__(self, *, mode_result=None, on_set_mode=None):
        self.started = False
        self.stopped = False
        self.velocities: list[tuple[float, float, float]] = []
        self.mode_calls: list[tuple[int, bool]] = []
        self.mode_result = mode_result if mode_result is not None else {"success": True, "error_code": 0}
        self.on_set_mode = on_set_mode

    def start(self):
        self.started = True

    def stop(self):
        self.stopped = True

    def publish_velocity(self, vx: float, vy: float, wz: float) -> bool:
        self.velocities.append((vx, vy, wz))
        return True

    def call_set_motion_mode(self, walk_mode_request: int, swing_arm: bool = False) -> dict:
        self.mode_calls.append((walk_mode_request, swing_arm))
        if self.on_set_mode is not None:
            return self.on_set_mode(walk_mode_request, swing_arm)
        return dict(self.mode_result)


def _seed_hub(
    hub: OmniTelemetryHub,
    *,
    walk_mode: int = WalkMode.STAND,
    is_console: bool = False,
    estop: bool = False,
    quat=(1.0, 0.0, 0.0, 0.0),
    vx: float = 0.0,
    vy: float = 0.0,
    wz: float = 0.0,
    now_mono: float | None = None,
) -> None:
    motors_by_id = {
        j.motor_id: {
            "motor_id": j.motor_id,
            "idx": j.idx,
            "name": j.name,
            "group": j.group,
            "q": j.zero_pos,
            "dq": 0.0,
            "tau": 0.1,
            "current": 0.2,
            "temperature": 30.0,
            "voltage": 49.3,
            "error": 0,
        }
        for j in OMNI_JOINTS
    }
    hub.ingest_body_dict({
        "stamp_ms": int(time.time() * 1000),
        "received_ms": int(time.time() * 1000),
        "motors_by_id": motors_by_id,
        "imu": {
            "quaternion": list(quat),
            "euler": {"roll": 0.0, "pitch": 0.0, "yaw": 0.0},
            "angular_velocity": [0.0, 0.0, wz],
            "linear_acceleration": [0.0, 0.0, 9.81],
            "error": 0,
        },
        "remote_control": {
            "source": "/body/status",
            "key_event_new": 0,
            "key_event_old": 0,
            "buttons": {k: 0 for k in "abcdefgh"},
            "sticks": {"x1": 0.0, "y1": 0.0, "x2": 0.0, "y2": 0.0},
        },
    }, now_mono=now_mono)
    hub.ingest_power_dict({
        "stamp_ms": int(time.time() * 1000),
        "received_ms": int(time.time() * 1000),
        "battery_installed": 2,
        "battery_working": 1,
        "master_battery": {
            "voltage": 49.3, "current": 1.2, "soc_pct": 80.0,
            "soh": 100, "sop": 100, "temperature1": 28, "temperature2": 29, "warn": 0,
        },
        "little_battery": {"voltage": 0.0, "current": 0.0, "soc_pct": 0.0},
        "estop": {"active": estop, "is_estop": estop, "is_remote_estop": False, "estop_sta": 1 if estop else 0},
        "is_power_on": True,
        "work_time_s": 120,
        "bus": {"voltage": 49.3, "current": 1.2},
    }, now_mono=now_mono)
    hub.ingest_motion_dict({
        "vendor_stamp_ms": int(time.time() * 1000),
        "received_ms": int(time.time() * 1000),
        "walk_mode": walk_mode,
        "is_console_control": is_console,
        "is_swing_arm": False,
        "error_code": 0,
        "vx": vx, "vy": vy, "vz": 0.0,
        "wx": 0.0, "wy": 0.0, "wz": wz,
    }, now_mono=now_mono)


def _wait_for(pred, timeout: float = 3.0) -> bool:
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if pred():
            return True
        time.sleep(0.01)
    return False


# ── 1. URDF & Joints Contract ────────────────────────────────────────────────

def test_urdf_matches_21_omni_joints_exactly():
    urdf_path = OMNI_DIR / "resource" / "omni_model.urdf"
    assert urdf_path.is_file()
    root = ET.fromstring(urdf_path.read_text(encoding="utf-8"))
    urdf_revolute = [j.attrib["name"] for j in root.findall("joint") if j.attrib.get("type") == "revolute"]
    spec_names = [j.name for j in OMNI_JOINTS]
    assert len(urdf_revolute) == 21
    assert urdf_revolute == spec_names

    hub = OmniTelemetryHub(ros2=None)
    _seed_hub(hub)
    state = StatePlugin({}, "omni_test", None, hub)

    model_res = state.dispatch("model", {})
    assert isinstance(model_res, dict) and "<robot" in model_res["urdf"]

    joints_payload = state.build_joints_payload()
    assert joints_payload is not None
    assert [j["name"] for j in joints_payload["joints"]] == urdf_revolute


def test_posture_classification_angles():
    assert classify_posture((1.0, 0.0, 0.0, 0.0))["posture"] == "upright"
    # 30 deg roll around X -> quat = (cos(15 deg), sin(15 deg), 0, 0)
    q30 = (math.cos(math.radians(15)), math.sin(math.radians(15)), 0.0, 0.0)
    assert classify_posture(q30)["posture"] == "tilted"
    # 60 deg roll around X -> fallen
    q60 = (math.cos(math.radians(30)), math.sin(math.radians(30)), 0.0, 0.0)
    assert classify_posture(q60)["posture"] == "fallen"
    assert classify_posture(None)["posture"] == "unknown"


# ── 2. motus.odom/1 Contract (LocoStatePlugin) ───────────────────────────────

def test_loco_state_odom_interface_and_null_unmeasured_axes():
    hub = OmniTelemetryHub(ros2=None)
    plugin = LocoStatePlugin({"hz": 10.0}, "omni_test", None, hub)
    published: list[dict] = []
    plugin._publish_string = lambda pub, payload: published.append(payload)
    plugin._state_pub = object()
    plugin._odom_pub = object()
    plugin.start()

    info = plugin.dispatch("info", {})
    parsed = parse_interface(info["odom_interface"])
    assert list(parsed.provides) == ["vx", "vy", "wz"]
    assert parsed.frame == "body"

    _seed_hub(hub, walk_mode=WalkMode.WALK, is_console=False, vx=0.35, vy=-0.1, wz=0.25)
    assert len(published) == 2
    odom = published[1]
    assert odom["schema"] == "motus.odom/1"
    assert odom_axis(odom, "vx") == pytest.approx(0.35)
    assert odom_axis(odom, "vy") == pytest.approx(-0.1)
    assert odom_axis(odom, "wz") == pytest.approx(0.25)
    # Unmeasured axes MUST be None, never 0.0
    assert odom_axis(odom, "vz") is None
    assert odom_axis(odom, "wx") is None
    assert odom_axis(odom, "wy") is None


# ── 3. switch_mode Safety Boundaries & ACP ───────────────────────────────────

def test_switch_mode_refuses_passive_manual_estop_tilted_stale_and_forbidden():
    hub = OmniTelemetryHub(ros2=None)
    backend = FakeMotionBackend()
    notified = []
    loco = LocoPlugin({}, "omni_test", hub, backend, acp_notify=lambda *a, **kw: notified.append((a, kw)))

    # 1) No telemetry -> refused
    res = loco.dispatch("enter_loco", {})
    assert "error" in res and not backend.mode_calls

    # 2) PASSIVE -> refused (must use RC D to enter FIXEDPOSE first)
    _seed_hub(hub, walk_mode=WalkMode.STOP, is_console=False)
    res = loco.dispatch("enter_loco", {})
    assert "error" in res and "PASSIVE" in res["error"] and not backend.mode_calls

    # 3) FIXEDPOSE but MANUAL -> refused
    _seed_hub(hub, walk_mode=WalkMode.ZERO, is_console=True)
    res = loco.dispatch("enter_loco", {})
    assert "error" in res and "MANUAL" in res["error"] and not backend.mode_calls

    # 4) FIXEDPOSE + AUTO but estop active -> refused
    _seed_hub(hub, walk_mode=WalkMode.ZERO, is_console=False, estop=True)
    res = loco.dispatch("enter_loco", {})
    assert "error" in res and "estop" in res["error"].lower() and not backend.mode_calls

    # 5) FIXEDPOSE + AUTO but tilted 30 deg -> refused
    q30 = (math.cos(math.radians(15)), math.sin(math.radians(15)), 0.0, 0.0)
    _seed_hub(hub, walk_mode=WalkMode.ZERO, is_console=False, quat=q30)
    res = loco.dispatch("enter_loco", {})
    assert "error" in res and "tilt" in res["error"].lower() and not backend.mode_calls

    # 6) Forbidden raw / non-existent modes -> refused
    for bad in ("damp", "zero_torque", "passive", "run", "run_mode", "lie2standup", "standup2lie"):
        r = loco.dispatch("switch_mode", {"mode": bad})
        assert "error" in r and not backend.mode_calls

    # 7) Already in LOCOMODE -> idempotent no-op, no service call, no action_id
    _seed_hub(hub, walk_mode=WalkMode.STAND, is_console=False)
    res = loco.dispatch("enter_loco", {})
    assert "info" in res and "action_id" not in res and not backend.mode_calls


def test_switch_mode_enter_loco_async_acp_and_single_flight():
    hub = OmniTelemetryHub(ros2=None)
    _seed_hub(hub, walk_mode=WalkMode.ZERO, is_console=False)

    def _on_mode(req_mode, _swing):
        assert req_mode == SetModeRequest.LOCO
        # Simulate transition completing shortly after service returns
        threading.Timer(0.08, lambda: _seed_hub(hub, walk_mode=WalkMode.STAND, is_console=False)).start()
        return {"success": True, "error_code": 0}

    backend = FakeMotionBackend(on_set_mode=_on_mode)
    notified = []
    loco = LocoPlugin(
        {"enter_loco_timeout_s": 2.0}, "omni_test", hub, backend,
        acp_notify=lambda aid, st, res, tool="loco": notified.append((aid, st, res, tool)),
    )

    res = loco.dispatch("enter_loco", {})
    assert res["status"] == "executing"
    assert res["action_id"].startswith("omni_fsm_")

    # Concurrent second enter_loco must be refused while in flight
    res2 = loco.dispatch("enter_loco", {})
    assert "error" in res2

    assert _wait_for(lambda: len(notified) == 1, timeout=2.0)
    aid, status, detail, tool = notified[0]
    assert aid == res["action_id"]
    assert status == "completed"
    assert tool == "switch_mode"
    assert detail["walk_mode"] == WalkMode.STAND


def test_emergency_stop_is_unconditional_and_sync_while_stop_move_never_calls_stop_mode():
    hub = OmniTelemetryHub(ros2=None)
    # Even with NO telemetry and MANUAL mode, emergency_stop MUST execute immediately
    backend = FakeMotionBackend()
    loco = LocoPlugin({}, "omni_test", hub, backend)

    # Normal stop_move sends zero velocity and NEVER invokes SetMotionMode(STOP)
    stop_res = loco.dispatch("stop_move", {})
    assert stop_res["stopped"] is True
    assert backend.mode_calls == []
    assert backend.velocities[-1] == (0.0, 0.0, 0.0)

    # emergency_stop unconditionally invokes SetMotionMode(1) synchronously with NO action_id
    estop_res = loco.dispatch("emergency_stop", {})
    assert "action_id" not in estop_res
    assert backend.mode_calls == [(SetModeRequest.STOP, False)]
    assert "warning" in estop_res


# ── 4. loco Timed Move, Arbitration & SmartMotion ────────────────────────────

def test_loco_move_clamps_preempts_servo_and_notifies_acp():
    hub = OmniTelemetryHub(ros2=None)
    _seed_hub(hub, walk_mode=WalkMode.STAND, is_console=False)
    backend = FakeMotionBackend()
    notified = []
    loco = LocoPlugin(
        {"max_vx_forward": 0.5, "max_move_duration_s": 5.0, "cmd_publish_hz": 50.0},
        "omni_test", hub, backend,
        acp_notify=lambda aid, st, res, tool="loco": notified.append((aid, st, res, tool)),
    )
    servo = OmniLocoServoPlugin({"dry_run": True}, "omni_test", None, hub, backend, can_start=loco.is_base_available)
    loco.set_loco_servo(servo)

    # Start loco_servo first
    assert servo.dispatch("start", {"input_topic": "/test/cmd"})["state"] == "running"

    # loco.move must preempt loco_servo, clamp vx to 0.5, publish velocity, stop with 0, and fire ACP
    res = loco.dispatch("move", {"vx": 1.2, "vy": 0.0, "vyaw": 0.2, "duration": 0.12})
    assert res["state"] == "moving"
    assert res["vx"] == 0.5
    assert res["preempted_loco_servo"] is True
    assert servo.dispatch("info", {})["state"] == "paused"
    assert "action_id" in res

    assert _wait_for(lambda: len(notified) == 1, timeout=2.0)
    assert notified[0][0] == res["action_id"]
    assert notified[0][1] == "completed"
    # Final published velocity must be explicit zero stop
    assert backend.velocities[-1] == (0.0, 0.0, 0.0)
    # Must NEVER call SetMotionMode(STOP)
    assert backend.mode_calls == []


def test_smart_motion_interrupt_stops_safely_without_emergency_latch():
    hub = OmniTelemetryHub(ros2=None)
    _seed_hub(hub, walk_mode=WalkMode.STAND, is_console=False)
    backend = FakeMotionBackend()
    loco = LocoPlugin({}, "omni_test", hub, backend)
    servo = OmniLocoServoPlugin({"dry_run": True}, "omni_test", None, hub, backend)
    loco.set_loco_servo(servo)
    sm = SmartMotionPlugin({}, "omni_test", loco_plugin=loco, loco_servo_plugin=servo)

    servo.dispatch("start", {"input_topic": "/test/cmd"})
    out = sm.dispatch("interrupt_motion", {})
    assert out["loco_servo"] is True
    assert out["loco"]["stopped"] is True
    assert backend.mode_calls == []


# ── 5. loco_servo ControlSink & Descriptor ───────────────────────────────────

def test_loco_servo_descriptor_dry_run_and_live_gates():
    desc = build_descriptor(10.0)
    parsed = parse_descriptor(desc)
    assert parsed.mode == "twist"
    assert parsed.dof == 6
    assert parsed.force_torque is None

    now_ms_box = [1_750_000_000_000]
    hub = OmniTelemetryHub(ros2=None)
    _seed_hub(hub, walk_mode=WalkMode.STAND, is_console=False)
    backend = FakeMotionBackend()
    servo = OmniLocoServoPlugin(
        {"dry_run": True, "expected_hz": 10.0},
        "omni_test", None, hub, backend,
        clock=lambda: now_ms_box[0],
        wall_clock=lambda: now_ms_box[0],
    )
    assert servo.dispatch("start", {"input_topic": "/actucore/navi/cmd"})["dry_run"] is True

    now_ms = now_ms_box[0]
    cmd = {
        "schema": "motus.control/1",
        "seq": 1,
        "stamp_ms": now_ms,
        "obs_stamp_ms": now_ms,
        "ttl_ms": 200,
        "source": "navi",
        "priority": 50,
        "mode": "twist",
        "dof": 6,
        "values": [0.2, 0.0, 0.0, 0.0, 0.0, 0.1],
    }
    res = servo.submit_command(cmd)
    assert res["verdict"] in ("applied", "clamped")
    assert res["dry_run"] is True
    assert backend.velocities == []  # dry_run never writes to backend

    # Switch to live mode in MANUAL -> must block and refuse live motion
    _seed_hub(hub, walk_mode=WalkMode.STAND, is_console=True)
    servo.dispatch("config", {"dry_run": False})
    now_ms_box[0] += 100
    cmd2 = dict(cmd, seq=2, stamp_ms=now_ms_box[0], obs_stamp_ms=now_ms_box[0])
    res2 = servo.submit_command(cmd2)
    assert res2["verdict"] == "BLOCKED"
    assert res2["reason"] == "manual_mode_only"

    # Switch to AUTO + STAND -> live velocity reaches backend
    _seed_hub(hub, walk_mode=WalkMode.STAND, is_console=False)
    now_ms_box[0] += 100
    cmd3 = dict(cmd, seq=3, stamp_ms=now_ms_box[0], obs_stamp_ms=now_ms_box[0])
    res3 = servo.submit_command(cmd3)
    assert res3["verdict"] in ("applied", "clamped")
    assert len(backend.velocities) >= 1


# ── 6. Light Plugin ──────────────────────────────────────────────────────────

def test_light_plugin_emits_power_ctrl_and_exits_on_duration():
    emitted: list[int] = []
    light = LightPlugin({"default_duration_s": 0.05}, "omni_test", None, publisher=emitted.append)
    res = light.dispatch("warning", {"duration": 0.05})
    assert res["cmd"] == 17
    assert emitted == [17]
    assert _wait_for(lambda: emitted == [17, 18], timeout=1.0)


# ── 6b. Built-in Camera (`camera_rgb`, `camera_depth`) & `vision_capture` ───

def test_camera_depth_zlib_resize_and_camera_info_contract():
    import zlib
    import numpy as np

    # 848x480 16UC1 (Omni RealSense D455 default) -> 640x480 uint16-LE zlib
    src = np.full((480, 848), 1500, dtype="<u2")
    src[0, 0] = 2345
    res = encode_depth_to_zlib_640x480(src.tobytes(), 848, 480, "16UC1")
    assert res is not None
    payload, resized = res
    assert resized is True
    raw = zlib.decompress(payload)
    assert len(raw) == DEPTH_TARGET_W * DEPTH_TARGET_H * 2
    out = np.frombuffer(raw, dtype="<u2").reshape(DEPTH_TARGET_H, DEPTH_TARGET_W)
    assert int(out[0, 0]) == 2345
    assert int(out[240, 320]) == 1500

    # 32FC1 meters -> uint16 mm
    f32 = np.full((480, 640), 1.25, dtype="<f4")
    res_f = encode_depth_to_zlib_640x480(f32.tobytes(), 640, 480, "32FC1")
    assert res_f is not None
    out_f = np.frombuffer(zlib.decompress(res_f[0]), dtype="<u2").reshape(480, 640)
    assert int(out_f[100, 100]) == 1250

    # CameraPlugin camera_info starts honest/unknown, then rescales K from 848x480 -> 640x480
    published_depth: list[bytes] = []
    cam = CameraPlugin({"depth_hz": 30.0}, "omni_test", None, on_depth_publish=published_depth.append)
    info_before = cam.dispatch("info", {"_tool_name": "camera_depth"})
    assert info_before["available"] is False
    parsed_before = common_camera_info.parse(info_before["camera_info"][0])
    assert parsed_before.source == "unknown"
    assert parsed_before.K is None
    assert parsed_before.half_fov_rad is None

    # Ingest 848x480 RealSense CameraInfo
    k_848 = [424.0, 0.0, 424.0, 0.0, 424.0, 240.0, 0.0, 0.0, 1.0]
    assert cam.ingest_camera_info("depth", 848, 480, k_848, [0.0] * 5) is True
    info_after = cam.dispatch("info", {"_tool_name": "camera_depth"})
    parsed_after = common_camera_info.parse(info_after["camera_info"][0])
    assert parsed_after.source == "derived-from-K"
    assert parsed_after.width == 640 and parsed_after.height == 480
    # fx scaled by 640/848
    assert parsed_after.K[0] == pytest.approx(424.0 * 640.0 / 848.0)
    assert parsed_after.K[4] == pytest.approx(424.0)
    assert parsed_after.half_fov_rad == pytest.approx(math.atan(1.0))

    # End-to-end worker delivery
    cam.start()
    try:
        cam.ingest_depth_frame(src.tobytes(), 848, 480, "16UC1")
        assert _wait_for(lambda: len(published_depth) == 1, timeout=2.0)
        assert cam.dispatch("info", {"_tool_name": "camera_depth"})["available"] is True
    finally:
        cam.stop()


def test_camera_rgb_and_vision_capture_photo_and_video(tmp_path, monkeypatch):
    import numpy as np

    published_rgb: list[bytes] = []
    cam = CameraPlugin({"rgb_hz": 30.0}, "omni_test", None, on_rgb_publish=published_rgb.append)
    notified = []
    vc = VisionCapturePlugin(
        {"output_dir": str(tmp_path / "vision"), "fps": 10, "max_duration_s": 10},
        "omni_test",
        camera_plugin=cam,
        acp_notify=lambda aid, st, res, tool="vision_capture": notified.append((aid, st, res, tool)),
    )

    # Before camera starts -> waiting_for_camera & capture fails loudly
    assert vc.dispatch("info", {})["state"] == "waiting_for_camera"
    fail = vc.dispatch("capture_photo", {})
    assert fail["ok"] is False and fail["code"] == "CAPTURE_FAILED"

    cam.start()
    try:
        # Ingest synthetic JPEG directly (works regardless of whether cv2 is installed on test host)
        fake_jpg = b"\xff\xd8\xff\xe0\x00\x10JFIF\x00testjpeg\xff\xd9"
        cam.ingest_jpeg_bytes(fake_jpg, width=640, height=480)
        assert len(published_rgb) == 1

        info = vc.dispatch("info", {})
        assert info["ok"] is True and info["state"] == "ready"

        photo = vc.dispatch("capture_photo", {})
        assert photo["ok"] is True
        assert photo["media_type"] == "photo"
        p = pathlib.Path(photo["file_path"])
        assert p.is_file() and p.read_bytes() == fake_jpg

        # Invalid duration refused
        bad = vc.dispatch("record_video", {"duration_s": 999})
        assert bad["ok"] is False and bad["code"] == "INVALID_DURATION"

        # Verify record_video ACP lifecycle with a stubbed ffmpeg process
        import camera as omni_camera

        class _FakePipe:
            def __init__(self, out_path: pathlib.Path):
                self._out = out_path
                self.closed = False
                self._r, self._w = __import__("os").pipe()

            def fileno(self):
                return self._w

            def close(self):
                if not self.closed:
                    self.closed = True
                    __import__("os").close(self._w)
                    __import__("os").close(self._r)
                    self._out.write_bytes(b"ftypmp42fake")

        class _FakePopen:
            def __init__(self, cmd, **_kw):
                self.stdin = _FakePipe(pathlib.Path(cmd[-1]))
                self._rc = None

            def poll(self):
                return self._rc

            def wait(self, timeout=None):
                self._rc = 0
                return 0

            def terminate(self):
                self._rc = 0

            def kill(self):
                self._rc = -9

        monkeypatch.setattr(omni_camera.shutil, "which", lambda _name: "/usr/bin/ffmpeg")
        monkeypatch.setattr(omni_camera.subprocess, "Popen", _FakePopen)

        # Feed frames briefly while recording 1s video
        stop_feed = threading.Event()
        def _feed():
            while not stop_feed.is_set():
                cam.ingest_jpeg_bytes(fake_jpg, width=640, height=480)
                time.sleep(0.05)
        feeder = threading.Thread(target=_feed, daemon=True)
        feeder.start()
        try:
            rec = vc.dispatch("record_video", {"duration_s": 1})
            assert rec["ok"] is True and rec["status"] == "executing"
            assert _wait_for(lambda: len(notified) == 1, timeout=4.0)
            aid, status, result, tool = notified[0]
            assert aid == rec["action_id"]
            assert status == "completed"
            assert tool == "vision_capture"
            assert result["ok"] is True and pathlib.Path(result["file_path"]).is_file()
        finally:
            stop_feed.set()
            feeder.join(timeout=1.0)
    finally:
        cam.stop()


# ── 6c. External Peripherals (`ext_camera` & `ext_mic` Config + Detect) ──────

def test_ext_camera_config_mode_detect_and_start_merge(monkeypatch):
    fake_cams_initial = []
    fake_cams_hotplug = [
        {
            "path": "/dev/video8",
            "name": "Logitech Brio",
            "formats": ["MJPG", "YUYV"],
            "resolutions": ["640x480", "1280x720", "1920x1080"],
            "is_gmsl": False,
        }
    ]
    state = {"cams": fake_cams_initial}
    monkeypatch.setattr(
        ext_devices,
        "enumerate_ext_cameras",
        lambda include_gmsl=False: list(state["cams"]) + (
            [{"path": "/dev/video0", "name": "vi-output [GMSL/VI]", "formats": [], "resolutions": [], "is_gmsl": True}]
            if include_gmsl else []
        ),
    )

    plugin = ext_devices.ExtCameraPlugin({}, "omni_test", ros2=None)
    tool = plugin.get_tool()
    props = tool["configSchema"]["properties"]
    assert props["device_path"]["x-options-action"] == "detect"
    assert {"device_path", "device_name", "resolution", "pixel_format", "fps", "include_gmsl"} <= set(props)

    # Hot-plug USB camera and click detect
    state["cams"] = fake_cams_hotplug
    det = plugin.dispatch("detect", {"instance_id": "cam-1"})
    assert det["options"]["device_path"] == [{"const": "/dev/video8", "title": "Logitech Brio (/dev/video8)"}]
    assert {"const": "1920x1080", "title": "1920x1080"} in det["options"]["resolution"]
    assert {"const": "MJPG", "title": "MJPG"} in det["options"]["pixel_format"]
    assert "device_path" in det["help"]

    # Save instance config -> start merges it cleanly (stub _capture_loop so no real V4L2 open)
    started_inst: list[dict] = []
    monkeypatch.setattr(plugin, "_capture_loop", lambda inst: started_inst.append(dict(inst)))
    cfg_r = plugin.dispatch("config", {
        "instance_id": "cam-1",
        "device_path": "/dev/video8",
        "resolution": "1920x1080",
        "pixel_format": "MJPG",
        "fps": 20,
    })
    assert cfg_r["ok"] is True and cfg_r["adapter_ok"] is True

    start_r = plugin.dispatch("start", {"instance_id": "cam-1"})
    assert start_r["state"] == "running"
    assert start_r["device_path"] == "/dev/video8"
    assert start_r["resolution"] == "1920x1080"
    assert start_r["pixel_format"] == "MJPG"
    assert start_r["fps"] == 20.0
    assert _wait_for(lambda: len(started_inst) == 1, timeout=1.0)
    assert started_inst[0]["width"] == 1920 and started_inst[0]["height"] == 1080
    plugin.dispatch("stop", {"instance_id": "cam-1"})

    # Enabling include_gmsl in config exposes GMSL nodes during detect
    plugin.dispatch("config", {"instance_id": "cam-1", "include_gmsl": True})
    det_gmsl = plugin.dispatch("detect", {"instance_id": "cam-1"})
    assert any(opt["const"] == "/dev/video0" for opt in det_gmsl["options"]["device_path"])


def test_ext_mic_config_mode_detect_and_hub_warning(monkeypatch):
    hub_only = [{
        "index": 0, "device_num": 0, "alsa_id": "plughw:0,0",
        "name": "USB2 Controller Hub", "warning": "hub_digital_interface",
    }]
    with_real_mic = hub_only + [{
        "index": 1, "device_num": 0, "alsa_id": "plughw:1,0",
        "name": "AIUI-USB-MC",
    }]
    state = {"mics": hub_only}
    monkeypatch.setattr(ext_devices, "enumerate_ext_mics", lambda: list(state["mics"]))

    plugin = ext_devices.ExtMicPlugin({}, "omni_test", ros2=None)
    tool = plugin.get_tool()
    assert tool["configSchema"]["properties"]["device"]["x-options-action"] == "detect"

    det_hub = plugin.dispatch("detect", {"instance_id": "mic-1"})
    assert "Hub" in det_hub["help"]["device"]
    assert "静音" in det_hub["options"]["device"][0]["title"]

    # Plug in real USB mic -> detect refreshes and auto-select prefers non-warning mic
    state["mics"] = with_real_mic
    det_real = plugin.dispatch("detect", {"instance_id": "mic-1"})
    assert len(det_real["options"]["device"]) == 2

    captured: list[dict] = []
    monkeypatch.setattr(plugin, "_capture_loop", lambda inst: captured.append(dict(inst)))
    start_auto = plugin.dispatch("start", {"instance_id": "mic-auto"})
    assert start_auto["state"] == "running"
    assert start_auto["device"] == "plughw:1,0"
    plugin.dispatch("stop", {"instance_id": "mic-auto"})

    # Explicit config selection overrides auto-pick
    plugin.dispatch("config", {"instance_id": "mic-1", "device": "plughw:0,0", "device_name": "HubAudio"})
    start_cfg = plugin.dispatch("start", {"instance_id": "mic-1"})
    assert start_cfg["device"] == "plughw:0,0"
    assert start_cfg["device_name"] == "HubAudio"
    plugin.dispatch("stop", {"instance_id": "mic-1"})


# ── 7. Bundle, driver.yaml <-> config.yaml Sync & MCP HTTP Server ────────────

def test_driver_yaml_cards_match_bundle_tools_and_lifecycle():
    driver_meta = yaml.safe_load((OMNI_DIR / "driver.yaml").read_text(encoding="utf-8"))
    cfg = yaml.safe_load((OMNI_DIR / "config.yaml").read_text(encoding="utf-8"))

    hub = OmniTelemetryHub(ros2=None)
    backend = FakeMotionBackend()
    bundle = omni_main.OmniDeviceBundle(cfg, "omni_test", ros2=None, hub=hub, motion_backend=backend)
    tools = bundle.get_all_tools()

    tool_map = {t["name"]: t["type"] for t in tools}
    yaml_map = {c["name"]: c["type"] for c in driver_meta["cards"]}
    assert tool_map == yaml_map

    # Every actuator must have explicit x-resource EXCEPT switch_mode (whole-body global mutex)
    for t in tools:
        if t["type"] == "actuator" and t["name"] not in ("switch_mode", "smart_motion"):
            assert "x-resource" in t["inputSchema"], f"{t['name']} missing x-resource"

    # Every tool handles start/stop/info cleanly and returns plain dicts (never pre-wrapped MCP arrays)
    for t in tools:
        name = t["name"]
        if t["type"] == "resource":
            res = bundle.dispatch(name, {})
            assert isinstance(res, dict) and "urdf" in res
            continue
        info = bundle.dispatch(name, {"action": "info"})
        assert isinstance(info, dict), f"{name}.info returned {type(info)}"
        stop_r = bundle.dispatch(name, {"action": "stop"})
        assert isinstance(stop_r, dict) and stop_r.get("state") == "idle"


def test_mcp_http_server_initialize_list_call_and_upload(tmp_path, monkeypatch):
    cfg = yaml.safe_load((OMNI_DIR / "config.yaml").read_text(encoding="utf-8"))
    hub = OmniTelemetryHub(ros2=None)
    _seed_hub(hub)
    backend = FakeMotionBackend()
    bundle = omni_main.OmniDeviceBundle(cfg, "omni_test", ros2=None, hub=hub, motion_backend=backend)
    monkeypatch.setattr(omni_main, "_bundle", bundle)

    server = ThreadingHTTPServer(("127.0.0.1", 0), omni_main.make_handler())
    port = server.server_address[1]
    t = threading.Thread(target=server.serve_forever, daemon=True)
    t.start()
    try:
        def rpc(method, params=None, rid=1):
            body = json.dumps({"jsonrpc": "2.0", "id": rid, "method": method, "params": params or {}}).encode()
            req = urllib.request.Request(
                f"http://127.0.0.1:{port}/mcp",
                data=body,
                headers={"Content-Type": "application/json"},
                method="POST",
            )
            with urllib.request.urlopen(req, timeout=5) as resp:
                return json.loads(resp.read())

        init = rpc("initialize")
        assert init["result"]["serverInfo"]["name"] == "x-humanoid-omni-bundle"

        listed = rpc("tools/list")
        names = {tool["name"] for tool in listed["result"]["tools"]}
        assert {"model", "joints", "loco", "switch_mode", "loco_servo", "light", "smart_motion"} <= names

        call = rpc("tools/call", {"name": "switch_mode", "arguments": {"mode": "get_current_mode"}})
        payload = json.loads(call["result"]["content"][0]["text"])
        assert payload["walk_mode"] == WalkMode.STAND
        assert payload["authority"] == "AUTO"
    finally:
        server.shutdown()
        server.server_close()
