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
from common.odom import axis as odom_axis, parse_interface
from camera import CameraPlugin, DEPTH_TARGET_H, DEPTH_TARGET_W, encode_depth_to_zlib_640x480
import host_services
from joints_spec import (
    FIXED_POSE_TARGET_BY_MOTOR_ID,
    FSM_FIXED_POSE,
    FSM_LOCO_MODE,
    FSM_PASSIVE,
    FSM_RUN_MODE,
    FSM_TRANSITIONAL,
    FSM_UNKNOWN,
    OMNI_JOINTS,
    SbusKeyEvent,
    SetModeRequest,
    WALK_MODE_NAMES,
    WalkMode,
    walk_mode_description,
)
from loco import LocoPlugin
import main as omni_main
from common import vendor_runtime
from omni_state import LocoStatePlugin, OmniTelemetryHub, StatePlugin, classify_posture, estimate_13s_soc_pct


# ── Helpers & Fakes ──────────────────────────────────────────────────────────

class FakeMotionBackend:
    def __init__(self, *, mode_result=None, on_set_mode=None, on_sbus=None):
        self.started = False
        self.stopped = False
        self.velocities: list[tuple[float, float, float]] = []
        self.mode_calls: list[tuple[int, bool]] = []
        self.sbus_cmds: list[dict] = []
        self.mode_result = mode_result if mode_result is not None else {"success": True, "error_code": 0}
        self.on_set_mode = on_set_mode
        self.on_sbus = on_sbus

    def start(self):
        self.started = True

    def stop(self):
        self.stopped = True

    def publish_velocity(self, vx: float, vy: float, wz: float) -> bool:
        self.velocities.append((vx, vy, wz))
        return True

    def publish_sbus_command(self, **kwargs) -> bool:
        self.sbus_cmds.append(dict(kwargs))
        if self.on_sbus is not None:
            res = self.on_sbus(dict(kwargs))
            if res is not None:
                return bool(res)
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
    is_console: bool = True,
    estop: bool = False,
    quat=(1.0, 0.0, 0.0, 0.0),
    vx: float = 0.0,
    vy: float = 0.0,
    wz: float = 0.0,
    now_mono: float | None = None,
    seed_cmd_ctrl: bool | None = None,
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
    # In live rl_control, /body/cmd_ctrl streams at 400 Hz in all modes:
    # - WalkMode.ZERO (FIXEDPOSE): holds FixedPose target angles with kp=200
    # - WalkMode.STOP (PASSIVE): zero stiffness (kp=0) or mirroring actual q
    if seed_cmd_ctrl is True or (seed_cmd_ctrl is None and walk_mode == WalkMode.ZERO):
        kp_active = {mid: 200.0 for mid in FIXED_POSE_TARGET_BY_MOTOR_ID}
        hub.ingest_cmd_ctrl_dict(dict(FIXED_POSE_TARGET_BY_MOTOR_ID), kp_by_id=kp_active, now_mono=now_mono)
    elif seed_cmd_ctrl is None and walk_mode == WalkMode.STOP:
        kp_zero = {mid: 0.0 for mid in FIXED_POSE_TARGET_BY_MOTOR_ID}
        hub.ingest_cmd_ctrl_dict(dict(FIXED_POSE_TARGET_BY_MOTOR_ID), kp_by_id=kp_zero, now_mono=now_mono)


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
    assert joints_payload["timestamp_ms"] is not None

    # WalkMode 0..11 all have names and descriptions; SetModeRequest.LOCO aliases STAND (3)
    assert set(WALK_MODE_NAMES.keys()) == set(range(12))
    for code in range(12):
        assert not walk_mode_description(code).startswith("unrecognized")
    assert SetModeRequest.STAND == 3 and SetModeRequest.LOCO == 3 and SetModeRequest.LOCO == SetModeRequest.STAND


def test_posture_classification_angles():
    assert classify_posture((1.0, 0.0, 0.0, 0.0))["posture"] == "upright"
    # 30 deg roll around X -> quat = (cos(15 deg), sin(15 deg), 0, 0)
    q30 = (math.cos(math.radians(15)), math.sin(math.radians(15)), 0.0, 0.0)
    assert classify_posture(q30)["posture"] == "tilted"
    # 60 deg roll around X -> fallen
    q60 = (math.cos(math.radians(30)), math.sin(math.radians(30)), 0.0, 0.0)
    assert classify_posture(q60)["posture"] == "fallen"
    assert classify_posture(None)["posture"] == "unknown"


def test_all_data_json_sensor_payloads_are_strictly_flat_scalars():
    """Every data/json sensor card must emit 1 scalar per cell (no nested dicts/lists)."""
    hub = OmniTelemetryHub(ros2=None)
    state = StatePlugin({}, "omni_test", None, hub)
    loco_state = LocoStatePlugin({"hz": 10.0}, "omni_test", None, hub)
    published_loco: list[dict] = []
    loco_state._publish_string = lambda _pub, payload: published_loco.append(payload)
    loco_state._state_pub = object()
    loco_state._odom_pub = object()
    loco_state.start()
    _seed_hub(hub, walk_mode=WalkMode.WALK, is_console=True, vx=0.25, vy=-0.05, wz=0.35)
    # Also seed power board rails/MOS/branch currents to verify full power_board flattening
    power, _ = hub.get_power()
    assert power is not None
    power["bus"].update({"volt_24v_a": 24.1, "volt_24v_b": 24.0, "volt_12v": 12.1, "volt_5v": 5.0})
    power["mos_temperatures_c"] = {"waist": 31.0, "arm_a": 32.5, "arm_b": 33.0, "leg_a": 35.2, "leg_b": 34.8}
    power["branch_currents_a"] = {"waist": 0.4, "arm_a": 0.5, "arm_b": 0.5, "leg_a": 1.1, "leg_b": 1.0, "head": 0.1}
    power["software_version"] = 104
    power["hardware_version"] = 2

    payloads = {
        "imu": state.build_imu_payload(),
        "posture": hub.get_posture(),
        "battery": state.build_battery_payload(),
        "motors": state.build_motors_payload(),
        "power_board": state.build_power_board_payload(),
        "remote_event": state.build_remote_payload(),
        "loco_state": published_loco[0],
    }
    scalar_types = (int, float, str, bool, type(None))
    for card_name, payload in payloads.items():
        assert isinstance(payload, dict) and payload, f"{card_name} payload empty"
        for k, v in payload.items():
            assert isinstance(v, scalar_types), (
                f"{card_name}.{k} is {type(v).__name__} ({v!r}); expected flat scalar"
            )
    assert payloads["motors"]["count"] == 21
    assert payloads["motors"]["temp_hip_pitch_l_c"] == 30.0
    assert payloads["power_board"]["mos_temp_max_c"] == 35.2
    assert payloads["remote_event"]["key_event_new_name"] == "NONE"
    assert payloads["loco_state"]["vyaw_degs"] == pytest.approx(math.degrees(0.35), abs=0.05)
    assert payloads["loco_state"]["authority"] == "AUTO"
    assert payloads["loco_state"]["fsm_state"] == FSM_LOCO_MODE
    # BMS active (soc_pct=80.0) -> soc_source == "bms"
    assert payloads["battery"]["soc_pct"] == 80.0
    assert payloads["battery"]["soc_source"] == "bms"
    assert payloads["battery"]["soc_est_pct"] == pytest.approx(54.2, abs=0.5)


def test_battery_13s_voltage_soc_fallback_for_racing_pack():
    """When racing battery pack lacks BMS telemetry (soc=0, ver=0), fall back to calibrated 13S SOC."""
    assert estimate_13s_soc_pct(54.6) == 100.0
    assert estimate_13s_soc_pct(53.9) == 99.0
    assert estimate_13s_soc_pct(49.4) == 55.0
    assert estimate_13s_soc_pct(48.8) == pytest.approx(51.1, abs=0.5)
    assert estimate_13s_soc_pct(45.8) == 30.0
    assert estimate_13s_soc_pct(41.6) == 0.0
    assert estimate_13s_soc_pct(0.0) is None

    hub = OmniTelemetryHub(ros2=None)
    state = StatePlugin({}, "omni_test", None, hub)
    # Reproduce live omni-87 racing pack GS-07 V1.4: master_battery_voltage=48.8V, soc=0, soh=0, ver=0
    hub.ingest_power_dict({
        "battery_installed": 2,
        "battery_working": 1,
        "master_battery": {
            "voltage": 48.8, "current": 0.0, "soc_pct": 0.0,
            "soh": 100, "sop": 0, "temperature1": 0, "temperature2": 0, "warn": 0, "version": 0,
        },
        "little_battery": {"voltage": 0.0, "current": 0.0, "soc_pct": 0.0},
        "estop": {"active": False, "is_estop": False, "is_remote_estop": False, "estop_sta": 0},
        "is_power_on": True,
        "bus": {"voltage": 48.8, "current": -2.4},
    })
    bat = state.build_battery_payload()
    assert bat["soc_source"] == "voltage_est_13s"
    assert bat["soc_bms_raw_pct"] == 0.0
    assert bat["soc_pct"] == pytest.approx(51.1, abs=0.5)
    assert bat["soc_est_pct"] == bat["soc_pct"]
    assert bat["bus_current_a"] == pytest.approx(-2.4)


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

    _seed_hub(hub, walk_mode=WalkMode.WALK, is_console=True, vx=0.35, vy=-0.1, wz=0.25)
    assert len(published) == 2
    odom = published[1]
    assert odom["schema"] == "motus.odom/1"
    assert odom["vendor"]["stamp_source"] == "received"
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

    # 2) PASSIVE -> refused (must enter FIXEDPOSE first)
    _seed_hub(hub, walk_mode=WalkMode.STOP, is_console=True)
    res = loco.dispatch("enter_loco", {})
    assert "error" in res and "PASSIVE" in res["error"] and "next_action" in res and not backend.mode_calls

    # 3) FIXEDPOSE but MANUAL (is_console_control=False) -> refused
    _seed_hub(hub, walk_mode=WalkMode.ZERO, is_console=False)
    res = loco.dispatch("enter_loco", {})
    assert "error" in res and "MANUAL" in res["error"] and "enable_auto" in res["next_action"] and not backend.mode_calls

    # 4) FIXEDPOSE + AUTO but estop active -> refused
    _seed_hub(hub, walk_mode=WalkMode.ZERO, is_console=True, estop=True)
    res = loco.dispatch("enter_loco", {})
    assert "error" in res and "急停" in res["error"] and not backend.mode_calls

    # 5) FIXEDPOSE + AUTO but tilted 30 deg -> refused, with error & next_action FIRST in dict
    q30 = (math.cos(math.radians(15)), math.sin(math.radians(15)), 0.0, 0.0)
    _seed_hub(hub, walk_mode=WalkMode.ZERO, is_console=True, quat=q30)
    res = loco.dispatch("enter_loco", {})
    assert "error" in res and "倾角" in res["error"] and not backend.mode_calls
    assert list(res.keys())[:2] == ["error", "next_action"]

    # 6) Forbidden raw / non-existent modes -> refused
    for bad in ("damp", "zero_torque", "passive", "run", "run_mode", "lie2standup", "standup2lie"):
        r = loco.dispatch("switch_mode", {"mode": bad})
        assert "error" in r and not backend.mode_calls

    # Stale motion_status with old walk_mode=STAND must NEVER report balanced=True
    hub.ingest_motion_dict(
        {
            "vendor_stamp_ms": 1_750_000_000_000,
            "received_ms": 1_750_000_000_000,
            "walk_mode": WalkMode.STAND,
            "is_console_control": True,
            "is_swing_arm": False,
            "error_code": 0,
            "vx": 0.0, "vy": 0.0, "vz": 0.0, "wx": 0.0, "wy": 0.0, "wz": 0.0,
        },
        now_mono=time.monotonic() - 10.0,
    )
    stale_snap = loco.dispatch("switch_mode", {"mode": "get_current_mode"})
    assert stale_snap["motion_available"] is False
    assert stale_snap["fsm_state"] == FSM_UNKNOWN
    assert stale_snap["balanced"] is False

    # 7) Already in LOCOMODE -> idempotent no-op, no service call, no action_id
    _seed_hub(hub, walk_mode=WalkMode.STAND, is_console=True)
    res = loco.dispatch("enter_loco", {})
    assert "info" in res and "action_id" not in res and not backend.mode_calls


def test_switch_mode_enter_loco_async_acp_and_single_flight():
    hub = OmniTelemetryHub(ros2=None)
    _seed_hub(hub, walk_mode=WalkMode.ZERO, is_console=True)

    def _on_mode(req_mode, _swing):
        assert req_mode == SetModeRequest.LOCO
        # Simulate transition completing shortly after service returns
        threading.Timer(0.08, lambda: _seed_hub(hub, walk_mode=WalkMode.STAND, is_console=True)).start()
        return {"success": True, "error_code": 0}

    backend = FakeMotionBackend(on_set_mode=_on_mode)
    notified = []
    loco = LocoPlugin(
        {"enter_loco_timeout_s": 2.0, "enter_loco_settle_s": 0.15},
        "omni_test", hub, backend,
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
    assert detail["settled_s"] == pytest.approx(0.15)
    # Zero velocity must be held during settle
    assert backend.velocities[-1] == (0.0, 0.0, 0.0)


def test_estop_gate_fails_closed_when_power_status_missing_or_stale():
    """loco and switch_mode MUST refuse motion when /power/status is missing, malformed, or stale."""
    now_ms = 1_750_000_000_000
    hub = OmniTelemetryHub(ros2=None)
    # Seed ONLY /hric/motion/status (AUTO: is_console_control=True + STAND), with NO /power/status at all
    hub.ingest_motion_dict({
        "vendor_stamp_ms": now_ms, "received_ms": now_ms,
        "walk_mode": WalkMode.STAND, "is_console_control": True,
        "is_swing_arm": False, "error_code": 0,
        "vx": 0.0, "vy": 0.0, "vz": 0.0, "wx": 0.0, "wy": 0.0, "wz": 0.0,
    })
    backend = FakeMotionBackend()
    loco = LocoPlugin({}, "omni_test", hub, backend)

    # 1) Missing /power/status -> loco.move & switch_mode(enter_loco) refuse
    r_move = loco.dispatch("move", {"vx": 0.2, "duration": 1.0})
    assert "error" in r_move and "power/status" in r_move["error"]
    assert backend.velocities == []

    hub.ingest_motion_dict({
        "vendor_stamp_ms": now_ms, "received_ms": now_ms,
        "walk_mode": WalkMode.ZERO, "is_console_control": True,
        "is_swing_arm": False, "error_code": 0,
        "vx": 0.0, "vy": 0.0, "vz": 0.0, "wx": 0.0, "wy": 0.0, "wz": 0.0,
    })
    r_enter = loco.dispatch("enter_loco", {})
    assert "error" in r_enter and "power/status" in r_enter["error"]
    assert backend.mode_calls == []

    # 2) Stale /power/status (2.0s old > 1.5s status_stale_s) -> loco STILL refuses
    hub.ingest_motion_dict({
        "vendor_stamp_ms": now_ms, "received_ms": now_ms,
        "walk_mode": WalkMode.STAND, "is_console_control": True,
        "is_swing_arm": False, "error_code": 0,
        "vx": 0.0, "vy": 0.0, "vz": 0.0, "wx": 0.0, "wy": 0.0, "wz": 0.0,
    })
    hub.ingest_power_dict(
        {"estop": {"active": False, "is_estop": False, "is_remote_estop": False, "estop_sta": 0}, "is_power_on": True},
        now_mono=time.monotonic() - 2.0,
    )
    r_move_stale = loco.dispatch("move", {"vx": 0.2, "duration": 1.0})
    assert "error" in r_move_stale and ("过期" in r_move_stale["error"] or "stale" in r_move_stale["error"].lower())
    assert backend.velocities == []

    # 3) Fresh /power/status WITHOUT estop field (or estop.active missing/None) -> MUST fail closed
    for malformed_power in (
        {"is_power_on": True},
        {"estop": {}, "is_power_on": True},
        {"estop": {"active": None}, "is_power_on": True},
    ):
        hub.ingest_power_dict(malformed_power, now_mono=time.monotonic())
        active_val, detail = hub.is_estop_active()
        assert active_val is None
        assert detail["available"] is False
        assert detail["reason"] == "estop_field_missing"

        r_move_missing_field = loco.dispatch("move", {"vx": 0.2, "duration": 1.0})
        assert "error" in r_move_missing_field and "estop" in r_move_missing_field["error"]
        assert backend.velocities == []

        hub.ingest_motion_dict({
            "vendor_stamp_ms": now_ms, "received_ms": now_ms,
            "walk_mode": WalkMode.ZERO, "is_console_control": True,
            "is_swing_arm": False, "error_code": 0,
            "vx": 0.0, "vy": 0.0, "vz": 0.0, "wx": 0.0, "wy": 0.0, "wz": 0.0,
        })
        r_enter_missing_field = loco.dispatch("enter_loco", {})
        assert "error" in r_enter_missing_field and "estop" in r_enter_missing_field["error"]
        assert backend.mode_calls == []
        hub.ingest_motion_dict({
            "vendor_stamp_ms": now_ms, "received_ms": now_ms,
            "walk_mode": WalkMode.STAND, "is_console_control": True,
            "is_swing_arm": False, "error_code": 0,
            "vx": 0.0, "vy": 0.0, "vz": 0.0, "wx": 0.0, "wy": 0.0, "wz": 0.0,
        })


def test_loco_has_no_dry_run_and_executes_when_safe():
    hub = OmniTelemetryHub(ros2=None)
    backend = FakeMotionBackend()
    loco = LocoPlugin({"cmd_publish_hz": 50.0, "move_ramp_s": 0.0}, "omni_test", hub, backend)

    # loco card must NOT expose dry_run configSchema or config action
    loco_tool = loco.get_tools()[0]
    assert "configSchema" not in loco_tool
    assert "config" not in loco_tool["inputSchema"]["properties"]["action"]["enum"]
    assert "dry_run" not in loco_tool["inputSchema"]["properties"]

    # With safe state (AUTO: is_console=True + STAND + fresh non-estop), move immediately publishes live velocity
    _seed_hub(hub, walk_mode=WalkMode.STAND, is_console=True)
    move_r = loco.dispatch("move", {"vx": 0.3, "vyaw": 30.0, "duration": 0.08})
    assert move_r["state"] == "moving"
    assert "action_id" in move_r
    assert _wait_for(lambda: any(v[0] > 0.0 for v in backend.velocities), timeout=1.0)
    loco.dispatch("stop_move", {})

    # emergency_stop stays live & unconditional
    estop_r = loco.dispatch("emergency_stop", {})
    assert backend.mode_calls == [(SetModeRequest.STOP, False)]
    assert "warning" in estop_r


def test_motion_backend_publishes_twist_stamped_matching_libcommunication():
    import types
    from loco import OmniMotionBackend

    published = []

    class _FakeClock:
        def now(self):
            return types.SimpleNamespace(to_msg=lambda: types.SimpleNamespace(sec=123, nanosec=456))

    class _FakeTwistStamped:
        def __init__(self):
            self.header = types.SimpleNamespace(stamp=None, frame_id="")
            self.twist = types.SimpleNamespace(
                linear=types.SimpleNamespace(x=0.0, y=0.0, z=0.0),
                angular=types.SimpleNamespace(x=0.0, y=0.0, z=0.0),
            )

    fake_geom = types.ModuleType("geometry_msgs")
    fake_geom_msg = types.ModuleType("geometry_msgs.msg")
    fake_geom_msg.TwistStamped = _FakeTwistStamped
    orig_geom = sys.modules.get("geometry_msgs")
    orig_geom_msg = sys.modules.get("geometry_msgs.msg")
    sys.modules["geometry_msgs"] = fake_geom
    sys.modules["geometry_msgs.msg"] = fake_geom_msg
    try:
        be = OmniMotionBackend(ros2=None)
        be._node = types.SimpleNamespace(get_clock=lambda: _FakeClock())
        be._cmd_pub = types.SimpleNamespace(publish=lambda m: published.append(m))
        assert be.publish_velocity(0.3, -0.1, 0.5) is True
        assert len(published) == 1
        msg = published[0]
        assert isinstance(msg, _FakeTwistStamped)
        assert msg.header.frame_id == "base_link"
        assert msg.header.stamp.sec == 123
        assert msg.twist.linear.x == pytest.approx(0.3)
        assert msg.twist.linear.y == pytest.approx(-0.1)
        assert msg.twist.angular.z == pytest.approx(0.5)
    finally:
        if orig_geom is None:
            sys.modules.pop("geometry_msgs", None)
        else:
            sys.modules["geometry_msgs"] = orig_geom
        if orig_geom_msg is None:
            sys.modules.pop("geometry_msgs.msg", None)
        else:
            sys.modules["geometry_msgs.msg"] = orig_geom_msg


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

    # emergency_stop unconditionally invokes SetMotionMode(1) synchronously with NO action_id and NO password
    estop_res = loco.dispatch("emergency_stop", {})
    assert "action_id" not in estop_res
    assert estop_res["success"] is True and estop_res["status"] == "completed"
    assert backend.mode_calls == [(SetModeRequest.STOP, False)]
    assert "warning" in estop_res
    assert hub.is_env_stopped_latched() is True

    # When SetMotionMode(STOP) fails / times out, emergency_stop MUST report success=False + error + next_action
    # and MUST NOT falsely latch env_stopped_latched or claim the robot is damped/passive!
    hub_fail = OmniTelemetryHub(ros2=None)
    _seed_hub(hub_fail, walk_mode=WalkMode.STAND, is_console=True)
    backend_fail = FakeMotionBackend(mode_result={"success": False, "error": "service timeout"})
    loco_fail = LocoPlugin({}, "omni_test", hub_fail, backend_fail)
    fail_res = loco_fail.dispatch("emergency_stop", {})
    assert fail_res["success"] is False
    assert fail_res["status"] == "error"
    assert "error" in fail_res and "timeout" in fail_res["error"]
    assert "物理急停" in fail_res["next_action"]
    assert hub_fail.is_env_stopped_latched() is False
    assert loco_fail.dispatch("get_current_mode", {})["fsm_state"] == FSM_LOCO_MODE


def test_switch_mode_password_protection_and_config_update(monkeypatch):
    """Password must never leak in tools/list, fails closed when unset, allows dashboard ⚙ config, and blocks LLM _trace_id config."""
    monkeypatch.delenv("OMNI_MODE_SWITCH_PASSWORD", raising=False)
    hub = OmniTelemetryHub(ros2=None)
    _seed_hub(hub, walk_mode=WalkMode.STOP, is_console=False)

    # 1) Unconfigured password fails closed AND blocks LLM-traced config calls (_trace_id)
    backend_empty = FakeMotionBackend()
    loco_empty = LocoPlugin({}, "omni_test", hub, backend_empty)
    raw_empty_schema = json.dumps(loco_empty.get_tools()[1], ensure_ascii=False)
    assert "123456" not in raw_empty_schema
    pwd_schema = loco_empty.get_tools()[1]["configSchema"]["properties"]["password"]
    assert pwd_schema["format"] == "password"
    assert pwd_schema["x-sensitive"] is True
    assert pwd_schema["scope"] == "shared"
    assert "default" not in pwd_schema
    assert "error" in loco_empty.dispatch("switch_mode", {"mode": "enter_fixed_pose", "password": "123456"})
    assert "error" in loco_empty.dispatch("config", {"password": "x", "_trace_id": "llm-turn-1", "_tool_name": "switch_mode"})
    assert "error" in loco_empty.dispatch("switch_mode", {"mode": "enter_fixed_pose", "password": "x"})
    assert backend_empty.sbus_cmds == []
    # Empty or whitespace-only password MUST return an error (never {"status": "configured"})
    assert "error" in loco_empty.dispatch("config", {"password": "", "_tool_name": "switch_mode"})
    assert "error" in loco_empty.dispatch("config", {"password": "   ", "_tool_name": "switch_mode"})
    assert "error" in loco_empty.dispatch("switch_mode", {"mode": "enter_fixed_pose", "password": ""})
    # Unknown action returns explicit error dict rather than None
    unk = loco_empty.dispatch("nonexistent_action", {"_tool_name": "switch_mode"})
    assert isinstance(unk, dict) and "error" in unk
    # Non-ASCII (e.g. Chinese) operator passwords MUST work without TypeError from hmac.compare_digest
    loco_zh = LocoPlugin({}, "omni_test", hub, FakeMotionBackend())
    assert loco_zh.dispatch("config", {"password": "安全口令123", "_tool_name": "switch_mode"}) == {"status": "configured"}
    # Idempotent replay and wrong non-ASCII password must both work cleanly
    assert loco_zh.dispatch("config", {"password": "安全口令123", "_tool_name": "switch_mode"}) == {"status": "configured"}
    r_zh_wrong = loco_zh.dispatch("switch_mode", {"mode": "enable_auto", "password": "错误口令"})
    assert "error" in r_zh_wrong and r_zh_wrong.get("requires_password") is True
    # Rotation with non-ASCII current_password and new password succeeds
    assert loco_zh.dispatch(
        "config", {"password": "新口令456", "current_password": "安全口令123", "_tool_name": "switch_mode"}
    ) == {"status": "configured"}
    r_zh_ok = loco_zh.dispatch("switch_mode", {"mode": "enable_auto", "password": "新口令456"})
    assert r_zh_ok.get("requires_password") is not True

    # emergency_stop NEVER requires password even when password is unset
    assert "warning" in loco_empty.dispatch("switch_mode", {"mode": "emergency_stop"})

    # 2) Dashboard ⚙ tool-level config (no _trace_id) configures password without SSH & NEVER leaks it in tools/list
    hub = OmniTelemetryHub(ros2=None)
    _seed_hub(hub, walk_mode=WalkMode.STOP, is_console=False)
    secret = "site-ops-9942"

    def _on_c(cmd: dict):
        if cmd.get("key_event_new") == SbusKeyEvent.KEY_C_DOWN:
            _seed_hub(hub, walk_mode=WalkMode.STOP, is_console=False)
        return True

    backend = FakeMotionBackend(on_sbus=_on_c)
    loco = LocoPlugin({}, "omni_test", hub, backend)
    assert loco.dispatch("config", {"password": secret, "_tool_name": "switch_mode"}) == {"status": "configured"}
    # config call with no password key MUST report unchanged (never falsely configured)
    assert loco.dispatch("config", {"_tool_name": "switch_mode"})["status"] == "unchanged"
    # Password config on `loco` tool itself is rejected
    assert "error" in loco.dispatch("config", {"password": "bad", "_tool_name": "loco"})

    switch_tool = loco.get_tools()[1]
    assert switch_tool["name"] == "switch_mode"
    serialized_tool = json.dumps(switch_tool, ensure_ascii=False)
    assert secret not in serialized_tool
    assert "123456" not in serialized_tool
    assert "config" not in switch_tool["inputSchema"]["x-action-params"]

    # All 4 protected modes refuse missing or wrong password without emitting any SBUS frame
    for mode in ("enter_fixed_pose", "enable_auto", "disable_auto", "return_passive"):
        r_missing = loco.dispatch("switch_mode", {"mode": mode})
        assert "error" in r_missing and r_missing.get("requires_password") is True
        r_wrong = loco.dispatch("switch_mode", {"mode": mode, "password": "wrong"})
        assert "error" in r_wrong and r_wrong.get("requires_password") is True
    assert backend.sbus_cmds == []

    # LLM-traced config call AND mode-piggybacked config call CANNOT overwrite configured password
    assert "error" in loco.dispatch("config", {"password": "hacked", "_trace_id": "llm-turn-2", "_tool_name": "switch_mode"})
    assert "error" in loco.dispatch("config", {"password": "hacked", "mode": "enter_fixed_pose", "_tool_name": "switch_mode"})
    assert "error" in loco.dispatch("switch_mode", {"mode": "enter_fixed_pose", "password": "hacked"})

    # Even WITHOUT _trace_id, overwriting an already-active password without current_password MUST be refused!
    assert "error" in loco.dispatch("config", {"password": "rogue-no-trace", "_tool_name": "switch_mode"})
    assert "error" in loco.dispatch("config", {"password": "rogue-no-trace", "current_password": "wrong", "_tool_name": "switch_mode"})
    # Idempotent replay of the same password succeeds (Agent Core reconnect/restore)
    assert loco.dispatch("config", {"password": secret, "_tool_name": "switch_mode"}) == {"status": "configured"}

    # Rotating with matching current_password succeeds without leaking new password
    assert loco.dispatch(
        "config", {"password": "ops-2026", "current_password": secret, "_tool_name": "switch_mode"}
    ) == {"status": "configured"}
    assert "ops-2026" not in json.dumps(loco.get_tools()[1], ensure_ascii=False)
    r_old = loco.dispatch("switch_mode", {"mode": "enter_fixed_pose", "password": secret})
    assert "error" in r_old and r_old.get("requires_password") is True

    # Correct new password passes password gate (and telemetry-confirmed return_passive succeeds)
    _seed_hub(hub, walk_mode=WalkMode.ZERO, is_console=False)
    r_ok = loco.dispatch("switch_mode", {"mode": "return_passive", "password": "ops-2026"})
    assert r_ok.get("status") == "completed"
    assert r_ok.get("confirmed_by_telemetry") is True
    assert r_ok.get("recoverable") is True
    assert any(cmd.get("key_event_new") == SbusKeyEvent.KEY_C_DOWN for cmd in backend.sbus_cmds)

    # Unexpanded compose placeholder `${OMNI_MODE_SWITCH_PASSWORD:-}` MUST be ignored (fail closed!)
    monkeypatch.setenv("OMNI_MODE_SWITCH_PASSWORD", "${OMNI_MODE_SWITCH_PASSWORD:-}")
    loco_placeholder = LocoPlugin({}, "omni_test", hub, FakeMotionBackend())
    r_placeholder = loco_placeholder.dispatch(
        "switch_mode", {"mode": "enable_auto", "password": "${OMNI_MODE_SWITCH_PASSWORD:-}"}
    )
    assert "error" in r_placeholder and "尚未配置" in r_placeholder["error"]

    # OMNI_MODE_SWITCH_PASSWORD env var also provisions password out-of-band
    monkeypatch.setenv("OMNI_MODE_SWITCH_PASSWORD", "env-secret-77")
    loco_env = LocoPlugin({}, "omni_test", hub, FakeMotionBackend())
    assert "env-secret-77" not in json.dumps(loco_env.get_tools()[1], ensure_ascii=False)
    assert "error" in loco_env.dispatch("switch_mode", {"mode": "enable_auto", "password": "wrong"})
    r_env_ok = loco_env.dispatch("switch_mode", {"mode": "enable_auto", "password": "env-secret-77"})
    assert r_env_ok.get("requires_password") is not True

    # emergency_stop NEVER requires password
    r_estop = loco.dispatch("switch_mode", {"mode": "emergency_stop"})
    assert "error" not in r_estop and backend.mode_calls == [(SetModeRequest.STOP, False)]


def test_switch_mode_complete_state_machine_guards_and_guidance():
    """Every illegal transition is refused with actionable next_action; full legal flow works end-to-end."""
    hub = OmniTelemetryHub(ros2=None)
    op_pwd = "test-op-pwd"
    state_box = {"walk_mode": WalkMode.STOP, "is_console": False}

    def _apply_state():
        _seed_hub(hub, walk_mode=state_box["walk_mode"], is_console=state_box["is_console"])

    def _on_sbus(cmd: dict):
        ev = cmd.get("key_event_new")
        if ev == SbusKeyEvent.KEY_D_DOWN and state_box["walk_mode"] == WalkMode.STOP and not state_box["is_console"]:
            state_box["walk_mode"] = WalkMode.ZERO
            _apply_state()
        elif ev == SbusKeyEvent.KEY_A_DOWN and cmd.get("e") == 1 and cmd.get("f") == 1:
            state_box["is_console"] = not state_box["is_console"]
            _apply_state()
        elif ev == SbusKeyEvent.KEY_C_DOWN:
            state_box["walk_mode"] = WalkMode.STOP
            state_box["is_console"] = False
            _apply_state()
            hub.ingest_cmd_ctrl_dict(
                dict(FIXED_POSE_TARGET_BY_MOTOR_ID),
                kp_by_id={mid: 0.0 for mid in FIXED_POSE_TARGET_BY_MOTOR_ID},
            )
        return True

    def _on_mode(req_mode: int, _swing: bool):
        if req_mode == SetModeRequest.LOCO and state_box["is_console"] and state_box["walk_mode"] in (WalkMode.ZERO, WalkMode.RUN):
            state_box["walk_mode"] = WalkMode.STAND
            _apply_state()
            return {"success": True, "error_code": 0}
        if req_mode == SetModeRequest.STOP:
            state_box["walk_mode"] = WalkMode.STOP
            _apply_state()
            return {"success": True, "error_code": 0}
        return {"success": False, "error_code": -1}

    backend = FakeMotionBackend(on_set_mode=_on_mode, on_sbus=_on_sbus)
    notified = []
    loco = LocoPlugin(
        {
            "mode_switch_password": op_pwd,
            "fixed_pose_ramp_s": 0.05,
            "enter_loco_settle_s": 0.05,
            "enter_loco_timeout_s": 2.0,
        },
        "omni_test", hub, backend,
        acp_notify=lambda aid, st, res, tool="loco": notified.append((aid, st, res, tool)),
    )
    _apply_state()

    # ── Illegal transitions & exact next_action guidance ──
    # A) PASSIVE + MANUAL: enable_auto / enter_loco / loco.move ALL refused (must enter_fixed_pose first)
    r_auto_in_passive = loco.dispatch("enable_auto", {"password": op_pwd})
    assert "error" in r_auto_in_passive and "enter_fixed_pose" in r_auto_in_passive["next_action"]
    r_loco_in_passive = loco.dispatch("enter_loco", {})
    assert "error" in r_loco_in_passive and "enter_fixed_pose" in r_loco_in_passive["next_action"]
    r_move_in_passive = loco.dispatch("move", {"vx": 0.2, "duration": 1.0})
    assert "error" in r_move_in_passive and r_move_in_passive["next_action"].startswith("enter_fixed_pose")
    assert backend.sbus_cmds == [] and backend.mode_calls == []

    # B) PASSIVE + AUTO: enter_fixed_pose refused (D is ignored in AUTO -> must disable_auto first!)
    state_box.update({"walk_mode": WalkMode.STOP, "is_console": True})
    _apply_state()
    r_fp_in_auto = loco.dispatch("enter_fixed_pose", {"password": op_pwd})
    assert "error" in r_fp_in_auto and "disable_auto" in r_fp_in_auto["next_action"]
    r_move_pa = loco.dispatch("move", {"vx": 0.2, "duration": 1.0})
    assert "error" in r_move_pa and r_move_pa["next_action"].startswith("disable_auto")
    # disable_auto cleanly recovers PASSIVE + AUTO -> PASSIVE + MANUAL
    r_dis = loco.dispatch("disable_auto", {"password": op_pwd})
    assert r_dis["status"] == "completed" and r_dis["authority"] == "MANUAL"

    # C) RUN_MODE + MANUAL: enable_auto, enter_fixed_pose, and loco.move ALL refused
    state_box.update({"walk_mode": WalkMode.RUN, "is_console": False})
    _apply_state()
    assert "error" in loco.dispatch("enable_auto", {"password": op_pwd})
    assert "error" in loco.dispatch("enter_fixed_pose", {"password": op_pwd})
    assert "error" in loco.dispatch("move", {"vx": 0.2, "duration": 1.0})

    # D) LOCOMODE + AUTO: enter_fixed_pose FORBIDDEN (never press D while walking!)
    state_box.update({"walk_mode": WalkMode.STAND, "is_console": True})
    _apply_state()
    r_d_in_loco = loco.dispatch("enter_fixed_pose", {"password": op_pwd})
    assert "error" in r_d_in_loco and "return_passive" in r_d_in_loco["next_action"]

    # E) LOCOMODE + MANUAL: loco.move refused with enable_auto guidance
    state_box.update({"walk_mode": WalkMode.STAND, "is_console": False})
    _apply_state()
    r_m_man = loco.dispatch("move", {"vx": 0.2, "duration": 1.0})
    assert "error" in r_m_man and "enable_auto" in r_m_man["next_action"]

    # ── Full Legal Lifecycle: PASSIVE(MANUAL) -> FIXEDPOSE -> AUTO -> LOCOMODE -> return_passive -> recover -> estop ──
    state_box.update({"walk_mode": WalkMode.STOP, "is_console": False})
    _apply_state()
    notified.clear()

    # Step 1: enter_fixed_pose (D key, async ACP)
    r1 = loco.dispatch("enter_fixed_pose", {"password": op_pwd})
    assert r1["status"] == "executing" and r1["action_id"].startswith("omni_fsm_")
    assert _wait_for(lambda: len(notified) == 1, timeout=2.0)
    assert notified[0][1] == "completed" and notified[0][2]["fsm_state"] == FSM_FIXED_POSE

    # Step 2: enable_auto (E+F+A closed-loop)
    r2 = loco.dispatch("enable_auto", {"password": op_pwd})
    assert r2["status"] == "completed" and r2["authority"] == "AUTO" and r2["attempts"] == 1

    # Step 3: enter_loco (SetMotionMode(3), async ACP)
    r3 = loco.dispatch("enter_loco", {})
    assert r3["status"] == "executing"
    assert _wait_for(lambda: len(notified) == 2, timeout=2.0)
    assert notified[1][1] == "completed" and notified[1][2]["fsm_state"] == FSM_LOCO_MODE

    # Step 4: return_passive (C key, recoverable -> PASSIVE + MANUAL, NOT latched!)
    r4 = loco.dispatch("return_passive", {"password": op_pwd})
    assert r4["status"] == "completed" and r4["fsm_state"] == FSM_PASSIVE and r4["authority"] == "MANUAL"
    assert hub.is_env_stopped_latched() is False

    # Step 5: Recoverable! Can enter_fixed_pose again after return_passive
    r5 = loco.dispatch("enter_fixed_pose", {"password": op_pwd})
    assert r5["status"] == "executing"
    assert _wait_for(lambda: len(notified) == 3, timeout=2.0)
    assert notified[2][1] == "completed"

    # Step 6: emergency_stop (no password) -> permanent env_stopped_latched refuses ALL subsequent switches & motion
    r6 = loco.dispatch("emergency_stop", {})
    assert "warning" in r6 and hub.is_env_stopped_latched() is True
    for blocked_call in (
        ("enter_fixed_pose", {"password": op_pwd}),
        ("enable_auto", {"password": op_pwd}),
        ("disable_auto", {"password": op_pwd}),
        ("return_passive", {"password": op_pwd}),
        ("enter_loco", {}),
        ("move", {"vx": 0.2, "duration": 1.0}),
    ):
        res_b = loco.dispatch(blocked_call[0], blocked_call[1])
        assert "error" in res_b and "rl_control" in res_b["error"]


def test_fsm_state_resolution_when_walk_mode_stuck_at_zero():
    """Reproduces omni-87 vendor bug where MotionStatus.walk_mode stays 0 across all 4 policies."""
    now_ms = 1_750_000_000_000
    hub = OmniTelemetryHub(ros2=None)
    # Seed joints at arbitrary resting angles (away from FIXED_POSE_TARGET_BY_MOTOR_ID)
    _seed_hub(hub, walk_mode=WalkMode.STOP, is_console=False)
    body, _ = hub.get_body()
    assert body is not None
    for mid, m in body["motors_by_id"].items():
        m["q"] = 0.42

    # 1a) PASSIVE (live omni-87 signature): /body/cmd_ctrl mirrors actual q with real.kp=200 (spring torque=0)
    kp_zero = {mid: 0.0 for mid in FIXED_POSE_TARGET_BY_MOTOR_ID}
    kp_active = {mid: 200.0 for mid in FIXED_POSE_TARGET_BY_MOTOR_ID}
    passive_q = {mid: 0.42 for mid in FIXED_POSE_TARGET_BY_MOTOR_ID}
    hub.ingest_cmd_ctrl_dict(passive_q, kp_by_id=kp_active)
    fsm_live_p, src_live_p = hub.resolve_fsm_state()
    assert fsm_live_p == FSM_PASSIVE and src_live_p == "cmd_ctrl_passive"

    # 1b) PASSIVE (kp=0 variant): even if pos happens to match default angles, kp=0 -> FSM_PASSIVE
    hub.ingest_cmd_ctrl_dict(dict(FIXED_POSE_TARGET_BY_MOTOR_ID), kp_by_id=kp_zero)
    fsm, src = hub.resolve_fsm_state()
    assert fsm == FSM_PASSIVE and src == "cmd_ctrl_kp_zero"

    # 2) FIXEDPOSE: /body/cmd_ctrl holds FIXED_POSE_TARGET_BY_MOTOR_ID with kp=200 (even after q reaches target!)
    hub.ingest_cmd_ctrl_dict(dict(FIXED_POSE_TARGET_BY_MOTOR_ID), kp_by_id=kp_active)
    hub.ingest_cmd_ctrl_dict(dict(FIXED_POSE_TARGET_BY_MOTOR_ID), kp_by_id=kp_active)
    fsm2, src2 = hub.resolve_fsm_state()
    assert fsm2 == FSM_FIXED_POSE and src2 == "cmd_ctrl_fixed_pose"
    # description in get_current_mode MUST reflect FIXEDPOSE, never contradict with "PASSIVE"
    snap_fp = LocoPlugin({}, "omni_test", hub, FakeMotionBackend()).dispatch("get_current_mode", {})
    assert snap_fp["fsm_state"] == FSM_FIXED_POSE
    assert "FIXEDPOSE" in snap_fp["description"] and "PASSIVE" not in snap_fp["description"]

    # 3) Switch to AUTO (walk_mode STILL 0, actual q ALREADY at FIXED_POSE target!) -> enter_loco accepted,
    #    and once /body/cmd_ctrl diverges from static FixedPose angles, enter_loco confirms LOCOMODE!
    _seed_hub(hub, walk_mode=WalkMode.STOP, is_console=True)
    hub.ingest_cmd_ctrl_dict(dict(FIXED_POSE_TARGET_BY_MOTOR_ID), kp_by_id=kp_active)

    loco_cmd = {mid: val + 0.12 for mid, val in FIXED_POSE_TARGET_BY_MOTOR_ID.items()}

    def _on_mode(req_mode, _swing):
        assert req_mode == SetModeRequest.LOCO
        # Simulate LocoMode RL policy outputs departing from static FixedPose default angles
        threading.Timer(0.06, lambda: hub.ingest_cmd_ctrl_dict(loco_cmd, kp_by_id=kp_active)).start()
        return {"success": True, "error_code": 0}

    backend = FakeMotionBackend(on_set_mode=_on_mode)
    notified = []
    loco = LocoPlugin(
        {"enter_loco_settle_s": 0.05, "enter_loco_timeout_s": 2.0, "move_ramp_s": 0.0, "cmd_publish_hz": 50.0},
        "omni_test", hub, backend,
        acp_notify=lambda aid, st, res, tool="loco": notified.append((aid, st, res, tool)),
    )
    res = loco.dispatch("enter_loco", {})
    assert res["status"] == "executing"
    assert _wait_for(lambda: len(notified) == 1, timeout=2.0)
    assert notified[0][1] == "completed"
    assert notified[0][2]["fsm_state"] == FSM_LOCO_MODE
    assert hub.resolve_fsm_state()[0] == FSM_LOCO_MODE

    # Refresh live 400 Hz /body/cmd_ctrl stream (offline hub had only the one-shot Timer sample)
    hub.ingest_cmd_ctrl_dict(loco_cmd, kp_by_id=kp_active)
    # loco.move must now admit motion despite walk_mode==0!
    mv = loco.dispatch("move", {"vx": 0.25, "duration": 0.06})
    assert mv["state"] == "moving"
    loco.dispatch("stop_move", {})


def test_unactuated_legs_hard_fails_fixed_pose_and_refuses_enter_loco_with_solution():
    """If physical legs do not follow /body/cmd_ctrl (e.g. severed SHM/sem, fault, low-volt,
    or mechanical obstruction), enter_fixed_pose MUST fail (status='error') and enable_auto /
    enter_loco / repeated enter_fixed_pose MUST refuse with actionable recovery solutions."""
    hub = OmniTelemetryHub(ros2=None)
    op_pwd = "test-op-pwd"
    kp_active = {mid: 200.0 for mid in FIXED_POSE_TARGET_BY_MOTOR_ID}

    def _seed_limp_legs(
        *, walk_mode=WalkMode.STOP, is_console=False, volt=48.4, err=0, curr=0.04, tau=0.1,
    ):
        _seed_hub(hub, walk_mode=walk_mode, is_console=is_console, seed_cmd_ctrl=False)
        body, _ = hub.get_body()
        assert body is not None
        for mid in FIXED_POSE_TARGET_BY_MOTOR_ID:
            body["motors_by_id"][mid]["q"] = -0.04   # limp straight leg, 0.60 rad away from knee +0.5585!
            body["motors_by_id"][mid]["voltage"] = volt
            body["motors_by_id"][mid]["current"] = curr
            body["motors_by_id"][mid]["tau"] = tau
            body["motors_by_id"][mid]["error"] = err

    def _on_sbus(cmd: dict):
        if cmd.get("key_event_new") == SbusKeyEvent.KEY_D_DOWN:
            # rl_control transitions internally to FIXEDPOSE and sends target angles,
            # while body_control fails to receive /body/cmd_ctrl so actual_q stays limp!
            hub.ingest_cmd_ctrl_dict(dict(FIXED_POSE_TARGET_BY_MOTOR_ID), kp_by_id=kp_active)
            hub.ingest_cmd_ctrl_dict(dict(FIXED_POSE_TARGET_BY_MOTOR_ID), kp_by_id=kp_active)
        elif cmd.get("key_event_new") == SbusKeyEvent.KEY_C_DOWN:
            # rl_control returns to PASSIVE (mirrors actual q, drops to MANUAL)
            _seed_limp_legs(walk_mode=WalkMode.STOP, is_console=False, volt=48.4, err=0)
            hub.ingest_cmd_ctrl_dict({mid: -0.04 for mid in FIXED_POSE_TARGET_BY_MOTOR_ID}, kp_by_id=kp_active)
        return True

    backend = FakeMotionBackend(on_sbus=_on_sbus)
    notified = []
    loco = LocoPlugin(
        {"mode_switch_password": op_pwd, "fixed_pose_ramp_s": 0.05}, "omni_test", hub, backend,
        acp_notify=lambda aid, st, res, tool="loco": notified.append((aid, st, res, tool)),
    )

    # 1) Case A: SHM / body_control not receiving /body/cmd_ctrl (48.4V OK, err=0, near-0 A/Nm, legs limp)
    _seed_limp_legs(walk_mode=WalkMode.STOP, is_console=False, volt=48.4, err=0)
    hub.ingest_cmd_ctrl_dict({mid: -0.04 for mid in FIXED_POSE_TARGET_BY_MOTOR_ID}, kp_by_id=kp_active)
    res_fp = loco.dispatch("enter_fixed_pose", {"password": op_pwd})
    assert res_fp["status"] == "executing"
    assert _wait_for(lambda: len(notified) == 1, timeout=2.0)
    _aid, status, detail, _tool = notified[0]
    assert status == "error"
    assert detail["cause"] == "cmd_ctrl_not_actuated"
    assert "body_control" in detail["error"] and "sem.fastrtps_*" in detail["solution"]
    assert "systemctl" in detail["solution"] and "整机重启" in detail["solution"]
    assert "0660" in detail["solution"] and "0666" not in detail["solution"]
    assert detail["max_leg_tracking_error_rad"] > 0.55

    # get_current_mode MUST immediately flag actuation_healthy=False + recovery solution
    snap = loco.dispatch("get_current_mode", {})
    assert snap["fsm_state"] == FSM_FIXED_POSE
    assert snap["actuation_healthy"] is False
    assert snap["actuation_cause"] == "cmd_ctrl_not_actuated"
    assert "整机重启" in snap["recommended_next_action"]

    # Repeated enter_fixed_pose AND enable_auto MUST also refuse with solution (not silently say "已在 FIXEDPOSE")
    sbus_before = len(backend.sbus_cmds)
    res_fp_again = loco.dispatch("enter_fixed_pose", {"password": op_pwd})
    assert list(res_fp_again.keys())[:3] == ["error", "solution", "next_action"]
    assert res_fp_again["cause"] == "cmd_ctrl_not_actuated"
    res_auto_blocked = loco.dispatch("enable_auto", {"password": op_pwd})
    assert list(res_auto_blocked.keys())[:3] == ["error", "solution", "next_action"]
    assert res_auto_blocked["cause"] == "cmd_ctrl_not_actuated"
    assert len(backend.sbus_cmds) == sbus_before

    # enter_loco MUST refuse without ever calling SetMotionMode(3), with error & solution FIRST!
    _seed_limp_legs(walk_mode=WalkMode.STOP, is_console=True, volt=48.4, err=0)
    hub.ingest_cmd_ctrl_dict(dict(FIXED_POSE_TARGET_BY_MOTOR_ID), kp_by_id=kp_active)
    res_loco = loco.dispatch("enter_loco", {})
    assert list(res_loco.keys())[:3] == ["error", "solution", "next_action"]
    assert res_loco["cause"] == "cmd_ctrl_not_actuated"
    assert "sem.fastrtps_*" in res_loco["solution"]
    assert backend.mode_calls == []

    # 2) Case B: Motor error code -> distinct motor_fault diagnosis & solution
    _seed_limp_legs(walk_mode=WalkMode.STOP, is_console=True, volt=48.4, err=7)
    res_fault = loco.dispatch("enter_loco", {})
    assert res_fault["cause"] == "motor_fault"
    assert "err=7" in res_fault["error"]
    assert "断电重启" in res_fault["solution"]

    # 3) Case C: Low motor voltage -> distinct low_motor_voltage diagnosis & solution
    _seed_limp_legs(walk_mode=WalkMode.STOP, is_console=True, volt=12.0, err=0)
    res_lowv = loco.dispatch("enter_loco", {})
    assert res_lowv["cause"] == "low_motor_voltage"
    assert "12.0 V" in res_lowv["error"]
    assert "电池" in res_lowv["solution"]

    # 4) Case D: High current/torque while off-target -> leg_obstructed (NOT misdiagnosed as SHM!)
    _seed_limp_legs(walk_mode=WalkMode.STOP, is_console=True, volt=48.4, err=0, curr=4.5, tau=12.0)
    res_obs = loco.dispatch("enter_loco", {})
    assert res_obs["cause"] == "leg_obstructed"
    assert "卡滞" in res_obs["error"] and "障碍物" in res_obs["solution"]
    assert "sem.fastrtps_*" not in res_obs["solution"]

    # Safety escape hatches (return_passive) MUST still work even while legs are unactuated!
    res_ret = loco.dispatch("return_passive", {"password": op_pwd})
    assert res_ret["status"] == "completed" and res_ret["mode"] == "return_passive"

    # 5) Once legs actually track FIXEDPOSE within 0.35 rad, enter_loco succeeds cleanly!
    _seed_hub(hub, walk_mode=WalkMode.STOP, is_console=True)
    hub.ingest_cmd_ctrl_dict(dict(FIXED_POSE_TARGET_BY_MOTOR_ID), kp_by_id=kp_active)
    hub.ingest_cmd_ctrl_dict(dict(FIXED_POSE_TARGET_BY_MOTOR_ID), kp_by_id=kp_active)
    res_ok = loco.dispatch("enter_loco", {})
    assert res_ok["status"] == "executing"


def test_unconfirmed_transitions_never_fabricate_fsm_state_and_passive_near_fixed_pose():
    """Unconfirmed C/D pulses must NEVER write fake tracked state; passive joints near FixedPose stay PASSIVE."""
    hub = OmniTelemetryHub(ros2=None)
    op_pwd = "test-op-pwd"
    kp_active = {mid: 200.0 for mid in FIXED_POSE_TARGET_BY_MOTOR_ID}

    # 1) Passive robot whose resting joint angles happen to be within 0.02 rad of FIXED_POSE targets
    #    while /body/cmd_ctrl mirrors actual q -> MUST classify as PASSIVE, NOT FIXED_POSE!
    _seed_hub(hub, walk_mode=WalkMode.STOP, is_console=False)
    body, _ = hub.get_body()
    assert body is not None
    near_fixed = {mid: val + 0.02 for mid, val in FIXED_POSE_TARGET_BY_MOTOR_ID.items()}
    for mid, q_val in near_fixed.items():
        body["motors_by_id"][mid]["q"] = q_val
    hub.ingest_cmd_ctrl_dict(near_fixed, kp_by_id=kp_active)
    hub.ingest_cmd_ctrl_dict(near_fixed, kp_by_id=kp_active)
    fsm_near, src_near = hub.resolve_fsm_state()
    assert fsm_near == FSM_PASSIVE and src_near == "cmd_ctrl_passive"

    # 2) Ignored D pulse: telemetry stays PASSIVE -> enter_fixed_pose MUST fail and NOT fabricate FIXED_POSE
    backend_noop = FakeMotionBackend()
    notified = []
    loco = LocoPlugin(
        {
            "mode_switch_password": op_pwd,
            "sbus_pulse_timeout_s": 0.25,
            "fixed_pose_ramp_s": 0.05,
            # Static offline hub is not refreshed during the ~0.58 s two-attempt C-pulse poll
            "status_stale_s": 1.0,
            "leg_telemetry_stale_s": 1.0,
        },
        "omni_test", hub, backend_noop,
        acp_notify=lambda aid, st, res, tool="loco": notified.append((aid, st, res, tool)),
    )
    r_fp = loco.dispatch("enter_fixed_pose", {"password": op_pwd})
    assert r_fp["status"] == "executing"
    assert _wait_for(lambda: len(notified) == 1, timeout=2.0)
    assert notified[0][1] == "error"
    assert notified[0][2]["confirmed_by_telemetry"] is False
    assert notified[0][2]["fsm_state"] == FSM_PASSIVE
    assert loco.dispatch("get_current_mode", {})["fsm_state"] == FSM_PASSIVE

    # 3) Ignored C pulse while robot is balancing in LOCOMODE -> return_passive MUST NOT report completed or passive!
    _seed_hub(hub, walk_mode=WalkMode.STAND, is_console=True)
    r_ret = loco.dispatch("return_passive", {"password": op_pwd})
    assert "error" in r_ret and r_ret.get("status") != "completed"
    assert r_ret["confirmed_by_telemetry"] is False
    assert r_ret["fsm_state"] == FSM_LOCO_MODE
    assert loco.dispatch("get_current_mode", {})["fsm_state"] == FSM_LOCO_MODE

    # Also test omni-87 walk_mode==0 LOCOMODE with ignored C pulse
    _seed_hub(hub, walk_mode=WalkMode.STOP, is_console=True)
    loco_cmd = {mid: val + 0.15 for mid, val in FIXED_POSE_TARGET_BY_MOTOR_ID.items()}
    hub.ingest_cmd_ctrl_dict(loco_cmd, kp_by_id=kp_active)
    hub.set_tracked_fsm_state(FSM_LOCO_MODE)
    r_ret_wm0 = loco.dispatch("return_passive", {"password": op_pwd})
    assert "error" in r_ret_wm0 and r_ret_wm0.get("status") != "completed"
    assert r_ret_wm0["confirmed_by_telemetry"] is False
    assert r_ret_wm0["fsm_state"] == FSM_LOCO_MODE
    assert loco.dispatch("get_current_mode", {})["fsm_state"] == FSM_LOCO_MODE


def test_leg_actuation_gate_fails_closed_when_cmd_ctrl_or_body_missing_or_stale():
    """Missing or stale /body/cmd_ctrl or /body/status MUST fail closed (cause='telemetry_unavailable'),
    never passing as actuation_healthy=True."""
    op_pwd = "test-op-pwd"
    kp_active = {mid: 200.0 for mid in FIXED_POSE_TARGET_BY_MOTOR_ID}

    # 1) Missing /body/cmd_ctrl in FIXEDPOSE -> actuation_healthy=False, enable_auto & enter_loco refuse!
    hub = OmniTelemetryHub(ros2=None)
    _seed_hub(hub, walk_mode=WalkMode.ZERO, is_console=False, seed_cmd_ctrl=False)
    backend = FakeMotionBackend()
    loco = LocoPlugin({"mode_switch_password": op_pwd}, "omni_test", hub, backend)

    snap_missing = loco.dispatch("get_current_mode", {})
    assert snap_missing["fsm_state"] == FSM_FIXED_POSE
    assert snap_missing["actuation_healthy"] is False
    assert snap_missing["actuation_cause"] == "telemetry_unavailable"
    assert "/body/cmd_ctrl" in snap_missing["recommended_next_action"]

    r_auto_missing = loco.dispatch("enable_auto", {"password": op_pwd})
    assert r_auto_missing["cause"] == "telemetry_unavailable"
    assert "solution" in r_auto_missing and backend.sbus_cmds == []

    _seed_hub(hub, walk_mode=WalkMode.ZERO, is_console=True, seed_cmd_ctrl=False)
    r_loco_missing = loco.dispatch("enter_loco", {})
    assert r_loco_missing["cause"] == "telemetry_unavailable"
    assert backend.mode_calls == []

    # 2) Stale /body/cmd_ctrl (0.8s > 0.5s leg_telemetry_stale_s, even though < 1.5s status_stale_s) -> MUST fail closed!
    hub.ingest_cmd_ctrl_dict(
        dict(FIXED_POSE_TARGET_BY_MOTOR_ID),
        kp_by_id=kp_active,
        now_mono=time.monotonic() - 0.8,
    )
    snap_stale_cmd = loco.dispatch("get_current_mode", {})
    assert snap_stale_cmd["actuation_healthy"] is False
    assert snap_stale_cmd["actuation_cause"] == "telemetry_unavailable"
    r_loco_stale_cmd = loco.dispatch("enter_loco", {})
    assert r_loco_stale_cmd["cause"] == "telemetry_unavailable"
    assert "过期" in r_loco_stale_cmd["error"]
    assert backend.mode_calls == []

    # 3) Fresh /body/cmd_ctrl but stale /body/status (0.8s > 0.5s leg_telemetry_stale_s) -> MUST ALSO fail closed!
    hub.ingest_cmd_ctrl_dict(dict(FIXED_POSE_TARGET_BY_MOTOR_ID), kp_by_id=kp_active, now_mono=time.monotonic())
    hub._body_mono = time.monotonic() - 0.8
    r_loco_stale_body = loco.dispatch("enter_loco", {})
    assert r_loco_stale_body["cause"] == "telemetry_unavailable"
    assert "/body/status" in r_loco_stale_body["error"]
    assert backend.mode_calls == []


def test_continuous_move_omits_action_id_and_stops_cleanly_without_acp_hang():
    """Continuous move (duration <= 0) follows unitree/g1: omits action_id so ACP never
    registers an unbounded wait blocking stop_move, streams velocity, and halts cleanly on stop_move."""
    hub = OmniTelemetryHub(ros2=None)
    _seed_hub(hub, walk_mode=WalkMode.STAND, is_console=True)
    backend = FakeMotionBackend()
    notified = []
    loco = LocoPlugin(
        {"move_ramp_s": 0.0, "cmd_publish_hz": 50.0},
        "omni_test", hub, backend,
        acp_notify=lambda aid, st, res, tool="loco": notified.append((aid, st, res, tool)),
    )
    res = loco.dispatch("move", {"vx": 0.25, "duration": 0.0})
    assert res["state"] == "moving"
    assert "action_id" not in res
    assert _wait_for(lambda: any(v[0] > 0.2 for v in backend.velocities), timeout=1.0)
    stop_res = loco.dispatch("stop_move", {})
    assert stop_res["stopped"] is True and stop_res["had_active_move"] is True
    assert backend.velocities[-1] == (0.0, 0.0, 0.0)
    assert notified == []


# ── 4. loco Timed Move & Interrupt Hooks ─────────────────────────────────────

def test_loco_move_clamps_and_notifies_acp():
    hub = OmniTelemetryHub(ros2=None)
    _seed_hub(hub, walk_mode=WalkMode.STAND, is_console=True)
    backend = FakeMotionBackend()
    notified = []
    loco = LocoPlugin(
        {"max_vx_forward": 0.5, "max_move_duration_s": 5.0, "cmd_publish_hz": 50.0},
        "omni_test", hub, backend,
        acp_notify=lambda aid, st, res, tool="loco": notified.append((aid, st, res, tool)),
    )

    # Tool & move descriptions must clearly state velocity bounds and deg/s unit
    loco_tool = loco.get_tools()[0]
    assert "deg/s" in loco_tool["description"]
    assert "[-0.4, 0.5]" in loco_tool["description"]
    assert "deg/s" in loco_tool["inputSchema"]["x-action-params"]["move"]["description"]
    assert loco_tool["inputSchema"]["properties"]["vyaw"]["maximum"] == 45.0
    assert "default" not in loco_tool["inputSchema"]["properties"]["duration"]
    assert loco_tool["inputSchema"]["x-action-params"]["move"]["required"] == ["duration"]

    # Omitting duration MUST default safely to bounded default_move_duration_s (NEVER unbounded walk!)
    loco_short = LocoPlugin(
        {"cmd_publish_hz": 50.0, "move_ramp_s": 0.0, "default_move_duration_s": 0.1},
        "omni_test", hub, backend,
        acp_notify=lambda aid, st, res, tool="loco": notified.append((aid, st, res, tool)),
    )
    omitted_r = loco_short.dispatch("move", {"vx": 0.2})
    assert omitted_r["duration"] == pytest.approx(0.1)
    assert "action_id" in omitted_r
    assert _wait_for(lambda: len(notified) == 1, timeout=1.5)
    assert notified[0][1] == "completed"
    notified.clear()
    backend.velocities.clear()

    # loco.move must clamp vx to 0.5 & vyaw to 45 deg/s, convert vyaw to rad/s for backend, and fire ACP
    res = loco.dispatch("move", {"vx": 1.2, "vy": 0.0, "vyaw": 90.0, "duration": 0.12})
    assert res["state"] == "moving"
    assert res["vx"] == 0.5
    assert res["vyaw"] == 45.0
    assert res["vyaw_unit"] == "deg/s"
    assert res["vyaw_rad_s"] == pytest.approx(math.radians(45.0), abs=1e-3)
    assert "action_id" in res

    assert _wait_for(lambda: len(notified) == 1, timeout=2.0)
    assert notified[0][0] == res["action_id"]
    assert notified[0][1] == "completed"
    # Active published velocities must ramp softly at start and reach full clamped target (0.5, pi/4)
    non_zero_vxs = [vx for vx, _vy, _wz in backend.velocities if vx > 0.0]
    assert len(non_zero_vxs) >= 2
    assert non_zero_vxs[0] < 0.5  # soft-start ramp
    assert any(
        math.isclose(vx, 0.5) and math.isclose(wz, math.radians(45.0), abs_tol=1e-4)
        for vx, _vy, wz in backend.velocities
    )
    # Final published velocity must be explicit zero stop
    assert backend.velocities[-1] == (0.0, 0.0, 0.0)
    # Must NEVER call SetMotionMode(STOP)
    assert backend.mode_calls == []


def test_loco_stop_move_interrupt_hooks_without_emergency_latch():
    hub = OmniTelemetryHub(ros2=None)
    _seed_hub(hub, walk_mode=WalkMode.STAND, is_console=True)
    backend = FakeMotionBackend()
    loco = LocoPlugin({}, "omni_test", hub, backend)

    loco_tool = next(t for t in loco.get_tools() if t["name"] == "loco")
    assert loco_tool["inputSchema"]["x-hooks"] == {
        "on_interrupt_motion": {"action": "stop_move"},
        "on_interrupt_all": {"action": "stop_move"},
    }

    out = loco.dispatch("stop_move", {})
    assert out["stopped"] is True
    assert backend.velocities[-1] == (0.0, 0.0, 0.0)
    assert backend.mode_calls == []


# ── 5. Optional Built-in Camera (`camera_rgb`, `camera_depth`) ───────────────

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


def test_camera_rgb_ingest_and_camera_info():
    published_rgb: list[bytes] = []
    cam = CameraPlugin({"rgb_hz": 30.0}, "omni_test", None, on_rgb_publish=published_rgb.append)

    info_before = cam.dispatch("info", {"_tool_name": "camera_rgb"})
    assert info_before["available"] is False
    parsed_before = common_camera_info.parse(info_before["camera_info"][0])
    assert parsed_before.source == "unknown"

    k_640 = [600.0, 0.0, 320.0, 0.0, 600.0, 240.0, 0.0, 0.0, 1.0]
    assert cam.ingest_camera_info("color", 640, 480, k_640, [0.0] * 5) is True

    cam.start()
    try:
        fake_jpg = b"\xff\xd8\xff\xe0\x00\x10JFIF\x00testjpeg\xff\xd9"
        cam.ingest_jpeg_bytes(fake_jpg, width=640, height=480)
        assert published_rgb == [fake_jpg]
        info_after = cam.dispatch("info", {"_tool_name": "camera_rgb"})
        assert info_after["state"] == "running"
        assert info_after["available"] is True
        parsed_after = common_camera_info.parse(info_after["camera_info"][0])
        assert parsed_after.source == "derived-from-K"
        assert parsed_after.width == 640 and parsed_after.height == 480

        # Stopping camera_rgb transitions its info to idle; stopping both stops workers
        assert cam.dispatch("stop", {"_tool_name": "camera_rgb"})["state"] == "idle"
        assert cam.dispatch("info", {"_tool_name": "camera_rgb"})["state"] == "idle"
        assert cam.dispatch("info", {"_tool_name": "camera_depth"})["state"] == "running"
        assert cam.dispatch("stop", {"_tool_name": "camera_depth"})["state"] == "idle"
        assert cam.is_running() is False
    finally:
        cam.stop()

    # Missing cv2 (default slim build without INSTALL_CAMERA_DEPS=1) MUST surface error immediately
    # on camera_rgb start (not pretend running) and fail gracefully on frame ingest without crashing
    import builtins
    real_import = builtins.__import__
    def _no_cv2(name, *a, **kw):
        if name == "cv2":
            raise ImportError("No module named 'cv2'")
        return real_import(name, *a, **kw)
    builtins.__import__ = _no_cv2
    try:
        start_no_cv2 = cam.dispatch("start", {"_tool_name": "camera_rgb"})
        assert start_no_cv2["state"] == "error"
        assert start_no_cv2["available"] is False
        assert "INSTALL_CAMERA_DEPS=1" in start_no_cv2["error"]

        ok = cam._process_rgb_item({"raw": b"\x00" * 12, "width": 2, "height": 2, "encoding": "rgb8"})
        assert ok is False
        assert "INSTALL_CAMERA_DEPS=1" in (cam.dispatch("info", {"_tool_name": "camera_rgb"})["error"] or "")
    finally:
        builtins.__import__ = real_import


# ── 6b. One-Click Host Service Bootstrap (`host_services.py`) ───────────────

def test_host_services_bootstrap_is_idempotent_and_respects_live_telemetry(tmp_path, monkeypatch):
    fake_sock = tmp_path / "system_bus_socket"
    fake_sock.write_text("")

    hub = OmniTelemetryHub(ros2=None)
    # Simulate operator already having body_control running manually (live /body/status)
    hub.ingest_body_dict({"motors_by_id": {}, "imu": {}, "remote_control": None})

    calls: list[list[str]] = []

    def fake_runner(cmd: list[str], _timeout: float):
        calls.append(cmd)
        joined = " ".join(cmd)
        if "LoadUnit" in joined:
            unit = cmd[-1].replace("string:", "")
            return 0, f"/org/freedesktop/systemd1/unit/{unit.replace('.', '_2e')}", ""
        if "ActiveState" in joined:
            # livox is already active; rl_control is inactive
            if "livox" in joined:
                return 0, "   variant       string \"active\"\n", ""
            return 0, "   variant       string \"inactive\"\n", ""
        if "StartUnit" in joined:
            return 0, "/org/freedesktop/systemd1/job/42", ""
        return 1, "", "unexpected"

    cfg = yaml.safe_load((OMNI_DIR / "config.yaml").read_text(encoding="utf-8"))
    monkeypatch.delenv("OMNI_AUTO_START_HOST_SERVICES", raising=False)
    res = host_services.ensure_host_services(
        {**cfg["host_services"], "startup_wait_s": 0.0},
        hub=hub,
        socket_path=str(fake_sock),
        runner=fake_runner,
        which=lambda name: "/usr/bin/dbus-send" if name == "dbus-send" else None,
        sleep_fn=lambda _s: None,
    )
    assert res["backend"] == "dbus-send"
    # body_control skipped due to live telemetry
    assert res["results"]["body_control.service"]["reason"] == "telemetry_already_live"
    # rl_control started via idempotent StartUnit
    assert res["results"]["rl_control.service"]["action"] == "started"
    # livox skipped because systemd already reports active
    assert res["results"]["livox_mid360s.service"]["reason"] == "already_active"
    # NEVER calls StopUnit or RestartUnit
    assert all("StopUnit" not in " ".join(c) and "RestartUnit" not in " ".join(c) for c in calls)
    # dbus-send MUST use --bus= (message bus with Hello()), NEVER --address= (peer-to-peer NoReply)
    dbus_calls = [c for c in calls if c and c[0].endswith("dbus-send")]
    assert dbus_calls
    assert all(any(arg.startswith("--bus=unix:path=") for arg in c) for c in dbus_calls)
    assert all(not any(arg.startswith("--address=") for arg in c) for c in dbus_calls)

    # Env var OMNI_AUTO_START_HOST_SERVICES=0 disables bootstrap completely
    monkeypatch.setenv("OMNI_AUTO_START_HOST_SERVICES", "0")
    disabled = host_services.ensure_host_services(
        {"auto_start": True, "startup_wait_s": 0.0},
        hub=hub,
        socket_path=str(fake_sock),
        runner=fake_runner,
        which=lambda name: "/usr/bin/dbus-send" if name == "dbus-send" else None,
        sleep_fn=lambda _s: None,
    )
    assert disabled["enabled"] is False


def test_host_services_warns_when_stale_sem_relaxed_while_rl_control_already_running(tmp_path, monkeypatch, capsys):
    """Host service bootstrap enforces ALLOWED_HOST_UNITS allowlist, grants group-scoped 0660 (never 0666),
    and emits shm_warning when stale root-owned sem.fastrtps_* is adjusted while services are already running."""
    import os
    fake_sock = tmp_path / "system_bus_socket"
    fake_sock.write_text("")
    fake_shm = tmp_path / "shm"
    fake_shm.mkdir()
    sem_file = fake_shm / "sem.fastrtps_port7004_mutex"
    sem_file.write_bytes(b"sem")
    sem_file.chmod(0o644)
    # Plant a symlink named fastrtps_evil pointing outside — O_NOFOLLOW MUST refuse to follow it!
    outside_target = tmp_path / "outside_secret"
    outside_target.write_bytes(b"secret")
    outside_target.chmod(0o600)
    evil_link = fake_shm / "fastrtps_evil_symlink"
    evil_link.symlink_to(outside_target)

    hub = OmniTelemetryHub(ros2=None)
    hub.ingest_body_dict({"motors_by_id": {}, "imu": {}, "remote_control": None})
    hub.ingest_motion_dict({"walk_mode": 0, "is_console_control": False})

    dbus_units_seen: list[str] = []

    def fake_runner(cmd: list[str], _timeout: float):
        joined = " ".join(cmd)
        dbus_units_seen.append(joined)
        if "LoadUnit" in joined:
            return 0, "/org/freedesktop/systemd1/unit/livox", ""
        if "ActiveState" in joined:
            return 0, '   variant       string "active"\n', ""
        return 1, "", "unexpected"

    chowned: list[tuple[str, int, int]] = []

    def fake_chown(path: str, uid: int, gid: int):
        chowned.append((path, uid, gid))

    cfg = yaml.safe_load((OMNI_DIR / "config.yaml").read_text(encoding="utf-8"))
    units_with_rogue = list(cfg["host_services"]["units"]) + [{"unit": "sshd.service"}]
    monkeypatch.delenv("OMNI_AUTO_START_HOST_SERVICES", raising=False)
    res = host_services.ensure_host_services(
        {**cfg["host_services"], "startup_wait_s": 0.0, "units": units_with_rogue},
        hub=hub,
        socket_path=str(fake_sock),
        shm_dir=str(fake_shm),
        shm_group_gid=1000,
        shm_owner_uid=os.geteuid(),
        chown_fn=fake_chown,
        runner=fake_runner,
        which=lambda name: "/usr/bin/dbus-send" if name == "dbus-send" else None,
        sleep_fn=lambda _s: None,
    )
    # Non-allowlisted unit MUST be rejected without ever touching D-Bus
    assert res["results"]["sshd.service"] == {"action": "rejected", "reason": "unit_not_allowlisted"}
    assert all("sshd.service" not in c for c in dbus_units_seen)
    # SHM file MUST be group-scoped 0660 (NEVER world-writable 0666!) with gid=1000
    assert (sem_file.stat().st_mode & 0o777) == 0o660
    assert any(gid == 1000 and path.endswith("sem.fastrtps_port7004_mutex") for path, _u, gid in chowned)
    # Symlink target MUST remain completely untouched (0600, never chowned or chmodded!)
    assert (outside_target.stat().st_mode & 0o777) == 0o600
    assert all("fastrtps_evil_symlink" not in path and "outside_secret" not in path for path, _u, _g in chowned)
    assert res["results"]["rl_control.service"]["action"] == "skipped"
    assert "shm_warning" in res
    assert "0660" in res["shm_warning"]
    assert "systemctl stop rl_control.service" in res["shm_warning"]
    captured_out = capsys.readouterr().out
    assert "sem.fastrtps_port7004_mutex" in captured_out
    assert "[host_services] summary:" in captured_out
    # Warning MUST also be recorded on hub and surfaced by loco.info() / switch_mode(get_current_mode)
    assert hub.get_host_services_result()["shm_warning"] == res["shm_warning"]
    loco = LocoPlugin({}, "omni_test", hub, FakeMotionBackend())
    assert loco.dispatch("info", {})["host_services_warning"] == res["shm_warning"]
    assert loco.dispatch("switch_mode", {"mode": "get_current_mode"})["host_services_warning"] == res["shm_warning"]


def test_remote_event_prefers_sbus_and_does_not_flicker_against_body_status(tmp_path):
    """Once /sbus_data/event is live, dummy zero BodyStatus.remote_control must never flicker remote_event."""
    hub = OmniTelemetryHub(ros2=None)
    state = StatePlugin({}, "omni_test", None, hub)
    published = []
    state._publish_json = lambda key, payload: published.append((key, payload))
    hub.add_remote_listener(state._on_remote_update)

    sbus_rc = {
        "source": "/sbus_data/event",
        "key_event_new": 0, "key_event_old": 0,
        "buttons": {"a": -1, "b": -1, "c": -1, "d": -1, "e": 0, "f": 0, "g": 0, "h": 0},
        "sticks": {"x1": -0.0, "y1": -0.0, "x2": 0.0, "y2": 0.0},
    }
    body_dummy = {
        "motors_by_id": {}, "imu": {},
        "remote_control": {
            "source": "/body/status",
            "key_event_new": 0, "key_event_old": 0,
            "buttons": {"a": 0, "b": 0, "c": 0, "d": 0, "e": 0, "f": 0, "g": 0, "h": 0},
            "sticks": {"x1": 0.0, "y1": 0.0, "x2": 0.0, "y2": 0.0},
        },
    }

    now = time.monotonic()
    hub.ingest_sbus_dict(sbus_rc, now_mono=now)
    # Interleave 500 Hz dummy /body/status + 75 Hz unchanged /sbus_data/event
    for i in range(5):
        hub.ingest_body_dict(body_dummy, now_mono=now + 0.002 * (i + 1))
        hub.ingest_sbus_dict(sbus_rc, now_mono=now + 0.01 * (i + 1))

    # Only the initial SBUS frame should have triggered an immediate publish (zero flicker!)
    assert len(published) == 1
    assert published[0][1]["source"] == "/sbus_data/event"
    assert published[0][1]["btn_a"] == -1
    assert str(published[0][1]["stick_x1"]) == "0.0"

    # Heartbeat payload must also stick to /sbus_data/event even when /body/status is newer
    hb = state.build_remote_payload()
    assert hb["source"] == "/sbus_data/event"
    assert hb["btn_a"] == -1
    assert hb["stale"] is False

    # Even when /sbus_data/event goes quiet >= 5.0 s while /body/status is fresh, NEVER fabricate
    # an all-zero /body/status frame — keep /sbus_data/event source and mark stale=True honestly!
    hub._sbus_mono = time.monotonic() - 8.0
    hub.ingest_body_dict(body_dummy, now_mono=time.monotonic())
    hb_stale = state.build_remote_payload()
    assert hb_stale["source"] == "/sbus_data/event"
    assert hb_stale["btn_a"] == -1
    assert hb_stale["stale"] is True
    assert hb_stale["age_s"] >= 5.0

    # Also verify _grant_fastdds_shm_group sets group-rw 0660 (never 0666) on BOTH fastrtps_* AND sem.fastrtps_* only
    import os
    import host_services
    shm_f = tmp_path / "fastrtps_test123"
    sem_f = tmp_path / "sem.fastrtps_port7004_mutex"
    other_f = tmp_path / "other_file"
    shm_f.write_bytes(b"x")
    sem_f.write_bytes(b"s")
    other_f.write_bytes(b"y")
    os.chmod(shm_f, 0o644)
    os.chmod(sem_f, 0o644)
    os.chmod(other_f, 0o644)
    chowned_files: list[str] = []
    assert host_services._grant_fastdds_shm_group(
        str(tmp_path),
        target_gid=1000,
        owner_uid=os.geteuid(),
        chown_fn=lambda p, _u, _g: chowned_files.append(p),
    ) == 2
    assert (os.stat(shm_f).st_mode & 0o777) == 0o660
    assert (os.stat(sem_f).st_mode & 0o777) == 0o660
    assert (os.stat(other_f).st_mode & 0o777) == 0o644
    assert len(chowned_files) == 2


def test_lidar_pack_pointcloud_xyz_compacts_26b_and_filters_zero_nan():
    import struct
    from omni_state import _pack_pointcloud_xyz

    # Build 4 Livox Mid-360s 26-byte points: valid, (0,0,0) padding, NaN, valid
    p_valid1 = struct.pack("<fff", 1.25, -0.5, 0.75) + b"\x00" * 14
    p_zero = struct.pack("<fff", 0.0, 0.0, 0.0) + b"\xaa" * 14
    p_nan = struct.pack("<fff", float("nan"), 1.0, 2.0) + b"\xbb" * 14
    p_valid2 = struct.pack("<fff", -2.0, 3.5, 0.1) + b"\xcc" * 14
    raw = p_valid1 + p_zero + p_nan + p_valid2

    step, count, payload = _pack_pointcloud_xyz(26, 4, raw)
    assert step == 12
    assert count == 2
    assert len(payload) == 24
    x1, y1, z1, x2, y2, z2 = struct.unpack("<ffffff", payload)
    assert math.isclose(x1, 1.25, abs_tol=1e-6)
    assert math.isclose(y1, -0.5, abs_tol=1e-6)
    assert math.isclose(z1, 0.75, abs_tol=1e-6)
    assert math.isclose(x2, -2.0, abs_tol=1e-6)
    assert math.isclose(y2, 3.5, abs_tol=1e-6)
    assert math.isclose(z2, 0.1, abs_tol=1e-6)

    # Non-buffer/malformed input triggering exception inside packing MUST drop as (12, 0, b""),
    # never returning a non-12B point_step layout that violates sensor/pointcloud.
    assert _pack_pointcloud_xyz(26, 4, [0] * 104) == (12, 0, b"")  # type: ignore[arg-type]

    # LidarPlugin stop/start pauses queuing/publishing and reflects state honestly in info()
    import types
    from omni_state import LidarPlugin
    lidar = LidarPlugin({"hz": 10.0}, "omni_test", ros2=None)
    assert lidar.dispatch("info", {})["state"] == "running"
    assert lidar.dispatch("stop", {})["state"] == "idle"
    assert lidar.dispatch("info", {})["state"] == "idle"
    fake_msg = types.SimpleNamespace(point_step=26, width=4, height=1, data=raw)
    lidar._on_cloud(fake_msg, "/livox/lidar")
    assert lidar._pending_item is None  # paused -> does not enqueue
    assert lidar.dispatch("start", {})["state"] == "running"
    lidar._last_pub_mono = 0.0
    lidar._on_cloud(fake_msg, "/livox/lidar")
    assert lidar._pending_item is not None
    assert "error" in lidar.dispatch("bogus_action", {})


def test_hardening_listeners_estop_payloads_and_http_content_length(monkeypatch):
    """Covers listener dedup/removal, honest None estop_active in sensor cards, and HTTP Content-Length guards."""
    hub = OmniTelemetryHub(ros2=None)
    state = StatePlugin({}, "omni_test", None, hub)
    # Missing estop.active -> battery & power_board report None (never falsely False)
    hub.ingest_power_dict({"is_power_on": True, "master_battery": {"voltage": 48.0}, "bus": {"voltage": 48.0}})
    assert state.build_battery_payload()["estop_active"] is None
    assert state.build_power_board_payload()["estop_active"] is None

    # _on_power_status gates on firmware booleans (is_estop / is_remote_estop), NOT unmeasured raw pin estop_sta
    import types
    def _fake_power_msg(*, is_estop=False, is_remote_estop=False, estop_sta=0):
        return types.SimpleNamespace(
            header=types.SimpleNamespace(stamp=types.SimpleNamespace(sec=10, nanosec=0)),
            is_estop=types.SimpleNamespace(data=is_estop),
            is_remote_estop=types.SimpleNamespace(data=is_remote_estop),
            is_power_on=types.SimpleNamespace(data=True),
            estop_sta=estop_sta,
            software_version=1, hardware_version=1, battery_installed=1, battery_working=1,
            master_battery_voltage=48.5, master_battery_current=-2.0, master_battery_power=80.0,
            master_battery_soh=100, master_battery_sop=100, master_battery_temperature1=25,
            master_battery_temperature2=25, master_battery_warn=0, master_battery_version=15,
            little_battery_voltage=0.0, little_battery_current=0.0, little_battery_power=0.0,
            work_time=100, bus_volt=48.5, bus_current=-2.0, a_volt_24v=24.0, b_volt_24v=24.0,
            volt_12v=12.0, volt_5v=5.0, waist_temp=30.0, arm_a_temp=30.0, arm_b_temp=30.0,
            leg_a_temp=30.0, leg_b_temp=30.0, waist_curr=0.1, arm_a_curr=0.1, arm_b_curr=0.1,
            leg_a_curr=0.1, leg_b_curr=0.1, head_curr=0.1,
        )

    hub._on_power_status(_fake_power_msg(is_estop=False, is_remote_estop=False, estop_sta=1))
    act, det = hub.is_estop_active()
    assert act is False and det["estop_sta"] == 1
    hub._on_power_status(_fake_power_msg(is_estop=True, is_remote_estop=False, estop_sta=0))
    act2, _ = hub.is_estop_active()
    assert act2 is True

    # StatePlugin & LocoStatePlugin dispatch("stop") genuinely pause publishing & report idle
    published_state: list[str] = []
    state._publish_json = lambda k, _p: published_state.append(k)
    assert state.dispatch("stop", {"_tool_name": "remote_event"})["state"] == "idle"
    assert state.dispatch("info", {"_tool_name": "remote_event"})["state"] == "idle"
    assert state.dispatch("info", {"_tool_name": "battery"})["state"] == "running"
    state._on_remote_update({"buttons": {"a": 1}, "sticks": {}, "key_event_new": 2})
    assert published_state == []  # stopped remote_event does NOT publish
    assert state.dispatch("start", {"_tool_name": "remote_event"})["state"] == "running"
    assert state.dispatch("info", {"_tool_name": "remote_event"})["state"] == "running"
    assert "error" in state.dispatch("info", {})  # explicit error when _tool_name missing

    loco_pub: list[dict] = []
    loco_state = LocoStatePlugin({"hz": 10.0}, "omni_test", None, hub)
    loco_state._publish_string = lambda _pub, payload: loco_pub.append(payload)
    loco_state._state_pub = object()
    loco_state._odom_pub = object()
    loco_state.start()
    assert loco_state.dispatch("stop", {})["state"] == "idle"
    assert loco_state.dispatch("info", {})["state"] == "idle"
    _seed_hub(hub, walk_mode=WalkMode.STAND, is_console=True)
    assert loco_pub == []  # stopped loco_state does NOT publish
    assert loco_state.dispatch("start", {})["state"] == "running"
    loco_state._last_pub_mono = 0.0
    _seed_hub(hub, walk_mode=WalkMode.STAND, is_console=True)
    assert len(loco_pub) >= 2
    assert "error" in loco_state.dispatch("bogus_action", {})

    # Listener deduplication & cleanup across start/stop cycles
    state.start()
    state.start()
    assert len(hub._remote_listeners) == 1
    state.stop()
    assert len(hub._remote_listeners) == 0

    loco_state.start()
    assert len(hub._motion_listeners) == 1
    loco_state.stop()
    assert len(hub._motion_listeners) == 0

    # MCP HTTP server rejects an invalid Content-Length cleanly with 400
    import http.client
    cfg = yaml.safe_load((OMNI_DIR / "config.yaml").read_text(encoding="utf-8"))
    bundle = vendor_runtime.DriverBundle(omni_main.build_plugins(cfg, "omni_test", None, hub=hub, motion_backend=FakeMotionBackend()))
    server = ThreadingHTTPServer(("127.0.0.1", 0), vendor_runtime.make_handler(lambda: bundle, omni_main.SERVER_NAME, omni_main.DRIVER_ID, block_browser=True))
    port = server.server_address[1]
    t = threading.Thread(target=server.serve_forever, daemon=True)
    t.start()
    try:
        conn = http.client.HTTPConnection("127.0.0.1", port, timeout=5)
        conn.request("POST", "/mcp", body=b"", headers={"Content-Length": "abc"})
        r_bad = conn.getresponse()
        assert r_bad.status == 400
        r_bad.read()
        conn.close()

    finally:
        server.shutdown()
        server.server_close()


# ── 7. Bundle, driver.yaml <-> config.yaml Sync & MCP HTTP Server ────────────

def test_driver_yaml_cards_match_bundle_tools_and_lifecycle():
    driver_meta = yaml.safe_load((OMNI_DIR / "driver.yaml").read_text(encoding="utf-8"))
    cfg = yaml.safe_load((OMNI_DIR / "config.yaml").read_text(encoding="utf-8"))

    hub = OmniTelemetryHub(ros2=None)
    backend = FakeMotionBackend()
    bundle = vendor_runtime.DriverBundle(omni_main.build_plugins(cfg, "omni_test", None, hub=hub, motion_backend=backend))
    tools = bundle.get_all_tools()

    tool_map = {t["name"]: t["type"] for t in tools}
    yaml_map = {c["name"]: c["type"] for c in driver_meta["cards"]}
    assert tool_map == yaml_map
    assert len(tool_map) == len(tools) == 13
    assert tool_map["loco_servo"] == "actuator"
    # The interrupt must still stop a physical loco move. Pausing the
    # independently subscribed preview cannot replace that hook.
    hooks = {t["name"]: t["inputSchema"]["x-hooks"]
             for t in tools if t["name"] in {"loco", "loco_servo"}}
    for event in ("on_interrupt_motion", "on_interrupt_all"):
        assert hooks["loco"][event] == {"action": "stop_move"}
        assert hooks["loco_servo"][event] == {"action": "pause"}
    assert {
        "light", "speaker", "smart_motion",
        "camera_rgb", "camera_depth", "ext_mic", "ext_camera",
    }.isdisjoint(tool_map)

    # Every sensor card must keep inputSchema.properties empty so Canvas never renders an Execute action
    for t in tools:
        if t["type"] == "sensor":
            assert t.get("inputSchema", {}).get("properties", {}) == {}, (
                f"sensor {t['name']} exposes inputSchema properties: {t.get('inputSchema')}"
            )

    # Existing motion tools retain their resources. A preview holds no physical channel.
    for t in tools:
        if t["name"] == "loco_servo":
            assert t["inputSchema"]["x-resource"] == ["base_preview"]
            assert t["topic_in"][0]["format"] == "control/velocity"
        elif t["type"] == "actuator" and t["name"] != "switch_mode":
            assert t["inputSchema"]["x-resource"] == "base"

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

    # Opting in optional built-in camera (`camera_rgb` + `camera_depth`) in config.yaml cleanly loads it
    import copy
    cfg_opt = copy.deepcopy(cfg)
    cfg_opt["plugins"]["camera"]["enabled"] = True
    bundle_opt = vendor_runtime.DriverBundle(omni_main.build_plugins(cfg_opt, "omni_test", None, hub=hub, motion_backend=backend))
    opt_tools = {t["name"]: t for t in bundle_opt.get_all_tools()}
    assert len(opt_tools) == 15
    assert {"camera_rgb", "camera_depth"} <= set(opt_tools)
    assert opt_tools["camera_rgb"]["inputSchema"]["properties"] == {}
    assert opt_tools["camera_depth"]["inputSchema"]["properties"] == {}


def test_mcp_http_server_initialize_list_call_and_upload(tmp_path, monkeypatch):
    cfg = yaml.safe_load((OMNI_DIR / "config.yaml").read_text(encoding="utf-8"))
    hub = OmniTelemetryHub(ros2=None)
    _seed_hub(hub)
    backend = FakeMotionBackend()
    bundle = vendor_runtime.DriverBundle(omni_main.build_plugins(cfg, "omni_test", None, hub=hub, motion_backend=backend))

    server = ThreadingHTTPServer(("127.0.0.1", 0), vendor_runtime.make_handler(lambda: bundle, omni_main.SERVER_NAME, omni_main.DRIVER_ID, block_browser=True))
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
        assert {"model", "joints", "loco", "switch_mode", "lidar_cloud", "loco_servo"} <= names
        assert {
            "light", "speaker", "smart_motion",
            "camera_rgb", "camera_depth", "ext_mic", "ext_camera",
        }.isdisjoint(names)

        call = rpc("tools/call", {"name": "loco_servo", "arguments": {"action": "info"}})
        preview = json.loads(call["result"]["content"][0]["text"])
        assert preview["physical_output"] is False
        assert preview["feedback"]["topic"] == "/hric/motion/status"
        assert not (backend.velocities or backend.mode_calls or backend.sbus_cmds)

        call = rpc("tools/call", {"name": "switch_mode", "arguments": {"mode": "get_current_mode"}})
        payload = json.loads(call["result"]["content"][0]["text"])
        assert payload["walk_mode"] == WalkMode.STAND
        assert payload["authority"] == "AUTO"
    finally:
        server.shutdown()
        server.server_close()


def _preview_bundle(cfg, hub, backend):
    return vendor_runtime.DriverBundle(omni_main.build_plugins(
        cfg, "omni_test", None, hub=hub, motion_backend=backend))


def test_navi_preview_legacy_mount_and_explicit_disable(capsys):
    hub, backend = OmniTelemetryHub(), FakeMotionBackend()
    plugins = {"loco": {"enabled": False}, "loco_state": {"enabled": False}}
    for value in ({}, {"dry_run": False}, {"enabled": True, "dry_run": False}):
        bundle = _preview_bundle({"plugins": {**plugins, "loco_servo": value}}, hub, backend)
        info = bundle.dispatch("loco_servo", {"action": "info"})
        assert info["dry_run"] is True and info["physical_output"] is False
        assert info["feedback"]["state"] == "missing"
        assert all(ax["value"] is None for ax in info["feedback"]["axes"].values())
        assert bundle.dispatch("loco_servo", {"action": "start", "input_topic": "/cmd"})["state"] == "error"
        assert not any(t["name"] in {"loco", "loco_state"} for t in bundle.get_all_tools())

    legacy = _preview_bundle({}, hub, backend)
    before = [t for t in legacy.get_all_tools() if t["name"] != "loco_servo"]
    assert len(before) == 12
    assert "plugins.loco_servo" not in capsys.readouterr().out
    for value in ({"enabled": False}, {"enabled": "false"}, {"enabled": "true"}, {"enabled": 1}, {"enabled": 0},
                  {"enabled": None}, {"enabled": "private-setting\nsecond-line"}, False, None):
        disabled = _preview_bundle({"plugins": {"loco_servo": value}}, hub, backend)
        assert disabled.get_all_tools() == before
        assert disabled.dispatch("loco_servo", {"action": "info"}) is None
        captured = capsys.readouterr()
        if isinstance(value, dict) and value["enabled"] is False:
            assert "plugins.loco_servo" not in captured.out
        else:
            key = "plugins.loco_servo.enabled" if isinstance(value, dict) else "plugins.loco_servo"
            assert key in captured.out and "已禁用" in captured.out
            assert "private-setting" not in captured.out + captured.err
            assert "second-line" not in captured.out + captured.err
    assert not backend.started


def test_navi_preview_uses_loco_state_default_and_respects_override(monkeypatch):
    from omni_state import LocoStatePlugin
    monkeypatch.setattr(LocoStatePlugin, "DEFAULT_STALE_TIMEOUT_S", .25, raising=False)
    hub, backend = OmniTelemetryHub(), FakeMotionBackend()
    for settings, expected in (({}, .25), ({"stale_timeout_s": .4}, .4),
                               ({"stale_timeout_s": "0.4"}, .4), ({"stale_timeout_s": "4e-1"}, .4)):
        bundle = _preview_bundle({"plugins": {"loco_state": settings}}, hub, backend)
        info = bundle.dispatch("loco_servo", {"action": "info"})
        assert info["feedback"]["max_age_s"] == expected
        assert LocoStatePlugin(settings, "test", None, hub)._stale_timeout_s == expected
    assert not backend.started


def test_navi_preview_invalid_timeout_never_falls_back(monkeypatch):
    hub, backend = OmniTelemetryHub(), FakeMotionBackend()
    monkeypatch.setattr(time, "monotonic", lambda: 42.0)
    monkeypatch.setattr(time, "time_ns", lambda: 100_000_000_000)
    hub.ingest_motion_dict({"vendor_stamp_ms": 99_990, "received_ms": 99_995,
                            "error_code": 0, "vx": .3, "vy": .1, "wz": .1}, now_mono=41.99)
    # The preview also reads this setting when the separate state card is off.
    for bad in (True, False, 0, -1, "0", "-0.1", math.nan, math.inf, "NaN", "-inf",
                "1e999", 10**400, None, [], {}, "", "0.4 seconds"):
        cfg = {"plugins": {"loco_state": {"enabled": False, "stale_timeout_s": bad},
                           "loco_servo": {"waist_limits": {"vx_m_s": [-.1, .1]}}}}
        bundle = _preview_bundle(cfg, hub, backend)
        data = bundle.dispatch("loco_servo", {"action": "info"})["feedback"]
        assert data["state"] == "invalid_timeout" and data["available"] is False
        assert data["max_age_s"] is None and data["axes"]["vx"]["over_limit"] is None
        json.dumps(data, allow_nan=False)
    assert not backend.started


def test_navi_preview_isolated_from_motion_even_on_stop(monkeypatch):
    hub, backend = OmniTelemetryHub(), FakeMotionBackend()
    bundle = _preview_bundle({}, hub, backend)
    card = next(p for p in bundle.plugins if getattr(p, "PREFIX", "") == "loco_servo")
    calls, closed = [], []

    def subscribe(topic, receive):
        calls.append(receive)
        return lambda: closed.append(topic)

    def dispatch(action, **args):
        return bundle.dispatch("loco_servo", {"action": action, **args})

    monkeypatch.setattr(card, "_subscribe", subscribe)
    clock = 1700000000000
    monkeypatch.setattr(time, "time_ns", lambda: clock * 1_000_000)
    monkeypatch.setattr(time, "time", lambda: clock / 1000)
    monkeypatch.setattr(time, "monotonic", lambda: clock / 1000)
    topic = "/navi/cmd"
    assert dispatch("start", input_topic=topic, dry_run=False)["state"] == "error"
    assert dispatch("config", dry_run=False)["state"] == "error"
    assert dispatch("start", input_topics=[topic, topic])["state"] == "error"
    assert not calls
    assert dispatch("start", input_topic=topic)["state"] == "ready"
    clock += 10
    cmd = {"schema": "motus.control/1", "source": "mcp__actucore__navi", "seq": 1,
           "ttl_ms": 200, "mode": "twist", "dof": 6, "stamp_ms": clock, "obs_stamp_ms": clock,
           "values": [.3, -.2, 0, 0, 0, .4]}
    calls[0](json.dumps({**cmd, "resource": "head"}))
    assert dispatch("info")["rejected"] == 1
    calls[0](json.dumps(cmd))
    info = dispatch("info")
    assert info["preview"] == [.1, -.1, 0, 0, 0, .15]
    assert info["feedback"]["state"] == "missing"
    assert info["control_interface"]["frame"] == "base_link"
    clock += 210
    assert dispatch("info")["preview"] == [0] * 6
    assert dispatch("pause")["state"] == "paused"
    assert dispatch("resume")["state"] == "ready"
    assert dispatch("stop")["state"] == "idle"
    assert dispatch("start", input_topic=topic)["state"] == "ready"
    clock += 5
    calls[0](json.dumps({**cmd, "stamp_ms": clock, "obs_stamp_ms": clock}))
    assert dispatch("info")["accepted"] == 0
    card.stop()
    assert closed == [topic, topic]
    assert not (backend.started or backend.velocities or backend.mode_calls or backend.sbus_cmds)


def test_navi_preview_waist_velocity_is_not_a_base_link_command(monkeypatch):
    hub = OmniTelemetryHub(status_topic="/test/motion")
    backend = FakeMotionBackend()
    bounds = {"vx_m_s": [-.25, .4], "vy_m_s": [-.15, .15], "wz_rad_s": [-.2, .3]}
    cfg = {"plugins": {"loco_servo": {"waist_limits": bounds},
                       "loco_state": {"status_topic": "/test/motion", "stale_timeout_s": .4}}}
    bundle = _preview_bundle(cfg, hub, backend)
    legacy = _preview_bundle({}, hub, backend)
    monkeypatch.setattr(time, "monotonic", lambda: 42.0)
    monkeypatch.setattr(time, "time_ns", lambda: 100_000_000_000)
    sample = {"vendor_stamp_ms": 99_950, "received_ms": 99_990, "walk_mode": 5,
              "error_code": 0, "vx": -.3, "vy": .15, "wz": -.24}

    def inspect(data, age=.01):
        hub.ingest_motion_dict(data, now_mono=42 - age)
        info = bundle.dispatch("loco_servo", {"action": "info"})
        json.dumps(info, allow_nan=False)
        return info["feedback"]

    good = inspect(sample)
    assert good["available"] is True
    assert good["topic"] == "/test/motion"
    assert good["frame"] == "waist"
    assert good["age_s"] == pytest.approx(.01)
    assert good["sample_age_s"] == pytest.approx(.05)
    assert good["max_age_s"] == .4
    assert good["axes"]["vx"] == {"value": -.3, "unit": "m/s", "state": "valid",
                                  "limits": [-.25, .4], "over_limit": True}
    assert good["axes"]["vy"]["over_limit"] is False
    assert good["axes"]["wz"]["unit"] == "rad/s"
    assert good["axes"]["wz"]["over_limit"] is True
    unbounded = legacy.dispatch("loco_servo", {"action": "info"})["feedback"]
    assert all(ax["over_limit"] is None for ax in unbounded["axes"].values())
    stale = inspect(sample, age=.401)
    assert stale["state"] == "stale" and stale["available"] is False
    assert stale["axes"]["vx"]["over_limit"] is None
    cfg["plugins"]["loco_state"]["stale_timeout_s"] = "0.4"
    bundle = _preview_bundle(cfg, hub, backend)
    assert inspect(sample) == good
    assert inspect(sample, age=.401) == stale
    assert inspect({**sample, "error_code": 400})["state"] == "motion_error"
    # MotionStatus.velocity has a declared waist frame. The firmware's header
    # naming convention is unknown, even when its text happens to say "waist".
    for label in ("map", "waist", "base_link", "vendor/Frame_42"):
        result = inspect({**sample, "vendor_frame_id": label})
        assert result["state"] == "valid" and result["available"]
        assert result["frame"] == "waist"
        assert result["frame_source"] == "MotionStatus.velocity"
        assert result["vendor_frame_id"] == label
        assert result["vendor_frame_status"] == "unverified"
        assert result["axes"]["vx"]["value"] == -.3
        assert all(axis["over_limit"] is None for axis in result["axes"].values())
    assert good["vendor_frame_id"] is None
    assert good["vendor_frame_status"] == "unspecified"
    empty = inspect({**sample, "vendor_frame_id": ""})
    assert empty["vendor_frame_id"] == ""
    assert empty["vendor_frame_status"] == "unspecified"
    assert empty["axes"]["vx"]["over_limit"] is True
    stale_label = inspect({**sample, "vendor_frame_id": "map"}, age=.401)
    assert stale_label["state"] == "stale" and not stale_label["available"]
    assert stale_label["vendor_frame_status"] == "unverified"
    assert inspect({**sample, "received_ms": 100_001})["state"] == "invalid_timestamp"
    assert inspect({**sample, "vendor_stamp_ms": None})["state"] == "invalid_timestamp"
    assert inspect({**sample, "vendor_stamp_ms": 99_991})["state"] == "invalid_timestamp"
    assert inspect(sample, age=-.1)["state"] == "invalid_timestamp"
    assert inspect({**sample, "vendor_stamp_ms": 90_000})["state"] == "stale"
    for bad in (math.nan, math.inf, False, "0.2"):
        partial = inspect({**sample, "vy": bad})
        assert partial["available"] is False
        assert partial["axes"]["vy"]["state"] == "invalid"
        assert partial["axes"]["vy"]["value"] is None
        assert partial["axes"]["wz"]["over_limit"] is True
    missing = inspect({**sample, "vx": None})
    assert missing["axes"]["vx"]["state"] == "missing"
    assert missing["axes"]["vx"]["value"] is None

    # Invalid limits must not be interpreted as zero or silently enable a comparison.
    invalid = {"vx_m_s": [-.5, True], "vy_m_s": [.1, -.3], "wz_deg_s": [-1, 1]}
    cfg["plugins"]["loco_servo"]["waist_limits"] = invalid
    bundle = _preview_bundle(cfg, hub, backend)
    feedback = inspect(sample)
    assert set(feedback["invalid_limits"]) == {"unknown_axis", "vx_m_s", "vy_m_s"}
    assert feedback["unknown_axis_positions"] == [3]
    assert all(a["over_limit"] is None for a in feedback["axes"].values())

    cfg["plugins"]["loco_servo"]["waist_limits"] = {
        "private-key\nsecond-line": "private-value", **bounds, "vy": [], 1: [], "wz_deg_s": []}
    bundle = _preview_bundle(cfg, hub, backend)
    feedback = inspect(sample)
    assert feedback["invalid_limits"] == ["unknown_axis"]
    assert feedback["unknown_axis_positions"] == [1, 5, 6]
    payload = json.dumps(feedback)
    assert "private-" not in payload and "second-line" not in payload
    assert feedback["axes"] == good["axes"]
    for malformed in (None, [], "private-value"):
        cfg["plugins"]["loco_servo"]["waist_limits"] = malformed
        bundle = _preview_bundle(cfg, hub, backend)
        feedback = inspect(sample)
        assert feedback["invalid_limits"] == ["waist_limits"]
        assert all(a["over_limit"] is None for a in feedback["axes"].values())


def test_navi_preview_preserves_vendor_header_from_motion_callback(monkeypatch):
    from types import SimpleNamespace as Record

    hub = OmniTelemetryHub()
    bundle = _preview_bundle({"plugins": {"loco_servo": {"waist_limits": {"vx_m_s": [-.1, .1]}}}},
                             hub, FakeMotionBackend())
    monkeypatch.setattr(time, "time", lambda: 100.0)
    monkeypatch.setattr(time, "time_ns", lambda: 100_000_000_000)
    velocity = Record(linear=Record(x=.3, y=.1, z=0.), angular=Record(x=0., y=0., z=-.2))
    for label, expected in (("vendor/Body_01", "unverified"), ("", "unspecified")):
        header = Record(stamp=Record(sec=99, nanosec=980_000_000), frame_id=label)
        hub._on_motion_status(Record(header=header, velocity=velocity, walk_mode=WalkMode.WALK,
                                     is_console_control=True, is_swing_arm=False, error_code=0))
        data = bundle.dispatch("loco_servo", {"action": "info"})["feedback"]
        assert data["vendor_frame_id"] == label and data["vendor_frame_status"] == expected
        assert data["axes"]["vx"]["value"] == .3
        assert data["axes"]["vx"]["over_limit"] is (None if label else True)


def test_actuation_healthy_null_outside_fixed_pose_and_checked_in_fixed_pose():
    """actuation_healthy MUST be None (not checked) outside FIXEDPOSE, and True/False inside FIXEDPOSE."""
    hub = OmniTelemetryHub(ros2=None)
    backend = FakeMotionBackend()
    loco = LocoPlugin({}, "omni_test", hub, backend)

    # 1) PASSIVE -> not checked (None, never falsely True)
    _seed_hub(hub, walk_mode=WalkMode.STOP, is_console=False)
    assert loco.dispatch("get_motion_state", {})["actuation_healthy"] is None

    # 2) LOCOMODE without any /body/cmd_ctrl -> not checked (None, never falsely True)
    _seed_hub(hub, walk_mode=WalkMode.STAND, is_console=True)
    assert loco.dispatch("get_motion_state", {})["actuation_healthy"] is None

    # 3) FIXEDPOSE with healthy tracking -> True
    _seed_hub(hub, walk_mode=WalkMode.ZERO, is_console=False)
    assert loco.dispatch("get_motion_state", {})["actuation_healthy"] is True

    # 4) FIXEDPOSE with unactuated limp knee (0.60 rad err > 0.25 rad) -> False
    _seed_hub(hub, walk_mode=WalkMode.ZERO, is_console=False)
    body, _ = hub.get_body()
    body["motors_by_id"][54]["q"] = -0.04
    hub.ingest_body_dict(body)
    assert loco.dispatch("get_motion_state", {})["actuation_healthy"] is False


def test_loco_move_acp_callback_reports_vyaw_in_deg_s():
    """ACP completion payload MUST report vyaw in deg/s (matching the immediate move response)."""
    hub = OmniTelemetryHub(ros2=None)
    _seed_hub(hub, walk_mode=WalkMode.STAND, is_console=True)
    backend = FakeMotionBackend()
    notified = []
    loco = LocoPlugin(
        {"cmd_publish_hz": 50.0, "move_ramp_s": 0.0},
        "omni_test",
        hub,
        backend,
        acp_notify=lambda aid, st, res, tool="loco": notified.append((aid, st, res, tool)),
    )
    res = loco.dispatch("move", {"vx": 0.0, "vy": 0.0, "vyaw": 45.0, "duration": 0.06})
    assert res["vyaw"] == pytest.approx(45.0)
    assert res["vyaw_unit"] == "deg/s"
    assert _wait_for(lambda: len(notified) == 1, timeout=2.0)
    aid, status, detail, tool = notified[0]
    assert aid == res["action_id"]
    assert status == "completed"
    assert tool == "loco"
    assert detail["vyaw"] == pytest.approx(45.0)
    assert detail["vyaw_unit"] == "deg/s"
    assert detail["vyaw_rad_s"] == pytest.approx(math.radians(45.0), abs=1e-3)


def test_enter_fixed_pose_post_ramp_settle_confirms_slow_ramp():
    """Reproduces omni-87 (ramp ~2.3-2.5s): if FIXEDPOSE finishes slightly after fixed_pose_ramp_s, settle poll confirms."""
    hub = OmniTelemetryHub(ros2=None)
    op_pwd = "settle-pwd"
    _seed_hub(hub, walk_mode=WalkMode.STOP, is_console=False)
    # Seed passive mirrored cmd_ctrl matching actual limp joint angles (|cmd - q| == 0, |cmd - default| > 0.005)
    body, _ = hub.get_body()
    limp_pos = {mid: 0.0 for mid in FIXED_POSE_TARGET_BY_MOTOR_ID}
    for mid, val in limp_pos.items():
        if mid in body["motors_by_id"]:
            body["motors_by_id"][mid]["q"] = val
    hub.ingest_body_dict(body)
    hub.ingest_cmd_ctrl_dict(limp_pos, kp_by_id={mid: 200.0 for mid in FIXED_POSE_TARGET_BY_MOTOR_ID})

    def _on_sbus(cmd: dict):
        if cmd.get("key_event_new") == SbusKeyEvent.KEY_D_DOWN:
            # Immediately enter transitional mid-ramp pose (like omni-87 at t=0.1s..2.3s)
            mid_ramp = dict(FIXED_POSE_TARGET_BY_MOTOR_ID)
            mid_ramp[54] = FIXED_POSE_TARGET_BY_MOTOR_ID[54] - 0.15
            hub.ingest_cmd_ctrl_dict(mid_ramp, kp_by_id={mid: 200.0 for mid in FIXED_POSE_TARGET_BY_MOTOR_ID})
            # Converge to exact FixedPose AFTER fixed_pose_ramp_s=0.05s (at t=0.14s, within fixed_pose_settle_s=0.6s)
            def _finish_ramp():
                b_now, _ = hub.get_body()
                for mid, val in FIXED_POSE_TARGET_BY_MOTOR_ID.items():
                    if mid in b_now["motors_by_id"]:
                        b_now["motors_by_id"][mid]["q"] = val
                hub.ingest_body_dict(b_now)
                hub.ingest_cmd_ctrl_dict(
                    dict(FIXED_POSE_TARGET_BY_MOTOR_ID),
                    kp_by_id={mid: 200.0 for mid in FIXED_POSE_TARGET_BY_MOTOR_ID},
                )
                hub.ingest_cmd_ctrl_dict(
                    dict(FIXED_POSE_TARGET_BY_MOTOR_ID),
                    kp_by_id={mid: 200.0 for mid in FIXED_POSE_TARGET_BY_MOTOR_ID},
                )
            threading.Timer(0.14, _finish_ramp).start()
        return True

    backend = FakeMotionBackend(on_sbus=_on_sbus)
    notified = []
    loco = LocoPlugin(
        {
            "mode_switch_password": op_pwd,
            "fixed_pose_ramp_s": 0.05,
            "fixed_pose_settle_s": 0.6,
        },
        "omni_test",
        hub,
        backend,
        acp_notify=lambda aid, st, res, tool="loco": notified.append((aid, st, res, tool)),
    )
    r = loco.dispatch("enter_fixed_pose", {"password": op_pwd})
    assert r["status"] == "executing"
    assert _wait_for(lambda: len(notified) == 1, timeout=2.0)
    _, status, detail, _ = notified[0]
    assert status == "completed"
    assert detail["fsm_state"] == FSM_FIXED_POSE
    assert detail["confirmed_by_telemetry"] is True


def test_resolve_fsm_state_standing_and_moving_loco_mode_omni87_samples():
    """Verify resolve_fsm_state stays FSM_LOCO_MODE for both quiet-standing and moving LOCOMODE samples from omni-87."""
    hub = OmniTelemetryHub(ros2=None)
    # 1) Quiet standing LOCOMODE sample from omni-87 (20:14:47: key|cmd-def|=0.0283..0.038, key|cmd-q|=0.0203..0.052)
    quiet_q = dict(FIXED_POSE_TARGET_BY_MOTOR_ID)
    quiet_q.update({51: -0.2959, 54: 0.5951, 61: -0.2132, 64: 0.5719, 14: -0.6790, 24: -0.6733})
    quiet_cmd = dict(FIXED_POSE_TARGET_BY_MOTOR_ID)
    quiet_cmd.update({51: -0.2620, 54: 0.5302, 61: -0.2400, 64: 0.5302, 14: -0.6801, 24: -0.6897})
    _seed_hub(hub, walk_mode=WalkMode.STOP, is_console=True)
    body, _ = hub.get_body()
    for mid, val in quiet_q.items():
        if mid in body["motors_by_id"]:
            body["motors_by_id"][mid]["q"] = val
    hub.ingest_body_dict(body)
    hub.set_tracked_fsm_state(FSM_LOCO_MODE)
    hub.ingest_cmd_ctrl_dict(quiet_cmd, kp_by_id={mid: 200.0 for mid in FIXED_POSE_TARGET_BY_MOTOR_ID})
    fsm, src = hub.resolve_fsm_state()
    assert fsm == FSM_LOCO_MODE
    assert src == "tracked+cmd_ctrl"

    # 2) Moving / turning LOCOMODE sample from omni-87 (20:13:35: large dynamic cmd_ctrl swing)
    move_cmd = dict(FIXED_POSE_TARGET_BY_MOTOR_ID)
    move_cmd.update({51: -0.58, 54: 1.05, 61: -0.10, 64: 0.30, 14: -0.72, 24: -0.68})
    hub.ingest_cmd_ctrl_dict(move_cmd, kp_by_id={mid: 200.0 for mid in FIXED_POSE_TARGET_BY_MOTOR_ID})
    fsm2, src2 = hub.resolve_fsm_state()
    assert fsm2 == FSM_LOCO_MODE
    assert src2 == "tracked+cmd_ctrl"


def test_grant_fastdds_shm_group_skips_symlinks_and_non_root_owners(tmp_path, monkeypatch):
    """Security boundary: _grant_fastdds_shm_group MUST reject symlinks (O_NOFOLLOW) and skip non-root files."""
    import host_services as hs
    import stat as _stat
    import types

    real_target = tmp_path / "victim_outside_glob"
    real_target.write_bytes(b"keep")
    symlink_path = tmp_path / "fastrtps_symlink"
    symlink_path.symlink_to(real_target)

    non_root_file = tmp_path / "fastrtps_nonroot"
    non_root_file.write_bytes(b"user-owned")

    root_file = tmp_path / "fastrtps_root_owned"
    root_file.write_bytes(b"root-owned")

    # Track which paths' fds received fchown/fchmod; simulate root_file having uid=0, non_root_file uid=1000
    fd_to_path: dict[int, str] = {}
    orig_open = hs.os.open
    def _tracking_open(path, flags):
        fd = orig_open(path, flags)
        fd_to_path[fd] = str(path)
        return fd

    orig_fstat = hs.os.fstat
    def _fake_fstat(fd):
        st = orig_fstat(fd)
        p = fd_to_path.get(fd, "")
        if p == str(root_file):
            return types.SimpleNamespace(st_mode=st.st_mode, st_uid=0, st_gid=0)
        return types.SimpleNamespace(st_mode=st.st_mode, st_uid=1000, st_gid=1000)

    touched_chown: list[tuple[str, int, int]] = []
    touched_chmod: list[tuple[str, int]] = []
    monkeypatch.setattr(hs.os, "open", _tracking_open)
    monkeypatch.setattr(hs.os, "fstat", _fake_fstat)
    monkeypatch.setattr(hs.os, "fchown", lambda fd, uid, gid: touched_chown.append((fd_to_path[fd], uid, gid)))
    monkeypatch.setattr(hs.os, "fchmod", lambda fd, mode: touched_chmod.append((fd_to_path[fd], mode)))

    # Opt-in guard: omitted / zero / invalid target_gid MUST skip SHM chmod completely (no implicit gid=1000 fallback)
    assert hs._grant_fastdds_shm_group(shm_dir=str(tmp_path), target_gid=None) == 0
    assert hs._grant_fastdds_shm_group(shm_dir=str(tmp_path), target_gid=0) == 0
    assert touched_chown == [] and touched_chmod == []

    adjusted = hs._grant_fastdds_shm_group(shm_dir=str(tmp_path), target_gid=1000)
    assert adjusted == 1
    assert touched_chown == [(str(root_file), -1, 1000)]
    assert touched_chmod == [(str(root_file), 0o660)]
    # Symlink target must never have been opened/modified
    assert all(str(real_target) not in item[0] and str(symlink_path) not in item[0] for item in touched_chown)
    assert all(str(non_root_file) not in item[0] for item in touched_chown)
    assert _stat.S_ISLNK(hs.os.lstat(symlink_path).st_mode)


def test_lidar_pointcloud_validates_fields_endianness_and_custom_offsets():
    """_pack_pointcloud_xyz & LidarPlugin._on_cloud must verify is_bigendian and PointField layout."""
    import struct
    import types
    from omni_state import LidarPlugin, _pack_pointcloud_xyz

    def _pf(name: str, offset: int, datatype: int = 7, count: int = 1):
        return types.SimpleNamespace(name=name, offset=offset, datatype=datatype, count=count)

    # 1) Custom little-endian float32 offsets (x@4, y@8, z@12 in a 20-byte point_step)
    custom_fields = [_pf("tag", 0, datatype=2), _pf("x", 4), _pf("y", 8), _pf("z", 12)]
    raw_custom = (
        b"\x01\x02\x03\x04" + struct.pack("<fff", 1.5, -2.5, 3.25) + b"\x00\x00\x00\x00"
        + b"\x05\x06\x07\x08" + struct.pack("<fff", 0.0, 0.0, 0.0) + b"\x00\x00\x00\x00"
    )
    step, count, payload = _pack_pointcloud_xyz(20, 2, raw_custom, fields=custom_fields, is_bigendian=False)
    assert step == 12 and count == 1 and len(payload) == 12
    assert struct.unpack("<fff", payload) == pytest.approx((1.5, -2.5, 3.25), abs=1e-6)

    # 2) Big-endian PointCloud2 MUST be rejected cleanly
    assert _pack_pointcloud_xyz(20, 2, raw_custom, fields=custom_fields, is_bigendian=True) == (12, 0, b"")

    # 3) Missing z field, wrong datatype (FLOAT64=8), or out-of-bounds offset MUST be rejected
    assert _pack_pointcloud_xyz(20, 2, raw_custom, fields=[_pf("x", 4), _pf("y", 8)]) == (12, 0, b"")
    bad_dtype = [_pf("x", 4, datatype=8), _pf("y", 8), _pf("z", 12)]
    assert _pack_pointcloud_xyz(20, 2, raw_custom, fields=bad_dtype) == (12, 0, b"")
    oob_fields = [_pf("x", 4), _pf("y", 8), _pf("z", 18)]
    assert _pack_pointcloud_xyz(20, 2, raw_custom, fields=oob_fields) == (12, 0, b"")

    # 4) LidarPlugin._on_cloud drops bad layout without enqueuing and accepts valid custom layout
    lidar = LidarPlugin({"hz": 10.0}, "omni_test", ros2=None)
    bad_msg = types.SimpleNamespace(
        point_step=20, width=2, height=1, data=raw_custom, fields=custom_fields, is_bigendian=True
    )
    lidar._on_cloud(bad_msg, "/lidar_points")
    assert lidar._pending_item is None
    assert lidar._drop_count == 1

    good_msg = types.SimpleNamespace(
        point_step=20, width=2, height=1, data=raw_custom, fields=custom_fields, is_bigendian=False
    )
    lidar._last_pub_mono = 0.0
    lidar._on_cloud(good_msg, "/lidar_points")
    assert lidar._pending_item is not None


def test_lidar_orientation_normalization_subsampling_and_latest_only_latch():
    """LidarPlugin must align Omni Mid-360s upright/level for pointcloud.js, uniformly cap points,
    tolerate 10 Hz jitter (~90 ms), and overwrite unread frames in its single-slot latch."""
    import struct
    import types
    import numpy as np
    from omni_state import (
        LidarPlugin,
        _OMNI_LIDAR_TO_BASE_R,
        _OMNI_LIDAR_TO_RENDERER_WIRE_T,
        _pack_pointcloud_xyz,
    )

    R = np.asarray(_OMNI_LIDAR_TO_BASE_R, dtype=np.float64)
    T = np.asarray(_OMNI_LIDAR_TO_RENDERER_WIRE_T, dtype=np.float64)
    # Both extrinsic and combined wire transform must be proper right-handed rotations (det=+1)
    assert np.allclose(R.T @ R, np.eye(3), atol=1e-5)
    assert math.isclose(float(np.linalg.det(R)), 1.0, abs_tol=1e-5)
    assert np.allclose(T.T @ T, np.eye(3), atol=1e-5)
    assert math.isclose(float(np.linalg.det(T)), 1.0, abs_tol=1e-5)

    # Convert canonical base_link points (+X front, +Y left, +Z up) into livox_frame (p_livox = R^T @ p_base),
    # pack with _OMNI_LIDAR_TO_RENDERER_WIRE_T, then apply pointcloud.js default axis map:
    # Three.js (X_right=+wy, Y_up=-wz, Z_back=-wx).
    base_pts = [
        (2.0, 0.0, 0.0),    # front  -> Three.js (0, 0, -2)
        (0.0, 1.5, 0.0),    # left   -> Three.js (-1.5, 0, 0)
        (0.0, 0.0, 1.8),    # up     -> Three.js (0, +1.8, 0)
        (2.0, 0.0, -1.2),   # floor  -> Three.js (0, -1.2, -2)
    ]
    expected_three = [
        (0.0, 0.0, -2.0),
        (-1.5, 0.0, 0.0),
        (0.0, 1.8, 0.0),
        (0.0, -1.2, -2.0),
    ]
    raw_livox = b"".join(
        struct.pack("<fff", *(R.T @ np.array(p))) + b"\x00" * 14 for p in base_pts
    )
    step, count, payload = _pack_pointcloud_xyz(
        26, len(base_pts), raw_livox, max_points=3000, transform_T=_OMNI_LIDAR_TO_RENDERER_WIRE_T
    )
    assert step == 12 and count == 4 and len(payload) == 48
    wire_pts = np.frombuffer(payload, dtype="<f4").reshape(4, 3)
    for (wx, wy, wz), exp in zip(wire_pts, expected_three):
        three_xyz = (float(wy), float(-wz), float(-wx))
        assert three_xyz == pytest.approx(exp, abs=1e-3)

    # Uniform subsampling caps output at max_points while spanning the full scan [first .. last]
    raw_500 = b"".join(struct.pack("<fff", float(i + 1), 0.5, -0.5) for i in range(500))
    step_s, count_s, payload_s = _pack_pointcloud_xyz(12, 500, raw_500, max_points=100, transform_T=None)
    assert step_s == 12 and count_s == 100 and len(payload_s) == 1200
    sub_pts = np.frombuffer(payload_s, dtype="<f4").reshape(100, 3)
    assert float(sub_pts[0, 0]) == pytest.approx(1.0)
    assert float(sub_pts[-1, 0]) == pytest.approx(500.0)

    # Single-slot latest-only latch & jitter-tolerant 10 Hz cadence (90 ms accepted, 20 ms throttled)
    lidar = LidarPlugin({"hz": 10.0, "max_points": 3000, "normalize_orientation": True}, "omni_test", ros2=None)
    info = lidar.dispatch("info", {})
    assert info["hz"] == 10.0 and info["max_points"] == 3000 and info["normalize_orientation"] is True

    m1 = types.SimpleNamespace(point_step=12, width=1, height=1, data=struct.pack("<fff", 1.0, 0.0, 0.0))
    m2 = types.SimpleNamespace(point_step=12, width=1, height=1, data=struct.pack("<fff", 2.0, 0.0, 0.0))
    m3 = types.SimpleNamespace(point_step=12, width=1, height=1, data=struct.pack("<fff", 3.0, 0.0, 0.0))

    lidar._last_pub_mono = 0.0
    lidar._on_cloud(m1, "/livox/lidar")
    assert lidar._pending_item is not None and lidar._pending_item[2] == m1.data
    assert lidar._drop_count == 0

    # Immediate duplicate within 20 ms is rate-throttled without touching pending slot
    lidar._on_cloud(m2, "/livox/lidar")
    assert lidar._pending_item[2] == m1.data
    assert lidar._drop_count == 0

    # Frame arriving 90 ms later (within 10 Hz hardware jitter) overwrites unread slot -> 0-1 frame max lag
    lidar._last_pub_mono = time.monotonic() - 0.090
    lidar._on_cloud(m3, "/livox/lidar")
    assert lidar._pending_item[2] == m3.data
    assert lidar._drop_count == 1


def test_mcp_binds_loopback_and_driver_id_matches_manifest():
    """The MCP endpoint drives the robot unauthenticated: it must bind loopback only."""
    assert omni_main.LISTEN_HOST == "127.0.0.1"
    driver_meta = yaml.safe_load((OMNI_DIR / "driver.yaml").read_text(encoding="utf-8"))
    assert omni_main.DRIVER_ID == driver_meta["id"]


def test_enter_loco_fails_closed_when_imu_posture_missing():
    """enter_loco upright gate & recommendation MUST fail closed when tilt_deg is None."""
    hub = OmniTelemetryHub(ros2=None)
    _seed_hub(hub, walk_mode=WalkMode.ZERO, is_console=True)
    body, _ = hub.get_body()
    # Keep fresh /body/status motors intact, but drop IMU quaternion so posture/tilt_deg is unknown
    body["imu"]["quaternion"] = None
    hub.ingest_body_dict(body)

    backend = FakeMotionBackend()
    loco = LocoPlugin({}, "omni_test", hub, backend)

    snap = loco.dispatch("get_current_mode", {})
    assert snap["tilt_deg"] is None
    assert "可直接调用" not in snap["recommended_next_action"]
    assert "IMU" in snap["recommended_next_action"]

    res = loco.dispatch("enter_loco", {})
    assert "error" in res and "Fail-Closed" in res["error"]
    assert backend.mode_calls == []


def test_fixed_pose_and_actuation_reject_zero_stiffness_and_zero_holding_effort_at_target_angles():
    """Zero-kp, zero-holding-effort, faulted, or under-voltage legs MUST be rejected even at err==0."""
    hub = OmniTelemetryHub(ros2=None)
    _seed_hub(hub, walk_mode=WalkMode.STOP, is_console=True, seed_cmd_ctrl=False)
    body, _ = hub.get_body()
    for mid, val in FIXED_POSE_TARGET_BY_MOTOR_ID.items():
        if mid in body["motors_by_id"]:
            body["motors_by_id"][mid]["q"] = val
            body["motors_by_id"][mid]["current"] = 7.5
            body["motors_by_id"][mid]["tau"] = 10.7
    hub.ingest_body_dict(body)

    # A) walk_mode=0, exact FixedPose angles, arms kp>0 but leg motor 54 kp=0 -> MUST classify PASSIVE, not FIXEDPOSE
    kp_leg_zero = {mid: 200.0 for mid in FIXED_POSE_TARGET_BY_MOTOR_ID}
    kp_leg_zero[54] = 0.0
    hub.ingest_cmd_ctrl_dict(dict(FIXED_POSE_TARGET_BY_MOTOR_ID), kp_by_id=kp_leg_zero)
    hub.ingest_cmd_ctrl_dict(dict(FIXED_POSE_TARGET_BY_MOTOR_ID), kp_by_id=kp_leg_zero)
    fsm, src = hub.resolve_fsm_state()
    assert fsm == FSM_PASSIVE and src == "cmd_ctrl_kp_zero"

    # B) WalkMode.ZERO with err==0 but leg kp=0 -> actuation_healthy=False (zero_stiffness_passive)
    _seed_hub(hub, walk_mode=WalkMode.ZERO, is_console=True, seed_cmd_ctrl=False)
    hub.ingest_body_dict(body)
    hub.ingest_cmd_ctrl_dict(dict(FIXED_POSE_TARGET_BY_MOTOR_ID), kp_by_id=kp_leg_zero)
    backend = FakeMotionBackend()
    loco = LocoPlugin({}, "omni_test", hub, backend)
    snap_kp0 = loco.dispatch("get_current_mode", {})
    assert snap_kp0["actuation_healthy"] is False
    assert snap_kp0["actuation_cause"] == "zero_stiffness_passive"
    r_kp0 = loco.dispatch("enter_loco", {})
    assert r_kp0["cause"] == "zero_stiffness_passive" and backend.mode_calls == []

    # C) WalkMode.ZERO with err==0 and kp=200, but zero holding current/torque (<= 0.04 A / <= 0.10 Nm) -> no_holding_effort
    kp_active = {mid: 200.0 for mid in FIXED_POSE_TARGET_BY_MOTOR_ID}
    hub.ingest_cmd_ctrl_dict(dict(FIXED_POSE_TARGET_BY_MOTOR_ID), kp_by_id=kp_active)
    for mid in (51, 54, 61, 64):
        body["motors_by_id"][mid]["current"] = 0.02
        body["motors_by_id"][mid]["tau"] = 0.04
    hub.ingest_body_dict(body)
    r_no_hold = loco.dispatch("enter_loco", {})
    assert r_no_hold["cause"] == "no_holding_effort" and backend.mode_calls == []

    # D) WalkMode.ZERO with err==0, kp=200, healthy holding effort, but motor 54 error!=0 -> motor_fault
    for mid in (51, 54, 61, 64):
        body["motors_by_id"][mid]["current"] = 7.5
        body["motors_by_id"][mid]["tau"] = 10.7
    body["motors_by_id"][54]["error"] = 3
    hub.ingest_body_dict(body)
    r_fault = loco.dispatch("enter_loco", {})
    assert r_fault["cause"] == "motor_fault" and backend.mode_calls == []

    # E) Clear fault, drop voltage < 35V even at err==0 -> low_motor_voltage
    body["motors_by_id"][54]["error"] = 0
    body["motors_by_id"][54]["voltage"] = 24.0
    hub.ingest_body_dict(body)
    r_volt = loco.dispatch("enter_loco", {})
    assert r_volt["cause"] == "low_motor_voltage" and backend.mode_calls == []

    # F) Restore nominal voltage + actuated holding effort + kp=200 -> actuation_healthy=True
    body["motors_by_id"][54]["voltage"] = 49.3
    hub.ingest_body_dict(body)
    assert loco.dispatch("get_current_mode", {})["actuation_healthy"] is True


def test_mcp_http_server_blocks_cross_origin_and_omits_wildcard_cors(monkeypatch):
    """MCP loopback server must never emit Access-Control-Allow-Origin: * and must reject browser Origin headers."""
    import http.client
    cfg = yaml.safe_load((OMNI_DIR / "config.yaml").read_text(encoding="utf-8"))
    hub = OmniTelemetryHub(ros2=None)
    _seed_hub(hub)
    bundle = vendor_runtime.DriverBundle(omni_main.build_plugins(cfg, "omni_test", None, hub=hub, motion_backend=FakeMotionBackend()))

    server = ThreadingHTTPServer(("127.0.0.1", 0), vendor_runtime.make_handler(lambda: bundle, omni_main.SERVER_NAME, omni_main.DRIVER_ID, block_browser=True))
    port = server.server_address[1]
    t = threading.Thread(target=server.serve_forever, daemon=True)
    t.start()
    try:
        # 1) Normal server-to-server POST /mcp succeeds without any CORS header
        body = json.dumps({"jsonrpc": "2.0", "id": 1, "method": "initialize", "params": {}}).encode()
        conn = http.client.HTTPConnection("127.0.0.1", port, timeout=5)
        conn.request("POST", "/mcp", body=body, headers={"Content-Type": "application/json"})
        r_ok = conn.getresponse()
        assert r_ok.status == 200
        assert r_ok.getheader("Access-Control-Allow-Origin") is None
        r_ok.read()
        conn.close()

        # 2) Browser cross-origin POST /mcp (including simple text/plain CSRF) -> 403, no CORS header
        conn2 = http.client.HTTPConnection("127.0.0.1", port, timeout=5)
        conn2.request(
            "POST", "/mcp", body=body,
            headers={"Content-Type": "text/plain", "Origin": "https://evil.example"},
        )
        r_csrf = conn2.getresponse()
        assert r_csrf.status == 403
        assert r_csrf.getheader("Access-Control-Allow-Origin") is None
        r_csrf.read()
        conn2.close()

        # 3) OPTIONS preflight -> 405, no CORS header
        conn3 = http.client.HTTPConnection("127.0.0.1", port, timeout=5)
        conn3.request("OPTIONS", "/mcp", headers={"Origin": "https://evil.example"})
        r_opt = conn3.getresponse()
        assert r_opt.status == 405
        assert r_opt.getheader("Access-Control-Allow-Origin") is None
        r_opt.read()
        conn3.close()

        # 4) GET with Origin -> 403, no CORS header
        conn4 = http.client.HTTPConnection("127.0.0.1", port, timeout=5)
        conn4.request("GET", "/", headers={"Origin": "https://evil.example"})
        r_get = conn4.getresponse()
        assert r_get.status == 403
        assert r_get.getheader("Access-Control-Allow-Origin") is None
        r_get.read()
        conn4.close()

        # 5) Browser cross-origin POST /file/upload -> 403 (Origin guard runs before serve_upload!)
        conn5 = http.client.HTTPConnection("127.0.0.1", port, timeout=5)
        conn5.request(
            "POST", "/file/upload", body=b"not-a-real-upload",
            headers={"Content-Type": "multipart/form-data; boundary=x", "Origin": "https://evil.example"},
        )
        r_up = conn5.getresponse()
        assert r_up.status == 403
        assert r_up.getheader("Access-Control-Allow-Origin") is None
        r_up.read()
        conn5.close()
    finally:
        server.shutdown()
        server.server_close()


def test_resolve_fsm_state_fails_closed_when_cmd_ctrl_missing_or_stale_in_tracked_loco_mode():
    """Tracked LOCOMODE MUST NOT stay balanced=True once /body/cmd_ctrl goes missing or stale."""
    now_ms = 1_750_000_000_000
    hub = OmniTelemetryHub(ros2=None)
    kp_active = {mid: 200.0 for mid in FIXED_POSE_TARGET_BY_MOTOR_ID}
    loco_cmd = {mid: val + 0.12 for mid, val in FIXED_POSE_TARGET_BY_MOTOR_ID.items()}

    # 1) Fresh /body/cmd_ctrl + tracked LOCOMODE (walk_mode==0) -> balanced=True
    _seed_hub(hub, walk_mode=WalkMode.STOP, is_console=True, seed_cmd_ctrl=False)
    hub.set_tracked_fsm_state(FSM_LOCO_MODE)
    hub.ingest_cmd_ctrl_dict(loco_cmd, kp_by_id=kp_active)
    assert hub.resolve_fsm_state(max_age_s=1.5) == (FSM_LOCO_MODE, "tracked+cmd_ctrl")

    backend = FakeMotionBackend()
    notified = []
    loco = LocoPlugin(
        {"status_stale_s": 1.5, "cmd_publish_hz": 50.0, "move_ramp_s": 0.0},
        "omni_test", hub, backend,
        acp_notify=lambda aid, st, res, tool="loco": notified.append((aid, st, res, tool)),
    )
    assert loco.dispatch("get_current_mode", {})["balanced"] is True

    # 2) Expire /body/cmd_ctrl while /hric/motion/status remains fresh + AUTO -> MUST fail closed!
    hub._cmd_ctrl_mono = time.monotonic() - 3.0
    fsm_stale, src_stale = hub.resolve_fsm_state(max_age_s=1.5)
    assert fsm_stale == FSM_UNKNOWN and src_stale == "cmd_ctrl_stale"
    snap_stale = loco.dispatch("get_current_mode", {})
    assert snap_stale["balanced"] is False and snap_stale["fsm_state"] == FSM_UNKNOWN
    assert "error" in loco.dispatch("move", {"vx": 0.2, "duration": 1.0})

    # 3) Missing /body/cmd_ctrl completely with tracked LOCOMODE -> MUST also fail closed!
    hub._cmd_ctrl = None
    assert hub.resolve_fsm_state(max_age_s=1.5) == (FSM_UNKNOWN, "cmd_ctrl_missing")

    # 3b) Fresh untracked hub (tracked is None) with walk_mode==0 and missing/stale /body/cmd_ctrl
    #     MUST ALSO fail closed to FSM_UNKNOWN (never fail open to PASSIVE and allow D pulse at a standing robot!)
    fresh_hub = OmniTelemetryHub(ros2=None)
    _seed_hub(fresh_hub, walk_mode=WalkMode.STOP, is_console=False, seed_cmd_ctrl=False)
    assert fresh_hub.resolve_fsm_state(max_age_s=1.5) == (FSM_UNKNOWN, "cmd_ctrl_missing")
    fresh_backend = FakeMotionBackend()
    fresh_loco = LocoPlugin({"mode_switch_password": "op-secret"}, "omni_test", fresh_hub, fresh_backend)
    r_d_blocked = fresh_loco.dispatch("enter_fixed_pose", {"password": "op-secret"})
    assert "error" in r_d_blocked and fresh_backend.sbus_cmds == []
    assert "cmd_ctrl" in fresh_loco.dispatch("get_current_mode", {})["recommended_next_action"]
    # Emergency stop still works even when cmd_ctrl is missing
    assert fresh_loco.dispatch("emergency_stop", {})["success"] is True

    # 4) In-flight timed loco.move MUST abort cleanly if /body/cmd_ctrl expires mid-walk!
    hub.ingest_cmd_ctrl_dict(loco_cmd, kp_by_id=kp_active)
    mv = loco.dispatch("move", {"vx": 0.2, "duration": 2.0})
    assert mv["state"] == "moving"
    assert _wait_for(lambda: any(v[0] > 0.1 for v in backend.velocities), timeout=1.0)
    hub._cmd_ctrl_mono = time.monotonic() - 3.0
    assert _wait_for(lambda: len(notified) == 1, timeout=1.5)
    assert notified[0][1] == "error"
    assert backend.velocities[-1] == (0.0, 0.0, 0.0)


def test_cancelled_timed_move_emits_single_acp_notification():
    """Cancelling an active timed move (via new move, stop_move, stop(), or emergency_stop)
    MUST emit exactly ONE ACP completion callback for the cancelled action_id, never duplicates."""
    hub = OmniTelemetryHub(ros2=None)
    _seed_hub(hub, walk_mode=WalkMode.STAND, is_console=True)
    backend = FakeMotionBackend()
    notified: list[tuple[str, str, dict, str]] = []
    loco = LocoPlugin(
        {"cmd_publish_hz": 50.0, "move_ramp_s": 0.0},
        "omni_test", hub, backend,
        acp_notify=lambda aid, st, res, tool="loco": notified.append((aid, st, res, tool)),
    )

    # 1) Re-issuing loco.move preempts the first timed move -> exactly ONE cancelled callback for aid1
    r1 = loco.dispatch("move", {"vx": 0.2, "duration": 2.0})
    aid1 = r1["action_id"]
    assert _wait_for(lambda: len(backend.velocities) >= 1, timeout=1.0)
    r2 = loco.dispatch("move", {"vx": 0.1, "duration": 0.08})
    aid2 = r2["action_id"]
    assert _wait_for(lambda: any(a == aid2 for a, *_ in notified), timeout=2.0)
    aid1_events = [e for e in notified if e[0] == aid1]
    aid2_events = [e for e in notified if e[0] == aid2]
    assert len(aid1_events) == 1 and aid1_events[0][1] == "cancelled"
    assert len(aid2_events) == 1 and aid2_events[0][1] == "completed"

    # 2) stop_move cancels an active timed move -> exactly ONE cancelled callback
    notified.clear()
    r3 = loco.dispatch("move", {"vx": 0.2, "duration": 2.0})
    aid3 = r3["action_id"]
    assert _wait_for(lambda: loco.dispatch("info", {})["moving"] is True, timeout=1.0)
    loco.dispatch("stop_move", {})
    assert len(notified) == 1 and notified[0][0] == aid3 and notified[0][1] == "cancelled"

    # 3) emergency_stop cancels an active timed move -> issues SetMotionMode(STOP) BEFORE
    #    post-stop zero burst / worker join, and emits exactly ONE cancelled callback
    notified.clear()
    events_order: list[str] = []
    orig_send_zero = loco._send_zero_burst
    def _track_zero(*a, **kw):
        events_order.append("zero_burst")
        return orig_send_zero(*a, **kw)
    loco._send_zero_burst = _track_zero  # type: ignore[method-assign]
    backend.on_set_mode = lambda m, _s: (events_order.append(f"set_mode_{m}"), {"success": True, "error_code": 0})[1]
    r4 = loco.dispatch("move", {"vx": 0.2, "duration": 2.0})
    aid4 = r4["action_id"]
    assert _wait_for(lambda: loco.dispatch("info", {})["moving"] is True, timeout=1.0)
    loco.dispatch("emergency_stop", {})
    assert len(notified) == 1 and notified[0][0] == aid4 and notified[0][1] == "cancelled"
    assert events_order and events_order[0] == f"set_mode_{SetModeRequest.STOP}"


def test_untracked_restart_passive_margin_start_mode_and_posture_staleness():
    """Verify: (1) untracked restart near LOCOMODE err_actual=0.019 rad stays FSM_TRANSITIONAL
    (never PASSIVE), (2) WalkMode.START is FSM_TRANSITIONAL, (3) enter_loco uses status_stale_s (0.5 s)
    for posture staleness rather than a 2 s default."""
    hub = OmniTelemetryHub(ros2=None)
    kp_active = {mid: 200.0 for mid in FIXED_POSE_TARGET_BY_MOTOR_ID}

    # 1) Restart (tracked is None) with walk_mode=0 and err_actual=0.019 rad (right below LOCOMODE min 0.0203)
    #    MUST classify FSM_TRANSITIONAL and block enter_fixed_pose!
    _seed_hub(hub, walk_mode=WalkMode.STOP, is_console=False, seed_cmd_ctrl=False)
    body, _ = hub.get_body()
    assert body is not None
    cmd_near_loco = {mid: val + 0.05 for mid, val in FIXED_POSE_TARGET_BY_MOTOR_ID.items()}
    for mid, cval in cmd_near_loco.items():
        body["motors_by_id"][mid]["q"] = cval - 0.019
    hub.ingest_cmd_ctrl_dict(cmd_near_loco, kp_by_id=kp_active)
    fsm, src = hub.resolve_fsm_state(max_age_s=0.5)
    assert fsm == FSM_TRANSITIONAL and src == "cmd_ctrl_active_unknown"
    backend = FakeMotionBackend()
    loco = LocoPlugin({"mode_switch_password": "pwd", "status_stale_s": 0.5}, "omni_test", hub, backend)
    assert "error" in loco.dispatch("enter_fixed_pose", {"password": "pwd"})
    assert backend.sbus_cmds == []

    # 2) WalkMode.START (6, initializing) maps to FSM_TRANSITIONAL, refusing enter_fixed_pose
    _seed_hub(hub, walk_mode=WalkMode.START, is_console=False)
    assert hub.resolve_fsm_state(max_age_s=0.5)[0] == FSM_TRANSITIONAL
    assert "error" in loco.dispatch("enter_fixed_pose", {"password": "pwd"})

    # 3) enter_loco rejects 0.8 s stale posture (status_stale_s=0.5, NOT 2.0 s)
    hub2 = OmniTelemetryHub(ros2=None)
    _seed_hub(hub2, walk_mode=WalkMode.ZERO, is_console=True)
    # Age /body/status to 0.8 s while keeping /hric/motion/status and /power/status fresh
    hub2._body_mono = time.monotonic() - 0.8
    loco2 = LocoPlugin({"status_stale_s": 0.5, "leg_telemetry_stale_s": 1.5}, "omni_test", hub2, FakeMotionBackend())
    snap2 = loco2.dispatch("get_current_mode", {})
    assert snap2["tilt_deg"] is None and snap2["posture"] == "unknown"
    r_stale_imu = loco2.dispatch("enter_loco", {})
    assert "error" in r_stale_imu and "Fail-Closed" in r_stale_imu["error"]


# ── Host service watch: failed units are started again, nothing else is touched ──

class _FakeSystemd:
    """dbus-send runner that keeps a mutable ActiveState per unit and logs every verb."""

    def __init__(self, states: dict[str, str]):
        self.states = dict(states)
        self.verbs: list[tuple[str, str]] = []

    def __call__(self, cmd: list[str], _timeout: float):
        joined = " ".join(cmd)
        if "LoadUnit" in joined:
            unit = cmd[-1].replace("string:", "")
            return 0, f"/org/freedesktop/systemd1/unit/{unit}", ""
        if "ActiveState" in joined:
            unit = next(u for u in self.states if f"/unit/{u}" in joined)
            return 0, f'   variant       string "{self.states[unit]}"\n', ""
        for verb in ("ResetFailedUnit", "StartUnit", "StopUnit", "RestartUnit"):
            if f".{verb}" in joined:
                unit = cmd[-2 if verb == "StartUnit" else -1].replace("string:", "")
                self.verbs.append((verb, unit))
                if verb == "StartUnit":
                    self.states[unit] = "active"
                return 0, "", ""
        return 1, "", "unexpected"


def _supervisor(states, hub, clock):
    cfg = yaml.safe_load((OMNI_DIR / "config.yaml").read_text(encoding="utf-8"))["host_services"]
    cfg = {**cfg, "shm_group_gid": None}
    fake = _FakeSystemd(states)
    sup = host_services.HostServiceSupervisor(
        cfg, hub, runner=fake,
        which=lambda name: "/usr/bin/dbus-send" if name == "dbus-send" else None,
        clock=lambda: clock[0],
    )
    return sup, fake


def test_supervisor_starts_failed_unit_with_backoff_and_never_stops_anything():
    hub = OmniTelemetryHub(ros2=None)
    clock = [100.0]
    sup, fake = _supervisor(
        {"body_control.service": "failed", "livox_mid360s.service": "active", "rl_control.service": "active"},
        hub, clock,
    )
    res = sup.check_once()
    assert ("ResetFailedUnit", "body_control.service") in fake.verbs
    assert ("StartUnit", "body_control.service") in fake.verbs
    assert res["units"]["body_control.service"]["health"] == "restarting"
    assert res["healthy"] is False

    # Crashes again straight away: the next attempt waits for the backoff
    fake.states["body_control.service"] = "failed"
    fake.verbs.clear()
    clock[0] += 1.0
    assert sup.check_once()["units"]["body_control.service"]["health"] == "failed"
    assert not any(v == "StartUnit" for v, _ in fake.verbs)
    clock[0] += 10.0
    sup.check_once()
    assert ("StartUnit", "body_control.service") in fake.verbs

    # Telemetry back: healthy, and the result reaches loco's status snapshot via the hub
    _seed_hub(hub, walk_mode=WalkMode.STOP, is_console=False)
    res = sup.check_once()
    assert res["units"]["body_control.service"]["health"] == "ok"
    assert all(v not in ("StopUnit", "RestartUnit") for v, _ in fake.verbs)


def test_supervisor_leaves_stopped_and_quiet_units_alone_and_orders_rl_control():
    hub = OmniTelemetryHub(ros2=None)
    clock = [0.0]
    sup, fake = _supervisor(
        {"body_control.service": "failed", "livox_mid360s.service": "inactive", "rl_control.service": "failed"},
        hub, clock,
    )
    res = sup.check_once()
    # livox was stopped cleanly (on purpose): reported, not started
    assert res["units"]["livox_mid360s.service"]["health"] == "stopped"
    assert ("StartUnit", "livox_mid360s.service") not in fake.verbs
    # rl_control waits until body_control is healthy, not merely started
    assert res["units"]["rl_control.service"].get("waiting_for") == "body_control.service"
    assert ("StartUnit", "rl_control.service") not in fake.verbs

    # body_control active but silent: reported, never restarted (the robot may be standing)
    fake.verbs.clear()
    clock[0] += 300.0
    res = sup.check_once()
    assert res["units"]["body_control.service"]["health"] == "no_telemetry"
    assert fake.verbs == []

    # body telemetry arrives: now rl_control is started
    _seed_hub(hub, walk_mode=WalkMode.STOP, is_console=False)
    hub._motion_mono = time.monotonic() - 60.0  # motion stream still dead
    res = sup.check_once()
    assert ("StartUnit", "rl_control.service") in fake.verbs

    loco = LocoPlugin({}, "omni_test", hub, FakeMotionBackend())
    snap = loco.dispatch("get_motion_state", {})
    assert "livox_mid360s.service" in snap["host_services_unhealthy"]


def test_supervisor_disabled_by_env(monkeypatch):
    monkeypatch.setenv("OMNI_AUTO_START_HOST_SERVICES", "0")
    hub = OmniTelemetryHub(ros2=None)
    sup = host_services.HostServiceSupervisor({"units": ["body_control.service"]}, hub)
    sup.start()
    assert hub.get_host_services_result() == {"enabled": False}
    assert sup._thread is None


def test_shm_group_gid_resolution_by_int_and_group_name(monkeypatch):
    """_resolve_shm_group_gid accepts positive int GIDs and group names (fail-closed if missing)."""
    assert host_services._resolve_shm_group_gid(1000) == 1000
    assert host_services._resolve_shm_group_gid("1000") == 1000
    assert host_services._resolve_shm_group_gid(None) is None
    assert host_services._resolve_shm_group_gid(0) is None
    assert host_services._resolve_shm_group_gid(-1) is None
    assert host_services._resolve_shm_group_gid(True) is None

    import types
    fake_gr = types.SimpleNamespace(gr_gid=1000)
    monkeypatch.setattr(host_services.grp, "getgrnam", lambda name: fake_gr if name == "nvidia" else (_ for _ in ()).throw(KeyError(name)))
    assert host_services._resolve_shm_group_gid("nvidia") == 1000
    assert host_services._resolve_shm_group_gid("no_such_group") is None


def test_move_refuses_overlap_if_previous_velocity_worker_stuck():
    """Back-to-back move must refuse to spawn a second velocity writer if the prior loop did not exit."""
    hub = OmniTelemetryHub(ros2=None)
    _seed_hub(hub, walk_mode=WalkMode.STAND, is_console=True)
    backend = FakeMotionBackend()
    loco = LocoPlugin({}, "omni_test", hub, backend)

    release = threading.Event()
    stuck_thread = threading.Thread(target=release.wait, args=(5.0,), daemon=True)
    stuck_thread.start()
    try:
        with loco._move_lock:
            loco._move_thread = stuck_thread
            loco._move_cancel = threading.Event()
            loco._move_vel_done = threading.Event()  # never set -> simulates stuck velocity publisher
            loco._move_active = True
        # Bypass slow joins during test by making join return immediately while thread stays alive
        stuck_thread.join = lambda timeout=None: None  # type: ignore[method-assign]
        loco._move_vel_done.wait = lambda timeout=None: False  # type: ignore[method-assign]

        res = loco.dispatch("move", {"vx": 0.1, "duration": 0.5})
        assert "error" in res and "并发移动" in res["error"]
    finally:
        release.set()
        threading.Thread.join(stuck_thread, timeout=2.0)


def test_dockerfile_glob_matches_expected_runtime_modules():
    """Dockerfile uses `COPY *.py` to avoid stale hand-maintained lists; verify no stray .py files exist."""
    dockerfile_text = (OMNI_DIR / "Dockerfile").read_text(encoding="utf-8")
    assert "COPY common/ /work/common/" in dockerfile_text
    assert "COPY *.py config.yaml driver.yaml /work/" in dockerfile_text
    top_level_py = {p.name for p in OMNI_DIR.glob("*.py")}
    assert top_level_py == {
        "main.py",
        "loco.py",
        "omni_preview.py",
        "omni_state.py",
        "joints_spec.py",
        "host_services.py",
        "camera.py",
    }


def test_motion_fsm_uses_tight_cmd_ctrl_staleness_and_enable_auto_rechecks_estop():
    """In-flight FSM check must fail closed on 0.2s cmd_ctrl staleness, and enable_auto aborts mid-loop on e-stop."""
    hub = OmniTelemetryHub(ros2=None)
    _seed_hub(hub, walk_mode=WalkMode.STOP, is_console=True)
    hub._tracked_fsm_state = FSM_LOCO_MODE
    hub._cmd_ctrl = {mid: 0.25 for mid in FIXED_POSE_TARGET_BY_MOTOR_ID}
    hub._cmd_ctrl_kp = {mid: 150.0 for mid in FIXED_POSE_TARGET_BY_MOTOR_ID}
    hub._cmd_ctrl_mono = time.monotonic() - 0.30  # > leg_telemetry_stale_s (0.2s), < status_stale_s (0.5s)

    backend = FakeMotionBackend()
    loco = LocoPlugin({"status_stale_s": 0.5, "leg_telemetry_stale_s": 0.2}, "omni_test", hub, backend)
    snap = loco.dispatch("get_motion_state", {})
    assert snap["fsm_state"] == FSM_UNKNOWN
    assert snap["fsm_state_source"] == "cmd_ctrl_stale"
    assert snap["balanced"] is False

    # LocoStatePlugin uses the exact same default 0.5s / 0.2s bounds so /loco/state never disagrees with loco.move
    cfg_ls = yaml.safe_load((OMNI_DIR / "config.yaml").read_text(encoding="utf-8"))["plugins"]["loco_state"]
    ls = LocoStatePlugin(cfg_ls, "omni_test", None, hub)
    motion, _ = hub.get_motion()
    ls._on_motion_sample(motion)
    assert ls._latest_state is not None
    assert ls._latest_state["fsm_state"] == FSM_UNKNOWN
    assert ls._latest_state["fsm_state_source"] == "cmd_ctrl_stale"
    assert ls._latest_state["balanced"] is False

    # enable_auto closed-loop toggle must abort immediately if e-stop trips between pulses
    _seed_hub(hub, walk_mode=WalkMode.ZERO, is_console=False)
    hub._cmd_ctrl_mono = time.monotonic()
    pulses = []

    def _trip_estop_on_first_pulse(payload):
        pulses.append(payload)
        if len(pulses) == 1:
            hub._power["estop"] = {"is_estop": True, "is_remote_estop": False, "active": True}
        return True

    backend2 = FakeMotionBackend(on_sbus=_trip_estop_on_first_pulse)
    loco2 = LocoPlugin({"mode_switch_password": "pw", "sbus_pulse_timeout_s": 1.0}, "omni_test", hub, backend2)
    res = loco2.dispatch("enable_auto", {"password": "pw"})
    assert "error" in res and "急停" in res["error"]
    assert len(pulses) == 2  # press + release of the single first pulse only; aborted before attempt 2
