"""Unit tests for the Elite Robots ArmCafe dual-channel driver."""

from __future__ import annotations

import hashlib
import json
import math
import sys
import threading
import time
import xml.etree.ElementTree as ET
from enum import Enum
from pathlib import Path

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from common.vendor_runtime import DriverBundle, marked_strings
from elite_robots.armcafe.arm_client import ArmClient, ArmPowerRequiredError
from elite_robots.armcafe.arm_plugin import ArmPlugin
from elite_robots.armcafe.coffee_client import CoffeeApiClient, compute_md5_sign
from elite_robots.armcafe.coffee_plugin import CoffeePlugin
from elite_robots.armcafe.model import JOINT_NAMES, SUPPORTED_MODELS, model_resource
from elite_robots.armcafe.ownership import ArmBusyError, ArmOwnership


# ── Fake Elite CS SDK ────────────────────────────────────────────────────────

class FakeRobotMode(Enum):
    POWER_OFF = 3
    POWER_ON = 4
    IDLE = 5
    RUNNING = 7


class FakeSafetyMode(Enum):
    NORMAL = 1
    PROTECTIVE_STOP = 3
    ROBOT_EMERGENCY_STOP = 7


class FakeTaskStatus(Enum):
    STOPPED = 0
    PLAYING = 1
    PAUSED = 2


class FakeTrajectoryMotionResult(Enum):
    SUCCESS = 0
    CANCELED = 1
    FAILURE = 2


class FakeTrajectoryControlAction(Enum):
    CANCEL = 0
    NOOP = 1
    START = 2


class FakeFreedriveAction(Enum):
    FREEDRIVE_END = 0
    FREEDRIVE_NOOP = 1
    FREEDRIVE_START = 2


class FakeEliteSDK:
    RobotMode = FakeRobotMode
    SafetyMode = FakeSafetyMode
    TaskStatus = FakeTaskStatus
    TrajectoryMotionResult = FakeTrajectoryMotionResult
    TrajectoryControlAction = FakeTrajectoryControlAction
    FreedriveAction = FakeFreedriveAction

    def __init__(
        self,
        *,
        robot_mode=FakeRobotMode.POWER_OFF,
        safety_mode=FakeSafetyMode.NORMAL,
        robot_type="CS612",
        auto_complete_trajectory=True,
        cancel_delay_s=0.0,
    ):
        self.trajectory_point_written = threading.Event()
        self.state = {
            "robot_mode": robot_mode,
            "safety_mode": safety_mode,
            "robot_type": robot_type,
            "speed_scaling": 50.0,
            "task_status": FakeTaskStatus.STOPPED,
            "joints_rad": [0.0, -math.pi / 2, math.pi / 2, 0.0, 0.0, 0.0],
            "tcp_pose": [0.3, 0.1, 0.4, 0.0, 0.0, 0.0],
            "trajectory_points": [],
            "trajectory_control_actions": [],
            "idle_calls": 0,
            "play_program_calls": 0,
            "freedrive_actions": [],
            "auto_complete_trajectory": auto_complete_trajectory,
            "cancel_delay_s": cancel_delay_s,
        }
        outer = self

        class DashboardClientInterface:
            def connect(self, ip, port=29999):
                return True

            def disconnect(self):
                return True

            def robotType(self):
                return outer.state["robot_type"]

            def robotMode(self):
                return outer.state["robot_mode"]

            def safetyMode(self):
                return outer.state["safety_mode"]

            def runningStatus(self):
                return outer.state["task_status"]

            def speedScaling(self):
                return outer.state["speed_scaling"]

            def setSpeedScaling(self, val):
                outer.state["speed_scaling"] = float(val)
                return True

            def powerOn(self):
                outer.state["robot_mode"] = FakeRobotMode.IDLE
                return True

            def brakeRelease(self):
                outer.state["robot_mode"] = FakeRobotMode.RUNNING
                return True

            def powerOff(self):
                outer.state["robot_mode"] = FakeRobotMode.POWER_OFF
                return True

            def unlockProtectiveStop(self):
                outer.state["safety_mode"] = FakeSafetyMode.NORMAL
                return True

            def closeSafetyDialog(self):
                return True

            def loadTask(self, path):
                outer.state["task_path"] = path
                return True

            def playProgram(self):
                outer.state["play_program_calls"] += 1
                outer.state["task_status"] = FakeTaskStatus.PLAYING
                return True

            def pauseProgram(self):
                outer.state["task_status"] = FakeTaskStatus.PAUSED
                return True

            def stopProgram(self):
                outer.state["task_status"] = FakeTaskStatus.STOPPED
                return True

            def getTaskStatus(self):
                return outer.state["task_status"]

        class RtsiIOInterface:
            def __init__(self, out_recipe, in_recipe, freq):
                self.out_recipe = out_recipe
                self.in_recipe = in_recipe
                self.freq = freq

            def connect(self, ip):
                return True

            def disconnect(self):
                return True

            def getActualJointPositions(self):
                return list(outer.state["joints_rad"])

            def getActualJointVelocity(self):
                return [0.0] * 6

            def getActualJointTorques(self):
                return [1.0] * 6

            def getActualJointCurrent(self):
                return [0.5] * 6

            def getJointTemperatures(self):
                return [32.0] * 6

            def getActualTCPPose(self):
                return list(outer.state["tcp_pose"])

            def getActualTCPSpeed(self):
                return [0.0] * 6

            def getActualTCPForce(self):
                return [0.0] * 6

            def getPayloadMass(self):
                return 1.2

            def getActualRobotVoltage(self):
                return 48.0

            def getActualRobotCurrent(self):
                return 2.1

        class EliteDriverConfig:
            robot_ip = ""
            local_ip = ""
            headless_mode = True
            script_file_path = ""

        class EliteDriver:
            def __init__(self, cfg):
                self.cfg = cfg
                self._cb = None
                self._connected = True

            def isRobotConnected(self):
                return self._connected

            def sendExternalControlScript(self):
                self._connected = True
                return True

            def setTrajectoryResultCallback(self, cb):
                self._cb = cb

            def writeTrajectoryControlAction(self, action, count, timeout):
                if action == FakeTrajectoryControlAction.CANCEL and outer.state["cancel_delay_s"] > 0:
                    time.sleep(outer.state["cancel_delay_s"])
                outer.state["trajectory_control_actions"].append(action)
                return True

            def writeTrajectoryPoint(self, point, point_time, blend, is_cartesian):
                outer.state["trajectory_points"].append((list(point), point_time, blend, is_cartesian))
                outer.trajectory_point_written.set()
                if outer.state["auto_complete_trajectory"] and self._cb is not None:
                    self._cb(FakeTrajectoryMotionResult.SUCCESS)
                return True

            def writeIdle(self, timeout):
                outer.state["idle_calls"] += 1
                return True

            def writeFreedrive(self, action, timeout):
                outer.state["freedrive_actions"].append(action)
                return True

            def stopControl(self):
                self._connected = False

        self.DashboardClientInterface = DashboardClientInterface
        self.RtsiIOInterface = RtsiIOInterface
        self.EliteDriverConfig = EliteDriverConfig
        self.EliteDriver = EliteDriver


# ── Schema & Lifecycle Contract Tests ────────────────────────────────────────

def test_driver_yaml_and_tool_schemas_contract():
    driver_yaml = yaml.safe_load((ROOT / "elite_robots/armcafe/driver.yaml").read_text(encoding="utf-8"))
    assert driver_yaml["id"] == "elite-robots-armcafe-driver"
    assert driver_yaml["hardware_model"] == "armcafe"
    assert driver_yaml["port"] == 15752
    assert "../../common" in driver_yaml["build_context_extras"]
    yaml_cards = [c["name"] for c in driver_yaml["cards"]]
    assert len(yaml_cards) == 9

    def fake_coffee_req(url, payload, headers, timeout):
        if url.endswith("/user/auth/login"):
            return {"code": 200, "result": {"token": "tok_contract", "corpUUID": "corp_c", "mobile": "13800000000", "expire": 86400}}
        if url.endswith("/order/place/isBusy"):
            return {"code": 200, "result": {"status": 200}}
        return {"code": 200, "result": {}}

    coffee_cfg = {"coffee": {"account": "u", "password": "p", "equipment_id": 81, "poll_interval_s": 60.0}}
    ownership = ArmOwnership()
    coffee = CoffeePlugin(coffee_cfg, client=CoffeeApiClient(coffee_cfg, requester=fake_coffee_req), ownership=ownership)
    arm = ArmPlugin({}, ownership=ownership, coffee_busy_check=coffee.is_machine_busy)
    assert CoffeePlugin.PREFIX == "coffee" and coffee.PREFIX == "coffee"
    assert ArmPlugin.PREFIX == "arm" and arm.PREFIX == "arm"
    bundle = DriverBundle([coffee, arm])
    tools = bundle.get_all_tools()
    tool_map = {t["name"]: t for t in tools}
    assert set(tool_map.keys()) == set(yaml_cards)

    # Every actuator must declare x-resource and describe every input parameter.
    for name, definition in tool_map.items():
        if definition["type"] == "actuator":
            schema = definition["inputSchema"]
            assert "x-resource" in schema, f"{name} missing x-resource"
            for prop_name, prop_def in schema["properties"].items():
                assert prop_def.get("description"), f"{name}.{prop_name} missing description"

    assert "make" in tool_map["coffee_maker"]["inputSchema"]["x-completion"]["actions"]
    assert set(tool_map["arm_control"]["inputSchema"]["x-completion"]["actions"]) == {"move_j", "rel_move_j", "move_l"}
    assert tool_map["teach"]["inputSchema"]["x-completion"]["actions"] == ["replay"]
    for dangerous in ("motor_power", "arm_control", "teach"):
        assert tool_map[dangerous]["inputSchema"]["x-is-dangerous"] is True

    # Verify exact lifecycle state contract for sensors vs actuators.
    for name, definition in tool_map.items():
        if definition["type"] == "resource":
            res = bundle.dispatch(name, {})
            assert res["available"] is True
            continue
        expected_start = "running" if definition["type"] == "sensor" else "ready"
        info_before = bundle.dispatch(name, {"action": "info"})
        assert isinstance(info_before, dict) and "state" in info_before
        res_start = bundle.dispatch(name, {"action": "start"})
        assert res_start["state"] == expected_start, f"{name}.start returned {res_start['state']!r}, expected {expected_start!r}"
        info_after = bundle.dispatch(name, {"action": "info"})
        assert info_after["state"] == expected_start, f"{name}.info returned {info_after['state']!r}, expected {expected_start!r}"
        res_stop = bundle.dispatch(name, {"action": "stop"})
        assert res_stop["state"] == "idle", f"{name}.stop returned {res_stop['state']!r}, expected 'idle'"
        info_stopped = bundle.dispatch(name, {"action": "info"})
        assert info_stopped["state"] == "idle", f"{name}.info after stop returned {info_stopped['state']!r}, expected 'idle'"


# ── Coffee Client & Plugin Tests ─────────────────────────────────────────────

def test_coffee_md5_signing_and_order_create_unsigned():
    # Verify MD5 formula directly
    params = {"equipmentId": 81, "corpUUID": "abc", "unused": None, "sign": "old"}
    expected = hashlib.md5(b"13800138000&corpUUID=abc&equipmentId=81&13800138000").hexdigest()
    assert compute_md5_sign(params, "13800138000") == expected

    calls = []

    def fake_requester(url, payload, headers, timeout):
        calls.append((url, dict(payload), dict(headers)))
        if url.endswith("/user/auth/login"):
            return {
                "code": 200,
                "result": {"token": "tok_123", "corpUUID": "corp_1", "mobile": "13800138000", "expire": 86400},
            }
        if url.endswith("/armbot/armCafe/makeConfig/queryList"):
            return {
                "code": 200,
                "result": {"list": [{"makeConfigId": 10, "mcUUID": "mc_10", "goodsName": "美式咖啡", "price": 12.0}]},
            }
        if url.endswith("/order/place/create"):
            assert "sign" not in payload, "/order/place/create must NOT include sign"
            return {
                "code": 200,
                "result": {"orderCode": "ORD001", "orderUUID": "ord_u1", "items": [{"otdUUID": "otd_1", "makeConfigId": 10}]},
            }
        return {"code": 200, "result": {}}

    client = CoffeeApiClient(
        {"coffee": {"account": "u", "password": "p", "equipment_id": 81}},
        requester=fake_requester,
    )
    menu = client.query_menu()
    assert len(menu) == 1 and menu[0]["goodsName"] == "美式咖啡"
    assert calls[1][1]["sign"] == compute_md5_sign(
        {"corpUUID": "corp_1", "equipmentId": 81, "state": 1}, "13800138000"
    )
    assert calls[1][2]["Access-Token"] == "tok_123"

    res = client.create_order([{"makeConfigId": 10, "mcUUID": "mc_10", "goodsName": "美式咖啡", "count": 1, "price": 12.0, "sum": 12.0}])
    assert res["orderCode"] == "ORD001"


def test_coffee_maker_multi_cup_acp_and_decoupling():
    otd_polls = {"otd_a": 0, "otd_b": 0}

    def fake_requester(url, payload, headers, timeout):
        if url.endswith("/user/auth/login"):
            return {"code": 200, "result": {"token": "t1", "corpUUID": "c1", "mobile": "13900000000", "expire": 86400}}
        if url.endswith("/order/place/isBusy"):
            return {"code": 200, "result": {"status": 200}}
        if url.endswith("/armbot/armCafe/makeConfig/queryList"):
            return {
                "code": 200,
                "result": [
                    {"makeConfigId": 1, "mcUUID": "u1", "goodsName": "拿铁", "price": 15.0},
                    {"makeConfigId": 2, "mcUUID": "u2", "goodsName": "美式", "price": 12.0},
                ],
            }
        if url.endswith("/order/place/create"):
            return {
                "code": 200,
                "result": {
                    "orderCode": "ORD_MULTI",
                    "orderUUID": "ou_multi",
                    "items": [{"otdUUID": "otd_a", "makeConfigId": 1}, {"otdUUID": "otd_b", "makeConfigId": 2}],
                },
            }
        if url.endswith("/order/place/otdstatus"):
            uid = payload["otdUUID"]
            otd_polls[uid] += 1
            state = "SUCCESS" if otd_polls[uid] >= 2 else "MAKING"
            return {"code": 200, "result": {"makeState": state}}
        return {"code": 200, "result": {}}

    completed = []
    done_ev = threading.Event()

    def on_notify(action_id, status, result):
        completed.append((action_id, status, result))
        done_ev.set()

    cfg = {
        "coffee": {"account": "a", "password": "b", "equipment_id": 81, "order_poll_interval_s": 0.05},
        "arm": {"controller_ip": ""},  # Decoupled: no arm IP configured
    }
    ownership = ArmOwnership()
    coffee = CoffeePlugin(
        cfg,
        client=CoffeeApiClient(cfg, requester=fake_requester),
        ownership=ownership,
        notify=on_notify,
    )
    arm = ArmPlugin(cfg, ownership=ownership, coffee_busy_check=coffee.is_machine_busy)
    bundle = DriverBundle([coffee, arm])

    res = bundle.dispatch(
        "coffee_maker",
        {"action": "make", "items": [{"goodsName": "拿铁", "count": 1}, {"goodsName": "美式", "count": 1}]},
    )
    assert res["state"] == "running"
    marked = marked_strings(res)
    assert len(marked) == 1

    # ACP callback must wait for response_sent barrier.
    time.sleep(0.15)
    assert not done_ev.is_set()

    bundle.action_response_sent(marked[0])
    assert done_ev.wait(timeout=3.0)
    assert completed[0][1] == "completed"
    assert completed[0][2]["otd_states"] == {"otd_a": "SUCCESS", "otd_b": "SUCCESS"}
    assert ownership.owner is None


# ── Arm Safety, Power Gate, Ownership, Teach & Model Tests ───────────────────

def test_arm_power_gate_and_motor_power_flow():
    sdk = FakeEliteSDK(robot_mode=FakeRobotMode.POWER_OFF)
    cfg = {"arm": {"controller_ip": "192.168.1.200", "model_name": "cs66"}}
    ownership = ArmOwnership()
    arm_client = ArmClient(cfg, sdk=sdk)
    completed = []
    done_ev = threading.Event()

    def on_notify(aid, status, result):
        completed.append((aid, status, result))
        done_ev.set()

    arm = ArmPlugin(cfg, client=arm_client, ownership=ownership, notify=on_notify)
    bundle = DriverBundle([arm])

    # Calling arm_control while unpowered must fail and explicitly point to motor_power.
    with pytest.raises(ArmPowerRequiredError) as exc_info:
        bundle.dispatch("arm_control", {"action": "move_j", "j1_deg": 10.0, "confirm_move": True})
    assert "motor_power" in str(exc_info.value)

    # Enable via motor_power.
    res_power = bundle.dispatch("motor_power", {"action": "enable", "confirm": True})
    assert res_power["ok"] is True
    assert res_power["robot_mode"] == "RUNNING"

    # Now move_j succeeds and completes via ACP after response_sent.
    res_move = bundle.dispatch("arm_control", {"action": "move_j", "j1_deg": 15.0, "move_time_s": 1.0, "confirm_move": True})
    assert res_move["state"] == "running"
    marked = marked_strings(res_move)
    assert len(marked) == 1
    bundle.action_response_sent(marked[0])
    assert done_ev.wait(timeout=3.0)
    assert completed[0][1] == "completed"


def test_arm_blocked_when_coffee_machine_busy():
    sdk = FakeEliteSDK(robot_mode=FakeRobotMode.RUNNING)
    cfg = {"arm": {"controller_ip": "192.168.1.200"}}
    arm_client = ArmClient(cfg, sdk=sdk)
    arm = ArmPlugin(
        cfg,
        client=arm_client,
        coffee_busy_check=lambda: (True, "coffee machine reports isBusy=423"),
    )
    bundle = DriverBundle([arm])
    with pytest.raises(ArmBusyError):
        bundle.dispatch("arm_control", {"action": "move_j", "j1_deg": 5.0, "confirm_move": True})


def test_teach_freedrive_record_and_replay(tmp_path):
    sdk = FakeEliteSDK(robot_mode=FakeRobotMode.RUNNING)
    cfg = {"arm": {"controller_ip": "192.168.1.200", "teach_data_dir": str(tmp_path), "freedrive_sample_hz": 50.0}}
    completed = []
    done_ev = threading.Event()

    def on_notify(aid, status, result):
        completed.append((aid, status, result))
        done_ev.set()

    arm = ArmPlugin(cfg, client=ArmClient(cfg, sdk=sdk), notify=on_notify)
    bundle = DriverBundle([arm])

    res_start = bundle.dispatch("teach", {"action": "start_freedrive", "trajectory_name": "pour_demo", "confirm_move": True})
    assert res_start["state"] == "recording"
    time.sleep(0.08)
    res_stop = bundle.dispatch("teach", {"action": "stop_freedrive", "trajectory_name": "pour_demo"})
    assert res_stop["saved"] is True
    assert res_stop["point_count"] >= 1

    listed = bundle.dispatch("teach", {"action": "list_trajectories"})
    assert "pour_demo" in listed["trajectories"]

    res_replay = bundle.dispatch("teach", {"action": "replay", "trajectory_name": "pour_demo", "point_time_s": 0.1, "confirm_move": True})
    assert res_replay["state"] == "running"
    marked = marked_strings(res_replay)
    bundle.action_response_sent(marked[0])
    assert done_ev.wait(timeout=3.0)
    assert completed[0][1] == "completed"


def test_model_urdf_all_models_and_autodetect():
    assert len(SUPPORTED_MODELS) == 10
    default_res = model_resource()
    assert default_res["model_name"] == "cs66"
    assert default_res["model_source"] == "default_fallback"

    auto_res = model_resource(detected_type="CS612-V2", configured_name="cs66")
    assert auto_res["model_name"] == "cs612"
    assert auto_res["model_source"] == "dashboard_robot_type"

    for m in SUPPORTED_MODELS:
        res = model_resource(configured_name=m)
        assert res["model_name"] == m
        root = ET.fromstring(res["urdf"])
        revolute = [j.get("name") for j in root.findall("joint") if j.get("type") == "revolute"]
        assert revolute == list(JOINT_NAMES)


def test_task_play_ownership_mutual_exclusion():
    sdk = FakeEliteSDK(robot_mode=FakeRobotMode.RUNNING)
    cfg = {"arm": {"controller_ip": "192.168.1.200"}}
    ownership = ArmOwnership()
    arm_client = ArmClient(cfg, sdk=sdk)
    arm = ArmPlugin(cfg, client=arm_client, ownership=ownership)
    bundle = DriverBundle([arm])

    # 1. task_play acquires arm_control lease and blocks teach / coffee / concurrent move_j.
    res_play = bundle.dispatch("arm_control", {"action": "task_play", "confirm_move": True})
    assert res_play["state"] == "running"
    assert ownership.owner == "arm_control"

    with pytest.raises(ArmBusyError):
        bundle.dispatch("teach", {"action": "start_freedrive", "trajectory_name": "t1", "confirm_move": True})
    with pytest.raises(ArmBusyError):
        ownership.acquire("coffee_maker", reason="make")
    with pytest.raises(ArmBusyError):
        bundle.dispatch("arm_control", {"action": "move_j", "j1_deg": 5.0, "confirm_move": True})

    # 2. task_stop releases lease so other cards can acquire.
    res_stop = bundle.dispatch("arm_control", {"action": "task_stop"})
    assert res_stop["state"] == "idle"
    assert ownership.owner is None

    # 3. task_play is rejected while teach or coffee owns the arm.
    teach_lease = ownership.acquire("teach", reason="freedrive")
    try:
        with pytest.raises(ArmBusyError):
            bundle.dispatch("arm_control", {"action": "task_play", "confirm_move": True})
    finally:
        ownership.release(teach_lease)

    # 4. Failed task_play (e.g. unpowered arm) must not leak the ownership lease.
    sdk.state["robot_mode"] = FakeRobotMode.POWER_OFF
    with pytest.raises(ArmPowerRequiredError):
        bundle.dispatch("arm_control", {"action": "task_play", "confirm_move": True})
    assert ownership.owner is None


def test_arm_control_lifecycle_stop_stops_task_before_releasing_ownership():
    sdk = FakeEliteSDK(robot_mode=FakeRobotMode.RUNNING)
    cfg = {"arm": {"controller_ip": "192.168.1.200"}}
    ownership = ArmOwnership()
    arm_client = ArmClient(cfg, sdk=sdk)
    arm = ArmPlugin(cfg, client=arm_client, ownership=ownership)
    bundle = DriverBundle([arm])

    # Start task_play and verify task is PLAYING and lease is held.
    res_play = bundle.dispatch("arm_control", {"action": "task_play", "confirm_move": True})
    assert res_play["state"] == "running"
    assert sdk.state["task_status"] == FakeTaskStatus.PLAYING
    assert ownership.owner == "arm_control"

    # Lifecycle stop must stop the controller task before releasing ownership.
    res_stop = bundle.dispatch("arm_control", {"action": "stop"})
    assert res_stop["state"] == "idle"
    assert sdk.state["task_status"] == FakeTaskStatus.STOPPED
    assert ownership.owner is None

    # If stopProgram() fails, ownership lease must be retained and the error propagated.
    bundle.dispatch("arm_control", {"action": "task_play", "confirm_move": True})
    assert sdk.state["task_status"] == FakeTaskStatus.PLAYING
    assert ownership.owner == "arm_control"

    orig_stop = arm_client._dashboard.stopProgram
    arm_client._dashboard.stopProgram = lambda: False
    try:
        with pytest.raises(RuntimeError, match="stopProgram"):
            bundle.dispatch("arm_control", {"action": "stop"})
        assert sdk.state["task_status"] == FakeTaskStatus.PLAYING
        assert ownership.owner == "arm_control"
    finally:
        arm_client._dashboard.stopProgram = orig_stop

    # Once stopProgram() succeeds, stop releases the lease cleanly.
    res_stop2 = bundle.dispatch("arm_control", {"action": "stop"})
    assert res_stop2["state"] == "idle"
    assert sdk.state["task_status"] == FakeTaskStatus.STOPPED
    assert ownership.owner is None


def test_coffee_maker_stop_preserves_active_order_and_arm_interlock():
    allow_finish = threading.Event()
    completed = []
    done_ev = threading.Event()

    def on_notify(aid, status, result):
        completed.append((aid, status, result))
        done_ev.set()

    def fake_requester(url, payload, headers, timeout):
        if url.endswith("/user/auth/login"):
            return {"code": 200, "result": {"token": "t1", "corpUUID": "c1", "mobile": "13900000000", "expire": 86400}}
        if url.endswith("/order/place/isBusy"):
            return {"code": 200, "result": {"status": 200}}
        if url.endswith("/armbot/armCafe/makeConfig/queryList"):
            return {
                "code": 200,
                "result": [{"makeConfigId": 1, "mcUUID": "u1", "goodsName": "拿铁", "price": 15.0}],
            }
        if url.endswith("/order/place/create"):
            return {
                "code": 200,
                "result": {"orderCode": "ORD_STOP_1", "orderUUID": "ou1", "items": [{"otdUUID": "otd_1", "makeConfigId": 1}]},
            }
        if url.endswith("/order/place/otdstatus"):
            state = "SUCCESS" if allow_finish.is_set() else "MAKING"
            return {"code": 200, "result": {"makeState": state}}
        return {"code": 200, "result": {}}

    ownership = ArmOwnership()
    cfg = {
        "coffee": {"account": "u", "password": "p", "equipment_id": 81, "order_poll_interval_s": 0.02},
        "arm": {"controller_ip": "192.168.1.200"},
    }
    coffee_client = CoffeeApiClient(cfg, requester=fake_requester)
    coffee = CoffeePlugin(cfg, client=coffee_client, ownership=ownership, notify=on_notify)
    sdk = FakeEliteSDK(robot_mode=FakeRobotMode.RUNNING)
    arm = ArmPlugin(cfg, client=ArmClient(cfg, sdk=sdk), ownership=ownership, coffee_busy_check=coffee.is_machine_busy)
    bundle = DriverBundle([coffee, arm])

    assert bundle.dispatch("coffee_maker", {"action": "start"})["state"] == "ready"
    res_make = bundle.dispatch("coffee_maker", {"action": "make", "goods_name": "拿铁", "count": 1})
    assert res_make["state"] == "running"
    marked = marked_strings(res_make)
    assert len(marked) == 1

    # Stopping coffee_maker card pauses background state poller only; active order & interlock persist.
    res_stop = bundle.dispatch("coffee_maker", {"action": "stop"})
    assert res_stop["state"] == "idle"
    time.sleep(0.08)

    assert ownership.owner == "coffee_maker"
    busy, _reason = coffee.is_machine_busy()
    assert busy is True
    with pytest.raises(ArmBusyError):
        bundle.dispatch("arm_control", {"action": "move_j", "j1_deg": 5.0, "confirm_move": True})

    # Once the cloud order reaches SUCCESS, ACP completion fires and interlock/lease are released.
    allow_finish.set()
    bundle.action_response_sent(marked[0])
    assert done_ev.wait(timeout=3.0)
    assert completed[0][1] == "completed"
    assert ownership.owner is None
    assert coffee.is_machine_busy()[0] is False


def test_sensitive_schema_fields_and_no_ineffective_rtsi_port():
    cfg = {"coffee": {}, "arm": {"controller_ip": "192.168.1.200"}}
    ownership = ArmOwnership()
    coffee = CoffeePlugin(cfg, client=CoffeeApiClient(cfg), ownership=ownership)
    arm_client = ArmClient(cfg, sdk=FakeEliteSDK())
    arm = ArmPlugin(cfg, client=arm_client, ownership=ownership)

    arm_tools = {t["name"]: t for t in arm.get_tools()}
    joints_props = arm_tools["joints"]["configSchema"]["properties"]
    assert joints_props["controller_ip"].get("x-sensitive") is True
    assert joints_props["local_ip"].get("x-sensitive") is True
    assert "rtsi_port" not in joints_props
    assert "rtsi_port" not in arm_client.config_summary()

    coffee_tools = {t["name"]: t for t in coffee.get_tools()}
    for card_name in ("coffee_state", "coffee_maker"):
        schema = coffee_tools[card_name]["configSchema"]
        assert schema.get("required") == ["account", "password"]
        coffee_props = schema["properties"]
        assert coffee_props["base_url"].get("x-sensitive") is True
        assert coffee_props["account"].get("x-sensitive") is True
        assert coffee_props["password"].get("x-sensitive") is True
        assert coffee_props["password"].get("format") == "password"
        assert coffee_props["corp_uuid"].get("x-sensitive") is True
        for prop in coffee_props.values():
            assert prop.get("scope") == "shared"


def test_https_acp_completion_requires_valid_ca_cert(monkeypatch, tmp_path):
    import ssl
    from elite_robots.armcafe import completion as armcafe_completion

    monkeypatch.setenv("AGENT_CORE_URL", "https://phanthy-motus:15678")
    monkeypatch.delenv("AGENT_CORE_CA_CERT", raising=False)

    with pytest.raises(RuntimeError, match="AGENT_CORE_CA_CERT"):
        armcafe_completion.build_acp_ssl_context()

    def _forbid_urlopen(*args, **kwargs):
        raise AssertionError("urlopen must not be called when AGENT_CORE_CA_CERT is missing")

    monkeypatch.setattr(armcafe_completion, "urlopen", _forbid_urlopen)
    ok = armcafe_completion.post_acp_complete("act_1", "completed", {"state": "idle"}, "arm_control")
    assert ok is False

    monkeypatch.setenv("AGENT_CORE_CA_CERT", "/nonexistent/path/ca.pem")
    with pytest.raises(RuntimeError, match="not found"):
        armcafe_completion.build_acp_ssl_context()

    # Valid CA cert (self-signed CN=phanthy-motus without SAN) must retain CERT_REQUIRED
    # while disabling hostname checking per README_dev.md.
    ca_pem = (
        "-----BEGIN CERTIFICATE-----\n"
        "MIICrDCCAZQCCQChBUpAqu3JwDANBgkqhkiG9w0BAQsFADAYMRYwFAYDVQQDDA1w\n"
        "aGFudGh5LW1vdHVzMB4XDTI2MTIxMTEzMDAxMVoXDTM2MTIwODEzMDAxMVowGDEW\n"
        "MBQGA1UEAwwNcGhhbnRoeS1tb3R1czCCASIwDQYJKoZIhvcNAQEBBQADggEPADCC\n"
        "AQoCggEBAJ9FaQDDEpgoXdISeTgcxYdzi/vzPfNfWQLE2BaWJgjLi/PiCQL9uNzM\n"
        "3lyOnTzd2It6gNIDd9VA0gyyDZKvgvDxf0VZTIyiI24hGJDQ0lp6d7MSJsB5hWeR\n"
        "YguOSckQsz79oc7TnyC7k4Ou2NRVQNILWym7jD2oev0agF+0HyEikVdX/nHuCSA5\n"
        "nBhPZYlZGLgM89YevNQrRIYBT4z0E+dkJHL11nGR6V3QUroQN8p9ABFnjiSnP/xB\n"
        "qwbZ8IfnS4n1FEYXt0+4RlLw8NlX9lYFedDAQZAS5U/X6evufT/SjtlcK9U+X+Wo\n"
        "1qD7EkNONUZQSvPh2P8K5hOnvU0wah0CAwEAATANBgkqhkiG9w0BAQsFAAOCAQEA\n"
        "KYjMk+3TEVVplU5kUWG7QCb67UZDArikHdL38Qx1P8KWpMz80TKiloGNk1RMzO0Y\n"
        "B2xW1EQr2niuT4rDNZlEaamhJ0NwCZf7lESeFkiCSc+gtlDPT4ilSLhoc/2C/kW1\n"
        "qhTu0CjjA2DTIwld+aYnee/qL3N6Ryt/toxULkV+cm9MOi8P5dInPHeXORjKSu+a\n"
        "6i0PMy6aTypEsR+/04lX39tM5aTRJie5G0YWct8nZy8rPiGCzD5eYW2nj3ypgWkS\n"
        "niqiQGhs93RrqZbcFURShgh+bnx2LpwjLkdINNS/NyCRtzdsVxbSiJig2e+Xdh0H\n"
        "pmKWBHWdQzMDZTPhf2FV5g==\n"
        "-----END CERTIFICATE-----\n"
    )
    ca_path = tmp_path / "cert.pem"
    ca_path.write_text(ca_pem, encoding="utf-8")
    monkeypatch.setenv("AGENT_CORE_CA_CERT", str(ca_path))
    ctx = armcafe_completion.build_acp_ssl_context()
    assert ctx.verify_mode == ssl.CERT_REQUIRED
    assert ctx.check_hostname is False


def test_set_speed_scaling_requires_confirmation_safety_and_ownership():
    sdk = FakeEliteSDK(robot_mode=FakeRobotMode.RUNNING)
    cfg = {"arm": {"controller_ip": "192.168.1.200"}}
    ownership = ArmOwnership()
    coffee_busy = [False]
    arm_client = ArmClient(cfg, sdk=sdk)
    arm = ArmPlugin(
        cfg,
        client=arm_client,
        ownership=ownership,
        coffee_busy_check=lambda: (coffee_busy[0], "making latte" if coffee_busy[0] else ""),
    )
    bundle = DriverBundle([arm])

    # Schema must declare confirm_move alongside speed_scaling for set_speed_scaling.
    arm_tools = {t["name"]: t for t in arm.get_tools()}
    arm_schema = arm_tools["arm_control"]["inputSchema"]
    speed_params = arm_schema["x-action-params"]["set_speed_scaling"]["params"]
    assert "confirm_move" in speed_params
    assert "speed_scaling" in speed_params
    assert "confirm_move" in arm_schema["properties"]
    assert "speed_scaling" in arm_schema["properties"]

    # 1. Missing confirm_move must be rejected without changing controller speed.
    with pytest.raises(ValueError, match="confirm_move"):
        bundle.dispatch("arm_control", {"action": "set_speed_scaling", "speed_scaling": 100})
    assert sdk.state["speed_scaling"] == 50.0
    assert ownership.owner is None

    # 2. Blocked when coffee_maker holds ownership lease.
    coffee_lease = ownership.acquire("coffee_maker", reason="order:ORD_1")
    try:
        with pytest.raises(ArmBusyError):
            bundle.dispatch("arm_control", {"action": "set_speed_scaling", "speed_scaling": 100, "confirm_move": True})
        assert sdk.state["speed_scaling"] == 50.0
    finally:
        ownership.release(coffee_lease)

    # 3. Blocked when coffee_busy_check reports busy.
    coffee_busy[0] = True
    try:
        with pytest.raises(ArmBusyError):
            bundle.dispatch("arm_control", {"action": "set_speed_scaling", "speed_scaling": 100, "confirm_move": True})
        assert sdk.state["speed_scaling"] == 50.0
    finally:
        coffee_busy[0] = False

    # 4. Blocked while a controller task is running.
    bundle.dispatch("arm_control", {"action": "task_play", "confirm_move": True})
    try:
        with pytest.raises(ArmBusyError):
            bundle.dispatch("arm_control", {"action": "set_speed_scaling", "speed_scaling": 100, "confirm_move": True})
        assert sdk.state["speed_scaling"] == 50.0
    finally:
        bundle.dispatch("arm_control", {"action": "task_stop"})

    # 5. Blocked when arm is not powered on / brakes not released.
    sdk.state["robot_mode"] = FakeRobotMode.POWER_OFF
    with pytest.raises(ArmPowerRequiredError):
        bundle.dispatch("arm_control", {"action": "set_speed_scaling", "speed_scaling": 80, "confirm_move": True})
    assert sdk.state["speed_scaling"] == 50.0
    assert ownership.owner is None

    # 6. Succeeds when confirmed, safe/powered, and idle, then releases ownership lease.
    sdk.state["robot_mode"] = FakeRobotMode.RUNNING
    res = bundle.dispatch("arm_control", {"action": "set_speed_scaling", "speed_scaling": 75, "confirm_move": True})
    assert res["state"] == "ok"
    assert res["speed_scaling"] == 75.0
    assert sdk.state["speed_scaling"] == 75.0
    assert ownership.owner is None

def test_stop_motion_retains_task_lease_when_stop_program_fails():
    sdk = FakeEliteSDK(robot_mode=FakeRobotMode.RUNNING)
    cfg = {"arm": {"controller_ip": "192.168.1.200"}}
    ownership = ArmOwnership()
    arm_client = ArmClient(cfg, sdk=sdk)
    arm = ArmPlugin(cfg, client=arm_client, ownership=ownership)
    bundle = DriverBundle([arm])

    res_play = bundle.dispatch("arm_control", {"action": "task_play", "confirm_move": True})
    assert res_play["state"] == "running"
    assert sdk.state["task_status"] == FakeTaskStatus.PLAYING
    assert ownership.owner == "arm_control"

    orig_stop = arm_client._dashboard.stopProgram

    # 1. stopProgram() returning False must propagate error and keep ownership lease.
    arm_client._dashboard.stopProgram = lambda: False
    try:
        with pytest.raises(RuntimeError, match="stopProgram"):
            bundle.dispatch("arm_control", {"action": "stop_motion"})
        assert sdk.state["task_status"] == FakeTaskStatus.PLAYING
        assert ownership.owner == "arm_control"
    finally:
        arm_client._dashboard.stopProgram = orig_stop

    # 2. stopProgram() raising an exception must also propagate and keep ownership lease.
    def _boom():
        raise RuntimeError("dashboard transport lost")

    arm_client._dashboard.stopProgram = _boom
    try:
        with pytest.raises(RuntimeError, match="dashboard transport lost"):
            bundle.dispatch("arm_control", {"action": "stop_motion"})
        assert sdk.state["task_status"] == FakeTaskStatus.PLAYING
        assert ownership.owner == "arm_control"
    finally:
        arm_client._dashboard.stopProgram = orig_stop

    # 3. Once stopProgram() succeeds, stop_motion stops the task and releases the lease.
    res_stop = bundle.dispatch("arm_control", {"action": "stop_motion"})
    assert res_stop["state"] == "idle"
    assert res_stop["stopped"] is True
    assert sdk.state["task_status"] == FakeTaskStatus.STOPPED
    assert ownership.owner is None


def test_arm_plugin_shutdown_stops_running_task_and_handles_failure():
    # 1. Normal shutdown stops the controller task before releasing lease and disconnecting.
    sdk = FakeEliteSDK(robot_mode=FakeRobotMode.RUNNING)
    cfg = {"arm": {"controller_ip": "192.168.1.200"}}
    ownership = ArmOwnership()
    arm_client = ArmClient(cfg, sdk=sdk)
    arm = ArmPlugin(cfg, client=arm_client, ownership=ownership)
    bundle = DriverBundle([arm])

    bundle.dispatch("arm_control", {"action": "task_play", "confirm_move": True})
    assert sdk.state["task_status"] == FakeTaskStatus.PLAYING
    assert ownership.owner == "arm_control"

    arm.stop()
    assert sdk.state["task_status"] == FakeTaskStatus.STOPPED
    assert ownership.owner is None
    assert arm_client._dashboard is None

    # 2. If stopProgram() fails during shutdown, lease is retained, error is raised, and client still disconnects.
    sdk2 = FakeEliteSDK(robot_mode=FakeRobotMode.RUNNING)
    ownership2 = ArmOwnership()
    arm_client2 = ArmClient(cfg, sdk=sdk2)
    arm2 = ArmPlugin(cfg, client=arm_client2, ownership=ownership2)
    bundle2 = DriverBundle([arm2])

    bundle2.dispatch("arm_control", {"action": "task_play", "confirm_move": True})
    assert sdk2.state["task_status"] == FakeTaskStatus.PLAYING
    assert ownership2.owner == "arm_control"

    arm_client2._dashboard.stopProgram = lambda: False
    with pytest.raises(RuntimeError, match="stopProgram"):
        arm2.stop()
    assert sdk2.state["task_status"] == FakeTaskStatus.PLAYING
    assert ownership2.owner == "arm_control"
    assert arm_client2._dashboard is None
def test_per_sensor_lifecycle_state_and_publish_isolation():
    sdk = FakeEliteSDK(robot_mode=FakeRobotMode.RUNNING)
    cfg = {"arm": {"controller_ip": "192.168.1.200", "publish_hz": 0.01}}
    ownership = ArmOwnership()
    arm_client = ArmClient(cfg, sdk=sdk)
    arm = ArmPlugin(cfg, client=arm_client, ownership=ownership)
    bundle = DriverBundle([arm])

    class _FakeMsg:
        def __init__(self):
            self.data = ""

    class _FakePub:
        def __init__(self):
            self.messages = []

        def publish(self, msg):
            self.messages.append(msg.data)

    pubs = {
        "joints_skeleton": _FakePub(),
        "joint_angles": _FakePub(),
        "robot_state": _FakePub(),
        "estop": _FakePub(),
    }
    arm._msg_type = _FakeMsg
    arm._publishers = pubs

    # Start joints and wait for the initial telemetry tick (publish_hz=0.01 sleeps 100s after).
    assert bundle.dispatch("joints", {"action": "start"})["state"] == "running"
    deadline = time.monotonic() + 2.0
    while len(pubs["joint_angles"].messages) < 1 and time.monotonic() < deadline:
        time.sleep(0.01)
    assert bundle.dispatch("robot_state", {"action": "start"})["state"] == "running"
    assert bundle.dispatch("estop", {"action": "info"})["state"] == "idle"
    for pub in pubs.values():
        pub.messages.clear()

    snap = arm_client.read_snapshot()
    arm._publish_snapshot(snap)
    assert len(pubs["joints_skeleton"].messages) == 1
    assert len(pubs["joint_angles"].messages) == 1
    assert len(pubs["robot_state"].messages) == 1
    assert len(pubs["estop"].messages) == 0

    # Stopping joints makes joints idle and halts joints publishing while robot_state stays running.
    assert bundle.dispatch("joints", {"action": "stop"})["state"] == "idle"
    assert bundle.dispatch("joints", {"action": "info"})["state"] == "idle"
    assert bundle.dispatch("joints", {"action": "joints"})["state"] == "idle"
    assert bundle.dispatch("robot_state", {"action": "info"})["state"] == "running"
    assert bundle.dispatch("robot_state", {"action": "robot_state"})["state"] == "running"

    arm._publish_snapshot(snap)
    assert len(pubs["joints_skeleton"].messages) == 1
    assert len(pubs["joint_angles"].messages) == 1
    assert len(pubs["robot_state"].messages) == 2
    assert len(pubs["estop"].messages) == 0

    # Stopping the last active sensor stops the shared telemetry thread.
    assert bundle.dispatch("robot_state", {"action": "stop"})["state"] == "idle"
    assert bundle.dispatch("robot_state", {"action": "info"})["state"] == "idle"
    assert arm._started is False


def test_lifecycle_stop_waits_for_trajectory_cancel_before_idle(tmp_path):
    # 1. arm_control.stop must wait until CANCEL + writeIdle complete and ownership is released.
    sdk = FakeEliteSDK(
        robot_mode=FakeRobotMode.RUNNING,
        auto_complete_trajectory=False,
        cancel_delay_s=0.05,
    )
    cfg = {"arm": {"controller_ip": "192.168.1.200", "teach_data_dir": str(tmp_path)}}
    ownership = ArmOwnership()
    arm_client = ArmClient(cfg, sdk=sdk)
    arm = ArmPlugin(cfg, client=arm_client, ownership=ownership, notify=lambda *_: None)
    bundle = DriverBundle([arm])

    assert bundle.dispatch("arm_control", {"action": "start"})["state"] == "ready"
    res = bundle.dispatch(
        "arm_control",
        {"action": "move_j", "j1_deg": 10.0, "move_time": 2.0, "confirm_move": True},
    )
    assert res["state"] == "running"
    assert sdk.trajectory_point_written.wait(timeout=2.0)
    assert ownership.owner == "arm_control"

    stop_res = bundle.dispatch("arm_control", {"action": "stop"})
    assert stop_res["state"] == "idle"
    assert FakeTrajectoryControlAction.CANCEL in sdk.state["trajectory_control_actions"]
    assert sdk.state["idle_calls"] >= 1
    assert arm._active_motion_thread is None
    assert ownership.owner is None
    assert bundle.dispatch("arm_control", {"action": "info"})["state"] == "idle"

    # 2. teach.stop during replay must also wait for CANCEL + worker completion before returning idle.
    sdk.trajectory_point_written.clear()
    sdk.state["trajectory_control_actions"].clear()
    sdk.state["idle_calls"] = 0
    traj_file = tmp_path / "demo_cancel.json"
    traj_file.write_text(
        json.dumps({"name": "demo_cancel", "points_rad": [[0.0, -1.5, 1.5, 0.0, 0.0, 0.0]]}),
        encoding="utf-8",
    )

    assert bundle.dispatch("teach", {"action": "start"})["state"] == "ready"
    replay_res = bundle.dispatch(
        "teach",
        {"action": "replay", "trajectory_name": "demo_cancel", "point_time_s": 1.0, "confirm_move": True},
    )
    assert replay_res["state"] == "running"
    assert sdk.trajectory_point_written.wait(timeout=2.0)
    assert ownership.owner == "teach"

    teach_stop = bundle.dispatch("teach", {"action": "stop"})
    assert teach_stop["state"] == "idle"
    assert FakeTrajectoryControlAction.CANCEL in sdk.state["trajectory_control_actions"]
    assert sdk.state["idle_calls"] >= 1
    assert arm._active_motion_thread is None
    assert ownership.owner is None
    assert bundle.dispatch("teach", {"action": "info"})["state"] == "idle"


def test_arm_plugin_stop_exits_freedrive_and_propagates_failure(tmp_path):
    # 1. Normal shutdown during active freedrive must emit FREEDRIVE_END + writeIdle and release ownership.
    sdk = FakeEliteSDK(robot_mode=FakeRobotMode.RUNNING)
    cfg = {
        "arm": {
            "controller_ip": "192.168.1.200",
            "teach_data_dir": str(tmp_path),
            "freedrive_sample_hz": 50.0,
        }
    }
    ownership = ArmOwnership()
    arm_client = ArmClient(cfg, sdk=sdk)
    arm = ArmPlugin(cfg, client=arm_client, ownership=ownership, notify=lambda *_: None)
    bundle = DriverBundle([arm])

    res = bundle.dispatch(
        "teach",
        {"action": "start_freedrive", "trajectory_name": "shutdown_demo", "confirm_move": True},
    )
    assert res["state"] == "recording"
    assert FakeFreedriveAction.FREEDRIVE_START in sdk.state["freedrive_actions"]
    assert ownership.owner == "teach"

    arm.stop()
    assert FakeFreedriveAction.FREEDRIVE_END in sdk.state["freedrive_actions"]
    assert sdk.state["idle_calls"] >= 1
    assert ownership.owner is None
    assert arm._freedrive_active is False
    assert arm_client.config_summary()["connected"] is False

    # 2. Failure during stop_freedrive on shutdown must still disconnect and propagate the error.
    sdk2 = FakeEliteSDK(robot_mode=FakeRobotMode.RUNNING)
    ownership2 = ArmOwnership()
    arm_client2 = ArmClient(cfg, sdk=sdk2)
    arm2 = ArmPlugin(cfg, client=arm_client2, ownership=ownership2, notify=lambda *_: None)
    bundle2 = DriverBundle([arm2])

    res2 = bundle2.dispatch(
        "teach",
        {"action": "start_freedrive", "trajectory_name": "shutdown_err_demo", "confirm_move": True},
    )
    assert res2["state"] == "recording"

    def _fail_stop_freedrive():
        raise RuntimeError("freedrive stop failed")

    arm_client2.stop_freedrive = _fail_stop_freedrive
    with pytest.raises(RuntimeError, match="freedrive stop failed"):
        arm2.stop()
    assert arm_client2.config_summary()["connected"] is False


def test_sensitive_fields_redacted_in_mcp_responses():
    secrets = {
        "controller_ip": "10.20.30.40",
        "local_ip": "10.20.30.99",
        "base_url": "https://private-coffee.example.internal/api",
        "account": "secret_user@example.com",
        "password": "super_secret_pw_123",
        "corp_uuid": "corp-secret-uuid-9876",
    }
    cfg = {
        "arm": {
            "controller_ip": secrets["controller_ip"],
            "local_ip": secrets["local_ip"],
            "publish_hz": 0.01,
        },
        "coffee": {
            "base_url": secrets["base_url"],
            "account": secrets["account"],
            "password": secrets["password"],
            "corp_uuid": secrets["corp_uuid"],
            "equipment_id": 81,
            "poll_interval_s": 60.0,
        },
    }
    sdk = FakeEliteSDK(robot_mode=FakeRobotMode.RUNNING)
    arm_client = ArmClient(cfg, sdk=sdk)
    def fake_requester(url, payload, headers, timeout):
        if url.endswith("/login"):
            return {"code": 200, "result": {"token": "tok_secret", "mobile": "13800000000"}}
        if url.endswith("/order/place/isBusy"):
            return {"code": 200, "result": {"status": 200, "message": "idle"}}
        return {"code": 200, "result": {}}

    coffee_client = CoffeeApiClient(cfg, requester=fake_requester)
    ownership = ArmOwnership()
    arm = ArmPlugin(cfg, client=arm_client, ownership=ownership, notify=lambda *_: None)
    coffee = CoffeePlugin(cfg, client=coffee_client, ownership=ownership, notify=lambda *_: None)
    bundle = DriverBundle([coffee, arm])

    arm_client._last_error = f"dial tcp {secrets['controller_ip']}:29999 via {secrets['local_ip']}: refused"
    arm_summary = arm_client.config_summary()
    assert arm_summary["controller_ip_configured"] is True
    assert arm_summary["local_ip_configured"] is True
    assert arm_summary["has_error"] is True
    assert "controller_ip" not in arm_summary
    assert "local_ip" not in arm_summary
    assert "last_error" not in arm_summary

    coffee_summary = coffee_client.config_summary()
    assert coffee_summary["base_url_configured"] is True
    assert coffee_summary["account_configured"] is True
    assert coffee_summary["corp_uuid_configured"] is True
    assert "base_url" not in coffee_summary
    assert "account" not in coffee_summary
    assert "corp_uuid" not in coffee_summary
    assert "password" not in coffee_summary

    responses = [
        bundle.dispatch("joints", {"action": "config", "controller_ip": secrets["controller_ip"], "local_ip": secrets["local_ip"]}),
        bundle.dispatch("joints", {"action": "info"}),
        bundle.dispatch("joints", {"action": "start"}),
        bundle.dispatch("robot_state", {"action": "info"}),
        bundle.dispatch("estop", {"action": "info"}),
        bundle.dispatch("motor_power", {"action": "info"}),
        bundle.dispatch("motor_power", {"action": "start"}),
        bundle.dispatch("arm_control", {"action": "info"}),
        bundle.dispatch("arm_control", {"action": "start"}),
        bundle.dispatch("teach", {"action": "info"}),
        bundle.dispatch("teach", {"action": "start"}),
        bundle.dispatch(
            "coffee_maker",
            {
                "action": "config",
                "base_url": secrets["base_url"],
                "account": secrets["account"],
                "password": secrets["password"],
                "corp_uuid": secrets["corp_uuid"],
            },
        ),
        bundle.dispatch("coffee_state", {"action": "info"}),
        bundle.dispatch("coffee_state", {"action": "start"}),
        bundle.dispatch("coffee_maker", {"action": "info"}),
        bundle.dispatch("coffee_maker", {"action": "start"}),
    ]
    try:
        for resp in responses:
            serialized = json.dumps(resp, ensure_ascii=False)
            for key, value in secrets.items():
                assert value not in serialized, f"Leaked sensitive {key} in response: {serialized}"
    finally:
        arm.stop()
        coffee.stop()


def test_stop_freedrive_failure_retains_lease_and_blocks_motion(tmp_path):
    sdk = FakeEliteSDK(robot_mode=FakeRobotMode.RUNNING)
    cfg = {
        "arm": {
            "controller_ip": "192.168.1.200",
            "teach_data_dir": str(tmp_path),
            "freedrive_sample_hz": 50.0,
        }
    }
    ownership = ArmOwnership()
    arm_client = ArmClient(cfg, sdk=sdk)
    arm = ArmPlugin(cfg, client=arm_client, ownership=ownership, notify=lambda *_: None)
    bundle = DriverBundle([arm])

    res = bundle.dispatch(
        "teach",
        {"action": "start_freedrive", "trajectory_name": "fail_stop_demo", "confirm_move": True},
    )
    assert res["state"] == "recording"
    assert ownership.owner == "teach"

    real_stop_freedrive = arm_client.stop_freedrive
    should_fail = [True]

    def flaky_stop_freedrive():
        if should_fail[0]:
            raise RuntimeError("FREEDRIVE_END transport error")
        return real_stop_freedrive()

    arm_client.stop_freedrive = flaky_stop_freedrive

    # Failed stop_freedrive must keep active state + ownership lease and block any new motion.
    with pytest.raises(RuntimeError, match="FREEDRIVE_END transport error"):
        bundle.dispatch("teach", {"action": "stop_freedrive"})
    assert ownership.owner == "teach"
    assert arm._freedrive_active is True
    with pytest.raises(ArmBusyError):
        bundle.dispatch("arm_control", {"action": "move_j", "j1_deg": 5.0, "confirm_move": True})

    # Once controller confirms stop_freedrive on retry, lease is released and motion is admitted.
    should_fail[0] = False
    retry_res = bundle.dispatch("teach", {"action": "stop_freedrive"})
    assert retry_res["state"] == "idle"
    assert retry_res["saved"] is True
    assert ownership.owner is None
    assert arm._freedrive_active is False
    move_res = bundle.dispatch("arm_control", {"action": "move_j", "j1_deg": 5.0, "confirm_move": True})
    assert move_res["state"] == "running"
    arm.stop()


def test_coffee_busy_check_failure_blocks_arm_motion_until_idle():
    cloud_down = [True]

    def fake_requester(url, payload, headers, timeout):
        if url.endswith("/user/auth/login"):
            return {"code": 200, "result": {"token": "t1", "corpUUID": "c1", "mobile": "13900000000", "expire": 86400}}
        if url.endswith("/order/place/isBusy"):
            if cloud_down[0]:
                raise CoffeeApiError("cloud network timeout", code=500)
            return {"code": 200, "result": {"status": 200}}
        return {"code": 200, "result": {}}

    cfg = {
        "coffee": {"account": "u", "password": "p", "equipment_id": 81, "poll_interval_s": 60.0},
        "arm": {"controller_ip": "192.168.1.200"},
    }
    ownership = ArmOwnership()
    coffee_client = CoffeeApiClient(cfg, requester=fake_requester)
    coffee = CoffeePlugin(cfg, client=coffee_client, ownership=ownership, notify=lambda *_: None)
    sdk = FakeEliteSDK(robot_mode=FakeRobotMode.RUNNING)
    arm = ArmPlugin(cfg, client=ArmClient(cfg, sdk=sdk), ownership=ownership, coffee_busy_check=coffee.is_machine_busy)
    bundle = DriverBundle([coffee, arm])

    # Even after coffee_state.status records status=500, arm motion must fail closed.
    status_res = bundle.dispatch("coffee_state", {"action": "status"})
    assert status_res["machine"]["status"] == 500
    assert status_res["machine"]["idle"] is False
    assert status_res["machine"]["unknown"] is True
    busy, reason = coffee.is_machine_busy()
    assert busy is True
    assert "unknown" in reason or "failed" in reason
    with pytest.raises(ArmBusyError):
        bundle.dispatch("arm_control", {"action": "move_j", "j1_deg": 5.0, "confirm_move": True})

    # Once the cloud API recovers and reports idle (200), arm motion is permitted again.
    cloud_down[0] = False
    assert coffee.is_machine_busy()[0] is False
    move_res = bundle.dispatch("arm_control", {"action": "move_j", "j1_deg": 5.0, "confirm_move": True})
    assert move_res["state"] == "running"
    arm.stop()


def test_stop_motion_still_stops_controller_when_cancel_wait_times_out():
    sdk = FakeEliteSDK(robot_mode=FakeRobotMode.RUNNING)
    cfg = {"arm": {"controller_ip": "192.168.1.200"}}
    ownership = ArmOwnership()
    arm_client = ArmClient(cfg, sdk=sdk)
    arm = ArmPlugin(cfg, client=arm_client, ownership=ownership, notify=lambda *_: None)
    bundle = DriverBundle([arm])

    # Pre-connect dashboard & driver so stop_motion can hit both.
    arm_client.connect()
    arm_client._ensure_driver()
    stop_calls: list[bool] = []
    real_stop_motion = arm_client.stop_motion

    def tracking_stop_motion(*, require_task_stop: bool = False):
        stop_calls.append(require_task_stop)
        return real_stop_motion(require_task_stop=require_task_stop)

    arm_client.stop_motion = tracking_stop_motion
    arm._cancel_and_wait_active_motion = lambda **_: (_ for _ in ()).throw(RuntimeError("timed out waiting for cancel"))

    with pytest.raises(RuntimeError, match="timed out waiting for cancel"):
        bundle.dispatch("arm_control", {"action": "stop_motion"})
    assert stop_calls == [False]
    with pytest.raises(RuntimeError, match="timed out waiting for cancel"):
        arm.stop()
    assert stop_calls == [False, False]


def test_connect_and_login_do_not_block_config_summary_or_disconnect():
    # 1. Slow ArmClient.connect() must not block config_summary() or disconnect().
    enter_connect = threading.Event()
    release_connect = threading.Event()
    sdk = FakeEliteSDK(robot_mode=FakeRobotMode.RUNNING)
    orig_dash_cls = sdk.DashboardClientInterface

    def slow_dash_factory():
        dash = orig_dash_cls()
        orig_connect = dash.connect

        def slow_connect(ip, port=29999):
            enter_connect.set()
            release_connect.wait(timeout=5.0)
            return orig_connect(ip, port)

        dash.connect = slow_connect
        return dash

    sdk.DashboardClientInterface = slow_dash_factory
    arm_client = ArmClient({"arm": {"controller_ip": "192.168.1.200"}}, sdk=sdk)
    t_arm = threading.Thread(target=arm_client.connect, daemon=True)
    t_arm.start()
    assert enter_connect.wait(timeout=2.0)

    t0 = time.monotonic()
    summary = arm_client.config_summary()
    arm_client.disconnect()
    elapsed = time.monotonic() - t0
    assert summary["configured"] is True
    assert elapsed < 0.5
    release_connect.set()
    t_arm.join(timeout=2.0)

    # 2. Slow CoffeeApiClient.login() must not block config_summary().
    enter_login = threading.Event()
    release_login = threading.Event()

    def slow_requester(url, payload, headers, timeout):
        enter_login.set()
        release_login.wait(timeout=5.0)
        return {"code": 200, "result": {"token": "t1", "corpUUID": "c1", "mobile": "139", "expire": 3600}}

    coffee_client = CoffeeApiClient(
        {"coffee": {"account": "u", "password": "p", "equipment_id": 81}},
        requester=slow_requester,
    )
    t_coffee = threading.Thread(target=coffee_client.login, daemon=True)
    t_coffee.start()
    assert enter_login.wait(timeout=2.0)

    t1 = time.monotonic()
    c_summary = coffee_client.config_summary()
    c_elapsed = time.monotonic() - t1
    assert c_summary["configured"] is True
    assert c_elapsed < 0.5
    release_login.set()
    t_coffee.join(timeout=2.0)


def test_coffee_plugin_shutdown_stops_active_order_worker():
    def fake_requester(url, payload, headers, timeout):
        if url.endswith("/user/auth/login"):
            return {"code": 200, "result": {"token": "t1", "corpUUID": "c1", "mobile": "139", "expire": 86400}}
        if url.endswith("/order/place/isBusy"):
            return {"code": 200, "result": {"status": 200}}
        if url.endswith("/armbot/armCafe/makeConfig/queryList"):
            return {"code": 200, "result": [{"makeConfigId": 1, "mcUUID": "mc-1", "goodsName": "美式", "price": 1.0}]}
        if url.endswith("/order/place/create"):
            return {"code": 200, "result": {"orderCode": "ORD-STOP", "orderUUID": "u-stop", "items": [{"otdUUID": "otd-1", "makeConfigId": 1}]}}
        if url.endswith("/order/place/otdstatus"):
            return {"code": 200, "result": {"makeState": "MAKING"}}
        return {"code": 200, "result": {}}

    completions: list[tuple[str, str, dict]] = []
    done_ev = threading.Event()

    def on_notify(action_id, status, result):
        completions.append((action_id, status, result))
        done_ev.set()

    cfg = {
        "coffee": {
            "account": "u",
            "password": "p",
            "equipment_id": 81,
            "order_poll_interval_s": 5.0,
            "poll_interval_s": 60.0,
        }
    }
    ownership = ArmOwnership()
    coffee = CoffeePlugin(cfg, client=CoffeeApiClient(cfg, requester=fake_requester), ownership=ownership, notify=on_notify)
    bundle = DriverBundle([coffee])

    res = bundle.dispatch(
        "coffee_maker",
        {"action": "make", "items": [{"makeConfigId": 1, "goodsName": "美式", "count": 1, "sum": 1.0}]},
    )
    assert res["state"] == "running"
    coffee.response_sent(res["action_id"])
    assert ownership.owner == "coffee_maker"

    # Process-level CoffeePlugin.stop() must wake and exit the active order worker promptly.
    t0 = time.monotonic()
    coffee.stop()
    assert done_ev.wait(timeout=2.0)
    assert time.monotonic() - t0 < 2.0
    assert completions[0][1] == "cancelled"
    assert ownership.owner is None


def test_post_acquire_coffee_busy_race_blocks_arm_motion_and_releases_lease(tmp_path):
    # Simulate coffee_busy_check returning idle before acquire, then busy right after acquire.
    calls = [0]

    def race_busy_check():
        calls[0] += 1
        if calls[0] % 2 == 1:
            return False, ""
        return True, "coffee order started concurrently"

    sdk = FakeEliteSDK(robot_mode=FakeRobotMode.RUNNING)
    cfg = {"arm": {"controller_ip": "192.168.1.200", "teach_data_dir": str(tmp_path)}}
    ownership = ArmOwnership()
    arm = ArmPlugin(cfg, client=ArmClient(cfg, sdk=sdk), ownership=ownership, coffee_busy_check=race_busy_check)
    bundle = DriverBundle([arm])

    # Prepare a trajectory for replay test.
    (tmp_path / "demo.json").write_text(
        json.dumps({"name": "demo", "points_rad": [[0.0] * 6]}),
        encoding="utf-8",
    )

    with pytest.raises(ArmBusyError, match="coffee order started concurrently"):
        bundle.dispatch("arm_control", {"action": "move_j", "j1_deg": 5.0, "confirm_move": True})
    assert ownership.owner is None

    with pytest.raises(ArmBusyError, match="coffee order started concurrently"):
        bundle.dispatch("teach", {"action": "start_freedrive", "trajectory_name": "t1", "confirm_move": True})
    assert ownership.owner is None

    with pytest.raises(ArmBusyError, match="coffee order started concurrently"):
        bundle.dispatch("teach", {"action": "replay", "trajectory_name": "demo", "confirm_move": True})
    assert ownership.owner is None
    arm.stop()


def test_concurrent_coffee_make_rejected_without_overwriting_active_order():
    create_started = threading.Event()
    release_create = threading.Event()
    finish_order = threading.Event()
    create_calls = [0]

    def fake_requester(url, payload, headers, timeout):
        if url.endswith("/login") or "/login" in url:
            return {"code": 200, "result": {"token": "tok", "corpUUID": "c1", "mobile": "139", "expire": 3600}}
        if url.endswith("/order/place/isBusy"):
            return {"code": 200, "result": {"status": 200}}
        if url.endswith("/armbot/armCafe/makeConfig/queryList"):
            return {"code": 200, "result": [{"makeConfigId": 1, "mcUUID": "mc-1", "goodsName": "美式", "price": 1.0}]}
        if url.endswith("/order/place/create"):
            create_calls[0] += 1
            create_started.set()
            assert release_create.wait(timeout=3.0)
            return {
                "code": 200,
                "result": {
                    "orderCode": f"ORD-{create_calls[0]}",
                    "orderUUID": f"u-{create_calls[0]}",
                    "items": [{"otdUUID": f"otd-{create_calls[0]}", "makeConfigId": 1}],
                },
            }
        if url.endswith("/order/place/otdstatus"):
            state = "SUCCESS" if finish_order.is_set() else "MAKING"
            return {"code": 200, "result": {"makeState": state}}
        return {"code": 200, "result": {}}

    completions: list[tuple[str, str, dict]] = []
    done_ev = threading.Event()

    def on_notify(action_id, status, result):
        completions.append((action_id, status, result))
        done_ev.set()

    cfg = {
        "coffee": {
            "account": "u",
            "password": "p",
            "equipment_id": 81,
            "order_poll_interval_s": 0.02,
            "poll_interval_s": 60.0,
        }
    }
    ownership = ArmOwnership()
    coffee = CoffeePlugin(cfg, client=CoffeeApiClient(cfg, requester=fake_requester), ownership=ownership, notify=on_notify)
    bundle = DriverBundle([coffee])
    payload = {"action": "make", "items": [{"makeConfigId": 1, "goodsName": "美式", "count": 1, "sum": 1.0}]}

    first_result: dict = {}
    first_err: list[Exception] = []

    def run_first():
        try:
            first_result.update(bundle.dispatch("coffee_maker", dict(payload)))
        except Exception as exc:
            first_err.append(exc)

    t1 = threading.Thread(target=run_first, daemon=True)
    t1.start()
    assert create_started.wait(timeout=3.0)

    # A second concurrent make while the first is still submitting must be rejected
    # before calling create_order or overwriting ownership/_active_order.
    with pytest.raises(ArmBusyError, match="coffee_maker"):
        bundle.dispatch("coffee_maker", dict(payload))

    release_create.set()
    t1.join(timeout=3.0)
    assert not first_err
    assert first_result["order_code"] == "ORD-1"
    assert create_calls[0] == 1
    coffee.response_sent(first_result["action_id"])

    # A second make while the first order is actively polling must also be rejected.
    with pytest.raises(ArmBusyError, match="coffee_maker"):
        bundle.dispatch("coffee_maker", dict(payload))
    assert create_calls[0] == 1

    status = bundle.dispatch("coffee_maker", {"action": "status"})
    assert status["active_order"]["order_code"] == "ORD-1"

    # Once the first order finishes, ownership is cleanly released.
    finish_order.set()
    assert done_ev.wait(timeout=3.0)
    assert completions[0][1] == "completed"
    assert completions[0][2]["order_code"] == "ORD-1"
    assert ownership.owner is None
    coffee.stop()


def test_task_play_rejects_second_call_while_task_active():
    sdk = FakeEliteSDK(robot_mode=FakeRobotMode.RUNNING)
    cfg = {"arm": {"controller_ip": "192.168.1.200"}}
    ownership = ArmOwnership()
    arm_client = ArmClient(cfg, sdk=sdk)
    arm = ArmPlugin(cfg, client=arm_client, ownership=ownership)
    bundle = DriverBundle([arm])

    res = bundle.dispatch("arm_control", {"action": "task_play", "confirm_move": True})
    assert res["state"] == "running"
    assert sdk.state["play_program_calls"] == 1
    assert ownership.owner == "arm_control"

    # A second task_play while the controller task lease is held must be rejected
    # without triggering another Dashboard.playProgram() call.
    with pytest.raises(ArmBusyError):
        bundle.dispatch("arm_control", {"action": "task_play", "confirm_move": True})
    assert sdk.state["play_program_calls"] == 1
    assert ownership.owner == "arm_control"

    # After task_stop releases the lease, task_play is allowed again.
    bundle.dispatch("arm_control", {"action": "task_stop"})
    assert ownership.owner is None
    res2 = bundle.dispatch("arm_control", {"action": "task_play", "confirm_move": True})
    assert res2["state"] == "running"
    assert sdk.state["play_program_calls"] == 2
    arm.stop()


def test_coffee_cloud_error_body_not_leaked_in_status_or_busy_reason(monkeypatch):
    import io
    from urllib.error import HTTPError
    import elite_robots.armcafe.coffee_client as coffee_client_mod

    secret_sentinel = "INTERNAL_CLOUD_SECRET_998877"
    raw_body = (secret_sentinel + chr(0) + chr(27) + "[31m" + chr(13) + chr(10) + "stacktrace-line").encode("utf-8")

    def fake_urlopen(req, timeout=None):
        url = req.full_url
        if url.endswith("/user/auth/login"):
            body = json.dumps(
                {"code": 200, "result": {"token": "t1", "corpUUID": "c1", "mobile": "13900000000", "expire": 86400}}
            ).encode("utf-8")
            class _Resp:
                def __enter__(self):
                    return self
                def __exit__(self, *args):
                    return False
                def read(self):
                    return body
            return _Resp()
        raise HTTPError(url, 502, "Bad Gateway", hdrs={}, fp=io.BytesIO(raw_body))

    monkeypatch.setattr(coffee_client_mod, "urlopen", fake_urlopen)

    cfg = {"coffee": {"account": "u", "password": "p", "equipment_id": 81, "poll_interval_s": 60.0}}
    ownership = ArmOwnership()
    client = CoffeeApiClient(cfg)
    coffee = CoffeePlugin(cfg, client=client, ownership=ownership, notify=lambda *_: None)
    bundle = DriverBundle([coffee])

    status_res = bundle.dispatch("coffee_state", {"action": "status"})
    serialized_status = json.dumps(status_res, ensure_ascii=False)
    assert secret_sentinel not in serialized_status
    msg = status_res["machine"]["message"]
    for ch in (chr(0), chr(27), chr(13), chr(10)):
        assert ch not in msg
    assert msg == "CoffeeApiError(code=502)"

    busy, reason = coffee.is_machine_busy()
    assert busy is True
    assert secret_sentinel not in reason
    assert "CoffeeApiError(code=502)" in reason
    coffee.stop()


def test_coffee_cards_require_shared_credentials_and_login_to_start():
    login_calls = []

    def fake_requester(url, payload, headers, timeout):
        if url.endswith("/user/auth/login"):
            login_calls.append((payload.get("account"), payload.get("password")))
            if payload.get("account") == "good_user" and payload.get("password") == "good_pass":
                return {
                    "code": 200,
                    "result": {"token": "tok_ok", "corpUUID": "corp_ok", "mobile": "13800138000", "expire": 86400},
                }
            return {"code": 401, "message": "invalid credentials"}
        if url.endswith("/order/place/isBusy"):
            return {"code": 200, "result": {"status": 200}}
        return {"code": 200, "result": {}}

    ownership = ArmOwnership()
    coffee_client = CoffeeApiClient({"coffee": {"equipment_id": 81, "poll_interval_s": 60.0}}, requester=fake_requester)
    coffee = CoffeePlugin({"coffee": {"poll_interval_s": 60.0}}, client=coffee_client, ownership=ownership)
    arm = ArmPlugin({}, client=ArmClient({}, sdk=FakeEliteSDK()), ownership=ownership, coffee_busy_check=coffee.is_machine_busy)
    bundle = DriverBundle([coffee, arm])

    try:
        # Container startup without credentials leaves coffee cards idle and does not start poller.
        coffee.start()
        assert coffee._poll_thread is None
        assert bundle.dispatch("coffee_state", {"action": "info"})["state"] == "idle"
        assert bundle.dispatch("coffee_maker", {"action": "info"})["state"] == "idle"

        # Starting coffee cards without credentials fails and keeps them idle.
        with pytest.raises(ValueError, match="account and password"):
            bundle.dispatch("coffee_state", {"action": "start"})
        with pytest.raises(ValueError, match="account and password"):
            bundle.dispatch("coffee_maker", {"action": "start"})
        assert coffee._poll_thread is None
        assert bundle.dispatch("coffee_state", {"action": "info"})["state"] == "idle"
        assert bundle.dispatch("coffee_maker", {"action": "info"})["state"] == "idle"

        # Arm cards do not require coffee credentials to start.
        assert bundle.dispatch("joints", {"action": "start"})["state"] == "running"
        assert bundle.dispatch("motor_power", {"action": "start"})["state"] == "ready"
        assert bundle.dispatch("joints", {"action": "stop"})["state"] == "idle"
        assert bundle.dispatch("motor_power", {"action": "stop"})["state"] == "idle"

        # Invalid credentials configured via coffee_maker fail login on start and stay idle.
        bundle.dispatch("coffee_maker", {"action": "config", "account": "bad_user", "password": "bad_pass"})
        with pytest.raises(Exception, match="login failed"):
            bundle.dispatch("coffee_maker", {"action": "start"})
        with pytest.raises(Exception, match="login failed"):
            bundle.dispatch("coffee_state", {"action": "start"})
        assert coffee._poll_thread is None
        assert bundle.dispatch("coffee_maker", {"action": "info"})["state"] == "idle"
        assert bundle.dispatch("coffee_state", {"action": "info"})["state"] == "idle"

        # Valid credentials configured once on coffee_maker (shared config) unlock both cards.
        bundle.dispatch("coffee_maker", {"action": "config", "account": "good_user", "password": "good_pass"})
        res_maker = bundle.dispatch("coffee_maker", {"action": "start"})
        assert res_maker["state"] == "ready"
        assert bundle.dispatch("coffee_maker", {"action": "info"})["state"] == "ready"

        res_state = bundle.dispatch("coffee_state", {"action": "start"})
        assert res_state["state"] == "running"
        assert coffee._poll_thread is not None
        assert bundle.dispatch("coffee_state", {"action": "info"})["state"] == "running"
        assert ("good_user", "good_pass") in login_calls
    finally:
        arm.stop()
        coffee.stop()
def test_coffee_default_base_url_is_qarmbot(monkeypatch):
    from elite_robots.armcafe.coffee_client import DEFAULT_BASE_URL

    monkeypatch.delenv("ARMCAFE_API_BASE_URL", raising=False)
    assert DEFAULT_BASE_URL == "https://coffee.qarmbot.cn/api"
    assert CoffeeApiClient({}).base_url == "https://coffee.qarmbot.cn/api"
    schema = CoffeePlugin._shared_config_schema()
    assert schema["properties"]["base_url"]["default"] == "https://coffee.qarmbot.cn/api"


def test_coffee_live_menu_schema_resolution_and_make():
    created_orders = []

    def fake_requester(url, payload, headers, timeout):
        if url.endswith("/user/auth/login"):
            return {
                "code": 200,
                "result": {"token": "tok_live", "corpUUID": "corp_live", "mobile": "13800138000", "expire": 86400},
            }
        if url.endswith("/order/place/isBusy"):
            return {"code": 200, "result": {"status": 200}}
        if url.endswith("/armbot/armCafe/makeConfig/queryList"):
            return {
                "code": 200,
                "result": [
                    {
                        "id": 3124,
                        "equipmentId": 12,
                        "mcUUID": "mc_tulip_latte",
                        "name": "hot_milk_coffee",
                        "nameCn": "郁金香拿铁",
                        "state": 1,
                        "price": 18.5,
                    },
                    {
                        "id": 3125,
                        "equipmentId": 12,
                        "mcUUID": "mc_americano",
                        "name": "iced_americano",
                        "nameCn": "冰美式",
                        "state": 1,
                        "price": 12.0,
                    },
                ],
            }
        if url.endswith("/order/place/create"):
            created_orders.append(payload)
            return {
                "code": 200,
                "result": {
                    "orderCode": "ORD_LIVE_1",
                    "orderUUID": "uuid_live_1",
                    "items": [{"otdUUID": "otd_live_1"}],
                },
            }
        if url.endswith("/order/place/otdstatus"):
            return {"code": 200, "result": {"makeState": "SUCCESS"}}
        return {"code": 200, "result": {}}

    cfg = {
        "coffee": {
            "account": "u",
            "password": "p",
            "equipment_id": 12,
            "order_poll_interval_s": 0.02,
        }
    }
    done = threading.Event()
    client = CoffeeApiClient(cfg, requester=fake_requester)
    coffee = CoffeePlugin(cfg, client=client, notify=lambda *_: done.set())
    bundle = DriverBundle([coffee])
    try:
        res = bundle.dispatch(
            "coffee_maker",
            {
                "action": "make",
                "items": [
                    {"goodsName": "郁金香拿铁", "count": 1},
                    {"name": "iced_americano", "count": 2},
                    {"makeConfigId": 3124, "count": 1},
                ],
            },
        )
        assert res["state"] == "running"
        coffee.response_sent(res["action_id"])
        assert done.wait(timeout=2.0)
        assert len(created_orders) == 1
        items = created_orders[0]["items"]
        assert items == [
            {
                "makeConfigId": 3124,
                "mcUUID": "mc_tulip_latte",
                "goodsName": "郁金香拿铁",
                "count": 1,
                "price": 18.5,
                "sum": 18.5,
            },
            {
                "makeConfigId": 3125,
                "mcUUID": "mc_americano",
                "goodsName": "冰美式",
                "count": 2,
                "price": 12.0,
                "sum": 24.0,
            },
            {
                "makeConfigId": 3124,
                "mcUUID": "mc_tulip_latte",
                "goodsName": "郁金香拿铁",
                "count": 1,
                "price": 18.5,
                "sum": 18.5,
            },
        ]
        assert created_orders[0]["totalPrice"] == 61.0
    finally:
        coffee.stop()


def test_coffee_equipment_id_auto_discovery_and_config_error():
    query_page_calls = []
    equipment_list = [{"id": 12, "sn": "CA2-TEST-001"}]

    def fake_requester(url, payload, headers, timeout):
        if url.endswith("/user/auth/login"):
            return {
                "code": 200,
                "result": {"token": "tok_auto", "corpUUID": "corp_auto", "mobile": "13800138000", "expire": 86400},
            }
        if url.endswith("/armCafe/equipment/queryPage"):
            query_page_calls.append(payload)
            return {"code": 200, "result": {"list": list(equipment_list)}}
        if url.endswith("/order/place/isBusy"):
            return {"code": 200, "result": {"status": 200, "equipmentId": payload.get("equipmentId")}}
        return {"code": 200, "result": {}}

    # Case 1: single equipment auto-discovered and cached, then reset on credential switch.
    cfg = {"coffee": {"account": "u1", "password": "p1", "equipment_id": 0, "poll_interval_s": 60.0}}
    client = CoffeeApiClient(cfg, requester=fake_requester)
    coffee = CoffeePlugin(cfg, client=client, notify=lambda *_: None)
    bundle = DriverBundle([coffee])
    try:
        st1 = bundle.dispatch("coffee_state", {"action": "status"})
        assert st1["machine"]["status"] == 200
        assert client.equipment_id == 12
        assert len(query_page_calls) == 1

        # Second call reuses cached equipment_id without re-querying equipment list.
        st2 = bundle.dispatch("coffee_state", {"action": "status"})
        assert st2["machine"]["status"] == 200
        assert len(query_page_calls) == 1

        # Switching account clears auto-discovered equipment_id so multiple devices return 409 config_error.
        equipment_list[:] = [{"id": 12}, {"id": 13}]
        bundle.dispatch("coffee_maker", {"action": "config", "account": "u2", "password": "p2"})
        assert client.equipment_id == 0

        st_multi = bundle.dispatch("coffee_state", {"action": "status"})
        assert st_multi["machine"]["status"] == 409
        assert st_multi["machine"]["status_label"] == "config_error"
        assert st_multi["machine"]["idle"] is False
        assert st_multi["machine"]["unknown"] is True
        assert st_multi["machine"]["message"] == "CoffeeApiError(code=409)"

        busy, reason = coffee.is_machine_busy()
        assert busy is True
        assert "CoffeeApiError(code=409)" in reason

        # Zero equipments also yields 409 config_error and fail-closed arm gating.
        equipment_list[:] = []
        st_none = bundle.dispatch("coffee_state", {"action": "status"})
        assert st_none["machine"]["status"] == 409
        assert st_none["machine"]["status_label"] == "config_error"
        busy_none, reason_none = coffee.is_machine_busy()
        assert busy_none is True
        assert "CoffeeApiError(code=409)" in reason_none
    finally:
        coffee.stop()
