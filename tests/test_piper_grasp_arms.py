"""Exercise preview arm selection without a CAN device or motion commands."""

import time
from types import SimpleNamespace as NS
from unittest.mock import Mock

import pytest

pytest.importorskip("cv2")

from test_piper_grasp_card import setup_case

from agilex.piper.arm import ArmState, GripperState
from agilex.piper.grasp_anything.card import GraspPreview


def dual(default="right"):
    p, _, state, _ = setup_case()
    state["can_interface"] = "can_a"
    p.runtime.config["can_interface"] = "can_a"
    p.runtime.gate = NS(locked=lambda: False)
    receiver = Mock(spec=["connect", "get_state", "get_gripper", "joint_bounds_deg", "close"])
    receiver.get_state.side_effect = lambda: ArmState(
        (26, 55, -65, 18, 50, -12), (True,) * 6, "CAN_CTRL", "NORMAL", "STOP", 0, time.time()
    )
    receiver.get_gripper.side_effect = lambda: GripperState(25, 0.02, True, 0, time.time())
    receiver.joint_bounds_deg.return_value = [[-180, 180]] * 6
    p.runtime.factory = Mock(return_value=receiver)
    p.cfg.update(
        default_arm=default, calibration_arm="right", arm_interfaces={"left": "can_b", "right": "can_a"}
    )
    return GraspPreview(p.runtime, p.camera, p.cfg), receiver


def test_config_switch_keeps_runtime_and_invalidates_old_observation():
    p, receiver = dual()
    schema = p.get_tool()["configSchema"]["properties"]["arm"]
    assert schema["enum"] == ["right", "left"] and schema["default"] == "right"
    right = p.dispatch("read_arm", {})
    assert right["can_interface"] == "can_a" and right["gripper"]["width_mm"] == 12
    key = p.dispatch("observe", {})["observation_id"]
    assert p.dispatch("config", {"arm": "left"})["ok"]
    assert (
        p.dispatch("preview", {"observation_id": key, "target_id": 1})["reason"] == "UNKNOWN_OBSERVATION"
    )
    assert "base_from_camera" in p.dispatch("info", {})["missing_configuration"]
    assert p.dispatch("observe", {})["state"] == "REJECTED"
    p.runtime.factory.assert_not_called()
    left = p.dispatch("read_arm", {})
    assert left["can_interface"] == "can_b" and left["gripper"]["width_mm"] == 25
    assert not left["executed"] and not left["executable"]
    p.runtime.factory.assert_called_once_with("can_b")
    p.dispatch("config", {"arm": "right"})
    receiver.close.assert_called_once()
    assert (
        p.runtime.config["can_interface"] == "can_a"
        and p.dispatch("read_arm", {})["gripper"]["width_mm"] == 12
    )


def test_left_plan_has_separate_calibration_and_start():
    p, receiver = dual()
    p.cfg["arm_calibrations"] = {
        "left": {k: p.cfg[k] for k in ("tcp_mm", "base_from_camera", "table_z_mm", "opening_mm")}
    }
    p.cfg["arm_calibrations"]["left"]["calibration_id"] = "left-base"
    obs = p.dispatch("observe", {"arm": "left"})
    assert obs["arm"] == "left" and obs["calibration_id"] == "left-base"
    result = p.dispatch("preview", {"observation_id": obs["observation_id"], "target_id": 1})
    assert result["state"] == "PREVIEW" and result["can_interface"] == "can_b"
    assert result["path"][0]["width_mm"] == 25
    receiver.connect.assert_called_once()
    p.stop()
    receiver.close.assert_called_once()


def test_no_fallback_to_wrong_arm():
    p, receiver = dual("left")
    assert "tcp_mm" in p.dispatch("info", {})["missing_configuration"]
    receiver.connect.side_effect = OSError("offline")
    assert p.dispatch("read_arm", {})["reason"] == "ARM_FEEDBACK_UNAVAILABLE"
    receiver.close.assert_called_once()
    assert p.dispatch("config", {"arm": "can0"})["reason"] == "INVALID_ARM"
    assert p.dispatch("info", {})["arm"] == "left"


def test_wrong_shared_bus_rejected():
    p, _ = dual()
    p.runtime.read_monitor_snapshot = lambda: {"can_interface": "can_b"}
    assert p.dispatch("read_arm", {})["reason"] == "ARM_INTERFACE_MISMATCH"
