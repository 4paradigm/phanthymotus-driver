"""No CAN device or controller commands needed."""
from concurrent.futures import ThreadPoolExecutor
import threading
import pytest
import time
from types import SimpleNamespace as NS
from unittest.mock import Mock

from agilex.piper.arm import GripperState, PiperDriver
from agilex.piper.health_check import HealthCheck
from agilex.piper.runtime import PiperRuntime
from common.vendor_runtime import DriverBundle


def setup_card():
    runtime = PiperRuntime({"can_interface": "can_a"}, driver_factory=Mock(side_effect=AssertionError))
    runtime.motion_enabled = True
    driver = PiperDriver()
    runtime.driver = driver
    now = time.time()
    times = {i: now for i in (*range(0x2A1, 0x2A8), *range(0x261, 0x267))}
    class Normal(int):
        def __str__(self):
            return "NORMAL"

    status = NS(_ctrl_mode="CAN_CTRL", _arm_status=Normal(0), _teach_status="DISABLED", _err_code=0)
    motors = NS(time_stamp=now)
    for i in range(1, 7):
        flags = NS(voltage_too_low=False, motor_overheating=False, driver_overcurrent=False,
                   driver_overheating=False, collision_status=False, driver_error_status=False,
                   stall_status=False)
        setattr(motors, f"motor_{i}", NS(can_id=0x260+i, motor_temp=30, foc_temp=32, vol=242, foc_status=flags))
    joints = NS(**{f"joint_{i}": 0 for i in range(1, 7)})
    driver.arm = NS(GetPiperFirmwareVersion=lambda: None, frame_times=times, frame_lock=threading.Lock(),
                    GetArmJointMsgs=lambda: NS(time_stamp=now, joint_state=joints),
                    GetArmStatus=lambda: NS(time_stamp=now, arm_status=status),
                    GetArmLowSpdInfoMsgs=lambda: motors,
                    GetArmEnableStatus=lambda: [True]*6)
    driver.get_gripper = lambda: GripperState(10, 0, True, 0, now)
    return runtime, HealthCheck(runtime)


def test_health_check_read_only():
    runtime, card = setup_card()
    bundle = DriverBundle([card])
    bundle.start_all()
    def call(action, **kwargs):
        return bundle.dispatch("health_check", {"action": action, **kwargs})

    assert call("info", input_topic="") == {"state": "ready"}
    with pytest.raises(ValueError):
        call("info", input_topic="/unexpected")
    assert call("stop") == {"state": "idle"}
    assert call("start") == call("info") == {"state": "ready"}
    with pytest.raises(ValueError):
        call("summary", unexpected=True)
    result = call("summary")
    assert result["ready"] and result["fresh"]
    assert result["motors"][5]["bus_voltage_v"] == 24.2
    assert len(result["frame_age_ms"]) == 13
    assert result["firmware"] is None
    assert call("stop") == call("stop") == call("info") == {"state": "idle"}
    bundle.stop_all()
    assert runtime.motion_enabled and not runtime.closed
    runtime.factory.assert_not_called()


def test_busy_stale_and_disconnected():
    runtime, card = setup_card()
    keys = card.summary().keys()
    with ThreadPoolExecutor(max_workers=1) as pool:
        with runtime.connection_lock:
            result = pool.submit(card.summary).result(timeout=1)
            assert result.keys() == keys
            assert not result["ready"] and "Connection changing" in result["blockers"][0]
    runtime.driver.arm.frame_times[0x262] -= 1
    result = card.summary()
    assert not result["ready"] and not result["fresh"] and result["motors"] is None
    runtime.driver = None
    assert not card.summary()["connected"]
    assert card.summary().keys() == keys
    runtime.factory.assert_not_called()


def test_future_frame_and_teaching_block_readiness():
    runtime, card = setup_card()
    sdk = runtime.driver.arm
    sdk.GetArmStatus().arm_status._teach_status = "RECORDING"
    assert "Teaching recording" in card.summary()["blockers"][0]
    sdk.frame_times[0x261] += .3
    assert not card.summary()["fresh"]
    # Existing control reads retain their clock-skew tolerance.
    assert runtime.driver.get_state().teach_status == "RECORDING"


def test_faults_and_permission_are_independent():
    runtime, card = setup_card()
    runtime.motion_enabled = False
    assert not card.summary()["ready"]
    runtime.motion_enabled = True
    runtime.driver.arm.GetArmLowSpdInfoMsgs().motor_3.foc_status.stall_status = True
    result = card.summary()
    assert not result["ready"] and result["motor_faults"] == ["J3:stall_status"]
    runtime.driver.get_gripper = lambda: GripperState(10, 0, True, 0, 0)
    assert card.summary()["gripper"] is None


@pytest.mark.parametrize("frame", [0x2A2, 0x2A3, 0x2A4])
def test_stale_pose_blocks_diagnostics_without_changing_joint_reads(frame):
    runtime, card = setup_card()
    runtime.driver.arm.frame_times[frame] -= 1
    assert runtime.driver.get_state().joints_deg == (0,) * 6
    result = card.summary()
    assert not result["fresh"] and not result["ready"]


def test_disabled_gripper_is_informational_but_fault_blocks():
    runtime, card = setup_card()
    runtime.driver.get_gripper = lambda: GripperState(10, 0, False, 0, time.time())
    result = card.summary()
    assert result["ready"] and not result["gripper"]["enabled"]
    runtime.driver.get_gripper = lambda: GripperState(10, 0, False, 1, time.time())
    assert not card.summary()["ready"]


def test_sdk_low_speed_units():
    sdk = pytest.importorskip("piper_sdk.piper_msgs.msg_v2.feedback.arm_feedback_low_spd")
    runtime, card = setup_card()
    runtime.driver.arm.GetArmLowSpdInfoMsgs().motor_1 = sdk.ArmMsgFeedbackLowSpd(
        can_id=0x261, vol=247, foc_temp=34, motor_temp=29)
    row = card.summary()["motors"][0]
    assert (row["bus_voltage_v"], row["driver_temp_c"], row["motor_temp_c"]) == (24.7, 34, 29)
