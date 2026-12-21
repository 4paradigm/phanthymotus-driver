"""No CAN device or controller commands needed."""
from concurrent.futures import ThreadPoolExecutor
import threading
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
    times = {i: now for i in (0x2A1, 0x2A5, 0x2A6, 0x2A7, *range(0x261, 0x267))}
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
    result = bundle.dispatch("health_check", {"action": "summary"})
    assert result["ready"] and result["fresh"]
    assert result["motors"][5]["bus_voltage_v"] == 24.2
    assert len(result["frame_age_ms"]) == 10
    assert result["firmware"] is None
    bundle.stop_all()
    assert runtime.motion_enabled and not runtime.closed
    runtime.factory.assert_not_called()


def test_busy_stale_and_disconnected():
    runtime, card = setup_card()
    with ThreadPoolExecutor(max_workers=1) as pool:
        with runtime.connection_lock:
            result = pool.submit(card.summary).result(timeout=1)
            assert not result["ready"] and "Connection changing" in result["blockers"][0]
    runtime.driver.arm.frame_times[0x262] -= 1
    result = card.summary()
    assert not result["ready"] and not result["fresh"] and result["motors"] is None
    runtime.driver = None
    assert not card.summary()["connected"]
    runtime.factory.assert_not_called()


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
