import threading
import time

import pytest

from common.vendor_runtime import DriverBundle
from rokae.helios.arm_gesture import ArmGesture
from rokae.helios.arm_teach import ArmTeach
from test_helios_arm_teach import Robot


@pytest.fixture
def rig(tmp_path):
    robot = Robot()
    completed = threading.Event()
    results = []

    async def completion(result):
        results.append(result)
        completed.set()

    config = {"state_url": "ws://localhost/ws"}
    options = {"store_path": tmp_path / "teach.db", "connect": robot.connect,
               "motion_gate": threading.Lock(), "completion": completion}
    gesture = ArmGesture(config, **options)
    teach = ArmTeach(config, **options)
    bundle = DriverBundle([gesture, teach])
    for name, angle in (("prepare", 15), ("wave_a", 20), ("wave_b", 25),
                        ("raised", 30), ("arm_gesture_reset", 9)):
        teach.store.record("right", name, [angle] * 7)
    teach.store.save_sequence("right", "arm_gesture_welcome",
                              ["prepare", "wave_a", "wave_b", "prepare", "arm_gesture_reset"])
    teach.store.save_sequence("right", "arm_gesture_raise",
                              ["prepare", "raised", "prepare", "arm_gesture_reset"])

    def call(action, **fields):
        return bundle.dispatch("arm_gesture", {"action": action, **fields})

    yield robot, teach, bundle, call, completed, results
    bundle.stop_all()


def test_gesture_validates_before_connecting(rig):
    robot, _, bundle, call, _, _ = rig
    definition = next(tool for tool in bundle.get_all_tools() if tool["name"] == "arm_gesture")
    assert definition["inputSchema"]["x-completion"]["actions"] == ["welcome", "raise", "reset"]
    assert definition["inputSchema"]["x-hooks"]["on_interrupt_motion"]["action"] == "cancel"
    with pytest.raises(ValueError, match="confirm=true"):
        call("welcome", confirm=1)
    with pytest.raises(ValueError, match="cycles"):
        call("welcome", confirm=True, cycles=True)
    with pytest.raises(ValueError, match="speed_pct"):
        call("raise", confirm=True, speed_pct=float("nan"))
    with pytest.raises(ValueError, match="arm_gesture_raise"):
        call("raise", side="left", confirm=True)
    assert not robot.calls


def test_wave_repeats_only_sweep_and_cancel_releases_motion_gate(rig):
    robot, teach, bundle, call, completed, results = rig
    accepted = call("welcome", cycles=3, confirm=True, speed_pct=7)
    assert robot.started.wait(2)
    assert robot.track["part"] == 2
    assert robot.track["speed_scale"] == pytest.approx(0.07)
    assert [p["joints"][0] for p in robot.track["waypoints"]] == [15, 20, 25, 20, 25, 20, 25, 15, 9]
    with pytest.raises(RuntimeError, match="会话"):
        teach.dispatch("begin_drag", {"side": "left", "confirm": True})
    assert call("cancel")["state"] == "cancelled"
    assert robot.released.is_set() and not teach.motion_gate.locked()
    assert ("robot/halt", {"part": 2, "brake_level": 0}) in robot.calls
    assert not completed.is_set()
    bundle.action_response_sent(accepted["action_id"])
    assert completed.wait(2)
    assert results[0]["action_id"] == accepted["action_id"]
    assert results[0]["state"] == "cancelled"


@pytest.mark.parametrize(("action", "angles"), [("raise", [15, 30, 15, 9]), ("reset", [9])])
def test_raise_and_reset_complete(rig, action, angles):
    robot, _, bundle, call, completed, results = rig
    robot.angles["right"] = [8.0] * 7
    accepted = call(action, confirm=True)
    bundle.action_response_sent(accepted["action_id"])
    assert robot.started.wait(2)
    assert [point["joints"][0] for point in robot.track["waypoints"]] == angles
    deadline = time.monotonic() + 2
    while "waypoint_index" not in call("status") and time.monotonic() < deadline:
        time.sleep(0.01)
    assert "waypoint_index" in call("status")
    robot.finish.set()
    assert completed.wait(2)
    assert results[0]["state"] == "completed"
    assert call("status")["last_operation"]["operation"] == action


def test_waypoint_outside_live_limits_is_never_sent(rig):
    robot, _, bundle, call, completed, results = rig
    robot.limits = 24
    accepted = call("welcome", confirm=True)
    bundle.action_response_sent(accepted["action_id"])
    assert completed.wait(2)
    assert results[0]["state"] == "error"
    assert "软限位" in results[0]["message"]
    assert not any(method == "robot/load_joint_waypoints" for method, _ in robot.calls)
