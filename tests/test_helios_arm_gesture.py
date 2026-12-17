import json
import threading
import time

import pytest

from common.vendor_runtime import DriverBundle
from rokae.helios import arm_gesture
from rokae.helios.arm_gesture import ArmGesture, export_presets
from rokae.helios.arm_teach import ArmTeach
from rokae.helios.joint_move import DISPLAY_SOFT_LIMITS_DEG
from rokae.helios.teach_inex import PLAY_TIMEOUT, TeachSession
from test_helios_arm_teach import Robot


@pytest.fixture
def rig(tmp_path, monkeypatch):
    monkeypatch.setenv("HELIOS_ARM_GESTURE_PRESETS_ENABLED", "1")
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

    def call(action, side="right", **fields):
        return bundle.dispatch("arm_gesture", {"action": action, "side": side, **fields})

    yield robot, teach, bundle, call, completed, results
    bundle.stop_all()


def wait_for_waypoint(call):
    deadline = time.monotonic() + 2
    while "waypoint_index" not in call("status") and time.monotonic() < deadline:
        time.sleep(0.01)
    assert "waypoint_index" in call("status")


def test_gesture_validates_before_connecting(rig, tmp_path, monkeypatch):
    monkeypatch.setattr(arm_gesture, "PRESETS_PATH", tmp_path / "missing-presets.json")
    robot, _, bundle, call, _, _ = rig
    definition = next(tool for tool in bundle.get_all_tools() if tool["name"] == "arm_gesture")
    schema = definition["inputSchema"]
    assert schema["x-completion"] == {"actions": ["welcome", "raise", "reset"], "timeout": 3330}
    assert {hook["action"] for hook in schema["x-hooks"].values()} == {"cancel"}
    for action in ("welcome", "raise", "reset"):
        assert "side" in schema["x-action-params"][action]["required"]
        with pytest.raises(ValueError, match="side"):
            bundle.dispatch("arm_gesture", {"action": action, "confirm": True})
    assert call("cancel") == {"state": "idle", "message": "本卡当前没有正在执行的手势"}
    with pytest.raises(ValueError, match="confirm=true"):
        call("welcome", confirm=1)
    with pytest.raises(ValueError, match="cycles"):
        call("welcome", confirm=True, cycles=True)
    with pytest.raises(ValueError, match="speed_pct"):
        call("raise", confirm=True, speed_pct=float("nan"))
    with pytest.raises(ValueError, match="arm_gesture_raise"):
        call("raise", side="left", confirm=True)
    assert not robot.calls


def test_wave_repeats_only_sweep_and_cancel_releases_motion_gate(rig, monkeypatch):
    robot, teach, bundle, call, completed, results = rig
    move_path = TeachSession.move_path
    budgets = []

    async def observe_budget(session, *args, timeout):
        budgets.append(timeout)
        return await move_path(session, *args, timeout=timeout)

    monkeypatch.setattr(TeachSession, "move_path", observe_budget)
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
    assert budgets == [3 * PLAY_TIMEOUT]
    assert results[0]["action_id"] == accepted["action_id"]
    assert results[0]["state"] == "cancelled"
    assert results[0]["source"] == "local"


@pytest.mark.parametrize(("action", "length", "cycles", "expected"), [
    ("welcome", 12, 5, (48, 3000)),
    ("raise", 55, 1, (55, 3300)),
])
def test_long_gesture_budget_uses_expanded_waypoints(rig, monkeypatch, action, length, cycles, expected):
    _, teach, bundle, call, completed, results = rig
    teach.store.save_sequence("right", f"arm_gesture_{action}", ["prepare"] * (length - 1) + ["arm_gesture_reset"])
    observed = []

    async def observe_path(session, points, speed, blend, cancelled, report, *, timeout):
        observed.append((len(points), timeout))
        return {"state": "completed"}

    monkeypatch.setattr(TeachSession, "move_path", observe_path)
    accepted = call(action, cycles=cycles, confirm=True)
    bundle.action_response_sent(accepted["action_id"])
    assert completed.wait(2)
    assert results[0]["state"] == "completed"
    assert observed == [expected]


def test_gesture_rejects_excess_waypoints_before_connecting(rig):
    robot, teach, _, call, _, _ = rig
    teach.store.save_sequence("right", "arm_gesture_raise", ["prepare"] * 55 + ["arm_gesture_reset"])

    with pytest.raises(ValueError, match="路点不能超过 55"):
        call("raise", confirm=True)
    assert not robot.calls


@pytest.mark.parametrize(("action", "angles"), [("raise", [15, 30, 15, 9]), ("reset", [9])])
def test_raise_and_reset_complete(rig, action, angles):
    robot, _, bundle, call, completed, results = rig
    robot.angles["right"] = [8.0] * 7
    accepted = call(action, confirm=True, speed_pct=50)
    bundle.action_response_sent(accepted["action_id"])
    assert robot.started.wait(2)
    assert robot.track["speed_scale"] == 0.5
    assert [point["joints"][0] for point in robot.track["waypoints"]] == angles
    wait_for_waypoint(call)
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


def test_export_includes_only_supported_gestures_in_taught_order(rig):
    _, teach, _, _, _, _ = rig
    teach.store.record("right", "unrelated", [0] * 7)
    right = teach.store.list("right")
    for name in right["points"]:
        teach.store.record("left", name, [7] * 7)
    for name, points in right["sequences"].items():
        teach.store.save_sequence("left", name, points)
    original = teach.store.path.read_bytes()

    presets = export_presets(teach.store.path)

    assert teach.store.path.read_bytes() == original
    assert set(presets) == {"left", "right"}
    assert set(presets["right"]) == {"welcome", "raise", "reset"}
    assert [point["name"] for point in presets["right"]["welcome"]] == right["sequences"]["arm_gesture_welcome"]
    assert presets["left"]["reset"] == [{"name": "arm_gesture_reset", "joints_deg": [7] * 7}]
    assert "unrelated" not in json.dumps(presets)


def test_bundle_uses_presets_for_empty_arm_and_keeps_local_override(rig, tmp_path, monkeypatch):
    robot, _, bundle, call, completed, results = rig
    presets = tmp_path / "arm_gesture_presets.json"
    presets.write_text(json.dumps({
        "left": {"reset": [{"name": "arm_gesture_reset", "joints_deg": [1] * 7}]},
        "right": {"reset": [{"name": "arm_gesture_reset", "joints_deg": [2] * 7}]},
    }))
    monkeypatch.setattr(arm_gesture, "PRESETS_PATH", presets)

    for side, source in (("left", "preset"), ("right", "local")):
        completed.clear()
        accepted = call("reset", side=side, confirm=True)
        assert accepted["source"] == source
        bundle.action_response_sent(accepted["action_id"])
        assert completed.wait(2)
        assert results[-1]["state"] == "completed"
        assert results[-1]["already_at_target"] is True
        assert results[-1]["source"] == call("status")["last_operation"]["source"] == source
    assert not robot.started.is_set()


@pytest.mark.parametrize("action", ["welcome", "raise", "reset"])
def test_presets_reject_speeds_above_five_percent(rig, action):
    robot, _, _, call, _, _ = rig

    with pytest.raises(ValueError, match="镜像预设的 speed_pct 不得超过 5"):
        call(action, side="left", confirm=True, speed_pct=5.01)
    assert not robot.calls


@pytest.mark.parametrize("value", [None, "", "/tmp/helios-gesture-validation.db"])
def test_teaching_db_uses_one_default_and_accepts_deployment_override(monkeypatch, value):
    if value is None:
        monkeypatch.delenv("HELIOS_TEACH_DB", raising=False)
    else:
        monkeypatch.setenv("HELIOS_TEACH_DB", value)
    gesture = ArmGesture({"state_url": "ws://localhost/ws"})
    assert str(gesture.store.path) == (value or "/var/lib/helios-teach/points.db")


def test_presets_require_an_explicit_deployment_opt_in(tmp_path, monkeypatch):
    monkeypatch.delenv("HELIOS_ARM_GESTURE_PRESETS_ENABLED", raising=False)
    gesture = ArmGesture({"state_url": "ws://localhost/ws"}, store_path=tmp_path / "teach.db")
    with pytest.raises(ValueError, match="镜像预设未启用"):
        gesture.dispatch("reset", {"side": "right", "confirm": True})
    gesture.store.record("right", "arm_gesture_reset", [0] * 7)
    assert gesture.gesture_points("right", "reset") == (
        [{"name": "arm_gesture_reset", "joints_deg": [0] * 7}], "local",
    )


def test_shipped_presets_cover_both_arms_on_an_opted_in_install(tmp_path, monkeypatch):
    monkeypatch.setenv("HELIOS_ARM_GESTURE_PRESETS_ENABLED", "1")
    gesture = ArmGesture({"state_url": "ws://localhost/ws"}, store_path=tmp_path / "teach.db")
    for side in ("left", "right"):
        reset, _ = gesture.gesture_points(side, "reset")
        for action in ("welcome", "raise", "reset"):
            points, source = gesture.gesture_points(side, action)
            assert source == "preset"
            assert points[-1] == reset[0]
            for point in points:
                for axis, (angle, (low, high)) in enumerate(zip(point["joints_deg"], DISPLAY_SOFT_LIMITS_DEG), 1):
                    assert low <= angle <= high, (side, action, point["name"], axis, angle)


@pytest.mark.parametrize("action", ["welcome", "raise"])
def test_near_equal_local_reset_allows_preset_sequence(rig, action):
    robot, teach, bundle, call, completed, results = rig
    robot.limits = 145
    preset = json.loads(arm_gesture.PRESETS_PATH.read_text(encoding="utf-8"))["left"]["reset"][0]["joints_deg"]
    teach.store.record("left", "arm_gesture_reset", [angle + 0.00001 for angle in preset])

    accepted = call(action, side="left", confirm=True, speed_pct=5)
    assert accepted["source"] == "preset"
    bundle.action_response_sent(accepted["action_id"])
    assert robot.started.wait(2)
    assert robot.track["waypoints"][-1]["joints"] == preset
    wait_for_waypoint(call)
    robot.finish.set()
    assert completed.wait(2)
    assert results[0]["state"] == "completed"
    assert results[0]["source"] == "preset"


@pytest.mark.parametrize("action", ["welcome", "raise"])
def test_changed_local_reset_requires_a_local_sequence(rig, action):
    robot, teach, _, call, _, _ = rig
    reset = json.loads(arm_gesture.PRESETS_PATH.read_text(encoding="utf-8"))["left"]["reset"][0]["joints_deg"]
    reset[-1] += 0.06
    teach.store.record("left", "arm_gesture_reset", reset)

    with pytest.raises(ValueError, match=f"回正点与镜像预设末点不一致.*arm_gesture_{action}"):
        call(action, side="left", confirm=True)
    assert not robot.calls


@pytest.mark.parametrize(("length", "axes", "error"), [(2, 7, "至少 5"), (5, 6, "七个有限关节角")])
def test_invalid_local_sequence_is_rejected_without_preset_fallback(rig, length, axes, error):
    robot, teach, _, call, _, _ = rig
    teach.store.record("left", "local_point", [5] * axes)
    teach.store.save_sequence("left", "arm_gesture_welcome", ["local_point"] * length)

    with pytest.raises(ValueError, match=error):
        call("welcome", side="left", confirm=True)
    assert not robot.calls
