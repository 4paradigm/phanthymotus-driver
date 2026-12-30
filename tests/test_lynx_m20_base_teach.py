import math
import sys
from pathlib import Path
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "deep_robotics/lynx_m20"))
from base_teach import follow, BaseTeach


def sample(t, x, yaw=0):
    return dict(
        t=t, pose=[x, 0, yaw], velocity=[0.1, 0, 0], mode=1, gait=12290, direction=0
    )


def test_relative_and_feedback():
    track = [sample(0, 0), sample(1, 0.1)]
    result = follow(track, 0.5, [3, 0, math.pi / 2], [3, 0, math.pi / 2])
    assert result["target"] == pytest.approx([3, 0.05, math.pi / 2])
    assert 0.1 < result["command"][0] <= 0.2
    assert follow(track, 1, [0] * 3, [0.1, 0, 0])["done"]


def test_angle_wrap():
    track = [sample(0, 3, 3.13), sample(1, 3, -3.13)]
    assert abs(follow(track, 0.5, [0] * 3, [0] * 3)["error"][2]) < 0.02


def test_divergence():
    with pytest.raises(ValueError):
        follow([sample(0, 0), sample(1, 0.1)], 0.5, [0] * 3, [2, 0, 0])


import threading
from unittest.mock import Mock
import device


@pytest.fixture
def rig(tmp_path, monkeypatch):
    clock = [10.0]
    monkeypatch.setattr("base_teach.time.monotonic", lambda: clock[0])
    n = object.__new__(device.M20Nodes)
    n.config = {
        "base_teach": {"directory": str(tmp_path), "allow_live": True},
        "topics": {"nav_cmd": "/NAV_CMD"},
    }
    n._motion_condition = threading.Condition()
    n.chassis_command_lock = threading.Lock()
    n.sleep_state_known = True
    n.sleep_interlock = False
    n._motion_shutdown = False
    n._motion_command = None
    n._publish_nav_cmd = Mock()
    n.publish_motion_event = Mock()
    n.lock = threading.Lock()
    n.native = device.BasicServerClient({})
    basic = dict(ControlUsageMode=1, ControlDirection=0, HES=0)
    n.native._remember(
        {"PatrolDevice": {"Type": 1002, "Command": 6, "Items": {"BasicStatus": basic}}}
    )
    stamp = dict(sec=1, nanosec=0)
    pos = dict(x=0, y=0)
    n.values = dict(
        odometry=dict(
            header=dict(stamp=stamp, frame_id="odom"),
            pose=dict(pose=dict(position=pos, orientation=dict(x=0, y=0, z=0, w=1))),
        ),
        motion_info=dict(
            data=dict(
                vel_x=0.1,
                vel_y=0,
                vel_yaw=0,
                motion_state=dict(state=17),
                gait_state=dict(gait=12290),
            )
        ),
    )
    n._received_at = dict(odometry=10.0, motion_info=10.0)
    card = BaseTeach(n, "test")
    card.dispatch("record", dict(name="test"))
    clock[0] += 0.1
    stamp["nanosec"] += 100000000
    pos["x"] = 0.01
    card.step()
    card.dispatch("save", {})
    return card, clock, basic


def test_dry_pause_delete(rig):
    c, clock, _ = rig
    assert c.dispatch("list", {})["tracks"] == ["test"]
    c.dispatch("play", dict(name="test"))
    c.dispatch("pause", {})
    clock[0] += 0.04
    c.dispatch("resume", {})
    assert c.step()["progress"] == pytest.approx(0)
    c.dispatch("stop", {})
    c.nodes._publish_nav_cmd.assert_not_called()
    c.dispatch("delete", dict(name="test"))
    with pytest.raises(ValueError):
        c.dispatch("record", dict(name="../a"))


@pytest.mark.parametrize(
    "fault",
    [
        "HES",
        "ControlUsageMode",
        "ControlDirection",
        "stale",
        "gait",
        "timeout",
        "stop",
        "hard_estop",
    ],
)
def test_live_fail_closed(rig, fault):
    c, clock, basic = rig
    n = c.nodes
    with pytest.raises(ValueError):
        c.dispatch("play", dict(name="test", dry_run=False))
    c.dispatch("play", dict(name="test", dry_run=False, confirm=True))
    assert c.step()["command"][0] > 0
    if fault in basic:
        basic[fault] ^= 1
    elif fault == "stale":
        n._received_at["motion_info"] = 0
    elif fault == "gait":
        n.values["motion_info"]["data"]["gait_state"]["gait"] = 1
    elif fault == "stop":
        n.teach_command(None)
    elif fault == "hard_estop":
        n.values["hard_estop"] = {"value": 1}
    else:
        clock[0] += 1
    assert c.step()["state"] == "idle"
    assert n._motion_command is None
    assert n._publish_nav_cmd.call_args.args[0] == (0, 0, 0)


def test_missing_direction(rig):
    c, _, basic = rig
    del basic["ControlDirection"]
    with pytest.raises(ValueError):
        c.dispatch("play", dict(name="test", dry_run=False, confirm=True))
    c.nodes._publish_nav_cmd.assert_not_called()


def test_hibernation_blocks_live_teach_admission(rig):
    c, _, _ = rig
    n = c.nodes
    n.sleep_interlock = True
    n.refresh_sleep_interlock = Mock(return_value=False)
    with pytest.raises(RuntimeError, match="sleep_not_cleared"):
        c.dispatch("play", dict(name="test", dry_run=False, confirm=True))
    assert n._motion_command is None
    n._publish_nav_cmd.assert_not_called()
