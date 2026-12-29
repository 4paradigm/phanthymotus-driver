"""No ROS runtime, network, or hardware needed."""
from pathlib import Path
import sys
import threading
import time
from types import SimpleNamespace as NS

import pytest
import yaml

DRIVER = Path(__file__).resolve().parents[1] / "x-humanoid" / "tianyi2.0"
sys.path.insert(0, str(DRIVER))
from press_button import OPEN, POINT, Profile, Refused  # noqa: E402
from press_button_ros import RosIO, build_card  # noqa: E402
from press_demo import DEMO, Panel, demo_card  # noqa: E402

ARGS = {"target": "demo_panel", "confirm_motion": True}


def run(card, action="press"):
    ret = card.dispatch(action, ARGS)
    assert ret["state"] == "moving", ret
    card.worker.join(4)
    assert not card.worker.is_alive()
    assert card.last["action_id"] == ret["action_id"]
    assert card.active is None and card.last["trigger_verified"] is False
    return card.last


def test_default_discovery_disabled_motion_and_packaging():
    cfg = yaml.safe_load((DRIVER / "config.yaml").read_text())["plugins"]
    card = build_card(cfg, None, None)
    assert cfg["press_button"]["enabled"]
    assert card.dispatch("press", ARGS)["code"] == "motion_disabled"
    schema = card.get_tool()["inputSchema"]
    assert schema["x-is-dangerous"] is True
    assert set(schema["x-completion"]["actions"]) == {"prepare", "press", "reset"}
    assert set(schema["x-resource"]) >= {"arm_r", "hand_r", "base"}
    assert not card.dispatch("info", {})["targets"]
    manifest = yaml.safe_load((DRIVER / "driver.yaml").read_text())
    assert {"name": "press_button", "type": "actuator"} in manifest["cards"]
    image = (DRIVER / "Dockerfile").read_text()
    assert "press_button.py" in image and "press_button_ros.py" in image
    assert "press_demo.py" not in image
    assert "build_card(" in (DRIVER / "main.py").read_text()


@pytest.mark.parametrize("k,v", [
    ("commissioned", 1), ("contact_n", float("nan")), ("limit_n", 1),
    ("normal", [0, 0, 0]), ("normal", [1, 0, True]), ("absolute_n", float("inf")),
    ("stroke_deg", []), ("approach_deg", [[0] * 7]), ("stroke_deg", [[-6.7] + [0] * 6]),
    ("stroke_deg", [[-6.3] + [0] * 5]), ("settle_deg", 0.2),
    ("approach_deg", [[-200] + [0]*6, [-6] + [0]*6]),
])
def test_invalid_profiles(k, v):
    with pytest.raises(Refused, match="标定"):
        Profile.parse(dict(DEMO, **{k: v}))


@pytest.mark.parametrize("change,code", [
    ({"target": "random"}, "unknown_target"), ({"confirm_motion": "true"}, "confirm_required"),
    ({"confirm_motion": 1}, "confirm_required"), ({"side": "left"}, "invalid_argument"),
    ({"limit_n": 80}, "invalid_argument"), ({"target": []}, "unknown_target")])
def test_cannot_override_motion_config(change, code):
    panel = Panel()
    card = demo_card(panel, None)
    assert card.dispatch("press", dict(ARGS, **change))["code"] == code
    assert panel.events == []


@pytest.mark.parametrize("scenario,code", [
    ("contact", None), ("miss", "no_contact"), ("overload", "unexpected_force"),
    ("stale", "stale_force")])
def test_panel(scenario, code):
    panel = Panel(scenario)
    notifications = []
    card = demo_card(panel, lambda *args: notifications.append(args))
    result = run(card)
    assert result.get("code") == code
    assert result["simulated"]
    assert result["contact_detected"] == (scenario == "contact")
    assert len(notifications) == 1
    assert notifications[0][1] == ("error" if code else "completed")
    if scenario in ("contact", "miss"):
        assert result["retracted"] and panel.shape == OPEN
        assert panel.pose == (0,) * 7
        assert (("arm", -6.9) in panel.events) == (scenario == "miss")
    else:
        assert result["hold_sent"] and not result["retracted"]
        assert panel.events[-1] == ("hold", -6.6)
        assert card.dispatch("press", ARGS)["code"] == "manual_check"


@pytest.mark.parametrize("action", ["press", "reset"])
def test_prepared_path(action):
    panel = Panel()
    card = demo_card(panel, lambda *args: None)
    assert card.dispatch("reset", ARGS)["code"] == "not_prepared"
    assert run(card, "prepare")["stage"] == "ready"
    assert panel.shape == POINT
    assert card.dispatch("prepare", ARGS)["code"] == "already_prepared"
    assert run(card, action)["retracted"] and card.prepared is None
    assert panel.events.count(("hand", "point")) == 1
    assert (("arm", -6.3) in panel.events) == (action == "press")


def test_wrong_initial_pose():
    panel = Panel()
    panel.pose = (10,) * 7
    assert run(demo_card(panel, lambda *a: None))["code"] == "wrong_start"
    assert not panel.events


def test_busy_cancel_does_not_replay_or_retract_blindly():
    panel = Panel()
    started, release = threading.Event(), threading.Event()
    original = panel.read

    def read():
        if panel.pose[0] == -3:
            started.set()
            assert release.wait(2)
        return original()

    panel.read = read
    notices = []
    card = demo_card(panel, lambda *a: notices.append(a))
    card.dispatch("press", ARGS)
    assert started.wait(2)
    assert card.dispatch("press", ARGS)["code"] == "busy"
    assert card.dispatch("cancel", {})["state"] == "cancelling"
    release.set()
    card.worker.join(2)
    assert card.last["code"] == "cancelled" and len(notices) == 1
    assert notices[0][1] == "cancelled"
    assert panel.events[-1] == ("hold", -3)


def test_exclusive_mode_rejects_competing_driver_before_ros():
    cfg = {"press_button": {"allow_motion": True, "targets": {"demo_panel": DEMO}},
           "servo": {"enabled": True}}
    card = build_card(cfg, None, None)
    card.notify = lambda *args: None
    assert run(card)["code"] == "exclusive_required"


@pytest.fixture
def ros():
    state = {"sample_timestamps_ms": {"speed": time.time() * 1000}, "motion_status": "stationary"}
    io = RosIO(None, NS(dispatch=lambda *a: state), Profile.parse(DEMO))
    io.arm_pub = io.hand_pub = NS(get_subscription_count=lambda: 1)
    io._receive("power", NS(is_estop=NS(data=False), is_remote_estop=NS(data=False),
                            is_power_on=NS(data=True)))
    io._receive("joints", NS(status=[NS(name=i, pos=0, speed=0, error=0) for i in range(21, 28)]))
    io._receive("hand", NS(name=list("654321"), position=[1, .08, 1, 0, 0, 0]))
    zero = NS(x=0, y=0, z=0)
    io._receive("force", NS(wrench=NS(force=zero, torque=zero)))
    return io, state


def test_wire_polarity_and_base(ros):
    io, state = ros
    assert io.read().fingers == pytest.approx(POINT)
    state["motion_status"] = "moving"
    with pytest.raises(Refused, match="底盘"):
        io.read()


@pytest.mark.parametrize("channel", ["hand", "joints", "power", "force"])
def test_stale_channel(ros, channel):
    io, _ = ros
    io.data[channel] = (0, *io.data[channel][1:])
    with pytest.raises(Refused, match="过期"):
        io.read()


def test_estop_latched_and_no_hold(ros):
    io, _ = ros
    for stop in (True, False):
        io._receive("power", NS(is_estop=NS(data=stop), is_remote_estop=NS(data=False),
                                is_power_on=NS(data=True)))
    with pytest.raises(Refused, match="急停"):
        io.read()
    assert not io.hold()


def test_loaded_before_press_is_not_zeroed():
    panel = Panel()
    card = demo_card(panel, lambda *a: None)
    card.targets["demo_panel"] = dict(DEMO, unloaded_n=[1.5, 0, 0])
    assert run(card)["code"] == "preloaded"
    assert ("arm", -6.3) not in panel.events


def test_missing_base_sample(ros):
    io, state = ros
    state["sample_timestamps_ms"]["speed"] = 0
    with pytest.raises(Refused, match="底盘"):
        io.read()


def test_overload_is_latched_between_polls(ros):
    io, _ = ros
    for fx in [8, 0]:
        io._receive("force", NS(wrench=NS(force=NS(x=fx, y=0, z=0), torque=NS(x=0, y=0, z=0))))
    with pytest.raises(Refused, match="超限"):
        io.read()


def test_right_motor_ids_only(ros, monkeypatch):
    import types
    io, _ = ros
    messages = []
    module = types.ModuleType("bodyctrl_msgs.msg")
    module.CmdSetMotorPosition = lambda: NS(cmds=[])
    module.SetMotorPosition = NS
    monkeypatch.setitem(sys.modules, "bodyctrl_msgs.msg", module)
    io.arm_pub = NS(publish=messages.append)
    io.arm(DEMO["approach_deg"][-1])
    assert [m.name for m in messages[0].cmds] == list(range(21, 28))
    assert messages[0].cmds[0].pos == pytest.approx(-0.104719755)
