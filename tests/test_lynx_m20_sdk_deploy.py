from types import SimpleNamespace
import pytest
from deep_robotics.lynx_m20.sdk_deploy import Controller


@pytest.fixture
def rig():
    frames, commands = [], []
    clock = [0.]
    c = Controller(frames.append, commands.append, lambda: clock[0])
    msg = SimpleNamespace(robot="M20", current_state="rl_control", requested_state="rl_control",
                          telemetry_fresh=True, command_source="ros2", safety_mode=0,
                          rejected_commands=0, command_timed_out=False)
    c.feedback(msg)
    return c, frames, commands, clock, msg


def test_expiry(rig):
    c, frames, _, clock, msg = rig
    c.dispatch("move", dict(confirm=True, x=.7, y=-.5, yaw=.7))
    c.tick()
    assert frames[-1] == (.7, -.5, .7)
    clock[0] = .25
    c.feedback(msg)
    c.tick()
    assert frames[-1] == (0, 0, 0)


@pytest.mark.parametrize("field,value", [("current_state","stand"), ("telemetry_fresh",False),
                                         ("robot","M20s"), ("command_source","keyboard"), ("safety_mode",1)])
def test_feedback_loss(rig, field, value):
    c, frames, _, _, msg = rig
    c.dispatch("move", dict(confirm=True, x=.1))
    setattr(msg, field, value)
    c.feedback(msg)
    c.tick()
    assert frames[-1] == (0, 0, 0)
    with pytest.raises(ValueError):
        c.dispatch("move", dict(confirm=True, x=.1))


@pytest.mark.parametrize("args", [dict(x=True), dict(x=float("nan")), dict(y=.51),
                                  dict(yaw=-.71), dict(x=.71), dict(x=".1")])
def test_limits(rig, args):
    with pytest.raises(ValueError):
        rig[0].dispatch("move", dict(confirm=True, **args))


def test_state_and_stop(rig):
    c, frames, commands, clock, msg = rig
    with pytest.raises(ValueError):
        c.dispatch("damping", {})
    result = c.dispatch("lie_down", dict(confirm=True))
    assert commands == ["lie_down"] and result["current_state"] == "rl_control"
    clock[0] = .3
    assert not c.dispatch("status", {})["online"]
    with pytest.raises(ValueError):
        c.dispatch("stand", dict(confirm=True))
    c.dispatch("stop", {})
    assert frames[-1] == (0, 0, 0)


def test_exclusive_session(monkeypatch):
    from pathlib import Path
    from unittest.mock import Mock
    from deep_robotics.lynx_m20 import sdk_deploy
    monkeypatch.syspath_prepend(str(Path(sdk_deploy.__file__).parent))
    from deep_robotics.lynx_m20 import device
    monkeypatch.delenv("M20_MODEL_VARIANT_DEFAULT", raising=False)
    monkeypatch.delenv("M20_MODEL_VARIANT", raising=False)
    native = Mock(side_effect=AssertionError)
    monkeypatch.setattr(device, "M20Nodes", native)
    session = Mock()
    monkeypatch.setattr(sdk_deploy, "SDKDeploy", session)
    cfg = {"sdk_deploy": {"enabled": True}}
    with pytest.raises(ValueError):
        device.build_plugins(cfg, "test", None)
    cfg["model_variant"] = "pro"
    with pytest.raises(ValueError):
        device.build_plugins(cfg, "test", None)
    cfg["sdk_deploy"]["prerequisites_confirmed"] = True
    assert device.build_plugins(cfg, "test", None) == [session.return_value]
    native.assert_not_called()


def test_pending_blocks_motion_and_shutdown(rig):
    c, frames, _, _, msg = rig
    c.dispatch("lie_down", dict(confirm=True))
    with pytest.raises(ValueError):
        c.dispatch("move", dict(confirm=True, x=.1))
    msg.current_state = "lie_down"
    c.feedback(msg)
    assert c.dispatch("status", {})["pending"] is None
    c.close()
    assert frames[-1] == (0, 0, 0)
    with pytest.raises(ValueError):
        c.dispatch("stand", dict(confirm=True))
