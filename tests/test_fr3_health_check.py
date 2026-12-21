"""Offline FR3 diagnostics, including stale sessions and untrusted bindings."""
import json
from types import SimpleNamespace
from unittest.mock import Mock, patch

import pytest

from common.vendor_runtime import DriverBundle
from franka.fr3.hardware import RobotSession, SessionManager
from franka.fr3.health_check import HealthCheck

IP = "192.0.2.1"


def test_passive_lifecycle_and_no_session():
    manager = SessionManager(session_factory=Mock(side_effect=AssertionError))
    bundle = DriverBundle([HealthCheck(manager, manager)])
    bundle.start_all()
    assert bundle.dispatch("health_check", {"action": "summary"})["ready"] is False
    assert bundle.dispatch("health_check", {"action": "stop"})["state"] == "stopped"
    with pytest.raises(ValueError):
        bundle.dispatch("health_check", {"action": "move"})
    bundle.stop_all()
    manager._session_factory.assert_not_called()


def test_bound_arm_and_hand_use_cached_values_only():
    arm = dict(connected=True, robot_mode=1, current_errors=False, tau_J=[1]*7,
               control_ready=True, motion={"status": "idle"}, data_age_ms=15, O_T_EE=[0]*16)
    hand = dict(connected=True, max_width=.08, motion={"status": "idle"}, control_ready=True, temperature=34)
    ctrl = Mock()
    ctrl.snapshot.return_value = ("host", {"left": IP}, "username", "secret")
    card = HealthCheck(SimpleNamespace(active_snapshots=lambda: {IP: arm, "other": arm}),
                       SimpleNamespace(active_snapshots=lambda: {IP: hand}), ctrl)
    result = card.summary()
    assert result["ready"] and len(result["robots"]) == 1
    assert "secret" not in str(result)
    robot = result["robots"][0]
    assert robot["side"] == "left" and robot["hand"]["homed"] and robot["hand"]["ready"]
    assert robot["arm"]["tau_J"] == [1]*7
    arm["motion"]["status"] = "stopping"
    assert not card.summary()["ready"]
    arm["motion"]["status"] = "idle"
    arm["current_errors"] = True
    assert not card.summary()["ready"]
    arm.pop("current_errors")
    assert not card.summary()["ready"]
    arm.update(connected=False, state="stale")
    hand.update(connected=False)
    robot = card.summary()["robots"][0]
    assert robot["arm"]["tau_J"] is None and robot["hand"]["homed"] is None
    ctrl.snapshot.side_effect = RuntimeError("secret")
    assert card.summary()["robots"] == []


def test_native_state_error_flag_and_expiration():
    with patch("threading.Thread.start"):
        session = RobotSession(IP)
    packet = dict(q=[0]*7, dq=[0]*7, tau_J=[1]*7, q_d=[0]*7, robot_mode=1,
                  control_ready=True, current_errors=False)
    session._accept(json.dumps(packet))
    assert session.snapshot()["current_errors"] is False
    with pytest.raises(ValueError):
        session._accept(json.dumps(dict(packet, current_errors=1)))
    session._received -= 3
    assert "current_errors" not in session.snapshot()


def test_local_session_takes_priority_over_pnp():
    streams = Mock()
    streams.active_snapshots.return_value = {IP: {"connected": True}}
    manager = SessionManager(joint_streams=streams)
    session = Mock()
    session.snapshot.return_value = {"connected": False}
    manager._sessions[IP] = (session, {"existing"})
    assert not manager.active_snapshots()[IP]["connected"]
    session.register_owner.assert_not_called()
