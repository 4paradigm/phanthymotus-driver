import asyncio
import threading
from unittest.mock import AsyncMock

import pytest

from common.vendor_runtime import DriverBundle
from rokae.helios.head import HeliosHead, InexHeadSession


@pytest.mark.parametrize(
    ("action", "waypoints"),
    [
        ("nod", [((0, 12), 0), ((0, 0), 0)] * 2),
        ("shake", [((-25, 0), 0), ((25, 0), 0)] * 2 + [((0, 0), 0)]),
        ("scan", [((25, 0), 1.0), ((0, 0), 0), ((-25, 0), 1.0), ((0, 0), 0)] * 2),
        ("reset", [((0, 0), 0)]),
    ],
)
def test_head_gesture_defaults(monkeypatch, action, waypoints):
    driver = HeliosHead({"head_control_url": "ws://inex.invalid/ws"})
    execute = AsyncMock()
    monkeypatch.setattr(driver, "execute", execute)
    bundle = DriverBundle([driver])

    result = bundle.dispatch("head_gesture", {"action": action})

    assert result["state"] == "completed"
    assert result["requested_speed_deg_s"] == 30
    assert result["applied_speed_limit_deg_s"] == 25
    execute.assert_awaited_once_with(waypoints, 25)


def test_head_gesture_lifecycle_without_control_url(monkeypatch):
    monkeypatch.delenv("HELIOS_HEAD_CONTROL_URL", raising=False)
    bundle = DriverBundle([HeliosHead({})])

    assert bundle.dispatch("head_gesture", {"action": "start"}) == {
        "state": "ready", "motion_enabled": False,
    }
    assert bundle.dispatch("head_gesture", {"action": "stop"}) == {"state": "idle"}
    assert "error" in bundle.dispatch("head_gesture", {"action": "nod"})


def test_head_gesture_never_acquires_control_from_another_operator(monkeypatch):
    session = InexHeadSession(None, threading.Event())
    rpc = AsyncMock(return_value={"held": True, "owner_name": "operator"})
    monkeypatch.setattr(session, "rpc", rpc)

    with pytest.raises(RuntimeError, match="operator"):
        asyncio.run(session.acquire_control())

    rpc.assert_awaited_once_with("session/status", {}, timeout=2)
