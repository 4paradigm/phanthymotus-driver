import sys
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "deep_robotics/lynx_m20"))
from patrol_task import PatrolTask

P = dict(x=1, y=2, yaw=0)
ARGS = dict(waypoints=[P, dict(P, point_type=3)])


@pytest.fixture
def card():
    native = Mock()
    native.feedback = dict(Status=0, ErrorCode=0, Value=0)
    native.basic = dict(HES=0, ControlUsageMode=1)
    native.location = 0
    native.calls = []

    def request(kind, cmd, items=None):
        native.calls.append((kind, cmd, items))
        if kind == 1004:
            native.feedback = dict(Status=0, ErrorCode=0)
        data = {(1002, 6): native.basic, (1007, 2): dict(Location=native.location),
                (1007, 1): native.feedback}.get((kind, cmd), dict(ErrorCode=0))
        return {"PatrolDevice": {"Items": data}}

    native.request.side_effect = request
    return PatrolTask(SimpleNamespace(native=native, check_patrol_motion=Mock()), "test")


def test_sequence(card):
    n = card.nodes.native
    card.dispatch("start", ARGS)
    n.feedback = dict(Status=4, ErrorCode=0)
    card.tick()
    assert card.dispatch("status", {})["index"] == 0
    for i in range(2):
        n.feedback = dict(Status=3, ErrorCode=0)
        card.tick()
        n.feedback = dict(Status=4, ErrorCode=0x2300)
        card.tick()
    assert card.dispatch("status", {})["state"] == "completed"
    assert [p["PointInfo"] for k, _, p in n.calls if k == 1003] == [1, 3]


@pytest.mark.parametrize("fault", ["estop", "mode", "location", "failure", "timeout"])
def test_abort(card, fault):
    card.dispatch("start", ARGS)
    n = card.nodes.native
    if fault == "estop":
        n.basic["HES"] = 1
    if fault == "mode":
        n.basic["ControlUsageMode"] = 0
    if fault == "location":
        n.location = 1
    if fault == "failure":
        n.feedback = dict(Status=4, ErrorCode=0xA313)
    if fault == "timeout":
        card.deadline = 0
    card.tick()
    s = card.dispatch("status", {})
    assert s["state"] == "failed" and s["reason"]
    assert [k for k, _, _ in n.calls if k in (1003, 1004)] == [1003, 1004]


def test_pause(card):
    card.dispatch("start", ARGS)
    assert card.dispatch("pause", {})["state"] == "paused"
    assert card.dispatch("resume", {})["index"] == 0
    assert card.dispatch("cancel", {})["state"] == "cancelled"


def test_validate_all(card):
    with pytest.raises(ValueError):
        card.dispatch("start", dict(waypoints=[P, dict(P, x=float("nan"))]))
    assert not card.nodes.native.calls


def test_unconfirmed_cancel_blocks_restart(card):
    card.dispatch("start", ARGS)
    card.nodes.native.request.side_effect = TimeoutError()
    assert card.dispatch("pause", {})["stop_unconfirmed"]
    with pytest.raises(ValueError):
        card.dispatch("resume", {})
    with pytest.raises(ValueError):
        card.dispatch("start", ARGS)


def test_no_takeover(card):
    n = card.nodes.native
    n.feedback = dict(Status=3, ErrorCode=0)
    assert card.dispatch("start", ARGS)["state"] == "failed"
    assert not any(k in (1003, 1004) for k, _, _ in n.calls)


def test_soft_estop(card):
    card.dispatch("start", ARGS)
    card.interrupt.set()
    card.tick()
    assert card.dispatch("status", {})["reason"] == "soft_estop"


def test_shutdown_cancels(card):
    card.dispatch("start", ARGS)
    card.stop()
    assert card.dispatch("status", {})["state"] == "cancelled"
