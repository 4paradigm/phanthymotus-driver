"""Offline reset tests through the real Servo dispatch, lease and stop gates."""

import math
from concurrent.futures import ThreadPoolExecutor
from threading import Event

import pytest

from test_franka_servo import Backend, INPUT, IP, Q, hardware, ros, start_chunk


WORK = [0, -.6283185, 0, -2.5132741, 0, 1.8849556, 0]


@pytest.fixture
def rig(hardware, monkeypatch):
    def move(session, owner, target_rad, **kwargs):
        return session.record("MOVE", owner, target_rad, **kwargs)

    poll = Backend.wait

    def wait(session, command_id, timeout=None):
        if timeout and session.motion(command_id)["status"] == "submitted":
            session.finish()  # Only a blocking reset wait receives this native completion.
        return poll(session, command_id, timeout=0)

    monkeypatch.setattr(Backend, "move", move, raising=False)
    monkeypatch.setattr(Backend, "wait", wait)
    return hardware


def reset(rig, **args):
    return rig.call("reset_to_work", confirm_motion=True, **args)


@pytest.mark.parametrize("params", [
    {}, {"confirm_motion": 1}, {"confirm_motion": "true"}, {"confirm_motion": False},
    *({"confirm_motion": True, "speed_rad_s": value}
      for value in (0, .001, True, "0.1", math.inf, math.nan)),
    *({"confirm_motion": True, "target_joints": value}
      for value in (None, Q[:6], [*Q, 0], [True, *Q[1:]], [math.nan, *Q[1:]], [2.9, *Q[1:]])),
    {"confirm_motion": True, "open_gripper": 0},
])
def test_reset_rejects_before_acquisition_even_when_start_is_confirmed(rig, params):
    rig.call("config", confirm_motion=True)
    assert rig.call("reset_to_work", **params)["state"] == "error"
    for manager in rig.managers:
        manager.acquire.assert_not_called()


def test_idle_reset_confirms_both_moves_and_releases_exclusively(rig):
    reply = reset(rig)
    assert reply["state"] == "idle" and not reply["paused"]
    assert reply["target_joints"] == WORK and reply["open_gripper"] is True
    (kind, (_, target), params), = rig.arm.calls
    assert kind == "MOVE" and target == WORK and params["speed_rad_s"] == .15
    (action, _, options), = rig.hand.calls
    assert action == "set_position" and options["width_m"] == .08
    assert rig.arm.motion()["status"] == rig.hand.motion()["status"] == "succeeded"
    owner = rig.managers[0].acquire.call_args.args[1]
    for manager in rig.managers:
        manager.acquire.assert_called_once_with(IP, owner, exclusive=True, reason="servo control")
        manager.release.assert_called_once_with(IP, owner)
    assert not rig.ros.executor_core.add_node.called


@pytest.mark.parametrize("hardware", ["owned"], indirect=True)
def test_idle_reset_drops_real_session_manager_reservations(rig):
    assert reset(rig)["state"] == "idle"
    for manager in rig.managers:
        manager.acquire(IP, "other", exclusive=True)
        manager.release(IP, "other")


def test_hand_cleanup_failure_still_releases_arm_and_latches_error(rig):
    arm, hand = rig.managers
    hand.release.side_effect = RuntimeError("Hand shutdown timed out")
    assert reset(rig)["state"] == "error"
    arm.release.assert_called_once()
    assert reset(rig)["state"] == "error"
    arm.acquire.assert_called_once()


def test_custom_pose_caps_move_speed_and_does_not_open_hand(rig):
    reply = reset(rig, target_joints=list(Q), speed_rad_s=1.45, open_gripper=False)
    assert reply["speed_rad_s"] == rig.arm.calls[0][2]["speed_rad_s"] == math.radians(10)
    assert rig.arm.calls[0][1][1] == list(Q) and not rig.hand.calls


def test_partial_reservation_or_uncalibrated_hand_never_moves_arm(rig):
    arm, hand = rig.managers
    hand.acquire.side_effect = RuntimeError("reserved")
    assert reset(rig)["state"] == "error"
    arm.release.assert_called_once()
    hand.release.assert_not_called()
    hand.acquire.side_effect = None
    rig.hand.capture(max_width=0)
    assert reset(rig)["state"] == "error"
    assert not rig.arm.calls and not rig.hand.calls
    assert arm.release.call_count == 2 and hand.release.call_count == 1


@pytest.mark.parametrize("endpoint", ["arm", "hand"])
def test_native_failure_is_not_completion_and_releases_both(rig, endpoint, monkeypatch):
    session = getattr(rig, endpoint)
    monkeypatch.setattr(session, "wait", lambda *a, **kw: {"status": "failed", "error": "fault"})
    assert reset(rig)["state"] == "error"
    if endpoint == "arm":
        assert not rig.hand.calls
    for manager in rig.managers:
        manager.release.assert_called_once()


@pytest.mark.parametrize("endpoint,ack", [("arm", True), ("hand", True), ("hand", False)])
def test_stop_preempts_reset_wait_and_requires_ack(rig, monkeypatch, endpoint, ack):
    session = getattr(rig, endpoint)
    waiting = Event()

    def wait(command_id, timeout):
        if session.motion(command_id)["status"] == "stopping":
            return {"status": "cancelled", "stop_status": "stopped" if ack else None}
        waiting.set()
        assert 0 < timeout <= .1
        raise TimeoutError("still running")

    monkeypatch.setattr(session, "wait", wait)
    with ThreadPoolExecutor(max_workers=1) as pool:
        pending = pool.submit(reset, rig)
        assert waiting.wait(1)
        stopped = rig.call("stop")
        assert pending.result(timeout=1)["state"] == "error"
    assert session.calls[-1][0] == "STOP"
    assert stopped["state"] == ("idle" if ack else "error")
    if endpoint == "arm":
        assert not rig.hand.calls
    for manager in rig.managers:
        manager.release.assert_called_once()


@pytest.mark.parametrize("mode", ["continuous", "sync_chunk"])
def test_only_confirmed_pause_can_reset_and_resume_never_replays_old_target(rig, mode):
    rig.call("start", input_topic=INPUT, mode=mode, confirm_motion=True)
    rig.tick(80, arm={}, hand={})
    if mode == "sync_chunk":
        old = start_chunk(rig)
    else:
        old = dict(schema="motus.control/1", mode="joint_position", dof=8, ttl_ms=500,
                   stamp_ms=rig.clock.wall_ms, obs_stamp_ms=rig.clock.wall_ms, seq=1,
                   source="vla", priority=50, values=[*Q, 0.])
        assert rig.submit(old).applied
    assert reset(rig)["state"] == "error"
    rig.call("pause")
    assert reset(rig)["state"] == "error"
    assert not any(kind == "MOVE" for kind, *_ in rig.arm.calls)
    rig.arm.finish("cancelled")
    rig.hand.finish("succeeded", stop_status="stopped")
    for _ in range(2):
        rig.tick(80, arm={}, hand={})
    result = reset(rig)
    assert result["state"] == "paused" and result["paused"]
    assert rig.arm.calls[-1][0] == "MOVE"
    for manager in rig.managers:
        manager.acquire.assert_called_once()
        manager.release.assert_not_called()
    assert rig.call("resume")["state"] == "running"
    assert not rig.submit(dict(old, seq=2)).applied
    rig.tick(80, arm={"q": WORK, "q_d": WORK}, hand={})
    assert rig.arm.calls[-1][0] == "MOVE"
    assert rig.hand.calls[-1][0] == "set_position"
    if mode == "continuous":
        fresh = dict(old, seq=3, stamp_ms=rig.clock.wall_ms, obs_stamp_ms=rig.clock.wall_ms,
                     values=[*WORK, 0.])
        assert rig.submit(fresh).applied
        assert rig.arm.calls[-1][1][-1] == tuple(WORK)
