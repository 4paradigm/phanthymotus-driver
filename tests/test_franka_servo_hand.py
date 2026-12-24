"""Continuous Hand tests with independent native write and motion completion."""

from threading import Event
from unittest.mock import Mock

import pytest

from franka.fr3.servo_hand import ContinuousHand
from test_franka_servo import Backend, Clock


@pytest.fixture
def hand():
    session = Backend(Clock(), gripper=True)
    worker = ContinuousHand(session, "servo", session.clock.monotonic)
    yield worker, session
    worker.stop_gripper()


def test_hysteresis_coalesces_busy_targets_and_uses_calibrated_opening(hand):
    worker, session = hand
    session.capture(width=.076, max_width=.076)
    sample = worker.snapshot()
    worker.submit(.34, sample, 11_000)
    assert not session.calls
    worker.submit(.35, sample, 11_000)
    worker._write.result(timeout=1)
    assert session.calls == [("grasp", ("servo",), dict(
        width_m=0., speed_m_s=.1, force_n=30, epsilon_inner_m=.005, epsilon_outer_m=.08))]
    session.finish("running")
    for closure in (0., 1., .16):
        worker.submit(closure, sample, 11_000)
    session.finish()
    worker.tick()
    assert worker._write is None and len(session.calls) == 1
    worker.submit(.15, sample, 11_000)
    worker._write.result(timeout=1)
    assert session.calls[1] == ("set_position", ("servo",), dict(width_m=.076, speed_m_s=.1))
    worker.submit(1., sample, 11_000)
    worker.submit(.2, sample, 11_000)
    assert len(session.calls) == 2
    session.finish()
    worker.tick()
    worker._write.result(timeout=1)
    assert [call[0] for call in session.calls] == ["grasp", "set_position", "grasp"]


def test_slow_write_never_blocks_arm_and_stop_drops_pending_release(hand):
    worker, session = hand
    entered, release = Event(), Event()
    command = session.command

    def slow_command(*args, **kwargs):
        entered.set()
        assert release.wait(2)
        return command(*args, **kwargs)

    sample = worker.snapshot()
    session.command = slow_command
    session.snapshot = Mock(side_effect=AssertionError("native lock held by write"))
    session.wait = Mock(side_effect=AssertionError("no command ID yet"))
    worker.submit(1., sample, 11_000)
    try:
        assert entered.wait(1)
        worker.submit(0., worker.snapshot(), 11_000)
        worker.tick()
        assert worker.snapshot()["sdk_received_ns"] == sample["sdk_received_ns"]
        worker.reset()
        worker.tick()
    finally:
        release.set()
    stop = worker.stop_gripper()
    assert stop["status"] == "stopping"
    assert [call[0] for call in session.calls] == ["grasp", "STOP"]
    session.finish("cancelled")
    worker.tick()
    assert len(session.calls) == 2
    worker.submit(.2, dict(sample, is_grasped=True, width=.04), 11_000)
    assert worker._write is None  # Resume rebases on actual grasp state.
    worker.submit(.15, sample, 11_000)
    worker._write.result(timeout=1)
    assert session.calls[-1][0] == "set_position"


@pytest.mark.parametrize("status", ["failed", "cancelled", "rejected"])
def test_terminal_error_prevents_deferred_action(hand, status):
    worker, session = hand
    sample = worker.snapshot()
    worker.submit(1., sample, 11_000)
    worker._write.result(timeout=1)
    worker.submit(0., sample, 11_000)
    session.finish(status, error="native fault")
    with pytest.raises(RuntimeError, match="native fault"):
        worker.tick()
    assert len(session.calls) == 1


def test_write_failure_surfaces_and_does_not_suppress_stop(hand):
    worker, session = hand
    session.command = Mock(side_effect=OSError("pipe closed"))
    worker.submit(1., worker.snapshot(), 11_000)
    assert isinstance(worker._write.exception(timeout=1), OSError)
    with pytest.raises(OSError, match="pipe closed"):
        worker.tick()
    worker.stop_gripper()
    assert [call[0] for call in session.calls] == ["STOP"]


def test_expired_intent_is_consumed_but_not_renewed_in_deadband(hand):
    worker, session = hand
    sample = worker.snapshot()
    worker.submit(1., sample, 10_100)
    worker._write.result(timeout=1)
    worker.submit(0., sample, 10_100)
    session.clock.advance(100)
    session.finish()
    worker.tick()
    assert worker._write is None
    worker.submit(.2, sample, 10_200)
    assert worker._write is None and len(session.calls) == 1
    worker.submit(0., sample, 10_200)
    worker._write.result(timeout=1)
    assert [call[0] for call in session.calls] == ["grasp", "set_position"]


def test_expiry_between_enqueue_and_worker_admission_rolls_back_intent(hand):
    worker, session = hand
    sample = worker.snapshot()
    worker._mono = Mock(side_effect=[10., 10.2])
    worker.submit(1., sample, 10_100)
    assert worker._write.result(timeout=1) is None
    session.clock.advance(200)
    worker._mono = session.clock.monotonic
    worker.submit(.2, sample, 10_300)
    assert worker._write is None and not session.calls
