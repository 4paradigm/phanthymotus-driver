import math
import sys
import time
import types
from unittest.mock import patch

from can_runtime import BunkerCAN
import protocol


class FakeStop:
    def __init__(self):
        self.waits = 0

    def wait(self, _timeout):
        self.waits += 1
        return self.waits > 1


class FakeBus:
    def __init__(self):
        self.sent = []

    def send(self, message, timeout=None):
        self.sent.append((message, timeout))


def _can_module():
    return types.SimpleNamespace(
        Message=lambda **kwargs: types.SimpleNamespace(**kwargs),
    )


def _assert_raises(exception_type, message, callback):
    try:
        callback()
    except exception_type as exc:
        assert message in str(exc)
    else:
        raise AssertionError(f"expected {exception_type.__name__}")


def test_target_requires_fresh_normal_chassis_in_can_mode():
    can = BunkerCAN({}, "can1")
    _assert_raises(RuntimeError, "missing or stale", lambda: can.set_target(0.1, 0.0))

    can._system_state = {"vehicle_state": protocol.VEHICLE_ESTOP,
                         "control_mode": protocol.CONTROL_CAN}
    can._system_state_at = time.monotonic()
    _assert_raises(RuntimeError, "异常或急停", lambda: can.set_target(0.1, 0.0))

    can._system_state = {"vehicle_state": protocol.VEHICLE_NORMAL,
                         "control_mode": protocol.CONTROL_RC}
    can._system_state_at = time.monotonic()
    _assert_raises(RuntimeError, "CAN 控制模式", lambda: can.set_target(0.1, 0.0))


def test_target_uses_configured_one_meter_per_second_and_sixty_degree_limits():
    can = BunkerCAN({"max_linear_m_s": 1.0, "max_angular_deg_s": 60}, "can1")
    can._system_state = {"vehicle_state": protocol.VEHICLE_NORMAL,
                         "control_mode": protocol.CONTROL_CAN}
    can._system_state_at = time.monotonic()

    assert can.validate_target(1.0, math.radians(60)) == (1.0, math.radians(60))
    _assert_raises(ValueError, "exceeds configured limit",
                   lambda: can.validate_target(1.01, 0.0))
    _assert_raises(ValueError, "exceeds configured limit",
                   lambda: can.validate_target(0.0, 1.0473))


def test_motion_lease_expiry_sends_one_zero_velocity_frame():
    can = BunkerCAN({}, "can1")
    can._bus = FakeBus()
    can._stop = FakeStop()
    can._system_state = {"vehicle_state": protocol.VEHICLE_NORMAL,
                         "control_mode": protocol.CONTROL_CAN}
    can._system_state_at = time.monotonic()
    can._target = (0.1, 0.2)
    can._target_deadline = time.monotonic() + 1

    with patch.dict(sys.modules, {"can": _can_module()}):
        can._transmit_loop()
        assert can._tx_active
        can._target_deadline = time.monotonic() - 1
        can._stop = FakeStop()
        can._transmit_loop()

    assert len(can._bus.sent) == 2
    stop_message, timeout = can._bus.sent[-1]
    assert stop_message.arbitration_id == protocol.MOTION_COMMAND_ID
    assert bytes(stop_message.data) == bytes(8)
    assert timeout == 0.05


def test_critical_fault_during_motion_cancels_target_and_sends_zero():
    can = BunkerCAN({}, "can1")
    can._bus = FakeBus()
    can._stop = FakeStop()
    can._system_state = {"vehicle_state": protocol.VEHICLE_NORMAL,
                         "control_mode": protocol.CONTROL_CAN,
                         "error_flags": 0x04}
    can._system_state_at = time.monotonic()
    can._target = (0.1, 0.2)
    can._target_deadline = time.monotonic() + 1
    can._tx_active = True

    with patch.dict(sys.modules, {"can": _can_module()}):
        can._transmit_loop()

    assert can._target is None
    assert not can._tx_active
    assert len(can._bus.sent) == 1
    message, _timeout = can._bus.sent[0]
    assert bytes(message.data) == bytes(8)
    assert can.target_status() == {
        "active": False,
        "cancel_reason": "critical chassis fault appeared",
        "last_tx_error": "",
    }


def test_feedback_staleness_during_motion_is_recorded_and_stops_stream():
    can = BunkerCAN({}, "can1")
    can._bus = FakeBus()
    can._system_state = {"vehicle_state": protocol.VEHICLE_NORMAL,
                         "control_mode": protocol.CONTROL_CAN,
                         "error_flags": 0}
    can._system_state_at = time.monotonic()
    can._target = (0.1, 0.0)
    can._target_deadline = time.monotonic() + 1
    can._tx_active = True

    class FeedbackStopsAfterOneTick:
        calls = 0
        def wait(self, _timeout):
            self.calls += 1
            if self.calls == 2:
                can._system_state_at = time.monotonic() - 1
            return self.calls > 2

    can._stop = FeedbackStopsAfterOneTick()
    with patch.dict(sys.modules, {"can": _can_module()}):
        can._transmit_loop()

    assert can.target_status() == {
        "active": False,
        "cancel_reason": "chassis feedback became stale",
        "last_tx_error": "",
    }
    assert len(can._bus.sent) == 2
    assert bytes(can._bus.sent[0][0].data) != bytes(8)
    assert bytes(can._bus.sent[1][0].data) == bytes(8)


def test_odometry_window_preserves_receive_wall_timestamp():
    can = BunkerCAN({}, "can1")
    can._odom_samples.append((10.0, 1_800_000_000_123,
                              [0.15, None, None, None, None, None]))

    rows, _ = can.odometry_window(now=10.1)

    assert rows == [(1_800_000_000_123,
                     [0.15, None, None, None, None, None])]


def test_stop_motion_zero_is_never_overtaken_by_an_in_flight_velocity_frame():
    """Race: TX tick has decided to send a velocity, stop_motion runs before
    the frame is written. The zero must still be the last frame on the bus."""
    import threading

    can = BunkerCAN({}, "can1")
    can._system_state = {"vehicle_state": protocol.VEHICLE_NORMAL,
                         "control_mode": protocol.CONTROL_CAN, "error_flags": 0}
    can._system_state_at = time.monotonic()
    can._target = (0.3, 0.0)
    can._target_deadline = time.monotonic() + 5
    can._tx_active = True

    on_bus = []
    in_send = threading.Event()
    release = threading.Event()

    def send_motion(linear, angular):
        if linear != 0.0:
            in_send.set()            # TX tick is between decision and write
            release.wait(2)
        on_bus.append((linear, angular))

    can._send_motion = send_motion

    def tx_tick():
        with can._motion_tx_lock:
            can._transmit_tick()

    tx = threading.Thread(target=tx_tick)
    tx.start()
    assert in_send.wait(2)
    stopper = threading.Thread(target=can.stop_motion)
    stopper.start()
    stopper.join(0.2)
    assert stopper.is_alive(), "stop_motion must wait for the in-flight TX tick"
    release.set()
    tx.join(2)
    stopper.join(2)

    assert on_bus == [(0.3, 0.0), (0.0, 0.0)]
    assert can._target is None and not can._tx_active


class FakeRxBus:
    """Yields queued frames, then stops the receive loop."""

    def __init__(self, can, frames):
        self._can = can
        self._frames = list(frames)

    def recv(self, timeout=None):
        if self._frames:
            return self._frames.pop(0)
        self._can._stop.set()
        return None


def _rx_frame(arbitration_id, data):
    return types.SimpleNamespace(arbitration_id=arbitration_id, data=data,
                                 is_extended_id=False, is_remote_frame=False)


def _odometry_frame(left_mm, right_mm):
    return _rx_frame(protocol.ODOMETRY_ID,
                     left_mm.to_bytes(4, "big", signed=True)
                     + right_mm.to_bytes(4, "big", signed=True))


def test_snapshot_reports_no_wheel_odometry_before_first_frame():
    snapshot = BunkerCAN({}, "can1").snapshot()

    assert snapshot["wheel_odometry_raw"] is None
    assert snapshot["wheel_odometry_age_ms"] is None
    assert snapshot["wheel_odometry_seq"] == 0


def test_wheel_odometry_sequence_advances_per_frame_even_when_stationary():
    can = BunkerCAN({}, "can1")
    can._bus = FakeRxBus(can, [
        _odometry_frame(1200, -300),
        _rx_frame(protocol.SYSTEM_STATE_ID, bytes(8)),  # must not bump seq
        _odometry_frame(1200, -300),                    # same counts: stationary
    ])

    can._receive_loop()
    snapshot = can.snapshot()

    assert can._last_error == ""
    assert snapshot["wheel_odometry_raw"] == {"left_wheel_mm": 1200,
                                              "right_wheel_mm": -300}
    assert snapshot["wheel_odometry_seq"] == 2
    assert 0 <= snapshot["wheel_odometry_age_ms"] < 500


def test_wheel_odometry_age_grows_when_feed_stops():
    can = BunkerCAN({}, "can1")
    can._bus = FakeRxBus(can, [_odometry_frame(0, 0)])
    can._receive_loop()
    can._wheel_odometry_at -= 1.0  # simulate 1 s without a new 0x311 frame

    snapshot = can.snapshot()

    assert snapshot["wheel_odometry_seq"] == 1
    assert snapshot["wheel_odometry_age_ms"] >= 1000
