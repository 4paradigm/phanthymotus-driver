"""Feedback contract and subscriber-only Adam Pro LowState adapter."""

from __future__ import annotations

from dataclasses import dataclass
import math
from sys import float_info
import time
from typing import Protocol


DOF = 31


def finite_number(value):
    return type(value) in (float, int) and abs(value) <= float_info.max


def complete_positions(positions):
    return len(positions) == DOF and all(
        finite_number(q) and math.isfinite(math.degrees(q)) for q in positions
    )


@dataclass(frozen=True)
class JointFeedback:
    q: tuple[float, ...]
    sequence: int
    received_at: float
    timestamp_ms: int


class FeedbackSource(Protocol):
    def sample(self, now: float, dt: float) -> JointFeedback | None: ...


@dataclass(frozen=True)
class RealLowState(JointFeedback):
    mode_pr: int
    motor_modes: tuple[int, ...]
    motor_states: tuple[int, ...]


class FeedbackReadError(ValueError):
    """A stable reason code for unavailable telemetry."""


class LowStateFeedback:
    """Read and validate full-body feedback using only the SDK subscriber."""

    def __init__(self, subscriber, *, clock=time.monotonic, wall_clock_ns=time.time_ns):
        self._subscriber = subscriber
        self._clock = clock
        self._wall_clock_ns = wall_clock_ns

    @staticmethod
    def _unsigned(value, bits):
        if type(value) is not int or not 0 <= value < 1 << bits:
            raise ValueError("invalid unsigned LowState field")
        return value

    def sample(self, now: float, dt: float) -> RealLowState | None:
        if self._subscriber is None:
            raise FeedbackReadError("dds_unavailable")
        try:
            message = self._subscriber.Read(timeout=0.05)
        except Exception as exc:
            raise FeedbackReadError("feedback_read_failed") from exc
        if message is None:
            return None
        received_at = self._clock()
        timestamp_ms = self._wall_clock_ns() // 1_000_000
        try:
            motors = tuple(message.motor_state)
            positions = tuple(motor.q for motor in motors)
            if not complete_positions(positions):
                raise ValueError("invalid Adam Pro position vector")
            return RealLowState(
                positions, self._unsigned(message.tick, 32), received_at, timestamp_ms,
                self._unsigned(message.mode_pr, 8),
                tuple(self._unsigned(motor.mode, 8) for motor in motors),
                tuple(self._unsigned(motor.state, 32) for motor in motors),
            )
        except (AttributeError, TypeError, ValueError) as exc:
            raise FeedbackReadError("feedback_invalid") from exc
