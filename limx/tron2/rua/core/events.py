"""Per-call timing shared by the recorder, robot, and agent. No device side effects."""

from contextvars import ContextVar
from dataclasses import dataclass
import time

conversation: ContextVar = ContextVar('conversation_id', default=None)
active_trace: ContextVar = ContextVar('motion_trace', default=None)


@dataclass
class MotionTrace:
    first_command_ns: int = 0
    last_command_ns: int = 0
    settled_ns: int = 0
    confirmed_ns: int = 0
    segments: int = 0
    clock_base: int = 0

    def sent(self):
        now = time.time_ns()
        if not self.first_command_ns:
            self.first_command_ns = now
            self.clock_base = now - time.monotonic_ns()
        self.last_command_ns = now
        self.segments += 1

    def settled(self, still_since):
        # Estimate onset of the final stable window on the host receive clock.
        self.confirmed_ns = time.time_ns()
        self.settled_ns = self.confirmed_ns - round((time.monotonic() - still_since) * 1e9)

    def bounds(self):
        if not 0 < self.first_command_ns <= self.last_command_ns < self.settled_ns <= self.confirmed_ns:
            raise ValueError('缺少有效的 MoveP 下发或末段停稳时间')
        if abs(time.time_ns() - time.monotonic_ns() - self.clock_base) > 20_000_000:
            raise ValueError('录制期间系统时钟跳变')
        frame = 66_666_667
        return self.first_command_ns - frame, self.settled_ns + frame
