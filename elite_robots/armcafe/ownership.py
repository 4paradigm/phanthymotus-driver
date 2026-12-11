"""Single-arm ownership arbitration across coffee_maker, motor_power, arm_control and teach."""

from __future__ import annotations

import threading


class ArmBusyError(RuntimeError):
    """Raised when the physical arm is currently owned by another card or coffee job."""


class ArmOwnership:
    """Cooperative lease lock shared by all actuator cards targeting the physical arm."""

    def __init__(self):
        self._lock = threading.RLock()
        self._owner: str | None = None
        self._lease: object | None = None
        self._reason: str = ""

    @property
    def owner(self) -> str | None:
        with self._lock:
            return self._owner

    @property
    def reason(self) -> str:
        with self._lock:
            return self._reason

    def snapshot(self) -> dict:
        with self._lock:
            return {"owner": self._owner, "reason": self._reason, "occupied": self._owner is not None}

    def check(self, owner: str | None = None) -> None:
        with self._lock:
            if self._owner is not None and (owner is None or self._owner != owner):
                detail = f" ({self._reason})" if self._reason else ""
                raise ArmBusyError(f"arm is currently occupied by {self._owner}{detail}")

    def acquire(self, owner: str, reason: str = "") -> object:
        with self._lock:
            if self._owner is not None:
                detail = f" ({self._reason})" if self._reason else ""
                raise ArmBusyError(f"arm is currently occupied by {self._owner}{detail}")
            self._owner = owner
            self._reason = reason
            self._lease = object()
            return self._lease

    def release(self, lease: object) -> None:
        with self._lock:
            # A cancelled worker must never release a newer owner's lease.
            if self._lease is lease:
                self._owner = None
                self._lease = None
                self._reason = ""
