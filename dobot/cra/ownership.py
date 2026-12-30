"""One arm owner across actuator cards, including recording and paused queues."""

import threading


class ArmOwnership:
    def __init__(self):
        self._lock = threading.RLock()
        self._owner = None
        self._lease = None
        self._unverified_gripper = None

    @property
    def owner(self):
        with self._lock:
            return self._owner

    def check(self, owner, *, stopping=False, verify_gripper=None):
        with self._lock:
            if self._owner not in (None, owner):
                raise RuntimeError(f"arm is occupied by {self._owner}")
            if self._unverified_gripper is not None and not stopping:
                if owner != "gripper" or verify_gripper != self._unverified_gripper:
                    raise RuntimeError("verify the original gripper via info before further motion")

    def acquire(self, owner, *, stopping=False, verify_gripper=None):
        with self._lock:
            self.check(owner, stopping=stopping, verify_gripper=verify_gripper)
            self._owner, self._lease = owner, object()
            return self._lease

    def set_gripper_verification(self, lease, device):
        """Require a fresh terminal sample from this (controller, station), or clear it."""
        with self._lock:
            if self._owner != "gripper" or self._lease is not lease:
                raise RuntimeError("gripper lease is required")
            self._unverified_gripper = device

    def release(self, lease):
        with self._lock:
            # A cancelled worker must not release its replacement's reservation.
            if self._lease is lease:
                self._owner = self._lease = None
