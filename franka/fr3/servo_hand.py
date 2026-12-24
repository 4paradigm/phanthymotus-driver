"""Continuous FR3 Hand control: one native action and one replaceable intent."""

from concurrent.futures import ThreadPoolExecutor


HAND_OPEN, HAND_SPEED, HAND_TOLERANCE = .08, .1, .001
GRASP_ON, GRASP_OFF = .35, .15


class ContinuousHand:
    """The servo card lock serializes callers. Only native writes run off-thread."""

    def __init__(self, session, owner, monotonic):
        self._session = session
        self._owner = owner
        self._mono = monotonic
        self._pool = None
        self._write = None
        self._sample = None
        self._desired = self._sent = None

    def snapshot(self):
        # command() holds the session lock during pipe I/O. Preserve the actual
        # capture timestamp so the servo watchdog can still expire this sample.
        if self._write is None or self._write.done():
            self._sample = self._session.snapshot()
        return self._sample

    def submit(self, closure, hand_snapshot, expires_at_ms):
        self._poll()
        self._sample = hand_snapshot
        self._opening = min(HAND_OPEN, hand_snapshot["max_width"])
        if self._desired is None:
            self._desired = hand_snapshot["is_grasped"]
            if self._desired or abs(hand_snapshot["width"] - self._opening) <= HAND_TOLERANCE:
                self._sent = self._desired
        elif self._mono() * 1000 >= self._expires_at_ms:
            # A neutral input must not renew a stale, unsent threshold crossing.
            self._desired = self._sent
        self._desired = closure > GRASP_OFF if self._desired else closure >= GRASP_ON
        self._expires_at_ms = expires_at_ms
        self._dispatch()

    def tick(self):
        if self._desired is None:
            return
        self._poll()
        self._dispatch()

    def _poll(self):
        if self._write is None or not self._write.done():
            return
        command_id = self._write.result()
        if command_id is None:
            self._sent = self._previous  # Expired before the worker could write.
        else:
            try:
                result = self._session.wait(command_id, timeout=0)
            except TimeoutError:
                return  # Submitted or running; keep only the newest intent.
            if result["status"] != "succeeded":
                raise RuntimeError(result.get("error") or "FR3 Hand action " + result["status"])
        self._write = None

    def _dispatch(self):
        if (self._write is not None or self._sent == self._desired
                or self._mono() * 1000 >= self._expires_at_ms):
            return
        if self._pool is None:
            self._pool = ThreadPoolExecutor(max_workers=1, thread_name_prefix="fr3-hand")
        self._write = self._pool.submit(self._send, self._desired, self._opening, self._expires_at_ms)
        self._previous, self._sent = self._sent, self._desired

    def _send(self, grasp, opening, expires_at_ms):
        if self._mono() * 1000 >= expires_at_ms:
            return None
        return self._session.command(
            self._owner, "grasp" if grasp else "set_position",
            width_m=0. if grasp else opening, speed_m_s=HAND_SPEED,
            **({"force_n": 30, "epsilon_inner_m": .005, "epsilon_outer_m": HAND_OPEN} if grasp else {}),
        )

    def reset(self):
        self._desired = self._sent = None
        if self._write is not None:
            self._write.cancel()

    def stop_gripper(self):
        """Run alongside arm STOP, ordered after any already admitted Hand write."""
        self.reset()
        if self._pool is None:
            return self._session.stop_gripper(self._owner)
        try:
            # Each native write has a one-second deadline. Never wait on motion.
            stop = self._pool.submit(self._session.stop_gripper, self._owner).result(timeout=2.5)
            write = self._write
            if write is not None and not write.cancelled() and write.exception() is None:
                command_id = write.result()
                if command_id is not None and command_id != stop["command_id"]:
                    self._session.wait(command_id, timeout=0)  # Retire a completed pre-STOP record.
            return stop
        finally:
            self._pool.shutdown(wait=False)
            self._pool = self._write = None
