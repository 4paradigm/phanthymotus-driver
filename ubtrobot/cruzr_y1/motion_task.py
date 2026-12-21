"""Stop/monitor scaffold shared by cards that finish on a stable measured pose.

A motion thread ends in one of two ways. A confirmed outcome, either the
target reached or the hold confirmed after a stop, releases the MotionGate
and clears the action. An uncertain one keeps both until an explicit stop has
confirmed the hold, so no other card can move the robot in the meantime.
"""
import threading
import time
from uuid import uuid4


class MotionTask:
    def __init__(self, gate, prefix, tool, notify, read, hold, drive, settled, steady, summarize, goal_of,
                 timeout, not_confirmed, busy_error, changed_error):
        self.gate, self.prefix, self.tool, self.notify = gate, prefix, tool, notify
        self.read, self.hold, self.drive = read, hold, drive
        self.settled, self.steady, self.summarize, self.goal_of = settled, steady, summarize, goal_of
        self.timeout, self.not_confirmed = timeout, not_confirmed
        self.busy_error, self.changed_error = busy_error, changed_error
        self.lock = threading.RLock()
        self.active = None
        self.cancelled = threading.Event()
        self.latest = None
        self.monitoring = False

    def begin(self, desired):
        with self.lock:
            if self.active is not None:
                raise ValueError(self.busy_error)
            ident = self.prefix + uuid4().hex
            self.gate.claim(ident)
            self.active, self.cancelled, self.monitoring = ident, threading.Event(), True
            threading.Thread(target=self._run, args=(ident, desired, self.cancelled), daemon=True).start()
        return {'state': 'moving', 'action_id': ident}

    def stop(self, action):
        # Cancellation must never wait behind a vendor RPC or the task lock.
        with self.lock:
            ident, cancelled, monitoring = self.active, self.cancelled, self.monitoring
        if ident is None:
            return {'state': 'idle'}
        cancelled.set()
        try:
            held = self.hold()
        except Exception as exc:
            return {'state': 'error', 'error': str(exc), 'action_id': ident,
                    'physical_state': 'unknown', 'terminal_confirmed': False}
        with self.lock:
            if self.active != ident:
                return {'state': 'error', 'error': self.changed_error}
            if not monitoring:
                # The motion thread already ended, for example on a timeout:
                # confirm the hold from here so ownership is released.
                self.monitoring = True
                threading.Thread(target=self._run, args=(ident, None, cancelled), daemon=True).start()
        return {'state': 'idle' if action == 'stop' else 'cancelling', 'action_id': ident,
                'physical_state': 'holding_requested', 'terminal_confirmed': False, 'hold_feedback': held}

    def _run(self, ident, desired, cancelled):
        status, result = 'error', {}
        try:
            if not cancelled.is_set():
                self.drive(desired, cancelled)
            deadline = time.monotonic() + self.timeout
            goal = None
            stable = 0
            previous = None
            while time.monotonic() < deadline:
                measured = self.read()
                if cancelled.is_set():
                    if goal is None:
                        self.hold()
                        goal = self.goal_of(measured)
                else:
                    goal = desired
                steady = previous is not None and self.steady(measured, previous, goal)
                stable = stable + 1 if steady and self.settled(measured, goal) else 0
                previous = measured
                if stable >= 2:
                    status = 'cancelled' if cancelled.is_set() else 'completed'
                    result = self.summarize(measured)
                    self.gate.release(ident)
                    break
                time.sleep(.1)
            else:
                raise RuntimeError(self.not_confirmed)
        except Exception as exc:
            result = {'error': str(exc), 'physical_outcome': 'unknown'}
            try:
                self.hold()
            except Exception:
                pass
        finally:
            with self.lock:
                self.monitoring = False
                self.latest = {'status': status, 'result': result}
                if status != 'error':
                    self.active = None
            self.notify(ident, status, result, self.tool)
