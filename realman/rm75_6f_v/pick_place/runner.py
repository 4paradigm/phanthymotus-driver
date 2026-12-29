"""Shared lifecycle for RM75 visual motion jobs."""

import threading
from uuid import uuid4

from .motion import ObservationMotion


class MotionJob:
    def __init__(self, prefix, config, completion):
        self.action_id = f"{prefix}_{uuid4().hex}"
        self.config = config
        self.completion = completion
        self.cancel = threading.Event()
        self.done = threading.Event()
        self.sent = self.stop_requested = self.finished = False
        self.stop_error = None
        self.stage = "checking"


class MotionRunner:
    def __init__(self, arm, inputs):
        self.arm, self.inputs = arm, inputs
        self._lock = threading.RLock()
        self._active = self._last_job = None
        self._starting = self._preparing = None
        self._stopping = self._motion_blocked = False
        self._running = True

    def _invalidate_snapshot(self):
        pass

    def _start_error(self, code, message):
        return {"state": "error", "message": message}

    def start(self, args=None):
        with self._lock:
            if self._active or self._starting or self._preparing or self._stopping:
                return self._start_error("busy", "Card is busy; wait before rebinding inputs")
            before = self.inputs.identity()
            token = self._starting = threading.Event()
        error = None
        try:
            self.inputs.start(args, cancel=token)
        except Exception as exc:
            error = str(exc)
        with self._lock:
            self._starting = None
            if before != self.inputs.identity():
                self._invalidate_snapshot()
            if token.is_set() or self._stopping:
                return {"state": "idle"}
            if error is not None:
                return self._start_error("inputs_unavailable", error)
            self._running = True
            return self.dispatch("info", {})

    def stop(self):
        with self._lock:
            if self._stopping:
                return {"state": "stopping"}
            self._stopping = True
            if self._starting:
                self._starting.set()
            self._invalidate_snapshot()
            job = self._interrupt_locked()
        try:
            if job:
                job.done.wait()
            self.inputs.stop()
            with self._lock:
                self._running = False
                return self._idle_reply()
        finally:
            with self._lock:
                self._stopping = False

    def _launch_locked(self, job):
        if self._active or self._motion_blocked or not self.arm.motion_lock.acquire(blocking=False):
            return False
        self._active = job
        try:
            threading.Thread(target=self._worker, args=(job,), name=job.action_id, daemon=True).start()
        except Exception:
            self._active = None
            self.arm.motion_lock.release()
            raise
        return True

    def _request_stop_locked(self, job):
        if job.sent and not job.stop_requested:
            job.stop_requested = True
            try:
                self.arm.command("rm_set_arm_slow_stop")
            except Exception as exc:
                job.stop_error = str(exc)[:200] or type(exc).__name__

    def _interrupt_locked(self):
        if self._preparing:
            self._preparing.set()
        job = self._active
        if job and not job.finished:
            job.cancel.set()
            self._invalidate_snapshot()
            self._request_stop_locked(job)
        return job

    def _verify_stop(self):
        ObservationMotion(self.arm, threading.Event()).settled()

    def _worker(self, job):
        try:
            status = self._run_job(job)
            with self._lock:
                if not job.finished:
                    job.motion.check_cancel()
                terminal = self._finish(job, status)
        except Exception as exc:
            with self._lock:
                self._request_stop_locked(job)
            if job.sent and not job.stop_error:
                try:
                    self._verify_stop()
                except Exception as stop_exc:
                    job.stop_error = str(stop_exc)[:200] or type(stop_exc).__name__
            with self._lock:
                status = self._failure(job, exc)
                terminal = self._finish(job, status)
        try:
            callback, error = job.completion.send(job.action_id, status, self._notice(terminal))
        except Exception as exc:
            callback, error = "failed", str(exc)[:300]
        with self._lock:
            terminal["callback"] = callback
            if error:
                terminal["callback_error"] = error

    def _finish(self, job, status):
        terminal = self._terminal(job, status)
        terminal.update(action_id=job.action_id, result=job.result, callback="pending")
        self._last_job = terminal
        self._active = None
        if not self._motion_blocked:
            self.arm.motion_lock.release()
        job.done.set()
        return terminal
