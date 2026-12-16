"""Offline input/mapping/IK coordinator with one in-flight and one latest slot.

Default IK runs in an isolated subprocess; one coordinator thread waits for IPC.
Injected solver callables are only for offline fault tests. poll() returns diagnostics
and optional offline joints, not an actuator command or execution permission.
"""
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass, field
import threading
import time

from common.teleop_contract import MAX_INPUT_AGE_NS
from .teleop_kinematics import A3Kinematics, WAIST_NAMES, MODEL_SHA256
from .teleop_mapping import RelativeMapping
from .teleop_session import IK_BUDGET_NS, TRACKING_FEEDBACK_AGE_NS, TeleopSession
from .teleop_worker import A3NumericalWorker
from .teleop_trace import TimingTrace


@dataclass(frozen=True)
class RobotFeedback:
    joints: tuple
    waist: tuple
    poses: tuple
    received_ns: int
    sequence: int
    epoch: int


@dataclass(frozen=True)
class SolveJob:
    token: object
    feedback: RobotFeedback
    targets: tuple
    deadline_ns: int
    timing: dict = field(default_factory=dict, compare=False)


class OfflinePipeline:
    FEEDBACK_AGE_NS = TRACKING_FEEDBACK_AGE_NS
    SOLVE_BUDGET_NS = IK_BUDGET_NS
    WAIST_DRIFT_LIMIT_RAD = .15

    LIVE_TRANSLATION_STEP_M = .04
    LIVE_ROTATION_STEP_RAD = .25
    LIVE_SEED_DIVERGENCE_RAD = .20

    def __init__(self, *, clock_id, clock=time.monotonic_ns, scale=1., solver=None,
                 trace=None, live_following=False):
        self.clock, self.clock_id = clock, clock_id
        self.trace = trace or TimingTrace(clock=clock)
        self.lock = threading.RLock()
        self.kinematics = A3Kinematics()
        self.worker = A3NumericalWorker() if solver is None else None
        self.solve = solver or self.worker.solve
        self.mapping = RelativeMapping(scale)
        self.session = TeleopSession(clock_id=clock_id, clock=clock,
                                     baseline_callback=self._calibrate)
        self.feedback = self.baseline_feedback = None
        self.baseline_epoch = None
        self.live_following = bool(live_following)
        self.commanded_seed = None
        self.commanded_seed_generation = None
        self.pool = ThreadPoolExecutor(max_workers=1, thread_name_prefix="a3-offline-ik")
        self.future = self.inflight = self.pending = None
        self.closed = False
        self._preparing = False
        self.last_scheduled = None

    def update_feedback(self, joints, waist, *, received_ns, sequence, epoch, clock_id):
        with self.lock:
            if self.closed:
                raise ValueError("pipeline_closed")
            if clock_id != self.clock_id:
                raise ValueError("feedback_clock_mismatch")
            for value in (received_ns, sequence, epoch):
                if type(value) is not int or value < 0:
                    raise ValueError("invalid_feedback_metadata")
            if not 0 <= self.clock()-received_ns <= self.FEEDBACK_AGE_NS:
                raise ValueError("feedback_stale")
            old = self.feedback
            if old and (epoch < old.epoch or epoch == old.epoch and
                        (sequence <= old.sequence or received_ns < old.received_ns)):
                raise ValueError("old_feedback")
            # FK validates all 14 joints and all waist values before cache replacement.
            fk_start = self.clock()
            self.trace.event("feedback_fk_started", sequence=sequence)
            poses = self.kinematics.forward(joints, waist=waist)
            self.trace.observe("feedback_fk", self.clock()-fk_start)
            self.trace.observe("feedback_receive_to_fk_end", self.clock()-received_ns)
            snapshot = RobotFeedback(tuple(joints), tuple(waist[k] for k in WAIST_NAMES),
                                     poses, received_ns, sequence, epoch)
            if old and old.epoch != epoch:
                self.session.stop()
                self.mapping.anchor = None
                self.pending = None
                if self.worker:
                    self.worker.interrupt()
            elif old and received_ns-old.received_ns > self.FEEDBACK_AGE_NS:
                self.session.pause("feedback_gap")
                self.pending = None
            self.feedback = snapshot
            self.trace.event("feedback_cached", sequence=sequence, epoch=epoch, received_ns=received_ns)

    def _fresh_feedback(self, *, max_age_ns=None):
        value = self.feedback
        age_limit = self.FEEDBACK_AGE_NS if max_age_ns is None else max_age_ns
        if value is None or not 0 <= self.clock()-value.received_ns <= age_limit:
            raise ValueError("feedback_stale")
        return value

    def _calibrate(self, frame):
        feedback = self._fresh_feedback()
        self.mapping.calibrate(frame, feedback.poses)
        self.baseline_feedback = feedback
        # Callback executes before TeleopSession increments its mapping epoch.
        self.baseline_epoch = self.session.mapping_epoch + 1
        self.commanded_seed = None
        self.commanded_seed_generation = None

    def start(self):
        with self.lock:
            if self.closed:
                raise ValueError("pipeline_closed")
            return self.session.start()

    def receive(self, frame):
        with self.lock:
            if self.closed:
                return False
            before = self.session.generation
            try:
                return self.session.receive(frame)
            finally:
                if (self.worker and self.future is not None and self.session.generation != before
                        and not self.session.mapped):
                    self.worker.interrupt()
                    self.pending = None

    def _feedback_for_mapping(self):
        feedback = self._fresh_feedback()
        baseline = self.baseline_feedback
        if (baseline is None or self.baseline_epoch != self.session.mapping_epoch
                or not self.session.mapped or self.mapping.anchor is None):
            raise ValueError("geometric_baseline_required")
        if feedback.epoch != baseline.epoch:
            raise ValueError("feedback_epoch_changed")
        if max(abs(a-b) for a, b in zip(feedback.waist, baseline.waist)) > self.WAIST_DRIFT_LIMIT_RAD:
            raise ValueError("waist_changed_recalibrate")
        return feedback

    def submit_latest(self):
        with self.lock:
            if self.closed or self._preparing:
                return False
            intent = self.session.intent()
            if intent is None:
                self.pending = None
                return False
            token, frame = intent
            try:
                feedback = self._feedback_for_mapping()
            except ValueError as exc:
                self.session.pause(str(exc))
                self.pending = None
                raise
            if token == self.last_scheduled or self.pending and self.pending.token == token:
                return False
            job = SolveJob(token, feedback, self.mapping.targets(frame), min(
                token.received_ns + MAX_INPUT_AGE_NS,
                feedback.received_ns + self.FEEDBACK_AGE_NS,
                self.clock() + self.SOLVE_BUDGET_NS))
            if self.future is not None:
                self.pending = job
            else:
                self._launch(job)
            return True

    def _launch(self, job):
        job.timing["submitted_ns"] = self.clock()
        self.trace.event("solve_submitted", sequence=job.token.sequence,
            generation=job.token.generation, feedback_ns=job.feedback.received_ns,
            deadline_ns=job.deadline_ns)
        self.inflight = job
        self.last_scheduled = job.token
        self.future = self.pool.submit(self._solve_job, job)

    def _solve_job(self, job):
        if self.worker:
            self.worker.last_timing = None
        job.timing["thread_start_ns"] = self.clock()
        self.trace.observe("numerical_thread_queue", job.timing["thread_start_ns"]-job.timing["submitted_ns"])
        self.trace.event("solve_started", sequence=job.token.sequence)
        try:
            return self._call_solver(job)
        finally:
            job.timing["completed_ns"] = self.clock()
            self.trace.observe("numerical_call_wall", job.timing["completed_ns"]-job.timing["thread_start_ns"])
            if self.worker and self.worker.last_timing:
                ipc = dict(self.worker.last_timing)
                job.timing["worker"] = ipc
                pairs = {"worker_call_lock_wait": ("call_ns", "lock_ns"),
                    "ik_child_wall": ("solve_start_ns", "solve_end_ns"),
                    }
                if ipc.get("cross_process_clock_comparable"):
                    pairs.update(ipc_outbound_and_child_dispatch=("send_start_ns", "request_received_ns"),
                                 ipc_return_and_decode=("solve_end_ns", "call_end_ns"))
                elif "solve_end_ns" in ipc:
                    # Python 3.9 macOS monotonic_ns has a process-local origin.
                    # Only subtract within-process durations, never those epochs.
                    self.trace.observe("ipc_and_dispatch_combined",
                        ipc["call_end_ns"]-ipc["send_start_ns"]
                        -(ipc["solve_end_ns"]-ipc["solve_start_ns"]))
                for name, (start, end) in pairs.items():
                    if start in ipc and end in ipc:
                        self.trace.observe(name, ipc[end]-ipc[start])
                if "solve_cpu_ns" in ipc:
                    self.trace.observe("ik_child_cpu", ipc["solve_cpu_ns"])
            self.trace.event("solve_completed", sequence=job.token.sequence)

    def _call_solver(self, job):
        kwargs = {"waist": dict(zip(WAIST_NAMES, job.feedback.waist))}
        seed = job.feedback.joints
        if self.live_following:
            with self.lock:
                cmd_seed = self.commanded_seed
                cmd_gen = self.commanded_seed_generation
            if (cmd_seed is not None and cmd_gen == job.token.generation
                    and max(abs(a-b) for a, b in zip(cmd_seed, job.feedback.joints))
                        <= self.LIVE_SEED_DIVERGENCE_RAD):
                seed = cmd_seed
        if self.worker:
            remaining = job.deadline_ns-self.clock()
            if remaining <= 0:
                raise ValueError("ik_worker_timeout")
            token = job.token
            kwargs.update(timeout_ns=remaining, identity={
                "session_epoch": token.session_epoch, "generation": token.generation,
                "mapping_epoch": token.mapping_epoch, "identity": token.identity,
                "source_sequence": token.sequence, "received_ns": token.received_ns,
                "deadline_ns": job.deadline_ns, "feedback_epoch": job.feedback.epoch,
                "feedback_sequence": job.feedback.sequence})
            if self.live_following:
                kwargs.update(translation_step_limit_m=self.LIVE_TRANSLATION_STEP_M,
                              rotation_step_limit_rad=self.LIVE_ROTATION_STEP_RAD)
        return self.solve(job.targets, seed, **kwargs)

    def prepare_worker(self):
        """Explicit recovery only; no old target is submitted during warm-up."""
        with self.lock:
            if self.closed or self.worker is None or self._preparing:
                raise ValueError("worker_prepare_unavailable")
            if self.future is not None and not self.future.done():
                raise ValueError("worker_still_busy")
            self.session.pause("worker_preparing")
            self.pending = None
            # Discard terminal results from the old child before its replacement.
            self.future = self.inflight = None
            self._preparing = True
        succeeded = False
        try:
            epoch = self.worker.prepare()
            succeeded = True
            return epoch
        finally:
            with self.lock:
                self._preparing = False
                if not self.closed:
                    self.session.pause("worker_ready_regrip_required" if succeeded else "worker_unavailable")

    def _valid(self, job):
        if self.closed or self.clock() >= job.deadline_ns or not self.session.accepts_inflight(job.token):
            return False
        try:
            feedback = self._feedback_for_mapping()
        except ValueError:
            return False
        # A new observation does not refresh a job's original source deadline.
        return (feedback.epoch == job.feedback.epoch
                and max(abs(a-b) for a, b in zip(feedback.joints, job.feedback.joints)) <= .05
                and max(abs(a-b) for a, b in zip(feedback.waist, job.feedback.waist)) <= self.WAIST_DRIFT_LIMIT_RAD)

    def poll(self):
        with self.lock:
            if self.future is None or not self.future.done():
                return None
            future, job = self.future, self.inflight
            self.future = self.inflight = None
            result = {"offline": True, "output_active": False,
                      "token": job.token, "feedback_epoch": job.feedback.epoch,
                      "model_sha256": MODEL_SHA256,
                      "source_sequence": job.token.sequence, "received_ns": job.token.received_ns,
                      "deadline_ns": job.deadline_ns, "accepted": False, "joints": None}
            now = self.clock()
            job.timing["polled_ns"] = now
            if "completed_ns" in job.timing:
                self.trace.observe("result_wait_for_poll", now-job.timing["completed_ns"])
            self.trace.observe("source_to_poll", now-job.token.received_ns)
            self.trace.event("result_polled", sequence=job.token.sequence,
                remaining_ms=(job.deadline_ns-now)/1e6)
            result["stage_timing"] = dict(job.timing)
            result["validity_diagnostics"] = {
                "remaining_ms_at_poll": (job.deadline_ns-now)/1e6,
                "source_deadline_ms": (job.token.received_ns+MAX_INPUT_AGE_NS-now)/1e6,
                "feedback_deadline_ms": (job.feedback.received_ns+self.FEEDBACK_AGE_NS-now)/1e6,
                "session_generation": self.session.generation,
                "job_generation": job.token.generation,
                "session_engaged": self.session.engaged}
            baseline = self.baseline_feedback
            result["geometry_diagnostics"] = {
                "base_frame": "pelvis_link", "targets": job.targets,
                "measured_palms": job.feedback.poses,
                "baseline_palms": baseline.poses if baseline else None,
                "waist": job.feedback.waist,
                "feedback_ns": job.feedback.received_ns,
                "input_age_ms_at_poll": (self.clock()-job.token.received_ns)/1e6,
                "feedback_age_ms_at_poll": (self.clock()-job.feedback.received_ns)/1e6}
            try:
                solved = future.result()
            except Exception as exc:
                result.update(reason=str(exc) if str(exc).startswith("ik_worker_") else "ik_failed",
                              error=str(exc))
                if not self.closed and self.session.generation == job.token.generation:
                    self.session.pause(result["reason"])
                    self.pending = None
            else:
                if not self._valid(job):
                    result["reason"] = "obsolete_or_expired_result"
                else:
                    result.update(accepted=solved.accepted, reason=solved.reason,
                                  joints=solved.joints,
                                  position_errors_m=solved.position_errors_m,
                                   orientation_errors_rad=solved.orientation_errors_rad)
                    result["ik_diagnostics"] = solved.diagnostics
                    result["error_reference"] = ("bounded_reference" if solved.diagnostics
                        and "reference" in solved.diagnostics else "requested_target")
                    if not solved.accepted:
                        self.session.pause(solved.reason)
                        self.pending = None
                        self.commanded_seed = None
                        self.commanded_seed_generation = None
                    elif self.live_following:
                        self.commanded_seed = tuple(solved.joints)
                        self.commanded_seed_generation = job.token.generation
            self.trace.event("candidate_decision", sequence=job.token.sequence,
                accepted=result["accepted"], reason=result.get("reason"))
            # Deliver the completed candidate before scheduling more numerical
            # work. The caller then submit_latest() using the newest input AND
            # feedback, instead of launching a snapshot captured while busy.
            # No timestamp on an old request is refreshed or retried.
            self.pending = None
            return result

    def stop(self):
        with self.lock:
            self.session.stop()
            self.pending = None
            self.mapping.anchor = None
            self.commanded_seed = None
            self.commanded_seed_generation = None
            if self.worker:
                self.worker.interrupt()

    def close(self):
        with self.lock:
            self.stop()
            self.closed = True
        if self.worker:
            self.worker.close()
        self.pool.shutdown(wait=False, cancel_futures=True)
