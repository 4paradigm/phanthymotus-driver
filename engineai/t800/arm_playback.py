"""Finite IK jobs on the T800 arm_servo loop. Only that loop writes motion."""
from __future__ import annotations

import threading
import time
import uuid
from dataclasses import dataclass, field
from functools import cached_property

import numpy as np

from arm_actions import PARTS, WRISTS, request
from arm_paths import MARGIN, Plan, Planner


@dataclass
class Job:
    ident: str = field(default_factory=lambda: "t800_arms_" + uuid.uuid4().hex[:12])
    cancel: threading.Event = field(default_factory=threading.Event)
    replied: threading.Event = field(default_factory=threading.Event)
    plan: Plan | None = None
    accepted: float = 0.
    started: float | None = None
    path_start: float | None = None
    last_write: float | None = None
    sent: int = 0
    end_stamp: int = 0
    end_time: float = 0.


class LocalMotion:
    """State transitions are serialized by the card's admission lock."""

    def __init__(self, card, notify):
        self.card = card
        self.notify = notify
        self.job = None
        self.pending = {}
        self.last_result = None

    @cached_property
    def planner(self):
        return Planner(self.card._ik_raw, self.card._hz, self.card._ik_accel, self.card._ik_jerk)

    def get_pose(self):
        card = self.card
        card._read()
        points = self.planner.pose(card._actual)
        return dict(ok=True, frame=card._raw["frame"], tracking_point=dict(zip(PARTS, WRISTS)),
                    position_m=dict(zip(PARTS, points.tolist())),
                    joints_rad=dict(zip(card._raw["joint_names"], card._actual)),
                    **card._status())

    def submit(self, action, args):
        card = self.card
        job = Job()
        try:
            spec = request(action, args)
            with card.admission_lock:
                if not card._local or card._phase != "running":
                    raise ValueError("start standalone arm_servo and check pause state")
                if self.job:
                    raise ValueError("arms busy, wait for completion")
                if card._enabled and card._dry and not args.get("preview"):
                    raise ValueError("waiting for manual takeover on arm_servo, preview only")
                if not card._dry:
                    card._health()
                    if not card._owned or card._weight < 1:
                        raise ValueError("arm takeover not complete")
                card._read()
                q, body = card._actual, card._body
                baseline = q if card._dry else card._position
                if max(abs(a - b) for a, b in zip(q, baseline)) > card._lead:
                    raise ValueError("tracking error before planning")
                self.job = job

            # A stop, interruption or feedback fault can cancel during IK.
            plan = self.planner.plan(q, body, spec, job.cancel, baseline=baseline)

            with card.admission_lock:
                if self.job is not job or job.cancel.is_set():
                    raise ValueError("planning cancelled")
                card._read()
                if max(abs(a - b) for a, b in zip(q, card._actual)) > .01:
                    raise ValueError("starting pose changed during planning")
                if not card._dry:
                    card._health()
                result = dict(ok=True, dry_run=card._dry, laps=spec.laps,
                              frames=len(plan.samples), duration_s=round((len(plan.samples) - 1) / card._hz, 3),
                              approach_duration_s=round(plan.approach / card._hz, 3),
                              path_duration_s=round((len(plan.samples) - 1 - plan.approach) / card._hz, 3),
                              peak_joint_speed_rad_s=round(plan.peak_speed, 4),
                              speed_scale=spec.speed_scale, planned_speed_scale=round(plan.planned_speed_scale, 4),
                              speed_limited=plan.speed_limited, clearance_m=round(plan.clearance, 5))
                if spec.points is None:
                    result["left"], result["right"] = spec.names
                    result["left_size_cm"], result["right_size_cm"] = spec.sizes_cm
                    if spec.sizes_cm[0] == spec.sizes_cm[1]:
                        result["size_cm"] = spec.sizes_cm[0]
                if plan.cycle_ticks:
                    result["lap_duration_s"] = round(plan.cycle_ticks / card._hz, 3)
                if args.get("preview"):
                    self.job = None
                    return dict(result, status="preview")
                card._sink = card._new_sink()
                card._sink.rebase(baseline)
                card._position = baseline
                job.plan, job.accepted = plan, card._clock()
                self.pending[job.ident] = job.replied
                return dict(result, status="accepted", action_id=job.ident,
                            expected_duration_s=result["duration_s"])
        except Exception as exc:
            with card.admission_lock:
                if self.job is job:
                    self.job = None
            return {"ok": False, "error": str(exc), "hint": "停止本次请求，不要拆成单臂或自动重试"}

    def finish(self, status, reason="", error_rad=None):
        job, self.job = self.job, None
        if not job:
            return
        job.cancel.set()
        if job.plan is None:
            return  # No acceptance was returned during planning.
        card = self.card
        result = self.last_result = dict(action_id=job.ident, status=status, reason=reason,
                                         dry_run=card._dry, sent_frames=job.sent,
                                         final_error_rad=error_rad)
        if status == "completed" and job.path_start is not None and job.last_write > job.path_start:
            elapsed = job.last_write - job.path_start
            planned = (job.sent - 1 - job.plan.approach) / card._hz
            result.update(playback_path_s=round(elapsed, 3),
                          playback_speed_scale=round(job.plan.planned_speed_scale * planned / elapsed, 4))
        card._sink = card._goal = None
        if self.notify:
            def complete():
                if job.replied.wait(2):
                    self.notify(job.ident, status, result, card.PREFIX)
                else:
                    with card.admission_lock:
                        self.pending.pop(job.ident, None)
            threading.Thread(target=complete, name="t800-arm-acp", daemon=True).start()
        else:
            self.pending.pop(job.ident, None)

    def _check_live(self, target):
        card = self.card
        if max(abs(a - b) for a, b in zip(target, card._actual)) > card._lead:
            raise ValueError("tracking error")
        gaps = self.planner.checker.clearances([card._actual, target], card._body)
        if not np.all(gaps >= MARGIN):
            raise ValueError("self_collision during arm control")

    def _check_feedback_age(self):
        card, job = self.card, self.job
        # A fast path can traverse the tracking allowance well before the
        # ordinary feedback timeout. Require correspondingly newer samples.
        age_limit = card._feedback_ms
        if job and job.plan is not None and job.plan.peak_speed > 0:
            age_limit = min(age_limit, 1000 * card._lead / job.plan.peak_speed)
        if not 0 <= card._wall() * 1000 - card._stamp < age_limit:
            raise ValueError("joint feedback stale")

    def tick(self, cycle_start, dt):
        card, job = self.card, self.job
        now = card._clock()
        if job and job.plan is not None and not job.replied.is_set() and now - job.accepted > 2:
            raise ValueError("arm_servo acceptance response timeout")
        playing = job and job.replied.is_set() and job.sent < len(job.plan.samples)
        if card._dry and not playing:
            return
        target = card._position
        if playing:
            if job.started is None:
                job.started = now
            if now - job.started - job.sent / card._hz > 5:
                raise ValueError("arm playback running late")
            target = job.plan.samples[job.sent].tolist()
        if not card._dry:
            self._check_live(target)
        period = 1 / card._hz
        if playing and job.last_write is not None:
            # Allow small scheduling jitter without losing an entire frame.
            # Bound the wait under the admission lock, then recheck freshness.
            early = job.last_write + .95 * period - card._clock()
            if 0 < early <= .002:
                time.sleep(early)
        now = card._clock()
        if now - cycle_start >= .1:
            raise ValueError("arm control checks took too long")
        if not card._dry:
            self._check_feedback_age()
        if playing:
            if job.last_write is not None:
                # A long check followed by a short one can move two writes
                # closer together. Defer the same sample, never skip or clip it.
                dt = now - job.last_write
                if dt >= .1 or (not card._dry and
                                (dt > 2 * period or dt * job.plan.peak_speed >= card._lead)):
                    raise ValueError("arm playback stalled")
                if dt < .95 * period or any(abs(q - p) > dt * v for q, p, v in
                                            zip(target, card._position, card._ik_descriptor.max_velocity)):
                    return
            outcome = card._sink.submit(dict(
                schema="motus.control/1", mode="joint_position", dof=len(target),
                values=target, source="t800:ik", seq=job.sent, priority=50,
                stamp_ms=int(card._wall() * 1000), obs_stamp_ms=card._stamp, ttl_ms=100,
            ))
            if not outcome.applied or card._goal != target:
                raise ValueError(outcome.reason or "planned frame would be clamped")
            if card._clock() >= min(cycle_start + .1, outcome.expires_at_ms / 1000):
                raise ValueError("planned frame expired")

        if card._dry:
            card._counts["dry_run"] += 1
        else:
            velocity = job.plan.velocities[job.sent].tolist() if playing else [0.] * len(target)
            if not all(abs(v) <= limit for v, limit in zip(velocity, card._ik_descriptor.max_velocity)):
                raise ValueError("arm playback exceeded speed limit")
            card._publish(target, velocity, min(1., card._weight + dt / card._ramp))
        card._position = target
        if playing:
            job.last_write = card._clock()
            if job.sent == job.plan.approach:
                job.path_start = job.last_write
            job.sent += 1
            if job.sent == len(job.plan.samples):
                if card._dry:
                    self.finish("completed")
                else:
                    job.end_stamp = int(card._wall() * 1000)
                    job.end_time = card._clock()
        elif job and job.end_stamp:
            error = max(abs(a - b) for a, b in zip(card._actual, target))
            if now - job.end_time > .75:
                raise ValueError(f"arm endpoint not confirmed, error {error:.4f} rad")
            if card._stamp > job.end_stamp and error <= .03:
                self.finish("completed", error_rad=error)
