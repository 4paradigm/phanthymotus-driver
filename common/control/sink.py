"""ControlSink — every check a command passes before it reaches a motor.

One shared implementation rather than one per driver. There are fourteen
bundles in this repo; a safety chain copied fourteen times is a safety chain
that diverges fourteen ways, and the copy that drifts is the one on the robot
you are not looking at.

The chain, in order. The distinction between *dropped* and *rejected* runs
through all of it: dropped is the network being a network, rejected is somebody
having wired something up wrong, and only the second is worth waking a person
for.

  1. contract        schema / mode / dof / unit quaternions      → REJECTED
  2. freshness       ttl expiry, stale observation, seq regress  → DROPPED
  3. arbitration     priority, then latest seq                   → DROPPED
  4. step clamp      max_delta_per_step, optional velocity cap   → CLAMPED
  5. hard limits     position bounds, max_velocity               → REJECTED
  6. collision       *not implemented* — see below
  7. force-torque    per-axis absolute threshold                 → ABORTED
  8. continuity      *caller's job* — see below
  9. watchdog        no valid command within watchdog_ms         → hold
 10. escalation      N consecutive watchdog periods              → stand down

**The two ways this stops are not the same stop, and conflating them cost a
robot an afternoon.** A force-torque abort means the arm hit something: the next
command is precisely the one that must not run, so it latches and only `reset()`
clears it. A watchdog escalation means nobody has spoken for a while — its job,
per step 10's own reasoning below, is to escalate the *response* so the arm does
not hang in the air while an agent believes the action is still running. It is
not a fault report, and it must not need a human.

Making both latch produced a rule that contradicted itself: silence for four
watchdog periods resumed on its own, silence for five needed an operator to tear
the card down and rebuild it. Nothing about the robot differs across that 200 ms.
Worse, the thing that routinely produces it is ordinary — restarting the card
upstream takes longer than five periods, so reconfiguring a policy bricked the
driver until somebody noticed.

A stood-down sink therefore resumes on the next command that passes every check
above. That is safe for the same reason the ordinary watchdog hold is safe:
freshness (step 2) means a resuming command was computed from a recent
observation, and the step clamp (step 4) still holds against `_last_values`,
which survives. Whatever wires this class to a topic should announce the
resumption, exactly as it should for a hold.

Two of those are honest gaps rather than implementations:

**6. Collision re-validation is not here and cannot be faked.** MoveIt Pro
checks every point of a chunk against a planning scene, with padding, and keeps
monitoring the scene so that an object appearing mid-run stops the robot. We
have no planning scene — only a URDF from a driver's `resource` tool, with no
scene representation and no FK/collision runtime. `workspace` (an optional
Cartesian bounding box in the descriptor) catches a policy running away; it
catches nothing at all on a tabletop. Until a scene representation exists, the
real mitigations are procedural: run in simulation until you trust the policy,
then first real runs at reduced speed with a person and a physical e-stop.

**8. Continuity — smoothing, densifying and blending chunks, and sizing the
committed window — belongs to whatever executes a trajectory, which is the
driver's own controller.** It is named in the chain because it is part of
getting this right, not because this class does it. One consequence is worth
stating where the driver author will read it: the committed window must be at
least the p99 inference latency or the robot pauses between chunks, and the
larger it is the longer e-stop takes to actually stop — that trade-off has to
be made deliberately and reported in `info()`, not defaulted.

**A pause is not a safe state.** When commands stop arriving the robot holds,
and it resumes the moment a valid command lands — without warning. The `ttl_ms`
check is what keeps it from resuming on a stale command, so `ttl_ms` has to be
set from measured latency; set it generously and the protection is gone while
still appearing to be there. Whatever wires this class to a topic should
announce the resume on the activity stream.

ROS-free on purpose, like `common/lifecycle.py`: decoding a topic is the
driver's job, a plain dict arrives here, and the whole chain is testable with a
fake clock on a laptop. See tests/test_control_sink.py.
"""

from __future__ import annotations

import math
import time
from dataclasses import dataclass, field
from enum import Enum

from . import rotation, sync_chunk
from .descriptor import SCHEMA, SYNC_SCHEMA, Descriptor, _finite_number, parse_descriptor


class Verdict(str, Enum):
    APPLIED = "applied"
    CLAMPED = "clamped"      # applied, but a step was limited on the way
    DROPPED = "dropped"      # stale, out of order, or outranked — routine
    REJECTED = "rejected"    # contract or limit violation — somebody must see this
    ABORTED = "aborted"      # force-torque, or escalation after repeated silence


# Verdicts that mean the command never reached `apply`.
_NOT_APPLIED = (Verdict.DROPPED, Verdict.REJECTED, Verdict.ABORTED)


@dataclass
class Outcome:
    verdict: Verdict
    reason: str = ""
    values: tuple[float, ...] | None = None
    warnings: list[str] = field(default_factory=list)
    # Applied commands only. Same monotonic clock and units as ControlSink.clock.
    expires_at_ms: float | None = None
    sync_token: object | None = None  # local to the hardware adapter; never on the wire

    @property
    def applied(self) -> bool:
        return self.verdict in (Verdict.APPLIED, Verdict.CLAMPED)


def _monotonic_ms() -> int:
    """内部计时用：看门狗、速度、仲裁新鲜度。单调，不受 NTP 跳变影响。"""
    return int(time.monotonic() * 1000)


def _wall_ms() -> int:
    """**只**用来和消息里的 `stamp_ms` / `obs_stamp_ms` 比。

    那两个字段由**另一个进程**打上，`motus.control/1` 把它们定义成 Unix 毫秒
    （`actucore/plugins/vla/plugin.py` 发的就是 `int(time.time() * 1000)`）。拿单调
    时钟去减一个 Unix 时间戳，得到的是「本机开机至今」减「1970 至今」——一个约
    -1.79e12 的数。

    后果不是报错，是**整条新鲜度检查静音**：`age` 永远是个巨大的负数，永远小于任何
    `ttl`，于是过期指令和陈旧观测**全部放行**。实测：一条一小时前生成、基于一小时前
    观测的指令，verdict 是 `applied`。

    而这正是这个类的文档特意警告过的那件事 ——「set it generously and the protection
    is gone while still appearing to be there」。它比那还糟：不是设得宽，是根本没在比。

    内部计时仍然用单调时钟。跨进程比较需要共同的纪元，而时长测量不需要、且不该被
    NTP 跳变影响 —— 两件事两个时钟，不是一个疏忽。
    """
    return int(time.time() * 1000)


class ControlSink:
    """Gate between a command source and a driver's `apply`.

    Args:
        descriptor: the driver's declaration; a dict is parsed, a `Descriptor`
            is used as-is.
        apply: `(values: tuple[float, ...], gripper: float | None) -> None`.
            Called only for commands that pass every check.
        on_watchdog: called once when `watchdog_ms` elapses with no valid
            command. Defaults to a no-op meaning "hold"; a driver that can do
            better — decelerate to a stop, return to a safe pose — should pass
            its own.
        on_abort: called once when the watchdog has fired
            `escalate_after` times in a row, or when a force-torque threshold is
            crossed. Defaults to `on_watchdog`. This is what keeps a robot from
            holding an arm in the air indefinitely while the agent believes the
            action is still running.
        escalate_after: consecutive watchdog periods before escalating.
        hold_on_command_expiry: for velocity sinks, also call on_watchdog when
            the applied command or its observation expires. These holds do not
            count toward the command-loss watchdog escalation.
        clock: `() -> int` milliseconds, monotonic — 内部计时（看门狗、速度）。
            Injected for tests.
        wall_clock: `() -> int` Unix 毫秒 —— **只**用来和消息里的 `stamp_ms` /
            `obs_stamp_ms` 比，因为那两个字段是另一个进程按 Unix 纪元打的。
            默认 `_wall_ms`；测试注入。两个时钟不是疏忽，见 `_wall_ms`。
        max_ttl_ms: optional upper bound on the requested lifetime.
        future_tolerance_ms: optional maximum lead for command and observation stamps.
        require_observation: reject commands without an observation timestamp.
        min_stamp_ms: optional Unix timestamp of the current control session.
        require_live_lease: reject commands exactly at their expiry boundary.
        sync_buffered: validate buffered sync steps at the nominal control period,
            not the interval between their arrivals. Use only when apply buffers
            the chunk and the backend schedules its own bounded execution.
        clamp_joint_velocity: for continuous joint positions, reject raw out-of-bounds
            targets and cap each step by max_velocity times elapsed monotonic time.
            Sync steps retain their strict velocity check.
    """

    def __init__(
        self,
        descriptor,
        apply,
        *,
        on_watchdog=None,
        on_abort=None,
        escalate_after: int = 5,
        hold_on_command_expiry: bool = False,
        clock=None,
        wall_clock=None,
        max_ttl_ms: float | None = None,
        future_tolerance_ms: float | None = None,
        require_observation: bool = False,
        min_stamp_ms: float | None = None,
        require_live_lease: bool = False,
        sync_buffered: bool = False,
        clamp_joint_velocity: bool = False,
    ):
        self.descriptor: Descriptor = (
            descriptor if isinstance(descriptor, Descriptor) else parse_descriptor(descriptor)
        )
        if escalate_after < 1:
            raise ValueError("escalate_after must be at least 1")
        if clamp_joint_velocity and self.descriptor.mode != "joint_position":
            raise ValueError("clamp_joint_velocity requires joint_position")

        # Where the orientations live. Derived once: the descriptor is frozen
        # precisely so cached values like this cannot go stale under a running
        # sink. `_quat_component_indices` is the same information as a set, so
        # the per-value loops can skip those slots with one lookup.
        self._eef_quat_offsets = self.descriptor.eef_quat_offsets
        self._quat_component_indices = frozenset(
            offset + i for offset in self._eef_quat_offsets for i in range(4)
        )
        # 声明为 advisory 的那些维：驱动收下但不执行（见 `descriptor.Group`）。
        # 检查一个不会被执行的数没有意义 —— 而更糟的是，一个为「这台机器人动不
        # 了这个轴」而卡死的限位会把**整条**指令拒掉，连同那些本可以执行的维。
        # G1 的 1 自由度腰上就是这样：25 步全数在 waist_roll 的 ±0.02 处被拒。
        self._advisory_indices = self.descriptor.advisory_indices

        self._apply = apply
        self._on_watchdog = on_watchdog
        self._on_abort = on_abort if on_abort is not None else on_watchdog
        if self.descriptor.sync_chunk is not None and not callable(self._on_abort):
            raise ValueError("sync_chunk requires a physical hold callback")
        self._escalate_after = escalate_after
        self._hold_on_command_expiry = hold_on_command_expiry
        self._clock = clock or _monotonic_ms
        # **故意不回退到 `clock`。** 「只注入 clock 就让两个时钟合一」正是让这个
        # bug 活下来的那个条件：测试于是永远在「stamp 和 now 同一个纪元」的前提下
        # 跑，而那恰恰是真实链路上不成立的。要同一个纪元的测试必须显式说出来。
        self._wall_clock = wall_clock or _wall_ms
        self._max_ttl_ms = max_ttl_ms
        self._future_tolerance_ms = future_tolerance_ms
        self._require_observation = require_observation
        self._min_stamp_ms = min_stamp_ms
        self._require_live_lease = require_live_lease
        self._sync_buffered = sync_buffered
        self._clamp_joint_velocity = clamp_joint_velocity

        # Last command actually applied — the baseline for step clamping and
        # for the velocity check.
        self._last_values: tuple[float, ...] | None = None
        self._last_apply_ms: int | None = None
        self._command_expires_ms: float | None = None
        # Highest-priority source seen recently, and the last seq per source.
        self._holder: str | None = None
        self._holder_priority: int = 0
        self._holder_seen_ms: int = 0
        self._seq_by_source: dict[str, int] = {}

        self._active = False           # has anything ever been applied
        self._holding = False          # watchdog has fired and not yet cleared
        # The two stops. `_latched` is force-torque: nothing runs until reset().
        # `_stood_down` is watchdog escalation: the next command that passes
        # every check resumes. See the header for why they differ.
        self._latched = False
        self._stood_down = False
        self._watchdog_strikes = 0
        self._last_watchdog_ms: int | None = None

        # Only a driver with a trusted, serialized measured-state/stop adapter may opt in.
        self._sync_lease: sync_chunk.Lease | None = None
        self._measured: sync_chunk.Measured | None = None
        self._sync_feedback_stamp = 0
        self._sync_motion_stamp = 0
        # None marks a retired session; chunk=-1 marks an invalidated generation.
        self._sync_epochs: dict[tuple[str, str], tuple[int, int, int] | None] = {}
        self._sync_sessions: dict[str, str] = {}
        self._sync_receipts: list[dict] = []

        self.counters: dict[str, int] = {}

    # ── public API ───────────────────────────────────────────────────────────

    def submit(self, message: dict) -> Outcome:
        """Run one command through the chain. Calls `apply` only if it passes."""
        if self._latched:
            return self._count(Outcome(Verdict.ABORTED, "sink is aborted; call reset()"))

        now, wall = self._clock(), self._wall_clock()
        expired = self._sync_timeout(now, wall)
        if expired is not None:
            return self._count(expired)
        mode = message.get("execution_mode", "continuous") if isinstance(message, dict) else "continuous"
        if mode not in ("continuous", "sync_chunk"):
            return self._count(Outcome(Verdict.REJECTED, "unknown execution_mode"))
        is_sync = mode == "sync_chunk"
        if is_sync and self.descriptor.sync_chunk is None:
            return self._count(Outcome(Verdict.REJECTED, "driver does not advertise sync_chunk"))
        prior = self._sync_lease
        if prior is not None and prior.reason is not None:
            return self._count(Outcome(Verdict.DROPPED, "sync hold awaits physical confirmation"))

        outcome = self._check_contract(message)
        if outcome is not None:
            return self._count(outcome)

        same = prior is not None and is_sync and sync_chunk.identity(message) == prior.step.identity
        hold_on_expiry = self._hold_on_command_expiry and any(message["values"])
        freshness = self._check_freshness(message, wall, sync=is_sync, subsequent=same,
                                          contending=prior is not None, hold_on_expiry=hold_on_expiry)
        if isinstance(freshness, Outcome):
            return self._count(freshness)  # stale traffic cannot break a different valid lease
        expires_at_ms = now + freshness
        priority = message.get("priority", 0)
        if (is_sync or prior is not None) and not _finite_number(priority):
            return self._count(Outcome(Verdict.REJECTED, "priority must be finite"))

        step = None
        if is_sync:
            try:
                step = sync_chunk.Step.parse(message, self.descriptor)
            except ValueError as exc:
                outcome = Outcome(Verdict.REJECTED, str(exc))
                return self._count(self._sync_reject(outcome, wall) if same else outcome)
            if (same and step.frozen == prior.step.frozen and step.index <= prior.step.index
                    and step.seq + prior.step.index - step.index == prior.step.seq):
                return self._count(Outcome(Verdict.DROPPED, "sync step replay"))
            if not same and not (wall < step.deadline <= message["stamp_ms"] + self.descriptor.sync_chunk.chunk_deadline_ms):
                return self._count(Outcome(Verdict.DROPPED, "sync chunk deadline is expired or over budget"))
        if prior is not None and not same:
            return self._count(self._sync_contender(message, step, int(priority), wall))

        dt = None
        if step is not None:
            outcome = self._check_sync_step(message, step, now, wall)
            if outcome is not None:
                return self._count(self._sync_reject(outcome, wall))
        elif self._clamp_joint_velocity and self._last_apply_ms is not None:
            if now <= self._last_apply_ms:
                return self._count(Outcome(
                    Verdict.DROPPED, "command arrived without advancing clock since previous apply"
                ))
            dt = (now - self._last_apply_ms) / 1000.0
        outcome = self._check_arbitration(message, now, record=step is None)
        if outcome is not None:
            return self._count(self._sync_reject(outcome, wall))

        values = tuple(float(v) for v in message["values"])
        warnings: list[str] = []

        previous = self._last_values
        if step is not None or self._clamp_joint_velocity:
            outcome = self._check_positions(values)
            if outcome is not None:
                return self._count(self._sync_reject(outcome, wall))
        if step is not None:
            if prior is None:
                previous = self._measured.values
            elif self._sync_buffered and now < self._last_apply_ms:
                outcome = Outcome(Verdict.REJECTED, "monotonic clock regressed between sync steps")
                return self._count(self._sync_reject(outcome, wall))
            if prior is None or self._sync_buffered:
                # Inference and transport timing are not velocity allowances for buffered steps.
                dt = min(self.descriptor.watchdog_ms / 1000.0,
                         1.0 / (self.descriptor.max_hz or self.descriptor.expected_hz or 1000))
            else:
                dt = (now - self._last_apply_ms) / 1000.0
            values, clamped = self._clamp_step(values, previous)
        elif dt is not None:
            values, clamped = self._clamp_step(values, velocity_dt=dt)
        else:
            values, clamped = self._clamp_step(values)
        if clamped:
            warnings.append(
                f"step clamped on {len(clamped)} joint(s): {', '.join(clamped)}"
            )

        outcome = self._check_hard_limits(values, now, previous, dt=dt)
        if outcome is not None:
            return self._count(self._sync_reject(outcome, wall))

        gripper = message.get("gripper")
        if step is None:
            self._apply(values, float(gripper) if gripper is not None else None)
            if self.descriptor.sync_chunk is not None:
                self._measured = None  # pre-motion feedback must not grant a new lease
                self._sync_motion_stamp = max(self._sync_motion_stamp, self._wall_clock())
        else:
            source, session, generation, chunk = step.identity
            previous_session = self._sync_sessions.get(source)
            if previous_session is not None and previous_session != session:
                self._sync_epochs[source, previous_session] = None
            self._sync_sessions[source] = session
            self._sync_epochs[source, session] = generation, chunk, step.seq
            if prior is None:
                self._sync_lease = sync_chunk.Lease(step, now + step.deadline - wall, now, wall)
            try:
                success = self._apply(values, None)
            except Exception:
                success = False  # partial hardware application is not safely reversible here
            if success is not None and success is not True:
                return self._count(self._stop_sync("sync apply failed", self._wall_clock()))
            self._record_holder(message, now, sync=True)

        self._last_values = values
        self._last_apply_ms = now
        self._command_expires_ms = expires_at_ms if hold_on_expiry else None
        self._active = True
        self._holding = self.sync_abort_token is not None
        # A command that passed every check is the evidence the silence is over,
        # so it is also what ends a stand-down. Cleared here rather than at the
        # top of submit(): a command that then gets dropped or rejected is not
        # evidence of anything.
        self._stood_down = False
        self._watchdog_strikes = 0
        self._last_watchdog_ms = None

        token = None
        if step is not None:
            lease = self._sync_lease
            expires_at_ms = min(expires_at_ms, lease.expires)
            received_wall = self._wall_clock()
            lease.step, lease.activity = step, now
            lease.after_wall = max(lease.after_wall, wall, received_wall)
            expired = self._sync_timeout(self._clock(), received_wall)
            if expired is not None:
                return self._count(expired)
            if step.index + 1 == step.size and lease.reason is None:
                token = lease.token = object()
        verdict = Verdict.CLAMPED if clamped else Verdict.APPLIED
        return self._count(Outcome(verdict, values=values, warnings=warnings,
                                   expires_at_ms=expires_at_ms, sync_token=token))

    def tick(self) -> Outcome | None:
        """Drive the watchdog and, when enabled, the applied command deadline.

        Returns an `Outcome` when a command expires, the watchdog fires, or it
        escalates. Idle before the first command is not a watchdog
        condition: nothing has been promised yet, and firing here would mean
        every card reports a fault before it is used.
        """
        now = self._clock()
        lease = self._sync_lease
        if lease is not None:
            outcome = self._sync_timeout(now, self._wall_clock())
        else:
            outcome = self._watchdog_tick(now, self._last_apply_ms)
        return self._count(outcome) if outcome is not None else None

    def _watchdog_tick(self, now, activity):
        # A stood-down sink stops ticking until something resumes it: otherwise
        # every further period would fire `on_abort` again, and a driver whose
        # abort handler returns to a safe pose would keep re-issuing that.
        if self._latched or self._stood_down or activity is None:
            return None

        since = now - activity
        if self._command_expires_ms is not None and now >= self._command_expires_ms:
            expires_before_or_at_watchdog = (
                self._last_apply_ms is None
                or self._command_expires_ms - self._last_apply_ms <= self.descriptor.watchdog_ms
            )
            if expires_before_or_at_watchdog:
                self._command_expires_ms = None
                self._holding = True
                if since >= self.descriptor.watchdog_ms:
                    self._last_watchdog_ms = now
                if self._on_watchdog is not None:
                    self._on_watchdog()
                return Outcome(Verdict.DROPPED, "applied command or observation expired; holding")
        if since < self.descriptor.watchdog_ms:
            return None
        self._command_expires_ms = None

        # One strike per elapsed watchdog period, not one per tick — otherwise
        # the escalation threshold would depend on how often the caller ticks.
        if self._last_watchdog_ms is not None and (
            now - self._last_watchdog_ms < self.descriptor.watchdog_ms
        ):
            return None

        self._last_watchdog_ms = now
        self._holding = True
        self._watchdog_strikes += 1
        if self._sync_lease is not None:
            # One stop per lease: repeated ticks must not restart the hardware's stop.
            return self._stop_sync("sync watchdog expired", self._wall_clock(), watchdog=True)

        if self._watchdog_strikes >= self._escalate_after:
            return self._stand_down(
                f"no valid command for {self._watchdog_strikes} watchdog periods "
                f"({since} ms)"
            )

        if self._on_watchdog is not None:
            self._on_watchdog()
        return Outcome(
            Verdict.DROPPED,
            f"watchdog: no valid command for {since} ms (strike "
            f"{self._watchdog_strikes}/{self._escalate_after})",
        )

    def force_torque(self, readings) -> Outcome | None:
        """Feed a force-torque sample. Aborts immediately if any axis is over.

        Returns an `Outcome` when it aborts, `None` otherwise. A robot whose
        descriptor declares `force_torque: null` has no thresholds, so this is a
        no-op there — deliberately visible in the descriptor rather than in the
        absence of a call.
        """
        thresholds = self.descriptor.force_torque
        # Checked even while stood down: a stood-down sink is one nobody is
        # talking to, not one whose arm has stopped being able to hit something.
        if thresholds is None or self._latched:
            return None
        for i, value in enumerate(readings):
            if i >= len(thresholds):
                break
            if abs(float(value)) > thresholds[i]:
                return self._count(self._abort(
                    f"force-torque axis {i} at {value} exceeds {thresholds[i]}"
                ))
        return None

    def rebase(self, actual_values) -> None:
        """Synchronise the slew baseline after a driver's confirmed output.

        This is not a command or a reset: no source, sequence, watchdog time or
        abort state changes. In particular, confirming a watchdog zero cannot
        renew the command that expired. Call outside an in-progress submit,
        whose successful tail records the values it applied.
        """
        if not isinstance(actual_values, (list, tuple)) or len(actual_values) != self.descriptor.dof:
            raise ValueError("baseline values must match descriptor.dof")
        if not all(_finite_number(value) for value in actual_values):
            raise ValueError("baseline values must be finite numbers")
        self._last_values = tuple(float(value) for value in actual_values)

    def reconfigure(self, descriptor) -> None:
        """Update limits/rate without clearing admission or execution state.

        The action layout and anything used by cached index tables must stay
        identical. A driver changing the physical action space needs a new
        session, rather than reinterpreting an old source's sequence in place.
        The caller serialises this with submit/tick, as with the other APIs.
        """
        candidate = descriptor if isinstance(descriptor, Descriptor) else parse_descriptor(descriptor)
        for name in (
            "mode", "dof", "joint_names", "units", "groups", "frame",
            "end_effector", "force_torque", "zero_immediate", "sync_chunk",
        ):
            if getattr(candidate, name) != getattr(self.descriptor, name):
                raise ValueError(f"reconfigure cannot change descriptor.{name}")
        if self._sync_lease is not None:
            raise ValueError("reconfigure requires physical termination of the active sync lease")
        if candidate.sync_chunk is not None:
            self._measured = None  # obtain feedback validated against the new limits
        self.descriptor = candidate

    def reset(self) -> None:
        """Clear state for a new session. The only way out of `aborted`.

        Deliberately explicit: an abort that cleared itself on the next command
        would turn a fault into a stutter, and the next command after a
        force-torque abort is exactly the one that should not run.
        """
        lease = self._sync_lease
        if lease is not None:
            self.invalidate_sync(*lease.step.identity[:3], reason="sink reset")
        self._measured = None
        self._last_values = None
        self._last_apply_ms = None
        self._command_expires_ms = None
        self._holder = None
        self._holder_priority = 0
        self._holder_seen_ms = 0
        self._seq_by_source.clear()
        self._active = False
        self._holding = lease is not None
        self._latched = False
        self._stood_down = False
        self._watchdog_strikes = 0
        self._last_watchdog_ms = None

    def invalidate_sync(self, source, session_id, generation, reason="cancelled") -> bool:
        """Local trusted lifecycle hook, not a raw motion message. Request, not certify, a stop."""
        if self.descriptor.sync_chunk is None:
            return False
        key = source, session_id
        if (not isinstance(source, str) or not source.strip() or not isinstance(session_id, str)
                or not session_id.strip() or type(generation) is not int or generation < 1
                or not isinstance(reason, str) or not reason.strip()):
            raise ValueError("invalid sync cancellation identity or reason")
        epoch = self._sync_epochs.get(key, (0, 0, 0))
        if epoch is not None and generation >= epoch[0]:
            self._sync_epochs[key] = generation, -1, -1
        lease = self._sync_lease
        if lease is not None and lease.step.identity[:2] == key and lease.step.identity[2] <= generation:
            self._stop_sync(reason, self._wall_clock())
            return True
        return False

    @property
    def sync_abort_token(self) -> object | None:
        """Adapter's local hold token; use only for a subsequently verified physical stop."""
        lease = self._sync_lease
        return lease.token if lease is not None and lease.reason is not None else None

    def sync_feedback(self, sample: dict, *, token=None, progress=False, completed=False, aborted=False) -> dict | None:
        """Receive ordered joints from the trusted local adapter, not from the action topic.

        Serialize this with submit/tick/force_torque/invalidate/reset and pass verified
        physical events only after apply/hold returns. No event is implied by a setpoint
        or plain state. The adapter maps real joints to descriptor.joint_names before
        calling. Publish only the returned state; local tokens must never be serialized.
        """
        if self.descriptor.sync_chunk is None:
            return None
        now, wall = self._clock(), self._wall_clock()
        expired = self._sync_timeout(now, wall)
        if expired is not None:
            self._count(expired)
        window = self.descriptor.watchdog_ms
        try:
            measured = sync_chunk.Measured.parse(sample, self.descriptor.dof, window, now, wall)
        except ValueError:
            return None
        if (measured.stamp <= max(self._sync_feedback_stamp, self._sync_motion_stamp)
                or any(type(flag) is not bool for flag in (progress, completed, aborted))):
            return None
        lease = self._sync_lease
        if self._check_positions(measured.values) is not None:
            self._measured = None
            if lease is not None:
                self._count(self._stop_sync("measured sync state exceeds physical limits", wall))
            return None
        if lease is not None and measured.holder not in (None, lease.step.identity[0]):
            self._count(self._stop_sync("measured sync holder changed", wall))
            return None
        if progress or completed or aborted or token is not None:
            if (sum((progress, completed, aborted)) != 1 or lease is None or token is None
                    or token is not lease.token or measured.stamp <= lease.after_wall):
                return None
            if aborted != (lease.reason is not None) or measured.stationary == progress:
                return None
            if progress:
                lease.activity = now - (wall - measured.stamp)
            else:
                self._sync_receipts.append(lease.receipt(measured.stamp))
                self._sync_lease = lease = None
                self._active = False  # the hardware independently proved it has stopped
                self._last_apply_ms = None
                self._holder = None
                self._holding = self._latched
        self._sync_feedback_stamp = measured.stamp
        self._measured = measured
        return dict(schema=SYNC_SCHEMA, kind="state", stamp_ms=measured.stamp, values=list(measured.values),
                    ready=measured.ready and lease is None and not self._latched, stationary=measured.stationary,
                    holder=lease.step.identity[0] if lease is not None else measured.holder)

    def drain_receipts(self) -> list[dict]:
        """Drain wire terminal receipts. A hold request is not a receipt."""
        receipts, self._sync_receipts = self._sync_receipts, []
        return receipts

    @property
    def aborted(self) -> bool:
        """Refusing everything until `reset()` — i.e. force-torque only.

        A stood-down sink is not aborted in this sense: it is holding and will
        resume on its own. `stats()["stood_down"]` is where to look for that.
        """
        return self._latched

    @property
    def holding(self) -> bool:
        return self._holding

    def stats(self) -> dict:
        return {
            "active": self._active,
            "holding": self._holding,
            # Two fields, because they call for different actions: `aborted`
            # needs a person, `stood_down` needs only the upstream to start
            # talking again. One field meaning both is what made a routine
            # restart look like a fault.
            "aborted": self._latched,
            "stood_down": self._stood_down,
            "holder": self._holder,
            "watchdog_strikes": self._watchdog_strikes,
            "counters": dict(self.counters),
        }

    # ── chain ────────────────────────────────────────────────────────────────

    def _sync_contender(self, message, step, priority, wall):
        active = self._sync_lease.step
        source, session, generation, chunk = active.identity
        if (step is not None and step.identity[:2] == (source, session)
                and (step.identity[2] > generation or step.identity[2] == generation
                     and (step.identity[3] > chunk or step.seq > active.seq))):
            return self._stop_sync("wrong chunk or generation for active sync lease", wall)
        if (message["source"] != source and priority > self._holder_priority
                and self._check_positions(message["values"]) is None
                and (step is None or (not self._old_sync_step(step) and step.index == 0))):
            return self._stop_sync("sync lease preempted by higher-priority source", wall)
        return Outcome(Verdict.DROPPED, "another sync chunk still owns the channel")

    def _old_sync_step(self, step):
        source, session, generation, chunk = step.identity
        epoch = self._sync_epochs.get((source, session), (0, 0, -1))
        return (epoch is None or generation < epoch[0] or generation == epoch[0]
                and (epoch[1] == -1 or chunk <= epoch[1] or step.seq <= epoch[2]))

    def _check_sync_step(self, message, step, now, wall):
        spec = self.descriptor.sync_chunk
        lease, measured = self._sync_lease, self._measured
        source = step.identity[0]
        if measured is None or not measured.fresh(now, wall, self.descriptor.watchdog_ms):
            return Outcome(Verdict.DROPPED, "no fresh measured sync state")
        if measured.holder not in (None, source):
            return Outcome(Verdict.DROPPED, "measured state belongs to another source")
        if lease is not None:
            previous = lease.step
            if (step.frozen != previous.frozen or step.index != previous.index + 1
                    or step.seq != previous.seq + 1):
                return Outcome(Verdict.REJECTED, "sync step changed frozen fields or skipped index/seq")
            return None

        if self._old_sync_step(step):
            return Outcome(Verdict.DROPPED, "sync generation, chunk or seq is stale")
        if step.index != 0:
            return Outcome(Verdict.REJECTED, "a sync chunk must start at index 0")
        if not measured.ready or not measured.stationary:
            return Outcome(Verdict.DROPPED, "sync first step requires ready and stationary feedback")
        if any(abs(a - b) > tolerance for a, b, tolerance in zip(measured.values, step.obs_state, spec.max_state_drift)):
            return Outcome(Verdict.DROPPED, "measured state drifted from the sync observation")
        return self._check_positions(step.obs_state)

    def _sync_timeout(self, now, wall):
        lease = self._sync_lease
        if lease is None or lease.reason is not None:
            return None
        if now >= lease.expires or wall >= lease.step.deadline:
            return self._stop_sync("sync chunk deadline expired", wall)
        outcome = self._watchdog_tick(now, lease.activity)
        if outcome is not None:
            return outcome
        if self._measured is None or not self._measured.fresh(now, wall, self.descriptor.watchdog_ms):
            return self._stop_sync("sync measured state is not fresh", wall)
        return None

    def _stop_sync(self, reason, wall, *, watchdog=False):
        lease = self._sync_lease
        if lease is not None and lease.reason is None:
            lease.hold(reason, wall)
            self._holding = True
            hold = self._on_watchdog if watchdog and callable(self._on_watchdog) else self._on_abort
            hold()
        return Outcome(Verdict.ABORTED, reason)

    def _sync_reject(self, outcome, wall):
        if self._sync_lease is not None:
            self._stop_sync(outcome.reason, wall)
        return outcome

    def _check_contract(self, message: dict) -> Outcome | None:
        """1. Reconcile against the descriptor.

        `mode` and `dof` travel on every message on purpose, redundantly. This
        is the last line against an upstream whose action space changed without
        the driver being told — and the answer to that is to refuse, not to
        apply the first `dof` values and hope.
        """
        if not isinstance(message, dict):
            return Outcome(Verdict.REJECTED, "message is not an object")

        schema = message.get("schema")
        if schema != SCHEMA:
            return Outcome(Verdict.REJECTED, f"schema {schema!r} != {SCHEMA!r}")

        mode = message.get("mode")
        if mode != self.descriptor.mode:
            return Outcome(
                Verdict.REJECTED,
                f"mode {mode!r} but this driver accepts {self.descriptor.mode!r}",
            )

        values = message.get("values")
        if not isinstance(values, (list, tuple)):
            return Outcome(Verdict.REJECTED, "values must be a list")

        dof = message.get("dof")
        if dof != self.descriptor.dof:
            return Outcome(
                Verdict.REJECTED,
                f"dof {dof!r} but this driver has {self.descriptor.dof}",
            )
        if len(values) != self.descriptor.dof:
            return Outcome(
                Verdict.REJECTED,
                f"values has {len(values)} entries but dof is {self.descriptor.dof}",
            )
        for i, value in enumerate(values):
            if not _finite_number(value):
                return Outcome(Verdict.REJECTED,
                               f"values[{i}] is not a finite number: {value!r}")

        # Every `eef_pose` segment's quaternion must be unit length. This is
        # the one check in the whole chain that can catch a *different rotation
        # representation* arriving in the right number of slots: an rpy triple
        # or the first four of an R6 block has no reason to land on the unit
        # sphere. See descriptor.EEF_POSE_STRIDE for why the layout is a
        # quaternion at all — this check is the entire reason.
        for offset in self._eef_quat_offsets:
            quaternion = values[offset:offset + 4]
            if not rotation.is_unit(quaternion):
                return Outcome(
                    Verdict.REJECTED,
                    f"values[{offset}:{offset + 4}] is not a unit quaternion "
                    f"(|q| = {rotation.norm(quaternion):.4f}) — an eef_pose is "
                    "[x, y, z, qx, qy, qz, qw] with the rotation as a unit "
                    "quaternion in xyzw order",
                )

        if not isinstance(message.get("source"), str) or not message["source"]:
            return Outcome(Verdict.REJECTED, "source is required and must be a string")
        return None

    def _check_freshness(
        self, message: dict, now: float, *, sync=False, subsequent=False, contending=False,
        hold_on_expiry: bool = False,
    ) -> Outcome | float:
        """2. Age and ordering. Return the remaining output lease on success.

        A command can be freshly generated and still act on an 800 ms old
        picture, which is why `obs_stamp_ms` is checked separately from
        `stamp_ms` rather than inferred from it.
        """
        stamp = message.get("stamp_ms")
        ttl = message.get("ttl_ms")
        if not _finite_number(stamp):
            return Outcome(Verdict.REJECTED, "stamp_ms is required and must be finite")
        if not _finite_number(ttl) or ttl <= 0:
            return Outcome(Verdict.REJECTED,
                           "ttl_ms is required, finite, and must be positive")

        if self._max_ttl_ms is not None and ttl > self._max_ttl_ms:
            return Outcome(Verdict.REJECTED, f"ttl_ms exceeds {self._max_ttl_ms} ms")
        if self._min_stamp_ms is not None and stamp < self._min_stamp_ms:
            return Outcome(Verdict.REJECTED, "command predates the current start/resume")

        ttl_cap = self.descriptor.max_command_ttl_ms
        if ttl_cap is not None:
            ttl = min(ttl, ttl_cap)
        age = now - stamp
        obs_stamp = message.get("obs_stamp_ms")
        if (self._require_observation or obs_stamp is not None) and not _finite_number(obs_stamp):
            return Outcome(Verdict.REJECTED, "obs_stamp_ms must be finite")
        obs_age = now - obs_stamp if obs_stamp is not None else None

        tolerance = self._future_tolerance_ms
        if tolerance is not None and (age < -tolerance or
                                       (obs_age is not None and obs_age < -tolerance)):
            return Outcome(Verdict.REJECTED, "command or observation timestamp is in the future")

        if sync or contending:
            if age < 0 or (obs_age is not None and obs_age < 0):
                return Outcome(Verdict.DROPPED, "command or observation timestamp is in the future")
            ttl = min(ttl, self.descriptor.watchdog_ms)

        remaining = ttl - age
        if remaining < 0 or (remaining == 0 and self._require_live_lease):
            return Outcome(Verdict.DROPPED, f"expired: {age} ms old, ttl {int(ttl)} ms")

        max_obs_age = self.descriptor.max_obs_age_ms
        if sync:
            # Only a matching active block may reuse its frozen observation.
            max_obs_age = None if subsequent else self.descriptor.sync_chunk.max_infer_wait_ms
        if max_obs_age is not None and obs_age is not None:
            obs_remaining = max_obs_age - obs_age
            if obs_remaining < 0 or (obs_remaining == 0 and self._require_live_lease):
                return Outcome(Verdict.DROPPED,
                               f"observation {obs_age} ms old, limit {max_obs_age} ms")
            remaining = min(remaining, obs_remaining)

        seq = message.get("seq")
        if not isinstance(seq, int) or isinstance(seq, bool):
            return Outcome(Verdict.REJECTED, "seq is required and must be an integer")
        source = message["source"]
        last = None if sync else self._seq_by_source.get(source)
        if last is not None and seq <= last:
            return Outcome(Verdict.DROPPED, f"seq {seq} not newer than {last}")
        if hold_on_expiry:
            # Clock skew must not extend the lifetime of an applied command.
            remaining = min(remaining, ttl)
            if max_obs_age is not None and obs_age is not None:
                remaining = min(remaining, max_obs_age)
            if remaining <= 0:
                return Outcome(Verdict.DROPPED, "expired: no remaining command or observation lifetime")
        return min(remaining, self.descriptor.watchdog_ms)

    def _check_arbitration(self, message: dict, now: int, *, record=True) -> Outcome | None:
        """3. Priority between sources.

        A higher-priority source holds the channel for as long as it keeps
        talking — `watchdog_ms` of silence and it loses the hold. That window is
        the same one the watchdog uses on purpose: the point at which a source
        is considered gone should not depend on which question is being asked.
        """
        source = message["source"]
        priority = message.get("priority", 0)
        if not _finite_number(priority):
            return Outcome(Verdict.REJECTED,
                           f"priority is not a finite number: {priority!r}")
        priority = int(priority)

        holder_stale = (
            self._holder is None
            or now - self._holder_seen_ms > self.descriptor.watchdog_ms
        )
        if not holder_stale and source != self._holder and priority < self._holder_priority:
            return Outcome(
                Verdict.DROPPED,
                f"outranked: {source} at {priority} vs {self._holder} at "
                f"{self._holder_priority}",
            )
        if record:
            self._record_holder(message, now)
        return None

    def _record_holder(self, message, now, *, sync=False):
        # Record the seq only once the message has won arbitration; an outranked
        # source must not advance its own counter, or the command it sends after
        # winning the channel back would look like a replay.
        source = message["source"]
        if not sync:
            self._seq_by_source[source] = message["seq"]
        self._holder = source
        self._holder_priority = int(message.get("priority", 0))
        self._holder_seen_ms = now

    def _clamp_step(self, values: tuple[float, ...], previous_values=None, *, velocity_dt=None):
        """4. Limit how far one step may move. Clamp, do not reject.

        A clamped point is still going where the policy meant to go, just more
        slowly. Rejecting here would break the motion into stutters for what is
        usually one noisy sample.
        """
        previous_values = self._last_values if previous_values is None else previous_values
        limits = self.descriptor.max_delta_per_step
        velocities = self.descriptor.max_velocity if velocity_dt is not None else None
        if velocities is not None:
            travel = tuple(speed * velocity_dt for speed in velocities)
            limits = travel if limits is None else tuple(map(min, limits, travel))
        if limits is None or previous_values is None:
            return values, []

        out = list(values)
        clamped = []
        for i, (want, previous, limit) in enumerate(zip(values, previous_values, limits)):
            if i in self._advisory_indices or i in self._quat_component_indices:
                # 不执行的维不必钳 —— 钳了只会让状态回报里那个数看起来被平滑过，
                # 而它根本没有去过任何地方。姿态在下面按角度整体钳。
                continue
            if self.descriptor.zero_immediate and want == 0.0:
                # Explicit velocity zero is also used per axis (stop forward
                # travel while retaining a turn). Position modes never opt in.
                continue
            delta = want - previous
            if delta > limit:
                out[i] = previous + limit
            elif delta < -limit:
                out[i] = previous - limit
            # Round both travel and target inward on a speed overshoot: near zero
            # one target ULP alone can disappear when subtracting the baseline.
            if velocities is not None and abs(out[i] - previous) / velocity_dt > velocities[i]:
                step = math.copysign(math.nextafter(limit, 0.), delta)
                out[i] = math.nextafter(previous + step, previous)
            if out[i] != want:
                clamped.append(self.descriptor.joint_names[i])

        # An orientation is clamped as an angle, not component by component.
        # Clamping x, y, z and w independently yields a vector that is no
        # longer unit length, which `_check_contract` then rejects on the
        # *next* message — so the naive version shows up as "everything is
        # rejected once the policy speeds up", with nothing pointing here.
        # `max_delta_per_step` at the `qx` slot is read as radians per step;
        # the other three slots of that quaternion are unused.
        for offset in self._eef_quat_offsets:
            span = slice(offset, offset + 4)
            limited_quaternion, was_limited = rotation.slerp_limit(
                previous_values[span], values[span], limits[offset]
            )
            if was_limited:
                out[span] = list(limited_quaternion)
                clamped.append(self.descriptor.joint_names[offset])
        return tuple(out), clamped

    def _check_hard_limits(self, values: tuple[float, ...], now: int, previous_values=None, *, dt=None) -> Outcome | None:
        """5. Physical limits. Reject the whole command; never clamp to the bound.

        The opposite of step clamping, and deliberately so. Clamping to a joint
        limit produces a trajectory that is neither what the policy asked for
        nor anything anyone has validated: the policy believes the robot reached
        A, it is actually parked at bound B, and every command after that is
        built on a false premise. Refusing hands the situation to the watchdog,
        which holds — a state the policy can at least observe.
        """
        outcome = self._check_positions(values)
        if outcome is not None:
            return outcome
        previous_values = self._last_values if previous_values is None else previous_values
        max_velocity = self.descriptor.max_velocity
        if max_velocity is None or previous_values is None:
            return None
        if dt is None:
            if self._last_apply_ms is None or now <= self._last_apply_ms:
                return None  # unchanged continuous behavior
            dt = (now - self._last_apply_ms) / 1000.0
        elif dt <= 0:
            return Outcome(Verdict.REJECTED, "no monotonic time elapsed between sync steps")
        for i, (value, previous) in enumerate(zip(values, previous_values)):
            if i in self._advisory_indices or i in self._quat_component_indices:
                continue             # 不执行的维；四元数的角速度在下面单独算
            speed = abs(value - previous) / dt
            if speed > max_velocity[i]:
                return Outcome(
                    Verdict.REJECTED,
                    f"{self.descriptor.joint_names[i]} would move at {speed:.3f} "
                    f"(limit {max_velocity[i]})",
                )
        # Angular speed per orientation shares the limit declared at the `qx` slot.
        for offset in self._eef_quat_offsets:
            span = slice(offset, offset + 4)
            speed = rotation.angle_between(previous_values[span], values[span]) / dt
            if speed > max_velocity[offset]:
                return Outcome(
                    Verdict.REJECTED,
                    f"{self.descriptor.joint_names[offset]} would rotate at "
                    f"{speed:.3f} rad/s (limit {max_velocity[offset]})",
                )
        return None

    def _check_positions(self, values):
        for i, value in enumerate(values):
            if i in self._advisory_indices:
                continue             # 不执行的维，限位无从谈起
            if i in self._quat_component_indices:
                # A quaternion component's bound carries no physical meaning —
                # every unit quaternion has all four in [-1, 1], and the same
                # orientation can be written with any of them negated. The
                # orientation's actual bound is the arm's joint limits, which
                # the IK solver enforces. Checking here would reject valid
                # poses for arithmetic reasons.
                continue
            lo, hi = self.descriptor.lower[i], self.descriptor.upper[i]
            if value < lo or value > hi:
                return Outcome(
                    Verdict.REJECTED,
                    f"{self.descriptor.joint_names[i]} at {value} outside "
                    f"[{lo}, {hi}]",
                )

        return None

    # ── helpers ──────────────────────────────────────────────────────────────

    def _abort(self, reason: str) -> Outcome:
        """Force-torque. Latches: only `reset()` gets out of this."""
        self._latched = True
        self._holding = True
        self._measured = None
        if self._sync_lease is not None:
            self._sync_lease.hold(reason, self._wall_clock())
        if self._on_abort is not None:
            self._on_abort()
        return Outcome(Verdict.ABORTED, reason)

    def _stand_down(self, reason: str) -> Outcome:
        """Watchdog escalation. Same response, but it does not latch.

        Reported as ABORTED because that is what it is to the operator watching
        — the card has stopped driving and said why — while the sink itself
        stays willing to resume on a command that passes every check.
        """
        self._stood_down = True
        self._holding = True
        if self._on_abort is not None:
            self._on_abort()
        return Outcome(Verdict.ABORTED, reason)

    def _count(self, outcome: Outcome) -> Outcome:
        key = outcome.verdict.value
        self.counters[key] = self.counters.get(key, 0) + 1
        return outcome
