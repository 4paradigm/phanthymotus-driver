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
  4. step clamp      max_delta_per_step                          → CLAMPED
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

from . import rotation
from .descriptor import SCHEMA, Descriptor, parse_descriptor


class Verdict(str, Enum):
    APPLIED = "applied"
    CLAMPED = "clamped"      # applied, but a step was limited on the way
    DROPPED = "dropped"      # stale, out of order, or outranked — routine
    REJECTED = "rejected"    # contract or limit violation — somebody must see this
    ABORTED = "aborted"      # force-torque, or escalation after repeated silence


# Verdicts that mean the command never reached `apply`.
_NOT_APPLIED = (Verdict.DROPPED, Verdict.REJECTED, Verdict.ABORTED)

# Default opt-in socket-bridge burst-velocity window constants.
# Callers enabling `burst_velocity_window=True` may override
# `burst_jitter_slack_ticks` per driver to match their measured transport jitter
# (default 0.6 nominal periods ≈ 20 ms @ 30 Hz, matching 14–20 ms socket-bridge
# bursts measured on Tianyi 2.0 `10.100.129.72`, 2026-12-23):
_BURST_WINDOW_TICKS = 2.0       # sustained wall-clock check horizon in nominal periods
_BURST_JITTER_SLACK_TICKS = 0.6 # default max cumulative transport-jitter slack (per-driver configurable)
_HISTORY_SPAN_TICKS = 4.0       # retain ~4 nominal periods of applied history
_HISTORY_MIN_MS = 200           # minimum history retention floor (ms)
_HISTORY_MAX_ENTRIES = 16       # hard cap on retained history entries


@dataclass
class Outcome:
    verdict: Verdict
    reason: str = ""
    values: tuple[float, ...] | None = None
    warnings: list[str] = field(default_factory=list)
    # Applied commands only. Same monotonic clock and units as ControlSink.clock.
    expires_at_ms: float | None = None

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


def _finite_number(value) -> bool:
    """Whether a wire value is numeric and safe for comparisons/clamping."""
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return False
    try:
        return math.isfinite(value)
    except OverflowError:
        return False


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
        burst_velocity_window: bool = False,
        burst_jitter_slack_ticks: float = _BURST_JITTER_SLACK_TICKS,
        allow_inward_recovery: bool = False,
    ):
        self.descriptor: Descriptor = (
            descriptor if isinstance(descriptor, Descriptor) else parse_descriptor(descriptor)
        )
        if escalate_after < 1:
            raise ValueError("escalate_after must be at least 1")
        if (
            isinstance(burst_jitter_slack_ticks, bool)
            or not isinstance(burst_jitter_slack_ticks, (int, float))
            or not math.isfinite(float(burst_jitter_slack_ticks))
            or float(burst_jitter_slack_ticks) < 0.0
            or float(burst_jitter_slack_ticks) > 1.0
        ):
            raise ValueError("burst_jitter_slack_ticks must be a finite number in [0.0, 1.0]")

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
        self._burst_velocity_window = bool(burst_velocity_window)
        self._burst_jitter_slack_ticks = float(burst_jitter_slack_ticks)
        self._allow_inward_recovery = bool(allow_inward_recovery)

        # Last command actually applied — the baseline for step clamping and
        # for the velocity check. `_apply_history` keeps recent `(now_ms, values)`
        # samples so velocity checking can absorb single-frame transport jitter
        # bursts against `expected_hz` without allowing sustained overspeed.
        self._last_values: tuple[float, ...] | None = None
        self._last_apply_ms: int | None = None
        self._last_msg_stamp_ms: int | None = None
        self._rebased_since_apply: bool = False
        self._apply_history: list[tuple[int, int | None, tuple[float, ...]]] = []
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

        self.counters: dict[str, int] = {}

    # ── public API ───────────────────────────────────────────────────────────

    def submit(self, message: dict) -> Outcome:
        """Run one command through the chain. Calls `apply` only if it passes."""
        if self._latched:
            return self._count(Outcome(Verdict.ABORTED, "sink is aborted; call reset()"))

        now = self._clock()

        outcome = self._check_contract(message)
        if outcome is not None:
            return self._count(outcome)

        hold_on_expiry = self._hold_on_command_expiry and any(message["values"])
        freshness = self._check_freshness(message, self._wall_clock(), hold_on_expiry=hold_on_expiry)
        if isinstance(freshness, Outcome):
            return self._count(freshness)
        expires_at_ms = now + freshness

        outcome = self._check_arbitration(message, now)
        if outcome is not None:
            return self._count(outcome)

        values = tuple(float(v) for v in message["values"])
        warnings: list[str] = []

        values, clamped = self._clamp_step(values)
        if clamped:
            warnings.append(
                f"step clamped on {len(clamped)} joint(s): {', '.join(clamped)}"
            )

        outcome = self._check_hard_limits(values, now, message.get("stamp_ms"))
        if outcome is not None:
            return self._count(outcome)

        gripper = message.get("gripper")
        self._apply(values, float(gripper) if gripper is not None else None)

        self._last_values = values
        self._last_apply_ms = now
        self._rebased_since_apply = False
        raw_stamp = message.get("stamp_ms")
        self._last_msg_stamp_ms = (
            int(raw_stamp)
            if isinstance(raw_stamp, (int, float)) and not isinstance(raw_stamp, bool)
            else None
        )
        if self._burst_velocity_window:
            self._apply_history.append((now, self._last_msg_stamp_ms, values))
            expected_hz = self.descriptor.expected_hz
            keep_ms = (
                max(_HISTORY_MIN_MS, int(_HISTORY_SPAN_TICKS * 1000.0 / expected_hz))
                if expected_hz > 0
                else _HISTORY_MIN_MS
            )
            cutoff = now - keep_ms
            while len(self._apply_history) > _HISTORY_MAX_ENTRIES or (
                len(self._apply_history) > 2 and self._apply_history[0][0] < cutoff
            ):
                self._apply_history.pop(0)
        self._command_expires_ms = expires_at_ms if hold_on_expiry else None
        self._active = True
        self._holding = False
        # A command that passed every check is the evidence the silence is over,
        # so it is also what ends a stand-down. Cleared here rather than at the
        # top of submit(): a command that then gets dropped or rejected is not
        # evidence of anything.
        self._stood_down = False
        self._watchdog_strikes = 0
        self._last_watchdog_ms = None

        verdict = Verdict.CLAMPED if clamped else Verdict.APPLIED
        return self._count(Outcome(verdict, values=values, warnings=warnings,
                                   expires_at_ms=expires_at_ms))

    def tick(self) -> Outcome | None:
        """Drive the watchdog and, when enabled, the applied command deadline.

        Returns an `Outcome` when a command expires, the watchdog fires, or it
        escalates. Idle before the first command is not a watchdog
        condition: nothing has been promised yet, and firing here would mean
        every card reports a fault before it is used.
        """
        # A stood-down sink stops ticking until something resumes it: otherwise
        # every further period would fire `on_abort` again, and a driver whose
        # abort handler returns to a safe pose would keep re-issuing that.
        if self._latched or self._stood_down or not self._active:
            return None

        now = self._clock()
        since = now - (self._last_apply_ms or now)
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
                return self._count(Outcome(Verdict.DROPPED, "applied command or observation expired; holding"))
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

        if self._watchdog_strikes >= self._escalate_after:
            return self._count(self._stand_down(
                f"no valid command for {self._watchdog_strikes} watchdog periods "
                f"({since} ms)"
            ))

        if self._on_watchdog is not None:
            self._on_watchdog()
        return self._count(Outcome(
            Verdict.DROPPED,
            f"watchdog: no valid command for {since} ms (strike "
            f"{self._watchdog_strikes}/{self._escalate_after})",
        ))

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
        # Keep `_last_apply_ms` intact so the accepted-command watchdog is never reset,
        # while marking `_rebased_since_apply` so the first post-rebase command is
        # step-clamped against the measured pose and starts a fresh velocity window.
        self._last_msg_stamp_ms = None
        self._rebased_since_apply = True
        self._apply_history.clear()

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
            "end_effector", "force_torque", "zero_immediate",
        ):
            if getattr(candidate, name) != getattr(self.descriptor, name):
                raise ValueError(f"reconfigure cannot change descriptor.{name}")
        self.descriptor = candidate

    def reset(self) -> None:
        """Clear state for a new session. The only way out of `aborted`.

        Deliberately explicit: an abort that cleared itself on the next command
        would turn a fault into a stutter, and the next command after a
        force-torque abort is exactly the one that should not run.
        """
        self._last_values = None
        self._last_apply_ms = None
        self._last_msg_stamp_ms = None
        self._rebased_since_apply = False
        self._apply_history.clear()
        self._command_expires_ms = None
        self._holder = None
        self._holder_priority = 0
        self._holder_seen_ms = 0
        self._seq_by_source.clear()
        self._active = False
        self._holding = False
        self._latched = False
        self._stood_down = False
        self._watchdog_strikes = 0
        self._last_watchdog_ms = None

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

    @property
    def has_baseline(self) -> bool:
        """Whether a slew/velocity baseline has been established via apply or rebase."""
        return self._last_values is not None

    def stats(self) -> dict:
        out = {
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
        if self._burst_velocity_window:
            out["burst_velocity_window"] = True
            out["burst_jitter_slack_ticks"] = self._burst_jitter_slack_ticks
            out["effective_velocity_ceiling_factor"] = round(
                1.0 + self._burst_jitter_slack_ticks / _BURST_WINDOW_TICKS, 3
            )
        if self._allow_inward_recovery:
            out["allow_inward_recovery"] = True
        return out

    # ── chain ────────────────────────────────────────────────────────────────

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

    def _check_freshness(self, message: dict, now: float, *, hold_on_expiry: bool) -> Outcome | float:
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

        remaining = ttl - age
        if remaining < 0 or (remaining == 0 and self._require_live_lease):
            return Outcome(Verdict.DROPPED, f"expired: {age} ms old, ttl {int(ttl)} ms")

        max_obs_age = self.descriptor.max_obs_age_ms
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
        last = self._seq_by_source.get(source)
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

    def _check_arbitration(self, message: dict, now: int) -> Outcome | None:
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

        # Record the seq only once the message has won arbitration; an outranked
        # source must not advance its own counter, or the command it sends after
        # winning the channel back would look like a replay.
        self._seq_by_source[source] = message["seq"]
        self._holder = source
        self._holder_priority = priority
        self._holder_seen_ms = now
        return None

    def _clamp_step(self, values: tuple[float, ...]):
        """4. Limit how far one step may move. Clamp, do not reject.

        A clamped point is still going where the policy meant to go, just more
        slowly. Rejecting here would break the motion into stutters for what is
        usually one noisy sample.
        """
        limits = self.descriptor.max_delta_per_step
        if limits is None or self._last_values is None:
            return values, []

        out = list(values)
        clamped = []
        for i, (want, previous, limit) in enumerate(zip(values, self._last_values, limits)):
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
                clamped.append(self.descriptor.joint_names[i])
            elif delta < -limit:
                out[i] = previous - limit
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
                self._last_values[span], values[span], limits[offset]
            )
            if was_limited:
                out[span] = list(limited_quaternion)
                clamped.append(self.descriptor.joint_names[offset])
        return tuple(out), clamped

    def _check_hard_limits(
        self, values: tuple[float, ...], now: int, msg_stamp_ms: int | float | None = None
    ) -> Outcome | None:
        """5. Physical limits. Reject the whole command; never clamp to the bound.

        The opposite of step clamping, and deliberately so. Clamping to a joint
        limit produces a trajectory that is neither what the policy asked for
        nor anything anyone has validated: the policy believes the robot reached
        A, it is actually parked at bound B, and every command after that is
        built on a false premise. Refusing hands the situation to the watchdog,
        which holds — a state the policy can at least observe.
        """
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
                # Opt-in monotonic inward recovery (default False): when a driver
                # intentionally tightens streaming soft limits relative to another
                # card's resting pose (e.g. `weigh` leaving a joint outside a tighter
                # streaming bound), allow steps that move strictly closer to `[lo, hi]`.
                recovering = False
                if self._allow_inward_recovery and self._last_values is not None:
                    prev = self._last_values[i]
                    if prev < lo and prev < value <= hi:
                        recovering = True
                    elif prev > hi and lo <= value < prev:
                        recovering = True
                if not recovering:
                    return Outcome(
                        Verdict.REJECTED,
                        f"{self.descriptor.joint_names[i]} at {value} outside "
                        f"[{lo}, {hi}]",
                    )

        max_velocity = self.descriptor.max_velocity
        if (
            max_velocity is None
            or self._last_values is None
            or self._last_apply_ms is None
            or (self._rebased_since_apply and self._burst_velocity_window)
        ):
            return None
        wall_dt = (now - self._last_apply_ms) / 1000.0
        if wall_dt < 0 or (wall_dt == 0 and not self._burst_velocity_window):
            return None
        expected_hz = self.descriptor.expected_hz
        nom_dt = (1.0 / expected_hz) if (self._burst_velocity_window and expected_hz and expected_hz > 0) else 0.0
        if wall_dt == 0:
            wall_dt = 1e-6
        if nom_dt > 0.0 and wall_dt < nom_dt:
            # Opt-in socket-bridge jitter handling: when a frame arrives earlier than
            # `1 / expected_hz` in wall time, derive the per-step interval from the
            # sender's own `stamp_ms` gap (capped at `nom_dt`). A sender that truly
            # sends faster than nominal rate has small `stamp_dt` and is rejected on
            # the very first early frame; a sender that forges `stamp_ms` is bounded
            # against wall-clock history allowing at most `_BURST_JITTER_SLACK_TICKS`
            # (`0.6 * nom_dt`, ~20 ms @ 30 Hz, matching measured 14–20 ms bursts on
            # Tianyi 2.0) of cumulative transport jitter over any history anchor
            # (<= 1.30x at the 2-tick horizon, <= 1.15x over the 4-tick retention span).
            step_dt = wall_dt
            has_stamp = (
                isinstance(msg_stamp_ms, (int, float))
                and not isinstance(msg_stamp_ms, bool)
            )
            if has_stamp and self._last_msg_stamp_ms is not None:
                stamp_dt = (float(msg_stamp_ms) - float(self._last_msg_stamp_ms)) / 1000.0
                if stamp_dt > wall_dt:
                    step_dt = min(stamp_dt, nom_dt)
            checks: list[tuple[tuple[float, ...], float]] = [(self._last_values, step_dt)]
            if step_dt > wall_dt and len(self._apply_history) > 1:
                window_s = _BURST_WINDOW_TICKS * nom_dt
                anchors: list[tuple[int, int | None, tuple[float, ...]]] = []
                # `_apply_history` holds only prior accepted frames (the candidate
                # `values` is appended only after `_check_hard_limits` passes).
                # Anchor against both the oldest retained frame and the most recent
                # prior frame at least `window_s` old so sustained or same-ms bursts
                # cannot bypass `max_velocity`.
                prior = list(self._apply_history)
                anchors.append(prior[0])
                for entry in reversed(prior):
                    if (now - entry[0]) / 1000.0 >= window_s:
                        if entry is not anchors[0]:
                            anchors.append(entry)
                        break
                for ts_h, st_h, vals_h in anchors:
                    wall_span = max((now - ts_h) / 1000.0, 1e-6)
                    eff_span = wall_span
                    if has_stamp and st_h is not None:
                        stamp_span = (float(msg_stamp_ms) - float(st_h)) / 1000.0
                        if stamp_span > wall_span:
                            eff_span = min(stamp_span, wall_span + self._burst_jitter_slack_ticks * nom_dt)
                    checks.append((vals_h, eff_span))
        else:
            checks = [(self._last_values, wall_dt)]

        for ref_values, dt in checks:
            for i, (value, previous) in enumerate(zip(values, ref_values)):
                if i in self._advisory_indices or i in self._quat_component_indices:
                    continue             # 不执行的维；四元数的角速度在下面单独算
                speed = abs(value - previous) / dt
                if speed > max_velocity[i]:
                    return Outcome(
                        Verdict.REJECTED,
                        f"{self.descriptor.joint_names[i]} would move at {speed:.3f} "
                        f"(limit {max_velocity[i]})",
                    )
            # Angular speed per orientation, in rad/s, against the limit declared
            # at the `qx` slot — the same convention as the step clamp above.
            for offset in self._eef_quat_offsets:
                span = slice(offset, offset + 4)
                speed = rotation.angle_between(ref_values[span], values[span]) / dt
                if speed > max_velocity[offset]:
                    return Outcome(
                        Verdict.REJECTED,
                        f"{self.descriptor.joint_names[offset]} would rotate at "
                        f"{speed:.3f} rad/s (limit {max_velocity[offset]})",
                    )
        return None

    # ── helpers ──────────────────────────────────────────────────────────────

    def _abort(self, reason: str) -> Outcome:
        """Force-torque. Latches: only `reset()` gets out of this."""
        self._latched = True
        self._holding = True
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
