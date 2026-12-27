"""Every check between a command and a motor, exercised without either.

`ControlSink` is the safety core of the command path: a VLA policy, a
navigation stack or a teleop pendant publishes into it at tens of hertz, and
what it lets through drives actuators. It is deliberately ROS-free and takes an
injected clock so that the whole chain can be tested here — no robot, no GPU,
no DDS, no sleeping.

The eight cases the design calls for, plus the descriptor validation that has
to happen before any of them:

  descriptor mismatch    rejected, apply never called
  ttl expiry / seq       dropped silently, apply never called
  step over-limit        apply sees the *clamped* value, with a warning
  hard limit exceeded    whole command rejected, apply never called
  force-torque over      abort, ahead of whatever else is queued
  watchdog timing        fires at watchdog_ms, not before
  repeated silence       escalates from hold to abort after N periods
  priority arbitration   a low-priority source cannot move anything while a
                         high-priority one is live

Run: python3 -m pytest tests/test_control_sink.py -q
"""

from __future__ import annotations

import math
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from common.control import ControlSink, Verdict, parse_descriptor  # noqa: E402
from common.control.descriptor import DescriptorError  # noqa: E402


# ── fixtures ─────────────────────────────────────────────────────────────────

def descriptor_dict(**overrides):
    base = {
        "control_interface": "motus.control/1",
        "mode": "joint_position",
        "dof": 2,
        "joint_names": ["shoulder", "elbow"],
        "units": {"angle": "rad"},
        "limits": {
            "lower": [-1.0, -1.0],
            "upper": [1.0, 1.0],
            "max_delta_per_step": [0.1, 0.1],
        },
        "rate": {"max_hz": 100, "expected_hz": 30, "watchdog_ms": 200},
        "force_torque": None,
    }
    base.update(overrides)
    return base


class FakeClock:
    def __init__(self, now_ms: int = 1_000_000):
        self.now = now_ms

    def __call__(self) -> int:
        return self.now

    def advance(self, ms: int):
        self.now += ms


class Recorder:
    """Stands in for the driver's `apply`."""

    def __init__(self):
        self.calls: list[tuple] = []

    def __call__(self, values, gripper):
        self.calls.append((values, gripper))

    @property
    def last(self):
        return self.calls[-1][0]


def message(clock: FakeClock, values, *, seq=1, source="vla", priority=50,
            ttl_ms=100, **overrides):
    msg = {
        "schema": "motus.control/1",
        "seq": seq,
        "stamp_ms": clock.now,
        "obs_stamp_ms": clock.now,
        "ttl_ms": ttl_ms,
        "source": source,
        "priority": priority,
        "mode": "joint_position",
        "dof": 2,
        "values": list(values),
    }
    msg.update(overrides)
    return msg


def make_sink(clock, apply, descriptor=None, **kwargs):
    """**两个时钟都用同一个假时钟**，而这是一个显式的选择。

    sink 内部用单调时钟计时，用墙钟和消息里的 `stamp_ms` 比 —— 因为那个字段是另一
    个进程按 Unix 纪元打的。这里的用例自己构造消息、stamp 取自同一个 FakeClock，
    所以两边合一才说得通。

    但它必须**写出来**：默认不合一。「只注入 clock 就自动合一」曾经是这个文件的
    行为，而那正是让「sink 拿单调时钟去减 Unix 时间戳」活到真机测试前一刻的原因
    —— 每条用例都在一个真实链路上不成立的前提下跑。
    """
    kwargs.setdefault("wall_clock", clock)
    return ControlSink(
        descriptor or descriptor_dict(), apply, clock=clock, **kwargs
    )


def _twist_descriptor(*, zero_immediate=False):
    raw = descriptor_dict(mode="twist", joint_names=["vx", "wz"],
                          units={"linear": "m/s", "angular": "rad/s"})
    raw["limits"]["zero_immediate"] = zero_immediate
    return raw


@pytest.mark.parametrize("value", [None, 0, 1, "true", [], {}])
def test_zero_immediate_requires_literal_boolean(value):
    raw = _twist_descriptor()
    raw["limits"]["zero_immediate"] = value
    with pytest.raises(DescriptorError, match="zero_immediate.*boolean"):
        parse_descriptor(raw)


def test_zero_immediate_cannot_change_position_or_mixed_group_semantics():
    raw = descriptor_dict()
    raw["limits"]["zero_immediate"] = True
    with pytest.raises(DescriptorError, match="only supported for twist"):
        parse_descriptor(raw)
    raw = _twist_descriptor(zero_immediate=True)
    raw["groups"] = [{"name": "mixed", "offset": 0, "count": 2, "mode": "joint_position"}]
    with pytest.raises(DescriptorError, match="twist-only groups"):
        parse_descriptor(raw)
    assert not parse_descriptor(descriptor_dict()).zero_immediate


def test_optional_axis_response_is_validated_and_preserved():
    raw = _twist_descriptor()
    raw["response"] = {"wz": {"gain": .76, "delay_s": .12,
                              "settling_s": .35, "source": "measured"}}
    parsed = parse_descriptor(raw)
    assert parsed.response == {
        "wz": {"gain": .76, "delay_s": .12, "settling_s": .35,
               "source": "measured"}}
    assert parse_descriptor(_twist_descriptor()).response == {}


@pytest.mark.parametrize("response,problem", [
    ({"yaw": {"gain": 1, "delay_s": 0, "settling_s": 0,
              "source": "measured"}}, "not in joint_names"),
    ({"wz": {"gain": 0, "delay_s": 0, "settling_s": 0,
             "source": "measured"}}, "gain must be positive"),
    ({"wz": {"gain": 1, "delay_s": -1, "settling_s": 0,
             "source": "measured"}}, "non-negative"),
    ({"wz": {"gain": 1, "delay_s": 0, "settling_s": 0}}, "missing source"),
    ({"wz": {"gain": 1, "delay_s": 0, "settling_s": 0,
             "source": "guess"}}, "source must be one of"),
    ({"wz": {"gain": 10 ** 400, "delay_s": 0, "settling_s": 0,
             "source": "measured"}}, "finite number"),
])
def test_axis_response_rejects_incomplete_or_unphysical_measurements(response, problem):
    raw = _twist_descriptor()
    raw["response"] = response
    with pytest.raises(DescriptorError, match=problem):
        parse_descriptor(raw)


def test_axis_response_is_currently_a_twist_only_contract():
    raw = descriptor_dict()
    raw["response"] = {
        raw["joint_names"][0]: {
            "gain": 1, "delay_s": 0, "settling_s": 0,
            "source": "vendor-spec",
        }
    }
    with pytest.raises(DescriptorError, match="non-twist group"):
        parse_descriptor(raw)


def test_axis_response_uses_the_axis_group_mode_in_a_mixed_descriptor():
    raw = descriptor_dict(mode="joint_position", joint_names=["joint", "wz"])
    raw["groups"] = [
        {"name": "joint", "offset": 0, "count": 1,
         "mode": "joint_position"},
        {"name": "base", "offset": 1, "count": 1, "mode": "twist"},
    ]
    raw["response"] = {
        "wz": {"gain": 0.8, "delay_s": 0.1, "settling_s": 0.2,
               "source": "measured"},
    }
    assert parse_descriptor(raw).response["wz"]["gain"] == 0.8

    raw["response"] = {
        "joint": {"gain": 1, "delay_s": 0, "settling_s": 0,
                  "source": "vendor-spec"},
    }
    with pytest.raises(DescriptorError, match="non-twist group 'joint'"):
        parse_descriptor(raw)


@pytest.mark.parametrize("mode,opt_in", [("joint_position", False), ("twist", False), ("twist", True)])
def test_explicit_zero_only_bypasses_the_slew_clamp_when_opted_in(mode, opt_in):
    clock, apply = FakeClock(), Recorder()
    raw = _twist_descriptor(zero_immediate=opt_in) if mode == "twist" else descriptor_dict()
    sink = make_sink(clock, apply, raw)
    assert sink.submit(message(clock, [.8, -.8], mode=mode)).applied
    clock.advance(10)
    outcome = sink.submit(message(clock, [0, 0], mode=mode, seq=2))
    assert outcome.applied
    assert apply.last == pytest.approx((0, 0) if opt_in else (.7, -.7))


@pytest.mark.parametrize("requested,expected", [([0, .2], [0, -.3]), ([.2, 0], [.4, 0])])
def test_twist_zero_immediate_is_per_axis(requested, expected):
    clock, apply = FakeClock(), Recorder()
    sink = make_sink(clock, apply, _twist_descriptor(zero_immediate=True))
    sink.submit(message(clock, [.5, -.4], mode="twist"))
    clock.advance(10)
    outcome = sink.submit(message(clock, requested, mode="twist", seq=2))
    assert outcome.verdict is Verdict.CLAMPED
    assert apply.last == pytest.approx(expected)


def test_rebase_seeds_first_step_without_starting_a_watchdog_or_writing_hardware():
    clock, apply, holds = FakeClock(), Recorder(), []
    sink = make_sink(clock, apply, _twist_descriptor(), on_watchdog=lambda: holds.append(True))
    sink.rebase([0, 0])
    clock.advance(1000)
    assert sink.tick() is None
    assert not holds and not apply.calls
    result = sink.submit(message(clock, [.8, .8], mode="twist"))
    assert result.verdict is Verdict.CLAMPED
    assert apply.last == (.1, .1)


@pytest.mark.parametrize("values", [None, "00", [0], [0, 0, 0], [True, 0], [float("nan"), 0], [0, float("inf")]])
def test_rebase_rejects_invalid_values_without_modifying_the_baseline(values):
    clock, apply = FakeClock(), Recorder()
    sink = make_sink(clock, apply, _twist_descriptor())
    sink.rebase([0, 0])
    with pytest.raises(ValueError):
        sink.rebase(values)
    assert sink.submit(message(clock, [.8, .8], mode="twist")).verdict is Verdict.CLAMPED
    assert apply.last == (.1, .1)


def test_rebase_after_confirmed_stop_keeps_sequence_holder_and_original_watchdog():
    clock, apply, holds = FakeClock(), Recorder(), []
    sink = make_sink(clock, apply, _twist_descriptor(), on_watchdog=lambda: holds.append(True))
    sink.submit(message(clock, [.8, .8], mode="twist", seq=7, priority=100))
    clock.advance(199)
    sink.rebase((0, 0))
    replay = sink.submit(message(clock, [.8, .8], mode="twist", seq=7, priority=100))
    assert replay.verdict is Verdict.DROPPED and "seq" in replay.reason
    outsider = sink.submit(message(clock, [.8, .8], mode="twist", source="other", priority=0))
    assert outsider.verdict is Verdict.DROPPED and "outranked" in outsider.reason
    clock.advance(1)
    sink.tick()
    assert holds == [True], "rebase must not restart the accepted-command watchdog"
    fresh = sink.submit(message(clock, [.8, .8], mode="twist", seq=8, priority=100))
    assert fresh.verdict is Verdict.CLAMPED
    assert apply.last == (.1, .1), "resume must slew from the confirmed zero baseline"


def test_rebase_does_not_clear_a_latched_abort():
    clock, apply = FakeClock(), Recorder()
    raw = _twist_descriptor()
    raw["force_torque"] = [1, 1]
    sink = make_sink(clock, apply, raw)
    sink.submit(message(clock, [.1, .1], mode="twist"))
    sink.force_torque([2, 0])
    sink.rebase([0, 0])
    assert sink.aborted
    assert sink.submit(message(clock, [.1, .1], mode="twist", seq=2)).verdict is Verdict.ABORTED


def test_reconfigure_applies_new_limits_and_freshness_without_resetting_admission():
    clock, apply, holds = FakeClock(), Recorder(), []
    sink = make_sink(clock, apply, _twist_descriptor(), on_watchdog=lambda: holds.append(True))
    sink.submit(message(clock, [.1, .1], mode="twist", seq=7, priority=100))
    clock.advance(60)
    updated = _twist_descriptor()
    updated["limits"]["max_delta_per_step"] = [.02, .02]
    updated["rate"].update(watchdog_ms=100, max_obs_age_ms=50)
    sink.reconfigure(parse_descriptor(updated))
    replay = sink.submit(message(clock, [.2, .2], mode="twist", seq=7, priority=100))
    assert replay.verdict is Verdict.DROPPED and "seq" in replay.reason
    outsider = sink.submit(message(clock, [.2, .2], mode="twist", source="other", priority=0))
    assert outsider.verdict is Verdict.DROPPED and "outranked" in outsider.reason
    stale = sink.submit(message(clock, [.2, .2], mode="twist", seq=8, obs_stamp_ms=clock.now-51))
    assert stale.verdict is Verdict.DROPPED and "observation" in stale.reason
    clock.advance(40)
    sink.tick()
    assert holds == [True]
    fresh = sink.submit(message(clock, [.2, .2], mode="twist", seq=8, priority=100))
    assert fresh.verdict is Verdict.CLAMPED
    assert apply.last == pytest.approx((.12, .12))


@pytest.mark.parametrize("field,value", [
    ("mode", "joint_velocity"), ("dof", 3), ("joint_names", ("other", "axis")),
    ("units", {"angle": "deg"}), ("groups", ()), ("frame", "other_frame"),
    ("end_effector", {"kind": "other"}), ("force_torque", (1, 1)),
])
def test_reconfigure_rejects_structure_changes_atomically(field, value):
    from dataclasses import replace
    clock, apply = FakeClock(), Recorder()
    sink = make_sink(clock, apply, _twist_descriptor())
    original = sink.descriptor
    with pytest.raises(ValueError, match=field):
        sink.reconfigure(replace(original, **{field: value}))
    assert sink.descriptor is original


@pytest.mark.parametrize("before,after", [(False, True), (True, False)])
def test_reconfigure_rejects_zero_immediate_semantic_changes_atomically(before, after):
    """A live session cannot change how an exact zero bypasses slew limits."""
    from dataclasses import replace
    clock, apply = FakeClock(), Recorder()
    sink = make_sink(clock, apply, _twist_descriptor(zero_immediate=before))
    original = sink.descriptor
    with pytest.raises(ValueError, match="zero_immediate"):
        sink.reconfigure(replace(original, zero_immediate=after))
    assert sink.descriptor is original


@pytest.mark.parametrize("field, value", [
    ("values", [math.nan, 0.0]),
    ("values", [math.inf, 0.0]),
    ("stamp_ms", math.nan),
    ("obs_stamp_ms", math.inf),
    ("ttl_ms", math.nan),
    ("priority", math.inf),
])
def test_non_finite_control_message_fields_are_rejected(field, value):
    """A JSON NaN/Infinity must never reach clamp or an actuator callback."""
    clock, recorder = FakeClock(), Recorder()
    sink = make_sink(clock, recorder)
    command = message(clock, [0.0, 0.0])
    command[field] = value

    outcome = sink.submit(command)

    assert outcome.verdict is Verdict.REJECTED
    assert recorder.calls == []


# ── descriptor validation ────────────────────────────────────────────────────

def test_descriptor_round_trips():
    d = parse_descriptor(descriptor_dict())
    assert d.dof == 2
    assert d.joint_names == ("shoulder", "elbow")
    assert d.watchdog_ms == 200
    assert d.has_force_torque is False


@pytest.mark.parametrize("cap", [None, 600])
def test_descriptor_accepts_an_optional_command_ttl_cap(cap):
    raw = descriptor_dict()
    if cap is not None:
        raw["rate"]["max_command_ttl_ms"] = cap
    assert parse_descriptor(raw).max_command_ttl_ms == cap


@pytest.mark.parametrize("cap", [0, -1, True, "600", math.nan, math.inf, -math.inf])
def test_descriptor_rejects_invalid_command_ttl_caps(cap):
    raw = descriptor_dict()
    raw["rate"]["max_command_ttl_ms"] = cap
    with pytest.raises(DescriptorError, match="rate.max_command_ttl_ms"):
        parse_descriptor(raw)


@pytest.mark.parametrize("mutate, fragment", [
    (lambda d: d.pop("mode"), "mode"),
    (lambda d: d.update(mode="waltz"), "waltz"),
    (lambda d: d.update(joint_names=["only_one"]), "joint_names"),
    (lambda d: d["limits"].pop("lower"), "limits.lower"),
    (lambda d: d["limits"].update(upper=[1.0]), "dof"),
    (lambda d: d["rate"].pop("watchdog_ms"), "watchdog_ms"),
    (lambda d: d.update(control_interface="motus.control/2"), "control_interface"),
])
def test_descriptor_rejects_and_names_the_field(mutate, fragment):
    raw = descriptor_dict()
    mutate(raw)
    with pytest.raises(DescriptorError) as excinfo:
        parse_descriptor(raw)
    assert fragment in str(excinfo.value)


def test_force_torque_must_be_declared_even_as_null():
    """Omitting it is how a robot is assumed to have a protection it lacks."""
    raw = descriptor_dict()
    del raw["force_torque"]
    with pytest.raises(DescriptorError) as excinfo:
        parse_descriptor(raw)
    assert "force_torque" in str(excinfo.value)


def test_lower_above_upper_is_rejected():
    raw = descriptor_dict()
    raw["limits"]["lower"] = [2.0, -1.0]
    with pytest.raises(DescriptorError):
        parse_descriptor(raw)


# ── 1. contract reconciliation ───────────────────────────────────────────────

@pytest.mark.parametrize("overrides, fragment", [
    ({"dof": 3}, "dof"),
    ({"mode": "twist"}, "mode"),
    ({"schema": "motus.control/2"}, "schema"),
    ({"values": [0.0]}, "values"),
    ({"source": ""}, "source"),
])
def test_contract_mismatch_is_rejected_and_apply_is_not_called(overrides, fragment):
    clock, apply = FakeClock(), Recorder()
    sink = make_sink(clock, apply)

    msg = message(clock, [0.0, 0.0])
    msg.update(overrides)                        # updated, not passed through
    outcome = sink.submit(msg)

    assert outcome.verdict is Verdict.REJECTED
    assert fragment in outcome.reason
    assert apply.calls == []


def test_dof_mismatch_is_rejected_not_truncated():
    """A changed action space must refuse, not apply the first `dof` values."""
    clock, apply = FakeClock(), Recorder()
    sink = make_sink(clock, apply)

    outcome = sink.submit(message(clock, [0.1, 0.2, 0.3], dof=3))

    assert outcome.verdict is Verdict.REJECTED
    assert apply.calls == []


# ── 2. freshness ─────────────────────────────────────────────────────────────

def test_expired_command_is_dropped_silently():
    clock, apply = FakeClock(), Recorder()
    sink = make_sink(clock, apply)
    msg = message(clock, [0.1, 0.1], ttl_ms=100)

    clock.advance(101)
    outcome = sink.submit(msg)

    assert outcome.verdict is Verdict.DROPPED
    assert "expired" in outcome.reason
    assert apply.calls == []


def test_command_inside_ttl_is_applied():
    clock, apply = FakeClock(), Recorder()
    sink = make_sink(clock, apply)
    msg = message(clock, [0.1, 0.1], ttl_ms=100)

    clock.advance(99)
    assert sink.submit(msg).verdict is Verdict.APPLIED
    assert apply.last == (0.1, 0.1)


@pytest.mark.parametrize(("cap", "ttl", "age", "verdict"), [
    (600, 1000, 600, Verdict.APPLIED),
    (600, 1000, 601, Verdict.DROPPED),
    (600, 200, 201, Verdict.DROPPED),
    (None, 1000, 601, Verdict.APPLIED),
])
def test_command_ttl_uses_the_lower_of_producer_ttl_and_optional_cap(cap, ttl, age, verdict):
    clock, apply = FakeClock(), Recorder()
    raw = descriptor_dict()
    if cap is not None:
        raw["rate"]["max_command_ttl_ms"] = cap
    sink = make_sink(clock, apply, raw)
    cmd = message(clock, [0.1, 0.1], ttl_ms=ttl)
    clock.advance(age)

    assert sink.submit(cmd).verdict is verdict
    assert bool(apply.calls) == (verdict is Verdict.APPLIED)


def test_stale_observation_is_dropped_even_when_the_command_is_fresh():
    """A command generated just now can still be acting on an old picture."""
    clock, apply = FakeClock(), Recorder()
    raw = descriptor_dict()
    raw["rate"]["max_obs_age_ms"] = 150
    sink = make_sink(clock, apply, raw)

    msg = message(clock, [0.1, 0.1])
    msg["obs_stamp_ms"] = clock.now - 400   # freshly sent, stale input

    outcome = sink.submit(msg)

    assert outcome.verdict is Verdict.DROPPED
    assert "observation" in outcome.reason
    assert apply.calls == []


@pytest.mark.parametrize(
    "ttl, observation_age, expected_lease",
    [(80, 0, 80), (500, 450, 50), (500, 0, 200)],
)
def test_accepted_command_exposes_a_monotonic_lease(ttl, observation_age, expected_lease):
    wall, mono, apply = FakeClock(1_700_000_000_000), FakeClock(4000), Recorder()
    raw = descriptor_dict()
    raw["rate"]["max_obs_age_ms"] = 500
    sink = ControlSink(raw, apply, clock=mono, wall_clock=wall)
    outcome = sink.submit(message(wall, [0.1, 0.1], ttl_ms=ttl,
                                  obs_stamp_ms=wall.now - observation_age))
    assert outcome.applied
    assert outcome.expires_at_ms == mono.now + expected_lease


@pytest.mark.parametrize("observation_stamp, lease_ms", [(None, 120), (1020, 80)])
def test_active_expiry_uses_reported_lease_without_extending_future_stamps(observation_stamp, lease_ms):
    wall, mono, apply = FakeClock(1000), FakeClock(4000), Recorder()
    raw = _twist_descriptor()
    raw["rate"].update(max_command_ttl_ms=120, max_obs_age_ms=80)
    holds = []
    sink = ControlSink(raw, apply, clock=mono, wall_clock=wall, max_ttl_ms=160,
                       future_tolerance_ms=50, hold_on_command_expiry=True,
                       on_watchdog=lambda: holds.append(mono.now))
    msg = message(wall, [0.1, 0.1], mode="twist", ttl_ms=150,
                  stamp_ms=1030, obs_stamp_ms=observation_stamp)

    outcome = sink.submit(msg)
    assert outcome.applied
    assert outcome.expires_at_ms == 4000 + lease_ms
    mono.advance(lease_ms - 1)
    assert sink.tick() is None
    mono.advance(1)
    assert sink.tick().verdict is Verdict.DROPPED
    assert sink.tick() is None
    assert holds == [outcome.expires_at_ms]
    assert sink.stats()["watchdog_strikes"] == 0


def test_command_expiry_at_watchdog_boundary_holds_without_watchdog_strike():
    wall, mono, apply = FakeClock(1000), FakeClock(4000), Recorder()
    raw = _twist_descriptor()
    raw["rate"].update(watchdog_ms=1000, max_command_ttl_ms=1000, max_obs_age_ms=1000)
    holds = []
    sink = ControlSink(raw, apply, clock=mono, wall_clock=wall, max_ttl_ms=1000,
                       hold_on_command_expiry=True,
                       on_watchdog=lambda: holds.append(mono.now))
    outcome = sink.submit(message(wall, [0.1, 0.0], mode="twist", ttl_ms=1000,
                                  stamp_ms=wall.now, obs_stamp_ms=wall.now))
    assert outcome.applied
    assert outcome.expires_at_ms == 5000

    mono.advance(999)
    assert sink.tick() is None

    # Exact equality with watchdog_ms holds as command expiry, not a watchdog strike.
    mono.advance(1)
    expired = sink.tick()
    assert expired is not None and expired.verdict is Verdict.DROPPED
    assert "expired" in expired.reason
    assert sink.tick() is None
    assert holds == [5000]
    assert sink.stats()["watchdog_strikes"] == 0

    # A full additional watchdog period of silence still raises a watchdog strike.
    mono.advance(1000)
    strike = sink.tick()
    assert strike is not None and strike.verdict is Verdict.DROPPED
    assert "watchdog" in strike.reason
    assert sink.stats()["watchdog_strikes"] == 1


@pytest.mark.parametrize(
    "changes, verdict, reason",
    [
        ({"ttl_ms": 501}, Verdict.REJECTED, "ttl_ms"),
        ({"stamp_ms": 1051}, Verdict.REJECTED, "future"),
        ({"obs_stamp_ms": 1051}, Verdict.REJECTED, "future"),
        ({"obs_stamp_ms": None}, Verdict.REJECTED, "obs_stamp_ms"),
        ({"stamp_ms": 899}, Verdict.REJECTED, "start/resume"),
        ({"stamp_ms": 900}, Verdict.DROPPED, "expired"),
        ({"obs_stamp_ms": 500}, Verdict.DROPPED, "observation"),
    ],
)
def test_strict_freshness_rejects_without_applying_or_granting_a_lease(changes, verdict, reason):
    clock, apply = FakeClock(1000), Recorder()
    raw = descriptor_dict()
    raw["rate"]["max_obs_age_ms"] = 500
    sink = make_sink(clock, apply, raw, max_ttl_ms=500, future_tolerance_ms=50,
                     min_stamp_ms=900, require_observation=True, require_live_lease=True)
    result = sink.submit(message(clock, [0.1, 0.1], **changes))
    assert result.verdict is verdict
    assert reason in result.reason
    assert result.expires_at_ms is None
    assert not apply.calls


def test_out_of_order_seq_is_dropped():
    clock, apply = FakeClock(), Recorder()
    sink = make_sink(clock, apply)

    assert sink.submit(message(clock, [0.05, 0.05], seq=7)).applied
    outcome = sink.submit(message(clock, [0.0, 0.0], seq=6))

    assert outcome.verdict is Verdict.DROPPED
    assert "seq" in outcome.reason
    assert len(apply.calls) == 1


# ── 4. step clamping ─────────────────────────────────────────────────────────

def test_oversized_step_is_clamped_not_rejected():
    """A clamped point still goes where the policy meant, just more slowly."""
    clock, apply = FakeClock(), Recorder()
    sink = make_sink(clock, apply)

    sink.submit(message(clock, [0.0, 0.0], seq=1))
    clock.advance(33)
    outcome = sink.submit(message(clock, [0.9, -0.9], seq=2))

    assert outcome.verdict is Verdict.CLAMPED
    assert apply.last == (0.1, -0.1)          # one max_delta_per_step, both ways
    assert outcome.warnings and "clamped" in outcome.warnings[0]


def test_step_within_limit_is_untouched():
    clock, apply = FakeClock(), Recorder()
    sink = make_sink(clock, apply)

    sink.submit(message(clock, [0.0, 0.0], seq=1))
    clock.advance(33)
    outcome = sink.submit(message(clock, [0.05, 0.05], seq=2))

    assert outcome.verdict is Verdict.APPLIED
    assert apply.last == (0.05, 0.05)


# ── 5. hard limits ───────────────────────────────────────────────────────────

def test_out_of_bounds_command_is_rejected_whole_not_clamped_to_the_bound():
    """Clamping to a joint limit invents a trajectory nobody validated."""
    clock, apply = FakeClock(), Recorder()
    raw = descriptor_dict()
    del raw["limits"]["max_delta_per_step"]     # isolate the hard-limit check
    sink = make_sink(clock, apply, raw)

    outcome = sink.submit(message(clock, [5.0, 0.0]))

    assert outcome.verdict is Verdict.REJECTED
    assert "shoulder" in outcome.reason
    assert apply.calls == []                    # not a single point got through


def test_velocity_limit_rejects():
    clock, apply = FakeClock(), Recorder()
    raw = descriptor_dict()
    del raw["limits"]["max_delta_per_step"]
    raw["limits"]["max_velocity"] = [1.0, 1.0]  # rad/s
    sink = make_sink(clock, apply, raw)

    sink.submit(message(clock, [0.0, 0.0], seq=1))
    clock.advance(10)                            # 0.5 rad in 10 ms = 50 rad/s
    outcome = sink.submit(message(clock, [0.5, 0.0], seq=2))

    assert outcome.verdict is Verdict.REJECTED
    assert "would move at" in outcome.reason
    assert len(apply.calls) == 1


# ── 7. force-torque abort ────────────────────────────────────────────────────

def test_force_torque_over_threshold_aborts_and_blocks_further_commands():
    clock, apply = FakeClock(), Recorder()
    aborts = []
    raw = descriptor_dict(force_torque=[10.0, 10.0])
    sink = make_sink(clock, apply, raw, on_abort=lambda: aborts.append(True))

    sink.submit(message(clock, [0.0, 0.0], seq=1))
    outcome = sink.force_torque([2.0, 25.0])

    assert outcome.verdict is Verdict.ABORTED
    assert aborts == [True]
    assert sink.aborted

    clock.advance(10)
    after = sink.submit(message(clock, [0.05, 0.05], seq=2))
    assert after.verdict is Verdict.ABORTED
    assert len(apply.calls) == 1                 # the pre-abort one only


def test_force_torque_is_a_noop_when_the_robot_declares_none():
    clock, apply = FakeClock(), Recorder()
    sink = make_sink(clock, apply)               # force_torque: None

    assert sink.force_torque([999.0, 999.0]) is None
    assert not sink.aborted


def test_abort_only_clears_on_explicit_reset():
    """An abort that healed itself would turn a fault into a stutter."""
    clock, apply = FakeClock(), Recorder()
    sink = make_sink(clock, apply, descriptor_dict(force_torque=[1.0, 1.0]))

    sink.submit(message(clock, [0.0, 0.0], seq=1))
    sink.force_torque([5.0, 0.0])
    assert sink.aborted

    sink.reset()
    assert not sink.aborted
    clock.advance(10)
    assert sink.submit(message(clock, [0.05, 0.05], seq=1)).applied


# ── 9. watchdog timing ───────────────────────────────────────────────────────

def test_watchdog_fires_at_watchdog_ms_and_not_before():
    clock, apply = FakeClock(), Recorder()
    fired = []
    sink = make_sink(clock, apply, on_watchdog=lambda: fired.append(clock.now))

    sink.submit(message(clock, [0.0, 0.0]))

    clock.advance(199)
    assert sink.tick() is None
    assert fired == []

    clock.advance(1)                             # exactly watchdog_ms
    outcome = sink.tick()
    assert outcome is not None and "watchdog" in outcome.reason
    assert len(fired) == 1
    assert sink.holding


def test_watchdog_is_silent_before_the_first_command():
    """A card that has never been used has not promised anything yet."""
    clock, apply = FakeClock(), Recorder()
    fired = []
    sink = make_sink(clock, apply, on_watchdog=lambda: fired.append(True))

    clock.advance(10_000)

    assert sink.tick() is None
    assert fired == []


def test_a_valid_command_clears_the_hold():
    clock, apply = FakeClock(), Recorder()
    sink = make_sink(clock, apply)

    sink.submit(message(clock, [0.0, 0.0], seq=1))
    clock.advance(250)
    sink.tick()
    assert sink.holding

    assert sink.submit(message(clock, [0.05, 0.05], seq=2)).applied
    assert not sink.holding
    assert sink.stats()["watchdog_strikes"] == 0


# ── 10. escalation ───────────────────────────────────────────────────────────

def test_repeated_silence_escalates_from_hold_to_abort():
    """Otherwise the robot holds an arm up forever while the agent waits."""
    clock, apply = FakeClock(), Recorder()
    holds, aborts = [], []
    sink = make_sink(
        clock, apply,
        on_watchdog=lambda: holds.append(True),
        on_abort=lambda: aborts.append(True),
        escalate_after=3,
    )

    sink.submit(message(clock, [0.0, 0.0]))

    outcomes = []
    for _ in range(3):
        clock.advance(200)
        outcomes.append(sink.tick())

    assert [o.verdict for o in outcomes[:2]] == [Verdict.DROPPED, Verdict.DROPPED]
    assert outcomes[2].verdict is Verdict.ABORTED
    assert len(holds) == 2
    assert aborts == [True]
    # Stood down, not aborted: the escalation raises the *response*, it does not
    # take the sink out of service. Only force-torque does that.
    assert not sink.aborted
    assert sink.stats()["stood_down"]


def test_strikes_count_periods_not_ticks():
    """Escalation must not depend on how often the caller happens to tick."""
    clock, apply = FakeClock(), Recorder()
    sink = make_sink(clock, apply, escalate_after=3)

    sink.submit(message(clock, [0.0, 0.0]))
    clock.advance(200)
    sink.tick()

    for _ in range(50):                          # a busy caller, same period
        clock.advance(1)
        sink.tick()

    assert not sink.aborted
    assert sink.stats()["watchdog_strikes"] == 1


# ── standing down vs aborting ────────────────────────────────────────────────
#
# These two used to be the same state, and the rule that produced contradicted
# itself: four watchdog periods of silence resumed on their own, five needed an
# operator. Measured on Tianyi, restarting the policy card upstream takes longer
# than five periods, so reconfiguring a policy left the driver refusing every
# command until somebody rebuilt the card by hand.

def test_a_stood_down_sink_resumes_on_the_next_good_command():
    """The command is the evidence the silence is over.

    Safe for the same reason an ordinary hold is: freshness means it was
    computed from a recent observation, and the step clamp still holds against
    the last applied values, which survive.
    """
    clock, apply = FakeClock(), Recorder()
    sink = make_sink(clock, apply, escalate_after=3)
    sink.submit(message(clock, [0.0, 0.0]))

    for _ in range(3):
        clock.advance(200)
        sink.tick()
    assert sink.stats()["stood_down"]

    applied_before = len(apply.calls)
    outcome = sink.submit(message(clock, [0.01, 0.01], seq=2))

    assert outcome.applied
    assert len(apply.calls) == applied_before + 1
    assert not sink.stats()["stood_down"]
    assert not sink.stats()["holding"]


def test_a_stood_down_sink_stops_re_firing_the_abort_handler():
    """A driver whose abort handler returns to a safe pose would otherwise
    re-issue that move every watchdog period, forever."""
    clock, apply = FakeClock(), Recorder()
    aborts = []
    sink = make_sink(clock, apply, on_abort=lambda: aborts.append(True),
                     escalate_after=2)
    sink.submit(message(clock, [0.0, 0.0]))

    for _ in range(8):
        clock.advance(200)
        sink.tick()

    assert aborts == [True]


def test_only_an_applied_command_ends_a_stand_down():
    """A command that is dropped or rejected is not evidence of anything."""
    clock, apply = FakeClock(), Recorder()
    sink = make_sink(clock, apply, escalate_after=2)
    sink.submit(message(clock, [0.0, 0.0]))
    for _ in range(2):
        clock.advance(200)
        sink.tick()
    assert sink.stats()["stood_down"]

    stale = message(clock, [0.01, 0.01], seq=2, ttl_ms=1)
    clock.advance(50)                       # past its ttl
    assert sink.submit(stale).verdict is Verdict.DROPPED
    assert sink.stats()["stood_down"]


def test_force_torque_still_latches_and_no_command_talks_it_round():
    """The difference that justifies having two states at all: after an impact
    the next command is precisely the one that must not run."""
    clock, apply = FakeClock(), Recorder()
    sink = make_sink(clock, apply, descriptor_dict(force_torque=[10.0, 10.0]))
    sink.submit(message(clock, [0.0, 0.0]))

    assert sink.force_torque([2.0, 25.0]).verdict is Verdict.ABORTED
    assert sink.aborted
    assert not sink.stats()["stood_down"]

    applied_before = len(apply.calls)
    clock.advance(10)
    assert sink.submit(message(clock, [0.01, 0.01], seq=2)).verdict is Verdict.ABORTED
    assert len(apply.calls) == applied_before
    assert sink.aborted

    sink.reset()
    assert not sink.aborted
    assert not sink.stats()["stood_down"]


# ── 3. priority arbitration ──────────────────────────────────────────────────

def test_low_priority_source_cannot_move_anything_while_a_high_one_is_live():
    clock, apply = FakeClock(), Recorder()
    sink = make_sink(clock, apply)

    assert sink.submit(message(clock, [0.05, 0.05], seq=1,
                               source="teleop", priority=90)).applied
    clock.advance(10)
    outcome = sink.submit(message(clock, [0.0, 0.0], seq=1,
                                  source="vla", priority=50))

    assert outcome.verdict is Verdict.DROPPED
    assert "outranked" in outcome.reason
    assert len(apply.calls) == 1
    assert apply.last == (0.05, 0.05)


def test_the_channel_is_released_once_the_holder_goes_quiet():
    clock, apply = FakeClock(), Recorder()
    sink = make_sink(clock, apply)

    sink.submit(message(clock, [0.05, 0.05], seq=1, source="teleop", priority=90))
    clock.advance(201)                           # longer than watchdog_ms

    outcome = sink.submit(message(clock, [0.1, 0.1], seq=1,
                                  source="vla", priority=50))
    assert outcome.applied


def test_an_outranked_source_does_not_advance_its_own_seq():
    """Or its first command after winning the channel back looks like a replay."""
    clock, apply = FakeClock(), Recorder()
    sink = make_sink(clock, apply)

    sink.submit(message(clock, [0.05, 0.05], seq=1, source="teleop", priority=90))
    clock.advance(10)
    assert sink.submit(message(clock, [0.0, 0.0], seq=5,
                               source="vla", priority=50)).verdict is Verdict.DROPPED

    clock.advance(201)                           # teleop goes quiet
    outcome = sink.submit(message(clock, [0.1, 0.1], seq=5,
                                  source="vla", priority=50))
    assert outcome.applied


def test_higher_priority_takes_over_immediately():
    clock, apply = FakeClock(), Recorder()
    sink = make_sink(clock, apply)

    sink.submit(message(clock, [0.0, 0.0], seq=1, source="vla", priority=50))
    clock.advance(10)
    outcome = sink.submit(message(clock, [0.05, 0.05], seq=1,
                                  source="estop_pendant", priority=99))

    assert outcome.applied
    assert sink.stats()["holder"] == "estop_pendant"


# ── counters ─────────────────────────────────────────────────────────────────

def test_counters_separate_dropped_from_rejected():
    """Dropped is the network being a network; rejected is somebody's mistake."""
    clock, apply = FakeClock(), Recorder()
    sink = make_sink(clock, apply)

    sink.submit(message(clock, [0.0, 0.0], seq=1))
    sink.submit(message(clock, [0.0, 0.0], seq=1))          # replay → dropped
    sink.submit(message(clock, [0.0, 0.0], seq=2, dof=9))   # contract → rejected

    counters = sink.stats()["counters"]
    assert counters["applied"] == 1
    assert counters["dropped"] == 1
    assert counters["rejected"] == 1


# ── 按段声明动作空间：一个向量里可以有两种空间 ───────────────────────────────


def test_groups_inherit_the_descriptor_mode_when_they_do_not_declare_one():
    """每一个已有的驱动都是单一空间，所以不写就是「和整体一样」，不是「未知」。

    这条钉的是向后兼容：仓库里现存的每一份 descriptor 都没有按段的 mode，它们
    必须继续解析出和从前一样的东西。
    """
    parsed = parse_descriptor(descriptor_dict())
    assert parsed.groups
    assert all(group.mode == parsed.mode for group in parsed.groups)


def test_a_vector_can_carry_two_action_spaces_at_once():
    """UnifoLM-VLA 的 G1 输出就是混的，这是这个字段存在的唯一理由。

    23 维 = 2 × [末端 xyz(3) + R6 旋转(6) + 夹爪(1)] + 腰 rpy(3)：前面是笛卡尔
    位姿，腰那三个是关节角。整个 descriptor 只有一个 mode 的话，这种向量声明
    不出来 —— 只能谎报一个，而谎报的后果是位姿被当成关节角发给机械臂。
    """
    # 共享的 descriptor_dict() 只有 2 维，撑不下「位姿 + 腰」这个形状，所以这条
    # 用例自己搭一个 —— 被测的是混合声明，不是那份 fixture。位姿那段是 7 维
    # （xyz + 单位四元数 xyzw），规范化之后的标准布局，不是模型原生的 R6。
    raw = descriptor_dict()
    raw["dof"] = 8
    raw["joint_names"] = ["x", "y", "z", "qx", "qy", "qz", "qw", "waist"]
    raw["limits"] = {"lower": [-1.0] * 8, "upper": [1.0] * 8}
    raw["groups"] = [
        {"name": "eef", "offset": 0, "count": 7,
         "unit": "m", "resource": "arm", "mode": "eef_pose"},
        {"name": "waist", "offset": 7, "count": 1,
         "unit": "rad", "resource": "waist"},          # 不写 → 继承 joint_position
    ]
    parsed = parse_descriptor(raw)
    assert [g.mode for g in parsed.groups] == ["eef_pose", parsed.mode]
    # 混合向量里只有位姿那段带四元数，腰不带 —— sink 的三处逐值检查就是靠这个
    # 索引集合避开四元数的。
    assert parsed.eef_quat_offsets == (3,)


def test_a_group_mode_outside_the_vocabulary_is_refused():
    """词汇表小是有意的：每个 mode 都是一份关于 `values` 含义的契约，
    而一个没人实现的 mode 就是一个没人测过的 mode。"""
    raw = descriptor_dict()
    raw["groups"] = [{"name": "all", "offset": 0, "count": raw["dof"],
                      "mode": "eef_r6_g1"}]
    with pytest.raises(Exception) as caught:
        parse_descriptor(raw)
    assert "eef_r6_g1" in str(caught.value)


# ── eef_pose：位姿段的四元数 ─────────────────────────────────────────────────
#
# 这一组测的是「为什么标准布局用四元数而不是 rpy 或 R6」。三种都是一串浮点数，
# 接反了都不报错；四元数是其中唯一自带校验的那一个，而下面第一条就是那份校验。


def eef_descriptor_dict(**overrides):
    """一个末端位姿 + 一个腰关节：混合向量的最小形状。

    `max_delta_per_step` 与 `max_velocity` 在 `qx` 那一格上是**弧度**，整段姿态
    共用它 —— 另外三格不读。见 sink._clamp_step。
    """
    base = descriptor_dict()
    base.update({
        "dof": 8,
        "joint_names": ["x", "y", "z", "qx", "qy", "qz", "qw", "waist"],
        "limits": {
            "lower": [-2.0] * 8,
            "upper": [2.0] * 8,
            "max_delta_per_step": [0.05, 0.05, 0.05, 0.2, 0.2, 0.2, 0.2, 0.1],
            "max_velocity": [1.0, 1.0, 1.0, 6.0, 6.0, 6.0, 6.0, 1.0],
        },
        "groups": [
            {"name": "eef", "offset": 0, "count": 7, "mode": "eef_pose"},
            {"name": "waist", "offset": 7, "count": 1, "mode": "joint_position"},
        ],
    })
    base.update(overrides)
    return base


def eef_message(clock, values, **overrides):
    return message(clock, values, dof=8, **overrides)


def identity_pose(waist=0.0):
    return [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, waist]


def test_a_rotation_that_is_not_a_unit_quaternion_is_rejected():
    """把 rpy 或者 R6 的前四个数填进四元数那四格，范数不会是 1。

    **这是选四元数的全部理由。** 维度对得上、消息校验通过、延迟正常，而机械臂
    会走到错误的地方 —— 除非有一条检查抓得住「这四个数根本不是一个旋转」。
    """
    clock, recorder = FakeClock(), Recorder()
    sink = make_sink(clock, recorder, eef_descriptor_dict())

    # rpy (0.1, 0.2, 0.3) 被当成 quat 的前三个数，第四格是 R6 漏进来的下一个值。
    outcome = sink.submit(eef_message(clock, [0.0, 0.0, 0.0, 0.1, 0.2, 0.3, 0.4, 0.0]))
    assert outcome.verdict is Verdict.REJECTED
    assert "unit quaternion" in outcome.reason
    assert recorder.calls == []


def test_a_unit_quaternion_passes_and_a_slightly_off_one_still_does():
    """容差要能容下 JSON 往返和 float32 的动作头，不能容下另一种表示。"""
    clock, recorder = FakeClock(), Recorder()
    sink = make_sink(clock, recorder, eef_descriptor_dict())

    assert sink.submit(eef_message(clock, identity_pose())).applied
    clock.advance(40)
    nearly = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0 - 5e-4, 0.0]
    assert sink.submit(eef_message(clock, nearly, seq=2)).applied


def test_the_orientation_step_clamp_keeps_the_quaternion_unit_length():
    """逐分量钳位会破坏单位范数，然后下一条消息在契约检查处被拒。

    症状是「策略一动快就全被拒」，而那条报错一个字都不提钳位。所以姿态走
    slerp 角度钳位，这条用例断言的正是「钳过之后它仍然是个合法四元数」。
    """
    import math

    clock, recorder = FakeClock(), Recorder()
    sink = make_sink(clock, recorder, eef_descriptor_dict())
    assert sink.submit(eef_message(clock, identity_pose())).applied

    # 绕 z 转 1.2 rad，远超每步 0.2 rad 的上限。
    half = 1.2 / 2
    clock.advance(40)
    outcome = sink.submit(eef_message(
        clock,
        [0.0, 0.0, 0.0, 0.0, 0.0, math.sin(half), math.cos(half), 0.0],
        seq=2,
    ))

    assert outcome.verdict is Verdict.CLAMPED
    applied = recorder.calls[-1][0]
    quaternion = applied[3:7]
    assert abs(math.sqrt(sum(v * v for v in quaternion)) - 1.0) < 1e-9
    # 走了 0.2 rad，不是 1.2。
    travelled = 2 * math.acos(min(1.0, abs(quaternion[3])))
    assert abs(travelled - 0.2) < 1e-6


def test_the_opposite_sign_quaternion_is_the_same_orientation_not_a_half_turn():
    """`q` 和 `-q` 是同一个朝向。策略输出翻个号不要钱，而按分量算就是 180°。

    不处理的话，一个静止不动的末端会被判成每步都在极速翻转，然后被限速拒掉。
    """
    clock, recorder = FakeClock(), Recorder()
    sink = make_sink(clock, recorder, eef_descriptor_dict())
    assert sink.submit(eef_message(clock, identity_pose())).applied

    clock.advance(40)
    flipped = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, -1.0, 0.0]
    outcome = sink.submit(eef_message(clock, flipped, seq=2))
    assert outcome.verdict is Verdict.APPLIED      # 没被钳，也没被限速拒


def test_a_quaternion_component_is_not_checked_against_position_bounds():
    """四元数分量的上下界没有物理意义 —— 任何单位四元数四个分量都在 [-1, 1]，
    而同一个朝向可以把它们全取反。真正的边界是手臂的关节限位，那是 IK 的事。"""
    clock, recorder = FakeClock(), Recorder()
    raw = eef_descriptor_dict()
    # 位置那三维收紧到 ±0.01，姿态四维给一个**荒谬的**窄区间：它应当被忽略。
    raw["limits"]["lower"] = [-0.01, -0.01, -0.01, 0.9, 0.9, 0.9, 0.9, -2.0]
    raw["limits"]["upper"] = [0.01, 0.01, 0.01, 0.95, 0.95, 0.95, 0.95, 2.0]
    sink = make_sink(clock, recorder, raw)

    assert sink.submit(eef_message(clock, identity_pose())).applied

    # 而位置的限位照旧生效 —— 步长钳位先把 0.5 削到 0.05，仍然在界外。
    clock.advance(40)
    outcome = sink.submit(eef_message(
        clock, [0.5, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0], seq=2))
    assert outcome.verdict is Verdict.REJECTED
    assert outcome.reason.startswith("x at ") and "outside" in outcome.reason


def test_an_eef_pose_group_whose_width_is_not_a_multiple_of_seven_is_refused():
    """6 是 rpy 配 xyz，9 是 R6 配 xyz，8 是把夹爪塞了进来 —— 三种都会被逐位
    读成四元数，不报错。宽度是能在解析期就抓住它们的地方。"""
    for count in (3, 6, 8, 9):
        raw = descriptor_dict()
        raw["dof"] = count
        raw["joint_names"] = [f"j{i}" for i in range(count)]
        raw["limits"] = {"lower": [-1.0] * count, "upper": [1.0] * count}
        raw["groups"] = [{"name": "eef", "offset": 0, "count": count,
                          "mode": "eef_pose"}]
        with pytest.raises(DescriptorError) as caught:
            parse_descriptor(raw)
        assert "eef_pose" in str(caught.value)


def test_two_end_effectors_in_one_group_are_two_quaternions():
    """双臂可以是一段 14 维，也可以是两段各 7 维。两种都要找得出两个朝向。"""
    raw = descriptor_dict()
    raw["dof"] = 14
    raw["joint_names"] = [f"j{i}" for i in range(14)]
    raw["limits"] = {"lower": [-1.0] * 14, "upper": [1.0] * 14}
    raw["groups"] = [{"name": "arms", "offset": 0, "count": 14,
                      "mode": "eef_pose"}]
    assert parse_descriptor(raw).eef_quat_offsets == (3, 10)


# ── 新鲜度比的是两个进程之间的时间，所以必须同一个纪元 ──────────────────────


def test_a_wall_clock_stamp_is_actually_compared_against_wall_clock():
    """**这条是整个文件里最重要的一条，因为它此前不存在。**

    消息里的 `stamp_ms` / `obs_stamp_ms` 由**另一个进程**打上，`motus.control/1`
    把它们定义成 Unix 毫秒（`actucore` 发的就是 `int(time.time() * 1000)`）。而
    sink 原本拿 `time.monotonic()` 去减它们 —— 「本机开机至今」减「1970 至今」，
    约 -1.79e12。

    后果不是报错，是整条新鲜度检查静音：`age` 永远是巨大的负数，永远小于任何
    `ttl`。实测过：一条一小时前生成、基于一小时前观测的指令，verdict 是 `applied`。

    这个 bug 能活到真机测试的前一刻，是因为**这个文件里每一条用例都注入 FakeClock**
    —— 注入之后 stamp 和 now 自然同一个纪元，而那正是真实链路上不成立的前提。所以
    这条用例故意**不注入** wall_clock，用真实的墙钟。
    """
    import time as real_time

    clock, recorder = FakeClock(), Recorder()
    # 只注入内部计时的那个时钟；wall_clock 留默认，也就是真的 time.time()。
    sink = ControlSink(descriptor_dict(), recorder, clock=clock)

    wall_now = int(real_time.time() * 1000)
    stale = message(clock, [0.1, 0.1], ttl_ms=100)
    stale["stamp_ms"] = wall_now - 3_600_000        # 一小时前生成
    stale["obs_stamp_ms"] = wall_now - 3_600_000    # 基于一小时前的观测

    outcome = sink.submit(stale)

    assert outcome.verdict is Verdict.DROPPED, "过期指令必须被丢弃"
    assert "expired" in outcome.reason
    assert recorder.calls == [], "陈旧指令绝不能到达 apply"


def test_a_fresh_wall_clock_command_still_passes():
    """修复不能把正常的指令也挡掉 —— 否则整条流都停了。"""
    import time as real_time

    clock, recorder = FakeClock(), Recorder()
    sink = ControlSink(descriptor_dict(), recorder, clock=clock)

    wall_now = int(real_time.time() * 1000)
    fresh = message(clock, [0.1, 0.1], ttl_ms=500)
    fresh["stamp_ms"] = wall_now
    fresh["obs_stamp_ms"] = wall_now

    assert sink.submit(fresh).applied
    assert recorder.last == (0.1, 0.1)


def test_the_two_clocks_are_separate_on_purpose():
    """内部计时仍然用单调时钟：时长测量不该被 NTP 跳变影响。

    跨进程比较需要共同的纪元，时长测量不需要 —— 两件事两个时钟。
    """
    clock, recorder = FakeClock(), Recorder()
    sink = ControlSink(descriptor_dict(), recorder, clock=clock)
    assert sink._clock is clock
    assert sink._wall_clock is not clock


# ── advisory：收下但不执行 ───────────────────────────────────────────────────
#
# 这一组的由来是一次实测：G1 的 1 自由度腰上，`unifolm-vla-g1` 的 25 步动作块
# **一步都没通过**，全数停在 `waist_roll at 0.1380 outside [-0.02, 0.02]`。那个
# 限位没错（腰确实动不了），但它把**整条**指令拒掉了，连同两条手臂——而手臂的
# 目标是绝对末端位姿，本来完全可以执行。
#
# advisory 说的是「这一段我收下但不执行」，于是它的限位、步长和速度都不再被检查：
# 检查一个不会被执行的数没有意义。丢维的**许可**来自生产者（`motus.vla/1` 的
# `optional`），在 actucore 的协商里对质，不在这里。


def advisory_descriptor(**overrides):
    """两维，第二维声明成 advisory。"""
    raw = descriptor_dict(**overrides)
    raw["groups"] = [
        {"name": "driven", "offset": 0, "count": 1},
        {"name": "ignored", "offset": 1, "count": 1, "advisory": True},
    ]
    return raw


def test_a_value_outside_an_advisory_limit_does_not_reject_the_command():
    """整组用例的核心：真机上就是这一条把整条管线挡在门外的。"""
    clock, apply = FakeClock(), Recorder()
    sink = make_sink(clock, apply, parse_descriptor(advisory_descriptor()))
    outcome = sink.submit(message(clock, [0.0, 99.0]))
    assert outcome.verdict is Verdict.APPLIED
    assert apply.last[0] == 0.0


def test_the_driven_dimensions_are_still_checked(monkeypatch):
    """advisory 是**按段**放行的，不是整条向量的开关。

    如果它顺手放过了相邻的维，那就不是「丢掉一段」而是「关掉限位」，
    而后者的症状是手臂走到限位外，没有任何一处报错。
    """
    clock, apply = FakeClock(), Recorder()
    sink = make_sink(clock, apply, parse_descriptor(advisory_descriptor()))
    outcome = sink.submit(message(clock, [99.0, 0.0]))
    assert outcome.verdict is Verdict.REJECTED
    assert "shoulder" in outcome.reason


def test_an_advisory_value_is_not_step_clamped():
    """钳它只会让状态回报里那个数看起来被平滑过，而它根本没去过任何地方。"""
    clock, apply = FakeClock(), Recorder()
    sink = make_sink(clock, apply, parse_descriptor(advisory_descriptor()))
    sink.submit(message(clock, [0.0, 0.0]))
    clock.advance(33)
    sink.submit(message(clock, [0.0, 5.0], seq=2))
    assert apply.last[1] == 5.0            # 逐位原样，limit 是 0.1


def test_an_advisory_dimension_has_no_speed_limit_either():
    """限位和速度是同一件事的两种说法，只放行一种等于没放行。"""
    clock, apply = FakeClock(), Recorder()
    raw = advisory_descriptor()
    raw["limits"]["max_velocity"] = [1.0, 1.0]
    raw["limits"]["max_delta_per_step"] = [100.0, 100.0]
    sink = make_sink(clock, apply, parse_descriptor(raw))
    sink.submit(message(clock, [0.0, 0.0]))
    clock.advance(10)                       # 0.9 rad / 0.01 s = 90 rad/s
    outcome = sink.submit(message(clock, [0.0, 0.9], seq=2))
    assert outcome.verdict is Verdict.APPLIED


def test_a_descriptor_without_advisory_executes_everything():
    """缺省必须是「会执行」。

    反过来——缺省可丢——会让今天每一个驱动的每一段悄悄变成可丢，而这个字段
    存在的理由正好是不让丢维悄悄发生。
    """
    parsed = parse_descriptor(descriptor_dict())
    assert parsed.advisory_indices == frozenset()
    assert all(not group.advisory for group in parsed.groups)


def test_a_non_boolean_advisory_is_refused():
    """字符串 "false" 是真值，而这个字段的方向是**放行**。

    填错的代价是一段本该被限位守住的动作变成不检查——一个静默放宽的约束。
    """
    raw = advisory_descriptor()
    raw["groups"][1]["advisory"] = "false"
    with pytest.raises(DescriptorError, match="advisory"):
        parse_descriptor(raw)


def _velocity_receiver(*resources, frame=""):
    raw = _twist_descriptor()
    raw["frame"] = frame
    if resources:
        raw["groups"] = [
            {"name": f"axis{i}", "offset": i, "count": 1, "resource": resource}
            for i, resource in enumerate(resources)
        ]
    return raw


@pytest.mark.parametrize("target, fmt, other_fmt", [
    ("base", "control/velocity", "control/head_velocity"),
    ("head", "control/head_velocity", "control/velocity"),
])
@pytest.mark.parametrize("declared_by", ["groups", "frame", "both"])
def test_twist_target_checks_each_supplied_field_before_arbitration(
        target, fmt, other_fmt, declared_by):
    clock, apply = FakeClock(), Recorder()
    groups = (target, target) if declared_by != "frame" else ()
    frame = target + "_link" if declared_by != "groups" else ""
    sink = make_sink(clock, apply, _velocity_receiver(*groups, frame=frame))
    cmd = message(clock, [0., .1], mode="twist")
    other = "head" if target == "base" else "base"
    for tags in [
        {"resource": other}, {"format": other_fmt},
        {"format": other_fmt, "resource": other},
        {"format": fmt, "resource": other}, {"format": other_fmt, "resource": target},
        {"format": None}, {"resource": ["base"]}, {"format": "unknown"},
    ]:
        refused = sink.submit({**cmd, **tags})
        assert refused.verdict is Verdict.REJECTED and "twist" in refused.reason
    assert not apply.calls and sink.stats()["holder"] is None
    assert not sink.stats()["active"]
    # Reuse the rejected sequence, then exercise both partial and legacy frames.
    for seq, tags in enumerate([
        {"format": fmt, "resource": target}, {"format": fmt}, {"resource": target}, {},
    ], 1):
        assert sink.submit({**cmd, "seq": seq, **tags}).applied
    assert len(apply.calls) == 4


@pytest.mark.parametrize("target, other", [("base", "head"), ("head", "base")])
def test_inherited_twist_group_mode_also_checks_the_target(target, other):
    from dataclasses import replace

    # Descriptor objects may be passed directly. A Group with the default
    # empty mode inherits the parent, just like an omitted mode in a dict.
    desc = parse_descriptor(_velocity_receiver(target, target))
    desc = replace(desc, groups=tuple(replace(g, mode="") for g in desc.groups))
    clock, apply = FakeClock(), Recorder()
    sink = make_sink(clock, apply, desc)
    cmd = message(clock, [0., .1], mode="twist")
    assert sink.submit({**cmd, "resource": other}).verdict is Verdict.REJECTED
    assert not apply.calls
    assert sink.submit({**cmd, "resource": target}).applied
    assert len(apply.calls) == 1


@pytest.mark.parametrize("wrong", [
    {"resource": "head", "format": "control/head_velocity"},
    {"frame": "head_link"}, {"frame_id": "head_link"},
])
def test_wrong_twist_target_cannot_renew_a_lease_or_take_over_a_live_source(wrong):
    clock, apply, holds = FakeClock(), Recorder(), []
    sink = make_sink(clock, apply, _velocity_receiver("base", "base"),
                     hold_on_command_expiry=True, on_watchdog=lambda: holds.append(clock()))
    first = sink.submit(message(clock, [0., .1], mode="twist", source="original"))
    assert first.applied and first.expires_at_ms == clock() + 100
    clock.advance(90)
    late = message(clock, [0., -.1], mode="twist", source="relay", priority=99)
    assert sink.submit({**late, **wrong}).verdict is Verdict.REJECTED
    assert sink.stats()["holder"] == "original" and len(apply.calls) == 1
    clock.advance(9)
    assert sink.tick() is None
    clock.advance(1)
    assert sink.tick().verdict is Verdict.DROPPED and holds == [first.expires_at_ms]
    assert sink.submit({**late, "resource": "base", "format": "control/velocity"}).applied


def test_conflicting_receiver_frame_and_resource_cannot_route_a_tagged_twist():
    clock, apply = FakeClock(), Recorder()
    sink = make_sink(clock, apply, _velocity_receiver("base", "base", frame="head_link"))
    cmd = message(clock, [0., .1], mode="twist")
    for target in ("base", "head"):
        assert sink.submit({**cmd, "resource": target}).verdict is Verdict.REJECTED
    assert not apply.calls
    assert sink.submit(cmd).applied


def test_twist_target_check_does_not_infer_a_route_for_other_contracts():
    mixed = _velocity_receiver("base", "base", frame="base_link")
    mixed["groups"][0]["mode"] = "joint_position"
    for raw in (
        descriptor_dict(frame="base_link"), mixed, _velocity_receiver(),
        _velocity_receiver("base", "head", frame="base_link"),
        _velocity_receiver("arm", "arm", frame="head_link"),
        dict(_twist_descriptor(), resource="arm", frame_id="base_link"),
    ):
        clock, apply = FakeClock(), Recorder()
        sink = make_sink(clock, apply, raw)
        assert sink.submit(message(clock, [0., .1], mode=raw["mode"],
                                   resource="head", format="control/velocity")).applied
        assert len(apply.calls) == 1


@pytest.mark.parametrize("in_group", [False, True])
@pytest.mark.parametrize("key, base, head", [
    ("resource", "base", "head"),
    ("format", "control/velocity", "control/head_velocity"),
    ("frame", "base_link", "head_link"),
    ("frame_id", "base_link", "head_link"),
])
def test_single_twist_declaration_routes_without_changing_ownership(in_group, key, base, head):
    for target, tag, other in (("base", base, "head"), ("head", head, "base")):
        raw = _twist_descriptor()
        if in_group:
            raw["groups"] = [{"name": "axes", "offset": 0, "count": 2, key: tag}]
        else:
            raw[key] = tag
        desc = parse_descriptor(raw)
        assert desc.resources == ((target,) if in_group and key == "resource" else ())
        # A later mutation of the original dict must not retarget this sink.
        (raw["groups"][0] if in_group else raw)[key] = head if target == "base" else base
        clock, apply = FakeClock(), Recorder()
        sink = make_sink(clock, apply, desc)
        cmd = message(clock, [0., .1], mode="twist")
        wrong = {**cmd, "resource": other,
                 "format": "control/head_velocity" if other == "head" else "control/velocity"}
        assert sink.submit(wrong).verdict is Verdict.REJECTED
        assert not apply.calls and sink.stats()["holder"] is None
        assert sink.submit({**cmd, "resource": target}).applied
        assert len(apply.calls) == 1


@pytest.mark.parametrize("top, group", [
    ({"resource": "base"}, {"frame_id": "head_link"}),
    ({"frame_id": "base_link"}, {"format": "control/head_velocity"}),
    ({"format": "control/velocity"}, {"resource": "head"}),
    ({"resource": "base", "format": "control/head_velocity"}, {}),
    ({}, {"frame": "head_link", "frame_id": "base_link"}),
])
def test_conflicting_twist_declarations_reject_marked_frames_only(top, group):
    raw = dict(_twist_descriptor(), **top)
    raw["groups"] = [{"name": "axes", "offset": 0, "count": 2, **group}]
    clock, apply = FakeClock(), Recorder()
    sink = make_sink(clock, apply, raw)
    cmd = message(clock, [0., .1], mode="twist")
    for target in ("base", "head"):
        assert sink.submit({**cmd, "resource": target}).verdict is Verdict.REJECTED
    assert not apply.calls
    assert sink.submit(cmd).applied


def test_twist_declaration_cannot_retarget_a_running_sink():
    raw = dict(_twist_descriptor(), resource="base")
    clock, apply = FakeClock(), Recorder()
    sink = make_sink(clock, apply, raw)
    sink.reconfigure(dict(_twist_descriptor(), format="control/velocity"))
    with pytest.raises(ValueError, match="twist_targets"):
        sink.reconfigure({**raw, "resource": "head"})
    cmd = message(clock, [0., .1], mode="twist")
    assert sink.submit({**cmd, "resource": "head"}).verdict is Verdict.REJECTED
    assert sink.submit({**cmd, "resource": "base"}).applied


def test_partial_twist_declarations_still_check_every_group():
    raw = _velocity_receiver("base", "base")
    del raw["groups"][1]["resource"]
    raw["groups"][1]["frame_id"] = "base_link"
    clock, apply = FakeClock(), Recorder()
    sink = make_sink(clock, apply, raw)
    cmd = message(clock, [0., .1], mode="twist")
    assert sink.submit({**cmd, "resource": "head"}).verdict is Verdict.REJECTED
    assert not apply.calls
    assert sink.submit({**cmd, "resource": "base"}).applied
    raw["groups"][1]["frame_id"] = "head_link"
    sink = make_sink(clock, apply, raw)
    for target in ("head", "base"):
        assert sink.submit({**cmd, "resource": target}).verdict is Verdict.REJECTED
    assert len(apply.calls) == 1


@pytest.mark.parametrize("target, other", [("base", "head"), ("head", "base")])
@pytest.mark.parametrize("key", ["frame", "frame_id"])
def test_twist_link_alone_or_with_other_tags_checks_the_target(target, other, key):
    clock, apply = FakeClock(), Recorder()
    sink = make_sink(clock, apply, _velocity_receiver(target, target))
    cmd = message(clock, [0., .1], mode="twist")
    for extra in ({}, {"resource": target}, {"frame": target+"_link", "frame_id": target+"_link"}):
        result = sink.submit({**cmd, **extra, key: other+"_link"})
        assert result.verdict is Verdict.REJECTED and key in result.reason
    assert not apply.calls and sink.stats()["holder"] is None
    for seq, link in enumerate((target+"_link", "body", "world", ""), 1):
        assert sink.submit({**cmd, "seq": seq, key: link}).applied
    assert len(apply.calls) == 4


@pytest.mark.parametrize("in_group", [False, True])
@pytest.mark.parametrize("key, value", [
    ("resource", "Base"), ("resource", "custom_motor"), ("resource", False),
    ("format", "control/vel"), ("format", ""), ("format", None),
    ("frame", "head_links"), ("frame_id", "robot/head_link"), ("frame", None),
])
def test_bad_twist_declaration_cannot_disable_a_known_target(in_group, key, value):
    raw = _velocity_receiver("head", "", frame="head_link")
    (raw["groups"][1] if in_group else raw)[key] = value
    with pytest.raises(DescriptorError, match=key):
        parse_descriptor(raw)


def test_twist_link_reconfigure_pins_target_while_allowing_redundant_tag_removal():
    clock, apply = FakeClock(), Recorder()
    raw = dict(_velocity_receiver("base", "", frame="base_link"), resource="base")
    sink = make_sink(clock, apply, raw)
    sink.reconfigure({**raw, "resource": ""})
    with pytest.raises(ValueError, match="twist_targets"):
        sink.reconfigure({**raw, "resource": "head"})
    assert sink.descriptor.resources == ("base",)
    cmd = message(clock, [0., .1], mode="twist")
    assert sink.submit({**cmd, "frame": "head_link"}).verdict is Verdict.REJECTED
    assert not apply.calls and sink.submit({**cmd, "frame": "base_link"}).applied
    only = dict(_twist_descriptor(), resource="base")
    sink = make_sink(clock, apply, only)
    with pytest.raises(ValueError, match="twist_targets"):
        sink.reconfigure({**only, "resource": ""})


def test_twist_legacy_frames_and_empty_resource_do_not_override_a_known_link():
    for frame in ("body", "world", ""):
        raw = dict(_velocity_receiver("head", None, frame=frame), resource="")
        clock, apply = FakeClock(), Recorder()
        sink = make_sink(clock, apply, raw)
        cmd = message(clock, [0., .1], mode="twist", frame=frame)
        assert sink.submit({**cmd, "frame_id": "base_link"}).verdict is Verdict.REJECTED
        assert not apply.calls and sink.submit(cmd).applied
        assert not parse_descriptor(_velocity_receiver(frame=frame)).twist_targets


def test_twist_driver_specific_resource_keeps_its_contract_except_for_velocity_conflicts():
    raw = dict(_velocity_receiver("arm", "arm", frame="tool_link"), format="control/arm")
    assert not parse_descriptor(raw).twist_targets
    for tags in ({"resource": "base"}, {"format": "control/head_velocity"}):
        with pytest.raises(DescriptorError, match="resource"):
            parse_descriptor({**raw, **tags})
    mixed = _velocity_receiver("base", "arm_l", frame="robot_link")
    assert not parse_descriptor(mixed).twist_targets


def test_bad_twist_target_also_rejected_for_a_direct_descriptor():
    from dataclasses import replace

    desc = parse_descriptor(_velocity_receiver("head", "head", frame="head_link"))
    with pytest.raises(DescriptorError, match="resource"):
        make_sink(FakeClock(), Recorder(), replace(desc, resource="Base"))
    with pytest.raises(DescriptorError, match="resource"):
        parse_descriptor(dict(_twist_descriptor(), resource=None))
