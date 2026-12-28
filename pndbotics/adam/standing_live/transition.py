"""Pure analysis of the two streams. No ROS/DDS imports and no actuator calls."""
from __future__ import annotations
from dataclasses import dataclass
from math import degrees, isfinite, radians

MAX_AGE = 0.150             # existing freshness limit, seconds
STILL = 0.15                # quiet-window speed limit, rad/s
NOMINAL = 0.010             # 100 Hz nominal
QUIET = 0.50                # required continuous quiet window, seconds
UPPER = range(12, 31)
# While there is no publisher, these six axes can settle toward neutral on retarget start.
SWITCH_AXES = frozenset(f"{j}_{s}" for j in ("shoulderPitch", "shoulderRoll", "elbow")
                        for s in ("Left", "Right"))
# Single-sample danger cap. The old 0.5 rad/s (project upper-body cap) was only
# 0.6% below a measured 0.503 rad/s ankle correction during a post-capture
# vendor adjustment, aborting a session that was otherwise settled. Use
# 1.0 rad/s (~57 deg/s, about 2x the largest measured adjustment peak) for the
# hard ceiling; a sustained burst is separately bounded by MOTION_LIMIT below.
SWITCH_SPEED = 1.0  # single-sample danger cap, NOT a manufacturer's speed rating
# Acceptance band around the shoulder/elbow neutral position. Observed residual
# was 0.534 deg; the field request raises this settle angle threshold by 10 deg.
NEUTRAL = radians(1. + 10.)
# A transient vendor adjustment may exceed STILL. The longest measured settle
# burst was 457 ms; continuous over-STILL motion longer than 1 s is persistent.
MOTION_LIMIT = 1.0
# One control tick at the still speed: 0.15 rad/s * 10 ms = 0.08594 deg.
# WINDOW_DRIFT is the quiet-window internal spread budget only (max-min of
# each upper-body axis inside the 0.5 s window). It restores the original
# STILL * NOMINAL value so a slow continuous drift (e.g. 4 deg/s neck motion)
# can never be mistaken for a still window.
WINDOW_DRIFT = STILL * NOMINAL
# Handover/post-capture pose bias tolerance. Per the field request, the
# protective settle angle threshold is raised by 10 deg (effective
# 10.08594 deg). It is used for the change from the captured/locked pose and
# is NOT a cumulative bound against the pre-session anchor during the switch.
ALIGN = WINDOW_DRIFT + radians(10.0)


@dataclass(frozen=True)
class Pair:
    state: dict
    cmd: dict

    def streams(self):
        return (("encoder", self.state), ("LowCmd", self.cmd))


def crossing(history, start):
    """Use arrival time, not the time at which the journal reader woke up."""
    before = [i for i, p in enumerate(history)
              if max(p.state['received'], p.cmd['received']) < start]
    if not before:
        raise ValueError("缺少接入前的原始姿态")
    i = before[-1]
    if any(not 0 <= start-s['received'] <= MAX_AGE for _,s in history[i].streams()):
        raise ValueError("接入前参考已过期")
    return history[i], list(history)[i+1:]


def check_pair(pair):
    for kind, d in pair.streams():
        if not (len(d['q']) == 31 and all(map(isfinite, d['q'])) and
                isinstance(d['source_ns'],int) and d['source_ns'] > 0 and
                isfinite(d['received'])):
            raise ValueError('invalid ' + kind)


class Transition:
    """Keep the pre-session anchor immutable. A candidate is NEVER publish permission.

    During the vendor's retarget switch the shared posture is allowed to move
    (shoulders/elbows to neutral, plus waist/leg adjustments). Those movements
    are not compared with the pre-session anchor. A sample is quiet when every
    measured and commanded axis is at or below STILL; a quiet window must last
    QUIET seconds and its internal spread must stay inside WINDOW_DRIFT
    (STILL * NOMINAL = 0.08594 deg). A single transient over STILL only
    restarts that window. Only a speed above SWITCH_SPEED (dangerous) or a
    continuous over-STILL burst longer than MOTION_LIMIT (persistent) latches
    self.failure. After lock the captured posture is the drift reference for
    all upper-body axes, with the wider ALIGN (10.08594 deg) pose bias budget.
    """

    def __init__(self, anchor, start, names):
        check_pair(anchor)
        self.anchor = self.prev = anchor
        self.names = names
        self.arms = {i for i in UPPER if names[i] in SWITCH_AXES}
        self.locked = None
        self.start = start
        self.failure = None
        self.failure_kind = None
        self.motion_since = None
        self.quiet_since = None
        self.window = []
        self.last = None

    def lock(self):
        """Freeze the observed posture once, before the follow action."""
        if self.locked is not None or not self.last or self.last["stage"] != "candidate":
            raise ValueError("没有可锁定的稳定姿态")
        self.locked = self.prev

    def observe(self, pair):
        check_pair(pair)
        # Once locked, there is no second capture in this session.
        switching = self.arms if self.locked is None else set()
        neutral = len(switching) == len(SWITCH_AXES) and all(
            abs(data['q'][i]) <= NEUTRAL
            for _, data in pair.streams() for i in switching)
        moving = {}
        fastest = 0.
        steps = []
        rates = {}
        offsets = {}
        gaps = {}
        for (tag, data), (_, prev), (_, base) in zip(
                pair.streams(), self.prev.streams(), self.anchor.streams()):
            if data['source'] != base['source']:
                raise ValueError(tag + ' writer changed')
            dt = (data['source_ns'] - prev['source_ns']) / 1e9
            if dt < 0 or data['received'] < prev['received'] or dt > MAX_AGE:
                raise ValueError(f'{tag} source interval {dt:.6f}s outside 0..{MAX_AGE}s')
            if dt == 0 and data['q'] != prev['q']:
                raise ValueError(tag + ' inconsistent duplicate timestamp')
            gaps[tag] = round(dt*1000, 6)
            frozen = None
            if self.locked is not None:
                frozen = self.locked.cmd if tag == 'LowCmd' else self.locked.state
            for i in UPPER:
                key = tag + '.' + self.names[i]
                position = data['q'][i]
                step = position - prev['q'][i]
                steps.append(abs(step))
                # The pre-session anchor is only a starting reference. While the
                # vendor switches, its autonomous adjustment is allowed; once the
                # posture is captured, drift from that capture is the handover
                # budget (all upper-body axes, not only the arms).
                if frozen is not None:
                    change = position - frozen['q'][i]
                    if abs(change) > ALIGN:
                        offsets[key] = degrees(change)
                if dt > 0:
                    speed = step / dt
                    fastest = max(fastest, abs(speed))
                    if abs(speed) > STILL:
                        if abs(speed) <= SWITCH_SPEED:
                            moving[key] = speed
                        else:
                            rates[key] = degrees(speed)
        for i, dq in enumerate(pair.state.get('dq', ())):
            if not isfinite(dq):
                raise ValueError(f"{self.names[i]} invalid dq")
            if abs(dq) > STILL:
                key = 'dq.' + self.names[i]
                if abs(dq) <= SWITCH_SPEED:
                    moving[key] = dq
                else:
                    rates[key] = degrees(dq)
        stamp = pair.state['source_ns'] / 1e9
        if rates and self.failure is None:
            self.failure = dict(rates)
            self.failure_kind = 'speed'
        # Only a continuous over-STILL burst counts as persistent. A brief
        # over-limit sample is a recoverable adjustment: it clears the quiet
        # window but is not latched into self.failure.
        if moving or rates:
            if self.motion_since is None:
                self.motion_since = stamp
            elif (self.failure is None and self.motion_since is not None
                    and stamp - self.motion_since > MOTION_LIMIT):
                self.failure = {k: round(degrees(v), 3) for k, v in moving.items()}
                if not self.failure:
                    self.failure = dict(rates)
                self.failure_kind = 'persistent'
        else:
            self.motion_since = None
        # A new pair must actually have been received on both streams. Duplicates
        # cannot count toward the stability interval.
        if offsets or moving or self.failure:
            self.window.clear()
            self.quiet_since = None
        elif all(s['received'] >= self.start and s['source_ns'] > b['source_ns']
                 for (_,s),(_,b) in zip(pair.streams(), self.anchor.streams())):
            if self.quiet_since is None:
                self.quiet_since = pair
            self.window.append(pair)
            while len(self.window)>1 and all(
                    a['source_ns']-b['source_ns'] >= int(QUIET*1e9)
                    for (_,a),(_,b) in zip(pair.streams(), self.window[1].streams())):
                self.window.pop(0)
            # A slow sweep inside the quiet window is NOT still: use the
            # original one-tick drift budget (0.08594 deg), not the wider
            # post-capture pose bias tolerance.
            if any(max(col)-min(col)>WINDOW_DRIFT for field in ('state','cmd')
                   for col in zip(*(getattr(p,field)['q'][12:] for p in self.window))):
                self.quiet_since = pair
                self.window = [pair]
        elapsed = 0.
        if self.quiet_since:
            elapsed = min((s['source_ns']-b['source_ns'])/1e9
                          for (_,s),(_,b) in zip(pair.streams(),self.quiet_since.streams()))
        if self.failure:
            stage='blocked_rate'
        elif offsets:
            stage='wait_offset'
        elif moving:
            stage='wait_motion'
        elif elapsed < QUIET:
            stage='wait_window'
        elif self.locked is None and not neutral:
            stage='wait_neutral'
        else:
            stage='candidate'
        self.prev = pair
        self.last = dict(stage=stage, elapsed_ms=round(elapsed*1000,3),
                         delta_ms=gaps, fastest_deg_s=degrees(fastest), moving_rad_s=moving,
                         peak_step_deg=degrees(max(steps)), offset_deg=offsets,
                         fast_deg_s=rates, speed_limit_deg_s=degrees(STILL),
                         align_limit_deg=degrees(ALIGN),
                         window_drift_limit_deg=degrees(WINDOW_DRIFT),
                         quiet_required_ms=QUIET*1000,
                         neutral_arms=neutral, locked=self.locked is not None,
                         motion_limit_ms=MOTION_LIMIT*1000,
                         failure_kind=self.failure_kind)
        return self.last
