"""Pure analysis of the two streams. No ROS/DDS imports and no actuator calls."""
from __future__ import annotations
from dataclasses import dataclass
from math import degrees, isfinite, radians

MAX_AGE = 0.150             # existing freshness limit, seconds
STILL = 0.15                # existing entry limit, rad/s
NOMINAL = 0.010             # 100 Hz nominal
ALIGN = STILL * NOMINAL     # existing handover offset budget only, radians
UPPER = range(12, 31)
# While there is no publisher, these six axes can settle toward neutral on retarget start.
# The measured pause before the final elbow correction lasted ~0.37 s.
QUIET = 0.50
SWITCH_AXES = frozenset(f"{j}_{s}" for j in ("shoulderPitch", "shoulderRoll", "elbow")
                        for s in ("Left", "Right"))
SWITCH_SPEED = 0.5  # project upper-body speed cap, NOT a manufacturer's speed rating
NEUTRAL = radians(1.)  # expanded acceptance around zero, observed max residual 0.534 deg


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
    """Keep the pre-session anchor immutable. A candidate is NEVER publish permission."""
    def __init__(self, anchor, start, names):
        check_pair(anchor)
        self.anchor = self.prev = anchor
        self.names = names
        self.arms = {i for i in UPPER if names[i] in SWITCH_AXES}
        self.locked = None
        self.start = start
        self.failure = None
        self.quiet_since = None
        self.window = []
        self.first_displaced = None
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
            for i in UPPER:
                key = tag + '.' + self.names[i]
                origin = base['q'][i]
                if i in self.arms and self.locked is not None:
                    frozen = self.locked.cmd if tag == 'LowCmd' else self.locked.state
                    origin = frozen['q'][i]
                position = data['q'][i]
                change = position - origin
                # Do not absorb arbitrary displacement, even if it eventually stops.
                toward_zero = (i in switching and
                               min(origin, 0.) - ALIGN <= position <= max(origin, 0.) + ALIGN)
                step = data['q'][i] - prev['q'][i]
                steps.append(abs(step))
                if abs(change) > ALIGN and not (neutral and toward_zero):
                    offsets[key] = degrees(change)
                if dt > 0:
                    speed = step / dt
                    fastest = max(fastest, abs(speed))
                    if abs(speed) > STILL:
                        if toward_zero and origin * speed < 0 and abs(speed) <= SWITCH_SPEED:
                            moving[key] = speed
                        else:
                            rates[key] = degrees(speed)
        for i, dq in enumerate(pair.state.get('dq', ())):
            if not isfinite(dq):
                raise ValueError(f"{self.names[i]} invalid dq")
            if abs(dq) > STILL:
                key = 'dq.' + self.names[i]
                if (i in switching and abs(dq) <= SWITCH_SPEED
                        and dq * self.anchor.state["q"][i] < 0):
                    moving[key] = dq
                else:
                    rates[key] = degrees(dq)
        if rates and self.failure is None:
            self.failure = dict(rates)
        if offsets and self.first_displaced is None:
            self.first_displaced = dict(offsets)
        # A new pair must actually have been received on both streams. Duplicates
        # cannot count toward the stability interval. Use both source clocks.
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
            # Reject a slow sweep from one edge of the budget to the other.
            if any(max(col)-min(col)>ALIGN for field in ('state','cmd')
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
        else:
            stage='candidate'
        self.prev = pair
        self.last = dict(stage=stage, elapsed_ms=round(elapsed*1000,3),
                         delta_ms=gaps, fastest_deg_s=degrees(fastest), moving_rad_s=moving,
                         peak_step_deg=degrees(max(steps)), offset_deg=offsets,
                         fast_deg_s=rates, speed_limit_deg_s=degrees(STILL),
                         align_limit_deg=degrees(ALIGN), quiet_required_ms=QUIET*1000,
                         neutral_arms=neutral)
        return self.last
