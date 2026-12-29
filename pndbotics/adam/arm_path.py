"""Time-parametrized Adam arm paths. All interpolation lives in the LowCmd worker."""
import math
import hashlib
import json


class ArmPath:
    """One supervised batch. Accessed only while holding the controller lock."""

    MAX_POINTS = 10
    LEASE_S = .6
    _ANGLE_EPS = 1.e-12  # Radian subtraction at the inclusive boundary.

    def __init__(self, token, first, names, indices, start, actual, goals, seconds,
                 speed, tol, response, margin, period=.02):
        self.token = token
        self.first = first
        self.names = names
        self.ids = indices
        self.nodes = [tuple(start)] + goals
        self.margin = margin
        self.tol = tol
        self.response = response
        self.origin = tuple(actual)
        self.events = []
        self.reason = None
        self.until = None
        self.connected = False
        self.pause_at = None
        self.observed = self.motion_requested = False
        self.streak = [0] * len(names)
        self.previous = (tuple(start), self.origin)
        # Uniform shape-preserving Hermite interpolation. Harmonic tangents
        # vanish at each reversal. Both ends of the batch have zero velocity.
        delta = [tuple(y-x for x, y in zip(a, b))
                 for a, b in zip(self.nodes, self.nodes[1:])]
        zero = (0.,) * len(names)
        self.tangents = [zero]
        for left, right in zip(delta, delta[1:]):
            self.tangents.append(tuple(2*x*y/(x+y) if x*y > 0 else 0.
                                       for x, y in zip(left, right)))
        self.tangents.append(zero)
        # In Bezier form the three derivative controls are m0, 3*d-m0-m1,
        # m1. Their magnitudes are bounded by 3*abs(d).
        peak = max(abs(d) for step in delta for d in step)
        # At most one waypoint per control tick. A large displacement
        # lengthens the interpolation instead of causing a setpoint jump.
        self.dt = max(seconds, 3 * peak / speed, period)
        self.duration = self.dt * len(goals)

    @property
    def done(self):
        return (self.reason is not None or len(self.events) == len(self.nodes)-1
                or self.pause_at == len(self.events))

    def pulse(self, now, pause):
        if self.done:
            return
        if now >= self.until:
            self.reason = {'code': 'LINK_LOST'}
        else:
            self.connected = True
            self.until = now + self.LEASE_S
            if pause and self.pause_at is None:
                self.pause_at = len(self.events) + 1

    def sample(self, elapsed, now, measured):
        """Hit each waypoint exactly once even on a delayed timer."""
        if not self.done and now >= self.until:
            self.reason = {'code': 'LINK_LOST'}
        if self.done or not self.connected:
            return None
        return self._propose(elapsed, now, measured)

    def _propose(self, elapsed, now, measured):
        k = len(self.events)
        boundary = (k+1) * self.dt
        hit = elapsed >= boundary - 1e-10
        if hit:
            elapsed, values = boundary, self.nodes[k+1]
        else:
            u = max(0., min(1., (elapsed-k*self.dt)/self.dt))
            w = u*u*(3-2*u)
            values = tuple(a + w*(b-a) + u*(1-u)*((1-u)*m-u*n)
                           for a,b,m,n in zip(self.nodes[k], self.nodes[k+1],
                                              self.tangents[k], self.tangents[k+1]))
        return self._guard(elapsed, values, hit, measured)

    def _guard(self, elapsed, values, hit, measured):
        for name, i, value in zip(self.names, self.ids, values):
            if abs(value-measured[i]) + self._ANGLE_EPS >= self.margin:
                self.reason = dict(code='PATH_LAG', joint=name,
                                   limit_deg=round(math.degrees(self.margin), 5),
                                   measured_deg=round(math.degrees(measured[i]), 5),
                                   proposed_deg=round(math.degrees(value), 5),
                                   error_deg=round(math.degrees(abs(value-measured[i])), 5))
                return None
        return elapsed, values, hit

    def crossed(self, measured, tick, elapsed):
        """Record a successful write separately from physical arrival."""
        k = len(self.events)
        target = self.nodes[k+1]
        pos = tuple(measured[i] for i in self.ids)
        prev, old = self.previous
        self.previous = target, pos
        missing = []
        for j, (name, q, x) in enumerate(zip(self.names, target, pos)):
            requested, travel = q-prev[j], x-old[j]
            err = q-x
            if (abs(q-self.nodes[0][j]) >= self.response
                    and abs(q-self.origin[j]) >= self.response):
                self.motion_requested = True
                if (x-self.origin[j])*math.copysign(1., q-self.origin[j]) >= self.response:
                    self.observed = True
            # One noisy point or a small, constant offset doesn't stop the path.
            # Detect two consecutive *worsening* misses on the same moving axis.
            lagging = (abs(err) > self.tol and abs(err) > abs(prev[j]-old[j])
                       and requested*err > 0 and abs(requested) >= self.response
                       and travel*math.copysign(1., requested) < self.response)
            self.streak[j] = self.streak[j] + 1 if lagging else 0
            if self.streak[j] == 2:
                missing.append(name)
        def degrees(row):
            return [round(math.degrees(v), 5) for v in row]
        self.events.append(dict(row=self.first+k, tick=tick, seconds=round(elapsed, 5),
                                commanded_deg=degrees(target), measured_deg=degrees(pos),
                                error_deg=degrees(abs(a-b) for a,b in zip(target, pos))))
        if missing:
            # Diagnostic at the start of each streak. This is independent
            # of PATH_LAG, the whole-body tracking fault and end review.
            self.events[-1]['warning'] = dict(code='NO_FOLLOW', joints=missing)

    def report(self):
        count = len(self.events)
        return {'first': self.first, 'count': len(self.nodes)-1, 'written': count,
                'seconds_per_point': self.dt, 'names': list(self.names),
                'events': list(self.events), 'pause_at': self.pause_at, 'reason': self.reason,
                'motion_observed': self.observed, 'motion_requested': self.motion_requested}


# Generic 14-axis replay: same joint set as DualStopPath (both arms) but no
# digest lock, no rest-point stillness and no hand cues. The batch interpolates
# through the plain ArmPath path, so arbitrary sim-exported arm waypoints replay.
GENERIC_DUAL_PROFILE = "dual_air_generic"


class DualStopPath(ArmPath):
    """Supervised two-arm batch. Each node is a rest point, not a fly-through."""
    PROFILE = "dual_air_v2"
    CUES = {3: "open_palm", 4: "fist", 6: "open_palm"}
    # Bounds for this recording only. Angles cannot establish physical clearance.
    START = {
        'left_shoulder_pitch': -4.731,
        'left_shoulder_roll': 5.018,
        'left_shoulder_yaw': 1.1865,
        'left_elbow': -9.708,
        'left_wrist_yaw': -0.341,
        'left_wrist_pitch': -0.125,
        'left_wrist_roll': -0.0385,
        'right_shoulder_pitch': -1.327,
        'right_shoulder_roll': -4.735,
        'right_shoulder_yaw': -0.072,
        'right_elbow': -9.042,
        'right_wrist_yaw': 0.025,
        'right_wrist_pitch': 0.091,
        'right_wrist_roll': -0.008,
    }
    DIGEST = "ea4c36f92906c2e253a8551c67322bf9fa3ab5b97a0ecc066810fb812e0ec033"

    @classmethod
    def validate(cls, points, first, seconds):
        blob = json.dumps(points, sort_keys=True, allow_nan=False, separators=(",", ":")).encode()
        if (first != 1 or seconds != 3 or len(points) != 9
                or hashlib.sha256(blob).hexdigest() != cls.DIGEST):
            raise ValueError("Only the reviewed nine-point dual-arm recording is supported")

    @classmethod
    def start_matches(cls, names, measured, active, goal):
        actual = dict(zip(names, (math.degrees(x) for x in measured)))
        # The separated-roll precondition is geometric (the recording opens
        # with both shoulders out). The remaining joints only need to be in
        # the same neighbourhood, not at the exact recording pose.
        limit = cls.END_LIMIT_DEG if active else 20.0
        anchor = dict(zip(names, (math.degrees(x) for x in goal))) if active else cls.START
        return (actual["left_shoulder_roll"] >= 3.5 and actual["right_shoulder_roll"] <= -3.5
                and all(abs(v - anchor[k]) <= limit for k, v in actual.items()))

    # Each nine-step rest point only needs to be reached to within a few tens
    # of degrees for an empty-air replay; residual below this is normal.
    END_LIMIT_DEG = 20.0
    WAIT_S = 5.0

    def __init__(self, *args, requested, speed_limit, easing, peak_rate, **kwargs):
        super().__init__(*args, **kwargs)
        self.ease = easing
        self.spans = [max(requested, peak_rate * max(abs(y-x) for x,y in zip(a,b)) / speed_limit)
                      for a,b in zip(self.nodes,self.nodes[1:])]
        self.duration = sum(self.spans)
        self.dt = None  # variable, exposed as spans_s in report
        self.waiting = self.since = self.last_sample = None
        self._departure = self.origin
        self.bounds = {}
        self.can_leave = False

        self.hand_closed = False
        self.hand = None
        self.hand_done = []
        self.hand_target = self.right = None
        self.last_offset = None
        self._gap = 0.

    def pulse(self, now, pause):
        if pause and not self.done and self.waiting is not None:
            self.reason = dict(code="USER_PAUSE", row=len(self.events))
            return
        super().pulse(now, pause)

    def crossed(self, measured, tick, elapsed):
        super().crossed(measured, tick, elapsed)
        if not self.done:
            self.waiting = -1.0
            self.since = self.last_sample = self.last_offset = None
            self.can_leave = False

    def fresh_rest(self, now):
        return (not self.done and self.waiting is not None and self.can_leave
                and now - self.last_sample <= self._gap)

    def cue_due(self, now):
        k = len(self.events)
        return (self.fresh_rest(now) and k in self.CUES and k not in self.hand_done
                and not self.hand and self.pause_at is None)

    def observe(self, controller, now):
        # New valid LowState, under the controller lock. No I/O on this thread.
        if self.waiting is None or self.done:
            return
        q, dq = controller._current_q, controller._current_dq
        self.can_leave = False
        self._gap = controller._PLATEAU_GAP
        if self.last_sample is None or now-self.last_sample > self._gap:
            self.since = None
        self.last_sample = now
        if any(abs(dq[i]) > controller._PLATEAU_SPEED for i in self.ids):
            self.since = None
            return
        if self.since is not None:
            for i, bounds in self.bounds.items():
                bounds[0] = min(bounds[0], q[i])
                bounds[1] = max(bounds[1], q[i])
                if bounds[1] - bounds[0] > controller._PLATEAU_SPAN:
                    self.since = None
                    break
        if self.since is None:
            self.since = now
            self.bounds = {i:[q[i],q[i]] for i in self.ids}
        if now-self.since < controller._PLATEAU_S:
            return
        k = len(self.events)
        before = self._departure
        self.last_offset = None
        for j,(name,i) in enumerate(zip(self.names, self.ids)):
            err = self.nodes[k][j] - q[i]
            delta = self.nodes[k][j] - before[j]
            if (abs(delta) > math.radians(self.END_LIMIT_DEG)
                    and (q[i]-before[j])*math.copysign(1.,delta) < self.response):
                self.reason = dict(code="NO_RESPONSE",joint=name,row=k)
                return
            if abs(err) > math.radians(self.END_LIMIT_DEG) + self._ANGLE_EPS:
                self.last_offset = dict(code="ENDPOINT_OFFSET", joint=name, row=k,
                                        error_deg=round(math.degrees(abs(err)),5))
        self.can_leave = self.last_offset is None

    def require_still(self, controller):
        block = controller._measurement_error()
        if block is not None:
            self.reason = dict(code="ENDPOINT_CHECK", row=len(self.events), detail=block)
            return False
        return True

    def _propose(self, elapsed, now, measured):
        k = len(self.events)
        if self.waiting is not None:
            if self.waiting < 0.:
                self.waiting = float(now)
            if now-self.waiting >= self.WAIT_S:
                self.reason = self.last_offset or dict(
                    code="HAND_TIMEOUT" if self.hand else "ENDPOINT_NOT_STABLE", row=k)
                return None
            if not self.fresh_rest(now) or k in self.CUES and k not in self.hand_done:
                return None
            self.events[-1]["settled_sample_deg"] = [
                round(math.degrees(measured[i]),5) for i in self.ids]
            self._departure = tuple(measured[i] for i in self.ids)
            self.waiting = None
        begin = sum(self.spans[:k])
        end = begin + self.spans[k]
        hit = elapsed >= end - 1.e-10
        if hit:
            elapsed, values = end, self.nodes[k+1]
        else:
            w = self.ease((elapsed-begin)/self.spans[k])
            values = tuple(x+(y-x)*w for x,y in zip(self.nodes[k],self.nodes[k+1]))
        return self._guard(elapsed,values,hit,measured)

    def report(self):
        return dict(super().report(), profile=self.PROFILE, spans_s=self.spans,
                    waiting_at=len(self.events) if self.waiting is not None else None,
                    hand_active=self.hand["row"] if self.hand else None,
                    hand_done=list(self.hand_done), offset_wait=self.last_offset,
                    endpoint_limit_deg=self.END_LIMIT_DEG)
