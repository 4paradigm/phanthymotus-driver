"""Time-parametrized Adam arm paths. All interpolation lives in the LowCmd worker."""
import math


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
