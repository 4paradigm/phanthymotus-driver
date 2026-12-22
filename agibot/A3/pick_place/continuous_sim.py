"""Offline continuous servo timing model. Does not create hardware publishers."""
from copy import deepcopy
import math


class OfflineContinuousServo:
    """Hold a checked latest target and advance a virtual 100 Hz plant.

    The caller supplies both the target and its source timestamps. Time comes
    from a monotonic virtual clock. No result from this class authorizes motion.
    """
    def __init__(self, model, checker, initial, clock, *, max_velocity=.10,
                 max_acceleration=.5, max_vision_age=.5, max_feedback_age=.2):
        model.validate(initial)
        if not (0 < max_velocity <= .2 and 0 < max_acceleration <= 1.):
            raise ValueError('invalid virtual motion bounds')
        self.model, self.checker, self.clock = model, checker, clock
        self.q = dict(initial)
        self.velocity = {name: 0. for name in initial}
        self.target = dict(initial)
        self.max_velocity, self.max_acceleration = max_velocity, max_acceleration
        self.max_vision_age, self.max_feedback_age = max_vision_age, max_feedback_age
        self.last_tick = clock()
        self.vision_stamp = None
        self.feedback_stamp = None
        self.state, self.code = 'ready', None
        self.frames = []

    def update_target(self, target, vision_stamp, feedback_stamp):
        if self.state in ('cancelled', 'fault'):
            return self.status()
        now = self.clock()
        if not 0 <= now - vision_stamp <= self.max_vision_age:
            return self._fault('VISION_STALE')
        if not 0 <= now - feedback_stamp <= self.max_feedback_age:
            return self._fault('JOINT_FEEDBACK_STALE')
        if self.vision_stamp is not None and vision_stamp <= self.vision_stamp:
            return self._fault('VISION_OUT_OF_ORDER')
        self.model.validate(target)
        if not self.checker.path(self.q, target)['clear']:
            return self._fault('COLLISION')
        if self.state == 'ready':
            self.last_tick = now
        self.target = dict(target)
        self.vision_stamp, self.feedback_stamp = vision_stamp, feedback_stamp
        self.state = 'running'
        return self.status()

    def update_feedback(self, feedback_stamp):
        if self.state in ('cancelled', 'fault'):
            return self.status()
        if not 0 <= self.clock() - feedback_stamp <= self.max_feedback_age:
            return self._fault('JOINT_FEEDBACK_STALE')
        if self.feedback_stamp is not None and feedback_stamp < self.feedback_stamp:
            return self._fault('JOINT_FEEDBACK_OUT_OF_ORDER')
        self.feedback_stamp = feedback_stamp
        return self.status()

    def tick(self):
        if self.state != 'running':
            return self.status()
        now = self.clock()
        dt = now - self.last_tick
        if not .009 <= dt <= .011:
            return self._fault('OUTPUT_DEADLINE_MISSED')
        if not 0 <= now - self.vision_stamp <= self.max_vision_age:
            return self._fault('VISION_STALE')
        if not 0 <= now - self.feedback_stamp <= self.max_feedback_age:
            return self._fault('JOINT_FEEDBACK_STALE')
        candidate, speeds = {}, {}
        for name in self.q:
            error = self.target[name] - self.q[name]
            desired = math.copysign(min(self.max_velocity, math.sqrt(2*self.max_acceleration*abs(error))), error) if error else 0.
            previous = self.velocity[name]
            speed = max(previous-self.max_acceleration*dt, min(previous+self.max_acceleration*dt, desired))
            step = speed*dt
            # Preserve acceleration bounds across target reversal or overshoot.
            candidate[name] = self.q[name] + step
            speeds[name] = speed
        # Mimic joints follow their source exactly.
        for name, (source, multiplier, offset) in self.model.mimics.items():
            candidate[name] = candidate[source]*multiplier+offset
            speeds[name] = speeds[source]*multiplier
        self.model.validate(candidate)
        if not self.checker.path(self.q, candidate)['clear']:
            return self._fault('COLLISION')
        self.q, self.velocity, self.last_tick = candidate, speeds, now
        self.frames.append({'time_s': now, 'q': dict(candidate)})
        return self.status()

    def cancel(self):
        self.state = 'cancelled'
        return self.status()

    def _fault(self, code):
        self.state, self.code = 'fault', code
        return self.status()

    def status(self):
        return {'ok': self.state != 'fault', 'state': self.state, 'code': self.code,
                'frames': len(self.frames), 'joint_state': deepcopy(self.q),
                'hardware_commands_sent': 0, 'physical_stop_confirmed': None,
                'verification_level': 'offline_virtual_timing_only'}
