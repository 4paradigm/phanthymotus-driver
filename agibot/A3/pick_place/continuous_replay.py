"""Offline visual-servo to 100 Hz virtual execution integration."""
from .continuous_sim import OfflineContinuousServo
from .visual_servo import VisualServo


class ContinuousVisionReplay:
    def __init__(self, model, checker, initial, clock):
        self.clock = clock
        self.planner = VisualServo(model, checker, initial, clock)
        self.executor = OfflineContinuousServo(model, checker, initial, clock)
        self.last_detection = None
        self.detection_count = 0
        self.closed = False

    def observe(self, feedback):
        if self.closed or self.executor.state in ('fault', 'cancelled'):
            return self.status()
        if self.executor.state == 'running' and self.clock() - self.executor.last_tick > .011:
            self.executor._fault('OUTPUT_DEADLINE_MISSED')
            return self.status()
        if not feedback or not feedback.get('ok'):
            self.last_detection = None
            self.executor._fault('TARGET_LOST')
            return self.status()
        self.planner.q = dict(self.executor.q)
        # Convergence is a hold during an ongoing observation stream.
        if self.planner.state == 'converged':
            self.planner.state = 'tracking'
        before = len(self.planner.trace)
        try:
            result = self.planner.step(feedback)
        except (KeyError, TypeError, ValueError):
            self.executor._fault('INVALID_OBSERVATION')
            return self.status()
        if not result['ok']:
            self.executor._fault(result['code'])
            return self.status()
        if len(self.planner.trace) == before:
            return self.status()
        target = self.planner.q
        now = self.clock()
        result = self.executor.update_target(target, feedback['image_stamp'], now)
        if result['ok']:
            self.last_detection = feedback['image_stamp']
            self.detection_count += 1
        return self.status()

    def tick(self):
        if not self.closed and self.executor.state == 'running':
            # The virtual plant produces immediate, timestamped loopback feedback.
            self.executor.update_feedback(self.clock())
            self.executor.tick()
        return self.status()

    def cancel(self):
        self.closed = True
        self.planner.cancel()
        self.executor.cancel()
        return self.status()

    def status(self):
        return {**self.executor.status(), 'visual_updates': self.detection_count,
                'last_image_stamp': self.last_detection,
                'scope': 'offline_visual_to_virtual_100hz'}
