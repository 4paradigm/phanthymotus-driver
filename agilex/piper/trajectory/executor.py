"""Supervised trajectory execution over the existing PiPER runtime."""
import math
import threading
import time
from uuid import uuid4

from . import arm, collision, servo_adapter as servo

NAME = 'piper_trajectory'


def target_binding(config):
    """Read explicit arm identity; retain compatibility with right-arm profiles."""
    side = config.get('target_arm','right')
    if side not in ('left','right'):
        raise ValueError('invalid_target_arm')
    if 'target_can_interface' in config:
        return side,config['target_can_interface']
    return side,config.get('right_can_interface','') if side=='right' else ''


def capsule_boxes(q):
    """Axis-aligned envelopes of the sampled capsules, including margin."""
    for name,a,b,radius in collision.bodies(arm.fk(q),'arm'):
        pad = radius + collision.MARGIN
        yield name, [min(x,y)-pad for x,y in zip(a,b)], [max(x,y)+pad for x,y in zip(a,b)]


def sampled_envelope(frames):
    """Diagnostic envelope of all sampled poses, in the robot base frame."""
    lo,hi = [math.inf]*3,[-math.inf]*3
    moving_lo,moving_hi = lo.copy(),hi.copy()
    for q in frames:
        for name,a,b in capsule_boxes(q):
            lo = [min(x,y) for x,y in zip(lo,a)]
            hi = [max(x,y) for x,y in zip(hi,b)]
            if name != 'arm base':
                moving_lo = [min(x,y) for x,y in zip(moving_lo,a)]
                moving_hi = [max(x,y) for x,y in zip(moving_hi,b)]
    return dict(all_links_mm=[lo,hi],moving_links_mm=[moving_lo,moving_hi])


class Workcell:
    """Conservative keep-in box and surveyed keep-out boxes, in base-frame mm.

    The operator must include the parked arm, tool, cables and fixtures in the
    surveyed exclusions. This model cannot detect moving objects or people.
    """
    def __init__(self, config):
        self.workspace = self.box(config.get('workspace_mm'))
        obstacles = config.get('obstacles_mm')
        if not isinstance(obstacles, list):
            raise ValueError('workcell_unconfigured')
        self.obstacles = [self.box(box) for box in obstacles]
        self.table_z = config.get('table_z_mm')
        if 'table_z_mm' in config and self.table_z is None:
            raise ValueError('table_height_unconfigured')
        if self.table_z is not None and (type(self.table_z) not in (int,float)
                                         or not math.isfinite(self.table_z)):
            raise ValueError('invalid_table_height')

    @staticmethod
    def box(value):
        if not isinstance(value, list) or len(value) != 2:
            raise ValueError('workcell_unconfigured')
        for corner in value:
            if not isinstance(corner, list) or len(corner) != 3 or not all(
                    type(v) in (int, float) and math.isfinite(v) for v in corner):
                raise ValueError('invalid_workcell_box')
        if any(a >= b for a, b in zip(*value)):
            raise ValueError('invalid_workcell_box')
        return value

    def check(self, q):
        bodies = collision.bodies(arm.fk(q), 'arm')
        if collision.nearest((bodies[i], bodies[j]) for i,j in collision.SELF)['blocked']:
            raise ValueError('self_collision')
        lo, hi = self.workspace
        for name,lower,upper in capsule_boxes(q):
            if any(x < l or y > h for x,y,l,h in zip(lower,upper,lo,hi)):
                raise ValueError('workspace_limit')
            # The fixed mounting base is allowed to contact the support surface.
            # All moving link capsules must remain above that surface.
            if self.table_z is not None and name != 'arm base' and lower[2] <= self.table_z:
                raise ValueError('table_collision')
            for l,h in self.obstacles:
                if all(x<=v and y>=u for x,y,u,v in zip(lower,upper,l,h)):
                    raise ValueError('workcell_obstacle')


class Executor:
    """A single owned operation. Cancellation never queues or resumes frames."""
    def __init__(self, runtime, config, planner, validator):
        self.runtime = runtime
        self.config = config
        self.planner = planner
        self.validator = validator
        self.lock = threading.Lock()
        self.cancel = threading.Event()
        self.task = dict(state='idle', frames_sent=0, executed=False)

    def status(self):
        with self.lock:
            return dict(self.task)

    def readiness(self, snapshot):
        """Report all current blockers without connecting or submitting commands."""
        blockers = []
        violations = []
        if self.config.get('execution_enabled') is not True:
            blockers.append('trajectory_execution_disabled')
        if snapshot.get('motion_enabled') is not True:
            blockers.append('driver_motion_disabled')
        guard = None
        try:
            guard = Workcell(self.config)
        except ValueError as exc:
            blockers.append(str(exc))
        try:
            _,binding = target_binding(self.config)
            q,bounds = self.validator(snapshot,binding)
            for i,(value,(low,high),(model_low,model_high,_)) in enumerate(
                    zip(map(math.degrees,q),bounds,arm.LIMITS),1):
                low = max(low, math.degrees(model_low))
                high = min(high, math.degrees(model_high))
                if not low<=value<=high:
                    violations.append(dict(joint=i,actual_deg=value,limits_deg=[low,high]))
            if violations:
                blockers.append('joint_limit')
            if guard is not None:
                guard.check(q)
        except (ValueError, TypeError, AttributeError) as exc:
            blockers.append(str(exc))
        if snapshot.get('connected') is True and snapshot.get('fresh') is True:
            mode = snapshot.get('control_mode')
            if not isinstance(mode, str) or not mode.startswith('CAN_CTRL'):
                blockers.append('controller_not_in_can_mode')
            enabled = snapshot.get('enabled')
            if not isinstance(enabled, (list,tuple)) or len(enabled) != 6 or not all(x is True for x in enabled):
                blockers.append('motors_not_ready')
            faults = snapshot.get('faults') or {}
            if not isinstance(faults, dict) or not str(faults.get('teach_status','')).startswith(
                    ('DISABLED','STOP_RECORDING','TERMINATE_EXECUTION')):
                blockers.append('teaching_state_not_ready')
        return {'execution_ready': not blockers, 'execution_blockers': blockers,
                'joint_limit_violations': violations}

    def check_path(self, frames):
        """Validate resampled targets using the configured static workcell."""
        guard = Workcell(self.config)
        for target in frames:
            guard.check(target)

    def deadline_ms(self):
        seconds = self.config.get('execution_deadline_s')
        if seconds is None:
            return None
        if type(seconds) is not int or seconds <= 0:
            raise ValueError('invalid_execution_deadline')
        return seconds * 1000

    def check_deadline(self, duration_ms):
        limit = self.deadline_ms()
        if limit is not None and duration_ms > limit:
            raise ValueError('execution_deadline_exceeded')

    def update(self, **fields):
        with self.lock:
            self.task.update(fields)

    def stop(self):
        with self.lock:
            if self.task['state'] in ('planning','running'):
                self.cancel.set()
            return dict(self.task, cancellation_requested=self.cancel.is_set())

    def launch(self, params, accepted_ms, confirm):
        if self.config.get('execution_enabled') is not True:
            raise ValueError('trajectory_execution_disabled')
        if confirm is not True or type(accepted_ms) is not int or accepted_ms <= 0:
            raise ValueError('motion_confirmation_and_duration_required')
        self.check_deadline(accepted_ms)
        self.runtime.require_motion_permission()
        guard = Workcell(self.config)
        with self.lock:
            if self.task['state'] in ('planning','running'):
                raise ValueError('trajectory_busy')
            self.cancel = threading.Event()
            self.task = dict(state='planning', task_id=uuid4().hex, frames_sent=0,
                             executed=False, motion_output=False)
            threading.Thread(target=self.worker, args=(params,accepted_ms,guard), daemon=True).start()
            return dict(self.task)

    def worker(self, params, accepted_ms, guard):
        from agilex.piper.intent_motion import checked_state
        from agilex.piper.user_motion import send_target, require_controller_idle, failure_feedback

        runtime = self.runtime
        attempted = False
        driver = None
        def permission():
            if self.cancel.is_set() or runtime.cancel.is_set():
                raise RuntimeError('trajectory_cancelled')
            runtime.require_motion_permission()

        def observe():
            permission()
            state = checked_state(driver,ready=True)
            if not 0 <= time.time()-state.feedback_time < .1:
                raise RuntimeError('trajectory_feedback_stale')
            q = tuple(map(math.radians,state.joints_deg))
            guard.check(q)
            return state,q

        def mark_attempted():
            nonlocal attempted
            attempted = True

        try:
            self.runtime.require_motion_permission()
            _,binding = target_binding(self.config)
            q,bounds = self.validator(runtime.read_monitor_snapshot(),binding)
            path,_ = self.planner(q,bounds,**params)
            frames,timing = servo.schedule(path)
            if accepted_ms != timing['proposed_ms']:
                raise ValueError('duration_not_accepted')
            self.check_deadline(timing['proposed_ms'])
            for target in frames:
                if self.cancel.is_set():
                    raise RuntimeError('trajectory_cancelled')
                guard.check(target)
            with runtime.operation(NAME,'execute'):
                # Do not open CAN, switch modes or enable motors implicitly.
                driver = runtime.driver
                if driver is None:
                    raise RuntimeError('driver_disconnected')
                result = self._execute(driver, frames, observe, permission, guard, send_target,
                                       require_controller_idle, mark_attempted, failure_feedback)
            self.update(**result)
        except Exception as exc:
            self.update(state='cancelled' if self.cancel.is_set() and not attempted else 'failed',
                        reason=str(exc), executed=False, motion_output=attempted)

    def _execute(self, driver, frames, observe, permission, guard, send,
                 require_idle, mark_attempted, failure_feedback):
        require_idle(driver)
        deadline_ms = self.deadline_ms()
        deadline = None
        def check_clock():
            if deadline is not None and time.monotonic() >= deadline:
                raise RuntimeError('execution_deadline_missed')
        last = None
        sent_count = 0
        attempted = False
        def submitted():
            nonlocal attempted
            attempted = True
            mark_attempted()
        self.update(state='running',total_frames=len(frames))
        try:
            for i,target in enumerate(frames):
                if last is not None:
                    self.cancel.wait(max(0,last+.05-time.monotonic()))
                    if time.monotonic()-last >= .15:
                        raise RuntimeError('trajectory_deadline_missed')
                check_clock()
                state,actual = observe()
                if servo.delta(actual,target) > servo.STEP or (
                        i and servo.delta(actual,frames[i-1]) > servo.STEP):
                    raise RuntimeError('trajectory_tracking_error')
                started = time.monotonic()
                if deadline_ms is not None and deadline is None:
                    deadline = started + deadline_ms/1000
                def frame_permission():
                    check_clock()
                    permission()
                    if time.monotonic()-started >= .14:
                        raise RuntimeError('trajectory_submission_timeout')
                send(driver,tuple(map(math.degrees,target)),1,'joints', frame_permission,
                     on_submission=submitted, on_target_submission=frame_permission)
                last = time.monotonic()
                sent_at = time.time()
                sent_count += 1
                self.update(frames_sent=sent_count,motion_output=True)
                # Await a new measurement before issuing any later target.
                while True:
                    check_clock()
                    measured,actual = observe()
                    if measured.feedback_time > sent_at and servo.delta(actual,target) <= math.radians(.05):
                        break
                    if time.monotonic()-started >= .14:
                        raise RuntimeError('trajectory_tracking_timeout')
                    self.cancel.wait(.005)
                self.update(actual_joints_deg=list(measured.joints_deg),
                            actual_xyz_mm=list(arm.tip(arm.fk(actual)[-1])),
                            target_joints_deg=list(map(math.degrees,target)))
            permission()
            check_clock()
            require_idle(driver)
            check_clock()
            return dict(state='completed',executed=True)
        except Exception as exc:
            held = False
            if attempted:
                try:
                    from agilex.piper.intent_motion import checked_state
                    state = checked_state(driver,ready=True)
                    guard.check(tuple(map(math.radians,state.joints_deg)))
                    send(driver,state.joints_deg,1,'joints',self.runtime.require_motion_permission,hold=True)
                    held = True
                except Exception:
                    pass
            return dict(state='stop_unconfirmed' if attempted else 'cancelled' if self.cancel.is_set() else 'failed',
                        reason=str(exc),hold_submitted=held,executed=False,
                        motion_output=attempted,actual_feedback=failure_feedback(driver))
