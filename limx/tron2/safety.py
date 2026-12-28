"""One collision gate per TRON2 reader; motor ownership stays on the asyncio loop."""
import asyncio
from copy import copy
from dataclasses import asdict
import math
import time

from common.control.collision_guard import SafetyCheckResult
from common.control.retractor import SafeBreadcrumbRetractor
from intrusion import DynamicIntrusionMonitor
import safety_model
from skeleton import skeleton_stream
from vendor import MoveError, HEAD_RAD_LIMITS, validate_movej


# Idle joint polling is 0.5 s. Never inherit the several-second UI cache TTL.
MAX_MOTOR_AGE = .75


def _delta(a, b):
    return max(abs(x - y) for x, y in zip(a, b))


class Tron2Safety:
    def __init__(self, reader, reset=None, scene_path=None):
        self.reader, self.reset, self.scene_path = reader, reset, scene_path
        self.guard = safety_model.build_guard(scene_path)
        self.intrusion = DynamicIntrusionMonitor(fail_closed_on_stale=True)
        self.guard.dynamic_intrusion_provider = self.intrusion
        self.retractor = SafeBreadcrumbRetractor()
        self.adapter = self._task = self._last_abort = None
        self._state, self._reason = 'idle', ''
        self._manual = self._submitted = False
        self._manual_arm = None
        self._serial = getattr(reader, 'serial', None)
        self._stamp = None

    @property
    def busy(self):
        return self._state in ('hard_latch', 'unconfirmed') or (self._task is not None and not self._task.done())

    @property
    def protected_arm(self):
        if self._manual_arm is not None:
            return self._manual_arm
        held = self.guard.held_object
        return held.arm if held is not None and (self.busy or self._manual) else None

    def ensure_available(self):
        serial = getattr(self.reader, 'serial', None)
        if self._serial is None:
            self._serial = serial
        elif serial and self._serial != serial:
            raise MoveError('Robot identity changed; reinitialize safety', False, 'safety_identity')
        if self._state == 'hard_latch':
            raise MoveError('Loaded intrusion: operator clearance required', False, 'hard_latch')
        if self.busy:
            try:
                owner = asyncio.current_task()
            except RuntimeError:
                owner = None
            if owner is None or owner is not self._task:
                raise MoveError('Recovery active or result unconfirmed; no new motion sent', False, 'recovery_busy')

    def status(self):
        return {
            'busy': self.busy, 'recovery': self._state, 'reason': self._reason,
            'manual_unload_required': self._manual or self._manual_arm is not None,
            'last_abort': self._last_abort,
            'intrusion': self.intrusion(),
            'motion_uncertain': bool(getattr(self.reader, 'motion_uncertain', False)),
            'breadcrumbs': len(self.retractor),
            'calibration_verified': bool(getattr(self.guard, 'calibration_verified',
                                                 safety_model.CALIBRATION_VERIFIED)),
            'holding': asdict(self.guard.held_object) if self.guard.held_object else None,
            'contactable': [asdict(obj) for obj in self.guard.contactable],
            'static_obstacles': [obj.name for obj in self.guard.static_obstacles],
        }

    def clear_latch(self, confirm_scene_safe, *, verify_only=False):
        if type(verify_only) is not bool or confirm_scene_safe is not True:
            raise ValueError('Explicit confirmation of a safe scene required')
        if self._task is not None and not self._task.done():
            raise ValueError('Recovery is still active')
        serial = getattr(self.reader, 'serial', None)
        if self._serial and serial and self._serial != serial:
            raise ValueError('Robot identity changed; reinitialize safety')
        self._require_idle(clearing=True)
        if self.intrusion()['intruded']:
            raise ValueError('Active or stale intrusion; cannot clear latch')
        if verify_only:
            return
        guard = copy(self.guard)
        guard.set_holding(None)
        self.guard = guard
        self._manual_arm = None
        self._state, self._reason, self._manual = 'idle', '', False
        self.reader.motion_uncertain = False

    def _require_idle(self, *, clearing=False):
        # Operator reset may clear a terminal unconfirmed state, never an owner.
        if not clearing:
            self.ensure_available()
        else:
            for key in ('walk', 'stand', 'sit_down'):
                owner = getattr(self.reader, key, None)
                task = getattr(owner, 'task', None)
                if ((task is not None and not task.done()) or getattr(owner, 'pending', None)
                        or getattr(owner, 'state', 'idle') not in ('idle', 'completed', 'stopped', 'rejected')):
                    raise ValueError('Lower motion not idle')
        if self.adapter is not None:
            servo = self.adapter.arm_servo
            servo._check_owners(require_stopped=clearing)
            if clearing:
                if servo.running:
                    raise ValueError('Stop arm streaming before clearing the safety latch')
                if any(task is not None and not task.done() for task in (servo.output_task, servo.gripper_task)):
                    raise ValueError('Arm stream output still in flight')
                if getattr(self.adapter, '_lower_stopping', False):
                    raise ValueError('Lower motion stopping')
            if servo.running and not servo.paused:
                raise ValueError('Pause arm streaming before changing the safety scene')
        if any(getattr(self.reader, key, None) for key in ('move_pending', 'head_pending', '_pose_servo', 'gripper_pending')):
            raise ValueError('Motion transport in use')

    def _require_scene_editable(self):
        if self._manual or self._manual_arm is not None:
            raise ValueError('manual unload required; operator clear_latch required')
        self._require_idle()

    # Publish one snapshot atomically. In-flight read-only checks keep the old scene.
    def set_contactable(self, objects):
        self._require_scene_editable()
        guard = copy(self.guard)
        guard.set_contactable(objects)
        self.guard = guard

    def set_holding(self, spec):
        self._require_scene_editable()
        guard = copy(self.guard)
        guard.set_holding(spec)
        self.guard = guard

    def reload_scene(self):
        self._require_scene_editable()
        guard = safety_model.build_guard(self.scene_path)
        guard.set_holding(self.guard.held_object)
        guard.dynamic_intrusion_provider = self.guard.dynamic_intrusion_provider
        self.guard = guard

    def current_q(self):
        try:
            sample = self.reader.sample('joint_state')
            packet = skeleton_stream(sample, self.reader.configuration)
            if not packet['status']['available'] or packet['configuration'] != 'upper_limb':
                raise ValueError('Fresh DACH joint feedback required')
            age, stamp = sample['reception_age_seconds'], sample['data']['robot_timestamp']
            if any(type(x) not in (int, float) or not math.isfinite(x) or x < 0 for x in (age, stamp)):
                raise ValueError('Invalid motor feedback age or timestamp')
            if age > MAX_MOTOR_AGE:
                raise ValueError('Stale motor feedback')
            # The robot clock is opaque: compare order only, measure age locally.
            now = time.monotonic()
            if self._stamp is None or stamp > self._stamp:
                self._stamp, self._stamp_at = stamp, now - age
            elif stamp < self._stamp or now - self._stamp_at > MAX_MOTOR_AGE:
                raise ValueError('Frozen or reversed motor feedback timestamp')
            joints = {j['idx']: j['q'] for j in packet['joints']}
            q = [joints[i] for i in range(16)]
            validate_movej(q[:14], .1)
            for value, (low, high) in zip(q[14:], HEAD_RAD_LIMITS):
                if isinstance(value, bool) or not low <= value <= high:
                    raise ValueError('Head feedback outside vendor limits')
            return q
        except (KeyError, AttributeError, TypeError, ValueError, OverflowError) as exc:
            raise MoveError(f'Invalid joint feedback: {exc}', False, 'safety_feedback') from exc

    def check_trajectory(self, q_waypoints):
        return self.guard.check_trajectory(q_waypoints)

    def report_intrusion(self, intruded, source, min_distance_m, ttl_s=1.5):
        try:
            self.intrusion.update(intruded, source, min_distance_m, ttl_s)
        except ValueError:
            # Source overflow rejects registration but still raises a real hold.
            hold = self.intrusion()
            if (intruded is True and isinstance(source, str) and not source.startswith('verify_safety_guard:')
                    and hold['intruded'] and hold['source'] == 'source capacity exceeded'):
                self._alarm(hold['source'], hold['min_distance_m'])
            raise
        if intruded:
            self._alarm(source, float(min_distance_m))

    def _alarm(self, source, distance):
        self.on_intrusion(SafetyCheckResult(False, 'dynamic_intrusion', distance, ('robot', source),
                                            reason=source, recommended_speed_scale=0.))

    def on_intrusion(self, result):
        """Live alarms only. Stop the writer before allowing any recovery movement."""
        held = self.guard.held_object
        arm = self._manual_arm or (held.arm if held is not None else None)
        if arm is None or result.reason.startswith('verify_safety_guard:'):
            return
        self._manual_arm, self._manual = arm, True
        self._state, self._reason = 'hard_latch', result.reason
        self._last_abort = result.to_dict()
        if self.adapter is not None:
            servo = self.adapter.arm_servo
            if servo.running:
                servo.paused = True
                servo._clear()
        # _require_check already raises inside recovery. Only cancel a different
        # task (e.g. an RPC interrupting a recovery suspended in a vendor write).
        if self._task is not None and not self._task.done() and self._task is not asyncio.current_task():
            self._task.cancel()

    def require_trajectory(self, q_waypoints):
        return self._require_check(self.check_trajectory, q_waypoints)

    def _require_check(self, check, values):
        self.ensure_available()
        try:
            result = check(values)
        except Exception as exc:
            raise MoveError(f'Collision check unavailable: {exc}', False, 'safety_check_failed') from exc
        if not result.safe:
            if result.kind == 'dynamic_intrusion':
                self.on_intrusion(result)
            elif not self.busy:
                self.on_collision_abort(result)
            error = MoveError(f'{result.kind}: {result.closest_pair}, clearance={result.min_clearance_m} m; '
                              f'{result.reason}', False, result.kind)
            error.safety = result.to_dict()
            raise error
        return result

    def require(self, q, *, start=None):
        current = self.current_q() if start is None else start
        return self._require_step(current, q, servo=False)

    def require_servoj(self, q):
        return self._require_step(self.current_q(), q, servo=True)

    def _require_step(self, current, q, *, servo):
        if servo and sum(abs(a - b) for a, b in zip(current, q)) <= .05:
            result = self._require_check(self.guard.check_pose, q)
        else:
            result = self.require_trajectory([current, q])
        # Record feedback, not a target that the transport might never execute.
        if not self.busy:
            self.retractor.record(current, holding=self.guard.held_object is not None)
        return result

    def record(self, q):
        if not self.busy and self.guard.check_pose(q).safe:
            self.retractor.record(q, holding=self.guard.held_object is not None)

    def cancel(self):
        """Lifecycle stop/disconnect: never resume an interrupted recovery."""
        self.retractor.clear()
        self._stamp = None
        self._cancel_recovery()

    async def cancel_and_wait(self):
        """External stop: do not acknowledge until the recovery writer is released."""
        task = self._task
        if task is not None and not task.done():
            self._cancel_recovery()
            await asyncio.gather(task, return_exceptions=True)

    def _cancel_recovery(self):
        if self._task is not None and not self._task.done():
            self._stop('Recovery cancelled; no automatic retry')
            self._task.cancel()

    def _stop(self, reason):
        if self._state == 'hard_latch':
            return
        self._state = 'unconfirmed' if self._submitted else 'refused'
        self._reason = reason

    def on_collision_abort(self, result):
        if self.busy or result.safe or result.kind == 'dynamic_intrusion':
            return
        self._last_abort = result.to_dict()
        held = self.guard.held_object
        if self._manual_arm is None and held is not None:
            self._manual_arm = held.arm
            self._manual = True
        self._submitted = False
        try:
            if self.adapter is None or self.reset is None:
                raise ValueError('No recovery owner or saved home provider')
            servo = self.adapter.arm_servo
            if servo.running:
                servo.paused = True
                servo._clear()
            if self._manual_arm is not None and (held is None or held.arm != self._manual_arm):
                raise ValueError('Manual unload arm no longer matches held geometry')
            if servo.dry_run:
                raise ValueError('Dry run; no automatic motion')
            loop = asyncio.get_running_loop()
            self._task = loop.create_task(self._recover(servo, self.reader.ws, self.reader.serial))
            self._state, self._reason = 'pending', ''
        except Exception as exc:
            self._stop(str(exc))

    def _connection(self, ws, serial):
        reader = self.reader
        if not reader.connected or not serial or reader.serial != serial or reader.ws is not ws or ws.closed:
            raise ValueError('Connection or robot changed')
        if getattr(reader, 'motion_uncertain', False):
            raise ValueError('Previous send unconfirmed; operator verification required')

    async def _recover(self, servo, ws, serial):
        # Drain (never replay or cancel) the aborted writer before claiming its lease.
        try:
            self._connection(ws, serial)
            if servo.output_task is not None:
                done, _ = await asyncio.wait([servo.output_task], timeout=.5)
                if not done or servo.output_task.cancelled() or servo.output_task.exception():
                    raise ValueError('Previous ServoJ output not confirmed')
            self._require_idle()
            self._connection(ws, serial)
            home = self.reset.call('execute')['target_q']
            # Native ServoJ includes the head: never compete with vendor VR.
            await self.reader.head_control_status()
            self._connection(ws, serial)
            self._require_idle()
            with self.reader.pose_feedback(), self.reader.pose_servo({'motion_tool': 'collision_recovery'}) as token:
                # Wait for the fast-poll lease to produce a new sample. A cached
                # idle sample may be valid for admission but too old for ServoJ.
                from arm_servo import MAX_FEEDBACK_AGE
                self.current_q()
                baseline = self._stamp
                deadline = time.monotonic() + MAX_FEEDBACK_AGE
                while self._stamp == baseline:
                    await asyncio.sleep(.01)
                    self._connection(ws, serial)
                    if time.monotonic() >= deadline:
                        raise ValueError('No fresh recovery feedback after acquiring writer')
                    self.current_q()
                servo._conflict(token)
                start, stamp = servo._feedback()
                if stamp < self._stamp:
                    raise ValueError('Reversed feedback before recovery planning')
                home = list(home) + start[14:]
                plan = self.retractor.plan_retract(start, self._manual, self.guard, home)
                if not plan.steps:
                    # The planner converts intrusion holds to empty plans. Only a
                    # live loaded intrusion supersedes its original refusal reason.
                    if self.guard.held_object is not None:
                        result = self.guard.check_pose(start)
                        if result.kind == 'dynamic_intrusion':
                            self.on_intrusion(result)
                    raise ValueError(plan.reason or 'No verified path to saved home')
                # No certified support callback: never issue a gripper command.
                # Hold head fixed, re-check the resulting full path before any motion.
                path = [start]
                for step in plan.steps:
                    if step.action not in ('move', 'move_to_safe_home'):
                        raise ValueError('Unverified release action')
                    path.append(list(step.q[:14]) + start[14:])
                if path[-1] != home:
                    raise ValueError('Plan does not reach verified saved home')
                check = self.require_trajectory(path)
                self._state = 'retracting'
                await self._follow(servo, token, path, stamp, check.recommended_speed_scale)
            if self._state != 'hard_latch':
                self.retractor.clear()
                self._state, self._reason = 'completed', plan.reason
        except MoveError as exc:
            if self._state == 'hard_latch':
                return
            if exc.code == 'dynamic_intrusion' and not getattr(self.reader, 'motion_uncertain', False):
                self._state, self._reason = 'paused', str(exc)
            else:
                self._stop(str(exc))
        except asyncio.CancelledError:
            self._stop('Recovery cancelled; no automatic retry')
            raise
        except Exception as exc:
            self._stop(str(exc))

    async def _follow(self, servo, token, path, stamp, scale):
        """Track a bounded cubic joint path; verify standstill before and after."""
        from arm_servo import MAX_FEEDBACK_AGE, MAX_OUTPUT_GAP, OUTPUT_HZ

        started = changed = time.monotonic()
        previous = None
        command = path[0]
        for index, target in enumerate(path):
            origin = command
            distance = _delta(origin, target)
            if index and not distance:
                continue
            # Smoothstep peaks at 1.5 * distance/T and 6 * distance/T².
            duration = max(1.5 * distance / (.18 * scale), math.sqrt(6 * distance / 1.2))
            begin = time.monotonic()
            stable, count = None, 0
            while True:
                now = time.monotonic()
                if now - started > 120 or now - begin > duration + 3:
                    raise ValueError('Recovery tracking timed out')
                self._connection(token['ws'], token['serial'])
                servo._conflict(token)
                if servo.dry_run or token.get('error'):
                    raise ValueError('Recovery owner interrupted')
                q, observed = servo._feedback()
                if observed < stamp or now - changed > MAX_FEEDBACK_AGE:
                    raise ValueError('Stale or reversed feedback during recovery')
                fresh = observed > stamp
                if fresh:
                    stamp, changed = observed, now
                if _delta(q, command) > .035:
                    raise ValueError('Recovery tracking error')
                u = min(1., (now - begin) / duration) if duration else 1.
                k = u * u * (3 - 2 * u)
                command = target if u == 1. else [a + k * (b-a) for a, b in zip(origin, target)]
                self.require(command, start=q)
                if u == 1. and _delta(q, target) <= math.radians(.2):
                    if fresh:
                        stable = now if stable is None else stable
                        count += 1
                        if count >= 3 and now - stable >= .5:
                            break
                else:
                    stable, count = None, 0
                if index:
                    sent_at = time.monotonic()
                    if previous is not None and sent_at - previous > MAX_OUTPUT_GAP:
                        raise ValueError('Recovery ServoJ output gap; no catch-up')
                    self._submitted = True
                    await self.reader.send_arm_servoj(command, token)
                    previous = sent_at
                await asyncio.sleep(max(0., 1 / OUTPUT_HZ - (time.monotonic() - now)))
