"""One visual manipulation job. No replay of uncertain commands."""
import asyncio
import math
from asyncio import sleep
from time import monotonic

from completion import (ARRIVAL_GRACE, STABILITY_DEG, STABILITY_SECONDS, TOLERANCE_DEG,
                        VELOCITY_RAW_TOLERANCE, arm_feedback)
from gripper import TOLERANCE, raw_from_mm, state_data
from pose import Geometry, HEAD_CENTER, HEAD_KEEP_OUT
from reset import duration_for_change
from vendor import MOVE_P_BOUNDS, motion_readiness, validate_movej, validate_movep

# LimX tron2_env _second_joint: lift sideways before swinging forward.
SIDE_Q = [
    .000999913, -.00449967, 1.482, -1.57, .0036, .00289989, -.00160009,
    .0415001, .1279, -1.4808, -1.57, -.00739986, .0151, -.0624998,
]


def _chain(points, side):
    return [points[f'{name}_{side}_Link'] for name in
            ('elbow', 'wrist_yaw', 'wrist_pitch', 'wrist_roll', 'grasper')] + [
                points[f'display_hand_gripper_{side}_{finger}_tip_Link'] for finger in 'ab']


def _low(q, table_z_min_m):
    threshold = table_z_min_m + .02
    points = Geometry().positions(q)
    for side, i in (('L', 0), ('R', 7)):
        hand, *tips = _chain(points, side)[4:]
        if (hand[2] < max(-.55, threshold) or min(p[2] for p in tips) < max(-.57, threshold)
                or (abs(q[i+2]) > .7 and q[i+3] > -1)):
            return True
    return False


def _check_path(start, goal, floor, side_lift=False):
    """Sample model links, not a continuous collision or vendor trajectory guarantee."""
    model = Geometry()
    n = max(1, math.ceil(_degrees(start, goal) / 2))
    for i in range(n + 1):
        points = model.positions([a + (b-a)*i/n for a, b in zip(start, goal)])
        left, right = (_chain(points, side) for side in 'LR')
        if any(math.dist(a, b) < .14 for a in left for b in right):
            raise ValueError('MoveJ arm clearance')
        for chain in (left, right):
            # Only the lateral lift may start below the floor, behind the bench.
            if any(p[2] < floor and (not side_lift or p[0] >= MOVE_P_BOUNDS['left'][0][0])
                   for p in chain[4:]):
                raise ValueError('MoveJ below safety floor')
            for a, b in (*zip(chain[:5], chain[1:6]), (chain[4], chain[6])):
                delta = [y-x for x, y in zip(a, b)]
                length2 = sum(x*x for x in delta)
                dot = sum((h-x)*d for h, x, d in zip(HEAD_CENTER, a, delta))
                f = max(0., min(1., dot/length2)) if length2 else 0.
                nearest = [x + f*d for x, d in zip(a, delta)]
                if math.dist(HEAD_CENTER, nearest) < HEAD_KEEP_OUT:
                    raise ValueError('MoveJ head clearance')


def _degrees(q, target):
    return math.degrees(max(abs(a-b) for a, b in zip(q, target)))


def _angle(a, b):
    dot = sum(x*y for x, y in zip(a[3:], b[3:]))
    return 2 * math.acos(min(1., abs(dot) / (math.hypot(*a[3:]) * math.hypot(*b[3:]))))


def _near(a, b, metres=.003, radians=.025):
    return math.dist(a[:3], b[:3]) <= metres and _angle(a, b) <= radians


def _segment(a, b):
    # At most 20 mm and 0.10 rad per 0.20 s, shortest-arc SLERP.
    half = _angle(a, b) / 2
    steps = max(1., math.dist(a[:3], b[:3]) / .020, half / .050)
    xyz = [x + (y-x)/steps for x, y in zip(a[:3], b[:3])]
    dest = b[3:]
    if sum(x*y for x, y in zip(a[3:], dest)) < 0:
        dest = [-v for v in dest]
    u = half / steps
    quat = [math.sin(half-u)*x + math.sin(u)*y for x, y in zip(a[3:], dest)] if half else dest
    return [*xyz, *(v / math.hypot(*quat) for v in quat)]


class Motion:
    def __init__(self, reader, cfg, cancelled):
        self.reader, self.cfg, self.cancelled = reader, cfg, cancelled
        self.ws = reader.ws
        self.before_send = self.token = None
        self.motion_sent = self.holding_object_possible = False
        self.motion_blocked = self.closed_once = self.clean_cancel = False
        self.contact_possible = False
        self.ack_until = None
        self.floor = cfg['table_z_min_m']
        self.grip_stamp = -1
        self.opening = None
        self.open = raw_from_mm(cfg['open_mm'])
        self.close = raw_from_mm(cfg['close_mm'])
        self.press_close = raw_from_mm(cfg.get('press_close_mm', 0.0))
        self.target, _ = validate_movej(cfg['observation_q'], .1)
        self.arm = cfg['arm']
        if self.arm not in ('left', 'right') or _low(self.target, self.floor):
            raise ValueError('Unsafe observation posture or unsupported arm')
        self.peer_arm = 'right' if self.arm == 'left' else 'left'
        self._peer_slice = slice(7, 14) if self.arm == 'left' else slice(0, 7)
        if reader.move_pending or reader.movep_pending or reader.gripper_pending:
            raise ValueError('Motion transport busy')
        self._check()
        self._joints()

    def _check(self):
        r = self.reader
        if (not r.connected or self.ws is None or self.ws.closed or r.ws is not self.ws
                or r.serial != self.cfg['accid'] or r.serial.split('_', 1)[0] != 'DACH'
                or r.configuration.get('mode') != 'upper_limb' or r._pose_servo is not self.token
                or (self.token and self.token['error']) or r.head_pending):
            raise ValueError('DACH connection or motion owner changed')
        sample = r.sample('robot_status')
        data = sample['data']
        if (not sample['available'] or data.get('sw_version') != self.cfg['firmware']
                or data.get('motor') != 'OK' or not motion_readiness(data)['ready']):
            raise ValueError('Robot status, firmware or developer mode not ready')

        if self.cancelled.is_set():
            self.clean_cancel = self.ack_until is not None and not self.closed_once
            raise asyncio.CancelledError

    async def verify_stopped(self):
        # Recovery only reads fresh joints and jaw position. It cannot certify an empty claw.
        with self.reader.pose_feedback():
            await self._settle(read_only=True)

    async def settle_cancel(self):
        if not self.clean_cancel or self.reader.ws is not self.ws:
            raise ValueError('Cancellation requires operator inspection')
        probe = Motion(self.reader, self.cfg, asyncio.Event())
        # Never infer a stop from a pause before a delayed command starts moving.
        while monotonic() < self.ack_until:
            await sleep(.1)
            probe._check()
        await probe.verify_stopped()
        self.motion_blocked = False

    def _joints(self):
        sample, q, dq = arm_feedback(self.reader)
        stamp = sample['data']['robot_timestamp']
        if stamp is None or any(v is None for v in dq):
            raise ValueError('Missing joint timestamp or velocity')
        return stamp, q, max(map(abs, dq))

    def _guard(self, closing=False, continuous=False):
        # Called inside the transport send task, not before scheduling it.
        self._check()
        if self.before_send:
            self.before_send()
        self._check()
        _, q, speed = self._joints()
        self._check_step(q)
        if not continuous and (speed > VELOCITY_RAW_TOLERANCE or _degrees(q, self.q) > STABILITY_DEG):
            raise ValueError('Joint drift before command')
        self.motion_sent = self.motion_blocked = True
        self.clean_cancel = False
        self.ack_until = None
        if closing:
            self.holding_object_possible = self.closed_once = True

    def _check_step(self, q):
        if self.token:
            if _degrees(q[self._peer_slice], self.peer_q) > TOLERANCE_DEG:
                raise ValueError('Peer arm joint drift')
            if _degrees(q, self.q) > 25:
                raise ValueError('MoveP joint jump')

    def _peer_target(self, observation):
        peer = observation.get('peer_tcp', observation.get('right_tcp'))
        validate_movep(self.peer_arm, peer)
        return peer

    async def _poses(self, peer_tcp):
        left, right = await self.reader.read_move_pose()
        tcp, peer = (left, right) if self.arm == 'left' else (right, left)
        self._check()
        if min(tcp[2], peer[2]) < self.floor:
            raise ValueError('TCP below safety floor')
        if peer_tcp and not _near(peer, peer_tcp, .015, .08):
            raise ValueError('Peer TCP drift')
        return tcp, peer

    async def _settle(self, *, target=None, duration=0., poses=False, goal=None, peer_tcp=None,
                      grip=None, verify=False, tolerance=None, read_only=False, pressing=False):
        """Require distinct joint samples and correlated, stationary jaw and TCP replies."""
        if tolerance:  # Include the MoveP limits despite floating-point subtraction and acos roundoff.
            metres, radians = (limit + 1e-12 for limit in tolerance)
        else:
            metres, radians = .003, .025  # Observation and gripper checks stay strict.
        not_before = monotonic() + duration
        deadline = not_before + ARRIVAL_GRACE
        last_stamp, _, _ = self._joints()
        last_at = self.reader.joints_at
        first = None
        while monotonic() < deadline:
            await sleep(.1)
            self._check()
            if monotonic() < not_before:
                if self.token:
                    self._check_step(self._joints()[1])
                continue
            if poses:
                tcp, peer = await self._poses(peer_tcp)
            jaw = state_data(await self.reader.read_gripper(), self.arm)
            self._check()
            stamp, q, speed = self._joints()
            at = self.reader.joints_at
            gs = jaw['vendor_timestamp_ms']
            self._check_step(q)
            if gs is None or gs <= self.grip_stamp or stamp <= last_stamp or at <= last_at:
                first = None
                continue
            self.grip_stamp, last_stamp, last_at = gs, stamp, at
            opening = jaw[self.arm]['opening']
            # A stationary, measurably reduced opening may indicate contact, never a verified grasp.
            if grip == 'close':
                grip_ok = self.close - TOLERANCE <= opening <= self.opening - 2*TOLERANCE
            elif grip == 'open':
                grip_ok = abs(opening - self.open) <= TOLERANCE
            elif grip == 'closed_empty':
                grip_ok = abs(opening - self.press_close) <= TOLERANCE
            else:
                grip_ok = read_only or self.opening is None or abs(opening - self.opening) <= TOLERANCE
            if (speed > VELOCITY_RAW_TOLERANCE or jaw[self.arm]['speed'] != 0 or not grip_ok
                    or (target and _degrees(q, target) > TOLERANCE_DEG)
                    or (goal and not _near(tcp, goal, .015 if tolerance else metres, radians))):
                if verify:
                    raise ValueError('Observation drifted')
                first = None
                continue
            now = monotonic()
            if (not first or _degrees(q, first['q']) > STABILITY_DEG
                    or abs(opening - first['opening']) > TOLERANCE
                    or (poses and (not _near(tcp, first['tcp'], .001, .012)
                                   or not _near(peer, first['peer'], .001, .012)))):
                first = dict(q=q, opening=opening, start=now, count=0)
                if poses:
                    first.update(tcp=tcp, peer=peer)
            first['count'] += 1
            if first['count'] >= 3 and now - first['start'] >= STABILITY_SECONDS and now < deadline:
                if read_only:
                    return
                self.q, self.opening = q, opening
                if poses:
                    self.tcp, self.peer = tcp, peer
                if grip == 'open':
                    self.holding_object_possible = False
                if pressing:
                    # Angle already checked above; compare XY and Z separately to the nominal point.
                    reached = math.dist(tcp[:2], goal[:2]) <= .006 + 1e-12 and abs(tcp[2] - goal[2]) <= metres
                else:
                    reached = not tolerance or _near(tcp, goal, metres, radians)
                if reached:
                    self.motion_blocked = self.holding_object_possible
                return reached
        raise ValueError('No fresh stable feedback before timeout; check robot manually')

    async def _joint(self, target, *, side_lift=False):
        delta = _degrees(self.q, target)
        if delta <= TOLERANCE_DEG:
            return
        _check_path(self.q, target, self.floor, side_lift)
        duration = duration_for_change(delta)
        await self.reader.send_movej(target, duration, guard=self._guard)
        self.ack_until = monotonic() + duration
        await self._settle(target=target, duration=duration)

    async def _grip(self, action, peer_tcp=None):
        opening = {'open': self.open, 'close': self.close, 'closed_empty': self.press_close}[action]
        data = {self.arm + '_opening': opening, self.arm + '_speed': self.cfg['speed'],
                self.arm + '_force': self.cfg['force']}
        await self.reader.send_gripper(data, guard=lambda: self._guard(action == 'close'))
        self.ack_until = monotonic()
        await self._settle(grip=action, target=self.q, poses=True, goal=self.tcp,
                           peer_tcp=peer_tcp or self.peer)

    async def observe_closed(self):
        return await self.observe(closed=True)

    async def observe(self, *, closed=False):
        if self.holding_object_possible or self.motion_blocked:
            raise ValueError('Operator recovery required')
        with self.reader.pose_feedback():
            await self._settle()
            if _low(self.q, self.floor):
                if _low(SIDE_Q, self.floor):
                    raise ValueError('Side lift too low for this table')
                _check_path(SIDE_Q, self.target, self.floor)
                await self._joint(SIDE_Q, side_lift=True)
                if _low(self.q, self.floor):
                    raise ValueError('Side lift not confirmed')
            await self._joint(self.target)
            await self._settle(target=self.target, poses=True)
            # observe confirmation includes operator verification that both jaws are empty.
            if not closed:
                await self._grip('open')
            elif abs(self.opening - self.press_close) > TOLERANCE:
                await self._grip('closed_empty')
            else:
                await self._settle(target=self.target, grip='closed_empty', poses=True, verify=True,
                                   goal=self.tcp, peer_tcp=self.peer)
            return {'tcp': self.tcp, 'peer_tcp': self.peer, self.peer_arm + '_tcp': self.peer, 'q': self.q}

    async def verify_observation_closed(self, observation):
        await self.verify_observation(observation, grip='closed_empty')

    async def verify_observation(self, observation, *, grip='open'):
        if self.motion_blocked or self.holding_object_possible:
            raise ValueError('Operator recovery required')
        with self.reader.pose_feedback():
            await self._settle(target=observation['q'], grip=grip, poses=True, verify=True,
                               goal=observation['tcp'], peer_tcp=self._peer_target(observation))

    async def _move(self, goal, peer_tcp, *, stage=None, pressing=False, grip=None, bias=None,
                    no_downward_bias=False):
        if not pressing and _near(self.tcp, goal):
            return (0., 0., 0.)
        validate_movep(self.arm, goal)
        if goal[2] < self.floor:
            raise ValueError('MoveP target below safety floor')

        def compensate(offset):
            if not all(math.isfinite(v) for v in offset):
                raise ValueError('Invalid MoveP bias')
            axis, norm = (.005, .005) if pressing else (.008, .010)
            delta = [max(-axis, min(axis, v)) for v in offset]
            if pressing:
                delta[2] = 0.
            elif no_downward_bias:
                delta[2] = max(0., delta[2])
            scale = norm / max(norm, math.hypot(*delta))
            command = list(goal)
            for i, (lo, hi) in enumerate(MOVE_P_BOUNDS[self.arm]):
                command[i] = max(lo, min(hi, goal[i] + scale*delta[i]))
            command[2] = max(self.floor, command[2])
            validate_movep(self.arm, command)
            if math.dist(command[:3], peer_tcp[:3]) < .18:
                raise ValueError('MoveP target violates peer TCP clearance')
            # Carry only what survived clipping, never the requested correction.
            return command, tuple(command[i] - goal[i] for i in range(3))

        tolerance = (.005, .04) if stage in ('pre_contact', 'descend', 'place') else (.010, .05)
        command_goal, offset = compensate((bias[0], bias[1], 0.) if bias is not None else (0., 0., 0.))

        # Distances normalized by the per-segment translation and rotation limits.
        def remaining(p):
            return max(math.dist(p[:3], command_goal[:3]) / .020, _angle(p, command_goal) / .10)

        def guard():
            self._guard(continuous=continuous)
            if pressing:
                self.contact_possible = True

        continuous = False
        stalled = refinements = 0
        for _ in range(128):
            start = self.tcp
            duration = .2
            if pressing:
                distance = math.dist(start[:3], command_goal[:3])
                if distance > .025 + 1e-12 or _angle(start, command_goal) > .10 + 1e-12:
                    raise ValueError('Press exceeds one MoveP segment')
                waypoint, endpoint = command_goal, True
                duration = min(.25, max(.2, distance / .10))
            else:
                waypoint = _segment(start, command_goal)
                endpoint = _near(waypoint, command_goal, 1e-9, 1e-6)
            # Safe endpoints alone cannot rule out crossing the peer TCP exclusion zone.
            step = [waypoint[i] - start[i] for i in range(3)]
            length2 = sum(d*d for d in step)
            dot = sum((peer_tcp[i] - start[i])*step[i] for i in range(3))
            fraction = max(0., min(1., dot/length2)) if length2 else 0.
            closest = [start[i] + fraction*step[i] for i in range(3)]
            validate_movep(self.arm, waypoint)
            if (waypoint[2] < self.floor or (no_downward_bias and waypoint[2] < goal[2])
                    or math.dist(closest, peer_tcp[:3]) < .18):
                raise ValueError('Unsafe MoveP segment')
            left, right = (waypoint, peer_tcp) if self.arm == 'left' else (peer_tcp, waypoint)
            await self.reader.send_move_p(left, right, duration, self.token, guard=guard)
            self.ack_until = monotonic() + duration
            if endpoint:
                if await self._settle(duration=duration, poses=True, goal=goal, peer_tcp=peer_tcp,
                                      tolerance=tolerance, pressing=pressing, grip=grip):
                    return offset
                if not pressing and refinements < 2:
                    correction = [offset[i] + (goal[i] - self.tcp[i]) for i in range(3)]
                    command_goal, offset = compensate(correction)
                    # Do not push again when the only correction would be a deeper descent.
                    clipped = no_downward_bias and correction[2] < 0
                    if not clipped or math.dist(command_goal[:3], waypoint[:3]) > 1e-12:
                        refinements += 1
                        continuous = False
                        continue
                mm = math.dist(goal[:3], self.tcp[:3]) * 1000
                raise ValueError(f'MoveP endpoint residual: {mm:.2f} mm, {_angle(self.tcp, goal):.4f} rad')

            # Interior segments need fresh progress, not a stop/start at every waypoint.
            stamp, _, _ = self._joints()
            at = self.reader.joints_at
            for _ in range(4):
                await sleep(.05)
                self._check()
                self._check_step(self._joints()[1])
            tcp, peer = await self._poses(peer_tcp)
            new_stamp, q, _ = self._joints()
            self._check_step(q)
            if new_stamp <= stamp or self.reader.joints_at <= at:
                raise ValueError('Stale MoveP joint feedback')
            if not _near(tcp, waypoint, .025, .15):
                raise ValueError('MoveP tracking error')
            stalled = stalled + 1 if remaining(start) - remaining(tcp) < .1 else 0
            if stalled >= 2:
                raise ValueError('MoveP stalled')
            self.tcp, self.peer, self.q = tcp, peer, q
            continuous = True
        raise ValueError('MoveP segment limit reached')

    async def press(self, observation, steps):
        peer_tcp = self._peer_target(observation)
        stages = [stage for stage, _ in steps]
        if any(stages.count(key) != 1 for key in ('press', 'hold', 'retract')):
            raise ValueError('Expected a single press, hold and retract')
        hold = stages.index('hold')
        if stages[hold-1:hold+2] != ['press', 'hold', 'retract']:
            raise ValueError('Hold must follow the press and precede retraction')
        for stage, goal in steps:
            if stage == 'hold':
                if type(goal) not in (int, float) or not .1 <= goal <= 3:
                    raise ValueError('Invalid hold duration')
            else:
                validate_movep(self.arm, goal)
                if goal[2] < self.floor:
                    raise ValueError('Press target below safety floor')
        if peer_tcp[2] < self.floor or not _near(steps[-1][1], observation['tcp']):
            raise ValueError('Unsafe peer TCP or missing return to observation pose')

        await self.verify_observation_closed(observation)
        self.peer_q = observation['q'][self._peer_slice]
        with self.reader.pose_feedback():
            with self.reader.pose_servo({'motion_tool': 'press_button'}) as token:
                self.token = token
                pre_contact_bias = None
                try:
                    for stage, goal in steps:
                        if stage == 'hold':
                            end = monotonic() + goal
                            while monotonic() < end:
                                await sleep(.05)
                                self._check()
                                self._check_step(self._joints()[1])
                            continue
                        applied = await self._move(
                            goal, peer_tcp, stage=stage, pressing=stage == 'press', grip='closed_empty',
                            no_downward_bias=stage == 'pre_contact',
                            bias=pre_contact_bias if stage == 'press' else None)
                        pre_contact_bias = (applied[0], applied[1], 0.) if stage == 'pre_contact' else None
                        if stage == 'retract':
                            self.contact_possible = False
                finally:
                    self.token = None
                    if self.contact_possible:
                        # Stationary feedback cannot prove that the tool is clear of the button.
                        self.motion_blocked = True
                        self.clean_cancel = False
            await self._joint(self.target)
            await self._settle(target=self.target, grip='closed_empty', poses=True)

    async def transfer(self, observation, steps):
        peer_tcp = self._peer_target(observation)
        if [v for _, v in steps if isinstance(v, str)] != ['close', 'open']:
            raise ValueError('Expected one ordered close/release pair')
        commands = [i for i, (_, v) in enumerate(steps) if isinstance(v, str)]
        close, release = commands
        if close < 1 or release <= close + 1 or release == len(steps) - 1:
            raise ValueError('Missing pickup, placement or retreat')
        for _, goal in steps:
            if not isinstance(goal, str):
                validate_movep(self.arm, goal)
                if goal[2] < self.cfg['table_z_min_m']:
                    raise ValueError('Target below safety floor')
        if not _near(steps[-1][1], observation['tcp']):
            raise ValueError('Missing return to observation pose')
        await self.verify_observation(observation)
        self.peer_q = observation['q'][self._peer_slice]
        with self.reader.pose_feedback():
            with self.reader.pose_servo({'motion_tool': 'vision_pick_and_drop'}) as token:
                self.token = token
                try:
                    for stage, goal in steps:
                        if isinstance(goal, str):
                            await self._grip(goal, peer_tcp)
                        else:
                            await self._move(goal, peer_tcp, stage=stage, no_downward_bias=goal[2] < self.tcp[2])
                finally:
                    self.token = None
            await self._joint(self.target)
            await self._settle(target=self.target, grip='open', poses=True)
