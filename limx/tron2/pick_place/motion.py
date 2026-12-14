"""One pick job on the driver's event loop. No retries or automatic recovery."""
import asyncio
import math
from asyncio import sleep
from time import monotonic

from completion import (ARRIVAL_GRACE, STABILITY_DEG, STABILITY_SECONDS, TOLERANCE_DEG,
                        VELOCITY_RAW_TOLERANCE, arm_feedback)
from gripper import TOLERANCE, raw_from_mm, state_data
from pose import Geometry
from reset import duration_for_change
from vendor import motion_readiness, validate_movej, validate_movep

# LimX tron2_env _second_joint: lift sideways before swinging forward.
SIDE_Q = [
    .000999913, -.00449967, 1.482, -1.57, .0036, .00289989, -.00160009,
    .0415001, .1279, -1.4808, -1.57, -.00739986, .0151, -.0624998,
]


def _low(q):
    points = Geometry().positions(q)
    return any(points[f'grasper_{side}_Link'][2] < -.55
               or points[f'display_hand_gripper_{side}_a_tip_Link'][2] < -.57
               or (abs(q[i+2]) > .7 and q[i+3] > -1)
               for side, i in (('L', 0), ('R', 7)))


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
        self.motion_blocked = self.recovery_required = False
        self.grip_stamp = -1
        self.opening = None
        self.open = raw_from_mm(cfg['open_mm'])
        self.close = raw_from_mm(cfg['close_mm'])
        self.target, _ = validate_movej(cfg['observation_q'], .1)
        if cfg['arm'] != 'left' or _low(self.target):
            raise ValueError('Unsafe observation posture or unsupported arm')
        if reader.move_pending or reader.movep_pending or reader.gripper_pending:
            raise ValueError('Motion transport busy')
        self._check()
        self._joints()

    def _check(self):
        r = self.reader
        if self.cancelled.is_set():
            raise asyncio.CancelledError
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

    def _joints(self):
        sample, q, dq = arm_feedback(self.reader)
        stamp = sample['data']['robot_timestamp']
        if stamp is None or any(v is None for v in dq):
            raise ValueError('Missing joint timestamp or velocity')
        return stamp, q, max(map(abs, dq))

    def _guard(self, closing=False):
        # Called inside the transport send task, not before scheduling it.
        if self.before_send:
            self.before_send()
        self._check()
        _, q, speed = self._joints()
        if speed > VELOCITY_RAW_TOLERANCE or _degrees(q, self.q) > STABILITY_DEG:
            raise ValueError('Joint drift before command')
        self.motion_sent = self.motion_blocked = self.recovery_required = True
        if closing:
            self.holding_object_possible = True

    async def _settle(self, *, target=None, duration=0., poses=False, left=None, right=None,
                      grip=None, verify=False):
        """Require distinct joint samples and correlated, stationary jaw and TCP replies."""
        not_before = monotonic() + duration
        deadline = not_before + ARRIVAL_GRACE
        last_stamp, _, _ = self._joints()
        last_at = self.reader.joints_at
        first = None
        while monotonic() < deadline:
            await sleep(.1)
            self._check()
            if monotonic() < not_before:
                continue
            if poses:
                tcp, peer = await self.reader.read_move_pose()
                self._check()
                if min(tcp[2], peer[2]) < self.cfg['table_z_min_m'] or (right and not _near(peer, right)):
                    raise ValueError('TCP below safety floor or right arm drifted')
            jaw = state_data(await self.reader.read_gripper(), 'left')
            self._check()
            stamp, q, speed = self._joints()
            at = self.reader.joints_at
            gs = jaw['vendor_timestamp_ms']
            if self.token and _degrees(q[7:], self.peer_q) > TOLERANCE_DEG:
                raise ValueError('Right arm joint drift')
            if gs is None or gs <= self.grip_stamp or stamp <= last_stamp or at <= last_at:
                first = None
                continue
            self.grip_stamp, last_stamp, last_at = gs, stamp, at
            opening = jaw['left']['opening']
            # A stationary, measurably reduced opening may indicate contact, never a verified grasp.
            if grip == 'close':
                grip_ok = self.close - TOLERANCE <= opening <= self.opening - 2*TOLERANCE
            elif grip == 'open':
                grip_ok = abs(opening - self.open) <= TOLERANCE
            else:
                grip_ok = self.opening is None or abs(opening - self.opening) <= TOLERANCE
            if (speed > VELOCITY_RAW_TOLERANCE or jaw['left']['speed'] != 0 or not grip_ok
                    or (target and _degrees(q, target) > TOLERANCE_DEG)
                    or (left and not _near(tcp, left))):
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
                self.q, self.opening = q, opening
                if poses:
                    self.tcp, self.right = tcp, peer
                if grip == 'open':
                    self.holding_object_possible = False
                self.motion_blocked = self.recovery_required = self.holding_object_possible
                return
        raise ValueError('No fresh stable feedback before timeout; check robot manually')

    async def _joint(self, target):
        delta = _degrees(self.q, target)
        if delta <= TOLERANCE_DEG:
            return
        duration = duration_for_change(delta)
        await self.reader.send_movej(target, duration, guard=self._guard)
        await self._settle(target=target, duration=duration)

    async def _grip(self, action, right=None):
        data = dict(left_opening=self.close if action == 'close' else self.open,
                    left_speed=self.cfg['speed'], left_force=self.cfg['force'])
        await self.reader.send_gripper(data, guard=lambda: self._guard(action == 'close'))
        await self._settle(grip=action, target=self.q, poses=True, left=self.tcp, right=right or self.right)

    async def observe(self):
        if self.holding_object_possible or self.motion_blocked:
            raise ValueError('Operator recovery required')
        with self.reader.pose_feedback():
            await self._settle()
            if _low(self.q):
                await self._joint(SIDE_Q)
                if _low(self.q):
                    raise ValueError('Side lift not confirmed')
            await self._joint(self.target)
            await self._settle(target=self.target, poses=True)
            # observe confirmation includes operator verification that both jaws are empty.
            await self._grip('open')
            return dict(tcp=self.tcp, right_tcp=self.right, q=self.q)

    async def verify_observation(self, observation):
        if self.motion_blocked or self.holding_object_possible:
            raise ValueError('Operator recovery required')
        with self.reader.pose_feedback():
            await self._settle(target=observation['q'], grip='open', poses=True, verify=True,
                               left=observation['tcp'], right=observation['right_tcp'])

    async def _move(self, goal, right):
        # Recompute from measured poses. Bound stalled segments; never retry an unknown ACK.
        if _near(self.tcp, goal):
            return
        for _ in range(128):
            waypoint = _segment(self.tcp, goal)
            await self.reader.send_move_p(waypoint, right, .2, self.token, guard=self._guard)
            await self._settle(duration=.2, poses=True, left=waypoint, right=right)
            if _near(waypoint, goal, 1e-9, 1e-6):
                return
        raise ValueError('MoveP segment limit reached')

    async def transfer(self, observation, steps):
        right = observation['right_tcp']
        validate_movep('right', right)
        if [v for _, v in steps if isinstance(v, str)] != ['close', 'open']:
            raise ValueError('Expected one ordered close/release pair')
        commands = [i for i, (_, v) in enumerate(steps) if isinstance(v, str)]
        close, release = commands
        if close < 1 or release <= close + 1 or release == len(steps) - 1:
            raise ValueError('Missing pickup, placement or retreat')
        for _, goal in steps:
            if not isinstance(goal, str):
                validate_movep('left', goal)
                if goal[2] < self.cfg['table_z_min_m']:
                    raise ValueError('Target below safety floor')
        if not _near(steps[-1][1], observation['tcp']):
            raise ValueError('Missing return to observation pose')
        await self.verify_observation(observation)
        self.peer_q = observation['q'][7:]
        with self.reader.pose_feedback():
            with self.reader.pose_servo({'motion_tool': 'vision_pick_and_drop'}) as token:
                self.token = token
                for _, goal in steps:
                    if isinstance(goal, str):
                        await self._grip(goal, right)
                    else:
                        await self._move(goal, right)
            self.token = None
            await self._joint(self.target)
            await self.verify_observation(observation)
