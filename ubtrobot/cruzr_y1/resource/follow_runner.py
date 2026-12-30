"""One hand-guiding session on the motion board, started by the teach card.

Runs inside the factory motion container. It reads one or both arms' joint states
and the factory torque observer through the board's own bridge, and writes
position targets for each arm's seven joints into its factory command
buffer. The card ends the session with a line on stdin; the end of stdin or a
signal does the same. Ending never releases the arm: the last targets stay in
place under position control. After the session is ready, a line other than
``stop`` counts as the card's heartbeat; no heartbeat for HEARTBEAT_TIMEOUT_S
ends the session, as the factory's freedrive mode does when its commands stop.

One JSON event per line on stdout: ready, follow, ended.
"""
import base64
import json
import math
import os
import signal
import socket
import struct
import sys
import threading
import time
from dataclasses import replace

import armlink as a
from arm_follow import ArmFollower, BiasTable, Settings, PUSH_NM, GAIN_UP, GAIN_DOWN, MAX_SPEED, FOLLOW_JOINTS
from arm_model import LEFT_ARM_JOINTS, RIGHT_ARM_JOINTS, parse_arm_urdf
from wrist_coupling import wrist_coupling_ok

# The joints that follow the hand; the wrist joints were tried on 2026-12-29.
FREE = (0, 1, 2, 3, 4, 5, 6)
CYCLE_S = 0.02
STATUS_S = 0.5
HEARTBEAT_TIMEOUT_S = 1.5
ARMLINK_CYLINDER = '/dev/shm/shm_buffer_mc_lifter_joint_states'


def free_joints(joint):
    """The joint indices this session follows: all seven, or one by name."""
    if joint == 'all':
        return tuple(range(7))
    if joint not in FOLLOW_JOINTS:
        raise ValueError('unknown joint: ' + str(joint))
    return (FOLLOW_JOINTS.index(joint),)


def load_bias_tables(folder):
    path = os.path.join(folder, 'bias_table.json')
    if not os.path.isfile(path):
        return {}
    with open(path, encoding='utf-8') as stream:
        data = json.load(stream)
    return {side: BiasTable(rows) for side, rows in data['sides'].items()}


class Observer(threading.Thread):
    """Predicted torques from the factory's observer, through the board's bridge. Queries only."""

    def __init__(self, names):
        super().__init__(daemon=True)
        self.names = names
        self.latest = None
        self.error = None

    def run(self):
        try:
            k = socket.create_connection(('127.0.0.1', 9090), 3)
            k.settimeout(3)
            k.sendall(b'GET / HTTP/1.1\r\nHost: 127.0.0.1:9090\r\nUpgrade: websocket\r\nConnection: Upgrade\r\nSec-WebSocket-Key: '
                      + base64.b64encode(os.urandom(16)) + b'\r\nSec-WebSocket-Version: 13\r\n\r\n')
            f = k.makefile('rb')
            if b'101' not in f.readline():
                raise RuntimeError('bridge_refused')
            while f.readline() not in (b'\r\n', b''):
                pass
            q = json.dumps({'op': 'call_service', 'service': '/mc/identified_torque_observer/get_joint_torque_states',
                            'args': {}}).encode()
            while not stop.is_set():
                m = os.urandom(4)
                k.sendall(bytes([0x81, 0x80 | 126]) + struct.pack('>H', len(q)) + m
                          + bytes(b ^ m[i % 4] for i, b in enumerate(q)))
                data = b''
                while True:
                    h = f.read(2)
                    n = h[1] & 127
                    n = struct.unpack('>H', f.read(2))[0] if n == 126 else struct.unpack('>Q', f.read(8))[0] if n == 127 else n
                    body = f.read(n)
                    if h[0] & 15 in (0, 1, 2):
                        data += body
                    if h[0] & 128 and h[0] & 15 in (0, 1, 2):
                        break
                v = json.loads(data)['values']
                if v['success']:
                    by = {x['joint_name']: x['predicted_torque'] for x in v['joint_states']}
                    self.latest = (v['stamp']['sec'] + v['stamp']['nanosec'] / 1e9, [by[n] for n in self.names])
        except Exception as e:
            self.error = type(e).__name__ + ':' + str(e)[:80]


def emit(event, **fields):
    try:
        print(json.dumps({'event': event, **fields}, ensure_ascii=False), flush=True)
    except (BrokenPipeError, OSError):
        stop.set()


stop = threading.Event()


def read_commands(stream, stop, last):
    """Read the card's lines: stop ends a session, anything else is a heartbeat."""
    try:
        for line in stream:
            if line.strip().lower() == 'stop':
                break
            last[0] = time.monotonic()
    except Exception:
        pass
    stop.set()


def main_both(folder, seconds):
    """Guide both arms at once, with one observer and one combined path check per step."""
    sides = ('left', 'right')
    arm_joints = {'left': LEFT_ARM_JOINTS, 'right': RIGHT_ARM_JOINTS}
    for sig in (signal.SIGTERM, signal.SIGINT, signal.SIGHUP):
        signal.signal(sig, lambda *_: stop.set())
    last_card = [time.monotonic()]
    threading.Thread(target=read_commands, args=(sys.stdin, stop, last_card), daemon=True).start()
    reason = 'start_failed'
    try:
        limits, _, model = parse_arm_urdf(open(os.path.join(folder, 'cruzr_y1.urdf'), encoding='utf-8').read())
        tables = load_bias_tables(folder)
        starts, commands = {}, {}
        for side in sides:
            s0, c0 = a.ready(side)
            if tuple(s0['names']) != tuple(arm_joints[side]):
                raise RuntimeError('joint_order_not_as_expected')
            starts[side] = list(map(math.degrees, c0['q']))
            commands[side] = list(c0['q'])

        def lift():
            b = a.raw(ARMLINK_CYLINDER)
            if b[348] != 1 or not 0 <= time.time() - a.stamp(b) < .1:
                raise RuntimeError('lift_state_unusable')
            return struct.unpack_from('<d', b, 15776)[0]

        height = lift()
        spent = []
        blocked = {side: '' for side in sides}
        current = {side: list(starts[side]) for side in sides}

        def allowed_for(side):
            def allowed(now, then):
                t = time.perf_counter()
                try:
                    if not wrist_coupling_ok(side, now, then):
                        blocked[side] = 'wrist_coupling_limit'
                        return False
                    return True
                finally:
                    spent.append(time.perf_counter() - t)
            return allowed

        def both_clear(goals):
            t = time.perf_counter()
            try:
                model.check_path({side: list(map(math.radians, current[side])) for side in sides},
                                 {side: list(map(math.radians, goals[side])) for side in sides}, height)
                return True
            except ValueError as exc:
                blocked['both'] = str(exc)[:110]
                return False
            finally:
                spent.append(time.perf_counter() - t)

        names = list(LEFT_ARM_JOINTS) + list(RIGHT_ARM_JOINTS)
        observer = Observer(names)
        observer.start()
        waited = time.monotonic()
        while observer.latest is None and time.monotonic() - waited < 4 and not observer.error:
            time.sleep(.02)
        if observer.latest is None:
            raise RuntimeError('observer_not_available:' + (observer.error or 'timeout'))

        only = lambda v, other: tuple(x if i in FREE else other for i, x in enumerate(v))
        settings = replace(Settings(), push_nm=only(PUSH_NM, math.inf), gain_up=only(GAIN_UP, 0.),
                           gain_down=only(GAIN_DOWN, 0.), max_speed=only(MAX_SPEED, 0.), limit_margin=0.)
        followers, writers = {}, {}
        edges = {}
        for side in sides:
            edge = [tuple(map(math.degrees, limits[n])) for n in arm_joints[side]]
            edges[side] = edge
            followers[side] = ArmFollower(
                [(min(x, edge[i][0] + 3), max(x, edge[i][1] - 3))
                 if i in FREE else (x, x) for i, x in enumerate(starts[side])],
                allowed_for(side), settings, bias_table=tables.get(side))
            writers[side] = a.Writer(os.path.join(folder, 'arm_link.so'), a.SHM % (side, 'command'))

        end = time.monotonic() + seconds
        due = time.monotonic()
        cycles = skipped = late = 0
        ages = []
        last_status = 0.0
        ready_sent = False
        previous = {}
        while time.monotonic() < end:
            if stop.is_set():
                reason = 'stopped'
                break
            if ready_sent and time.monotonic() - last_card[0] > HEARTBEAT_TIMEOUT_S:
                reason = 'card_silent'
                break
            if observer.error:
                reason = 'observer_' + observer.error
                break
            live = {}
            for side in sides:
                state = a.state(a.SHM % (side, 'states'))
                if state['names'] != list(arm_joints[side]):
                    raise RuntimeError('joint_order_not_as_expected')
                if time.time() - state['stamp'] > .05:
                    reason = 'state_stale'
                    break
                q = list(map(math.degrees, state['q']))
                if any(q[i] < edges[side][i][0] - 1 or q[i] > edges[side][i][1] + 1 for i in FREE):
                    reason = 'out_of_range'
                    break
                live[side] = (state, q)
            if reason != 'start_failed':
                break
            current.update({side: q for side, (_, q) in live.items()})
            p = observer.latest
            for index, side in enumerate(sides):
                state, q = live[side]
                predicted = p[1][index * 7:(index + 1) * 7]
                followers[side].step(state['stamp'], q, state['effort'], predicted, p[0])
                if followers[side].fault:
                    reason = followers[side].fault
                    break
            if reason != 'start_failed':
                break
            if not ready_sent:
                if any(followers[side].target is None for side in sides):
                    due += CYCLE_S
                    late += time.monotonic() > due
                    due = max(due, time.monotonic() - CYCLE_S)
                    time.sleep(max(0, due - time.monotonic()))
                    continue
                ready_sent = True
                last_card[0] = time.monotonic()
                emit('ready', arm='both', arms=list(sides), range_deg='joint_limits')
            goals = {side: followers[side].target for side in sides}
            if previous != goals:
                if not both_clear(goals):
                    reason = 'move_not_made:' + blocked['both']
                    break
                previous = {side: list(value) for side, value in goals.items()}
            for side in sides:
                send = [math.radians(goals[side][i]) if i in FREE else commands[side][i] for i in range(7)]
                rc = writers[side].write(send)
                if rc < 0:
                    reason = 'write_refused_%d' % rc
                    break
                skipped += rc
            if reason.startswith('write_refused_'):
                break
            cycles += 1
            ages.append(live['left'][0]['stamp'] - p[0])
            if time.monotonic() - last_status >= STATUS_S:
                last_status = time.monotonic()
                for side in sides:
                    follower = followers[side]
                    emit('follow', arm=side, push=[round(follower.push[i], 1) for i in FREE],
                         target=[round(goals[side][i] - starts[side][i], 2) for i in FREE],
                         blocked=blocked[side] if follower.blocked else '', waiting=follower.waiting,
                         hard=follower.overpushed,
                         debug={'predicted': follower.last_predicted,
                                'effort': follower.last_effort, 'bias': follower.bias})
            due += CYCLE_S
            late += time.monotonic() > due
            due = max(due, time.monotonic() - CYCLE_S)
            time.sleep(max(0, due - time.monotonic()))
        if ready_sent and reason == 'start_failed':
            reason = 'time_up'
        time.sleep(.2)
        final = {side: list(map(math.degrees, a.state(a.SHM % (side, 'states'))['q'])) for side in sides}
        ages.sort()
        emit('ended', reason=reason, arms=list(sides), cycles=cycles, skipped=skipped,
             moved={side: [round(x - y, 2) for x, y in zip(final[side], starts[side])] for side in sides},
             prediction_age_s=[round(ages[len(ages) // 2], 2), round(ages[-1], 2)] if ages else None,
             telemetry={side: followers[side].telemetry for side in sides},
             late_cycles=late, blocked=blocked['both'],
             body_check_ms=round(max(spent) * 1000, 1) if spent else None)
        return 0
    except Exception as exc:
        emit('ended', reason=reason + ':' + type(exc).__name__ + ':' + str(exc)[:120])
        return 1


def main():
    folder = sys.argv[1]
    seconds = float(sys.argv[2])
    side = sys.argv[3]
    joint = sys.argv[4] if len(sys.argv) > 4 else 'all'
    if joint != 'all' and joint not in FOLLOW_JOINTS:
        raise SystemExit('unknown joint: ' + joint)
    if side == 'both':
        if joint != 'all':
            raise SystemExit('joint_selection_requires_one_arm')
        return main_both(folder, seconds)
    if side not in ('left', 'right'):
        raise SystemExit('unknown side: ' + side)
    free = free_joints(joint)
    other_side = 'right' if side == 'left' else 'left'
    arm_joints = LEFT_ARM_JOINTS if side == 'left' else RIGHT_ARM_JOINTS
    for sig in (signal.SIGTERM, signal.SIGINT, signal.SIGHUP):
        signal.signal(sig, lambda *_: stop.set())

    last_card = [time.monotonic()]
    threading.Thread(target=read_commands, args=(sys.stdin, stop, last_card), daemon=True).start()
    reason = 'start_failed'
    try:
        limits, _, model = parse_arm_urdf(open(os.path.join(folder, 'cruzr_y1.urdf'), encoding='utf-8').read())
        tables = load_bias_tables(folder)
        s0, c0 = a.ready(side)
        names = s0['names']
        if tuple(names) != arm_joints:
            raise RuntimeError('joint_order_not_as_expected')
        start = list(map(math.degrees, c0['q']))

        def lift():
            b = a.raw(ARMLINK_CYLINDER)
            if b[348] != 1 or not 0 <= time.time() - a.stamp(b) < .1:
                raise RuntimeError('lift_state_unusable')
            return struct.unpack_from('<d', b, 15776)[0]

        other, height = a.state(a.SHM % (other_side, 'states'))['q'], lift()
        spent = []
        blocked = ['']

        def allowed(now, then):
            t = time.perf_counter()
            rad = lambda v: list(map(math.radians, v))
            try:
                if not wrist_coupling_ok(side, now, then):
                    blocked[0] = 'wrist_coupling_limit'
                    return False
                model.check_path({side: rad(now), other_side: other},
                                 {side: rad(then), other_side: other}, height)
                return True
            except ValueError as e:
                blocked[0] = str(e)[:110]
                return False
            finally:
                spent.append(time.perf_counter() - t)

        o = Observer(names)
        o.start()
        t = time.monotonic()
        while o.latest is None and time.monotonic() - t < 4 and not o.error:
            time.sleep(.02)
        if o.latest is None:
            raise RuntimeError('observer_not_available:' + (o.error or 'timeout'))

        only = lambda v, other: tuple(x if i in free else other for i, x in enumerate(v))
        settings = replace(Settings(), push_nm=only(PUSH_NM, math.inf), gain_up=only(GAIN_UP, 0.),
                           gain_down=only(GAIN_DOWN, 0.), max_speed=only(MAX_SPEED, 0.), limit_margin=0.)
        edge = [tuple(map(math.degrees, limits[n])) for n in names]
        follower = ArmFollower(
            [(min(x, edge[i][0] + 3), max(x, edge[i][1] - 3))
             if i in free else (x, x) for i, x in enumerate(start)], allowed, settings,
            bias_table=tables.get(side))
        writer = a.Writer(os.path.join(folder, 'arm_link.so'), a.SHM % (side, 'command'))

        end = time.monotonic() + seconds
        due = time.monotonic()
        n = skipped = slow = 0
        ages = []
        others = [i for i in range(7) if i not in free]
        last_status = 0.0
        ready_sent = False
        reason = 'time_up'
        while time.monotonic() < end:
            if stop.is_set():
                reason = 'stopped'
                break
            if ready_sent and time.monotonic() - last_card[0] > HEARTBEAT_TIMEOUT_S:
                reason = 'card_silent'
                break
            if o.error:
                reason = 'observer_' + o.error
                break
            s = a.state(a.SHM % (side, 'states'))
            q = list(map(math.degrees, s['q']))
            if time.time() - s['stamp'] > .05:
                reason = 'state_stale'
                break
            if any(q[i] < edge[i][0] - 1 or q[i] > edge[i][1] + 1 for i in free):
                reason = 'out_of_range'
                break
            if n % 10 == 0:
                if abs(lift() - height) > .005:
                    reason = 'lift_moved'
                    break
                if max(abs(x - y) for x, y in zip(a.state(a.SHM % (other_side, 'states'))['q'], other)) > .01:
                    reason = 'right_arm_moved'
                    break
            p = o.latest
            ages.append(s['stamp'] - p[0])
            out = follower.step(s['stamp'], q, s['effort'], p[1], p[0])
            if follower.fault:
                reason = follower.fault
                break
            if out:
                send = [math.radians(out[i]) if i in free else c0['q'][i] for i in range(7)]
                rc = writer.write(send)
                if rc < 0:
                    reason = 'write_refused_%d' % rc
                    break
                skipped += rc
                n += 1
                if not ready_sent:
                    ready_sent = True
                    last_card[0] = time.monotonic()
                    emit('ready', arm=side, joint=joint, range_deg='joint_limits')
                if time.monotonic() - last_status >= STATUS_S:
                    last_status = time.monotonic()
                    emit('follow', joint=joint,
                         push=[round(follower.push[i], 1) for i in range(7)],
                         target=[round(out[i] - start[i], 2) for i in range(7)],
                         blocked=blocked[0] if follower.blocked else '', waiting=follower.waiting,
                         hard=follower.overpushed,
                         debug={'predicted': follower.last_predicted,
                                'effort': follower.last_effort, 'bias': follower.bias})
            due += CYCLE_S
            slow += time.monotonic() > due
            due = max(due, time.monotonic() - CYCLE_S)
            time.sleep(max(0, due - time.monotonic()))
        time.sleep(.2)
        q = list(map(math.degrees, a.state(a.SHM % (side, 'states'))['q']))
        ages.sort()
        emit('ended', reason=reason, joint=joint, cycles=n, skipped=skipped,
             prediction_age_s=[round(ages[len(ages) // 2], 2), round(ages[-1], 2)] if ages else None,
             telemetry=follower.telemetry,
             moved=[round(x - y, 2) for x, y in zip(q, start)], late_cycles=slow,
             held_joints_moved=round(max((abs(q[i] - start[i]) for i in others), default=0.0), 4),
             blocked=blocked[0], body_check_ms=round(max(spent) * 1000, 1) if spent else None)
        return 0
    except Exception as exc:
        emit('ended', reason=reason + ':' + type(exc).__name__ + ':' + str(exc)[:120])
        return 1


if __name__ == '__main__':
    sys.exit(main())
