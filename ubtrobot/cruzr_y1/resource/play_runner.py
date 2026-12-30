"""One trajectory playback on the motion board, started by the teach card.

Runs inside the factory motion container. It reads the trajectory the card
uploaded, checks limits, wrist coupling and the whole path, requires both arms
to be ready, then writes position targets at the recorded speed. The card
keeps the session alive with stdin lines; a missing heartbeat, the end of
stdin or a signal ends it. The last targets stay in place under position
control after it ends.

One JSON event per line on stdout: ready, ended.
"""
import json
import math
import os
import signal
import struct
import sys
import threading
import time

import armlink as a
from arm_model import LEFT_ARM_JOINTS, RIGHT_ARM_JOINTS, parse_arm_urdf
from wrist_coupling import wrist_coupling_ok

CYCLE_S = 0.02
HEARTBEAT_TIMEOUT_S = 1.5
ARMLINK_CYLINDER = '/dev/shm/shm_buffer_mc_lifter_joint_states'
# Estimated starting values; the playback guards have not been separately
# measured on the Y1.
MAX_GAP_MS = 150
TOLERANCE_DEG = 0.5
MAX_LAG_DEG = 4.0
SETTLE_S = 0.5
ARMS = {'left': LEFT_ARM_JOINTS, 'right': RIGHT_ARM_JOINTS}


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


def read_trajectory(path, urdf_text, share):
    record = json.loads(open(path, encoding='utf-8').read())
    arms = tuple(record.get('arms') or ())
    if not arms or any(arm not in ARMS for arm in arms) or len(set(arms)) != len(arms):
        raise RuntimeError('invalid_arms')
    if record.get('angle_unit') != 'deg' or record.get('joint_names') != {
            arm: list(ARMS[arm]) for arm in arms}:
        raise RuntimeError('unknown_joint_order_or_units')
    points, times = record.get('points'), record.get('times_ms')
    if not isinstance(points, list) or not isinstance(times, list) or len(points) < 2 \
            or len(points) != len(times):
        raise RuntimeError('invalid_trajectory_shape')
    velocities = {}
    limits, _, model = parse_arm_urdf(urdf_text, velocity_limits=velocities)
    for i, (point, stamp) in enumerate(zip(points, times)):
        if type(stamp) is not int or (stamp != 0 if i == 0 else not 0 < stamp - times[i - 1] <= MAX_GAP_MS):
            raise RuntimeError('invalid_trajectory_time')
        if not isinstance(point, dict) or set(point) != set(arms):
            raise RuntimeError('invalid_trajectory_shape')
        for arm in arms:
            if not isinstance(point[arm], list) or len(point[arm]) != 7:
                raise RuntimeError('invalid_joint_count')
            for joint, value in zip(ARMS[arm], point[arm]):
                lo, hi = limits[joint]
                if type(value) not in (float, int) or not math.isfinite(value) \
                        or not lo <= math.radians(value) <= hi:
                    raise RuntimeError('joint_limit:' + joint)
    duration = times[-1] / 1000
    declared = record.get('duration_s', duration)
    if type(declared) not in (int, float) or declared != duration:
        raise RuntimeError('trajectory_duration_mismatch')
    source = record.get('source_times_ms')
    if source is not None and (
            not isinstance(source, list) or len(source) != len(points)
            or any(type(t) not in (int, float) or not math.isfinite(t) for t in source) or source[0] != 0
            or any(not 0 < b - a <= MAX_GAP_MS for a, b in zip(source, source[1:]))):
        raise RuntimeError('invalid_trajectory_source_time')
    measured = times if source is None else source
    for i in range(1, len(points)):
        dt = (measured[i] - measured[i - 1]) / 1000
        shortest = min(dt, (times[i] - times[i - 1]) / 1000)
        for arm in arms:
            if not wrist_coupling_ok(arm, points[i - 1][arm], points[i][arm]):
                raise RuntimeError('wrist_coupling_limit:%s:point=%d' % (arm, i))
            for j, joint in enumerate(ARMS[arm]):
                delta = math.radians(points[i][arm][j] - points[i - 1][arm][j])
                if abs(delta) * max(1.0, share) > velocities[joint] * shortest:
                    raise RuntimeError('joint_velocity_limit:%s:point=%d' % (joint, i))
    return arms, points, times, duration, model


def main():
    folder, speed, path = sys.argv[1], float(sys.argv[2]), sys.argv[3]
    for sig in (signal.SIGTERM, signal.SIGINT, signal.SIGHUP):
        signal.signal(sig, lambda *_: stop.set())
    last_card = [time.monotonic()]
    threading.Thread(target=read_commands, args=(sys.stdin, stop, last_card), daemon=True).start()
    reason = 'start_failed'
    try:
        urdf_text = open(os.path.join(folder, 'cruzr_y1.urdf'), encoding='utf-8').read()
        arms, points, times, duration, model = read_trajectory(path, urdf_text, speed)
        try:
            os.remove(path)
        except OSError:
            pass

        def lift():
            b = a.raw(ARMLINK_CYLINDER)
            if b[348] != 1 or not 0 <= time.time() - a.stamp(b) < .1:
                raise RuntimeError('lift_state_unusable')
            return struct.unpack_from('<d', b, 15776)[0]

        states = {}
        for side in ('left', 'right'):
            s, _ = a.ready(side)
            if s['names'] != list(ARMS[side]):
                raise RuntimeError('joint_order_not_as_expected')
            states[side] = list(map(math.degrees, s['q']))
        for arm in arms:
            if max(abs(a - b) for a, b in zip(states[arm], points[0][arm])) > TOLERANCE_DEG:
                raise RuntimeError('start_pose_mismatch')
        height = lift()
        start_other = {side: list(states[side]) for side in ('left', 'right')}
        # The whole way is checked before a target is written.
        for point in points:
            now = {side: list(states[side]) for side in ('left', 'right')}
            goal = {side: (list(point[side]) if side in arms else now[side]) for side in ('left', 'right')}
            try:
                model.check_path({side: list(map(math.radians, v)) for side, v in now.items()},
                                 {side: list(map(math.radians, v)) for side, v in goal.items()}, height)
            except ValueError as exc:
                raise RuntimeError('move_not_made:' + str(exc)[:160])
            for arm in arms:
                states[arm] = list(point[arm])
        # Restore the live pose; the path check above was on the targets.
        for side in ('left', 'right'):
            states[side] = list(start_other[side])
        writers = {arm: a.Writer(os.path.join(folder, 'arm_link.so'), a.SHM % (arm, 'command'))
                   for arm in arms}
        emit('ready', arms=list(arms), duration_s=duration, speed_share=speed)
        last_card[0] = time.monotonic()
        started = time.monotonic()
        total = duration / speed
        close = SETTLE_S
        index = 0
        cycles = late_cycles = 0
        due = time.monotonic()
        while True:
            if stop.is_set():
                reason = 'stopped'
                break
            if time.monotonic() - last_card[0] > HEARTBEAT_TIMEOUT_S:
                reason = 'card_silent'
                break
            elapsed = time.monotonic() - started
            target_ms = min(elapsed, total) * speed * 1000
            while index + 1 < len(times) and times[index + 1] <= target_ms:
                index += 1
            if index + 1 >= len(times):
                target = {arm: list(points[-1][arm]) for arm in arms}
            else:
                fraction = (target_ms - times[index]) / (times[index + 1] - times[index])
                target = {arm: [a + (b - a) * fraction for a, b in zip(points[index][arm], points[index + 1][arm])]
                          for arm in arms}
            live = {side: a.state(a.SHM % (side, 'states')) for side in ('left', 'right')}
            for side, state in live.items():
                if state['names'] != list(ARMS[side]):
                    raise RuntimeError('joint_order_not_as_expected')
                if time.time() - state['stamp'] > .05:
                    reason = 'state_stale'
                    break
            if reason != 'start_failed':
                break
            current = {side: list(map(math.degrees, state['q'])) for side, state in live.items()}
            lag = max((abs(current[arm][j] - target[arm][j]) for arm in arms for j in range(7)), default=0.0)
            if lag > MAX_LAG_DEG:
                reason = 'arm_does_not_follow'
                break
            if cycles % 10 == 0:
                if abs(lift() - height) > .005:
                    reason = 'lift_moved'
                    break
                for arm in ('left', 'right'):
                    if arm not in arms and max(abs(x - y) for x, y in zip(current[arm], start_other[arm])) > .01:
                        reason = 'other_arm_moved'
                        break
                if reason == 'other_arm_moved':
                    break
            for arm in arms:
                rc = writers[arm].write([math.radians(v) for v in target[arm]])
                if rc < 0:
                    reason = 'write_refused_%d' % rc
                    break
            if reason.startswith('write_refused_'):
                break
            cycles += 1
            if elapsed >= total:
                if lag <= TOLERANCE_DEG:
                    reason = 'done'
                    break
                if elapsed >= total + close:
                    reason = 'arm_does_not_reach'
                    break
            due += CYCLE_S
            late_cycles += time.monotonic() > due
            due = max(due, time.monotonic() - CYCLE_S)
            time.sleep(max(0, due - time.monotonic()))
        final = {arm: list(map(math.degrees, a.state(a.SHM % (arm, 'states'))['q'])) for arm in arms}
        emit('ended', reason=reason, cycles=cycles, late_cycles=late_cycles,
             moved={arm: [round(x - y, 2) for x, y in zip(final[arm], start_other[arm])] for arm in arms})
        return 0
    except Exception as exc:
        emit('ended', reason=reason + ':' + type(exc).__name__ + ':' + str(exc)[:160])
        return 1


if __name__ == '__main__':
    raise SystemExit(main())
