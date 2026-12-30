"""Bring the Y1 arms back to the Arms down pose through position targets.

Runs inside the factory motion container at the teach card's request. It uses
the direct command buffers, not the factory planner: after hand-guiding or
playback the planner's tracked state can still be at the old pose. An arm that
is already at the target is skipped, including an arm whose control mode is
inactive; an inactive arm that is elsewhere is refused before anything moves.

The card keeps the session alive with stdin heartbeats. The end of stdin, a
signal or a missing heartbeat ends the session; the arm stays under position
control at the targets last written. One JSON event per line: ready, ended.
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
from arm_home import HOME_DEGREES
from arm_model import LEFT_ARM_JOINTS, RIGHT_ARM_JOINTS, parse_arm_urdf
from wrist_coupling import wrist_coupling_ok

ARMS = {'left': LEFT_ARM_JOINTS, 'right': RIGHT_ARM_JOINTS}
SIDES = ('left', 'right')
CYCLE_S = 0.02
HEARTBEAT_TIMEOUT_S = 1.5
ARMLINK_CYLINDER = '/dev/shm/shm_buffer_mc_lifter_joint_states'
# Estimated starting values; no dedicated Y1 measurement of these guards has been
# recorded yet. MAX_LOAD_CHANGE_NM is the only stop on hand resistance during
# home and the nine-point bias sweep.
SKIP_TOLERANCE_DEG = 0.5
FINAL_TOLERANCE_DEG = 0.5
SPEED_DEG_S = 2.0
SETTLE_S = 0.7
MAX_LAG_DEG = 1.0
MAX_LOAD_CHANGE_NM = 12.0

stop = threading.Event()


def emit(event, **fields):
    try:
        print(json.dumps({'event': event, **fields}, ensure_ascii=False), flush=True)
    except (BrokenPipeError, OSError):
        stop.set()


def read_commands(stream, stop_event, last):
    """Read the card's lines: stop ends a session, anything else is a heartbeat."""
    try:
        for line in stream:
            if line.strip().lower() == 'stop':
                break
            last[0] = time.monotonic()
    except Exception:
        pass
    stop_event.set()


def at_home(side, angles, tolerance=SKIP_TOLERANCE_DEG):
    return max(abs(a - b) for a, b in zip(angles, HOME_DEGREES[side])) <= tolerance


def select_moves(states, modes):
    """Which sides must move, and which are already at home.

    `states` maps each side to its current joint angles in degrees. A side that
    is already at home is skipped (its command mode does not matter). Any other
    side must be in position control; otherwise this refuses before moving.
    """
    moving, skipped = [], {}
    for side in SIDES:
        if at_home(side, states[side]):
            skipped[side] = 'already_home'
        elif modes[side] != [2] * 7:
            raise RuntimeError('arm_not_in_position_mode:' + side)
        else:
            moving.append(side)
    return moving, skipped


def snapshot(side):
    state = a.state(a.SHM % (side, 'states'))
    command = a.command(a.SHM % (side, 'command'))
    if state['names'] != list(ARMS[side]) or command['names'] != list(ARMS[side]):
        raise RuntimeError('joint_order_not_as_expected')
    if time.time() - state['stamp'] > .05:
        raise RuntimeError('state_stale')
    return state, command


def wait_ready(side, deadline):
    while True:
        if stop.is_set():
            raise RuntimeError('stopped')
        try:
            return a.ready(side)
        except RuntimeError as exc:
            if str(exc) not in ('another_program_is_commanding_the_arm', 'arm_not_at_its_target', 'arm_moving'):
                raise
            if time.monotonic() >= deadline:
                raise RuntimeError('arm_not_ready:' + side) from exc
            time.sleep(.05)


def lift():
    raw = a.raw(ARMLINK_CYLINDER)
    if raw[348] != 1 or not 0 <= time.time() - a.stamp(raw) < .1:
        raise RuntimeError('lift_state_unusable')
    return struct.unpack_from('<d', raw, 15776)[0]


def move_side(folder, side, start, goal, height, last_card):
    """Move one side from its current target to the home target, slowly and with checks."""
    other = 'right' if side == 'left' else 'left'
    state0, _ = snapshot(side)
    base_effort = list(state0['effort'])
    other0 = list(a.state(a.SHM % (other, 'states'))['q'])
    distance = max(abs(b - a) for a, b in zip(start, goal))
    duration = max(1.0, 1.5 * distance / SPEED_DEG_S)
    writer = a.Writer(os.path.join(folder, 'arm_link.so'), a.SHM % (side, 'command'))
    began = time.monotonic()
    due = began
    cycles = 0
    while True:
        if stop.is_set():
            return 'stopped'
        if time.monotonic() - last_card[0] > HEARTBEAT_TIMEOUT_S:
            return 'card_silent'
        elapsed = time.monotonic() - began
        fraction = min(1.0, elapsed / duration)
        eased = fraction * fraction * (3.0 - 2.0 * fraction)
        target = [a + (b - a) * eased for a, b in zip(start, goal)]
        state, _ = snapshot(side)
        angles = list(map(math.degrees, state['q']))
        lag = max(abs(a - b) for a, b in zip(angles, target))
        load = max(abs(a - b) for a, b in zip(state['effort'], base_effort))
        if lag > MAX_LAG_DEG:
            return 'arm_does_not_follow'
        if load > MAX_LOAD_CHANGE_NM:
            return 'resistance'
        if cycles % 10 == 0:
            if abs(lift() - height) > .005:
                return 'lift_moved'
            if max(abs(a - b) for a, b in zip(
                    a.state(a.SHM % (other, 'states'))['q'], other0)) > .01:
                return 'other_arm_moved'
        rc = writer.write([math.radians(v) for v in target])
        if rc < 0:
            return 'write_refused_%d' % rc
        cycles += 1
        if elapsed > duration + .2:
            break
        due += CYCLE_S
        time.sleep(max(0.0, due - time.monotonic()))
    time.sleep(SETTLE_S)
    final = list(map(math.degrees, a.state(a.SHM % (side, 'states'))['q']))
    if max(abs(a - b) for a, b in zip(final, goal)) > FINAL_TOLERANCE_DEG:
        return 'arm_did_not_reach_home'
    return 'done'


def main():
    folder = sys.argv[1]
    for sig in (signal.SIGTERM, signal.SIGINT, signal.SIGHUP):
        signal.signal(sig, lambda *_: stop.set())
    last_card = [time.monotonic()]
    threading.Thread(target=read_commands, args=(sys.stdin, stop, last_card), daemon=True).start()
    moving, skipped = [], {}
    reason = 'start_failed'
    try:
        limits, _, model = parse_arm_urdf(
            open(os.path.join(folder, 'cruzr_y1.urdf'), encoding='utf-8').read())
        states, modes = {}, {}
        for side in SIDES:
            state, command = snapshot(side)
            states[side] = list(map(math.degrees, state['q']))
            modes[side] = list(command['mode'])
        moving, skipped = select_moves(states, modes)
        for side in moving:
            wait_ready(side, time.monotonic() + 3.0)
        # Read the settled pose again after waiting for the command buffers.
        current = {}
        for side in SIDES:
            current[side] = list(map(math.degrees, a.state(a.SHM % (side, 'states'))['q']))
        height = lift()
        plan = []
        simulated = {side: list(current[side]) for side in SIDES}
        for side in moving:
            target = list(HOME_DEGREES[side])
            for joint, value in zip(ARMS[side], target):
                lo, hi = limits[joint]
                if not lo <= math.radians(value) <= hi:
                    raise RuntimeError('joint_limit:' + joint)
            start = list(simulated[side])
            previous = start
            for index in range(1, 65):
                fraction = index / 64.0
                sample = [a + (b - a) * fraction for a, b in zip(start, target)]
                if not wrist_coupling_ok(side, previous, sample):
                    raise RuntimeError('wrist_coupling_limit:' + side)
                previous = sample
            goal = {**simulated, side: target}
            model.check_path({s: list(map(math.radians, simulated[s])) for s in SIDES},
                             {s: list(map(math.radians, goal[s])) for s in SIDES}, height)
            plan.append((side, start, target))
            simulated[side] = target
        emit('ready', arms=moving, skipped=skipped)
        last_card[0] = time.monotonic()
        if not moving:
            reason = 'done'
        else:
            for side, start, target in plan:
                reason = move_side(folder, side, start, target, height, last_card)
                if reason != 'done':
                    break
        off_home = {}
        for side in SIDES:
            final = list(map(math.degrees, a.state(a.SHM % (side, 'states'))['q']))
            off_home[side] = round(max(abs(a - b) for a, b in zip(final, HOME_DEGREES[side])), 3)
        if reason == 'done' and any(v > FINAL_TOLERANCE_DEG for v in off_home.values()):
            reason = 'arm_did_not_reach_home'
        emit('ended', reason=reason, arms=moving, skipped=skipped, off_home_deg=off_home)
        return 0 if reason == 'done' else 1
    except Exception as exc:
        emit('ended', reason=reason + ':' + type(exc).__name__ + ':' + str(exc)[:120],
             arms=moving, skipped=skipped)
        return 1


if __name__ == '__main__':
    sys.exit(main())
