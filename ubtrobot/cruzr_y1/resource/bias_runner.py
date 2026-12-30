"""Measure the static torque-observer offset across shoulder pitch.

The card starts this only while both arms are at home and the workspace is
clear. One arm is raised in small steps with no hand on it; at each step the
observer prediction and the motor effort are sampled and their median
difference is recorded. The arm returns home through the same steps.

This replaces the single home-pose rest bias with a pose-dependent table. The
table is measured with the arm free and is therefore not contaminated by a
hand push.
"""
import math
import os
import signal
import statistics
import sys
import threading
import time

import armlink as a
import follow_runner
import home_runner as hr
from arm_home import HOME_DEGREES
from arm_model import LEFT_ARM_JOINTS, RIGHT_ARM_JOINTS, parse_arm_urdf

ARMS = {'left': LEFT_ARM_JOINTS, 'right': RIGHT_ARM_JOINTS}
OFFSETS = (0.0, 7.5, 15.0, 22.5, 30.0, 37.5, 45.0, 52.5, 60.0)
# Estimated static sample window; the 7.5 degree grid was chosen from the
# observed curvature of the 15 degree table rather than a formal noise study.
SAMPLE_S = 0.6


def emit(event, **fields):
    import json
    try:
        print(json.dumps({'event': event, **fields}, ensure_ascii=False), flush=True)
    except (BrokenPipeError, OSError):
        hr.stop.set()


def measure(side):
    """Median (observer prediction - effort) at the current static pose."""
    samples = []
    end = time.monotonic() + SAMPLE_S
    while time.monotonic() < end:
        state, _ = hr.snapshot(side)
        if follow_runner_observer is None or follow_runner_observer.latest is None:
            raise RuntimeError('observer_not_available')
        predicted = follow_runner_observer.latest[1]
        samples.append([p - e for e, p in zip(state['effort'], predicted)])
        time.sleep(0.02)
    if not samples:
        raise RuntimeError('no_force_samples')
    columns = list(zip(*samples))
    return [statistics.median(column) for column in columns]


follow_runner_observer = None


def main():
    global follow_runner_observer
    folder, side = sys.argv[1], sys.argv[2]
    if side not in ARMS:
        raise SystemExit('unknown side: ' + side)
    stop = threading.Event()
    hr.stop = stop
    follow_runner.stop = stop
    for sig in (signal.SIGTERM, signal.SIGINT, signal.SIGHUP):
        signal.signal(sig, lambda *_: stop.set())
    last_card = [time.monotonic()]
    threading.Thread(target=hr.read_commands, args=(sys.stdin, stop, last_card),
                     daemon=True).start()
    rows = []
    reason = 'start_failed'
    try:
        limits, _, model = parse_arm_urdf(
            open(os.path.join(folder, 'cruzr_y1.urdf'), encoding='utf-8').read())
        state, _ = hr.snapshot(side)
        angles = list(map(math.degrees, state['q']))
        if max(abs(a - b) for a, b in zip(angles, HOME_DEGREES[side])) > 0.5:
            raise RuntimeError('arm_not_at_home')
        height = hr.lift()

        names = ARMS[side]
        observer = follow_runner.Observer(list(names))
        follow_runner_observer = observer
        observer.start()
        waited = time.monotonic()
        while observer.latest is None and time.monotonic() - waited < 4 and not observer.error:
            time.sleep(0.02)
        if observer.latest is None:
            raise RuntimeError('observer_not_available:' + (observer.error or 'timeout'))

        sign = 1.0 if side == 'left' else -1.0
        current = list(HOME_DEGREES[side])
        emit('ready', side=side)
        for offset in OFFSETS:
            target = list(HOME_DEGREES[side])
            target[0] += sign * offset
            for joint, value in zip(names, target):
                lo, hi = limits[joint]
                if not lo <= math.radians(value) <= hi:
                    raise RuntimeError('joint_limit:' + joint)
            if offset:
                reason = hr.move_side(folder, side, current, target, height, last_card)
                if reason != 'done':
                    raise RuntimeError('move_' + reason)
                current = target
            bias = measure(side)
            now, _ = hr.snapshot(side)
            pitch = math.degrees(now['q'][0])
            rows.append({'pitch_deg': round(pitch, 4),
                         'bias_nm': [round(value, 6) for value in bias]})
            emit('sample', side=side, pitch_deg=round(pitch, 4),
                 bias_nm=[round(value, 6) for value in bias])
            if stop.is_set():
                raise RuntimeError('stopped')

        for offset in OFFSETS[-2::-1]:
            target = list(HOME_DEGREES[side])
            target[0] += sign * offset
            reason = hr.move_side(folder, side, current, target, height, last_card)
            if reason != 'done':
                raise RuntimeError('return_' + reason)
            current = target
        reason = 'done'
        emit('ended', reason=reason, side=side, rows=rows)
        return 0
    except Exception as exc:
        emit('ended', reason=reason + ':' + type(exc).__name__ + ':' + str(exc)[:120],
             side=side, rows=rows)
        return 1
    finally:
        stop.set()


if __name__ == '__main__':
    sys.exit(main())
