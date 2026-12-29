"""Score the original locomotion card using its measured gRPC timing and 1 kHz pelvis poses."""
import json
import math
from pathlib import Path
import time

import numpy as np

from lab import action, call, local_driver, physics
from prepare import SOURCES


MAX_STOP_DISPLACEMENT_M = 0.05
OBSERVE_STOP_S = 3.0
CASES = (
    ('forward', (0.2, 0, 0)), ('backward', (-0.4, 0, 0)),
    ('left', (0, 0.4, 0)), ('right', (0, -0.4, 0)),
    ('turn_left', (0, 0, 0.5)), ('turn_right', (0, 0, -0.5)),
    ('explicit_stop', (0.2, 0, 0)),
)


def wrapped(angle):
    return np.arctan2(np.sin(angle), np.cos(angle))


def wait_completion(completions, action_id, timeout=2.0):
    deadline = time.monotonic() + timeout
    while action_id not in completions and time.monotonic() < deadline:
        time.sleep(0.002)
    return completions.get(action_id, ('missing', {}))[0]


def advance(sim, command, ticks, observe=None):
    while ticks > 0:
        count = min(ticks, sim.decimation)
        sim.step(command, steps=count, observe=observe)
        ticks -= count


def capture(port, backend, completions, target, duration, manual):
    """Timestamp the request separately from controller receipt of zero."""
    with backend.lock:
        backend.events.clear()
        backend.state = 'STAND_WALK'
    result = action(port, 'move', vx=target[0], vy=target[1], vyaw=target[2],
                    duration_s=3.0 if manual else duration)
    if not result.get('success'):
        raise RuntimeError(f'Move rejected: {result}')
    with backend.lock:
        began = backend.events[0][0]
    request_time = began + duration
    if manual:
        time.sleep(max(0, request_time - time.monotonic()))
        request_time = time.monotonic()  # Includes the stop call's HTTP + gRPC latency in the displacement.
        stopped = action(port, 'stop')
        if not stopped.get('success') or stopped.get('state') != 'idle':
            raise RuntimeError(f'Explicit stop did not confirm the idle state: {stopped}')
    status = wait_completion(completions, result['action_id'], duration+2)
    with backend.lock:
        events = list(backend.events)
    if len(events) != 2 or tuple(events[0][1]) != tuple(target) or any(events[1][1]):
        raise RuntimeError(f'Expected one accepted move followed by an accepted zero: {events}')
    return events[0][1], events[1][0]-began, request_time-began, status


def stop_metrics(poses, timestep):
    """Measure maximum radial travel from the original stop position, before rounding."""
    planar = np.linalg.norm(poses[:, :2] - poses[0, :2], axis=1)
    heading = np.abs(wrapped(poses[:, 3] - poses[0, 3]))
    tail = poses[-1-round(0.5/timestep):]
    seconds = (len(tail)-1) * timestep
    return (float(np.max(planar)), float(np.max(heading)),
            float(np.linalg.norm(np.diff(tail[:, :2], axis=0), axis=1).sum() / seconds),
            float(np.abs(wrapped(np.diff(tail[:, 3]))).sum() / seconds))


def within_stop_limits(distance, yaw):
    return distance <= MAX_STOP_DISPLACEMENT_M and yaw <= 0.15


def trial(sim, port, backend, completions, name, target):
    sim.reset()
    dt = sim.model.opt.timestep
    upright = True

    def check_attitude():
        nonlocal upright
        upright = upright and sim.upright()

    advance(sim, (0, 0, 0), round(2/dt), check_attitude)
    if not upright:
        raise RuntimeError('Robot fell during the zero-command warm-up.')
    manual = name == 'explicit_stop'
    duration = 1.0 if manual else 2.0
    command, wire_s, request_s, status = capture(port, backend, completions, target, duration, manual)

    # Replay the recorded command up to its receipt timestamp. Never advance the stop origin
    # to a later resting pose. Both the request and zero receipt resolve to 1 ms or better.
    wire_tick = math.ceil(wire_s/dt)
    origin = min(wire_tick, max(0, math.floor(request_s/dt)))
    window = round(OBSERVE_STOP_S/dt)
    poses = [sim.pose()]

    def record():
        check_attitude()
        poses.append(sim.pose())

    advance(sim, command, wire_tick, record)
    advance(sim, (0, 0, 0), max(0, origin + window - wire_tick), record)
    poses = np.asarray(poses)
    displacement = sim.planar_rotation(poses[0, 3]).T @ (poses[wire_tick, :2] - poses[0, :2])
    yaw = wrapped(poses[wire_tick, 3]-poses[0, 3])
    error = np.linalg.norm(displacement - np.asarray(target[:2])*duration)
    yaw_error = abs(wrapped(yaw-target[2]*duration))
    travel, max_yaw, speed, yaw_speed = stop_metrics(poses[origin:origin+window+1], dt)
    checks = {
        'upright': upright, 'acknowledgement': status == ('cancelled' if manual else 'completed'),
        'timing': abs(wire_s-duration) <= 0.10 and abs(wire_tick*dt-duration) <= 0.10,
        'translation': bool(error <= max(0.10, 0.30*np.linalg.norm(target[:2])*duration)),
        'heading': bool(yaw_error <= max(0.13, 0.30*abs(target[2])*duration)),
        'braking': within_stop_limits(travel, max_yaw),
        'settled': speed <= 0.05 and yaw_speed <= 0.10,
    }
    return {'case': name, 'pass': all(checks.values()), 'command': list(target), 'expected_active_s': duration,
            'grpc_active_s': round(wire_s, 6), 'physics_active_s': round(wire_tick*dt, 6),
            'stop_request_s': round(request_s, 6), 'callback': status, 'dx_m': round(displacement[0], 5),
            'dy_m': round(displacement[1], 5), 'yaw_deg': round(math.degrees(yaw), 3),
            'post_stop_max_m': round(travel, 6), 'post_stop_max_deg': round(math.degrees(max_yaw), 3),
            'final_speed_m_s': round(speed, 6), 'final_yaw_rad_s': round(yaw_speed, 6), 'checks': checks}


def verify(output, baseline=False):
    sim = physics(baseline=baseline)
    rows = []
    with local_driver(0) as (port, backend, completions):
        cards = call(port, 'tools/list')['tools']
        listed = any(card['name'] == 'loco' and {'move','stop'}.issubset(
            card['inputSchema']['properties']['action']['enum']) for card in cards)
        invalid = action(port, 'move', vx=0.2, duration_s=0)
        height = action(port, 'set_height', height=0.1)
        for name, target in CASES:
            try:
                row = trial(sim, port, backend, completions, name, target)
            except (ValueError, RuntimeError) as exc:
                action(port, 'stop')
                row = {'case': name, 'pass': False, 'error': str(exc)}
            rows.append(row)
            print('PASS' if row['pass'] else 'FAIL', name, row.get('post_stop_max_m', row.get('error')), flush=True)

        with backend.lock:
            backend.reject_next_zero = True
        short = action(port, 'move', vx=0.1, duration_s=0.1)
        rejected = wait_completion(completions, short['action_id']) if 'action_id' in short else 'missing'
        action(port, 'stop')
        first = action(port, 'move', vx=0.2, duration_s=0.2)
        second = action(port, 'move', vy=0.2, duration_s=0.5)
        time.sleep(0.30)
        with backend.lock:
            still_moving = backend.command == (0, 0.2, 0)
        statuses = [wait_completion(completions, c['action_id']) for c in (first, second)]
        contracts = {'card_listed': listed, 'invalid_duration_rejected': invalid.get('success') is False,
                     'unimplemented_height_rejected': height.get('success') is False,
                     'auto_stop_rejection_reported_failed': rejected == 'failed',
                     'old_timer_did_not_stop_new_move': still_moving and statuses == ['cancelled', 'completed']}
    passed = all(row['pass'] for row in rows) and all(contracts.values())
    report = {'model': 'Adam Pro', 'commits': {k: v[1] for k, v in SOURCES.items()}, 'hardware_tested': False,
              'profile': 'previous velocity-policy stop' if baseline else 'contact-aware braking',
              'physics_dt_s': sim.model.opt.timestep, 'observation_s': OBSERVE_STOP_S,
              'stop_displacement_limit_m': MAX_STOP_DISPLACEMENT_M, 'contracts': contracts, 'cases': rows,
              'simulation_acceptance': 'PASS' if passed else 'FAIL'}
    if output:
        Path(output).write_text(json.dumps(report, indent=2, ensure_ascii=False)+'\n')
    print('SIMULATION ACCEPTANCE', report['simulation_acceptance'], flush=True)
    return 0 if passed else 1
