"""Standalone timing benchmark. No SDK, ROS, network or physical publisher."""

import argparse
import gc
import json
import math
import sys
import threading
import time
from collections import defaultdict
from pathlib import Path
from time import monotonic_ns as now
from types import SimpleNamespace as NS


def summarize(samples):
    values = sorted(samples)
    return {
        "n": len(values),
        "min": round(values[0] / 1e6, 3),
        **{
            name: round(values[math.ceil(len(values) * p) - 1] / 1e6, 3)
            for name, p in (("p50", 0.50), ("p95", 0.95), ("p99", 0.99), ("p999", 0.999), ("max", 1.0))
        },
    }


def controller(keys, seq, x, scenario):
    demo = scenario == "demo"
    finish = demo and seq >= 290
    held = seq >= 90 and not (demo and (160 <= seq < 190 or seq >= 280))
    # Open both grips briefly every 15 seconds, without a second X+A.
    if scenario == "input-jitter" and 154 <= seq < 164:
        held = False
    if scenario in ("site", "field") and seq >= 90 + 15 * 72 and (seq - 90) % (15 * 72) < 18:
        held = False
    position = [x, 0.0, 0.0]
    if keys == "ab" and scenario in ("shoulder-lag", "motor-stall"):
        # Large forward reach along a right shoulder pitch arc, then return.
        u = max(0, min(1, (seq - 108) / 36, (288 - seq) / 36))
        position = [0.225 * u, 0.026 * u, 0.071 * u]
    return dict(
        position=position,
        orientation_xyzw=[0.0, 0.0, 0.0, 1.0],
        tracked=True,
        grip=float(held),
        trigger=0.0,
        controls={
            "buttons": {
                b: dict(available=True, pressed=(seq < 80 and b in "xa") or (finish and b in "yb"))
                for b in keys
            }
        },
    )


def run(seconds, busy_ms, scenario):
    # This process loads only the driver classes. Never import main.py, ROS or the SDK.
    sys.modules["pndbotics_sdk_py"] = sys.modules["rclpy"] = None
    sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
    import device
    from adam_teleop_motion import Motion
    from teleop_control import TeleopControl, wire

    if device.HAS_ROS2 or device.HAS_PND_SDK:
        raise RuntimeError("run in a fresh Python interpreter")
    stats = defaultdict(list)
    demo = scenario == "demo"
    if demo and seconds < 4:
        raise ValueError("demo needs at least 4 seconds")
    events = []
    unexpected_holds = 0
    # Six slow jobs in each 25, including a consecutive pair. The device
    # supplied aggregate counters, not a sequence of individual durations.
    slow_ms = {4: 31, 5: 34, 9: 21, 13: 26, 18: 40, 23: 23}
    changes = []
    errors = []
    gc_start = 0

    def collection(phase, info):
        nonlocal gc_start
        if phase == "start":
            gc_start = now()
        elif gc_start:
            stats["gc"].append(now() - gc_start)

    gc.callbacks.append(collection)
    q = [0.0] * 17 + [-0.05, 0.0, 0.0, -0.36, 0.0, 0.0, 0.0] * 2
    previous_target = tuple(q[17:])
    motors = [NS(state=0, q=x, dq=0.0) for x in q]

    # Model the feedback producer on its own clock. Freeze the tick and
    # its timestamp together, independently of DDS latency or missed slots.
    progress = 0
    observed = None
    stalled = restored = False
    loaded = scenario != "steady"
    site = scenario in ("input-jitter", "site", "shoulder-lag", "motor-stall", "tracking-jump")
    shoulder = []
    steps = []
    origin = now()

    def read():
        nonlocal progress, stalled, observed
        index = len(stats["writes"])
        t = now()
        if scenario == "writer-stall" and index == 21 and not stalled:
            stalled = True
            time.sleep(0.021)
        if not loaded:
            progress = t - 35_000_000
        elif restored or scenario != "feedback-loss" or index < 21:
            phase = (t - origin) % 620_000_000
            freeze = phase if phase < (94_799_000 if site else 106_649_000) else 0
            progress = t - 8_253_000 - freeze
        if scenario == "tracking-jump" and index == 21 and not stalled:
            stalled = True
            motors[24].q = previous_target[7] + 0.1945130866465217
        tick = progress // 1_000_000
        if observed is None or observed.tick != tick:
            observed = NS(tick=tick, motor_state=[NS(**vars(m)) for m in motors])
        return observed, progress / 1e9

    def record_cycle():
        stats["cycle_cpu"].append(time.thread_time_ns() - cpu)
        stats["cycle"].append(now() - started)

    def write(cmd):
        t = now()
        record_cycle()
        stats["writes"].append(t)
        for i, (m, target) in enumerate(zip(motors, cmd.motor_cmd)):
            # Synthetic lag and load bias. These are not identified motor parameters.
            delta = 0.35 * (target.q - m.q)
            if i == 24 and site:
                delta = 0.16 * (target.q + 0.012 - m.q)
                if scenario == "shoulder-lag":
                    delta = 0.08 * (target.q + 0.045 - m.q)
                elif scenario == "motor-stall" and len(stats["writes"]) >= 10:
                    delta = 0
            m.q += delta
            m.dq = delta / 0.02
        spike = loaded and len(stats["writes"]) % 17 == 0
        time.sleep((0.0136 if site else 0.016383) if spike else 0.00025)
        stats["fake_send"].append(now() - t)
        return True

    device.pnd_adam_msg_dds__LowCmd_ = lambda n: NS(motor_cmd=[NS() for _ in range(n)])
    wire.host_clock_id = lambda: "benchmark"
    arm = device.ArmControlPlugin({}, "", None, dds_lowcmd_pub=NS(IsMatched=lambda: True, Write=write))
    arm._state_ready.set()
    arm._hold_q = q.copy()
    feedback = NS(servo_feedback=read, set_servo_active=lambda active: None)
    card = TeleopControl(
        True,
        arm,
        None,
        feedback,
        NS(power_ready=lambda: True),
        link_factory=lambda *args: NS(close=lambda: None),
    )
    card.dispatch(
        "config",
        {"allow_full_body_hold": True, "position_scale": 0.55, "wrist_scale": 0, "max_grip_percent": 0},
    )
    tick = arm._write_command
    started = cpu = previous = 0

    # Observe the actual writer thread, including wake-up and rejected cycles.
    wait = arm._stop_event.wait
    sample = card.sample_locked
    check = card.before_write_locked

    def measured_wait(delay):
        due = now() + round(delay * 1e9)
        stopped = wait(delay)
        if card.q is not None and not done.is_set():
            stats["wake_late"].append(max(0, now() - due))
        return stopped

    def measured_sample(*args, **kwargs):
        if card.q is not None and not done.is_set():
            stats["to_sample"].append(now() - started)
        return sample(*args, **kwargs)

    def measured_check(lock_ns):
        if not done.is_set():
            stats["prewrite_lock"].append(lock_ns)
        return check(lock_ns)

    arm._stop_event.wait = measured_wait
    card.sample_locked = measured_sample
    card.before_write_locked = measured_check

    def measured_tick(dt):
        nonlocal started, cpu, previous, previous_target
        started, cpu = now(), time.thread_time_ns()
        before = len(stats["writes"])
        issued_at = tick(dt)
        elapsed_cpu = time.thread_time_ns() - cpu
        if card.q is not None and not done.is_set():
            stats["writer_cpu"].append(elapsed_cpu)
            if previous:
                stats["writer_period"].append(started - previous)
            previous = started
            if len(stats["writes"]) == before:
                record_cycle()  # Include a failed tick even without a DDS call.
                if before:
                    stats["unwritten_age"].append(now() - stats["writes"][-1])
            stats["writer"].append(now() - started)
            if card.writes > before:
                receipt = card.latest_output
                target = receipt["target_q"]
                measured = receipt["measured_q"]
                errors.append(max(abs(a - b) for a, b in zip(measured, previous_target)))
                steps.append(max(abs(a - b) for a, b in zip(target, previous_target)))
                shoulder.append((target[7], measured[7]))
                left = target[:7] != previous_target[:7]
                right = target[7:] != previous_target[7:]
                if (left or right) and not receipt["releasing"]:
                    issued = stats["writes"][-1]
                    changes.append((issued, left, right, receipt["generation"]))
                    source = start + round(receipt["sequence"] * 1e9 / 72)
                    stats["source_to_write"].append(issued - source)
                    stats["source_to_receipt"].append(receipt["monotonic_ns"] - source)
                previous_target = target
        return issued_at

    done = threading.Event()
    arm._write_command = measured_tick
    result = card.dispatch("start", {"input_topic": wire.COMMAND_TOPIC})
    if result["state"] != "running":
        raise RuntimeError(result)
    solve = Motion.step

    def measured_step(*args):
        t, c = now(), time.thread_time_ns()
        # Inject wall time, not CPU work. This models a scheduling stall,
        # without claiming to reproduce a particular OS/GIL wait mechanism.
        count = len(stats["ik_wall"])
        if (scenario == "ik-stall" and count % 50 == 20) or (scenario == "continuous" and count >= 20):
            time.sleep(0.020177)
        if site and count % 8 == 4:
            time.sleep(0.035943)
        if scenario == "field" and count % 25 in slow_ms:
            time.sleep(slow_ms[count % 25] / 1000)
        if scenario == "worker-hang" and count == 20:
            done.wait()  # No completion until the test observes the release.
        if scenario == "expired-results" and count >= 20:
            time.sleep(0.065)
        out = solve(*args)
        stats["ik_cpu"].append(time.thread_time_ns() - c)
        stats["ik_wall"].append(now() - t)
        return out

    Motion.step = measured_step

    def busy():
        while not done.is_set():
            t = now()
            while now() - t < busy_ms * 1e6:
                pass
            done.wait(0.004)

    def display():
        while not done.wait(0.1):
            card.feedback(card.token)

    threading.Thread(target=display, daemon=True).start()
    start = now()
    try:
        for n in range(int((seconds + 1.25) * 72)):
            if n == 99 and busy_ms:
                for _ in range(2):
                    threading.Thread(target=busy, daemon=True).start()
            stamp = start + round(n * 1e9 / 72)
            time.sleep(max(0, (stamp - now()) / 1e9))
            if scenario == "input-loss" and n == 126:
                time.sleep(0.160)
                break
            if scenario == "input-jitter" and 130 <= n < 134:
                continue  # 69.44 ms between producer timestamps.
            # Two missing arrivals at 72 Hz yield a 41.7 ms gap.
            if site and n > 100 and n % 37 == 1:
                continue
            if loaded and not site and n > 100 and n % 37 in (1, 2):
                continue
            x = 0.036 * math.sin((n - 90) * 0.016)
            if scenario == "steady" and (n - 90) % 4320 < 720:
                x = 0.0  # Ten seconds still at the start of each minute.
            right_x = 0.03 * math.sin((n - 90) * 0.019) if scenario in ("field", "site") else x
            data = json.dumps(
                dict(
                    schema=wire.COMMAND_SCHEMA,
                    kind="input",
                    instance_id="pico",
                    device_id="hmd",
                    sequence=n,
                    connection_epoch=1,
                    space_epoch=1,
                    clock_id="benchmark",
                    received_monotonic_ns=stamp,
                    source_monotonic_ns=stamp,
                    tracking_frame=wire.TRACKING_FRAME,
                    head_reference=dict(
                        tracked=True, position=[0.0, 0.0, 0.0], orientation_xyzw=[0.0, 0.0, 0.0, 1.0]
                    ),
                    left=controller("xy", n, x, scenario),
                    right=controller("ab", n, right_x, scenario),
                )
            )
            t = now()
            stats["schedule"].append(t - stamp)
            card.receive(card.token, data)
            stats["callback"].append(now() - t)
            if demo or scenario in ("field", "site", "input-jitter"):
                with card.lock:
                    phase = card._phase()
                if not events or events[-1] != phase:
                    events.append(phase)
                    if phase == "hold" and scenario in ("field", "site"):
                        if n < 90 + 15 * 72 or (n - 90) % (15 * 72) >= 18:
                            unexpected_holds += 1
            if card.fault or card.release_ns is not None:
                break
    finally:
        done.set()
        gc.callbacks.remove(collection)
        # Snapshot before shutdown. Test the first explicit stop with the
        # simulated writer still running, outside the measurement window.
        with card.lock:
            info = card.info()
            measured = {k: list(v) for k, v in stats.copy().items()}
            changes = list(changes)
            errors = list(errors)
            shoulder = list(shoulder)
            steps = list(steps)
        stop = card.dispatch("stop", {})
        recovered = None
        if stop["release_uncertain"]:
            # Recovery only in this offline fixture, with fresh stationary feedback.
            for m in motors:
                m.dq = 0.0
            restored = True
            recovered = card.dispatch("stop", {})
        Motion.step = solve
        arm._stop_event.set()
        arm._thread.join(1.0)
    stats = measured
    writes = stats.pop("writes", [])[: info["writes"]]
    if len(writes) > 1:
        stats["period"] = [b - a for a, b in zip(writes, writes[1:])]
    gaps = list(stats.get("period", []))
    # A release can itself stall after the input producer has already
    # stopped. Count the rejected boundary once, even without a DDS call.
    stall = next(
        (
            r["last_limit"]
            for r in (info, stop)
            if r.get("last_limit") and r["last_limit"]["reason"] == "write_loop_stalled"
        ),
        None,
    )
    if stall:
        gaps.append(stall["gap_ms"] * 1e6)
    stats["period_including_stall"] = gaps
    duration = (writes[-1] - writes[0]) / 1e9 if len(writes) > 1 else 0
    if len(changes) > 1:
        stats["motion_gap"] = [b[0] - a[0] for a, b in zip(changes, changes[1:])]
        stats["engaged_motion_gap"] = [b[0] - a[0] for a, b in zip(changes, changes[1:]) if a[3] == b[3]]
    motion_span = (changes[-1][0] - changes[0][0]) / 1e9 if len(changes) > 1 else 0
    expected_release = {
        "input-loss": "input_stale",
        "motor-stall": "tracking_stalled",
        "demo": "operator_finish",
        "worker-hang": "ik_worker_timeout",
        "expired-results": "ik_no_valid_result",
    }
    expected_fault = {"feedback-loss": "stale_lowstate", "tracking-jump": "tracking_error"}.get(scenario)
    unexpected_release = info["last_release_reason"] not in (
        None,
        expected_release.get(scenario),
        expected_fault,
    ) or (info["phase"] == "fault" and info["reason"] != expected_fault)
    expected_loss = scenario in expected_release or expected_fault is not None
    unplanned_reset = not expected_loss and (not info["mapped"] or info["mapping_epoch"] != 1)

    def hz(n):
        return round(n / duration, 2) if duration else None

    if expected_fault:
        passed = (
            info["reason"] == expected_fault
            and stop["release_uncertain"]
            and not recovered["reserved"]
            and recovered["terminal_written"]
        )
    elif scenario in expected_release:
        passed = info["last_release_reason"] == expected_release[scenario] and not stop["release_uncertain"]
        if demo:
            passed = passed and events == ["ready", "active", "hold", "active", "hold", "releasing"]
    else:
        passed = (
            info["phase"] == "active"
            and not (scenario == "steady" and seconds > 12 and not changes)
            and len(writes) > 1
            and not stop["release_uncertain"]
            and (not info.get("ik_stats") or info["ik_stats"]["applied"] > 0)
        )
    if scenario == "input-jitter":
        passed = (
            passed
            and events == ["ready", "active", "hold", "active"]
            and info["mapping_epoch"] == 1
            and info["input_stats"]["timeouts"] == 1
            and len({c[3] for c in changes}) == 2
        )
    if scenario == "shoulder-lag":
        passed = passed and min(a for a, b in shoulder) < -0.20 and shoulder[-1][0] > -0.10
    if scenario in ("field", "site"):
        # A changed target in each engaged segment, not just keepalive writes.
        segments = {c[3] for c in changes}
        expected_regrips = sum(1 for i in range(15, int(seconds) + 1, 15) if i + 0.5 < seconds)
        passed = (
            passed
            and not unplanned_reset
            and not unexpected_release
            and not unexpected_holds
            and not info["input_stats"]["timeouts"]
            and events.count("hold") == expected_regrips
            and events.count("active") == expected_regrips + 1
            and len(segments) == expected_regrips + 1
            and all({c[3] for c in changes if c[side]} == segments for side in (1, 2))
            and motion_span >= min(60, seconds - 0.5)
        )
    print(
        json.dumps(
            dict(
                scenario=scenario,
                passed=passed,
                events=events,
                mapping_epoch=info["mapping_epoch"],
                unexpected_releases=int(unexpected_release),
                unexpected_mapping_losses=int(unplanned_reset),
                busy_threads=2 if busy_ms else 0,
                release_events=(recovered or stop).get("release_events", []),
                motion_span_s=round(motion_span, 3),
                motion_updates=len(changes),
                still_updates=sum(c[0] < start + 11_250_000_000 for c in changes)
                if scenario == "steady"
                else None,
                max_step_rad=max(steps, default=0),
                shoulder_pitch_min_rad=[min(col) for col in zip(*shoulder)],
                motion_hz=hz(len(changes)),
                left_hz=hz(sum(c[1] for c in changes)),
                right_hz=hz(sum(c[2] for c in changes)),
                tracking_error_rad=dict(
                    max=round(max(errors), 6), p99=round(sorted(errors)[math.ceil(len(errors) * 0.99) - 1], 6)
                )
                if errors
                else None,
                # Older drivers round 60.0004 ms to 60.000 in the error payload.
                gaps_over_ms={
                    limit: sum(v > limit * 1e6 for v in stats.get("period", ())) + int(stall is not None)
                    for limit in (40, 60)
                },
                normal_stop_ok=info["phase"] == "active"
                and not stop["reserved"]
                and stop["terminal_written"]
                and not stop["release_uncertain"],
                active_span_s=round(duration, 3),
                send_hz=round((len(writes) - 1) / duration, 2) if duration else None,
                over_budget={
                    key: sum(v > 20_000_000 for v in stats.get(key, ()))
                    for key in ("cycle", "ik_wall", "writer", "period")
                },
                unexpected_holds=unexpected_holds,
                unexpected_interruptions=int(info["phase"] != "active" and not expected_loss)
                + unexpected_holds,
                terminal_written=stop.get("terminal_written"),
                last_limit=info.get("last_limit"),
                stop_reason=stop["reason"],
                stop_error=stop.get("error"),
                restored_release=not recovered["reserved"] if recovered else None,
                busy_ms=busy_ms,
                faults=int(info["phase"] == "fault" or stop["phase"] == "fault"),
                stop_limit=stop.get("last_limit"),
                deadline_faults=int(bool(stall) or info["reason"] == "control_deadline_exceeded"),
                release_uncertain=stop["release_uncertain"],
                first_fault=stop.get("first_fault"),
                release_reason=info["last_release_reason"],
                ik_stats=info.get("ik_stats"),
                peaks=info["cycle_peaks_ms"],
                phase=info["phase"],
                reason=info["reason"],
                writes=len(writes),
                input_stats=info["input_stats"],
                last_deadline=info.get("last_deadline"),
                timing_ms={k: summarize(v) for k, v in stats.items() if v},
            ),
            indent=2,
        )
    )
    return passed


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seconds", type=float, default=10.0)
    parser.add_argument("--busy-ms", type=int, choices=[0, 2, 4], default=0)
    parser.add_argument(
        "--scenario",
        choices=[
            "steady",
            "loaded",
            "field",
            "site",
            "shoulder-lag",
            "motor-stall",
            "tracking-jump",
            "worker-hang",
            "expired-results",
            "ik-stall",
            "continuous",
            "demo",
            "writer-stall",
            "input-loss",
            "input-jitter",
            "feedback-loss",
        ],
        default="steady",
        help="All non-steady runs include DDS spikes and feedback jitter.",
    )
    args = parser.parse_args()
    sys.exit(0 if run(args.seconds, args.busy_ms, args.scenario) else 1)
