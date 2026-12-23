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
            for name, p in (("p50", 0.50), ("p95", 0.95), ("p99", 0.99), ("max", 1.0))
        },
    }


def controller(keys, seq, x, demo):
    finish = demo and seq >= 290
    held = seq >= 90 and not (demo and (160 <= seq < 190 or seq >= 280))
    return dict(
        position=[x, 0.0, 0.0],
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
    gc_start = 0

    def collection(phase, info):
        nonlocal gc_start
        if phase == "start":
            gc_start = now()
        elif gc_start:
            stats["gc"].append(now() - gc_start)

    gc.callbacks.append(collection)
    q = [0.0] * 17 + [-0.05, 0.0, 0.0, -0.36, 0.0, 0.0, 0.0] * 2
    motors = [NS(state=0, q=x, dq=0.0) for x in q]

    # Model the feedback producer on its own clock. Freeze the tick and
    # its timestamp together, independently of DDS latency or missed slots.
    progress = 0
    stalled = restored = False
    loaded = scenario != "steady"
    origin = now()

    def read():
        nonlocal progress, stalled
        index = len(stats["writes"])
        t = now()
        if scenario == "writer-stall" and index == 21 and not stalled:
            stalled = True
            time.sleep(0.021)
        if not loaded:
            progress = t - 35_000_000
        elif restored or scenario != "feedback-loss" or index < 21:
            phase = (t - origin) % 620_000_000
            freeze = phase if phase < 106_649_000 else 0
            progress = t - 8_253_000 - freeze
        return NS(tick=progress // 1_000_000, motor_state=motors), progress / 1e9

    def record_cycle():
        stats["cycle_cpu"].append(time.thread_time_ns() - cpu)
        stats["cycle"].append(now() - started)

    def write(cmd):
        record_cycle()
        t = now()
        stats["writes"].append(t)
        for m, target in zip(motors, cmd.motor_cmd):
            m.q += 0.35 * (target.q - m.q)  # First-order lag, never snap to target.
        spike = loaded and len(stats["writes"]) % 17 == 0
        time.sleep(0.016383 if spike else 0.00025)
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

    def measured_tick(dt):
        nonlocal started, cpu, previous
        started, cpu = now(), time.thread_time_ns()
        before = len(stats["writes"])
        issued_at = tick(dt)
        if card.q is not None and not done.is_set():
            if previous:
                stats["writer_period"].append(started - previous)
            previous = started
            if len(stats["writes"]) == before:
                record_cycle()  # Include a failed tick even without a DDS call.
            stats["writer"].append(now() - started)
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
                time.sleep(0.100)
                break
            # Two missing arrivals at 72 Hz yield a 41.7 ms gap.
            if loaded and n > 100 and n % 37 in (1, 2):
                continue
            x = 0.036 * math.sin((n - 90) * 0.016)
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
                    left=controller("xy", n, x, demo),
                    right=controller("ab", n, x, demo),
                )
            )
            t = now()
            stats["schedule"].append(t - stamp)
            card.receive(card.token, data)
            stats["callback"].append(now() - t)
            if demo:
                with card.lock:
                    phase = card._phase()
                if not events or events[-1] != phase:
                    events.append(phase)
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
        stop = card.dispatch("stop", {})
        recovered = None
        if scenario == "feedback-loss" and stop["release_uncertain"]:
            restored = True
            recovered = card.dispatch("stop", {})
        Motion.step = solve
        arm._stop_event.set()
        arm._thread.join(1.0)
    stats = measured
    writes = stats.pop("writes", [])[: info["writes"]]
    if len(writes) > 1:
        stats["period"] = [b - a for a, b in zip(writes, writes[1:])]
    duration = (writes[-1] - writes[0]) / 1e9 if len(writes) > 1 else 0
    expected_release = {"input-loss": "input_stale", "demo": "operator_finish", "continuous": "ik_stalled"}
    if scenario == "feedback-loss":
        passed = (
            info["reason"] == "stale_lowstate" and stop["release_uncertain"] and not recovered["reserved"]
        )
    elif scenario in expected_release:
        passed = info["last_release_reason"] == expected_release[scenario] and not stop["release_uncertain"]
        if demo:
            passed = passed and events == ["ready", "active", "hold", "active", "hold", "releasing"]
    else:
        passed = (
            info["phase"] == "active"
            and len(writes) > 1
            and not stop["release_uncertain"]
            and (not info.get("ik_stats") or info["ik_stats"]["applied"] > 0)
        )
    print(
        json.dumps(
            dict(
                scenario=scenario,
                passed=passed,
                events=events,
                active_span_s=round(duration, 3),
                send_hz=round((len(writes) - 1) / duration, 2) if duration else None,
                over_budget={
                    key: sum(v > 20_000_000 for v in stats[key])
                    for key in ("cycle", "ik_wall", "writer", "period")
                },
                unexpected_interruptions=int(
                    info["phase"] != "active" and scenario not in (*expected_release, "feedback-loss")
                ),
                terminal_written=stop.get("terminal_written"),
                last_limit=info.get("last_limit"),
                stop_reason=stop["reason"],
                stop_error=stop.get("error"),
                restored_release=not recovered["reserved"] if recovered else None,
                busy_ms=busy_ms,
                faults=int(info["phase"] == "fault"),
                deadline_faults=int(info["reason"] in ("control_deadline_exceeded", "write_loop_stalled")),
                release_uncertain=stop["release_uncertain"],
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
            "ik-stall",
            "continuous",
            "demo",
            "writer-stall",
            "input-loss",
            "feedback-loss",
        ],
        default="steady",
        help="All non-steady runs include DDS spikes and feedback jitter.",
    )
    args = parser.parse_args()
    sys.exit(0 if run(args.seconds, args.busy_ms, args.scenario) else 1)
