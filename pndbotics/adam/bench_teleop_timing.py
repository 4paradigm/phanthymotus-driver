"""Standalone timing benchmark. No SDK, ROS, network or physical publisher."""

import argparse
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
        **{
            name: round(values[math.ceil(len(values) * p) - 1] / 1e6, 3)
            for name, p in (("p50", 0.50), ("p99", 0.99), ("max", 1.0))
        },
    }


def controller(keys, seq, x):
    return dict(
        position=[x, 0.0, 0.0],
        orientation_xyzw=[0.0, 0.0, 0.0, 1.0],
        tracked=True,
        grip=float(seq >= 90),
        trigger=0.0,
        controls={"buttons": {b: dict(available=True, pressed=seq < 80 and b in "xa") for b in keys}},
    )


def run(seconds, busy_ms):
    # This process loads only the driver classes. Never import main.py, ROS or the SDK.
    sys.modules["pndbotics_sdk_py"] = sys.modules["rclpy"] = None
    sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
    import device
    from teleop_control import TeleopControl, wire

    if device.HAS_ROS2 or device.HAS_PND_SDK:
        raise RuntimeError("run in a fresh Python interpreter")
    stats = defaultdict(list)
    q = [0.0] * 17 + [-0.05, 0.0, 0.0, -0.36, 0.0, 0.0, 0.0] * 2
    motors = [NS(state=0, q=x, dq=0.0) for x in q]

    def read():
        return NS(tick=now() // 1_000_000, motor_state=motors), time.monotonic() - 0.035

    def write(cmd):
        t = now()
        stats["writes"].append(t)
        for m, target in zip(motors, cmd.motor_cmd):
            m.q = target.q
        time.sleep(0.00025)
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
    card.dispatch("config", {"allow_full_body_hold": True})
    tick = arm._write_command

    def measured_tick(dt):
        t = now()
        tick(dt)
        if card.q is not None:
            stats["writer"].append(now() - t)

    arm._write_command = measured_tick
    result = card.dispatch("start", {"input_topic": wire.COMMAND_TOPIC})
    if result["state"] != "running":
        raise RuntimeError(result)
    solve = card.servo.step

    def measured_step(*args):
        t, c = now(), time.thread_time_ns()
        out = solve(*args)
        stats["ik_cpu"].append(time.thread_time_ns() - c)
        stats["ik_wall"].append(now() - t)
        return out

    card.servo.step = measured_step
    done = threading.Event()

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
                    left=controller("xy", n, x),
                    right=controller("ab", n, x),
                )
            )
            t = now()
            stats["schedule"].append(t - stamp)
            card.receive(card.token, data)
            stats["callback"].append(now() - t)
            if card.fault or card.release_ns is not None:
                break
    finally:
        done.set()
        # Stop the simulated clock without including the release ramp in timing.
        arm._stop_event.set()
        arm._thread.join(1.0)
    writes = stats.pop("writes", [])
    if len(writes) > 1:
        stats["period"] = [b - a for a, b in zip(writes, writes[1:])]
    info = card.info()
    print(
        json.dumps(
            dict(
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
    return info["phase"] == "active" and len(writes) > 1


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seconds", type=float, default=10.0)
    parser.add_argument("--busy-ms", type=int, choices=[0, 2, 4], default=0)
    args = parser.parse_args()
    sys.exit(0 if run(args.seconds, args.busy_ms) else 1)
