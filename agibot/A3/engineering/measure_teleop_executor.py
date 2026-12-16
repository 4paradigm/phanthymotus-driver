"""Measure the OFFLINE scheduler on this host; never connects to a robot."""
from dataclasses import replace
import json
from pathlib import Path
import statistics
import sys
import time

sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
from agibot.A3.teleop_executor import ExecutionContext, OfflineBus, OfflineExecutor, OfflineTarget
from agibot.A3.teleop_kinematics import MODEL_SHA256
from agibot.A3.teleop_session import IntentToken


def measure(duration_sec=1.):
    bus = OfflineBus()
    executor = OfflineExecutor(bus)
    now = time.monotonic_ns()
    token = IntentToken("measure", 1, 1, ("pico", "headset", 1, 1), 1, now)
    context = ExecutionContext(token, (0.,)*14, now, 1, "MOTION", False, True, True)
    positions = (.1, 0., 0., 0., 0., 0., 0.)*2
    executor.arm(context)
    executor.offer(OfflineTarget(token, positions, now+executor.INPUT_AGE_NS, 1, MODEL_SHA256))
    executor.start_scheduler()
    end = time.monotonic()+duration_sec
    try:
        while time.monotonic() < end:
            time.sleep(.02)
            now = time.monotonic_ns()
            token = replace(token, sequence=token.sequence+1, received_ns=now)
            context = replace(context, token=token, feedback_ns=now)
            try:
                executor.update_context(context)
                executor.offer(OfflineTarget(token, positions, now+executor.INPUT_AGE_NS, 1, MODEL_SHA256))
            except ValueError:
                break
        before_close = executor.status()
    finally:
        executor.close()
    frames = list(bus.frames)
    gaps = [(b.emitted_ns-a.emitted_ns)/1e6 for a, b in zip(frames, frames[1:])]
    elapsed = (frames[-1].emitted_ns-frames[0].emitted_ns)/1e9 if len(frames) > 1 else 0.
    return {"synthetic_only": True, "frames": len(frames),
            "effective_hz": (len(frames)-1)/elapsed if elapsed else None,
            "interval_ms_median": statistics.median(gaps) if gaps else None,
            "interval_ms_max": max(gaps) if gaps else None,
            "missed_periods": before_close["missed_periods"],
            "max_lateness_ms": before_close["max_lateness_ns"]/1e6,
            "state_before_close": before_close["state"],
            "reason_before_close": before_close["reason"], "physical_output": False}


if __name__ == "__main__":
    print(json.dumps(measure(), indent=2))
