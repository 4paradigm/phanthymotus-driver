"""Local native-worker pressure probe, one short-lived competing Python thread.

No ROS/robot, affinity, priorities or system tuning. Uses the worker's default solve
budget and reports failures instead of hiding them. Not an ADU load replica.
"""
import json
from pathlib import Path
import platform
import sys
import threading
import time

sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
from agibot.A3.teleop_trace import TimingTrace
from agibot.A3.teleop_worker import A3NumericalWorker


def probe(*, competing_thread, samples=30):
    sample = json.loads((Path(__file__).resolve().parents[1] / "tests" / "field_ik_sample.json").read_text())
    worker = A3NumericalWorker()
    trace = TimingTrace()
    stop = threading.Event()
    def load():
        # Exercise parent-side GIL competition without touching vendor processes.
        while not stop.is_set():
            sum(n*n for n in range(20000))
    thread = threading.Thread(target=load) if competing_thread else None
    accepted = 0
    failures = []
    if thread:
        thread.start()
    try:
        for index in range(samples):
            started = time.monotonic_ns()
            try:
                result = worker.solve(sample["targets"], sample["seed"], waist=sample["waist"],
                                      identity={"probe_sequence": index})
                accepted += bool(result.accepted)
                if not result.accepted:
                    failures.append(result.reason)
            except ValueError as exc:
                failures.append(str(exc))
                # No automatic replay or prepare following a failure.
                break
            finally:
                trace.observe("parent_roundtrip_wall", time.monotonic_ns()-started)
                timing = worker.last_timing or {}
                if "solve_end_ns" in timing:
                    trace.observe("child_solve_wall", timing["solve_end_ns"]-timing["solve_start_ns"])
                    trace.observe("child_solve_cpu", timing["solve_cpu_ns"])
    finally:
        stop.set()
        if thread:
            thread.join(2)
        worker.close()
    return {"competing_parent_thread": competing_thread, "requested_samples": samples,
            "accepted": accepted, "failures": failures, "metrics": trace.snapshot()["metrics"]}


if __name__ == "__main__":
    print(json.dumps({"robot_connected": False, "platform": platform.platform(),
        "architecture": platform.machine(), "python": platform.python_version(),
        "baseline": probe(competing_thread=False), "parent_contention": probe(competing_thread=True)}, indent=2))
