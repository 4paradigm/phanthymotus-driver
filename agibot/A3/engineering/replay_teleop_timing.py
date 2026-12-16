"""Deterministic timing pressure replay. Synthetic time; no robot or ROS.

Uses the actual session/pipeline/IK and reference executor. Delays are injected
at named stages so tests distinguish compute from completed-result backlog.
This is not an ADU performance benchmark or a recording of all field packets.
"""
from dataclasses import replace
import json
from pathlib import Path
import sys
import time

sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
from agibot.A3.teleop_executor import ExecutionContext, OfflineBus, OfflineExecutor, OfflineTarget
from agibot.A3.teleop_pipeline import OfflinePipeline
from agibot.A3.teleop_kinematics import A3Kinematics
from agibot.A3.teleop_trace import TimingTrace


class ReplayClock:
    def __init__(self):
        self.now = 10_000_000_000

    def __call__(self):
        return self.now

    def advance(self, ms):
        self.now += round(ms*1e6)


def frame(now, sequence, *, grip=0., confirm=False):
    pose = {"tracked": True, "position": [0., 0., 0.], "orientation_xyzw": [0., 0., 0., 1.]}
    result = {"schema": "motus.teleop.command/1", "kind": "input", "clock_id": "replay",
        "instance_id": "pico", "device_id": "headset", "sequence": sequence,
        "connection_epoch": 1, "space_epoch": 1, "received_monotonic_ns": now,
        "source_monotonic_ns": now, "tracking_frame": "tracking_x_forward_y_left_z_up",
        "head_reference": dict(pose)}
    for side, name in (("left", "x"), ("right", "a")):
        result[side] = {**pose, "grip": grip, "trigger": 0.,
            "controls": {"buttons": {name: {"available": True, "pressed": confirm}}}}
    return result


def replay(*, bridge_ms=0., solve_ms=0., poll_ms=0., stall_after_install_ms=0.):
    sample = json.loads((Path(__file__).resolve().parents[1] / "tests" / "field_ik_sample.json").read_text())
    clock, kin = ReplayClock(), A3Kinematics()
    trace = TimingTrace(clock=clock)
    def solver(*args, **kwargs):
        clock.advance(solve_ms)
        return kin.solve_reference(*args, **kwargs)
    pipeline = OfflinePipeline(clock_id="replay", clock=clock, solver=solver, trace=trace)
    executor = OfflineExecutor(OfflineBus(), clock=clock, gap_policy="record", trace=trace)
    sequence = 0
    def feedback():
        nonlocal sequence
        sequence += 1
        pipeline.update_feedback(sample["seed"], sample["waist"], received_ns=clock(),
                                 sequence=sequence, epoch=1, clock_id="replay")
    def send(**kwargs):
        nonlocal sequence
        sequence += 1
        pipeline.receive(frame(clock(), sequence, **kwargs))
    try:
        pipeline.start()
        for _ in range(11):
            feedback()
            send(confirm=True)
            clock.advance(100)
        feedback()
        send()
        send(grip=1.)
        received = pipeline.session.latest["received_monotonic_ns"]
        clock.advance(bridge_ms)
        trace.observe("bridge_inbox_wait", bridge_ms*1e6)
        context = ExecutionContext(pipeline.session.intent()[0], tuple(sample["seed"]),
            pipeline.feedback.received_ns, 1, "MOTION", False, True, True)
        executor.arm(context)
        pipeline.submit_latest()
        deadline = time.monotonic()+3
        while not pipeline.future.done() and time.monotonic() < deadline:
            time.sleep(.001)
        if not pipeline.future.done():
            raise RuntimeError("replay_solver_not_finished")
        clock.advance(poll_ms)
        result = pipeline.poll()
        installed = False
        if result["accepted"]:
            installed = executor.offer(OfflineTarget.from_result(result))
            clock.advance(10)
            executor.tick()
            if stall_after_install_ms:
                # Fresh external input/feedback cannot extend this old target.
                clock.advance(stall_after_install_ms)
                feedback()
                send(grip=1.)
                executor.update_context(replace(context, token=pipeline.session.intent()[0],
                                               feedback_ns=pipeline.feedback.received_ns))
                executor.tick()
        return {"synthetic_time": True, "robot_connected": False,
            "injected_ms": {"bridge": bridge_ms, "solve": solve_ms, "poll": poll_ms,
                            "stall_after_install": stall_after_install_ms},
            "source_age_ms": (clock()-received)/1e6, "candidate_accepted": result["accepted"],
            "candidate_reason": result["reason"], "installed": installed,
            "executor": executor.status(), "timing": trace.snapshot()}
    finally:
        executor.close()
        pipeline.close()


if __name__ == "__main__":
    cases = {"baseline": {}, "slow_ik": {"solve_ms": 80},
        "poll_backlog": {"solve_ms": 5, "poll_ms": 130},
        "expired_before_poll": {"solve_ms": 5, "poll_ms": 295},
        "field_like_short_margin": {"bridge_ms": 25, "solve_ms": 40,
            "poll_ms": 215, "stall_after_install_ms": 10}}
    results = {}
    for name, delays in cases.items():
        value = replay(**delays)
        results[name] = {k: value[k] for k in ("synthetic_time", "robot_connected", "injected_ms",
            "source_age_ms", "candidate_accepted", "candidate_reason", "installed")}
        results[name].update(executor_reason=value["executor"]["reason"],
                            first_fault=value["executor"]["first_fault"],
                            metrics=value["timing"]["metrics"])
    print(json.dumps(results, indent=2))
