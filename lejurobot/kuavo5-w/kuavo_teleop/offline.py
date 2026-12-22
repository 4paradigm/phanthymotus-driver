"""Run the real preview session with synthetic PICO input; no network or ROS.

From repository root:
  PYTHONPATH=.:lejurobot/kuavo5-w python3 -m kuavo_teleop.offline --demo

--jsonl replays genuine motus.teleop.command/1 frames, retaining their original
clock ID and receive timestamps on a virtual clock. It is not a live input port.
"""
from __future__ import annotations

import argparse
import copy
import json
import sys

from common.teleop_contract import COMMAND_SCHEMA, MAX_WIRE_BYTES, TRACKING_FRAME
from .model import axis_rotation, matrix_quaternion
from .session import PreviewSession
from .transport import decode_input


class VirtualClock:
    def __init__(self):
        self.now = 1_000_000_000

    def __call__(self):
        return self.now


def sample(sequence, stamp, *, grip=0., confirm=False, reset=False):
    pose = {"tracked": True, "position": [0., 0., 1.2], "orientation_xyzw": [0., 0., 0., 1.]}
    frame = {"schema": COMMAND_SCHEMA, "kind": "input", "instance_id": "offline_pico",
             "device_id": "synthetic_not_a_real_headset", "connection_epoch": 1, "space_epoch": 1,
             "sequence": sequence, "source_monotonic_ns": stamp, "received_monotonic_ns": stamp,
             "clock_id": "offline-demo", "tracking_frame": TRACKING_FRAME,
             "head_reference": copy.deepcopy(pose)}
    for side, buttons in (("left", {"x": confirm, "y": reset}), ("right", {"a": confirm, "b": reset})):
        frame[side] = dict(copy.deepcopy(pose), grip=grip, trigger=0., controls={"buttons": {
            name: {"available": True, "pressed": pressed} for name, pressed in buttons.items()}})
        frame[side]["position"][1] = .25 if side == "left" else -.25
    return frame


def demo():
    clock = VirtualClock()
    session = PreviewSession(clock=clock, clock_id="offline-demo")
    session.start("/teleop/command")
    stages = []
    sequence = 0

    def push(**kwargs):
        nonlocal sequence
        sequence += 1
        clock.now += 50_000_000
        frame = sample(sequence, clock.now, **kwargs)
        return frame

    def consume(frame):
        if not session.receive(frame):
            raise RuntimeError(session.info()["last_error"])
        session.step()

    consume(push())
    stages.append({"stage": "input", "reason": session.info()["reason"]})
    for _ in range(22):
        consume(push(confirm=True))
    consume(push())
    consume(push(grip=1.))
    frame = push(grip=1.)
    frame["left"]["position"][0] += .02
    frame["right"]["position"][0] += .02
    frame["head_reference"]["orientation_xyzw"] = matrix_quaternion(axis_rotation([0, 0, 1], .15))
    consume(frame)
    preview = session.info()["preview"]
    if preview is None:
        raise RuntimeError("demo_preview_failed:" + str(session.info()["reason"]))
    stages.append({"stage": "mapped", "reason": session.info()["reason"],
                   "arm_joints": {s: preview["arms"][s]["joints"] for s in ("left", "right")},
                   "head": preview["head"]})
    consume(push())
    stages.append({"stage": "released", "preview_engaged": session.info()["preview_engaged"]})
    clock.now += 301_000_000
    session.step()
    stages.append({"stage": "timeout", "reason": session.info()["reason"]})
    session.stop()
    stages.append({"stage": "stopped", "state": session.info()["state"]})
    return {"synthetic_input": True, "actuation_enabled": False, "stages": stages,
            "model": session.model.description()}


def replay(path):
    clock, session = VirtualClock(), None
    with open(path, encoding="utf-8") as stream:
        number = 0
        while True:
            line = stream.readline(MAX_WIRE_BYTES+2)
            if not line:
                break
            number += 1
            if not line.strip():
                continue
            frame = decode_input(line.strip())
            stamp = frame.get("received_monotonic_ns")
            if type(stamp) is not int or stamp < clock.now and session is not None:
                raise ValueError(f"non_monotonic_replay_timestamp_at_line_{number}")
            clock.now = stamp
            if session is None:
                session = PreviewSession(clock=clock, clock_id=frame.get("clock_id"))
                session.start("/teleop/command")
            accepted = session.receive(frame)
            session.step()
            print(json.dumps({"line": number, "accepted": accepted, "offline_replay": True,
                              **session.info()}, ensure_ascii=False, allow_nan=False))
    if session is None:
        raise ValueError("empty_input_recording")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument("--demo", action="store_true")
    source.add_argument("--jsonl", metavar="PATH")
    args = parser.parse_args()
    try:
        if args.demo:
            print(json.dumps(demo(), ensure_ascii=False, indent=2, allow_nan=False))
        else:
            replay(args.jsonl)
    except (OSError, ValueError, RuntimeError) as exc:
        print(str(exc), file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
