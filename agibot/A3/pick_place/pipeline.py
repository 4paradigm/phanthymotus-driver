"""Sample -> IK -> proxy collision -> timed trajectory -> explicit loopback simulation."""
import argparse
import json
from pathlib import Path

import numpy as np

from .samples import replay_sample, load_sample, decode, encode, synthetic_files, record_sample
from .joints import normalize_joints
from .model import A3Model
from .collision import ProxyCollision
from .trajectory import compile_trajectory, fingerprint
from .executor import VirtualClock, LoopbackTransport, OfflineExecutor


class PreparationRejected(ValueError):
    pass


def prepare_sample(folder, *, side="right", target_id="0", target_label=None, place_id="tray"):
    replay = replay_sample(folder, side=side, target_id=target_id, target_label=target_label, place_id=place_id, check_motion=True)
    if not replay.get("ok"):
        return replay
    if not replay["checks"]["checks_passed"]:
        checks = replay["checks"]
        raise PreparationRejected("sample IK or proxy path check rejected: "
                                  + checks.get("waypoint", checks.get("phase", "unknown")))
    files, _ = load_sample(folder)
    model = A3Model(side)
    checker = ProxyCollision(model, decode(files["scene.json"]))
    trajectory = compile_trajectory(replay["checks"], replay["normalized_joints"]["joint_state"], model, checker)
    return {"replay": replay, "model": model, "checker": checker, "trajectory": trajectory}


class FaultLoopback(LoopbackTransport):
    def __init__(self, clock, initial, *, fault=None, phase="transfer"):
        super().__init__(clock, initial)
        self.fault, self.phase, self.injected = fault, phase, False

    def send(self, frame):
        packet = super().send(frame)
        if not self.injected and frame["phase"] == self.phase:
            self.injected = True
            if self.fault == "send_error":
                raise RuntimeError("injected missing acknowledgement after send")
            if self.fault == "stale_feedback":
                packet["stamp_s"] -= 1.
            if self.fault == "tracking":
                packet["q"]["right_shoulder_pitch_joint"] += .1
        if self.fault == "release_stuck" and frame.get("event") == "release":
            self.holding = packet["holding"] = True
        return packet


def simulate_prepared(prepared, *, cancel_phase=None, fault=None, include_trace=False):
    clock = VirtualClock()
    plan = prepared["trajectory"]
    transport = FaultLoopback(clock, plan["start"], fault=fault)
    runner = OfflineExecutor(prepared["model"], prepared["checker"], transport, clock)
    runner.start(plan)
    cancelled = False
    for _ in range(len(plan["frames"]) + 10):
        clock.advance(plan["period_s"])
        if not cancelled and cancel_phase == runner.snapshot()["phase"]:
            runner.cancel()
            cancelled = True
        status = runner.tick()
        if status["result"] != "running":
            break
    else:
        raise RuntimeError("offline simulation exceeded tick budget")
    # Demonstrate continuing hold without reopening fingers; no wall-clock worker.
    for _ in range(3):
        if status["control_state"] == "simulated_holding":
            clock.advance(plan["period_s"])
            status = runner.tick()
    result = {"trajectory_id": plan["trajectory_id"], "trajectory_frames": len(plan["frames"]),
              "planned_duration_s": plan["frames"][-1]["time_s"], "status": status,
              "events": [f["event"] for f in transport.history if f.get("event")],
              "trace_sha256": fingerprint(transport.history), "motion_ready": False,
              "simulation_clock": "virtual", "physical_stop_confirmed": None}
    if include_trace:
        result["trace"] = transport.history
    return result


def checked_demo_files(side="right"):
    """Small reachable mathematical motion, not a physically usable grasp profile."""
    files = synthetic_files()
    packet = decode(files["joints.json"])
    model = A3Model(side)
    start = normalize_joints(packet, now=100., model=model)["joint_state"]
    goal = dict(start)
    goal[f"{side}_shoulder_pitch_joint"] = .08
    goal[f"{side}_shoulder_roll_joint"] = .08 if side == "left" else -.08
    pose = model.forward(goal)[0][model.tip]
    r = pose[:3, :3]
    k = np.array([[r[0,0]-r[1,1]-r[2,2], r[0,1]+r[1,0], r[0,2]+r[2,0], r[2,1]-r[1,2]],
                  [r[0,1]+r[1,0], r[1,1]-r[0,0]-r[2,2], r[1,2]+r[2,1], r[0,2]-r[2,0]],
                  [r[0,2]+r[2,0], r[1,2]+r[2,1], r[2,2]-r[0,0]-r[1,1], r[1,0]-r[0,1]],
                  [r[2,1]-r[1,2], r[0,2]-r[2,0], r[1,0]-r[0,1], np.trace(r)]]) / 3
    quaternion = np.linalg.eigh(k)[1][:, -1].tolist()
    profile = decode(files["profile.json"])
    # Associated depth box [200,160,320,240] samples pixel (259,199).
    point_camera = np.array([-.122, -.082, 1.])
    for i in range(3):
        profile["T_base_camera"][i][3] = float(pose[i, 3] - point_camera[i])
    profile.update(root_frame=model.root, tip_link=model.tip, orientation_xyzw=quaternion,
                   lift_m=.002, workspace_bounds_m=[[-2,2],[-2,2],[-2,2]],
                   places={"tray": (pose[:3, 3] + np.array([0., .001, 0.])).tolist()})
    files["profile.json"] = encode(profile)
    files["scene.json"] = encode({"spheres": [{"id": "palm", "link": model.tip,
                                             "center_m": [0,0,0], "radius_m": .005}],
                                  "self_pairs": [], "table_plane": [0,0,1,100], "boxes": [], "margin_m": 0})
    return files


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="command", required=True)
    demo = sub.add_parser("make-demo")
    demo.add_argument("--output", type=Path, required=True)
    demo.add_argument("--side", choices=["left", "right"], default="right")
    simulate = sub.add_parser("simulate")
    simulate.add_argument("sample", type=Path)
    simulate.add_argument("--side", choices=["left", "right"], default="right")
    simulate.add_argument("--cancel-phase", choices=["approach", "grasp", "lift", "transfer", "place", "retreat"])
    simulate.add_argument("--fault", choices=["send_error", "stale_feedback", "tracking", "release_stuck"])
    simulate.add_argument("--trace", action="store_true")
    args = parser.parse_args()
    try:
        if args.command == "make-demo":
            result = record_sample(args.output, checked_demo_files(args.side), origin="synthetic")
        else:
            prepared = prepare_sample(args.sample, side=args.side)
            result = simulate_prepared(prepared, cancel_phase=args.cancel_phase, fault=args.fault, include_trace=args.trace)
        print(json.dumps(result, indent=2, allow_nan=False))
        if "status" not in result or result["status"]["result"] == "simulation_completed":
            return 0
        return 3
    except PreparationRejected as error:
        print(json.dumps({"error": str(error), "motion_ready": False, "hardware_commands_sent": 0}))
        return 2
    except (ValueError, KeyError, TypeError, OSError, RuntimeError) as error:
        print(json.dumps({"error": str(error), "motion_ready": False, "hardware_commands_sent": 0}))
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
