"""ROS-free dedicated-runtime integration fixture with real numerical child."""
import json
import os
from pathlib import Path
import socket
import subprocess
import sys
import time

sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
from agibot.A3.teleop_process import serve_runtime
from agibot.A3.teleop_card import TeleopPreviewCard
from agibot.A3.teleop_kinematics import JOINT_NAMES, WAIST_NAMES


class SyntheticBridge:
    def __init__(self):
        self.start = time.monotonic()
        self.sequence = self.feedback_sequence = 0
        self.last_ns = None
        self.sample = json.loads(Path(__file__).with_name("field_ik_sample.json").read_text())

    def drain(self):
        now = time.monotonic_ns()
        self.sequence += 1
        self.feedback_sequence += 1
        elapsed = time.monotonic()-self.start
        confirm = elapsed < 1.1
        grip = 1. if elapsed > 1.25 else 0.
        pose = {"tracked": True, "position": [0., 0., 0.], "orientation_xyzw": [0., 0., 0., 1.]}
        frame = {"schema": "motus.teleop.command/1", "kind": "input",
            "clock_id": Path("/proc/sys/kernel/random/boot_id").read_text().strip() if Path(
                "/proc/sys/kernel/random/boot_id").exists() else "mac-offline",
            "instance_id": "pico", "device_id": "fixture", "sequence": self.sequence,
            "connection_epoch": 1, "space_epoch": 1, "received_monotonic_ns": now,
            "source_monotonic_ns": now, "tracking_frame": "tracking_x_forward_y_left_z_up",
            "head_reference": dict(pose)}
        for side, key in (("left", "x"), ("right", "a")):
            frame[side] = {**pose, "grip": grip, "trigger": 0.,
                "controls": {"buttons": {key: {"available": True, "pressed": confirm}}}}
        return [{"kind": "feedback", "sequence": self.feedback_sequence, "epoch": 1,
                 "groups": {"arm": {"name": list(JOINT_NAMES), "position": self.sample["seed"], "received_ns": now},
                            "waist": {"name": list(WAIST_NAMES), "position": [self.sample["waist"][k] for k in WAIST_NAMES],
                                      "received_ns": now}}},
                {"kind": "input", "data": json.dumps(frame)}]

    def check(self):
        pass

    def publish(self, feedback):
        pass

    def close(self):
        pass


class SlowRuntime:
    def __init__(self):
        self.child = None

    def dispatch(self, action, args):
        if action == "start":
            self.child = subprocess.Popen([sys.executable, "-c", "import time; time.sleep(30)"])
            # Parent sees this PID from process-group scan in the test.
            time.sleep(30)
        return {"state": "idle"}

    def stop(self):
        if self.child:
            self.child.terminate()
            self.child.wait(timeout=1)


if __name__ == "__main__":
    mode, fd = sys.argv[1:]
    factory = SlowRuntime if mode == "slow" else lambda: TeleopPreviewCard(bridge_factory=SyntheticBridge)
    with socket.socket(fileno=int(fd)) as channel:
        serve_runtime(channel, factory)
