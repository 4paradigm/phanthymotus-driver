#!/usr/bin/env python3
"""Simulated 7-DOF RealMan RM75-6F-V backend for unit tests and local Motus canvas testing.

Usage in unit tests:
    sim = SimulatedRM75Robot(speed_scale=20.0)
    client = sim.attach(RM75SDKClient(config))

Usage as a live simulated RM75 MCP driver connected to local Motus Agent Core:
    python3 tests/rm75_teach_simulator.py --serve
"""

from __future__ import annotations

import argparse
import math
import os
from pathlib import Path
import sys
import threading
import time
import types

ROOT = Path(__file__).resolve().parents[1]
DRIVER_DIR = ROOT / "realman" / "rm75_6f_v"
for _p in (str(DRIVER_DIR), str(ROOT)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import hardware  # noqa: E402
from hardware import (  # noqa: E402
    JOINT_LIMITS_DEG,
    JOINT_MAX_ACCEL_DEG_S2,
    JOINT_MAX_SPEED_DEG_S,
    RM75SDKClient,
)


class SimulatedRM75Robot:
    """In-memory 7-DOF kinematic model matching RealMan API2 `RoboticArm` methods."""

    def __init__(
        self,
        *,
        initial_joints: list[float] | None = None,
        speed_scale: float = 1.0,
        auto_drag_motion: bool = True,
    ):
        self.lock = threading.RLock()
        self.joints = list(initial_joints) if initial_joints is not None else [0.0, 15.0, 0.0, -45.0, 0.0, 30.0, 0.0]
        self.speed_scale = max(0.1, float(speed_scale))
        self.auto_drag_motion = bool(auto_drag_motion)

        self.in_drag = False
        self.drag_started_at = 0.0
        self.drag_origin = list(self.joints)
        self.drag_target: list[float] | None = None
        self._drag_vel = [0.0] * 7
        # Deterministic per-joint wave amplitude scale during automated unit-test drag
        self.drag_velocities = [12.0, -8.0, 10.0, 14.0, -10.0, 9.0, 18.0]

        self.motion: dict | None = None
        self.gripper_pos = 800
        self.joint_err_code = [0] * 7
        self.joint_en_flag = [1] * 7
        self.arm_err_codes: list[int] = []
        self.drive_min_pos = [low for low, _ in JOINT_LIMITS_DEG]
        self.drive_max_pos = [high for _, high in JOINT_LIMITS_DEG]
        self.drive_max_speed = list(JOINT_MAX_SPEED_DEG_S)
        self.drive_max_acc = list(JOINT_MAX_ACCEL_DEG_S2)
        self.disconnected = False
        self.transport_error_code = -1
        self.failure_method: str | None = None
        self.servo_gap_deg: float = 0.0
        self.commands: list[tuple] = []
        self._last_clock = time.monotonic()

    def _clamp(self, values: list[float]) -> list[float]:
        return [
            min(high, max(low, float(v)))
            for v, (low, high) in zip(values, JOINT_LIMITS_DEG)
        ]

    def set_drag_target(self, values: list[float]) -> None:
        with self.lock:
            self._advance()
            self.drag_target = self._clamp(values)

    def _advance(self) -> None:
        now = time.monotonic()
        dt = min(0.1, max(0.0, now - self._last_clock))
        self._last_clock = now

        if self.in_drag:
            if self.auto_drag_motion:
                t = max(0.0, now - self.drag_started_at)
                # Starts at 0 displacement and 0 velocity at t=0, stays well within 1x/2x dynamic caps
                updated = [
                    origin + (vel * 0.6) * (1.0 - math.cos((1.8 + idx * 0.06) * t))
                    for idx, (origin, vel) in enumerate(zip(self.drag_origin, self.drag_velocities))
                ]
                self.joints = self._clamp(updated)
            elif self.drag_target is not None and dt > 0.0:
                # Bounded velocity & acceleration pursuit so interactive UI sliders cannot teleport joints
                # and stay well within conservative real-hardware playback defaults (20% speed / 25% accel).
                updated = []
                for idx, (curr, target) in enumerate(zip(self.joints, self.drag_target)):
                    max_v = JOINT_MAX_SPEED_DEG_S[idx] * 0.15
                    max_a = JOINT_MAX_ACCEL_DEG_S2[idx] * 0.18
                    diff = target - curr
                    braking_v = math.copysign(math.sqrt(max(0.0, 2.0 * max_a * abs(diff) * 0.75)), diff)
                    desired_v = max(-max_v, min(max_v, diff * 6.0))
                    if abs(braking_v) < abs(desired_v):
                        desired_v = braking_v
                    dv = max(-max_a * dt, min(max_a * dt, desired_v - self._drag_vel[idx]))
                    vel = max(-max_v, min(max_v, self._drag_vel[idx] + dv))
                    step = vel * dt
                    if abs(diff) <= 0.02 and abs(vel) <= 0.2:
                        next_q = target
                        vel = 0.0
                    elif abs(step) > abs(diff) and diff * step > 0:
                        next_q = target
                        vel = 0.0
                    else:
                        next_q = curr + step
                    self._drag_vel[idx] = vel
                    updated.append(next_q)
                self.joints = self._clamp(updated)
            return

        if self.motion is not None:
            m = self.motion
            elapsed = now - m["start"]
            frac = min(1.0, elapsed / max(1e-4, m["duration"]))
            # Smoothstep interpolation for realistic acceleration/deceleration
            smooth = frac * frac * (3.0 - 2.0 * frac)
            self.joints = [
                a + (b - a) * smooth
                for a, b in zip(m["origin"], m["target"])
            ]
            if frac >= 1.0:
                self.joints = list(m["target"])
                self.motion = None

    def _record(self, name: str, *args) -> int | None:
        self.commands.append((name, args))
        if self.disconnected:
            return int(self.transport_error_code)
        if self.failure_method == name:
            return 1
        return None

    # ── RealMan API2 query methods ───────────────────────────────────────────

    def rm_get_joint_degree(self):
        with self.lock:
            self._advance()
            err = self._record("rm_get_joint_degree")
            if err is not None:
                return err, [0.0] * 7
            return 0, list(self.joints)

    def rm_get_arm_all_state(self):
        with self.lock:
            self._advance()
            err = self._record("rm_get_arm_all_state")
            if err is not None:
                return err, {}
            return 0, {
                "joint_current": [120.0] * 7,
                "joint_en_flag": list(self.joint_en_flag),
                "joint_temperature": [31.5] * 7,
                "joint_voltage": [24.0] * 7,
                "joint_err_code": list(self.joint_err_code),
                "err": {"err_len": len(self.arm_err_codes), "err": list(self.arm_err_codes)},
            }

    def rm_get_joint_drive_min_pos(self):
        with self.lock:
            err = self._record("rm_get_joint_drive_min_pos")
            if err is not None:
                return err, []
            return 0, list(self.drive_min_pos)

    def rm_get_joint_drive_max_pos(self):
        with self.lock:
            err = self._record("rm_get_joint_drive_max_pos")
            if err is not None:
                return err, []
            return 0, list(self.drive_max_pos)

    def rm_get_joint_max_speed(self):
        with self.lock:
            err = self._record("rm_get_joint_max_speed")
            if err is not None:
                return err, []
            return 0, list(self.drive_max_speed)

    def rm_get_joint_drive_max_speed(self):
        with self.lock:
            err = self._record("rm_get_joint_drive_max_speed")
            if err is not None:
                return err, []
            return 0, list(self.drive_max_speed)

    def rm_get_joint_max_acc(self):
        with self.lock:
            err = self._record("rm_get_joint_max_acc")
            if err is not None:
                return err, []
            return 0, list(self.drive_max_acc)

    def rm_get_joint_drive_max_acc(self):
        with self.lock:
            err = self._record("rm_get_joint_drive_max_acc")
            if err is not None:
                return err, []
            return 0, list(self.drive_max_acc)

    def rm_get_robot_info(self):
        return 0, {"arm_dof": 7, "arm_model": "RM75-6F-V", "force_type": "6-DOF", "simulated": True}

    def rm_get_arm_software_info(self):
        return 0, {"product_version": "RM75-6F-V-SIM", "ctrl_version": "4.0.0-sim"}

    def rm_get_controller_state(self):
        return {"return_code": 0, "voltage": 24.0, "current": 0.8, "temperature": 34.0, "err_flag": 0}

    def rm_get_current_arm_state(self):
        with self.lock:
            self._advance()
            j1_rad = math.radians(self.joints[0])
            j2_rad = math.radians(self.joints[1])
            r_m = 0.30 + 0.12 * math.sin(j2_rad)
            z_m = 0.45 + 0.15 * math.cos(j2_rad)
            pose = [r_m * math.cos(j1_rad), r_m * math.sin(j1_rad), z_m, 0.0, 0.0, j1_rad]
            return 0, {
                "joint": list(self.joints),
                "pose": pose,
                "err": {"err_len": len(self.arm_err_codes), "err": list(self.arm_err_codes)},
            }

    def rm_get_arm_current_trajectory(self):
        with self.lock:
            self._advance()
            return {
                "return_code": 0,
                "trajectory_type": 1 if self.motion is not None else 0,
                "data": list(self.joints),
            }

    # ── RealMan API2 command methods ─────────────────────────────────────────

    def rm_start_drag_teach(self, trajectory_record: int = 0) -> int:
        with self.lock:
            self._advance()
            err = self._record("rm_start_drag_teach", trajectory_record)
            if err is not None:
                return err
            self.motion = None
            self.in_drag = True
            self.drag_started_at = time.monotonic()
            self.drag_origin = list(self.joints)
            self.drag_target = list(self.joints)
            self._drag_vel = [0.0] * 7
            return 0

    def rm_stop_drag_teach(self) -> int:
        with self.lock:
            self._advance()
            err = self._record("rm_stop_drag_teach")
            if err is not None:
                return err
            self.in_drag = False
            self.drag_target = None
            self._drag_vel = [0.0] * 7
            self.motion = None
            return 0

    def rm_movej(self, joint: list[float], v: int, r: int = 0, connect: int = 0, block: int = 0) -> int:
        with self.lock:
            self._advance()
            err = self._record("rm_movej", list(joint), v, r, connect, block)
            if err is not None:
                return err
            if self.in_drag:
                return 1
            target = self._clamp(joint)
            pct = max(1.0, float(v)) / 100.0
            times = [
                abs(b - a) / max(1.0, max_spd * pct * self.speed_scale)
                for a, b, max_spd in zip(self.joints, target, JOINT_MAX_SPEED_DEG_S)
            ]
            duration = max(0.04, max(times, default=0.04))
            if block:
                self.joints = list(target)
                self.motion = None
            else:
                self.motion = {
                    "start": time.monotonic(),
                    "duration": duration,
                    "origin": list(self.joints),
                    "target": target,
                }
            return 0

    def rm_movej_p(self, pose: list[float], v: int, r: int = 0, connect: int = 0, block: int = 0) -> int:
        x, y, z = pose[:3]
        yaw_deg = math.degrees(math.atan2(y, max(1e-4, x)))
        pitch_deg = max(-60.0, min(60.0, (0.5 - z) * 90.0))
        target = [yaw_deg, pitch_deg, 0.0, -45.0 + pitch_deg * 0.5, 0.0, 30.0, math.degrees(pose[5])]
        return self.rm_movej(target, v, r, connect, block)

    def rm_movel(self, pose: list[float], v: int, r: int = 0, connect: int = 0, block: int = 0) -> int:
        return self.rm_movej_p(pose, v, r, connect, block)

    def rm_movel_offset(
        self, offset: list[float], v: int, r: int = 0, connect: int = 0, frame_type: int = 1, block: int = 0
    ) -> int:
        _, state = self.rm_get_current_arm_state()
        pose = [a + b for a, b in zip(state["pose"], offset)]
        return self.rm_movel(pose, v, r, connect, block)

    def rm_movej_canfd(
        self,
        joint: list[float],
        follow: bool = False,
        expand: float = 0.0,
        trajectory_mode: int = 0,
        radio: int = 0,
    ) -> int:
        with self.lock:
            self._advance()
            err = self._record("rm_movej_canfd", list(joint), follow)
            if err is not None:
                return err
            if self.in_drag:
                return 1
            target = [float(v) - self.servo_gap_deg for v in joint]
            self.joints = self._clamp(target)
            self.motion = None
            return 0

    def rm_set_arm_slow_stop(self) -> int:
        with self.lock:
            self._advance()
            err = self._record("rm_set_arm_slow_stop")
            if err is not None:
                return err
            self.motion = None
            return 0

    def rm_set_gripper_position(self, position: int, block: bool = True, timeout: int = 30) -> int:
        with self.lock:
            err = self._record("rm_set_gripper_position", position, block, timeout)
            if err is not None:
                return err
            self.gripper_pos = int(position)
            return 0

    def rm_delete_robot_arm(self) -> int:
        # Closing/deleting the local SDK TCP handle does not exit drag or stop the physical arm.
        with self.lock:
            if not self.disconnected:
                self.motion = None
            return 0

    # ── Binding helper ───────────────────────────────────────────────────────

    def attach(self, client: RM75SDKClient) -> RM75SDKClient:
        """Bind this simulated robot to an `RM75SDKClient` instance without C library."""
        client.enabled = True
        client.motion_enabled = True
        client.ip = client.ip or "127.0.0.1"
        client.port = client.port or 8080
        client._robot = self
        client._handle = types.SimpleNamespace(id=1)

        def _ensure_connected():
            with client._lock:
                if self.disconnected:
                    client._robot = None
                    client._handle = None
                    client._last_connection_error = (
                        f"RealMan SDK could not connect to {client.ip}:{client.port}; handle=-1"
                    )
                    raise ConnectionError(client._last_connection_error)
                if not client.connected or client._robot is None:
                    client._robot = self
                    client._handle = types.SimpleNamespace(id=1)
                    client._communication_lost = False
                    client._last_connection_error = None
                    return True
                return False

        client.ensure_connected = _ensure_connected
        return client


def serve_local_motus(port: int | None = None, data_dir: str | None = None) -> None:
    """Run the real RM75-6F-V driver bundle backed by `SimulatedRM75Robot`."""
    from common.vendor_runtime import load_config, run_driver
    import device

    os.environ.setdefault("RM_DRIVER_ENABLED", "1")
    os.environ.setdefault("RM_MOTION_ENABLED", "1")
    os.environ.setdefault("RM_ARM_IP", "127.0.0.1")
    os.environ.setdefault("RM75_ACP_SKIP_HOSTNAME", "1")
    if data_dir:
        os.environ["RM75_TEACH_DATA_DIR"] = data_dir

    cfg = load_config(str(DRIVER_DIR / "main.py"))
    if port is not None:
        cfg["mcp_port"] = int(port)
    # Disable USB RealSense cards in pure virtual VM environment without physical camera
    cfg.setdefault("ext_camera", {})["enabled"] = False
    cfg.setdefault("vision_capture", {})["enabled"] = False
    cfg.setdefault("teach", {})["enabled"] = True

    sim_robot = SimulatedRM75Robot(speed_scale=2.5, auto_drag_motion=False)
    def build_with_panel(config, namespace, ros2):
        from rm75_panel import start_panel
        from teaching import TeachPlugin

        plugins = device.build_plugins(config, namespace, ros2)
        teach = next(plugin for plugin in plugins if isinstance(plugin, TeachPlugin))
        start_panel(sim_robot, teach, DRIVER_DIR)
        return plugins

    orig_init = hardware.RM75SDKClient.__init__

    def _patched_init(self, config):
        orig_init(self, config)
        sim_robot.attach(self)

    hardware.RM75SDKClient.__init__ = _patched_init
    print("[rm75-sim] starting RealMan RM75-6F-V simulated driver for local Motus...", flush=True)
    run_driver(
        str(DRIVER_DIR / "main.py"),
        driver_id="realman-rm75-6f-v-driver",
        server_name="realman-rm75-6f-v",
        build_plugins=build_with_panel,
        config=cfg,
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Run simulated RM75-6F-V MCP driver for local Motus")
    parser.add_argument("--serve", action="store_true", help="Start MCP server and register with Agent Core")
    parser.add_argument("--port", type=int, default=None, help="Override MCP port (default 15718)")
    parser.add_argument("--data-dir", type=str, default=None, help="Directory for recorded trajectories")
    parsed = parser.parse_args()
    if parsed.serve:
        serve_local_motus(port=parsed.port, data_dir=parsed.data_dir)
    else:
        parser.print_help()
