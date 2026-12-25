"""Dual-domain ROS 2 context manager for X-humanoid Omni.

Both Omni's host ROS 2 Jazzy stack (domain 0) and Phanthy Motus Agent Core
(domain 42) run on loopback (127.0.0.1) with FastDDS (`rmw_fastrtps_cpp`) and
disabled shared memory (`useBuiltinTransports=false`). Therefore a single
process-wide loopback profile (`/opt/phanthy-motus/dds-local.xml`) serves BOTH
contexts cleanly while keeping all DDS traffic strictly off the office LAN.
"""
from __future__ import annotations

import os
import threading
import time
from typing import Any

import rclpy
import rclpy.executors
from rclpy.context import Context


class DualDomainROS2:
    """Manages domain 0 (Omni robot stack) and domain 42 (Agent Core) contexts."""

    DEFAULT_PROFILE = "/opt/phanthy-motus/dds-local.xml"

    def __init__(self, robot_domain_id: int = 0, core_domain_id: int = 42):
        self.robot_domain_id = int(robot_domain_id)
        self.core_domain_id = int(core_domain_id)

        profile = os.environ.get("FASTRTPS_DEFAULT_PROFILES_FILE", "")
        if not profile and os.path.exists(self.DEFAULT_PROFILE):
            os.environ["FASTRTPS_DEFAULT_PROFILES_FILE"] = self.DEFAULT_PROFILE
            profile = self.DEFAULT_PROFILE
        self.dds_profile = profile
        print(
            f"[ros2] DualDomainROS2 profile={self.dds_profile or '<none>'} "
            f"robot_domain={self.robot_domain_id} core_domain={self.core_domain_id}",
            flush=True,
        )

        # Domain 0: Omni host stack (body_control, power_board, rl_control, livox)
        self.ctx_robot = Context()
        rclpy.init(context=self.ctx_robot, domain_id=self.robot_domain_id)
        self.executor_robot = rclpy.executors.MultiThreadedExecutor(context=self.ctx_robot)

        # Domain 42: Phanthy Motus Agent Core
        self.ctx_core = Context()
        rclpy.init(context=self.ctx_core, domain_id=self.core_domain_id)
        self.executor_core = rclpy.executors.MultiThreadedExecutor(context=self.ctx_core)

        self._stop_event = threading.Event()
        self._spin_threads: list[threading.Thread] = []

    def start_spin(self) -> None:
        """Start background spin threads for both executors."""
        if self._spin_threads:
            return

        def _spin(executor: Any, ctx: Context, label: str) -> None:
            last_err: str | None = None
            while not self._stop_event.is_set() and rclpy.ok(context=ctx):
                try:
                    executor.spin_once(timeout_sec=0.05)
                    if last_err is not None:
                        print(f"[ros2] {label} spin recovered", flush=True)
                        last_err = None
                except Exception as exc:
                    if self._stop_event.is_set() or not rclpy.ok(context=ctx):
                        break
                    err_str = str(exc)
                    if err_str != last_err:
                        print(f"[ros2] {label} spin error: {err_str}", flush=True)
                        last_err = err_str
                    time.sleep(0.05)
            print(f"[ros2] {label} spin exited", flush=True)

        t_robot = threading.Thread(
            target=_spin,
            args=(self.executor_robot, self.ctx_robot, f"domain{self.robot_domain_id}"),
            daemon=True,
            name="omni_spin_robot",
        )
        t_core = threading.Thread(
            target=_spin,
            args=(self.executor_core, self.ctx_core, f"domain{self.core_domain_id}"),
            daemon=True,
            name="omni_spin_core",
        )
        t_robot.start()
        t_core.start()
        self._spin_threads = [t_robot, t_core]

    def shutdown(self) -> None:
        self._stop_event.set()
        for t in self._spin_threads:
            t.join(timeout=2.0)
        for ex in (self.executor_robot, self.executor_core):
            try:
                ex.shutdown()
            except Exception:
                pass
        for ctx in (self.ctx_robot, self.ctx_core):
            try:
                if rclpy.ok(context=ctx):
                    rclpy.shutdown(context=ctx)
            except Exception:
                pass
