#!/usr/bin/env python3
"""MCP HTTP server entry point for the NVIDIA Jetson Orin companion peripheral driver."""

from __future__ import annotations

from http.server import ThreadingHTTPServer
import os
from pathlib import Path
import signal
import sys
import threading

_REPO_ROOT = Path(__file__).resolve().parents[2]
if str(_REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(_REPO_ROOT))

from common import logsafe
from common.vendor_runtime import (
    DriverBundle,
    DriverStopping,
    load_config,
    make_handler,
    resolve_namespace,
    start_registration,
)
from nvidia.jetson_orin.device import build_plugins

DRIVER_ID = "nvidia-jetson-orin-driver"
SERVER_NAME = "nvidia-jetson-orin"


class CoreROS2:
    """Single-domain ROS2 context dedicated to Agent Core (domain 42)."""

    def __init__(self, core_domain_id: int = 42) -> None:
        import rclpy
        import rclpy.executors
        from rclpy.context import Context

        self.rclpy = rclpy
        self.ctx_core = Context()
        rclpy.init(context=self.ctx_core, domain_id=core_domain_id)
        self.executor_core = rclpy.executors.MultiThreadedExecutor(context=self.ctx_core)
        self._thread: threading.Thread | None = None

    def start_spin(self) -> None:
        def _spin():
            try:
                while self.rclpy.ok(context=self.ctx_core):
                    self.executor_core.spin_once(timeout_sec=0.1)
            except Exception as exc:
                print(f"[ros2] core executor stopped: {exc}", flush=True)

        self._thread = threading.Thread(target=_spin, name="jetson-orin-ros2-core", daemon=True)
        self._thread.start()

    def shutdown(self) -> None:
        try:
            self.executor_core.shutdown()
        except Exception:
            pass
        try:
            if self.rclpy.ok(context=self.ctx_core):
                self.rclpy.shutdown(context=self.ctx_core)
        except Exception:
            pass
        if self._thread is not None:
            self._thread.join(timeout=1.5)


def main() -> None:
    logsafe.install()
    config = load_config(__file__)
    namespace = resolve_namespace(config)
    port = int(os.environ.get("MCP_PORT", config.get("mcp_port", 15754)))
    core_domain = int(os.environ.get("ROS_DOMAIN_ID", (config.get("ros") or {}).get("core_domain_id", 42)))

    print(f"[bundle] {DRIVER_ID} namespace={namespace} domain={core_domain} port={port}", flush=True)
    ros2 = CoreROS2(core_domain)
    ros2.start_spin()
    registration_refresh = threading.Event()
    bundle = DriverBundle(build_plugins(config, namespace, ros2, refresh_event=registration_refresh))
    bundle.start_all()

    stopping = threading.Lock()

    def active_bundle() -> DriverBundle:
        if stopping.locked():
            raise DriverStopping("Driver is stopping")
        return bundle

    server = ThreadingHTTPServer(("", port), make_handler(active_bundle, SERVER_NAME, DRIVER_ID))

    def shutdown(signum=None, _frame=None) -> None:
        if not stopping.acquire(blocking=False):
            return
        bundle.stop_all()
        if signum is not None:
            print(f"[bundle] signal {signum}; stopping", flush=True)
            threading.Thread(target=server.shutdown, daemon=True).start()

    signal.signal(signal.SIGTERM, shutdown)
    signal.signal(signal.SIGINT, shutdown)
    try:
        start_registration(
            port,
            config,
            DRIVER_ID,
            refresh_event=registration_refresh,
            min_refresh_interval_s=3.0,
        )
        server.serve_forever()
    finally:
        shutdown()
        ros2.shutdown()


if __name__ == "__main__":
    main()
