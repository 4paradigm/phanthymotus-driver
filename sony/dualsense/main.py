#!/usr/bin/env python3
"""Independent Sony DualSense PS5 MCP Driver; importing opens no sockets."""

from __future__ import annotations

import signal
import threading
from http.server import ThreadingHTTPServer

from common.vendor_runtime import (
    DriverBundle,
    DriverStopping,
    load_config,
    make_handler,
    start_registration,
)
from device import DualSensePlugin


DRIVER_ID = "sony-dualsense-driver"
DRIVER_NAME = "Sony DualSense PS5 Controller"


def create_server(
    plugin: DualSensePlugin,
    host: str = "127.0.0.1",
    port: int = 15752,
    stopping: threading.Lock | None = None,
) -> tuple[ThreadingHTTPServer, DriverBundle]:
    """Create a stdlib ThreadingHTTPServer backed by ``common.vendor_runtime``."""
    bundle = DriverBundle([plugin])
    stop_lock = stopping if stopping is not None else threading.Lock()

    def active_bundle() -> DriverBundle:
        if stop_lock.locked():
            raise DriverStopping("Driver is stopping")
        return bundle

    handler_cls = make_handler(active_bundle, DRIVER_ID, DRIVER_ID)
    server = ThreadingHTTPServer((host, int(port)), handler_cls)
    return server, bundle


def main() -> None:
    from common import logsafe

    logsafe.install()
    config = load_config(__file__)
    config.setdefault("name", DRIVER_NAME)
    port = int(config.get("mcp_port", 15752))

    plugin = DualSensePlugin(config)
    stopping = threading.Lock()
    server, bundle = create_server(plugin, host="127.0.0.1", port=port, stopping=stopping)

    def shutdown(signum=None, _frame=None) -> None:
        if not stopping.acquire(blocking=False):
            return
        bundle.stop_all()
        if signum is not None:
            print(f"[dualsense] signal {signum}; stopping", flush=True)
            threading.Thread(target=server.shutdown, daemon=True).start()

    signal.signal(signal.SIGTERM, shutdown)
    signal.signal(signal.SIGINT, shutdown)
    print(f"[dualsense] MCP server listening on http://127.0.0.1:{port}/mcp", flush=True)
    try:
        start_registration(port, config, DRIVER_ID, advertise_host="127.0.0.1")
        server.serve_forever()
    finally:
        shutdown()
        server.server_close()


if __name__ == "__main__":
    main()
