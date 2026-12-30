#!/usr/bin/env python3
"""Phanthy office-scene MCP driver: front-desk visitor badge printer & remote PC screen casting."""

import signal
import threading
from http.server import ThreadingHTTPServer

from common import logsafe
from common.vendor_runtime import DriverBundle, load_config, start_registration
from device import build_plugins
from remote_screen import RemoteScreenPlugin
from screen_http import make_office_handler

DRIVER_ID = "phanthy-office-driver"


def main() -> None:
    logsafe.install()
    config = load_config(__file__)
    port = int(config["mcp_port"])
    plugins = build_plugins(config)
    bundle = DriverBundle(plugins)
    screen_plugin = next(p for p in plugins if isinstance(p, RemoteScreenPlugin))
    bundle.start_all()
    start_registration(port, config, DRIVER_ID)
    handler_cls = make_office_handler(
        lambda: bundle,
        lambda: screen_plugin,
        "phanthy-office",
        DRIVER_ID,
    )
    server = ThreadingHTTPServer(("", port), handler_cls)
    stopping = threading.Event()

    def _shutdown(*_):
        if stopping.is_set():
            return
        stopping.set()
        # shutdown() blocks until serve_forever returns, so trigger it off the signal
        # handler and let the single `finally: bundle.stop_all()` clean up on the main thread.
        threading.Thread(target=server.shutdown, daemon=True).start()

    signal.signal(signal.SIGTERM, _shutdown)
    signal.signal(signal.SIGINT, _shutdown)
    print(f"[bundle] {DRIVER_ID} port={port}", flush=True)
    try:
        server.serve_forever()
    finally:
        bundle.stop_all()


if __name__ == "__main__":
    main()
