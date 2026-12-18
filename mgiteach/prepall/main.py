#!/usr/bin/env python3
"""MGI PrepALL MCP server entry point."""

import signal
import sys
from http.server import ThreadingHTTPServer
from threading import Thread

from common import logsafe
from common.vendor_runtime import DriverBundle, load_config, make_handler, start_registration
from device import build_plugins


DRIVER_ID = "mgiteach-prepall-driver"


def main():
    logsafe.install()
    config = load_config(__file__)
    port = int(config["mcp_port"])
    try:
        plugins = build_plugins(config)
    except ValueError as exc:
        print(f"[bundle] {DRIVER_ID} configuration error: {exc}", file=sys.stderr, flush=True)
        sys.exit(2)
    bundle = DriverBundle(plugins)
    handler = make_handler(lambda: bundle, "mgiteach-prepall", DRIVER_ID)
    with ThreadingHTTPServer(("", port), handler) as server:
        signal.signal(signal.SIGTERM, lambda *_: Thread(target=server.shutdown, daemon=True).start())
        start_registration(port, config, DRIVER_ID)
        print(f"[bundle] {DRIVER_ID} port={port}", flush=True)
        server.serve_forever()


if __name__ == "__main__":
    main()
