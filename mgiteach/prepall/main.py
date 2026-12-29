#!/usr/bin/env python3
"""MGI PrepALL MCP server entry point."""

import signal
import sys
from http.server import ThreadingHTTPServer
from threading import Lock, Thread

from common import logsafe
from common.vendor_runtime import DriverBundle, DriverStopping, load_config, make_handler, start_registration
from device import build_plugins
from experiment_script import SCRIPT_MAX_BYTES, store_script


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
    bundle.start_all()
    stopping = Lock()

    def active_bundle():
        if stopping.locked():
            raise DriverStopping("Driver is stopping")
        return bundle

    handler = make_handler(active_bundle, "mgiteach-prepall", DRIVER_ID,
                           upload_max_bytes=SCRIPT_MAX_BYTES, upload_store=store_script,
                           upload_retention_days=0, block_browser=True)
    # Bind loopback only (matching qarmbot/armcafe): container uses network_mode: host and Agent Core is local.
    with ThreadingHTTPServer(("127.0.0.1", port), handler) as server:
        def _shutdown(*_):
            if not stopping.acquire(blocking=False):
                return
            bundle.stop_all()
            Thread(target=server.shutdown, daemon=True).start()

        signal.signal(signal.SIGTERM, _shutdown)
        signal.signal(signal.SIGINT, _shutdown)
        start_registration(port, config, DRIVER_ID)
        print(f"[bundle] {DRIVER_ID} port={port}", flush=True)
        try:
            server.serve_forever()
        finally:
            if stopping.acquire(blocking=False):
                bundle.stop_all()


if __name__ == "__main__":
    main()
