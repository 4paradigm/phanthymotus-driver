"""Standalone MCP server for the Helios waist trial card."""

from common import logsafe

logsafe.install()

import os
import signal
import ssl
import threading
from urllib.parse import urlsplit
from http.server import ThreadingHTTPServer

from common.vendor_runtime import DriverBundle, load_config, make_handler

from .card import WaistCard
from .registration import start_registration


def main():
    ca = os.environ.get("AGENT_CORE_CA_CERT")
    if not ca:
        raise RuntimeError("AGENT_CORE_CA_CERT is required for waist registration and ACP")
    url = urlsplit(os.environ.get("AGENT_CORE_URL", "https://localhost:15678"))
    if url.scheme != "https" or not url.hostname:
        raise RuntimeError("AGENT_CORE_URL must be an HTTPS URL")
    ssl.create_default_context(cafile=ca)  # Validate before starting the actuator.
    config = load_config(__file__)
    port = int(config["mcp_port"])
    bundle = DriverBundle([WaistCard(config)])
    server = ThreadingHTTPServer(("127.0.0.1", port), make_handler(lambda: bundle, "rokae-waist", "rokae-helios-waist-driver"))
    stopping = threading.Event()

    def shutdown(_signum, _frame):
        if not stopping.is_set():
            stopping.set()
            threading.Thread(target=server.shutdown, daemon=True).start()

    signal.signal(signal.SIGTERM, shutdown)
    signal.signal(signal.SIGINT, shutdown)
    try:
        bundle.start_all()
        start_registration(port, config, "rokae-helios-waist-driver",
                           ca_cert=ca)
        print(f"[waist] MCP listening on 127.0.0.1:{port}", flush=True)
        server.serve_forever()
    finally:
        bundle.stop_all()
        server.server_close()


if __name__ == "__main__":
    main()
