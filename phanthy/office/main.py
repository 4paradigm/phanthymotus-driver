#!/usr/bin/env python3
"""Phanthy Office MCP driver: visitor badges over SSH and Fanshi+ over HTTPS."""

import signal
import threading
from http.server import ThreadingHTTPServer

from common import logsafe
from common.vendor_runtime import DriverBundle, load_config, make_handler, start_registration
from device import build_plugins

DRIVER_ID = "phanthy-office-driver"


def make_office_handler(bundle_getter):
    class OfficeHandler(make_handler(bundle_getter, "phanthy-office", DRIVER_ID)):
        def do_POST(self):
            # Read multipart uploads before the MCP handler consumes the body
            # or rejects /file/upload. Keep this addition local to Office.
            from common import file_intake
            from fanshi_message_send import MAX_IMAGE_BYTES, validate_image_upload
            # max_bytes bounds the file itself; file_intake separately allows
            # 64 KiB of multipart overhead and rejects larger bodies pre-read.
            if file_intake.serve_upload(self, max_bytes=MAX_IMAGE_BYTES,
                                       validate_file=validate_image_upload):
                return
            super().do_POST()

    return OfficeHandler


def main() -> None:
    logsafe.install()
    config = load_config(__file__)
    port = int(config["mcp_port"])
    bundle = DriverBundle(build_plugins(config))
    start_registration(port, config, DRIVER_ID)
    server = ThreadingHTTPServer(("", port), make_office_handler(lambda: bundle))
    # shutdown() blocks until serve_forever returns, so not on the serving thread.
    signal.signal(signal.SIGTERM, lambda *_: threading.Thread(target=server.shutdown, daemon=True).start())
    print(f"[bundle] {DRIVER_ID} port={port}", flush=True)
    server.serve_forever()


if __name__ == "__main__":
    main()
