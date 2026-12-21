#!/usr/bin/env python3
"""Phanthy Office MCP driver: visitor badges over SSH and Fanshi+ over HTTPS."""

import signal
import threading
from http.server import ThreadingHTTPServer
from ipaddress import ip_address

from fanshi_message_send import MAX_IMAGE_BYTES, validate_image_upload
from common import logsafe
from common.vendor_runtime import DriverBundle, load_config, make_handler, start_registration
from device import build_plugins

DRIVER_ID = "phanthy-office-driver"


def make_office_handler(bundle_getter):
    base_handler = make_handler(bundle_getter, "phanthy-office", DRIVER_ID)

    class OfficeHandler(base_handler):
        cors_allow_headers = "Content-Type, Accept, X-Access-Token"

        def do_POST(self):
            # Read multipart uploads before the MCP handler consumes the body
            # or rejects /file/upload. Keep this addition local to Office.
            from common import file_intake

            # max_bytes bounds the file itself; file_intake separately allows
            # 64 KiB of multipart overhead and rejects larger bodies pre-read.
            if file_intake.serve_upload(self, max_bytes=MAX_IMAGE_BYTES,
                                       validate_file=validate_image_upload):
                return
            super().do_POST()

        def _allows_tool_call(self):
            if self.headers.get("Origin") is None and ip_address(self.client_address[0]).is_loopback:
                return True

            from common import file_intake

            expected = file_intake.access_token()
            if not expected:
                return False
            try:
                file_intake.check_token(self.headers.get("X-Access-Token"), expected)
            except (file_intake.IntakeError, TypeError):
                return False
            return True

        def dispatch_tool(self, bundle, name, arguments):
            if self._allows_tool_call():
                return super().dispatch_tool(bundle, name, arguments)
            message = "请通过本机画布操作。远程调用需配置 ACCESS_TOKEN，并提供匹配的 X-Access-Token。"
            return {"ok": False, "status": "failed", "state": "error", "message": message, "error": message}

    return OfficeHandler


def main() -> None:
    logsafe.install()
    config = load_config(__file__)
    port = int(config["mcp_port"])
    bundle = DriverBundle(build_plugins(config))
    start_registration(port, config, DRIVER_ID)
    with ThreadingHTTPServer(("", port), make_office_handler(lambda: bundle)) as server:
        # shutdown() blocks until serve_forever returns, so not on the serving thread.
        signal.signal(signal.SIGTERM, lambda *_: threading.Thread(target=server.shutdown, daemon=True).start())
        print(f"[bundle] {DRIVER_ID} port={port}", flush=True)
        try:
            server.serve_forever()
        finally:
            bundle.stop_all()


if __name__ == "__main__":
    main()
