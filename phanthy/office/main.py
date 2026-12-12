#!/usr/bin/env python3
"""Phanthy Office MCP driver: visitor badges over SSH and Fanshi+ over HTTPS."""

import signal
import threading
from contextlib import contextmanager
from http.server import ThreadingHTTPServer
from ipaddress import ip_address

from common import logsafe
from common.vendor_runtime import DriverBundle, load_config, make_handler, start_registration
from device import build_plugins
from fanshi_callback import CALLBACK_PREFIX, handle_callback
from fanshi_message_receive import FanshiMessageReceivePlugin

DRIVER_ID = "phanthy-office-driver"


def make_office_handler(bundle_getter):
    class OfficeHandler(make_handler(bundle_getter, "phanthy-office", DRIVER_ID)):
        def log_message(self, fmt, *args):
            # Callback URLs contain a routing secret, including during echostr verification.
            if CALLBACK_PREFIX not in getattr(self, "requestline", ""):
                super().log_message(fmt, *args)

        def _callback(self):
            plugin = next(p for p in bundle_getter().plugins if p.PREFIX == FanshiMessageReceivePlugin.PREFIX)
            handle_callback(self, plugin)

        def do_GET(self):
            if self.path.startswith(CALLBACK_PREFIX):
                return self._callback()
            super().do_GET()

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
            if self.path.startswith(CALLBACK_PREFIX):
                return self._callback()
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


@contextmanager
def office_node():
    try:
        import rclpy
        from rclpy.context import Context
    except ImportError:
        print("[phanthy-office] ROS 2 unavailable; topic publishing disabled", flush=True)
        yield None
        return

    context = Context()
    rclpy.init(args=[], context=context)
    try:
        node = rclpy.create_node("phanthy_office", context=context)
        try:
            yield node
        finally:
            node.destroy_node()
    finally:
        rclpy.try_shutdown(context=context)


def main() -> None:
    logsafe.install()
    config = load_config(__file__)
    port = int(config["mcp_port"])
    with office_node() as node:
        bundle = DriverBundle(build_plugins(config, node))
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
