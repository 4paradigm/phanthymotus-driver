"""Release Q1 completion reporting after the MCP request has been served."""
from contextvars import ContextVar

from common.vendor_runtime import make_handler as make_vendor_handler


_after_reply = ContextVar("q1_after_reply", default=None)


def after_mcp_response(callback):
    pending = _after_reply.get()
    if pending is None:
        callback()
    else:
        pending.append(callback)


def make_handler(bundle_getter, server_name, driver_id):
    class Q1Handler(make_vendor_handler(bundle_getter, server_name, driver_id)):
        def do_POST(self):
            pending = []
            token = _after_reply.set(pending)
            try:
                super().do_POST()
            finally:
                _after_reply.reset(token)
                for callback in pending:
                    callback()

    return Q1Handler
