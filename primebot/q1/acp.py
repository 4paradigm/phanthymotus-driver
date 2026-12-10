"""Release Q1 completion reporting after the MCP request has been served."""
import json
import os
import ssl
import time
import urllib.request
from contextvars import ContextVar
from threading import Thread

from common.vendor_runtime import make_handler as make_vendor_handler


_after_reply = ContextVar("q1_after_reply", default=None)


def _after_mcp_response(callback):
    pending = _after_reply.get()
    if pending is None:
        callback()
    else:
        pending.append(callback)


def _report_completion(receiver, action_id, tool_name, action):
    # The motion worker owns the only writer after acceptance. EOF also reports
    # a reader-process exit to Core, which is waiting in a separate process.
    with receiver:
        try:
            result = receiver.recv()
        except (EOFError, OSError):
            result = {"state": "failed", "busy": False, "action": action,
                      "message": "Q1 运控进程在返回动作结果前退出"}
    status = {"completed": "completed", "stopped": "cancelled", "failed": "error"}[result["state"]]
    payload = {"tool": tool_name, "action_id": action_id, "status": status,
               "result": result, "ts": time.time()}
    endpoint = os.environ.get("AGENT_CORE_URL", "https://localhost:15678").rstrip("/")
    req = urllib.request.Request(endpoint + "/api/acp/complete", data=json.dumps(payload).encode(),
                                 headers={"Content-Type": "application/json"})
    try:
        with urllib.request.urlopen(req, timeout=3, context=ssl._create_unverified_context()) as response:
            if json.load(response).get("ok") is not True:
                raise ValueError("Core did not accept completion")
    except (OSError, ValueError) as exc:
        print(f"[loco] ACP {action_id}: {exc}", flush=True)


def notify_completion(receiver, action_id, tool_name, action):
    args = receiver, action_id, tool_name, action

    def start_notifier():
        try:
            Thread(target=_report_completion, args=args, daemon=False).start()
        except RuntimeError:
            _report_completion(*args)

    _after_mcp_response(start_notifier)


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
