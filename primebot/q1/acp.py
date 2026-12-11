"""Release Q1 completion reporting after the MCP request has been served."""
import json
import os
import ssl
import time
import urllib.request
from threading import Thread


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


class PipeAction(str):
    """An accepted action whose terminal result arrives on *receiver*.

    The runtime hands the action_id back through ``response_sent`` once the MCP
    reply carrying it is written; only then may the ACP event be sent. Each card
    subclasses it so its ``response_sent`` recognises only its own actions.
    """

    response_mark = "q1_action_accepted"

    def __new__(cls, action_id, receiver, tool_name, action):
        value = super().__new__(cls, action_id)
        value.completion = (receiver, action_id, tool_name, action)
        return value

    def notify_completion(self):
        try:
            Thread(target=_report_completion, args=self.completion, daemon=False).start()
        except RuntimeError:
            _report_completion(*self.completion)


class LocoAction(PipeAction):
    """A locomotion action (``loco`` or ``loco_relative_move``)."""
