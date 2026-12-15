"""Release Q1 completion reporting after the MCP request has been served."""
from threading import Thread

from common.snapshot_archive import acp_notify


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
    acp_notify(action_id, status, result, tool_name, verify_ack=True)


class LocoAction(str):
    """Hold the terminal result until the runtime writes the acceptance reply."""

    response_mark = "q1_loco_accepted"

    def __new__(cls, action_id, receiver, tool_name, action):
        value = super().__new__(cls, action_id)
        value.completion = (receiver, action_id, tool_name, action)
        return value

    def notify_completion(self):
        try:
            Thread(target=_report_completion, args=self.completion, daemon=False).start()
        except RuntimeError:
            _report_completion(*self.completion)
